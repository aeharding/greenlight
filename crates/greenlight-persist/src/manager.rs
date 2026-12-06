//! Top-level persistent state store & 0.41 s ACC-OFF power-loss quiesce controller.
//!
//! Coordinates:
//! - Versioned, CRC32-framed, double-buffered `UserSettings` (`settings.glp` + `.bak`)
//! - Versioned, `0600` CRC32-framed `CarPlayPairingRegistry` (`carplay_pairings.glp` + `.bak`)
//! - Atomic snapshot vaults for BlueZ BT pairings & CarPlay/HomeKit key directories
//! - Clean in-memory fallback when no safe removable SD/USB partition is mounted (bench/sim)
//! - Bounded ACC-OFF quiesce (`quiesce_for_power_loss`) that flushes dirty state, calls
//!   `syncfs`, and remounts the removable data partition `MS_REMOUNT | MS_RDONLY` safely
//!   inside Mazda Gen-1's measured **0.41 s** switched-ACC USB/SD power-cut window (#4).

use crate::integrity::{DoubleBufferLoad, IntegrityError, load_double_buffered, save_double_buffered};
use crate::schema::{
    CARPLAY_PAIRINGS_SCHEMA_V1, CarPlayPairingRegistry, SETTINGS_SCHEMA_V1, UserSettings,
};
use crate::storage::{
    DiscoveryConfig, StorageError, StorageMode, StoragePlatform, StoragePolicy, discover_storage,
};
use crate::vault::{
    VaultBinding, VaultError, VaultKind, VaultRestoreOutcome, VaultSyncOutcome,
    restore_vault_from_disk, sync_vault_to_disk,
};
use std::fmt;
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Filename for double-buffered user settings (`settings.glp` + `settings.glp.bak`).
pub const SETTINGS_FILENAME: &str = "settings.glp";

/// Filename for double-buffered CarPlay/HomeKit pairings (`carplay_pairings.glp` + `.bak`).
pub const CARPLAY_PAIRINGS_FILENAME: &str = "carplay_pairings.glp";

/// Maximum file size accepted for `settings.glp` (256 KiB).
pub const MAX_SETTINGS_BYTES: u64 = 256 * 1024;

/// Maximum file size accepted for `carplay_pairings.glp` (512 KiB).
pub const MAX_PAIRINGS_BYTES: u64 = 512 * 1024;

/// Measured Mazda Gen-1 switched-ACC USB hub / SD card power-cut window (Issue #4).
pub const ACC_OFF_USB_POWER_CUT_WINDOW: Duration = Duration::from_millis(410);

/// Default quiesce flush budget leaving ~160 ms safety margin before rail collapse at 410 ms.
pub const DEFAULT_ACC_OFF_QUIESCE_BUDGET: Duration = Duration::from_millis(250);

/// How an initial state file was loaded on startup.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoadStatus {
    /// Loaded cleanly from primary file.
    LoadedPrimary { generation: u64 },
    /// Primary was corrupt/missing; recovered automatically from `.bak`.
    RecoveredFromBackup {
        generation: u64,
        primary_error: String,
    },
    /// No file existed yet; initialized clean defaults.
    FreshDefaults,
    /// Primary and backup were both unreadable/corrupt; fell back cleanly to safe defaults.
    FallbackToDefaults { reason: String },
    /// Store opened in pure InMemory mode (no removable storage mounted).
    InMemoryDefaults,
}

/// Write lifecycle status for ACC-OFF power-cut protection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuiesceState {
    /// Normal ACC-ON driving operation; writes to removable storage allowed.
    Active,
    /// ACC-OFF quiesce in progress; new writes deferred to RAM.
    Quiescing,
    /// Removable storage flushed and remounted RO; reads/mutations continue in RAM safely.
    ReadOnlyQuiesced,
}

/// Result of saving settings or pairings.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WriteOutcome {
    /// Atomically committed + fsync'd to removable storage.
    Persisted { generation: u64 },
    /// Updated in memory only (no removable storage mounted — bench/sim fallback).
    InMemoryOnly,
    /// Updated in memory only because storage is quiesced read-only for ACC-OFF.
    DeferredQuiesced,
}

/// Summary produced by [`PersistManager::quiesce_for_power_loss`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QuiesceReport {
    pub elapsed: Duration,
    /// True if total quiesce duration finished inside Mazda's 410 ms ACC-OFF power-cut window.
    pub within_power_cut_window: bool,
    pub storage_was_persistent: bool,
    pub flushed_settings: bool,
    pub flushed_pairings: bool,
    pub synced_vaults: Vec<VaultKind>,
    pub skipped_due_to_budget: bool,
    pub filesystem_synced: bool,
    pub remounted_read_only: bool,
    pub warnings: Vec<String>,
}

/// Top-level persistence errors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PersistError {
    Validation(String),
    Integrity(IntegrityError),
    Storage(StorageError),
    Vault(VaultError),
}

impl fmt::Display for PersistError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Validation(s) => write!(f, "validation error: {s}"),
            Self::Integrity(e) => write!(f, "{e}"),
            Self::Storage(e) => write!(f, "{e}"),
            Self::Vault(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for PersistError {}

impl From<IntegrityError> for PersistError {
    fn from(e: IntegrityError) -> Self {
        Self::Integrity(e)
    }
}

impl From<StorageError> for PersistError {
    fn from(e: StorageError) -> Self {
        Self::Storage(e)
    }
}

impl From<VaultError> for PersistError {
    fn from(e: VaultError) -> Self {
        Self::Vault(e)
    }
}

/// Configuration for opening a [`PersistManager`].
#[derive(Debug, Clone, Default)]
pub struct PersistConfig {
    pub discovery: DiscoveryConfig,
    pub vaults: Vec<VaultBinding>,
}

impl PersistConfig {
    /// Configure for an explicit directory (ideal for desktop, simulator, and tests).
    pub fn for_explicit_dir(dir: impl Into<PathBuf>) -> Self {
        Self {
            discovery: DiscoveryConfig {
                policy: StoragePolicy::ExplicitDirectory,
                explicit_dir: Some(dir.into()),
                allow_auto_mount: false,
                ..DiscoveryConfig::default()
            },
            vaults: Vec::new(),
        }
    }

    /// Configure for pure in-memory operation (zero disk I/O).
    pub fn in_memory() -> Self {
        Self {
            discovery: DiscoveryConfig {
                policy: StoragePolicy::RemovableOnly,
                explicit_dir: None,
                candidate_mounts: Vec::new(),
                candidate_devices: Vec::new(),
                allow_auto_mount: false,
                ..DiscoveryConfig::default()
            },
            vaults: Vec::new(),
        }
    }

    pub fn with_vault(mut self, binding: VaultBinding) -> Self {
        self.vaults.push(binding);
        self
    }
}

/// Crash-safe persistent state store for Greenlight OS.
pub struct PersistManager {
    platform: Box<dyn StoragePlatform>,
    mode: StorageMode,
    quiesce_state: QuiesceState,
    settings: UserSettings,
    settings_gen: u64,
    settings_dirty: bool,
    settings_load_status: LoadStatus,
    pairings: CarPlayPairingRegistry,
    pairings_gen: u64,
    pairings_dirty: bool,
    pairings_load_status: LoadStatus,
    vaults: Vec<VaultBinding>,
}

impl PersistManager {
    /// Open the persistence manager using `cfg` and `platform`.
    ///
    /// Never fails on missing storage or corrupted files: missing removable storage
    /// gracefully activates `StorageMode::InMemory`, and corrupted files fall back to
    /// `.bak` or safe defaults while recording the exact [`LoadStatus`].
    pub fn open(cfg: PersistConfig, mut platform: Box<dyn StoragePlatform>) -> Self {
        let mode = discover_storage(&cfg.discovery, platform.as_mut());

        let (mut settings, settings_gen, settings_load_status) = match mode.data_dir() {
            None => (UserSettings::default(), 0, LoadStatus::InMemoryDefaults),
            Some(dir) => match load_double_buffered::<UserSettings>(
                dir,
                SETTINGS_FILENAME,
                SETTINGS_SCHEMA_V1,
                MAX_SETTINGS_BYTES,
            ) {
                Ok(DoubleBufferLoad::Primary { header, value }) => (
                    value,
                    header.generation,
                    LoadStatus::LoadedPrimary {
                        generation: header.generation,
                    },
                ),
                Ok(DoubleBufferLoad::RecoveredFromBackup {
                    header,
                    value,
                    primary_error,
                }) => (
                    value,
                    header.generation,
                    LoadStatus::RecoveredFromBackup {
                        generation: header.generation,
                        primary_error,
                    },
                ),
                Ok(DoubleBufferLoad::NotFound) => {
                    (UserSettings::default(), 0, LoadStatus::FreshDefaults)
                }
                Err(e) => (
                    UserSettings::default(),
                    0,
                    LoadStatus::FallbackToDefaults {
                        reason: e.to_string(),
                    },
                ),
            },
        };
        settings.sanitize();

        let (pairings, pairings_gen, pairings_load_status) = match mode.data_dir() {
            None => (
                CarPlayPairingRegistry::default(),
                0,
                LoadStatus::InMemoryDefaults,
            ),
            Some(dir) => match load_double_buffered::<CarPlayPairingRegistry>(
                dir,
                CARPLAY_PAIRINGS_FILENAME,
                CARPLAY_PAIRINGS_SCHEMA_V1,
                MAX_PAIRINGS_BYTES,
            ) {
                Ok(DoubleBufferLoad::Primary { header, value }) => match value.validate() {
                    Ok(()) => (
                        value,
                        header.generation,
                        LoadStatus::LoadedPrimary {
                            generation: header.generation,
                        },
                    ),
                    Err(reason) => (
                        CarPlayPairingRegistry::default(),
                        0,
                        LoadStatus::FallbackToDefaults { reason },
                    ),
                },
                Ok(DoubleBufferLoad::RecoveredFromBackup {
                    header,
                    value,
                    primary_error,
                }) => match value.validate() {
                    Ok(()) => (
                        value,
                        header.generation,
                        LoadStatus::RecoveredFromBackup {
                            generation: header.generation,
                            primary_error,
                        },
                    ),
                    Err(reason) => (
                        CarPlayPairingRegistry::default(),
                        0,
                        LoadStatus::FallbackToDefaults { reason },
                    ),
                },
                Ok(DoubleBufferLoad::NotFound) => (
                    CarPlayPairingRegistry::default(),
                    0,
                    LoadStatus::FreshDefaults,
                ),
                Err(e) => (
                    CarPlayPairingRegistry::default(),
                    0,
                    LoadStatus::FallbackToDefaults {
                        reason: e.to_string(),
                    },
                ),
            },
        };

        Self {
            platform,
            mode,
            quiesce_state: QuiesceState::Active,
            settings,
            settings_gen,
            settings_dirty: false,
            settings_load_status,
            pairings,
            pairings_gen,
            pairings_dirty: false,
            pairings_load_status,
            vaults: cfg.vaults,
        }
    }

    pub fn storage_mode(&self) -> &StorageMode {
        &self.mode
    }

    pub fn quiesce_state(&self) -> QuiesceState {
        self.quiesce_state
    }

    pub fn settings(&self) -> &UserSettings {
        &self.settings
    }

    pub fn settings_generation(&self) -> u64 {
        self.settings_gen
    }

    pub fn settings_dirty(&self) -> bool {
        self.settings_dirty
    }

    pub fn settings_load_status(&self) -> &LoadStatus {
        &self.settings_load_status
    }

    pub fn carplay_pairings(&self) -> &CarPlayPairingRegistry {
        &self.pairings
    }

    pub fn pairings_generation(&self) -> u64 {
        self.pairings_gen
    }

    pub fn pairings_load_status(&self) -> &LoadStatus {
        &self.pairings_load_status
    }

    pub fn vaults(&self) -> &[VaultBinding] {
        &self.vaults
    }

    /// Mutate user settings in memory (sanitized immediately) without hitting disk yet.
    ///
    /// Use this for high-frequency knob scrubs (volume / Night Trim brightness), then call
    /// [`Self::flush_settings`] after debounce or automatically during [`Self::quiesce_for_power_loss`].
    pub fn mutate_settings_deferred<F: FnOnce(&mut UserSettings)>(&mut self, f: F) {
        f(&mut self.settings);
        self.settings.sanitize();
        self.settings_dirty = true;
    }

    /// Mutate user settings and immediately commit atomically to removable storage.
    pub fn update_settings<F: FnOnce(&mut UserSettings)>(
        &mut self,
        f: F,
    ) -> Result<WriteOutcome, PersistError> {
        self.mutate_settings_deferred(f);
        self.flush_settings()
    }

    /// Reset user settings to clean defaults and persist immediately.
    pub fn reset_settings(&mut self) -> Result<WriteOutcome, PersistError> {
        self.settings = UserSettings::default();
        self.settings_dirty = true;
        self.flush_settings()
    }

    /// Flush dirty user settings atomically (`tmp -> fsync -> rename -> fsync(dir)` with `.bak`).
    pub fn flush_settings(&mut self) -> Result<WriteOutcome, PersistError> {
        if self.quiesce_state != QuiesceState::Active {
            return Ok(WriteOutcome::DeferredQuiesced);
        }
        let Some(dir) = self.mode.data_dir().map(PathBuf::from) else {
            self.settings_dirty = false;
            return Ok(WriteOutcome::InMemoryOnly);
        };
        if !self.settings_dirty && self.settings_gen > 0 {
            return Ok(WriteOutcome::Persisted {
                generation: self.settings_gen,
            });
        }
        let next_gen = self.settings_gen.saturating_add(1);
        let hdr = save_double_buffered(
            &dir,
            SETTINGS_FILENAME,
            SETTINGS_SCHEMA_V1,
            next_gen,
            &self.settings,
            0o644,
            MAX_SETTINGS_BYTES,
        )?;
        self.settings_gen = hdr.generation;
        self.settings_dirty = false;
        Ok(WriteOutcome::Persisted {
            generation: hdr.generation,
        })
    }

    /// Mutate structured CarPlay/HomeKit pairings, validate keys, and commit atomically (`0600`).
    pub fn update_carplay_pairings<F>(&mut self, f: F) -> Result<WriteOutcome, PersistError>
    where
        F: FnOnce(&mut CarPlayPairingRegistry) -> Result<(), String>,
    {
        let mut candidate = self.pairings.clone();
        f(&mut candidate).map_err(PersistError::Validation)?;
        candidate.validate().map_err(PersistError::Validation)?;
        self.pairings = candidate;
        self.pairings_dirty = true;
        self.flush_carplay_pairings()
    }

    /// Flush dirty CarPlay/HomeKit pairings atomically (`0600` + `.bak`).
    pub fn flush_carplay_pairings(&mut self) -> Result<WriteOutcome, PersistError> {
        if self.quiesce_state != QuiesceState::Active {
            return Ok(WriteOutcome::DeferredQuiesced);
        }
        let Some(dir) = self.mode.data_dir().map(PathBuf::from) else {
            self.pairings_dirty = false;
            return Ok(WriteOutcome::InMemoryOnly);
        };
        let next_gen = self.pairings_gen.saturating_add(1);
        let hdr = save_double_buffered(
            &dir,
            CARPLAY_PAIRINGS_FILENAME,
            CARPLAY_PAIRINGS_SCHEMA_V1,
            next_gen,
            &self.pairings,
            0o600,
            MAX_PAIRINGS_BYTES,
        )?;
        self.pairings_gen = hdr.generation;
        self.pairings_dirty = false;
        Ok(WriteOutcome::Persisted {
            generation: hdr.generation,
        })
    }

    /// Register a runtime key/pairing vault binding (e.g. BlueZ or CarPlay/HomeKit).
    pub fn register_vault(&mut self, binding: VaultBinding) {
        if let Some(existing) = self.vaults.iter_mut().find(|v| v.kind == binding.kind) {
            *existing = binding;
        } else {
            self.vaults.push(binding);
        }
    }

    /// Restore all registered key vaults from removable storage into volatile runtime dirs.
    ///
    /// Intended to be invoked during early boot BEFORE `bluetoothd` and CarPlay start.
    /// In `InMemory` mode, returns `NoPersistedVault` cleanly without touching disk.
    pub fn restore_all_vaults(&self) -> Result<Vec<VaultRestoreOutcome>, PersistError> {
        let Some(dir) = self.mode.data_dir() else {
            return Ok(self
                .vaults
                .iter()
                .map(|b| VaultRestoreOutcome::NoPersistedVault {
                    vault: b.kind.clone(),
                })
                .collect());
        };
        let mut results = Vec::with_capacity(self.vaults.len());
        for b in &self.vaults {
            results.push(restore_vault_from_disk(dir, b)?);
        }
        Ok(results)
    }

    /// Atomically sync all registered runtime key vaults to removable storage.
    pub fn sync_all_vaults(&self) -> Result<Vec<VaultSyncOutcome>, PersistError> {
        if self.quiesce_state != QuiesceState::Active {
            return Ok(Vec::new());
        }
        let Some(dir) = self.mode.data_dir() else {
            return Ok(Vec::new());
        };
        let mut results = Vec::with_capacity(self.vaults.len());
        for b in &self.vaults {
            results.push(sync_vault_to_disk(dir, b)?);
        }
        Ok(results)
    }

    /// Execute the bounded ACC-OFF read-only quiesce sequence for Mazda Gen-1's
    /// **0.41 s** switched-ACC USB/SD power-cut window (Issue #4).
    ///
    /// Order of operations:
    /// 1. Transition to `Quiescing` (blocks new disk writes).
    /// 2. If within `budget`: flush dirty settings & dirty CarPlay pairings.
    /// 3. If within `budget`: sync changed runtime vaults (BlueZ / CarPlay keys).
    /// 4. Call `sync_filesystem(data_dir)` (`syncfs`).
    /// 5. Call `remount_read_only(mount_point)` (`MS_REMOUNT | MS_RDONLY`) if mount-backed.
    /// 6. Transition to `ReadOnlyQuiesced` (reads & RAM mutations remain safe).
    pub fn quiesce_for_power_loss(&mut self, budget: Duration) -> QuiesceReport {
        let started = Instant::now();
        let mut warnings = Vec::new();
        let mut flushed_settings = false;
        let mut flushed_pairings = false;
        let mut synced_vaults = Vec::new();
        let mut skipped_due_to_budget = false;

        if self.quiesce_state == QuiesceState::ReadOnlyQuiesced {
            return QuiesceReport {
                elapsed: started.elapsed(),
                within_power_cut_window: true,
                storage_was_persistent: self.mode.is_persistent(),
                flushed_settings: false,
                flushed_pairings: false,
                synced_vaults,
                skipped_due_to_budget: false,
                filesystem_synced: true,
                remounted_read_only: self.mode.mount_point().is_some(),
                warnings,
            };
        }

        self.quiesce_state = QuiesceState::Quiescing;

        let Some(data_dir) = self.mode.data_dir().map(PathBuf::from) else {
            self.quiesce_state = QuiesceState::ReadOnlyQuiesced;
            let elapsed = started.elapsed();
            return QuiesceReport {
                elapsed,
                within_power_cut_window: elapsed <= ACC_OFF_USB_POWER_CUT_WINDOW,
                storage_was_persistent: false,
                flushed_settings: false,
                flushed_pairings: false,
                synced_vaults,
                skipped_due_to_budget: false,
                filesystem_synced: false,
                remounted_read_only: false,
                warnings,
            };
        };

        // 1. Flush dirty settings if within budget.
        if self.settings_dirty {
            if started.elapsed() < budget {
                let next_gen = self.settings_gen.saturating_add(1);
                match save_double_buffered(
                    &data_dir,
                    SETTINGS_FILENAME,
                    SETTINGS_SCHEMA_V1,
                    next_gen,
                    &self.settings,
                    0o644,
                    MAX_SETTINGS_BYTES,
                ) {
                    Ok(hdr) => {
                        self.settings_gen = hdr.generation;
                        self.settings_dirty = false;
                        flushed_settings = true;
                    }
                    Err(e) => warnings.push(format!("settings flush failed: {e}")),
                }
            } else {
                skipped_due_to_budget = true;
                warnings.push("skipped dirty settings flush: quiesce budget exhausted".to_string());
            }
        }

        // 2. Flush dirty CarPlay pairings if within budget.
        if self.pairings_dirty {
            if started.elapsed() < budget {
                let next_gen = self.pairings_gen.saturating_add(1);
                match save_double_buffered(
                    &data_dir,
                    CARPLAY_PAIRINGS_FILENAME,
                    CARPLAY_PAIRINGS_SCHEMA_V1,
                    next_gen,
                    &self.pairings,
                    0o600,
                    MAX_PAIRINGS_BYTES,
                ) {
                    Ok(hdr) => {
                        self.pairings_gen = hdr.generation;
                        self.pairings_dirty = false;
                        flushed_pairings = true;
                    }
                    Err(e) => warnings.push(format!("pairings flush failed: {e}")),
                }
            } else {
                skipped_due_to_budget = true;
                warnings.push("skipped dirty pairings flush: quiesce budget exhausted".to_string());
            }
        }

        // 3. Sync changed runtime vaults (BlueZ / CarPlay) while budget remains.
        for binding in &self.vaults {
            if started.elapsed() >= budget {
                skipped_due_to_budget = true;
                warnings.push(format!(
                    "skipped vault `{}` sync: quiesce budget exhausted",
                    binding.kind
                ));
                continue;
            }
            match sync_vault_to_disk(&data_dir, binding) {
                Ok(VaultSyncOutcome::Synced { vault, .. }) => synced_vaults.push(vault),
                Ok(VaultSyncOutcome::Unchanged { .. })
                | Ok(VaultSyncOutcome::RuntimeEmpty { .. }) => {}
                Err(e) => warnings.push(format!("vault `{}` sync failed: {e}", binding.kind)),
            }
        }

        // 4. Always flush filesystem page cache (`syncfs`) BEFORE remounting read-only.
        let filesystem_synced = match self.platform.sync_filesystem(&data_dir) {
            Ok(()) => true,
            Err(e) => {
                warnings.push(format!("syncfs failed: {e}"));
                false
            }
        };

        // 5. Remount backing removable mountpoint read-only (`MS_REMOUNT | MS_RDONLY`).
        let remounted_read_only = match self.mode.mount_point().map(PathBuf::from) {
            Some(mp) => match self.platform.remount_read_only(&mp) {
                Ok(()) => true,
                Err(e) => {
                    warnings.push(format!("remount RO failed for {}: {e}", mp.display()));
                    false
                }
            },
            None => false,
        };

        self.quiesce_state = QuiesceState::ReadOnlyQuiesced;
        let elapsed = started.elapsed();

        QuiesceReport {
            elapsed,
            within_power_cut_window: elapsed <= ACC_OFF_USB_POWER_CUT_WINDOW,
            storage_was_persistent: true,
            flushed_settings,
            flushed_pairings,
            synced_vaults,
            skipped_due_to_budget,
            filesystem_synced,
            remounted_read_only,
            warnings,
        }
    }

    /// Re-enable writable persistence (e.g., if driver switches ACC back ON before VIP sleep).
    pub fn resume_writable(&mut self) -> Result<(), PersistError> {
        if self.quiesce_state == QuiesceState::Active {
            return Ok(());
        }
        if let Some(mp) = self.mode.mount_point().map(PathBuf::from) {
            self.platform.remount_read_write(&mp)?;
        }
        self.quiesce_state = QuiesceState::Active;
        Ok(())
    }

    /// Access underlying platform (useful in tests to inspect recorded storage ops).
    pub fn platform(&self) -> &dyn StoragePlatform {
        self.platform.as_ref()
    }
}
