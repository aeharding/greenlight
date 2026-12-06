//! Non-blocking Persistent State & 0.41 s ACC-OFF Quiesce Coordinator for `greenlightd` (#27).
//!
//! Bridges `greenlight-persist` (`GL_DATA p4`) into `greenlight-daemon` without EVER stalling
//! the 60 Hz DRM/KMS compositor, 400 ms `DO_WDI` hardware watchdog, or 0 ms FMVSS 111 Reverse:
//! - Background `gl-persist-worker` thread owns all normal disk I/O (`settings.glp`,
//!   `carplay_pairings.glp`, `bluez.vault`, `carplay-homekit.vault`, per-car CSPRNG Wi-Fi PSK,
//!   and `resume_writable()` on ACC OFF -> ON bounces).
//! - High-frequency mutations (volume knob, Night Trim slider, manual FM tune) coalesce and
//!   debounce (`DEFAULT_DEBOUNCE = 1500 ms`) while discrete settings, presets, and pairing
//!   changes flush immediately on the background worker.
//! - On `PowerEvent::AccChanged { on: false }` / `ShutdownRequested`, [`PersistRuntime::trigger_acc_off_quiesce`]
//!   returns in `< 0.1 ms` and immediately spawns an isolated `gl-persist-quiesce` worker via
//!   [`spawn_quiesce_mounted_only_with_pending`] (`<= 250 ms` budget, well inside Mazda Gen-1's
//!   `410 ms` switched-ACC USB/SD power cut).
//! - Pure-Rust, zero-`unsafe` POSIX timezone clock formatter (`local_hm_for_timezone`) applies
//!   persisted `UserSettings.display.timezone` without mutating process env across threads.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_persist::{
    AccessMode, DEFAULT_ACC_OFF_QUIESCE_BUDGET, DEFAULT_BLUEZ_RUNTIME_DIR,
    DEFAULT_CARPLAY_RUNTIME_DIR, DiscoveryConfig, PairedController, PendingQuiesceState,
    PersistConfig, PersistManager, QuiesceReport, QuiesceTask, StorageMode, StoragePlatform,
    StoragePolicy, UserSettings, VaultBinding, VaultKind, WriteOutcome, atomic_write_file,
    native_storage_platform, sanitize_timezone, spawn_quiesce_mounted_only_with_pending,
    zeroize_string,
};
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// Default debounce window for high-frequency knob/slider writes (volume, Night Trim, FM tune).
pub const DEFAULT_DEBOUNCE: Duration = Duration::from_millis(1_500);

/// Default runtime path for the `0600` per-car CarPlay Wi-Fi WPA2-PSK passphrase file.
pub const DEFAULT_WIFI_PSK_RUNTIME_PATH: &str = "/run/greenlight/wifi-psk";

/// Maximum duration to retry late-mount `GL_DATA` (`p4`) discovery after T=0 daemon start
/// while USB hub enumeration completes on Mazda Gen-1.
const LATE_MOUNT_RETRY_INTERVAL: Duration = Duration::from_millis(500);
const LATE_MOUNT_MAX_ATTEMPTS: u32 = 30;

/// Factory creating fresh `StoragePlatform` instances for `gl-persist-worker` and isolated
/// `gl-persist-quiesce` threads (enables deterministic mock injection in cross-platform tests).
pub type PlatformFactory = Arc<dyn Fn() -> Box<dyn StoragePlatform> + Send + Sync>;

/// Configuration for [`PersistRuntime`].
#[derive(Clone)]
pub struct PersistRuntimeConfig {
    pub persist: PersistConfig,
    pub debounce: Duration,
    pub quiesce_budget: Duration,
    pub wifi_psk_out_path: Option<PathBuf>,
    pub enable_late_mount_probe: bool,
}

impl Default for PersistRuntimeConfig {
    fn default() -> Self {
        Self::for_cmu_from_env()
    }
}

impl PersistRuntimeConfig {
    /// Production CMU configuration honoring optional `GREENLIGHT_DATA_DIR` / `GREENLIGHT_DATA_EXPLICIT`.
    pub fn for_cmu_from_env() -> Self {
        let explicit_dir = std::env::var("GREENLIGHT_DATA_DIR")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from);
        let explicit_policy = std::env::var("GREENLIGHT_DATA_EXPLICIT")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        let policy = if explicit_dir.is_some() && explicit_policy {
            StoragePolicy::ExplicitDirectory
        } else {
            StoragePolicy::RemovableOnly
        };
        let bluez_dir = std::env::var("GREENLIGHT_BLUEZ_DIR")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_BLUEZ_RUNTIME_DIR));
        let carplay_dir = std::env::var("GREENLIGHT_CARPLAY_DIR")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_CARPLAY_RUNTIME_DIR));

        Self {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir,
                    allow_auto_mount: policy == StoragePolicy::RemovableOnly,
                    ..DiscoveryConfig::default()
                },
                vaults: vec![
                    VaultBinding::bluez(bluez_dir),
                    VaultBinding::carplay_homekit(carplay_dir),
                ],
            },
            debounce: DEFAULT_DEBOUNCE,
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: Some(PathBuf::from(DEFAULT_WIFI_PSK_RUNTIME_PATH)),
            enable_late_mount_probe: policy == StoragePolicy::RemovableOnly,
        }
    }

    /// Explicit-directory configuration for deterministic desktop/simulator/unit tests.
    #[cfg(test)]
    pub fn for_explicit_dir(dir: impl Into<PathBuf>) -> Self {
        Self {
            persist: PersistConfig::for_explicit_dir(dir),
            debounce: Duration::from_millis(40),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: false,
        }
    }

    /// Pure in-memory configuration (zero disk I/O; ideal for bench/sim without SD `p4`).
    #[cfg(test)]
    pub fn in_memory() -> Self {
        Self {
            persist: PersistConfig::in_memory(),
            debounce: Duration::from_millis(40),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: false,
        }
    }
}

struct ActiveQuiesce {
    quiesce_gen: u64,
    task: QuiesceTask,
    flushed_settings_rev: Option<u64>,
    flushed_pairings_rev: Option<u64>,
}

struct PersistShared {
    settings: UserSettings,
    settings_rev: u64,
    settings_gen: u64,
    settings_dirty: bool,
    settings_flush_at: Option<Instant>,
    user_mutated_settings: bool,

    pairings: greenlight_persist::CarPlayPairingRegistry,
    pairings_rev: u64,
    pairings_gen: u64,
    pairings_dirty: bool,

    vault_sync_pending: bool,
    vaults_to_clear: VecDeque<VaultKind>,
    ensure_wifi_psk_pending: bool,

    storage_mode: StorageMode,
    quiesced: bool,
    quiesce_gen: u64,
    active_quiesce: Option<ActiveQuiesce>,
    stale_quiesce_tasks: Vec<QuiesceTask>,
    pending_worker_quiesce_sync: Option<QuiesceReport>,
    completed_quiesce_reports: VecDeque<QuiesceReport>,
    resume_requested: bool,
    late_hydrated_settings: Option<UserSettings>,
    last_resume_error: Option<String>,
    worker_writes_completed: u64,
    worker_resumes_completed: u64,
    worker_busy: bool,
    shutdown: bool,
}

/// Thread-safe, zero-stall persistence runtime shared between `greenlightd`'s VIP SPI thread
/// and 60 Hz Kodo compositor loop.
pub struct PersistRuntime {
    cfg: PersistRuntimeConfig,
    platform_factory: PlatformFactory,
    shared: Mutex<PersistShared>,
    cvar: Condvar,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl PersistRuntime {
    /// Start the persistence runtime using native OS storage discovery (gracefully falling back
    /// to `StorageMode::InMemory` when no removable SD/USB `p4` partition is present).
    pub fn start_native(cfg: PersistRuntimeConfig) -> Arc<Self> {
        Self::start_with_factory(cfg, Arc::new(native_storage_platform))
    }

    /// Start the persistence runtime with a custom [`PlatformFactory`] (for deterministic tests).
    pub fn start_with_factory(
        cfg: PersistRuntimeConfig,
        platform_factory: PlatformFactory,
    ) -> Arc<Self> {
        let mgr = PersistManager::open(cfg.persist.clone(), (platform_factory)());
        let initial_mode = mgr.storage_mode().clone();
        let initial_settings = mgr.settings().clone();
        let initial_settings_gen = mgr.settings_generation();
        let initial_pairings = mgr.carplay_pairings().clone();
        let initial_pairings_gen = mgr.pairings_generation();

        println!(
            "GREENLIGHT_PERSIST_INIT: mode={:?} settings_load={:?} pairings_load={:?} controllers={}",
            initial_mode,
            mgr.settings_load_status(),
            mgr.pairings_load_status(),
            initial_pairings.controllers.len()
        );

        let shared = PersistShared {
            settings: initial_settings,
            settings_rev: 0,
            settings_gen: initial_settings_gen,
            settings_dirty: false,
            settings_flush_at: None,
            user_mutated_settings: false,
            pairings: initial_pairings,
            pairings_rev: 0,
            pairings_gen: initial_pairings_gen,
            pairings_dirty: false,
            vault_sync_pending: false,
            vaults_to_clear: VecDeque::new(),
            ensure_wifi_psk_pending: cfg.wifi_psk_out_path.is_some(),
            storage_mode: initial_mode,
            quiesced: false,
            quiesce_gen: 0,
            active_quiesce: None,
            stale_quiesce_tasks: Vec::new(),
            pending_worker_quiesce_sync: None,
            completed_quiesce_reports: VecDeque::new(),
            resume_requested: false,
            late_hydrated_settings: None,
            last_resume_error: None,
            worker_writes_completed: 0,
            worker_resumes_completed: 0,
            worker_busy: false,
            shutdown: false,
        };

        let rt = Arc::new(Self {
            cfg,
            platform_factory,
            shared: Mutex::new(shared),
            cvar: Condvar::new(),
            worker: Mutex::new(None),
        });

        let bg = Arc::clone(&rt);
        match thread::Builder::new()
            .name("gl-persist-worker".to_string())
            .spawn(move || bg.worker_loop(mgr))
        {
            Ok(handle) => {
                if let Ok(mut guard) = rt.worker.lock() {
                    *guard = Some(handle);
                }
            }
            Err(e) => {
                eprintln!("GREENLIGHT_PERSIST_WORKER_SPAWN_ERR: {e}");
            }
        }

        rt
    }

    /// Snapshot of currently loaded `UserSettings` (O(1), never blocks on disk).
    pub fn settings_snapshot(&self) -> UserSettings {
        self.shared
            .lock()
            .map(|g| g.settings.clone())
            .unwrap_or_default()
    }

    /// Snapshot of currently loaded `CarPlayPairingRegistry` (O(1), never blocks on disk).
    #[cfg(test)]
    pub fn pairings_snapshot(&self) -> greenlight_persist::CarPlayPairingRegistry {
        self.shared
            .lock()
            .map(|g| g.pairings.clone())
            .unwrap_or_default()
    }

    /// Snapshot of the current storage mode (`Persistent` vs `InMemory`).
    #[cfg(test)]
    pub fn storage_mode(&self) -> StorageMode {
        self.shared
            .lock()
            .map(|g| g.storage_mode.clone())
            .unwrap_or_else(|_| StorageMode::InMemory {
                reason: "persist state lock poisoned".to_string(),
            })
    }

    /// Take late-hydrated `UserSettings` if `GL_DATA` (`p4`) finished mounting after T=0 start
    /// before the user mutated any settings in RAM (O(1), zero-alloc on `None`).
    pub fn take_late_hydrated_settings(&self) -> Option<UserSettings> {
        self.shared
            .lock()
            .ok()
            .and_then(|mut g| g.late_hydrated_settings.take())
    }

    /// Mutate `UserSettings` in RAM and schedule an immediate atomic `GLP1` commit on the
    /// background worker (for discrete settings toggles, presets, timezone, Commander mode).
    pub fn mutate_settings_immediate<F>(&self, f: F)
    where
        F: FnOnce(&mut UserSettings),
    {
        self.mutate_settings_inner(f, Duration::ZERO);
    }

    /// Mutate `UserSettings` in RAM and arm/reset the debounce timer (`cfg.debounce`) before
    /// committing to disk (for high-frequency volume knob, Night Trim slider, and FM fine-tune).
    /// Any pending debounced state is STILL flushed immediately on ACC-OFF quiesce!
    pub fn mutate_settings_debounced<F>(&self, f: F)
    where
        F: FnOnce(&mut UserSettings),
    {
        self.mutate_settings_inner(f, self.cfg.debounce);
    }

    fn mutate_settings_inner<F>(&self, f: F, delay: Duration)
    where
        F: FnOnce(&mut UserSettings),
    {
        let Ok(mut g) = self.shared.lock() else {
            return;
        };
        let mut candidate = g.settings.clone();
        f(&mut candidate);
        candidate.sanitize();
        if candidate == g.settings {
            return;
        }
        g.settings = candidate;
        g.settings_rev = g.settings_rev.saturating_add(1);
        g.settings_dirty = true;
        g.user_mutated_settings = true;
        g.late_hydrated_settings = None;

        let target = Instant::now() + delay;
        // Immediate writes pull forward any pending debounced deadline; debounced writes push
        // out a debounced deadline without delaying an already-immediate write unless both are debounced.
        g.settings_flush_at = match (g.settings_flush_at, delay.is_zero()) {
            (_, true) => Some(target),
            (Some(existing), false) if existing <= Instant::now() => Some(existing),
            (_, false) => Some(target),
        };
        self.cvar.notify_all();
    }

    /// Record or update a paired CarPlay/HomeKit controller atomically (`0600`) and sync
    /// runtime BlueZ & CarPlay key vaults onto `GL_DATA`.
    pub fn record_carplay_pairing(&self, ctrl: PairedController) -> Result<(), String> {
        let Ok(mut g) = self.shared.lock() else {
            return Err("persist mutex poisoned".to_string());
        };
        let mut candidate = g.pairings.clone();
        candidate.upsert_controller(ctrl)?;
        candidate.validate()?;
        candidate.normalize();
        g.pairings = candidate;
        g.pairings_rev = g.pairings_rev.saturating_add(1);
        g.pairings_dirty = true;
        g.vault_sync_pending = true;
        self.cvar.notify_all();
        Ok(())
    }

    /// Touch `last_seen_epoch_s` for an active paired CarPlay device (if matched by `device_name`)
    /// and schedule a non-blocking vault sync so newly bonded BlueZ/CarPlay keys are captured.
    pub fn on_carplay_session_connected(&self, device_name: Option<&str>, epoch_s: u64) {
        let Ok(mut g) = self.shared.lock() else {
            return;
        };
        if let Some(name) = device_name
            && !name.trim().is_empty()
            && let Some(ctrl) = g
                .pairings
                .controllers
                .iter_mut()
                .find(|c| c.device_name.as_deref() == Some(name))
        {
            ctrl.last_seen_epoch_s = epoch_s;
            g.pairings_rev = g.pairings_rev.saturating_add(1);
            g.pairings_dirty = true;
        }
        g.vault_sync_pending = true;
        self.cvar.notify_all();
    }

    /// Remove a paired CarPlay/HomeKit controller by `controller_id` and persist atomically.
    /// When the **last** paired controller is removed, automatically invokes `clear_vault(CarPlayHomeKit)`
    /// so removed pairings are never resurrected on the next boot!
    pub fn remove_carplay_pairing(&self, controller_id: &str) -> bool {
        let Ok(mut g) = self.shared.lock() else {
            return false;
        };
        let removed = g.pairings.remove_controller(controller_id);
        if !removed {
            return false;
        }
        g.pairings_rev = g.pairings_rev.saturating_add(1);
        g.pairings_dirty = true;
        if g.pairings.controllers.is_empty() {
            Self::enqueue_clear_vault_locked(&mut g, VaultKind::CarPlayHomeKit);
        } else {
            g.vault_sync_pending = true;
        }
        self.cvar.notify_all();
        true
    }

    /// Remove ALL paired CarPlay/HomeKit controllers and explicitly clear `carplay-homekit.vault`.
    pub fn clear_all_carplay_pairings(&self) {
        let Ok(mut g) = self.shared.lock() else {
            return;
        };
        if !g.pairings.controllers.is_empty() {
            g.pairings.controllers.clear();
            g.pairings_rev = g.pairings_rev.saturating_add(1);
            g.pairings_dirty = true;
        }
        Self::enqueue_clear_vault_locked(&mut g, VaultKind::CarPlayHomeKit);
        self.cvar.notify_all();
    }

    /// Handle Bluetooth pairing/unpairing state change: syncs `bluez.vault` when bonded devices
    /// remain, or calls `clear_vault(VaultKind::Bluez)` when the last bonded device is removed!
    pub fn on_bluetooth_bond_change(&self, remaining_bonded_devices: usize) {
        let Ok(mut g) = self.shared.lock() else {
            return;
        };
        if remaining_bonded_devices == 0 {
            Self::enqueue_clear_vault_locked(&mut g, VaultKind::Bluez);
        } else {
            g.vault_sync_pending = true;
        }
        self.cvar.notify_all();
    }

    /// Request a non-blocking sync of BlueZ and CarPlay runtime key vaults to `GL_DATA`.
    pub fn request_vault_sync(&self) {
        if let Ok(mut g) = self.shared.lock() {
            g.vault_sync_pending = true;
            self.cvar.notify_all();
        }
    }

    fn enqueue_clear_vault_locked(g: &mut PersistShared, kind: VaultKind) {
        if !g.vaults_to_clear.contains(&kind) {
            g.vaults_to_clear.push_back(kind);
        }
    }

    /// Non-blocking `< 0.1 ms` ACC-OFF / `ShutdownRequested` quiesce trigger (FMVSS 111 & `DO_WDI` safe).
    ///
    /// Immediately stops new background writes and spawns an isolated `gl-persist-quiesce` worker
    /// via [`spawn_quiesce_mounted_only_with_pending`] (`<= 250 ms` budget) to flush any pending
    /// debounced settings/pairings + changed vaults, run `syncfs`, and remount `GL_DATA` `MS_RDONLY`
    /// well inside Mazda Gen-1's `0.41 s` (410 ms) switched-ACC USB/SD power-cut window.
    ///
    /// Returns `true` if a new quiesce worker was launched (`false` if already quiesced).
    pub fn trigger_acc_off_quiesce(&self) -> bool {
        let (qgen, pending, settings_rev_snapshot, pairings_rev_snapshot) = {
            let Ok(mut g) = self.shared.lock() else {
                return false;
            };
            if g.quiesced {
                return false;
            }
            g.quiesced = true;
            g.resume_requested = false;
            g.quiesce_gen = g.quiesce_gen.saturating_add(1);
            let qgen = g.quiesce_gen;
            let (pending_settings, s_rev) = if g.settings_dirty {
                (Some((g.settings.clone(), g.settings_gen)), Some(g.settings_rev))
            } else {
                (None, None)
            };
            let (pending_pairings, p_rev) = if g.pairings_dirty {
                (Some((g.pairings.clone(), g.pairings_gen)), Some(g.pairings_rev))
            } else {
                (None, None)
            };
            let pending = PendingQuiesceState {
                settings: pending_settings,
                pairings: pending_pairings,
            };
            self.cvar.notify_all();
            (qgen, pending, s_rev, p_rev)
        };

        let platform = (self.platform_factory)();
        match spawn_quiesce_mounted_only_with_pending(
            self.cfg.persist.clone(),
            platform,
            self.cfg.quiesce_budget,
            pending,
        ) {
            Ok(task) => {
                if let Ok(mut g) = self.shared.lock() {
                    if g.quiesce_gen == qgen && g.quiesced {
                        g.active_quiesce = Some(ActiveQuiesce {
                            quiesce_gen: qgen,
                            task,
                            flushed_settings_rev: settings_rev_snapshot,
                            flushed_pairings_rev: pairings_rev_snapshot,
                        });
                    } else {
                        // ACC already bounced back ON before spawn completed: hand task to worker
                        // so ResumeWritable awaits it cleanly before calling remount_read_write!
                        g.stale_quiesce_tasks.push(task);
                    }
                    self.cvar.notify_all();
                }
                true
            }
            Err(e) => {
                eprintln!("GREENLIGHT_PERSIST_QUIESCE_SPAWN_ERR: {e}");
                false
            }
        }
    }

    /// Non-blocking `< 0.1 ms` ACC OFF -> ON bounce handler: requests `resume_writable()` on the
    /// background worker (after awaiting any in-flight quiesce completion) and flushes any
    /// deferred in-memory writes once RW persistence is restored.
    pub fn trigger_acc_on_resume(&self) -> bool {
        let Ok(mut g) = self.shared.lock() else {
            return false;
        };
        if !g.quiesced {
            return false;
        }
        g.quiesced = false;
        g.resume_requested = true;
        g.quiesce_gen = g.quiesce_gen.saturating_add(1);
        self.cvar.notify_all();
        true
    }

    /// Non-blocking poll for any completed `gl-persist-quiesce` report (safe to call on VIP/UI).
    pub fn poll_quiesce_report(&self) -> Option<QuiesceReport> {
        let Ok(mut g) = self.shared.lock() else {
            return None;
        };
        if let Some(active) = g.active_quiesce.as_ref()
            && let Ok(report) = active.task.try_recv()
        {
            let active = g.active_quiesce.take().unwrap();
            Self::record_quiesce_completion_locked(&mut g, active, report);
            self.cvar.notify_all();
        }
        g.completed_quiesce_reports.pop_front()
    }

    /// Returns `true` if no ACC-OFF quiesce task is currently in flight (O(1), non-blocking).
    pub fn is_quiesce_idle(&self) -> bool {
        let _ = self.poll_quiesce_report();
        self.shared
            .lock()
            .map(|g| g.active_quiesce.is_none())
            .unwrap_or(true)
    }

    fn record_quiesce_completion_locked(
        g: &mut PersistShared,
        active: ActiveQuiesce,
        report: QuiesceReport,
    ) {
        if report.flushed_settings {
            g.settings_gen = g.settings_gen.saturating_add(1);
            if active.flushed_settings_rev == Some(g.settings_rev) {
                g.settings_dirty = false;
                g.settings_flush_at = None;
            }
        }
        if report.flushed_pairings {
            g.pairings_gen = g.pairings_gen.saturating_add(1);
            if active.flushed_pairings_rev == Some(g.pairings_rev) {
                g.pairings_dirty = false;
            }
        }
        if active.quiesce_gen == g.quiesce_gen || g.resume_requested {
            g.pending_worker_quiesce_sync = Some(report.clone());
        }
        if g.completed_quiesce_reports.len() >= 8 {
            let _ = g.completed_quiesce_reports.pop_front();
        }
        g.completed_quiesce_reports.push_back(report);
    }

    /// Wait until background worker completes all currently queued writes & resumes (test helper).
    #[cfg(test)]
    pub fn wait_until_synced(&self, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        let Ok(mut g) = self.shared.lock() else {
            return false;
        };
        while Instant::now() < deadline {
            if let Some(active) = g.active_quiesce.as_ref()
                && let Ok(report) = active.task.try_recv()
            {
                let active = g.active_quiesce.take().unwrap();
                Self::record_quiesce_completion_locked(&mut g, active, report);
                self.cvar.notify_all();
            }
            let work_left = g.worker_busy
                || (!g.quiesced
                    && (g.settings_dirty
                        || g.pairings_dirty
                        || g.vault_sync_pending
                        || !g.vaults_to_clear.is_empty()
                        || g.ensure_wifi_psk_pending
                        || g.resume_requested))
                || g.active_quiesce.is_some()
                || g.pending_worker_quiesce_sync.is_some();
            if !work_left {
                return true;
            }
            let rem = deadline.saturating_duration_since(Instant::now());
            let wait = rem.min(Duration::from_millis(10));
            let res = self.cvar.wait_timeout(g, wait);
            g = match res {
                Ok((guard, _)) => guard,
                Err(_) => return false,
            };
        }
        false
    }

    #[cfg(test)]
    pub fn telemetry_counts(&self) -> (u64, u64, Option<String>) {
        self.shared
            .lock()
            .map(|g| {
                (
                    g.worker_writes_completed,
                    g.worker_resumes_completed,
                    g.last_resume_error.clone(),
                )
            })
            .unwrap_or((0, 0, None))
    }

    fn worker_loop(self: Arc<Self>, mut mgr: PersistManager) {
        let mut late_mount_attempts = 0u32;
        let mut next_late_probe = Instant::now() + LATE_MOUNT_RETRY_INTERVAL;

        loop {
            enum WorkerAction {
                Shutdown,
                ApplyQuiesceSync(QuiesceReport),
                ResumeWritable {
                    inflight: Option<ActiveQuiesce>,
                    stale: Vec<QuiesceTask>,
                },
                EnsureWifiPsk,
                FlushSettings {
                    settings: UserSettings,
                    rev: u64,
                },
                FlushPairings {
                    pairings: greenlight_persist::CarPlayPairingRegistry,
                    rev: u64,
                },
                ClearVault(VaultKind),
                SyncVaults,
                ProbeLateMount,
            }

            let action = {
                let Ok(mut g) = self.shared.lock() else {
                    break;
                };
                g.worker_busy = false;
                self.cvar.notify_all();
                let next = loop {
                    if g.shutdown {
                        break WorkerAction::Shutdown;
                    }
                    // 1. Synchronize any completed external quiesce report into PersistManager first!
                    if let Some(rep) = g.pending_worker_quiesce_sync.take() {
                        break WorkerAction::ApplyQuiesceSync(rep);
                    }
                    // 2. Handle ACC OFF -> ON resume_writable() (awaiting any in-flight quiesce task!)
                    if g.resume_requested && !g.quiesced {
                        g.resume_requested = false;
                        let inflight = g.active_quiesce.take();
                        let stale = std::mem::take(&mut g.stale_quiesce_tasks);
                        break WorkerAction::ResumeWritable { inflight, stale };
                    }
                    // 3. While quiesced for ACC OFF, never perform normal writes.
                    if g.quiesced {
                        let Ok((guard, _)) =
                            self.cvar.wait_timeout(g, Duration::from_millis(50))
                        else {
                            return;
                        };
                        g = guard;
                        continue;
                    }
                    // 4. Ensure per-car CSPRNG Wi-Fi WPA2-PSK passphrase & 0600 file
                    if g.ensure_wifi_psk_pending {
                        g.ensure_wifi_psk_pending = false;
                        break WorkerAction::EnsureWifiPsk;
                    }
                    // 5. Explicit vault clears (e.g. last paired device removed!)
                    if let Some(kind) = g.vaults_to_clear.pop_front() {
                        break WorkerAction::ClearVault(kind);
                    }
                    // 6. Immediate CarPlay pairings flush
                    if g.pairings_dirty {
                        break WorkerAction::FlushPairings {
                            pairings: g.pairings.clone(),
                            rev: g.pairings_rev,
                        };
                    }
                    // 7. Settings flush (immediate or debounce deadline reached)
                    let now = Instant::now();
                    let settings_due = g.settings_dirty
                        && g.settings_flush_at.map(|t| now >= t).unwrap_or(true);
                    if settings_due {
                        break WorkerAction::FlushSettings {
                            settings: g.settings.clone(),
                            rev: g.settings_rev,
                        };
                    }
                    // 8. Runtime BlueZ & CarPlay key vault sync
                    if g.vault_sync_pending {
                        g.vault_sync_pending = false;
                        break WorkerAction::SyncVaults;
                    }
                    // 9. Late-mount probe if T=0 started in InMemory while USB sda4 was enumerating
                    if self.cfg.enable_late_mount_probe
                        && !mgr.storage_mode().is_persistent()
                        && late_mount_attempts < LATE_MOUNT_MAX_ATTEMPTS
                        && now >= next_late_probe
                    {
                        late_mount_attempts += 1;
                        next_late_probe = now + LATE_MOUNT_RETRY_INTERVAL;
                        break WorkerAction::ProbeLateMount;
                    }

                    // Compute exact next sleep deadline (zero busy-polling!)
                    let mut wait_dur = Duration::from_millis(250);
                    if g.settings_dirty
                        && let Some(due) = g.settings_flush_at
                    {
                        wait_dur = wait_dur.min(due.saturating_duration_since(now));
                    }
                    if self.cfg.enable_late_mount_probe
                        && !mgr.storage_mode().is_persistent()
                        && late_mount_attempts < LATE_MOUNT_MAX_ATTEMPTS
                    {
                        wait_dur = wait_dur.min(next_late_probe.saturating_duration_since(now));
                    }
                    let Ok((guard, _)) = self.cvar.wait_timeout(g, wait_dur.max(Duration::from_millis(1))) else {
                        return;
                    };
                    g = guard;
                };
                if !matches!(next, WorkerAction::Shutdown) {
                    g.worker_busy = true;
                }
                next
            };

            match action {
                WorkerAction::Shutdown => break,
                WorkerAction::ApplyQuiesceSync(rep) => {
                    mgr.mark_externally_quiesced(&rep);
                }
                WorkerAction::ResumeWritable { inflight, stale } => {
                    if let Some(active) = inflight {
                        match active.task.wait_timeout(Duration::from_millis(350)) {
                            Ok(report) => {
                                mgr.mark_externally_quiesced(&report);
                                if let Ok(mut g) = self.shared.lock() {
                                    Self::record_quiesce_completion_locked(&mut g, active, report);
                                    g.pending_worker_quiesce_sync = None;
                                }
                            }
                            Err(e) => {
                                eprintln!(
                                    "GREENLIGHT_PERSIST_RESUME_WAIT_WARN: quiesce task still running: {e}"
                                );
                            }
                        }
                    }
                    for task in stale {
                        if let Ok(report) = task.wait_timeout(Duration::from_millis(350)) {
                            mgr.mark_externally_quiesced(&report);
                        }
                    }
                    match mgr.resume_writable() {
                        Ok(()) => {
                            println!("GREENLIGHT_PERSIST_RESUME_RW_OK");
                            if let Ok(mut g) = self.shared.lock() {
                                g.last_resume_error = None;
                                g.worker_resumes_completed += 1;
                                // Pull any deferred dirty writes forward immediately!
                                if g.settings_dirty {
                                    g.settings_flush_at = Some(Instant::now());
                                }
                            }
                        }
                        Err(e) => {
                            eprintln!("GREENLIGHT_PERSIST_RESUME_RW_WARN: {e}");
                            if let Ok(mut g) = self.shared.lock() {
                                g.last_resume_error = Some(e.to_string());
                            }
                        }
                    }
                }
                WorkerAction::EnsureWifiPsk => {
                    match mgr.ensure_carplay_wifi_passphrase() {
                        Ok((mut psk, outcome)) => {
                            if let Some(ref out_path) = self.cfg.wifi_psk_out_path
                                && !out_path.exists()
                            {
                                write_wifi_psk_file_0600(out_path, &psk);
                            }
                            if let Ok(mut g) = self.shared.lock() {
                                g.pairings.wifi_wpa2_passphrase = Some(psk.clone());
                                g.pairings_gen = mgr.pairings_generation();
                            }
                            zeroize_string(&mut psk);
                            println!(
                                "GREENLIGHT_PERSIST_WIFI_PSK_READY: persistent={} outcome={outcome:?}",
                                mgr.storage_mode().is_persistent()
                            );
                        }
                        Err(e) => {
                            eprintln!("GREENLIGHT_PERSIST_WIFI_PSK_WARN: {e}");
                        }
                    }
                }
                WorkerAction::FlushSettings { settings, rev } => {
                    match mgr.update_settings(|dst| *dst = settings) {
                        Ok(outcome) => {
                            let new_gen = mgr.settings_generation();
                            if let Ok(mut g) = self.shared.lock() {
                                g.settings_gen = new_gen;
                                if g.settings_rev == rev {
                                    g.settings_dirty = false;
                                    g.settings_flush_at = None;
                                }
                                if matches!(outcome, WriteOutcome::Persisted { .. }) {
                                    g.worker_writes_completed += 1;
                                }
                            }
                        }
                        Err(e) => {
                            eprintln!("GREENLIGHT_PERSIST_SETTINGS_SAVE_WARN: {e}");
                            // Clear flush deadline to avoid tight error spin; retry on next mutation or quiesce
                            if let Ok(mut g) = self.shared.lock()
                                && g.settings_rev == rev
                            {
                                g.settings_flush_at = Some(Instant::now() + Duration::from_secs(5));
                            }
                        }
                    }
                }
                WorkerAction::FlushPairings { pairings, rev } => {
                    match mgr.update_carplay_pairings(|dst| {
                        *dst = pairings;
                        Ok(())
                    }) {
                        Ok(outcome) => {
                            let new_gen = mgr.pairings_generation();
                            if let Ok(mut g) = self.shared.lock() {
                                g.pairings_gen = new_gen;
                                if g.pairings_rev == rev {
                                    g.pairings_dirty = false;
                                }
                                if matches!(outcome, WriteOutcome::Persisted { .. }) {
                                    g.worker_writes_completed += 1;
                                }
                            }
                        }
                        Err(e) => {
                            eprintln!("GREENLIGHT_PERSIST_PAIRINGS_SAVE_WARN: {e}");
                            if let Ok(mut g) = self.shared.lock()
                                && g.pairings_rev == rev
                            {
                                g.pairings_dirty = false;
                            }
                        }
                    }
                }
                WorkerAction::ClearVault(kind) => match mgr.clear_vault(&kind) {
                    Ok(out) => {
                        println!("GREENLIGHT_PERSIST_VAULT_CLEARED: {out:?}");
                        if let Ok(mut g) = self.shared.lock() {
                            g.worker_writes_completed += 1;
                        }
                    }
                    Err(e) => {
                        eprintln!("GREENLIGHT_PERSIST_VAULT_CLEAR_WARN({kind}): {e}");
                    }
                },
                WorkerAction::SyncVaults => match mgr.sync_all_vaults() {
                    Ok(outcomes) => {
                        for out in outcomes {
                            println!("GREENLIGHT_PERSIST_VAULT_SYNC: {out:?}");
                        }
                        if let Ok(mut g) = self.shared.lock() {
                            g.worker_writes_completed += 1;
                        }
                    }
                    Err(e) => {
                        eprintln!("GREENLIGHT_PERSIST_VAULT_SYNC_WARN: {e}");
                    }
                },
                WorkerAction::ProbeLateMount => {
                    let candidate =
                        PersistManager::open(self.cfg.persist.clone(), (self.platform_factory)());
                    if candidate.storage_mode().is_persistent() {
                        mgr = candidate;
                        let mode = mgr.storage_mode().clone();
                        println!("GREENLIGHT_PERSIST_LATE_MOUNT_ATTACHED: mode={mode:?}");
                        if let Ok(mut g) = self.shared.lock() {
                            g.storage_mode = mode;
                            if !g.user_mutated_settings {
                                g.settings = mgr.settings().clone();
                                g.settings_gen = mgr.settings_generation();
                                g.late_hydrated_settings = Some(g.settings.clone());
                            } else {
                                g.settings_dirty = true;
                                g.settings_flush_at = Some(Instant::now());
                            }
                            if g.pairings.controllers.is_empty()
                                && !mgr.carplay_pairings().controllers.is_empty()
                            {
                                g.pairings = mgr.carplay_pairings().clone();
                                g.pairings_gen = mgr.pairings_generation();
                            }
                            g.ensure_wifi_psk_pending = self.cfg.wifi_psk_out_path.is_some();
                        }
                    }
                }
            }
        }
    }
}

impl Drop for PersistRuntime {
    fn drop(&mut self) {
        if let Ok(mut g) = self.shared.lock() {
            g.shutdown = true;
            self.cvar.notify_all();
        }
        if let Ok(mut w) = self.worker.lock()
            && let Some(handle) = w.take()
        {
            let _ = handle.join();
        }
    }
}

fn write_wifi_psk_file_0600(out_path: &Path, psk: &str) {
    let Some(fname) = out_path.file_name().and_then(|s| s.to_str()) else {
        return;
    };
    let parent = out_path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    if let Err(e) = std::fs::create_dir_all(parent) {
        eprintln!(
            "GREENLIGHT_PERSIST_WIFI_PSK_MKDIR_WARN({}): {e}",
            parent.display()
        );
        return;
    }
    if let Err(e) = atomic_write_file(parent, fname, psk.as_bytes(), 0o600) {
        eprintln!(
            "GREENLIGHT_PERSIST_WIFI_PSK_WRITE_WARN({}): {e}",
            out_path.display()
        );
    }
}

// ============================================================================
// Thread-Safe Pure-Rust POSIX Timezone Converter (Zero `unsafe setenv`!)
// ============================================================================

/// Compute local `(hour_24, minute)` from UTC `unix_secs` and a sanitized POSIX/IANA timezone
/// string without calling `setenv("TZ", ...)` across threads.
///
/// Supports common IANA aliases (`America/New_York`, `America/Chicago`, `America/Denver`,
/// `America/Los_Angeles`, `America/Phoenix`, `America/Anchorage`, `Pacific/Honolulu`, `UTC`)
/// and general POSIX `STDoffset[DST[offset][,Mm.w.d[/h],Mm.w.d[/h]]]` rules.
pub fn local_hm_for_timezone(unix_secs: i64, tz_raw: &str) -> Option<(u8, u8)> {
    let tz = sanitize_timezone(tz_raw);
    let posix = match tz.as_str() {
        "UTC" | "Etc/UTC" | "GMT" | "Etc/GMT" => "UTC0",
        "America/New_York" => "EST5EDT,M3.2.0,M11.1.0",
        "America/Chicago" => "CST6CDT,M3.2.0,M11.1.0",
        "America/Denver" => "MST7MDT,M3.2.0,M11.1.0",
        "America/Phoenix" => "MST7",
        "America/Los_Angeles" => "PST8PDT,M3.2.0,M11.1.0",
        "America/Anchorage" => "AKST9AKDT,M3.2.0,M11.1.0",
        "Pacific/Honolulu" => "HST10",
        "Europe/London" => "GMT0BST,M3.5.0/1,M10.5.0",
        "Europe/Berlin" | "Europe/Paris" => "CET-1CEST,M3.5.0,M10.5.0/3",
        "Asia/Tokyo" => "JST-9",
        other => other,
    };

    let rule = parse_posix_tz(posix)?;
    let offset_secs = rule.utc_offset_secs(unix_secs);
    let local_secs = unix_secs.checked_add(offset_secs)?;
    let secs_in_day = local_secs.rem_euclid(86_400);
    let hour = (secs_in_day / 3_600) as u8;
    let minute = ((secs_in_day % 3_600) / 60) as u8;
    Some((hour, minute))
}

#[derive(Debug, Clone, Copy)]
struct DstTransition {
    month: u8,
    week: u8,
    weekday: u8,
    time_secs: i64,
}

#[derive(Debug, Clone, Copy)]
struct PosixTzRule {
    /// Seconds to ADD to UTC for standard time (POSIX sign inverted: `CST6` => `-21600`).
    std_utc_offset: i64,
    /// Optional DST `(dst_utc_offset, start, end)`.
    dst: Option<(i64, DstTransition, DstTransition)>,
}

impl PosixTzRule {
    fn utc_offset_secs(self, unix_secs: i64) -> i64 {
        let Some((dst_off, start, end)) = self.dst else {
            return self.std_utc_offset;
        };
        let approx_std = unix_secs + self.std_utc_offset;
        let (year, _, _) = civil_from_days(approx_std.div_euclid(86_400));
        let start_utc = transition_utc_secs(year, start, self.std_utc_offset);
        let end_utc = transition_utc_secs(year, end, dst_off);
        let in_dst = if start_utc <= end_utc {
            unix_secs >= start_utc && unix_secs < end_utc
        } else {
            // Southern hemisphere DST wraps across Jan 1
            unix_secs >= start_utc || unix_secs < end_utc
        };
        if in_dst { dst_off } else { self.std_utc_offset }
    }
}

fn parse_posix_tz(s: &str) -> Option<PosixTzRule> {
    let bytes = s.as_bytes();
    let mut i = 0usize;
    // STD name (>= 3 ASCII alphabetic chars)
    let name_start = i;
    while i < bytes.len() && bytes[i].is_ascii_alphabetic() {
        i += 1;
    }
    if i - name_start < 2 {
        return None;
    }
    let (posix_std_secs, next_i) = parse_posix_offset(s, i)?;
    let std_utc_offset = -posix_std_secs;
    i = next_i;
    if i >= bytes.len() {
        return Some(PosixTzRule {
            std_utc_offset,
            dst: None,
        });
    }

    // Optional DST name
    let dst_start = i;
    while i < bytes.len() && bytes[i].is_ascii_alphabetic() {
        i += 1;
    }
    if i == dst_start {
        return None;
    }
    // Optional explicit DST offset; defaults to 1 hour ahead of STD
    let dst_utc_offset = if i < bytes.len() && bytes[i] != b',' {
        let (posix_dst_secs, ni) = parse_posix_offset(s, i)?;
        i = ni;
        -posix_dst_secs
    } else {
        std_utc_offset + 3_600
    };

    if i >= bytes.len() {
        // Default US DST rule when DST name specified without explicit `,start,end`
        return Some(PosixTzRule {
            std_utc_offset,
            dst: Some((
                dst_utc_offset,
                DstTransition {
                    month: 3,
                    week: 2,
                    weekday: 0,
                    time_secs: 7_200,
                },
                DstTransition {
                    month: 11,
                    week: 1,
                    weekday: 0,
                    time_secs: 7_200,
                },
            )),
        });
    }

    let rest = s.get(i..)?.strip_prefix(',')?;
    let (start_str, end_str) = rest.split_once(',')?;
    let start = parse_m_rule(start_str)?;
    let end = parse_m_rule(end_str)?;
    Some(PosixTzRule {
        std_utc_offset,
        dst: Some((dst_utc_offset, start, end)),
    })
}

fn parse_posix_offset(s: &str, mut i: usize) -> Option<(i64, usize)> {
    let bytes = s.as_bytes();
    let mut sign = 1i64;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        if bytes[i] == b'-' {
            sign = -1;
        }
        i += 1;
    }
    let (h, ni) = parse_uint(bytes, i)?;
    i = ni;
    let mut mins = 0i64;
    let mut secs = 0i64;
    if i < bytes.len() && bytes[i] == b':' {
        let (m, ni2) = parse_uint(bytes, i + 1)?;
        mins = m;
        i = ni2;
        if i < bytes.len() && bytes[i] == b':' {
            let (sc, ni3) = parse_uint(bytes, i + 1)?;
            secs = sc;
            i = ni3;
        }
    }
    if h > 24 || mins >= 60 || secs >= 60 {
        return None;
    }
    Some((sign * (h * 3_600 + mins * 60 + secs), i))
}

fn parse_uint(bytes: &[u8], mut i: usize) -> Option<(i64, usize)> {
    let start = i;
    let mut val = 0i64;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        val = val.checked_mul(10)?.checked_add((bytes[i] - b'0') as i64)?;
        i += 1;
    }
    if i == start { None } else { Some((val, i)) }
}

fn parse_m_rule(s: &str) -> Option<DstTransition> {
    let s = s.strip_prefix('M')?;
    let (date_part, time_part) = match s.split_once('/') {
        Some((d, t)) => (d, Some(t)),
        None => (s, None),
    };
    let mut parts = date_part.split('.');
    let month: u8 = parts.next()?.parse().ok()?;
    let week: u8 = parts.next()?.parse().ok()?;
    let weekday: u8 = parts.next()?.parse().ok()?;
    if parts.next().is_some()
        || !(1..=12).contains(&month)
        || !(1..=5).contains(&week)
        || weekday > 6
    {
        return None;
    }
    let time_secs = match time_part {
        None => 7_200,
        Some(tp) => {
            let (secs, end_i) = parse_posix_offset(tp, 0)?;
            if end_i != tp.len() {
                return None;
            }
            secs
        }
    };
    Some(DstTransition {
        month,
        week,
        weekday,
        time_secs,
    })
}

fn transition_utc_secs(year: i64, tr: DstTransition, active_offset_before: i64) -> i64 {
    let dim = days_in_month(year, tr.month);
    let first_day_serial = days_from_civil(year, tr.month as u32, 1);
    // 1970-01-01 was Thursday (4)
    let first_dow = (first_day_serial + 4).rem_euclid(7) as u8;
    let delta = (tr.weekday + 7 - first_dow) % 7;
    let mut day = 1u8 + delta + (tr.week.saturating_sub(1)) * 7;
    while day > dim {
        day -= 7;
    }
    let local_midnight = days_from_civil(year, tr.month as u32, day as u32) * 86_400;
    local_midnight + tr.time_secs - active_offset_before
}

fn is_leap_year(year: i64) -> bool {
    (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)
}

fn days_in_month(year: i64, month: u8) -> u8 {
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => if is_leap_year(year) { 29 } else { 28 },
        _ => 30,
    }
}

/// Howard Hinnant's civil-to-days algorithm (days since 1970-01-01).
fn days_from_civil(year: i64, month: u32, day: u32) -> i64 {
    let y = year - i64::from(month <= 2);
    let era = y.div_euclid(400);
    let yoe = y.rem_euclid(400) as u64;
    let m = month as u64;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + (day as u64) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + (doe as i64) - 719_468
}

/// Howard Hinnant's days-to-civil algorithm (inverse of [`days_from_civil`]).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (y + i64::from(m <= 2), m as u32, d as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_persist::{
        IlluminationMode, MockStoragePlatform, StorageOp, SysBlockInfo, VaultBinding,
    };
    use std::fs;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    struct TempDir(PathBuf);
    impl TempDir {
        fn new(label: &str) -> Self {
            let n = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
            let p = std::env::temp_dir().join(format!(
                "gl-daemon-persist-{label}-{}-{n}",
                std::process::id()
            ));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap();
            Self(p)
        }
        fn path(&self) -> &Path {
            &self.0
        }
    }
    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn posix_and_iana_timezone_clock_conversion_matches_std_and_dst() {
        // 2026-07-04 18:30:00 UTC -> CDT (UTC-5) = 13:30, EDT (UTC-4) = 14:30, PDT (UTC-7) = 11:30
        let summer_utc = days_from_civil(2026, 7, 4) * 86_400 + 18 * 3_600 + 30 * 60;
        assert_eq!(
            local_hm_for_timezone(summer_utc, "CST6CDT,M3.2.0,M11.1.0"),
            Some((13, 30))
        );
        assert_eq!(
            local_hm_for_timezone(summer_utc, "America/New_York"),
            Some((14, 30))
        );
        assert_eq!(
            local_hm_for_timezone(summer_utc, "America/Los_Angeles"),
            Some((11, 30))
        );
        assert_eq!(local_hm_for_timezone(summer_utc, "UTC"), Some((18, 30)));
        // 2026-01-15 18:30:00 UTC -> CST (UTC-6) = 12:30, Asia/Tokyo (UTC+9) = 03:30 next day
        let winter_utc = days_from_civil(2026, 1, 15) * 86_400 + 18 * 3_600 + 30 * 60;
        assert_eq!(
            local_hm_for_timezone(winter_utc, "CST6CDT,M3.2.0,M11.1.0"),
            Some((12, 30))
        );
        assert_eq!(
            local_hm_for_timezone(winter_utc, "Asia/Tokyo"),
            Some((3, 30))
        );
    }

    #[test]
    fn persist_runtime_debounces_volume_flushes_settings_pairings_wifi_psk_and_clears_last_vault() {
        let dir = TempDir::new("e2e-runtime");
        let bluez_rt = TempDir::new("e2e-bluez-rt");
        let cp_rt = TempDir::new("e2e-cp-rt");
        let psk_file = dir.path().join("wifi-psk");
        fs::write(bluez_rt.path().join("linkkeys"), b"BT-LINK-KEY-01").unwrap();
        fs::write(cp_rt.path().join("hap.key"), b"HAP-KEY-01").unwrap();

        let mut cfg = PersistRuntimeConfig::for_explicit_dir(dir.path());
        cfg.persist = cfg
            .persist
            .with_vault(VaultBinding::bluez(bluez_rt.path()))
            .with_vault(VaultBinding::carplay_homekit(cp_rt.path()));
        cfg.debounce = Duration::from_millis(50);
        cfg.wifi_psk_out_path = Some(psk_file.clone());

        let rt = PersistRuntime::start_native(cfg.clone());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

        // Per-car CSPRNG Wi-Fi PSK generated & written with 0600 perms (never hardcoded greenlight2026!)
        let psk_1 = fs::read_to_string(&psk_file).expect("wifi-psk file written");
        assert_ne!(psk_1, "greenlight2026");
        assert!(psk_1.len() >= 16);

        // Mutate discrete setting immediately + burst volume changes (debounced)
        rt.mutate_settings_immediate(|s| {
            s.display.illumination_mode = IlluminationMode::Night;
            s.display.reverse_guides = false;
            s.display.time_format_24h = true;
            s.display.timezone = "America/New_York".into();
        });
        for v in 20..=32u8 {
            rt.mutate_settings_debounced(|s| {
                s.audio.media_volume = v;
            });
        }
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

        // Pair a CarPlay controller -> persists 0600 pairings + syncs vaults
        rt.record_carplay_pairing(PairedController {
            controller_id: "iphone-17".into(),
            ltpk_hex: "ab".repeat(32),
            device_name: Some("Alex's iPhone".into()),
            bt_mac: Some("AA:BB:CC:DD:EE:FF".into()),
            is_admin: true,
            paired_epoch_s: 1_765_000_000,
            last_seen_epoch_s: 1_765_000_000,
        })
        .unwrap();
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

        // Remove the LAST CarPlay controller -> automatically calls clear_vault(CarPlayHomeKit)!
        assert!(rt.remove_carplay_pairing("iphone-17"));
        // Remove the LAST Bluetooth device -> automatically calls clear_vault(Bluez)!
        rt.on_bluetooth_bond_change(0);
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        drop(rt);

        // Reopen fresh PersistRuntime and verify settings, persisted Wi-Fi PSK, and cleared vaults!
        let rt2 = PersistRuntime::start_native(cfg);
        let s2 = rt2.settings_snapshot();
        assert_eq!(s2.display.illumination_mode, IlluminationMode::Night);
        assert!(!s2.display.reverse_guides);
        assert!(s2.display.time_format_24h);
        assert_eq!(s2.display.timezone, "America/New_York");
        assert_eq!(s2.audio.media_volume, 32);

        let p2 = rt2.pairings_snapshot();
        assert!(p2.controllers.is_empty());
        assert_eq!(p2.wifi_wpa2_passphrase.as_deref(), Some(psk_1.as_str()));

        // Restoring cleared vaults into fresh runtime dirs must NOT resurrect old keys!
        let fresh_bt = TempDir::new("fresh-bt");
        let fresh_cp = TempDir::new("fresh-cp");
        let mut ro_cfg = PersistConfig::for_explicit_dir_read_only(dir.path());
        ro_cfg = ro_cfg
            .with_vault(VaultBinding::bluez(fresh_bt.path()))
            .with_vault(VaultBinding::carplay_homekit(fresh_cp.path()));
        let ro_mgr = PersistManager::open(ro_cfg, native_storage_platform());
        let outcomes = ro_mgr.restore_all_vaults().unwrap();
        assert_eq!(outcomes.len(), 2);
        assert!(!fresh_bt.path().join("linkkeys").exists());
        assert!(!fresh_cp.path().join("hap.key").exists());
    }

    #[test]
    fn acc_off_quiesce_is_non_blocking_flushes_debounced_writes_and_acc_on_resumes_rw() {
        let mount = TempDir::new("mock-mnt-data");
        let data_dir = mount.path().join("greenlight-data");
        fs::create_dir_all(&data_dir).unwrap();

        let ops_log: Arc<Mutex<Vec<StorageOp>>> = Arc::new(Mutex::new(Vec::new()));
        let mount_path = mount.path().to_path_buf();

        struct SharedMockPlatform {
            inner: MockStoragePlatform,
            log: Arc<Mutex<Vec<StorageOp>>>,
            sync_delay: Duration,
        }
        impl StoragePlatform for SharedMockPlatform {
            fn read_proc_mounts(&self) -> std::io::Result<String> {
                self.inner.read_proc_mounts()
            }
            fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
                self.inner.inspect_sys_block(base_dev)
            }
            fn device_exists(&self, dev_path: &Path) -> bool {
                self.inner.device_exists(dev_path)
            }
            fn verify_mount_boundary(&self, mp: &Path) -> Result<(), greenlight_persist::StorageError> {
                self.inner.verify_mount_boundary(mp)
            }
            fn mount_removable(
                &mut self,
                d: &Path,
                mp: &Path,
                fs: &str,
            ) -> Result<(), greenlight_persist::StorageError> {
                let r = self.inner.mount_removable(d, mp, fs);
                self.log.lock().unwrap().extend(self.inner.ops.drain(..));
                r
            }
            fn umount(&mut self, mp: &Path) -> Result<(), greenlight_persist::StorageError> {
                let r = self.inner.umount(mp);
                self.log.lock().unwrap().extend(self.inner.ops.drain(..));
                r
            }
            fn sync_filesystem(&mut self, dir: &Path) -> Result<(), greenlight_persist::StorageError> {
                if !self.sync_delay.is_zero() {
                    thread::sleep(self.sync_delay);
                }
                let r = self.inner.sync_filesystem(dir);
                self.log.lock().unwrap().extend(self.inner.ops.drain(..));
                r
            }
            fn remount_read_only(&mut self, mp: &Path) -> Result<(), greenlight_persist::StorageError> {
                let r = self.inner.remount_read_only(mp);
                self.log.lock().unwrap().extend(self.inner.ops.drain(..));
                r
            }
            fn remount_read_write(&mut self, mp: &Path) -> Result<(), greenlight_persist::StorageError> {
                let r = self.inner.remount_read_write(mp);
                self.log.lock().unwrap().extend(self.inner.ops.drain(..));
                r
            }
        }

        let factory: PlatformFactory = {
            let mount_path = mount_path.clone();
            let ops_log = Arc::clone(&ops_log);
            Arc::new(move || {
                let mut m = MockStoragePlatform {
                    proc_mounts: format!(
                        "/dev/sda4 {} ext4 rw,noatime,sync,nosuid,nodev,noexec 0 0\n",
                        mount_path.display()
                    ),
                    ..Default::default()
                };
                m.sys_blocks.insert(
                    "sda".into(),
                    SysBlockInfo {
                        removable: Some(true),
                        sysfs_target: Some(
                            "/sys/devices/soc0/soc/2100000.bus/2184200.usb/ci_hdrc.1/usb1/1-1/1-1:1.0/host0/target0:0:0/0:0:0:0/block/sda"
                                .into(),
                        ),
                        device_type: None,
                    },
                );
                Box::new(SharedMockPlatform {
                    inner: m,
                    log: Arc::clone(&ops_log),
                    sync_delay: Duration::from_millis(25),
                })
            })
        };

        let mut cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: vec![mount_path.clone()],
                    candidate_devices: Vec::new(),
                    auto_mount_target: mount_path.clone(),
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_secs(10), // Long debounce: MUST still flush on ACC OFF!
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: false,
        };
        let rt = PersistRuntime::start_with_factory(cfg.clone(), Arc::clone(&factory));
        assert!(rt.storage_mode().is_persistent());

        // Pending debounced volume change (10 s debounce hasn't elapsed yet)
        rt.mutate_settings_debounced(|s| {
            s.audio.media_volume = 41;
        });

        // Trigger ACC OFF -> MUST return immediately (< 15 ms even with 25 ms syncfs delay!)
        let t0 = Instant::now();
        assert!(rt.trigger_acc_off_quiesce());
        assert!(
            t0.elapsed() < Duration::from_millis(15),
            "trigger_acc_off_quiesce blocked caller for {:?}",
            t0.elapsed()
        );
        // Second call is idempotent
        assert!(!rt.trigger_acc_off_quiesce());

        // Poll completion inside 410 ms window
        let report = loop {
            if let Some(rep) = rt.poll_quiesce_report() {
                break rep;
            }
            assert!(t0.elapsed() < Duration::from_secs(2), "quiesce timed out");
            thread::sleep(Duration::from_millis(5));
        };
        assert!(report.within_power_cut_window);
        assert!(report.flushed_settings);
        assert!(report.filesystem_synced);
        assert!(report.remounted_read_only);

        // Mutation while quiesced stays in RAM until ACC bounces back ON
        rt.mutate_settings_immediate(|s| {
            s.audio.media_volume = 45;
        });

        // ACC bounces OFF -> ON before deep sleep: resume_writable() remounts RW & flushes deferred write!
        assert!(rt.trigger_acc_on_resume());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        let (_, resumes, err) = rt.telemetry_counts();
        assert_eq!(resumes, 1);
        assert!(err.is_none());

        let ops = ops_log.lock().unwrap().clone();
        assert!(
            ops.iter()
                .any(|op| matches!(op, StorageOp::SyncFilesystem(_)))
        );
        assert!(
            ops.iter()
                .any(|op| matches!(op, StorageOp::RemountReadOnly(_)))
        );
        assert!(
            ops.iter()
                .any(|op| matches!(op, StorageOp::RemountReadWrite(_)))
        );

        // Reopen and verify deferred write (45) survived resume_writable()!
        drop(rt);
        cfg.debounce = Duration::from_millis(20);
        let rt2 = PersistRuntime::start_with_factory(cfg, factory);
        assert_eq!(rt2.settings_snapshot().audio.media_volume, 45);
    }
}
