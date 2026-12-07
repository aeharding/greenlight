//! Phase 2B Zero-SD System Lifecycle, Double-Checked Vehicle Safety Interlocks &
//! Passive Ed25519 USB Key Verifier (`greenlightd`, Issue #54).
//!
//! Coordinates three safety-critical surfaces without ever blocking the 60 Hz DRM/KMS
//! compositor, 400 ms `DO_WDI` hardware watchdog, or 0 ms FMVSS 111 Reverse loop:
//! 1. **Double-Checked Fail-Closed Vehicle Safety Interlocks:**
//!    - `Reverse GPIO43 == 0` (plus VIP bus Reverse)
//!    - `VIP Speed == 0` AND `Parked == true` (fail-closed if telemetry absent or stale)
//!    - `ACC == ON`
//!    - `ATOD Battery >= 11.8 V` (`11_800 mV`, fail-closed if absent or stale)
//!    - Bench HIL override strictly via exact `/proc/cmdline` token `greenlight.bench=1`
//!      (NEVER bypasses FMVSS 111 Reverse, live ACC OFF, live motion, or live low battery).
//!    - Enforced BOTH at UI/IPC eligibility AND immediately prior to `kexec-stock` invocation.
//! 2. **Passive Ed25519 USB Key Watcher (`ro,noatime,nosuid,nodev,noexec`, ZERO Auto-Exec):**
//!    - Inspects read-only, non-executable removable FAT32 mounts via `O_NOFOLLOW` + bounded reads.
//!    - Normal MP3/FLAC USB sticks lacking `greenlight-usb.toml` + `greenlight-usb.sig` remain
//!      untouched USB Audio devices.
//!    - Verifies pinned Ed25519 signature over raw `greenlight-usb.toml` bytes + streaming SHA-256
//!      of referenced `kernel` / `initramfs` payloads before surfacing `Update` / `Reinstall`.
//! 3. **Clean-Room `kexec-stock` Command Assembly:**
//!    - Verifies `/lib/stock/ffx00-stock.bin` (`3,985,408 B` = `7,784 * 512 B` regular non-symlink)
//!      before building exact `/bin/greenlight-boot kexec-stock` arguments for one-shot
//!      `RebootToStock`, `~4 s` clean-room `Uninstall`, and Stage-0 safe `UsbUpdate`.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_persist::{
    Boot1Policy, Boot1Store, DEFAULT_BOOT1_DEVICE, DeviceSafety, GLC1_FLAG_FIRST_BOOT_USB_NOTICE,
    MountEntry, StoragePlatform, base_block_device, classify_device, parse_proc_mounts,
};
use greenlight_sync::crypto::{Ed25519PublicKey, Ed25519Signature, Sha256, Sha256Digest};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fmt;
use std::fs::{self, OpenOptions};
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::sync::OnceLock;
use std::time::Instant;

#[cfg(unix)]
use std::os::unix::fs::OpenOptionsExt;

/// Monotonic process-uptime millisecond clock for fail-closed VIP telemetry freshness checks
/// (immune to wall-clock/RTC jumps).
pub fn monotonic_now_ms() -> u64 {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    let start = EPOCH.get_or_init(Instant::now);
    start.elapsed().as_millis().min(u64::MAX as u128) as u64
}

/// Embedded Stock Mazda 3.0.35 backup path unpacked from Split-TOOB `type=1` initramfs.
pub const DEFAULT_STOCK_FFX00_BACKUP_PATH: &str = "/lib/stock/ffx00-stock.bin";

/// Exact byte length of `/dev/ffx00` sectors `0..7,783` (`7,784 * 512 B = 3,985,408 B`).
pub const STOCK_FFX00_BACKUP_BYTES: u64 = 7_784 * 512;

/// Minimum battery voltage required before executing flash/kexec lifecycle transitions (`11.8 V`).
pub const MIN_FLASH_BATTERY_MV: u32 = 11_800;

/// Maximum age of VIP wheel-speed / park telemetry before failing closed (`5 s`).
pub const SPEED_PARK_MAX_AGE_MS: u64 = 5_000;

/// Maximum age of VIP ATOD battery voltage telemetry before failing closed (`10 s`).
pub const BATTERY_MAX_AGE_MS: u64 = 10_000;

/// Passive USB Key manifest and detached signature filenames at USB root.
pub const USB_KEY_MANIFEST_FILENAME: &str = "greenlight-usb.toml";
pub const USB_KEY_SIG_FILENAME: &str = "greenlight-usb.sig";

/// Expected board identifier inside signed `greenlight-usb.toml`.
pub const EXPECTED_USB_KEY_BOARD: &str = "mazda-gen1-imx6q";

/// Hard upper bounds protecting the 1 GiB CMU from oversized untrusted USB files.
pub const MAX_USB_MANIFEST_BYTES: u64 = 16 * 1024;
pub const MAX_USB_SIG_BYTES: u64 = 256;
pub const MAX_USB_PAYLOAD_BYTES: u64 = 20 * 1024 * 1024;

/// Passive real-car diagnostic export marker filename at removable FAT32 USB root.
/// Presence of a regular non-symlink file `<= 64 B` triggers a one-shot bounded log snapshot
/// (`greenlight-logs-<uptime>/`) — NEVER executes anything from USB and NEVER exports secrets.
pub const USB_DUMP_LOGS_MARKER: &str = "greenlight-dump-logs";
pub const MAX_DUMP_MARKER_BYTES: u64 = 64;
pub const MAX_DUMP_LOG_FILE_BYTES: u64 = 512 * 1024;
pub const MAX_DUMP_TOTAL_BYTES: u64 = 4 * 1024 * 1024;
pub const MAX_DUMP_FILES_PER_DIR: usize = 16;

/// Pinned Greenlight OS release Ed25519 public key (matches `greenlight-sync::ota`).
/// Tests inject deterministic test keys explicitly via [`UsbKeyVerifier::new`]; production
/// NEVER reads a public key from the untrusted USB drive!
pub const DEFAULT_USB_KEY_PUBKEY_HEX: &str =
    "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a";

// ── Shared Track 3 <-> Track 4 Schema (1:1 aligned with Kodo ZeroSdSystemState) ─

/// Boot installation topology detected from kernel cmdline (`greenlight.direct_ibc=1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InstallMode {
    SdOnly,
    DirectIbc,
}

/// Active persistence backing store surfaced in `Settings -> System -> Storage`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SystemStorageMode {
    InternalPersistent,
    SdCardData,
    TemporaryRam,
}

impl SystemStorageMode {
    pub const fn display_label(self) -> &'static str {
        match self {
            Self::InternalPersistent => "Internal · Persistent",
            Self::SdCardData => "SD Card · GL_DATA",
            Self::TemporaryRam => "Temporary · RAM Only",
        }
    }
}

/// Typed fail-closed reason preventing a destructive or flash-adjacent transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SafetyInterlockBlock {
    InReverse,
    NotParked,
    AccOff,
    LowBattery,
    TelemetryUnavailable,
    BackupUnverified,
    Busy,
}

impl SafetyInterlockBlock {
    pub const fn user_message(self) -> &'static str {
        match self {
            Self::InReverse => "Unavailable While in Reverse",
            Self::NotParked => "Shift to Park Required",
            Self::AccOff => "Turn Ignition to ACC / ON",
            Self::LowBattery => "Battery Below 11.8 V",
            Self::TelemetryUnavailable => "Waiting for Vehicle Park Telemetry",
            Self::BackupUnverified => "Factory Backup Unverified",
            Self::Busy => "System Operation Already Running",
        }
    }
}

/// Verified USB Key operation kind shown in `Settings -> System`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UsbKeyKind {
    Update,
    Reinstall,
}

/// Lifecycle transition kind (shared across UI progress screen, IPC, and kexec runner).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SystemTransitionKind {
    RebootToStock,
    Uninstall,
    Update,
}

/// Unified transition phase state (single obsidian progress / blocked UI flow).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "phase", rename_all = "snake_case")]
pub enum SystemTransitionState {
    Idle,
    InProgress {
        kind: SystemTransitionKind,
        progress_pct: Option<u8>,
    },
    Complete {
        kind: SystemTransitionKind,
    },
    Blocked {
        kind: SystemTransitionKind,
        reason: SafetyInterlockBlock,
    },
}

/// Verified Ed25519 USB Key metadata (unsigned / ordinary MP3 sticks stay `None`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VerifiedUsbKeyInfo {
    pub kind: UsbKeyKind,
    pub version: String,
    pub is_newer: bool,
    pub inserted_after_boot: bool,
    pub board: String,
    pub layout: String,
    pub mount_path: String,
    pub manifest_sha256: String,
    pub kernel_rel_path: String,
    pub kernel_sha256: String,
    pub initramfs_rel_path: Option<String>,
    pub initramfs_sha256: Option<String>,
    pub cmdline: Option<String>,
}

/// Snapshot of live hardware safety interlock inputs for diagnostics & UI gating.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VehicleSafetyInterlockSnapshot {
    pub ready_for_flash: bool,
    pub reverse_active: bool,
    pub acc_on: bool,
    pub speed_kph_x10: Option<u16>,
    pub parked: Option<bool>,
    pub vip_telemetry_fresh: bool,
    pub battery_mv: Option<u32>,
    pub bench_override: bool,
    pub stock_backup_verified: bool,
    pub block_reasons: Vec<SafetyInterlockBlock>,
}

/// Full daemon lifecycle snapshot served over `vehicle_hal_ipc.rs` NDJSON & consumed by Kodo host.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SystemLifecycleSnapshot {
    pub install_mode: InstallMode,
    pub storage_mode: SystemStorageMode,
    pub storage_label: String,
    pub sd_card_inserted: bool,
    pub optional_sd_maps_present: bool,
    pub first_boot_usb_present: bool,
    pub vehicle_moving: bool,
    pub uninstall_block: Option<SafetyInterlockBlock>,
    pub update_block: Option<SafetyInterlockBlock>,
    pub reboot_stock_block: Option<SafetyInterlockBlock>,
    pub usb_key: Option<VerifiedUsbKeyInfo>,
    pub transition: SystemTransitionState,
    pub interlocks: VehicleSafetyInterlockSnapshot,
}

// ── Cmdline Parsers (Exact Whitespace Token Match) ───────────────────────────

/// Check exact whitespace-delimited kernel cmdline token (`key=val`).
pub fn cmdline_has_token(cmdline: &str, token: &str) -> bool {
    cmdline.split_whitespace().any(|tok| tok == token)
}

pub fn detect_install_mode_from_cmdline(cmdline: &str) -> InstallMode {
    if cmdline_has_token(cmdline, "greenlight.direct_ibc=1") {
        InstallMode::DirectIbc
    } else {
        InstallMode::SdOnly
    }
}

pub fn detect_bench_override_from_cmdline(cmdline: &str) -> bool {
    cmdline_has_token(cmdline, "greenlight.bench=1")
}

// ── Double-Checked Fail-Closed Vehicle Safety Interlocks ─────────────────────

/// Live vehicle safety telemetry aggregated from `DualSourceReverse` (`GPIO43`),
/// `DI_ACC_SENSE` (`gpio106`) / VIP `0x0041`/`0x0044`, VIP wheel speed (`0x0100`) / Park,
/// and calibrated VIP ATOD battery voltage (`0x0081`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VehicleSafetyTelemetry {
    pub reverse_active: bool,
    pub acc_on: bool,
    pub speed_kph_x10: Option<u16>,
    pub speed_updated_ms: Option<u64>,
    pub parked: Option<bool>,
    pub parked_updated_ms: Option<u64>,
    pub battery_mv: Option<u32>,
    pub battery_updated_ms: Option<u64>,
    pub bench_override: bool,
}

impl Default for VehicleSafetyTelemetry {
    fn default() -> Self {
        Self {
            reverse_active: false,
            acc_on: true,
            speed_kph_x10: None,
            speed_updated_ms: None,
            parked: None,
            parked_updated_ms: None,
            battery_mv: None,
            battery_updated_ms: None,
            bench_override: false,
        }
    }
}

impl VehicleSafetyTelemetry {
    pub fn update_speed(&mut self, kph_x10: u16, now_ms: u64) {
        self.speed_kph_x10 = Some(kph_x10);
        self.speed_updated_ms = Some(now_ms);
        if kph_x10 > 0 {
            self.parked = Some(false);
            self.parked_updated_ms = Some(now_ms);
        }
    }

    pub fn update_parked(&mut self, parked: bool, now_ms: u64) {
        self.parked = Some(parked);
        self.parked_updated_ms = Some(now_ms);
    }

    pub fn update_battery_mv(&mut self, voltage_mv: u32, now_ms: u64) {
        self.battery_mv = Some(voltage_mv);
        self.battery_updated_ms = Some(now_ms);
    }

    /// Decode a raw Mazda VIP `MSG_WHEEL_SPEED` (`0x0100`) payload into speed `kph_x10`
    /// conservatively (non-zero payload bytes report vehicle motion; all-zero reports `0`).
    ///
    /// Note: Because the exact multi-byte scaling of `0x0100` is uncalibrated on static bench,
    /// any non-zero speed word conservatively reports `> 0` (`vehicle_moving = true`, failing
    /// closed!) while an all-zero word reports `0 kph`.
    pub fn record_vip_wheel_speed_raw(&mut self, payload: &[u8], now_ms: u64) {
        if payload.is_empty() {
            return;
        }
        let any_nonzero = payload.iter().any(|&b| b != 0);
        let kph_x10 = if any_nonzero {
            let raw = if payload.len() >= 2 {
                u16::from_le_bytes([payload[0], payload[1]])
            } else {
                u16::from(payload[0])
            };
            raw.max(1)
        } else {
            0
        };
        self.update_speed(kph_x10, now_ms);
    }

    pub fn is_speed_fresh(&self, now_ms: u64) -> bool {
        self.speed_kph_x10.is_some()
            && self
                .speed_updated_ms
                .is_some_and(|t| now_ms.saturating_sub(t) <= SPEED_PARK_MAX_AGE_MS)
    }

    pub fn is_parked_fresh(&self, now_ms: u64) -> bool {
        self.parked.is_some()
            && self
                .parked_updated_ms
                .is_some_and(|t| now_ms.saturating_sub(t) <= SPEED_PARK_MAX_AGE_MS)
    }

    pub fn is_battery_fresh(&self, now_ms: u64) -> bool {
        self.battery_mv.is_some()
            && self
                .battery_updated_ms
                .is_some_and(|t| now_ms.saturating_sub(t) <= BATTERY_MAX_AGE_MS)
    }

    pub fn is_vehicle_moving(&self, now_ms: u64) -> bool {
        self.is_speed_fresh(now_ms) && self.speed_kph_x10.is_some_and(|v| v > 0)
    }

    /// Evaluate all 4 hardware safety interlocks plus optional embedded Stock backup verification.
    ///
    /// Returns every active block reason in deterministic priority order (empty vec = ALL CLEAR).
    /// Even under `bench_override == true` (`greenlight.bench=1`), FMVSS 111 `InReverse`,
    /// live `AccOff`, live motion/`!parked`, and live `< 11.8 V` battery STILL fail closed!
    pub fn evaluate_blocks(
        &self,
        now_ms: u64,
        require_stock_backup: bool,
        stock_backup_verified: bool,
        busy: bool,
    ) -> Vec<SafetyInterlockBlock> {
        let mut blocks = Vec::new();
        if self.reverse_active {
            blocks.push(SafetyInterlockBlock::InReverse);
        }
        if !self.acc_on {
            blocks.push(SafetyInterlockBlock::AccOff);
        }

        // Speed == 0 AND Parked == true (fail-closed if absent/stale unless bench_override).
        let speed_fresh = self.is_speed_fresh(now_ms);
        let parked_fresh = self.is_parked_fresh(now_ms);
        if (speed_fresh && self.speed_kph_x10.is_some_and(|s| s > 0))
            || (parked_fresh && self.parked == Some(false))
        {
            blocks.push(SafetyInterlockBlock::NotParked);
        } else if (!speed_fresh || !parked_fresh) && !self.bench_override {
            blocks.push(SafetyInterlockBlock::TelemetryUnavailable);
        }

        // ATOD Battery >= 11.8 V (fail-closed if absent/stale unless bench_override).
        let batt_fresh = self.is_battery_fresh(now_ms);
        if batt_fresh {
            if self.battery_mv.is_some_and(|mv| mv < MIN_FLASH_BATTERY_MV) {
                blocks.push(SafetyInterlockBlock::LowBattery);
            }
        } else if !self.bench_override
            && !blocks.contains(&SafetyInterlockBlock::TelemetryUnavailable)
        {
            blocks.push(SafetyInterlockBlock::TelemetryUnavailable);
        }

        if require_stock_backup && !stock_backup_verified {
            blocks.push(SafetyInterlockBlock::BackupUnverified);
        }
        if busy {
            blocks.push(SafetyInterlockBlock::Busy);
        }
        blocks
    }

    pub fn snapshot(
        &self,
        now_ms: u64,
        stock_backup_verified: bool,
        busy: bool,
    ) -> VehicleSafetyInterlockSnapshot {
        let block_reasons = self.evaluate_blocks(now_ms, true, stock_backup_verified, busy);
        let vip_telemetry_fresh = self.is_speed_fresh(now_ms)
            && self.is_parked_fresh(now_ms)
            && self.is_battery_fresh(now_ms);
        VehicleSafetyInterlockSnapshot {
            ready_for_flash: block_reasons.is_empty(),
            reverse_active: self.reverse_active,
            acc_on: self.acc_on,
            speed_kph_x10: self.is_speed_fresh(now_ms).then_some(self.speed_kph_x10).flatten(),
            parked: self.is_parked_fresh(now_ms).then_some(self.parked).flatten(),
            vip_telemetry_fresh,
            battery_mv: self.is_battery_fresh(now_ms).then_some(self.battery_mv).flatten(),
            bench_override: self.bench_override,
            stock_backup_verified,
            block_reasons,
        }
    }
}

/// Verify `/lib/stock/ffx00-stock.bin` is a non-symlink regular file of exact expected size
/// (`7,784 * 512 B = 3,985,408 B`) carrying valid `"TOOB"` magic at offset 0.
pub fn verify_embedded_stock_backup(path: &Path) -> bool {
    let Ok(lmeta) = fs::symlink_metadata(path) else {
        return false;
    };
    if lmeta.file_type().is_symlink() || !lmeta.file_type().is_file() {
        return false;
    }
    let mut opts = OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC);
    let Ok(mut f) = opts.open(path) else {
        return false;
    };
    let Ok(meta) = f.metadata() else {
        return false;
    };
    if !meta.file_type().is_file() || meta.len() != STOCK_FFX00_BACKUP_BYTES {
        return false;
    }
    let mut magic = [0u8; 4];
    f.read_exact(&mut magic).is_ok() && &magic == b"TOOB"
}

// ── Passive Ed25519 USB Key Verifier (`ro,noexec`, Zero Auto-Exec) ───────────

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UsbKeyError {
    SymlinkRejected(PathBuf),
    UnsafeMount(String),
    FileTooLarge { path: PathBuf, max: u64 },
    InvalidSignature(String),
    InvalidManifest(String),
    PayloadMissing(PathBuf),
    PayloadSha256Mismatch {
        path: PathBuf,
        expected: String,
        actual: String,
    },
    Io { path: PathBuf, source: String },
}

impl fmt::Display for UsbKeyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SymlinkRejected(p) => write!(f, "refusing symlink on USB key: {}", p.display()),
            Self::UnsafeMount(msg) => write!(f, "unsafe USB key mount: {msg}"),
            Self::FileTooLarge { path, max } => {
                write!(f, "USB key file {} exceeds {max} byte cap", path.display())
            }
            Self::InvalidSignature(msg) => write!(f, "USB key Ed25519 signature invalid: {msg}"),
            Self::InvalidManifest(msg) => write!(f, "USB key manifest invalid: {msg}"),
            Self::PayloadMissing(p) => write!(f, "USB key payload missing: {}", p.display()),
            Self::PayloadSha256Mismatch {
                path,
                expected,
                actual,
            } => write!(
                f,
                "USB key SHA-256 mismatch on {} (expected {expected}, got {actual})",
                path.display()
            ),
            Self::Io { path, source } => write!(f, "USB key I/O at {}: {source}", path.display()),
        }
    }
}

impl std::error::Error for UsbKeyError {}

/// Verify that a `/proc/mounts` entry is a safe read-only, non-executable removable USB FAT32 mount.
pub fn is_safe_ro_noexec_usb_mount(
    entry: &MountEntry,
    platform: &dyn StoragePlatform,
) -> Result<(), UsbKeyError> {
    if !matches!(entry.fstype.as_str(), "vfat" | "fat" | "msdos" | "exfat") {
        return Err(UsbKeyError::UnsafeMount(format!(
            "unsupported USB key fstype `{}`",
            entry.fstype
        )));
    }
    if !entry.read_only {
        return Err(UsbKeyError::UnsafeMount(format!(
            "mount {} is writable (must be ro)",
            entry.mount_point.display()
        )));
    }
    let opts: Vec<&str> = entry.options.split(',').collect();
    for req in ["ro", "noexec", "nosuid", "nodev"] {
        if !opts.contains(&req) {
            return Err(UsbKeyError::UnsafeMount(format!(
                "mount {} missing required `{req}` option ({})",
                entry.mount_point.display(),
                entry.options
            )));
        }
    }
    let base = base_block_device(&entry.device).unwrap_or_default();
    let sys = platform.inspect_sys_block(&base);
    match classify_device(&entry.device, &entry.fstype, &sys) {
        DeviceSafety::SafeRemovable => Ok(()),
        other => Err(UsbKeyError::UnsafeMount(format!(
            "device {} not SafeRemovable: {other:?}",
            entry.device
        ))),
    }
}

/// Parsed & validated `greenlight-usb.toml` manifest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedUsbKeyManifest {
    pub schema: u32,
    pub version: String,
    pub board: String,
    pub layout: String,
    pub kernel_rel: String,
    pub initramfs_rel: Option<String>,
    pub cmdline: Option<String>,
    pub kernel_sha256: Sha256Digest,
    pub initramfs_sha256: Option<Sha256Digest>,
}

fn validate_usb_rel_path(raw: &str) -> Result<(), UsbKeyError> {
    if raw.is_empty() || raw.len() > 256 || raw.starts_with('/') || raw.contains('\\') {
        return Err(UsbKeyError::InvalidManifest(format!(
            "invalid relative path `{raw}`"
        )));
    }
    if raw.bytes().any(|b| b < 0x20 || b == 0x7f) {
        return Err(UsbKeyError::InvalidManifest(format!(
            "control char in path `{raw}`"
        )));
    }
    let p = Path::new(raw);
    let mut comps = 0usize;
    for c in p.components() {
        match c {
            Component::Normal(_) => comps += 1,
            _ => {
                return Err(UsbKeyError::InvalidManifest(format!(
                    "disallowed path component in `{raw}`"
                )));
            }
        }
    }
    if comps == 0 || comps > 8 {
        return Err(UsbKeyError::InvalidManifest(format!(
            "invalid path depth in `{raw}`"
        )));
    }
    Ok(())
}

fn unquote_toml_str(val: &str) -> Result<String, UsbKeyError> {
    let trimmed = val.trim();
    if trimmed.len() >= 2 && trimmed.starts_with('"') && trimmed.ends_with('"') {
        let inner = &trimmed[1..trimmed.len() - 1];
        if inner.contains('"') || inner.contains('\\') || inner.bytes().any(|b| b < 0x20 || b == 0x7f) {
            return Err(UsbKeyError::InvalidManifest(format!(
                "invalid characters in quoted TOML string `{trimmed}`"
            )));
        }
        Ok(inner.to_string())
    } else {
        Err(UsbKeyError::InvalidManifest(format!(
            "expected quoted TOML string, got `{trimmed}`"
        )))
    }
}

/// Strictly parse `greenlight-usb.toml` (rejecting duplicate keys, unknown sections, control chars,
/// path traversal, invalid boards, and invalid SHA-256 digests).
pub fn parse_usb_key_manifest(text: &str) -> Result<ParsedUsbKeyManifest, UsbKeyError> {
    let mut section = String::new();
    let mut seen_keys = BTreeSet::new();

    let mut schema: Option<u32> = None;
    let mut version: Option<String> = None;
    let mut board: Option<String> = None;
    let mut layout: Option<String> = None;
    let mut kernel_rel: Option<String> = None;
    let mut initramfs_rel: Option<String> = None;
    let mut cmdline: Option<String> = None;
    let mut kernel_sha256: Option<Sha256Digest> = None;
    let mut initramfs_sha256: Option<Sha256Digest> = None;

    for raw_line in text.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            let sec = line[1..line.len() - 1].trim();
            if sec != "sha256" {
                return Err(UsbKeyError::InvalidManifest(format!(
                    "unsupported section `[{sec}]`"
                )));
            }
            section = sec.to_string();
            continue;
        }
        let Some((k_raw, v_raw)) = line.split_once('=') else {
            return Err(UsbKeyError::InvalidManifest(format!(
                "malformed TOML line `{line}`"
            )));
        };
        let key = k_raw.trim();
        let full_key = if section.is_empty() {
            key.to_string()
        } else {
            format!("{section}.{key}")
        };
        if !seen_keys.insert(full_key.clone()) {
            return Err(UsbKeyError::InvalidManifest(format!(
                "duplicate manifest key `{full_key}`"
            )));
        }
        match full_key.as_str() {
            "schema" => {
                let n: u32 = v_raw.trim().parse().map_err(|_| {
                    UsbKeyError::InvalidManifest(format!("invalid schema `{}`", v_raw.trim()))
                })?;
                schema = Some(n);
            }
            "version" => {
                let s = unquote_toml_str(v_raw)?;
                if s.is_empty() || s.len() > 24 {
                    return Err(UsbKeyError::InvalidManifest("version out of bounds".to_string()));
                }
                version = Some(s);
            }
            "board" => board = Some(unquote_toml_str(v_raw)?),
            "layout" => layout = Some(unquote_toml_str(v_raw)?),
            "kernel" => {
                let s = unquote_toml_str(v_raw)?;
                validate_usb_rel_path(&s)?;
                kernel_rel = Some(s);
            }
            "initramfs" => {
                let s = unquote_toml_str(v_raw)?;
                if !s.is_empty() {
                    validate_usb_rel_path(&s)?;
                    initramfs_rel = Some(s);
                }
            }
            "cmdline" => {
                let s = unquote_toml_str(v_raw)?;
                if s.len() > 256 || s.bytes().any(|b| b < 0x20 || b == 0x7f) {
                    return Err(UsbKeyError::InvalidManifest("invalid cmdline".to_string()));
                }
                if !s.is_empty() {
                    cmdline = Some(s);
                }
            }
            "sha256.kernel" => {
                let s = unquote_toml_str(v_raw)?;
                kernel_sha256 = Some(
                    Sha256Digest::from_hex(&s)
                        .map_err(|e| UsbKeyError::InvalidManifest(format!("sha256.kernel: {e}")))?,
                );
            }
            "sha256.initramfs" => {
                let s = unquote_toml_str(v_raw)?;
                if !s.is_empty() {
                    initramfs_sha256 = Some(Sha256Digest::from_hex(&s).map_err(|e| {
                        UsbKeyError::InvalidManifest(format!("sha256.initramfs: {e}"))
                    })?);
                }
            }
            other => {
                return Err(UsbKeyError::InvalidManifest(format!(
                    "unknown manifest key `{other}`"
                )));
            }
        }
    }

    let schema = schema.ok_or_else(|| UsbKeyError::InvalidManifest("missing schema".to_string()))?;
    if schema != 1 {
        return Err(UsbKeyError::InvalidManifest(format!(
            "unsupported schema {schema} (expected 1)"
        )));
    }
    let version =
        version.ok_or_else(|| UsbKeyError::InvalidManifest("missing version".to_string()))?;
    let board = board.ok_or_else(|| UsbKeyError::InvalidManifest("missing board".to_string()))?;
    if board != EXPECTED_USB_KEY_BOARD {
        return Err(UsbKeyError::InvalidManifest(format!(
            "board mismatch `{board}` (expected `{EXPECTED_USB_KEY_BOARD}`)"
        )));
    }
    let layout = layout.ok_or_else(|| UsbKeyError::InvalidManifest("missing layout".to_string()))?;
    if !matches!(layout.as_str(), "split-toob" | "single-toob") {
        return Err(UsbKeyError::InvalidManifest(format!(
            "unsupported layout `{layout}`"
        )));
    }
    let kernel_rel =
        kernel_rel.ok_or_else(|| UsbKeyError::InvalidManifest("missing kernel".to_string()))?;
    let kernel_sha256 = kernel_sha256
        .ok_or_else(|| UsbKeyError::InvalidManifest("missing sha256.kernel".to_string()))?;

    if layout == "split-toob" && (initramfs_rel.is_none() || initramfs_sha256.is_none()) {
        return Err(UsbKeyError::InvalidManifest(
            "split-toob layout requires both initramfs and sha256.initramfs".to_string(),
        ));
    }
    if initramfs_rel.is_some() != initramfs_sha256.is_some() {
        return Err(UsbKeyError::InvalidManifest(
            "initramfs and sha256.initramfs must either both be present or both omitted"
                .to_string(),
        ));
    }

    Ok(ParsedUsbKeyManifest {
        schema,
        version,
        board,
        layout,
        kernel_rel,
        initramfs_rel,
        cmdline,
        kernel_sha256,
        initramfs_sha256,
    })
}

/// Parse detached `greenlight-usb.sig` accepting canonical 64-byte raw Ed25519 OR 128-hex ASCII.
pub fn parse_usb_key_signature(raw: &[u8]) -> Result<Ed25519Signature, UsbKeyError> {
    if raw.len() == 64 {
        let mut sig = [0u8; 64];
        sig.copy_from_slice(raw);
        return Ok(Ed25519Signature(sig));
    }
    let text = std::str::from_utf8(raw)
        .map_err(|_| UsbKeyError::InvalidSignature("signature neither 64 B raw nor UTF-8 hex".to_string()))?
        .trim();
    Ed25519Signature::from_hex(text).map_err(|e| UsbKeyError::InvalidSignature(e.to_string()))
}

/// Compare two `major.minor[.patch]` version strings (ignoring optional leading `'v'`).
pub fn is_version_newer(candidate: &str, current: &str) -> bool {
    let parse = |s: &str| -> (u32, u32, u32) {
        let clean = s.trim().trim_start_matches(['v', 'V']);
        let mut parts = clean.split('.').map(|p| {
            p.split('-')
                .next()
                .unwrap_or("")
                .parse::<u32>()
                .unwrap_or(0)
        });
        (
            parts.next().unwrap_or(0),
            parts.next().unwrap_or(0),
            parts.next().unwrap_or(0),
        )
    };
    parse(candidate) > parse(current)
}

/// Open a relative path beneath `root` checking EVERY intermediate path component against
/// symlinks (`symlink_metadata`) and opening the final file with `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`.
fn open_safe_usb_file(root: &Path, rel: &str, max_bytes: u64) -> Result<fs::File, UsbKeyError> {
    validate_usb_rel_path(rel)?;
    let root_meta = fs::symlink_metadata(root).map_err(|e| UsbKeyError::Io {
        path: root.to_path_buf(),
        source: e.to_string(),
    })?;
    if root_meta.file_type().is_symlink() || !root_meta.file_type().is_dir() {
        return Err(UsbKeyError::SymlinkRejected(root.to_path_buf()));
    }

    let mut cur = root.to_path_buf();
    let segs: Vec<&str> = rel.split('/').collect();
    for seg in &segs[..segs.len() - 1] {
        cur.push(seg);
        let m = fs::symlink_metadata(&cur).map_err(|e| {
            if e.kind() == std::io::ErrorKind::NotFound {
                UsbKeyError::PayloadMissing(cur.clone())
            } else {
                UsbKeyError::Io {
                    path: cur.clone(),
                    source: e.to_string(),
                }
            }
        })?;
        if m.file_type().is_symlink() || !m.file_type().is_dir() {
            return Err(UsbKeyError::SymlinkRejected(cur));
        }
    }
    cur.push(segs[segs.len() - 1]);
    let fmeta = fs::symlink_metadata(&cur).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            UsbKeyError::PayloadMissing(cur.clone())
        } else {
            UsbKeyError::Io {
                path: cur.clone(),
                source: e.to_string(),
            }
        }
    })?;
    if fmeta.file_type().is_symlink() {
        return Err(UsbKeyError::SymlinkRejected(cur));
    }

    let mut opts = OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC);
    let file = opts.open(&cur).map_err(|e| UsbKeyError::Io {
        path: cur.clone(),
        source: e.to_string(),
    })?;
    let opened_meta = file.metadata().map_err(|e| UsbKeyError::Io {
        path: cur.clone(),
        source: e.to_string(),
    })?;
    if !opened_meta.file_type().is_file() {
        return Err(UsbKeyError::SymlinkRejected(cur));
    }
    if opened_meta.len() > max_bytes {
        return Err(UsbKeyError::FileTooLarge {
            path: cur,
            max: max_bytes,
        });
    }
    Ok(file)
}

fn read_safe_usb_bytes(root: &Path, rel: &str, max_bytes: u64) -> Result<Vec<u8>, UsbKeyError> {
    let file = open_safe_usb_file(root, rel, max_bytes)?;
    let full = root.join(rel);
    let mut buf = Vec::new();
    file.take(max_bytes.saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| UsbKeyError::Io {
            path: full.clone(),
            source: e.to_string(),
        })?;
    if (buf.len() as u64) > max_bytes {
        return Err(UsbKeyError::FileTooLarge {
            path: full,
            max: max_bytes,
        });
    }
    Ok(buf)
}

fn verify_safe_usb_payload_sha256(
    root: &Path,
    rel: &str,
    expected: &Sha256Digest,
) -> Result<(), UsbKeyError> {
    let file = open_safe_usb_file(root, rel, MAX_USB_PAYLOAD_BYTES)?;
    let full = root.join(rel);
    let mut limited = file.take(MAX_USB_PAYLOAD_BYTES.saturating_add(1));
    let (actual, bytes) = Sha256::hash_reader(&mut limited).map_err(|e| UsbKeyError::Io {
        path: full.clone(),
        source: e.to_string(),
    })?;
    if bytes > MAX_USB_PAYLOAD_BYTES {
        return Err(UsbKeyError::FileTooLarge {
            path: full,
            max: MAX_USB_PAYLOAD_BYTES,
        });
    }
    if !actual.ct_eq(expected) {
        return Err(UsbKeyError::PayloadSha256Mismatch {
            path: full,
            expected: expected.to_hex(),
            actual: actual.to_hex(),
        });
    }
    Ok(())
}

/// Passive Ed25519 USB Key verifier with pinned public key.
#[derive(Debug, Clone)]
pub struct UsbKeyVerifier {
    public_key: Ed25519PublicKey,
    current_os_version: String,
}

impl UsbKeyVerifier {
    pub fn new(public_key: Ed25519PublicKey, current_os_version: impl Into<String>) -> Self {
        Self {
            public_key,
            current_os_version: current_os_version.into(),
        }
    }

    pub fn production_default() -> Self {
        let pk = Ed25519PublicKey::from_hex(DEFAULT_USB_KEY_PUBKEY_HEX)
            .expect("pinned default USB key Ed25519 public key hex must be valid");
        Self::new(pk, env!("CARGO_PKG_VERSION"))
    }

    /// Passively inspect `mount_dir` for a signed Greenlight USB Key.
    ///
    /// - Returns `Ok(None)` immediately if neither `greenlight-usb.toml` nor `greenlight-usb.sig`
    ///   exists (ordinary MP3/FLAC sticks remain pure USB Audio devices with zero error!).
    /// - Returns `Err(...)` fail-closed on any partial, unsigned, tampered, oversized, or symlinked key.
    pub fn verify_mount(
        &self,
        mount_dir: &Path,
        inserted_after_boot: bool,
    ) -> Result<Option<VerifiedUsbKeyInfo>, UsbKeyError> {
        let manifest_path = mount_dir.join(USB_KEY_MANIFEST_FILENAME);
        let sig_path = mount_dir.join(USB_KEY_SIG_FILENAME);

        let has_manifest = fs::symlink_metadata(&manifest_path).is_ok();
        let has_sig = fs::symlink_metadata(&sig_path).is_ok();
        if !has_manifest && !has_sig {
            return Ok(None);
        }
        if !has_manifest || !has_sig {
            return Err(UsbKeyError::InvalidSignature(
                "USB key missing paired manifest or signature".to_string(),
            ));
        }

        let manifest_bytes =
            read_safe_usb_bytes(mount_dir, USB_KEY_MANIFEST_FILENAME, MAX_USB_MANIFEST_BYTES)?;
        let sig_bytes = read_safe_usb_bytes(mount_dir, USB_KEY_SIG_FILENAME, MAX_USB_SIG_BYTES)?;
        let sig = parse_usb_key_signature(&sig_bytes)?;

        // 1. Verify pinned Ed25519 signature over raw manifest bytes FIRST (before trusting any fields!).
        self.public_key
            .verify(&manifest_bytes, &sig)
            .map_err(|e| UsbKeyError::InvalidSignature(e.to_string()))?;

        let manifest_text = std::str::from_utf8(&manifest_bytes)
            .map_err(|_| UsbKeyError::InvalidManifest("manifest is not valid UTF-8".to_string()))?;
        let parsed = parse_usb_key_manifest(manifest_text)?;

        // 2. Verify streaming SHA-256 of kernel & optional initramfs payloads (step-by-step O_NOFOLLOW).
        verify_safe_usb_payload_sha256(mount_dir, &parsed.kernel_rel, &parsed.kernel_sha256)?;
        if let (Some(initrd_rel), Some(initrd_sha)) =
            (parsed.initramfs_rel.as_deref(), parsed.initramfs_sha256.as_ref())
        {
            verify_safe_usb_payload_sha256(mount_dir, initrd_rel, initrd_sha)?;
        }

        let is_newer = is_version_newer(&parsed.version, &self.current_os_version);
        let kind = if is_newer {
            UsbKeyKind::Update
        } else {
            UsbKeyKind::Reinstall
        };

        Ok(Some(VerifiedUsbKeyInfo {
            kind,
            version: parsed.version,
            is_newer,
            inserted_after_boot,
            board: parsed.board,
            layout: parsed.layout,
            mount_path: mount_dir.display().to_string(),
            manifest_sha256: Sha256::hash_bytes(&manifest_bytes).to_hex(),
            kernel_rel_path: parsed.kernel_rel,
            kernel_sha256: parsed.kernel_sha256.to_hex(),
            initramfs_rel_path: parsed.initramfs_rel,
            initramfs_sha256: parsed.initramfs_sha256.map(|d| d.to_hex()),
            cmdline: parsed.cmdline,
        }))
    }
}

/// Result of passively scanning `/proc/mounts` for removable USB drives and signed USB Keys.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbScanResult {
    pub verified_key: Option<VerifiedUsbKeyInfo>,
    pub any_removable_usb_mounted: bool,
    pub safe_mount_paths: BTreeSet<String>,
    /// Safe `ro,noexec` removable FAT32 USB mounts carrying a valid `greenlight-dump-logs` marker.
    pub dump_log_mounts: Vec<PathBuf>,
}

/// Check whether `mount_dir` contains a regular non-symlink `greenlight-dump-logs` marker file
/// `<= 64 B` (`O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`, zero execution).
pub fn has_valid_dump_logs_marker(mount_dir: &Path) -> bool {
    let Ok(dir_meta) = fs::symlink_metadata(mount_dir) else {
        return false;
    };
    if dir_meta.file_type().is_symlink() || !dir_meta.file_type().is_dir() {
        return false;
    }
    let marker = mount_dir.join(USB_DUMP_LOGS_MARKER);
    let Ok(lmeta) = fs::symlink_metadata(&marker) else {
        return false;
    };
    if lmeta.file_type().is_symlink() || !lmeta.file_type().is_file() {
        return false;
    }
    let mut opts = OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC);
    let Ok(file) = opts.open(&marker) else {
        return false;
    };
    let Ok(meta) = file.metadata() else {
        return false;
    };
    meta.file_type().is_file() && meta.len() <= MAX_DUMP_MARKER_BYTES
}

/// Summary of a bounded passive USB diagnostic log snapshot (`greenlight-logs-<uptime>/`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiagnosticExportReport {
    pub output_dir: PathBuf,
    pub files_written: usize,
    pub bytes_written: u64,
    pub warnings: Vec<String>,
}

fn is_allowed_diagnostic_log_name(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    // Defense-in-depth zero-secret-leak guard: never export PSKs, keys, pairings, or vaults.
    for forbidden in [
        "psk", "secret", "key", "ltpk", "ltsk", "pairing", "vault", "shadow", "passwd", "token",
    ] {
        if lower.contains(forbidden) {
            return false;
        }
    }
    if !lower.starts_with("greenlight") {
        return false;
    }
    lower.ends_with(".log")
        || lower.ends_with(".txt")
        || lower.ends_with(".jsonl")
        || lower.ends_with(".glrec")
}

fn read_bounded_tail_nofollow(path: &Path, max_bytes: u64) -> Result<Vec<u8>, String> {
    use std::io::{Seek, SeekFrom};

    let lmeta = fs::symlink_metadata(path).map_err(|e| format!("lstat {}: {e}", path.display()))?;
    if lmeta.file_type().is_symlink() || !lmeta.file_type().is_file() {
        return Err(format!("refusing non-regular/symlink {}", path.display()));
    }
    let mut opts = OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC);
    let mut f = opts
        .open(path)
        .map_err(|e| format!("open {}: {e}", path.display()))?;
    let meta = f
        .metadata()
        .map_err(|e| format!("fstat {}: {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!("non-regular opened {}", path.display()));
    }
    let len = meta.len();
    if len > max_bytes {
        let _ = f.seek(SeekFrom::Start(len - max_bytes));
    }
    let mut buf = Vec::with_capacity(len.min(max_bytes) as usize);
    f.take(max_bytes)
        .read_to_end(&mut buf)
        .map_err(|e| format!("read {}: {e}", path.display()))?;
    Ok(buf)
}

fn write_and_sync_file(path: &Path, data: &[u8]) -> Result<(), String> {
    use std::io::Write;
    let mut opts = OpenOptions::new();
    opts.write(true).create_new(true);
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC);
    let mut f = opts
        .open(path)
        .map_err(|e| format!("create {}: {e}", path.display()))?;
    f.write_all(data)
        .map_err(|e| format!("write {}: {e}", path.display()))?;
    f.sync_all()
        .map_err(|e| format!("fsync {}: {e}", path.display()))
}

/// Write a bounded, zero-secret diagnostic snapshot into `<dest_mount>/greenlight-logs-<uptime>/`.
///
/// Caller is responsible for ensuring `dest_mount` is a verified removable FAT32 USB mount
/// remounted `rw,nosuid,nodev,noexec,noatime` and always restored to `ro` via RAII guard!
pub fn export_diagnostic_snapshot(
    dest_mount: &Path,
    uptime_secs: u64,
    lifecycle_snap: &SystemLifecycleSnapshot,
    dmesg_bytes: Option<&[u8]>,
    log_dirs: &[&Path],
    proc_files: &[(&str, &Path)],
) -> Result<DiagnosticExportReport, String> {
    let dir_meta = fs::symlink_metadata(dest_mount)
        .map_err(|e| format!("lstat dest mount {}: {e}", dest_mount.display()))?;
    if dir_meta.file_type().is_symlink() || !dir_meta.file_type().is_dir() {
        return Err(format!(
            "refusing non-directory/symlink dest mount {}",
            dest_mount.display()
        ));
    }

    let mut out_dir = None;
    for suffix in 0u32..100 {
        let name = if suffix == 0 {
            format!("greenlight-logs-{uptime_secs}")
        } else {
            format!("greenlight-logs-{uptime_secs}-{suffix}")
        };
        let candidate = dest_mount.join(name);
        if fs::symlink_metadata(&candidate).is_err() {
            fs::create_dir(&candidate)
                .map_err(|e| format!("mkdir {}: {e}", candidate.display()))?;
            out_dir = Some(candidate);
            break;
        }
    }
    let out_dir = out_dir.ok_or_else(|| "unable to allocate unique log snapshot dir".to_string())?;

    let mut files_written = 0usize;
    let mut bytes_written = 0u64;
    let mut warnings = Vec::new();

    fn write_bounded_entry(
        out_dir: &Path,
        rel: &str,
        data: &[u8],
        files_written: &mut usize,
        bytes_written: &mut u64,
        warnings: &mut Vec<String>,
    ) {
        if bytes_written.saturating_add(data.len() as u64) > MAX_DUMP_TOTAL_BYTES {
            warnings.push(format!("skipped {rel}: hit {MAX_DUMP_TOTAL_BYTES} B total cap"));
            return;
        }
        let target = out_dir.join(rel);
        match write_and_sync_file(&target, data) {
            Ok(()) => {
                *files_written += 1;
                *bytes_written = bytes_written.saturating_add(data.len() as u64);
            }
            Err(e) => warnings.push(e),
        }
    }

    // 1. Live SystemLifecycleSnapshot JSON (install mode, storage, 4 safety interlocks, VIP state).
    match serde_json::to_string_pretty(lifecycle_snap) {
        Ok(json) => write_bounded_entry(
            &out_dir,
            "lifecycle-status.json",
            json.as_bytes(),
            &mut files_written,
            &mut bytes_written,
            &mut warnings,
        ),
        Err(e) => warnings.push(format!("serialize lifecycle snapshot: {e}")),
    }

    // 2. Bounded kernel dmesg tail (last MAX_DUMP_LOG_FILE_BYTES).
    if let Some(dmesg) = dmesg_bytes
        && !dmesg.is_empty()
    {
        let start = dmesg.len().saturating_sub(MAX_DUMP_LOG_FILE_BYTES as usize);
        write_bounded_entry(
            &out_dir,
            "dmesg.txt",
            &dmesg[start..],
            &mut files_written,
            &mut bytes_written,
            &mut warnings,
        );
    }

    // 3. Allowlisted system/proc snapshots (cmdline, uptime, meminfo, mounts, healthy marker).
    let mut sys_info = String::new();
    for (label, path) in proc_files {
        sys_info.push_str(&format!("=== {label} ({}) ===\n", path.display()));
        match read_bounded_tail_nofollow(path, 64 * 1024) {
            Ok(bytes) => {
                sys_info.push_str(&String::from_utf8_lossy(&bytes));
                if !sys_info.ends_with('\n') {
                    sys_info.push('\n');
                }
            }
            Err(e) => sys_info.push_str(&format!("<unavailable: {e}>\n")),
        }
    }
    if !sys_info.is_empty() {
        write_bounded_entry(
            &out_dir,
            "system-info.txt",
            sys_info.as_bytes(),
            &mut files_written,
            &mut bytes_written,
            &mut warnings,
        );
    }

    // 4. Allowlisted bounded daemon / flight-recorder logs (zero secrets!).
    let logs_sub = out_dir.join("logs");
    let mut created_logs_sub = false;
    let mut copied_logs = 0usize;
    for dir in log_dirs {
        let Ok(entries) = fs::read_dir(dir) else {
            continue;
        };
        let mut names: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| {
                p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(is_allowed_diagnostic_log_name)
            })
            .collect();
        names.sort();
        for src in names {
            if copied_logs >= MAX_DUMP_FILES_PER_DIR {
                break;
            }
            let Some(fname) = src.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            match read_bounded_tail_nofollow(&src, MAX_DUMP_LOG_FILE_BYTES) {
                Ok(data) => {
                    if !created_logs_sub {
                        if let Err(e) = fs::create_dir(&logs_sub) {
                            warnings.push(format!("mkdir logs/: {e}"));
                            break;
                        }
                        created_logs_sub = true;
                    }
                    let dst_rel = format!("logs/{copied_logs:02}-{fname}");
                    write_bounded_entry(
                        &out_dir,
                        &dst_rel,
                        &data,
                        &mut files_written,
                        &mut bytes_written,
                        &mut warnings,
                    );
                    copied_logs += 1;
                }
                Err(e) => warnings.push(e),
            }
        }
    }

    // 5. Final manifest marker confirming clean completion before RO remount.
    let manifest = format!(
        "uptime_secs={uptime_secs}\nfiles_written={}\nbytes_written={bytes_written}\nwarnings={}\nDUMP_COMPLETE=1\n",
        files_written + 1,
        warnings.len()
    );
    let _ = write_and_sync_file(&out_dir.join("manifest.txt"), manifest.as_bytes()).map(|()| {
        files_written += 1;
        bytes_written = bytes_written.saturating_add(manifest.len() as u64);
    });

    if let Ok(d) = fs::File::open(&out_dir) {
        let _ = d.sync_all();
    }

    Ok(DiagnosticExportReport {
        output_dir: out_dir,
        files_written,
        bytes_written,
        warnings,
    })
}

/// Passively scan `/proc/mounts` for `ro,noexec,nosuid,nodev` removable FAT32 USB mounts,
/// returning both any verified Ed25519 USB Key and whether any removable USB mount is present
/// (so unplugging a first-boot install USB drive clears `first_boot_usb_present` cleanly).
pub fn scan_mounted_usb_state(
    proc_mounts: &str,
    platform: &dyn StoragePlatform,
    verifier: &UsbKeyVerifier,
    initial_mount_paths: &BTreeSet<String>,
) -> UsbScanResult {
    let mut verified_key = None;
    let mut any_removable_usb_mounted = false;
    let mut safe_mount_paths = BTreeSet::new();
    let mut dump_log_mounts = Vec::new();

    for entry in parse_proc_mounts(proc_mounts) {
        let base = base_block_device(&entry.device).unwrap_or_default();
        let sys = platform.inspect_sys_block(&base);
        if matches!(
            classify_device(&entry.device, &entry.fstype, &sys),
            DeviceSafety::SafeRemovable
        ) {
            any_removable_usb_mounted = true;
        }
        if is_safe_ro_noexec_usb_mount(&entry, platform).is_err() {
            continue;
        }
        let mp_str = entry.mount_point.display().to_string();
        safe_mount_paths.insert(mp_str.clone());
        if has_valid_dump_logs_marker(&entry.mount_point) {
            dump_log_mounts.push(entry.mount_point.clone());
        }
        if verified_key.is_none() {
            let inserted_after_boot = !initial_mount_paths.contains(&mp_str);
            if let Ok(Some(info)) = verifier.verify_mount(&entry.mount_point, inserted_after_boot) {
                verified_key = Some(info);
            }
        }
    }

    UsbScanResult {
        verified_key,
        any_removable_usb_mounted,
        safe_mount_paths,
        dump_log_mounts,
    }
}

/// Scan mounted `ro,noexec,nosuid,nodev` removable FAT32 USB mounts from `/proc/mounts`
/// (strictly passive, zero writes, zero auto-exec).
pub fn scan_mounted_usb_keys(
    proc_mounts: &str,
    platform: &dyn StoragePlatform,
    verifier: &UsbKeyVerifier,
    initial_mount_paths: &BTreeSet<String>,
) -> Option<VerifiedUsbKeyInfo> {
    scan_mounted_usb_state(proc_mounts, platform, verifier, initial_mount_paths).verified_key
}

/// Re-verify a previously accepted USB Key directly against live `/proc/mounts` AND disk
/// immediately prior to `kexec-stock` (Check #2 TOCTOU defense: ensures the mount is still
/// `ro,noexec,nosuid,nodev` removable FAT32 AND Ed25519 + SHA-256 + `manifest_sha256` still match).
pub fn reverify_live_usb_key_mount(
    proc_mounts: &str,
    platform: &dyn StoragePlatform,
    verifier: &UsbKeyVerifier,
    expected: &VerifiedUsbKeyInfo,
) -> Result<VerifiedUsbKeyInfo, UsbKeyError> {
    let expected_mount = Path::new(&expected.mount_path);
    let mount_ok = parse_proc_mounts(proc_mounts).into_iter().any(|entry| {
        entry.mount_point == expected_mount && is_safe_ro_noexec_usb_mount(&entry, platform).is_ok()
    });
    if !mount_ok {
        return Err(UsbKeyError::UnsafeMount(format!(
            "USB key mount {} is no longer a safe ro,noexec removable mount",
            expected.mount_path
        )));
    }
    match verifier.verify_mount(expected_mount, expected.inserted_after_boot)? {
        Some(fresh) if fresh.manifest_sha256 == expected.manifest_sha256 => Ok(fresh),
        Some(_) => Err(UsbKeyError::InvalidManifest(
            "USB key manifest changed between Check #1 and Check #2".to_string(),
        )),
        None => Err(UsbKeyError::PayloadMissing(expected_mount.to_path_buf())),
    }
}

// ── Exact Clean-Room `greenlight-boot kexec-stock` CLI Builder ───────────────

/// Build exact `/bin/greenlight-boot` arguments for Direct-IBC `RebootToStock`,
/// `~4 s` clean-room `Uninstall`, or Stage-0 safe `UsbUpdate` (locked with Track 2 `#53`).
pub fn build_kexec_stock_args(
    kind: SystemTransitionKind,
    stock_backup_path: &Path,
    usb_key: Option<&VerifiedUsbKeyInfo>,
) -> Result<Vec<String>, SafetyInterlockBlock> {
    if !verify_embedded_stock_backup(stock_backup_path) {
        return Err(SafetyInterlockBlock::BackupUnverified);
    }
    let backup = stock_backup_path.display().to_string();
    match kind {
        SystemTransitionKind::RebootToStock => Ok(vec![
            "kexec-stock".to_string(),
            "--ffx00-image".to_string(),
            backup,
        ]),
        SystemTransitionKind::Uninstall => Ok(vec![
            "kexec-stock".to_string(),
            "--ffx00-image".to_string(),
            backup,
            "--flash-helper-action".to_string(),
            "uninstall".to_string(),
            "--restore-erased-fill".to_string(),
        ]),
        SystemTransitionKind::Update => {
            let Some(key) = usb_key else {
                return Err(SafetyInterlockBlock::BackupUnverified);
            };
            let mount = Path::new(&key.mount_path);
            let kernel_full = mount.join(&key.kernel_rel_path);
            let mut args = vec![
                "kexec-stock".to_string(),
                "--ffx00-image".to_string(),
                backup,
                "--flash-helper-action".to_string(),
                "update".to_string(),
                "--kernel".to_string(),
                kernel_full.display().to_string(),
            ];
            if let Some(ref initrd_rel) = key.initramfs_rel_path {
                args.push("--initramfs".to_string());
                args.push(mount.join(initrd_rel).display().to_string());
            }
            if let Some(ref cmdline) = key.cmdline {
                args.push("--cmdline".to_string());
                args.push(cmdline.clone());
            }
            args.push("--expected-kernel-sha256".to_string());
            args.push(key.kernel_sha256.clone());
            if let Some(ref initrd_sha) = key.initramfs_sha256 {
                args.push("--expected-initramfs-sha256".to_string());
                args.push(initrd_sha.clone());
            }
            Ok(args)
        }
    }
}

// ── Double-Checked System Lifecycle Controller ───────────────────────────────

/// Authoritative in-daemon lifecycle controller holding storage mode, USB Key status,
/// first-boot notice state, live vehicle safety telemetry, and double-checked transition gating.
pub struct SystemLifecycleController {
    install_mode: InstallMode,
    storage_mode: SystemStorageMode,
    sd_card_inserted: bool,
    optional_sd_maps_present: bool,
    first_boot_usb_present: bool,
    usb_key: Option<VerifiedUsbKeyInfo>,
    transition: SystemTransitionState,
    telemetry: VehicleSafetyTelemetry,
    stock_backup_path: PathBuf,
    boot1_store: Option<Boot1Store>,
    usb_verifier: UsbKeyVerifier,
}

impl SystemLifecycleController {
    pub fn new(
        install_mode: InstallMode,
        bench_override: bool,
        stock_backup_path: PathBuf,
        boot1_store: Option<Boot1Store>,
        usb_verifier: UsbKeyVerifier,
    ) -> Self {
        let mut first_boot_usb_present = false;
        let storage_mode = if let Some(ref b1) = boot1_store {
            if let Ok(ctrl) = b1.load_control() {
                first_boot_usb_present = ctrl.block.first_boot_usb_notice_pending();
            }
            SystemStorageMode::InternalPersistent
        } else {
            SystemStorageMode::TemporaryRam
        };
        let telemetry = VehicleSafetyTelemetry {
            bench_override,
            ..VehicleSafetyTelemetry::default()
        };
        Self {
            install_mode,
            storage_mode,
            sd_card_inserted: false,
            optional_sd_maps_present: false,
            first_boot_usb_present,
            usb_key: None,
            transition: SystemTransitionState::Idle,
            telemetry,
            stock_backup_path,
            boot1_store,
            usb_verifier,
        }
    }

    /// T=0 zero-block-I/O constructor reading only in-memory `/proc/cmdline` so `DO_WDI` and
    /// FMVSS 111 `GPIO43` never stall on storage discovery. Call [`Self::attach_boot1_store`]
    /// from the background lifecycle watcher thread once hardware threads are live.
    pub fn from_cmdline_only() -> Self {
        let cmdline = fs::read_to_string("/proc/cmdline").unwrap_or_default();
        let install_mode = detect_install_mode_from_cmdline(&cmdline);
        let bench_override = detect_bench_override_from_cmdline(&cmdline);
        Self::new(
            install_mode,
            bench_override,
            PathBuf::from(DEFAULT_STOCK_FFX00_BACKUP_PATH),
            None,
            UsbKeyVerifier::production_default(),
        )
    }

    /// Attach an opened [`Boot1Store`] on the background lifecycle watcher thread and hydrate
    /// `first_boot_usb_present` from `GLC1` control flags.
    pub fn attach_boot1_store(&mut self, store: Boot1Store) {
        if let Ok(ctrl) = store.load_control() {
            self.first_boot_usb_present = ctrl.block.first_boot_usb_notice_pending();
        }
        if self.storage_mode == SystemStorageMode::TemporaryRam {
            self.storage_mode = SystemStorageMode::InternalPersistent;
        }
        self.boot1_store = Some(store);
    }

    pub fn from_live_cmu_env() -> Self {
        let cmdline = fs::read_to_string("/proc/cmdline").unwrap_or_default();
        let install_mode = detect_install_mode_from_cmdline(&cmdline);
        let bench_override = detect_bench_override_from_cmdline(&cmdline);
        let boot1_store = Boot1Store::open(DEFAULT_BOOT1_DEVICE, Boot1Policy::HardwareBoot1Only).ok();
        Self::new(
            install_mode,
            bench_override,
            PathBuf::from(DEFAULT_STOCK_FFX00_BACKUP_PATH),
            boot1_store,
            UsbKeyVerifier::production_default(),
        )
    }

    pub fn telemetry_mut(&mut self) -> &mut VehicleSafetyTelemetry {
        &mut self.telemetry
    }

    pub fn telemetry(&self) -> &VehicleSafetyTelemetry {
        &self.telemetry
    }

    pub fn install_mode(&self) -> InstallMode {
        self.install_mode
    }

    pub fn usb_verifier(&self) -> &UsbKeyVerifier {
        &self.usb_verifier
    }

    pub fn current_usb_key(&self) -> Option<VerifiedUsbKeyInfo> {
        self.usb_key.clone()
    }

    pub fn stock_backup_path(&self) -> &Path {
        &self.stock_backup_path
    }

    pub fn set_storage_state_with_boot1(
        &mut self,
        sd_gl_data_mounted: bool,
        boot1_active: bool,
        sd_card_inserted: bool,
        optional_sd_maps_present: bool,
    ) {
        self.sd_card_inserted = sd_card_inserted;
        self.optional_sd_maps_present = optional_sd_maps_present;
        self.storage_mode = if sd_gl_data_mounted {
            SystemStorageMode::SdCardData
        } else if boot1_active || self.boot1_store.is_some() {
            SystemStorageMode::InternalPersistent
        } else {
            SystemStorageMode::TemporaryRam
        };
    }

    /// Check #1 entry gate for non-blocking IPC/UI dispatch: verifies all interlocks and marks
    /// the transition `InProgress { progress_pct: Some(10) }` so duplicate triggers get `Busy`.
    pub fn begin_transition(
        &mut self,
        kind: SystemTransitionKind,
        now_ms: u64,
    ) -> Result<(), SafetyInterlockBlock> {
        if let Some(block) = self.first_block_for(kind, now_ms) {
            self.transition = SystemTransitionState::Blocked {
                kind,
                reason: block,
            };
            return Err(block);
        }
        self.transition = SystemTransitionState::InProgress {
            kind,
            progress_pct: Some(10),
        };
        Ok(())
    }

    /// Update in-progress percentage cleanly while background quiesce/verification runs.
    pub fn set_transition_progress(&mut self, kind: SystemTransitionKind, progress_pct: u8) {
        if matches!(self.transition, SystemTransitionState::InProgress { kind: k, .. } if k == kind)
        {
            self.transition = SystemTransitionState::InProgress {
                kind,
                progress_pct: Some(progress_pct.min(100)),
            };
        }
    }

    /// Check #2 pre-`kexec-stock` gate for asynchronous background runner: re-evaluates live
    /// telemetry + embedded Stock backup + (for `Update`) freshly re-verified USB Key before
    /// returning exact `/bin/greenlight-boot` arguments and advancing state to 90%.
    pub fn check2_and_build_kexec_args(
        &mut self,
        kind: SystemTransitionKind,
        now_ms: u64,
        reverified_usb_key: Option<&VerifiedUsbKeyInfo>,
    ) -> Result<Vec<String>, SafetyInterlockBlock> {
        let require_backup = match kind {
            SystemTransitionKind::Uninstall | SystemTransitionKind::Update => true,
            SystemTransitionKind::RebootToStock => self.install_mode == InstallMode::DirectIbc,
        };
        let backup_ok = verify_embedded_stock_backup(&self.stock_backup_path);
        if let Some(block) = self
            .telemetry
            .evaluate_blocks(now_ms, require_backup, backup_ok, false)
            .into_iter()
            .next()
        {
            self.transition = SystemTransitionState::Blocked {
                kind,
                reason: block,
            };
            return Err(block);
        }
        if kind == SystemTransitionKind::Update && reverified_usb_key.is_none() {
            let block = SafetyInterlockBlock::BackupUnverified;
            self.transition = SystemTransitionState::Blocked {
                kind,
                reason: block,
            };
            return Err(block);
        }
        let args = match build_kexec_stock_args(kind, &self.stock_backup_path, reverified_usb_key) {
            Ok(a) => a,
            Err(block) => {
                self.transition = SystemTransitionState::Blocked {
                    kind,
                    reason: block,
                };
                return Err(block);
            }
        };
        self.transition = SystemTransitionState::InProgress {
            kind,
            progress_pct: Some(90),
        };
        Ok(args)
    }

    /// Record final outcome after `kexec-stock` or `skip-once` execution finishes (or aborts).
    pub fn finish_transition(
        &mut self,
        kind: SystemTransitionKind,
        outcome: Result<(), SafetyInterlockBlock>,
    ) {
        self.transition = match outcome {
            Ok(()) => SystemTransitionState::Complete { kind },
            Err(reason) => SystemTransitionState::Blocked { kind, reason },
        };
    }

    /// Reset an unstarted `InProgress` transition back to `Idle` (e.g., if no executor is attached).
    pub fn abort_unstarted_transition(&mut self) {
        if matches!(self.transition, SystemTransitionState::InProgress { .. }) {
            self.transition = SystemTransitionState::Idle;
        }
    }

    pub fn set_storage_state(
        &mut self,
        sd_gl_data_mounted: bool,
        sd_card_inserted: bool,
        optional_sd_maps_present: bool,
    ) {
        self.sd_card_inserted = sd_card_inserted;
        self.optional_sd_maps_present = optional_sd_maps_present;
        self.storage_mode = if sd_gl_data_mounted {
            SystemStorageMode::SdCardData
        } else if self.boot1_store.is_some() {
            SystemStorageMode::InternalPersistent
        } else {
            SystemStorageMode::TemporaryRam
        };
    }

    pub fn set_first_boot_usb_present(&mut self, present: bool) {
        self.first_boot_usb_present = present;
        if !present {
            self.clear_boot1_first_boot_flag();
        }
    }

    pub fn dismiss_first_boot_notice(&mut self) {
        self.set_first_boot_usb_present(false);
    }

    fn clear_boot1_first_boot_flag(&self) {
        if let Some(ref b1) = self.boot1_store
            && let Ok(ctrl) = b1.load_control()
            && ctrl.block.first_boot_usb_notice_pending()
        {
            let _ = b1.save_control_flags(ctrl.block.flags & !GLC1_FLAG_FIRST_BOOT_USB_NOTICE);
        }
    }

    /// Update verified USB Key presence (and auto-clear `first_boot_usb_present` when USB unplugs).
    pub fn set_usb_key(&mut self, key: Option<VerifiedUsbKeyInfo>, any_usb_drive_present: bool) {
        self.usb_key = key;
        if !any_usb_drive_present && self.first_boot_usb_present {
            self.set_first_boot_usb_present(false);
        }
    }

    pub fn dismiss_transition_blocked(&mut self) {
        if matches!(self.transition, SystemTransitionState::Blocked { .. }) {
            self.transition = SystemTransitionState::Idle;
        }
    }

    pub fn first_block_for(
        &self,
        kind: SystemTransitionKind,
        now_ms: u64,
    ) -> Option<SafetyInterlockBlock> {
        let busy = matches!(self.transition, SystemTransitionState::InProgress { .. });
        let require_backup = match kind {
            SystemTransitionKind::Uninstall | SystemTransitionKind::Update => true,
            SystemTransitionKind::RebootToStock => self.install_mode == InstallMode::DirectIbc,
        };
        if kind == SystemTransitionKind::Uninstall && self.install_mode != InstallMode::DirectIbc {
            return Some(SafetyInterlockBlock::BackupUnverified);
        }
        if kind == SystemTransitionKind::Update && self.usb_key.is_none() {
            return Some(SafetyInterlockBlock::BackupUnverified);
        }
        let backup_ok = verify_embedded_stock_backup(&self.stock_backup_path);
        self.telemetry
            .evaluate_blocks(now_ms, require_backup, backup_ok, busy)
            .into_iter()
            .next()
    }

    pub fn snapshot(&self, now_ms: u64) -> SystemLifecycleSnapshot {
        let backup_ok = verify_embedded_stock_backup(&self.stock_backup_path);
        let busy = matches!(self.transition, SystemTransitionState::InProgress { .. });
        let interlocks = self.telemetry.snapshot(now_ms, backup_ok, busy);
        SystemLifecycleSnapshot {
            install_mode: self.install_mode,
            storage_mode: self.storage_mode,
            storage_label: self.storage_mode.display_label().to_string(),
            sd_card_inserted: self.sd_card_inserted,
            optional_sd_maps_present: self.optional_sd_maps_present,
            first_boot_usb_present: self.first_boot_usb_present,
            vehicle_moving: self.telemetry.is_vehicle_moving(now_ms),
            uninstall_block: self.first_block_for(SystemTransitionKind::Uninstall, now_ms),
            update_block: self.first_block_for(SystemTransitionKind::Update, now_ms),
            reboot_stock_block: self.first_block_for(SystemTransitionKind::RebootToStock, now_ms),
            usb_key: self.usb_key.clone(),
            transition: self.transition,
            interlocks,
        }
    }

    /// Execute a double-checked fail-closed lifecycle transition:
    /// 1. **Interlock Check #1 (UI/IPC request entry):** verifies all 4 hardware interlocks +
    ///    embedded Stock backup (+ verified USB Key for Update).
    /// 2. Transitions state to `InProgress { kind, progress_pct: Some(25) }` and runs `pre_quiesce`.
    /// 3. **Interlock Check #2 (Immediately prior to `kexec-stock`!):** refreshes live telemetry via
    ///    `refresh_telemetry`, re-verifies all 4 hardware interlocks + Stock backup + (for Update)
    ///    re-verifies the USB Key's Ed25519 signature & payload SHA-256 on disk!
    /// 4. ONLY if Check #2 passes 100%, invokes `exec_kexec(args)`. Otherwise aborts cleanly,
    ///    sets `SystemTransitionState::Blocked { kind, reason }`, and NEVER invokes `kexec-stock`!
    pub fn execute_double_checked<FQ, FR, FE>(
        &mut self,
        kind: SystemTransitionKind,
        t_check1_ms: u64,
        mut pre_quiesce: FQ,
        mut refresh_telemetry: FR,
        mut exec_kexec: FE,
    ) -> Result<Vec<String>, SafetyInterlockBlock>
    where
        FQ: FnMut(),
        FR: FnMut(&mut VehicleSafetyTelemetry) -> u64,
        FE: FnMut(&[String]) -> Result<(), SafetyInterlockBlock>,
    {
        // CHECK #1 — Request-time gate
        if let Some(block) = self.first_block_for(kind, t_check1_ms) {
            self.transition = SystemTransitionState::Blocked {
                kind,
                reason: block,
            };
            return Err(block);
        }

        self.transition = SystemTransitionState::InProgress {
            kind,
            progress_pct: Some(25),
        };
        pre_quiesce();

        // CHECK #2 — Pre-kexec re-verification right before handing off to kernel!
        let t_check2_ms = refresh_telemetry(&mut self.telemetry);
        let require_backup = match kind {
            SystemTransitionKind::Uninstall | SystemTransitionKind::Update => true,
            SystemTransitionKind::RebootToStock => self.install_mode == InstallMode::DirectIbc,
        };
        let backup_ok = verify_embedded_stock_backup(&self.stock_backup_path);
        if let Some(block) = self
            .telemetry
            .evaluate_blocks(t_check2_ms, require_backup, backup_ok, false)
            .into_iter()
            .next()
        {
            self.transition = SystemTransitionState::Blocked {
                kind,
                reason: block,
            };
            return Err(block);
        }

        // For Update: re-verify Ed25519 signature + payload SHA-256 right before kexec!
        let verified_key = if kind == SystemTransitionKind::Update {
            let Some(ref cur_key) = self.usb_key else {
                let block = SafetyInterlockBlock::BackupUnverified;
                self.transition = SystemTransitionState::Blocked {
                    kind,
                    reason: block,
                };
                return Err(block);
            };
            let mount_path = Path::new(&cur_key.mount_path);
            match self
                .usb_verifier
                .verify_mount(mount_path, cur_key.inserted_after_boot)
            {
                Ok(Some(fresh)) if fresh.manifest_sha256 == cur_key.manifest_sha256 => Some(fresh),
                _ => {
                    let block = SafetyInterlockBlock::BackupUnverified;
                    self.transition = SystemTransitionState::Blocked {
                        kind,
                        reason: block,
                    };
                    return Err(block);
                }
            }
        } else {
            None
        };

        let args = match build_kexec_stock_args(kind, &self.stock_backup_path, verified_key.as_ref()) {
            Ok(a) => a,
            Err(block) => {
                self.transition = SystemTransitionState::Blocked {
                    kind,
                    reason: block,
                };
                return Err(block);
            }
        };

        self.transition = SystemTransitionState::InProgress {
            kind,
            progress_pct: Some(90),
        };
        if let Err(block) = exec_kexec(&args) {
            self.transition = SystemTransitionState::Blocked {
                kind,
                reason: block,
            };
            return Err(block);
        }
        self.transition = SystemTransitionState::Complete { kind };
        Ok(args)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_persist::{MockStoragePlatform, SysBlockInfo};
    use greenlight_sync::crypto::Ed25519SigningKey;
    use std::os::unix::fs::symlink;

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "gl-syslife-test-{tag}-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn make_valid_stock_backup(path: &Path) {
        let mut buf = vec![0u8; STOCK_FFX00_BACKUP_BYTES as usize];
        buf[0..4].copy_from_slice(b"TOOB");
        fs::write(path, buf).unwrap();
    }

    fn make_signed_usb_key(
        dir: &Path,
        seed: &[u8; 32],
        version: &str,
        layout: &str,
        hex_sig: bool,
    ) -> Ed25519PublicKey {
        fs::create_dir_all(dir.join("greenlight")).unwrap();
        let kern = b"FAKE_ARM_ZIMAGE_PAYLOAD";
        let initrd = b"FAKE_ZSTD_INITRAMFS_PAYLOAD";
        fs::write(dir.join("greenlight/zImage"), kern).unwrap();
        if layout == "split-toob" {
            fs::write(dir.join("greenlight/initramfs.cpio.zst"), initrd).unwrap();
        }
        let ksha = Sha256::hash_bytes(kern).to_hex();
        let isha = Sha256::hash_bytes(initrd).to_hex();
        let mut toml = format!(
            "schema = 1\n\
             version = \"{version}\"\n\
             board = \"{EXPECTED_USB_KEY_BOARD}\"\n\
             layout = \"{layout}\"\n\
             kernel = \"greenlight/zImage\"\n\
             cmdline = \"greenlight.direct_ibc=1\"\n"
        );
        if layout == "split-toob" {
            toml.push_str("initramfs = \"greenlight/initramfs.cpio.zst\"\n");
        }
        toml.push_str(&format!("[sha256]\nkernel = \"{ksha}\"\n"));
        if layout == "split-toob" {
            toml.push_str(&format!("initramfs = \"{isha}\"\n"));
        }
        fs::write(dir.join(USB_KEY_MANIFEST_FILENAME), toml.as_bytes()).unwrap();
        let sk = Ed25519SigningKey::from_seed(*seed);
        let sig = sk.sign(toml.as_bytes());
        if hex_sig {
            fs::write(dir.join(USB_KEY_SIG_FILENAME), format!("{}\n", sig.to_hex())).unwrap();
        } else {
            fs::write(dir.join(USB_KEY_SIG_FILENAME), sig.0).unwrap();
        }
        sk.public_key()
    }

    #[test]
    fn all_four_safety_interlocks_fail_closed_including_stale_vip_and_bench_override() {
        let mut t = VehicleSafetyTelemetry::default();

        // Absent VIP telemetry fails closed with TelemetryUnavailable!
        let b0 = t.evaluate_blocks(10_000, true, true, false);
        assert_eq!(b0, vec![SafetyInterlockBlock::TelemetryUnavailable]);

        // Populate all 4 live passing signals -> ALL CLEAR.
        t.acc_on = true;
        t.reverse_active = false;
        t.update_speed(0, 10_000);
        t.update_parked(true, 10_000);
        t.update_battery_mv(12_400, 10_000);
        assert!(t.evaluate_blocks(10_500, true, true, false).is_empty());

        // Stale speed/park (> 5 s) fails closed!
        assert_eq!(
            t.evaluate_blocks(16_000, true, true, false),
            vec![SafetyInterlockBlock::TelemetryUnavailable]
        );

        // Refresh speed/park, let battery go stale (> 10 s) -> fails closed!
        t.update_speed(0, 21_000);
        t.update_parked(true, 21_000);
        assert_eq!(
            t.evaluate_blocks(21_000, true, true, false),
            vec![SafetyInterlockBlock::TelemetryUnavailable]
        );

        // Low battery (< 11.8 V) -> LowBattery!
        t.update_battery_mv(11_799, 21_000);
        assert_eq!(
            t.evaluate_blocks(21_000, true, true, false),
            vec![SafetyInterlockBlock::LowBattery]
        );
        t.update_battery_mv(11_800, 21_000);
        assert!(t.evaluate_blocks(21_000, true, true, false).is_empty());

        // Moving (VIP speed > 0) -> NotParked!
        t.record_vip_wheel_speed_raw(&[0x05, 0x00], 21_500);
        assert_eq!(
            t.evaluate_blocks(21_500, true, true, false),
            vec![SafetyInterlockBlock::NotParked]
        );
        t.record_vip_wheel_speed_raw(&[0x00, 0x00], 22_000);
        t.update_parked(true, 22_000);

        // Reverse GPIO43 -> InReverse; ACC OFF -> AccOff; Missing backup -> BackupUnverified.
        t.reverse_active = true;
        assert!(
            t.evaluate_blocks(22_000, true, true, false)
                .contains(&SafetyInterlockBlock::InReverse)
        );
        t.reverse_active = false;
        t.acc_on = false;
        assert!(
            t.evaluate_blocks(22_000, true, true, false)
                .contains(&SafetyInterlockBlock::AccOff)
        );
        t.acc_on = true;
        assert_eq!(
            t.evaluate_blocks(22_000, true, false, false),
            vec![SafetyInterlockBlock::BackupUnverified]
        );

        // Bench override (`greenlight.bench=1`) tolerates absent CAN telemetry ONLY,
        // NEVER overriding FMVSS 111 Reverse, ACC OFF, live motion, or live low battery!
        let mut bench = VehicleSafetyTelemetry {
            bench_override: true,
            ..VehicleSafetyTelemetry::default()
        };
        assert!(bench.evaluate_blocks(5_000, true, true, false).is_empty());
        bench.reverse_active = true;
        assert_eq!(
            bench.evaluate_blocks(5_000, true, true, false),
            vec![SafetyInterlockBlock::InReverse]
        );
        bench.reverse_active = false;
        bench.update_battery_mv(11_200, 5_000);
        assert_eq!(
            bench.evaluate_blocks(5_000, true, true, false),
            vec![SafetyInterlockBlock::LowBattery]
        );

        // Exact cmdline token match (rejects substrings!).
        assert!(!detect_bench_override_from_cmdline("foo_greenlight.bench=1"));
        assert!(detect_bench_override_from_cmdline(
            "console=ttymxc1,115200 greenlight.bench=1 rdinit=/init"
        ));
        assert_eq!(
            detect_install_mode_from_cmdline("console=ttymxc1,115200 greenlight.direct_ibc=1"),
            InstallMode::DirectIbc
        );
        assert_eq!(
            detect_install_mode_from_cmdline("console=ttymxc1,115200 rdinit=/init"),
            InstallMode::SdOnly
        );
    }

    #[test]
    fn double_checked_executor_rechecks_interlocks_immediately_before_kexec_stock() {
        let dir = temp_dir("double-check");
        let backup = dir.join("ffx00-stock.bin");
        make_valid_stock_backup(&backup);

        let seed = [0x42u8; 32];
        let pk = Ed25519SigningKey::from_seed(seed).public_key();
        let mut ctrl = SystemLifecycleController::new(
            InstallMode::DirectIbc,
            false,
            backup.clone(),
            None,
            UsbKeyVerifier::new(pk, "2.0.0"),
        );
        ctrl.telemetry_mut().update_speed(0, 1_000);
        ctrl.telemetry_mut().update_parked(true, 1_000);
        ctrl.telemetry_mut().update_battery_mv(12_500, 1_000);

        // Case 1: Check #1 passes, then Reverse engages BEFORE Check #2 -> kexec MUST NEVER run!
        let mut kexec_called = false;
        let res = ctrl.execute_double_checked(
            SystemTransitionKind::Uninstall,
            1_100,
            || {},
            |t| {
                t.reverse_active = true;
                1_200
            },
            |_args| {
                kexec_called = true;
                Ok(())
            },
        );
        assert_eq!(res, Err(SafetyInterlockBlock::InReverse));
        assert!(!kexec_called, "kexec-stock MUST NOT run when Check #2 trips");
        assert_eq!(
            ctrl.snapshot(1_200).transition,
            SystemTransitionState::Blocked {
                kind: SystemTransitionKind::Uninstall,
                reason: SafetyInterlockBlock::InReverse,
            }
        );

        // Dismiss blocked state, clear Reverse -> both Check #1 and Check #2 pass and build exact CLI!
        ctrl.dismiss_transition_blocked();
        ctrl.telemetry_mut().reverse_active = false;
        let mut captured_args = Vec::new();
        let ok = ctrl
            .execute_double_checked(
                SystemTransitionKind::Uninstall,
                1_300,
                || {},
                |_t| 1_350,
                |args| {
                    captured_args = args.to_vec();
                    Ok(())
                },
            )
            .unwrap();
        assert_eq!(ok, captured_args);
        assert_eq!(
            captured_args,
            vec![
                "kexec-stock",
                "--ffx00-image",
                backup.to_str().unwrap(),
                "--flash-helper-action",
                "uninstall",
                "--restore-erased-fill",
            ]
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn passive_ed25519_usb_key_verifier_handles_audio_sticks_valid_keys_and_adversarial_attacks() {
        let dir = temp_dir("usb-key");
        let seed = [0x77u8; 32];
        let pk = Ed25519SigningKey::from_seed(seed).public_key();
        let verifier = UsbKeyVerifier::new(pk, "2.0.0");

        // 1. Ordinary MP3/FLAC FAT32 stick -> Ok(None) (pure USB Audio, untouched!).
        let audio_dir = dir.join("audio-stick");
        fs::create_dir_all(&audio_dir).unwrap();
        fs::write(audio_dir.join("01-song.flac"), b"fLaC").unwrap();
        assert_eq!(verifier.verify_mount(&audio_dir, true).unwrap(), None);

        // 2. Valid signed split-toob USB Key (raw 64 B sig, newer version -> Update).
        let valid_dir = dir.join("valid-split");
        make_signed_usb_key(&valid_dir, &seed, "2.1.0", "split-toob", false);
        let info = verifier.verify_mount(&valid_dir, true).unwrap().unwrap();
        assert_eq!(info.kind, UsbKeyKind::Update);
        assert!(info.is_newer);
        assert!(info.inserted_after_boot);
        assert_eq!(info.version, "2.1.0");
        assert_eq!(info.layout, "split-toob");
        assert!(info.initramfs_rel_path.is_some());

        // 3. Valid signed single-toob USB Key (128-hex sig, same version -> Reinstall).
        let single_dir = dir.join("valid-single");
        make_signed_usb_key(&single_dir, &seed, "2.0.0", "single-toob", true);
        let info2 = verifier.verify_mount(&single_dir, false).unwrap().unwrap();
        assert_eq!(info2.kind, UsbKeyKind::Reinstall);
        assert!(!info2.is_newer);
        assert!(!info2.inserted_after_boot);
        assert!(info2.initramfs_rel_path.is_none());

        // 4. Adversarial: tampered manifest -> InvalidSignature.
        let tamper_m = dir.join("tamper-manifest");
        make_signed_usb_key(&tamper_m, &seed, "2.1.0", "split-toob", false);
        let mut raw_m = fs::read_to_string(tamper_m.join(USB_KEY_MANIFEST_FILENAME)).unwrap();
        raw_m.push_str("\n# evil\n");
        fs::write(tamper_m.join(USB_KEY_MANIFEST_FILENAME), raw_m).unwrap();
        assert!(matches!(
            verifier.verify_mount(&tamper_m, true),
            Err(UsbKeyError::InvalidSignature(_))
        ));

        // 5. Adversarial: tampered kernel payload -> PayloadSha256Mismatch.
        let tamper_p = dir.join("tamper-payload");
        make_signed_usb_key(&tamper_p, &seed, "2.1.0", "split-toob", false);
        fs::write(tamper_p.join("greenlight/zImage"), b"EVIL_KERNEL").unwrap();
        assert!(matches!(
            verifier.verify_mount(&tamper_p, true),
            Err(UsbKeyError::PayloadSha256Mismatch { .. })
        ));

        // 6. Adversarial: wrong signing key -> InvalidSignature.
        let wrong_key_dir = dir.join("wrong-key");
        let _ = make_signed_usb_key(&wrong_key_dir, &[0x99u8; 32], "2.1.0", "split-toob", false);
        assert!(matches!(
            verifier.verify_mount(&wrong_key_dir, true),
            Err(UsbKeyError::InvalidSignature(_))
        ));

        // 7. Adversarial: oversized manifest (> 16 KiB) -> FileTooLarge.
        let big_dir = dir.join("oversized");
        make_signed_usb_key(&big_dir, &seed, "2.1.0", "split-toob", false);
        fs::write(
            big_dir.join(USB_KEY_MANIFEST_FILENAME),
            vec![b'A'; (MAX_USB_MANIFEST_BYTES + 1) as usize],
        )
        .unwrap();
        assert!(matches!(
            verifier.verify_mount(&big_dir, true),
            Err(UsbKeyError::FileTooLarge { .. })
        ));

        // 8. Adversarial: symlinked manifest & symlinked payload -> SymlinkRejected.
        let sym_m = dir.join("sym-manifest");
        make_signed_usb_key(&sym_m, &seed, "2.1.0", "split-toob", false);
        fs::remove_file(sym_m.join(USB_KEY_MANIFEST_FILENAME)).unwrap();
        symlink(
            valid_dir.join(USB_KEY_MANIFEST_FILENAME),
            sym_m.join(USB_KEY_MANIFEST_FILENAME),
        )
        .unwrap();
        assert!(matches!(
            verifier.verify_mount(&sym_m, true),
            Err(UsbKeyError::SymlinkRejected(_))
        ));

        let sym_p = dir.join("sym-payload");
        make_signed_usb_key(&sym_p, &seed, "2.1.0", "split-toob", false);
        fs::remove_file(sym_p.join("greenlight/zImage")).unwrap();
        symlink(
            valid_dir.join("greenlight/zImage"),
            sym_p.join("greenlight/zImage"),
        )
        .unwrap();
        assert!(matches!(
            verifier.verify_mount(&sym_p, true),
            Err(UsbKeyError::SymlinkRejected(_))
        ));

        // 9. Mount-flags safety guard: rejects rw or missing noexec/nosuid/nodev or internal flash.
        let mut mock = MockStoragePlatform::default();
        mock.sys_blocks.insert(
            "sda".to_string(),
            SysBlockInfo {
                removable: Some(true),
                sysfs_target: Some("../devices/platform/usb/sda".to_string()),
                device_type: None,
            },
        );
        let good_mount = MountEntry {
            device: "/dev/sda1".to_string(),
            mount_point: valid_dir.clone(),
            fstype: "vfat".to_string(),
            read_only: true,
            options: "ro,noatime,nosuid,nodev,noexec".to_string(),
        };
        assert!(is_safe_ro_noexec_usb_mount(&good_mount, &mock).is_ok());

        let rw_mount = MountEntry {
            read_only: false,
            options: "rw,noatime,nosuid,nodev,noexec".to_string(),
            ..good_mount.clone()
        };
        assert!(is_safe_ro_noexec_usb_mount(&rw_mount, &mock).is_err());

        let exec_mount = MountEntry {
            options: "ro,noatime,nosuid,nodev".to_string(),
            ..good_mount
        };
        assert!(is_safe_ro_noexec_usb_mount(&exec_mount, &mock).is_err());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn passive_usb_dump_logs_marker_and_bounded_zero_secret_snapshot() {
        let dir = temp_dir("dump-logs");
        let usb_plain = dir.join("usb-mp3");
        let usb_marker = dir.join("usb-dump");
        let usb_symlink = dir.join("usb-sym");
        let usb_oversize = dir.join("usb-big");
        let src_logs = dir.join("src-logs");
        fs::create_dir_all(&usb_plain).unwrap();
        fs::create_dir_all(&usb_marker).unwrap();
        fs::create_dir_all(&usb_symlink).unwrap();
        fs::create_dir_all(&usb_oversize).unwrap();
        fs::create_dir_all(&src_logs).unwrap();

        // 1. Marker validation: empty regular file accepted; MP3, symlink, and >64 B rejected!
        fs::write(usb_plain.join("track01.mp3"), b"ID3").unwrap();
        assert!(!has_valid_dump_logs_marker(&usb_plain));

        fs::write(usb_marker.join(USB_DUMP_LOGS_MARKER), b"").unwrap();
        assert!(has_valid_dump_logs_marker(&usb_marker));

        symlink(
            usb_marker.join(USB_DUMP_LOGS_MARKER),
            usb_symlink.join(USB_DUMP_LOGS_MARKER),
        )
        .unwrap();
        assert!(!has_valid_dump_logs_marker(&usb_symlink));

        fs::write(
            usb_oversize.join(USB_DUMP_LOGS_MARKER),
            vec![b'x'; (MAX_DUMP_MARKER_BYTES + 1) as usize],
        )
        .unwrap();
        assert!(!has_valid_dump_logs_marker(&usb_oversize));

        // 2. scan_mounted_usb_state surfaces dump_log_mounts ONLY for safe ro,noexec removable mounts!
        let mut mock = MockStoragePlatform::default();
        mock.sys_blocks.insert(
            "sda".to_string(),
            SysBlockInfo {
                removable: Some(true),
                sysfs_target: Some("../devices/platform/usb/sda".to_string()),
                device_type: None,
            },
        );
        let mounts_txt = format!(
            "/dev/sda1 {} vfat ro,noatime,nosuid,nodev,noexec 0 0\n\
             /dev/sda2 {} vfat ro,noatime,nosuid,nodev,noexec 0 0\n",
            usb_plain.display(),
            usb_marker.display()
        );
        let scan = scan_mounted_usb_state(
            &mounts_txt,
            &mock,
            &UsbKeyVerifier::production_default(),
            &BTreeSet::new(),
        );
        assert_eq!(scan.dump_log_mounts, vec![usb_marker.clone()]);

        // 3. Bounded export: copies greenlightd.log tail + dmesg + lifecycle JSON, NEVER exports secrets!
        let mut big_log = vec![b'A'; (MAX_DUMP_LOG_FILE_BYTES + 128) as usize];
        big_log.extend_from_slice(b"TAIL_MARKER_OK\n");
        fs::write(src_logs.join("greenlightd.log"), &big_log).unwrap();
        fs::write(src_logs.join("greenlight-wifi-psk.log"), b"SUPER_SECRET_PSK").unwrap();
        fs::write(src_logs.join("greenlight-pairings.txt"), b"LTPK_SECRET").unwrap();
        fs::write(src_logs.join("wifi-psk"), b"SECRET_WIFI_PSK").unwrap();
        symlink(
            src_logs.join("greenlightd.log"),
            src_logs.join("greenlight-sym.log"),
        )
        .unwrap();
        let fake_cmdline = dir.join("cmdline");
        fs::write(&fake_cmdline, b"console=ttymxc1,115200 greenlight.direct_ibc=1\n").unwrap();

        let ctrl = SystemLifecycleController::new(
            InstallMode::DirectIbc,
            false,
            dir.join("missing.bin"),
            None,
            UsbKeyVerifier::production_default(),
        );
        let snap = ctrl.snapshot(1_000);
        let rep = export_diagnostic_snapshot(
            &usb_marker,
            42,
            &snap,
            Some(b"[0.10] Linux 7.3.7-greenlight\n"),
            &[src_logs.as_path()],
            &[("cmdline", fake_cmdline.as_path())],
        )
        .unwrap();

        assert_eq!(rep.output_dir, usb_marker.join("greenlight-logs-42"));
        assert!(
            fs::read_to_string(rep.output_dir.join("manifest.txt"))
                .unwrap()
                .contains("DUMP_COMPLETE=1")
        );
        assert!(
            fs::read_to_string(rep.output_dir.join("lifecycle-status.json"))
                .unwrap()
                .contains("direct_ibc")
        );
        assert_eq!(
            fs::read_to_string(rep.output_dir.join("dmesg.txt")).unwrap(),
            "[0.10] Linux 7.3.7-greenlight\n"
        );
        let log_dump = fs::read_to_string(rep.output_dir.join("logs/00-greenlightd.log")).unwrap();
        assert_eq!(log_dump.len(), MAX_DUMP_LOG_FILE_BYTES as usize);
        assert!(log_dump.ends_with("TAIL_MARKER_OK\n"));
        // Verify ZERO secret files or symlinked logs were copied!
        let exported_names: Vec<String> = fs::read_dir(rep.output_dir.join("logs"))
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(exported_names, vec!["00-greenlightd.log".to_string()]);

        let _ = fs::remove_dir_all(&dir);
    }
}
