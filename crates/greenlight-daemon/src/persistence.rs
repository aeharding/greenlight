//! Non-blocking Persistent State & 0.41 s ACC-OFF Quiesce Coordinator for `greenlightd` (#27).
//!
//! Bridges `greenlight-persist` (`GL_DATA p4`) into `greenlight-daemon` without EVER stalling
//! the 60 Hz DRM/KMS compositor, 400 ms `DO_WDI` hardware watchdog, or 0 ms FMVSS 111 Reverse:
//! - On `StoragePolicy::RemovableOnly`, [`PersistRuntime::start_native`] is strictly O(1)
//!   non-blocking — initial `PersistManager::open()` (auto-mount + `probe_writable`) executes
//!   exclusively inside the background `gl-persist-worker` thread!
//! - Any pre-mount settings or pairing mutations are recorded as field-level patches/ops and
//!   merged cleanly on top of persisted `GL_DATA` state once storage attaches (zero lost prefs!).
//! - High-frequency mutations (volume knob, Night Trim slider, manual FM tune) coalesce and
//!   debounce (`DEFAULT_DEBOUNCE = 1500 ms`) while discrete settings, presets, and pairing
//!   changes flush immediately on `gl-persist-worker`.
//! - On `PowerEvent::AccChanged { on: false }` / `ShutdownRequested`,
//!   [`PersistRuntime::trigger_acc_off_quiesce`] returns in `< 0.1 ms` and enforces **single-flight**
//!   isolated quiesce via [`spawn_quiesce_mounted_only_with_pending`] (`<= 250 ms` budget,
//!   including pending dirty settings/pairings + `vaults_to_clear` + `cancel_remount` guard).
//!   If an in-flight worker FD triggers `EBUSY` (`QuiescedPartial`), `gl-persist-worker`
//!   immediately retries `quiesce_for_power_loss()` as soon as its FDs close.
//! - Pure-Rust, zero-`unsafe`, overflow-safe (`i128`) POSIX/IANA timezone clock converter
//!   (`local_hm_for_timezone`) handles full `i64::MIN..=i64::MAX` and Southern Hemisphere /
//!   Jan 1 year-boundary DST transitions without mutating process env across threads.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_hal::{TunerBand, VehicleSettingValue};
use greenlight_hal_mazda_gen1::vip::AtodCalibration;
use greenlight_persist::{
    ACC_OFF_USB_LOCK_TIMEOUT, AccessMode, AudioSource, AutoScreenOff, Boot1Policy, Boot1Store,
    Boot1VaultBundle, CarPlayPairingRegistry, DEFAULT_ACC_OFF_QUIESCE_BUDGET,
    DEFAULT_BLUEZ_RUNTIME_DIR, DEFAULT_BOOT1_DEVICE, DEFAULT_CARPLAY_RUNTIME_DIR,
    DEFAULT_LIVE_USB_DEV_FILE, DEFAULT_LIVE_USB_MOUNT, DEFAULT_MESA_BUILD_ID,
    DEFAULT_MESA_SHADER_CACHE_DIR, DEFAULT_USB_FAT32_LOCK_FILE, DEFAULT_USB_LOCK_TIMEOUT,
    DiscoveryConfig, FavoritesAction, GLC1_FLAG_FIRST_BOOT_USB_NOTICE, HomeButtonMode,
    IlluminationMode, LiveUsbBurstRequest, LiveUsbError, LiveUsbLoadedState, LiveUsbPolicy,
    LiveUsbStore, PairedController, PendingQuiesceState, PersistConfig, PersistManager,
    QuiesceReport, QuiesceState, QuiesceTask, RadioPreset, ScreenOffGate, StorageMode,
    StoragePlatform, StoragePolicy, UserSettings, VaultBinding, VaultKind, WriteOutcome,
    atomic_write_file, capture_runtime_dir, generate_wpa2_passphrase, native_storage_platform,
    read_live_usb_device_file, sanitize_timezone, spawn_quiesce_mounted_only_with_pending,
    validate_wpa2_passphrase, zeroize_bytes, zeroize_string,
};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{RecvTimeoutError, TryRecvError};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// Default debounce window for high-frequency knob/slider writes (volume, Night Trim, FM tune).
pub const DEFAULT_DEBOUNCE: Duration = Duration::from_millis(1_500);

/// Default runtime path for the `0600` per-car CarPlay Wi-Fi WPA2-PSK passphrase file.
pub const DEFAULT_WIFI_PSK_RUNTIME_PATH: &str = "/run/greenlight/wifi-psk";

/// Hard size cap on external JSON calibration / rule / profile files (64 KiB).
pub(crate) const MAX_CONFIG_FILE_BYTES: u64 = 65_536;

/// Open a regular file safely in a single `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC` syscall,
/// reject non-regular files (symlinks, FIFOs, sockets, device nodes) and files exceeding
/// `max_bytes`, optionally enforce owner-only permissions (`0600`/`0400`, zero group/other bits),
/// and scrub partial buffers on read error or oversize.
pub(crate) fn read_bounded_regular_file(
    path: &Path,
    max_bytes: u64,
    require_owner_only: bool,
) -> Result<Vec<u8>, String> {
    use std::io::Read;

    let mut opts = std::fs::OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        // Single-syscall O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC eliminates lstat/open TOCTOU
        // and prevents a FIFO or special device from ever stalling the VIP DO_WDI thread.
        opts.custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC);
    }
    let file = opts
        .open(path)
        .map_err(|e| format!("cannot safely open '{}': {e}", path.display()))?;
    let meta = file
        .metadata()
        .map_err(|e| format!("cannot fstat '{}': {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!(
            "refusing non-regular file or symlink '{}'",
            path.display()
        ));
    }
    #[cfg(unix)]
    if require_owner_only {
        use std::os::unix::fs::MetadataExt;
        let mode = meta.mode() & 0o777;
        if (mode & 0o077) != 0 {
            return Err(format!(
                "refusing '{}' with overly broad permissions 0{mode:03o} (must be 0600 or 0400)",
                path.display()
            ));
        }
    }
    #[cfg(not(unix))]
    let _ = require_owner_only;

    if meta.len() > max_bytes {
        return Err(format!(
            "file '{}' exceeds {max_bytes} byte limit ({} bytes)",
            path.display(),
            meta.len()
        ));
    }
    let mut buf = Vec::with_capacity(meta.len().min(max_bytes) as usize);
    if let Err(e) = file.take(max_bytes.saturating_add(1)).read_to_end(&mut buf) {
        zeroize_bytes(&mut buf);
        return Err(format!("cannot read '{}': {e}", path.display()));
    }
    if buf.len() as u64 > max_bytes {
        zeroize_bytes(&mut buf);
        return Err(format!(
            "file '{}' grew past {max_bytes} byte limit during read",
            path.display()
        ));
    }
    Ok(buf)
}

/// Safely load and validate a bench-verified Layer-1 [`AtodCalibration`] JSON file.
/// Rejects symlinks, FIFOs/devices, oversized files (`> 64 KiB`), parse errors, and invalid constants.
pub fn load_atod_calibration_file(path: &Path) -> Result<AtodCalibration, String> {
    let bytes = read_bounded_regular_file(path, MAX_CONFIG_FILE_BYTES, false)?;
    let cal: AtodCalibration = serde_json::from_slice(&bytes)
        .map_err(|e| format!("invalid AtodCalibration JSON '{}': {e}", path.display()))?;
    if !cal.is_valid() {
        return Err(format!(
            "AtodCalibration '{}' failed validation (msg_id=0x{:04x}, offset={}, max_valid_mv={})",
            path.display(),
            cal.msg_id,
            cal.byte_offset,
            cal.max_valid_mv
        ));
    }
    Ok(cal)
}

/// Maximum duration to retry late-mount `GL_DATA` (`p4`) discovery after T=0 daemon start
/// while USB hub enumeration completes on Mazda Gen-1.
const LATE_MOUNT_RETRY_INTERVAL: Duration = Duration::from_millis(500);
const LATE_MOUNT_MAX_ATTEMPTS: u32 = 30;
const MAX_PRE_MOUNT_PAIRING_OPS: usize = 64;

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
    /// Optional raw A/B `/dev/mmcblk0boot1` store for Zero-SD persistence (`HardwareBoot1Only`
    /// in production CMU mode; `ExplicitImageFile` in unit tests).
    pub boot1_target: Option<(PathBuf, Boot1Policy)>,
    /// Optional runtime file published by `/init` naming the verified removable FAT32 Live-USB
    /// block device (e.g. `/run/greenlight/live-usb-dev` -> `/dev/sda1`) for on-demand burst
    /// persistence when neither `GL_DATA` ext4 nor `mmcblk0boot1` is present.
    pub live_usb_dev_file: Option<PathBuf>,
    /// Dedicated transient mountpoint for on-demand FAT32 Live-USB bursts (`/mnt/liveusb`).
    pub live_usb_mount_point: PathBuf,
    /// Shared cross-process kernel `flock(2)` file coordinating all FAT32 Live-USB mounts.
    pub live_usb_lock_file: PathBuf,
    /// Optional explicit Live-USB root directory for deterministic unit tests (`ExplicitRootDir`).
    pub live_usb_explicit_root: Option<PathBuf>,
    /// Optional Mesa 24.0.9 shader cache directory persisted into `GLM1` dynamic tail on `boot1`.
    pub shader_cache_dir: Option<PathBuf>,
    /// Build fingerprint hashed into `GLM1.build_id_hash` (matches `/init` restore).
    pub mesa_build_id: String,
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
        let shader_cache_dir = std::env::var("MESA_SHADER_CACHE_DIR")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_MESA_SHADER_CACHE_DIR));

        Self {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir,
                    // P0-2: `/init` owns mounting the exact `GL_DATA` ext4 partition onto
                    // `/mnt/data`; `greenlightd` must NEVER race `/init` with auto-mount!
                    // `ProbeLateMount` polls `/proc/mounts` and attaches once `/mnt/data` is ready.
                    allow_auto_mount: false,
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
            boot1_target: (policy == StoragePolicy::RemovableOnly).then(|| {
                (
                    PathBuf::from(DEFAULT_BOOT1_DEVICE),
                    Boot1Policy::HardwareBoot1Only,
                )
            }),
            live_usb_dev_file: (policy == StoragePolicy::RemovableOnly)
                .then(|| PathBuf::from(DEFAULT_LIVE_USB_DEV_FILE)),
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: Some(shader_cache_dir),
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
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
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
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
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        }
    }

    /// Zero-SD `mmcblk0boot1` image configuration for deterministic unit tests.
    #[cfg(test)]
    pub fn for_boot1_image(
        image_path: impl Into<PathBuf>,
        wifi_psk_out: Option<PathBuf>,
        shader_cache_dir: Option<PathBuf>,
    ) -> Self {
        Self {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: Vec::new(),
                    candidate_devices: Vec::new(),
                    auto_mount_target: PathBuf::new(),
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_millis(30),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: wifi_psk_out,
            enable_late_mount_probe: false,
            boot1_target: Some((image_path.into(), Boot1Policy::ExplicitImageFile)),
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        }
    }

    /// On-demand FAT32 Live-USB configuration for deterministic unit tests (`ExplicitRootDir`).
    #[cfg(test)]
    pub fn for_live_usb_dir(
        usb_root: impl Into<PathBuf>,
        lock_file: impl Into<PathBuf>,
        wifi_psk_out: Option<PathBuf>,
        vaults: Vec<VaultBinding>,
    ) -> Self {
        let root = usb_root.into();
        Self {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: Vec::new(),
                    candidate_devices: Vec::new(),
                    auto_mount_target: PathBuf::new(),
                    allow_auto_mount: false,
                },
                vaults,
            },
            debounce: Duration::from_millis(30),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: wifi_psk_out,
            enable_late_mount_probe: false,
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: root.clone(),
            live_usb_lock_file: lock_file.into(),
            live_usb_explicit_root: Some(root),
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        }
    }
}

/// Per-field diff recording ONLY mutations made before `GL_DATA` mounted (P1-2),
/// so late-mount attachment preserves all untouched persisted settings from disk!
#[derive(Default)]
struct PreMountSettingsPatch {
    tuner_band: Option<TunerBand>,
    tuner_last_freq: Option<u32>,
    tuner_set_presets: BTreeMap<u8, RadioPreset>,
    tuner_removed_presets: BTreeSet<u8>,

    day_brightness: Option<u16>,
    night_brightness: Option<u16>,
    night_trim_offset: Option<i16>,
    auto_screen_off: Option<AutoScreenOff>,
    auto_screen_off_gate: Option<ScreenOffGate>,
    wake_for_nav_guidance: Option<bool>,
    wake_on_audio_volume: Option<bool>,
    backlight_ramp_ms: Option<u16>,
    illumination_mode: Option<IlluminationMode>,
    time_format_24h: Option<bool>,
    timezone: Option<String>,

    home_button_mode: Option<HomeButtonMode>,
    favorites_action: Option<FavoritesAction>,
    long_press_ms: Option<u16>,

    media_volume: Option<u8>,
    nav_volume: Option<u8>,
    voice_volume: Option<u8>,
    muted: Option<bool>,
    last_source: Option<AudioSource>,

    vehicle_set: BTreeMap<String, VehicleSettingValue>,
    vehicle_removed: BTreeSet<String>,
}

impl PreMountSettingsPatch {
    fn has_any(&self) -> bool {
        self.tuner_band.is_some()
            || self.tuner_last_freq.is_some()
            || !self.tuner_set_presets.is_empty()
            || !self.tuner_removed_presets.is_empty()
            || self.day_brightness.is_some()
            || self.night_brightness.is_some()
            || self.night_trim_offset.is_some()
            || self.auto_screen_off.is_some()
            || self.auto_screen_off_gate.is_some()
            || self.wake_for_nav_guidance.is_some()
            || self.wake_on_audio_volume.is_some()
            || self.backlight_ramp_ms.is_some()
            || self.illumination_mode.is_some()
            || self.time_format_24h.is_some()
            || self.timezone.is_some()
            || self.home_button_mode.is_some()
            || self.favorites_action.is_some()
            || self.long_press_ms.is_some()
            || self.media_volume.is_some()
            || self.nav_volume.is_some()
            || self.voice_volume.is_some()
            || self.muted.is_some()
            || self.last_source.is_some()
            || !self.vehicle_set.is_empty()
            || !self.vehicle_removed.is_empty()
    }

    fn record_diff(&mut self, before: &UserSettings, after: &UserSettings) {
        if before.tuner.active_band != after.tuner.active_band {
            self.tuner_band = Some(after.tuner.active_band);
        }
        if before.tuner.last_freq_khz != after.tuner.last_freq_khz {
            self.tuner_last_freq = Some(after.tuner.last_freq_khz);
        }
        if before.tuner.presets != after.tuner.presets {
            for p in &after.tuner.presets {
                if before.tuner.preset(p.slot) != Some(p) {
                    self.tuner_removed_presets.remove(&p.slot);
                    self.tuner_set_presets.insert(p.slot, p.clone());
                }
            }
            for p in &before.tuner.presets {
                if after.tuner.preset(p.slot).is_none() {
                    self.tuner_set_presets.remove(&p.slot);
                    self.tuner_removed_presets.insert(p.slot);
                }
            }
        }

        if before.display.day_brightness != after.display.day_brightness {
            self.day_brightness = Some(after.display.day_brightness);
        }
        if before.display.night_brightness != after.display.night_brightness {
            self.night_brightness = Some(after.display.night_brightness);
        }
        if before.display.night_trim_offset != after.display.night_trim_offset {
            self.night_trim_offset = Some(after.display.night_trim_offset);
        }
        if before.display.auto_screen_off != after.display.auto_screen_off {
            self.auto_screen_off = Some(after.display.auto_screen_off);
        }
        if before.display.auto_screen_off_gate != after.display.auto_screen_off_gate {
            self.auto_screen_off_gate = Some(after.display.auto_screen_off_gate);
        }
        if before.display.wake_for_nav_guidance != after.display.wake_for_nav_guidance {
            self.wake_for_nav_guidance = Some(after.display.wake_for_nav_guidance);
        }
        if before.display.wake_on_audio_volume != after.display.wake_on_audio_volume {
            self.wake_on_audio_volume = Some(after.display.wake_on_audio_volume);
        }
        if before.display.backlight_ramp_ms != after.display.backlight_ramp_ms {
            self.backlight_ramp_ms = Some(after.display.backlight_ramp_ms);
        }
        if before.display.illumination_mode != after.display.illumination_mode {
            self.illumination_mode = Some(after.display.illumination_mode);
        }
        if before.display.time_format_24h != after.display.time_format_24h {
            self.time_format_24h = Some(after.display.time_format_24h);
        }
        if before.display.timezone != after.display.timezone {
            self.timezone = Some(after.display.timezone.clone());
        }

        if before.commander.home_button_mode != after.commander.home_button_mode {
            self.home_button_mode = Some(after.commander.home_button_mode);
        }
        if before.commander.favorites_action != after.commander.favorites_action {
            self.favorites_action = Some(after.commander.favorites_action);
        }
        if before.commander.long_press_ms != after.commander.long_press_ms {
            self.long_press_ms = Some(after.commander.long_press_ms);
        }

        if before.audio.media_volume != after.audio.media_volume {
            self.media_volume = Some(after.audio.media_volume);
        }
        if before.audio.nav_volume != after.audio.nav_volume {
            self.nav_volume = Some(after.audio.nav_volume);
        }
        if before.audio.voice_volume != after.audio.voice_volume {
            self.voice_volume = Some(after.audio.voice_volume);
        }
        if before.audio.muted != after.audio.muted {
            self.muted = Some(after.audio.muted);
        }
        if before.audio.last_source != after.audio.last_source {
            self.last_source = Some(after.audio.last_source);
        }

        if before.vehicle.entries != after.vehicle.entries {
            for (k, v) in &after.vehicle.entries {
                if before.vehicle.entries.get(k) != Some(v) {
                    self.vehicle_removed.remove(k);
                    self.vehicle_set.insert(k.clone(), v.clone());
                }
            }
            for k in before.vehicle.entries.keys() {
                if !after.vehicle.entries.contains_key(k) {
                    self.vehicle_set.remove(k);
                    self.vehicle_removed.insert(k.clone());
                }
            }
        }
    }

    fn apply_to(&self, dst: &mut UserSettings) {
        if let Some(v) = self.tuner_band {
            dst.tuner.active_band = v;
        }
        if let Some(v) = self.tuner_last_freq {
            dst.tuner.last_freq_khz = v;
        }
        for &slot in &self.tuner_removed_presets {
            dst.tuner.remove_preset(slot);
        }
        for p in self.tuner_set_presets.values() {
            dst.tuner
                .set_preset(p.slot, p.band, p.freq_khz, p.label.clone());
        }

        if let Some(v) = self.day_brightness {
            dst.display.day_brightness = v;
        }
        if let Some(v) = self.night_brightness {
            dst.display.night_brightness = v;
        }
        if let Some(v) = self.night_trim_offset {
            dst.display.night_trim_offset = v;
        }
        if let Some(v) = self.auto_screen_off {
            dst.display.auto_screen_off = v;
        }
        if let Some(v) = self.auto_screen_off_gate {
            dst.display.auto_screen_off_gate = v;
        }
        if let Some(v) = self.wake_for_nav_guidance {
            dst.display.wake_for_nav_guidance = v;
        }
        if let Some(v) = self.wake_on_audio_volume {
            dst.display.wake_on_audio_volume = v;
        }
        if let Some(v) = self.backlight_ramp_ms {
            dst.display.backlight_ramp_ms = v;
        }
        if let Some(v) = self.illumination_mode {
            dst.display.illumination_mode = v;
        }
        if let Some(v) = self.time_format_24h {
            dst.display.time_format_24h = v;
        }
        if let Some(ref v) = self.timezone {
            dst.display.timezone = v.clone();
        }

        if let Some(v) = self.home_button_mode {
            dst.commander.home_button_mode = v;
        }
        if let Some(v) = self.favorites_action {
            dst.commander.favorites_action = v;
        }
        if let Some(v) = self.long_press_ms {
            dst.commander.long_press_ms = v;
        }

        if let Some(v) = self.media_volume {
            dst.audio.media_volume = v;
        }
        if let Some(v) = self.nav_volume {
            dst.audio.nav_volume = v;
        }
        if let Some(v) = self.voice_volume {
            dst.audio.voice_volume = v;
        }
        if let Some(v) = self.muted {
            dst.audio.muted = v;
        }
        if let Some(v) = self.last_source {
            dst.audio.last_source = v;
        }

        for k in &self.vehicle_removed {
            dst.vehicle.entries.remove(k);
        }
        for (k, v) in &self.vehicle_set {
            dst.vehicle.entries.insert(k.clone(), v.clone());
        }
        dst.sanitize();
    }

    fn clear(&mut self) {
        *self = Self::default();
    }
}

/// Bounded pre-mount CarPlay pairing replay op (P1-2).
enum PreMountPairingOp {
    Upsert(PairedController),
    Touch { device_name: String, epoch_s: u64 },
    Remove(String),
    ClearAll,
}

struct ActiveQuiesce {
    quiesce_gen: u64,
    started: Instant,
    task: QuiesceTask,
    cancel_remount: Arc<AtomicBool>,
    flushed_settings_rev: Option<u64>,
    flushed_pairings_rev: Option<u64>,
    cleared_vaults: Vec<VaultKind>,
}

struct PersistShared {
    settings: UserSettings,
    settings_rev: u64,
    settings_gen: u64,
    settings_dirty: bool,
    settings_flush_at: Option<Instant>,
    pre_mount_settings_patch: PreMountSettingsPatch,

    pairings: CarPlayPairingRegistry,
    pairings_rev: u64,
    pairings_gen: u64,
    pairings_dirty: bool,
    pairings_retry_at: Option<Instant>,
    pre_mount_pairing_ops: Vec<PreMountPairingOp>,

    vault_sync_pending: bool,
    vault_sync_retry_at: Option<Instant>,
    vaults_to_clear: VecDeque<VaultKind>,
    ensure_wifi_psk_pending: bool,
    shader_sync_pending: bool,
    clear_first_boot_usb_notice_pending: bool,

    storage_mode: StorageMode,
    boot1_active: bool,
    boot1_quiesce_pending: bool,
    live_usb_active: bool,
    live_usb_quiesce_pending: bool,
    live_usb_retry_at: Option<Instant>,
    initial_open_pending: bool,
    quiesced: bool,
    quiesce_gen: u64,
    quiesce_started_at: Option<Instant>,
    active_quiesce: Option<ActiveQuiesce>,
    active_cancel_remount: Option<Arc<AtomicBool>>,
    worker_draining_quiesce: bool,
    quiesce_retrigger_needed: bool,
    pending_worker_quiesce_sync: Option<QuiesceReport>,
    completed_quiesce_reports: VecDeque<QuiesceReport>,
    resume_requested: bool,
    late_hydrated_settings: Option<UserSettings>,
    last_resume_error: Option<String>,
    worker_writes_completed: u64,
    worker_resumes_completed: u64,
    worker_busy: bool,
    worker_writing_settings: bool,
    worker_writing_pairings: bool,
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
    /// Start the persistence runtime using native OS storage discovery.
    ///
    /// On `StoragePolicy::RemovableOnly`, this is strictly **O(1) non-blocking** (P0-1):
    /// initial `PersistManager::open()` (auto-mount + `probe_writable`) executes inside
    /// `gl-persist-worker` so `DO_WDI` and FMVSS 111 Reverse never stall on USB/SD I/O at T=0!
    pub fn start_native(cfg: PersistRuntimeConfig) -> Arc<Self> {
        Self::start_with_factory(cfg, Arc::new(native_storage_platform))
    }

    /// Start the persistence runtime with a custom [`PlatformFactory`] (for deterministic tests).
    pub fn start_with_factory(
        cfg: PersistRuntimeConfig,
        platform_factory: PlatformFactory,
    ) -> Arc<Self> {
        // P0-1: On RemovableOnly (production CMU), NEVER execute blocking mount/probe/stat
        // on the caller's main thread before VIP (DO_WDI) and UI (FMVSS 111 Reverse) spawn!
        let async_open = cfg.persist.discovery.policy == StoragePolicy::RemovableOnly
            && (!cfg.persist.discovery.candidate_mounts.is_empty()
                || !cfg.persist.discovery.candidate_devices.is_empty()
                || cfg.persist.discovery.explicit_dir.is_some()
                || cfg.boot1_target.is_some()
                || cfg.live_usb_dev_file.is_some()
                || cfg.live_usb_explicit_root.is_some());

        let (initial_mgr, initial_mode, initial_settings, initial_settings_gen, initial_pairings, initial_pairings_gen) =
            if async_open {
                (
                    None,
                    StorageMode::InMemory {
                        reason: "awaiting non-blocking background removable mount discovery"
                            .to_string(),
                    },
                    UserSettings::default(),
                    0,
                    CarPlayPairingRegistry::default(),
                    0,
                )
            } else {
                let mgr = PersistManager::open(cfg.persist.clone(), (platform_factory)());
                let mode = mgr.storage_mode().clone();
                let settings = mgr.settings().clone();
                let s_gen = mgr.settings_generation();
                let pairings = mgr.carplay_pairings().clone();
                let p_gen = mgr.pairings_generation();
                gl_log!(
                    "GREENLIGHT_PERSIST_INIT: mode={:?} settings_load={:?} pairings_load={:?} controllers={}",
                    mode,
                    mgr.settings_load_status(),
                    mgr.pairings_load_status(),
                    pairings.controllers.len()
                );
                (Some(mgr), mode, settings, s_gen, pairings, p_gen)
            };

        let shared = PersistShared {
            settings: initial_settings,
            settings_rev: 0,
            settings_gen: initial_settings_gen,
            settings_dirty: false,
            settings_flush_at: None,
            pre_mount_settings_patch: PreMountSettingsPatch::default(),
            pairings: initial_pairings,
            pairings_rev: 0,
            pairings_gen: initial_pairings_gen,
            pairings_dirty: false,
            pairings_retry_at: None,
            pre_mount_pairing_ops: Vec::new(),
            vault_sync_pending: false,
            vault_sync_retry_at: None,
            vaults_to_clear: VecDeque::new(),
            ensure_wifi_psk_pending: cfg.wifi_psk_out_path.is_some() && initial_mode.is_persistent(),
            shader_sync_pending: false,
            clear_first_boot_usb_notice_pending: false,
            storage_mode: initial_mode,
            boot1_active: false,
            boot1_quiesce_pending: false,
            live_usb_active: false,
            live_usb_quiesce_pending: false,
            live_usb_retry_at: None,
            initial_open_pending: async_open,
            quiesced: false,
            quiesce_gen: 0,
            quiesce_started_at: None,
            active_quiesce: None,
            active_cancel_remount: None,
            worker_draining_quiesce: false,
            quiesce_retrigger_needed: false,
            pending_worker_quiesce_sync: None,
            completed_quiesce_reports: VecDeque::new(),
            resume_requested: false,
            late_hydrated_settings: None,
            last_resume_error: None,
            worker_writes_completed: 0,
            worker_resumes_completed: 0,
            worker_busy: false,
            worker_writing_settings: false,
            worker_writing_pairings: false,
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
            .spawn(move || bg.worker_loop(initial_mgr))
        {
            Ok(handle) => {
                if let Ok(mut guard) = rt.worker.lock() {
                    *guard = Some(handle);
                }
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_PERSIST_WORKER_SPAWN_ERR: {e}");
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
    pub fn pairings_snapshot(&self) -> CarPlayPairingRegistry {
        self.shared
            .lock()
            .map(|g| g.pairings.clone())
            .unwrap_or_default()
    }

    /// Snapshot of the current storage mode (`Persistent` vs `InMemory`).
    pub fn storage_mode(&self) -> StorageMode {
        self.shared
            .lock()
            .map(|g| g.storage_mode.clone())
            .unwrap_or_else(|_| StorageMode::InMemory {
                reason: "persist state lock poisoned".to_string(),
            })
    }

    /// Returns `true` when Zero-SD internal `/dev/mmcblk0boot1` A/B persistence is the active store.
    pub fn is_boot1_active(&self) -> bool {
        self.shared
            .lock()
            .map(|g| g.boot1_active && !g.storage_mode.is_persistent())
            .unwrap_or(false)
    }

    /// Returns `true` when on-demand FAT32 Live-USB persistence is the active store.
    pub fn is_live_usb_active(&self) -> bool {
        self.shared
            .lock()
            .map(|g| g.live_usb_active && !g.storage_mode.is_persistent() && !g.boot1_active)
            .unwrap_or(false)
    }

    /// Returns `true` when removable SD `GL_DATA` is mounted and active.
    pub fn is_sd_data_persistent(&self) -> bool {
        self.shared
            .lock()
            .map(|g| g.storage_mode.is_persistent())
            .unwrap_or(false)
    }

    /// Human-readable storage badge for `Settings -> System -> Storage` (Zero-SD UX contract).
    pub fn storage_display_label(&self) -> &'static str {
        self.shared
            .lock()
            .map(|g| {
                if g.storage_mode.is_persistent() {
                    "SD Card · GL_DATA"
                } else if g.boot1_active {
                    "Internal · Persistent"
                } else if g.live_usb_active {
                    "Live USB · Persistent"
                } else {
                    "Temporary · RAM Only"
                }
            })
            .unwrap_or("Temporary · RAM Only")
    }

    /// Schedule a non-blocking flush of Mesa 24.0.9 warm shaders into `/dev/mmcblk0boot1` `GLM1`.
    pub fn request_shader_cache_sync(&self) {
        if let Ok(mut g) = self.shared.lock() {
            g.shader_sync_pending = true;
            self.cvar.notify_all();
        }
    }

    /// Schedule a non-blocking, single-writer clear of `GLC1_FLAG_FIRST_BOOT_USB_NOTICE` on
    /// `gl-persist-worker` (zero eMMC I/O on the 60 Hz compositor thread or under `lifecycle.lock()`!).
    pub fn request_clear_first_boot_usb_notice(&self) {
        if let Ok(mut g) = self.shared.lock() {
            g.clear_first_boot_usb_notice_pending = true;
            self.cvar.notify_all();
        }
    }

    /// Pull all pending debounced settings, pairings, vaults, and Mesa shaders forward and wait
    /// up to `timeout` for durable commit prior to `kexec-stock` / `Uninstall` / `UsbUpdate`.
    pub fn flush_for_lifecycle_transition(&self, timeout: Duration) -> bool {
        let now = Instant::now();
        if let Ok(mut g) = self.shared.lock() {
            if g.settings_dirty {
                g.settings_flush_at = Some(now);
            }
            if g.pairings_dirty {
                g.pairings_retry_at = None;
            }
            g.vault_sync_pending = true;
            if self.cfg.shader_cache_dir.is_some()
                && (self.cfg.boot1_target.is_some()
                    || self.cfg.live_usb_dev_file.is_some()
                    || self.cfg.live_usb_explicit_root.is_some())
            {
                g.shader_sync_pending = true;
            }
            self.cvar.notify_all();
        }
        self.wait_until_settled(timeout)
    }

    /// Take late-hydrated `UserSettings` after background/late `GL_DATA` (`p4`) mount attaches
    /// (O(1), zero-alloc on `None`).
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
        // P1-2: Before persistent storage attaches, record per-field diff so late-mount
        // merges these edits cleanly on top of full disk settings instead of wiping them!
        if !g.storage_mode.is_persistent() && !g.boot1_active && !g.live_usb_active {
            let shared = &mut *g;
            shared
                .pre_mount_settings_patch
                .record_diff(&shared.settings, &candidate);
        }
        g.settings = candidate;
        g.settings_rev = g.settings_rev.saturating_add(1);
        g.settings_dirty = true;

        let now = Instant::now();
        let target = now + delay;
        g.settings_flush_at = match (g.settings_flush_at, delay.is_zero()) {
            (_, true) => Some(target),
            (Some(existing), false) if existing <= now => Some(existing),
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
        candidate.upsert_controller(ctrl.clone())?;
        candidate.validate()?;
        candidate.normalize();
        if !g.storage_mode.is_persistent()
            && !g.boot1_active
            && !g.live_usb_active
            && g.pre_mount_pairing_ops.len() < MAX_PRE_MOUNT_PAIRING_OPS
        {
            g.pre_mount_pairing_ops.push(PreMountPairingOp::Upsert(ctrl));
        }
        g.pairings = candidate;
        g.pairings_rev = g.pairings_rev.saturating_add(1);
        g.pairings_dirty = true;
        g.pairings_retry_at = None;
        g.vault_sync_pending = true;
        g.vault_sync_retry_at = None;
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
        {
            if !g.storage_mode.is_persistent()
                && !g.boot1_active
                && !g.live_usb_active
                && g.pre_mount_pairing_ops.len() < MAX_PRE_MOUNT_PAIRING_OPS
            {
                g.pre_mount_pairing_ops.push(PreMountPairingOp::Touch {
                    device_name: name.to_string(),
                    epoch_s,
                });
            }
            if let Some(ctrl) = g
                .pairings
                .controllers
                .iter_mut()
                .find(|c| c.device_name.as_deref() == Some(name))
            {
                ctrl.last_seen_epoch_s = epoch_s;
                g.pairings_rev = g.pairings_rev.saturating_add(1);
                g.pairings_dirty = true;
                g.pairings_retry_at = None;
            }
        }
        g.vault_sync_pending = true;
        g.vault_sync_retry_at = None;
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
        if !g.storage_mode.is_persistent()
            && !g.boot1_active
            && !g.live_usb_active
            && g.pre_mount_pairing_ops.len() < MAX_PRE_MOUNT_PAIRING_OPS
        {
            g.pre_mount_pairing_ops
                .push(PreMountPairingOp::Remove(controller_id.to_string()));
        }
        g.pairings_rev = g.pairings_rev.saturating_add(1);
        g.pairings_dirty = true;
        g.pairings_retry_at = None;
        if g.pairings.controllers.is_empty() {
            Self::enqueue_clear_vault_locked(&mut g, VaultKind::CarPlayHomeKit);
        } else {
            g.vault_sync_pending = true;
            g.vault_sync_retry_at = None;
        }
        self.cvar.notify_all();
        true
    }

    /// Remove any paired CarPlay/HomeKit controller matching `bt_mac` (ASCII case-insensitive)
    /// or — when `bt_mac` was not recorded on the controller entry — matching `device_name`.
    /// Persists atomically and clears `CarPlayHomeKit` vault when the last controller is removed.
    pub fn remove_carplay_pairing_by_bt_mac_or_name(&self, bt_mac: &str, name: &str) -> usize {
        let matched_ids: Vec<String> = {
            let Ok(g) = self.shared.lock() else {
                return 0;
            };
            g.pairings
                .controllers
                .iter()
                .filter(|c| {
                    let mac_match = !bt_mac.is_empty()
                        && c.bt_mac
                            .as_deref()
                            .is_some_and(|m| m.eq_ignore_ascii_case(bt_mac));
                    let name_fallback = c.bt_mac.is_none()
                        && !name.is_empty()
                        && c.device_name.as_deref() == Some(name);
                    mac_match || name_fallback
                })
                .map(|c| c.controller_id.clone())
                .collect()
        };
        let mut removed = 0usize;
        for id in matched_ids {
            if self.remove_carplay_pairing(&id) {
                removed += 1;
            }
        }
        removed
    }

    /// Remove ALL paired CarPlay/HomeKit controllers and explicitly clear `carplay-homekit.vault`.
    pub fn clear_all_carplay_pairings(&self) {
        let Ok(mut g) = self.shared.lock() else {
            return;
        };
        if !g.storage_mode.is_persistent()
            && !g.boot1_active
            && !g.live_usb_active
            && g.pre_mount_pairing_ops.len() < MAX_PRE_MOUNT_PAIRING_OPS
        {
            g.pre_mount_pairing_ops.push(PreMountPairingOp::ClearAll);
        }
        if !g.pairings.controllers.is_empty() {
            g.pairings.controllers.clear();
            g.pairings_rev = g.pairings_rev.saturating_add(1);
            g.pairings_dirty = true;
            g.pairings_retry_at = None;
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
            g.vault_sync_retry_at = None;
        }
        self.cvar.notify_all();
    }

    /// Request a non-blocking sync of BlueZ and CarPlay runtime key vaults to `GL_DATA`.
    pub fn request_vault_sync(&self) {
        if let Ok(mut g) = self.shared.lock() {
            g.vault_sync_pending = true;
            g.vault_sync_retry_at = None;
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
    /// Enforces **single-flight** quiesce (P0-3) and zero double-writer races (P0-2):
    /// - Immediately sets `quiesced = true` to halt new normal writes on `gl-persist-worker`.
    /// - If a prior quiesce task is already in flight (rapid `OFF -> ON -> OFF`), does NOT spawn
    ///   a duplicate thread; instead marks `quiesce_retrigger_needed = true` so the single-flight
    ///   flow completes cleanly on `gl-persist-worker`.
    /// - Otherwise spawns ONE isolated `gl-persist-quiesce` worker via
    ///   [`spawn_quiesce_mounted_only_with_pending`] (`<= 250 ms` budget) with pending dirty
    ///   settings/pairings (skipped if `gl-persist-worker` is currently writing that file),
    ///   pending `vaults_to_clear` (P2-1), and a shared `cancel_remount` atomic (P0-3).
    ///
    /// Returns `true` if quiesce transitioned from active -> quiesced (`false` if already quiesced).
    pub fn trigger_acc_off_quiesce(&self) -> bool {
        let launch_info = {
            let Ok(mut g) = self.shared.lock() else {
                return false;
            };
            if g.quiesced {
                return false;
            }
            g.quiesced = true;
            g.resume_requested = false;
            g.quiesce_gen = g.quiesce_gen.saturating_add(1);
            let started = Instant::now();
            g.quiesce_started_at = Some(started);
            if g.boot1_active && !g.storage_mode.is_persistent() {
                g.boot1_quiesce_pending = true;
                self.cvar.notify_all();
                return true;
            }
            if g.live_usb_active && !g.storage_mode.is_persistent() {
                g.live_usb_quiesce_pending = true;
                self.cvar.notify_all();
                return true;
            }

            // P0-3 / P1-1: Single-flight enforcement! If a prior quiesce task is still finishing
            // (including while `gl-persist-worker` is draining it via `wait_timeout`), never spawn
            // a second concurrent thread or drop/overwrite the existing handle.
            if g.active_quiesce.is_some() || g.worker_draining_quiesce {
                g.quiesce_retrigger_needed = true;
                self.cvar.notify_all();
                return true;
            }

            let qgen = g.quiesce_gen;
            // P0-2: Only hand off settings/pairings to gl-persist-quiesce when gl-persist-worker
            // is NOT mid-write on that same file (prevents concurrent double-writer .bak races!).
            let (pending_settings, s_rev) = if g.settings_dirty && !g.worker_writing_settings {
                (Some((g.settings.clone(), g.settings_gen)), Some(g.settings_rev))
            } else {
                (None, None)
            };
            let (pending_pairings, p_rev) = if g.pairings_dirty && !g.worker_writing_pairings {
                (Some((g.pairings.clone(), g.pairings_gen)), Some(g.pairings_rev))
            } else {
                (None, None)
            };
            // P2-1: Include pending explicit clear_vault ops inside ACC-OFF quiesce!
            let vaults_to_clear: Vec<VaultKind> = g.vaults_to_clear.iter().cloned().collect();
            let cancel_remount = Arc::new(AtomicBool::new(false));
            let pending = PendingQuiesceState {
                settings: pending_settings,
                pairings: pending_pairings,
                vaults_to_clear: vaults_to_clear.clone(),
                cancel_remount: Some(Arc::clone(&cancel_remount)),
            };
            self.cvar.notify_all();
            (
                qgen,
                started,
                pending,
                cancel_remount,
                s_rev,
                p_rev,
                vaults_to_clear,
            )
        };

        let (qgen, started, pending, cancel_remount, s_rev, p_rev, cleared_vaults) = launch_info;
        let platform = (self.platform_factory)();
        match spawn_quiesce_mounted_only_with_pending(
            self.cfg.persist.clone(),
            platform,
            self.cfg.quiesce_budget,
            pending,
        ) {
            Ok(task) => {
                if let Ok(mut g) = self.shared.lock() {
                    // Always retain handle in `active_quiesce` (never drop!) and cancel remount
                    // immediately if ACC already bounced back ON before spawn returned.
                    if g.quiesce_gen != qgen || !g.quiesced {
                        cancel_remount.store(true, Ordering::Release);
                    }
                    g.active_cancel_remount = Some(Arc::clone(&cancel_remount));
                    g.active_quiesce = Some(ActiveQuiesce {
                        quiesce_gen: qgen,
                        started,
                        task,
                        cancel_remount,
                        flushed_settings_rev: s_rev,
                        flushed_pairings_rev: p_rev,
                        cleared_vaults,
                    });
                    self.cvar.notify_all();
                }
                true
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_PERSIST_QUIESCE_SPAWN_ERR: {e}");
                if let Ok(mut g) = self.shared.lock() {
                    g.quiesce_retrigger_needed = true;
                    self.cvar.notify_all();
                }
                true
            }
        }
    }

    /// Non-blocking `< 0.1 ms` ACC OFF -> ON bounce handler: cancels any pending RO remount
    /// immediately via atomic `cancel_remount` and requests `resume_writable()` on `gl-persist-worker`
    /// (which drains any in-flight single-flight quiesce task BEFORE remounting RW & flushing
    /// deferred RAM writes).
    pub fn trigger_acc_on_resume(&self) -> bool {
        let Ok(mut g) = self.shared.lock() else {
            return false;
        };
        if !g.quiesced && !g.resume_requested {
            return false;
        }
        g.quiesced = false;
        g.resume_requested = true;
        g.quiesce_retrigger_needed = false;
        g.boot1_quiesce_pending = false;
        g.live_usb_quiesce_pending = false;
        g.live_usb_retry_at = None;
        g.quiesce_gen = g.quiesce_gen.saturating_add(1);
        if let Some(ref active) = g.active_quiesce {
            active.cancel_remount.store(true, Ordering::Release);
        }
        if let Some(ref cancel) = g.active_cancel_remount {
            cancel.store(true, Ordering::Release);
        }
        self.cvar.notify_all();
        true
    }

    /// Non-blocking poll for any completed `gl-persist-quiesce` report (safe to call on VIP/UI).
    pub fn poll_quiesce_report(&self) -> Option<QuiesceReport> {
        let Ok(mut g) = self.shared.lock() else {
            return None;
        };
        if let Some(active) = g.active_quiesce.as_ref() {
            match active.task.try_recv() {
                Ok(report) => {
                    let active = g.active_quiesce.take().unwrap();
                    g.active_cancel_remount = None;
                    Self::record_quiesce_completion_locked(&mut g, active, report);
                    self.cvar.notify_all();
                }
                Err(TryRecvError::Disconnected) => {
                    g.active_quiesce = None;
                    g.active_cancel_remount = None;
                    if g.quiesced {
                        g.quiesce_retrigger_needed = true;
                    }
                    self.cvar.notify_all();
                }
                Err(TryRecvError::Empty) => {}
            }
        }
        g.completed_quiesce_reports.pop_front()
    }

    /// Returns `true` if no ACC-OFF quiesce task or partial-EBUSY retry is currently in flight.
    pub fn is_quiesce_idle(&self) -> bool {
        let _ = self.poll_quiesce_report();
        self.shared
            .lock()
            .map(|g| {
                g.active_quiesce.is_none()
                    && !g.worker_draining_quiesce
                    && g.pending_worker_quiesce_sync.is_none()
                    && !g.quiesce_retrigger_needed
                    && !g.boot1_quiesce_pending
                    && !g.live_usb_quiesce_pending
            })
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
                g.pairings_retry_at = None;
            }
        }
        for kind in &active.cleared_vaults {
            if report.synced_vaults.contains(kind) {
                g.vaults_to_clear.retain(|k| k != kind);
            }
        }
        // P0-2: If gl-persist-quiesce finished with partial sync/remount (e.g. EBUSY from a
        // concurrently-closing worker FD) while ACC is still OFF, have gl-persist-worker
        // immediately retry quiesce_for_power_loss() once its FDs are closed!
        let partial_while_quiesced = g.quiesced
            && report.storage_was_persistent
            && (!report.filesystem_synced || !report.remounted_read_only);
        if partial_while_quiesced {
            g.quiesce_retrigger_needed = true;
        }
        // Always sync report into PersistManager monotonically (P0-3)
        g.pending_worker_quiesce_sync = Some(match g.pending_worker_quiesce_sync.take() {
            Some(prev) => QuiesceReport {
                elapsed: report.elapsed,
                within_power_cut_window: report.within_power_cut_window,
                storage_was_persistent: prev.storage_was_persistent || report.storage_was_persistent,
                flushed_settings: prev.flushed_settings || report.flushed_settings,
                flushed_pairings: prev.flushed_pairings || report.flushed_pairings,
                synced_vaults: {
                    let mut v = prev.synced_vaults;
                    for k in report.synced_vaults.clone() {
                        if !v.contains(&k) {
                            v.push(k);
                        }
                    }
                    v
                },
                skipped_due_to_budget: report.skipped_due_to_budget,
                filesystem_synced: prev.filesystem_synced || report.filesystem_synced,
                remounted_read_only: prev.remounted_read_only || report.remounted_read_only,
                warnings: report.warnings.clone(),
            },
            None => report.clone(),
        });
        let _ = active.quiesce_gen;
        let _ = active.started;
        if g.completed_quiesce_reports.len() >= 8 {
            let _ = g.completed_quiesce_reports.pop_front();
        }
        g.completed_quiesce_reports.push_back(report);
    }

    /// Wait until background worker completes all currently queued writes & resumes.
    fn wait_until_settled(&self, timeout: Duration) -> bool {
        let deadline = Instant::now() + timeout;
        let Ok(mut g) = self.shared.lock() else {
            return false;
        };
        while Instant::now() < deadline {
            if let Some(active) = g.active_quiesce.as_ref() {
                match active.task.try_recv() {
                    Ok(report) => {
                        let active = g.active_quiesce.take().unwrap();
                        g.active_cancel_remount = None;
                        Self::record_quiesce_completion_locked(&mut g, active, report);
                        self.cvar.notify_all();
                    }
                    Err(TryRecvError::Disconnected) => {
                        g.active_quiesce = None;
                        g.active_cancel_remount = None;
                        self.cvar.notify_all();
                    }
                    Err(TryRecvError::Empty) => {}
                }
            }
            let work_left = g.initial_open_pending
                || g.worker_busy
                || (!g.quiesced
                    && (g.settings_dirty
                        || g.pairings_dirty
                        || g.vault_sync_pending
                        || g.shader_sync_pending
                        || g.clear_first_boot_usb_notice_pending
                        || !g.vaults_to_clear.is_empty()
                        || g.ensure_wifi_psk_pending
                        || g.resume_requested))
                || g.active_quiesce.is_some()
                || g.worker_draining_quiesce
                || g.pending_worker_quiesce_sync.is_some()
                || (g.quiesced
                    && (g.quiesce_retrigger_needed
                        || g.boot1_quiesce_pending
                        || g.live_usb_quiesce_pending));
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

    /// Wait until background worker completes all currently queued writes & resumes (test helper).
    #[cfg(test)]
    pub fn wait_until_synced(&self, timeout: Duration) -> bool {
        self.wait_until_settled(timeout)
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

    fn merge_attached_manager(&self, mgr: &PersistManager, g: &mut PersistShared) {
        g.storage_mode = mgr.storage_mode().clone();
        if !mgr.storage_mode().is_persistent() {
            return;
        }
        g.boot1_active = false;
        g.boot1_quiesce_pending = false;
        g.live_usb_active = false;
        g.live_usb_quiesce_pending = false;
        g.live_usb_retry_at = None;
        // P1-2: Start from FULL persisted settings on disk and replay ONLY pre-mount changed fields!
        let mut merged_settings = mgr.settings().clone();
        let had_pre_mount_settings = g.pre_mount_settings_patch.has_any();
        if had_pre_mount_settings {
            g.pre_mount_settings_patch.apply_to(&mut merged_settings);
            g.pre_mount_settings_patch.clear();
        }
        g.settings = merged_settings.clone();
        g.settings_gen = mgr.settings_generation();
        g.late_hydrated_settings = Some(merged_settings);
        if had_pre_mount_settings {
            g.settings_dirty = true;
            g.settings_flush_at = Some(Instant::now());
        } else {
            g.settings_dirty = false;
            g.settings_flush_at = None;
        }

        // P1-2: Always hydrate FULL persisted CarPlayPairingRegistry (including accessory_id,
        // accessory_ltsk_hex, accessory_ltpk_hex, wifi_wpa2_passphrase even when controllers is empty!)
        // and replay any pre-mount pairing ops on top!
        let mut merged_pairings = mgr.carplay_pairings().clone();
        let had_pre_mount_pairings = !g.pre_mount_pairing_ops.is_empty();
        for op in g.pre_mount_pairing_ops.drain(..) {
            match op {
                PreMountPairingOp::Upsert(ctrl) => {
                    let _ = merged_pairings.upsert_controller(ctrl);
                }
                PreMountPairingOp::Touch {
                    device_name,
                    epoch_s,
                } => {
                    if let Some(c) = merged_pairings
                        .controllers
                        .iter_mut()
                        .find(|c| c.device_name.as_deref() == Some(device_name.as_str()))
                    {
                        c.last_seen_epoch_s = epoch_s;
                    }
                }
                PreMountPairingOp::Remove(id) => {
                    let _ = merged_pairings.remove_controller(&id);
                }
                PreMountPairingOp::ClearAll => {
                    merged_pairings.controllers.clear();
                }
            }
        }
        merged_pairings.normalize();
        g.pairings = merged_pairings;
        g.pairings_gen = mgr.pairings_generation();
        if had_pre_mount_pairings {
            g.pairings_dirty = true;
            g.pairings_retry_at = None;
        } else {
            g.pairings_dirty = false;
            g.pairings_retry_at = None;
        }
        g.ensure_wifi_psk_pending = self.cfg.wifi_psk_out_path.is_some();
        // P2-2: If ACC-OFF arrived while initial open / ProbeLateMount was executing, immediately
        // quiesce the newly mounted RW partition before the 0.41 s power-cut window expires!
        if g.quiesced {
            g.quiesce_retrigger_needed = true;
        }
    }

    fn merge_attached_boot1(&self, bundle: &Boot1VaultBundle, g: &mut PersistShared) {
        g.boot1_active = true;
        g.live_usb_active = false;
        g.live_usb_quiesce_pending = false;
        g.live_usb_retry_at = None;
        let mut merged_settings = bundle.settings.clone();
        merged_settings.sanitize();
        let had_pre_mount_settings = g.pre_mount_settings_patch.has_any();
        if had_pre_mount_settings {
            g.pre_mount_settings_patch.apply_to(&mut merged_settings);
            g.pre_mount_settings_patch.clear();
        }
        g.settings = merged_settings.clone();
        g.late_hydrated_settings = Some(merged_settings);
        if had_pre_mount_settings {
            g.settings_dirty = true;
            g.settings_flush_at = Some(Instant::now());
        } else {
            g.settings_dirty = false;
            g.settings_flush_at = None;
        }

        let mut merged_pairings = bundle.pairings.clone();
        if merged_pairings.wifi_wpa2_passphrase.is_none() {
            merged_pairings.wifi_wpa2_passphrase = bundle.wifi_psk.clone();
        }
        let had_pre_mount_pairings = !g.pre_mount_pairing_ops.is_empty();
        for op in g.pre_mount_pairing_ops.drain(..) {
            match op {
                PreMountPairingOp::Upsert(ctrl) => {
                    let _ = merged_pairings.upsert_controller(ctrl);
                }
                PreMountPairingOp::Touch {
                    device_name,
                    epoch_s,
                } => {
                    if let Some(c) = merged_pairings
                        .controllers
                        .iter_mut()
                        .find(|c| c.device_name.as_deref() == Some(device_name.as_str()))
                    {
                        c.last_seen_epoch_s = epoch_s;
                    }
                }
                PreMountPairingOp::Remove(id) => {
                    let _ = merged_pairings.remove_controller(&id);
                }
                PreMountPairingOp::ClearAll => {
                    merged_pairings.controllers.clear();
                }
            }
        }
        merged_pairings.normalize();
        g.pairings = merged_pairings;
        if had_pre_mount_pairings {
            g.pairings_dirty = true;
            g.pairings_retry_at = None;
        } else {
            g.pairings_dirty = false;
            g.pairings_retry_at = None;
        }
        g.ensure_wifi_psk_pending = self.cfg.wifi_psk_out_path.is_some();
        if g.quiesced {
            g.boot1_quiesce_pending = true;
        }
    }

    fn merge_attached_live_usb(&self, loaded: &LiveUsbLoadedState, g: &mut PersistShared) {
        g.live_usb_active = true;
        g.live_usb_retry_at = None;
        let mut merged_settings = loaded.settings.clone();
        merged_settings.sanitize();
        let had_pre_mount_settings = g.pre_mount_settings_patch.has_any();
        if had_pre_mount_settings {
            g.pre_mount_settings_patch.apply_to(&mut merged_settings);
            g.pre_mount_settings_patch.clear();
        }
        g.settings = merged_settings.clone();
        g.settings_gen = loaded.settings_gen;
        g.late_hydrated_settings = Some(merged_settings);
        if had_pre_mount_settings {
            g.settings_dirty = true;
            g.settings_flush_at = Some(Instant::now());
        } else {
            g.settings_dirty = false;
            g.settings_flush_at = None;
        }

        let mut merged_pairings = loaded.pairings.clone();
        if merged_pairings.wifi_wpa2_passphrase.is_none() {
            merged_pairings.wifi_wpa2_passphrase = loaded.wifi_psk.clone();
        }
        let had_pre_mount_pairings = !g.pre_mount_pairing_ops.is_empty();
        for op in g.pre_mount_pairing_ops.drain(..) {
            match op {
                PreMountPairingOp::Upsert(ctrl) => {
                    let _ = merged_pairings.upsert_controller(ctrl);
                }
                PreMountPairingOp::Touch {
                    device_name,
                    epoch_s,
                } => {
                    if let Some(c) = merged_pairings
                        .controllers
                        .iter_mut()
                        .find(|c| c.device_name.as_deref() == Some(device_name.as_str()))
                    {
                        c.last_seen_epoch_s = epoch_s;
                    }
                }
                PreMountPairingOp::Remove(id) => {
                    let _ = merged_pairings.remove_controller(&id);
                }
                PreMountPairingOp::ClearAll => {
                    merged_pairings.controllers.clear();
                }
            }
        }
        merged_pairings.normalize();
        g.pairings = merged_pairings;
        g.pairings_gen = loaded.pairings_gen;
        if had_pre_mount_pairings {
            g.pairings_dirty = true;
            g.pairings_retry_at = None;
        } else {
            g.pairings_dirty = false;
            g.pairings_retry_at = None;
        }
        // Only trigger an RW Wi-Fi PSK ensure burst if PSK or vault cache is missing on USB;
        // if already persisted, sync the 0600 RAM file cleanly without mounting FAT32 RW!
        if let Some(ref out_path) = self.cfg.wifi_psk_out_path {
            if let Some(ref existing_psk) = loaded.wifi_psk
                && loaded.has_vault_cache
            {
                let needs_ram_sync = match read_bounded_regular_file(out_path, 256, false) {
                    Ok(mut cur) => {
                        let matches =
                            std::str::from_utf8(&cur).is_ok_and(|s| s.trim() == existing_psk);
                        zeroize_bytes(&mut cur);
                        !matches
                    }
                    Err(_) => true,
                };
                if needs_ram_sync {
                    write_wifi_psk_file_0600(out_path, existing_psk);
                }
                g.ensure_wifi_psk_pending = false;
            } else {
                g.ensure_wifi_psk_pending = true;
            }
        }
        if g.quiesced {
            g.live_usb_quiesce_pending = true;
        }
    }

    fn try_open_live_usb(&self) -> Option<(LiveUsbStore, LiveUsbLoadedState)> {
        let store = if let Some(ref root) = self.cfg.live_usb_explicit_root {
            LiveUsbStore::open(
                root,
                &self.cfg.live_usb_mount_point,
                &self.cfg.live_usb_lock_file,
                LiveUsbPolicy::ExplicitRootDir,
            )
            .ok()?
        } else {
            let dev_file = self.cfg.live_usb_dev_file.as_ref()?;
            let dev_path = match read_live_usb_device_file(dev_file) {
                Ok(Some(p)) => p,
                Ok(None) => return None,
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_PERSIST_LIVE_USB_DEVFILE_WARN({}): {e}",
                        dev_file.display()
                    );
                    return None;
                }
            };
            match LiveUsbStore::open(
                dev_path,
                &self.cfg.live_usb_mount_point,
                &self.cfg.live_usb_lock_file,
                LiveUsbPolicy::HardwareLiveUsbOnly,
            ) {
                Ok(s) => s,
                Err(e) => {
                    gl_warn!("GREENLIGHT_PERSIST_LIVE_USB_OPEN_WARN: {e}");
                    return None;
                }
            }
        };

        let mut plat = (self.platform_factory)();
        let shader_req = self
            .cfg
            .shader_cache_dir
            .as_deref()
            .map(|dir| (dir, self.cfg.mesa_build_id.as_str()));
        match store.load_state_and_shaders_ro(plat.as_mut(), shader_req) {
            Ok((loaded, shader_outcome)) => {
                gl_log!(
                    "GREENLIGHT_PERSIST_LIVE_USB_ATTACHED: target={} settings_gen={} pairings_gen={} controllers={} vault_cache={} shaders={:?}",
                    store.target().display(),
                    loaded.settings_gen,
                    loaded.pairings_gen,
                    loaded.pairings.controllers.len(),
                    loaded.has_vault_cache,
                    shader_outcome
                );
                Some((store, loaded))
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_PERSIST_LIVE_USB_LOAD_WARN: {e}");
                None
            }
        }
    }

    fn worker_loop(self: Arc<Self>, initial_mgr: Option<PersistManager>) {
        let boot1_store: Option<Boot1Store> = self
            .cfg
            .boot1_target
            .as_ref()
            .and_then(|(path, policy)| Boot1Store::open(path, *policy).ok());
        let mut boot1_bundle = Boot1VaultBundle::default();
        let mut live_usb_store: Option<LiveUsbStore> = None;

        // P0-1: Perform initial RemovableOnly PersistManager::open(), Boot1Store::load_vault(),
        // and LiveUsbStore::load_state_ro() inside worker thread so start_native() NEVER blocks
        // DO_WDI or FMVSS 111 Reverse at T=0!
        let mut mgr = match initial_mgr {
            Some(m) => m,
            None => {
                let opened =
                    PersistManager::open(self.cfg.persist.clone(), (self.platform_factory)());
                gl_log!(
                    "GREENLIGHT_PERSIST_INIT: mode={:?} settings_load={:?} pairings_load={:?} controllers={}",
                    opened.storage_mode(),
                    opened.settings_load_status(),
                    opened.pairings_load_status(),
                    opened.carplay_pairings().controllers.len()
                );
                let boot1_loaded = if !opened.storage_mode().is_persistent() {
                    boot1_store.as_ref().and_then(|b1| match b1.load_vault() {
                        Ok(v) => {
                            gl_log!(
                                "GREENLIGHT_PERSIST_BOOT1_INIT: bytes={} slot={:?} seq={} controllers={} fallback={}",
                                b1.device_bytes(),
                                v.active_slot,
                                v.seq,
                                v.bundle.pairings.controllers.len(),
                                v.recovered_from_fallback
                            );
                            Some(v.bundle)
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_PERSIST_BOOT1_LOAD_WARN: {e}");
                            None
                        }
                    })
                } else {
                    None
                };
                if let Some(bundle) = boot1_loaded {
                    boot1_bundle = bundle;
                    if let Ok(mut g) = self.shared.lock() {
                        self.merge_attached_boot1(&boot1_bundle, &mut g);
                        g.initial_open_pending = false;
                        self.cvar.notify_all();
                    }
                } else if !opened.storage_mode().is_persistent()
                    && let Some((store, loaded)) = self.try_open_live_usb()
                {
                    live_usb_store = Some(store);
                    if let Ok(mut g) = self.shared.lock() {
                        self.merge_attached_live_usb(&loaded, &mut g);
                        g.initial_open_pending = false;
                        self.cvar.notify_all();
                    }
                } else if let Ok(mut g) = self.shared.lock() {
                    self.merge_attached_manager(&opened, &mut g);
                    g.initial_open_pending = false;
                    self.cvar.notify_all();
                }
                opened
            }
        };

        let mut late_mount_attempts = 0u32;
        let mut next_late_probe = Instant::now() + LATE_MOUNT_RETRY_INTERVAL;

        loop {
            enum WorkerAction {
                Shutdown,
                ApplyQuiesceSync(QuiesceReport),
                WorkerQuiesceRetry {
                    inflight: Option<ActiveQuiesce>,
                    started: Instant,
                },
                Boot1Quiesce {
                    settings: Option<(UserSettings, u64)>,
                    pairings: Option<(CarPlayPairingRegistry, u64)>,
                    vaults_to_clear: Vec<VaultKind>,
                    sync_vaults: bool,
                    sync_shader: bool,
                    started: Instant,
                },
                LiveUsbBurst {
                    settings: Option<(UserSettings, u64, u64)>,
                    pairings: Option<(CarPlayPairingRegistry, u64, u64)>,
                    ensure_wifi_psk: bool,
                    vaults_to_clear: Vec<VaultKind>,
                    sync_vaults: bool,
                    sync_shader_cache: bool,
                    quiesce_started: Option<Instant>,
                },
                ResumeWritable(Option<ActiveQuiesce>),
                EnsureWifiPsk,
                FlushSettings {
                    settings: UserSettings,
                    rev: u64,
                },
                FlushPairings {
                    pairings: CarPlayPairingRegistry,
                    rev: u64,
                },
                ClearVault(VaultKind),
                SyncVaults,
                SyncShaderCache,
                ClearFirstBootUsbNotice,
                ProbeLateMount,
            }

            let sd_persistent = mgr.storage_mode().is_persistent();
            let boot1_fallback = !sd_persistent && boot1_store.is_some();
            let live_usb_fallback = !sd_persistent && !boot1_fallback && live_usb_store.is_some();
            let non_live_usb_persistent = sd_persistent || boot1_fallback;
            let any_persistent = non_live_usb_persistent || live_usb_fallback;

            let action = {
                let Ok(mut g) = self.shared.lock() else {
                    break;
                };
                g.worker_busy = false;
                g.worker_writing_settings = false;
                g.worker_writing_pairings = false;
                g.worker_draining_quiesce = false;
                self.cvar.notify_all();
                let next = loop {
                    if g.shutdown {
                        break WorkerAction::Shutdown;
                    }
                    // Poll any finished single-flight quiesce task cleanly
                    if let Some(active) = g.active_quiesce.as_ref() {
                        match active.task.try_recv() {
                            Ok(report) => {
                                let active = g.active_quiesce.take().unwrap();
                                g.active_cancel_remount = None;
                                Self::record_quiesce_completion_locked(&mut g, active, report);
                            }
                            Err(TryRecvError::Disconnected) => {
                                gl_warn!(
                                    "GREENLIGHT_PERSIST_QUIESCE_WARN: quiesce worker disconnected without report"
                                );
                                g.active_quiesce = None;
                                g.active_cancel_remount = None;
                                if g.quiesced {
                                    g.quiesce_retrigger_needed = true;
                                }
                            }
                            Err(TryRecvError::Empty) => {}
                        }
                    }
                    // 1. Synchronize any completed external quiesce report monotonically into PersistManager!
                    if let Some(rep) = g.pending_worker_quiesce_sync.take() {
                        break WorkerAction::ApplyQuiesceSync(rep);
                    }
                    // 2. While quiesced for ACC OFF: flush boot1 atomically OR retry partial/EBUSY SD quiesce!
                    if g.quiesced {
                        if g.boot1_quiesce_pending && boot1_fallback {
                            g.boot1_quiesce_pending = false;
                            let settings = g
                                .settings_dirty
                                .then(|| (g.settings.clone(), g.settings_rev));
                            let pairings = g
                                .pairings_dirty
                                .then(|| (g.pairings.clone(), g.pairings_rev));
                            let vaults_to_clear: Vec<VaultKind> =
                                g.vaults_to_clear.drain(..).collect();
                            let sync_vaults = g.vault_sync_pending;
                            g.vault_sync_pending = false;
                            let sync_shader = g.shader_sync_pending;
                            g.shader_sync_pending = false;
                            let started = g.quiesce_started_at.unwrap_or_else(Instant::now);
                            break WorkerAction::Boot1Quiesce {
                                settings,
                                pairings,
                                vaults_to_clear,
                                sync_vaults,
                                sync_shader,
                                started,
                            };
                        }
                        if g.live_usb_quiesce_pending && live_usb_fallback {
                            g.live_usb_quiesce_pending = false;
                            let settings = g
                                .settings_dirty
                                .then(|| (g.settings.clone(), g.settings_gen, g.settings_rev));
                            let pairings = g
                                .pairings_dirty
                                .then(|| (g.pairings.clone(), g.pairings_gen, g.pairings_rev));
                            let ensure_wifi_psk = g.ensure_wifi_psk_pending;
                            g.ensure_wifi_psk_pending = false;
                            let vaults_to_clear: Vec<VaultKind> =
                                g.vaults_to_clear.drain(..).collect();
                            let sync_vaults = g.vault_sync_pending;
                            g.vault_sync_pending = false;
                            g.vault_sync_retry_at = None;
                            let started = g.quiesce_started_at.unwrap_or_else(Instant::now);
                            break WorkerAction::LiveUsbBurst {
                                settings,
                                pairings,
                                ensure_wifi_psk,
                                vaults_to_clear,
                                sync_vaults,
                                // Never spend Mazda's 0.41 s ACC-OFF power-cut window on shader cache!
                                sync_shader_cache: false,
                                quiesce_started: Some(started),
                            };
                        }
                        if g.quiesce_retrigger_needed {
                            g.quiesce_retrigger_needed = false;
                            let inflight = g.active_quiesce.take();
                            g.worker_draining_quiesce = inflight.is_some();
                            let started = g.quiesce_started_at.unwrap_or_else(Instant::now);
                            break WorkerAction::WorkerQuiesceRetry { inflight, started };
                        }
                        let wait = if g.active_quiesce.is_some() {
                            Duration::from_millis(10)
                        } else {
                            Duration::from_millis(50)
                        };
                        let Ok((guard, _)) = self.cvar.wait_timeout(g, wait) else {
                            return;
                        };
                        g = guard;
                        continue;
                    }
                    // 3. Handle ACC OFF -> ON resume_writable() (draining single-flight quiesce first!)
                    if g.resume_requested {
                        g.resume_requested = false;
                        let inflight = g.active_quiesce.take();
                        g.worker_draining_quiesce = inflight.is_some();
                        break WorkerAction::ResumeWritable(inflight);
                    }
                    // 3b. On-demand FAT32 Live-USB coalesced burst: batch all ready writes into
                    //     ONE single mount -> atomic write -> vault-pack -> syncfs -> umount cycle!
                    //     Respect `live_usb_retry_at` backoff on MountFailed/EROFS/LockTimeout so
                    //     pending `ensure_wifi_psk_pending` or `vaults_to_clear` NEVER busy-spin!
                    if live_usb_fallback {
                        let now = Instant::now();
                        let live_usb_ready = g.live_usb_retry_at.map(|t| now >= t).unwrap_or(true);
                        let pairings_due = g.pairings_dirty
                            && g.pairings_retry_at.map(|t| now >= t).unwrap_or(true);
                        let settings_due = g.settings_dirty
                            && g.settings_flush_at.map(|t| now >= t).unwrap_or(true);
                        let vault_sync_due = g.vault_sync_pending
                            && g.vault_sync_retry_at.map(|t| now >= t).unwrap_or(true);
                        let shader_sync_due =
                            g.shader_sync_pending && self.cfg.shader_cache_dir.is_some();
                        let any_due = g.ensure_wifi_psk_pending
                            || !g.vaults_to_clear.is_empty()
                            || pairings_due
                            || settings_due
                            || vault_sync_due
                            || shader_sync_due;
                        if live_usb_ready && any_due {
                            // Piggyback pending debounced settings if another write is already mounting USB!
                            let settings = g
                                .settings_dirty
                                .then(|| (g.settings.clone(), g.settings_gen, g.settings_rev));
                            let pairings = g
                                .pairings_dirty
                                .then(|| (g.pairings.clone(), g.pairings_gen, g.pairings_rev));
                            let ensure_wifi_psk = g.ensure_wifi_psk_pending;
                            g.ensure_wifi_psk_pending = false;
                            let vaults_to_clear: Vec<VaultKind> =
                                g.vaults_to_clear.drain(..).collect();
                            let sync_vaults = g.vault_sync_pending;
                            g.vault_sync_pending = false;
                            g.vault_sync_retry_at = None;
                            let sync_shader_cache = shader_sync_due;
                            if sync_shader_cache {
                                g.shader_sync_pending = false;
                            }
                            g.worker_writing_settings = settings.is_some();
                            g.worker_writing_pairings = pairings.is_some() || ensure_wifi_psk;
                            break WorkerAction::LiveUsbBurst {
                                settings,
                                pairings,
                                ensure_wifi_psk,
                                vaults_to_clear,
                                sync_vaults,
                                sync_shader_cache,
                                quiesce_started: None,
                            };
                        }
                    }
                    // 4. Ensure per-car CSPRNG Wi-Fi WPA2-PSK & 0600 file ONLY on SD/boot1 (P1-1, P2-3)
                    if g.ensure_wifi_psk_pending && non_live_usb_persistent {
                        g.ensure_wifi_psk_pending = false;
                        g.worker_writing_pairings = true;
                        break WorkerAction::EnsureWifiPsk;
                    }
                    // 5. Explicit vault clears ONLY on SD/boot1 (Live-USB handles clears in 3b!)
                    if non_live_usb_persistent
                        && let Some(kind) = g.vaults_to_clear.pop_front()
                    {
                        break WorkerAction::ClearVault(kind);
                    }
                    // 6. CarPlay pairings flush (immediate or retry backoff after EROFS/I/O error)
                    let now = Instant::now();
                    let pairings_due = g.pairings_dirty
                        && non_live_usb_persistent
                        && g.pairings_retry_at.map(|t| now >= t).unwrap_or(true);
                    if pairings_due {
                        g.worker_writing_pairings = true;
                        break WorkerAction::FlushPairings {
                            pairings: g.pairings.clone(),
                            rev: g.pairings_rev,
                        };
                    }
                    // 7. Settings flush (immediate or debounce deadline reached)
                    let settings_due = g.settings_dirty
                        && non_live_usb_persistent
                        && g.settings_flush_at.map(|t| now >= t).unwrap_or(true);
                    if settings_due {
                        g.worker_writing_settings = true;
                        break WorkerAction::FlushSettings {
                            settings: g.settings.clone(),
                            rev: g.settings_rev,
                        };
                    }
                    // If purely in-memory with no late-mount probe, mark RAM writes settled cleanly
                    if !any_persistent && !self.cfg.enable_late_mount_probe {
                        if g.settings_dirty
                            && g.settings_flush_at.map(|t| now >= t).unwrap_or(true)
                        {
                            g.settings_dirty = false;
                            g.settings_flush_at = None;
                        }
                        if g.pairings_dirty {
                            g.pairings_dirty = false;
                            g.pairings_retry_at = None;
                        }
                        g.vault_sync_pending = false;
                        g.shader_sync_pending = false;
                        g.clear_first_boot_usb_notice_pending = false;
                        g.vaults_to_clear.clear();
                        g.ensure_wifi_psk_pending = false;
                        self.cvar.notify_all();
                    }
                    // 8. Runtime BlueZ & CarPlay key vault sync (SD/boot1; Live-USB coalesces in 3b)
                    if g.vault_sync_pending && non_live_usb_persistent {
                        g.vault_sync_pending = false;
                        break WorkerAction::SyncVaults;
                    }
                    // 8b. Mesa 24.0.9 warm shader cache flush to mmcblk0boot1 GLM1 tail
                    //     (Live-USB coalesces & retries shader cache in 3b above; also preserve
                    //     early shader_sync_pending while ProbeLateMount is still awaiting
                    //     `/run/greenlight/live-usb-dev` so early requests are never dropped!)
                    let live_usb_probe_pending = self.cfg.enable_late_mount_probe
                        && !sd_persistent
                        && boot1_store.is_none()
                        && live_usb_store.is_none()
                        && self.cfg.live_usb_dev_file.is_some()
                        && late_mount_attempts < LATE_MOUNT_MAX_ATTEMPTS;
                    if g.shader_sync_pending && !live_usb_fallback && !live_usb_probe_pending {
                        g.shader_sync_pending = false;
                        if boot1_store.is_some() && self.cfg.shader_cache_dir.is_some() {
                            break WorkerAction::SyncShaderCache;
                        }
                        self.cvar.notify_all();
                    }
                    // 8c. Single-writer serialized GLC1_FLAG_FIRST_BOOT_USB_NOTICE clear on boot1
                    if g.clear_first_boot_usb_notice_pending {
                        g.clear_first_boot_usb_notice_pending = false;
                        if boot1_store.is_some() {
                            break WorkerAction::ClearFirstBootUsbNotice;
                        }
                        self.cvar.notify_all();
                    }
                    // 9. Late-mount probe if T=0 started without SD GL_DATA (optional-SD hot-expand!)
                    if self.cfg.enable_late_mount_probe
                        && !sd_persistent
                        && late_mount_attempts < LATE_MOUNT_MAX_ATTEMPTS
                        && now >= next_late_probe
                    {
                        late_mount_attempts += 1;
                        next_late_probe = now + LATE_MOUNT_RETRY_INTERVAL;
                        break WorkerAction::ProbeLateMount;
                    }

                    // Compute exact next sleep deadline (zero busy-polling!)
                    let mut wait_dur = Duration::from_millis(250);
                    let live_usb_in_backoff =
                        live_usb_fallback && g.live_usb_retry_at.is_some_and(|t| now < t);
                    if live_usb_in_backoff {
                        if let Some(due) = g.live_usb_retry_at {
                            wait_dur = wait_dur.min(due.saturating_duration_since(now));
                        }
                    } else {
                        if g.settings_dirty
                            && let Some(due) = g.settings_flush_at
                        {
                            wait_dur = wait_dur.min(due.saturating_duration_since(now));
                        }
                        if g.pairings_dirty
                            && let Some(due) = g.pairings_retry_at
                        {
                            wait_dur = wait_dur.min(due.saturating_duration_since(now));
                        }
                        if g.vault_sync_pending
                            && let Some(due) = g.vault_sync_retry_at
                        {
                            wait_dur = wait_dur.min(due.saturating_duration_since(now));
                        }
                    }
                    if self.cfg.enable_late_mount_probe
                        && !sd_persistent
                        && late_mount_attempts < LATE_MOUNT_MAX_ATTEMPTS
                    {
                        wait_dur = wait_dur.min(next_late_probe.saturating_duration_since(now));
                    }
                    let Ok((guard, _)) =
                        self.cvar.wait_timeout(g, wait_dur.max(Duration::from_millis(1)))
                    else {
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
                WorkerAction::Boot1Quiesce {
                    settings,
                    pairings,
                    vaults_to_clear,
                    sync_vaults,
                    sync_shader,
                    started,
                } => {
                    let mut flushed_settings = false;
                    let mut flushed_pairings = false;
                    let mut synced_vaults = Vec::new();
                    let mut warnings = Vec::new();
                    if let Some(ref b1) = boot1_store {
                        let mut dirty_bundle = false;
                        let s_rev = settings.as_ref().map(|(_, r)| *r);
                        let p_rev = pairings.as_ref().map(|(_, r)| *r);
                        if let Some((s, _)) = settings {
                            boot1_bundle.settings = s;
                            dirty_bundle = true;
                        }
                        if let Some((p, _)) = pairings {
                            if let Some(ref psk) = p.wifi_wpa2_passphrase {
                                boot1_bundle.wifi_psk = Some(psk.clone());
                            }
                            boot1_bundle.pairings = p;
                            dirty_bundle = true;
                        }
                        for kind in &vaults_to_clear {
                            match kind {
                                VaultKind::Bluez => {
                                    boot1_bundle.bluez_vault = None;
                                    synced_vaults.push(kind.clone());
                                    dirty_bundle = true;
                                }
                                VaultKind::CarPlayHomeKit => {
                                    boot1_bundle.carplay_vault = None;
                                    synced_vaults.push(kind.clone());
                                    dirty_bundle = true;
                                }
                                VaultKind::Custom(_) => {}
                            }
                        }
                        if sync_vaults {
                            for binding in &self.cfg.persist.vaults {
                                if let Ok(Some(snap)) = capture_runtime_dir(
                                    &binding.kind,
                                    &binding.runtime_dir,
                                    binding.max_raw_bytes,
                                ) {
                                    match binding.kind {
                                        VaultKind::Bluez => {
                                            boot1_bundle.bluez_vault = Some(snap);
                                            if !synced_vaults.contains(&binding.kind) {
                                                synced_vaults.push(binding.kind.clone());
                                            }
                                            dirty_bundle = true;
                                        }
                                        VaultKind::CarPlayHomeKit => {
                                            boot1_bundle.carplay_vault = Some(snap);
                                            if !synced_vaults.contains(&binding.kind) {
                                                synced_vaults.push(binding.kind.clone());
                                            }
                                            dirty_bundle = true;
                                        }
                                        VaultKind::Custom(_) => {}
                                    }
                                }
                            }
                        }
                        if dirty_bundle {
                            match b1.save_vault(&boot1_bundle, 0) {
                                Ok(_) => {
                                    flushed_settings = s_rev.is_some();
                                    flushed_pairings = p_rev.is_some();
                                    if let Ok(mut g) = self.shared.lock() {
                                        if s_rev == Some(g.settings_rev) {
                                            g.settings_dirty = false;
                                            g.settings_flush_at = None;
                                        }
                                        if p_rev == Some(g.pairings_rev) {
                                            g.pairings_dirty = false;
                                            g.pairings_retry_at = None;
                                        }
                                        g.worker_writes_completed += 1;
                                    }
                                }
                                Err(e) => warnings.push(format!("boot1 quiesce save: {e}")),
                            }
                        }
                        if sync_shader
                            && started.elapsed() < Duration::from_millis(150)
                            && let Some(ref sdir) = self.cfg.shader_cache_dir
                            && let Err(e) = b1.save_shader_cache(sdir, &self.cfg.mesa_build_id)
                        {
                            warnings.push(format!("boot1 quiesce shader: {e}"));
                        }
                    }
                    let elapsed = started.elapsed();
                    let rep = QuiesceReport {
                        elapsed,
                        within_power_cut_window: elapsed <= self.cfg.quiesce_budget,
                        storage_was_persistent: boot1_store.is_some(),
                        flushed_settings,
                        flushed_pairings,
                        synced_vaults,
                        skipped_due_to_budget: false,
                        filesystem_synced: warnings.is_empty(),
                        remounted_read_only: true,
                        warnings,
                    };
                    if let Ok(mut g) = self.shared.lock() {
                        if g.completed_quiesce_reports.len() >= 8 {
                            let _ = g.completed_quiesce_reports.pop_front();
                        }
                        g.completed_quiesce_reports.push_back(rep);
                        self.cvar.notify_all();
                    }
                }
                WorkerAction::LiveUsbBurst {
                    settings,
                    pairings,
                    ensure_wifi_psk,
                    vaults_to_clear,
                    sync_vaults,
                    sync_shader_cache,
                    quiesce_started,
                } => {
                    let has_work = settings.is_some()
                        || pairings.is_some()
                        || ensure_wifi_psk
                        || !vaults_to_clear.is_empty()
                        || sync_vaults
                        || sync_shader_cache;
                    let mut flushed_settings = false;
                    let mut flushed_pairings = false;
                    let mut synced_vaults = Vec::new();
                    let mut warnings = Vec::new();

                    if has_work && let Some(ref usb) = live_usb_store {
                        let s_rev = settings.as_ref().map(|(_, _, r)| *r);
                        let p_rev = pairings.as_ref().map(|(_, _, r)| *r);
                        let req = LiveUsbBurstRequest {
                            settings: settings.as_ref().map(|(s, sgen, _)| (s.clone(), *sgen)),
                            pairings: pairings.as_ref().map(|(p, pgen, _)| (p.clone(), *pgen)),
                            ensure_wifi_psk,
                            vaults_to_clear: vaults_to_clear.clone(),
                            vaults_to_sync: if sync_vaults {
                                self.cfg.persist.vaults.clone()
                            } else {
                                Vec::new()
                            },
                            shader_cache: if sync_shader_cache {
                                self.cfg
                                    .shader_cache_dir
                                    .clone()
                                    .map(|dir| (dir, self.cfg.mesa_build_id.clone()))
                            } else {
                                None
                            },
                            allow_vault_shrink: !vaults_to_clear.is_empty(),
                            lock_timeout: if quiesce_started.is_some() {
                                ACC_OFF_USB_LOCK_TIMEOUT
                            } else {
                                DEFAULT_USB_LOCK_TIMEOUT
                            },
                        };
                        let mut plat = (self.platform_factory)();
                        match usb.commit_burst_rw(plat.as_mut(), &req) {
                            Ok(mut out) => {
                                if let Some(ref psk) = out.wifi_psk
                                    && let Some(ref out_path) = self.cfg.wifi_psk_out_path
                                {
                                    let needs_sync =
                                        match read_bounded_regular_file(out_path, 256, false) {
                                            Ok(mut cur) => {
                                                let matches = std::str::from_utf8(&cur)
                                                    .is_ok_and(|s| s.trim() == psk);
                                                zeroize_bytes(&mut cur);
                                                !matches
                                            }
                                            Err(_) => true,
                                        };
                                    if needs_sync {
                                        write_wifi_psk_file_0600(out_path, psk);
                                    }
                                }
                                flushed_settings = out.settings_gen.is_some();
                                flushed_pairings = out.pairings_gen.is_some();
                                for k in &out.cleared_vaults {
                                    if !synced_vaults.contains(k) {
                                        synced_vaults.push(k.clone());
                                    }
                                }
                                for sv in &out.synced_vaults {
                                    let k = match sv {
                                        greenlight_persist::VaultSyncOutcome::Synced {
                                            vault,
                                            ..
                                        }
                                        | greenlight_persist::VaultSyncOutcome::Unchanged {
                                            vault,
                                            ..
                                        }
                                        | greenlight_persist::VaultSyncOutcome::RuntimeEmpty {
                                            vault,
                                        }
                                        | greenlight_persist::VaultSyncOutcome::Cleared {
                                            vault,
                                            ..
                                        } => vault.clone(),
                                    };
                                    if !synced_vaults.contains(&k) {
                                        synced_vaults.push(k);
                                    }
                                }
                                gl_log!(
                                    "GREENLIGHT_PERSIST_LIVE_USB_BURST_OK: settings_gen={:?} pairings_gen={:?} cleared={} synced={} vault_cache={:?} shaders={:?}",
                                    out.settings_gen,
                                    out.pairings_gen,
                                    out.cleared_vaults.len(),
                                    out.synced_vaults.len(),
                                    out.vault_cache,
                                    out.shader_cache
                                );
                                if let Ok(mut g) = self.shared.lock() {
                                    g.live_usb_retry_at = None;
                                    if let Some(sgen) = out.settings_gen {
                                        g.settings_gen = sgen;
                                        if s_rev == Some(g.settings_rev) {
                                            g.settings_dirty = false;
                                            g.settings_flush_at = None;
                                        }
                                    }
                                    if let Some(pgen) = out.pairings_gen {
                                        g.pairings_gen = pgen;
                                        if p_rev == Some(g.pairings_rev) {
                                            g.pairings_dirty = false;
                                            g.pairings_retry_at = None;
                                        }
                                    }
                                    if let Some(ref psk) = out.wifi_psk {
                                        g.pairings.wifi_wpa2_passphrase = Some(psk.clone());
                                    }
                                    g.worker_writes_completed += 1;
                                }
                                if let Some(ref mut psk) = out.wifi_psk {
                                    zeroize_string(psk);
                                }
                            }
                            Err(e) => {
                                let backoff = match e {
                                    LiveUsbError::LockTimeout { .. } => Duration::from_secs(1),
                                    _ => Duration::from_secs(5),
                                };
                                gl_warn!("GREENLIGHT_PERSIST_LIVE_USB_BURST_WARN: {e}");
                                warnings.push(format!("live-usb burst: {e}"));
                                if let Ok(mut g) = self.shared.lock() {
                                    let retry_at = Instant::now() + backoff;
                                    g.live_usb_retry_at = Some(retry_at);
                                    if s_rev == Some(g.settings_rev) {
                                        g.settings_flush_at = Some(retry_at);
                                    }
                                    if p_rev == Some(g.pairings_rev) {
                                        g.pairings_retry_at = Some(retry_at);
                                    }
                                    if ensure_wifi_psk {
                                        g.ensure_wifi_psk_pending = true;
                                    }
                                    for kind in vaults_to_clear {
                                        Self::enqueue_clear_vault_locked(&mut g, kind);
                                    }
                                    if sync_vaults {
                                        g.vault_sync_pending = true;
                                        g.vault_sync_retry_at = Some(retry_at);
                                    }
                                    if sync_shader_cache {
                                        g.shader_sync_pending = true;
                                    }
                                }
                            }
                        }
                    }

                    if let Some(started) = quiesce_started {
                        let elapsed = started.elapsed();
                        let rep = QuiesceReport {
                            elapsed,
                            within_power_cut_window: elapsed <= self.cfg.quiesce_budget,
                            storage_was_persistent: live_usb_store.is_some(),
                            flushed_settings,
                            flushed_pairings,
                            synced_vaults,
                            skipped_due_to_budget: false,
                            filesystem_synced: warnings.is_empty(),
                            // On-demand FAT32 Live-USB is ALWAYS unmounted between bursts!
                            remounted_read_only: true,
                            warnings,
                        };
                        if let Ok(mut g) = self.shared.lock() {
                            if g.completed_quiesce_reports.len() >= 8 {
                                let _ = g.completed_quiesce_reports.pop_front();
                            }
                            g.completed_quiesce_reports.push_back(rep);
                            self.cvar.notify_all();
                        }
                    }
                }
                WorkerAction::WorkerQuiesceRetry { inflight, started } => {
                    // Drain any single-flight quiesce task first (never drop or double-spawn!)
                    if let Some(active) = inflight {
                        match active.task.wait_timeout(Duration::from_millis(250)) {
                            Ok(report) => {
                                mgr.mark_externally_quiesced(&report);
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_draining_quiesce = false;
                                    g.active_cancel_remount = None;
                                    Self::record_quiesce_completion_locked(&mut g, active, report);
                                    g.pending_worker_quiesce_sync = None;
                                }
                            }
                            Err(RecvTimeoutError::Timeout) => {
                                // Still running on a slow/dying SD card: put handle back!
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_draining_quiesce = false;
                                    g.active_quiesce = Some(active);
                                    if g.quiesced {
                                        g.quiesce_retrigger_needed = true;
                                    }
                                }
                                continue;
                            }
                            Err(RecvTimeoutError::Disconnected) => {
                                // Quiesce thread exited without sending report: never spin; proceed to
                                // direct worker quiesce if ACC is still OFF.
                                gl_warn!(
                                    "GREENLIGHT_PERSIST_QUIESCE_WARN: quiesce task disconnected during retry"
                                );
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_draining_quiesce = false;
                                    g.active_cancel_remount = None;
                                }
                            }
                        }
                    }
                    // If ACC is still OFF and PersistManager is NOT yet ReadOnlyQuiesced,
                    // retry quiesce_for_power_loss() directly now that all worker FDs are closed!
                    let still_quiesced = self.shared.lock().map(|g| g.quiesced).unwrap_or(false);
                    if still_quiesced && mgr.quiesce_state() != QuiesceState::ReadOnlyQuiesced {
                        let rem = self
                            .cfg
                            .quiesce_budget
                            .saturating_sub(started.elapsed())
                            .max(Duration::from_millis(80));
                        let rep = mgr.quiesce_for_power_loss(rem);
                        if let Ok(mut g) = self.shared.lock() {
                            if g.completed_quiesce_reports.len() >= 8 {
                                let _ = g.completed_quiesce_reports.pop_front();
                            }
                            g.completed_quiesce_reports.push_back(rep);
                            self.cvar.notify_all();
                        }
                    }
                }
                WorkerAction::ResumeWritable(inflight) => {
                    // P0-3 / P1-1: Drain single-flight quiesce task BEFORE calling resume_writable()!
                    if let Some(active) = inflight {
                        active.cancel_remount.store(true, Ordering::Release);
                        match active.task.wait_timeout(Duration::from_millis(350)) {
                            Ok(report) => {
                                mgr.mark_externally_quiesced(&report);
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_draining_quiesce = false;
                                    g.active_cancel_remount = None;
                                    Self::record_quiesce_completion_locked(&mut g, active, report);
                                    g.pending_worker_quiesce_sync = None;
                                }
                            }
                            Err(RecvTimeoutError::Timeout) => {
                                // Never prematurely mark Active while a quiesce thread is still running!
                                gl_warn!(
                                    "GREENLIGHT_PERSIST_RESUME_WAIT_WARN: quiesce task still running (timeout)"
                                );
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_draining_quiesce = false;
                                    g.active_quiesce = Some(active);
                                    if !g.quiesced {
                                        g.resume_requested = true;
                                    }
                                }
                                thread::sleep(Duration::from_millis(25));
                                continue;
                            }
                            Err(RecvTimeoutError::Disconnected) => {
                                // Quiesce thread exited without sending report: never spin; proceed
                                // to resume_writable() (which checks /proc/mounts for RO).
                                gl_warn!(
                                    "GREENLIGHT_PERSIST_RESUME_WAIT_WARN: quiesce task disconnected"
                                );
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_draining_quiesce = false;
                                    g.active_cancel_remount = None;
                                }
                            }
                        }
                    }
                    // Abort resume if ACC flipped back OFF or another quiesce is active!
                    if self
                        .shared
                        .lock()
                        .map(|g| g.quiesced || g.active_quiesce.is_some())
                        .unwrap_or(false)
                    {
                        continue;
                    }
                    if !mgr.storage_mode().is_persistent()
                        && (boot1_store.is_some() || live_usb_store.is_some())
                    {
                        if let Ok(mut g) = self.shared.lock() {
                            g.last_resume_error = None;
                            g.live_usb_retry_at = None;
                            g.worker_resumes_completed += 1;
                            if g.settings_dirty {
                                g.settings_flush_at = Some(Instant::now());
                            }
                            if g.pairings_dirty {
                                g.pairings_retry_at = None;
                            }
                            if g.vault_sync_pending {
                                g.vault_sync_retry_at = None;
                            }
                        }
                        continue;
                    }
                    match mgr.resume_writable() {
                        Ok(()) => {
                            gl_log!("GREENLIGHT_PERSIST_RESUME_RW_OK");
                            if let Ok(mut g) = self.shared.lock() {
                                g.last_resume_error = None;
                                g.worker_resumes_completed += 1;
                                // Pull any deferred dirty settings & pairings forward immediately!
                                if g.settings_dirty {
                                    g.settings_flush_at = Some(Instant::now());
                                }
                                if g.pairings_dirty {
                                    g.pairings_retry_at = None;
                                }
                            }
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_PERSIST_RESUME_RW_WARN: {e}");
                            if let Ok(mut g) = self.shared.lock() {
                                g.last_resume_error = Some(e.to_string());
                            }
                        }
                    }
                }
                WorkerAction::EnsureWifiPsk => {
                    // P1-1: Never write ephemeral Wi-Fi PSK in InMemory mode; sync file when persistent!
                    if mgr.storage_mode().is_persistent() {
                        match mgr.ensure_carplay_wifi_passphrase() {
                            Ok((mut psk, outcome)) => {
                                if let Some(ref out_path) = self.cfg.wifi_psk_out_path {
                                    let needs_sync = match read_bounded_regular_file(out_path, 256, false) {
                                        Ok(mut cur) => {
                                            let matches = std::str::from_utf8(&cur)
                                                .is_ok_and(|s| s.trim() == psk);
                                            zeroize_bytes(&mut cur);
                                            !matches
                                        }
                                        Err(_) => true,
                                    };
                                    if needs_sync {
                                        write_wifi_psk_file_0600(out_path, &psk);
                                    }
                                }
                                if let Ok(mut g) = self.shared.lock() {
                                    g.pairings.wifi_wpa2_passphrase = Some(psk.clone());
                                    g.pairings_gen = mgr.pairings_generation();
                                }
                                zeroize_string(&mut psk);
                                gl_log!(
                                    "GREENLIGHT_PERSIST_WIFI_PSK_READY: persistent=true outcome={outcome:?}"
                                );
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_WIFI_PSK_WARN: {e}");
                            }
                        }
                    } else if let Some(ref b1) = boot1_store {
                        let existing = boot1_bundle
                            .wifi_psk
                            .as_deref()
                            .or(boot1_bundle.pairings.wifi_wpa2_passphrase.as_deref())
                            .filter(|s| validate_wpa2_passphrase(s).is_ok())
                            .map(str::to_string);
                        let (mut psk, needs_save) = match existing {
                            Some(s) => (s, false),
                            None => match generate_wpa2_passphrase() {
                                Ok(s) => (s, true),
                                Err(e) => {
                                    gl_warn!("GREENLIGHT_PERSIST_BOOT1_WIFI_PSK_GEN_WARN: {e}");
                                    continue;
                                }
                            },
                        };
                        if needs_save {
                            boot1_bundle.wifi_psk = Some(psk.clone());
                            boot1_bundle.pairings.wifi_wpa2_passphrase = Some(psk.clone());
                            if let Err(e) = b1.save_vault(&boot1_bundle, 0) {
                                gl_warn!("GREENLIGHT_PERSIST_BOOT1_WIFI_PSK_WARN: {e}");
                                zeroize_string(&mut psk);
                                continue;
                            }
                        }
                        if let Some(ref out_path) = self.cfg.wifi_psk_out_path {
                            let needs_sync = match read_bounded_regular_file(out_path, 256, false) {
                                Ok(mut cur) => {
                                    let matches = std::str::from_utf8(&cur)
                                        .is_ok_and(|s| s.trim() == psk);
                                    zeroize_bytes(&mut cur);
                                    !matches
                                }
                                Err(_) => true,
                            };
                            if needs_sync {
                                write_wifi_psk_file_0600(out_path, &psk);
                            }
                        }
                        if let Ok(mut g) = self.shared.lock() {
                            g.pairings.wifi_wpa2_passphrase = Some(psk.clone());
                            if needs_save {
                                g.worker_writes_completed += 1;
                            }
                        }
                        zeroize_string(&mut psk);
                        gl_log!(
                            "GREENLIGHT_PERSIST_WIFI_PSK_READY: backend=boot1 generated={needs_save}"
                        );
                    }
                }
                WorkerAction::FlushSettings { settings, rev } => {
                    if mgr.storage_mode().is_persistent() {
                        match mgr.update_settings(|dst| *dst = settings) {
                            Ok(outcome) => {
                                let new_gen = mgr.settings_generation();
                                if let Ok(mut g) = self.shared.lock() {
                                    g.settings_gen = new_gen;
                                    match outcome {
                                        WriteOutcome::Persisted { .. } => {
                                            if g.settings_rev == rev {
                                                g.settings_dirty = false;
                                                g.settings_flush_at = None;
                                            }
                                            g.worker_writes_completed += 1;
                                        }
                                        WriteOutcome::DeferredQuiesced => {}
                                        WriteOutcome::InMemoryOnly => {
                                            if !self.cfg.enable_late_mount_probe && g.settings_rev == rev {
                                                g.settings_dirty = false;
                                                g.settings_flush_at = None;
                                            }
                                        }
                                    }
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_SETTINGS_SAVE_WARN: {e}");
                                if let Ok(mut g) = self.shared.lock()
                                    && g.settings_rev == rev
                                {
                                    g.settings_flush_at = Some(Instant::now() + Duration::from_secs(5));
                                }
                            }
                        }
                    } else if let Some(ref b1) = boot1_store {
                        boot1_bundle.settings = settings;
                        match b1.save_vault(&boot1_bundle, 0) {
                            Ok((_slot, seq)) => {
                                if let Ok(mut g) = self.shared.lock() {
                                    g.settings_gen = seq;
                                    if g.settings_rev == rev {
                                        g.settings_dirty = false;
                                        g.settings_flush_at = None;
                                    }
                                    g.worker_writes_completed += 1;
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_BOOT1_SETTINGS_SAVE_WARN: {e}");
                                if let Ok(mut g) = self.shared.lock()
                                    && g.settings_rev == rev
                                {
                                    g.settings_flush_at = Some(Instant::now() + Duration::from_secs(5));
                                }
                            }
                        }
                    }
                }
                WorkerAction::FlushPairings { pairings, rev } => {
                    if mgr.storage_mode().is_persistent() {
                        match mgr.update_carplay_pairings(|dst| {
                            *dst = pairings;
                            Ok(())
                        }) {
                            Ok(outcome) => {
                                let new_gen = mgr.pairings_generation();
                                if let Ok(mut g) = self.shared.lock() {
                                    g.pairings_gen = new_gen;
                                    match outcome {
                                        WriteOutcome::Persisted { .. } => {
                                            if g.pairings_rev == rev {
                                                g.pairings_dirty = false;
                                                g.pairings_retry_at = None;
                                            }
                                            g.worker_writes_completed += 1;
                                        }
                                        WriteOutcome::DeferredQuiesced => {}
                                        WriteOutcome::InMemoryOnly => {
                                            if !self.cfg.enable_late_mount_probe && g.pairings_rev == rev {
                                                g.pairings_dirty = false;
                                                g.pairings_retry_at = None;
                                            }
                                        }
                                    }
                                }
                            }
                            Err(e) => {
                                // P0-2: NEVER clear pairings_dirty=false on write error (e.g. EROFS)!
                                // Keep dirty with retry backoff; cleared immediately on ResumeWritable.
                                gl_warn!("GREENLIGHT_PERSIST_PAIRINGS_SAVE_WARN: {e}");
                                if let Ok(mut g) = self.shared.lock()
                                    && g.pairings_rev == rev
                                {
                                    g.pairings_retry_at = Some(Instant::now() + Duration::from_secs(5));
                                }
                            }
                        }
                    } else if let Some(ref b1) = boot1_store {
                        if let Some(ref psk) = pairings.wifi_wpa2_passphrase {
                            boot1_bundle.wifi_psk = Some(psk.clone());
                        }
                        boot1_bundle.pairings = pairings;
                        match b1.save_vault(&boot1_bundle, 0) {
                            Ok((_slot, seq)) => {
                                if let Ok(mut g) = self.shared.lock() {
                                    g.pairings_gen = seq;
                                    if g.pairings_rev == rev {
                                        g.pairings_dirty = false;
                                        g.pairings_retry_at = None;
                                    }
                                    g.worker_writes_completed += 1;
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_BOOT1_PAIRINGS_SAVE_WARN: {e}");
                                if let Ok(mut g) = self.shared.lock()
                                    && g.pairings_rev == rev
                                {
                                    g.pairings_retry_at = Some(Instant::now() + Duration::from_secs(5));
                                }
                            }
                        }
                    }
                }
                WorkerAction::ClearVault(kind) => {
                    if mgr.storage_mode().is_persistent() {
                        match mgr.clear_vault(&kind) {
                            Ok(out) => {
                                gl_log!("GREENLIGHT_PERSIST_VAULT_CLEARED: {out:?}");
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_writes_completed += 1;
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_VAULT_CLEAR_WARN({kind}): {e}");
                            }
                        }
                    } else if let Some(ref b1) = boot1_store {
                        let cleared = match kind {
                            VaultKind::Bluez => {
                                boot1_bundle.bluez_vault = None;
                                true
                            }
                            VaultKind::CarPlayHomeKit => {
                                boot1_bundle.carplay_vault = None;
                                true
                            }
                            VaultKind::Custom(_) => false,
                        };
                        if cleared {
                            match b1.save_vault(&boot1_bundle, 0) {
                                Ok((slot, seq)) => {
                                    gl_log!("GREENLIGHT_PERSIST_BOOT1_VAULT_CLEARED: {kind} slot={slot:?} seq={seq}");
                                    if let Ok(mut g) = self.shared.lock() {
                                        g.worker_writes_completed += 1;
                                    }
                                }
                                Err(e) => {
                                    gl_warn!("GREENLIGHT_PERSIST_BOOT1_VAULT_CLEAR_WARN({kind}): {e}");
                                }
                            }
                        }
                    }
                }
                WorkerAction::SyncVaults => {
                    if mgr.storage_mode().is_persistent() {
                        match mgr.sync_all_vaults() {
                            Ok(outcomes) => {
                                for out in outcomes {
                                    gl_log!("GREENLIGHT_PERSIST_VAULT_SYNC: {out:?}");
                                }
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_writes_completed += 1;
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_VAULT_SYNC_WARN: {e}");
                            }
                        }
                    } else if let Some(ref b1) = boot1_store {
                        let mut changed = false;
                        for binding in &self.cfg.persist.vaults {
                            if let Ok(Some(snap)) = capture_runtime_dir(
                                &binding.kind,
                                &binding.runtime_dir,
                                binding.max_raw_bytes,
                            ) {
                                match binding.kind {
                                    VaultKind::Bluez => {
                                        boot1_bundle.bluez_vault = Some(snap);
                                        changed = true;
                                    }
                                    VaultKind::CarPlayHomeKit => {
                                        boot1_bundle.carplay_vault = Some(snap);
                                        changed = true;
                                    }
                                    VaultKind::Custom(_) => {}
                                }
                            }
                        }
                        if changed {
                            match b1.save_vault(&boot1_bundle, 0) {
                                Ok((slot, seq)) => {
                                    gl_log!("GREENLIGHT_PERSIST_BOOT1_VAULT_SYNC: slot={slot:?} seq={seq}");
                                    if let Ok(mut g) = self.shared.lock() {
                                        g.worker_writes_completed += 1;
                                    }
                                }
                                Err(e) => {
                                    gl_warn!("GREENLIGHT_PERSIST_BOOT1_VAULT_SYNC_WARN: {e}");
                                }
                            }
                        }
                    }
                }
                WorkerAction::SyncShaderCache => {
                    if let (Some(b1), Some(sdir)) = (&boot1_store, &self.cfg.shader_cache_dir) {
                        match b1.save_shader_cache(sdir, &self.cfg.mesa_build_id) {
                            Ok(out) => {
                                gl_log!("GREENLIGHT_PERSIST_BOOT1_SHADER_SYNC: {out:?}");
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_writes_completed += 1;
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_BOOT1_SHADER_SYNC_WARN: {e}");
                            }
                        }
                    }
                }
                WorkerAction::ClearFirstBootUsbNotice => {
                    if let Some(ref b1) = boot1_store
                        && let Ok(ctrl) = b1.load_control()
                        && ctrl.block.first_boot_usb_notice_pending()
                    {
                        match b1.save_control_flags(ctrl.block.flags & !GLC1_FLAG_FIRST_BOOT_USB_NOTICE)
                        {
                            Ok((slot, blk)) => {
                                gl_log!(
                                    "GREENLIGHT_PERSIST_BOOT1_FIRST_BOOT_CLEARED: slot={slot:?} seq={}",
                                    blk.seq
                                );
                                if let Ok(mut g) = self.shared.lock() {
                                    g.worker_writes_completed += 1;
                                }
                            }
                            Err(e) => {
                                gl_warn!("GREENLIGHT_PERSIST_BOOT1_FIRST_BOOT_CLEAR_WARN: {e}");
                            }
                        }
                    }
                }
                WorkerAction::ProbeLateMount => {
                    let candidate =
                        PersistManager::open(self.cfg.persist.clone(), (self.platform_factory)());
                    if candidate.storage_mode().is_persistent() {
                        mgr = candidate;
                        live_usb_store = None;
                        gl_log!(
                            "GREENLIGHT_PERSIST_LATE_MOUNT_ATTACHED: mode={:?}",
                            mgr.storage_mode()
                        );
                        if let Ok(mut g) = self.shared.lock() {
                            self.merge_attached_manager(&mgr, &mut g);
                        }
                    } else if boot1_store.is_none()
                        && live_usb_store.is_none()
                        && let Some((store, loaded)) = self.try_open_live_usb()
                    {
                        live_usb_store = Some(store);
                        if let Ok(mut g) = self.shared.lock() {
                            self.merge_attached_live_usb(&loaded, &mut g);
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
            if let Some(ref active) = g.active_quiesce {
                active.cancel_remount.store(true, Ordering::Release);
            }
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
        gl_warn!(
            "GREENLIGHT_PERSIST_WIFI_PSK_MKDIR_WARN({}): {e}",
            parent.display()
        );
        return;
    }
    if let Err(e) = atomic_write_file(parent, fname, psk.as_bytes(), 0o600) {
        gl_warn!(
            "GREENLIGHT_PERSIST_WIFI_PSK_WRITE_WARN({}): {e}",
            out_path.display()
        );
    }
}

// ============================================================================
// Thread-Safe Pure-Rust Overflow-Safe (`i128`) POSIX Timezone Converter (P1-3)
// ============================================================================

/// Compute local `(hour_24, minute)` from UTC `unix_secs` and a sanitized POSIX/IANA timezone
/// string without calling `setenv("TZ", ...)` across threads.
///
/// All intermediate civil/DST arithmetic runs in `i128` (zero overflow panics across full
/// `i64::MIN..=i64::MAX`) and evaluates transitions across `(year - 1, year, year + 1)` so
/// Northern Hemisphere, Southern Hemisphere, and Jan 1 year-boundary DST transitions are exact.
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
        "Australia/Sydney" => "AEST-10AEDT,M10.1.0,M4.1.0/3",
        other => other,
    };

    let rule = parse_posix_tz(posix)?;
    let offset_secs = rule.utc_offset_secs(i128::from(unix_secs))?;
    let local_secs = i128::from(unix_secs).checked_add(i128::from(offset_secs))?;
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
    fn utc_offset_secs(self, unix_secs: i128) -> Option<i64> {
        let Some((dst_off, start, end)) = self.dst else {
            return Some(self.std_utc_offset);
        };
        let approx_std = unix_secs.checked_add(i128::from(self.std_utc_offset))?;
        let (year, _, _) = civil_from_days(approx_std.div_euclid(86_400))?;

        // P1-3: Evaluate all transitions across (year - 1, year, year + 1) and pick the latest
        // transition <= unix_secs (exact for both hemispheres AND Dec 31 / Jan 1 DST crossings!).
        let mut transitions: [(i128, i64); 6] = [(i128::MIN, self.std_utc_offset); 6];
        let mut count = 0usize;
        for dy in [-1i128, 0i128, 1i128] {
            let y = year.checked_add(dy)?;
            let start_utc = transition_utc_secs(y, start, self.std_utc_offset)?;
            let end_utc = transition_utc_secs(y, end, dst_off)?;
            transitions[count] = (start_utc, dst_off);
            count += 1;
            transitions[count] = (end_utc, self.std_utc_offset);
            count += 1;
        }
        transitions[..count].sort_unstable_by_key(|&(t, _)| t);

        let mut active = self.std_utc_offset;
        for &(t, new_off) in &transitions[..count] {
            if t <= unix_secs {
                active = new_off;
            } else {
                break;
            }
        }
        Some(active)
    }
}

fn parse_posix_tz(s: &str) -> Option<PosixTzRule> {
    let bytes = s.as_bytes();
    let mut i = 0usize;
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

    let dst_start = i;
    while i < bytes.len() && bytes[i].is_ascii_alphabetic() {
        i += 1;
    }
    if i == dst_start {
        return None;
    }
    let dst_utc_offset = if i < bytes.len() && bytes[i] != b',' {
        let (posix_dst_secs, ni) = parse_posix_offset(s, i)?;
        i = ni;
        -posix_dst_secs
    } else {
        std_utc_offset + 3_600
    };

    if i >= bytes.len() {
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
    if h > 167 || mins >= 60 || secs >= 60 {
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

fn transition_utc_secs(year: i128, tr: DstTransition, active_offset_before: i64) -> Option<i128> {
    let dim = days_in_month(year, tr.month);
    let first_day_serial = days_from_civil(year, tr.month as u32, 1)?;
    // 1970-01-01 was Thursday (4)
    let first_dow = first_day_serial.checked_add(4)?.rem_euclid(7) as u8;
    let delta = (tr.weekday + 7 - first_dow) % 7;
    let mut day = 1u8 + delta + (tr.week.saturating_sub(1)) * 7;
    while day > dim {
        day -= 7;
    }
    let local_midnight = days_from_civil(year, tr.month as u32, day as u32)?.checked_mul(86_400)?;
    local_midnight
        .checked_add(i128::from(tr.time_secs))?
        .checked_sub(i128::from(active_offset_before))
}

fn is_leap_year(year: i128) -> bool {
    (year.rem_euclid(4) == 0 && year.rem_euclid(100) != 0) || (year.rem_euclid(400) == 0)
}

fn days_in_month(year: i128, month: u8) -> u8 {
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => if is_leap_year(year) { 29 } else { 28 },
        _ => 30,
    }
}

/// Overflow-safe Howard Hinnant civil-to-days algorithm in `i128` (days since 1970-01-01).
fn days_from_civil(year: i128, month: u32, day: u32) -> Option<i128> {
    let y = year.checked_sub(i128::from(month <= 2))?;
    let era = y.div_euclid(400);
    let yoe = y.rem_euclid(400);
    let m = i128::from(month);
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + i128::from(day) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era.checked_mul(146_097)?.checked_add(doe)?.checked_sub(719_468)
}

/// Overflow-safe Howard Hinnant days-to-civil algorithm in `i128`.
fn civil_from_days(z: i128) -> Option<(i128, u32, u32)> {
    let z = z.checked_add(719_468)?;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = era.checked_mul(400)?.checked_add(yoe)?;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    Some((y.checked_add(i128::from(m <= 2))?, m as u32, d as u32))
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_persist::{MockStoragePlatform, StorageError, StorageOp, SysBlockInfo};
    use std::fs;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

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

    #[derive(Default)]
    struct MockMountState {
        mounted: bool,
        read_only: bool,
        open_delay: Duration,
        sync_delay: Duration,
        fail_first_remount_ro_ebusy: bool,
        ops: Vec<StorageOp>,
    }

    struct StatefulMockPlatform {
        mount_path: PathBuf,
        state: Arc<Mutex<MockMountState>>,
    }

    impl StoragePlatform for StatefulMockPlatform {
        fn read_proc_mounts(&self) -> std::io::Result<String> {
            let delay = self.state.lock().unwrap().open_delay;
            if !delay.is_zero() {
                thread::sleep(delay);
            }
            let st = self.state.lock().unwrap();
            if !st.mounted {
                return Ok(String::new());
            }
            let mode = if st.read_only { "ro" } else { "rw" };
            Ok(format!(
                "/dev/sda4 {} ext4 {mode},noatime,sync,nosuid,nodev,noexec 0 0\n",
                self.mount_path.display()
            ))
        }
        fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
            if base_dev == "sda" {
                SysBlockInfo {
                    removable: Some(true),
                    sysfs_target: Some(
                        "/sys/devices/soc0/soc/2100000.bus/2184200.usb/ci_hdrc.1/usb1/1-1/1-1:1.0/host0/target0:0:0/0:0:0:0/block/sda"
                            .into(),
                    ),
                    device_type: None,
                }
            } else {
                SysBlockInfo::default()
            }
        }
        fn device_exists(&self, _dev_path: &Path) -> bool {
            false
        }
        fn verify_mount_boundary(&self, _mp: &Path) -> Result<(), StorageError> {
            Ok(())
        }
        fn mount_removable(
            &mut self,
            d: &Path,
            mp: &Path,
            fs: &str,
        ) -> Result<(), StorageError> {
            let mut st = self.state.lock().unwrap();
            st.mounted = true;
            st.read_only = false;
            st.ops.push(StorageOp::MountRemovable {
                dev: d.to_path_buf(),
                mount_point: mp.to_path_buf(),
                fstype: fs.to_string(),
            });
            Ok(())
        }
        fn mount_removable_ro(
            &mut self,
            d: &Path,
            mp: &Path,
            fs: &str,
        ) -> Result<(), StorageError> {
            let mut st = self.state.lock().unwrap();
            st.mounted = true;
            st.read_only = true;
            st.ops.push(StorageOp::MountRemovableRo {
                dev: d.to_path_buf(),
                mount_point: mp.to_path_buf(),
                fstype: fs.to_string(),
            });
            Ok(())
        }
        fn umount(&mut self, mp: &Path) -> Result<(), StorageError> {
            let mut st = self.state.lock().unwrap();
            st.mounted = false;
            st.ops.push(StorageOp::Umount(mp.to_path_buf()));
            Ok(())
        }
        fn sync_filesystem(&mut self, dir: &Path) -> Result<(), StorageError> {
            let delay = self.state.lock().unwrap().sync_delay;
            if !delay.is_zero() {
                thread::sleep(delay);
            }
            let mut st = self.state.lock().unwrap();
            st.ops.push(StorageOp::SyncFilesystem(dir.to_path_buf()));
            Ok(())
        }
        fn remount_read_only(&mut self, mp: &Path) -> Result<(), StorageError> {
            let mut st = self.state.lock().unwrap();
            if st.fail_first_remount_ro_ebusy {
                st.fail_first_remount_ro_ebusy = false;
                return Err(StorageError::RemountFailed("EBUSY (simulated open FD)".into()));
            }
            st.read_only = true;
            st.ops.push(StorageOp::RemountReadOnly(mp.to_path_buf()));
            Ok(())
        }
        fn remount_read_write(&mut self, mp: &Path) -> Result<(), StorageError> {
            let mut st = self.state.lock().unwrap();
            st.read_only = false;
            st.ops.push(StorageOp::RemountReadWrite(mp.to_path_buf()));
            Ok(())
        }
    }

    #[test]
    fn posix_and_iana_timezone_clock_conversion_matches_std_dst_southern_and_extremes() {
        // 2026-07-04 18:30:00 UTC -> CDT (UTC-5) = 13:30, EDT (UTC-4) = 14:30, PDT (UTC-7) = 11:30
        let summer_utc = (days_from_civil(2026, 7, 4).unwrap() * 86_400 + 18 * 3_600 + 30 * 60) as i64;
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

        // Winter + Tokyo
        let winter_utc = (days_from_civil(2026, 1, 15).unwrap() * 86_400 + 18 * 3_600 + 30 * 60) as i64;
        assert_eq!(
            local_hm_for_timezone(winter_utc, "CST6CDT,M3.2.0,M11.1.0"),
            Some((12, 30))
        );
        assert_eq!(
            local_hm_for_timezone(winter_utc, "Asia/Tokyo"),
            Some((3, 30))
        );

        // P1-3: Southern Hemisphere Jan 1 year-boundary DST crossing!
        // AEST-10AEDT,M10.1.0,M1.1.0/0:30:
        // At 2022-12-31 13:45 UTC: local AEDT (+11) is 2023-01-01 00:45 -> AFTER 00:30 DST end -> AEST (+10) = 23:45!
        let jan1_cross = (days_from_civil(2022, 12, 31).unwrap() * 86_400 + 13 * 3_600 + 45 * 60) as i64;
        assert_eq!(
            local_hm_for_timezone(jan1_cross, "AEST-10AEDT,M10.1.0,M1.1.0/0:30"),
            Some((23, 45))
        );
        // 20 minutes earlier (13:25 UTC -> AEDT 00:25 on Jan 1, BEFORE 00:30 end) -> still AEDT (+11) = 00:25!
        let jan1_before = (days_from_civil(2022, 12, 31).unwrap() * 86_400 + 13 * 3_600 + 25 * 60) as i64;
        assert_eq!(
            local_hm_for_timezone(jan1_before, "AEST-10AEDT,M10.1.0,M1.1.0/0:30"),
            Some((0, 25))
        );

        // P1-3: Pre-1970 leap year (1968-02-29 12:00 UTC) and extreme i64::MIN / i64::MAX must NEVER panic!
        let leap_1968 = (days_from_civil(1968, 2, 29).unwrap() * 86_400 + 12 * 3_600) as i64;
        assert_eq!(local_hm_for_timezone(leap_1968, "UTC"), Some((12, 0)));
        let _ = local_hm_for_timezone(i64::MIN, "CST6CDT,M3.2.0,M11.1.0");
        let _ = local_hm_for_timezone(i64::MAX, "CST6CDT,M3.2.0,M11.1.0");
        let _ = local_hm_for_timezone(i64::MIN, "UTC");
        let _ = local_hm_for_timezone(i64::MAX, "UTC");
    }

    #[test]
    fn p0_1_removable_only_start_is_non_blocking_even_when_sd_mount_stalls() {
        let mount = TempDir::new("p0-1-slow-sd");
        fs::create_dir_all(mount.path().join("greenlight-data")).unwrap();

        let state = Arc::new(Mutex::new(MockMountState {
            mounted: true,
            read_only: false,
            open_delay: Duration::from_millis(250),
            ..Default::default()
        }));
        let mp = mount.path().to_path_buf();
        let factory: PlatformFactory = {
            let st = Arc::clone(&state);
            let mp = mp.clone();
            Arc::new(move || {
                Box::new(StatefulMockPlatform {
                    mount_path: mp.clone(),
                    state: Arc::clone(&st),
                })
            })
        };

        let cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: vec![mp.clone()],
                    candidate_devices: Vec::new(),
                    auto_mount_target: mp,
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_millis(20),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: true,
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };

        // P0-1: start_with_factory MUST return in < 20 ms even when SD discovery takes 250 ms!
        let t0 = Instant::now();
        let rt = PersistRuntime::start_with_factory(cfg, factory);
        assert!(
            t0.elapsed() < Duration::from_millis(40),
            "RemovableOnly startup blocked caller for {:?}",
            t0.elapsed()
        );
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(rt.storage_mode().is_persistent());
    }

    #[test]
    fn p1_2_late_mount_preserves_persisted_settings_and_pairings_metadata_across_pre_mount_edits() {
        let mount = TempDir::new("p1-2-late-merge");
        let data_dir = mount.path().join("greenlight-data");
        fs::create_dir_all(&data_dir).unwrap();

        // Pre-populate GL_DATA with rich settings + accessory metadata & Wi-Fi PSK (controllers empty!)
        {
            let mut seed = PersistManager::open(
                PersistConfig::for_explicit_dir(&data_dir),
                Box::new(MockStoragePlatform::default()),
            );
            seed.update_settings(|s| {
                s.display.illumination_mode = IlluminationMode::Night;
                s.display.timezone = "America/New_York".into();
                s.display.time_format_24h = true;
                s.tuner.set_preset(0, TunerBand::Fm, 91_500, Some("KUSC".into()));
                s.audio.media_volume = 22;
            })
            .unwrap();
            seed.update_carplay_pairings(|reg| {
                reg.accessory_id = Some("AA:BB:CC:DD:EE:FF".into());
                reg.accessory_ltsk_hex = Some("11".repeat(32));
                reg.accessory_ltpk_hex = Some("22".repeat(32));
                reg.wifi_wpa2_passphrase = Some("PersistedPerCarPsk99".into());
                Ok(())
            })
            .unwrap();
        }

        // Start unmounted (simulating T=0 before USB sda4 enumerates)
        let state = Arc::new(Mutex::new(MockMountState {
            mounted: false,
            read_only: false,
            ..Default::default()
        }));
        let mp = mount.path().to_path_buf();
        let psk_out = mount.path().join("run-wifi-psk");
        let factory: PlatformFactory = {
            let st = Arc::clone(&state);
            let mp = mp.clone();
            Arc::new(move || {
                Box::new(StatefulMockPlatform {
                    mount_path: mp.clone(),
                    state: Arc::clone(&st),
                })
            })
        };

        let cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: vec![mp.clone()],
                    candidate_devices: Vec::new(),
                    auto_mount_target: mp,
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_millis(30),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: Some(psk_out.clone()),
            enable_late_mount_probe: true,
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };

        let rt = PersistRuntime::start_with_factory(cfg, factory);
        // Wait for initial InMemory open to complete
        for _ in 0..50 {
            if !rt.shared.lock().unwrap().initial_open_pending {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        // P1-1: MUST NOT have written an ephemeral wifi-psk file while InMemory!
        assert!(!psk_out.exists(), "ephemeral PSK must not be written while InMemory");

        // User makes ONE pre-mount volume tweak before sda4 enumerates
        rt.mutate_settings_debounced(|s| {
            s.audio.media_volume = 35;
        });

        // Now USB sda4 mounts at /mnt/data!
        state.lock().unwrap().mounted = true;

        // Wait for ProbeLateMount to attach & hydrate
        let mut hydrated = None;
        for _ in 0..80 {
            if let Some(h) = rt.take_late_hydrated_settings() {
                hydrated = Some(h);
                break;
            }
            thread::sleep(Duration::from_millis(25));
        }
        let merged = hydrated.expect("late mount should publish merged settings");
        // Untouched persisted settings from GL_DATA MUST survive intact, PLUS the 1 pre-mount volume edit!
        assert_eq!(merged.display.illumination_mode, IlluminationMode::Night);
        assert_eq!(merged.display.timezone, "America/New_York");
        assert!(merged.display.time_format_24h);
        assert_eq!(merged.tuner.preset(0).map(|p| p.freq_khz), Some(91_500));
        assert_eq!(merged.audio.media_volume, 35);

        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        // Full pairing metadata & persisted Wi-Fi PSK survived even with empty controllers!
        let p = rt.pairings_snapshot();
        assert_eq!(p.accessory_id.as_deref(), Some("AA:BB:CC:DD:EE:FF"));
        assert_eq!(p.wifi_wpa2_passphrase.as_deref(), Some("PersistedPerCarPsk99"));
        assert_eq!(fs::read_to_string(&psk_out).unwrap(), "PersistedPerCarPsk99");
    }

    #[test]
    fn p0_2_and_p0_3_ebusy_retry_and_off_on_off_on_bounce_never_strands_mount_ro() {
        let mount = TempDir::new("p0-2-3-bounce");
        let data_dir = mount.path().join("greenlight-data");
        fs::create_dir_all(&data_dir).unwrap();

        let state = Arc::new(Mutex::new(MockMountState {
            mounted: true,
            read_only: false,
            sync_delay: Duration::from_millis(20),
            fail_first_remount_ro_ebusy: true, // P0-2: simulate EBUSY from open FD on first remount_ro!
            ..Default::default()
        }));
        let mp = mount.path().to_path_buf();
        let factory: PlatformFactory = {
            let st = Arc::clone(&state);
            let mp = mp.clone();
            Arc::new(move || {
                Box::new(StatefulMockPlatform {
                    mount_path: mp.clone(),
                    state: Arc::clone(&st),
                })
            })
        };

        let cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: vec![mp.clone()],
                    candidate_devices: Vec::new(),
                    auto_mount_target: mp,
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_secs(10),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: false,
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };
        let rt = PersistRuntime::start_with_factory(cfg.clone(), Arc::clone(&factory));
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(rt.storage_mode().is_persistent());

        // 1. P0-2: ACC OFF #1 hits EBUSY on first remount_ro -> worker retries automatically and reaches RO!
        rt.mutate_settings_debounced(|s| s.audio.media_volume = 41);
        assert!(rt.trigger_acc_off_quiesce());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(
            state.lock().unwrap().read_only,
            "P0-2: worker must retry EBUSY remount_ro so GL_DATA finishes RO before 0.41 s cut!"
        );

        // 2. P0-3: Rapid OFF -> ON -> OFF -> ON bounce MUST NEVER strand mount RO!
        assert!(rt.trigger_acc_on_resume());
        assert!(rt.trigger_acc_off_quiesce());
        assert!(rt.trigger_acc_on_resume());
        rt.mutate_settings_immediate(|s| s.audio.media_volume = 46);
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

        assert!(
            !state.lock().unwrap().read_only,
            "P0-3: mount must be cleanly back RW after OFF->ON->OFF->ON bounce!"
        );
        let (_, _, resume_err) = rt.telemetry_counts();
        assert!(resume_err.is_none());

        // Reopen and verify post-bounce mutation persisted cleanly!
        drop(rt);
        let rt2 = PersistRuntime::start_with_factory(cfg, factory);
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        assert_eq!(rt2.settings_snapshot().audio.media_volume, 46);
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

        let psk_1 = fs::read_to_string(&psk_file).expect("wifi-psk file written");
        assert_ne!(psk_1, "greenlight2026");
        assert!(psk_1.len() >= 16);

        rt.mutate_settings_immediate(|s| {
            s.display.illumination_mode = IlluminationMode::Night;
            s.display.time_format_24h = true;
            s.display.timezone = "America/New_York".into();
        });
        for v in 20..=32u8 {
            rt.mutate_settings_debounced(|s| {
                s.audio.media_volume = v;
            });
        }
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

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

        assert!(rt.remove_carplay_pairing("iphone-17"));
        rt.on_bluetooth_bond_change(0);
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        drop(rt);

        let rt2 = PersistRuntime::start_native(cfg);
        let s2 = rt2.settings_snapshot();
        assert_eq!(s2.display.illumination_mode, IlluminationMode::Night);
        assert!(s2.display.time_format_24h);
        assert_eq!(s2.display.timezone, "America/New_York");
        assert_eq!(s2.audio.media_volume, 32);

        let p2 = rt2.pairings_snapshot();
        assert!(p2.controllers.is_empty());
        assert_eq!(p2.wifi_wpa2_passphrase.as_deref(), Some(psk_1.as_str()));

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
    fn p2_1_unpair_right_before_acc_off_clears_vault_inside_quiesce_window() {
        let dir = TempDir::new("p2-1-clear-on-quiesce");
        let cp_rt = TempDir::new("p2-1-cp-rt");
        fs::write(cp_rt.path().join("hap.key"), b"SENSITIVE-HAP-KEY").unwrap();

        let mut cfg = PersistRuntimeConfig::for_explicit_dir(dir.path());
        cfg.persist = cfg
            .persist
            .with_vault(VaultBinding::carplay_homekit(cp_rt.path()));
        let rt = PersistRuntime::start_native(cfg.clone());
        rt.record_carplay_pairing(PairedController {
            controller_id: "phone-1".into(),
            ltpk_hex: "dd".repeat(32),
            device_name: Some("iPhone".into()),
            bt_mac: None,
            is_admin: true,
            paired_epoch_s: 1_765_000_000,
            last_seen_epoch_s: 1_765_000_000,
        })
        .unwrap();
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

        // Unpair last device and IMMEDIATELY drop ACC before worker processes ClearVault!
        let _ = fs::remove_file(cp_rt.path().join("hap.key"));
        assert!(rt.remove_carplay_pairing("phone-1"));
        assert!(rt.trigger_acc_off_quiesce());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        drop(rt);

        // Next boot restore MUST NOT resurrect SENSITIVE-HAP-KEY!
        let fresh_cp = TempDir::new("p2-1-fresh-cp");
        let ro_cfg = PersistConfig::for_explicit_dir_read_only(dir.path())
            .with_vault(VaultBinding::carplay_homekit(fresh_cp.path()));
        let ro_mgr = PersistManager::open(ro_cfg, native_storage_platform());
        let _ = ro_mgr.restore_all_vaults().unwrap();
        assert!(
            !fresh_cp.path().join("hap.key").exists(),
            "P2-1: unpairing right before ACC-OFF must clear persisted vault so keys never resurrect"
        );
    }

    #[test]
    fn acc_off_quiesce_is_non_blocking_flushes_debounced_writes_and_acc_on_resumes_rw() {
        let mount = TempDir::new("mock-mnt-data");
        let data_dir = mount.path().join("greenlight-data");
        fs::create_dir_all(&data_dir).unwrap();

        let state = Arc::new(Mutex::new(MockMountState {
            mounted: true,
            read_only: false,
            sync_delay: Duration::from_millis(25),
            ..Default::default()
        }));
        let mp = mount.path().to_path_buf();
        let factory: PlatformFactory = {
            let st = Arc::clone(&state);
            let mp = mp.clone();
            Arc::new(move || {
                Box::new(StatefulMockPlatform {
                    mount_path: mp.clone(),
                    state: Arc::clone(&st),
                })
            })
        };

        let mut cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: vec![mp.clone()],
                    candidate_devices: Vec::new(),
                    auto_mount_target: mp,
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_secs(10),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: false,
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };
        let rt = PersistRuntime::start_with_factory(cfg.clone(), Arc::clone(&factory));
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(rt.storage_mode().is_persistent());

        rt.mutate_settings_debounced(|s| {
            s.audio.media_volume = 41;
        });

        let t0 = Instant::now();
        assert!(rt.trigger_acc_off_quiesce());
        assert!(
            t0.elapsed() < Duration::from_millis(20),
            "trigger_acc_off_quiesce blocked caller for {:?}",
            t0.elapsed()
        );
        assert!(!rt.trigger_acc_off_quiesce());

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

        rt.mutate_settings_immediate(|s| {
            s.audio.media_volume = 45;
        });

        assert!(rt.trigger_acc_on_resume());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        let (_, resumes, err) = rt.telemetry_counts();
        assert_eq!(resumes, 1);
        assert!(err.is_none());

        let ops = state.lock().unwrap().ops.clone();
        assert!(ops.iter().any(|op| matches!(op, StorageOp::SyncFilesystem(_))));
        assert!(ops.iter().any(|op| matches!(op, StorageOp::RemountReadOnly(_))));
        assert!(ops.iter().any(|op| matches!(op, StorageOp::RemountReadWrite(_))));

        drop(rt);
        cfg.debounce = Duration::from_millis(20);
        let rt2 = PersistRuntime::start_with_factory(cfg, factory);
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        assert_eq!(rt2.settings_snapshot().audio.media_volume, 45);
    }

    #[test]
    fn p0_3_cancel_remount_flag_skips_late_remount_ro() {
        let flag = Arc::new(AtomicBool::new(true));
        let dir = TempDir::new("p0-3-cancel");
        let rep = PersistManager::quiesce_mounted_only_with_pending(
            PersistConfig::for_explicit_dir(dir.path()),
            Box::new(MockStoragePlatform::default()),
            Instant::now(),
            DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            PendingQuiesceState {
                cancel_remount: Some(flag),
                ..Default::default()
            },
        );
        assert!(!rep.remounted_read_only);
    }

    #[test]
    fn p0_2_cmu_persist_config_disables_auto_mount_and_keeps_late_mount_probe() {
        let cfg = PersistRuntimeConfig::for_cmu_from_env();
        assert!(
            !cfg.persist.discovery.allow_auto_mount,
            "greenlightd --cmu must never race /init by auto-mounting onto /mnt/data"
        );
        assert!(
            cfg.enable_late_mount_probe,
            "greenlightd --cmu must still attach once /init mounts GL_DATA at /mnt/data"
        );
        assert!(
            !cfg.persist
                .discovery
                .candidate_mounts
                .iter()
                .any(|p| p == Path::new("/mnt/usb")),
            "persistence must never treat /mnt/usb music sticks as GL_DATA"
        );
        assert_eq!(
            cfg.boot1_target,
            Some((
                PathBuf::from(DEFAULT_BOOT1_DEVICE),
                Boot1Policy::HardwareBoot1Only
            )),
            "production CMU config must bind Zero-SD fallback strictly to HardwareBoot1Only"
        );
    }

    #[test]
    fn phase2b_zero_sd_boot1_persists_settings_pairings_psk_shaders_and_acc_off_quiesce() {
        let dir = TempDir::new("p2b-boot1-zero-sd");
        let boot1_img = dir.path().join("mmcblk0boot1.img");
        fs::write(&boot1_img, vec![0xFFu8; 512 * 1024]).unwrap(); // 512 KiB minimum dynamic size!
        // Seed first-boot USB notice flag in GLC1 so we verify off-lock single-writer clear!
        {
            let b1_seed = Boot1Store::open(&boot1_img, Boot1Policy::ExplicitImageFile).unwrap();
            b1_seed.save_control_flags(GLC1_FLAG_FIRST_BOOT_USB_NOTICE).unwrap();
            assert!(b1_seed.load_control().unwrap().block.first_boot_usb_notice_pending());
        }
        let psk_out = dir.path().join("run-wifi-psk");
        let shader_dir = dir.path().join("mesa-shaders");
        fs::create_dir_all(shader_dir.join("ab")).unwrap();
        fs::write(shader_dir.join("ab/shader0.bin"), b"GC2000_SHADER_BIN_V1").unwrap();

        let cfg = PersistRuntimeConfig::for_boot1_image(
            &boot1_img,
            Some(psk_out.clone()),
            Some(shader_dir.clone()),
        );
        let factory: PlatformFactory = Arc::new(|| Box::new(MockStoragePlatform::default()));
        let rt = PersistRuntime::start_with_factory(cfg.clone(), Arc::clone(&factory));
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(rt.is_boot1_active());
        assert!(!rt.is_sd_data_persistent());
        assert_eq!(rt.storage_display_label(), "Internal · Persistent");

        // Off-lock single-writer clear of GLC1_FLAG_FIRST_BOOT_USB_NOTICE on gl-persist-worker!
        rt.request_clear_first_boot_usb_notice();
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        {
            let b1_chk = Boot1Store::open(&boot1_img, Boot1Policy::ExplicitImageFile).unwrap();
            assert!(!b1_chk.load_control().unwrap().block.first_boot_usb_notice_pending());
        }

        // Per-car CSPRNG Wi-Fi PSK generated & written 0600 on Zero-SD boot1!
        let generated_psk = fs::read_to_string(&psk_out).unwrap();
        assert!(validate_wpa2_passphrase(&generated_psk).is_ok());

        // Mutate settings + pairings + flush shaders via lifecycle barrier!
        rt.mutate_settings_immediate(|s| {
            s.display.timezone = "America/Chicago".to_string();
            s.audio.media_volume = 33;
        });
        rt.record_carplay_pairing(PairedController {
            controller_id: "AA:BB:CC:DD:EE:01".to_string(),
            ltpk_hex: "aa".repeat(32),
            device_name: Some("Driver iPhone".to_string()),
            bt_mac: None,
            is_admin: true,
            paired_epoch_s: 1_700_000_000,
            last_seen_epoch_s: 1_700_000_000,
        })
        .unwrap();
        assert!(rt.flush_for_lifecycle_transition(Duration::from_secs(2)));

        // Debounced mutation flushed atomically by ACC-OFF quiesce on Zero-SD boot1!
        rt.mutate_settings_debounced(|s| {
            s.audio.media_volume = 44;
        });
        assert!(rt.trigger_acc_off_quiesce());
        let deadline = Instant::now() + Duration::from_secs(2);
        let rep = loop {
            if let Some(r) = rt.poll_quiesce_report() {
                break r;
            }
            assert!(Instant::now() < deadline, "boot1 ACC-OFF quiesce timed out");
            thread::sleep(Duration::from_millis(5));
        };
        assert!(rep.within_power_cut_window);
        assert!(rep.storage_was_persistent);
        assert!(rep.flushed_settings);
        assert!(rep.filesystem_synced);
        drop(rt);

        // Cold reboot onto a fresh PersistRuntime using the SAME 512 KiB boot1 image:
        // settings, pairing, Wi-Fi PSK, and GLM1 Mesa shader cache all survive 100%!
        let rt2 = PersistRuntime::start_with_factory(cfg, factory);
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        assert!(rt2.is_boot1_active());
        let s2 = rt2.settings_snapshot();
        assert_eq!(s2.display.timezone, "America/Chicago");
        assert_eq!(s2.audio.media_volume, 44);
        let p2 = rt2.pairings_snapshot();
        assert_eq!(p2.controllers.len(), 1);
        assert_eq!(p2.controllers[0].device_name.as_deref(), Some("Driver iPhone"));
        assert_eq!(p2.wifi_wpa2_passphrase.as_deref(), Some(generated_psk.as_str()));

        let restored_shaders = dir.path().join("restored-shaders");
        let b1 = Boot1Store::open(&boot1_img, Boot1Policy::ExplicitImageFile).unwrap();
        let out = b1
            .restore_shader_cache(&restored_shaders, DEFAULT_MESA_BUILD_ID)
            .unwrap();
        assert!(matches!(
            out,
            greenlight_persist::ShaderCacheOutcome::Restored { file_count: 1, .. }
        ));
        assert_eq!(
            fs::read(restored_shaders.join("ab/shader0.bin")).unwrap(),
            b"GC2000_SHADER_BIN_V1"
        );
    }

    #[test]
    fn drive5_remove_carplay_pairing_by_bt_mac_or_name_persists_across_reboot() {
        let dir = TempDir::new("drive5-forget-vault");
        let cfg = PersistRuntimeConfig {
            persist: PersistConfig::for_explicit_dir(dir.path()),
            debounce: Duration::from_millis(20),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: false,
            boot1_target: None,
            live_usb_dev_file: None,
            live_usb_mount_point: PathBuf::from(DEFAULT_LIVE_USB_MOUNT),
            live_usb_lock_file: PathBuf::from(DEFAULT_USB_FAT32_LOCK_FILE),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };

        let rt = PersistRuntime::start_native(cfg.clone());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        rt.record_carplay_pairing(PairedController {
            controller_id: "phone-1".into(),
            ltpk_hex: "11".repeat(32),
            device_name: Some("Alex's iPhone".into()),
            bt_mac: Some("AA:BB:CC:DD:EE:01".into()),
            is_admin: true,
            paired_epoch_s: 1_765_000_000,
            last_seen_epoch_s: 1_765_000_000,
        })
        .unwrap();
        rt.record_carplay_pairing(PairedController {
            controller_id: "phone-2".into(),
            ltpk_hex: "22".repeat(32),
            device_name: Some("Sarah's iPhone".into()),
            bt_mac: None,
            is_admin: true,
            paired_epoch_s: 1_765_000_001,
            last_seen_epoch_s: 1_765_000_001,
        })
        .unwrap();
        assert!(rt.wait_until_synced(Duration::from_secs(2)));

        // Remove phone-1 by case-insensitive bt_mac; phone-2 stays intact across reopen!
        assert_eq!(
            rt.remove_carplay_pairing_by_bt_mac_or_name("aa:bb:cc:dd:ee:01", "Ignored"),
            1
        );
        rt.on_bluetooth_bond_change(1);
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        drop(rt);

        let rt2 = PersistRuntime::start_native(cfg.clone());
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        let p2 = rt2.pairings_snapshot();
        assert_eq!(p2.controllers.len(), 1);
        assert_eq!(p2.controllers[0].controller_id, "phone-2");

        // Remove phone-2 by name fallback when bt_mac is None + clear Bluez vault on 0 remaining!
        assert_eq!(
            rt2.remove_carplay_pairing_by_bt_mac_or_name("AA:BB:CC:DD:EE:99", "Sarah's iPhone"),
            1
        );
        rt2.on_bluetooth_bond_change(0);
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        drop(rt2);

        let rt3 = PersistRuntime::start_native(cfg);
        assert!(rt3.wait_until_synced(Duration::from_secs(2)));
        assert!(rt3.pairings_snapshot().controllers.is_empty());
    }

    #[test]
    fn drive8_live_usb_first_boot_psk_pair_reboot_restore_and_forget_stays_forgotten() {
        let dir = TempDir::new("drive8-liveusb-e2e");
        let usb = dir.path().join("usb-fat32");
        let lock = dir.path().join("usb-fat32.lock");
        let psk_out = dir.path().join("run/wifi-psk");
        let bz_rt1 = dir.path().join("bluez-rt1");
        let cp_rt1 = dir.path().join("carplay-rt1");
        fs::create_dir_all(&usb).unwrap();
        fs::write(usb.join("cmu-boot.toml"), b"active_slot = \"a\"\n").unwrap();
        fs::write(usb.join("greenlight-boot"), b"\x7fELFmock").unwrap();
        fs::write(usb.join("TRACK01.MP3"), b"KEEP-USER-MEDIA-UNTOUCHED").unwrap();

        fs::create_dir_all(bz_rt1.join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66")).unwrap();
        fs::write(
            bz_rt1.join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66/info"),
            b"[LinkKey]\nKey=AABBCCDDEEFF00112233445566778899\n",
        )
        .unwrap();
        fs::create_dir_all(&cp_rt1).unwrap();
        fs::write(cp_rt1.join("homekit.bin"), b"HOMEKIT-SECRET-LTPK").unwrap();

        let cfg = PersistRuntimeConfig::for_live_usb_dir(
            &usb,
            &lock,
            Some(psk_out.clone()),
            vec![
                VaultBinding::bluez(&bz_rt1),
                VaultBinding::carplay_homekit(&cp_rt1),
            ],
        );
        let factory: PlatformFactory = Arc::new(|| Box::new(MockStoragePlatform::default()));
        let rt = PersistRuntime::start_with_factory(cfg.clone(), Arc::clone(&factory));
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(rt.is_live_usb_active());
        assert!(!rt.is_sd_data_persistent());
        assert!(!rt.is_boot1_active());
        assert_eq!(rt.storage_display_label(), "Live USB · Persistent");

        // First boot generated & persisted per-car CSPRNG Wi-Fi PSK + GLV1 vault cache!
        let psk = fs::read_to_string(&psk_out).expect("wifi-psk written 0600");
        assert!(validate_wpa2_passphrase(&psk).is_ok());
        assert!(usb.join("greenlight-data/wifi_psk").is_file());
        assert!(usb.join("greenlight-vault.bin").is_file());

        // Pair iPhone + tweak settings
        rt.mutate_settings_immediate(|s| {
            s.display.timezone = "America/Chicago".to_string();
            s.audio.media_volume = 36;
            s.tuner.set_preset(0, TunerBand::Fm, 91_500, Some("WBEZ".into()));
        });
        rt.record_carplay_pairing(PairedController {
            controller_id: "iphone-17-drive8".to_string(),
            ltpk_hex: "cc".repeat(32),
            device_name: Some("Alex iPhone".to_string()),
            bt_mac: Some("11:22:33:44:55:66".to_string()),
            is_admin: true,
            paired_epoch_s: 1_765_000_000,
            last_seen_epoch_s: 1_765_000_123,
        })
        .unwrap();
        rt.on_bluetooth_bond_change(1);
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        drop(rt);

        // Simulated Reboot #2: fresh empty runtime dirs -> restore RO + new PersistRuntime!
        let bz_rt2 = dir.path().join("bluez-rt2");
        let cp_rt2 = dir.path().join("carplay-rt2");
        let psk_out2 = dir.path().join("run2/wifi-psk");
        let tz_out2 = dir.path().join("run2/timezone");
        let mac_out2 = dir.path().join("run2/last-bt-mac");
        let store = LiveUsbStore::open(&usb, &usb, &lock, LiveUsbPolicy::ExplicitRootDir).unwrap();
        let mut mock = MockStoragePlatform::default();
        let rep2 = store
            .restore_runtime_ro(
                &mut mock,
                &[
                    VaultBinding::bluez(&bz_rt2),
                    VaultBinding::carplay_homekit(&cp_rt2),
                ],
                Some(&psk_out2),
                Some(&tz_out2),
                Some(&mac_out2),
                None,
            )
            .unwrap();
        assert!(rep2.wifi_psk_restored);
        assert_eq!(fs::read_to_string(&psk_out2).unwrap(), psk);
        assert_eq!(fs::read_to_string(&tz_out2).unwrap().trim(), "America/Chicago");
        assert_eq!(
            fs::read_to_string(&mac_out2).unwrap().trim(),
            "11:22:33:44:55:66"
        );
        assert_eq!(
            fs::read(cp_rt2.join("homekit.bin")).unwrap(),
            b"HOMEKIT-SECRET-LTPK"
        );
        assert!(
            bz_rt2
                .join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66/info")
                .is_file()
        );

        let cfg2 = PersistRuntimeConfig::for_live_usb_dir(
            &usb,
            &lock,
            Some(psk_out2.clone()),
            vec![
                VaultBinding::bluez(&bz_rt2),
                VaultBinding::carplay_homekit(&cp_rt2),
            ],
        );
        let rt2 = PersistRuntime::start_with_factory(cfg2, Arc::clone(&factory));
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        assert!(rt2.is_live_usb_active());
        assert_eq!(rt2.settings_snapshot().audio.media_volume, 36);
        assert_eq!(rt2.settings_snapshot().display.timezone, "America/Chicago");
        assert_eq!(rt2.pairings_snapshot().controllers.len(), 1);
        assert_eq!(
            rt2.pairings_snapshot().wifi_wpa2_passphrase.as_deref(),
            Some(psk.as_str())
        );

        // User clicks "Clear All Pairings" -> shrinks greenlight-vault.bin & clears both vaults!
        rt2.clear_all_carplay_pairings();
        rt2.on_bluetooth_bond_change(0);
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        drop(rt2);

        // Simulated Reboot #3: forgotten iPhone MUST stay forgotten while Wi-Fi PSK + settings survive!
        let bz_rt3 = dir.path().join("bluez-rt3");
        let cp_rt3 = dir.path().join("carplay-rt3");
        let psk_out3 = dir.path().join("run3/wifi-psk");
        let mac_out3 = dir.path().join("run3/last-bt-mac");
        let rep3 = store
            .restore_runtime_ro(
                &mut mock,
                &[
                    VaultBinding::bluez(&bz_rt3),
                    VaultBinding::carplay_homekit(&cp_rt3),
                ],
                Some(&psk_out3),
                None,
                Some(&mac_out3),
                None,
            )
            .unwrap();
        assert!(rep3.wifi_psk_restored);
        assert_eq!(fs::read_to_string(&psk_out3).unwrap(), psk);
        assert!(!mac_out3.exists());
        assert!(!cp_rt3.join("homekit.bin").exists());
        assert!(
            !bz_rt3
                .join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66/info")
                .exists()
        );
        // Boot markers & user media files remained 100% untouched!
        assert_eq!(
            fs::read(usb.join("TRACK01.MP3")).unwrap(),
            b"KEEP-USER-MEDIA-UNTOUCHED"
        );
        assert_eq!(
            fs::read(usb.join("cmu-boot.toml")).unwrap(),
            b"active_slot = \"a\"\n"
        );
    }

    #[test]
    fn drive8_live_usb_late_devfile_merges_pre_mount_edits_unmounts_every_burst_and_quiesces() {
        let dir = TempDir::new("drive8-liveusb-late");
        let mnt = dir.path().join("mnt-liveusb");
        let dev_file = dir.path().join("run/live-usb-dev");
        let lock = dir.path().join("run/usb-fat32.lock");
        fs::create_dir_all(&mnt).unwrap();
        fs::create_dir_all(dev_file.parent().unwrap()).unwrap();
        fs::write(mnt.join("cmu-boot.toml"), b"active_slot = \"a\"\n").unwrap();
        fs::write(mnt.join("greenlight-boot"), b"\x7fELFmock").unwrap();

        let state = Arc::new(Mutex::new(MockMountState::default()));
        struct LiveUsbMockPlatform {
            state: Arc<Mutex<MockMountState>>,
        }
        impl StoragePlatform for LiveUsbMockPlatform {
            fn read_proc_mounts(&self) -> std::io::Result<String> {
                Ok(String::new())
            }
            fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
                if base_dev == "sda" {
                    SysBlockInfo {
                        removable: Some(true),
                        sysfs_target: Some(
                            "/sys/devices/soc0/soc/2100000.bus/2184200.usb/ci_hdrc.1/usb1/1-1/block/sda"
                                .to_string(),
                        ),
                        device_type: None,
                    }
                } else {
                    SysBlockInfo::default()
                }
            }
            fn device_exists(&self, dev_path: &Path) -> bool {
                dev_path == Path::new("/dev/sda1")
            }
            fn verify_mount_boundary(&self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn mount_removable(
                &mut self,
                d: &Path,
                mp: &Path,
                fs: &str,
            ) -> Result<(), StorageError> {
                let mut st = self.state.lock().unwrap();
                st.mounted = true;
                st.read_only = false;
                st.ops.push(StorageOp::MountRemovable {
                    dev: d.to_path_buf(),
                    mount_point: mp.to_path_buf(),
                    fstype: fs.to_string(),
                });
                Ok(())
            }
            fn mount_removable_ro(
                &mut self,
                d: &Path,
                mp: &Path,
                fs: &str,
            ) -> Result<(), StorageError> {
                let mut st = self.state.lock().unwrap();
                st.mounted = true;
                st.read_only = true;
                st.ops.push(StorageOp::MountRemovableRo {
                    dev: d.to_path_buf(),
                    mount_point: mp.to_path_buf(),
                    fstype: fs.to_string(),
                });
                Ok(())
            }
            fn umount(&mut self, mp: &Path) -> Result<(), StorageError> {
                let mut st = self.state.lock().unwrap();
                st.mounted = false;
                st.ops.push(StorageOp::Umount(mp.to_path_buf()));
                Ok(())
            }
            fn sync_filesystem(&mut self, dir: &Path) -> Result<(), StorageError> {
                self.state
                    .lock()
                    .unwrap()
                    .ops
                    .push(StorageOp::SyncFilesystem(dir.to_path_buf()));
                Ok(())
            }
            fn remount_read_only(&mut self, mp: &Path) -> Result<(), StorageError> {
                let mut st = self.state.lock().unwrap();
                st.read_only = true;
                st.ops.push(StorageOp::RemountReadOnly(mp.to_path_buf()));
                Ok(())
            }
            fn remount_read_write(&mut self, mp: &Path) -> Result<(), StorageError> {
                let mut st = self.state.lock().unwrap();
                st.read_only = false;
                st.ops.push(StorageOp::RemountReadWrite(mp.to_path_buf()));
                Ok(())
            }
        }

        let factory: PlatformFactory = {
            let st = Arc::clone(&state);
            Arc::new(move || {
                Box::new(LiveUsbMockPlatform {
                    state: Arc::clone(&st),
                })
            })
        };

        let cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: Vec::new(),
                    candidate_devices: Vec::new(),
                    auto_mount_target: PathBuf::new(),
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_secs(10),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: true,
            boot1_target: None,
            live_usb_dev_file: Some(dev_file.clone()),
            live_usb_mount_point: mnt.clone(),
            live_usb_lock_file: lock.clone(),
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };

        let rt = PersistRuntime::start_with_factory(cfg, factory);
        for _ in 0..50 {
            if !rt.shared.lock().unwrap().initial_open_pending {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(rt.storage_display_label(), "Temporary · RAM Only");

        // User makes a pre-mount edit BEFORE /init publishes /run/greenlight/live-usb-dev!
        rt.mutate_settings_debounced(|s| s.audio.media_volume = 29);

        // /init finishes USB enumeration and writes /run/greenlight/live-usb-dev
        fs::write(&dev_file, b"/dev/sda1\n").unwrap();

        let attach_deadline = Instant::now() + Duration::from_secs(3);
        while !rt.is_live_usb_active() {
            assert!(
                Instant::now() < attach_deadline,
                "ProbeLateMount did not attach LiveUsbStore after live-usb-dev appeared"
            );
            thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(rt.storage_display_label(), "Live USB · Persistent");
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(
            !state.lock().unwrap().mounted,
            "FAT32 Live-USB MUST be unmounted immediately after burst commit!"
        );

        // Make a debounced edit and drop ACC -> ACC-OFF quiesce flushes in ONE burst and unmounts!
        rt.mutate_settings_debounced(|s| s.audio.media_volume = 42);
        assert!(rt.trigger_acc_off_quiesce());
        let q_deadline = Instant::now() + Duration::from_secs(2);
        let rep = loop {
            if let Some(r) = rt.poll_quiesce_report() {
                break r;
            }
            assert!(Instant::now() < q_deadline, "Live-USB ACC-OFF quiesce timed out");
            thread::sleep(Duration::from_millis(5));
        };
        assert!(rep.within_power_cut_window);
        assert!(rep.storage_was_persistent);
        assert!(rep.flushed_settings);
        assert!(rep.filesystem_synced);
        assert!(rep.remounted_read_only);
        assert!(
            !state.lock().unwrap().mounted,
            "FAT32 Live-USB MUST remain unmounted after ACC-OFF quiesce!"
        );
        let ops = state.lock().unwrap().ops.clone();
        let mounts = ops
            .iter()
            .filter(|o| {
                matches!(
                    o,
                    StorageOp::MountRemovable { .. } | StorageOp::MountRemovableRo { .. }
                )
            })
            .count();
        let umounts = ops.iter().filter(|o| matches!(o, StorageOp::Umount(_))).count();
        assert!(mounts >= 2);
        assert_eq!(mounts, umounts, "every mount must pair 1:1 with umount");
    }

    #[test]
    fn drive8_live_usb_burst_error_applies_backoff_without_spinning() {
        use std::sync::atomic::AtomicUsize;

        let dir = TempDir::new("drive8-liveusb-backoff");
        let mnt = dir.path().join("mnt-liveusb");
        let dev_file = dir.path().join("run/live-usb-dev");
        let lock = dir.path().join("run/usb-fat32.lock");
        let psk_out = dir.path().join("run/wifi-psk");
        fs::create_dir_all(&mnt).unwrap();
        fs::create_dir_all(dev_file.parent().unwrap()).unwrap();
        fs::write(mnt.join("cmu-boot.toml"), b"active_slot = \"a\"\n").unwrap();
        fs::write(mnt.join("greenlight-boot"), b"\x7fELFmock").unwrap();
        fs::write(&dev_file, b"/dev/sda1\n").unwrap();

        let fail_rw = Arc::new(AtomicBool::new(true));
        let rw_attempts = Arc::new(AtomicUsize::new(0));

        struct FailingRwUsbPlatform {
            fail_rw: Arc<AtomicBool>,
            rw_attempts: Arc<AtomicUsize>,
        }
        impl StoragePlatform for FailingRwUsbPlatform {
            fn read_proc_mounts(&self) -> std::io::Result<String> {
                Ok(String::new())
            }
            fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
                if base_dev == "sda" {
                    SysBlockInfo {
                        removable: Some(true),
                        sysfs_target: Some(
                            "/sys/devices/soc0/soc/2100000.bus/2184200.usb/ci_hdrc.1/usb1/1-1/block/sda"
                                .to_string(),
                        ),
                        device_type: None,
                    }
                } else {
                    SysBlockInfo::default()
                }
            }
            fn device_exists(&self, dev_path: &Path) -> bool {
                dev_path == Path::new("/dev/sda1")
            }
            fn verify_mount_boundary(&self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn mount_removable(
                &mut self,
                _d: &Path,
                _mp: &Path,
                _fs: &str,
            ) -> Result<(), StorageError> {
                self.rw_attempts.fetch_add(1, Ordering::SeqCst);
                if self.fail_rw.load(Ordering::SeqCst) {
                    return Err(StorageError::MountFailed("simulated USB unplug / EROFS".into()));
                }
                Ok(())
            }
            fn mount_removable_ro(
                &mut self,
                _d: &Path,
                _mp: &Path,
                _fs: &str,
            ) -> Result<(), StorageError> {
                Ok(())
            }
            fn umount(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn sync_filesystem(&mut self, _dir: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn remount_read_only(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn remount_read_write(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
        }

        let factory: PlatformFactory = {
            let f = Arc::clone(&fail_rw);
            let a = Arc::clone(&rw_attempts);
            Arc::new(move || {
                Box::new(FailingRwUsbPlatform {
                    fail_rw: Arc::clone(&f),
                    rw_attempts: Arc::clone(&a),
                })
            })
        };

        let cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: Vec::new(),
                    candidate_devices: Vec::new(),
                    auto_mount_target: PathBuf::new(),
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_millis(20),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: Some(psk_out.clone()),
            enable_late_mount_probe: false,
            boot1_target: None,
            live_usb_dev_file: Some(dev_file),
            live_usb_mount_point: mnt.clone(),
            live_usb_lock_file: lock,
            live_usb_explicit_root: None,
            shader_cache_dir: None,
            mesa_build_id: DEFAULT_MESA_BUILD_ID.to_string(),
        };

        let rt = PersistRuntime::start_with_factory(cfg, factory);
        let attach_deadline = Instant::now() + Duration::from_secs(2);
        while !rt.is_live_usb_active() {
            assert!(Instant::now() < attach_deadline, "Live-USB failed to attach RO");
            thread::sleep(Duration::from_millis(5));
        }

        // Queue vaults_to_clear alongside ensure_wifi_psk_pending while RW mounts fail immediately!
        rt.clear_all_carplay_pairings();
        rt.on_bluetooth_bond_change(0);

        // Wait 180 ms: with proper 5s backoff (and NO fallthrough to SD/boot1!), RW attempts
        // MUST stay bounded to 1-2 (never spinning hundreds/thousands of times!).
        thread::sleep(Duration::from_millis(180));
        let attempts_under_fault = rw_attempts.load(Ordering::SeqCst);
        assert!(
            (1..=2).contains(&attempts_under_fault),
            "P1-1: LiveUsbBurst spun under persistent MountFailed: {attempts_under_fault} attempts in 180 ms"
        );
        // Pending vaults_to_clear and ensure_wifi_psk_pending must still be preserved!
        {
            let g = rt.shared.lock().unwrap();
            assert!(g.live_usb_retry_at.is_some());
            assert!(g.ensure_wifi_psk_pending);
            assert!(g.vaults_to_clear.contains(&VaultKind::CarPlayHomeKit));
            assert!(g.vaults_to_clear.contains(&VaultKind::Bluez));
        }

        // USB becomes writable again + resume clears backoff -> flushes cleanly!
        fail_rw.store(false, Ordering::SeqCst);
        assert!(rt.trigger_acc_off_quiesce());
        assert!(rt.trigger_acc_on_resume());
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(psk_out.is_file(), "recovered Live-USB burst must persist wifi-psk");
        assert!(mnt.join("greenlight-data/vaults/bluez.vault").is_file());
        assert!(mnt.join("greenlight-data/vaults/carplay-homekit.vault").is_file());
    }

    #[test]
    fn live_usb_runtime_persists_warm_mesa_shader_cache_and_skips_during_acc_off_quiesce() {
        use greenlight_persist::{
            DEFAULT_MESA_BUILD_ID, LIVE_USB_BOOT_BIN_MARKER, LIVE_USB_SHADER_CACHE_FILENAME,
            ShaderCacheOutcome,
        };

        let dir = TempDir::new("liveusb-rt-shaders");
        let usb = dir.path().join("usb");
        fs::create_dir_all(&usb).unwrap();
        fs::write(usb.join("cmu-boot.toml"), b"active_slot = \"a\"\n").unwrap();
        fs::write(usb.join(LIVE_USB_BOOT_BIN_MARKER), b"\x7fELF").unwrap();

        let lock = dir.path().join("usb-fat32.lock");
        let shader_src = dir.path().join("mesa-cache");
        fs::create_dir_all(shader_src.join("ef")).unwrap();
        fs::write(shader_src.join("ef/deadbeef"), b"WARM-GC2000-ETNAVIV-ISA").unwrap();

        let mut cfg = PersistRuntimeConfig::for_live_usb_dir(&usb, &lock, None, Vec::new());
        cfg.shader_cache_dir = Some(shader_src.clone());

        let factory: PlatformFactory = Arc::new(|| Box::new(MockStoragePlatform::default()));
        let rt = PersistRuntime::start_with_factory(cfg, Arc::clone(&factory));
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(rt.is_live_usb_active());

        // 1. Runtime warm shader sync saves `<usb>/greenlight-data/mesa-shader-cache.glm1` cleanly
        rt.request_shader_cache_sync();
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        let glm1 = usb
            .join("greenlight-data")
            .join(LIVE_USB_SHADER_CACHE_FILENAME);
        assert!(glm1.is_file());

        // 2. RO boot restore unpacks warm shaders byte-exact for 10x faster Frame-1 compile!
        let restored_dir = dir.path().join("mesa-cache-boot2");
        let store = LiveUsbStore::open(&usb, &usb, &lock, LiveUsbPolicy::ExplicitRootDir).unwrap();
        let mut mock = MockStoragePlatform::default();
        let rep = store
            .restore_runtime_ro(
                &mut mock,
                &[],
                None,
                None,
                None,
                Some((&restored_dir, DEFAULT_MESA_BUILD_ID)),
            )
            .unwrap();
        assert!(matches!(
            rep.shader_cache,
            ShaderCacheOutcome::Restored {
                seq: 1,
                file_count: 1,
                ..
            }
        ));
        assert_eq!(
            fs::read(restored_dir.join("ef/deadbeef")).unwrap(),
            b"WARM-GC2000-ETNAVIV-ISA"
        );

        // 3. ACC-OFF quiesce NEVER spends Mazda's 0.41 s power-cut window rewriting shader cache!
        fs::write(shader_src.join("ef/newshader"), b"NEW-SHADER-NOT-FOR-QUIESCE").unwrap();
        let size_before_quiesce = fs::metadata(&glm1).unwrap().len();
        assert!(rt.trigger_acc_off_quiesce());
        rt.request_shader_cache_sync();
        assert!(rt.wait_until_settled(Duration::from_secs(2)));
        let qrep = rt.poll_quiesce_report().expect("quiesce report");
        assert!(qrep.within_power_cut_window);
        assert_eq!(
            fs::metadata(&glm1).unwrap().len(),
            size_before_quiesce,
            "ACC-OFF quiesce must never rewrite shader cache during 0.41 s power-cut window"
        );
        drop(rt);

        // 4. Steady-state Drive #2+ (`vault_complete=1`): `/init` runs `status --live-usb` and
        //    SKIPS `restore --live-usb`, so `PersistRuntime::try_open_live_usb()` MUST restore
        //    `mesa-shader-cache.glm1` directly inside its single RO attach mount!
        let drive2_shader_dir = dir.path().join("mesa-cache-drive2-auto");
        let mut cfg_drive2 = PersistRuntimeConfig::for_live_usb_dir(&usb, &lock, None, Vec::new());
        cfg_drive2.shader_cache_dir = Some(drive2_shader_dir.clone());
        let rt_drive2 = PersistRuntime::start_with_factory(cfg_drive2, Arc::clone(&factory));
        assert!(rt_drive2.wait_until_synced(Duration::from_secs(2)));
        assert!(rt_drive2.is_live_usb_active());
        assert_eq!(
            fs::read(drive2_shader_dir.join("ef/deadbeef")).unwrap(),
            b"WARM-GC2000-ETNAVIV-ISA",
            "Drive #2+ try_open_live_usb() must restore mesa-shader-cache.glm1 on RO attach"
        );
        drop(rt_drive2);
    }

    #[test]
    fn live_usb_late_probe_preserves_early_shader_sync_pending_until_devfile_appears() {
        use greenlight_persist::{LIVE_USB_BOOT_BIN_MARKER, LIVE_USB_SHADER_CACHE_FILENAME};

        let dir = TempDir::new("liveusb-late-shader");
        let mnt = dir.path().join("mnt-liveusb");
        fs::create_dir_all(&mnt).unwrap();
        fs::write(mnt.join("cmu-boot.toml"), b"active_slot = \"a\"\n").unwrap();
        fs::write(mnt.join(LIVE_USB_BOOT_BIN_MARKER), b"\x7fELF").unwrap();

        let dev_file = dir.path().join("live-usb-dev"); // intentionally absent at T=0!
        let lock = dir.path().join("usb-fat32.lock");
        let shader_src = dir.path().join("mesa-cache-late");
        fs::create_dir_all(shader_src.join("cd")).unwrap();
        fs::write(shader_src.join("cd/012345"), b"EARLY-WARM-SHADER").unwrap();

        struct MockLateUsbPlatform;
        impl StoragePlatform for MockLateUsbPlatform {
            fn read_proc_mounts(&self) -> std::io::Result<String> {
                Ok(String::new())
            }
            fn inspect_sys_block(&self, base_dev: &str) -> SysBlockInfo {
                if base_dev == "sda" {
                    SysBlockInfo {
                        removable: Some(true),
                        sysfs_target: Some(
                            "/sys/devices/soc0/soc/2100000.bus/2184200.usb/ci_hdrc.1/usb1/1-1/block/sda"
                                .to_string(),
                        ),
                        device_type: None,
                    }
                } else {
                    SysBlockInfo::default()
                }
            }
            fn device_exists(&self, dev_path: &Path) -> bool {
                dev_path == Path::new("/dev/sda1")
            }
            fn verify_mount_boundary(&self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn mount_removable(
                &mut self,
                _d: &Path,
                _mp: &Path,
                _fs: &str,
            ) -> Result<(), StorageError> {
                Ok(())
            }
            fn mount_removable_ro(
                &mut self,
                _d: &Path,
                _mp: &Path,
                _fs: &str,
            ) -> Result<(), StorageError> {
                Ok(())
            }
            fn umount(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn sync_filesystem(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn remount_read_only(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
            fn remount_read_write(&mut self, _mp: &Path) -> Result<(), StorageError> {
                Ok(())
            }
        }
        let factory: PlatformFactory = Arc::new(|| Box::new(MockLateUsbPlatform));

        let cfg = PersistRuntimeConfig {
            persist: PersistConfig {
                discovery: DiscoveryConfig {
                    policy: StoragePolicy::RemovableOnly,
                    access_mode: AccessMode::ReadWrite,
                    explicit_dir: None,
                    candidate_mounts: Vec::new(),
                    candidate_devices: Vec::new(),
                    auto_mount_target: PathBuf::new(),
                    allow_auto_mount: false,
                },
                vaults: Vec::new(),
            },
            debounce: Duration::from_millis(20),
            quiesce_budget: DEFAULT_ACC_OFF_QUIESCE_BUDGET,
            wifi_psk_out_path: None,
            enable_late_mount_probe: true,
            boot1_target: None,
            live_usb_dev_file: Some(dev_file.clone()),
            live_usb_mount_point: mnt.clone(),
            live_usb_lock_file: lock,
            live_usb_explicit_root: None,
            shader_cache_dir: Some(shader_src),
            mesa_build_id: greenlight_persist::DEFAULT_MESA_BUILD_ID.to_string(),
        };

        let rt = PersistRuntime::start_with_factory(cfg, factory);
        // Request shader sync BEFORE `/run/greenlight/live-usb-dev` exists!
        rt.request_shader_cache_sync();
        thread::sleep(Duration::from_millis(80));
        {
            let g = rt.shared.lock().unwrap();
            assert!(
                g.shader_sync_pending,
                "Step 8b must preserve early shader_sync_pending while Live-USB ProbeLateMount is active"
            );
        }

        // Now `/init` publishes `/run/greenlight/live-usb-dev` -> ProbeLateMount attaches & flushes!
        fs::write(&dev_file, b"/dev/sda1\n").unwrap();
        let deadline = Instant::now() + Duration::from_secs(4);
        let glm1 = mnt
            .join("greenlight-data")
            .join(LIVE_USB_SHADER_CACHE_FILENAME);
        while !glm1.is_file() {
            assert!(
                Instant::now() < deadline,
                "late Live-USB attach must flush preserved shader_sync_pending"
            );
            thread::sleep(Duration::from_millis(20));
        }
        assert!(rt.is_live_usb_active());
    }
}
