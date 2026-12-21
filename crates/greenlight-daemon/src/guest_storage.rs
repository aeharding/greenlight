// SPDX-License-Identifier: GPL-3.0-or-later
//! Isolated Crash-Safe Guest Storage under `$MZD_GUEST_DIR` (`PROTOCOL_V1.md` §9).
//!
//! Replaces the 4.4k-LOC embedded `persistence.rs` block/mount/vault manager with a clean,
//! atomic single-file JSON preference store inside `$MZD_GUEST_DIR` (default
//! `/var/lib/mzd/guest/greenlight`). Layer 1 (`mzd-persist`) handles removable `GL_DATA` and
//! double-buffered CRC32 `mmcblk0boot1` synchronization inside Mazda's 410 ms ACC-OFF window.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_carplay::{CommanderHomeMapping, FavoritesMapping, NightModeOverride};
use greenlight_kodo::state::{
    KodoMaintenanceSchedules, MaintenanceScheduleSlot, RECENT_DRIVES_MAX, RecentDriveEntry,
};
use mzd_protocol::{ENV_GUEST_DIR, NightModePolicy};
use serde::{Deserialize, Serialize};
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};

pub const DEFAULT_GUEST_DIR: &str = "/var/lib/mzd/guest/greenlight";
pub const DEFAULT_TIMEZONE: &str = "America/Chicago";
pub const MAX_RADIO_PRESETS: usize = 12;
pub const MAX_CACHED_PAIRED_DEVICES: usize = 6;
pub const MAX_RECENT_DRIVES: usize = RECENT_DRIVES_MAX;
const SETTINGS_FILE_NAME: &str = "settings.json";
const MAX_SETTINGS_BYTES: usize = 64 * 1024;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct FmPreset {
    pub slot: u8,
    pub freq_khz: u32,
    pub label: String,
}

/// Compact persisted paired-phone summary stored strictly inside `$MZD_GUEST_DIR/settings.json`
/// so cold-boot Home Frame 1 immediately shows the known phone (`"Starting CarPlay…"` /
/// `"Connecting to …"`) instead of briefly flashing `"Pair Phone"` before BlueZ finishes loading.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct CachedPairedDevice {
    pub name: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub address: String,
}

fn sanitize_cached_paired_devices(raw: &[CachedPairedDevice]) -> Vec<CachedPairedDevice> {
    let mut out: Vec<CachedPairedDevice> =
        Vec::with_capacity(raw.len().min(MAX_CACHED_PAIRED_DEVICES));
    for dev in raw {
        let name: String = dev.name.trim().chars().take(48).collect();
        if name.is_empty() {
            continue;
        }
        let address: String = dev
            .address
            .trim()
            .chars()
            .take(32)
            .collect::<String>()
            .to_ascii_uppercase();
        let dup = out.iter().any(|existing| {
            if !address.is_empty() && !existing.address.is_empty() {
                existing.address.eq_ignore_ascii_case(&address)
            } else {
                existing.name.eq_ignore_ascii_case(&name)
            }
        });
        if dup {
            continue;
        }
        out.push(CachedPairedDevice { name, address });
        if out.len() >= MAX_CACHED_PAIRED_DEVICES {
            break;
        }
    }
    out
}

/// Compact persisted prior-drive fuel economy record stored in `$MZD_GUEST_DIR/settings.json`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PersistedRecentDrive {
    pub l_per_100km: f32,
    pub dist_km: f32,
    #[serde(default)]
    pub utc_day: u32,
}

impl PersistedRecentDrive {
    pub fn to_kodo(&self) -> RecentDriveEntry {
        RecentDriveEntry {
            l_per_100km: self.l_per_100km,
            dist_km: self.dist_km,
            utc_day: self.utc_day,
        }
    }
}

/// Persisted Mazda3 maintenance interval & reset baseline slot.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PersistedMaintenanceSlot {
    pub enabled: bool,
    pub interval_km: u32,
    pub interval_months: u8,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_reset_odo_km: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_reset_utc_day: Option<u32>,
}

impl Default for PersistedMaintenanceSlot {
    fn default() -> Self {
        Self {
            enabled: true,
            interval_km: 8_047,
            interval_months: 6,
            last_reset_odo_km: None,
            last_reset_utc_day: None,
        }
    }
}

impl PersistedMaintenanceSlot {
    fn to_kodo(&self) -> MaintenanceScheduleSlot {
        MaintenanceScheduleSlot {
            enabled: self.enabled,
            interval_km: self.interval_km,
            interval_months: self.interval_months,
            last_reset_odo_km: self.last_reset_odo_km,
            last_reset_utc_day: self.last_reset_utc_day,
        }
    }

    fn from_kodo(slot: MaintenanceScheduleSlot) -> Self {
        Self {
            enabled: slot.enabled,
            interval_km: slot.interval_km,
            interval_months: slot.interval_months,
            last_reset_odo_km: slot.last_reset_odo_km,
            last_reset_utc_day: slot.last_reset_utc_day,
        }
    }
}

/// Persisted Mazda3 Concept C Maintenance schedule set (`Oil`, `Tires`, `Scheduled`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PersistedMaintenanceSchedules {
    pub oil_flexible: bool,
    pub oil: PersistedMaintenanceSlot,
    pub tires: PersistedMaintenanceSlot,
    pub scheduled: PersistedMaintenanceSlot,
}

impl Default for PersistedMaintenanceSchedules {
    fn default() -> Self {
        Self::from_kodo(KodoMaintenanceSchedules::default())
    }
}

impl PersistedMaintenanceSchedules {
    pub fn to_kodo(&self) -> KodoMaintenanceSchedules {
        let mut s = KodoMaintenanceSchedules {
            oil_flexible: self.oil_flexible,
            oil: self.oil.to_kodo(),
            tires: self.tires.to_kodo(),
            scheduled: self.scheduled.to_kodo(),
        };
        s.sanitize();
        s
    }

    pub fn from_kodo(mut sched: KodoMaintenanceSchedules) -> Self {
        sched.sanitize();
        Self {
            oil_flexible: sched.oil_flexible,
            oil: PersistedMaintenanceSlot::from_kodo(sched.oil),
            tires: PersistedMaintenanceSlot::from_kodo(sched.tires),
            scheduled: PersistedMaintenanceSlot::from_kodo(sched.scheduled),
        }
    }

    pub fn sanitize(&mut self) {
        *self = Self::from_kodo(self.to_kodo());
    }
}

fn sanitize_recent_drives(raw: &[PersistedRecentDrive]) -> Vec<PersistedRecentDrive> {
    let valid: Vec<PersistedRecentDrive> = raw
        .iter()
        .filter(|d| {
            d.l_per_100km.is_finite()
                && (0.5..=60.0).contains(&d.l_per_100km)
                && d.dist_km.is_finite()
                && d.dist_km >= 1.0
                && d.dist_km <= 50_000.0
        })
        .cloned()
        .collect();
    if valid.len() > MAX_RECENT_DRIVES {
        valid[valid.len() - MAX_RECENT_DRIVES..].to_vec()
    } else {
        valid
    }
}

fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct GuestSettings {
    pub schema: u32,
    pub day_brightness_pct: u8,
    pub night_brightness_pct: u8,
    pub night_trim_step: i8,
    pub night_mode: String,
    pub screen_off_timeout_secs: u16,
    pub wake_for_nav: bool,
    #[serde(default = "default_true")]
    pub audio_breath: bool,
    pub time_format_24h: bool,
    pub timezone: String,
    pub commander_home: String,
    pub favorites_mode: String,
    pub map_north_up: bool,
    pub nav_gain_db: f32,
    pub fm_presets: Vec<FmPreset>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cached_paired_devices: Vec<CachedPairedDevice>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub recent_drives: Vec<PersistedRecentDrive>,
    #[serde(default)]
    pub maintenance_schedules: PersistedMaintenanceSchedules,
}

impl Default for GuestSettings {
    fn default() -> Self {
        Self {
            schema: 1,
            day_brightness_pct: 70,
            night_brightness_pct: 35,
            night_trim_step: 0,
            night_mode: "auto".into(),
            screen_off_timeout_secs: 0,
            wake_for_nav: true,
            audio_breath: true,
            time_format_24h: false,
            timezone: DEFAULT_TIMEZONE.into(),
            commander_home: "stock".into(),
            favorites_mode: "toggle_carplay".into(),
            map_north_up: false,
            nav_gain_db: 0.0,
            fm_presets: Vec::new(),
            cached_paired_devices: Vec::new(),
            recent_drives: Vec::new(),
            maintenance_schedules: PersistedMaintenanceSchedules::default(),
        }
    }
}

impl GuestSettings {
    pub fn sanitize(&mut self) {
        self.schema = 1;
        self.day_brightness_pct = self.day_brightness_pct.clamp(5, 100);
        self.night_brightness_pct = self.night_brightness_pct.clamp(1, 100);
        self.night_trim_step = self.night_trim_step.clamp(-5, 5);
        if !matches!(self.night_mode.as_str(), "auto" | "day" | "night") {
            self.night_mode = "auto".into();
        }
        if !matches!(self.screen_off_timeout_secs, 0 | 15 | 30 | 60 | 120) {
            self.screen_off_timeout_secs = 0;
        }
        if self.timezone.trim().is_empty() || self.timezone.len() > 64 {
            self.timezone = DEFAULT_TIMEZONE.into();
        }
        self.nav_gain_db = self.nav_gain_db.clamp(-24.0, 12.0);
        self.fm_presets.retain(|p| {
            usize::from(p.slot) < MAX_RADIO_PRESETS && (87_700..=107_900).contains(&p.freq_khz)
        });
        self.fm_presets.truncate(MAX_RADIO_PRESETS);
        self.cached_paired_devices = sanitize_cached_paired_devices(&self.cached_paired_devices);
        self.recent_drives = sanitize_recent_drives(&self.recent_drives);
        self.maintenance_schedules.sanitize();
    }

    pub fn night_mode_policy(&self) -> NightModePolicy {
        match self.night_mode.as_str() {
            "day" => NightModePolicy::Day,
            "night" => NightModePolicy::Night,
            _ => NightModePolicy::Auto,
        }
    }

    pub fn night_override(&self) -> NightModeOverride {
        match self.night_mode.as_str() {
            "day" => NightModeOverride::ForceDay,
            "night" => NightModeOverride::ForceNight,
            _ => NightModeOverride::AutoCarSync,
        }
    }

    /// Kodo `DisplayIllumination` cycle index: `0 = Auto`, `1 = Night`, `2 = Day`.
    pub fn illumination_cycle_idx(&self) -> usize {
        match self.night_mode.as_str() {
            "night" => 1,
            "day" => 2,
            _ => 0,
        }
    }

    /// Kodo `DisplayAutoScreenOff` cycle index (`0=Off, 1=15s, 2=30s, 3=60s, 4=120s`).
    pub fn screen_off_cycle_idx(&self) -> usize {
        match self.screen_off_timeout_secs {
            15 => 1,
            30 => 2,
            60 => 3,
            120 => 4,
            _ => 0,
        }
    }

    pub const fn screen_off_secs_from_cycle(idx: usize) -> u16 {
        match idx {
            1 => 15,
            2 => 30,
            3 => 60,
            4 => 120,
            _ => 0,
        }
    }

    pub fn set_night_override(&mut self, ov: NightModeOverride) {
        self.night_mode = match ov {
            NightModeOverride::AutoCarSync => "auto",
            NightModeOverride::ForceDay => "day",
            NightModeOverride::ForceNight => "night",
        }
        .into();
    }

    pub fn set_commander_mapping(&mut self, home: CommanderHomeMapping, fav: FavoritesMapping) {
        self.commander_home = match home {
            CommanderHomeMapping::StockMazda => "stock",
            CommanderHomeMapping::ShortExitsToGreenlight => "short",
        }
        .into();
        self.favorites_mode = match fav {
            FavoritesMapping::NativeFavorites => "native",
            FavoritesMapping::ToggleCarPlayGreenlight => "toggle_carplay",
        }
        .into();
    }

    pub fn commander_mappings(&self) -> (CommanderHomeMapping, FavoritesMapping) {
        let home = if self.commander_home == "short" {
            CommanderHomeMapping::ShortExitsToGreenlight
        } else {
            CommanderHomeMapping::StockMazda
        };
        let fav = if self.favorites_mode == "native" || self.commander_home == "short" {
            FavoritesMapping::NativeFavorites
        } else {
            FavoritesMapping::ToggleCarPlayGreenlight
        };
        (home, fav)
    }

    /// Kodo `CarPlayCommanderHome` cycle index (`0="Stock + Fav", 1="Stock Mazda", 2="Short Home"`).
    pub fn commander_home_cycle_idx(&self) -> usize {
        match self.commander_mappings() {
            (CommanderHomeMapping::ShortExitsToGreenlight, _) => 2,
            (CommanderHomeMapping::StockMazda, FavoritesMapping::NativeFavorites) => 1,
            (CommanderHomeMapping::StockMazda, FavoritesMapping::ToggleCarPlayGreenlight) => 0,
        }
    }

    pub const fn commander_home_from_cycle(idx: usize) -> (CommanderHomeMapping, FavoritesMapping) {
        match idx {
            1 => (
                CommanderHomeMapping::StockMazda,
                FavoritesMapping::NativeFavorites,
            ),
            2 => (
                CommanderHomeMapping::ShortExitsToGreenlight,
                FavoritesMapping::NativeFavorites,
            ),
            _ => (
                CommanderHomeMapping::StockMazda,
                FavoritesMapping::ToggleCarPlayGreenlight,
            ),
        }
    }

    pub fn save_fm_preset(&mut self, slot: u8, freq_khz: u32, label: Option<String>) -> bool {
        if usize::from(slot) >= MAX_RADIO_PRESETS || !(87_700..=107_900).contains(&freq_khz) {
            return false;
        }
        let clean_label = label
            .unwrap_or_else(|| format!("{:.1} FM", freq_khz as f64 / 1000.0))
            .chars()
            .take(24)
            .collect();
        if let Some(existing) = self.fm_presets.iter_mut().find(|p| p.slot == slot) {
            existing.freq_khz = freq_khz;
            existing.label = clean_label;
        } else {
            self.fm_presets.push(FmPreset {
                slot,
                freq_khz,
                label: clean_label,
            });
            self.fm_presets.sort_by_key(|p| p.slot);
        }
        true
    }

    pub fn remove_fm_preset(&mut self, slot: u8) -> bool {
        let before = self.fm_presets.len();
        self.fm_presets.retain(|p| p.slot != slot);
        self.fm_presets.len() != before
    }
}

/// Atomic crash-safe settings store rooted strictly inside `$MZD_GUEST_DIR`.
pub struct GuestStorage {
    dir: PathBuf,
    quota_bytes: usize,
    settings: GuestSettings,
    dirty: bool,
}

impl GuestStorage {
    /// Resolve `$MZD_GUEST_DIR` (falling back to [`DEFAULT_GUEST_DIR`]) and load settings cleanly.
    pub fn open_from_env() -> Self {
        let dir = std::env::var_os(ENV_GUEST_DIR)
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_GUEST_DIR));
        Self::open(dir, 16 * 1024 * 1024)
    }

    pub fn open(dir: PathBuf, quota_bytes: usize) -> Self {
        let mut settings = load_settings_file(&dir.join(SETTINGS_FILE_NAME)).unwrap_or_default();
        settings.sanitize();
        Self {
            dir,
            quota_bytes: quota_bytes.max(MAX_SETTINGS_BYTES),
            settings,
            dirty: false,
        }
    }

    /// Update root dir & quota from `EvtHello.guest_storage` when `$MZD_GUEST_DIR` wasn't set.
    /// Returns `true` when settings were reloaded from a newly adopted directory.
    pub fn adopt_hello_storage(&mut self, path: &str, quota_bytes: u64) -> bool {
        if quota_bytes > 0 {
            self.quota_bytes = (quota_bytes as usize).min(64 * 1024 * 1024);
        }
        if std::env::var_os(ENV_GUEST_DIR).is_none() && !path.is_empty() {
            let new_dir = PathBuf::from(path);
            if new_dir != self.dir {
                self.dir = new_dir;
                if let Some(mut loaded) = load_settings_file(&self.dir.join(SETTINGS_FILE_NAME)) {
                    loaded.sanitize();
                    self.settings = loaded;
                    self.dirty = false;
                    return true;
                }
            }
        }
        false
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn settings(&self) -> &GuestSettings {
        &self.settings
    }

    pub fn settings_mut(&mut self) -> &mut GuestSettings {
        self.dirty = true;
        &mut self.settings
    }

    pub fn is_dirty(&self) -> bool {
        self.dirty
    }

    /// Update `cached_paired_devices` ONLY when the sanitized list actually changed, preventing
    /// unnecessary steady-state eMMC writes when BlueZ/CarPlay re-emit identical snapshots.
    pub fn sync_cached_paired_devices(&mut self, next: &[CachedPairedDevice]) -> bool {
        let sanitized = sanitize_cached_paired_devices(next);
        if self.settings.cached_paired_devices == sanitized {
            return false;
        }
        self.settings.cached_paired_devices = sanitized;
        self.dirty = true;
        true
    }

    /// Record a completed drive's average fuel consumption (`dist_km >= 1.0`, valid `l_per_100km`)
    /// into the bounded 6-entry `recent_drives` history ring.
    pub fn record_recent_drive(&mut self, l_per_100km: f32, dist_km: f32, utc_day: u32) -> bool {
        if !l_per_100km.is_finite()
            || !(0.5..=60.0).contains(&l_per_100km)
            || !dist_km.is_finite()
            || dist_km < 1.0
            || dist_km > 50_000.0
        {
            return false;
        }
        let mut next = self.settings.recent_drives.clone();
        next.push(PersistedRecentDrive {
            l_per_100km,
            dist_km,
            utc_day,
        });
        self.settings.recent_drives = sanitize_recent_drives(&next);
        self.dirty = true;
        true
    }

    /// Persist updated Concept C Maintenance schedules ONLY when values actually changed.
    pub fn set_maintenance_schedules(&mut self, sched: KodoMaintenanceSchedules) -> bool {
        let next = PersistedMaintenanceSchedules::from_kodo(sched);
        if self.settings.maintenance_schedules == next {
            return false;
        }
        self.settings.maintenance_schedules = next;
        self.dirty = true;
        true
    }

    /// Promote (or insert) the most recently connected CarPlay phone name to index 0 so the next
    /// boot immediately displays that phone on Home Stop 0 from Frame 0.
    pub fn promote_cached_paired_device_name(&mut self, raw_name: &str) -> bool {
        let name: String = raw_name.trim().chars().take(48).collect();
        if name.is_empty() {
            return false;
        }
        let mut next = self.settings.cached_paired_devices.clone();
        if let Some(pos) = next.iter().position(|d| d.name.eq_ignore_ascii_case(&name)) {
            if pos == 0 && next[0].name == name {
                return false;
            }
            let mut item = next.remove(pos);
            item.name = name;
            next.insert(0, item);
        } else {
            next.insert(
                0,
                CachedPairedDevice {
                    name,
                    address: String::new(),
                },
            );
        }
        self.sync_cached_paired_devices(&next)
    }

    /// Remove a forgotten phone from `cached_paired_devices` immediately so an immediate ignition
    /// cycle cannot resurrect a forgotten phone on the next boot.
    pub fn remove_cached_paired_device(
        &mut self,
        address: Option<&str>,
        name: Option<&str>,
    ) -> bool {
        let addr_norm = address.map(str::trim).filter(|s| !s.is_empty());
        let name_norm = name.map(str::trim).filter(|s| !s.is_empty());
        if addr_norm.is_none() && name_norm.is_none() {
            return false;
        }
        let before = self.settings.cached_paired_devices.len();
        self.settings.cached_paired_devices.retain(|d| {
            let match_addr = addr_norm
                .is_some_and(|a| !d.address.is_empty() && d.address.eq_ignore_ascii_case(a));
            let match_name = name_norm.is_some_and(|n| d.name.eq_ignore_ascii_case(n));
            !(match_addr || match_name)
        });
        if self.settings.cached_paired_devices.len() != before {
            self.dirty = true;
            true
        } else {
            false
        }
    }

    /// Clear all cached paired phones immediately (e.g. on `ClearPairings` or authoritative 0-phone reconcile).
    pub fn clear_cached_paired_devices(&mut self) -> bool {
        if self.settings.cached_paired_devices.is_empty() {
            return false;
        }
        self.settings.cached_paired_devices.clear();
        self.dirty = true;
        true
    }

    /// Prepare a sanitized snapshot for off-thread persistence and clear `dirty`.
    pub fn take_async_flush_snapshot(&mut self) -> Option<(PathBuf, usize, GuestSettings)> {
        if !self.dirty {
            return None;
        }
        Some(self.snapshot_for_flush())
    }

    /// Unconditionally sanitize and snapshot current settings (used for retrying a failed async
    /// write after `dirty` was already cleared on the initial attempt).
    pub fn snapshot_for_flush(&mut self) -> (PathBuf, usize, GuestSettings) {
        self.settings.sanitize();
        self.dirty = false;
        (self.dir.clone(), self.quota_bytes, self.settings.clone())
    }

    /// Atomically flush settings (`write .tmp -> fsync -> rename -> dir fsync`, `O_NOFOLLOW`).
    pub fn flush(&mut self) -> io::Result<bool> {
        if !self.dirty {
            return Ok(false);
        }
        self.flush_unconditional()?;
        self.dirty = false;
        Ok(true)
    }

    pub fn flush_unconditional(&mut self) -> io::Result<()> {
        self.settings.sanitize();
        write_settings_atomic(&self.dir, self.quota_bytes, &self.settings)?;
        self.dirty = false;
        Ok(())
    }
}

fn write_settings_atomic(
    dir: &Path,
    quota_bytes: usize,
    settings: &GuestSettings,
) -> io::Result<()> {
    let json = serde_json::to_vec_pretty(settings)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    let cap = quota_bytes.min(MAX_SETTINGS_BYTES);
    if json.len() > cap {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("guest settings exceed quota ({} > {cap} B)", json.len()),
        ));
    }

    fs::create_dir_all(dir)?;
    if fs::symlink_metadata(dir)?.file_type().is_symlink() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "guest storage directory must not be a symlink",
        ));
    }

    let target = dir.join(SETTINGS_FILE_NAME);
    if let Ok(meta) = fs::symlink_metadata(&target)
        && meta.file_type().is_symlink()
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "guest settings target must not be a symlink",
        ));
    }

    let tmp = dir.join(format!(".{SETTINGS_FILE_NAME}.tmp.{}", std::process::id()));
    let _ = fs::remove_file(&tmp);

    let mut opts = OpenOptions::new();
    opts.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o600);
        #[cfg(target_os = "linux")]
        opts.custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC);
    }

    let res = (|| -> io::Result<()> {
        let mut f = opts.open(&tmp)?;
        f.write_all(&json)?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(e) = res {
        let _ = fs::remove_file(&tmp);
        return Err(e);
    }
    if let Err(e) = fs::rename(&tmp, &target) {
        let _ = fs::remove_file(&tmp);
        return Err(e);
    }
    if let Ok(dir_f) = File::open(dir) {
        let _ = dir_f.sync_all();
    }
    Ok(())
}

struct PendingSettingsWrite {
    seq: u64,
    dir: PathBuf,
    quota_bytes: usize,
    settings: GuestSettings,
}

#[derive(Default)]
struct AsyncFlushState {
    pending: Option<PendingSettingsWrite>,
    in_flight: bool,
    completed_seq: u64,
    last_err: Option<(u64, String)>,
    shutdown: bool,
}

/// Coalescing off-thread `$MZD_GUEST_DIR/settings.json` flusher (`gl-storage`).
///
/// Eliminates synchronous `f.sync_all()` + `dir_f.sync_all()` eMMC stalls (25-150+ ms on
/// Toshiba `MMC04G`) from the 60 Hz compositor render thread while serializing all periodic and
/// lifecycle-barrier writes through one worker so two threads never touch `.settings.json.tmp`
/// concurrently. Cleanly drains and joins on [`Drop`].
pub struct AsyncGuestStorageFlusher {
    shared: Arc<(Mutex<AsyncFlushState>, Condvar)>,
    succeeded_seq: Arc<AtomicU64>,
    retry_pending: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
    last_submitted_seq: u64,
    last_notified_sync_seq: u64,
    fallback_sync_pending: bool,
}

impl AsyncGuestStorageFlusher {
    pub fn spawn() -> Self {
        let shared = Arc::new((Mutex::new(AsyncFlushState::default()), Condvar::new()));
        let succeeded_seq = Arc::new(AtomicU64::new(0));
        let retry_pending = Arc::new(AtomicBool::new(false));
        let worker_shared = Arc::clone(&shared);
        let worker_ok = Arc::clone(&succeeded_seq);
        let worker_retry = Arc::clone(&retry_pending);

        let worker = match thread::Builder::new()
            .name("gl-storage".into())
            .spawn(move || {
                #[cfg(target_os = "linux")]
                unsafe {
                    // Best-effort lower priority so background eMMC fsync never preempts rendering.
                    let _ = libc::setpriority(libc::PRIO_PROCESS, 0, 5);
                }
                let (lock, cvar) = &*worker_shared;
                loop {
                    let job = {
                        let mut st = lock.lock().unwrap_or_else(|e| e.into_inner());
                        while st.pending.is_none() && !st.shutdown {
                            st = cvar.wait(st).unwrap_or_else(|e| e.into_inner());
                        }
                        if let Some(job) = st.pending.take() {
                            st.in_flight = true;
                            job
                        } else {
                            break;
                        }
                    };
                    let res = write_settings_atomic(&job.dir, job.quota_bytes, &job.settings);
                    let mut st = lock.lock().unwrap_or_else(|e| e.into_inner());
                    st.in_flight = false;
                    st.completed_seq = job.seq;
                    match res {
                        Ok(()) => {
                            if st.last_err.as_ref().is_some_and(|(s, _)| *s <= job.seq) {
                                st.last_err = None;
                            }
                            worker_retry.store(false, Ordering::Release);
                            worker_ok.store(job.seq, Ordering::Release);
                        }
                        Err(e) => {
                            gl_warn!(
                                "GREENLIGHT_GUEST_STORAGE_ASYNC_FLUSH_ERR(seq={}): {e}",
                                job.seq
                            );
                            st.last_err = Some((job.seq, e.to_string()));
                            if st.pending.is_none() {
                                worker_retry.store(true, Ordering::Release);
                            }
                        }
                    }
                    cvar.notify_all();
                }
            }) {
            Ok(handle) => Some(handle),
            Err(e) => {
                gl_warn!("GREENLIGHT_GUEST_STORAGE_THREAD_ERR: {e} (falling back to sync flush)");
                None
            }
        };

        Self {
            shared,
            succeeded_seq,
            retry_pending,
            worker,
            last_submitted_seq: 0,
            last_notified_sync_seq: 0,
            fallback_sync_pending: false,
        }
    }

    /// Non-blocking 60 Hz / 1 Hz handoff: if `storage` is dirty OR a prior async write failed
    /// transiently (e.g., early-boot `EROFS` before `p4 remount,rw`), coalesce the latest snapshot
    /// onto `gl-storage` without touching disk on the render thread.
    ///
    /// Lock-free `O(1)` fast path when clean with no failed write pending.
    pub fn enqueue_dirty(&mut self, storage: &mut GuestStorage) -> bool {
        if self.worker.is_none() {
            match storage.flush() {
                Ok(true) => {
                    self.fallback_sync_pending = true;
                    return true;
                }
                Ok(false) => return false,
                Err(e) => {
                    gl_warn!("GREENLIGHT_GUEST_STORAGE_FLUSH_ERR: {e}");
                    return false;
                }
            }
        }
        let needs_retry = self.retry_pending.load(Ordering::Acquire);
        if !storage.is_dirty() && !needs_retry {
            return false;
        }
        let (dir, quota_bytes, settings) = storage.snapshot_for_flush();
        let (lock, cvar) = &*self.shared;
        let mut st = lock.lock().unwrap_or_else(|e| e.into_inner());
        self.retry_pending.store(false, Ordering::Release);
        self.last_submitted_seq = self.last_submitted_seq.saturating_add(1);
        st.pending = Some(PendingSettingsWrite {
            seq: self.last_submitted_seq,
            dir,
            quota_bytes,
            settings,
        });
        cvar.notify_one();
        true
    }

    /// Lock-free (`AtomicU64`) check returning `true` once after one or more background writes
    /// have durably completed on disk, signalling the supervisor to emit `HalCommand::SyncGuestStorage`.
    pub fn take_sync_ready(&mut self) -> bool {
        if self.fallback_sync_pending {
            self.fallback_sync_pending = false;
            return true;
        }
        let ok_seq = self.succeeded_seq.load(Ordering::Acquire);
        if ok_seq > self.last_notified_sync_seq {
            self.last_notified_sync_seq = ok_seq;
            true
        } else {
            false
        }
    }

    /// Wait until any in-flight or queued background write finishes (zero disk-write race before
    /// `adopt_hello_storage()` or lifecycle barriers).
    pub fn wait_idle(&mut self) {
        if self.worker.is_none() {
            return;
        }
        let (lock, cvar) = &*self.shared;
        let mut st = lock.lock().unwrap_or_else(|e| e.into_inner());
        while st.in_flight || st.pending.is_some() {
            st = cvar.wait(st).unwrap_or_else(|e| e.into_inner());
        }
    }

    /// Synchronous crash-safe barrier for `ShutdownRequested`, `EnterBootMenu`, `RebootStock`,
    /// `UsbUpdate`, and clean exit: flushes any dirty state, waits for any in-flight write, AND
    /// actively retries if the previous background write failed transiently (e.g. early `EROFS`).
    pub fn flush_sync(&mut self, storage: &mut GuestStorage) -> io::Result<bool> {
        if self.worker.is_none() {
            let wrote = storage.flush()?;
            if wrote {
                self.fallback_sync_pending = true;
            }
            return Ok(wrote);
        }
        let snap = storage.take_async_flush_snapshot();
        let (lock, cvar) = &*self.shared;
        let mut st = lock.lock().unwrap_or_else(|e| e.into_inner());
        let mut target_seq = self.last_submitted_seq;
        let mut wrote = if let Some((dir, quota_bytes, settings)) = snap {
            self.retry_pending.store(false, Ordering::Release);
            self.last_submitted_seq = self.last_submitted_seq.saturating_add(1);
            target_seq = self.last_submitted_seq;
            st.pending = Some(PendingSettingsWrite {
                seq: target_seq,
                dir,
                quota_bytes,
                settings,
            });
            cvar.notify_one();
            true
        } else {
            false
        };
        while st.in_flight || st.pending.is_some() || st.completed_seq < target_seq {
            st = cvar.wait(st).unwrap_or_else(|e| e.into_inner());
        }
        // If no fresh dirty write was queued here, wait finished above, AND the previous async
        // write failed (e.g. transient early-boot EROFS), retry now before returning from the
        // lifecycle/shutdown barrier so the user's setting is never lost!
        if !wrote && st.last_err.is_some() {
            let (dir, quota_bytes, settings) = storage.snapshot_for_flush();
            self.retry_pending.store(false, Ordering::Release);
            self.last_submitted_seq = self.last_submitted_seq.saturating_add(1);
            target_seq = self.last_submitted_seq;
            st.pending = Some(PendingSettingsWrite {
                seq: target_seq,
                dir,
                quota_bytes,
                settings,
            });
            wrote = true;
            cvar.notify_one();
            while st.in_flight || st.pending.is_some() || st.completed_seq < target_seq {
                st = cvar.wait(st).unwrap_or_else(|e| e.into_inner());
            }
        }
        if let Some((err_seq, ref msg)) = st.last_err
            && err_seq == target_seq
            && target_seq > 0
        {
            return Err(io::Error::other(msg.clone()));
        }
        Ok(wrote)
    }
}

impl Drop for AsyncGuestStorageFlusher {
    fn drop(&mut self) {
        {
            let (lock, cvar) = &*self.shared;
            let mut st = lock.lock().unwrap_or_else(|e| e.into_inner());
            st.shutdown = true;
            cvar.notify_all();
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

fn load_settings_file(path: &Path) -> Option<GuestSettings> {
    let meta = fs::symlink_metadata(path).ok()?;
    if meta.file_type().is_symlink() || !meta.is_file() || meta.len() as usize > MAX_SETTINGS_BYTES
    {
        return None;
    }
    let raw = fs::read(path).ok()?;
    serde_json::from_slice(&raw).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn tmp_dir(tag: &str) -> PathBuf {
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let d = PathBuf::from(format!("/tmp/gl-gstore-{tag}-{}-{ns}", std::process::id()));
        fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn atomic_save_load_and_symlink_rejection() {
        let dir = tmp_dir("rw");
        let mut store = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert!(!store.flush().unwrap());

        store.settings_mut().day_brightness_pct = 82;
        store
            .settings_mut()
            .save_fm_preset(0, 89_900, Some("WORT".into()));
        assert!(store.flush().unwrap());

        let reloaded = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert_eq!(reloaded.settings().day_brightness_pct, 82);
        assert_eq!(reloaded.settings().fm_presets.len(), 1);
        assert_eq!(reloaded.settings().fm_presets[0].freq_khz, 89_900);

        #[cfg(unix)]
        {
            let link_dir = tmp_dir("sym");
            let decoy = link_dir.join("decoy");
            fs::write(&decoy, "safe").unwrap();
            std::os::unix::fs::symlink(&decoy, link_dir.join(SETTINGS_FILE_NAME)).unwrap();
            let mut bad = GuestStorage::open(link_dir.clone(), 4 * 1024 * 1024);
            bad.settings_mut().day_brightness_pct = 50;
            assert!(bad.flush().is_err());
            assert_eq!(fs::read_to_string(&decoy).unwrap(), "safe");
            let _ = fs::remove_dir_all(&link_dir);
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave11_async_flusher_coalesces_bursts_signals_sync_and_surfaces_sync_errors() {
        let dir = tmp_dir("async");
        let mut store = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        let mut flusher = AsyncGuestStorageFlusher::spawn();

        assert!(!flusher.enqueue_dirty(&mut store));
        assert!(!flusher.take_sync_ready());

        // Rapid burst of dirty mutations coalesces cleanly onto the latest snapshot.
        for pct in [45u8, 60, 75, 88] {
            store.settings_mut().day_brightness_pct = pct;
            assert!(flusher.enqueue_dirty(&mut store));
            assert!(!store.is_dirty());
        }
        flusher.wait_idle();
        assert!(
            flusher.take_sync_ready(),
            "completed async write must signal SyncGuestStorage once"
        );
        assert!(
            !flusher.take_sync_ready(),
            "take_sync_ready must clear edge-triggered flag"
        );

        let reloaded = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert_eq!(reloaded.settings().day_brightness_pct, 88);

        // Synchronous lifecycle barrier persists final dirty edit and signals cleanly.
        store.settings_mut().day_brightness_pct = 93;
        assert!(flusher.flush_sync(&mut store).unwrap());
        assert!(flusher.take_sync_ready());
        let reloaded2 = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert_eq!(reloaded2.settings().day_brightness_pct, 93);

        // Fail loudly on symlink attack even through AsyncGuestStorageFlusher::flush_sync!
        #[cfg(unix)]
        {
            let link_dir = tmp_dir("async-sym");
            let decoy = link_dir.join("decoy");
            fs::write(&decoy, "intact").unwrap();
            std::os::unix::fs::symlink(&decoy, link_dir.join(SETTINGS_FILE_NAME)).unwrap();
            let mut bad = GuestStorage::open(link_dir.clone(), 4 * 1024 * 1024);
            bad.settings_mut().day_brightness_pct = 33;
            assert!(
                flusher.flush_sync(&mut bad).is_err(),
                "flush_sync must propagate symlink write refusal loudly"
            );
            assert_eq!(fs::read_to_string(&decoy).unwrap(), "intact");
            let _ = fs::remove_dir_all(&link_dir);
        }

        drop(flusher);
        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn wave11_p1_1_async_flusher_recovers_after_transient_error_on_tick_and_flush_sync() {
        // 1. Transient failure -> automatic recovery on next 1 Hz `enqueue_dirty` tick
        let dir1 = tmp_dir("async-retry-tick");
        let decoy1 = dir1.join("decoy");
        fs::write(&decoy1, "keep").unwrap();
        let target1 = dir1.join(SETTINGS_FILE_NAME);
        std::os::unix::fs::symlink(&decoy1, &target1).unwrap();

        let mut store1 = GuestStorage::open(dir1.clone(), 4 * 1024 * 1024);
        let mut flusher = AsyncGuestStorageFlusher::spawn();
        store1.settings_mut().day_brightness_pct = 71;
        assert!(flusher.enqueue_dirty(&mut store1));
        flusher.wait_idle();
        assert!(
            !flusher.take_sync_ready(),
            "failed write must not signal sync"
        );

        // Clear transient obstacle (simulates `p4` transitioning RO -> RW) without re-mutating `store1`
        fs::remove_file(&target1).unwrap();
        assert!(
            flusher.enqueue_dirty(&mut store1),
            "next 1 Hz tick must automatically retry after transient async write failure"
        );
        flusher.wait_idle();
        assert!(flusher.take_sync_ready());
        let reloaded1 = GuestStorage::open(dir1.clone(), 4 * 1024 * 1024);
        assert_eq!(reloaded1.settings().day_brightness_pct, 71);

        // 2. Transient failure -> immediate recovery inside `flush_sync()` barrier (`ShutdownRequested`)
        let dir2 = tmp_dir("async-retry-sync");
        let decoy2 = dir2.join("decoy");
        fs::write(&decoy2, "keep").unwrap();
        let target2 = dir2.join(SETTINGS_FILE_NAME);
        std::os::unix::fs::symlink(&decoy2, &target2).unwrap();

        let mut store2 = GuestStorage::open(dir2.clone(), 4 * 1024 * 1024);
        store2.settings_mut().day_brightness_pct = 64;
        assert!(flusher.enqueue_dirty(&mut store2));
        flusher.wait_idle();
        assert!(!store2.is_dirty());

        // Clear obstacle and invoke `flush_sync()` with `store2.is_dirty() == false` -> must retry & persist!
        fs::remove_file(&target2).unwrap();
        assert!(
            flusher.flush_sync(&mut store2).unwrap(),
            "flush_sync must actively retry previously failed async write"
        );
        assert!(flusher.take_sync_ready());
        let reloaded2 = GuestStorage::open(dir2.clone(), 4 * 1024 * 1024);
        assert_eq!(reloaded2.settings().day_brightness_pct, 64);

        drop(flusher);
        let _ = fs::remove_dir_all(&dir1);
        let _ = fs::remove_dir_all(&dir2);
    }

    #[test]
    fn wave20c_cached_paired_devices_persist_dedup_and_avoid_redundant_dirty_writes() {
        let dir = tmp_dir("cached-bt");
        // Legacy settings.json without `cached_paired_devices` loads cleanly with empty cache.
        fs::write(
            dir.join(SETTINGS_FILE_NAME),
            r#"{"schema":1,"day_brightness_pct":75}"#,
        )
        .unwrap();
        let mut store = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert!(store.settings().cached_paired_devices.is_empty());
        assert!(!store.is_dirty());

        // First sync sanitizes whitespace/casing, deduplicates by MAC, and marks dirty ONCE.
        let devs = vec![
            CachedPairedDevice {
                name: "  Alexander's iPhone  ".into(),
                address: "aa:bb:cc:dd:ee:01".into(),
            },
            CachedPairedDevice {
                name: "Duplicate MAC".into(),
                address: "AA:BB:CC:DD:EE:01".into(),
            },
            CachedPairedDevice {
                name: "   ".into(),
                address: "aa:bb:cc:dd:ee:02".into(),
            },
            CachedPairedDevice {
                name: "Work iPhone".into(),
                address: "aa:bb:cc:dd:ee:03".into(),
            },
        ];
        assert!(store.sync_cached_paired_devices(&devs));
        assert!(store.is_dirty());
        assert_eq!(store.settings().cached_paired_devices.len(), 2);
        assert_eq!(
            store.settings().cached_paired_devices[0],
            CachedPairedDevice {
                name: "Alexander's iPhone".into(),
                address: "AA:BB:CC:DD:EE:01".into(),
            }
        );
        assert!(store.flush().unwrap());
        assert!(!store.is_dirty());

        // Re-syncing identical data MUST NOT mark dirty (zero steady-state eMMC wear!).
        assert!(!store.sync_cached_paired_devices(&devs));
        assert!(!store.is_dirty());

        // Reloading from disk hydrates exact persisted cache before Frame 1.
        let mut reloaded = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert_eq!(
            reloaded.settings().cached_paired_devices,
            store.settings().cached_paired_devices
        );

        // Promoting second phone moves it to index 0 while preserving its MAC; repeating is a no-op.
        assert!(reloaded.promote_cached_paired_device_name("Work iPhone"));
        assert_eq!(
            reloaded.settings().cached_paired_devices[0],
            CachedPairedDevice {
                name: "Work iPhone".into(),
                address: "AA:BB:CC:DD:EE:03".into(),
            }
        );
        assert!(reloaded.flush().unwrap());
        assert!(!reloaded.promote_cached_paired_device_name("Work iPhone"));
        assert!(!reloaded.is_dirty());

        // Remove by MAC and clear all behave cleanly.
        assert!(reloaded.remove_cached_paired_device(Some("aa:bb:cc:dd:ee:03"), None));
        assert_eq!(reloaded.settings().cached_paired_devices.len(), 1);
        assert!(reloaded.clear_cached_paired_devices());
        assert!(reloaded.settings().cached_paired_devices.is_empty());
        assert!(reloaded.flush().unwrap());
        assert!(!reloaded.clear_cached_paired_devices());
        assert!(!reloaded.is_dirty());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave30_recent_drives_and_maintenance_schedules_roundtrip_and_legacy_compat() {
        let dir = tmp_dir("wave30-vehicle");

        // 1. Legacy Wave 29 JSON without Wave 30 keys loads cleanly with sane defaults
        let legacy_json = r#"{
            "schema_version": 1,
            "volume": 24,
            "tone": "Neutral",
            "audio_source": "Fm"
        }"#;
        fs::write(dir.join("settings.json"), legacy_json).unwrap();
        let mut store = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert!(store.settings().recent_drives.is_empty());
        assert!(store.settings().maintenance_schedules.oil_flexible);
        assert!(store.settings().maintenance_schedules.oil.enabled);
        assert!(store.settings().maintenance_schedules.tires.enabled);
        assert!(!store.settings().maintenance_schedules.scheduled.enabled);

        // 2. Record 8 drives (filtering out <1.0 km short hops and out-of-range fuel) -> keeps latest 6!
        assert!(!store.record_recent_drive(7.5, 0.4, 20_800));
        assert!(!store.record_recent_drive(f32::NAN, 12.0, 20_800));
        for i in 0..8u32 {
            assert!(store.record_recent_drive(
                6.0 + (i as f32) * 0.25,
                10.0 + i as f32,
                20_800 + i
            ));
        }
        assert_eq!(store.settings().recent_drives.len(), 6);
        assert_eq!(store.settings().recent_drives[0].utc_day, 20_802);
        assert_eq!(store.settings().recent_drives[5].utc_day, 20_807);

        // 3. Persist updated Maintenance schedules & verify no-op when unchanged (zero eMMC wear!)
        let mut sched = KodoMaintenanceSchedules {
            oil_flexible: false,
            ..KodoMaintenanceSchedules::default()
        };
        sched.oil.interval_km = 12_070;
        sched.oil.last_reset_odo_km = Some(95_000);
        sched.tires.last_reset_odo_km = Some(92_400);
        assert!(store.set_maintenance_schedules(sched));
        assert!(store.flush().unwrap());
        assert!(!store.set_maintenance_schedules(sched));
        assert!(!store.is_dirty());

        // 4. Reload from disk and verify bit-exact round-trip
        let reloaded = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        assert_eq!(reloaded.settings().recent_drives.len(), 6);
        assert_eq!(reloaded.settings().recent_drives[5].utc_day, 20_807);
        assert_eq!(reloaded.settings().maintenance_schedules.to_kodo(), sched);

        let _ = fs::remove_dir_all(&dir);
    }
}
