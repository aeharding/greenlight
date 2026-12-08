// SPDX-License-Identifier: GPL-3.0-or-later
//! Isolated Crash-Safe Guest Storage under `$MZD_GUEST_DIR` (`PROTOCOL_V1.md` §9).
//!
//! Replaces the 4.4k-LOC embedded `persistence.rs` block/mount/vault manager with a clean,
//! atomic single-file JSON preference store inside `$MZD_GUEST_DIR` (default
//! `/var/lib/mzd/guest/greenlight`). Layer 1 (`mzd-persist`) handles removable `GL_DATA` and
//! double-buffered CRC32 `mmcblk0boot1` synchronization inside Mazda's 410 ms ACC-OFF window.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_carplay::{CommanderHomeMapping, FavoritesMapping, NightModeOverride};
use mzd_protocol::{ENV_GUEST_DIR, NightModePolicy};
use serde::{Deserialize, Serialize};
use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

pub const DEFAULT_GUEST_DIR: &str = "/var/lib/mzd/guest/greenlight";
pub const DEFAULT_TIMEZONE: &str = "America/Chicago";
pub const MAX_RADIO_PRESETS: usize = 12;
const SETTINGS_FILE_NAME: &str = "settings.json";
const MAX_SETTINGS_BYTES: usize = 64 * 1024;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct FmPreset {
    pub slot: u8,
    pub freq_khz: u32,
    pub label: String,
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
        let json = serde_json::to_vec_pretty(&self.settings)
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        let cap = self.quota_bytes.min(MAX_SETTINGS_BYTES);
        if json.len() > cap {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("guest settings exceed quota ({} > {cap} B)", json.len()),
            ));
        }

        fs::create_dir_all(&self.dir)?;
        if fs::symlink_metadata(&self.dir)?.file_type().is_symlink() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "guest storage directory must not be a symlink",
            ));
        }

        let target = self.dir.join(SETTINGS_FILE_NAME);
        if let Ok(meta) = fs::symlink_metadata(&target)
            && meta.file_type().is_symlink()
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "guest settings target must not be a symlink",
            ));
        }

        let tmp = self
            .dir
            .join(format!(".{SETTINGS_FILE_NAME}.tmp.{}", std::process::id()));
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
        if let Ok(dir_f) = File::open(&self.dir) {
            let _ = dir_f.sync_all();
        }
        self.dirty = false;
        Ok(())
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
}
