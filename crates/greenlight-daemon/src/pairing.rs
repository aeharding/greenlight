//! Greenlight OS Wireless CarPlay Pairing, BlueZ SSP Agent, Per-Car WPA2 Passphrase,
//! Timezone Civil Date Formatter, & 1-Tap Stock Mazda Recovery (#28 & #29).
//!
//! Pure-Rust state machine (`PairingController`, `TimezoneChoice`, `format_local_clock_and_date`,
//! `parse_bluetoothctl_ssp_passkey`, `parse_bluetoothctl_device_event`,
//! `PtyPromptScanner`, `is_valid_bt_mac`, `is_safe_removable_vfat_device`,
//! `clear_dir_contents_nofollow`) compiles and unit-tests deterministically on both macOS host
//! and ARMv7 Linux; non-blocking Linux PTY BlueZ + Stock Mazda recovery worker lives under
//! `#[cfg(target_os = "linux")]` so the 60 Hz GLES2 VSYNC loop NEVER blocks!

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_kodo::state::{KodoEngine, KodoInput, PairedDeviceUi, StackStr};
#[cfg(target_os = "linux")]
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

/// Bounded Bluetooth Discoverable + Pairable window (120 s).
/// Auto-expires to `discoverable off` / `pairable off` to preserve Issue #11 0% WL1285Q scan duty cycle!
pub const PAIRING_WINDOW_MS: u64 = 120_000;
/// Maximum lifetime of an unanswered 6-digit Bluetooth SSP confirmation prompt (30 s).
pub const SSP_CONFIRM_TIMEOUT_MS: u64 = 30_000;
/// Post-SSP handoff grace window (15 s) keeping the BlueZ agent/pairable session alive after the
/// driver accepts a passkey so `Paired: yes`, `trust <MAC>`, and iAP2 `Authorize service` finish
/// cleanly (closed immediately once CarPlay connects for WL1285Q Wi-Fi coex).
pub const POST_SSP_HANDOFF_GRACE_MS: u64 = 15_000;
/// Minimum Unix timestamp considered a valid wall clock (`2020-01-01 00:00:00 UTC`).
/// Below this threshold, Kodo omits clock/date cleanly rather than flashing 1970 or demo strings (#29).
pub const MIN_VALID_UNIX_SECS: i64 = 1_577_836_800;
/// Maximum Unix timestamp formatted (`9999-12-31 23:59:59 UTC`) to prevent calendar i32 overflow (P2-3).
pub const MAX_VALID_UNIX_SECS: i64 = 253_402_300_799;
/// Default advertised Bluetooth adapter name for first-time pairing instructions.
pub const DEFAULT_BT_ADAPTER_NAME: &str = "Mazda Greenlight";
/// User-facing status notice emitted when `bluetoothctl` is absent from the system image.
pub const BT_PAIRING_UNAVAILABLE_NOTICE: &str = "Bluetooth Pairing Unavailable";
/// CLI arguments passed to `/usr/bin/bluetoothctl` so BlueZ 5.66 registers a `NoInputNoOutput`
/// agent automatically upon connecting to `bluetoothd` (1-tap seamless CarPlay fresh-pair!).
pub const BLUEZ_SPAWN_ARGS: &[&str] = &["--agent", "NoInputNoOutput"];
/// Bounded fallback wait (2 s) before flushing init commands ONLY if an older/custom `bluetoothctl`
/// never prints `"Agent registered"`.
pub const BLUEZ_AGENT_READY_FALLBACK_MS: u64 = 2_000;
/// Pacing delay (300 ms) after sending `pairable on` before emitting `discoverable-timeout` +
/// `discoverable on` when BlueZ does not print `"Changing pairable on succeeded"` (e.g. adapter
/// was already pairable), avoiding WL1285Q `HCI_Write_Current_IAC_LAP -EINVAL` startup bursts.
pub const BLUEZ_DISCOVERABLE_PACE_MS: u64 = 300;
/// Bounded retry backoff (500 ms) after `"Failed to set discoverable on"` or
/// `"Failed to set pairable on"` so transient HCI setup errors never leave the car invisible.
pub const BLUEZ_MODE_RETRY_BACKOFF_MS: u64 = 500;
/// Maximum bounded retry attempts per mode-enable cycle.
pub const BLUEZ_MODE_MAX_RETRIES: u8 = 5;
/// Interactive `bluetoothctl` startup sequence run strictly AFTER `"Agent registered"` arrives
/// (never at T+0 ms while `"Waiting to connect to bluetoothd..."` is in progress!).
const BLUEZ_SESSION_INIT_CMDS: &[&str] = &[
    "default-agent",
    "power on",
    "system-alias \"Mazda Greenlight\"",
    "show",
    "devices Paired",
];
/// Default `GL_DATA` persistent root (exact match to `init:150` & `#27` `greenlight-persist`).
pub const DEFAULT_GL_DATA_DIR: &str = "/mnt/data/greenlight-data";
/// Maximum recursion depth for safe symlink-proof directory clearing (P1-2).
const MAX_CLEAR_DEPTH: usize = 4;

/// Supported v1.0 Settings -> Display -> Timezone choices (#29).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum TimezoneChoice {
    Eastern = 0,
    #[default]
    Central = 1,
    Mountain = 2,
    Pacific = 3,
    Utc = 4,
}

impl TimezoneChoice {
    pub const fn from_index(idx: i32) -> Self {
        match idx {
            0 => Self::Eastern,
            1 => Self::Central,
            2 => Self::Mountain,
            3 => Self::Pacific,
            _ => Self::Utc,
        }
    }

    pub const fn standard_offset_hours(self) -> i32 {
        match self {
            Self::Eastern => -5,
            Self::Central => -6,
            Self::Mountain => -7,
            Self::Pacific => -8,
            Self::Utc => 0,
        }
    }

    pub const fn observes_us_dst(self) -> bool {
        !matches!(self, Self::Utc)
    }

    pub const fn to_iana(self) -> &'static str {
        match self {
            Self::Eastern => "America/New_York",
            Self::Central => "America/Chicago",
            Self::Mountain => "America/Denver",
            Self::Pacific => "America/Los_Angeles",
            Self::Utc => "UTC",
        }
    }

    pub fn from_iana(tz: &str) -> Self {
        let lower = tz.trim().to_ascii_lowercase();
        if lower.contains("new_york") || lower.contains("eastern") || lower.starts_with("est") || lower.starts_with("edt") {
            Self::Eastern
        } else if lower.contains("chicago") || lower.contains("central") || lower.starts_with("cst") || lower.starts_with("cdt") {
            Self::Central
        } else if lower.contains("denver") || lower.contains("mountain") || lower.contains("phoenix") || lower.starts_with("mst") || lower.starts_with("mdt") {
            Self::Mountain
        } else if lower.contains("los_angeles") || lower.contains("pacific") || lower.starts_with("pst") || lower.starts_with("pdt") {
            Self::Pacific
        } else if lower == "utc" || lower == "gmt" || lower.contains("utc") {
            Self::Utc
        } else {
            Self::Central
        }
    }
}

/// Formatted local clock & civil date snapshot for `KodoInput::ClockSync`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocalClockSnapshot {
    pub hour_24: u8,
    pub minute: u8,
    pub date_label: StackStr<24>,
    pub valid: bool,
}

/// Convert Unix epoch days (since 1970-01-01) into `(year, month 1..=12, day 1..=31)`
/// using Howard Hinnant's exact civil-from-days algorithm (zero libc/TZ global mutation).
fn civil_from_days(z: i64) -> (i32, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64; // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365; // [0, 399]
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = doy - (153 * mp + 2) / 5 + 1; // [1, 31]
    let m = if mp < 10 { mp + 3 } else { mp - 9 }; // [1, 12]
    let year = (y + if m <= 2 { 1 } else { 0 }).clamp(1970, 9999);
    (year as i32, m as u32, d as u32)
}

/// Convert `(year, month 1..=12, day 1..=31)` to Unix epoch days (since 1970-01-01).
fn days_from_civil(y: i32, m: u32, d: u32) -> i64 {
    let y = y as i64 - if m <= 2 { 1 } else { 0 };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = (y - era * 400) as u64;
    let m_adj = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * m_adj + 2) / 5 + (d as u64) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + (doe as i64) - 719_468
}

/// Day-of-week (`0 = Sun, 1 = Mon, ..., 6 = Sat`) for Unix epoch days (`1970-01-01` = Thu = 4).
fn weekday_from_days(days: i64) -> usize {
    (days + 4).rem_euclid(7) as usize
}

/// Determine whether `unix_secs` falls inside US Daylight Saving Time for `tz`
/// (2nd Sunday of March 02:00 standard time -> 1st Sunday of November 02:00 daylight time).
fn is_us_dst(unix_secs: i64, std_offset_hours: i32) -> bool {
    let std_secs = unix_secs.saturating_add((std_offset_hours as i64) * 3600);
    let std_days = std_secs.div_euclid(86_400);
    let (year, _, _) = civil_from_days(std_days);

    // 2nd Sunday of March: first day of March (1..=7) -> first Sunday -> +7 days
    let mar1 = days_from_civil(year, 3, 1);
    let mar1_wd = weekday_from_days(mar1) as i64;
    let mar_second_sun = mar1 + ((7 - mar1_wd) % 7) + 7;
    // Transition at 02:00 local standard time
    let dst_start_utc = mar_second_sun * 86_400 + 2 * 3600 - (std_offset_hours as i64) * 3600;

    // 1st Sunday of November
    let nov1 = days_from_civil(year, 11, 1);
    let nov1_wd = weekday_from_days(nov1) as i64;
    let nov_first_sun = nov1 + ((7 - nov1_wd) % 7);
    // Transition at 02:00 local daylight time (std_offset + 1h)
    let dst_end_utc = nov_first_sun * 86_400 + 2 * 3600 - ((std_offset_hours + 1) as i64) * 3600;

    unix_secs >= dst_start_utc && unix_secs < dst_end_utc
}

/// Format wall-clock `unix_secs` in the driver's selected [`TimezoneChoice`] with zero allocation.
/// Returns `valid = false` and empty `date_label` whenever `unix_secs < 2020-01-01` or `> 9999` (#29, P2-3).
pub fn format_local_clock_and_date(unix_secs: i64, tz: TimezoneChoice) -> LocalClockSnapshot {
    use core::fmt::Write as _;

    if !(MIN_VALID_UNIX_SECS..=MAX_VALID_UNIX_SECS).contains(&unix_secs) {
        return LocalClockSnapshot {
            hour_24: 0,
            minute: 0,
            date_label: StackStr::new(),
            valid: false,
        };
    }

    let std_off = tz.standard_offset_hours();
    let dst_bonus = if tz.observes_us_dst() && is_us_dst(unix_secs, std_off) {
        1
    } else {
        0
    };
    let local_secs = unix_secs + ((std_off + dst_bonus) as i64) * 3600;
    let days = local_secs.div_euclid(86_400);
    let sec_of_day = local_secs.rem_euclid(86_400);
    let hour_24 = (sec_of_day / 3600) as u8;
    let minute = ((sec_of_day % 3600) / 60) as u8;

    let (_year, month, day) = civil_from_days(days);
    const WEEKDAYS: [&str; 7] = ["SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"];
    const MONTHS: [&str; 12] = [
        "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC",
    ];
    let wd = WEEKDAYS[weekday_from_days(days)];
    let mon = MONTHS[(month.saturating_sub(1) as usize).min(11)];

    let mut date_label = StackStr::<24>::new();
    let _ = write!(date_label, "{wd} · {mon} {day}");

    LocalClockSnapshot {
        hour_24,
        minute,
        date_label,
        valid: true,
    }
}

/// Detect whether removable persistent `GL_DATA` storage is mounted & writable (#27/#29 seam).
pub fn detect_persistent_data_dir() -> Option<PathBuf> {
    let dir = std::env::var("GREENLIGHT_DATA_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(DEFAULT_GL_DATA_DIR));
    if let Ok(meta) = std::fs::symlink_metadata(&dir)
        && meta.file_type().is_dir()
    {
        Some(dir)
    } else {
        None
    }
}

/// Strictly validate a canonical 17-character Bluetooth MAC address (`AA:BB:CC:DD:EE:FF`).
/// Prevents newline/whitespace command injection into `bluetoothctl` stdin (P1-2).
pub fn is_valid_bt_mac(addr: &str) -> bool {
    let b = addr.as_bytes();
    if b.len() != 17 {
        return false;
    }
    for (i, &ch) in b.iter().enumerate() {
        if matches!(i, 2 | 5 | 8 | 11 | 14) {
            if ch != b':' {
                return false;
            }
        } else if !ch.is_ascii_hexdigit() {
            return false;
        }
    }
    true
}

/// Zero-brick device guard for FAT32 `CMUBOOT` mount/remount (P0-1, P0-A):
/// Accepts ONLY removable USB/SD `/dev/sd[a-z][0-9]+` partitions with `vfat`/`msdos` filesystem.
/// Unconditionally rejects internal eMMC (`/dev/mmcblk*`), NOR flash (`/dev/mtd*`), `tmpfs`, etc.!
pub fn is_safe_removable_vfat_device(dev: &str, fstype: &str) -> bool {
    if !matches!(fstype, "vfat" | "msdos" | "fat32") {
        return false;
    }
    let Some(rest) = dev.strip_prefix("/dev/sd") else {
        return false;
    };
    let bytes = rest.as_bytes();
    if bytes.len() < 2 || !bytes[0].is_ascii_lowercase() {
        return false;
    }
    bytes[1..].iter().all(|b| b.is_ascii_digit())
}

/// Pure-Rust 512-byte FAT32 / FAT16 BPB volume-label parser (zero `blkid` dependency, matching
/// `board/mazda-gen1/init/lib-runtime.sh:363-381`, P0-A).
/// Returns `Some(trimmed_label)` when `sector` is a valid FAT boot sector (`0x55 0xAA` + `FAT32` or `FAT1`).
pub fn parse_fat_bpb_volume_label(sector: &[u8; 512]) -> Option<String> {
    if sector[510] != 0x55 || sector[511] != 0xAA {
        return None;
    }
    let raw_label = if &sector[82..87] == b"FAT32" {
        &sector[71..82]
    } else if &sector[54..58] == b"FAT1" {
        &sector[43..54]
    } else {
        return None;
    };
    let mut lbl = String::with_capacity(11);
    for &b in raw_label {
        if b == 0 {
            break;
        }
        if (0x20..=0x7e).contains(&b) {
            lbl.push(b as char);
        }
    }
    Some(lbl.trim_end().to_string())
}

/// Zero-brick sysfs check for removable USB/SD `/dev/sd*` block devices (P0-A):
/// Unconditionally rejects any internal CMU eMMC/NOR/uSDHC3/uSDHC4/ECSPI1/GPMI path, and accepts
/// devices with `removable == 1` OR residing on a `/usb` bus (matching `greenlight-persist`!).
pub fn is_safe_removable_sd_sysfs(removable_txt: Option<&str>, dev_realpath: Option<&str>) -> bool {
    if let Some(rp) = dev_realpath {
        const FORBIDDEN: [&str; 9] = [
            "mmcblk",
            "mtd",
            "ecspi1",
            "gpmi",
            "usdhc3",
            "usdhc4",
            "2198000.usdhc",
            "219c000.usdhc",
            "2008000.ecspi",
        ];
        if FORBIDDEN.iter().any(|bad| rp.contains(bad)) {
            return false;
        }
    }
    let rem_flag = removable_txt.map(str::trim) == Some("1");
    let on_usb = dev_realpath.is_some_and(|rp| rp.contains("/usb"));
    rem_flag || on_usb
}

/// Safely remove `/var/lib/greenlight/carplay/bt-last.txt` without following symlinks when
/// forgetting a matching Bluetooth MAC (or clearing all pairings, Drive #8).
pub fn clear_bt_last_file_nofollow(path: &Path, match_mac: Option<&str>) -> bool {
    let Ok(meta) = std::fs::symlink_metadata(path) else {
        return false;
    };
    if meta.file_type().is_symlink() || !meta.file_type().is_file() {
        return false;
    }
    if let Some(target_mac) = match_mac {
        let Some(contents) = read_bounded_regular_file_nofollow(path, 256) else {
            return false;
        };
        if !contents.trim().eq_ignore_ascii_case(target_mac.trim()) {
            return false;
        }
    }
    std::fs::remove_file(path).is_ok()
}

/// Remove only legacy `last_paired_iphone_mac` from persistent `GL_DATA` without following symlinks.
/// `carplay_pairings.glp*` and `vaults/*.vault*` are owned exclusively by `PersistRuntime` so
/// `gl-persist-worker` remains the single writer on `GL_DATA` (zero concurrent-writer races!).
#[cfg(target_os = "linux")]
fn clear_legacy_paired_mac_nofollow(persist_dir: &Path) {
    let Ok(meta) = std::fs::symlink_metadata(persist_dir) else {
        return;
    };
    if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
        return;
    }
    let p = persist_dir.join("last_paired_iphone_mac");
    if let Ok(cm) = std::fs::symlink_metadata(&p)
        && cm.file_type().is_file()
    {
        let _ = std::fs::remove_file(&p);
    }
}

/// Parse `/proc/mounts` to find the top-most mount covering `target_dir`.
/// Returns `(device, fstype, is_read_only)`.
pub fn parse_proc_mounts_entry(proc_mounts: &str, target_dir: &str) -> Option<(String, String, bool)> {
    let norm_target = target_dir.trim_end_matches('/');
    let mut found = None;
    for line in proc_mounts.lines() {
        let mut fields = line.split_whitespace();
        let Some(dev) = fields.next() else {
            continue;
        };
        let Some(mnt_raw) = fields.next() else {
            continue;
        };
        let Some(fstype) = fields.next() else {
            continue;
        };
        let Some(opts) = fields.next() else {
            continue;
        };
        let mnt = mnt_raw.replace("\\040", " ");
        let norm_mnt = mnt.trim_end_matches('/');
        if norm_mnt == norm_target {
            let is_ro = opts.split(',').any(|o| o == "ro");
            found = Some((dev.to_string(), fstype.to_string(), is_ro));
        }
    }
    found
}

/// Safely remove all children inside `dir` WITHOUT following symlinks or deleting `dir` itself
/// (so mountpoints are preserved and symlink escapes are impossible, P1-2).
pub fn clear_dir_contents_nofollow(dir: &Path) -> Result<usize, String> {
    clear_dir_contents_inner(dir, 0)
}

fn clear_dir_contents_inner(dir: &Path, depth: usize) -> Result<usize, String> {
    if depth > MAX_CLEAR_DEPTH {
        return Err(format!("max clear depth exceeded at {}", dir.display()));
    }
    let meta = match std::fs::symlink_metadata(dir) {
        Ok(m) => m,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(0),
        Err(e) => return Err(format!("lstat {}: {e}", dir.display())),
    };
    if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
        return Err(format!(
            "refusing to traverse non-directory or symlink {}",
            dir.display()
        ));
    }

    let mut removed = 0usize;
    let entries =
        std::fs::read_dir(dir).map_err(|e| format!("read_dir {}: {e}", dir.display()))?;
    for entry_res in entries {
        let entry = entry_res.map_err(|e| format!("dir entry in {}: {e}", dir.display()))?;
        let path = entry.path();
        let child_meta = std::fs::symlink_metadata(&path)
            .map_err(|e| format!("lstat {}: {e}", path.display()))?;
        let ft = child_meta.file_type();
        if ft.is_symlink() || !ft.is_dir() {
            std::fs::remove_file(&path)
                .map_err(|e| format!("unlink {}: {e}", path.display()))?;
            removed += 1;
        } else {
            removed += clear_dir_contents_inner(&path, depth + 1)?;
            std::fs::remove_dir(&path)
                .map_err(|e| format!("rmdir {}: {e}", path.display()))?;
            removed += 1;
        }
    }
    Ok(removed)
}

/// Real paired iPhone record tracked by [`PairingController`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PairedDeviceRecord {
    pub address: String,
    pub name: String,
    pub connected: bool,
    pub connecting: bool,
    pub last_seen_ms: u64,
}

/// Active 6-digit Bluetooth SSP numeric comparison prompt (#28).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SspRequest {
    pub device_addr: String,
    pub device_name: String,
    pub passkey: u32,
    pub received_at_ms: u64,
}

/// Asynchronous events returned by a [`BluetoothBackend`] implementation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BtBackendEvent {
    AdapterName(String),
    PairedDevices(Vec<(String, String)>),
    /// Emitted once after BlueZ + D-Bus come up at startup with the bonded device count so
    /// zero-paired vehicles can auto-arm one bounded 120 s Discoverable+Pairable window.
    BluezReady {
        paired_count: usize,
    },
    SspConfirmRequest {
        device_addr: String,
        device_name: String,
        passkey: u32,
    },
    SspConfirmCancelled,
    Notice(String),
}

/// Hardware/OS abstraction for BlueZ SSP pairing, device connect, clear pairings, and stock reboot.
pub trait BluetoothBackend: Send {
    fn set_discoverable(&mut self, enabled: bool, timeout_s: u16);
    fn set_pairable(&mut self, enabled: bool);
    fn respond_ssp(&mut self, device_addr: &str, accepted: bool);
    fn connect_device(&mut self, device_addr: &str);
    fn disconnect_device(&mut self, device_addr: &str);
    fn forget_device(&mut self, device_addr: &str, device_name: &str);
    fn clear_all_pairings(&mut self);
    fn retry_carplay(&mut self);
    fn request_reboot_to_stock(&mut self);
    fn poll_events(&mut self) -> Vec<BtBackendEvent>;
}

/// Deterministic mock backend for macOS + Linux host unit tests.
#[cfg(test)]
#[derive(Debug, Default)]
pub struct MockBluetoothBackend {
    pub discoverable_calls: Vec<(bool, u16)>,
    pub pairable_calls: Vec<bool>,
    pub ssp_responses: Vec<(String, bool)>,
    pub connect_calls: Vec<String>,
    pub disconnect_calls: Vec<String>,
    pub forget_calls: Vec<(String, String)>,
    pub clear_pairings_calls: u32,
    pub retry_carplay_calls: u32,
    pub reboot_to_stock_calls: u32,
    pub pending_events: Vec<BtBackendEvent>,
}

#[cfg(test)]
impl BluetoothBackend for MockBluetoothBackend {
    fn set_discoverable(&mut self, enabled: bool, timeout_s: u16) {
        self.discoverable_calls.push((enabled, timeout_s));
    }

    fn set_pairable(&mut self, enabled: bool) {
        self.pairable_calls.push(enabled);
    }

    fn respond_ssp(&mut self, device_addr: &str, accepted: bool) {
        self.ssp_responses.push((device_addr.to_string(), accepted));
    }

    fn connect_device(&mut self, device_addr: &str) {
        self.connect_calls.push(device_addr.to_string());
    }

    fn disconnect_device(&mut self, device_addr: &str) {
        self.disconnect_calls.push(device_addr.to_string());
    }

    fn forget_device(&mut self, device_addr: &str, device_name: &str) {
        self.forget_calls
            .push((device_addr.to_string(), device_name.to_string()));
    }

    fn clear_all_pairings(&mut self) {
        self.clear_pairings_calls += 1;
    }

    fn retry_carplay(&mut self) {
        self.retry_carplay_calls += 1;
    }

    fn request_reboot_to_stock(&mut self) {
        self.reboot_to_stock_calls += 1;
    }

    fn poll_events(&mut self) -> Vec<BtBackendEvent> {
        std::mem::take(&mut self.pending_events)
    }
}

/// Outcome of forgetting a single paired phone via [`PairingController::forget_device`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForgetDeviceOutcome {
    /// Validated 17-char Bluetooth MAC address of the forgotten device (when available).
    pub bt_mac: Option<String>,
    /// True if the forgotten phone was connected/connecting OR was the last remaining paired phone,
    /// requiring immediate local CarPlay session teardown so pairing can resume immediately!
    pub was_active_or_last: bool,
}

/// Outcome of disconnecting an active paired phone without removing its pairing/bond
/// (Settings -> Phones `"Disconnect"`, 1-step phone switch, or pairing handoff).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DisconnectDeviceOutcome {
    /// Validated 17-char Bluetooth MAC address of the disconnected phone (when available).
    pub bt_mac: Option<String>,
    /// True if an active CarPlay session was live and must be torn down locally (`clear_bt_last: false`).
    pub was_active: bool,
}

/// Pure-Rust Bluetooth SSP pairing & device coordinator (#28 & #29).
///
/// Guarantees:
/// - 120 s bounded discoverability auto-expires to `discoverable off` + `pairable off` (#11 coex!).
/// - Active CarPlay connection (Continuity OR legacy video-only, P1-3) immediately shuts off
///   discoverability and enforces `discoverable = off` in `tick()`.
/// - `clear_all_pairings()` wipes BlueZ + runtime + GL_DATA pairings cleanly and updates Kodo.
pub struct PairingController<B: BluetoothBackend> {
    backend: B,
    bt_adapter_name: String,
    paired_devices: Vec<PairedDeviceRecord>,
    discoverable_until_ms: Option<u64>,
    post_ssp_handoff_until_ms: Option<u64>,
    pairing_expired: bool,
    carplay_live: bool,
    active_ssp: Option<SspRequest>,
    fault_reason: Option<String>,
    last_pushed_remaining_s: i32,
    startup_auto_pairing_checked: bool,
}

impl<B: BluetoothBackend> PairingController<B> {
    pub fn new(backend: B) -> Self {
        Self {
            backend,
            bt_adapter_name: DEFAULT_BT_ADAPTER_NAME.to_string(),
            paired_devices: Vec::new(),
            discoverable_until_ms: None,
            post_ssp_handoff_until_ms: None,
            pairing_expired: false,
            carplay_live: false,
            active_ssp: None,
            fault_reason: None,
            last_pushed_remaining_s: -1,
            startup_auto_pairing_checked: false,
        }
    }

    #[cfg(test)]
    pub fn backend(&self) -> &B {
        &self.backend
    }

    #[cfg(test)]
    pub fn backend_mut(&mut self) -> &mut B {
        &mut self.backend
    }

    #[cfg(test)]
    pub fn is_discoverable(&self) -> bool {
        self.discoverable_until_ms.is_some()
    }

    #[cfg(test)]
    pub fn paired_devices(&self) -> &[PairedDeviceRecord] {
        &self.paired_devices
    }

    #[cfg(test)]
    pub fn active_ssp(&self) -> Option<&SspRequest> {
        self.active_ssp.as_ref()
    }

    pub fn fault_reason(&self) -> Option<&str> {
        self.fault_reason.as_deref()
    }

    /// Begin bounded 120 s Bluetooth Discoverable + Pairable window.
    pub fn start_pairing(&mut self, now_ms: u64, engine: &mut KodoEngine) {
        self.startup_auto_pairing_checked = true;
        if self.carplay_live {
            // Preserve Issue #11 WL1285Q Wi-Fi coex whenever a live CarPlay session is active
            self.cancel_pairing(false, engine);
            return;
        }
        let until = now_ms.saturating_add(PAIRING_WINDOW_MS);
        self.discoverable_until_ms = Some(until);
        self.post_ssp_handoff_until_ms = None;
        self.pairing_expired = false;
        self.last_pushed_remaining_s = (PAIRING_WINDOW_MS / 1000) as i32;
        self.backend.set_pairable(true);
        self.backend
            .set_discoverable(true, (PAIRING_WINDOW_MS / 1000) as u16);
        engine.set_pairing_state(
            true,
            (PAIRING_WINDOW_MS / 1000) as f32,
            false,
            &self.bt_adapter_name,
        );
    }

    /// Immediately disable Bluetooth Discoverable + Pairable (WL1285Q coex #11).
    pub fn cancel_pairing(&mut self, expired: bool, engine: &mut KodoEngine) {
        let was_active = self.discoverable_until_ms.take().is_some();
        let had_handoff = self.post_ssp_handoff_until_ms.take().is_some();
        self.pairing_expired = expired;
        self.last_pushed_remaining_s = -1;
        if was_active {
            self.backend.set_discoverable(false, 0);
        }
        if was_active || had_handoff {
            self.backend.set_pairable(false);
        }
        engine.set_pairing_state(false, 0.0, expired, &self.bt_adapter_name);
    }

    /// Present a 6-digit Bluetooth SSP confirmation prompt on Kodo's Zero-Box Confirm overlay.
    pub fn inject_ssp_request(
        &mut self,
        device_addr: String,
        device_name: String,
        passkey: u32,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let clean_name = if device_name.trim().is_empty() {
            "iPhone".to_string()
        } else {
            device_name.trim().to_string()
        };
        self.active_ssp = Some(SspRequest {
            device_addr,
            device_name: clean_name.clone(),
            passkey: passkey % 1_000_000,
            received_at_ms: now_ms,
        });
        engine.handle_input(
            KodoInput::SspConfirmRequest {
                device_name: StackStr::from_str_trunc(&clean_name),
                passkey: passkey % 1_000_000,
            },
            now_s,
        );
    }

    /// Deliver the driver's Pair / Cancel response to the BlueZ SSP agent.
    pub fn respond_ssp(&mut self, accepted: bool, now_ms: u64, engine: &mut KodoEngine) {
        if let Some(req) = self.active_ssp.take() {
            self.backend.respond_ssp(&req.device_addr, accepted);
            if accepted {
                self.upsert_paired_device(&req.device_addr, &req.device_name, false, true, now_ms);
                self.sync_devices_to_kodo(engine);
                // Close Discoverable immediately to protect WL1285Q Wi-Fi (#11), while keeping
                // the BlueZ agent & Pairable window alive through the 15 s post-SSP handoff grace
                // so `Paired: yes`, `trust <MAC>`, and iAP2 `Authorize service` complete cleanly!
                let was_discoverable = self.discoverable_until_ms.take().is_some();
                self.pairing_expired = false;
                self.last_pushed_remaining_s = -1;
                if was_discoverable {
                    self.backend.set_discoverable(false, 0);
                }
                self.post_ssp_handoff_until_ms =
                    Some(now_ms.saturating_add(POST_SSP_HANDOFF_GRACE_MS));
                engine.set_pairing_state(false, 0.0, false, &self.bt_adapter_name);
            }
        }
    }

    /// Initiate 1-step connection/switch to paired phone index `idx` (disconnecting any prior
    /// in-flight connect OR any other currently connected phone without removing its bond).
    ///
    /// Returns [`Some(DisconnectDeviceOutcome)`] if another active CarPlay session was torn down so
    /// `supervisor.rs` can emit `DisconnectSession { clear_bt_last: false, bt_mac }`.
    pub fn connect_device(
        &mut self,
        idx: usize,
        engine: &mut KodoEngine,
    ) -> Option<DisconnectDeviceOutcome> {
        let dev = self.paired_devices.get(idx).cloned()?;
        let mut active_other_mac: Option<String> = None;
        let mut had_active_other = false;
        let prev_addrs: Vec<(String, bool)> = self
            .paired_devices
            .iter()
            .filter(|d| {
                (d.connecting || d.connected) && !d.address.eq_ignore_ascii_case(&dev.address)
            })
            .map(|d| (d.address.clone(), d.connected))
            .collect();
        for (prev_addr, was_conn) in prev_addrs {
            if was_conn {
                had_active_other = true;
                if active_other_mac.is_none() && is_valid_bt_mac(&prev_addr) {
                    active_other_mac = Some(prev_addr.clone());
                }
            }
            if is_valid_bt_mac(&prev_addr) {
                self.backend.disconnect_device(&prev_addr);
            }
        }
        if had_active_other || (self.carplay_live && !dev.connected) {
            had_active_other = true;
            self.carplay_live = false;
        }
        for d in &mut self.paired_devices {
            if d.address.eq_ignore_ascii_case(&dev.address) {
                d.connecting = !d.connected;
            } else {
                d.connected = false;
                d.connecting = false;
            }
        }
        if is_valid_bt_mac(&dev.address) {
            self.backend.connect_device(&dev.address);
        }
        self.sync_devices_to_kodo(engine);
        had_active_other.then_some(DisconnectDeviceOutcome {
            bt_mac: active_other_mac,
            was_active: true,
        })
    }

    /// Disconnect paired phone index `idx` (verified fail-closed against `expected_name`) WITHOUT
    /// removing its Bluetooth bond or shrinking persistent vaults (`clear_bt_last: false`).
    pub fn disconnect_device(
        &mut self,
        idx: usize,
        expected_name: &str,
        engine: &mut KodoEngine,
    ) -> Option<DisconnectDeviceOutcome> {
        let dev = self.paired_devices.get(idx).cloned()?;
        if !expected_name.is_empty()
            && StackStr::<32>::from_str_trunc(&dev.name).as_str() != expected_name
        {
            self.sync_devices_to_kodo(engine);
            return None;
        }
        let bt_mac = is_valid_bt_mac(&dev.address).then(|| dev.address.clone());
        let was_active = dev.connected || dev.connecting || self.carplay_live;
        if let Some(slot) = self.paired_devices.get_mut(idx) {
            slot.connected = false;
            slot.connecting = false;
        }
        if was_active {
            self.carplay_live = false;
        }
        if is_valid_bt_mac(&dev.address) {
            self.backend.disconnect_device(&dev.address);
        }
        self.sync_devices_to_kodo(engine);
        Some(DisconnectDeviceOutcome { bt_mac, was_active })
    }

    /// Gracefully disconnect the currently active phone (without removing its bond) when the driver
    /// explicitly initiates `"Pair Phone"` / `"Pair New Phone"` while another phone is connected,
    /// freeing WL1285Q radio coex (#11) so Bluetooth Discoverable activates cleanly.
    pub fn disconnect_active_for_handoff(
        &mut self,
        engine: &mut KodoEngine,
    ) -> Option<DisconnectDeviceOutcome> {
        if !self.carplay_live && !self.paired_devices.iter().any(|d| d.connected) {
            return None;
        }
        let mut active_mac: Option<String> = None;
        let active_addrs: Vec<String> = self
            .paired_devices
            .iter()
            .filter(|d| d.connected || d.connecting)
            .map(|d| d.address.clone())
            .collect();
        for addr in active_addrs {
            if active_mac.is_none() && is_valid_bt_mac(&addr) {
                active_mac = Some(addr.clone());
            }
            if is_valid_bt_mac(&addr) {
                self.backend.disconnect_device(&addr);
            }
        }
        for d in &mut self.paired_devices {
            d.connected = false;
            d.connecting = false;
        }
        self.carplay_live = false;
        self.sync_devices_to_kodo(engine);
        Some(DisconnectDeviceOutcome {
            bt_mac: active_mac,
            was_active: true,
        })
    }

    /// Cancel any in-flight Bluetooth connect attempt (and stop any active pairing/handoff timers).
    pub fn cancel_connect(&mut self, engine: &mut KodoEngine) {
        let connecting_addrs: Vec<String> = self
            .paired_devices
            .iter()
            .filter(|d| d.connecting)
            .map(|d| d.address.clone())
            .collect();
        for d in &mut self.paired_devices {
            d.connecting = false;
        }
        for addr in connecting_addrs {
            if is_valid_bt_mac(&addr) {
                self.backend.disconnect_device(&addr);
            }
        }
        if self.discoverable_until_ms.is_some() || self.post_ssp_handoff_until_ms.is_some() {
            self.cancel_pairing(false, engine);
        }
        self.sync_devices_to_kodo(engine);
    }

    /// Forget paired iPhone index `idx` (verified against `expected_name` to fail closed on
    /// same-frame reorder races): cancels active SSP/pairing/connect for that device, validates
    /// strict MAC before sending `disconnect`+`untrust`+`remove` to BlueZ + syncing persistent
    /// vaults, removes immediately from the list, and updates Kodo UI cleanly.
    ///
    /// Returns [`Some(ForgetDeviceOutcome)`] when a device was actually removed so `supervisor.rs`
    /// can tear down any live `carplay-rx` Wi-Fi session via `ContinuityCommand::DisconnectSession`.
    pub fn forget_device(
        &mut self,
        idx: usize,
        expected_name: &str,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> Option<ForgetDeviceOutcome> {
        let dev = self.paired_devices.get(idx).cloned()?;
        if !expected_name.is_empty()
            && StackStr::<32>::from_str_trunc(&dev.name).as_str() != expected_name
        {
            // Same-frame reorder race (e.g. CarPlay Continuity upsert promoted another device to
            // index 0 before ForgetPairedDevice drained): resync Kodo and NEVER delete wrong phone!
            self.sync_devices_to_kodo(engine);
            return None;
        }
        if let Some(ref ssp) = self.active_ssp
            && ssp.device_addr.eq_ignore_ascii_case(&dev.address)
        {
            let ssp_addr = ssp.device_addr.clone();
            self.active_ssp = None;
            if is_valid_bt_mac(&ssp_addr) {
                self.backend.respond_ssp(&ssp_addr, false);
            }
            engine.handle_input(KodoInput::SspConfirmCleared, now_s);
        }
        if self.discoverable_until_ms.is_some() || self.post_ssp_handoff_until_ms.is_some() {
            self.cancel_pairing(false, engine);
        }
        let bt_mac = is_valid_bt_mac(&dev.address).then(|| dev.address.clone());
        let was_connected = dev.connected || dev.connecting;
        self.paired_devices.remove(idx);
        let was_active_or_last = was_connected || self.paired_devices.is_empty();
        if was_active_or_last {
            // Immediately release the WL1285Q coex lock so pushing "Pair New iPhone" right after
            // Forget enables Discoverable cleanly instead of looping on "Discoverability Paused"!
            self.carplay_live = false;
        }
        if is_valid_bt_mac(&dev.address) {
            self.backend.forget_device(&dev.address, &dev.name);
        }
        self.sync_devices_to_kodo(engine);
        Some(ForgetDeviceOutcome {
            bt_mac,
            was_active_or_last,
        })
    }

    /// Wipe all paired iPhones from BlueZ + runtime + GL_DATA pairing list + Kodo UI.
    pub fn clear_all_pairings(&mut self, engine: &mut KodoEngine, now_s: f64) {
        self.startup_auto_pairing_checked = true;
        self.carplay_live = false;
        self.cancel_pairing(false, engine);
        self.active_ssp = None;
        engine.handle_input(KodoInput::SspConfirmCleared, now_s);
        self.paired_devices.clear();
        self.backend.clear_all_pairings();
        self.sync_devices_to_kodo(engine);
    }

    /// Trigger a CarPlay retry from Standby Mode 3 fault screen.
    pub fn retry_carplay(&mut self, engine: &mut KodoEngine, now_s: f64) {
        self.fault_reason = None;
        engine.handle_input(KodoInput::CarPlayFault(None), now_s);
        self.backend.retry_carplay();
    }

    /// Trigger non-blocking `greenlight-boot skip-once` + clean reboot (#29).
    /// Caller (`supervisor.rs`) and Linux worker both enforce FMVSS 111 `!reverse_engaged` (P0-1).
    pub fn request_reboot_to_stock(&mut self) {
        self.backend.request_reboot_to_stock();
    }

    /// Record real CarPlay session connectivity & device name (from Continuity OR legacy video-only, P1-3).
    pub fn on_carplay_session_state(
        &mut self,
        connected: bool,
        device_name: Option<&str>,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let was_live = self.carplay_live;
        self.carplay_live = connected;
        if connected {
            self.fault_reason = None;
            engine.handle_input(KodoInput::CarPlayFault(None), now_s);
            if self.discoverable_until_ms.is_some() || self.post_ssp_handoff_until_ms.is_some() {
                self.cancel_pairing(false, engine);
            }
            if let Some(name) = device_name.map(str::trim).filter(|s| !s.is_empty()) {
                engine.handle_input(
                    KodoInput::CarPlayDeviceName(StackStr::from_str_trunc(name)),
                    now_s,
                );
                let addr = self
                    .paired_devices
                    .iter()
                    .find(|d| d.name == name)
                    .map(|d| d.address.clone())
                    .unwrap_or_else(|| format!("carplay:{name}"));
                self.upsert_paired_device(&addr, name, true, false, now_ms);
            } else {
                for d in &mut self.paired_devices {
                    d.connecting = false;
                }
            }
        } else {
            // Always clear `connected` on session drop, but preserve an in-flight target phone's
            // `connecting = true` set by a 1-step switch (`connect_device` already cleared the old
            // phone and set `self.carplay_live = false` before `DisconnectSession` echoed back!).
            for d in &mut self.paired_devices {
                d.connected = false;
                if was_live {
                    d.connecting = false;
                }
            }
        }
        self.sync_devices_to_kodo(engine);
    }

    /// Set or clear a calm hardware / Wi-Fi / MFi fault reason.
    pub fn set_fault(&mut self, reason: Option<String>, engine: &mut KodoEngine, now_s: f64) {
        self.fault_reason = reason.filter(|s| !s.trim().is_empty());
        let kodo_fault = self.fault_reason.as_deref().map(StackStr::from_str_trunc);
        engine.handle_input(KodoInput::CarPlayFault(kodo_fault), now_s);
    }

    /// Non-blocking 60 Hz tick: drains backend events, enforces 120 s discoverability expiry +
    /// WL1285Q CarPlay coex (`discoverable = off` whenever CarPlay is live, P1-3), and expires
    /// stale unanswered 30 s SSP prompts.
    pub fn tick(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        let events = self.backend.poll_events();
        for ev in events {
            match ev {
                BtBackendEvent::AdapterName(name) => {
                    if !name.trim().is_empty() {
                        self.bt_adapter_name = name.trim().to_string();
                        let active = self.discoverable_until_ms.is_some();
                        let rem = self
                            .discoverable_until_ms
                            .map(|u| u.saturating_sub(now_ms) as f32 / 1000.0)
                            .unwrap_or(0.0);
                        engine.set_pairing_state(
                            active,
                            rem,
                            self.pairing_expired,
                            &self.bt_adapter_name,
                        );
                    }
                }
                BtBackendEvent::PairedDevices(devs) => {
                    // Authoritative reconciliation from BlueZ: update/add valid MAC records and
                    // drop stale BlueZ MAC records no longer present in the authoritative snapshot!
                    let mut next: Vec<PairedDeviceRecord> = Vec::with_capacity(devs.len());
                    for (addr, name) in devs {
                        if !is_valid_bt_mac(&addr) {
                            continue;
                        }
                        if let Some(existing) =
                            self.paired_devices.iter().find(|d| d.address == addr)
                        {
                            let mut rec = existing.clone();
                            rec.name = name;
                            next.push(rec);
                        } else {
                            next.push(PairedDeviceRecord {
                                address: addr,
                                name,
                                connected: false,
                                connecting: false,
                                last_seen_ms: now_ms,
                            });
                        }
                    }
                    // Preserve any live Continuity CarPlay pseudo-record (`carplay:*`) if not yet matched
                    for rec in &self.paired_devices {
                        if rec.address.starts_with("carplay:")
                            && !next.iter().any(|d| d.name == rec.name)
                        {
                            next.push(rec.clone());
                        }
                    }
                    self.paired_devices = next;
                    self.sync_devices_to_kodo(engine);
                }
                BtBackendEvent::BluezReady { paired_count } => {
                    if !self.startup_auto_pairing_checked {
                        self.startup_auto_pairing_checked = true;
                        if paired_count == 0
                            && self.paired_devices.is_empty()
                            && !self.carplay_live
                            && self.discoverable_until_ms.is_none()
                        {
                            self.start_pairing(now_ms, engine);
                        }
                    }
                }
                BtBackendEvent::SspConfirmRequest {
                    device_addr,
                    device_name,
                    passkey,
                } => {
                    self.inject_ssp_request(
                        device_addr,
                        device_name,
                        passkey,
                        now_ms,
                        engine,
                        now_s,
                    );
                }
                BtBackendEvent::SspConfirmCancelled => {
                    self.active_ssp = None;
                    engine.handle_input(KodoInput::SspConfirmCleared, now_s);
                }
                BtBackendEvent::Notice(msg) => {
                    if msg == BT_PAIRING_UNAVAILABLE_NOTICE && self.discoverable_until_ms.is_some()
                    {
                        self.discoverable_until_ms = None;
                        self.pairing_expired = false;
                        self.last_pushed_remaining_s = -1;
                        engine.set_pairing_state(false, 0.0, false, &self.bt_adapter_name);
                    }
                    engine.set_status_notice(Some(&msg));
                }
            }
        }

        // Enforce WL1285Q #11 coex: never leave BT discoverable/pairable while CarPlay is live (P1-3)
        if self.carplay_live
            && (self.discoverable_until_ms.is_some() || self.post_ssp_handoff_until_ms.is_some())
        {
            self.cancel_pairing(false, engine);
        }

        // Expire post-SSP trust/authorization handoff grace if CarPlay has not connected within 15 s
        if let Some(until) = self.post_ssp_handoff_until_ms
            && now_ms >= until
        {
            self.post_ssp_handoff_until_ms = None;
            if self.discoverable_until_ms.is_none() {
                self.backend.set_pairable(false);
            }
        }

        // Authoritative 120 s discoverability expiry (#11 WL1285Q scan duty cycle!)
        if let Some(until) = self.discoverable_until_ms {
            if now_ms >= until {
                self.cancel_pairing(true, engine);
            } else {
                let rem_s = ((until - now_ms).div_ceil(1000)) as i32;
                if rem_s != self.last_pushed_remaining_s {
                    self.last_pushed_remaining_s = rem_s;
                    engine.set_pairing_state(true, rem_s as f32, false, &self.bt_adapter_name);
                }
            }
        }

        // Expire unanswered SSP confirmation after 30 s (fail-closed!)
        if let Some(ref ssp) = self.active_ssp
            && now_ms.saturating_sub(ssp.received_at_ms) >= SSP_CONFIRM_TIMEOUT_MS
        {
            let addr = ssp.device_addr.clone();
            self.active_ssp = None;
            self.backend.respond_ssp(&addr, false);
            engine.handle_input(KodoInput::SspConfirmCleared, now_s);
        }
    }

    fn upsert_paired_device(
        &mut self,
        address: &str,
        name: &str,
        connected: bool,
        connecting: bool,
        now_ms: u64,
    ) {
        if connected {
            for d in &mut self.paired_devices {
                d.connected = false;
                d.connecting = false;
            }
        }
        if let Some(pos) = self.paired_devices.iter().position(|d| d.address == address) {
            let mut rec = self.paired_devices.remove(pos);
            rec.name = name.to_string();
            rec.connected = connected;
            rec.connecting = connecting;
            rec.last_seen_ms = now_ms;
            self.paired_devices.insert(0, rec);
        } else {
            self.paired_devices.insert(
                0,
                PairedDeviceRecord {
                    address: address.to_string(),
                    name: name.to_string(),
                    connected,
                    connecting,
                    last_seen_ms: now_ms,
                },
            );
        }
    }

    fn sync_devices_to_kodo(&self, engine: &mut KodoEngine) {
        let ui_list: Vec<PairedDeviceUi> = self
            .paired_devices
            .iter()
            .map(|d| PairedDeviceUi::new(&d.name, d.connected, d.connecting))
            .collect();
        engine.set_paired_devices(&ui_list);
    }
}

/// Strip ANSI CSI / OSC escape sequences from PTY `bluetoothctl` output and resolve terminal
/// `\r` carriage-return readline redraws to the latest visible segment (P1-2).
pub fn strip_ansi_escapes(s: &str) -> String {
    let mut no_ansi = String::with_capacity(s.len());
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\x1b' {
            if chars.peek() == Some(&'[') {
                chars.next();
                for ch in chars.by_ref() {
                    if ('@'..='~').contains(&ch) {
                        break;
                    }
                }
            }
        } else if c != '\x01' && c != '\x02' {
            no_ansi.push(c);
        }
    }
    // P1-2: Resolve readline `\r` line resets (e.g. `[bluetooth]# \r\x1b[K[agent] Confirm passkey ...`)
    // to the last non-empty visible segment while keeping CRLF lines (`...\r`) intact!
    no_ansi
        .rsplit('\r')
        .find(|seg| !seg.trim().is_empty())
        .unwrap_or("")
        .to_string()
}

/// Strip zero or more consecutive leading interactive `bluetoothctl` prompts (e.g.
/// `"[bluetooth]# [bluetooth]# "` or `"[Alex's iPhone]# "`) ONLY when each bracketed token
/// contains neither `'['` nor `']'` (P0-B anti-spoofing + P1-2 readline redraw safety!).
/// Prevents `[NEW] Device AA:BB:CC:DD:EE:FF x]# [agent] Confirm passkey 123456 (yes/no):`
/// from stripping across `']'` into a forged SSP confirmation!
fn strip_leading_bt_prompt(mut s: &str) -> &str {
    loop {
        let trimmed = s.trim_start();
        let Some(rest) = trimmed.strip_prefix('[') else {
            return trimmed;
        };
        let Some(end) = rest.find("]# ") else {
            return trimmed;
        };
        let inside = &rest[..end];
        if inside.contains(']') || inside.contains('[') {
            return trimmed;
        }
        s = &rest[end + 3..];
    }
}

/// Strictly parse a BlueZ `bluetoothctl` SSP numeric confirmation prompt into a 6-digit passkey
/// (`0..=999_999`) without allowing device-name spoofing (P0-3a):
/// - Requires exact prefix `"[agent] Confirm passkey "` (after stripping ANSI & optional leading
///   `"[...]# "` prompt).
/// - Requires strictly **6 contiguous ASCII digits** (`"482910"`), followed immediately by
///   `" (yes/no)"` (with optional trailing `":"`).
/// - Rejects `[NEW] Device ... Confirm passkey 123456 (yes/no)` and non-contiguous digit mixes!
pub fn parse_bluetoothctl_ssp_passkey(line: &str) -> Option<u32> {
    let clean = strip_ansi_escapes(line);
    let body = strip_leading_bt_prompt(&clean).trim_end();
    let rest = body.strip_prefix("[agent] Confirm passkey ")?;
    let bytes = rest.as_bytes();
    if bytes.len() < 6 || !bytes[..6].iter().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let after = &rest[6..];
    if after != " (yes/no)" && after != " (yes/no):" {
        return None;
    }
    rest[..6].parse::<u32>().ok()
}

/// Strictly detect BlueZ `bluetoothctl` service/connection authorization prompts (e.g. incoming
/// Apple iAP2 CarPlay RFCOMM UUID `00000000-deca-fade-deca-deafdecacaff`) without allowing
/// device-name spoofing:
/// - `"[agent] Authorize service <uuid> (yes/no):"`
/// - `"[agent] Request authorization (yes/no):"`
pub fn is_bluetoothctl_authorize_prompt(line: &str) -> bool {
    let clean = strip_ansi_escapes(line);
    let body = strip_leading_bt_prompt(&clean).trim();
    if let Some(rest) = body.strip_prefix("[agent] Authorize service ") {
        let rest = rest
            .strip_suffix(" (yes/no):")
            .or_else(|| rest.strip_suffix(" (yes/no)"));
        return rest.is_some_and(|svc| !svc.trim().is_empty());
    }
    matches!(
        body,
        "[agent] Request authorization (yes/no)" | "[agent] Request authorization (yes/no):"
    )
}

/// Build a sanitized `trust <MAC>` command for `bluetoothctl` (strictly validates 17-char MAC).
pub fn format_bluetoothctl_trust_cmd(addr: &str) -> Option<String> {
    is_valid_bt_mac(addr).then(|| format!("trust {addr}"))
}

/// Build the `bluetoothctl` commands emitted when the driver accepts an SSP passkey:
/// `"yes"` followed immediately by `"trust <MAC>"` when a valid peer MAC is known.
pub fn build_post_ssp_accept_cmds(addr: &str) -> Vec<String> {
    let mut cmds = vec!["yes".to_string()];
    if let Some(trust) = format_bluetoothctl_trust_cmd(addr) {
        cmds.push(trust);
    }
    cmds
}

/// Build strictly validated `bluetoothctl` command sequence to disconnect, untrust, and remove a
/// paired device. Returns empty `Vec` on any non-MAC input to eliminate stdin/argv injection.
pub fn build_forget_device_cmds(addr: &str) -> Vec<String> {
    if !is_valid_bt_mac(addr) {
        return Vec::new();
    }
    vec![
        format!("disconnect {addr}"),
        format!("untrust {addr}"),
        format!("remove {addr}"),
    ]
}

/// Build strictly validated `bluetoothctl` disconnect command (`None` on any non-MAC input).
pub fn build_disconnect_device_cmd(addr: &str) -> Option<String> {
    is_valid_bt_mac(addr).then(|| format!("disconnect {addr}"))
}

fn should_log_bluez_pty_line(line: &str) -> bool {
    let body = strip_leading_bt_prompt(line).trim();
    body.contains("[agent]")
        || body.contains("Agent registered")
        || body.contains("Failed to register")
        || body.contains("Changing discoverable")
        || body.contains("Changing pairable")
        || body.contains("Discoverable:")
        || body.contains("Paired:")
        || body.contains("Trusted:")
        || body.contains("Connected:")
        || body.contains("Authorize")
        || body.contains("Failed")
        || body.starts_with("[NEW] Controller ")
        || body.starts_with("[NEW] Device ")
}

/// Pure-Rust startup readiness, pacing, and retry gate for BlueZ 5.66
/// `bluetoothctl --agent NoInputNoOutput` PTY sessions.
///
/// - Holds ALL commands (`default-agent`, `power on`, `system-alias`, `pairable on`) until
///   `bluetoothctl` prints `"Agent registered"` (preventing the T+0 ms `"Waiting to connect to
///   bluetoothd..."` -> `"Failed to register agent object"` race), with a bounded 2 s fallback.
/// - Paces `discoverable-timeout` + `discoverable on` strictly AFTER `"Changing pairable on
///   succeeded"` (or a 300 ms timer if already pairable) instead of blasting them in the same
///   0-ms startup burst as `power on`/`pairable on` (preventing WL1285Q `HCI_Write_Current_IAC_LAP
///   -EINVAL`).
/// - Retries `"Failed to set discoverable on"` / `"Failed to set pairable on"` up to
///   [`BLUEZ_MODE_MAX_RETRIES`] times with [`BLUEZ_MODE_RETRY_BACKOFF_MS`] backoff while the
///   corresponding desired mode remains enabled, cancelling immediately on success or disable.
#[derive(Debug, Clone)]
pub struct BluezSessionInitGate {
    spawned_at_ms: u64,
    init_sent: bool,
    controller_rearmed: bool,
    agent_failed: bool,
    pending_discoverable_at_ms: Option<u64>,
    discoverable_retry_at_ms: Option<u64>,
    discoverable_retries_used: u8,
    pairable_retry_at_ms: Option<u64>,
    pairable_retries_used: u8,
}

impl BluezSessionInitGate {
    pub const fn new(spawned_at_ms: u64) -> Self {
        Self {
            spawned_at_ms,
            init_sent: false,
            controller_rearmed: false,
            agent_failed: false,
            pending_discoverable_at_ms: None,
            discoverable_retry_at_ms: None,
            discoverable_retries_used: 0,
            pairable_retry_at_ms: None,
            pairable_retries_used: 0,
        }
    }

    pub const fn is_ready(&self) -> bool {
        self.init_sent
    }

    pub const fn agent_failed(&self) -> bool {
        self.agent_failed
    }

    pub const fn discoverable_retries_used(&self) -> u8 {
        self.discoverable_retries_used
    }

    pub const fn pairable_retries_used(&self) -> u8 {
        self.pairable_retries_used
    }

    fn build_discoverable_cmds(timeout_s: u16) -> Vec<String> {
        vec![
            format!("discoverable-timeout {timeout_s}"),
            "discoverable on".to_string(),
        ]
    }

    fn build_init_and_mode_cmds(
        &mut self,
        now_ms: u64,
        discoverable_on: bool,
        pairable_on: bool,
    ) -> Vec<String> {
        let mut cmds: Vec<String> = BLUEZ_SESSION_INIT_CMDS
            .iter()
            .map(|c| (*c).to_string())
            .collect();
        self.discoverable_retry_at_ms = None;
        self.discoverable_retries_used = 0;
        self.pairable_retry_at_ms = None;
        self.pairable_retries_used = 0;
        if discoverable_on || pairable_on {
            cmds.push("pairable on".to_string());
        }
        self.pending_discoverable_at_ms = discoverable_on
            .then_some(now_ms.saturating_add(BLUEZ_DISCOVERABLE_PACE_MS));
        cmds
    }

    /// Runtime mode update once the PTY session is already ready (`is_ready() == true`).
    /// Keeps `discoverable on` paced behind `pairable on` and resets/cancels retry timers cleanly.
    pub fn on_set_discoverable(&mut self, enabled: bool, now_ms: u64) -> Vec<String> {
        self.discoverable_retry_at_ms = None;
        self.discoverable_retries_used = 0;
        if enabled {
            self.pairable_retry_at_ms = None;
            self.pairable_retries_used = 0;
            self.pending_discoverable_at_ms =
                Some(now_ms.saturating_add(BLUEZ_DISCOVERABLE_PACE_MS));
            vec!["pairable on".to_string()]
        } else {
            self.pending_discoverable_at_ms = None;
            vec!["discoverable off".to_string()]
        }
    }

    /// Runtime pairable mode update once the PTY session is already ready (`is_ready() == true`).
    pub fn on_set_pairable(&mut self, enabled: bool) -> Vec<String> {
        self.pairable_retry_at_ms = None;
        self.pairable_retries_used = 0;
        vec![if enabled {
            "pairable on"
        } else {
            "pairable off"
        }
        .to_string()]
    }

    pub fn on_pty_line(
        &mut self,
        line: &str,
        now_ms: u64,
        discoverable_on: bool,
        pairable_on: bool,
        timeout_s: u16,
    ) -> Vec<String> {
        let clean = strip_ansi_escapes(line);
        let body = strip_leading_bt_prompt(&clean).trim();

        if body.contains("Failed to register agent") {
            self.agent_failed = true;
            return Vec::new();
        }
        if !self.init_sent && body.contains("Agent registered") {
            self.init_sent = true;
            return self.build_init_and_mode_cmds(now_ms, discoverable_on, pairable_on);
        }
        if self.init_sent
            && !self.controller_rearmed
            && body.starts_with("[NEW] Controller ")
        {
            self.controller_rearmed = true;
            self.discoverable_retry_at_ms = None;
            self.discoverable_retries_used = 0;
            self.pairable_retry_at_ms = None;
            self.pairable_retries_used = 0;
            let mut cmds = vec![
                "default-agent".to_string(),
                "power on".to_string(),
                "system-alias \"Mazda Greenlight\"".to_string(),
            ];
            if discoverable_on || pairable_on {
                cmds.push("pairable on".to_string());
            }
            self.pending_discoverable_at_ms = discoverable_on
                .then_some(now_ms.saturating_add(BLUEZ_DISCOVERABLE_PACE_MS));
            return cmds;
        }
        if body.contains("Changing discoverable on succeeded")
            || body.contains("Discoverable: yes")
        {
            self.pending_discoverable_at_ms = None;
            self.discoverable_retry_at_ms = None;
            self.discoverable_retries_used = 0;
            return Vec::new();
        }
        if body.contains("Changing pairable on succeeded") {
            self.pairable_retry_at_ms = None;
            self.pairable_retries_used = 0;
            if self.pending_discoverable_at_ms.take().is_some() && discoverable_on {
                return Self::build_discoverable_cmds(timeout_s);
            }
            return Vec::new();
        }
        if body.contains("Pairable: yes") {
            self.pairable_retry_at_ms = None;
            self.pairable_retries_used = 0;
            return Vec::new();
        }
        if body.contains("Failed to set discoverable on") {
            self.pending_discoverable_at_ms = None;
            if discoverable_on && self.discoverable_retries_used < BLUEZ_MODE_MAX_RETRIES {
                self.discoverable_retry_at_ms =
                    Some(now_ms.saturating_add(BLUEZ_MODE_RETRY_BACKOFF_MS));
            } else {
                self.discoverable_retry_at_ms = None;
            }
            return Vec::new();
        }
        if body.contains("Failed to set pairable on") {
            self.pending_discoverable_at_ms = None;
            if (pairable_on || discoverable_on) && self.pairable_retries_used < BLUEZ_MODE_MAX_RETRIES
            {
                self.pairable_retry_at_ms =
                    Some(now_ms.saturating_add(BLUEZ_MODE_RETRY_BACKOFF_MS));
            } else {
                self.pairable_retry_at_ms = None;
            }
            return Vec::new();
        }
        Vec::new()
    }

    pub fn on_tick(
        &mut self,
        now_ms: u64,
        discoverable_on: bool,
        pairable_on: bool,
        timeout_s: u16,
    ) -> Vec<String> {
        if !discoverable_on {
            self.pending_discoverable_at_ms = None;
            self.discoverable_retry_at_ms = None;
            self.discoverable_retries_used = 0;
        }
        if !pairable_on && !discoverable_on {
            self.pairable_retry_at_ms = None;
            self.pairable_retries_used = 0;
        }
        if !self.init_sent {
            if now_ms.saturating_sub(self.spawned_at_ms) >= BLUEZ_AGENT_READY_FALLBACK_MS {
                self.init_sent = true;
                return self.build_init_and_mode_cmds(now_ms, discoverable_on, pairable_on);
            }
            return Vec::new();
        }
        let mut cmds = Vec::new();
        if let Some(due) = self.pairable_retry_at_ms
            && now_ms >= due
        {
            self.pairable_retry_at_ms = None;
            if (pairable_on || discoverable_on)
                && self.pairable_retries_used < BLUEZ_MODE_MAX_RETRIES
            {
                self.pairable_retries_used = self.pairable_retries_used.saturating_add(1);
                cmds.push("pairable on".to_string());
                if discoverable_on {
                    self.pending_discoverable_at_ms =
                        Some(now_ms.saturating_add(BLUEZ_DISCOVERABLE_PACE_MS));
                }
            }
        }
        if let Some(due) = self.pending_discoverable_at_ms
            && now_ms >= due
        {
            self.pending_discoverable_at_ms = None;
            if discoverable_on {
                cmds.extend(Self::build_discoverable_cmds(timeout_s));
            }
        }
        if let Some(due) = self.discoverable_retry_at_ms
            && now_ms >= due
        {
            self.discoverable_retry_at_ms = None;
            if discoverable_on && self.discoverable_retries_used < BLUEZ_MODE_MAX_RETRIES {
                self.discoverable_retries_used = self.discoverable_retries_used.saturating_add(1);
                cmds.extend(Self::build_discoverable_cmds(timeout_s));
            }
        }
        cmds
    }
}

/// Structured device lifecycle events parsed from `bluetoothctl` PTY output (P0-3b).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BtDeviceEvent {
    /// Static `devices Paired` listing: `"Device AA:BB:CC:DD:EE:FF Name"`
    Listed { addr: String, name: String },
    /// Live discovery / incoming pairing: `"[NEW] Device AA:BB:CC:DD:EE:FF Name"`
    Added { addr: String, name: String },
    /// Device removed: `"[DEL] Device AA:BB:CC:DD:EE:FF ..."`
    Removed { addr: String },
    /// Device renamed: `"[CHG] Device AA:BB:CC:DD:EE:FF Name: ..."` / `"Alias: ..."`
    ChangedName { addr: String, name: String },
    /// Device paired state changed: `"[CHG] Device AA:BB:CC:DD:EE:FF Paired: yes|no"`
    PairedChanged { addr: String, paired: bool },
}

/// Parse structured BlueZ `bluetoothctl` device lines (`Device`, `[NEW]`, `[DEL]`, `[CHG]`) with
/// strict 17-char hex MAC validation (P0-3b, P1-2).
pub fn parse_bluetoothctl_device_event(line: &str) -> Option<BtDeviceEvent> {
    let clean = strip_ansi_escapes(line);
    let body = strip_leading_bt_prompt(&clean).trim();

    if let Some(rest) = body.strip_prefix("Device ") {
        let mut parts = rest.splitn(2, ' ');
        let addr = parts.next()?.trim();
        let name = parts.next()?.trim();
        if is_valid_bt_mac(addr) && !name.is_empty() {
            return Some(BtDeviceEvent::Listed {
                addr: addr.to_string(),
                name: name.to_string(),
            });
        }
        return None;
    }

    if let Some(rest) = body.strip_prefix("[NEW] Device ") {
        let mut parts = rest.splitn(2, ' ');
        let addr = parts.next()?.trim();
        let name = parts.next()?.trim();
        if is_valid_bt_mac(addr) && !name.is_empty() {
            return Some(BtDeviceEvent::Added {
                addr: addr.to_string(),
                name: name.to_string(),
            });
        }
        return None;
    }

    if let Some(rest) = body.strip_prefix("[DEL] Device ") {
        let addr = rest.split_whitespace().next()?;
        if is_valid_bt_mac(addr) {
            return Some(BtDeviceEvent::Removed {
                addr: addr.to_string(),
            });
        }
        return None;
    }

    if let Some(rest) = body.strip_prefix("[CHG] Device ") {
        let mut parts = rest.splitn(2, ' ');
        let addr = parts.next()?.trim();
        let tail = parts.next()?.trim();
        if !is_valid_bt_mac(addr) {
            return None;
        }
        if let Some(val) = tail.strip_prefix("Paired:") {
            let v = val.trim();
            if v == "yes" {
                return Some(BtDeviceEvent::PairedChanged {
                    addr: addr.to_string(),
                    paired: true,
                });
            } else if v == "no" {
                return Some(BtDeviceEvent::PairedChanged {
                    addr: addr.to_string(),
                    paired: false,
                });
            }
        } else if let Some(name) = tail
            .strip_prefix("Alias:")
            .or_else(|| tail.strip_prefix("Name:"))
            .map(str::trim)
            .filter(|n| !n.is_empty())
        {
            return Some(BtDeviceEvent::ChangedName {
                addr: addr.to_string(),
                name: name.to_string(),
            });
        }
    }

    None
}

/// Incremental PTY byte-stream scanner (P0-2a): emits both `\n`-terminated lines AND interactive
/// BlueZ SSP prompts (`"[agent] Confirm passkey XXXXXX (yes/no): "`) that arrive WITHOUT a
/// trailing newline, preventing the `BufReader::read_line` deadlock!
#[derive(Debug, Default)]
pub struct PtyPromptScanner {
    pending: String,
}

impl PtyPromptScanner {
    const MAX_PENDING_BYTES: usize = 4096;

    pub fn new() -> Self {
        Self {
            pending: String::with_capacity(256),
        }
    }

    pub fn clear(&mut self) {
        self.pending.clear();
    }

    pub fn feed_bytes(&mut self, chunk: &[u8]) -> Vec<String> {
        let mut emitted = Vec::new();
        let text = String::from_utf8_lossy(chunk);
        self.pending.push_str(&text);

        // Drain all complete '\n'-delimited lines first
        while let Some(nl) = self.pending.find('\n') {
            let line: String = self.pending.drain(..=nl).collect();
            let clean = strip_ansi_escapes(&line);
            let trimmed = clean.trim_end_matches('\n').trim();
            if !trimmed.is_empty() {
                emitted.push(trimmed.to_string());
            }
        }

        // Check incomplete tail for a non-newline interactive SSP prompt (`(yes/no):`)!
        // Require the trailing `:` so chunk boundaries splitting `(yes/no)` and `: ` never leave
        // `: ` stranded in `self.pending` (P1-2).
        if !self.pending.is_empty() {
            let clean_tail = strip_ansi_escapes(&self.pending);
            let trimmed_tail = clean_tail.trim();
            if trimmed_tail.ends_with("(yes/no):")
                && (parse_bluetoothctl_ssp_passkey(trimmed_tail).is_some()
                    || is_bluetoothctl_authorize_prompt(trimmed_tail))
            {
                emitted.push(trimmed_tail.to_string());
                self.pending.clear();
            } else if self.pending.len() > Self::MAX_PENDING_BYTES {
                // Bounded memory guard: keep only the newest 512 bytes on runaway prompt noise
                let keep_from = self.pending.len() - 512;
                let mut boundary = keep_from;
                while boundary < self.pending.len() && !self.pending.is_char_boundary(boundary) {
                    boundary += 1;
                }
                self.pending.drain(..boundary);
            }
        }

        emitted
    }
}

/// Read a bounded regular file without following symlinks (`O_NOFOLLOW | O_CLOEXEC` on Unix).
fn read_bounded_regular_file_nofollow(path: &Path, max_bytes: usize) -> Option<String> {
    use std::io::Read;
    let mut opts = std::fs::OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC);
    }
    let f = opts.open(path).ok()?;
    let meta = f.metadata().ok()?;
    if !meta.is_file() {
        return None;
    }
    let mut buf = Vec::with_capacity((meta.len() as usize).min(max_bytes));
    f.take(max_bytes as u64).read_to_end(&mut buf).ok()?;
    Some(String::from_utf8_lossy(&buf).into_owned())
}

/// Pure-Rust, symlink-safe scanner for BlueZ `/var/lib/bluetooth/<ADAPTER>/<PEER>/info` & `settings`.
/// Hydrates adapter alias and bonded devices at boot with ZERO subprocesses so `bluetoothctl`
/// stays strictly lazy (spawned only on explicit pairing / connect actions).
pub fn scan_bluez_paired_devices_dir(root: &Path) -> (Option<String>, Vec<(String, String)>) {
    const MAX_BLUEZ_INI_BYTES: usize = 16_384;
    let Ok(root_meta) = std::fs::symlink_metadata(root) else {
        return (None, Vec::new());
    };
    if !root_meta.file_type().is_dir() {
        return (None, Vec::new());
    }

    let mut adapters: Vec<String> = Vec::new();
    if let Ok(entries) = std::fs::read_dir(root) {
        for entry in entries.flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            if is_valid_bt_mac(&name) {
                adapters.push(name);
            }
        }
    }
    adapters.sort();

    let mut adapter_alias: Option<String> = None;
    let mut paired: Vec<(String, String)> = Vec::new();

    for adapter in adapters {
        let adapter_dir = root.join(&adapter);
        let Ok(ameta) = std::fs::symlink_metadata(&adapter_dir) else {
            continue;
        };
        if !ameta.file_type().is_dir() {
            continue;
        }

        if adapter_alias.is_none()
            && let Some(settings) =
                read_bounded_regular_file_nofollow(&adapter_dir.join("settings"), MAX_BLUEZ_INI_BYTES)
        {
            let mut in_general = false;
            for raw_line in settings.lines() {
                let line = raw_line.trim();
                if line.starts_with('[') && line.ends_with(']') {
                    in_general = line == "[General]";
                } else if in_general
                    && let Some(val) = line.strip_prefix("Alias=")
                {
                    let alias = val.trim();
                    if !alias.is_empty() {
                        adapter_alias = Some(alias.to_string());
                        break;
                    }
                }
            }
        }

        let mut peers: Vec<String> = Vec::new();
        if let Ok(entries) = std::fs::read_dir(&adapter_dir) {
            for entry in entries.flatten() {
                let name = entry.file_name().to_string_lossy().into_owned();
                if is_valid_bt_mac(&name) {
                    peers.push(name);
                }
            }
        }
        peers.sort();

        for peer in peers {
            let peer_dir = adapter_dir.join(&peer);
            let Ok(pmeta) = std::fs::symlink_metadata(&peer_dir) else {
                continue;
            };
            if !pmeta.file_type().is_dir() {
                continue;
            }
            let Some(info) =
                read_bounded_regular_file_nofollow(&peer_dir.join("info"), MAX_BLUEZ_INI_BYTES)
            else {
                continue;
            };
            let mut section = "";
            let mut has_bond_key = false;
            let mut name_opt: Option<String> = None;
            let mut alias_opt: Option<String> = None;
            for raw_line in info.lines() {
                let line = raw_line.trim();
                if line.starts_with('[') && line.ends_with(']') {
                    section = &line[1..line.len() - 1];
                    if matches!(
                        section,
                        "LinkKey"
                            | "LongTermKey"
                            | "SlaveLongTermKey"
                            | "PeripheralLongTermKey"
                    ) {
                        has_bond_key = true;
                    }
                } else if section == "General" {
                    if let Some(val) = line.strip_prefix("Name=") {
                        let n = val.trim();
                        if !n.is_empty() {
                            name_opt = Some(n.to_string());
                        }
                    } else if let Some(val) = line.strip_prefix("Alias=") {
                        let a = val.trim();
                        if !a.is_empty() {
                            alias_opt = Some(a.to_string());
                        }
                    }
                }
            }
            if !has_bond_key {
                continue;
            }
            let addr = peer.to_ascii_uppercase();
            let display_name = name_opt
                .or(alias_opt)
                .unwrap_or_else(|| "iPhone".to_string());
            if !paired.iter().any(|(a, _)| a == &addr) {
                paired.push((addr, display_name));
            }
        }
    }

    (adapter_alias, paired)
}

// ============================================================================
// Linux Runtime Non-Blocking PTY BlueZ SSP + Safe Stock Mazda Recovery Worker
// ============================================================================

#[cfg(target_os = "linux")]
pub mod linux_bluez {
    use super::*;
    use crate::persistence::PersistRuntime;
    use crate::reverse_gpio::DualSourceReverse;
    use std::ffi::{CStr, CString};
    use std::fs::File;
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::{FromRawFd, RawFd};
    use std::process::{Child, Command, ExitStatus, Output, Stdio};
    use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender};
    use std::sync::Arc;
    use std::thread;
    use std::time::{Duration, Instant};

    const SUBPROCESS_TIMEOUT: Duration = Duration::from_secs(3);
    const SKIP_ONCE_TIMEOUT: Duration = Duration::from_secs(5);

    enum WorkerCmd {
        SetDiscoverable(bool, u16),
        SetPairable(bool),
        RespondSsp(String, bool),
        Connect(String),
        Disconnect(String),
        ForgetDevice { addr: String, name: String },
        ClearAllPairings,
        RetryCarPlay,
        RebootToStock,
    }

    /// Non-blocking Linux BlueZ PTY `DisplayYesNo` SSP agent + FMVSS 111 Stock Mazda recovery worker.
    /// Guarantees ZERO subprocess spawning or blocking I/O on the 60 Hz compositor thread!
    pub struct LinuxBluezBackend {
        cmd_tx: SyncSender<WorkerCmd>,
        ev_rx: Receiver<BtBackendEvent>,
    }

    impl LinuxBluezBackend {
        pub fn spawn(
            reverse_guard: Arc<DualSourceReverse>,
            persist_rt: Arc<PersistRuntime>,
        ) -> Self {
            let (cmd_tx, cmd_rx) = mpsc::sync_channel::<WorkerCmd>(32);
            let (ev_tx, ev_rx) = mpsc::sync_channel::<BtBackendEvent>(32);

            thread::spawn(move || {
                // Note (#27): `/run/greenlight/wifi-psk` and `GL_DATA` PSK persistence are owned
                // exclusively by `PersistRuntime::EnsureWifiPsk` + `/init` (`greenlight-persist
                // wifi-psk` under `.wifi-psk.lock`), so this worker never writes PSK files!
                run_bluez_worker(cmd_rx, ev_tx, reverse_guard, persist_rt);
            });

            Self { cmd_tx, ev_rx }
        }
    }

    impl BluetoothBackend for LinuxBluezBackend {
        fn set_discoverable(&mut self, enabled: bool, timeout_s: u16) {
            let _ = self
                .cmd_tx
                .try_send(WorkerCmd::SetDiscoverable(enabled, timeout_s));
        }

        fn set_pairable(&mut self, enabled: bool) {
            let _ = self.cmd_tx.try_send(WorkerCmd::SetPairable(enabled));
        }

        fn respond_ssp(&mut self, device_addr: &str, accepted: bool) {
            let _ = self
                .cmd_tx
                .try_send(WorkerCmd::RespondSsp(device_addr.to_string(), accepted));
        }

        fn connect_device(&mut self, device_addr: &str) {
            if is_valid_bt_mac(device_addr) {
                let _ = self
                    .cmd_tx
                    .try_send(WorkerCmd::Connect(device_addr.to_string()));
            }
        }

        fn disconnect_device(&mut self, device_addr: &str) {
            if is_valid_bt_mac(device_addr) {
                let _ = self
                    .cmd_tx
                    .try_send(WorkerCmd::Disconnect(device_addr.to_string()));
            }
        }

        fn forget_device(&mut self, device_addr: &str, device_name: &str) {
            if is_valid_bt_mac(device_addr) {
                let _ = self.cmd_tx.try_send(WorkerCmd::ForgetDevice {
                    addr: device_addr.to_string(),
                    name: device_name.to_string(),
                });
            }
        }

        fn clear_all_pairings(&mut self) {
            let _ = self.cmd_tx.try_send(WorkerCmd::ClearAllPairings);
        }

        fn retry_carplay(&mut self) {
            let _ = self.cmd_tx.try_send(WorkerCmd::RetryCarPlay);
        }

        fn request_reboot_to_stock(&mut self) {
            let _ = self.cmd_tx.try_send(WorkerCmd::RebootToStock);
        }

        fn poll_events(&mut self) -> Vec<BtBackendEvent> {
            let mut out = Vec::new();
            while let Ok(ev) = self.ev_rx.try_recv() {
                out.push(ev);
            }
            out
        }
    }

    fn find_binary(candidates: &[&str]) -> Option<String> {
        for &path in candidates {
            if Path::new(path).exists() {
                return Some(path.to_string());
            }
        }
        None
    }

    /// Run a subprocess with a strict wall-clock timeout; kills + reaps on expiry so the worker
    /// thread NEVER hangs or leaks zombies (P1-2).
    fn run_status_with_timeout(
        cmd: &mut Command,
        timeout: Duration,
    ) -> Result<ExitStatus, String> {
        cmd.stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let mut child = cmd.spawn().map_err(|e| format!("spawn failed: {e}"))?;
        let deadline = Instant::now() + timeout;
        loop {
            match child.try_wait() {
                Ok(Some(st)) => return Ok(st),
                Ok(None) => {
                    if Instant::now() >= deadline {
                        let _ = child.kill();
                        let _ = child.wait();
                        return Err("subprocess timed out".to_string());
                    }
                    thread::sleep(Duration::from_millis(20));
                }
                Err(e) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(format!("try_wait failed: {e}"));
                }
            }
        }
    }

    /// Run a subprocess capturing stdout with a bounded timeout (P1-2).
    fn run_output_with_timeout(cmd: &mut Command, timeout: Duration) -> Result<Output, String> {
        cmd.stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null());
        let mut child = cmd.spawn().map_err(|e| format!("spawn failed: {e}"))?;
        let stdout_pipe = child.stdout.take();
        let reader_handle = thread::spawn(move || {
            let mut buf = Vec::new();
            if let Some(mut out) = stdout_pipe {
                let mut tmp = [0u8; 512];
                while buf.len() < 65_536 {
                    match out.read(&mut tmp) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => buf.extend_from_slice(&tmp[..n]),
                    }
                }
            }
            buf
        });

        let deadline = Instant::now() + timeout;
        let status = loop {
            match child.try_wait() {
                Ok(Some(st)) => break st,
                Ok(None) => {
                    if Instant::now() >= deadline {
                        let _ = child.kill();
                        let _ = child.wait();
                        let _ = reader_handle.join();
                        return Err("subprocess timed out".to_string());
                    }
                    thread::sleep(Duration::from_millis(20));
                }
                Err(e) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    let _ = reader_handle.join();
                    return Err(format!("try_wait failed: {e}"));
                }
            }
        };
        let stdout = reader_handle.join().unwrap_or_default();
        Ok(Output {
            status,
            stdout,
            stderr: Vec::new(),
        })
    }

    /// Locate a removable `/dev/sd[a-z][0-9]+` FAT32/FAT16 `CMUBOOT` partition using pure-Rust
    /// 512-byte BPB sector inspection (ZERO `blkid` dependency, matching `lib-runtime.sh:363-381`,
    /// never touching internal `mmcblk*`/`mtd*`/`ecspi1`/`gpmi`/`usdhc3`/`usdhc4`, P0-A).
    fn find_cmuboot_removable_device() -> Option<String> {
        let mut candidates: Vec<String> = Vec::new();
        let entries = std::fs::read_dir("/dev").ok()?;
        for entry in entries.flatten() {
            let name = entry.file_name();
            let name_str = name.to_string_lossy();
            let dev = format!("/dev/{name_str}");
            if is_safe_removable_vfat_device(&dev, "vfat") {
                candidates.push(dev);
            }
        }
        candidates.sort();

        for dev in candidates {
            if !is_removable_sd_block(&dev) {
                continue;
            }
            let Ok(mut f) = std::fs::OpenOptions::new()
                .read(true)
                .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
                .open(&dev)
            else {
                continue;
            };
            let mut sector = [0u8; 512];
            if f.read_exact(&mut sector).is_ok()
                && parse_fat_bpb_volume_label(&sector).as_deref() == Some("CMUBOOT")
            {
                return Some(dev);
            }
        }
        None
    }

    fn is_removable_sd_block(dev: &str) -> bool {
        let Some(name) = dev.strip_prefix("/dev/") else {
            return false;
        };
        let base: String = name.chars().take_while(|c| !c.is_ascii_digit()).collect();
        if !base.starts_with("sd") || base.len() < 3 {
            return false;
        }
        let rem_txt = std::fs::read_to_string(format!("/sys/block/{base}/removable")).ok();
        let realpath = std::fs::canonicalize(format!("/sys/block/{base}"))
            .ok()
            .map(|p| p.to_string_lossy().into_owned());
        is_safe_removable_sd_sysfs(rem_txt.as_deref(), realpath.as_deref())
    }

    /// Execute safe 1-tap Reboot to Stock Mazda (P0-1, P0-A):
    /// 1. Direct FMVSS 111 `DualSourceReverse` interlock check (refuses reboot while Reverse is engaged!).
    /// 2. Verify/mount removable FAT32 `CMUBOOT` RW at `boot_dir` via pure-Rust BPB scan (zero `blkid`)
    ///    and hardened mount flags (`rw,noatime,sync,nosuid,nodev,noexec`), verifying `cmu-boot.toml`!
    /// 3. Run `greenlight-boot skip-once --boot-dir <boot_dir>` (bounded 5 s timeout).
    /// 4. `sync()` + remount RO + `umount` (if we mounted) — aborts reboot on any failure!
    /// 5. Run `greenlight-persist quiesce` if installed (flushes & RO-remounts `GL_DATA`).
    /// 6. Final `sync()` + final FMVSS 111 `DualSourceReverse` check -> clean reboot (SysV or BusyBox).
    fn execute_reboot_to_stock(
        ev_tx: &SyncSender<BtBackendEvent>,
        reverse_guard: &Arc<DualSourceReverse>,
        persist_rt: &Arc<PersistRuntime>,
    ) {
        if reverse_guard.is_effective_reverse() {
            gl_warn!("GREENLIGHT_REBOOT_STOCK_BLOCKED: FMVSS 111 Reverse gear engaged");
            let _ = ev_tx.try_send(BtBackendEvent::Notice(
                "Cannot Reboot While in Reverse".to_string(),
            ));
            return;
        }

        let boot_bin = find_binary(&[
            "/bin/greenlight-boot",
            "/usr/bin/greenlight-boot",
            "/sbin/greenlight-boot",
            "/usr/local/bin/greenlight-boot",
        ]);
        let Some(bin) = boot_bin else {
            gl_warn!("GREENLIGHT_REBOOT_STOCK_UNAVAILABLE: greenlight-boot not installed");
            let _ = ev_tx.try_send(BtBackendEvent::Notice(
                "Stock Mazda Boot Unavailable".to_string(),
            ));
            return;
        };

        let mount_bin = find_binary(&["/bin/mount", "/sbin/mount", "/usr/bin/mount"]);
        let umount_bin = find_binary(&["/bin/umount", "/sbin/umount", "/usr/bin/umount"]);
        let (Some(mount_bin), Some(umount_bin)) = (mount_bin, umount_bin) else {
            gl_warn!("GREENLIGHT_REBOOT_STOCK_ERR: mount/umount missing");
            let _ = ev_tx.try_send(BtBackendEvent::Notice(
                "Stock Mazda Boot Unavailable".to_string(),
            ));
            return;
        };

        let boot_dir = std::env::var("GREENLIGHT_BOOT_DIR")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "/mnt/cmuboot".to_string());

        let proc_mounts = std::fs::read_to_string("/proc/mounts").unwrap_or_default();
        let mut we_mounted = false;
        let mut remounted_rw = false;

        if let Some((dev, fstype, is_ro)) = parse_proc_mounts_entry(&proc_mounts, &boot_dir) {
            if !is_safe_removable_vfat_device(&dev, &fstype) {
                gl_warn!(
                    "GREENLIGHT_REBOOT_STOCK_REFUSED: {boot_dir} mounted on non-removable/non-vfat {dev} ({fstype})"
                );
                let _ = ev_tx.try_send(BtBackendEvent::Notice(
                    "Stock Mazda Boot Unavailable".to_string(),
                ));
                return;
            }
            if is_ro {
                let ok = run_status_with_timeout(
                    Command::new(&mount_bin).args(["-o", "remount,rw", &boot_dir]),
                    SUBPROCESS_TIMEOUT,
                )
                .map(|s| s.success())
                .unwrap_or(false);
                if !ok {
                    gl_warn!("GREENLIGHT_REBOOT_STOCK_ERR: remount RW failed for {boot_dir}");
                    let _ = ev_tx.try_send(BtBackendEvent::Notice(
                        "Stock Mazda Boot Unavailable".to_string(),
                    ));
                    return;
                }
                remounted_rw = true;
            }
        } else {
            // Issue #26 settle-boot.sh unmounts /mnt/cmuboot after boot: locate & mount removable FAT32 CMUBOOT!
            let Some(dev) = find_cmuboot_removable_device() else {
                gl_warn!("GREENLIGHT_REBOOT_STOCK_ERR: removable FAT32 CMUBOOT not found");
                let _ = ev_tx.try_send(BtBackendEvent::Notice(
                    "Stock Mazda Boot Unavailable".to_string(),
                ));
                return;
            };
            let _ = std::fs::create_dir_all(&boot_dir);
            // P2-2: Hardened FAT32 mount flags matching settle-boot.sh:134
            let ok = run_status_with_timeout(
                Command::new(&mount_bin).args([
                    "-t",
                    "vfat",
                    "-o",
                    "rw,noatime,sync,nosuid,nodev,noexec",
                    &dev,
                    &boot_dir,
                ]),
                SUBPROCESS_TIMEOUT,
            )
            .map(|s| s.success())
            .unwrap_or(false);
            if !ok {
                gl_warn!("GREENLIGHT_REBOOT_STOCK_ERR: mount {dev} -> {boot_dir} failed");
                let _ = ev_tx.try_send(BtBackendEvent::Notice(
                    "Stock Mazda Boot Unavailable".to_string(),
                ));
                return;
            }
            we_mounted = true;
        }

        // P0-A: Verify cmu-boot.toml is a regular file on the mounted CMUBOOT partition before arming skip-once!
        let toml_path = Path::new(&boot_dir).join("cmu-boot.toml");
        let toml_ok = std::fs::symlink_metadata(&toml_path)
            .map(|m| m.file_type().is_file())
            .unwrap_or(false);

        // Run greenlight-boot skip-once --boot-dir <boot_dir> only if cmu-boot.toml is verified
        let skip_ok = if toml_ok {
            gl_log!("GREENLIGHT_REBOOT_STOCK: invoking {bin} skip-once --boot-dir {boot_dir}");
            run_status_with_timeout(
                Command::new(&bin).args(["skip-once", "--boot-dir", &boot_dir]),
                SKIP_ONCE_TIMEOUT,
            )
            .map(|s| s.success())
            .unwrap_or(false)
        } else {
            gl_warn!(
                "GREENLIGHT_REBOOT_STOCK_ERR: {} missing or not a regular file",
                toml_path.display()
            );
            false
        };

        // Flush & restore CMUBOOT RO / unmount unconditionally before checking skip_ok
        unsafe {
            libc::sync();
        }
        let restore_ok = if we_mounted {
            let _ = run_status_with_timeout(
                Command::new(&mount_bin).args(["-o", "remount,ro", &boot_dir]),
                SUBPROCESS_TIMEOUT,
            );
            run_status_with_timeout(Command::new(&umount_bin).arg(&boot_dir), SUBPROCESS_TIMEOUT)
                .map(|s| s.success())
                .unwrap_or(false)
        } else if remounted_rw {
            run_status_with_timeout(
                Command::new(&mount_bin).args(["-o", "remount,ro", &boot_dir]),
                SUBPROCESS_TIMEOUT,
            )
            .map(|s| s.success())
            .unwrap_or(false)
        } else {
            true
        };

        if !skip_ok || !restore_ok {
            gl_warn!(
                "GREENLIGHT_REBOOT_STOCK_ERR: skip_ok={skip_ok} restore_ok={restore_ok} — aborting reboot"
            );
            let _ = ev_tx.try_send(BtBackendEvent::Notice(
                "Stock Mazda Boot Unavailable".to_string(),
            ));
            return;
        }

        // Issue #27: Flush & read-only quiesce live in-process PersistRuntime cleanly before reboot!
        let we_quiesced = persist_rt.trigger_acc_off_quiesce();
        let quiesce_deadline = Instant::now() + Duration::from_secs(2);
        while !persist_rt.is_quiesce_idle() && Instant::now() < quiesce_deadline {
            thread::sleep(Duration::from_millis(10));
        }

        // Also invoke standalone greenlight-persist quiesce CLI if installed (idempotent RO safety)
        if let Some(persist_bin) = find_binary(&[
            "/bin/greenlight-persist",
            "/usr/bin/greenlight-persist",
            "/usr/local/bin/greenlight-persist",
        ]) {
            gl_log!("GREENLIGHT_REBOOT_STOCK: quiescing GL_DATA via {persist_bin}");
            let _ = run_status_with_timeout(
                Command::new(&persist_bin).arg("quiesce"),
                SUBPROCESS_TIMEOUT,
            );
        }

        unsafe {
            libc::sync();
        }

        // Final FMVSS 111 DualSourceReverse interlock right before kernel reboot (P0-A)!
        // If Reverse engaged right before reboot, resume PersistRuntime RW before aborting!
        if reverse_guard.is_effective_reverse() {
            if we_quiesced {
                let _ = persist_rt.trigger_acc_on_resume();
            }
            gl_warn!("GREENLIGHT_REBOOT_STOCK_BLOCKED: Reverse engaged prior to reboot");
            let _ = ev_tx.try_send(BtBackendEvent::Notice(
                "Cannot Reboot While in Reverse".to_string(),
            ));
            return;
        }

        gl_log!("GREENLIGHT_REBOOT_STOCK: skip-once armed & quiesced -> rebooting to Stock Mazda");
        // Try standard reboot paths (including BusyBox `/bin/reboot`), then `-f`, then `RB_AUTOBOOT`
        // so reboot works even under BusyBox `/init` where PID 1 is `/bin/sh`!
        if let Some(rb) = find_binary(&["/sbin/reboot", "/bin/reboot", "/usr/sbin/reboot"]) {
            let _ = run_status_with_timeout(&mut Command::new(&rb), Duration::from_secs(2));
            let _ = run_status_with_timeout(
                Command::new(&rb).arg("-f"),
                Duration::from_secs(2),
            );
        }
        unsafe {
            libc::sync();
            libc::reboot(libc::RB_AUTOBOOT);
        }
    }

    /// Spawn `bluetoothctl` attached to a POSIX 98 PTY (echo disabled, master `O_NONBLOCK`) so
    /// glibc flushes interactive SSP prompts immediately with ZERO trailing newline deadlock (P0-2).
    fn spawn_bluetoothctl_pty(bt_bin: &str) -> Result<(Child, File), String> {
        let master_fd: RawFd =
            unsafe { libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC) };
        if master_fd < 0 {
            return Err(format!("posix_openpt failed: {}", std::io::Error::last_os_error()));
        }
        // Wrap immediately so any early error closes master_fd cleanly
        let master_file = unsafe { File::from_raw_fd(master_fd) };

        if unsafe { libc::grantpt(master_fd) } != 0 || unsafe { libc::unlockpt(master_fd) } != 0 {
            return Err(format!("grantpt/unlockpt failed: {}", std::io::Error::last_os_error()));
        }

        let mut name_buf = [0 as libc::c_char; 128];
        if unsafe { libc::ptsname_r(master_fd, name_buf.as_mut_ptr(), name_buf.len()) } != 0 {
            return Err(format!("ptsname_r failed: {}", std::io::Error::last_os_error()));
        }
        let slave_cstr = unsafe { CStr::from_ptr(name_buf.as_ptr()) };
        let slave_path = CString::new(slave_cstr.to_bytes())
            .map_err(|_| "invalid PTY slave path".to_string())?;

        // P2-1: Open PTY slave with O_CLOEXEC so concurrent Command::spawn calls cannot inherit it
        let slave_fd: RawFd = unsafe {
            libc::open(
                slave_path.as_ptr(),
                libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC,
            )
        };
        if slave_fd < 0 {
            return Err(format!("open PTY slave failed: {}", std::io::Error::last_os_error()));
        }
        let slave_file = unsafe { File::from_raw_fd(slave_fd) };

        // Disable PTY echo so commands written to master never loop back into stdout parser
        unsafe {
            let mut term: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(slave_fd, &mut term) == 0 {
                term.c_lflag &= !(libc::ECHO | libc::ECHOE | libc::ECHOK | libc::ECHONL);
                let _ = libc::tcsetattr(slave_fd, libc::TCSANOW, &term);
            }
            let flags = libc::fcntl(master_fd, libc::F_GETFL);
            if flags >= 0 {
                let _ = libc::fcntl(master_fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
            }
        }

        let slave_out = slave_file
            .try_clone()
            .map_err(|e| format!("clone PTY slave stdout failed: {e}"))?;
        let child = Command::new(bt_bin)
            .args(BLUEZ_SPAWN_ARGS)
            .stdin(Stdio::from(slave_file))
            .stdout(Stdio::from(slave_out))
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("spawn {bt_bin} failed: {e}"))?;

        Ok((child, master_file))
    }

    fn dbus_system_bus_ready() -> bool {
        Path::new("/run/dbus/system_bus_socket").exists()
            || Path::new("/var/run/dbus/system_bus_socket").exists()
    }

    struct BluezSession {
        child: Child,
        pty: File,
        scanner: PtyPromptScanner,
        init_gate: BluezSessionInitGate,
        spawned_at: Instant,
    }

    impl BluezSession {
        fn write_cmd(&mut self, line: &str) -> bool {
            self.pty.write_all(line.as_bytes()).is_ok()
                && self.pty.write_all(b"\n").is_ok()
                && self.pty.flush().is_ok()
        }

        fn close_and_reap(mut self) {
            let _ = self.child.kill();
            let _ = self.child.wait();
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum EnsureSessionOutcome {
        AlreadyActive,
        Spawned,
        RetryLater,
        BinaryMissing,
    }

    fn run_bluez_worker(
        cmd_rx: Receiver<WorkerCmd>,
        ev_tx: SyncSender<BtBackendEvent>,
        reverse_guard: Arc<DualSourceReverse>,
        persist_rt: Arc<PersistRuntime>,
    ) {
        const IDLE_SESSION_GRACE: Duration = Duration::from_secs(5);
        const CONNECT_SESSION_GRACE: Duration = Duration::from_secs(15);
        const POST_SSP_SESSION_GRACE: Duration = Duration::from_secs(20);
        const FS_SCAN_INTERVAL_INITIAL: Duration = Duration::from_secs(2);
        const FS_SCAN_INTERVAL_SETTLED: Duration = Duration::from_secs(10);
        const BLUEZ_STARTUP_SETTLE: Duration = Duration::from_millis(1_200);
        const BLUEZ_PERSIST_FALLBACK_WAIT: Duration = Duration::from_secs(8);

        let worker_started = Instant::now();
        let mut bluez_up_since: Option<Instant> = None;
        let mut startup_ready_emitted = false;
        let mut last_missing_bin_at: Option<Instant> = None;
        let mut pending_connect_addr: Option<String> = None;
        let mut post_ssp_grace_until: Option<Instant> = None;

        let mut session: Option<BluezSession> = None;
        let mut next_spawn_at = Instant::now();
        let mut backoff_s = 1u64;
        let mut discoverable_on = false;
        let mut pairable_on = false;
        let mut last_discoverable_timeout_s = (PAIRING_WINDOW_MS / 1000) as u16;
        let mut session_idle_deadline: Option<Instant> = None;

        let mut last_dev_addr = String::new();
        let mut last_dev_name = String::from("iPhone");
        let mut paired_accum: Vec<(String, String)> = Vec::new();
        let mut last_emitted_paired: Vec<(String, String)> = Vec::new();
        let mut last_emitted_alias: Option<String> = None;
        let mut next_fs_scan_at = Instant::now();

        let ensure_session = |session: &mut Option<BluezSession>,
                              next_spawn_at: &mut Instant,
                              backoff_s: &mut u64,
                              last_missing_bin_at: &mut Option<Instant>|
         -> EnsureSessionOutcome {
            // Reap exited child immediately so we NEVER leak zombies (P0-2)
            if let Some(ref mut s) = *session {
                match s.child.try_wait() {
                    Ok(Some(_)) | Err(_) => {
                        *session = None;
                        *next_spawn_at = Instant::now() + Duration::from_secs(*backoff_s);
                        *backoff_s = (*backoff_s * 2).min(5);
                    }
                    Ok(None) => return EnsureSessionOutcome::AlreadyActive,
                }
            }
            if Instant::now() < *next_spawn_at {
                return EnsureSessionOutcome::RetryLater;
            }
            let Some(bt_bin) = find_binary(&[
                "/usr/bin/bluetoothctl",
                "/bin/bluetoothctl",
                "/usr/sbin/bluetoothctl",
            ]) else {
                // Stop silent ENOENT spinning: emit an explicit diagnostic log + UI notice once per
                // attempt (deduping the paired SetPairable + SetDiscoverable burst within 2 s).
                let now_miss = Instant::now();
                let should_report = last_missing_bin_at
                    .is_none_or(|prev| now_miss.duration_since(prev) >= Duration::from_secs(2));
                if should_report {
                    *last_missing_bin_at = Some(now_miss);
                    gl_warn!(
                        "GREENLIGHT_BLUEZ_BIN_MISSING: bluetoothctl not found in /usr/bin, /bin, or /usr/sbin"
                    );
                    let _ = ev_tx.try_send(BtBackendEvent::Notice(
                        BT_PAIRING_UNAVAILABLE_NOTICE.to_string(),
                    ));
                }
                *next_spawn_at = now_miss + Duration::from_secs(30);
                return EnsureSessionOutcome::BinaryMissing;
            };
            *last_missing_bin_at = None;
            if !dbus_system_bus_ready() {
                *next_spawn_at = Instant::now() + Duration::from_secs(*backoff_s);
                *backoff_s = (*backoff_s * 2).min(5);
                return EnsureSessionOutcome::RetryLater;
            }
            match spawn_bluetoothctl_pty(&bt_bin) {
                Ok((child, pty)) => {
                    // Do NOT write any commands at T+0 ms while `bluetoothctl` is still printing
                    // "Waiting to connect to bluetoothd...": `BluezSessionInitGate` flushes
                    // `default-agent`, `power on`, `system-alias`, `pairable on`, and
                    // `discoverable on` as soon as `"Agent registered"` arrives!
                    let s = BluezSession {
                        child,
                        pty,
                        scanner: PtyPromptScanner::new(),
                        init_gate: BluezSessionInitGate::new(0),
                        spawned_at: Instant::now(),
                    };
                    *session = Some(s);
                    *backoff_s = 1;
                    EnsureSessionOutcome::Spawned
                }
                Err(e) => {
                    gl_warn!("GREENLIGHT_BLUEZ_PTY_WARN: {e}");
                    *next_spawn_at = Instant::now() + Duration::from_secs(*backoff_s);
                    *backoff_s = (*backoff_s * 2).min(5);
                    EnsureSessionOutcome::RetryLater
                }
            }
        };

        let mut raw_buf = [0u8; 512];
        loop {
            let now = Instant::now();

            // Detect once when BlueZ + hci0 + D-Bus + persist hydration have come up at startup so
            // zero-paired vehicles auto-arm a single bounded 120 s Discoverable+Pairable window.
            if !startup_ready_emitted {
                let persist_settled = Path::new("/run/greenlight/persist-ready").exists()
                    || worker_started.elapsed() >= BLUEZ_PERSIST_FALLBACK_WAIT;
                let bluez_daemon_seen = Path::new("/tmp/bluetoothd.log").exists()
                    || worker_started.elapsed() >= BLUEZ_PERSIST_FALLBACK_WAIT;
                if dbus_system_bus_ready()
                    && Path::new("/sys/class/bluetooth/hci0").exists()
                    && persist_settled
                    && bluez_daemon_seen
                {
                    let up_at = *bluez_up_since.get_or_insert(now);
                    if now.duration_since(up_at) >= BLUEZ_STARTUP_SETTLE {
                        let (fs_alias, fs_paired) =
                            scan_bluez_paired_devices_dir(Path::new("/var/lib/bluetooth"));
                        if let Some(alias) = fs_alias
                            && last_emitted_alias.as_deref() != Some(alias.as_str())
                        {
                            last_emitted_alias = Some(alias.clone());
                            let _ = ev_tx.try_send(BtBackendEvent::AdapterName(alias));
                        }
                        if fs_paired != last_emitted_paired {
                            paired_accum = fs_paired.clone();
                            last_emitted_paired = fs_paired;
                            let _ = ev_tx.try_send(BtBackendEvent::PairedDevices(
                                last_emitted_paired.clone(),
                            ));
                        }
                        startup_ready_emitted = true;
                        let paired_count = last_emitted_paired.len();
                        gl_log!("GREENLIGHT_BLUEZ_STARTUP_READY: paired_count={paired_count}");
                        let _ = ev_tx.try_send(BtBackendEvent::BluezReady { paired_count });
                    }
                }
            }

            // Strictly lazy PTY lifecycle: NEVER spawn `bluetoothctl` at boot or while idle!
            // Hydrate paired devices & adapter alias natively from `/var/lib/bluetooth/*/*/info`.
            if session.is_none() && !discoverable_on && !pairable_on {
                if now >= next_fs_scan_at {
                    let (fs_alias, fs_paired) =
                        scan_bluez_paired_devices_dir(Path::new("/var/lib/bluetooth"));
                    if let Some(alias) = fs_alias
                        && last_emitted_alias.as_deref() != Some(alias.as_str())
                    {
                        last_emitted_alias = Some(alias.clone());
                        let _ = ev_tx.try_send(BtBackendEvent::AdapterName(alias));
                    }
                    if fs_paired != last_emitted_paired {
                        paired_accum = fs_paired.clone();
                        last_emitted_paired = fs_paired;
                        let _ = ev_tx.try_send(BtBackendEvent::PairedDevices(
                            last_emitted_paired.clone(),
                        ));
                    }
                    next_fs_scan_at = now
                        + if last_emitted_paired.is_empty() {
                            FS_SCAN_INTERVAL_INITIAL
                        } else {
                            FS_SCAN_INTERVAL_SETTLED
                        };
                }
            } else if discoverable_on || pairable_on {
                match ensure_session(
                    &mut session,
                    &mut next_spawn_at,
                    &mut backoff_s,
                    &mut last_missing_bin_at,
                ) {
                    EnsureSessionOutcome::Spawned
                    | EnsureSessionOutcome::AlreadyActive
                    | EnsureSessionOutcome::RetryLater => {}
                    EnsureSessionOutcome::BinaryMissing => {
                        // Do not spin retrying when `bluetoothctl` is absent from the image.
                        discoverable_on = false;
                        pairable_on = false;
                        session_idle_deadline = None;
                    }
                }
            } else if let Some(ref mut s) = session {
                // Idle grace period after pairing/connect finishes: reap exited child or close on deadline.
                let exited = !matches!(s.child.try_wait(), Ok(None));
                let expired = session_idle_deadline.is_some_and(|d| now >= d);
                if exited || expired {
                    if let Some(old) = session.take() {
                        old.close_and_reap();
                    }
                    session_idle_deadline = None;
                    next_fs_scan_at = now + FS_SCAN_INTERVAL_INITIAL;
                }
            }

            // Drain non-blocking PTY output & scan incrementally for SSP prompts (P0-2, P0-3)
            let mut pty_broken = false;
            if let Some(ref mut s) = session {
                for _ in 0..16 {
                    match s.pty.read(&mut raw_buf) {
                        Ok(0) => {
                            pty_broken = true;
                            break;
                        }
                        Ok(n) => {
                            for line in s.scanner.feed_bytes(&raw_buf[..n]) {
                                if should_log_bluez_pty_line(&line) {
                                    gl_log!("GREENLIGHT_BLUEZ_PTY: {line}");
                                }
                                let was_failed = s.init_gate.agent_failed();
                                let elapsed_ms = s.spawned_at.elapsed().as_millis() as u64;
                                let gate_cmds = s.init_gate.on_pty_line(
                                    &line,
                                    elapsed_ms,
                                    discoverable_on,
                                    pairable_on,
                                    last_discoverable_timeout_s,
                                );
                                if !was_failed && s.init_gate.agent_failed() {
                                    gl_warn!("GREENLIGHT_BLUEZ_AGENT_REGISTER_ERR: {line}");
                                }
                                if !gate_cmds.is_empty() {
                                    let mut ok = true;
                                    for cmd in &gate_cmds {
                                        if !s.write_cmd(cmd) {
                                            ok = false;
                                            break;
                                        }
                                    }
                                    if ok
                                        && let Some(addr) = pending_connect_addr.take()
                                        && !s.write_cmd(&format!("connect {addr}"))
                                    {
                                        ok = false;
                                    }
                                    if !ok {
                                        pty_broken = true;
                                        break;
                                    }
                                }
                                if let Some(passkey) = parse_bluetoothctl_ssp_passkey(&line) {
                                    let _ = ev_tx.try_send(BtBackendEvent::SspConfirmRequest {
                                        device_addr: last_dev_addr.clone(),
                                        device_name: last_dev_name.clone(),
                                        passkey,
                                    });
                                } else if is_bluetoothctl_authorize_prompt(&line) {
                                    gl_log!("GREENLIGHT_BLUEZ_AUTH_AUTO_ACCEPT: {line}");
                                    if !s.write_cmd("yes") {
                                        pty_broken = true;
                                        break;
                                    }
                                    let grace_end = Instant::now() + POST_SSP_SESSION_GRACE;
                                    post_ssp_grace_until = Some(grace_end);
                                    if let Some(ref mut d) = session_idle_deadline {
                                        *d = (*d).max(grace_end);
                                    }
                                } else if line.contains("AuthenticationCanceled")
                                    || line.contains("RequestCanceled")
                                    || line.contains("[agent] Cancel")
                                {
                                    let _ = ev_tx.try_send(BtBackendEvent::SspConfirmCancelled);
                                } else if let Some(dev_ev) = parse_bluetoothctl_device_event(&line) {
                                    match dev_ev {
                                        BtDeviceEvent::Listed { addr, name } => {
                                            last_dev_addr = addr.clone();
                                            last_dev_name = name.clone();
                                            if let Some(slot) =
                                                paired_accum.iter_mut().find(|(a, _)| a == &addr)
                                            {
                                                slot.1 = name;
                                            } else {
                                                paired_accum.push((addr, name));
                                            }
                                        }
                                        BtDeviceEvent::Added { addr, name } => {
                                            last_dev_addr = addr;
                                            last_dev_name = name;
                                        }
                                        BtDeviceEvent::ChangedName { addr, name } => {
                                            if last_dev_addr == addr {
                                                last_dev_name = name.clone();
                                            }
                                            if let Some(slot) =
                                                paired_accum.iter_mut().find(|(a, _)| a == &addr)
                                            {
                                                slot.1 = name;
                                            }
                                        }
                                        BtDeviceEvent::PairedChanged { addr, paired } => {
                                            if paired {
                                                if let Some(trust_cmd) =
                                                    format_bluetoothctl_trust_cmd(&addr)
                                                {
                                                    gl_log!(
                                                        "GREENLIGHT_BLUEZ_PAIRED_TRUST: {trust_cmd}"
                                                    );
                                                    if !s.write_cmd(&trust_cmd) {
                                                        pty_broken = true;
                                                        break;
                                                    }
                                                    let grace_end =
                                                        Instant::now() + POST_SSP_SESSION_GRACE;
                                                    post_ssp_grace_until = Some(grace_end);
                                                    if let Some(ref mut d) = session_idle_deadline {
                                                        *d = (*d).max(grace_end);
                                                    }
                                                }
                                                let name = if last_dev_addr == addr
                                                    && !last_dev_name.is_empty()
                                                {
                                                    last_dev_name.clone()
                                                } else {
                                                    "iPhone".to_string()
                                                };
                                                if !paired_accum.iter().any(|(a, _)| a == &addr) {
                                                    paired_accum.push((addr, name));
                                                }
                                            } else {
                                                paired_accum.retain(|(a, _)| a != &addr);
                                            }
                                        }
                                        BtDeviceEvent::Removed { addr } => {
                                            paired_accum.retain(|(a, _)| a != &addr);
                                            if last_dev_addr == addr {
                                                last_dev_addr.clear();
                                                last_dev_name = "iPhone".to_string();
                                            }
                                        }
                                    }
                                    // Only emit PairedDevices when the list actually changes (P0-3c),
                                    // and notify PersistRuntime so bluez.vault stays in lockstep (#27)!
                                    if paired_accum != last_emitted_paired {
                                        last_emitted_paired = paired_accum.clone();
                                        persist_rt.on_bluetooth_bond_change(last_emitted_paired.len());
                                        let _ = ev_tx.try_send(BtBackendEvent::PairedDevices(
                                            last_emitted_paired.clone(),
                                        ));
                                    }
                                } else if let Some(alias) =
                                    strip_leading_bt_prompt(&line).strip_prefix("Alias:")
                                {
                                    let alias = alias.trim();
                                    if !alias.is_empty()
                                        && last_emitted_alias.as_deref() != Some(alias)
                                    {
                                        last_emitted_alias = Some(alias.to_string());
                                        let _ = ev_tx.try_send(BtBackendEvent::AdapterName(
                                            alias.to_string(),
                                        ));
                                    }
                                }
                            }
                        }
                        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                        Err(_) => {
                            pty_broken = true;
                            break;
                        }
                    }
                }
            }
            if !pty_broken
                && let Some(ref mut s) = session
            {
                let elapsed_ms = s.spawned_at.elapsed().as_millis() as u64;
                let prev_ready = s.init_gate.is_ready();
                let prev_disc_retries = s.init_gate.discoverable_retries_used();
                let prev_pair_retries = s.init_gate.pairable_retries_used();
                let tick_cmds = s.init_gate.on_tick(
                    elapsed_ms,
                    discoverable_on,
                    pairable_on,
                    last_discoverable_timeout_s,
                );
                if !tick_cmds.is_empty() {
                    if !prev_ready && s.init_gate.is_ready() {
                        gl_log!(
                            "GREENLIGHT_BLUEZ_AGENT_FALLBACK_FLUSH: elapsed_ms={elapsed_ms}"
                        );
                    }
                    if s.init_gate.discoverable_retries_used() > prev_disc_retries {
                        gl_log!(
                            "GREENLIGHT_BLUEZ_DISCOVERABLE_RETRY: attempt={}/{} elapsed_ms={elapsed_ms}",
                            s.init_gate.discoverable_retries_used(),
                            BLUEZ_MODE_MAX_RETRIES
                        );
                    }
                    if s.init_gate.pairable_retries_used() > prev_pair_retries {
                        gl_log!(
                            "GREENLIGHT_BLUEZ_PAIRABLE_RETRY: attempt={}/{} elapsed_ms={elapsed_ms}",
                            s.init_gate.pairable_retries_used(),
                            BLUEZ_MODE_MAX_RETRIES
                        );
                    }
                    let mut ok = true;
                    for cmd in &tick_cmds {
                        if !s.write_cmd(cmd) {
                            ok = false;
                            break;
                        }
                    }
                    if ok
                        && let Some(addr) = pending_connect_addr.take()
                        && !s.write_cmd(&format!("connect {addr}"))
                    {
                        ok = false;
                    }
                    if !ok {
                        pty_broken = true;
                    }
                }
            }
            if pty_broken
                && let Some(old) = session.take()
            {
                old.close_and_reap();
                next_spawn_at = Instant::now() + Duration::from_secs(backoff_s);
                backoff_s = (backoff_s * 2).min(5);
            }

            // 25 ms poll during active PTY session for crisp SSP latency; 250 ms idle sleep otherwise.
            let wait_dur = if session.is_some() {
                Duration::from_millis(25)
            } else {
                Duration::from_millis(250)
            };
            match cmd_rx.recv_timeout(wait_dur) {
                Ok(cmd) => match cmd {
                    WorkerCmd::SetDiscoverable(enabled, timeout_s) => {
                        discoverable_on = enabled;
                        if enabled {
                            pairable_on = true;
                            last_discoverable_timeout_s = timeout_s;
                            session_idle_deadline = None;
                            if session.is_none() {
                                next_spawn_at = Instant::now();
                                if matches!(
                                    ensure_session(
                                        &mut session,
                                        &mut next_spawn_at,
                                        &mut backoff_s,
                                        &mut last_missing_bin_at,
                                    ),
                                    EnsureSessionOutcome::BinaryMissing
                                ) {
                                    discoverable_on = false;
                                    pairable_on = false;
                                }
                            }
                        } else if !pairable_on && session.is_some() {
                            let base = Instant::now() + IDLE_SESSION_GRACE;
                            session_idle_deadline = Some(
                                post_ssp_grace_until.map_or(base, |g| g.max(base)),
                            );
                        }
                        if let Some(ref mut s) = session
                            && s.init_gate.is_ready()
                        {
                            // P1-3 & Drive #4 bench fix: assert pairable on first, then pace
                            // discoverable-timeout + discoverable on via BluezSessionInitGate
                            // (with bounded 500 ms retries on transient HCI -EINVAL).
                            let elapsed_ms = s.spawned_at.elapsed().as_millis() as u64;
                            let cmds = s.init_gate.on_set_discoverable(enabled, elapsed_ms);
                            let mut ok = true;
                            for cmd in &cmds {
                                if !s.write_cmd(cmd) {
                                    ok = false;
                                    break;
                                }
                            }
                            if !ok && let Some(old) = session.take() {
                                old.close_and_reap();
                            }
                        }
                    }
                    WorkerCmd::SetPairable(enabled) => {
                        pairable_on = enabled;
                        if enabled {
                            session_idle_deadline = None;
                            if session.is_none() {
                                next_spawn_at = Instant::now();
                                if matches!(
                                    ensure_session(
                                        &mut session,
                                        &mut next_spawn_at,
                                        &mut backoff_s,
                                        &mut last_missing_bin_at,
                                    ),
                                    EnsureSessionOutcome::BinaryMissing
                                ) {
                                    pairable_on = false;
                                }
                            }
                        } else if !discoverable_on && session.is_some() {
                            let base = Instant::now() + IDLE_SESSION_GRACE;
                            session_idle_deadline = Some(
                                post_ssp_grace_until.map_or(base, |g| g.max(base)),
                            );
                        }
                        if let Some(ref mut s) = session
                            && s.init_gate.is_ready()
                        {
                            let cmds = s.init_gate.on_set_pairable(enabled);
                            let mut ok = true;
                            for cmd in &cmds {
                                if !s.write_cmd(cmd) {
                                    ok = false;
                                    break;
                                }
                            }
                            if !ok && let Some(old) = session.take() {
                                old.close_and_reap();
                            }
                        }
                    }
                    WorkerCmd::RespondSsp(addr, accepted) => {
                        if let Some(ref mut s) = session {
                            if accepted {
                                let target_mac = if is_valid_bt_mac(&addr) {
                                    addr.as_str()
                                } else {
                                    last_dev_addr.as_str()
                                };
                                let cmds = build_post_ssp_accept_cmds(target_mac);
                                gl_log!(
                                    "GREENLIGHT_BLUEZ_SSP_ACCEPT: addr={} cmds={:?}",
                                    target_mac, cmds
                                );
                                let mut ok = true;
                                for c in &cmds {
                                    if !s.write_cmd(c) {
                                        ok = false;
                                        break;
                                    }
                                }
                                if !ok {
                                    if let Some(old) = session.take() {
                                        old.close_and_reap();
                                    }
                                } else {
                                    let grace_end = Instant::now() + POST_SSP_SESSION_GRACE;
                                    post_ssp_grace_until = Some(grace_end);
                                    if !discoverable_on && !pairable_on {
                                        session_idle_deadline = Some(grace_end);
                                    }
                                }
                            } else if !s.write_cmd("no")
                                && let Some(old) = session.take()
                            {
                                old.close_and_reap();
                            }
                        }
                    }
                    WorkerCmd::Connect(addr) => {
                        // P1-2: Strict 17-char hex MAC validation prevents stdin injection!
                        if is_valid_bt_mac(&addr) {
                            if session.is_none() {
                                next_spawn_at = Instant::now();
                                let _ = ensure_session(
                                    &mut session,
                                    &mut next_spawn_at,
                                    &mut backoff_s,
                                    &mut last_missing_bin_at,
                                );
                            }
                            if let Some(ref mut s) = session {
                                if !s.init_gate.is_ready() {
                                    pending_connect_addr = Some(addr);
                                    if !discoverable_on && !pairable_on {
                                        session_idle_deadline =
                                            Some(Instant::now() + CONNECT_SESSION_GRACE);
                                    }
                                } else if !s.write_cmd(&format!("connect {addr}")) {
                                    if let Some(old) = session.take() {
                                        old.close_and_reap();
                                    }
                                } else if !discoverable_on && !pairable_on {
                                    session_idle_deadline =
                                        Some(Instant::now() + CONNECT_SESSION_GRACE);
                                }
                            }
                        }
                    }
                    WorkerCmd::Disconnect(addr) => {
                        if let Some(disc_cmd) = build_disconnect_device_cmd(&addr) {
                            if pending_connect_addr
                                .as_deref()
                                .is_some_and(|p| p.eq_ignore_ascii_case(&addr))
                            {
                                pending_connect_addr = None;
                            }
                            if let Some(ref mut s) = session
                                && s.init_gate.is_ready()
                            {
                                if !s.write_cmd(&disc_cmd)
                                    && let Some(old) = session.take()
                                {
                                    old.close_and_reap();
                                }
                            } else if let Some(bt_bin) = find_binary(&[
                                "/usr/bin/bluetoothctl",
                                "/bin/bluetoothctl",
                                "/usr/sbin/bluetoothctl",
                            ]) {
                                let _ = run_status_with_timeout(
                                    Command::new(&bt_bin).args(["disconnect", &addr]),
                                    SUBPROCESS_TIMEOUT,
                                );
                            }
                        }
                    }
                    WorkerCmd::ForgetDevice { addr, name } => {
                        // Strict 17-char XX:XX:XX:XX:XX:XX validation prevents injection!
                        let forget_cmds = build_forget_device_cmds(&addr);
                        if !forget_cmds.is_empty() {
                            if pending_connect_addr
                                .as_deref()
                                .is_some_and(|p| p.eq_ignore_ascii_case(&addr))
                            {
                                pending_connect_addr = None;
                            }
                            paired_accum.retain(|(a, _)| !a.eq_ignore_ascii_case(&addr));
                            last_emitted_paired.retain(|(a, _)| !a.eq_ignore_ascii_case(&addr));
                            if last_dev_addr.eq_ignore_ascii_case(&addr) {
                                last_dev_addr.clear();
                                last_dev_name = "iPhone".to_string();
                            }
                            // Run disconnect + untrust + remove synchronously in worker thread
                            // before vault persistence so /var/lib/bluetooth is already updated!
                            if let Some(ref mut s) = session
                                && s.init_gate.is_ready()
                            {
                                for cmd in &forget_cmds {
                                    if !s.write_cmd(cmd) {
                                        if let Some(old) = session.take() {
                                            old.close_and_reap();
                                        }
                                        break;
                                    }
                                }
                            }
                            if let Some(bt_bin) = find_binary(&[
                                "/usr/bin/bluetoothctl",
                                "/bin/bluetoothctl",
                                "/usr/sbin/bluetoothctl",
                            ]) {
                                for subcmd in ["disconnect", "untrust", "remove"] {
                                    let _ = run_status_with_timeout(
                                        Command::new(&bt_bin).args([subcmd, &addr]),
                                        SUBPROCESS_TIMEOUT,
                                    );
                                }
                            }
                            persist_rt.remove_carplay_pairing_by_bt_mac_or_name(&addr, &name);
                            persist_rt.on_bluetooth_bond_change(last_emitted_paired.len());
                            let bt_last_match = (!last_emitted_paired.is_empty())
                                .then_some(addr.as_str());
                            let _ = clear_bt_last_file_nofollow(
                                Path::new("/var/lib/greenlight/carplay/bt-last.txt"),
                                bt_last_match,
                            );
                            if last_emitted_paired.is_empty()
                                && let Some(persist_dir) = detect_persistent_data_dir()
                            {
                                clear_legacy_paired_mac_nofollow(&persist_dir);
                            }
                            next_fs_scan_at = Instant::now() + FS_SCAN_INTERVAL_SETTLED;
                            let _ = ev_tx.try_send(BtBackendEvent::PairedDevices(
                                last_emitted_paired.clone(),
                            ));
                            let _ = ev_tx.try_send(BtBackendEvent::Notice(
                                "Device Removed".to_string(),
                            ));
                        }
                    }
                    WorkerCmd::ClearAllPairings => {
                        // P0-3c: Clear paired_accum immediately so deleted devices NEVER resurrect!
                        discoverable_on = false;
                        pairable_on = false;
                        post_ssp_grace_until = None;
                        session_idle_deadline = None;
                        paired_accum.clear();
                        last_emitted_paired.clear();
                        last_dev_addr.clear();
                        last_dev_name = "iPhone".to_string();
                        if let Some(mut s) = session.take() {
                            s.scanner.clear();
                            let _ = s.write_cmd("discoverable off");
                            let _ = s.write_cmd("pairable off");
                            s.close_and_reap();
                        }
                        if let Some(bt_bin) = find_binary(&[
                            "/usr/bin/bluetoothctl",
                            "/bin/bluetoothctl",
                            "/usr/sbin/bluetoothctl",
                        ]) && let Ok(out) = run_output_with_timeout(
                            Command::new(&bt_bin).args(["devices", "Paired"]),
                            SUBPROCESS_TIMEOUT,
                        ) {
                            let text = String::from_utf8_lossy(&out.stdout);
                            for line in text.lines() {
                                if let Some(BtDeviceEvent::Listed { addr, .. }) =
                                    parse_bluetoothctl_device_event(line)
                                {
                                    let _ = run_status_with_timeout(
                                        Command::new(&bt_bin).args(["remove", &addr]),
                                        SUBPROCESS_TIMEOUT,
                                    );
                                }
                            }
                        }
                        // P1-1 & P1-2: Clear real runtime CarPlay dirs safely without following symlinks,
                        // remove any legacy `last_paired_iphone_mac` breadcrumb, then delegate
                        // `carplay_pairings.glp*` + `vaults/*.vault*` clearing SOLELY to `PersistRuntime`
                        // AFTER runtime dirs & BT bonds are gone (single-writer on `GL_DATA`, zero
                        // resurrection, strictly preserving `settings.glp*` & `wifi_psk`!).
                        for dir in [
                            "/var/lib/greenlight/carplay",
                            "/run/greenlight/pairings",
                            "/var/lib/greenlight-carplay",
                        ] {
                            let _ = clear_dir_contents_nofollow(Path::new(dir));
                        }
                        if let Some(persist_dir) = detect_persistent_data_dir() {
                            clear_legacy_paired_mac_nofollow(&persist_dir);
                        }
                        persist_rt.clear_all_carplay_pairings();
                        persist_rt.on_bluetooth_bond_change(0);
                        next_fs_scan_at = Instant::now() + FS_SCAN_INTERVAL_SETTLED;
                        let _ = ev_tx.try_send(BtBackendEvent::PairedDevices(Vec::new()));
                        let _ = ev_tx.try_send(BtBackendEvent::Notice(
                            "All Pairings Cleared".to_string(),
                        ));
                    }
                    WorkerCmd::RetryCarPlay => {
                        gl_log!("GREENLIGHT_CARPLAY_RETRY_REQUESTED");
                    }
                    WorkerCmd::RebootToStock => {
                        execute_reboot_to_stock(&ev_tx, &reverse_guard, &persist_rt);
                    }
                },
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
        }

        if let Some(s) = session {
            s.close_and_reap();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timezone_clock_omits_pre_2020_and_overflow_and_formats_us_dst_accurately() {
        let cold = format_local_clock_and_date(0, TimezoneChoice::Central);
        assert!(!cold.valid);
        assert!(cold.date_label.is_empty());

        let pre_2020 = format_local_clock_and_date(MIN_VALID_UNIX_SECS - 1, TimezoneChoice::Eastern);
        assert!(!pre_2020.valid);

        // P2-3: extreme/malformed future timestamps fail closed without overflow
        let absurd = format_local_clock_and_date(i64::MAX, TimezoneChoice::Central);
        assert!(!absurd.valid);

        // 2026-12-05 15:41:00 UTC (Winter: Central = UTC-6 -> 09:41 SAT · DEC 5)
        let dec5_2026_utc = days_from_civil(2026, 12, 5) * 86_400 + 15 * 3600 + 41 * 60;
        let cst = format_local_clock_and_date(dec5_2026_utc, TimezoneChoice::Central);
        assert!(cst.valid);
        assert_eq!(cst.hour_24, 9);
        assert_eq!(cst.minute, 41);
        assert_eq!(cst.date_label, "SAT · DEC 5");

        let est = format_local_clock_and_date(dec5_2026_utc, TimezoneChoice::Eastern);
        assert_eq!(est.hour_24, 10);

        let utc = format_local_clock_and_date(dec5_2026_utc, TimezoneChoice::Utc);
        assert_eq!(utc.hour_24, 15);

        // 2026-07-04 18:30:00 UTC (Summer US DST: Central CDT = UTC-5 -> 13:30 SAT · JUL 4)
        let jul4_2026_utc = days_from_civil(2026, 7, 4) * 86_400 + 18 * 3600 + 30 * 60;
        let cdt = format_local_clock_and_date(jul4_2026_utc, TimezoneChoice::Central);
        assert!(cdt.valid);
        assert_eq!(cdt.hour_24, 13);
        assert_eq!(cdt.minute, 30);
        assert_eq!(cdt.date_label, "SAT · JUL 4");
    }

    #[test]
    fn p0_2_p0_3_strict_ssp_parser_anti_spoofing_pty_scanner_and_device_events() {
        // Valid BlueZ prompts (with or without leading prompt / ANSI codes / trailing colon)
        assert_eq!(
            parse_bluetoothctl_ssp_passkey("[agent] Confirm passkey 482910 (yes/no):"),
            Some(482_910)
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey("\x1b[0;94m[bluetooth]# \x1b[0m[agent] Confirm passkey 007042 (yes/no)"),
            Some(7_042)
        );

        // P0-3a & P0-B Anti-spoofing: malicious BT device name (including `x]# ` bracket injection!)
        // or non-contiguous digits MUST be rejected!
        assert_eq!(
            parse_bluetoothctl_ssp_passkey(
                "[NEW] Device AA:BB:CC:DD:EE:FF Confirm passkey 123456 (yes/no):"
            ),
            None
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey(
                "[NEW] Device AA:BB:CC:DD:EE:FF x]# [agent] Confirm passkey 123456 (yes/no):"
            ),
            None,
            "P0-B: device name containing ']# ' MUST NOT forge an SSP prompt!"
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey(
                "[a[b]# [agent] Confirm passkey 123456 (yes/no):"
            ),
            None
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey("Confirm passkey 482910 (yes/no):"),
            None
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey("[agent] Confirm passkey a1b2c3d4e5f6 (yes/no):"),
            None
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey("[agent] Confirm passkey 482910 extra"),
            None
        );

        // P1-2: Repeated `[bluetooth]# ` prompts & `\r\x1b[K` readline redraws MUST parse cleanly!
        assert_eq!(
            parse_bluetoothctl_ssp_passkey(
                "[bluetooth]# [bluetooth]# [agent] Confirm passkey 654321 (yes/no):"
            ),
            Some(654_321)
        );
        assert_eq!(
            parse_bluetoothctl_ssp_passkey(
                "[bluetooth]# \r\x1b[K[bluetooth]# \r\x1b[K[agent] Confirm passkey 012345 (yes/no): "
            ),
            Some(12_345)
        );

        // P0-2a & P1-2: PTY incremental scanner fires cleanly across split `(yes/no)` / `: ` boundary
        // with ZERO stranded `: ` left in pending!
        let mut scanner = PtyPromptScanner::new();
        assert!(scanner.feed_bytes(b"[bluetooth]# \r\x1b[K[agent] Confirm passkey 482910 (yes/no)").is_empty());
        let out = scanner.feed_bytes(b": ");
        assert_eq!(out.len(), 1);
        assert_eq!(parse_bluetoothctl_ssp_passkey(&out[0]), Some(482_910));
        // Next line has zero leftover `: ` contamination
        let next = scanner.feed_bytes(b"Device AA:BB:CC:DD:EE:FF Alex's iPhone\r\n");
        assert_eq!(next, vec!["Device AA:BB:CC:DD:EE:FF Alex's iPhone"]);

        // P0-3b Device lifecycle events ([NEW], [DEL], [CHG], Device) + P1-2 strict MAC validation
        assert_eq!(
            parse_bluetoothctl_device_event("Device AA:BB:CC:DD:EE:FF Alex's iPhone"),
            Some(BtDeviceEvent::Listed {
                addr: "AA:BB:CC:DD:EE:FF".into(),
                name: "Alex's iPhone".into(),
            })
        );
        assert_eq!(
            parse_bluetoothctl_device_event("[NEW] Device 11:22:33:44:55:66 Sarah's iPhone"),
            Some(BtDeviceEvent::Added {
                addr: "11:22:33:44:55:66".into(),
                name: "Sarah's iPhone".into(),
            })
        );
        assert_eq!(
            parse_bluetoothctl_device_event("[DEL] Device 11:22:33:44:55:66 Sarah's iPhone"),
            Some(BtDeviceEvent::Removed {
                addr: "11:22:33:44:55:66".into(),
            })
        );
        assert_eq!(
            parse_bluetoothctl_device_event("[CHG] Device 11:22:33:44:55:66 Paired: yes"),
            Some(BtDeviceEvent::PairedChanged {
                addr: "11:22:33:44:55:66".into(),
                paired: true,
            })
        );
        assert!(!is_valid_bt_mac("AA:BB:CC:DD:EE:FF\nremove all"));
        assert!(!is_valid_bt_mac("GG:BB:CC:DD:EE:FF"));
        assert!(is_valid_bt_mac("aa:BB:00:11:22:ff"));
    }

    #[test]
    fn p0_1_p1_2_safe_vfat_device_guard_proc_mounts_and_nofollow_dir_clear() {
        // P0-1 Zero-brick removable FAT32 CMUBOOT guard
        assert!(is_safe_removable_vfat_device("/dev/sda1", "vfat"));
        assert!(is_safe_removable_vfat_device("/dev/sdb2", "msdos"));
        assert!(!is_safe_removable_vfat_device("/dev/mmcblk0p1", "vfat"));
        assert!(!is_safe_removable_vfat_device("/dev/mtdblock0", "vfat"));
        assert!(!is_safe_removable_vfat_device("tmpfs", "tmpfs"));
        assert!(!is_safe_removable_vfat_device("/dev/sda1", "ext4"));
        assert!(!is_safe_removable_vfat_device("/dev/sda", "vfat"));

        let mounts = "tmpfs /mnt/cmuboot tmpfs rw,relatime 0 0\n\
                      /dev/sda1 /mnt/cmuboot vfat ro,relatime 0 0\n";
        assert_eq!(
            parse_proc_mounts_entry(mounts, "/mnt/cmuboot"),
            Some(("/dev/sda1".to_string(), "vfat".to_string(), true))
        );

        // P0-A: Pure-Rust 512-byte FAT32 & FAT16 BPB volume-label parser (zero blkid!)
        let mut fat32 = [0u8; 512];
        fat32[510] = 0x55;
        fat32[511] = 0xAA;
        fat32[82..87].copy_from_slice(b"FAT32");
        fat32[71..82].copy_from_slice(b"CMUBOOT    ");
        assert_eq!(parse_fat_bpb_volume_label(&fat32).as_deref(), Some("CMUBOOT"));

        let mut fat16 = [0u8; 512];
        fat16[510] = 0x55;
        fat16[511] = 0xAA;
        fat16[54..58].copy_from_slice(b"FAT1");
        fat16[43..54].copy_from_slice(b"CMUBOOT    ");
        assert_eq!(parse_fat_bpb_volume_label(&fat16).as_deref(), Some("CMUBOOT"));

        fat32[511] = 0x00;
        assert_eq!(parse_fat_bpb_volume_label(&fat32), None);

        // P0-A: Zero-brick sysfs check accepts removable=1 or /usb bus, rejects internal flash buses
        assert!(is_safe_removable_sd_sysfs(Some("1\n"), Some("/sys/devices/soc0/usb1/block/sda")));
        assert!(is_safe_removable_sd_sysfs(Some("0\n"), Some("/sys/devices/soc0/2184200.usb/ci_hdrc.1/usb2/block/sda")));
        assert!(!is_safe_removable_sd_sysfs(Some("1\n"), Some("/sys/devices/soc0/2198000.usdhc/mmc_host/mmcblk0")));
        assert!(!is_safe_removable_sd_sysfs(Some("1\n"), Some("/sys/devices/soc0/ecspi1/mtd0")));
        assert!(!is_safe_removable_sd_sysfs(Some("0\n"), Some("/sys/devices/soc0/other/block/sda")));

        // P1-2 Symlink-proof directory clear deletes children + symlink itself WITHOUT touching target!
        let base = std::env::temp_dir().join(format!("gl_clear_p12_{}", std::process::id()));
        let victim_dir = base.join("victim");
        let target_dir = base.join("pairings");
        let _ = std::fs::remove_dir_all(&base);
        std::fs::create_dir_all(&victim_dir).unwrap();
        std::fs::create_dir_all(target_dir.join("sub")).unwrap();
        std::fs::write(victim_dir.join("keep.txt"), "precious").unwrap();
        std::fs::write(target_dir.join("sub/bond.dat"), "old").unwrap();
        #[cfg(unix)]
        std::os::unix::fs::symlink(&victim_dir, target_dir.join("escape")).unwrap();

        let count = clear_dir_contents_nofollow(&target_dir).unwrap();
        assert!(count >= 2);
        assert!(target_dir.is_dir(), "mountpoint/top dir itself must remain");
        assert!(
            victim_dir.join("keep.txt").exists(),
            "symlink target MUST NOT be traversed or deleted!"
        );
        #[cfg(unix)]
        {
            let top_sym = base.join("top_sym");
            std::os::unix::fs::symlink(&victim_dir, &top_sym).unwrap();
            assert!(clear_dir_contents_nofollow(&top_sym).is_err());
        }

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn pairing_controller_120s_expiry_ssp_accept_clear_and_p1_3_carplay_coex() {
        let mut ctrl = PairingController::new(MockBluetoothBackend::default());
        let mut engine = KodoEngine::new_live();

        // Start 120 s discoverability window
        ctrl.start_pairing(1_000, &mut engine);
        assert!(ctrl.is_discoverable());
        assert_eq!(ctrl.backend().discoverable_calls, vec![(true, 120)]);
        assert_eq!(ctrl.backend().pairable_calls, vec![true]);

        // At 120_999 ms still active; at 121_000 ms auto-expires to discov off / pairable off (#11)
        ctrl.tick(120_999, &mut engine, 120.999);
        assert!(ctrl.is_discoverable());
        ctrl.tick(121_000, &mut engine, 121.0);
        assert!(!ctrl.is_discoverable());
        assert!(engine.frame().pairing_expired);
        assert_eq!(
            ctrl.backend().discoverable_calls.last().copied(),
            Some((false, 0))
        );
        assert_eq!(ctrl.backend().pairable_calls.last().copied(), Some(false));

        // P1-3: Legacy video-only CarPlay connect (device_name = None) immediately kills discoverability!
        ctrl.start_pairing(125_000, &mut engine);
        assert!(ctrl.is_discoverable());
        ctrl.on_carplay_session_state(true, None, 126_000, &mut engine, 126.0);
        assert!(!ctrl.is_discoverable());
        // Attempting to start pairing while CarPlay is live stays off for WL1285Q coex!
        ctrl.start_pairing(127_000, &mut engine);
        assert!(!ctrl.is_discoverable());
        ctrl.on_carplay_session_state(false, None, 128_000, &mut engine, 128.0);

        // Restart pairing & receive BlueZ SSP 6-digit confirmation -> accept closes discoverability!
        ctrl.start_pairing(130_000, &mut engine);
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::SspConfirmRequest {
                device_addr: "AA:BB:CC:DD:EE:FF".into(),
                device_name: "Sarah's iPhone".into(),
                passkey: 482_910,
            });
        ctrl.tick(131_000, &mut engine, 131.0);
        assert!(ctrl.active_ssp().is_some());
        assert!(engine.frame().confirm_active.is_some());

        ctrl.respond_ssp(true, 132_000, &mut engine);
        assert_eq!(
            ctrl.backend().ssp_responses,
            vec![("AA:BB:CC:DD:EE:FF".to_string(), true)]
        );
        assert!(!ctrl.is_discoverable());
        assert_eq!(ctrl.paired_devices().len(), 1);
        assert_eq!(ctrl.paired_devices()[0].address, "AA:BB:CC:DD:EE:FF");
        assert_eq!(engine.paired_devices().len(), 1);
        assert_eq!(engine.paired_devices()[0].name, "Sarah's iPhone");

        // Clear all pairings empties list and notifies backend
        ctrl.clear_all_pairings(&mut engine, 133.0);
        assert!(engine.paired_devices().is_empty());
        assert_eq!(ctrl.backend().clear_pairings_calls, 1);

        // Authoritative empty PairedDevices snapshot from backend keeps list empty (zero resurrection!)
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::PairedDevices(Vec::new()));
        ctrl.tick(134_000, &mut engine, 134.0);
        assert!(engine.paired_devices().is_empty());
    }

    #[test]
    fn native_bluez_dir_scanner_reads_bonded_devices_and_rejects_unbonded_and_symlinks() {
        let root = std::env::temp_dir().join(format!(
            "greenlight-bluez-scan-test-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        let adapter = root.join("00:11:22:33:44:55");
        let bonded_classic = adapter.join("AA:BB:CC:DD:EE:01");
        let bonded_ble = adapter.join("AA:BB:CC:DD:EE:02");
        let unbonded_scan = adapter.join("AA:BB:CC:DD:EE:03");
        let invalid_dir = adapter.join("not-a-mac");
        std::fs::create_dir_all(&bonded_classic).unwrap();
        std::fs::create_dir_all(&bonded_ble).unwrap();
        std::fs::create_dir_all(&unbonded_scan).unwrap();
        std::fs::create_dir_all(&invalid_dir).unwrap();

        std::fs::write(
            adapter.join("settings"),
            "[General]\nAlias=Greenlight Mazda\nDiscoverableTimeout=120\n",
        )
        .unwrap();
        std::fs::write(
            bonded_classic.join("info"),
            "[General]\nName=Alex's iPhone\nTrusted=true\n\n[LinkKey]\nKey=0123456789ABCDEF\n",
        )
        .unwrap();
        std::fs::write(
            bonded_ble.join("info"),
            "[General]\nAlias=Work iPhone\n\n[LongTermKey]\nKey=FEDCBA9876543210\n",
        )
        .unwrap();
        std::fs::write(
            unbonded_scan.join("info"),
            "[General]\nName=Passing Car\nTrusted=false\n",
        )
        .unwrap();
        std::fs::write(
            invalid_dir.join("info"),
            "[General]\nName=Ignored\n\n[LinkKey]\nKey=AAAA\n",
        )
        .unwrap();

        #[cfg(unix)]
        {
            let secret = root.join("outside-info");
            std::fs::write(
                &secret,
                "[General]\nName=SymlinkEscape\n\n[LinkKey]\nKey=DEAD\n",
            )
            .unwrap();
            let sym_peer = adapter.join("AA:BB:CC:DD:EE:04");
            std::fs::create_dir_all(&sym_peer).unwrap();
            let _ = std::os::unix::fs::symlink(&secret, sym_peer.join("info"));
            let _ = std::os::unix::fs::symlink(&bonded_classic, adapter.join("AA:BB:CC:DD:EE:05"));
        }

        let (alias, devices) = scan_bluez_paired_devices_dir(&root);
        assert_eq!(alias.as_deref(), Some("Greenlight Mazda"));
        assert_eq!(
            devices,
            vec![
                ("AA:BB:CC:DD:EE:01".to_string(), "Alex's iPhone".to_string()),
                ("AA:BB:CC:DD:EE:02".to_string(), "Work iPhone".to_string()),
            ]
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn bluez_session_init_cmds_power_on_and_alias_before_agent() {
        // BlueZ 5.66 live bench repro: agent MUST be passed via CLI `--agent NoInputNoOutput`
        // (NOT interactive `agent DisplayYesNo`), and post-registration init MUST start with
        // `default-agent` followed by `power on` and `system-alias "Mazda Greenlight"`.
        assert_eq!(BLUEZ_SPAWN_ARGS, &["--agent", "NoInputNoOutput"]);
        assert!(
            !BLUEZ_SESSION_INIT_CMDS.contains(&"agent DisplayYesNo"),
            "interactive `agent DisplayYesNo` races bluetoothd startup and fails to register"
        );
        assert_eq!(BLUEZ_SESSION_INIT_CMDS.first(), Some(&"default-agent"));
        assert!(BLUEZ_SESSION_INIT_CMDS.contains(&"power on"));
        assert!(BLUEZ_SESSION_INIT_CMDS.contains(&"system-alias \"Mazda Greenlight\""));

        // Simulate BlueZ 5.66 startup: ZERO commands emitted while waiting for bluetoothd or on
        // bare `[bluetooth]#` prompt; init + `pairable on` flush ONLY after `Agent registered`,
        // and `discoverable on` is paced strictly AFTER `Changing pairable on succeeded` (or 300 ms)!
        let mut gate = BluezSessionInitGate::new(1_000);
        assert!(!gate.is_ready());
        assert!(
            gate.on_pty_line("Waiting to connect to bluetoothd...", 1_020, true, true, 120)
                .is_empty()
        );
        assert!(gate.on_tick(1_050, true, true, 120).is_empty());
        assert!(
            gate.on_pty_line("[bluetooth]# ", 1_080, true, true, 120)
                .is_empty()
        );
        assert!(!gate.is_ready());

        let flushed = gate.on_pty_line("Agent registered", 1_100, true, true, 120);
        assert!(gate.is_ready());
        assert_eq!(
            flushed,
            vec![
                "default-agent",
                "power on",
                "system-alias \"Mazda Greenlight\"",
                "show",
                "devices Paired",
                "pairable on",
            ]
        );
        // Paced discoverable fires cleanly once BlueZ confirms `Changing pairable on succeeded`.
        assert_eq!(
            gate.on_pty_line("Changing pairable on succeeded", 1_150, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );

        // Late `[NEW] Controller ` re-sends `default-agent` + adapter config cleanly once (also paced!).
        let rearmed = gate.on_pty_line(
            "[NEW] Controller 0E:D9:C1:8D:89:37 Mazda Greenlight [default]",
            1_300,
            true,
            true,
            120,
        );
        assert_eq!(
            rearmed,
            vec![
                "default-agent",
                "power on",
                "system-alias \"Mazda Greenlight\"",
                "pairable on",
            ]
        );
        assert!(
            gate.on_pty_line(
                "[NEW] Controller 0E:D9:C1:8D:89:37 Mazda Greenlight [default]",
                1_310,
                true,
                true,
                120
            )
            .is_empty()
        );
        assert_eq!(
            gate.on_tick(1_300 + BLUEZ_DISCOVERABLE_PACE_MS, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );

        // Explicit failure detection on `"Failed to register agent object"`.
        let mut fail_gate = BluezSessionInitGate::new(2_000);
        assert!(
            fail_gate
                .on_pty_line(
                    "[bluetooth]# Failed to register agent object",
                    2_050,
                    true,
                    true,
                    120
                )
                .is_empty()
        );
        assert!(fail_gate.agent_failed());
        assert!(!fail_gate.is_ready());

        // Bounded 2 s fallback flushes only if an older/custom bluetoothctl omits `Agent registered`.
        assert!(fail_gate.on_tick(3_999, true, true, 120).is_empty());
        let fallback = fail_gate.on_tick(4_000, true, true, 120);
        assert!(fail_gate.is_ready());
        assert_eq!(fallback.first().map(String::as_str), Some("default-agent"));
        assert!(!fallback.iter().any(|c| c == "discoverable on"));
        assert_eq!(
            fail_gate.on_tick(4_000 + BLUEZ_DISCOVERABLE_PACE_MS, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );
    }

    #[test]
    fn startup_zero_bonded_auto_arms_120s_window_respects_coex_and_unavailable_notice() {
        // 1. Fresh zero-bonded startup auto-arms ONE bounded 120 s Discoverable+Pairable window.
        let mut ctrl = PairingController::new(MockBluetoothBackend::default());
        let mut engine = KodoEngine::new_live();
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::BluezReady { paired_count: 0 });
        ctrl.tick(2_000, &mut engine, 2.0);
        assert!(ctrl.is_discoverable());
        assert_eq!(ctrl.backend().discoverable_calls, vec![(true, 120)]);
        assert_eq!(ctrl.backend().pairable_calls, vec![true]);

        // CarPlay connect immediately shuts off discoverability (WL1285Q coex #11).
        ctrl.on_carplay_session_state(true, Some("Driver iPhone"), 5_000, &mut engine, 5.0);
        assert!(!ctrl.is_discoverable());
        assert_eq!(
            ctrl.backend().discoverable_calls.last().copied(),
            Some((false, 0))
        );
        assert_eq!(ctrl.backend().pairable_calls.last().copied(), Some(false));

        // Duplicate BluezReady never re-arms auto-pairing; explicit Pair iPhone still works after disconnect.
        ctrl.on_carplay_session_state(false, None, 6_000, &mut engine, 6.0);
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::BluezReady { paired_count: 0 });
        ctrl.tick(7_000, &mut engine, 7.0);
        assert!(!ctrl.is_discoverable());

        ctrl.start_pairing(8_000, &mut engine);
        assert!(ctrl.is_discoverable());

        // Missing bluetoothctl Notice clears active countdown and displays status notice.
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::Notice(
                BT_PAIRING_UNAVAILABLE_NOTICE.to_string(),
            ));
        ctrl.tick(9_000, &mut engine, 9.0);
        assert!(!ctrl.is_discoverable());
        assert_eq!(
            engine.frame().status_notice.as_str(),
            BT_PAIRING_UNAVAILABLE_NOTICE
        );

        // 2. Startup with >= 1 bonded iPhone does NOT auto-arm discoverability (0% scan duty cycle!).
        let mut bonded_ctrl = PairingController::new(MockBluetoothBackend::default());
        let mut engine2 = KodoEngine::new_live();
        bonded_ctrl
            .backend_mut()
            .pending_events
            .push(BtBackendEvent::BluezReady { paired_count: 1 });
        bonded_ctrl.tick(2_000, &mut engine2, 2.0);
        assert!(!bonded_ctrl.is_discoverable());
        assert!(bonded_ctrl.backend().discoverable_calls.is_empty());

        // 3. Zero-bonded startup when CarPlay is already live does NOT arm discoverability.
        let mut live_ctrl = PairingController::new(MockBluetoothBackend::default());
        let mut engine3 = KodoEngine::new_live();
        live_ctrl.on_carplay_session_state(true, None, 1_000, &mut engine3, 1.0);
        live_ctrl
            .backend_mut()
            .pending_events
            .push(BtBackendEvent::BluezReady { paired_count: 0 });
        live_ctrl.tick(2_000, &mut engine3, 2.0);
        assert!(!live_ctrl.is_discoverable());
        assert!(live_ctrl.backend().discoverable_calls.is_empty());
    }

    #[test]
    fn drive2_fresh_pair_authorize_service_prompt_and_post_ssp_handoff_grace() {
        // (a) Non-newline BlueZ Authorize service prompt (iAP2 CarPlay UUID) MUST flush immediately!
        let mut scanner = PtyPromptScanner::new();
        let out = scanner.feed_bytes(
            b"\x1b[0;94m[bluetooth]# \x1b[0m[agent] Authorize service 00000000-deca-fade-deca-deafdecacaff (yes/no): ",
        );
        assert_eq!(
            out,
            vec![
                "[bluetooth]# [agent] Authorize service 00000000-deca-fade-deca-deafdecacaff (yes/no):"
                    .to_string()
            ]
        );
        assert!(is_bluetoothctl_authorize_prompt(&out[0]));
        assert!(is_bluetoothctl_authorize_prompt(
            "[agent] Request authorization (yes/no):"
        ));
        assert!(!is_bluetoothctl_authorize_prompt(
            "[NEW] Device E4:53:41:B8:C2:05 [agent] Authorize service 00000000-deca-fade-deca-deafdecacaff (yes/no):"
        ));
        assert_eq!(
            build_post_ssp_accept_cmds("E4:53:41:B8:C2:05"),
            vec!["yes".to_string(), "trust E4:53:41:B8:C2:05".to_string()]
        );
        assert_eq!(
            format_bluetoothctl_trust_cmd("E4:53:41:B8:C2:05"),
            Some("trust E4:53:41:B8:C2:05".to_string())
        );
        assert_eq!(
            format_bluetoothctl_trust_cmd("E4:53:41:B8:C2:05\npower off"),
            None
        );

        // (b) RespondSsp(true) MUST close discoverability immediately while keeping pairable/agent
        // alive through the post-SSP trust/authorization handoff window (until CarPlay connects or
        // 15 s grace expires)!
        let mut ctrl = PairingController::new(MockBluetoothBackend::default());
        let mut engine = KodoEngine::new_live();
        ctrl.start_pairing(1_000, &mut engine);
        ctrl.inject_ssp_request(
            "E4:53:41:B8:C2:05".into(),
            "Driver iPhone".into(),
            482_910,
            2_000,
            &mut engine,
            2.0,
        );
        ctrl.respond_ssp(true, 3_000, &mut engine);
        assert!(!ctrl.is_discoverable());
        assert_eq!(
            ctrl.backend().discoverable_calls.last().copied(),
            Some((false, 0))
        );
        // MUST NOT have turned pairable off immediately on SSP accept!
        assert_eq!(ctrl.backend().pairable_calls, vec![true]);

        // Still alive at +10s; closes cleanly when CarPlay connects (WL1285Q coex)!
        ctrl.tick(13_000, &mut engine, 13.0);
        assert_eq!(ctrl.backend().pairable_calls, vec![true]);
        ctrl.on_carplay_session_state(true, Some("Driver iPhone"), 14_000, &mut engine, 14.0);
        assert_eq!(ctrl.backend().pairable_calls.last().copied(), Some(false));

        // (c) If CarPlay does not connect, 15 s post-SSP grace auto-closes pairable cleanly!
        let mut ctrl2 = PairingController::new(MockBluetoothBackend::default());
        let mut engine2 = KodoEngine::new_live();
        ctrl2.start_pairing(1_000, &mut engine2);
        ctrl2.inject_ssp_request(
            "E4:53:41:B8:C2:05".into(),
            "Driver iPhone".into(),
            123_456,
            2_000,
            &mut engine2,
            2.0,
        );
        ctrl2.respond_ssp(true, 3_000, &mut engine2);
        ctrl2.tick(17_999, &mut engine2, 17.999);
        assert_eq!(ctrl2.backend().pairable_calls, vec![true]);
        ctrl2.tick(18_000, &mut engine2, 18.0);
        assert_eq!(ctrl2.backend().pairable_calls, vec![true, false]);
    }

    #[test]
    fn drive4_bench_discoverable_pacing_and_bounded_retry_on_failed_to_set() {
        // 1. Exact Drive #4 bench startup race:
        //    `Agent registered` MUST NOT emit `discoverable on` in the same 0-ms burst as
        //    `power on`/`pairable on`; waits for `Changing pairable on succeeded`.
        let mut gate = BluezSessionInitGate::new(1_000);
        let init_cmds = gate.on_pty_line("Agent registered", 1_100, true, true, 120);
        assert!(
            !init_cmds.iter().any(|c| c == "discoverable on"),
            "must pace discoverable on after pairable on instead of 0-ms burst: {init_cmds:?}"
        );
        assert!(init_cmds.iter().any(|c| c == "pairable on"));

        let after_pairable =
            gate.on_pty_line("Changing pairable on succeeded", 1_150, true, true, 120);
        assert_eq!(
            after_pairable,
            vec!["discoverable-timeout 120", "discoverable on"]
        );

        // 2. Exact bench failure (`HCI_Write_Current_IAC_LAP -EINVAL`):
        //    retries after 500 ms backoff, then cancels immediately on `Changing discoverable on succeeded`!
        assert!(
            gate.on_pty_line(
                "[bluetooth]# Failed to set discoverable on: org.bluez.Error.Failed",
                1_200,
                true,
                true,
                120
            )
            .is_empty()
        );
        assert!(gate.on_tick(1_699, true, true, 120).is_empty());
        assert_eq!(gate.discoverable_retries_used(), 0);

        let retry1 = gate.on_tick(1_700, true, true, 120);
        assert_eq!(retry1, vec!["discoverable-timeout 120", "discoverable on"]);
        assert_eq!(gate.discoverable_retries_used(), 1);

        // Second failure -> retry #2 at +500 ms -> succeeds -> cancels all further retries!
        assert!(
            gate.on_pty_line(
                "Failed to set discoverable on: org.bluez.Error.Failed",
                1_720,
                true,
                true,
                120
            )
            .is_empty()
        );
        assert!(gate.on_tick(2_219, true, true, 120).is_empty());
        assert_eq!(
            gate.on_tick(2_220, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );
        assert_eq!(gate.discoverable_retries_used(), 2);

        assert!(
            gate.on_pty_line("Changing discoverable on succeeded", 2_260, true, true, 120)
                .is_empty()
        );
        assert_eq!(gate.discoverable_retries_used(), 0);
        assert!(gate.on_tick(5_000, true, true, 120).is_empty());

        // 3. `Discoverable: yes` OR `discoverable_on == false` cancels pending retry immediately!
        assert!(
            gate.on_pty_line(
                "Failed to set discoverable on: org.bluez.Error.Failed",
                5_100,
                true,
                true,
                120
            )
            .is_empty()
        );
        assert!(
            gate.on_pty_line(
                "[CHG] Controller 0E:D9:C1:8D:89:37 Discoverable: yes",
                5_200,
                true,
                true,
                120
            )
            .is_empty()
        );
        assert!(gate.on_tick(6_000, true, true, 120).is_empty());

        assert!(
            gate.on_pty_line(
                "Failed to set discoverable on: org.bluez.Error.Failed",
                6_100,
                true,
                true,
                120
            )
            .is_empty()
        );
        assert!(gate.on_tick(6_700, false, false, 120).is_empty());
        assert_eq!(gate.discoverable_retries_used(), 0);

        // 4. 300 ms pacing fallback when adapter is already pairable (no `Changing pairable on succeeded`).
        let mut paced = BluezSessionInitGate::new(0);
        let _ = paced.on_pty_line("Agent registered", 100, true, true, 120);
        assert!(paced.on_tick(399, true, true, 120).is_empty());
        assert_eq!(
            paced.on_tick(400, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );

        // 5. Bounded max-retry cap (`BLUEZ_MODE_MAX_RETRIES == 5`): never spins endlessly!
        let mut capped = BluezSessionInitGate::new(0);
        let _ = capped.on_pty_line("Agent registered", 100, true, true, 120);
        let _ = capped.on_pty_line("Changing pairable on succeeded", 150, true, true, 120);
        let mut t = 200u64;
        for attempt in 1..=BLUEZ_MODE_MAX_RETRIES {
            assert!(
                capped
                    .on_pty_line(
                        "Failed to set discoverable on: org.bluez.Error.Failed",
                        t,
                        true,
                        true,
                        120
                    )
                    .is_empty()
            );
            t += BLUEZ_MODE_RETRY_BACKOFF_MS;
            assert_eq!(
                capped.on_tick(t, true, true, 120),
                vec!["discoverable-timeout 120", "discoverable on"]
            );
            assert_eq!(capped.discoverable_retries_used(), attempt);
            t += 20;
        }
        // 6th failure exceeds cap -> ZERO further retries!
        assert!(
            capped
                .on_pty_line(
                    "Failed to set discoverable on: org.bluez.Error.Failed",
                    t,
                    true,
                    true,
                    120
                )
                .is_empty()
        );
        assert!(capped.on_tick(t + 5_000, true, true, 120).is_empty());
        assert_eq!(capped.discoverable_retries_used(), BLUEZ_MODE_MAX_RETRIES);

        // 6. `Failed to set pairable on` retries with 500 ms backoff and re-arms paced discoverable!
        let mut pair_retry = BluezSessionInitGate::new(0);
        let _ = pair_retry.on_pty_line("Agent registered", 100, true, true, 120);
        assert!(
            pair_retry
                .on_pty_line(
                    "Failed to set pairable on: org.bluez.Error.Failed",
                    140,
                    true,
                    true,
                    120
                )
                .is_empty()
        );
        // Must NOT fire discoverable early while pairable failed!
        assert!(pair_retry.on_tick(639, true, true, 120).is_empty());
        assert_eq!(pair_retry.on_tick(640, true, true, 120), vec!["pairable on"]);
        assert_eq!(pair_retry.pairable_retries_used(), 1);
        assert_eq!(
            pair_retry.on_pty_line("Changing pairable on succeeded", 680, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );
        assert_eq!(pair_retry.pairable_retries_used(), 0);

        // 7. Runtime `on_set_discoverable(true)` on an already-ready session is also paced!
        assert_eq!(pair_retry.on_set_discoverable(true, 2_000), vec!["pairable on"]);
        assert!(pair_retry.on_tick(2_299, true, true, 120).is_empty());
        assert_eq!(
            pair_retry.on_tick(2_300, true, true, 120),
            vec!["discoverable-timeout 120", "discoverable on"]
        );
        assert_eq!(
            pair_retry.on_set_discoverable(false, 2_500),
            vec!["discoverable off"]
        );
    }

    #[test]
    fn drive5_forget_paired_device_cancel_connect_and_mac_injection_guard() {
        // 1. Strict MAC validation prevents bluetoothctl stdin/argv injection!
        assert_eq!(
            build_forget_device_cmds("AA:BB:CC:DD:EE:FF"),
            vec![
                "disconnect AA:BB:CC:DD:EE:FF",
                "untrust AA:BB:CC:DD:EE:FF",
                "remove AA:BB:CC:DD:EE:FF",
            ]
        );
        assert_eq!(
            build_disconnect_device_cmd("AA:BB:CC:DD:EE:FF"),
            Some("disconnect AA:BB:CC:DD:EE:FF".to_string())
        );
        for bad in [
            "AA:BB:CC:DD:EE:FF\nremove all",
            "AA:BB:CC:DD:EE:FF; rm -rf /",
            "not-a-mac",
            "",
            "carplay:Alex's iPhone",
        ] {
            assert!(
                build_forget_device_cmds(bad).is_empty(),
                "must reject injected/invalid MAC: {bad:?}"
            );
            assert!(
                build_disconnect_device_cmd(bad).is_none(),
                "must reject injected/invalid MAC: {bad:?}"
            );
        }

        // 2. PairingController: connect switch cancels prior connect, cancel_connect disconnects,
        //    and forget_device cancels active pairing/SSP, removes immediately, and reconciles cleanly!
        let mut engine = KodoEngine::new_live();
        let mut ctrl = PairingController::new(MockBluetoothBackend::default());
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::PairedDevices(vec![
                ("AA:BB:CC:DD:EE:01".into(), "Alex's iPhone".into()),
                ("AA:BB:CC:DD:EE:02".into(), "Sarah's iPhone".into()),
            ]));
        ctrl.tick(1_000, &mut engine, 1.0);
        assert_eq!(ctrl.paired_devices().len(), 2);
        assert_eq!(engine.paired_devices().len(), 2);

        // Connect device 0 -> switch to device 1 -> disconnects 0 before connecting 1!
        ctrl.connect_device(0, &mut engine);
        assert!(ctrl.paired_devices()[0].connecting);
        assert_eq!(ctrl.backend().connect_calls, vec!["AA:BB:CC:DD:EE:01"]);
        ctrl.connect_device(1, &mut engine);
        assert!(!ctrl.paired_devices()[0].connecting);
        assert!(ctrl.paired_devices()[1].connecting);
        assert_eq!(ctrl.backend().disconnect_calls, vec!["AA:BB:CC:DD:EE:01"]);
        assert_eq!(
            ctrl.backend().connect_calls,
            vec!["AA:BB:CC:DD:EE:01", "AA:BB:CC:DD:EE:02"]
        );

        // Cancel connect while pairing/discoverable is active stops both connect & discoverable!
        ctrl.start_pairing(2_000, &mut engine);
        assert!(ctrl.is_discoverable());
        ctrl.cancel_connect(&mut engine);
        assert!(!ctrl.paired_devices()[1].connecting);
        assert!(!ctrl.is_discoverable());
        assert_eq!(
            ctrl.backend().disconnect_calls,
            vec!["AA:BB:CC:DD:EE:01", "AA:BB:CC:DD:EE:02"]
        );
        assert!(ctrl.backend().discoverable_calls.last() == Some(&(false, 0)));

        // Out-of-bounds forget is safe no-op.
        ctrl.forget_device(99, "Nobody", &mut engine, 2.5);
        assert_eq!(ctrl.paired_devices().len(), 2);
        assert!(ctrl.backend().forget_calls.is_empty());

        // P1 same-frame reorder guard: mismatched expected_name fails closed (NEVER deletes wrong phone!).
        ctrl.forget_device(0, "Sarah's iPhone", &mut engine, 2.6);
        assert_eq!(ctrl.paired_devices().len(), 2);
        assert_eq!(ctrl.paired_devices()[0].address, "AA:BB:CC:DD:EE:01");
        assert!(ctrl.backend().forget_calls.is_empty());

        // Forget device 0 while an SSP request for it is active cancels SSP FIRST!
        ctrl.inject_ssp_request(
            "AA:BB:CC:DD:EE:01".into(),
            "Alex's iPhone".into(),
            123_456,
            3_000,
            &mut engine,
            3.0,
        );
        assert!(ctrl.active_ssp().is_some());
        ctrl.forget_device(0, "Alex's iPhone", &mut engine, 3.1);
        assert!(ctrl.active_ssp().is_none());
        assert_eq!(
            ctrl.backend().ssp_responses,
            vec![("AA:BB:CC:DD:EE:01".into(), false)]
        );
        assert_eq!(
            ctrl.backend().forget_calls,
            vec![("AA:BB:CC:DD:EE:01".into(), "Alex's iPhone".into())]
        );
        assert_eq!(ctrl.paired_devices().len(), 1);
        assert_eq!(ctrl.paired_devices()[0].address, "AA:BB:CC:DD:EE:02");
        assert_eq!(engine.paired_devices().len(), 1);

        // Reconcile authoritative BlueZ snapshot after forget -> zero resurrection!
        ctrl.backend_mut()
            .pending_events
            .push(BtBackendEvent::PairedDevices(vec![(
                "AA:BB:CC:DD:EE:02".into(),
                "Sarah's iPhone".into(),
            )]));
        ctrl.tick(3_500, &mut engine, 3.5);
        assert_eq!(ctrl.paired_devices().len(), 1);

        // Forget last remaining device -> stays empty with zero auto-discoverable!
        let last_out = ctrl.forget_device(0, "Sarah's iPhone", &mut engine, 4.0);
        assert_eq!(
            last_out,
            Some(ForgetDeviceOutcome {
                bt_mac: Some("AA:BB:CC:DD:EE:02".into()),
                was_active_or_last: true,
            })
        );
        assert!(ctrl.paired_devices().is_empty());
        assert!(engine.paired_devices().is_empty());
        assert!(!ctrl.is_discoverable());
        assert_eq!(ctrl.backend().forget_calls.len(), 2);

        // 3. Drive #8: clear_bt_last_file_nofollow removes matching MAC / all and rejects symlinks!
        let tmp = std::env::temp_dir().join(format!(
            "greenlight_bt_last_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let bt_last = tmp.join("bt-last.txt");
        std::fs::write(&bt_last, "E4:53:41:B8:C2:05\n").unwrap();
        // Mismatched MAC leaves file untouched
        assert!(!clear_bt_last_file_nofollow(&bt_last, Some("AA:BB:CC:DD:EE:01")));
        assert!(bt_last.exists());
        // Case-insensitive matching MAC deletes cleanly
        assert!(clear_bt_last_file_nofollow(&bt_last, Some("e4:53:41:b8:c2:05")));
        assert!(!bt_last.exists());
        // Symlink target is rejected fail-closed!
        #[cfg(unix)]
        {
            let real = tmp.join("victim.txt");
            std::fs::write(&real, "E4:53:41:B8:C2:05\n").unwrap();
            std::os::unix::fs::symlink(&real, &bt_last).unwrap();
            assert!(!clear_bt_last_file_nofollow(&bt_last, None));
            assert!(real.exists());
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
