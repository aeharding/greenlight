//! Greenlight OS Wireless CarPlay Pairing, Direct BlueZ D-Bus Agent, Timezone Civil Date
//! Formatter, & 1-Tap Stock Mazda Recovery (#28 & #29).
//!
//! Pure-Rust state machine (`PairingController`, `TimezoneChoice`, `format_local_clock_and_date`,
//! `bluez_dbus::BluezDbusClient`, `is_valid_bt_mac`, `is_safe_removable_vfat_device`,
//! `clear_dir_contents_nofollow`) compiles and unit-tests deterministically on macOS and ARMv7
//! Linux; non-blocking Linux BlueZ D-Bus + Stock Mazda recovery worker lives under
//! `#[cfg(target_os = "linux")]` so the 60 Hz GLES2 VSYNC loop never blocks.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

#[path = "bluez_dbus.rs"]
pub mod bluez_dbus;

use greenlight_kodo::state::{KodoEngine, KodoInput, PairedDeviceUi, StackStr};
use std::io::Read;
use std::path::{Path, PathBuf};

/// Bounded Bluetooth Discoverable + Pairable window (120 s, WL1285Q #11 scan duty cycle).
pub const PAIRING_WINDOW_MS: u64 = 120_000;
/// Maximum lifetime of an unanswered 6-digit Bluetooth SSP confirmation prompt (30 s).
pub const SSP_CONFIRM_TIMEOUT_MS: u64 = 30_000;
/// Post-SSP handoff grace window (15 s) keeping Pairable alive until `Paired`/`Trusted` settle.
pub const POST_SSP_HANDOFF_GRACE_MS: u64 = 15_000;
/// Minimum valid wall clock (`2020-01-01 00:00:00 UTC`); below this Kodo omits clock/date.
pub const MIN_VALID_UNIX_SECS: i64 = 1_577_836_800;
/// Maximum formatted Unix timestamp (`9999-12-31 23:59:59 UTC`) to avoid i32 calendar overflow.
pub const MAX_VALID_UNIX_SECS: i64 = 253_402_300_799;
/// Default advertised Bluetooth adapter name for first-time pairing instructions.
pub const DEFAULT_BT_ADAPTER_NAME: &str = "Mazda Greenlight";
/// User-facing status notice emitted when BlueZ / system D-Bus is unavailable in the image.
pub const BT_PAIRING_UNAVAILABLE_NOTICE: &str = "Bluetooth Pairing Unavailable";
/// Default `GL_DATA` persistent root (exact match to `init` & `greenlight-persist`).
pub const DEFAULT_GL_DATA_DIR: &str = "/mnt/data/greenlight-data";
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
        let l = tz.trim().to_ascii_lowercase();
        if l.contains("new_york") || l.contains("eastern") || l.starts_with("est") || l.starts_with("edt") {
            Self::Eastern
        } else if l.contains("chicago") || l.contains("central") || l.starts_with("cst") || l.starts_with("cdt") {
            Self::Central
        } else if l.contains("denver") || l.contains("mountain") || l.contains("phoenix") || l.starts_with("mst") || l.starts_with("mdt") {
            Self::Mountain
        } else if l.contains("los_angeles") || l.contains("pacific") || l.starts_with("pst") || l.starts_with("pdt") {
            Self::Pacific
        } else if l == "utc" || l == "gmt" || l.contains("utc") {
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

fn civil_from_days(z: i64) -> (i32, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    ((y + i64::from(m <= 2)).clamp(1970, 9999) as i32, m as u32, d as u32)
}

fn days_from_civil(y: i32, m: u32, d: u32) -> i64 {
    let y = y as i64 - i64::from(m <= 2);
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = (y - era * 400) as u64;
    let m_adj = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * m_adj + 2) / 5 + (d as u64) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + (doe as i64) - 719_468
}

fn weekday_from_days(days: i64) -> usize {
    (days + 4).rem_euclid(7) as usize
}

fn is_us_dst(unix_secs: i64, std_offset_hours: i32) -> bool {
    let std_secs = unix_secs.saturating_add(i64::from(std_offset_hours) * 3600);
    let (year, _, _) = civil_from_days(std_secs.div_euclid(86_400));
    let mar1 = days_from_civil(year, 3, 1);
    let mar_second_sun = mar1 + ((7 - weekday_from_days(mar1) as i64) % 7) + 7;
    let dst_start_utc = mar_second_sun * 86_400 + 2 * 3600 - i64::from(std_offset_hours) * 3600;
    let nov1 = days_from_civil(year, 11, 1);
    let nov_first_sun = nov1 + ((7 - weekday_from_days(nov1) as i64) % 7);
    let dst_end_utc = nov_first_sun * 86_400 + 2 * 3600 - i64::from(std_offset_hours + 1) * 3600;
    unix_secs >= dst_start_utc && unix_secs < dst_end_utc
}

/// Format wall-clock `unix_secs` in the driver's selected [`TimezoneChoice`] with zero allocation.
pub fn format_local_clock_and_date(unix_secs: i64, tz: TimezoneChoice) -> LocalClockSnapshot {
    use core::fmt::Write as _;
    if !(MIN_VALID_UNIX_SECS..=MAX_VALID_UNIX_SECS).contains(&unix_secs) {
        return LocalClockSnapshot { hour_24: 0, minute: 0, date_label: StackStr::new(), valid: false };
    }
    let std_off = tz.standard_offset_hours();
    let dst = i32::from(tz.observes_us_dst() && is_us_dst(unix_secs, std_off));
    let local_secs = unix_secs + i64::from(std_off + dst) * 3600;
    let days = local_secs.div_euclid(86_400);
    let sec_of_day = local_secs.rem_euclid(86_400);
    let (_year, month, day) = civil_from_days(days);
    const WEEKDAYS: [&str; 7] = ["SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"];
    const MONTHS: [&str; 12] = ["JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"];
    let mut date_label = StackStr::<24>::new();
    let _ = write!(date_label, "{} · {} {day}", WEEKDAYS[weekday_from_days(days)], MONTHS[(month.saturating_sub(1) as usize).min(11)]);
    LocalClockSnapshot {
        hour_24: (sec_of_day / 3600) as u8,
        minute: ((sec_of_day % 3600) / 60) as u8,
        date_label,
        valid: true,
    }
}

/// Detect whether removable persistent `GL_DATA` storage is mounted & writable (#27/#29 seam).
pub fn detect_persistent_data_dir() -> Option<PathBuf> {
    let dir = std::env::var("GREENLIGHT_DATA_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(DEFAULT_GL_DATA_DIR));
    std::fs::symlink_metadata(&dir)
        .ok()
        .filter(|m| m.file_type().is_dir())
        .map(|_| dir)
}

/// Strictly validate a canonical 17-character Bluetooth MAC address (`AA:BB:CC:DD:EE:FF`).
pub fn is_valid_bt_mac(addr: &str) -> bool {
    let b = addr.as_bytes();
    b.len() == 17
        && b.iter().enumerate().all(|(i, &ch)| {
            if matches!(i, 2 | 5 | 8 | 11 | 14) { ch == b':' } else { ch.is_ascii_hexdigit() }
        })
}

/// Zero-brick device guard for FAT32 `CMUBOOT` mount/remount: accepts ONLY removable `/dev/sd[a-z][0-9]+`
/// partitions with `vfat`/`msdos` filesystem (unconditionally rejects eMMC/NOR/tmpfs).
pub fn is_safe_removable_vfat_device(dev: &str, fstype: &str) -> bool {
    matches!(fstype, "vfat" | "msdos" | "fat32")
        && dev.strip_prefix("/dev/sd").is_some_and(|rest| {
            let bytes = rest.as_bytes();
            bytes.len() >= 2 && bytes[0].is_ascii_lowercase() && bytes[1..].iter().all(u8::is_ascii_digit)
        })
}

/// Pure-Rust 512-byte FAT32 / FAT16 BPB volume-label parser (zero `blkid` dependency).
pub fn parse_fat_bpb_volume_label(sector: &[u8; 512]) -> Option<String> {
    if sector[510] != 0x55 || sector[511] != 0xAA {
        return None;
    }
    let raw = if &sector[82..87] == b"FAT32" {
        &sector[71..82]
    } else if &sector[54..58] == b"FAT1" {
        &sector[43..54]
    } else {
        return None;
    };
    let lbl: String = raw
        .iter()
        .copied()
        .take_while(|&b| b != 0)
        .filter(|b| (0x20..=0x7e).contains(b))
        .map(|b| b as char)
        .collect();
    Some(lbl.trim_end().to_string())
}

/// Zero-brick sysfs check for removable USB/SD `/dev/sd*` block devices (rejects internal eMMC/NOR).
pub fn is_safe_removable_sd_sysfs(removable_txt: Option<&str>, dev_realpath: Option<&str>) -> bool {
    const FORBIDDEN: [&str; 9] = [
        "mmcblk", "mtd", "ecspi1", "gpmi", "usdhc3", "usdhc4",
        "2198000.usdhc", "219c000.usdhc", "2008000.ecspi",
    ];
    if dev_realpath.is_some_and(|rp| FORBIDDEN.iter().any(|bad| rp.contains(bad))) {
        return false;
    }
    removable_txt.map(str::trim) == Some("1") || dev_realpath.is_some_and(|rp| rp.contains("/usb"))
}

fn read_bounded_regular_file_nofollow(path: &Path, max_bytes: usize) -> Option<String> {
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

/// Safely remove `/var/lib/greenlight/carplay/bt-last.txt` without following symlinks.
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
#[cfg(target_os = "linux")]
fn clear_legacy_paired_mac_nofollow(persist_dir: &Path) {
    let Ok(meta) = std::fs::symlink_metadata(persist_dir) else { return; };
    if meta.file_type().is_symlink() || !meta.file_type().is_dir() { return; }
    let p = persist_dir.join("last_paired_iphone_mac");
    if std::fs::symlink_metadata(&p).is_ok_and(|cm| cm.file_type().is_file()) {
        let _ = std::fs::remove_file(&p);
    }
}

/// Parse `/proc/mounts` to find the top-most mount covering `target_dir`: `(device, fstype, is_ro)`.
pub fn parse_proc_mounts_entry(proc_mounts: &str, target_dir: &str) -> Option<(String, String, bool)> {
    let norm_target = target_dir.trim_end_matches('/');
    let mut found = None;
    for line in proc_mounts.lines() {
        let mut f = line.split_whitespace();
        let (Some(dev), Some(mnt_raw), Some(fstype), Some(opts)) = (f.next(), f.next(), f.next(), f.next()) else {
            continue;
        };
        if mnt_raw.replace("\\040", " ").trim_end_matches('/') == norm_target {
            found = Some((dev.to_string(), fstype.to_string(), opts.split(',').any(|o| o == "ro")));
        }
    }
    found
}

/// Safely remove all children inside `dir` without following symlinks or deleting `dir` itself.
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
        return Err(format!("refusing to traverse non-directory or symlink {}", dir.display()));
    }
    let mut removed = 0usize;
    for entry_res in std::fs::read_dir(dir).map_err(|e| format!("read_dir {}: {e}", dir.display()))? {
        let path = entry_res.map_err(|e| format!("dir entry in {}: {e}", dir.display()))?.path();
        let ft = std::fs::symlink_metadata(&path)
            .map_err(|e| format!("lstat {}: {e}", path.display()))?
            .file_type();
        if ft.is_symlink() || !ft.is_dir() {
            std::fs::remove_file(&path).map_err(|e| format!("unlink {}: {e}", path.display()))?;
            removed += 1;
        } else {
            removed += clear_dir_contents_inner(&path, depth + 1)?;
            std::fs::remove_dir(&path).map_err(|e| format!("rmdir {}: {e}", path.display()))?;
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
    BluezReady { paired_count: usize },
    #[allow(dead_code)]
    SspConfirmRequest { device_addr: String, device_name: String, passkey: u32 },
    SspConfirmCancelled,
    Notice(String),
}

/// Hardware/OS abstraction for BlueZ pairing, device connect, clear pairings, and stock reboot.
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
    fn set_discoverable(&mut self, enabled: bool, timeout_s: u16) { self.discoverable_calls.push((enabled, timeout_s)); }
    fn set_pairable(&mut self, enabled: bool) { self.pairable_calls.push(enabled); }
    fn respond_ssp(&mut self, addr: &str, accepted: bool) { self.ssp_responses.push((addr.into(), accepted)); }
    fn connect_device(&mut self, addr: &str) { self.connect_calls.push(addr.into()); }
    fn disconnect_device(&mut self, addr: &str) { self.disconnect_calls.push(addr.into()); }
    fn forget_device(&mut self, addr: &str, name: &str) { self.forget_calls.push((addr.into(), name.into())); }
    fn clear_all_pairings(&mut self) { self.clear_pairings_calls += 1; }
    fn retry_carplay(&mut self) { self.retry_carplay_calls += 1; }
    fn request_reboot_to_stock(&mut self) { self.reboot_to_stock_calls += 1; }
    fn poll_events(&mut self) -> Vec<BtBackendEvent> { std::mem::take(&mut self.pending_events) }
}

/// Outcome of forgetting a single paired phone via [`PairingController::forget_device`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForgetDeviceOutcome {
    pub bt_mac: Option<String>,
    pub was_active_or_last: bool,
}

/// Outcome of disconnecting an active paired phone without removing its pairing/bond.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DisconnectDeviceOutcome {
    pub bt_mac: Option<String>,
    pub was_active: bool,
}

/// Pure-Rust Bluetooth pairing & device coordinator (#28 & #29).
///
/// Enforces 120 s bounded discoverability, WL1285Q Wi-Fi/BT coex (`discoverable = off` whenever
/// CarPlay is live), 1-step phone switching, and fail-closed forget/clear semantics.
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
    pub fn backend(&self) -> &B { &self.backend }
    #[cfg(test)]
    pub fn backend_mut(&mut self) -> &mut B { &mut self.backend }
    #[cfg(test)]
    pub fn is_discoverable(&self) -> bool { self.discoverable_until_ms.is_some() }
    #[cfg(test)]
    pub fn paired_devices(&self) -> &[PairedDeviceRecord] { &self.paired_devices }
    #[cfg(test)]
    pub fn active_ssp(&self) -> Option<&SspRequest> { self.active_ssp.as_ref() }
    pub fn fault_reason(&self) -> Option<&str> { self.fault_reason.as_deref() }

    /// Begin bounded 120 s Bluetooth Discoverable + Pairable window.
    pub fn start_pairing(&mut self, now_ms: u64, engine: &mut KodoEngine) {
        self.startup_auto_pairing_checked = true;
        if self.carplay_live {
            self.cancel_pairing(false, engine);
            return;
        }
        let secs = (PAIRING_WINDOW_MS / 1000) as u16;
        self.discoverable_until_ms = Some(now_ms.saturating_add(PAIRING_WINDOW_MS));
        self.post_ssp_handoff_until_ms = None;
        self.pairing_expired = false;
        self.last_pushed_remaining_s = i32::from(secs);
        self.backend.set_pairable(true);
        self.backend.set_discoverable(true, secs);
        engine.set_pairing_state(true, f32::from(secs), false, &self.bt_adapter_name);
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
        let clean = device_name.trim();
        let clean_name = if clean.is_empty() { "iPhone".to_string() } else { clean.to_string() };
        let passkey = passkey % 1_000_000;
        self.active_ssp = Some(SspRequest {
            device_addr,
            device_name: clean_name.clone(),
            passkey,
            received_at_ms: now_ms,
        });
        engine.handle_input(
            KodoInput::SspConfirmRequest { device_name: StackStr::from_str_trunc(&clean_name), passkey },
            now_s,
        );
    }

    /// Deliver the driver's Pair / Cancel response to the BlueZ agent.
    pub fn respond_ssp(&mut self, accepted: bool, now_ms: u64, engine: &mut KodoEngine) {
        let Some(req) = self.active_ssp.take() else { return; };
        self.backend.respond_ssp(&req.device_addr, accepted);
        if accepted {
            self.upsert_paired_device(&req.device_addr, &req.device_name, false, true, now_ms);
            self.sync_devices_to_kodo(engine);
            let was_disc = self.discoverable_until_ms.take().is_some();
            self.pairing_expired = false;
            self.last_pushed_remaining_s = -1;
            if was_disc {
                self.backend.set_discoverable(false, 0);
            }
            self.post_ssp_handoff_until_ms = Some(now_ms.saturating_add(POST_SSP_HANDOFF_GRACE_MS));
            engine.set_pairing_state(false, 0.0, false, &self.bt_adapter_name);
        }
    }

    fn is_pairing_active(&self) -> bool {
        self.discoverable_until_ms.is_some() || self.post_ssp_handoff_until_ms.is_some()
    }

    fn cancel_pairing_if_active(&mut self, engine: &mut KodoEngine) {
        if self.is_pairing_active() {
            self.cancel_pairing(false, engine);
        }
    }

    fn get_verified_device(
        &mut self,
        idx: usize,
        expected_name: &str,
        engine: &mut KodoEngine,
    ) -> Option<PairedDeviceRecord> {
        let dev = self.paired_devices.get(idx).cloned()?;
        if !expected_name.is_empty() && StackStr::<32>::from_str_trunc(&dev.name).as_str() != expected_name {
            self.sync_devices_to_kodo(engine);
            return None;
        }
        Some(dev)
    }

    fn clear_all_active_flags(&mut self) {
        for d in &mut self.paired_devices {
            d.connected = false;
            d.connecting = false;
        }
    }

    fn disconnect_valid_addrs(&mut self, addrs: impl IntoIterator<Item = String>) -> Option<String> {
        let mut first_mac = None;
        for addr in addrs {
            if is_valid_bt_mac(&addr) {
                if first_mac.is_none() {
                    first_mac = Some(addr.clone());
                }
                self.backend.disconnect_device(&addr);
            }
        }
        first_mac
    }

    /// Initiate 1-step connection/switch to paired phone `idx` (disconnects prior phone, keeps bond).
    pub fn connect_device(&mut self, idx: usize, engine: &mut KodoEngine) -> Option<DisconnectDeviceOutcome> {
        let dev = self.paired_devices.get(idx).cloned()?;
        let prev_others: Vec<(String, bool)> = self
            .paired_devices
            .iter()
            .filter(|d| (d.connecting || d.connected) && !d.address.eq_ignore_ascii_case(&dev.address))
            .map(|d| (d.address.clone(), d.connected))
            .collect();
        let active_other_mac = prev_others
            .iter()
            .find(|(a, was_conn)| *was_conn && is_valid_bt_mac(a))
            .map(|(a, _)| a.clone());
        let had_active_other = prev_others.iter().any(|(_, c)| *c) || (self.carplay_live && !dev.connected);
        self.disconnect_valid_addrs(prev_others.into_iter().map(|(a, _)| a));
        if had_active_other {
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
        had_active_other.then_some(DisconnectDeviceOutcome { bt_mac: active_other_mac, was_active: true })
    }

    /// Disconnect paired phone `idx` (verified fail-closed against `expected_name`), keeping its bond.
    pub fn disconnect_device(
        &mut self,
        idx: usize,
        expected_name: &str,
        engine: &mut KodoEngine,
    ) -> Option<DisconnectDeviceOutcome> {
        let dev = self.get_verified_device(idx, expected_name, engine)?;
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

    /// Gracefully disconnect active or connecting phone (keeping bond) when initiating `"Pair New Phone"`.
    pub fn disconnect_active_for_handoff(&mut self, engine: &mut KodoEngine) -> Option<DisconnectDeviceOutcome> {
        let has_connected = self.paired_devices.iter().any(|d| d.connected);
        let has_connecting = self.paired_devices.iter().any(|d| d.connecting);
        if !self.carplay_live && !has_connected && !has_connecting {
            return None;
        }
        let was_active = self.carplay_live || has_connected;
        let addrs: Vec<String> = self
            .paired_devices
            .iter()
            .filter(|d| d.connected || d.connecting)
            .map(|d| d.address.clone())
            .collect();
        let active_mac = self.disconnect_valid_addrs(addrs);
        self.clear_all_active_flags();
        self.carplay_live = false;
        self.sync_devices_to_kodo(engine);
        Some(DisconnectDeviceOutcome { bt_mac: active_mac, was_active })
    }

    /// Cancel any in-flight Bluetooth connect attempt and active pairing/handoff timers.
    pub fn cancel_connect(&mut self, engine: &mut KodoEngine) {
        let addrs: Vec<String> = self
            .paired_devices
            .iter()
            .filter(|d| d.connecting)
            .map(|d| d.address.clone())
            .collect();
        for d in &mut self.paired_devices {
            d.connecting = false;
        }
        self.disconnect_valid_addrs(addrs);
        self.cancel_pairing_if_active(engine);
        self.sync_devices_to_kodo(engine);
    }

    /// Forget paired phone `idx` (verified fail-closed against `expected_name`).
    pub fn forget_device(
        &mut self,
        idx: usize,
        expected_name: &str,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> Option<ForgetDeviceOutcome> {
        let dev = self.get_verified_device(idx, expected_name, engine)?;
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
        self.cancel_pairing_if_active(engine);
        let bt_mac = is_valid_bt_mac(&dev.address).then(|| dev.address.clone());
        let was_connected = dev.connected || dev.connecting;
        self.paired_devices.remove(idx);
        let was_active_or_last = was_connected || self.paired_devices.is_empty();
        if was_active_or_last {
            self.carplay_live = false;
        }
        if is_valid_bt_mac(&dev.address) {
            self.backend.forget_device(&dev.address, &dev.name);
        }
        self.sync_devices_to_kodo(engine);
        Some(ForgetDeviceOutcome { bt_mac, was_active_or_last })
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

    pub fn retry_carplay(&mut self, engine: &mut KodoEngine, now_s: f64) {
        self.fault_reason = None;
        engine.handle_input(KodoInput::CarPlayFault(None), now_s);
        self.backend.retry_carplay();
    }

    pub fn request_reboot_to_stock(&mut self) {
        self.backend.request_reboot_to_stock();
    }

    /// Record live CarPlay session connectivity & device name (Continuity or legacy video-only).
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
            self.cancel_pairing_if_active(engine);
            if let Some(name) = device_name.map(str::trim).filter(|s| !s.is_empty()) {
                engine.handle_input(KodoInput::CarPlayDeviceName(StackStr::from_str_trunc(name)), now_s);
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
            for d in &mut self.paired_devices {
                d.connected = false;
                if was_live {
                    d.connecting = false;
                }
            }
        }
        self.sync_devices_to_kodo(engine);
    }

    pub fn set_fault(&mut self, reason: Option<String>, engine: &mut KodoEngine, now_s: f64) {
        self.fault_reason = reason.filter(|s| !s.trim().is_empty());
        engine.handle_input(
            KodoInput::CarPlayFault(self.fault_reason.as_deref().map(StackStr::from_str_trunc)),
            now_s,
        );
    }

    /// Non-blocking 60 Hz tick: drains backend events, enforces 120 s discoverability + coex + SSP timeout.
    pub fn tick(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        for ev in self.backend.poll_events() {
            match ev {
                BtBackendEvent::AdapterName(name) if !name.trim().is_empty() => {
                    self.bt_adapter_name = name.trim().to_string();
                    let rem = self.discoverable_until_ms.map(|u| u.saturating_sub(now_ms) as f32 / 1000.0).unwrap_or(0.0);
                    engine.set_pairing_state(self.discoverable_until_ms.is_some(), rem, self.pairing_expired, &self.bt_adapter_name);
                }
                BtBackendEvent::AdapterName(_) => {}
                BtBackendEvent::PairedDevices(devs) => {
                    let mut next: Vec<PairedDeviceRecord> = devs
                        .into_iter()
                        .filter(|(a, _)| is_valid_bt_mac(a))
                        .map(|(addr, name)| {
                            self.paired_devices.iter().find(|d| d.address == addr).map_or(
                                PairedDeviceRecord { address: addr, name: name.clone(), connected: false, connecting: false, last_seen_ms: now_ms },
                                |e| { let mut r = e.clone(); r.name = name; r },
                            )
                        })
                        .collect();
                    for rec in &self.paired_devices {
                        if rec.address.starts_with("carplay:") && !next.iter().any(|d| d.name == rec.name) {
                            next.push(rec.clone());
                        }
                    }
                    self.paired_devices = next;
                    self.sync_devices_to_kodo(engine);
                }
                BtBackendEvent::BluezReady { paired_count } => {
                    if !self.startup_auto_pairing_checked {
                        self.startup_auto_pairing_checked = true;
                        if paired_count == 0 && self.paired_devices.is_empty() && !self.carplay_live && self.discoverable_until_ms.is_none() {
                            self.start_pairing(now_ms, engine);
                        }
                    }
                }
                BtBackendEvent::SspConfirmRequest { device_addr, device_name, passkey } => {
                    self.inject_ssp_request(device_addr, device_name, passkey, now_ms, engine, now_s);
                }
                BtBackendEvent::SspConfirmCancelled => {
                    self.active_ssp = None;
                    engine.handle_input(KodoInput::SspConfirmCleared, now_s);
                }
                BtBackendEvent::Notice(msg) => {
                    if msg == BT_PAIRING_UNAVAILABLE_NOTICE && self.discoverable_until_ms.is_some() {
                        self.discoverable_until_ms = None;
                        self.pairing_expired = false;
                        self.last_pushed_remaining_s = -1;
                        engine.set_pairing_state(false, 0.0, false, &self.bt_adapter_name);
                    }
                    engine.set_status_notice(Some(&msg));
                }
            }
        }
        if self.carplay_live {
            self.cancel_pairing_if_active(engine);
        }
        if let Some(until) = self.post_ssp_handoff_until_ms && now_ms >= until {
            self.post_ssp_handoff_until_ms = None;
            if self.discoverable_until_ms.is_none() {
                self.backend.set_pairable(false);
            }
        }
        if let Some(until) = self.discoverable_until_ms {
            if now_ms >= until {
                self.cancel_pairing(true, engine);
            } else {
                let rem_s = (until - now_ms).div_ceil(1000) as i32;
                if rem_s != self.last_pushed_remaining_s {
                    self.last_pushed_remaining_s = rem_s;
                    engine.set_pairing_state(true, rem_s as f32, false, &self.bt_adapter_name);
                }
            }
        }
        if let Some(ref ssp) = self.active_ssp && now_ms.saturating_sub(ssp.received_at_ms) >= SSP_CONFIRM_TIMEOUT_MS {
            let addr = ssp.device_addr.clone();
            self.active_ssp = None;
            self.backend.respond_ssp(&addr, false);
            engine.handle_input(KodoInput::SspConfirmCleared, now_s);
        }
    }

    fn upsert_paired_device(&mut self, address: &str, name: &str, connected: bool, connecting: bool, now_ms: u64) {
        if connected {
            self.clear_all_active_flags();
        }
        let rec = if let Some(pos) = self.paired_devices.iter().position(|d| d.address == address) {
            let mut r = self.paired_devices.remove(pos);
            r.name = name.to_string();
            r.connected = connected;
            r.connecting = connecting;
            r.last_seen_ms = now_ms;
            r
        } else {
            PairedDeviceRecord { address: address.into(), name: name.into(), connected, connecting, last_seen_ms: now_ms }
        };
        self.paired_devices.insert(0, rec);
    }

    fn sync_devices_to_kodo(&self, engine: &mut KodoEngine) {
        let ui: Vec<PairedDeviceUi> = self.paired_devices.iter().map(|d| PairedDeviceUi::new(&d.name, d.connected, d.connecting)).collect();
        engine.set_paired_devices(&ui);
    }
}

// ============================================================================
// Linux Runtime Direct BlueZ D-Bus + Safe Stock Mazda Recovery Worker
// ============================================================================

#[cfg(target_os = "linux")]
pub mod linux_bluez {
    use super::bluez_dbus::{BluezDbusClient, BluezDbusEvent, DbusError, UnixDbusTransport, DBUS_SYSTEM_SOCKET_PATHS};
    use super::*;
    use crate::persistence::PersistRuntime;
    use crate::reverse_gpio::DualSourceReverse;
    use std::os::unix::fs::OpenOptionsExt;
    use std::process::{Command, Stdio};
    use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender};
    use std::sync::Arc;
    use std::thread;
    use std::time::{Duration, Instant};

    const SUBPROCESS_TIMEOUT: Duration = Duration::from_secs(3);
    const SKIP_ONCE_TIMEOUT: Duration = Duration::from_secs(5);
    const BLUEZ_PERSIST_FALLBACK_WAIT: Duration = Duration::from_secs(8);
    const STOCK_UNAVAIL: &str = "Stock Mazda Boot Unavailable";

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

    /// Non-blocking Linux direct BlueZ D-Bus (`NoInputNoOutput` Agent1) + FMVSS 111 Stock Mazda
    /// recovery worker (zero blocking I/O on the 60 Hz compositor thread; zero PTY subprocesses).
    pub struct LinuxBluezBackend {
        cmd_tx: SyncSender<WorkerCmd>,
        ev_rx: Receiver<BtBackendEvent>,
    }

    impl LinuxBluezBackend {
        pub fn spawn(reverse_guard: Arc<DualSourceReverse>, persist_rt: Arc<PersistRuntime>) -> Self {
            let (cmd_tx, cmd_rx) = mpsc::sync_channel::<WorkerCmd>(32);
            let (ev_tx, ev_rx) = mpsc::sync_channel::<BtBackendEvent>(32);
            thread::spawn(move || DbusWorker::new(cmd_rx, ev_tx, reverse_guard, persist_rt).run());
            Self { cmd_tx, ev_rx }
        }
    }

    impl BluetoothBackend for LinuxBluezBackend {
        fn set_discoverable(&mut self, en: bool, t: u16) { let _ = self.cmd_tx.try_send(WorkerCmd::SetDiscoverable(en, t)); }
        fn set_pairable(&mut self, en: bool) { let _ = self.cmd_tx.try_send(WorkerCmd::SetPairable(en)); }
        fn respond_ssp(&mut self, addr: &str, ok: bool) { let _ = self.cmd_tx.try_send(WorkerCmd::RespondSsp(addr.into(), ok)); }
        fn connect_device(&mut self, addr: &str) { if is_valid_bt_mac(addr) { let _ = self.cmd_tx.try_send(WorkerCmd::Connect(addr.into())); } }
        fn disconnect_device(&mut self, addr: &str) { if is_valid_bt_mac(addr) { let _ = self.cmd_tx.try_send(WorkerCmd::Disconnect(addr.into())); } }
        fn forget_device(&mut self, addr: &str, name: &str) {
            if is_valid_bt_mac(addr) {
                let _ = self.cmd_tx.try_send(WorkerCmd::ForgetDevice { addr: addr.into(), name: name.into() });
            }
        }
        fn clear_all_pairings(&mut self) { let _ = self.cmd_tx.try_send(WorkerCmd::ClearAllPairings); }
        fn retry_carplay(&mut self) { let _ = self.cmd_tx.try_send(WorkerCmd::RetryCarPlay); }
        fn request_reboot_to_stock(&mut self) { let _ = self.cmd_tx.try_send(WorkerCmd::RebootToStock); }
        fn poll_events(&mut self) -> Vec<BtBackendEvent> {
            let mut out = Vec::new();
            while let Ok(ev) = self.ev_rx.try_recv() { out.push(ev); }
            out
        }
    }

    fn find_binary(candidates: &[&str]) -> Option<String> {
        candidates.iter().find(|p| Path::new(p).exists()).map(|p| (*p).to_string())
    }

    /// Run a subprocess with a strict wall-clock timeout; kills + reaps on expiry (zero zombies).
    fn run_ok(cmd: &mut Command, timeout: Duration) -> bool {
        let Ok(mut child) = cmd.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).spawn() else {
            return false;
        };
        let deadline = Instant::now() + timeout;
        loop {
            match child.try_wait() {
                Ok(Some(st)) => return st.success(),
                Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(20)),
                _ => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return false;
                }
            }
        }
    }

    fn find_cmuboot_removable_device() -> Option<String> {
        let mut devs: Vec<String> = std::fs::read_dir("/dev")
            .ok()?
            .flatten()
            .map(|e| format!("/dev/{}", e.file_name().to_string_lossy()))
            .filter(|dev| is_safe_removable_vfat_device(dev, "vfat"))
            .collect();
        devs.sort();
        for dev in devs {
            let base: String = dev.strip_prefix("/dev/").unwrap_or("").chars().take_while(|c| !c.is_ascii_digit()).collect();
            if !base.starts_with("sd") || base.len() < 3 { continue; }
            let rem = std::fs::read_to_string(format!("/sys/block/{base}/removable")).ok();
            let rp = std::fs::canonicalize(format!("/sys/block/{base}")).ok().map(|p| p.to_string_lossy().into_owned());
            if !is_safe_removable_sd_sysfs(rem.as_deref(), rp.as_deref()) { continue; }
            let Ok(mut f) = std::fs::OpenOptions::new().read(true).custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC).open(&dev) else { continue; };
            let mut sector = [0u8; 512];
            if f.read_exact(&mut sector).is_ok() && parse_fat_bpb_volume_label(&sector).as_deref() == Some("CMUBOOT") {
                return Some(dev);
            }
        }
        None
    }

    fn abort_reboot(ev_tx: &SyncSender<BtBackendEvent>, warn_msg: &str, notice: &str) {
        gl_warn!("{warn_msg}");
        let _ = ev_tx.try_send(BtBackendEvent::Notice(notice.into()));
    }

    /// Execute safe 1-tap Reboot to Stock Mazda (FMVSS 111 Reverse interlock + zero-brick CMUBOOT).
    fn execute_reboot_to_stock(
        ev_tx: &SyncSender<BtBackendEvent>,
        reverse_guard: &Arc<DualSourceReverse>,
        persist_rt: &Arc<PersistRuntime>,
    ) {
        if reverse_guard.is_effective_reverse() {
            return abort_reboot(ev_tx, "GREENLIGHT_REBOOT_STOCK_BLOCKED: FMVSS 111 Reverse engaged", "Cannot Reboot While in Reverse");
        }
        let Some(bin) = find_binary(&["/bin/greenlight-boot", "/usr/bin/greenlight-boot", "/sbin/greenlight-boot", "/usr/local/bin/greenlight-boot"]) else {
            return abort_reboot(ev_tx, "GREENLIGHT_REBOOT_STOCK_UNAVAILABLE: greenlight-boot missing", STOCK_UNAVAIL);
        };
        let (Some(mount_bin), Some(umount_bin)) = (
            find_binary(&["/bin/mount", "/sbin/mount", "/usr/bin/mount"]),
            find_binary(&["/bin/umount", "/sbin/umount", "/usr/bin/umount"]),
        ) else {
            return abort_reboot(ev_tx, "GREENLIGHT_REBOOT_STOCK_ERR: mount/umount missing", STOCK_UNAVAIL);
        };
        let boot_dir = std::env::var("GREENLIGHT_BOOT_DIR").ok().filter(|s| !s.trim().is_empty()).unwrap_or_else(|| "/mnt/cmuboot".into());
        let proc_mounts = std::fs::read_to_string("/proc/mounts").unwrap_or_default();
        let (mut we_mounted, mut remounted_rw) = (false, false);

        if let Some((dev, fstype, is_ro)) = parse_proc_mounts_entry(&proc_mounts, &boot_dir) {
            if !is_safe_removable_vfat_device(&dev, &fstype) {
                return abort_reboot(ev_tx, &format!("GREENLIGHT_REBOOT_STOCK_REFUSED: {boot_dir} on {dev} ({fstype})"), STOCK_UNAVAIL);
            }
            if is_ro {
                if !run_ok(Command::new(&mount_bin).args(["-o", "remount,rw", &boot_dir]), SUBPROCESS_TIMEOUT) {
                    return abort_reboot(ev_tx, &format!("GREENLIGHT_REBOOT_STOCK_ERR: remount RW failed for {boot_dir}"), STOCK_UNAVAIL);
                }
                remounted_rw = true;
            }
        } else {
            let Some(dev) = find_cmuboot_removable_device() else {
                return abort_reboot(ev_tx, "GREENLIGHT_REBOOT_STOCK_ERR: removable FAT32 CMUBOOT not found", STOCK_UNAVAIL);
            };
            let _ = std::fs::create_dir_all(&boot_dir);
            if !run_ok(Command::new(&mount_bin).args(["-t", "vfat", "-o", "rw,noatime,sync,nosuid,nodev,noexec", &dev, &boot_dir]), SUBPROCESS_TIMEOUT) {
                return abort_reboot(ev_tx, &format!("GREENLIGHT_REBOOT_STOCK_ERR: mount {dev} -> {boot_dir} failed"), STOCK_UNAVAIL);
            }
            we_mounted = true;
        }

        let toml_ok = std::fs::symlink_metadata(Path::new(&boot_dir).join("cmu-boot.toml"))
            .is_ok_and(|m| m.file_type().is_file());
        let skip_ok = toml_ok && {
            gl_log!("GREENLIGHT_REBOOT_STOCK: invoking {bin} skip-once --boot-dir {boot_dir}");
            run_ok(Command::new(&bin).args(["skip-once", "--boot-dir", &boot_dir]), SKIP_ONCE_TIMEOUT)
        };
        unsafe { libc::sync(); }
        let restore_ok = if we_mounted {
            let _ = run_ok(Command::new(&mount_bin).args(["-o", "remount,ro", &boot_dir]), SUBPROCESS_TIMEOUT);
            run_ok(Command::new(&umount_bin).arg(&boot_dir), SUBPROCESS_TIMEOUT)
        } else if remounted_rw {
            run_ok(Command::new(&mount_bin).args(["-o", "remount,ro", &boot_dir]), SUBPROCESS_TIMEOUT)
        } else {
            true
        };
        if !skip_ok || !restore_ok {
            return abort_reboot(ev_tx, &format!("GREENLIGHT_REBOOT_STOCK_ERR: toml_ok={toml_ok} skip_ok={skip_ok} restore_ok={restore_ok}"), STOCK_UNAVAIL);
        }

        let we_quiesced = persist_rt.trigger_acc_off_quiesce();
        let deadline = Instant::now() + Duration::from_secs(2);
        while !persist_rt.is_quiesce_idle() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(10));
        }
        if let Some(pb) = find_binary(&["/bin/greenlight-persist", "/usr/bin/greenlight-persist", "/usr/local/bin/greenlight-persist"]) {
            gl_log!("GREENLIGHT_REBOOT_STOCK: quiescing GL_DATA via {pb}");
            let _ = run_ok(Command::new(&pb).arg("quiesce"), SUBPROCESS_TIMEOUT);
        }
        unsafe { libc::sync(); }
        if reverse_guard.is_effective_reverse() {
            if we_quiesced { let _ = persist_rt.trigger_acc_on_resume(); }
            return abort_reboot(ev_tx, "GREENLIGHT_REBOOT_STOCK_BLOCKED: Reverse engaged prior to reboot", "Cannot Reboot While in Reverse");
        }
        gl_log!("GREENLIGHT_REBOOT_STOCK: skip-once armed & quiesced -> rebooting to Stock Mazda");
        if let Some(rb) = find_binary(&["/sbin/reboot", "/bin/reboot", "/usr/sbin/reboot"]) {
            let _ = run_ok(&mut Command::new(&rb), Duration::from_secs(2));
            let _ = run_ok(Command::new(&rb).arg("-f"), Duration::from_secs(2));
        }
        unsafe { libc::sync(); libc::reboot(libc::RB_AUTOBOOT); }
    }

    struct DbusWorker {
        cmd_rx: Receiver<WorkerCmd>,
        ev_tx: SyncSender<BtBackendEvent>,
        reverse_guard: Arc<DualSourceReverse>,
        persist_rt: Arc<PersistRuntime>,
        started_at: Instant,
        client: Option<BluezDbusClient<UnixDbusTransport>>,
        bootstrapped: bool,
        startup_ready_emitted: bool,
        next_connect_at: Instant,
        next_bootstrap_at: Instant,
        backoff_ms: u64,
        desired_discoverable: bool,
        desired_pairable: bool,
        desired_timeout_s: u16,
        pending_connect_addr: Option<String>,
        last_emitted_paired: Vec<(String, String)>,
        last_unavail_notice_at: Option<Instant>,
    }

    impl DbusWorker {
        fn new(
            cmd_rx: Receiver<WorkerCmd>,
            ev_tx: SyncSender<BtBackendEvent>,
            reverse_guard: Arc<DualSourceReverse>,
            persist_rt: Arc<PersistRuntime>,
        ) -> Self {
            let now = Instant::now();
            Self {
                cmd_rx, ev_tx, reverse_guard, persist_rt, started_at: now,
                client: None, bootstrapped: false, startup_ready_emitted: false,
                next_connect_at: now, next_bootstrap_at: now, backoff_ms: 250,
                desired_discoverable: false, desired_pairable: false,
                desired_timeout_s: (PAIRING_WINDOW_MS / 1000) as u16,
                pending_connect_addr: None, last_emitted_paired: Vec::new(),
                last_unavail_notice_at: None,
            }
        }

        fn dbus_socket_present() -> bool {
            DBUS_SYSTEM_SOCKET_PATHS.iter().any(|p| Path::new(p).exists())
        }

        fn bump_connect_backoff(&mut self, now: Instant) {
            self.next_connect_at = now + Duration::from_millis(self.backoff_ms);
            self.backoff_ms = (self.backoff_ms * 2).min(2_000);
        }

        fn on_err(&mut self, ctx: &str, err: DbusError) {
            if err.is_transport_fatal() {
                gl_warn!("GREENLIGHT_BLUEZ_DBUS_DISCONNECTED ({ctx}): {err}");
                self.client = None;
                self.bootstrapped = false;
                self.bump_connect_backoff(Instant::now());
            } else {
                gl_warn!("GREENLIGHT_BLUEZ_DBUS_WARN ({ctx}): {err}");
            }
        }

        fn call_client<R>(
            &mut self,
            ctx: &str,
            f: impl FnOnce(&mut BluezDbusClient<UnixDbusTransport>) -> Result<R, DbusError>,
        ) {
            if self.bootstrapped && let Some(ref mut c) = self.client && let Err(e) = f(c) {
                self.on_err(ctx, e);
            }
        }

        fn clear_pending_connect(&mut self, addr: &str) {
            if self.pending_connect_addr.as_deref().is_some_and(|p| p.eq_ignore_ascii_case(addr)) {
                self.pending_connect_addr = None;
            }
        }

        fn forward_events(&mut self, events: Vec<BluezDbusEvent>) {
            for ev in events {
                match ev {
                    BluezDbusEvent::AdapterAliasChanged(alias) => {
                        let _ = self.ev_tx.try_send(BtBackendEvent::AdapterName(alias));
                    }
                    BluezDbusEvent::PairedDevicesChanged(paired) => {
                        self.last_emitted_paired = paired.clone();
                        // Never clear persistent bluez.vault from passive BlueZ signals
                        // (e.g. InterfacesRemoved(Device1) during bluetoothd SIGTERM or hci0
                        // detach); explicit ForgetDevice / ClearAllPairings clear the vault.
                        if !self.last_emitted_paired.is_empty() {
                            self.persist_rt.on_bluetooth_bond_change(self.last_emitted_paired.len());
                        }
                        let _ = self.ev_tx.try_send(BtBackendEvent::PairedDevices(paired));
                    }
                    BluezDbusEvent::DeviceConnectedChanged { address, connected } => {
                        gl_log!("GREENLIGHT_BLUEZ_DEV_CONN: addr={address} connected={connected}");
                    }
                    BluezDbusEvent::AgentAuthorized { .. } => {}
                    BluezDbusEvent::AgentCancelled => {
                        let _ = self.ev_tx.try_send(BtBackendEvent::SspConfirmCancelled);
                    }
                    BluezDbusEvent::BluezOwnerChanged { online } => {
                        gl_log!("GREENLIGHT_BLUEZ_OWNER_CHANGED: online={online}");
                        self.bootstrapped = false;
                        if online { self.next_bootstrap_at = Instant::now(); }
                    }
                }
            }
        }

        fn connect_and_bootstrap(&mut self, now: Instant) {
            if self.client.is_none() && now >= self.next_connect_at {
                if Self::dbus_socket_present() {
                    match BluezDbusClient::connect_system_bus() {
                        Ok(c) => {
                            gl_log!("GREENLIGHT_BLUEZ_DBUS_CONNECTED: unique={}", c.unique_name());
                            self.client = Some(c);
                            self.bootstrapped = false;
                            self.backoff_ms = 250;
                            self.next_bootstrap_at = now;
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_BLUEZ_DBUS_CONNECT_WARN: {e}");
                            self.bump_connect_backoff(now);
                        }
                    }
                } else {
                    self.bump_connect_backoff(now);
                }
            }
            if !self.bootstrapped && now >= self.next_bootstrap_at && let Some(ref mut c) = self.client {
                match c.bootstrap_bluez() {
                    Ok(true) => {
                        self.bootstrapped = true;
                        gl_log!("GREENLIGHT_BLUEZ_DBUS_READY: adapter={} paired={}",
                            c.adapter().map(|a| a.path.as_str()).unwrap_or(""), c.paired_devices().len());
                        if self.desired_discoverable {
                            let _ = c.set_discoverable(true, self.desired_timeout_s);
                        } else if self.desired_pairable {
                            let _ = c.set_pairable(true);
                        }
                        if let Some(addr) = self.pending_connect_addr.take() {
                            let _ = c.connect_device(&addr);
                        }
                    }
                    Ok(false) => self.next_bootstrap_at = now + Duration::from_millis(250),
                    Err(e) if e.is_transport_fatal() => self.on_err("bootstrap", e),
                    Err(_) => self.next_bootstrap_at = now + Duration::from_millis(250),
                }
            }
        }

        fn poll_bus_and_startup_ready(&mut self) {
            if let Some(ref mut c) = self.client {
                let res = c.poll();
                let has_adapter = c.adapter().is_some();
                match res {
                    Ok(evs) => {
                        self.forward_events(evs);
                        if !self.bootstrapped && has_adapter {
                            self.next_bootstrap_at = Instant::now();
                        }
                    }
                    Err(e) => self.on_err("poll", e),
                }
            }
            if self.bootstrapped && !self.startup_ready_emitted
                && (Path::new("/run/greenlight/persist-ready").exists()
                    || self.started_at.elapsed() >= BLUEZ_PERSIST_FALLBACK_WAIT)
                && let Some(ref mut c) = self.client
            {
                let res = c.refresh_managed_objects().and_then(|()| c.poll());
                let paired_count = c.paired_devices().len();
                match res {
                    Ok(evs) => {
                        self.forward_events(evs);
                        self.startup_ready_emitted = true;
                        gl_log!("GREENLIGHT_BLUEZ_STARTUP_READY: paired_count={paired_count}");
                        let _ = self.ev_tx.try_send(BtBackendEvent::BluezReady { paired_count });
                    }
                    Err(e) => self.on_err("startup_refresh", e),
                }
            }
        }

        fn handle_cmd(&mut self, cmd: WorkerCmd) {
            match cmd {
                WorkerCmd::SetDiscoverable(en, t) => {
                    self.desired_discoverable = en;
                    if en {
                        self.desired_pairable = true;
                        self.desired_timeout_s = t;
                        if self.client.is_none() && !Self::dbus_socket_present()
                            && find_binary(&["/usr/bin/dbus-daemon", "/bin/dbus-daemon"]).is_none()
                        {
                            if self.last_unavail_notice_at.is_none_or(|ts| ts.elapsed() >= Duration::from_secs(2)) {
                                self.last_unavail_notice_at = Some(Instant::now());
                                gl_warn!("GREENLIGHT_BLUEZ_DBUS_MISSING: dbus-daemon/socket unavailable");
                                let _ = self.ev_tx.try_send(BtBackendEvent::Notice(BT_PAIRING_UNAVAILABLE_NOTICE.into()));
                            }
                            self.desired_discoverable = false;
                            self.desired_pairable = false;
                            return;
                        }
                    }
                    self.call_client("set_discoverable", |c| c.set_discoverable(en, t));
                }
                WorkerCmd::SetPairable(en) => {
                    self.desired_pairable = en;
                    self.call_client("set_pairable", |c| c.set_pairable(en));
                }
                WorkerCmd::RespondSsp(addr, ok) => {
                    if ok && is_valid_bt_mac(&addr) {
                        self.call_client("respond_ssp", |c| c.set_device_trusted(&addr, true));
                    }
                }
                WorkerCmd::Connect(addr) if is_valid_bt_mac(&addr) => {
                    if self.bootstrapped && self.client.is_some() {
                        self.call_client("connect", |c| c.connect_device(&addr));
                    } else {
                        self.pending_connect_addr = Some(addr);
                    }
                }
                WorkerCmd::Disconnect(addr) => {
                    self.clear_pending_connect(&addr);
                    if is_valid_bt_mac(&addr) {
                        self.call_client("disconnect", |c| c.disconnect_device(&addr));
                    }
                }
                WorkerCmd::ForgetDevice { addr, name } if is_valid_bt_mac(&addr) => {
                    self.clear_pending_connect(&addr);
                    self.call_client("forget", |c| c.forget_device(&addr));
                    self.last_emitted_paired.retain(|(a, _)| !a.eq_ignore_ascii_case(&addr));
                    self.persist_rt.remove_carplay_pairing_by_bt_mac_or_name(&addr, &name);
                    self.persist_rt.on_bluetooth_bond_change(self.last_emitted_paired.len());
                    let bt_last_match = (!self.last_emitted_paired.is_empty()).then_some(addr.as_str());
                    let _ = clear_bt_last_file_nofollow(Path::new("/var/lib/greenlight/carplay/bt-last.txt"), bt_last_match);
                    if self.last_emitted_paired.is_empty() && let Some(dir) = detect_persistent_data_dir() {
                        clear_legacy_paired_mac_nofollow(&dir);
                    }
                    let _ = self.ev_tx.try_send(BtBackendEvent::PairedDevices(self.last_emitted_paired.clone()));
                    let _ = self.ev_tx.try_send(BtBackendEvent::Notice("Device Removed".into()));
                }
                WorkerCmd::ClearAllPairings => {
                    self.desired_discoverable = false;
                    self.desired_pairable = false;
                    self.pending_connect_addr = None;
                    self.last_emitted_paired.clear();
                    self.call_client("clear_discoverable", |c| c.set_discoverable(false, 0));
                    self.call_client("clear_pairable", |c| c.set_pairable(false));
                    self.call_client("clear_all", |c| c.remove_all_devices());
                    for dir in ["/var/lib/greenlight/carplay", "/run/greenlight/pairings", "/var/lib/greenlight-carplay"] {
                        let _ = clear_dir_contents_nofollow(Path::new(dir));
                    }
                    if let Some(dir) = detect_persistent_data_dir() {
                        clear_legacy_paired_mac_nofollow(&dir);
                    }
                    self.persist_rt.clear_all_carplay_pairings();
                    self.persist_rt.on_bluetooth_bond_change(0);
                    let _ = self.ev_tx.try_send(BtBackendEvent::PairedDevices(Vec::new()));
                    let _ = self.ev_tx.try_send(BtBackendEvent::Notice("All Pairings Cleared".into()));
                }
                WorkerCmd::RetryCarPlay => gl_log!("GREENLIGHT_CARPLAY_RETRY_REQUESTED"),
                WorkerCmd::RebootToStock => execute_reboot_to_stock(&self.ev_tx, &self.reverse_guard, &self.persist_rt),
                WorkerCmd::Connect(_) | WorkerCmd::ForgetDevice { .. } => {}
            }
        }

        fn run(mut self) {
            loop {
                self.connect_and_bootstrap(Instant::now());
                self.poll_bus_and_startup_ready();
                let wait = if self.client.is_some() { Duration::from_millis(25) } else { Duration::from_millis(200) };
                match self.cmd_rx.recv_timeout(wait) {
                    Ok(cmd) => self.handle_cmd(cmd),
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => break,
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timezone_clock_omits_pre_2020_and_overflow_and_formats_us_dst_accurately() {
        assert!(!format_local_clock_and_date(0, TimezoneChoice::Central).valid);
        assert!(!format_local_clock_and_date(MIN_VALID_UNIX_SECS - 1, TimezoneChoice::Eastern).valid);
        assert!(!format_local_clock_and_date(i64::MAX, TimezoneChoice::Central).valid);

        let dec5_2026_utc = days_from_civil(2026, 12, 5) * 86_400 + 15 * 3600 + 41 * 60;
        let cst = format_local_clock_and_date(dec5_2026_utc, TimezoneChoice::Central);
        assert!(cst.valid && cst.hour_24 == 9 && cst.minute == 41 && cst.date_label == "SAT · DEC 5");
        assert_eq!(format_local_clock_and_date(dec5_2026_utc, TimezoneChoice::Eastern).hour_24, 10);
        assert_eq!(format_local_clock_and_date(dec5_2026_utc, TimezoneChoice::Utc).hour_24, 15);

        let jul4_2026_utc = days_from_civil(2026, 7, 4) * 86_400 + 18 * 3600 + 30 * 60;
        let cdt = format_local_clock_and_date(jul4_2026_utc, TimezoneChoice::Central);
        assert!(cdt.valid && cdt.hour_24 == 13 && cdt.minute == 30 && cdt.date_label == "SAT · JUL 4");
    }

    #[test]
    fn p0_1_p1_2_safe_vfat_device_guard_proc_mounts_and_nofollow_dir_clear() {
        assert!(is_safe_removable_vfat_device("/dev/sda1", "vfat"));
        assert!(is_safe_removable_vfat_device("/dev/sdb2", "msdos"));
        for (d, fs) in [("/dev/mmcblk0p1", "vfat"), ("/dev/mtdblock0", "vfat"), ("tmpfs", "tmpfs"), ("/dev/sda1", "ext4"), ("/dev/sda", "vfat")] {
            assert!(!is_safe_removable_vfat_device(d, fs));
        }
        assert!(!is_valid_bt_mac("AA:BB:CC:DD:EE:FF\nremove all"));
        assert!(!is_valid_bt_mac("GG:BB:CC:DD:EE:FF"));
        assert!(is_valid_bt_mac("aa:BB:00:11:22:ff"));

        let mounts = "tmpfs /mnt/cmuboot tmpfs rw,relatime 0 0\n/dev/sda1 /mnt/cmuboot vfat ro,relatime 0 0\n";
        assert_eq!(parse_proc_mounts_entry(mounts, "/mnt/cmuboot"), Some(("/dev/sda1".into(), "vfat".into(), true)));

        let mut fat32 = [0u8; 512];
        fat32[510..512].copy_from_slice(&[0x55, 0xAA]);
        fat32[82..87].copy_from_slice(b"FAT32");
        fat32[71..82].copy_from_slice(b"CMUBOOT    ");
        assert_eq!(parse_fat_bpb_volume_label(&fat32).as_deref(), Some("CMUBOOT"));
        fat32[511] = 0x00;
        assert_eq!(parse_fat_bpb_volume_label(&fat32), None);

        let mut fat16 = [0u8; 512];
        fat16[510..512].copy_from_slice(&[0x55, 0xAA]);
        fat16[54..58].copy_from_slice(b"FAT1");
        fat16[43..54].copy_from_slice(b"CMUBOOT    ");
        assert_eq!(parse_fat_bpb_volume_label(&fat16).as_deref(), Some("CMUBOOT"));

        assert!(is_safe_removable_sd_sysfs(Some("1\n"), Some("/sys/devices/soc0/usb1/block/sda")));
        assert!(is_safe_removable_sd_sysfs(Some("0\n"), Some("/sys/devices/soc0/2184200.usb/ci_hdrc.1/usb2/block/sda")));
        assert!(!is_safe_removable_sd_sysfs(Some("1\n"), Some("/sys/devices/soc0/2198000.usdhc/mmc_host/mmcblk0")));
        assert!(!is_safe_removable_sd_sysfs(Some("1\n"), Some("/sys/devices/soc0/ecspi1/mtd0")));
        assert!(!is_safe_removable_sd_sysfs(Some("0\n"), Some("/sys/devices/soc0/other/block/sda")));

        let base = std::env::temp_dir().join(format!("gl_clear_p12_{}", std::process::id()));
        let (victim_dir, target_dir) = (base.join("victim"), base.join("pairings"));
        let _ = std::fs::remove_dir_all(&base);
        std::fs::create_dir_all(&victim_dir).unwrap();
        std::fs::create_dir_all(target_dir.join("sub")).unwrap();
        std::fs::write(victim_dir.join("keep.txt"), "precious").unwrap();
        std::fs::write(target_dir.join("sub/bond.dat"), "old").unwrap();
        #[cfg(unix)]
        std::os::unix::fs::symlink(&victim_dir, target_dir.join("escape")).unwrap();
        assert!(clear_dir_contents_nofollow(&target_dir).unwrap() >= 2);
        assert!(target_dir.is_dir() && victim_dir.join("keep.txt").exists());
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

        ctrl.start_pairing(1_000, &mut engine);
        assert!(ctrl.is_discoverable());
        assert_eq!(ctrl.backend().discoverable_calls, vec![(true, 120)]);
        assert_eq!(ctrl.backend().pairable_calls, vec![true]);

        ctrl.tick(120_999, &mut engine, 120.999);
        assert!(ctrl.is_discoverable());
        ctrl.tick(121_000, &mut engine, 121.0);
        assert!(!ctrl.is_discoverable() && engine.frame().pairing_expired);
        assert_eq!(ctrl.backend().discoverable_calls.last().copied(), Some((false, 0)));
        assert_eq!(ctrl.backend().pairable_calls.last().copied(), Some(false));

        ctrl.start_pairing(125_000, &mut engine);
        ctrl.on_carplay_session_state(true, None, 126_000, &mut engine, 126.0);
        assert!(!ctrl.is_discoverable());
        ctrl.start_pairing(127_000, &mut engine);
        assert!(!ctrl.is_discoverable());
        ctrl.on_carplay_session_state(false, None, 128_000, &mut engine, 128.0);

        ctrl.start_pairing(130_000, &mut engine);
        ctrl.backend_mut().pending_events.push(BtBackendEvent::SspConfirmRequest {
            device_addr: "AA:BB:CC:DD:EE:FF".into(), device_name: "Sarah's iPhone".into(), passkey: 482_910,
        });
        ctrl.tick(131_000, &mut engine, 131.0);
        assert!(ctrl.active_ssp().is_some() && engine.frame().confirm_active.is_some());
        ctrl.respond_ssp(true, 132_000, &mut engine);
        assert!(!ctrl.is_discoverable() && ctrl.paired_devices().len() == 1);
        ctrl.tick(146_999, &mut engine, 146.999);
        assert_eq!(ctrl.backend().pairable_calls.last().copied(), Some(true));
        ctrl.tick(147_000, &mut engine, 147.0);
        assert_eq!(ctrl.backend().pairable_calls.last().copied(), Some(false));

        ctrl.clear_all_pairings(&mut engine, 150.0);
        assert!(engine.paired_devices().is_empty() && ctrl.backend().clear_pairings_calls == 1);
        ctrl.backend_mut().pending_events.push(BtBackendEvent::PairedDevices(Vec::new()));
        ctrl.tick(151_000, &mut engine, 151.0);
        assert!(engine.paired_devices().is_empty());
    }

    #[test]
    fn startup_zero_bonded_auto_arms_120s_window_respects_coex_and_unavailable_notice() {
        let mut ctrl = PairingController::new(MockBluetoothBackend::default());
        let mut engine = KodoEngine::new_live();
        ctrl.backend_mut().pending_events.push(BtBackendEvent::BluezReady { paired_count: 0 });
        ctrl.tick(2_000, &mut engine, 2.0);
        assert!(ctrl.is_discoverable() && ctrl.backend().discoverable_calls == vec![(true, 120)]);

        ctrl.on_carplay_session_state(true, Some("Driver iPhone"), 5_000, &mut engine, 5.0);
        assert!(!ctrl.is_discoverable());
        ctrl.on_carplay_session_state(false, None, 6_000, &mut engine, 6.0);
        ctrl.backend_mut().pending_events.push(BtBackendEvent::BluezReady { paired_count: 0 });
        ctrl.tick(7_000, &mut engine, 7.0);
        assert!(!ctrl.is_discoverable());

        ctrl.start_pairing(8_000, &mut engine);
        ctrl.backend_mut().pending_events.push(BtBackendEvent::Notice(BT_PAIRING_UNAVAILABLE_NOTICE.into()));
        ctrl.tick(9_000, &mut engine, 9.0);
        assert!(!ctrl.is_discoverable() && engine.frame().status_notice.as_str() == BT_PAIRING_UNAVAILABLE_NOTICE);

        let mut bonded = PairingController::new(MockBluetoothBackend::default());
        let mut engine2 = KodoEngine::new_live();
        bonded.backend_mut().pending_events.push(BtBackendEvent::BluezReady { paired_count: 1 });
        bonded.tick(2_000, &mut engine2, 2.0);
        assert!(!bonded.is_discoverable() && bonded.backend().discoverable_calls.is_empty());
    }

    #[test]
    fn multi_phone_switch_forget_cancel_connect_and_bt_last_nofollow() {
        let mut engine = KodoEngine::new_live();
        let mut ctrl = PairingController::new(MockBluetoothBackend::default());
        ctrl.backend_mut().pending_events.push(BtBackendEvent::PairedDevices(vec![
            ("AA:BB:CC:DD:EE:01".into(), "Alex's iPhone".into()),
            ("AA:BB:CC:DD:EE:02".into(), "Sarah's iPhone".into()),
        ]));
        ctrl.tick(1_000, &mut engine, 1.0);
        assert_eq!(ctrl.paired_devices().len(), 2);

        ctrl.connect_device(0, &mut engine);
        ctrl.connect_device(1, &mut engine);
        assert_eq!(ctrl.backend().disconnect_calls, vec!["AA:BB:CC:DD:EE:01"]);
        assert_eq!(ctrl.backend().connect_calls, vec!["AA:BB:CC:DD:EE:01", "AA:BB:CC:DD:EE:02"]);

        ctrl.start_pairing(2_000, &mut engine);
        ctrl.cancel_connect(&mut engine);
        assert!(!ctrl.is_discoverable() && !ctrl.paired_devices()[1].connecting);

        assert!(ctrl.forget_device(0, "Sarah's iPhone", &mut engine, 2.6).is_none());
        assert_eq!(ctrl.paired_devices().len(), 2);

        ctrl.inject_ssp_request("AA:BB:CC:DD:EE:01".into(), "Alex's iPhone".into(), 123_456, 3_000, &mut engine, 3.0);
        ctrl.forget_device(0, "Alex's iPhone", &mut engine, 3.1);
        assert!(ctrl.active_ssp().is_none() && ctrl.paired_devices().len() == 1);
        let last = ctrl.forget_device(0, "Sarah's iPhone", &mut engine, 4.0);
        assert_eq!(last, Some(ForgetDeviceOutcome { bt_mac: Some("AA:BB:CC:DD:EE:02".into()), was_active_or_last: true }));

        let tmp = std::env::temp_dir().join(format!("greenlight_bt_last_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let bt_last = tmp.join("bt-last.txt");
        std::fs::write(&bt_last, "E4:53:41:B8:C2:05\n").unwrap();
        assert!(!clear_bt_last_file_nofollow(&bt_last, Some("AA:BB:CC:DD:EE:01")));
        assert!(clear_bt_last_file_nofollow(&bt_last, Some("e4:53:41:b8:c2:05")));
        #[cfg(unix)]
        {
            let real = tmp.join("victim.txt");
            std::fs::write(&real, "E4:53:41:B8:C2:05\n").unwrap();
            std::os::unix::fs::symlink(&real, &bt_last).unwrap();
            assert!(!clear_bt_last_file_nofollow(&bt_last, None) && real.exists());
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
