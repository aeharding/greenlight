//! WL1285Q sequential AP -> STA Home Wi-Fi sync controller with strict inbound/outbound/forward
//! firewall, IPv6 RA drop, and CarPlay IPv6 restoration (Issue #4, Milestone 2).
//!
//! Hardware note (Mazda Gen-1 TI WL1285Q on `usdhc2`):
//! Switching sequentially (`stop hostapd/udhcpd` -> `ip link set wlan0 down` ->
//! `iw dev wlan0 set type managed` -> firewall + IPv6 RA/disable -> `ip link set wlan0 up` ->
//! `wpa_supplicant` -> `udhcpc`) reuses the already loaded `wl128x-fw-5-sr.bin` /
//! `wl128x-fw-5-mr.bin` firmware with ZERO firmware reload.
//!
//! Security invariants:
//! - `wlan0` MUST stay `DOWN` while switching to `managed` mode and applying the firewall
//!   (`INPUT` + `OUTPUT` + `FORWARD` DROP chains) and IPv6 disable (`accept_ra=0`,
//!   `disable_ipv6=1`). Link `UP` and `wpa_supplicant` MUST NOT run unless firewall setup succeeds.
//! - Temporary `wpa_supplicant.conf` is written inside a `0700` non-symlink runtime directory
//!   (`/run/greenlight/sta-wpa.conf`) using `O_CREAT | O_EXCL | O_NOFOLLOW` + `fchmod(0600)`,
//!   scrubbed from RAM via volatile zeroization immediately after writing, and overwritten with
//!   zeros + `fsync` before unlinking on teardown.
//! - On AP restore (`ACC_ON`), `net.ipv6.conf.<iface>.disable_ipv6` is restored to `0` so
//!   Wireless CarPlay IPv6 link-local Bonjour/mDNS continues working.

use crate::crypto::zeroize_string;
use serde::{Deserialize, Serialize};
use std::fmt;
use std::fs::{self, DirBuilder, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt, PermissionsExt};
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::time::Duration;

pub const DEFAULT_WLAN_IFACE: &str = "wlan0";
pub const DEFAULT_RUNTIME_DIR: &str = "/run/greenlight";
pub const DEFAULT_WPA_CONF_PATH: &str = "/run/greenlight/sta-wpa.conf";
pub const DEFAULT_CA_BUNDLE_PATH: &str = "/etc/ssl/certs/ca-certificates.crt";

#[cfg(target_os = "linux")]
const CHAIN_STA_IN: &str = "GREENLIGHT_STA_IN";
#[cfg(target_os = "linux")]
const CHAIN_STA_OUT: &str = "GREENLIGHT_STA_OUT";
#[cfg(target_os = "linux")]
const CHAIN_STA_FWD: &str = "GREENLIGHT_STA_FWD";

/// RAII wrapper ensuring temporary secret strings (e.g., rendered `wpa_supplicant.conf`) are
/// zeroized in RAM on every exit path (normal return, error, or panic).
struct ZeroizingString(String);

impl ZeroizingString {
    fn as_str(&self) -> &str {
        &self.0
    }
}

impl Drop for ZeroizingString {
    fn drop(&mut self) {
        zeroize_string(&mut self.0);
    }
}

/// Validated Home Wi-Fi STA credentials and timeouts.
///
/// The `psk` field is redacted in [`fmt::Debug`] and zeroized in RAM on [`Drop`].
#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HomeWifiProfile {
    pub ssid: String,
    /// WPA2-PSK passphrase (8..=63 printable ASCII `0x20..=0x7e`) or 64-char hex PMK.
    pub psk: String,
    #[serde(default = "default_iface")]
    pub iface: String,
    #[serde(default = "default_country")]
    pub country_code: String,
    #[serde(default = "default_assoc_timeout_ms")]
    pub assoc_timeout_ms: u64,
    #[serde(default = "default_dhcp_timeout_ms")]
    pub dhcp_timeout_ms: u64,
    #[serde(default = "default_ca_bundle")]
    pub ca_bundle_path: PathBuf,
}

impl Drop for HomeWifiProfile {
    fn drop(&mut self) {
        zeroize_string(&mut self.psk);
    }
}

impl fmt::Debug for HomeWifiProfile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HomeWifiProfile")
            .field("ssid", &self.ssid)
            .field("psk", &"<redacted>")
            .field("iface", &self.iface)
            .field("country_code", &self.country_code)
            .field("assoc_timeout_ms", &self.assoc_timeout_ms)
            .field("dhcp_timeout_ms", &self.dhcp_timeout_ms)
            .field("ca_bundle_path", &self.ca_bundle_path)
            .finish()
    }
}

fn default_iface() -> String {
    DEFAULT_WLAN_IFACE.to_string()
}
fn default_country() -> String {
    "US".to_string()
}
fn default_assoc_timeout_ms() -> u64 {
    12_000
}
fn default_dhcp_timeout_ms() -> u64 {
    10_000
}
fn default_ca_bundle() -> PathBuf {
    PathBuf::from(DEFAULT_CA_BUNDLE_PATH)
}

impl HomeWifiProfile {
    pub fn validate(&self) -> Result<(), WifiError> {
        let iface_bytes = self.iface.as_bytes();
        if iface_bytes.is_empty()
            || iface_bytes.len() > 15
            || !iface_bytes[0].is_ascii_alphabetic()
            || !iface_bytes
                .iter()
                .all(|&b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            return Err(WifiError::InvalidConfig(format!(
                "invalid wireless interface name {:?} (must start with ASCII letter, 1..=15 chars)",
                self.iface
            )));
        }
        if self.country_code.len() != 2
            || !self.country_code.bytes().all(|b| b.is_ascii_uppercase())
        {
            return Err(WifiError::InvalidConfig(format!(
                "invalid regulatory country_code {:?}",
                self.country_code
            )));
        }
        if self.ssid.is_empty()
            || self.ssid.len() > 32
            || self
                .ssid
                .bytes()
                .any(|b| b < 0x20 || b == 0x7f || b == b'"' || b == b'\\')
        {
            return Err(WifiError::InvalidConfig(
                "SSID must be 1..=32 printable chars without quotes, backslashes, or control chars"
                    .to_string(),
            ));
        }

        let is_hex_pmk = self.psk.len() == 64 && self.psk.bytes().all(|b| b.is_ascii_hexdigit());
        let is_passphrase = (8..=63).contains(&self.psk.len())
            && self
                .psk
                .bytes()
                .all(|b| (0x20..=0x7e).contains(&b) && b != b'"' && b != b'\\');
        if !is_hex_pmk && !is_passphrase {
            return Err(WifiError::InvalidConfig(
                "PSK must be an 8..=63 char printable ASCII (0x20..=0x7e, no quotes/backslashes) WPA2 passphrase or 64-hex PMK"
                    .to_string(),
            ));
        }
        Ok(())
    }

    /// Render a hardened WPA2-AES (`RSN`/`CCMP`) `wpa_supplicant.conf` after validation.
    /// Omits unused `ctrl_interface` to minimize local attack surface.
    pub fn render_wpa_supplicant_conf(&self) -> Result<String, WifiError> {
        self.validate()?;
        let is_hex_pmk = self.psk.len() == 64 && self.psk.bytes().all(|b| b.is_ascii_hexdigit());
        let psk_line = if is_hex_pmk {
            format!("    psk={}", self.psk)
        } else {
            format!("    psk=\"{}\"", self.psk)
        };
        Ok(format!(
            "\
update_config=0
country={}
ap_scan=1

network={{
    ssid=\"{}\"
    scan_ssid=1
    key_mgmt=WPA-PSK
    proto=RSN
    pairwise=CCMP
    group=CCMP
{}
}}
",
            self.country_code, self.ssid, psk_line
        ))
    }
}

/// Acquired IPv4 DHCP lease info for STA sync.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StaLease {
    pub iface: String,
    pub ipv4_addr: String,
    pub gateway: Option<String>,
}

/// Errors produced during AP -> STA switching, firewall setup, or teardown.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WifiError {
    InvalidConfig(String),
    StopApFailed(String),
    ModeSwitchFailed(String),
    FirewallFailed(String),
    LinkUpFailed(String),
    WpaConfigFailed(String),
    WpaStartFailed(String),
    AssociationTimeout(String),
    DhcpFailed(String),
    TeardownFailed(String),
    RestoreApFailed(String),
}

impl fmt::Display for WifiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidConfig(s) => write!(f, "invalid Wi-Fi profile: {s}"),
            Self::StopApFailed(s) => write!(f, "failed stopping CarPlay AP services: {s}"),
            Self::ModeSwitchFailed(s) => write!(f, "failed switching wlan0 to managed STA: {s}"),
            Self::FirewallFailed(s) => {
                write!(f, "failed applying strict STA firewall / IPv6 RA drop: {s}")
            }
            Self::LinkUpFailed(s) => write!(f, "failed bringing STA link up: {s}"),
            Self::WpaConfigFailed(s) => write!(f, "failed writing 0600 wpa_supplicant.conf: {s}"),
            Self::WpaStartFailed(s) => write!(f, "failed starting wpa_supplicant: {s}"),
            Self::AssociationTimeout(s) => write!(f, "Home Wi-Fi STA association failed: {s}"),
            Self::DhcpFailed(s) => write!(f, "DHCPv4 lease acquisition failed: {s}"),
            Self::TeardownFailed(s) => write!(f, "STA teardown error: {s}"),
            Self::RestoreApFailed(s) => write!(f, "failed restoring CarPlay AP mode / IPv6: {s}"),
        }
    }
}

impl std::error::Error for WifiError {}

// ── Secure POSIX File Hygiene Helpers (shared across Linux & macOS tests) ────

/// Create (if needed) and verify a `0700` non-symlink directory atomically via `O_NOFOLLOW | O_DIRECTORY`.
pub fn ensure_secure_dir(dir: &Path) -> Result<(), WifiError> {
    if let Ok(meta) = fs::symlink_metadata(dir) {
        if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
            return Err(WifiError::WpaConfigFailed(format!(
                "{} is not a real directory (symlink or non-dir rejected)",
                dir.display()
            )));
        }
    } else {
        DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(dir)
            .map_err(|e| WifiError::WpaConfigFailed(format!("mkdir {}: {e}", dir.display())))?;
    }

    let dir_fd = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_DIRECTORY | libc::O_CLOEXEC)
        .open(dir)
        .map_err(|e| {
            WifiError::WpaConfigFailed(format!("open secure dir {}: {e}", dir.display()))
        })?;
    dir_fd
        .set_permissions(fs::Permissions::from_mode(0o700))
        .map_err(|e| WifiError::WpaConfigFailed(format!("chmod 0700 {}: {e}", dir.display())))?;
    Ok(())
}

/// Write `wpa_supplicant.conf` safely:
/// 1. Ensure parent dir is a `0700` non-symlink directory.
/// 2. Unlink any stale file or symlink at `path` (never following symlinks).
/// 3. Create brand-new inode with `O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC` and mode `0600`.
/// 4. Enforce `0600` via `fchmod`, write bytes, `flush`, and `sync_all`.
pub fn write_wpa_config_secure(path: &Path, content: &str) -> Result<(), WifiError> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        ensure_secure_dir(parent)?;
    }

    match fs::remove_file(path) {
        Ok(()) => {}
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(WifiError::WpaConfigFailed(format!(
                "unlink stale {}: {e}",
                path.display()
            )));
        }
    }

    let mut f = OpenOptions::new()
        .create_new(true)
        .write(true)
        .mode(0o600)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| WifiError::WpaConfigFailed(format!("create {}: {e}", path.display())))?;
    f.set_permissions(fs::Permissions::from_mode(0o600))
        .map_err(|e| WifiError::WpaConfigFailed(format!("fchmod 0600 {}: {e}", path.display())))?;
    f.write_all(content.as_bytes())
        .map_err(|e| WifiError::WpaConfigFailed(format!("write {}: {e}", path.display())))?;
    f.flush()
        .map_err(|e| WifiError::WpaConfigFailed(format!("flush {}: {e}", path.display())))?;
    sync_file_strict(&f)
        .map_err(|e| WifiError::WpaConfigFailed(format!("fsync {}: {e}", path.display())))?;
    Ok(())
}

/// Sync a file cleanly across Linux ext4/tmpfs and macOS APFS without silently ignoring real I/O
/// errors (falls back from macOS `F_FULLFSYNC` to `libc::fsync` only on `EINVAL`/`ENOTSUP`,
/// retrying on `EINTR`).
fn sync_file_strict(file: &File) -> io::Result<()> {
    match file.sync_all() {
        Ok(()) => Ok(()),
        Err(e) if is_fullfsync_unsupported(&e) => loop {
            // SAFETY: `file.as_raw_fd()` is a valid open descriptor owned by `file`.
            let rc = unsafe { libc::fsync(file.as_raw_fd()) };
            if rc == 0 {
                return Ok(());
            }
            let err = io::Error::last_os_error();
            if err.kind() != io::ErrorKind::Interrupted {
                return Err(err);
            }
        },
        Err(e) => Err(e),
    }
}

#[allow(unreachable_patterns)]
fn is_fullfsync_unsupported(err: &io::Error) -> bool {
    matches!(
        err.raw_os_error(),
        Some(libc::EINVAL) | Some(libc::ENOTSUP) | Some(libc::EOPNOTSUPP)
    )
}

/// Overwrite `wpa_supplicant.conf` contents with zeros and `fsync` BEFORE unlinking.
/// Never follows symlinks (`O_NOFOLLOW`).
pub fn remove_wpa_config_secure(path: &Path) -> Result<(), WifiError> {
    let mut teardown_err: Option<WifiError> = None;
    match OpenOptions::new()
        .write(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
    {
        Ok(mut f) => {
            if let Ok(meta) = f.metadata()
                && meta.file_type().is_file()
            {
                let mut remaining = meta.len();
                let zeros = [0u8; 4096];
                while remaining > 0 {
                    let chunk = remaining.min(zeros.len() as u64) as usize;
                    if let Err(e) = f.write_all(&zeros[..chunk]) {
                        teardown_err = Some(WifiError::TeardownFailed(format!(
                            "zeroize {}: {e}",
                            path.display()
                        )));
                        break;
                    }
                    remaining -= chunk as u64;
                }
                if teardown_err.is_none() {
                    if let Err(e) = f.flush() {
                        teardown_err = Some(WifiError::TeardownFailed(format!(
                            "flush zeroized {}: {e}",
                            path.display()
                        )));
                    } else if let Err(e) = sync_file_strict(&f) {
                        teardown_err = Some(WifiError::TeardownFailed(format!(
                            "fsync zeroized {}: {e}",
                            path.display()
                        )));
                    }
                }
            }
            drop(f);
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(()),
        Err(e) if e.raw_os_error() == Some(libc::ELOOP) => {
            // Symlink at path: do not follow, just unlink below.
        }
        Err(e) => {
            return Err(WifiError::TeardownFailed(format!(
                "open for zeroize {}: {e}",
                path.display()
            )));
        }
    }

    // Always attempt unlink even if zeroize/flush/fsync failed so secret credentials are never stranded.
    match fs::remove_file(path) {
        Ok(()) => {}
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(WifiError::TeardownFailed(format!(
                "unlink {}: {e}",
                path.display()
            )));
        }
    }

    if let Some(err) = teardown_err {
        return Err(err);
    }
    Ok(())
}

/// Stop a single daemon tracked by `pid_path` using `SIGTERM` -> poll -> `SIGKILL` escalation,
/// then unlink the pidfile. Never kills PID `<= 1` and verifies `/proc/<pid>/comm` on Linux
/// to guard against PID reuse.
pub fn stop_pidfile(
    pid_path: &Path,
    expected_comm: Option<&str>,
    grace: Duration,
) -> Result<(), WifiError> {
    let f = match OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(pid_path)
    {
        Ok(f) => f,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(()),
        Err(e) if e.raw_os_error() == Some(libc::ELOOP) => {
            let _ = fs::remove_file(pid_path);
            return Ok(());
        }
        Err(e) => {
            return Err(WifiError::TeardownFailed(format!(
                "open pidfile {}: {e}",
                pid_path.display()
            )));
        }
    };

    let mut buf = Vec::new();
    let _ = f.take(64).read_to_end(&mut buf);
    let pid_str = String::from_utf8_lossy(&buf);
    let Ok(pid) = pid_str.trim().parse::<libc::pid_t>() else {
        let _ = fs::remove_file(pid_path);
        return Ok(());
    };
    if pid <= 1 {
        let _ = fs::remove_file(pid_path);
        return Ok(());
    }

    // On Linux, verify `/proc/<pid>/comm` matches the expected process name before signaling.
    #[cfg(target_os = "linux")]
    if let Some(expected) = expected_comm {
        let comm_path = format!("/proc/{pid}/comm");
        if let Ok(comm) = fs::read_to_string(&comm_path)
            && !comm.trim().starts_with(expected)
        {
            let _ = fs::remove_file(pid_path);
            return Ok(());
        }
    }
    #[cfg(not(target_os = "linux"))]
    let _ = expected_comm;

    // SAFETY: `pid > 1` is validated above; sending SIGTERM to our scoped child PID is safe.
    let rc = unsafe { libc::kill(pid, libc::SIGTERM) };
    if rc == 0 {
        let deadline = std::time::Instant::now() + grace;
        let mut exited = false;
        while std::time::Instant::now() < deadline {
            // SAFETY: signal 0 checks process existence without delivering a signal.
            let probe = unsafe { libc::kill(pid, 0) };
            if probe != 0 && io::Error::last_os_error().raw_os_error() == Some(libc::ESRCH) {
                exited = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(25));
        }
        if !exited {
            // SAFETY: escalate to SIGKILL if the scoped daemon ignored SIGTERM past grace window.
            let _ = unsafe { libc::kill(pid, libc::SIGKILL) };
            let kill_deadline = std::time::Instant::now() + Duration::from_millis(250);
            while std::time::Instant::now() < kill_deadline {
                let probe = unsafe { libc::kill(pid, 0) };
                if probe != 0 && io::Error::last_os_error().raw_os_error() == Some(libc::ESRCH) {
                    break;
                }
                std::thread::sleep(Duration::from_millis(25));
            }
        }
    }

    let _ = fs::remove_file(pid_path);
    Ok(())
}

/// Testable OS interface for WL1285Q AP <-> STA transitions and firewall enforcement.
pub trait WifiPlatform: Send {
    fn stop_ap_services(&mut self, iface: &str) -> Result<(), WifiError>;
    /// Bring `iface` DOWN and switch to `managed` mode (MUST keep link DOWN until firewall succeeds).
    fn switch_to_managed_mode(&mut self, iface: &str) -> Result<(), WifiError>;
    fn apply_sta_firewall_and_drop_ipv6_ra(&mut self, iface: &str) -> Result<(), WifiError>;
    /// Bring `iface` UP strictly AFTER firewall + IPv6 disable succeed.
    fn link_up(&mut self, iface: &str) -> Result<(), WifiError>;
    fn write_wpa_config(&mut self, path: &Path, content: &str) -> Result<(), WifiError>;
    fn start_wpa_supplicant(&mut self, iface: &str, conf_path: &Path) -> Result<(), WifiError>;
    fn wait_sta_associated(&mut self, iface: &str, timeout: Duration) -> Result<(), WifiError>;
    fn acquire_dhcp_v4(&mut self, iface: &str, timeout: Duration) -> Result<StaLease, WifiError>;
    fn stop_sta_services(&mut self, iface: &str) -> Result<(), WifiError>;
    fn remove_wpa_config(&mut self, path: &Path) -> Result<(), WifiError>;
    fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), WifiError>;
    fn link_down(&mut self, iface: &str) -> Result<(), WifiError>;
    /// Switch `iface` back to `__ap` mode and restore IPv6 (`disable_ipv6=0`) for CarPlay Bonjour.
    fn restore_ap_mode(&mut self, iface: &str) -> Result<(), WifiError>;
}

/// Orchestrates the sequential WL1285Q AP -> STA switch with guaranteed fail-closed cleanup.
///
/// Implements [`Drop`] so early returns or panics while STA/firewall/PSK state is active
/// always run fail-closed teardown.
pub struct WifiStaController<P: WifiPlatform> {
    platform: P,
    wpa_conf_path: PathBuf,
    sta_active: bool,
    firewall_attempted: bool,
    wpa_conf_written: bool,
    active_iface: Option<String>,
}

impl<P: WifiPlatform> Drop for WifiStaController<P> {
    fn drop(&mut self) {
        if self.sta_active || self.firewall_attempted || self.wpa_conf_written {
            let _ = self.teardown_for_sleep();
        }
    }
}

impl<P: WifiPlatform> WifiStaController<P> {
    pub fn new(platform: P) -> Self {
        Self {
            platform,
            wpa_conf_path: PathBuf::from(DEFAULT_WPA_CONF_PATH),
            sta_active: false,
            firewall_attempted: false,
            wpa_conf_written: false,
            active_iface: None,
        }
    }

    pub fn with_wpa_conf_path(mut self, path: impl Into<PathBuf>) -> Self {
        self.wpa_conf_path = path.into();
        self
    }

    pub fn platform(&self) -> &P {
        &self.platform
    }

    pub fn platform_mut(&mut self) -> &mut P {
        &mut self.platform
    }

    pub fn is_sta_active(&self) -> bool {
        self.sta_active
    }

    /// Execute the exact WL1285Q sequential AP -> STA switch:
    /// 1. Validate profile & render hardened WPA2-AES config (wrapped in RAM-zeroizing guard)
    /// 2. Stop `hostapd` & `udhcpd`
    /// 3. Bring `wlan0` DOWN and switch to `managed` mode (zero WL1285Q firmware reload!)
    /// 4. Install strict `INPUT` + `OUTPUT` + `FORWARD` DROP firewall + IPv6 RA/disable (fail-closed!)
    /// 5. Bring `wlan0` UP (strictly AFTER step 4 succeeds!)
    /// 6. Write `0600` `wpa_supplicant.conf` (scrubbing RAM copy immediately), associate, and acquire DHCPv4
    ///
    /// On ANY error after step 2, automatically runs fail-closed STA teardown, firewall cleanup
    /// (including partial firewall installs), and PSK zeroization/removal.
    pub fn connect_sta(&mut self, profile: &HomeWifiProfile) -> Result<StaLease, WifiError> {
        let wpa_conf = ZeroizingString(profile.render_wpa_supplicant_conf()?);
        let iface = profile.iface.clone();
        self.active_iface = Some(iface.clone());

        self.platform.stop_ap_services(&iface)?;

        if let Err(e) = self.platform.switch_to_managed_mode(&iface) {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        // Security invariant: mark attempted BEFORE running rules so partial failures always clean up,
        // and firewall + IPv6 disable MUST succeed BEFORE bringing link UP or starting wpa_supplicant!
        self.firewall_attempted = true;
        if let Err(e) = self.platform.apply_sta_firewall_and_drop_ipv6_ra(&iface) {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        if let Err(e) = self.platform.link_up(&iface) {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        self.wpa_conf_written = true;
        let write_res = self
            .platform
            .write_wpa_config(&self.wpa_conf_path, wpa_conf.as_str());
        // Scrub rendered PSK config from RAM immediately after handoff to disk.
        drop(wpa_conf);
        if let Err(e) = write_res {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        self.sta_active = true;
        if let Err(e) = self
            .platform
            .start_wpa_supplicant(&iface, &self.wpa_conf_path)
        {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        if let Err(e) = self
            .platform
            .wait_sta_associated(&iface, Duration::from_millis(profile.assoc_timeout_ms))
        {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        match self
            .platform
            .acquire_dhcp_v4(&iface, Duration::from_millis(profile.dhcp_timeout_ms))
        {
            Ok(lease) => Ok(lease),
            Err(e) => {
                let _ = self.teardown_for_sleep();
                Err(e)
            }
        }
    }

    /// Cleanly tear down STA mode, zeroize & delete temporary PSK config, remove firewall rules,
    /// and power down `wlan0` for `0.002 A` deep sleep.
    pub fn teardown_for_sleep(&mut self) -> Result<(), WifiError> {
        let iface = self
            .active_iface
            .clone()
            .unwrap_or_else(|| DEFAULT_WLAN_IFACE.to_string());
        let mut first_err: Option<WifiError> = None;

        if let Err(e) = self.platform.stop_sta_services(&iface) {
            first_err.get_or_insert(e);
        }
        if let Err(e) = self.platform.remove_wpa_config(&self.wpa_conf_path) {
            first_err.get_or_insert(e);
        }
        self.wpa_conf_written = false;

        if let Err(e) = self.platform.link_down(&iface) {
            first_err.get_or_insert(e);
        }
        if self.firewall_attempted {
            if let Err(e) = self.platform.clear_sta_firewall(&iface) {
                first_err.get_or_insert(e);
            }
            self.firewall_attempted = false;
        }

        self.sta_active = false;
        match first_err {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// Tear down STA mode and hand `wlan0` cleanly back to CarPlay AP mode (driver returned ACC ON).
    /// Always attempts `restore_ap_mode` (including IPv6 restoration) even if teardown returned an error.
    pub fn teardown_and_restore_ap(&mut self) -> Result<(), WifiError> {
        let iface = self
            .active_iface
            .clone()
            .unwrap_or_else(|| DEFAULT_WLAN_IFACE.to_string());
        let teardown_res = self.teardown_for_sleep();
        let restore_res = self.platform.restore_ap_mode(&iface);
        teardown_res.and(restore_res)
    }
}

// ── Real Linux WL1285Q Implementation ────────────────────────────────────────

#[cfg(target_os = "linux")]
#[derive(Debug, Clone)]
pub struct LinuxWifiPlatform {
    runtime_dir: PathBuf,
    cancel: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
}

#[cfg(target_os = "linux")]
impl Default for LinuxWifiPlatform {
    fn default() -> Self {
        Self {
            runtime_dir: PathBuf::from(DEFAULT_RUNTIME_DIR),
            cancel: None,
        }
    }
}

#[cfg(target_os = "linux")]
impl LinuxWifiPlatform {
    pub fn with_runtime_dir(runtime_dir: impl Into<PathBuf>) -> Self {
        Self {
            runtime_dir: runtime_dir.into(),
            cancel: None,
        }
    }

    /// Attach a cooperative cancellation flag polled during `wait_sta_associated` and
    /// `acquire_dhcp_v4` so `ACC ON` / FMVSS 111 Reverse / emergency sleep aborts within `<= 200 ms`.
    pub fn with_cancel_flag(
        mut self,
        cancel: std::sync::Arc<std::sync::atomic::AtomicBool>,
    ) -> Self {
        self.cancel = Some(cancel);
        self
    }

    fn is_cancelled(&self) -> bool {
        self.cancel
            .as_ref()
            .is_some_and(|c| c.load(std::sync::atomic::Ordering::Acquire))
    }

    fn wpa_pid_path(&self, iface: &str) -> PathBuf {
        self.runtime_dir.join(format!("sta-wpa-{iface}.pid"))
    }

    fn udhcpc_pid_path(&self, iface: &str) -> PathBuf {
        self.runtime_dir.join(format!("sta-udhcpc-{iface}.pid"))
    }

    fn run_cmd(prog: &str, args: &[&str]) -> Result<String, String> {
        let out = std::process::Command::new(prog)
            .args(args)
            .output()
            .map_err(|e| format!("{prog}: {e}"))?;
        if out.status.success() {
            Ok(String::from_utf8_lossy(&out.stdout).into_owned())
        } else {
            Err(format!(
                "{prog} {:?} exited {:?}: {}",
                args,
                out.status.code(),
                String::from_utf8_lossy(&out.stderr).trim()
            ))
        }
    }

    fn iptables_delete_all(args: &[&str]) {
        for _ in 0..16 {
            if Self::run_cmd("iptables", args).is_err() {
                break;
            }
        }
    }

    fn add_established_accept(chain: &str) -> Result<(), WifiError> {
        Self::run_cmd(
            "iptables",
            &[
                "-A",
                chain,
                "-m",
                "conntrack",
                "--ctstate",
                "ESTABLISHED,RELATED",
                "-j",
                "ACCEPT",
            ],
        )
        .or_else(|_| {
            Self::run_cmd(
                "iptables",
                &[
                    "-A",
                    chain,
                    "-m",
                    "state",
                    "--state",
                    "ESTABLISHED,RELATED",
                    "-j",
                    "ACCEPT",
                ],
            )
        })
        .map(|_| ())
        .map_err(WifiError::FirewallFailed)
    }

    fn ensure_fresh_chain(chain: &str) -> Result<(), WifiError> {
        let _ = Self::run_cmd("iptables", &["-N", chain]);
        Self::run_cmd("iptables", &["-F", chain]).map_err(WifiError::FirewallFailed)?;
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl WifiPlatform for LinuxWifiPlatform {
    fn stop_ap_services(&mut self, iface: &str) -> Result<(), WifiError> {
        let _ = Self::run_cmd("killall", &["hostapd"]);
        let _ = Self::run_cmd("killall", &["udhcpd"]);
        let _ = Self::run_cmd("ip", &["addr", "flush", "dev", iface]);
        Ok(())
    }

    fn switch_to_managed_mode(&mut self, iface: &str) -> Result<(), WifiError> {
        // Keep link DOWN until firewall & IPv6 disable are installed!
        Self::run_cmd("ip", &["link", "set", iface, "down"])
            .map_err(WifiError::ModeSwitchFailed)?;
        Self::run_cmd("iw", &["dev", iface, "set", "type", "managed"])
            .map_err(WifiError::ModeSwitchFailed)?;
        Ok(())
    }

    fn apply_sta_firewall_and_drop_ipv6_ra(&mut self, iface: &str) -> Result<(), WifiError> {
        // 1. Drop IPv6 Router Advertisements & disable IPv6 on STA interface while link is DOWN.
        let accept_ra = format!("/proc/sys/net/ipv6/conf/{iface}/accept_ra");
        let disable_v6 = format!("/proc/sys/net/ipv6/conf/{iface}/disable_ipv6");
        if Path::new(&accept_ra).exists() {
            fs::write(&accept_ra, "0\n")
                .map_err(|e| WifiError::FirewallFailed(format!("{accept_ra}: {e}")))?;
        }
        if Path::new(&disable_v6).exists() {
            fs::write(&disable_v6, "1\n")
                .map_err(|e| WifiError::FirewallFailed(format!("{disable_v6}: {e}")))?;
        }

        // 2. INPUT chain: allow only ESTABLISHED,RELATED + DHCPv4 replies (UDP sport 67 -> dport 68), DROP rest.
        Self::ensure_fresh_chain(CHAIN_STA_IN)?;
        Self::add_established_accept(CHAIN_STA_IN)?;
        Self::run_cmd(
            "iptables",
            &[
                "-A",
                CHAIN_STA_IN,
                "-p",
                "udp",
                "--sport",
                "67",
                "--dport",
                "68",
                "-j",
                "ACCEPT",
            ],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd("iptables", &["-A", CHAIN_STA_IN, "-j", "DROP"])
            .map_err(WifiError::FirewallFailed)?;

        Self::iptables_delete_all(&["-D", "INPUT", "-i", iface, "-j", CHAIN_STA_IN]);
        Self::run_cmd(
            "iptables",
            &["-I", "INPUT", "1", "-i", iface, "-j", CHAIN_STA_IN],
        )
        .map_err(WifiError::FirewallFailed)?;

        // 3. OUTPUT chain: allow only ESTABLISHED,RELATED + DHCPv4 (UDP 68->67) + DNS (UDP/TCP 53) + HTTPS (TCP 443), DROP rest.
        Self::ensure_fresh_chain(CHAIN_STA_OUT)?;
        Self::add_established_accept(CHAIN_STA_OUT)?;
        Self::run_cmd(
            "iptables",
            &[
                "-A",
                CHAIN_STA_OUT,
                "-p",
                "udp",
                "--sport",
                "68",
                "--dport",
                "67",
                "-j",
                "ACCEPT",
            ],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd(
            "iptables",
            &[
                "-A",
                CHAIN_STA_OUT,
                "-p",
                "udp",
                "--dport",
                "53",
                "-j",
                "ACCEPT",
            ],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd(
            "iptables",
            &[
                "-A",
                CHAIN_STA_OUT,
                "-p",
                "tcp",
                "--dport",
                "53",
                "-j",
                "ACCEPT",
            ],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd(
            "iptables",
            &[
                "-A",
                CHAIN_STA_OUT,
                "-p",
                "tcp",
                "--dport",
                "443",
                "-j",
                "ACCEPT",
            ],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd("iptables", &["-A", CHAIN_STA_OUT, "-j", "DROP"])
            .map_err(WifiError::FirewallFailed)?;

        Self::iptables_delete_all(&["-D", "OUTPUT", "-o", iface, "-j", CHAIN_STA_OUT]);
        Self::run_cmd(
            "iptables",
            &["-I", "OUTPUT", "1", "-o", iface, "-j", CHAIN_STA_OUT],
        )
        .map_err(WifiError::FirewallFailed)?;

        // 4. FORWARD chain: unconditionally DROP any traffic forwarded to/from STA interface.
        Self::ensure_fresh_chain(CHAIN_STA_FWD)?;
        Self::run_cmd("iptables", &["-A", CHAIN_STA_FWD, "-j", "DROP"])
            .map_err(WifiError::FirewallFailed)?;

        Self::iptables_delete_all(&["-D", "FORWARD", "-i", iface, "-j", CHAIN_STA_FWD]);
        Self::iptables_delete_all(&["-D", "FORWARD", "-o", iface, "-j", CHAIN_STA_FWD]);
        Self::run_cmd(
            "iptables",
            &["-I", "FORWARD", "1", "-i", iface, "-j", CHAIN_STA_FWD],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd(
            "iptables",
            &["-I", "FORWARD", "1", "-o", iface, "-j", CHAIN_STA_FWD],
        )
        .map_err(WifiError::FirewallFailed)?;

        Ok(())
    }

    fn link_up(&mut self, iface: &str) -> Result<(), WifiError> {
        Self::run_cmd("ip", &["link", "set", iface, "up"]).map_err(WifiError::LinkUpFailed)?;
        Ok(())
    }

    fn write_wpa_config(&mut self, path: &Path, content: &str) -> Result<(), WifiError> {
        write_wpa_config_secure(path, content)
    }

    fn start_wpa_supplicant(&mut self, iface: &str, conf_path: &Path) -> Result<(), WifiError> {
        ensure_secure_dir(&self.runtime_dir)?;
        let pid_path = self.wpa_pid_path(iface);
        let _ = fs::remove_file(&pid_path);
        let conf = conf_path.to_string_lossy();
        let pid_arg = pid_path.to_string_lossy();
        Self::run_cmd(
            "wpa_supplicant",
            &["-B", "-Dnl80211", "-i", iface, "-c", &conf, "-P", &pid_arg],
        )
        .map_err(WifiError::WpaStartFailed)?;
        Ok(())
    }

    fn wait_sta_associated(&mut self, iface: &str, timeout: Duration) -> Result<(), WifiError> {
        let start = std::time::Instant::now();
        while start.elapsed() < timeout {
            if self.is_cancelled() {
                return Err(WifiError::AssociationTimeout(format!(
                    "association cancelled on {iface}"
                )));
            }
            if let Ok(out) = Self::run_cmd("iw", &["dev", iface, "link"])
                && out.contains("Connected to")
            {
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        Err(WifiError::AssociationTimeout(format!(
            "timed out waiting for {iface} association after {} ms",
            timeout.as_millis()
        )))
    }

    fn acquire_dhcp_v4(&mut self, iface: &str, timeout: Duration) -> Result<StaLease, WifiError> {
        if self.is_cancelled() {
            return Err(WifiError::DhcpFailed(format!("DHCP cancelled on {iface}")));
        }
        ensure_secure_dir(&self.runtime_dir)?;
        let pid_path = self.udhcpc_pid_path(iface);
        let _ = fs::remove_file(&pid_path);
        let pid_arg = pid_path.to_string_lossy().into_owned();
        let tries = (timeout.as_secs() / 2).clamp(2, 10).to_string();
        let args = [
            "-i", iface, "-p", &pid_arg, "-n", "-q", "-t", &tries, "-T", "2",
        ];
        let mut child = std::process::Command::new("udhcpc")
            .args(args)
            .stdin(std::process::Stdio::null())
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::piped())
            .spawn()
            .map_err(|e| WifiError::DhcpFailed(format!("udhcpc: {e}")))?;

        let deadline = std::time::Instant::now() + timeout + Duration::from_secs(5);
        let status = loop {
            if self.is_cancelled() {
                let _ = child.kill();
                let _ = child.wait();
                let _ = fs::remove_file(&pid_path);
                return Err(WifiError::DhcpFailed(format!("DHCP cancelled on {iface}")));
            }
            match child.try_wait() {
                Ok(Some(st)) => break st,
                Ok(None) => {
                    if std::time::Instant::now() >= deadline {
                        let _ = child.kill();
                        let _ = child.wait();
                        let _ = fs::remove_file(&pid_path);
                        return Err(WifiError::DhcpFailed(format!(
                            "udhcpc timed out on {iface}"
                        )));
                    }
                    std::thread::sleep(Duration::from_millis(50));
                }
                Err(e) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    let _ = fs::remove_file(&pid_path);
                    return Err(WifiError::DhcpFailed(format!("wait udhcpc: {e}")));
                }
            }
        };
        let _ = fs::remove_file(&pid_path);
        if !status.success() {
            let mut stderr_buf = Vec::new();
            if let Some(se) = child.stderr.take() {
                let _ = se.take(2048).read_to_end(&mut stderr_buf);
            }
            return Err(WifiError::DhcpFailed(format!(
                "udhcpc {:?} exited {:?}: {}",
                args,
                status.code(),
                String::from_utf8_lossy(&stderr_buf).trim()
            )));
        }

        let out = Self::run_cmd("ip", &["-4", "addr", "show", "dev", iface])
            .map_err(WifiError::DhcpFailed)?;
        let ipv4 = out
            .lines()
            .find_map(|ln| {
                let t = ln.trim();
                t.strip_prefix("inet ")
                    .and_then(|rest| rest.split('/').next())
                    .map(str::to_string)
            })
            .ok_or_else(|| WifiError::DhcpFailed(format!("no IPv4 address on {iface}")))?;
        Ok(StaLease {
            iface: iface.to_string(),
            ipv4_addr: ipv4,
            gateway: None,
        })
    }

    fn stop_sta_services(&mut self, iface: &str) -> Result<(), WifiError> {
        let mut first_err = None;
        if let Err(e) = stop_pidfile(
            &self.udhcpc_pid_path(iface),
            Some("udhcpc"),
            Duration::from_millis(500),
        ) {
            first_err.get_or_insert(e);
        }
        if let Err(e) = stop_pidfile(
            &self.wpa_pid_path(iface),
            Some("wpa_supplicant"),
            Duration::from_millis(1_000),
        ) {
            first_err.get_or_insert(e);
        }
        let _ = Self::run_cmd("ip", &["addr", "flush", "dev", iface]);
        match first_err {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    fn remove_wpa_config(&mut self, path: &Path) -> Result<(), WifiError> {
        remove_wpa_config_secure(path)
    }

    fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), WifiError> {
        Self::iptables_delete_all(&["-D", "INPUT", "-i", iface, "-j", CHAIN_STA_IN]);
        let _ = Self::run_cmd("iptables", &["-F", CHAIN_STA_IN]);
        let _ = Self::run_cmd("iptables", &["-X", CHAIN_STA_IN]);

        Self::iptables_delete_all(&["-D", "OUTPUT", "-o", iface, "-j", CHAIN_STA_OUT]);
        let _ = Self::run_cmd("iptables", &["-F", CHAIN_STA_OUT]);
        let _ = Self::run_cmd("iptables", &["-X", CHAIN_STA_OUT]);

        Self::iptables_delete_all(&["-D", "FORWARD", "-i", iface, "-j", CHAIN_STA_FWD]);
        Self::iptables_delete_all(&["-D", "FORWARD", "-o", iface, "-j", CHAIN_STA_FWD]);
        let _ = Self::run_cmd("iptables", &["-F", CHAIN_STA_FWD]);
        let _ = Self::run_cmd("iptables", &["-X", CHAIN_STA_FWD]);

        // Restore IPv6 (while link is already DOWN) so CarPlay AP link-local Bonjour/mDNS is never left broken.
        let disable_v6 = format!("/proc/sys/net/ipv6/conf/{iface}/disable_ipv6");
        if Path::new(&disable_v6).exists() {
            let _ = fs::write(&disable_v6, "0\n");
        }
        Ok(())
    }

    fn link_down(&mut self, iface: &str) -> Result<(), WifiError> {
        let _ = Self::run_cmd("ip", &["link", "set", iface, "down"]);
        Ok(())
    }

    fn restore_ap_mode(&mut self, iface: &str) -> Result<(), WifiError> {
        // Restore IPv6 so Wireless CarPlay IPv6 link-local (fe80::) Bonjour/mDNS works on ACC ON!
        let disable_v6 = format!("/proc/sys/net/ipv6/conf/{iface}/disable_ipv6");
        let ipv6_res = if Path::new(&disable_v6).exists() {
            fs::write(&disable_v6, "0\n")
                .map_err(|e| WifiError::RestoreApFailed(format!("{disable_v6}: {e}")))
        } else {
            Ok(())
        };
        let iw_res = Self::run_cmd("iw", &["dev", iface, "set", "type", "__ap"])
            .map(|_| ())
            .map_err(WifiError::RestoreApFailed);
        ipv6_res.and(iw_res)
    }
}

// ── Deterministic Mock for Unit & Integration Tests ──────────────────────────

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WifiOp {
    StopApServices(String),
    SwitchToManaged(String),
    ApplyFirewallAndDropIpv6Ra(String),
    LinkUp(String),
    WriteWpaConfig { path: PathBuf, content: String },
    StartWpaSupplicant { iface: String, conf_path: PathBuf },
    WaitAssociated(String),
    AcquireDhcpV4(String),
    StopStaServices(String),
    RemoveWpaConfig(PathBuf),
    ClearFirewall(String),
    LinkDown(String),
    RestoreApMode(String),
}

#[derive(Debug, Default)]
pub struct MockWifiPlatform {
    pub ops: Vec<WifiOp>,
    pub fail_firewall: Option<String>,
    pub fail_link_up: Option<String>,
    pub fail_assoc: Option<String>,
    pub fail_dhcp: Option<String>,
    pub fail_teardown: Option<String>,
    pub fail_restore_ap: Option<String>,
    pub lease_ip: Option<String>,
}

impl WifiPlatform for MockWifiPlatform {
    fn stop_ap_services(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::StopApServices(iface.to_string()));
        Ok(())
    }

    fn switch_to_managed_mode(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::SwitchToManaged(iface.to_string()));
        Ok(())
    }

    fn apply_sta_firewall_and_drop_ipv6_ra(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops
            .push(WifiOp::ApplyFirewallAndDropIpv6Ra(iface.to_string()));
        if let Some(ref msg) = self.fail_firewall {
            return Err(WifiError::FirewallFailed(msg.clone()));
        }
        Ok(())
    }

    fn link_up(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::LinkUp(iface.to_string()));
        if let Some(ref msg) = self.fail_link_up {
            return Err(WifiError::LinkUpFailed(msg.clone()));
        }
        Ok(())
    }

    fn write_wpa_config(&mut self, path: &Path, content: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::WriteWpaConfig {
            path: path.to_path_buf(),
            content: content.to_string(),
        });
        Ok(())
    }

    fn start_wpa_supplicant(&mut self, iface: &str, conf_path: &Path) -> Result<(), WifiError> {
        self.ops.push(WifiOp::StartWpaSupplicant {
            iface: iface.to_string(),
            conf_path: conf_path.to_path_buf(),
        });
        Ok(())
    }

    fn wait_sta_associated(&mut self, iface: &str, _timeout: Duration) -> Result<(), WifiError> {
        self.ops.push(WifiOp::WaitAssociated(iface.to_string()));
        if let Some(ref msg) = self.fail_assoc {
            return Err(WifiError::AssociationTimeout(msg.clone()));
        }
        Ok(())
    }

    fn acquire_dhcp_v4(&mut self, iface: &str, _timeout: Duration) -> Result<StaLease, WifiError> {
        self.ops.push(WifiOp::AcquireDhcpV4(iface.to_string()));
        if let Some(ref msg) = self.fail_dhcp {
            return Err(WifiError::DhcpFailed(msg.clone()));
        }
        Ok(StaLease {
            iface: iface.to_string(),
            ipv4_addr: self
                .lease_ip
                .clone()
                .unwrap_or_else(|| "192.168.1.42".to_string()),
            gateway: Some("192.168.1.1".to_string()),
        })
    }

    fn stop_sta_services(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::StopStaServices(iface.to_string()));
        if let Some(ref msg) = self.fail_teardown {
            return Err(WifiError::TeardownFailed(msg.clone()));
        }
        Ok(())
    }

    fn remove_wpa_config(&mut self, path: &Path) -> Result<(), WifiError> {
        self.ops.push(WifiOp::RemoveWpaConfig(path.to_path_buf()));
        Ok(())
    }

    fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::ClearFirewall(iface.to_string()));
        Ok(())
    }

    fn link_down(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::LinkDown(iface.to_string()));
        Ok(())
    }

    fn restore_ap_mode(&mut self, iface: &str) -> Result<(), WifiError> {
        self.ops.push(WifiOp::RestoreApMode(iface.to_string()));
        if let Some(ref msg) = self.fail_restore_ap {
            return Err(WifiError::RestoreApFailed(msg.clone()));
        }
        Ok(())
    }
}
