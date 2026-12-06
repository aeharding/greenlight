//! WL1285Q sequential AP -> STA Home Wi-Fi sync controller with strict inbound
//! firewall and IPv6 RA drop (Issue #4, Milestone 2).
//!
//! Hardware note (Mazda Gen-1 TI WL1285Q on `usdhc2`):
//! Switching sequentially (`stop hostapd/udhcpd` -> `iw dev wlan0 set type managed` ->
//! inbound firewall + IPv6 RA drop -> `wpa_supplicant` -> `udhcpc`) reuses the already
//! loaded `wl128x-fw-5-sr.bin` / `wl128x-fw-5-mr.bin` firmware with ZERO firmware reload.
//!
//! Security invariants:
//! - Strict inbound firewall (DROP all unsolicited inbound on `wlan0`; allow only
//!   `ESTABLISHED,RELATED` + DHCPv4 UDP 68) and IPv6 RA drop (`accept_ra=0`, `disable_ipv6=1`)
//!   MUST succeed BEFORE `wpa_supplicant` ever associates with a LAN.
//! - Temporary `wpa_supplicant.conf` is written with `0600` permissions (WPA2-AES/RSN only;
//!   no WEP/TKIP/open downgrade) and unconditionally deleted on teardown.

use serde::{Deserialize, Serialize};
use std::fmt;
use std::path::{Path, PathBuf};
use std::time::Duration;

pub const DEFAULT_WLAN_IFACE: &str = "wlan0";
pub const DEFAULT_WPA_CONF_PATH: &str = "/tmp/greenlight-sta-wpa.conf";
pub const DEFAULT_CA_BUNDLE_PATH: &str = "/etc/ssl/certs/ca-certificates.crt";

/// Validated Home Wi-Fi STA credentials and timeouts.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HomeWifiProfile {
    pub ssid: String,
    /// WPA2-PSK passphrase (8..=63 printable ASCII) or 64-char hex PMK.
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
        if self.iface.is_empty()
            || self.iface.len() > 15
            || !self
                .iface
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            return Err(WifiError::InvalidConfig(format!(
                "invalid wireless interface name {:?}",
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
            && !self
                .psk
                .bytes()
                .any(|b| b < 0x20 || b == 0x7f || b == b'"' || b == b'\\');
        if !is_hex_pmk && !is_passphrase {
            return Err(WifiError::InvalidConfig(
                "PSK must be an 8..=63 char printable WPA2 passphrase (no quotes/backslashes) or 64-hex PMK"
                    .to_string(),
            ));
        }
        Ok(())
    }

    /// Render a hardened WPA2-AES (`RSN`/`CCMP`) `wpa_supplicant.conf` after validation.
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
ctrl_interface=/var/run/wpa_supplicant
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
    WpaConfigFailed(String),
    WpaStartFailed(String),
    AssociationTimeout(String),
    DhcpFailed(String),
    TeardownFailed(String),
}

impl fmt::Display for WifiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidConfig(s) => write!(f, "invalid Wi-Fi profile: {s}"),
            Self::StopApFailed(s) => write!(f, "failed stopping CarPlay AP services: {s}"),
            Self::ModeSwitchFailed(s) => write!(f, "failed switching wlan0 to managed STA: {s}"),
            Self::FirewallFailed(s) => {
                write!(f, "failed applying strict STA inbound firewall / IPv6 RA drop: {s}")
            }
            Self::WpaConfigFailed(s) => write!(f, "failed writing 0600 wpa_supplicant.conf: {s}"),
            Self::WpaStartFailed(s) => write!(f, "failed starting wpa_supplicant: {s}"),
            Self::AssociationTimeout(s) => write!(f, "Home Wi-Fi STA association failed: {s}"),
            Self::DhcpFailed(s) => write!(f, "DHCPv4 lease acquisition failed: {s}"),
            Self::TeardownFailed(s) => write!(f, "STA teardown error: {s}"),
        }
    }
}

impl std::error::Error for WifiError {}

/// Testable OS interface for WL1285Q AP <-> STA transitions and firewall enforcement.
pub trait WifiPlatform: Send {
    fn stop_ap_services(&mut self, iface: &str) -> Result<(), WifiError>;
    fn switch_to_managed_mode(&mut self, iface: &str) -> Result<(), WifiError>;
    fn apply_sta_firewall_and_drop_ipv6_ra(&mut self, iface: &str) -> Result<(), WifiError>;
    fn write_wpa_config(&mut self, path: &Path, content: &str) -> Result<(), WifiError>;
    fn start_wpa_supplicant(&mut self, iface: &str, conf_path: &Path) -> Result<(), WifiError>;
    fn wait_sta_associated(&mut self, iface: &str, timeout: Duration) -> Result<(), WifiError>;
    fn acquire_dhcp_v4(&mut self, iface: &str, timeout: Duration) -> Result<StaLease, WifiError>;
    fn stop_sta_services(&mut self, iface: &str) -> Result<(), WifiError>;
    fn remove_wpa_config(&mut self, path: &Path) -> Result<(), WifiError>;
    fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), WifiError>;
    fn link_down(&mut self, iface: &str) -> Result<(), WifiError>;
    fn restore_ap_mode(&mut self, iface: &str) -> Result<(), WifiError>;
}

/// Orchestrates the sequential WL1285Q AP -> STA switch with guaranteed fail-closed cleanup.
pub struct WifiStaController<P: WifiPlatform> {
    platform: P,
    wpa_conf_path: PathBuf,
    sta_active: bool,
    firewall_installed: bool,
    active_iface: Option<String>,
}

impl<P: WifiPlatform> WifiStaController<P> {
    pub fn new(platform: P) -> Self {
        Self {
            platform,
            wpa_conf_path: PathBuf::from(DEFAULT_WPA_CONF_PATH),
            sta_active: false,
            firewall_installed: false,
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
    /// 1. Validate profile & render hardened WPA2-AES config
    /// 2. Stop `hostapd` & `udhcpd`
    /// 3. Switch `wlan0` to `managed` mode (zero WL1285Q firmware reload!)
    /// 4. Install strict inbound DROP firewall + IPv6 RA drop (fail-closed!)
    /// 5. Write `0600` `wpa_supplicant.conf`, associate, and obtain DHCPv4 lease
    ///
    /// On ANY error after step 2, automatically runs fail-closed STA teardown & PSK cleanup.
    pub fn connect_sta(&mut self, profile: &HomeWifiProfile) -> Result<StaLease, WifiError> {
        let wpa_conf = profile.render_wpa_supplicant_conf()?;
        let iface = profile.iface.clone();
        self.active_iface = Some(iface.clone());

        self.platform.stop_ap_services(&iface)?;

        if let Err(e) = self.platform.switch_to_managed_mode(&iface) {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        // Security invariant: firewall + IPv6 RA drop MUST succeed BEFORE wpa_supplicant starts!
        if let Err(e) = self.platform.apply_sta_firewall_and_drop_ipv6_ra(&iface) {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }
        self.firewall_installed = true;

        if let Err(e) = self.platform.write_wpa_config(&self.wpa_conf_path, &wpa_conf) {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }

        if let Err(e) = self
            .platform
            .start_wpa_supplicant(&iface, &self.wpa_conf_path)
        {
            let _ = self.teardown_for_sleep();
            return Err(e);
        }
        self.sta_active = true;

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

    /// Cleanly tear down STA mode, delete temporary PSK config, remove firewall rules,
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
        if self.firewall_installed {
            if let Err(e) = self.platform.clear_sta_firewall(&iface) {
                first_err.get_or_insert(e);
            }
            self.firewall_installed = false;
        }
        if let Err(e) = self.platform.link_down(&iface) {
            first_err.get_or_insert(e);
        }

        self.sta_active = false;
        match first_err {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// Tear down STA mode and hand `wlan0` cleanly back to CarPlay AP mode (driver returned ACC ON).
    pub fn teardown_and_restore_ap(&mut self) -> Result<(), WifiError> {
        let iface = self
            .active_iface
            .clone()
            .unwrap_or_else(|| DEFAULT_WLAN_IFACE.to_string());
        self.teardown_for_sleep()?;
        self.platform.restore_ap_mode(&iface)
    }
}

// ── Real Linux WL1285Q Implementation ────────────────────────────────────────

#[cfg(target_os = "linux")]
#[derive(Debug, Default)]
pub struct LinuxWifiPlatform;

#[cfg(target_os = "linux")]
impl LinuxWifiPlatform {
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
        Self::run_cmd("ip", &["link", "set", iface, "down"]).map_err(WifiError::ModeSwitchFailed)?;
        Self::run_cmd("iw", &["dev", iface, "set", "type", "managed"])
            .map_err(WifiError::ModeSwitchFailed)?;
        Self::run_cmd("ip", &["link", "set", iface, "up"]).map_err(WifiError::ModeSwitchFailed)?;
        Ok(())
    }

    fn apply_sta_firewall_and_drop_ipv6_ra(&mut self, iface: &str) -> Result<(), WifiError> {
        // 1. Drop IPv6 Router Advertisements & disable IPv6 on STA interface (if IPv6 enabled in kernel).
        let accept_ra = format!("/proc/sys/net/ipv6/conf/{iface}/accept_ra");
        let disable_v6 = format!("/proc/sys/net/ipv6/conf/{iface}/disable_ipv6");
        if Path::new(&accept_ra).exists() {
            std::fs::write(&accept_ra, "0\n")
                .map_err(|e| WifiError::FirewallFailed(format!("{accept_ra}: {e}")))?;
        }
        if Path::new(&disable_v6).exists() {
            std::fs::write(&disable_v6, "1\n")
                .map_err(|e| WifiError::FirewallFailed(format!("{disable_v6}: {e}")))?;
        }

        // 2. Install strict inbound DROP chain on `iface` via iptables (allow only ESTABLISHED,RELATED + DHCPv4 UDP 68).
        let chain = "GREENLIGHT_STA_IN";
        let _ = Self::run_cmd("iptables", &["-N", chain]);
        Self::run_cmd("iptables", &["-F", chain]).map_err(WifiError::FirewallFailed)?;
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
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd(
            "iptables",
            &["-A", chain, "-p", "udp", "--dport", "68", "-j", "ACCEPT"],
        )
        .map_err(WifiError::FirewallFailed)?;
        Self::run_cmd("iptables", &["-A", chain, "-j", "DROP"])
            .map_err(WifiError::FirewallFailed)?;

        let _ = Self::run_cmd("iptables", &["-D", "INPUT", "-i", iface, "-j", chain]);
        Self::run_cmd("iptables", &["-I", "INPUT", "1", "-i", iface, "-j", chain])
            .map_err(WifiError::FirewallFailed)?;
        Ok(())
    }

    fn write_wpa_config(&mut self, path: &Path, content: &str) -> Result<(), WifiError> {
        use std::io::Write;
        use std::os::unix::fs::OpenOptionsExt;

        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .mode(0o600)
            .open(path)
            .map_err(|e| WifiError::WpaConfigFailed(format!("{}: {e}", path.display())))?;
        f.write_all(content.as_bytes())
            .map_err(|e| WifiError::WpaConfigFailed(e.to_string()))?;
        Ok(())
    }

    fn start_wpa_supplicant(&mut self, iface: &str, conf_path: &Path) -> Result<(), WifiError> {
        let conf = conf_path.to_string_lossy();
        Self::run_cmd("wpa_supplicant", &["-B", "-Dnl80211", "-i", iface, "-c", &conf])
            .map_err(WifiError::WpaStartFailed)?;
        Ok(())
    }

    fn wait_sta_associated(&mut self, iface: &str, timeout: Duration) -> Result<(), WifiError> {
        let start = std::time::Instant::now();
        while start.elapsed() < timeout {
            if let Ok(out) = Self::run_cmd("iw", &["dev", iface, "link"])
                && out.contains("Connected to")
            {
                return Ok(());
            }
            std::thread::sleep(Duration::from_millis(200));
        }
        Err(WifiError::AssociationTimeout(format!(
            "timed out waiting for {iface} association after {} ms",
            timeout.as_millis()
        )))
    }

    fn acquire_dhcp_v4(&mut self, iface: &str, timeout: Duration) -> Result<StaLease, WifiError> {
        let tries = (timeout.as_secs() / 2).clamp(2, 10).to_string();
        Self::run_cmd("udhcpc", &["-i", iface, "-n", "-q", "-t", &tries, "-T", "2"])
            .map_err(WifiError::DhcpFailed)?;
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
        let _ = Self::run_cmd("killall", &["udhcpc"]);
        let _ = Self::run_cmd("killall", &["wpa_supplicant"]);
        let _ = Self::run_cmd("ip", &["addr", "flush", "dev", iface]);
        Ok(())
    }

    fn remove_wpa_config(&mut self, path: &Path) -> Result<(), WifiError> {
        match std::fs::remove_file(path) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(WifiError::TeardownFailed(format!("{}: {e}", path.display()))),
        }
    }

    fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), WifiError> {
        let chain = "GREENLIGHT_STA_IN";
        let _ = Self::run_cmd("iptables", &["-D", "INPUT", "-i", iface, "-j", chain]);
        let _ = Self::run_cmd("iptables", &["-F", chain]);
        let _ = Self::run_cmd("iptables", &["-X", chain]);
        Ok(())
    }

    fn link_down(&mut self, iface: &str) -> Result<(), WifiError> {
        let _ = Self::run_cmd("ip", &["link", "set", iface, "down"]);
        Ok(())
    }

    fn restore_ap_mode(&mut self, iface: &str) -> Result<(), WifiError> {
        let _ = Self::run_cmd("iw", &["dev", iface, "set", "type", "__ap"]);
        Ok(())
    }
}

// ── Deterministic Mock for Unit & Integration Tests ──────────────────────────

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WifiOp {
    StopApServices(String),
    SwitchToManaged(String),
    ApplyFirewallAndDropIpv6Ra(String),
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
    pub fail_assoc: Option<String>,
    pub fail_dhcp: Option<String>,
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
        Ok(())
    }
}
