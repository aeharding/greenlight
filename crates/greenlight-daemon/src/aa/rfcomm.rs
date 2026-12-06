//! Adapter #2 (`docs/wireless-android-auto.md` §7): BlueZ RFCOMM SDP Listener (`WPP_RFCOMM_UUID`)
//! & Bluetooth A2DP-Block / HFP-Keepalive Coexistence Adapter.
//!
//! Binds a Linux `AF_BLUETOOTH` / `BTPROTO_RFCOMM` listener (zero `libbluetooth` C dependency),
//! registers the Android Auto WPP SDP UUID (`4de17a00-52cb-11e6-bdf4-0800200c9a66`), drives
//! `greenlight_aa::WppBootstrapSession`, and applies `WppAction::ConfigureBtCoex` without
//! tearing down Bluetooth HFP (eSCO) voice calls or leaking WPA2 passphrases into logs.

use crate::pairing::{LEGACY_FORBIDDEN_WPA2_PASSPHRASE, RUNTIME_WPA2_PASSPHRASE_PATH, is_valid_bt_mac};
use greenlight_aa::{
    WPP_RFCOMM_UUID, WifiApConfig, WppAction, WppBootstrapSession, wpp::MAX_WPP_RX_BUF,
};
use std::ffi::CString;
use std::fs::File;
use std::io::{self, Read, Write};
use std::os::unix::ffi::OsStrExt;
use std::os::unix::io::FromRawFd;
use std::path::Path;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// Default RFCOMM channel advertised for Android Auto WPP bootstrap (`1..=30`).
pub const DEFAULT_RFCOMM_CHANNEL: u8 = 8;
/// Runtime file published by `/init` containing the active Wi-Fi AP SSID.
pub const RUNTIME_SSID_PATH: &str = "/tmp/greenlight-ssid";
/// Sysfs file containing the `wlan0` BSSID MAC address.
pub const WLAN0_MAC_PATH: &str = "/sys/class/net/wlan0/address";
/// Hard wall-clock deadline for one RFCOMM WPP bootstrap session.
pub const WPP_HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(10);
/// Maximum cumulative bytes accepted from a single RFCOMM WPP client (anti-DoS cap).
pub const MAX_WPP_SESSION_RX_BYTES: usize = MAX_WPP_RX_BUF * 4;
/// Maximum byte length allowed for single-line runtime AP config files (SSID/PSK/MAC).
const MAX_AP_CONFIG_FILE_BYTES: usize = 128;

/// Bluetooth A2DP Audio Source / Sink UUIDs selectively blocked during Wireless AA so Android
/// routes media over Wi-Fi AAP while preserving HFP (eSCO) phone calls.
pub const BT_UUID_A2DP_SOURCE: &str = "0000110a-0000-1000-8000-00805f9b34fb";
pub const BT_UUID_A2DP_SINK: &str = "0000110b-0000-1000-8000-00805f9b34fb";

/// Read a single-line runtime file via `O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`,
/// verifying `S_IFREG` and `<= MAX_AP_CONFIG_FILE_BYTES`.
fn read_trimmed_file_secure(path: &Path) -> Result<String, String> {
    let cpath = CString::new(path.as_os_str().as_bytes())
        .map_err(|_| format!("path contains NUL: {}", path.display()))?;
    let fd = unsafe {
        libc::open(
            cpath.as_ptr(),
            libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        return Err(format!(
            "cannot open '{}': {}",
            path.display(),
            io::Error::last_os_error()
        ));
    }
    let file = unsafe { File::from_raw_fd(fd) };
    let mut st: libc::stat = unsafe { std::mem::zeroed() };
    if unsafe { libc::fstat(fd, &mut st) } != 0 {
        return Err(format!(
            "fstat '{}' failed: {}",
            path.display(),
            io::Error::last_os_error()
        ));
    }
    if (st.st_mode & libc::S_IFMT) != libc::S_IFREG {
        return Err(format!("'{}' is not a regular file", path.display()));
    }
    let mut bytes = Vec::with_capacity(64);
    file.take((MAX_AP_CONFIG_FILE_BYTES as u64) + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| format!("reading '{}' failed: {e}", path.display()))?;
    if bytes.len() > MAX_AP_CONFIG_FILE_BYTES {
        crate::aa::tls::zeroize_bytes(&mut bytes);
        return Err(format!(
            "'{}' exceeds {MAX_AP_CONFIG_FILE_BYTES} B limit",
            path.display()
        ));
    }
    let text = String::from_utf8(bytes)
        .map_err(|_| format!("'{}' is not valid UTF-8", path.display()))?;
    Ok(text.trim().to_string())
}

/// Load live Mazda Gen-1 AP credentials from runtime files (never falling back to any
/// hardcoded passphrase and explicitly rejecting the legacy `"greenlight2026"` string).
pub fn load_runtime_wifi_ap_config(
    ip_address: &str,
    port: u16,
    ssid_path: &Path,
    psk_path: &Path,
    bssid_path: &Path,
) -> Result<WifiApConfig, String> {
    let ssid = read_trimmed_file_secure(ssid_path)?;
    let bssid = read_trimmed_file_secure(bssid_path)?.to_ascii_uppercase();
    let passphrase = read_trimmed_file_secure(psk_path)?;
    if passphrase == LEGACY_FORBIDDEN_WPA2_PASSPHRASE {
        return Err("refusing to advertise legacy forbidden WPA2 passphrase".into());
    }
    let mut cfg = WifiApConfig::mazda_default(ssid, passphrase, bssid);
    cfg.ip_address = ip_address.to_string();
    cfg.port = port;
    cfg.validate().map_err(|e| e.to_string())?;
    Ok(cfg)
}

/// Load default CMU runtime AP credentials (`/tmp/greenlight-ssid`, `/run/greenlight/wifi-psk`,
/// `/sys/class/net/wlan0/address`).
pub fn load_default_cmu_wifi_ap_config(ip_address: &str, port: u16) -> Result<WifiApConfig, String> {
    load_runtime_wifi_ap_config(
        ip_address,
        port,
        Path::new(RUNTIME_SSID_PATH),
        Path::new(RUNTIME_WPA2_PASSPHRASE_PATH),
        Path::new(WLAN0_MAC_PATH),
    )
}

/// Pluggable Bluetooth SDP & A2DP/HFP coexistence executor (enables deterministic unit tests
/// alongside real BlueZ execution on Linux CMUs).
pub trait BtCoexExecutor: Send + Sync {
    /// Advertise the Wireless Android Auto WPP SDP record (`WPP_RFCOMM_UUID`) on `channel`.
    fn register_wpp_sdp(&self, channel: u8) -> Result<(), String>;

    /// Apply `WppAction::ConfigureBtCoex` directives for an incoming RFCOMM peer.
    ///
    /// MUST preserve Bluetooth HFP (eSCO) for calls when `keep_hfp_alive == true` and observe
    /// `shutdown` promptly between external CLI calls.
    fn configure_bt_coex(
        &self,
        peer_mac: Option<&str>,
        block_a2dp_avdtp: bool,
        keep_hfp_alive: bool,
        shutdown: &AtomicBool,
    ) -> Result<(), String>;
}

/// Run an external BlueZ CLI tool with a strict wall-clock timeout and shutdown cancellation
/// (kills & reaps on timeout or shutdown so a wedged `bluetoothd` never hangs `gl-aa-rfcomm`
/// or `AaRuntime::drop` or leaks zombie child processes).
fn run_cmd_bounded(
    bin: &Path,
    args: &[&str],
    timeout: Duration,
    shutdown: &AtomicBool,
) -> Result<bool, String> {
    if shutdown.load(Ordering::Acquire) {
        return Ok(false);
    }
    let mut child = Command::new(bin)
        .args(args)
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .spawn()
        .map_err(|e| format!("spawning {} failed: {e}", bin.display()))?;
    let started = Instant::now();
    loop {
        match child.try_wait() {
            Ok(Some(status)) => return Ok(status.success()),
            Ok(None) => {
                if shutdown.load(Ordering::Acquire) {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Ok(false);
                }
                if started.elapsed() >= timeout {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(format!("{} timed out after {} ms", bin.display(), timeout.as_millis()));
                }
                std::thread::sleep(Duration::from_millis(20));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("waiting on {} failed: {e}", bin.display()));
            }
        }
    }
}

/// Production BlueZ coexistence executor (`sdptool` + profile-scoped `bluetoothctl` commands,
/// zero shell interpolation, strict Bluetooth MAC validation, bounded command timeouts).
#[derive(Debug, Default)]
pub struct LinuxBluezCoexExecutor;

impl BtCoexExecutor for LinuxBluezCoexExecutor {
    fn register_wpp_sdp(&self, channel: u8) -> Result<(), String> {
        if !(1..=30).contains(&channel) {
            return Err(format!("invalid RFCOMM channel {channel} (expected 1..=30)"));
        }
        let sdptool = Path::new("/usr/bin/sdptool");
        if !sdptool.is_file() {
            // BlueZ 5 without `--compat` registers RFCOMM profiles via D-Bus or external service.
            println!(
                "GREENLIGHT_AA_SDP_NOTE: /usr/bin/sdptool absent; RFCOMM ch={channel} uuid={WPP_RFCOMM_UUID}"
            );
            return Ok(());
        }
        let ch_arg = format!("--channel={channel}");
        let uuid_arg = format!("--uuid={WPP_RFCOMM_UUID}");
        let no_cancel = AtomicBool::new(false);
        if run_cmd_bounded(
            sdptool,
            &["add", &ch_arg, &uuid_arg, "SP"],
            Duration::from_secs(2),
            &no_cancel,
        )? {
            println!("GREENLIGHT_AA_SDP_REGISTERED: ch={channel} uuid={WPP_RFCOMM_UUID}");
            Ok(())
        } else {
            Err("sdptool add returned non-zero status".into())
        }
    }

    fn configure_bt_coex(
        &self,
        peer_mac: Option<&str>,
        block_a2dp_avdtp: bool,
        keep_hfp_alive: bool,
        shutdown: &AtomicBool,
    ) -> Result<(), String> {
        if let Some(mac) = peer_mac
            && !is_valid_bt_mac(mac)
        {
            return Err(format!("rejected invalid Bluetooth peer MAC '{mac}'"));
        }
        println!(
            "GREENLIGHT_AA_BT_COEX: peer={} block_a2dp_avdtp={block_a2dp_avdtp} keep_hfp_alive={keep_hfp_alive}",
            peer_mac.unwrap_or("unknown")
        );
        if !block_a2dp_avdtp || shutdown.load(Ordering::Acquire) {
            return Ok(());
        }
        let Some(mac) = peer_mac else {
            return Ok(());
        };
        let btctl = Path::new("/usr/bin/bluetoothctl");
        if !btctl.is_file() {
            return Ok(());
        }
        // Selectively disconnect ONLY A2DP Audio Source/Sink UUIDs so HFP (eSCO) stays untouched!
        // Never issue a blanket `bluetoothctl disconnect <mac>` when `keep_hfp_alive == true`.
        // Re-check `shutdown` before each call so `AaRuntime::drop` stays fast if `bluetoothd` stalls.
        for uuid in [BT_UUID_A2DP_SOURCE, BT_UUID_A2DP_SINK] {
            if shutdown.load(Ordering::Acquire) {
                break;
            }
            let _ = run_cmd_bounded(
                btctl,
                &["disconnect", mac, uuid],
                Duration::from_secs(1),
                shutdown,
            );
        }
        Ok(())
    }
}

/// Summary of one completed or terminated WPP RFCOMM bootstrap exchange.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WppBootstrapOutcome {
    pub peer_mac: Option<String>,
    pub coex_applied: bool,
    pub connect_status: Option<i32>,
    pub rx_bytes: usize,
    pub tx_bytes: usize,
}

/// Format a 6-byte BlueZ little-endian `bdaddr_t` into uppercase `AA:BB:CC:DD:EE:FF`.
pub fn format_bt_bdaddr_le(bdaddr: [u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        bdaddr[5], bdaddr[4], bdaddr[3], bdaddr[2], bdaddr[1], bdaddr[0]
    )
}

/// Drive a single Wireless Android Auto RFCOMM WPP bootstrap stream to completion.
///
/// Works over any `Read + Write` stream (Linux `AF_BLUETOOTH` RFCOMM socket or Unix/TCP
/// loopback stream in tests), enforces `timeout` and `MAX_WPP_SESSION_RX_BYTES`, applies
/// `ConfigureBtCoex` immediately on connect, and never logs the WPA2 passphrase.
pub fn drive_wpp_stream<S: Read + Write>(
    stream: &mut S,
    ap_config: WifiApConfig,
    peer_mac: Option<String>,
    coex: &dyn BtCoexExecutor,
    timeout: Duration,
    shutdown: &AtomicBool,
) -> Result<WppBootstrapOutcome, String> {
    if let Some(ref mac) = peer_mac
        && !is_valid_bt_mac(mac)
    {
        return Err(format!("invalid RFCOMM peer MAC '{mac}'"));
    }

    let mut session = WppBootstrapSession::new(ap_config, true);
    let mut outcome = WppBootstrapOutcome {
        peer_mac: peer_mac.clone(),
        coex_applied: false,
        connect_status: None,
        rx_bytes: 0,
        tx_bytes: 0,
    };

    let apply_actions =
        |actions: Vec<WppAction>, stream: &mut S, outcome: &mut WppBootstrapOutcome| -> Result<bool, String> {
            for act in actions {
                match act {
                    WppAction::ConfigureBtCoex {
                        block_a2dp_avdtp,
                        keep_hfp_alive,
                    } => {
                        coex.configure_bt_coex(
                            outcome.peer_mac.as_deref(),
                            block_a2dp_avdtp,
                            keep_hfp_alive,
                            shutdown,
                        )?;
                        outcome.coex_applied = true;
                    }
                    WppAction::SendRfcomm(bytes) => {
                        stream
                            .write_all(&bytes)
                            .map_err(|e| format!("RFCOMM write failed: {e}"))?;
                        stream
                            .flush()
                            .map_err(|e| format!("RFCOMM flush failed: {e}"))?;
                        outcome.tx_bytes = outcome.tx_bytes.saturating_add(bytes.len());
                    }
                    WppAction::AwaitingTcpConnection { .. } => {}
                    WppAction::PeerConnectStatus(status) => {
                        outcome.connect_status = Some(status);
                        return Ok(true);
                    }
                }
            }
            Ok(false)
        };

    let init_actions = session
        .on_rfcomm_connected()
        .map_err(|e| format!("WPP init error: {e}"))?;
    if apply_actions(init_actions, stream, &mut outcome)? {
        return Ok(outcome);
    }

    let started = Instant::now();
    let mut buf = [0u8; 512];
    while !shutdown.load(Ordering::Acquire) {
        if started.elapsed() >= timeout {
            return Err("WPP RFCOMM bootstrap timed out".into());
        }
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                outcome.rx_bytes = outcome.rx_bytes.saturating_add(n);
                if outcome.rx_bytes > MAX_WPP_SESSION_RX_BYTES {
                    return Err(format!(
                        "WPP RFCOMM session exceeded {MAX_WPP_SESSION_RX_BYTES} B RX cap"
                    ));
                }
                let actions = session
                    .feed_rfcomm(&buf[..n])
                    .map_err(|e| format!("WPP protocol error: {e}"))?;
                if apply_actions(actions, stream, &mut outcome)? {
                    return Ok(outcome);
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => return Err(format!("RFCOMM read error: {e}")),
        }
    }

    Ok(outcome)
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::*;
    use std::os::unix::io::{AsRawFd, OwnedFd};
    use std::sync::Arc;
    use std::thread::{self, JoinHandle};

    const AF_BLUETOOTH: libc::c_int = 31;
    const BTPROTO_RFCOMM: libc::c_int = 3;

    #[repr(C)]
    struct SockAddrRc {
        rc_family: libc::sa_family_t,
        rc_bdaddr: [u8; 6],
        rc_channel: u8,
    }

    /// Non-blocking Linux `AF_BLUETOOTH` / `BTPROTO_RFCOMM` listener (zero `libbluetooth` dep).
    pub struct RfcommListener {
        fd: OwnedFd,
        channel: u8,
    }

    impl RfcommListener {
        pub fn bind(channel: u8) -> io::Result<Self> {
            if !(1..=30).contains(&channel) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("RFCOMM channel {channel} out of range 1..=30"),
                ));
            }
            let raw = unsafe {
                libc::socket(
                    AF_BLUETOOTH,
                    libc::SOCK_STREAM | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                    BTPROTO_RFCOMM,
                )
            };
            if raw < 0 {
                return Err(io::Error::last_os_error());
            }
            let fd = unsafe { OwnedFd::from_raw_fd(raw) };
            let addr = SockAddrRc {
                rc_family: AF_BLUETOOTH as libc::sa_family_t,
                rc_bdaddr: [0u8; 6], // BDADDR_ANY
                rc_channel: channel,
            };
            let rc = unsafe {
                libc::bind(
                    fd.as_raw_fd(),
                    &addr as *const SockAddrRc as *const libc::sockaddr,
                    std::mem::size_of::<SockAddrRc>() as libc::socklen_t,
                )
            };
            if rc != 0 {
                return Err(io::Error::last_os_error());
            }
            if unsafe { libc::listen(fd.as_raw_fd(), 4) } != 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(Self { fd, channel })
        }

        pub fn channel(&self) -> u8 {
            self.channel
        }

        /// Wait up to `timeout_ms` for a connecting RFCOMM client and accept it.
        pub fn accept_timeout(&self, timeout_ms: i32) -> io::Result<Option<(File, String)>> {
            let mut pfd = libc::pollfd {
                fd: self.fd.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            let pr = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if pr <= 0 || (pfd.revents & libc::POLLIN) == 0 {
                return Ok(None);
            }
            let mut peer: SockAddrRc = unsafe { std::mem::zeroed() };
            let mut peer_len = std::mem::size_of::<SockAddrRc>() as libc::socklen_t;
            let client_raw = unsafe {
                libc::accept4(
                    self.fd.as_raw_fd(),
                    &mut peer as *mut SockAddrRc as *mut libc::sockaddr,
                    &mut peer_len,
                    libc::SOCK_CLOEXEC,
                )
            };
            if client_raw < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::WouldBlock
                    || err.kind() == io::ErrorKind::Interrupted
                {
                    return Ok(None);
                }
                return Err(err);
            }
            // Apply 250 ms RCV/SND timeouts so `drive_wpp_stream` checks shutdown & handshake timeout cleanly.
            let tv = libc::timeval {
                tv_sec: 0,
                tv_usec: 250_000,
            };
            unsafe {
                let _ = libc::setsockopt(
                    client_raw,
                    libc::SOL_SOCKET,
                    libc::SO_RCVTIMEO,
                    &tv as *const libc::timeval as *const libc::c_void,
                    std::mem::size_of::<libc::timeval>() as libc::socklen_t,
                );
                let _ = libc::setsockopt(
                    client_raw,
                    libc::SOL_SOCKET,
                    libc::SO_SNDTIMEO,
                    &tv as *const libc::timeval as *const libc::c_void,
                    std::mem::size_of::<libc::timeval>() as libc::socklen_t,
                );
            }
            let mac = format_bt_bdaddr_le(peer.rc_bdaddr);
            let file = unsafe { File::from_raw_fd(client_raw) };
            Ok(Some((file, mac)))
        }
    }

    /// Spawn the dedicated `gl-aa-rfcomm` background thread serving Wireless AA WPP bootstrap.
    pub fn spawn_rfcomm_worker(
        channel: u8,
        ap_provider: Arc<dyn Fn() -> Result<WifiApConfig, String> + Send + Sync>,
        coex: Arc<dyn BtCoexExecutor>,
        shutdown: Arc<AtomicBool>,
    ) -> io::Result<JoinHandle<()>> {
        let listener = RfcommListener::bind(channel)?;
        if let Err(e) = coex.register_wpp_sdp(channel) {
            eprintln!("GREENLIGHT_AA_SDP_WARN: {e}");
        }
        println!(
            "GREENLIGHT_AA_RFCOMM_READY: ch={} uuid={WPP_RFCOMM_UUID}",
            listener.channel()
        );
        thread::Builder::new()
            .name("gl-aa-rfcomm".to_string())
            .spawn(move || {
                while !shutdown.load(Ordering::Acquire) {
                    match listener.accept_timeout(200) {
                        Ok(Some((mut client, mac))) => {
                            println!("GREENLIGHT_AA_RFCOMM_CONNECT: peer={mac}");
                            match ap_provider() {
                                Ok(ap_cfg) => {
                                    match drive_wpp_stream(
                                        &mut client,
                                        ap_cfg,
                                        Some(mac.clone()),
                                        coex.as_ref(),
                                        WPP_HANDSHAKE_TIMEOUT,
                                        &shutdown,
                                    ) {
                                        Ok(out) => println!(
                                            "GREENLIGHT_AA_WPP_DONE: peer={mac} status={:?} coex={} rx={} tx={}",
                                            out.connect_status, out.coex_applied, out.rx_bytes, out.tx_bytes
                                        ),
                                        Err(e) => eprintln!("GREENLIGHT_AA_WPP_ERR: peer={mac} {e}"),
                                    }
                                }
                                Err(e) => eprintln!("GREENLIGHT_AA_AP_CONFIG_ERR: {e}"),
                            }
                        }
                        Ok(None) => {}
                        Err(e) => {
                            eprintln!("GREENLIGHT_AA_RFCOMM_ACCEPT_ERR: {e}");
                            thread::sleep(Duration::from_millis(250));
                        }
                    }
                }
            })
    }
}
