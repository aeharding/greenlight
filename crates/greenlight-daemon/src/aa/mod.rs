//! Wireless Android Auto (`crates/greenlight-aa`, Issue `#15`) OS Glue Adapters & Opt-In Runtime.
//!
//! Wires all four thin OS adapters documented in `docs/wireless-android-auto.md` §7 into
//! `greenlight-daemon` while remaining strictly opt-in (`--aa-enable` or `GREENLIGHT_AA_ENABLE=1`)
//! so the v1.0 Wireless CarPlay + Kodo Obsidian path is 100% untouched unless enabled:
//!
//! 1. [`tls::OpenSslBioCipher`]: Dynamic OpenSSL 3.x `BIO_s_mem()` TLS 1.2 `AapCipher` (zero new crates).
//! 2. [`rfcomm`]: Linux `AF_BLUETOOTH` / `BTPROTO_RFCOMM` WPP bootstrap listener (`WPP_RFCOMM_UUID`)
//!    and BlueZ A2DP-block / HFP-keepalive coexistence executor.
//! 3. [`transport`]: Non-blocking TCP `:5277` event loop with `TCP_NODELAY`/`SO_RCVBUF`/`TCP_QUICKACK`,
//!    pre-TLS `>= 2020-01-01` wall-clock gate, [`transport::VpuStreamVideoSink`] (`/run/greenlight/vpu-stream.sock`),
//!    and bounded [`transport::AlsaAaAudioSink`].
//! 4. [`bridge::ProjectionCoordinator`]: `ProjectionSwitcher` orchestrating warm CarPlay ↔ Android Auto
//!    `< 50 ms` swaps with unconditional `0 ms` FMVSS 111 Backup Camera preemption.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

pub mod bridge;
pub mod rfcomm;
pub mod tls;
pub mod transport;

use bridge::ProjectionCoordinator;
use greenlight_aa::{AAP_TCP_PORT, DisplayDensity, HeadUnitProfile};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpListener};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use tls::{OpenSslBioCipher, TlsRole};
use transport::{
    AaWorkerShared, AlsaAaAudioSink, DEFAULT_VPU_STREAM_SOCK, VpuStreamVideoSink,
    run_aa_tcp_server, system_wall_clock_fn,
};

/// Default Head-Unit certificate path supplied outside git for AAP in-band TLS.
pub const DEFAULT_AA_CERT_PATH: &str = "/var/lib/greenlight/aa/hu-cert.pem";
/// Default Head-Unit private key path supplied outside git for AAP in-band TLS.
pub const DEFAULT_AA_KEY_PATH: &str = "/var/lib/greenlight/aa/hu-key.pem";
/// Default ALSA playback device for Android Auto audio streams.
pub const DEFAULT_AA_ALSA_DEVICE: &str = "plughw:0,0";

/// Configuration for the opt-in Wireless Android Auto daemon runtime.
#[derive(Debug, Clone)]
pub struct AaRuntimeConfig {
    pub enabled: bool,
    pub tcp_bind: SocketAddr,
    pub cert_path: PathBuf,
    pub key_path: PathBuf,
    pub vpu_stream_sock: PathBuf,
    pub alsa_device: String,
    pub rfcomm_channel: u8,
    pub enable_rfcomm: bool,
    pub density: DisplayDensity,
}

impl Default for AaRuntimeConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            tcp_bind: SocketAddr::V4(SocketAddrV4::new(
                Ipv4Addr::new(192, 168, 100, 1),
                AAP_TCP_PORT,
            )),
            cert_path: PathBuf::from(DEFAULT_AA_CERT_PATH),
            key_path: PathBuf::from(DEFAULT_AA_KEY_PATH),
            vpu_stream_sock: PathBuf::from(DEFAULT_VPU_STREAM_SOCK),
            alsa_device: DEFAULT_AA_ALSA_DEVICE.to_string(),
            rfcomm_channel: rfcomm::DEFAULT_RFCOMM_CHANNEL,
            enable_rfcomm: true,
            density: DisplayDensity::CoolwalkSidebar120,
        }
    }
}

impl AaRuntimeConfig {
    /// Parse opt-in Wireless Android Auto settings from CLI arguments and environment variables.
    ///
    /// Strictly disabled (`enabled == false`) unless `--aa-enable` or `GREENLIGHT_AA_ENABLE=1`
    /// is explicitly provided.
    pub fn from_env_and_args(args: &[String]) -> Self {
        let mut cfg = Self::default();
        let env_enabled = std::env::var("GREENLIGHT_AA_ENABLE")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        cfg.enabled = env_enabled || args.iter().any(|a| a == "--aa-enable");

        if let Ok(bind_str) = std::env::var("GREENLIGHT_AA_TCP_BIND")
            && let Ok(addr) = bind_str.parse::<SocketAddr>()
        {
            cfg.tcp_bind = addr;
        }
        if let Some(pos) = args.iter().position(|a| a == "--aa-tcp-bind")
            && let Some(val) = args.get(pos + 1)
            && let Ok(addr) = val.parse::<SocketAddr>()
        {
            cfg.tcp_bind = addr;
        }

        if let Ok(p) = std::env::var("GREENLIGHT_AA_CERT")
            && !p.is_empty()
        {
            cfg.cert_path = PathBuf::from(p);
        }
        if let Some(pos) = args.iter().position(|a| a == "--aa-cert")
            && let Some(val) = args.get(pos + 1)
        {
            cfg.cert_path = PathBuf::from(val);
        }

        if let Ok(p) = std::env::var("GREENLIGHT_AA_KEY")
            && !p.is_empty()
        {
            cfg.key_path = PathBuf::from(p);
        }
        if let Some(pos) = args.iter().position(|a| a == "--aa-key")
            && let Some(val) = args.get(pos + 1)
        {
            cfg.key_path = PathBuf::from(val);
        }

        if let Ok(p) = std::env::var("GL_VPU_STREAM_SOCK")
            && !p.is_empty()
        {
            cfg.vpu_stream_sock = PathBuf::from(p);
        }
        if let Ok(dev) = std::env::var("GREENLIGHT_AA_ALSA_DEV")
            && transport::is_valid_alsa_device(&dev)
        {
            cfg.alsa_device = dev;
        }
        if let Ok(ch_str) = std::env::var("GREENLIGHT_AA_RFCOMM_CHANNEL")
            && let Ok(ch) = ch_str.parse::<u8>()
            && (1..=30).contains(&ch)
        {
            cfg.rfcomm_channel = ch;
        }
        if std::env::var("GREENLIGHT_AA_DISABLE_RFCOMM")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false)
            || args.iter().any(|a| a == "--aa-no-rfcomm")
        {
            cfg.enable_rfcomm = false;
        }
        if let Ok(dpi) = std::env::var("GREENLIGHT_AA_DPI") {
            cfg.density = match dpi.trim() {
                "160" => DisplayDensity::Stock160,
                "110" => DisplayDensity::CoolwalkCompact110,
                _ => DisplayDensity::CoolwalkSidebar120,
            };
        }
        cfg
    }
}

/// Live opt-in Wireless Android Auto runtime managing background RFCOMM + TCP workers and
/// exposing a non-blocking `ProjectionCoordinator` to the 60 Hz compositor supervisor.
pub struct AaRuntime {
    shutdown: Arc<AtomicBool>,
    coordinator: ProjectionCoordinator,
    tcp_worker: Option<JoinHandle<()>>,
    rfcomm_worker: Option<JoinHandle<()>>,
}

impl AaRuntime {
    /// Start the production Wireless Android Auto runtime (OpenSSL 3.x TLS + TCP `:5277` +
    /// `/run/greenlight/vpu-stream.sock` + ALSA + optional Linux BlueZ RFCOMM WPP listener).
    pub fn start(cfg: &AaRuntimeConfig) -> Result<Self, String> {
        let cipher = OpenSslBioCipher::from_pem_files(
            TlsRole::Client,
            &cfg.cert_path,
            &cfg.key_path,
        )
        .map_err(|e| format!("AA TLS init failed: {e}"))?;

        let listener = TcpListener::bind(cfg.tcp_bind)
            .map_err(|e| format!("AA TCP bind {} failed: {e}", cfg.tcp_bind))?;
        let tcp_addr = listener
            .local_addr()
            .map_err(|e| format!("AA TCP local_addr failed: {e}"))?;

        let shutdown = Arc::new(AtomicBool::new(false));
        let shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
        let coordinator = ProjectionCoordinator::new(Arc::clone(&shared));

        let mut profile = HeadUnitProfile::mazda_gen1();
        profile.density = cfg.density;

        let video_sink = VpuStreamVideoSink::new(&cfg.vpu_stream_sock);
        let audio_sink = AlsaAaAudioSink::new(&cfg.alsa_device);
        let clock_fn = system_wall_clock_fn();

        let shared_bg = Arc::clone(&shared);
        let tcp_worker = thread::Builder::new()
            .name("gl-aa-tcp".to_string())
            .spawn(move || {
                if let Err(e) = run_aa_tcp_server(
                    listener,
                    profile,
                    cipher,
                    video_sink,
                    audio_sink,
                    clock_fn,
                    shared_bg,
                ) {
                    eprintln!("GREENLIGHT_AA_TCP_LOOP_ERR: {e}");
                }
            })
            .map_err(|e| format!("spawning gl-aa-tcp failed: {e}"))?;

        #[cfg(target_os = "linux")]
        let rfcomm_worker = if cfg.enable_rfcomm {
            let ip_str = tcp_addr.ip().to_string();
            let port = tcp_addr.port();
            let ap_provider = Arc::new(move || rfcomm::load_default_cmu_wifi_ap_config(&ip_str, port));
            let coex = Arc::new(rfcomm::LinuxBluezCoexExecutor);
            match rfcomm::linux::spawn_rfcomm_worker(
                cfg.rfcomm_channel,
                ap_provider,
                coex,
                Arc::clone(&shutdown),
            ) {
                Ok(h) => Some(h),
                Err(e) => {
                    eprintln!("GREENLIGHT_AA_RFCOMM_WARN: continuing TCP-only ({e})");
                    None
                }
            }
        } else {
            None
        };

        #[cfg(not(target_os = "linux"))]
        let rfcomm_worker = None;

        println!(
            "GREENLIGHT_AA_RUNTIME_READY: tcp={tcp_addr} vpu_sock={} rfcomm={}",
            cfg.vpu_stream_sock.display(),
            rfcomm_worker.is_some()
        );

        Ok(Self {
            shutdown,
            coordinator,
            tcp_worker: Some(tcp_worker),
            rfcomm_worker,
        })
    }

    pub fn coordinator(&self) -> &ProjectionCoordinator {
        &self.coordinator
    }

    pub fn coordinator_mut(&mut self) -> &mut ProjectionCoordinator {
        &mut self.coordinator
    }
}

impl Drop for AaRuntime {
    fn drop(&mut self) {
        self.coordinator.request_aa_disconnect();
        self.shutdown.store(true, Ordering::Release);
        if let Some(h) = self.rfcomm_worker.take() {
            let _ = h.join();
        }
        if let Some(h) = self.tcp_worker.take() {
            let _ = h.join();
        }
    }
}

#[cfg(test)]
mod tests;
