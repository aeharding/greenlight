//! Versioned Bidirectional NDJSON IPC for OEM Vehicle HAL Capabilities & Controls (#31 Track 3).
//!
//! Shared cleanly between `greenlightd` (non-blocking Unix server) and `glctl` (CLI client):
//! - Socket path: `/run/greenlight/vehicle-hal.sock` (`0600` in `0700` dir, overridable via
//!   `GREENLIGHT_VEHICLE_HAL_SOCK`).
//! - Wire framing: single-line UTF-8 NDJSON (`v: 1`), hard upper bound `MAX_IPC_LINE_BYTES`
//!   (`16 KiB`) to protect the 1 GiB CMU from OOM.
//! - Non-blocking server architecture: [`VehicleHalIpcServer::poll_and_serve`] NEVER blocks the
//!   60 Hz DRM/KMS compositor, 400 ms `DO_WDI` hardware watchdog, or 0 ms FMVSS 111 Reverse loop.
//! - Honest fail-closed responses: returns explicit [`VehicleHalStatus::DisabledByPolicy`] /
//!   [`VehicleHalStatus::Unsupported`] / [`VehicleHalStatus::InhibitedByReverse`] /
//!   [`VehicleHalStatus::InhibitedByTbtOwner`] / [`VehicleHalStatus::InvalidValue`] — NEVER
//!   silently reports `Ok` on a gated no-op (`AGENTS.md` §4).

use crate::system_lifecycle::SystemLifecycleSnapshot;
use greenlight_hal::{
    AudioEqParam, HalCapabilities, HudCommand, ResourceOwner, VehicleSettingKey,
    VehicleSettingValue,
};
use greenlight_hal_mazda_gen1::oem_controls::OemBusTxPolicy;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

#[cfg(unix)]
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
#[cfg(unix)]
use std::os::unix::net::{UnixListener, UnixStream};

/// Vehicle HAL IPC protocol version.
pub const VEHICLE_HAL_IPC_VERSION: u16 = 1;
/// Default Unix domain socket path for `greenlightd` <-> `glctl` Vehicle HAL IPC.
pub const DEFAULT_VEHICLE_HAL_SOCK: &str = "/run/greenlight/vehicle-hal.sock";
/// Environment variable overriding [`DEFAULT_VEHICLE_HAL_SOCK`].
pub const VEHICLE_HAL_SOCK_ENV: &str = "GREENLIGHT_VEHICLE_HAL_SOCK";
/// Hard upper bound on a single NDJSON request or response line (`16 KiB`).
pub const MAX_IPC_LINE_BYTES: usize = 16 * 1024;
/// Maximum concurrent in-flight non-blocking IPC clients on the compositor thread.
pub const MAX_IPC_CLIENTS: usize = 4;
/// Idle timeout before evicting a stalled client that never sends a newline (`2 s`).
pub const CLIENT_IDLE_TIMEOUT: Duration = Duration::from_secs(2);
/// Default client-side connect/read/write timeout for `glctl` (`500 ms`).
pub const DEFAULT_CLIENT_IO_TIMEOUT: Duration = Duration::from_millis(500);

/// Resolve the Vehicle HAL Unix socket path from `GREENLIGHT_VEHICLE_HAL_SOCK` or default.
pub fn default_socket_path() -> PathBuf {
    std::env::var(VEHICLE_HAL_SOCK_ENV)
        .ok()
        .filter(|s| !s.trim().is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(DEFAULT_VEHICLE_HAL_SOCK))
}

/// Origin of a `car.hud` turn-by-turn guidance or clear command (enforces TBT mutual exclusion).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HudGuidanceSource {
    CarPlay,
    NativeMaps,
    AndroidAuto,
    Manual,
}

/// Explicit, fail-closed outcome code for every Vehicle HAL IPC request (`AGENTS.md` §4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VehicleHalStatus {
    /// Request validated, applied, persisted (for EQ/BCM), and live VIP SPI frame queued.
    Ok,
    /// Hardware physically absent on this vehicle trim (e.g. Bose-only EQ on `StandardLine` or no ADD HUD).
    Unsupported,
    /// Control exists in HAL, but live VIP SPI bus TX is disabled by `OemBusTxPolicy` (default).
    DisabledByPolicy,
    /// FMVSS 111 safety interlock: mutation inhibited while hardware Reverse gear is engaged.
    InhibitedByReverse,
    /// Rejected because another navigation engine currently owns Turn-by-Turn HUD guidance.
    InhibitedByTbtOwner,
    /// Fail-closed vehicle safety interlock blocked a flash/kexec lifecycle transition
    /// (Reverse, NotParked, ACC OFF, Battery < 11.8 V, stale/absent VIP telemetry, or unverified backup).
    BlockedByInterlock,
    /// Value out of allowed range or Bool/Int type mismatch.
    InvalidValue,
    /// Malformed JSON, unsupported protocol version, or oversized payload.
    BadRequest,
}

impl VehicleHalStatus {
    pub const fn is_ok(self) -> bool {
        matches!(self, Self::Ok)
    }

    pub const fn as_code(self) -> &'static str {
        match self {
            Self::Ok => "OK",
            Self::Unsupported => "UNSUPPORTED",
            Self::DisabledByPolicy => "DISABLED_BY_POLICY",
            Self::InhibitedByReverse => "INHIBITED_BY_REVERSE",
            Self::InhibitedByTbtOwner => "INHIBITED_BY_TBT_OWNER",
            Self::BlockedByInterlock => "BLOCKED_BY_INTERLOCK",
            Self::InvalidValue => "INVALID_VALUE",
            Self::BadRequest => "BAD_REQUEST",
        }
    }
}

/// Kodo Rule 05 capability discovery snapshot returned by `GetCapabilities`.
///
/// Kodo v1.1 Settings dynamically renders ONLY controls present in `bose_eq_verified` /
/// `bcm_settings_verified` (or `hal.visible_audio_eq()` / `hal.visible_vehicle_settings()`) and
/// `add_hud_verified`, guaranteeing zero phantom rows across trims.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapabilitiesSnapshot {
    pub hal: HalCapabilities,
    pub bose_amp_present: bool,
    pub bose_eq_verified: Vec<AudioEqParam>,
    pub add_hud_present: bool,
    pub add_hud_verified: bool,
    pub bcm_settings_verified: Vec<VehicleSettingKey>,
    pub tx_policy: OemBusTxPolicy,
    pub reverse_active: bool,
    pub active_tbt_owner: Option<ResourceOwner>,
    pub hud_guidance_active: bool,
    pub hud_brightness_percent: u8,
    pub audio_eq_values: BTreeMap<String, i8>,
    pub vehicle_setting_values: BTreeMap<String, VehicleSettingValue>,
}

/// Request payload sent from `glctl` (or Kodo v1.1 Settings) -> `greenlightd`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum VehicleHalRequest {
    GetCapabilities,
    SetAudioEq {
        param: AudioEqParam,
        value: i8,
    },
    SetVehicleSetting {
        key: VehicleSettingKey,
        value: VehicleSettingValue,
    },
    SetHudBrightness {
        percent: u8,
    },
    SetHudGuidance {
        source: HudGuidanceSource,
        cmd: HudCommand,
    },
    ClearHud {
        source: HudGuidanceSource,
    },
    /// Query Phase 2B Zero-SD system lifecycle, storage mode, USB Key, and safety interlocks.
    GetSystemLifecycle,
    /// Initiate one-shot reboot to Stock Mazda OS (double-checked safety interlocks).
    RebootToStock,
    /// Initiate clean-room ~4 s Uninstall restoring factory Sector 0 (double-checked interlocks).
    UninstallGreenlight,
    /// Initiate Stage-0 safe signed USB Key Update/Reinstall (double-checked interlocks + Ed25519).
    UsbUpdate,
    /// Dismiss the first-boot "Remove USB drive" banner and clear the `GLC1` notice flag.
    DismissFirstBootNotice,
    /// Dismiss a `SystemTransitionState::Blocked` notice back to `Idle`.
    DismissTransitionBlocked,
}

/// Versioned request envelope (`v: 1`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VehicleHalRequestEnvelope {
    pub v: u16,
    #[serde(flatten)]
    pub req: VehicleHalRequest,
}

impl VehicleHalRequestEnvelope {
    pub fn new(req: VehicleHalRequest) -> Self {
        Self {
            v: VEHICLE_HAL_IPC_VERSION,
            req,
        }
    }

    pub fn to_ndjson_line(&self) -> Result<String, IpcError> {
        let mut s = serde_json::to_string(self)?;
        s.push('\n');
        if s.len() > MAX_IPC_LINE_BYTES {
            return Err(IpcError::MessageTooLarge {
                max: MAX_IPC_LINE_BYTES,
                actual: s.len(),
            });
        }
        Ok(s)
    }

    pub fn from_ndjson_line(line: &str) -> Result<Self, IpcError> {
        if line.len() > MAX_IPC_LINE_BYTES {
            return Err(IpcError::MessageTooLarge {
                max: MAX_IPC_LINE_BYTES,
                actual: line.len(),
            });
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return Err(IpcError::EmptyMessage);
        }
        #[derive(Deserialize)]
        struct VersionProbe {
            v: u16,
        }
        let probe: VersionProbe = serde_json::from_str(trimmed)?;
        if probe.v != VEHICLE_HAL_IPC_VERSION {
            return Err(IpcError::UnsupportedVersion {
                expected: VEHICLE_HAL_IPC_VERSION,
                actual: probe.v,
            });
        }
        Ok(serde_json::from_str(trimmed)?)
    }
}

/// Structured, fail-closed response returned from `greenlightd` -> `glctl` / Kodo.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VehicleHalResponse {
    pub v: u16,
    pub status: VehicleHalStatus,
    pub detail: String,
    #[serde(default)]
    pub vip_frames_queued: usize,
    #[serde(default)]
    pub persisted: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub capabilities: Option<CapabilitiesSnapshot>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub system_lifecycle: Option<SystemLifecycleSnapshot>,
}

impl VehicleHalResponse {
    pub fn ok(detail: impl Into<String>, vip_frames_queued: usize, persisted: bool) -> Self {
        Self {
            v: VEHICLE_HAL_IPC_VERSION,
            status: VehicleHalStatus::Ok,
            detail: detail.into(),
            vip_frames_queued,
            persisted,
            capabilities: None,
            system_lifecycle: None,
        }
    }

    pub fn ok_capabilities(caps: CapabilitiesSnapshot) -> Self {
        Self {
            v: VEHICLE_HAL_IPC_VERSION,
            status: VehicleHalStatus::Ok,
            detail: "capabilities snapshot".into(),
            vip_frames_queued: 0,
            persisted: false,
            capabilities: Some(caps),
            system_lifecycle: None,
        }
    }

    pub fn ok_system_lifecycle(
        detail: impl Into<String>,
        lifecycle: SystemLifecycleSnapshot,
    ) -> Self {
        Self {
            v: VEHICLE_HAL_IPC_VERSION,
            status: VehicleHalStatus::Ok,
            detail: detail.into(),
            vip_frames_queued: 0,
            persisted: false,
            capabilities: None,
            system_lifecycle: Some(lifecycle),
        }
    }

    pub fn blocked_system_lifecycle(
        detail: impl Into<String>,
        lifecycle: SystemLifecycleSnapshot,
    ) -> Self {
        Self {
            v: VEHICLE_HAL_IPC_VERSION,
            status: VehicleHalStatus::BlockedByInterlock,
            detail: detail.into(),
            vip_frames_queued: 0,
            persisted: false,
            capabilities: None,
            system_lifecycle: Some(lifecycle),
        }
    }

    pub fn rejected(status: VehicleHalStatus, detail: impl Into<String>) -> Self {
        Self {
            v: VEHICLE_HAL_IPC_VERSION,
            status,
            detail: detail.into(),
            vip_frames_queued: 0,
            persisted: false,
            capabilities: None,
            system_lifecycle: None,
        }
    }

    pub fn to_ndjson_line(&self) -> Result<String, IpcError> {
        let mut s = serde_json::to_string(self)?;
        s.push('\n');
        if s.len() > MAX_IPC_LINE_BYTES {
            return Err(IpcError::MessageTooLarge {
                max: MAX_IPC_LINE_BYTES,
                actual: s.len(),
            });
        }
        Ok(s)
    }

    pub fn from_ndjson_line(line: &str) -> Result<Self, IpcError> {
        if line.len() > MAX_IPC_LINE_BYTES {
            return Err(IpcError::MessageTooLarge {
                max: MAX_IPC_LINE_BYTES,
                actual: line.len(),
            });
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return Err(IpcError::EmptyMessage);
        }
        #[derive(Deserialize)]
        struct VersionProbe {
            v: u16,
        }
        let probe: VersionProbe = serde_json::from_str(trimmed)?;
        if probe.v != VEHICLE_HAL_IPC_VERSION {
            return Err(IpcError::UnsupportedVersion {
                expected: VEHICLE_HAL_IPC_VERSION,
                actual: probe.v,
            });
        }
        Ok(serde_json::from_str(trimmed)?)
    }
}

#[derive(Debug)]
pub enum IpcError {
    Io(io::Error),
    Json(serde_json::Error),
    UnsupportedVersion { expected: u16, actual: u16 },
    MessageTooLarge { max: usize, actual: usize },
    EmptyMessage,
}

impl fmt::Display for IpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "vehicle-hal IPC I/O error: {e}"),
            Self::Json(e) => write!(f, "vehicle-hal IPC JSON error: {e}"),
            Self::UnsupportedVersion { expected, actual } => {
                write!(
                    f,
                    "unsupported vehicle-hal IPC version {actual} (expected {expected})"
                )
            }
            Self::MessageTooLarge { max, actual } => {
                write!(f, "vehicle-hal IPC frame too large ({actual} > {max})")
            }
            Self::EmptyMessage => f.write_str("empty vehicle-hal IPC message"),
        }
    }
}

impl std::error::Error for IpcError {}

impl From<io::Error> for IpcError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

impl From<serde_json::Error> for IpcError {
    fn from(e: serde_json::Error) -> Self {
        Self::Json(e)
    }
}

// ── CLI Parameter Parsers (Shared by `glctl` & Tests) ────────────────────────

pub fn parse_audio_eq_param(raw: &str) -> Option<AudioEqParam> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "bass" => Some(AudioEqParam::Bass),
        "treble" => Some(AudioEqParam::Treble),
        "fade" | "fader" => Some(AudioEqParam::Fade),
        "balance" => Some(AudioEqParam::Balance),
        "speed_volume" | "speed-volume" | "asl" | "alc" => Some(AudioEqParam::SpeedVolume),
        "centerpoint" => Some(AudioEqParam::Centerpoint),
        "audiopilot" | "audio_pilot" | "audio-pilot" => Some(AudioEqParam::AudioPilot),
        _ => None,
    }
}

pub fn parse_vehicle_setting_key(raw: &str) -> Option<VehicleSettingKey> {
    let norm = raw.trim().to_ascii_lowercase().replace('-', "_");
    VehicleSettingKey::ALL
        .iter()
        .copied()
        .find(|k| k.as_str() == norm)
}

pub fn parse_vehicle_setting_value(raw: &str) -> Option<VehicleSettingValue> {
    let trimmed = raw.trim();
    if trimmed.eq_ignore_ascii_case("true") || trimmed.eq_ignore_ascii_case("on") {
        Some(VehicleSettingValue::Bool(true))
    } else if trimmed.eq_ignore_ascii_case("false") || trimmed.eq_ignore_ascii_case("off") {
        Some(VehicleSettingValue::Bool(false))
    } else {
        trimmed.parse::<i32>().ok().map(VehicleSettingValue::Int)
    }
}

// ── Non-Blocking Unix IPC Server (Zero-Stall on 60 Hz Compositor Thread) ────

#[cfg(unix)]
struct PendingClient {
    stream: UnixStream,
    read_buf: Vec<u8>,
    write_buf: Vec<u8>,
    write_off: usize,
    accepted_at: Instant,
}

#[cfg(unix)]
impl PendingClient {
    fn new(stream: UnixStream) -> Self {
        Self {
            stream,
            read_buf: Vec::with_capacity(512),
            write_buf: Vec::new(),
            write_off: 0,
            accepted_at: Instant::now(),
        }
    }
}

/// Strictly non-blocking Unix domain socket server for `greenlightd` Vehicle HAL IPC.
///
/// Never performs blocking `accept()`, `read()`, or `write()` syscalls so it cannot stall
/// 60 Hz DRM/KMS rendering, `DO_WDI` kicks, or `0 ms` FMVSS 111 Reverse preemption.
#[cfg(unix)]
pub struct VehicleHalIpcServer {
    path: PathBuf,
    listener: UnixListener,
    clients: Vec<PendingClient>,
}

#[cfg(unix)]
fn is_known_shared_system_dir(dir: &Path) -> bool {
    matches!(
        dir,
        p if p == Path::new("/")
            || p == Path::new("/tmp")
            || p == Path::new("/private/tmp")
            || p == Path::new("/var")
            || p == Path::new("/private/var")
            || p == Path::new("/var/tmp")
            || p == Path::new("/private/var/tmp")
            || p == Path::new("/run")
            || p == Path::new("/var/run")
            || p == Path::new("/private/var/run")
            || p == Path::new("/dev")
            || p == Path::new("/dev/shm")
    )
}

/// Returns `true` for shared OS directories (`/`, `/tmp`, `/var/tmp`, `/run`, `std::env::temp_dir()`,
/// or any sticky-bit directory) whose permissions must never be overwritten with `0700`.
#[cfg(unix)]
pub fn is_shared_system_dir(dir: &Path) -> bool {
    let temp_dir = std::env::temp_dir();
    if is_known_shared_system_dir(dir) || dir == temp_dir.as_path() {
        return true;
    }
    if let Ok(canon) = std::fs::canonicalize(dir) {
        if is_known_shared_system_dir(&canon) {
            return true;
        }
        if let Ok(canon_tmp) = std::fs::canonicalize(&temp_dir)
            && canon == canon_tmp
        {
            return true;
        }
    }
    if let Ok(meta) = std::fs::symlink_metadata(dir)
        && (meta.permissions().mode() & 0o1000) != 0
    {
        return true;
    }
    false
}

#[cfg(unix)]
impl VehicleHalIpcServer {
    pub fn bind(path: &Path, restrict_parent_dir: bool) -> Result<Self, IpcError> {
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            match std::fs::symlink_metadata(parent) {
                Ok(meta) => {
                    if meta.file_type().is_symlink() {
                        return Err(IpcError::Io(io::Error::new(
                            io::ErrorKind::PermissionDenied,
                            format!(
                                "refusing to bind socket inside symlink directory: {}",
                                parent.display()
                            ),
                        )));
                    }
                    if !meta.file_type().is_dir() {
                        return Err(IpcError::Io(io::Error::new(
                            io::ErrorKind::AlreadyExists,
                            format!("socket parent is not a directory: {}", parent.display()),
                        )));
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::NotFound => {
                    std::fs::create_dir_all(parent)?;
                    let meta = std::fs::symlink_metadata(parent)?;
                    if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
                        return Err(IpcError::Io(io::Error::new(
                            io::ErrorKind::PermissionDenied,
                            format!(
                                "refusing to bind socket inside non-directory/symlink parent: {}",
                                parent.display()
                            ),
                        )));
                    }
                }
                Err(e) => return Err(IpcError::Io(e)),
            }
            if restrict_parent_dir && !is_shared_system_dir(parent) {
                let _ = std::fs::set_permissions(parent, std::fs::Permissions::from_mode(0o700));
            }
        }
        match std::fs::symlink_metadata(path) {
            Ok(meta) => {
                if !meta.file_type().is_socket() {
                    return Err(IpcError::Io(io::Error::new(
                        io::ErrorKind::AlreadyExists,
                        format!("refusing to unlink non-socket path: {}", path.display()),
                    )));
                }
                std::fs::remove_file(path)?;
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(IpcError::Io(e)),
        }
        let listener = UnixListener::bind(path)?;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            path: path.to_path_buf(),
            listener,
            clients: Vec::with_capacity(MAX_IPC_CLIENTS),
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Accept up to `max_accepts` clients and progress all in-flight reads/writes without blocking.
    pub fn poll_and_serve<F>(&mut self, max_accepts: usize, mut handler: F) -> usize
    where
        F: FnMut(VehicleHalRequest) -> VehicleHalResponse,
    {
        for _ in 0..max_accepts {
            match self.listener.accept() {
                Ok((stream, _)) => {
                    if stream.set_nonblocking(true).is_err() {
                        continue;
                    }
                    if self.clients.len() >= MAX_IPC_CLIENTS {
                        self.clients.remove(0);
                    }
                    self.clients.push(PendingClient::new(stream));
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }

        let now = Instant::now();
        let mut served = 0usize;
        let mut idx = 0usize;
        while idx < self.clients.len() {
            let mut drop_client = false;
            {
                let client = &mut self.clients[idx];
                if now.saturating_duration_since(client.accepted_at) > CLIENT_IDLE_TIMEOUT {
                    drop_client = true;
                } else if client.write_buf.is_empty() {
                    // Phase 1: non-blocking read until '\n' or EOF.
                    let mut tmp = [0u8; 1024];
                    loop {
                        match client.stream.read(&mut tmp) {
                            Ok(0) => {
                                if client.read_buf.is_empty() {
                                    drop_client = true;
                                } else {
                                    let resp = dispatch_raw_line(&client.read_buf, &mut handler);
                                    if let Ok(line) = resp.to_ndjson_line() {
                                        client.write_buf = line.into_bytes();
                                        served += 1;
                                    } else {
                                        drop_client = true;
                                    }
                                }
                                break;
                            }
                            Ok(n) => {
                                if client.read_buf.len() + n > MAX_IPC_LINE_BYTES {
                                    let resp = VehicleHalResponse::rejected(
                                        VehicleHalStatus::BadRequest,
                                        format!(
                                            "request exceeds MAX_IPC_LINE_BYTES ({MAX_IPC_LINE_BYTES})"
                                        ),
                                    );
                                    if let Ok(line) = resp.to_ndjson_line() {
                                        client.write_buf = line.into_bytes();
                                    } else {
                                        drop_client = true;
                                    }
                                    break;
                                }
                                client.read_buf.extend_from_slice(&tmp[..n]);
                                if let Some(nl) = client.read_buf.iter().position(|&b| b == b'\n') {
                                    let req_slice = &client.read_buf[..=nl];
                                    let resp = dispatch_raw_line(req_slice, &mut handler);
                                    if let Ok(line) = resp.to_ndjson_line() {
                                        client.write_buf = line.into_bytes();
                                        served += 1;
                                    } else {
                                        drop_client = true;
                                    }
                                    break;
                                }
                            }
                            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                            Err(_) => {
                                drop_client = true;
                                break;
                            }
                        }
                    }
                }

                // Phase 2: non-blocking response flush; close cleanly once fully written.
                if !drop_client && !client.write_buf.is_empty() {
                    while client.write_off < client.write_buf.len() {
                        match client.stream.write(&client.write_buf[client.write_off..]) {
                            Ok(0) => {
                                drop_client = true;
                                break;
                            }
                            Ok(n) => client.write_off += n,
                            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                            Err(_) => {
                                drop_client = true;
                                break;
                            }
                        }
                    }
                    if client.write_off >= client.write_buf.len() {
                        drop_client = true;
                    }
                }
            }

            if drop_client {
                self.clients.swap_remove(idx);
            } else {
                idx += 1;
            }
        }
        served
    }
}

#[cfg(unix)]
impl Drop for VehicleHalIpcServer {
    fn drop(&mut self) {
        if let Ok(meta) = std::fs::symlink_metadata(&self.path)
            && meta.file_type().is_socket()
        {
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

fn dispatch_raw_line<F>(raw: &[u8], handler: &mut F) -> VehicleHalResponse
where
    F: FnMut(VehicleHalRequest) -> VehicleHalResponse,
{
    let Ok(text) = std::str::from_utf8(raw) else {
        return VehicleHalResponse::rejected(
            VehicleHalStatus::BadRequest,
            "request is not valid UTF-8",
        );
    };
    match VehicleHalRequestEnvelope::from_ndjson_line(text) {
        Ok(env) => handler(env.req),
        Err(e) => VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, e.to_string()),
    }
}

// ── Blocking Short-Lived Unix IPC Client (`glctl`) ──────────────────────────

/// Send one request to `greenlightd`'s Vehicle HAL Unix socket and read one bounded response.
#[cfg(unix)]
pub fn send_vehicle_hal_request(
    sock_path: &Path,
    req: VehicleHalRequest,
    timeout: Duration,
) -> Result<VehicleHalResponse, IpcError> {
    let mut stream = UnixStream::connect(sock_path)?;
    stream.set_read_timeout(Some(timeout))?;
    stream.set_write_timeout(Some(timeout))?;

    let line = VehicleHalRequestEnvelope::new(req).to_ndjson_line()?;
    stream.write_all(line.as_bytes())?;
    stream.flush()?;

    let mut resp_buf = Vec::with_capacity(512);
    let mut tmp = [0u8; 1024];
    loop {
        match stream.read(&mut tmp) {
            Ok(0) => break,
            Ok(n) => {
                if resp_buf.len() + n > MAX_IPC_LINE_BYTES {
                    return Err(IpcError::MessageTooLarge {
                        max: MAX_IPC_LINE_BYTES,
                        actual: resp_buf.len() + n,
                    });
                }
                resp_buf.extend_from_slice(&tmp[..n]);
                if resp_buf.contains(&b'\n') {
                    break;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(IpcError::Io(e)),
        }
    }
    let text = std::str::from_utf8(&resp_buf)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    VehicleHalResponse::from_ndjson_line(text)
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;
    use std::sync::atomic::{AtomicU64, Ordering};

    static IPC_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    struct TempDir(PathBuf);

    impl TempDir {
        fn new(tag: &str) -> Self {
            let seq = IPC_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
            // Keep Unix socket paths well below macOS's 104-byte SUN_LEN limit.
            let dir = std::env::temp_dir().join(format!(
                "glv-{tag}-{}-{seq}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            Self(dir)
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn bind_never_chmods_shared_or_sticky_dirs_but_locks_dedicated_dirs_and_rejects_symlinks() {
        // Known shared OS dirs must always be protected, while `/run/greenlight` is dedicated.
        assert!(is_shared_system_dir(Path::new("/")));
        assert!(is_shared_system_dir(Path::new("/tmp")));
        assert!(is_shared_system_dir(Path::new("/var/tmp")));
        assert!(is_shared_system_dir(Path::new("/run")));
        assert!(is_shared_system_dir(&std::env::temp_dir()));
        assert!(!is_shared_system_dir(Path::new("/run/greenlight")));

        let root = TempDir::new("p");

        // 1. Sticky-bit shared directory keeps its mode untouched even when restrict_parent_dir=true.
        let sticky_dir = root.0.join("s");
        std::fs::create_dir_all(&sticky_dir).unwrap();
        std::fs::set_permissions(&sticky_dir, std::fs::Permissions::from_mode(0o1755)).unwrap();
        let sticky_sock = sticky_dir.join("v.sock");
        {
            let _srv = VehicleHalIpcServer::bind(&sticky_sock, true).unwrap();
            let dir_mode = std::fs::symlink_metadata(&sticky_dir)
                .unwrap()
                .permissions()
                .mode()
                & 0o7777;
            assert_eq!(dir_mode, 0o1755, "sticky-bit shared dir mode must not be clobbered");
            let sock_mode = std::fs::symlink_metadata(&sticky_sock)
                .unwrap()
                .permissions()
                .mode()
                & 0o777;
            assert_eq!(sock_mode, 0o600);
        }
        assert!(!sticky_sock.exists(), "Drop must unlink bound socket");

        // 2. Dedicated non-sticky subdirectory gets locked down to 0700 when restrict_parent_dir=true.
        let dedicated_dir = root.0.join("d");
        std::fs::create_dir_all(&dedicated_dir).unwrap();
        std::fs::set_permissions(&dedicated_dir, std::fs::Permissions::from_mode(0o755)).unwrap();
        let dedicated_sock = dedicated_dir.join("v.sock");
        {
            let _srv = VehicleHalIpcServer::bind(&dedicated_sock, true).unwrap();
            let dir_mode = std::fs::symlink_metadata(&dedicated_dir)
                .unwrap()
                .permissions()
                .mode()
                & 0o777;
            assert_eq!(dir_mode, 0o700);
        }

        // 3. Symlink parent directory must be rejected fail-closed.
        let link_parent = root.0.join("l");
        symlink(&dedicated_dir, &link_parent).unwrap();
        let err = VehicleHalIpcServer::bind(&link_parent.join("v.sock"), true)
            .err()
            .expect("symlink parent must fail");
        assert!(
            matches!(err, IpcError::Io(ref e) if e.kind() == io::ErrorKind::PermissionDenied),
            "expected PermissionDenied for symlink parent, got {err}"
        );

        // 4. Existing non-socket file at socket path must fail closed without unlinking it.
        let regular = dedicated_dir.join("reg");
        std::fs::write(&regular, b"keep-me").unwrap();
        let err2 = VehicleHalIpcServer::bind(&regular, false)
            .err()
            .expect("non-socket target must fail");
        assert!(matches!(err2, IpcError::Io(ref e) if e.kind() == io::ErrorKind::AlreadyExists));
        assert_eq!(std::fs::read(&regular).unwrap(), b"keep-me");
    }
}
