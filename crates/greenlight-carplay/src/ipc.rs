//! CarPlay Continuity Control & Metadata IPC Bridge (`cprxd` <-> `greenlightd`).
//!
//! Provides:
//! 1. Versioned NDJSON wire protocol over `cprxd`-bound Unix domain socket (`/run/cprxd/control.sock`).
//! 2. `SetNightMode(bool)` synchronization from Mazda VIP `0x00e0` headlights (`#1`).
//! 3. Brushed-silver Mazda OEM Return Icon provider metadata, loader, and strict PNG header/IHDR
//!    CRC-32 validator (`120` / `180` / `256` px).
//! 4. CarPlay Turn-by-Turn route guidance -> `greenlight_compositor::HudCommand` / `HudManeuver` mapper
//!    for Mazda's pop-up windshield HUD (`car.hud`).
//! 5. Active phone-call state + monotonic start timestamp -> `MM:SS` duration feed for Kodo's
//!    centered `(400, 34)` top-bar mid-call timer.

use crate::location::{GnssFix, NmeaSentenceMask};
use crate::modes::{CarPlayHidAction, ModeChangeRequest, ModeStateSnapshot};
use greenlight_compositor::{HudCommand, HudManeuver};
use serde::{Deserialize, Serialize};
use std::fmt;
use std::io::{self, Read, Write};
use std::path::Path;
use std::time::Duration;

#[cfg(unix)]
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
#[cfg(unix)]
use std::os::unix::net::{UnixListener, UnixStream};

// ── Protocol & Endpoint Constants ─────────────────────────────────────────────

pub const CONTINUITY_API_VERSION: u16 = 1;
/// Default `cprxd` runtime directory (`0750`, quarantined from `/run/mzd`).
pub const DEFAULT_CPRXD_RUN_DIR: &str = "/run/cprxd";
/// Default `cprxd`-bound Unix `SOCK_STREAM` (`0660`) control & metadata NDJSON socket.
pub const DEFAULT_CPRXD_CONTROL_SOCK: &str = "/run/cprxd/control.sock";
/// Default `cprxd`-bound Unix `SOCK_DGRAM` (`0660`) low-latency ASCII HID socket.
pub const DEFAULT_CPRXD_HID_SOCK: &str = "/run/cprxd/hid.sock";

/// AirPlay `/command hidSetInputMode` input-mode hint sent by iPhone to a HID device UUID.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
#[repr(u8)]
pub enum HidInputMode {
    #[default]
    Default = 0,
    Character = 1,
    Scrolling = 2,
    ScrollingWithCharacters = 3,
    DialPad = 4,
}

impl HidInputMode {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Default),
            1 => Some(Self::Character),
            2 => Some(Self::Scrolling),
            3 => Some(Self::ScrollingWithCharacters),
            4 => Some(Self::DialPad),
            _ => None,
        }
    }
}

/// Hard upper bound on a single NDJSON Continuity IPC frame (prevents OOM DoS on 1 GiB CMU).
pub const MAX_IPC_LINE_BYTES: usize = 16 * 1024;
/// Hard upper bound on a CarPlay OEM return icon PNG file (`512 KiB`).
pub const MAX_OEM_ICON_BYTES: usize = 512 * 1024;
/// Maximum sanitized `RequestUi` URL length.
pub const MAX_REQUEST_UI_URL_BYTES: usize = 256;
/// Maximum sanitized `OemIconDescriptor.path` length.
pub const MAX_OEM_ICON_PATH_BYTES: usize = 256;
/// Maximum sanitized `SetOemIcons.label` length.
pub const MAX_OEM_ICON_LABEL_BYTES: usize = 64;
/// Maximum number of OEM icons per `SetOemIcons` command.
pub const MAX_OEM_ICONS_PER_CMD: usize = 8;

/// Maximum sanitized road-name length forwarded to Mazda's pop-up HUD.
pub const MAX_HUD_ROAD_NAME_CHARS: usize = 48;
/// Maximum sanitized caller display-name length stored by `CallTimerTracker`.
pub const MAX_CALL_DISPLAY_NAME_CHARS: usize = 64;
/// Minimum CarPlay spoken navigation (`AltAudio`) software gain offset in dB.
pub const MIN_NAV_GAIN_DB: f32 = -24.0;
/// Maximum CarPlay spoken navigation (`AltAudio`) software gain offset in dB.
pub const MAX_NAV_GAIN_DB: f32 = 12.0;

// ── Errors ────────────────────────────────────────────────────────────────────

#[derive(Debug)]
pub enum ContinuityIpcError {
    Io(io::Error),
    Json(serde_json::Error),
    UnsupportedVersion {
        expected: u16,
        actual: u16,
    },
    MessageTooLarge {
        max: usize,
        actual: usize,
    },
    InvalidField {
        field: &'static str,
        reason: &'static str,
    },
    EmptyMessage,
}

impl fmt::Display for ContinuityIpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "continuity IPC I/O error: {e}"),
            Self::Json(e) => write!(f, "continuity IPC JSON error: {e}"),
            Self::UnsupportedVersion { expected, actual } => {
                write!(
                    f,
                    "unsupported continuity IPC version {actual} (expected {expected})"
                )
            }
            Self::MessageTooLarge { max, actual } => {
                write!(
                    f,
                    "continuity IPC message too large ({actual} bytes > max {max})"
                )
            }
            Self::InvalidField { field, reason } => {
                write!(f, "invalid continuity IPC field '{field}': {reason}")
            }
            Self::EmptyMessage => f.write_str("empty continuity IPC message"),
        }
    }
}

impl std::error::Error for ContinuityIpcError {}

impl From<io::Error> for ContinuityIpcError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

impl From<serde_json::Error> for ContinuityIpcError {
    fn from(e: serde_json::Error) -> Self {
        Self::Json(e)
    }
}

// ── Versioned NDJSON Wire Envelope ────────────────────────────────────────────

/// Versioned NDJSON envelope mirroring `greenlight_hal::HalEnvelope`.
#[must_use]
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContinuityEnvelope {
    pub v: u16,
    pub ts_ms: u64,
    #[serde(flatten)]
    pub body: ContinuityMessage,
}

impl ContinuityEnvelope {
    pub fn command(ts_ms: u64, cmd: ContinuityCommand) -> Self {
        Self {
            v: CONTINUITY_API_VERSION,
            ts_ms,
            body: ContinuityMessage::Command(cmd),
        }
    }

    pub fn event(ts_ms: u64, evt: ContinuityEvent) -> Self {
        Self {
            v: CONTINUITY_API_VERSION,
            ts_ms,
            body: ContinuityMessage::Event(evt),
        }
    }

    pub fn to_ndjson_line(&self) -> Result<String, ContinuityIpcError> {
        let mut s = serde_json::to_string(self)?;
        s.push('\n');
        if s.len() > MAX_IPC_LINE_BYTES {
            return Err(ContinuityIpcError::MessageTooLarge {
                max: MAX_IPC_LINE_BYTES,
                actual: s.len(),
            });
        }
        Ok(s)
    }

    pub fn from_ndjson_line(line: &str) -> Result<Self, ContinuityIpcError> {
        if line.len() > MAX_IPC_LINE_BYTES {
            return Err(ContinuityIpcError::MessageTooLarge {
                max: MAX_IPC_LINE_BYTES,
                actual: line.len(),
            });
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return Err(ContinuityIpcError::EmptyMessage);
        }
        // Check protocol version before full body deserialization so future v2 variants
        // report `UnsupportedVersion` rather than a generic JSON parse failure.
        #[derive(Deserialize)]
        struct VersionProbe {
            v: u16,
        }
        let probe: VersionProbe = serde_json::from_str(trimmed)?;
        if probe.v != CONTINUITY_API_VERSION {
            return Err(ContinuityIpcError::UnsupportedVersion {
                expected: CONTINUITY_API_VERSION,
                actual: probe.v,
            });
        }
        let env: Self = serde_json::from_str(trimmed)?;
        env.validate_fields()?;
        Ok(env)
    }

    fn validate_fields(&self) -> Result<(), ContinuityIpcError> {
        if let ContinuityMessage::Command(cmd) = &self.body {
            match cmd {
                ContinuityCommand::RequestUi { url } => {
                    if url.len() > MAX_REQUEST_UI_URL_BYTES {
                        return Err(ContinuityIpcError::InvalidField {
                            field: "url",
                            reason: "exceeds maximum length",
                        });
                    }
                    if url.chars().any(char::is_control) {
                        return Err(ContinuityIpcError::InvalidField {
                            field: "url",
                            reason: "contains control characters",
                        });
                    }
                }
                ContinuityCommand::SetOemIcons { label, icons } => {
                    if label.len() > MAX_OEM_ICON_LABEL_BYTES || label.chars().any(char::is_control)
                    {
                        return Err(ContinuityIpcError::InvalidField {
                            field: "label",
                            reason: "invalid OEM icon label",
                        });
                    }
                    if icons.len() > MAX_OEM_ICONS_PER_CMD {
                        return Err(ContinuityIpcError::InvalidField {
                            field: "icons",
                            reason: "too many OEM icon descriptors",
                        });
                    }
                    for icon in icons {
                        if let Some(path) = icon.path.as_deref() {
                            validate_ipc_icon_path(path)?;
                        }
                    }
                }
                ContinuityCommand::SetNavGain { gain_db }
                    if !gain_db.is_finite()
                        || !(MIN_NAV_GAIN_DB..=MAX_NAV_GAIN_DB).contains(gain_db) =>
                {
                    return Err(ContinuityIpcError::InvalidField {
                        field: "gain_db",
                        reason: "must be finite and within -24.0..=+12.0 dB",
                    });
                }
                ContinuityCommand::DisconnectSession {
                    bt_mac: Some(mac), ..
                } if mac.is_empty() || mac.len() > 32 || mac.chars().any(char::is_control) => {
                    return Err(ContinuityIpcError::InvalidField {
                        field: "bt_mac",
                        reason: "must be non-empty, <= 32 chars, without control characters",
                    });
                }
                ContinuityCommand::ConnectSession { bt_mac: Some(mac) }
                    if mac.is_empty() || mac.len() > 32 || mac.chars().any(char::is_control) =>
                {
                    return Err(ContinuityIpcError::InvalidField {
                        field: "bt_mac",
                        reason: "must be non-empty, <= 32 chars, without control characters",
                    });
                }
                ContinuityCommand::ForgetDevice {
                    bt_mac,
                    controller_id,
                } => {
                    if let Some(mac) = bt_mac
                        && (mac.is_empty() || mac.len() > 32 || mac.chars().any(char::is_control))
                    {
                        return Err(ContinuityIpcError::InvalidField {
                            field: "bt_mac",
                            reason: "must be non-empty, <= 32 chars, without control characters",
                        });
                    }
                    if let Some(cid) = controller_id
                        && (cid.is_empty() || cid.len() > 128 || cid.chars().any(char::is_control))
                    {
                        return Err(ContinuityIpcError::InvalidField {
                            field: "controller_id",
                            reason: "must be non-empty, <= 128 chars, without control characters",
                        });
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }
}

fn validate_ipc_icon_path(path: &str) -> Result<(), ContinuityIpcError> {
    if path.is_empty() || path.len() > MAX_OEM_ICON_PATH_BYTES {
        return Err(ContinuityIpcError::InvalidField {
            field: "icons.path",
            reason: "empty or exceeds maximum path length",
        });
    }
    if path.chars().any(char::is_control) {
        return Err(ContinuityIpcError::InvalidField {
            field: "icons.path",
            reason: "contains control characters",
        });
    }
    for comp in Path::new(path).components() {
        if matches!(comp, std::path::Component::ParentDir) {
            return Err(ContinuityIpcError::InvalidField {
                field: "icons.path",
                reason: "parent directory traversal ('..') forbidden",
            });
        }
    }
    Ok(())
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ContinuityMessage {
    #[serde(rename = "cmd")]
    Command(ContinuityCommand),
    #[serde(rename = "event")]
    Event(ContinuityEvent),
}

/// Commands sent from `greenlightd` -> `cprxd`.
#[must_use]
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ContinuityCommand {
    /// Sync CarPlay appearance (`nightMode`) with Mazda VIP `0x00e0` headlights (`#1`).
    SetNightMode { enabled: bool },
    /// Execute an Apple CarPlay `/command changeModes` transition.
    ChangeModes { request: ModeChangeRequest },
    /// Ask CarPlay to open a specific UI surface (`"nowplaying:"`, `"maps:"`, `""`, etc.).
    RequestUi { url: String },
    /// Request an immediate H.264 IDR keyframe from CarPlay.
    RequestKeyframe,
    /// Send a Consumer / Telephony HID button action.
    SendHid { action: CarPlayHidAction },
    /// Advertise Mazda OEM return icon metadata (`120`/`180`/`256px` PNGs).
    SetOemIcons {
        label: String,
        icons: Vec<OemIconDescriptor>,
    },
    /// Push a vehicle/bench GNSS fix + pre-encoded NMEA 0183 sentences for iAP2 LocationInformation.
    SendLocation {
        fix: GnssFix,
        nmea_sentences: Vec<String>,
    },
    /// Adjust independent CarPlay spoken navigation (`AltAudio`) software gain (`-24.0..=+12.0` dB).
    SetNavGain { gain_db: f32 },
    /// Enable/disable Bose stereo L/R navigation split in `cprxd` (`enabled = bose_amp_present`)
    /// and optionally hold Ch 0 LEFT clear of Music (`hold = true`) while the Volume HUD is
    /// latched on `Nav` (plus an ~80 ms release tail after `SetVolumeHudHold(false)` so Bose
    /// finishes dropping `0x0187` before Music crossfades back onto Ch 0 LEFT).
    SetNavSplit { enabled: bool, hold: bool },
    /// Tear down any active CarPlay RTSP/iAP2 session and optionally clear `bt-last.txt` +
    /// in-memory auto-reconnect targets.
    DisconnectSession {
        #[serde(default)]
        clear_bt_last: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bt_mac: Option<String>,
    },
    /// Open or close a Bluetooth pairing window (`cprxd` `IPC_V1.md` §3.3): restores balanced
    /// Wi-Fi/BT radio coex and suppresses background auto-invites while `active == true`.
    SetPairingMode { active: bool },
    /// Forget a single paired device (tears down session, clears `bt-last.txt`, removes optional
    /// HAP `controller_id`, and restores balanced radio coex).
    ForgetDevice {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bt_mac: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        controller_id: Option<String>,
    },
    /// Clear all paired controllers from `cprxd`'s HAP `PairingStore` and `bt-last.txt`.
    ClearPairings,
    /// Request a bounded flight-recorder diagnostic snapshot (`diag_dump` event).
    DumpDiag,
    /// Explicitly clear user-disconnect / pairing-mode suppression, optionally prioritize `bt_mac`
    /// for immediate Bluetooth paging, and boost mDNS discovery so CarPlay reconnects on demand
    /// (`cprxd` `IPC_V1.md` §3.3 #14).
    ConnectSession {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bt_mac: Option<String>,
    },
    /// Inform `cprxd` whether vehicle speakers / ACC audio output are awake so incoming
    /// CarPlay call audio setup defers cleanly during Door-Open Stealth Pre-Wake (`cprxd`
    /// `IPC_V1.md` §3.3 #16).
    SetAudioOutputReady { ready: bool },
}

/// Originating protocol source of a normalized phone-time observation (`cprxd` `IPC_V1.md` §3.4).
///
/// Each transport is reported independently so the Guest owns priority policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TimeObservationSource {
    Iap2DeviceTime,
    AirplayTimesync,
}

/// Events sent from `cprxd` -> `greenlightd`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ContinuityEvent {
    /// Initial handshake emitted by `cprxd`.
    Hello {
        rx_version: String,
        capabilities: Vec<String>,
    },
    /// CarPlay session connectivity changed.
    SessionState {
        connected: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        device_name: Option<String>,
        wireless: bool,
    },
    /// CarPlay reported a resource / mode state update.
    ModesChanged { snapshot: ModeStateSnapshot },
    /// Apple iAP2 Turn-by-Turn route guidance update -> feeds `car.hud`.
    RouteGuidance { guidance: CarPlayRouteGuidance },
    /// Active phone call status + monotonic start timestamp -> feeds Kodo `(400, 34)` timer.
    CallState { call: CarPlayCallState },
    /// iPhone requested OEM return icons during AirPlay `/info` or iAP2 identification.
    OemIconRequested { sizes_px: Vec<u16> },
    /// iPhone sent iAP2 `StartLocationInformation` (`active = true`) or `StopLocationInformation`.
    LocationControl {
        active: bool,
        mask: NmeaSentenceMask,
    },
    /// Acknowledgement that CarPlay applied `SetNightMode`.
    NightModeAck { enabled: bool },
    /// iPhone sent AirPlay `/command hidSetInputMode` for a HID device UUID (Issue #12).
    HidSetInputMode { uuid: String, mode: HidInputMode },
    /// iPhone sent AirPlay `/command disableBluetooth` after Wi-Fi CarPlay + iAP2 came online (Issue #11).
    DisableBluetooth { device_id: String },
    /// Spoken CarPlay `AltAudio` stream liveness edge (true ONLY while a spoken prompt is playing).
    AltAudioState { active: bool },
    /// Wi-Fi/BT TDM radio coexistence priority hint from `cprxd` (`IPC_V1.md` §3.4).
    /// Forwarded to `mzdd` via `HalCommand::SetRadioCoex { wifi_priority }`.
    RadioPriority { wifi_priority: bool },
    /// Bounded flight-recorder diagnostic snapshot emitted in response to `DumpDiag`.
    DiagDump {
        uptime_ms: u64,
        errors: u32,
        audio_trims: u32,
        coex_watchdogs: u32,
        sessions_connected: u32,
        ring_bytes: usize,
        truncated: bool,
        lines: Vec<String>,
    },
    /// Normalized phone-time observation from iAP2 `DeviceTimeUpdate` or AirPlay timing sync
    /// (`cprxd` `IPC_V1.md` §3.4). `valid = false` with `utc_ms = None` indicates invalidation /
    /// session teardown.
    TimeObservation {
        source: TimeObservationSource,
        valid: bool,
        observed_mono_ms: u64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        utc_ms: Option<i64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        utc_offset_min: Option<i16>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dst_offset_min: Option<i16>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        uncertainty_ms: Option<u32>,
    },
}

// ── Transport Helpers (Unix Socket NDJSON) ───────────────────────────────────

/// Streaming NDJSON helper over a Unix domain socket (`/run/cprxd/control.sock`).
#[cfg(unix)]
pub struct ContinuityUnixServer {
    listener: UnixListener,
}

#[cfg(unix)]
impl ContinuityUnixServer {
    pub fn bind(path: &Path) -> Result<Self, ContinuityIpcError> {
        match std::fs::symlink_metadata(path) {
            Ok(meta) => {
                if !meta.file_type().is_socket() {
                    return Err(ContinuityIpcError::Io(io::Error::new(
                        io::ErrorKind::AlreadyExists,
                        format!("refusing to unlink non-socket path: {}", path.display()),
                    )));
                }
                std::fs::remove_file(path)?;
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(ContinuityIpcError::Io(e)),
        }
        let listener = UnixListener::bind(path)?;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))?;
        Ok(Self { listener })
    }

    pub fn set_nonblocking(&self, nonblocking: bool) -> io::Result<()> {
        self.listener.set_nonblocking(nonblocking)
    }

    pub fn accept(&self) -> Result<ContinuityUnixConn, ContinuityIpcError> {
        let (stream, _) = self.listener.accept()?;
        Ok(ContinuityUnixConn::new(stream))
    }
}

/// Bounded, non-blocking-safe streaming NDJSON connection over a Unix domain socket.
///
/// Preserves partial lines across `WouldBlock` polls in a persistent internal buffer and
/// fails closed if any line exceeds [`MAX_IPC_LINE_BYTES`].
#[cfg(unix)]
pub struct ContinuityUnixConn {
    stream: UnixStream,
    read_buf: Vec<u8>,
}

#[cfg(unix)]
impl ContinuityUnixConn {
    pub fn connect(path: &Path) -> Result<Self, ContinuityIpcError> {
        let stream = UnixStream::connect(path)?;
        Ok(Self::new(stream))
    }

    pub fn new(stream: UnixStream) -> Self {
        Self {
            stream,
            read_buf: Vec::new(),
        }
    }

    pub fn set_nonblocking(&self, nonblocking: bool) -> io::Result<()> {
        self.stream.set_nonblocking(nonblocking)
    }

    pub fn set_read_timeout(&self, dur: Option<Duration>) -> io::Result<()> {
        self.stream.set_read_timeout(dur)
    }

    pub fn set_write_timeout(&self, dur: Option<Duration>) -> io::Result<()> {
        self.stream.set_write_timeout(dur)
    }

    pub fn send(&mut self, env: &ContinuityEnvelope) -> Result<(), ContinuityIpcError> {
        let line = env.to_ndjson_line()?;
        self.stream.write_all(line.as_bytes())?;
        self.stream.flush()?;
        Ok(())
    }

    pub fn recv(&mut self) -> Result<Option<ContinuityEnvelope>, ContinuityIpcError> {
        loop {
            if let Some(nl_pos) = self.read_buf.iter().position(|&b| b == b'\n') {
                let line_len = nl_pos + 1;
                if line_len > MAX_IPC_LINE_BYTES {
                    self.read_buf.clear();
                    return Err(ContinuityIpcError::MessageTooLarge {
                        max: MAX_IPC_LINE_BYTES,
                        actual: line_len,
                    });
                }
                let raw: Vec<u8> = self.read_buf.drain(..line_len).collect();
                let line = std::str::from_utf8(&raw)
                    .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
                return Ok(Some(ContinuityEnvelope::from_ndjson_line(line)?));
            }

            if self.read_buf.len() >= MAX_IPC_LINE_BYTES {
                let actual = self.read_buf.len();
                self.read_buf.clear();
                return Err(ContinuityIpcError::MessageTooLarge {
                    max: MAX_IPC_LINE_BYTES,
                    actual,
                });
            }

            let mut tmp = [0u8; 4096];
            match self.stream.read(&mut tmp) {
                Ok(0) => {
                    if self.read_buf.is_empty() {
                        return Ok(None);
                    }
                    let raw = std::mem::take(&mut self.read_buf);
                    if raw.len() > MAX_IPC_LINE_BYTES {
                        return Err(ContinuityIpcError::MessageTooLarge {
                            max: MAX_IPC_LINE_BYTES,
                            actual: raw.len(),
                        });
                    }
                    let line = std::str::from_utf8(&raw)
                        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
                    return Ok(Some(ContinuityEnvelope::from_ndjson_line(line)?));
                }
                Ok(n) => {
                    let chunk = &tmp[..n];
                    let nl_in_chunk = chunk.iter().position(|&b| b == b'\n');
                    let candidate_line_len = match nl_in_chunk {
                        Some(pos) => self.read_buf.len() + pos + 1,
                        None => self.read_buf.len() + n,
                    };
                    if candidate_line_len > MAX_IPC_LINE_BYTES {
                        self.read_buf.clear();
                        return Err(ContinuityIpcError::MessageTooLarge {
                            max: MAX_IPC_LINE_BYTES,
                            actual: candidate_line_len,
                        });
                    }
                    self.read_buf.extend_from_slice(chunk);
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(ContinuityIpcError::Io(e)),
            }
        }
    }
}

// ── 1. VIP 0x00e0 Night-Mode Synchronizer (#1 + #10) ──────────────────────────

/// Display illumination preference matching Kodo Settings -> Display -> Illumination.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum NightModeOverride {
    /// Follow Mazda VIP `0x00e0` headlight / cluster dimmer signal.
    #[default]
    AutoCarSync,
    /// Always force Night Mode regardless of headlights.
    ForceNight,
    /// Always force Day Mode regardless of headlights.
    ForceDay,
}

/// Deduplicated synchronizer translating Mazda VIP `0x00e0` illumination events into
/// `ContinuityCommand::SetNightMode` without redundant RTSP traffic.
#[derive(Debug, Clone)]
pub struct NightModeSync {
    car_night_mode: bool,
    override_mode: NightModeOverride,
    last_sent_to_carplay: Option<bool>,
}

impl Default for NightModeSync {
    fn default() -> Self {
        Self::new(true)
    }
}

impl NightModeSync {
    pub fn new(initial_car_night_mode: bool) -> Self {
        Self {
            car_night_mode: initial_car_night_mode,
            override_mode: NightModeOverride::AutoCarSync,
            last_sent_to_carplay: None,
        }
    }

    pub fn effective_night_mode(&self) -> bool {
        match self.override_mode {
            NightModeOverride::AutoCarSync => self.car_night_mode,
            NightModeOverride::ForceNight => true,
            NightModeOverride::ForceDay => false,
        }
    }

    /// Call when a new CarPlay session connects so CarPlay immediately syncs to current headlights.
    pub fn on_carplay_connected(&mut self) -> ContinuityCommand {
        let eff = self.effective_night_mode();
        self.last_sent_to_carplay = Some(eff);
        ContinuityCommand::SetNightMode { enabled: eff }
    }

    pub fn on_carplay_disconnected(&mut self) {
        self.last_sent_to_carplay = None;
    }

    /// Consumes a vehicle illumination change; emits `SetNightMode` only when effective mode changes.
    pub fn on_illumination_changed(&mut self, night_mode: bool) -> Option<ContinuityCommand> {
        self.car_night_mode = night_mode;
        self.maybe_emit()
    }

    /// Updates the user Illumination override (`Auto` / `Night` / `Day`).
    pub fn set_override(&mut self, mode: NightModeOverride) -> Option<ContinuityCommand> {
        self.override_mode = mode;
        self.maybe_emit()
    }

    fn maybe_emit(&mut self) -> Option<ContinuityCommand> {
        let eff = self.effective_night_mode();
        if self.last_sent_to_carplay == Some(eff) {
            return None;
        }
        self.last_sent_to_carplay = Some(eff);
        Some(ContinuityCommand::SetNightMode { enabled: eff })
    }
}

// ── 2. Brushed-Silver Mazda OEM Return Icon Provider & PNG Validator ──────────

/// Required Apple CarPlay OEM return icon dimensions (px).
pub const OEM_ICON_SIZES_PX: [u16; 3] = [120, 180, 256];

/// Combined byte ceiling across all 3 OEM return icons (`120` + `180` + `256` px) so
/// `cprxd`'s CarPlay `GET /info` response fits in a single IPv6 `fe80::` TCP IW10 burst:
/// `14,280 B` (10 × 1,428 B MSS w/ TCP timestamps) − `5,235 B` bplist − `160 B` RTSP
/// headers − `252 B` HAP ChaCha20-Poly1305 framing = `8,633 B`.
pub const MAX_OEM_ICON_TOTAL_IW10_BYTES: usize = 8_633;

/// Standard asset filenames inside `crates/greenlight-kodo/assets/`.
pub const OEM_ICON_FILENAMES: [(u16, &str); 3] = [
    (120, "carplay-mazda-oem-120.png"),
    (180, "carplay-mazda-oem-180.png"),
    (256, "carplay-mazda-oem-256.png"),
];

pub const DEFAULT_OEM_ICON_LABEL: &str = "Mazda";

const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];

/// Validated metadata extracted from a PNG's `IHDR` header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PngInfo {
    pub width: u32,
    pub height: u32,
    pub bit_depth: u8,
    pub color_type: u8,
    pub interlace: u8,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OemIconError {
    TooShort(usize),
    FileTooLarge {
        max: usize,
        actual: usize,
    },
    NotRegularFile(String),
    InvalidSignature,
    MissingIhdr,
    InvalidIhdrLength(u32),
    InvalidIhdrField(&'static str),
    InvalidIhdrCrc {
        expected: u32,
        actual: u32,
    },
    InvalidChunkCrc {
        chunk: [u8; 4],
        expected: u32,
        actual: u32,
    },
    MissingPlte,
    DuplicatePlte,
    PlteAfterIdat,
    InvalidPlteLength(u32),
    UnexpectedPlte {
        color_type: u8,
    },
    MissingIdat,
    MissingIend,
    InvalidIendLength(u32),
    TrailingBytes(usize),
    UnsupportedColorFormat {
        color_type: u8,
        bit_depth: u8,
        interlace: u8,
    },
    NonSquare {
        width: u32,
        height: u32,
    },
    UnsupportedSize(u32),
    DimensionMismatch {
        expected: u16,
        actual: u32,
    },
    Io(String),
}

impl fmt::Display for OemIconError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooShort(n) => write!(f, "PNG too short ({n} bytes)"),
            Self::FileTooLarge { max, actual } => {
                write!(f, "PNG exceeds maximum size ({actual} bytes > max {max})")
            }
            Self::NotRegularFile(p) => write!(f, "OEM icon path is not a regular file: {p}"),
            Self::InvalidSignature => f.write_str("invalid 8-byte PNG signature"),
            Self::MissingIhdr => f.write_str("first PNG chunk is not IHDR"),
            Self::InvalidIhdrLength(n) => write!(f, "invalid IHDR length {n} (expected 13)"),
            Self::InvalidIhdrField(field) => write!(f, "invalid PNG IHDR field: {field}"),
            Self::InvalidIhdrCrc { expected, actual } => {
                write!(
                    f,
                    "IHDR CRC-32 mismatch: expected {expected:#010x}, got {actual:#010x}"
                )
            }
            Self::InvalidChunkCrc {
                chunk,
                expected,
                actual,
            } => write!(
                f,
                "PNG chunk {:?} CRC-32 mismatch: expected {expected:#010x}, got {actual:#010x}",
                String::from_utf8_lossy(chunk)
            ),
            Self::MissingPlte => {
                f.write_str("indexed PNG (color_type=3) missing required PLTE palette chunk")
            }
            Self::DuplicatePlte => f.write_str("PNG contains duplicate PLTE palette chunk"),
            Self::PlteAfterIdat => f.write_str("PNG PLTE palette chunk appears after IDAT"),
            Self::InvalidPlteLength(n) => {
                write!(
                    f,
                    "invalid PNG PLTE chunk length {n} (expected 3..=768 bytes, multiple of 3)"
                )
            }
            Self::UnexpectedPlte { color_type } => {
                write!(
                    f,
                    "PNG PLTE palette chunk is forbidden for grayscale color_type={color_type}"
                )
            }
            Self::MissingIdat => f.write_str("PNG contains no non-empty IDAT pixel data chunk"),
            Self::MissingIend => f.write_str("PNG missing terminating IEND chunk"),
            Self::InvalidIendLength(n) => write!(f, "invalid IEND chunk length {n} (expected 0)"),
            Self::TrailingBytes(n) => write!(f, "PNG has {n} unexpected trailing bytes after IEND"),
            Self::UnsupportedColorFormat {
                color_type,
                bit_depth,
                interlace,
            } => write!(
                f,
                "unsupported CarPlay OEM icon PNG format (color_type={color_type}, bit_depth={bit_depth}, interlace={interlace}; expected 8-bit non-interlaced RGB/indexed/RGBA)"
            ),
            Self::NonSquare { width, height } => {
                write!(f, "CarPlay OEM icon must be square, got {width}x{height}")
            }
            Self::UnsupportedSize(px) => {
                write!(
                    f,
                    "unsupported CarPlay OEM icon size {px}px (expected 120, 180, or 256)"
                )
            }
            Self::DimensionMismatch { expected, actual } => {
                write!(
                    f,
                    "OEM icon dimension mismatch: expected {expected}px, got {actual}px"
                )
            }
            Self::Io(msg) => write!(f, "OEM icon I/O error: {msg}"),
        }
    }
}

impl std::error::Error for OemIconError {}

/// Standard IEEE 802.3 CRC-32 used by PNG chunks (`IHDR`, `IDAT`, `IEND`).
pub fn png_crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

fn is_valid_png_color_depth(color_type: u8, bit_depth: u8) -> bool {
    match color_type {
        0 => matches!(bit_depth, 1 | 2 | 4 | 8 | 16),
        2 => matches!(bit_depth, 8 | 16),
        3 => matches!(bit_depth, 1 | 2 | 4 | 8),
        4 => matches!(bit_depth, 8 | 16),
        6 => matches!(bit_depth, 8 | 16),
        _ => false,
    }
}

/// Validates PNG signature, `IHDR` fields & CRC-32, every chunk's CRC-32, strict `PLTE`
/// palette rules (`3..=768` bytes, multiple of 3, bounded by `2^bit_depth` for indexed PNGs,
/// unique, and strictly before the first `IDAT`), presence of at least one non-empty `IDAT`
/// chunk, zero-length `IEND` terminator, and absence of trailing garbage.
pub fn validate_png_header(bytes: &[u8]) -> Result<PngInfo, OemIconError> {
    if bytes.len() > MAX_OEM_ICON_BYTES {
        return Err(OemIconError::FileTooLarge {
            max: MAX_OEM_ICON_BYTES,
            actual: bytes.len(),
        });
    }
    if bytes.len() < 45 {
        return Err(OemIconError::TooShort(bytes.len()));
    }
    if bytes[0..8] != PNG_SIGNATURE {
        return Err(OemIconError::InvalidSignature);
    }
    let ihdr_len = u32::from_be_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
    if ihdr_len != 13 {
        return Err(OemIconError::InvalidIhdrLength(ihdr_len));
    }
    if &bytes[12..16] != b"IHDR" {
        return Err(OemIconError::MissingIhdr);
    }
    let expected_crc = png_crc32(&bytes[12..29]);
    let actual_crc = u32::from_be_bytes([bytes[29], bytes[30], bytes[31], bytes[32]]);
    if expected_crc != actual_crc {
        return Err(OemIconError::InvalidIhdrCrc {
            expected: expected_crc,
            actual: actual_crc,
        });
    }

    let width = u32::from_be_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
    let height = u32::from_be_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
    let bit_depth = bytes[24];
    let color_type = bytes[25];
    let compression = bytes[26];
    let filter = bytes[27];
    let interlace = bytes[28];

    if width == 0 || height == 0 {
        return Err(OemIconError::InvalidIhdrField("zero width or height"));
    }
    if !is_valid_png_color_depth(color_type, bit_depth) {
        return Err(OemIconError::InvalidIhdrField(
            "invalid (color_type, bit_depth) pair",
        ));
    }
    if compression != 0 {
        return Err(OemIconError::InvalidIhdrField("compression must be 0"));
    }
    if filter != 0 {
        return Err(OemIconError::InvalidIhdrField("filter must be 0"));
    }
    if interlace > 1 {
        return Err(OemIconError::InvalidIhdrField("interlace must be 0 or 1"));
    }

    // Walk every chunk after IHDR: verify every chunk CRC-32, enforce strict PLTE rules,
    // require >= 1 non-empty IDAT, require zero-length IEND, and reject trailing garbage.
    let mut off = 33usize; // 8 (sig) + 25 (IHDR)
    let mut saw_plte = false;
    let mut saw_any_idat = false;
    let mut saw_non_empty_idat = false;
    let mut saw_iend = false;
    while off + 12 <= bytes.len() {
        let clen_u32 =
            u32::from_be_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]]);
        let clen = clen_u32 as usize;
        let ctype: [u8; 4] = [
            bytes[off + 4],
            bytes[off + 5],
            bytes[off + 6],
            bytes[off + 7],
        ];
        let crc_start = off
            .checked_add(8)
            .and_then(|v| v.checked_add(clen))
            .ok_or(OemIconError::MissingIend)?;
        let next = crc_start.checked_add(4).ok_or(OemIconError::MissingIend)?;
        if next > bytes.len() {
            return Err(OemIconError::MissingIend);
        }

        let calc_crc = png_crc32(&bytes[off + 4..crc_start]);
        let stored_crc = u32::from_be_bytes([
            bytes[crc_start],
            bytes[crc_start + 1],
            bytes[crc_start + 2],
            bytes[crc_start + 3],
        ]);
        if calc_crc != stored_crc {
            return Err(OemIconError::InvalidChunkCrc {
                chunk: ctype,
                expected: calc_crc,
                actual: stored_crc,
            });
        }

        if &ctype == b"PLTE" {
            if saw_plte {
                return Err(OemIconError::DuplicatePlte);
            }
            if saw_any_idat {
                return Err(OemIconError::PlteAfterIdat);
            }
            if matches!(color_type, 0 | 4) {
                return Err(OemIconError::UnexpectedPlte { color_type });
            }
            let max_plte_bytes = if color_type == 3 {
                3u32 << bit_depth
            } else {
                768
            };
            if clen_u32 == 0 || clen_u32 > max_plte_bytes || !clen_u32.is_multiple_of(3) {
                return Err(OemIconError::InvalidPlteLength(clen_u32));
            }
            saw_plte = true;
        }
        if &ctype == b"IDAT" {
            saw_any_idat = true;
            if clen > 0 {
                saw_non_empty_idat = true;
            }
        }
        if &ctype == b"IEND" {
            if clen_u32 != 0 {
                return Err(OemIconError::InvalidIendLength(clen_u32));
            }
            if next != bytes.len() {
                return Err(OemIconError::TrailingBytes(bytes.len() - next));
            }
            saw_iend = true;
            break;
        }
        off = next;
    }

    if !saw_iend {
        return Err(OemIconError::MissingIend);
    }
    if color_type == 3 && !saw_plte {
        return Err(OemIconError::MissingPlte);
    }
    if !saw_non_empty_idat {
        return Err(OemIconError::MissingIdat);
    }

    Ok(PngInfo {
        width,
        height,
        bit_depth,
        color_type,
        interlace,
    })
}

/// Lightweight IPC descriptor for one OEM icon size (`120`, `180`, or `256` px).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct OemIconDescriptor {
    pub width_px: u16,
    pub height_px: u16,
    pub prerendered: bool,
    pub byte_len: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
}

/// Validated in-memory CarPlay OEM return icon PNG (`120`, `180`, or `256` px).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OemIconAsset {
    pub width_px: u16,
    pub height_px: u16,
    pub prerendered: bool,
    pub path: Option<String>,
    pub png_bytes: Vec<u8>,
}

impl OemIconAsset {
    /// Validates `png_bytes` as a bounded, square 120/180/256px 8-bit non-interlaced
    /// RGB (`color_type=2`), indexed-palette (`color_type=3` with valid `PLTE`), or RGBA
    /// (`color_type=6`) CarPlay OEM icon PNG.
    pub fn from_png_bytes(
        png_bytes: Vec<u8>,
        expected_size_px: Option<u16>,
        prerendered: bool,
        path: Option<String>,
    ) -> Result<Self, OemIconError> {
        if png_bytes.len() > MAX_OEM_ICON_BYTES {
            return Err(OemIconError::FileTooLarge {
                max: MAX_OEM_ICON_BYTES,
                actual: png_bytes.len(),
            });
        }
        let info = validate_png_header(&png_bytes)?;
        if !matches!(info.color_type, 2 | 3 | 6) || info.bit_depth != 8 || info.interlace != 0 {
            return Err(OemIconError::UnsupportedColorFormat {
                color_type: info.color_type,
                bit_depth: info.bit_depth,
                interlace: info.interlace,
            });
        }
        if info.width != info.height {
            return Err(OemIconError::NonSquare {
                width: info.width,
                height: info.height,
            });
        }
        if !OEM_ICON_SIZES_PX
            .iter()
            .any(|&s| u32::from(s) == info.width)
        {
            return Err(OemIconError::UnsupportedSize(info.width));
        }
        if let Some(exp) = expected_size_px
            && u32::from(exp) != info.width
        {
            return Err(OemIconError::DimensionMismatch {
                expected: exp,
                actual: info.width,
            });
        }
        let px = info.width as u16;
        Ok(Self {
            width_px: px,
            height_px: px,
            prerendered,
            path,
            png_bytes,
        })
    }

    pub fn descriptor(&self) -> OemIconDescriptor {
        OemIconDescriptor {
            width_px: self.width_px,
            height_px: self.height_px,
            prerendered: self.prerendered,
            byte_len: self.png_bytes.len(),
            path: self.path.clone(),
        }
    }
}

/// Complete set of 3 brushed-silver Mazda OEM return icons (`120`, `180`, `256` px).
#[derive(Debug, Clone)]
pub struct OemIconSet {
    pub label: String,
    pub icons: [OemIconAsset; 3],
}

fn read_regular_file_bounded(path: &Path, max_bytes: usize) -> Result<Vec<u8>, OemIconError> {
    let meta = std::fs::symlink_metadata(path)
        .map_err(|e| OemIconError::Io(format!("{}: {e}", path.display())))?;
    if meta.file_type().is_symlink() || !meta.is_file() {
        return Err(OemIconError::NotRegularFile(path.display().to_string()));
    }
    if meta.len() > max_bytes as u64 {
        return Err(OemIconError::FileTooLarge {
            max: max_bytes,
            actual: usize::try_from(meta.len()).unwrap_or(usize::MAX),
        });
    }
    let mut opts = std::fs::OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        opts.custom_flags(libc::O_NOFOLLOW);
    }
    let file = opts
        .open(path)
        .map_err(|e| OemIconError::Io(format!("{}: {e}", path.display())))?;
    let fmeta = file
        .metadata()
        .map_err(|e| OemIconError::Io(format!("{}: {e}", path.display())))?;
    if !fmeta.is_file() {
        return Err(OemIconError::NotRegularFile(path.display().to_string()));
    }
    if fmeta.len() > max_bytes as u64 {
        return Err(OemIconError::FileTooLarge {
            max: max_bytes,
            actual: usize::try_from(fmeta.len()).unwrap_or(usize::MAX),
        });
    }
    let mut bytes = Vec::with_capacity((fmeta.len() as usize).min(max_bytes));
    file.take((max_bytes as u64) + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| OemIconError::Io(format!("{}: {e}", path.display())))?;
    if bytes.len() > max_bytes {
        return Err(OemIconError::FileTooLarge {
            max: max_bytes,
            actual: bytes.len(),
        });
    }
    Ok(bytes)
}

impl OemIconSet {
    /// Loads and validates `carplay-mazda-oem-{120,180,256}.png` from `assets_dir`
    /// with regular-file and `MAX_OEM_ICON_BYTES` (`512 KiB`) bounds checks.
    pub fn load_from_dir(assets_dir: &Path) -> Result<Self, OemIconError> {
        let mut loaded = Vec::with_capacity(3);
        for (size_px, fname) in OEM_ICON_FILENAMES {
            let p = assets_dir.join(fname);
            let bytes = read_regular_file_bounded(&p, MAX_OEM_ICON_BYTES)?;
            let asset = OemIconAsset::from_png_bytes(
                bytes,
                Some(size_px),
                true,
                Some(p.to_string_lossy().into_owned()),
            )?;
            loaded.push(asset);
        }
        let [i120, i180, i256]: [OemIconAsset; 3] = loaded
            .try_into()
            .map_err(|_| OemIconError::Io("expected 3 OEM icon assets".into()))?;
        Ok(Self {
            label: DEFAULT_OEM_ICON_LABEL.to_string(),
            icons: [i120, i180, i256],
        })
    }

    /// Builds an [`OemIconSet`] from validated in-memory PNG byte vectors (`120`, `180`, `256` px).
    pub fn from_png_triple(
        png_120: Vec<u8>,
        png_180: Vec<u8>,
        png_256: Vec<u8>,
    ) -> Result<Self, OemIconError> {
        let i120 = OemIconAsset::from_png_bytes(png_120, Some(120), true, None)?;
        let i180 = OemIconAsset::from_png_bytes(png_180, Some(180), true, None)?;
        let i256 = OemIconAsset::from_png_bytes(png_256, Some(256), true, None)?;
        Ok(Self {
            label: DEFAULT_OEM_ICON_LABEL.to_string(),
            icons: [i120, i180, i256],
        })
    }

    pub fn get(&self, size_px: u16) -> Option<&OemIconAsset> {
        self.icons.iter().find(|i| i.width_px == size_px)
    }

    pub fn descriptors(&self) -> Vec<OemIconDescriptor> {
        self.icons.iter().map(OemIconAsset::descriptor).collect()
    }

    pub fn to_set_oem_icons_command(&self) -> ContinuityCommand {
        ContinuityCommand::SetOemIcons {
            label: self.label.clone(),
            icons: self.descriptors(),
        }
    }
}

// ── 3. CarPlay Turn-by-Turn Route Guidance -> Mazda Pop-Up HUD (`car.hud`) ────

/// Apple iAP2 `RouteGuidanceUpdate` route state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CarPlayRouteState {
    NotSet,
    Active,
    Rerouting,
    Arrived,
    Paused,
    Cancelled,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DistanceUnits {
    Kilometers,
    Miles,
    Meters,
    Yards,
    Feet,
}

/// Apple iAP2 `RouteGuidanceManeuverUpdate` maneuver type subset mapped onto Mazda `car.hud`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CarPlayManeuverType {
    NoTurn,
    Straight,
    SlightLeft,
    Left,
    SharpLeft,
    SlightRight,
    Right,
    SharpRight,
    UTurnLeft,
    UTurnRight,
    RoundaboutExit { exit_number: u8 },
    MergeLeft,
    MergeRight,
    KeepLeft,
    KeepRight,
    OffRampLeft,
    OffRampRight,
    Arrive,
    ArriveLeft,
    ArriveRight,
    OffRoute,
}

impl CarPlayManeuverType {
    /// Decodes an Apple iAP2 `RouteGuidanceManeuverInformation` (`0x5202`) `ManeuverType` numeric
    /// code (`0..=53`, Apple iAP2 AIS specification).
    ///
    /// Note: Confirm specific iOS version nuances against live iAP2 `0x5202` bench captures before
    /// enabling production HUD rendering.
    pub fn from_iap2_code(code: u16, exit_number: Option<u8>) -> Self {
        match code {
            0 => Self::NoTurn,
            1 | 20 => Self::Left,
            2 | 21 => Self::Right,
            3 | 5 | 11 | 15 | 16 | 17 | 51 => Self::Straight,
            4 | 18 | 19 | 26 => Self::UTurnLeft,
            6 | 7 => Self::RoundaboutExit {
                exit_number: exit_number.unwrap_or(1).max(1),
            },
            8 | 22 => Self::OffRampLeft,
            9 => Self::MergeRight,
            10 | 12 | 27 => Self::Arrive,
            13 => Self::KeepLeft,
            14 => Self::KeepRight,
            23 => Self::OffRampRight,
            24 => Self::ArriveLeft,
            25 => Self::ArriveRight,
            28..=46 => Self::RoundaboutExit {
                exit_number: exit_number.unwrap_or((code - 27) as u8).max(1),
            },
            47 => Self::SharpLeft,
            48 => Self::SharpRight,
            49 => Self::SlightLeft,
            50 => Self::SlightRight,
            52 => Self::MergeLeft,
            53 => Self::MergeRight,
            _ => Self::Straight,
        }
    }

    /// Maps into the vehicle-agnostic `greenlight_hal::HudManeuver`.
    pub const fn to_hud_maneuver(self) -> HudManeuver {
        match self {
            Self::NoTurn | Self::Straight => HudManeuver::Straight,
            Self::SlightLeft | Self::OffRampLeft => HudManeuver::SlightLeft,
            Self::Left => HudManeuver::Left,
            Self::SharpLeft => HudManeuver::SharpLeft,
            Self::SlightRight | Self::OffRampRight => HudManeuver::SlightRight,
            Self::Right => HudManeuver::Right,
            Self::SharpRight => HudManeuver::SharpRight,
            Self::UTurnLeft => HudManeuver::UTurnLeft,
            Self::UTurnRight => HudManeuver::UTurnRight,
            Self::RoundaboutExit { exit_number } => HudManeuver::RoundaboutExit(exit_number),
            Self::MergeLeft => HudManeuver::MergeLeft,
            Self::MergeRight => HudManeuver::MergeRight,
            Self::KeepLeft => HudManeuver::KeepLeft,
            Self::KeepRight => HudManeuver::KeepRight,
            Self::Arrive | Self::ArriveLeft | Self::ArriveRight => HudManeuver::Arrive,
            Self::OffRoute => HudManeuver::OffRoute,
        }
    }
}

/// Combined iAP2 RouteGuidance + Maneuver payload sent over Continuity IPC.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CarPlayRouteGuidance {
    pub route_state: CarPlayRouteState,
    pub maneuver: CarPlayManeuverType,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance_to_maneuver_m: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance_units: Option<DistanceUnits>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub road_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_road_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub destination_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_limit_kph: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eta_seconds: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance_display: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub maneuver_state: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driving_side_left: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub junction_type: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub junction_exit_angle_deg: Option<i16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub maneuver_raw_code: Option<u16>,
}

impl CarPlayRouteGuidance {
    /// Converts CarPlay turn-by-turn metadata into a Mazda pop-up HUD `HudCommand`.
    pub fn to_hud_command(&self) -> HudCommand {
        match self.route_state {
            CarPlayRouteState::NotSet
            | CarPlayRouteState::Cancelled
            | CarPlayRouteState::Paused => HudCommand::ClearHud,
            CarPlayRouteState::Rerouting => HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::OffRoute,
                distance_m: 0,
                road_name: sanitize_hud_text(self.current_road_name.as_deref()),
                speed_limit_kph: self.speed_limit_kph,
            },
            CarPlayRouteState::Arrived => HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Arrive,
                distance_m: 0,
                road_name: sanitize_hud_text(
                    self.destination_name
                        .as_deref()
                        .or(self.road_name.as_deref()),
                ),
                speed_limit_kph: self.speed_limit_kph,
            },
            CarPlayRouteState::Active => HudCommand::SetNavGuidance {
                active: true,
                maneuver: self.maneuver.to_hud_maneuver(),
                distance_m: self.distance_to_maneuver_m.unwrap_or(0),
                road_name: sanitize_hud_text(self.road_name.as_deref()),
                speed_limit_kph: self.speed_limit_kph,
            },
        }
    }

    /// Issue #1 helper: returns `true` when an active upcoming maneuver falls within
    /// `wake_threshold_m` (or rerouting/arrived), signalling night screen-off to wake gently.
    pub fn should_wake_night_screen(&self, wake_threshold_m: u32) -> bool {
        match self.route_state {
            CarPlayRouteState::Active => self
                .distance_to_maneuver_m
                .is_some_and(|d| d <= wake_threshold_m),
            CarPlayRouteState::Rerouting | CarPlayRouteState::Arrived => true,
            CarPlayRouteState::NotSet
            | CarPlayRouteState::Paused
            | CarPlayRouteState::Cancelled => false,
        }
    }
}

fn sanitize_bounded_text(raw: Option<&str>, max_chars: usize) -> Option<String> {
    let filtered: String = raw?.chars().filter(|c| !c.is_control()).collect();
    let trimmed = filtered.trim();
    if trimmed.is_empty() {
        return None;
    }
    let clean: String = trimmed.chars().take(max_chars).collect();
    if clean.is_empty() { None } else { Some(clean) }
}

fn sanitize_hud_text(raw: Option<&str>) -> Option<String> {
    sanitize_bounded_text(raw, MAX_HUD_ROAD_NAME_CHARS)
}

// ── 4. Active Phone-Call State & Monotonic MM:SS Timer for Kodo (400, 34) ─────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CallStatus {
    #[default]
    Idle,
    Dialing,
    Incoming,
    Active,
    Holding,
    Disconnecting,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CallDirection {
    Incoming,
    Outgoing,
}

/// CarPlay telephony status payload sent over Continuity IPC.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CarPlayCallState {
    pub status: CallStatus,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub call_uuid: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub display_name: Option<String>,
    /// Monotonic millisecond timestamp when the call entered `CallStatus::Active`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub started_mono_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub direction: Option<CallDirection>,
    #[serde(default)]
    pub muted: bool,
}

/// Formats elapsed call seconds as `M:SS` / `MM:SS` for Kodo's `(400, 34)` top-bar mid-call timer.
pub fn format_call_duration_mm_ss(elapsed_secs: u32) -> String {
    let mins = elapsed_secs / 60;
    let secs = elapsed_secs % 60;
    format!("{mins}:{secs:02}")
}

/// Tracks active CarPlay call state and monotonic start timestamp cleanly across updates.
#[derive(Debug, Clone, Default)]
pub struct CallTimerTracker {
    status: CallStatus,
    call_uuid: Option<String>,
    display_name: Option<String>,
    started_mono_ms: Option<u64>,
    muted: bool,
}

impl CallTimerTracker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn status(&self) -> CallStatus {
        self.status
    }

    pub fn display_name(&self) -> Option<&str> {
        self.display_name.as_deref()
    }

    pub fn muted(&self) -> bool {
        self.muted
    }

    pub fn started_mono_ms(&self) -> Option<u64> {
        self.started_mono_ms
    }

    /// Returns `true` whenever a phone call holds `phoneCall` audio/screen borrow.
    pub fn is_in_call(&self) -> bool {
        matches!(
            self.status,
            CallStatus::Dialing | CallStatus::Incoming | CallStatus::Active | CallStatus::Holding
        )
    }

    /// Updates call state from Continuity IPC at local monotonic timestamp `now_mono_ms`.
    pub fn update(&mut self, state: &CarPlayCallState, now_mono_ms: u64) {
        let uuid_changed = match (&self.call_uuid, &state.call_uuid) {
            (Some(old), Some(new)) => old != new,
            (None, Some(_)) => self.is_in_call(),
            _ => false,
        };
        let returning_to_ringing = matches!(self.status, CallStatus::Active | CallStatus::Holding)
            && matches!(state.status, CallStatus::Dialing | CallStatus::Incoming);
        let starting_from_idle =
            matches!(self.status, CallStatus::Idle | CallStatus::Disconnecting)
                && !matches!(state.status, CallStatus::Idle | CallStatus::Disconnecting);
        let is_new_call = uuid_changed || returning_to_ringing || starting_from_idle;

        self.status = state.status;

        match state.status {
            CallStatus::Idle | CallStatus::Disconnecting => {
                self.call_uuid = None;
                self.display_name = None;
                self.started_mono_ms = None;
                self.muted = false;
            }
            CallStatus::Dialing | CallStatus::Incoming => {
                self.muted = state.muted;
                if is_new_call {
                    self.started_mono_ms = None;
                    self.display_name = None;
                    self.call_uuid = state.call_uuid.clone();
                } else if state.call_uuid.is_some() {
                    self.call_uuid = state.call_uuid.clone();
                }
                if let Some(clean_name) = sanitize_bounded_text(
                    state.display_name.as_deref(),
                    MAX_CALL_DISPLAY_NAME_CHARS,
                ) {
                    self.display_name = Some(clean_name);
                }
            }
            CallStatus::Active | CallStatus::Holding => {
                self.muted = state.muted;
                if is_new_call {
                    self.started_mono_ms = None;
                    self.display_name = None;
                    self.call_uuid = state.call_uuid.clone();
                } else if state.call_uuid.is_some() {
                    self.call_uuid = state.call_uuid.clone();
                }
                if let Some(clean_name) = sanitize_bounded_text(
                    state.display_name.as_deref(),
                    MAX_CALL_DISPLAY_NAME_CHARS,
                ) {
                    self.display_name = Some(clean_name);
                }
                if let Some(explicit_start) = state.started_mono_ms {
                    self.started_mono_ms = Some(explicit_start);
                } else if self.started_mono_ms.is_none() {
                    self.started_mono_ms = Some(now_mono_ms);
                }
            }
        }
    }

    /// Clears call state (e.g. on CarPlay disconnect).
    pub fn clear(&mut self) {
        self.status = CallStatus::Idle;
        self.call_uuid = None;
        self.display_name = None;
        self.started_mono_ms = None;
        self.muted = false;
    }

    /// Elapsed seconds for Kodo's `KodoFrameState.active_call_secs` (`None` unless Active/Holding).
    pub fn elapsed_secs(&self, now_mono_ms: u64) -> Option<u32> {
        if !matches!(self.status, CallStatus::Active | CallStatus::Holding) {
            return None;
        }
        let start = self.started_mono_ms?;
        let secs = now_mono_ms.saturating_sub(start) / 1_000;
        Some(u32::try_from(secs).unwrap_or(u32::MAX))
    }

    /// Formatted `M:SS` / `MM:SS` duration string for Kodo's centered `(400, 34)` top-bar timer.
    pub fn format_mm_ss(&self, now_mono_ms: u64) -> Option<String> {
        self.elapsed_secs(now_mono_ms)
            .map(format_call_duration_mm_ss)
    }
}
