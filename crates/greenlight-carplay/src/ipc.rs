//! CarPlay Continuity Control & Metadata IPC Bridge (`greenlight-carplay-rx` <-> `greenlightd`).
//!
//! Provides:
//! 1. Versioned NDJSON wire protocol over Unix domain socket (`/run/greenlight/carplay-continuity.sock`)
//!    or localhost UDP (`127.0.0.1:49877` commands / `127.0.0.1:49878` events).
//! 2. `SetNightMode(bool)` synchronization from Mazda VIP `0x00e0` headlights (`#1`).
//! 3. Brushed-silver Mazda OEM Return Icon provider metadata, loader, and strict PNG header/IHDR
//!    CRC-32 validator (`120` / `180` / `256` px).
//! 4. CarPlay Turn-by-Turn route guidance -> `greenlight_hal::HudCommand` / `HudManeuver` mapper
//!    for Mazda's pop-up windshield HUD (`car.hud`).
//! 5. Active phone-call state + monotonic start timestamp -> `MM:SS` duration feed for Kodo's
//!    centered `(400, 34)` top-bar mid-call timer.

use crate::hid::HidInputMode;
use crate::location::{GnssFix, NmeaSentenceMask};
use crate::modes::{CarPlayHidAction, ModeChangeRequest, ModeStateSnapshot};
use greenlight_hal::{HudCommand, HudManeuver, VehicleEvent};
use serde::{Deserialize, Serialize};
use std::fmt;
use std::io::{self, BufRead, BufReader, Write};
use std::net::{SocketAddr, UdpSocket};
use std::path::Path;

#[cfg(unix)]
use std::os::unix::net::{UnixListener, UnixStream};

// ── Protocol & Endpoint Constants ─────────────────────────────────────────────

pub const CONTINUITY_API_VERSION: u16 = 1;
pub const DEFAULT_CONTINUITY_SOCKET_PATH: &str = "/run/greenlight/carplay-continuity.sock";
/// Localhost UDP port for `greenlightd` -> `greenlight-carplay-rx` NDJSON commands.
pub const DEFAULT_CARPLAY_CMD_UDP_ADDR: &str = "127.0.0.1:49877";
/// Localhost UDP port for `greenlight-carplay-rx` -> `greenlightd` NDJSON events.
pub const DEFAULT_CARPLAY_EVT_UDP_ADDR: &str = "127.0.0.1:49878";
/// Existing ultra-low-latency HID UDP socket (`T`, `K`, `M`) in `greenlight-carplay-rx`.
pub const LEGACY_CARPLAY_HID_UDP_ADDR: &str = "127.0.0.1:49876";

/// Maximum sanitized road-name length forwarded to Mazda's pop-up HUD.
pub const MAX_HUD_ROAD_NAME_CHARS: usize = 48;

// ── Errors ────────────────────────────────────────────────────────────────────

#[derive(Debug)]
pub enum ContinuityIpcError {
    Io(io::Error),
    Json(serde_json::Error),
    UnsupportedVersion { expected: u16, actual: u16 },
    EmptyMessage,
}

impl fmt::Display for ContinuityIpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "continuity IPC I/O error: {e}"),
            Self::Json(e) => write!(f, "continuity IPC JSON error: {e}"),
            Self::UnsupportedVersion { expected, actual } => {
                write!(f, "unsupported continuity IPC version {actual} (expected {expected})")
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
        Ok(s)
    }

    pub fn from_ndjson_line(line: &str) -> Result<Self, ContinuityIpcError> {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return Err(ContinuityIpcError::EmptyMessage);
        }
        let env: Self = serde_json::from_str(trimmed)?;
        if env.v != CONTINUITY_API_VERSION {
            return Err(ContinuityIpcError::UnsupportedVersion {
                expected: CONTINUITY_API_VERSION,
                actual: env.v,
            });
        }
        Ok(env)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ContinuityMessage {
    #[serde(rename = "cmd")]
    Command(ContinuityCommand),
    #[serde(rename = "event")]
    Event(ContinuityEvent),
}

/// Commands sent from `greenlightd` -> `greenlight-carplay-rx`.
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
}

/// Events sent from `greenlight-carplay-rx` -> `greenlightd`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ContinuityEvent {
    /// Initial handshake emitted by `greenlight-carplay-rx`.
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
    HidSetInputMode {
        uuid: String,
        mode: HidInputMode,
    },
    /// iPhone sent AirPlay `/command disableBluetooth` after Wi-Fi CarPlay + iAP2 came online (Issue #11).
    DisableBluetooth { device_id: String },
}

// ── Transport Helpers (UDP + Unix Socket NDJSON) ──────────────────────────────

/// Non-blocking or blocking localhost UDP NDJSON endpoint for CarPlay Continuity IPC.
pub struct ContinuityUdpEndpoint {
    sock: UdpSocket,
}

impl ContinuityUdpEndpoint {
    pub fn bind(addr: &str) -> Result<Self, ContinuityIpcError> {
        let sock = UdpSocket::bind(addr)?;
        Ok(Self { sock })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.sock.local_addr()
    }

    pub fn set_nonblocking(&self, nonblocking: bool) -> io::Result<()> {
        self.sock.set_nonblocking(nonblocking)
    }

    pub fn send_to(
        &self,
        env: &ContinuityEnvelope,
        target: SocketAddr,
    ) -> Result<usize, ContinuityIpcError> {
        let line = env.to_ndjson_line()?;
        Ok(self.sock.send_to(line.as_bytes(), target)?)
    }

    pub fn recv_from(&self) -> Result<(ContinuityEnvelope, SocketAddr), ContinuityIpcError> {
        let mut buf = [0u8; 8192];
        let (n, peer) = self.sock.recv_from(&mut buf)?;
        let line = std::str::from_utf8(&buf[..n])
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        let env = ContinuityEnvelope::from_ndjson_line(line)?;
        Ok((env, peer))
    }
}

/// Streaming NDJSON helper over a Unix domain socket (`/run/greenlight/carplay-continuity.sock`).
#[cfg(unix)]
pub struct ContinuityUnixServer {
    listener: UnixListener,
}

#[cfg(unix)]
impl ContinuityUnixServer {
    pub fn bind(path: &Path) -> Result<Self, ContinuityIpcError> {
        if path.exists() {
            let _ = std::fs::remove_file(path);
        }
        let listener = UnixListener::bind(path)?;
        Ok(Self { listener })
    }

    pub fn accept(&self) -> Result<ContinuityUnixConn, ContinuityIpcError> {
        let (stream, _) = self.listener.accept()?;
        Ok(ContinuityUnixConn::new(stream))
    }
}

#[cfg(unix)]
pub struct ContinuityUnixConn {
    reader: BufReader<UnixStream>,
}

#[cfg(unix)]
impl ContinuityUnixConn {
    pub fn connect(path: &Path) -> Result<Self, ContinuityIpcError> {
        let stream = UnixStream::connect(path)?;
        Ok(Self::new(stream))
    }

    pub fn new(stream: UnixStream) -> Self {
        Self {
            reader: BufReader::new(stream),
        }
    }

    pub fn send(&mut self, env: &ContinuityEnvelope) -> Result<(), ContinuityIpcError> {
        let line = env.to_ndjson_line()?;
        let stream = self.reader.get_mut();
        stream.write_all(line.as_bytes())?;
        stream.flush()?;
        Ok(())
    }

    pub fn recv(&mut self) -> Result<Option<ContinuityEnvelope>, ContinuityIpcError> {
        let mut line = String::new();
        let n = self.reader.read_line(&mut line)?;
        if n == 0 {
            return Ok(None);
        }
        Ok(Some(ContinuityEnvelope::from_ndjson_line(&line)?))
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

    /// Consumes a `greenlight_hal::VehicleEvent`; emits `SetNightMode` only when effective mode changes.
    pub fn on_vehicle_event(&mut self, ev: &VehicleEvent) -> Option<ContinuityCommand> {
        let VehicleEvent::IlluminationChanged { night_mode, .. } = ev else {
            return None;
        };
        self.car_night_mode = *night_mode;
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
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OemIconError {
    TooShort(usize),
    InvalidSignature,
    MissingIhdr,
    InvalidIhdrLength(u32),
    InvalidIhdrCrc { expected: u32, actual: u32 },
    MissingIend,
    NonSquare { width: u32, height: u32 },
    UnsupportedSize(u32),
    DimensionMismatch { expected: u16, actual: u32 },
    Io(String),
}

impl fmt::Display for OemIconError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooShort(n) => write!(f, "PNG too short ({n} bytes)"),
            Self::InvalidSignature => f.write_str("invalid 8-byte PNG signature"),
            Self::MissingIhdr => f.write_str("first PNG chunk is not IHDR"),
            Self::InvalidIhdrLength(n) => write!(f, "invalid IHDR length {n} (expected 13)"),
            Self::InvalidIhdrCrc { expected, actual } => {
                write!(f, "IHDR CRC-32 mismatch: expected {expected:#010x}, got {actual:#010x}")
            }
            Self::MissingIend => f.write_str("PNG missing terminating IEND chunk"),
            Self::NonSquare { width, height } => {
                write!(f, "CarPlay OEM icon must be square, got {width}x{height}")
            }
            Self::UnsupportedSize(px) => {
                write!(f, "unsupported CarPlay OEM icon size {px}px (expected 120, 180, or 256)")
            }
            Self::DimensionMismatch { expected, actual } => {
                write!(f, "OEM icon dimension mismatch: expected {expected}px, got {actual}px")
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

/// Validates PNG signature, `IHDR` length & CRC-32, dimensions, and `IEND` terminator.
pub fn validate_png_header(bytes: &[u8]) -> Result<PngInfo, OemIconError> {
    // Minimum valid PNG: 8 (sig) + 25 (IHDR chunk) + 12 (IEND chunk) = 45 bytes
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

    // Walk chunk headers cleanly to verify a complete, non-truncated IEND chunk exists.
    let mut off = 8usize;
    let mut saw_iend = false;
    while off + 12 <= bytes.len() {
        let clen = u32::from_be_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
            as usize;
        let ctype = &bytes[off + 4..off + 8];
        let next = off
            .checked_add(12)
            .and_then(|v| v.checked_add(clen))
            .ok_or(OemIconError::MissingIend)?;
        if next > bytes.len() {
            return Err(OemIconError::MissingIend);
        }
        if ctype == b"IEND" {
            saw_iend = true;
            break;
        }
        off = next;
    }
    if !saw_iend {
        return Err(OemIconError::MissingIend);
    }

    Ok(PngInfo {
        width,
        height,
        bit_depth,
        color_type,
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
    /// Validates `png_bytes` as a square 120/180/256px CarPlay OEM icon PNG.
    pub fn from_png_bytes(
        png_bytes: Vec<u8>,
        expected_size_px: Option<u16>,
        prerendered: bool,
        path: Option<String>,
    ) -> Result<Self, OemIconError> {
        let info = validate_png_header(&png_bytes)?;
        if info.width != info.height {
            return Err(OemIconError::NonSquare {
                width: info.width,
                height: info.height,
            });
        }
        if !OEM_ICON_SIZES_PX.iter().any(|&s| u32::from(s) == info.width) {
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

impl OemIconSet {
    /// Loads and validates `carplay-mazda-oem-{120,180,256}.png` from `assets_dir`.
    pub fn load_from_dir(assets_dir: &Path) -> Result<Self, OemIconError> {
        let mut loaded = Vec::with_capacity(3);
        for (size_px, fname) in OEM_ICON_FILENAMES {
            let p = assets_dir.join(fname);
            let bytes = std::fs::read(&p)
                .map_err(|e| OemIconError::Io(format!("{}: {e}", p.display())))?;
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
    /// Decodes an Apple iAP2 RouteGuidance `ManeuverType` numeric code (AIS R29+ Table).
    pub fn from_iap2_code(code: u16, exit_number: Option<u8>) -> Self {
        match code {
            0 => Self::NoTurn,
            1 | 10 | 44 => Self::Left,
            2 | 11 | 45 => Self::Right,
            3 | 12 | 25 | 26 | 46 => Self::Straight,
            4 | 27 | 28 => Self::UTurnLeft,
            5 | 14 | 15 | 29 | 30 => Self::Straight,
            6 | 7 => Self::RoundaboutExit {
                exit_number: exit_number.unwrap_or(1).max(1),
            },
            8 | 49 => Self::OffRampLeft,
            9 | 50 => Self::OffRampRight,
            13 | 47 => Self::UTurnRight,
            16 | 41 => Self::Arrive,
            17 | 42 => Self::ArriveLeft,
            18 | 43 => Self::ArriveRight,
            19 | 37 => Self::SlightLeft,
            20 | 38 => Self::SlightRight,
            21 | 39 => Self::SharpLeft,
            22 | 40 => Self::SharpRight,
            23 | 51 => Self::KeepLeft,
            24 | 52 => Self::KeepRight,
            31 | 33 => Self::MergeLeft,
            32 | 34 => Self::MergeRight,
            35 | 36 | 48 | 53 => Self::OffRoute,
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
    #[serde(skip_serializing_if = "Option::is_none")]
    pub distance_to_maneuver_m: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub distance_units: Option<DistanceUnits>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub road_name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub current_road_name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub destination_name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub speed_limit_kph: Option<u16>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub eta_seconds: Option<u32>,
}

impl CarPlayRouteGuidance {
    /// Converts CarPlay turn-by-turn metadata into a Mazda pop-up HUD `greenlight_hal::HudCommand`.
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

fn sanitize_hud_text(raw: Option<&str>) -> Option<String> {
    let trimmed = raw?.trim();
    if trimmed.is_empty() {
        return None;
    }
    let clean: String = trimmed
        .chars()
        .filter(|c| !c.is_control())
        .take(MAX_HUD_ROAD_NAME_CHARS)
        .collect();
    if clean.is_empty() {
        None
    } else {
        Some(clean)
    }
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
        let is_new_call = match (&self.call_uuid, &state.call_uuid) {
            (Some(old), Some(new)) => old != new,
            _ => false,
        };
        self.status = state.status;
        self.muted = state.muted;

        match state.status {
            CallStatus::Idle | CallStatus::Disconnecting => {
                self.call_uuid = None;
                self.display_name = None;
                self.started_mono_ms = None;
            }
            CallStatus::Dialing | CallStatus::Incoming => {
                if is_new_call {
                    self.started_mono_ms = None;
                }
                if state.call_uuid.is_some() {
                    self.call_uuid = state.call_uuid.clone();
                }
                if state.display_name.is_some() {
                    self.display_name = state.display_name.clone();
                }
            }
            CallStatus::Active | CallStatus::Holding => {
                if is_new_call {
                    self.started_mono_ms = None;
                }
                if state.call_uuid.is_some() {
                    self.call_uuid = state.call_uuid.clone();
                }
                if state.display_name.is_some() {
                    self.display_name = state.display_name.clone();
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
        Some((now_mono_ms.saturating_sub(start) / 1_000) as u32)
    }

    /// Formatted `M:SS` / `MM:SS` duration string for Kodo's centered `(400, 34)` top-bar timer.
    pub fn format_mm_ss(&self, now_mono_ms: u64) -> Option<String> {
        self.elapsed_secs(now_mono_ms)
            .map(format_call_duration_mm_ss)
    }
}
