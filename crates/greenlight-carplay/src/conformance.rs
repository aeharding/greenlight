//! Pure-Rust Clean-Room `--carplay-rx-bin` ABI Codec & Conformance Harness (Issue #31 Track 4).
//!
//! Zero proprietary code or external dependencies. Provides:
//! 1. Exact VPU H.264 stream framing (`[u32_le len][Annex-B NAL]`, `MAX_VPU_FRAME_BYTES = 4 MiB`)
//!    matching `tools/greenlight-vpu/greenlight_vpu.cpp::StdinFrameReader`.
//! 2. Exact legacy UDP `127.0.0.1:49876` HID datagram parser/formatter (`T`, `K`, `M keyframe`).
//! 3. Runtime `GL_*` environment contract validator (with passphrase redaction in `Debug`).
//! 4. [`MockCarPlayReceiver`]: a pure-Rust clean-room reference `--carplay-rx-bin` state machine
//!    and Unix/UDP socket runner implementing the full `docs/carplay-receiver-abi.md` contract.
//! 5. [`ConformanceHost`]: a daemon-side verification harness exercising real Unix sockets,
//!    localhost UDP HID, `ModeArbitrator`, `NightModeSync`, `CARPLAY_FOCUS_GRACE_MS` (1500 ms),
//!    `AC_HOME_PULSE_MIN_MS` (100 ms), FMVSS 111 Reverse preemption, and bounded frame checks.

use crate::hid::CommanderHidReport;
use crate::ipc::{
    CallTimerTracker, ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityIpcError,
    ContinuityMessage, NightModeSync, OemIconDescriptor,
};
#[cfg(unix)]
use crate::ipc::{ContinuityUnixConn, ContinuityUnixServer};
use crate::modes::{
    BorrowReason, CarPlayHidAction, Entity, ModeArbitrator, ModeChangeRequest, ModeEffect,
    ModeStateSnapshot, ModeTransferType, ResourceConstraint, ResourceKind, ResourceTransfer,
    SpeechState,
};
use greenlight_hal::VehicleEvent;
use std::collections::VecDeque;
use std::fmt;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, UdpSocket};
#[cfg(unix)]
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
#[cfg(unix)]
use std::os::unix::net::{UnixListener, UnixStream};
#[cfg(unix)]
use std::path::{Path, PathBuf};
use std::time::Duration;

// ── 1. Receiver ABI Constants (Verified Against greenlightd & greenlight-vpu) ─

/// Default pre-warmed CODA960 H.264 stream Unix socket path (`greenlight_vpu.cpp`).
pub const DEFAULT_VPU_STREAM_SOCK: &str = "/run/greenlight/vpu-stream.sock";
/// Hard upper bound on one length-prefixed VPU H.264 Annex-B frame (`greenlight_vpu.cpp:605`).
pub const MAX_VPU_FRAME_BYTES: usize = 4 * 1024 * 1024;
/// Minimum `soft_home` `AC Home` HID pulse width (`subsystems.rs:64`, Issue #23).
pub const AC_HOME_PULSE_MIN_MS: u64 = 100;
/// Focus grace window resisting stale in-flight `Accessory` snapshots (`subsystems.rs:69`).
pub const CARPLAY_FOCUS_GRACE_MS: u64 = 1_500;
/// Legacy video-drop debounce window tolerating CODA960 SPS reconfigurations (`subsystems.rs:76`).
pub const VIDEO_DISCONNECT_GRACE_MS: u64 = 750;
/// Target Mazda Gen-1 LVDS display dimensions (px).
pub const CARPLAY_DISPLAY_WIDTH: u16 = 800;
pub const CARPLAY_DISPLAY_HEIGHT: u16 = 480;
/// Maximum byte length of a single legacy ASCII UDP HID datagram on `127.0.0.1:49876`.
pub const MAX_LEGACY_HID_LINE_BYTES: usize = 128;

/// All 7 environment variables exported to `/usr/bin/greenlight-carplay-rx` by `board/mazda-gen1/init/init`.
pub const REQUIRED_RECEIVER_ENV_VARS: [&str; 7] = [
    "GL_PRIMARY_INPUT",
    "GL_IFACE",
    "GL_SSID",
    "GL_PASS",
    "GL_DECODER",
    "GL_OEM_ICON_DIR",
    "GL_CONTINUITY_SOCK",
];

// ── 2. Runtime Environment Contract Validator ────────────────────────────────

/// Validated runtime environment contract passed from `/init` to `--carplay-rx-bin`.
///
/// Redacts `gl_pass` in [`fmt::Debug`] so Wi-Fi passphrases never leak to logs.
#[derive(Clone, PartialEq, Eq)]
pub struct ReceiverEnvSpec {
    pub gl_primary_input: String,
    pub gl_iface: String,
    pub gl_ssid: String,
    pub gl_pass: String,
    pub gl_decoder: String,
    pub gl_oem_icon_dir: String,
    pub gl_continuity_sock: String,
}

impl fmt::Debug for ReceiverEnvSpec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ReceiverEnvSpec")
            .field("gl_primary_input", &self.gl_primary_input)
            .field("gl_iface", &self.gl_iface)
            .field("gl_ssid", &self.gl_ssid)
            .field("gl_pass", &"[REDACTED]")
            .field("gl_decoder", &self.gl_decoder)
            .field("gl_oem_icon_dir", &self.gl_oem_icon_dir)
            .field("gl_continuity_sock", &self.gl_continuity_sock)
            .finish()
    }
}

impl ReceiverEnvSpec {
    /// Validate that all 7 required `GL_*` fields satisfy `docs/carplay-receiver-abi.md` §2.
    pub fn validate(&self) -> Result<(), String> {
        let fields = [
            ("GL_PRIMARY_INPUT", self.gl_primary_input.as_str()),
            ("GL_IFACE", self.gl_iface.as_str()),
            ("GL_SSID", self.gl_ssid.as_str()),
            ("GL_PASS", self.gl_pass.as_str()),
            ("GL_DECODER", self.gl_decoder.as_str()),
            ("GL_OEM_ICON_DIR", self.gl_oem_icon_dir.as_str()),
            ("GL_CONTINUITY_SOCK", self.gl_continuity_sock.as_str()),
        ];
        for (name, val) in fields {
            if val.trim().is_empty() || val.chars().any(char::is_control) {
                return Err(format!("invalid or empty receiver env var {name}"));
            }
        }
        if !matches!(
            self.gl_primary_input.as_str(),
            "knob" | "touch" | "touchpad"
        ) {
            return Err(format!(
                "GL_PRIMARY_INPUT '{}' must be one of knob|touch|touchpad",
                self.gl_primary_input
            ));
        }
        if !(8..=63).contains(&self.gl_pass.len()) {
            return Err("GL_PASS must be 8..=63 characters (WPA2-PSK)".into());
        }
        Ok(())
    }
}

// ── 3. VPU H.264 Stream Framing (`[u32_le len][Annex-B NAL]`) ────────────────

#[derive(Debug)]
pub enum VpuStreamError {
    Io(io::Error),
    EmptyFrame,
    FrameTooLarge { max: usize, actual: usize },
    InvalidAnnexB,
    UnexpectedEof,
}

impl fmt::Display for VpuStreamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "VPU stream I/O error: {e}"),
            Self::EmptyFrame => f.write_str("VPU frame payload is empty"),
            Self::FrameTooLarge { max, actual } => {
                write!(f, "VPU frame too large ({actual} bytes > max {max})")
            }
            Self::InvalidAnnexB => f.write_str("VPU frame lacks valid H.264 Annex-B start code"),
            Self::UnexpectedEof => f.write_str("unexpected EOF mid-frame on VPU stream"),
        }
    }
}

impl std::error::Error for VpuStreamError {}

impl From<io::Error> for VpuStreamError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// True if `bytes` begins with an H.264 Annex-B 4-byte (`00 00 00 01`) or 3-byte (`00 00 01`) start code.
pub fn has_annex_b_start_code(bytes: &[u8]) -> bool {
    (bytes.len() >= 5 && bytes[0..4] == [0, 0, 0, 1])
        || (bytes.len() >= 4 && bytes[0..3] == [0, 0, 1])
}

/// Inspect Annex-B NAL units in `bytes` and return true iff SPS (`7`), PPS (`8`), and IDR (`5`)
/// are all present (required on stream start, reconnect, and keyframe refresh).
pub fn contains_sps_pps_idr(bytes: &[u8]) -> bool {
    let mut saw_sps = false;
    let mut saw_pps = false;
    let mut saw_idr = false;
    let mut i = 0usize;
    while i + 3 < bytes.len() {
        let sc_len = if i + 4 < bytes.len() && bytes[i..i + 4] == [0, 0, 0, 1] {
            4
        } else if bytes[i..i + 3] == [0, 0, 1] {
            3
        } else {
            i += 1;
            continue;
        };
        let nal_idx = i + sc_len;
        if nal_idx < bytes.len() {
            match bytes[nal_idx] & 0x1F {
                7 => saw_sps = true,
                8 => saw_pps = true,
                5 => saw_idr = true,
                _ => {}
            }
        }
        i = nal_idx + 1;
    }
    saw_sps && saw_pps && saw_idr
}

/// Build a deterministic synthetic Annex-B SPS + PPS + IDR frame carrying `seq` for conformance tests.
pub fn synthetic_sps_pps_idr_frame(seq: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(32);
    // NAL 7 (SPS): Constrained Baseline profile_idc=66, level=31
    out.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xC0, 0x1F]);
    // NAL 8 (PPS)
    out.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x68, 0xCE, 0x3C, 0x80]);
    // NAL 5 (IDR slice carrying little-endian sequence tag)
    out.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84]);
    out.extend_from_slice(&seq.to_le_bytes());
    out
}

/// Encode one `[u32_le body_len][Annex-B payload]` VPU stream frame with strict size & Annex-B validation.
pub fn encode_vpu_frame(payload: &[u8]) -> Result<Vec<u8>, VpuStreamError> {
    if payload.is_empty() {
        return Err(VpuStreamError::EmptyFrame);
    }
    if payload.len() > MAX_VPU_FRAME_BYTES {
        return Err(VpuStreamError::FrameTooLarge {
            max: MAX_VPU_FRAME_BYTES,
            actual: payload.len(),
        });
    }
    if !has_annex_b_start_code(payload) {
        return Err(VpuStreamError::InvalidAnnexB);
    }
    let mut framed = Vec::with_capacity(4 + payload.len());
    framed.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    framed.extend_from_slice(payload);
    Ok(framed)
}

/// Write one length-prefixed Annex-B frame onto `writer`.
pub fn write_vpu_frame<W: Write>(writer: &mut W, payload: &[u8]) -> Result<(), VpuStreamError> {
    let framed = encode_vpu_frame(payload)?;
    writer.write_all(&framed)?;
    writer.flush()?;
    Ok(())
}

/// Read one `[u32_le body_len][payload]` VPU frame, skipping zero-length keepalives and failing
/// closed BEFORE allocation when `body_len > MAX_VPU_FRAME_BYTES` (matching `StdinFrameReader`).
pub fn read_vpu_frame<R: Read>(reader: &mut R) -> Result<Option<Vec<u8>>, VpuStreamError> {
    loop {
        let mut hdr = [0u8; 4];
        let mut got = 0usize;
        while got < 4 {
            match reader.read(&mut hdr[got..]) {
                Ok(0) => {
                    return if got == 0 {
                        Ok(None)
                    } else {
                        Err(VpuStreamError::UnexpectedEof)
                    };
                }
                Ok(n) => got += n,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(VpuStreamError::Io(e)),
            }
        }
        let body_len = u32::from_le_bytes(hdr) as usize;
        if body_len == 0 {
            // Matches `greenlight_vpu.cpp:604`: zero-length frames are harmless keepalives.
            continue;
        }
        if body_len > MAX_VPU_FRAME_BYTES {
            return Err(VpuStreamError::FrameTooLarge {
                max: MAX_VPU_FRAME_BYTES,
                actual: body_len,
            });
        }
        let mut body = vec![0u8; body_len];
        let mut read_total = 0usize;
        while read_total < body_len {
            match reader.read(&mut body[read_total..]) {
                Ok(0) => return Err(VpuStreamError::UnexpectedEof),
                Ok(n) => read_total += n,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(VpuStreamError::Io(e)),
            }
        }
        return Ok(Some(body));
    }
}

// ── 4. Legacy UDP `127.0.0.1:49876` HID Datagram Codec ──────────────────────

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LegacyHidError {
    Empty,
    TooLong { max: usize, actual: usize },
    ControlChars,
    Malformed(String),
    OutOfRange(String),
}

impl fmt::Display for LegacyHidError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => f.write_str("empty legacy HID datagram"),
            Self::TooLong { max, actual } => {
                write!(f, "legacy HID datagram too long ({actual} > {max})")
            }
            Self::ControlChars => f.write_str("legacy HID datagram contains control characters"),
            Self::Malformed(msg) => write!(f, "malformed legacy HID datagram: {msg}"),
            Self::OutOfRange(msg) => write!(f, "legacy HID value out of range: {msg}"),
        }
    }
}

impl std::error::Error for LegacyHidError {}

/// Parsed representation of one ASCII datagram on `127.0.0.1:49876`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LegacyHidDatagram {
    Touch { down: bool, x: u16, y: u16 },
    Knob(CommanderHidReport),
    Keyframe,
}

fn parse_bool_digit(tok: &str, field: &str) -> Result<bool, LegacyHidError> {
    match tok {
        "0" => Ok(false),
        "1" => Ok(true),
        _ => Err(LegacyHidError::OutOfRange(format!(
            "{field} must be 0 or 1, got '{tok}'"
        ))),
    }
}

impl LegacyHidDatagram {
    pub fn parse(raw: &str) -> Result<Self, LegacyHidError> {
        if raw.len() > MAX_LEGACY_HID_LINE_BYTES {
            return Err(LegacyHidError::TooLong {
                max: MAX_LEGACY_HID_LINE_BYTES,
                actual: raw.len(),
            });
        }
        let trimmed = raw.trim_end_matches(['\r', '\n']);
        if trimmed.is_empty() {
            return Err(LegacyHidError::Empty);
        }
        if trimmed.chars().any(char::is_control) {
            return Err(LegacyHidError::ControlChars);
        }
        let parts: Vec<&str> = trimmed.split(' ').collect();
        match parts[0] {
            "T" => {
                if parts.len() != 4 {
                    return Err(LegacyHidError::Malformed(
                        "T expects 3 arguments: T <0|1> <x> <y>".into(),
                    ));
                }
                let down = parse_bool_digit(parts[1], "touch.down")?;
                let x = parts[2]
                    .parse::<u16>()
                    .map_err(|_| LegacyHidError::Malformed("invalid touch.x".into()))?;
                let y = parts[3]
                    .parse::<u16>()
                    .map_err(|_| LegacyHidError::Malformed("invalid touch.y".into()))?;
                if x > CARPLAY_DISPLAY_WIDTH || y > CARPLAY_DISPLAY_HEIGHT {
                    return Err(LegacyHidError::OutOfRange(format!(
                        "touch ({x}, {y}) exceeds {CARPLAY_DISPLAY_WIDTH}x{CARPLAY_DISPLAY_HEIGHT}"
                    )));
                }
                Ok(Self::Touch { down, x, y })
            }
            "K" => {
                if parts.len() != 7 {
                    return Err(LegacyHidError::Malformed(
                        "K expects 6 arguments: K <sel> <back> <home> <dx> <dy> <wheel>".into(),
                    ));
                }
                let select = parse_bool_digit(parts[1], "knob.select")?;
                let back = parse_bool_digit(parts[2], "knob.back")?;
                let home = parse_bool_digit(parts[3], "knob.home")?;
                let dpad_x = parts[4]
                    .parse::<i8>()
                    .map_err(|_| LegacyHidError::Malformed("invalid knob.dx".into()))?;
                let dpad_y = parts[5]
                    .parse::<i8>()
                    .map_err(|_| LegacyHidError::Malformed("invalid knob.dy".into()))?;
                let rotary = parts[6]
                    .parse::<i8>()
                    .map_err(|_| LegacyHidError::Malformed("invalid knob.wheel".into()))?;
                Ok(Self::Knob(CommanderHidReport {
                    select,
                    home,
                    back,
                    dpad_x,
                    dpad_y,
                    rotary,
                }))
            }
            "M" => {
                if parts.len() == 2 && parts[1] == "keyframe" {
                    Ok(Self::Keyframe)
                } else {
                    Err(LegacyHidError::Malformed(
                        "M only accepts 'M keyframe'".into(),
                    ))
                }
            }
            other => Err(LegacyHidError::Malformed(format!(
                "unknown legacy HID command '{other}'"
            ))),
        }
    }

    pub fn to_wire(self) -> String {
        match self {
            Self::Touch { down, x, y } => format!("T {} {} {}", u8::from(down), x, y),
            Self::Knob(report) => report.to_legacy_udp_line(),
            Self::Keyframe => "M keyframe".to_string(),
        }
    }
}

// ── 5. Clean-Room Mock `--carplay-rx-bin` Receiver ──────────────────────────

/// Recorded `soft_home` (`AC Home`) pulse observed by [`MockCarPlayReceiver`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SoftHomePulseRecord {
    pub via_continuity: bool,
    pub duration_ms: u64,
}

/// Pure-Rust, 100% clean-room reference implementation of the `--carplay-rx-bin` receiver ABI.
///
/// Can be driven deterministically in unit tests or wired over real `AF_UNIX` + localhost UDP
/// sockets against [`ConformanceHost`] to verify end-to-end drop-in ABI compliance.
pub struct MockCarPlayReceiver {
    pub rx_version: String,
    pub capabilities: Vec<String>,
    pub connected: bool,
    pub device_name: Option<String>,
    pub wireless: bool,
    pub night_mode: bool,
    pub night_mode_history: Vec<bool>,
    pub screen_owner: Entity,
    pub screen_permanent_owner: Entity,
    pub screen_borrowed: bool,
    pub main_audio_owner: Entity,
    pub main_audio_permanent_owner: Entity,
    pub main_audio_borrowed: bool,
    pub turn_by_turn: Option<Entity>,
    pub phone_call: Option<Entity>,
    pub speech: Option<SpeechState>,
    pub reverse_active: bool,
    pub requested_ui_urls: Vec<String>,
    pub keyframe_requests: u32,
    pub frames_emitted: u32,
    pub hid_actions_received: Vec<CarPlayHidAction>,
    pub soft_home_pulses: Vec<SoftHomePulseRecord>,
    pub neutral_hid_resets: u32,
    pub touch_events: Vec<(bool, u16, u16)>,
    pub oem_icons: Option<(String, Vec<OemIconDescriptor>)>,
    pub location_fixes_received: u32,
    legacy_home_down_at_ms: Option<u64>,
    #[cfg(unix)]
    continuity_conn: Option<ContinuityUnixConn>,
    #[cfg(unix)]
    vpu_stream: Option<UnixStream>,
    hid_udp_rx: Option<UdpSocket>,
}

impl Default for MockCarPlayReceiver {
    fn default() -> Self {
        Self::new("cleanroom-mock-rx-1.0")
    }
}

impl MockCarPlayReceiver {
    pub fn new(rx_version: impl Into<String>) -> Self {
        Self {
            rx_version: rx_version.into(),
            capabilities: vec![
                "modes".into(),
                "night_mode".into(),
                "hid".into(),
                "hud".into(),
                "call_state".into(),
                "location".into(),
                "oem_icons".into(),
            ],
            connected: false,
            device_name: None,
            wireless: true,
            night_mode: false,
            night_mode_history: Vec::new(),
            screen_owner: Entity::Accessory,
            screen_permanent_owner: Entity::Accessory,
            screen_borrowed: false,
            main_audio_owner: Entity::Accessory,
            main_audio_permanent_owner: Entity::Accessory,
            main_audio_borrowed: false,
            turn_by_turn: None,
            phone_call: None,
            speech: None,
            reverse_active: false,
            requested_ui_urls: Vec::new(),
            keyframe_requests: 0,
            frames_emitted: 0,
            hid_actions_received: Vec::new(),
            soft_home_pulses: Vec::new(),
            neutral_hid_resets: 0,
            touch_events: Vec::new(),
            oem_icons: None,
            location_fixes_received: 0,
            legacy_home_down_at_ms: None,
            #[cfg(unix)]
            continuity_conn: None,
            #[cfg(unix)]
            vpu_stream: None,
            hid_udp_rx: None,
        }
    }

    pub fn snapshot(&self) -> ModeStateSnapshot {
        ModeStateSnapshot {
            carplay_connected: self.connected,
            screen_owner: self.screen_owner,
            screen_permanent_owner: self.screen_permanent_owner,
            screen_borrowed: self.screen_borrowed,
            main_audio_owner: self.main_audio_owner,
            main_audio_permanent_owner: self.main_audio_permanent_owner,
            main_audio_borrowed: self.main_audio_borrowed,
            turn_by_turn: self.turn_by_turn,
            phone_call: self.phone_call,
            speech: self.speech,
            reverse_active: self.reverse_active,
        }
    }

    /// Connect to real Unix Continuity + VPU sockets and bind an ephemeral UDP HID listener.
    #[cfg(unix)]
    pub fn connect(
        &mut self,
        continuity_sock: &Path,
        vpu_sock: &Path,
    ) -> Result<SocketAddr, ContinuityIpcError> {
        let conn = ContinuityUnixConn::connect(continuity_sock)?;
        conn.set_read_timeout(Some(Duration::from_millis(250)))?;
        conn.set_write_timeout(Some(Duration::from_millis(250)))?;
        let vpu = UnixStream::connect(vpu_sock)?;
        vpu.set_write_timeout(Some(Duration::from_millis(250)))?;
        let hid_udp = UdpSocket::bind("127.0.0.1:0")?;
        hid_udp.set_nonblocking(true)?;
        let hid_addr = hid_udp.local_addr()?;

        self.continuity_conn = Some(conn);
        self.vpu_stream = Some(vpu);
        self.hid_udp_rx = Some(hid_udp);
        Ok(hid_addr)
    }

    /// Send a [`ContinuityEvent`] over the live Continuity Unix connection.
    #[cfg(unix)]
    pub fn send_event(
        &mut self,
        ts_ms: u64,
        event: ContinuityEvent,
    ) -> Result<(), ContinuityIpcError> {
        let conn = self.continuity_conn.as_mut().ok_or_else(|| {
            ContinuityIpcError::Io(io::Error::new(
                io::ErrorKind::NotConnected,
                "receiver continuity socket not connected",
            ))
        })?;
        conn.send(&ContinuityEnvelope::event(ts_ms, event))
    }

    /// Emit initial `Hello` handshake over the Continuity Unix socket.
    #[cfg(unix)]
    pub fn send_hello(&mut self, ts_ms: u64) -> Result<(), ContinuityIpcError> {
        let ev = ContinuityEvent::Hello {
            rx_version: self.rx_version.clone(),
            capabilities: self.capabilities.clone(),
        };
        self.send_event(ts_ms, ev)
    }

    /// Simulate a wireless CarPlay phone connecting and taking initial screen ownership.
    #[cfg(unix)]
    pub fn connect_phone(
        &mut self,
        ts_ms: u64,
        device_name: &str,
    ) -> Result<(), ContinuityIpcError> {
        self.connected = true;
        self.device_name = Some(device_name.to_string());
        self.screen_permanent_owner = Entity::Controller;
        self.screen_owner = if self.reverse_active {
            Entity::Accessory
        } else {
            Entity::Controller
        };
        self.send_event(
            ts_ms,
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some(device_name.to_string()),
                wireless: self.wireless,
            },
        )?;
        self.send_event(
            ts_ms,
            ContinuityEvent::ModesChanged {
                snapshot: self.snapshot(),
            },
        )?;
        self.emit_synthetic_keyframe()?;
        Ok(())
    }

    /// Simulate driver tapping the in-CarPlay return-to-host-OS icon (`Controller -> Accessory`).
    #[cfg(unix)]
    pub fn trigger_oem_return_icon(&mut self, ts_ms: u64) -> Result<(), ContinuityIpcError> {
        self.screen_permanent_owner = Entity::Accessory;
        self.screen_owner = Entity::Accessory;
        self.screen_borrowed = self.reverse_active;
        self.send_event(
            ts_ms,
            ContinuityEvent::ModesChanged {
                snapshot: self.snapshot(),
            },
        )
    }

    /// Inject a stale in-flight `ModesChanged(Accessory)` snapshot without altering true state,
    /// modeling wireless RTSP echo lag right after `greenlightd` focuses CarPlay.
    #[cfg(unix)]
    pub fn inject_stale_accessory_echo(&mut self, ts_ms: u64) -> Result<(), ContinuityIpcError> {
        let mut stale = self.snapshot();
        stale.screen_permanent_owner = Entity::Accessory;
        stale.screen_owner = Entity::Accessory;
        stale.screen_borrowed = false;
        self.send_event(ts_ms, ContinuityEvent::ModesChanged { snapshot: stale })
    }

    /// Simulate phone confirming `ModesChanged(Controller)` (clearing host's focus grace).
    #[cfg(unix)]
    pub fn confirm_controller_screen(&mut self, ts_ms: u64) -> Result<(), ContinuityIpcError> {
        self.screen_permanent_owner = Entity::Controller;
        if !self.reverse_active {
            self.screen_owner = Entity::Controller;
            self.screen_borrowed = false;
        }
        self.send_event(
            ts_ms,
            ContinuityEvent::ModesChanged {
                snapshot: self.snapshot(),
            },
        )
    }

    /// Simulate an incoming phone call attempting to borrow `screen` + `mainAudio`.
    ///
    /// Respects FMVSS 111 Reverse lock: if `reverse_active` is true, `screen_owner` stays
    /// `Entity::Accessory` while `main_audio_owner` still borrows for call audio!
    #[cfg(unix)]
    pub fn simulate_phone_call(
        &mut self,
        ts_ms: u64,
        active: bool,
    ) -> Result<(), ContinuityIpcError> {
        if active {
            self.phone_call = Some(Entity::Controller);
            self.main_audio_borrowed = true;
            self.main_audio_owner = Entity::Controller;
            if !self.reverse_active {
                self.screen_borrowed = true;
                self.screen_owner = Entity::Controller;
            }
        } else {
            self.phone_call = None;
            self.main_audio_borrowed = false;
            self.main_audio_owner = self.main_audio_permanent_owner;
            if !self.reverse_active {
                self.screen_borrowed = false;
                self.screen_owner = self.screen_permanent_owner;
            }
        }
        self.send_event(
            ts_ms,
            ContinuityEvent::ModesChanged {
                snapshot: self.snapshot(),
            },
        )
    }

    /// Emit one synthetic Annex-B SPS+PPS+IDR H.264 frame over the connected VPU socket.
    #[cfg(unix)]
    pub fn emit_synthetic_keyframe(&mut self) -> Result<(), ContinuityIpcError> {
        let Some(ref mut vpu) = self.vpu_stream else {
            return Ok(());
        };
        self.frames_emitted = self.frames_emitted.saturating_add(1);
        let payload = synthetic_sps_pps_idr_frame(self.frames_emitted);
        write_vpu_frame(vpu, &payload)
            .map_err(|e| ContinuityIpcError::Io(io::Error::other(e.to_string())))
    }

    /// Process one [`ContinuityCommand`] deterministically, returning any response events and
    /// whether a fresh VPU keyframe should be emitted.
    pub fn handle_command(
        &mut self,
        cmd: ContinuityCommand,
    ) -> (Vec<ContinuityEvent>, bool) {
        let mut out = Vec::new();
        let mut need_keyframe = false;

        match cmd {
            ContinuityCommand::SetNightMode { enabled } => {
                self.night_mode = enabled;
                self.night_mode_history.push(enabled);
                out.push(ContinuityEvent::NightModeAck { enabled });
            }
            ContinuityCommand::ChangeModes { request } => {
                self.apply_mode_request(&request, &mut need_keyframe);
                out.push(ContinuityEvent::ModesChanged {
                    snapshot: self.snapshot(),
                });
            }
            ContinuityCommand::RequestUi { url } => {
                self.requested_ui_urls.push(url);
                if self.connected {
                    self.screen_permanent_owner = Entity::Controller;
                    if !self.reverse_active {
                        self.screen_owner = Entity::Controller;
                        self.screen_borrowed = false;
                        need_keyframe = true;
                    }
                    out.push(ContinuityEvent::ModesChanged {
                        snapshot: self.snapshot(),
                    });
                }
            }
            ContinuityCommand::RequestKeyframe => {
                self.keyframe_requests = self.keyframe_requests.saturating_add(1);
                need_keyframe = true;
            }
            ContinuityCommand::SendHid { action } => {
                self.hid_actions_received.push(action);
                if action == CarPlayHidAction::AcHomePulse {
                    self.soft_home_pulses.push(SoftHomePulseRecord {
                        via_continuity: true,
                        duration_ms: AC_HOME_PULSE_MIN_MS,
                    });
                }
            }
            ContinuityCommand::SetOemIcons { label, icons } => {
                self.oem_icons = Some((label, icons));
            }
            ContinuityCommand::SendLocation { .. } => {
                self.location_fixes_received = self.location_fixes_received.saturating_add(1);
            }
            ContinuityCommand::SetNavGain { .. } => {}
            ContinuityCommand::DisconnectSession { .. }
            | ContinuityCommand::ForgetDevice { .. }
            | ContinuityCommand::ClearPairings => {
                if self.connected {
                    self.connected = false;
                    out.push(ContinuityEvent::SessionState {
                        connected: false,
                        device_name: None,
                        wireless: true,
                    });
                }
            }
            ContinuityCommand::SetPairingMode { active } => {
                if active {
                    out.push(ContinuityEvent::RadioPriority {
                        wifi_priority: false,
                    });
                }
            }
            ContinuityCommand::DumpDiag => {
                out.push(ContinuityEvent::DiagDump {
                    uptime_ms: 0,
                    errors: 0,
                    audio_trims: 0,
                    coex_watchdogs: 0,
                    sessions_connected: u32::from(self.connected),
                    ring_bytes: 0,
                    truncated: false,
                    lines: Vec::new(),
                });
            }
        }

        (out, need_keyframe)
    }

    fn apply_mode_request(&mut self, req: &ModeChangeRequest, need_keyframe: &mut bool) {
        if let Some(sc) = req.screen {
            match sc.transfer {
                ModeTransferType::Take => {
                    self.screen_permanent_owner = sc.entity;
                    if !self.reverse_active {
                        self.screen_borrowed = false;
                        self.screen_owner = sc.entity;
                        if sc.entity == Entity::Controller {
                            *need_keyframe = true;
                        }
                    }
                }
                ModeTransferType::Borrow => {
                    if sc.reason == Some(BorrowReason::ReverseCamera) {
                        self.reverse_active = true;
                        self.screen_borrowed = true;
                        self.screen_owner = Entity::Accessory;
                    } else if !self.reverse_active {
                        self.screen_borrowed = true;
                        self.screen_owner = sc.entity;
                    }
                }
                ModeTransferType::Unborrow => {
                    if sc.reason == Some(BorrowReason::ReverseCamera) {
                        self.reverse_active = false;
                    }
                    if !self.reverse_active {
                        self.screen_borrowed = false;
                        self.screen_owner = self.screen_permanent_owner;
                        if self.screen_owner == Entity::Controller {
                            *need_keyframe = true;
                        }
                    }
                }
            }
        }
        if let Some(ma) = req.main_audio {
            match ma.transfer {
                ModeTransferType::Take => {
                    self.main_audio_permanent_owner = ma.entity;
                    self.main_audio_borrowed = false;
                    self.main_audio_owner = ma.entity;
                }
                ModeTransferType::Borrow => {
                    self.main_audio_borrowed = true;
                    self.main_audio_owner = ma.entity;
                }
                ModeTransferType::Unborrow => {
                    self.main_audio_borrowed = false;
                    self.main_audio_owner = self.main_audio_permanent_owner;
                }
            }
        }
        if let Some(tbt) = req.turn_by_turn {
            self.turn_by_turn = tbt;
        }
        if let Some(call) = req.phone_call {
            self.phone_call = call;
        }
        if let Some(speech) = req.speech {
            self.speech = speech;
        }
    }

    /// Handle one legacy UDP `127.0.0.1:49876` HID datagram deterministically.
    pub fn handle_legacy_hid(
        &mut self,
        datagram: LegacyHidDatagram,
        now_ms: u64,
    ) -> bool {
        match datagram {
            LegacyHidDatagram::Touch { down, x, y } => {
                self.touch_events.push((down, x, y));
                false
            }
            LegacyHidDatagram::Knob(report) => {
                if report.home && self.legacy_home_down_at_ms.is_none() {
                    self.legacy_home_down_at_ms = Some(now_ms);
                } else if !report.home
                    && let Some(down_at) = self.legacy_home_down_at_ms.take()
                {
                    self.soft_home_pulses.push(SoftHomePulseRecord {
                        via_continuity: false,
                        duration_ms: now_ms.saturating_sub(down_at),
                    });
                }
                if report.is_neutral() {
                    self.neutral_hid_resets = self.neutral_hid_resets.saturating_add(1);
                }
                false
            }
            LegacyHidDatagram::Keyframe => {
                self.keyframe_requests = self.keyframe_requests.saturating_add(1);
                true
            }
        }
    }

    /// Receive and process one Continuity command from the live Unix socket (blocking up to read timeout).
    #[cfg(unix)]
    pub fn pump_one_command(&mut self, ts_ms: u64) -> Result<bool, ContinuityIpcError> {
        let env = {
            let conn = self.continuity_conn.as_mut().ok_or_else(|| {
                ContinuityIpcError::Io(io::Error::new(
                    io::ErrorKind::NotConnected,
                    "receiver continuity socket not connected",
                ))
            })?;
            conn.recv()?
        };
        let Some(env) = env else {
            return Ok(false);
        };
        if let ContinuityMessage::Command(cmd) = env.body {
            let (events, need_kf) = self.handle_command(cmd);
            for ev in events {
                self.send_event(ts_ms, ev)?;
            }
            if need_kf {
                self.emit_synthetic_keyframe()?;
            }
        }
        Ok(true)
    }

    /// Drain all currently queued legacy UDP HID datagrams (`127.0.0.1:49876`) without blocking.
    #[cfg(unix)]
    pub fn drain_legacy_hid_udp(&mut self, now_ms: u64) -> Result<usize, LegacyHidError> {
        let mut count = 0usize;
        let mut need_kf = false;
        let mut buf = [0u8; 256];
        while let Some(ref sock) = self.hid_udp_rx {
            let _ = sock.set_nonblocking(true);
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    let s = std::str::from_utf8(&buf[..n])
                        .map_err(|_| LegacyHidError::Malformed("non-utf8 UDP datagram".into()))?;
                    let d = LegacyHidDatagram::parse(s)?;
                    if self.handle_legacy_hid(d, now_ms) {
                        need_kf = true;
                    }
                    count += 1;
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }
        if need_kf {
            let _ = self.emit_synthetic_keyframe();
        }
        Ok(count)
    }

    /// Receive up to `expected` legacy UDP HID datagrams with a bounded 250 ms read timeout
    /// (race-free across both Linux and macOS loopback delivery).
    #[cfg(unix)]
    pub fn recv_legacy_hid_udp(
        &mut self,
        expected: usize,
        now_ms: u64,
    ) -> Result<usize, LegacyHidError> {
        let mut count = 0usize;
        let mut need_kf = false;
        let mut buf = [0u8; 256];
        if let Some(ref sock) = self.hid_udp_rx {
            let _ = sock.set_nonblocking(false);
            let _ = sock.set_read_timeout(Some(Duration::from_millis(250)));
        }
        while count < expected {
            let Some(ref sock) = self.hid_udp_rx else {
                break;
            };
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    let s = std::str::from_utf8(&buf[..n])
                        .map_err(|_| LegacyHidError::Malformed("non-utf8 UDP datagram".into()))?;
                    let d = LegacyHidDatagram::parse(s)?;
                    if self.handle_legacy_hid(d, now_ms) {
                        need_kf = true;
                    }
                    count += 1;
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) =>
                {
                    break;
                }
                Err(_) => break,
            }
        }
        if let Some(ref sock) = self.hid_udp_rx {
            let _ = sock.set_nonblocking(true);
        }
        if need_kf {
            let _ = self.emit_synthetic_keyframe();
        }
        Ok(count)
    }

    /// Cleanly disconnect Continuity + VPU sockets (emits `SessionState { connected: false }`
    /// and closes VPU stream cleanly so no frozen stale H.264 frame remains on screen).
    #[cfg(unix)]
    pub fn disconnect(&mut self, ts_ms: u64) {
        if self.connected {
            self.connected = false;
            let _ = self.send_event(
                ts_ms,
                ContinuityEvent::SessionState {
                    connected: false,
                    device_name: None,
                    wireless: self.wireless,
                },
            );
        }
        self.close_sockets_and_reset_local_state();
    }

    /// Simulate an abrupt mid-drive receiver crash (closes Continuity + VPU sockets immediately
    /// WITHOUT sending `SessionState { connected: false }`) to test crash-restart idempotency.
    #[cfg(unix)]
    pub fn simulate_abrupt_crash(&mut self) {
        self.connected = false;
        self.close_sockets_and_reset_local_state();
    }

    #[cfg(unix)]
    fn close_sockets_and_reset_local_state(&mut self) {
        if let Some(ref vpu) = self.vpu_stream {
            let _ = vpu.shutdown(std::net::Shutdown::Both);
        }
        self.continuity_conn = None;
        self.vpu_stream = None;
        self.hid_udp_rx = None;
        self.screen_owner = Entity::Accessory;
        self.screen_permanent_owner = Entity::Accessory;
        self.screen_borrowed = false;
        self.main_audio_owner = Entity::Accessory;
        self.main_audio_permanent_owner = Entity::Accessory;
        self.main_audio_borrowed = false;
        self.phone_call = None;
        self.speech = None;
        self.turn_by_turn = None;
        self.reverse_active = false;
    }
}

// ── 6. Daemon-Side Conformance Host (Unix Continuity + VPU + UDP HID) ───────

/// Daemon-side clean-room conformance verification host mirroring `greenlightd`'s Continuity,
/// `ModeArbitrator`, `CARPLAY_FOCUS_GRACE_MS` (1500 ms), `NightModeSync`, and FMVSS 111 invariants.
#[cfg(unix)]
pub struct ConformanceHost {
    continuity_path: PathBuf,
    vpu_path: PathBuf,
    continuity_server: ContinuityUnixServer,
    continuity_peer: Option<ContinuityUnixConn>,
    vpu_listener: UnixListener,
    vpu_peer: Option<UnixStream>,
    hid_udp_tx: UdpSocket,
    hid_udp_target: Option<SocketAddr>,
    pub modes: ModeArbitrator,
    pub night_sync: NightModeSync,
    pub call_timer: CallTimerTracker,
    pub continuity_hid_peer: bool,
    pub showing_carplay: bool,
    pub showing_reverse: bool,
    pub last_night_ack: Option<bool>,
    pub redundant_mode_echoes: u32,
    pub sent_commands: VecDeque<ContinuityCommand>,
    pub received_events: VecDeque<ContinuityEvent>,
    oem_icons_config: Option<(String, Vec<OemIconDescriptor>)>,
    last_remote_screen_owner: Option<Entity>,
    carplay_focus_grace_until_ms: Option<u64>,
}

#[cfg(unix)]
impl ConformanceHost {
    /// Bind isolated temporary Unix sockets (`0600`) inside `dir` for zero-conflict parallel CI.
    pub fn bind_in_dir(dir: &Path, initial_night_mode: bool) -> Result<Self, ContinuityIpcError> {
        std::fs::create_dir_all(dir)?;
        let continuity_path = dir.join("carplay-continuity.sock");
        let vpu_path = dir.join("vpu-stream.sock");

        let continuity_server = ContinuityUnixServer::bind(&continuity_path)?;
        match std::fs::symlink_metadata(&vpu_path) {
            Ok(meta) => {
                if !meta.file_type().is_socket() {
                    return Err(ContinuityIpcError::Io(io::Error::new(
                        io::ErrorKind::AlreadyExists,
                        "refusing to unlink non-socket vpu_path",
                    )));
                }
                std::fs::remove_file(&vpu_path)?;
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(ContinuityIpcError::Io(e)),
        }
        let vpu_listener = UnixListener::bind(&vpu_path)?;
        std::fs::set_permissions(&vpu_path, std::fs::Permissions::from_mode(0o600))?;

        let hid_udp_tx = UdpSocket::bind("127.0.0.1:0")?;
        Ok(Self {
            continuity_path,
            vpu_path,
            continuity_server,
            continuity_peer: None,
            vpu_listener,
            vpu_peer: None,
            hid_udp_tx,
            hid_udp_target: None,
            modes: ModeArbitrator::new(),
            night_sync: NightModeSync::new(initial_night_mode),
            call_timer: CallTimerTracker::new(),
            continuity_hid_peer: false,
            showing_carplay: false,
            showing_reverse: false,
            last_night_ack: None,
            redundant_mode_echoes: 0,
            sent_commands: VecDeque::new(),
            received_events: VecDeque::new(),
            oem_icons_config: None,
            last_remote_screen_owner: None,
            carplay_focus_grace_until_ms: None,
        })
    }

    /// Configure `OemIconSet` metadata advertised automatically on every receiver `Hello`
    /// (including mid-drive crash-restarts, mirroring `subsystems.rs:1501-1503`).
    pub fn set_oem_icons(&mut self, label: impl Into<String>, icons: Vec<OemIconDescriptor>) {
        self.oem_icons_config = Some((label.into(), icons));
    }

    pub fn continuity_sock_path(&self) -> &Path {
        &self.continuity_path
    }

    pub fn vpu_sock_path(&self) -> &Path {
        &self.vpu_path
    }

    pub fn set_hid_udp_target(&mut self, addr: SocketAddr) {
        self.hid_udp_target = Some(addr);
    }

    /// Accept incoming Continuity + VPU Unix clients with bounded 250 ms I/O timeouts.
    pub fn accept_receiver(&mut self) -> Result<(), ContinuityIpcError> {
        let peer = self.continuity_server.accept()?;
        peer.set_read_timeout(Some(Duration::from_millis(250)))?;
        peer.set_write_timeout(Some(Duration::from_millis(250)))?;
        let (vpu, _) = self.vpu_listener.accept()?;
        vpu.set_read_timeout(Some(Duration::from_millis(250)))?;
        self.continuity_peer = Some(peer);
        self.vpu_peer = Some(vpu);
        Ok(())
    }

    pub fn send_command(
        &mut self,
        ts_ms: u64,
        cmd: ContinuityCommand,
    ) -> Result<(), ContinuityIpcError> {
        let peer = self.continuity_peer.as_mut().ok_or_else(|| {
            ContinuityIpcError::Io(io::Error::new(
                io::ErrorKind::NotConnected,
                "no continuity peer connected",
            ))
        })?;
        peer.send(&ContinuityEnvelope::command(ts_ms, cmd.clone()))?;
        self.sent_commands.push_back(cmd);
        Ok(())
    }

    pub fn send_legacy_hid(&self, datagram: LegacyHidDatagram) -> io::Result<()> {
        let Some(target) = self.hid_udp_target else {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "HID UDP target not configured",
            ));
        };
        let wire = datagram.to_wire();
        self.hid_udp_tx.send_to(wire.as_bytes(), target)?;
        Ok(())
    }

    /// Read one length-prefixed Annex-B H.264 frame from the connected receiver's VPU stream.
    pub fn recv_vpu_frame(&mut self) -> Result<Option<Vec<u8>>, VpuStreamError> {
        let vpu = self.vpu_peer.as_mut().ok_or_else(|| {
            VpuStreamError::Io(io::Error::new(
                io::ErrorKind::NotConnected,
                "no VPU peer connected",
            ))
        })?;
        read_vpu_frame(vpu)
    }

    /// Receive and reconcile one [`ContinuityEvent`] from the connected receiver.
    pub fn recv_and_reconcile_event(
        &mut self,
        now_ms: u64,
    ) -> Result<Option<ContinuityEvent>, ContinuityIpcError> {
        let env = {
            let peer = self.continuity_peer.as_mut().ok_or_else(|| {
                ContinuityIpcError::Io(io::Error::new(
                    io::ErrorKind::NotConnected,
                    "no continuity peer connected",
                ))
            })?;
            match peer.recv() {
                Ok(v) => v,
                Err(ContinuityIpcError::Io(ref e))
                    if matches!(
                        e.kind(),
                        io::ErrorKind::ConnectionReset | io::ErrorKind::BrokenPipe
                    ) =>
                {
                    None
                }
                Err(e) => return Err(e),
            }
        };
        let Some(env) = env else {
            self.on_peer_disconnected();
            return Ok(None);
        };
        if let ContinuityMessage::Event(ev) = env.body {
            self.received_events.push_back(ev.clone());
            self.reconcile_event(&ev, now_ms)?;
            return Ok(Some(ev));
        }
        Ok(None)
    }

    /// Focus CarPlay locally (mirrors Kodo Home -> CarPlay tap): arms `1500 ms` focus grace and
    /// sends BOTH `ChangeModes(Take Screen=Controller)` AND `RequestUi { url }`.
    pub fn focus_carplay(&mut self, now_ms: u64, url: &str) -> Result<(), ContinuityIpcError> {
        self.carplay_focus_grace_until_ms = Some(now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS));
        let effects = self
            .modes
            .take_resource(ResourceKind::Screen, Entity::Controller);
        self.apply_mode_effects(&effects, now_ms)?;
        self.send_command(
            now_ms,
            ContinuityCommand::RequestUi {
                url: url.to_string(),
            },
        )?;
        Ok(())
    }

    /// Apply FMVSS 111 Reverse gear transition (`0 ms` unconditional borrow/unborrow + neutral HID flush).
    pub fn set_reverse(&mut self, engaged: bool, now_ms: u64) -> Result<(), ContinuityIpcError> {
        self.showing_reverse = engaged;
        if engaged && self.hid_udp_target.is_some() {
            let _ = self.send_legacy_hid(LegacyHidDatagram::Knob(CommanderHidReport::neutral()));
        }
        let effects = self.modes.set_reverse_engaged(engaged);
        self.apply_mode_effects(&effects, now_ms)?;
        if !engaged
            && self.modes.carplay_connected()
            && self.modes.screen_owner() == Entity::Controller
        {
            self.carplay_focus_grace_until_ms =
                Some(now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS));
        }
        Ok(())
    }

    /// Apply a VIP `0x00e0` Day/Night illumination event and forward deduplicated `SetNightMode`.
    pub fn on_illumination(
        &mut self,
        night_mode: bool,
        dimmer_level: u8,
        now_ms: u64,
    ) -> Result<bool, ContinuityIpcError> {
        let ev = VehicleEvent::IlluminationChanged {
            night_mode,
            dimmer_level,
        };
        if let Some(cmd) = self.night_sync.on_vehicle_event(&ev) {
            self.send_command(now_ms, cmd)?;
            return Ok(true);
        }
        Ok(false)
    }

    fn on_peer_disconnected(&mut self) {
        self.continuity_peer = None;
        self.vpu_peer = None;
        self.continuity_hid_peer = false;
        self.carplay_focus_grace_until_ms = None;
        self.last_remote_screen_owner = None;
        let _ = self.modes.on_carplay_disconnected();
        self.showing_carplay = false;
    }

    fn reconcile_event(
        &mut self,
        ev: &ContinuityEvent,
        now_ms: u64,
    ) -> Result<(), ContinuityIpcError> {
        match ev {
            ContinuityEvent::Hello { .. } => {
                self.continuity_hid_peer = true;
                let cmd = self.night_sync.on_carplay_connected();
                self.send_command(now_ms, cmd)?;
                if let Some((label, icons)) = self.oem_icons_config.clone() {
                    self.send_command(now_ms, ContinuityCommand::SetOemIcons { label, icons })?;
                }
            }
            ContinuityEvent::SessionState { connected, .. } => {
                if *connected {
                    let eff = self.modes.on_carplay_connected();
                    self.apply_mode_effects(&eff, now_ms)?;
                } else {
                    let eff = self.modes.on_carplay_disconnected();
                    self.apply_mode_effects(&eff, now_ms)?;
                    self.carplay_focus_grace_until_ms = None;
                    self.last_remote_screen_owner = None;
                }
            }
            ContinuityEvent::NightModeAck { enabled } => {
                self.last_night_ack = Some(*enabled);
            }
            ContinuityEvent::ModesChanged { snapshot } => {
                self.reconcile_remote_snapshot(snapshot, now_ms)?;
            }
            ContinuityEvent::CallState { call } => {
                self.call_timer.update(call, now_ms);
            }
            _ => {}
        }
        Ok(())
    }

    /// Mirrors `crates/greenlight-daemon/src/subsystems.rs::reconcile_remote_mode_snapshot`:
    /// - Clears `carplay_focus_grace_until_ms` immediately upon `Controller` confirmation.
    /// - Ignores stale in-flight `Accessory` echoes during grace or duplicate `Accessory` snapshots.
    /// - Never echoes redundant `ChangeModes` back to the receiver on a remote OEM Return Icon tap!
    fn reconcile_remote_snapshot(
        &mut self,
        snap: &ModeStateSnapshot,
        now_ms: u64,
    ) -> Result<(), ContinuityIpcError> {
        if snap.carplay_connected && !self.modes.carplay_connected() {
            let eff = self.modes.on_carplay_connected();
            self.apply_mode_effects(&eff, now_ms)?;
        } else if !snap.carplay_connected && self.modes.carplay_connected() {
            let eff = self.modes.on_carplay_disconnected();
            self.apply_mode_effects(&eff, now_ms)?;
            self.carplay_focus_grace_until_ms = None;
            self.last_remote_screen_owner = None;
            return Ok(());
        }

        let prev_remote_screen = self.last_remote_screen_owner;
        self.last_remote_screen_owner = Some(snap.screen_permanent_owner);
        if snap.screen_permanent_owner == Entity::Controller {
            self.carplay_focus_grace_until_ms = None;
        }

        let mut req = ModeChangeRequest::default();
        if snap.screen_permanent_owner != self.modes.screen_permanent_owner() {
            let allow_take = match snap.screen_permanent_owner {
                Entity::Controller => true,
                Entity::Accessory => {
                    let in_grace = self
                        .carplay_focus_grace_until_ms
                        .is_some_and(|until| now_ms < until);
                    !in_grace && prev_remote_screen != Some(Entity::Accessory)
                }
            };
            if allow_take {
                req.screen = Some(ResourceTransfer {
                    transfer: ModeTransferType::Take,
                    entity: snap.screen_permanent_owner,
                    reason: None,
                    take_constraint: Some(ResourceConstraint::Anytime),
                    borrow_constraint: Some(ResourceConstraint::Anytime),
                });
            }
        }
        if snap.main_audio_permanent_owner != self.modes.main_audio_permanent_owner() {
            req.main_audio = Some(ResourceTransfer {
                transfer: ModeTransferType::Take,
                entity: snap.main_audio_permanent_owner,
                reason: None,
                take_constraint: Some(ResourceConstraint::Anytime),
                borrow_constraint: Some(ResourceConstraint::Anytime),
            });
        }
        if snap.turn_by_turn != self.modes.turn_by_turn_owner() {
            req.turn_by_turn = Some(snap.turn_by_turn);
        }
        if snap.phone_call != self.modes.phone_call_owner() {
            req.phone_call = Some(snap.phone_call);
        }
        if snap.speech != self.modes.speech_state() {
            req.speech = Some(snap.speech);
        }

        let effects = self.modes.apply_remote_mode_change(&req);
        // Remote mode updates MUST NOT echo ChangeModes back to the receiver.
        for eff in &effects {
            if matches!(eff, ModeEffect::SendModeChange(_)) {
                self.redundant_mode_echoes = self.redundant_mode_echoes.saturating_add(1);
            }
        }
        self.apply_mode_effects(&effects, now_ms)?;
        Ok(())
    }

    fn apply_mode_effects(
        &mut self,
        effects: &[ModeEffect],
        now_ms: u64,
    ) -> Result<(), ContinuityIpcError> {
        for eff in effects {
            match eff {
                ModeEffect::FocusCarPlayScreen => {
                    if !self.modes.is_reverse_active() {
                        self.showing_carplay = true;
                        self.showing_reverse = false;
                    }
                }
                ModeEffect::ShowNativeScreen | ModeEffect::ReturnToNativeHome => {
                    if !self.modes.is_reverse_active() {
                        self.showing_carplay = false;
                    }
                }
                ModeEffect::ShowReverseCamera => {
                    self.showing_reverse = true;
                    self.showing_carplay = false;
                }
                ModeEffect::RequestCarPlayKeyframe if self.continuity_peer.is_some() => {
                    self.send_command(now_ms, ContinuityCommand::RequestKeyframe)?;
                }
                ModeEffect::SendModeChange(req) if self.continuity_peer.is_some() => {
                    self.send_command(
                        now_ms,
                        ContinuityCommand::ChangeModes {
                            request: req.clone(),
                        },
                    )?;
                }
                _ => {}
            }
        }
        Ok(())
    }
}

#[cfg(unix)]
impl Drop for ConformanceHost {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.continuity_path);
        let _ = std::fs::remove_file(&self.vpu_path);
    }
}
