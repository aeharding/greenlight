//! Bluetooth RFCOMM Wi-Fi Projection Bootstrap Protocol (WPP) for Wireless Android Auto.
//!
//! Wire format verified against Android phones (Pixel 7a / Gearhead) on Mazda Gen-1:
//! - BT SDP / RFCOMM UUID: `4de17a00-52cb-11e6-bdf4-0800200c9a66`
//! - Frame layout (big-endian, raw RFCOMM stream):
//!   `[0..2] payload_len: u16 BE` (<= 512 bytes)
//!   `[2..4] msg_id: u16 BE`
//!   `[4..]  protobuf payload`
//! - Handshake flow:
//!   1. HU connects/accepts RFCOMM once AP & TCP `:5277` are ready, blocks peer A2DP/AVDTP
//!      (keeping BT HFP alive for voice calls!), and immediately sends `WifiStartRequest (1)`.
//!   2. Phone sends `WifiVersionRequest (4)` -> HU replies `WifiVersionResponse (5)` (`1.1`, status `0`).
//!   3. Phone sends `WifiInfoRequest (2)` -> HU replies `WifiInfoResponse (3)` with SSID, passphrase,
//!      BSSID (`wlan0` MAC), `security_mode = 8` (`WPA2_PERSONAL`), `access_point_type = 0` (`STATIC`).
//!   4. Phone joins the HU AP, optionally reports `WifiStartResponse (7)` / `WifiConnectStatus (6)`,
//!      and opens TCP to `<ip_address>:5277`.

use crate::proto::{ProtoError, ProtoReader, ProtoWriter};
use serde::{Deserialize, Serialize};
use std::fmt;

/// Official Wireless Android Auto Bluetooth RFCOMM SDP Service UUID.
pub const WPP_RFCOMM_UUID: &str = "4de17a00-52cb-11e6-bdf4-0800200c9a66";
/// Default head-unit TCP projection server port.
pub const AAP_TCP_PORT: u16 = 5277;
/// Maximum allowed WPP RFCOMM protobuf payload size (defensive cap).
pub const MAX_WPP_PAYLOAD: usize = 512;

pub const WPP_MSG_WIFI_START_REQUEST: u16 = 1;
pub const WPP_MSG_WIFI_INFO_REQUEST: u16 = 2;
pub const WPP_MSG_WIFI_INFO_RESPONSE: u16 = 3;
pub const WPP_MSG_WIFI_VERSION_REQUEST: u16 = 4;
pub const WPP_MSG_WIFI_VERSION_RESPONSE: u16 = 5;
pub const WPP_MSG_WIFI_CONNECT_STATUS: u16 = 6;
pub const WPP_MSG_WIFI_START_RESPONSE: u16 = 7;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u32)]
pub enum WifiSecurityMode {
    Unknown = 0,
    Open = 1,
    Wep64 = 2,
    Wep128 = 3,
    WpaPersonal = 4,
    Wpa2Personal = 8,
    WpaWpa2Personal = 12,
    Wpa3Personal = 20,
}

impl WifiSecurityMode {
    pub fn from_wire(v: u32) -> Self {
        match v {
            1 => Self::Open,
            2 => Self::Wep64,
            3 => Self::Wep128,
            4 => Self::WpaPersonal,
            8 => Self::Wpa2Personal,
            12 => Self::WpaWpa2Personal,
            20 => Self::Wpa3Personal,
            _ => Self::Unknown,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u32)]
pub enum AccessPointType {
    Static = 0,
    Dynamic = 1,
}

impl AccessPointType {
    pub fn from_wire(v: u32) -> Self {
        match v {
            1 => Self::Dynamic,
            _ => Self::Static,
        }
    }
}

/// AP credentials & TCP endpoint advertised over BT RFCOMM to bootstrap Wireless AA.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WifiApConfig {
    pub ip_address: String,
    pub port: u16,
    pub ssid: String,
    pub passphrase: String,
    /// Uppercase colon-delimited BSSID (`AA:BB:CC:DD:EE:FF`, `wlan0` MAC).
    pub bssid: String,
    pub security_mode: WifiSecurityMode,
    pub ap_type: AccessPointType,
}

impl WifiApConfig {
    pub fn mazda_default(ssid: impl Into<String>, passphrase: impl Into<String>, bssid: impl Into<String>) -> Self {
        Self {
            ip_address: "192.168.100.1".into(),
            port: AAP_TCP_PORT,
            ssid: ssid.into(),
            passphrase: passphrase.into(),
            bssid: bssid.into().to_ascii_uppercase(),
            security_mode: WifiSecurityMode::Wpa2Personal,
            ap_type: AccessPointType::Static,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WppMessage {
    WifiStartRequest {
        ip_address: String,
        port: u16,
    },
    WifiInfoRequest,
    WifiInfoResponse {
        ssid: String,
        passphrase: String,
        bssid: String,
        security_mode: WifiSecurityMode,
        ap_type: AccessPointType,
    },
    WifiVersionRequest,
    WifiVersionResponse {
        major: u32,
        minor: u32,
        status: u32,
    },
    WifiConnectStatus {
        status: i32,
    },
    WifiStartResponse {
        ip_address: String,
        port: u16,
        status: i32,
    },
    Unknown {
        msg_id: u16,
        payload: Vec<u8>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WppError {
    PayloadTooLarge(usize),
    Proto(ProtoError),
}

impl fmt::Display for WppError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::PayloadTooLarge(n) => write!(f, "WPP RFCOMM payload too large ({n} > {MAX_WPP_PAYLOAD})"),
            Self::Proto(e) => write!(f, "WPP protobuf error: {e}"),
        }
    }
}

impl std::error::Error for WppError {}

impl From<ProtoError> for WppError {
    fn from(e: ProtoError) -> Self {
        Self::Proto(e)
    }
}

impl WppMessage {
    pub fn msg_id(&self) -> u16 {
        match self {
            Self::WifiStartRequest { .. } => WPP_MSG_WIFI_START_REQUEST,
            Self::WifiInfoRequest => WPP_MSG_WIFI_INFO_REQUEST,
            Self::WifiInfoResponse { .. } => WPP_MSG_WIFI_INFO_RESPONSE,
            Self::WifiVersionRequest => WPP_MSG_WIFI_VERSION_REQUEST,
            Self::WifiVersionResponse { .. } => WPP_MSG_WIFI_VERSION_RESPONSE,
            Self::WifiConnectStatus { .. } => WPP_MSG_WIFI_CONNECT_STATUS,
            Self::WifiStartResponse { .. } => WPP_MSG_WIFI_START_RESPONSE,
            Self::Unknown { msg_id, .. } => *msg_id,
        }
    }

    pub fn encode_payload(&self) -> Vec<u8> {
        let mut w = ProtoWriter::new();
        match self {
            Self::WifiStartRequest { ip_address, port } => {
                w.write_string(1, ip_address);
                w.write_uint32(2, u32::from(*port));
            }
            Self::WifiInfoRequest | Self::WifiVersionRequest => {}
            Self::WifiInfoResponse {
                ssid,
                passphrase,
                bssid,
                security_mode,
                ap_type,
            } => {
                w.write_string(1, ssid);
                w.write_string(2, passphrase);
                w.write_string(3, bssid);
                w.write_uint32(4, *security_mode as u32);
                w.write_uint32(5, *ap_type as u32);
            }
            Self::WifiVersionResponse {
                major,
                minor,
                status,
            } => {
                w.write_uint32(1, *major);
                w.write_uint32(2, *minor);
                w.write_uint32(3, *status);
            }
            Self::WifiConnectStatus { status } => {
                w.write_int32(1, *status);
            }
            Self::WifiStartResponse {
                ip_address,
                port,
                status,
            } => {
                if !ip_address.is_empty() {
                    w.write_string(1, ip_address);
                }
                if *port != 0 {
                    w.write_uint32(2, u32::from(*port));
                }
                w.write_int32(3, *status);
            }
            Self::Unknown { payload, .. } => return payload.clone(),
        }
        w.into_bytes()
    }

    /// Encode complete RFCOMM frame `[u16 BE len][u16 BE msg_id][payload]`.
    pub fn encode_frame(&self) -> Result<Vec<u8>, WppError> {
        let payload = self.encode_payload();
        if payload.len() > MAX_WPP_PAYLOAD {
            return Err(WppError::PayloadTooLarge(payload.len()));
        }
        let mut out = Vec::with_capacity(4 + payload.len());
        out.extend_from_slice(&(payload.len() as u16).to_be_bytes());
        out.extend_from_slice(&self.msg_id().to_be_bytes());
        out.extend_from_slice(&payload);
        Ok(out)
    }

    pub fn decode_payload(msg_id: u16, payload: &[u8]) -> Result<Self, WppError> {
        let mut r = ProtoReader::new(payload);
        match msg_id {
            WPP_MSG_WIFI_START_REQUEST => {
                let mut ip_address = String::new();
                let mut port = AAP_TCP_PORT;
                while let Some((f, v)) = r.next_field()? {
                    match f {
                        1 => ip_address = v.as_str(f)?.to_owned(),
                        2 => port = v.as_u32(f)? as u16,
                        _ => {}
                    }
                }
                Ok(Self::WifiStartRequest { ip_address, port })
            }
            WPP_MSG_WIFI_INFO_REQUEST => Ok(Self::WifiInfoRequest),
            WPP_MSG_WIFI_INFO_RESPONSE => {
                let mut ssid = String::new();
                let mut passphrase = String::new();
                let mut bssid = String::new();
                let mut security_mode = WifiSecurityMode::Unknown;
                let mut ap_type = AccessPointType::Static;
                while let Some((f, v)) = r.next_field()? {
                    match f {
                        1 => ssid = v.as_str(f)?.to_owned(),
                        2 => passphrase = v.as_str(f)?.to_owned(),
                        3 => bssid = v.as_str(f)?.to_owned(),
                        4 => security_mode = WifiSecurityMode::from_wire(v.as_u32(f)?),
                        5 => ap_type = AccessPointType::from_wire(v.as_u32(f)?),
                        _ => {}
                    }
                }
                Ok(Self::WifiInfoResponse {
                    ssid,
                    passphrase,
                    bssid,
                    security_mode,
                    ap_type,
                })
            }
            WPP_MSG_WIFI_VERSION_REQUEST => Ok(Self::WifiVersionRequest),
            WPP_MSG_WIFI_VERSION_RESPONSE => {
                let (mut major, mut minor, mut status) = (0, 0, 0);
                while let Some((f, v)) = r.next_field()? {
                    match f {
                        1 => major = v.as_u32(f)?,
                        2 => minor = v.as_u32(f)?,
                        3 => status = v.as_u32(f)?,
                        _ => {}
                    }
                }
                Ok(Self::WifiVersionResponse {
                    major,
                    minor,
                    status,
                })
            }
            WPP_MSG_WIFI_CONNECT_STATUS => {
                let mut status = 0;
                while let Some((f, v)) = r.next_field()? {
                    if f == 1 {
                        status = v.as_i32(f)?;
                    }
                }
                Ok(Self::WifiConnectStatus { status })
            }
            WPP_MSG_WIFI_START_RESPONSE => {
                let mut ip_address = String::new();
                let mut port = 0u16;
                let mut status = 0i32;
                while let Some((f, v)) = r.next_field()? {
                    match f {
                        1 => ip_address = v.as_str(f)?.to_owned(),
                        2 => port = v.as_u32(f)? as u16,
                        3 => status = v.as_i32(f)?,
                        _ => {}
                    }
                }
                Ok(Self::WifiStartResponse {
                    ip_address,
                    port,
                    status,
                })
            }
            other => Ok(Self::Unknown {
                msg_id: other,
                payload: payload.to_vec(),
            }),
        }
    }
}

/// Streaming RFCOMM frame decoder tolerating arbitrary partial reads.
#[derive(Debug, Default)]
pub struct WppFrameDecoder {
    buf: Vec<u8>,
}

impl WppFrameDecoder {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(256),
        }
    }

    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }

    pub fn next_message(&mut self) -> Result<Option<WppMessage>, WppError> {
        if self.buf.len() < 4 {
            return Ok(None);
        }
        let payload_len = u16::from_be_bytes([self.buf[0], self.buf[1]]) as usize;
        let msg_id = u16::from_be_bytes([self.buf[2], self.buf[3]]);
        if payload_len > MAX_WPP_PAYLOAD {
            self.buf.clear();
            return Err(WppError::PayloadTooLarge(payload_len));
        }
        if self.buf.len() < 4 + payload_len {
            return Ok(None);
        }
        let msg = WppMessage::decode_payload(msg_id, &self.buf[4..4 + payload_len])?;
        self.buf.drain(..4 + payload_len);
        Ok(Some(msg))
    }
}

/// Side-effect directives emitted by the sans-I/O WPP bootstrap state machine.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WppAction {
    /// Transmit raw bytes over the peer BT RFCOMM socket.
    SendRfcomm(Vec<u8>),
    /// Block inbound BT A2DP/AVDTP for this peer while keeping BT HFP eSCO alive
    /// (prevents Android `PhonePolicy` from reconnecting A2DP 0.5–1.3 s after AA start).
    ConfigureBtCoex {
        block_a2dp_avdtp: bool,
        keep_hfp_alive: bool,
    },
    /// Phone requested & received AP credentials and is expected to connect to TCP `:5277`.
    AwaitingTcpConnection { ip_address: String, port: u16 },
    /// Phone reported Wi-Fi connection status (`0 == success`).
    PeerConnectStatus(i32),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WppState {
    Idle,
    StartSent,
    VersionNegotiated,
    CredentialsSent,
    PeerConnected,
}

/// Sans-I/O Wireless Android Auto BT RFCOMM bootstrap state machine.
pub struct WppBootstrapSession {
    ap: WifiApConfig,
    ap_ready: bool,
    state: WppState,
    decoder: WppFrameDecoder,
}

impl WppBootstrapSession {
    pub fn new(ap: WifiApConfig, ap_ready: bool) -> Self {
        Self {
            ap,
            ap_ready,
            state: WppState::Idle,
            decoder: WppFrameDecoder::new(),
        }
    }

    pub fn state(&self) -> WppState {
        self.state
    }

    pub fn set_ap_ready(&mut self, ready: bool) {
        self.ap_ready = ready;
    }

    /// Call immediately when the peer BT RFCOMM channel connects.
    pub fn on_rfcomm_connected(&mut self) -> Result<Vec<WppAction>, WppError> {
        let mut actions = vec![WppAction::ConfigureBtCoex {
            block_a2dp_avdtp: true,
            keep_hfp_alive: true,
        }];
        if self.ap_ready {
            let frame = WppMessage::WifiStartRequest {
                ip_address: self.ap.ip_address.clone(),
                port: self.ap.port,
            }
            .encode_frame()?;
            self.state = WppState::StartSent;
            actions.push(WppAction::SendRfcomm(frame));
        }
        Ok(actions)
    }

    /// Feed raw bytes received over BT RFCOMM and collect outgoing WPP actions.
    pub fn feed_rfcomm(&mut self, bytes: &[u8]) -> Result<Vec<WppAction>, WppError> {
        self.decoder.push(bytes);
        let mut actions = Vec::new();
        while let Some(msg) = self.decoder.next_message()? {
            match msg {
                WppMessage::WifiVersionRequest => {
                    let frame = WppMessage::WifiVersionResponse {
                        major: 1,
                        minor: 1,
                        status: 0,
                    }
                    .encode_frame()?;
                    self.state = WppState::VersionNegotiated;
                    actions.push(WppAction::SendRfcomm(frame));
                }
                WppMessage::WifiInfoRequest => {
                    if self.ap_ready {
                        let frame = WppMessage::WifiInfoResponse {
                            ssid: self.ap.ssid.clone(),
                            passphrase: self.ap.passphrase.clone(),
                            bssid: self.ap.bssid.clone(),
                            security_mode: self.ap.security_mode,
                            ap_type: self.ap.ap_type,
                        }
                        .encode_frame()?;
                        self.state = WppState::CredentialsSent;
                        actions.push(WppAction::SendRfcomm(frame));
                        actions.push(WppAction::AwaitingTcpConnection {
                            ip_address: self.ap.ip_address.clone(),
                            port: self.ap.port,
                        });
                    }
                }
                WppMessage::WifiConnectStatus { status } => {
                    if status == 0 {
                        self.state = WppState::PeerConnected;
                    }
                    actions.push(WppAction::PeerConnectStatus(status));
                }
                WppMessage::WifiStartResponse { status, .. }
                    if status == 0 && self.state == WppState::CredentialsSent =>
                {
                    self.state = WppState::PeerConnected;
                }
                _ => {}
            }
        }
        Ok(actions)
    }
}
