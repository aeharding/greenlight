//! Sans-I/O Wireless Android Auto (AAP) Session Engine & `ProjectionProvider` Implementation.
//!
//! Orchestrates the complete AAP protocol lifecycle over raw byte slices (`feed_tcp` /
//! `take_tx_bytes`) so the engine is 100% deterministic, hardware-agnostic, and directly
//! testable against a simulated Android phone without sockets or kernel dependencies.

use crate::channels::{
    AAP_VERSION_MAJOR, AAP_VERSION_MINOR, AudioFocusRequestType, AudioFocusState,
    CH_AUDIO_GUIDANCE, CH_AUDIO_MEDIA, CH_AUDIO_SYSTEM, CH_CONTROL, CH_INPUT, CH_MIC_INPUT,
    CH_NAV_STATUS, CH_SENSOR, CH_VIDEO, CTRL_AUDIO_FOCUS_NOTIFICATION, CTRL_AUDIO_FOCUS_REQUEST,
    CTRL_AUTH_COMPLETE, CTRL_BYEBYE_REQUEST, CTRL_BYEBYE_RESPONSE, CTRL_CHANNEL_OPEN_REQUEST,
    CTRL_CHANNEL_OPEN_RESPONSE, CTRL_NAV_FOCUS_REQUEST, CTRL_NAV_FOCUS_RESPONSE,
    CTRL_PING_REQUEST, CTRL_PING_RESPONSE, CTRL_SERVICE_DISCOVERY_REQUEST,
    CTRL_SERVICE_DISCOVERY_RESPONSE, CTRL_SSL_HANDSHAKE, CTRL_VERSION_REQUEST,
    CTRL_VERSION_RESPONSE, HeadUnitProfile, NavClusterState, SENSOR_EVENT_INDICATION,
    SENSOR_START_REQUEST, SENSOR_START_RESPONSE, SensorType, VehicleSensorSnapshot,
    decode_audio_focus_request, decode_channel_open_request, decode_ping_timestamp,
    decode_sensor_start_request, decode_version_response, encode_audio_focus_notification,
    encode_auth_complete, encode_byebye, encode_channel_open_response, encode_nav_focus_response,
    encode_ping_timestamp, encode_sensor_start_response, encode_version_pair,
};
use crate::frame::{
    AapCipher, AapDeframer, AapMessage, FrameError, MAX_FRAME_PAYLOAD, TlsFramePolicy,
};
use crate::input::{
    AaInputEncoder, INPUT_BINDING_REQUEST, INPUT_BINDING_RESPONSE, INPUT_EVENT_INDICATION,
    MAZDA_SUPPORTED_KEYCODES,
};
use crate::switcher::{ManagedProjectionProvider, ProjectionFocusMode};
use crate::tcp_tuning::is_tls_clock_valid;
use crate::video::{
    AaVideoChannel, MEDIA_ACK_INDICATION, MEDIA_DATA, MEDIA_DATA_WITH_TIMESTAMP,
    MEDIA_SETUP_REQUEST, MEDIA_SETUP_RESPONSE, MEDIA_START_INDICATION, MEDIA_STOP_INDICATION,
    VideoFocusMode, VideoSink, decode_media_start, encode_media_ack, encode_media_setup_response,
};
use greenlight_hal::{
    AudioCommand, AudioStream, CarCommand, HalError, HudCommand, InputEvent, ProjectionKind,
    ProjectionProvider, VehicleEvent,
};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// Hard bound on queued outbound AAP bytes (512 KiB) to prevent TX amplification OOM.
pub const MAX_TX_QUEUE_BYTES: usize = 512 * 1024;
/// Hard bound on queued outbound HAL commands before daemon drain.
pub const MAX_PENDING_HAL_CMDS: usize = 128;

/// Hardware-agnostic PCM audio sink contract for Android Auto Media / Guidance / System streams.
pub trait AudioSink: Send {
    fn on_audio_setup(&mut self, _channel: u8) {}
    fn on_audio_start(&mut self, _channel: u8, _session_id: i32) {}
    fn on_audio_pcm(&mut self, _channel: u8, _timestamp_us: Option<u64>, _pcm: &[u8]) {}
    fn on_audio_stop(&mut self, _channel: u8) {}
}

/// No-op PCM audio sink useful for video-only bring-up or unit tests.
#[derive(Debug, Default)]
pub struct NullAudioSink;
impl AudioSink for NullAudioSink {}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AaSessionState {
    Disconnected,
    VersionNegotiating,
    TlsHandshaking,
    AwaitingServiceDiscovery,
    Running,
    Closing,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AaEvent {
    VersionNegotiated { major: u16, minor: u16 },
    TlsEstablished,
    ServiceDiscoveryCompleted,
    ChannelOpened(u8),
    AudioFocusChanged { state: AudioFocusState, cmd: Option<AudioCommand> },
    HudUpdate(HudCommand),
    PeerByeBye,
    Disconnected,
}

#[derive(Debug)]
pub enum AaError {
    ClockNotSynced(u64),
    Frame(FrameError),
    VersionMismatch { major: u16, minor: u16, status: u16 },
    Protocol(String),
    Io(std::io::Error),
}

impl fmt::Display for AaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ClockNotSynced(ts) => write!(
                f,
                "system clock ({ts}s) is pre-2020; cannot validate Android Auto TLS certificates"
            ),
            Self::Frame(e) => write!(f, "AAP framing error: {e}"),
            Self::VersionMismatch {
                major,
                minor,
                status,
            } => write!(f, "AAP version mismatch ({major}.{minor}, status={status})"),
            Self::Protocol(msg) => write!(f, "AAP protocol error: {msg}"),
            Self::Io(e) => write!(f, "AAP sink I/O error: {e}"),
        }
    }
}

impl std::error::Error for AaError {}

impl From<FrameError> for AaError {
    fn from(e: FrameError) -> Self {
        Self::Frame(e)
    }
}

impl From<std::io::Error> for AaError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

/// Pure-Rust sans-I/O Wireless Android Auto protocol session.
pub struct AaSession<C: AapCipher, V: VideoSink, A: AudioSink = NullAudioSink> {
    profile: HeadUnitProfile,
    cipher: C,
    video_sink: V,
    audio_sink: A,
    state: AaSessionState,
    deframer: AapDeframer,
    tx_queue: Vec<u8>,
    open_channels: BTreeSet<u8>,
    subscribed_sensors: BTreeSet<SensorType>,
    sensors: VehicleSensorSnapshot,
    video: AaVideoChannel,
    audio_sessions: BTreeMap<u8, i32>,
    input: AaInputEncoder,
    nav_cluster: NavClusterState,
    hud_published: bool,
    audio_focus: AudioFocusState,
    owned_audio_streams: Vec<AudioStream>,
    focus_mode: ProjectionFocusMode,
    pending_hal_cmds: Vec<CarCommand>,
    input_seq_us: u64,
    last_ping_sent_ms: Option<u64>,
    last_pong_rx_ms: Option<u64>,
    ping_seq: u64,
}

fn focus_mode_to_video_mode(mode: ProjectionFocusMode) -> VideoFocusMode {
    match mode {
        ProjectionFocusMode::Active => VideoFocusMode::Projected,
        ProjectionFocusMode::BackgroundWarm => VideoFocusMode::Native,
        ProjectionFocusMode::ReverseTransient => VideoFocusMode::NativeTransient,
    }
}

impl<C: AapCipher, V: VideoSink, A: AudioSink> AaSession<C, V, A> {
    pub fn new(profile: HeadUnitProfile, cipher: C, video_sink: V, audio_sink: A) -> Self {
        let input = AaInputEncoder::new(profile.width, profile.height);
        let mut deframer = AapDeframer::new();
        deframer.set_tls_policy(TlsFramePolicy::PreTlsControlOnly);
        Self {
            profile,
            cipher,
            video_sink,
            audio_sink,
            state: AaSessionState::Disconnected,
            deframer,
            tx_queue: Vec::with_capacity(4096),
            open_channels: BTreeSet::new(),
            subscribed_sensors: BTreeSet::new(),
            sensors: VehicleSensorSnapshot::default(),
            video: AaVideoChannel::new(),
            audio_sessions: BTreeMap::new(),
            input,
            nav_cluster: NavClusterState::default(),
            hud_published: false,
            audio_focus: AudioFocusState::Loss,
            owned_audio_streams: Vec::new(),
            focus_mode: ProjectionFocusMode::BackgroundWarm,
            pending_hal_cmds: Vec::new(),
            input_seq_us: 1_000,
            last_ping_sent_ms: None,
            last_pong_rx_ms: None,
            ping_seq: 0,
        }
    }

    pub fn state(&self) -> AaSessionState {
        self.state
    }

    pub fn is_running(&self) -> bool {
        self.state == AaSessionState::Running
    }

    pub fn open_channels(&self) -> &BTreeSet<u8> {
        &self.open_channels
    }

    pub fn video_channel(&self) -> &AaVideoChannel {
        &self.video
    }

    pub fn video_sink(&self) -> &V {
        &self.video_sink
    }

    pub fn video_sink_mut(&mut self) -> &mut V {
        &mut self.video_sink
    }

    pub fn audio_sink(&self) -> &A {
        &self.audio_sink
    }

    pub fn audio_focus(&self) -> AudioFocusState {
        self.audio_focus
    }

    pub fn owned_audio_streams(&self) -> &[AudioStream] {
        &self.owned_audio_streams
    }

    fn record_owned_audio_stream(&mut self, stream: AudioStream) {
        if !self.owned_audio_streams.contains(&stream) {
            self.owned_audio_streams.push(stream);
        }
    }

    pub fn focus_mode(&self) -> ProjectionFocusMode {
        self.focus_mode
    }

    pub fn sensors(&self) -> &VehicleSensorSnapshot {
        &self.sensors
    }

    pub fn has_held_inputs(&self) -> bool {
        self.input.has_held_inputs()
    }

    /// Take all pending encoded AAP wire bytes ready to write to TCP `:5277`.
    pub fn take_tx_bytes(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_queue)
    }

    /// Drain HAL commands (`AudioCommand` / `HudCommand`) emitted by AAP control/nav messages.
    pub fn drain_hal_commands(&mut self) -> Vec<CarCommand> {
        std::mem::take(&mut self.pending_hal_cmds)
    }

    fn push_hal_cmd(&mut self, cmd: CarCommand) {
        if self.pending_hal_cmds.len() >= MAX_PENDING_HAL_CMDS {
            // Retain bounded queue by dropping oldest non-safety command
            self.pending_hal_cmds.remove(0);
        }
        self.pending_hal_cmds.push(cmd);
    }

    fn enqueue_msg(
        &mut self,
        channel: u8,
        is_control: bool,
        encrypted: bool,
        msg_type: u16,
        payload: Vec<u8>,
    ) -> Result<(), AaError> {
        let msg = AapMessage::new(channel, is_control, encrypted, msg_type, payload);
        let wire = msg.encode_frames(
            if encrypted {
                Some(&mut self.cipher as &mut dyn AapCipher)
            } else {
                None
            },
            MAX_FRAME_PAYLOAD,
        )?;
        if self.tx_queue.len().saturating_add(wire.len()) > MAX_TX_QUEUE_BYTES {
            return Err(AaError::Protocol(format!(
                "AAP tx_queue overflow ({} + {} > {MAX_TX_QUEUE_BYTES})",
                self.tx_queue.len(),
                wire.len()
            )));
        }
        self.tx_queue.extend_from_slice(&wire);
        Ok(())
    }

    /// Send an encrypted AAP `CTRL_PING_REQUEST` keepalive probe and record `now_ms`.
    ///
    /// Preserves the timestamp of the *first* unacknowledged ping so repeated periodic probes
    /// cannot reset [`Self::is_keepalive_timed_out`] while a silent peer is dropping packets.
    pub fn send_ping(&mut self, now_ms: u64) -> Result<(), AaError> {
        if self.state != AaSessionState::Running {
            return Ok(());
        }
        self.ping_seq = self.ping_seq.saturating_add(1);
        let has_unacked_ping = match (self.last_ping_sent_ms, self.last_pong_rx_ms) {
            (Some(sent), Some(rx)) => rx < sent,
            (Some(_), None) => true,
            _ => false,
        };
        if !has_unacked_ping {
            self.last_ping_sent_ms = Some(now_ms);
        }
        self.enqueue_msg(
            CH_CONTROL,
            true,
            true,
            CTRL_PING_REQUEST,
            encode_ping_timestamp(self.ping_seq),
        )
    }

    /// Returns `true` if a keepalive ping has gone unanswered past `timeout_ms` (silent Wi-Fi drop).
    pub fn is_keepalive_timed_out(&self, now_ms: u64, timeout_ms: u64) -> bool {
        let Some(sent_ms) = self.last_ping_sent_ms else {
            return false;
        };
        let acked = self.last_pong_rx_ms.is_some_and(|rx| rx >= sent_ms);
        !acked && now_ms.saturating_sub(sent_ms) >= timeout_ms
    }

    /// Start the AAP handshake on a newly accepted TCP `:5277` connection.
    /// Validates `unix_secs` against the 2020 TLS wall-clock gate before transmitting
    /// `CTRL_VERSION_REQUEST` (`1.7`).
    pub fn on_tcp_connected(&mut self, unix_secs: u64) -> Result<(), AaError> {
        if !is_tls_clock_valid(unix_secs) {
            return Err(AaError::ClockNotSynced(unix_secs));
        }
        self.cipher.reset();
        self.deframer.clear();
        self.deframer.set_tls_policy(TlsFramePolicy::PreTlsControlOnly);
        self.tx_queue.clear();
        self.open_channels.clear();
        self.subscribed_sensors.clear();
        self.audio_sessions.clear();
        self.video = AaVideoChannel::new();
        self.video.focus = focus_mode_to_video_mode(self.focus_mode);
        self.input = AaInputEncoder::new(self.profile.width, self.profile.height);
        self.nav_cluster = NavClusterState::default();
        self.hud_published = false;
        self.audio_focus = AudioFocusState::Loss;
        self.owned_audio_streams.clear();
        self.pending_hal_cmds.clear();
        self.last_ping_sent_ms = None;
        self.last_pong_rx_ms = None;
        self.state = AaSessionState::VersionNegotiating;
        let payload = encode_version_pair(AAP_VERSION_MAJOR, AAP_VERSION_MINOR);
        self.enqueue_msg(CH_CONTROL, true, false, CTRL_VERSION_REQUEST, payload)
    }

    /// Handle an unexpected TCP EOF/RST, Wi-Fi drop, or keepalive timeout cleanly:
    /// clears held inputs, stops video & all audio sinks, releases ONLY AA-owned audio streams,
    /// clears active HUD guidance, wipes TX/RX buffers, and resets cipher state.
    pub fn on_tcp_disconnected(&mut self) -> Vec<AaEvent> {
        let mut events = Vec::new();
        self.tx_queue.clear();
        self.deframer.clear();
        self.deframer.set_tls_policy(TlsFramePolicy::PreTlsControlOnly);
        self.cipher.reset();
        let _ = self.input.release_all_inputs(self.input_seq_us);
        self.finish_disconnect(&mut events);
        events.push(AaEvent::Disconnected);
        events
    }

    /// Feed raw bytes read from TCP `:5277` and return high-level `AaEvent`s produced.
    pub fn feed_tcp(&mut self, bytes: &[u8]) -> Result<Vec<AaEvent>, AaError> {
        if self.state == AaSessionState::Disconnected {
            return Err(AaError::Protocol(
                "cannot feed TCP bytes while AaSession is Disconnected".into(),
            ));
        }
        self.deframer.push_bytes(bytes)?;
        let mut events = Vec::new();
        loop {
            let cipher_opt = if self.cipher.is_established() {
                Some(&mut self.cipher as &mut dyn AapCipher)
            } else {
                None
            };
            let Some(msg) = self.deframer.next_message(cipher_opt)? else {
                break;
            };
            self.dispatch_message(msg, &mut events)?;
        }
        Ok(events)
    }

    fn dispatch_message(
        &mut self,
        msg: AapMessage,
        events: &mut Vec<AaEvent>,
    ) -> Result<(), AaError> {
        // Strict state-machine + TLS phase gating (prevents pre-TLS bypass & post-TLS downgrade!)
        match self.state {
            AaSessionState::Disconnected => {
                return Err(AaError::Protocol("message received while Disconnected".into()));
            }
            AaSessionState::VersionNegotiating => {
                if msg.channel != CH_CONTROL
                    || !msg.is_control
                    || msg.encrypted
                    || msg.msg_type != CTRL_VERSION_RESPONSE
                {
                    return Err(AaError::Protocol(format!(
                        "expected plaintext CTRL_VERSION_RESPONSE, got ch={} type=0x{:04X}",
                        msg.channel, msg.msg_type
                    )));
                }
                return self.handle_control_message(msg, events);
            }
            AaSessionState::TlsHandshaking => {
                if msg.channel != CH_CONTROL
                    || !msg.is_control
                    || msg.encrypted
                    || msg.msg_type != CTRL_SSL_HANDSHAKE
                {
                    return Err(AaError::Protocol(format!(
                        "expected plaintext CTRL_SSL_HANDSHAKE, got ch={} type=0x{:04X}",
                        msg.channel, msg.msg_type
                    )));
                }
                return self.handle_control_message(msg, events);
            }
            AaSessionState::AwaitingServiceDiscovery => {
                if !msg.encrypted
                    || msg.channel != CH_CONTROL
                    || !msg.is_control
                    || !matches!(
                        msg.msg_type,
                        CTRL_SERVICE_DISCOVERY_REQUEST
                            | CTRL_PING_REQUEST
                            | CTRL_PING_RESPONSE
                            | CTRL_BYEBYE_REQUEST
                            | CTRL_BYEBYE_RESPONSE
                    )
                {
                    return Err(AaError::Protocol(format!(
                        "unexpected message before ServiceDiscovery: ch={} type=0x{:04X}",
                        msg.channel, msg.msg_type
                    )));
                }
                return self.handle_control_message(msg, events);
            }
            AaSessionState::Closing => {
                if !msg.encrypted
                    || msg.channel != CH_CONTROL
                    || !matches!(msg.msg_type, CTRL_BYEBYE_REQUEST | CTRL_BYEBYE_RESPONSE)
                {
                    return Err(AaError::Protocol(format!(
                        "unexpected message while Closing: ch={} type=0x{:04X}",
                        msg.channel, msg.msg_type
                    )));
                }
                return self.handle_control_message(msg, events);
            }
            AaSessionState::Running => {
                if !msg.encrypted {
                    return Err(AaError::Protocol(format!(
                        "rejected plaintext message 0x{:04X} on channel {} while Running",
                        msg.msg_type, msg.channel
                    )));
                }
            }
        }

        if msg.channel == CH_CONTROL {
            return self.handle_control_message(msg, events);
        }

        // Control-flagged messages on non-zero channels handle `ChannelOpenRequest (0x0007)`
        if msg.is_control && msg.msg_type == CTRL_CHANNEL_OPEN_REQUEST {
            let (_prio, req_ch) = decode_channel_open_request(&msg.payload)
                .map_err(|e| AaError::Protocol(e.to_string()))?;
            if req_ch != 0 && req_ch != msg.channel {
                return Err(AaError::Protocol(format!(
                    "ChannelOpenRequest channel mismatch (header={}, payload={})",
                    msg.channel, req_ch
                )));
            }
            let ch = msg.channel;
            let supported = matches!(
                ch,
                CH_INPUT
                    | CH_SENSOR
                    | CH_VIDEO
                    | CH_AUDIO_MEDIA
                    | CH_AUDIO_GUIDANCE
                    | CH_AUDIO_SYSTEM
                    | CH_MIC_INPUT
                    | CH_NAV_STATUS
            );
            if supported {
                self.open_channels.insert(ch);
                events.push(AaEvent::ChannelOpened(ch));
            }
            self.enqueue_msg(
                ch,
                true,
                true,
                CTRL_CHANNEL_OPEN_RESPONSE,
                encode_channel_open_response(supported),
            )?;
            return Ok(());
        }

        // Enforce channel-open gate before dispatching ANY non-control service traffic!
        if !self.open_channels.contains(&msg.channel) {
            return Err(AaError::Protocol(format!(
                "message 0x{:04X} rejected on unopened channel {}",
                msg.msg_type, msg.channel
            )));
        }

        match msg.channel {
            CH_INPUT => {
                if msg.msg_type == INPUT_BINDING_REQUEST {
                    self.enqueue_msg(
                        CH_INPUT,
                        false,
                        true,
                        INPUT_BINDING_RESPONSE,
                        crate::input::encode_input_binding_response(true),
                    )?;
                }
            }
            CH_SENSOR => {
                if msg.msg_type == SENSOR_START_REQUEST {
                    let (sensor_opt, _interval) = decode_sensor_start_request(&msg.payload)
                        .map_err(|e| AaError::Protocol(e.to_string()))?;
                    let ok = sensor_opt.is_some();
                    self.enqueue_msg(
                        CH_SENSOR,
                        false,
                        true,
                        SENSOR_START_RESPONSE,
                        encode_sensor_start_response(ok),
                    )?;
                    if let Some(sensor) = sensor_opt {
                        self.subscribed_sensors.insert(sensor);
                        if let Some(ind) = self.sensors.encode_sensor_indication(sensor) {
                            self.enqueue_msg(CH_SENSOR, false, true, SENSOR_EVENT_INDICATION, ind)?;
                        }
                    }
                }
            }
            CH_VIDEO => {
                if let Some(tx) = self
                    .video
                    .on_message(msg.msg_type, &msg.payload, &mut self.video_sink)?
                {
                    self.enqueue_msg(CH_VIDEO, false, true, tx.msg_type, tx.payload)?;
                }
            }
            CH_AUDIO_MEDIA | CH_AUDIO_GUIDANCE | CH_AUDIO_SYSTEM => {
                self.handle_audio_channel(msg.channel, msg.msg_type, &msg.payload)?;
            }
            CH_NAV_STATUS => {
                if let Some(hud_cmd) = self
                    .nav_cluster
                    .on_message(msg.msg_type, &msg.payload)
                    .map_err(|e| AaError::Protocol(e.to_string()))?
                {
                    // Gate HUD publication strictly on foreground Active ownership!
                    if self.focus_mode == ProjectionFocusMode::Active {
                        self.hud_published = !matches!(hud_cmd, HudCommand::ClearHud);
                        self.push_hal_cmd(CarCommand::Hud(hud_cmd.clone()));
                        events.push(AaEvent::HudUpdate(hud_cmd));
                    }
                }
            }
            _ => {}
        }

        Ok(())
    }

    fn handle_control_message(
        &mut self,
        msg: AapMessage,
        events: &mut Vec<AaEvent>,
    ) -> Result<(), AaError> {
        match msg.msg_type {
            CTRL_VERSION_RESPONSE => {
                if self.state != AaSessionState::VersionNegotiating {
                    return Err(AaError::Protocol(format!(
                        "unexpected CTRL_VERSION_RESPONSE in state {:?}",
                        self.state
                    )));
                }
                let Some((major, minor, status)) = decode_version_response(&msg.payload) else {
                    return Err(AaError::Protocol("short VersionResponse".into()));
                };
                if status != 0 {
                    return Err(AaError::VersionMismatch {
                        major,
                        minor,
                        status,
                    });
                }
                events.push(AaEvent::VersionNegotiated { major, minor });
                self.state = AaSessionState::TlsHandshaking;
                let client_hello = self.cipher.step_handshake(&[])?;
                if !client_hello.is_empty() {
                    self.enqueue_msg(CH_CONTROL, true, false, CTRL_SSL_HANDSHAKE, client_hello)?;
                }
            }
            CTRL_SSL_HANDSHAKE => {
                if self.state != AaSessionState::TlsHandshaking {
                    return Err(AaError::Protocol(format!(
                        "unexpected CTRL_SSL_HANDSHAKE in state {:?}",
                        self.state
                    )));
                }
                let reply = self.cipher.step_handshake(&msg.payload)?;
                if !reply.is_empty() {
                    self.enqueue_msg(CH_CONTROL, true, false, CTRL_SSL_HANDSHAKE, reply)?;
                }
                if self.cipher.is_established() {
                    self.deframer
                        .set_tls_policy(TlsFramePolicy::PostTlsEncryptedOnly);
                    self.state = AaSessionState::AwaitingServiceDiscovery;
                    events.push(AaEvent::TlsEstablished);
                    self.enqueue_msg(
                        CH_CONTROL,
                        true,
                        false,
                        CTRL_AUTH_COMPLETE,
                        encode_auth_complete(true),
                    )?;
                }
            }
            CTRL_VERSION_REQUEST | CTRL_AUTH_COMPLETE => {
                return Err(AaError::Protocol(format!(
                    "unexpected control message 0x{:04X} from peer in state {:?}",
                    msg.msg_type, self.state
                )));
            }
            CTRL_SERVICE_DISCOVERY_REQUEST => {
                if self.state != AaSessionState::AwaitingServiceDiscovery {
                    return Err(AaError::Protocol(format!(
                        "unexpected ServiceDiscoveryRequest in state {:?}",
                        self.state
                    )));
                }
                let sdr = self
                    .profile
                    .encode_service_discovery_response(MAZDA_SUPPORTED_KEYCODES);
                self.enqueue_msg(CH_CONTROL, true, true, CTRL_SERVICE_DISCOVERY_RESPONSE, sdr)?;
                self.state = AaSessionState::Running;
                events.push(AaEvent::ServiceDiscoveryCompleted);
            }
            CTRL_PING_REQUEST => {
                let ts = decode_ping_timestamp(&msg.payload)
                    .map_err(|e| AaError::Protocol(e.to_string()))?;
                self.enqueue_msg(
                    CH_CONTROL,
                    true,
                    true,
                    CTRL_PING_RESPONSE,
                    encode_ping_timestamp(ts),
                )?;
            }
            CTRL_PING_RESPONSE => {
                let _ts = decode_ping_timestamp(&msg.payload)
                    .map_err(|e| AaError::Protocol(e.to_string()))?;
                self.last_pong_rx_ms = self.last_ping_sent_ms;
            }
            CTRL_NAV_FOCUS_REQUEST => {
                let grant_projected = self.focus_mode == ProjectionFocusMode::Active;
                self.enqueue_msg(
                    CH_CONTROL,
                    true,
                    true,
                    CTRL_NAV_FOCUS_RESPONSE,
                    encode_nav_focus_response(grant_projected),
                )?;
            }
            CTRL_AUDIO_FOCUS_REQUEST => {
                let req = decode_audio_focus_request(&msg.payload)
                    .map_err(|e| AaError::Protocol(e.to_string()))?;
                self.handle_audio_focus_request(req, events)?;
            }
            CTRL_BYEBYE_REQUEST => {
                let _ = self.release_all_inputs_now();
                self.enqueue_msg(CH_CONTROL, true, true, CTRL_BYEBYE_RESPONSE, Vec::new())?;
                self.finish_disconnect(events);
                events.push(AaEvent::PeerByeBye);
            }
            CTRL_BYEBYE_RESPONSE => {
                let _ = self.input.release_all_inputs(self.input_seq_us);
                self.finish_disconnect(events);
            }
            _ => {}
        }
        Ok(())
    }

    fn handle_audio_focus_request(
        &mut self,
        req: AudioFocusRequestType,
        events: &mut Vec<AaEvent>,
    ) -> Result<(), AaError> {
        let backgrounded = self.focus_mode != ProjectionFocusMode::Active;
        if backgrounded && req != AudioFocusRequestType::Release {
            // Never kill another active provider's (CarPlay's) Media focus when AA is backgrounded!
            self.audio_focus = AudioFocusState::LossTransient;
            self.enqueue_msg(
                CH_CONTROL,
                true,
                true,
                CTRL_AUDIO_FOCUS_NOTIFICATION,
                encode_audio_focus_notification(AudioFocusState::LossTransient, false),
            )?;
            events.push(AaEvent::AudioFocusChanged {
                state: AudioFocusState::LossTransient,
                cmd: None,
            });
            return Ok(());
        }

        match req {
            AudioFocusRequestType::Gain => {
                self.audio_focus = AudioFocusState::Gain;
                self.record_owned_audio_stream(AudioStream::Media);
                let cmd = AudioCommand::RequestFocus {
                    stream: AudioStream::Media,
                };
                self.enqueue_msg(
                    CH_CONTROL,
                    true,
                    true,
                    CTRL_AUDIO_FOCUS_NOTIFICATION,
                    encode_audio_focus_notification(AudioFocusState::Gain, false),
                )?;
                self.push_hal_cmd(CarCommand::Audio(cmd.clone()));
                events.push(AaEvent::AudioFocusChanged {
                    state: AudioFocusState::Gain,
                    cmd: Some(cmd),
                });
            }
            AudioFocusRequestType::GainTransient => {
                self.audio_focus = AudioFocusState::GainTransient;
                self.record_owned_audio_stream(AudioStream::Voice);
                let cmd = AudioCommand::RequestFocus {
                    stream: AudioStream::Voice,
                };
                self.enqueue_msg(
                    CH_CONTROL,
                    true,
                    true,
                    CTRL_AUDIO_FOCUS_NOTIFICATION,
                    encode_audio_focus_notification(AudioFocusState::GainTransient, false),
                )?;
                self.push_hal_cmd(CarCommand::Audio(cmd.clone()));
                events.push(AaEvent::AudioFocusChanged {
                    state: AudioFocusState::GainTransient,
                    cmd: Some(cmd),
                });
            }
            AudioFocusRequestType::GainTransientMayDuck => {
                self.audio_focus = AudioFocusState::GainTransientGuidanceOnly;
                self.record_owned_audio_stream(AudioStream::Navigation);
                let cmd = AudioCommand::RequestFocus {
                    stream: AudioStream::Navigation,
                };
                self.enqueue_msg(
                    CH_CONTROL,
                    true,
                    true,
                    CTRL_AUDIO_FOCUS_NOTIFICATION,
                    encode_audio_focus_notification(
                        AudioFocusState::GainTransientGuidanceOnly,
                        false,
                    ),
                )?;
                self.push_hal_cmd(CarCommand::Audio(cmd.clone()));
                events.push(AaEvent::AudioFocusChanged {
                    state: AudioFocusState::GainTransientGuidanceOnly,
                    cmd: Some(cmd),
                });
            }
            AudioFocusRequestType::Release => {
                self.audio_focus = AudioFocusState::Loss;
                self.enqueue_msg(
                    CH_CONTROL,
                    true,
                    true,
                    CTRL_AUDIO_FOCUS_NOTIFICATION,
                    encode_audio_focus_notification(AudioFocusState::Loss, false),
                )?;
                // Release EVERY stream owned by AA (Voice, Navigation, AND Media — zero ducking leak!)
                let owned = std::mem::take(&mut self.owned_audio_streams);
                let mut first_cmd = None;
                for stream in owned {
                    let cmd = AudioCommand::ReleaseFocus { stream };
                    if first_cmd.is_none() {
                        first_cmd = Some(cmd.clone());
                    }
                    self.push_hal_cmd(CarCommand::Audio(cmd));
                }
                events.push(AaEvent::AudioFocusChanged {
                    state: AudioFocusState::Loss,
                    cmd: first_cmd,
                });
            }
        }
        Ok(())
    }

    fn release_owned_audio_streams(&mut self) -> bool {
        if self.owned_audio_streams.is_empty() {
            return false;
        }
        let owned = std::mem::take(&mut self.owned_audio_streams);
        for stream in owned {
            self.push_hal_cmd(CarCommand::Audio(AudioCommand::ReleaseFocus { stream }));
        }
        true
    }

    fn finish_disconnect(&mut self, events: &mut Vec<AaEvent>) {
        self.state = AaSessionState::Disconnected;
        // Stop every open/active audio channel cleanly on the audio sink!
        let active_audio: Vec<u8> = self.audio_sessions.keys().copied().collect();
        for ch in active_audio {
            self.audio_sink.on_audio_stop(ch);
        }
        self.open_channels.clear();
        self.subscribed_sensors.clear();
        self.audio_sessions.clear();
        self.audio_focus = AudioFocusState::Loss;
        self.release_owned_audio_streams();
        self.video.streaming = false;
        self.video_sink.on_stream_stopped();
        if self.nav_cluster.active || self.hud_published {
            self.nav_cluster = NavClusterState::default();
            self.hud_published = false;
            self.push_hal_cmd(CarCommand::Hud(HudCommand::ClearHud));
            events.push(AaEvent::HudUpdate(HudCommand::ClearHud));
        }
    }

    fn handle_audio_channel(
        &mut self,
        channel: u8,
        msg_type: u16,
        payload: &[u8],
    ) -> Result<(), AaError> {
        match msg_type {
            MEDIA_SETUP_REQUEST => {
                self.audio_sink.on_audio_setup(channel);
                self.enqueue_msg(
                    channel,
                    false,
                    true,
                    MEDIA_SETUP_RESPONSE,
                    encode_media_setup_response(2, 4, 0),
                )?;
            }
            MEDIA_START_INDICATION => {
                let (sid, _) = decode_media_start(payload)
                    .map_err(|e| AaError::Protocol(e.to_string()))?;
                self.audio_sessions.insert(channel, sid);
                self.audio_sink.on_audio_start(channel, sid);
            }
            MEDIA_STOP_INDICATION => {
                self.audio_sessions.remove(&channel);
                self.audio_sink.on_audio_stop(channel);
            }
            MEDIA_DATA_WITH_TIMESTAMP | MEDIA_DATA => {
                let (ts_us, pcm) = if msg_type == MEDIA_DATA_WITH_TIMESTAMP {
                    if payload.len() < 8 {
                        return Err(AaError::Protocol(
                            "audio MEDIA_DATA_WITH_TIMESTAMP < 8 bytes".into(),
                        ));
                    }
                    let ts = u64::from_be_bytes(payload[0..8].try_into().unwrap());
                    (Some(ts), &payload[8..])
                } else {
                    (None, payload)
                };
                self.audio_sink.on_audio_pcm(channel, ts_us, pcm);
                let sid = self.audio_sessions.get(&channel).copied().unwrap_or(0);
                self.enqueue_msg(
                    channel,
                    false,
                    true,
                    MEDIA_ACK_INDICATION,
                    encode_media_ack(sid, 1),
                )?;
            }
            _ => {}
        }
        Ok(())
    }

    /// Push a `greenlight_hal::VehicleEvent` (NightMode, ParkingBrake, Gear, Speed) into
    /// Android Auto if subscribed on `CH_SENSOR`.
    pub fn push_vehicle_event(&mut self, ev: &VehicleEvent) -> Result<(), AaError> {
        let Some(sensor) = self.sensors.apply_hal_event(ev) else {
            return Ok(());
        };
        if self.state == AaSessionState::Running && self.open_channels.contains(&CH_SENSOR) {
            if self.subscribed_sensors.contains(&sensor)
                && let Some(ind) = self.sensors.encode_sensor_indication(sensor)
            {
                self.enqueue_msg(CH_SENSOR, false, true, SENSOR_EVENT_INDICATION, ind)?;
            }
            if sensor == SensorType::Speed
                && self.subscribed_sensors.contains(&SensorType::DrivingStatus)
                && let Some(ind) = self
                    .sensors
                    .encode_sensor_indication(SensorType::DrivingStatus)
            {
                self.enqueue_msg(CH_SENSOR, false, true, SENSOR_EVENT_INDICATION, ind)?;
            }
        }
        Ok(())
    }

    /// Release all held touch pointers and Commander keys cleanly on `CH_INPUT`.
    pub fn release_all_inputs_now(&mut self) -> Result<usize, AaError> {
        self.input_seq_us = self.input_seq_us.saturating_add(1_000);
        let ts = self.input_seq_us;
        let reports = self.input.release_all_inputs(ts);
        let count = reports.len();
        if self.state == AaSessionState::Running && self.open_channels.contains(&CH_INPUT) {
            for rep in reports {
                self.enqueue_msg(CH_INPUT, false, true, INPUT_EVENT_INDICATION, rep.encode())?;
            }
        }
        Ok(count)
    }

    /// Encode & queue a `greenlight_hal::InputEvent` (Touch or Mazda Commander rotary/button).
    /// Requires `CH_INPUT` open BEFORE mutating internal pointer/key state so unopened channels
    /// never desynchronize held-input tracking.
    pub fn send_input_at(&mut self, event: &InputEvent, timestamp_us: u64) -> Result<usize, AaError> {
        if self.state != AaSessionState::Running
            || self.focus_mode != ProjectionFocusMode::Active
            || !self.open_channels.contains(&CH_INPUT)
        {
            return Ok(0);
        }
        self.input_seq_us = timestamp_us.max(self.input_seq_us);
        let reports = self.input.encode_hal_input(event, timestamp_us);
        let count = reports.len();
        for rep in reports {
            self.enqueue_msg(CH_INPUT, false, true, INPUT_EVENT_INDICATION, rep.encode())?;
        }
        Ok(count)
    }

    /// Switch focus mode atomically (`Active` <-> `BackgroundWarm` <-> `ReverseTransient`).
    /// Always releases held inputs FIRST when leaving `Active`, updates video focus,
    /// releases all owned audio streams on `BackgroundWarm` (preserving Media during brief
    /// `ReverseTransient`), and clears published HUD guidance on `BackgroundWarm`.
    pub fn apply_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), AaError> {
        let prev = self.focus_mode;
        self.focus_mode = mode;

        if prev == ProjectionFocusMode::Active && mode != ProjectionFocusMode::Active {
            let _ = self.release_all_inputs_now()?;
        }

        let vmode = focus_mode_to_video_mode(mode);
        let tx = self.video.set_focus(vmode, true, &mut self.video_sink);
        if self.state == AaSessionState::Running {
            if self.open_channels.contains(&CH_VIDEO) {
                self.enqueue_msg(CH_VIDEO, false, true, tx.msg_type, tx.payload)?;
            }
            if mode == ProjectionFocusMode::BackgroundWarm {
                let released_any = self.release_owned_audio_streams();
                if released_any || self.audio_focus != AudioFocusState::Loss {
                    self.audio_focus = AudioFocusState::Loss;
                    self.enqueue_msg(
                        CH_CONTROL,
                        true,
                        true,
                        CTRL_AUDIO_FOCUS_NOTIFICATION,
                        encode_audio_focus_notification(AudioFocusState::Loss, true),
                    )?;
                }
                if self.hud_published {
                    self.hud_published = false;
                    self.push_hal_cmd(CarCommand::Hud(HudCommand::ClearHud));
                }
            }
        }
        Ok(())
    }

    /// Initiate graceful `ByeByeRequest` (`0x000F`) shutdown.
    pub fn initiate_byebye(&mut self) -> Result<(), AaError> {
        let _ = self.release_all_inputs_now()?;
        if self.state == AaSessionState::Running {
            self.enqueue_msg(CH_CONTROL, true, true, CTRL_BYEBYE_REQUEST, encode_byebye(1))?;
            self.state = AaSessionState::Closing;
        }
        Ok(())
    }
}

impl<C: AapCipher, V: VideoSink, A: AudioSink> ProjectionProvider for AaSession<C, V, A> {
    fn kind(&self) -> ProjectionKind {
        ProjectionKind::AndroidAuto
    }

    fn is_connected(&self) -> bool {
        self.is_running()
    }

    fn set_focus(&mut self, focused: bool) -> Result<(), HalError> {
        let mode = if focused {
            ProjectionFocusMode::Active
        } else {
            ProjectionFocusMode::BackgroundWarm
        };
        self.apply_focus_mode(mode)
            .map_err(|e| HalError(e.to_string()))
    }

    fn handle_input(&mut self, event: &InputEvent) -> Result<(), HalError> {
        self.input_seq_us = self.input_seq_us.saturating_add(16_667);
        let ts = self.input_seq_us;
        self.send_input_at(event, ts)
            .map(|_| ())
            .map_err(|e| HalError(e.to_string()))
    }
}

impl<C: AapCipher, V: VideoSink, A: AudioSink> ManagedProjectionProvider for AaSession<C, V, A> {
    fn set_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), HalError> {
        self.apply_focus_mode(mode)
            .map_err(|e| HalError(e.to_string()))
    }

    fn on_vehicle_event(&mut self, event: &VehicleEvent) -> Result<(), HalError> {
        self.push_vehicle_event(event)
            .map_err(|e| HalError(e.to_string()))
    }

    fn release_held_inputs(&mut self) -> Result<(), HalError> {
        self.release_all_inputs_now()
            .map(|_| ())
            .map_err(|e| HalError(e.to_string()))
    }

    fn drain_hal_commands(&mut self) -> Vec<CarCommand> {
        AaSession::drain_hal_commands(self)
    }
}
