use greenlight_aa::channels::{
    AAP_VERSION_MAJOR, AAP_VERSION_MINOR, AudioFocusRequestType, AudioFocusState,
    CH_AUDIO_GUIDANCE, CH_AUDIO_MEDIA, CH_CONTROL, CH_INPUT, CH_NAV_STATUS, CH_SENSOR, CH_VIDEO,
    CTRL_AUDIO_FOCUS_NOTIFICATION, CTRL_AUDIO_FOCUS_REQUEST, CTRL_AUTH_COMPLETE,
    CTRL_BYEBYE_REQUEST, CTRL_BYEBYE_RESPONSE, CTRL_CHANNEL_OPEN_REQUEST,
    CTRL_CHANNEL_OPEN_RESPONSE, CTRL_NAV_FOCUS_REQUEST, CTRL_NAV_FOCUS_RESPONSE,
    CTRL_PING_REQUEST, CTRL_PING_RESPONSE, CTRL_SERVICE_DISCOVERY_REQUEST,
    CTRL_SERVICE_DISCOVERY_RESPONSE, CTRL_SSL_HANDSHAKE, CTRL_VERSION_REQUEST,
    CTRL_VERSION_RESPONSE, NAV_DISTANCE_EVENT, NAV_STATUS_UPDATE, NAV_TURN_EVENT,
    SENSOR_EVENT_INDICATION, SENSOR_START_REQUEST, SENSOR_START_RESPONSE, SensorType,
};
use greenlight_aa::frame::{
    AapCipher, AapDeframer, AapMessage, FLAG_CONTROL, FLAG_ENCRYPTED, FLAG_FIRST, FLAG_LAST,
    FrameError, LoopbackTestCipher, MAX_CONCURRENT_PARTIALS, MAX_FRAME_PAYLOAD, MAX_RX_BUF_BYTES,
    TlsFramePolicy,
};
use greenlight_aa::input::{
    AaInputReport, INPUT_EVENT_INDICATION, KEYCODE_BACK, KEYCODE_DPAD_CENTER, KEYCODE_DPAD_RIGHT,
    KEYCODE_MEDIA_NEXT, KEYCODE_VOICE_ASSIST, REL_SCAN_ROTARY_WHEEL, TOUCH_ACTION_DOWN,
    TOUCH_ACTION_MOVE, TOUCH_ACTION_POINTER_DOWN, TOUCH_ACTION_POINTER_UP, TOUCH_ACTION_UP,
};
use greenlight_aa::proto::{ProtoError, ProtoReader, ProtoWriter};
use greenlight_aa::session::{AaError, AaEvent, AaSession, AaSessionState, AudioSink};
use greenlight_aa::switcher::{
    ManagedProjectionProvider, PlaneSwapAction, ProjectionFocusMode, ProjectionSurface,
    ProjectionSwitcher,
};
use greenlight_aa::tcp_tuning::{configure_aap_tcp_stream, flush_tcp_quickack_oneshot};
use greenlight_aa::video::{
    MEDIA_ACK_INDICATION, MEDIA_DATA, MEDIA_DATA_WITH_TIMESTAMP, MEDIA_SETUP_REQUEST,
    MEDIA_SETUP_RESPONSE, MEDIA_START_INDICATION, MEDIA_VIDEO_FOCUS_NOTIFICATION,
    MEDIA_VIDEO_FOCUS_REQUEST, VideoFocusMode, VpuPipeVideoSink, extract_sps_pps_annex_b,
};
use greenlight_aa::wpp::{
    AAP_TCP_PORT, AccessPointType, WPP_RFCOMM_UUID, WifiApConfig, WifiSecurityMode, WppAction,
    WppBootstrapSession, WppError, WppFrameDecoder, WppMessage, WppState,
};
use greenlight_aa::{DisplayDensity, HeadUnitProfile};
use greenlight_hal::{
    AudioCommand, AudioStream, CarCommand, CarKey, Gear, HalError, HudCommand, HudManeuver,
    InputEvent, ProjectionKind, ProjectionProvider, RotaryId, TouchPhase, VehicleEvent,
};
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const VALID_UNIX_SECS: u64 = 1_765_000_000;

#[derive(Default)]
struct RecordingAudioSink {
    setups: Vec<u8>,
    starts: Vec<(u8, i32)>,
    pcm_chunks: Vec<(u8, Option<u64>, Vec<u8>)>,
    stops: Vec<u8>,
}

impl AudioSink for RecordingAudioSink {
    fn on_audio_setup(&mut self, channel: u8) {
        self.setups.push(channel);
    }
    fn on_audio_start(&mut self, channel: u8, session_id: i32) {
        self.starts.push((channel, session_id));
    }
    fn on_audio_pcm(&mut self, channel: u8, timestamp_us: Option<u64>, pcm: &[u8]) {
        self.pcm_chunks.push((channel, timestamp_us, pcm.to_vec()));
    }
    fn on_audio_stop(&mut self, channel: u8) {
        self.stops.push(channel);
    }
}

/// Simulated Android phone driving the peer end of TCP `:5277` AAP with matching cipher.
struct MockAndroidPhone {
    cipher: LoopbackTestCipher,
    deframer: AapDeframer,
}

impl MockAndroidPhone {
    fn new(xor_mask: u8) -> Self {
        Self {
            cipher: LoopbackTestCipher::new(xor_mask),
            deframer: AapDeframer::new(),
        }
    }

    fn recv_all(&mut self, bytes: &[u8]) -> Vec<AapMessage> {
        self.deframer.push_bytes(bytes).expect("phone push");
        let mut out = Vec::new();
        loop {
            let cipher = if self.cipher.is_established() {
                Some(&mut self.cipher as &mut dyn AapCipher)
            } else {
                None
            };
            match self.deframer.next_message(cipher).expect("phone deframe") {
                Some(m) => out.push(m),
                None => break,
            }
        }
        out
    }

    fn send_msg(
        &mut self,
        channel: u8,
        is_control: bool,
        encrypted: bool,
        msg_type: u16,
        payload: Vec<u8>,
    ) -> Vec<u8> {
        let m = AapMessage::new(channel, is_control, encrypted, msg_type, payload);
        m.encode_frames(
            if encrypted {
                Some(&mut self.cipher as &mut dyn AapCipher)
            } else {
                None
            },
            MAX_FRAME_PAYLOAD,
        )
        .expect("phone encode")
    }
}

/// Helper: bring a `AaSession` + `MockAndroidPhone` all the way through Version -> TLS ->
/// AuthComplete -> ServiceDiscovery -> ChannelOpen(Input, Sensor, Video, MediaAudio, Guidance, Nav).
fn establish_full_aa_session() -> (
    AaSession<LoopbackTestCipher, VpuPipeVideoSink<Vec<u8>>, RecordingAudioSink>,
    MockAndroidPhone,
) {
    let mut profile = HeadUnitProfile::mazda_gen1();
    profile.density = DisplayDensity::CoolwalkSidebar120;
    let mut hu = AaSession::new(
        profile,
        LoopbackTestCipher::new(0x5A),
        VpuPipeVideoSink::new(Vec::new()),
        RecordingAudioSink::default(),
    );
    let mut phone = MockAndroidPhone::new(0x5A);

    // 1. HU connects & sends VersionRequest (1.7)
    hu.on_tcp_connected(VALID_UNIX_SECS).unwrap();
    let msgs = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(msgs.len(), 1);
    assert_eq!(msgs[0].channel, CH_CONTROL);
    assert_eq!(msgs[0].msg_type, CTRL_VERSION_REQUEST);
    assert!(!msgs[0].encrypted);
    assert_eq!(msgs[0].payload, vec![0, 1, 0, 7]);

    // 2. Phone replies VersionResponse (1.7, status=0 Match)
    let ver_resp = phone.send_msg(
        CH_CONTROL,
        true,
        false,
        CTRL_VERSION_RESPONSE,
        vec![
            (AAP_VERSION_MAJOR >> 8) as u8,
            AAP_VERSION_MAJOR as u8,
            (AAP_VERSION_MINOR >> 8) as u8,
            AAP_VERSION_MINOR as u8,
            0,
            0,
        ],
    );
    let evs = hu.feed_tcp(&ver_resp).unwrap();
    assert!(evs.contains(&AaEvent::VersionNegotiated { major: 1, minor: 7 }));
    assert_eq!(hu.state(), AaSessionState::TlsHandshaking);

    // 3. In-band TLS handshake inside CTRL_SSL_HANDSHAKE (0x0003)
    let hello_msgs = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(hello_msgs.len(), 1);
    assert_eq!(hello_msgs[0].msg_type, CTRL_SSL_HANDSHAKE);
    let server_tls = phone.cipher.step_handshake(&hello_msgs[0].payload).unwrap();
    let tls_wire = phone.send_msg(CH_CONTROL, true, false, CTRL_SSL_HANDSHAKE, server_tls);
    let evs2 = hu.feed_tcp(&tls_wire).unwrap();
    assert!(evs2.contains(&AaEvent::TlsEstablished));
    assert_eq!(hu.state(), AaSessionState::AwaitingServiceDiscovery);

    let auth_msgs = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(auth_msgs.len(), 1);
    assert_eq!(auth_msgs[0].msg_type, CTRL_AUTH_COMPLETE);

    // 4. Phone sends encrypted ServiceDiscoveryRequest -> HU replies with Mazda Gen-1 SDR
    let sdr_req = phone.send_msg(CH_CONTROL, true, true, CTRL_SERVICE_DISCOVERY_REQUEST, vec![]);
    let evs3 = hu.feed_tcp(&sdr_req).unwrap();
    assert!(evs3.contains(&AaEvent::ServiceDiscoveryCompleted));
    assert_eq!(hu.state(), AaSessionState::Running);

    let sdr_msgs = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(sdr_msgs.len(), 1);
    assert_eq!(sdr_msgs[0].msg_type, CTRL_SERVICE_DISCOVERY_RESPONSE);
    assert!(sdr_msgs[0].encrypted);
    assert!(sdr_msgs[0].payload.len() > 100);

    // 5. Phone opens Input, Sensor, Video, MediaAudio, GuidanceAudio, NavStatus channels
    for ch in [
        CH_INPUT,
        CH_SENSOR,
        CH_VIDEO,
        CH_AUDIO_MEDIA,
        CH_AUDIO_GUIDANCE,
        CH_NAV_STATUS,
    ] {
        let mut w = ProtoWriter::new();
        w.write_int32(1, 0);
        w.write_uint32(2, u32::from(ch));
        let open_wire = phone.send_msg(ch, true, true, CTRL_CHANNEL_OPEN_REQUEST, w.into_bytes());
        let evs = hu.feed_tcp(&open_wire).unwrap();
        assert!(evs.contains(&AaEvent::ChannelOpened(ch)));
        let resp = phone.recv_all(&hu.take_tx_bytes());
        assert_eq!(resp.len(), 1);
        assert_eq!(resp[0].channel, ch);
        assert_eq!(resp[0].msg_type, CTRL_CHANNEL_OPEN_RESPONSE);
    }

    (hu, phone)
}

#[test]
fn proto_roundtrip_and_fuzz_bounds() {
    let mut w = ProtoWriter::new();
    w.write_uint32(1, 5277);
    w.write_sint32(2, -127);
    w.write_string(3, "Greenlight-AA");
    w.write_fixed32(4, 0xDEAD_BEEF);
    w.write_fixed64(5, 0x0102_0304_0506_0708);
    w.write_bool(6, true);
    w.write_message(7, |sub| {
        sub.write_int32(1, -1);
    });
    let bytes = w.into_bytes();

    let mut r = ProtoReader::new(&bytes);
    assert_eq!(r.next_field().unwrap().unwrap().1.as_u32(1).unwrap(), 5277);
    assert_eq!(r.next_field().unwrap().unwrap().1.as_sint32(2).unwrap(), -127);
    assert_eq!(
        r.next_field().unwrap().unwrap().1.as_str(3).unwrap(),
        "Greenlight-AA"
    );
    let (_, f4) = r.next_field().unwrap().unwrap();
    assert_eq!(f4, greenlight_aa::proto::WireValue::Fixed32(0xDEAD_BEEF));
    let (_, f5) = r.next_field().unwrap().unwrap();
    assert_eq!(
        f5,
        greenlight_aa::proto::WireValue::Fixed64(0x0102_0304_0506_0708)
    );
    assert!(r.next_field().unwrap().unwrap().1.as_bool(6).unwrap());
    let sub_bytes = r.next_field().unwrap().unwrap().1.as_bytes(7).unwrap();
    let mut sr = ProtoReader::new(sub_bytes);
    assert_eq!(sr.next_field().unwrap().unwrap().1.as_i32(1).unwrap(), -1);
    assert!(r.next_field().unwrap().is_none());

    // Malformed payloads must return clean errors and never panic
    assert_eq!(ProtoReader::new(&[0x00]).next_field(), Err(ProtoError::InvalidTag));
    assert_eq!(
        ProtoReader::new(&[0x08, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x02])
            .next_field(),
        Err(ProtoError::VarintOverflow)
    );
    // Truncated length-delimited field
    assert_eq!(
        ProtoReader::new(&[0x12, 0x50, 0x41, 0x42]).next_field(),
        Err(ProtoError::Truncated)
    );
}

#[test]
fn wpp_bluetooth_rfcomm_bootstrap_full_pixel_handshake() {
    assert_eq!(WPP_RFCOMM_UUID, "4de17a00-52cb-11e6-bdf4-0800200c9a66");
    let ap = WifiApConfig::mazda_default("Greenlight-AA", "kodo-secret-5g", "a0:b1:c2:d3:e4:f5");
    assert_eq!(ap.bssid, "A0:B1:C2:D3:E4:F5");
    assert_eq!(ap.security_mode, WifiSecurityMode::Wpa2Personal);
    assert_eq!(ap.ap_type, AccessPointType::Static);

    let mut hu = WppBootstrapSession::new(ap.clone(), true);
    let mut phone_dec = WppFrameDecoder::new();

    // 1. RFCOMM connect emits BT coex rule (block A2DP, keep HFP) + WifiStartRequest
    let actions = hu.on_rfcomm_connected().unwrap();
    assert_eq!(hu.state(), WppState::StartSent);
    assert!(actions.contains(&WppAction::ConfigureBtCoex {
        block_a2dp_avdtp: true,
        keep_hfp_alive: true,
    }));
    let start_bytes = match &actions[1] {
        WppAction::SendRfcomm(b) => b.clone(),
        other => panic!("expected SendRfcomm, got {other:?}"),
    };
    // Feed byte-by-byte to verify streaming decoder
    for b in &start_bytes {
        phone_dec.push(&[*b]).unwrap();
    }
    assert_eq!(
        phone_dec.next_message().unwrap(),
        Some(WppMessage::WifiStartRequest {
            ip_address: "192.168.100.1".into(),
            port: AAP_TCP_PORT,
        })
    );

    // 2. Phone sends exact 4-byte WifiVersionRequest (`00 00 00 04`)
    let vreq = [0x00, 0x00, 0x00, 0x04];
    let v_acts = hu.feed_rfcomm(&vreq).unwrap();
    assert_eq!(hu.state(), WppState::VersionNegotiated);
    if let WppAction::SendRfcomm(bytes) = &v_acts[0] {
        phone_dec.push(bytes).unwrap();
        assert_eq!(
            phone_dec.next_message().unwrap(),
            Some(WppMessage::WifiVersionResponse {
                major: 1,
                minor: 1,
                status: 0,
            })
        );
    } else {
        panic!("expected WifiVersionResponse");
    }

    // 3. Phone sends WifiInfoRequest -> HU replies with WPA2_PERSONAL (8) credentials
    let ireq = WppMessage::WifiInfoRequest.encode_frame().unwrap();
    let i_acts = hu.feed_rfcomm(&ireq).unwrap();
    assert_eq!(hu.state(), WppState::CredentialsSent);
    assert!(i_acts.contains(&WppAction::AwaitingTcpConnection {
        ip_address: "192.168.100.1".into(),
        port: AAP_TCP_PORT,
    }));
    if let WppAction::SendRfcomm(bytes) = &i_acts[0] {
        phone_dec.push(bytes).unwrap();
        assert_eq!(
            phone_dec.next_message().unwrap(),
            Some(WppMessage::WifiInfoResponse {
                ssid: "Greenlight-AA".into(),
                passphrase: "kodo-secret-5g".into(),
                bssid: "A0:B1:C2:D3:E4:F5".into(),
                security_mode: WifiSecurityMode::Wpa2Personal,
                ap_type: AccessPointType::Static,
            })
        );
    } else {
        panic!("expected WifiInfoResponse");
    }

    // 4. Phone confirms Wi-Fi connect status = 0
    let cstat = WppMessage::WifiConnectStatus { status: 0 }
        .encode_frame()
        .unwrap();
    let c_acts = hu.feed_rfcomm(&cstat).unwrap();
    assert_eq!(hu.state(), WppState::PeerConnected);
    assert_eq!(c_acts, vec![WppAction::PeerConnectStatus(0)]);

    // Oversized WPP frame rejected cleanly (>512 bytes)
    let mut bad = WppFrameDecoder::new();
    bad.push(&[0x04, 0x00, 0x00, 0x03]).unwrap();
    assert_eq!(bad.next_message(), Err(WppError::PayloadTooLarge(1024)));
}

#[test]
fn aap_framing_fragmentation_encryption_and_interleaved_channels() {
    let mut tx_cipher = LoopbackTestCipher::new(0xA5);
    let mut rx_cipher = LoopbackTestCipher::new(0xA5);
    let h = tx_cipher.step_handshake(&[]).unwrap();
    let s = rx_cipher.step_handshake(&h).unwrap();
    tx_cipher.step_handshake(&s).unwrap();

    // 40 KiB video payload fragmented across 3 frames (16 KiB + 16 KiB + ~8 KiB)
    let big_payload: Vec<u8> = (0..40_000usize).map(|i| (i * 31) as u8).collect();
    let video_msg = AapMessage::new(CH_VIDEO, false, true, MEDIA_DATA, big_payload.clone());
    let video_wire = video_msg
        .encode_frames(Some(&mut tx_cipher), MAX_FRAME_PAYLOAD)
        .unwrap();

    // Verify exact AAP header bits on Fragment 0: FIRST=0x01, !LAST, !CONTROL, ENCRYPTED=0x08
    assert_eq!(video_wire[0], CH_VIDEO);
    assert_eq!(video_wire[1], FLAG_FIRST | FLAG_ENCRYPTED);
    let f0_len = u16::from_be_bytes([video_wire[2], video_wire[3]]) as usize;
    let total_len = u32::from_be_bytes([video_wire[4], video_wire[5], video_wire[6], video_wire[7]]) as usize;
    assert_eq!(f0_len, MAX_FRAME_PAYLOAD);
    assert_eq!(total_len, 2 + big_payload.len());

    // Interleave a Control PingRequest right between Fragment 0 and Fragment 1 of Video!
    let ping_msg = AapMessage::new(CH_CONTROL, true, true, CTRL_PING_REQUEST, vec![8, 42]);
    let ping_wire = ping_msg
        .encode_frames(Some(&mut tx_cipher), MAX_FRAME_PAYLOAD)
        .unwrap();
    assert_eq!(
        ping_wire[1],
        FLAG_FIRST | FLAG_LAST | FLAG_CONTROL | FLAG_ENCRYPTED
    );

    let mut combined = Vec::new();
    let f0_end = 8 + f0_len;
    combined.extend_from_slice(&video_wire[..f0_end]);
    combined.extend_from_slice(&ping_wire);
    combined.extend_from_slice(&video_wire[f0_end..]);

    // Feed in awkward 17-byte chunks to stress streaming reassembly
    let mut deframer = AapDeframer::new();
    let mut received = Vec::new();
    for chunk in combined.chunks(17) {
        deframer.push_bytes(chunk).unwrap();
        while let Some(m) = deframer.next_message(Some(&mut rx_cipher)).unwrap() {
            received.push(m);
        }
    }

    assert_eq!(received.len(), 2);
    assert_eq!(received[0], ping_msg);
    assert_eq!(received[1], video_msg);

    // Oversized total_len (>1 MiB) rejected immediately without OOM
    let mut bad_deframer = AapDeframer::new();
    let mut bad_hdr = vec![CH_VIDEO, FLAG_FIRST, 0x00, 0x04];
    bad_hdr.extend_from_slice(&(2 * 1024 * 1024u32).to_be_bytes());
    bad_hdr.extend_from_slice(&[0, 0, 0, 0]);
    bad_deframer.push_bytes(&bad_hdr).unwrap();
    assert!(matches!(
        bad_deframer.next_message(None),
        Err(FrameError::MessageTooLarge(_))
    ));
}

#[test]
fn tls_wall_clock_gate_rejects_1970_epoch() {
    let mut hu = AaSession::new(
        HeadUnitProfile::mazda_gen1(),
        LoopbackTestCipher::new(0x11),
        VpuPipeVideoSink::new(Vec::new()),
        RecordingAudioSink::default(),
    );
    assert!(matches!(
        hu.on_tcp_connected(120),
        Err(AaError::ClockNotSynced(120))
    ));
    assert_eq!(hu.state(), AaSessionState::Disconnected);
    hu.on_tcp_connected(VALID_UNIX_SECS).unwrap();
    assert_eq!(hu.state(), AaSessionState::VersionNegotiating);
}

#[test]
fn full_simulated_android_phone_aap_handshake_video_audio_sensors_input_hud() {
    let (mut hu, mut phone) = establish_full_aa_session();
    hu.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let focus_msgs = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(focus_msgs.len(), 1);
    assert_eq!(focus_msgs[0].channel, CH_VIDEO);
    assert_eq!(focus_msgs[0].msg_type, MEDIA_VIDEO_FOCUS_NOTIFICATION);

    // 1. Sensor subscriptions + live HAL VehicleEvent updates
    for sensor in [
        SensorType::NightMode,
        SensorType::DrivingStatus,
        SensorType::ParkingBrake,
        SensorType::Speed,
    ] {
        let mut w = ProtoWriter::new();
        w.write_uint32(1, sensor as u32);
        w.write_uint64(2, 0);
        let req = phone.send_msg(CH_SENSOR, false, true, SENSOR_START_REQUEST, w.into_bytes());
        hu.feed_tcp(&req).unwrap();
        let replies = phone.recv_all(&hu.take_tx_bytes());
        assert_eq!(replies.len(), 2);
        assert_eq!(replies[0].msg_type, SENSOR_START_RESPONSE);
        assert_eq!(replies[1].msg_type, SENSOR_EVENT_INDICATION);
    }

    // Driving at 80.0 km/h updates both Speed & DrivingStatus on CH_SENSOR
    hu.push_vehicle_event(&VehicleEvent::IlluminationChanged {
        night_mode: false,
        dimmer_level: 80,
    })
    .unwrap();
    hu.push_vehicle_event(&VehicleEvent::SpeedChanged { kph_x10: 800 })
        .unwrap();
    let sensor_updates = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(sensor_updates.len(), 3); // NightMode + Speed + DrivingStatus
    assert!(sensor_updates
        .iter()
        .all(|m| m.channel == CH_SENSOR && m.msg_type == SENSOR_EVENT_INDICATION));
    assert!(!hu.sensors().night_mode);
    assert_ne!(hu.sensors().driving_status, 0);

    // 2. Video setup, start, SPS/PPS, multi-frame 24 KiB IDR, and P-frame -> VpuPipeVideoSink!
    let vsetup = phone.send_msg(CH_VIDEO, false, true, MEDIA_SETUP_REQUEST, vec![]);
    hu.feed_tcp(&vsetup).unwrap();
    let vs_resp = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(vs_resp[0].msg_type, MEDIA_SETUP_RESPONSE);

    let mut sw = ProtoWriter::new();
    sw.write_int32(1, 42);
    sw.write_uint32(2, 0);
    let vstart = phone.send_msg(CH_VIDEO, false, true, MEDIA_START_INDICATION, sw.into_bytes());
    hu.feed_tcp(&vstart).unwrap();

    let sps_pps = vec![
        0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1E, 0x00, 0x00, 0x00, 0x01, 0x68, 0xCE, 0x3C,
        0x80,
    ];
    let cfg_wire = phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA, sps_pps.clone());
    hu.feed_tcp(&cfg_wire).unwrap();
    let ack1 = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(ack1[0].msg_type, MEDIA_ACK_INDICATION);

    // 24 KiB fragmented IDR frame with 8-byte BE timestamp
    let mut idr_payload = Vec::with_capacity(8 + 24_000);
    idr_payload.extend_from_slice(&123_456_789u64.to_be_bytes());
    idr_payload.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x65]);
    idr_payload.resize(8 + 24_000, 0xAB);
    let idr_wire = phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA_WITH_TIMESTAMP, idr_payload);
    hu.feed_tcp(&idr_wire).unwrap();
    let ack2 = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(ack2[0].msg_type, MEDIA_ACK_INDICATION);
    assert_eq!(hu.video_channel().frames_received, 1);
    assert_eq!(hu.video_channel().idr_frames_received, 1);
    assert_eq!(hu.video_sink().config_packets(), 1);
    assert_eq!(hu.video_sink().frames_written(), 1);

    // Verify exact `greenlight-vpu` length-prefixed Annex-B framing in sink buffer!
    let vpu_bytes = hu.video_sink().bytes_written();
    assert_eq!(vpu_bytes, (sps_pps.len() + 24_000) as u64);

    // Phone VideoFocusRequest receives Projected notification
    let vfreq = phone.send_msg(CH_VIDEO, false, true, MEDIA_VIDEO_FOCUS_REQUEST, vec![]);
    hu.feed_tcp(&vfreq).unwrap();
    let vfresp = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(vfresp[0].msg_type, MEDIA_VIDEO_FOCUS_NOTIFICATION);

    // 3. Audio focus arbitration + PCM audio streaming (Media + Guidance TTS)
    let mut afw = ProtoWriter::new();
    afw.write_uint32(1, AudioFocusRequestType::Gain as u32);
    let af_wire = phone.send_msg(
        CH_CONTROL,
        true,
        true,
        CTRL_AUDIO_FOCUS_REQUEST,
        afw.into_bytes(),
    );
    let af_evs = hu.feed_tcp(&af_wire).unwrap();
    assert_eq!(hu.audio_focus(), AudioFocusState::Gain);
    assert!(af_evs.contains(&AaEvent::AudioFocusChanged {
        state: AudioFocusState::Gain,
        cmd: Some(AudioCommand::RequestFocus {
            stream: AudioStream::Media,
        }),
    }));
    let af_resp = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(af_resp[0].msg_type, CTRL_AUDIO_FOCUS_NOTIFICATION);

    let asetup = phone.send_msg(CH_AUDIO_MEDIA, false, true, MEDIA_SETUP_REQUEST, vec![]);
    hu.feed_tcp(&asetup).unwrap();
    let _ = phone.recv_all(&hu.take_tx_bytes());
    let mut pcm_msg = 500_000u64.to_be_bytes().to_vec();
    pcm_msg.extend_from_slice(&[0x10, 0x20, 0x30, 0x40]);
    let apcm = phone.send_msg(CH_AUDIO_MEDIA, false, true, MEDIA_DATA_WITH_TIMESTAMP, pcm_msg);
    hu.feed_tcp(&apcm).unwrap();
    let aack = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(aack[0].channel, CH_AUDIO_MEDIA);
    assert_eq!(aack[0].msg_type, MEDIA_ACK_INDICATION);
    assert_eq!(hu.audio_sink().pcm_chunks.len(), 1);
    assert_eq!(hu.audio_sink().pcm_chunks[0].2, vec![0x10, 0x20, 0x30, 0x40]);

    // 4. Multi-touch swipe + Commander rotary (+3 detents) + D-pad + SWC buttons
    hu.send_input_at(
        &InputEvent::Touch {
            slot: 0,
            x: 120,
            y: 200,
            phase: TouchPhase::Down,
        },
        10_000,
    )
    .unwrap();
    // Duplicate static MOVE must be suppressed (Gearhead Fling-fix protection)
    assert_eq!(
        hu.send_input_at(
            &InputEvent::Touch {
                slot: 0,
                x: 120,
                y: 200,
                phase: TouchPhase::Move,
            },
            15_000,
        )
        .unwrap(),
        0
    );
    hu.send_input_at(
        &InputEvent::Touch {
            slot: 0,
            x: 240,
            y: 210,
            phase: TouchPhase::Move,
        },
        26_000,
    )
    .unwrap();
    // 2nd finger pinch
    hu.send_input_at(
        &InputEvent::Touch {
            slot: 1,
            x: 500,
            y: 300,
            phase: TouchPhase::Down,
        },
        32_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Touch {
            slot: 1,
            x: 510,
            y: 305,
            phase: TouchPhase::Up,
        },
        40_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Touch {
            slot: 0,
            x: 320,
            y: 220,
            phase: TouchPhase::Up,
        },
        48_000,
    )
    .unwrap();

    // Commander rotary +3 -> 3 individual +1 REL_WHEEL events; CommanderPush + Right + SWC
    hu.send_input_at(
        &InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 3,
        },
        60_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Button {
            key: CarKey::CommanderRight,
            pressed: true,
        },
        65_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Button {
            key: CarKey::CommanderPush,
            pressed: true,
        },
        70_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Button {
            key: CarKey::SwcVoice,
            pressed: true,
        },
        75_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Button {
            key: CarKey::SwcTrackNext,
            pressed: true,
        },
        80_000,
    )
    .unwrap();
    hu.send_input_at(
        &InputEvent::Button {
            key: CarKey::Back,
            pressed: true,
        },
        85_000,
    )
    .unwrap();

    let inp_msgs = phone.recv_all(&hu.take_tx_bytes());
    let decoded: Vec<AaInputReport> = inp_msgs
        .iter()
        .map(|m| {
            assert_eq!(m.channel, CH_INPUT);
            assert_eq!(m.msg_type, INPUT_EVENT_INDICATION);
            AaInputReport::decode(&m.payload).unwrap().unwrap()
        })
        .collect();

    // 5 touch actions (Down, Move, PtrDown, PtrUp, Up) + 3 rotary + 5 key downs = 13 reports
    assert_eq!(decoded.len(), 13);
    assert!(matches!(
        decoded[0],
        AaInputReport::Touch {
            action: TOUCH_ACTION_DOWN,
            ..
        }
    ));
    assert!(matches!(
        decoded[1],
        AaInputReport::Touch {
            action: TOUCH_ACTION_MOVE,
            ..
        }
    ));
    assert!(matches!(
        decoded[2],
        AaInputReport::Touch {
            action: TOUCH_ACTION_POINTER_DOWN,
            action_index: 1,
            ..
        }
    ));
    assert!(matches!(
        decoded[3],
        AaInputReport::Touch {
            action: TOUCH_ACTION_POINTER_UP,
            action_index: 1,
            ..
        }
    ));
    assert!(matches!(
        decoded[4],
        AaInputReport::Touch {
            action: TOUCH_ACTION_UP,
            ..
        }
    ));
    assert_eq!(
        decoded[5],
        AaInputReport::Relative {
            timestamp_us: 60_000,
            scan_code: REL_SCAN_ROTARY_WHEEL,
            delta: 1,
        }
    );
    assert!(matches!(
        decoded[8],
        AaInputReport::Key {
            keycode: KEYCODE_DPAD_RIGHT,
            down: true,
            ..
        }
    ));
    assert!(matches!(
        decoded[9],
        AaInputReport::Key {
            keycode: KEYCODE_DPAD_CENTER,
            down: true,
            ..
        }
    ));
    assert!(matches!(
        decoded[10],
        AaInputReport::Key {
            keycode: KEYCODE_VOICE_ASSIST,
            down: true,
            ..
        }
    ));
    assert!(matches!(
        decoded[11],
        AaInputReport::Key {
            keycode: KEYCODE_MEDIA_NEXT,
            down: true,
            ..
        }
    ));
    assert!(matches!(
        decoded[12],
        AaInputReport::Key {
            keycode: KEYCODE_BACK,
            down: true,
            ..
        }
    ));

    // 5. Navigation Cluster (CH_NAV_STATUS) -> Mazda ADD HUD `HudCommand`
    let mut ns = ProtoWriter::new();
    ns.write_uint32(1, 1); // ACTIVE
    let ns_wire = phone.send_msg(CH_NAV_STATUS, false, true, NAV_STATUS_UPDATE, ns.into_bytes());
    hu.feed_tcp(&ns_wire).unwrap();

    let mut nt = ProtoWriter::new();
    nt.write_string(1, "E Washington Ave");
    nt.write_uint32(2, 2); // RIGHT
    nt.write_uint32(3, 4); // NORMAL turn
    let nt_wire = phone.send_msg(CH_NAV_STATUS, false, true, NAV_TURN_EVENT, nt.into_bytes());
    let _ = hu.feed_tcp(&nt_wire).unwrap();

    let mut nd = ProtoWriter::new();
    nd.write_uint32(1, 420);
    let nd_wire = phone.send_msg(CH_NAV_STATUS, false, true, NAV_DISTANCE_EVENT, nd.into_bytes());
    let nav_evs = hu.feed_tcp(&nd_wire).unwrap();
    assert!(nav_evs.contains(&AaEvent::HudUpdate(HudCommand::SetNavGuidance {
        active: true,
        maneuver: HudManeuver::Right,
        distance_m: 420,
        road_name: Some("E Washington Ave".into()),
        speed_limit_kph: None,
    })));

    // 6. Ping/Pong keepalive
    let mut pw = ProtoWriter::new();
    pw.write_uint64(1, 999_888);
    let ping = phone.send_msg(CH_CONTROL, true, true, CTRL_PING_REQUEST, pw.into_bytes());
    hu.feed_tcp(&ping).unwrap();
    let pong = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(pong[0].msg_type, CTRL_PING_RESPONSE);

    // 7. Peer ByeByeRequest releases all held inputs cleanly & sends ByeByeResponse
    assert!(hu.has_held_inputs());
    let bye = phone.send_msg(CH_CONTROL, true, true, CTRL_BYEBYE_REQUEST, vec![8, 1]);
    let bye_evs = hu.feed_tcp(&bye).unwrap();
    assert!(bye_evs.contains(&AaEvent::PeerByeBye));
    assert_eq!(hu.state(), AaSessionState::Disconnected);
    assert!(!hu.has_held_inputs());
    let bye_tx = phone.recv_all(&hu.take_tx_bytes());
    assert!(bye_tx.iter().any(|m| m.msg_type == CTRL_BYEBYE_RESPONSE));
    // Verify the 5 held buttons were cleanly released before ByeByeResponse!
    let release_count = bye_tx
        .iter()
        .filter(|m| m.channel == CH_INPUT && m.msg_type == INPUT_EVENT_INDICATION)
        .count();
    assert_eq!(release_count, 5);
}

#[derive(Default)]
struct MockCarPlayState {
    connected: bool,
    focus_mode: Option<ProjectionFocusMode>,
    inputs_received: Vec<InputEvent>,
    night_mode: bool,
    release_held_inputs_calls: usize,
}

struct MockCarPlayProvider {
    shared: Arc<Mutex<MockCarPlayState>>,
}

impl ProjectionProvider for MockCarPlayProvider {
    fn kind(&self) -> ProjectionKind {
        ProjectionKind::CarPlay
    }

    fn is_connected(&self) -> bool {
        self.shared.lock().unwrap().connected
    }

    fn set_focus(&mut self, focused: bool) -> Result<(), HalError> {
        self.set_focus_mode(if focused {
            ProjectionFocusMode::Active
        } else {
            ProjectionFocusMode::BackgroundWarm
        })
    }

    fn handle_input(&mut self, event: &InputEvent) -> Result<(), HalError> {
        self.shared
            .lock()
            .unwrap()
            .inputs_received
            .push(event.clone());
        Ok(())
    }
}

impl ManagedProjectionProvider for MockCarPlayProvider {
    fn set_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), HalError> {
        self.shared.lock().unwrap().focus_mode = Some(mode);
        Ok(())
    }

    fn on_vehicle_event(&mut self, event: &VehicleEvent) -> Result<(), HalError> {
        if let VehicleEvent::IlluminationChanged { night_mode, .. } = *event {
            self.shared.lock().unwrap().night_mode = night_mode;
        }
        Ok(())
    }

    fn release_held_inputs(&mut self) -> Result<(), HalError> {
        self.shared.lock().unwrap().release_held_inputs_calls += 1;
        Ok(())
    }
}

#[test]
fn carplay_android_auto_switcher_sub_50ms_swap_and_fmvss111_reverse_invariants() {
    let (hu_aa, mut phone) = establish_full_aa_session();
    let cp_shared = Arc::new(Mutex::new(MockCarPlayState {
        connected: true,
        focus_mode: Some(ProjectionFocusMode::BackgroundWarm),
        inputs_received: Vec::new(),
        night_mode: true,
        release_held_inputs_calls: 0,
    }));

    let mut switcher = ProjectionSwitcher::new();
    switcher.register(Box::new(MockCarPlayProvider {
        shared: Arc::clone(&cp_shared),
    }));
    switcher.register(Box::new(hu_aa));

    // Auto-focus activates CarPlay first while Android Auto remains warm
    let init = switcher.sync_connectivity(true).unwrap();
    assert_eq!(
        init.active_surface,
        ProjectionSurface::Projection(ProjectionKind::CarPlay)
    );
    assert!(switcher.is_connected(ProjectionKind::CarPlay));
    assert!(switcher.is_connected(ProjectionKind::AndroidAuto));

    // Measure 100 rapid CarPlay <-> Android Auto plane/audio swaps -> must be << 50 ms each!
    let t0 = Instant::now();
    for i in 0..100 {
        let target = if i % 2 == 0 {
            ProjectionKind::AndroidAuto
        } else {
            ProjectionKind::CarPlay
        };
        let out = switcher.switch_to_projection(target).unwrap();
        assert_eq!(out.active_surface, ProjectionSurface::Projection(target));
        assert!(matches!(
            out.plane_action,
            PlaneSwapAction::ActivateProjection {
                target: t,
                request_keyframe: true,
                ..
            } if t == target
        ));
        assert!(out
            .hal_commands
            .contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
                stream: AudioStream::Media,
            })));
        assert!(out
            .hal_commands
            .contains(&CarCommand::Audio(AudioCommand::RequestFocus {
                stream: AudioStream::Media,
            })));
    }
    let avg_swap = t0.elapsed() / 100;
    assert!(
        avg_swap < Duration::from_millis(50),
        "CarPlay <-> AA swap exceeded 50 ms budget: {avg_swap:?}"
    );
    // Every swap away from CarPlay (50 times out of 100) must have flushed CarPlay held inputs!
    assert_eq!(cp_shared.lock().unwrap().release_held_inputs_calls, 50);

    // Switch to Android Auto, hold a finger + D-pad button, then engage FMVSS 111 Reverse!
    switcher
        .switch_to_projection(ProjectionKind::AndroidAuto)
        .unwrap();
    assert!(switcher
        .route_input(&InputEvent::Touch {
            slot: 0,
            x: 400,
            y: 240,
            phase: TouchPhase::Down,
        })
        .unwrap());
    assert!(switcher
        .route_input(&InputEvent::Button {
            key: CarKey::CommanderPush,
            pressed: true,
        })
        .unwrap());

    // Reverse engages: BackupCamera MUST win in 0 ms and release all held AA inputs!
    let rev_on = switcher.on_reverse_changed(true).unwrap();
    assert_eq!(rev_on.active_surface, ProjectionSurface::BackupCamera);
    assert_eq!(
        rev_on.plane_action,
        PlaneSwapAction::ShowBackupCamera {
            suspended_projection: Some(ProjectionKind::AndroidAuto),
        }
    );

    // Attempting to switch to CarPlay while Reverse is engaged MUST NOT hide BackupCamera!
    let blocked = switcher
        .switch_to_projection(ProjectionKind::CarPlay)
        .unwrap();
    assert_eq!(blocked.active_surface, ProjectionSurface::BackupCamera);
    assert_eq!(blocked.plane_action, PlaneSwapAction::Unchanged);

    // Routing input during Reverse MUST NOT reach CarPlay or Android Auto!
    let cp_inputs_before = cp_shared.lock().unwrap().inputs_received.len();
    assert!(!switcher
        .route_input(&InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 4,
        })
        .unwrap());
    assert_eq!(
        cp_shared.lock().unwrap().inputs_received.len(),
        cp_inputs_before
    );

    // Disengaging Reverse immediately restores the newly selected CarPlay surface!
    let rev_off = switcher.on_reverse_changed(false).unwrap();
    assert_eq!(
        rev_off.active_surface,
        ProjectionSurface::Projection(ProjectionKind::CarPlay)
    );
    assert_eq!(
        cp_shared.lock().unwrap().focus_mode,
        Some(ProjectionFocusMode::Active)
    );

    // Vehicle event fanout updates BOTH warm providers simultaneously
    switcher
        .broadcast_vehicle_event(&VehicleEvent::IlluminationChanged {
            night_mode: false,
            dimmer_level: 100,
        })
        .unwrap();
    assert!(!cp_shared.lock().unwrap().night_mode);

    // CarPlay disconnects -> automatically falls back to warm Android Auto!
    cp_shared.lock().unwrap().connected = false;
    let fallback = switcher.sync_connectivity(true).unwrap();
    assert_eq!(
        fallback.active_surface,
        ProjectionSurface::Projection(ProjectionKind::AndroidAuto)
    );

    // Switch back to Native launcher -> releases media focus cleanly
    let native = switcher.switch_to_native().unwrap();
    assert_eq!(native.active_surface, ProjectionSurface::Native);
    assert!(native
        .hal_commands
        .contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
            stream: AudioStream::Media,
        })));

    // Keep phone cipher referenced to ensure no unused warning
    let _ = phone.send_msg(CH_CONTROL, true, true, CTRL_PING_REQUEST, vec![8, 1]);
}

#[test]
fn tcp_loopback_socket_tuning_and_live_handshake_smoke() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind loopback");
    let addr = listener.local_addr().unwrap();

    let client_handle = std::thread::spawn(move || {
        let mut client = TcpStream::connect(addr).expect("connect");
        configure_aap_tcp_stream(&client).unwrap();
        let mut phone = MockAndroidPhone::new(0x33);

        // Read HU VersionRequest
        let mut buf = [0u8; 256];
        let n = client.read(&mut buf).unwrap();
        flush_tcp_quickack_oneshot(&client);
        let msgs = phone.recv_all(&buf[..n]);
        assert_eq!(msgs[0].msg_type, CTRL_VERSION_REQUEST);

        // Reply VersionResponse
        let resp = phone.send_msg(
            CH_CONTROL,
            true,
            false,
            CTRL_VERSION_RESPONSE,
            vec![0, 1, 0, 7, 0, 0],
        );
        client.write_all(&resp).unwrap();
    });

    let (mut server, _) = listener.accept().unwrap();
    configure_aap_tcp_stream(&server).unwrap();
    assert!(server.nodelay().unwrap());

    let mut hu = AaSession::new(
        HeadUnitProfile::mazda_gen1(),
        LoopbackTestCipher::new(0x33),
        VpuPipeVideoSink::new(Vec::new()),
        RecordingAudioSink::default(),
    );
    hu.on_tcp_connected(VALID_UNIX_SECS).unwrap();
    server.write_all(&hu.take_tx_bytes()).unwrap();

    let mut buf = [0u8; 256];
    let n = server.read(&mut buf).unwrap();
    flush_tcp_quickack_oneshot(&server);
    let evs = hu.feed_tcp(&buf[..n]).unwrap();
    assert!(evs.contains(&AaEvent::VersionNegotiated { major: 1, minor: 7 }));
    assert_eq!(hu.state(), AaSessionState::TlsHandshaking);

    client_handle.join().unwrap();

    // Verify Gear::Reverse maps cleanly via sensor snapshot
    let mut snap = greenlight_aa::VehicleSensorSnapshot::default();
    assert_eq!(
        snap.apply_hal_event(&VehicleEvent::GearChanged {
            gear: Gear::Reverse,
        }),
        Some(SensorType::Gear)
    );
    assert!(snap.encode_sensor_indication(SensorType::Gear).is_some());
}

#[test]
fn video_sps_pps_reinject_across_focus_loss_and_combined_sps_pps_idr() {
    let (mut hu, mut phone) = establish_full_aa_session();
    hu.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let _ = hu.take_tx_bytes();

    // Start video session
    let mut sw = ProtoWriter::new();
    sw.write_int32(1, 7);
    sw.write_uint32(2, 0);
    let vstart = phone.send_msg(CH_VIDEO, false, true, MEDIA_START_INDICATION, sw.into_bytes());
    hu.feed_tcp(&vstart).unwrap();

    // Phone sends a COMBINED [SPS][PPS][IDR] access unit (common on Android 14+ MediaCodec)
    let sps = [0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1E];
    let pps = [0x00, 0x00, 0x01, 0x68, 0xCE, 0x3C, 0x80];
    let idr = [0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21];
    let mut combined_au = Vec::new();
    combined_au.extend_from_slice(&sps);
    combined_au.extend_from_slice(&pps);
    combined_au.extend_from_slice(&idr);

    let extracted = extract_sps_pps_annex_b(&combined_au);
    let mut expected_cfg = Vec::new();
    expected_cfg.extend_from_slice(&sps);
    expected_cfg.extend_from_slice(&pps);
    assert_eq!(extracted, expected_cfg);

    let mut frame1 = 1_000_000u64.to_be_bytes().to_vec();
    frame1.extend_from_slice(&combined_au);
    let f1_wire = phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA_WITH_TIMESTAMP, frame1);
    hu.feed_tcp(&f1_wire).unwrap();
    let _ = hu.take_tx_bytes();
    assert_eq!(hu.video_channel().cached_sps_pps(), expected_cfg.as_slice());
    assert_eq!(hu.video_sink().config_packets(), 0);
    assert_eq!(hu.video_sink().frames_written(), 1);

    // Swap away to ReverseTransient, then swap back to Active -> cached SPS/PPS MUST re-inject
    // automatically right before the next P-frame so CODA960 resumes cleanly!
    hu.apply_focus_mode(ProjectionFocusMode::ReverseTransient)
        .unwrap();
    hu.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let focus_tx = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(focus_tx.len(), 2);
    assert!(focus_tx
        .iter()
        .all(|m| m.channel == CH_VIDEO && m.msg_type == MEDIA_VIDEO_FOCUS_NOTIFICATION));

    let mut pframe = 1_016_667u64.to_be_bytes().to_vec();
    pframe.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x41, 0x9A, 0x22, 0x33]);
    let f2_wire = phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA_WITH_TIMESTAMP, pframe);
    hu.feed_tcp(&f2_wire).unwrap();
    let _ = hu.take_tx_bytes();

    assert_eq!(hu.video_sink().config_packets(), 1);
    assert_eq!(hu.video_sink().frames_written(), 2);
}

#[test]
fn pre_tls_and_post_tls_plaintext_injection_and_mixed_fragments_rejected() {
    // 1. Pre-TLS: unauthenticated ServiceDiscoveryRequest or CH_VIDEO MUST be rejected!
    let mut hu = AaSession::new(
        HeadUnitProfile::mazda_gen1(),
        LoopbackTestCipher::new(0x55),
        VpuPipeVideoSink::new(Vec::new()),
        RecordingAudioSink::default(),
    );
    hu.on_tcp_connected(VALID_UNIX_SECS).unwrap();
    let _ = hu.take_tx_bytes();

    let forged_sdr = AapMessage::new(
        CH_CONTROL,
        true,
        false,
        CTRL_SERVICE_DISCOVERY_REQUEST,
        vec![],
    )
    .encode_frames(None, MAX_FRAME_PAYLOAD)
    .unwrap();
    let err = hu.feed_tcp(&forged_sdr).unwrap_err();
    assert!(matches!(err, AaError::Protocol(_)));

    // 2. Post-TLS: unencrypted Ping/Video injection MUST be rejected directly inside AapDeframer!
    let (mut hu_run, _phone) = establish_full_aa_session();
    let forged_plain_ping = AapMessage::new(CH_CONTROL, true, false, CTRL_PING_REQUEST, vec![8, 1])
        .encode_frames(None, MAX_FRAME_PAYLOAD)
        .unwrap();
    let err2 = hu_run.feed_tcp(&forged_plain_ping).unwrap_err();
    assert!(matches!(
        err2,
        AaError::Frame(FrameError::PostTlsPlaintextViolation { channel: CH_CONTROL })
    ));

    // 3. Deframer rejects mixed encrypted FIRST + plaintext LAST fragments on the same channel!
    let mut deframer = AapDeframer::new();
    let mut enc_c = LoopbackTestCipher::new(0x42);
    enc_c.step_handshake(b"GL_AA_MOCK_TLS_HELLO").unwrap();
    let mut mixed_wire = Vec::new();
    // FIRST encrypted fragment on CH_VIDEO (hdr = 8 bytes, frame_len = 4, total_len = 8)
    mixed_wire.extend_from_slice(&[CH_VIDEO, FLAG_FIRST | FLAG_ENCRYPTED, 0, 4, 0, 0, 0, 8]);
    mixed_wire.extend_from_slice(&enc_c.encrypt(&[0x00, 0x01, 0xAA, 0xBB]).unwrap());
    // LAST plaintext fragment on CH_VIDEO (missing FLAG_ENCRYPTED!)
    mixed_wire.extend_from_slice(&[CH_VIDEO, FLAG_LAST, 0, 4, 0xCC, 0xDD, 0xEE, 0xFF]);

    deframer.push_bytes(&mixed_wire).unwrap();
    let ferr = deframer
        .next_message(Some(&mut enc_c as &mut dyn AapCipher))
        .unwrap_err();
    assert_eq!(
        ferr,
        FrameError::MixedFragmentEncryption { channel: CH_VIDEO }
    );
}

#[test]
fn byebye_clears_active_hud_and_session_cleanly_reconnects() {
    let (mut hu, mut phone) = establish_full_aa_session();
    hu.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let _ = hu.take_tx_bytes();

    // Activate Mazda ADD HUD turn-by-turn guidance
    let mut ns = ProtoWriter::new();
    ns.write_uint32(1, 1);
    let ns_wire = phone.send_msg(CH_NAV_STATUS, false, true, NAV_STATUS_UPDATE, ns.into_bytes());
    hu.feed_tcp(&ns_wire).unwrap();

    let mut nt = ProtoWriter::new();
    nt.write_string(1, "I-90 W");
    nt.write_uint32(2, 1); // LEFT
    nt.write_uint32(3, 4); // NORMAL
    let nt_wire = phone.send_msg(CH_NAV_STATUS, false, true, NAV_TURN_EVENT, nt.into_bytes());
    let _ = hu.feed_tcp(&nt_wire).unwrap();
    let _ = hu.drain_hal_commands();

    // Peer sends ByeByeRequest while nav is active -> MUST clear HUD & emit ClearHud!
    let bye = phone.send_msg(CH_CONTROL, true, true, CTRL_BYEBYE_REQUEST, vec![8, 1]);
    let evs = hu.feed_tcp(&bye).unwrap();
    assert!(evs.contains(&AaEvent::HudUpdate(HudCommand::ClearHud)));
    assert!(evs.contains(&AaEvent::PeerByeBye));
    assert!(hu
        .drain_hal_commands()
        .contains(&CarCommand::Hud(HudCommand::ClearHud)));
    assert!(hu.open_channels().is_empty());

    // Reconnect on the EXACT SAME `AaSession` instance (fresh TLS cipher reset + clean state)!
    hu.on_tcp_connected(VALID_UNIX_SECS).unwrap();
    assert_eq!(hu.state(), AaSessionState::VersionNegotiating);
    let mut phone2 = MockAndroidPhone::new(0x5A);
    let ver_req = phone2.recv_all(&hu.take_tx_bytes());
    assert_eq!(ver_req[0].msg_type, CTRL_VERSION_REQUEST);
    let ver_resp = phone2.send_msg(
        CH_CONTROL,
        true,
        false,
        CTRL_VERSION_RESPONSE,
        vec![0, 1, 0, 7, 0, 0],
    );
    let evs2 = hu.feed_tcp(&ver_resp).unwrap();
    assert!(evs2.contains(&AaEvent::VersionNegotiated { major: 1, minor: 7 }));
    assert_eq!(hu.state(), AaSessionState::TlsHandshaking);
}

struct FailingCarPlayProvider {
    connected: bool,
    fail_on_teardown: bool,
    focus_mode: Option<ProjectionFocusMode>,
}

impl ProjectionProvider for FailingCarPlayProvider {
    fn kind(&self) -> ProjectionKind {
        ProjectionKind::CarPlay
    }
    fn is_connected(&self) -> bool {
        self.connected
    }
    fn set_focus(&mut self, focused: bool) -> Result<(), HalError> {
        self.set_focus_mode(if focused {
            ProjectionFocusMode::Active
        } else {
            ProjectionFocusMode::BackgroundWarm
        })
    }
    fn handle_input(&mut self, _event: &InputEvent) -> Result<(), HalError> {
        Ok(())
    }
}

impl ManagedProjectionProvider for FailingCarPlayProvider {
    fn set_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), HalError> {
        if self.fail_on_teardown && mode != ProjectionFocusMode::Active {
            return Err(HalError("simulated broken CarPlay transport".into()));
        }
        self.focus_mode = Some(mode);
        Ok(())
    }

    fn release_held_inputs(&mut self) -> Result<(), HalError> {
        if self.fail_on_teardown {
            return Err(HalError("simulated HID release error".into()));
        }
        Ok(())
    }
}

#[test]
fn p0_1_and_p0_5_failing_provider_never_wedges_reverse_and_mid_reverse_switch_deactivates_suspended() {
    // 1. P0-1: Failing provider MUST NOT abort or wedge FMVSS 111 BackupCamera preemption!
    let mut switcher = ProjectionSwitcher::new();
    switcher.register(Box::new(FailingCarPlayProvider {
        connected: true,
        fail_on_teardown: true,
        focus_mode: None,
    }));
    switcher.sync_connectivity(true).unwrap();
    assert_eq!(
        switcher.active_surface(),
        ProjectionSurface::Projection(ProjectionKind::CarPlay)
    );

    let rev_on = switcher.on_reverse_changed(true).unwrap();
    assert_eq!(rev_on.active_surface, ProjectionSurface::BackupCamera);
    assert_eq!(
        rev_on.plane_action,
        PlaneSwapAction::ShowBackupCamera {
            suspended_projection: Some(ProjectionKind::CarPlay),
        }
    );
    assert!(switcher.is_reverse_engaged());

    // Switching to Native mid-Reverse & exiting Reverse MUST NOT abort on failing CarPlay teardown!
    switcher.switch_to_native().unwrap();
    let rev_off = switcher.on_reverse_changed(false).unwrap();
    assert_eq!(rev_off.active_surface, ProjectionSurface::Native);
    assert!(rev_off
        .hal_commands
        .contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
            stream: AudioStream::Media,
        })));

    // 2. P0-5: Active AA -> Reverse -> switch to CarPlay mid-Reverse -> Reverse exit MUST
    // transition suspended AA to BackgroundWarm & release AA's Media focus!
    let (mut hu_aa, mut phone) = establish_full_aa_session();
    hu_aa.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let _ = hu_aa.take_tx_bytes();
    let mut af = ProtoWriter::new();
    af.write_uint32(1, AudioFocusRequestType::Gain as u32);
    let af_wire = phone.send_msg(CH_CONTROL, true, true, CTRL_AUDIO_FOCUS_REQUEST, af.into_bytes());
    hu_aa.feed_tcp(&af_wire).unwrap();
    let _ = hu_aa.drain_hal_commands();
    let _ = hu_aa.take_tx_bytes();
    assert!(hu_aa.owned_audio_streams().contains(&AudioStream::Media));

    let cp_shared = Arc::new(Mutex::new(MockCarPlayState {
        connected: true,
        focus_mode: None,
        inputs_received: Vec::new(),
        night_mode: true,
        release_held_inputs_calls: 0,
    }));

    let mut sw2 = ProjectionSwitcher::new();
    sw2.register(Box::new(hu_aa));
    sw2.register(Box::new(MockCarPlayProvider {
        shared: Arc::clone(&cp_shared),
    }));
    sw2.switch_to_projection(ProjectionKind::AndroidAuto).unwrap();
    sw2.on_reverse_changed(true).unwrap();
    assert_eq!(sw2.suspended_projection(), Some(ProjectionKind::AndroidAuto));

    // User switches target to CarPlay while Reverse is engaged
    sw2.switch_to_projection(ProjectionKind::CarPlay).unwrap();
    assert_eq!(sw2.active_surface(), ProjectionSurface::BackupCamera);

    // Exiting Reverse activates CarPlay AND cleanly deactivates suspended Android Auto!
    let out = sw2.on_reverse_changed(false).unwrap();
    assert_eq!(
        out.active_surface,
        ProjectionSurface::Projection(ProjectionKind::CarPlay)
    );
    assert_eq!(sw2.suspended_projection(), None);
    assert_eq!(
        out.plane_action,
        PlaneSwapAction::ActivateProjection {
            target: ProjectionKind::CarPlay,
            deactivated: Some(ProjectionKind::AndroidAuto),
            request_keyframe: true,
        }
    );
    assert!(out
        .hal_commands
        .contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
            stream: AudioStream::Media,
        })));
}

#[test]
fn p0_2_deframer_bounds_pre_tls_oom_post_tls_plaintext_zero_cont_and_length_mismatch() {
    // 1. rx_buf hard cap (128 KiB) prevents unbounded buffering
    let mut deframer = AapDeframer::new();
    let giant = vec![0u8; MAX_RX_BUF_BYTES + 1];
    assert_eq!(
        deframer.push_bytes(&giant),
        Err(FrameError::RxBufferOverflow(MAX_RX_BUF_BYTES + 1))
    );

    // 2. Pre-TLS policy rejects non-zero channels immediately BEFORE buffering into partials!
    deframer.set_tls_policy(TlsFramePolicy::PreTlsControlOnly);
    let non_ch0_frag = [CH_VIDEO, FLAG_FIRST, 0, 4, 0, 0, 0, 16, 1, 2, 3, 4];
    deframer.push_bytes(&non_ch0_frag).unwrap();
    assert_eq!(
        deframer.next_message(None),
        Err(FrameError::PreTlsViolation { channel: CH_VIDEO })
    );

    // 3. Concurrent partials cap (MAX_CONCURRENT_PARTIALS = 10) blocks 256-channel OOM!
    let mut df_cap = AapDeframer::new();
    for ch in 0..(MAX_CONCURRENT_PARTIALS as u8) {
        let frag = [ch, FLAG_FIRST, 0, 4, 0, 0, 0, 32, 0, 1, 2, 3];
        df_cap.push_bytes(&frag).unwrap();
        assert_eq!(df_cap.next_message(None).unwrap(), None);
    }
    let over_ch = MAX_CONCURRENT_PARTIALS as u8;
    let frag_over = [over_ch, FLAG_FIRST, 0, 4, 0, 0, 0, 32, 0, 1, 2, 3];
    df_cap.push_bytes(&frag_over).unwrap();
    assert_eq!(
        df_cap.next_message(None),
        Err(FrameError::TooManyPartials(MAX_CONCURRENT_PARTIALS + 1))
    );

    // 4. 0-byte continuation frame rejected (prevents infinite empty-continuation CPU DoS)
    let mut df_zero = AapDeframer::new();
    df_zero
        .push_bytes(&[CH_VIDEO, FLAG_FIRST, 0, 4, 0, 0, 0, 8, 0, 1, 2, 3])
        .unwrap();
    assert_eq!(df_zero.next_message(None).unwrap(), None);
    df_zero.push_bytes(&[CH_VIDEO, 0, 0, 0]).unwrap();
    assert_eq!(
        df_zero.next_message(None),
        Err(FrameError::EmptyContinuation { channel: CH_VIDEO })
    );

    // 5. Length mismatch on LAST fragment (expected 10, got 8) rejected!
    let mut df_len = AapDeframer::new();
    df_len
        .push_bytes(&[CH_VIDEO, FLAG_FIRST, 0, 4, 0, 0, 0, 10, 0, 1, 2, 3])
        .unwrap();
    assert_eq!(df_len.next_message(None).unwrap(), None);
    df_len
        .push_bytes(&[CH_VIDEO, FLAG_LAST, 0, 4, 4, 5, 6, 7])
        .unwrap();
    assert_eq!(
        df_len.next_message(None),
        Err(FrameError::LengthMismatch {
            channel: CH_VIDEO,
            expected: 10,
            actual: 8,
        })
    );

    // 6. Control-flag mismatch on continuation rejected, and duplicate FIRST rejected!
    let mut df_ctrl = AapDeframer::new();
    df_ctrl
        .push_bytes(&[CH_VIDEO, FLAG_FIRST, 0, 4, 0, 0, 0, 8, 0, 1, 2, 3])
        .unwrap();
    assert_eq!(df_ctrl.next_message(None).unwrap(), None);
    df_ctrl
        .push_bytes(&[CH_VIDEO, FLAG_LAST | FLAG_CONTROL, 0, 4, 4, 5, 6, 7])
        .unwrap();
    assert_eq!(
        df_ctrl.next_message(None),
        Err(FrameError::MixedFragmentControl { channel: CH_VIDEO })
    );
    df_ctrl
        .push_bytes(&[CH_VIDEO, FLAG_FIRST, 0, 4, 0, 0, 0, 8, 0, 1, 2, 3])
        .unwrap();
    assert_eq!(
        df_ctrl.next_message(None),
        Err(FrameError::DuplicateFirstFrame { channel: CH_VIDEO })
    );

    // 7. Post-TLS policy rejects plaintext non-final fragment BEFORE partial insertion!
    let mut df_post = AapDeframer::new();
    df_post.set_tls_policy(TlsFramePolicy::PostTlsEncryptedOnly);
    df_post
        .push_bytes(&[CH_VIDEO, FLAG_FIRST, 0, 4, 0, 0, 0, 8, 0, 1, 2, 3])
        .unwrap();
    assert_eq!(
        df_post.next_message(None),
        Err(FrameError::PostTlsPlaintextViolation { channel: CH_VIDEO })
    );
}

#[test]
fn p0_3_state_machine_rejects_disconnected_bypass_post_tls_downgrade_and_unopened_channels() {
    // 1. Disconnected session MUST reject VersionResponse (cannot bypass 2020 TLS clock gate!)
    let mut hu_disc = AaSession::new(
        HeadUnitProfile::mazda_gen1(),
        LoopbackTestCipher::new(0x5A),
        VpuPipeVideoSink::new(Vec::new()),
        RecordingAudioSink::default(),
    );
    let ver_wire = AapMessage::new(CH_CONTROL, true, false, CTRL_VERSION_RESPONSE, vec![0, 1, 0, 7, 0, 0])
        .encode_frames(None, MAX_FRAME_PAYLOAD)
        .unwrap();
    assert!(matches!(hu_disc.feed_tcp(&ver_wire), Err(AaError::Protocol(_))));
    assert_eq!(hu_disc.state(), AaSessionState::Disconnected);

    // 2. Running session MUST reject encrypted VersionResponse & SslHandshake (no state downgrade!)
    let (mut hu, mut phone) = establish_full_aa_session();
    let enc_ver = phone.send_msg(CH_CONTROL, true, true, CTRL_VERSION_RESPONSE, vec![0, 1, 0, 7, 0, 0]);
    assert!(matches!(hu.feed_tcp(&enc_ver), Err(AaError::Protocol(_))));
    assert_eq!(hu.state(), AaSessionState::Running);

    let enc_ssl = phone.send_msg(CH_CONTROL, true, true, CTRL_SSL_HANDSHAKE, b"downgrade".to_vec());
    assert!(matches!(hu.feed_tcp(&enc_ssl), Err(AaError::Protocol(_))));
    assert_eq!(hu.state(), AaSessionState::Running);

    // 3. Unopened channel traffic (CH_AUDIO_SYSTEM was never opened) MUST be rejected!
    let unopened_msg = phone.send_msg(
        greenlight_aa::channels::CH_AUDIO_SYSTEM,
        false,
        true,
        MEDIA_SETUP_REQUEST,
        vec![],
    );
    assert!(matches!(hu.feed_tcp(&unopened_msg), Err(AaError::Protocol(_))));

    // 4. Mismatched ChannelOpenRequest header vs payload channel MUST be rejected!
    let mut bad_open = ProtoWriter::new();
    bad_open.write_int32(1, 0);
    bad_open.write_uint32(2, u32::from(CH_VIDEO));
    let mismatch_wire = phone.send_msg(
        greenlight_aa::channels::CH_AUDIO_SYSTEM,
        true,
        true,
        CTRL_CHANNEL_OPEN_REQUEST,
        bad_open.into_bytes(),
    );
    assert!(matches!(hu.feed_tcp(&mismatch_wire), Err(AaError::Protocol(_))));
}

#[test]
fn p0_4_background_and_reverse_gate_vpu_video_focus_nav_focus_and_hud() {
    // Session starts in BackgroundWarm (focus = Native) -> NEVER grants Projected or writes VPU!
    let (mut hu, mut phone) = establish_full_aa_session();
    assert_eq!(hu.focus_mode(), ProjectionFocusMode::BackgroundWarm);
    assert_eq!(hu.video_channel().focus, VideoFocusMode::Native);

    // 1. Phone requests VideoFocus while AA is BackgroundWarm -> MUST receive Native (2), NOT Projected!
    let vfreq = phone.send_msg(CH_VIDEO, false, true, MEDIA_VIDEO_FOCUS_REQUEST, vec![]);
    hu.feed_tcp(&vfreq).unwrap();
    let vfresp = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(vfresp[0].msg_type, MEDIA_VIDEO_FOCUS_NOTIFICATION);
    let mut pr = ProtoReader::new(&vfresp[0].payload);
    let (_, mode_val) = pr.next_field().unwrap().unwrap();
    assert_eq!(mode_val.as_u32(1).unwrap(), VideoFocusMode::Native as u32);

    // 2. Phone sends H.264 SPS/PPS + IDR while AA is BackgroundWarm -> MUST NOT write to VPU sink,
    //    yet MUST cache SPS/PPS and reply MediaAck so session stays warm!
    let sps_pps = vec![0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E, 0, 0, 0, 1, 0x68, 0xCE, 0x3C, 0x80];
    let bg_cfg = phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA, sps_pps.clone());
    hu.feed_tcp(&bg_cfg).unwrap();
    let ack1 = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(ack1[0].msg_type, MEDIA_ACK_INDICATION);

    let mut bg_idr = 1000u64.to_be_bytes().to_vec();
    bg_idr.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0xAA, 0xBB]);
    let bg_idr_wire = phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA_WITH_TIMESTAMP, bg_idr);
    hu.feed_tcp(&bg_idr_wire).unwrap();
    let ack2 = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(ack2[0].msg_type, MEDIA_ACK_INDICATION);
    assert_eq!(hu.video_sink().config_packets(), 0);
    assert_eq!(hu.video_sink().frames_written(), 0);
    assert_eq!(hu.video_sink().bytes_written(), 0);
    assert_eq!(hu.video_channel().cached_sps_pps(), sps_pps);

    // 3. Phone requests NavFocus & sends HUD turn while BackgroundWarm -> denied (NAV_FOCUS_NATIVE) & zero HUD!
    let nav_req = phone.send_msg(CH_CONTROL, true, true, CTRL_NAV_FOCUS_REQUEST, vec![8, 2]);
    hu.feed_tcp(&nav_req).unwrap();
    let nav_resp = phone.recv_all(&hu.take_tx_bytes());
    assert_eq!(nav_resp[0].msg_type, CTRL_NAV_FOCUS_RESPONSE);
    let mut nr = ProtoReader::new(&nav_resp[0].payload);
    assert_eq!(nr.next_field().unwrap().unwrap().1.as_u32(1).unwrap(), 1); // NAV_FOCUS_NATIVE

    let mut ns = ProtoWriter::new();
    ns.write_uint32(1, 1);
    hu.feed_tcp(&phone.send_msg(CH_NAV_STATUS, false, true, NAV_STATUS_UPDATE, ns.into_bytes()))
        .unwrap();
    let mut nt = ProtoWriter::new();
    nt.write_string(1, "Background St");
    nt.write_uint32(2, 2);
    nt.write_uint32(3, 4);
    let evs = hu
        .feed_tcp(&phone.send_msg(CH_NAV_STATUS, false, true, NAV_TURN_EVENT, nt.into_bytes()))
        .unwrap();
    assert!(evs.is_empty());
    assert!(hu.drain_hal_commands().is_empty());

    // 4. Once activated, cached SPS/PPS auto-injects before the very next P-frame!
    hu.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let _ = hu.take_tx_bytes();
    let mut pf = 2000u64.to_be_bytes().to_vec();
    pf.extend_from_slice(&[0, 0, 0, 1, 0x41, 0x9A, 0x22, 0x33]);
    hu.feed_tcp(&phone.send_msg(CH_VIDEO, false, true, MEDIA_DATA_WITH_TIMESTAMP, pf))
        .unwrap();
    assert_eq!(hu.video_sink().config_packets(), 1);
    assert_eq!(hu.video_sink().frames_written(), 1);
}

#[test]
fn p0_5_audio_focus_releases_voice_nav_never_kills_carplay_and_tcp_disconnect_cleans_up() {
    let (mut hu, mut phone) = establish_full_aa_session();

    // 1. While AA is BackgroundWarm (CarPlay owns Media), incoming AA AudioFocusRequest(Gain)
    //    MUST NOT emit ReleaseFocus { Media } (which would kill CarPlay's music)!
    let mut gain = ProtoWriter::new();
    gain.write_uint32(1, AudioFocusRequestType::Gain as u32);
    let bg_af = phone.send_msg(CH_CONTROL, true, true, CTRL_AUDIO_FOCUS_REQUEST, gain.into_bytes());
    hu.feed_tcp(&bg_af).unwrap();
    assert!(hu.drain_hal_commands().is_empty());
    assert_eq!(hu.audio_focus(), AudioFocusState::LossTransient);

    // 2. Activate AA -> request GainTransient (Voice) & GainTransientMayDuck (Navigation) ->
    //    Release MUST release BOTH Voice AND Navigation (zero permanent ducking leak)!
    hu.apply_focus_mode(ProjectionFocusMode::Active).unwrap();
    let _ = hu.take_tx_bytes();

    for req_t in [
        AudioFocusRequestType::GainTransient,
        AudioFocusRequestType::GainTransientMayDuck,
    ] {
        let mut w = ProtoWriter::new();
        w.write_uint32(1, req_t as u32);
        hu.feed_tcp(&phone.send_msg(CH_CONTROL, true, true, CTRL_AUDIO_FOCUS_REQUEST, w.into_bytes()))
            .unwrap();
    }
    let _ = hu.drain_hal_commands();
    assert!(hu.owned_audio_streams().contains(&AudioStream::Voice));
    assert!(hu.owned_audio_streams().contains(&AudioStream::Navigation));

    let mut rel = ProtoWriter::new();
    rel.write_uint32(1, AudioFocusRequestType::Release as u32);
    hu.feed_tcp(&phone.send_msg(CH_CONTROL, true, true, CTRL_AUDIO_FOCUS_REQUEST, rel.into_bytes()))
        .unwrap();
    let rel_cmds = hu.drain_hal_commands();
    assert!(rel_cmds.contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
        stream: AudioStream::Voice,
    })));
    assert!(rel_cmds.contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
        stream: AudioStream::Navigation,
    })));
    assert!(hu.owned_audio_streams().is_empty());

    // 3. Unexpected TCP EOF (`on_tcp_disconnected`): starts Media audio, holds touch, enables HUD,
    //    then drops TCP abruptly -> MUST release audio focus, stop audio sink, clear HUD, clear inputs!
    let mut gain2 = ProtoWriter::new();
    gain2.write_uint32(1, AudioFocusRequestType::Gain as u32);
    hu.feed_tcp(&phone.send_msg(CH_CONTROL, true, true, CTRL_AUDIO_FOCUS_REQUEST, gain2.into_bytes()))
        .unwrap();
    let mut astart = ProtoWriter::new();
    astart.write_int32(1, 9);
    astart.write_uint32(2, 0);
    hu.feed_tcp(&phone.send_msg(CH_AUDIO_MEDIA, false, true, MEDIA_START_INDICATION, astart.into_bytes()))
        .unwrap();
    hu.send_input_at(
        &InputEvent::Touch {
            slot: 0,
            x: 100,
            y: 100,
            phase: TouchPhase::Down,
        },
        50_000,
    )
    .unwrap();
    let mut ns = ProtoWriter::new();
    ns.write_uint32(1, 1);
    hu.feed_tcp(&phone.send_msg(CH_NAV_STATUS, false, true, NAV_STATUS_UPDATE, ns.into_bytes()))
        .unwrap();
    let mut nt = ProtoWriter::new();
    nt.write_string(1, "Drop Rd");
    nt.write_uint32(2, 1);
    nt.write_uint32(3, 4);
    hu.feed_tcp(&phone.send_msg(CH_NAV_STATUS, false, true, NAV_TURN_EVENT, nt.into_bytes()))
        .unwrap();
    let _ = hu.drain_hal_commands();

    let disc_evs = hu.on_tcp_disconnected();
    assert!(disc_evs.contains(&AaEvent::Disconnected));
    assert!(disc_evs.contains(&AaEvent::HudUpdate(HudCommand::ClearHud)));
    let disc_cmds = hu.drain_hal_commands();
    assert!(disc_cmds.contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
        stream: AudioStream::Media,
    })));
    assert!(disc_cmds.contains(&CarCommand::Hud(HudCommand::ClearHud)));
    assert!(hu.audio_sink().stops.contains(&CH_AUDIO_MEDIA));
    assert!(!hu.has_held_inputs());
    assert_eq!(hu.state(), AaSessionState::Disconnected);
    assert!(hu.take_tx_bytes().is_empty());
}

#[test]
fn p0_6_and_p1_rotary_i32_min_wpp_redaction_validation_proto_tags_and_separate_sps_pps() {
    // 1. P0-6: `Rotary { delta: i32::MIN }` MUST NOT panic in debug OR OOM-loop in release!
    let mut enc = greenlight_aa::AaInputEncoder::new(800, 480);
    let reps = enc.encode_hal_input(
        &InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: i32::MIN,
        },
        1000,
    );
    assert_eq!(reps.len(), 8);
    assert!(reps.iter().all(|r| matches!(
        r,
        AaInputReport::Relative {
            scan_code: REL_SCAN_ROTARY_WHEEL,
            delta: -1,
            ..
        }
    )));

    // 2. P1-1: WifiApConfig redacts passphrase in Debug & validates parameters cleanly
    let ap = WifiApConfig::mazda_default("Mazda-AA", "SuperSecretWPA2!", "aa:bb:cc:dd:ee:ff");
    let dbg = format!("{ap:?}");
    assert!(!dbg.contains("SuperSecretWPA2!"));
    assert!(dbg.contains("<redacted>"));
    assert!(ap.validate().is_ok());

    let bad_ap = WifiApConfig::mazda_default("", "short", "not-a-mac");
    assert!(matches!(bad_ap.validate(), Err(WppError::InvalidConfig(_))));

    // 3. P1-2: WppFrameDecoder drains malformed frame before returning error (no permanent wedge!)
    let mut dec = WppFrameDecoder::new();
    // Frame 1: malformed protobuf (field tag 0) on WifiStartRequest
    dec.push(&[0x00, 0x01, 0x00, 0x01, 0x00]).unwrap();
    // Frame 2: valid WifiVersionRequest right behind it
    dec.push(&[0x00, 0x00, 0x00, 0x04]).unwrap();
    assert!(dec.next_message().is_err());
    assert_eq!(dec.next_message().unwrap(), Some(WppMessage::WifiVersionRequest));

    // 4. P1-3: 64-bit protobuf tag > u32::MAX rejected instead of truncated
    let mut bad_tag = ProtoWriter::new();
    bad_tag.write_varint_raw(1u64 << 35);
    bad_tag.write_varint_raw(1);
    assert_eq!(
        ProtoReader::new(bad_tag.as_bytes()).next_field(),
        Err(ProtoError::InvalidTag)
    );

    // 5. P1-4: Separate SPS packet followed by separate PPS packet preserves BOTH independently,
    //    and [SPS][P-slice] is delivered as video (NOT dropped as config-only)!
    let mut vch = greenlight_aa::AaVideoChannel::new();
    let mut vsink = VpuPipeVideoSink::new(Vec::new());
    vch.set_focus(VideoFocusMode::Projected, true, &mut vsink);
    let sps = vec![0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E];
    let pps = vec![0, 0, 0, 1, 0x68, 0xCE, 0x3C, 0x80];
    vch.on_message(MEDIA_DATA, &sps, &mut vsink).unwrap();
    vch.on_message(MEDIA_DATA, &pps, &mut vsink).unwrap();
    let mut expected = sps.clone();
    expected.extend_from_slice(&pps);
    assert_eq!(vch.cached_sps_pps(), expected);
    assert_eq!(vsink.config_packets(), 2);

    // Combined [SPS][P-slice] (nal_count == 2, has_vcl == true) MUST be delivered as video frame!
    let mut sps_plus_p = sps;
    sps_plus_p.extend_from_slice(&[0, 0, 0, 1, 0x41, 0x9A, 0x11, 0x22]);
    vch.on_message(MEDIA_DATA, &sps_plus_p, &mut vsink).unwrap();
    assert_eq!(vsink.frames_written(), 1);
}

#[test]
fn p1_1_repeated_send_ping_never_resets_unacked_keepalive_timeout() {
    let (mut hu, _phone) = establish_full_aa_session();

    // Send repeated 3 s keepalive probes without any CTRL_PING_RESPONSE:
    // the FIRST unacked timestamp (1_000 ms) must be preserved so 10 s timeout fires at 11_000 ms!
    hu.send_ping(1_000).unwrap();
    let _ = hu.take_tx_bytes();
    assert!(!hu.is_keepalive_timed_out(4_000, 10_000));

    hu.send_ping(4_000).unwrap();
    let _ = hu.take_tx_bytes();
    hu.send_ping(7_000).unwrap();
    let _ = hu.take_tx_bytes();
    hu.send_ping(10_000).unwrap();
    let _ = hu.take_tx_bytes();

    assert!(
        hu.is_keepalive_timed_out(11_000, 10_000),
        "repeated send_ping without pong must NOT postpone keepalive timeout!"
    );
}
