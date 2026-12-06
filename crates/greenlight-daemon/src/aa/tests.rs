use super::bridge::{AA_VPU_DRAIN_GRACE_MS, CarPlayDirective, ProjectionCoordinator};
use super::rfcomm::{
    BtCoexExecutor, drive_wpp_stream, format_bt_bdaddr_le, load_runtime_wifi_ap_config,
};
use super::tls::{MAX_PEM_FILE_BYTES, OpenSslBioCipher, TlsRole, read_pem_file_secure};
use super::transport::{
    AaTcpTimeouts, AaWorkerCmd, AaWorkerMailbox, AaWorkerShared, AlsaAaAudioSink,
    MAX_AA_CTRL_CMDS, VpuStreamVideoSink, is_valid_alsa_device, run_aa_tcp_server,
    run_aa_tcp_server_with_timeouts,
};
use super::AaRuntimeConfig;
use greenlight_aa::channels::{
    AAP_VERSION_MAJOR, AAP_VERSION_MINOR, CH_AUDIO_MEDIA, CH_CONTROL, CH_INPUT, CH_SENSOR,
    CH_VIDEO, CTRL_AUTH_COMPLETE, CTRL_CHANNEL_OPEN_REQUEST, CTRL_CHANNEL_OPEN_RESPONSE,
    CTRL_PING_REQUEST, CTRL_SERVICE_DISCOVERY_REQUEST, CTRL_SERVICE_DISCOVERY_RESPONSE,
    CTRL_SSL_HANDSHAKE, CTRL_VERSION_REQUEST, CTRL_VERSION_RESPONSE,
};
use greenlight_aa::frame::{AapDeframer, AapMessage, MAX_FRAME_PAYLOAD, TlsFramePolicy};
use greenlight_aa::input::INPUT_EVENT_INDICATION;
use greenlight_aa::proto::ProtoWriter;
use greenlight_aa::video::{
    H264NalInfo, MEDIA_ACK_INDICATION, MEDIA_DATA, MEDIA_DATA_WITH_TIMESTAMP,
    MEDIA_SETUP_REQUEST, MEDIA_SETUP_RESPONSE, MEDIA_START_INDICATION,
    MEDIA_VIDEO_FOCUS_NOTIFICATION, VideoFocusMode, VideoSink,
};
use greenlight_aa::wpp::{WppFrameDecoder, WppMessage};
use greenlight_aa::{
    AapCipher, AudioSink, HeadUnitProfile, LoopbackTestCipher, NullAudioSink, PlaneSwapAction,
    ProjectionFocusMode, ProjectionSurface,
};
use greenlight_hal::{
    AudioCommand, AudioStream, CarCommand, CarKey, InputEvent, ProjectionKind, RotaryId,
    TouchPhase, VehicleEvent,
};
use std::fs;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

fn temp_test_dir(tag: &str) -> PathBuf {
    let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "gl_aa_adapter_test_{tag}_{}_{seq}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// Generate a real ephemeral ECDSA P-256 self-signed X.509 cert + key via system `openssl`.
fn generate_test_cert_key(dir: &std::path::Path) -> (PathBuf, PathBuf) {
    let cert_path = dir.join("hu-cert.pem");
    let key_path = dir.join("hu-key.pem");
    let openssl_bin = if std::path::Path::new("/opt/homebrew/opt/openssl@3/bin/openssl").is_file() {
        "/opt/homebrew/opt/openssl@3/bin/openssl"
    } else {
        "openssl"
    };
    let status = Command::new(openssl_bin)
        .args([
            "req",
            "-x509",
            "-newkey",
            "ec",
            "-pkeyopt",
            "ec_paramgen_curve:prime256v1",
            "-nodes",
            "-days",
            "2",
            "-subj",
            "/CN=Greenlight-AA-Test",
            "-keyout",
            key_path.to_str().unwrap(),
            "-out",
            cert_path.to_str().unwrap(),
        ])
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .expect("openssl CLI required for real TLS adapter test");
    assert!(status.success(), "openssl req failed with {status}");
    (cert_path, key_path)
}

fn wait_until(timeout_ms: u64, mut cond: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    while Instant::now() < deadline {
        if cond() {
            return true;
        }
        thread::sleep(Duration::from_millis(5));
    }
    cond()
}

fn read_aap_msg_from_stream(
    stream: &mut TcpStream,
    deframer: &mut AapDeframer,
    cipher: Option<&mut dyn AapCipher>,
    timeout: Duration,
) -> AapMessage {
    let deadline = Instant::now() + timeout;
    let mut chunk = [0u8; 4096];
    let mut cipher_opt = cipher;
    loop {
        let next = match cipher_opt.as_deref_mut() {
            Some(c) => deframer.next_message(Some(c)),
            None => deframer.next_message(None),
        }
        .expect("AAP deframe failed");
        if let Some(msg) = next {
            return msg;
        }
        assert!(Instant::now() < deadline, "timed out waiting for AAP message");
        match stream.read(&mut chunk) {
            Ok(0) => panic!("unexpected TCP EOF while waiting for AAP message"),
            Ok(n) => deframer.push_bytes(&chunk[..n]).unwrap(),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::TimedOut
                        | std::io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => panic!("TCP read failed: {e}"),
        }
    }
}

fn write_aap_msg(
    stream: &mut TcpStream,
    channel: u8,
    is_control: bool,
    encrypted: bool,
    msg_type: u16,
    payload: Vec<u8>,
    cipher: Option<&mut dyn AapCipher>,
) {
    let msg = AapMessage::new(channel, is_control, encrypted, msg_type, payload);
    let wire = msg
        .encode_frames(cipher, MAX_FRAME_PAYLOAD)
        .expect("AAP encode failed");
    stream.write_all(&wire).unwrap();
    stream.flush().unwrap();
}

#[derive(Default)]
struct RecordingCoex {
    sdp_channels: Mutex<Vec<u8>>,
    coex_calls: Mutex<Vec<(Option<String>, bool, bool)>>,
}

impl BtCoexExecutor for RecordingCoex {
    fn register_wpp_sdp(&self, channel: u8) -> Result<(), String> {
        self.sdp_channels.lock().unwrap().push(channel);
        Ok(())
    }

    fn configure_bt_coex(
        &self,
        peer_mac: Option<&str>,
        block_a2dp_avdtp: bool,
        keep_hfp_alive: bool,
        _shutdown: &AtomicBool,
    ) -> Result<(), String> {
        self.coex_calls
            .lock()
            .unwrap()
            .push((peer_mac.map(str::to_string), block_a2dp_avdtp, keep_hfp_alive));
        Ok(())
    }
}

#[test]
fn openssl_bio_cipher_real_tls12_handshake_encrypt_decrypt_and_reset() {
    assert!(
        OpenSslBioCipher::is_openssl_available(),
        "OpenSSL 3.x libssl/libcrypto must be loadable on host"
    );
    let dir = temp_test_dir("tls");
    let (cert_path, key_path) = generate_test_cert_key(&dir);

    // Symlink must be rejected by O_NOFOLLOW PEM loader
    let evil_link = dir.join("evil-link.pem");
    std::os::unix::fs::symlink(&cert_path, &evil_link).unwrap();
    assert!(
        read_pem_file_secure(&evil_link, MAX_PEM_FILE_BYTES).is_err(),
        "symlinked PEM must fail closed"
    );

    let mut client =
        OpenSslBioCipher::from_pem_files(TlsRole::Client, &cert_path, &key_path).unwrap();
    let mut server =
        OpenSslBioCipher::from_pem_files(TlsRole::Server, &cert_path, &key_path).unwrap();

    // Run 2 full TLS 1.2 handshakes separated by `reset()` to prove clean reconnect semantics.
    for round in 0..2 {
        if round > 0 {
            client.reset();
            server.reset();
        }
        assert!(!client.is_established());
        assert!(!server.is_established());

        let mut c2s = client.step_handshake(&[]).unwrap();
        assert!(!c2s.is_empty(), "client must emit TLS 1.2 ClientHello");
        for _ in 0..8 {
            if !c2s.is_empty() {
                let s2c = server.step_handshake(&c2s).unwrap();
                c2s = if !s2c.is_empty() {
                    client.step_handshake(&s2c).unwrap()
                } else {
                    Vec::new()
                };
            }
            if client.is_established() && server.is_established() {
                break;
            }
        }
        assert!(client.is_established(), "round {round}: client TLS failed");
        assert!(server.is_established(), "round {round}: server TLS failed");

        let msg_a = b"\x00\x05hello-from-mazda-head-unit";
        let ct_a = client.encrypt(msg_a).unwrap();
        assert_ne!(ct_a.as_slice(), msg_a.as_slice());
        assert_eq!(server.decrypt(&ct_a).unwrap(), msg_a);

        let msg_b = b"\x00\x06hello-from-android-phone-with-h264-payload";
        let ct_b = server.encrypt(msg_b).unwrap();
        assert_eq!(client.decrypt(&ct_b).unwrap(), msg_b);
    }

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn wpp_rfcomm_bootstrap_applies_a2dp_block_hfp_keepalive_and_guards_credentials() {
    assert_eq!(
        format_bt_bdaddr_le([0x66, 0x55, 0x44, 0x33, 0x22, 0x11]),
        "11:22:33:44:55:66"
    );

    let dir = temp_test_dir("wpp");
    let ssid_p = dir.join("ssid");
    let psk_p = dir.join("psk");
    let mac_p = dir.join("mac");
    fs::write(&ssid_p, "Greenlight-AP\n").unwrap();
    fs::write(&mac_p, "aa:bb:cc:dd:ee:ff\n").unwrap();

    // Forbidden legacy passphrase MUST be rejected fail-closed.
    fs::write(&psk_p, "greenlight2026\n").unwrap();
    assert!(load_runtime_wifi_ap_config("192.168.100.1", 5277, &ssid_p, &psk_p, &mac_p).is_err());

    // Valid unique per-car passphrase loads cleanly & normalizes BSSID to uppercase.
    fs::write(&psk_p, "UniquePerCarKey-98765\n").unwrap();
    let ap_cfg =
        load_runtime_wifi_ap_config("192.168.100.1", 5277, &ssid_p, &psk_p, &mac_p).unwrap();
    assert_eq!(ap_cfg.bssid, "AA:BB:CC:DD:EE:FF");
    assert!(!format!("{ap_cfg:?}").contains("UniquePerCarKey"));

    // Symlinked PSK path MUST be rejected fail-closed.
    let link_psk = dir.join("psk-link");
    std::os::unix::fs::symlink(&psk_p, &link_psk).unwrap();
    assert!(
        load_runtime_wifi_ap_config("192.168.100.1", 5277, &ssid_p, &link_psk, &mac_p).is_err()
    );

    // Run full phone <-> HU WPP RFCOMM handshake over a real Unix socketpair.
    let (mut hu_sock, mut phone_sock) = UnixStream::pair().unwrap();
    hu_sock
        .set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();
    phone_sock
        .set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();

    let coex = Arc::new(RecordingCoex::default());
    let shutdown = Arc::new(AtomicBool::new(false));
    let coex_bg = Arc::clone(&coex);
    let shut_bg = Arc::clone(&shutdown);
    let ap_bg = ap_cfg.clone();

    let hu_thread = thread::spawn(move || {
        drive_wpp_stream(
            &mut hu_sock,
            ap_bg,
            Some("11:22:33:44:55:66".to_string()),
            coex_bg.as_ref(),
            Duration::from_secs(5),
            &shut_bg,
        )
    });

    let mut dec = WppFrameDecoder::new();
    let mut rx = [0u8; 512];
    let mut read_next_wpp = |sock: &mut UnixStream| -> WppMessage {
        loop {
            if let Some(m) = dec.next_message().unwrap() {
                return m;
            }
            let n = sock.read(&mut rx).unwrap();
            assert!(n > 0);
            dec.push(&rx[..n]).unwrap();
        }
    };

    // 1. HU sends WifiStartRequest(192.168.100.1:5277) immediately after ConfigureBtCoex.
    match read_next_wpp(&mut phone_sock) {
        WppMessage::WifiStartRequest { ip_address, port } => {
            assert_eq!(ip_address, "192.168.100.1");
            assert_eq!(port, 5277);
        }
        other => panic!("expected WifiStartRequest, got {other:?}"),
    }

    // 2. Phone sends WifiVersionRequest -> HU replies WifiVersionResponse(1.1, status=0).
    phone_sock
        .write_all(&WppMessage::WifiVersionRequest.encode_frame().unwrap())
        .unwrap();
    match read_next_wpp(&mut phone_sock) {
        WppMessage::WifiVersionResponse {
            major,
            minor,
            status,
        } => {
            assert_eq!((major, minor, status), (1, 1, 0));
        }
        other => panic!("expected WifiVersionResponse, got {other:?}"),
    }

    // 3. Phone sends WifiInfoRequest -> HU replies with SSID, PSK, uppercase BSSID, WPA2.
    phone_sock
        .write_all(&WppMessage::WifiInfoRequest.encode_frame().unwrap())
        .unwrap();
    match read_next_wpp(&mut phone_sock) {
        WppMessage::WifiInfoResponse {
            ssid,
            passphrase,
            bssid,
            ..
        } => {
            assert_eq!(ssid, "Greenlight-AP");
            assert_eq!(passphrase, "UniquePerCarKey-98765");
            assert_eq!(bssid, "AA:BB:CC:DD:EE:FF");
        }
        other => panic!("expected WifiInfoResponse, got {other:?}"),
    }

    // 4. Phone sends WifiConnectStatus(0 = OK).
    phone_sock
        .write_all(
            &WppMessage::WifiConnectStatus { status: 0 }
                .encode_frame()
                .unwrap(),
        )
        .unwrap();

    let outcome = hu_thread.join().unwrap().unwrap();
    assert!(outcome.coex_applied);
    assert_eq!(outcome.connect_status, Some(0));
    let calls = coex.coex_calls.lock().unwrap();
    assert_eq!(
        calls.as_slice(),
        &[(Some("11:22:33:44:55:66".to_string()), true, true)]
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn tcp_loop_pre_2020_clock_gate_rejects_peer_before_tls() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let shutdown = Arc::new(AtomicBool::new(false));
    let shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
    let shared_bg = Arc::clone(&shared);

    // Unsynced 1970 clock MUST reject before sending CTRL_VERSION_REQUEST or starting TLS.
    let unsynced_clock = Arc::new(|| Ok(1_000u64));
    let srv = thread::spawn(move || {
        run_aa_tcp_server(
            listener,
            HeadUnitProfile::mazda_gen1(),
            LoopbackTestCipher::default(),
            VpuStreamVideoSink::new("/nonexistent/vpu.sock"),
            NullAudioSink,
            unsynced_clock,
            shared_bg,
        )
        .unwrap();
    });

    let mut client = TcpStream::connect(addr).unwrap();
    client
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let mut buf = [0u8; 64];
    let n = client.read(&mut buf).unwrap_or(0);
    assert_eq!(n, 0, "pre-2020 clock must close TCP without sending bytes");
    assert!(wait_until(500, || shared.clock_rejected.load(Ordering::Acquire)));
    assert!(!shared.connected.load(Ordering::Acquire));

    shutdown.store(true, Ordering::Release);
    srv.join().unwrap();
}

#[test]
fn e2e_real_openssl_tls_over_loopback_tcp_to_vpu_unix_socket_and_reverse_preemption() {
    let dir = temp_test_dir("e2e");
    let (cert_path, key_path) = generate_test_cert_key(&dir);
    let vpu_sock_path = dir.join("vpu-stream.sock");
    let vpu_listener = UnixListener::bind(&vpu_sock_path).unwrap();
    vpu_listener.set_nonblocking(true).unwrap();

    let hu_cipher =
        OpenSslBioCipher::from_pem_files(TlsRole::Client, &cert_path, &key_path).unwrap();
    let mut phone_cipher =
        OpenSslBioCipher::from_pem_files(TlsRole::Server, &cert_path, &key_path).unwrap();

    let tcp_listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let tcp_addr = tcp_listener.local_addr().unwrap();
    let shutdown = Arc::new(AtomicBool::new(false));
    let shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
    let mut coord = ProjectionCoordinator::new(Arc::clone(&shared));

    let shared_bg = Arc::clone(&shared);
    let vpu_sock_bg = vpu_sock_path.clone();
    let valid_clock = Arc::new(|| Ok(1_765_000_000u64)); // 2025-12-06 UTC

    let srv = thread::spawn(move || {
        run_aa_tcp_server(
            tcp_listener,
            HeadUnitProfile::mazda_gen1(),
            hu_cipher,
            VpuStreamVideoSink::new(vpu_sock_bg),
            NullAudioSink,
            valid_clock,
            shared_bg,
        )
        .unwrap();
    });

    // Connect simulated Android phone over real loopback TCP.
    let mut phone = TcpStream::connect(tcp_addr).unwrap();
    phone.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    let mut deframer = AapDeframer::new();
    deframer.set_tls_policy(TlsFramePolicy::PreTlsControlOnly);

    // 1. Version negotiation (plaintext control channel 0)
    let ver_req = read_aap_msg_from_stream(&mut phone, &mut deframer, None, Duration::from_secs(2));
    assert_eq!((ver_req.channel, ver_req.msg_type), (CH_CONTROL, CTRL_VERSION_REQUEST));
    let mut ver_resp = Vec::with_capacity(6);
    ver_resp.extend_from_slice(&AAP_VERSION_MAJOR.to_be_bytes());
    ver_resp.extend_from_slice(&AAP_VERSION_MINOR.to_be_bytes());
    ver_resp.extend_from_slice(&0u16.to_be_bytes());
    write_aap_msg(
        &mut phone,
        CH_CONTROL,
        true,
        false,
        CTRL_VERSION_RESPONSE,
        ver_resp,
        None,
    );

    // 2. Real OpenSSL 3.x TLS 1.2 in-band handshake over CTRL_SSL_HANDSHAKE (0x0003)
    let mut auth_complete_seen = false;
    for _ in 0..8 {
        let msg = read_aap_msg_from_stream(&mut phone, &mut deframer, None, Duration::from_secs(2));
        if msg.msg_type == CTRL_AUTH_COMPLETE {
            auth_complete_seen = true;
            break;
        }
        assert_eq!(msg.msg_type, CTRL_SSL_HANDSHAKE);
        let reply = phone_cipher.step_handshake(&msg.payload).unwrap();
        if !reply.is_empty() {
            write_aap_msg(
                &mut phone,
                CH_CONTROL,
                true,
                false,
                CTRL_SSL_HANDSHAKE,
                reply,
                None,
            );
        }
    }
    assert!(auth_complete_seen, "HU must emit CTRL_AUTH_COMPLETE after TLS 1.2");
    assert!(phone_cipher.is_established());
    deframer.set_tls_policy(TlsFramePolicy::PostTlsEncryptedOnly);

    // 3. Encrypted ServiceDiscovery -> AaSession transitions to Running -> coordinator sees connected!
    write_aap_msg(
        &mut phone,
        CH_CONTROL,
        true,
        true,
        CTRL_SERVICE_DISCOVERY_REQUEST,
        Vec::new(),
        Some(&mut phone_cipher),
    );
    let sdr = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    assert_eq!(sdr.msg_type, CTRL_SERVICE_DISCOVERY_RESPONSE);
    assert!(sdr.encrypted);
    assert!(wait_until(1000, || coord.is_android_auto_connected()));

    // 4. Open Input (1), Sensor (2), Video (3) channels
    for ch in [CH_INPUT, CH_SENSOR, CH_VIDEO] {
        let mut open_w = ProtoWriter::new();
        open_w.write_int32(1, 0);
        open_w.write_int32(2, i32::from(ch));
        write_aap_msg(
            &mut phone,
            ch,
            true,
            true,
            CTRL_CHANNEL_OPEN_REQUEST,
            open_w.into_bytes(),
            Some(&mut phone_cipher),
        );
        let resp = read_aap_msg_from_stream(
            &mut phone,
            &mut deframer,
            Some(&mut phone_cipher),
            Duration::from_secs(2),
        );
        assert_eq!((resp.channel, resp.msg_type), (ch, CTRL_CHANNEL_OPEN_RESPONSE));
    }

    // 5. Activate AndroidAuto via ProjectionCoordinator -> HU emits VideoFocusNotification(Projected)
    let step = coord
        .switch_to_projection(ProjectionKind::AndroidAuto, 1_000)
        .unwrap();
    assert_eq!(
        step.active_surface,
        ProjectionSurface::Projection(ProjectionKind::AndroidAuto)
    );
    let focus_msg = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    assert_eq!(
        (focus_msg.channel, focus_msg.msg_type),
        (CH_VIDEO, MEDIA_VIDEO_FOCUS_NOTIFICATION)
    );

    // 6. MediaSetup + MediaStart + SPS/PPS codec config + IDR frame -> arrives on Unix VPU socket!
    write_aap_msg(
        &mut phone,
        CH_VIDEO,
        false,
        true,
        MEDIA_SETUP_REQUEST,
        Vec::new(),
        Some(&mut phone_cipher),
    );
    let setup_resp = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    assert_eq!((setup_resp.channel, setup_resp.msg_type), (CH_VIDEO, MEDIA_SETUP_RESPONSE));

    let mut start_w = ProtoWriter::new();
    start_w.write_int32(1, 7);
    start_w.write_uint32(2, 0);
    write_aap_msg(
        &mut phone,
        CH_VIDEO,
        false,
        true,
        MEDIA_START_INDICATION,
        start_w.into_bytes(),
        Some(&mut phone_cipher),
    );

    let sps_pps = [0u8, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E, 0, 0, 0, 1, 0x68, 0xCE, 0x38, 0x80];
    write_aap_msg(
        &mut phone,
        CH_VIDEO,
        false,
        true,
        MEDIA_DATA,
        sps_pps.to_vec(),
        Some(&mut phone_cipher),
    );
    let idr = [0u8, 0, 0, 1, 0x65, 0x88, 0x84, 0x21, 0xAA, 0xBB];
    let mut idr_payload = Vec::with_capacity(8 + idr.len());
    idr_payload.extend_from_slice(&123_456u64.to_be_bytes());
    idr_payload.extend_from_slice(&idr);
    write_aap_msg(
        &mut phone,
        CH_VIDEO,
        false,
        true,
        MEDIA_DATA_WITH_TIMESTAMP,
        idr_payload,
        Some(&mut phone_cipher),
    );

    // Phone receives MediaAck for BOTH the codec config and the decoded IDR frame
    for _ in 0..2 {
        let ack = read_aap_msg_from_stream(
            &mut phone,
            &mut deframer,
            Some(&mut phone_cipher),
            Duration::from_secs(2),
        );
        assert_eq!((ack.channel, ack.msg_type), (CH_VIDEO, MEDIA_ACK_INDICATION));
    }

    // Verify exact [u32_le len][Annex-B NAL] frames arrived on `/run/greenlight/vpu-stream.sock`!
    let mut vpu_peer = None;
    assert!(wait_until(1000, || {
        if let Ok((s, _)) = vpu_listener.accept() {
            vpu_peer = Some(s);
            true
        } else {
            false
        }
    }));
    let mut vpu_stream = vpu_peer.unwrap();
    vpu_stream
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let read_vpu_packet = |s: &mut UnixStream| -> Vec<u8> {
        let mut hdr = [0u8; 4];
        s.read_exact(&mut hdr).unwrap();
        let len = u32::from_le_bytes(hdr) as usize;
        let mut body = vec![0u8; len];
        s.read_exact(&mut body).unwrap();
        body
    };
    assert_eq!(read_vpu_packet(&mut vpu_stream), sps_pps);
    assert_eq!(read_vpu_packet(&mut vpu_stream), idr);

    // 7. Route a Touch Down into active Android Auto -> encrypted INPUT_EVENT_INDICATION arrives!
    assert!(
        coord
            .route_input(&InputEvent::Touch {
                slot: 0,
                x: 400,
                y: 240,
                phase: TouchPhase::Down,
            })
            .unwrap()
    );
    let touch_msg = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    assert_eq!((touch_msg.channel, touch_msg.msg_type), (CH_INPUT, INPUT_EVENT_INDICATION));

    // 8. Engage FMVSS 111 Reverse -> unconditional BackupCamera, releases held touch + drops VPU socket!
    let rev_step = coord.on_reverse_changed(true, 2_000);
    assert_eq!(rev_step.active_surface, ProjectionSurface::BackupCamera);
    assert!(matches!(
        rev_step.plane_action,
        PlaneSwapAction::ShowBackupCamera {
            suspended_projection: Some(ProjectionKind::AndroidAuto)
        }
    ));
    // Input is blocked unconditionally during Reverse
    assert!(
        !coord
            .route_input(&InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 2,
            })
            .unwrap()
    );
    // Phone receives both synthetic touch-UP release and VideoFocusNotification(NativeTransient)!
    let m1 = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    let m2 = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    let types = [(m1.channel, m1.msg_type), (m2.channel, m2.msg_type)];
    assert!(types.contains(&(CH_INPUT, INPUT_EVENT_INDICATION)));
    assert!(types.contains(&(CH_VIDEO, MEDIA_VIDEO_FOCUS_NOTIFICATION)));

    // VPU Unix stream sees EOF cleanly because VpuStreamVideoSink released the socket on Reverse!
    let mut eof_buf = [0u8; 8];
    assert_eq!(vpu_stream.read(&mut eof_buf).unwrap_or(0), 0);

    // 9. Disengage Reverse -> restores warm Android Auto surface cleanly!
    let exit_step = coord.on_reverse_changed(false, 2_500);
    assert_eq!(
        exit_step.active_surface,
        ProjectionSurface::Projection(ProjectionKind::AndroidAuto)
    );

    drop(phone);
    shutdown.store(true, Ordering::Release);
    srv.join().unwrap();
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn vpu_stream_sink_recovers_after_daemon_restart_and_reinjects_sps_pps() {
    let dir = temp_test_dir("vpu_rec");
    let sock_path = dir.join("vpu-stream.sock");

    let listener1 = UnixListener::bind(&sock_path).unwrap();
    listener1.set_nonblocking(true).unwrap();

    let mut sink = VpuStreamVideoSink::new(&sock_path);
    sink.on_focus_changed(VideoFocusMode::Projected);

    let sps_pps = [0u8, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E, 0, 0, 0, 1, 0x68, 0xCE];
    let idr1 = [0u8, 0, 0, 1, 0x65, 0x11, 0x22];
    let nal = H264NalInfo {
        has_sps: false,
        has_pps: false,
        has_idr: true,
        has_vcl: true,
        nal_count: 1,
    };
    sink.on_codec_config(&sps_pps).unwrap();
    sink.on_video_frame(Some(1), &idr1, nal).unwrap();
    assert_eq!(sink.frames_forwarded(), 1);
    assert_eq!(sink.reconnects(), 1);

    // Simulate `greenlight-vpu` crashing/restarting by dropping accepted client & rebinding socket.
    let (peer1, _) = listener1.accept().unwrap();
    drop(peer1);
    drop(listener1);
    let _ = fs::remove_file(&sock_path);

    // Write while VPU is down fails softly (drops broken pipe, never errors out AaSession).
    let _ = sink.on_video_frame(Some(2), &idr1, nal);
    let _ = sink.on_video_frame(Some(3), &idr1, nal);
    assert!(!sink.is_connected());

    // Rebind new VPU listener and wait past 100 ms reconnect rate-limit.
    let listener2 = UnixListener::bind(&sock_path).unwrap();
    listener2.set_nonblocking(true).unwrap();
    thread::sleep(Duration::from_millis(120));

    let idr2 = [0u8, 0, 0, 1, 0x65, 0x99, 0x88];
    sink.on_video_frame(Some(4), &idr2, nal).unwrap();
    assert!(sink.is_connected());
    assert_eq!(sink.reconnects(), 2);

    let (mut peer2, _) = listener2.accept().unwrap();
    peer2.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
    let read_pkt = |s: &mut UnixStream| -> Vec<u8> {
        let mut h = [0u8; 4];
        s.read_exact(&mut h).unwrap();
        let mut b = vec![0u8; u32::from_le_bytes(h) as usize];
        s.read_exact(&mut b).unwrap();
        b
    };
    assert_eq!(
        read_pkt(&mut peer2),
        sps_pps,
        "reconnected VPU sink must re-inject cached SPS/PPS first"
    );
    assert_eq!(read_pkt(&mut peer2), idr2);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn projection_coordinator_warm_carplay_aa_swap_and_vehicle_fanout() {
    let shutdown = Arc::new(AtomicBool::new(false));
    let aa_shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
    let mut coord = ProjectionCoordinator::new(Arc::clone(&aa_shared));

    // Both Wireless CarPlay and Wireless Android Auto are warm & connected concurrently.
    aa_shared.connected.store(true, Ordering::Release);
    let _ = coord.sync_connectivity(true, 100);
    assert!(coord.is_carplay_connected());
    assert!(coord.is_android_auto_connected());

    // Activate CarPlay first
    let s1 = coord
        .switch_to_projection(ProjectionKind::CarPlay, 200)
        .unwrap();
    assert_eq!(
        s1.active_surface,
        ProjectionSurface::Projection(ProjectionKind::CarPlay)
    );
    assert!(s1.carplay_directives.contains(&CarPlayDirective::SetFocusMode(
        ProjectionFocusMode::Active
    )));

    // Warm `< 50 ms` swap from CarPlay -> Android Auto
    let s2 = coord
        .switch_to_projection(ProjectionKind::AndroidAuto, 300)
        .unwrap();
    assert_eq!(
        s2.plane_action,
        PlaneSwapAction::ActivateProjection {
            target: ProjectionKind::AndroidAuto,
            deactivated: Some(ProjectionKind::CarPlay),
            request_keyframe: true,
        }
    );
    assert!(
        s2.carplay_directives
            .contains(&CarPlayDirective::ReleaseHeldInputs)
    );
    assert!(
        s2.carplay_directives
            .contains(&CarPlayDirective::SetFocusMode(
                ProjectionFocusMode::BackgroundWarm
            ))
    );
    assert!(coord.is_android_auto_active());

    // Vehicle night-mode event fans out to BOTH CarPlay and Android Auto
    let night = VehicleEvent::IlluminationChanged {
        night_mode: true,
        dimmer_level: 120,
    };
    coord.broadcast_vehicle_event(&night);
    let (_, cp_dirs) = coord.poll_background_events();
    assert!(cp_dirs.contains(&CarPlayDirective::VehicleEvent(night.clone())));
    let aa_cmds = aa_shared.mailbox.lock().unwrap().drain_all();
    assert!(aa_cmds.iter().any(|c| matches!(
        c,
        AaWorkerCmd::VehicleEvent(VehicleEvent::IlluminationChanged {
            night_mode: true,
            ..
        })
    )));

    // If Android Auto disconnects unexpectedly, coordinator falls back cleanly to warm CarPlay!
    aa_shared.connected.store(false, Ordering::Release);
    let s3 = coord.sync_connectivity(true, 400);
    assert_eq!(
        s3.active_surface,
        ProjectionSurface::Projection(ProjectionKind::CarPlay)
    );
}

#[test]
fn aa_worker_mailbox_preserves_safety_commands_and_purges_stale_inputs() {
    let mut mb = AaWorkerMailbox::default();
    mb.push(AaWorkerCmd::ReleaseHeldInputs);
    mb.push(AaWorkerCmd::SetFocusMode(ProjectionFocusMode::Active));

    for i in 0..(MAX_AA_CTRL_CMDS + 32) {
        mb.push(AaWorkerCmd::RouteInput(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: i as i32,
        }));
    }
    assert_eq!(mb.len(), MAX_AA_CTRL_CMDS);

    // Transitioning to ReverseTransient purges ALL queued stale RouteInput commands while
    // preserving ReleaseHeldInputs and updating SetFocusMode!
    mb.push(AaWorkerCmd::SetFocusMode(
        ProjectionFocusMode::ReverseTransient,
    ));
    let cmds = mb.drain_all();
    assert_eq!(cmds.len(), 2);
    assert!(matches!(cmds[0], AaWorkerCmd::ReleaseHeldInputs));
    assert!(matches!(
        cmds[1],
        AaWorkerCmd::SetFocusMode(ProjectionFocusMode::ReverseTransient)
    ));
}

#[test]
fn aa_runtime_config_is_strictly_opt_in_and_validates_alsa_device() {
    // Unless env/CLI explicitly sets --aa-enable, enabled MUST default to false.
    let cfg = AaRuntimeConfig::default();
    assert!(!cfg.enabled);
    assert_eq!(cfg.tcp_bind.port(), 5277);
    assert!(is_valid_alsa_device("plughw:0,0"));
    assert!(is_valid_alsa_device("hw:0,0"));
    assert!(!is_valid_alsa_device("-f"));
    assert!(!is_valid_alsa_device("hw:0,0;rm -rf /"));

    let args = vec![
        "greenlightd".to_string(),
        "--aa-enable".to_string(),
        "--aa-tcp-bind".to_string(),
        "127.0.0.1:15277".to_string(),
        "--aa-no-rfcomm".to_string(),
        "--aa-cert".to_string(),
        "/tmp/custom-cert.pem".to_string(),
        "--aa-key".to_string(),
        "/tmp/custom-key.pem".to_string(),
    ];
    let parsed = AaRuntimeConfig::from_env_and_args(&args);
    assert!(parsed.enabled);
    assert!(!parsed.enable_rfcomm);
    assert_eq!(parsed.tcp_bind.port(), 15277);
    assert_eq!(parsed.cert_path, PathBuf::from("/tmp/custom-cert.pem"));
    assert_eq!(parsed.key_path, PathBuf::from("/tmp/custom-key.pem"));
    let _ = CarKey::Back;
}

#[test]
fn p1_1_stalled_pre_tls_peer_hits_handshake_timeout_and_allows_reconnect() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let shutdown = Arc::new(AtomicBool::new(false));
    let shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
    let shared_bg = Arc::clone(&shared);

    let timeouts = AaTcpTimeouts {
        handshake_timeout: Duration::from_millis(120),
        keepalive_interval_ms: 40,
        keepalive_timeout_ms: 150,
        tx_stall_timeout: Duration::from_secs(1),
    };
    let srv = thread::spawn(move || {
        run_aa_tcp_server_with_timeouts(
            listener,
            HeadUnitProfile::mazda_gen1(),
            LoopbackTestCipher::default(),
            VpuStreamVideoSink::new("/nonexistent/vpu.sock"),
            NullAudioSink,
            Arc::new(|| Ok(1_765_000_000u64)),
            shared_bg,
            timeouts,
        )
        .unwrap();
    });

    // Stalled peer connects, reads CTRL_VERSION_REQUEST, then sends nothing -> server must close!
    let mut stalled = TcpStream::connect(addr).unwrap();
    stalled
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let mut buf = [0u8; 64];
    let first_n = stalled.read(&mut buf).unwrap();
    assert!(first_n > 0, "HU should send CTRL_VERSION_REQUEST");
    // Next read must observe EOF once handshake_timeout (120 ms) fires.
    let eof_n = stalled.read(&mut buf).unwrap_or(0);
    assert_eq!(eof_n, 0, "stalled pre-TLS peer must be disconnected on handshake timeout");

    // A legitimate 2nd peer immediately connects and receives CTRL_VERSION_REQUEST (no DoS!).
    let mut peer2 = TcpStream::connect(addr).unwrap();
    peer2.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let second_n = peer2.read(&mut buf).unwrap();
    assert!(second_n > 0, "2nd peer must be accepted cleanly after stalled peer drops");

    drop(peer2);
    drop(stalled);
    shutdown.store(true, Ordering::Release);
    srv.join().unwrap();
}

#[test]
fn p1_1_silent_running_peer_triggers_keepalive_timeout_despite_repeated_pings() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let shutdown = Arc::new(AtomicBool::new(false));
    let shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
    let shared_bg = Arc::clone(&shared);

    // Crucial ratio: keepalive_interval (35 ms) << keepalive_timeout (140 ms) matching 3 s << 10 s!
    let timeouts = AaTcpTimeouts {
        handshake_timeout: Duration::from_secs(3),
        keepalive_interval_ms: 35,
        keepalive_timeout_ms: 140,
        tx_stall_timeout: Duration::from_secs(1),
    };
    let srv = thread::spawn(move || {
        run_aa_tcp_server_with_timeouts(
            listener,
            HeadUnitProfile::mazda_gen1(),
            LoopbackTestCipher::new(0x5A),
            VpuStreamVideoSink::new("/nonexistent/vpu.sock"),
            NullAudioSink,
            Arc::new(|| Ok(1_765_000_000u64)),
            shared_bg,
            timeouts,
        )
        .unwrap();
    });

    let mut phone = TcpStream::connect(addr).unwrap();
    phone.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let mut deframer = AapDeframer::new();
    deframer.set_tls_policy(TlsFramePolicy::PreTlsControlOnly);
    let mut phone_cipher = LoopbackTestCipher::new(0x5A);

    // Reach Running state cleanly
    let ver = read_aap_msg_from_stream(&mut phone, &mut deframer, None, Duration::from_secs(2));
    assert_eq!(ver.msg_type, CTRL_VERSION_REQUEST);
    let mut vr = Vec::with_capacity(6);
    vr.extend_from_slice(&AAP_VERSION_MAJOR.to_be_bytes());
    vr.extend_from_slice(&AAP_VERSION_MINOR.to_be_bytes());
    vr.extend_from_slice(&0u16.to_be_bytes());
    write_aap_msg(&mut phone, CH_CONTROL, true, false, CTRL_VERSION_RESPONSE, vr, None);

    let hello = read_aap_msg_from_stream(&mut phone, &mut deframer, None, Duration::from_secs(2));
    assert_eq!(hello.msg_type, CTRL_SSL_HANDSHAKE);
    let reply = phone_cipher.step_handshake(&hello.payload).unwrap();
    write_aap_msg(&mut phone, CH_CONTROL, true, false, CTRL_SSL_HANDSHAKE, reply, None);
    let auth = read_aap_msg_from_stream(&mut phone, &mut deframer, None, Duration::from_secs(2));
    assert_eq!(auth.msg_type, CTRL_AUTH_COMPLETE);
    deframer.set_tls_policy(TlsFramePolicy::PostTlsEncryptedOnly);

    write_aap_msg(
        &mut phone,
        CH_CONTROL,
        true,
        true,
        CTRL_SERVICE_DISCOVERY_REQUEST,
        Vec::new(),
        Some(&mut phone_cipher),
    );
    let sdr = read_aap_msg_from_stream(
        &mut phone,
        &mut deframer,
        Some(&mut phone_cipher),
        Duration::from_secs(2),
    );
    assert_eq!(sdr.msg_type, CTRL_SERVICE_DISCOVERY_RESPONSE);
    assert!(wait_until(500, || shared.connected.load(Ordering::Acquire)));

    // Stay completely silent (never reply CTRL_PING_RESPONSE): HU must emit multiple pings
    // AND disconnect cleanly once 140 ms elapses from the FIRST unacknowledged ping!
    let mut pings_seen = 0u32;
    let mut chunk = [0u8; 2048];
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        assert!(Instant::now() < deadline, "keepalive timeout never fired!");
        match phone.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => {
                deframer.push_bytes(&chunk[..n]).unwrap();
                while let Some(msg) = deframer.next_message(Some(&mut phone_cipher)).unwrap() {
                    if msg.channel == CH_CONTROL && msg.msg_type == CTRL_PING_REQUEST {
                        pings_seen += 1;
                    }
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::TimedOut
                        | std::io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => break,
        }
    }
    assert!(pings_seen >= 2, "expected >= 2 periodic pings before timeout, got {pings_seen}");
    assert!(
        wait_until(500, || !shared.connected.load(Ordering::Acquire)),
        "shared.connected must clear after keepalive timeout"
    );

    shutdown.store(true, Ordering::Release);
    srv.join().unwrap();
}

#[test]
fn p1_2_reverse_and_home_suppress_phantom_carplay_video_and_drain_hal_focus() {
    let shutdown = Arc::new(AtomicBool::new(false));
    let aa_shared = Arc::new(AaWorkerShared::new(Arc::clone(&shutdown)));
    let mut coord = ProjectionCoordinator::new(Arc::clone(&aa_shared));

    // Only Android Auto is connected (no iPhone / CarPlay!).
    aa_shared.connected.store(true, Ordering::Release);
    let _ = coord.sync_connectivity(false, 100);
    assert!(!coord.suppresses_carplay_video_attribution(100));

    // Queue Media RequestFocus from AA worker to prove switch_to_projection drains HAL commands!
    aa_shared.push_hal_cmds(vec![CarCommand::Audio(AudioCommand::RequestFocus {
        stream: AudioStream::Media,
    })]);
    let activate = coord
        .switch_to_projection(ProjectionKind::AndroidAuto, 200)
        .unwrap();
    assert!(
        activate.hal_commands.contains(&CarCommand::Audio(
            AudioCommand::RequestFocus {
                stream: AudioStream::Media
            }
        )),
        "switch_to_projection(AndroidAuto) must drain queued HAL focus commands"
    );
    assert!(coord.suppresses_carplay_video_attribution(200));

    // Engage Reverse while AA is streaming -> DMABUF CarPlay attribution MUST stay suppressed
    // for the ENTIRE duration of Reverse (not just 16 ms!) so phantom CarPlay never fires.
    let rev = coord.on_reverse_changed(true, 1_000);
    assert_eq!(rev.active_surface, ProjectionSurface::BackupCamera);
    assert!(!coord.is_android_auto_active());
    assert!(
        coord.suppresses_carplay_video_attribution(1_016),
        "must suppress CarPlay attribution on tick 1 of Reverse while AA DMABUF drains"
    );
    assert!(
        coord.suppresses_carplay_video_attribution(5_000),
        "must keep suppressing CarPlay attribution throughout long Reverse hold"
    );

    // Exit Reverse -> AA resumes cleanly (still suppressed for raw CarPlay DMABUF!)
    let exit_rev = coord.on_reverse_changed(false, 5_000);
    assert_eq!(
        exit_rev.active_surface,
        ProjectionSurface::Projection(ProjectionKind::AndroidAuto)
    );
    assert!(coord.is_android_auto_active());
    assert!(coord.suppresses_carplay_video_attribution(5_016));

    // Press Home -> AA steps to Native; VPU drain grace window holds for 500 ms then expires!
    let home = coord.switch_to_native(6_000);
    assert_eq!(home.active_surface, ProjectionSurface::Native);
    assert!(coord.suppresses_carplay_video_attribution(6_016));
    assert!(coord.suppresses_carplay_video_attribution(6_000 + AA_VPU_DRAIN_GRACE_MS - 1));
    assert!(!coord.suppresses_carplay_video_attribution(6_000 + AA_VPU_DRAIN_GRACE_MS));
}

#[test]
fn p1_3_alsa_audio_sink_throttles_spawn_attempts_on_failing_aplay_burst() {
    // Pick standard OS `false` binary present on both macOS (/usr/bin/false) and Linux (/bin/false).
    let false_bin = if std::path::Path::new("/usr/bin/false").is_file() {
        "/usr/bin/false"
    } else {
        "/bin/false"
    };
    let mut sink = AlsaAaAudioSink::with_binary_and_backoff(
        "plughw:0,0",
        false_bin,
        Duration::from_millis(500),
    );
    let pcm = [0u8; 3840]; // 20 ms of 48 kHz stereo S16_LE

    // Burst 50 consecutive 20 ms PCM packets against immediately-exiting child process:
    // backoff MUST throttle fork+exec to <= 2 attempts (not 50!).
    sink.on_audio_pcm(CH_AUDIO_MEDIA, Some(1), &pcm);
    thread::sleep(Duration::from_millis(20)); // allow first `false` child to exit cleanly
    for i in 2..=50 {
        sink.on_audio_pcm(CH_AUDIO_MEDIA, Some(i), &pcm);
    }
    assert!(
        sink.spawn_attempts() <= 2,
        "expected spawn backoff to cap attempts <= 2 under 50-packet burst, got {}",
        sink.spawn_attempts()
    );

    // Starting a new audio session clears backoff cleanly so next track can open ALSA immediately.
    let before = sink.spawn_attempts();
    sink.on_audio_start(CH_AUDIO_MEDIA, 99);
    assert_eq!(
        sink.spawn_attempts(),
        before + 1,
        "on_audio_start must clear stale backoff cleanly"
    );
}
