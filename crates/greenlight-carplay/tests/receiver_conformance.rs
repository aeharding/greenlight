//! End-to-End Clean-Room `--carplay-rx-bin` Receiver ABI Conformance Suite (Issue #31 Track 4).
//!
//! Exercises the complete contract documented in `docs/carplay-receiver-abi.md` over real
//! `AF_UNIX` Continuity + VPU sockets and localhost UDP HID sockets:
//! 1. Handshake, `SetNightMode` / `NightModeAck` sync, deduplication, and `ReceiverEnvSpec`.
//! 2. `Take`/`Untake` focus race resistance (`1500 ms` grace) and `0/6` return-icon bounce.
//! 3. `soft_home` `100 ms` `AC Home` pulse across both Continuity IPC and legacy UDP `:49876`.
//! 4. FMVSS 111 unconditional Reverse preemption (blocks `Take` + PhoneCall screen steal,
//!    flushes neutral `K 0 0 0 0 0 0`, restores with fresh Annex-B SPS+PPS+IDR keyframe).
//! 5. Bounded frame & fail-closed validation (16 KiB Continuity, 4 MiB VPU, legacy HID bounds).
//! 6. Clean disconnect and immediate reconnect on the same host sockets.

use greenlight_carplay::{
    contains_sps_pps_idr, encode_vpu_frame, read_vpu_frame, synthetic_sps_pps_idr_frame,
    ButtonRouter, CarPlayHidAction, CommanderHidReport, ConformanceHost, ContinuityCommand,
    ContinuityEnvelope, ContinuityEvent, ContinuityIpcError, Entity, LegacyHidDatagram,
    LegacyHidError, MockCarPlayReceiver, ModeChangeRequest, ModeTransferType, OemIconDescriptor,
    ReceiverEnvSpec, ResourceConstraint, ResourceTransfer, RouteAction, SoftHomePulseRecord,
    VpuStreamError, AC_HOME_PULSE_MIN_MS, MAX_VPU_FRAME_BYTES, REQUIRED_RECEIVER_ENV_VARS,
};
use greenlight_hal::CarKey;
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

static TEST_DIR_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempSocketDir(PathBuf);

impl TempSocketDir {
    fn new(tag: &str) -> Self {
        let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "gl-cp-abi-{tag}-{}-{seq}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp socket dir");
        Self(dir)
    }

    fn path(&self) -> &std::path::Path {
        &self.0
    }
}

impl Drop for TempSocketDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Complete standard `Hello` -> `SetNightMode` -> `NightModeAck` -> `SessionState(true)` ->
/// `RequestKeyframe` -> Annex-B SPS+PPS+IDR handshake between `host` and `rx`.
fn complete_handshake_and_connect(
    host: &mut ConformanceHost,
    rx: &mut MockCarPlayReceiver,
    device_name: &str,
) {
    let hid_addr = rx
        .connect(host.continuity_sock_path(), host.vpu_sock_path())
        .unwrap();
    host.set_hid_udp_target(hid_addr);
    host.accept_receiver().unwrap();

    rx.send_hello(100).unwrap();
    let _ = host.recv_and_reconcile_event(100).unwrap().unwrap();
    assert!(rx.pump_one_command(105).unwrap()); // SetNightMode
    let _ = host.recv_and_reconcile_event(110).unwrap().unwrap(); // NightModeAck

    rx.connect_phone(200, device_name).unwrap();
    let _ = host.recv_and_reconcile_event(200).unwrap().unwrap(); // SessionState(true) -> RequestKeyframe
    let _ = host.recv_and_reconcile_event(205).unwrap().unwrap(); // ModesChanged(Controller)
    let init_frame = host.recv_vpu_frame().unwrap().unwrap();
    assert!(contains_sps_pps_idr(&init_frame));
    // Receiver honors RequestKeyframe emitted by ModeArbitrator::on_carplay_connected().
    assert!(rx.pump_one_command(210).unwrap());
    let kf = host.recv_vpu_frame().unwrap().unwrap();
    assert!(contains_sps_pps_idr(&kf));
}

#[test]
fn abi_01_handshake_night_mode_sync_dedup_and_env_contract() {
    // 1. Verify runtime GL_* env contract and passphrase redaction in Debug output.
    assert_eq!(REQUIRED_RECEIVER_ENV_VARS.len(), 7);
    let env_spec = ReceiverEnvSpec {
        gl_primary_input: "knob".into(),
        gl_iface: "wlan0".into(),
        gl_ssid: "Greenlight-CarPlay".into(),
        gl_pass: "s3cr3t-passphrase".into(),
        gl_decoder: "/usr/bin/greenlight-vpu".into(),
        gl_oem_icon_dir: "/usr/share/greenlight/assets".into(),
        gl_continuity_sock: "/run/greenlight/carplay-continuity.sock".into(),
    };
    env_spec.validate().expect("valid env spec");
    let dbg_str = format!("{env_spec:?}");
    assert!(
        !dbg_str.contains("s3cr3t-passphrase"),
        "GL_PASS must be redacted from Debug output"
    );

    let mut bad_env = env_spec.clone();
    bad_env.gl_primary_input = "joystick".into();
    assert!(bad_env.validate().is_err());

    let mut long_psk = env_spec.clone();
    long_psk.gl_pass = "a".repeat(64);
    assert!(long_psk.validate().is_err(), "WPA2-PSK > 63 chars must fail");

    // 2. Live Unix Continuity handshake -> immediate SetNightMode -> NightModeAck.
    let tmp = TempSocketDir::new("night");
    let mut host = ConformanceHost::bind_in_dir(tmp.path(), true).unwrap();
    let mut rx = MockCarPlayReceiver::default();
    let hid_addr = rx
        .connect(host.continuity_sock_path(), host.vpu_sock_path())
        .unwrap();
    host.set_hid_udp_target(hid_addr);
    host.accept_receiver().unwrap();

    rx.send_hello(100).unwrap();
    let hello = host.recv_and_reconcile_event(100).unwrap().unwrap();
    assert!(matches!(hello, ContinuityEvent::Hello { .. }));
    assert!(host.continuity_hid_peer);

    // Receiver consumes immediate SetNightMode(true) and acknowledges NightModeAck(true).
    assert!(rx.pump_one_command(110).unwrap());
    assert!(rx.night_mode);
    let ack1 = host.recv_and_reconcile_event(115).unwrap().unwrap();
    assert_eq!(ack1, ContinuityEvent::NightModeAck { enabled: true });
    assert_eq!(host.last_night_ack, Some(true));

    // Duplicate Night event is deduplicated (zero redundant RTSP traffic).
    assert!(!host.on_illumination(true, 25, 200).unwrap());

    // Day transition emits SetNightMode(false) -> NightModeAck(false).
    assert!(host.on_illumination(false, 100, 300).unwrap());
    assert!(rx.pump_one_command(310).unwrap());
    assert!(!rx.night_mode);
    let ack2 = host.recv_and_reconcile_event(315).unwrap().unwrap();
    assert_eq!(ack2, ContinuityEvent::NightModeAck { enabled: false });
    assert_eq!(host.last_night_ack, Some(false));
    assert_eq!(rx.night_mode_history, vec![true, false]);
}

#[test]
fn abi_02_take_untake_focus_race_and_zero_of_six_return_icon_bounce() {
    let tmp = TempSocketDir::new("return-icon");
    let mut host = ConformanceHost::bind_in_dir(tmp.path(), false).unwrap();
    let mut rx = MockCarPlayReceiver::default();
    complete_handshake_and_connect(&mut host, &mut rx, "Test iPhone");
    assert!(host.showing_carplay);

    // Run 6 full Return-Icon -> Home -> FocusCarPlay (with stale Accessory race!) -> Return-Icon cycles.
    let mut bounces = 0u32;
    let mut now = 1_000u64;
    for cycle in 0..6u32 {
        // A. User taps Return Icon inside CarPlay -> exits cleanly to Home with ZERO ChangeModes echo!
        let sent_before_return = host.sent_commands.len();
        rx.trigger_oem_return_icon(now).unwrap();
        let _ = host.recv_and_reconcile_event(now).unwrap();
        if host.showing_carplay {
            bounces += 1;
        }
        assert!(
            !host.showing_carplay,
            "cycle {cycle}: Return Icon MUST exit to native Home"
        );
        assert_eq!(
            host.sent_commands.len(),
            sent_before_return,
            "cycle {cycle}: Return Icon MUST NOT echo redundant ChangeModes back to receiver"
        );

        // B. User taps CarPlay on native Home -> sends ChangeModes(Take Controller) + RequestUi("").
        now += 500;
        host.focus_carplay(now, "").unwrap();
        assert!(host.showing_carplay);

        // C. Stale in-flight Accessory snapshots arrive inside the 1500 ms CARPLAY_FOCUS_GRACE_MS window
        //    -> MUST NOT bounce CarPlay back to Home or trigger Take/Untake oscillation!
        let sent_during_race = host.sent_commands.len();
        for dt in [17u64, 50, 120, 400] {
            rx.inject_stale_accessory_echo(now + dt).unwrap();
            let _ = host.recv_and_reconcile_event(now + dt).unwrap();
            assert!(
                host.showing_carplay,
                "cycle {cycle}: stale Accessory echo at +{dt} ms must not bounce to Home"
            );
            assert_eq!(
                host.sent_commands.len(),
                sent_during_race,
                "cycle {cycle}: stale Accessory echo must not spark Take/Untake oscillation"
            );
        }

        // D. Receiver processes queued RequestKeyframe + ChangeModes(Take Controller) + RequestUi("")
        //    in exact ModeArbitrator emission order, emitting fresh VPU IDRs + Controller confirmation.
        now += 450;
        assert!(rx.pump_one_command(now).unwrap()); // RequestKeyframe
        let _ = host.recv_vpu_frame().unwrap().unwrap();
        assert!(rx.pump_one_command(now + 2).unwrap()); // ChangeModes(Take Controller)
        let _ = host.recv_and_reconcile_event(now + 2).unwrap();
        let _ = host.recv_vpu_frame().unwrap().unwrap();
        assert!(rx.pump_one_command(now + 5).unwrap()); // RequestUi("")
        let _ = host.recv_and_reconcile_event(now + 5).unwrap();
        let kf = host.recv_vpu_frame().unwrap().unwrap();
        assert!(contains_sps_pps_idr(&kf));

        // E. Even just 100 ms after Controller confirmation (inside original 1500 ms window!),
        //    grace has cleared so the NEXT Return Icon tap succeeds immediately!
        now += 100;
    }

    assert_eq!(bounces, 0, "expected 0/6 return-icon bounces");
    assert_eq!(host.redundant_mode_echoes, 0);
}

#[test]
fn abi_03_soft_home_100ms_ac_home_pulse_continuity_and_legacy_udp() {
    let tmp = TempSocketDir::new("soft-home");
    let mut host = ConformanceHost::bind_in_dir(tmp.path(), false).unwrap();
    let mut rx = MockCarPlayReceiver::default();
    complete_handshake_and_connect(&mut host, &mut rx, "Driver iPhone");

    // 1. Short physical Commander Home (< 600 ms) inside CarPlay via ButtonRouter -> AcHomePulse.
    let mut router = ButtonRouter::default();
    assert_eq!(
        router.handle_button(CarKey::Home, true, 1_000, &host.modes),
        RouteAction::None
    );
    let action = router.handle_button(CarKey::Home, false, 1_180, &host.modes);
    assert_eq!(action, RouteAction::CarPlayHid(CarPlayHidAction::AcHomePulse));

    // Single-authoritative-transport: when Continuity peer is connected, send via SendHid ONLY
    // (ZERO duplicate legacy UDP 127.0.0.1:49876 pulse).
    host.send_command(
        1_180,
        ContinuityCommand::SendHid {
            action: CarPlayHidAction::AcHomePulse,
        },
    )
    .unwrap();
    assert!(rx.pump_one_command(1_185).unwrap());
    assert_eq!(rx.drain_legacy_hid_udp(1_185).unwrap(), 0);
    assert_eq!(
        rx.soft_home_pulses,
        vec![SoftHomePulseRecord {
            via_continuity: true,
            duration_ms: AC_HOME_PULSE_MIN_MS,
        }]
    );
    assert!(host.showing_carplay, "short Home must stay inside CarPlay");

    // 2. Legacy UDP 127.0.0.1:49876 soft_home 100 ms pulse + touch fling + M keyframe.
    let home_down = CommanderHidReport {
        home: true,
        ..CommanderHidReport::neutral()
    };
    host.send_legacy_hid(LegacyHidDatagram::Knob(home_down))
        .unwrap();
    assert_eq!(rx.recv_legacy_hid_udp(1, 2_000).unwrap(), 1);

    // Release after AC_HOME_PULSE_MIN_MS (100 ms) so wireless RTT never squashes it on backboardd.
    host.send_legacy_hid(LegacyHidDatagram::Knob(CommanderHidReport::neutral()))
        .unwrap();
    assert_eq!(
        rx.recv_legacy_hid_udp(1, 2_000 + AC_HOME_PULSE_MIN_MS)
            .unwrap(),
        1
    );
    assert_eq!(
        rx.soft_home_pulses[1],
        SoftHomePulseRecord {
            via_continuity: false,
            duration_ms: AC_HOME_PULSE_MIN_MS,
        }
    );
    assert!(rx.soft_home_pulses[1].duration_ms >= AC_HOME_PULSE_MIN_MS);

    // Touch fling (down -> pre-up final move -> up) + legacy M keyframe -> Annex-B SPS+PPS+IDR.
    host.send_legacy_hid(LegacyHidDatagram::Touch {
        down: true,
        x: 400,
        y: 240,
    })
    .unwrap();
    host.send_legacy_hid(LegacyHidDatagram::Touch {
        down: true,
        x: 520,
        y: 240,
    })
    .unwrap();
    host.send_legacy_hid(LegacyHidDatagram::Touch {
        down: false,
        x: 520,
        y: 240,
    })
    .unwrap();
    host.send_legacy_hid(LegacyHidDatagram::Keyframe).unwrap();
    assert_eq!(rx.recv_legacy_hid_udp(4, 2_200).unwrap(), 4);
    assert_eq!(
        rx.touch_events,
        vec![(true, 400, 240), (true, 520, 240), (false, 520, 240)]
    );
    let kf = host.recv_vpu_frame().unwrap().unwrap();
    assert!(contains_sps_pps_idr(&kf));
}

#[test]
fn abi_04_fmvss111_reverse_preemption_blocks_take_and_call_then_restores_idr() {
    let tmp = TempSocketDir::new("reverse");
    let mut host = ConformanceHost::bind_in_dir(tmp.path(), false).unwrap();
    let mut rx = MockCarPlayReceiver::default();
    complete_handshake_and_connect(&mut host, &mut rx, "Driver iPhone");
    assert!(host.showing_carplay);

    // 1. Hardware Reverse engages -> 0 ms FMVSS 111 camera priority + neutral HID reset + Borrow(ReverseCamera).
    host.set_reverse(true, 1_000).unwrap();
    assert!(host.showing_reverse);
    assert!(!host.showing_carplay);
    assert_eq!(host.modes.screen_owner(), Entity::Accessory);

    assert_eq!(rx.recv_legacy_hid_udp(1, 1_005).unwrap(), 1);
    assert_eq!(rx.neutral_hid_resets, 1);
    assert!(rx.pump_one_command(1_010).unwrap()); // Borrow(ReverseCamera)
    assert!(rx.reverse_active);
    assert_eq!(rx.screen_owner, Entity::Accessory);
    let _ = host.recv_and_reconcile_event(1_015).unwrap();

    // 2. Incoming phone call while STILL in Reverse -> borrows mainAudio, NEVER steals Reverse screen!
    rx.simulate_phone_call(1_200, true).unwrap();
    let _ = host.recv_and_reconcile_event(1_205).unwrap();
    assert!(host.showing_reverse);
    assert!(!host.showing_carplay);
    assert_eq!(host.modes.screen_owner(), Entity::Accessory);
    assert_eq!(host.modes.main_audio_owner(), Entity::Controller);

    // 3. Explicit Take(Screen=Controller) while in Reverse MUST NOT override Reverse camera!
    let hostile_take = ModeChangeRequest {
        screen: Some(ResourceTransfer {
            transfer: ModeTransferType::Take,
            entity: Entity::Controller,
            reason: None,
            take_constraint: Some(ResourceConstraint::Anytime),
            borrow_constraint: Some(ResourceConstraint::Anytime),
        }),
        ..ModeChangeRequest::default()
    };
    let _ = rx.handle_command(ContinuityCommand::ChangeModes {
        request: hostile_take,
    });
    assert_eq!(
        rx.screen_owner,
        Entity::Accessory,
        "FMVSS 111: Take(Screen) must never steal active screen while Reverse is engaged"
    );

    // 4. Reverse disengages -> Unborrow(ReverseCamera) + RequestKeyframe -> fresh SPS+PPS+IDR restores CarPlay!
    let frames_before = rx.frames_emitted;
    host.set_reverse(false, 2_000).unwrap();
    assert!(!host.showing_reverse);
    assert!(host.showing_carplay);
    assert_eq!(host.modes.screen_owner(), Entity::Controller);

    // Receiver handles Unborrow(ReverseCamera) and RequestKeyframe (both emit valid IDR frames).
    assert!(rx.pump_one_command(2_010).unwrap());
    let _ = host.recv_and_reconcile_event(2_015).unwrap();
    assert!(!rx.reverse_active);
    assert_eq!(rx.screen_owner, Entity::Controller);

    let restored_frame = host.recv_vpu_frame().unwrap().unwrap();
    assert!(contains_sps_pps_idr(&restored_frame));
    assert!(rx.frames_emitted > frames_before);
}

#[test]
fn abi_05_bounded_frames_fail_closed_continuity_vpu_and_legacy_hid() {
    // 1. Continuity IPC fail-closed bounds: version, oversized line, control chars, '..' path traversal.
    let wrong_ver = r#"{"v":2,"ts_ms":1,"cmd":{"type":"request_keyframe"}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(wrong_ver),
        Err(ContinuityIpcError::UnsupportedVersion {
            expected: 1,
            actual: 2
        })
    ));

    let oversized = format!(
        "{{\"v\":1,\"ts_ms\":1,\"cmd\":{{\"type\":\"request_ui\",\"url\":\"{}\"}}}}\n",
        "a".repeat(20 * 1024)
    );
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(&oversized),
        Err(ContinuityIpcError::MessageTooLarge { .. })
    ));

    let bad_url = ContinuityEnvelope::command(
        1,
        ContinuityCommand::RequestUi {
            url: "maps:\n--evil".into(),
        },
    )
    .to_ndjson_line()
    .unwrap();
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(&bad_url),
        Err(ContinuityIpcError::InvalidField { field: "url", .. })
    ));

    let traversal = ContinuityEnvelope::command(
        1,
        ContinuityCommand::SetOemIcons {
            label: "Host".into(),
            icons: vec![OemIconDescriptor {
                width_px: 120,
                height_px: 120,
                prerendered: true,
                byte_len: 1024,
                path: Some("/usr/share/greenlight/../../../etc/passwd".into()),
            }],
        },
    )
    .to_ndjson_line()
    .unwrap();
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(&traversal),
        Err(ContinuityIpcError::InvalidField {
            field: "icons.path",
            ..
        })
    ));

    // 2. VPU stream framing: 0-length keepalive skipped, valid Annex-B round-trips, >4 MiB fails BEFORE alloc!
    let valid_nal = synthetic_sps_pps_idr_frame(42);
    let mut stream_bytes = Vec::new();
    stream_bytes.extend_from_slice(&0u32.to_le_bytes()); // keepalive
    stream_bytes.extend_from_slice(&encode_vpu_frame(&valid_nal).unwrap());
    let mut cursor = Cursor::new(stream_bytes);
    let decoded = read_vpu_frame(&mut cursor).unwrap().unwrap();
    assert_eq!(decoded, valid_nal);
    assert_eq!(read_vpu_frame(&mut cursor).unwrap(), None);

    assert!(matches!(
        encode_vpu_frame(&[]),
        Err(VpuStreamError::EmptyFrame)
    ));
    assert!(matches!(
        encode_vpu_frame(&[0xAA, 0xBB, 0xCC, 0xDD, 0xEE]),
        Err(VpuStreamError::InvalidAnnexB)
    ));

    // Malicious 4 GiB header fails closed immediately with zero giant allocation.
    let mut oom_header = Cursor::new(u32::MAX.to_le_bytes().to_vec());
    assert!(matches!(
        read_vpu_frame(&mut oom_header),
        Err(VpuStreamError::FrameTooLarge {
            max,
            actual
        }) if max == MAX_VPU_FRAME_BYTES && actual == u32::MAX as usize
    ));

    // 3. Legacy UDP HID grammar strict bounds.
    assert_eq!(
        LegacyHidDatagram::parse("T 1 800 480").unwrap(),
        LegacyHidDatagram::Touch {
            down: true,
            x: 800,
            y: 480
        }
    );
    assert_eq!(
        LegacyHidDatagram::parse("K 1 0 0 -127 127 -3").unwrap(),
        LegacyHidDatagram::Knob(CommanderHidReport {
            select: true,
            back: false,
            home: false,
            dpad_x: -127,
            dpad_y: 127,
            rotary: -3,
        })
    );
    assert_eq!(
        LegacyHidDatagram::parse("M keyframe").unwrap(),
        LegacyHidDatagram::Keyframe
    );

    assert!(matches!(
        LegacyHidDatagram::parse("T 1 801 240"),
        Err(LegacyHidError::OutOfRange(_))
    ));
    assert!(matches!(
        LegacyHidDatagram::parse("T 2 100 100"),
        Err(LegacyHidError::OutOfRange(_))
    ));
    assert!(matches!(
        LegacyHidDatagram::parse("K 0 0 0 0 0 0\x07"),
        Err(LegacyHidError::ControlChars)
    ));
    assert!(matches!(
        LegacyHidDatagram::parse("M reboot"),
        Err(LegacyHidError::Malformed(_))
    ));
    assert!(matches!(
        LegacyHidDatagram::parse(&"K ".repeat(100)),
        Err(LegacyHidError::TooLong { .. })
    ));
}

#[test]
fn abi_06_walk_away_vpu_close_and_mid_drive_crash_restart_idempotency() {
    let tmp = TempSocketDir::new("reconnect");
    let mut host = ConformanceHost::bind_in_dir(tmp.path(), true).unwrap();
    host.set_oem_icons(
        "Greenlight",
        vec![
            OemIconDescriptor {
                width_px: 120,
                height_px: 120,
                prerendered: true,
                byte_len: 1024,
                path: Some("/usr/share/greenlight/assets/return-120.png".into()),
            },
            OemIconDescriptor {
                width_px: 180,
                height_px: 180,
                prerendered: true,
                byte_len: 2048,
                path: Some("/usr/share/greenlight/assets/return-180.png".into()),
            },
        ],
    );

    // 1. Walk-away / graceful disconnect hygiene:
    //    SessionState(connected=true, device_name=Some) -> SessionState(connected=false) + VPU EOF
    //    (verifies no frozen stale last H.264 frame can linger on screen).
    let mut rx1 = MockCarPlayReceiver::new("cleanroom-rx-v1");
    let hid1 = rx1
        .connect(host.continuity_sock_path(), host.vpu_sock_path())
        .unwrap();
    host.set_hid_udp_target(hid1);
    host.accept_receiver().unwrap();

    rx1.send_hello(100).unwrap();
    let _ = host.recv_and_reconcile_event(100).unwrap().unwrap();
    assert!(rx1.pump_one_command(105).unwrap()); // SetNightMode(true)
    assert!(rx1.pump_one_command(108).unwrap()); // SetOemIcons
    assert_eq!(rx1.oem_icons.as_ref().unwrap().1.len(), 2);
    let _ = host.recv_and_reconcile_event(110).unwrap().unwrap(); // NightModeAck(true)

    rx1.connect_phone(200, "Phone One").unwrap();
    let sess_up = host.recv_and_reconcile_event(200).unwrap().unwrap();
    assert!(matches!(
        sess_up,
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some(ref name),
            wireless: true,
        } if name == "Phone One"
    ));
    let _ = host.recv_and_reconcile_event(205).unwrap().unwrap(); // ModesChanged(Controller)
    assert!(contains_sps_pps_idr(&host.recv_vpu_frame().unwrap().unwrap()));
    assert!(rx1.pump_one_command(210).unwrap()); // RequestKeyframe
    assert!(contains_sps_pps_idr(&host.recv_vpu_frame().unwrap().unwrap()));
    rx1.simulate_phone_call(300, true).unwrap();
    let _ = host.recv_and_reconcile_event(300).unwrap().unwrap();
    assert!(host.showing_carplay);

    // Walk-away disconnect: SessionState(false) + VPU stream EOF + Continuity EOF.
    rx1.disconnect(400);
    let disc = host.recv_and_reconcile_event(400).unwrap().unwrap();
    assert!(matches!(
        disc,
        ContinuityEvent::SessionState {
            connected: false,
            ..
        }
    ));
    assert_eq!(
        host.recv_vpu_frame().unwrap(),
        None,
        "walk-away disconnect MUST close VPU stream (EOF) so no frozen frame remains"
    );
    assert_eq!(host.recv_and_reconcile_event(410).unwrap(), None); // Continuity EOF
    assert!(!host.modes.carplay_connected());
    assert!(!host.showing_carplay);
    assert!(!host.continuity_hid_peer);
    assert_eq!(host.modes.phone_call_owner(), None);

    // 2. Mid-drive crash-restart idempotency:
    //    rx2 connects, streams mid-drive, then CRASHES abruptly (NO SessionState(false)!).
    let mut rx2 = MockCarPlayReceiver::new("cleanroom-rx-v2-crash");
    let hid2 = rx2
        .connect(host.continuity_sock_path(), host.vpu_sock_path())
        .unwrap();
    host.set_hid_udp_target(hid2);
    host.accept_receiver().unwrap();
    rx2.send_hello(1_000).unwrap();
    let _ = host.recv_and_reconcile_event(1_000).unwrap().unwrap();
    assert!(rx2.pump_one_command(1_005).unwrap()); // SetNightMode(true)
    assert!(rx2.pump_one_command(1_008).unwrap()); // SetOemIcons
    let _ = host.recv_and_reconcile_event(1_010).unwrap().unwrap();
    rx2.connect_phone(1_100, "Phone Two").unwrap();
    let _ = host.recv_and_reconcile_event(1_100).unwrap().unwrap();
    let _ = host.recv_and_reconcile_event(1_105).unwrap().unwrap();
    let _ = host.recv_vpu_frame().unwrap().unwrap();
    assert!(rx2.pump_one_command(1_110).unwrap());
    let _ = host.recv_vpu_frame().unwrap().unwrap();
    assert!(host.showing_carplay);

    // Abrupt crash (zero SessionState(false)) -> VPU EOF + Continuity EOF cleanly reset host!
    rx2.simulate_abrupt_crash();
    assert_eq!(
        host.recv_vpu_frame().unwrap(),
        None,
        "abrupt receiver crash MUST close VPU stream cleanly"
    );
    assert_eq!(host.recv_and_reconcile_event(1_200).unwrap(), None);
    assert!(!host.modes.carplay_connected());
    assert!(!host.showing_carplay);
    assert!(!host.continuity_hid_peer);

    // 3. Supervised restart (rx3) re-attaches to the SAME sockets without restarting host,
    //    and automatically re-syncs BOTH current SetNightMode AND OemIconSet!
    let mut rx3 = MockCarPlayReceiver::new("cleanroom-rx-v3-restarted");
    let hid3 = rx3
        .connect(host.continuity_sock_path(), host.vpu_sock_path())
        .unwrap();
    host.set_hid_udp_target(hid3);
    host.accept_receiver().unwrap();

    rx3.send_hello(2_000).unwrap();
    let _ = host.recv_and_reconcile_event(2_000).unwrap().unwrap();
    assert!(rx3.pump_one_command(2_005).unwrap()); // Re-synced SetNightMode(true)
    assert!(rx3.pump_one_command(2_008).unwrap()); // Re-synced SetOemIcons (OemIconSet)
    assert_eq!(rx3.oem_icons.as_ref().unwrap().0, "Greenlight");
    assert_eq!(rx3.oem_icons.as_ref().unwrap().1.len(), 2);
    let ack = host.recv_and_reconcile_event(2_010).unwrap().unwrap();
    assert_eq!(ack, ContinuityEvent::NightModeAck { enabled: true });

    rx3.connect_phone(2_100, "Phone Two").unwrap();
    let _ = host.recv_and_reconcile_event(2_100).unwrap().unwrap();
    let _ = host.recv_and_reconcile_event(2_105).unwrap().unwrap();
    assert!(contains_sps_pps_idr(&host.recv_vpu_frame().unwrap().unwrap()));
    assert!(rx3.pump_one_command(2_110).unwrap());
    assert!(contains_sps_pps_idr(&host.recv_vpu_frame().unwrap().unwrap()));
    assert!(host.modes.carplay_connected());
    assert!(host.showing_carplay);
}

#[test]
fn abi_07_take_vs_borrow_audio_arbitration_and_iap2_location_and_oem_icons() {
    use greenlight_carplay::{
        encode_nmea_bundle, GnssFix, GnssFixQuality, ModeEffect, NmeaSentenceMask,
        ResourceKind,
    };

    let tmp = TempSocketDir::new("audio-loc");
    let mut host = ConformanceHost::bind_in_dir(tmp.path(), false).unwrap();
    let mut rx = MockCarPlayReceiver::default();
    complete_handshake_and_connect(&mut host, &mut rx, "Driver iPhone");

    // 1. Native FM owns mainAudio initially; incoming phone call BORROWS mainAudio -> pauses, then resumes!
    assert_eq!(host.modes.main_audio_permanent_owner(), Entity::Accessory);
    let call_start_eff = host.modes.set_phone_call(Some(Entity::Controller));
    assert!(call_start_eff.contains(&ModeEffect::PauseNativeAudio));
    assert_eq!(host.modes.main_audio_owner(), Entity::Controller);

    let call_end_eff = host.modes.set_phone_call(None);
    assert!(call_end_eff.contains(&ModeEffect::ResumeNativeAudio));
    assert_eq!(host.modes.main_audio_owner(), Entity::Accessory);

    // 2. Permanent Take(mainAudio=Controller) permanently stops native audio.
    let take_audio = host
        .modes
        .take_resource(ResourceKind::MainAudio, Entity::Controller);
    assert!(take_audio.contains(&ModeEffect::StopNativeAudio));
    assert_eq!(host.modes.main_audio_permanent_owner(), Entity::Controller);

    // 3. Valid SetOemIcons + SendLocation pass cleanly over live Continuity Unix socket.
    host.send_command(
        500,
        ContinuityCommand::SetOemIcons {
            label: "Greenlight".into(),
            icons: vec![OemIconDescriptor {
                width_px: 120,
                height_px: 120,
                prerendered: true,
                byte_len: 1024,
                path: Some("/usr/share/greenlight/assets/return-120.png".into()),
            }],
        },
    )
    .unwrap();
    assert!(rx.pump_one_command(505).unwrap());
    assert_eq!(rx.oem_icons.as_ref().unwrap().0, "Greenlight");

    let fix = GnssFix {
        timestamp_utc_ms: 1_760_000_000_000,
        latitude_deg: 37.3346,
        longitude_deg: -122.0090,
        altitude_m: 15.0,
        geoid_separation_m: -32.0,
        speed_kph: 0.0,
        heading_deg: 0.0,
        satellites: 10,
        hdop: 0.9,
        fix_quality: GnssFixQuality::GpsFix,
    };
    let nmea = encode_nmea_bundle(&fix, NmeaSentenceMask::iap2_standard());
    host.send_command(
        600,
        ContinuityCommand::SendLocation {
            fix,
            nmea_sentences: nmea,
        },
    )
    .unwrap();
    assert!(rx.pump_one_command(605).unwrap());
    assert_eq!(rx.location_fixes_received, 1);

    // 4. In-car GNSS contract (#11/#26): synthetic bench GNSS MUST fail closed unless GREENLIGHT_BENCH_GPS=1!
    assert!(!greenlight_carplay::bench_gps_enabled_from(None));
    assert!(!greenlight_carplay::bench_gps_enabled_from(Some("")));
    assert!(!greenlight_carplay::bench_gps_enabled_from(Some("0")));
    assert!(!greenlight_carplay::bench_gps_enabled_from(Some("false")));
    assert!(!greenlight_carplay::bench_gps_enabled_from(Some("true")));
    assert!(greenlight_carplay::bench_gps_enabled_from(Some("1")));
}
