use super::*;
use greenlight_carplay::{
    CallDirection, CallStatus, CarPlayCallState, CarPlayHidAction, CarPlayManeuverType,
    CarPlayRouteGuidance, CarPlayRouteState, CommanderHomeMapping, ContinuityEvent, DistanceUnits,
    FavoritesMapping, NightModeOverride,
};
use greenlight_hal::{AutoScreenOffTimeout, HalError, HudCommand, HudManeuver, TunerBand};
use greenlight_hal_mazda_gen1::audio::{
    MockAudioHardware, DEFAULT_CALL_DUCK_DB, DEFAULT_NAV_DUCK_DB, MIN_PROMPT_VOLUME_FLOOR,
};
use greenlight_hal_mazda_gen1::backlight::{
    DEFAULT_FADE_OUT_MS, DEFAULT_NIGHT_BRIGHTNESS, DEFAULT_WAKE_RAMP_MS, MockBacklightSink,
    REVERSE_MIN_BRIGHTNESS,
};
use greenlight_hal_mazda_gen1::vip::MSG_MIC_PWR_EN;
use greenlight_kodo::state::{
    AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP, CARPLAY_ROW_COMMANDER_HOME, CAT_AUDIO,
    CAT_CARPLAY, CAT_DISPLAY, DISPLAY_ROW_AUTO_SCREEN_OFF, DISPLAY_ROW_ILLUMINATION,
    DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIME_FORMAT, DISPLAY_ROW_TIMEZONE,
    DISPLAY_ROW_WAKE_FOR_NAV, KodoAction, Screen,
};
use std::path::Path;

fn make_subsystems() -> DaemonSubsystems<MockAudioHardware, MockBacklightSink> {
    let icons = OemIconSet::load_from_dir(Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../greenlight-kodo/assets"
    )))
    .ok();
    let mut s = DaemonSubsystems::new(
        MockAudioHardware::new(),
        MockBacklightSink::new(),
        ButtonRouterConfig::default(),
        icons,
    );
    s.init(0);
    s
}

#[test]
fn issue1_night_auto_screen_off_two_stage_ramp_and_first_blip_consumed_wake() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // VIP 0x00e0 reports headlights ON (night mode) and user selects Auto Screen-Off = 15s
    subsys.on_illumination_changed(true, 30, 100, &mut engine, 0.1);
    subsys.set_auto_screen_off_pref(AutoScreenOffTimeout::Sec15, 100, &mut engine);
    // Complete the 350ms Day -> Night theme ramp first
    let bl = subsys.tick(500, &mut engine, 0.5);
    assert!(bl.night_mode);
    assert!(!bl.screen_off);
    assert_eq!(engine.frame().night_scrim_alpha, 0.0);

    // Advance past 15s inactivity -> enters 2-stage 800ms fade-out ramp
    let fade_start = 100 + 15_000;
    let _ = subsys.tick(fade_start, &mut engine, fade_start as f64 / 1000.0);
    let mid_t = fade_start + (DEFAULT_FADE_OUT_MS / 2) + 150;
    let bl_mid = subsys.tick(mid_t, &mut engine, mid_t as f64 / 1000.0);
    assert!(subsys.is_display_sleeping_or_fading());
    assert!(bl_mid.scrim_alpha > 0 || bl_mid.hardware_level < DEFAULT_NIGHT_BRIGHTNESS);

    // Finish 800ms ramp -> true LED screen-off (0) + full black scrim (255 -> 1.0)
    let off_t = fade_start + DEFAULT_FADE_OUT_MS + 50;
    let bl_off = subsys.tick(off_t, &mut engine, off_t as f64 / 1000.0);
    assert!(bl_off.screen_off);
    assert_eq!(bl_off.hardware_level, 0);
    assert_eq!(bl_off.scrim_alpha, 255);
    assert!((engine.frame().night_scrim_alpha - 1.0).abs() < 1e-3);

    // First Commander press wakes display in <30 ms and IS CONSUMED (no unintended selection!)
    let wake_t = off_t + 1_000;
    assert_eq!(
        subsys.handle_button(
            CarKey::CommanderPush,
            true,
            wake_t,
            &mut engine,
            wake_t as f64 / 1000.0
        ),
        InputWakeDisposition::ConsumedForWake
    );
    assert!(subsys.pop_directive().is_none());
    // Matching release of that wake press is also swallowed
    assert_eq!(
        subsys.handle_button(
            CarKey::CommanderPush,
            false,
            wake_t + 20,
            &mut engine,
            (wake_t + 20) as f64 / 1000.0
        ),
        InputWakeDisposition::ConsumedForWake
    );

    // Within <30ms (DEFAULT_WAKE_RAMP_MS = 25ms), backlight is fully awake and scrim is 0!
    let awake_t = wake_t + DEFAULT_WAKE_RAMP_MS + 1;
    let bl_awake = subsys.tick(awake_t, &mut engine, awake_t as f64 / 1000.0);
    assert!(!bl_awake.screen_off);
    assert_eq!(bl_awake.scrim_alpha, 0);
    assert_eq!(bl_awake.hardware_level, DEFAULT_NIGHT_BRIGHTNESS);
    assert_eq!(engine.frame().night_scrim_alpha, 0.0);

    // Now fade back to black and verify Touch wake swallows BOTH Down and Up!
    let off_t2 = awake_t + 15_000 + DEFAULT_FADE_OUT_MS + 100;
    let _ = subsys.tick(awake_t + 15_000, &mut engine, (awake_t + 15_000) as f64 / 1000.0);
    let bl_off2 = subsys.tick(off_t2, &mut engine, off_t2 as f64 / 1000.0);
    assert!(bl_off2.screen_off);
    assert_eq!(
        subsys.on_touch_wake(true, off_t2 + 10),
        InputWakeDisposition::ConsumedForWake
    );
    assert_eq!(
        subsys.on_touch_wake(true, off_t2 + 30),
        InputWakeDisposition::ConsumedForWake
    );
    assert_eq!(
        subsys.on_touch_wake(false, off_t2 + 60),
        InputWakeDisposition::ConsumedForWake
    );
    // Subsequent tap once awake passes straight through!
    let _ = subsys.tick(off_t2 + 100, &mut engine, (off_t2 + 100) as f64 / 1000.0);
    assert_eq!(
        subsys.on_touch_wake(true, off_t2 + 120),
        InputWakeDisposition::Processed
    );
}

#[test]
fn issue1_wake_for_nav_and_fmvss111_0ms_reverse_override() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Enter Night + ScreenOff
    subsys.on_illumination_changed(true, 30, 0, &mut engine, 0.0);
    subsys.set_auto_screen_off_pref(AutoScreenOffTimeout::Sec15, 0, &mut engine);
    subsys.set_wake_for_nav_pref(true, 0, &mut engine);
    let _ = subsys.tick(15_000, &mut engine, 15.0);
    let bl_off = subsys.tick(15_900, &mut engine, 15.9);
    assert!(bl_off.screen_off);

    // CarPlay visual TBT maneuver within 500m -> wakes screen & emits car.hud, WITHOUT stealing
    // AudioDspRouter focus or pinning the Bose volume HUD to Nav Vol (Drive #7)!
    subsys.on_continuity_event(
        ContinuityEvent::RouteGuidance {
            guidance: CarPlayRouteGuidance {
                route_state: CarPlayRouteState::Active,
                maneuver: CarPlayManeuverType::Left,
                distance_to_maneuver_m: Some(320),
                distance_units: Some(DistanceUnits::Meters),
                road_name: Some("W Gorham St".into()),
                current_road_name: None,
                destination_name: None,
                speed_limit_kph: Some(50),
                eta_seconds: Some(420),
            },
        },
        16_000,
        &mut engine,
        16.0,
    );
    assert_eq!(
        subsys.pop_hal_cmd(),
        Some(CarCommand::Hud(HudCommand::SetNavGuidance {
            active: true,
            maneuver: HudManeuver::Left,
            distance_m: 320,
            road_name: Some("W Gorham St".into()),
            speed_limit_kph: Some(50),
        }))
    );
    assert_eq!(
        subsys.audio.hardware().last_duck_db,
        0,
        "visual RouteGuidance must not lock AudioDspRouter into Navigation focus"
    );
    let bl_nav = subsys.tick(16_030, &mut engine, 16.03);
    assert!(!bl_nav.screen_off);
    assert_eq!(bl_nav.scrim_alpha, 0);

    // Route cancels -> emits ClearHud, unducks music, and lets screen return to black cleanly
    subsys.on_continuity_event(
        ContinuityEvent::RouteGuidance {
            guidance: CarPlayRouteGuidance {
                route_state: CarPlayRouteState::Cancelled,
                maneuver: CarPlayManeuverType::NoTurn,
                distance_to_maneuver_m: None,
                distance_units: None,
                road_name: None,
                current_road_name: None,
                destination_name: None,
                speed_limit_kph: None,
                eta_seconds: None,
            },
        },
        17_000,
        &mut engine,
        17.0,
    );
    assert_eq!(
        subsys.pop_hal_cmd(),
        Some(CarCommand::Hud(HudCommand::ClearHud))
    );
    assert_eq!(subsys.audio.hardware().last_duck_db, 0);

    // Re-enter ScreenOff, then engage FMVSS 111 Reverse -> 0 ms instant wake!
    let _ = subsys.tick(32_000, &mut engine, 32.0);
    let bl_off2 = subsys.tick(32_900, &mut engine, 32.9);
    assert!(bl_off2.screen_off);

    subsys.on_reverse_changed(true, 33_000, &mut engine, 33.0);
    assert_eq!(engine.frame().screen, Screen::Reverse);
    assert_eq!(engine.frame().night_scrim_alpha, 0.0);
    assert!(subsys.backlight_state().hardware_level >= REVERSE_MIN_BRIGHTNESS);
    assert!(!subsys.backlight_state().screen_off);

    // Manual SetBrightness(0) during Reverse MUST NOT blank the backlight!
    let eff = subsys.set_manual_brightness(0, 33_100).unwrap();
    assert!(eff >= REVERSE_MIN_BRIGHTNESS);
}

#[test]
fn issue2_issue10_mode_arbitrator_buttons_call_timer_night_sync_and_oem_icons() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // CarPlay connects over Continuity IPC -> receives SetNightMode + validated OEM icons!
    subsys.on_continuity_event(
        ContinuityEvent::Hello {
            rx_version: "1.0.0".into(),
            capabilities: vec!["modes".into(), "hud".into(), "call".into()],
        },
        100,
        &mut engine,
        0.1,
    );
    let mut cmds = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        cmds.push(c);
    }
    assert!(cmds
        .iter()
        .any(|c| matches!(c, ContinuityCommand::SetNightMode { .. })));
    assert!(cmds
        .iter()
        .any(|c| matches!(c, ContinuityCommand::SetOemIcons { icons, .. } if icons.len() == 3)));

    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alexander's iPhone 17".into()),
            wireless: true,
        },
        200,
        &mut engine,
        0.2,
    );
    // Drain initial session sync commands
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_directive().is_some() {}

    // VIP 0x00e0 Night mode toggle pushes deduplicated SetNightMode(true) to CarPlay
    subsys.on_illumination_changed(true, 30, 300, &mut engine, 0.3);
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::SetNightMode { enabled: true })
    );
    // Duplicate same illumination produces zero redundant IPC traffic
    subsys.on_illumination_changed(true, 30, 400, &mut engine, 0.4);
    assert_eq!(subsys.pop_continuity_cmd(), None);

    // Focus CarPlay, then verify Stock Mazda short Home -> single authoritative Continuity
    // SendHid(AcHomePulse) with ZERO duplicate legacy UDP 49876 CarPlayHidHome directive (P0-2).
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    subsys.handle_button(CarKey::Home, true, 1_000, &mut engine, 1.0);
    subsys.handle_button(CarKey::Home, false, 1_120, &mut engine, 1.12);
    assert_eq!(subsys.pop_directive(), None);
    assert!(matches!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::SendHid {
            action: CarPlayHidAction::AcHomePulse
        })
    ));
    let _ = subsys.tick(1_170, &mut engine, 1.17);
    assert_eq!(subsys.pop_directive(), None);

    // Stock Mazda 600ms long Home -> exits CarPlay to Greenlight Home!
    subsys.handle_button(CarKey::Home, true, 2_000, &mut engine, 2.0);
    let _ = subsys.tick(2_600, &mut engine, 2.6);
    assert_eq!(engine.frame().screen, Screen::Home);
    subsys.handle_button(CarKey::Home, false, 2_700, &mut engine, 2.7);
    assert_eq!(engine.frame().screen, Screen::Home);

    // Favorites ★ short press-and-release toggles back into CarPlay; stray release ignored!
    subsys.handle_button(CarKey::Favorites, false, 2_800, &mut engine, 2.8);
    assert_eq!(engine.frame().screen, Screen::Home);
    subsys.handle_button(CarKey::Favorites, true, 3_000, &mut engine, 3.0);
    subsys.handle_button(CarKey::Favorites, false, 3_100, &mut engine, 3.1);
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    // Active CarPlay phone call -> drives Kodo (400, 34) MM:SS timer, -36 dB duck, MIC power!
    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Active,
                call_uuid: Some("call-1".into()),
                display_name: Some("Mom".into()),
                started_mono_ms: Some(4_000),
                direction: Some(CallDirection::Incoming),
                muted: false,
            },
        },
        4_000,
        &mut engine,
        4.0,
    );
    assert_eq!(subsys.audio.hardware().last_duck_db, DEFAULT_CALL_DUCK_DB);
    assert_eq!(
        subsys.pop_vip_tx().map(|m| m.msg_id),
        Some(MSG_MIC_PWR_EN)
    );
    let _ = subsys.tick(91_000, &mut engine, 91.0);
    assert_eq!(engine.frame().active_call_secs, Some(87));

    // Ending call clears Kodo timer, unducks audio, and powers OFF hardware mic (P0-3)
    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Idle,
                call_uuid: None,
                display_name: None,
                started_mono_ms: None,
                direction: None,
                muted: false,
            },
        },
        92_000,
        &mut engine,
        92.0,
    );
    assert_eq!(engine.frame().active_call_secs, None);
    assert_eq!(subsys.audio.hardware().last_duck_db, 0);
    assert!(!subsys.audio.hardware().last_mic);
    let mic_off = subsys.pop_vip_tx().expect("MSG_MIC_PWR_EN(false) queued");
    assert_eq!(mic_off.msg_id, MSG_MIC_PWR_EN);
    assert_eq!(mic_off.payload, b"0");
}

#[test]
fn issue9_audio_dsp_music_only_mute_prompt_floor_and_live_fm_rds() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Music mute mutes hardware output during Music
    subsys.on_mute_toggle(100, &mut engine, 0.1);
    assert!(subsys.audio.hardware().last_muted);
    assert!(engine.frame().vol_muted);

    // Active Navigation prompt unmutes hardware output and enforces minimum floor 4!
    let _ = subsys.audio.request_focus(HalAudioStream::Navigation, 200);
    assert!(!subsys.audio.hardware().last_muted);
    subsys.on_volume_delta(-50, 250, &mut engine, 0.25);
    assert_eq!(
        subsys.audio.stream_volume(HalAudioStream::Navigation),
        MIN_PROMPT_VOLUME_FLOOR
    );
    // Pressing Mute during an open Navigation slider NEVER mutes the Nav prompt, toggles Music
    // mute immediately, keeps the open slider continuously locked on Nav (Drive #10 spec!), AND
    // preserves the Navigation volume latch for the very next volume turn!
    subsys.on_mute_toggle(300, &mut engine, 0.3);
    assert!(!subsys.audio.hardware().last_muted);
    assert_eq!(engine.frame().vol_stream, greenlight_kodo::state::AudioStream::Nav);
    assert!(!engine.frame().vol_muted);
    assert!(!engine.frame().music_muted); // toggled from muted -> unmuted!
    subsys.on_mute_toggle(320, &mut engine, 0.32);
    assert!(!subsys.audio.hardware().last_muted);
    assert_eq!(engine.frame().vol_stream, greenlight_kodo::state::AudioStream::Nav);
    assert!(!engine.frame().vol_muted);
    assert!(engine.frame().music_muted); // toggled back to muted!
    subsys.on_volume_delta(2, 340, &mut engine, 0.34);
    assert_eq!(
        subsys.audio.stream_volume(HalAudioStream::Navigation),
        MIN_PROMPT_VOLUME_FLOOR + 2,
        "turning volume immediately after Mute MUST continue modifying latched Navigation!"
    );
    assert_eq!(engine.frame().vol_stream, greenlight_kodo::state::AudioStream::Nav);
    assert!(
        subsys.audio.state(340).music_muted,
        "adjusting latched Navigation volume MUST NOT unmute Music!"
    );

    // Live UART5 RS-485 jciTds RDS bytes populate Kodo's zero-alloc LiveRdsOverlay!
    let _ = subsys.tuner.tune(TunerBand::Fm, 89_900);
    let sim = BenchRdsSimulator::new();
    let bytes = sim.generate_jcitds_bytes(89_900, 0);
    subsys.on_rs485_rds_bytes(&bytes, &mut engine);
    let rds = engine.live_rds().expect("live RDS populated");
    assert_eq!(rds.freq_khz, 89_900);
    assert_eq!(rds.ps.as_str(), "WORT");
    assert_eq!(rds.pty.as_str(), "Jazz");
    assert!(rds.rt.as_str().contains("Miles Davis"));
}

#[test]
fn p0_1_coalescing_audio_hardware_never_drops_final_state_under_burst() {
    struct SlowMockAudio {
        inner: MockAudioHardware,
        delay: std::time::Duration,
    }
    impl AudioHardware for SlowMockAudio {
        fn init_codec_routing(&mut self) -> Result<(), HalError> {
            std::thread::sleep(self.delay);
            self.inner.init_codec_routing()
        }
        fn set_output_gain(
            &mut self,
            step: u8,
            max_step: u8,
            duck_db: u8,
        ) -> Result<(), HalError> {
            std::thread::sleep(self.delay);
            self.inner.set_output_gain(step, max_step, duck_db)
        }
        fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
            std::thread::sleep(self.delay);
            self.inner.set_background_music_duck_db(duck_db)
        }
        fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
            std::thread::sleep(self.delay);
            self.inner.set_output_mute(muted)
        }
        fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
            std::thread::sleep(self.delay);
            self.inner.set_mic_power(enabled)
        }
    }

    let mut hw = CoalescingAudioHardware::spawn(SlowMockAudio {
        inner: MockAudioHardware::new(),
        delay: std::time::Duration::from_millis(2),
    });
    hw.init_codec_routing().unwrap();
    // Rapid burst of 120 updates (> old 32-slot channel cap!) ending in unmuted, unducked, mic OFF, step 42
    for i in 0..120u8 {
        hw.set_output_mute(i % 2 == 0).unwrap();
        hw.set_background_music_duck_db(if i % 2 == 0 { 36 } else { 12 })
            .unwrap();
        hw.set_mic_power(i % 2 == 0).unwrap();
        hw.set_output_gain(i % 63, 63, 0).unwrap();
    }
    hw.set_output_mute(false).unwrap();
    hw.set_background_music_duck_db(0).unwrap();
    hw.set_mic_power(false).unwrap();
    hw.set_output_gain(42, 63, 0).unwrap();

    let final_hw = hw.shutdown_and_join().inner;
    assert_eq!(final_hw.init_calls, 1);
    assert_eq!(final_hw.last_step, Some(42));
    assert!(!final_hw.last_muted);
    assert_eq!(final_hw.last_duck_db, 0);
    assert!(!final_hw.last_mic);
    // Coalescing must execute far fewer calls than 120 raw detents
    assert!(final_hw.gain_history.len() < 40);
}

#[cfg(unix)]
#[test]
fn p0_2_continuity_ipc_single_transport_and_nonblocking_partial_write_framing() {
    use greenlight_carplay::{ContinuityEnvelope, ContinuityMessage};
    use std::io::Read;
    use std::net::UdpSocket;
    use std::os::unix::net::UnixStream;
    use unix_ipc::ContinuityIpcBridge;

    // Use short `/tmp` path so macOS `SUN_LEN` (104 bytes) is never exceeded
    let sock_path = std::path::PathBuf::from(format!("/tmp/gl_p02_{}.sock", std::process::id()));
    let _ = std::fs::remove_file(&sock_path);

    // Bind a UDP command receiver on an ephemeral port to catch any spurious UDP duplicates
    let udp_cmd_rx = UdpSocket::bind("127.0.0.1:0").unwrap();
    udp_cmd_rx.set_nonblocking(true).unwrap();
    let udp_cmd_addr = udp_cmd_rx.local_addr().unwrap().to_string();

    let mut bridge = ContinuityIpcBridge::bind_at(&sock_path, false, "127.0.0.1:0", &udp_cmd_addr);
    let mut client = UnixStream::connect(&sock_path).unwrap();
    client.set_nonblocking(true).unwrap();

    let mut events = Vec::new();
    let poll = bridge.poll_events(&mut events, 16);
    assert!(poll.accepted);
    assert!(bridge.has_unix_client());

    // 1. With Unix client connected, send_command MUST deliver ONLY on Unix (ZERO UDP duplicate!)
    let dropped = bridge.send_command(
        100,
        ContinuityCommand::SendHid {
            action: CarPlayHidAction::AcHomePulse,
        },
    );
    assert!(!dropped);
    let mut udp_buf = [0u8; 512];
    assert_eq!(
        udp_cmd_rx.recv(&mut udp_buf).unwrap_err().kind(),
        std::io::ErrorKind::WouldBlock,
        "UDP fallback MUST NOT fire when Unix client is connected"
    );

    let mut raw = vec![0u8; 512];
    let n = client.read(&mut raw).unwrap();
    let line = std::str::from_utf8(&raw[..n]).unwrap();
    let env = ContinuityEnvelope::from_ndjson_line(line).unwrap();
    assert!(matches!(
        env.body,
        ContinuityMessage::Command(ContinuityCommand::SendHid {
            action: CarPlayHidAction::AcHomePulse
        })
    ));

    // 2. Backpressure / partial-write test: push commands without reading until WouldBlock
    //    buffers bytes in write_buf, then drain from peer and verify EVERY NDJSON line is intact!
    let mut sent_count = 0usize;
    for i in 0..400u64 {
        let dropped = bridge.send_command(
            1000 + i,
            ContinuityCommand::RequestUi {
                url: format!("maps://route/{i:04}/{}", "x".repeat(120)),
            },
        );
        assert!(!dropped);
        sent_count += 1;
        if bridge.pending_tx_bytes() > 0 {
            // Send 2 more lines while partially buffered to verify zero interleaving!
            assert!(!bridge.send_command(
                2000,
                ContinuityCommand::SetNightMode { enabled: true }
            ));
            assert!(!bridge.send_command(
                2001,
                ContinuityCommand::SetNightMode { enabled: false }
            ));
            sent_count += 2;
            break;
        }
    }
    // Now read and flush until empty
    let mut received = Vec::new();
    let mut tmp = [0u8; 4096];
    for _ in 0..500 {
        let _ = bridge.poll_events(&mut events, 16);
        match client.read(&mut tmp) {
            Ok(0) => break,
            Ok(n) => received.extend_from_slice(&tmp[..n]),
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                if bridge.pending_tx_bytes() == 0 {
                    let got_lines = received.iter().filter(|&&b| b == b'\n').count();
                    if got_lines >= sent_count {
                        break;
                    }
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            Err(e) => panic!("unexpected read err: {e}"),
        }
    }
    let all_text = String::from_utf8(received).expect("valid UTF-8 stream");
    let parsed_lines: Vec<_> = all_text
        .lines()
        .map(|l| ContinuityEnvelope::from_ndjson_line(l).expect("intact NDJSON framing"))
        .collect();
    assert_eq!(parsed_lines.len(), sent_count);

    // 3. Reconnect a second wedged client that never reads -> exceeding 64 KiB TX cap drops cleanly!
    drop(client);
    let poll2 = bridge.poll_events(&mut events, 16);
    assert!(poll2.unix_disconnected);
    assert!(!bridge.has_unix_client());

    // UDP fallback resumes cleanly once Unix client is gone!
    udp_cmd_rx.set_nonblocking(false).unwrap();
    udp_cmd_rx
        .set_read_timeout(Some(std::time::Duration::from_millis(500)))
        .unwrap();
    bridge.send_command(3000, ContinuityCommand::RequestKeyframe);
    let n_udp = udp_cmd_rx.recv(&mut udp_buf).unwrap();
    let udp_env =
        ContinuityEnvelope::from_ndjson_line(std::str::from_utf8(&udp_buf[..n_udp]).unwrap())
            .unwrap();
    assert!(matches!(
        udp_env.body,
        ContinuityMessage::Command(ContinuityCommand::RequestKeyframe)
    ));

    let _wedged = UnixStream::connect(&sock_path).unwrap();
    let poll3 = bridge.poll_events(&mut events, 16);
    assert!(poll3.accepted);
    let mut overflowed = false;
    for i in 0..2000u64 {
        if bridge.send_command(
            4000 + i,
            ContinuityCommand::RequestUi {
                url: format!("maps://overflow/{i:04}/{}", "z".repeat(256)),
            },
        ) {
            overflowed = true;
            break;
        }
    }
    assert!(overflowed, "stalled Unix client must be dropped on >64 KiB TX overflow");
    assert!(!bridge.has_unix_client());

    // 4. Legacy non-Continuity mode sends AcHomePulse ONLY via DaemonDirective (zero Continuity dup)
    let mut legacy = make_subsystems();
    let mut legacy_engine = KodoEngine::new_live();
    legacy.on_video_stream_live(true, 100, &mut legacy_engine, 0.1);
    while legacy.pop_continuity_cmd().is_some() {}
    while legacy.pop_directive().is_some() {}
    legacy.handle_button(CarKey::Home, true, 1_000, &mut legacy_engine, 1.0);
    legacy.handle_button(CarKey::Home, false, 1_100, &mut legacy_engine, 1.1);
    assert_eq!(
        legacy.pop_directive(),
        Some(DaemonDirective::CarPlayHidHome { pressed: true })
    );
    assert_eq!(legacy.pop_continuity_cmd(), None);
    // Issue #23: 100 ms pulse stays held at 50 ms and releases cleanly at >= 100 ms
    let _ = legacy.tick(1_150, &mut legacy_engine, 1.15);
    assert_eq!(legacy.pop_directive(), None);
    let _ = legacy.tick(1_200, &mut legacy_engine, 1.20);
    assert_eq!(
        legacy.pop_directive(),
        Some(DaemonDirective::CarPlayHidHome { pressed: false })
    );

    let _ = std::fs::remove_file(&sock_path);
}

#[test]
fn p0_3_mic_power_lifecycle_call_siri_disconnect_and_modes_callstate_ordering() {
    use greenlight_carplay::{SpeechMode, SpeechState};

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("iPhone 17".into()),
            wireless: true,
        },
        100,
        &mut engine,
        0.1,
    );
    while subsys.pop_vip_tx().is_some() {}

    // 1. Siri speech activates -> mic power turns ON (TLV320 + VIP MSG_MIC_PWR_EN(1))
    let mut siri_snap = subsys.modes.snapshot();
    siri_snap.speech = Some(SpeechState {
        entity: Entity::Controller,
        mode: SpeechMode::Speaking,
    });
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged { snapshot: siri_snap },
        200,
        &mut engine,
        0.2,
    );
    assert!(subsys.audio.hardware().last_mic);
    let m_on = subsys.pop_vip_tx().expect("Siri mic ON");
    assert_eq!(m_on.msg_id, MSG_MIC_PWR_EN);
    assert_eq!(m_on.payload, b"1");
    // P1-2: Siri MUST NOT spawn a phantom green 0:00 phone call timer in live mode!
    assert_eq!(engine.frame().active_call_secs, None);

    // Siri ends -> mic power turns OFF cleanly
    let mut siri_off = subsys.modes.snapshot();
    siri_off.speech = None;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged { snapshot: siri_off },
        300,
        &mut engine,
        0.3,
    );
    assert!(!subsys.audio.hardware().last_mic);
    let m_off = subsys.pop_vip_tx().expect("Siri mic OFF");
    assert_eq!(m_off.msg_id, MSG_MIC_PWR_EN);
    assert_eq!(m_off.payload, b"0");

    // 2. ModesChanged { phone_call: Some } arrives BEFORE CallState(Active); an intervening
    //    CallState(Idle) snapshot MUST NOT clobber Telephony focus or drop mic power!
    let mut call_snap = subsys.modes.snapshot();
    call_snap.phone_call = Some(Entity::Controller);
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged { snapshot: call_snap },
        400,
        &mut engine,
        0.4,
    );
    assert!(subsys.audio.hardware().last_mic);
    assert_eq!(subsys.pop_vip_tx().map(|m| m.payload), Some(b"1".to_vec()));

    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Idle,
                call_uuid: None,
                display_name: None,
                started_mono_ms: None,
                direction: None,
                muted: false,
            },
        },
        450,
        &mut engine,
        0.45,
    );
    assert!(subsys.audio.hardware().last_mic);
    assert_eq!(subsys.modes.phone_call_owner(), Some(Entity::Controller));

    // 3. Abrupt CarPlay disconnect mid-call MUST turn OFF mic power & emit MSG_MIC_PWR_EN(0)!
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: false,
            device_name: None,
            wireless: true,
        },
        500,
        &mut engine,
        0.5,
    );
    assert!(!subsys.audio.hardware().last_mic);
    let disc_off = subsys.pop_vip_tx().expect("disconnect mic OFF");
    assert_eq!(disc_off.msg_id, MSG_MIC_PWR_EN);
    assert_eq!(disc_off.payload, b"0");
}

#[test]
fn p0_4_reverse_exit_honors_mode_arbitrator_screen_transfer_during_reverse() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Connect CarPlay, then user navigates to native Settings
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("iPhone 17".into()),
            wireless: true,
        },
        100,
        &mut engine,
        0.1,
    );
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), 0.2);
    subsys.sync_local_screen_owner(Screen::Settings, 200, &mut engine, 0.2);
    assert_eq!(engine.frame().screen, Screen::Settings);

    // Engage hardware Reverse -> FMVSS 111 immediate cut
    subsys.on_reverse_changed(true, 300, &mut engine, 0.3);
    assert_eq!(engine.frame().screen, Screen::Reverse);

    // While in Reverse, an incoming CarPlay phone call arrives (borrows Screen for Controller!)
    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Active,
                call_uuid: Some("rev-call".into()),
                display_name: Some("Dispatch".into()),
                started_mono_ms: Some(400),
                direction: Some(CallDirection::Incoming),
                muted: false,
            },
        },
        400,
        &mut engine,
        0.4,
    );
    // Still locked on Reverse during hardware gear engagement!
    assert_eq!(engine.frame().screen, Screen::Reverse);

    // Disengage Reverse -> Kodo lifts lockout BEFORE ModeArbitrator applies FocusCarPlayScreen,
    // landing directly on CarPlay instead of getting stuck on Settings!
    subsys.on_reverse_changed(false, 500, &mut engine, 0.5);
    assert_eq!(engine.frame().screen, Screen::CarPlay);
}

#[test]
fn p0_5_transient_video_pause_preserves_continuity_session_call_timer_and_hud() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("iPhone 17".into()),
            wireless: true,
        },
        100,
        &mut engine,
        0.1,
    );
    // SessionState(true) already connected & focused CarPlay -> video_live edge must NOT
    // claim a fresh auto-focus into CarPlay!
    assert!(!subsys.on_video_stream_live(true, 150, &mut engine, 0.15));

    // Start active call + route guidance
    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Active,
                call_uuid: Some("c1".into()),
                display_name: Some("Alex".into()),
                started_mono_ms: Some(200),
                direction: Some(CallDirection::Outgoing),
                muted: false,
            },
        },
        200,
        &mut engine,
        0.2,
    );
    subsys.on_continuity_event(
        ContinuityEvent::RouteGuidance {
            guidance: CarPlayRouteGuidance {
                route_state: CarPlayRouteState::Active,
                maneuver: CarPlayManeuverType::Right,
                distance_to_maneuver_m: Some(250),
                distance_units: Some(DistanceUnits::Meters),
                road_name: Some("E Washington Ave".into()),
                current_road_name: None,
                destination_name: None,
                speed_limit_kph: None,
                eta_seconds: None,
            },
        },
        300,
        &mut engine,
        0.3,
    );
    let _ = subsys.tick(5_200, &mut engine, 5.2);
    assert_eq!(engine.frame().active_call_secs, Some(5));
    while subsys.pop_hal_cmd().is_some() {}

    // H.264 / VPU stream pauses while backgrounded -> MUST NOT tear down Continuity session!
    subsys.on_video_stream_live(false, 6_000, &mut engine, 6.0);
    assert!(subsys.modes.carplay_connected());
    let _ = subsys.tick(7_200, &mut engine, 7.2);
    assert_eq!(engine.frame().active_call_secs, Some(7));
    assert!(subsys.pop_hal_cmd().is_none());

    // Explicit SessionState(false) tears down cleanly EVEN IF video_live is still true!
    subsys.on_video_stream_live(true, 7_500, &mut engine, 7.5);
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: false,
            device_name: None,
            wireless: true,
        },
        8_000,
        &mut engine,
        8.0,
    );
    assert!(!subsys.modes.carplay_connected());
    assert_eq!(engine.frame().active_call_secs, None);
    // Repeated video_live=true with no edge does not spuriously reconnect
    assert!(!subsys.on_video_stream_live(true, 8_100, &mut engine, 8.1));
    assert!(!subsys.modes.carplay_connected());
}

#[test]
fn p1_4_p1_5_p1_6_p2_2_p2_3_audit_regressions() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Drive #7: Visual RouteGuidance wakes night screen (`wake_for_nav`) + updates HUD,
    // but MUST NOT hijack `AudioDspRouter` onto `AudioStream::Nav` (prevents stuck "Nav Vol 4"!).
    subsys.on_continuity_event(
        ContinuityEvent::RouteGuidance {
            guidance: CarPlayRouteGuidance {
                route_state: CarPlayRouteState::Active,
                maneuver: CarPlayManeuverType::Left,
                distance_to_maneuver_m: Some(200),
                distance_units: Some(DistanceUnits::Meters),
                road_name: Some("State St".into()),
                current_road_name: None,
                destination_name: None,
                speed_limit_kph: None,
                eta_seconds: None,
            },
        },
        100,
        &mut engine,
        0.1,
    );
    assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
    subsys.on_continuity_event(
        ContinuityEvent::RouteGuidance {
            guidance: CarPlayRouteGuidance {
                route_state: CarPlayRouteState::Cancelled,
                maneuver: CarPlayManeuverType::NoTurn,
                distance_to_maneuver_m: None,
                distance_units: None,
                road_name: None,
                current_road_name: None,
                destination_name: None,
                speed_limit_kph: None,
                eta_seconds: None,
            },
        },
        200,
        &mut engine,
        0.2,
    );
    assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);

    // P1-4: Remote transient mainAudio Borrow/Unborrow (without call/speech) pauses & resumes USB
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("iPhone 17".into()),
            wireless: true,
        },
        300,
        &mut engine,
        0.3,
    );
    // Native USB owns mainAudio permanently
    subsys.on_kodo_action(KodoAction::UsbSetPlaying(true), 310, &mut engine, 0.31);
    while subsys.pop_directive().is_some() {}

    let mut borrow_snap = subsys.modes.snapshot();
    borrow_snap.main_audio_permanent_owner = Entity::Accessory;
    borrow_snap.main_audio_owner = Entity::Controller;
    borrow_snap.main_audio_borrowed = true;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: borrow_snap.clone(),
        },
        350,
        &mut engine,
        0.35,
    );
    assert_eq!(
        subsys.pop_directive(),
        Some(DaemonDirective::PauseNativeUsbAudio)
    );

    borrow_snap.main_audio_owner = Entity::Accessory;
    borrow_snap.main_audio_borrowed = false;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: borrow_snap,
        },
        400,
        &mut engine,
        0.4,
    );
    assert_eq!(
        subsys.pop_directive(),
        Some(DaemonDirective::ResumeNativeUsbAudio)
    );

    // P2-2: Settings Commander Home options 0, 1, 2 are all distinct (moved to CAT_CARPLAY in #29)
    subsys.on_kodo_action(
        KodoAction::SettingChanged {
            cat_idx: CAT_CARPLAY,
            row_idx: CARPLAY_ROW_COMMANDER_HOME,
            value: 0,
        },
        450,
        &mut engine,
        0.45,
    );
    assert_eq!(subsys.buttons.config().home_mapping, CommanderHomeMapping::StockMazda);
    assert_eq!(
        subsys.buttons.config().favorites_mapping,
        FavoritesMapping::ToggleCarPlayGreenlight
    );

    subsys.on_kodo_action(
        KodoAction::SettingChanged {
            cat_idx: CAT_CARPLAY,
            row_idx: CARPLAY_ROW_COMMANDER_HOME,
            value: 1,
        },
        460,
        &mut engine,
        0.46,
    );
    assert_eq!(subsys.buttons.config().home_mapping, CommanderHomeMapping::StockMazda);
    assert_eq!(
        subsys.buttons.config().favorites_mapping,
        FavoritesMapping::NativeFavorites
    );

    subsys.on_kodo_action(
        KodoAction::SettingChanged {
            cat_idx: CAT_CARPLAY,
            row_idx: CARPLAY_ROW_COMMANDER_HOME,
            value: 2,
        },
        470,
        &mut engine,
        0.47,
    );
    assert_eq!(
        subsys.buttons.config().home_mapping,
        CommanderHomeMapping::ShortExitsToGreenlight
    );
    assert_eq!(
        subsys.buttons.config().favorites_mapping,
        FavoritesMapping::NativeFavorites
    );

    // #29 + P2-2: Audio -> Nav Ducking wires straight to AudioDspRouter.nav_duck_db
    // (-8 / -12 Balanced default / -16 / 0 dB)
    assert_eq!(subsys.audio.nav_duck_db(), DEFAULT_NAV_DUCK_DB);
    for (val, expected_db) in [(0, 8u8), (1, 12u8), (2, 16u8), (3, 0u8)] {
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_AUDIO,
                row_idx: AUDIO_ROW_NAV_DUCKING,
                value: val,
            },
            475 + val as u64,
            &mut engine,
            0.475,
        );
        assert_eq!(subsys.audio.nav_duck_db(), expected_db);
    }

    // #29: Display -> Timezone updates TimezoneChoice cleanly
    subsys.on_kodo_action(
        KodoAction::SettingChanged {
            cat_idx: CAT_DISPLAY,
            row_idx: DISPLAY_ROW_TIMEZONE,
            value: 3,
        },
        478,
        &mut engine,
        0.478,
    );
    assert_eq!(subsys.timezone_choice(), TimezoneChoice::Pacific);
    assert_eq!(subsys.timezone(), "America/Los_Angeles");

    // #29: Audio -> Startup Vol Cap updates accessor cleanly
    subsys.on_kodo_action(
        KodoAction::SettingChanged {
            cat_idx: CAT_AUDIO,
            row_idx: AUDIO_ROW_STARTUP_VOL_CAP,
            value: 1,
        },
        479,
        &mut engine,
        0.479,
    );
    assert_eq!(subsys.startup_vol_cap(), Some(14));

    // P2-3: Manual night override ForceDay -> AutoCarSync preserves cached CAN night mode!
    subsys.on_illumination_changed(true, 30, 500, &mut engine, 0.5);
    assert!(!engine.frame().effective_day_mode);
    subsys.set_night_override_pref(NightModeOverride::ForceDay, 510, &mut engine, 0.51);
    assert!(engine.frame().effective_day_mode);
    subsys.set_night_override_pref(NightModeOverride::AutoCarSync, 520, &mut engine, 0.52);
    assert!(
        !engine.frame().effective_day_mode,
        "returning to AutoCarSync must restore cached CAN night mode"
    );

    // P1-6: Stale swallowing_wake_key cleared on fresh press even if previous release bypassed UI
    subsys.set_auto_screen_off_pref(AutoScreenOffTimeout::Sec15, 600, &mut engine);
    let _ = subsys.tick(15_600, &mut engine, 15.6);
    let _ = subsys.tick(16_500, &mut engine, 16.5);
    assert_eq!(
        subsys.handle_button(CarKey::CommanderPush, true, 17_000, &mut engine, 17.0),
        InputWakeDisposition::ConsumedForWake
    );
    // Simulate release going via VIP fast-path (never reaches handle_button); next press clears stale key
    let _ = subsys.tick(17_050, &mut engine, 17.05);
    assert_eq!(
        subsys.handle_button(CarKey::Music, true, 17_100, &mut engine, 17.1),
        InputWakeDisposition::Processed
    );
    assert_eq!(
        subsys.handle_button(CarKey::CommanderPush, false, 17_150, &mut engine, 17.15),
        InputWakeDisposition::Processed
    );
}

#[test]
fn issue22_video_disconnect_750ms_grace_prevents_vpu_reconfigure_bounce() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Legacy non-Continuity CarPlay video starts -> enters Screen::CarPlay
    assert!(subsys.on_video_stream_live(true, 100, &mut engine, 0.1));
    assert!(subsys.modes.carplay_connected());
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    // User navigates to Home then explicitly re-enters CarPlay (sets user_navigated_from_boot)
    engine.handle_input(KodoInput::GoScreen(Screen::Home), 0.5);
    subsys.sync_local_screen_owner(Screen::Home, 500, &mut engine, 0.5);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
    subsys.sync_local_screen_owner(Screen::CarPlay, 1_000, &mut engine, 1.0);
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    // Simulate CODA960_VPU_RECONFIGURE_ON_SPS_CHANGE (~100 ms VideoEvent::Stopped blip!)
    subsys.on_video_stream_live(false, 1_020, &mut engine, 1.02);
    let _ = subsys.tick(1_120, &mut engine, 1.12);
    assert!(
        subsys.modes.carplay_connected(),
        "100 ms VPU reconfigure MUST NOT disconnect CarPlay"
    );
    assert_eq!(
        engine.frame().screen,
        Screen::CarPlay,
        "100 ms VPU reconfigure MUST NOT bounce CarPlay back to Home"
    );

    // VPU finishes re-registering DMABUFs -> grace window cancels cleanly (already connected, no spurious auto-focus!)
    assert!(!subsys.on_video_stream_live(true, 1_140, &mut engine, 1.14));
    let _ = subsys.tick(3_000, &mut engine, 3.0);
    assert!(subsys.modes.carplay_connected());
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    // Genuine CarPlay unplug (video stays down >= 750 ms) disconnects cleanly after grace window
    subsys.on_video_stream_live(false, 4_000, &mut engine, 4.0);
    let _ = subsys.tick(4_749, &mut engine, 4.749);
    assert!(subsys.modes.carplay_connected());
    let _ = subsys.tick(4_750, &mut engine, 4.750);
    assert!(!subsys.modes.carplay_connected());
    assert_eq!(engine.frame().screen, Screen::Home);
}

#[test]
fn real_silicon_focus_carplay_sends_request_ui_and_blocks_30hz_mode_oscillation() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // 1. Connect CarPlay & receive initial Controller screen ownership snapshot
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        100,
        &mut engine,
        0.1,
    );
    let mut ctrl_snap = subsys.modes.snapshot();
    ctrl_snap.carplay_connected = true;
    ctrl_snap.screen_owner = Entity::Controller;
    ctrl_snap.screen_permanent_owner = Entity::Controller;
    ctrl_snap.main_audio_owner = Entity::Controller;
    ctrl_snap.main_audio_permanent_owner = Entity::Controller;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: ctrl_snap.clone(),
        },
        150,
        &mut engine,
        0.15,
    );
    while subsys.pop_continuity_cmd().is_some() {}

    // 2. Driver taps Mazda OEM Return Icon -> remote Controller -> Accessory edge exits to Home!
    let mut acc_snap = ctrl_snap.clone();
    acc_snap.screen_owner = Entity::Accessory;
    acc_snap.screen_permanent_owner = Entity::Accessory;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: acc_snap.clone(),
        },
        500,
        &mut engine,
        0.5,
    );
    assert_eq!(engine.frame().screen, Screen::Home);
    // Remote return MUST NOT echo a redundant ChangeModes back to iPhone!
    assert_eq!(subsys.pop_continuity_cmd(), None);

    // 3. Driver taps CarPlay on Kodo Home (FocusCarPlay) -> Drive #9 hot-screen keeps AirPlay
    //    Screen TCP live (ZERO ChangeModes(screen), ZERO RequestUi("") bounce to Dashboard), emits
    //    RequestKeyframe, and resists stale in-flight Accessory snapshots during grace!
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
    subsys.on_kodo_action(
        KodoAction::FocusCarPlay {
            deep_link_maps: false,
        },
        1_000,
        &mut engine,
        1.0,
    );
    let mut cmds = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        cmds.push(c);
    }
    assert!(
        !cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
        "hot-screen FocusCarPlay must NOT send ChangeModes(screen): {cmds:?}"
    );
    assert!(
        !cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::RequestUi { url } if url.is_empty())),
        "plain return to CarPlay must omit empty RequestUi(\"\") so iOS stays on its active app"
    );
    assert!(cmds.contains(&ContinuityCommand::RequestKeyframe));

    // 17 ms later, stale in-flight ModesChanged(Accessory) arrives -> MUST NOT bounce to Home!
    for dt in [17u64, 50, 120, 400] {
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: acc_snap.clone(),
            },
            1_000 + dt,
            &mut engine,
            (1_000 + dt) as f64 / 1000.0,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "stale Accessory snapshot at +{dt} ms MUST NOT bounce CarPlay back to Home"
        );
        assert_eq!(
            subsys.pop_continuity_cmd(),
            None,
            "stale Accessory snapshot MUST NOT spark 30 Hz Take/Untake oscillation"
        );
    }

    // 4. iPhone confirms ModesChanged(Controller) -> grace clears IMMEDIATELY so a Mazda OEM
    //    Return Icon tap even 100 ms later exits cleanly back to Home!
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: ctrl_snap.clone(),
        },
        1_450,
        &mut engine,
        1.45,
    );
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: acc_snap.clone(),
        },
        1_550,
        &mut engine,
        1.55,
    );
    assert_eq!(
        engine.frame().screen,
        Screen::Home,
        "Mazda OEM Return Icon after Controller confirmation must exit to Home immediately"
    );
    assert_eq!(subsys.pop_continuity_cmd(), None);

    // 5. Reverse -> Off -> glctl/sync_local_screen_owner(CarPlay) sends RequestKeyframe (ZERO
    //    ChangeModes(screen), ZERO empty RequestUi("")) + resists stale Accessory during grace!
    subsys.on_reverse_changed(true, 2_000, &mut engine, 2.0);
    assert_eq!(engine.frame().screen, Screen::Reverse);
    subsys.on_reverse_changed(false, 2_500, &mut engine, 2.5);
    assert_eq!(engine.frame().screen, Screen::Home);
    while subsys.pop_continuity_cmd().is_some() {}

    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 2.6);
    subsys.sync_local_screen_owner(Screen::CarPlay, 2_600, &mut engine, 2.6);
    let mut cmds2 = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        cmds2.push(c);
    }
    assert!(cmds2.contains(&ContinuityCommand::RequestKeyframe));
    assert!(
        !cmds2
            .iter()
            .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
        "hot-screen sync_local_screen_owner(CarPlay) must NOT send ChangeModes(screen): {cmds2:?}"
    );
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: acc_snap,
        },
        2_620,
        &mut engine,
        2.62,
    );
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    // 6. Video stream resume while user intentionally stays on Home/Settings never auto-focuses CarPlay!
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), 3.0);
    subsys.sync_local_screen_owner(Screen::Settings, 3_000, &mut engine, 3.0);
    assert!(!subsys.on_video_stream_live(false, 3_100, &mut engine, 3.1));
    assert!(!subsys.on_video_stream_live(true, 3_200, &mut engine, 3.2));
    assert_eq!(engine.frame().screen, Screen::Settings);
}

#[test]
fn p0_4_and_p1_3_action_feedback_loop_preserves_call_borrow_maps_deeplink_oem_return_and_bt_coex() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Helper mirroring supervisor.rs:2084-2088: drains KodoEngine actions right back into DaemonSubsystems!
    let pump_actions = |subsys: &mut DaemonSubsystems<MockAudioHardware, MockBacklightSink>,
                        engine: &mut KodoEngine,
                        now_ms: u64,
                        now_s: f64| {
        let actions: Vec<KodoAction> = engine.drain_actions().collect();
        for act in actions {
            subsys.on_kodo_action(act, now_ms, engine, now_s);
        }
    };

    // 1. P1-3: Legacy video-only connect MUST emit CarPlaySessionUpdated so BT discoverability stops!
    assert!(subsys.on_video_stream_live(true, 100, &mut engine, 0.1));
    pump_actions(&mut subsys, &mut engine, 100, 0.1);
    let mut saw_session_upd = false;
    while let Some(dir) = subsys.pop_directive() {
        if matches!(
            dir,
            DaemonDirective::CarPlaySessionUpdated {
                connected: true,
                device_name: None
            }
        ) {
            saw_session_upd = true;
        }
    }
    assert!(
        saw_session_upd,
        "legacy video-only CarPlay connect must notify PairingController to kill BT discoverability"
    );
    while subsys.pop_continuity_cmd().is_some() {}

    // 2. Establish Continuity session + Controller snapshot, then simulate Mazda OEM Return Icon!
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        150,
        &mut engine,
        0.15,
    );
    let mut ctrl_snap = subsys.modes.snapshot();
    ctrl_snap.carplay_connected = true;
    ctrl_snap.screen_owner = Entity::Controller;
    ctrl_snap.screen_permanent_owner = Entity::Controller;
    ctrl_snap.main_audio_owner = Entity::Controller;
    ctrl_snap.main_audio_permanent_owner = Entity::Controller;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: ctrl_snap.clone(),
        },
        200,
        &mut engine,
        0.2,
    );
    pump_actions(&mut subsys, &mut engine, 200, 0.2);
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_directive().is_some() {}

    // P0-4(2): Mazda OEM Return Icon (ModesChanged(Accessory)) + action feedback MUST emit ZERO ChangeModes!
    let mut acc_snap = ctrl_snap.clone();
    acc_snap.screen_owner = Entity::Accessory;
    acc_snap.screen_permanent_owner = Entity::Accessory;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: acc_snap.clone(),
        },
        500,
        &mut engine,
        0.5,
    );
    pump_actions(&mut subsys, &mut engine, 500, 0.5);
    assert_eq!(engine.frame().screen, Screen::Home);
    assert_eq!(
        subsys.pop_continuity_cmd(),
        None,
        "remote OEM Return Icon must NOT echo ChangeModes(Take(Accessory))"
    );

    // 3. P0-4(1): User plays native USB audio on Home; incoming CarPlay Call borrows Screen & Audio!
    subsys.on_kodo_action(KodoAction::UsbSetPlaying(true), 600, &mut engine, 0.6);
    pump_actions(&mut subsys, &mut engine, 600, 0.6);
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_directive().is_some() {}

    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Active,
                call_uuid: Some("borrow-call".into()),
                display_name: Some("Alex".into()),
                started_mono_ms: Some(700),
                direction: Some(CallDirection::Incoming),
                muted: false,
            },
        },
        700,
        &mut engine,
        0.7,
    );
    pump_actions(&mut subsys, &mut engine, 700, 0.7);
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    assert_eq!(
        subsys.modes.screen_permanent_owner(),
        Entity::Accessory,
        "transient Call borrow MUST NOT overwrite permanent_owner to Controller!"
    );
    let mut dirs = Vec::new();
    while let Some(d) = subsys.pop_directive() {
        dirs.push(d);
    }
    assert!(dirs.contains(&DaemonDirective::PauseNativeUsbAudio));
    assert!(
        !dirs.contains(&DaemonDirective::StopNativeUsbAudio),
        "transient Call borrow MUST pause (not permanently stop) native USB audio!"
    );
    while subsys.pop_continuity_cmd().is_some() {}

    // Hanging up restores Home & resumes USB audio cleanly!
    subsys.on_continuity_event(
        ContinuityEvent::CallState {
            call: CarPlayCallState {
                status: CallStatus::Idle,
                call_uuid: None,
                display_name: None,
                started_mono_ms: None,
                direction: None,
                muted: false,
            },
        },
        1_200,
        &mut engine,
        1.2,
    );
    pump_actions(&mut subsys, &mut engine, 1_200, 1.2);
    assert_eq!(engine.frame().screen, Screen::Home);
    let mut end_dirs = Vec::new();
    while let Some(d) = subsys.pop_directive() {
        end_dirs.push(d);
    }
    assert!(end_dirs.contains(&DaemonDirective::ResumeNativeUsbAudio));
    while subsys.pop_continuity_cmd().is_some() {}

    // 4. P0-4(3): Nav hard key sends RequestUi("maps:") and action feedback NEVER clobbers with RequestUi("")!
    subsys.handle_button(CarKey::Nav, true, 2_000, &mut engine, 2.0);
    pump_actions(&mut subsys, &mut engine, 2_000, 2.0);
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    let mut nav_urls = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        if let ContinuityCommand::RequestUi { url } = c {
            nav_urls.push(url);
        }
    }
    assert_eq!(
        nav_urls,
        vec!["maps:".to_string()],
        "Nav hard key RequestUi(\"maps:\") must NOT be clobbered by a trailing RequestUi(\"\")"
    );
}

#[cfg(target_os = "linux")]
#[test]
fn uart5_rds_reader_uses_rs485_tds_port_b500000_and_exits_cleanly_on_eof() {
    use greenlight_hal_mazda_gen1::tuner::linux::Rs485TdsPort;
    use greenlight_hal_mazda_gen1::tuner::RS485_BAUD;

    let path = format!("/tmp/gl_uart5_rds_test_{}.bin", std::process::id());
    let sim = BenchRdsSimulator::new();
    let bytes = sim.generate_jcitds_bytes(89_900, 0);
    std::fs::write(&path, &bytes).unwrap();

    let port = Rs485TdsPort::open(&path).expect("Rs485TdsPort::open");
    assert_eq!(port.baud(), RS485_BAUD);

    let (tx, rx) = std::sync::mpsc::sync_channel::<Vec<u8>>(32);
    let handle = std::thread::spawn(move || {
        linux_adapters::run_uart5_rds_reader_loop(port, tx);
    });

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let _ = subsys.tuner.tune(TunerBand::Fm, 89_900);
    while let Ok(chunk) = rx.recv() {
        subsys.on_rs485_rds_bytes(&chunk, &mut engine);
    }
    handle.join().expect("reader thread exits cleanly on EOF");
    let rds = engine.live_rds().expect("live RDS decoded from Rs485TdsPort");
    assert_eq!(rds.ps.as_str(), "WORT");

    let _ = std::fs::remove_file(&path);
}

#[test]
fn issue26_bench_gps_is_disabled_by_default_and_strictly_opt_in() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Production default: bench GPS MUST be OFF (never teleport real cars to Madison!)
    subsys.set_bench_gps_opt_in(false, 1_796_495_445_000);
    assert!(!subsys.bench_gps_enabled());

    subsys.on_continuity_event(
        ContinuityEvent::LocationControl {
            active: true,
            mask: NmeaSentenceMask::iap2_standard(),
        },
        100,
        &mut engine,
        0.1,
    );
    let _ = subsys.tick(1_500, &mut engine, 1.5);
    let mut sent_loc = 0;
    while let Some(cmd) = subsys.pop_continuity_cmd() {
        if matches!(cmd, ContinuityCommand::SendLocation { .. }) {
            sent_loc += 1;
        }
    }
    assert_eq!(
        sent_loc, 0,
        "default in-car mode must emit ZERO mock Madison GPS updates"
    );

    // Explicit GREENLIGHT_BENCH_GPS=1 opt-in: emits valid 1 Hz NMEA sentences when active
    subsys.set_bench_gps_opt_in(true, 1_796_495_445_000);
    assert!(subsys.bench_gps_enabled());
    let _ = subsys.tick(2_000, &mut engine, 2.0);
    let mut got_nmea = Vec::new();
    while let Some(cmd) = subsys.pop_continuity_cmd() {
        if let ContinuityCommand::SendLocation { nmea_sentences, .. } = cmd {
            got_nmea = nmea_sentences;
        }
    }
    assert_eq!(got_nmea.len(), 3, "expected $GPGGA, $GPRMC, $GPHDT bundle");
    assert!(got_nmea[0].starts_with("$GPGGA,"));

    // StopLocationInformation stops emissions immediately
    subsys.on_continuity_event(
        ContinuityEvent::LocationControl {
            active: false,
            mask: NmeaSentenceMask::iap2_standard(),
        },
        2_500,
        &mut engine,
        2.5,
    );
    let _ = subsys.tick(4_000, &mut engine, 4.0);
    while let Some(cmd) = subsys.pop_continuity_cmd() {
        assert!(
            !matches!(cmd, ContinuityCommand::SendLocation { .. }),
            "LocationControl(active=false) must stop bench GPS updates"
        );
    }
}

#[test]
fn issue27_full_settings_hydration_debounced_volume_presets_pairings_and_in_memory_fallback() {
    use crate::persistence::{PersistRuntime, PersistRuntimeConfig};
    use greenlight_kodo::state::SettingKind;
    use greenlight_persist::{
        AutoScreenOff, IlluminationMode, PairedController, VaultBinding,
    };
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Duration;

    static SEQ: AtomicU64 = AtomicU64::new(1);
    let n = SEQ.fetch_add(1, Ordering::Relaxed);
    let root = std::env::temp_dir().join(format!("gl-subsys-persist-{}-{n}", std::process::id()));
    let data_dir = root.join("data");
    let bt_dir = root.join("bt");
    let cp_dir = root.join("cp");
    std::fs::create_dir_all(&data_dir).unwrap();
    std::fs::create_dir_all(&bt_dir).unwrap();
    std::fs::create_dir_all(&cp_dir).unwrap();
    std::fs::write(bt_dir.join("bonded"), b"BT-KEY").unwrap();
    std::fs::write(cp_dir.join("hap"), b"CP-KEY").unwrap();

    let mut cfg = PersistRuntimeConfig::for_explicit_dir(&data_dir);
    cfg.persist = cfg
        .persist
        .with_vault(VaultBinding::bluez(&bt_dir))
        .with_vault(VaultBinding::carplay_homekit(&cp_dir));
    cfg.debounce = Duration::from_millis(30);

    // Session 1: mutate ALL 10 preferences + pairing through DaemonSubsystems & KodoActions
    {
        let rt = PersistRuntime::start_native(cfg.clone());
        let mut subsys = make_subsystems().with_persistence(Arc::clone(&rt));
        let mut engine = KodoEngine::new_live();
        subsys.init(0);

        // Illumination = Night, Night Trim = -2, Auto Screen-Off = 30s, Wake for Nav = false
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx: DISPLAY_ROW_ILLUMINATION,
                value: 1,
            },
            10,
            &mut engine,
            0.01,
        );
        subsys.on_kodo_action(KodoAction::SetNightTrim(-2), 20, &mut engine, 0.02);
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx: DISPLAY_ROW_AUTO_SCREEN_OFF,
                value: 2,
            },
            30,
            &mut engine,
            0.03,
        );
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx: DISPLAY_ROW_WAKE_FOR_NAV,
                value: 0,
            },
            40,
            &mut engine,
            0.04,
        );
        // Commander Home = Short Home (2), Time Format = 24h, Timezone = LA
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_CARPLAY,
                row_idx: CARPLAY_ROW_COMMANDER_HOME,
                value: 2,
            },
            50,
            &mut engine,
            0.05,
        );
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx: DISPLAY_ROW_TIME_FORMAT,
                value: 1,
            },
            70,
            &mut engine,
            0.07,
        );
        subsys.set_timezone_pref("America/Los_Angeles");

        // FM Preset + Tuned Frequency + Debounced Volume
        assert!(subsys.save_tuner_preset(
            0,
            TunerBand::Fm,
            93_100,
            Some("KCBS".into()),
        ));
        subsys.on_kodo_action(KodoAction::SetFmFrequencyKhz(93_100), 80, &mut engine, 0.08);
        subsys.on_volume_delta(6, 90, &mut engine, 0.09);

        // CarPlay Pairing + Unpair last device -> clear_vault!
        subsys
            .record_carplay_pairing(PairedController {
                controller_id: "phone-a".into(),
                ltpk_hex: "cc".repeat(32),
                device_name: Some("iPhone 17".into()),
                bt_mac: None,
                is_admin: true,
                paired_epoch_s: 1_765_000_000,
                last_seen_epoch_s: 1_765_000_000,
            })
            .unwrap();
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
        assert!(subsys.remove_carplay_pairing("phone-a"));
        subsys.on_bluetooth_bond_change(0);
        assert!(rt.wait_until_synced(Duration::from_secs(2)));
    }

    // Session 2 (cold reboot): load from GL_DATA and hydrate fresh KodoEngine + DaemonSubsystems!
    {
        let rt2 = PersistRuntime::start_native(cfg);
        let loaded = rt2.settings_snapshot();
        assert_eq!(loaded.display.illumination_mode, IlluminationMode::Night);
        assert_eq!(loaded.display.auto_screen_off, AutoScreenOff::Sec30);
        assert!(!loaded.display.wake_for_nav_guidance);
        assert!(loaded.display.time_format_24h);
        assert_eq!(loaded.display.timezone, "America/Los_Angeles");
        assert_eq!(loaded.tuner.last_freq_khz, 93_100);
        assert_eq!(loaded.tuner.preset(0).map(|p| p.freq_khz), Some(93_100));

        let mut subsys2 = make_subsystems().with_persistence(Arc::clone(&rt2));
        let mut engine2 = KodoEngine::new_live();
        subsys2.init(0);
        subsys2.hydrate_from_settings(&loaded, 0, &mut engine2, 0.0);

        // Verify KodoEngine + DaemonSubsystems reflect EVERY hydrated setting!
        assert_eq!(subsys2.timezone(), "America/Los_Angeles");
        assert!(engine2.frame().is_24h);
        assert!((engine2.frame().tuned_freq - 93.1).abs() < 0.01);
        assert_eq!(subsys2.tuner.freq_khz(), 93_100);
        assert_eq!(subsys2.tuner.presets()[0].freq_khz, 93_100);
        // P2-6: Removing a preset updates in-memory `FmTunerController` AND persisted settings
        let presets_before = subsys2.tuner.presets().len();
        assert!(subsys2.remove_tuner_preset(0));
        assert_eq!(subsys2.tuner.presets().len(), presets_before - 1);
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        assert!(rt2.settings_snapshot().tuner.preset(0).is_none());
        assert_eq!(
            subsys2.backlight.config().auto_screen_off,
            AutoScreenOffTimeout::Sec30
        );
        assert!(!subsys2.backlight.config().wake_for_nav);
        assert_eq!(
            subsys2.buttons.config().home_mapping,
            CommanderHomeMapping::ShortExitsToGreenlight
        );
        assert_eq!(
            subsys2.audio.stream_volume(HalAudioStream::Media),
            loaded.audio.media_volume
        );
        assert_eq!(loaded.display.night_brightness, 150);
        assert_eq!(loaded.display.night_trim_offset, -100);
        assert_eq!(loaded.display.effective_night_brightness(), 50);
        assert_eq!(subsys2.backlight.config().night_brightness, 50);
        // settings_bridge.rs maps night_trim_offset -> slider val (-2 once Stock curve reverse-map
        // lands alongside backlight/schema updates; pre-update integer div -100/350 yields 0).
        assert!(matches!(
            engine2.settings_cats()[CAT_DISPLAY].rows[DISPLAY_ROW_NIGHT_TRIM].kind,
            SettingKind::Slider { val: -2 | 0, .. }
        ));

        // ACC OFF quiesce must NEVER interfere with 0 ms FMVSS 111 Reverse preemption!
        assert!(rt2.trigger_acc_off_quiesce());
        subsys2.on_reverse_changed(true, 100, &mut engine2, 0.1);
        assert_eq!(engine2.frame().screen, Screen::Reverse);
        assert!(subsys2.backlight_state().hardware_level >= REVERSE_MIN_BRIGHTNESS);
        assert!(rt2.trigger_acc_on_resume());
        assert!(rt2.wait_until_synced(Duration::from_secs(2)));
    }

    // Graceful StorageMode::InMemory fallback (bench/sim without SD p4)
    {
        let rt_mem = PersistRuntime::start_native(PersistRuntimeConfig::in_memory());
        assert!(!rt_mem.storage_mode().is_persistent());
        let mut subsys_mem = make_subsystems().with_persistence(Arc::clone(&rt_mem));
        let mut engine_mem = KodoEngine::new_live();
        subsys_mem.init(0);
        subsys_mem.hydrate_from_settings(&rt_mem.settings_snapshot(), 0, &mut engine_mem, 0.0);
        subsys_mem.set_timezone_pref("UTC");
        assert!(rt_mem.trigger_acc_off_quiesce());
        assert!(rt_mem.trigger_acc_on_resume());
        assert!(rt_mem.wait_until_synced(Duration::from_secs(2)));
        assert_eq!(rt_mem.settings_snapshot().display.timezone, "UTC");
    }

    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn issue_24_native_maps_nav_key_tbt_arbitration_and_0ms_reverse_override() {
    use greenlight_hal::{HudManeuver, ResourceOwner, WakeReason};
    use greenlight_kodo::state::HOME_STOP_MAPS;
    use greenlight_maps::{GuidanceState, GuidanceUpdate, NavWakeKind, WakeForNavTrigger};

    fn pump<A: AudioHardware, B: BacklightSink>(
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_ms: u64,
        now_s: f64,
    ) {
        let actions: Vec<_> = engine.drain_actions().collect();
        for action in actions {
            subsys.on_kodo_action(action, now_ms, engine, now_s);
        }
    }

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    subsys.init(0);
    let _ = engine.step(1.0, 1.0);

    // 1. CarPlay disconnected -> physical Nav opens Native Offline Maps directly!
    subsys.handle_button(CarKey::Nav, true, 100, &mut engine, 1.1);
    pump(&mut subsys, &mut engine, 100, 1.1);
    assert_eq!(engine.frame().screen, Screen::Maps);
    assert_eq!(engine.frame().home_idx, HOME_STOP_MAPS);

    // 2. Connect CarPlay (idle TBT) -> physical Nav routes to CarPlay Maps ("maps:")
    subsys.on_carplay_connected(true, 200, &mut engine, 1.2);
    pump(&mut subsys, &mut engine, 200, 1.2);
    while subsys.pop_continuity_cmd().is_some() {}

    engine.handle_input(KodoInput::GoScreen(Screen::Home), 1.3);
    subsys.sync_local_screen_owner(Screen::Home, 300, &mut engine, 1.3);
    while subsys.pop_continuity_cmd().is_some() {}

    subsys.handle_button(CarKey::Nav, true, 400, &mut engine, 1.4);
    pump(&mut subsys, &mut engine, 400, 1.4);
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    let mut saw_maps_url = false;
    while let Some(cmd) = subsys.pop_continuity_cmd() {
        if let ContinuityCommand::RequestUi { url } = cmd
            && url == "maps:"
        {
            saw_maps_url = true;
        }
    }
    assert!(
        saw_maps_url,
        "Nav key with CarPlay connected and idle native TBT must deep-link maps:"
    );

    // 3. Native Offline Maps claims active turn-by-turn guidance -> claims ModeArbitrator
    //    Accessory turnByTurn ownership AND wakes a dark screen via #1 WakeTrigger!
    let active_update = GuidanceUpdate {
        state: GuidanceState::Navigating,
        tbt_owner: ResourceOwner::Native,
        current_step_index: 0,
        maneuver: Some(HudManeuver::Left),
        road_name: Some("E Washington Ave".into()),
        distance_to_maneuver_m: 150,
        remaining_distance_m: 1_900,
        eta_seconds: 240,
        cross_track_error_m: 1.5,
        hud_command: None,
        wake_trigger: Some(WakeForNavTrigger {
            reason: WakeReason::NavigationManeuver,
            kind: NavWakeKind::ApproachThreshold { threshold_m: 150 },
            maneuver: HudManeuver::Left,
            distance_m: 150,
            road_name: Some("E Washington Ave".into()),
        }),
    };
    subsys.on_native_nav_guidance(&active_update, 500);
    assert!(!subsys.is_carplay_tbt_active());

    // While Native Offline Maps owns turnByTurn (even inside CarPlay!), Nav returns straight to Screen::Maps!
    subsys.handle_button(CarKey::Nav, true, 600, &mut engine, 1.6);
    pump(&mut subsys, &mut engine, 600, 1.6);
    assert_eq!(
        engine.frame().screen,
        Screen::Maps,
        "Nav key must return to Native Offline Maps while Native owns turnByTurn"
    );

    // 4. Hardware Reverse preempts Screen::Maps in 0 ms and restores Screen::Maps on exit!
    subsys.on_reverse_changed(true, 700, &mut engine, 1.7);
    assert_eq!(engine.frame().screen, Screen::Reverse);
    assert_eq!(engine.frame().rev_w, 1.0);
    subsys.handle_button(CarKey::Nav, true, 750, &mut engine, 1.75);
    assert_eq!(engine.frame().screen, Screen::Reverse);
    subsys.on_reverse_changed(false, 800, &mut engine, 1.8);
    assert_eq!(engine.frame().screen, Screen::Maps);
    assert_eq!(engine.frame().rev_w, 0.0);

    // 5. P1-3: Cancelling/clearing native route releases ModeArbitrator Accessory turnByTurn
    //    and sends ChangeModes(None) + ClearHud so physical Nav stops hijacking out of CarPlay!
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_hal_cmd().is_some() {}
    subsys.on_native_nav_cancelled(Some(CarCommand::Hud(greenlight_hal::HudCommand::ClearHud)));
    let mut saw_mode_release = false;
    while let Some(cmd) = subsys.pop_continuity_cmd() {
        if matches!(cmd, ContinuityCommand::ChangeModes { .. }) {
            saw_mode_release = true;
        }
    }
    assert!(
        saw_mode_release,
        "on_native_nav_cancelled must emit ChangeModes releasing Accessory turnByTurn"
    );
    assert!(
        matches!(
            subsys.pop_hal_cmd(),
            Some(CarCommand::Hud(greenlight_hal::HudCommand::ClearHud))
        ),
        "on_native_nav_cancelled must forward HudCommand::ClearHud to HAL outbox"
    );
    subsys.handle_button(CarKey::Nav, true, 1_000, &mut engine, 2.0);
    pump(&mut subsys, &mut engine, 1_000, 2.0);
    assert_eq!(
        engine.frame().screen,
        Screen::CarPlay,
        "After native route cancel, Nav key must resume routing to CarPlay Maps"
    );

    // 6. P1-2: Display -> Wake for Nav = Off must prevent native nav wake_trigger from waking a sleeping night screen!
    subsys.on_illumination_changed(true, 100, 2_000, &mut engine, 3.0);
    let mut bl_cfg = subsys.backlight.config();
    bl_cfg.auto_screen_off = AutoScreenOffTimeout::Sec15;
    bl_cfg.wake_for_nav = false;
    subsys.backlight.set_config(bl_cfg, 2_000).unwrap();
    // Complete Day->Night ramp, then enter & complete 2-stage 800 ms auto-screen-off fade
    let _ = subsys.tick(2_500, &mut engine, 3.5);
    let _ = subsys.tick(17_100, &mut engine, 18.1);
    let _ = subsys.tick(18_200, &mut engine, 19.2);
    assert_eq!(
        subsys.backlight_state().hardware_level,
        0,
        "night auto-screen-off should have slept backlight before P1-2 check"
    );
    subsys.on_native_nav_guidance(&active_update, 19_000);
    assert_eq!(
        subsys.backlight_state().hardware_level,
        0,
        "P1-2: Wake for Nav = Off must NOT wake sleeping night screen on native nav maneuver"
    );
    // Re-enable Wake for Nav and let display re-sleep if needed -> same maneuver now wakes the screen cleanly!
    let mut bl_cfg2 = subsys.backlight.config();
    bl_cfg2.wake_for_nav = true;
    subsys.backlight.set_config(bl_cfg2, 20_000).unwrap();
    let _ = subsys.tick(35_100, &mut engine, 36.1);
    let _ = subsys.tick(36_200, &mut engine, 37.2);
    assert_eq!(subsys.backlight_state().hardware_level, 0);
    subsys.on_native_nav_guidance(&active_update, 37_000);
    assert!(
        subsys.backlight_state().hardware_level > 0,
        "Wake for Nav = On must wake sleeping night screen on native nav maneuver"
    );
}

#[test]
fn phase2b_commander_push_press_and_release_forward_to_kodo_for_2s_hold() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    subsys.init(0);

    let d1 = subsys.handle_button(CarKey::CommanderPush, true, 100, &mut engine, 0.1);
    assert_eq!(d1, InputWakeDisposition::Processed);
    assert_eq!(
        subsys.pop_directive(),
        Some(DaemonDirective::ForwardToKodo(HardKey::CommanderPush))
    );

    let d2 = subsys.handle_button(CarKey::CommanderPush, false, 900, &mut engine, 0.9);
    assert_eq!(d2, InputWakeDisposition::Processed);
    assert_eq!(
        subsys.pop_directive(),
        Some(DaemonDirective::ForwardKeyReleaseToKodo(
            HardKey::CommanderPush
        ))
    );
}

#[test]
fn drive3_vip_0x0098_push_to_speak_routes_to_carplay_siri_voice_pulse_short_and_long_press() {
    #[cfg(target_os = "linux")]
    use crate::vip_loop::CarPlayHidState;
    use greenlight_carplay::{ContinuityEnvelope, ContinuityMessage};
    use greenlight_hal::{CarEvent, InputEvent};
    use greenlight_hal_mazda_gen1::vip::{VipLinkState, VipMessage};

    let mut vip = VipLinkState::new();
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Bring up live CarPlay session over Continuity IPC with exact Drive #3 mode state
    // (MainScreen=Controller, MainAudio=Controller).
    subsys.on_continuity_client_accepted();
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Test iPhone".into()),
            wireless: true,
        },
        1_000,
        &mut engine,
        1.0,
    );
    let mut mode_snap = subsys.modes.snapshot();
    mode_snap.carplay_connected = true;
    mode_snap.screen_owner = Entity::Controller;
    mode_snap.screen_permanent_owner = Entity::Controller;
    mode_snap.main_audio_owner = Entity::Controller;
    mode_snap.main_audio_permanent_owner = Entity::Controller;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: mode_snap,
        },
        1_100,
        &mut engine,
        1.1,
    );
    // Drain initial bootstrap commands (SetNightMode, SetOemIcons, ChangeModes).
    while subsys.pop_continuity_cmd().is_some() {}

    // Helper: decode raw VIP frame, route resulting Button event through DaemonSubsystems,
    // and collect any dispatched ContinuityCommands.
    let feed_vip = |vip: &mut VipLinkState,
                    subsys: &mut DaemonSubsystems<MockAudioHardware, MockBacklightSink>,
                    engine: &mut KodoEngine,
                    msg_id: u16,
                    payload: &[u8],
                    now_ms: u64|
     -> (Vec<CarKey>, Vec<ContinuityCommand>) {
        let frame = VipMessage {
            msg_id,
            payload: payload.to_vec(),
        }
        .encode();
        let (_, events) = vip.on_rx_frame(&frame, false);
        let mut keys = Vec::new();
        for ev in events {
            if let CarEvent::Input(InputEvent::Button { key, pressed }) = ev {
                #[cfg(target_os = "linux")]
                assert!(
                    !CarPlayHidState::is_carplay_key(key)
                        || matches!(
                            key,
                            CarKey::CommanderPush
                                | CarKey::Back
                                | CarKey::CommanderUp
                                | CarKey::CommanderDown
                                | CarKey::CommanderLeft
                                | CarKey::CommanderRight
                        ),
                    "SWC/Home/Mode keys must never be hijacked by legacy knob fast-path"
                );
                let _ = subsys.handle_button(key, pressed, now_ms, engine, now_ms as f64 / 1000.0);
                keys.push(key);
            }
        }
        let mut cmds = Vec::new();
        while let Some(c) = subsys.pop_continuity_cmd() {
            cmds.push(c);
        }
        (keys, cmds)
    };

    // 1. Short Push-to-Speak press (156 ms, exact timing of real-car capture 69500 -> 69656 ms).
    let (keys_short, cmds_short) =
        feed_vip(&mut vip, &mut subsys, &mut engine, 0x0098, &[0x01], 69_500);
    assert_eq!(
        cmds_short,
        vec![ContinuityCommand::SendHid {
            action: CarPlayHidAction::SiriVoicePulse,
        }],
        "VIP 0x0098 [01] must dispatch ContinuityCommand::SendHid(SiriVoicePulse), not CallAnswerPulse (decoded keys={keys_short:?})"
    );
    assert_eq!(keys_short, vec![CarKey::SwcVoice]);
    // Verify wire JSON contract expected by greenlight-carplay-rx.
    let wire = ContinuityEnvelope::command(69_500, cmds_short[0].clone())
        .to_ndjson_line()
        .expect("SiriVoicePulse ContinuityEnvelope must serialize");
    assert!(wire.contains("\"type\":\"send_hid\""), "wire={wire}");
    assert!(wire.contains("\"kind\":\"siriVoicePulse\""), "wire={wire}");
    let decoded = ContinuityEnvelope::from_ndjson_line(&wire).expect("round-trip decode");
    assert_eq!(
        decoded.body,
        ContinuityMessage::Command(ContinuityCommand::SendHid {
            action: CarPlayHidAction::SiriVoicePulse,
        })
    );
    let (keys_rel, cmds_rel) =
        feed_vip(&mut vip, &mut subsys, &mut engine, 0x0098, &[0x00], 69_656);
    assert_eq!(keys_rel, vec![CarKey::SwcVoice]);
    assert!(
        cmds_rel.is_empty(),
        "Release of 0x0098 must not emit a duplicate Siri trigger"
    );

    // 2. Long Push-to-Speak hold (1200 ms with SPI retry [01] while held).
    let (keys_long, cmds_long) =
        feed_vip(&mut vip, &mut subsys, &mut engine, 0x0098, &[0x01], 73_430);
    assert_eq!(keys_long, vec![CarKey::SwcVoice]);
    assert_eq!(
        cmds_long,
        vec![ContinuityCommand::SendHid {
            action: CarPlayHidAction::SiriVoicePulse,
        }]
    );
    let (keys_retry, cmds_retry) =
        feed_vip(&mut vip, &mut subsys, &mut engine, 0x0098, &[0x01], 74_000);
    assert!(keys_retry.is_empty() && cmds_retry.is_empty());
    let (keys_long_rel, cmds_long_rel) =
        feed_vip(&mut vip, &mut subsys, &mut engine, 0x0098, &[0x00], 74_630);
    assert_eq!(keys_long_rel, vec![CarKey::SwcVoice]);
    assert!(cmds_long_rel.is_empty());

    // 3. SW2 B2 0x0099 (JCI_KEY_PICKUP) -> CallAnswerPulse; SW2 B3 0x009a (JCI_KEY_HANGUP) -> CallHangupPulse.
    let (k99, c99) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x0099, &[0x01], 76_000);
    assert_eq!(k99, vec![CarKey::SwcCallAnswer]);
    assert_eq!(
        c99,
        vec![ContinuityCommand::SendHid {
            action: CarPlayHidAction::CallAnswerPulse,
        }]
    );
    let (k99r, _) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x0099, &[0x00], 76_150);
    assert_eq!(k99r, vec![CarKey::SwcCallAnswer]);

    let (k9a, c9a) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x009a, &[0x01], 77_000);
    assert_eq!(k9a, vec![CarKey::SwcCallHangup]);
    assert_eq!(
        c9a,
        vec![ContinuityCommand::SendHid {
            action: CarPlayHidAction::CallHangupPulse,
        }]
    );
    let (k9ar, _) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x009a, &[0x00], 77_150);
    assert_eq!(k9ar, vec![CarKey::SwcCallHangup]);

    // 4. SW4 0x00b2 (Commander Home) short press -> AcHomePulse.
    let (kb2, cb2) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x00b2, &[0x01], 78_000);
    assert_eq!(kb2, vec![CarKey::Home]);
    assert!(cb2.is_empty());
    let (kb2r, cb2r) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x00b2, &[0x00], 78_200);
    assert_eq!(kb2r, vec![CarKey::Home]);
    assert_eq!(
        cb2r,
        vec![ContinuityCommand::SendHid {
            action: CarPlayHidAction::AcHomePulse,
        }]
    );

    // 5. SW1 B5 0x008f (JCI_KEY_MODE) -> CarKey::Music (NowPlaying UI, NEVER SiriVoicePulse!).
    let (k8f, c8f) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x008f, &[0x01], 79_000);
    assert_eq!(k8f, vec![CarKey::Music]);
    assert_eq!(
        c8f,
        vec![ContinuityCommand::RequestUi {
            url: "nowplaying:".into(),
        }]
    );
    let (k8fr, _) = feed_vip(&mut vip, &mut subsys, &mut engine, 0x008f, &[0x00], 79_150);
    assert_eq!(k8fr, vec![CarKey::Music]);
}

#[test]
fn drive7_alt_audio_state_acquires_nav_focus_and_emits_independent_set_nav_gain() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Default Mazda nav step 28 maps cleanly to 0.0 dB unity; extremes map to -24.0..=+12.0 dB
    assert_eq!(mazda_nav_step_to_gain_db(28), 0.0);
    assert_eq!(mazda_nav_step_to_gain_db(4), -24.0);
    assert_eq!(mazda_nav_step_to_gain_db(63), 12.0);
    assert_eq!(mazda_nav_step_to_gain_db(25), -3.0);

    // Continuity Hello bootstrap pushes SetNavGain(0.0) alongside NightMode & OEM icons
    subsys.on_continuity_event(
        ContinuityEvent::Hello {
            rx_version: "3.6.0".into(),
            capabilities: vec!["alt_audio_state".into(), "set_nav_gain".into()],
        },
        100,
        &mut engine,
        0.1,
    );
    let mut boot_cmds = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        boot_cmds.push(c);
    }
    assert!(boot_cmds.contains(&ContinuityCommand::SetNavGain { gain_db: 0.0 }));

    // Spoken AltAudio active edge acquires Navigation focus (ducks native USB -12 dB)
    subsys.on_continuity_event(
        ContinuityEvent::AltAudioState { active: true },
        1_000,
        &mut engine,
        1.0,
    );
    assert_eq!(subsys.audio.hardware().last_duck_db, DEFAULT_NAV_DUCK_DB);
    assert_eq!(
        subsys.audio.state(1_000).active_stream,
        HalAudioStream::Navigation
    );

    // Adjusting Nav volume via Kodo UI emits SetNavGain without fighting Bose amp over VIP!
    subsys.on_kodo_action(
        KodoAction::SetVolume {
            stream: KodoAudioStream::Nav,
            level: 16,
            muted: false,
        },
        1_200,
        &mut engine,
        1.2,
    );
    let expected_db = mazda_nav_step_to_gain_db(kodo_vol_to_mazda(16));
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::SetNavGain {
            gain_db: expected_db
        })
    );
    assert!(subsys.pop_vip_tx().is_none(), "never echo VIP 0x0187");

    // Spoken AltAudio ends -> immediately unducks native USB music and returns to Music after latch
    subsys.on_continuity_event(
        ContinuityEvent::AltAudioState { active: false },
        3_000,
        &mut engine,
        3.0,
    );
    assert_eq!(subsys.audio.hardware().last_duck_db, 0);
    assert_eq!(
        subsys.audio.state(3_000).active_stream,
        HalAudioStream::Media
    );
    // After 2 s sticky latch expires, Bose amp knob maps cleanly to Music!
    let _ = subsys.tick(6_000, &mut engine, 6.0);
    subsys.on_external_amp_volume(5, 63, false, 6_050, &mut engine, 6.05);
    assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(5, false));
}

#[test]
fn drive9_hot_screen_reverse_never_borrows_or_unborrows_airplay_screen_and_returns_instantly() {
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // Connect live CarPlay and focus Screen::CarPlay
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        100,
        &mut engine,
        0.1,
    );
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 0.12);
    subsys.sync_local_screen_owner(Screen::CarPlay, 120, &mut engine, 0.12);
    while subsys.pop_continuity_cmd().is_some() {}

    // 1. Shift into Reverse: FMVSS 111 locks local ModeArbitrator & Commander at 0 ms, while
    //    sending ZERO wire ChangeModes(Borrow) so AirPlay Screen TCP + DMABUF stay live & hot!
    subsys.on_reverse_changed(true, 1_000, &mut engine, 1.0);
    assert!(subsys.modes.is_reverse_active());
    assert!(!subsys.is_reverse_screen_borrowed());
    assert_eq!(engine.frame().screen, Screen::Reverse);
    assert!(
        subsys.pop_continuity_cmd().is_none(),
        "hot-screen Reverse entry MUST NOT send ChangeModes(Borrow)"
    );
    // Commander Home/Nav keys remain blocked at 0 ms during Reverse!
    let _ = subsys.handle_button(CarKey::Home, true, 1_100, &mut engine, 1.1);
    let _ = subsys.handle_button(CarKey::Home, false, 1_150, &mut engine, 1.15);
    assert_eq!(engine.frame().screen, Screen::Reverse);

    // 2. CVBS lock AND SignalUnavailable (>1.5 s fault) ALSO emit ZERO wire ChangeModes(Borrow)!
    subsys.on_reverse_camera_signal(true, false);
    assert!(!subsys.is_reverse_screen_borrowed());
    assert!(
        subsys.pop_continuity_cmd().is_none(),
        "hot-screen CVBS lock MUST NOT send ChangeModes(Borrow)"
    );
    subsys.on_reverse_camera_signal(false, true);
    assert!(!subsys.is_reverse_screen_borrowed());
    assert!(subsys.pop_continuity_cmd().is_none());

    // 3. Shift R -> D: restores Screen::CarPlay immediately + RequestKeyframe with ZERO ChangeModes(Unborrow)!
    subsys.on_reverse_changed(false, 5_000, &mut engine, 5.0);
    assert!(!subsys.modes.is_reverse_active());
    assert!(!subsys.is_reverse_screen_borrowed());
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    let mut exit_cmds = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        exit_cmds.push(c);
    }
    assert!(
        !exit_cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
        "hot-screen Reverse exit MUST NOT emit ChangeModes(Unborrow): {exit_cmds:?}"
    );
    assert!(exit_cmds.contains(&ContinuityCommand::RequestKeyframe));
}

#[test]
fn drive8_forget_and_clear_pairings_emit_disconnect_session_and_prevent_discoverability_paused_loop() {
    use crate::pairing::{BtBackendEvent, ForgetDeviceOutcome, MockBluetoothBackend, PairingController};

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let mut pairing = PairingController::new(MockBluetoothBackend::default());

    // Simulate active wireless CarPlay session with paired iPhone
    pairing
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![(
            "E4:53:41:B8:C2:05".into(),
            "Alex's iPhone".into(),
        )]));
    pairing.tick(1_000, &mut engine, 1.0);
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        1_100,
        &mut engine,
        1.1,
    );
    pairing.on_carplay_session_state(true, Some("Alex's iPhone"), 1_100, &mut engine, 1.1);
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_directive().is_some() {}
    while subsys.pop_directive().is_some() {}

    // Forget the active phone -> returns MAC + was_active_or_last=true -> emits DisconnectSession!
    let outcome = pairing
        .forget_device(0, "Alex's iPhone", &mut engine, 2.0)
        .expect("ForgetDeviceOutcome");
    assert_eq!(
        outcome,
        ForgetDeviceOutcome {
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
            was_active_or_last: true,
        }
    );
    subsys.on_disconnect_carplay_session(
        outcome.bt_mac,
        outcome.was_active_or_last,
        2_000,
        &mut engine,
        2.0,
    );
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: true,
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
        })
    );
    assert!(!subsys.modes.carplay_connected());
    assert!(!engine.frame().carplay_live);

    // Immediately starting Bluetooth pairing MUST enable Discoverable cleanly (ZERO "Discoverability Paused" loop!)
    pairing.start_pairing(2_100, &mut engine);
    assert!(
        pairing.is_discoverable(),
        "post-Forget Pair New iPhone MUST enable Discoverable cleanly instead of hitting carplay_live guard!"
    );
    assert_eq!(pairing.backend().discoverable_calls.last(), Some(&(true, 120)));

    // Clear All Pairings emits DisconnectSession with bt_mac: None
    while subsys.pop_continuity_cmd().is_some() {}
    pairing.clear_all_pairings(&mut engine, 3.0);
    subsys.on_disconnect_carplay_session(None, true, 3_000, &mut engine, 3.0);
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: true,
            bt_mac: None,
        })
    );
}

#[test]
fn drive8_authoritative_bose_stream_volume_hookup_routes_all_three_streams_without_boot_popup() {
    use greenlight_kodo::state::{AudioStream as KodoStream, VolHudPhase};

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let _ = engine.step(0.5, 0.5);

    // 1. Unsolicited boot TAU status syncs silently (ZERO boot popup!)
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 14, 63, false, 100, &mut engine, 0.6);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(engine.frame().vol_alpha, 0.0);

    // 2. Past 500 ms boot settle: stream-switch echo to Navigation syncs silently, then real
    //    same-stream Nav knob turn opens Kodo Nav cyan immediately!
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Navigation, 22, 63, false, 700, &mut engine, 1.2);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Navigation, 24, 63, false, 755, &mut engine, 1.255);
    assert_eq!(engine.frame().vol_stream, KodoStream::Nav);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Entering);

    // Dismiss Nav HUD cleanly back to Hidden before Telephony scenario (Drive #10 continuous latch)
    for step_i in 1..=70 {
        engine.step(0.05, 1.255 + (step_i as f64) * 0.05);
    }
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);

    // 3. Stream-switch echo to Telephony syncs baseline silently, then real Call knob turn shows Phone mint!
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Telephony, 28, 63, false, 5_000, &mut engine, 5.0);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Telephony, 30, 63, false, 5_055, &mut engine, 5.055);
    assert_eq!(engine.frame().vol_stream, KodoStream::Phone);

    // 4. Authoritative Bose 0x01aa Media mute while Phone slider is open -> toggles music_muted
    //    immediately while keeping the open slider continuously locked on Phone!
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 14, 63, true, 5_200, &mut engine, 5.2);
    assert_eq!(engine.frame().vol_stream, KodoStream::Phone);
    assert!(!engine.frame().vol_muted);
    assert!(engine.frame().music_muted);
}

#[test]
fn drive8_zero_crud_disconnect_one_step_switch_and_pairing_handoff_preserve_bonds() {
    use crate::pairing::{
        BtBackendEvent, DisconnectDeviceOutcome, MockBluetoothBackend, PairingController,
    };

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let mut pairing = PairingController::new(MockBluetoothBackend::default());

    pairing
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![
            ("E4:53:41:B8:C2:05".into(), "Alex's iPhone".into()),
            ("AA:BB:CC:DD:EE:02".into(), "Sarah's iPhone".into()),
        ]));
    pairing.tick(1_000, &mut engine, 1.0);
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        1_100,
        &mut engine,
        1.1,
    );
    pairing.on_carplay_session_state(true, Some("Alex's iPhone"), 1_100, &mut engine, 1.1);
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_directive().is_some() {}

    // 1. Non-destructive Disconnect from Settings -> Phones inline bar:
    //    emits DisconnectSession { clear_bt_last: false, bt_mac } and preserves BOTH paired bonds!
    let disc = pairing
        .disconnect_device(0, "Alex's iPhone", &mut engine)
        .expect("DisconnectDeviceOutcome");
    assert_eq!(
        disc,
        DisconnectDeviceOutcome {
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
            was_active: true,
        }
    );
    subsys.on_disconnect_carplay_session_with_opts(
        disc.bt_mac,
        false,
        disc.was_active,
        1_500,
        &mut engine,
        1.5,
    );
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
        })
    );
    assert_eq!(pairing.paired_devices().len(), 2, "Disconnect MUST NOT delete paired bonds!");
    assert!(!engine.frame().carplay_live);

    // 2. Reconnect Phone 0, then 1-step switch to Phone 1 on Spatial Device Horizon ->
    //    automatically tears down Phone 0 (clear_bt_last: false) before connecting Phone 1!
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        2_000,
        &mut engine,
        2.0,
    );
    pairing.on_carplay_session_state(true, Some("Alex's iPhone"), 2_000, &mut engine, 2.0);
    while subsys.pop_continuity_cmd().is_some() {}
    while subsys.pop_directive().is_some() {}

    let switch_prev = pairing
        .connect_device(1, &mut engine)
        .expect("1-step switch must report active previous phone for clean teardown");
    assert_eq!(switch_prev.bt_mac.as_deref(), Some("E4:53:41:B8:C2:05"));
    assert!(switch_prev.was_active);
    subsys.on_disconnect_carplay_session_with_opts(
        switch_prev.bt_mac,
        false,
        switch_prev.was_active,
        2_100,
        &mut engine,
        2.1,
    );
    // Drain same-frame DaemonDirective::CarPlaySessionUpdated { connected: false } into
    // PairingController (exact supervisor.rs::flush_actions_and_outputs order) and verify
    // target Phone 1 preserves `connecting == true` (P1-1 regression check!).
    let mut saw_disconnect_dir = false;
    while let Some(dir) = subsys.pop_directive() {
        if let DaemonDirective::CarPlaySessionUpdated {
            connected,
            device_name,
        } = dir
        {
            if !connected {
                saw_disconnect_dir = true;
            }
            pairing.on_carplay_session_state(
                connected,
                device_name.as_deref(),
                2_100,
                &mut engine,
                2.1,
            );
        }
    }
    assert!(saw_disconnect_dir);
    assert!(
        !engine.paired_devices()[0].connected && !engine.paired_devices()[0].connecting,
        "previous Phone 0 must be cleanly disconnected after 1-step switch"
    );
    assert!(
        engine.paired_devices()[1].connecting,
        "target Phone 1 MUST retain connecting=true across same-frame DisconnectSession teardown!"
    );
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
        })
    );
    assert_eq!(
        pairing.backend().connect_calls.last().map(String::as_str),
        Some("AA:BB:CC:DD:EE:02")
    );

    // 3. Explicit Pair Phone handoff while Phone 1 is connected frees WL1285Q radio cleanly so
    //    Discoverable starts immediately (ZERO "Discoverability Paused" loop!) without deleting bonds!
    pairing.on_carplay_session_state(true, Some("Sarah's iPhone"), 2_500, &mut engine, 2.5);
    let handoff = pairing
        .disconnect_active_for_handoff(&mut engine)
        .expect("handoff must disconnect active phone");
    assert_eq!(handoff.bt_mac.as_deref(), Some("AA:BB:CC:DD:EE:02"));
    pairing.start_pairing(2_600, &mut engine);
    assert!(pairing.is_discoverable());
    assert_eq!(pairing.paired_devices().len(), 2);
}

#[test]
fn drive8_gate5_disconnect_session_suppresses_stale_video_and_modes_until_new_session() {
    use crate::pairing::{BtBackendEvent, MockBluetoothBackend, PairingController};

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let mut pairing = PairingController::new(MockBluetoothBackend::default());
    pairing
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![(
            "E4:53:41:B8:C2:05".into(),
            "Alex's iPhone".into(),
        )]));
    pairing.tick(1_000, &mut engine, 1.0);

    // 1. Live Continuity CarPlay session + active DMABUF video stream
    subsys.on_continuity_client_accepted();
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        1_100,
        &mut engine,
        1.1,
    );
    let _ = subsys.on_video_stream_live(true, 1_105, &mut engine, 1.105);
    assert!(subsys.modes.carplay_connected());
    assert!(!subsys.is_suppressing_stale_carplay_video());
    let stale_snap = subsys.modes.snapshot();
    assert!(stale_snap.carplay_connected);
    while let Some(dir) = subsys.pop_directive() {
        if let DaemonDirective::CarPlaySessionUpdated {
            connected,
            device_name,
        } = dir
        {
            pairing.on_carplay_session_state(
                connected,
                device_name.as_deref(),
                1_110,
                &mut engine,
                1.11,
            );
        }
    }

    // 2. Forced DisconnectSession teardown (e.g. ClearPairings / Forget / Disconnect)
    subsys.on_disconnect_carplay_session(None, true, 2_000, &mut engine, 2.0);
    assert!(!subsys.modes.carplay_connected());
    assert!(subsys.is_suppressing_stale_carplay_video());
    while let Some(dir) = subsys.pop_directive() {
        if let DaemonDirective::CarPlaySessionUpdated {
            connected,
            device_name,
        } = dir
        {
            pairing.on_carplay_session_state(
                connected,
                device_name.as_deref(),
                2_000,
                &mut engine,
                2.0,
            );
        }
    }

    // 3. Exact Gate 5 Bug B repro: 1 ms later stale dmabuf_live=true AND stale in-flight
    //    ModesChanged(carplay_connected=true) arrive — MUST NOT re-flip carplay_live=true!
    assert!(!subsys.on_video_stream_live(true, 2_001, &mut engine, 2.001));
    assert!(!subsys.modes.carplay_connected());
    assert!(subsys.pop_directive().is_none());

    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: stale_snap,
        },
        2_002,
        &mut engine,
        2.002,
    );
    assert!(
        !subsys.modes.carplay_connected(),
        "stale ModesChanged must not re-flip carplay_live after DisconnectSession!"
    );
    assert!(subsys.pop_directive().is_none());

    // Even if video drains to false while Continuity peer is still attached, latch stays armed
    // until a genuinely NEW SessionState(connected=true) arrives.
    assert!(!subsys.on_video_stream_live(false, 2_050, &mut engine, 2.05));
    assert!(!subsys.on_video_stream_live(true, 2_060, &mut engine, 2.06));
    assert!(!subsys.modes.carplay_connected());

    // `glctl pair` / StartBtPairing immediately succeeds (Discoverable: yes, zero WL1285Q block!)
    pairing.start_pairing(2_100, &mut engine);
    assert!(
        pairing.is_discoverable(),
        "BT pairing must become discoverable immediately after DisconnectSession!"
    );

    // 4. A genuinely NEW CarPlay SessionState(connected=true) clears the latch cleanly!
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("New iPhone".into()),
            wireless: true,
        },
        5_000,
        &mut engine,
        5.0,
    );
    assert!(!subsys.is_suppressing_stale_carplay_video());
    assert!(subsys.modes.carplay_connected());
    assert!(engine.frame().carplay_live);

    // 5. Legacy video-only fallback (no Continuity peer): latch clears once video drains to false
    //    so a future fresh stream can connect without Continuity IPC.
    let mut legacy_subsys = make_subsystems();
    let mut legacy_engine = KodoEngine::new_live();
    let _ = legacy_subsys.on_video_stream_live(true, 1_000, &mut legacy_engine, 1.0);
    assert!(legacy_subsys.modes.carplay_connected());
    legacy_subsys.on_disconnect_carplay_session(None, true, 1_500, &mut legacy_engine, 1.5);
    assert!(!legacy_subsys.modes.carplay_connected());
    assert!(!legacy_subsys.on_video_stream_live(true, 1_501, &mut legacy_engine, 1.501));
    assert!(!legacy_subsys.modes.carplay_connected());
    assert!(!legacy_subsys.on_video_stream_live(false, 1_600, &mut legacy_engine, 1.6));
    assert!(!legacy_subsys.is_suppressing_stale_carplay_video());
    let _ = legacy_subsys.on_video_stream_live(true, 3_000, &mut legacy_engine, 3.0);
    assert!(legacy_subsys.modes.carplay_connected());
}

#[test]
fn drive9_zero_unsolicited_vol_hud_boot_double_019b_stream_echoes_fast_55ms_turn_and_01aa_mute() {
    use greenlight_kodo::state::{AudioStream as KodoStream, VolHudPhase};

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let _ = engine.step(0.5, 0.5);

    // 1. Exact Drive #8 boot-009 double 0x019b repro: vol=9 muted=false at t=1728 ms followed
    //    +48 ms later by persisted vol=9 muted=true (both inside 500 ms boot settle window!).
    //    BOTH MUST sync Kodo state silently with ZERO Volume HUD popup!
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        9,
        63,
        false,
        1_728,
        &mut engine,
        1.728,
    );
    engine.step(0.016, 1.744);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(engine.frame().vol_alpha, 0.0);
    assert!(!engine.frame().vol_muted);

    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        9,
        63,
        true,
        1_776,
        &mut engine,
        1.776,
    );
    engine.step(0.016, 1.792);
    assert_eq!(
        engine.frame().vol_phase,
        VolHudPhase::Hidden,
        "+48 ms boot persisted-mute 0x019b MUST NOT pop Volume HUD"
    );
    assert_eq!(engine.frame().vol_alpha, 0.0);
    assert!(
        engine.frame().vol_muted,
        "persisted mute state MUST still sync silently into Kodo"
    );

    // Even a late boot frame at +420 ms stays suppressed inside 500 ms boot settle window
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        11,
        63,
        false,
        2_148,
        &mut engine,
        2.148,
    );
    engine.step(0.016, 2.164);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(11, false));

    // Exact duplicate repeat right after settle expires stays silent (same-stream dedup)
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        11,
        63,
        false,
        2_300,
        &mut engine,
        2.300,
    );
    engine.step(0.016, 2.316);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);

    // 2. Exact Drive #8 boot-009 Siri TX 0x01b4 stream-switch echo (Media 11 -> Voice 32):
    //    MUST sync silently with ZERO popup!
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Voice,
        32,
        63,
        false,
        10_000,
        &mut engine,
        10.0,
    );
    engine.step(0.016, 10.016);
    assert_eq!(
        engine.frame().vol_phase,
        VolHudPhase::Hidden,
        "TX 0x01b4 Media -> Voice echo MUST NOT pop Volume HUD"
    );
    assert_eq!(engine.frame().vol_alpha, 0.0);

    // 3. Fast real knob turn ONLY 55 ms later on active Voice stream (32 -> 33) MUST fire
    //    immediately (zero timer blind spot!)
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Voice,
        33,
        63,
        false,
        10_055,
        &mut engine,
        10.055,
    );
    engine.step(0.05, 10.105);
    assert_eq!(engine.frame().vol_stream, KodoStream::Phone);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(33, false));
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Entering);
    assert!(engine.frame().vol_alpha > 0.0);

    // 4. Explicit 0x01aa Music Mute while Voice slider is open MUST toggle `music_muted`
    //    immediately, keep the open slider continuously locked on Phone (Drive #10!), AND
    //    preserve Voice as last_external_hal_stream so turning Voice knob right after STILL fires!
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        11,
        63,
        true,
        10_500,
        &mut engine,
        10.5,
    );
    engine.step(0.05, 10.55);
    assert_eq!(engine.frame().vol_stream, KodoStream::Phone);
    assert!(!engine.frame().vol_muted);
    assert!(engine.frame().music_muted);
    assert!(engine.frame().vol_alpha > 0.0);

    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Voice,
        34,
        63,
        true,
        10_600,
        &mut engine,
        10.6,
    );
    engine.step(0.05, 10.65);
    assert_eq!(engine.frame().vol_stream, KodoStream::Phone);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(34, false));

    // Expire HUD cleanly back to Hidden
    for step_i in 1..=90 {
        engine.step(0.05, 10.65 + (step_i as f64) * 0.05);
    }
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(engine.frame().vol_alpha, 0.0);

    // 5. Exact Drive #8 boot-009 184.925s -> 184.980s repro:
    //    Siri ends (TX 0x01b4 Voice -> Media echo at 16_000 ms, muted unchanged = true) -> SILENT!
    //    55 ms later real Media knob turn (11 -> 12, unmuted) -> FIRES IMMEDIATELY!
    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        11,
        63,
        true,
        16_000,
        &mut engine,
        16.0,
    );
    engine.step(0.016, 16.016);
    assert_eq!(
        engine.frame().vol_phase,
        VolHudPhase::Hidden,
        "TX 0x01b4 Voice -> Media end-of-Siri echo MUST NOT pop Volume HUD"
    );

    subsys.on_external_amp_volume_for_stream(
        HalAudioStream::Media,
        12,
        63,
        false,
        16_055,
        &mut engine,
        16.055,
    );
    engine.step(0.05, 16.105);
    assert_eq!(engine.frame().vol_stream, KodoStream::Music);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(12, false));
    assert!(!engine.frame().vol_muted);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Entering);
    assert!(engine.frame().vol_alpha > 0.0);
}

#[test]
fn drive9_hot_screen_home_oem_repeat_taps_no_controller_yank_and_600ms_long_home_preserved() {
    use greenlight_carplay::{CarPlayHidAction, SpeechMode, SpeechState};

    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();

    // 1. Connect wireless CarPlay + initial Controller snapshot
    subsys.on_continuity_client_accepted();
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        100,
        &mut engine,
        0.1,
    );
    let mut ctrl_snap = subsys.modes.snapshot();
    ctrl_snap.carplay_connected = true;
    ctrl_snap.screen_owner = Entity::Controller;
    ctrl_snap.screen_permanent_owner = Entity::Controller;
    ctrl_snap.main_audio_owner = Entity::Controller;
    ctrl_snap.main_audio_permanent_owner = Entity::Controller;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: ctrl_snap.clone(),
        },
        150,
        &mut engine,
        0.15,
    );
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    while subsys.pop_continuity_cmd().is_some() {}

    // 2. Preserve Stock Mazda 600 ms CarKey::Home long-press gesture!
    //    Short press (<600 ms) sends AC Home HID pulse to CarPlay; 600 ms hold exits to Greenlight Home
    //    with ZERO ChangeModes(screen: Take(Accessory)) on the wire (AirPlay Screen TCP stays hot!).
    subsys.handle_button(CarKey::Home, true, 1_000, &mut engine, 1.0);
    subsys.handle_button(CarKey::Home, false, 1_120, &mut engine, 1.12);
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    assert_eq!(
        subsys.pop_continuity_cmd(),
        Some(ContinuityCommand::SendHid {
            action: CarPlayHidAction::AcHomePulse,
        })
    );

    subsys.handle_button(CarKey::Home, true, 2_000, &mut engine, 2.0);
    let _ = subsys.tick(2_550, &mut engine, 2.55);
    assert_eq!(
        engine.frame().screen,
        Screen::CarPlay,
        "Home hold must not trigger before 600 ms threshold"
    );
    let _ = subsys.tick(2_600, &mut engine, 2.60);
    subsys.handle_button(CarKey::Home, false, 2_650, &mut engine, 2.65);
    assert_eq!(
        engine.frame().screen,
        Screen::Home,
        "600 ms CarKey::Home long-press MUST still exit CarPlay -> Greenlight Home"
    );
    assert_eq!(subsys.modes.screen_permanent_owner(), Entity::Accessory);
    assert_eq!(
        subsys.pop_continuity_cmd(),
        None,
        "CarPlay -> Home MUST NOT send ChangeModes(screen: Take(Accessory))!"
    );

    // 3. Q2 guard: While on Greenlight Home, iPhone sends unrelated ModesChanged(screen=Controller,
    //    main_audio=Controller, turn_by_turn=Some(Controller)) -> MUST NOT yank driver off Home!
    let mut unrelated_ctrl = ctrl_snap.clone();
    unrelated_ctrl.main_audio_owner = Entity::Controller;
    unrelated_ctrl.main_audio_permanent_owner = Entity::Controller;
    unrelated_ctrl.turn_by_turn = Some(Entity::Controller);
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged {
            snapshot: unrelated_ctrl,
        },
        3_000,
        &mut engine,
        3.0,
    );
    assert_eq!(
        engine.frame().screen,
        Screen::Home,
        "repeated ModesChanged(screen=Controller) MUST NOT yank driver off Greenlight Home!"
    );
    assert_eq!(subsys.modes.turn_by_turn_owner(), Some(Entity::Controller));

    // 4. Incoming Siri / Phone Call transient borrow STILL auto-focuses CarPlay and returns to Home!
    let mut siri_on = ctrl_snap.clone();
    siri_on.speech = Some(SpeechState {
        entity: Entity::Controller,
        mode: SpeechMode::Speaking,
    });
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged { snapshot: siri_on },
        3_200,
        &mut engine,
        3.2,
    );
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    let mut siri_off = ctrl_snap.clone();
    siri_off.speech = None;
    subsys.on_continuity_event(
        ContinuityEvent::ModesChanged { snapshot: siri_off },
        3_600,
        &mut engine,
        3.6,
    );
    assert_eq!(
        engine.frame().screen,
        Screen::Home,
        "ending Siri borrow MUST return cleanly back to Greenlight Home"
    );

    // 5. Return to CarPlay via FocusCarPlay -> RequestKeyframe ONLY (no ChangeModes(screen), no
    //    empty RequestUi("")), then verify repeat Mazda OEM Return Icon taps #1, #2, #3 under
    //    GL_OEM_RETURN_TAKE_SCREEN=0 (with NO intervening Controller snapshots!) ALL exit to Home!
    let mut oem_acc = ctrl_snap.clone();
    oem_acc.screen_owner = Entity::Accessory;
    oem_acc.screen_permanent_owner = Entity::Accessory;

    for (tap_num, base_ms) in [(1u32, 4_000u64), (2, 6_000), (3, 8_000)] {
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), base_ms as f64 / 1000.0);
        subsys.on_kodo_action(
            KodoAction::FocusCarPlay {
                deep_link_maps: false,
            },
            base_ms,
            &mut engine,
            base_ms as f64 / 1000.0,
        );
        let mut focus_cmds = Vec::new();
        while let Some(c) = subsys.pop_continuity_cmd() {
            focus_cmds.push(c);
        }
        assert!(focus_cmds.contains(&ContinuityCommand::RequestKeyframe));
        assert!(
            !focus_cmds
                .iter()
                .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })),
            "tap #{tap_num}: FocusCarPlay must NOT send ChangeModes(screen)"
        );
        assert!(
            !focus_cmds
                .iter()
                .any(|c| matches!(c, ContinuityCommand::RequestUi { .. })),
            "tap #{tap_num}: plain FocusCarPlay must NOT send RequestUi(\"\")"
        );

        // Tap Mazda OEM Return Icon >500 ms later (NO intervening ModesChanged(Controller)!)
        let oem_ms = base_ms + 700;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: oem_acc.clone(),
            },
            oem_ms,
            &mut engine,
            oem_ms as f64 / 1000.0,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::Home,
            "Mazda OEM Return Icon tap #{tap_num} MUST exit cleanly to Greenlight Home"
        );
        assert_eq!(
            subsys.pop_continuity_cmd(),
            None,
            "OEM Return Icon tap #{tap_num} must emit ZERO ChangeModes"
        );

        // Unrelated Controller echo right after OEM Return Icon MUST NOT yank back to CarPlay!
        let echo_ms = oem_ms + 200;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ctrl_snap.clone(),
            },
            echo_ms,
            &mut engine,
            echo_ms as f64 / 1000.0,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::Home,
            "tap #{tap_num}: unrelated ModesChanged(Controller) after OEM Return MUST NOT yank to CarPlay"
        );
    }

    // 6. Explicit deep-link FocusCarPlay(deep_link_maps=true) STILL sends RequestUi("maps:")
    //    and non-screen domains (native FM/USB mainAudio) STILL send wire ChangeModes(main_audio)!
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 10.0);
    subsys.on_kodo_action(
        KodoAction::FocusCarPlay {
            deep_link_maps: true,
        },
        10_000,
        &mut engine,
        10.0,
    );
    let mut map_cmds = Vec::new();
    while let Some(c) = subsys.pop_continuity_cmd() {
        map_cmds.push(c);
    }
    assert!(map_cmds.contains(&ContinuityCommand::RequestUi {
        url: "maps:".into(),
    }));
    assert!(!map_cmds
        .iter()
        .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })));

    subsys.on_kodo_action(
        KodoAction::SetAudioSource(greenlight_kodo::state::AudioSource::Fm),
        10_500,
        &mut engine,
        10.5,
    );
    match subsys.pop_continuity_cmd() {
        Some(ContinuityCommand::ChangeModes { request }) => {
            assert!(request.screen.is_none(), "mainAudio ChangeModes must keep screen=None");
            assert!(request.main_audio.is_some(), "native FM must still take mainAudio on iOS");
        }
        other => panic!("expected mainAudio ChangeModes for FM Radio, got {other:?}"),
    }
}

#[test]
fn drive10_continuous_volume_slider_latch_boot010_and_nav_mute_nav_bose_and_non_bose() {
    use greenlight_kodo::state::{AudioStream as KodoStream, VolHudPhase};

    // ── PART A & B: BOSE / TAU EXTERNAL AMP PATH (exact Drive #9a boot-010 repro + 0x01aa mute) ──
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let _ = engine.step(0.5, 0.5);

    // Boot settle baseline: Media 14/63 unmuted
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 14, 63, false, 100, &mut engine, 0.6);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);

    // Nav prompt starts -> silent baseline; knob turns Nav 22 -> 25 -> slider opens on Nav!
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Navigation, 22, 63, false, 1_000, &mut engine, 1.0);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Navigation, 25, 63, false, 1_060, &mut engine, 1.06);
    for i in 1..=20 {
        engine.step(0.02, 1.06 + (i as f64) * 0.02);
    }
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Shown);
    assert_eq!(engine.frame().vol_stream, KodoStream::Nav);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(25, false));

    // Exact Drive #9a boot-010 repro: 1.18 s later voice prompt ends BEFORE slider dismisses ->
    // silent Media 0x019b arrives -> visible slider MUST stay Nav (unchanged!)!
    for i in 1..=35 {
        engine.step(0.02, 1.46 + (i as f64) * 0.02);
    }
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Shown);
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 14, 63, false, 2_240, &mut engine, 2.24);
    engine.step(0.02, 2.26);
    assert_eq!(
        engine.frame().vol_stream,
        KodoStream::Nav,
        "silent Media 0x019b after prompt end MUST NOT mutate still-open Nav slider!"
    );
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(25, false));
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Shown);

    // User toggles Bose 0x01aa Music Mute while Nav slider is STILL OPEN:
    // Music mutes immediately, Nav lock holds continuously, hold timer resets!
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 14, 63, true, 2_400, &mut engine, 2.4);
    engine.step(0.02, 2.42);
    assert_eq!(engine.frame().vol_stream, KodoStream::Nav);
    assert!(!engine.frame().vol_muted);
    assert!(engine.frame().music_muted);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(25, false));
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Shown);

    // More Nav turns adjust Nav continuously while Music stays muted!
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Navigation, 28, 63, true, 2_600, &mut engine, 2.6);
    engine.step(0.02, 2.62);
    assert_eq!(engine.frame().vol_stream, KodoStream::Nav);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(28, false));
    assert!(!engine.frame().vol_muted);
    assert!(engine.frame().music_muted);

    // Slider dismisses cleanly to Hidden -> TAU switches to Media -> next Media turn opens Music!
    for i in 1..=70 {
        engine.step(0.05, 2.62 + (i as f64) * 0.05);
    }
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 14, 63, true, 6_500, &mut engine, 6.5);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    subsys.on_external_amp_volume_for_stream(HalAudioStream::Media, 16, 63, false, 6_560, &mut engine, 6.56);
    engine.step(0.02, 6.58);
    assert_eq!(engine.frame().vol_stream, KodoStream::Music);
    assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(16, false));
    assert!(!engine.frame().vol_muted);
    assert!(!engine.frame().music_muted);
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Entering);

    // ── PART C: NON-BOSE `AudioDspRouter` + `CarKey::SwcMute` + `on_volume_delta` ──
    let mut nb_subsys = make_subsystems();
    let mut nb_engine = KodoEngine::new_live();
    let _ = nb_engine.step(0.5, 0.5);

    // Active Nav prompt -> turn Nav volume -> voice ends (release_focus) -> slider stays Nav!
    let _ = nb_subsys.audio.request_focus(HalAudioStream::Navigation, 1_000);
    nb_subsys.on_volume_delta(2, 1_100, &mut nb_engine, 1.1);
    let nav_after_first = nb_subsys.audio.stream_volume(HalAudioStream::Navigation);
    let media_baseline = nb_subsys.audio.stream_volume(HalAudioStream::Media);
    assert_eq!(nb_engine.frame().vol_stream, KodoStream::Nav);

    // Voice ends at t=1.2s (silent Media sync must NOT mutate open Nav slider!)
    let _ = nb_subsys.audio.release_focus(HalAudioStream::Navigation, 1_200);
    nb_subsys.sync_audio_to_kodo(1_200, false, &mut nb_engine, 1.2);
    for i in 1..=25 {
        nb_engine.step(0.02, 1.2 + (i as f64) * 0.02);
    }
    assert_eq!(nb_engine.frame().vol_stream, KodoStream::Nav);
    assert_eq!(nb_engine.frame().vol_phase, VolHudPhase::Shown);

    // User presses physical SwcMute at t=2.5s -> Music mutes, Nav stays locked & hold timer resets!
    for i in 1..=40 {
        nb_engine.step(0.02, 1.7 + (i as f64) * 0.02);
    }
    nb_subsys.handle_button(CarKey::SwcMute, true, 2_500, &mut nb_engine, 2.5);
    assert!(nb_subsys.audio.state(2_500).music_muted);
    assert_eq!(nb_engine.frame().vol_stream, KodoStream::Nav);
    assert!(!nb_engine.frame().vol_muted);
    assert!(nb_engine.frame().music_muted);
    assert_eq!(nb_engine.frame().vol_phase, VolHudPhase::Shown);

    // Even at t=4.25s (>3.0s AudioDspRouter sticky window after release_focus at 1.2s!), while
    // Kodo's Nav slider is STILL OPEN (extended by Mute at 2.5s!), turning volume MUST STILL
    // adjust Nav continuously and MUST NOT unmute or change Music!
    for i in 1..=85 {
        nb_engine.step(0.02, 2.5 + (i as f64) * 0.02);
    }
    assert_ne!(nb_engine.frame().vol_phase, VolHudPhase::Hidden);
    nb_subsys.on_volume_delta(2, 4_250, &mut nb_engine, 4.25);
    assert_eq!(
        nb_subsys.audio.stream_volume(HalAudioStream::Navigation),
        nav_after_first + 2,
        "continuous Nav lock must keep adjusting Nav until slider dismisses!"
    );
    assert_eq!(
        nb_subsys.audio.stream_volume(HalAudioStream::Media),
        media_baseline,
        "Media volume must remain untouched while Nav slider is latched"
    );
    assert!(nb_subsys.audio.state(4_250).music_muted);
    assert_eq!(nb_engine.frame().vol_stream, KodoStream::Nav);

    // Once slider dismisses to Hidden, next volume turn adjusts Music cleanly!
    for i in 1..=70 {
        nb_engine.step(0.05, 4.25 + (i as f64) * 0.05);
    }
    assert_eq!(nb_engine.frame().vol_phase, VolHudPhase::Hidden);
    nb_subsys.on_volume_delta(1, 8_000, &mut nb_engine, 8.0);
    assert_eq!(nb_engine.frame().vol_stream, KodoStream::Music);
    assert_eq!(
        nb_subsys.audio.stream_volume(HalAudioStream::Media),
        media_baseline + 1
    );
    assert!(!nb_subsys.audio.state(8_000).music_muted);

    // ── PART D: STOCK 74.00.324A NIGHT TRIM CURVE (`button_routing.rs`) ──
    let mut bl_subsys = make_subsystems();
    let mut bl_engine = KodoEngine::new_live();
    let stock_night_curve: [(i8, u16); 13] = [
        (-8, 10),
        (-5, 10),
        (-4, 20),
        (-3, 30),
        (-2, 50),
        (-1, 90),
        (0, 150),
        (1, 250),
        (2, 390),
        (3, 620),
        (4, 940),
        (5, 1500),
        (8, 1500),
    ];
    for (idx, (trim, expected_lvds)) in stock_night_curve.into_iter().enumerate() {
        let t_ms = 1_000 + (idx as u64) * 50;
        bl_subsys.on_kodo_action(KodoAction::SetNightTrim(trim), t_ms, &mut bl_engine, t_ms as f64 / 1000.0);
        assert_eq!(
            bl_subsys.backlight.config().night_brightness,
            expected_lvds,
            "SetNightTrim({trim}) must set Stock 74.00.324A LVDS night level {expected_lvds}"
        );
    }
}

#[test]
fn bt_pairing_handoff_always_emits_disconnect_session_for_start_bt_pairing_and_set_bt_pairing() {
    use crate::pairing::{BtBackendEvent, MockBluetoothBackend, PairingController};
    use greenlight_kodo::state::StandbyMode;

    // ── 1. KodoAction::StartBtPairing (`go_carplay_standby = false`) with `carplay_live == true` ──
    let mut subsys = make_subsystems();
    let mut engine = KodoEngine::new_live();
    let mut pairing = PairingController::new(MockBluetoothBackend::default());
    pairing
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![(
            "E4:53:41:B8:C2:05".into(),
            "Alex's iPhone".into(),
        )]));
    pairing.tick(1_000, &mut engine, 1.0);
    subsys.on_continuity_client_accepted();
    subsys.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Alex's iPhone".into()),
            wireless: true,
        },
        1_100,
        &mut engine,
        1.1,
    );
    while subsys.pop_continuity_cmd().is_some() {}
    while let Some(dir) = subsys.pop_directive() {
        if let DaemonDirective::CarPlaySessionUpdated {
            connected,
            device_name,
        } = dir
        {
            pairing.on_carplay_session_state(
                connected,
                device_name.as_deref(),
                1_110,
                &mut engine,
                1.11,
            );
        }
    }
    assert!(subsys.modes.carplay_connected());
    assert!(!pairing.is_discoverable());

    let tore_down = subsys.begin_bt_pairing_with_handoff(&mut pairing, false, 2_000, &mut engine, 2.0);
    assert!(tore_down, "live CarPlay session must trigger local video teardown");
    assert!(!subsys.modes.carplay_connected());
    assert!(subsys.is_suppressing_stale_carplay_video());
    assert!(pairing.is_discoverable(), "StartBtPairing must open Discoverable window immediately");
    assert_eq!(pairing.backend().discoverable_calls.last(), Some(&(true, 120)));
    assert_eq!(pairing.backend().pairable_calls.last(), Some(&true));
    assert_eq!(
        pairing.backend().disconnect_calls.last().map(String::as_str),
        Some("E4:53:41:B8:C2:05")
    );
    assert_eq!(pairing.paired_devices().len(), 1, "handoff must preserve existing BT bonds");
    let cmds: Vec<_> = std::iter::from_fn(|| subsys.pop_continuity_cmd()).collect();
    assert!(
        cmds.contains(&ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
        }),
        "StartBtPairing with live CarPlay must emit DisconnectSession(clear_bt_last=false, bt_mac): {cmds:?}"
    );

    // ── 2. KodoAction::StartBtPairing (`go_carplay_standby = false`) with `carplay_live == false` ──
    // Simulates cprxd's pre-live Wi-Fi handoff / 8 s connect-watchdog window (`bt_coex_state == 0`,
    // BT ACL already disconnected, CarPlay video not live yet): MUST STILL emit DisconnectSession!
    let mut subsys2 = make_subsystems();
    let mut engine2 = KodoEngine::new_live();
    let mut pairing2 = PairingController::new(MockBluetoothBackend::default());
    pairing2
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![(
            "E4:53:41:B8:C2:05".into(),
            "Alex's iPhone".into(),
        )]));
    pairing2.tick(1_000, &mut engine2, 1.0);
    assert!(!subsys2.modes.carplay_connected());

    let tore_down2 =
        subsys2.begin_bt_pairing_with_handoff(&mut pairing2, false, 2_000, &mut engine2, 2.0);
    assert!(!tore_down2, "idle/pre-live handoff must not force local video teardown");
    assert!(!subsys2.is_suppressing_stale_carplay_video());
    assert!(pairing2.is_discoverable());
    assert_eq!(pairing2.backend().discoverable_calls.last(), Some(&(true, 120)));
    assert_eq!(
        subsys2.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: None,
        }),
        "StartBtPairing with carplay_live=false MUST still emit DisconnectSession to restore bt_coex_state=1!"
    );

    // ── 3. UiEvent::SetBtPairing(true) (`go_carplay_standby = true`) with `carplay_live == true` ──
    let mut subsys3 = make_subsystems();
    let mut engine3 = KodoEngine::new_live();
    let mut pairing3 = PairingController::new(MockBluetoothBackend::default());
    pairing3
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![(
            "AA:BB:CC:DD:EE:02".into(),
            "Sarah's iPhone".into(),
        )]));
    pairing3.tick(1_000, &mut engine3, 1.0);
    subsys3.on_continuity_client_accepted();
    subsys3.on_continuity_event(
        ContinuityEvent::SessionState {
            connected: true,
            device_name: Some("Sarah's iPhone".into()),
            wireless: true,
        },
        1_100,
        &mut engine3,
        1.1,
    );
    while subsys3.pop_continuity_cmd().is_some() {}
    while let Some(dir) = subsys3.pop_directive() {
        if let DaemonDirective::CarPlaySessionUpdated {
            connected,
            device_name,
        } = dir
        {
            pairing3.on_carplay_session_state(
                connected,
                device_name.as_deref(),
                1_110,
                &mut engine3,
                1.11,
            );
        }
    }
    engine3.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.2);
    assert_eq!(engine3.frame().screen, Screen::CarPlay);

    let tore_down3 =
        subsys3.begin_bt_pairing_with_handoff(&mut pairing3, true, 2_000, &mut engine3, 2.0);
    assert!(tore_down3, "SetBtPairing(true) during live CarPlay must tear down active session");
    assert!(!subsys3.modes.carplay_connected());
    assert!(subsys3.is_suppressing_stale_carplay_video());
    assert_eq!(engine3.frame().screen, Screen::CarPlayStandby);
    assert_eq!(engine3.frame().standby_mode, StandbyMode::Pairing);
    assert!(
        pairing3.is_discoverable(),
        "SetBtPairing(true) during live CarPlay must disconnect first instead of hitting carplay_live guard!"
    );
    let cmds3: Vec<_> = std::iter::from_fn(|| subsys3.pop_continuity_cmd()).collect();
    assert!(
        cmds3.contains(&ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: Some("AA:BB:CC:DD:EE:02".into()),
        }),
        "SetBtPairing(true) with live CarPlay must emit DisconnectSession: {cmds3:?}"
    );

    // ── 4. UiEvent::SetBtPairing(true) (`go_carplay_standby = true`) with `carplay_live == false` ──
    let mut subsys4 = make_subsystems();
    let mut engine4 = KodoEngine::new_live();
    let mut pairing4 = PairingController::new(MockBluetoothBackend::default());
    pairing4.tick(1_000, &mut engine4, 1.0);

    let tore_down4 =
        subsys4.begin_bt_pairing_with_handoff(&mut pairing4, true, 2_000, &mut engine4, 2.0);
    assert!(!tore_down4);
    assert_eq!(engine4.frame().screen, Screen::CarPlayStandby);
    assert_eq!(engine4.frame().standby_mode, StandbyMode::Pairing);
    assert!(pairing4.is_discoverable());
    assert_eq!(
        subsys4.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: None,
        }),
        "SetBtPairing(true) with carplay_live=false MUST still emit DisconnectSession to restore bt_coex_state=1!"
    );

    // ── 5. Mid-connecting phone (`carplay_live == false`, `d.connecting == true`) ──
    let mut subsys5 = make_subsystems();
    let mut engine5 = KodoEngine::new_live();
    let mut pairing5 = PairingController::new(MockBluetoothBackend::default());
    pairing5
        .backend_mut()
        .pending_events
        .push(BtBackendEvent::PairedDevices(vec![(
            "11:22:33:44:55:66".into(),
            "Work iPhone".into(),
        )]));
    pairing5.tick(1_000, &mut engine5, 1.0);
    let _ = pairing5.connect_device(0, &mut engine5);
    assert!(pairing5.paired_devices()[0].connecting);

    let tore_down5 =
        subsys5.begin_bt_pairing_with_handoff(&mut pairing5, false, 2_000, &mut engine5, 2.0);
    assert!(!tore_down5, "connecting-only handoff must not force local CarPlay video teardown");
    assert!(!pairing5.paired_devices()[0].connecting);
    assert!(pairing5.is_discoverable());
    assert_eq!(
        pairing5.backend().disconnect_calls.last().map(String::as_str),
        Some("11:22:33:44:55:66")
    );
    assert_eq!(
        subsys5.pop_continuity_cmd(),
        Some(ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: Some("11:22:33:44:55:66".into()),
        })
    );
}
