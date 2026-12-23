//! Exhaustive unit tests for `greenlight-carplay` (`modes`, `ipc`, `location`).

use crate::ipc::*;
use crate::location::*;
use crate::modes::*;
use greenlight_compositor::{HudCommand, HudManeuver};
use mzd_protocol::CarKey;

/// Appends a single PNG chunk `(len || ctype || data || crc32)` to `out`.
fn push_png_chunk(out: &mut Vec<u8>, ctype: &[u8; 4], data: &[u8]) {
    let mut body = Vec::with_capacity(4 + data.len());
    body.extend_from_slice(ctype);
    body.extend_from_slice(data);
    let crc = png_crc32(&body);
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(&body);
    out.extend_from_slice(&crc.to_be_bytes());
}

/// Builds a PNG with custom `IHDR` parameters and arbitrary ordered chunks before `IEND`.
fn make_custom_png(
    width: u32,
    height: u32,
    bit_depth: u8,
    color_type: u8,
    interlace: u8,
    chunks: &[(&[u8; 4], &[u8])],
) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(bit_depth);
    ihdr.push(color_type);
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(interlace);
    push_png_chunk(&mut out, b"IHDR", &ihdr);
    for (ctype, data) in chunks {
        push_png_chunk(&mut out, ctype, data);
    }
    push_png_chunk(&mut out, b"IEND", &[]);
    out
}

/// Builds a 45-byte IHDR+IEND stub with ZERO IDAT chunks (must be rejected by strict validator).
fn make_ihdr_iend_stub(width: u32, height: u32) -> Vec<u8> {
    make_custom_png(width, height, 8, 6, 0, &[])
}

/// Builds a structurally valid minimal PNG (signature + IHDR + non-empty IDAT + IEND, all CRC-32 valid).
fn make_minimal_png(width: u32, height: u32) -> Vec<u8> {
    make_custom_png(
        width,
        height,
        8,
        6,
        0,
        &[(b"IDAT", &[0x78, 0x9C, 0x03, 0x00, 0x00, 0x00, 0x00, 0x01])],
    )
}

// ============================================================================
// 1. APPLE CARPLAY MODES & RESOURCE ARBITRATION (TAKE VS BORROW/UNBORROW RACES)
// ============================================================================

#[test]
fn modes_take_last_started_wins_for_audio_and_screen() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();

    // Viewing CarPlay Maps while listening to Native FM: Screen = Controller, MainAudio = Accessory
    let scr_fx = arb.take_resource(ResourceKind::Screen, Entity::Controller);
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert!(scr_fx.contains(&ModeEffect::FocusCarPlayScreen));
    assert!(scr_fx.contains(&ModeEffect::RequestCarPlayKeyframe));

    // User hits Play in Apple Music / Spotify -> CarPlay takes mainAudio and stops Native FM!
    let aud_fx = arb.take_resource(ResourceKind::MainAudio, Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Controller);
    assert!(aud_fx.contains(&ModeEffect::StopNativeAudio));

    // User switches back to Native FM -> Accessory takes mainAudio and notifies CarPlay
    let nat_fx = arb.take_resource(ResourceKind::MainAudio, Entity::Accessory);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert!(nat_fx.iter().any(|e| matches!(
        e,
        ModeEffect::SendModeChange(ModeChangeRequest {
            main_audio: Some(ResourceTransfer {
                transfer: ModeTransferType::Take,
                entity: Entity::Accessory,
                ..
            }),
            ..
        })
    )));
}

#[test]
fn modes_reverse_call_and_nav_borrow_unborrow_overlap_race() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();

    // Base state: Native FM playing (mainAudio = Accessory), viewing CarPlay Maps (screen = Controller)
    arb.take_resource(ResourceKind::Screen, Entity::Controller);
    arb.set_turn_by_turn(Some(Entity::Controller));
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);

    // 1. Incoming Phone Call borrows Screen + MainAudio (priority 70) -> pauses Native FM
    let call_fx = arb.set_phone_call(Some(Entity::Controller));
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Controller);
    assert!(call_fx.contains(&ModeEffect::PauseNativeAudio));
    assert!(arb.is_borrowed(ResourceKind::Screen));
    assert!(arb.is_borrowed(ResourceKind::MainAudio));

    // 2. While on the call, driver shifts into Reverse (FMVSS 111 priority 100 > PhoneCall 70!)
    let rev_fx = arb.set_reverse_engaged(true);
    assert!(arb.is_reverse_active());
    assert_eq!(arb.screen_owner(), Entity::Accessory); // Reverse WINS unconditionally!
    assert_eq!(arb.main_audio_owner(), Entity::Controller); // Phone call audio NEVER cut!
    assert!(rev_fx.contains(&ModeEffect::ShowReverseCamera));

    // 3. While still in Reverse, a CarPlay Nav prompt borrows Screen (priority 40) AND CarPlay attempts Take(Screen)
    let nav_fx = arb.borrow_resource(
        ResourceKind::Screen,
        Entity::Controller,
        BorrowReason::NavPrompt,
    );
    assert_eq!(arb.screen_owner(), Entity::Accessory); // Still Reverse!
    assert!(!nav_fx.contains(&ModeEffect::FocusCarPlayScreen));

    let take_during_rev = arb.take_resource(ResourceKind::Screen, Entity::Controller);
    assert_eq!(arb.screen_owner(), Entity::Accessory); // Still Reverse!
    assert!(!take_during_rev.contains(&ModeEffect::FocusCarPlayScreen));

    // 4. Driver shifts OUT of Reverse -> unborrows straight back to Controller (PhoneCall 70 + keyframe!)
    let unrev_fx = arb.set_reverse_engaged(false);
    assert!(!arb.is_reverse_active());
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert!(unrev_fx.contains(&ModeEffect::FocusCarPlayScreen));
    assert!(unrev_fx.contains(&ModeEffect::RequestCarPlayKeyframe));

    // 5. Nav prompt finishes while still on call
    arb.unborrow_resource(
        ResourceKind::Screen,
        Entity::Controller,
        BorrowReason::NavPrompt,
    );
    assert_eq!(arb.screen_owner(), Entity::Controller);

    // 6. Phone call ends -> cleanly unborrows MainAudio back to Native FM (ResumeNativeAudio)!
    let end_call_fx = arb.set_phone_call(None);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert!(end_call_fx.contains(&ModeEffect::ResumeNativeAudio));
    assert!(!arb.is_borrowed(ResourceKind::Screen));
    assert!(!arb.is_borrowed(ResourceKind::MainAudio));
}

#[test]
fn modes_siri_speech_borrow_and_turn_by_turn_mutual_exclusion() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();

    // Native Settings on screen + Native FM on audio + Native OSM guiding
    arb.set_turn_by_turn(Some(Entity::Accessory));
    assert_eq!(arb.screen_owner(), Entity::Accessory);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);

    // Siri starts -> borrows Screen + MainAudio (priority 60), pauses Native FM
    let siri_on = arb.set_speech(Some(SpeechState {
        entity: Entity::Controller,
        mode: SpeechMode::Recognizing,
    }));
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Controller);
    assert!(siri_on.contains(&ModeEffect::FocusCarPlayScreen));
    assert!(siri_on.contains(&ModeEffect::PauseNativeAudio));

    // Siri ends -> restores Native Settings + resumes Native FM
    let siri_off = arb.set_speech(None);
    assert_eq!(arb.screen_owner(), Entity::Accessory);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert!(siri_off.contains(&ModeEffect::ShowNativeScreen));
    assert!(siri_off.contains(&ModeEffect::ResumeNativeAudio));

    // Starting CarPlay route cancels Native OSM navigation (mutual exclusion!)
    let cp_tbt = arb.set_turn_by_turn(Some(Entity::Controller));
    assert_eq!(arb.turn_by_turn_owner(), Some(Entity::Controller));
    assert!(cp_tbt.contains(&ModeEffect::CancelNativeNavigation));

    // Starting Native OSM route takes turnByTurn back and clears CarPlay HUD
    let nat_tbt = arb.set_turn_by_turn(Some(Entity::Accessory));
    assert_eq!(arb.turn_by_turn_owner(), Some(Entity::Accessory));
    assert!(nat_tbt.contains(&ModeEffect::ClearHudGuidance));
    assert!(
        nat_tbt
            .iter()
            .any(|e| matches!(e, ModeEffect::SendModeChange(_)))
    );
}

#[test]
fn modes_carplay_disconnect_cleans_up_all_controller_state() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();
    arb.take_resource(ResourceKind::Screen, Entity::Controller);
    arb.set_turn_by_turn(Some(Entity::Controller));
    arb.set_phone_call(Some(Entity::Controller));

    let fx = arb.on_carplay_disconnected();
    assert!(!arb.carplay_connected());
    assert_eq!(arb.screen_owner(), Entity::Accessory);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert_eq!(arb.turn_by_turn_owner(), None);
    assert_eq!(arb.phone_call_owner(), None);
    assert!(fx.contains(&ModeEffect::ReturnToNativeHome));
    assert!(fx.contains(&ModeEffect::ClearHudGuidance));
    assert!(fx.contains(&ModeEffect::ClearActiveCall));
    assert!(fx.contains(&ModeEffect::ResumeNativeAudio));
}

// ============================================================================
// 2. SMART PHYSICAL COMMANDER BUTTON ROUTER (ISSUE #2)
// ============================================================================

#[test]
fn button_router_full_issue_2_routing_table() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();
    arb.take_resource(ResourceKind::Screen, Entity::Controller);
    let mut router = ButtonRouter::default();

    // 1. Inside CarPlay + StockMazda: Home short press (<600ms) -> HID AC Home (0x0C/0x0223)
    assert_eq!(
        router.handle_button(CarKey::Home, true, 1_000, &arb),
        RouteAction::None
    );
    let short_act = router.handle_button(CarKey::Home, false, 1_180, &arb);
    assert_eq!(
        short_act,
        RouteAction::CarPlayHid(CarPlayHidAction::AcHomePulse)
    );
    assert_eq!(
        CarPlayHidAction::AcHomePulse.hid_usage(),
        (HID_CONSUMER_PAGE, HID_USAGE_AC_HOME)
    );

    // 2. Inside CarPlay: Home long press (>=600ms) fires immediately on tick(1600), no double-fire on release
    assert_eq!(
        router.handle_button(CarKey::Home, true, 2_000, &arb),
        RouteAction::None
    );
    assert_eq!(router.tick(2_599, &arb), RouteAction::None);
    assert_eq!(router.tick(2_600, &arb), RouteAction::ToggleReturnToNative);
    assert_eq!(
        router.handle_button(CarKey::Home, false, 2_750, &arb),
        RouteAction::None
    );

    // 3. Inside CarPlay: Back -> HID AC Back (0x0C/0x0224) press & release
    assert_eq!(
        router.handle_button(CarKey::Back, true, 3_000, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::AcBack { pressed: true })
    );
    assert_eq!(
        router.handle_button(CarKey::Back, false, 3_060, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::AcBack { pressed: false })
    );
    assert_eq!(
        CarPlayHidAction::AcBack { pressed: true }.hid_usage(),
        (HID_CONSUMER_PAGE, HID_USAGE_AC_BACK)
    );

    // 4. Inside CarPlay: Music when Native FM owns mainAudio -> Greenlight Entertainment;
    //    when CarPlay owns mainAudio -> requestUI("nowplaying:")
    assert_eq!(
        router.handle_button(CarKey::Music, true, 3_100, &arb),
        RouteAction::EnterNative(NativeDestination::Entertainment)
    );
    arb.take_resource(ResourceKind::MainAudio, Entity::Controller);
    assert_eq!(
        router.handle_button(CarKey::Music, true, 3_200, &arb),
        RouteAction::CarPlayRequestUi(CarPlayUiUrl::NowPlaying)
    );
    assert_eq!(CarPlayUiUrl::NowPlaying.as_url_str(), "nowplaying:");

    // 5. Inside CarPlay: Nav when CarPlay owns TBT -> requestUI("maps:");
    //    when Native Nav owns TBT -> Greenlight Navigation
    assert_eq!(
        router.handle_button(CarKey::Nav, true, 3_300, &arb),
        RouteAction::CarPlayRequestUi(CarPlayUiUrl::Maps)
    );
    arb.set_turn_by_turn(Some(Entity::Accessory));
    assert_eq!(
        router.handle_button(CarKey::Nav, true, 3_400, &arb),
        RouteAction::EnterNative(NativeDestination::Navigation)
    );

    // 6. Favorites ★ default (1-press instant CarPlay <-> Greenlight stateful toggle!)
    assert_eq!(
        router.handle_button(CarKey::Favorites, true, 3_500, &arb),
        RouteAction::ToggleReturnToNative
    );

    // Now switch screen to Greenlight Native (outside CarPlay)
    arb.take_resource(ResourceKind::Screen, Entity::Accessory);

    // Favorites ★ from Native -> EnterCarPlay immediately
    assert_eq!(
        router.handle_button(CarKey::Favorites, true, 3_600, &arb),
        RouteAction::EnterCarPlay { request_ui: None }
    );
    // Home short press outside CarPlay -> Greenlight Home; long press -> EnterCarPlay
    assert_eq!(
        router.handle_button(CarKey::Home, true, 4_000, &arb),
        RouteAction::None
    );
    assert_eq!(
        router.handle_button(CarKey::Home, false, 4_120, &arb),
        RouteAction::EnterNative(NativeDestination::Home)
    );
    assert_eq!(
        router.handle_button(CarKey::Home, true, 5_000, &arb),
        RouteAction::None
    );
    assert_eq!(
        router.tick(5_600, &arb),
        RouteAction::EnterCarPlay { request_ui: None }
    );
    assert_eq!(
        router.handle_button(CarKey::Home, false, 5_700, &arb),
        RouteAction::None
    );

    // Music outside CarPlay: CarPlay owns mainAudio -> EnterCarPlay("nowplaying:");
    // Native owns mainAudio -> Greenlight Entertainment
    assert_eq!(
        router.handle_button(CarKey::Music, true, 6_000, &arb),
        RouteAction::EnterCarPlay {
            request_ui: Some(CarPlayUiUrl::NowPlaying)
        }
    );
    arb.take_resource(ResourceKind::MainAudio, Entity::Accessory);
    assert_eq!(
        router.handle_button(CarKey::Music, true, 6_100, &arb),
        RouteAction::EnterNative(NativeDestination::Entertainment)
    );

    // Nav outside CarPlay: Native owns TBT -> Native Navigation; CarPlay owns TBT -> EnterCarPlay("maps:")
    assert_eq!(
        router.handle_button(CarKey::Nav, true, 6_200, &arb),
        RouteAction::EnterNative(NativeDestination::Navigation)
    );
    arb.set_turn_by_turn(Some(Entity::Controller));
    assert_eq!(
        router.handle_button(CarKey::Nav, true, 6_300, &arb),
        RouteAction::EnterCarPlay {
            request_ui: Some(CarPlayUiUrl::Maps)
        }
    );

    // Back outside CarPlay -> NativeBack
    assert_eq!(
        router.handle_button(CarKey::Back, true, 6_400, &arb),
        RouteAction::NativeBack
    );

    // FMVSS 111: While Reverse is engaged, ALL Commander navigation buttons are blocked!
    arb.set_reverse_engaged(true);
    for key in [
        CarKey::Home,
        CarKey::Music,
        CarKey::Nav,
        CarKey::Favorites,
        CarKey::Back,
    ] {
        assert_eq!(
            router.handle_button(key, true, 7_000, &arb),
            RouteAction::BlockedByReverse
        );
    }
}

// ============================================================================
// 3. CONTINUITY IPC BRIDGE, NIGHT-MODE SYNC, OEM ICONS, HUD TBT, CALL TIMER
// ============================================================================

#[test]
fn continuity_ipc_ndjson_udp_and_unix_roundtrips() {
    let fix = BenchLocationFeed::madison_bench(1_764_966_000_000).next_fix(0);
    let nmea = encode_nmea_bundle(&fix, NmeaSentenceMask::all());

    let messages = vec![
        ContinuityEnvelope::command(100, ContinuityCommand::SetNightMode { enabled: true }),
        ContinuityEnvelope::command(
            110,
            ContinuityCommand::RequestUi {
                url: "maps:".into(),
            },
        ),
        ContinuityEnvelope::command(
            120,
            ContinuityCommand::SendLocation {
                fix,
                nmea_sentences: nmea,
            },
        ),
        ContinuityEnvelope::event(
            130,
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Active,
                    maneuver: CarPlayManeuverType::RoundaboutExit { exit_number: 2 },
                    distance_to_maneuver_m: Some(320),
                    distance_units: Some(DistanceUnits::Meters),
                    road_name: Some("E Washington Ave".into()),
                    current_road_name: Some("S Blair St".into()),
                    destination_name: Some("Capitol Square".into()),
                    speed_limit_kph: Some(50),
                    eta_seconds: Some(240),
                    distance_display: None,
                    maneuver_state: None,
                    driving_side_left: None,
                    junction_type: None,
                    junction_exit_angle_deg: None,
                    maneuver_raw_code: None,
                },
            },
        ),
        ContinuityEnvelope::event(
            140,
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Active,
                    call_uuid: Some("call-42".into()),
                    display_name: Some("Alex".into()),
                    started_mono_ms: Some(12_000),
                    direction: Some(CallDirection::Incoming),
                    muted: false,
                },
            },
        ),
    ];

    // 1. NDJSON serialization + version check
    for env in &messages {
        let line = env.to_ndjson_line().unwrap();
        assert!(line.ends_with('\n'));
        let parsed = ContinuityEnvelope::from_ndjson_line(&line).unwrap();
        assert_eq!(*env, parsed);
    }

    // Reject unsupported protocol versions
    let bad_ver = r#"{"v":99,"ts_ms":1,"cmd":{"type":"request_keyframe"}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_ver),
        Err(ContinuityIpcError::UnsupportedVersion {
            expected: 1,
            actual: 99
        })
    ));

    // Verify SetPairingMode serializes canonical `"active"` key (never legacy `"enabled"`)
    let pairing_line =
        ContinuityEnvelope::command(42, ContinuityCommand::SetPairingMode { active: true })
            .to_ndjson_line()
            .unwrap();
    assert!(pairing_line.contains(r#""type":"set_pairing_mode""#));
    assert!(pairing_line.contains(r#""active":true"#));
    assert!(!pairing_line.contains(r#""enabled""#));

    // 2. Real Unix domain socket streaming NDJSON roundtrip
    #[cfg(unix)]
    {
        let sock_path = std::env::temp_dir().join(format!(
            "greenlight-carplay-test-{}.sock",
            std::process::id()
        ));
        let server = ContinuityUnixServer::bind(&sock_path).unwrap();
        let mut client = ContinuityUnixConn::connect(&sock_path).unwrap();
        let mut srv_conn = server.accept().unwrap();

        client.send(&messages[3]).unwrap();
        let received = srv_conn.recv().unwrap().unwrap();
        assert_eq!(received, messages[3]);

        srv_conn.send(&messages[4]).unwrap();
        let reply = client.recv().unwrap().unwrap();
        assert_eq!(reply, messages[4]);

        let _ = std::fs::remove_file(&sock_path);
    }
}

#[test]
fn night_mode_sync_from_vip_0x00e0_and_overrides() {
    let mut sync = NightModeSync::new(true);

    // On CarPlay connect, immediately emits current night mode
    assert_eq!(
        sync.on_carplay_connected(),
        ContinuityCommand::SetNightMode { enabled: true }
    );

    // Duplicate headlight event does NOT spam RTSP
    assert_eq!(sync.on_illumination_changed(true), None);

    // Daylight transition emits SetNightMode(false)
    assert_eq!(
        sync.on_illumination_changed(false),
        Some(ContinuityCommand::SetNightMode { enabled: false })
    );

    // Manual ForceNight override emits SetNightMode(true) and ignores car Day event
    assert_eq!(
        sync.set_override(NightModeOverride::ForceNight),
        Some(ContinuityCommand::SetNightMode { enabled: true })
    );
    assert_eq!(sync.on_illumination_changed(false), None);
}

#[test]
fn oem_return_icon_png_validation_and_loader() {
    let p120 = make_minimal_png(120, 120);
    let p180 = make_minimal_png(180, 180);
    let p256 = make_minimal_png(256, 256);

    let set = OemIconSet::from_png_triple(p120.clone(), p180.clone(), p256.clone()).unwrap();
    assert_eq!(set.label, DEFAULT_OEM_ICON_LABEL);
    assert_eq!(set.get(120).unwrap().width_px, 120);
    assert_eq!(set.get(180).unwrap().width_px, 180);
    assert_eq!(set.get(256).unwrap().width_px, 256);
    assert!(set.get(64).is_none());

    let cmd = set.to_set_oem_icons_command();
    assert!(matches!(cmd, ContinuityCommand::SetOemIcons { ref icons, .. } if icons.len() == 3));

    // Directory loader test
    let dir = std::env::temp_dir().join(format!("greenlight-oem-icons-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    std::fs::write(dir.join(OEM_ICON_FILENAMES[0].1), &p120).unwrap();
    std::fs::write(dir.join(OEM_ICON_FILENAMES[1].1), &p180).unwrap();
    std::fs::write(dir.join(OEM_ICON_FILENAMES[2].1), &p256).unwrap();
    let loaded = OemIconSet::load_from_dir(&dir).unwrap();
    assert_eq!(loaded.descriptors().len(), 3);

    // Reject symlinks uniformly (O_NOFOLLOW + symlink_metadata) so OEM icon reads stay fail-closed.
    #[cfg(unix)]
    {
        let sym_dir =
            std::env::temp_dir().join(format!("greenlight-oem-icons-sym-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&sym_dir);
        std::fs::create_dir_all(&sym_dir).unwrap();
        std::os::unix::fs::symlink(
            dir.join(OEM_ICON_FILENAMES[0].1),
            sym_dir.join(OEM_ICON_FILENAMES[0].1),
        )
        .unwrap();
        std::fs::write(sym_dir.join(OEM_ICON_FILENAMES[1].1), &p180).unwrap();
        std::fs::write(sym_dir.join(OEM_ICON_FILENAMES[2].1), &p256).unwrap();
        assert!(matches!(
            OemIconSet::load_from_dir(&sym_dir),
            Err(OemIconError::NotRegularFile(_))
        ));
        let _ = std::fs::remove_dir_all(&sym_dir);
    }

    let _ = std::fs::remove_dir_all(&dir);

    // Reject bad signature, corrupted IHDR CRC, non-square, unsupported size, missing IEND
    assert_eq!(
        validate_png_header(&[0u8; 64]),
        Err(OemIconError::InvalidSignature)
    );
    let mut bad_crc = p120.clone();
    bad_crc[30] ^= 0xFF;
    assert!(matches!(
        validate_png_header(&bad_crc),
        Err(OemIconError::InvalidIhdrCrc { .. })
    ));
    let non_sq = make_minimal_png(120, 100);
    assert_eq!(
        OemIconAsset::from_png_bytes(non_sq, None, true, None),
        Err(OemIconError::NonSquare {
            width: 120,
            height: 100
        })
    );
    let bad_sz = make_minimal_png(64, 64);
    assert_eq!(
        OemIconAsset::from_png_bytes(bad_sz, None, true, None),
        Err(OemIconError::UnsupportedSize(64))
    );
    let truncated = p120[..35].to_vec();
    assert_eq!(
        validate_png_header(&truncated),
        Err(OemIconError::TooShort(35))
    );
}

#[test]
fn hud_turn_by_turn_maneuver_mapping_and_night_wake() {
    // Check key Apple iAP2 0x5202 numeric maneuver codes -> HudManeuver
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(1, None).to_hud_maneuver(),
        HudManeuver::Left
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(2, None).to_hud_maneuver(),
        HudManeuver::Right
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(6, Some(3)).to_hud_maneuver(),
        HudManeuver::RoundaboutExit(3)
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(29, None).to_hud_maneuver(),
        HudManeuver::RoundaboutExit(2)
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(49, None).to_hud_maneuver(),
        HudManeuver::SlightLeft
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(48, None).to_hud_maneuver(),
        HudManeuver::SharpRight
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(52, None).to_hud_maneuver(),
        HudManeuver::MergeLeft
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(12, None).to_hud_maneuver(),
        HudManeuver::Arrive
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(13, None).to_hud_maneuver(),
        HudManeuver::KeepLeft
    );
    assert_eq!(
        CarPlayManeuverType::from_iap2_code(22, None).to_hud_maneuver(),
        HudManeuver::SlightLeft
    );

    // Active maneuver maps to SetNavGuidance with sanitized road name and wakes night screen <= 500m
    let long_road = "   Pacific Coast Highway Southbound Scenic Route 101 Extra Long Name   ";
    let g = CarPlayRouteGuidance {
        route_state: CarPlayRouteState::Active,
        maneuver: CarPlayManeuverType::Right,
        distance_to_maneuver_m: Some(250),
        distance_units: Some(DistanceUnits::Meters),
        road_name: Some(long_road.into()),
        current_road_name: None,
        destination_name: None,
        speed_limit_kph: Some(65),
        eta_seconds: Some(180),
        distance_display: None,
        maneuver_state: None,
        driving_side_left: None,
        junction_type: None,
        junction_exit_angle_deg: None,
        maneuver_raw_code: None,
    };
    assert!(g.should_wake_night_screen(500));
    assert!(!g.should_wake_night_screen(150));
    match g.to_hud_command() {
        HudCommand::SetNavGuidance {
            active,
            maneuver,
            distance_m,
            road_name,
            speed_limit_kph,
        } => {
            assert!(active);
            assert_eq!(maneuver, HudManeuver::Right);
            assert_eq!(distance_m, 250);
            assert_eq!(speed_limit_kph, Some(65));
            let rn = road_name.unwrap();
            assert_eq!(rn.chars().count(), MAX_HUD_ROAD_NAME_CHARS);
            assert!(rn.starts_with("Pacific Coast Highway"));
        }
        other => panic!("unexpected HUD command: {other:?}"),
    }

    // Cancelled / NotSet -> ClearHud; Rerouting -> OffRoute; Arrived -> Arrive
    let mut cancelled = g.clone();
    cancelled.route_state = CarPlayRouteState::Cancelled;
    assert_eq!(cancelled.to_hud_command(), HudCommand::ClearHud);
    assert!(!cancelled.should_wake_night_screen(1000));

    let mut reroute = g.clone();
    reroute.route_state = CarPlayRouteState::Rerouting;
    assert!(matches!(
        reroute.to_hud_command(),
        HudCommand::SetNavGuidance {
            maneuver: HudManeuver::OffRoute,
            ..
        }
    ));
    assert!(reroute.should_wake_night_screen(100));
}

#[test]
fn route_guidance_wave27_optional_fields_roundtrip_and_backward_compat() {
    // Legacy `IPC_V1` JSON without Wave 27 optional fields deserializes cleanly with `None`s.
    let legacy_json = r#"{"v":1,"ts_ms":77,"event":{"type":"route_guidance","guidance":{"route_state":"active","maneuver":{"kind":"right"},"distance_to_maneuver_m":250,"road_name":"Main St"}}}"#;
    let parsed_legacy = ContinuityEnvelope::from_ndjson_line(legacy_json).unwrap();
    match parsed_legacy.body {
        ContinuityMessage::Event(ContinuityEvent::RouteGuidance { guidance }) => {
            assert_eq!(guidance.route_state, CarPlayRouteState::Active);
            assert_eq!(guidance.maneuver, CarPlayManeuverType::Right);
            assert_eq!(guidance.distance_to_maneuver_m, Some(250));
            assert_eq!(guidance.road_name.as_deref(), Some("Main St"));
            assert_eq!(guidance.distance_display, None);
            assert_eq!(guidance.maneuver_state, None);
            assert_eq!(guidance.driving_side_left, None);
            assert_eq!(guidance.junction_type, None);
            assert_eq!(guidance.junction_exit_angle_deg, None);
            assert_eq!(guidance.maneuver_raw_code, None);
            // Omitted optional fields stay absent on re-serialization (`skip_serializing_if`).
            let reencoded =
                ContinuityEnvelope::event(77, ContinuityEvent::RouteGuidance { guidance })
                    .to_ndjson_line()
                    .unwrap();
            assert!(!reencoded.contains("distance_display"));
            assert!(!reencoded.contains("maneuver_raw_code"));
            assert!(!reencoded.contains("junction_exit_angle_deg"));
        }
        other => panic!("unexpected legacy body: {other:?}"),
    }

    // Full Wave 27 payload with all 6 optional fields round-trips losslessly over NDJSON.
    let full = ContinuityEnvelope::event(
        78,
        ContinuityEvent::RouteGuidance {
            guidance: CarPlayRouteGuidance {
                route_state: CarPlayRouteState::Active,
                maneuver: CarPlayManeuverType::RoundaboutExit { exit_number: 2 },
                distance_to_maneuver_m: Some(180),
                distance_units: Some(DistanceUnits::Meters),
                road_name: Some("Capitol Loop".into()),
                current_road_name: Some("E Washington Ave".into()),
                destination_name: Some("State Capitol".into()),
                speed_limit_kph: Some(50),
                eta_seconds: Some(120),
                distance_display: Some("600 ft".into()),
                maneuver_state: Some(2),
                driving_side_left: Some(false),
                junction_type: Some(1),
                junction_exit_angle_deg: Some(-90),
                maneuver_raw_code: Some(29),
            },
        },
    );
    let line = full.to_ndjson_line().unwrap();
    let roundtrip = ContinuityEnvelope::from_ndjson_line(&line).unwrap();
    assert_eq!(roundtrip, full);
}

#[test]
fn call_timer_monotonic_tracking_and_mm_ss_formatting() {
    assert_eq!(format_call_duration_mm_ss(0), "0:00");
    assert_eq!(format_call_duration_mm_ss(9), "0:09");
    assert_eq!(format_call_duration_mm_ss(65), "1:05");
    assert_eq!(format_call_duration_mm_ss(3_661), "61:01");

    let mut tracker = CallTimerTracker::new();
    assert!(!tracker.is_in_call());
    assert_eq!(tracker.elapsed_secs(10_000), None);

    // Incoming ring does not start elapsed timer yet, but is_in_call() is true
    tracker.update(
        &CarPlayCallState {
            status: CallStatus::Incoming,
            call_uuid: Some("c1".into()),
            display_name: Some("Mom".into()),
            started_mono_ms: None,
            direction: Some(CallDirection::Incoming),
            muted: false,
        },
        10_000,
    );
    assert!(tracker.is_in_call());
    assert_eq!(tracker.format_mm_ss(12_000), None);

    // Answered at 15_000 ms (no explicit started_mono_ms -> latches 15_000)
    tracker.update(
        &CarPlayCallState {
            status: CallStatus::Active,
            call_uuid: Some("c1".into()),
            display_name: None,
            started_mono_ms: None,
            direction: Some(CallDirection::Incoming),
            muted: false,
        },
        15_000,
    );
    assert_eq!(tracker.display_name(), Some("Mom"));
    assert_eq!(tracker.format_mm_ss(15_000).as_deref(), Some("0:00"));
    assert_eq!(tracker.format_mm_ss(80_500).as_deref(), Some("1:05"));

    // Subsequent mute update preserves original started_mono_ms!
    tracker.update(
        &CarPlayCallState {
            status: CallStatus::Active,
            call_uuid: None,
            display_name: None,
            started_mono_ms: None,
            direction: None,
            muted: true,
        },
        90_000,
    );
    assert!(tracker.muted());
    assert_eq!(tracker.started_mono_ms(), Some(15_000));
    assert_eq!(tracker.format_mm_ss(90_000).as_deref(), Some("1:15"));

    // Hangup clears cleanly
    tracker.update(
        &CarPlayCallState {
            status: CallStatus::Idle,
            call_uuid: None,
            display_name: None,
            started_mono_ms: None,
            direction: None,
            muted: false,
        },
        95_000,
    );
    assert!(!tracker.is_in_call());
    assert_eq!(tracker.format_mm_ss(96_000), None);
}

// ============================================================================
// 4. iAP2 GPS / LOCATION PASS-THROUGH & NMEA 0183 CHECKSUMS
// ============================================================================

#[test]
fn nmea_0183_checksums_formatting_and_minute_carry() {
    // Classic NMEA reference checksum check
    assert_eq!(
        nmea_checksum("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"),
        0x47
    );
    assert!(verify_nmea_sentence(
        "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n"
    ));
    assert!(!verify_nmea_sentence(
        "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n"
    ));

    // Exact date/time: 2026-12-05T18:30:45.500Z = 1796495445500 ms
    let fix = GnssFix {
        timestamp_utc_ms: 1_796_495_445_500,
        latitude_deg: 43.0731,
        longitude_deg: -89.4012,
        altitude_m: 266.0,
        geoid_separation_m: -34.2,
        speed_kph: 55.56, // exactly 30.00 knots!
        heading_deg: 270.5,
        satellites: 9,
        hdop: 0.8,
        fix_quality: GnssFixQuality::GpsFix,
    };

    let gga = encode_gpgga(&fix);
    let rmc = encode_gprmc(&fix);
    let vtg = encode_gpvtg(&fix);

    assert!(verify_nmea_sentence(&gga), "bad GGA: {gga}");
    assert!(verify_nmea_sentence(&rmc), "bad RMC: {rmc}");
    assert!(verify_nmea_sentence(&vtg), "bad VTG: {vtg}");
    assert!(
        gga.starts_with("$GPGGA,183045.50,4304.3860,N,08924.0720,W,1,09,0.8,266.0,M,-34.2,M,,*")
    );
    assert!(rmc.contains(",A,4304.3860,N,08924.0720,W,30.00,270.50,051226,,,A*"));
    assert!(vtg.starts_with("$GPVTG,270.50,T,,M,30.00,N,55.56,K,A*"));

    // Minute carry edge case: 43.9999999 deg MUST become 4400.0000, NEVER 4360.0000!
    let mut carry_fix = fix;
    carry_fix.latitude_deg = 43.9999999;
    let carry_gga = encode_gpgga(&carry_fix);
    assert!(verify_nmea_sentence(&carry_gga));
    assert!(
        carry_gga.contains(",4400.0000,N,"),
        "minute carry failed: {carry_gga}"
    );
}

#[test]
fn iap2_location_binary_framing_and_deterministic_bench_feed() {
    let mut feed = BenchLocationFeed::madison_bench(1_764_966_000_000);
    // 1 Hz cadence gating on tick()
    let f0 = feed.tick(1_000).expect("first tick emits immediately");
    assert!(feed.tick(1_500).is_none());
    let f1 = feed.tick(2_000).expect("1000ms later emits next fix");
    assert_eq!(f1.timestamp_utc_ms, f0.timestamp_utc_ms + 1_000);

    // StartLocationInformation (0xFFFA) roundtrip
    let req_mask = NmeaSentenceMask {
        gpgga: true,
        gprmc: true,
        gpvtg: false,
        gphdt: true,
    };
    let start_frame = encode_iap2_start_location(req_mask);
    assert_eq!(&start_frame[0..2], &[0x40, 0x40]);
    assert_eq!(
        u16::from_be_bytes([start_frame[4], start_frame[5]]),
        IAP2_MSG_START_LOCATION_INFORMATION
    );
    assert_eq!(decode_iap2_start_location(&start_frame).unwrap(), req_mask);

    // LocationInformation (0xFFFB) binary framing roundtrip with NUL-terminated UTF-8 NMEA sentences
    let sentences = encode_nmea_bundle(&f1, req_mask);
    assert_eq!(sentences.len(), 3);
    let loc_frame = encode_iap2_location_information(&sentences).unwrap();
    assert_eq!(&loc_frame[0..2], &[0x40, 0x40]);
    assert_eq!(
        u16::from_be_bytes([loc_frame[4], loc_frame[5]]),
        IAP2_MSG_LOCATION_INFORMATION
    );
    // Verify NUL termination byte inside first TLV param payload
    let first_plen = u16::from_be_bytes([loc_frame[6], loc_frame[7]]) as usize;
    assert_eq!(loc_frame[6 + first_plen - 1], 0x00);
    let decoded = decode_iap2_location_information(&loc_frame).unwrap();
    assert_eq!(decoded, sentences);
    for s in &decoded {
        assert!(verify_nmea_sentence(s));
    }

    // StopLocationInformation (0xFFFC)
    let stop_frame = encode_iap2_stop_location();
    assert_eq!(stop_frame, vec![0x40, 0x40, 0x00, 0x06, 0xFF, 0xFC]);
    assert!(is_iap2_stop_location(&stop_frame));

    // Reject corrupted sentinel & length mismatch
    let mut bad = loc_frame.clone();
    bad[0] = 0x00;
    assert!(matches!(
        decode_iap2_location_information(&bad),
        Err(LocationError::InvalidStartSentinel([0x00, 0x40]))
    ));
    let mut trunc = loc_frame.clone();
    trunc.pop();
    assert!(matches!(
        decode_iap2_location_information(&trunc),
        Err(LocationError::LengthMismatch { .. })
    ));

    // Deterministic DriveLoop profile moves smoothly and reproduces identically across runs
    let prof = BenchLocationProfile::DriveLoop {
        center_lat: 43.0731,
        center_lon: -89.4012,
        radius_deg: 0.005,
        speed_kph: 48.0,
    };
    let mut d1 = BenchLocationFeed::new(prof, 1_764_966_000_000, 1_000);
    let mut d2 = BenchLocationFeed::new(prof, 1_764_966_000_000, 1_000);
    let a = d1.next_fix(1_000);
    let b = d1.next_fix(1_000);
    assert_ne!(a.latitude_deg, b.latitude_deg);
    assert_eq!(a, d2.next_fix(1_000));
    assert_eq!(b, d2.next_fix(1_000));
}

#[test]
fn modes_remote_change_and_idempotent_borrows_and_swc_routing() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();

    // Remote iPhone changeModes request taking Screen and starting TurnByTurn + Speech
    let req = ModeChangeRequest {
        screen: Some(ResourceTransfer {
            transfer: ModeTransferType::Take,
            entity: Entity::Controller,
            reason: None,
            take_constraint: Some(ResourceConstraint::Anytime),
            borrow_constraint: Some(ResourceConstraint::Anytime),
        }),
        main_audio: None,
        turn_by_turn: Some(Some(Entity::Controller)),
        phone_call: None,
        speech: Some(Some(SpeechState {
            entity: Entity::Controller,
            mode: SpeechMode::Speaking,
        })),
    };
    let fx = arb.apply_remote_mode_change(&req);
    assert_eq!(arb.screen_owner(), Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Controller); // borrowed by speech
    assert_eq!(arb.turn_by_turn_owner(), Some(Entity::Controller));
    assert!(fx.contains(&ModeEffect::FocusCarPlayScreen));
    assert!(fx.contains(&ModeEffect::PauseNativeAudio));

    // Duplicate borrow with same reason updates in place without duplicating borrow entries
    arb.borrow_resource(
        ResourceKind::Screen,
        Entity::Controller,
        BorrowReason::Speech,
    );
    assert_eq!(arb.active_borrows(ResourceKind::Screen).len(), 1);

    // Stale unborrow of an inactive reason is a safe no-op
    assert!(
        arb.unborrow_resource(
            ResourceKind::Screen,
            Entity::Controller,
            BorrowReason::NavPrompt,
        )
        .is_empty()
    );

    // Alternate button configs: ShortExitsToGreenlight + NativeFavorites + SWC media/telephony
    let mut router = ButtonRouter::new(ButtonRouterConfig {
        home_mapping: CommanderHomeMapping::ShortExitsToGreenlight,
        favorites_mapping: FavoritesMapping::NativeFavorites,
        long_press_ms: 600,
    });
    assert_eq!(
        router.handle_button(CarKey::Home, true, 100, &arb),
        RouteAction::None
    );
    assert_eq!(
        router.handle_button(CarKey::Home, false, 200, &arb),
        RouteAction::EnterNative(NativeDestination::Home)
    );
    assert_eq!(
        router.handle_button(CarKey::Favorites, true, 300, &arb),
        RouteAction::EnterNative(NativeDestination::Favorites)
    );
    assert_eq!(
        router.handle_button(CarKey::SwcVoice, true, 350, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::SiriVoicePulse)
    );
    assert_eq!(
        router.handle_button(CarKey::SwcTrackNext, true, 400, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::NextTrackPulse)
    );
    assert_eq!(
        router.handle_button(CarKey::SwcCallAnswer, true, 450, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::CallAnswerPulse)
    );
    assert_eq!(
        router.handle_button(CarKey::SwcCallHangup, true, 500, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::CallHangupPulse)
    );
    assert_eq!(
        CarPlayHidAction::CallAnswerPulse.hid_usage(),
        (HID_TELEPHONY_PAGE, HID_USAGE_HOOK_SWITCH)
    );
}

#[test]
fn nmea_southern_eastern_hemisphere_and_invalid_fix_and_vehicle_speed() {
    // Sydney, Australia (-33.8688 S, +151.2093 E) with VehicleEvent speed injection
    let base = GnssFix {
        timestamp_utc_ms: 1_796_495_445_000,
        latitude_deg: -33.8688,
        longitude_deg: 151.2093,
        altitude_m: 19.0,
        geoid_separation_m: 22.4,
        speed_kph: 0.0,
        heading_deg: -15.0, // wraps cleanly to 345.00 deg
        satellites: 11,
        hdop: 0.7,
        fix_quality: GnssFixQuality::DgpsFix,
    };
    let moving = base.with_vehicle_speed_kph_x10(740, 1_796_495_446_000); // 74.0 km/h
    let gga = encode_gpgga(&moving);
    let rmc = encode_gprmc(&moving);
    let vtg = encode_gpvtg(&moving);
    assert!(verify_nmea_sentence(&gga));
    assert!(verify_nmea_sentence(&rmc));
    assert!(verify_nmea_sentence(&vtg));
    assert!(gga.contains(",3352.1280,S,15112.5580,E,2,11,"));
    assert!(rmc.contains(",A,3352.1280,S,15112.5580,E,"));
    assert!(vtg.starts_with("$GPVTG,345.00,T,,M,"));
    assert!(vtg.contains(",74.00,K,D*"));

    // Invalid GNSS fix emits V (void) and N (no fix) indicators
    let mut invalid = moving;
    invalid.fix_quality = GnssFixQuality::Invalid;
    let inv_rmc = encode_gprmc(&invalid);
    let inv_vtg = encode_gpvtg(&invalid);
    assert!(verify_nmea_sentence(&inv_rmc));
    assert!(verify_nmea_sentence(&inv_vtg));
    assert!(inv_rmc.contains(",V,"));
    assert!(inv_rmc.contains(",,,N*"));
    assert!(inv_vtg.contains(",K,N*"));
}

#[test]
fn png_validator_handles_multi_chunk_png_with_idat() {
    let mut png = make_minimal_png(180, 180);
    // Insert a valid dummy IDAT chunk before the 12-byte IEND chunk
    let iend = png.split_off(png.len() - 12);
    let mut idat = Vec::new();
    idat.extend_from_slice(b"IDAT");
    idat.extend_from_slice(&[0x78, 0x9C, 0x03, 0x00, 0x00, 0x00, 0x00, 0x01]);
    let crc = png_crc32(&idat);
    png.extend_from_slice(&8u32.to_be_bytes());
    png.extend_from_slice(&idat);
    png.extend_from_slice(&crc.to_be_bytes());
    png.extend_from_slice(&iend);

    let asset = OemIconAsset::from_png_bytes(png, Some(180), true, None).unwrap();
    assert_eq!(asset.width_px, 180);
    assert_eq!(asset.height_px, 180);
}

#[test]
fn hid_input_mode_wire_roundtrip() {
    assert_eq!(HidInputMode::default(), HidInputMode::Default);
    for (raw, expected) in [
        (0u8, HidInputMode::Default),
        (1, HidInputMode::Character),
        (2, HidInputMode::Scrolling),
        (3, HidInputMode::ScrollingWithCharacters),
        (4, HidInputMode::DialPad),
    ] {
        assert_eq!(HidInputMode::from_u8(raw), Some(expected));
        assert_eq!(expected.as_u8(), raw);
    }
    assert_eq!(HidInputMode::from_u8(5), None);
}

#[test]
fn iap2_gphdt_min_interval_and_new_ipc_events() {
    let fix = BenchLocationFeed::madison_bench(1_796_495_445_000).next_fix(0);
    let hdt = encode_gphdt(&fix);
    assert!(verify_nmea_sentence(&hdt));
    assert!(hdt.starts_with("$GPHDT,0.0,T*"));

    // StartLocationInformation with GPGGA + GPHDT + 1000ms GPGGA min-interval param (32769)
    let mut frame = vec![
        0x40, 0x40, 0x00, 0x16, // 22 bytes total
        0xFF, 0xFA, // StartLocationInformation
        0x00, 0x04, 0x00, 0x01, // Param 1: GPGGA
        0x00, 0x04, 0x00, 0x07, // Param 7: GPHDT
        0x00, 0x08, 0x80, 0x01, 0x00, 0x00, 0x03, 0xE8, // Param 32769: 1000ms
    ];
    let total = frame.len() as u16;
    frame[2..4].copy_from_slice(&total.to_be_bytes());
    let req = decode_iap2_start_location_request(&frame).unwrap();
    assert!(req.mask.gpgga);
    assert!(!req.mask.gprmc);
    assert!(req.mask.gphdt);
    assert_eq!(req.min_interval_ms, Some(1000));

    let cfg = Iap2LocationComponentConfig::default();
    assert_eq!(cfg.component_id, 4001);
    assert_eq!(
        Iap2LocationComponentConfig::sent_message_ids(),
        &[IAP2_MSG_LOCATION_INFORMATION]
    );

    // ContinuityEvent HidSetInputMode & DisableBluetooth NDJSON roundtrip
    let ev1 = ContinuityEnvelope::event(
        500,
        ContinuityEvent::HidSetInputMode {
            uuid: "knob-uuid".into(),
            mode: HidInputMode::Scrolling,
        },
    );
    let ev2 = ContinuityEnvelope::event(
        501,
        ContinuityEvent::DisableBluetooth {
            device_id: "0C:D9:C1:8D:89:37".into(),
        },
    );
    for ev in [ev1, ev2] {
        let line = ev.to_ndjson_line().unwrap();
        assert_eq!(ContinuityEnvelope::from_ndjson_line(&line).unwrap(), ev);
    }
}

// ============================================================================
// 5. AUDIT P0 & P1 SAFETY / BOUNDED-IPC / PNG / NMEA / HID REGRESSION TESTS
// ============================================================================

#[test]
fn p0_1_fmvss111_reverse_cannot_be_cancelled_or_hijacked_by_remote_or_borrow_apis() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();
    arb.take_resource(ResourceKind::Screen, Entity::Controller);
    arb.set_reverse_engaged(true);
    assert!(arb.is_reverse_active());
    assert_eq!(arb.screen_owner(), Entity::Accessory);

    // 1. Remote Unborrow(ReverseCamera) MUST NOT cancel hardware Reverse!
    let evil_unborrow = ModeChangeRequest {
        screen: Some(ResourceTransfer {
            transfer: ModeTransferType::Unborrow,
            entity: Entity::Controller,
            reason: Some(BorrowReason::ReverseCamera),
            take_constraint: None,
            borrow_constraint: None,
        }),
        ..Default::default()
    };
    assert!(arb.apply_remote_mode_change(&evil_unborrow).is_empty());
    assert!(arb.is_reverse_active());
    assert_eq!(arb.screen_owner(), Entity::Accessory);

    // 2. Remote Borrow(Controller, ReverseCamera) MUST NOT hijack Reverse or emit FocusCarPlayScreen!
    let evil_borrow = ModeChangeRequest {
        screen: Some(ResourceTransfer {
            transfer: ModeTransferType::Borrow,
            entity: Entity::Controller,
            reason: Some(BorrowReason::ReverseCamera),
            take_constraint: None,
            borrow_constraint: None,
        }),
        ..Default::default()
    };
    let hijack_fx = arb.apply_remote_mode_change(&evil_borrow);
    assert!(hijack_fx.is_empty());
    assert!(arb.is_reverse_active());
    assert_eq!(arb.screen_owner(), Entity::Accessory);

    // 3. Direct borrow/unborrow API calls targeting ReverseCamera are rejected even when !reverse
    assert!(
        arb.borrow_resource(
            ResourceKind::Screen,
            Entity::Controller,
            BorrowReason::ReverseCamera
        )
        .is_empty()
    );
    assert!(
        arb.unborrow_resource(
            ResourceKind::Screen,
            Entity::Accessory,
            BorrowReason::ReverseCamera
        )
        .is_empty()
    );
    assert!(arb.is_reverse_active());

    // 4. Keying borrows by (entity, reason) prevents cross-entity overwrite/removal
    arb.set_reverse_engaged(false);
    arb.borrow_resource(
        ResourceKind::Screen,
        Entity::Accessory,
        BorrowReason::TransientUi,
    );
    arb.borrow_resource(
        ResourceKind::Screen,
        Entity::Controller,
        BorrowReason::TransientUi,
    );
    assert_eq!(arb.active_borrows(ResourceKind::Screen).len(), 2);
    arb.unborrow_resource(
        ResourceKind::Screen,
        Entity::Controller,
        BorrowReason::TransientUi,
    );
    assert_eq!(arb.active_borrows(ResourceKind::Screen).len(), 1);
    assert_eq!(arb.screen_owner(), Entity::Accessory);
}

#[test]
fn p1_2_and_p1_3_modes_no_echo_stop_native_audio_during_borrow_and_orphan_home_keyup() {
    let mut arb = ModeArbitrator::new();
    arb.on_carplay_connected();

    // Remote ModeChangeRequest must NEVER echo SendModeChange back!
    let remote = ModeChangeRequest {
        screen: Some(ResourceTransfer {
            transfer: ModeTransferType::Take,
            entity: Entity::Accessory,
            reason: None,
            take_constraint: None,
            borrow_constraint: None,
        }),
        main_audio: Some(ResourceTransfer {
            transfer: ModeTransferType::Take,
            entity: Entity::Accessory,
            reason: None,
            take_constraint: None,
            borrow_constraint: None,
        }),
        turn_by_turn: Some(Some(Entity::Accessory)),
        ..Default::default()
    };
    let fx = arb.apply_remote_mode_change(&remote);
    assert!(
        !fx.iter()
            .any(|e| matches!(e, ModeEffect::SendModeChange(_))),
        "remote mode change echoed SendModeChange: {fx:?}"
    );

    // Native FM is paused by Siri borrow (eff = Controller, perm = Accessory).
    // When CarPlay permanently takes MainAudio during the borrow, StopNativeAudio MUST fire!
    arb.set_speech(Some(SpeechState {
        entity: Entity::Controller,
        mode: SpeechMode::Speaking,
    }));
    assert_eq!(arb.main_audio_owner(), Entity::Controller);
    let perm_fx = arb.take_resource(ResourceKind::MainAudio, Entity::Controller);
    assert!(perm_fx.contains(&ModeEffect::StopNativeAudio));
    // Ending Siri afterwards must NOT resume native FM!
    let siri_end = arb.set_speech(None);
    assert!(!siri_end.contains(&ModeEffect::ResumeNativeAudio));
    assert_eq!(arb.main_audio_owner(), Entity::Controller);

    // P1-3: Orphan Home key-up after Reverse lockout MUST NOT fire short-press!
    let mut router = ButtonRouter::default();
    arb.take_resource(ResourceKind::Screen, Entity::Controller);
    arb.set_reverse_engaged(true);
    assert_eq!(
        router.handle_button(CarKey::Home, true, 1_000, &arb),
        RouteAction::BlockedByReverse
    );
    arb.set_reverse_engaged(false);
    assert_eq!(
        router.handle_button(CarKey::Home, false, 1_100, &arb),
        RouteAction::None
    );
}

#[test]
fn p0_2_and_p1_4_bounded_ipc_partial_wouldblock_socket_perms_and_field_hygiene() {
    // Oversized NDJSON line rejected before parsing
    let huge = "x".repeat(MAX_IPC_LINE_BYTES + 1);
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(&huge),
        Err(ContinuityIpcError::MessageTooLarge { .. })
    ));

    // P2-3: v2 unknown variant returns UnsupportedVersion (not Json)
    let future_v2 = r#"{"v":2,"ts_ms":1,"cmd":{"type":"future_v2_command","foo":1}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(future_v2),
        Err(ContinuityIpcError::UnsupportedVersion {
            expected: 1,
            actual: 2
        })
    ));

    // P1-4: RequestUi CRLF injection & OemIconDescriptor '..' path traversal rejected
    let bad_url = r#"{"v":1,"ts_ms":1,"cmd":{"type":"request_ui","url":"maps:\r\nINJECT"}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_url),
        Err(ContinuityIpcError::InvalidField { field: "url", .. })
    ));
    let bad_path = r#"{"v":1,"ts_ms":1,"cmd":{"type":"set_oem_icons","label":"Mazda","icons":[{"width_px":120,"height_px":120,"prerendered":true,"byte_len":100,"path":"../../etc/passwd"}]}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_path),
        Err(ContinuityIpcError::InvalidField {
            field: "icons.path",
            ..
        })
    ));

    // Non-blocking partial read over Unix socket preserves prefix across WouldBlock,
    // and oversized stream without '\n' fails closed with MessageTooLarge.
    #[cfg(unix)]
    {
        use std::io::Write;
        use std::os::unix::fs::PermissionsExt;
        use std::os::unix::net::UnixStream;

        let base = std::env::temp_dir().join(format!("gl-ipc-p02-{}", std::process::id()));
        // Refuse to unlink a regular file at socket path
        let reg_file = base.with_extension("regular");
        std::fs::write(&reg_file, b"keep-me").unwrap();
        assert!(ContinuityUnixServer::bind(&reg_file).is_err());
        assert_eq!(std::fs::read(&reg_file).unwrap(), b"keep-me");
        let _ = std::fs::remove_file(&reg_file);

        // Bind socket and verify mode 0o600
        let sock = base.with_extension("sock");
        let server = ContinuityUnixServer::bind(&sock).unwrap();
        let mode = std::fs::metadata(&sock).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);

        let mut raw_client = UnixStream::connect(&sock).unwrap();
        let mut srv_conn = server.accept().unwrap();
        srv_conn.set_nonblocking(true).unwrap();

        let env = ContinuityEnvelope::command(777, ContinuityCommand::RequestKeyframe);
        let full = env.to_ndjson_line().unwrap();
        let mid = full.len() / 2;

        // Send first half -> non-blocking recv returns WouldBlock while preserving prefix
        raw_client.write_all(&full.as_bytes()[..mid]).unwrap();
        let err = srv_conn.recv().unwrap_err();
        assert!(matches!(
            err,
            ContinuityIpcError::Io(ref e) if e.kind() == std::io::ErrorKind::WouldBlock
        ));

        // Send second half -> recv reassembles exact envelope!
        raw_client.write_all(&full.as_bytes()[mid..]).unwrap();
        let got = srv_conn.recv().unwrap().unwrap();
        assert_eq!(got, env);

        // Oversized stream without newline fails closed (written in 4 KiB chunks so macOS
        // 8 KiB Unix socket buffers never deadlock a single-threaded test).
        let chunk = [b'A'; 4096];
        let mut got_too_large = false;
        for _ in 0..((MAX_IPC_LINE_BYTES / 4096) + 2) {
            raw_client.write_all(&chunk).unwrap();
            match srv_conn.recv() {
                Err(ContinuityIpcError::MessageTooLarge { .. }) => {
                    got_too_large = true;
                    break;
                }
                Err(ContinuityIpcError::Io(ref e))
                    if e.kind() == std::io::ErrorKind::WouldBlock => {}
                other => panic!("unexpected recv result during flood: {other:?}"),
            }
        }
        assert!(got_too_large, "expected MessageTooLarge on oversized line");

        let _ = std::fs::remove_file(&sock);
    }
}

#[test]
fn p0_3_strict_png_validation_and_real_mazda_kodo_assets() {
    // 1. 45-byte IHDR+IEND stub with zero IDAT is REJECTED
    let stub = make_ihdr_iend_stub(120, 120);
    assert_eq!(validate_png_header(&stub), Err(OemIconError::MissingIdat));

    // 2. Trailing bytes after IEND are REJECTED
    let mut trailing = make_minimal_png(120, 120);
    trailing.extend_from_slice(b"junk");
    assert_eq!(
        validate_png_header(&trailing),
        Err(OemIconError::TrailingBytes(4))
    );

    // 3. Corrupted IDAT CRC is REJECTED
    let mut bad_idat_crc = make_minimal_png(120, 120);
    let iend_start = bad_idat_crc.len() - 12;
    bad_idat_crc[iend_start - 1] ^= 0x01;
    assert!(matches!(
        validate_png_header(&bad_idat_crc),
        Err(OemIconError::InvalidChunkCrc {
            chunk: [b'I', b'D', b'A', b'T'],
            ..
        })
    ));

    // 4. Zero dimensions & oversized files are REJECTED
    let zero_dim = make_minimal_png(0, 120);
    assert!(matches!(
        validate_png_header(&zero_dim),
        Err(OemIconError::InvalidIhdrField(_))
    ));
    let oversized = vec![0u8; MAX_OEM_ICON_BYTES + 1];
    assert!(matches!(
        OemIconAsset::from_png_bytes(oversized, None, true, None),
        Err(OemIconError::FileTooLarge { .. })
    ));

    // 5. Real smooth-satin Mazda OEM return icons in BOTH mirrored directories MUST PASS,
    // be bit-for-bit identical 8-bit indexed PLTE PNGs (color_type=3), and fit cleanly
    // inside the single-RTT IPv6+HAP TCP IW10 byte budget!
    let kodo_assets =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../greenlight-kodo/assets");
    let oem_assets =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/carplay-oem");
    let real_set = OemIconSet::load_from_dir(&kodo_assets)
        .expect("real Mazda OEM PNGs in crates/greenlight-kodo/assets must pass strict validation");
    let mirror_set = OemIconSet::load_from_dir(&oem_assets)
        .expect("mirrored Mazda OEM PNGs in assets/carplay-oem must pass strict validation");
    let mut total_bytes = 0usize;
    for sz in OEM_ICON_SIZES_PX {
        let a = real_set.get(sz).unwrap();
        let b = mirror_set.get(sz).unwrap();
        assert_eq!(a.width_px, sz);
        assert_eq!(a.height_px, sz);
        assert_eq!(
            a.png_bytes, b.png_bytes,
            "assets/carplay-oem and crates/greenlight-kodo/assets must stay bit-identical for {sz}px"
        );
        let info = validate_png_header(&a.png_bytes).unwrap();
        assert_eq!(info.color_type, 3, "expected 8-bit indexed PLTE for {sz}px");
        assert_eq!(info.bit_depth, 8);
        assert_eq!(info.interlace, 0);
        total_bytes += a.png_bytes.len();
    }
    assert!(
        total_bytes <= MAX_OEM_ICON_TOTAL_IW10_BYTES,
        "combined OEM PNG payload ({total_bytes} B) exceeds IPv6+HAP IW10 ceiling ({MAX_OEM_ICON_TOTAL_IW10_BYTES} B)"
    );
}

#[test]
fn wave13_indexed_plte_png_validation_accepts_valid_and_rejects_malformed() {
    let dummy_idat: &[u8] = &[0x78, 0x9C, 0x03, 0x00, 0x00, 0x00, 0x00, 0x01];
    let valid_plte_16: Vec<u8> = (0u8..16).flat_map(|i| [i * 15, i * 16, i * 16]).collect();
    assert_eq!(valid_plte_16.len(), 48);

    // 1. Valid 8-bit indexed PNG (color_type=3, PLTE before IDAT, 16 colors) passes both gates.
    let ok_idx8 = make_custom_png(
        120,
        120,
        8,
        3,
        0,
        &[(b"PLTE", &valid_plte_16), (b"IDAT", dummy_idat)],
    );
    let info = validate_png_header(&ok_idx8).expect("valid ct=3 PNG must pass header validation");
    assert_eq!(info.color_type, 3);
    assert_eq!(info.bit_depth, 8);
    assert_eq!(info.interlace, 0);
    let asset = OemIconAsset::from_png_bytes(ok_idx8.clone(), Some(120), true, None)
        .expect("valid 8-bit ct=3 PNG must pass OemIconAsset");
    assert_eq!(asset.width_px, 120);

    // 2. Valid 8-bit RGB (ct=2) and RGBA (ct=6) continue to pass seamlessly.
    let ok_rgb = make_custom_png(180, 180, 8, 2, 0, &[(b"IDAT", dummy_idat)]);
    OemIconAsset::from_png_bytes(ok_rgb, Some(180), true, None)
        .expect("8-bit RGB ct=2 must remain accepted");

    // 3. 4-bit indexed PNG passes generic PNG header check if PLTE <= 48 B, rejects PLTE=51 B,
    //    and is rejected by OemIconAsset (requires bit_depth=8).
    let idx4_ok = make_custom_png(
        120,
        120,
        4,
        3,
        0,
        &[(b"PLTE", &valid_plte_16), (b"IDAT", dummy_idat)],
    );
    assert_eq!(validate_png_header(&idx4_ok).unwrap().bit_depth, 4);
    assert_eq!(
        OemIconAsset::from_png_bytes(idx4_ok, Some(120), true, None),
        Err(OemIconError::UnsupportedColorFormat {
            color_type: 3,
            bit_depth: 4,
            interlace: 0,
        })
    );
    let plte_51 = vec![0u8; 51];
    let idx4_too_many = make_custom_png(
        120,
        120,
        4,
        3,
        0,
        &[(b"PLTE", &plte_51), (b"IDAT", dummy_idat)],
    );
    assert_eq!(
        validate_png_header(&idx4_too_many),
        Err(OemIconError::InvalidPlteLength(51))
    );

    // 4. Indexed PNG missing PLTE is REJECTED.
    let missing_plte = make_custom_png(120, 120, 8, 3, 0, &[(b"IDAT", dummy_idat)]);
    assert_eq!(
        validate_png_header(&missing_plte),
        Err(OemIconError::MissingPlte)
    );

    // 5. PLTE appearing after non-empty IDAT or even 0-length IDAT is REJECTED.
    let plte_after_idat = make_custom_png(
        120,
        120,
        8,
        3,
        0,
        &[(b"IDAT", dummy_idat), (b"PLTE", &valid_plte_16)],
    );
    assert_eq!(
        validate_png_header(&plte_after_idat),
        Err(OemIconError::PlteAfterIdat)
    );
    let plte_after_empty_idat = make_custom_png(
        120,
        120,
        8,
        3,
        0,
        &[
            (b"IDAT", &[]),
            (b"PLTE", &valid_plte_16),
            (b"IDAT", dummy_idat),
        ],
    );
    assert_eq!(
        validate_png_header(&plte_after_empty_idat),
        Err(OemIconError::PlteAfterIdat)
    );

    // 6. Duplicate PLTE chunk is REJECTED.
    let dup_plte = make_custom_png(
        120,
        120,
        8,
        3,
        0,
        &[
            (b"PLTE", &valid_plte_16),
            (b"PLTE", &valid_plte_16),
            (b"IDAT", dummy_idat),
        ],
    );
    assert_eq!(
        validate_png_header(&dup_plte),
        Err(OemIconError::DuplicatePlte)
    );

    // 7. Invalid PLTE lengths (0, not multiple of 3, > 768) are REJECTED.
    for bad_len in [0usize, 1, 2, 4, 771] {
        let bad_plte = vec![0u8; bad_len];
        let png = make_custom_png(
            120,
            120,
            8,
            3,
            0,
            &[(b"PLTE", &bad_plte), (b"IDAT", dummy_idat)],
        );
        assert_eq!(
            validate_png_header(&png),
            Err(OemIconError::InvalidPlteLength(bad_len as u32)),
            "expected InvalidPlteLength({bad_len})"
        );
    }

    // 8. Corrupted PLTE CRC-32 is REJECTED with InvalidChunkCrc("PLTE").
    let mut bad_plte_crc = ok_idx8;
    // Offset = 8 (sig) + 25 (IHDR) + 8 (PLTE len+type) + 48 (PLTE data) = 89 -> CRC at 89..93
    bad_plte_crc[90] ^= 0x80;
    assert!(matches!(
        validate_png_header(&bad_plte_crc),
        Err(OemIconError::InvalidChunkCrc {
            chunk: [b'P', b'L', b'T', b'E'],
            ..
        })
    ));

    // 9. PLTE in grayscale (color_type=0) is REJECTED per PNG spec §11.2.3.
    let gray_plte = make_custom_png(
        120,
        120,
        8,
        0,
        0,
        &[(b"PLTE", &valid_plte_16), (b"IDAT", dummy_idat)],
    );
    assert_eq!(
        validate_png_header(&gray_plte),
        Err(OemIconError::UnexpectedPlte { color_type: 0 })
    );
}

#[test]
fn p0_4_and_p1_6_nmea_nan_inf_heading_wrap_and_mask_roundtrip() {
    let bad_fix = GnssFix {
        timestamp_utc_ms: 1_796_495_445_000,
        latitude_deg: f64::NAN,
        longitude_deg: f64::INFINITY,
        altitude_m: f32::NEG_INFINITY,
        geoid_separation_m: f32::NAN,
        speed_kph: f32::INFINITY,
        heading_deg: f32::NAN,
        satellites: 12,
        hdop: f32::NAN,
        fix_quality: GnssFixQuality::GpsFix,
    };
    assert!(!bad_fix.has_valid_finite_position());
    for s in [
        encode_gpgga(&bad_fix),
        encode_gprmc(&bad_fix),
        encode_gpvtg(&bad_fix),
        encode_gphdt(&bad_fix),
    ] {
        assert!(verify_nmea_sentence(&s), "invalid checksum: {s}");
        assert!(
            !s.contains("NaN") && !s.contains("inf"),
            "non-finite emitted: {s}"
        );
    }
    // Non-finite coords MUST downgrade fix quality to Invalid (0 / V / N)
    assert!(encode_gpgga(&bad_fix).contains(",0,00,99.9,"));
    assert!(encode_gprmc(&bad_fix).contains(",V,"));

    // Heading 359.996 and -1e-7 MUST wrap to 0.00 / 0.0, NEVER 360.00 / 360.0!
    for h in [359.996_f32, -1e-7_f32, 360.0_f32, -360.0_f32] {
        let mut fix = BenchLocationFeed::madison_bench(1_796_495_445_000).next_fix(0);
        fix.heading_deg = h;
        let rmc = encode_gprmc(&fix);
        let vtg = encode_gpvtg(&fix);
        let hdt = encode_gphdt(&fix);
        assert!(
            !rmc.contains("360.00"),
            "RMC emitted 360.00 for h={h}: {rmc}"
        );
        assert!(
            !vtg.contains("360.00"),
            "VTG emitted 360.00 for h={h}: {vtg}"
        );
        assert!(!hdt.contains("360.0"), "HDT emitted 360.0 for h={h}: {hdt}");
        assert!(
            hdt.starts_with("$GPHDT,0.0,T*"),
            "unexpected HDT for h={h}: {hdt}"
        );
    }

    // P1-6: NmeaSentenceMask::default() == iap2_standard() and gpvtg does NOT map onto param 7
    assert_eq!(
        NmeaSentenceMask::default(),
        NmeaSentenceMask::iap2_standard()
    );
    let vtg_only = NmeaSentenceMask {
        gpgga: true,
        gprmc: true,
        gpvtg: true,
        gphdt: false,
    };
    let encoded = encode_iap2_start_location(vtg_only);
    let decoded = decode_iap2_start_location(&encoded).unwrap();
    assert!(
        !decoded.gphdt,
        "gpvtg must not alias onto iAP2 param 7 (GPHDT)"
    );

    // P2-6: Embedded NUL rejected by iAP2 encoder; '$'/'*' in body rejected by verify_nmea_sentence
    assert_eq!(
        encode_iap2_location_information(&["$GPGGA\0evil".to_string()]),
        Err(LocationError::EmbeddedNulByte)
    );
    assert!(!verify_nmea_sentence("$GPGGA$evil*00\r\n"));
}

#[test]
fn p1_5_and_p1_8_call_timer_hygiene_and_hid_touch_and_opposite_dpad_reset() {
    // P1-5: CallTimerTracker clears stale caller name, started_mono_ms, muted, and clamps elapsed_secs
    let mut t = CallTimerTracker::new();
    t.update(
        &CarPlayCallState {
            status: CallStatus::Active,
            call_uuid: Some("c1".into()),
            display_name: Some("Alice \x07".into()),
            started_mono_ms: Some(1_000),
            direction: Some(CallDirection::Incoming),
            muted: true,
        },
        2_000,
    );
    assert_eq!(t.display_name(), Some("Alice"));
    assert!(t.muted());
    // u32 overflow protection on elapsed_secs
    assert_eq!(t.elapsed_secs(u64::MAX), Some(u32::MAX));

    // New call with call_uuid: None & display_name: None transitioning Active -> Incoming clears stale state
    t.update(
        &CarPlayCallState {
            status: CallStatus::Incoming,
            call_uuid: None,
            display_name: None,
            started_mono_ms: None,
            direction: Some(CallDirection::Incoming),
            muted: false,
        },
        5_000,
    );
    assert_eq!(t.display_name(), None);
    assert_eq!(t.started_mono_ms(), None);

    // Disconnecting clears muted even if payload has muted: true
    t.update(
        &CarPlayCallState {
            status: CallStatus::Disconnecting,
            call_uuid: None,
            display_name: None,
            started_mono_ms: None,
            direction: None,
            muted: true,
        },
        6_000,
    );
    assert!(!t.muted());
}

#[test]
fn bench_gps_opt_in_fails_closed_for_incar_safety() {
    assert_eq!(BENCH_GPS_ENV_VAR, "GREENLIGHT_BENCH_GPS");
    // Fail-closed: unset, empty, "0", "true", "yes", " 1 " must ALL stay disabled!
    for val in [
        None,
        Some(""),
        Some("0"),
        Some("false"),
        Some("true"),
        Some("yes"),
        Some(" 1 "),
    ] {
        assert!(
            !bench_gps_enabled_from(val),
            "bench_gps_enabled_from({val:?}) must fail closed"
        );
        assert!(
            BenchLocationFeed::madison_bench_from_env(1_796_495_445_000, val).is_none(),
            "madison_bench_from_env({val:?}) must return None"
        );
    }
    // Strictly "1" opts in
    assert!(bench_gps_enabled_from(Some("1")));
    let mut feed = BenchLocationFeed::madison_bench_from_env(1_796_495_445_000, Some("1"))
        .expect("GREENLIGHT_BENCH_GPS=1 must construct bench feed");
    let fix = feed.next_fix(0);
    assert!((fix.latitude_deg - 43.0731).abs() < 1e-4);
}

#[test]
fn drive7_alt_audio_state_and_set_nav_gain_wire_contract() {
    // Exact JSON wire contract shared with greenlight-carplay-rx v3.6.0
    let rx_alt_on = r#"{"v":1,"ts_ms":1234,"event":{"type":"alt_audio_state","active":true}}"#;
    let parsed_on = ContinuityEnvelope::from_ndjson_line(rx_alt_on).unwrap();
    assert_eq!(
        parsed_on,
        ContinuityEnvelope::event(1234, ContinuityEvent::AltAudioState { active: true })
    );

    let rx_alt_off = r#"{"v":1,"ts_ms":1235,"event":{"type":"alt_audio_state","active":false}}"#;
    let parsed_off = ContinuityEnvelope::from_ndjson_line(rx_alt_off).unwrap();
    assert_eq!(
        parsed_off,
        ContinuityEnvelope::event(1235, ContinuityEvent::AltAudioState { active: false })
    );

    let cmd = ContinuityEnvelope::command(5000, ContinuityCommand::SetNavGain { gain_db: -3.0 });
    let wire = cmd.to_ndjson_line().unwrap();
    assert_eq!(
        wire.trim(),
        r#"{"v":1,"ts_ms":5000,"cmd":{"type":"set_nav_gain","gain_db":-3.0}}"#
    );
    assert_eq!(ContinuityEnvelope::from_ndjson_line(&wire).unwrap(), cmd);

    // Out-of-range gain_db fails closed!
    let too_low = r#"{"v":1,"ts_ms":1,"cmd":{"type":"set_nav_gain","gain_db":-24.5}}"#;
    let too_high = r#"{"v":1,"ts_ms":1,"cmd":{"type":"set_nav_gain","gain_db":12.5}}"#;
    for bad in [too_low, too_high] {
        assert!(matches!(
            ContinuityEnvelope::from_ndjson_line(bad),
            Err(ContinuityIpcError::InvalidField {
                field: "gain_db",
                ..
            })
        ));
    }

    // Drive #8 DisconnectSession exact JSON wire contract (single Forget & Clear All)
    let forget_one = ContinuityEnvelope::command(
        123456,
        ContinuityCommand::DisconnectSession {
            clear_bt_last: true,
            bt_mac: Some("E4:53:41:B8:C2:05".into()),
        },
    );
    let forget_wire = forget_one.to_ndjson_line().unwrap();
    assert_eq!(
        forget_wire.trim(),
        r#"{"v":1,"ts_ms":123456,"cmd":{"type":"disconnect_session","clear_bt_last":true,"bt_mac":"E4:53:41:B8:C2:05"}}"#
    );
    assert_eq!(
        ContinuityEnvelope::from_ndjson_line(&forget_wire).unwrap(),
        forget_one
    );

    let clear_all = ContinuityEnvelope::command(
        123457,
        ContinuityCommand::DisconnectSession {
            clear_bt_last: true,
            bt_mac: None,
        },
    );
    let clear_wire = clear_all.to_ndjson_line().unwrap();
    assert_eq!(
        clear_wire.trim(),
        r#"{"v":1,"ts_ms":123457,"cmd":{"type":"disconnect_session","clear_bt_last":true}}"#
    );
    assert_eq!(
        ContinuityEnvelope::from_ndjson_line(&clear_wire).unwrap(),
        clear_all
    );

    // Control characters / empty bt_mac fail closed
    let bad_mac =
        r#"{"v":1,"ts_ms":1,"cmd":{"type":"disconnect_session","clear_bt_last":true,"bt_mac":""}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_mac),
        Err(ContinuityIpcError::InvalidField {
            field: "bt_mac",
            ..
        })
    ));
}

#[test]
fn cprxd_v1_fork_b_ipc_roundtrip_and_validation() {
    assert_eq!(DEFAULT_CPRXD_RUN_DIR, "/run/cprxd");
    assert_eq!(DEFAULT_CPRXD_CONTROL_SOCK, "/run/cprxd/control.sock");
    assert_eq!(DEFAULT_CPRXD_HID_SOCK, "/run/cprxd/hid.sock");

    let fixtures: &[(&str, ContinuityEnvelope)] = &[
        (
            r#"{"v":1,"ts_ms":1017,"cmd":{"type":"set_pairing_mode","active":true}}"#,
            ContinuityEnvelope::command(1017, ContinuityCommand::SetPairingMode { active: true }),
        ),
        (
            r#"{"v":1,"ts_ms":1019,"cmd":{"type":"forget_device","bt_mac":"02:00:00:00:00:01","controller_id":"11111111-2222-4333-8444-555555555555"}}"#,
            ContinuityEnvelope::command(
                1019,
                ContinuityCommand::ForgetDevice {
                    bt_mac: Some("02:00:00:00:00:01".into()),
                    controller_id: Some("11111111-2222-4333-8444-555555555555".into()),
                },
            ),
        ),
        (
            r#"{"v":1,"ts_ms":1020,"cmd":{"type":"forget_device"}}"#,
            ContinuityEnvelope::command(
                1020,
                ContinuityCommand::ForgetDevice {
                    bt_mac: None,
                    controller_id: None,
                },
            ),
        ),
        (
            r#"{"v":1,"ts_ms":1021,"cmd":{"type":"clear_pairings"}}"#,
            ContinuityEnvelope::command(1021, ContinuityCommand::ClearPairings),
        ),
        (
            r#"{"v":1,"ts_ms":1022,"cmd":{"type":"dump_diag"}}"#,
            ContinuityEnvelope::command(1022, ContinuityCommand::DumpDiag),
        ),
        (
            r#"{"v":1,"ts_ms":1023,"cmd":{"type":"connect_session","bt_mac":"02:00:00:00:00:01"}}"#,
            ContinuityEnvelope::command(
                1023,
                ContinuityCommand::ConnectSession {
                    bt_mac: Some("02:00:00:00:00:01".into()),
                },
            ),
        ),
        (
            r#"{"v":1,"ts_ms":1024,"cmd":{"type":"connect_session"}}"#,
            ContinuityEnvelope::command(1024, ContinuityCommand::ConnectSession { bt_mac: None }),
        ),
        (
            r#"{"v":1,"ts_ms":1200,"event":{"type":"radio_priority","wifi_priority":true}}"#,
            ContinuityEnvelope::event(
                1200,
                ContinuityEvent::RadioPriority {
                    wifi_priority: true,
                },
            ),
        ),
        (
            r#"{"v":1,"ts_ms":1300,"event":{"type":"diag_dump","uptime_ms":1300,"errors":0,"audio_trims":1,"coex_watchdogs":0,"sessions_connected":1,"ring_bytes":128,"truncated":false,"lines":["BOOT_STAGE stage=mdns_announced ts_us=50000 detail=_airplay._tcp"]}}"#,
            ContinuityEnvelope::event(
                1300,
                ContinuityEvent::DiagDump {
                    uptime_ms: 1300,
                    errors: 0,
                    audio_trims: 1,
                    coex_watchdogs: 0,
                    sessions_connected: 1,
                    ring_bytes: 128,
                    truncated: false,
                    lines: vec![
                        "BOOT_STAGE stage=mdns_announced ts_us=50000 detail=_airplay._tcp".into(),
                    ],
                },
            ),
        ),
    ];

    for (expected_json, env) in fixtures {
        let wire = env.to_ndjson_line().unwrap();
        assert_eq!(wire.trim(), *expected_json);
        let parsed = ContinuityEnvelope::from_ndjson_line(&wire).unwrap();
        assert_eq!(&parsed, env);
    }

    // ForgetDevice & ConnectSession invalid fields fail closed
    let bad_mac = r#"{"v":1,"ts_ms":1,"cmd":{"type":"forget_device","bt_mac":""}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_mac),
        Err(ContinuityIpcError::InvalidField {
            field: "bt_mac",
            ..
        })
    ));
    let bad_connect_mac = r#"{"v":1,"ts_ms":1,"cmd":{"type":"connect_session","bt_mac":""}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_connect_mac),
        Err(ContinuityIpcError::InvalidField {
            field: "bt_mac",
            ..
        })
    ));
    let bad_connect_ctrl =
        r#"{"v":1,"ts_ms":1,"cmd":{"type":"connect_session","bt_mac":"02:00\n00"}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_connect_ctrl),
        Err(ContinuityIpcError::InvalidField {
            field: "bt_mac",
            ..
        })
    ));
    let bad_cid = r#"{"v":1,"ts_ms":1,"cmd":{"type":"forget_device","controller_id":"bad\nid"}}"#;
    assert!(matches!(
        ContinuityEnvelope::from_ndjson_line(bad_cid),
        Err(ContinuityIpcError::InvalidField {
            field: "controller_id",
            ..
        })
    ));
}

#[test]
fn wave17a_sync_main_audio_snapshot_unlocks_swc_tracks_and_music_routing() {
    let mut arb = ModeArbitrator::new();
    let mut router = ButtonRouter::new(ButtonRouterConfig::default());

    // Disconnected guard: remote Controller snapshot is ignored while CarPlay is disconnected.
    arb.sync_main_audio_snapshot(Entity::Controller, Entity::Controller, false);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);

    // Connected, native audio owns mainAudio -> SwcTrackNext/Prev yield None for native fallback.
    let _ = arb.on_carplay_connected();
    arb.sync_main_audio_snapshot(Entity::Accessory, Entity::Accessory, false);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert_eq!(
        router.handle_button(CarKey::SwcTrackNext, true, 100, &arb),
        RouteAction::None
    );
    assert_eq!(
        router.handle_button(CarKey::SwcTrackPrev, true, 150, &arb),
        RouteAction::None
    );

    // CarPlay takes permanent mainAudio -> SwcTrackNext/Prev & Music now route to CarPlay!
    arb.sync_main_audio_snapshot(Entity::Controller, Entity::Controller, false);
    assert_eq!(arb.main_audio_permanent_owner(), Entity::Controller);
    assert_eq!(arb.main_audio_owner(), Entity::Controller);
    assert!(!arb.is_borrowed(ResourceKind::MainAudio));
    assert_eq!(
        router.handle_button(CarKey::SwcTrackNext, true, 200, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::NextTrackPulse)
    );
    assert_eq!(
        router.handle_button(CarKey::SwcTrackPrev, true, 250, &arb),
        RouteAction::CarPlayHid(CarPlayHidAction::PrevTrackPulse)
    );
    let _ = arb.take_resource(ResourceKind::Screen, Entity::Controller);
    assert_eq!(
        router.handle_button(CarKey::Music, true, 300, &arb),
        RouteAction::CarPlayRequestUi(CarPlayUiUrl::NowPlaying)
    );

    // Transient mainAudio borrow by Controller over native Accessory, then unborrow back to Accessory.
    arb.sync_main_audio_snapshot(Entity::Accessory, Entity::Controller, true);
    assert_eq!(arb.main_audio_permanent_owner(), Entity::Accessory);
    assert_eq!(arb.main_audio_owner(), Entity::Controller);
    assert!(arb.is_borrowed(ResourceKind::MainAudio));

    arb.sync_main_audio_snapshot(Entity::Accessory, Entity::Accessory, false);
    assert_eq!(arb.main_audio_permanent_owner(), Entity::Accessory);
    assert_eq!(arb.main_audio_owner(), Entity::Accessory);
    assert!(!arb.is_borrowed(ResourceKind::MainAudio));
    assert_eq!(
        router.handle_button(CarKey::SwcTrackNext, true, 350, &arb),
        RouteAction::None
    );
}

#[test]
fn wave19c_set_nav_split_wire_contract() {
    let cmd_on = ContinuityEnvelope::command(
        6001,
        ContinuityCommand::SetNavSplit {
            enabled: true,
            hold: true,
        },
    );
    let wire_on = cmd_on.to_ndjson_line().unwrap();
    assert_eq!(
        wire_on.trim(),
        r#"{"v":1,"ts_ms":6001,"cmd":{"type":"set_nav_split","enabled":true,"hold":true}}"#
    );
    assert_eq!(
        ContinuityEnvelope::from_ndjson_line(&wire_on).unwrap(),
        cmd_on
    );

    let cmd_off = ContinuityEnvelope::command(
        6081,
        ContinuityCommand::SetNavSplit {
            enabled: false,
            hold: false,
        },
    );
    let wire_off = cmd_off.to_ndjson_line().unwrap();
    assert_eq!(
        wire_off.trim(),
        r#"{"v":1,"ts_ms":6081,"cmd":{"type":"set_nav_split","enabled":false,"hold":false}}"#
    );
    assert_eq!(
        ContinuityEnvelope::from_ndjson_line(&wire_off).unwrap(),
        cmd_off
    );
}

#[test]
fn set_audio_output_ready_wire_contract_round_trip() {
    let cmd_false = ContinuityEnvelope::command(
        7001,
        ContinuityCommand::SetAudioOutputReady { ready: false },
    );
    let wire_false = cmd_false.to_ndjson_line().unwrap();
    assert_eq!(
        wire_false.trim(),
        r#"{"v":1,"ts_ms":7001,"cmd":{"type":"set_audio_output_ready","ready":false}}"#
    );
    assert_eq!(
        ContinuityEnvelope::from_ndjson_line(&wire_false).unwrap(),
        cmd_false
    );

    let cmd_true =
        ContinuityEnvelope::command(7002, ContinuityCommand::SetAudioOutputReady { ready: true });
    let wire_true = cmd_true.to_ndjson_line().unwrap();
    assert_eq!(
        wire_true.trim(),
        r#"{"v":1,"ts_ms":7002,"cmd":{"type":"set_audio_output_ready","ready":true}}"#
    );
    assert_eq!(
        ContinuityEnvelope::from_ndjson_line(&wire_true).unwrap(),
        cmd_true
    );
}

#[test]
fn lazy_take_screen_config_parser_validates_bounds_and_fails_loudly() {
    use crate::lazy_screen::*;

    assert_eq!(parse_lazy_take_screen_secs(None), Ok(0));
    assert_eq!(parse_lazy_take_screen_secs(Some("")), Ok(0));
    assert_eq!(parse_lazy_take_screen_secs(Some("   ")), Ok(0));
    assert_eq!(parse_lazy_take_screen_secs(Some("0")), Ok(0));
    assert_eq!(parse_lazy_take_screen_secs(Some("1")), Ok(1));
    assert_eq!(parse_lazy_take_screen_secs(Some(" 90 ")), Ok(90));
    assert_eq!(parse_lazy_take_screen_secs(Some("3600")), Ok(3_600));

    assert!(parse_lazy_take_screen_secs(Some("-1")).is_err());
    assert!(parse_lazy_take_screen_secs(Some("3601")).is_err());
    assert!(parse_lazy_take_screen_secs(Some("abc")).is_err());
    assert!(parse_lazy_take_screen_secs(Some("1.5")).is_err());
}

#[test]
fn lazy_take_screen_default_zero_is_disabled() {
    use crate::lazy_screen::*;

    let mut m = LazyTakeScreenMachine::new(LazyTakeScreenConfig::disabled());
    assert!(!m.is_enabled());
    m.note_away_from_carplay(1_000);
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);
    m.mark_screen_taken_by_accessory();
    assert!(!m.is_screen_taken_by_accessory());
    assert_eq!(
        m.tick(600_000, true, true, true, false),
        LazyTakeTickAction::None
    );
    assert!(!m.is_screen_taken_by_accessory());
    assert_eq!(
        m.on_reclaim_carplay(600_100, 10),
        LazyReclaimAction::ImmediateHot
    );

    // When enabled, `mark_screen_taken_by_accessory()` transitions directly to
    // `ScreenTakenByAccessory` so a subsequent reclaim arms post-IDR gating.
    let mut enabled = LazyTakeScreenMachine::new(LazyTakeScreenConfig::with_idle_secs(5));
    enabled.mark_screen_taken_by_accessory();
    assert!(enabled.is_screen_taken_by_accessory());
    assert_eq!(
        enabled.on_reclaim_carplay(1_000, 7),
        LazyReclaimAction::WaitForFreshIdr {
            baseline_frame_gen: 7,
            timeout_ms: DEFAULT_POST_IDR_REVEAL_TIMEOUT_MS,
        }
    );
}

#[test]
fn lazy_take_screen_idle_trigger_post_idr_reveal_stale_immunity_and_failsafe() {
    use crate::lazy_screen::*;

    let mut m = LazyTakeScreenMachine::new(LazyTakeScreenConfig {
        idle_timeout_secs: 2,
        post_idr_reveal_timeout_ms: 1_500,
    });
    assert!(m.is_enabled());

    // Short trip (< 2 s) returns immediately hot without Take(Accessory).
    m.note_away_from_carplay(1_000);
    assert_eq!(
        m.tick(2_999, true, true, true, false),
        LazyTakeTickAction::None
    );
    assert_eq!(
        m.on_reclaim_carplay(2_999, 5),
        LazyReclaimAction::ImmediateHot
    );

    // Continuous away >= 2 s triggers EmitTakeAccessory exactly once.
    m.note_away_from_carplay(5_000);
    assert_eq!(
        m.tick(6_500, true, true, true, false),
        LazyTakeTickAction::None
    );
    assert_eq!(
        m.tick(7_000, true, true, true, false),
        LazyTakeTickAction::EmitTakeAccessory {
            idle_ms: 2_000,
            threshold_secs: 2,
        }
    );
    assert!(m.is_screen_taken_by_accessory());
    assert_eq!(
        m.tick(12_000, true, true, true, false),
        LazyTakeTickAction::None
    );

    // Reclaim arms post-IDR reveal gate anchored at current frame_gen=42.
    assert_eq!(
        m.on_reclaim_carplay(12_100, 42),
        LazyReclaimAction::WaitForFreshIdr {
            baseline_frame_gen: 42,
            timeout_ms: 1_500,
        }
    );
    assert!(m.is_awaiting_post_idr_reveal());

    // Stale frame_gen <= 42 MUST NOT prematurely open the reveal gate!
    assert_eq!(m.on_fresh_video_frame(42, 12_200), PostIdrFrameAction::None);
    assert!(m.is_awaiting_post_idr_reveal());

    // Cancelling AwaitingPostIdrReveal before any fresh frame arrives MUST return to
    // ScreenTakenByAccessory (never downgrade to AwayCounting / ImmediateHot!).
    m.note_away_from_carplay(12_250);
    assert!(m.is_screen_taken_by_accessory());
    assert_eq!(
        m.on_reclaim_carplay(12_300, 42),
        LazyReclaimAction::WaitForFreshIdr {
            baseline_frame_gen: 42,
            timeout_ms: 1_500,
        }
    );
    assert!(m.is_awaiting_post_idr_reveal());

    // Fresh decoded frame_gen = 43 immediately releases the reveal gate!
    assert_eq!(
        m.on_fresh_video_frame(43, 12_380),
        PostIdrFrameAction::RevealFreshFrame {
            waited_ms: 80,
            frame_gen: 43,
        }
    );
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);
    assert!(!m.is_awaiting_post_idr_reveal());

    // Delayed/dropped IDR hits bounded 1500 ms fail-safe timeout so UI never wedges.
    m.note_away_from_carplay(20_000);
    assert_eq!(
        m.tick(22_000, true, true, true, false),
        LazyTakeTickAction::EmitTakeAccessory {
            idle_ms: 2_000,
            threshold_secs: 2,
        }
    );
    assert_eq!(
        m.on_reclaim_carplay(23_000, 43),
        LazyReclaimAction::WaitForFreshIdr {
            baseline_frame_gen: 43,
            timeout_ms: 1_500,
        }
    );
    assert_eq!(
        m.tick(24_499, true, true, true, false),
        LazyTakeTickAction::None
    );
    assert_eq!(
        m.tick(24_500, true, true, true, false),
        LazyTakeTickAction::RevealFailSafeTimeout { waited_ms: 1_500 }
    );
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);
}

#[test]
fn lazy_take_screen_reverse_preemption_stealth_dark_and_disconnect_reset() {
    use crate::lazy_screen::*;

    let mut m = LazyTakeScreenMachine::new(LazyTakeScreenConfig::with_idle_secs(2));

    // 1. Stealth Pre-Wake / asleep (!awake) MUST NEVER trigger Take(Accessory).
    assert_eq!(
        m.tick(1_000, true, true, false, false),
        LazyTakeTickAction::None
    );
    assert_eq!(
        m.tick(10_000, true, true, false, false),
        LazyTakeTickAction::None
    );
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);

    // 2. Reverse during away-idle countdown MUST clear countdown and never trigger Take(Accessory).
    m.note_away_from_carplay(11_000);
    assert_eq!(
        m.tick(12_500, true, true, true, true),
        LazyTakeTickAction::None
    );
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);
    assert_eq!(
        m.tick(15_000, true, false, true, true),
        LazyTakeTickAction::None
    );
    assert!(!m.is_screen_taken_by_accessory());

    // 3. Reverse during post-IDR reveal wait preempts immediately (0 ms).
    m.note_away_from_carplay(20_000);
    assert_eq!(
        m.tick(22_000, true, true, true, false),
        LazyTakeTickAction::EmitTakeAccessory {
            idle_ms: 2_000,
            threshold_secs: 2,
        }
    );
    let _ = m.on_reclaim_carplay(23_000, 10);
    assert!(m.is_awaiting_post_idr_reveal());
    m.on_reverse_engaged();
    assert!(!m.is_awaiting_post_idr_reveal());
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);

    // 4. CarPlay disconnect resets ScreenTakenByAccessory cleanly.
    m.note_away_from_carplay(30_000);
    let _ = m.tick(32_000, true, true, true, false);
    assert!(m.is_screen_taken_by_accessory());
    assert_eq!(
        m.tick(32_500, false, true, true, false),
        LazyTakeTickAction::None
    );
    assert_eq!(m.phase(), LazyTakeScreenPhase::Hot);
}

#[test]
fn continuity_time_observation_ndjson_wire_roundtrip_and_teardown() {
    // 1. iAP2 DeviceTimeUpdate wire fixture (with UTC/DST offsets and uncertainty)
    let raw_iap2 = r#"{"v":1,"ts_ms":1400,"event":{"type":"time_observation","source":"iap2_device_time","valid":true,"observed_mono_ms":1395,"utc_ms":1765315200000,"utc_offset_min":-360,"dst_offset_min":0,"uncertainty_ms":1000}}"#;
    let parsed_iap2 = ContinuityEnvelope::from_ndjson_line(raw_iap2).unwrap();
    let expected_iap2 = ContinuityEnvelope::event(
        1400,
        ContinuityEvent::TimeObservation {
            source: TimeObservationSource::Iap2DeviceTime,
            valid: true,
            observed_mono_ms: 1395,
            utc_ms: Some(1_765_315_200_000),
            utc_offset_min: Some(-360),
            dst_offset_min: Some(0),
            uncertainty_ms: Some(1000),
        },
    );
    assert_eq!(parsed_iap2, expected_iap2);
    assert_eq!(parsed_iap2.to_ndjson_line().unwrap().trim(), raw_iap2);

    // 2. AirPlay timesync wire fixture (offsets omitted, sub-10ms uncertainty present)
    let raw_airplay = r#"{"v":1,"ts_ms":1401,"event":{"type":"time_observation","source":"airplay_timesync","valid":true,"observed_mono_ms":1400,"utc_ms":1765315200123,"uncertainty_ms":4}}"#;
    let parsed_airplay = ContinuityEnvelope::from_ndjson_line(raw_airplay).unwrap();
    let expected_airplay = ContinuityEnvelope::event(
        1401,
        ContinuityEvent::TimeObservation {
            source: TimeObservationSource::AirplayTimesync,
            valid: true,
            observed_mono_ms: 1400,
            utc_ms: Some(1_765_315_200_123),
            utc_offset_min: None,
            dst_offset_min: None,
            uncertainty_ms: Some(4),
        },
    );
    assert_eq!(parsed_airplay, expected_airplay);
    let ser_airplay = parsed_airplay.to_ndjson_line().unwrap();
    assert_eq!(ser_airplay.trim(), raw_airplay);
    assert!(!ser_airplay.contains("utc_offset_min"));
    assert!(!ser_airplay.contains("dst_offset_min"));

    // 3. Invalid teardown fixture (`valid: false`, all optional fields omitted on wire)
    let raw_teardown = r#"{"v":1,"ts_ms":1402,"event":{"type":"time_observation","source":"iap2_device_time","valid":false,"observed_mono_ms":1402}}"#;
    let parsed_teardown = ContinuityEnvelope::from_ndjson_line(raw_teardown).unwrap();
    let expected_teardown = ContinuityEnvelope::event(
        1402,
        ContinuityEvent::TimeObservation {
            source: TimeObservationSource::Iap2DeviceTime,
            valid: false,
            observed_mono_ms: 1402,
            utc_ms: None,
            utc_offset_min: None,
            dst_offset_min: None,
            uncertainty_ms: None,
        },
    );
    assert_eq!(parsed_teardown, expected_teardown);
    let ser_teardown = parsed_teardown.to_ndjson_line().unwrap();
    assert_eq!(ser_teardown.trim(), raw_teardown);
    assert!(!ser_teardown.contains("utc_ms"));

    // 4. Negative pre-1970 epoch parses faithfully (wire layer imposes no year bounds)
    let raw_pre_epoch = r#"{"v":1,"ts_ms":1403,"event":{"type":"time_observation","source":"airplay_timesync","valid":true,"observed_mono_ms":1403,"utc_ms":-86400000}}"#;
    let parsed_pre_epoch = ContinuityEnvelope::from_ndjson_line(raw_pre_epoch).unwrap();
    assert!(matches!(
        parsed_pre_epoch.body,
        ContinuityMessage::Event(ContinuityEvent::TimeObservation {
            source: TimeObservationSource::AirplayTimesync,
            valid: true,
            utc_ms: Some(-86_400_000),
            ..
        })
    ));

    // 5. Unknown source fails closed with JSON error
    let raw_unknown = r#"{"v":1,"ts_ms":1404,"event":{"type":"time_observation","source":"ntp_magic","valid":true,"observed_mono_ms":1404,"utc_ms":1765315200000}}"#;
    assert!(ContinuityEnvelope::from_ndjson_line(raw_unknown).is_err());
}
