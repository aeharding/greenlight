//! End-to-End Integration Tests: OEM Mazda ADD HUD, BCM Vehicle Settings,
//! Verified `VBS_AM` Bose EQ (`0x0189`), and Kodo Rule 05 Capability Discovery (#31).

use greenlight_hal::{
    AudioCommand, AudioEqParam, AudioEvent, CapabilitySupport, CarCommand, CarEvent, CarHal,
    HalEnvelope, HalMessage, HudCommand, HudManeuver, VehicleSettingCommand, VehicleSettingEvent,
    VehicleSettingKey, VehicleSettingValue,
};
use greenlight_hal_mazda_gen1::audio::AmplifierProfile;
use greenlight_hal_mazda_gen1::oem_controls::{
    decode_provisional_bcm_setting, decode_provisional_hud_brightness,
    decode_provisional_hud_guidance, decode_provisional_hud_text_chunk, decode_vbs_am_eq_frame,
    OemBusTxPolicy, VbsAmValueEncoding, PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS,
    PROVISIONAL_MSG_ADD_HUD_CLEAR, PROVISIONAL_MSG_ADD_HUD_GUIDANCE,
    PROVISIONAL_MSG_ADD_HUD_TEXT, PROVISIONAL_MSG_BCM_SETTING_SET, VBS_AM_PARAM_ASL,
    VBS_AM_PARAM_AUDIOPILOT, VBS_AM_PARAM_BALANCE, VBS_AM_PARAM_BASS, VBS_AM_PARAM_CENTERPOINT,
    VBS_AM_PARAM_FADER, VBS_AM_PARAM_TREBLE,
};
use greenlight_hal_mazda_gen1::tuner::{MSG_AM_AUDIO_SETTINGS, VBS_CMD_PREFIX};
use greenlight_hal_mazda_gen1::{mazda_gen1_capabilities_for, vip, MazdaGen1Hal};
use greenlight_hal_sim::SimHal;
use greenlight_persist::VehiclePreferences;

#[test]
fn capability_discovery_enforces_kodo_rule05_across_mazda_trims_and_sim() {
    // 1. Bench/safe default MazdaGen1Hal: ZERO verified EQ/HUD/BCM controls (all TX off).
    let bench_hal = MazdaGen1Hal::new();
    let bench_caps = bench_hal.capabilities();
    assert!(!bench_caps.has_hud);
    assert!(!bench_caps.supports_verified_hud());
    assert_eq!(bench_caps.hud_support, CapabilitySupport::Unsupported);
    assert_eq!(bench_caps.visible_audio_eq().count(), 0);
    assert_eq!(bench_caps.visible_vehicle_settings().count(), 0);
    assert_eq!(bench_caps.experimental_audio_eq().count(), 0);
    assert_eq!(bench_caps.experimental_vehicle_settings().count(), 0);

    // 2. StandardLine (non-Bose) + VBS_AM EQ opt-in: ONLY 5 non-Bose controls visible.
    let std_caps = mazda_gen1_capabilities_for(
        AmplifierProfile::StandardLine,
        false,
        OemBusTxPolicy {
            vbs_am_eq_tx_enabled: true,
            add_hud_tx_enabled: false,
            bcm_settings_tx_enabled: false,
        },
    );
    let std_visible_eq: Vec<_> = std_caps.visible_audio_eq().map(|d| d.param).collect();
    assert_eq!(
        std_visible_eq,
        vec![
            AudioEqParam::Bass,
            AudioEqParam::Treble,
            AudioEqParam::Fade,
            AudioEqParam::Balance,
            AudioEqParam::SpeedVolume,
        ]
    );
    assert_eq!(
        std_caps.audio_eq_support(AudioEqParam::Centerpoint),
        CapabilitySupport::Unsupported
    );
    assert_eq!(
        std_caps.audio_eq_support(AudioEqParam::AudioPilot),
        CapabilitySupport::Unsupported
    );

    // 3. BoseExternalAmp + ADD HUD + all opt-in flags:
    //    - All 7 verified VBS_AM EQ controls become Visible (Verified).
    //    - Provisional ADD HUD & BCM controls stay OptInExperimental (NEVER falsely Verified!).
    let bose_hud_caps = mazda_gen1_capabilities_for(
        AmplifierProfile::BoseExternalAmp,
        true,
        OemBusTxPolicy {
            vbs_am_eq_tx_enabled: true,
            add_hud_tx_enabled: true,
            bcm_settings_tx_enabled: true,
        },
    );
    assert_eq!(bose_hud_caps.visible_audio_eq().count(), 7);
    assert!(bose_hud_caps.has_hud);
    assert_eq!(
        bose_hud_caps.hud_support,
        CapabilitySupport::OptInExperimental
    );
    assert!(bose_hud_caps.hud_live_tx_enabled);
    assert!(!bose_hud_caps.supports_verified_hud());
    assert_eq!(bose_hud_caps.visible_vehicle_settings().count(), 0);
    assert_eq!(bose_hud_caps.experimental_vehicle_settings().count(), 10);

    // 4. Wire-serialize capabilities over HalEnvelope::Hello NDJSON and verify lossless round-trip.
    let env = HalEnvelope {
        v: greenlight_hal::HAL_API_VERSION,
        ts_ms: 1234,
        body: HalMessage::Hello(bose_hud_caps.clone()),
    };
    let wire = env.to_ndjson_line().unwrap();
    let decoded = HalEnvelope::from_ndjson_line(&wire).unwrap();
    assert_eq!(decoded, env);

    // 5. SimHal::with_capabilities mirrors real trim constraints (rejects Centerpoint on StandardLine).
    let mut sim_std = SimHal::with_capabilities(std_caps);
    assert!(sim_std
        .send_command(CarCommand::Audio(AudioCommand::SetEqParam {
            param: AudioEqParam::Centerpoint,
            value: 1,
        }))
        .is_err());
    assert!(sim_std
        .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::HudHeight,
            value: VehicleSettingValue::Int(1),
        }))
        .is_err());
    sim_std
        .send_command(CarCommand::Audio(AudioCommand::SetEqParam {
            param: AudioEqParam::Bass,
            value: 4,
        }))
        .unwrap();
    assert_eq!(sim_std.audio_eq_value(AudioEqParam::Bass), 4);
}

#[test]
fn mazda_bose_eq_0x0189_all_seven_controls_gate_and_wire_verify() {
    let mut hal = MazdaGen1Hal::new();
    hal.set_amplifier_profile(AmplifierProfile::BoseExternalAmp);

    // Default TX gate OFF: state + events update cleanly with ZERO VIP SPI TX.
    hal.send_command(CarCommand::Audio(AudioCommand::SetEqParam {
        param: AudioEqParam::AudioPilot,
        value: 1,
    }))
    .unwrap();
    assert_eq!(hal.bose_eq().get(AudioEqParam::AudioPilot), 1);
    assert!(hal.pop_vip_tx().is_none());
    assert_eq!(
        hal.poll_event().unwrap(),
        Some(CarEvent::Audio(AudioEvent::EqParamChanged {
            param: AudioEqParam::AudioPilot,
            value: 1,
        }))
    );

    // Enable explicit opt-in VBS_AM EQ TX and drive all 7 verified controls.
    hal.set_oem_tx_policy(OemBusTxPolicy {
        vbs_am_eq_tx_enabled: true,
        add_hud_tx_enabled: false,
        bcm_settings_tx_enabled: false,
    });

    let cases = [
        (AudioEqParam::Bass, -4, VBS_AM_PARAM_BASS, 2u8),
        (AudioEqParam::Treble, 5, VBS_AM_PARAM_TREBLE, 11u8),
        (AudioEqParam::Fade, -8, VBS_AM_PARAM_FADER, 0u8),
        (AudioEqParam::Balance, 8, VBS_AM_PARAM_BALANCE, 16u8),
        (AudioEqParam::SpeedVolume, 7, VBS_AM_PARAM_ASL, 7u8),
        (AudioEqParam::Centerpoint, 1, VBS_AM_PARAM_CENTERPOINT, 1u8),
        (AudioEqParam::AudioPilot, 0, VBS_AM_PARAM_AUDIOPILOT, 0u8),
    ];

    for (param, val, expected_id, expected_wire) in cases {
        hal.send_command(CarCommand::Audio(AudioCommand::SetEqParam {
            param,
            value: val,
        }))
        .unwrap();
        let tx = hal.pop_vip_tx().expect("expected 0x0189 VIP frame");
        assert_eq!(tx.msg_id, MSG_AM_AUDIO_SETTINGS);
        assert_eq!(tx.payload, vec![VBS_CMD_PREFIX, expected_id, expected_wire]);

        let raw_20b = tx.encode();
        let vip::RxFrame::Data(rx) = vip::decode_rx(&raw_20b) else {
            panic!("expected valid 20-byte VIP frame");
        };
        assert_eq!(
            decode_vbs_am_eq_frame(&rx, VbsAmValueEncoding::ZeroOffset),
            Some((param, val))
        );
        assert_eq!(
            hal.poll_event().unwrap(),
            Some(CarEvent::Audio(AudioEvent::EqParamChanged {
                param,
                value: val,
            }))
        );
    }

    // Verify SignedTwosComplement alternative encoding as well.
    hal.set_vbs_am_value_encoding(VbsAmValueEncoding::SignedTwosComplement);
    hal.send_command(CarCommand::Audio(AudioCommand::SetEqParam {
        param: AudioEqParam::Fade,
        value: -3,
    }))
    .unwrap();
    let tx = hal.pop_vip_tx().unwrap();
    assert_eq!(tx.payload, vec![VBS_CMD_PREFIX, VBS_AM_PARAM_FADER, 0xFD]);
    assert_eq!(
        decode_vbs_am_eq_frame(&tx, VbsAmValueEncoding::SignedTwosComplement),
        Some((AudioEqParam::Fade, -3))
    );
}

#[test]
fn mazda_add_hud_and_bcm_settings_e2e_sanitization_persistence_and_reverse_interlock() {
    let mut hal = MazdaGen1Hal::new();
    hal.set_add_hud_present(true);

    // With provisional TX OFF (default), state updates and events emit, ZERO VIP SPI TX.
    hal.send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
        active: true,
        maneuver: HudManeuver::SharpRight,
        distance_m: 1_500_000, // clamps to 999_999
        road_name: Some("\x1b[32mI-90\tEast\x00Exit 142\r\n".into()),
        speed_limit_kph: Some(450), // clamps to 300
    }))
    .unwrap();
    assert!(hal.pop_vip_tx().is_none());
    let g = hal.hud().guidance().unwrap();
    assert_eq!(g.maneuver, HudManeuver::SharpRight);
    assert_eq!(g.distance_m, 999_999);
    assert_eq!(g.road_name.as_deref(), Some("I-90 EastExit 142"));
    assert_eq!(g.speed_limit_kph, Some(300));

    hal.send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
        key: VehicleSettingKey::AutoRelockTimeSec,
        value: VehicleSettingValue::Int(60),
    }))
    .unwrap();
    assert!(hal.pop_vip_tx().is_none());
    assert_eq!(
        hal.bcm_settings().get(VehicleSettingKey::AutoRelockTimeSec),
        VehicleSettingValue::Int(60)
    );
    let _ = hal.poll_event().unwrap();

    // Out-of-range and wrong-type BCM mutations MUST be rejected cleanly with zero side effects.
    assert!(hal
        .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::AutoRelockTimeSec,
            value: VehicleSettingValue::Int(120),
        }))
        .is_err());
    assert!(hal
        .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::RainSensingWipers,
            value: VehicleSettingValue::Int(1),
        }))
        .is_err());
    assert_eq!(
        hal.bcm_settings().get(VehicleSettingKey::AutoRelockTimeSec),
        VehicleSettingValue::Int(60)
    );

    // Enable provisional opt-in TX for HUD + BCM and verify exact 20-byte VIP frame round-trips.
    hal.set_oem_tx_policy(OemBusTxPolicy {
        vbs_am_eq_tx_enabled: false,
        add_hud_tx_enabled: true,
        bcm_settings_tx_enabled: true,
    });

    hal.send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
        active: true,
        maneuver: HudManeuver::RoundaboutExit(4),
        distance_m: 180,
        road_name: Some("State St".into()),
        speed_limit_kph: Some(40),
    }))
    .unwrap();
    let f_nav = hal.pop_vip_tx().unwrap();
    let f_txt = hal.pop_vip_tx().unwrap();
    assert_eq!(f_nav.msg_id, PROVISIONAL_MSG_ADD_HUD_GUIDANCE);
    assert_eq!(f_txt.msg_id, PROVISIONAL_MSG_ADD_HUD_TEXT);
    assert_eq!(
        decode_provisional_hud_guidance(&f_nav).unwrap().maneuver,
        HudManeuver::RoundaboutExit(4)
    );
    assert_eq!(
        decode_provisional_hud_text_chunk(&f_txt),
        Some((0, 1, "State St".into()))
    );

    hal.send_command(CarCommand::Hud(HudCommand::SetHudBrightness { percent: 72 }))
        .unwrap();
    let f_br = hal.pop_vip_tx().unwrap();
    assert_eq!(f_br.msg_id, PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS);
    assert_eq!(decode_provisional_hud_brightness(&f_br), Some(72));

    // Persist every VehicleSettingKey cleanly through greenlight-persist::VehiclePreferences.
    let mut prefs = VehiclePreferences::default();
    for key in VehicleSettingKey::ALL {
        let val = key.default_value();
        hal.send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key,
            value: val.clone(),
        }))
        .unwrap();
        let f_bcm = hal.pop_vip_tx().unwrap();
        assert_eq!(f_bcm.msg_id, PROVISIONAL_MSG_BCM_SETTING_SET);
        assert_eq!(decode_provisional_bcm_setting(&f_bcm), Some((key, val.clone())));

        let ev = hal.poll_event().unwrap().unwrap();
        let CarEvent::VehicleSetting(VehicleSettingEvent::Changed {
            key: ev_k,
            value: ev_v,
        }) = ev
        else {
            panic!("expected VehicleSettingEvent::Changed");
        };
        assert_eq!(ev_k, key);
        assert_eq!(ev_v, val);
        prefs.set(ev_k, ev_v);
    }
    for key in VehicleSettingKey::ALL {
        assert_eq!(prefs.get(key), Some(&key.default_value()));
    }

    // FMVSS 111 Reverse interlock across both MazdaGen1Hal and SimHal.
    let _ = hal.hardkeys.on_reverse_gpio(true);
    assert!(hal
        .send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
            active: true,
            maneuver: HudManeuver::Straight,
            distance_m: 100,
            road_name: None,
            speed_limit_kph: None,
        }))
        .is_err());
    assert!(hal
        .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::DoorLockMode,
            value: VehicleSettingValue::Int(2),
        }))
        .is_err());
    assert!(hal.pop_vip_tx().is_none());

    // ClearHud and active=false remain fail-safe during Reverse.
    hal.send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
        active: false,
        maneuver: HudManeuver::Straight,
        distance_m: 0,
        road_name: None,
        speed_limit_kph: None,
    }))
    .unwrap();
    assert_eq!(hal.pop_vip_tx().unwrap().msg_id, PROVISIONAL_MSG_ADD_HUD_CLEAR);

    // Verify matching SimHal Reverse interlock and validation.
    let mut sim = SimHal::new();
    assert!(sim.capabilities().supports_verified_hud());
    assert_eq!(sim.capabilities().visible_audio_eq().count(), 7);
    assert_eq!(sim.capabilities().visible_vehicle_settings().count(), 10);
    sim.set_reverse(true);
    let _ = sim.poll_event().unwrap();
    assert!(sim
        .send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
            active: true,
            maneuver: HudManeuver::Left,
            distance_m: 50,
            road_name: None,
            speed_limit_kph: None,
        }))
        .is_err());
    assert!(sim
        .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::WalkAwayLock,
            value: VehicleSettingValue::Bool(true),
        }))
        .is_err());
    sim.send_command(CarCommand::Hud(HudCommand::ClearHud)).unwrap();
    sim.set_reverse(false);
    let _ = sim.poll_event().unwrap();
    sim.send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
        key: VehicleSettingKey::HudTilt,
        value: VehicleSettingValue::Int(-2),
    }))
    .unwrap();
    assert_eq!(
        sim.vehicle_settings.get(&VehicleSettingKey::HudTilt),
        Some(&VehicleSettingValue::Int(-2))
    );
}
