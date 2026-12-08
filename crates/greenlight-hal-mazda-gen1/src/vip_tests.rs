use super::*;

#[test]
fn exact_wire_frames_match_vim_app_disassembly() {
    let hb = VipMessage::empty(MSG_HB_RESP).encode();
    assert_eq!(hb[0], 0x30);
    assert_eq!(hb[1], 0x00);
    assert_eq!(hb[2], 0x00);
    assert_eq!(hb[19], 0x30);

    let ph_on = VipMessage::ascii_bool(MSG_POWER_HOLD, true).encode();
    assert_eq!(&ph_on[0..4], &[0x43, 0x00, 0x01, 0x31]);
    assert_eq!(ph_on[19], 0x75);

    let pdr_on = VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, true).encode();
    assert_eq!(&pdr_on[0..4], &[0x51, 0x00, 0x01, 0x31]);
    assert_eq!(pdr_on[19], 0x83);

    let cam_on = VipMessage::ascii_bool(MSG_CAM_PWR_EN, true).encode();
    assert_eq!(&cam_on[0..4], &[0x4b, 0x00, 0x01, 0x31]);
    assert_eq!(cam_on[19], 0x7d);
}

#[test]
fn heartbeat_and_ack_state_machine() {
    let mut st = VipLinkState::new();
    let req = VipMessage::empty(MSG_HB_REQ).encode();

    let (tx1, sd1) = st.next_tx_frame();
    assert_eq!(tx1, FRAME_IDLE);
    assert!(!sd1);

    let (rx1, _) = st.on_rx_frame(&req, sd1);
    assert!(matches!(rx1, RxFrame::Data(ref m) if m.msg_id == MSG_HB_REQ));
    assert_eq!(st.hb_requests, 1);

    // Next IRQ must send ACK for VIP's HB request
    let (tx2, sd2) = st.next_tx_frame();
    assert_eq!(tx2, FRAME_ACK);
    assert!(!sd2);
    let _ = st.on_rx_frame(&FRAME_IDLE, sd2);

    // Following IRQ sends our queued HB response (0x0030)
    let (tx3, sd3) = st.next_tx_frame();
    assert_eq!(tx3[0], 0x30);
    assert_eq!(tx3[19], 0x30);
    assert!(sd3);
    let _ = st.on_rx_frame(&FRAME_IDLE, sd3);

    // Next IRQ clocks in VIP's ACK and pops our HB response
    let (tx4, sd4) = st.next_tx_frame();
    assert_eq!(tx4, FRAME_IDLE);
    assert!(!sd4);
    let (rx4, _) = st.on_rx_frame(&FRAME_ACK, sd4);
    assert_eq!(rx4, RxFrame::Ack);
    assert_eq!(st.tx_queue_len(), 0);
}

#[test]
fn safe_shutdown_and_reverse_events_decode() {
    let mut st = VipLinkState::new();
    let sd = VipMessage::empty(MSG_SAFE_SHUTDOWN).encode();
    let (_, evs) = st.on_rx_frame(&sd, false);
    assert!(st.safe_shutdown_seen);
    assert_eq!(
        evs,
        vec![CarEvent::Power(PowerEvent::ShutdownRequested {
            reason: ShutdownReason::AccOff,
            deadline_ms: 3000
        })]
    );

    let rev = VipMessage {
        msg_id: MSG_GPIO_STATUS,
        payload: vec![1, 1, 1, 1, 0, 0, 1, 0],
    }
    .encode();
    let (_, evs2) = st.on_rx_frame(&rev, false);
    assert_eq!(
        evs2,
        vec![
            CarEvent::Camera(CameraEvent::CameraPowerGood { ok: true }),
            CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::VehicleBus
            }),
        ]
    );

    let acc_off = VipMessage {
        msg_id: MSG_POWER_MODE,
        payload: vec![0x02, 0x00],
    }
    .encode();
    let (_, evs3) = st.on_rx_frame(&acc_off, false);
    assert!(st.acc_off_seen);
    assert_eq!(evs3, vec![CarEvent::Power(PowerEvent::AccChanged { on: false })]);

    let rot = VipMessage {
        msg_id: MSG_COMMANDER_ROTARY_CW,
        payload: vec![2],
    }
    .encode();
    let (_, evs4) = st.on_rx_frame(&rot, false);
    assert_eq!(
        evs4,
        vec![CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 2
        })]
    );

    // SWC Voice / Siri key (0x0098, <CMU_PRODUCTION> JCI_KEY_VR) + VBS_RADIO status (0x0110) decode cleanly
    let voice = VipMessage {
        msg_id: 0x0098,
        payload: vec![1],
    }
    .encode();
    let (_, evs5) = st.on_rx_frame(&voice, false);
    assert_eq!(
        evs5,
        vec![CarEvent::Input(InputEvent::Button {
            key: CarKey::SwcVoice,
            pressed: true,
        })]
    );

    let psn = tuner::TauPsnStatus::from_na_tuned(
        greenlight_hal::TunerBand::Fm,
        89_900,
        tuner::RADIO_MODE_NORMAL,
        Some("WORT    "),
    )
    .to_vip_message()
    .encode();
    let stereo = tuner::TauRadioStatus {
        ant_b_status: None,
        stereo: Some(true),
        preset_channel: None,
    }
    .to_vip_message()
    .encode();
    let rssi = tuner::TauTestModeMetrics {
        electric_strength: 91,
        offset: 0,
        contiguity: 0,
        multipath: 0,
        quality: 91,
        auto_gain: 0,
        pilot: 1,
    }
    .to_vip_message()
    .encode();
    // Verified VBS_RADIO 0x0198/0x0196/0x01b5 stays gated OFF by default on live VIP RX until vehicle TAU test.
    let (_, evs6_gated) = st.on_rx_frame(&psn, false);
    assert!(evs6_gated.is_empty());

    st.set_vip_radio_rx_enabled(true);
    let (_, evs6_psn) = st.on_rx_frame(&psn, false);
    assert_eq!(
        evs6_psn,
        vec![CarEvent::Tuner(TunerEvent::Tuned {
            band: greenlight_hal::TunerBand::Fm,
            freq_khz: 89_900,
            station_name: Some("WORT".into()),
            stereo: false,
            signal_strength: 0,
        })]
    );
    let (_, evs6_st) = st.on_rx_frame(&stereo, false);
    assert_eq!(
        evs6_st,
        vec![CarEvent::Tuner(TunerEvent::Tuned {
            band: greenlight_hal::TunerBand::Fm,
            freq_khz: 89_900,
            station_name: Some("WORT".into()),
            stereo: true,
            signal_strength: 0,
        })]
    );
    let (_, evs6_rssi) = st.on_rx_frame(&rssi, false);
    assert_eq!(
        evs6_rssi,
        vec![CarEvent::Tuner(TunerEvent::Tuned {
            band: greenlight_hal::TunerBand::Fm,
            freq_khz: 89_900,
            station_name: Some("WORT".into()),
            stereo: true,
            signal_strength: 91,
        })]
    );
}

#[test]
fn rotary_zero_step_empty_clamping_and_full_duplex_burst_no_dropped_ticks() {
    let mut st = VipLinkState::new();

    // Explicit zero-step payload [0x00] MUST NOT emit a phantom rotary tick!
    let zero_cw = VipMessage {
        msg_id: MSG_COMMANDER_ROTARY_CW,
        payload: vec![0],
    }
    .encode();
    let (_, evs_zero) = st.on_rx_frame(&zero_cw, false);
    assert!(evs_zero.is_empty());

    let zero_ccw = VipMessage {
        msg_id: MSG_COMMANDER_ROTARY_CCW,
        payload: vec![0],
    }
    .encode();
    assert!(st.on_rx_frame(&zero_ccw, false).1.is_empty());

    // Empty payload (len 0) -> 1 detent tick; corrupt high byte -> clamped to 16
    let empty_cw = VipMessage::empty(MSG_COMMANDER_ROTARY_CW).encode();
    assert_eq!(
        st.on_rx_frame(&empty_cw, false).1,
        vec![CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 1
        })]
    );
    let huge_ccw = VipMessage {
        msg_id: MSG_COMMANDER_ROTARY_CCW,
        payload: vec![250],
    }
    .encode();
    assert_eq!(
        st.on_rx_frame(&huge_ccw, false).1,
        vec![CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: -VIP_MAX_ROTARY_STEPS_PER_FRAME
        })]
    );

    // Full-duplex fast rotation burst interleaved with outbound TX heartbeat + bad-checksum NACK retry:
    // verify ZERO rotary ticks are dropped!
    let mut st2 = VipLinkState::new();
    st2.enqueue_heartbeat();

    // IRQ 1: i.MX6 transmits HB_RESP while VIP simultaneously sends CW [1]
    let (tx1, sd1) = st2.next_tx_frame();
    assert!(sd1);
    assert_eq!(tx1[0], MSG_HB_RESP as u8);
    let cw1 = VipMessage {
        msg_id: MSG_COMMANDER_ROTARY_CW,
        payload: vec![1],
    }
    .encode();
    let (_, e1) = st2.on_rx_frame(&cw1, sd1);
    assert_eq!(
        e1,
        vec![CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 1
        })]
    );

    // IRQ 2: i.MX6 sends FRAME_ACK for CW [1] while VIP simultaneously sends CW [2]
    let (tx2, sd2) = st2.next_tx_frame();
    assert_eq!(tx2, FRAME_ACK);
    assert!(!sd2);
    let cw2 = VipMessage {
        msg_id: MSG_COMMANDER_ROTARY_CW,
        payload: vec![2],
    }
    .encode();
    let (_, e2) = st2.on_rx_frame(&cw2, sd2);
    assert_eq!(
        e2,
        vec![CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 2
        })]
    );

    // IRQ 3: i.MX6 sends FRAME_ACK for CW [2], VIP sends corrupted CW [1] -> triggers NACK
    let (tx3, sd3) = st2.next_tx_frame();
    assert_eq!(tx3, FRAME_ACK);
    let mut bad_cw = cw1;
    bad_cw[19] ^= 0xff;
    let (rx3, e3) = st2.on_rx_frame(&bad_cw, sd3);
    assert!(matches!(rx3, RxFrame::BadChecksum { .. }));
    assert!(e3.is_empty());

    // IRQ 4: i.MX6 sends FRAME_NACK and VIP retransmits valid CW [1] -> tick recovered!
    let (tx4, sd4) = st2.next_tx_frame();
    assert_eq!(tx4, FRAME_NACK);
    let (_, e4) = st2.on_rx_frame(&cw1, sd4);
    assert_eq!(
        e4,
        vec![CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 1
        })]
    );
}

#[test]
fn overlapping_buttons_and_spurious_release_frames_handled_cleanly() {
    let mut st = VipLinkState::new();

    // Stray MSG_ALL_BUTTONS_RELEASED (0x008a) during idle/rotation emits ZERO events
    let all_rel = VipMessage::empty(MSG_ALL_BUTTONS_RELEASED).encode();
    assert!(st.on_rx_frame(&all_rel, false).1.is_empty());

    // Overlapping presses: CommanderPush (0x009e) + CommanderRight (0x00a1)
    let push_dn = VipMessage {
        msg_id: 0x009e,
        payload: vec![1],
    }
    .encode();
    let right_dn = VipMessage {
        msg_id: 0x00a1,
        payload: vec![1],
    }
    .encode();
    assert_eq!(
        st.on_rx_frame(&push_dn, false).1,
        vec![CarEvent::Input(InputEvent::Button {
            key: CarKey::CommanderPush,
            pressed: true
        })]
    );
    // Duplicate key-down bounce while already pressed is deduplicated!
    assert!(st.on_rx_frame(&push_dn, false).1.is_empty());

    assert_eq!(
        st.on_rx_frame(&right_dn, false).1,
        vec![CarEvent::Input(InputEvent::Button {
            key: CarKey::CommanderRight,
            pressed: true
        })]
    );
    assert_eq!(
        st.pressed_buttons(),
        &[CarKey::CommanderPush, CarKey::CommanderRight]
    );

    // MSG_ALL_BUTTONS_RELEASED releases BOTH keys cleanly (no stuck Push!)
    let (_, rel_evs) = st.on_rx_frame(&all_rel, false);
    assert_eq!(
        rel_evs,
        vec![
            CarEvent::Input(InputEvent::Button {
                key: CarKey::CommanderPush,
                pressed: false
            }),
            CarEvent::Input(InputEvent::Button {
                key: CarKey::CommanderRight,
                pressed: false
            }),
        ]
    );
    assert!(st.pressed_buttons().is_empty());

    // Subsequent redundant explicit release [0x00] emits ZERO spurious release frames!
    let push_up = VipMessage {
        msg_id: 0x009e,
        payload: vec![0],
    }
    .encode();
    assert!(st.on_rx_frame(&push_up, false).1.is_empty());
}

#[test]
fn fmvss111_powerdown_guard_inhibits_shutdown_while_reverse_engaged() {
    // Never allow Safe_Shutdown or ACC-OFF powerdown while Reverse is active!
    assert!(!should_trigger_powerdown(true, true, false, true));
    assert!(!should_trigger_powerdown(true, false, true, true));
    assert!(!should_trigger_powerdown(true, true, true, true));

    // Proceeds immediately once Reverse disengages (and never if handle_shutdown == false)
    assert!(should_trigger_powerdown(true, true, false, false));
    assert!(should_trigger_powerdown(true, false, true, false));
    assert!(!should_trigger_powerdown(true, false, false, false));
    assert!(!should_trigger_powerdown(false, true, true, false));
}

#[test]
fn p0_1_fmvss111_acc_recovery_clears_safe_shutdown_and_reverse_sources_or_independently() {
    let mut st = VipLinkState::new();

    // 1. Safe_Shutdown during Reverse -> ACC ON (0x0044=[0x01]) -> shift out of Reverse:
    //    MUST clear safe_shutdown_seen so exiting Reverse does NOT shut down while driving!
    let gpio_rev_on = VipMessage {
        msg_id: MSG_GPIO_STATUS,
        payload: vec![0, 1, 0, 1],
    }
    .encode();
    let _ = st.on_rx_frame(&gpio_rev_on, false);
    assert!(st.is_bus_reverse_engaged());

    let sd = VipMessage::empty(MSG_SAFE_SHUTDOWN).encode();
    let _ = st.on_rx_frame(&sd, false);
    assert!(st.safe_shutdown_seen);
    assert!(!should_trigger_powerdown(
        true,
        st.safe_shutdown_seen,
        false,
        st.is_bus_reverse_engaged()
    ));

    let acc_on = VipMessage {
        msg_id: MSG_POWER_MODE,
        payload: vec![0x01, 0x00],
    }
    .encode();
    let _ = st.on_rx_frame(&acc_on, false);
    assert!(!st.safe_shutdown_seen);
    assert!(!st.acc_off_seen);

    // 2. Lagging 0x0118[1]=0 while 0x00c0[3]=1 MUST NOT cancel Reverse!
    let lamp_off = VipMessage {
        msg_id: MSG_REVERSE_LAMP,
        payload: vec![0x00, 0x00],
    }
    .encode();
    let (_, evs_lag) = st.on_rx_frame(&lamp_off, false);
    assert!(evs_lag.is_empty());
    assert!(st.is_bus_reverse_engaged());

    // Shifting out of Reverse (0x00c0[3]=0) emits ReverseChanged(false) and does NOT trigger powerdown!
    let gpio_rev_off = VipMessage {
        msg_id: MSG_GPIO_STATUS,
        payload: vec![0, 1, 0, 0],
    }
    .encode();
    let (_, evs_exit) = st.on_rx_frame(&gpio_rev_off, false);
    assert!(!st.is_bus_reverse_engaged());
    assert!(evs_exit.contains(&CarEvent::Camera(CameraEvent::ReverseChanged {
        engaged: false,
        source: ReverseSource::VehicleBus,
    })));
    assert!(!should_trigger_powerdown(
        true,
        st.safe_shutdown_seen,
        false,
        st.is_bus_reverse_engaged()
    ));

    // 3. Symmetric check: 0x0118[1]=1 stays active across 0x00c0[3]=0, and Ignition Run (0x00e2=[1])
    //    also clears latched safe_shutdown_seen & acc_off_seen.
    let lamp_on = VipMessage {
        msg_id: MSG_REVERSE_LAMP,
        payload: vec![0x00, 0x01],
    }
    .encode();
    let (_, evs_lamp_on) = st.on_rx_frame(&lamp_on, false);
    assert_eq!(
        evs_lamp_on,
        vec![CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: true,
            source: ReverseSource::VehicleBus,
        })]
    );
    let (_, evs_gpio_zero) = st.on_rx_frame(&gpio_rev_off, false);
    assert!(!evs_gpio_zero.iter().any(|e| matches!(
        e,
        CarEvent::Camera(CameraEvent::ReverseChanged { engaged: false, .. })
    )));
    assert!(st.is_bus_reverse_engaged());

    let acc_off = VipMessage {
        msg_id: MSG_SYS_POWER_STATE,
        payload: vec![0x02, 0x00],
    }
    .encode();
    let _ = st.on_rx_frame(&acc_off, false);
    let _ = st.on_rx_frame(&sd, false);
    assert!(st.acc_off_seen && st.safe_shutdown_seen);

    let ign_run = VipMessage {
        msg_id: MSG_CAN_IGNITION,
        payload: vec![0x01],
    }
    .encode();
    let _ = st.on_rx_frame(&ign_run, false);
    assert!(!st.safe_shutdown_seen);
    assert!(!st.acc_off_seen);
}

#[test]
fn atod_0081_0083_capture_and_explicit_calibration_fail_closed() {
    let mut st = VipLinkState::new();
    assert_eq!(st.atod_frames_rx, 0);
    assert!(st.last_atod_sample().is_none());
    assert!(!st.is_atod_calibrated());

    // Empty ATOD payload is rejected cleanly
    let empty = VipMessage::empty(MSG_ATOD_RESPONSE_1).encode();
    let (_, evs0) = st.on_rx_frame(&empty, false);
    assert!(evs0.is_empty());
    assert_eq!(st.atod_frames_rx, 0);
    assert!(st.last_atod_sample().is_none());

    // Valid 0x0081 LE 10-bit ADC sample while uncalibrated: captured raw, ZERO HAL event!
    let frame_81 = VipMessage {
        msg_id: MSG_ATOD_RESPONSE_1,
        payload: vec![0x00, 0x03, 0xaa],
    }
    .encode();
    let (_, evs1) = st.on_rx_frame(&frame_81, false);
    assert!(evs1.is_empty());
    assert_eq!(st.atod_frames_rx, 1);
    let s1 = st.last_atod_sample().expect("captured 0x0081 ATOD sample");
    assert_eq!(s1.msg_id, MSG_ATOD_RESPONSE_1);
    assert_eq!(s1.payload_bytes(), &[0x00, 0x03, 0xaa]);
    assert_eq!(s1.raw_u16(0, false), Some(768));

    let cal = AtodCalibration {
        msg_id: MSG_ATOD_RESPONSE_1,
        byte_offset: 0,
        width: AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
        numerator_mv: 16_000,
        denominator: 1024,
        offset_mv: 300,
        min_valid_mv: 5_000,
        max_valid_mv: 20_000,
    };
    assert_eq!(s1.to_millivolts(&cal), Some(12_300));

    // 0x0083 BE sample at offset 1: 0x0300 = 768 counts -> 12300 mV
    let frame_83 = VipMessage {
        msg_id: MSG_ATOD_RESPONSE_2,
        payload: vec![0x01, 0x03, 0x00],
    }
    .encode();
    let _ = st.on_rx_frame(&frame_83, false);
    assert_eq!(st.atod_frames_rx, 2);
    let s2 = st.last_atod_sample().expect("captured 0x0083 ATOD sample");
    assert_eq!(s2.msg_id, MSG_ATOD_RESPONSE_2);
    // Mismatched msg_id (0x0081 cal applied to 0x0083 sample) MUST fail closed!
    assert_eq!(s2.to_millivolts(&cal), None);

    let cal_be = AtodCalibration {
        msg_id: MSG_ATOD_RESPONSE_2,
        byte_offset: 1,
        width: AtodSampleWidth::U16(AtodByteOrder::BigEndian),
        ..cal
    };
    assert_eq!(s2.to_millivolts(&cal_be), Some(12_300));

    // Fail-closed checks: zero denominator, out-of-bounds offset, and out-of-range mV
    assert_eq!(
        s2.to_millivolts(&AtodCalibration {
            denominator: 0,
            ..cal_be
        }),
        None
    );
    assert_eq!(
        s2.to_millivolts(&AtodCalibration {
            byte_offset: 2,
            ..cal_be
        }),
        None
    );
    assert_eq!(
        s2.to_millivolts(&AtodCalibration {
            min_valid_mv: 13_000,
            ..cal_be
        }),
        None
    );
}

#[test]
fn atod_two_point_calibration_emits_hal_battery_voltage_mv_and_rejects_faults() {
    // DPS-150 two-point calibration: 11.500 V -> raw 652, 14.200 V -> raw 805 (~17.647 mV/LSB)
    let cal = AtodCalibration::from_two_points(
        MSG_ATOD_RESPONSE_1,
        2,
        AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
        652,
        11_500,
        805,
        14_200,
    )
    .unwrap();
    assert!(cal.is_valid());
    assert!((cal.raw_to_mv(652).unwrap() as i32 - 11_500).abs() <= 5);
    assert!((cal.raw_to_mv(805).unwrap() as i32 - 14_200).abs() <= 5);
    let mid_mv = cal.raw_to_mv(714).unwrap();
    assert!((mid_mv as i32 - 12_594).abs() <= 15);

    // JSON roundtrip for Layer-1 bench calibration config persistence
    let json = serde_json::to_string(&cal).unwrap();
    let back: AtodCalibration = serde_json::from_str(&json).unwrap();
    assert_eq!(cal, back);

    // Pegged 0xFFFF ADC fault (> 20_000 mV) returns None fail-closed
    assert_eq!(cal.raw_to_mv(0xffff), None);
    let fault_payload = [0x00, 0x01, 0xff, 0xff];
    let fault_reading = decode_atod_frame(MSG_ATOD_RESPONSE_1, &fault_payload, Some(&cal)).unwrap();
    assert_eq!(fault_reading.raw_adc, 0xffff);
    assert_eq!(fault_reading.voltage_mv, None);

    // Negative decoded voltage returns None
    let neg_cal = AtodCalibration {
        msg_id: MSG_ATOD_RESPONSE_1,
        byte_offset: 0,
        width: AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
        numerator_mv: 10_000,
        denominator: 1_000,
        offset_mv: -5_000,
        min_valid_mv: 0,
        max_valid_mv: MAX_PLAUSIBLE_BATTERY_MV,
    };
    assert_eq!(neg_cal.raw_to_mv(0), None);

    // Zero scale rejected
    let zero_scale = AtodCalibration {
        numerator_mv: 0,
        ..neg_cal
    };
    assert!(!zero_scale.is_valid());
    assert_eq!(zero_scale.raw_to_mv(500), None);

    // byte_offset = usize::MAX does not panic/overflow
    let overflow_cal = AtodCalibration {
        byte_offset: usize::MAX,
        ..cal
    };
    assert!(!overflow_cal.is_valid());
    assert_eq!(
        decode_atod_frame(MSG_ATOD_RESPONSE_1, &[0x01, 0x02, 0x03, 0x04], Some(&overflow_cal)),
        None
    );

    // Reject non-ATOD msg_id, U8 raw_high > 255, and out-of-bounds offset
    assert!(
        AtodCalibration::from_two_points(
            MSG_POWER_HOLD,
            0,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            650,
            11_500,
            800,
            14_200,
        )
        .is_err()
    );
    assert!(
        AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            0,
            AtodSampleWidth::U8,
            100,
            11_500,
            300,
            14_200,
        )
        .is_err()
    );
    assert!(
        AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            15,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            650,
            11_500,
            800,
            14_200,
        )
        .is_err()
    );

    // Uncalibrated decode_atod_frame preserves raw ADC count without guessing mV
    let uncal = decode_atod_frame(MSG_ATOD_RESPONSE_2, &[0x2a, 0x02], None).unwrap();
    assert_eq!(uncal.raw_adc, 0x022a);
    assert_eq!(uncal.voltage_mv, None);

    // Wire into VipLinkState: calibrated 0x0081 emits CarEvent::Power(PowerEvent::BatteryVoltageMv)!
    let mut st = VipLinkState::new();
    // Attempting to install an invalid calibration is ignored fail-closed
    st.set_atod_calibration(Some(zero_scale));
    assert!(!st.is_atod_calibrated());

    st.set_atod_calibration(Some(cal));
    assert!(st.is_atod_calibrated());

    let good_frame = VipMessage {
        msg_id: MSG_ATOD_RESPONSE_1,
        payload: vec![0x00, 0x01, (714u16 & 0xff) as u8, (714u16 >> 8) as u8],
    }
    .encode();
    let (_, evs_good) = st.on_rx_frame(&good_frame, false);
    assert_eq!(
        evs_good,
        vec![CarEvent::Power(PowerEvent::BatteryVoltageMv {
            voltage_mv: mid_mv
        })]
    );

    // Wrong MsgID (0x0083) emits zero BatteryVoltageMv events when calibrated to 0x0081
    let other_frame = VipMessage {
        msg_id: MSG_ATOD_RESPONSE_2,
        payload: vec![0x00, 0x01, (714u16 & 0xff) as u8, (714u16 >> 8) as u8],
    }
    .encode();
    let (_, evs_other) = st.on_rx_frame(&other_frame, false);
    assert!(evs_other.is_empty());

    // Pegged 0xFFFF fault frame on 0x0081 emits zero BatteryVoltageMv events (fail-closed!)
    let fault_frame = VipMessage {
        msg_id: MSG_ATOD_RESPONSE_1,
        payload: fault_payload.to_vec(),
    }
    .encode();
    let (_, evs_fault) = st.on_rx_frame(&fault_frame, false);
    assert!(evs_fault.is_empty());

    // U8 calibration works end-to-end through VipLinkState too
    let cal_u8 = AtodCalibration::from_two_points(
        MSG_ATOD_RESPONSE_2,
        3,
        AtodSampleWidth::U8,
        115,
        11_500,
        142,
        14_200,
    )
    .unwrap();
    st.set_atod_calibration(Some(cal_u8));
    let u8_frame = VipMessage {
        msg_id: MSG_ATOD_RESPONSE_2,
        payload: vec![0xaa, 0xbb, 0xcc, 126],
    }
    .encode();
    let (_, evs_u8) = st.on_rx_frame(&u8_frame, false);
    assert_eq!(
        evs_u8,
        vec![CarEvent::Power(PowerEvent::BatteryVoltageMv {
            voltage_mv: 12_600
        })]
    );
}

#[test]
fn door_unlock_rule_validates_strictly_and_emits_power_event_on_match() {
    // Reserved MsgIDs, zero mask, out-of-range offset, or unmasked expected bits fail closed.
    for bad in [
        DoorUnlockRule {
            msg_id: MSG_ATOD_RESPONSE_1,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: MSG_SAFE_SHUTDOWN,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: MSG_REVERSE_LAMP,
            byte_offset: 1,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: tuner::MSG_HD_RADIO_STATUS,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: tuner::MSG_AM_SOUND_SELECT,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: tuner::MSG_TAU_SOURCE_CHANGE,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: tuner::MSG_RDS_TEXT_RESP,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: 0x0380,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: 0x02a0,
            byte_offset: 16,
            mask: 0x01,
            expected: 0x01,
        },
        DoorUnlockRule {
            msg_id: 0x02a0,
            byte_offset: 0,
            mask: 0x00,
            expected: 0x00,
        },
        DoorUnlockRule {
            msg_id: 0x02a0,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x02,
        },
        DoorUnlockRule {
            msg_id: 0x0400,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        },
    ] {
        assert!(!bad.is_valid(), "invalid rule must fail closed: {bad:?}");
        let mut st = VipLinkState::new();
        st.set_door_unlock_rule(Some(bad));
        assert!(st.door_unlock_rule().is_none());
    }

    // Valid custom BCM MsgID matches only when (payload[offset] & mask) == expected.
    let rule = DoorUnlockRule {
        msg_id: 0x02a0,
        byte_offset: 2,
        mask: 0x04,
        expected: 0x04,
    };
    assert!(rule.is_valid());
    let mut st = VipLinkState::new();
    st.set_door_unlock_rule(Some(rule));

    let non_match = VipMessage {
        msg_id: 0x02a0,
        payload: vec![0x00, 0x00, 0x01],
    }
    .encode();
    let (_, evs0) = st.on_rx_frame(&non_match, false);
    assert!(evs0.is_empty());

    let matched = VipMessage {
        msg_id: 0x02a0,
        payload: vec![0x00, 0x00, 0x05],
    }
    .encode();
    let (_, evs1) = st.on_rx_frame(&matched, false);
    assert_eq!(evs1, vec![CarEvent::Power(PowerEvent::DoorUnlockWake)]);
}

#[test]
fn cold_boot_startup_handshake_drains_all_six_frames_and_respects_reverse_on_sys_hello() {
    let mut st = VipLinkState::new();
    st.enqueue_startup_handshake();

    // Drain exact 6-frame cold startup sequence via alternating TX + VIP ACK IRQs.
    let mut sent = Vec::new();
    for _ in 0..6 {
        let (tx, sd) = st.next_tx_frame();
        assert!(sd);
        if let RxFrame::Data(msg) = decode_rx(&tx) {
            sent.push((msg.msg_id, msg.payload));
        } else {
            panic!("expected data frame in startup handshake");
        }
        let _ = st.on_rx_frame(&FRAME_IDLE, sd);
        let (tx_idle, sd_idle) = st.next_tx_frame();
        assert_eq!(tx_idle, FRAME_IDLE);
        assert!(!sd_idle);
        let (rx_ack, _) = st.on_rx_frame(&FRAME_ACK, sd_idle);
        assert_eq!(rx_ack, RxFrame::Ack);
    }
    assert_eq!(st.tx_queue_len(), 0);
    assert_eq!(
        sent,
        vec![
            (MSG_HB_RESP, vec![]),
            (MSG_POWER_HOLD, vec![b'1']),
            (MSG_MAP_NORMAL_MODE, vec![b'1']),
            (MSG_MAP_POWERDOWN_READY, vec![b'0']),
            (MSG_SYS_HELLO, vec![]),
            (MSG_SPI_COMM_READY, vec![]),
        ]
    );

    // Park cold MSG_SYS_HELLO -> 0x0160, MIC='1', CAM='0' (matching Stock vim_app).
    let hello = VipMessage::empty(MSG_SYS_HELLO).encode();
    let _ = st.on_rx_frame(&hello, false);
    assert!(st.vip_hello_seen);
    let (ack_tx, ack_sd) = st.next_tx_frame();
    assert_eq!(ack_tx, FRAME_ACK);
    assert!(!ack_sd);
    let _ = st.on_rx_frame(&FRAME_IDLE, ack_sd);

    let mut hello_replies = Vec::new();
    for _ in 0..3 {
        let (tx, sd) = st.next_tx_frame();
        assert!(sd);
        if let RxFrame::Data(msg) = decode_rx(&tx) {
            hello_replies.push((msg.msg_id, msg.payload));
        }
        let _ = st.on_rx_frame(&FRAME_IDLE, sd);
        let (_, sd2) = st.next_tx_frame();
        let _ = st.on_rx_frame(&FRAME_ACK, sd2);
    }
    assert_eq!(
        hello_replies,
        vec![
            (MSG_SPI_COMM_READY, vec![]),
            (MSG_MIC_PWR_EN, vec![b'1']),
            (MSG_CAM_PWR_EN, vec![b'0']),
        ]
    );

    // FMVSS 111 cold Reverse: if VehicleBus Reverse is already active when MSG_SYS_HELLO arrives,
    // MSG_CAM_PWR_EN MUST stay '1' (never turn off backup camera power!).
    let mut rev_st = VipLinkState::new();
    let rev_gpio = VipMessage {
        msg_id: MSG_GPIO_STATUS,
        payload: vec![1, 1, 1, 1, 0, 0, 1, 0],
    }
    .encode();
    let _ = rev_st.on_rx_frame(&rev_gpio, false);
    assert!(rev_st.is_bus_reverse_engaged());
    let _ = rev_st.on_rx_frame(&hello, false);
    let (_, ack_sd) = rev_st.next_tx_frame();
    let _ = rev_st.on_rx_frame(&FRAME_IDLE, ack_sd);

    let mut rev_replies = Vec::new();
    for _ in 0..3 {
        let (tx, sd) = rev_st.next_tx_frame();
        if let RxFrame::Data(msg) = decode_rx(&tx) {
            rev_replies.push((msg.msg_id, msg.payload));
        }
        let _ = rev_st.on_rx_frame(&FRAME_IDLE, sd);
        let (_, sd2) = rev_st.next_tx_frame();
        let _ = rev_st.on_rx_frame(&FRAME_ACK, sd2);
    }
    assert_eq!(
        rev_replies,
        vec![
            (MSG_SPI_COMM_READY, vec![]),
            (MSG_MIC_PWR_EN, vec![b'1']),
            (MSG_CAM_PWR_EN, vec![b'1']),
        ]
    );
}

#[test]
fn drive2_real_car_tau_0x019b_0x019c_0x01aa_replay_and_partial_masks() {
    use greenlight_hal::{AudioEvent, AudioStream};

    let mut st = VipLinkState::new();
    let send = |st: &mut VipLinkState, msg_id: u16, payload: &[u8]| -> Vec<CarEvent> {
        let raw = VipMessage {
            msg_id,
            payload: payload.to_vec(),
        }
        .encode();
        st.on_rx_frame(&raw, false).1
    };

    // Exact Drive #2 real-car capture sequence (t=63.461s..71.340s):
    // t=63461 RX 0x01aa [01] (Unmuted)
    assert_eq!(
        send(&mut st, 0x01aa, &[0x01]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 0,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );
    // t=63484 RX 0x019b ff1f000000000000000000000001 -> vol=1 muted=false
    assert_eq!(
        send(
            &mut st,
            0x019b,
            &[0xff, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]
        ),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 1,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );
    // t=63485 RX 0x019c ff0101010100ff000000 (AMP_Status_1: AudioPilot=1, Centerpoint=1, Bose=1)
    assert!(
        send(
            &mut st,
            0x019c,
            &[0xff, 0x01, 0x01, 0x01, 0x01, 0x00, 0xff, 0x00, 0x00, 0x00]
        )
        .is_empty()
    );

    // Volume knob sweeps 3 -> 6 -> 1
    for expected_vol in [3u8, 6, 1] {
        assert_eq!(
            send(
                &mut st,
                0x019b,
                &[
                    0xff,
                    0x1f,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    0x00,
                    expected_vol
                ]
            ),
            vec![CarEvent::Audio(AudioEvent::VolumeChanged {
                level: expected_vol,
                max: 63,
                muted: false,
                stream: AudioStream::Media,
            })]
        );
    }

    // t=64690 Mute push: 0x01aa [02] then 0x019b byte3=1
    assert_eq!(
        send(&mut st, 0x01aa, &[0x02]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 1,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );
    assert_eq!(
        send(
            &mut st,
            0x019b,
            &[0xff, 0x1f, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01]
        ),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 1,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );

    // t=65169 Unmute push + SWC Vol+ 2 -> 3
    assert_eq!(
        send(&mut st, 0x01aa, &[0x01]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 1,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );
    assert_eq!(
        send(
            &mut st,
            0x019b,
            &[0xff, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02]
        ),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 2,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );
    assert_eq!(
        send(
            &mut st,
            0x019b,
            &[0xff, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03]
        ),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 3,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );

    // Partial-mask 0x019b: 1-byte mask with ONLY bit 1 (AMP_SW_MUTE = 1) keeps vol=3!
    assert_eq!(
        send(&mut st, 0x019b, &[0x02, 0x01]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 3,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );
    // Partial-mask 0x019b: 2-byte continuation mask with ONLY bit 11 (AMP_VOL = 19) keeps muted=true!
    // bit 11 = (1 << 4) in data[1], continuation bit 0x80 in data[0] => [0x80, 0x10, 19]
    assert_eq!(
        send(&mut st, 0x019b, &[0x80, 0x10, 19]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 19,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );
    // Partial-mask 0x019b: 1-byte mask with bit 1=0 & bit 2=1 (AMP_SYSTEM_MUTE = 1) stays muted!
    assert_eq!(
        send(&mut st, 0x019b, &[0x06, 0x00, 0x01]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 19,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );
    // Clearing both bit 1 and bit 2 unmutes while preserving vol=19!
    assert_eq!(
        send(&mut st, 0x019b, &[0x06, 0x00, 0x00]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 19,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );
    // Truncated / invalid frames fail closed (emit nothing).
    assert!(send(&mut st, 0x019b, &[0x80]).is_empty());
    assert!(send(&mut st, 0x019b, &[0xff, 0x1f, 0x00]).is_empty());
    assert!(send(&mut st, 0x01aa, &[0x99]).is_empty());
}

#[test]
fn bose_0x019b_stream_flags_priority_sticky_partial_masks_and_stock_encoders() {
    use crate::tuner;
    use greenlight_hal::{AudioEvent, AudioStream};

    // 1. Verify byte-exact Stock Bose source/interrupt TX frame encoders.
    let navi_on = tuner::encode_navi_interrupt_on_cmd();
    assert_eq!(navi_on.msg_id, 0x0187);
    assert_eq!(navi_on.payload, vec![0xa0, 0x4d, 0x03, 0x01]);
    let navi_duck = tuner::encode_navi_interrupt_cmd(true, true);
    assert_eq!(navi_duck.msg_id, 0x0187);
    assert_eq!(navi_duck.payload, vec![0xa0, 0x4d, 0x02, 0x01]);
    let navi_off = tuner::encode_navi_interrupt_off_cmd();
    assert_eq!(navi_off.msg_id, 0x0187);
    assert_eq!(navi_off.payload, vec![0xa0, 0x4d, 0x01, 0x01]);
    let siri_on = tuner::encode_ringtone_prompt_cmd(true);
    assert_eq!(siri_on.msg_id, 0x01b4);
    assert_eq!(siri_on.payload, vec![0xa0, 0x68, 0x18, 0x10]);
    let siri_off = tuner::encode_ringtone_prompt_cmd(false);
    assert_eq!(siri_off.msg_id, 0x01b4);
    assert_eq!(siri_off.payload, vec![0xa0, 0x68, 0x10, 0x18]);
    let call_on = tuner::encode_bthf_source_cmd(true);
    assert_eq!(call_on.msg_id, 0x01b4);
    assert_eq!(call_on.payload, vec![0xa0, 0x68, 0x13, 0x10]);
    let call_off = tuner::encode_bthf_source_cmd(false);
    assert_eq!(call_off.msg_id, 0x01b4);
    assert_eq!(call_off.payload, vec![0xa0, 0x68, 0x10, 0x13]);

    // 2. Verify Stock 0x019b priority order (bit 7 NAVI > bit 5 BTHF > bit 6 RINGTONE > Media).
    assert_eq!(
        resolve_amp_volume_stream(true, true, true),
        AudioStream::Navigation
    );
    assert_eq!(
        resolve_amp_volume_stream(false, true, true),
        AudioStream::Telephony
    );
    assert_eq!(
        resolve_amp_volume_stream(false, false, true),
        AudioStream::Voice
    );
    assert_eq!(
        resolve_amp_volume_stream(false, false, false),
        AudioStream::Media
    );

    let mut st = VipLinkState::new();
    let send = |st: &mut VipLinkState, msg_id: u16, payload: &[u8]| -> Vec<CarEvent> {
        let raw = VipMessage {
            msg_id,
            payload: payload.to_vec(),
        }
        .encode();
        st.on_rx_frame(&raw, false).1
    };

    // Baseline full-mask Media vol = 12 (all group flags 0).
    assert_eq!(
        send(
            &mut st,
            0x019b,
            &[0xff, 0x1f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 12]
        ),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 12,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );

    // Full-mask with bit 7 (AMP_NAVI_VOL, byte offset 2+7 = 9) = 1 and bit 11 (AMP_VOL) = 28.
    assert_eq!(
        send(
            &mut st,
            0x019b,
            &[0xff, 0x1f, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 28]
        ),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 28,
            max: 63,
            muted: false,
            stream: AudioStream::Navigation,
        })]
    );
    assert_eq!(st.active_amp_volume_stream(), AudioStream::Navigation);

    // Partial-mask sending ONLY bit 11 (AMP_VOL = 31) keeps sticky Navigation stream!
    assert_eq!(
        send(&mut st, 0x019b, &[0x80, 0x10, 31]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 31,
            max: 63,
            muted: false,
            stream: AudioStream::Navigation,
        })]
    );

    // Partial-mask clearing ONLY bit 7 (mask bit 7 = byte0 0x80, byte1 0x01, val = 0) updates
    // sticky state silently back to Media without firing a spurious VolumeChanged event.
    assert!(send(&mut st, 0x019b, &[0x80, 0x01, 0x00]).is_empty());
    assert_eq!(st.active_amp_volume_stream(), AudioStream::Media);

    // P1-1 regression: partial-mask 0x019b mute update ([0x02, 0x01] without bit 11 AMP_VOL)
    // after NAVI vol=31 cleared back to Media MUST report Media's cached level (12), NOT 31!
    assert_eq!(
        send(&mut st, 0x019b, &[0x02, 0x01]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 12,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );
    assert_eq!(
        send(&mut st, 0x019b, &[0x02, 0x00]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 12,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );

    // Entertainment mute (0x01aa) after Nav adjustment reports last Media level (12), not Nav (31)!
    assert_eq!(
        send(&mut st, 0x01aa, &[0x02]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 12,
            max: 63,
            muted: true,
            stream: AudioStream::Media,
        })]
    );
    assert_eq!(
        send(&mut st, 0x01aa, &[0x01]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 12,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );

    // Partial-mask with bit 5 (AMP_BTHF_VOL = 1) + bit 6 (AMP_RINGTONE_VOL = 1) + bit 11 (AMP_VOL = 24):
    // mask = (1<<5)|(1<<6)|(1<<11) -> byte0 = 0x80 | 0x60 = 0xe0, byte1 = 0x10.
    // Stock priority: BTHF (bit 5) wins over RINGTONE (bit 6) -> Telephony!
    assert_eq!(
        send(&mut st, 0x019b, &[0xe0, 0x10, 1, 1, 24]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 24,
            max: 63,
            muted: false,
            stream: AudioStream::Telephony,
        })]
    );

    // Clear bit 5 (BTHF = 0) while bit 6 (RINGTONE) remains sticky = 1; send bit 11 = 20 -> Voice!
    // mask = (1<<5)|(1<<11) -> byte0 = 0x80 | 0x20 = 0xa0, byte1 = 0x10.
    assert_eq!(
        send(&mut st, 0x019b, &[0xa0, 0x10, 0, 20]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 20,
            max: 63,
            muted: false,
            stream: AudioStream::Voice,
        })]
    );

    // Clear bit 6 (RINGTONE = 0) and send bit 11 = 15 -> returns cleanly to Media!
    // mask = (1<<6)|(1<<11) -> byte0 = 0x80 | 0x40 = 0xc0, byte1 = 0x10.
    assert_eq!(
        send(&mut st, 0x019b, &[0xc0, 0x10, 0, 15]),
        vec![CarEvent::Audio(AudioEvent::VolumeChanged {
            level: 15,
            max: 63,
            muted: false,
            stream: AudioStream::Media,
        })]
    );
    assert_eq!(st.active_amp_volume_stream(), AudioStream::Media);
}

#[test]
fn cmu_production_swc_button_map_replays_real_car_drive3_frames() {
    let mut st = VipLinkState::new();
    let send = |st: &mut VipLinkState, msg_id: u16, payload: &[u8]| {
        let frame = VipMessage {
            msg_id,
            payload: payload.to_vec(),
        }
        .encode();
        st.on_rx_frame(&frame, false).1
    };

    // Real-car <CMU_PRODUCTION> JCI_KEY_CONFIG.xml mapping verified on live vehicle capture:
    // - SW2 B1 0x0098 = JCI_KEY_VR (Push-to-Speak) -> CarKey::SwcVoice
    // - SW2 B2 0x0099 = JCI_KEY_PICKUP            -> CarKey::SwcCallAnswer
    // - SW2 B3 0x009a = JCI_KEY_HANGUP            -> CarKey::SwcCallHangup
    // - SW4    0x00b2 = Commander Home            -> CarKey::Home
    // - SW4    0x00b3 = Commander Back            -> CarKey::Back
    // - SW1 B5 0x008f = JCI_KEY_MODE              -> CarKey::Music (NOT SwcVoice!)
    let cases = [
        (0x008bu16, CarKey::SwcVolumeDown),
        (0x008cu16, CarKey::SwcVolumeUp),
        (0x008du16, CarKey::SwcTrackNext),
        (0x008eu16, CarKey::SwcTrackPrev),
        (0x008fu16, CarKey::Music),
        (0x0090u16, CarKey::SwcMute),
        (0x0098u16, CarKey::SwcVoice),
        (0x0099u16, CarKey::SwcCallAnswer),
        (0x009au16, CarKey::SwcCallHangup),
        (0x00a7u16, CarKey::Music),
        // Drive #9a boot-009 t=132.314s live capture + vim_app .data @ 0x30450 (SW3 B4 KEY_R=19):
        (0x00a8u16, CarKey::Nav),
        (0x00aau16, CarKey::CommanderUp),
        (0x00abu16, CarKey::CommanderPush),
        (0x00acu16, CarKey::CommanderDown),
        (0x00adu16, CarKey::CommanderLeft),
        (0x00aeu16, CarKey::CommanderRight),
        (0x00b2u16, CarKey::Home),
        (0x00b3u16, CarKey::Back),
        (0x00b4u16, CarKey::Nav),
        (0x00b5u16, CarKey::Music),
        (0x00b6u16, CarKey::Favorites),
    ];

    for (msg_id, expected_key) in cases {
        assert_eq!(
            send(&mut st, msg_id, &[0x01]),
            vec![CarEvent::Input(InputEvent::Button {
                key: expected_key,
                pressed: true,
            })],
            "VIP RX 0x{msg_id:04x} [01] must decode to {expected_key:?} press"
        );
        // Repeated [01] while held down must be deduplicated cleanly.
        assert!(
            send(&mut st, msg_id, &[0x01]).is_empty(),
            "VIP RX 0x{msg_id:04x} repeated [01] must deduplicate while held"
        );
        assert_eq!(
            send(&mut st, msg_id, &[0x00]),
            vec![CarEvent::Input(InputEvent::Button {
                key: expected_key,
                pressed: false,
            })],
            "VIP RX 0x{msg_id:04x} [00] must decode to {expected_key:?} release"
        );
    }

    // Resistor-ladder fault MsgIDs from `vim_app::keyapp_ButtonGroupIdToStr` (Short to Ground / Open)
    // MUST remain unmapped and emit zero button events!
    for fault_id in [
        0x0095u16, 0x0096, 0x0097, 0x00a2, 0x00a3, 0x00a4, 0x00af, 0x00b0, 0x00b1,
    ] {
        assert!(
            send(&mut st, fault_id, &[0x01]).is_empty(),
            "resistor ladder fault MsgID 0x{fault_id:04x} must never emit a button press"
        );
        assert!(
            send(&mut st, fault_id, &[0x00]).is_empty(),
            "resistor ladder fault MsgID 0x{fault_id:04x} must never emit a button release"
        );
    }
}

#[test]
fn last_mode_status_0x0242_decodes_and_encodes_0x0240_set_last_mode() {
    let req = crate::tuner::encode_get_last_mode_cmd();
    assert_eq!(req.msg_id, crate::tuner::MSG_AM_GET_LAST_MODE);
    assert_eq!(req.payload, vec![0xff]);

    let set_lm = crate::tuner::encode_set_last_mode_cmd(
        crate::tuner::LAST_MODE_SRC_CARPLAY,
        crate::tuner::AUDIO_SRC_FM,
        crate::tuner::AUDIO_SRC_FM,
    );
    assert_eq!(set_lm.msg_id, crate::tuner::MSG_AM_SET_LAST_MODE);
    assert_eq!(set_lm.payload, vec![0x23, 0x03, 0x03]);

    // Truncated <8B frames fail closed.
    assert!(decode_last_mode_status(&[0x02, 0x03, 0x03]).is_none());

    // Exact 8-byte 0x0242 payload verified in libjcimod_am.so @ 0xb15c:
    // [ent_mute=0x02(muted), active=0x03(FM), prev=0x03(FM), broadcast=0x03(FM), cur=0x03(FM), cd=0, cd_type=0, aux=0]
    let mut st = VipLinkState::new();
    let lm_frame = VipMessage {
        msg_id: MSG_LAST_MODE_STATUS,
        payload: vec![0x02, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00],
    }
    .encode();
    let _ = st.on_rx_frame(&lm_frame, false);

    let decoded = st.last_mode_status().expect("0x0242 decoded");
    assert_eq!(decoded.entertainment_mute_raw, 0x02);
    assert_eq!(decoded.entertainment_muted(), Some(true));
    assert_eq!(decoded.last_active_src, 0x03);
    assert_eq!(decoded.last_prev_src, 0x03);
    assert_eq!(decoded.last_broadcast_src, 0x03);
    assert_eq!(decoded.current_src, 0x03);

    // Unmuted CARPLAY LastModeStatus matches live Stock 74.00.324A push-to-start readback.
    let mut st_cp = VipLinkState::new();
    let lm_cp = VipMessage {
        msg_id: MSG_LAST_MODE_STATUS,
        payload: vec![0x01, 0x23, 0x03, 0x03, 0x10, 0x00, 0x00, 0x00],
    }
    .encode();
    let _ = st_cp.on_rx_frame(&lm_cp, false);
    let dec_cp = st_cp.last_mode_status().expect("0x0242 CARPLAY decoded");
    assert_eq!(dec_cp.entertainment_muted(), Some(false));
    assert_eq!(dec_cp.last_active_src, crate::tuner::LAST_MODE_SRC_CARPLAY);
    assert_eq!(dec_cp.current_src, crate::tuner::AUDIO_SRC_CMUMEDIA);
}

#[test]
fn wheel_speed_0x0100_decodes_real_mazda_captures_and_rejects_sna() {
    // Exact stationary real-car Mazda3 capture (Drive #2..#8): 0f 1027 1027 1027 1027 -> 0.0 km/h
    assert_eq!(
        decode_wheel_speed_kph_x10(&[0x0f, 0x10, 0x27, 0x10, 0x27, 0x10, 0x27, 0x10, 0x27]),
        Some(0)
    );

    // 15.00 km/h (10000 + 1500 = 11500 = 0x2cec) -> 150 (15.0 km/h)
    let v15 = 11_500u16.to_le_bytes();
    assert_eq!(
        decode_wheel_speed_kph_x10(&[0x0f, v15[0], v15[1], v15[0], v15[1], v15[0], v15[1], v15[0], v15[1]]),
        Some(150)
    );

    // 20.00 km/h (10000 + 2000 = 12000 = 0x2ee0) -> 200 (20.0 km/h)
    let v20 = 12_000u16.to_le_bytes();
    assert_eq!(
        decode_wheel_speed_kph_x10(&[0x0f, v20[0], v20[1], v20[0], v20[1], v20[0], v20[1], v20[0], v20[1]]),
        Some(200)
    );

    // Partial PID mask (front two wheels only, 0x03) with one SNA/fault (0xFFFF > 40000) ignored
    assert_eq!(
        decode_wheel_speed_kph_x10(&[0x03, v20[0], v20[1], 0xff, 0xff]),
        Some(200)
    );

    // Reverse roll (9500 = -5.00 km/h) reports unsigned magnitude 50 (5.0 km/h)
    let vrev = 9_500u16.to_le_bytes();
    assert_eq!(decode_wheel_speed_kph_x10(&[0x01, vrev[0], vrev[1]]), Some(50));

    // All-SNA or truncated/empty frames return None
    assert_eq!(decode_wheel_speed_kph_x10(&[0x01, 0xff, 0xff]), None);
    assert_eq!(decode_wheel_speed_kph_x10(&[0x0f, 0x10, 0x27]), None);
    assert_eq!(decode_wheel_speed_kph_x10(&[0x00, 0x10, 0x27]), None);
    assert_eq!(decode_wheel_speed_kph_x10(&[]), None);

    // Integration through VipLinkState: updates wheel_speed_kph_x10() silently (0 HAL_EVENT spam!)
    let mut st = VipLinkState::new();
    let frame = VipMessage {
        msg_id: MSG_WHEEL_SPEED,
        payload: vec![0x0f, v20[0], v20[1], v20[0], v20[1], v20[0], v20[1], v20[0], v20[1]],
    }
    .encode();
    let (_, events) = st.on_rx_frame(&frame, false);
    assert!(events.is_empty(), "0x0100 must not spam HAL_EVENT at 10 Hz");
    assert_eq!(st.wheel_speed_kph_x10(), Some(200));
}

#[test]
fn sys_hello_preserves_desired_cam_pwr_en_during_boot_detect_window() {
    let mut st = VipLinkState::new();
    st.set_desired_cam_pwr_en(Some(true));
    let hello = VipMessage::empty(MSG_SYS_HELLO).encode();
    let _ = st.on_rx_frame(&hello, false);
    let (_, ack_sd) = st.next_tx_frame();
    let _ = st.on_rx_frame(&FRAME_IDLE, ack_sd);

    let mut replies = Vec::new();
    for _ in 0..3 {
        let (tx, sd) = st.next_tx_frame();
        if let RxFrame::Data(m) = decode_rx(&tx) {
            replies.push((m.msg_id, m.payload));
        }
        let _ = st.on_rx_frame(&FRAME_IDLE, sd);
        let (_, sd2) = st.next_tx_frame();
        let _ = st.on_rx_frame(&FRAME_ACK, sd2);
    }
    assert_eq!(
        replies,
        vec![
            (MSG_SPI_COMM_READY, vec![]),
            (MSG_MIC_PWR_EN, vec![b'1']),
            (MSG_CAM_PWR_EN, vec![b'1']),
        ]
    );
}
