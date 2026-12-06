use super::*;
use crate::vip::{decode_rx, RxFrame};

#[test]
fn verified_vbs_radio_tx_and_na_step_conversion_match_stock_binaries() {
    // Exact NA FM step conversion (`libjcimod_radio.so @ 0x16a24, 0x16d98 = 87.7, 0x16da0 = 0.2`)
    assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 87_700), 1);
    assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 89_900), 12);
    assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 91_500), 20);
    assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 101_500), 70);
    assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 107_900), 102);
    assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 1), Some(87_700));
    assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 12), Some(89_900));
    assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 102), Some(107_900));
    assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 0), None);
    assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 103), None);

    // Exact NA AM step conversion (`libjcimod_radio.so @ 0x16f94, 0x17258 = 530, step = 10`)
    assert_eq!(freq_khz_to_na_step(TunerBand::Am, 530), 1);
    assert_eq!(freq_khz_to_na_step(TunerBand::Am, 1_010), 49);
    assert_eq!(freq_khz_to_na_step(TunerBand::Am, 1_710), 119);
    assert_eq!(na_step_to_freq_khz(TunerBand::Am, 1), Some(530));
    assert_eq!(na_step_to_freq_khz(TunerBand::Am, 119), Some(1_710));
    assert_eq!(na_step_to_freq_khz(TunerBand::Am, 0), None);
    assert_eq!(na_step_to_freq_khz(TunerBand::Am, 120), None);

    // DirectControl 0x01a1 (`VBS_RADIO_DirectControl_svc @ 0x17de0`)
    let tune = encode_tune_cmd(TunerBand::Fm, 89_900);
    assert_eq!(tune.msg_id, MSG_RADIO_DIRECT_CONTROL);
    assert_eq!(tune.payload, vec![0xA0, 0x09, 12, 0, 0, 0, 0, 0]);
    let wire = tune.encode();
    assert!(matches!(decode_rx(&wire), RxFrame::Data(ref m) if m == &tune));

    // Manual step tune 0x0192 (`VBS_RADIO_Tune_Request_svc @ 0x163c8`) + P2-2 clamping (1..=127)
    let up = encode_step_tune_cmd(true, 1);
    assert_eq!(up.msg_id, MSG_RADIO_TUNE_SEEK);
    assert_eq!(up.payload, vec![0xA0, 0x01, 0x01]);
    let down = encode_step_tune_cmd(false, 2);
    assert_eq!(down.msg_id, MSG_RADIO_TUNE_SEEK);
    assert_eq!(down.payload, vec![0xA0, 0x02, 0xFE]); // two's complement (-2 & 0xff)
    assert_eq!(encode_step_tune_cmd(true, 0).payload, vec![0xA0, 0x01, 1]);
    assert_eq!(encode_step_tune_cmd(true, 200).payload, vec![0xA0, 0x01, 127]);
    assert_eq!(
        encode_step_tune_cmd(false, 200).payload,
        vec![0xA0, 0x02, 127u8.wrapping_neg()]
    );

    // Seek 0x0192 (`VBS_RADIO_Seek_Request_svc @ 0x165d0`)
    assert_eq!(
        encode_seek_cmd(true),
        VipMessage {
            msg_id: MSG_RADIO_TUNE_SEEK,
            payload: vec![0xA0, 0x03, 0x01],
        }
    );

    // SourceSelect 0x01b4 (`libjcimod_am.so::VBS_AM_SourceSelect_svc @ 0x5f2c`)
    assert_eq!(
        encode_audio_route_cmd(true, TunerBand::Fm),
        VipMessage {
            msg_id: MSG_AM_SOURCE_SELECT,
            payload: vec![0xA0, 0x68, AUDIO_SRC_FM, AUDIO_SRC_CMUMEDIA],
        }
    );
    assert_eq!(
        encode_audio_route_cmd(false, TunerBand::Fm),
        VipMessage {
            msg_id: MSG_AM_SOURCE_SELECT,
            payload: vec![0xA0, 0x68, AUDIO_SRC_CMUMEDIA, AUDIO_SRC_FM],
        }
    );

    // Volume / Mute 0x0187 & TAU Status Poll 0x01d5
    assert_eq!(encode_tau_volume_cmd(40).payload, vec![0xA0, 0x25, 40]);
    assert_eq!(encode_tau_volume_cmd(99).payload, vec![0xA0, 0x25, 64]);
    assert_eq!(encode_tau_mute_cmd(true, 1).payload, vec![0xA0, 0x24, 0x02, 1]);
    assert_eq!(encode_tau_mute_cmd(false, 1).payload, vec![0xA0, 0x24, 0x01, 1]);
    assert_eq!(
        encode_tau_status_poll_cmd(),
        VipMessage {
            msg_id: MSG_RADIO_TAU_STATUS_POLL,
            payload: vec![0x95, 0x01],
        }
    );
}

#[test]
fn verified_vbs_radio_rx_pid_bitmask_unpackers_roundtrip_over_20_byte_wire() {
    // 1. 0x0198 PSN_Status: bit0 [mode=0, band=FM(0)], bit1 step=70 (101.5 MHz), bit2 "WIBA-FM "
    let psn =
        TauPsnStatus::from_na_tuned(TunerBand::Fm, 101_500, RADIO_MODE_NORMAL, Some("WIBA-FM "));
    let psn_msg = psn.to_vip_message();
    assert_eq!(psn_msg.msg_id, MSG_PSN_STATUS);
    assert_eq!(psn_msg.payload[0], 0x07); // bits 0|1|2
    assert_eq!(&psn_msg.payload[1..5], &[0x00, 0x00, 70, 0x00]); // mode, band, step_le
    assert_eq!(&psn_msg.payload[5..13], b"WIBA-FM ");
    let RxFrame::Data(wire_msg) = decode_rx(&psn_msg.encode()) else {
        panic!("expected valid 20-byte VIP SPI frame");
    };
    assert_eq!(
        decode_vbs_radio_rx(&wire_msg),
        Some(VbsRadioRxMessage::PsnStatus(psn))
    );

    // 2. 0x0196 Radio_Status: bit1 Stereo=1
    let radio = TauRadioStatus {
        ant_b_status: None,
        stereo: Some(true),
        preset_channel: Some(3),
    };
    let rmsg = radio.to_vip_message();
    assert_eq!(rmsg.payload, vec![0x06, 0x01, 0x03]); // bits 1|2 packed sequentially!
    assert_eq!(
        decode_vbs_radio_rx(&rmsg),
        Some(VbsRadioRxMessage::RadioStatus(radio))
    );

    // 3. 0x0197 RDS_Status with 2-byte PID mask (bit0 PTY=14 Jazz + bit2 TP=1 + bit11 PI=0x8A12)
    let rds = TauRdsStatus {
        received_pty: Some(14),
        selected_pty: Some(0),
        tp: Some(true),
        pi_code: Some(0x8A12),
        ..TauRdsStatus::default()
    };
    let rds_msg = rds.to_vip_message();
    assert_eq!(rds_msg.msg_id, MSG_RDS_STATUS);
    // bit7 continuation set on byte 0 (0x80 | bit0 | bit2 = 0x85), byte 1 = bit4 (bit11 = 7+4 -> 0x10)
    assert_eq!(rds_msg.payload, vec![0x85, 0x10, 14, 0, 1, 0x12, 0x8A]);
    assert_eq!(
        decode_vbs_radio_rx(&rds_msg),
        Some(VbsRadioRxMessage::RdsStatus(rds))
    );

    // 4. 0x0195 TAU_Status: bit3 ConnectStandby = 1 (Connected)
    let tau_msg = VipMessage {
        msg_id: MSG_TAU_STATUS,
        payload: vec![1 << 3, TAU_CONNECT_CONNECTED],
    };
    assert_eq!(
        decode_vbs_radio_rx(&tau_msg),
        Some(VbsRadioRxMessage::TauStatus(TauConnectionStatus {
            connect_standby: Some(TAU_CONNECT_CONNECTED),
            ..TauConnectionStatus::default()
        }))
    );

    // 5. 0x01b5 TAU_TestMode_Response: bit0 7-byte RF metrics
    let tm = TauTestModeMetrics {
        electric_strength: 87,
        offset: 1,
        contiguity: 2,
        multipath: 3,
        quality: 90,
        auto_gain: 4,
        pilot: 1,
    };
    assert_eq!(
        decode_vbs_radio_rx(&tm.to_vip_message()),
        Some(VbsRadioRxMessage::TestMode(tm))
    );
}

#[test]
fn jcitds_binary_rds_reassembles_ps_and_rt_across_noise() {
    let sim = BenchRdsSimulator::new();
    let mut parser = JciTdsParser::new();

    // Inject leading RS-485 line noise before real binary frames
    let mut stream = vec![0x00, 0xff, 0xA5, 0x11, 0x42];
    stream.extend_from_slice(&sim.generate_jcitds_bytes(89_900, 0));

    assert!(parser.feed_bytes(&stream));
    assert_eq!(parser.metadata().ps_name.as_deref(), Some("WORT"));
    assert_eq!(
        parser.metadata().radio_text.as_deref(),
        Some("Miles Davis - So What")
    );
    assert_eq!(parser.metadata().pty_code, 14);
    assert_eq!(parser.metadata().pty_label.as_deref(), Some("Jazz"));
    assert_eq!(parser.metadata().pi_code, Some(0x8A12));
    assert!(parser.metadata().stereo);

    // Advance 30s -> track rotates and A/B flag toggles, cleanly replacing RadioText!
    let next_bytes = sim.generate_jcitds_bytes(89_900, 30_000);
    assert!(parser.feed_bytes(&next_bytes));
    assert_eq!(
        parser.metadata().radio_text.as_deref(),
        Some("Bill Evans - Waltz for Debby")
    );
}

#[test]
fn jcitds_ascii_diagnostic_line_parses_and_rejects_bad_checksum() {
    let mut parser = JciTdsParser::new();
    let line = encode_tds_ascii_line(&RdsMetadata {
        pi_code: Some(0x6F04),
        ps_name: Some("WERN".into()),
        radio_text: Some("All Things Considered".into()),
        pty_code: 22,
        pty_label: Some("Public".into()),
        stereo: true,
        tp: false,
        ta: false,
        hd_subchannel: Some(2),
    });
    assert!(parser.feed_bytes(line.as_bytes()));
    assert_eq!(parser.metadata().ps_name.as_deref(), Some("WERN"));
    assert_eq!(
        parser.metadata().radio_text.as_deref(),
        Some("All Things Considered")
    );
    assert_eq!(parser.metadata().hd_subchannel, Some(2));

    // Corrupt checksum must be rejected
    assert!(!parser.feed_bytes(b"$TDS,PS=BAD,ST=0*00\n"));
    assert_eq!(parser.metadata().ps_name.as_deref(), Some("WERN"));
    assert!(parser.bad_frames >= 1);
}

#[test]
fn tuner_controller_presets_step_seek_and_rds_reset_on_retune() {
    let sim = BenchRdsSimulator::new();
    let mut ctrl = FmTunerController::new();
    assert_eq!(ctrl.freq_khz(), 89_900);
    assert_eq!(ctrl.active_preset(), Some(0));

    // Feed RDS for 89.9 WORT
    let ev = ctrl.on_rs485_bytes(&sim.generate_jcitds_bytes(89_900, 0));
    assert!(ev.is_some());
    assert_eq!(ctrl.rds().ps_name.as_deref(), Some("WORT"));

    // Cycle preset -> 91.5 WERN; stale RDS clears cleanly!
    let (vip_cmd, tuned_ev) = ctrl.cycle_preset(1).unwrap();
    assert_eq!(vip_cmd.msg_id, MSG_RADIO_DIRECT_CONTROL);
    assert_eq!(ctrl.freq_khz(), 91_500);
    assert_eq!(ctrl.rds().radio_text, None);
    assert!(matches!(
        tuned_ev,
        CarEvent::Tuner(TunerEvent::Tuned {
            freq_khz: 91_500,
            ..
        })
    ));

    // Seek next simulated station up from 91.5 -> 94.1 WJJO via verified 0x0198 + 0x0196 + 0x0197 + 0x01b5
    let next_sim = sim.seek_next(ctrl.freq_khz(), true);
    assert_eq!(next_sim, 94_100);
    let psn = sim.simulate_vip_psn_status(TunerBand::Fm, next_sim);
    let radio = sim.simulate_vip_radio_status(TunerBand::Fm, next_sim);
    let rds = sim.simulate_vip_rds_status(TunerBand::Fm, next_sim).unwrap();
    let metrics = sim.simulate_vip_test_mode(TunerBand::Fm, next_sim);
    assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::PsnStatus(psn)).is_some());
    assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::RadioStatus(radio)).is_some());
    assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::RdsStatus(rds)).is_some());
    let ev2 = ctrl
        .on_vbs_radio_rx(VbsRadioRxMessage::TestMode(metrics))
        .expect("expected signal strength update");
    assert!(matches!(
        ev2,
        CarEvent::Tuner(TunerEvent::Tuned {
            freq_khz: 94_100,
            stereo: true,
            signal_strength: 84,
            station_name: Some(ref ps),
            ..
        }) if ps == "WJJO"
    ));
    assert_eq!(ctrl.rds().pi_code, Some(0x71C0));
    assert_eq!(ctrl.rds().pty_label.as_deref(), Some("Rock"));

    // P2-1: Band-only 0x0198 transition (FM -> AM, no freq_step) holds off emitting synthetic 530 kHz
    // until the follow-up step frame arrives!
    let am_band_only = TauPsnStatus {
        mode: Some(RADIO_MODE_NORMAL),
        raw_band: Some(RADIO_BAND_AM_MW),
        band: Some(TunerBand::Am),
        freq_step: None,
        freq_khz: None,
        ps_name: None,
        has_ps_field: false,
    };
    assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::PsnStatus(am_band_only)).is_none());
    let am_step_only = TauPsnStatus {
        mode: None,
        raw_band: None,
        band: None,
        freq_step: Some(49), // 1010 kHz
        freq_khz: None,
        ps_name: None,
        has_ps_field: false,
    };
    assert!(matches!(
        ctrl.on_vbs_radio_rx(VbsRadioRxMessage::PsnStatus(am_step_only)),
        Some(CarEvent::Tuner(TunerEvent::Tuned {
            band: TunerBand::Am,
            freq_khz: 1_010,
            ..
        }))
    ));
}

#[test]
fn p0_4_vip_radio_bounds_and_default_rx_gate() {
    // Out-of-range steps (step=0, step=103 FM, step=120 AM) and truncated/corrupt masks fail closed!
    let bad_fm_zero_step = VipMessage {
        msg_id: MSG_PSN_STATUS,
        payload: vec![0x03, RADIO_MODE_NORMAL, RADIO_BAND_FM, 0x00, 0x00],
    };
    let Some(VbsRadioRxMessage::PsnStatus(psn0)) = decode_vbs_radio_rx(&bad_fm_zero_step) else {
        panic!("expected PSN envelope with None freq_khz");
    };
    assert_eq!(psn0.freq_khz, None);

    let bad_fm_oob_step = VipMessage {
        msg_id: MSG_PSN_STATUS,
        payload: vec![0x03, RADIO_MODE_NORMAL, RADIO_BAND_FM, 103, 0x00],
    };
    let Some(VbsRadioRxMessage::PsnStatus(psn_oob)) = decode_vbs_radio_rx(&bad_fm_oob_step) else {
        panic!("expected PSN envelope");
    };
    assert_eq!(psn_oob.freq_khz, None);

    let bad_am_oob_step = VipMessage {
        msg_id: MSG_PSN_STATUS,
        payload: vec![0x03, RADIO_MODE_NORMAL, RADIO_BAND_AM_MW, 120, 0x00],
    };
    let Some(VbsRadioRxMessage::PsnStatus(psn_am)) = decode_vbs_radio_rx(&bad_am_oob_step) else {
        panic!("expected AM PSN envelope");
    };
    assert_eq!(psn_am.freq_khz, None);

    // Truncated PSN (bit2 PS set but missing 8 bytes) & unknown mask bits must return None
    assert!(decode_psn_status(&[0x04, b'A', b'B']).is_none());
    assert!(decode_psn_status(&[0x80, 0x00]).is_none());
    assert!(decode_rds_status(&[0x80]).is_none());
    assert!(decode_tau_test_mode(&[0x01, 50, 0]).is_none());

    // VipLinkState ignores VBS_RADIO RX by default, and decodes 0x0198+0x0196+0x01b5 on opt-in!
    let valid_psn = TauPsnStatus::from_na_tuned(
        TunerBand::Fm,
        91_500,
        RADIO_MODE_NORMAL,
        Some("WERN-FM "),
    );
    let wire_psn = valid_psn.to_vip_message().encode();
    let mut link = crate::vip::VipLinkState::new();
    assert!(!link.is_vip_radio_rx_enabled());
    let (_, evs_gated) = link.on_rx_frame(&wire_psn, false);
    assert!(evs_gated.is_empty());

    link.set_vip_radio_rx_enabled(true);
    let (_, evs_opt_in) = link.on_rx_frame(&wire_psn, false);
    assert!(matches!(
        evs_opt_in.as_slice(),
        [CarEvent::Tuner(TunerEvent::Tuned {
            freq_khz: 91_500,
            station_name: Some(ps),
            ..
        })] if ps == "WERN-FM"
    ));

    // Fail-closed: out-of-range FM step (step 103) and band-only AM switch never leak stale FM freq!
    let (_, evs_oob) = link.on_rx_frame(&bad_fm_oob_step.encode(), false);
    assert!(evs_oob.is_empty());
    let band_only_am = VipMessage {
        msg_id: MSG_PSN_STATUS,
        payload: vec![0x01, RADIO_MODE_NORMAL, RADIO_BAND_AM_MW],
    }
    .encode();
    let (_, evs_am_partial) = link.on_rx_frame(&band_only_am, false);
    assert!(evs_am_partial.is_empty());
    // Follow-up step-only AM frame (bit1, step=49 -> 1010 kHz) resolves against cached AM band!
    let step_only_am = VipMessage {
        msg_id: MSG_PSN_STATUS,
        payload: vec![0x02, 49, 0x00],
    }
    .encode();
    let (_, evs_am_tuned) = link.on_rx_frame(&step_only_am, false);
    assert!(matches!(
        evs_am_tuned.as_slice(),
        [CarEvent::Tuner(TunerEvent::Tuned {
            band: TunerBand::Am,
            freq_khz: 1_010,
            station_name: None,
            stereo: false,
            ..
        })]
    ));
}

#[test]
fn p0_5_jcitds_false_sync_stray_dollar_and_huge_fuzz_never_drop_valid_frames() {
    let sim = BenchRdsSimulator::new();
    let mut parser = JciTdsParser::new();

    // 1. False binary sync with plen=255 + false binary sync with bad checksum (plen=40)
    //    + stray '$' byte IMMEDIATELY followed by legitimate WORT frames!
    let mut stream = Vec::new();
    stream.extend_from_slice(&[TDS_SYNC_0, TDS_SYNC_1, 255, 0x01, 0x99]);
    stream.extend_from_slice(&[TDS_SYNC_0, TDS_SYNC_1, 40, 0x01, 0x11, 0x22]);
    stream.push(b'$');
    stream.extend_from_slice(&sim.generate_jcitds_bytes(89_900, 0));

    assert!(parser.feed_bytes(&stream));
    assert_eq!(parser.metadata().ps_name.as_deref(), Some("WORT"));
    assert_eq!(
        parser.metadata().radio_text.as_deref(),
        Some("Miles Davis - So What")
    );

    // 2. Hostile 4 KiB noise chunk followed by valid frame stays strictly bounded <= TDS_MAX_BUF!
    let mut fuzz = vec![0x55u8; 4096];
    fuzz.extend_from_slice(&sim.generate_jcitds_bytes(91_500, 0));
    parser.reset_station();
    assert!(parser.feed_bytes(&fuzz));
    assert!(parser.buf.len() <= TDS_MAX_BUF);
    assert_eq!(parser.metadata().ps_name.as_deref(), Some("WERN-FM"));
}

#[test]
fn p1_7_valid_frame_accounting_cr_terminator_and_empty_ascii_sanitization() {
    let mut parser = JciTdsParser::new();

    // 1. Checksummed binary frame with truncated payload increments bad_frames ONLY (never valid_frames).
    let truncated = encode_tds_binary(TDS_FRAME_RDS_GROUP_0A, &[0x01, 0x02]);
    assert!(!parser.feed_bytes(&truncated));
    assert_eq!(parser.valid_frames, 0);
    assert_eq!(parser.bad_frames, 1);

    // 2. Group 2A CR terminator at segment 2 must NOT be clobbered by out-of-order segment 4!
    let mut g2 = Vec::new();
    g2.extend_from_slice(&encode_tds_group_2a(false, 0, *b"Hell"));
    g2.extend_from_slice(&encode_tds_group_2a(false, 1, *b"o Wo"));
    g2.extend_from_slice(&encode_tds_group_2a(false, 2, [b'r', b'l', 0x0d, b'X']));
    g2.extend_from_slice(&encode_tds_group_2a(false, 4, *b"JUNK"));
    assert!(parser.feed_bytes(&g2));
    assert_eq!(parser.metadata().radio_text.as_deref(), Some("Hello Worl"));

    // 3. Empty ASCII PS= and RT= normalize to None (never Some("")), and control chars are sanitized.
    let body = "TDS,PS=,RT=   ,PTY=0,ST=0";
    let xor = body.bytes().fold(0u8, |a, b| a ^ b);
    let empty_line = format!("${body}*{xor:02X}\n");
    let _ = parser.feed_bytes(empty_line.as_bytes());
    assert_eq!(parser.metadata().ps_name, None);
    assert_eq!(parser.metadata().radio_text, None);
}

#[test]
fn verified_uart5_rs485_constants_and_non_colliding_vbs_ids() {
    use crate::vip::{
        HW_RS485_BUF_EN_GPIO, MSG_ENGINE_INFO_1, MSG_REVERSE_LAMP, MSG_SPI_COMM_READY,
        MSG_VBS_READY, MSG_WHEEL_SPEED, MSG_YAW_RATE,
    };

    assert_eq!(RS485_UART_DEV, "/dev/ttymxc4");
    assert_eq!(RS485_BAUD, 500_000);
    assert_eq!(RS485_BUF_EN_GPIO, 102);
    assert_eq!(RS485_BUF_EN_GPIO, HW_RS485_BUF_EN_GPIO);
    assert_eq!(RS485_RX_BUF_BYTES, 16_384);

    let verified_non_radio = [
        MSG_WHEEL_SPEED,
        MSG_YAW_RATE,
        MSG_REVERSE_LAMP,
        MSG_ENGINE_INFO_1,
        MSG_VBS_READY,
        MSG_SPI_COMM_READY,
        0x0175,
    ];
    let verified_radio_and_am = [
        MSG_RADIO_TEST_CTRL,
        MSG_RADIO_RDS_CTRL,
        MSG_AM_VOLUME_MUTE,
        MSG_AM_AUDIO_SETTINGS,
        MSG_RADIO_TUNE_SEEK,
        MSG_TAU_STATUS,
        MSG_RADIO_STATUS,
        MSG_RDS_STATUS,
        MSG_PSN_STATUS,
        MSG_HD_RADIO_STATUS,
        MSG_AM_SOUND_SELECT,
        MSG_RADIO_HD_PSD_REQ,
        MSG_RADIO_DIRECT_CONTROL,
        MSG_TAU_SOURCE_CHANGE,
        MSG_AM_SOURCE_SELECT,
        MSG_TAU_TEST_MODE_RESP,
        MSG_RADIO_TEXT_REQ,
        MSG_RDS_TEXT_RESP,
        MSG_RADIO_HD_SIS_REQ,
        MSG_RADIO_TAU_STATUS_POLL,
    ];
    for id in verified_radio_and_am {
        assert!(
            !verified_non_radio.contains(&id),
            "verified VBS_RADIO/VBS_AM id 0x{id:04x} collides with verified vim_app VBS ID"
        );
    }
}
