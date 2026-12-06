//! Exhaustive unit & integration tests for `greenlight-sync` (Issue #4, Milestones 1 & 2).
//!
//! Covers:
//! - NIST FIPS 180-4 SHA-256 & SHA-512 vectors
//! - Official RFC 8032 §7.1 Ed25519 Test Vectors 1, 2, 3 + canonical/forged rejection
//! - Renesas VIP ATOD (0x0081 / 0x0083) two-point DPS-150 calibration & frame decoding
//! - Bounded Post-Drive VIP Power-Hold FSM (ceiling, uncalibrated cap, low-voltage debounce,
//!   critical voltage immediate yield, stale ATOD yield, instant MSG_SAFE_SHUTDOWN yield,
//!   FMVSS 111 Reverse inhibit, ACC-ON return, 0.41 s quiesce sequencing)
//! - WL1285Q sequential AP -> STA Wi-Fi controller (exact ordering, fail-closed firewall,
//!   PSK cleanup on error, config injection rejection)
//! - Ed25519-signed OTA manifest verification, RAM staging, rollback-safe A/B commit to CMUBOOT
//! - CLI binary integration tests

use greenlight_hal::{DisplayCommand, PowerCommand};
use greenlight_sync::{
    ABSOLUTE_MAX_HOLD_MS, AtodCalibration, BootSlot, ByteOrder, CryptoError, Ed25519PublicKey,
    Ed25519Signature, Ed25519SigningKey, HomeWifiProfile, MAZDA_GEN1_BOARD_ID, MSG_VIP_ATOD_0081,
    MSG_VIP_ATOD_0083, MockOtaTransport, MockWifiPlatform, OTA_SCHEMA_V1, OtaAsset, OtaAssetKind,
    OtaError, OtaManifest, OtaVerifyPolicy, PostDriveController, PostDrivePolicy, PostDriveState,
    PowerHoldAction, PowerHoldEvent, SampleWidth, Sha256, Sha512, SignedOtaEnvelope,
    TrustedKeyring, UNCALIBRATED_MAX_HOLD_MS, WifiError, WifiOp, WifiStaController, YieldReason,
    commit_staged_release_to_cmuboot, decode_atod_frame, stage_verified_release_in_ram,
    verify_signed_envelope,
};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

static TEST_ID: AtomicU64 = AtomicU64::new(1);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(tag: &str) -> Self {
        let id = TEST_ID.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "greenlight-sync-test-{tag}-{}-{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).unwrap();
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

// ── 1. FIPS 180-4 SHA-256/SHA-512 & Official RFC 8032 §7.1 Ed25519 Vectors ───

#[test]
fn sha256_and_sha512_match_nist_vectors() {
    assert_eq!(
        Sha256::hash_bytes(b"abc").to_hex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    let sha512_abc = greenlight_sync::crypto::encode_hex(&Sha512::hash_bytes(b"abc"));
    assert_eq!(
        sha512_abc,
        "ddaf35a193617abacc417349ae20413112e6fa4e89a97ea20a9eeee64b55d39a2192992a274fc1a836ba3c23a3feebbd454d4423643ce80e2a9ac94fa54ca49f"
    );
}

#[test]
fn ed25519_matches_official_rfc8032_section_7_1_vectors_and_rejects_forgeries() {
    // RFC 8032 §7.1 TEST 1 (empty message)
    let sk1 = Ed25519SigningKey::from_seed_hex(
        "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60",
    )
    .unwrap();
    assert_eq!(
        sk1.public_key().to_hex(),
        "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a"
    );
    let sig1 = sk1.sign(b"");
    assert_eq!(
        sig1.to_hex(),
        "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e065224901555fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b"
    );
    assert!(sk1.public_key().verify(b"", &sig1).is_ok());

    // RFC 8032 §7.1 TEST 2 (1-byte message 0x72)
    let sk2 = Ed25519SigningKey::from_seed_hex(
        "4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb",
    )
    .unwrap();
    assert_eq!(
        sk2.public_key().to_hex(),
        "3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c"
    );
    let sig2 = sk2.sign(&[0x72]);
    assert_eq!(
        sig2.to_hex(),
        "92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00"
    );
    assert!(sk2.public_key().verify(&[0x72], &sig2).is_ok());

    // RFC 8032 §7.1 TEST 3 (2-byte message 0xaf82)
    let sk3 = Ed25519SigningKey::from_seed_hex(
        "c5aa8df43f9f837bedb7442f31dcb7b166d38535076f094b85ce3a2e0b4458f7",
    )
    .unwrap();
    assert_eq!(
        sk3.public_key().to_hex(),
        "fc51cd8e6218a1a38da47ed00230f0580816ed13ba3303ac5deb911548908025"
    );
    let sig3 = sk3.sign(&[0xaf, 0x82]);
    assert_eq!(
        sig3.to_hex(),
        "6291d657deec24024827e69c3abe01a30ce548a284743a445e3680d7db5ac3ac18ff9b538d16f290ae67f760984dc6594a7c15e9716ed28dc027beceea1ec40a"
    );
    assert!(sk3.public_key().verify(&[0xaf, 0x82], &sig3).is_ok());

    // Reject flipped message bit
    assert_eq!(
        sk3.public_key().verify(&[0xaf, 0x83], &sig3),
        Err(CryptoError::SignatureMismatch)
    );

    // Reject wrong public key
    assert_eq!(
        sk1.public_key().verify(&[0xaf, 0x82], &sig3),
        Err(CryptoError::SignatureMismatch)
    );

    // Reject non-canonical S >= L
    let mut bad_s = sig1.0;
    bad_s[32..64].fill(0xff);
    assert_eq!(
        sk1.public_key().verify(b"", &Ed25519Signature(bad_s)),
        Err(CryptoError::NonCanonicalScalar)
    );

    // Reject non-canonical public key y >= 2^255 - 19
    let mut bad_pk = [0xffu8; 32];
    bad_pk[31] = 0x7f; // 2^255 - 1 >= p
    assert_eq!(
        Ed25519PublicKey(bad_pk).verify(b"", &sig1),
        Err(CryptoError::InvalidPublicKey)
    );
}

// ── 2. VIP ATOD (0x0081 / 0x0083) Calibration & Decoding ─────────────────────

#[test]
fn atod_two_point_calibration_decodes_dps150_battery_sweep_accurately() {
    // Example 10-bit ADC linear scaling: 11.500 V -> raw 652, 14.200 V -> raw 805 (~17.647 mV/LSB)
    let cal = AtodCalibration::from_two_points(
        MSG_VIP_ATOD_0081,
        2,
        SampleWidth::U16(ByteOrder::LittleEndian),
        652,
        11_500,
        805,
        14_200,
    )
    .unwrap();
    assert!(cal.is_calibrated());

    // Check endpoints and midpoint (12.600 V -> ~714) within +/- 10 mV
    assert!((cal.raw_to_mv(652).unwrap() as i32 - 11_500).abs() <= 5);
    assert!((cal.raw_to_mv(805).unwrap() as i32 - 14_200).abs() <= 5);
    let mid_mv = cal.raw_to_mv(714).unwrap();
    assert!((mid_mv as i32 - 12_594).abs() <= 15);

    // Decode from raw VIP SPI payload at byte offset 2 (LE u16)
    let payload = [0x00, 0x01, (714u16 & 0xff) as u8, (714u16 >> 8) as u8];
    let reading = decode_atod_frame(MSG_VIP_ATOD_0081, &payload, &cal).unwrap();
    assert_eq!(reading.raw_adc, 714);
    assert_eq!(reading.voltage_mv, Some(mid_mv));

    // Wrong MsgID ignored when calibrated to 0x0081
    assert!(decode_atod_frame(MSG_VIP_ATOD_0083, &payload, &cal).is_none());

    // Uncalibrated mode logs raw ADC without guessing mV
    let uncal = decode_atod_frame(MSG_VIP_ATOD_0083, &[0x2a, 0x02], &AtodCalibration::Uncalibrated)
        .unwrap();
    assert_eq!(uncal.raw_adc, 0x022a);
    assert_eq!(uncal.voltage_mv, None);
}

// ── 3. Bounded Post-Drive VIP Power-Hold FSM ─────────────────────────────────

fn sample_calibrated_atod() -> AtodCalibration {
    AtodCalibration::from_two_points(
        MSG_VIP_ATOD_0081,
        0,
        SampleWidth::U16(ByteOrder::LittleEndian),
        650,
        11_500,
        800,
        14_200,
    )
    .unwrap()
}

#[test]
fn power_hold_happy_path_quiesces_storage_syncs_and_yields_cleanly_to_deep_sleep() {
    let mut ctrl = PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());

    // 1. ACC OFF -> immediately darkens display, keeps VIP power hold, quiesces SD/USB (<250ms)
    let a1 = ctrl.on_event(1_000, PowerHoldEvent::AccChanged { on: false });
    assert_eq!(
        a1,
        vec![
            PowerHoldAction::Display(DisplayCommand::SetBrightness { level: 0 }),
            PowerHoldAction::Power(PowerCommand::SetPowerHold { hold: true }),
            PowerHoldAction::QuiesceRemovableStorage { deadline_ms: 250 },
        ]
    );
    assert!(matches!(ctrl.state(), PostDriveState::QuiescingStorage { .. }));

    // 2. Storage quiesce completes in 40 ms -> starts WL1285Q Home Wi-Fi STA sync
    let a2 = ctrl.on_event(1_040, PowerHoldEvent::RemovableStorageQuiesced);
    assert_eq!(a2, vec![PowerHoldAction::StartHomeWifiSync]);
    assert!(matches!(ctrl.state(), PostDriveState::HoldingForSync { .. }));

    // 3. Healthy battery voltage telemetry keeps sync running
    assert!(
        ctrl.on_event(5_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 12_450 })
            .is_empty()
    );

    // 4. Sync finishes cleanly -> tears down Wi-Fi STA -> releases VIP power hold (0.002 A sleep!)
    let a4 = ctrl.on_event(18_000, PowerHoldEvent::SyncCompleted);
    assert_eq!(a4, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(ctrl.state(), PostDriveState::TearingDown { .. }));

    let a5 = ctrl.on_event(18_250, PowerHoldEvent::WifiTeardownComplete);
    assert_eq!(
        a5,
        vec![
            PowerHoldAction::Display(DisplayCommand::SetBrightness { level: 0 }),
            PowerHoldAction::Power(PowerCommand::SignalPowerdownReady),
            PowerHoldAction::Power(PowerCommand::SetPowerHold { hold: false }),
        ]
    );
    assert_eq!(
        ctrl.state(),
        &PostDriveState::Sleeping {
            reason: YieldReason::SyncCompleted
        }
    );
}

#[test]
fn power_hold_enforces_wall_clock_ceiling_uncalibrated_cap_and_low_voltage_cutoffs() {
    // A. Uncalibrated ATOD enforces conservative 45 s ceiling even if policy asks for 10 min!
    let uncal_policy = PostDrivePolicy {
        max_hold_ms: 600_000,
        ..PostDrivePolicy::default()
    };
    assert_eq!(
        uncal_policy.effective_max_hold_ms(&AtodCalibration::Uncalibrated),
        UNCALIBRATED_MAX_HOLD_MS
    );
    assert_eq!(
        uncal_policy.effective_max_hold_ms(&sample_calibrated_atod()),
        ABSOLUTE_MAX_HOLD_MS
    );

    let mut ctrl = PostDriveController::new(uncal_policy, AtodCalibration::Uncalibrated);
    ctrl.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    assert!(ctrl.on_event(44_999, PowerHoldEvent::Tick).is_empty());
    let ceil_acts = ctrl.on_event(45_050, PowerHoldEvent::Tick);
    assert_eq!(ceil_acts, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::WallClockCeilingReached { .. },
            ..
        }
    ));

    // B. Sustained low voltage (< 11.9 V) requires 2 consecutive samples; transient dip recovers
    let mut ctrl_lv =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_lv.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_lv.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    assert!(
        ctrl_lv
            .on_event(1_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_800 })
            .is_empty()
    );
    // Recovers back above 11.9 V -> resets streak
    assert!(
        ctrl_lv
            .on_event(2_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 12_100 })
            .is_empty()
    );
    // Two consecutive low samples -> triggers teardown & sleep!
    assert!(
        ctrl_lv
            .on_event(3_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_820 })
            .is_empty()
    );
    let lv_acts = ctrl_lv.on_event(4_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_790 });
    assert_eq!(lv_acts, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl_lv.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::LowBatteryVoltage {
                voltage_mv: 11_790,
                cutoff_mv: 11_900
            },
            ..
        }
    ));

    // C. Single-sample critical voltage (<= 11.5 V) -> IMMEDIATE sleep (zero teardown wait!)
    let mut ctrl_crit =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_crit.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_crit.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    let crit_acts = ctrl_crit.on_event(1_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_450 });
    assert!(crit_acts.contains(&PowerHoldAction::AbortAndTeardownWifiSta));
    assert!(crit_acts.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert!(crit_acts.contains(&PowerHoldAction::Power(PowerCommand::SetPowerHold {
        hold: false
    })));
    assert!(matches!(
        ctrl_crit.state(),
        PostDriveState::Sleeping {
            reason: YieldReason::CriticalBatteryVoltage { .. }
        }
    ));

    // D. Calibrated ATOD telemetry goes stale for 15 s -> yields cleanly!
    let mut ctrl_stale =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_stale.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_stale.on_event(100, PowerHoldEvent::RemovableStorageQuiesced);
    let stale_acts = ctrl_stale.on_event(15_200, PowerHoldEvent::Tick);
    assert_eq!(stale_acts, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl_stale.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::AtodTelemetryStale { .. },
            ..
        }
    ));
}

#[test]
fn power_hold_instant_yield_on_vip_safe_shutdown_and_fmvss111_reverse_inhibit() {
    // Instant yield on MSG_SAFE_SHUTDOWN (0x00e1) mid-sync
    let mut ctrl = PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl.on_event(40, PowerHoldEvent::RemovableStorageQuiesced);
    let acts = ctrl.on_event(5_000, PowerHoldEvent::VipSafeShutdown);
    assert_eq!(
        acts,
        vec![
            PowerHoldAction::AbortAndTeardownWifiSta,
            PowerHoldAction::Display(DisplayCommand::SetBrightness { level: 0 }),
            PowerHoldAction::Power(PowerCommand::SignalPowerdownReady),
            PowerHoldAction::Power(PowerCommand::SetPowerHold { hold: false }),
        ]
    );
    assert_eq!(
        ctrl.state(),
        &PostDriveState::Sleeping {
            reason: YieldReason::VipSafeShutdown
        }
    );

    // FMVSS 111 Reverse Guard: Reverse engaged MUST inhibit ACC-OFF sleep AND SafeShutdown!
    let mut ctrl_rev =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_rev.on_event(0, PowerHoldEvent::ReverseChanged { engaged: true });
    assert!(ctrl_rev.on_event(100, PowerHoldEvent::AccChanged { on: false }).is_empty());
    assert_eq!(ctrl_rev.state(), &PostDriveState::Driving);
    assert!(ctrl_rev.on_event(200, PowerHoldEvent::VipSafeShutdown).is_empty());
    assert_eq!(ctrl_rev.state(), &PostDriveState::Driving);

    // Once Reverse disengages, deferred SafeShutdown completes immediately!
    let after_rev = ctrl_rev.on_event(300, PowerHoldEvent::ReverseChanged { engaged: false });
    assert!(after_rev.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert_eq!(
        ctrl_rev.state(),
        &PostDriveState::Sleeping {
            reason: YieldReason::VipSafeShutdown
        }
    );

    // ACC ON returns mid-sync -> aborts STA, restores CarPlay AP & removable storage!
    let mut ctrl_acc =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_acc.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_acc.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    let ret = ctrl_acc.on_event(3_000, PowerHoldEvent::AccChanged { on: true });
    assert_eq!(
        ret,
        vec![
            PowerHoldAction::AbortAndTeardownWifiSta,
            PowerHoldAction::RestoreCarPlayAp,
            PowerHoldAction::Power(PowerCommand::SetPowerHold { hold: true }),
            PowerHoldAction::Power(PowerCommand::SignalNormalMode),
            PowerHoldAction::ResumeRemovableStorage,
        ]
    );
    assert_eq!(ctrl_acc.state(), &PostDriveState::Driving);
}

// ── 4. WL1285Q Sequential AP -> STA Wi-Fi & Firewall Tests ───────────────────

fn sample_wifi_profile() -> HomeWifiProfile {
    HomeWifiProfile {
        ssid: "GarageNet-24G".into(),
        psk: "super-secret-passphrase".into(),
        iface: "wlan0".into(),
        country_code: "US".into(),
        assoc_timeout_ms: 8_000,
        dhcp_timeout_ms: 6_000,
        ca_bundle_path: PathBuf::from("/etc/ssl/certs/ca-certificates.crt"),
    }
}

#[test]
fn wifi_sta_enforces_exact_ap_to_sta_firewall_order_and_cleans_up_psk() {
    let profile = sample_wifi_profile();
    let conf = profile.render_wpa_supplicant_conf().unwrap();
    assert!(conf.contains("key_mgmt=WPA-PSK"));
    assert!(conf.contains("proto=RSN"));
    assert!(conf.contains("pairwise=CCMP"));

    let mut ctrl = WifiStaController::new(MockWifiPlatform::default());
    let lease = ctrl.connect_sta(&profile).unwrap();
    assert_eq!(lease.ipv4_addr, "192.168.1.42");
    assert!(ctrl.is_sta_active());

    ctrl.teardown_for_sleep().unwrap();
    assert!(!ctrl.is_sta_active());

    let ops = &ctrl.platform().ops;
    assert_eq!(ops[0], WifiOp::StopApServices("wlan0".into()));
    assert_eq!(ops[1], WifiOp::SwitchToManaged("wlan0".into()));
    // Firewall + IPv6 RA drop MUST happen strictly BEFORE writing wpa_supplicant.conf or associating!
    assert_eq!(ops[2], WifiOp::ApplyFirewallAndDropIpv6Ra("wlan0".into()));
    assert!(matches!(ops[3], WifiOp::WriteWpaConfig { .. }));
    assert!(matches!(ops[4], WifiOp::StartWpaSupplicant { .. }));
    assert_eq!(ops[5], WifiOp::WaitAssociated("wlan0".into()));
    assert_eq!(ops[6], WifiOp::AcquireDhcpV4("wlan0".into()));
    assert_eq!(ops[7], WifiOp::StopStaServices("wlan0".into()));
    assert!(matches!(ops[8], WifiOp::RemoveWpaConfig(_)));
    assert_eq!(ops[9], WifiOp::ClearFirewall("wlan0".into()));
    assert_eq!(ops[10], WifiOp::LinkDown("wlan0".into()));
}

#[test]
fn wifi_sta_fails_closed_if_firewall_fails_and_rejects_config_injection() {
    let profile = sample_wifi_profile();

    // Firewall failure -> MUST NOT write wpa_supplicant.conf or invoke wpa_supplicant!
    let mut ctrl = WifiStaController::new(MockWifiPlatform {
        fail_firewall: Some("iptables missing".into()),
        ..MockWifiPlatform::default()
    });
    assert!(matches!(
        ctrl.connect_sta(&profile),
        Err(WifiError::FirewallFailed(_))
    ));
    assert!(
        !ctrl
            .platform()
            .ops
            .iter()
            .any(|op| matches!(op, WifiOp::StartWpaSupplicant { .. } | WifiOp::WriteWpaConfig { .. }))
    );

    // Association failure -> MUST clean up temporary PSK config & firewall!
    let mut ctrl2 = WifiStaController::new(MockWifiPlatform {
        fail_assoc: Some("AP out of range".into()),
        ..MockWifiPlatform::default()
    });
    assert!(matches!(
        ctrl2.connect_sta(&profile),
        Err(WifiError::AssociationTimeout(_))
    ));
    assert!(
        ctrl2
            .platform()
            .ops
            .iter()
            .any(|op| matches!(op, WifiOp::RemoveWpaConfig(_)))
    );
    assert!(
        ctrl2
            .platform()
            .ops
            .iter()
            .any(|op| matches!(op, WifiOp::ClearFirewall(_)))
    );

    // Config injection defenses
    let mut bad_ssid = profile.clone();
    bad_ssid.ssid = "Home\"\npriority=99".into();
    assert!(matches!(
        bad_ssid.validate(),
        Err(WifiError::InvalidConfig(_))
    ));

    let mut short_psk = profile;
    short_psk.psk = "1234567".into();
    assert!(matches!(
        short_psk.validate(),
        Err(WifiError::InvalidConfig(_))
    ));
}

// ── 5. Ed25519-Signed OTA Manifest, RAM Staging & Rollback-Safe A/B Commit ───

#[test]
fn signed_ota_stages_in_ram_and_commits_to_inactive_ab_slot_with_boot_spec_v1() {
    let sk = Ed25519SigningKey::from_seed([0x42u8; 32]);
    let mut keyring = TrustedKeyring::new();
    keyring.add_key("release-2026", sk.public_key());

    let kexec_bytes = b"SIGNED-OC-KEXEC-V2".repeat(64);
    let kernel_bytes = b"SIGNED-ZIMAGE-7.3.8".repeat(128);
    let dtb_bytes = b"SIGNED-IMX6Q-DTB-V2".repeat(32);
    let initramfs_bytes = b"SIGNED-INITRAMFS-V2".repeat(96);
    let fm_db_bytes = b"{\"stations\":[\"WORT 89.9\"]}".to_vec();

    let manifest = OtaManifest {
        schema: OTA_SCHEMA_V1,
        release_id: "greenlight-0.2.0".into(),
        version_code: 20,
        board: MAZDA_GEN1_BOARD_ID.into(),
        issued_epoch_s: 1_765_000_000,
        expires_epoch_s: 1_768_000_000,
        cmdline: None,
        assets: vec![
            OtaAsset {
                kind: OtaAssetKind::KexecModule,
                rel_path: "oc_kexec_greenlight-v2.ko".into(),
                url: "https://ota.example.com/v2/oc_kexec.ko".into(),
                size_bytes: kexec_bytes.len() as u64,
                sha256: Sha256::hash_bytes(&kexec_bytes).to_hex(),
            },
            OtaAsset {
                kind: OtaAssetKind::Kernel,
                rel_path: "zImage-7.3.8-greenlight".into(),
                url: "https://ota.example.com/v2/zImage".into(),
                size_bytes: kernel_bytes.len() as u64,
                sha256: Sha256::hash_bytes(&kernel_bytes).to_hex(),
            },
            OtaAsset {
                kind: OtaAssetKind::Dtb,
                rel_path: "imx6q-mazda-cmu.dtb".into(),
                url: "https://ota.example.com/v2/cmu.dtb".into(),
                size_bytes: dtb_bytes.len() as u64,
                sha256: Sha256::hash_bytes(&dtb_bytes).to_hex(),
            },
            OtaAsset {
                kind: OtaAssetKind::Initramfs,
                rel_path: "initramfs-v2.cpio.gz".into(),
                url: "https://ota.example.com/v2/initramfs.cpio.gz".into(),
                size_bytes: initramfs_bytes.len() as u64,
                sha256: Sha256::hash_bytes(&initramfs_bytes).to_hex(),
            },
            OtaAsset {
                kind: OtaAssetKind::FmStationDb,
                rel_path: "assets/fm-stations.json".into(),
                url: "https://ota.example.com/v2/fm-stations.json".into(),
                size_bytes: fm_db_bytes.len() as u64,
                sha256: Sha256::hash_bytes(&fm_db_bytes).to_hex(),
            },
        ],
    };
    let env = SignedOtaEnvelope::sign("release-2026", &sk, &manifest).unwrap();
    let env_json = serde_json::to_vec(&env).unwrap();

    let mut transport = MockOtaTransport::default();
    transport
        .responses
        .insert("https://ota.example.com/v2/manifest.json".into(), env_json);
    transport
        .responses
        .insert("https://ota.example.com/v2/oc_kexec.ko".into(), kexec_bytes.clone());
    transport
        .responses
        .insert("https://ota.example.com/v2/zImage".into(), kernel_bytes.clone());
    transport
        .responses
        .insert("https://ota.example.com/v2/cmu.dtb".into(), dtb_bytes);
    transport
        .responses
        .insert("https://ota.example.com/v2/initramfs.cpio.gz".into(), initramfs_bytes);
    transport
        .responses
        .insert("https://ota.example.com/v2/fm-stations.json".into(), fm_db_bytes);

    let ram_stage = TempDir::new("ram-stage");
    let cmuboot = TempDir::new("cmuboot-sd");
    let policy = OtaVerifyPolicy {
        expected_board: MAZDA_GEN1_BOARD_ID.into(),
        current_version_code: 10,
        now_epoch_s: 1_765_100_000,
        ..OtaVerifyPolicy::default()
    };

    // Phase 1: Stage & verify into RAM
    let staged = stage_verified_release_in_ram(
        "https://ota.example.com/v2/manifest.json",
        ram_stage.path(),
        &keyring,
        &policy,
        &mut transport,
    )
    .unwrap();
    assert_eq!(staged.assets.len(), 5);
    assert_eq!(staged.manifest.version_code, 20);

    // Phase 2: Commit onto inactive slot (currently running SlotA -> writes SlotB!)
    let committed = commit_staged_release_to_cmuboot(&staged, cmuboot.path(), BootSlot::SlotA).unwrap();
    assert_eq!(committed.target_slot, BootSlot::SlotB);
    let toml = fs::read_to_string(&committed.manifest_path).unwrap();
    assert!(toml.contains("schema = 1"));
    assert!(toml.contains("kexec_module = \"boot-b/oc_kexec_greenlight-v2.ko\""));
    assert!(toml.contains("root=/dev/sda3"));
    assert!(toml.contains("max_unsettled_boots = 2"));
    assert!(toml.contains("defer_on_reverse = true"));
    assert!(toml.contains("escape_hatch = \"hold-back\""));
    assert_eq!(
        fs::read(cmuboot.path().join("boot-b/oc_kexec_greenlight-v2.ko")).unwrap(),
        kexec_bytes
    );

    // Tampered asset download -> MUST fail closed and wipe RAM staging dir!
    transport
        .responses
        .insert("https://ota.example.com/v2/zImage".into(), vec![0x00u8; kernel_bytes.len()]);
    let bad_stage = TempDir::new("bad-stage");
    let err = stage_verified_release_in_ram(
        "https://ota.example.com/v2/manifest.json",
        bad_stage.path(),
        &keyring,
        &policy,
        &mut transport,
    )
    .unwrap_err();
    assert!(matches!(err, OtaError::HashMismatch { .. }));
    assert!(!bad_stage.path().exists(), "failed OTA must clean up RAM stage dir");
}

#[test]
fn signed_ota_rejects_rollback_expiry_wrong_board_http_url_and_path_traversal() {
    let sk = Ed25519SigningKey::from_seed([0x77u8; 32]);
    let mut keyring = TrustedKeyring::new();
    keyring.add_key("rel", sk.public_key());

    let valid_asset = OtaAsset {
        kind: OtaAssetKind::FmStationDb,
        rel_path: "fm.json".into(),
        url: "https://ota.example.com/fm.json".into(),
        size_bytes: 16,
        sha256: Sha256::hash_bytes(&[0u8; 16]).to_hex(),
    };
    let base = OtaManifest {
        schema: OTA_SCHEMA_V1,
        release_id: "rel-1".into(),
        version_code: 5,
        board: MAZDA_GEN1_BOARD_ID.into(),
        issued_epoch_s: 100,
        expires_epoch_s: 500,
        cmdline: None,
        assets: vec![valid_asset],
    };
    let policy = OtaVerifyPolicy {
        expected_board: MAZDA_GEN1_BOARD_ID.into(),
        current_version_code: 4,
        now_epoch_s: 200,
        ..OtaVerifyPolicy::default()
    };

    // Valid baseline passes
    let env_ok = SignedOtaEnvelope::sign("rel", &sk, &base).unwrap();
    assert!(verify_signed_envelope(&env_ok, &keyring, &policy).is_ok());

    // Anti-rollback rejected (version 5 <= current 5)
    let mut p_rb = policy.clone();
    p_rb.current_version_code = 5;
    assert!(matches!(
        verify_signed_envelope(&env_ok, &keyring, &p_rb),
        Err(OtaError::RollbackRejected {
            incoming: 5,
            current: 5
        })
    ));

    // Expired manifest rejected
    let mut p_exp = policy.clone();
    p_exp.now_epoch_s = 501;
    assert!(matches!(
        verify_signed_envelope(&env_ok, &keyring, &p_exp),
        Err(OtaError::ManifestExpired { .. })
    ));

    // Wrong board rejected
    let mut bad_board = base.clone();
    bad_board.board = "other-car".into();
    let env_board = SignedOtaEnvelope::sign("rel", &sk, &bad_board).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_board, &keyring, &policy),
        Err(OtaError::BoardMismatch { .. })
    ));

    // Plaintext http:// URL rejected
    let mut bad_http = base.clone();
    bad_http.assets[0].url = "http://ota.example.com/fm.json".into();
    let env_http = SignedOtaEnvelope::sign("rel", &sk, &bad_http).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_http, &keyring, &policy),
        Err(OtaError::InsecureUrl(_))
    ));

    // Path traversal rejected
    let mut bad_path = base.clone();
    bad_path.assets[0].rel_path = "../escape.bin".into();
    let env_path = SignedOtaEnvelope::sign("rel", &sk, &bad_path).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_path, &keyring, &policy),
        Err(OtaError::UnsafePath(_))
    ));

    // Untrusted key_id rejected
    let env_bad_key = SignedOtaEnvelope::sign("unknown-key", &sk, &base).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_bad_key, &keyring, &policy),
        Err(OtaError::UntrustedKeyId(_))
    ));
}

// ── 6. CLI Integration Test ──────────────────────────────────────────────────

#[test]
fn cli_sign_verify_manifest_and_atod_calibrate() {
    let bin = env!("CARGO_BIN_EXE_greenlight-sync");
    let dir = TempDir::new("cli");
    let seed = "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60";

    // pubkey matches RFC 8032 §7.1 Test 1
    let pk_out = Command::new(bin)
        .args(["pubkey", "--seed-hex", seed])
        .output()
        .unwrap();
    assert!(pk_out.status.success());
    let pubkey = String::from_utf8_lossy(&pk_out.stdout).trim().to_string();
    assert_eq!(
        pubkey,
        "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a"
    );

    // sign-manifest + verify-manifest
    let manifest_path = dir.path().join("manifest.json");
    let signed_path = dir.path().join("signed.json");
    let manifest = OtaManifest {
        schema: OTA_SCHEMA_V1,
        release_id: "cli-rel-1".into(),
        version_code: 2,
        board: MAZDA_GEN1_BOARD_ID.into(),
        issued_epoch_s: 1000,
        expires_epoch_s: 9999,
        cmdline: None,
        assets: vec![OtaAsset {
            kind: OtaAssetKind::OsmTiles,
            rel_path: "maps/madison.mvt".into(),
            url: "https://ota.example.com/maps/madison.mvt".into(),
            size_bytes: 32,
            sha256: Sha256::hash_bytes(&[1u8; 32]).to_hex(),
        }],
    };
    fs::write(&manifest_path, serde_json::to_string_pretty(&manifest).unwrap()).unwrap();

    let sign_out = Command::new(bin)
        .args([
            "sign-manifest",
            "--key-id",
            "rel-2026",
            "--seed-hex",
            seed,
            "--in",
            manifest_path.to_str().unwrap(),
            "--out",
            signed_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(sign_out.status.success());

    let ver_out = Command::new(bin)
        .args([
            "verify-manifest",
            "--key-id",
            "rel-2026",
            "--pubkey-hex",
            &pubkey,
            "--in",
            signed_path.to_str().unwrap(),
            "--current-version",
            "1",
            "--now-epoch",
            "2000",
        ])
        .output()
        .unwrap();
    assert!(ver_out.status.success());
    assert!(String::from_utf8_lossy(&ver_out.stdout).contains("VERIFY_OK"));

    // atod-calibrate CLI
    let cal_out = Command::new(bin)
        .args([
            "atod-calibrate",
            "--raw-low",
            "652",
            "--mv-low",
            "11500",
            "--raw-high",
            "805",
            "--mv-high",
            "14200",
            "--check-raw",
            "714",
        ])
        .output()
        .unwrap();
    assert!(cal_out.status.success());
    assert!(String::from_utf8_lossy(&cal_out.stdout).contains("check raw=714"));
}
