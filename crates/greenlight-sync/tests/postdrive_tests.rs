//! Exhaustive unit & integration tests for `greenlight-sync` (Issue #4, Milestones 1 & 2,
//! including full audit remediation regressions for all 5 P0s, 7 P1s, and 8 P2s).

use greenlight_hal::{
    CameraEvent, CarEvent, DisplayCommand, InputEvent, PowerCommand, PowerEvent, ReverseSource,
    RotaryId, ShutdownReason,
};
use greenlight_sync::{
    ABSOLUTE_MAX_HOLD_MS, BatteryTelemetryMode, BootSlot, CryptoError, CurlOtaConfig,
    CurlOtaTransport, DEFAULT_RESTORE_BRIGHTNESS, DEFAULT_WPA_CONF_PATH, Ed25519PublicKey,
    Ed25519Signature, Ed25519SigningKey, HomeWifiProfile, LOW_VOLTAGE_HYSTERESIS_MV,
    MAX_ATOD_STALE_TIMEOUT_MS, MAX_CURL_CONNECT_TIMEOUT_SECS, MAX_CURL_MAX_REDIRS,
    MAX_CURL_MAX_TIME_SECS, MAX_LOW_VOLTAGE_DEBOUNCE, MAX_MANIFEST_ENVELOPE_BYTES,
    MAX_PLAUSIBLE_BATTERY_MV, MAX_STORAGE_QUIESCE_WAIT_MS, MAX_TEARDOWN_TIMEOUT_MS,
    MAZDA_GEN1_BOARD_ID, MIN_ATOD_STALE_TIMEOUT_MS, MIN_RESTORE_BRIGHTNESS, MockOtaTransport,
    MockWifiPlatform, OTA_SCHEMA_V1, OtaAsset, OtaAssetKind, OtaError, OtaManifest, OtaTransport,
    OtaVerifyPolicy, PostDriveController, PostDrivePolicy, PostDriveState, PowerHoldAction,
    PowerHoldEvent, Sha256, Sha512, SignedOtaEnvelope, StaLease, TrustedKeyring,
    UNCALIBRATED_MAX_HOLD_MS, WifiError, WifiOp, WifiPlatform, WifiStaController, YieldReason,
    commit_staged_release_to_cmuboot, ensure_secure_dir, remove_wpa_config_secure,
    stage_verified_release_in_ram, validate_https_url, verify_signed_envelope,
    write_wpa_config_secure,
};
use std::fs;
use std::io::{Cursor, Write};
use std::os::unix::fs::{MetadataExt, PermissionsExt, symlink};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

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

// ── 1. FIPS 180-4 SHA-256/SHA-512 & RFC 8032 Ed25519 (+ P0-1 Small-Order Guard) ──

#[test]
fn sha256_and_sha512_match_nist_vectors_and_streaming_reader() {
    assert_eq!(
        Sha256::hash_bytes(b"abc").to_hex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    let sha512_abc = greenlight_sync::crypto::encode_hex(&Sha512::hash_bytes(b"abc"));
    assert_eq!(
        sha512_abc,
        "ddaf35a193617abacc417349ae20413112e6fa4e89a97ea20a9eeee64b55d39a2192992a274fc1a836ba3c23a3feebbd454d4423643ce80e2a9ac94fa54ca49f"
    );

    // Multi-chunk (> 64 KiB) streaming hash_reader matches hash_bytes
    let payload: Vec<u8> = (0..150_000u32).map(|i| (i.wrapping_mul(31) & 0xff) as u8).collect();
    let expected = Sha256::hash_bytes(&payload);
    let mut cursor = Cursor::new(&payload);
    let (streamed, n) = Sha256::hash_reader(&mut cursor).unwrap();
    assert_eq!(n, payload.len() as u64);
    assert_eq!(streamed, expected);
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
    // P1-5: Debug redacts secret seed
    let dbg = format!("{sk1:?}");
    assert!(dbg.contains("<redacted>"));
    assert!(!dbg.contains("9d61b19deffd"));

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

#[test]
fn ed25519_p0_1_rejects_small_order_public_keys_and_r_points() {
    let valid_sk = Ed25519SigningKey::from_seed([0x11u8; 32]);
    let valid_pk = valid_sk.public_key();
    let valid_sig = valid_sk.sign(b"greenlight-ota-v1\n{}");

    // 1. Identity point (order 1): 0100..00
    let mut identity = [0u8; 32];
    identity[0] = 0x01;
    // Universal forgery attempt (R = identity, S = 0) against identity key MUST be rejected!
    let mut forged_id_sig = [0u8; 64];
    forged_id_sig[..32].copy_from_slice(&identity);
    assert_eq!(
        Ed25519PublicKey(identity).verify(b"arbitrary forged OTA", &Ed25519Signature(forged_id_sig)),
        Err(CryptoError::InvalidPublicKey)
    );
    assert_eq!(
        Ed25519PublicKey(identity).verify(b"msg", &valid_sig),
        Err(CryptoError::InvalidPublicKey)
    );

    // 2. All-zero point (order 4: (sqrt(-1), 0)): 00..00
    let zero_pk = [0u8; 32];
    assert_eq!(
        Ed25519PublicKey(zero_pk).verify(b"arbitrary forged OTA", &valid_sig),
        Err(CryptoError::InvalidPublicKey)
    );
    let mut zero_r_sig = [0u8; 64];
    zero_r_sig[..32].copy_from_slice(&zero_pk);
    assert_eq!(
        Ed25519PublicKey(zero_pk).verify(b"arbitrary forged OTA", &Ed25519Signature(zero_r_sig)),
        Err(CryptoError::InvalidPublicKey)
    );

    // 3. Order-2 point (0, -1 mod p): ecff..ff7f
    let mut order2 = [0xffu8; 32];
    order2[0] = 0xec;
    order2[31] = 0x7f;
    assert_eq!(
        Ed25519PublicKey(order2).verify(b"arbitrary forged OTA", &valid_sig),
        Err(CryptoError::InvalidPublicKey)
    );

    // 4. Small-order R paired with a valid prime-order public key MUST be rejected!
    for small_r in [identity, zero_pk, order2] {
        let mut bad_r = valid_sig.0;
        bad_r[..32].copy_from_slice(&small_r);
        assert_eq!(
            valid_pk.verify(b"greenlight-ota-v1\n{}", &Ed25519Signature(bad_r)),
            Err(CryptoError::InvalidSignatureEncoding)
        );
    }
}

// ── 2. Layer-2 HAL Event Bridge (`greenlight-hal::CarEvent` -> PostDriveController) ──

#[test]
fn power_hold_consumes_layer2_hal_events_and_rejects_implausible_battery_voltage() {
    // 1. PowerHoldEvent::from_hal_event maps vehicle-agnostic HAL events cleanly
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Power(PowerEvent::AccChanged { on: false })),
        Some(PowerHoldEvent::AccChanged { on: false })
    );
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Power(PowerEvent::BatteryVoltageMv {
            voltage_mv: 12_450
        })),
        Some(PowerHoldEvent::BatteryVoltageMv { voltage_mv: 12_450 })
    );
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Power(PowerEvent::ShutdownRequested {
            reason: ShutdownReason::LowVoltage,
            deadline_ms: 500,
        })),
        Some(PowerHoldEvent::VipSafeShutdown)
    );
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: true,
            source: ReverseSource::Gpio,
        })),
        Some(PowerHoldEvent::ReverseChanged { engaged: true })
    );
    // Unrelated HAL events (e.g. rotary input) are ignored cleanly
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 1,
        })),
        None
    );
    // Implausible / pegged ADC reading (> MAX_PLAUSIBLE_BATTERY_MV) fails closed!
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Power(PowerEvent::BatteryVoltageMv {
            voltage_mv: MAX_PLAUSIBLE_BATTERY_MV + 1
        })),
        None
    );
    assert_eq!(
        PowerHoldEvent::from_hal_event(&CarEvent::Power(PowerEvent::BatteryVoltageMv {
            voltage_mv: 65_535
        })),
        None
    );

    // 2. End-to-end Layer-2 HAL event consumption through PostDriveController::on_hal_event
    let mut ctrl = PostDriveController::new(PostDrivePolicy::default(), BatteryTelemetryMode::Calibrated);
    assert_eq!(ctrl.telemetry_mode(), BatteryTelemetryMode::Calibrated);

    let a1 = ctrl.on_hal_event(1_000, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
    assert!(a1.contains(&PowerHoldAction::QuiesceRemovableStorage { deadline_ms: 250 }));
    ctrl.on_event(1_050, PowerHoldEvent::RemovableStorageQuiesced);
    assert!(matches!(ctrl.state(), PostDriveState::HoldingForSync { .. }));

    // Single low-voltage HAL reading increments streak to 1
    assert!(
        ctrl.on_hal_event(
            2_000,
            &CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 11_800 })
        )
        .is_empty()
    );
    // Implausible 65_535 mV reading via BOTH on_hal_event AND direct on_event MUST NOT reset
    // low_voltage_streak or refresh last_atod_ms!
    assert!(
        ctrl.on_hal_event(
            10_000,
            &CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 65_535 })
        )
        .is_empty()
    );
    assert!(
        ctrl.on_event(10_500, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 65_535 })
            .is_empty()
    );
    // Second genuine low-voltage HAL sample triggers immediate teardown (proving streak survived!)
    let lv = ctrl.on_hal_event(
        11_000,
        &CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 11_820 }),
    );
    assert_eq!(lv, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::LowBatteryVoltage {
                voltage_mv: 11_820,
                cutoff_mv: 11_900,
            },
            ..
        }
    ));

    // HAL ShutdownRequested immediately drops power hold from TearingDown
    let sd = ctrl.on_hal_event(
        11_200,
        &CarEvent::Power(PowerEvent::ShutdownRequested {
            reason: ShutdownReason::LowVoltage,
            deadline_ms: 0,
        }),
    );
    assert!(sd.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert!(matches!(
        ctrl.state(),
        PostDriveState::Sleeping {
            reason: YieldReason::VipSafeShutdown
        }
    ));

    // Verify implausible direct reading ALSO cannot refresh stale-telemetry timer!
    let mut ctrl_stale =
        PostDriveController::new(PostDrivePolicy::default(), BatteryTelemetryMode::Calibrated);
    ctrl_stale.on_hal_event(0, &CarEvent::Power(PowerEvent::AccChanged { on: false }));
    ctrl_stale.on_event(100, PowerHoldEvent::RemovableStorageQuiesced);
    // Feed bogus 65_535 mV at t = 10_000 ms (should be ignored!)
    assert!(
        ctrl_stale
            .on_event(10_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 65_535 })
            .is_empty()
    );
    // At t = 15_200 ms (> 15_000 ms since 100 ms), stale guard MUST still trigger!
    let stale = ctrl_stale.on_event(15_200, PowerHoldEvent::Tick);
    assert_eq!(stale, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl_stale.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::AtodTelemetryStale { .. },
            ..
        }
    ));
}

// ── 3. Bounded Post-Drive Power-Hold FSM (+ P0-5 & P1-1 Regressions) ────

fn sample_calibrated_atod() -> BatteryTelemetryMode {
    BatteryTelemetryMode::Calibrated
}

#[test]
fn power_hold_happy_path_quiesces_storage_syncs_and_yields_cleanly_to_deep_sleep() {
    let mut ctrl = PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());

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

    let a2 = ctrl.on_event(1_040, PowerHoldEvent::RemovableStorageQuiesced);
    assert_eq!(a2, vec![PowerHoldAction::StartHomeWifiSync]);
    assert!(matches!(ctrl.state(), PostDriveState::HoldingForSync { .. }));

    assert!(
        ctrl.on_event(5_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 12_450 })
            .is_empty()
    );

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
fn power_hold_enforces_wall_clock_ceiling_uncalibrated_cap_and_hysteresis_cutoffs() {
    // A. Uncalibrated ATOD enforces conservative 45 s ceiling even if policy asks for 10 min!
    let uncal_policy = PostDrivePolicy {
        max_hold_ms: 600_000,
        ..PostDrivePolicy::default()
    };
    assert_eq!(
        uncal_policy.effective_max_hold_ms(BatteryTelemetryMode::Uncalibrated),
        UNCALIBRATED_MAX_HOLD_MS
    );
    assert_eq!(
        uncal_policy.effective_max_hold_ms(sample_calibrated_atod()),
        ABSOLUTE_MAX_HOLD_MS
    );

    let mut ctrl = PostDriveController::new(uncal_policy, BatteryTelemetryMode::Uncalibrated);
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

    // B. P1-1 Low-voltage hysteresis (+150 mV): noise bouncing to 11_950 (< 12_050) does NOT reset streak!
    let mut ctrl_hyst =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_hyst.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_hyst.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    assert!(
        ctrl_hyst
            .on_event(1_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_820 })
            .is_empty()
    );
    // Ripple right above 11_900 but below 11_900 + 150 = 12_050 MUST NOT clear streak
    assert!(
        ctrl_hyst
            .on_event(
                2_000,
                PowerHoldEvent::BatteryVoltageMv {
                    voltage_mv: 11_900 + LOW_VOLTAGE_HYSTERESIS_MV - 1
                }
            )
            .is_empty()
    );
    // Next low sample triggers teardown immediately (streak reaches 2)!
    let hyst_acts = ctrl_hyst.on_event(
        3_000,
        PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_850 },
    );
    assert_eq!(hyst_acts, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl_hyst.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::LowBatteryVoltage {
                voltage_mv: 11_850,
                cutoff_mv: 11_900
            },
            ..
        }
    ));

    // Recovery >= low + 150 mV DOES reset streak
    let mut ctrl_lv =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_lv.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_lv.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    assert!(
        ctrl_lv
            .on_event(1_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_800 })
            .is_empty()
    );
    assert!(
        ctrl_lv
            .on_event(2_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 12_100 })
            .is_empty()
    );
    // Single dip after clean recovery does not trigger yet
    assert!(
        ctrl_lv
            .on_event(3_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_820 })
            .is_empty()
    );
    let lv_acts = ctrl_lv.on_event(4_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_790 });
    assert_eq!(lv_acts, vec![PowerHoldAction::AbortAndTeardownWifiSta]);

    // C. Single-sample critical voltage (<= 11.5 V) -> IMMEDIATE sleep across ALL active states!
    // C1: QuiescingStorage
    let mut ctrl_crit_q =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_crit_q.on_event(0, PowerHoldEvent::AccChanged { on: false });
    let q_crit = ctrl_crit_q.on_event(100, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_450 });
    assert!(q_crit.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert!(q_crit.contains(&PowerHoldAction::Power(PowerCommand::SetPowerHold {
        hold: false
    })));
    assert!(matches!(
        ctrl_crit_q.state(),
        PostDriveState::Sleeping {
            reason: YieldReason::CriticalBatteryVoltage { .. }
        }
    ));

    // C2: HoldingForSync
    let mut ctrl_crit_h =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_crit_h.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_crit_h.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    let h_crit =
        ctrl_crit_h.on_event(1_000, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_450 });
    assert!(h_crit.contains(&PowerHoldAction::AbortAndTeardownWifiSta));
    assert!(h_crit.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert!(matches!(
        ctrl_crit_h.state(),
        PostDriveState::Sleeping {
            reason: YieldReason::CriticalBatteryVoltage { .. }
        }
    ));

    // C3: TearingDown
    let mut ctrl_crit_t =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_crit_t.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_crit_t.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    ctrl_crit_t.on_event(2_000, PowerHoldEvent::SyncCompleted);
    assert!(matches!(ctrl_crit_t.state(), PostDriveState::TearingDown { .. }));
    let t_crit =
        ctrl_crit_t.on_event(2_100, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 11_400 });
    assert!(t_crit.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert!(matches!(
        ctrl_crit_t.state(),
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
fn power_hold_p0_5_fmvss111_backlight_restore_recovery_paths_and_clamped_policy() {
    // 1. Policy clamping bounds (P0-5)
    let wild = PostDrivePolicy {
        enabled: true,
        max_hold_ms: 999_999,
        low_voltage_cutoff_mv: 9_000,
        critical_voltage_mv: 8_000,
        low_voltage_debounce: 255,
        atod_stale_timeout_ms: 0, // Attempt to disable stale protection -> clamped to 1_000!
        storage_quiesce_deadline_ms: 50_000,
        storage_quiesce_wait_ms: 50_000,
        teardown_timeout_ms: 50_000,
        restore_brightness: 0, // Attempt to restore black screen -> clamped to >= 1200!
    };
    let san = wild.sanitized();
    assert_eq!(san.max_hold_ms, ABSOLUTE_MAX_HOLD_MS);
    assert_eq!(san.low_voltage_debounce, MAX_LOW_VOLTAGE_DEBOUNCE);
    assert_eq!(san.atod_stale_timeout_ms, MIN_ATOD_STALE_TIMEOUT_MS);
    assert_eq!(san.storage_quiesce_wait_ms, MAX_STORAGE_QUIESCE_WAIT_MS);
    assert_eq!(san.teardown_timeout_ms, MAX_TEARDOWN_TIMEOUT_MS);
    assert_eq!(san.restore_brightness, MIN_RESTORE_BRIGHTNESS);

    let hi_stale = PostDrivePolicy {
        atod_stale_timeout_ms: 999_999,
        ..PostDrivePolicy::default()
    }
    .sanitized();
    assert_eq!(hi_stale.atod_stale_timeout_ms, MAX_ATOD_STALE_TIMEOUT_MS);

    // Confirm atod_stale_timeout_ms=0 is NEVER disabled in controller!
    let mut ctrl_zero_stale = PostDriveController::new(wild, sample_calibrated_atod());
    ctrl_zero_stale.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_zero_stale.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    let stale_acts = ctrl_zero_stale.on_event(1_050, PowerHoldEvent::Tick);
    assert_eq!(stale_acts, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(
        ctrl_zero_stale.state(),
        PostDriveState::TearingDown {
            reason: YieldReason::AtodTelemetryStale { .. },
            ..
        }
    ));

    // 2. Overall ACC-OFF ceiling <= ABSOLUTE_MAX_HOLD_MS across quiesce + hold + teardown!
    let max_policy = PostDrivePolicy {
        max_hold_ms: 600_000,
        teardown_timeout_ms: 5_000,
        atod_stale_timeout_ms: 30_000,
        ..PostDrivePolicy::default()
    };
    let mut ctrl_ceil = PostDriveController::new(max_policy, sample_calibrated_atod());
    ctrl_ceil.on_event(10_000, PowerHoldEvent::AccChanged { on: false });
    ctrl_ceil.on_event(10_500, PowerHoldEvent::RemovableStorageQuiesced);
    // Keep ATOD fresh up to teardown start (10_000 + 180_000 - 5_000 = 185_000)
    for t in (20_000..=180_000).step_by(10_000) {
        assert!(
            ctrl_ceil
                .on_event(t, PowerHoldEvent::BatteryVoltageMv { voltage_mv: 12_600 })
                .is_empty()
        );
    }
    let td = ctrl_ceil.on_event(185_000, PowerHoldEvent::Tick);
    assert_eq!(td, vec![PowerHoldAction::AbortAndTeardownWifiSta]);
    assert!(matches!(ctrl_ceil.state(), PostDriveState::TearingDown { .. }));
    // At exactly acc_off_started + ABSOLUTE_MAX_HOLD_MS (190_000), MUST sleep!
    let slp = ctrl_ceil.on_event(190_000, PowerHoldEvent::Tick);
    assert!(slp.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert!(matches!(ctrl_ceil.state(), PostDriveState::Sleeping { .. }));

    // 3. FMVSS 111 Backlight Restore on ReverseChanged(true) + Lost AP/Storage recovery on Reverse -> ACC ON!
    let mut ctrl_rev_acc =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_rev_acc.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_rev_acc.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    assert!(ctrl_rev_acc.is_display_darkened());
    assert!(ctrl_rev_acc.is_wifi_ap_displaced());
    assert!(ctrl_rev_acc.is_storage_quiesced());

    // Shift into Reverse mid-sync -> MUST immediately restore LVDS brightness (FMVSS 111!)
    let rev_acts = ctrl_rev_acc.on_event(2_000, PowerHoldEvent::ReverseChanged { engaged: true });
    assert_eq!(
        rev_acts[0],
        PowerHoldAction::Display(DisplayCommand::SetBrightness {
            level: DEFAULT_RESTORE_BRIGHTNESS
        })
    );
    assert!(rev_acts.contains(&PowerHoldAction::AbortAndTeardownWifiSta));
    assert!(rev_acts.contains(&PowerHoldAction::Power(PowerCommand::SetPowerHold {
        hold: true
    })));
    assert_eq!(ctrl_rev_acc.state(), &PostDriveState::Driving);
    assert!(!ctrl_rev_acc.is_display_darkened());
    // AP & storage remain tracked for recovery when ACC returns ON!
    assert!(ctrl_rev_acc.is_wifi_ap_displaced());
    assert!(ctrl_rev_acc.is_storage_quiesced());

    // Now driver turns ACC ON (already in Driving state!) -> MUST emit RestoreCarPlayAp + ResumeRemovableStorage!
    let acc_after_rev = ctrl_rev_acc.on_event(2_500, PowerHoldEvent::AccChanged { on: true });
    assert!(acc_after_rev.contains(&PowerHoldAction::RestoreCarPlayAp));
    assert!(acc_after_rev.contains(&PowerHoldAction::ResumeRemovableStorage));
    assert!(!ctrl_rev_acc.is_wifi_ap_displaced());
    assert!(!ctrl_rev_acc.is_storage_quiesced());

    // 4. Sleeping -> ACC ON MUST restore CarPlay AP, LVDS backlight, AND removable storage!
    let mut ctrl_sleep_acc =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_sleep_acc.on_event(0, PowerHoldEvent::AccChanged { on: false });
    ctrl_sleep_acc.on_event(50, PowerHoldEvent::RemovableStorageQuiesced);
    ctrl_sleep_acc.on_event(5_000, PowerHoldEvent::SyncCompleted);
    ctrl_sleep_acc.on_event(5_200, PowerHoldEvent::WifiTeardownComplete);
    assert!(matches!(ctrl_sleep_acc.state(), PostDriveState::Sleeping { .. }));

    let wake_acts = ctrl_sleep_acc.on_event(6_000, PowerHoldEvent::AccChanged { on: true });
    assert!(wake_acts.contains(&PowerHoldAction::RestoreCarPlayAp));
    assert!(wake_acts.contains(&PowerHoldAction::Display(DisplayCommand::SetBrightness {
        level: DEFAULT_RESTORE_BRIGHTNESS
    })));
    assert!(wake_acts.contains(&PowerHoldAction::ResumeRemovableStorage));
    assert!(wake_acts.contains(&PowerHoldAction::Power(PowerCommand::SignalNormalMode)));
    assert_eq!(ctrl_sleep_acc.state(), &PostDriveState::Driving);

    // 5. QuiescingStorage -> ReverseChanged(true) restores LVDS brightness immediately!
    let mut ctrl_q_rev =
        PostDriveController::new(PostDrivePolicy::default(), sample_calibrated_atod());
    ctrl_q_rev.on_event(0, PowerHoldEvent::AccChanged { on: false });
    let q_rev_acts = ctrl_q_rev.on_event(100, PowerHoldEvent::ReverseChanged { engaged: true });
    assert_eq!(
        q_rev_acts[0],
        PowerHoldAction::Display(DisplayCommand::SetBrightness {
            level: DEFAULT_RESTORE_BRIGHTNESS
        })
    );
    assert_eq!(ctrl_q_rev.state(), &PostDriveState::Driving);
}

#[test]
fn power_hold_instant_yield_on_vip_safe_shutdown_and_fmvss111_reverse_inhibit() {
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

    let after_rev = ctrl_rev.on_event(300, PowerHoldEvent::ReverseChanged { engaged: false });
    assert!(after_rev.contains(&PowerHoldAction::Power(PowerCommand::SignalPowerdownReady)));
    assert_eq!(
        ctrl_rev.state(),
        &PostDriveState::Sleeping {
            reason: YieldReason::VipSafeShutdown
        }
    );

    // ACC ON returns mid-sync -> aborts STA, restores CarPlay AP, LVDS brightness & removable storage!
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
            PowerHoldAction::Display(DisplayCommand::SetBrightness {
                level: DEFAULT_RESTORE_BRIGHTNESS
            }),
            PowerHoldAction::ResumeRemovableStorage,
        ]
    );
    assert_eq!(ctrl_acc.state(), &PostDriveState::Driving);
}

// ── 4. WL1285Q Sequential AP -> STA Wi-Fi, Firewall & PSK Hygiene (P0-2/P0-3/P1-2) ──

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
fn wifi_sta_enforces_exact_firewall_before_link_up_and_cleans_up_psk() {
    assert_eq!(DEFAULT_WPA_CONF_PATH, "/run/greenlight/sta-wpa.conf");

    let profile = sample_wifi_profile();
    // P0-2: Debug MUST redact PSK!
    let dbg = format!("{profile:?}");
    assert!(dbg.contains("<redacted>"));
    assert!(!dbg.contains("super-secret-passphrase"));

    let conf = profile.render_wpa_supplicant_conf().unwrap();
    assert!(conf.contains("key_mgmt=WPA-PSK"));
    assert!(conf.contains("proto=RSN"));
    assert!(conf.contains("pairwise=CCMP"));
    // P2-5: Unused ctrl_interface omitted
    assert!(!conf.contains("ctrl_interface"));

    let mut ctrl = WifiStaController::new(MockWifiPlatform::default());
    let lease = ctrl.connect_sta(&profile).unwrap();
    assert_eq!(lease.ipv4_addr, "192.168.1.42");
    assert!(ctrl.is_sta_active());

    ctrl.teardown_for_sleep().unwrap();
    assert!(!ctrl.is_sta_active());

    let ops = &ctrl.platform().ops;
    assert_eq!(ops[0], WifiOp::StopApServices("wlan0".into()));
    assert_eq!(ops[1], WifiOp::SwitchToManaged("wlan0".into()));
    // P0-3: Firewall + IPv6 disable MUST run strictly BEFORE LinkUp, WriteWpaConfig, or StartWpaSupplicant!
    assert_eq!(ops[2], WifiOp::ApplyFirewallAndDropIpv6Ra("wlan0".into()));
    assert_eq!(ops[3], WifiOp::LinkUp("wlan0".into()));
    assert!(matches!(ops[4], WifiOp::WriteWpaConfig { .. }));
    assert!(matches!(ops[5], WifiOp::StartWpaSupplicant { .. }));
    assert_eq!(ops[6], WifiOp::WaitAssociated("wlan0".into()));
    assert_eq!(ops[7], WifiOp::AcquireDhcpV4("wlan0".into()));
    // Teardown symmetry: LinkDown runs strictly BEFORE ClearFirewall!
    assert_eq!(ops[8], WifiOp::StopStaServices("wlan0".into()));
    assert!(matches!(ops[9], WifiOp::RemoveWpaConfig(_)));
    assert_eq!(ops[10], WifiOp::LinkDown("wlan0".into()));
    assert_eq!(ops[11], WifiOp::ClearFirewall("wlan0".into()));
}

#[test]
fn wifi_sta_fails_closed_cleans_partial_firewall_restores_ap_and_validates_inputs() {
    let profile = sample_wifi_profile();

    // P0-3: Firewall failure -> MUST NOT bring link UP, write wpa.conf, or start wpa_supplicant,
    // AND MUST still run ClearFirewall to scrub any partially installed iptables rules!
    let mut ctrl = WifiStaController::new(MockWifiPlatform {
        fail_firewall: Some("iptables missing".into()),
        ..MockWifiPlatform::default()
    });
    assert!(matches!(
        ctrl.connect_sta(&profile),
        Err(WifiError::FirewallFailed(_))
    ));
    let ops = &ctrl.platform().ops;
    assert!(!ops.iter().any(|op| matches!(
        op,
        WifiOp::LinkUp(_) | WifiOp::StartWpaSupplicant { .. } | WifiOp::WriteWpaConfig { .. }
    )));
    assert!(
        ops.iter().any(|op| matches!(op, WifiOp::ClearFirewall(_))),
        "partial firewall failure must still run ClearFirewall cleanup"
    );

    // P1-2: teardown_and_restore_ap MUST still invoke restore_ap_mode even if teardown failed!
    let mut ctrl_restore = WifiStaController::new(MockWifiPlatform {
        fail_teardown: Some("pid gone".into()),
        ..MockWifiPlatform::default()
    });
    ctrl_restore.connect_sta(&profile).unwrap();
    let res = ctrl_restore.teardown_and_restore_ap();
    assert!(matches!(res, Err(WifiError::TeardownFailed(_))));
    assert!(
        ctrl_restore
            .platform()
            .ops
            .iter()
            .any(|op| matches!(op, WifiOp::RestoreApMode(_))),
        "restore_ap_mode must still execute when teardown errors"
    );

    // P1-2: restore_ap_mode errors (e.g. `iw` failure) are propagated
    let mut ctrl_iw_err = WifiStaController::new(MockWifiPlatform {
        fail_restore_ap: Some("iw failed".into()),
        ..MockWifiPlatform::default()
    });
    ctrl_iw_err.connect_sta(&profile).unwrap();
    assert!(matches!(
        ctrl_iw_err.teardown_and_restore_ap(),
        Err(WifiError::RestoreApFailed(_))
    ));

    // P0-3: Leading `-` or digit in iface rejected (blocks CLI flag injection)
    let mut bad_dash_iface = profile.clone();
    bad_dash_iface.iface = "-iwlan0".into();
    assert!(matches!(
        bad_dash_iface.validate(),
        Err(WifiError::InvalidConfig(_))
    ));
    let mut bad_digit_iface = profile.clone();
    bad_digit_iface.iface = "0wlan0".into();
    assert!(matches!(
        bad_digit_iface.validate(),
        Err(WifiError::InvalidConfig(_))
    ));

    // Config injection & P2-4 non-ASCII PSK rejection
    let mut bad_ssid = profile.clone();
    bad_ssid.ssid = "Home\"\npriority=99".into();
    assert!(matches!(
        bad_ssid.validate(),
        Err(WifiError::InvalidConfig(_))
    ));

    let mut non_ascii_psk = profile.clone();
    non_ascii_psk.psk = "passphrase-é-utf8".into();
    assert!(matches!(
        non_ascii_psk.validate(),
        Err(WifiError::InvalidConfig(_))
    ));

    let mut short_psk = profile;
    short_psk.psk = "1234567".into();
    assert!(matches!(
        short_psk.validate(),
        Err(WifiError::InvalidConfig(_))
    ));
}

#[test]
fn wifi_p0_2_secure_wpa_file_zeroize_symlink_defense_and_controller_drop() {
    let tmp = TempDir::new("wpa-sec");
    let run_dir = tmp.path().join("greenlight-run");
    let conf_path = run_dir.join("sta-wpa.conf");
    let secret = "network={\n    psk=\"ultra-secret-key-999\"\n}\n";

    // 1. Pre-create a world-readable 0644 file -> write_wpa_config_secure replaces with 0700 dir + 0600 file!
    fs::create_dir_all(&run_dir).unwrap();
    fs::set_permissions(&run_dir, fs::Permissions::from_mode(0o755)).unwrap();
    fs::write(&conf_path, "stale-old-data").unwrap();
    fs::set_permissions(&conf_path, fs::Permissions::from_mode(0o644)).unwrap();

    write_wpa_config_secure(&conf_path, secret).unwrap();
    assert_eq!(fs::metadata(&run_dir).unwrap().mode() & 0o777, 0o700);
    assert_eq!(fs::metadata(&conf_path).unwrap().mode() & 0o777, 0o600);
    assert_eq!(fs::read_to_string(&conf_path).unwrap(), secret);

    // 2. Verify remove_wpa_config_secure overwrites disk inode with ALL ZEROS before unlinking!
    // Creating a second hardlink to the same inode lets us inspect the exact bytes scrubbed prior to unlink.
    let probe_link = run_dir.join("inode-probe");
    fs::hard_link(&conf_path, &probe_link).unwrap();
    remove_wpa_config_secure(&conf_path).unwrap();
    assert!(!conf_path.exists());
    let scrubbed = fs::read(&probe_link).unwrap();
    assert_eq!(scrubbed.len(), secret.len());
    assert!(
        scrubbed.iter().all(|&b| b == 0),
        "remove_wpa_config_secure MUST overwrite all bytes with zeros before unlink"
    );

    // 3. Symlink at conf_path -> target MUST NOT be overwritten!
    let victim = tmp.path().join("victim.txt");
    fs::write(&victim, "DO_NOT_OVERWRITE").unwrap();
    symlink(&victim, &conf_path).unwrap();
    write_wpa_config_secure(&conf_path, secret).unwrap();
    assert_eq!(fs::read_to_string(&victim).unwrap(), "DO_NOT_OVERWRITE");
    assert!(!fs::symlink_metadata(&conf_path).unwrap().file_type().is_symlink());
    remove_wpa_config_secure(&conf_path).unwrap();

    // 4. Symlink directory -> ensure_secure_dir MUST fail closed!
    let real_other = tmp.path().join("real-other");
    fs::create_dir_all(&real_other).unwrap();
    let sym_dir = tmp.path().join("sym-dir");
    symlink(&real_other, &sym_dir).unwrap();
    assert!(ensure_secure_dir(&sym_dir).is_err());

    // 5. WifiStaController::drop MUST automatically clean up on early drop without teardown!
    struct SharedMock {
        ops: Arc<Mutex<Vec<WifiOp>>>,
    }
    impl WifiPlatform for SharedMock {
        fn stop_ap_services(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::StopApServices(iface.into()));
            Ok(())
        }
        fn switch_to_managed_mode(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::SwitchToManaged(iface.into()));
            Ok(())
        }
        fn apply_sta_firewall_and_drop_ipv6_ra(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops
                .lock()
                .unwrap()
                .push(WifiOp::ApplyFirewallAndDropIpv6Ra(iface.into()));
            Ok(())
        }
        fn link_up(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::LinkUp(iface.into()));
            Ok(())
        }
        fn write_wpa_config(&mut self, path: &Path, content: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::WriteWpaConfig {
                path: path.to_path_buf(),
                content: content.into(),
            });
            Ok(())
        }
        fn start_wpa_supplicant(&mut self, iface: &str, conf_path: &Path) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::StartWpaSupplicant {
                iface: iface.into(),
                conf_path: conf_path.to_path_buf(),
            });
            Ok(())
        }
        fn wait_sta_associated(&mut self, iface: &str, _: Duration) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::WaitAssociated(iface.into()));
            Ok(())
        }
        fn acquire_dhcp_v4(&mut self, iface: &str, _: Duration) -> Result<StaLease, WifiError> {
            self.ops.lock().unwrap().push(WifiOp::AcquireDhcpV4(iface.into()));
            Ok(StaLease {
                iface: iface.into(),
                ipv4_addr: "192.168.1.99".into(),
                gateway: None,
            })
        }
        fn stop_sta_services(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::StopStaServices(iface.into()));
            Ok(())
        }
        fn remove_wpa_config(&mut self, path: &Path) -> Result<(), WifiError> {
            self.ops
                .lock()
                .unwrap()
                .push(WifiOp::RemoveWpaConfig(path.to_path_buf()));
            Ok(())
        }
        fn clear_sta_firewall(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::ClearFirewall(iface.into()));
            Ok(())
        }
        fn link_down(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::LinkDown(iface.into()));
            Ok(())
        }
        fn restore_ap_mode(&mut self, iface: &str) -> Result<(), WifiError> {
            self.ops.lock().unwrap().push(WifiOp::RestoreApMode(iface.into()));
            Ok(())
        }
    }

    let ops_log = Arc::new(Mutex::new(Vec::new()));
    {
        let mut ctrl = WifiStaController::new(SharedMock {
            ops: Arc::clone(&ops_log),
        });
        ctrl.connect_sta(&sample_wifi_profile()).unwrap();
        // Intentionally drop `ctrl` WITHOUT calling teardown_for_sleep()!
    }
    let ops = ops_log.lock().unwrap();
    assert!(ops.contains(&WifiOp::StopStaServices("wlan0".into())));
    assert!(ops.iter().any(|op| matches!(op, WifiOp::RemoveWpaConfig(_))));
    assert!(ops.contains(&WifiOp::LinkDown("wlan0".into())));
    assert!(ops.contains(&WifiOp::ClearFirewall("wlan0".into())));
}

// ── 5. Ed25519-Signed OTA Manifest, Streaming RAM Staging & A/B Commit (P0-4/P1-3/P1-4) ──

#[test]
fn signed_ota_streams_in_ram_commits_ab_slot_and_resets_boot_state() {
    let sk = Ed25519SigningKey::from_seed([0x42u8; 32]);
    let mut keyring = TrustedKeyring::new();
    keyring.add_key("release-2026", sk.public_key());

    // Make kernel > 128 KiB to exercise multi-chunk 64 KiB streaming in both stage & commit!
    let kexec_bytes = b"SIGNED-OC-KEXEC-V2".repeat(64);
    let kernel_bytes: Vec<u8> = (0..140_000u32).map(|i| (i.wrapping_mul(17) & 0xff) as u8).collect();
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
    // Place an exhausted/stale cmu-boot.state to confirm commit resets it cleanly (P1-4)!
    let stale_state = cmuboot.path().join("cmu-boot.state");
    fs::write(
        &stale_state,
        "schema=1\nstatus=unsettled\nremaining_attempts=0\nmax_attempts=2\nboot_count=5\n",
    )
    .unwrap();

    let policy = OtaVerifyPolicy {
        expected_board: MAZDA_GEN1_BOARD_ID.into(),
        current_version_code: 10,
        now_epoch_s: 1_765_100_000,
        ..OtaVerifyPolicy::default()
    };

    // Phase 1: Stream-stage into RAM with 0700 dir & 0600 files (P1-3)
    let staged = stage_verified_release_in_ram(
        "https://ota.example.com/v2/manifest.json",
        ram_stage.path(),
        &keyring,
        &policy,
        &mut transport,
    )
    .unwrap();
    assert_eq!(staged.assets.len(), 5);
    assert_eq!(fs::metadata(ram_stage.path()).unwrap().mode() & 0o777, 0o700);
    for a in &staged.assets {
        assert_eq!(fs::metadata(&a.staged_path).unwrap().mode() & 0o777, 0o600);
    }

    // Phase 2: Commit onto inactive slot (SlotA -> SlotB)
    let committed =
        commit_staged_release_to_cmuboot(&staged, cmuboot.path(), BootSlot::SlotA).unwrap();
    assert_eq!(committed.target_slot, BootSlot::SlotB);
    assert!(!stale_state.exists(), "commit must reset stale cmu-boot.state");
    let toml = fs::read_to_string(&committed.manifest_path).unwrap();
    assert!(toml.contains("schema = 1"));
    assert!(toml.contains("kexec_module = \"boot-b/oc_kexec_greenlight-v2.ko\""));
    assert!(toml.contains("root=/dev/sda3"));
    assert!(toml.contains("max_unsettled_boots = 2"));
    assert!(toml.contains("defer_on_reverse = true"));
    assert!(toml.contains("escape_hatch = \"hold-back\""));
    assert_eq!(
        fs::read(cmuboot.path().join("boot-b/zImage-7.3.8-greenlight")).unwrap(),
        kernel_bytes
    );

    // P1-4: Conflicting root=/dev/sda2 in manifest.cmdline when committing to SlotB MUST fail!
    let mut bad_root_staged = staged.clone();
    bad_root_staged.manifest.cmdline =
        Some("console=ttymxc1,115200 root=/dev/sda2 ro rdinit=/init".into());
    assert!(matches!(
        commit_staged_release_to_cmuboot(&bad_root_staged, cmuboot.path(), BootSlot::SlotA),
        Err(OtaError::InvalidManifestField { ref field, .. }) if field == "cmdline"
    ));

    // Matching root=/dev/sda3 in manifest.cmdline succeeds
    let mut good_root_staged = staged.clone();
    good_root_staged.manifest.cmdline =
        Some("console=ttymxc1,115200 root=/dev/sda3 ro rdinit=/init".into());
    assert!(
        commit_staged_release_to_cmuboot(&good_root_staged, cmuboot.path(), BootSlot::SlotA).is_ok()
    );

    // P0-4: Direct commit with injected newline in release_id MUST fail closed even if verify was bypassed!
    let mut inj_staged = staged;
    inj_staged.manifest.release_id = "bad\ndefer_on_reverse = false".into();
    assert!(matches!(
        commit_staged_release_to_cmuboot(&inj_staged, cmuboot.path(), BootSlot::SlotA),
        Err(OtaError::InvalidManifestField { ref field, .. }) if field == "release_id"
    ));

    // Tampered asset download -> RAII drop-guard wipes RAM staging dir!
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
fn signed_ota_p0_4_p1_3_p1_4_rejects_toml_injection_unverified_clock_duplicates_and_bad_urls() {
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
        assets: vec![valid_asset.clone()],
    };
    let policy = OtaVerifyPolicy {
        expected_board: MAZDA_GEN1_BOARD_ID.into(),
        current_version_code: 4,
        now_epoch_s: 200,
        ..OtaVerifyPolicy::default()
    };

    let env_ok = SignedOtaEnvelope::sign("rel", &sk, &base).unwrap();
    assert!(verify_signed_envelope(&env_ok, &keyring, &policy).is_ok());

    // P0-4: Reject newline / CR / NUL control chars in release_id, board, and cmdline!
    for bad_rel in ["rel-1\ndefer_on_reverse = false", "rel\r1", "rel\0null", "   "] {
        let mut m = base.clone();
        m.release_id = bad_rel.into();
        let env = SignedOtaEnvelope::sign("rel", &sk, &m).unwrap();
        assert!(matches!(
            verify_signed_envelope(&env, &keyring, &policy),
            Err(OtaError::InvalidManifestField { ref field, .. }) if field == "release_id"
        ));
    }
    let mut bad_cmd = base.clone();
    bad_cmd.cmdline = Some("root=/dev/sda3\n[safety]\ndefer_on_reverse = false".into());
    let env_cmd = SignedOtaEnvelope::sign("rel", &sk, &bad_cmd).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_cmd, &keyring, &policy),
        Err(OtaError::InvalidManifestField { ref field, .. }) if field == "cmdline"
    ));

    // P1-3: Oversized manifest_json rejected inside verify_signed_envelope
    let oversized_env = SignedOtaEnvelope {
        key_id: "rel".into(),
        signature_hex: env_ok.signature_hex.clone(),
        manifest_json: "x".repeat((MAX_MANIFEST_ENVELOPE_BYTES + 1) as usize),
    };
    assert!(matches!(
        verify_signed_envelope(&oversized_env, &keyring, &policy),
        Err(OtaError::BudgetExceeded { .. })
    ));

    // P1-4: Default now_epoch_s=0 MUST fail closed with UnverifiedClock unless explicitly allowed!
    let mut p_zero = policy.clone();
    p_zero.now_epoch_s = 0;
    p_zero.allow_unverified_clock = false;
    assert_eq!(
        verify_signed_envelope(&env_ok, &keyring, &p_zero),
        Err(OtaError::UnverifiedClock)
    );
    p_zero.allow_unverified_clock = true;
    assert!(verify_signed_envelope(&env_ok, &keyring, &p_zero).is_ok());

    // P1-4: Invalid validity window (expires < issued or issued == 0) rejected even with allow_unverified_clock
    let mut bad_window = base.clone();
    bad_window.issued_epoch_s = 600;
    bad_window.expires_epoch_s = 500;
    let env_win = SignedOtaEnvelope::sign("rel", &sk, &bad_window).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_win, &keyring, &p_zero),
        Err(OtaError::InvalidManifestField { .. })
    ));

    // P1-4: Reject duplicate rel_path, duplicate boot AssetKind, and colliding boot basenames!
    let mut dup_rel = base.clone();
    dup_rel.assets.push(valid_asset.clone());
    let env_dup_rel = SignedOtaEnvelope::sign("rel", &sk, &dup_rel).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_dup_rel, &keyring, &policy),
        Err(OtaError::DuplicateAsset(_))
    ));

    let mut dup_kind = base.clone();
    dup_kind.assets = vec![
        OtaAsset {
            kind: OtaAssetKind::Kernel,
            rel_path: "k1.bin".into(),
            ..valid_asset.clone()
        },
        OtaAsset {
            kind: OtaAssetKind::Kernel,
            rel_path: "k2.bin".into(),
            ..valid_asset.clone()
        },
    ];
    let env_dup_kind = SignedOtaEnvelope::sign("rel", &sk, &dup_kind).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_dup_kind, &keyring, &policy),
        Err(OtaError::DuplicateAsset(_))
    ));

    let mut collide_base = base.clone();
    collide_base.assets = vec![
        OtaAsset {
            kind: OtaAssetKind::Kernel,
            rel_path: "a/payload.bin".into(),
            ..valid_asset.clone()
        },
        OtaAsset {
            kind: OtaAssetKind::Dtb,
            rel_path: "b/payload.bin".into(),
            ..valid_asset
        },
    ];
    let env_collide = SignedOtaEnvelope::sign("rel", &sk, &collide_base).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_collide, &keyring, &policy),
        Err(OtaError::DuplicateAsset(_))
    ));

    // P1-4: URL validation rejects malformed hosts, userinfo, whitespace, control chars, http://
    for bad_url in [
        "http://ota.example.com/fm.json",
        "https://",
        "https:///fm.json",
        "https://good.com@evil.com/fm.json",
        "https://-bad.example.com/fm.json",
        "https://ota.example.com/fm json",
        "https://ota.example.com/fm\n.json",
        "https://ota.example.com:0/fm.json",
    ] {
        assert!(matches!(
            validate_https_url(bad_url),
            Err(OtaError::InsecureUrl(_))
        ));
    }
    assert!(validate_https_url("https://ota.example.com:8443/v2/manifest.json").is_ok());

    // Rollback, expiry, wrong board, path traversal, untrusted key
    let mut p_rb = policy.clone();
    p_rb.current_version_code = 5;
    assert!(matches!(
        verify_signed_envelope(&env_ok, &keyring, &p_rb),
        Err(OtaError::RollbackRejected { incoming: 5, current: 5 })
    ));

    let mut p_exp = policy.clone();
    p_exp.now_epoch_s = 501;
    assert!(matches!(
        verify_signed_envelope(&env_ok, &keyring, &p_exp),
        Err(OtaError::ManifestExpired { .. })
    ));

    let mut bad_board = base.clone();
    bad_board.board = "other-car".into();
    let env_board = SignedOtaEnvelope::sign("rel", &sk, &bad_board).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_board, &keyring, &policy),
        Err(OtaError::BoardMismatch { .. })
    ));

    let mut bad_path = base.clone();
    bad_path.assets[0].rel_path = "../escape.bin".into();
    let env_path = SignedOtaEnvelope::sign("rel", &sk, &bad_path).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_path, &keyring, &policy),
        Err(OtaError::UnsafePath(_))
    ));

    let env_bad_key = SignedOtaEnvelope::sign("unknown-key", &sk, &base).unwrap();
    assert!(matches!(
        verify_signed_envelope(&env_bad_key, &keyring, &policy),
        Err(OtaError::UntrustedKeyId(_))
    ));
}

// ── 6. CLI Integration Tests (P1-5 --seed-file/--seed-stdin & P1-6 atod-calibrate) ──

#[test]
fn cli_seed_file_stdin_atomic_out_verify_clock_and_atod_calibrate_flags() {
    let bin = env!("CARGO_BIN_EXE_greenlight-sync");
    let dir = TempDir::new("cli");
    let seed = "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60";
    let expected_pk = "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a";

    // P1-5: --seed-hex on argv is disabled!
    let hex_rej = Command::new(bin)
        .args(["pubkey", "--seed-hex", seed])
        .output()
        .unwrap();
    assert!(!hex_rej.status.success());

    // P1-5: --seed-file rejects overly permissive 0644 file!
    let seed_file = dir.path().join("release.seed");
    fs::write(&seed_file, format!("{seed}\n")).unwrap();
    fs::set_permissions(&seed_file, fs::Permissions::from_mode(0o644)).unwrap();
    let perm_rej = Command::new(bin)
        .args(["pubkey", "--seed-file", seed_file.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(!perm_rej.status.success());

    // P1-5: --seed-file rejects symlinks (O_NOFOLLOW)!
    fs::set_permissions(&seed_file, fs::Permissions::from_mode(0o600)).unwrap();
    let seed_link = dir.path().join("seed-symlink");
    symlink(&seed_file, &seed_link).unwrap();
    let sym_rej = Command::new(bin)
        .args(["pubkey", "--seed-file", seed_link.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(!sym_rej.status.success());

    // P1-5: Valid 0600 --seed-file works & matches RFC 8032 §7.1 Test 1
    let pk_out = Command::new(bin)
        .args(["pubkey", "--seed-file", seed_file.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(pk_out.status.success());
    let pubkey = String::from_utf8_lossy(&pk_out.stdout).trim().to_string();
    assert_eq!(pubkey, expected_pk);

    // P1-5: --seed-stdin works
    let mut child = Command::new(bin)
        .args(["pubkey", "--seed-stdin"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.as_mut().unwrap().write_all(seed.as_bytes()).unwrap();
    let stdin_out = child.wait_with_output().unwrap();
    assert!(stdin_out.status.success());
    assert_eq!(String::from_utf8_lossy(&stdin_out.stdout).trim(), expected_pk);

    // sign-manifest (with --seed-file + atomic --out) + verify-manifest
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
            "--seed-file",
            seed_file.to_str().unwrap(),
            "--in",
            manifest_path.to_str().unwrap(),
            "--out",
            signed_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(sign_out.status.success());
    assert!(signed_path.exists());

    // verify-manifest without --now-epoch fails closed (P1-4)
    let ver_no_clock = Command::new(bin)
        .args([
            "verify-manifest",
            "--key-id",
            "rel-2026",
            "--pubkey-hex",
            &pubkey,
            "--in",
            signed_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(!ver_no_clock.status.success());

    // verify-manifest with --allow-unverified-clock succeeds explicitly
    let ver_unverified = Command::new(bin)
        .args([
            "verify-manifest",
            "--key-id",
            "rel-2026",
            "--pubkey-hex",
            &pubkey,
            "--in",
            signed_path.to_str().unwrap(),
            "--allow-unverified-clock",
        ])
        .output()
        .unwrap();
    assert!(ver_unverified.status.success());

    // verify-manifest with --now-epoch succeeds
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

    // Layer-2 CLI cleanly points legacy `atod-calibrate` callers to Layer-1 `greenlight-mazda-atod`
    let moved_out = Command::new(bin)
        .args(["atod-calibrate"])
        .output()
        .unwrap();
    assert!(!moved_out.status.success());
    assert!(
        String::from_utf8_lossy(&moved_out.stderr).contains("greenlight-mazda-atod")
    );
}

// ── 7. Production Hardened Linux HTTPS CurlOtaTransport (Issue #4, Milestone 3) ──

fn write_exec_script(path: &Path, body: &str) {
    fs::write(path, body).unwrap();
    fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
}

#[test]
fn curl_ota_transport_enforces_hardened_flags_streaming_cap_and_fail_closed_validation() {
    let dir = TempDir::new("curl-ota");
    let ca_bundle = dir.path().join("ca-certificates.crt");
    fs::write(&ca_bundle, "-----BEGIN CERTIFICATE-----\nTEST\n-----END CERTIFICATE-----\n").unwrap();

    // 1. Verify exact hardened argv vector + timeout/redir clamping + `--` before URL
    let cfg = CurlOtaConfig::new(&ca_bundle)
        .with_interface("wlan0")
        .with_timeouts(999, 999)
        .with_max_redirs(99);
    let tr = CurlOtaTransport::new(cfg);
    let url = "https://ota.example.com/releases/v2/manifest.json";
    let args = tr.build_curl_args(url, 65_536).unwrap();

    assert_eq!(args[0], "-q", "-q must be argv[0] to disable ~/.curlrc");
    assert!(args.contains(&"--silent".to_string()));
    assert!(args.contains(&"--show-error".to_string()));
    assert!(args.contains(&"--fail".to_string()));
    assert!(args.contains(&"--globoff".to_string()));
    assert!(args.contains(&"--tlsv1.2".to_string()));
    assert!(args.contains(&"--location".to_string()));

    let assert_flag_val = |flag: &str, expected: &str| {
        let pos = args
            .iter()
            .position(|a| a == flag)
            .unwrap_or_else(|| panic!("missing flag {flag} in {args:?}"));
        assert_eq!(args[pos + 1], expected, "wrong value for {flag}");
    };
    assert_flag_val("--cacert", ca_bundle.to_str().unwrap());
    assert_flag_val("--proto", "=https");
    assert_flag_val("--proto-redir", "=https");
    assert_flag_val("--max-filesize", "65536");
    assert_flag_val("--connect-timeout", &MAX_CURL_CONNECT_TIMEOUT_SECS.to_string());
    assert_flag_val("--max-time", &MAX_CURL_MAX_TIME_SECS.to_string());
    assert_flag_val("--max-redirs", &MAX_CURL_MAX_REDIRS.to_string());
    assert_flag_val("--interface", "wlan0");
    assert_eq!(args[args.len() - 2], "--");
    assert_eq!(args[args.len() - 1], url);

    // max_redirs = 0 omits --location while preserving --proto-redir =https
    let no_redir_tr = CurlOtaTransport::new(CurlOtaConfig::new(&ca_bundle).with_max_redirs(0));
    let no_redir_args = no_redir_tr.build_curl_args(url, 0).unwrap();
    assert!(!no_redir_args.contains(&"--location".to_string()));
    assert!(no_redir_args.contains(&"--proto-redir".to_string()));
    // `--max-filesize` never passes `0` (older libcurl treats 0 as unlimited)
    let mf_idx = no_redir_args.iter().position(|a| a == "--max-filesize").unwrap();
    assert_eq!(no_redir_args[mf_idx + 1], "1");

    // 2. Fail-closed pre-spawn rejections: non-HTTPS URL, missing/empty/relative/symlink CA, bad iface
    assert!(matches!(
        tr.build_curl_args("http://ota.example.com/a", 1024),
        Err(OtaError::InsecureUrl(_))
    ));
    assert!(matches!(
        tr.build_curl_args("file:///etc/passwd", 1024),
        Err(OtaError::InsecureUrl(_))
    ));

    let missing_ca = dir.path().join("nope.crt");
    assert!(matches!(
        CurlOtaTransport::new(CurlOtaConfig::new(&missing_ca)).build_curl_args(url, 1024),
        Err(OtaError::Transport(_))
    ));

    let empty_ca = dir.path().join("empty.crt");
    fs::write(&empty_ca, b"").unwrap();
    assert!(matches!(
        CurlOtaTransport::new(CurlOtaConfig::new(&empty_ca)).build_curl_args(url, 1024),
        Err(OtaError::Transport(_))
    ));

    let sym_ca = dir.path().join("ca-symlink.crt");
    symlink(&ca_bundle, &sym_ca).unwrap();
    assert!(matches!(
        CurlOtaTransport::new(CurlOtaConfig::new(&sym_ca)).build_curl_args(url, 1024),
        Err(OtaError::Transport(_))
    ));

    assert!(matches!(
        CurlOtaTransport::new(CurlOtaConfig::new("relative/ca.crt")).build_curl_args(url, 1024),
        Err(OtaError::Transport(_))
    ));

    for bad_iface in ["", "-k", "wlan0\n", "123eth", "interface_name_way_too_long"] {
        assert!(
            CurlOtaTransport::new(CurlOtaConfig::new(&ca_bundle).with_interface(bad_iface))
                .build_curl_args(url, 1024)
                .is_err(),
            "expected bad iface {bad_iface:?} to be rejected"
        );
    }

    // 3. End-to-end streaming multi-chunk (> 64 KiB) download + Ed25519 manifest staging via mock curl!
    let sk = Ed25519SigningKey::from_seed([0x42u8; 32]);
    let mut keyring = TrustedKeyring::new();
    keyring.add_key("rel-2026", sk.public_key());

    let asset_bytes: Vec<u8> = (0..140_000u32)
        .map(|i| (i.wrapping_mul(17).wrapping_add(3) & 0xff) as u8)
        .collect();
    let asset_path = dir.path().join("asset.bin");
    fs::write(&asset_path, &asset_bytes).unwrap();

    let manifest = OtaManifest {
        schema: OTA_SCHEMA_V1,
        release_id: "curl-e2e-v3".into(),
        version_code: 3,
        board: MAZDA_GEN1_BOARD_ID.into(),
        issued_epoch_s: 1_700_000_000,
        expires_epoch_s: 1_800_000_000,
        cmdline: None,
        assets: vec![OtaAsset {
            kind: OtaAssetKind::OsmTiles,
            rel_path: "maps/test-region.mvt".into(),
            url: "https://ota.example.com/v3/test-region.mvt".into(),
            size_bytes: asset_bytes.len() as u64,
            sha256: Sha256::hash_bytes(&asset_bytes).to_hex(),
        }],
    };
    let signed_env = SignedOtaEnvelope::sign("rel-2026", &sk, &manifest).unwrap();
    let manifest_path = dir.path().join("signed-manifest.json");
    fs::write(&manifest_path, serde_json::to_vec(&signed_env).unwrap()).unwrap();

    let argv_log = dir.path().join("curl-argv.log");
    let mock_curl = dir.path().join("mock-curl.sh");
    write_exec_script(
        &mock_curl,
        &format!(
            "#!/bin/sh\nset -eu\nprintf '%s\\n' \"$@\" > \"{}\"\n# Verify scrubbed env vars\nif [ -n \"${{HTTPS_PROXY:-}}\" ] || [ -n \"${{CURL_CA_BUNDLE:-}}\" ] || [ -n \"${{SSLKEYLOGFILE:-}}\" ]; then\n  echo \"ENV_NOT_SCRUBBED\" >&2\n  exit 99\nfi\nlast=\"\"\nfor a in \"$@\"; do last=\"$a\"; done\ncase \"$last\" in\n  */manifest.json) cat \"{}\" ;;\n  */test-region.mvt) cat \"{}\" ;;\n  */oversize.bin) dd if=/dev/zero bs=4096 count=64 2>/dev/null ;;\n  */filesize63.bin) echo \"Maximum file size exceeded\" >&2; exit 63 ;;\n  */tls-fail.bin) echo \"curl: (60) SSL certificate problem\" >&2; exit 60 ;;\n  */loud-err.bin)\n    i=0\n    while [ \"$i\" -lt 256 ]; do\n      printf 'ERR_LINE_%03d_XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX\\n' \"$i\" >&2\n      i=$((i + 1))\n    done\n    exit 22\n    ;;\n  */stall.bin) exec sleep 10 ;;
  *) echo \"unknown url $last\" >&2; exit 22 ;;\nesac\n",
            argv_log.display(),
            manifest_path.display(),
            asset_path.display(),
        ),
    );

    let mut transport = CurlOtaTransport::new(
        CurlOtaConfig::new(&ca_bundle)
            .with_curl_bin(&mock_curl)
            .with_interface("wlan0"),
    );
    let ram_stage = dir.path().join("ram-stage");
    let policy = OtaVerifyPolicy {
        current_version_code: 2,
        now_epoch_s: 1_750_000_000,
        ..OtaVerifyPolicy::default()
    };

    let staged = stage_verified_release_in_ram(
        "https://ota.example.com/v3/manifest.json",
        &ram_stage,
        &keyring,
        &policy,
        &mut transport,
    )
    .unwrap();
    assert_eq!(staged.assets.len(), 1);
    assert_eq!(staged.total_bytes, asset_bytes.len() as u64);
    assert_eq!(fs::read(&staged.assets[0].staged_path).unwrap(), asset_bytes);

    let recorded_argv = fs::read_to_string(&argv_log).unwrap();
    let lines: Vec<&str> = recorded_argv.lines().collect();
    assert_eq!(lines[0], "-q");
    assert!(lines.contains(&"--tlsv1.2"));
    assert!(lines.contains(&"=https"));
    assert_eq!(lines[lines.len() - 2], "--");
    assert_eq!(lines[lines.len() - 1], "https://ota.example.com/v3/test-region.mvt");

    // 4. Mid-stream chunked oversize abort: 256 KiB stream against 32 KiB limit -> BudgetExceeded!
    let mut sink = Vec::new();
    let over_err = transport
        .fetch_to_writer("https://ota.example.com/v3/oversize.bin", 32_768, &mut sink)
        .unwrap_err();
    assert!(
        matches!(over_err, OtaError::BudgetExceeded { limit: 32_768, .. }),
        "expected BudgetExceeded, got {over_err:?}"
    );
    assert!(sink.len() <= 32_768);

    // 5. curl exit code 63 (CURLE_FILESIZE_EXCEEDED) -> BudgetExceeded!
    let err63 = transport
        .fetch_bytes("https://ota.example.com/v3/filesize63.bin", 4_096)
        .unwrap_err();
    assert!(matches!(err63, OtaError::BudgetExceeded { limit: 4_096, .. }));

    // 6. TLS verification failure (exit 60) -> Transport with stderr detail
    let err60 = transport
        .fetch_bytes("https://ota.example.com/v3/tls-fail.bin", 4_096)
        .unwrap_err();
    match err60 {
        OtaError::Transport(msg) => {
            assert!(msg.contains("60"));
            assert!(msg.contains("SSL certificate problem"));
        }
        other => panic!("expected Transport error, got {other:?}"),
    }

    // 7. Loud > 16 KiB stderr never deadlocks and error diagnostic stays bounded!
    let loud_err = transport
        .fetch_bytes("https://ota.example.com/v3/loud-err.bin", 4_096)
        .unwrap_err();
    match loud_err {
        OtaError::Transport(msg) => {
            assert!(msg.contains("22"));
            assert!(msg.len() <= 4_200, "stderr capture must be bounded, got {} bytes", msg.len());
        }
        other => panic!("expected Transport error, got {other:?}"),
    }

    // 8. Cooperative cancel_flag aborts a stalled download within < 1.5 s (vs 10 s sleep)!
    let cancel_flag = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let mut cancel_tr = CurlOtaTransport::new(
        CurlOtaConfig::new(&ca_bundle)
            .with_curl_bin(&mock_curl)
            .with_interface("wlan0"),
    )
    .with_cancel_flag(Arc::clone(&cancel_flag));
    let bg_cancel = Arc::clone(&cancel_flag);
    let flipper = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(120));
        bg_cancel.store(true, std::sync::atomic::Ordering::Release);
    });
    let t0 = std::time::Instant::now();
    let cancel_err = cancel_tr
        .fetch_bytes("https://ota.example.com/v3/stall.bin", 4_096)
        .unwrap_err();
    let elapsed = t0.elapsed();
    flipper.join().unwrap();
    assert!(
        matches!(cancel_err, OtaError::Transport(ref m) if m.contains("cancelled")),
        "expected cancelled Transport error, got {cancel_err:?}"
    );
    assert!(
        elapsed < Duration::from_secs(2),
        "cancel_flag must abort stalled curl promptly, took {elapsed:?}"
    );
}
