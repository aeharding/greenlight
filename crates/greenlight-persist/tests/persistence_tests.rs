//! Exhaustive unit & integration tests for `greenlight-persist` (Issue #14).
//!
//! Covers:
//! - IEEE 802.3 CRC32 & RFC 4648 base64 codec vectors & strict rejection
//! - GLP1 framed encoding, bit-flip/truncation detection, forward-compatible schema evolution
//! - Double-buffered atomic persistence + `.bak` recovery + double-corruption fallback to defaults
//! - FM presets, Night Trim / Auto Screen-Off (#1), Commander mapping (#2), VehicleSettingKey, CarPlay keys
//! - Zero-brick removable storage guard (rejects Mazda eMMC usdhc3/2198000, gpmi/mtd/ubi/ffx, ecspi1, ocotp, tmpfs)
//! - Atomic BlueZ & CarPlay/HomeKit vault capture/sync/restore, unchanged 0-write skip, 0600 permissions, symlink/traversal rejection
//! - 0.41 s ACC-OFF quiesce sequence (flush -> syncfs -> MS_REMOUNT|MS_RDONLY), post-quiesce write deferral, resume_writable, budget guard
//! - Pure InMemory bench/simulator fallback
//! - End-to-end `greenlight-persist` CLI binary integration test

use greenlight_hal::{TunerBand, VehicleSettingKey, VehicleSettingValue};
use greenlight_persist::{
    ACC_OFF_USB_POWER_CUT_WINDOW, AudioSource, AutoScreenOff, CarPlayPairingRegistry,
    DEFAULT_ACC_OFF_QUIESCE_BUDGET, DeviceSafety, DiscoveryConfig, FavoritesAction, HomeButtonMode,
    IntegrityError, LoadStatus, MAX_BACKLIGHT_LEVEL, MAX_RADIO_PRESETS, MockStoragePlatform,
    PairedController, PersistConfig, PersistError, PersistManager, QuiesceState,
    SETTINGS_FILENAME, SETTINGS_SCHEMA_V1, ScreenOffGate, StorageError, StorageMode, StorageOp,
    StoragePolicy, SysBlockInfo, UserSettings, VAULTS_SUBDIR, VaultBinding, VaultError, VaultKind,
    VaultRestoreOutcome, VaultSyncOutcome, WriteOutcome, b64_decode, b64_encode, base_block_device,
    classify_device, crc32, decode_framed, discover_storage, encode_framed, find_mount_for_path,
    parse_proc_mounts, restore_vault_from_disk, sync_vault_to_disk, validate_vault_rel_path,
};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

static TEST_ID: AtomicU64 = AtomicU64::new(1);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(tag: &str) -> Self {
        let id = TEST_ID.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "greenlight-persist-test-{tag}-{}-{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create temp dir");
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

// ── 1. CRC32, Base64 & GLP1 Framing Tests ────────────────────────────────────

#[test]
fn crc32_and_base64_match_standard_vectors() {
    assert_eq!(crc32(b""), 0x0000_0000);
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);

    // RFC 4648 §10 test vectors
    let vectors = [
        (b"".as_slice(), ""),
        (b"f", "Zg=="),
        (b"fo", "Zm8="),
        (b"foo", "Zm9v"),
        (b"foob", "Zm9vYg=="),
        (b"fooba", "Zm9vYmE="),
        (b"foobar", "Zm9vYmFy"),
    ];
    for (raw, enc) in vectors {
        assert_eq!(b64_encode(raw), enc);
        assert_eq!(b64_decode(enc).unwrap(), raw);
    }

    // Strict canonical base64 rejection
    assert!(b64_decode("abc").is_err()); // bad length
    assert!(b64_decode("Z===").is_err()); // malformed padding
    assert!(b64_decode("Zh==").is_err()); // non-zero canonical pad bits
    assert!(b64_decode("Zm9!").is_err()); // invalid char
}

#[test]
fn glp1_frame_detects_bitflip_truncation_schema_mismatch_and_supports_forward_compat() {
    let settings = UserSettings::default();
    let (hdr, encoded) = encode_framed(SETTINGS_SCHEMA_V1, 7, 1_764_988_800, &settings).unwrap();
    let p = Path::new("settings.glp");

    let (dec_hdr, dec_val): (_, UserSettings) =
        decode_framed(p, SETTINGS_SCHEMA_V1, &encoded).unwrap();
    assert_eq!(dec_hdr, hdr);
    assert_eq!(dec_val, settings);

    // Flip 1 byte in JSON payload -> CRC32 caught BEFORE JSON parse!
    let mut flipped = encoded.clone();
    let last = flipped.len() - 2;
    flipped[last] ^= 0x01;
    assert!(matches!(
        decode_framed::<UserSettings>(p, SETTINGS_SCHEMA_V1, &flipped),
        Err(IntegrityError::CrcMismatch { .. })
    ));

    // Truncated write (simulated power drop) -> CRC32 caught!
    let truncated = &encoded[..encoded.len() - 10];
    assert!(matches!(
        decode_framed::<UserSettings>(p, SETTINGS_SCHEMA_V1, truncated),
        Err(IntegrityError::CrcMismatch { .. })
    ));

    // Schema version mismatch rejected
    assert!(matches!(
        decode_framed::<UserSettings>(p, 2, &encoded),
        Err(IntegrityError::UnsupportedSchema { got: 1, expected: 2, .. })
    ));

    // Forward compatibility: minimal older JSON with missing fields still verifies CRC & loads defaults!
    let old_body = br#"{"tuner":{"last_freq_khz":91500}}
"#;
    let old_crc = crc32(old_body);
    let mut old_raw = format!("GLP1 crc32={old_crc:08x} schema=1 gen=1 ts=100\n").into_bytes();
    old_raw.extend_from_slice(old_body);
    let (_, upgraded): (_, UserSettings) = decode_framed(p, SETTINGS_SCHEMA_V1, &old_raw).unwrap();
    assert_eq!(upgraded.tuner.last_freq_khz, 91_500);
    assert_eq!(upgraded.display, UserSettings::default().display);
    assert_eq!(upgraded.commander, UserSettings::default().commander);
}

// ── 2. Schema Domain Rules (#1 Night Trim, #2 Commander, FM Presets, Keys) ───

#[test]
fn settings_schema_sanitizes_fm_presets_night_trim_commander_and_vehicle() {
    let mut s = UserSettings::default();

    // FM presets (clamped, deduplicated, max 18 slots)
    assert!(s.tuner.set_preset(0, TunerBand::Fm, 89_900, Some("  WORT  ".into())));
    assert!(s.tuner.set_preset(1, TunerBand::Fm, 200_000, Some("Clamped".into())));
    assert!(s.tuner.set_preset(2, TunerBand::Am, 100, None));
    assert!(!s.tuner.set_preset(MAX_RADIO_PRESETS as u8, TunerBand::Fm, 99_500, None));

    assert_eq!(s.tuner.preset(0).unwrap().label.as_deref(), Some("WORT"));
    assert_eq!(s.tuner.preset(1).unwrap().freq_khz, 108_000);
    assert_eq!(s.tuner.preset(2).unwrap().freq_khz, 530);
    assert!(s.tuner.remove_preset(2));
    assert!(s.tuner.preset(2).is_none());

    // Issue #1: Night Trim & Auto Screen-Off
    s.display.day_brightness = 9999;
    s.display.night_brightness = 1200;
    s.display.night_trim_offset = -400;
    s.display.auto_screen_off = AutoScreenOff::Sec30;
    s.display.auto_screen_off_gate = ScreenOffGate::NightOnly;
    s.display.backlight_ramp_ms = 50; // below min 100
    assert_eq!(s.display.auto_screen_off.timeout_secs(), Some(30));

    // Issue #2: Commander mapping
    s.commander.home_button_mode = HomeButtonMode::StockMazda;
    s.commander.favorites_action = FavoritesAction::ToggleCarPlayHome;
    s.commander.long_press_ms = 5000; // above max 1500

    // Audio & Vehicle
    s.audio.media_volume = 99;
    s.audio.last_source = AudioSource::FmRadio;
    s.vehicle.set(
        VehicleSettingKey::WalkAwayLock,
        VehicleSettingValue::Bool(true),
    );
    s.vehicle.set(
        VehicleSettingKey::HudHeight,
        VehicleSettingValue::Int(2),
    );

    s.sanitize();
    assert_eq!(s.display.day_brightness, MAX_BACKLIGHT_LEVEL);
    assert_eq!(s.display.effective_night_brightness(), 800);
    assert_eq!(s.display.backlight_ramp_ms, 100);
    assert_eq!(s.commander.long_press_ms, 1500);
    assert_eq!(s.audio.media_volume, 63);
    assert_eq!(
        s.vehicle.get(VehicleSettingKey::WalkAwayLock),
        Some(&VehicleSettingValue::Bool(true))
    );
    assert_eq!(
        s.vehicle.get(VehicleSettingKey::HudHeight),
        Some(&VehicleSettingValue::Int(2))
    );
}

#[test]
fn carplay_pairing_registry_validates_hex_keys_and_upserts_controllers() {
    let mut reg = CarPlayPairingRegistry {
        accessory_id: Some("AA:BB:CC:DD:EE:FF".into()),
        accessory_ltsk_hex: Some("1".repeat(64)),
        accessory_ltpk_hex: Some("2".repeat(64)),
        controllers: Vec::new(),
    };
    assert!(reg.validate().is_ok());

    reg.upsert_controller(PairedController {
        controller_id: "iphone-se-01".into(),
        ltpk_hex: "AB".repeat(32),
        device_name: Some("Alex's iPhone".into()),
        bt_mac: Some("11:22:33:44:55:66".into()),
        is_admin: true,
        paired_epoch_s: 1_764_988_000,
        last_seen_epoch_s: 1_764_988_500,
    })
    .unwrap();
    assert_eq!(
        reg.find_controller("iphone-se-01").unwrap().ltpk_hex,
        "ab".repeat(32)
    );

    // Reject bad key length
    assert!(
        reg.upsert_controller(PairedController {
            controller_id: "bad-key".into(),
            ltpk_hex: "deadbeef".into(),
            device_name: None,
            bt_mac: None,
            is_admin: false,
            paired_epoch_s: 0,
            last_seen_epoch_s: 0,
        })
        .is_err()
    );

    assert!(reg.remove_controller("iphone-se-01"));
    assert!(reg.find_controller("iphone-se-01").is_none());
}

// ── 3. Double-Buffered Corruption Recovery & Fallback Tests ──────────────────

#[test]
fn double_buffered_settings_recovers_from_corrupt_primary_and_falls_back_on_double_corrupt() {
    let dir = TempDir::new("double-buf");

    // First write (gen 1) + second write (gen 2 -> rotates gen 1 into `.bak`!)
    {
        let mut mgr = PersistManager::open(
            PersistConfig::for_explicit_dir(dir.path()),
            Box::new(MockStoragePlatform::default()),
        );
        assert_eq!(mgr.settings_load_status(), &LoadStatus::FreshDefaults);

        let w1 = mgr
            .update_settings(|s| {
                s.tuner.set_preset(0, TunerBand::Fm, 89_900, Some("WORT".into()));
                s.display.auto_screen_off = AutoScreenOff::Sec30;
            })
            .unwrap();
        assert_eq!(w1, WriteOutcome::Persisted { generation: 1 });

        let w2 = mgr
            .update_settings(|s| {
                s.display.auto_screen_off = AutoScreenOff::Sec60;
                s.display.night_trim_offset = -250;
            })
            .unwrap();
        assert_eq!(w2, WriteOutcome::Persisted { generation: 2 });
    }

    assert!(dir.path().join(SETTINGS_FILENAME).is_file());
    assert!(dir.path().join(format!("{SETTINGS_FILENAME}.bak")).is_file());

    // Corrupt primary (simulate abrupt FTL power-cut corruption) -> MUST recover gen 1 from `.bak`!
    fs::write(dir.path().join(SETTINGS_FILENAME), b"CORRUPTED-ZEROED-SECTOR").unwrap();
    {
        let mgr = PersistManager::open(
            PersistConfig::for_explicit_dir(dir.path()),
            Box::new(MockStoragePlatform::default()),
        );
        assert!(matches!(
            mgr.settings_load_status(),
            LoadStatus::RecoveredFromBackup { generation: 1, .. }
        ));
        assert_eq!(mgr.settings().display.auto_screen_off, AutoScreenOff::Sec30);
        assert_eq!(mgr.settings().tuner.preset(0).unwrap().freq_khz, 89_900);
    }

    // Corrupt BOTH primary and `.bak` -> MUST fail safe to clean defaults (zero panic!)
    fs::write(
        dir.path().join(format!("{SETTINGS_FILENAME}.bak")),
        b"ALSO-CORRUPT",
    )
    .unwrap();
    {
        let mgr = PersistManager::open(
            PersistConfig::for_explicit_dir(dir.path()),
            Box::new(MockStoragePlatform::default()),
        );
        assert!(matches!(
            mgr.settings_load_status(),
            LoadStatus::FallbackToDefaults { .. }
        ));
        assert_eq!(mgr.settings(), &UserSettings::default());
    }
}

// ── 4. Zero-Brick Removable Storage Guard Tests ──────────────────────────────

#[test]
fn zero_brick_device_classifier_allows_removable_sd_usb_and_forbids_all_internal_flash() {
    // SAFE: Mazda Gen-1 USB SD card reader (usbh1 0424:4040 -> /dev/sda4, even if removable=0 on USB hub)
    assert_eq!(
        classify_device(
            "/dev/sda4",
            "ext4",
            &SysBlockInfo {
                removable: Some(false),
                sysfs_target: Some("../devices/soc0/soc/2100000.bus/2184200.usb/ci_hdrc.1/usb2/2-1/2-1.1/host0/block/sda".into()),
            }
        ),
        DeviceSafety::SafeRemovable
    );
    // SAFE: Removable USB flash drive
    assert_eq!(
        classify_device(
            "/dev/sdb1",
            "vfat",
            &SysBlockInfo {
                removable: Some(true),
                sysfs_target: None,
            }
        ),
        DeviceSafety::SafeRemovable
    );
    // SAFE: External removable SD card on non-usdhc3 mmcblk
    assert_eq!(
        classify_device(
            "/dev/mmcblk0p4",
            "ext4",
            &SysBlockInfo {
                removable: Some(true),
                sysfs_target: Some("../devices/soc0/2190000.mmc/mmc_host/mmc0/block/mmcblk0".into()),
            }
        ),
        DeviceSafety::SafeRemovable
    );

    // FORBIDDEN: Mazda Gen-1 internal eMMC (usdhc3 @ 2198000.mmc) — EVEN IF removable claimed true!
    assert!(matches!(
        classify_device(
            "/dev/mmcblk1p5",
            "ext4",
            &SysBlockInfo {
                removable: Some(true),
                sysfs_target: Some("../devices/soc0/2198000.mmc/mmc_host/mmc1/block/mmcblk1".into()),
            }
        ),
        DeviceSafety::ForbiddenInternalFlash(_)
    ));
    // FORBIDDEN: Non-removable eMMC
    assert!(matches!(
        classify_device(
            "/dev/mmcblk2p1",
            "ext4",
            &SysBlockInfo {
                removable: Some(false),
                sysfs_target: None,
            }
        ),
        DeviceSafety::ForbiddenInternalFlash(_)
    ));
    // FORBIDDEN: eMMC boot/RPMB hardware partitions
    assert!(matches!(
        classify_device("/dev/mmcblk0boot0", "raw", &SysBlockInfo::default()),
        DeviceSafety::ForbiddenInternalFlash(_)
    ));
    // FORBIDDEN: NAND / NOR / UBI / FlashFX / OCOTP
    for dev in ["/dev/mtdblock0", "/dev/mtd0", "/dev/ubi0_0", "/dev/ffx01p1"] {
        assert!(
            matches!(
                classify_device(dev, "ext4", &SysBlockInfo::default()),
                DeviceSafety::ForbiddenInternalFlash(_)
            ),
            "expected ForbiddenInternalFlash for {dev}"
        );
    }
    assert!(matches!(
        classify_device(
            "/dev/sda1",
            "ext4",
            &SysBlockInfo {
                removable: Some(true),
                sysfs_target: Some("../devices/soc0/00112000.gpmi/mtd0".into()),
            }
        ),
        DeviceSafety::ForbiddenInternalFlash(_)
    ));

    // VOLATILE RAM: tmpfs / rootfs / overlay -> rejected for persistence (triggers InMemory fallback)
    assert!(matches!(
        classify_device("tmpfs", "tmpfs", &SysBlockInfo::default()),
        DeviceSafety::VolatileRam(_)
    ));
    assert!(matches!(
        classify_device("rootfs", "rootfs", &SysBlockInfo::default()),
        DeviceSafety::VolatileRam(_)
    ));

    // Helper checks
    assert_eq!(base_block_device("/dev/sda4").as_deref(), Some("sda"));
    assert_eq!(base_block_device("/dev/mmcblk0p4").as_deref(), Some("mmcblk0"));
}

#[test]
fn discovery_rejects_internal_emmc_prefers_p4_removable_and_falls_back_to_in_memory() {
    let fake_mnt = TempDir::new("fake-p4-mnt");
    let mnt_str = fake_mnt.path().to_str().unwrap();

    // Case A: Mountpoint backed by internal eMMC (usdhc3) -> REJECTED -> InMemory fallback!
    let mut plat_emmc = MockStoragePlatform {
        proc_mounts: format!("/dev/mmcblk1p5 {mnt_str} ext4 rw,relatime 0 0\n"),
        ..MockStoragePlatform::default()
    };
    plat_emmc.sys_blocks.insert(
        "mmcblk1".into(),
        SysBlockInfo {
            removable: Some(false),
            sysfs_target: Some("../devices/soc0/2198000.mmc/block/mmcblk1".into()),
        },
    );
    let cfg_emmc = DiscoveryConfig {
        policy: StoragePolicy::RemovableOnly,
        explicit_dir: None,
        candidate_mounts: vec![fake_mnt.path().to_path_buf()],
        candidate_devices: Vec::new(),
        allow_auto_mount: false,
        ..DiscoveryConfig::default()
    };
    let mode_emmc = discover_storage(&cfg_emmc, &mut plat_emmc);
    assert!(
        !mode_emmc.is_persistent(),
        "internal eMMC must NEVER be selected for persistence"
    );

    // Case B: Mountpoint backed by removable USB SD p4 (/dev/sda4) -> ACCEPTED!
    let mut plat_sd = MockStoragePlatform {
        proc_mounts: format!(
            "rootfs / rootfs rw 0 0\n/dev/sda4 {mnt_str} ext4 rw,noatime,sync 0 0\n"
        ),
        ..MockStoragePlatform::default()
    };
    plat_sd.sys_blocks.insert(
        "sda".into(),
        SysBlockInfo {
            removable: Some(true),
            sysfs_target: Some("../devices/usb2/block/sda".into()),
        },
    );
    let mode_sd = discover_storage(&cfg_emmc, &mut plat_sd);
    assert!(matches!(
        mode_sd,
        StorageMode::Persistent {
            ref backing_device,
            ref mount_point,
            ..
        } if backing_device.as_deref() == Some("/dev/sda4")
            && mount_point.as_deref() == Some(fake_mnt.path())
    ));

    // Case C: Auto-mount prefers p4 (`sda4`) over `sda1`!
    let auto_mp = TempDir::new("auto-mnt-p4");
    let mut plat_auto = MockStoragePlatform {
        proc_mounts: "rootfs / rootfs rw 0 0\n".into(),
        existing_devices: vec![PathBuf::from("/dev/sda1"), PathBuf::from("/dev/sda4")],
        ..MockStoragePlatform::default()
    };
    plat_auto.sys_blocks.insert(
        "sda".into(),
        SysBlockInfo {
            removable: Some(true),
            sysfs_target: Some("../devices/usb2/block/sda".into()),
        },
    );
    let cfg_auto = DiscoveryConfig {
        policy: StoragePolicy::RemovableOnly,
        explicit_dir: None,
        candidate_mounts: Vec::new(),
        candidate_devices: vec!["sda4".into(), "sda1".into()],
        auto_mount_target: auto_mp.path().to_path_buf(),
        allow_auto_mount: true,
    };
    let mode_auto = discover_storage(&cfg_auto, &mut plat_auto);
    assert!(mode_auto.is_persistent());
    assert_eq!(
        plat_auto.ops,
        vec![StorageOp::MountRemovable {
            dev: PathBuf::from("/dev/sda4"),
            mount_point: auto_mp.path().to_path_buf(),
            fstype: "ext4".into(),
        }]
    );

    // Mount path lookup edge case (nested mounts & spaces)
    let parsed = parse_proc_mounts(
        "rootfs / rootfs rw 0 0\n/dev/sda1 /mnt/my\\040usb vfat rw 0 0\n/dev/sda4 /mnt/my\\040usb/data ext4 rw 0 0\n",
    );
    let m = find_mount_for_path(&parsed, Path::new("/mnt/my usb/data/settings.glp")).unwrap();
    assert_eq!(m.device, "/dev/sda4");
}

// ── 5. BlueZ & CarPlay/HomeKit Atomic Key Vault Tests ────────────────────────

#[test]
fn atomic_bluez_and_carplay_vaults_sync_dedup_preserve_0600_and_recover_from_backup() {
    let data = TempDir::new("vault-data");
    let bt_live = TempDir::new("bt-live");
    let bt_restored = TempDir::new("bt-restored");

    // Populate realistic BlueZ adapter + bonded iPhone pairing tree with 0600 link keys
    let dev_dir = bt_live.path().join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66");
    fs::create_dir_all(&dev_dir).unwrap();
    let info_path = dev_dir.join("info");
    let info_v1 = b"[General]\nName=Alex iPhone\nTrusted=true\n[LinkKey]\nKey=0123456789ABCDEF0123456789ABCDEF\n";
    fs::write(&info_path, info_v1).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(&info_path, fs::Permissions::from_mode(0o600)).unwrap();
    }

    let binding = VaultBinding::bluez(bt_live.path());

    // Sync #1 -> Persisted (gen 1)
    let r1 = sync_vault_to_disk(data.path(), &binding).unwrap();
    assert!(matches!(
        r1,
        VaultSyncOutcome::Synced {
            vault: VaultKind::Bluez,
            file_count: 1,
            generation: 1,
            ..
        }
    ));

    // Sync #2 with zero changes -> Unchanged (0 writes to SD!)
    let r2 = sync_vault_to_disk(data.path(), &binding).unwrap();
    assert_eq!(
        r2,
        VaultSyncOutcome::Unchanged {
            vault: VaultKind::Bluez,
            file_count: 1
        }
    );

    // Update pairing key -> Sync #3 rotates gen 1 into `.bak` and writes gen 2!
    let info_v2 = b"[General]\nName=Alex iPhone\nTrusted=true\n[LinkKey]\nKey=FEDCBA9876543210FEDCBA9876543210\n";
    fs::write(&info_path, info_v2).unwrap();
    let r3 = sync_vault_to_disk(data.path(), &binding).unwrap();
    assert!(matches!(
        r3,
        VaultSyncOutcome::Synced { generation: 2, .. }
    ));

    // Restore into clean cold-boot tmpfs dir -> exact bytes + exact 0600 mode!
    let restore_binding = VaultBinding::bluez(bt_restored.path());
    let res = restore_vault_from_disk(data.path(), &restore_binding).unwrap();
    assert_eq!(
        res,
        VaultRestoreOutcome::Restored {
            vault: VaultKind::Bluez,
            file_count: 1,
            raw_bytes: info_v2.len() as u64,
            recovered_from_backup: false,
        }
    );
    let restored_info = bt_restored
        .path()
        .join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66/info");
    assert_eq!(fs::read(&restored_info).unwrap(), info_v2);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(
            fs::metadata(&restored_info).unwrap().permissions().mode() & 0o777,
            0o600
        );
    }

    // Corrupt primary bluez.vault -> restore automatically recovers gen 1 from bluez.vault.bak!
    let primary_vault = data.path().join(VAULTS_SUBDIR).join("bluez.vault");
    fs::write(&primary_vault, b"TRUNCATED-VAULT").unwrap();
    let bt_recovered = TempDir::new("bt-recovered");
    let rec_res = restore_vault_from_disk(data.path(), &VaultBinding::bluez(bt_recovered.path())).unwrap();
    assert_eq!(
        rec_res,
        VaultRestoreOutcome::Restored {
            vault: VaultKind::Bluez,
            file_count: 1,
            raw_bytes: info_v1.len() as u64,
            recovered_from_backup: true,
        }
    );
    assert_eq!(
        fs::read(
            bt_recovered
                .path()
                .join("AA:BB:CC:DD:EE:01/11:22:33:44:55:66/info")
        )
        .unwrap(),
        info_v1
    );
}

#[test]
fn vault_rejects_path_traversal_symlinks_and_size_caps() {
    for bad in ["", "/etc/passwd", "../secret", "a/../b", "a/./b", "a\\b", "a//b"] {
        assert!(
            matches!(
                validate_vault_rel_path(bad),
                Err(VaultError::InvalidEntryPath { .. })
            ),
            "expected InvalidEntryPath for {bad:?}"
        );
    }

    // Reject symlink inside runtime dir during capture
    #[cfg(unix)]
    {
        let data = TempDir::new("vault-sym-data");
        let live = TempDir::new("vault-sym-live");
        let outside = TempDir::new("vault-sym-outside");
        let secret = outside.path().join("passwd");
        fs::write(&secret, b"root:x:0:0").unwrap();
        std::os::unix::fs::symlink(&secret, live.path().join("leak")).unwrap();

        let err = sync_vault_to_disk(data.path(), &VaultBinding::carplay_homekit(live.path()))
            .unwrap_err();
        assert!(matches!(err, VaultError::SymlinkRejected(_)));
    }

    // Enforce size cap
    let data = TempDir::new("vault-cap-data");
    let live = TempDir::new("vault-cap-live");
    fs::write(live.path().join("huge.bin"), vec![0x55u8; 2048]).unwrap();
    let mut binding = VaultBinding::carplay_homekit(live.path());
    binding.max_raw_bytes = 1024;
    let err = sync_vault_to_disk(data.path(), &binding).unwrap_err();
    assert!(matches!(err, VaultError::SizeLimitExceeded { limit: 1024 }));
}

// ── 6. 0.41 s ACC-OFF Power-Drop Quiesce & In-Memory Fallback Tests ──────────

#[test]
fn acc_off_quiesce_flushes_dirty_state_syncs_fs_remounts_ro_and_defers_later_writes() {
    let mnt = TempDir::new("quiesce-mnt");
    let bt_live = TempDir::new("quiesce-bt");
    let mnt_str = mnt.path().to_str().unwrap();

    fs::write(bt_live.path().join("settings"), b"[General]\nPowered=true\n").unwrap();

    let mut plat = MockStoragePlatform {
        proc_mounts: format!("/dev/sda4 {mnt_str} ext4 rw,noatime,sync 0 0\n"),
        ..MockStoragePlatform::default()
    };
    plat.sys_blocks.insert(
        "sda".into(),
        SysBlockInfo {
            removable: Some(true),
            sysfs_target: Some("../devices/usb2/block/sda".into()),
        },
    );

    let cfg = PersistConfig {
        discovery: DiscoveryConfig {
            policy: StoragePolicy::RemovableOnly,
            explicit_dir: None,
            candidate_mounts: vec![mnt.path().to_path_buf()],
            candidate_devices: Vec::new(),
            allow_auto_mount: false,
            ..DiscoveryConfig::default()
        },
        vaults: vec![VaultBinding::bluez(bt_live.path())],
    };

    let mut mgr = PersistManager::open(cfg, Box::new(plat));
    assert!(mgr.storage_mode().is_persistent());
    let data_dir = mgr.storage_mode().data_dir().unwrap().to_path_buf();

    // Deferred high-frequency Night Trim mutation (still dirty in RAM)
    mgr.mutate_settings_deferred(|s| {
        s.display.auto_screen_off = AutoScreenOff::Sec15;
        s.display.night_trim_offset = -300;
    });
    assert!(mgr.settings_dirty());

    // Trigger ACC-OFF quiesce inside the 0.41 s USB/SD power-cut window!
    let report = mgr.quiesce_for_power_loss(DEFAULT_ACC_OFF_QUIESCE_BUDGET);
    assert!(report.within_power_cut_window);
    assert!(report.elapsed < ACC_OFF_USB_POWER_CUT_WINDOW);
    assert!(report.flushed_settings);
    assert_eq!(report.synced_vaults, vec![VaultKind::Bluez]);
    assert!(report.filesystem_synced);
    assert!(report.remounted_read_only);
    assert!(report.warnings.is_empty());
    assert_eq!(mgr.quiesce_state(), QuiesceState::ReadOnlyQuiesced);
    assert!(!mgr.settings_dirty());

    // Subsequent mutations while quiesced stay in RAM (NEVER touch unpowered USB/SD!)
    let deferred = mgr
        .update_settings(|s| {
            s.audio.media_volume = 10;
        })
        .unwrap();
    assert_eq!(deferred, WriteOutcome::DeferredQuiesced);
    assert_eq!(mgr.settings().audio.media_volume, 10);

    // Calling quiesce a second time is an idempotent no-op
    let rep2 = mgr.quiesce_for_power_loss(DEFAULT_ACC_OFF_QUIESCE_BUDGET);
    assert!(!rep2.flushed_settings);
    assert!(rep2.synced_vaults.is_empty());

    // ACC turned back ON before VIP deep sleep -> resume_writable() remounts RW and flushes!
    mgr.resume_writable().unwrap();
    assert_eq!(mgr.quiesce_state(), QuiesceState::Active);
    let flushed_after_resume = mgr.flush_settings().unwrap();
    assert_eq!(flushed_after_resume, WriteOutcome::Persisted { generation: 2 });

    // Verify on disk that both the ACC-OFF flush AND resumed flush actually persisted
    let reloaded = PersistManager::open(
        PersistConfig::for_explicit_dir(&data_dir),
        Box::new(MockStoragePlatform::default()),
    );
    assert_eq!(reloaded.settings().display.auto_screen_off, AutoScreenOff::Sec15);
    assert_eq!(reloaded.settings().display.night_trim_offset, -300);
    assert_eq!(reloaded.settings().audio.media_volume, 10);
}

#[test]
fn quiesce_with_zero_budget_skips_dirty_flush_but_still_syncs_and_remounts_ro() {
    let mnt = TempDir::new("quiesce-budget");
    let mnt_str = mnt.path().to_str().unwrap();

    let mut plat = MockStoragePlatform {
        proc_mounts: format!("/dev/sda4 {mnt_str} ext4 rw,noatime,sync 0 0\n"),
        ..MockStoragePlatform::default()
    };
    plat.sys_blocks.insert(
        "sda".into(),
        SysBlockInfo {
            removable: Some(true),
            sysfs_target: Some("../devices/usb2/block/sda".into()),
        },
    );

    let cfg = PersistConfig {
        discovery: DiscoveryConfig {
            policy: StoragePolicy::RemovableOnly,
            explicit_dir: None,
            candidate_mounts: vec![mnt.path().to_path_buf()],
            candidate_devices: Vec::new(),
            allow_auto_mount: false,
            ..DiscoveryConfig::default()
        },
        vaults: Vec::new(),
    };

    let mut mgr = PersistManager::open(cfg, Box::new(plat));
    mgr.mutate_settings_deferred(|s| s.audio.muted = true);

    let report = mgr.quiesce_for_power_loss(Duration::ZERO);
    assert!(report.skipped_due_to_budget);
    assert!(!report.flushed_settings);
    assert!(report.filesystem_synced);
    assert!(report.remounted_read_only);
    assert_eq!(mgr.quiesce_state(), QuiesceState::ReadOnlyQuiesced);
}

#[test]
fn quiesce_handles_remount_ebusy_gracefully_without_panicking() {
    let mnt = TempDir::new("quiesce-ebusy");
    let mnt_str = mnt.path().to_str().unwrap();

    let mut plat = MockStoragePlatform {
        proc_mounts: format!("/dev/sda4 {mnt_str} ext4 rw,noatime,sync 0 0\n"),
        remount_ro_result: Some(Err(StorageError::RemountFailed("EBUSY".into()))),
        ..MockStoragePlatform::default()
    };
    plat.sys_blocks.insert(
        "sda".into(),
        SysBlockInfo {
            removable: Some(true),
            sysfs_target: Some("../devices/usb2/block/sda".into()),
        },
    );
    let cfg = PersistConfig {
        discovery: DiscoveryConfig {
            policy: StoragePolicy::RemovableOnly,
            explicit_dir: None,
            candidate_mounts: vec![mnt.path().to_path_buf()],
            candidate_devices: Vec::new(),
            allow_auto_mount: false,
            ..DiscoveryConfig::default()
        },
        vaults: Vec::new(),
    };
    let mut mgr = PersistManager::open(cfg, Box::new(plat));
    let rep = mgr.quiesce_for_power_loss(DEFAULT_ACC_OFF_QUIESCE_BUDGET);
    assert!(rep.filesystem_synced);
    assert!(!rep.remounted_read_only);
    assert!(!rep.warnings.is_empty());
    assert_eq!(mgr.quiesce_state(), QuiesceState::ReadOnlyQuiesced);
}

#[test]
fn in_memory_fallback_works_cleanly_for_bench_and_simulator() {
    let mut mgr = PersistManager::open(
        PersistConfig::in_memory(),
        Box::new(MockStoragePlatform::default()),
    );
    assert!(!mgr.storage_mode().is_persistent());
    assert_eq!(mgr.settings_load_status(), &LoadStatus::InMemoryDefaults);

    let out = mgr
        .update_settings(|s| {
            s.commander.favorites_action = FavoritesAction::ToggleScreenOff;
            s.tuner.set_preset(0, TunerBand::Fm, 93_100, Some("WXRT".into()));
        })
        .unwrap();
    assert_eq!(out, WriteOutcome::InMemoryOnly);
    assert_eq!(mgr.settings().tuner.preset(0).unwrap().freq_khz, 93_100);

    let cp_out = mgr
        .update_carplay_pairings(|reg| {
            reg.accessory_id = Some("00:11:22:33:44:55".into());
            reg.accessory_ltpk_hex = Some("a".repeat(64));
            Ok(())
        })
        .unwrap();
    assert_eq!(cp_out, WriteOutcome::InMemoryOnly);

    // Invalid CarPlay pairing key rejected even in InMemory mode
    let bad = mgr.update_carplay_pairings(|reg| {
        reg.accessory_ltsk_hex = Some("not-64-hex".into());
        Ok(())
    });
    assert!(matches!(bad, Err(PersistError::Validation(_))));

    let rep = mgr.quiesce_for_power_loss(DEFAULT_ACC_OFF_QUIESCE_BUDGET);
    assert!(!rep.storage_was_persistent);
    assert!(rep.within_power_cut_window);
}

// ── 7. End-to-End CLI Integration Tests ──────────────────────────────────────

#[test]
fn cli_end_to_end_status_sync_restore_settings_and_quiesce() {
    let bin = env!("CARGO_BIN_EXE_greenlight-persist");
    let data = TempDir::new("cli-data");
    let bt_src = TempDir::new("cli-bt-src");
    let bt_dst = TempDir::new("cli-bt-dst");
    let cp_src = TempDir::new("cli-cp-src");
    let cp_dst = TempDir::new("cli-cp-dst");

    fs::create_dir_all(bt_src.path().join("AA:BB:CC:DD:EE:FF")).unwrap();
    fs::write(
        bt_src.path().join("AA:BB:CC:DD:EE:FF/settings"),
        b"[General]\nDiscoverable=false\n",
    )
    .unwrap();
    fs::write(cp_src.path().join("accessory.key"), b"ed25519-key-material").unwrap();

    // 1. status
    let st = Command::new(bin)
        .args([
            "status",
            "--data-dir",
            data.path().to_str().unwrap(),
            "--explicit-dir",
        ])
        .output()
        .unwrap();
    assert!(st.status.success());
    assert!(String::from_utf8_lossy(&st.stdout).contains("STORAGE_MODE: Persistent"));

    // 2. sync both BlueZ + CarPlay vaults
    let sync = Command::new(bin)
        .args([
            "sync",
            "--data-dir",
            data.path().to_str().unwrap(),
            "--explicit-dir",
            "--bluez-dir",
            bt_src.path().to_str().unwrap(),
            "--carplay-dir",
            cp_src.path().to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(sync.status.success());
    let sync_out = String::from_utf8_lossy(&sync.stdout);
    assert!(sync_out.contains("SYNC_OK [bluez]"));
    assert!(sync_out.contains("SYNC_OK [carplay-homekit]"));

    // 3. restore into fresh cold-boot dirs
    let rest = Command::new(bin)
        .args([
            "restore",
            "--data-dir",
            data.path().to_str().unwrap(),
            "--explicit-dir",
            "--bluez-dir",
            bt_dst.path().to_str().unwrap(),
            "--carplay-dir",
            cp_dst.path().to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(rest.status.success());
    assert_eq!(
        fs::read(bt_dst.path().join("AA:BB:CC:DD:EE:FF/settings")).unwrap(),
        b"[General]\nDiscoverable=false\n"
    );
    assert_eq!(
        fs::read(cp_dst.path().join("accessory.key")).unwrap(),
        b"ed25519-key-material"
    );

    // 4. settings reset + show
    let reset = Command::new(bin)
        .args([
            "settings",
            "reset",
            "--data-dir",
            data.path().to_str().unwrap(),
            "--explicit-dir",
        ])
        .output()
        .unwrap();
    assert!(reset.status.success());

    let show = Command::new(bin)
        .args([
            "settings",
            "show",
            "--data-dir",
            data.path().to_str().unwrap(),
            "--explicit-dir",
        ])
        .output()
        .unwrap();
    assert!(show.status.success());
    assert!(String::from_utf8_lossy(&show.stdout).contains("StockMazda"));

    // 5. quiesce
    let q = Command::new(bin)
        .args([
            "quiesce",
            "--data-dir",
            data.path().to_str().unwrap(),
            "--explicit-dir",
            "--bluez-dir",
            bt_src.path().to_str().unwrap(),
            "--carplay-dir",
            cp_src.path().to_str().unwrap(),
            "--budget-ms",
            "250",
        ])
        .output()
        .unwrap();
    assert!(q.status.success());
    assert!(String::from_utf8_lossy(&q.stdout).contains("within_410ms=true"));
}

#[cfg(target_os = "linux")]
#[test]
fn linux_storage_platform_reads_proc_mounts_syncs_and_falls_back_in_memory_without_removable_sd() {
    use greenlight_persist::storage::LinuxStoragePlatform;
    use greenlight_persist::StoragePlatform;

    let mut plat = LinuxStoragePlatform;
    let mounts = plat.read_proc_mounts().expect("read /proc/mounts on Linux");
    assert!(!mounts.is_empty());

    // syncfs on a real temp directory succeeds cleanly on Linux
    let dir = TempDir::new("linux-syncfs");
    plat.sync_filesystem(dir.path()).expect("syncfs on temp dir");

    // Under RemovableOnly, an unverified container overlay/rootfs path MUST fall back to InMemory
    let cfg = PersistConfig {
        discovery: DiscoveryConfig {
            policy: StoragePolicy::RemovableOnly,
            explicit_dir: Some(dir.path().to_path_buf()),
            allow_auto_mount: false,
            ..DiscoveryConfig::default()
        },
        vaults: Vec::new(),
    };
    let mgr = PersistManager::open(cfg, Box::new(LinuxStoragePlatform));
    assert!(
        !mgr.storage_mode().is_persistent(),
        "non-removable Linux rootfs/tmpfs must cleanly fall back to InMemory"
    );
}
