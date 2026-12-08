//! Greenlight OS v1.0 Daily-Driver Ship-Gate End-to-End Acceptance Suite (Issue #30)
//!
//! Deterministically proves the complete offline (no-`eth0`) daily-driver acceptance contract
//! across the real production workspace crates:
//! - **Gate 1:** Packed 4-partition `CMUBOOT` SD chainloader (`greenlight-boot`) settles cleanly
//!   across 3 consecutive cold boots (`cmu-boot.state`: `unsettled` -> `settled`), defers to
//!   stock on early-boot FMVSS 111 Reverse without burning attempts, and supports `hold-back`
//!   stock escape (`#25`, `#29`).
//! - **Gate 2:** Direct `GPIO43` (`DI_VIP_SHIFTR`, verified active-HIGH `active_low=0`) +
//!   Renesas VIP SPI dual-source Reverse preemption across (a) mid-CarPlay, (b) dark Night Auto
//!   Screen-Off (`0 ms` wake + backlight `>= REVERSE_MIN_BRIGHTNESS` + black default texture), and (c) ACC-OFF
//!   powerdown race (`#1`, `#2`, `#9`, `#19`, `#30`).
//! - **Gate 3:** Full 2-ignition offline daily-driver journey with zero `eth0` / zero SSH:
//!   native iPhone pairing & BlueZ/CarPlay vaults (`greenlight-persist`), native USB audio with
//!   live `ExternalAudioRms` & leak-free `yield_to_projection` (`greenlight-media`), Night
//!   `VIP 0x00e0` Auto Screen-Off -> LED `0` -> `<30 ms` wake-blip swallowed (`#1`), ACC-OFF
//!   `GL_DATA` quiesce completing `<= 250 ms` (inside Mazda's `410 ms` pin-1K window, `#27`),
//!   and next-ignition persistence + warm-reconnect state verification (`#14`, `#26`, `#28`).
//! - **Gate 4:** Zero-brick & Pull-SD-to-Stock static safety invariants (`--strict`).

use greenlight_boot::manifest::{EscapeHatch, KexecMode, SafetyPolicy};
use greenlight_boot::pack::{pack_boot_dir, PackOptions};
use greenlight_boot::platform::MockPlatform;
use greenlight_boot::state::{load_state, settle_boot, BootStatus};
use greenlight_boot::verify::{ARM_ZIMAGE_MAGIC_LE, ARM_ZIMAGE_MAGIC_OFFSET, ELF_MAGIC, FDT_MAGIC};
use greenlight_boot::{execute_boot, BootOutcome, FallthroughReason};
use greenlight_compositor::{ActiveSurface, CompositorState};
use greenlight_hal::{
    AutoScreenOffTimeout, CameraEvent, CarCommand, CarEvent, CarHal, CarKey, CommanderMappingMode,
    InputEvent, PowerCommand, ProjectionKind, ResourceOwner, ReverseSource, TunerBand,
};
use greenlight_hal_mazda_gen1::backlight::{
    BacklightConfig, DEFAULT_NIGHT_BRIGHTNESS, WakeOutcome, WakeTrigger, REVERSE_MIN_BRIGHTNESS,
};
use greenlight_hal_mazda_gen1::hardkeys::{
    parse_sysfs_gpio_level, HardKeyAction, HardKeyContext, SmartHardKeyDecoder,
};
use greenlight_hal_mazda_gen1::MazdaGen1Hal;
use greenlight_kodo::state::{KodoEngine, KodoInput, Screen};
use greenlight_media::{
    AudioFormat, MockAudioSink, PcmSource, PcmSourceFactory, PlaybackController, PlaybackState,
    PumpOutcome, RmsConfig, StaticPcmSource, TrackMetadata,
};
use greenlight_persist::{
    classify_device, AutoScreenOff, DeviceSafety, DiscoveryConfig, FavoritesAction, HomeButtonMode,
    LoadStatus, MockStoragePlatform, PairedController, PersistConfig, PersistManager, QuiesceState,
    StoragePolicy, SysBlockInfo, VaultBinding, VaultKind, VaultRestoreOutcome, WriteOutcome,
    ACC_OFF_USB_POWER_CUT_WINDOW, DEFAULT_ACC_OFF_QUIESCE_BUDGET,
};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

static GATE_TMP_SEQ: AtomicU64 = AtomicU64::new(1);

struct GateTempDir {
    path: PathBuf,
}

impl GateTempDir {
    fn new(label: &str) -> Self {
        let id = GATE_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "greenlight_v1_gate_{label}_{}_{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create v1 gate temp dir");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for GateTempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn write_synthetic_boot_artifacts(src: &Path) -> (PathBuf, PathBuf, PathBuf, PathBuf) {
    let kexec = src.join("oc_kexec_jump.ko");
    let kernel = src.join("zImage");
    let dtb = src.join("imx6q-mazda-cmu.dtb");
    let initramfs = src.join("initramfs.cpio.xz");

    let mut elf = Vec::from(ELF_MAGIC);
    elf.extend_from_slice(&[1, 1, 1, 0]);
    elf.extend_from_slice(&[0x55; 512]);
    fs::write(&kexec, &elf).unwrap();

    let mut zimg = vec![0u8; ARM_ZIMAGE_MAGIC_OFFSET];
    zimg.extend_from_slice(&ARM_ZIMAGE_MAGIC_LE);
    // Satisfy `MIN_STAGED_PAYLOAD_BYTES` (4096 B) for real DDR3 handoff validation
    zimg.extend_from_slice(&[0xAA; 8192]);
    fs::write(&kernel, &zimg).unwrap();

    let mut fdt = Vec::from(FDT_MAGIC);
    fdt.extend_from_slice(&[0x33; 256]);
    fs::write(&dtb, &fdt).unwrap();

    fs::write(&initramfs, [0xFD, 0x37, 0x7A, 0x58, 0x5A, 0x00, 0x11, 0x22]).unwrap();
    (kexec, kernel, dtb, initramfs)
}

// ── Gate 1: Offline SD 3-Boot Settle, Early Reverse Defer & Stock Escape ─────

#[test]
fn gate_1_three_consecutive_offline_sd_boots_settle_and_early_reverse_defers_to_stock() {
    let tmp = GateTempDir::new("sd_boot_settle");
    let artifacts = tmp.path().join("artifacts");
    let boot_dir = tmp.path().join("cmuboot");
    fs::create_dir_all(&artifacts).unwrap();
    fs::create_dir_all(&boot_dir).unwrap();

    let (kexec_src, kernel_src, dtb_src, initramfs_src) = write_synthetic_boot_artifacts(&artifacts);

    let packed = pack_boot_dir(&PackOptions {
        out_dir: boot_dir.clone(),
        name: "Greenlight OS v1.0".into(),
        board: "mazda-gen1-cmu".into(),
        cmdline: Some("console=ttymxc0,115200 greenlight.offline=1".into()),
        kexec_mode: Some(KexecMode::Staged),
        safety: SafetyPolicy {
            max_unsettled_boots: 3,
            defer_on_reverse: true,
            escape_hatch: EscapeHatch::HoldBack,
        },
        kexec_module_src: kexec_src,
        kernel_src,
        dtb_src,
        initramfs_src,
        boot_subdir: "boot".into(),
        in_place: false,
    })
    .expect("pack CMUBOOT directory");
    assert_eq!(packed.state.status, BootStatus::Settled);
    assert_eq!(packed.state.remaining_attempts, 3);

    // 1a. Early-boot FMVSS 111 Reverse MUST defer cleanly to stock WITHOUT burning an attempt!
    let mut rev_platform = MockPlatform {
        reverse_result: Ok(true),
        ..MockPlatform::default()
    };
    let rev_outcome = execute_boot(&boot_dir, &packed.manifest_path, "", &mut rev_platform);
    assert!(matches!(
        rev_outcome,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::ReverseEngaged
        }
    ));
    let state_after_rev = load_state(&boot_dir).unwrap().unwrap();
    assert_eq!(
        state_after_rev.remaining_attempts, 3,
        "early-boot Reverse defer must NOT burn anti-bootloop attempts"
    );

    // 1b. Hold-Back escape hatch (Reboot-to-Stock recovery) defers cleanly without kexec!
    let mut escape_platform = MockPlatform {
        escape_result: Ok(true),
        ..MockPlatform::default()
    };
    let esc_outcome = execute_boot(&boot_dir, &packed.manifest_path, "", &mut escape_platform);
    assert!(matches!(
        esc_outcome,
        BootOutcome::FallthroughToStock {
            reason: FallthroughReason::EscapeHatchTriggered(EscapeHatch::HoldBack)
        }
    ));

    // 1c. 3 consecutive healthy offline cold boots: each decrements to unsettled (2/3) before
    //     kexec, then `settle_boot` resets `cmu-boot.state` back to `settled` (3/3)!
    for boot_num in 1..=3u64 {
        let mut platform = MockPlatform::default();
        let out = execute_boot(&boot_dir, &packed.manifest_path, "", &mut platform);
        assert!(
            matches!(out, BootOutcome::Chainloaded { .. }),
            "boot #{boot_num} must stage & kexec cleanly, got {out:?}"
        );

        let mid = load_state(&boot_dir).unwrap().unwrap();
        assert_eq!(mid.status, BootStatus::Unsettled);
        assert_eq!(mid.remaining_attempts, 2);
        assert_eq!(mid.boot_count, boot_num);

        let settled =
            settle_boot(&boot_dir, &packed.manifest).expect("healthy greenlight-boot settle");
        assert_eq!(settled.status, BootStatus::Settled);
        assert_eq!(settled.remaining_attempts, 3);
        assert_eq!(settled.boot_count, boot_num);
    }
}

// ── Gate 2: GPIO43 Active-HIGH Polarity & Dual-Source FMVSS 111 Preemption ───

#[test]
fn gate_2_gpio43_active_high_polarity_and_dual_source_fmvss111_reverse_preemption() {
    // 2a. Verify GPIO43 raw sysfs parser (verified active-HIGH with active_low=0; fail-closed on garbage)
    assert!(parse_sysfs_gpio_level(b"1\n").unwrap());
    assert!(!parse_sysfs_gpio_level(b"0\n").unwrap());
    assert!(parse_sysfs_gpio_level(b"").is_err());
    assert!(parse_sysfs_gpio_level(b"X\n").is_err());

    // 2b. Mid-CarPlay dual-source GPIO43 + VIP preemption & held-key release
    let mut decoder = SmartHardKeyDecoder::new();
    decoder.set_mapping_mode(CommanderMappingMode::StockMazda);
    decoder.set_context(HardKeyContext {
        in_carplay: true,
        carplay_connected: true,
        main_audio_owner: ResourceOwner::CarPlay,
        turn_by_turn_owner: ResourceOwner::CarPlay,
        phone_call_active: false,
        siri_active: false,
    });

    // User holds CommanderRight inside CarPlay
    let hold_actions = decoder.on_input(
        &InputEvent::Button {
            key: CarKey::CommanderRight,
            pressed: true,
        },
        1_000,
    );
    assert_eq!(
        hold_actions,
        vec![HardKeyAction::CommanderKey {
            key: CarKey::CommanderRight,
            pressed: true
        }]
    );

    // Direct GPIO43 asserts Reverse -> MUST emit ReversePreempt(Gpio) AND release held key!
    let gpio_actions = decoder.on_reverse_gpio_actions(true);
    assert!(gpio_actions.contains(&HardKeyAction::ReversePreempt {
        engaged: true,
        source: ReverseSource::Gpio,
    }));
    assert!(gpio_actions.contains(&HardKeyAction::CommanderKey {
        key: CarKey::CommanderRight,
        pressed: false,
    }));
    assert!(decoder.is_reverse_active());

    // Stale VIP bus `false` MUST NOT cancel active GPIO43 Reverse!
    assert!(decoder.on_reverse_bus(false).is_none());
    assert!(decoder.is_reverse_active());

    // 2c. Dark Night Auto Screen-Off (LED=0, scrim=255) -> 0 ms Reverse wake with backlight >= min
    let mut hal = MazdaGen1Hal::new();
    hal.backlight
        .set_config(
            BacklightConfig {
                auto_screen_off: AutoScreenOffTimeout::Sec15,
                wake_for_nav: true,
                ..BacklightConfig::default()
            },
            0,
        )
        .unwrap();
    // VIP 0x00e0 day_flag == 0 => Night Mode
    hal.backlight.on_vip_can_day_mode(0, 10_000).unwrap();
    // Advance past 15 s inactivity + 2-stage ramp -> dark screen (LED 0, scrim 255)
    for step in 0..40 {
        hal.backlight.tick(10_000 + step * 1_000).unwrap();
    }
    assert!(hal.backlight.state().screen_off);
    assert_eq!(hal.backlight.state().hardware_level, 0);

    // Engage Reverse from completely dark screen -> 0 ms wake & backlight >= REVERSE_MIN_BRIGHTNESS!
    let mut kodo = KodoEngine::new_live();
    let mut comp = CompositorState::new();
    comp.set_projection_connected(ProjectionKind::CarPlay, true);
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );

    hal.backlight.set_reverse_engaged(true, 55_000).unwrap();
    comp.on_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
        engaged: true,
        source: ReverseSource::Gpio,
    }));
    kodo.handle_input(KodoInput::ReverseChanged { engaged: true }, 55.0);
    kodo.step(1.0 / 60.0, 55.016);
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::BackupCamera,
        "FMVSS 111: CompositorState must preempt CarPlay -> BackupCamera immediately on GPIO43 Reverse"
    );
    assert!(!hal.backlight.state().screen_off);
    assert!(
        hal.backlight.state().hardware_level >= REVERSE_MIN_BRIGHTNESS,
        "FMVSS 111 requires backlight >= {REVERSE_MIN_BRIGHTNESS}, got {}",
        hal.backlight.state().hardware_level
    );
    assert_eq!(kodo.frame().screen, Screen::Reverse);

    // Attempt to send powerdown while hardware Reverse is active -> MUST be inhibited!
    hal.hardkeys.on_reverse_gpio(true);
    assert!(hal.is_reverse_active());
    let pd_res = hal.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady));
    assert!(
        pd_res.is_err(),
        "FMVSS 111 must inhibit powerdown while Reverse is engaged"
    );

    // Disengage Reverse -> restores CarPlay cleanly and allows powerdown afterward
    hal.hardkeys.on_reverse_gpio(false);
    hal.backlight.set_reverse_engaged(false, 60_000).unwrap();
    comp.on_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
        engaged: false,
        source: ReverseSource::Gpio,
    }));
    kodo.handle_input(KodoInput::ReverseChanged { engaged: false }, 60.0);
    kodo.step(1.0 / 60.0, 60.016);
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
    assert_ne!(kodo.frame().screen, Screen::Reverse);
    assert!(
        hal.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
            .is_ok()
    );
}

// ── Gate 3: Full 2-Ignition Offline Daily-Driver Journey & <= 250 ms Quiesce ─

struct GateSineFactory;

impl PcmSourceFactory for GateSineFactory {
    fn open(&self, _track: &TrackMetadata) -> io::Result<Box<dyn PcmSource>> {
        Ok(Box::new(StaticPcmSource::sine(48_000, 10_000, 440.0, 0.7)))
    }
}

#[test]
fn gate_3_two_ignition_offline_daily_driver_journey_with_persist_quiesce_under_250ms() {
    let tmp = GateTempDir::new("two_ignition_drive");
    let gl_data = tmp.path().join("gl_data");
    let bt_runtime = tmp.path().join("runtime_bt");
    let cp_runtime = tmp.path().join("runtime_cp");
    fs::create_dir_all(&gl_data).unwrap();
    fs::create_dir_all(&bt_runtime).unwrap();
    fs::create_dir_all(&cp_runtime).unwrap();

    // Zero-Brick check: Mazda Gen-1 internal eMMC (`usdhc3` @ `2198000.mmc` -> `mmcblk2`) MUST
    // be classified as ForbiddenInternalFlash and NEVER used for persistence!
    let emmc_sys = SysBlockInfo {
        removable: Some(false),
        sysfs_target: Some("/devices/soc0/soc/2100000.bus/2198000.mmc/mmc_host/mmc2".into()),
        device_type: Some("MMC".into()),
    };
    assert!(
        matches!(
            classify_device("/dev/mmcblk2p1", "ext4", &emmc_sys),
            DeviceSafety::ForbiddenInternalFlash(_)
        ),
        "internal eMMC (2198000.mmc) must be strictly rejected by zero-brick policy"
    );

    // Mazda Gen-1 removable SD card sits behind the switched-ACC USB mass-storage reader (`/dev/sda4`).
    let make_sd_platform = |mount_point: &Path| -> (PersistConfig, Box<MockStoragePlatform>) {
        let mut platform = MockStoragePlatform {
            proc_mounts: format!(
                "/dev/sda4 {} ext4 rw,noatime 0 0\n",
                mount_point.display()
            ),
            ..MockStoragePlatform::default()
        };
        platform.sys_blocks.insert(
            "sda".into(),
            SysBlockInfo {
                removable: Some(true),
                sysfs_target: Some(
                    "/devices/soc0/soc/2100000.bus/2184000.usb/ci_hdrc.0/usb1/1-1/1-1:1.0/host0/target0:0:0/0:0:0:0/block/sda"
                        .into(),
                ),
                device_type: None,
            },
        );
        let cfg = PersistConfig {
            discovery: DiscoveryConfig {
                policy: StoragePolicy::RemovableOnly,
                candidate_mounts: vec![mount_point.to_path_buf()],
                allow_auto_mount: false,
                ..DiscoveryConfig::default()
            },
            vaults: vec![
                VaultBinding::bluez(&bt_runtime),
                VaultBinding::carplay_homekit(&cp_runtime),
            ],
        };
        (cfg, Box::new(platform))
    };

    // ── IGNITION 1: Cold boot (no eth0, no SSH), pair iPhone, drive, night dim, ACC-OFF ──
    {
        let (cfg, platform) = make_sd_platform(&gl_data);
        let mut persist = PersistManager::open(cfg, platform);
        assert_eq!(persist.settings_load_status(), &LoadStatus::FreshDefaults);

        // 1. User configures FM preset, Night Auto Screen-Off & Commander StockMazda ergonomics
        let w = persist
            .update_settings(|s| {
                s.tuner
                    .set_preset(0, TunerBand::Fm, 89_900, Some("WORT 89.9".into()));
                s.display.auto_screen_off = AutoScreenOff::Sec30;
                s.display.night_trim_offset = -150;
                s.commander.home_button_mode = HomeButtonMode::StockMazda;
                s.commander.favorites_action = FavoritesAction::ToggleCarPlayHome;
            })
            .expect("persist user settings");
        assert_eq!(w, WriteOutcome::Persisted { generation: 1 });

        // 2. First-time iPhone BT/CarPlay pairing via native UI -> 0600 CRC32 + BlueZ/CarPlay vaults
        fs::create_dir_all(bt_runtime.join("AA:BB:CC:DD:EE:FF")).unwrap();
        fs::write(
            bt_runtime.join("AA:BB:CC:DD:EE:FF/info"),
            b"[General]\nName=Demo iPhone\nTrusted=true\n",
        )
        .unwrap();
        fs::write(cp_runtime.join("hap_pairings.bin"), b"HOMEKIT_KEY_BLOB_V1").unwrap();

        let ltpk_hex = "a1".repeat(32);
        persist
            .update_carplay_pairings(|reg| {
                reg.upsert_controller(PairedController {
                    controller_id: "IPHONE17-UUID-001".into(),
                    ltpk_hex: ltpk_hex.clone(),
                    device_name: Some("Demo iPhone".into()),
                    bt_mac: Some("11:22:33:44:55:66".into()),
                    is_admin: true,
                    paired_epoch_s: 1_765_000_000,
                    last_seen_epoch_s: 1_765_000_120,
                })
            })
            .expect("persist 0600 CarPlay pairings");

        // 3. Native USB Media live Silk-Wave RMS -> Kodo ExternalAudioRms -> clean CarPlay yield (#20)
        let mut media = PlaybackController::new(
            MockAudioSink::default(),
            GateSineFactory,
            RmsConfig::default(),
        );
        media.load_tracks(vec![TrackMetadata {
            path: PathBuf::from("/mnt/usb/01_awake.wav"),
            file_name: "01_awake.wav".into(),
            format: AudioFormat::Wav,
            title: "Awake".into(),
            artist: "Tycho".into(),
            album: "Awake".into(),
            track_number: Some(1),
            year: Some(2014),
            sample_rate_hz: 48_000,
            channels: 2,
            bits_per_sample: 16,
            bitrate_kbps: Some(1536),
            duration_ms: 10_000,
            format_badge: "16-BIT · WAV".into(),
        }]);
        media.play().unwrap();
        let pumped = media.pump_chunk().unwrap();
        let rms = match pumped {
            PumpOutcome::Rendered { rms_level, .. } => rms_level,
            other => panic!("expected Rendered PCM, got {other:?}"),
        };
        assert!(rms > 0.1 && rms <= 1.0);

        let mut kodo = KodoEngine::new_live();
        kodo.handle_input(KodoInput::ExternalAudioRms(Some(rms)), 1.0);
        kodo.step(1.0 / 60.0, 1.016);
        assert!(kodo.frame().audio_rms > 0.0);

        // CarPlay takes foreground -> USB media yields cleanly without killing CarPlay focus!
        media.drain_hal_commands();
        media.yield_to_projection();
        assert_eq!(media.state(), PlaybackState::Paused);
        assert!(media.drain_hal_commands().is_empty());

        // 4. Night drive (VIP 0x00e0) -> Auto Screen-Off LED 0 -> <30 ms first-blip-swallowed wake (#1)
        let mut hal = MazdaGen1Hal::new();
        hal.backlight
            .set_config(
                BacklightConfig {
                    auto_screen_off: AutoScreenOffTimeout::Sec30,
                    ..BacklightConfig::default()
                },
                0,
            )
            .unwrap();
        hal.backlight.on_vip_can_day_mode(0, 1_000).unwrap();
        for s in 0..45 {
            hal.backlight.tick(1_000 + s * 1_000).unwrap();
        }
        assert!(hal.backlight.state().screen_off);
        assert_eq!(hal.backlight.state().hardware_level, 0);

        let wake = hal
            .backlight
            .trigger_wake(WakeTrigger::Commander, 50_000)
            .unwrap();
        assert_eq!(
            wake,
            WakeOutcome::ConsumedForWake,
            "first wake blip must wake screen and be swallowed (#1)"
        );
        hal.backlight.tick(50_030).unwrap();
        assert!(!hal.backlight.state().screen_off);
        assert_eq!(hal.backlight.state().hardware_level, DEFAULT_NIGHT_BRIGHTNESS);

        // 5. ACC-OFF: GL_DATA quiesce MUST complete <= 250 ms (inside Mazda 410 ms pin-1K window!)
        let t0 = Instant::now();
        let q = persist.quiesce_for_power_loss(DEFAULT_ACC_OFF_QUIESCE_BUDGET);
        let wall = t0.elapsed();
        assert!(q.within_power_cut_window);
        assert!(
            q.elapsed <= ACC_OFF_USB_POWER_CUT_WINDOW && wall <= Duration::from_millis(250),
            "ACC-OFF quiesce exceeded 250 ms v1.0 ship gate: report={:?} wall={:?}",
            q.elapsed,
            wall
        );
        assert!(q.filesystem_synced);
        assert!(q.remounted_read_only);
        assert_eq!(persist.quiesce_state(), QuiesceState::ReadOnlyQuiesced);
        assert_eq!(q.synced_vaults.len(), 2);
    }

    // Wipe transient RAM runtime dirs to simulate real cold power-cut to 0.001 A deep sleep!
    fs::remove_dir_all(&bt_runtime).unwrap();
    fs::remove_dir_all(&cp_runtime).unwrap();
    fs::create_dir_all(&bt_runtime).unwrap();
    fs::create_dir_all(&cp_runtime).unwrap();

    // ── IGNITION 2: Next-ignition cold boot -> all settings, pairings & vaults restored! ──
    {
        let (cfg, platform) = make_sd_platform(&gl_data);
        let persist = PersistManager::open(cfg, platform);

        assert!(matches!(
            persist.settings_load_status(),
            LoadStatus::LoadedPrimary { generation: 1 }
        ));
        assert_eq!(
            persist.settings().tuner.preset(0).unwrap().freq_khz,
            89_900
        );
        assert_eq!(
            persist.settings().display.auto_screen_off,
            AutoScreenOff::Sec30
        );
        assert_eq!(persist.settings().display.night_trim_offset, -150);
        assert_eq!(
            persist.settings().commander.home_button_mode,
            HomeButtonMode::StockMazda
        );
        assert_eq!(persist.carplay_pairings().controllers.len(), 1);
        assert_eq!(
            persist.carplay_pairings().controllers[0]
                .device_name
                .as_deref(),
            Some("Demo iPhone")
        );

        let restored = persist.restore_all_vaults().expect("restore key vaults");
        assert_eq!(restored.len(), 2);
        assert!(restored.iter().any(|r| matches!(
            r,
            VaultRestoreOutcome::Restored {
                vault: VaultKind::Bluez,
                ..
            }
        )));
        assert!(restored.iter().any(|r| matches!(
            r,
            VaultRestoreOutcome::Restored {
                vault: VaultKind::CarPlayHomeKit,
                ..
            }
        )));
        assert!(bt_runtime.join("AA:BB:CC:DD:EE:FF/info").is_file());
        assert_eq!(
            fs::read(cp_runtime.join("hap_pairings.bin")).unwrap(),
            b"HOMEKIT_KEY_BLOB_V1"
        );
    }
}

// ── Gate 4: Zero-Brick & Pull-SD-to-Stock Static Safety Gate ─────────────────

#[test]
fn gate_4_zero_brick_static_safety_gate_passes_strict() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir
        .parent()
        .and_then(Path::parent)
        .expect("workspace root");
    let script = repo_root.join("scripts/check-safety-invariants.sh");

    let output = Command::new("bash")
        .arg(&script)
        .arg("--strict")
        .current_dir(repo_root)
        .output()
        .expect("run check-safety-invariants.sh");

    assert!(
        output.status.success(),
        "safety gate failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
}
