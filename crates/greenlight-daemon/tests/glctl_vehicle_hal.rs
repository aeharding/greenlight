//! Real-Binary Subprocess Integration Tests for `glctl` <-> `VehicleHalIpcServer` (#31 Track 3).

use greenlight_daemon::vehicle_hal_ipc::{
    CapabilitiesSnapshot, VehicleHalIpcServer, VehicleHalRequest, VehicleHalResponse,
    VehicleHalStatus,
};
use greenlight_hal::{AudioEqParam, VehicleSettingKey, VehicleSettingValue};
use greenlight_hal_mazda_gen1::audio::AmplifierProfile;
use greenlight_hal_mazda_gen1::oem_controls::OemBusTxPolicy;
use greenlight_hal_mazda_gen1::mazda_gen1_capabilities_for;
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

static BIN_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let seq = BIN_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "gl-glctl-bin-{tag}-{}-{seq}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[test]
fn glctl_binary_reports_capabilities_and_exits_nonzero_on_disabled_by_policy_and_unsupported() {
    let tmp = TempDir::new("cli");
    let sock_path = tmp.0.join("vehicle-hal.sock");
    let mut server = VehicleHalIpcServer::bind(&sock_path, true).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = Arc::clone(&stop);

    // Background server mirroring default-safe StandardLine / no-HUD / all-TX-off policy.
    let srv_handle = thread::spawn(move || {
        while !stop_bg.load(Ordering::Relaxed) {
            server.poll_and_serve(4, |req| match req {
                VehicleHalRequest::GetCapabilities => {
                    let hal = mazda_gen1_capabilities_for(
                        AmplifierProfile::StandardLine,
                        false,
                        OemBusTxPolicy::default(),
                    );
                    VehicleHalResponse::ok_capabilities(CapabilitiesSnapshot {
                        hal,
                        bose_amp_present: false,
                        bose_eq_verified: Vec::new(),
                        add_hud_present: false,
                        add_hud_verified: false,
                        bcm_settings_verified: Vec::new(),
                        tx_policy: OemBusTxPolicy::default(),
                        reverse_active: false,
                        active_tbt_owner: None,
                        hud_guidance_active: false,
                        hud_brightness_percent: 80,
                        audio_eq_values: BTreeMap::new(),
                        vehicle_setting_values: BTreeMap::new(),
                    })
                }
                VehicleHalRequest::SetAudioEq {
                    param: AudioEqParam::Centerpoint | AudioEqParam::AudioPilot,
                    ..
                } => VehicleHalResponse::rejected(
                    VehicleHalStatus::Unsupported,
                    "requires BoseExternalAmp",
                ),
                VehicleHalRequest::SetAudioEq { .. } => VehicleHalResponse::rejected(
                    VehicleHalStatus::DisabledByPolicy,
                    "VBS_AM 0x0189 TX disabled by default",
                ),
                VehicleHalRequest::SetVehicleSetting {
                    key: VehicleSettingKey::HudHeight,
                    ..
                }
                | VehicleHalRequest::SetHudBrightness { .. } => VehicleHalResponse::rejected(
                    VehicleHalStatus::Unsupported,
                    "ADD HUD hardware not present",
                ),
                VehicleHalRequest::SetVehicleSetting {
                    value: VehicleSettingValue::Bool(_),
                    ..
                } => VehicleHalResponse::rejected(
                    VehicleHalStatus::DisabledByPolicy,
                    "provisional BCM TX disabled by default",
                ),
                _ => VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, "unexpected"),
            });
            thread::sleep(Duration::from_millis(2));
        }
    });

    let glctl = env!("CARGO_BIN_EXE_glctl");
    let sock_str = sock_path.to_str().unwrap();

    // 1. `glctl --sock ... --json capabilities` exits 0 and returns Kodo Rule 05 JSON.
    let out_caps = Command::new(glctl)
        .args(["--sock", sock_str, "--json", "capabilities"])
        .output()
        .expect("run glctl capabilities");
    assert!(out_caps.status.success(), "capabilities must exit 0");
    let parsed: VehicleHalResponse =
        serde_json::from_slice(&out_caps.stdout).expect("valid JSON response");
    assert_eq!(parsed.status, VehicleHalStatus::Ok);
    let snap = parsed.capabilities.expect("capabilities snapshot");
    assert!(snap.bose_eq_verified.is_empty());
    assert!(!snap.add_hud_verified);
    assert!(snap.bcm_settings_verified.is_empty());

    // 2. `glctl eq set bass 3` with default policy -> DISABLED_BY_POLICY + exit code 2!
    let out_bass = Command::new(glctl)
        .args(["--sock", sock_str, "eq", "set", "bass", "3"])
        .output()
        .expect("run glctl eq set bass");
    assert_eq!(out_bass.status.code(), Some(2));
    let bass_stdout = String::from_utf8_lossy(&out_bass.stdout);
    assert!(bass_stdout.contains("DISABLED_BY_POLICY"));
    assert!(!bass_stdout.contains("STATUS: OK"));

    // 3. `glctl eq set centerpoint 1` on StandardLine -> UNSUPPORTED + exit code 2!
    let out_cp = Command::new(glctl)
        .args(["--sock", sock_str, "eq", "set", "centerpoint", "1"])
        .output()
        .expect("run glctl eq set centerpoint");
    assert_eq!(out_cp.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&out_cp.stdout).contains("UNSUPPORTED"));

    // 4. `glctl setting set walk_away_lock true` -> DISABLED_BY_POLICY + exit code 2!
    let out_bcm = Command::new(glctl)
        .args(["--sock", sock_str, "setting", "set", "walk_away_lock", "true"])
        .output()
        .expect("run glctl setting set");
    assert_eq!(out_bcm.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&out_bcm.stdout).contains("DISABLED_BY_POLICY"));

    // 5. `glctl hud brightness 75` without ADD HUD -> UNSUPPORTED + exit code 2!
    let out_hud = Command::new(glctl)
        .args(["--sock", sock_str, "hud", "brightness", "75"])
        .output()
        .expect("run glctl hud brightness");
    assert_eq!(out_hud.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&out_hud.stdout).contains("UNSUPPORTED"));

    stop.store(true, Ordering::Relaxed);
    srv_handle.join().unwrap();
}

#[test]
fn glctl_binary_system_status_and_interlock_blocked_uninstall_over_ipc() {
    use greenlight_daemon::system_lifecycle::{
        InstallMode, SafetyInterlockBlock, SystemLifecycleController, UsbKeyVerifier,
    };
    use std::sync::Mutex;

    let tmp = TempDir::new("syslife");
    let sock_path = tmp.0.join("vehicle-hal.sock");
    let mut server = VehicleHalIpcServer::bind(&sock_path, true).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_bg = Arc::clone(&stop);

    let ctrl = Arc::new(Mutex::new(SystemLifecycleController::new(
        InstallMode::DirectIbc,
        false,
        tmp.0.join("missing-backup.bin"),
        None,
        UsbKeyVerifier::production_default(),
    )));
    let ctrl_bg = Arc::clone(&ctrl);

    let srv_handle = thread::spawn(move || {
        while !stop_bg.load(Ordering::Relaxed) {
            server.poll_and_serve(4, |req| {
                let mut lc = ctrl_bg.lock().unwrap();
                match req {
                    VehicleHalRequest::GetSystemLifecycle => {
                        VehicleHalResponse::ok_system_lifecycle("lifecycle", lc.snapshot(1_000))
                    }
                    VehicleHalRequest::UninstallGreenlight => {
                        match lc.begin_transition(
                            greenlight_daemon::system_lifecycle::SystemTransitionKind::Uninstall,
                            1_000,
                        ) {
                            Ok(()) => {
                                VehicleHalResponse::ok_system_lifecycle("started", lc.snapshot(1_000))
                            }
                            Err(reason) => VehicleHalResponse::blocked_system_lifecycle(
                                reason.user_message(),
                                lc.snapshot(1_000),
                            ),
                        }
                    }
                    _ => VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, "unexpected"),
                }
            });
            thread::sleep(Duration::from_millis(2));
        }
    });

    let glctl = env!("CARGO_BIN_EXE_glctl");
    let sock_str = sock_path.to_str().unwrap();

    // 1. `glctl system status --json` exits 0 and exposes InstallMode::DirectIbc + TelemetryUnavailable.
    let out_status = Command::new(glctl)
        .args(["--sock", sock_str, "--json", "system", "status"])
        .output()
        .expect("run glctl system status");
    assert!(out_status.status.success());
    let resp: VehicleHalResponse = serde_json::from_slice(&out_status.stdout).unwrap();
    assert_eq!(resp.status, VehicleHalStatus::Ok);
    let snap = resp.system_lifecycle.expect("system_lifecycle snapshot");
    assert_eq!(snap.install_mode, InstallMode::DirectIbc);
    assert_eq!(
        snap.uninstall_block,
        Some(SafetyInterlockBlock::TelemetryUnavailable)
    );

    // 2. `glctl system uninstall` fails closed with BLOCKED_BY_INTERLOCK + exit code 2!
    let out_uninst = Command::new(glctl)
        .args(["--sock", sock_str, "system", "uninstall"])
        .output()
        .expect("run glctl system uninstall");
    assert_eq!(out_uninst.status.code(), Some(2));
    let stdout_text = String::from_utf8_lossy(&out_uninst.stdout);
    assert!(stdout_text.contains("BLOCKED_BY_INTERLOCK"));
    assert!(!stdout_text.contains("STATUS: OK"));

    stop.store(true, Ordering::Relaxed);
    srv_handle.join().unwrap();
}
