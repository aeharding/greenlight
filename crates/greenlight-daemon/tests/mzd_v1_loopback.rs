// SPDX-License-Identifier: GPL-3.0-or-later
//! Fast (`< 5 s`) Fork A / B / C loopback integration suite for `greenlightd` against `mzd-kit` v1
//! (`mzd-protocol 0.4.2` + `mzd-vm`) and `cprxd` `IPC_V1`:
//!
//! 1. `fork_abc_in_process_loopback`: always runs (macOS, Linux, isolated CI/Docker) against an
//!    in-process mock `mzdd` (`/run/mzd/*`) + mock `cprxd` (`/run/cprxd/{control,hid}.sock`).
//! 2. `fork_c_live_mzd_vm_loopback`: spawns `mzd-vm` (via `$MZD_VM_BIN` or sibling
//!    `../../../mzd-kit/target/{debug,release}/mzd-vm`, zero `mzdd-sim` dependency!) and verifies
//!    live `CmdGuestReady(GUEST_CAP_REVERSE_RENDER)`, `mzd-vm`-owned `healthy`, `EvtVolumeUi`
//!    with `user_initiated == true` (and zero volume knob echo on `input.sock`), `CmdSetNightTrimStep`,
//!    `CmdSetRadioCoex`, and Reverse engage/disengage cleanly in `< 1 s`.
//! 3. `mzd_vm_live_greenlightd_renders_kodo_via_mzd_display`: runs `greenlightd --cmu --exit-on-shutdown`
//!    inside `mzd-vm` and verifies live Kodo GL rendering through `mzd-display::GlDisplay` +
//!    valid `800x480` PNG screenshot.
//! 4. `mzd_vm_live_greenlightd_reverse_camera_shm_and_acc_off_on_wake`: verifies `greenlightd`
//!    opts into `GUEST_CAP_REVERSE_RENDER = 1` under `mzd-vm` (`SimShm`), renders live Kodo
//!    Reverse from `mzd-vm`'s simulated `720x480` RGB565 `/run/mzd/camera.shm` (zero L1 DRM
//!    failover, real non-failover `source=guest(` PNG + colorful camera pixels), handles
//!    `CameraSignalState::NoSignal` cleanly without stale frames, and wakes immediately on
//!    ACC Off -> On (`SCREEN_OFF` & `scrim_alpha` cleared, bright Kodo Home restored) with zero touch.

//! 5. `mzd_vm_live_greenlightd_usb_os_bundle_modal_insert_motion_reverse_and_remove`: verifies
//!    `greenlightd` opts into `GUEST_CAP_BOOT_UI = 1` under `mzd-vm`, renders the native Kodo USB
//!    OS modal with zero L1 DRM failover on `SimInject::UsbBundle(present=true)`, hides cleanly on
//!    moving vehicle (`speed > 0`) and Reverse, auto-dismisses on `usb_bundle remove`, and dispatches
//!    Commander `Try` cleanly without leaking any child process.

use greenlight_carplay::{
    ButtonRouterConfig, ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityMessage,
    ContinuityUnixConn, Entity, format_nmea_sentence,
};
use greenlight_compositor::projection_shm::{
    PROJECTION_H, PROJECTION_HEADER_BYTES, PROJECTION_MAGIC, PROJECTION_SHM_TOTAL_BYTES,
    PROJECTION_W, ProjectionHeader,
};
use greenlight_daemon::carplay_hid::CarPlayHidSender;
use greenlight_daemon::mzd_adapter::{
    MzdGuestClient, mzd_hello_to_kodo_vehicle_state, mzd_vol_to_kodo, mzd_volume_ui_to_kodo_input,
};
use greenlight_daemon::subsystems::GuestSubsystems;
use greenlight_daemon::subsystems::unix_ipc::ContinuityIpcBridge;
use greenlight_kodo::state::{
    AudioStream as KodoAudioStream, KodoEngine, KodoVehicleState, VolHudPhase,
};
use mzd_protocol::{
    AckStatus, AudioEqDescriptor, AudioEqParam, AudioStream as MzdAudioStream, CAM_SHM_FILE,
    CameraSignalState, CapabilitySupport, CarKey, DISPLAY_SHM_FILE, DisplayShmHost,
    GUEST_CAP_BOOT_UI, GUEST_CAP_REVERSE_RENDER, GnssFixObservation, GnssFixQuality,
    GuestStorageBacking, GuestStorageInfo, HAL_SOCK_FILE, HEALTHY_FILE, HalAck, HalCommand,
    HalEvent, HalFrame, HalHello, HalServer, INPUT_SOCK_FILE, IgnitionState, InputPhase,
    InputServer, MzdFlags, MzdInputEvent, ReverseSource, RotaryId, SAFETY_VALID_TPMS,
    STATE_SHM_FILE, SafetyAdasEvent, SimInject, StateShmWriter, StateSnapshot, TimeObservation,
    TimeSource, UsbBundleInfo, VehicleGear, VehicleRegion, VehicleSettingDescriptor,
    VehicleSettingKey, VehicleSettingValue, VehicleWarningsEvent, VideoStandard, VolumeEventOrigin,
    VolumeUiEvent, WARN_OIL_PRESSURE, WARN_SRC_0143, WARN_SRC_0157, WARN_TPMS,
};
use std::fs;
use std::io::{Read, Seek, SeekFrom, Write};
use std::os::unix::net::{UnixDatagram, UnixListener};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

static SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard(PathBuf);

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        let seq = SEQ.fetch_add(1, Ordering::Relaxed);
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos()
            % 1_000_000;
        let dir =
            std::env::temp_dir().join(format!("gl-v1-{tag}-{}-{seq}-{ns}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

struct ChildGuard {
    child: Child,
    pgid: libc::pid_t,
}

impl ChildGuard {
    /// Spawns `cmd` as leader of its own process group (`setpgid(0, 0)`) so `Drop` can tear down
    /// the entire process tree (`mzd-vm` plus any guest grandchild such as `greenlightd --cmu`),
    /// preventing orphaned background daemons and inherited-pipe deadlocks across parallel tests.
    fn spawn_in_process_group(cmd: &mut Command) -> std::io::Result<Self> {
        cmd.process_group(0);
        let child = cmd.spawn()?;
        let pgid = child.id() as libc::pid_t;
        Ok(Self { child, pgid })
    }
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        if self.pgid > 0 {
            // SAFETY: `self.pgid` is the dedicated process-group leader created via
            // `CommandExt::process_group(0)` and has not been reaped yet, so its PGID cannot
            // have been recycled. `SIGKILL` to `-pgid` atomically terminates both `mzd-vm` and
            // any guest grandchild.
            unsafe {
                libc::kill(-self.pgid, libc::SIGKILL);
            }
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
        if self.pgid > 0 {
            // Wait briefly for kernel exit/FD teardown of any killed grandchild in the group.
            let deadline = Instant::now() + Duration::from_millis(200);
            while Instant::now() < deadline {
                // SAFETY: signal 0 only probes process-group existence without delivering a signal.
                if unsafe { libc::kill(-self.pgid, 0) } != 0 {
                    break;
                }
                thread::sleep(Duration::from_millis(5));
            }
        }
    }
}

#[test]
fn fork_abc_in_process_loopback() {
    let tmp = TempDirGuard::new("abc");
    let mzd_dir = tmp.path().join("mzd");
    let cprxd_dir = tmp.path().join("cprxd");
    fs::create_dir_all(&mzd_dir).unwrap();
    fs::create_dir_all(&cprxd_dir).unwrap();

    // 1. Mock Layer-1 `mzdd` endpoints under `mzd_dir`
    let init_snap = StateSnapshot {
        flags: MzdFlags::HAL_READY,
        backlight_pct: 60,
        volume: 18,
        max_volume: 63,
        ..Default::default()
    };
    let mut shm_w = StateShmWriter::create(&mzd_dir.join(STATE_SHM_FILE), &init_snap).unwrap();
    let mut inp_srv = InputServer::bind(&mzd_dir.join(INPUT_SOCK_FILE)).unwrap();
    let hal_srv = HalServer::bind(&mzd_dir.join(HAL_SOCK_FILE)).unwrap();

    // 2. Mock quarantined `cprxd` endpoints under `cprxd_dir`
    let ctl_sock = cprxd_dir.join("control.sock");
    let hid_sock = cprxd_dir.join("hid.sock");
    let ctl_listener = UnixListener::bind(&ctl_sock).unwrap();
    ctl_listener.set_nonblocking(true).unwrap();
    let hid_rx = UnixDatagram::bind(&hid_sock).unwrap();
    hid_rx
        .set_read_timeout(Some(Duration::from_millis(250)))
        .unwrap();

    let mzd_dir_srv = mzd_dir.clone();
    let mzd_thread = thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut hal_conn = None;
        let mut cmds = Vec::new();
        while Instant::now() < deadline {
            let _ = inp_srv.accept_ready();
            if hal_conn.is_none()
                && let Ok(Some(c)) = hal_srv.accept_nonblocking()
            {
                let hello = HalHello {
                    board_id: "mazda-gen1-loopback".into(),
                    display: [800, 480],
                    has_backup_camera: true,
                    has_carplay: true,
                    has_tuner: true,
                    has_hud: true,
                    hud_support: CapabilitySupport::Verified,
                    hud_live_tx_enabled: true,
                    bose_amp: true,
                    max_volume: 63,
                    region: VehicleRegion::NorthAmerica,
                    boot1_bytes: 0,
                    verified_eq_mask: AudioEqParam::Bass.mask_bit()
                        | AudioEqParam::Centerpoint.mask_bit(),
                    verified_bcm_mask: VehicleSettingKey::WalkAwayLock.mask_bit(),
                    audio_eq: vec![AudioEqDescriptor {
                        param: AudioEqParam::Bass,
                        support: CapabilitySupport::Verified,
                        min: -6,
                        max: 6,
                        default: 0,
                        live_tx: true,
                    }],
                    vehicle_settings: vec![VehicleSettingDescriptor {
                        key_id: VehicleSettingKey::WalkAwayLock,
                        key: "walk_away_lock".into(),
                        support: CapabilitySupport::Verified,
                        value_kind: 0,
                        live_tx: true,
                    }],
                    guest_storage: GuestStorageInfo {
                        path: mzd_dir_srv.join("guest").to_string_lossy().into_owned(),
                        backing: GuestStorageBacking::Memory,
                        quota_bytes: 64 * 1024 * 1024,
                    },
                };
                let _ = c.send_hello(hello);
                hal_conn = Some(c);
            }
            if let Some(ref mut c) = hal_conn {
                match c.try_recv() {
                    Ok(Some(HalFrame::Command { id, want_ack, cmd })) => {
                        match &cmd {
                            HalCommand::GuestReady { caps } => {
                                assert_eq!(*caps, GUEST_CAP_REVERSE_RENDER);
                                let _ = fs::write(mzd_dir_srv.join(HEALTHY_FILE), b"ready\n");
                                let mut s = init_snap;
                                s.flags |= MzdFlags::GUEST_READY;
                                shm_w.publish(&s);
                                // Emit silent boot sync + Nav volume + UserMute while Nav-latched
                                let _ = c.send_event(HalEvent::VolumeUi(VolumeUiEvent {
                                    display_stream: MzdAudioStream::Media,
                                    latched_stream: MzdAudioStream::Media,
                                    level: 18,
                                    max_level: 63,
                                    music_muted: true,
                                    user_initiated: false,
                                    event_origin: VolumeEventOrigin::HardwareSync,
                                }));
                                let _ = c.send_event(HalEvent::VolumeUi(VolumeUiEvent {
                                    display_stream: MzdAudioStream::Nav,
                                    latched_stream: MzdAudioStream::Nav,
                                    level: 32,
                                    max_level: 63,
                                    music_muted: true,
                                    user_initiated: true,
                                    event_origin: VolumeEventOrigin::UserKnob,
                                }));
                                let _ = c.send_event(HalEvent::VolumeUi(VolumeUiEvent {
                                    display_stream: MzdAudioStream::Media,
                                    latched_stream: MzdAudioStream::Nav,
                                    level: 18,
                                    max_level: 63,
                                    music_muted: false,
                                    user_initiated: true,
                                    event_origin: VolumeEventOrigin::UserMute,
                                }));
                                // Emit a Commander rotary event on input.sock (L1 never echoes volume)
                                let ev = MzdInputEvent::rotary(50, RotaryId::Commander, 1, 0);
                                inp_srv.broadcast(&ev);
                            }
                            HalCommand::SetVehicleSetting { .. } => {
                                if want_ack {
                                    let _ = c.send_ack(
                                        id,
                                        HalAck {
                                            status: AckStatus::Ok,
                                            detail: "setting".into(),
                                            persisted: false,
                                        },
                                    );
                                }
                                cmds.push(cmd);
                                break;
                            }
                            _ => {}
                        }
                        if want_ack {
                            let _ = c.send_ack(
                                id,
                                HalAck {
                                    status: AckStatus::Ok,
                                    detail: "ok".into(),
                                    persisted: false,
                                },
                            );
                        }
                        cmds.push(cmd);
                    }
                    Ok(_) => {}
                    Err(_) => break,
                }
            }
            thread::sleep(Duration::from_millis(2));
        }
        cmds
    });

    // 3. Connect Guest client to `mzdd` + `cprxd`
    let mut mzd = MzdGuestClient::new(&mzd_dir);
    assert!(mzd.connect_with_wait(Duration::from_secs(1)));
    assert!(!mzd_dir.join(HEALTHY_FILE).exists());
    assert!(mzd.signal_guest_ready(GUEST_CAP_REVERSE_RENDER));

    let mut bridge = ContinuityIpcBridge::connect_at(&ctl_sock);
    assert!(bridge.is_connected());

    let (ctl_stream, _) = ctl_listener.accept().unwrap();
    ctl_stream
        .set_read_timeout(Some(Duration::from_millis(250)))
        .unwrap();
    let mut cprxd_srv = ContinuityUnixConn::new(ctl_stream);

    // 4. Drive `KodoEngine` + `GuestSubsystems` with `mzdd` & `cprxd` traffic
    let mut engine = KodoEngine::new_live();
    let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

    // Receive Hello + 3 VolumeUi events from `mzdd`
    let mut frames = Vec::new();
    let mut saw_hello = false;
    let mut vol_events = 0usize;
    let mut veh_state = KodoVehicleState::default();
    let deadline = Instant::now() + Duration::from_secs(1);
    while Instant::now() < deadline && (!saw_hello || vol_events < 3) {
        mzd.drain_hal(&mut frames);
        for f in frames.drain(..) {
            match f {
                HalFrame::Hello(h) => {
                    saw_hello = true;
                    veh_state = mzd_hello_to_kodo_vehicle_state(&h, &veh_state);
                }
                HalFrame::Event(HalEvent::VolumeUi(ui)) => {
                    vol_events += 1;
                    engine.handle_input(mzd_volume_ui_to_kodo_input(ui), 1.0 + vol_events as f64);
                    if vol_events == 1 {
                        assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
                        assert!(engine.frame().music_muted);
                    }
                }
                _ => {}
            }
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert!(saw_hello);
    assert_eq!(vol_events, 3);
    assert!(veh_state.bose_amp_present);
    assert!(veh_state.hud_verified);
    assert!(mzd.read_state().is_guest_ready());
    assert!(mzd_dir.join(HEALTHY_FILE).is_file());
    // After Nav knob + Music UserMute, Kodo stays latched on Nav and unmutes Music!
    assert_eq!(engine.frame().vol_stream, KodoAudioStream::Nav);
    assert_eq!(engine.latched_vol_stream(), Some(KodoAudioStream::Nav));
    assert!(!engine.frame().music_muted);

    // Verify Commander rotary event reached `input.sock`
    let mut inputs = Vec::new();
    let deadline = Instant::now() + Duration::from_millis(300);
    while Instant::now() < deadline && inputs.is_empty() {
        mzd.drain_input(&mut inputs);
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(inputs.len(), 1);
    assert_eq!(inputs[0].code, RotaryId::Commander as u8);

    // Fork B: `cprxd` emits RadioPriority(true) -> Guest forwards SetRadioCoex(true) to `mzdd`
    cprxd_srv
        .send(&ContinuityEnvelope::event(
            100,
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
        ))
        .unwrap();
    let mut cevs = Vec::new();
    let _ = bridge.poll_events(&mut cevs, 8);
    assert_eq!(cevs.len(), 1);
    for ev in cevs.drain(..) {
        subsys.on_continuity_event(ev, 100, &mut engine, 2.0);
    }

    // Fork B: Pairing management -> `cprxd`
    subsys.on_set_pairing_mode(true);
    subsys.on_forget_carplay_device(
        Some("02:00:00:00:00:01".into()),
        None,
        false,
        101,
        &mut engine,
        2.1,
    );
    subsys.on_clear_carplay_pairings(false, 102, &mut engine, 2.2);
    while let Some(cmd) = subsys.outbox_continuity.pop_front() {
        assert!(!bridge.send_command(105, cmd));
    }
    assert_eq!(
        cprxd_srv.recv().unwrap().unwrap().body,
        ContinuityMessage::Command(ContinuityCommand::SetPairingMode { active: true })
    );
    assert_eq!(
        cprxd_srv.recv().unwrap().unwrap().body,
        ContinuityMessage::Command(ContinuityCommand::ForgetDevice {
            bt_mac: Some("02:00:00:00:00:01".into()),
            controller_id: None,
        })
    );
    assert_eq!(
        cprxd_srv.recv().unwrap().unwrap().body,
        ContinuityMessage::Command(ContinuityCommand::ClearPairings)
    );

    // Fork B: HID DGRAM to `/run/cprxd/hid.sock`
    let hid_tx = CarPlayHidSender::open_at(hid_sock);
    hid_tx.send("K 1 0 0 0 0 1");
    let mut hid_buf = [0u8; 64];
    let n = hid_rx.recv(&mut hid_buf).unwrap();
    assert_eq!(&hid_buf[..n], b"K 1 0 0 0 0 1");

    // Fork B: `cprxd` disconnect restores balanced coex (`SetRadioCoex { wifi_priority: false }`)
    drop(cprxd_srv);
    let poll = bridge.poll_events(&mut cevs, 8);
    assert!(poll.unix_disconnected);
    subsys.on_continuity_disconnected(110, &mut engine, 2.3);

    // Flush HAL outbox (`SetRadioCoex(true)`, `SetRadioCoex(false)`) + Fork C commands
    while let Some(cmd) = subsys.outbox_hal.pop_front() {
        assert!(mzd.send_cmd_ack(cmd).is_some());
    }
    assert!(
        mzd.send_cmd_ack(HalCommand::SetNightTrimStep { step: -3 })
            .is_some()
    );
    let key_id = VehicleSettingKey::WalkAwayLock;
    assert!(
        mzd.send_cmd_ack(HalCommand::SetVehicleSetting {
            key_id,
            key: key_id.as_str().into(),
            value: VehicleSettingValue::Bool(true),
        })
        .is_some()
    );

    let received = mzd_thread.join().unwrap();
    assert!(received.contains(&HalCommand::GuestReady {
        caps: GUEST_CAP_REVERSE_RENDER
    }));
    assert!(received.contains(&HalCommand::SetRadioCoex {
        wifi_priority: true
    }));
    assert!(received.contains(&HalCommand::SetRadioCoex {
        wifi_priority: false
    }));
    assert!(received.contains(&HalCommand::SetNightTrimStep { step: -3 }));
    assert!(received.contains(&HalCommand::SetVehicleSetting {
        key_id: VehicleSettingKey::WalkAwayLock,
        key: "walk_away_lock".into(),
        value: VehicleSettingValue::Bool(true),
    }));
}

fn is_host_native_executable(path: &Path) -> bool {
    use std::io::Read;
    let Ok(mut f) = fs::File::open(path) else {
        return false;
    };
    let mut magic = [0u8; 4];
    if f.read_exact(&mut magic).is_err() {
        return false;
    }
    #[cfg(target_os = "linux")]
    {
        magic == [0x7F, b'E', b'L', b'F']
    }
    #[cfg(target_os = "macos")]
    {
        matches!(
            magic,
            [0xFE, 0xED, 0xFA, 0xCE]
                | [0xFE, 0xED, 0xFA, 0xCF]
                | [0xCE, 0xFA, 0xED, 0xFE]
                | [0xCF, 0xFA, 0xED, 0xFE]
                | [0xCA, 0xFE, 0xBA, 0xBE]
                | [0xBE, 0xBA, 0xFE, 0xCA]
        )
    }
    #[cfg(not(any(target_os = "linux", target_os = "macos")))]
    {
        let _ = magic;
        true
    }
}

fn find_executable_in_path(name: &str) -> Option<PathBuf> {
    let path_var = std::env::var_os("PATH")?;
    for dir in std::env::split_paths(&path_var) {
        let cand = dir.join(name);
        if cand.is_file() && is_host_native_executable(&cand) {
            return Some(cand);
        }
    }
    None
}

fn find_mzd_vm_bin() -> Option<(PathBuf, bool)> {
    if let Some(p) = std::env::var_os("MZD_VM_BIN").filter(|v| !v.is_empty()) {
        return Some((PathBuf::from(p), true));
    }
    if let Some(p) = find_executable_in_path("mzd-vm") {
        return Some((p, false));
    }
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    for rel in [
        "../../../mzd-kit/target/debug/mzd-vm",
        "../../../mzd-kit/target/release/mzd-vm",
    ] {
        let cand = manifest_dir.join(rel);
        if cand.is_file() && is_host_native_executable(&cand) {
            return Some((cand, false));
        }
    }
    None
}

fn find_cprxd_sim_bin() -> Option<(PathBuf, bool)> {
    if let Some(p) = std::env::var_os("CPRXD_SIM_BIN").filter(|v| !v.is_empty()) {
        return Some((PathBuf::from(p), true));
    }
    if let Some(p) = find_executable_in_path("cprxd") {
        return Some((p, false));
    }
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    for rel in [
        "../../../cprxd/target/debug/cprxd",
        "../../../cprxd/target/release/cprxd",
    ] {
        let cand = manifest_dir.join(rel);
        if cand.is_file() && is_host_native_executable(&cand) {
            return Some((cand, false));
        }
    }
    None
}

fn require_real_3proc_test() -> bool {
    std::env::var("MZD_REQUIRE_REAL_3PROC_TEST")
        .map(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
        .unwrap_or(false)
}

fn is_skippable_foreign_arch_enoexec(explicit_env: bool, err: &std::io::Error) -> bool {
    !explicit_env && !require_real_3proc_test() && err.raw_os_error() == Some(libc::ENOEXEC)
}

fn resolve_mzd_vm_bin(test_name: &str) -> Option<(PathBuf, bool)> {
    match find_mzd_vm_bin() {
        Some(found) => Some(found),
        None if require_real_3proc_test() => panic!(
            "MZD_REQUIRE_REAL_3PROC_TEST=1 set, but mzd-vm binary not found for {test_name} ($MZD_VM_BIN, PATH, or sibling mzd-kit)"
        ),
        None => {
            eprintln!(
                "skipping {test_name} (MZD_VM_BIN not set and host-native mzd-vm absent; set MZD_REQUIRE_REAL_3PROC_TEST=1 to fail closed)"
            );
            None
        }
    }
}

fn send_cmd_expect_ack(
    client: &mut MzdGuestClient,
    cmd: HalCommand,
    expected: AckStatus,
    collected_events: &mut Vec<HalEvent>,
) {
    let id = client.send_cmd_ack(cmd).expect("send hal cmd");
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut frames = Vec::new();
    while Instant::now() < deadline {
        client.drain_hal(&mut frames);
        let mut ack_matched = false;
        for f in frames.drain(..) {
            match f {
                HalFrame::Ack { id: got, ack } if got == id => {
                    assert_eq!(ack.status, expected, "unexpected ack detail={}", ack.detail);
                    ack_matched = true;
                }
                HalFrame::Event(ev) => collected_events.push(ev),
                _ => {}
            }
        }
        if ack_matched {
            return;
        }
        client.wait_readable(20);
    }
    panic!("timed out waiting for HAL Ack id={id}");
}

#[test]
fn fork_c_live_mzd_vm_loopback() {
    let Some((vm_bin, explicit_env)) = resolve_mzd_vm_bin("fork_c_live_mzd_vm_loopback") else {
        return;
    };

    let tmp = TempDirGuard::new("mzd-vm");
    let run_dir = tmp.path().join("run");
    let guest_dir = tmp.path().join("guest");
    fs::create_dir_all(&run_dir).unwrap();
    fs::create_dir_all(&guest_dir).unwrap();

    // Launch `mzd-vm`'s built-in pure API-level simulator (zero `mzdd-sim` dependency!).
    let mut cmd = Command::new(&vm_bin);
    cmd.args(["run", "--run-dir"])
        .arg(&run_dir)
        .arg("--data-dir")
        .arg(&guest_dir)
        .args(["--guest-id", "greenlight", "--", "/bin/sleep", "30"])
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _guard = match ChildGuard::spawn_in_process_group(&mut cmd) {
        Ok(g) => g,
        Err(e) if is_skippable_foreign_arch_enoexec(explicit_env, &e) => {
            eprintln!("skipping auto-discovered foreign-arch mzd-vm ({e})");
            return;
        }
        Err(e) => panic!("spawn mzd-vm ({}): {e}", vm_bin.display()),
    };

    let mut client = MzdGuestClient::new(&run_dir);
    assert!(
        client.connect_with_wait(Duration::from_secs(2)),
        "failed to connect to live mzd-vm under {}",
        run_dir.display()
    );

    // 1. Drain EvtHello & verify capabilities
    let mut frames = Vec::new();
    let mut got_hello = false;
    let deadline = Instant::now() + Duration::from_secs(1);
    while Instant::now() < deadline && !got_hello {
        client.drain_hal(&mut frames);
        for f in frames.drain(..) {
            if matches!(f, HalFrame::Hello(_)) {
                got_hello = true;
            }
        }
        if !got_hello {
            client.wait_readable(20);
        }
    }
    assert!(got_hello, "mzd-vm must emit EvtHello on connect");

    // 2. CmdGuestReady(GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI) -> mzd-vm sets GUEST_READY & creates `healthy`
    let mut events = Vec::new();
    send_cmd_expect_ack(
        &mut client,
        HalCommand::GuestReady {
            caps: GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI,
        },
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_millis(500);
    while Instant::now() < deadline
        && (!client.read_state().is_guest_ready() || !run_dir.join(HEALTHY_FILE).is_file())
    {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(client.read_state().is_guest_ready());
    assert!(run_dir.join(HEALTHY_FILE).is_file());

    // 3. CmdSetNightTrimStep(-3) & CmdSetRadioCoex(true/false) -> Ack::Ok
    send_cmd_expect_ack(
        &mut client,
        HalCommand::SetNightTrimStep { step: -3 },
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut client,
        HalCommand::SetRadioCoex {
            wifi_priority: true,
        },
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut client,
        HalCommand::SetRadioCoex {
            wifi_priority: false,
        },
        AckStatus::Ok,
        &mut events,
    );

    // 4. mzd-protocol 0.4.0 contract: SimInject Volume rotary -> EvtVolumeUi (user_initiated=true)
    //    with ZERO volume knob echo on input.sock!
    events.clear();
    send_cmd_expect_ack(
        &mut client,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            200,
            RotaryId::Volume,
            2,
            0,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_millis(500);
    while Instant::now() < deadline && !events.iter().any(|e| matches!(e, HalEvent::VolumeUi(_))) {
        client.drain_hal(&mut frames);
        for f in frames.drain(..) {
            if let HalFrame::Event(ev) = f {
                events.push(ev);
            }
        }
        client.wait_readable(20);
    }
    let vol_ui = events
        .iter()
        .find_map(|e| match e {
            HalEvent::VolumeUi(ui) => Some(*ui),
            _ => None,
        })
        .expect("mzd-vm must emit EvtVolumeUi on volume knob turn");
    assert!(vol_ui.user_initiated);
    let mut engine = KodoEngine::new_live();
    engine.handle_input(mzd_volume_ui_to_kodo_input(vol_ui), 1.0);
    assert_ne!(engine.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(
        engine.frame().vol_level,
        mzd_vol_to_kodo(vol_ui.level, vol_ui.max_level)
    );

    // Confirm volume knob was NOT echoed onto input.sock (L1-only volume handling in v0.4.0).
    let mut inputs = Vec::new();
    // Space past `BUTTON_DEBOUNCE_MS` (40 ms) before sending the next `CommanderPush`.
    thread::sleep(Duration::from_millis(120));
    client.drain_input(&mut inputs);
    assert!(
        !inputs.iter().any(|ev| ev.code == RotaryId::Volume as u8),
        "mzd-protocol 0.4.0 must not echo L1-owned volume knob events onto input.sock"
    );

    // 5. SimInject Reverse -> CAP_REVERSE_RENDER=1 explicit opt-out gives true zero DRM
    //    interference (never emits EvtYieldDrmMaster, never arms DRM_FAILOVER).
    events.clear();
    send_cmd_expect_ack(
        &mut client,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: true,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    assert!(client.read_state().is_reverse());
    assert!(!client.read_state().is_drm_failover());
    assert!(
        !events
            .iter()
            .any(|e| matches!(e, HalEvent::YieldDrmMaster { .. })),
        "CAP_REVERSE_RENDER=1 opt-out must not emit EvtYieldDrmMaster"
    );

    // Explicitly sending CmdGuestReady(caps = 0) re-enables safe-by-default cooperative yield!
    events.clear();
    send_cmd_expect_ack(
        &mut client,
        HalCommand::GuestReady { caps: 0 },
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_millis(500);
    while Instant::now() < deadline
        && !events
            .iter()
            .any(|e| matches!(e, HalEvent::YieldDrmMaster { .. }))
    {
        client.drain_hal(&mut frames);
        for f in frames.drain(..) {
            if let HalFrame::Event(ev) = f {
                events.push(ev);
            }
        }
        client.wait_readable(20);
    }
    assert!(
        events
            .iter()
            .any(|e| matches!(e, HalEvent::YieldDrmMaster { .. })),
        "explicit CmdGuestReady(0) during Reverse must re-enable cooperative EvtYieldDrmMaster"
    );
    send_cmd_expect_ack(
        &mut client,
        HalCommand::DrmYielded,
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_millis(500);
    while Instant::now() < deadline && !client.read_state().is_drm_failover() {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(client.read_state().is_drm_failover());

    // CmdEnterBootMenu (0x0169): blocked while Reverse is engaged, Ok once parked/non-Reverse.
    send_cmd_expect_ack(
        &mut client,
        HalCommand::EnterBootMenu,
        AckStatus::BlockedByInterlock,
        &mut events,
    );

    send_cmd_expect_ack(
        &mut client,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: false,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_millis(500);
    while Instant::now() < deadline
        && (client.read_state().is_reverse() || client.read_state().is_drm_failover())
    {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(!client.read_state().is_reverse());
    assert!(!client.read_state().is_drm_failover());

    send_cmd_expect_ack(
        &mut client,
        HalCommand::EnterBootMenu,
        AckStatus::Ok,
        &mut events,
    );
}

fn frame_xrgb_stats(pixels: &[u32]) -> (f64, f64, f64) {
    let n = pixels.len().max(1) as f64;
    let mut sum_luma = 0u64;
    let mut nonblack = 0u64;
    let mut colorful = 0u64;
    for &px in pixels {
        let r = (px >> 16) & 0xff;
        let g = (px >> 8) & 0xff;
        let b = px & 0xff;
        let luma = (r * 77 + g * 150 + b * 29) >> 8;
        sum_luma += u64::from(luma);
        if luma > 16 {
            nonblack += 1;
        }
        let mx = r.max(g).max(b);
        let mn = r.min(g).min(b);
        if mx - mn > 25 {
            colorful += 1;
        }
    }
    (
        sum_luma as f64 / n,
        (nonblack as f64 * 100.0) / n,
        (colorful as f64 * 100.0) / n,
    )
}

/// Measure `(avg_luma, nonblack_pct)` in the B3 confirm right-column action band
/// (`x = 440..720`, `y = 128..356`), which captures the vertical action stack + unclipped
/// Kodo Luminous Beam cleanly when a Kodo confirmation modal renders.
fn action_band_diff_pct(baseline: &[u32], current: &[u32]) -> f64 {
    let mut changed = 0usize;
    let mut total = 0usize;
    for y in 128..356 {
        let row = y * 800;
        if row + 720 > baseline.len() || row + 720 > current.len() {
            break;
        }
        for x in 440..720 {
            let p0 = baseline[row + x];
            let p1 = current[row + x];
            let l0 = 0.2126 * ((p0 >> 16) & 0xff) as f64
                + 0.7152 * ((p0 >> 8) & 0xff) as f64
                + 0.0722 * (p0 & 0xff) as f64;
            let l1 = 0.2126 * ((p1 >> 16) & 0xff) as f64
                + 0.7152 * ((p1 >> 8) & 0xff) as f64
                + 0.0722 * (p1 & 0xff) as f64;
            if (l1 - l0).abs() > 6.0 {
                changed += 1;
            }
            total += 1;
        }
    }
    if total == 0 {
        return 0.0;
    }
    (changed as f64) * 100.0 / (total as f64)
}

fn capture_mzd_vm_png(vm_bin: &Path, run_dir: &Path, out_png: &Path) -> (String, Vec<u8>) {
    let out = Command::new(vm_bin)
        .args(["screenshot", "--run-dir"])
        .arg(run_dir)
        .arg("--out")
        .arg(out_png)
        .output()
        .expect("run mzd-vm screenshot");
    let stderr = String::from_utf8_lossy(&out.stderr);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "mzd-vm screenshot failed ({:?}):\nstdout:\n{stdout}\nstderr:\n{stderr}",
        out.status
    );
    let png_bytes = fs::read(out_png).expect("read captured PNG");
    assert!(
        png_bytes.len() > 2_000 && png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "expected valid PNG at {}, got {} bytes",
        out_png.display(),
        png_bytes.len()
    );
    (format!("{stdout}{stderr}"), png_bytes)
}

#[test]
fn mzd_vm_live_greenlightd_renders_kodo_via_mzd_display() {
    let Some((vm_bin, explicit_env)) =
        resolve_mzd_vm_bin("mzd_vm_live_greenlightd_renders_kodo_via_mzd_display")
    else {
        return;
    };

    let tmp = TempDirGuard::new("kodo-render");
    let run_dir = tmp.path().join("run");
    let data_dir = tmp.path().join("data");
    let script_path = tmp.path().join("scenario.txt");
    let shot_png = tmp.path().join("kodo-home.png");
    fs::write(
        &script_path,
        "wait-ready 4000\nsleep 350\nreverse on\nsleep 300\nreverse off\nsleep 350\nacc off\n",
    )
    .unwrap();

    let out = match Command::new(&vm_bin)
        .args(["run", "--run-dir"])
        .arg(&run_dir)
        .arg("--data-dir")
        .arg(&data_dir)
        .args(["--guest-id", "greenlight", "--script"])
        .arg(&script_path)
        .arg("--screenshot-on-end")
        .arg(&shot_png)
        .arg("--")
        .arg(env!("CARGO_BIN_EXE_greenlightd"))
        .args(["--cmu", "--exit-on-shutdown"])
        .output()
    {
        Ok(o) => o,
        Err(e) if is_skippable_foreign_arch_enoexec(explicit_env, &e) => {
            eprintln!("skipping auto-discovered foreign-arch mzd-vm ({e})");
            return;
        }
        Err(e) => panic!("run greenlightd under mzd-vm: {e}"),
    };

    let stderr = String::from_utf8_lossy(&out.stderr);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        out.status.success(),
        "mzd-vm + greenlightd failed ({:?}):\nstdout:\n{stdout}\nstderr:\n{stderr}",
        out.status
    );
    assert!(
        stderr.contains("source=guest("),
        "mzd-vm screenshot must come from live Guest Kodo frame, got:\n{stderr}"
    );
    let png_bytes = fs::read(&shot_png).expect("read rendered Kodo PNG");
    assert!(
        png_bytes.len() > 20_000 && png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "expected valid non-empty 800x480 Kodo PNG, got {} bytes",
        png_bytes.len()
    );
}

#[test]
fn mzd_vm_live_greenlightd_reverse_camera_shm_and_acc_off_on_wake() {
    let Some((vm_bin, explicit_env)) =
        resolve_mzd_vm_bin("mzd_vm_live_greenlightd_reverse_camera_shm_and_acc_off_on_wake")
    else {
        return;
    };

    let tmp = TempDirGuard::new("rev-cam-acc");
    let run_dir = tmp.path().join("run");
    let data_dir = tmp.path().join("data");
    fs::create_dir_all(&run_dir).unwrap();
    fs::create_dir_all(&data_dir).unwrap();

    // Launch live `greenlightd --cmu` (without --exit-on-shutdown so ACC Off -> On wake executes)
    // inside `mzd-vm`, protected by a process-group `ChildGuard` so both `mzd-vm` and its
    // `greenlightd --cmu` grandchild terminate deterministically even on panic.
    let mut cmd = Command::new(&vm_bin);
    cmd.args(["run", "--run-dir"])
        .arg(&run_dir)
        .arg("--data-dir")
        .arg(&data_dir)
        .args(["--guest-id", "greenlight", "--"])
        .arg(env!("CARGO_BIN_EXE_greenlightd"))
        .arg("--cmu")
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _guard = match ChildGuard::spawn_in_process_group(&mut cmd) {
        Ok(g) => g,
        Err(e) if is_skippable_foreign_arch_enoexec(explicit_env, &e) => {
            eprintln!("skipping auto-discovered foreign-arch mzd-vm ({e})");
            return;
        }
        Err(e) => panic!("spawn mzd-vm + greenlightd ({}): {e}", vm_bin.display()),
    };

    let mut injector = MzdGuestClient::new(&run_dir);
    assert!(
        injector.connect_with_wait(Duration::from_secs(3)),
        "failed to connect injector to mzd-vm under {}",
        run_dir.display()
    );

    // 1. Wait for `greenlightd` to open display.shm and signal CmdGuestReady.
    let deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < deadline && !injector.read_state().is_guest_ready() {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        injector.read_state().is_guest_ready(),
        "greenlightd did not signal GUEST_READY in time"
    );
    let dpy_shm = DisplayShmHost::open_readonly(&run_dir.join(DISPLAY_SHM_FILE))
        .expect("open mzd-vm display.shm");
    assert!(
        run_dir.join(CAM_SHM_FILE).is_file(),
        "mzd-vm must publish simulated /run/mzd/camera.shm"
    );

    // Wait briefly for settled initial Kodo Home frame.
    let mut pixels = vec![0u32; 800 * 480];
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && dpy_shm.current_seq() < 5 {
        thread::sleep(Duration::from_millis(15));
    }
    thread::sleep(Duration::from_millis(250));
    assert!(dpy_shm.read_latest_xrgb(&mut pixels).is_some());
    let (home_luma, home_nonblack, _) = frame_xrgb_stats(&pixels);

    // 2. Engage Reverse -> greenlightd MUST own Reverse (CAP_REVERSE_RENDER=1, DRM_FAILOVER=0)
    //    and composite live 720x480 RGB565 pixels from mzd-vm's simulated camera.shm!
    let mut events = Vec::new();
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: true,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut rev_stats = (0.0, 0.0, 0.0);
    while Instant::now() < deadline {
        if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
            rev_stats = frame_xrgb_stats(&pixels);
            if rev_stats.0 > 35.0 && rev_stats.2 > 10.0 {
                break;
            }
        }
        thread::sleep(Duration::from_millis(20));
    }
    let rev_snap = injector.read_state();
    assert!(rev_snap.is_reverse());
    assert!(
        !rev_snap.is_drm_failover(),
        "greenlightd under mzd-vm must opt into GUEST_CAP_REVERSE_RENDER=1 (zero L1 DRM failover)"
    );
    assert!(
        rev_stats.0 > 35.0 && rev_stats.2 > 10.0,
        "expected live Kodo Reverse frame compositing simulated camera.shm RGB565, got avg_luma={:.1} nonblack={:.1}% colorful={:.1}%",
        rev_stats.0,
        rev_stats.1,
        rev_stats.2
    );

    let rev_png = tmp.path().join("reverse-locked.png");
    let (rev_stderr, rev_bytes) = capture_mzd_vm_png(&vm_bin, &run_dir, &rev_png);
    assert!(
        rev_stderr.contains("source=guest("),
        "Reverse screenshot must come from live Guest Kodo frame (non-failover), got:\n{rev_stderr}"
    );
    assert!(
        rev_bytes.len() > 20_000,
        "expected rich 800x480 Kodo Reverse PNG, got {} bytes",
        rev_bytes.len()
    );

    // 3. Inject CameraSignalState::NoSignal during Reverse -> must clear stale camera pixels
    //    cleanly (zero colorful bars, still non-failover Guest Kodo rendering).
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::CameraSignal {
            signal: CameraSignalState::NoSignal,
            standard: VideoStandard::Ntsc,
            power_good: false,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut nosig_stats = (99.0, 100.0, 100.0);
    while Instant::now() < deadline {
        if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
            nosig_stats = frame_xrgb_stats(&pixels);
            if nosig_stats.2 < 1.0 && nosig_stats.0 < 15.0 {
                break;
            }
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        !injector.read_state().is_drm_failover(),
        "NoSignal during Reverse must stay in Guest Kodo Reverse (no L1 failover)"
    );
    assert!(
        nosig_stats.2 < 1.0 && nosig_stats.0 < 15.0,
        "NoSignal must clear stale camera pixels cleanly, got avg_luma={:.1} colorful={:.1}%",
        nosig_stats.0,
        nosig_stats.2
    );

    // Restore camera signal & exit Reverse cleanly.
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::CameraSignal {
            signal: CameraSignalState::Locked,
            standard: VideoStandard::Ntsc,
            power_good: true,
        }),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: false,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    thread::sleep(Duration::from_millis(250));

    // 4. ACC Off -> Kodo exhales to sleep & sends SetScreenOff(true) (SCREEN_OFF=1, dark frame).
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Acc {
            on: false,
            ignition: IgnitionState::Off,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        let s = injector.read_state();
        if !s.is_acc_on() && s.has_flag(MzdFlags::SCREEN_OFF) && s.scrim_alpha == 255 {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    let off_snap = injector.read_state();
    assert!(!off_snap.is_acc_on());
    assert!(
        off_snap.has_flag(MzdFlags::SCREEN_OFF),
        "Kodo sleep exhale on ACC Off must request SCREEN_OFF"
    );
    assert_eq!(off_snap.scrim_alpha, 255);
    thread::sleep(Duration::from_millis(100));
    assert!(dpy_shm.read_latest_xrgb(&mut pixels).is_some());
    let (off_luma, _, _) = frame_xrgb_stats(&pixels);
    assert!(
        off_luma < 2.0,
        "ACC Off sleep frame must be dark, got avg_luma={off_luma:.1}"
    );

    // 5. ACC On (ZERO touch input!) -> clears SCREEN_OFF & scrim_alpha and wakes Kodo UI!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Acc {
            on: true,
            ignition: IgnitionState::Run,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline {
        let s = injector.read_state();
        if s.is_acc_on() && !s.has_flag(MzdFlags::SCREEN_OFF) && s.scrim_alpha == 0 {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    let on_snap = injector.read_state();
    assert!(on_snap.is_acc_on());
    assert!(
        !on_snap.has_flag(MzdFlags::SCREEN_OFF),
        "ACC On must clear SCREEN_OFF without requiring touch"
    );
    assert_eq!(on_snap.scrim_alpha, 0, "ACC On must clear scrim_alpha");

    // If GLES Kodo was active (bright initial Home frame), verify live Kodo UI wakes right back!
    if home_luma > 8.0 && home_nonblack > 10.0 {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut wake_stats = (0.0, 0.0, 0.0);
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                wake_stats = frame_xrgb_stats(&pixels);
                if wake_stats.0 > 8.0 && wake_stats.1 > 10.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            wake_stats.0 > 8.0 && wake_stats.1 > 10.0,
            "Kodo UI must wake immediately on ACC On without touch (home_luma={home_luma:.1}, wake_luma={:.1}, wake_nonblack={:.1}%)",
            wake_stats.0,
            wake_stats.1
        );
    }

    let wake_png = tmp.path().join("acc-on-wake.png");
    let (wake_stderr, _) = capture_mzd_vm_png(&vm_bin, &run_dir, &wake_png);
    assert!(
        wake_stderr.contains("source=guest("),
        "ACC On screenshot must come from live Guest Kodo frame, got:\n{wake_stderr}"
    );
}

#[test]
fn mzd_vm_live_greenlightd_usb_os_bundle_modal_insert_motion_reverse_and_remove() {
    let Some((vm_bin, explicit_env)) = resolve_mzd_vm_bin(
        "mzd_vm_live_greenlightd_usb_os_bundle_modal_insert_motion_reverse_and_remove",
    ) else {
        return;
    };

    let tmp = TempDirGuard::new("usb-os-modal");
    let run_dir = tmp.path().join("run");
    let data_dir = tmp.path().join("data");
    fs::create_dir_all(&run_dir).unwrap();
    fs::create_dir_all(&data_dir).unwrap();

    let mut cmd = Command::new(&vm_bin);
    cmd.args(["run", "--run-dir"])
        .arg(&run_dir)
        .arg("--data-dir")
        .arg(&data_dir)
        .args(["--guest-id", "greenlight", "--"])
        .arg(env!("CARGO_BIN_EXE_greenlightd"))
        .arg("--cmu")
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let _guard = match ChildGuard::spawn_in_process_group(&mut cmd) {
        Ok(g) => g,
        Err(e) if is_skippable_foreign_arch_enoexec(explicit_env, &e) => {
            eprintln!("skipping auto-discovered foreign-arch mzd-vm ({e})");
            return;
        }
        Err(e) => panic!("spawn mzd-vm + greenlightd ({}): {e}", vm_bin.display()),
    };

    let mut injector = MzdGuestClient::new(&run_dir);
    assert!(
        injector.connect_with_wait(Duration::from_secs(3)),
        "failed to connect injector to mzd-vm under {}",
        run_dir.display()
    );

    // 1. Wait for `greenlightd` to signal GUEST_READY and settle on Home.
    let deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < deadline && !injector.read_state().is_guest_ready() {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        injector.read_state().is_guest_ready(),
        "greenlightd did not signal GUEST_READY in time"
    );
    let dpy_shm = DisplayShmHost::open_readonly(&run_dir.join(DISPLAY_SHM_FILE))
        .expect("open mzd-vm display.shm");

    let mut pixels = vec![0u32; 800 * 480];
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && dpy_shm.current_seq() < 5 {
        thread::sleep(Duration::from_millis(15));
    }
    // Let the 520 ms First Breath reveal finish settling before capturing the Home baseline.
    thread::sleep(Duration::from_millis(620));
    assert!(dpy_shm.read_latest_xrgb(&mut pixels).is_some());
    let home_pixels = pixels.clone();
    let (home_luma, home_nonblack, _) = frame_xrgb_stats(&home_pixels);
    let has_gles_kodo = home_luma > 8.0 && home_nonblack > 10.0;

    let sample_bundle = |sha: &str| UsbBundleInfo {
        present: true,
        can_install: true,
        has_initramfs: true,
        schema: 1,
        kernel_bytes: 4 * 1024 * 1024,
        initramfs_bytes: 2 * 1024 * 1024,
        total_bytes: 6 * 1024 * 1024,
        name: "Demo OS".into(),
        version: "2.0.0".into(),
        board: "mazda-gen1-imx6q".into(),
        sha256: sha.into(),
        bundle_dir: "/run/mzd/usb-bundle/sda1".into(),
    };

    // 2. Inject USB OS bundle while parked -> `greenlightd` opted into GUEST_CAP_BOOT_UI = 1,
    //    so `mzd-vm` MUST stay off DRM failover and Kodo renders its native USB OS modal!
    let mut events = Vec::new();
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::UsbBundle(sample_bundle("sha256-e2e-demo-1"))),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut band_diff = 0.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_diff = action_band_diff_pct(&home_pixels, &pixels);
                if band_diff > 15.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_diff > 15.0,
            "expected Kodo USB OS modal action band to diverge cleanly from Home baseline (diff={band_diff:.1}%)"
        );
    } else {
        thread::sleep(Duration::from_millis(250));
    }
    assert!(
        !injector.read_state().is_drm_failover(),
        "greenlightd with GUEST_CAP_BOOT_UI=1 must handle EvtUsbBundleReady with ZERO L1 DRM failover"
    );
    let modal_png = tmp.path().join("usb-os-modal.png");
    let (modal_out, modal_bytes) = capture_mzd_vm_png(&vm_bin, &run_dir, &modal_png);
    assert!(
        modal_out.contains("source=guest("),
        "USB OS modal screenshot must come from live Guest Kodo frame, got:\n{modal_out}"
    );
    if has_gles_kodo {
        assert!(
            modal_bytes.len() > 8_000,
            "expected non-empty Kodo USB OS modal PNG, got {} bytes",
            modal_bytes.len()
        );
    }

    // 3. Moving vehicle (`speed > 0`) MUST hide/clear the USB OS modal immediately!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Vehicle {
            speed_kph_x10: 350,
            steering_deg_x10: 0,
            gear: VehicleGear::Drive,
            parking_brake: false,
        }),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut band_diff = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_diff = action_band_diff_pct(&home_pixels, &pixels);
                if band_diff <= 6.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_diff <= 6.0,
            "moving vehicle (speed > 0) must hide USB OS modal cleanly (diff={band_diff:.1}%)"
        );
    }

    // Returning to Park restores the un-dismissed USB OS modal cleanly.
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Vehicle {
            speed_kph_x10: 0,
            steering_deg_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        }),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut band_diff = 0.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_diff = action_band_diff_pct(&home_pixels, &pixels);
                if band_diff > 15.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_diff > 15.0,
            "returning to Park with un-dismissed USB bundle must re-present modal (diff={band_diff:.1}%)"
        );
    }

    // 4. Reverse gear MUST preempt the USB OS modal at 0 ms with live camera.shm!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: true,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut rev_stats = (0.0, 0.0, 0.0);
    while Instant::now() < deadline {
        if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
            rev_stats = frame_xrgb_stats(&pixels);
            if rev_stats.0 > 35.0 && rev_stats.2 > 10.0 {
                break;
            }
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(injector.read_state().is_reverse());
    assert!(!injector.read_state().is_drm_failover());
    assert!(
        rev_stats.0 > 35.0 && rev_stats.2 > 10.0,
        "Reverse must preempt USB OS modal with live camera.shm, got avg_luma={:.1} colorful={:.1}%",
        rev_stats.0,
        rev_stats.2
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: false,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );

    // 5. `usb_bundle remove` (`present: false`) MUST auto-dismiss the modal cleanly!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::UsbBundle(UsbBundleInfo::absent())),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut band_diff = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_diff = action_band_diff_pct(&home_pixels, &pixels);
                if band_diff <= 6.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_diff <= 6.0,
            "usb_bundle remove must auto-dismiss USB OS modal (diff={band_diff:.1}%)"
        );
    }
    assert!(!injector.read_state().is_drm_failover());

    // 6. Re-insert -> Commander Rotate CW (Cancel -> Try) + Commander Push dispatches `UsbUpdate(Try)`
    //    and dismisses cleanly with zero DRM failover!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::UsbBundle(sample_bundle("sha256-e2e-demo-2"))),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some()
                && action_band_diff_pct(&home_pixels, &pixels) > 15.0
            {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
    } else {
        thread::sleep(Duration::from_millis(200));
    }
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            500,
            RotaryId::Commander,
            1,
            0,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    // Space past `BUTTON_DEBOUNCE_MS` (40 ms) before sending the next `CommanderPush`.
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            540,
            CarKey::CommanderPush,
            true,
            1,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            580,
            CarKey::CommanderPush,
            false,
            2,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut band_diff = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_diff = action_band_diff_pct(&home_pixels, &pixels);
                if band_diff <= 6.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_diff <= 6.0,
            "Commander Push on Try must dismiss modal cleanly (diff={band_diff:.1}%)"
        );
    }
    assert!(!injector.read_state().is_drm_failover());

    // 7. Re-insert a distinct installable bundle -> Commander Rotate CW x2 (Cancel -> Try -> Install)
    //    + Commander Push MUST dispatch `UsbUpdate(Install)` and dismiss immediately (single-screen
    //    modal: zero redundant Step-2 Kodo confirm, zero DRM failover)!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::UsbBundle(sample_bundle("sha256-e2e-demo-3"))),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some()
                && action_band_diff_pct(&home_pixels, &pixels) > 15.0
            {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
    } else {
        thread::sleep(Duration::from_millis(200));
    }
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            620,
            RotaryId::Commander,
            2,
            3,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    // Space past `BUTTON_DEBOUNCE_MS` (40 ms) before sending the next `CommanderPush`.
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            660,
            CarKey::CommanderPush,
            true,
            4,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            700,
            CarKey::CommanderPush,
            false,
            5,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    if has_gles_kodo {
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut band_diff = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_diff = action_band_diff_pct(&home_pixels, &pixels);
                if band_diff <= 6.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_diff <= 6.0,
            "Commander Push on Install must dismiss single-screen modal directly (diff={band_diff:.1}%)"
        );
    }
    assert!(!injector.read_state().is_drm_failover());
    let done_png = tmp.path().join("usb-os-after-remove.png");
    let (done_out, _) = capture_mzd_vm_png(&vm_bin, &run_dir, &done_png);
    assert!(
        done_out.contains("source=guest("),
        "Post-dismiss screenshot must come from live Guest Kodo frame, got:\n{done_out}"
    );
}

#[test]
fn mzd_vm_live_greenlightd_post_usb_dismiss_multi_detent_home_and_settings_scroll() {
    let Some((vm_bin, explicit_env)) = resolve_mzd_vm_bin(
        "mzd_vm_live_greenlightd_post_usb_dismiss_multi_detent_home_and_settings_scroll",
    ) else {
        return;
    };
    let tmp = TempDirGuard::new("walkup-scroll");
    let run_dir = tmp.path().join("run");
    let data_dir = tmp.path().join("data");
    fs::create_dir_all(&run_dir).unwrap();
    fs::create_dir_all(&data_dir).unwrap();
    let log_path = tmp.path().join("guest-stdout.log");
    let log_out = fs::File::create(&log_path).expect("create guest log");
    let log_err = log_out.try_clone().expect("clone guest log");

    let mut cmd = Command::new(&vm_bin);
    cmd.args(["run", "--run-dir"])
        .arg(&run_dir)
        .arg("--data-dir")
        .arg(&data_dir)
        .args(["--guest-id", "greenlight", "--"])
        .arg(env!("CARGO_BIN_EXE_greenlightd"))
        .arg("--cmu")
        .stdout(Stdio::from(log_out))
        .stderr(Stdio::from(log_err));
    let _vm = match ChildGuard::spawn_in_process_group(&mut cmd) {
        Ok(g) => g,
        Err(e) if is_skippable_foreign_arch_enoexec(explicit_env, &e) => {
            eprintln!("skipping auto-discovered foreign-arch mzd-vm ({e})");
            return;
        }
        Err(e) => panic!("spawn mzd-vm + greenlightd ({}): {e}", vm_bin.display()),
    };

    let mut injector = MzdGuestClient::new(&run_dir);
    assert!(
        injector.connect_with_wait(Duration::from_secs(3)),
        "mzd-vm failed to expose /run/mzd/* within 3s"
    );
    let ready_deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < ready_deadline && !injector.read_state().is_guest_ready() {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        injector.read_state().is_guest_ready(),
        "greenlightd did not become guest_ready under mzd-vm"
    );

    let wait_log_contains = |needle: &str| {
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            if let Ok(txt) = fs::read_to_string(&log_path)
                && txt.contains(needle)
            {
                return;
            }
            thread::sleep(Duration::from_millis(20));
        }
        let txt = fs::read_to_string(&log_path).unwrap_or_default();
        panic!("expected log to contain {needle:?}, got:\n{txt}");
    };

    wait_log_contains("UI_SCREEN: None -> Home");

    let mut events = Vec::new();
    let sample_bundle = |sha: &str| UsbBundleInfo {
        present: true,
        can_install: true,
        has_initramfs: true,
        schema: 1,
        kernel_bytes: 4 * 1024 * 1024,
        initramfs_bytes: 8 * 1024 * 1024,
        name: "Greenlight".into(),
        version: "2.1.0".into(),
        sha256: sha.into(),
        bundle_dir: "/run/mzd/usb-bundle/sda1".into(),
        ..Default::default()
    };

    // 1. Open UsbOsBundlePrompt -> dismiss via CommanderPush on Cancel (default focus 0).
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::UsbBundle(sample_bundle("sha256-walkup-1"))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("MZD_USB_BUNDLE: present=true");
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            100,
            CarKey::CommanderPush,
            true,
            1,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            120,
            CarKey::CommanderPush,
            false,
            2,
        ))),
        AckStatus::Ok,
        &mut events,
    );

    // 2. Immediately send a fast multi-detent +4 Commander spin (overshoots len=4; must clamp to
    //    Stop 3 = Settings instead of dropping the spin!) + Push -> must enter Settings!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            140,
            RotaryId::Commander,
            4,
            3,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    // Space past `BUTTON_DEBOUNCE_MS` (40 ms) before sending the next `CommanderPush`.
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            180,
            CarKey::CommanderPush,
            true,
            4,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            200,
            CarKey::CommanderPush,
            false,
            5,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("UI_SCREEN: Some(Home) -> Settings");

    // 2b. Inside Settings, spin +10 (clamps to final tab = System regardless of 4 vs 5 tabs),
    //     Push into Pane, spin +10 to bottom row ("Boot Options…"), Push again -> emits
    //     HalCommand::EnterBootMenu and receives AckStatus::Ok from live `mzd-vm`!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            205,
            RotaryId::Commander,
            10,
            100,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    thread::sleep(Duration::from_millis(80));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            210,
            CarKey::CommanderPush,
            true,
            101,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            215,
            CarKey::CommanderPush,
            false,
            102,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    thread::sleep(Duration::from_millis(80));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            218,
            RotaryId::Commander,
            10,
            102,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    thread::sleep(Duration::from_millis(80));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            220,
            CarKey::CommanderPush,
            true,
            103,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            225,
            CarKey::CommanderPush,
            false,
            104,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("MZD_ENTER_BOOT_MENU_REQ:");
    wait_log_contains("MZD_ENTER_BOOT_MENU_ACK:");
    wait_log_contains("status=Ok detail=entering boot menu");
    // Step Back once from System Pane -> Rail so the following Back exits Settings -> Home.
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            230,
            CarKey::Back,
            true,
            105,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            235,
            CarKey::Back,
            false,
            106,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    thread::sleep(Duration::from_millis(120));

    // 3. Back to Home, fast multi-detent -6 spin (clamps to Stop 0) + +1 (Stop 1 = Fm) + Push -> Fm!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            240,
            CarKey::Back,
            true,
            6,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            260,
            CarKey::Back,
            false,
            7,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("UI_SCREEN: Some(Settings) -> Home");
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            300,
            RotaryId::Commander,
            -6,
            8,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            320,
            RotaryId::Commander,
            1,
            9,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    // Space past `BUTTON_DEBOUNCE_MS` (40 ms) before sending the next `CommanderPush`.
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            360,
            CarKey::CommanderPush,
            true,
            10,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            380,
            CarKey::CommanderPush,
            false,
            11,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("UI_SCREEN: Some(Home) -> Fm");

    // 4. Back to Home, insert second USB bundle, dismiss via Back, immediately spin +1 (Stop 1 ->
    //    Stop 2 = Maps) + Push -> must enter Maps cleanly!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            420,
            CarKey::Back,
            true,
            12,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            440,
            CarKey::Back,
            false,
            13,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("UI_SCREEN: Some(Fm) -> Home");

    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::UsbBundle(sample_bundle("sha256-walkup-2"))),
        AckStatus::Ok,
        &mut events,
    );
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            520,
            CarKey::Back,
            true,
            14,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            540,
            CarKey::Back,
            false,
            15,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            560,
            RotaryId::Commander,
            1,
            16,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    // Space past `BUTTON_DEBOUNCE_MS` (40 ms) before sending the next `CommanderPush`.
    thread::sleep(Duration::from_millis(120));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            600,
            CarKey::CommanderPush,
            true,
            17,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            620,
            CarKey::CommanderPush,
            false,
            18,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_log_contains("UI_SCREEN: Some(Home) -> Maps");
    assert!(!injector.read_state().is_drm_failover());
}

fn write_projection_shm_frame(file: &mut fs::File, seq: u32, bgra_pixel: u32) {
    let hdr = ProjectionHeader {
        magic: PROJECTION_MAGIC,
        active: 1,
        frame_seq: seq,
        width: PROJECTION_W as u32,
        height: PROJECTION_H as u32,
        fps_x10: 600,
        provider_kind: 1,
        reserved: [0; 9],
    };
    let mut hdr_bytes = [0u8; PROJECTION_HEADER_BYTES];
    let fields = [
        hdr.magic,
        hdr.active,
        hdr.frame_seq,
        hdr.width,
        hdr.height,
        hdr.fps_x10,
        hdr.provider_kind,
        hdr.reserved[0],
        hdr.reserved[1],
        hdr.reserved[2],
        hdr.reserved[3],
        hdr.reserved[4],
        hdr.reserved[5],
        hdr.reserved[6],
        hdr.reserved[7],
        hdr.reserved[8],
    ];
    for (idx, word) in fields.iter().enumerate() {
        hdr_bytes[idx * 4..(idx + 1) * 4].copy_from_slice(&word.to_le_bytes());
    }
    let px_bytes = bgra_pixel.to_le_bytes();
    let mut row = [0u8; PROJECTION_W * 4];
    for chunk in row.as_chunks_mut::<4>().0 {
        *chunk = px_bytes;
    }
    file.seek(SeekFrom::Start(PROJECTION_HEADER_BYTES as u64))
        .expect("seek proj.shm pixels");
    for _ in 0..PROJECTION_H {
        file.write_all(&row).expect("write proj.shm row");
    }
    file.seek(SeekFrom::Start(0)).expect("seek proj.shm header");
    file.write_all(&hdr_bytes).expect("write proj.shm header");
    file.flush().expect("flush proj.shm");
}

fn read_exact_until_stop(stream: &mut impl Read, buf: &mut [u8], stop: &AtomicBool) -> bool {
    let mut filled = 0usize;
    while filled < buf.len() && !stop.load(Ordering::Acquire) {
        match stream.read(&mut buf[filled..]) {
            Ok(0) => return false,
            Ok(n) => filled += n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::TimedOut
                        | std::io::ErrorKind::Interrupted
                ) => {}
            Err(_) => return false,
        }
    }
    filled == buf.len()
}

#[test]
fn mzd_vm_cprxd_sim_greenlightd_three_process_e2e_loopback() {
    let required = require_real_3proc_test();
    let vm_bin = match find_mzd_vm_bin() {
        Some((p, _)) => p,
        None if required => panic!(
            "MZD_REQUIRE_REAL_3PROC_TEST=1 set, but mzd-vm binary not found ($MZD_VM_BIN, PATH, or sibling mzd-kit)"
        ),
        None => {
            eprintln!("skipping 3-process loopback test (mzd-vm binary absent)");
            return;
        }
    };
    let cprxd_bin = match find_cprxd_sim_bin() {
        Some((p, _)) => p,
        None if required => panic!(
            "MZD_REQUIRE_REAL_3PROC_TEST=1 set, but cprxd binary not found ($CPRXD_SIM_BIN, PATH, or sibling cprxd)"
        ),
        None => {
            eprintln!("skipping 3-process loopback test (cprxd binary absent)");
            return;
        }
    };

    let tmp = TempDirGuard::new("3p");
    let mzd_dir = tmp.path().join("mzd");
    let data_dir = tmp.path().join("data");
    let cprx_dir = tmp.path().join("cprxd");
    fs::create_dir_all(&mzd_dir).unwrap();
    fs::create_dir_all(&data_dir).unwrap();
    fs::create_dir_all(&cprx_dir).unwrap();

    // 0. Bind real `--vpu-sock` stream listener + create `MZD_PROJECTION_SHM` file so synthetic
    //    H.264 Annex-B IDR frames written by real `cprxd --sim` publish real decoded frames into
    //    `greenlightd`'s projection surface (with a test-controlled gate to verify post-IDR reveal!).
    let vpu_sock_path = tmp.path().join("vpu-stream.sock");
    let proj_shm_path = tmp.path().join("carplay-proj.shm");
    {
        let f = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(true)
            .open(&proj_shm_path)
            .expect("create proj.shm");
        f.set_len(PROJECTION_SHM_TOTAL_BYTES as u64)
            .expect("size proj.shm");
    }

    let vpu_listener = UnixListener::bind(&vpu_sock_path).expect("bind vpu-stream.sock");
    vpu_listener
        .set_nonblocking(true)
        .expect("vpu listener nonblocking");
    let vpu_stop = Arc::new(AtomicBool::new(false));
    let vpu_hold_publish = Arc::new(AtomicBool::new(false));
    let vpu_idr_count = Arc::new(AtomicU64::new(0));
    let vpu_stop_bg = Arc::clone(&vpu_stop);
    let vpu_hold_bg = Arc::clone(&vpu_hold_publish);
    let vpu_idr_bg = Arc::clone(&vpu_idr_count);
    let proj_shm_bg = proj_shm_path.clone();
    let vpu_thread = thread::spawn(move || {
        let mut proj_file = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&proj_shm_bg)
            .expect("open proj.shm writer");
        let mut seq = 0u32;
        while !vpu_stop_bg.load(Ordering::Acquire) {
            match vpu_listener.accept() {
                Ok((mut stream, _)) => {
                    // On macOS/BSD, `accept()` inherits `O_NONBLOCK` from `vpu_listener`;
                    // explicitly restore blocking mode so `SO_RCVTIMEO` paces reads cleanly and
                    // two-syscall `[u32_le len][payload]` writes never race with `EAGAIN`.
                    stream.set_nonblocking(false).expect("vpu stream blocking");
                    let _ = stream.set_read_timeout(Some(Duration::from_millis(50)));
                    let mut len_buf = [0u8; 4];
                    while !vpu_stop_bg.load(Ordering::Acquire) {
                        if !read_exact_until_stop(&mut stream, &mut len_buf, &vpu_stop_bg) {
                            break;
                        }
                        let len = u32::from_le_bytes(len_buf) as usize;
                        assert!(
                            (8..=1024 * 1024).contains(&len),
                            "unexpected VPU H.264 frame length: {len}"
                        );
                        let mut payload = vec![0u8; len];
                        if !read_exact_until_stop(&mut stream, &mut payload, &vpu_stop_bg) {
                            break;
                        }
                        assert_eq!(
                            &payload[..4],
                            &[0, 0, 0, 1],
                            "expected Annex-B H.264 start code on --vpu-sock"
                        );
                        vpu_idr_bg.fetch_add(1, Ordering::SeqCst);
                        while vpu_hold_bg.load(Ordering::Acquire)
                            && !vpu_stop_bg.load(Ordering::Acquire)
                        {
                            thread::sleep(Duration::from_millis(10));
                        }
                        if vpu_stop_bg.load(Ordering::Acquire) {
                            break;
                        }
                        seq = seq.saturating_add(1);
                        let color = if seq % 2 == 1 {
                            0xFF20_70C0
                        } else {
                            0xFF30_A060
                        };
                        write_projection_shm_frame(&mut proj_file, seq, color);
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(10));
                }
                Err(_) => break,
            }
        }
    });

    // 1. Spawn Process 1: real `mzd-vm 0.4.2` (interactive stdin kept open), then put it into
    //    real Door-Open Stealth Pre-Wake (`acc off` + `door-wake`) BEFORE `greenlightd` boots!
    let mut vm_cmd = Command::new(&vm_bin);
    vm_cmd
        .args(["run", "--run-dir"])
        .arg(&mzd_dir)
        .arg("--data-dir")
        .arg(&data_dir)
        .args(["--guest-id", "greenlight", "--interactive"])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let mut vm_guard = ChildGuard::spawn_in_process_group(&mut vm_cmd).expect("spawn real mzd-vm");
    let vm_stdin = vm_guard.child.stdin.take();

    let mut injector = MzdGuestClient::new(&mzd_dir);
    assert!(
        injector.connect_with_wait(Duration::from_secs(4)),
        "failed to connect injector to real mzd-vm under {}",
        mzd_dir.display()
    );
    let mut events = Vec::new();
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Acc {
            on: false,
            ignition: IgnitionState::Off,
        }),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::DoorUnlockWake),
        AckStatus::Ok,
        &mut events,
    );
    let prewake_snap = injector.read_state();
    assert!(!prewake_snap.is_acc_on(), "expected ACC=OFF in pre-wake");
    assert!(
        prewake_snap.has_flag(MzdFlags::STEALTH_DARK),
        "expected STEALTH_DARK flag set after door-wake"
    );

    // 2. Spawn Process 2: real `cprxd --sim v0.4.2` with `--start-audio-output-unready` & `--vpu-sock`.
    let cprxd_log_path = tmp.path().join("cprxd.log");
    let cprxd_log_file = fs::File::create(&cprxd_log_path).expect("create cprxd.log");
    let mut cprxd_cmd = Command::new(&cprxd_bin);
    cprxd_cmd
        .args(["--sim", "--run-dir"])
        .arg(&cprx_dir)
        .arg("--vpu-sock")
        .arg(&vpu_sock_path)
        .arg("--start-audio-output-unready")
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::from(cprxd_log_file));
    let mut cprxd_guard =
        ChildGuard::spawn_in_process_group(&mut cprxd_cmd).expect("spawn real cprxd --sim");
    let mut cprxd_stdin = cprxd_guard.child.stdin.take().expect("cprxd stdin");

    let cprx_ctl_sock = cprx_dir.join("control.sock");
    let cprx_hid_sock = cprx_dir.join("hid.sock");
    let wait_sock_dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < wait_sock_dl && (!cprx_ctl_sock.exists() || !cprx_hid_sock.exists()) {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        cprx_ctl_sock.exists() && cprx_hid_sock.exists(),
        "real cprxd --sim did not bind control.sock & hid.sock in time"
    );

    // Passive read-only observer on real `cprxd --sim`'s `control.sock` to assert exact wire
    // `ModesChanged` transitions emitted by `cprxd --sim` (`MAX_CONTROL_CLIENTS = 4`).
    let obs_events: Arc<Mutex<Vec<ContinuityEvent>>> = Arc::new(Mutex::new(Vec::new()));
    let obs_stop = Arc::new(AtomicBool::new(false));
    let obs_events_bg = Arc::clone(&obs_events);
    let obs_stop_bg = Arc::clone(&obs_stop);
    let obs_sock = cprx_ctl_sock.clone();
    let obs_thread = thread::spawn(move || {
        let mut conn =
            ContinuityUnixConn::connect(&obs_sock).expect("connect observer control.sock");
        let _ = conn.set_read_timeout(Some(Duration::from_millis(50)));
        while !obs_stop_bg.load(Ordering::Acquire) {
            match conn.recv() {
                Ok(Some(env)) => {
                    if let ContinuityMessage::Event(ev) = env.body
                        && let Ok(mut guard) = obs_events_bg.lock()
                    {
                        guard.push(ev);
                    }
                }
                Ok(None) => break,
                Err(_) => {}
            }
        }
    });

    // 3. Spawn Process 3: real `greenlightd --cmu --exit-on-shutdown` with lazy Take Screen = 1 s!
    let gl_log_path = tmp.path().join("greenlightd.log");
    let gl_log_out = fs::File::create(&gl_log_path).expect("create greenlightd.log");
    let gl_log_err = gl_log_out.try_clone().expect("clone greenlightd.log");
    let mut gl_cmd = Command::new(env!("CARGO_BIN_EXE_greenlightd"));
    gl_cmd
        .args(["--cmu", "--exit-on-shutdown"])
        .env("MZD_RUN_DIR", &mzd_dir)
        .env("MZD_GUEST_ID", "greenlight")
        .env("MZD_GUEST_DIR", &data_dir)
        .env("MZD_DRM_DEVICE", "virtual:800x480@60")
        .env("MZD_SIM_DISPLAY_SHM", mzd_dir.join(DISPLAY_SHM_FILE))
        .env("CPRX_RUN_DIR", &cprx_dir)
        .env("MZD_PROJECTION_SHM", &proj_shm_path)
        .env("GREENLIGHT_LAZY_TAKE_SCREEN_SECS", "1")
        .stdout(Stdio::from(gl_log_out))
        .stderr(Stdio::from(gl_log_err));
    let mut gl_guard =
        ChildGuard::spawn_in_process_group(&mut gl_cmd).expect("spawn real greenlightd");

    let wait_file_contains = |path: &Path, needle: &str, timeout: Duration| {
        let dl = Instant::now() + timeout;
        while Instant::now() < dl {
            if let Ok(txt) = fs::read_to_string(path)
                && txt.contains(needle)
            {
                return txt;
            }
            thread::sleep(Duration::from_millis(20));
        }
        let txt = fs::read_to_string(path).unwrap_or_default();
        panic!(
            "timed out waiting for {needle:?} in {}:\n{txt}",
            path.display()
        );
    };

    let wait_obs_screen_owner = |target: Entity, min_idx: usize, timeout: Duration| -> usize {
        let dl = Instant::now() + timeout;
        while Instant::now() < dl {
            if let Ok(guard) = obs_events.lock() {
                for (i, ev) in guard.iter().enumerate().skip(min_idx) {
                    if let ContinuityEvent::ModesChanged { snapshot } = ev
                        && snapshot.carplay_connected
                        && snapshot.screen_owner == target
                        && snapshot.screen_permanent_owner == target
                    {
                        return i + 1;
                    }
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        let dump = obs_events
            .lock()
            .map(|g| format!("{:?}", &g[min_idx.min(g.len())..]))
            .unwrap_or_default();
        panic!(
            "timed out waiting for cprxd --sim ModesChanged screen_owner={target:?}, got: {dump}"
        );
    };

    // Wait for `greenlightd` to signal GUEST_READY under Stealth Pre-Wake!
    let ready_dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < ready_dl && !injector.read_state().is_guest_ready() {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        injector.read_state().is_guest_ready(),
        "greenlightd did not signal GUEST_READY under mzd-vm"
    );

    // Phase 1: Pre-ACC Stealth Pre-Wake -> `set_audio_output_ready(false)` received by real cprxd,
    //          then ACC-On -> `set_audio_output_ready(true)` received by real cprxd!
    wait_file_contains(
        &cprxd_log_path,
        "AUDIO_OUTPUT_READY: sim=true ready=false",
        Duration::from_secs(4),
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Acc {
            on: true,
            ignition: IgnitionState::Run,
        }),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &cprxd_log_path,
        "AUDIO_OUTPUT_READY: sim=true ready=true",
        Duration::from_secs(4),
    );

    // Phase 2: Live CarPlay attach + Route Guidance + real SOCK_DGRAM HID (`hid_err=0`)!
    writeln!(cprxd_stdin, "attach \"Test iPhone\" 02:00:00:00:00:01").unwrap();
    cprxd_stdin.flush().unwrap();
    let idr1_dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < idr1_dl && vpu_idr_count.load(Ordering::SeqCst) < 1 {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        vpu_idr_count.load(Ordering::SeqCst) >= 1,
        "expected real cprxd --sim to write first H.264 IDR on --vpu-sock"
    );
    wait_file_contains(&gl_log_path, "-> CarPlay (", Duration::from_secs(4));

    writeln!(
        cprxd_stdin,
        "route-guidance active left 250 \"Main St\" --speed-limit 50"
    )
    .unwrap();
    cprxd_stdin.flush().unwrap();
    wait_file_contains(
        &gl_log_path,
        "HUD_NAV_FWD: state=Active maneuver=Left dist_m=250 road=\"Main St\" speed_limit_kph=Some(50)",
        Duration::from_secs(4),
    );

    // Inject real touch + rotary through mzd-vm -> greenlightd -> real cprxd --sim hid.sock!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::touch(
            1_000,
            0,
            InputPhase::Down,
            240,
            200,
            1,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::touch(
            1_016,
            0,
            InputPhase::Up,
            240,
            200,
            2,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::rotary(
            1_032,
            RotaryId::Commander,
            1,
            3,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(&cprxd_log_path, "HID_FIRST_TOUCH", Duration::from_secs(4));
    let cprxd_txt = wait_file_contains(&cprxd_log_path, "HID_FIRST_KNOB", Duration::from_secs(4));
    assert!(
        !cprxd_txt.contains("HID_PARSE_ERR"),
        "expected 0 HID_PARSE_ERR in real cprxd --sim log:\n{cprxd_txt}"
    );

    // Phase 2b: Real 3-process Clock Sync (`cprxd --sim` Phone Time -> `mzd-vm 0.4.2` GNSS
    //           `EvtTimeObservation` promote -> GNSS invalidate fallback to Phone; zero host clock
    //           or `/dev/rtc0` mutation!).
    writeln!(cprxd_stdin, "time 1765315200000 -360 0").unwrap();
    cprxd_stdin.flush().unwrap();
    wait_file_contains(
        &gl_log_path,
        "GREENLIGHT_CLOCK_SYNC: state=selected source=phone transport=iap2_device_time",
        Duration::from_secs(4),
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::TimeObservation(TimeObservation {
            source: TimeSource::Gnss,
            valid: true,
            observed_mono_ms: 0,
            utc_ms: Some(1_765_315_205_000),
            utc_offset_min: None,
            dst_offset_min: None,
            uncertainty_ms: Some(50),
        })),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "GREENLIGHT_CLOCK_SYNC: state=selected source=gnss ",
        Duration::from_secs(4),
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::TimeObservation(TimeObservation::invalid(
            TimeSource::Gnss,
            0,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    let gl_clock_log = wait_file_contains(&gl_log_path, "hw_sink=false", Duration::from_secs(4));
    let phone_reselect_dl = Instant::now() + Duration::from_secs(4);
    let mut gl_clock_final = gl_clock_log;
    while Instant::now() < phone_reselect_dl
        && gl_clock_final
            .matches("GREENLIGHT_CLOCK_SYNC: state=selected source=phone ")
            .count()
            < 2
    {
        thread::sleep(Duration::from_millis(20));
        gl_clock_final = fs::read_to_string(&gl_log_path).unwrap_or_default();
    }
    assert!(
        gl_clock_final
            .matches("GREENLIGHT_CLOCK_SYNC: state=selected source=phone ")
            .count()
            >= 2,
        "expected greenlightd to fall back from invalidated GNSS to Phone time:\n{gl_clock_final}"
    );
    assert!(
        !gl_clock_final.contains("action=set_system_clock")
            && !gl_clock_final.contains("action=rtc_write"),
        "simulator must NEVER mutate host CLOCK_REALTIME or /dev/rtc0:\n{gl_clock_final}"
    );

    // Phase 2c: Real 3-process `EvtGnssFix -> LocationControl -> SendLocation` E2E (`cprxd#3`):
    //           1. Inactive gating (zero TX before iOS `0xFFFA`)
    //           2. Selective mask `gga rmc` (`$GNGGA`/`$GNRMC` -> `$GPGGA`/`$GPRMC`, omitting `$GPHDT`)
    //           3. Full mask `gga+rmc+hdt` (synthesizes `$GPHDT` from `heading_mdeg`)
    //           4. Void-fix fail-closed rejection (quality=0 / Void RMC never forwarded)
    //           5. `location off` re-gating (zero TX leaks after iOS `0xFFFC`)
    let wait_obs_night_mode_ack = |expected: bool, min_idx: usize, timeout: Duration| -> usize {
        let dl = Instant::now() + timeout;
        while Instant::now() < dl {
            if let Ok(guard) = obs_events.lock() {
                for (i, ev) in guard.iter().enumerate().skip(min_idx) {
                    if matches!(ev, ContinuityEvent::NightModeAck { enabled } if *enabled == expected)
                    {
                        return i + 1;
                    }
                }
            }
            thread::sleep(Duration::from_millis(15));
        }
        let dump = obs_events
            .lock()
            .map(|g| format!("{:?}", &g[min_idx.min(g.len())..]))
            .unwrap_or_default();
        panic!("timed out waiting for cprxd --sim NightModeAck(enabled={expected}), got: {dump}");
    };

    // Causal 3-process FIFO barrier (`mzd-vm -> greenlightd -> cprxd --sim -> observer`):
    // toggling night mode after a `GNSS_FIX_STATE` log guarantees `greenlightd` has drained
    // `outbox_continuity` and `cprxd --sim` has processed every prior byte on `control.sock`.
    let night_barrier =
        |injector: &mut MzdGuestClient, events: &mut Vec<HalEvent>, enabled: bool| {
            let mark = obs_events.lock().map(|g| g.len()).unwrap_or(0);
            send_cmd_expect_ack(
                injector,
                HalCommand::SimInject(SimInject::Illumination {
                    night_mode: enabled,
                    dimmer_level: if enabled { 10 } else { 100 },
                }),
                AckStatus::Ok,
                events,
            );
            let _ = wait_obs_night_mode_ack(enabled, mark, Duration::from_secs(4));
        };

    let valid_gngga =
        format_nmea_sentence("GNGGA,123519.00,4304.4820,N,08924.0720,W,1,09,0.9,266.0,M,-34.0,M,,")
            .trim_end_matches(['\r', '\n'])
            .to_string();
    let valid_gnrmc = format_nmea_sentence(
        "GNRMC,123519.00,A,4304.4820,N,08924.0720,W,012.5,180.5,231226,003.1,W,A",
    )
    .trim_end_matches(['\r', '\n'])
    .to_string();
    let valid_gnss_fix = GnssFixObservation {
        observed_mono_ms: 0,
        utc_ms: Some(1_765_315_210_000),
        fix_quality: GnssFixQuality::Gps,
        satellites: 9,
        lat_e7: Some(430_747_000),
        lon_e7: Some(-894_012_000),
        alt_mm: Some(266_000),
        geoid_sep_mm: Some(-34_000),
        speed_cm_s: Some(643),
        heading_mdeg: Some(180_500),
        hdop_e2: Some(90),
        nmea_sentences: vec![valid_gngga, valid_gnrmc],
    };

    let void_gngga = format_nmea_sentence("GNGGA,123520.00,,,,,0,00,99.99,,,,,,")
        .trim_end_matches(['\r', '\n'])
        .to_string();
    let void_gnrmc = format_nmea_sentence("GNRMC,123520.00,V,,,,,,,231226,,,N")
        .trim_end_matches(['\r', '\n'])
        .to_string();
    let void_gnss_fix = GnssFixObservation {
        observed_mono_ms: 0,
        utc_ms: Some(1_765_315_211_000),
        fix_quality: GnssFixQuality::Invalid,
        satellites: 0,
        lat_e7: None,
        lon_e7: None,
        alt_mm: None,
        geoid_sep_mm: None,
        speed_cm_s: None,
        heading_mdeg: None,
        hdop_e2: Some(9_999),
        nmea_sentences: vec![void_gngga, void_gnrmc],
    };

    // Step 1: Inactive gating before iOS `0xFFFA` (`location on`).
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::GnssFix(valid_gnss_fix.clone())),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "GNSS_FIX_STATE: locked=true quality=Gps sats=9 nmea=2",
        Duration::from_secs(4),
    );
    night_barrier(&mut injector, &mut events, true);
    let cprxd_s1 = fs::read_to_string(&cprxd_log_path).unwrap_or_default();
    assert!(
        !cprxd_s1.contains("LOCATION_TX_ACTIVE")
            && !cprxd_s1.contains("SIM_LOCATION_TX")
            && !cprxd_s1.contains("LOCATION_TX_ERR"),
        "expected zero location TX/err before iOS StartLocationInformation:\n{cprxd_s1}"
    );

    // Step 2: Selective mask `gga rmc` + `$GNGGA`/`$GNRMC` -> `$GPGGA`/`$GPRMC` normalization
    //         (strictly omitting `$GPHDT` per active mask).
    writeln!(cprxd_stdin, "location on gga rmc").unwrap();
    cprxd_stdin.flush().unwrap();
    wait_file_contains(
        &gl_log_path,
        "CARPLAY_LOCATION_CONTROL: active=true gpgga=true gprmc=true gpvtg=false gphdt=false",
        Duration::from_secs(4),
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::GnssFix(valid_gnss_fix.clone())),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &cprxd_log_path,
        "LOCATION_TX_ACTIVE: sim=true source=ipc sentences=2 kinds=GPGGA,GPRMC",
        Duration::from_secs(4),
    );
    let cprxd_s2 = wait_file_contains(
        &cprxd_log_path,
        "SIM_LOCATION_TX: source=ipc sentences=2 kinds=GPGGA,GPRMC total_batches=1 total_sentences=2",
        Duration::from_secs(4),
    );
    let step2_tx_at = Instant::now();
    assert!(
        !cprxd_s2.contains("LOCATION_TX_ERR"),
        "expected zero LOCATION_TX_ERR in Step 2:\n{cprxd_s2}"
    );

    // Step 3: Full mask `gga+rmc+hdt` + synthesized `$GPHDT` from `heading_mdeg: Some(180_500)`.
    writeln!(cprxd_stdin, "location on").unwrap();
    cprxd_stdin.flush().unwrap();
    wait_file_contains(
        &gl_log_path,
        "CARPLAY_LOCATION_CONTROL: active=true gpgga=true gprmc=true gpvtg=false gphdt=true",
        Duration::from_secs(4),
    );
    // Respect `cprxd`'s 500 ms per-kind TX rate window so all three kinds (`GPGGA,GPRMC,GPHDT`)
    // are due in the same batch.
    if let Some(rem) = Duration::from_millis(550).checked_sub(step2_tx_at.elapsed()) {
        thread::sleep(rem);
    }
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::GnssFix(valid_gnss_fix.clone())),
        AckStatus::Ok,
        &mut events,
    );
    let cprxd_s3 = wait_file_contains(
        &cprxd_log_path,
        "SIM_LOCATION_TX: source=ipc sentences=3 kinds=GPGGA,GPRMC,GPHDT total_batches=2 total_sentences=5",
        Duration::from_secs(4),
    );
    let step3_tx_at = Instant::now();
    assert!(
        !cprxd_s3.contains("LOCATION_TX_ERR"),
        "expected zero LOCATION_TX_ERR in Step 3:\n{cprxd_s3}"
    );

    // Step 4: Void-fix fail-closed rejection (wait past 500 ms rate window so a leaked void fix
    //         could never be masked by `cprxd`'s rate limiter).
    if let Some(rem) = Duration::from_millis(550).checked_sub(step3_tx_at.elapsed()) {
        thread::sleep(rem);
    }
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::GnssFix(void_gnss_fix)),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "GNSS_FIX_STATE: locked=false",
        Duration::from_secs(4),
    );
    night_barrier(&mut injector, &mut events, false);
    let cprxd_s4 = fs::read_to_string(&cprxd_log_path).unwrap_or_default();
    assert_eq!(
        cprxd_s4.matches("SIM_LOCATION_TX:").count(),
        2,
        "void GNSS fix must NOT increase SIM_LOCATION_TX count:\n{cprxd_s4}"
    );
    assert!(
        !cprxd_s4.contains("LOCATION_TX_ERR"),
        "expected zero LOCATION_TX_ERR in Step 4:\n{cprxd_s4}"
    );

    // Step 5: `location off` (`0xFFFC`) re-gating — fresh valid fix re-locks GNSS in greenlightd
    //         without leaking any location TX to `cprxd`.
    writeln!(cprxd_stdin, "location off").unwrap();
    cprxd_stdin.flush().unwrap();
    wait_file_contains(
        &gl_log_path,
        "CARPLAY_LOCATION_CONTROL: active=false gpgga=false gprmc=false gpvtg=false gphdt=false",
        Duration::from_secs(4),
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::GnssFix(valid_gnss_fix)),
        AckStatus::Ok,
        &mut events,
    );
    let relock_dl = Instant::now() + Duration::from_secs(4);
    let mut gl_relock = fs::read_to_string(&gl_log_path).unwrap_or_default();
    while Instant::now() < relock_dl
        && gl_relock
            .matches("GNSS_FIX_STATE: locked=true quality=Gps sats=9 nmea=2")
            .count()
            < 2
    {
        thread::sleep(Duration::from_millis(15));
        gl_relock = fs::read_to_string(&gl_log_path).unwrap_or_default();
    }
    assert!(
        gl_relock
            .matches("GNSS_FIX_STATE: locked=true quality=Gps sats=9 nmea=2")
            .count()
            >= 2,
        "expected GNSS_FIX_STATE: locked=true re-acquisition in Step 5:\n{gl_relock}"
    );
    // Flush greenlightd -> cprxd FIFO and restore day illumination for Phase 3.
    night_barrier(&mut injector, &mut events, true);
    night_barrier(&mut injector, &mut events, false);
    let cprxd_s5 = fs::read_to_string(&cprxd_log_path).unwrap_or_default();
    assert_eq!(
        cprxd_s5.matches("SIM_LOCATION_TX:").count(),
        2,
        "post-location-off valid GNSS fix must NOT leak into SIM_LOCATION_TX:\n{cprxd_s5}"
    );
    assert!(
        !cprxd_s5.contains("LOCATION_TX_ERR"),
        "expected zero LOCATION_TX_ERR in Step 5:\n{cprxd_s5}"
    );

    // Phase 2d: Real 3-process `SimInject::VehicleWarnings` (`0x0022`) -> Critical Warning modal
    //           takeover over live CarPlay, 1-push `OK` dismiss with zero CarPlay drop, and clean
    //           CAN clear back to 0 active warnings!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::VehicleWarnings(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
            ..Default::default()
        })),
        AckStatus::Ok,
        &mut events,
    );
    let gl_warn_open = wait_file_contains(
        &gl_log_path,
        "MZD_VEHICLE_WARNINGS: active=2 mask=0x201 critical_modal=true",
        Duration::from_secs(4),
    );
    assert!(
        !gl_warn_open.contains("UI_SCREEN: Some(CarPlay) ->"),
        "Critical warning modal over live CarPlay must NOT drop or leave CarPlay screen:\n{gl_warn_open}"
    );
    // Commander Push hits default-focused `OK` (idx 0): dismisses modal cleanly & returns to live CarPlay!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            1_800,
            CarKey::CommanderPush,
            true,
            8,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            1_820,
            CarKey::CommanderPush,
            false,
            9,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    let gl_warn_acked = wait_file_contains(
        &gl_log_path,
        "MZD_VEHICLE_WARNINGS: active=2 mask=0x201 critical_modal=false",
        Duration::from_secs(4),
    );
    assert!(
        !gl_warn_acked.contains("UI_SCREEN: Some(CarPlay) ->"),
        "Dismissing Critical warning modal via OK must stay in live CarPlay with 0 screen drop:\n{gl_warn_acked}"
    );
    // Clear both warnings on CAN -> `greenlightd` transitions cleanly back to 0 active warnings.
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::VehicleWarnings(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: 0,
            ..Default::default()
        })),
        AckStatus::Ok,
        &mut events,
    );
    let gl_warn_clear1 = wait_file_contains(
        &gl_log_path,
        "MZD_VEHICLE_WARNINGS: active=0 mask=0x0 critical_modal=false",
        Duration::from_secs(4),
    );
    let clear_count_before_0120 = gl_warn_clear1
        .matches("MZD_VEHICLE_WARNINGS: active=0 mask=0x0 critical_modal=false")
        .count();

    // Non-HEV `0x0120` indirect TPMS (`EvtSafetyAndAdas`, `SAFETY_VALID_TPMS`):
    // `tpms_display=1` -> `Tpms` (`0x200`), `tpms_display=2` -> `TpmsMalfunction` (`0x400`),
    // neither pops a Critical modal over live CarPlay, and clearing returns cleanly to `active=0`.
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::SafetyAndAdas(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 1,
            tpms_lamp: 1,
            ..Default::default()
        })),
        AckStatus::Ok,
        &mut events,
    );
    let gl_tpms_low = wait_file_contains(
        &gl_log_path,
        "MZD_VEHICLE_WARNINGS: active=1 mask=0x200 critical_modal=false",
        Duration::from_secs(4),
    );
    assert!(
        !gl_tpms_low.contains("UI_SCREEN: Some(CarPlay) ->"),
        "0x0120 Low Tire Pressure must stay quiet in live CarPlay:\n{gl_tpms_low}"
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::SafetyAndAdas(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 2,
            tpms_lamp: 2,
            ..Default::default()
        })),
        AckStatus::Ok,
        &mut events,
    );
    let gl_tpms_malf = wait_file_contains(
        &gl_log_path,
        "MZD_VEHICLE_WARNINGS: active=1 mask=0x400 critical_modal=false",
        Duration::from_secs(4),
    );
    assert!(
        !gl_tpms_malf.contains("UI_SCREEN: Some(CarPlay) ->"),
        "0x0120 TPMS System Malfunction must stay quiet in live CarPlay:\n{gl_tpms_malf}"
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::SafetyAndAdas(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 0,
            tpms_lamp: 0,
            tpms_buzzer: 0,
            ..Default::default()
        })),
        AckStatus::Ok,
        &mut events,
    );
    let dl_clear = Instant::now() + Duration::from_secs(4);
    let mut cleared_0120 = false;
    while Instant::now() < dl_clear {
        let txt = fs::read_to_string(&gl_log_path).unwrap_or_default();
        if txt
            .matches("MZD_VEHICLE_WARNINGS: active=0 mask=0x0 critical_modal=false")
            .count()
            > clear_count_before_0120
        {
            cleared_0120 = true;
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        cleared_0120,
        "timed out waiting for 0x0120 TPMS clear back to active=0 in {}:\n{}",
        gl_log_path.display(),
        fs::read_to_string(&gl_log_path).unwrap_or_default()
    );

    // Phase 3: Lazy `Take Screen` idle timeout (`GREENLIGHT_LAZY_TAKE_SCREEN_SECS=1`) -> real
    //          `Take(Accessory)` on `cprxd --sim`, then return to CarPlay -> real `Take(Controller)`
    //          + fresh IDR over `--vpu-sock` clearing post-IDR reveal gate cleanly!
    let obs_mark_away = obs_events.lock().map(|g| g.len()).unwrap_or(0);
    // Tap Favorites (default ToggleCarPlayGreenlight) to leave CarPlay -> Home (hot Screen TCP
    // initially; lazy Take Screen fires after 1 s continuous idle).
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            2_000,
            CarKey::Favorites,
            true,
            10,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            2_020,
            CarKey::Favorites,
            false,
            11,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "UI_SCREEN: Some(CarPlay) -> Home",
        Duration::from_secs(4),
    );
    // Verify lazy Take Screen does NOT fire prematurely before the 1 s threshold.
    thread::sleep(Duration::from_millis(150));
    let gl_early = fs::read_to_string(&gl_log_path).unwrap_or_default();
    assert!(
        !gl_early.contains("CARPLAY_LAZY_TAKE_SCREEN: action=take_accessory"),
        "lazy Take Screen fired prematurely before 1 s threshold:\n{gl_early}"
    );

    // After >= 1 s continuous idle on Home, greenlightd emits Take(Accessory) and real cprxd --sim
    // broadcasts ModesChanged { screen_owner: Accessory, screen_permanent_owner: Accessory }!
    wait_file_contains(
        &gl_log_path,
        "CARPLAY_LAZY_TAKE_SCREEN: action=take_accessory",
        Duration::from_secs(4),
    );
    let obs_mark_taken =
        wait_obs_screen_owner(Entity::Accessory, obs_mark_away, Duration::from_secs(4));

    // Hold publishing IDR #2 to proj.shm briefly so we verify post-IDR reveal gate holds cleanly
    // until the fresh IDR arrives, and immediately releases once published!
    vpu_hold_publish.store(true, Ordering::SeqCst);
    let idr_before_reclaim = vpu_idr_count.load(Ordering::SeqCst);
    thread::sleep(Duration::from_millis(60));
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            4_000,
            CarKey::Favorites,
            true,
            12,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Input(MzdInputEvent::button(
            4_020,
            CarKey::Favorites,
            false,
            13,
        ))),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "CARPLAY_POST_IDR_REVEAL: status=armed",
        Duration::from_secs(4),
    );
    let _ = wait_obs_screen_owner(Entity::Controller, obs_mark_taken, Duration::from_secs(4));
    let idr2_dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < idr2_dl && vpu_idr_count.load(Ordering::SeqCst) <= idr_before_reclaim {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        vpu_idr_count.load(Ordering::SeqCst) > idr_before_reclaim,
        "expected fresh H.264 IDR on --vpu-sock after Take(Controller) + RequestKeyframe"
    );
    thread::sleep(Duration::from_millis(150));
    let gl_gated = fs::read_to_string(&gl_log_path).unwrap_or_default();
    assert!(
        !gl_gated.contains("CARPLAY_POST_IDR_REVEAL: status=fresh_frame"),
        "post-IDR reveal gate must stay held while only stale pre-take frame is present:\n{gl_gated}"
    );
    // Release fresh IDR #2 into proj.shm -> reveal gate clears immediately into CarPlay!
    vpu_hold_publish.store(false, Ordering::SeqCst);
    wait_file_contains(
        &gl_log_path,
        "CARPLAY_POST_IDR_REVEAL: status=fresh_frame",
        Duration::from_secs(4),
    );
    let gl_post_reveal = wait_file_contains(
        &gl_log_path,
        "UI_SCREEN: Some(Home) -> CarPlay",
        Duration::from_secs(4),
    );
    assert!(
        gl_post_reveal
            .matches("UI_SCREEN: Some(Home) -> CarPlay")
            .count()
            >= 2,
        "expected second Home -> CarPlay transition after post-IDR reveal:\n{gl_post_reveal}"
    );

    // Phase 4: FMVSS 111 Reverse engage/disengage preemption (`camera.shm`, zero L1 failover)
    //          during active CarPlay + clean ACC-Off shutdown!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: true,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "UI_SCREEN: Some(CarPlay) -> Reverse",
        Duration::from_secs(4),
    );
    assert!(injector.read_state().is_reverse());
    assert!(
        !injector.read_state().is_drm_failover(),
        "Reverse preemption during CarPlay must stay in Guest Kodo Reverse (zero L1 failover)"
    );
    let cam_shm_path = mzd_dir.join(CAM_SHM_FILE);
    let cam_dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < cam_dl && !cam_shm_path.exists() {
        thread::sleep(Duration::from_millis(15));
    }
    assert!(
        cam_shm_path.exists(),
        "expected live camera.shm published by mzd-vm during Reverse"
    );

    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Reverse {
            engaged: false,
            source: ReverseSource::Sim,
        }),
        AckStatus::Ok,
        &mut events,
    );
    wait_file_contains(
        &gl_log_path,
        "UI_SCREEN: Some(Reverse) -> CarPlay",
        Duration::from_secs(4),
    );
    assert!(!injector.read_state().is_reverse());
    assert!(!injector.read_state().is_drm_failover());

    // Clean ACC-Off shutdown -> greenlightd disconnects CarPlay, sets audio_output_ready=false,
    // flushes storage, sends PowerdownReady, and exits 0!
    send_cmd_expect_ack(
        &mut injector,
        HalCommand::SimInject(SimInject::Acc {
            on: false,
            ignition: IgnitionState::Off,
        }),
        AckStatus::Ok,
        &mut events,
    );
    let exit_dl = Instant::now() + Duration::from_secs(4);
    let mut gl_status = None;
    while Instant::now() < exit_dl {
        if let Ok(Some(st)) = gl_guard.child.try_wait() {
            gl_status = Some(st);
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        gl_status.is_some_and(|s| s.success()),
        "greenlightd --exit-on-shutdown did not exit 0 on ACC-Off: {gl_status:?}\n{}",
        fs::read_to_string(&gl_log_path).unwrap_or_default()
    );
    wait_file_contains(
        &cprxd_log_path,
        "SESSION_DISCONNECTED",
        Duration::from_secs(3),
    );

    // Cleanly stop observer, VPU listener, cprxd --sim, and interactive mzd-vm.
    obs_stop.store(true, Ordering::SeqCst);
    vpu_stop.store(true, Ordering::SeqCst);
    let _ = writeln!(cprxd_stdin, "quit");
    let _ = cprxd_stdin.flush();
    drop(cprxd_stdin);
    drop(vm_stdin);
    let _ = obs_thread.join();
    let _ = vpu_thread.join();
    drop(gl_guard);
    drop(cprxd_guard);
    drop(vm_guard);

    // Phase 4b: Verify fail-closed `mzd-vm run --script ... --exit-after-script` emits `MZD_VM_OK:`
    //           with real `greenlightd --cmu --exit-on-shutdown` on ACC-Off shutdown!
    let mzd_dir2 = tmp.path().join("mzd-script");
    let data_dir2 = tmp.path().join("data-script");
    let script_path = tmp.path().join("shutdown.script");
    fs::write(
        &script_path,
        "wait-ready 5000\nreverse on\nsleep 150\nreverse off\nsleep 150\nacc off\n",
    )
    .expect("write mzd-vm script");
    let out = Command::new(&vm_bin)
        .args(["run", "--run-dir"])
        .arg(&mzd_dir2)
        .arg("--data-dir")
        .arg(&data_dir2)
        .args(["--guest-id", "greenlight", "--script"])
        .arg(&script_path)
        .args(["--exit-after-script", "--"])
        .arg(env!("CARGO_BIN_EXE_greenlightd"))
        .args(["--cmu", "--exit-on-shutdown"])
        .env("CPRX_RUN_DIR", tmp.path().join("cprxd-unused"))
        .output()
        .expect("run mzd-vm --script --exit-after-script");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success() && stdout.contains("MZD_VM_OK:"),
        "expected mzd-vm --exit-after-script exit 0 + MZD_VM_OK:\nstatus={:?}\nstdout={stdout}\nstderr={stderr}",
        out.status
    );
}
