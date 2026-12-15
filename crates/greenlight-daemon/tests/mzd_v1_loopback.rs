// SPDX-License-Identifier: GPL-3.0-or-later
//! Fast (`< 5 s`) Fork A / B / C loopback integration suite for `greenlightd` against `mzd-kit` v1
//! (`mzd-protocol 0.4.0` + `mzd-vm`) and `cprxd` `IPC_V1`:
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
    ContinuityUnixConn,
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
    GUEST_CAP_BOOT_UI, GUEST_CAP_REVERSE_RENDER, GuestStorageBacking, GuestStorageInfo,
    HAL_SOCK_FILE, HEALTHY_FILE, HalAck, HalCommand, HalEvent, HalFrame, HalHello, HalServer,
    INPUT_SOCK_FILE, IgnitionState, InputServer, MzdFlags, MzdInputEvent, ReverseSource, RotaryId,
    STATE_SHM_FILE, SimInject, StateShmWriter, StateSnapshot, UsbBundleInfo, VehicleGear,
    VehicleRegion, VehicleSettingDescriptor, VehicleSettingKey, VehicleSettingValue, VideoStandard,
    VolumeEventOrigin, VolumeUiEvent,
};
use std::fs;
use std::os::unix::net::{UnixDatagram, UnixListener};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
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

fn find_mzd_vm_bin() -> Option<(PathBuf, bool)> {
    if let Some(p) = std::env::var_os("MZD_VM_BIN").filter(|v| !v.is_empty()) {
        return Some((PathBuf::from(p), true));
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
    let Some((vm_bin, explicit_env)) = find_mzd_vm_bin() else {
        eprintln!(
            "skipping live mzd-vm loopback (MZD_VM_BIN not set and host-native sibling mzd-vm absent)"
        );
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
        Err(e) if !explicit_env && e.raw_os_error() == Some(libc::ENOEXEC) => {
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
fn action_band_xrgb_stats(pixels: &[u32]) -> (f64, f64) {
    let mut sum_luma = 0.0f64;
    let mut nonblack = 0usize;
    let mut total = 0usize;
    for y in 128..356 {
        let row = y * 800;
        if row + 720 > pixels.len() {
            break;
        }
        for &px in &pixels[row + 440..row + 720] {
            let r = ((px >> 16) & 0xff) as f64;
            let g = ((px >> 8) & 0xff) as f64;
            let b = (px & 0xff) as f64;
            let luma = 0.2126 * r + 0.7152 * g + 0.0722 * b;
            sum_luma += luma;
            if luma > 12.0 {
                nonblack += 1;
            }
            total += 1;
        }
    }
    if total == 0 {
        return (0.0, 0.0);
    }
    (
        sum_luma / total as f64,
        (nonblack as f64) * 100.0 / (total as f64),
    )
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
    let Some((vm_bin, explicit_env)) = find_mzd_vm_bin() else {
        eprintln!(
            "skipping live greenlightd+mzd-vm render test (MZD_VM_BIN not set and host-native sibling mzd-vm absent)"
        );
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
        Err(e) if !explicit_env && e.raw_os_error() == Some(libc::ENOEXEC) => {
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
    let Some((vm_bin, explicit_env)) = find_mzd_vm_bin() else {
        eprintln!(
            "skipping live greenlightd Reverse camera.shm + ACC wake test (MZD_VM_BIN not set and host-native sibling mzd-vm absent)"
        );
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
        Err(e) if !explicit_env && e.raw_os_error() == Some(libc::ENOEXEC) => {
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
    let Some((vm_bin, explicit_env)) = find_mzd_vm_bin() else {
        eprintln!(
            "skipping live greenlightd USB OS modal test (MZD_VM_BIN not set and host-native sibling mzd-vm absent)"
        );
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
        Err(e) if !explicit_env && e.raw_os_error() == Some(libc::ENOEXEC) => {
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
    thread::sleep(Duration::from_millis(250));
    assert!(dpy_shm.read_latest_xrgb(&mut pixels).is_some());
    let (home_luma, home_nonblack, _) = frame_xrgb_stats(&pixels);
    let (_, home_band_nonblack) = action_band_xrgb_stats(&pixels);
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
        let mut band_nonblack = 0.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_nonblack = action_band_xrgb_stats(&pixels).1;
                if band_nonblack > home_band_nonblack + 3.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_nonblack > home_band_nonblack + 3.0,
            "expected Kodo USB OS modal action band to render above Home baseline (home={home_band_nonblack:.1}%, modal={band_nonblack:.1}%)"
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
        let mut band_nonblack = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_nonblack = action_band_xrgb_stats(&pixels).1;
                if band_nonblack <= home_band_nonblack + 1.5 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_nonblack <= home_band_nonblack + 1.5,
            "moving vehicle (speed > 0) must hide USB OS modal cleanly (home={home_band_nonblack:.1}%, moving={band_nonblack:.1}%)"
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
        let mut band_nonblack = 0.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_nonblack = action_band_xrgb_stats(&pixels).1;
                if band_nonblack > home_band_nonblack + 3.0 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_nonblack > home_band_nonblack + 3.0,
            "returning to Park with un-dismissed USB bundle must re-present modal (home={home_band_nonblack:.1}%, parked={band_nonblack:.1}%)"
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
        let mut band_nonblack = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_nonblack = action_band_xrgb_stats(&pixels).1;
                if band_nonblack <= home_band_nonblack + 1.5 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_nonblack <= home_band_nonblack + 1.5,
            "usb_bundle remove must auto-dismiss USB OS modal (home={home_band_nonblack:.1}%, after_remove={band_nonblack:.1}%)"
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
                && action_band_xrgb_stats(&pixels).1 > home_band_nonblack + 3.0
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
        let mut band_nonblack = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_nonblack = action_band_xrgb_stats(&pixels).1;
                if band_nonblack <= home_band_nonblack + 1.5 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_nonblack <= home_band_nonblack + 1.5,
            "Commander Push on Try must dismiss modal cleanly (home={home_band_nonblack:.1}%, post_try={band_nonblack:.1}%)"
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
                && action_band_xrgb_stats(&pixels).1 > home_band_nonblack + 3.0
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
        let mut band_nonblack = 100.0;
        while Instant::now() < deadline {
            if dpy_shm.read_latest_xrgb(&mut pixels).is_some() {
                band_nonblack = action_band_xrgb_stats(&pixels).1;
                if band_nonblack <= home_band_nonblack + 1.5 {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(
            band_nonblack <= home_band_nonblack + 1.5,
            "Commander Push on Install must dismiss single-screen modal directly (home={home_band_nonblack:.1}%, post_install={band_nonblack:.1}%)"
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
    let Some((vm_bin, explicit_env)) = find_mzd_vm_bin() else {
        eprintln!(
            "skipping live greenlightd walkup scroll test (MZD_VM_BIN not set and host-native sibling mzd-vm absent)"
        );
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
        Err(e) if !explicit_env && e.raw_os_error() == Some(libc::ENOEXEC) => {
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
