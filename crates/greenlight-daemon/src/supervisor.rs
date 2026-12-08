// SPDX-License-Identifier: GPL-3.0-or-later
//! Greenlight OS Pure Layer-2 Guest 60 FPS Compositor & Event Loop (`PROTOCOL_V1.md`).
//!
//! Consumes `mzd-kit` Layer-1 services exclusively over `/run/mzd/*`:
//! - `/run/mzd/state.shm`: `< 50 ns` zero-syscall 60 Hz hardware state seqlock.
//! - `/run/mzd/input.sock`: 16-byte binary 100 Hz touch, rotary & 18-key stream (zero JSON).
//! - `/run/mzd/hal.sock`: binary C-ABI + TLV control, BT, RDS, HUD, power & lifecycle.
//! - `/run/mzd/camera.sock` & `/run/mzd/video.sock`: zero-copy `SCM_RIGHTS` DMABUF clients.
//! - `$MZD_DRM_DEVICE`: Vivante GC2000 `etnaviv` GLES2 (`KodoGlesHost`) or `CpuDrmDisplay`.
//! - `$MZD_GUEST_DIR`: atomic crash-safe Guest settings store (`GuestStorage`).
//! - `GL_CONTINUITY_SOCK` (`/run/greenlight/carplay-continuity.sock`): `cprxd` CarPlay bridge.

use crate::carplay_hid::{
    CarPlayHidSender, CarPlayHidState, CarPlayKeyResult, emit_carplay_hid_report,
};
use crate::display::{CpuDrmDisplay, CpuPresentArgs};
use crate::guest_storage::GuestStorage;
use crate::health::DaemonHealthGate;
use crate::input::{self, UiEvent};
use crate::kodo_host::linux_gles::KodoGlesHost;
use crate::kodo_host::{apply_daemon_view_to_kodo, apply_radio_mode_to_kodo};
use crate::log_ts::{UiFpsLogTracker, mono_now_ms};
use crate::maps::MapRuntime;
use crate::media::{self, UsbAudioPlayer};
use crate::mzd_adapter::{
    MzdGuestClient, kodo_stream_to_mzd, kodo_vol_to_mzd, mzd_key_to_hal, mzd_lifecycle_to_kodo_ui,
    mzd_stream_to_kodo, mzd_vol_to_kodo,
};
use crate::pairing::{
    TimezoneChoice, apply_bt_event_to_kodo, apply_bt_ssp_to_kodo, clear_bt_ssp_in_kodo,
    format_local_clock_and_date,
};
use crate::subsystems::unix_ipc::ContinuityIpcBridge;
use crate::subsystems::{
    DaemonDirective, GuestSubsystems, button_router_config_from_env, mazda_nav_step_to_gain_db,
    try_load_oem_icons,
};
use crate::video_ipc::{
    VideoEvent, VideoIpcClient, VideoIpcEvent, resolve_camera_sock_path, resolve_video_sock_path,
};
use greenlight_carplay::{ContinuityCommand, ContinuityEvent};
use greenlight_compositor::projection_shm::{self, PROJECTION_SHM_PATH};
use greenlight_compositor::ui::{HardwareStatus, SCREEN_H, SCREEN_W};
use greenlight_daemon::multitouch::MultiTouchRouter;
use greenlight_fastconnect::profiler::{BootProfiler, BootStage};
use greenlight_hal::{
    AudioCommand, AudioEqParam as GlEqParam, AudioStream as GlAudioStream, CarCommand,
};
use greenlight_kodo::state::{
    AudioSource, DISPLAY_ROW_TIME_FORMAT, DISPLAY_ROW_TIMEZONE, KodoAction, KodoEngine, KodoInput,
    KodoSettingValue, MapOrientation, ReverseExitPhase, Screen, SettingCategoryId, TouchEventKind,
    VolHudPhase,
};
use greenlight_maps::{GeoCoord, GpsFix};
use greenlight_recorder::{FlightEmitter, FlightEvent};
use mzd_protocol::{
    AudioEqParam as MzdEqParam, AudioStream as MzdAudioStream, BluetoothDevice,
    CarKey as MzdCarKey, HalCommand, HalEvent, HalFrame, INPUT_FLAG_STEALTH_DARK,
    INPUT_FLAG_WAKE_CONSUMED, InputKind, InputPhase, MzdFlags, MzdInputEvent, NightModePolicy,
    RadioBand, RotaryId, StateSnapshot, VehicleSettingValue,
};
use std::collections::{HashSet, VecDeque};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const CAMERA_SHM_PATH: &str = "/dev/shm/greenlight-camera.bgra";

struct BootWaterfall {
    seen: Mutex<HashSet<&'static str>>,
    emitter: FlightEmitter,
}

impl BootWaterfall {
    fn new(emitter: FlightEmitter) -> Self {
        Self {
            seen: Mutex::new(HashSet::new()),
            emitter,
        }
    }

    fn claim(&self, stage_name: &'static str) -> bool {
        self.seen
            .lock()
            .map(|mut s| s.insert(stage_name))
            .unwrap_or(false)
    }

    fn emit_stage(&self, stage: BootStage, detail: Option<&str>) {
        if !self.claim(stage.as_str()) {
            return;
        }
        let ts_us = greenlight_recorder::mono_us();
        println!("{}", BootProfiler::format_log_line(stage, ts_us, detail));
        self.emitter.emit(FlightEvent::BootStage {
            stage: stage.as_str().into(),
            detail: detail.map(str::to_string),
        });
    }

    fn emit_custom(&self, stage: &'static str, detail: Option<&str>) {
        if !self.claim(stage) {
            return;
        }
        let ts_us = greenlight_recorder::mono_us();
        match detail {
            Some(d) => println!("BOOT_STAGE stage={stage} ts_us={ts_us} detail={d}"),
            None => println!("BOOT_STAGE stage={stage} ts_us={ts_us}"),
        }
        self.emitter.emit(FlightEvent::BootStage {
            stage: stage.into(),
            detail: detail.map(str::to_string),
        });
    }
}

const fn screen_label(screen: Screen) -> &'static str {
    match screen {
        Screen::Home => "Home",
        Screen::Settings => "Settings",
        Screen::Fm => "Fm",
        Screen::Maps => "Maps",
        Screen::CarPlayStandby => "CarPlayStandby",
        Screen::CarPlay => "CarPlay",
        Screen::Reverse => "Reverse",
    }
}

enum DisplayBackend {
    KodoGles(Box<KodoGlesHost>),
    CpuDrm(Box<CpuDrmDisplay>),
}

impl DisplayBackend {
    fn open(
        engine: &mut KodoEngine,
        init_rev: bool,
        hw_status: &Arc<Mutex<HardwareStatus>>,
        health_gate: &mut DaemonHealthGate,
    ) -> Self {
        match KodoGlesHost::try_open() {
            Ok(mut host) => {
                let _ = host.render_and_swap_with_camera(engine, init_rev, None, None, None);
                health_gate.mark_drm_painted("kodo_gles2");
                gl_log!("GREENLIGHT_DISPLAY_BACKEND: kodo_gles2");
                Self::KodoGles(Box::new(host))
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_KODO_GLES_FALLBACK: {e} (using CPU DRM)");
                let mut cpu = CpuDrmDisplay::open(engine, init_rev, hw_status, health_gate);
                let _ = cpu.present_frame(CpuPresentArgs {
                    engine,
                    rev_hw: init_rev,
                    now_live_cp: false,
                    carplay_live: false,
                    shm_carplay_live: false,
                    proj_frame_updated: false,
                    proj_buf: &[],
                    cam_live: false,
                    cam_buf: &[],
                    ui_status: hw_status,
                    dt: 1.0 / 60.0,
                    frame_start: Instant::now(),
                });
                health_gate.mark_drm_painted("cpu_drm");
                Self::CpuDrm(Box::new(cpu))
            }
        }
    }

    fn is_kodo_gles(&self) -> bool {
        matches!(self, Self::KodoGles(_))
    }

    fn dmabuf_stream_live(&self) -> bool {
        match self {
            Self::KodoGles(h) => h.dmabuf_stream_live(),
            Self::CpuDrm(_) => false,
        }
    }

    fn camera_dmabuf_stream_live(&self) -> bool {
        match self {
            Self::KodoGles(h) => h.camera_dmabuf_stream_live(),
            Self::CpuDrm(_) => false,
        }
    }

    fn reset_carplay_to_black(&mut self) {
        if let Self::KodoGles(h) = self {
            h.reset_carplay_to_black();
        }
    }
}

fn gl_eq_to_mzd(p: GlEqParam) -> MzdEqParam {
    match p {
        GlEqParam::Bass => MzdEqParam::Bass,
        GlEqParam::Treble => MzdEqParam::Treble,
        GlEqParam::Fade => MzdEqParam::Fade,
        GlEqParam::Balance => MzdEqParam::Balance,
        GlEqParam::SpeedVolume => MzdEqParam::SpeedVolume,
        GlEqParam::Centerpoint => MzdEqParam::Centerpoint,
        GlEqParam::AudioPilot => MzdEqParam::Audiopilot,
    }
}

fn hal_stream_to_mzd(s: GlAudioStream) -> MzdAudioStream {
    match s {
        GlAudioStream::Media => MzdAudioStream::Media,
        GlAudioStream::Navigation => MzdAudioStream::Nav,
        GlAudioStream::Voice => MzdAudioStream::Voice,
        GlAudioStream::Telephony => MzdAudioStream::Call,
        GlAudioStream::Chime => MzdAudioStream::Chime,
    }
}

fn sample_bgra_right_edge_luma(buf: &[u32], width: usize, height: usize) -> Option<u8> {
    if buf.len() < width.saturating_mul(height) || width < 780 || height < 340 {
        return None;
    }
    let mut sum: u64 = 0;
    let mut cnt: u64 = 0;
    for y in (140..340).step_by(4) {
        let row = y * width;
        for x in (680..780).step_by(4) {
            let px = buf[row + x];
            let r = (px >> 16) & 0xff;
            let g = (px >> 8) & 0xff;
            let b = px & 0xff;
            sum += u64::from((r * 77 + g * 150 + b * 29) >> 8);
            cnt += 1;
        }
    }
    (cnt > 0).then(|| (sum / cnt).min(255) as u8)
}

fn sample_rgb565_right_edge_luma(src_w: u32, src_h: u32, rgb565_bytes: &[u8]) -> Option<u8> {
    let w = src_w as usize;
    let h = src_h as usize;
    if w < 16 || h < 16 || rgb565_bytes.len() < w * h * 2 {
        return None;
    }
    let x0 = (w * 680) / 800;
    let x1 = ((w * 780) / 800).min(w);
    let y0 = (h * 140) / 480;
    let y1 = ((h * 340) / 480).min(h);
    let mut sum: u64 = 0;
    let mut cnt: u64 = 0;
    for y in (y0..y1).step_by(4) {
        let row = y * w * 2;
        for x in (x0..x1).step_by(4) {
            let off = row + x * 2;
            let p565 = u16::from_le_bytes([rgb565_bytes[off], rgb565_bytes[off + 1]]);
            let r = u32::from((p565 >> 11) & 0x1f) * 255 / 31;
            let g = u32::from((p565 >> 5) & 0x3f) * 255 / 63;
            let b = u32::from(p565 & 0x1f) * 255 / 31;
            sum += u64::from((r * 77 + g * 150 + b * 29) >> 8);
            cnt += 1;
        }
    }
    (cnt > 0).then(|| (sum / cnt).min(255) as u8)
}

fn rgb565_to_bgra8888_nearest(src_w: u32, src_h: u32, rgb565_bytes: &[u8], dst: &mut [u32]) {
    let sw = src_w as usize;
    let sh = src_h as usize;
    if sw == 0 || sh == 0 || rgb565_bytes.len() < sw * sh * 2 || dst.len() < SCREEN_W * SCREEN_H {
        return;
    }
    for y in 0..SCREEN_H {
        let sy = (y * sh) / SCREEN_H;
        let srow = sy * sw * 2;
        let drow = y * SCREEN_W;
        for x in 0..SCREEN_W {
            let sx = (x * sw) / SCREEN_W;
            let off = srow + sx * 2;
            let p565 = u16::from_le_bytes([rgb565_bytes[off], rgb565_bytes[off + 1]]);
            let r = u32::from((p565 >> 11) & 0x1f) * 255 / 31;
            let g = u32::from((p565 >> 5) & 0x3f) * 255 / 63;
            let b = u32::from(p565 & 0x1f) * 255 / 31;
            dst[drow + x] = 0xff00_0000 | (r << 16) | (g << 8) | b;
        }
    }
}

/// Entrypoint for `greenlightd --cmu`: pure Layer-2 60 FPS Guest loop over `/run/mzd/*`.
pub fn run_cmu_supervisor() {
    let boot_t = Instant::now();
    let ui_rec = FlightEmitter::new("daemon");
    let waterfall = BootWaterfall::new(FlightEmitter::new("daemon"));
    waterfall.emit_stage(BootStage::GreenlightdReady, Some("exec_mzd_guest"));

    let mut health_gate = DaemonHealthGate::default();
    health_gate.clear_stale();

    // 1. Connect to Layer-1 `mzdd` (`/run/mzd/{state.shm,input.sock,hal.sock}`, <20 ms ready).
    let mut mzd = MzdGuestClient::new_default();
    let _ = mzd.connect_with_wait(Duration::from_millis(1_500));

    // If `mzdd` currently holds FMVSS 111 DRM Reverse Failover, atomically claim DRM master
    // strictly BEFORE opening KMS (`DRM_IOCTL_DROP_MASTER` completes before `Ack::Ok`).
    if mzd.claim_drm_master_if_failover(Duration::from_millis(250)) {
        gl_log!("MZD_DRM_FAILOVER_CLAIMED_BY_GUEST");
    }

    let init_snap = mzd.read_state();
    let init_rev = init_snap.is_reverse();

    // 2. Load crash-safe Guest settings under `$MZD_GUEST_DIR` (< 1 ms).
    let mut storage = GuestStorage::open_from_env();
    gl_log!(
        "GREENLIGHT_GUEST_INIT: run_dir={} storage_dir={} mzd_connected={}",
        mzd.run_dir().display(),
        storage.dir().display(),
        mzd.is_connected()
    );
    let mut engine = KodoEngine::new_live();
    if let Some(disp_cat) = engine.category_index(SettingCategoryId::Display) {
        engine.set_setting_cycle_silent(
            disp_cat,
            DISPLAY_ROW_TIME_FORMAT,
            usize::from(storage.settings().time_format_24h),
        );
        let tz_idx = TimezoneChoice::from_iana(&storage.settings().timezone) as usize;
        engine.set_setting_cycle_silent(disp_cat, DISPLAY_ROW_TIMEZONE, tz_idx);
    }
    if init_rev {
        engine.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.0);
    } else if (init_snap.flags & MzdFlags::STEALTH_DARK) != 0 {
        engine.handle_input(KodoInput::WakeSleep { awake: false }, 0.0);
    }

    // 3. Open Vivante GC2000 GLES2 (`$MZD_DRM_DEVICE`) or CPU DRM fallback and paint Frame 0.
    let hw_status = Arc::new(Mutex::new(HardwareStatus::default()));
    let mut backend = DisplayBackend::open(&mut engine, init_rev, &hw_status, &mut health_gate);
    let backend_tag = if backend.is_kodo_gles() {
        "kodo_gles2"
    } else {
        "cpu_drm"
    };
    let exec_ms = boot_t.elapsed().as_millis();
    let frame_detail = format!("backend={backend_tag},exec_ms={exec_ms}");
    waterfall.emit_stage(BootStage::DrmReady, Some(&frame_detail));
    waterfall.emit_custom("kodo_first_frame", Some(&frame_detail));

    // Signal Layer 1 (`CmdGuestReady`) + touch `/run/mzd/healthy` immediately after Frame 0!
    mzd.signal_guest_ready(backend_tag);
    let _ = health_gate.evaluate_and_publish(true);
    let reveal_bl = mzd
        .read_state()
        .backlight_pct
        .max(storage.settings().day_brightness_pct);
    waterfall.emit_custom(
        "backlight_revealed",
        Some(&format!("brightness_pct={reveal_bl}")),
    );
    if engine.is_cold_boot_reveal_armed() {
        engine.begin_cold_boot_reveal();
    }

    // Push initial Guest display preferences to `mzdd` once connected.
    let _ = mzd.send_cmd(HalCommand::SetNightMode {
        mode: storage.settings().night_mode_policy(),
    });
    let _ = mzd.send_cmd(HalCommand::SetScreenOffTimeout {
        seconds: storage.settings().screen_off_timeout_secs,
        wake_for_nav: Some(storage.settings().wake_for_nav),
    });

    // 4. Connect Layer-2 zero-copy DMABUF clients (`video.sock`, `camera.sock`) + CarPlay Continuity.
    let video_path = resolve_video_sock_path();
    let cam_path = resolve_camera_sock_path();
    let mut video_ipc = VideoIpcClient::new(video_path.to_string_lossy().into_owned());
    let mut camera_ipc = if backend.is_kodo_gles() {
        Some(VideoIpcClient::new(cam_path.to_string_lossy().into_owned()))
    } else {
        None
    };
    let proj_reader =
        projection_shm::linux::ProjectionShmReader::open_or_create(PROJECTION_SHM_PATH).ok();
    let cam_reader =
        projection_shm::linux::ProjectionShmReader::open_or_create(CAMERA_SHM_PATH).ok();

    let mut continuity_bridge = ContinuityIpcBridge::bind_default();
    let hid_sender = CarPlayHidSender::open();
    let mut carplay_hid = CarPlayHidState::default();
    let mut multitouch = MultiTouchRouter::new();
    let mut subsys = GuestSubsystems::new(button_router_config_from_env(), try_load_oem_icons());
    let mut map_rt = MapRuntime::spawn_native();
    let mut audio_player = UsbAudioPlayer::new();

    let udp_events: Arc<Mutex<VecDeque<UiEvent>>> = Arc::new(Mutex::new(VecDeque::new()));
    input::spawn_control_udp_thread(Arc::clone(&udp_events));

    // Background removable-USB audio scanner (strictly off the 60 Hz compositor thread,
    // fail-closed against internal CMU flash `/dev/mmcblk*` / `/dev/mtd*`).
    if let Err(e) = thread::Builder::new().name("gl-usb-scan".into()).spawn(|| {
        loop {
            let _ = media::refresh_usb_music_cache();
            thread::sleep(Duration::from_secs(2));
        }
    }) {
        gl_warn!("GREENLIGHT_USB_SCAN_THREAD_ERR: {e}");
    }

    gl_log!("=== GREENLIGHT_CMU_SUPERVISOR_RUNNING ===");

    // 5. Zero-allocation steady-state 60 Hz Guest render & event loop.
    let mut fps_tracker = UiFpsLogTracker::new(mono_now_ms());
    let mut last_frame = Instant::now();
    let mut last_overlay_flip = Instant::now();
    let mut proj_buf = vec![0u32; SCREEN_W * SCREEN_H];
    let mut cam_buf = vec![0u32; SCREEN_W * SCREEN_H];
    let mut input_batch: Vec<MzdInputEvent> = Vec::with_capacity(64);
    let mut hal_batch: Vec<HalFrame> = Vec::with_capacity(32);
    let mut cont_batch: Vec<ContinuityEvent> = Vec::with_capacity(16);
    let mut bt_devices: Vec<BluetoothDevice> = Vec::new();
    let mut pending_ssp_addr: Option<String> = None;

    let mut rev_hw = init_rev;
    let mut rev_override = false;
    let mut last_night = init_snap.is_night_mode();
    let mut last_scrim: u8 = init_snap.scrim_alpha;
    let mut last_vol_key: (u8, u8, bool) = (init_snap.volume, init_snap.active_stream, false);
    let mut last_max_vol: u8 = init_snap.max_volume.max(1);
    let mut last_steer_x10: i16 = init_snap.steering_deg_x10;
    let mut last_hud_hold = false;
    let mut native_touch_down = false;
    let mut dmabuf_frames_presented: u64 = 0;
    let mut last_proj_seq: u32 = 0;
    let mut shm_has_frame = false;
    let mut last_cam_seq: u32 = 0;
    let mut cam_has_frame = false;
    let mut last_cam_ipc_sig: Option<u8> = None;
    let mut last_cam_signal: Option<(bool, bool)> = None;
    let mut last_carplay_live = false;
    let mut last_cp_video_ready = false;
    let mut last_carplay_edge_luma: Option<u8> = None;
    let mut last_reverse_edge_luma: Option<u8> = None;
    let mut last_pushed_edge_luma: Option<u8> = None;
    let mut pushed_edge_luma_init = false;
    let mut last_presented_screen: Option<Screen> = None;
    let mut last_usb_lib_gen: u64 = 0;
    let mut last_usb_gen: u64 = 0;
    let mut last_usb_rms_bits: Option<u32> = None;
    let mut last_1hz_sec: u64 = 0;

    loop {
        let now = Instant::now();
        let dt = now
            .duration_since(last_frame)
            .as_secs_f32()
            .clamp(0.001, 0.05);
        last_frame = now;
        let now_ms = mono_now_ms();
        let elapsed_s = boot_t.elapsed().as_secs_f64();

        // 5a. 150 ms-paced auto-reconnect for `mzdd`, `mzd-vpu`, and `mzd-cam`.
        mzd.maybe_reconnect();
        mzd.tick_heartbeat();
        video_ipc.poll_connect();
        if let Some(ref mut cipc) = camera_ipc {
            cipc.poll_connect();
        }

        // 5b. `< 50 ns` zero-syscall `state.shm` seqlock read (authoritative FMVSS 111 Reverse!).
        let snap: StateSnapshot = mzd.read_state();
        if snap.max_volume > 0 {
            last_max_vol = snap.max_volume;
        }
        let eff_rev = snap.is_reverse() || rev_override;
        if eff_rev != rev_hw {
            rev_hw = eff_rev;
            map_rt.set_reverse_engaged(rev_hw);
            subsys.on_reverse_changed(rev_hw, now_ms, &mut engine, elapsed_s);
            if rev_hw && let Some(rel) = carplay_hid.set_live(false) {
                emit_carplay_hid_report(&hid_sender, &ui_rec, rel);
            }
        }
        if snap.is_night_mode() != last_night {
            last_night = snap.is_night_mode();
            engine.handle_input(
                KodoInput::IlluminationChanged {
                    day_mode: !last_night,
                },
                elapsed_s,
            );
            subsys.on_night_mode_changed(last_night);
        }
        if snap.scrim_alpha != last_scrim {
            last_scrim = snap.scrim_alpha;
            engine.handle_input(
                KodoInput::SetNightScrim(f32::from(last_scrim) / 255.0),
                elapsed_s,
            );
        }
        if snap.steering_deg_x10 != last_steer_x10 {
            last_steer_x10 = snap.steering_deg_x10;
            engine.handle_input(KodoInput::SteeringAngleDeg(snap.steering_deg()), elapsed_s);
        }
        let shm_muted = (snap.flags & MzdFlags::MUTED) != 0;
        let vol_key = (snap.volume, snap.active_stream, shm_muted);
        if vol_key != last_vol_key {
            let show_overlay = last_vol_key != (0, 0, false);
            last_vol_key = vol_key;
            let mzd_stream =
                MzdAudioStream::try_from(snap.active_stream).unwrap_or(MzdAudioStream::Media);
            let kodo_stream = mzd_stream_to_kodo(mzd_stream);
            let is_prompt = !matches!(mzd_stream, MzdAudioStream::Media);
            let kodo_lvl = mzd_vol_to_kodo(snap.volume, last_max_vol, is_prompt);
            engine.handle_input(
                KodoInput::AudioVolumeSync {
                    stream: kodo_stream,
                    level: kodo_lvl,
                    muted: shm_muted,
                    show_overlay,
                },
                elapsed_s,
            );
            if matches!(mzd_stream, MzdAudioStream::Nav) {
                let gain_db = mazda_nav_step_to_gain_db(snap.volume, last_max_vol);
                subsys.push_continuity(ContinuityCommand::SetNavGain { gain_db });
            }
        }

        // 5c. Drain binary `/run/mzd/hal.sock` events (low-rate metadata, BT, RDS, shutdown).
        mzd.drain_hal(&mut hal_batch);
        for frame in hal_batch.drain(..) {
            match frame {
                HalFrame::Hello(hello) => {
                    storage.adopt_hello_storage(
                        &hello.guest_storage.path,
                        hello.guest_storage.quota_bytes,
                    );
                    last_max_vol = hello.max_volume.max(1);
                    if !health_gate.is_published() {
                        mzd.signal_guest_ready(backend_tag);
                        let _ = health_gate.evaluate_and_publish(true);
                    }
                }
                HalFrame::Event(ev) => match ev {
                    HalEvent::ShutdownRequested {
                        reason,
                        deadline_ms,
                    } => {
                        gl_log!(
                            "MZD_SHUTDOWN_REQUESTED: reason={reason:?} deadline_ms={deadline_ms} -> flushing $MZD_GUEST_DIR"
                        );
                        engine.handle_input(KodoInput::WakeSleep { awake: false }, elapsed_s);
                        mzd.handle_shutdown_quiesce(&mut storage);
                    }
                    HalEvent::Power {
                        acc_on,
                        stealth_dark,
                        ..
                    } => {
                        engine.handle_input(
                            KodoInput::WakeSleep {
                                awake: acc_on && !stealth_dark,
                            },
                            elapsed_s,
                        );
                    }
                    HalEvent::Tuner {
                        band: RadioBand::Fm,
                        freq_khz,
                        station,
                        radio_text,
                        pty,
                        stereo,
                        ..
                    } => {
                        let prev_freq = (engine.frame().tuned_freq * 1000.0).round() as u32;
                        if prev_freq != freq_khz {
                            engine.set_tuned_freq_silent(freq_khz);
                            engine.clear_live_rds();
                        }
                        if station.is_some() || radio_text.is_some() || pty.is_some() {
                            engine.set_live_rds(
                                freq_khz,
                                station.as_deref(),
                                pty.as_deref(),
                                radio_text.as_deref(),
                                stereo,
                            );
                        }
                    }
                    HalEvent::Bluetooth {
                        adapter_name,
                        discoverable,
                        remaining_s,
                        devices,
                        fault,
                        ..
                    } => {
                        bt_devices = devices;
                        apply_bt_event_to_kodo(
                            &mut engine,
                            &adapter_name,
                            discoverable,
                            remaining_s,
                            &bt_devices,
                            fault.as_deref(),
                            elapsed_s,
                        );
                    }
                    HalEvent::BtSspRequest {
                        address,
                        name,
                        passkey,
                    } => {
                        pending_ssp_addr = Some(address);
                        apply_bt_ssp_to_kodo(&mut engine, &name, passkey, elapsed_s);
                    }
                    HalEvent::BtSspCleared => {
                        pending_ssp_addr = None;
                        clear_bt_ssp_in_kodo(&mut engine, elapsed_s);
                    }
                    HalEvent::Lifecycle {
                        storage: backing,
                        can_uninstall,
                        first_boot_notice,
                        interlock_block,
                        ..
                    } => {
                        let ui = mzd_lifecycle_to_kodo_ui(
                            &snap,
                            backing,
                            can_uninstall,
                            first_boot_notice,
                            interlock_block,
                        );
                        engine.handle_input(KodoInput::SystemLifecycleUpdated(ui), elapsed_s);
                    }
                    _ => {}
                },
                HalFrame::Ack { .. } | HalFrame::Command { .. } => {}
            }
        }

        // 5d. Poll CarPlay Continuity Unix/UDP IPC (`cprxd`).
        cont_batch.clear();
        let _ = continuity_bridge.poll_events(&mut cont_batch, 32);
        for cev in cont_batch.drain(..) {
            subsys.on_continuity_event(cev, now_ms, &mut engine, elapsed_s);
        }

        // 5e. Drain zero-copy CODA960 `video.sock` & IPU2 IC `camera.sock` DMABUF rings.
        let mut bound_dmabuf_idx: Option<u32> = None;
        while let Some(vev) = video_ipc.try_recv() {
            match vev {
                VideoEvent::Registered { info, fds } => {
                    if let DisplayBackend::KodoGles(ref mut host) = backend {
                        host.register_dmabufs(info, fds, Some(&video_ipc));
                    } else {
                        for fd in fds {
                            unsafe { libc::close(fd) };
                        }
                    }
                }
                VideoEvent::Present {
                    buf_idx,
                    right_edge_luma,
                } => {
                    if let Some(y) = right_edge_luma {
                        last_carplay_edge_luma = Some(y);
                    }
                    if let DisplayBackend::KodoGles(ref mut host) = backend {
                        host.enqueue_dmabuf_present(buf_idx, Some(&video_ipc));
                    } else {
                        video_ipc.send_release(buf_idx);
                    }
                }
                VideoEvent::Stopped => {
                    if let DisplayBackend::KodoGles(ref mut host) = backend {
                        let day_w = if last_night { 0.0 } else { 1.0 };
                        let _ = host.clear_dmabufs_preserving_blur(Some(&video_ipc), day_w);
                    }
                }
            }
        }
        if let Some(ref mut cipc) = camera_ipc {
            while let Some(cev) = cipc.try_recv_v2() {
                match cev {
                    VideoIpcEvent::Registered { info, fds } => {
                        if let DisplayBackend::KodoGles(ref mut host) = backend {
                            host.register_camera_dmabufs(info, fds, Some(cipc));
                        } else {
                            for fd in fds {
                                unsafe { libc::close(fd) };
                            }
                        }
                    }
                    VideoIpcEvent::Present {
                        buf_idx,
                        camera_signal_state,
                        ..
                    } => {
                        if let Some(st) = camera_signal_state {
                            last_cam_ipc_sig = Some(st);
                        }
                        if let DisplayBackend::KodoGles(ref mut host) = backend {
                            host.enqueue_camera_dmabuf_present(buf_idx, Some(cipc));
                        } else {
                            cipc.send_release(buf_idx);
                        }
                    }
                    VideoIpcEvent::Stopped => {
                        last_cam_ipc_sig = None;
                        if let DisplayBackend::KodoGles(ref mut host) = backend {
                            let _ = host.clear_camera_dmabufs(Some(cipc));
                        }
                    }
                }
            }
        }

        if let DisplayBackend::KodoGles(ref mut host) = backend {
            bound_dmabuf_idx = host.bind_pending_dmabuf(Some(&video_ipc));
        }
        let dmabuf_live = backend.dmabuf_stream_live();

        // Optional SHM CarPlay fallback when DMABUF stream is inactive.
        let proj_hdr = proj_reader.as_ref().map(|r| r.header());
        let shm_carplay_live = proj_hdr
            .map(|h| h.active != 0 && h.width == SCREEN_W as u32 && h.height == SCREEN_H as u32)
            .unwrap_or(false);
        let mut proj_frame_updated = false;
        if !shm_carplay_live {
            shm_has_frame = false;
            last_proj_seq = 0;
        } else if !dmabuf_live {
            let seq = proj_hdr.map(|h| h.frame_seq).unwrap_or(0);
            if seq != last_proj_seq
                && let Some(r) = proj_reader.as_ref()
                && let Some(copied_seq) = r.copy_frame_if_active(&mut proj_buf)
            {
                last_proj_seq = copied_seq;
                shm_has_frame = true;
                proj_frame_updated = true;
                last_carplay_edge_luma = sample_bgra_right_edge_luma(&proj_buf, SCREEN_W, SCREEN_H);
                if let DisplayBackend::KodoGles(ref mut host) = backend {
                    host.upload_projection_bgra(&proj_buf);
                }
            }
        }
        let cp_video_ready = dmabuf_live || shm_has_frame;
        if cp_video_ready != last_cp_video_ready {
            last_cp_video_ready = cp_video_ready;
            engine.handle_input(KodoInput::CarPlayVideoReady(cp_video_ready), elapsed_s);
        }
        if subsys.on_video_stream_live(cp_video_ready, now_ms, &mut engine, elapsed_s) {
            gl_log!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY! (dmabuf={dmabuf_live})");
        }
        let carplay_live = subsys.modes.carplay_connected();
        if carplay_live != last_carplay_live {
            last_carplay_live = carplay_live;
            if !carplay_live {
                last_carplay_edge_luma = None;
                backend.reset_carplay_to_black();
            }
            gl_log!("CARPLAY_SESSION: live={carplay_live} dmabuf={dmabuf_live}");
        }

        // Camera DMABUF binding & signal state
        let cam_visible_pre = rev_hw || engine.frame().screen == Screen::Reverse;
        if cam_visible_pre && let DisplayBackend::KodoGles(ref mut host) = backend {
            let _ = host.bind_pending_camera_dmabuf(camera_ipc.as_ref());
            if host.camera_dmabuf_permanently_failed() && camera_ipc.is_some() {
                let _ = host.clear_camera_dmabufs(camera_ipc.as_ref());
                camera_ipc = None;
                last_cam_ipc_sig = None;
            }
        }
        let cam_dmabuf_live = backend.camera_dmabuf_stream_live();
        let cam_hdr = cam_reader.as_ref().map(|r| r.header());
        let cam_locked = match last_cam_ipc_sig
            .or_else(|| (snap.camera_sig_state > 0).then_some(snap.camera_sig_state))
        {
            Some(2) => true,
            Some(1) => false,
            _ => {
                cam_dmabuf_live
                    || cam_hdr
                        .map(|h| h.active != 0 && h.reserved[2] != 1)
                        .unwrap_or(false)
            }
        };
        let cam_warming = !cam_locked && last_cam_ipc_sig != Some(1) && snap.camera_sig_state != 1;
        let cam_signal = (cam_locked, cam_warming);
        if Some(cam_signal) != last_cam_signal {
            last_cam_signal = Some(cam_signal);
            gl_log!(
                "CAMERA_SIGNAL: locked={} warming_up={} dmabuf={} rev_hw={rev_hw}",
                cam_signal.0,
                cam_signal.1,
                cam_dmabuf_live
            );
            engine.handle_input(
                KodoInput::ReverseCameraSignal {
                    locked: cam_signal.0,
                    warming_up: cam_signal.1,
                },
                elapsed_s,
            );
        }

        // 5f. Poll native USB audio & advance 60 Hz Guest subsystem timers.
        if let Some((lib_gen, tracks)) = media::cached_usb_library_if_newer(last_usb_lib_gen) {
            last_usb_lib_gen = lib_gen;
            audio_player.load_tracks(tracks);
        }
        let (_audio_playing, _audio_progress) = audio_player.poll();
        let usb_rms = audio_player.live_rms();
        let usb_rms_bits = usb_rms.map(f32::to_bits);
        if usb_rms_bits != last_usb_rms_bits {
            last_usb_rms_bits = usb_rms_bits;
            engine.handle_input(KodoInput::ExternalAudioRms(usb_rms), elapsed_s);
        }
        subsys.tick(now_ms, &mut engine, elapsed_s);

        let screen_off =
            (snap.flags & MzdFlags::SCREEN_OFF) != 0 || (snap.flags & MzdFlags::STEALTH_DARK) != 0;
        let in_live_carplay =
            !rev_hw && engine.frame().screen == Screen::CarPlay && carplay_live && !screen_off;
        if let Some(rel) = carplay_hid.set_live(in_live_carplay) {
            emit_carplay_hid_report(&hid_sender, &ui_rec, rel);
        }

        // 5g. Drain 16-byte binary `/run/mzd/input.sock` events (zero JSON, zero allocs!).
        mzd.drain_input(&mut input_batch);
        for inp in input_batch.drain(..) {
            if (inp.flags & (INPUT_FLAG_WAKE_CONSUMED | INPUT_FLAG_STEALTH_DARK)) != 0 {
                continue;
            }
            match InputKind::try_from(inp.kind) {
                Ok(InputKind::Rotary) => match RotaryId::try_from(inp.code) {
                    Ok(RotaryId::Commander) => {
                        let d = inp.x.clamp(-127, 127) as i8;
                        if in_live_carplay {
                            if let Some((rep, cnt)) = carplay_hid.handle_rotary(i32::from(d)) {
                                for _ in 0..cnt {
                                    emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                                }
                            }
                        } else {
                            engine.handle_input(KodoInput::CommanderRotate(d), elapsed_s);
                        }
                    }
                    Ok(RotaryId::Volume) => {
                        // Layer 1 already applied hardware volume; sync HUD cleanly.
                    }
                    Err(_) => {}
                },
                Ok(InputKind::Button) => {
                    if let Ok(mk) = MzdCarKey::try_from(inp.code) {
                        let key = mzd_key_to_hal(mk);
                        let pressed = inp.phase == InputPhase::Down as u8;
                        if in_live_carplay && CarPlayHidState::is_carplay_key(key) {
                            if let CarPlayKeyResult::Send(rep) =
                                carplay_hid.handle_key(key, pressed, now)
                            {
                                emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                            }
                        } else {
                            subsys.handle_button(key, pressed, now_ms, &mut engine, elapsed_s);
                        }
                    }
                }
                Ok(InputKind::Touch) => {
                    let slot = inp.code;
                    let down = matches!(
                        InputPhase::try_from(inp.phase),
                        Ok(InputPhase::Down | InputPhase::Move)
                    );
                    let x = inp.x.clamp(0, 800) as u16;
                    let y = inp.y.clamp(0, 480) as u16;
                    if in_live_carplay {
                        native_touch_down = false;
                        let mt = multitouch.process_single_slot(
                            slot,
                            down,
                            x,
                            y,
                            now_ms.saturating_mul(1_000),
                            true,
                            false,
                        );
                        if let Some(ref pre) = mt.pre_up_hid {
                            hid_sender.send(pre);
                        }
                        if let Some(ref pkt) = mt.primary_hid {
                            hid_sender.send(pkt);
                        }
                    } else {
                        multitouch.reset();
                        if slot == 0 {
                            let kind = match (down, native_touch_down) {
                                (true, false) => Some(TouchEventKind::Down),
                                (true, true) => Some(TouchEventKind::Move),
                                (false, true) => Some(TouchEventKind::Up),
                                (false, false) => None,
                            };
                            native_touch_down = down;
                            if let Some(kind) = kind {
                                engine.handle_input(
                                    KodoInput::Touch {
                                        kind,
                                        x: f32::from(x),
                                        y: f32::from(y),
                                    },
                                    elapsed_s,
                                );
                            }
                        }
                    }
                }
                Err(_) => {}
            }
        }

        // 5h. Drain local UDP bench/HIL `glctl` events (`127.0.0.1:49875`).
        let mut udp_batch = Vec::new();
        if let Ok(mut q) = udp_events.lock() {
            while let Some(ev) = q.pop_front() {
                udp_batch.push(ev);
            }
        }
        for uev in udp_batch {
            match uev {
                UiEvent::Knob(d) => {
                    if in_live_carplay {
                        if let Some((rep, cnt)) = carplay_hid.handle_rotary(i32::from(d)) {
                            for _ in 0..cnt {
                                emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                            }
                        }
                    } else {
                        engine.handle_input(KodoInput::CommanderRotate(d), elapsed_s);
                    }
                }
                UiEvent::Volume(d) => {
                    let _ = mzd.send_cmd(HalCommand::AdjustVolume {
                        delta: i32::from(d),
                    });
                }
                UiEvent::Key { key, pressed } => {
                    if in_live_carplay && CarPlayHidState::is_carplay_key(key) {
                        if let CarPlayKeyResult::Send(rep) =
                            carplay_hid.handle_key(key, pressed, now)
                        {
                            emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                        }
                    } else {
                        subsys.handle_button(key, pressed, now_ms, &mut engine, elapsed_s);
                    }
                }
                UiEvent::Touch { slot, down, x, y } => {
                    if in_live_carplay {
                        let mt = multitouch.process_single_slot(
                            slot,
                            down,
                            x,
                            y,
                            now_ms.saturating_mul(1_000),
                            true,
                            false,
                        );
                        if let Some(ref pre) = mt.pre_up_hid {
                            hid_sender.send(pre);
                        }
                        if let Some(ref pkt) = mt.primary_hid {
                            hid_sender.send(pkt);
                        }
                    } else if slot == 0 {
                        let kind = if down {
                            if native_touch_down {
                                TouchEventKind::Move
                            } else {
                                TouchEventKind::Down
                            }
                        } else {
                            TouchEventKind::Up
                        };
                        native_touch_down = down;
                        engine.handle_input(
                            KodoInput::Touch {
                                kind,
                                x: f32::from(x),
                                y: f32::from(y),
                            },
                            elapsed_s,
                        );
                    }
                }
                UiEvent::SetView(v) => {
                    apply_daemon_view_to_kodo(&mut engine, v, elapsed_s);
                    subsys.sync_local_screen_owner(
                        engine.frame().screen,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                }
                UiEvent::SetBrightnessPct(pct) => {
                    storage.settings_mut().day_brightness_pct = pct.clamp(5, 100);
                    let _ = mzd.send_cmd(HalCommand::SetBrightness { percent: pct });
                }
                UiEvent::SetReverseOverride(on) => {
                    rev_override = on;
                }
                UiEvent::SetRadioMode(on) => {
                    if on && audio_player.is_playing() {
                        audio_player.stop();
                    }
                    apply_radio_mode_to_kodo(&mut engine, on, elapsed_s);
                    subsys.sync_local_screen_owner(
                        engine.frame().screen,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                }
                UiEvent::SetNightOverride(ov) => {
                    storage.settings_mut().set_night_override(ov);
                    subsys.set_night_override(ov);
                    let _ = mzd.send_cmd(HalCommand::SetNightMode {
                        mode: storage.settings().night_mode_policy(),
                    });
                }
                UiEvent::SetAutoScreenOff(t) => {
                    let secs = (t.as_ms().unwrap_or(0) / 1_000) as u16;
                    storage.settings_mut().screen_off_timeout_secs = secs;
                    let _ = mzd.send_cmd(HalCommand::SetScreenOffTimeout {
                        seconds: secs,
                        wake_for_nav: None,
                    });
                }
                UiEvent::SetWakeForNav(w) => {
                    storage.settings_mut().wake_for_nav = w;
                    let _ = mzd.send_cmd(HalCommand::SetScreenOffTimeout {
                        seconds: storage.settings().screen_off_timeout_secs,
                        wake_for_nav: Some(w),
                    });
                }
                UiEvent::SetCommanderMapping { home, favorites } => {
                    storage
                        .settings_mut()
                        .set_commander_mapping(home, favorites);
                    let mut cfg = subsys.buttons.config();
                    cfg.home_mapping = home;
                    cfg.favorites_mapping = favorites;
                    subsys.buttons.set_config(cfg);
                }
                UiEvent::SetTimezone(tz) => {
                    storage.settings_mut().timezone = tz;
                }
                UiEvent::SaveFmPreset {
                    slot,
                    freq_khz,
                    label,
                } => {
                    let _ = storage.settings_mut().save_fm_preset(slot, freq_khz, label);
                }
                UiEvent::RemoveFmPreset { slot } => {
                    let _ = storage.settings_mut().remove_fm_preset(slot);
                }
                UiEvent::SetBtPairing(on) => {
                    if on {
                        subsys.on_disconnect_carplay_session(
                            None,
                            false,
                            carplay_live,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                        let _ = mzd.send_cmd(HalCommand::BtStartPairing);
                    } else {
                        let _ = mzd.send_cmd(HalCommand::BtCancelPairing);
                    }
                }
                UiEvent::ClearPairings => {
                    subsys.on_disconnect_carplay_session(
                        None,
                        true,
                        carplay_live,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                    let _ = mzd.send_cmd(HalCommand::BtClearAll);
                }
                UiEvent::MapZoom(z) => engine.handle_input(KodoInput::MapSetZoom(z), elapsed_s),
                UiEvent::MapOrientationNorthUp(nu) => engine.handle_input(
                    KodoInput::MapSetOrientation(if nu {
                        MapOrientation::NorthUp
                    } else {
                        MapOrientation::HeadingUp
                    }),
                    elapsed_s,
                ),
                UiEvent::MapRecenter => engine.handle_input(KodoInput::MapRecenter, elapsed_s),
                UiEvent::MapGps {
                    lat_deg,
                    lon_deg,
                    heading_deg,
                    speed_mps,
                } => {
                    if let Some(coord) = GeoCoord::new(lat_deg, lon_deg) {
                        let fix = GpsFix {
                            coord,
                            speed_mps,
                            heading_deg,
                            horizontal_accuracy_m: 5.0,
                            timestamp_ms: now_ms,
                        };
                        map_rt.on_gps_fix(fix, &mut engine, elapsed_s);
                    }
                }
                UiEvent::MapGpsClear => map_rt.on_gps_lost(&mut engine, elapsed_s),
                UiEvent::MapLoadPack(p) => map_rt.request_load_pack_path(p.into()),
                UiEvent::MapDemo(cmd) => match cmd.as_str() {
                    "madison" => map_rt.request_bench_madison_fixture(),
                    "route" => {
                        let _ = map_rt.start_bench_madison_sample_route(&mut engine, elapsed_s);
                    }
                    "clear" | "off" => {
                        let c = map_rt.clear_pack_and_route(&mut engine, elapsed_s);
                        subsys.on_native_nav_cancelled(c.is_some());
                    }
                    "rescan" => map_rt.request_rescan(),
                    _ => {}
                },
            }
        }

        // 5i. Drain subsystem directives, Continuity outbound commands, and HAL outbound commands.
        while let Some(dir) = subsys.outbox_directives.pop_front() {
            match dir {
                DaemonDirective::CarPlayHidHome { pressed } => {
                    if let Some(rep) = carplay_hid.set_home(pressed) {
                        emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                    }
                }
                DaemonDirective::CarPlayHidBack { pressed } => {
                    if let Some(rep) = carplay_hid.set_back(pressed) {
                        emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                    }
                }
                DaemonDirective::SendLegacyKeyframe => hid_sender.send("M keyframe"),
                DaemonDirective::StopNativeUsbAudio => audio_player.yield_to_projection(),
                DaemonDirective::PauseNativeUsbAudio => audio_player.on_transient_focus_lost(),
                DaemonDirective::ResumeNativeUsbAudio => audio_player.on_transient_focus_regained(),
                DaemonDirective::ForwardToKodo(hk) => {
                    engine.handle_input(KodoInput::KeyPress(hk), elapsed_s);
                }
                DaemonDirective::ForwardKeyReleaseToKodo(hk) => {
                    engine.handle_input(KodoInput::KeyRelease(hk), elapsed_s);
                }
            }
        }

        // 5j. Step 60 Hz Kodo spring physics & dispatch semantic KodoActions to `mzdd`.
        engine.step(dt, elapsed_s);
        let actions: Vec<KodoAction> = engine.drain_actions().collect();
        for act in actions {
            match act {
                KodoAction::FocusCarPlay { deep_link_maps } => {
                    subsys.focus_carplay(deep_link_maps, now_ms, &mut engine, elapsed_s);
                }
                KodoAction::ReturnFromCarPlay => {
                    subsys.return_from_carplay(now_ms, &mut engine, elapsed_s);
                }
                KodoAction::SetFmFrequencyKhz(freq_khz) => {
                    let _ = mzd.send_cmd(HalCommand::TuneRadio {
                        band: RadioBand::Fm,
                        freq_khz,
                    });
                }
                KodoAction::SetAudioSource(src) => {
                    if src != AudioSource::Usb && audio_player.is_playing() {
                        audio_player.stop();
                    }
                }
                KodoAction::UsbSetPlaying(play) => {
                    if play {
                        audio_player.play_index(engine.frame().usb_idx);
                    } else {
                        audio_player.pause();
                    }
                }
                KodoAction::UsbSelectTrack(idx) => {
                    audio_player.play_index(idx);
                }
                KodoAction::SetVolume {
                    stream,
                    level,
                    muted,
                } => {
                    let _ = mzd.send_cmd(HalCommand::SetVolume {
                        level: kodo_vol_to_mzd(level, last_max_vol),
                        stream: Some(kodo_stream_to_mzd(stream)),
                    });
                    let _ = mzd.send_cmd(HalCommand::SetMute { muted });
                }
                KodoAction::SetDayMode(day) => {
                    let mode = if day {
                        NightModePolicy::Day
                    } else {
                        NightModePolicy::Night
                    };
                    storage.settings_mut().night_mode = if day { "day" } else { "night" }.into();
                    let _ = mzd.send_cmd(HalCommand::SetNightMode { mode });
                }
                KodoAction::SetNightTrim(step) => {
                    storage.settings_mut().night_trim_step = step;
                    let _ = mzd.send_cmd(HalCommand::SetBrightnessStep { step });
                }
                KodoAction::SettingChanged {
                    cat_idx,
                    row_idx,
                    value,
                } => {
                    if engine.category_index(SettingCategoryId::Display) == Some(cat_idx) {
                        if row_idx == DISPLAY_ROW_TIME_FORMAT {
                            storage.settings_mut().time_format_24h = value != 0;
                        } else if row_idx == DISPLAY_ROW_TIMEZONE {
                            storage.settings_mut().timezone =
                                TimezoneChoice::from_index(value).to_iana().into();
                        }
                    }
                }
                KodoAction::StartBtPairing => {
                    subsys.on_disconnect_carplay_session(
                        None,
                        false,
                        carplay_live,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                    let _ = mzd.send_cmd(HalCommand::BtStartPairing);
                }
                KodoAction::CancelBtPairing { .. } => {
                    let _ = mzd.send_cmd(HalCommand::BtCancelPairing);
                }
                KodoAction::ConnectPairedDevice(idx) => {
                    if let Some(dev) = bt_devices.get(idx) {
                        let _ = mzd.send_cmd(HalCommand::BtConnect {
                            address: dev.address.clone(),
                        });
                    }
                }
                KodoAction::DisconnectPairedDevice { index, name } => {
                    if let Some(dev) = bt_devices.get(index).filter(|d| d.name == name.as_str()) {
                        let addr = dev.address.clone();
                        subsys.on_disconnect_carplay_session(
                            Some(addr.clone()),
                            false,
                            carplay_live,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                        let _ = mzd.send_cmd(HalCommand::BtDisconnect { address: addr });
                    }
                }
                KodoAction::CancelBtConnect => {
                    let _ = mzd.send_cmd(HalCommand::BtCancelPairing);
                }
                KodoAction::ForgetPairedDevice { index, name } => {
                    if let Some(dev) = bt_devices.get(index).filter(|d| d.name == name.as_str()) {
                        let addr = dev.address.clone();
                        subsys.on_disconnect_carplay_session(
                            Some(addr.clone()),
                            true,
                            carplay_live,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                        let _ = mzd.send_cmd(HalCommand::BtForget { address: addr });
                    }
                }
                KodoAction::RespondSspConfirm { accepted } => {
                    if let Some(addr) = pending_ssp_addr.take() {
                        let _ = mzd.send_cmd(HalCommand::BtRespondSsp {
                            address: addr,
                            accepted,
                        });
                    }
                }
                KodoAction::RetryCarPlay => {
                    hid_sender.send("M keyframe");
                    subsys.push_continuity(ContinuityCommand::RequestKeyframe);
                }
                KodoAction::RequestRebootToStock => {
                    let _ = storage.flush();
                    let _ = mzd.send_cmd_ack(HalCommand::RebootStock);
                }
                KodoAction::RequestClearPairings => {
                    subsys.on_disconnect_carplay_session(
                        None,
                        true,
                        carplay_live,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                    let _ = mzd.send_cmd(HalCommand::BtClearAll);
                }
                KodoAction::SetAudioEq { param, value } => {
                    let _ = mzd.send_cmd(HalCommand::SetEq {
                        param: gl_eq_to_mzd(param),
                        value,
                    });
                }
                KodoAction::SetVehicleSetting { key, value } => {
                    let v = match value {
                        KodoSettingValue::Bool(b) => VehicleSettingValue::Bool(b),
                        KodoSettingValue::Int(i) => VehicleSettingValue::Int(i),
                    };
                    let _ = mzd.send_cmd(HalCommand::SetVehicleSetting {
                        key: format!("{key:?}"),
                        value: v,
                    });
                }
                KodoAction::SetHudBrightness { percent } => {
                    let _ = mzd.send_cmd(HalCommand::SetHudBrightness { percent });
                }
                KodoAction::RequestUninstall => {
                    let _ = storage.flush();
                    let _ = mzd.send_cmd_ack(HalCommand::Uninstall);
                }
                KodoAction::RequestUsbUpdate => {
                    let _ = storage.flush();
                    let _ = mzd.send_cmd_ack(HalCommand::UsbUpdate);
                }
                KodoAction::RequestDeepSleep => {
                    let _ = mzd.send_cmd(HalCommand::SetScreenOff { off: true });
                }
                KodoAction::DismissFirstBootNotice | KodoAction::DismissLifecycleFailure => {}
            }
        }

        // Sync Volume HUD hold state with `mzdd` (keeps Nav/Voice/Call latched during ~3 s HUD).
        let hud_hold = engine.frame().vol_phase != VolHudPhase::Hidden;
        if hud_hold != last_hud_hold {
            last_hud_hold = hud_hold;
            let _ = mzd.send_cmd(HalCommand::SetVolumeHudHold { active: hud_hold });
        }

        while let Some(cmd) = subsys.outbox_continuity.pop_front() {
            let _ = continuity_bridge.send_command(now_ms, cmd);
        }
        for acmd in audio_player.drain_hal_commands() {
            match acmd {
                CarCommand::Audio(AudioCommand::RequestFocus { stream }) => {
                    let _ = mzd.send_cmd(HalCommand::SetAudioFocus {
                        stream: hal_stream_to_mzd(stream),
                        active: true,
                    });
                }
                CarCommand::Audio(AudioCommand::ReleaseFocus { stream }) => {
                    let _ = mzd.send_cmd(HalCommand::SetAudioFocus {
                        stream: hal_stream_to_mzd(stream),
                        active: false,
                    });
                }
                _ => {}
            }
        }
        while let Some(cmd) = subsys.outbox_hal.pop_front() {
            let _ = mzd.send_cmd(cmd);
        }

        // 5k. Update SHM fallback camera texture if DMABUF inactive, Auto Pearl/Night right-edge luma,
        //     Offline Maps viewport, and present at locked 60 Hz VSYNC.
        let screen_now = engine.frame().screen;
        let cam_visible = rev_hw || screen_now == Screen::Reverse;
        if let Some(r) = cam_reader.as_ref() {
            r.set_demand(cam_visible);
        }
        if let Some(r) = proj_reader.as_ref() {
            r.set_direct_fb(false);
        }
        let keep_cam_for_exit_blur =
            !cam_visible && engine.frame().reverse_exit_phase == ReverseExitPhase::Blurring;
        if !cam_visible && !keep_cam_for_exit_blur {
            if let DisplayBackend::KodoGles(ref mut host) = backend {
                host.release_active_camera_dmabufs(camera_ipc.as_ref());
            }
            last_cam_ipc_sig = None;
        }
        if cam_dmabuf_live {
            if !cam_visible && !keep_cam_for_exit_blur {
                cam_has_frame = false;
                last_reverse_edge_luma = None;
            } else if cam_visible && !cam_locked {
                if let DisplayBackend::KodoGles(ref mut host) = backend {
                    host.release_active_camera_dmabufs(camera_ipc.as_ref());
                }
                cam_has_frame = false;
                last_reverse_edge_luma = None;
            } else if cam_visible {
                cam_has_frame = true;
            }
        } else if !cam_locked {
            if cam_has_frame && !keep_cam_for_exit_blur {
                if let DisplayBackend::KodoGles(ref mut host) = backend {
                    host.clear_camera_to_black();
                }
                cam_has_frame = false;
            }
            last_cam_seq = 0;
            last_reverse_edge_luma = None;
        } else if cam_visible
            && let Some(r) = cam_reader.as_ref()
            && let Some(hdr) = cam_hdr
            && hdr.frame_seq != last_cam_seq
        {
            if hdr.reserved[0] == 1 {
                let uploaded = match backend {
                    DisplayBackend::KodoGles(ref mut host) => {
                        r.with_rgb565_slot_if_active(|w, h, bytes| {
                            last_reverse_edge_luma = sample_rgb565_right_edge_luma(w, h, bytes);
                            host.upload_camera_rgb565(w, h, bytes);
                        })
                    }
                    DisplayBackend::CpuDrm(_) => r.with_rgb565_slot_if_active(|w, h, bytes| {
                        last_reverse_edge_luma = sample_rgb565_right_edge_luma(w, h, bytes);
                        rgb565_to_bgra8888_nearest(w, h, bytes, &mut cam_buf);
                    }),
                };
                if let Some(seq) = uploaded {
                    last_cam_seq = seq;
                    cam_has_frame = true;
                }
            } else if let Some(seq) = r.copy_frame_if_active(&mut cam_buf) {
                last_cam_seq = seq;
                last_reverse_edge_luma = sample_bgra_right_edge_luma(&cam_buf, SCREEN_W, SCREEN_H);
                if let DisplayBackend::KodoGles(ref mut host) = backend {
                    host.upload_camera_bgra(&cam_buf);
                }
                cam_has_frame = true;
            }
        }

        let desired_edge_luma = if screen_now == Screen::Reverse && cam_locked {
            last_reverse_edge_luma
        } else if screen_now == Screen::CarPlay {
            last_carplay_edge_luma
        } else {
            None
        };
        let edge_changed = !pushed_edge_luma_init
            || match (last_pushed_edge_luma, desired_edge_luma) {
                (Some(a), Some(b)) => a.abs_diff(b) >= 2,
                (a, b) => a != b,
            };
        if edge_changed {
            pushed_edge_luma_init = true;
            last_pushed_edge_luma = desired_edge_luma;
            engine.handle_input(KodoInput::RightEdgeLuma(desired_edge_luma), elapsed_s);
        }

        if last_presented_screen != Some(screen_now) {
            gl_log!(
                "UI_SCREEN: {:?} -> {:?} (carplay_live={carplay_live} rev_hw={rev_hw})",
                last_presented_screen,
                screen_now
            );
            ui_rec.emit(FlightEvent::UiState {
                view: screen_label(screen_now).into(),
                reason: if rev_hw {
                    "reverse"
                } else if in_live_carplay {
                    "carplay"
                } else {
                    "nav"
                }
                .into(),
            });
            last_presented_screen = Some(screen_now);
        }

        // 1 Hz clock, USB library sync, and debounced `$MZD_GUEST_DIR` flush.
        let sec = elapsed_s as u64;
        if sec != last_1hz_sec {
            last_1hz_sec = sec;
            let unix_s = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0);
            let tz = TimezoneChoice::from_iana(&storage.settings().timezone);
            let clk = format_local_clock_and_date(unix_s, tz);
            engine.handle_input(
                KodoInput::ClockSync {
                    hour_24: clk.hour_24,
                    minute: clk.minute,
                    date_label: clk.date_label,
                    clock_valid: clk.valid,
                    outside_temp_f: None,
                },
                elapsed_s,
            );
            if let Some((usb_st, tracks)) = media::cached_usb_kodo_snapshot(&mut last_usb_gen) {
                engine.set_usb_tracks(usb_st, &tracks);
            }
            if storage.is_dirty() && storage.flush().is_ok() {
                let _ = mzd.send_cmd(HalCommand::SyncGuestStorage);
            }
            if let Ok(mut st) = hw_status.try_lock() {
                st.vpu_coda_ok = video_ipc.is_connected();
                if mzd.is_connected() {
                    st.vip_acks = st.vip_acks.saturating_add(1);
                }
            }
        }

        map_rt.poll_loader(&mut engine, elapsed_s);
        map_rt.sync_carplay_tbt_owner(subsys.is_carplay_tbt_active(), &mut engine, elapsed_s);
        let map_frame = map_rt.prepare_viewport_frame(&engine);

        match &mut backend {
            DisplayBackend::KodoGles(host) => {
                let flip_t0 = Instant::now();
                match host.render_and_swap_with_camera(
                    &engine,
                    rev_hw,
                    Some(&video_ipc),
                    camera_ipc.as_ref(),
                    map_frame,
                ) {
                    Ok(telem) => {
                        fps_tracker.record_frame(telem.gpu_wait_us, telem.missed_vsync);
                        if let Some(buf_idx) = bound_dmabuf_idx {
                            dmabuf_frames_presented += 1;
                            if !rev_hw {
                                waterfall.emit_stage(BootStage::FirstIdrOnGlass, Some("dmabuf"));
                            }
                            let gap_us =
                                flip_t0.duration_since(last_overlay_flip).as_micros() as u32;
                            last_overlay_flip = Instant::now();
                            ui_rec.emit(FlightEvent::DrmFlip {
                                seq: dmabuf_frames_presented as u32,
                                plane: 0,
                                fb: buf_idx,
                                flip_us: telem.gpu_wait_us as u32,
                                gap_us,
                                view: screen_label(screen_now).into(),
                                live: in_live_carplay,
                                dmabuf: true,
                            });
                        } else if proj_frame_updated && !rev_hw && in_live_carplay {
                            waterfall.emit_stage(BootStage::FirstIdrOnGlass, Some("shm"));
                        }
                    }
                    Err(e) => {
                        gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                        thread::sleep(Duration::from_millis(2));
                    }
                }
            }
            DisplayBackend::CpuDrm(cpu) => {
                if cpu.present_frame(CpuPresentArgs {
                    engine: &engine,
                    rev_hw,
                    now_live_cp: in_live_carplay,
                    carplay_live,
                    shm_carplay_live,
                    proj_frame_updated,
                    proj_buf: &proj_buf,
                    cam_live: cam_locked,
                    cam_buf: &cam_buf,
                    ui_status: &hw_status,
                    dt,
                    frame_start: now,
                }) {
                    fps_tracker.record_frame(0, false);
                    if proj_frame_updated && !rev_hw && in_live_carplay {
                        waterfall.emit_stage(BootStage::FirstIdrOnGlass, Some("cpu_shm"));
                    }
                }
            }
        }

        if let Some(rep) = fps_tracker.evaluate(mono_now_ms()) {
            match &mut backend {
                DisplayBackend::KodoGles(_) => {
                    gl_log!(
                        "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf={} overlay_frames={} kodo_gles2=true gpu_avg_us={} missed_vsync={}{})",
                        rep.fps,
                        screen_now,
                        carplay_live,
                        dmabuf_live,
                        dmabuf_frames_presented,
                        rep.avg_gpu_us,
                        rep.missed_vsync,
                        if rep.anomaly { " anomaly=1" } else { "" }
                    );
                }
                DisplayBackend::CpuDrm(cpu) => {
                    cpu.set_measured_fps(rep.fps);
                    gl_log!(
                        "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf=false overlay_frames=0 kodo_gles2=false)",
                        rep.fps,
                        screen_now,
                        carplay_live
                    );
                }
            }
        }
    }
}
