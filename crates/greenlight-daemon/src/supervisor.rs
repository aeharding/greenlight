//! Greenlight OS 60 FPS System Supervisor & DRM/KMS Compositor Loop.
//!
//! Coordinates:
//! - Renesas VIP SPI + DO_WDI hardware watchdog keepalive
//! - Native Linux DRM/KMS Primary Plane (60 fps Mazda Gen-2 UI + blur transitions)
//! - Zero-copy Hardware Overlay Plane (`DRM_FORMAT_YUV420` from `CODA960` via `video_ipc`)
//! - Unconditional FMVSS 111 Backup Camera preemption (1-ioctl overlay disable!)
//! - Zero-flood LVDS UART1 Multi-Touch + Smart CarPlay HID coalescing

use crate::display::DrmDisplay;
use crate::input::{self, UiEvent};
use crate::kodo_host::linux_gles::KodoGlesHost;
use crate::kodo_host::{
    apply_daemon_view_to_kodo, apply_radio_mode_to_kodo, CommanderHomeMode, HomeKeyAction,
    HomeKeyStateMachine, ReverseBacklightGuard, KODO_KEY_DEBOUNCE,
};
use crate::media::{self, UsbAudioPlayer};
use crate::probe;
use crate::video_ipc::{VideoEvent, VideoIpcServer, VIDEO_SOCK_PATH};
use greenlight_compositor::projection_shm::{self, PROJECTION_SHM_PATH};
use greenlight_compositor::ui::{
    self, ActiveView, HardwareStatus, HomeTile, MotionState, SettingsTab, SCREEN_H, SCREEN_W,
};
use greenlight_compositor::Canvas;
use greenlight_hal::{
    CarCommand, CarEvent, CarKey, DisplayCommand, HalEnvelope, HudCommand, HudManeuver, InputEvent,
    RotaryId, TouchPhase, TunerBand, TunerCommand,
};
use greenlight_hal_mazda_gen1::vip;
use greenlight_kodo::hal_bridge::{hal_event_to_kodo_input, kodo_action_to_hal_commands};
use greenlight_kodo::state::{
    AudioSource, HardKey, KodoAction, KodoEngine, KodoInput, Screen, TouchEventKind,
};
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::VecDeque;
use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const CAMERA_SHM_PATH: &str = "/dev/shm/greenlight-camera.bgra";
const CARPLAY_KEY_DEBOUNCE: Duration = Duration::from_millis(40);
const CARPLAY_DPAD_DEFLECTION: i8 = 127;

/// Single CarPlay Commander HID report (`K sel back home dx dy wheel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CarPlayHidReport {
    pub sel: bool,
    pub back: bool,
    pub home: bool,
    pub dx: i8,
    pub dy: i8,
    pub wheel: i8,
}

impl CarPlayHidReport {
    pub const ALL_RELEASED: Self = Self {
        sel: false,
        back: false,
        home: false,
        dx: 0,
        dy: 0,
        wheel: 0,
    };

    pub fn format_wire(self) -> String {
        format!(
            "K {} {} {} {} {} {}",
            i32::from(self.sel),
            i32::from(self.back),
            i32::from(self.home),
            self.dx,
            self.dy,
            self.wheel
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum CarPlayKeyResult {
    /// Key is not a CarPlay Commander HID key (e.g. `Home`, `Favorites`, `SwcMute`).
    NotCarPlayKey,
    /// Live CarPlay is currently inactive (Reverse, Home, Settings, or disconnected).
    NotLive,
    /// Duplicate press suppressed by the 40 ms mechanical switch debounce window.
    Debounced,
    /// Key event was consumed in CarPlay without changing effective HID state.
    NoChange,
    /// Effective HID state changed; emit this report to CarPlay + FlightRecorder.
    Send(CarPlayHidReport),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum VipFastPathAction {
    /// Not handled by CarPlay fast-path; let the event flow to the UI queue.
    PassThrough,
    /// Consumed by CarPlay fast-path without emitting a new HID report.
    ConsumedNoSend,
    /// Consumed by CarPlay fast-path; emit `report` `count` times (`count >= 1`).
    Emit {
        report: CarPlayHidReport,
        count: usize,
    },
}

/// Shared Commander HID state synchronized between the real-hardware VIP SPI
/// fast-path thread and the 60 Hz UI/control thread.
///
/// Guarantees:
/// - Both paths produce identical full `±127` D-pad deflection and preserve held
///   buttons/axes across rotary detents.
/// - Opposite D-pad directions (`left`/`right`, `up`/`down`) are tracked
///   independently so releasing one key never cancels the opposite held key.
/// - Any falling edge of `live` (`Home`, `SetView`, `SetRadioMode`, Reverse
///   preemption, or CarPlay disconnect) atomically clears held state and emits a
///   single `"K 0 0 0 0 0 0"` release report whenever any control was held.
#[derive(Debug, Default)]
pub(crate) struct CarPlayHidState {
    live: bool,
    sel: bool,
    back: bool,
    home: bool,
    left: bool,
    right: bool,
    up: bool,
    down: bool,
    last_press: Option<(CarKey, Instant)>,
}

impl CarPlayHidState {
    pub fn is_carplay_key(key: CarKey) -> bool {
        matches!(
            key,
            CarKey::CommanderPush
                | CarKey::Back
                | CarKey::CommanderUp
                | CarKey::CommanderDown
                | CarKey::CommanderLeft
                | CarKey::CommanderRight
        )
    }

    pub fn any_held(&self) -> bool {
        self.sel || self.back || self.home || self.left || self.right || self.up || self.down
    }

    fn dx(&self) -> i8 {
        match (self.left, self.right) {
            (true, false) => -CARPLAY_DPAD_DEFLECTION,
            (false, true) => CARPLAY_DPAD_DEFLECTION,
            _ => 0,
        }
    }

    fn dy(&self) -> i8 {
        match (self.up, self.down) {
            (true, false) => -CARPLAY_DPAD_DEFLECTION,
            (false, true) => CARPLAY_DPAD_DEFLECTION,
            _ => 0,
        }
    }

    pub fn current_report(&self, wheel: i8) -> CarPlayHidReport {
        CarPlayHidReport {
            sel: self.sel,
            back: self.back,
            home: self.home,
            dx: self.dx(),
            dy: self.dy(),
            wheel,
        }
    }

    /// Update the `AC Home` bit under the shared HID mutex so short-press Home pulses
    /// compose cleanly with any held Select/Back/D-pad buttons and never race `set_live(false)`.
    pub fn set_home(&mut self, pressed: bool) -> Option<CarPlayHidReport> {
        if pressed && !self.live {
            return None;
        }
        if self.home == pressed {
            return None;
        }
        self.home = pressed;
        Some(self.current_report(0))
    }

    /// Update live CarPlay gating. On any `true -> false` transition (or if any held
    /// bit is somehow set while inactive), clears all held state and returns
    /// `Some(CarPlayHidReport::ALL_RELEASED)` iff any control was held.
    pub fn set_live(&mut self, live: bool) -> Option<CarPlayHidReport> {
        let was_live = self.live;
        self.live = live;
        if !live {
            let had_held = self.any_held();
            self.sel = false;
            self.back = false;
            self.home = false;
            self.left = false;
            self.right = false;
            self.up = false;
            self.down = false;
            self.last_press = None;
            if was_live && had_held {
                return Some(CarPlayHidReport::ALL_RELEASED);
            }
        }
        None
    }

    /// Handle a Commander rotary event while preserving all held buttons & D-pad axes.
    /// Returns `Some((report, count))` with `count in 1..=8` individual `±1` detent steps.
    pub fn handle_rotary(&self, delta: i32) -> Option<(CarPlayHidReport, usize)> {
        if !self.live || delta == 0 {
            return None;
        }
        let step = delta.signum() as i8;
        let count = delta.abs().min(8) as usize;
        Some((self.current_report(step), count))
    }

    /// Handle a Commander key press/release edge using shared debounce and held state.
    pub fn handle_key(&mut self, key: CarKey, pressed: bool, now: Instant) -> CarPlayKeyResult {
        if !Self::is_carplay_key(key) {
            return CarPlayKeyResult::NotCarPlayKey;
        }
        if !self.live {
            return CarPlayKeyResult::NotLive;
        }
        if pressed {
            if let Some((prev_k, prev_t)) = self.last_press
                && prev_k == key
                && now.saturating_duration_since(prev_t) < CARPLAY_KEY_DEBOUNCE
            {
                return CarPlayKeyResult::Debounced;
            }
            self.last_press = Some((key, now));
        }

        let before = self.current_report(0);
        match key {
            CarKey::CommanderPush => self.sel = pressed,
            CarKey::Back => self.back = pressed,
            CarKey::CommanderLeft => self.left = pressed,
            CarKey::CommanderRight => self.right = pressed,
            CarKey::CommanderUp => self.up = pressed,
            CarKey::CommanderDown => self.down = pressed,
            _ => unreachable!(),
        }
        let after = self.current_report(0);
        if after != before {
            CarPlayKeyResult::Send(after)
        } else {
            CarPlayKeyResult::NoChange
        }
    }
}

/// Evaluate a raw VIP SPI input on the CarPlay fast-path and invoke `emit`
/// **while holding `hid_state`'s mutex** so wire UDP packet order is strictly
/// linearizable with `sync_carplay_hid_live(false)` across threads (zero race
/// where a key press could land on the wire after `"K 0 0 0 0 0 0"`).
pub(crate) fn process_vip_carplay_fastpath_with<F>(
    inp: &InputEvent,
    live_flag: &AtomicBool,
    reverse_engaged: bool,
    hid_state: &Mutex<CarPlayHidState>,
    now: Instant,
    mut emit: F,
) -> VipFastPathAction
where
    F: FnMut(CarPlayHidReport, usize),
{
    if reverse_engaged || !live_flag.load(Ordering::Acquire) {
        return VipFastPathAction::PassThrough;
    }
    let Ok(mut st) = hid_state.lock() else {
        return VipFastPathAction::PassThrough;
    };
    if !st.live {
        return VipFastPathAction::PassThrough;
    }
    let action = match *inp {
        InputEvent::Rotary {
            id: greenlight_hal::RotaryId::Commander,
            delta,
        } => match st.handle_rotary(delta) {
            Some((report, count)) => VipFastPathAction::Emit { report, count },
            None => VipFastPathAction::ConsumedNoSend,
        },
        InputEvent::Button { key, pressed } => match st.handle_key(key, pressed, now) {
            CarPlayKeyResult::Send(report) => VipFastPathAction::Emit { report, count: 1 },
            CarPlayKeyResult::Debounced | CarPlayKeyResult::NoChange => {
                VipFastPathAction::ConsumedNoSend
            }
            CarPlayKeyResult::NotCarPlayKey | CarPlayKeyResult::NotLive => {
                VipFastPathAction::PassThrough
            }
        },
        _ => VipFastPathAction::PassThrough,
    };
    if let VipFastPathAction::Emit { report, count } = action {
        emit(report, count);
    }
    action
}

#[cfg(test)]
pub(crate) fn process_vip_carplay_fastpath(
    inp: &InputEvent,
    live_flag: &AtomicBool,
    reverse_engaged: bool,
    hid_state: &Mutex<CarPlayHidState>,
    now: Instant,
) -> VipFastPathAction {
    process_vip_carplay_fastpath_with(inp, live_flag, reverse_engaged, hid_state, now, |_, _| {})
}

fn emit_carplay_hid_report(
    sock: Option<&UdpSocket>,
    rec: &FlightEmitter,
    report: CarPlayHidReport,
) {
    input::send_carplay_hid(sock, &report.format_wire());
    rec.emit(FlightEvent::KnobHid {
        sel: report.sel,
        back: report.back,
        home: report.home,
        dx: report.dx,
        dy: report.dy,
        wheel: report.wheel,
    });
}

fn sync_carplay_hid_live(
    now_live: bool,
    live_flag: &AtomicBool,
    hid_state: &Mutex<CarPlayHidState>,
    sock: Option<&UdpSocket>,
    rec: &FlightEmitter,
) {
    live_flag.store(now_live, Ordering::Release);
    if let Ok(mut st) = hid_state.lock()
        && let Some(release_report) = st.set_live(now_live)
    {
        emit_carplay_hid_report(sock, rec, release_report);
    }
}

fn emit_hal_command(ts_ms: u64, cmd: CarCommand) {
    if let Ok(line) = HalEnvelope::command(ts_ms, cmd).to_ndjson_line() {
        print!("{line}");
    }
}

pub fn run_cmu_supervisor() {
    let hw_status = Arc::new(Mutex::new(HardwareStatus::default()));
    let vip_telem = Arc::new(vip::linux::VipLiveTelemetry::default());

    // 1. Start Renesas VIP SPI + DO_WDI hardware watchdog thread IMMEDIATELY (T=0)!
    //    Display open (Kodo GLES2 DRM/GBM/EGL primary, or legacy CPU fallback) runs pinned
    //    on `_ui_thread` so the Mesa `etnaviv` EGL context stays 100% single-thread local.
    //    Direct CarPlay HID fast-path forwards Commander knob & directional/push/back
    //    events straight over localhost UDP (<50 us) instead of waiting 6-17 ms for the
    //    overlay loop's VSYNC / IPC poll wakeup, sharing `CarPlayHidState` with the UI loop!
    let in_live_carplay_flag = Arc::new(AtomicBool::new(false));
    let carplay_hid = Arc::new(Mutex::new(CarPlayHidState::default()));
    let vip_telem_bg = Arc::clone(&vip_telem);
    let vip_carplay_flag = Arc::clone(&in_live_carplay_flag);
    let vip_carplay_hid = Arc::clone(&carplay_hid);
    let vip_handle = thread::spawn(move || {
        let direct_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let vip_rec = FlightEmitter::new("daemon");
        let mut bookmark_hold_start: Option<(CarKey, Instant)> = None;
        match vip::linux::VipSpiBus::open(vip::VIP_SPI_DEV, vip::VIP_IRQ_GPIO) {
            Ok(mut bus) => {
                let mut st = vip::VipLinkState::new();
                if let Err(e) = bus.run_keepalive_with_hook(
                    &mut st,
                    Duration::from_secs(36000),
                    true,
                    Some(&vip_telem_bg),
                    |inp| {
                        // Record every Commander rotary/button input for deterministic replay
                        // and allow holding Favorites (star) or Mute >= 1.5s to pin an in-car incident!
                        match *inp {
                            InputEvent::Rotary { delta, .. } => {
                                vip_rec.emit(FlightEvent::VipRaw {
                                    id: 0x0041,
                                    data: vec![delta as u8],
                                });
                            }
                            InputEvent::Button { key, pressed } => {
                                vip_rec.emit(FlightEvent::VipRaw {
                                    id: 0x0040,
                                    data: vec![key as u8, u8::from(pressed)],
                                });
                                if matches!(key, CarKey::Favorites | CarKey::SwcMute) {
                                    if pressed {
                                        bookmark_hold_start = Some((key, Instant::now()));
                                    } else if let Some((k, t0)) = bookmark_hold_start.take()
                                        && k == key
                                        && t0.elapsed() >= Duration::from_millis(1500)
                                    {
                                        println!("GREENLIGHT_INCAR_BOOKMARK: hold_{key:?}");
                                        vip_rec.emit(FlightEvent::Mark {
                                            reason: format!("incar_hold_{key:?}"),
                                            manual: true,
                                        });
                                        return true;
                                    }
                                }
                            }
                            _ => {}
                        }

                        let rev_now = vip_telem_bg.reverse_engaged.load(Ordering::Relaxed);
                        !matches!(
                            process_vip_carplay_fastpath_with(
                                inp,
                                &vip_carplay_flag,
                                rev_now,
                                &vip_carplay_hid,
                                Instant::now(),
                                |report, count| {
                                    for _ in 0..count {
                                        emit_carplay_hid_report(
                                            direct_hid_sock.as_ref(),
                                            &vip_rec,
                                            report,
                                        );
                                    }
                                },
                            ),
                            VipFastPathAction::PassThrough
                        )
                    },
                ) {
                    eprintln!("VIP_LOOP_ERR: {e}");
                }
            }
            Err(e) => eprintln!("VIP_OPEN_ERR: {e}"),
        }
    });

    // 3. Probe silicon in background so 60 FPS animation starts with ZERO stall!
    let probe_status = Arc::clone(&hw_status);
    thread::spawn(move || {
        thread::sleep(Duration::from_millis(80));
        probe::run_hw_probe(Some(&probe_status));
        println!("=== GREENLIGHT_CMU_SUPERVISOR_RUNNING ===");
        loop {
            thread::sleep(Duration::from_secs(2));
            probe::refresh_subsystems(Some(&probe_status), None);
        }
    });

    // 4. Open zero-copy CODA960 DMABUF video IPC server + fallback SHM readers
    let mut video_ipc = VideoIpcServer::bind(VIDEO_SOCK_PATH);
    let proj_reader = projection_shm::linux::ProjectionShmReader::open_or_create(PROJECTION_SHM_PATH).ok();
    let cam_reader = projection_shm::linux::ProjectionShmReader::open_or_create(CAMERA_SHM_PATH).ok();
    let mut proj_buf = vec![0u32; SCREEN_W * SCREEN_H];
    let mut cam_buf = vec![0u32; SCREEN_W * SCREEN_H];

    let ui_events: Arc<Mutex<VecDeque<UiEvent>>> = Arc::new(Mutex::new(VecDeque::new()));
    let desired_brightness = Arc::new(AtomicU16::new(5000));
    let rev_override = Arc::new(AtomicBool::new(false));

    // 4a. Zero-flood LVDS UART1 Multi-Touch + Brightness thread
    input::spawn_lvds_touch_thread(
        Arc::clone(&ui_events),
        Arc::clone(&desired_brightness),
        Arc::clone(&in_live_carplay_flag),
    );

    // 4b. Control UDP socket (`127.0.0.1:49875`)
    input::spawn_control_udp_thread(Arc::clone(&ui_events));

    // 5. Locked 60 FPS DRM/KMS compositor + 0-copy YUV420 hardware overlay loop!
    let boot_t = Instant::now();
    let mut last_frame = Instant::now();
    let mut fps_frames = 0u32;
    let mut fps_timer = Instant::now();
    let ui_status = Arc::clone(&hw_status);
    let ui_telem = Arc::clone(&vip_telem);
    let hid_sock = UdpSocket::bind("127.0.0.1:0").ok();

    let _ui_thread = thread::spawn(move || {
        // Primary path (Issue #7): Hardware Vivante GC2000 GLES2 Kodo Obsidian v1.3 compositor!
        // Created, made current, rendered, swapped, and dropped strictly on this single thread.
        // P0-3: Validate initial modeset `render_and_swap()` BEFORE committing to the Kodo loop so
        // any GBM/AddFB2/SetCrtc error drops `KodoGlesHost` (releasing DRM master) and falls back
        // cleanly to CPU `DrmDisplay::open()`.
        let init_rev = ui_telem.reverse_engaged.load(Ordering::Relaxed)
            || rev_override.load(Ordering::Relaxed);
        let kodo_ready = KodoGlesHost::try_open().and_then(|mut host| {
            let mut engine = KodoEngine::new_live();
            if init_rev {
                engine.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.0);
            }
            engine.step(1.0 / 60.0, 0.0);
            host.render_and_swap(&engine, init_rev, None)
                .map_err(|e| format!("initial modeset swap failed: {e}"))?;
            println!("GREENLIGHT_UI_PAINTED_800x480_DRM");
            Ok((host, engine))
        });

        match kodo_ready {
            Ok((kodo_host, kodo_engine)) => {
                run_kodo_gles_compositor_loop(
                    kodo_host,
                    kodo_engine,
                    init_rev,
                    video_ipc,
                    proj_reader,
                    cam_reader,
                    proj_buf,
                    cam_buf,
                    ui_events,
                    desired_brightness,
                    rev_override,
                    in_live_carplay_flag,
                    carplay_hid,
                    ui_status,
                    ui_telem,
                    hid_sock,
                    boot_t,
                );
                return;
            }
            Err(err) => {
                eprintln!("GREENLIGHT_KODO_FALLBACK_CPU: {err}");
            }
        }

        // Fallback path: legacy CPU DRM/KMS compositor (`GREENLIGHT_UI=legacy` or no etnaviv)
        let mut drm = DrmDisplay::open();
        let mut renderer = ui::UiRenderer::new();
        let mut motion = MotionState::default();
        if let Some(ref mut disp) = drm {
            let snap = ui_status.lock().unwrap().clone();
            let mut canvas = Canvas {
                width: SCREEN_W,
                height: SCREEN_H,
                pixels: &mut disp.scratch,
            };
            renderer.render(
                &mut canvas,
                ActiveView::Home(HomeTile::CarPlay),
                &snap,
                &motion,
                None,
                None,
            );
            disp.present();
            println!("GREENLIGHT_UI_PAINTED_800x480_DRM");
        } else {
            eprintln!("GREENLIGHT_DRM_OPEN_ERR: /dev/dri/card0 unavailable");
        }

        let mut active_view = ActiveView::Home(HomeTile::CarPlay);
        let mut home_idx: usize = 0;
        let mut settings_idx: usize = 0;
        let mut track_idx: usize = 0;
        let mut radio_mode = false;
        let mut fm_freq_khz: u32 = 88700;
        let mut audio_player = UsbAudioPlayer::new();
        let mut was_carplay_live = false;
        let mut last_proj_seq: u32 = 0;
        let mut last_cam_seq: u32 = 0;
        let mut last_presented_view: Option<ActiveView> = None;
        let mut last_native_key_press: Option<(CarKey, Instant)> = None;
        let mut native_touch_down = false;

        // Zero-copy CODA960 DMABUF overlay state (3-frame VSYNC-paced FIFO — preserves burst motion!)
        let mut dmabuf_stream_live = false;
        let mut held_overlay_buf: Option<u32> = None;
        let mut pending_overlay_queue: VecDeque<u32> = VecDeque::with_capacity(4);
        let mut overlay_frames_presented = 0u64;
        let mut last_status_sec = u32::MAX;
        let ui_rec = FlightEmitter::new("daemon");
        let mut last_overlay_flip = Instant::now();
        let mut legacy_backlight =
            ReverseBacklightGuard::new(desired_brightness.load(Ordering::Relaxed));

        loop {
            let now = Instant::now();
            let dt = now.duration_since(last_frame).as_secs_f32();
            last_frame = now;

            let elapsed = boot_t.elapsed().as_secs() as u32;
            let mut rev_hw = ui_telem.reverse_engaged.load(Ordering::Relaxed)
                || rev_override.load(Ordering::Relaxed);
            if let Some(eff_br) = legacy_backlight.on_reverse_changed(rev_hw) {
                desired_brightness.store(eff_br, Ordering::Relaxed);
                ui_status.lock().unwrap().brightness = eff_br;
            }

            // 5a. Drain all pending CODA960 DMABUF video IPC messages into a 3-frame VSYNC-paced FIFO
            if let Some(ref mut ipc) = video_ipc {
                if ipc.accept_if_ready() {
                    if let Some(prev) = held_overlay_buf.take() {
                        ipc.send_release(prev);
                    }
                    while let Some(prev) = pending_overlay_queue.pop_front() {
                        ipc.send_release(prev);
                    }
                    dmabuf_stream_live = false;
                    if let Some(ref mut d) = drm {
                        d.clear_overlay_buffers();
                    }
                }
                while let Some(ev) = ipc.try_recv() {
                    match ev {
                        VideoEvent::Registered { info, fds } => {
                            if let Some(prev) = held_overlay_buf.take() {
                                ipc.send_release(prev);
                            }
                            while let Some(prev) = pending_overlay_queue.pop_front() {
                                ipc.send_release(prev);
                            }
                            if let Some(ref mut d) = drm {
                                match d.import_yuv420_dmabufs(
                                    &fds,
                                    info.width,
                                    info.height,
                                    info.y_stride,
                                    info.u_offset,
                                    info.v_offset,
                                    info.uv_stride,
                                    info.buf_size as usize,
                                ) {
                                    Ok(n) if n > 0 => {
                                        dmabuf_stream_live = true;
                                    }
                                    Ok(_) => {
                                        dmabuf_stream_live = false;
                                    }
                                    Err(e) => {
                                        eprintln!("GREENLIGHT_DRM_IMPORT_ERR: {e}");
                                        dmabuf_stream_live = false;
                                    }
                                }
                            }
                            // Close received fds after DRM PRIME import + mmap (kernel retains refs!)
                            for fd in fds {
                                unsafe {
                                    libc::close(fd);
                                }
                            }
                        }
                        VideoEvent::Present { buf_idx } => {
                            // Latest-frame-wins (depth 1): with lag=0 CODA960 decoding in ~4.5 ms,
                            // always present the freshest decoded frame on the next VSYNC instead
                            // of holding an extra 16.7 ms queue slot!
                            while !pending_overlay_queue.is_empty() {
                                if let Some(oldest) = pending_overlay_queue.pop_front() {
                                    ipc.send_release(oldest);
                                }
                            }
                            pending_overlay_queue.push_back(buf_idx);
                            dmabuf_stream_live = true;
                        }
                        VideoEvent::Stopped => {
                            dmabuf_stream_live = false;
                            held_overlay_buf = None;
                            pending_overlay_queue.clear();
                            if let Some(ref mut d) = drm {
                                d.clear_overlay_buffers();
                            }
                            println!("GREENLIGHT_VIDEO_IPC_STOPPED");
                        }
                    }
                }
            }

            // Fallback SHM projection check (used if OpenH264 SW decoder is active instead of CODA960 DMABUF)
            let proj_hdr = proj_reader.as_ref().map(|r| r.header());
            let shm_carplay_live = proj_hdr
                .map(|h| h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0)
                .unwrap_or(false);
            let carplay_live = dmabuf_stream_live || shm_carplay_live;

            let cam_hdr = cam_reader.as_ref().map(|r| r.header());
            let cam_live = cam_hdr
                .map(|h| h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0)
                .unwrap_or(false);

            let (audio_playing, audio_progress) = audio_player.poll();

            // Auto-focus CarPlay the moment a real iPhone starts streaming!
            if carplay_live && !was_carplay_live {
                println!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY! (dmabuf={dmabuf_stream_live})");
                active_view = ActiveView::CarPlay;
                motion.trigger_transition();
            }
            was_carplay_live = carplay_live;

            // Synchronize live CarPlay gate BEFORE draining interactive events so hardware
            // Reverse preemption or CarPlay disconnect immediately releases any held keys!
            sync_carplay_hid_live(
                !rev_hw && matches!(active_view, ActiveView::CarPlay) && carplay_live,
                &in_live_carplay_flag,
                &carplay_hid,
                hid_sock.as_ref(),
                &ui_rec,
            );

            // Drain hardware VIP Commander Knob events into unified UI queue
            if let Ok(mut vip_q) = ui_telem.input_queue.lock() {
                while let Some(inp) = vip_q.pop_front() {
                    if let Ok(mut uq) = ui_events.lock() {
                        match inp {
                            InputEvent::Rotary { id, delta } => match id {
                                RotaryId::Commander => {
                                    uq.push_back(UiEvent::Knob(delta.clamp(-127, 127) as i8));
                                }
                                RotaryId::Volume => {
                                    uq.push_back(UiEvent::Volume(delta.clamp(-127, 127) as i8));
                                }
                            },
                            InputEvent::Button { key, pressed } => {
                                uq.push_back(UiEvent::Key { key, pressed });
                            }
                            InputEvent::Touch { x, y, phase, .. } => {
                                uq.push_back(UiEvent::Touch {
                                    down: matches!(phase, TouchPhase::Down | TouchPhase::Move),
                                    x,
                                    y,
                                });
                            }
                        }
                    }
                }
            }

            // Process interactive events
            let pending: Vec<UiEvent> = ui_events
                .lock()
                .map(|mut q| q.drain(..).collect())
                .unwrap_or_default();

            for ev in pending {
                match ev {
                    UiEvent::SetBrightness(val) => {
                        let eff = legacy_backlight.on_set_brightness(val);
                        desired_brightness.store(eff, Ordering::Relaxed);
                        ui_status.lock().unwrap().brightness = eff;
                        println!("GREENLIGHT_BRIGHTNESS: {eff}");
                    }
                    UiEvent::SetReverseOverride(on) => {
                        rev_override.store(on, Ordering::Relaxed);
                        rev_hw = ui_telem.reverse_engaged.load(Ordering::Relaxed) || on;
                        if let Some(eff_br) = legacy_backlight.on_reverse_changed(rev_hw) {
                            desired_brightness.store(eff_br, Ordering::Relaxed);
                            ui_status.lock().unwrap().brightness = eff_br;
                        }
                        sync_carplay_hid_live(
                            !rev_hw && matches!(active_view, ActiveView::CarPlay) && carplay_live,
                            &in_live_carplay_flag,
                            &carplay_hid,
                            hid_sock.as_ref(),
                            &ui_rec,
                        );
                    }
                    UiEvent::SetRadioMode(on) => {
                        radio_mode = on;
                        if on && audio_player.is_playing() {
                            audio_player.stop();
                        }
                        active_view = ActiveView::Entertainment;
                        sync_carplay_hid_live(
                            false,
                            &in_live_carplay_flag,
                            &carplay_hid,
                            hid_sock.as_ref(),
                            &ui_rec,
                        );
                        if on {
                            emit_hal_command(
                                boot_t.elapsed().as_millis() as u64,
                                CarCommand::Tuner(TunerCommand::SetFrequency {
                                    band: TunerBand::Fm,
                                    freq_khz: fm_freq_khz,
                                }),
                            );
                        }
                    }
                    UiEvent::SetView(v) => {
                        let page_changed =
                            std::mem::discriminant(&active_view) != std::mem::discriminant(&v);
                        if let ActiveView::Home(t) = v {
                            home_idx = HomeTile::ALL.iter().position(|x| *x == t).unwrap_or(0);
                        } else if let ActiveView::Settings(tab) = v {
                            settings_idx = SettingsTab::ALL.iter().position(|x| *x == tab).unwrap_or(0);
                        }
                        active_view = v;
                        sync_carplay_hid_live(
                            !rev_hw && matches!(active_view, ActiveView::CarPlay) && carplay_live,
                            &in_live_carplay_flag,
                            &carplay_hid,
                            hid_sock.as_ref(),
                            &ui_rec,
                        );
                        if page_changed {
                            motion.trigger_transition();
                        }
                        if matches!(v, ActiveView::CarPlay) && carplay_live {
                            if audio_player.is_playing() {
                                audio_player.stop();
                            }
                            input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                        }
                    }
                    UiEvent::Volume(_) => {}
                    UiEvent::Knob(delta) => {
                        if !rev_hw && matches!(active_view, ActiveView::CarPlay) && carplay_live {
                            if let Ok(st) = carplay_hid.lock()
                                && let Some((report, count)) = st.handle_rotary(i32::from(delta))
                            {
                                for _ in 0..count {
                                    emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                                }
                            }
                        } else {
                            match active_view {
                                ActiveView::Home(_) => {
                                    let next = (home_idx as i32 + delta as i32)
                                        .clamp(0, (HomeTile::ALL.len() - 1) as i32)
                                        as usize;
                                    home_idx = next;
                                    active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                }
                                ActiveView::Settings(_) => {
                                    let next = (settings_idx as i32 + delta as i32)
                                        .clamp(0, (SettingsTab::ALL.len() - 1) as i32)
                                        as usize;
                                    settings_idx = next;
                                    active_view = ActiveView::Settings(SettingsTab::ALL[settings_idx]);
                                }
                                ActiveView::Entertainment => {
                                    if radio_mode {
                                        let next = (fm_freq_khz as i32 + (delta as i32) * 200)
                                            .clamp(88100, 107900)
                                            as u32;
                                        fm_freq_khz = next;
                                        emit_hal_command(
                                            boot_t.elapsed().as_millis() as u64,
                                            CarCommand::Tuner(TunerCommand::SetFrequency {
                                                band: TunerBand::Fm,
                                                freq_khz: fm_freq_khz,
                                            }),
                                        );
                                    } else {
                                        let tracks = media::scan_usb_music();
                                        if !tracks.is_empty() {
                                            track_idx = (track_idx as i32 + delta as i32)
                                                .clamp(0, (tracks.len() - 1) as i32)
                                                as usize;
                                            if audio_player.is_playing() {
                                                audio_player.play(&tracks[track_idx].1);
                                            }
                                        }
                                    }
                                }
                                ActiveView::Navigation => {
                                    motion.map_target_zoom =
                                        (motion.map_target_zoom + delta as f32 * 0.22).clamp(0.65, 2.8);
                                }
                                _ => {}
                            }
                        }
                    }
                    UiEvent::Key { key, pressed } => {
                        if key == CarKey::Home && pressed {
                            if let Some((prev_k, prev_t)) = last_native_key_press
                                && prev_k == key
                                && prev_t.elapsed() < CARPLAY_KEY_DEBOUNCE
                            {
                                continue;
                            }
                            last_native_key_press = Some((key, Instant::now()));
                            active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                            sync_carplay_hid_live(
                                false,
                                &in_live_carplay_flag,
                                &carplay_hid,
                                hid_sock.as_ref(),
                                &ui_rec,
                            );
                            motion.trigger_transition();
                        } else if !rev_hw
                            && matches!(active_view, ActiveView::CarPlay)
                            && carplay_live
                        {
                            if let Ok(mut st) = carplay_hid.lock()
                                && let CarPlayKeyResult::Send(report) =
                                    st.handle_key(key, pressed, Instant::now())
                            {
                                emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                            }
                        } else if pressed {
                            if let Some((prev_k, prev_t)) = last_native_key_press
                                && prev_k == key
                                && prev_t.elapsed() < CARPLAY_KEY_DEBOUNCE
                            {
                                continue;
                            }
                            last_native_key_press = Some((key, Instant::now()));
                            match key {
                                CarKey::Back => {
                                    active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                    motion.trigger_transition();
                                }
                                CarKey::CommanderPush => {
                                    if let ActiveView::Home(tile) = active_view {
                                        active_view = match tile {
                                            HomeTile::CarPlay => ActiveView::CarPlay,
                                            HomeTile::Entertainment => ActiveView::Entertainment,
                                            HomeTile::Camera => ActiveView::BackupCamera,
                                            HomeTile::Navigation => ActiveView::Navigation,
                                            HomeTile::Settings => {
                                                ActiveView::Settings(SettingsTab::ALL[settings_idx])
                                            }
                                        };
                                        sync_carplay_hid_live(
                                            !rev_hw
                                                && matches!(active_view, ActiveView::CarPlay)
                                                && carplay_live,
                                            &in_live_carplay_flag,
                                            &carplay_hid,
                                            hid_sock.as_ref(),
                                            &ui_rec,
                                        );
                                        motion.trigger_transition();
                                        if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                            if audio_player.is_playing() {
                                                audio_player.stop();
                                            }
                                            input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                                        }
                                        if matches!(active_view, ActiveView::Navigation) {
                                            emit_hal_command(
                                                boot_t.elapsed().as_millis() as u64,
                                                CarCommand::Hud(HudCommand::SetNavGuidance {
                                                    active: true,
                                                    maneuver: HudManeuver::Right,
                                                    distance_m: 640,
                                                    road_name: Some("E Washington Ave".into()),
                                                    speed_limit_kph: Some(55),
                                                }),
                                            );
                                        }
                                    } else if matches!(active_view, ActiveView::Entertainment) {
                                        if radio_mode {
                                            let cur_i = media::FM_PRESETS
                                                .iter()
                                                .position(|&f| f == fm_freq_khz)
                                                .map(|i| (i + 1) % media::FM_PRESETS.len())
                                                .unwrap_or(0);
                                            fm_freq_khz = media::FM_PRESETS[cur_i];
                                            emit_hal_command(
                                                boot_t.elapsed().as_millis() as u64,
                                                CarCommand::Tuner(TunerCommand::SetFrequency {
                                                    band: TunerBand::Fm,
                                                    freq_khz: fm_freq_khz,
                                                }),
                                            );
                                        } else if audio_player.is_playing() {
                                            audio_player.stop();
                                            println!("GREENLIGHT_AUDIO_PAUSE");
                                        } else {
                                            let tracks = media::scan_usb_music();
                                            if let Some((_, path)) = tracks.get(track_idx) {
                                                audio_player.play(path);
                                            }
                                        }
                                    }
                                }
                                CarKey::CommanderLeft | CarKey::CommanderRight => {
                                    let dir: i32 = if key == CarKey::CommanderRight { 1 } else { -1 };
                                    if matches!(active_view, ActiveView::Settings(SettingsTab::Display)) {
                                        let cur = desired_brightness.load(Ordering::Relaxed) as i32;
                                        let next = (cur + dir * 400).clamp(200, 5000) as u16;
                                        desired_brightness.store(next, Ordering::Relaxed);
                                        ui_status.lock().unwrap().brightness = next;
                                        println!("GREENLIGHT_BRIGHTNESS: {next}");
                                    } else if matches!(active_view, ActiveView::Entertainment) {
                                        radio_mode = dir > 0;
                                        if radio_mode && audio_player.is_playing() {
                                            audio_player.stop();
                                        }
                                    } else if matches!(active_view, ActiveView::Navigation) {
                                        motion.map_pan_x =
                                            (motion.map_pan_x + dir as f32 * 24.0).clamp(-160.0, 160.0);
                                    }
                                }
                                CarKey::CommanderUp | CarKey::CommanderDown => {
                                    let dir: f32 = if key == CarKey::CommanderUp { 1.0 } else { -1.0 };
                                    if matches!(active_view, ActiveView::Navigation) {
                                        motion.map_pan_y =
                                            (motion.map_pan_y + dir * 24.0).clamp(-160.0, 160.0);
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                    UiEvent::Touch { down, x, y } => {
                        if !rev_hw && matches!(active_view, ActiveView::CarPlay) && carplay_live {
                            native_touch_down = false;
                            input::send_carplay_hid(
                                hid_sock.as_ref(),
                                &format!("T {} {} {}", i32::from(down), x, y),
                            );
                        } else {
                            let down_edge = down && !native_touch_down;
                            native_touch_down = down;
                            if down
                                && matches!(active_view, ActiveView::Settings(SettingsTab::Display))
                                && (280..=770).contains(&x)
                                && (176..=244).contains(&y)
                            {
                                let frac = ((x.saturating_sub(286)) as f32 / 474.0).clamp(0.04, 1.0);
                                let val = (frac * 5000.0).round() as u16;
                                desired_brightness.store(val, Ordering::Relaxed);
                                ui_status.lock().unwrap().brightness = val;
                                println!("GREENLIGHT_BRIGHTNESS: {val}");
                            } else if down
                                && matches!(active_view, ActiveView::Entertainment)
                                && radio_mode
                                && (64..=736).contains(&x)
                                && (275..=340).contains(&y)
                            {
                                let frac = (x - 64) as f32 / 672.0;
                                let steps = (frac * 99.0).round() as u32;
                                fm_freq_khz = (88100 + steps * 200).clamp(88100, 107900);
                                emit_hal_command(
                                    boot_t.elapsed().as_millis() as u64,
                                    CarCommand::Tuner(TunerCommand::SetFrequency {
                                        band: TunerBand::Fm,
                                        freq_khz: fm_freq_khz,
                                    }),
                                );
                            } else if down_edge {
                                if y < 58 && !matches!(active_view, ActiveView::Home(_)) {
                                    active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                    motion.trigger_transition();
                                } else if matches!(active_view, ActiveView::Home(_)) && x < 480 {
                                    let rel = ((y as f32 - 240.0) / 68.0).round() as i32;
                                    let idx = (home_idx as i32 + rel)
                                        .clamp(0, (HomeTile::ALL.len() - 1) as i32)
                                        as usize;
                                    if idx == home_idx {
                                        let tile = HomeTile::ALL[home_idx];
                                        active_view = match tile {
                                            HomeTile::CarPlay => ActiveView::CarPlay,
                                            HomeTile::Entertainment => ActiveView::Entertainment,
                                            HomeTile::Camera => ActiveView::BackupCamera,
                                            HomeTile::Navigation => ActiveView::Navigation,
                                            HomeTile::Settings => {
                                                ActiveView::Settings(SettingsTab::ALL[settings_idx])
                                            }
                                        };
                                        motion.trigger_transition();
                                        sync_carplay_hid_live(
                                            !rev_hw
                                                && matches!(active_view, ActiveView::CarPlay)
                                                && carplay_live,
                                            &in_live_carplay_flag,
                                            &carplay_hid,
                                            hid_sock.as_ref(),
                                            &ui_rec,
                                        );
                                        if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                            if audio_player.is_playing() {
                                                audio_player.stop();
                                            }
                                            input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                                        }
                                    } else {
                                        home_idx = idx;
                                        active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                                    }
                                } else if matches!(active_view, ActiveView::Settings(_))
                                    && x < 260
                                    && y > 80
                                {
                                    let tab_idx = (((y.saturating_sub(90)) / 64) as usize)
                                        .min(SettingsTab::ALL.len() - 1);
                                    settings_idx = tab_idx;
                                    active_view = ActiveView::Settings(SettingsTab::ALL[settings_idx]);
                                } else if matches!(active_view, ActiveView::Entertainment) && y > 60 {
                                    if y < 108 && x < 230 {
                                        radio_mode = x >= 122;
                                        if radio_mode && audio_player.is_playing() {
                                            audio_player.stop();
                                        }
                                    } else if radio_mode {
                                        if (56..=748).contains(&x) && (384..=436).contains(&y) {
                                            let preset_idx = (((x - 56) / 114) as usize)
                                                .min(media::FM_PRESETS.len() - 1);
                                            fm_freq_khz = media::FM_PRESETS[preset_idx];
                                            emit_hal_command(
                                                boot_t.elapsed().as_millis() as u64,
                                                CarCommand::Tuner(TunerCommand::SetFrequency {
                                                    band: TunerBand::Fm,
                                                    freq_khz: fm_freq_khz,
                                                }),
                                            );
                                        }
                                    } else {
                                        let tracks = media::scan_usb_music();
                                        if x < 410 {
                                            if audio_player.is_playing() {
                                                audio_player.stop();
                                                println!("GREENLIGHT_AUDIO_PAUSE");
                                            } else if let Some((_, path)) = tracks.get(track_idx) {
                                                audio_player.play(path);
                                            }
                                        } else if y >= 132 && !tracks.is_empty() {
                                            let idx = (((y - 132) / 46) as usize)
                                                .min(tracks.len() - 1);
                                            track_idx = idx;
                                            audio_player.play(&tracks[track_idx].1);
                                        }
                                    }
                                } else if matches!(active_view, ActiveView::Navigation) && y > 60 {
                                    if x > 620 {
                                        motion.map_target_zoom =
                                            (motion.map_target_zoom + 0.35).clamp(0.65, 2.8);
                                    } else if x < 180 {
                                        motion.map_target_zoom =
                                            (motion.map_target_zoom - 0.35).clamp(0.65, 2.8);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // FMVSS 111: Hardware Reverse Gear ALWAYS wins unconditionally!
            let rendered_view = if rev_hw {
                ActiveView::BackupCamera
            } else {
                active_view
            };

            let cam_visible = matches!(rendered_view, ActiveView::BackupCamera);
            if let Some(r) = cam_reader.as_ref() {
                r.set_demand(cam_visible);
            }

            let in_live_carplay = matches!(rendered_view, ActiveView::CarPlay) && carplay_live;
            sync_carplay_hid_live(
                in_live_carplay,
                &in_live_carplay_flag,
                &carplay_hid,
                hid_sock.as_ref(),
                &ui_rec,
            );
            // Never let legacy SHM decoder touch /dev/mem directly when DRM owns display!
            if let Some(r) = proj_reader.as_ref() {
                r.set_direct_fb(false);
            }

            // 5b. Zero-copy Hardware Overlay Plane arbitration!
            let use_hw_overlay = in_live_carplay
                && !rev_hw
                && dmabuf_stream_live
                && drm.as_ref().map(|d| d.has_yuv420_overlay()).unwrap_or(false);

            // Avoid per-frame heap/localtime overhead during fullscreen hardware-overlay CarPlay
            if !use_hw_overlay || elapsed != last_status_sec {
                last_status_sec = elapsed;
                let (clock_h, clock_m) = unsafe {
                    let t = libc::time(std::ptr::null_mut());
                    let mut tm: libc::tm = std::mem::zeroed();
                    if t > 1_600_000_000 && !libc::localtime_r(&t, &mut tm).is_null() {
                        (tm.tm_hour as u32, tm.tm_min as u32)
                    } else {
                        (10, 10)
                    }
                };
                let mut g = ui_status.lock().unwrap();
                g.vip_uptime_s = elapsed;
                g.vip_acks = ui_telem.rx_acks.load(Ordering::Relaxed);
                g.wdi_kicks = ui_telem.wdi_kicks.load(Ordering::Relaxed);
                g.carplay_connected = carplay_live;
                g.camera_streaming = cam_live;
                g.playing_track_idx = track_idx;
                g.audio_playing = audio_playing;
                g.audio_progress = audio_progress;
                g.radio_mode = radio_mode;
                g.fm_freq_khz = fm_freq_khz;
                g.fm_station = media::lookup_fm_station(fm_freq_khz).to_string();
                g.clock_hour = clock_h;
                g.clock_min = clock_m;
            }

            let mut disable_overlay_after_present = false;
            if !use_hw_overlay {
                // Leaving live hardware-overlay CarPlay -> Home/Native:
                // 1. Snapshot the live CODA960 YUV420 overlay buffer into `d.scratch` for Layer 0 blur.
                // 2. Keep `plane-1` visible until `plane-0` has rendered AND flipped Frame 0 onto glass!
                //    This eliminates the 1-VSYNC stale pre-CarPlay Home flash completely.
                if let Some(ref mut d) = drm
                    && d.is_overlay_active()
                {
                    if !matches!(rendered_view, ActiveView::BackupCamera)
                        && let Some(cur_idx) = held_overlay_buf
                        && d.snapshot_overlay_to_scratch(cur_idx as usize)
                    {
                        renderer.begin_blur_transition_from(&d.scratch);
                    }
                    disable_overlay_after_present = true;
                } else if let Some(ref ipc) = video_ipc {
                    // Overlay already off — release any leftover buffers immediately
                    if let Some(idx) = held_overlay_buf.take() {
                        ipc.send_release(idx);
                    }
                    while let Some(idx) = pending_overlay_queue.pop_front() {
                        ipc.send_release(idx);
                    }
                }
            }

            let mut overlay_handled_frame = false;
            let mut frame_presented = false;
            if last_presented_view != Some(rendered_view) {
                ui_rec.emit(FlightEvent::UiState {
                    view: format!("{rendered_view:?}"),
                    reason: if rev_hw {
                        "reverse"
                    } else if in_live_carplay {
                        "carplay"
                    } else {
                        "nav"
                    }
                    .into(),
                });
            }
            if use_hw_overlay {
                renderer.note_active_view(ActiveView::CarPlay);
                if let Some(next_idx) = pending_overlay_queue.pop_front() {
                    let flip_t0 = Instant::now();
                    if let Some(ref mut d) = drm
                        && d.present_overlay(next_idx as usize)
                    {
                        let flip_us = flip_t0.elapsed().as_micros() as u32;
                        let gap_us = flip_t0.duration_since(last_overlay_flip).as_micros() as u32;
                        last_overlay_flip = Instant::now();
                        // DRM_IOCTL_MODE_SETPLANE completed hardware VSYNC flip — previous buffer is now 100% free!
                        if let Some(prev_idx) = held_overlay_buf.replace(next_idx)
                            && let Some(ref ipc) = video_ipc
                        {
                            ipc.send_release(prev_idx);
                        }
                        overlay_frames_presented += 1;
                        frame_presented = true;
                        ui_rec.emit(FlightEvent::DrmFlip {
                            seq: overlay_frames_presented as u32,
                            plane: 1,
                            fb: next_idx,
                            flip_us,
                            gap_us,
                            view: "CarPlay".into(),
                            live: true,
                            dmabuf: true,
                        });
                    } else if let Some(ref ipc) = video_ipc {
                        ipc.send_release(next_idx);
                    }
                }
                last_presented_view = Some(rendered_view);
                overlay_handled_frame = true;
            } else if in_live_carplay && shm_carplay_live {
                // Fallback SHM CarPlay (e.g. OpenH264 SW) blitted via write-combined DRM dumb buffer!
                renderer.note_active_view(ActiveView::CarPlay);
                let seq = proj_hdr.map(|h| h.frame_seq).unwrap_or(0);
                let view_changed = last_presented_view != Some(rendered_view);
                if (seq != last_proj_seq || view_changed)
                    && let Some(r) = proj_reader.as_ref()
                    && let Some(copied_seq) = r.copy_frame_if_active(&mut proj_buf)
                {
                    last_proj_seq = copied_seq;
                    if let Some(ref mut d) = drm {
                        d.present_words(proj_buf.as_ptr());
                        last_presented_view = Some(rendered_view);
                        frame_presented = true;
                    }
                }
                overlay_handled_frame = true;
            } else if matches!(last_presented_view, Some(ActiveView::CarPlay))
                && !matches!(rendered_view, ActiveView::BackupCamera)
                && !disable_overlay_after_present
                && !dmabuf_stream_live
                && let Some(ref mut d) = drm
            {
                d.snapshot_front_to_scratch();
                renderer.begin_blur_transition_from(&d.scratch);
            }

            if cam_visible && cam_live {
                let seq = cam_hdr.map(|h| h.frame_seq).unwrap_or(0);
                if seq != last_cam_seq
                    && let Some(r) = cam_reader.as_ref()
                    && let Some(copied_seq) = r.copy_frame_if_active(&mut cam_buf)
                {
                    last_cam_seq = copied_seq;
                }
            }

            motion.step(dt, HomeTile::ALL[home_idx], SettingsTab::ALL[settings_idx]);

            if !overlay_handled_frame
                && let Some(ref mut d) = drm
            {
                let snap = ui_status.lock().unwrap().clone();
                let mut canvas = Canvas {
                    width: SCREEN_W,
                    height: SCREEN_H,
                    pixels: &mut d.scratch,
                };
                renderer.render(
                    &mut canvas,
                    rendered_view,
                    &snap,
                    &motion,
                    if carplay_live { Some(&proj_buf) } else { None },
                    if cam_live { Some(&cam_buf) } else { None },
                );
                d.present();
                if disable_overlay_after_present {
                    // Wait until `plane-0` has physically flipped to Frame 0 before disabling `plane-1`!
                    // Then release overlay DMABUFs safely after IPU1 DP FG stops scanning them.
                    d.wait_flip_complete();
                    d.disable_overlay();
                    if let Some(ref ipc) = video_ipc {
                        if let Some(idx) = held_overlay_buf.take() {
                            ipc.send_release(idx);
                        }
                        while let Some(idx) = pending_overlay_queue.pop_front() {
                            ipc.send_release(idx);
                        }
                    }
                }
                last_presented_view = Some(rendered_view);
                frame_presented = true;
            }

            if frame_presented {
                fps_frames += 1;
            }
            if fps_timer.elapsed() >= Duration::from_secs(10) {
                let fps = fps_frames as f32 / fps_timer.elapsed().as_secs_f32();
                motion.measured_fps = fps;
                println!(
                    "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf={} overlay_frames={})",
                    fps, rendered_view, carplay_live, dmabuf_stream_live, overlay_frames_presented
                );
                fps_frames = 0;
                fps_timer = Instant::now();
            }

            // During active zero-copy CarPlay overlay, immediately present the next queued frame if
            // one is ready; otherwise wake immediately on the next CODA960 frame!
            if use_hw_overlay {
                if pending_overlay_queue.is_empty() {
                    if let Some(ref ipc) = video_ipc {
                        ipc.wait_readable(12);
                    } else {
                        thread::sleep(Duration::from_millis(8));
                    }
                }
            } else {
                let frame_cost = now.elapsed();
                let target_frame = Duration::from_micros(16_667);
                if frame_cost < target_frame {
                    thread::sleep(target_frame - frame_cost);
                }
            }
        }
    });

    let _ = vip_handle.join();
}

const fn screen_label(screen: Screen) -> &'static str {
    match screen {
        Screen::Home => "Home",
        Screen::Settings => "Settings",
        Screen::Fm => "Fm",
        Screen::CarPlay => "CarPlay",
        Screen::Reverse => "Reverse",
    }
}

/// Primary 60.0 FPS Hardware GLES2 Kodo Obsidian v1.3 Compositor Loop (Vivante GC2000 `etnaviv`).
#[allow(clippy::too_many_arguments)]
fn run_kodo_gles_compositor_loop(
    mut host: KodoGlesHost,
    mut engine: KodoEngine,
    init_rev: bool,
    mut video_ipc: Option<VideoIpcServer>,
    proj_reader: Option<projection_shm::linux::ProjectionShmReader>,
    cam_reader: Option<projection_shm::linux::ProjectionShmReader>,
    mut proj_buf: Vec<u32>,
    mut cam_buf: Vec<u32>,
    ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    desired_brightness: Arc<AtomicU16>,
    rev_override: Arc<AtomicBool>,
    in_live_carplay_flag: Arc<AtomicBool>,
    carplay_hid: Arc<Mutex<CarPlayHidState>>,
    ui_status: Arc<Mutex<HardwareStatus>>,
    ui_telem: Arc<vip::linux::VipLiveTelemetry>,
    hid_sock: Option<UdpSocket>,
    boot_t: Instant,
) {
    // P0-4: If EGL DMABUF import is unavailable on this driver, close/unlink `video.sock`
    // immediately so `greenlight-vpu` falls back cleanly to writing `PROJECTION_SHM_PATH`.
    if !host.has_dmabuf_importer() && video_ipc.is_some() {
        eprintln!(
            "GREENLIGHT_KODO_VIDEO_IPC_DISABLED: dmabuf_importer unavailable -> using SHM CarPlay"
        );
        video_ipc = None;
    }

    let mut home_keys = HomeKeyStateMachine::new(CommanderHomeMode::from_env());
    let mut audio_player = UsbAudioPlayer::new();
    let ui_rec = FlightEmitter::new("daemon");
    let mut backlight_guard =
        ReverseBacklightGuard::new(desired_brightness.load(Ordering::Relaxed));
    if let Some(eff_br) = backlight_guard.on_reverse_changed(init_rev) {
        desired_brightness.store(eff_br, Ordering::Relaxed);
        ui_status.lock().unwrap().brightness = eff_br;
    }

    let mut last_frame = Instant::now();
    let mut fps_frames = 0u32;
    let mut fps_timer = Instant::now();
    let mut gpu_wait_accum_us = 0u64;
    let mut missed_vsync_count = 0u32;
    let mut dmabuf_frames_presented = 0u64;
    let mut last_status_sec = u32::MAX;
    let mut last_rev_hw = init_rev;
    let mut was_carplay_live = false;
    let mut last_proj_seq = 0u32;
    let mut last_cam_seq = 0u32;
    let mut cam_has_frame = false;
    let mut last_presented_screen: Option<Screen> = None;
    let mut native_touch_down = false;
    let mut last_overlay_flip = Instant::now();
    let mut last_kodo_key_press: Option<(CarKey, Instant)> = None;
    // P1-3: Reusable hot-loop scratch buffers (zero 60 Hz heap reallocations)
    let mut pending_events: Vec<UiEvent> = Vec::with_capacity(64);
    let mut drained_actions: Vec<KodoAction> = Vec::with_capacity(64);

    println!(
        "GREENLIGHT_KODO_LOOP_START: home_mode={:?}",
        home_keys.mode()
    );

    loop {
        let now = Instant::now();
        let dt = now.duration_since(last_frame).as_secs_f32().clamp(0.001, 0.05);
        last_frame = now;
        let now_s = boot_t.elapsed().as_secs_f64();
        let elapsed = now_s as u32;

        // 1. FMVSS 111 Hardware Reverse preemption (checked first on every tick!)
        let mut rev_hw = ui_telem.reverse_engaged.load(Ordering::Relaxed)
            || rev_override.load(Ordering::Relaxed);
        if rev_hw != last_rev_hw {
            last_rev_hw = rev_hw;
            engine.handle_input(KodoInput::ReverseChanged { engaged: rev_hw }, now_s);
            if rev_hw {
                home_keys.cancel_hold();
            }
            if let Some(eff_br) = backlight_guard.on_reverse_changed(rev_hw) {
                desired_brightness.store(eff_br, Ordering::Relaxed);
                ui_status.lock().unwrap().brightness = eff_br;
                println!("GREENLIGHT_BRIGHTNESS: {eff_br}");
            }
        }

        // 2. Drain zero-copy CODA960 DMABUF video IPC messages
        if let Some(ref mut ipc) = video_ipc {
            if ipc.accept_if_ready() {
                // P1-3: Pass `None` on new client accept so stale releases from the dead client
                // are NEVER sent to the newly connected `greenlight-vpu` session!
                host.clear_dmabufs(None);
            }
            while let Some(ev) = ipc.try_recv() {
                match ev {
                    VideoEvent::Registered { info, fds } => {
                        host.register_dmabufs(info, fds, Some(ipc));
                    }
                    VideoEvent::Present { buf_idx } => {
                        host.enqueue_dmabuf_present(buf_idx, Some(ipc));
                    }
                    VideoEvent::Stopped => {
                        host.clear_dmabufs(Some(ipc));
                        println!("GREENLIGHT_VIDEO_IPC_STOPPED");
                    }
                }
            }
        }

        // 3. Check CarPlay & Backup Camera liveness
        let dmabuf_live = host.dmabuf_stream_live();
        let proj_hdr = proj_reader.as_ref().map(|r| r.header());
        let shm_carplay_live = proj_hdr
            .map(|h| h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0)
            .unwrap_or(false);
        let carplay_live = dmabuf_live || shm_carplay_live;

        let cam_hdr = cam_reader.as_ref().map(|r| r.header());
        let cam_live = cam_hdr
            .map(|h| h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0)
            .unwrap_or(false);

        let (audio_playing, audio_progress) = audio_player.poll();

        if carplay_live != was_carplay_live {
            was_carplay_live = carplay_live;
            engine.handle_input(KodoInput::CarPlayConnected(carplay_live), now_s);
            if carplay_live {
                println!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY! (dmabuf={dmabuf_live})");
            }
        }

        // 4. Synchronize CarPlay HID live gate BEFORE draining interactive events
        let mut in_live_carplay =
            !rev_hw && engine.frame().screen == Screen::CarPlay && carplay_live;
        sync_carplay_hid_live(
            in_live_carplay,
            &in_live_carplay_flag,
            &carplay_hid,
            hid_sock.as_ref(),
            &ui_rec,
        );

        // 5. Poll Issue #2 Home long-press threshold (600ms) & non-blocking AC Home release pulse
        let (home_tick_action, release_ac_home) = home_keys.poll_tick(in_live_carplay, now);
        if release_ac_home
            && let Ok(mut st) = carplay_hid.lock()
            && let Some(report) = st.set_home(false)
        {
            emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
        }
        if home_tick_action == HomeKeyAction::ExitCarPlayToHome {
            sync_carplay_hid_live(
                false,
                &in_live_carplay_flag,
                &carplay_hid,
                hid_sock.as_ref(),
                &ui_rec,
            );
            engine.handle_input(KodoInput::KeyPress(HardKey::Home), now_s);
        }

        // 6. Drain hardware VIP SPI events into unified UI queue
        if let Ok(mut vip_q) = ui_telem.input_queue.lock() {
            while let Some(inp) = vip_q.pop_front() {
                if let Ok(mut uq) = ui_events.lock() {
                    match inp {
                        InputEvent::Rotary { id, delta } => match id {
                            RotaryId::Commander => {
                                uq.push_back(UiEvent::Knob(delta.clamp(-127, 127) as i8));
                            }
                            RotaryId::Volume => {
                                uq.push_back(UiEvent::Volume(delta.clamp(-127, 127) as i8));
                            }
                        },
                        InputEvent::Button { key, pressed } => {
                            uq.push_back(UiEvent::Key { key, pressed });
                        }
                        InputEvent::Touch { x, y, phase, .. } => {
                            uq.push_back(UiEvent::Touch {
                                down: matches!(phase, TouchPhase::Down | TouchPhase::Move),
                                x,
                                y,
                            });
                        }
                    }
                }
            }
        }

        // 7. Process interactive events through KodoEngine + CarPlayHidState + HomeKeyStateMachine
        pending_events.clear();
        if let Ok(mut q) = ui_events.lock() {
            pending_events.extend(q.drain(..));
        }

        for ev in pending_events.drain(..) {
            in_live_carplay = !rev_hw && engine.frame().screen == Screen::CarPlay && carplay_live;
            match ev {
                UiEvent::SetBrightness(val) => {
                    let eff = backlight_guard.on_set_brightness(val);
                    desired_brightness.store(eff, Ordering::Relaxed);
                    ui_status.lock().unwrap().brightness = eff;
                    println!("GREENLIGHT_BRIGHTNESS: {eff}");
                }
                UiEvent::SetReverseOverride(on) => {
                    rev_override.store(on, Ordering::Relaxed);
                    let next_rev = ui_telem.reverse_engaged.load(Ordering::Relaxed) || on;
                    if next_rev != rev_hw {
                        rev_hw = next_rev;
                        last_rev_hw = rev_hw;
                        engine.handle_input(KodoInput::ReverseChanged { engaged: rev_hw }, now_s);
                        if rev_hw {
                            home_keys.cancel_hold();
                        }
                        if let Some(eff_br) = backlight_guard.on_reverse_changed(rev_hw) {
                            desired_brightness.store(eff_br, Ordering::Relaxed);
                            ui_status.lock().unwrap().brightness = eff_br;
                            println!("GREENLIGHT_BRIGHTNESS: {eff_br}");
                        }
                    }
                    sync_carplay_hid_live(
                        !rev_hw && engine.frame().screen == Screen::CarPlay && carplay_live,
                        &in_live_carplay_flag,
                        &carplay_hid,
                        hid_sock.as_ref(),
                        &ui_rec,
                    );
                }
                UiEvent::SetRadioMode(on) => {
                    if on && audio_player.is_playing() {
                        audio_player.stop();
                    }
                    apply_radio_mode_to_kodo(&mut engine, on, now_s);
                    sync_carplay_hid_live(
                        false,
                        &in_live_carplay_flag,
                        &carplay_hid,
                        hid_sock.as_ref(),
                        &ui_rec,
                    );
                }
                UiEvent::SetView(v) => {
                    apply_daemon_view_to_kodo(&mut engine, v, now_s);
                    let now_cp =
                        !rev_hw && engine.frame().screen == Screen::CarPlay && carplay_live;
                    sync_carplay_hid_live(
                        now_cp,
                        &in_live_carplay_flag,
                        &carplay_hid,
                        hid_sock.as_ref(),
                        &ui_rec,
                    );
                    if now_cp {
                        if audio_player.is_playing() {
                            audio_player.stop();
                        }
                        input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                    }
                }
                UiEvent::Volume(delta) => {
                    engine.handle_input(KodoInput::VolumeDelta(delta), now_s);
                }
                UiEvent::Knob(delta) => {
                    if in_live_carplay {
                        if let Ok(st) = carplay_hid.lock()
                            && let Some((report, count)) = st.handle_rotary(delta as i32)
                        {
                            for _ in 0..count {
                                emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                            }
                        }
                    } else {
                        engine.handle_input(KodoInput::CommanderRotate(delta), now_s);
                    }
                }
                UiEvent::Key { key, pressed } => {
                    if key == CarKey::Home {
                        match home_keys.on_home_key(pressed, in_live_carplay, now) {
                            HomeKeyAction::CarPlayAcHome => {
                                if let Ok(mut st) = carplay_hid.lock()
                                    && let Some(report) = st.set_home(true)
                                {
                                    emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                                }
                            }
                            HomeKeyAction::ExitCarPlayToHome => {
                                sync_carplay_hid_live(
                                    false,
                                    &in_live_carplay_flag,
                                    &carplay_hid,
                                    hid_sock.as_ref(),
                                    &ui_rec,
                                );
                                engine.handle_input(KodoInput::KeyPress(HardKey::Home), now_s);
                            }
                            HomeKeyAction::NativeHome => {
                                engine.handle_input(KodoInput::KeyPress(HardKey::Home), now_s);
                            }
                            HomeKeyAction::ToggleCarPlayHome | HomeKeyAction::None => {}
                        }
                    } else if key == CarKey::Favorites {
                        if home_keys.on_favorites_key(pressed, now)
                            == HomeKeyAction::ToggleCarPlayHome
                            && !rev_hw
                        {
                            if in_live_carplay {
                                sync_carplay_hid_live(
                                    false,
                                    &in_live_carplay_flag,
                                    &carplay_hid,
                                    hid_sock.as_ref(),
                                    &ui_rec,
                                );
                                engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                            } else if carplay_live {
                                engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                                sync_carplay_hid_live(
                                    true,
                                    &in_live_carplay_flag,
                                    &carplay_hid,
                                    hid_sock.as_ref(),
                                    &ui_rec,
                                );
                                if audio_player.is_playing() {
                                    audio_player.stop();
                                }
                                input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                            }
                        }
                    } else if in_live_carplay && CarPlayHidState::is_carplay_key(key) {
                        if let Ok(mut st) = carplay_hid.lock()
                            && let CarPlayKeyResult::Send(report) = st.handle_key(key, pressed, now)
                        {
                            emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                        }
                    } else {
                        // P1-1: 40 ms mechanical switch debounce on native Kodo button presses
                        let debounced = if pressed {
                            let is_bounce = last_kodo_key_press.is_some_and(|(prev_k, prev_t)| {
                                prev_k == key
                                    && now.saturating_duration_since(prev_t) < KODO_KEY_DEBOUNCE
                            });
                            if !is_bounce {
                                last_kodo_key_press = Some((key, now));
                            }
                            is_bounce
                        } else {
                            false
                        };
                        if !debounced
                            && let Some(kodo_inp) =
                                hal_event_to_kodo_input(&CarEvent::Input(InputEvent::Button {
                                    key,
                                    pressed,
                                }))
                        {
                            engine.handle_input(kodo_inp, now_s);
                        }
                    }
                }
                UiEvent::Touch { down, x, y } => {
                    if in_live_carplay {
                        native_touch_down = false;
                        input::send_carplay_hid(
                            hid_sock.as_ref(),
                            &format!("T {} {} {}", i32::from(down), x, y),
                        );
                    } else {
                        let kind = if down && !native_touch_down {
                            Some(TouchEventKind::Down)
                        } else if down {
                            Some(TouchEventKind::Move)
                        } else if native_touch_down {
                            Some(TouchEventKind::Up)
                        } else {
                            None
                        };
                        native_touch_down = down;
                        if let Some(kind) = kind {
                            engine.handle_input(
                                KodoInput::Touch {
                                    kind,
                                    x: x as f32,
                                    y: y as f32,
                                },
                                now_s,
                            );
                        }
                    }
                }
            }
        }

        // 8. Advance 60 Hz Kodo Obsidian spring physics & 3D poses
        engine.step(dt, now_s);

        // 9. Drain semantic KodoActions -> CarPlay HID, USB Audio, LVDS Brightness, Open Car HAL
        let ts_ms = boot_t.elapsed().as_millis() as u64;
        drained_actions.clear();
        drained_actions.extend(engine.drain_actions());
        for action in drained_actions.drain(..) {
            match action {
                KodoAction::FocusCarPlay { .. } => {
                    if audio_player.is_playing() {
                        audio_player.stop();
                    }
                    if carplay_live {
                        input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                    }
                }
                KodoAction::SetAudioSource(AudioSource::Fm) => {
                    if audio_player.is_playing() {
                        audio_player.stop();
                    }
                }
                KodoAction::UsbSetPlaying(play) => {
                    if play {
                        let tracks = media::scan_usb_music();
                        let idx = engine.frame().usb_idx;
                        if let Some((_, path)) = tracks.get(idx) {
                            audio_player.play(path);
                        }
                    } else if audio_player.is_playing() {
                        audio_player.stop();
                        println!("GREENLIGHT_AUDIO_PAUSE");
                    }
                }
                KodoAction::UsbSelectTrack(idx) if audio_player.is_playing() => {
                    let tracks = media::scan_usb_music();
                    if let Some((_, path)) = tracks.get(idx) {
                        audio_player.play(path);
                    }
                }
                _ => {}
            }
            for cmd in kodo_action_to_hal_commands(action) {
                let cmd = match cmd {
                    CarCommand::Display(DisplayCommand::SetBrightness { level }) => {
                        let eff = backlight_guard.on_set_brightness(level);
                        desired_brightness.store(eff, Ordering::Relaxed);
                        ui_status.lock().unwrap().brightness = eff;
                        CarCommand::Display(DisplayCommand::SetBrightness { level: eff })
                    }
                    other => other,
                };
                emit_hal_command(ts_ms, cmd);
            }
        }

        // 10. Sync live CarPlay flag, camera demand, 1 Hz clock telemetry, and UiState recording
        let screen_now = engine.frame().screen;
        let cam_visible = rev_hw || screen_now == Screen::Reverse;
        if let Some(r) = cam_reader.as_ref() {
            r.set_demand(cam_visible);
        }
        if let Some(r) = proj_reader.as_ref() {
            r.set_direct_fb(false);
        }
        let now_live_cp = !rev_hw && screen_now == Screen::CarPlay && carplay_live;
        sync_carplay_hid_live(
            now_live_cp,
            &in_live_carplay_flag,
            &carplay_hid,
            hid_sock.as_ref(),
            &ui_rec,
        );

        if elapsed != last_status_sec {
            last_status_sec = elapsed;
            let (clock_h, clock_m) = unsafe {
                let t = libc::time(std::ptr::null_mut());
                let mut tm: libc::tm = std::mem::zeroed();
                if t > 1_600_000_000 && !libc::localtime_r(&t, &mut tm).is_null() {
                    (tm.tm_hour as u8, tm.tm_min as u8)
                } else {
                    (10, 10)
                }
            };
            engine.handle_input(
                KodoInput::ClockSync {
                    hour_24: clock_h,
                    minute: clock_m,
                    outside_temp_f: None,
                },
                now_s,
            );
            let mut g = ui_status.lock().unwrap();
            g.vip_uptime_s = elapsed;
            g.vip_acks = ui_telem.rx_acks.load(Ordering::Relaxed);
            g.wdi_kicks = ui_telem.wdi_kicks.load(Ordering::Relaxed);
            g.carplay_connected = carplay_live;
            g.camera_streaming = cam_live;
            g.audio_playing = audio_playing;
            g.audio_progress = audio_progress;
            g.radio_mode = engine.frame().audio_source == AudioSource::Fm;
            g.fm_freq_khz = (engine.frame().tuned_freq * 1000.0).round() as u32;
            g.clock_hour = clock_h as u32;
            g.clock_min = clock_m as u32;
        }

        if last_presented_screen != Some(screen_now) {
            ui_rec.emit(FlightEvent::UiState {
                view: screen_label(screen_now).into(),
                reason: if rev_hw {
                    "reverse"
                } else if now_live_cp {
                    "carplay"
                } else {
                    "nav"
                }
                .into(),
            });
            last_presented_screen = Some(screen_now);
        }

        // 11. Bind latest CODA960 zero-copy DMABUF (skipping during Reverse!) or SW SHM fallback + live ADV7180 camera
        let bound_dmabuf_idx = if !rev_hw {
            host.bind_pending_dmabuf(video_ipc.as_ref())
        } else {
            None
        };
        if !rev_hw && !dmabuf_live && shm_carplay_live {
            let seq = proj_hdr.map(|h| h.frame_seq).unwrap_or(0);
            if seq != last_proj_seq
                && let Some(r) = proj_reader.as_ref()
                && let Some(copied_seq) = r.copy_frame_if_active(&mut proj_buf)
            {
                last_proj_seq = copied_seq;
                host.upload_projection_bgra(&proj_buf);
            }
        }
        if !cam_live {
            // P0-5 FMVSS 111: Clear tex_reverse to opaque black whenever camera stream drops so
            // a subsequent Reverse engagement can NEVER display a stale frozen frame!
            if cam_has_frame {
                host.clear_camera_to_black();
                cam_has_frame = false;
            }
            last_cam_seq = 0;
        } else if cam_visible {
            let seq = cam_hdr.map(|h| h.frame_seq).unwrap_or(0);
            if seq != last_cam_seq
                && let Some(r) = cam_reader.as_ref()
                && let Some(copied_seq) = r.copy_frame_if_active(&mut cam_buf)
            {
                last_cam_seq = copied_seq;
                host.upload_camera_bgra(&cam_buf);
                cam_has_frame = true;
            }
        }

        // 12. Render Kodo Obsidian v1.3 on Vivante GC2000 & VSYNC-swap (`drmModePageFlip`)
        let flip_t0 = Instant::now();
        match host.render_and_swap(&engine, rev_hw, video_ipc.as_ref()) {
            Ok(telem) => {
                fps_frames += 1;
                gpu_wait_accum_us += telem.gpu_wait_us;
                if telem.missed_vsync {
                    missed_vsync_count += 1;
                }
                if let Some(buf_idx) = bound_dmabuf_idx {
                    dmabuf_frames_presented += 1;
                    let gap_us = flip_t0.duration_since(last_overlay_flip).as_micros() as u32;
                    last_overlay_flip = Instant::now();
                    ui_rec.emit(FlightEvent::DrmFlip {
                        seq: dmabuf_frames_presented as u32,
                        plane: 0,
                        fb: buf_idx,
                        flip_us: telem.gpu_wait_us as u32,
                        gap_us,
                        view: screen_label(screen_now).into(),
                        live: now_live_cp,
                        dmabuf: true,
                    });
                }
            }
            Err(e) => {
                eprintln!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                thread::sleep(Duration::from_millis(2));
            }
        }

        if fps_timer.elapsed() >= Duration::from_secs(10) {
            let secs = fps_timer.elapsed().as_secs_f32().max(0.001);
            let fps = fps_frames as f32 / secs;
            let avg_gpu_us = if fps_frames > 0 {
                gpu_wait_accum_us / fps_frames as u64
            } else {
                0
            };
            println!(
                "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf={} overlay_frames={} kodo_gles2=true gpu_avg_us={} missed_vsync={})",
                fps,
                screen_now,
                carplay_live,
                dmabuf_live,
                dmabuf_frames_presented,
                avg_gpu_us,
                missed_vsync_count
            );
            fps_frames = 0;
            gpu_wait_accum_us = 0;
            missed_vsync_count = 0;
            fps_timer = Instant::now();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::RotaryId;

    #[test]
    fn vip_fastpath_and_ui_path_send_full_127_dpad_and_preserve_held_on_rotary() {
        let live_flag = AtomicBool::new(true);
        let state = Mutex::new(CarPlayHidState::default());
        assert_eq!(state.lock().unwrap().set_live(true), None);
        let t0 = Instant::now();

        // VIP fast-path presses CommanderRight -> full +127 deflection (not +1!)
        let act = process_vip_carplay_fastpath(
            &InputEvent::Button {
                key: CarKey::CommanderRight,
                pressed: true,
            },
            &live_flag,
            false,
            &state,
            t0,
        );
        assert_eq!(
            act,
            VipFastPathAction::Emit {
                report: CarPlayHidReport {
                    sel: false,
                    back: false,
                    home: false,
                    dx: 127,
                    dy: 0,
                    wheel: 0,
                },
                count: 1,
            }
        );
        if let VipFastPathAction::Emit { report, .. } = act {
            assert_eq!(report.format_wire(), "K 0 0 0 127 0 0");
        }

        // VIP fast-path presses CommanderPush simultaneously -> both sel=1 and dx=127 held!
        let act2 = process_vip_carplay_fastpath(
            &InputEvent::Button {
                key: CarKey::CommanderPush,
                pressed: true,
            },
            &live_flag,
            false,
            &state,
            t0 + Duration::from_millis(5),
        );
        assert_eq!(
            act2,
            VipFastPathAction::Emit {
                report: CarPlayHidReport {
                    sel: true,
                    back: false,
                    home: false,
                    dx: 127,
                    dy: 0,
                    wheel: 0,
                },
                count: 1,
            }
        );

        // VIP fast-path rotary spin (+3 detents) preserves BOTH sel=1 and dx=127 (never K 0 0 0 0 0 1!)
        let rot = process_vip_carplay_fastpath(
            &InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 3,
            },
            &live_flag,
            false,
            &state,
            t0 + Duration::from_millis(10),
        );
        assert_eq!(
            rot,
            VipFastPathAction::Emit {
                report: CarPlayHidReport {
                    sel: true,
                    back: false,
                    home: false,
                    dx: 127,
                    dy: 0,
                    wheel: 1,
                },
                count: 3,
            }
        );
        if let VipFastPathAction::Emit { report, .. } = rot {
            assert_eq!(report.format_wire(), "K 1 0 0 127 0 1");
        }

        // UI slow-path rotary spin (-2 detents) sees the exact same shared held state!
        let ui_rot = state.lock().unwrap().handle_rotary(-2);
        assert_eq!(
            ui_rot,
            Some((
                CarPlayHidReport {
                    sel: true,
                    back: false,
                    home: false,
                    dx: 127,
                    dy: 0,
                    wheel: -1,
                },
                2
            ))
        );
    }

    #[test]
    fn opposite_dpad_axis_release_preserves_still_held_direction() {
        let mut st = CarPlayHidState::default();
        st.set_live(true);
        let t0 = Instant::now();

        // Hold Right (+127), then press Left (cancels to 0), then release Left -> Right (+127) restored!
        assert_eq!(
            st.handle_key(CarKey::CommanderRight, true, t0),
            CarPlayKeyResult::Send(CarPlayHidReport {
                dx: 127,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        assert_eq!(
            st.handle_key(CarKey::CommanderLeft, true, t0 + Duration::from_millis(5)),
            CarPlayKeyResult::Send(CarPlayHidReport::ALL_RELEASED)
        );
        assert_eq!(
            st.handle_key(CarKey::CommanderLeft, false, t0 + Duration::from_millis(10)),
            CarPlayKeyResult::Send(CarPlayHidReport {
                dx: 127,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        assert_eq!(
            st.handle_key(CarKey::CommanderRight, false, t0 + Duration::from_millis(15)),
            CarPlayKeyResult::Send(CarPlayHidReport::ALL_RELEASED)
        );

        // Same invariant on vertical axis (Up = -127, Down = +127)
        assert_eq!(
            st.handle_key(CarKey::CommanderUp, true, t0 + Duration::from_millis(20)),
            CarPlayKeyResult::Send(CarPlayHidReport {
                dy: -127,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        assert_eq!(
            st.handle_key(CarKey::CommanderDown, true, t0 + Duration::from_millis(25)),
            CarPlayKeyResult::Send(CarPlayHidReport::ALL_RELEASED)
        );
        assert_eq!(
            st.handle_key(CarKey::CommanderDown, false, t0 + Duration::from_millis(30)),
            CarPlayKeyResult::Send(CarPlayHidReport {
                dy: -127,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        assert_eq!(
            st.handle_key(CarKey::CommanderUp, false, t0 + Duration::from_millis(35)),
            CarPlayKeyResult::Send(CarPlayHidReport::ALL_RELEASED)
        );
    }

    #[test]
    fn falling_edge_on_reverse_setview_or_disconnect_clears_held_and_emits_zero() {
        let live_flag = AtomicBool::new(true);
        let state = Mutex::new(CarPlayHidState::default());
        state.lock().unwrap().set_live(true);
        let t0 = Instant::now();

        // Hold Back + Down via VIP fast-path
        assert!(matches!(
            process_vip_carplay_fastpath(
                &InputEvent::Button {
                    key: CarKey::Back,
                    pressed: true,
                },
                &live_flag,
                false,
                &state,
                t0,
            ),
            VipFastPathAction::Emit { .. }
        ));
        assert!(matches!(
            process_vip_carplay_fastpath(
                &InputEvent::Button {
                    key: CarKey::CommanderDown,
                    pressed: true,
                },
                &live_flag,
                false,
                &state,
                t0 + Duration::from_millis(5),
            ),
            VipFastPathAction::Emit { .. }
        ));
        assert!(state.lock().unwrap().any_held());

        // Hardware reverse preempts immediately even before UI thread flips flag
        assert_eq!(
            process_vip_carplay_fastpath(
                &InputEvent::Rotary {
                    id: RotaryId::Commander,
                    delta: 1,
                },
                &live_flag,
                true,
                &state,
                t0 + Duration::from_millis(10),
            ),
            VipFastPathAction::PassThrough
        );

        // Falling edge (Reverse / SetView / disconnect / Home) emits ALL_RELEASED once and clears all state
        live_flag.store(false, Ordering::Release);
        assert_eq!(
            state.lock().unwrap().set_live(false),
            Some(CarPlayHidReport::ALL_RELEASED)
        );
        assert!(!state.lock().unwrap().any_held());
        // Second falling-edge call when already inactive does not spam extra reports
        assert_eq!(state.lock().unwrap().set_live(false), None);

        // Re-entering CarPlay starts clean, and a stale release of Back does not emit spurious noise
        live_flag.store(true, Ordering::Release);
        assert_eq!(state.lock().unwrap().set_live(true), None);
        assert_eq!(
            process_vip_carplay_fastpath(
                &InputEvent::Button {
                    key: CarKey::Back,
                    pressed: false,
                },
                &live_flag,
                false,
                &state,
                t0 + Duration::from_millis(60),
            ),
            VipFastPathAction::ConsumedNoSend
        );
    }

    #[test]
    fn debounce_and_home_passthrough_shared_across_paths() {
        let live_flag = AtomicBool::new(true);
        let state = Mutex::new(CarPlayHidState::default());
        state.lock().unwrap().set_live(true);
        let t0 = Instant::now();

        // Home is never consumed by VIP fast-path (must reach UI thread to exit CarPlay!)
        assert_eq!(
            process_vip_carplay_fastpath(
                &InputEvent::Button {
                    key: CarKey::Home,
                    pressed: true,
                },
                &live_flag,
                false,
                &state,
                t0,
            ),
            VipFastPathAction::PassThrough
        );

        // Press CommanderPush -> Sent
        assert!(matches!(
            state
                .lock()
                .unwrap()
                .handle_key(CarKey::CommanderPush, true, t0),
            CarPlayKeyResult::Send(_)
        ));
        // Release at +15ms -> Sent
        assert_eq!(
            state
                .lock()
                .unwrap()
                .handle_key(CarKey::CommanderPush, false, t0 + Duration::from_millis(15)),
            CarPlayKeyResult::Send(CarPlayHidReport::ALL_RELEASED)
        );
        // Mechanical bounce press at +25ms (<40ms) -> Debounced (consumed, not leaked to UI!)
        assert_eq!(
            process_vip_carplay_fastpath(
                &InputEvent::Button {
                    key: CarKey::CommanderPush,
                    pressed: true,
                },
                &live_flag,
                false,
                &state,
                t0 + Duration::from_millis(25),
            ),
            VipFastPathAction::ConsumedNoSend
        );
        // Legitimate new press at +45ms (>=40ms) -> Sent!
        assert!(matches!(
            process_vip_carplay_fastpath(
                &InputEvent::Button {
                    key: CarKey::CommanderPush,
                    pressed: true,
                },
                &live_flag,
                false,
                &state,
                t0 + Duration::from_millis(45),
            ),
            VipFastPathAction::Emit { .. }
        ));
    }

    #[test]
    fn vip_fastpath_holds_hid_mutex_across_emit_callback_for_linearizability() {
        let live_flag = AtomicBool::new(true);
        let state = Mutex::new(CarPlayHidState::default());
        state.lock().unwrap().set_live(true);

        let mut emitted = false;
        let act = process_vip_carplay_fastpath_with(
            &InputEvent::Button {
                key: CarKey::CommanderPush,
                pressed: true,
            },
            &live_flag,
            false,
            &state,
            Instant::now(),
            |_report, count| {
                assert_eq!(count, 1);
                // While `emit` executes, `state` MUST still be locked so `sync_carplay_hid_live(false)`
                // cannot interleave `"K 0 0 0 0 0 0"` ahead of this press report on the wire!
                assert!(
                    state.try_lock().is_err(),
                    "carplay_hid lock must be held across emit_carplay_hid_report"
                );
                emitted = true;
            },
        );
        assert!(emitted);
        assert!(matches!(act, VipFastPathAction::Emit { .. }));
    }

    #[test]
    fn carplay_hid_home_pulse_preserves_held_buttons_and_clears_on_live_drop() {
        let mut st = CarPlayHidState::default();
        let t0 = Instant::now();
        // Inactive CarPlay refuses Home press
        assert_eq!(st.set_home(true), None);

        st.set_live(true);
        // Hold Select while pulsing AC Home -> both bits preserved in report!
        assert!(matches!(
            st.handle_key(CarKey::CommanderPush, true, t0),
            CarPlayKeyResult::Send(CarPlayHidReport { sel: true, home: false, .. })
        ));
        assert_eq!(
            st.set_home(true),
            Some(CarPlayHidReport {
                sel: true,
                home: true,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        // Releasing AC Home preserves held Select!
        assert_eq!(
            st.set_home(false),
            Some(CarPlayHidReport {
                sel: true,
                home: false,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        // If live drops while AC Home is held, set_live(false) emits ALL_RELEASED and clears home
        assert!(st.set_home(true).is_some());
        assert_eq!(st.set_live(false), Some(CarPlayHidReport::ALL_RELEASED));
        // Subsequent stale pulse release at +45ms is cleanly suppressed (None)
        assert_eq!(st.set_home(false), None);
    }
}
