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
use crate::media::{self, UsbAudioPlayer};
use crate::probe;
use crate::video_ipc::{VideoEvent, VideoIpcServer, VIDEO_SOCK_PATH};
use greenlight_compositor::projection_shm::{self, PROJECTION_SHM_PATH};
use greenlight_compositor::ui::{
    self, ActiveView, HardwareStatus, HomeTile, MotionState, SettingsTab, SCREEN_H, SCREEN_W,
};
use greenlight_compositor::Canvas;
use greenlight_hal::{
    CarCommand, CarKey, HalEnvelope, HudCommand, HudManeuver, InputEvent, TouchPhase, TunerBand,
    TunerCommand,
};
use greenlight_hal_mazda_gen1::vip;
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::VecDeque;
use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const CAMERA_SHM_PATH: &str = "/dev/shm/greenlight-camera.bgra";

fn emit_hal_command(ts_ms: u64, cmd: CarCommand) {
    if let Ok(line) = HalEnvelope::command(ts_ms, cmd).to_ndjson_line() {
        print!("{line}");
    }
}

pub fn run_cmu_supervisor() {
    let hw_status = Arc::new(Mutex::new(HardwareStatus::default()));
    let vip_telem = Arc::new(vip::linux::VipLiveTelemetry::default());

    // 1. Open Native Linux DRM/KMS display (`/dev/dri/card0`) & paint Mazda Gen-2 Home immediately!
    let mut drm = DrmDisplay::open();
    let mut renderer = ui::UiRenderer::new();
    let mut motion = MotionState::default();
    if let Some(ref mut disp) = drm {
        let snap = hw_status.lock().unwrap().clone();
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

    // 2. Start Renesas VIP SPI + DO_WDI hardware watchdog thread IMMEDIATELY!
    //    Direct CarPlay HID fast-path forwards Commander knob & directional/push/back
    //    events straight over localhost UDP (<50 us) instead of waiting 6-17 ms for the
    //    overlay loop's VSYNC / IPC poll wakeup!
    let in_live_carplay_flag = Arc::new(AtomicBool::new(false));
    let vip_telem_bg = Arc::clone(&vip_telem);
    let vip_carplay_flag = Arc::clone(&in_live_carplay_flag);
    let vip_handle = thread::spawn(move || {
        let direct_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let vip_rec = FlightEmitter::new("daemon");
        let mut last_vip_press: Option<(CarKey, Instant)> = None;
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

                        if !vip_carplay_flag.load(Ordering::Relaxed) {
                            return false;
                        }
                        match *inp {
                            InputEvent::Rotary {
                                id: greenlight_hal::RotaryId::Commander,
                                delta,
                            } => {
                                // Emit individual +1/-1 detent reports when VIP batches multiple
                                // steps (`data=[02]`) during fast spins so CarPlay highlights every
                                // Home screen item sequentially instead of leaping over icons!
                                let step = delta.signum();
                                let count = delta.abs().min(8);
                                for _ in 0..count {
                                    input::send_carplay_hid(
                                        direct_hid_sock.as_ref(),
                                        &format!("K 0 0 0 0 0 {step}"),
                                    );
                                    vip_rec.emit(FlightEvent::KnobHid {
                                        sel: false,
                                        back: false,
                                        home: false,
                                        dx: 0,
                                        dy: 0,
                                        wheel: step as i8,
                                    });
                                }
                                true
                            }
                            InputEvent::Button { key, pressed }
                                if matches!(
                                    key,
                                    CarKey::CommanderPush
                                        | CarKey::Back
                                        | CarKey::CommanderUp
                                        | CarKey::CommanderDown
                                        | CarKey::CommanderLeft
                                        | CarKey::CommanderRight
                                ) =>
                            {
                                if pressed {
                                    if let Some((prev_k, prev_t)) = last_vip_press
                                        && prev_k == key
                                        && prev_t.elapsed() < Duration::from_millis(40)
                                    {
                                        return true;
                                    }
                                    last_vip_press = Some((key, Instant::now()));
                                }
                                let sel = i32::from(key == CarKey::CommanderPush && pressed);
                                let back = i32::from(key == CarKey::Back && pressed);
                                let dx = if key == CarKey::CommanderLeft && pressed {
                                    -1
                                } else if key == CarKey::CommanderRight && pressed {
                                    1
                                } else {
                                    0
                                };
                                let dy = if key == CarKey::CommanderUp && pressed {
                                    -1
                                } else if key == CarKey::CommanderDown && pressed {
                                    1
                                } else {
                                    0
                                };
                                input::send_carplay_hid(
                                    direct_hid_sock.as_ref(),
                                    &format!("K {sel} {back} 0 {dx} {dy} 0"),
                                );
                                vip_rec.emit(FlightEvent::KnobHid {
                                    sel: sel != 0,
                                    back: back != 0,
                                    home: false,
                                    dx,
                                    dy,
                                    wheel: 0,
                                });
                                true
                            }
                            _ => false,
                        }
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
        let mut last_key_press: Option<(CarKey, Instant)> = None;
        let mut native_touch_down = false;
        let mut cp_sel_held = false;
        let mut cp_back_held = false;
        let mut cp_dx_held: i8 = 0;
        let mut cp_dy_held: i8 = 0;

        // Zero-copy CODA960 DMABUF overlay state (3-frame VSYNC-paced FIFO — preserves burst motion!)
        let mut dmabuf_stream_live = false;
        let mut held_overlay_buf: Option<u32> = None;
        let mut pending_overlay_queue: VecDeque<u32> = VecDeque::with_capacity(4);
        let mut overlay_frames_presented = 0u64;
        let mut last_status_sec = u32::MAX;
        let ui_rec = FlightEmitter::new("daemon");
        let mut last_overlay_flip = Instant::now();

        loop {
            let now = Instant::now();
            let dt = now.duration_since(last_frame).as_secs_f32();
            last_frame = now;

            let elapsed = boot_t.elapsed().as_secs() as u32;
            let rev_hw = ui_telem.reverse_engaged.load(Ordering::Relaxed)
                || rev_override.load(Ordering::Relaxed);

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

            // Drain hardware VIP Commander Knob events into unified UI queue
            if let Ok(mut vip_q) = ui_telem.input_queue.lock() {
                while let Some(inp) = vip_q.pop_front() {
                    if let Ok(mut uq) = ui_events.lock() {
                        match inp {
                            InputEvent::Rotary { id, delta } => {
                                if id == greenlight_hal::RotaryId::Commander {
                                    uq.push_back(UiEvent::Knob(delta.clamp(-127, 127) as i8));
                                }
                            }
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
                        let clamped = val.min(5000);
                        desired_brightness.store(clamped, Ordering::Relaxed);
                        ui_status.lock().unwrap().brightness = clamped;
                        println!("GREENLIGHT_BRIGHTNESS: {clamped}");
                    }
                    UiEvent::SetReverseOverride(on) => {
                        rev_override.store(on, Ordering::Relaxed);
                    }
                    UiEvent::SetRadioMode(on) => {
                        radio_mode = on;
                        if on && audio_player.is_playing() {
                            audio_player.stop();
                        }
                        active_view = ActiveView::Entertainment;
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
                    UiEvent::Knob(delta) => {
                        if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                            let step = delta.signum();
                            let count = (delta as i32).abs().min(8);
                            for _ in 0..count {
                                input::send_carplay_hid(
                                    hid_sock.as_ref(),
                                    &format!(
                                        "K {} {} 0 {cp_dx_held} {cp_dy_held} {step}",
                                        i32::from(cp_sel_held),
                                        i32::from(cp_back_held)
                                    ),
                                );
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
                        if pressed {
                            if let Some((prev_k, prev_t)) = last_key_press
                                && prev_k == key
                                && prev_t.elapsed() < Duration::from_millis(40)
                            {
                                continue;
                            }
                            last_key_press = Some((key, Instant::now()));
                        }
                        if key == CarKey::Home && pressed {
                            if cp_sel_held || cp_back_held || cp_dx_held != 0 || cp_dy_held != 0 {
                                cp_sel_held = false;
                                cp_back_held = false;
                                cp_dx_held = 0;
                                cp_dy_held = 0;
                                if carplay_live {
                                    input::send_carplay_hid(hid_sock.as_ref(), "K 0 0 0 0 0 0");
                                }
                            }
                            active_view = ActiveView::Home(HomeTile::ALL[home_idx]);
                            motion.trigger_transition();
                        } else if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                            let mut changed = true;
                            match key {
                                CarKey::CommanderPush => cp_sel_held = pressed,
                                CarKey::Back => cp_back_held = pressed,
                                CarKey::CommanderLeft => {
                                    cp_dx_held = if pressed { -127 } else { 0 };
                                }
                                CarKey::CommanderRight => {
                                    cp_dx_held = if pressed { 127 } else { 0 };
                                }
                                CarKey::CommanderUp => {
                                    cp_dy_held = if pressed { -127 } else { 0 };
                                }
                                CarKey::CommanderDown => {
                                    cp_dy_held = if pressed { 127 } else { 0 };
                                }
                                _ => changed = false,
                            }
                            if changed {
                                input::send_carplay_hid(
                                    hid_sock.as_ref(),
                                    &format!(
                                        "K {} {} 0 {cp_dx_held} {cp_dy_held} 0",
                                        i32::from(cp_sel_held),
                                        i32::from(cp_back_held)
                                    ),
                                );
                            }
                        } else if pressed {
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
                        if matches!(active_view, ActiveView::CarPlay) && carplay_live {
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
            in_live_carplay_flag.store(in_live_carplay, Ordering::Relaxed);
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
