//! Greenlight OS 60 FPS System Supervisor & DRM/KMS Compositor Loop.
//!
//! Coordinates:
//! - Renesas VIP SPI + DO_WDI hardware watchdog keepalive
//! - Native Linux DRM/KMS Primary Plane (60 fps Mazda Gen-2 UI + blur transitions)
//! - Zero-copy Hardware Overlay Plane (`DRM_FORMAT_YUV420` from `CODA960` via `video_ipc`)
//! - Unconditional FMVSS 111 Backup Camera preemption (1-ioctl overlay disable!)
//! - Zero-flood LVDS UART1 Multi-Touch + Smart CarPlay HID coalescing

use crate::aa::{AaRuntime, AaRuntimeConfig};
use crate::display::DrmDisplay;
use crate::health::DaemonHealthGate;
use crate::input::{self, UiEvent};
use crate::kodo_host::linux_gles::KodoGlesHost;
use crate::kodo_host::{
    apply_daemon_view_to_kodo, apply_radio_mode_to_kodo, ReverseBacklightGuard,
};
use crate::maps::MapRuntime;
use crate::media::{self, UsbAudioPlayer};
use crate::pairing::linux_bluez::LinuxBluezBackend;
use crate::pairing::{
    format_local_clock_and_date, PairingController, TimezoneChoice,
};
use crate::persistence::{local_hm_for_timezone, PersistRuntime, PersistRuntimeConfig};
use crate::postdrive::{
    PostDriveDaemonConfig, PostDriveRuntime, PostDriveStepEffects, VipPowerModeArbiter,
    POSTDRIVE_MIN_RESTORE_BRIGHTNESS,
};
use crate::prewake::{
    load_atod_calibration_file, load_door_unlock_rule_file, probe_hw_acc_on,
    resolve_initial_acc_on, should_seed_vip_boot_acc_off, LinuxPreWakeServiceHooks,
    PreWakeBenchCommand, PreWakeCoordinator, PreWakeRuntimeConfig, PreWakeStepOutcome,
    PreWakeVipBridge, VipPowerdownDecision,
};
use crate::probe;
use crate::reverse_gpio::{self, DualSourceReverse};
use crate::subsystems::linux_adapters::{
    spawn_uart5_rds_reader, AsyncAlsaAudioHardware, ContinuityIpcBridge,
};
use crate::subsystems::{
    button_router_config_from_env, try_load_oem_icons, AtomicBacklightSink, DaemonDirective,
    DaemonSubsystems, InputWakeDisposition,
};
use crate::vehicle_hal::{VehicleHalConfig, VehicleHalCoordinator};
use crate::video_ipc::{VideoEvent, VideoIpcServer, VIDEO_SOCK_PATH};
use greenlight_carplay::ContinuityEvent;
use greenlight_daemon::vehicle_hal_ipc::{HudGuidanceSource, VehicleHalIpcServer};
use greenlight_compositor::projection_shm::{self, PROJECTION_SHM_PATH};
use greenlight_compositor::ui::{
    self, ActiveView, HardwareStatus, HomeTile, MotionState, SettingsTab, SCREEN_H, SCREEN_W,
};
use greenlight_compositor::Canvas;
use greenlight_hal::{
    AudioCommand, AudioStream, CameraEvent, CarCommand, CarEvent, CarKey, DisplayCommand,
    HalEnvelope, HudCommand, HudManeuver, IgnitionState, InputEvent, PowerEvent, ProjectionKind,
    ReverseSource, RotaryId, ShutdownReason, TouchPhase, TunerBand, TunerCommand, VehicleEvent,
};
use greenlight_hal_mazda_gen1::audio::ALSA_CARD_INDEX;
use greenlight_hal_mazda_gen1::backlight::{WakeTrigger, PREWAKE_REVERSE_MIN_BRIGHTNESS};
use greenlight_hal_mazda_gen1::vip;
use greenlight_kodo::hal_bridge::kodo_action_to_hal_commands;
use greenlight_kodo::state::{
    AudioSource, KodoAction, KodoEngine, KodoInput, Screen, TouchEventKind, CAT_DISPLAY,
    DISPLAY_ROW_TIMEZONE,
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

    /// Update the `AC Back` bit under the shared HID mutex (used by `ButtonRouter` Back routing).
    pub fn set_back(&mut self, pressed: bool) -> Option<CarPlayHidReport> {
        if pressed && !self.live {
            return None;
        }
        if self.back == pressed {
            return None;
        }
        self.back = pressed;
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
    dual_rev: &DualSourceReverse,
    live_flag: &AtomicBool,
    hid_state: &Mutex<CarPlayHidState>,
    sock: Option<&UdpSocket>,
    rec: &FlightEmitter,
) {
    // Lock `hid_state` FIRST and re-check `dual_rev.is_effective_reverse()` inside the mutex
    // so a UI thread with a stale top-of-frame `rev_hw == false` can NEVER clobber a mid-frame
    // GPIO43/VIP Reverse lockout or desynchronize `live_flag` from `hid_state.live` (P1-1).
    if let Ok(mut st) = hid_state.lock() {
        let effective_live = now_live && !dual_rev.is_effective_reverse();
        live_flag.store(effective_live, Ordering::Release);
        if let Some(release_report) = st.set_live(effective_live) {
            emit_carplay_hid_report(sock, rec, release_report);
        }
    } else {
        live_flag.store(false, Ordering::Release);
    }
}

fn emit_hal_command(ts_ms: u64, cmd: CarCommand) {
    if let Ok(line) = HalEnvelope::command(ts_ms, cmd).to_ndjson_line() {
        print!("{line}");
    }
}

pub fn run_cmu_supervisor() {
    let mut health_gate = DaemonHealthGate::default();
    health_gate.clear_stale();
    let hw_status = Arc::new(Mutex::new(HardwareStatus::default()));
    let vip_telem = Arc::new(vip::linux::VipLiveTelemetry::default());
    // Issue #27 (P0-1): Start strictly O(1) non-blocking persistence runtime! On `RemovableOnly`,
    // initial `PersistManager::open()` (auto-mount + write probe + JSON load) executes on
    // `gl-persist-worker` so `vip_handle` (400 ms `DO_WDI`) and `_ui_thread` (0 ms FMVSS 111
    // Reverse) spawn immediately at T=0 with ZERO blocking disk/USB I/O!
    let persist_rt = PersistRuntime::start_native(PersistRuntimeConfig::for_cmu_from_env());

    // 1. Start Renesas VIP SPI + DO_WDI hardware watchdog thread IMMEDIATELY (T=0)!
    //    Display open (Kodo GLES2 DRM/GBM/EGL primary, or legacy CPU fallback) runs pinned
    //    on `_ui_thread` so the Mesa `etnaviv` EGL context stays 100% single-thread local.
    //    Direct CarPlay HID fast-path forwards Commander knob & directional/push/back
    //    events straight over localhost UDP (<50 us) instead of waiting 6-17 ms for the
    //    overlay loop's VSYNC / IPC poll wakeup, sharing `CarPlayHidState` with the UI loop!
    let cli_args: Vec<String> = std::env::args().collect();
    let prewake_cfg = PreWakeRuntimeConfig::from_env_and_args(&cli_args);
    let prewake_hw_acc_probe = probe_hw_acc_on();
    let prewake_init_acc_on = resolve_initial_acc_on(&prewake_cfg, prewake_hw_acc_probe);
    let prewake_seed_vip_acc_off =
        should_seed_vip_boot_acc_off(&prewake_cfg, prewake_hw_acc_probe, prewake_init_acc_on);
    let prewake_bridge = Arc::new(PreWakeVipBridge::new(prewake_cfg.enabled));
    if prewake_cfg.enabled {
        println!(
            "GREENLIGHT_PREWAKE_ENABLED: init_acc_on={} hw_acc={:?} seed_vip_acc_off={} timeout_ms={} min_batt_mv={} bench_ctl={}",
            prewake_init_acc_on,
            prewake_hw_acc_probe,
            prewake_seed_vip_acc_off,
            prewake_cfg.prewake_timeout_ms,
            prewake_cfg.min_battery_mv,
            prewake_cfg.allow_bench_control
        );
    }

    let in_live_carplay_flag = Arc::new(AtomicBool::new(false));
    let display_sleeping = Arc::new(AtomicBool::new(false));
    let desired_brightness = Arc::new(AtomicU16::new(5000));
    let postdrive_darkened = Arc::new(AtomicBool::new(false));
    // P1-1: Zero disk I/O at T=0 before DO_WDI/GPIO43 spawn; paths hydrate lazily once /mnt/data mounts.
    let postdrive_cfg = PostDriveDaemonConfig::parse_flags(&cli_args);
    let carplay_hid = Arc::new(Mutex::new(CarPlayHidState::default()));
    let dual_rev = Arc::new(DualSourceReverse::new());
    let ui_events: Arc<Mutex<VecDeque<UiEvent>>> = Arc::new(Mutex::new(VecDeque::new()));
    let vip_tx_queue: Arc<Mutex<VecDeque<vip::VipMessage>>> =
        Arc::new(Mutex::new(VecDeque::new()));

    // 1a. Issue #30: Direct SoC GPIO43 (DI_VIP_SHIFTR) synchronous T=0 sample + 5 ms poller
    //     for sub-frame FMVSS 111 dual-source Reverse redundancy alongside Renesas VIP SPI!
    let _rev_gpio_handle = {
        let rev_bg = Arc::clone(&dual_rev);
        let rev_edge = Arc::clone(&dual_rev);
        let cp_live_bg = Arc::clone(&in_live_carplay_flag);
        let cp_hid_bg = Arc::clone(&carplay_hid);
        let rev_bl_bg = Arc::clone(&desired_brightness);
        let rev_sleep_bg = Arc::clone(&display_sleeping);
        let rev_pd_dark_bg = Arc::clone(&postdrive_darkened);
        let gpio_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let gpio_rec = FlightEmitter::new("daemon");
        let rev_min_bl = POSTDRIVE_MIN_RESTORE_BRIGHTNESS.max(PREWAKE_REVERSE_MIN_BRIGHTNESS);
        reverse_gpio::linux::init_and_spawn_reverse_gpio(rev_bg, move |engaged| {
            if engaged || rev_edge.is_hardware_reverse() {
                // FMVSS 111: Immediately un-darken backlight (>= 1500) on 0 ms hardware Reverse!
                rev_pd_dark_bg.store(false, Ordering::Release);
                rev_sleep_bg.store(false, Ordering::Release);
                if rev_bl_bg.load(Ordering::Acquire) < rev_min_bl {
                    rev_bl_bg.store(5000, Ordering::Release);
                }
                sync_carplay_hid_live(
                    false,
                    &rev_edge,
                    &cp_live_bg,
                    &cp_hid_bg,
                    gpio_hid_sock.as_ref(),
                    &gpio_rec,
                );
            }
        })
    };

    // Sample `dual_rev` AFTER synchronous T=0 GPIO43 init so Reverse at boot is never marked sleeping!
    // Update the shared atomics in-place (no shadowing) so the GPIO43 callback and UI/VIP threads
    // observe the exact same `display_sleeping` & `desired_brightness` instances.
    if prewake_cfg.enabled && !prewake_init_acc_on {
        if dual_rev.is_effective_reverse() {
            display_sleeping.store(false, Ordering::Release);
            desired_brightness.store(
                prewake_cfg
                    .reverse_brightness
                    .max(PREWAKE_REVERSE_MIN_BRIGHTNESS),
                Ordering::Release,
            );
        } else {
            display_sleeping.store(true, Ordering::Release);
            desired_brightness.store(0, Ordering::Release);
        }
    }

    let vip_telem_bg = Arc::clone(&vip_telem);
    let vip_dual_rev = Arc::clone(&dual_rev);
    let vip_carplay_flag = Arc::clone(&in_live_carplay_flag);
    let vip_sleeping_flag = Arc::clone(&display_sleeping);
    let vip_brightness = Arc::clone(&desired_brightness);
    let vip_pd_dark = Arc::clone(&postdrive_darkened);
    let vip_carplay_hid = Arc::clone(&carplay_hid);
    let vip_ui_events = Arc::clone(&ui_events);
    let vip_tx_bg = Arc::clone(&vip_tx_queue);
    let vip_persist = Arc::clone(&persist_rt);
    let vip_prewake_cfg = prewake_cfg.clone();
    let vip_prewake_bridge = Arc::clone(&prewake_bridge);
    let vip_handle = thread::spawn(move || {
        let direct_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let vip_rec = FlightEmitter::new("daemon");
        match vip::linux::VipSpiBus::open(vip::VIP_SPI_DEV, vip::VIP_IRQ_GPIO) {
            Ok(mut bus) => {
                if let Err(e) = run_daemon_vip_loop(
                    &mut bus,
                    &vip_telem_bg,
                    &vip_dual_rev,
                    &vip_carplay_flag,
                    &vip_sleeping_flag,
                    &vip_brightness,
                    &vip_pd_dark,
                    &postdrive_cfg,
                    &vip_carplay_hid,
                    &vip_ui_events,
                    &vip_tx_bg,
                    &vip_persist,
                    &vip_prewake_cfg,
                    prewake_init_acc_on,
                    prewake_seed_vip_acc_off,
                    &vip_prewake_bridge,
                    direct_hid_sock.as_ref(),
                    &vip_rec,
                ) {
                    eprintln!("VIP_LOOP_ERR: {e}");
                }
            }
            Err(e) => eprintln!("VIP_OPEN_ERR: {e}"),
        }
    });

    // 3. Probe silicon in background so 60 FPS animation starts with ZERO stall!
    // Issue #3 P1-1: Share `desired_brightness` so LVDS probe writes 0 during stealth pre-wake!
    let probe_status = Arc::clone(&hw_status);
    let probe_brightness = Arc::clone(&desired_brightness);
    thread::spawn(move || {
        thread::sleep(Duration::from_millis(80));
        probe::run_hw_probe(Some(&probe_status), Some(&probe_brightness));
        println!("=== GREENLIGHT_CMU_SUPERVISOR_RUNNING ===");
        loop {
            thread::sleep(Duration::from_secs(2));
            probe::refresh_subsystems(Some(&probe_status), None);
        }
    });

    // 4. Open zero-copy CODA960 DMABUF video IPC server + fallback SHM readers + UART5 RDS reader
    let mut video_ipc = VideoIpcServer::bind(VIDEO_SOCK_PATH);
    let proj_reader = projection_shm::linux::ProjectionShmReader::open_or_create(PROJECTION_SHM_PATH).ok();
    let cam_reader = projection_shm::linux::ProjectionShmReader::open_or_create(CAMERA_SHM_PATH).ok();
    let uart5_rds_rx = spawn_uart5_rds_reader();
    let mut proj_buf = vec![0u32; SCREEN_W * SCREEN_H];
    let mut cam_buf = vec![0u32; SCREEN_W * SCREEN_H];

    let ui_dual_rev = Arc::clone(&dual_rev);
    let ui_postdrive_darkened = Arc::clone(&postdrive_darkened);

    // 4a. Zero-flood LVDS UART1 Multi-Touch + Brightness thread (sleep-aware for Issue #1!)
    input::spawn_lvds_touch_thread(
        Arc::clone(&ui_events),
        Arc::clone(&desired_brightness),
        Arc::clone(&in_live_carplay_flag),
        Arc::clone(&display_sleeping),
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
    let ui_persist = Arc::clone(&persist_rt);
    let hid_sock = UdpSocket::bind("127.0.0.1:0").ok();

    let _ui_thread = thread::spawn(move || {
        // Primary path (Issue #7): Hardware Vivante GC2000 GLES2 Kodo Obsidian v1.3 compositor!
        // Created, made current, rendered, swapped, and dropped strictly on this single thread.
        // P0-3: Validate initial modeset `render_and_swap()` BEFORE committing to the Kodo loop so
        // any GBM/AddFB2/SetCrtc error drops `KodoGlesHost` (releasing DRM master) and falls back
        // cleanly to CPU `DrmDisplay::open()`.
        // P1-3: Sample `init_rev` inside `and_then()` AFTER `try_open()` completes so Reverse
        // engaged during DRM/EGL open is painted immediately on frame 0!
        let init_settings_preview = ui_persist.settings_snapshot();
        let kodo_ready = KodoGlesHost::try_open().and_then(|mut host| {
            let init_rev = ui_dual_rev.is_effective_reverse();
            let mut engine = KodoEngine::new_live();
            engine.set_setting_toggle_silent(
                4,
                greenlight_kodo::state::SYSTEM_ROW_REVERSE_GUIDES,
                init_settings_preview.display.reverse_guides,
            );
            engine.set_setting_cycle_silent(
                2,
                greenlight_kodo::state::DISPLAY_ROW_TIME_FORMAT,
                usize::from(init_settings_preview.display.time_format_24h),
            );
            if init_rev {
                engine.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.0);
            } else if prewake_cfg.enabled && !prewake_init_acc_on {
                engine.handle_input(KodoInput::SetNightScrim(1.0), 0.0);
            }
            engine.step(1.0 / 60.0, 0.0);
            host.render_and_swap(&engine, init_rev, None, None)
                .map_err(|e| format!("initial modeset swap failed: {e}"))?;
            println!("GREENLIGHT_UI_PAINTED_800x480_DRM");
            Ok((host, engine, init_rev))
        });

        match kodo_ready {
            Ok((kodo_host, kodo_engine, init_rev)) => {
                health_gate.mark_drm_painted("kodo_gles2");
                run_kodo_gles_compositor_loop(
                    kodo_host,
                    kodo_engine,
                    init_rev,
                    health_gate,
                    video_ipc,
                    proj_reader,
                    cam_reader,
                    uart5_rds_rx,
                    proj_buf,
                    cam_buf,
                    ui_events,
                    vip_tx_queue,
                    desired_brightness,
                    display_sleeping,
                    ui_postdrive_darkened,
                    ui_dual_rev,
                    in_live_carplay_flag,
                    carplay_hid,
                    ui_status,
                    ui_telem,
                    ui_persist,
                    prewake_cfg,
                    prewake_init_acc_on,
                    prewake_bridge,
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
        let mut legacy_backlight =
            ReverseBacklightGuard::new(desired_brightness.load(Ordering::Relaxed));
        if let Some(ref mut disp) = drm {
            let init_rev = ui_dual_rev.is_effective_reverse();
            if let Some(eff_br) = legacy_backlight.on_reverse_changed(init_rev) {
                desired_brightness.store(eff_br, Ordering::Relaxed);
                ui_status.lock().unwrap().brightness = eff_br;
            }
            let init_view = if init_rev {
                ActiveView::BackupCamera
            } else {
                ActiveView::Home(HomeTile::CarPlay)
            };
            let snap = ui_status.lock().unwrap().clone();
            let mut canvas = Canvas {
                width: SCREEN_W,
                height: SCREEN_H,
                pixels: &mut disp.scratch,
            };
            renderer.render(&mut canvas, init_view, &snap, &motion, None, None);
            disp.present();
            health_gate.mark_drm_painted("cpu_drm");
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

        loop {
            let now = Instant::now();
            let dt = now.duration_since(last_frame).as_secs_f32();
            last_frame = now;

            let elapsed = boot_t.elapsed().as_secs() as u32;
            let mut rev_hw = ui_dual_rev.is_effective_reverse();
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
                matches!(active_view, ActiveView::CarPlay) && carplay_live,
                &ui_dual_rev,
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
                    UiEvent::CanIllumination { .. }
                    | UiEvent::SetNightOverride(_)
                    | UiEvent::SetAutoScreenOff(_)
                    | UiEvent::SetWakeForNav(_)
                    | UiEvent::SetCommanderMapping { .. }
                    | UiEvent::SetTimezone(_)
                    | UiEvent::SaveFmPreset { .. }
                    | UiEvent::RemoveFmPreset { .. }
                    | UiEvent::SyncPersistVaults
                    | UiEvent::PairCarPlay { .. }
                    | UiEvent::UnpairCarPlay { .. }
                    | UiEvent::BluetoothBondCount(_)
                    | UiEvent::SetBtPairing(_)
                    | UiEvent::SimulateSspConfirm { .. }
                    | UiEvent::SetCarPlayFault(_)
                    | UiEvent::ClearPairings
                    | UiEvent::PreWakeBench(_)
                    | UiEvent::MapZoom(_)
                    | UiEvent::MapOrientationNorthUp(_)
                    | UiEvent::MapRecenter
                    | UiEvent::MapGps { .. }
                    | UiEvent::MapGpsClear
                    | UiEvent::MapLoadPack(_)
                    | UiEvent::MapDemo(_) => {}
                    UiEvent::SetReverseOverride(on) => {
                        rev_hw = ui_dual_rev.set_override(on);
                        if let Some(eff_br) = legacy_backlight.on_reverse_changed(rev_hw) {
                            desired_brightness.store(eff_br, Ordering::Relaxed);
                            ui_status.lock().unwrap().brightness = eff_br;
                        }
                        sync_carplay_hid_live(
                            matches!(active_view, ActiveView::CarPlay) && carplay_live,
                            &ui_dual_rev,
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
                            &ui_dual_rev,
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
                            matches!(active_view, ActiveView::CarPlay) && carplay_live,
                            &ui_dual_rev,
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
                                audio_player.yield_to_projection();
                            }
                            input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                        }
                    }
                    UiEvent::Volume(_) => {}
                    UiEvent::Knob(delta) => {
                        if !ui_dual_rev.is_effective_reverse()
                            && matches!(active_view, ActiveView::CarPlay)
                            && carplay_live
                        {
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
                                &ui_dual_rev,
                                &in_live_carplay_flag,
                                &carplay_hid,
                                hid_sock.as_ref(),
                                &ui_rec,
                            );
                            motion.trigger_transition();
                        } else if !ui_dual_rev.is_effective_reverse()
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
                                            matches!(active_view, ActiveView::CarPlay)
                                                && carplay_live,
                                            &ui_dual_rev,
                                            &in_live_carplay_flag,
                                            &carplay_hid,
                                            hid_sock.as_ref(),
                                            &ui_rec,
                                        );
                                        motion.trigger_transition();
                                        if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                            if audio_player.is_playing() {
                                                audio_player.yield_to_projection();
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
                        if !ui_dual_rev.is_effective_reverse()
                            && matches!(active_view, ActiveView::CarPlay)
                            && carplay_live
                        {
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
                                            matches!(active_view, ActiveView::CarPlay)
                                                && carplay_live,
                                            &ui_dual_rev,
                                            &in_live_carplay_flag,
                                            &carplay_hid,
                                            hid_sock.as_ref(),
                                            &ui_rec,
                                        );
                                        if matches!(active_view, ActiveView::CarPlay) && carplay_live {
                                            if audio_player.is_playing() {
                                                audio_player.yield_to_projection();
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
            rev_hw = ui_dual_rev.is_effective_reverse();
            let rendered_view = if rev_hw {
                ActiveView::BackupCamera
            } else {
                active_view
            };

            let cam_visible = matches!(rendered_view, ActiveView::BackupCamera);
            if let Some(r) = cam_reader.as_ref() {
                r.set_demand(cam_visible);
            }

            let in_live_carplay = !ui_dual_rev.is_effective_reverse()
                && matches!(rendered_view, ActiveView::CarPlay)
                && carplay_live;
            sync_carplay_hid_live(
                in_live_carplay,
                &ui_dual_rev,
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
                let (clock_h, clock_m) = {
                    let t = unsafe { libc::time(std::ptr::null_mut()) };
                    let tz = ui_persist.settings_snapshot().display.timezone;
                    if t > 1_600_000_000 {
                        if let Some((h, m)) = local_hm_for_timezone(t as i64, &tz) {
                            (u32::from(h), u32::from(m))
                        } else {
                            let mut tm: libc::tm = unsafe { std::mem::zeroed() };
                            if unsafe { !libc::localtime_r(&t, &mut tm).is_null() } {
                                (tm.tm_hour as u32, tm.tm_min as u32)
                            } else {
                                (10, 10)
                            }
                        }
                    } else {
                        (10, 10)
                    }
                };
                let vip_acks = ui_telem.rx_acks.load(Ordering::Relaxed);
                let wdi_kicks = ui_telem.wdi_kicks.load(Ordering::Relaxed);
                if !health_gate.is_published() {
                    match health_gate.evaluate_and_publish(vip_acks, wdi_kicks) {
                        Ok(true) => println!(
                            "GREENLIGHT_DAEMON_HEALTHY: mode={} vip_acks={vip_acks} wdi_kicks={wdi_kicks}",
                            health_gate.mode()
                        ),
                        Ok(false) => {}
                        Err(e) => eprintln!("GREENLIGHT_DAEMON_HEALTHY_ERR: {e}"),
                    }
                }
                let mut g = ui_status.lock().unwrap();
                g.vip_uptime_s = elapsed;
                g.vip_acks = vip_acks;
                g.wdi_kicks = wdi_kicks;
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
        Screen::Maps => "Maps",
        Screen::CarPlayStandby => "CarPlayStandby",
        Screen::CarPlay => "CarPlay",
        Screen::Reverse => "Reverse",
    }
}

fn drain_persist_quiesce_reports(persist_rt: &PersistRuntime) {
    while let Some(rep) = persist_rt.poll_quiesce_report() {
        println!(
            "GREENLIGHT_PERSIST_QUIESCE_DONE: elapsed_ms={} within_410ms={} persistent={} flushed_settings={} flushed_pairings={} synced_vaults={} synced_fs={} remounted_ro={}",
            rep.elapsed.as_millis(),
            rep.within_power_cut_window,
            rep.storage_was_persistent,
            rep.flushed_settings,
            rep.flushed_pairings,
            rep.synced_vaults.len(),
            rep.filesystem_synced,
            rep.remounted_read_only
        );
        for w in &rep.warnings {
            eprintln!("GREENLIGHT_PERSIST_QUIESCE_WARN: {w}");
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_postdrive_effects(
    eff: &PostDriveStepEffects,
    state: &mut vip::VipLinkState,
    persist_rt: &PersistRuntime,
    desired_brightness: &AtomicU16,
    display_sleeping: &AtomicBool,
    postdrive_darkened: &AtomicBool,
    rev_now: bool,
) -> bool {
    if rev_now {
        // FMVSS 111 defense-in-depth: Reverse unconditionally un-darkens and wakes LVDS >= 1500.
        postdrive_darkened.store(false, Ordering::Release);
        display_sleeping.store(false, Ordering::Release);
        if desired_brightness.load(Ordering::Acquire) < POSTDRIVE_MIN_RESTORE_BRIGHTNESS {
            desired_brightness.store(5000, Ordering::Release);
        }
    } else {
        postdrive_darkened.store(eff.display_darkened, Ordering::Release);
    }

    if let Some(level) = eff.display_brightness {
        if level == 0 && !rev_now {
            display_sleeping.store(true, Ordering::Release);
            desired_brightness.store(0, Ordering::Release);
        } else if level > 0 {
            display_sleeping.store(false, Ordering::Release);
            desired_brightness.store(
                level.clamp(POSTDRIVE_MIN_RESTORE_BRIGHTNESS, 5000),
                Ordering::Release,
            );
        }
    }

    for msg in &eff.vip_tx {
        state.enqueue(msg.clone());
    }

    if eff.quiesce_storage && persist_rt.trigger_acc_off_quiesce() {
        println!("VIP_POSTDRIVE_ACC_OFF -> spawned non-blocking <=250ms GL_DATA quiesce worker!");
    }
    if eff.resume_storage && persist_rt.trigger_acc_on_resume() {
        println!("VIP_POSTDRIVE_ACC_ON -> queued GL_DATA resume_writable()");
    }

    eff.enter_powerdown_sleep && !rev_now
}

#[allow(clippy::too_many_arguments)]
fn execute_vip_powerdown_sleep(
    bus: &mut vip::linux::VipSpiBus,
    state: &mut vip::VipLinkState,
    telemetry: &vip::linux::VipLiveTelemetry,
    persist_rt: &PersistRuntime,
    postdrive_rt: Option<&mut PostDriveRuntime>,
    last_wdi: &mut Instant,
    wdi_kicks: &mut u64,
    reason_label: &str,
) {
    if let Some(pd) = postdrive_rt.as_deref() {
        pd.abort_for_powerdown_now();
    }
    let _ = persist_rt.trigger_acc_off_quiesce();
    let q_wait_t0 = Instant::now();
    while !persist_rt.is_quiesce_idle() && q_wait_t0.elapsed() < Duration::from_millis(300) {
        if last_wdi.elapsed() >= Duration::from_millis(400) {
            if vip::linux::kick_hw_wdi(vip::HW_WDI_GPIO).is_ok() {
                *wdi_kicks += 1;
                telemetry.wdi_kicks.store(*wdi_kicks, Ordering::Relaxed);
            }
            *last_wdi = Instant::now();
        }
        thread::sleep(Duration::from_millis(20));
    }
    while let Some(rep) = persist_rt.poll_quiesce_report() {
        println!(
            "GREENLIGHT_PERSIST_QUIESCE_DONE: elapsed_ms={} within_410ms={} persistent={} synced_fs={} remounted_ro={}",
            rep.elapsed.as_millis(),
            rep.within_power_cut_window,
            rep.storage_was_persistent,
            rep.filesystem_synced,
            rep.remounted_read_only
        );
    }
    println!(
        "VIP_SAFE_SHUTDOWN_TRIGGERED ({reason_label} safe_shutdown={} acc_off={}) -> sending powerdown sequence!",
        state.safe_shutdown_seen, state.acc_off_seen
    );
    state.enqueue_powerdown();
    let drain_start = Instant::now();
    while drain_start.elapsed() < Duration::from_secs(2) && state.tx_queue_len() > 0 {
        if last_wdi.elapsed() >= Duration::from_millis(400) {
            if vip::linux::kick_hw_wdi(vip::HW_WDI_GPIO).is_ok() {
                *wdi_kicks += 1;
                telemetry.wdi_kicks.store(*wdi_kicks, Ordering::Relaxed);
            }
            *last_wdi = Instant::now();
        }
        if bus.wait_irq(50) {
            let (tx2, sd2) = state.next_tx_frame();
            if let Ok(rx2) = bus.transfer(&tx2) {
                let _ = state.on_rx_frame(&rx2, sd2);
            }
        }
    }
    println!("VIP_POWERDOWN_ACKED -> syncing and halting for 0.001A sleep!");
    unsafe {
        libc::sync();
    }
    if let Some(pd) = postdrive_rt {
        pd.mark_powerdown_halting();
    }
}

/// Daemon VIP SPI loop driving Renesas keepalive, 400 ms `DO_WDI`, 900 ms heartbeat,
/// live VIP `MSG_CAN_DAY_MODE (0x00e0)` illumination forwarding, sleep-aware `<50 us` CarPlay
/// HID fast-path, outbound HAL VIP TX queue, opt-in `#4` post-drive STA/OTA supervisor, and
/// FMVSS 111 Reverse-gated `Safe_Shutdown`.
#[allow(clippy::too_many_arguments)]
fn run_daemon_vip_loop(
    bus: &mut vip::linux::VipSpiBus,
    telemetry: &vip::linux::VipLiveTelemetry,
    dual_rev: &DualSourceReverse,
    carplay_flag: &AtomicBool,
    display_sleeping: &AtomicBool,
    desired_brightness: &AtomicU16,
    postdrive_darkened: &AtomicBool,
    postdrive_cfg: &PostDriveDaemonConfig,
    carplay_hid: &Mutex<CarPlayHidState>,
    ui_events: &Mutex<VecDeque<UiEvent>>,
    vip_tx_queue: &Mutex<VecDeque<vip::VipMessage>>,
    persist_rt: &PersistRuntime,
    prewake_cfg: &PreWakeRuntimeConfig,
    prewake_init_acc_on: bool,
    seed_vip_acc_off: bool,
    prewake_bridge: &PreWakeVipBridge,
    direct_hid_sock: Option<&UdpSocket>,
    vip_rec: &FlightEmitter,
) -> Result<(), greenlight_hal::HalError> {
    let mut state = vip::VipLinkState::new();
    if seed_vip_acc_off {
        // Issue #3 P1-2: Hardware DI_ACC_SENSE proved ACC is OFF at boot (VIP may not re-emit
        // 0x0041/0x0044 [02,00]). Seed acc_off_seen & acc_off_since so the 95 s VIP ceiling and
        // 6 s stray-wake timeout arm immediately (cleared automatically on VIP ACC ON / IGN RUN).
        state.acc_off_seen = true;
    }
    if prewake_cfg.enabled {
        if let Some(ref cal_path) = prewake_cfg.atod_calibration_path {
            match load_atod_calibration_file(cal_path) {
                Ok(cal) => {
                    state.set_atod_calibration(Some(cal));
                    prewake_bridge.set_atod_calibrated(true);
                    println!(
                        "VIP_ATOD_CALIBRATION_LOADED: path={} msg_id=0x{:04x} offset={}",
                        cal_path.display(),
                        cal.msg_id,
                        cal.byte_offset
                    );
                }
                Err(e) => {
                    eprintln!("VIP_ATOD_CALIBRATION_ERR: {e} (pre-wake fails closed)");
                }
            }
        }
        if let Some(ref rule_path) = prewake_cfg.door_unlock_rule_path {
            match load_door_unlock_rule_file(rule_path) {
                Ok(rule) => {
                    state.set_door_unlock_rule(Some(rule));
                    println!(
                        "VIP_DOOR_UNLOCK_RULE_LOADED: path={} msg_id=0x{:04x} offset={} mask=0x{:02x}",
                        rule_path.display(),
                        rule.msg_id,
                        rule.byte_offset,
                        rule.mask
                    );
                }
                Err(e) => {
                    eprintln!("VIP_DOOR_UNLOCK_RULE_ERR: {e}");
                }
            }
        }
    }
    state.enqueue_startup_handshake();
    let mut last_postdrive_rev = state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse();
    let mut postdrive_rt: Option<PostDriveRuntime> = if postdrive_cfg.enabled {
        let mut rt = PostDriveRuntime::start_native(postdrive_cfg);
        if let Some(cal) = rt
            .try_hydrate_from_disk(0, persist_rt.storage_mode().is_persistent(), true)
            .or(postdrive_cfg.atod_calibration)
        {
            state.set_atod_calibration(Some(cal));
            if prewake_bridge.is_enabled() {
                prewake_bridge.set_atod_calibrated(true);
            }
        }
        if last_postdrive_rev {
            let _ = rt.on_reverse_changed(0, true);
        }
        println!(
            "GREENLIGHT_POSTDRIVE_SUPERVISOR_ENABLED: telemetry={:?} profile_loaded={} init_rev={}",
            rt.telemetry_mode(),
            rt.is_profile_loaded(),
            last_postdrive_rev
        );
        Some(rt)
    } else {
        None
    };
    let mut power_arbiter =
        VipPowerModeArbiter::new(postdrive_rt.is_some(), prewake_bridge.is_enabled(), prewake_init_acc_on);
    let started = Instant::now();
    let mut last_hb = Instant::now();
    let mut last_wdi = Instant::now() - Duration::from_secs(1);
    let mut last_log = Instant::now();
    let mut acc_off_since: Option<Instant> = if seed_vip_acc_off {
        Some(Instant::now())
    } else {
        None
    };
    let mut prewake_hold_since: Option<Instant> = None;
    let mut bookmark_hold_start: Option<(CarKey, Instant)> = None;
    let mut irq_count: u64 = 0;
    let mut tx_data_count: u64 = 0;
    let mut wdi_kicks: u64 = 0;

    println!(
        "VIP_LOOP_START: spidev={} wdi_gpio={} speed={}Hz mode={}",
        vip::VIP_SPI_DEV,
        vip::HW_WDI_GPIO,
        vip::VIP_SPI_SPEED_HZ,
        vip::VIP_SPI_MODE
    );

    if vip::linux::kick_hw_wdi(vip::HW_WDI_GPIO).is_ok() {
        wdi_kicks += 1;
        last_wdi = Instant::now();
        telemetry.wdi_kicks.store(wdi_kicks, Ordering::Relaxed);
    }

    let mut initial_pending = bus.is_irq_low();
    let max_duration = Duration::from_secs(36_000);

    while started.elapsed() < max_duration {
        // Drain any verified HAL outbound VIP messages (e.g. MSG_MIC_PWR_EN on phone call)
        if let Ok(mut txq) = vip_tx_queue.lock() {
            while let Some(msg) = txq.pop_front() {
                state.enqueue(msg);
            }
        }

        // Pet external hardware watchdog (DO_WDI gpio-84) every 400 ms
        if last_wdi.elapsed() >= Duration::from_millis(400) {
            if vip::linux::kick_hw_wdi(vip::HW_WDI_GPIO).is_ok() {
                wdi_kicks += 1;
                telemetry.wdi_kicks.store(wdi_kicks, Ordering::Relaxed);
            }
            last_wdi = Instant::now();
        }

        // Issue #27: Non-blocking poll for completed <=250 ms GL_DATA ACC-OFF quiesce worker
        drain_persist_quiesce_reports(persist_rt);
        if let Some(ref mut pd) = postdrive_rt
            && pd.is_quiescing_storage()
            && persist_rt.is_quiesce_idle()
        {
            let now_ms = started.elapsed().as_millis() as u64;
            let rev_now = state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse();
            let eff = pd.on_storage_quiesced(now_ms);
            if apply_postdrive_effects(
                &eff,
                &mut state,
                persist_rt,
                desired_brightness,
                display_sleeping,
                postdrive_darkened,
                rev_now,
            ) {
                execute_vip_powerdown_sleep(
                    bus,
                    &mut state,
                    telemetry,
                    persist_rt,
                    Some(pd),
                    &mut last_wdi,
                    &mut wdi_kicks,
                    &format!("postdrive={:?}", eff.sleep_reason),
                );
                return Ok(());
            }
        }

        let got_irq = if initial_pending {
            initial_pending = false;
            true
        } else {
            bus.wait_irq(50)
        };

        if got_irq {
            irq_count += 1;
            let (tx, sent_data) = state.next_tx_frame();
            if sent_data {
                tx_data_count += 1;
            }
            let rx = bus.transfer(&tx)?;
            let (decoded, events) = state.on_rx_frame(&rx, sent_data);
            telemetry.rx_acks.store(state.rx_acks, Ordering::Relaxed);
            telemetry
                .rx_valid
                .store(state.rx_valid_frames, Ordering::Relaxed);
            telemetry.rx_nacks.store(state.rx_nacks, Ordering::Relaxed);
            telemetry
                .acc_off
                .store(state.acc_off_seen, Ordering::Relaxed);

            if let vip::RxFrame::Data(ref msg) = decoded {
                if msg.msg_id == vip::MSG_HB_REQ {
                    println!(
                        "VIP_HB_REQ [{:6.2}s] count={} -> queued 0x0030!",
                        started.elapsed().as_secs_f64(),
                        state.hb_requests
                    );
                } else if msg.msg_id != 0x0175 {
                    println!(
                        "VIP_RX [{:6.2}s] id=0x{:04x} len={} data={:02x?}",
                        started.elapsed().as_secs_f64(),
                        msg.msg_id,
                        msg.payload.len(),
                        msg.payload
                    );
                }
            }

            for ev in &events {
                println!(
                    "HAL_EVENT [{:6.2}s]: {:?}",
                    started.elapsed().as_secs_f64(),
                    ev
                );
                let postdrive_acc_off_active = postdrive_rt
                    .as_ref()
                    .is_some_and(PostDriveRuntime::is_acc_off_active);
                let routing = power_arbiter.route_vip_event(ev, postdrive_acc_off_active);
                match ev {
                    CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                        let hw_rev = dual_rev.update_vip(*engaged);
                        if hw_rev {
                            sync_carplay_hid_live(
                                false,
                                dual_rev,
                                carplay_flag,
                                carplay_hid,
                                direct_hid_sock,
                                vip_rec,
                            );
                        }
                    }
                    CarEvent::Power(PowerEvent::AccChanged { on }) => {
                        if routing.forward_to_prewake {
                            prewake_bridge.push_event(ev.clone());
                        }
                        if routing.run_legacy_acc_persist {
                            // Issue #27 (P0-3): `run_daemon_vip_loop` is the SOLE authoritative caller
                            // of `PersistRuntime::trigger_acc_off_quiesce` / `trigger_acc_on_resume`
                            // (no duplicate async `UiEvent` bounce race!). Non-blocking (<0.1 ms) so
                            // `GL_DATA` syncs & remounts `MS_RDONLY` well inside the 410 ms ACC-OFF
                            // window without ever stalling 400/500 ms `DO_WDI` or 0 ms Reverse.
                            if *on {
                                if persist_rt.trigger_acc_on_resume() {
                                    println!("VIP_ACC_ON -> queued GL_DATA resume_writable()");
                                }
                            } else if persist_rt.trigger_acc_off_quiesce() {
                                println!(
                                    "VIP_ACC_OFF -> spawned non-blocking <=250ms GL_DATA quiesce worker!"
                                );
                            }
                        }
                    }
                    CarEvent::Power(PowerEvent::IgnitionChanged { state }) => {
                        if routing.forward_to_prewake {
                            prewake_bridge.push_event(ev.clone());
                        }
                        if *state == IgnitionState::Run && persist_rt.trigger_acc_on_resume() {
                            println!("VIP_IGN_RUN -> queued GL_DATA resume_writable()");
                        }
                    }
                    CarEvent::Power(PowerEvent::ShutdownRequested { .. }) => {
                        if routing.forward_to_prewake {
                            prewake_bridge.push_event(ev.clone());
                        }
                        if persist_rt.trigger_acc_off_quiesce() {
                            println!(
                                "VIP_SHUTDOWN_REQ -> spawned non-blocking <=250ms GL_DATA quiesce worker!"
                            );
                        }
                    }
                    CarEvent::Power(
                        PowerEvent::BatteryVoltageMv { .. } | PowerEvent::DoorUnlockWake,
                    ) => {
                        if routing.forward_to_prewake {
                            prewake_bridge.push_event(ev.clone());
                        }
                    }
                    CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                        night_mode,
                        dimmer_level,
                    }) => {
                        // Issue #1 & #10: Live VIP 0x00e0 Day/Night illumination -> UI/Backlight/CarPlay
                        if let Ok(mut uq) = ui_events.lock()
                            && uq.len() < 128
                        {
                            uq.push_back(UiEvent::CanIllumination {
                                night_mode: *night_mode,
                                dimmer_level: *dimmer_level,
                            });
                        }
                    }
                    CarEvent::Input(inp) => {
                        let mut consumed = false;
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
                                        consumed = true;
                                    }
                                }
                            }
                            _ => {}
                        }

                        let rev_now = dual_rev.is_hardware_reverse();
                        let sleeping_now = display_sleeping.load(Ordering::Acquire);
                        // Issue #1: While sleeping/fading at night, bypass CarPlay HID fast-path so
                        // the UI thread wakes the display cleanly and swallows that first wake blip!
                        if !consumed && !sleeping_now {
                            consumed = !matches!(
                                process_vip_carplay_fastpath_with(
                                    inp,
                                    carplay_flag,
                                    rev_now,
                                    carplay_hid,
                                    Instant::now(),
                                    |report, count| {
                                        for _ in 0..count {
                                            emit_carplay_hid_report(
                                                direct_hid_sock,
                                                vip_rec,
                                                report,
                                            );
                                        }
                                    },
                                ),
                                VipFastPathAction::PassThrough
                            );
                        }

                        if !consumed
                            && let Ok(mut q) = telemetry.input_queue.lock()
                            && q.len() < 128
                        {
                            q.push_back(inp.clone());
                        }
                    }
                    _ => {}
                }

                // Issue #4: Opt-in Layer-2 post-drive supervisor consumes HAL events directly
                // (PowerEvent::AccChanged, BatteryVoltageMv, ShutdownRequested). Reverse is driven
                // authoritatively by dual-source `state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse()`
                // so a bus-only `ReverseChanged { engaged: false }` can never override GPIO43.
                if let Some(ref mut pd) = postdrive_rt {
                    let now_ms = started.elapsed().as_millis() as u64;
                    let rev_now =
                        state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse();
                    if rev_now != last_postdrive_rev {
                        last_postdrive_rev = rev_now;
                        let pre_rev_eff = pd.on_reverse_changed(now_ms, rev_now);
                        if apply_postdrive_effects(
                            &pre_rev_eff,
                            &mut state,
                            persist_rt,
                            desired_brightness,
                            display_sleeping,
                            postdrive_darkened,
                            rev_now,
                        ) {
                            execute_vip_powerdown_sleep(
                                bus,
                                &mut state,
                                telemetry,
                                persist_rt,
                                Some(pd),
                                &mut last_wdi,
                                &mut wdi_kicks,
                                &format!("postdrive_rev={:?}", pre_rev_eff.sleep_reason),
                            );
                            return Ok(());
                        }
                    }
                    if routing.forward_to_postdrive {
                        if matches!(ev, CarEvent::Power(PowerEvent::AccChanged { on: false }))
                            && let Some(cal) = pd.try_hydrate_from_disk(
                                now_ms,
                                persist_rt.storage_mode().is_persistent(),
                                true,
                            )
                        {
                            state.set_atod_calibration(Some(cal));
                            if prewake_bridge.is_enabled() {
                                prewake_bridge.set_atod_calibrated(true);
                            }
                        }
                        let eff = pd.on_hal_event(now_ms, ev);
                        if apply_postdrive_effects(
                            &eff,
                            &mut state,
                            persist_rt,
                            desired_brightness,
                            display_sleeping,
                            postdrive_darkened,
                            rev_now,
                        ) {
                            execute_vip_powerdown_sleep(
                                bus,
                                &mut state,
                                telemetry,
                                persist_rt,
                                Some(pd),
                                &mut last_wdi,
                                &mut wdi_kicks,
                                &format!("postdrive={:?}", eff.sleep_reason),
                            );
                            return Ok(());
                        }
                    }
                }
            }

            if state.acc_off_seen {
                if acc_off_since.is_none() {
                    acc_off_since = Some(Instant::now());
                }
            } else {
                acc_off_since = None;
            }
        }

        if state.acc_off_seen && prewake_bridge.is_holding_power() {
            if prewake_hold_since.is_none() {
                prewake_hold_since = Some(Instant::now());
            }
        } else {
            prewake_hold_since = None;
        }

        // Issue #4: Non-blocking <=50 ms post-drive lazy /mnt/data hydration + reverse edge +
        // storage-quiesce idle handoff + worker drain + timer tick.
        if let Some(ref mut pd) = postdrive_rt {
            let now_ms = started.elapsed().as_millis() as u64;
            if let Some(cal) =
                pd.try_hydrate_from_disk(now_ms, persist_rt.storage_mode().is_persistent(), false)
            {
                state.set_atod_calibration(Some(cal));
                if prewake_bridge.is_enabled() {
                    prewake_bridge.set_atod_calibrated(true);
                }
            }
            let rev_now = state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse();
            if rev_now != last_postdrive_rev {
                last_postdrive_rev = rev_now;
                let rev_eff = pd.on_reverse_changed(now_ms, rev_now);
                if apply_postdrive_effects(
                    &rev_eff,
                    &mut state,
                    persist_rt,
                    desired_brightness,
                    display_sleeping,
                    postdrive_darkened,
                    rev_now,
                ) {
                    execute_vip_powerdown_sleep(
                        bus,
                        &mut state,
                        telemetry,
                        persist_rt,
                        Some(pd),
                        &mut last_wdi,
                        &mut wdi_kicks,
                        &format!("postdrive_rev={:?}", rev_eff.sleep_reason),
                    );
                    return Ok(());
                }
            }

            drain_persist_quiesce_reports(persist_rt);
            if pd.is_quiescing_storage() && persist_rt.is_quiesce_idle() {
                let q_eff = pd.on_storage_quiesced(now_ms);
                if apply_postdrive_effects(
                    &q_eff,
                    &mut state,
                    persist_rt,
                    desired_brightness,
                    display_sleeping,
                    postdrive_darkened,
                    rev_now,
                ) {
                    execute_vip_powerdown_sleep(
                        bus,
                        &mut state,
                        telemetry,
                        persist_rt,
                        Some(pd),
                        &mut last_wdi,
                        &mut wdi_kicks,
                        &format!("postdrive_quiesce={:?}", q_eff.sleep_reason),
                    );
                    return Ok(());
                }
            }

            let tick_eff = pd.tick(now_ms);
            if apply_postdrive_effects(
                &tick_eff,
                &mut state,
                persist_rt,
                desired_brightness,
                display_sleeping,
                postdrive_darkened,
                rev_now,
            ) {
                execute_vip_powerdown_sleep(
                    bus,
                    &mut state,
                    telemetry,
                    persist_rt,
                    Some(pd),
                    &mut last_wdi,
                    &mut wdi_kicks,
                    &format!("postdrive_tick={:?}", tick_eff.sleep_reason),
                );
                return Ok(());
            }
        }

        // P2-5 + #30 + #3: Match `vip.rs` Reverse bus-state parity + GPIO43 dual-source Reverse so
        // FMVSS 111 shutdown inhibit checks live bus state AND hardware GPIO43/VIP Reverse.
        let rev_now = state.is_bus_reverse_engaged() || dual_rev.is_hardware_reverse();
        let pwr_decision = prewake_bridge.vip_powerdown_decision(
            rev_now,
            state.safe_shutdown_seen,
            acc_off_since.map(|t0| t0.elapsed()),
            prewake_hold_since.map(|t0| t0.elapsed()),
        );

        // FMVSS 111: Never execute Safe_Shutdown / ACC-OFF / PreWake powerdown while Reverse is engaged!
        // When `postdrive_rt` is NOT actively holding an ACC-OFF cycle (including when `--enable-postdrive-sync`
        // is OFF or during a `#3` stray-wake at boot), `#3` / legacy `VipPowerdownDecision::Execute` owns sleep.
        // When `postdrive_rt` IS holding an ACC-OFF cycle, it owns sleep while still honoring explicit `#3`
        // Pre-Wake powerdown (`prewake_bridge.is_powerdown_requested()`).
        let postdrive_holding_acc_off = postdrive_rt
            .as_ref()
            .is_some_and(PostDriveRuntime::is_acc_off_active);
        let allow_legacy_or_prewake_sleep = power_arbiter.allow_legacy_or_prewake_powerdown(
            postdrive_holding_acc_off,
            prewake_bridge.is_powerdown_requested(),
        );
        if pwr_decision == VipPowerdownDecision::Execute && allow_legacy_or_prewake_sleep {
            execute_vip_powerdown_sleep(
                bus,
                &mut state,
                telemetry,
                persist_rt,
                postdrive_rt.as_mut(),
                &mut last_wdi,
                &mut wdi_kicks,
                &format!("prewake_pd={}", prewake_bridge.is_powerdown_requested()),
            );
            return Ok(());
        }

        // Periodic 0.9s heartbeat (beats 5s VIP timeout with huge margin)
        if last_hb.elapsed() >= Duration::from_millis(900) {
            state.enqueue_heartbeat();
            last_hb = Instant::now();
        }

        // Exact VIP_ALIVE telemetry every 2.0s (required by scripts/bench-e2e.sh!)
        if last_log.elapsed() >= Duration::from_secs(2) {
            println!(
                "VIP_ALIVE uptime={:.1}s wdi_kicks={} irqs={} tx={} rx_valid={} acks={} nacks={} bad_csum={} hb_req={} hb_tx={} hello={}",
                started.elapsed().as_secs_f64(),
                wdi_kicks,
                irq_count,
                tx_data_count,
                state.rx_valid_frames,
                state.rx_acks,
                state.rx_nacks,
                state.rx_bad_checksums,
                state.hb_requests,
                state.hb_responses_queued,
                state.vip_hello_seen
            );
            last_log = Instant::now();
        }
    }
    Ok(())
}

/// Apply every HAL command produced by `ProjectionCoordinator` consistently: yield playing
/// native USB ALSA audio whenever projection acquires `AudioStream::Media`, forward
/// `CarCommand::Hud` through `VehicleHalCoordinator` (enforcing TBT mutual exclusion, FMVSS 111
/// Reverse interlock, and opt-in ADD HUD TX gate), then emit on HAL.
fn apply_aa_hal_commands(
    ts_ms: u64,
    cmds: Vec<CarCommand>,
    audio_player: &mut UsbAudioPlayer,
    vehicle_hal: &mut VehicleHalCoordinator,
) {
    for cmd in cmds {
        if matches!(
            cmd,
            CarCommand::Audio(AudioCommand::RequestFocus {
                stream: AudioStream::Media
            })
        ) {
            audio_player.yield_to_projection();
        }
        if let CarCommand::Hud(ref hud_cmd) = cmd {
            let _ = vehicle_hal.apply_hud_command(HudGuidanceSource::AndroidAuto, hud_cmd.clone());
        }
        emit_hal_command(ts_ms, cmd);
    }
}

fn apply_prewake_outcome(
    outcome: PreWakeStepOutcome,
    vip_tx_queue: &Mutex<VecDeque<vip::VipMessage>>,
    persist_rt: &PersistRuntime,
    audio_player: &mut UsbAudioPlayer,
) {
    if !outcome.vip_messages.is_empty()
        && let Ok(mut txq) = vip_tx_queue.lock()
    {
        for msg in outcome.vip_messages {
            if txq.len() < 32 {
                txq.push_back(msg);
            }
        }
    }
    if outcome.trigger_persist_quiesce {
        let _ = persist_rt.trigger_acc_off_quiesce();
    }
    if outcome.trigger_persist_resume {
        let _ = persist_rt.trigger_acc_on_resume();
    }
    if outcome.suppress_usb_audio && audio_player.is_playing() {
        audio_player.pause();
    }
}

/// Primary 60.0 FPS Hardware GLES2 Kodo Obsidian v1.3 Compositor Loop (Vivante GC2000 `etnaviv`)
/// wired with Issues #1, #2, #3, #9, and #10 (`DaemonSubsystems`, `ContinuityIpcBridge`,
/// `AsyncAlsaAudioHardware`, `DayNightBacklightController`, `FmTunerController`, `PreWakeCoordinator`).
#[allow(clippy::too_many_arguments)]
fn run_kodo_gles_compositor_loop(
    mut host: KodoGlesHost,
    mut engine: KodoEngine,
    init_rev: bool,
    mut health_gate: DaemonHealthGate,
    mut video_ipc: Option<VideoIpcServer>,
    proj_reader: Option<projection_shm::linux::ProjectionShmReader>,
    cam_reader: Option<projection_shm::linux::ProjectionShmReader>,
    uart5_rds_rx: std::sync::mpsc::Receiver<Vec<u8>>,
    mut proj_buf: Vec<u32>,
    mut cam_buf: Vec<u32>,
    ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    vip_tx_queue: Arc<Mutex<VecDeque<vip::VipMessage>>>,
    desired_brightness: Arc<AtomicU16>,
    display_sleeping: Arc<AtomicBool>,
    postdrive_darkened: Arc<AtomicBool>,
    ui_dual_rev: Arc<DualSourceReverse>,
    in_live_carplay_flag: Arc<AtomicBool>,
    carplay_hid: Arc<Mutex<CarPlayHidState>>,
    ui_status: Arc<Mutex<HardwareStatus>>,
    ui_telem: Arc<vip::linux::VipLiveTelemetry>,
    persist_rt: Arc<PersistRuntime>,
    prewake_cfg: PreWakeRuntimeConfig,
    prewake_init_acc_on: bool,
    prewake_bridge: Arc<PreWakeVipBridge>,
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

    // Issue #31 Track 3: Isolated OEM Vehicle HAL config (all live bus TX gates strictly false by default).
    let cli_args: Vec<String> = std::env::args().collect();
    let vhal_cfg = VehicleHalConfig::from_env_and_args(&cli_args);
    let amp_profile = vhal_cfg.amp_profile;
    let mut subsys = DaemonSubsystems::new(
        AsyncAlsaAudioHardware::spawn(ALSA_CARD_INDEX, amp_profile),
        AtomicBacklightSink::new(Arc::clone(&desired_brightness))
            .with_dark_override(Arc::clone(&postdrive_darkened)),
        button_router_config_from_env(),
        try_load_oem_icons(),
    )
    .with_persistence(Arc::clone(&persist_rt));
    let mut prewake = PreWakeCoordinator::new(
        prewake_cfg,
        prewake_bridge,
        LinuxPreWakeServiceHooks::new(),
    );
    // Issue #3 P1-1: Arm stealth backlight (0) & stealth audio mute BEFORE `subsys.init(0)` and
    // `hydrate_from_settings()` so zero non-zero backlight writes or ALSA unmute->mute pops occur!
    prewake.arm_boot_stealth_before_init(init_rev, prewake_init_acc_on, 0, &mut subsys);
    subsys.init(0);
    // Issue #27: Hydrate KodoEngine + DaemonSubsystems from persisted UserSettings at startup
    let initial_settings = persist_rt.settings_snapshot();
    subsys.hydrate_from_settings(&initial_settings, 0, &mut engine, 0.0);
    let mut continuity_ipc = ContinuityIpcBridge::bind_default();
    // P0-A + #27: Share live DualSourceReverse & PersistRuntime directly with LinuxBluezBackend
    let mut pairing = PairingController::new(LinuxBluezBackend::spawn(
        Arc::clone(&ui_dual_rev),
        Arc::clone(&persist_rt),
    ));
    let mut map_rt = MapRuntime::spawn_native();
    map_rt.set_reverse_engaged(init_rev);
    let mut audio_player = UsbAudioPlayer::new();
    if prewake.is_enabled() {
        let init_out = prewake.initialize(
            init_rev,
            prewake_init_acc_on,
            0,
            &mut subsys,
            &mut engine,
            0.0,
        );
        apply_prewake_outcome(init_out, &vip_tx_queue, &persist_rt, &mut audio_player);
        display_sleeping.store(
            subsys.is_display_sleeping_or_fading() || postdrive_darkened.load(Ordering::Acquire),
            Ordering::Release,
        );
        ui_status.lock().unwrap().brightness = subsys.backlight_state().hardware_level;
    } else {
        if init_rev {
            subsys.on_reverse_changed(true, 0, &mut engine, 0.0);
        }
        ui_status.lock().unwrap().brightness = subsys.backlight_state().hardware_level;
    }
    let mut last_prewake_carplay_live = false;
    let mut last_usb_lib_gen = 0u64;
    let mut last_usb_duck_db = u8::MAX;
    let mut last_usb_rms_bits: Option<u32> = None;
    let ui_rec = FlightEmitter::new("daemon");

    // Issue #31 Track 3: Isolated OEM Vehicle HAL coordinator & non-blocking Unix IPC server.
    let mut vehicle_hal = VehicleHalCoordinator::new(vhal_cfg.clone(), Some(Arc::clone(&persist_rt)));
    if init_rev {
        vehicle_hal.set_reverse_active(true);
    }
    let initial_vhal_hydrated = vehicle_hal.hydrate_from_settings(&initial_settings);
    engine.handle_input(
        KodoInput::VehicleCapabilitiesUpdated(vehicle_hal.kodo_vehicle_state()),
        0.0,
    );
    let mut last_vhal_rev = vehicle_hal.state_revision();
    let mut vhal_late_hydrated =
        persist_rt.storage_mode().is_persistent() && initial_vhal_hydrated;
    let mut vhal_late_eq_hydrated = persist_rt.storage_mode().is_persistent();
    let restrict_vhal_dir =
        vhal_cfg.ipc_socket_path.parent() == Some(std::path::Path::new("/run/greenlight"));
    let mut vehicle_hal_ipc =
        match VehicleHalIpcServer::bind(&vhal_cfg.ipc_socket_path, restrict_vhal_dir) {
            Ok(srv) => {
                println!("GREENLIGHT_VEHICLE_HAL_IPC_READY: {}", srv.path().display());
                Some(srv)
            }
            Err(e) => {
                eprintln!("GREENLIGHT_VEHICLE_HAL_IPC_WARN: {e}");
                None
            }
        };

    // Issue #15 / #31: Strictly opt-in Wireless Android Auto runtime (`--aa-enable` or `GREENLIGHT_AA_ENABLE=1`).
    // Disabled by default for v1.0 CarPlay/Kodo daily driver (zero overhead when off).
    let aa_cfg = AaRuntimeConfig::from_env_and_args(&cli_args);
    let mut aa_runtime: Option<AaRuntime> = if aa_cfg.enabled {
        match AaRuntime::start(&aa_cfg) {
            Ok(mut rt) => {
                if init_rev {
                    let step = rt.coordinator_mut().on_reverse_changed(true, 0);
                    apply_aa_hal_commands(0, step.hal_commands, &mut audio_player, &mut vehicle_hal);
                }
                Some(rt)
            }
            Err(e) => {
                eprintln!("GREENLIGHT_AA_INIT_ERR: continuing without Android Auto ({e})");
                None
            }
        }
    } else {
        None
    };
    let mut last_aa_connected = false;
    let mut aa_touch_down = false;

    let mut last_frame = Instant::now();
    let mut fps_frames = 0u32;
    let mut fps_timer = Instant::now();
    let mut gpu_wait_accum_us = 0u64;
    let mut missed_vsync_count = 0u32;
    let mut dmabuf_frames_presented = 0u64;
    let mut last_status_sec = u32::MAX;
    let mut last_usb_gen = 0u64;
    let mut last_rev_hw = init_rev;
    let mut last_cam_live = false;
    let mut last_ui_brightness = u16::MAX;
    let mut last_proj_seq = 0u32;
    let mut last_cam_seq = 0u32;
    let mut cam_has_frame = false;
    let mut last_presented_screen: Option<Screen> = None;
    let mut native_touch_down = false;
    let mut last_overlay_flip = Instant::now();
    // P1-3: Reusable hot-loop scratch buffers (zero 60 Hz heap reallocations)
    let mut pending_events: Vec<UiEvent> = Vec::with_capacity(64);
    let mut drained_actions: Vec<KodoAction> = Vec::with_capacity(64);
    let mut continuity_events: Vec<ContinuityEvent> = Vec::with_capacity(16);

    println!(
        "GREENLIGHT_KODO_LOOP_START: home_mode={:?} amp={:?}",
        subsys.buttons.config().home_mapping,
        amp_profile
    );

    loop {
        let now = Instant::now();
        let dt = now.duration_since(last_frame).as_secs_f32().clamp(0.001, 0.05);
        last_frame = now;
        let now_dur = boot_t.elapsed();
        let now_s = now_dur.as_secs_f64();
        let now_ms = now_dur.as_millis() as u64;
        let elapsed = now_s as u32;

        // 1. FMVSS 111 Hardware Reverse preemption (checked first on every tick!)
        let mut rev_hw = ui_dual_rev.is_effective_reverse();
        if rev_hw != last_rev_hw {
            last_rev_hw = rev_hw;
            if rev_hw {
                // FMVSS 111: Clear any post-drive darkening override before applying Reverse brightness!
                postdrive_darkened.store(false, Ordering::Release);
            }
            vehicle_hal.set_reverse_active(rev_hw);
            if let Some(ref mut aa_rt) = aa_runtime {
                let step = aa_rt.coordinator_mut().on_reverse_changed(rev_hw, now_ms);
                apply_aa_hal_commands(
                    now_ms,
                    step.hal_commands,
                    &mut audio_player,
                    &mut vehicle_hal,
                );
            }
            if rev_hw {
                aa_touch_down = false;
            }
            map_rt.set_reverse_engaged(rev_hw);
            if prewake.is_enabled() {
                let pw_rev = prewake.on_reverse_changed(
                    now_ms,
                    rev_hw,
                    ReverseSource::Gpio,
                    &mut subsys,
                    &mut engine,
                    now_s,
                );
                apply_prewake_outcome(pw_rev, &vip_tx_queue, &persist_rt, &mut audio_player);
            } else {
                subsys.on_reverse_changed(rev_hw, now_ms, &mut engine, now_s);
            }
            ui_status.lock().unwrap().brightness = subsys.backlight_state().hardware_level;
            if rev_hw {
                sync_carplay_hid_live(
                    false,
                    &ui_dual_rev,
                    &in_live_carplay_flag,
                    &carplay_hid,
                    hid_sock.as_ref(),
                    &ui_rec,
                );
            }
        }

        // 2. Drain zero-copy CODA960 DMABUF video IPC messages
        if let Some(ref mut ipc) = video_ipc {
            if ipc.accept_if_ready() {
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

        // 2b. Poll non-blocking CarPlay Continuity IPC (Modes, TBT HUD, Call Timer, OEM Icons, NightMode)
        continuity_events.clear();
        let poll_res = continuity_ipc.poll_events(&mut continuity_events, 16);
        if poll_res.accepted {
            subsys.on_continuity_client_accepted();
        }
        for cev in continuity_events.drain(..) {
            subsys.on_continuity_event(cev, now_ms, &mut engine, now_s);
        }
        if poll_res.unix_disconnected {
            subsys.on_continuity_client_disconnected(now_ms, &mut engine, now_s);
        }

        // 2c. Drain non-blocking UART5 RS-485 `jciTds` live FM RDS bytes
        while let Ok(rds_chunk) = uart5_rds_rx.try_recv() {
            subsys.on_rs485_rds_bytes(&rds_chunk, &mut engine);
        }

        // 3. Check CarPlay, optional Wireless Android Auto, & Backup Camera liveness
        let dmabuf_live = host.dmabuf_stream_live();
        let proj_hdr = proj_reader.as_ref().map(|r| r.header());
        let shm_carplay_live = proj_hdr
            .map(|h| h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0)
            .unwrap_or(false);
        let video_live = dmabuf_live || shm_carplay_live;
        // P1-2: Suppress raw DMABUF CarPlay attribution while AA owns VPU, is suspended for
        // Reverse, or is within the 500 ms VPU drain grace window (prevents phantom CarPlay hijack).
        let suppress_cp_video = aa_runtime
            .as_ref()
            .is_some_and(|rt| rt.coordinator().suppresses_carplay_video_attribution(now_ms));
        if subsys.on_video_stream_live(video_live && !suppress_cp_video, now_ms, &mut engine, now_s) {
            println!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY! (dmabuf={dmabuf_live})");
        }
        let carplay_live = subsys.modes.carplay_connected();
        if prewake.is_enabled() && carplay_live != last_prewake_carplay_live {
            last_prewake_carplay_live = carplay_live;
            let pw_cp = prewake.on_carplay_stream_ready(
                now_ms,
                carplay_live,
                &mut subsys,
                &mut engine,
                now_s,
            );
            apply_prewake_outcome(pw_cp, &vip_tx_queue, &persist_rt, &mut audio_player);
        }
        if let Some(ref mut aa_rt) = aa_runtime {
            let sync_step = aa_rt
                .coordinator_mut()
                .sync_connectivity(carplay_live, now_ms);
            apply_aa_hal_commands(
                now_ms,
                sync_step.hal_commands,
                &mut audio_player,
                &mut vehicle_hal,
            );
            let aa_conn = aa_rt.coordinator().is_android_auto_connected();
            if aa_conn
                && !last_aa_connected
                && !carplay_live
                && !rev_hw
                && let Ok(step) = aa_rt
                    .coordinator_mut()
                    .switch_to_projection(ProjectionKind::AndroidAuto, now_ms)
            {
                apply_aa_hal_commands(
                    now_ms,
                    step.hal_commands,
                    &mut audio_player,
                    &mut vehicle_hal,
                );
                engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                println!("GREENLIGHT_UI_AUTO_FOCUS_ANDROID_AUTO!");
            } else if carplay_live
                && aa_rt.coordinator().is_android_auto_active()
                && let Ok(step) = aa_rt
                    .coordinator_mut()
                    .switch_to_projection(ProjectionKind::CarPlay, now_ms)
            {
                apply_aa_hal_commands(
                    now_ms,
                    step.hal_commands,
                    &mut audio_player,
                    &mut vehicle_hal,
                );
            }
            last_aa_connected = aa_conn;
        }
        let mut aa_active = aa_runtime
            .as_ref()
            .is_some_and(|rt| rt.coordinator().is_android_auto_active());

        let cam_hdr = cam_reader.as_ref().map(|r| r.header());
        let cam_live = cam_hdr
            .map(|h| h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0)
            .unwrap_or(false);
        if cam_live != last_cam_live {
            last_cam_live = cam_live;
            engine.handle_input(KodoInput::CameraSignalChanged(cam_live), now_s);
        }

        if let Some((lib_gen, tracks)) = media::cached_usb_library_if_newer(last_usb_lib_gen) {
            last_usb_lib_gen = lib_gen;
            audio_player.load_tracks(tracks);
        }
        let (audio_playing, audio_progress) = audio_player.poll();
        let usb_rms = audio_player.live_rms();
        let usb_rms_bits = usb_rms.map(f32::to_bits);
        if usb_rms_bits != last_usb_rms_bits {
            last_usb_rms_bits = usb_rms_bits;
            engine.handle_input(KodoInput::ExternalAudioRms(usb_rms), now_s);
        }

        // 4. Advance 60 Hz pre-wake, subsystem & Bluetooth SSP pairing timers (zero blocking!)
        if prewake.is_enabled() {
            let pw_tick = prewake.tick(now_ms, &mut subsys, &mut engine, now_s);
            apply_prewake_outcome(pw_tick, &vip_tx_queue, &persist_rt, &mut audio_player);
        }
        pairing.tick(now_ms, &mut engine, now_s);
        let bl_state = subsys.tick(now_ms, &mut engine, now_s);
        let duck_db = subsys.audio.duck_attenuation_db();
        if duck_db != last_usb_duck_db {
            last_usb_duck_db = duck_db;
            audio_player.set_polite_duck_db(duck_db);
        }
        let eff_display_sleeping =
            subsys.is_display_sleeping_or_fading() || postdrive_darkened.load(Ordering::Acquire);
        display_sleeping.store(eff_display_sleeping, Ordering::Release);
        if bl_state.hardware_level != last_ui_brightness {
            last_ui_brightness = bl_state.hardware_level;
            ui_status.lock().unwrap().brightness = bl_state.hardware_level;
        }

        // 5. Synchronize CarPlay HID live gate BEFORE draining interactive events
        let mut in_live_carplay = !ui_dual_rev.is_effective_reverse()
            && engine.frame().screen == Screen::CarPlay
            && carplay_live
            && !aa_active;
        sync_carplay_hid_live(
            in_live_carplay && !eff_display_sleeping,
            &ui_dual_rev,
            &in_live_carplay_flag,
            &carplay_hid,
            hid_sock.as_ref(),
            &ui_rec,
        );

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

        // 7. Process interactive & vehicle events through DaemonSubsystems + KodoEngine + CarPlayHidState
        pending_events.clear();
        if let Ok(mut q) = ui_events.lock() {
            pending_events.extend(q.drain(..));
        }

        for ev in pending_events.drain(..) {
            aa_active = aa_runtime
                .as_ref()
                .is_some_and(|rt| rt.coordinator().is_android_auto_active());
            in_live_carplay = !ui_dual_rev.is_effective_reverse()
                && engine.frame().screen == Screen::CarPlay
                && carplay_live
                && !aa_active;
            let in_live_aa = !ui_dual_rev.is_effective_reverse()
                && engine.frame().screen == Screen::CarPlay
                && aa_active
                && !subsys.is_display_sleeping_or_fading();
            match ev {
                UiEvent::CanIllumination {
                    night_mode,
                    dimmer_level,
                } => {
                    if let Some(ref mut aa_rt) = aa_runtime {
                        aa_rt
                            .coordinator_mut()
                            .broadcast_vehicle_event(&VehicleEvent::IlluminationChanged {
                                night_mode,
                                dimmer_level,
                            });
                    }
                    subsys.on_illumination_changed(
                        night_mode,
                        dimmer_level,
                        now_ms,
                        &mut engine,
                        now_s,
                    );
                }
                UiEvent::SetNightOverride(mode) => {
                    subsys.set_night_override_pref(mode, now_ms, &mut engine, now_s);
                }
                UiEvent::SetAutoScreenOff(timeout) => {
                    subsys.set_auto_screen_off_pref(timeout, now_ms, &mut engine);
                }
                UiEvent::SetWakeForNav(on) => {
                    subsys.set_wake_for_nav_pref(on, now_ms, &mut engine);
                }
                UiEvent::SetCommanderMapping { home, favorites } => {
                    subsys.set_commander_mapping_pref(home, favorites, &mut engine);
                }
                UiEvent::SetTimezone(tz) => {
                    subsys.set_timezone_pref(&tz);
                    engine.set_setting_cycle_silent(
                        CAT_DISPLAY,
                        DISPLAY_ROW_TIMEZONE,
                        TimezoneChoice::from_iana(subsys.timezone()) as usize,
                    );
                    last_status_sec = u32::MAX;
                    println!("GREENLIGHT_TIMEZONE: {}", subsys.timezone());
                }
                UiEvent::SaveFmPreset {
                    slot,
                    freq_khz,
                    label,
                } => {
                    if subsys.save_tuner_preset(slot, TunerBand::Fm, freq_khz, label) {
                        println!("GREENLIGHT_FM_PRESET_SAVED: slot={slot} freq_khz={freq_khz}");
                    }
                }
                UiEvent::RemoveFmPreset { slot } => {
                    subsys.remove_tuner_preset(slot);
                    println!("GREENLIGHT_FM_PRESET_REMOVED: slot={slot}");
                }
                UiEvent::SyncPersistVaults => {
                    subsys.sync_vaults_now();
                }
                UiEvent::PairCarPlay {
                    controller_id,
                    ltpk_hex,
                    device_name,
                } => {
                    let epoch_s = std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map(|d| d.as_secs())
                        .unwrap_or(0);
                    let res = subsys.record_carplay_pairing(greenlight_persist::PairedController {
                        controller_id: controller_id.clone(),
                        ltpk_hex,
                        device_name,
                        bt_mac: None,
                        is_admin: true,
                        paired_epoch_s: epoch_s,
                        last_seen_epoch_s: epoch_s,
                    });
                    match res {
                        Ok(()) => println!("GREENLIGHT_PAIR_CARPLAY_OK: id={controller_id}"),
                        Err(e) => eprintln!("GREENLIGHT_PAIR_CARPLAY_ERR: {e}"),
                    }
                }
                UiEvent::UnpairCarPlay { controller_id } => match controller_id {
                    Some(id) => {
                        let removed = subsys.remove_carplay_pairing(&id);
                        println!("GREENLIGHT_UNPAIR_CARPLAY: id={id} removed={removed}");
                    }
                    None => {
                        subsys.clear_all_carplay_pairings();
                        println!("GREENLIGHT_UNPAIR_CARPLAY: cleared_all=true");
                    }
                },
                UiEvent::BluetoothBondCount(remaining) => {
                    subsys.on_bluetooth_bond_change(remaining);
                    println!("GREENLIGHT_BT_BONDS: remaining={remaining}");
                }
                UiEvent::SetBtPairing(active) => {
                    if active {
                        engine.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), now_s);
                        pairing.start_pairing(now_ms, &mut engine);
                    } else {
                        pairing.cancel_pairing(false, &mut engine);
                    }
                }
                UiEvent::SimulateSspConfirm {
                    passkey,
                    device_name,
                } => {
                    pairing.inject_ssp_request(
                        "00:00:00:00:00:00".to_string(),
                        device_name,
                        passkey,
                        now_ms,
                        &mut engine,
                        now_s,
                    );
                }
                UiEvent::SetCarPlayFault(reason) => {
                    pairing.set_fault(reason, &mut engine, now_s);
                }
                UiEvent::ClearPairings => {
                    pairing.clear_all_pairings(&mut engine, now_s);
                    subsys.clear_all_carplay_pairings();
                    subsys.on_bluetooth_bond_change(0);
                }
                UiEvent::MapZoom(z) => {
                    engine.handle_input(KodoInput::MapSetZoom(z), now_s);
                }
                UiEvent::MapOrientationNorthUp(north_up) => {
                    use greenlight_kodo::state::MapOrientation;
                    engine.handle_input(
                        KodoInput::MapSetOrientation(if north_up {
                            MapOrientation::NorthUp
                        } else {
                            MapOrientation::HeadingUp
                        }),
                        now_s,
                    );
                }
                UiEvent::MapRecenter => {
                    engine.handle_input(KodoInput::MapRecenter, now_s);
                }
                UiEvent::MapGps {
                    lat_deg,
                    lon_deg,
                    heading_deg,
                    speed_mps,
                } => {
                    if let Some(coord) = greenlight_maps::GeoCoord::new(lat_deg, lon_deg)
                        && let Ok(fix) = greenlight_maps::GpsFix::new(
                            coord,
                            speed_mps,
                            heading_deg,
                            5.0,
                            now_ms,
                        )
                        && let Some(upd) = map_rt.on_gps_fix(fix, &mut engine, now_s)
                    {
                        subsys.on_native_nav_guidance(&upd, now_ms);
                    }
                }
                UiEvent::MapGpsClear => {
                    map_rt.on_gps_lost(&mut engine, now_s);
                }
                UiEvent::MapLoadPack(path_str) => {
                    map_rt.request_load_pack_path(std::path::PathBuf::from(path_str));
                }
                UiEvent::MapDemo(cmd) => match cmd.as_str() {
                    "madison" => {
                        map_rt.request_bench_madison_fixture();
                    }
                    "route" => match map_rt.start_bench_madison_sample_route(&mut engine, now_s) {
                        Ok(upd) => subsys.on_native_nav_guidance(&upd, now_ms),
                        Err(e) => eprintln!("GREENLIGHT_MAPS_DEMO_ROUTE_ERR: {e}"),
                    },
                    "clear" | "off" => {
                        let hud_clear = map_rt.clear_pack_and_route(&mut engine, now_s);
                        subsys.on_native_nav_cancelled(hud_clear);
                    }
                    "rescan" => {
                        map_rt.request_rescan();
                    }
                    _ => {}
                },
                UiEvent::SetBrightness(val) => {
                    if let Ok(eff) = subsys.set_manual_brightness(val, now_ms) {
                        if eff != last_ui_brightness {
                            last_ui_brightness = eff;
                            ui_status.lock().unwrap().brightness = eff;
                        }
                        println!("GREENLIGHT_BRIGHTNESS: {eff}");
                    }
                }
                UiEvent::SetReverseOverride(on) => {
                    let next_rev = ui_dual_rev.set_override(on);
                    if next_rev != rev_hw {
                        rev_hw = next_rev;
                        last_rev_hw = rev_hw;
                        if rev_hw {
                            postdrive_darkened.store(false, Ordering::Release);
                        }
                        vehicle_hal.set_reverse_active(rev_hw);
                        if let Some(ref mut aa_rt) = aa_runtime {
                            let step = aa_rt.coordinator_mut().on_reverse_changed(rev_hw, now_ms);
                            apply_aa_hal_commands(
                                now_ms,
                                step.hal_commands,
                                &mut audio_player,
                                &mut vehicle_hal,
                            );
                        }
                        if rev_hw {
                            aa_touch_down = false;
                        }
                        map_rt.set_reverse_engaged(rev_hw);
                        if prewake.is_enabled() {
                            let pw_rev = prewake.on_reverse_changed(
                                now_ms,
                                rev_hw,
                                ReverseSource::Simulated,
                                &mut subsys,
                                &mut engine,
                                now_s,
                            );
                            apply_prewake_outcome(
                                pw_rev,
                                &vip_tx_queue,
                                &persist_rt,
                                &mut audio_player,
                            );
                        } else {
                            subsys.on_reverse_changed(rev_hw, now_ms, &mut engine, now_s);
                        }
                        let eff_bl = subsys.backlight_state().hardware_level;
                        if eff_bl != last_ui_brightness {
                            last_ui_brightness = eff_bl;
                            ui_status.lock().unwrap().brightness = eff_bl;
                        }
                    }
                    sync_carplay_hid_live(
                        engine.frame().screen == Screen::CarPlay
                            && carplay_live
                            && !subsys.is_display_sleeping_or_fading(),
                        &ui_dual_rev,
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
                    subsys.sync_local_screen_owner(engine.frame().screen, now_ms, &mut engine, now_s);
                    sync_carplay_hid_live(
                        false,
                        &ui_dual_rev,
                        &in_live_carplay_flag,
                        &carplay_hid,
                        hid_sock.as_ref(),
                        &ui_rec,
                    );
                }
                UiEvent::SetView(v) => {
                    apply_daemon_view_to_kodo(&mut engine, v, now_s);
                    subsys.sync_local_screen_owner(engine.frame().screen, now_ms, &mut engine, now_s);
                    let now_cp = !ui_dual_rev.is_effective_reverse()
                        && engine.frame().screen == Screen::CarPlay
                        && carplay_live;
                    sync_carplay_hid_live(
                        now_cp && !subsys.is_display_sleeping_or_fading(),
                        &ui_dual_rev,
                        &in_live_carplay_flag,
                        &carplay_hid,
                        hid_sock.as_ref(),
                        &ui_rec,
                    );
                    if now_cp {
                        if audio_player.is_playing() {
                            audio_player.yield_to_projection();
                        }
                        input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                    }
                }
                UiEvent::Volume(delta) => {
                    subsys.on_volume_delta(delta, now_ms, &mut engine, now_s);
                }
                UiEvent::Knob(delta) => {
                    // Issue #1: First Commander rotary blip wakes sleeping screen cleanly without moving focus!
                    if !rev_hw
                        && subsys.on_wake_trigger(WakeTrigger::Commander, now_ms)
                            == InputWakeDisposition::ConsumedForWake
                    {
                        display_sleeping.store(
                            subsys.is_display_sleeping_or_fading()
                                || postdrive_darkened.load(Ordering::Acquire),
                            Ordering::Release,
                        );
                        continue;
                    }
                    if in_live_carplay {
                        if let Ok(st) = carplay_hid.lock()
                            && let Some((report, count)) = st.handle_rotary(delta as i32)
                        {
                            for _ in 0..count {
                                emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                            }
                        }
                    } else if in_live_aa {
                        if let Some(ref mut aa_rt) = aa_runtime {
                            let _ = aa_rt.coordinator_mut().route_input(&InputEvent::Rotary {
                                id: RotaryId::Commander,
                                delta: delta as i32,
                            });
                        }
                    } else {
                        engine.handle_input(KodoInput::CommanderRotate(delta), now_s);
                    }
                }
                UiEvent::Key { key, pressed } => {
                    if in_live_carplay
                        && !subsys.is_display_sleeping_or_fading()
                        && CarPlayHidState::is_carplay_key(key)
                    {
                        let _ = subsys.on_wake_trigger(WakeTrigger::Commander, now_ms);
                        if let Ok(mut st) = carplay_hid.lock()
                            && let CarPlayKeyResult::Send(report) = st.handle_key(key, pressed, now)
                        {
                            emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                        }
                    } else if in_live_aa && key == CarKey::Home {
                        let _ = subsys.on_wake_trigger(WakeTrigger::Commander, now_ms);
                        if pressed {
                            aa_touch_down = false;
                            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                            if let Some(ref mut aa_rt) = aa_runtime {
                                let step = aa_rt.coordinator_mut().switch_to_native(now_ms);
                                apply_aa_hal_commands(
                                    now_ms,
                                    step.hal_commands,
                                    &mut audio_player,
                                    &mut vehicle_hal,
                                );
                            }
                        }
                    } else if in_live_aa {
                        let _ = subsys.on_wake_trigger(WakeTrigger::Commander, now_ms);
                        if let Some(ref mut aa_rt) = aa_runtime {
                            let _ = aa_rt
                                .coordinator_mut()
                                .route_input(&InputEvent::Button { key, pressed });
                        }
                    } else {
                        let _ = subsys.handle_button(key, pressed, now_ms, &mut engine, now_s);
                    }
                }
                UiEvent::Touch { down, x, y } => {
                    // Issue #1: First touch tap on dark screen wakes display & swallows whole gesture!
                    if subsys.on_touch_wake(down, now_ms) == InputWakeDisposition::ConsumedForWake {
                        display_sleeping.store(
                            subsys.is_display_sleeping_or_fading()
                                || postdrive_darkened.load(Ordering::Acquire),
                            Ordering::Release,
                        );
                        native_touch_down = false;
                        aa_touch_down = false;
                        continue;
                    }
                    if in_live_carplay {
                        native_touch_down = false;
                        aa_touch_down = false;
                        input::send_carplay_hid(
                            hid_sock.as_ref(),
                            &format!("T {} {} {}", i32::from(down), x, y),
                        );
                    } else if in_live_aa {
                        native_touch_down = false;
                        let phase = if down && !aa_touch_down {
                            Some(TouchPhase::Down)
                        } else if down {
                            Some(TouchPhase::Move)
                        } else if aa_touch_down {
                            Some(TouchPhase::Up)
                        } else {
                            None
                        };
                        aa_touch_down = down;
                        if let Some(phase) = phase
                            && let Some(ref mut aa_rt) = aa_runtime
                        {
                            let _ = aa_rt.coordinator_mut().route_input(&InputEvent::Touch {
                                slot: 0,
                                x,
                                y,
                                phase,
                            });
                        }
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
                UiEvent::PreWakeBench(cmd) => {
                    if prewake.is_enabled() && prewake.config().allow_bench_control {
                        let hal_ev = match cmd {
                            PreWakeBenchCommand::DoorUnlockWake => {
                                CarEvent::Power(PowerEvent::DoorUnlockWake)
                            }
                            PreWakeBenchCommand::BatteryVoltageMv(voltage_mv) => {
                                CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv })
                            }
                            PreWakeBenchCommand::AccChanged(on) => {
                                CarEvent::Power(PowerEvent::AccChanged { on })
                            }
                            PreWakeBenchCommand::IgnitionChanged(state) => {
                                CarEvent::Power(PowerEvent::IgnitionChanged { state })
                            }
                            PreWakeBenchCommand::ThermalShutdown => {
                                CarEvent::Power(PowerEvent::ShutdownRequested {
                                    reason: ShutdownReason::Thermal,
                                    deadline_ms: 500,
                                })
                            }
                        };
                        let pw_out = prewake.on_hal_event(
                            now_ms,
                            hal_ev,
                            &mut subsys,
                            &mut engine,
                            now_s,
                        );
                        apply_prewake_outcome(pw_out, &vip_tx_queue, &persist_rt, &mut audio_player);
                    }
                }
            }
        }

        // 8. Advance 60 Hz Kodo Obsidian spring physics & 3D poses
        engine.step(dt, now_s);

        // 9. Drain semantic KodoActions -> DaemonSubsystems + USB Audio + Open Car HAL
        let ts_ms = boot_t.elapsed().as_millis() as u64;
        drained_actions.clear();
        drained_actions.extend(engine.drain_actions());
        for action in drained_actions.drain(..) {
            subsys.on_kodo_action(action, now_ms, &mut engine, now_s);
            let mut oem_hal_rejected = false;
            match action {
                KodoAction::UsbSetPlaying(play) => {
                    if play && !prewake.is_audio_muted() {
                        audio_player.play_index(engine.frame().usb_idx);
                    } else if audio_player.is_playing() {
                        audio_player.pause();
                        println!("GREENLIGHT_AUDIO_PAUSE");
                    }
                }
                KodoAction::UsbSelectTrack(idx) if audio_player.is_playing() => {
                    audio_player.play_index(idx);
                }
                KodoAction::StartBtPairing => {
                    pairing.start_pairing(now_ms, &mut engine);
                }
                KodoAction::CancelBtPairing { expired } => {
                    pairing.cancel_pairing(expired, &mut engine);
                }
                KodoAction::ConnectPairedDevice(idx) => {
                    pairing.connect_device(idx, &mut engine);
                }
                KodoAction::RespondSspConfirm { accepted } => {
                    pairing.respond_ssp(accepted, now_ms, &mut engine);
                }
                KodoAction::RetryCarPlay => {
                    pairing.retry_carplay(&mut engine, now_s);
                }
                KodoAction::RequestRebootToStock => {
                    // P0-1 / P0-A FMVSS 111 Reverse interlock: check live DualSourceReverse directly!
                    if rev_hw || ui_dual_rev.is_effective_reverse() {
                        eprintln!("GREENLIGHT_REBOOT_STOCK_BLOCKED: FMVSS 111 Reverse active");
                        engine.set_status_notice(Some("Cannot Reboot While in Reverse"));
                    } else {
                        pairing.request_reboot_to_stock();
                    }
                }
                KodoAction::RequestClearPairings => {
                    pairing.clear_all_pairings(&mut engine, now_s);
                    // Issue #27: Keep in-process PersistRuntime CarPlay registry & BlueZ vault in lockstep!
                    subsys.clear_all_carplay_pairings();
                    subsys.on_bluetooth_bond_change(0);
                }
                KodoAction::SetAudioEq { .. }
                | KodoAction::SetVehicleSetting { .. }
                | KodoAction::SetHudBrightness { .. } => {
                    if let Some(resp) = vehicle_hal.apply_kodo_action(action) {
                        if resp.status.is_ok() {
                            last_vhal_rev = vehicle_hal.state_revision();
                        } else {
                            oem_hal_rejected = true;
                            eprintln!(
                                "GREENLIGHT_KODO_VHAL_REJECT: status={} detail={}",
                                resp.status.as_code(),
                                resp.detail
                            );
                            // Rule 05 honesty: immediately snap UI back to authoritative HAL value!
                            engine.handle_input(
                                KodoInput::VehicleCapabilitiesUpdated(
                                    vehicle_hal.kodo_vehicle_state(),
                                ),
                                now_s,
                            );
                            last_vhal_rev = vehicle_hal.state_revision();
                        }
                    }
                }
                KodoAction::SettingChanged {
                    cat_idx: CAT_DISPLAY,
                    row_idx: DISPLAY_ROW_TIMEZONE,
                    ..
                } => {
                    // P2-3: Force immediate top-bar clock refresh on next tick after timezone change!
                    last_status_sec = u32::MAX;
                }
                _ => {}
            }
            if !oem_hal_rejected {
                for cmd in kodo_action_to_hal_commands(action) {
                    // NightTrim brightness is already applied through DayNightBacklightController above
                    if matches!(cmd, CarCommand::Display(DisplayCommand::SetBrightness { .. })) {
                        emit_hal_command(ts_ms, subsys.current_hal_brightness_cmd());
                    } else {
                        emit_hal_command(ts_ms, cmd);
                    }
                }
            }
        }

        // 9b. Flush directives, outbound Continuity IPC commands, HAL commands (`car.hud`), & VIP TX
        while let Some(dir) = subsys.pop_directive() {
            match dir {
                DaemonDirective::CarPlayHidHome { pressed } => {
                    if let Ok(mut st) = carplay_hid.lock()
                        && let Some(report) = st.set_home(pressed)
                    {
                        emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                    }
                }
                DaemonDirective::CarPlayHidBack { pressed } => {
                    if let Ok(mut st) = carplay_hid.lock()
                        && let Some(report) = st.set_back(pressed)
                    {
                        emit_carplay_hid_report(hid_sock.as_ref(), &ui_rec, report);
                    }
                }
                DaemonDirective::SendLegacyKeyframe => {
                    input::send_carplay_hid(hid_sock.as_ref(), "M keyframe");
                }
                DaemonDirective::StopNativeUsbAudio => {
                    audio_player.yield_to_projection();
                }
                DaemonDirective::PauseNativeUsbAudio => {
                    audio_player.on_transient_focus_lost();
                }
                DaemonDirective::ResumeNativeUsbAudio => {
                    audio_player.on_transient_focus_regained();
                }
                DaemonDirective::ForwardToKodo(hk) => {
                    engine.handle_input(KodoInput::KeyPress(hk), now_s);
                }
                DaemonDirective::CarPlaySessionUpdated {
                    connected,
                    device_name,
                } => {
                    pairing.on_carplay_session_state(
                        connected,
                        device_name.as_deref(),
                        now_ms,
                        &mut engine,
                        now_s,
                    );
                }
            }
        }
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            if continuity_ipc.send_command(ts_ms, cmd) {
                subsys.on_continuity_client_disconnected(now_ms, &mut engine, now_s);
            }
        }
        if !vhal_late_hydrated
            && persist_rt.storage_mode().is_persistent()
            && (!vhal_late_eq_hydrated || !rev_hw)
        {
            vhal_late_hydrated = vehicle_hal.hydrate_from_settings(&persist_rt.settings_snapshot());
            vhal_late_eq_hydrated = true;
        }
        vehicle_hal.sync_tbt_owner_from_modes(subsys.modes.turn_by_turn_owner());
        if let Some(ref mut vhal_srv) = vehicle_hal_ipc {
            vhal_srv.poll_and_serve(4, |req| vehicle_hal.handle_request(req));
        }
        let vhal_rev_now = vehicle_hal.state_revision();
        if vhal_rev_now != last_vhal_rev {
            last_vhal_rev = vhal_rev_now;
            engine.handle_input(
                KodoInput::VehicleCapabilitiesUpdated(vehicle_hal.kodo_vehicle_state()),
                now_s,
            );
        }

        while let Some(cmd) = subsys.pop_hal_cmd() {
            if let CarCommand::Hud(ref hud_cmd) = cmd {
                let _ = vehicle_hal.apply_hud_command(HudGuidanceSource::CarPlay, hud_cmd.clone());
            }
            emit_hal_command(ts_ms, cmd);
        }
        for cmd in audio_player.drain_hal_commands() {
            emit_hal_command(ts_ms, cmd);
        }
        if let Some(ref mut aa_rt) = aa_runtime {
            let screen_post = engine.frame().screen;
            if screen_post != Screen::CarPlay && aa_rt.coordinator().is_android_auto_active() {
                aa_touch_down = false;
                let step = aa_rt.coordinator_mut().switch_to_native(now_ms);
                apply_aa_hal_commands(
                    ts_ms,
                    step.hal_commands,
                    &mut audio_player,
                    &mut vehicle_hal,
                );
            } else if screen_post == Screen::CarPlay
                && !rev_hw
                && !carplay_live
                && aa_rt.coordinator().is_android_auto_connected()
                && !aa_rt.coordinator().is_android_auto_active()
                && let Ok(step) = aa_rt
                    .coordinator_mut()
                    .switch_to_projection(ProjectionKind::AndroidAuto, now_ms)
            {
                apply_aa_hal_commands(
                    ts_ms,
                    step.hal_commands,
                    &mut audio_player,
                    &mut vehicle_hal,
                );
            }
            let (aa_hal_cmds, _) = aa_rt.coordinator().poll_background_events();
            apply_aa_hal_commands(ts_ms, aa_hal_cmds, &mut audio_player, &mut vehicle_hal);
        }
        let aa_active_now = aa_runtime
            .as_ref()
            .is_some_and(|rt| rt.coordinator().is_android_auto_active());
        if let Ok(mut txq) = vip_tx_queue.lock() {
            while let Some(msg) = subsys.pop_vip_tx() {
                if txq.len() < 32 {
                    txq.push_back(msg);
                }
            }
            while let Some(msg) = vehicle_hal.pop_vip_tx() {
                if txq.len() < 32 {
                    txq.push_back(msg);
                }
            }
        }

        // 10. Sync live CarPlay flag, camera demand, 1 Hz clock telemetry, and UiState recording
        let screen_now = engine.frame().screen;
        let cam_visible = ui_dual_rev.is_effective_reverse() || screen_now == Screen::Reverse;
        if let Some(r) = cam_reader.as_ref() {
            r.set_demand(cam_visible);
        }
        if let Some(r) = proj_reader.as_ref() {
            r.set_direct_fb(false);
        }
        let now_live_cp = !ui_dual_rev.is_effective_reverse()
            && screen_now == Screen::CarPlay
            && carplay_live
            && !aa_active_now;
        let eff_display_sleeping_end =
            subsys.is_display_sleeping_or_fading() || postdrive_darkened.load(Ordering::Acquire);
        display_sleeping.store(eff_display_sleeping_end, Ordering::Release);
        sync_carplay_hid_live(
            now_live_cp && !eff_display_sleeping_end,
            &ui_dual_rev,
            &in_live_carplay_flag,
            &carplay_hid,
            hid_sock.as_ref(),
            &ui_rec,
        );

        if elapsed != last_status_sec {
            last_status_sec = elapsed;
            // P2-3 + #27: 64-bit SystemTime (Y2038-safe) + persisted timezone string
            let unix_secs = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0);
            let mut clk = format_local_clock_and_date(unix_secs, subsys.timezone_choice());
            if clk.valid
                && let Some((h, m)) = local_hm_for_timezone(unix_secs, subsys.timezone())
            {
                clk.hour_24 = h;
                clk.minute = m;
            }
            engine.handle_input(
                KodoInput::ClockSync {
                    hour_24: clk.hour_24,
                    minute: clk.minute,
                    date_label: clk.date_label,
                    clock_valid: clk.valid,
                    outside_temp_f: None,
                },
                now_s,
            );
            let vip_acks = ui_telem.rx_acks.load(Ordering::Relaxed);
            let wdi_kicks = ui_telem.wdi_kicks.load(Ordering::Relaxed);
            if !health_gate.is_published() {
                match health_gate.evaluate_and_publish(vip_acks, wdi_kicks) {
                    Ok(true) => println!(
                        "GREENLIGHT_DAEMON_HEALTHY: mode={} vip_acks={vip_acks} wdi_kicks={wdi_kicks}",
                        health_gate.mode()
                    ),
                    Ok(false) => {}
                    Err(e) => eprintln!("GREENLIGHT_DAEMON_HEALTHY_ERR: {e}"),
                }
            }
            // Sync cached non-blocking USB audio drive state & tracks into Kodo ONLY when changed (#29)
            if let Some((usb_state, usb_tracks)) = media::cached_usb_kodo_snapshot(&mut last_usb_gen) {
                engine.set_usb_tracks(usb_state, &usb_tracks);
            }
            let (mfi_ok, vip_online) = {
                let mut g = ui_status.lock().unwrap();
                let rx_valid = ui_telem.rx_valid.load(Ordering::Relaxed);
                g.vip_uptime_s = elapsed;
                g.vip_acks = vip_acks;
                g.wdi_kicks = wdi_kicks;
                g.carplay_connected = carplay_live;
                g.camera_streaming = cam_live;
                g.audio_playing = audio_playing;
                g.audio_progress = audio_progress;
                g.radio_mode = engine.frame().audio_source == AudioSource::Fm;
                g.fm_freq_khz = (engine.frame().tuned_freq * 1000.0).round() as u32;
                g.clock_hour = clk.hour_24 as u32;
                g.clock_min = clk.minute as u32;
                (g.mfi_ok, rx_valid > 0)
            };
            // P1-1 + #27: Reflect authoritative PersistRuntime storage mode (never fooled by empty tmpfs)
            let storage_str = if persist_rt.storage_mode().is_persistent() {
                "GL_DATA · Persistent"
            } else {
                "Temporary · RAM Only"
            };
            let vip_str = if vip_online {
                "Online · 0x00e0"
            } else {
                "Offline"
            };
            let cp_status_str = if carplay_live {
                "Connected · 60 FPS"
            } else if pairing.fault_reason().is_some() {
                "Wi-Fi / MFi Fault"
            } else if mfi_ok {
                "Standby · MFi Ready"
            } else {
                "Standby"
            };
            engine.set_system_telemetry(
                storage_str,
                concat!("v", env!("CARGO_PKG_VERSION"), " · i.MX6Q"),
                vip_str,
                cp_status_str,
            );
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

        // 11b. Poll non-blocking offline maps loader & sync #2 CarPlay turnByTurn mutual exclusion (#24)
        map_rt.poll_loader(&mut engine, now_s);
        map_rt.sync_carplay_tbt_owner(subsys.is_carplay_tbt_active(), &mut engine, now_s);
        let map_frame = map_rt.prepare_viewport_frame(&engine);

        // 12. Render Kodo Obsidian v1.3 on Vivante GC2000 & VSYNC-swap (`drmModePageFlip`)
        let flip_t0 = Instant::now();
        match host.render_and_swap(&engine, rev_hw, video_ipc.as_ref(), map_frame) {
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

    #[test]
    fn sync_carplay_hid_live_never_reenables_carplay_while_reverse_is_active() {
        let dual_rev = DualSourceReverse::new();
        let live_flag = AtomicBool::new(false);
        let hid_state = Mutex::new(CarPlayHidState::default());
        let rec = FlightEmitter::new("test");

        // CarPlay live while not in Reverse
        sync_carplay_hid_live(true, &dual_rev, &live_flag, &hid_state, None, &rec);
        assert!(live_flag.load(Ordering::Acquire));
        assert!(hid_state.lock().unwrap().live);

        // Hold CommanderPush inside CarPlay
        assert!(matches!(
            hid_state
                .lock()
                .unwrap()
                .handle_key(CarKey::CommanderPush, true, Instant::now()),
            CarPlayKeyResult::Send(CarPlayHidReport { sel: true, .. })
        ));

        // Mid-frame GPIO43/VIP Reverse asserts -> stale UI thread passing `now_live = true`
        // MUST still lock out both `live_flag` and `hid_state` atomically under the mutex (P1-1)!
        assert!(dual_rev.update_vip(true));
        sync_carplay_hid_live(true, &dual_rev, &live_flag, &hid_state, None, &rec);
        assert!(!live_flag.load(Ordering::Acquire));
        assert!(!hid_state.lock().unwrap().live);
        assert!(!hid_state.lock().unwrap().any_held());

        // Clearing Reverse allows CarPlay to re-enable cleanly on the next sync
        assert!(!dual_rev.update_vip(false));
        sync_carplay_hid_live(true, &dual_rev, &live_flag, &hid_state, None, &rec);
        assert!(live_flag.load(Ordering::Acquire));
        assert!(hid_state.lock().unwrap().live);
    }
}
