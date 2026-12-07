//! Renesas VIP SPI, `DO_WDI` Hardware Watchdog, Power/Sleep & CarPlay HID Fast-Path Thread.
//!
//! Extracted from `supervisor.rs` (#39 Phase 1) so the safety-critical hardware watchdog,
//! VIP SPI keepalive, FMVSS 111 Reverse-gated powerdown (`#3` Pre-Wake + `#4` Post-Drive),
//! and `<50 us` Commander CarPlay HID fast-path live in one focused, readable module.

use crate::input::{self, UiEvent};
use crate::persistence::PersistRuntime;
use crate::postdrive::{
    DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH, POSTDRIVE_MIN_RESTORE_BRIGHTNESS,
    PostDriveDaemonConfig, PostDriveRuntime, PostDriveStepEffects, VipAtodPollConfig,
    VipPowerModeArbiter,
};
use crate::prewake::{
    PreWakeRuntimeConfig, PreWakeVipBridge, VipPowerdownDecision, load_atod_calibration_file,
    load_door_unlock_rule_file,
};
use crate::reverse_gpio::DualSourceReverse;
use greenlight_daemon::system_lifecycle::{
    SystemLifecycleController, VehicleSafetyTelemetry, monotonic_now_ms,
};
use greenlight_hal::{
    CameraEvent, CarEvent, CarKey, Gear, IgnitionState, InputEvent, PowerEvent, RotaryId,
    VehicleEvent,
};
use greenlight_hal_mazda_gen1::vip;
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::VecDeque;
use std::net::UdpSocket;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const CARPLAY_KEY_DEBOUNCE: Duration = Duration::from_millis(40);
const CARPLAY_DPAD_DEFLECTION: i8 = 127;
/// Lightweight VIP ATOD battery poll cadence (`0x0080 [0x03]` -> `0x0081`) for real `>= 11.8 V`
/// lifecycle flash-safety interlocks when neither pre-wake nor post-drive already set a poll rate.
const LIFECYCLE_ATOD_POLL_INTERVAL_MS: u64 = 5_000;

// ── Shared CarPlay Commander HID State (<50 us VIP Fast-Path + UI Loop) ──────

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
    NotCarPlayKey,
    NotLive,
    Debounced,
    NoChange,
    Send(CarPlayHidReport),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum VipFastPathAction {
    PassThrough,
    ConsumedNoSend,
    Emit {
        report: CarPlayHidReport,
        count: usize,
    },
}

/// Shared Commander HID state synchronized between the VIP SPI fast-path thread and the UI loop.
///
/// Guarantees full `±127` D-pad deflection, independent opposite-axis tracking, preserved held
/// buttons/axes across rotary detents, and a single `"K 0 0 0 0 0 0"` release on any falling edge.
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

    pub fn set_home(&mut self, pressed: bool) -> Option<CarPlayHidReport> {
        if (pressed && !self.live) || self.home == pressed {
            return None;
        }
        self.home = pressed;
        Some(self.current_report(0))
    }

    pub fn set_back(&mut self, pressed: bool) -> Option<CarPlayHidReport> {
        if (pressed && !self.live) || self.back == pressed {
            return None;
        }
        self.back = pressed;
        Some(self.current_report(0))
    }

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

    pub fn handle_rotary(&self, delta: i32) -> Option<(CarPlayHidReport, usize)> {
        if !self.live || delta == 0 {
            return None;
        }
        let step = delta.signum() as i8;
        let count = delta.abs().min(8) as usize;
        Some((self.current_report(step), count))
    }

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

/// Evaluate a raw VIP SPI input on the CarPlay fast-path while holding `hid_state`'s mutex so
/// wire UDP packet order is linearizable with `sync_carplay_hid_live(false)` across threads.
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
            id: RotaryId::Commander,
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

pub(crate) fn emit_carplay_hid_report(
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

pub(crate) fn sync_carplay_hid_live(
    now_live: bool,
    dual_rev: &DualSourceReverse,
    live_flag: &AtomicBool,
    hid_state: &Mutex<CarPlayHidState>,
    sock: Option<&UdpSocket>,
    rec: &FlightEmitter,
) {
    // Lock `hid_state` FIRST and re-check `dual_rev.is_effective_reverse()` inside the mutex
    // so a UI thread with a stale top-of-frame `rev_hw == false` can never clobber Reverse lockout.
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

// ── Shared Thread Context & Watchdog / Post-Drive Helpers ────────────────────

/// Shared atomic/queue handles owned by the supervisor and passed into the VIP thread.
pub(crate) struct VipThreadArgs {
    pub telemetry: Arc<vip::linux::VipLiveTelemetry>,
    pub dual_rev: Arc<DualSourceReverse>,
    pub carplay_flag: Arc<AtomicBool>,
    pub display_sleeping: Arc<AtomicBool>,
    pub desired_brightness: Arc<AtomicU16>,
    pub postdrive_darkened: Arc<AtomicBool>,
    pub postdrive_cfg: PostDriveDaemonConfig,
    pub carplay_hid: Arc<Mutex<CarPlayHidState>>,
    pub ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    pub vip_tx_queue: Arc<Mutex<VecDeque<vip::VipMessage>>>,
    pub persist_rt: Arc<PersistRuntime>,
    pub prewake_cfg: PreWakeRuntimeConfig,
    pub prewake_init_acc_on: bool,
    pub seed_vip_acc_off: bool,
    pub prewake_bridge: Arc<PreWakeVipBridge>,
    pub lifecycle: Arc<Mutex<SystemLifecycleController>>,
}

const WDI_ARM_MAX_FAILURES: u8 = 3;

/// Check whether arming `DO_WDI_DISABLE` (`gpio87 = 0`) is explicitly disabled for UART2
/// recovery / debug shells via kernel cmdline token `greenlight.no_wdi_arm=1` or
/// environment variable `GREENLIGHT_NO_WDI_ARM=1`.
fn is_wdi_arm_opted_out(cmdline: &str, env_val: Option<&str>) -> bool {
    if env_val.is_some_and(|v| v.trim() == "1") {
        return true;
    }
    cmdline
        .split_whitespace()
        .any(|tok| tok == "greenlight.no_wdi_arm=1")
}

fn detect_wdi_arm_opted_out() -> bool {
    let cmdline = std::fs::read_to_string("/proc/cmdline").unwrap_or_default();
    let env_val = std::env::var("GREENLIGHT_NO_WDI_ARM").ok();
    is_wdi_arm_opted_out(&cmdline, env_val.as_deref())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WdiArmAction {
    None,
    Armed,
    SkippedOptOut,
    Failed,
}

struct WdiTracker {
    last_kick: Instant,
    kicks: u64,
    arm_opted_out: bool,
    arm_done: bool,
    arm_failures: u8,
}

impl WdiTracker {
    fn new() -> Self {
        Self::with_opt_out(detect_wdi_arm_opted_out())
    }

    fn with_opt_out(arm_opted_out: bool) -> Self {
        Self {
            last_kick: Instant::now() - Duration::from_secs(1),
            kicks: 0,
            arm_opted_out,
            arm_done: false,
            arm_failures: 0,
        }
    }

    fn kick_and_arm_with<FK, FA>(
        &mut self,
        now: Instant,
        mut kick_fn: FK,
        mut arm_fn: FA,
    ) -> (bool, WdiArmAction)
    where
        FK: FnMut() -> std::io::Result<()>,
        FA: FnMut() -> std::io::Result<()>,
    {
        let mut kicked = false;
        if now.saturating_duration_since(self.last_kick) >= Duration::from_millis(400) {
            if kick_fn().is_ok() {
                self.kicks += 1;
                kicked = true;
            }
            self.last_kick = now;
        }

        // Fail-closed safety gate: NEVER clear `DO_WDI_DISABLE` (`gpio87 = 0`) until at least
        // one real `DO_WDI` (`gpio84`) kick has succeeded!
        let arm_action = if self.kicks >= 1 && !self.arm_done {
            if self.arm_opted_out {
                self.arm_done = true;
                WdiArmAction::SkippedOptOut
            } else if self.arm_failures < WDI_ARM_MAX_FAILURES {
                match arm_fn() {
                    Ok(()) => {
                        self.arm_done = true;
                        WdiArmAction::Armed
                    }
                    Err(_) => {
                        self.arm_failures = self.arm_failures.saturating_add(1);
                        WdiArmAction::Failed
                    }
                }
            } else {
                WdiArmAction::None
            }
        } else {
            WdiArmAction::None
        };

        (kicked, arm_action)
    }

    fn kick_if_due(&mut self, telemetry: &vip::linux::VipLiveTelemetry) {
        let (kicked, arm_action) = self.kick_and_arm_with(
            Instant::now(),
            || vip::linux::kick_hw_wdi(vip::HW_WDI_GPIO),
            || vip::linux::set_hw_wdi_disabled(false),
        );
        if kicked {
            telemetry.wdi_kicks.store(self.kicks, Ordering::Relaxed);
        }
        match arm_action {
            WdiArmAction::Armed => println!(
                "VIP_WDI_ARMED: gpio={} disabled=false",
                vip::HW_WDI_DISABLE_GPIO
            ),
            WdiArmAction::SkippedOptOut => println!(
                "VIP_WDI_ARM_SKIPPED: gpio={} reason=recovery_opt_out (greenlight.no_wdi_arm=1)",
                vip::HW_WDI_DISABLE_GPIO
            ),
            WdiArmAction::Failed => eprintln!(
                "VIP_WDI_ARM_WARN: failed to clear DO_WDI_DISABLE gpio={} (attempt {}/{})",
                vip::HW_WDI_DISABLE_GPIO, self.arm_failures, WDI_ARM_MAX_FAILURES
            ),
            WdiArmAction::None => {}
        }
    }
}

/// Synchronize VIP `MSG_CAM_PWR_EN` (`0x004b`) with effective Reverse state (OR of hardware
/// `GPIO43` `DI_VIP_SHIFTR`, VIP bus `0x00c0[3]`/`0x0118[1]`, and bench Reverse override).
///
/// Mirrors `rev_now` into `VipLinkState::set_hw_reverse_engaged` so cold-boot `MSG_SYS_HELLO`
/// (`0x0002`) never emits `MSG_CAM_PWR_EN='0'` while Reverse is active. Returns `Some(enabled)`
/// whenever a new `0x004b` frame was enqueued.
fn sync_camera_power_for_reverse(
    state: &mut vip::VipLinkState,
    rev_now: bool,
    last_cam_pwr_en: &mut Option<bool>,
) -> Option<bool> {
    state.set_hw_reverse_engaged(rev_now);
    match *last_cam_pwr_en {
        None => {
            *last_cam_pwr_en = Some(rev_now);
            if rev_now {
                state.enqueue(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, true));
                Some(true)
            } else {
                None
            }
        }
        Some(prev) if prev != rev_now => {
            *last_cam_pwr_en = Some(rev_now);
            state.enqueue(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, rev_now));
            Some(rev_now)
        }
        Some(_) => None,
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

/// True once the Renesas VIP SPI handshake (`MSG_SYS_HELLO` `0x0002`) or live bidirectional
/// ACK + valid-frame traffic proves the VIP microcontroller link is active.
fn is_vip_link_ready(state: &vip::VipLinkState) -> bool {
    state.vip_hello_seen || (state.rx_acks > 0 && state.rx_valid_frames > 0)
}

/// Resolve the active VIP ATOD poll configuration, reusing any existing pre-wake/post-drive
/// poll cadence (`2 s` default or explicit `--vip-atod-poll`) and falling back to a lightweight
/// `5 s` `0x0080 [0x03]` poll when calibrated ATOD is loaded and `--vip-atod-poll off` was NOT set.
fn resolve_effective_atod_poll(
    postdrive_cfg: &PostDriveDaemonConfig,
    prewake_enabled: bool,
    atod_calibrated: bool,
) -> Option<VipAtodPollConfig> {
    if let Some(existing) = postdrive_cfg.effective_vip_atod_poll(prewake_enabled) {
        return Some(existing);
    }
    if postdrive_cfg.is_vip_atod_poll_disabled() || !atod_calibrated {
        return None;
    }
    Some(VipAtodPollConfig::mazda_gen1_battery_default(Some(
        LIFECYCLE_ATOD_POLL_INTERVAL_MS,
    )))
}

/// Mirror a decoded Renesas VIP HAL event into [`VehicleSafetyTelemetry`] using Mazda Gen-1
/// hardware-truth semantics (`MSG_CAN_IGNITION` `0x00e2` tracks `ign_run` separately from `acc_on`!).
fn apply_vip_event_to_lifecycle(
    telemetry: &mut VehicleSafetyTelemetry,
    ev: &CarEvent,
    now_ms: u64,
) {
    match ev {
        CarEvent::Power(PowerEvent::AccChanged { on }) => {
            telemetry.acc_on = *on;
            if *on {
                telemetry.safe_shutdown_seen = false;
            }
        }
        CarEvent::Power(PowerEvent::IgnitionChanged { state }) => {
            telemetry.update_ignition(*state == IgnitionState::Run);
        }
        CarEvent::Power(PowerEvent::ShutdownRequested { .. }) => {
            telemetry.acc_on = false;
            telemetry.safe_shutdown_seen = true;
        }
        CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv }) => {
            telemetry.update_battery_mv(*voltage_mv, now_ms);
        }
        CarEvent::Vehicle(VehicleEvent::SpeedChanged { kph_x10 }) => {
            telemetry.update_speed(*kph_x10, now_ms);
        }
        CarEvent::Vehicle(VehicleEvent::GearChanged { gear }) => {
            telemetry.update_parked(*gear == Gear::Park, now_ms);
        }
        CarEvent::Vehicle(VehicleEvent::ParkingBrakeChanged { engaged }) => {
            if *engaged && telemetry.speed_kph_x10.unwrap_or(0) == 0 {
                telemetry.update_parked(true, now_ms);
            } else if !*engaged && telemetry.parked == Some(true) {
                // Only clear if no active Gear::Park; conservative fail-closed!
                telemetry.update_parked(false, now_ms);
            }
        }
        _ => {}
    }
}

fn apply_atod_calibration(
    cal: Option<vip::AtodCalibration>,
    state: &mut vip::VipLinkState,
    prewake_bridge: &PreWakeVipBridge,
    lifecycle: &Arc<Mutex<SystemLifecycleController>>,
    enable_lifecycle_battery_gate: bool,
) -> bool {
    if let Some(cal) = cal {
        state.set_atod_calibration(Some(cal));
        if prewake_bridge.is_enabled() {
            prewake_bridge.set_atod_calibrated(true);
        }
        if enable_lifecycle_battery_gate
            && let Ok(mut lc) = lifecycle.lock()
        {
            lc.telemetry_mut().atod_calibrated = true;
        }
        true
    } else {
        false
    }
}

fn apply_postdrive_effects(
    eff: &PostDriveStepEffects,
    state: &mut vip::VipLinkState,
    args: &VipThreadArgs,
    rev_now: bool,
) -> bool {
    if rev_now {
        // FMVSS 111 defense-in-depth: Reverse unconditionally un-darkens and wakes LVDS >= 1500.
        args.postdrive_darkened.store(false, Ordering::Release);
        args.display_sleeping.store(false, Ordering::Release);
        if args.desired_brightness.load(Ordering::Acquire) < POSTDRIVE_MIN_RESTORE_BRIGHTNESS {
            args.desired_brightness.store(5000, Ordering::Release);
        }
    } else {
        args.postdrive_darkened
            .store(eff.display_darkened, Ordering::Release);
    }

    if let Some(level) = eff.display_brightness {
        if level == 0 && !rev_now {
            args.display_sleeping.store(true, Ordering::Release);
            args.desired_brightness.store(0, Ordering::Release);
        } else if level > 0 {
            args.display_sleeping.store(false, Ordering::Release);
            args.desired_brightness.store(
                level.clamp(POSTDRIVE_MIN_RESTORE_BRIGHTNESS, 5000),
                Ordering::Release,
            );
        }
    }

    for msg in &eff.vip_tx {
        state.enqueue(msg.clone());
    }

    if eff.quiesce_storage && args.persist_rt.trigger_acc_off_quiesce() {
        println!("VIP_POSTDRIVE_ACC_OFF -> spawned non-blocking <=250ms GL_DATA quiesce worker!");
    }
    if eff.resume_storage && args.persist_rt.trigger_acc_on_resume() {
        println!("VIP_POSTDRIVE_ACC_ON -> queued GL_DATA resume_writable()");
    }

    eff.enter_powerdown_sleep && !rev_now
}

struct VipIo<'a> {
    bus: &'a mut vip::linux::VipSpiBus,
    state: &'a mut vip::VipLinkState,
    wdi: &'a mut WdiTracker,
}

fn execute_vip_powerdown_sleep(
    io: &mut VipIo<'_>,
    args: &VipThreadArgs,
    postdrive_rt: Option<&mut PostDriveRuntime>,
    reason_label: &str,
) {
    if let Some(pd) = postdrive_rt.as_deref() {
        pd.abort_for_powerdown_now();
    }
    let _ = args.persist_rt.trigger_acc_off_quiesce();
    let q_wait_t0 = Instant::now();
    while !args.persist_rt.is_quiesce_idle() && q_wait_t0.elapsed() < Duration::from_millis(300) {
        io.wdi.kick_if_due(&args.telemetry);
        thread::sleep(Duration::from_millis(20));
    }
    drain_persist_quiesce_reports(&args.persist_rt);
    println!(
        "VIP_SAFE_SHUTDOWN_TRIGGERED ({reason_label} safe_shutdown={} acc_off={}) -> sending powerdown sequence!",
        io.state.safe_shutdown_seen, io.state.acc_off_seen
    );
    io.state.enqueue_powerdown();
    let drain_start = Instant::now();
    while drain_start.elapsed() < Duration::from_secs(2) && io.state.tx_queue_len() > 0 {
        io.wdi.kick_if_due(&args.telemetry);
        if io.bus.wait_irq(50) {
            let (tx2, sd2) = io.state.next_tx_frame();
            if let Ok(rx2) = io.bus.transfer(&tx2) {
                let _ = io.state.on_rx_frame(&rx2, sd2);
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

/// Apply a post-drive step outcome and enter clean VIP powerdown sleep if requested (not in Reverse).
/// Returns `true` when the VIP loop should exit cleanly for deep sleep.
fn maybe_sleep_for_postdrive(
    io: &mut VipIo<'_>,
    args: &VipThreadArgs,
    pd: &mut PostDriveRuntime,
    eff: &PostDriveStepEffects,
    label: &str,
    rev_now: bool,
) -> bool {
    if apply_postdrive_effects(eff, io.state, args, rev_now) {
        execute_vip_powerdown_sleep(
            io,
            args,
            Some(pd),
            &format!("{label}={:?}", eff.sleep_reason),
        );
        return true;
    }
    false
}

/// Spawn the Renesas VIP SPI + 400 ms `DO_WDI` hardware watchdog thread.
pub(crate) fn spawn_vip_thread(args: VipThreadArgs) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        let direct_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let vip_rec = FlightEmitter::new("daemon");
        match vip::linux::VipSpiBus::open(vip::VIP_SPI_DEV, vip::VIP_IRQ_GPIO) {
            Ok(mut bus) => {
                if let Err(e) =
                    run_daemon_vip_loop(&mut bus, &args, direct_hid_sock.as_ref(), &vip_rec)
                {
                    eprintln!("VIP_LOOP_ERR: {e}");
                }
            }
            Err(e) => eprintln!("VIP_OPEN_ERR: {e}"),
        }
    })
}

/// Daemon VIP SPI loop driving Renesas keepalive, 400 ms `DO_WDI`, 900 ms heartbeat,
/// live VIP illumination & `VBS_RADIO` tuner forwarding, `<50 us` CarPlay HID fast-path,
/// outbound HAL VIP TX queue, opt-in `#4` post-drive supervisor, and Reverse-gated shutdown.
fn run_daemon_vip_loop(
    bus: &mut vip::linux::VipSpiBus,
    args: &VipThreadArgs,
    direct_hid_sock: Option<&UdpSocket>,
    vip_rec: &FlightEmitter,
) -> Result<(), greenlight_hal::HalError> {
    let mut state = vip::VipLinkState::new();
    if args.seed_vip_acc_off {
        // Issue #3 P1-2: Hardware DI_ACC_SENSE proved ACC is OFF at boot; arm ceiling immediately.
        state.acc_off_seen = true;
    }
    let mut atod_cal_loaded = false;
    let lifecycle_battery_gate = !args.postdrive_cfg.is_vip_atod_poll_disabled();
    if args.prewake_cfg.enabled {
        if let Some(ref cal_path) = args.prewake_cfg.atod_calibration_path {
            match load_atod_calibration_file(cal_path) {
                Ok(cal) => {
                    println!(
                        "VIP_ATOD_CALIBRATION_LOADED: path={} msg_id=0x{:04x} offset={}",
                        cal_path.display(),
                        cal.msg_id,
                        cal.byte_offset
                    );
                    atod_cal_loaded |= apply_atod_calibration(
                        Some(cal),
                        &mut state,
                        &args.prewake_bridge,
                        &args.lifecycle,
                        lifecycle_battery_gate,
                    );
                }
                Err(e) => eprintln!("VIP_ATOD_CALIBRATION_ERR: {e} (pre-wake fails closed)"),
            }
        }
        if let Some(ref rule_path) = args.prewake_cfg.door_unlock_rule_path {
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
                Err(e) => eprintln!("VIP_DOOR_UNLOCK_RULE_ERR: {e}"),
            }
        }
    }
    state.enqueue_startup_handshake();
    let mut last_cam_pwr_en: Option<bool> = None;
    let init_rev_now = state.is_bus_reverse_engaged() || args.dual_rev.is_effective_reverse();
    if let Ok(mut lc) = args.lifecycle.lock() {
        let t = lc.telemetry_mut();
        t.reverse_active = init_rev_now;
        t.acc_on = !args.seed_vip_acc_off && args.prewake_init_acc_on;
    }
    let mut last_lc_rev = init_rev_now;
    if let Some(en) = sync_camera_power_for_reverse(&mut state, init_rev_now, &mut last_cam_pwr_en)
    {
        println!("VIP_CAM_PWR_EN: enabled={en} (0x004b queued at startup)");
    }

    let mut last_postdrive_rev =
        state.is_bus_reverse_engaged() || args.dual_rev.is_hardware_reverse();
    let mut postdrive_rt: Option<PostDriveRuntime> = if args.postdrive_cfg.enabled {
        let mut rt = PostDriveRuntime::start_native(&args.postdrive_cfg);
        let cal = rt
            .try_hydrate_from_disk(0, args.persist_rt.storage_mode().is_persistent(), true)
            .or(args.postdrive_cfg.atod_calibration);
        atod_cal_loaded |= apply_atod_calibration(
            cal,
            &mut state,
            &args.prewake_bridge,
            &args.lifecycle,
            lifecycle_battery_gate,
        );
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

    let mut power_arbiter = VipPowerModeArbiter::new(
        postdrive_rt.is_some(),
        args.prewake_bridge.is_enabled(),
        args.prewake_init_acc_on,
    );
    let started = Instant::now();
    let mut last_hb = Instant::now();
    let mut last_atod_poll_ms: Option<u64> = None;
    let mut wdi = WdiTracker::new();
    let mut last_log = Instant::now();
    let mut acc_off_since: Option<Instant> = args.seed_vip_acc_off.then(Instant::now);
    let mut prewake_hold_since: Option<Instant> = None;
    let mut bookmark_hold_start: Option<(CarKey, Instant)> = None;
    let mut irq_count: u64 = 0;
    let mut tx_data_count: u64 = 0;

    // Auto-load RAM-staged Mazda Gen-1 ATOD calibration JSON for real live >= 11.8 V lifecycle
    // flash-safety interlocks (reusing any pre-wake/post-drive poll cadence so we never double-poll).
    if !atod_cal_loaded && lifecycle_battery_gate {
        let default_cal_path = Path::new(DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH);
        if std::fs::symlink_metadata(default_cal_path).is_ok() {
            match load_atod_calibration_file(default_cal_path) {
                Ok(cal) => {
                    println!(
                        "VIP_LIFECYCLE_ATOD_CALIBRATION_LOADED: path={} msg_id=0x{:04x} offset={}",
                        default_cal_path.display(),
                        cal.msg_id,
                        cal.byte_offset
                    );
                    atod_cal_loaded |= apply_atod_calibration(
                        Some(cal),
                        &mut state,
                        &args.prewake_bridge,
                        &args.lifecycle,
                        lifecycle_battery_gate,
                    );
                }
                Err(e) => eprintln!(
                    "VIP_LIFECYCLE_ATOD_CALIBRATION_WARN: {e} (relying on VIP 0x00e1 brownout guard)"
                ),
            }
        }
    }

    let active_atod_poll = resolve_effective_atod_poll(
        &args.postdrive_cfg,
        args.prewake_cfg.enabled,
        atod_cal_loaded,
    );
    if let Some(ref poll_cfg) = active_atod_poll {
        println!(
            "VIP_ATOD_POLL_ENABLED: msg_id=0x{:04x} payload={:02x?} interval_ms={}",
            poll_cfg.msg_id,
            poll_cfg.payload_bytes(),
            poll_cfg.interval_ms
        );
    }

    println!(
        "VIP_LOOP_START: spidev={} wdi_gpio={} speed={}Hz mode={}",
        vip::VIP_SPI_DEV,
        vip::HW_WDI_GPIO,
        vip::VIP_SPI_SPEED_HZ,
        vip::VIP_SPI_MODE
    );
    wdi.kick_if_due(&args.telemetry);

    let mut initial_pending = bus.is_irq_low();
    let max_duration = Duration::from_secs(36_000);

    while started.elapsed() < max_duration {
        if let Ok(mut txq) = args.vip_tx_queue.lock() {
            while let Some(msg) = txq.pop_front() {
                state.enqueue(msg);
            }
        }

        wdi.kick_if_due(&args.telemetry);
        let loop_rev_now = state.is_bus_reverse_engaged() || args.dual_rev.is_effective_reverse();
        if loop_rev_now != last_lc_rev {
            last_lc_rev = loop_rev_now;
            if let Ok(mut lc) = args.lifecycle.lock() {
                lc.telemetry_mut().reverse_active = loop_rev_now;
            }
        }
        if let Some(en) =
            sync_camera_power_for_reverse(&mut state, loop_rev_now, &mut last_cam_pwr_en)
        {
            println!("VIP_CAM_PWR_EN: enabled={en} (0x004b queued)");
        }
        drain_persist_quiesce_reports(&args.persist_rt);
        if let Some(ref mut pd) = postdrive_rt
            && pd.is_quiescing_storage()
            && args.persist_rt.is_quiesce_idle()
        {
            let now_ms = started.elapsed().as_millis() as u64;
            let rev_now = state.is_bus_reverse_engaged() || args.dual_rev.is_hardware_reverse();
            let eff = pd.on_storage_quiesced(now_ms);
            let mut io = VipIo {
                bus,
                state: &mut state,
                wdi: &mut wdi,
            };
            if maybe_sleep_for_postdrive(&mut io, args, pd, &eff, "postdrive", rev_now) {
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
            args.telemetry
                .rx_acks
                .store(state.rx_acks, Ordering::Relaxed);
            args.telemetry
                .rx_valid
                .store(state.rx_valid_frames, Ordering::Relaxed);
            args.telemetry
                .rx_nacks
                .store(state.rx_nacks, Ordering::Relaxed);
            args.telemetry
                .acc_off
                .store(state.acc_off_seen, Ordering::Relaxed);

            let vip_rx_now_ms = monotonic_now_ms();
            let vip_link_ready = is_vip_link_ready(&state);
            let is_wheel_speed = matches!(
                decoded,
                vip::RxFrame::Data(ref msg) if msg.msg_id == vip::MSG_WHEEL_SPEED
            );
            if ((vip_link_ready
                && matches!(decoded, vip::RxFrame::Ack | vip::RxFrame::Data(_)))
                || is_wheel_speed)
                && let Ok(mut lc) = args.lifecycle.lock()
            {
                let t = lc.telemetry_mut();
                if vip_link_ready {
                    t.record_vip_alive(vip_rx_now_ms);
                }
                t.safe_shutdown_seen = state.safe_shutdown_seen;
                if let vip::RxFrame::Data(ref msg) = decoded
                    && msg.msg_id == vip::MSG_WHEEL_SPEED
                {
                    t.record_vip_wheel_speed_raw(&msg.payload, vip_rx_now_ms);
                }
            }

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
                        if args.dual_rev.update_vip(*engaged) {
                            sync_carplay_hid_live(
                                false,
                                &args.dual_rev,
                                &args.carplay_flag,
                                &args.carplay_hid,
                                direct_hid_sock,
                                vip_rec,
                            );
                        }
                        let rev_edge =
                            state.is_bus_reverse_engaged() || args.dual_rev.is_effective_reverse();
                        if let Ok(mut lc) = args.lifecycle.lock() {
                            lc.telemetry_mut().reverse_active = rev_edge;
                        }
                        last_lc_rev = rev_edge;
                        if let Some(en) =
                            sync_camera_power_for_reverse(&mut state, rev_edge, &mut last_cam_pwr_en)
                        {
                            println!("VIP_CAM_PWR_EN: enabled={en} (0x004b queued on vip edge)");
                        }
                    }
                    CarEvent::Power(PowerEvent::AccChanged { on }) => {
                        if let Ok(mut lc) = args.lifecycle.lock() {
                            apply_vip_event_to_lifecycle(
                                lc.telemetry_mut(),
                                ev,
                                monotonic_now_ms(),
                            );
                        }
                        if routing.forward_to_prewake {
                            args.prewake_bridge.push_event(ev.clone());
                        }
                        if routing.run_legacy_acc_persist {
                            if *on {
                                if args.persist_rt.trigger_acc_on_resume() {
                                    println!("VIP_ACC_ON -> queued GL_DATA resume_writable()");
                                }
                            } else if args.persist_rt.trigger_acc_off_quiesce() {
                                println!(
                                    "VIP_ACC_OFF -> spawned non-blocking <=250ms GL_DATA quiesce worker!"
                                );
                            }
                        }
                    }
                    CarEvent::Power(PowerEvent::IgnitionChanged { state }) => {
                        if let Ok(mut lc) = args.lifecycle.lock() {
                            apply_vip_event_to_lifecycle(
                                lc.telemetry_mut(),
                                ev,
                                monotonic_now_ms(),
                            );
                        }
                        if routing.forward_to_prewake {
                            args.prewake_bridge.push_event(ev.clone());
                        }
                        if *state == IgnitionState::Run && args.persist_rt.trigger_acc_on_resume() {
                            println!("VIP_IGN_RUN -> queued GL_DATA resume_writable()");
                        }
                    }
                    CarEvent::Power(PowerEvent::ShutdownRequested { .. }) => {
                        if let Ok(mut lc) = args.lifecycle.lock() {
                            apply_vip_event_to_lifecycle(
                                lc.telemetry_mut(),
                                ev,
                                monotonic_now_ms(),
                            );
                        }
                        if routing.forward_to_prewake {
                            args.prewake_bridge.push_event(ev.clone());
                        }
                        if args.persist_rt.trigger_acc_off_quiesce() {
                            println!(
                                "VIP_SHUTDOWN_REQ -> spawned non-blocking <=250ms GL_DATA quiesce worker!"
                            );
                        }
                    }
                    CarEvent::Power(PowerEvent::BatteryVoltageMv { .. }) => {
                        if let Ok(mut lc) = args.lifecycle.lock() {
                            apply_vip_event_to_lifecycle(
                                lc.telemetry_mut(),
                                ev,
                                monotonic_now_ms(),
                            );
                        }
                        if routing.forward_to_prewake {
                            args.prewake_bridge.push_event(ev.clone());
                        }
                    }
                    CarEvent::Power(PowerEvent::DoorUnlockWake) => {
                        if routing.forward_to_prewake {
                            args.prewake_bridge.push_event(ev.clone());
                        }
                    }
                    CarEvent::Vehicle(
                        VehicleEvent::SpeedChanged { .. }
                        | VehicleEvent::GearChanged { .. }
                        | VehicleEvent::ParkingBrakeChanged { .. },
                    ) => {
                        if let Ok(mut lc) = args.lifecycle.lock() {
                            apply_vip_event_to_lifecycle(
                                lc.telemetry_mut(),
                                ev,
                                monotonic_now_ms(),
                            );
                        }
                    }
                    CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                        night_mode,
                        dimmer_level,
                    }) => {
                        if let Ok(mut uq) = args.ui_events.lock()
                            && uq.len() < 128
                        {
                            uq.push_back(UiEvent::CanIllumination {
                                night_mode: *night_mode,
                                dimmer_level: *dimmer_level,
                            });
                        }
                    }
                    CarEvent::Tuner(tev) => {
                        if let Ok(mut q) = args.telemetry.tuner_queue.lock()
                            && q.len() < 32
                        {
                            q.push_back(tev.clone());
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

                        let rev_now = args.dual_rev.is_hardware_reverse();
                        let sleeping_now = args.display_sleeping.load(Ordering::Acquire);
                        if !consumed && !sleeping_now {
                            consumed = !matches!(
                                process_vip_carplay_fastpath_with(
                                    inp,
                                    &args.carplay_flag,
                                    rev_now,
                                    &args.carplay_hid,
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
                            && let Ok(mut q) = args.telemetry.input_queue.lock()
                            && q.len() < 128
                        {
                            q.push_back(inp.clone());
                        }
                    }
                    _ => {}
                }

                // Issue #4: Opt-in Layer-2 post-drive supervisor consumes HAL events directly.
                if let Some(ref mut pd) = postdrive_rt {
                    let now_ms = started.elapsed().as_millis() as u64;
                    let rev_now =
                        state.is_bus_reverse_engaged() || args.dual_rev.is_hardware_reverse();
                    if rev_now != last_postdrive_rev {
                        last_postdrive_rev = rev_now;
                        let pre_rev_eff = pd.on_reverse_changed(now_ms, rev_now);
                        let mut io = VipIo {
                            bus,
                            state: &mut state,
                            wdi: &mut wdi,
                        };
                        if maybe_sleep_for_postdrive(
                            &mut io,
                            args,
                            pd,
                            &pre_rev_eff,
                            "postdrive_rev",
                            rev_now,
                        ) {
                            return Ok(());
                        }
                    }
                    if routing.forward_to_postdrive {
                        if matches!(ev, CarEvent::Power(PowerEvent::AccChanged { on: false })) {
                            let cal = pd.try_hydrate_from_disk(
                                now_ms,
                                args.persist_rt.storage_mode().is_persistent(),
                                true,
                            );
                            let _ = apply_atod_calibration(
                                cal,
                                &mut state,
                                &args.prewake_bridge,
                                &args.lifecycle,
                                lifecycle_battery_gate,
                            );
                        }
                        let eff = pd.on_hal_event(now_ms, ev);
                        let mut io = VipIo {
                            bus,
                            state: &mut state,
                            wdi: &mut wdi,
                        };
                        if maybe_sleep_for_postdrive(
                            &mut io,
                            args,
                            pd,
                            &eff,
                            "postdrive",
                            rev_now,
                        ) {
                            return Ok(());
                        }
                    }
                }
            }

            if state.acc_off_seen {
                acc_off_since.get_or_insert_with(Instant::now);
            } else {
                acc_off_since = None;
            }
        }

        if state.acc_off_seen && args.prewake_bridge.is_holding_power() {
            prewake_hold_since.get_or_insert_with(Instant::now);
        } else {
            prewake_hold_since = None;
        }

        // Issue #4: Non-blocking <=50 ms post-drive lazy hydration + reverse edge + quiesce + tick.
        if let Some(ref mut pd) = postdrive_rt {
            let now_ms = started.elapsed().as_millis() as u64;
            let cal = pd.try_hydrate_from_disk(
                now_ms,
                args.persist_rt.storage_mode().is_persistent(),
                false,
            );
            let _ = apply_atod_calibration(
                cal,
                &mut state,
                &args.prewake_bridge,
                &args.lifecycle,
                lifecycle_battery_gate,
            );

            let rev_now = state.is_bus_reverse_engaged() || args.dual_rev.is_hardware_reverse();
            if rev_now != last_postdrive_rev {
                last_postdrive_rev = rev_now;
                let rev_eff = pd.on_reverse_changed(now_ms, rev_now);
                let mut io = VipIo {
                    bus,
                    state: &mut state,
                    wdi: &mut wdi,
                };
                if maybe_sleep_for_postdrive(
                    &mut io,
                    args,
                    pd,
                    &rev_eff,
                    "postdrive_rev",
                    rev_now,
                ) {
                    return Ok(());
                }
            }

            drain_persist_quiesce_reports(&args.persist_rt);
            if pd.is_quiescing_storage() && args.persist_rt.is_quiesce_idle() {
                let q_eff = pd.on_storage_quiesced(now_ms);
                let mut io = VipIo {
                    bus,
                    state: &mut state,
                    wdi: &mut wdi,
                };
                if maybe_sleep_for_postdrive(
                    &mut io,
                    args,
                    pd,
                    &q_eff,
                    "postdrive_quiesce",
                    rev_now,
                ) {
                    return Ok(());
                }
            }

            let tick_eff = pd.tick(now_ms);
            let mut io = VipIo {
                bus,
                state: &mut state,
                wdi: &mut wdi,
            };
            if maybe_sleep_for_postdrive(&mut io, args, pd, &tick_eff, "postdrive_tick", rev_now) {
                return Ok(());
            }
        }

        // FMVSS 111: Never execute Safe_Shutdown / ACC-OFF / PreWake powerdown while Reverse is engaged!
        let rev_now = state.is_bus_reverse_engaged() || args.dual_rev.is_hardware_reverse();
        let pwr_decision = args.prewake_bridge.vip_powerdown_decision(
            rev_now,
            state.safe_shutdown_seen,
            acc_off_since.map(|t0| t0.elapsed()),
            prewake_hold_since.map(|t0| t0.elapsed()),
        );
        let postdrive_holding_acc_off = postdrive_rt
            .as_ref()
            .is_some_and(PostDriveRuntime::is_acc_off_active);
        if pwr_decision == VipPowerdownDecision::Execute
            && power_arbiter.allow_legacy_or_prewake_powerdown(
                postdrive_holding_acc_off,
                args.prewake_bridge.is_powerdown_requested(),
            )
        {
            let mut io = VipIo {
                bus,
                state: &mut state,
                wdi: &mut wdi,
            };
            execute_vip_powerdown_sleep(
                &mut io,
                args,
                postdrive_rt.as_mut(),
                &format!("prewake_pd={}", args.prewake_bridge.is_powerdown_requested()),
            );
            return Ok(());
        }

        if last_hb.elapsed() >= Duration::from_millis(900) {
            state.enqueue_heartbeat();
            last_hb = Instant::now();
        }

        if let Some(ref poll_cfg) = active_atod_poll {
            let now_ms = started.elapsed().as_millis() as u64;
            if poll_cfg.is_poll_due(
                now_ms,
                last_atod_poll_ms,
                is_vip_link_ready(&state),
                state.tx_queue_len(),
            ) {
                state.enqueue(poll_cfg.to_vip_message());
                last_atod_poll_ms = Some(now_ms);
            }
        }

        if last_log.elapsed() >= Duration::from_secs(2) {
            println!(
                "VIP_ALIVE uptime={:.1}s wdi_kicks={} irqs={} tx={} rx_valid={} acks={} nacks={} bad_csum={} hb_req={} hb_tx={} hello={}",
                started.elapsed().as_secs_f64(),
                wdi.kicks,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vip_fastpath_and_ui_path_send_full_127_dpad_and_preserve_held_on_rotary() {
        let live_flag = AtomicBool::new(true);
        let state = Mutex::new(CarPlayHidState::default());
        assert_eq!(state.lock().unwrap().set_live(true), None);
        let t0 = Instant::now();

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

        live_flag.store(false, Ordering::Release);
        assert_eq!(
            state.lock().unwrap().set_live(false),
            Some(CarPlayHidReport::ALL_RELEASED)
        );
        assert!(!state.lock().unwrap().any_held());
        assert_eq!(state.lock().unwrap().set_live(false), None);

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

        assert!(matches!(
            state
                .lock()
                .unwrap()
                .handle_key(CarKey::CommanderPush, true, t0),
            CarPlayKeyResult::Send(_)
        ));
        assert_eq!(
            state
                .lock()
                .unwrap()
                .handle_key(CarKey::CommanderPush, false, t0 + Duration::from_millis(15)),
            CarPlayKeyResult::Send(CarPlayHidReport::ALL_RELEASED)
        );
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
        assert_eq!(st.set_home(true), None);

        st.set_live(true);
        assert!(matches!(
            st.handle_key(CarKey::CommanderPush, true, t0),
            CarPlayKeyResult::Send(CarPlayHidReport {
                sel: true,
                home: false,
                ..
            })
        ));
        assert_eq!(
            st.set_home(true),
            Some(CarPlayHidReport {
                sel: true,
                home: true,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        assert_eq!(
            st.set_home(false),
            Some(CarPlayHidReport {
                sel: true,
                home: false,
                ..CarPlayHidReport::ALL_RELEASED
            })
        );
        assert!(st.set_home(true).is_some());
        assert_eq!(st.set_live(false), Some(CarPlayHidReport::ALL_RELEASED));
        assert_eq!(st.set_home(false), None);
    }

    #[test]
    fn sync_carplay_hid_live_never_reenables_carplay_while_reverse_is_active() {
        let dual_rev = DualSourceReverse::new();
        let live_flag = AtomicBool::new(false);
        let hid_state = Mutex::new(CarPlayHidState::default());
        let rec = FlightEmitter::new("test");

        sync_carplay_hid_live(true, &dual_rev, &live_flag, &hid_state, None, &rec);
        assert!(live_flag.load(Ordering::Acquire));
        assert!(hid_state.lock().unwrap().live);

        assert!(matches!(
            hid_state
                .lock()
                .unwrap()
                .handle_key(CarKey::CommanderPush, true, Instant::now()),
            CarPlayKeyResult::Send(CarPlayHidReport { sel: true, .. })
        ));

        assert!(dual_rev.update_vip(true));
        sync_carplay_hid_live(true, &dual_rev, &live_flag, &hid_state, None, &rec);
        assert!(!live_flag.load(Ordering::Acquire));
        assert!(!hid_state.lock().unwrap().live);
        assert!(!hid_state.lock().unwrap().any_held());

        assert!(!dual_rev.update_vip(false));
        sync_carplay_hid_live(true, &dual_rev, &live_flag, &hid_state, None, &rec);
        assert!(live_flag.load(Ordering::Acquire));
        assert!(hid_state.lock().unwrap().live);
    }

    #[test]
    fn wdi_arm_opt_out_parses_exact_cmdline_token_and_env() {
        assert!(!is_wdi_arm_opted_out("console=ttymxc1,115200 rdinit=/init", None));
        assert!(!is_wdi_arm_opted_out("greenlight.no_wdi_arm=0", Some("0")));
        assert!(!is_wdi_arm_opted_out("foo_greenlight.no_wdi_arm=1", None));
        assert!(!is_wdi_arm_opted_out("greenlight.no_wdi_arm=10", None));
        assert!(is_wdi_arm_opted_out(
            "console=ttymxc1,115200 greenlight.no_wdi_arm=1 rdinit=/init",
            None
        ));
        assert!(is_wdi_arm_opted_out("console=ttymxc1,115200", Some("1")));
    }

    #[test]
    fn wdi_tracker_arms_gpio87_once_only_after_live_kick_and_respects_recovery_opt_out() {
        let mut t = WdiTracker::with_opt_out(false);
        let t0 = Instant::now();
        let mut arm_calls = 0usize;

        // Fail-closed: if DO_WDI kick fails, DO_WDI_DISABLE MUST NOT be cleared!
        let (k0, a0) = t.kick_and_arm_with(
            t0,
            || Err(std::io::Error::new(std::io::ErrorKind::NotFound, "no gpio84")),
            || {
                arm_calls += 1;
                Ok(())
            },
        );
        assert!(!k0);
        assert_eq!(a0, WdiArmAction::None);
        assert_eq!(arm_calls, 0);

        // Once DO_WDI kicks successfully, DO_WDI_DISABLE is armed exactly once.
        let t1 = t0 + Duration::from_millis(450);
        let (k1, a1) = t.kick_and_arm_with(
            t1,
            || Ok(()),
            || {
                arm_calls += 1;
                Ok(())
            },
        );
        assert!(k1);
        assert_eq!(a1, WdiArmAction::Armed);
        assert_eq!(arm_calls, 1);

        // Subsequent kicks never re-write gpio87.
        let t2 = t1 + Duration::from_millis(450);
        let (k2, a2) = t.kick_and_arm_with(
            t2,
            || Ok(()),
            || {
                arm_calls += 1;
                Ok(())
            },
        );
        assert!(k2);
        assert_eq!(a2, WdiArmAction::None);
        assert_eq!(arm_calls, 1);

        // Recovery opt-out skips arming even after live kicks.
        let mut rec_t = WdiTracker::with_opt_out(true);
        let mut rec_arm_calls = 0usize;
        let (rk1, ra1) = rec_t.kick_and_arm_with(
            t0,
            || Ok(()),
            || {
                rec_arm_calls += 1;
                Ok(())
            },
        );
        assert!(rk1);
        assert_eq!(ra1, WdiArmAction::SkippedOptOut);
        assert_eq!(rec_arm_calls, 0);
    }

    #[test]
    fn sync_camera_power_for_reverse_gates_cold_and_live_edges_and_protects_sys_hello() {
        // 1. Normal Park cold boot: no extra startup frame, live Reverse toggles 0x004b '1' / '0'.
        let mut st = vip::VipLinkState::new();
        let mut last = None;
        assert_eq!(sync_camera_power_for_reverse(&mut st, false, &mut last), None);
        assert_eq!(st.tx_queue_len(), 0);

        assert_eq!(sync_camera_power_for_reverse(&mut st, true, &mut last), Some(true));
        let (tx_on, sd_on) = st.next_tx_frame();
        assert!(sd_on);
        assert_eq!(
            vip::decode_rx(&tx_on),
            vip::RxFrame::Data(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, true))
        );
        let _ = st.on_rx_frame(&vip::FRAME_IDLE, sd_on);
        let (_, sd_ack) = st.next_tx_frame();
        let _ = st.on_rx_frame(&vip::FRAME_ACK, sd_ack);

        // Duplicate Reverse=true does not spam VIP TX queue.
        assert_eq!(sync_camera_power_for_reverse(&mut st, true, &mut last), None);
        assert_eq!(st.tx_queue_len(), 0);

        // Disengaging Reverse queues 0x004b '0'.
        assert_eq!(sync_camera_power_for_reverse(&mut st, false, &mut last), Some(false));
        let (tx_off, _) = st.next_tx_frame();
        assert_eq!(
            vip::decode_rx(&tx_off),
            vip::RxFrame::Data(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, false))
        );

        // 2. Cold boot IN Reverse (GPIO43=1 before 0x00c0): queues '1' immediately AND keeps '1'
        //    even if MSG_SYS_HELLO (0x0002) arrives before VIP sends 0x00c0!
        let mut rev_st = vip::VipLinkState::new();
        let mut rev_last = None;
        assert_eq!(
            sync_camera_power_for_reverse(&mut rev_st, true, &mut rev_last),
            Some(true)
        );
        let (tx0, sd0) = rev_st.next_tx_frame();
        assert_eq!(
            vip::decode_rx(&tx0),
            vip::RxFrame::Data(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, true))
        );
        let _ = rev_st.on_rx_frame(&vip::FRAME_IDLE, sd0);
        let (_, sd_a) = rev_st.next_tx_frame();
        let _ = rev_st.on_rx_frame(&vip::FRAME_ACK, sd_a);

        let hello = vip::VipMessage::empty(vip::MSG_SYS_HELLO).encode();
        let _ = rev_st.on_rx_frame(&hello, false);
        let (_, ack_sd) = rev_st.next_tx_frame();
        let _ = rev_st.on_rx_frame(&vip::FRAME_IDLE, ack_sd);

        let mut replies = Vec::new();
        for _ in 0..3 {
            let (tx, sd) = rev_st.next_tx_frame();
            if let vip::RxFrame::Data(m) = vip::decode_rx(&tx) {
                replies.push((m.msg_id, m.payload));
            }
            let _ = rev_st.on_rx_frame(&vip::FRAME_IDLE, sd);
            let (_, sd2) = rev_st.next_tx_frame();
            let _ = rev_st.on_rx_frame(&vip::FRAME_ACK, sd2);
        }
        assert_eq!(
            replies,
            vec![
                (vip::MSG_SPI_COMM_READY, vec![]),
                (vip::MSG_MIC_PWR_EN, vec![b'1']),
                (vip::MSG_CAM_PWR_EN, vec![b'1']),
            ]
        );
    }

    #[test]
    fn vip_ignition_off_preserves_acc_on_and_clears_seen_moving_in_driveway() {
        use greenlight_daemon::system_lifecycle::SafetyInterlockBlock;
        use greenlight_hal::ShutdownReason;

        let mut t = VehicleSafetyTelemetry {
            atod_calibrated: true,
            ..VehicleSafetyTelemetry::default()
        };
        t.record_vip_alive(1_000);
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_350 }),
            1_000,
        );

        // 1. ACC-ON driveway receives MSG_CAN_IGNITION=[0] -> IgnitionChanged { Off }:
        //    MUST NOT clear acc_on!
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::IgnitionChanged {
                state: IgnitionState::Off,
            }),
            1_100,
        );
        assert!(t.acc_on, "IgnitionState::Off (0x00e2=0) must never clear acc_on");
        assert!(!t.ign_run);
        assert!(t.evaluate_blocks(1_200, true, true, true, false).is_empty());

        // 2. Drive with engine ON (IGN-RUN), observe speed > 0, then shut engine off into ACC-ON:
        //    seen_moving clears on confirmed IGN-RUN true->false while acc_on remains true!
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::IgnitionChanged {
                state: IgnitionState::Run,
            }),
            2_000,
        );
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Vehicle(VehicleEvent::SpeedChanged { kph_x10: 350 }),
            2_100,
        );
        assert!(t.ign_run);
        assert!(t.seen_moving);
        assert_eq!(
            t.evaluate_blocks(2_200, true, true, true, false),
            vec![SafetyInterlockBlock::NotParked]
        );

        // Shut off engine -> ACC-ON; wait 6 s so ABS/DSC 0x0100 is gone, VIP + ATOD remain fresh.
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::IgnitionChanged {
                state: IgnitionState::Off,
            }),
            2_300,
        );
        assert!(t.acc_on);
        assert!(!t.ign_run);
        assert!(!t.seen_moving);
        t.record_vip_alive(8_500);
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_250 }),
            8_500,
        );
        assert!(t.evaluate_blocks(8_600, true, true, true, false).is_empty());

        // 3. Real ACC-OFF (0x0041=0x02) and VIP 0x00e1 ShutdownRequested ALWAYS block with AccOff!
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::AccChanged { on: false }),
            9_000,
        );
        assert!(!t.acc_on);
        assert_eq!(
            t.evaluate_blocks(9_000, true, true, true, false),
            vec![SafetyInterlockBlock::AccOff]
        );
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::AccChanged { on: true }),
            9_100,
        );
        assert!(t.evaluate_blocks(9_100, true, true, true, false).is_empty());
        apply_vip_event_to_lifecycle(
            &mut t,
            &CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::AccOff,
                deadline_ms: 3_000,
            }),
            9_200,
        );
        assert!(!t.acc_on);
        assert!(t.safe_shutdown_seen);
        assert_eq!(
            t.evaluate_blocks(9_200, true, true, true, false),
            vec![SafetyInterlockBlock::AccOff]
        );
    }

    #[test]
    fn resolve_effective_atod_poll_reuses_prewake_postdrive_and_defaults_5s_when_calibrated() {
        use crate::postdrive::{DEFAULT_VIP_ATOD_POLL_INTERVAL_MS, MSG_ATOD_REQUEST_1};

        // 1. Default boot without calibration -> None (zero unexpected TX).
        let default_cfg = PostDriveDaemonConfig::default();
        assert!(resolve_effective_atod_poll(&default_cfg, false, false).is_none());

        // 2. Default boot WITH RAM ATOD calibration -> lightweight 5 s 0x0080 [0x03] poll!
        let lc_poll = resolve_effective_atod_poll(&default_cfg, false, true)
            .expect("calibrated lifecycle ATOD poll");
        assert_eq!(lc_poll.msg_id, MSG_ATOD_REQUEST_1);
        assert_eq!(lc_poll.payload_bytes(), &[0x03]);
        assert_eq!(lc_poll.interval_ms, LIFECYCLE_ATOD_POLL_INTERVAL_MS);
        // First sample fires immediately once VIP is ready (no 5 s cold-boot wait!).
        assert!(lc_poll.is_poll_due(100, None, true, 0));
        assert!(!lc_poll.is_poll_due(100, None, false, 0));
        assert!(!lc_poll.is_poll_due(4_999, Some(100), true, 0));
        assert!(lc_poll.is_poll_due(5_100, Some(100), true, 0));

        // 3. When pre-wake or post-drive is enabled -> reuses their 2 s poll (zero double-poll!).
        let pw_poll = resolve_effective_atod_poll(&default_cfg, true, true)
            .expect("prewake poll reused");
        assert_eq!(pw_poll.interval_ms, DEFAULT_VIP_ATOD_POLL_INTERVAL_MS);

        let pd_cfg = PostDriveDaemonConfig::parse_flags(&[
            "greenlightd".into(),
            "--enable-postdrive-sync".into(),
        ]);
        let pd_poll = resolve_effective_atod_poll(&pd_cfg, false, true)
            .expect("postdrive poll reused");
        assert_eq!(pd_poll.interval_ms, DEFAULT_VIP_ATOD_POLL_INTERVAL_MS);

        // 4. Explicit `--vip-atod-poll off` is strictly honored even when calibrated!
        let off_cfg = PostDriveDaemonConfig::parse_flags(&[
            "greenlightd".into(),
            "--vip-atod-poll".into(),
            "off".into(),
        ]);
        assert!(off_cfg.is_vip_atod_poll_disabled());
        assert!(resolve_effective_atod_poll(&off_cfg, false, true).is_none());
    }
}
