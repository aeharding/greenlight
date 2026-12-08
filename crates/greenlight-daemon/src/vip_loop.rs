//! Renesas VIP SPI, `DO_WDI` Hardware Watchdog, Power/Sleep & CarPlay HID Fast-Path Thread.
//!
//! Extracted from `supervisor.rs` (#39 Phase 1) so the safety-critical hardware watchdog,
//! VIP SPI keepalive, FMVSS 111 Reverse-gated powerdown (`#3` Pre-Wake + `#4` Post-Drive),
//! and `<50 us` Commander CarPlay HID fast-path live in one focused, readable module.

use crate::input::{self, UiEvent};
use crate::log_ts::{VipRxLogDecision, VipRxStdoutFilter, HEALTHY_SUMMARY_INTERVAL_MS};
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
use crate::reverse_gpio::{
    DualSourceReverse, VIP_REVERSE_ENTRY_DEBOUNCE_MS, VipReverseDebouncer,
};
use greenlight_daemon::system_lifecycle::{
    SystemLifecycleController, VehicleSafetyTelemetry, monotonic_now_ms,
};
use greenlight_hal::{
    AudioEvent, AudioStream, CameraEvent, CarEvent, CarKey, Gear, IgnitionState, InputEvent,
    PowerEvent, RotaryId, VehicleEvent,
};
use greenlight_hal_mazda_gen1::{tuner, vip};
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::{HashMap, VecDeque};
use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::net::UdpSocket;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const CARPLAY_KEY_DEBOUNCE: Duration = Duration::from_millis(40);
const CARPLAY_DPAD_DEFLECTION: i8 = 127;
/// Lightweight VIP ATOD battery poll cadence (`0x0080 [0x03]` -> `0x0081`) for real `>= 11.8 V`
/// lifecycle flash-safety interlocks when neither pre-wake nor post-drive already set a poll rate.
const LIFECYCLE_ATOD_POLL_INTERVAL_MS: u64 = 5_000;
/// Bounded rotating JSONL capture of live VIP SPI TX/RX frames, ACK/NACK outcomes, unknown
/// MsgIDs, and `GPIO43` Reverse edges (`1 MiB` active + `1 MiB` `.prev` <= `2 MiB` total).
pub(crate) const VIP_FRAME_LOG_PATH: &str = "/tmp/greenlight-vip-frames.jsonl";
pub(crate) const VIP_FRAME_LOG_ROTATE_BYTES: u64 = 1_048_576;
/// Atomic runtime Reverse state marker (`"1\n"` or `"0\n"`) consumed by diagnostic collectors to
/// trigger immediate BEFORE/DURING/AFTER Reverse ADV7180 I2C register snapshots.
pub(crate) const REVERSE_ACTIVE_MARKER_PATH: &str = "/run/greenlight/reverse-active";
/// Maximum periodic logging rate for continuous CAN broadcast MsgIDs (`<= 1 Hz` unless payload changes).
const CONTINUOUS_CAN_LOG_INTERVAL_MS: u64 = 1_000;
static REVERSE_MARKER_SEQ: AtomicU64 = AtomicU64::new(0);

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

/// Lock-free CarPlay audio stream demand published by the supervisor loop and consumed by
/// [`TauAudioStreamRouter`] inside the VIP SPI thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct CarPlayAudioDemand {
    pub connected: bool,
    pub call_active: bool,
    pub speech_active: bool,
    pub nav_active: bool,
    /// True while Kodo's Volume HUD slider is visible (`vol_phase != VolHudPhase::Hidden`).
    /// Keeps Bose/TAU latched on an active non-Media stream (Nav/Siri/Call) until BOTH the
    /// prompt ends AND the Volume HUD slider dismisses (~3 s).
    pub hud_hold_active: bool,
}

impl CarPlayAudioDemand {
    const BIT_CONNECTED: u8 = 1 << 0;
    const BIT_CALL: u8 = 1 << 1;
    const BIT_SPEECH: u8 = 1 << 2;
    const BIT_NAV: u8 = 1 << 3;
    const BIT_HUD_HOLD: u8 = 1 << 4;

    pub const fn encode_u8(self) -> u8 {
        let mut bits = 0u8;
        if self.connected {
            bits |= Self::BIT_CONNECTED;
        }
        if self.call_active {
            bits |= Self::BIT_CALL;
        }
        if self.speech_active {
            bits |= Self::BIT_SPEECH;
        }
        if self.nav_active {
            bits |= Self::BIT_NAV;
        }
        if self.hud_hold_active {
            bits |= Self::BIT_HUD_HOLD;
        }
        bits
    }

    pub const fn decode_u8(bits: u8) -> Self {
        Self {
            connected: (bits & Self::BIT_CONNECTED) != 0,
            call_active: (bits & Self::BIT_CALL) != 0,
            speech_active: (bits & Self::BIT_SPEECH) != 0,
            nav_active: (bits & Self::BIT_NAV) != 0,
            hud_hold_active: (bits & Self::BIT_HUD_HOLD) != 0,
        }
    }
}

/// External TAU/Bose amplifier volume update forwarded from VIP `0x019b`/`0x01aa` to the supervisor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ExternalAmpVolumeEvent {
    pub level: u8,
    pub max: u8,
    pub muted: bool,
    pub stream: AudioStream,
}

/// Shared atomic/queue handles owned by the supervisor and passed into the VIP thread.
pub(crate) struct VipThreadArgs {
    pub telemetry: Arc<vip::linux::VipLiveTelemetry>,
    pub dual_rev: Arc<DualSourceReverse>,
    pub camera_detected: Arc<AtomicBool>,
    pub carplay_flag: Arc<AtomicBool>,
    pub carplay_audio_demand: Arc<AtomicU8>,
    pub display_sleeping: Arc<AtomicBool>,
    pub desired_brightness: Arc<AtomicU16>,
    pub postdrive_darkened: Arc<AtomicBool>,
    pub postdrive_cfg: PostDriveDaemonConfig,
    pub carplay_hid: Arc<Mutex<CarPlayHidState>>,
    pub ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    pub amp_volume_events: Arc<Mutex<VecDeque<ExternalAmpVolumeEvent>>>,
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
            WdiArmAction::Armed => gl_log!(
                "VIP_WDI_ARMED: gpio={} disabled=false",
                vip::HW_WDI_DISABLE_GPIO
            ),
            WdiArmAction::SkippedOptOut => gl_log!(
                "VIP_WDI_ARM_SKIPPED: gpio={} reason=recovery_opt_out (greenlight.no_wdi_arm=1)",
                vip::HW_WDI_DISABLE_GPIO
            ),
            WdiArmAction::Failed => gl_warn!(
                "VIP_WDI_ARM_WARN: failed to clear DO_WDI_DISABLE gpio={} (attempt {}/{})",
                vip::HW_WDI_DISABLE_GPIO, self.arm_failures, WDI_ARM_MAX_FAILURES
            ),
            WdiArmAction::None => {}
        }
    }
}

/// Stock Mazda 74.00.324A `vctrl_campwr.c` `ForcePwrOn` boot detection window (30 s).
pub(crate) const CAM_PWR_BOOT_DETECT_WINDOW_MS: u64 = 30_000;
/// Post-Reverse keep-warm cooldown (30 s) covering parallel parking & 3-point turns.
pub(crate) const CAM_PWR_POST_REVERSE_COOLDOWN_MS: u64 = 30_000;
/// Low-speed pre-warm threshold (`< 15.0 km/h`) — powers camera BEFORE shifter enters Reverse.
pub(crate) const CAM_PWR_LOW_SPEED_ON_KPH_X10: u16 = 150;
/// Highway shutoff threshold (`>= 20.0 km/h` continuously for 10 s) — zero highway thermal wear.
pub(crate) const CAM_PWR_HIGH_SPEED_OFF_KPH_X10: u16 = 200;
/// Continuous `>= 20.0 km/h` hold duration required before dropping `0x004b` (`10 s`).
pub(crate) const CAM_PWR_HIGH_SPEED_HOLD_MS: u64 = 10_000;

/// Instantaneous inputs to [`CameraPowerPolicy`].
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct CameraPowerInputs {
    pub now_ms: u64,
    pub reverse_active: bool,
    pub powerdown_or_sleep: bool,
    pub camera_detected_now: bool,
    pub speed_kph_x10: Option<u16>,
}

/// OEM-beating `0x004b` (`DO_CAM_PWR_EN`) smart keep-warm state machine modeled directly on
/// Stock 74.00.324A `svcjcivideoctrl.so` (`vctrl_campwr.c`) + highway thermal protection:
///
/// 1. Powerdown / ACC-OFF / Sleep: ALWAYS `'0'` immediately (`0.002 A` quiescent draw preserved).
/// 2. Reverse active (`GPIO43` or VIP `0x00c0`/`0x0118`): ALWAYS `'1'` immediately.
/// 3. Boot 30 s detection window (starts on first ACC-ON tick): `'1'` (matching Stock `GpioChip.ko`);
///    at `>= 30 s` if `!camera_detected` (no camera / bench CMU), drops `'0'` cleanly.
/// 4. Once `camera_detected == true` (real car with OEM camera):
///    - Keeps `'1'` whenever `speed < 15.0 km/h` OR within `30 s` of exiting Reverse.
///    - Drops `'0'` once `!Reverse` AND `speed >= 20.0 km/h` continuously for `>= 10 s`.
///    - `15.0..20.0 km/h` hysteresis band prevents stop-and-go chatter.
#[derive(Debug, Default)]
pub(crate) struct CameraPowerPolicy {
    detect_window_start_ms: Option<u64>,
    camera_detected: bool,
    reverse_active: bool,
    last_reverse_exit_ms: Option<u64>,
    high_speed_since_ms: Option<u64>,
    powered_on: bool,
}

impl CameraPowerPolicy {
    pub const fn new() -> Self {
        Self {
            detect_window_start_ms: None,
            camera_detected: false,
            reverse_active: false,
            last_reverse_exit_ms: None,
            high_speed_since_ms: None,
            powered_on: false,
        }
    }

    pub fn evaluate(&mut self, inp: CameraPowerInputs) -> (bool, &'static str) {
        if self.reverse_active && !inp.reverse_active {
            self.last_reverse_exit_ms = Some(inp.now_ms);
        }
        self.reverse_active = inp.reverse_active;
        if inp.camera_detected_now {
            self.camera_detected = true;
        }

        // 1. Powerdown / ACC-OFF / Sleep: ALWAYS '0' immediately (0.002A quiescent draw untouched).
        if inp.powerdown_or_sleep {
            self.high_speed_since_ms = None;
            self.powered_on = false;
            return (false, "acc_off_or_sleep");
        }

        let win_start = *self.detect_window_start_ms.get_or_insert(inp.now_ms);

        // 2. Reverse active (GPIO43 or VIP 0x0118/0x00c0): ALWAYS '1' immediately.
        if inp.reverse_active {
            self.high_speed_since_ms = None;
            self.powered_on = true;
            return (true, "reverse");
        }

        // 3. Boot 30 s detection window (matching Stock GpioChip.ko ForcePwrOn=30s).
        if inp.now_ms.saturating_sub(win_start) < CAM_PWR_BOOT_DETECT_WINDOW_MS {
            self.high_speed_since_ms = None;
            self.powered_on = true;
            return (true, "boot_detect_window");
        }

        // 3b. No OEM camera detected after 30 s (bench CMU / non-camera trim): shut off cleanly.
        if !self.camera_detected {
            self.high_speed_since_ms = None;
            self.powered_on = false;
            return (false, "no_camera_detected");
        }

        // 4a. Real OEM camera: post-Reverse 30 s cooldown (parallel parking / 3-point turns).
        if let Some(exit_ms) = self.last_reverse_exit_ms
            && inp.now_ms.saturating_sub(exit_ms) < CAM_PWR_POST_REVERSE_COOLDOWN_MS
        {
            self.high_speed_since_ms = None;
            self.powered_on = true;
            return (true, "post_reverse_cooldown");
        }

        // 4b. Speed-gated keep-warm with 15..20 km/h hysteresis + 10 s continuous highway hold.
        let spd = inp.speed_kph_x10.unwrap_or(0);
        if spd < CAM_PWR_LOW_SPEED_ON_KPH_X10 {
            self.high_speed_since_ms = None;
            self.powered_on = true;
            return (true, "low_speed_prewarm");
        }
        if spd >= CAM_PWR_HIGH_SPEED_OFF_KPH_X10 {
            let since = *self.high_speed_since_ms.get_or_insert(inp.now_ms);
            if inp.now_ms.saturating_sub(since) >= CAM_PWR_HIGH_SPEED_HOLD_MS {
                self.powered_on = false;
                return (false, "highway_shutoff");
            }
            return (
                self.powered_on,
                if self.powered_on {
                    "highway_hold_wait"
                } else {
                    "highway_shutoff"
                },
            );
        }

        // Hysteresis deadband [15.0, 20.0) km/h: reset highway timer & preserve current state.
        self.high_speed_since_ms = None;
        (
            self.powered_on,
            if self.powered_on {
                "hysteresis_hold_on"
            } else {
                "hysteresis_hold_off"
            },
        )
    }
}

/// Synchronize VIP `MSG_CAM_PWR_EN` (`0x004b`) with [`CameraPowerPolicy`].
///
/// Mirrors both `reverse_active` and desired `0x004b` state into `VipLinkState` so cold-boot
/// `MSG_SYS_HELLO` (`0x0002`) never power-glitches the OEM camera ISP to `'0'` while the boot
/// detection window or Reverse wants `'1'`. Returns `Some((enabled, reason))` whenever a new
/// `0x004b` SPI frame was enqueued.
fn sync_camera_power_policy(
    state: &mut vip::VipLinkState,
    policy: &mut CameraPowerPolicy,
    inputs: CameraPowerInputs,
    last_cam_pwr_en: &mut Option<bool>,
) -> Option<(bool, &'static str)> {
    state.set_hw_reverse_engaged(inputs.reverse_active);
    let (desired, reason) = policy.evaluate(inputs);
    state.set_desired_cam_pwr_en(Some(desired));
    match *last_cam_pwr_en {
        None => {
            *last_cam_pwr_en = Some(desired);
            state.enqueue(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, desired));
            Some((desired, reason))
        }
        Some(prev) if prev != desired => {
            *last_cam_pwr_en = Some(desired);
            state.enqueue(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, desired));
            Some((desired, reason))
        }
        Some(_) => None,
    }
}

/// True for high-rate broadcast CAN & SiriusXM text frames (`0x0100..=0x017f` except `0x0118`
/// Reverse Lamp and `0x0144` VBS Ready, plus `0x018a` and `0x01c1`) that MUST obey a hard
/// `<= 1 Hz` ceiling in `/tmp/greenlight-vip-frames.jsonl` (ignoring 1-LSB sensor jitter within
/// `1000 ms`) and stay out of stdout `/tmp/greenlightd.log` so `t=0` boot, BT SSP, Reverse, and
/// live TAU `0x019b`/`0x01aa` logs never wrap during >10 minute drives.
pub(crate) fn is_noisy_continuous_can_id(msg_id: u16) -> bool {
    ((0x0100..=0x017f).contains(&msg_id)
        && !matches!(msg_id, vip::MSG_REVERSE_LAMP | vip::MSG_VBS_READY))
        || matches!(msg_id, 0x018a | 0x01c1)
}

#[derive(Debug, Clone)]
struct CanThrottleEntry {
    last_logged_ms: u64,
    suppressed: u32,
}

/// Hard `<= 1 Hz` throttle for noisy broadcast CAN/XM IDs (ignores 1-LSB jitter within `1000 ms`).
/// High-value IDs (`0x019b`, `0x019c`, `0x01aa`, `0x0195`, `0x0118`, `0x0144`, `0x00c0`,
/// `0x0084..=0x00bb`, `0x0041..=0x00e2`, and ALL unknown non-CAN MsgIDs) always log 100%.
#[derive(Debug, Default)]
pub(crate) struct ContinuousCanThrottle {
    entries: HashMap<u16, CanThrottleEntry>,
}

impl ContinuousCanThrottle {
    pub(crate) fn should_log(&mut self, msg_id: u16, _payload: &[u8], now_ms: u64) -> Option<u32> {
        if !is_noisy_continuous_can_id(msg_id) {
            return Some(0);
        }
        if let Some(entry) = self.entries.get_mut(&msg_id) {
            if now_ms.saturating_sub(entry.last_logged_ms) >= CONTINUOUS_CAN_LOG_INTERVAL_MS {
                let suppressed = std::mem::take(&mut entry.suppressed);
                entry.last_logged_ms = now_ms;
                Some(suppressed)
            } else {
                entry.suppressed = entry.suppressed.saturating_add(1);
                None
            }
        } else {
            self.entries.insert(
                msg_id,
                CanThrottleEntry {
                    last_logged_ms: now_ms,
                    suppressed: 0,
                },
            );
            Some(0)
        }
    }
}

fn hex_encode(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

fn rx_outcome_label(decoded: &vip::RxFrame) -> &'static str {
    match decoded {
        vip::RxFrame::Ack => "Ack",
        vip::RxFrame::Nack => "Nack",
        vip::RxFrame::BadChecksum { .. } => "BadChecksum",
        vip::RxFrame::Idle => "Idle",
        vip::RxFrame::Data(_) => "Data",
    }
}

fn prev_rotation_path(path: &Path) -> PathBuf {
    let mut os = path.as_os_str().to_os_string();
    os.push(".prev");
    PathBuf::from(os)
}

fn open_log_file_nofollow(path: &Path, truncate: bool) -> std::io::Result<File> {
    #[cfg(unix)]
    use std::os::unix::fs::OpenOptionsExt;

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        let _ = fs::create_dir_all(parent);
    }
    let mut opts = OpenOptions::new();
    opts.create(true).write(true);
    if truncate {
        opts.truncate(true);
    } else {
        opts.append(true);
    }
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC);
    opts.open(path)
}

/// Bounded single-rotation JSONL wire logger for real-car VIP SPI & `GPIO43` capture.
/// Rotates `path -> path.prev` once `rotate_bytes` is reached (`1 MiB` -> `<= 2 MiB` on disk).
pub(crate) struct VipFrameLogger {
    path: PathBuf,
    prev_path: PathBuf,
    rotate_bytes: u64,
    bytes_written: u64,
    file: Option<File>,
    pending_tx_msg_id: Option<u16>,
    throttle: ContinuousCanThrottle,
}

impl VipFrameLogger {
    pub(crate) fn new(path: PathBuf, rotate_bytes: u64) -> Self {
        let prev_path = prev_rotation_path(&path);
        let bytes_written = fs::symlink_metadata(&path)
            .ok()
            .filter(|m| m.file_type().is_file())
            .map(|m| m.len())
            .unwrap_or(0);
        Self {
            path,
            prev_path,
            rotate_bytes: rotate_bytes.max(128),
            bytes_written,
            file: None,
            pending_tx_msg_id: None,
            throttle: ContinuousCanThrottle::default(),
        }
    }

    fn write_jsonl_line(&mut self, line: &str) {
        let line_bytes = (line.len() + 1) as u64;
        if self.bytes_written > 0
            && self.bytes_written.saturating_add(line_bytes) > self.rotate_bytes
        {
            self.file = None;
            let _ = fs::rename(&self.path, &self.prev_path);
            self.bytes_written = 0;
            self.file = open_log_file_nofollow(&self.path, true).ok();
        }
        if self.file.is_none() {
            self.file = open_log_file_nofollow(&self.path, false).ok();
        }
        if let Some(ref mut f) = self.file {
            if f.write_all(line.as_bytes()).is_ok() && f.write_all(b"\n").is_ok() {
                self.bytes_written = self.bytes_written.saturating_add(line_bytes);
            } else {
                self.file = None;
            }
        }
    }

    /// Record one full-duplex VIP SPI transfer (TX frame + simultaneous RX outcome, ACK/NACK/
    /// BadChecksum tracking, and throttled/unthrottled RX data frames).
    ///
    /// Returns `Some((unmapped, suppressed))` when `decoded` is an `RxFrame::Data` that passed
    /// the continuous-CAN throttle so stdout logging stays 1:1 aligned with the JSONL capture.
    pub(crate) fn record_spi_exchange(
        &mut self,
        ts_ms: u64,
        tx: &[u8; vip::VIP_FRAME_LEN],
        sent_data: bool,
        decoded: &vip::RxFrame,
        events: &[CarEvent],
    ) -> Option<(bool, u32)> {
        let prev_pending = self.pending_tx_msg_id;
        let rx_label = rx_outcome_label(decoded);

        if sent_data {
            let tx_msg_id = u16::from_le_bytes([tx[0], tx[1]]);
            let tx_len = (tx[2] as usize).min(16);
            let tx_hex = hex_encode(&tx[3..3 + tx_len]);
            let line = format!(
                "{{\"ts_ms\":{ts_ms},\"dir\":\"TX\",\"msg_id\":\"0x{tx_msg_id:04x}\",\"len\":{tx_len},\"hex\":\"{tx_hex}\",\"rx\":\"{rx_label}\"}}"
            );
            self.write_jsonl_line(&line);
            self.pending_tx_msg_id = Some(tx_msg_id);
        }

        match decoded {
            vip::RxFrame::Ack => {
                if let Some(for_tx) = prev_pending {
                    let line = format!(
                        "{{\"ts_ms\":{ts_ms},\"dir\":\"RX_CTRL\",\"rx\":\"Ack\",\"for_tx\":\"0x{for_tx:04x}\"}}"
                    );
                    self.write_jsonl_line(&line);
                }
                if !sent_data {
                    self.pending_tx_msg_id = None;
                }
            }
            vip::RxFrame::Nack => {
                let for_tx = prev_pending
                    .map(|id| format!("0x{id:04x}"))
                    .unwrap_or_else(|| "none".to_string());
                let line = format!(
                    "{{\"ts_ms\":{ts_ms},\"dir\":\"RX_CTRL\",\"rx\":\"Nack\",\"for_tx\":\"{for_tx}\"}}"
                );
                self.write_jsonl_line(&line);
                if !sent_data {
                    self.pending_tx_msg_id = None;
                }
            }
            vip::RxFrame::BadChecksum { raw } => {
                let raw_hex = hex_encode(raw);
                let line = format!(
                    "{{\"ts_ms\":{ts_ms},\"dir\":\"RX_CTRL\",\"rx\":\"BadChecksum\",\"raw\":\"{raw_hex}\"}}"
                );
                self.write_jsonl_line(&line);
            }
            vip::RxFrame::Idle => {}
            vip::RxFrame::Data(msg) => {
                let unmapped = events.is_empty()
                    && !matches!(
                        msg.msg_id,
                        vip::MSG_SYS_HELLO | vip::MSG_HB_REQ | vip::MSG_VBS_READY
                    );
                if let Some(suppressed) = self.throttle.should_log(msg.msg_id, &msg.payload, ts_ms)
                {
                    let rx_hex = hex_encode(&msg.payload);
                    let line = if suppressed > 0 {
                        format!(
                            "{{\"ts_ms\":{ts_ms},\"dir\":\"RX\",\"msg_id\":\"0x{:04x}\",\"len\":{},\"hex\":\"{rx_hex}\",\"events\":{},\"unmapped\":{unmapped},\"suppressed\":{suppressed}}}",
                            msg.msg_id,
                            msg.payload.len(),
                            events.len()
                        )
                    } else {
                        format!(
                            "{{\"ts_ms\":{ts_ms},\"dir\":\"RX\",\"msg_id\":\"0x{:04x}\",\"len\":{},\"hex\":\"{rx_hex}\",\"events\":{},\"unmapped\":{unmapped}}}",
                            msg.msg_id,
                            msg.payload.len(),
                            events.len()
                        )
                    };
                    self.write_jsonl_line(&line);
                    return Some((unmapped, suppressed));
                }
            }
        }
        None
    }

    pub(crate) fn record_gpio43_edge(
        &mut self,
        ts_ms: u64,
        effective_rev: bool,
        hw_rev: bool,
        gpio_edges: u64,
    ) {
        let line = format!(
            "{{\"ts_ms\":{ts_ms},\"dir\":\"GPIO43\",\"reverse\":{effective_rev},\"hw_reverse\":{hw_rev},\"edges\":{gpio_edges}}}"
        );
        self.write_jsonl_line(&line);
    }
}

/// Atomically write `"1\n"` or `"0\n"` to `path` (e.g. `/run/greenlight/reverse-active`) via
/// sibling temp file + rename so concurrent diagnostic collectors never observe partial writes.
pub(crate) fn write_reverse_active_marker(path: &Path, active: bool) -> std::io::Result<()> {
    #[cfg(unix)]
    use std::os::unix::fs::OpenOptionsExt;

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    let seq = REVERSE_MARKER_SEQ.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("reverse-active");
    let tmp_path = path.with_file_name(format!(".{fname}.tmp.{pid}.{seq}"));

    let mut opts = OpenOptions::new();
    opts.create_new(true).write(true);
    #[cfg(unix)]
    opts.custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC);
    let res = (|| -> std::io::Result<()> {
        let mut f = opts.open(&tmp_path)?;
        f.write_all(if active { b"1\n" } else { b"0\n" })?;
        f.flush()?;
        drop(f);
        fs::rename(&tmp_path, path)
    })();
    if res.is_err() {
        let _ = fs::remove_file(&tmp_path);
    }
    res
}

/// Queue ONE `MSG_VBS_READY` (`0x0144 [0x01]`, verified in stock `libjcimod_can.so`), followed by
/// ONE read-only Mazda v74 TAU connection status poll (`0x01d5 [0x95, 0x01]`) and ONE read-only
/// `VBS_AM_GetLastMode` query (`0x0241 [0xFF]`, `libjcimod_am.so @ 0x5704`) once after VIP Hello
/// (`0x0002` -> `0x0160`), or once after warm-attach VIP readiness (`>= 3 s`), so VIP releases
/// Private CAN / TAU frames (`0x0144`, `0x0195`/`0x019b`/`0x019c`/`0x01aa`/`0x0242`).
fn maybe_queue_initial_vbs_and_tau_probe(
    state: &mut vip::VipLinkState,
    elapsed_ms: u64,
    already_queued: &mut bool,
) -> bool {
    if *already_queued {
        return false;
    }
    if state.vip_hello_seen || (is_vip_link_ready(state) && elapsed_ms >= 3_000) {
        *already_queued = true;
        state.enqueue(vip::VipMessage {
            msg_id: vip::MSG_VBS_READY,
            payload: vec![0x01],
        });
        state.enqueue(tuner::encode_tau_status_poll_cmd());
        state.enqueue(tuner::encode_get_last_mode_cmd());
        true
    } else {
        false
    }
}

/// Maximum time to wait after TAU/VBS readiness + `0x0241` probe for `0x0242` (`LastModeStatus`)
/// before routing `CMUMEDIA` with `off_src = 0x00` and skipping `0x0240 SetLastMode`.
/// Observed real-car latency is 139..172 ms (`boot-001`/`boot-002`); bench CMU is ~26 ms.
const TAU_LAST_MODE_WAIT_TIMEOUT_MS: u64 = 600;

/// True for Mazda v74 VBS Ready / TAU / Bose amplifier frames proving VIP AM / TAU is alive.
fn is_tau_or_vbs_ready_rx(msg_id: u16) -> bool {
    matches!(
        msg_id,
        vip::MSG_VBS_READY
            | vip::MSG_LAST_MODE_STATUS
            | tuner::MSG_TAU_STATUS
            | tuner::MSG_RADIO_STATUS
            | tuner::MSG_RDS_STATUS
            | tuner::MSG_PSN_STATUS
            | vip::MSG_AMP_STATUS_2
            | vip::MSG_AMP_STATUS_1
            | vip::MSG_ENTERTAINMENT_MUTE_STATUS
            | 0x018a
            | tuner::MSG_TAU_TEST_MODE_RESP
    )
}

#[derive(Debug, Default)]
struct TauRouteGate {
    /// True once a VBS Ready / TAU / `0x0242` frame or vehicle `0x0144` ACK has been seen.
    tau_ready_seen: bool,
    /// Monotonic `ts_ms` when both `tau_ready_seen` and `0x0241` probe-queued first became true.
    wait_started_ms: Option<u64>,
    /// True once the Stock 74.00.324A `CMUMEDIA` route sequence has been enqueued.
    routed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TauRouteOutcome {
    off_src: u8,
    set_last_mode: Option<(u8, u8, u8)>,
    timed_out_waiting_last_mode: bool,
}

/// Route CMU analog audio onto the Mazda3 TAU/Bose amplifier ONCE using the exact Stock 74.00.324A
/// sequence (`audioMgr_ControlLogic_JCI.lua` + `libjcimod_am.so`), waiting for `0x0242`
/// (`LastModeStatus`) up to `TAU_LAST_MODE_WAIT_TIMEOUT_MS` (600 ms) after `0x0241` is queued:
/// 1. `0x0187 [0xA0, 0x24, 0x02, 0x02]` (`Mute EventMute` — pop suppression)
/// 2. `0x01b4 [0xA0, 0x68, 0x10, off_src]` (`AUDIO_SRC_CMUMEDIA = 0x10`; `off_src = 0x0242.current_src`
///    if it is an active non-NONE/non-CMUMEDIA TAU source such as `0x03 FM`, else `0x00`)
/// 3. `0x0187 [0xA0, 0x24, 0x01, 0x02]` (`UnMute EventMute` ONLY — never touches `SoftMute=0x01`
///    or `SysMute=0x03`)
/// 4. ONLY if `0x0242` arrived AND `last_active_src != 0x23`:
///    `0x0240 [0x23, prev_src, broadcast_src]` (`VBS_AM_SetLastMode_svc @ 0x711c`, preserving
///    `0x0242[2]` and `0x0242[3]` verbatim so VIP NVRAM never auto-resumes FM on push-to-start).
///
/// Intentionally NEVER emits a `0x0187 [0xA0, 0x25, vol]` volume value so the driver's current
/// Bose amplifier volume is strictly preserved.
fn maybe_queue_cmumedia_route(
    state: &mut vip::VipLinkState,
    trigger_rx_id: Option<u16>,
    vbs_ready_acked_on_vehicle: bool,
    probe_queued: bool,
    allow_audio_route: bool,
    now_ms: u64,
    gate: &mut TauRouteGate,
) -> Option<TauRouteOutcome> {
    if gate.routed {
        return None;
    }
    if trigger_rx_id.is_some_and(is_tau_or_vbs_ready_rx)
        || vbs_ready_acked_on_vehicle
        || state.last_mode_status().is_some()
    {
        gate.tau_ready_seen = true;
    }
    // During Door-Open Stealth Pre-Wake (ACC OFF, audio muted), remain strictly observe-only:
    // latch `tau_ready_seen` and let VIP cache `0x0242`, without starting the timeout or sending
    // any `0x0187` unmute / `0x01b4` source-select / `0x0240` SetLastMode frames until ACC ON!
    if !allow_audio_route || !gate.tau_ready_seen {
        return None;
    }
    if probe_queued {
        gate.wait_started_ms.get_or_insert(now_ms);
    }

    let last_mode = state.last_mode_status();
    let timed_out = if last_mode.is_some() {
        false
    } else {
        let start_ms = gate.wait_started_ms?;
        now_ms.saturating_sub(start_ms) >= TAU_LAST_MODE_WAIT_TIMEOUT_MS
    };
    if last_mode.is_none() && !timed_out {
        return None;
    }

    gate.routed = true;
    let (off_src, set_last_mode) = if let Some(lm) = last_mode {
        // Valid 0x01b4 TAU hardware source indices are 0x00..=0x18 (VBS_AM_GetSourceString @ 0x8eb4).
        // Pass any active non-NONE/non-CMUMEDIA source (e.g. 0x03 FM) as off_src; fall back to 0x00.
        let off = match lm.current_src {
            0x01..=0x0f | 0x11..=0x18 => lm.current_src,
            _ => tuner::AUDIO_SRC_NONE,
        };
        let slm = if lm.last_active_src != tuner::LAST_MODE_SRC_CARPLAY {
            Some((
                tuner::LAST_MODE_SRC_CARPLAY,
                lm.last_prev_src,
                lm.last_broadcast_src,
            ))
        } else {
            None
        };
        (off, slm)
    } else {
        (tuner::AUDIO_SRC_NONE, None)
    };

    state.enqueue(tuner::encode_tau_mute_cmd(true, tuner::MUTE_TYPE_EVENT));
    state.enqueue(tuner::encode_source_select_cmd(
        tuner::AUDIO_SRC_CMUMEDIA,
        off_src,
    ));
    state.enqueue(tuner::encode_tau_mute_cmd(false, tuner::MUTE_TYPE_EVENT));
    if let Some((active, prev, bcast)) = set_last_mode {
        state.enqueue(tuner::encode_set_last_mode_cmd(active, prev, bcast));
    }
    Some(TauRouteOutcome {
        off_src,
        set_last_mode,
        timed_out_waiting_last_mode: timed_out,
    })
}

fn log_tau_route_outcome(outcome: TauRouteOutcome) {
    gl_log!(
        "VIP_TAU_CMUMEDIA_ROUTED: 0x0187 Mute(02) + 0x01b4 [a0, 68, 10, {:02x}] + 0x0187 UnMute(02) (last_mode_timeout={})",
        outcome.off_src,
        outcome.timed_out_waiting_last_mode
    );
    if let Some((active, prev, bcast)) = outcome.set_last_mode {
        gl_log!(
            "VIP_SET_LAST_MODE: 0x0240 [{:02x}, {:02x}, {:02x}] (active=0x{:02x} prev=0x{:02x} broadcast=0x{:02x})",
            active,
            prev,
            bcast,
            active,
            prev,
            bcast
        );
    } else if outcome.timed_out_waiting_last_mode {
        gl_log!(
            "VIP_SET_LAST_MODE: skipped (0x0242 timeout after {}ms)",
            TAU_LAST_MODE_WAIT_TIMEOUT_MS
        );
    } else {
        gl_log!(
            "VIP_SET_LAST_MODE: skipped (last_active_src already 0x{:02x} CARPLAY)",
            tuner::LAST_MODE_SRC_CARPLAY
        );
    }
}

/// Active Bose/TAU hardware volume-group mode managed by [`TauAudioStreamRouter`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum TauActiveAudioMode {
    /// Base `CMUMEDIA` (`0x10`), no NAVI interrupt (Entertainment `VOLUME_ID`).
    #[default]
    Media,
    /// Base `CMUMEDIA` (`0x10`) + active NAVI interrupt (`0x0187 [a0, 4d, 03, 01]`, `VOLUME_NAVI_ID`).
    Navigation,
    /// Base `RINGTONE_PROMPT` (`0x18`, Siri/Alerts via `0x01b4`, `VOLUME_RINGTONE_ID`).
    Siri,
    /// Base `BTHF` (`0x13`, Phone Call via `0x01b4`, `VOLUME_BTHF_ID`).
    Call,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TauStreamTransition {
    from: TauActiveAudioMode,
    to: TauActiveAudioMode,
    frames_queued: usize,
    demand: CarPlayAudioDemand,
}

/// Strict Stock Mazda 74.00.324A Bose/TAU hardware per-stream source/interrupt router
/// (`audioMgr_ControlLogic_JCI.lua` + `libjcimod_am.so::VBS_AM_SourceSelect_svc`).
///
/// Gated strictly AFTER [`TauRouteGate`] finishes initial `CMUMEDIA` (`0x10`) routing.
/// Priority: `Call (BTHF 0x13) > Siri (RINGTONE_PROMPT 0x18) > Nav (NAVI interrupt) > Media (CMUMEDIA 0x10)`.
/// When CarPlay disconnects (`demand.connected == false`), unconditionally unwinds back to `Media`.
#[derive(Debug, Default)]
struct TauAudioStreamRouter {
    current: TauActiveAudioMode,
}

impl TauAudioStreamRouter {
    fn desired_mode(&self, demand: CarPlayAudioDemand) -> TauActiveAudioMode {
        if !demand.connected {
            return TauActiveAudioMode::Media;
        }
        if demand.call_active {
            TauActiveAudioMode::Call
        } else if demand.speech_active {
            TauActiveAudioMode::Siri
        } else if demand.nav_active {
            TauActiveAudioMode::Navigation
        } else if demand.hud_hold_active && self.current != TauActiveAudioMode::Media {
            // Keep Bose/TAU latched on Navigation/Siri/Call while the Volume HUD slider is still
            // open (~3 s) even after a short voice prompt finishes, so volume turns and Music mute
            // stay continuously locked on that stream until the slider dismisses.
            self.current
        } else {
            TauActiveAudioMode::Media
        }
    }

    fn sync(
        &mut self,
        state: &mut vip::VipLinkState,
        cmumedia_routed: bool,
        demand: CarPlayAudioDemand,
    ) -> Option<TauStreamTransition> {
        if !cmumedia_routed {
            return None;
        }
        let target = self.desired_mode(demand);
        if target == self.current {
            return None;
        }

        let from = self.current;
        let mut frames_queued = 0usize;
        let mut push = |msg: vip::VipMessage| {
            state.enqueue(msg);
            frames_queued += 1;
        };

        match (from, target) {
            (TauActiveAudioMode::Media, TauActiveAudioMode::Navigation) => {
                push(tuner::encode_navi_interrupt_on_cmd());
            }
            (TauActiveAudioMode::Navigation, TauActiveAudioMode::Media) => {
                push(tuner::encode_navi_interrupt_off_cmd());
            }
            (TauActiveAudioMode::Media, TauActiveAudioMode::Siri) => {
                push(tuner::encode_ringtone_prompt_cmd(true));
            }
            (TauActiveAudioMode::Siri, TauActiveAudioMode::Media) => {
                push(tuner::encode_ringtone_prompt_cmd(false));
            }
            (TauActiveAudioMode::Media, TauActiveAudioMode::Call) => {
                push(tuner::encode_bthf_source_cmd(true));
            }
            (TauActiveAudioMode::Call, TauActiveAudioMode::Media) => {
                push(tuner::encode_bthf_source_cmd(false));
            }
            (TauActiveAudioMode::Navigation, TauActiveAudioMode::Siri) => {
                // Exit NAVI interrupt cleanly BEFORE switching TAU base source to RINGTONE_PROMPT.
                push(tuner::encode_navi_interrupt_off_cmd());
                push(tuner::encode_ringtone_prompt_cmd(true));
            }
            (TauActiveAudioMode::Navigation, TauActiveAudioMode::Call) => {
                // Exit NAVI interrupt cleanly BEFORE switching TAU base source to BTHF.
                push(tuner::encode_navi_interrupt_off_cmd());
                push(tuner::encode_bthf_source_cmd(true));
            }
            (TauActiveAudioMode::Siri, TauActiveAudioMode::Navigation) => {
                // Return to CMUMEDIA first, then re-arm NAVI interrupt while AltAudio is still active.
                push(tuner::encode_ringtone_prompt_cmd(false));
                push(tuner::encode_navi_interrupt_on_cmd());
            }
            (TauActiveAudioMode::Call, TauActiveAudioMode::Navigation) => {
                // Return to CMUMEDIA first, then re-arm NAVI interrupt while AltAudio is still active.
                push(tuner::encode_bthf_source_cmd(false));
                push(tuner::encode_navi_interrupt_on_cmd());
            }
            (TauActiveAudioMode::Siri, TauActiveAudioMode::Call) => {
                push(tuner::encode_source_select_cmd(
                    tuner::AUDIO_SRC_BTHF,
                    tuner::AUDIO_SRC_RINGTONE_PROMPT,
                ));
            }
            (TauActiveAudioMode::Call, TauActiveAudioMode::Siri) => {
                push(tuner::encode_source_select_cmd(
                    tuner::AUDIO_SRC_RINGTONE_PROMPT,
                    tuner::AUDIO_SRC_BTHF,
                ));
            }
            (TauActiveAudioMode::Media, TauActiveAudioMode::Media)
            | (TauActiveAudioMode::Navigation, TauActiveAudioMode::Navigation)
            | (TauActiveAudioMode::Siri, TauActiveAudioMode::Siri)
            | (TauActiveAudioMode::Call, TauActiveAudioMode::Call) => {}
        }

        self.current = target;
        Some(TauStreamTransition {
            from,
            to: target,
            frames_queued,
            demand,
        })
    }
}

fn effective_tau_audio_demand(allow_audio_route: bool, raw_bits: u8) -> CarPlayAudioDemand {
    if allow_audio_route {
        CarPlayAudioDemand::decode_u8(raw_bits)
    } else {
        CarPlayAudioDemand::default()
    }
}

fn log_tau_stream_transition(tr: TauStreamTransition) {
    gl_log!(
        "VIP_TAU_AUDIO_STREAM: {:?} -> {:?} (frames={} connected={} call={} speech={} nav={} hud_hold={})",
        tr.from,
        tr.to,
        tr.frames_queued,
        tr.demand.connected,
        tr.demand.call_active,
        tr.demand.speech_active,
        tr.demand.nav_active,
        tr.demand.hud_hold_active
    );
}

fn drain_persist_quiesce_reports(persist_rt: &PersistRuntime) {
    while let Some(rep) = persist_rt.poll_quiesce_report() {
        gl_log!(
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
            gl_warn!("GREENLIGHT_PERSIST_QUIESCE_WARN: {w}");
        }
    }
}

/// Enqueue a high-priority power-lifecycle UI event (`PowerAccChanged` / `PowerShutdownRequested`),
/// evicting an older non-power entry if the bounded queue is full so ACC-OFF exhale is never lost.
fn push_urgent_ui_event(ui_events: &Mutex<VecDeque<UiEvent>>, ev: UiEvent) {
    if let Ok(mut uq) = ui_events.lock() {
        if uq.len() >= 128 {
            let _ = uq.pop_front();
        }
        uq.push_back(ev);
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
        gl_log!("VIP_POSTDRIVE_ACC_OFF -> spawned non-blocking <=250ms GL_DATA quiesce worker!");
    }
    if eff.resume_storage && args.persist_rt.trigger_acc_on_resume() {
        gl_log!("VIP_POSTDRIVE_ACC_ON -> queued GL_DATA resume_writable()");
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
    // Issue #58: If the display is still visibly awake when Safe_Shutdown fires, trigger and wait
    // <= 260 ms for BOTH the 220 ms Kodo Horizon Exhale + 240 ms LVDS backlight ramp to reach 0
    // AND storage quiesce to finish, kicking DO_WDI every 20 ms!
    let wait_for_exhale = !args.postdrive_darkened.load(Ordering::Acquire)
        && args.desired_brightness.load(Ordering::Acquire) > 0;
    if wait_for_exhale {
        push_urgent_ui_event(&args.ui_events, UiEvent::PowerShutdownRequested);
    }
    let q_wait_t0 = Instant::now();
    let max_wait = Duration::from_millis(300);
    let exhale_cap = Duration::from_millis(260);
    while q_wait_t0.elapsed() < max_wait {
        let quiesce_done = args.persist_rt.is_quiesce_idle();
        let exhale_done = !wait_for_exhale
            || args.desired_brightness.load(Ordering::Acquire) == 0
            || q_wait_t0.elapsed() >= exhale_cap;
        if quiesce_done && exhale_done {
            break;
        }
        io.wdi.kick_if_due(&args.telemetry);
        thread::sleep(Duration::from_millis(20));
    }
    drain_persist_quiesce_reports(&args.persist_rt);
    gl_log!(
        "VIP_SAFE_SHUTDOWN_TRIGGERED ({reason_label} safe_shutdown={} acc_off={} wait_ms={}) -> sending powerdown sequence!",
        io.state.safe_shutdown_seen,
        io.state.acc_off_seen,
        q_wait_t0.elapsed().as_millis()
    );
    io.state.set_desired_cam_pwr_en(Some(false));
    io.state
        .enqueue(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, false));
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
    gl_log!("VIP_POWERDOWN_ACKED -> syncing and halting for 0.001A sleep!");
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

/// Apply a debounced VIP VehicleBus Reverse edge (`0x0118` / `0x00c0` after 180 ms entry filter)
/// to [`DualSourceReverse`], CarPlay HID lockout, lifecycle telemetry, `/run/greenlight/reverse-active`,
/// and [`CameraPowerPolicy`].
#[allow(clippy::too_many_arguments)]
fn apply_debounced_vip_reverse_edge(
    engaged: bool,
    now_ms: u64,
    state: &mut vip::VipLinkState,
    args: &VipThreadArgs,
    direct_hid_sock: Option<&UdpSocket>,
    vip_rec: &FlightEmitter,
    last_lc_rev: &mut bool,
    cam_pwr_policy: &mut CameraPowerPolicy,
    last_cam_pwr_en: &mut Option<bool>,
    cam_edge_powerdown: bool,
) {
    if args.dual_rev.update_vip(engaged) {
        sync_carplay_hid_live(
            false,
            &args.dual_rev,
            &args.carplay_flag,
            &args.carplay_hid,
            direct_hid_sock,
            vip_rec,
        );
    }
    let rev_edge = args.dual_rev.is_effective_reverse();
    if let Ok(mut lc) = args.lifecycle.lock() {
        lc.telemetry_mut().reverse_active = rev_edge;
    }
    if rev_edge != *last_lc_rev {
        *last_lc_rev = rev_edge;
        if let Err(e) =
            write_reverse_active_marker(Path::new(REVERSE_ACTIVE_MARKER_PATH), rev_edge)
        {
            gl_warn!("VIP_REVERSE_MARKER_WARN: {e}");
        }
    }
    let cam_edge_spd = state.wheel_speed_kph_x10();
    if let Some((en, reason)) = sync_camera_power_policy(
        state,
        cam_pwr_policy,
        CameraPowerInputs {
            now_ms,
            reverse_active: rev_edge,
            powerdown_or_sleep: cam_edge_powerdown,
            camera_detected_now: args.camera_detected.load(Ordering::Acquire),
            speed_kph_x10: cam_edge_spd,
        },
        last_cam_pwr_en,
    ) {
        gl_log!("VIP_CAM_PWR_EN: enabled={en} reason={reason} (0x004b queued on vip edge)");
    }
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
                    gl_warn!("VIP_LOOP_ERR: {e}");
                }
            }
            Err(e) => gl_warn!("VIP_OPEN_ERR: {e}"),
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
                    gl_log!(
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
                Err(e) => gl_warn!("VIP_ATOD_CALIBRATION_ERR: {e} (pre-wake fails closed)"),
            }
        }
        if let Some(ref rule_path) = args.prewake_cfg.door_unlock_rule_path {
            match load_door_unlock_rule_file(rule_path) {
                Ok(rule) => {
                    state.set_door_unlock_rule(Some(rule));
                    gl_log!(
                        "VIP_DOOR_UNLOCK_RULE_LOADED: path={} msg_id=0x{:04x} offset={} mask=0x{:02x}",
                        rule_path.display(),
                        rule.msg_id,
                        rule.byte_offset,
                        rule.mask
                    );
                }
                Err(e) => gl_warn!("VIP_DOOR_UNLOCK_RULE_ERR: {e}"),
            }
        }
    }
    state.enqueue_startup_handshake();
    let mut cam_pwr_policy = CameraPowerPolicy::new();
    let mut last_cam_pwr_en: Option<bool> = None;
    let mut vip_rev_debouncer = VipReverseDebouncer::default();
    let init_rev_now = args.dual_rev.is_effective_reverse();
    if let Ok(mut lc) = args.lifecycle.lock() {
        let t = lc.telemetry_mut();
        t.reverse_active = init_rev_now;
        t.acc_on = !args.seed_vip_acc_off && args.prewake_init_acc_on;
    }
    let mut last_lc_rev = init_rev_now;
    let mut last_gpio_edges = args.dual_rev.gpio_edges();
    let mut frame_logger =
        VipFrameLogger::new(PathBuf::from(VIP_FRAME_LOG_PATH), VIP_FRAME_LOG_ROTATE_BYTES);
    let mut tau_status_poll_queued = false;
    let mut tau_route_gate = TauRouteGate::default();
    let mut tau_stream_router = TauAudioStreamRouter::default();
    let mut vehicle_can_seen = false;
    let mut pending_tx_id_for_ack: Option<u16> = None;
    let mut bose_amp_logged = false;
    let mut last_mode_logged = false;
    if let Err(e) =
        write_reverse_active_marker(Path::new(REVERSE_ACTIVE_MARKER_PATH), init_rev_now)
    {
        gl_warn!("VIP_REVERSE_MARKER_WARN: {e}");
    }
    frame_logger.record_gpio43_edge(
        0,
        init_rev_now,
        args.dual_rev.is_hardware_reverse(),
        last_gpio_edges,
    );
    let init_cam_powerdown =
        state.acc_off_seen || state.safe_shutdown_seen || !args.prewake_init_acc_on;
    let init_cam_spd = state.wheel_speed_kph_x10();
    if let Some((en, reason)) = sync_camera_power_policy(
        &mut state,
        &mut cam_pwr_policy,
        CameraPowerInputs {
            now_ms: 0,
            reverse_active: init_rev_now,
            powerdown_or_sleep: init_cam_powerdown,
            camera_detected_now: args.camera_detected.load(Ordering::Acquire),
            speed_kph_x10: init_cam_spd,
        },
        &mut last_cam_pwr_en,
    ) {
        gl_log!("VIP_CAM_PWR_EN: enabled={en} reason={reason} (0x004b queued at startup)");
    }

    let mut last_postdrive_rev = args.dual_rev.is_hardware_reverse();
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
        gl_log!(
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
    let mut first_alive_logged = false;
    let mut vip_rx_filter = VipRxStdoutFilter::from_env();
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
                    gl_log!(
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
                Err(e) => gl_warn!(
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
        gl_log!(
            "VIP_ATOD_POLL_ENABLED: msg_id=0x{:04x} payload={:02x?} interval_ms={}",
            poll_cfg.msg_id,
            poll_cfg.payload_bytes(),
            poll_cfg.interval_ms
        );
    }

    gl_log!(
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
        let tau_audio_allowed = !args.prewake_bridge.is_audio_muted();
        if let Some(outcome) = maybe_queue_cmumedia_route(
            &mut state,
            None,
            false,
            tau_status_poll_queued,
            tau_audio_allowed,
            started.elapsed().as_millis() as u64,
            &mut tau_route_gate,
        ) {
            log_tau_route_outcome(outcome);
        }
        if let Some(tr) = tau_stream_router.sync(
            &mut state,
            tau_route_gate.routed,
            effective_tau_audio_demand(
                tau_audio_allowed,
                args.carplay_audio_demand.load(Ordering::Acquire),
            ),
        ) {
            log_tau_stream_transition(tr);
        }

        wdi.kick_if_due(&args.telemetry);
        let loop_rev_now = args.dual_rev.is_effective_reverse();
        let cur_gpio_edges = args.dual_rev.gpio_edges();
        if cur_gpio_edges != last_gpio_edges {
            last_gpio_edges = cur_gpio_edges;
            frame_logger.record_gpio43_edge(
                started.elapsed().as_millis() as u64,
                loop_rev_now,
                args.dual_rev.is_hardware_reverse(),
                cur_gpio_edges,
            );
        }
        if loop_rev_now != last_lc_rev {
            last_lc_rev = loop_rev_now;
            if let Ok(mut lc) = args.lifecycle.lock() {
                lc.telemetry_mut().reverse_active = loop_rev_now;
            }
            if let Err(e) =
                write_reverse_active_marker(Path::new(REVERSE_ACTIVE_MARKER_PATH), loop_rev_now)
            {
                gl_warn!("VIP_REVERSE_MARKER_WARN: {e}");
            }
        }
        let cam_loop_now_ms = started.elapsed().as_millis() as u64;
        let cam_loop_powerdown = state.acc_off_seen
            || state.safe_shutdown_seen
            || (args.prewake_cfg.enabled && !power_arbiter.ever_saw_acc_on())
            || postdrive_rt
                .as_ref()
                .is_some_and(PostDriveRuntime::is_acc_off_active);
        let cam_detected_now = args.camera_detected.load(Ordering::Acquire);
        let cam_spd_x10 = state.wheel_speed_kph_x10();
        if let Some((en, reason)) = sync_camera_power_policy(
            &mut state,
            &mut cam_pwr_policy,
            CameraPowerInputs {
                now_ms: cam_loop_now_ms,
                reverse_active: loop_rev_now,
                powerdown_or_sleep: cam_loop_powerdown,
                camera_detected_now: cam_detected_now,
                speed_kph_x10: cam_spd_x10,
            },
            &mut last_cam_pwr_en,
        ) {
            gl_log!(
                "VIP_CAM_PWR_EN: enabled={en} reason={reason} det={cam_detected_now} spd_x10={cam_spd_x10:?} (0x004b queued)"
            );
        }
        drain_persist_quiesce_reports(&args.persist_rt);
        if let Some(ref mut pd) = postdrive_rt
            && pd.is_quiescing_storage()
            && args.persist_rt.is_quiesce_idle()
        {
            let now_ms = started.elapsed().as_millis() as u64;
            let rev_now =
                args.dual_rev.is_hardware_reverse() || vip_rev_debouncer.raw_engaged();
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

        let irq_wait_ms = if vip_rev_debouncer.is_pending_entry() {
            20
        } else {
            50
        };
        let got_irq = if initial_pending {
            initial_pending = false;
            true
        } else {
            bus.wait_irq(irq_wait_ms)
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

            let ts_ms = started.elapsed().as_millis() as u64;
            let prev_pending_tx = pending_tx_id_for_ack;
            if sent_data {
                pending_tx_id_for_ack = Some(u16::from_le_bytes([tx[0], tx[1]]));
            } else if matches!(decoded, vip::RxFrame::Ack | vip::RxFrame::Nack) {
                pending_tx_id_for_ack = None;
            }
            let rx_msg_id = match &decoded {
                vip::RxFrame::Data(msg) => {
                    if (0x0100..=0x01ff).contains(&msg.msg_id) && msg.msg_id != 0x0175 {
                        vehicle_can_seen = true;
                    }
                    Some(msg.msg_id)
                }
                _ => None,
            };
            let vbs_ready_acked_on_vehicle = vehicle_can_seen
                && matches!(decoded, vip::RxFrame::Ack)
                && prev_pending_tx == Some(vip::MSG_VBS_READY);

            let logged_rx =
                frame_logger.record_spi_exchange(ts_ms, &tx, sent_data, &decoded, &events);
            if matches!(decoded, vip::RxFrame::Nack) {
                gl_warn!("VIP_RX_NACK: total_nacks={}", state.rx_nacks);
            }
            if maybe_queue_initial_vbs_and_tau_probe(
                &mut state,
                ts_ms,
                &mut tau_status_poll_queued,
            ) {
                gl_log!(
                    "VIP_VBS_TAU_PROBE_QUEUED: 0x0144 [01] + 0x01d5 [95, 01] + 0x0241 [ff]"
                );
            }
            if !bose_amp_logged
                && let Some(amp1) = state.amp_status_1()
            {
                bose_amp_logged = true;
                gl_log!(
                    "VIP_AMP_STATUS_1: bose={} amp_type={:?} audio_pilot={:?} centerpoint={:?}",
                    amp1.is_bose(),
                    amp1.amp_type,
                    amp1.audio_pilot,
                    amp1.centerpoint
                );
            }
            if !last_mode_logged
                && let Some(lm) = state.last_mode_status()
            {
                last_mode_logged = true;
                gl_log!(
                    "VIP_LAST_MODE_STATUS: ent_mute=0x{:02x} (muted={:?}) active=0x{:02x} prev=0x{:02x} broadcast=0x{:02x} current=0x{:02x} cd=0x{:02x}/0x{:02x} aux=0x{:02x}",
                    lm.entertainment_mute_raw,
                    lm.entertainment_muted(),
                    lm.last_active_src,
                    lm.last_prev_src,
                    lm.last_broadcast_src,
                    lm.current_src,
                    lm.cd_status,
                    lm.cd_disk_type,
                    lm.aux_status
                );
            }
            let tau_audio_allowed = !args.prewake_bridge.is_audio_muted();
            if let Some(outcome) = maybe_queue_cmumedia_route(
                &mut state,
                rx_msg_id,
                vbs_ready_acked_on_vehicle,
                tau_status_poll_queued,
                tau_audio_allowed,
                ts_ms,
                &mut tau_route_gate,
            ) {
                log_tau_route_outcome(outcome);
            }
            if let Some(tr) = tau_stream_router.sync(
                &mut state,
                tau_route_gate.routed,
                effective_tau_audio_demand(
                    tau_audio_allowed,
                    args.carplay_audio_demand.load(Ordering::Acquire),
                ),
            ) {
                log_tau_stream_transition(tr);
            }

            if let vip::RxFrame::Data(ref msg) = decoded {
                if msg.msg_id == vip::MSG_HB_REQ {
                    if vip_rx_filter.decide(msg.msg_id, false) == VipRxLogDecision::LogRaw {
                        gl_log!("VIP_HB_REQ: count={} -> queued 0x0030!", state.hb_requests);
                    }
                } else if !is_noisy_continuous_can_id(msg.msg_id)
                    && let Some((unmapped, suppressed)) = logged_rx
                {
                    match vip_rx_filter.decide(msg.msg_id, unmapped) {
                        VipRxLogDecision::Suppress => {}
                        VipRxLogDecision::LogFirstUnknown => {
                            gl_log!(
                                "VIP_RX_UNKNOWN_FIRST: id=0x{:04x} len={} data={:02x?}",
                                msg.msg_id,
                                msg.payload.len(),
                                msg.payload
                            );
                        }
                        VipRxLogDecision::LogRaw => {
                            if unmapped {
                                gl_log!(
                                    "VIP_RX: id=0x{:04x} len={} data={:02x?} unmapped=1",
                                    msg.msg_id,
                                    msg.payload.len(),
                                    msg.payload
                                );
                            } else if suppressed > 0 {
                                gl_log!(
                                    "VIP_RX: id=0x{:04x} len={} data={:02x?} suppressed={suppressed}",
                                    msg.msg_id,
                                    msg.payload.len(),
                                    msg.payload
                                );
                            } else {
                                gl_log!(
                                    "VIP_RX: id=0x{:04x} len={} data={:02x?}",
                                    msg.msg_id,
                                    msg.payload.len(),
                                    msg.payload
                                );
                            }
                        }
                    }
                }
            }

            for ev in &events {
                gl_log!("HAL_EVENT: {:?}", ev);
                let postdrive_acc_off_active = postdrive_rt
                    .as_ref()
                    .is_some_and(PostDriveRuntime::is_acc_off_active);
                let routing = power_arbiter.route_vip_event(ev, postdrive_acc_off_active);
                match ev {
                    CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                        let rev_now_ms = started.elapsed().as_millis() as u64;
                        let was_pending = vip_rev_debouncer.is_pending_entry();
                        if let Some(debounced) = vip_rev_debouncer.on_raw_change(*engaged, rev_now_ms)
                        {
                            let cam_edge_powerdown = state.acc_off_seen
                                || state.safe_shutdown_seen
                                || (args.prewake_cfg.enabled && !power_arbiter.ever_saw_acc_on())
                                || postdrive_acc_off_active;
                            apply_debounced_vip_reverse_edge(
                                debounced,
                                rev_now_ms,
                                &mut state,
                                args,
                                direct_hid_sock,
                                vip_rec,
                                &mut last_lc_rev,
                                &mut cam_pwr_policy,
                                &mut last_cam_pwr_en,
                                cam_edge_powerdown,
                            );
                        } else if was_pending && !*engaged {
                            gl_log!(
                                "VIP_REVERSE_GLITCH_FILTERED: raw 0x0118/0x00c0 dropped before {}ms debounce",
                                VIP_REVERSE_ENTRY_DEBOUNCE_MS
                            );
                        }
                    }
                    CarEvent::Power(PowerEvent::AccChanged { on }) => {
                        push_urgent_ui_event(&args.ui_events, UiEvent::PowerAccChanged(*on));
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
                                    gl_log!("VIP_ACC_ON -> queued GL_DATA resume_writable()");
                                }
                            } else if args.persist_rt.trigger_acc_off_quiesce() {
                                gl_log!(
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
                            gl_log!("VIP_IGN_RUN -> queued GL_DATA resume_writable()");
                        }
                    }
                    CarEvent::Power(PowerEvent::ShutdownRequested { .. }) => {
                        push_urgent_ui_event(&args.ui_events, UiEvent::PowerShutdownRequested);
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
                            gl_log!(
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
                    CarEvent::Audio(AudioEvent::VolumeChanged {
                        level,
                        max,
                        muted,
                        stream,
                    }) => {
                        if let Ok(mut aq) = args.amp_volume_events.lock()
                            && aq.len() < 64
                        {
                            aq.push_back(ExternalAmpVolumeEvent {
                                level: *level,
                                max: *max,
                                muted: *muted,
                                stream: *stream,
                            });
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
                                        gl_log!("GREENLIGHT_INCAR_BOOKMARK: hold_{key:?}");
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
                    let rev_now = args.dual_rev.is_hardware_reverse();
                    let rev_sleep_guard = rev_now || vip_rev_debouncer.raw_engaged();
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
                            rev_sleep_guard,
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
                            rev_sleep_guard,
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

        // Advance the 180 ms VIP 0x0118/0x00c0 Reverse entry debounce timer even when VIP SPI is idle.
        let tick_rev_now_ms = started.elapsed().as_millis() as u64;
        if let Some(debounced) = vip_rev_debouncer.tick(tick_rev_now_ms) {
            gl_log!(
                "VIP_REVERSE_DEBOUNCED_ENGAGE: engaged={debounced} after {}ms",
                VIP_REVERSE_ENTRY_DEBOUNCE_MS
            );
            let cam_tick_powerdown = state.acc_off_seen
                || state.safe_shutdown_seen
                || (args.prewake_cfg.enabled && !power_arbiter.ever_saw_acc_on())
                || postdrive_rt
                    .as_ref()
                    .is_some_and(PostDriveRuntime::is_acc_off_active);
            apply_debounced_vip_reverse_edge(
                debounced,
                tick_rev_now_ms,
                &mut state,
                args,
                direct_hid_sock,
                vip_rec,
                &mut last_lc_rev,
                &mut cam_pwr_policy,
                &mut last_cam_pwr_en,
                cam_tick_powerdown,
            );
        }

        // Advance the 600 ms 0x0242 fallback timer even when VIP goes idle after 0x0144.
        let tau_audio_allowed = !args.prewake_bridge.is_audio_muted();
        if let Some(outcome) = maybe_queue_cmumedia_route(
            &mut state,
            None,
            false,
            tau_status_poll_queued,
            tau_audio_allowed,
            started.elapsed().as_millis() as u64,
            &mut tau_route_gate,
        ) {
            log_tau_route_outcome(outcome);
        }
        if let Some(tr) = tau_stream_router.sync(
            &mut state,
            tau_route_gate.routed,
            effective_tau_audio_demand(
                tau_audio_allowed,
                args.carplay_audio_demand.load(Ordering::Acquire),
            ),
        ) {
            log_tau_stream_transition(tr);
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

            let rev_now = args.dual_rev.is_hardware_reverse();
            let rev_sleep_guard = rev_now || vip_rev_debouncer.raw_engaged();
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
                    rev_sleep_guard,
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
                    rev_sleep_guard,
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
            if maybe_sleep_for_postdrive(
                &mut io,
                args,
                pd,
                &tick_eff,
                "postdrive_tick",
                rev_sleep_guard,
            ) {
                return Ok(());
            }
        }

        // FMVSS 111: Never execute Safe_Shutdown / ACC-OFF / PreWake powerdown while Reverse is
        // engaged (including fail-closed inhibit while raw VIP 0x0118/0x00c0 is mid-debounce)!
        let rev_now = args.dual_rev.is_hardware_reverse() || vip_rev_debouncer.raw_engaged();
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

        let alive_cadence = if first_alive_logged {
            Duration::from_millis(HEALTHY_SUMMARY_INTERVAL_MS)
        } else {
            Duration::from_secs(2)
        };
        if last_log.elapsed() >= alive_cadence {
            first_alive_logged = true;
            gl_log!(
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
    fn camera_power_policy_matches_stock_30s_detect_bench_shutoff_and_sys_hello() {
        // 1. Cold boot ACC-ON: immediate 0x004b='1' (matching Stock GpioChip.ko) AND MSG_SYS_HELLO
        //    preserves '1' with ZERO power glitch!
        let mut st = vip::VipLinkState::new();
        let mut pol = CameraPowerPolicy::new();
        let mut last = None;
        assert_eq!(
            sync_camera_power_policy(
                &mut st,
                &mut pol,
                CameraPowerInputs {
                    now_ms: 0,
                    reverse_active: false,
                    powerdown_or_sleep: false,
                    camera_detected_now: false,
                    speed_kph_x10: None,
                },
                &mut last,
            ),
            Some((true, "boot_detect_window"))
        );
        let (tx0, sd0) = st.next_tx_frame();
        assert_eq!(
            vip::decode_rx(&tx0),
            vip::RxFrame::Data(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, true))
        );
        let _ = st.on_rx_frame(&vip::FRAME_IDLE, sd0);
        let (_, sd_a) = st.next_tx_frame();
        let _ = st.on_rx_frame(&vip::FRAME_ACK, sd_a);

        // MSG_SYS_HELLO arriving during boot window MUST keep MSG_CAM_PWR_EN='1'!
        let hello = vip::VipMessage::empty(vip::MSG_SYS_HELLO).encode();
        let _ = st.on_rx_frame(&hello, false);
        let (_, ack_sd) = st.next_tx_frame();
        let _ = st.on_rx_frame(&vip::FRAME_IDLE, ack_sd);
        let mut replies = Vec::new();
        for _ in 0..3 {
            let (tx, sd) = st.next_tx_frame();
            if let vip::RxFrame::Data(m) = vip::decode_rx(&tx) {
                replies.push((m.msg_id, m.payload));
            }
            let _ = st.on_rx_frame(&vip::FRAME_IDLE, sd);
            let (_, sd2) = st.next_tx_frame();
            let _ = st.on_rx_frame(&vip::FRAME_ACK, sd2);
        }
        assert_eq!(
            replies,
            vec![
                (vip::MSG_SPI_COMM_READY, vec![]),
                (vip::MSG_MIC_PWR_EN, vec![b'1']),
                (vip::MSG_CAM_PWR_EN, vec![b'1']),
            ]
        );

        // 2. Bench CMU / no OEM camera: stays ON through 29,999 ms, drops cleanly to '0' at 30,000 ms!
        assert_eq!(
            sync_camera_power_policy(
                &mut st,
                &mut pol,
                CameraPowerInputs {
                    now_ms: 29_999,
                    ..Default::default()
                },
                &mut last,
            ),
            None
        );
        assert_eq!(
            sync_camera_power_policy(
                &mut st,
                &mut pol,
                CameraPowerInputs {
                    now_ms: 30_000,
                    ..Default::default()
                },
                &mut last,
            ),
            Some((false, "no_camera_detected"))
        );
        let (tx_off, _) = st.next_tx_frame();
        assert_eq!(
            vip::decode_rx(&tx_off),
            vip::RxFrame::Data(vip::VipMessage::ascii_bool(vip::MSG_CAM_PWR_EN, false))
        );

        // Reverse on bench STILL forces 0x004b='1' immediately, then returns '0' on exit!
        assert_eq!(
            sync_camera_power_policy(
                &mut st,
                &mut pol,
                CameraPowerInputs {
                    now_ms: 35_000,
                    reverse_active: true,
                    ..Default::default()
                },
                &mut last,
            ),
            Some((true, "reverse"))
        );
        assert_eq!(
            sync_camera_power_policy(
                &mut st,
                &mut pol,
                CameraPowerInputs {
                    now_ms: 40_000,
                    reverse_active: false,
                    ..Default::default()
                },
                &mut last,
            ),
            Some((false, "no_camera_detected"))
        );
    }

    #[test]
    fn camera_power_policy_oem_speed_hysteresis_post_reverse_cooldown_and_acc_off() {
        let mut pol = CameraPowerPolicy::new();

        // Boot -> OEM camera detected at t=1.1s -> stays ON after 30s window while stationary/slow
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 0,
                ..Default::default()
            }),
            (true, "boot_detect_window")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 1_100,
                camera_detected_now: true,
                speed_kph_x10: Some(0),
                ..Default::default()
            }),
            (true, "boot_detect_window")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 31_000,
                speed_kph_x10: Some(149), // 14.9 km/h < 15.0
                ..Default::default()
            }),
            (true, "low_speed_prewarm")
        );

        // Accelerate to 20.0 km/h (200): stays ON for 9,999 ms
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 40_000,
                speed_kph_x10: Some(200),
                ..Default::default()
            }),
            (true, "highway_hold_wait")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 49_999,
                speed_kph_x10: Some(250),
                ..Default::default()
            }),
            (true, "highway_hold_wait")
        );

        // Brief dip into 15..20 km/h hysteresis band (18.5 km/h) resets the 10s hold timer!
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 50_000,
                speed_kph_x10: Some(185),
                ..Default::default()
            }),
            (true, "hysteresis_hold_on")
        );

        // Back >= 20.0 km/h at t=51,000 -> requires full 10s (until 61,000) to drop OFF!
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 51_000,
                speed_kph_x10: Some(220),
                ..Default::default()
            }),
            (true, "highway_hold_wait")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 60_999,
                speed_kph_x10: Some(650),
                ..Default::default()
            }),
            (true, "highway_hold_wait")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 61_000,
                speed_kph_x10: Some(650),
                ..Default::default()
            }),
            (false, "highway_shutoff")
        );

        // Decelerating into 15..20 km/h deadband (16.0 km/h) keeps OFF (no stop-and-go chatter!)
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 80_000,
                speed_kph_x10: Some(160),
                ..Default::default()
            }),
            (false, "hysteresis_hold_off")
        );
        // Dropping below 15.0 km/h (14.9 km/h) immediately pre-warms camera ON!
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 81_000,
                speed_kph_x10: Some(149),
                ..Default::default()
            }),
            (true, "low_speed_prewarm")
        );

        // Highway shutoff -> sudden Reverse override -> immediate ON!
        let _ = pol.evaluate(CameraPowerInputs {
            now_ms: 100_000,
            speed_kph_x10: Some(300),
            ..Default::default()
        });
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 110_000,
                speed_kph_x10: Some(300),
                ..Default::default()
            }),
            (false, "highway_shutoff")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 111_000,
                reverse_active: true,
                speed_kph_x10: Some(0),
                ..Default::default()
            }),
            (true, "reverse")
        );

        // Exiting Reverse at 120,000 holds ON for full 30s cooldown (even at 22 km/h!), then
        // begins 10s highway hold after 150,000.
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 120_000,
                reverse_active: false,
                speed_kph_x10: Some(220),
                ..Default::default()
            }),
            (true, "post_reverse_cooldown")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 149_999,
                reverse_active: false,
                speed_kph_x10: Some(220),
                ..Default::default()
            }),
            (true, "post_reverse_cooldown")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 150_000,
                reverse_active: false,
                speed_kph_x10: Some(220),
                ..Default::default()
            }),
            (true, "highway_hold_wait")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 160_000,
                reverse_active: false,
                speed_kph_x10: Some(220),
                ..Default::default()
            }),
            (false, "highway_shutoff")
        );

        // ACC-OFF / Sleep: IMMEDIATELY '0' even when stationary / pre-warming!
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 170_000,
                speed_kph_x10: Some(0),
                ..Default::default()
            }),
            (true, "low_speed_prewarm")
        );
        assert_eq!(
            pol.evaluate(CameraPowerInputs {
                now_ms: 171_000,
                powerdown_or_sleep: true,
                speed_kph_x10: Some(0),
                ..Default::default()
            }),
            (false, "acc_off_or_sleep")
        );

        // Pre-Wake (boots ACC-OFF -> ACC-ON at 40s): gets full 30s detection window at 40s..70s!
        let mut pw_pol = CameraPowerPolicy::new();
        assert_eq!(
            pw_pol.evaluate(CameraPowerInputs {
                now_ms: 0,
                powerdown_or_sleep: true,
                ..Default::default()
            }),
            (false, "acc_off_or_sleep")
        );
        assert_eq!(
            pw_pol.evaluate(CameraPowerInputs {
                now_ms: 40_000,
                powerdown_or_sleep: false,
                ..Default::default()
            }),
            (true, "boot_detect_window")
        );
        assert_eq!(
            pw_pol.evaluate(CameraPowerInputs {
                now_ms: 69_999,
                powerdown_or_sleep: false,
                ..Default::default()
            }),
            (true, "boot_detect_window")
        );
        assert_eq!(
            pw_pol.evaluate(CameraPowerInputs {
                now_ms: 70_000,
                powerdown_or_sleep: false,
                ..Default::default()
            }),
            (false, "no_camera_detected")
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

    #[test]
    fn vip_frame_logger_throttles_continuous_can_logs_all_tx_rx_unmapped_and_rotates() {
        let dir = std::env::temp_dir().join(format!(
            "greenlight-vip-frame-log-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let log_path = dir.join("greenlight-vip-frames.jsonl");
        let prev_path = dir.join("greenlight-vip-frames.jsonl.prev");

        let mut logger = VipFrameLogger::new(log_path.clone(), 680);

        // 1. TX data frame (0x01d5 TAU poll) + simultaneous Idle + next IRQ Ack; also Nack & BadChecksum.
        let tx_poll = tuner::encode_tau_status_poll_cmd().encode();
        assert_eq!(
            logger.record_spi_exchange(100, &tx_poll, true, &vip::RxFrame::Idle, &[]),
            None
        );
        assert_eq!(
            logger.record_spi_exchange(110, &vip::FRAME_IDLE, false, &vip::RxFrame::Ack, &[]),
            None
        );
        let tx_hb = vip::VipMessage::empty(vip::MSG_HB_RESP).encode();
        assert_eq!(
            logger.record_spi_exchange(120, &tx_hb, true, &vip::RxFrame::Idle, &[]),
            None
        );
        assert_eq!(
            logger.record_spi_exchange(130, &vip::FRAME_IDLE, false, &vip::RxFrame::Nack, &[]),
            None
        );
        assert_eq!(
            logger.record_spi_exchange(
                140,
                &vip::FRAME_IDLE,
                false,
                &vip::RxFrame::BadChecksum { raw: [0xaa; 20] },
                &[]
            ),
            None
        );

        // 2. Continuous CAN 0x0100 obeys a hard <= 1 Hz cap (ignoring 1-LSB jitter within 1000 ms),
        // emitting again at >= 1000 ms with the suppressed frame count.
        let ws_a = vip::RxFrame::Data(vip::VipMessage {
            msg_id: vip::MSG_WHEEL_SPEED,
            payload: vec![0x00, 0x00, 0x00, 0x00],
        });
        let ws_b = vip::RxFrame::Data(vip::VipMessage {
            msg_id: vip::MSG_WHEEL_SPEED,
            payload: vec![0x01, 0x20, 0x00, 0x00],
        });
        assert_eq!(
            logger.record_spi_exchange(200, &vip::FRAME_IDLE, false, &ws_a, &[]),
            Some((true, 0))
        );
        assert_eq!(
            logger.record_spi_exchange(300, &vip::FRAME_IDLE, false, &ws_a, &[]),
            None
        );
        assert_eq!(
            logger.record_spi_exchange(450, &vip::FRAME_IDLE, false, &ws_b, &[]),
            None
        );
        assert_eq!(
            logger.record_spi_exchange(900, &vip::FRAME_IDLE, false, &ws_b, &[]),
            None
        );
        assert_eq!(
            logger.record_spi_exchange(1_250, &vip::FRAME_IDLE, false, &ws_b, &[]),
            Some((true, 3))
        );

        // 3. RX 0x0144 VBS Ready, TAU 0x0195, unmapped SW* press 0x009c, and GPIO43 edge ALWAYS log!
        let vbs_rx = vip::RxFrame::Data(vip::VipMessage {
            msg_id: vip::MSG_VBS_READY,
            payload: vec![0x01],
        });
        assert_eq!(
            logger.record_spi_exchange(1_490, &vip::FRAME_IDLE, false, &vbs_rx, &[]),
            Some((false, 0))
        );
        let sw_unmapped_rx = vip::RxFrame::Data(vip::VipMessage {
            msg_id: 0x009c,
            payload: vec![0x01],
        });
        assert_eq!(
            logger.record_spi_exchange(1_495, &vip::FRAME_IDLE, false, &sw_unmapped_rx, &[]),
            Some((true, 0))
        );
        let tau_rx = vip::RxFrame::Data(vip::VipMessage {
            msg_id: 0x0195,
            payload: vec![0x7f, 0x01, 0x02],
        });
        assert_eq!(
            logger.record_spi_exchange(1_500, &vip::FRAME_IDLE, false, &tau_rx, &[]),
            Some((true, 0))
        );
        assert_eq!(
            logger.record_spi_exchange(1_505, &vip::FRAME_IDLE, false, &tau_rx, &[]),
            Some((true, 0))
        );
        logger.record_gpio43_edge(1_510, true, true, 1);

        // Verify rotation occurred cleanly and combined output contains TX, Ack, Nack, BadChecksum,
        // VBS 0x0144, unmapped SW* 0x009c, TAU 0x0195, and GPIO43!
        assert!(prev_path.exists(), "expected .prev rotation under small cap");
        let prev_txt = fs::read_to_string(&prev_path).unwrap();
        let cur_txt = fs::read_to_string(&log_path).unwrap();
        let combined = format!("{prev_txt}{cur_txt}");
        assert!(combined.contains("\"dir\":\"TX\",\"msg_id\":\"0x01d5\",\"len\":2,\"hex\":\"9501\""));
        assert!(combined.contains("\"dir\":\"RX_CTRL\",\"rx\":\"Ack\",\"for_tx\":\"0x01d5\""));
        assert!(combined.contains("\"dir\":\"RX_CTRL\",\"rx\":\"Nack\",\"for_tx\":\"0x0030\""));
        assert!(combined.contains("\"dir\":\"RX_CTRL\",\"rx\":\"BadChecksum\""));
        assert!(combined.contains("\"msg_id\":\"0x0144\",\"len\":1,\"hex\":\"01\",\"events\":0,\"unmapped\":false"));
        assert!(combined.contains("\"msg_id\":\"0x009c\",\"len\":1,\"hex\":\"01\",\"events\":0,\"unmapped\":true"));
        assert!(combined.contains("\"msg_id\":\"0x0195\",\"len\":3,\"hex\":\"7f0102\",\"events\":0,\"unmapped\":true"));
        assert!(combined.contains("\"dir\":\"GPIO43\",\"reverse\":true,\"hw_reverse\":true,\"edges\":1"));
        assert!(fs::metadata(&log_path).unwrap().len() <= 680);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn initial_vbs_ready_and_tau_status_poll_fire_once_after_vip_hello_without_mutating_audio() {
        let mut state = vip::VipLinkState::new();
        let mut queued = false;

        // Before VIP Hello or link readiness: does not queue anything.
        assert!(!maybe_queue_initial_vbs_and_tau_probe(
            &mut state,
            500,
            &mut queued
        ));
        assert_eq!(state.tx_queue_len(), 0);

        // Simulate VIP Hello (0x0002): queues 0x0160, 0x004a, 0x004b first, then ONE 0x0144 [01]
        // followed by ONE read-only 0x01d5 [95, 01].
        let hello = vip::VipMessage::empty(vip::MSG_SYS_HELLO).encode();
        let _ = state.on_rx_frame(&hello, false);
        assert!(maybe_queue_initial_vbs_and_tau_probe(
            &mut state,
            600,
            &mut queued
        ));
        assert!(!maybe_queue_initial_vbs_and_tau_probe(
            &mut state,
            5_000,
            &mut queued
        ));

        let mut sent_ids = Vec::new();
        let mut vbs_ready_payload = None;
        let mut tau_payload = None;
        let mut last_mode_req_payload = None;
        for _ in 0..20 {
            let (tx, sent_data) = state.next_tx_frame();
            if !sent_data {
                // First transfer after RxFrame::Data(MSG_SYS_HELLO) clocks out FRAME_ACK!
                let _ = state.on_rx_frame(&vip::FRAME_IDLE, false);
                if state.tx_queue_len() == 0 {
                    break;
                }
                continue;
            }
            let id = u16::from_le_bytes([tx[0], tx[1]]);
            let len = (tx[2] as usize).min(16);
            sent_ids.push(id);
            if id == vip::MSG_VBS_READY {
                vbs_ready_payload = Some(tx[3..3 + len].to_vec());
            } else if id == tuner::MSG_RADIO_TAU_STATUS_POLL {
                tau_payload = Some(tx[3..3 + len].to_vec());
            } else if id == tuner::MSG_AM_GET_LAST_MODE {
                last_mode_req_payload = Some(tx[3..3 + len].to_vec());
            }
            let _ = state.on_rx_frame(&vip::FRAME_IDLE, true);
            let _ = state.on_rx_frame(&vip::FRAME_ACK, false);
        }
        let comm_ready_pos = sent_ids
            .iter()
            .position(|&id| id == vip::MSG_SPI_COMM_READY)
            .expect("0x0160 SPI Comm Ready sent");
        let vbs_ready_pos = sent_ids
            .iter()
            .position(|&id| id == vip::MSG_VBS_READY)
            .expect("0x0144 VBS Ready sent");
        let tau_poll_pos = sent_ids
            .iter()
            .position(|&id| id == tuner::MSG_RADIO_TAU_STATUS_POLL)
            .expect("0x01d5 TAU poll sent");
        let last_mode_pos = sent_ids
            .iter()
            .position(|&id| id == tuner::MSG_AM_GET_LAST_MODE)
            .expect("0x0241 GetLastMode query sent");
        assert!(comm_ready_pos < vbs_ready_pos);
        assert!(vbs_ready_pos < tau_poll_pos);
        assert!(tau_poll_pos < last_mode_pos);
        assert_eq!(vbs_ready_payload, Some(vec![0x01]));
        assert_eq!(tau_payload, Some(vec![0x95, 0x01]));
        assert_eq!(last_mode_req_payload, Some(vec![0xff]));
        // Strict observe-only guarantee during initial probe: NEVER emits 0x01b4, 0x0187, or 0x0240 before VBS/TAU RX!
        assert!(!sent_ids.contains(&tuner::MSG_AM_SOURCE_SELECT));
        assert!(!sent_ids.contains(&tuner::MSG_AM_VOLUME_MUTE));
        assert!(!sent_ids.contains(&tuner::MSG_AM_SET_LAST_MODE));

        // Non-TAU RX (e.g. 0x0175) must NOT arm or trigger TAU routing.
        let mut gate = TauRouteGate::default();
        assert!(
            maybe_queue_cmumedia_route(&mut state, Some(0x0175), false, true, true, 700, &mut gate)
                .is_none()
        );
        assert!(!gate.tau_ready_seen);
    }

    fn drain_vip_tx(st: &mut vip::VipLinkState) -> Vec<(u16, Vec<u8>)> {
        let mut out = Vec::new();
        for _ in 0..32 {
            let (tx, sent_data) = st.next_tx_frame();
            if !sent_data {
                let _ = st.on_rx_frame(&vip::FRAME_IDLE, false);
                if st.tx_queue_len() == 0 {
                    break;
                }
                continue;
            }
            let id = u16::from_le_bytes([tx[0], tx[1]]);
            let len = (tx[2] as usize).min(16);
            out.push((id, tx[3..3 + len].to_vec()));
            let _ = st.on_rx_frame(&vip::FRAME_IDLE, true);
            let _ = st.on_rx_frame(&vip::FRAME_ACK, false);
        }
        out
    }

    #[test]
    fn tau_route_fm_active_switches_off_fm_event_mute_only_and_sets_carplay_last_mode() {
        let mut st = vip::VipLinkState::new();
        let mut gate = TauRouteGate::default();

        // First VBS Ready RX (0x0144) before 0x0242 arrives: arms 600 ms wait and emits NOTHING yet.
        assert!(
            maybe_queue_cmumedia_route(
                &mut st,
                Some(vip::MSG_VBS_READY),
                false,
                true,
                true,
                730,
                &mut gate
            )
            .is_none()
        );
        assert_eq!(st.tx_queue_len(), 0);

        // VIP replies 0x0242: ent_mute=0x01, active=0x03 FM, prev=0x03 FM, broadcast=0x03 FM, current=0x03 FM.
        let lm_fm = vip::VipMessage {
            msg_id: vip::MSG_LAST_MODE_STATUS,
            payload: vec![0x01, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00],
        }
        .encode();
        let _ = st.on_rx_frame(&lm_fm, false);

        let outcome = maybe_queue_cmumedia_route(
            &mut st,
            Some(vip::MSG_LAST_MODE_STATUS),
            false,
            true,
            true,
            915,
            &mut gate,
        )
        .expect("routes immediately once 0x0242 arrives");
        assert_eq!(outcome.off_src, tuner::AUDIO_SRC_FM);
        assert_eq!(outcome.set_last_mode, Some((0x23, 0x03, 0x03)));
        assert!(!outcome.timed_out_waiting_last_mode);

        // One-shot guarantee: subsequent RX never re-queues.
        assert!(
            maybe_queue_cmumedia_route(&mut st, Some(0x018a), true, true, true, 950, &mut gate)
                .is_none()
        );

        let frames = drain_vip_tx(&mut st);
        assert_eq!(
            frames,
            vec![
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x02, 0x02]),
                (tuner::MSG_AM_SOURCE_SELECT, vec![0xa0, 0x68, 0x10, 0x03]),
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x01, 0x02]),
                (tuner::MSG_AM_SET_LAST_MODE, vec![0x23, 0x03, 0x03]),
            ]
        );
        // Zero SoftMute (0x01) or SysMute (0x03) frames anywhere!
        assert!(frames.iter().all(|(id, p)| {
            *id != tuner::MSG_AM_VOLUME_MUTE || p.get(3) == Some(&tuner::MUTE_TYPE_EVENT)
        }));

        // ACC-OFF powerdown emits ZERO 0x0187 mute frames (band-aid completely removed).
        st.enqueue_powerdown();
        let pd_frames = drain_vip_tx(&mut st);
        assert!(
            pd_frames.iter().all(|(id, _)| *id != tuner::MSG_AM_VOLUME_MUTE),
            "ACC-OFF powerdown must never emit 0x0187 shutdown mute frames: {pd_frames:02x?}"
        );
    }

    #[test]
    fn tau_route_already_carplay_skips_0x0240_and_preserves_custom_prev_broadcast() {
        // Case 1: last_active_src == 0x23 CARPLAY, current_src == 0x10 CMU_Media -> off_src=0x00, skip 0x0240.
        let mut st = vip::VipLinkState::new();
        let lm_cp = vip::VipMessage {
            msg_id: vip::MSG_LAST_MODE_STATUS,
            payload: vec![0x01, 0x23, 0x03, 0x03, 0x10, 0x00, 0x00, 0x00],
        }
        .encode();
        let _ = st.on_rx_frame(&lm_cp, false);
        let mut gate = TauRouteGate::default();
        let outcome = maybe_queue_cmumedia_route(
            &mut st,
            Some(vip::MSG_LAST_MODE_STATUS),
            false,
            true,
            true,
            800,
            &mut gate,
        )
        .expect("routes on 0x0242");
        assert_eq!(outcome.off_src, 0x00);
        assert_eq!(outcome.set_last_mode, None);
        assert!(!outcome.timed_out_waiting_last_mode);
        let frames = drain_vip_tx(&mut st);
        assert_eq!(
            frames,
            vec![
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x02, 0x02]),
                (tuner::MSG_AM_SOURCE_SELECT, vec![0xa0, 0x68, 0x10, 0x00]),
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x01, 0x02]),
            ]
        );
        assert!(frames.iter().all(|(id, _)| *id != tuner::MSG_AM_SET_LAST_MODE));

        // Case 2: Non-FM prev/broadcast (e.g. bench prev=0x00, bcast=0x02 AM, cur=0x00 NONE) preserved verbatim!
        let mut st_am = vip::VipLinkState::new();
        let lm_am = vip::VipMessage {
            msg_id: vip::MSG_LAST_MODE_STATUS,
            payload: vec![0x01, 0x02, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00],
        }
        .encode();
        let _ = st_am.on_rx_frame(&lm_am, false);
        let mut gate_am = TauRouteGate::default();
        let outcome_am = maybe_queue_cmumedia_route(
            &mut st_am,
            Some(vip::MSG_LAST_MODE_STATUS),
            false,
            true,
            true,
            820,
            &mut gate_am,
        )
        .expect("routes on 0x0242");
        assert_eq!(outcome_am.off_src, 0x00);
        assert_eq!(outcome_am.set_last_mode, Some((0x23, 0x00, 0x02)));
        let frames_am = drain_vip_tx(&mut st_am);
        assert_eq!(
            frames_am.last(),
            Some(&(tuner::MSG_AM_SET_LAST_MODE, vec![0x23, 0x00, 0x02]))
        );
    }

    #[test]
    fn tau_route_times_out_after_600ms_without_0x0242_using_off_zero_and_skipping_0x0240() {
        let mut st = vip::VipLinkState::new();
        let mut gate = TauRouteGate::default();

        // TAU RX before 0x0241 probe queued: remembers readiness, does not start 600 ms timer yet.
        assert!(
            maybe_queue_cmumedia_route(&mut st, Some(0x018a), false, false, true, 500, &mut gate)
                .is_none()
        );
        // Probe queued at t=700 ms: starts 600 ms wait window.
        assert!(
            maybe_queue_cmumedia_route(&mut st, None, false, true, true, 700, &mut gate).is_none()
        );
        // Still within 600 ms window at t=1299 ms -> keep waiting.
        assert!(
            maybe_queue_cmumedia_route(&mut st, None, false, true, true, 1299, &mut gate).is_none()
        );
        assert_eq!(st.tx_queue_len(), 0);

        // At t=1300 ms (elapsed == 600 ms) -> fallback fires with off_src=0x00 and skips 0x0240!
        let outcome =
            maybe_queue_cmumedia_route(&mut st, None, false, true, true, 1300, &mut gate)
                .expect("fallback fires at 600 ms timeout");
        assert_eq!(outcome.off_src, 0x00);
        assert_eq!(outcome.set_last_mode, None);
        assert!(outcome.timed_out_waiting_last_mode);

        let frames = drain_vip_tx(&mut st);
        assert_eq!(
            frames,
            vec![
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x02, 0x02]),
                (tuner::MSG_AM_SOURCE_SELECT, vec![0xa0, 0x68, 0x10, 0x00]),
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x01, 0x02]),
            ]
        );
        assert!(frames.iter().all(|(id, _)| *id != tuner::MSG_AM_SET_LAST_MODE));
    }

    #[test]
    fn stealth_prewake_holds_bose_tau_silent_until_acc_on_then_routes_instantly() {
        let bridge = PreWakeVipBridge::new(true);
        bridge.set_audio_muted(true);
        let mut st = vip::VipLinkState::new();
        let mut gate = TauRouteGate::default();
        let mut router = TauAudioStreamRouter::default();

        // 1. During Door-Open Stealth Pre-Wake (ACC OFF), VBS Ready (0x0144) + LastModeStatus
        //    (0x0242, FM active) arrive AND >2 s elapse while wireless CarPlay pre-connects with
        //    Nav audio demand -> ZERO Bose/TAU audio frames may be queued!
        let lm_fm = vip::VipMessage {
            msg_id: vip::MSG_LAST_MODE_STATUS,
            payload: vec![0x01, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00, 0x00],
        }
        .encode();
        let _ = st.on_rx_frame(&lm_fm, false);
        let raw_nav_demand = CarPlayAudioDemand {
            connected: true,
            nav_active: true,
            ..Default::default()
        }
        .encode_u8();

        assert!(
            maybe_queue_cmumedia_route(
                &mut st,
                Some(vip::MSG_VBS_READY),
                false,
                true,
                !bridge.is_audio_muted(),
                700,
                &mut gate,
            )
            .is_none()
        );
        assert!(
            maybe_queue_cmumedia_route(
                &mut st,
                Some(vip::MSG_LAST_MODE_STATUS),
                false,
                true,
                !bridge.is_audio_muted(),
                3_000,
                &mut gate,
            )
            .is_none()
        );
        assert!(gate.tau_ready_seen);
        assert!(!gate.routed);
        assert_eq!(gate.wait_started_ms, None);
        assert!(
            router
                .sync(
                    &mut st,
                    gate.routed,
                    effective_tau_audio_demand(!bridge.is_audio_muted(), raw_nav_demand),
                )
                .is_none()
        );
        assert_eq!(
            st.tx_queue_len(),
            0,
            "Bose/TAU MUST emit ZERO audio routing/unmute/interrupt frames while Stealth Pre-Wake is muted!"
        );

        // 2. Driver turns ACC ON -> bridge lifts audio mute -> 0 ms instant CMUMEDIA route using
        //    cached 0x0242 + immediate Navigation interrupt sync!
        bridge.set_audio_muted(false);
        let outcome = maybe_queue_cmumedia_route(
            &mut st,
            None,
            false,
            true,
            !bridge.is_audio_muted(),
            3_050,
            &mut gate,
        )
        .expect("ACC ON routes CMUMEDIA in 0 ms using cached 0x0242");
        assert_eq!(outcome.off_src, tuner::AUDIO_SRC_FM);
        assert_eq!(outcome.set_last_mode, Some((0x23, 0x03, 0x03)));
        assert!(!outcome.timed_out_waiting_last_mode);
        let tr = router
            .sync(
                &mut st,
                gate.routed,
                effective_tau_audio_demand(!bridge.is_audio_muted(), raw_nav_demand),
            )
            .expect("ACC ON syncs active CarPlay Nav stream onto TAU immediately");
        assert_eq!(tr.to, TauActiveAudioMode::Navigation);

        let frames = drain_vip_tx(&mut st);
        assert_eq!(
            frames,
            vec![
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x02, 0x02]),
                (tuner::MSG_AM_SOURCE_SELECT, vec![0xa0, 0x68, 0x10, 0x03]),
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x24, 0x01, 0x02]),
                (tuner::MSG_AM_SET_LAST_MODE, vec![0x23, 0x03, 0x03]),
                (tuner::MSG_AM_VOLUME_MUTE, vec![0xa0, 0x4d, 0x03, 0x01]),
            ]
        );

        // 3. Re-entering stealth mute cleanly unwinds Navigation interrupt back to Media!
        bridge.set_audio_muted(true);
        let unwind = router
            .sync(
                &mut st,
                gate.routed,
                effective_tau_audio_demand(!bridge.is_audio_muted(), raw_nav_demand),
            )
            .expect("re-entering stealth mute unwinds TAU Navigation interrupt back to Media");
        assert_eq!(unwind.to, TauActiveAudioMode::Media);
    }

    #[test]
    fn write_reverse_active_marker_atomically_writes_one_or_zero() {
        let dir = std::env::temp_dir().join(format!(
            "greenlight-rev-marker-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        let marker = dir.join("reverse-active");

        write_reverse_active_marker(&marker, false).unwrap();
        assert_eq!(fs::read_to_string(&marker).unwrap(), "0\n");

        write_reverse_active_marker(&marker, true).unwrap();
        assert_eq!(fs::read_to_string(&marker).unwrap(), "1\n");

        write_reverse_active_marker(&marker, false).unwrap();
        assert_eq!(fs::read_to_string(&marker).unwrap(), "0\n");

        // Zero stray tmp files left behind in directory.
        let entries: Vec<String> = fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(entries, vec!["reverse-active".to_string()]);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn drive2_hard_1hz_can_throttle_ignores_1lsb_jitter_and_preserves_tau_reverse_knobs() {
        let dir = std::env::temp_dir().join(format!(
            "greenlight-drive2-throttle-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let log_path = dir.join("greenlight-vip-frames.jsonl");
        let mut logger = VipFrameLogger::new(log_path.clone(), 1_048_576);

        // Feed 20 Hz jittering broadcast CAN / XM frames over 2000 ms (41 samples each, 1-LSB changing
        // every 50 ms just like Drive #2!). Each noisy ID MUST log at <= 1 Hz (at most 3 samples:
        // t=0, t=1000, t=2000)!
        let noisy_ids = [0x011eu16, 0x0116, 0x0107, 0x0153, 0x018a, 0x01c1];
        let mut noisy_logged = HashMap::<u16, usize>::new();
        for tick in 0u64..=40 {
            let ts_ms = tick * 50;
            for &id in &noisy_ids {
                let frame = vip::RxFrame::Data(vip::VipMessage {
                    msg_id: id,
                    payload: vec![0x01, (tick & 0xff) as u8, 0x00, 0x00],
                });
                if logger
                    .record_spi_exchange(ts_ms, &vip::FRAME_IDLE, false, &frame, &[])
                    .is_some()
                {
                    *noisy_logged.entry(id).or_default() += 1;
                }
            }
        }
        for &id in &noisy_ids {
            let count = noisy_logged.get(&id).copied().unwrap_or(0);
            assert!(
                count <= 3,
                "noisy broadcast ID 0x{id:04x} logged {count} times over 2s (exceeds hard 1 Hz!)"
            );
            assert!(count >= 2, "expected periodic 1 Hz sample for 0x{id:04x}");
        }

        // High-value TAU/Reverse/Knob frames MUST pass 100% unthrottled even at 20 Hz!
        for &important_id in &[0x019bu16, 0x01aa, 0x0118, 0x0144, 0x00c0, 0x0086, 0x009c] {
            for tick in 0u64..5 {
                let frame = vip::RxFrame::Data(vip::VipMessage {
                    msg_id: important_id,
                    payload: vec![0x01],
                });
                assert!(
                    logger
                        .record_spi_exchange(
                            3_000 + tick * 20,
                            &vip::FRAME_IDLE,
                            false,
                            &frame,
                            &[]
                        )
                        .is_some(),
                    "important ID 0x{important_id:04x} must NEVER be throttled!"
                );
            }
        }

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn carplay_audio_demand_bitmask_roundtrip_all_combinations() {
        for bits in 0u8..32 {
            let d = CarPlayAudioDemand::decode_u8(bits);
            assert_eq!(d.encode_u8(), bits);
            assert_eq!(d.connected, (bits & 1) != 0);
            assert_eq!(d.call_active, (bits & 2) != 0);
            assert_eq!(d.speech_active, (bits & 4) != 0);
            assert_eq!(d.nav_active, (bits & 8) != 0);
            assert_eq!(d.hud_hold_active, (bits & 16) != 0);
        }
    }

    #[test]
    fn tau_audio_stream_router_gates_on_cmumedia_dedupes_and_handles_all_priority_transitions() {
        let mut state = vip::VipLinkState::new();
        let mut router = TauAudioStreamRouter::default();

        let drain_msgs = |st: &mut vip::VipLinkState| -> Vec<(u16, Vec<u8>)> {
            let mut out = Vec::new();
            while st.tx_queue_len() > 0 {
                let (tx, sent) = st.next_tx_frame();
                assert!(sent);
                let msg_id = u16::from_le_bytes([tx[0], tx[1]]);
                let len = tx[2] as usize;
                out.push((msg_id, tx[3..3 + len].to_vec()));
                let _ = st.on_rx_frame(&vip::FRAME_IDLE, sent);
                let (_, sd_ack) = st.next_tx_frame();
                assert!(!sd_ack);
                let _ = st.on_rx_frame(&vip::FRAME_ACK, sd_ack);
            }
            out
        };

        // 1. Strictly gated BEFORE TauRouteGate completes initial CMUMEDIA route!
        let call_demand = CarPlayAudioDemand {
            connected: true,
            call_active: true,
            speech_active: false,
            nav_active: false,
            hud_hold_active: false,
        };
        assert!(router.sync(&mut state, false, call_demand).is_none());
        assert_eq!(state.tx_queue_len(), 0);
        assert_eq!(router.current, TauActiveAudioMode::Media);

        // 2. Media -> Navigation (0x0187 [a0, 4d, 03, 01] DUCKING_OFF), strictly deduped.
        let nav_only = CarPlayAudioDemand {
            connected: true,
            call_active: false,
            speech_active: false,
            nav_active: true,
            hud_hold_active: false,
        };
        let tr = router.sync(&mut state, true, nav_only).expect("Media->Nav");
        assert_eq!(tr.from, TauActiveAudioMode::Media);
        assert_eq!(tr.to, TauActiveAudioMode::Navigation);
        assert_eq!(drain_msgs(&mut state), vec![(0x0187, vec![0xa0, 0x4d, 0x03, 0x01])]);
        assert!(router.sync(&mut state, true, nav_only).is_none());
        assert_eq!(state.tx_queue_len(), 0);

        // 3. Navigation -> Siri (must emit NAVI OFF first, then RINGTONE_PROMPT ON!).
        let nav_and_siri = CarPlayAudioDemand {
            connected: true,
            call_active: false,
            speech_active: true,
            nav_active: true,
            hud_hold_active: false,
        };
        let tr = router
            .sync(&mut state, true, nav_and_siri)
            .expect("Nav->Siri");
        assert_eq!(tr.frames_queued, 2);
        assert_eq!(
            drain_msgs(&mut state),
            vec![
                (0x0187, vec![0xa0, 0x4d, 0x01, 0x01]),
                (0x01b4, vec![0xa0, 0x68, 0x18, 0x10]),
            ]
        );
        assert!(router.sync(&mut state, true, nav_and_siri).is_none());

        // 4. Siri -> Call (Call > Siri priority; direct 0x01b4 BTHF on / RINGTONE_PROMPT off).
        let all_active = CarPlayAudioDemand {
            connected: true,
            call_active: true,
            speech_active: true,
            nav_active: true,
            hud_hold_active: false,
        };
        let tr = router.sync(&mut state, true, all_active).expect("Siri->Call");
        assert_eq!(tr.frames_queued, 1);
        assert_eq!(
            drain_msgs(&mut state),
            vec![(0x01b4, vec![0xa0, 0x68, 0x13, 0x18])]
        );

        // 5. Call ends while Nav is still active (speech cleared too):
        //    must return to CMUMEDIA (0x01b4 [a0, 68, 10, 13]) then re-arm NAVI ON!
        let tr = router.sync(&mut state, true, nav_only).expect("Call->Nav");
        assert_eq!(tr.frames_queued, 2);
        assert_eq!(
            drain_msgs(&mut state),
            vec![
                (0x01b4, vec![0xa0, 0x68, 0x10, 0x13]),
                (0x0187, vec![0xa0, 0x4d, 0x03, 0x01]),
            ]
        );

        // 6. Navigation -> Call directly (NAVI OFF first, then BTHF ON!).
        let nav_and_call = CarPlayAudioDemand {
            connected: true,
            call_active: true,
            speech_active: false,
            nav_active: true,
            hud_hold_active: false,
        };
        let tr = router
            .sync(&mut state, true, nav_and_call)
            .expect("Nav->Call");
        assert_eq!(tr.frames_queued, 2);
        assert_eq!(
            drain_msgs(&mut state),
            vec![
                (0x0187, vec![0xa0, 0x4d, 0x01, 0x01]),
                (0x01b4, vec![0xa0, 0x68, 0x13, 0x10]),
            ]
        );

        // 7. Call -> Siri (0x01b4 RINGTONE_PROMPT on / BTHF off), then Siri -> Nav (CMUMEDIA + NAVI ON).
        let tr = router
            .sync(&mut state, true, nav_and_siri)
            .expect("Call->Siri");
        assert_eq!(tr.frames_queued, 1);
        assert_eq!(
            drain_msgs(&mut state),
            vec![(0x01b4, vec![0xa0, 0x68, 0x18, 0x13])]
        );
        let tr2 = router.sync(&mut state, true, nav_only).expect("Siri->Nav");
        assert_eq!(tr2.frames_queued, 2);
        assert_eq!(
            drain_msgs(&mut state),
            vec![
                (0x01b4, vec![0xa0, 0x68, 0x10, 0x18]),
                (0x0187, vec![0xa0, 0x4d, 0x03, 0x01]),
            ]
        );

        // 8. Nav -> Media cleanly emits NAVI OFF.
        let idle = CarPlayAudioDemand {
            connected: true,
            call_active: false,
            speech_active: false,
            nav_active: false,
            hud_hold_active: false,
        };
        let tr = router.sync(&mut state, true, idle).expect("Nav->Media");
        assert_eq!(tr.frames_queued, 1);
        assert_eq!(drain_msgs(&mut state), vec![(0x0187, vec![0xa0, 0x4d, 0x01, 0x01])]);

        // 9. Media -> Siri -> Media and Media -> Call -> Media clean roundtrips.
        let siri_only = CarPlayAudioDemand {
            connected: true,
            call_active: false,
            speech_active: true,
            nav_active: false,
            hud_hold_active: false,
        };
        assert!(router.sync(&mut state, true, siri_only).is_some());
        assert_eq!(drain_msgs(&mut state), vec![(0x01b4, vec![0xa0, 0x68, 0x18, 0x10])]);
        assert!(router.sync(&mut state, true, idle).is_some());
        assert_eq!(drain_msgs(&mut state), vec![(0x01b4, vec![0xa0, 0x68, 0x10, 0x18])]);

        assert!(router.sync(&mut state, true, call_demand).is_some());
        assert_eq!(drain_msgs(&mut state), vec![(0x01b4, vec![0xa0, 0x68, 0x13, 0x10])]);
        assert!(router.sync(&mut state, true, idle).is_some());
        assert_eq!(drain_msgs(&mut state), vec![(0x01b4, vec![0xa0, 0x68, 0x10, 0x13])]);
    }

    #[test]
    fn tau_audio_stream_router_disconnect_unwinds_cleanly_from_call_siri_and_nav() {
        let drain_msgs = |st: &mut vip::VipLinkState| -> Vec<(u16, Vec<u8>)> {
            let mut out = Vec::new();
            while st.tx_queue_len() > 0 {
                let (tx, sent) = st.next_tx_frame();
                assert!(sent);
                let msg_id = u16::from_le_bytes([tx[0], tx[1]]);
                let len = tx[2] as usize;
                out.push((msg_id, tx[3..3 + len].to_vec()));
                let _ = st.on_rx_frame(&vip::FRAME_IDLE, sent);
                let (_, sd_ack) = st.next_tx_frame();
                assert!(!sd_ack);
                let _ = st.on_rx_frame(&vip::FRAME_ACK, sd_ack);
            }
            out
        };

        // Case A: Disconnect mid-Call (even if stale flags remain true!) -> BTHF OFF to CMUMEDIA.
        let mut st = vip::VipLinkState::new();
        let mut router = TauAudioStreamRouter::default();
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: true,
                        call_active: true,
                        speech_active: false,
                        nav_active: true,
                        hud_hold_active: false,
                    }
                )
                .is_some()
        );
        let _ = drain_msgs(&mut st);
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: false,
                        call_active: true,
                        speech_active: false,
                        nav_active: true,
                        hud_hold_active: true,
                    }
                )
                .is_some()
        );
        assert_eq!(drain_msgs(&mut st), vec![(0x01b4, vec![0xa0, 0x68, 0x10, 0x13])]);
        assert_eq!(router.current, TauActiveAudioMode::Media);
        // Repeated disconnected ticks emit zero frames.
        assert!(
            router
                .sync(&mut st, true, CarPlayAudioDemand::default())
                .is_none()
        );

        // Case B: Disconnect mid-Siri -> RINGTONE_PROMPT OFF to CMUMEDIA.
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: true,
                        call_active: false,
                        speech_active: true,
                        nav_active: false,
                        hud_hold_active: false,
                    }
                )
                .is_some()
        );
        let _ = drain_msgs(&mut st);
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: false,
                        hud_hold_active: true,
                        ..Default::default()
                    }
                )
                .is_some()
        );
        assert_eq!(drain_msgs(&mut st), vec![(0x01b4, vec![0xa0, 0x68, 0x10, 0x18])]);
        assert_eq!(router.current, TauActiveAudioMode::Media);

        // Case C: Disconnect mid-Nav -> NAVI OFF (even if HUD slider is still open!).
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: true,
                        call_active: false,
                        speech_active: false,
                        nav_active: true,
                        hud_hold_active: true,
                    }
                )
                .is_some()
        );
        let _ = drain_msgs(&mut st);
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: false,
                        hud_hold_active: true,
                        ..Default::default()
                    }
                )
                .is_some()
        );
        assert_eq!(drain_msgs(&mut st), vec![(0x0187, vec![0xa0, 0x4d, 0x01, 0x01])]);
        assert_eq!(router.current, TauActiveAudioMode::Media);
    }

    #[test]
    fn tau_audio_stream_router_hud_hold_keeps_nav_siri_call_latched_until_slider_dismisses() {
        let drain_msgs = |st: &mut vip::VipLinkState| -> Vec<(u16, Vec<u8>)> {
            let mut out = Vec::new();
            while st.tx_queue_len() > 0 {
                let (tx, sent) = st.next_tx_frame();
                assert!(sent);
                let msg_id = u16::from_le_bytes([tx[0], tx[1]]);
                let len = tx[2] as usize;
                out.push((msg_id, tx[3..3 + len].to_vec()));
                let _ = st.on_rx_frame(&vip::FRAME_IDLE, sent);
                let (_, sd_ack) = st.next_tx_frame();
                assert!(!sd_ack);
                let _ = st.on_rx_frame(&vip::FRAME_ACK, sd_ack);
            }
            out
        };

        let mut st = vip::VipLinkState::new();
        let mut router = TauAudioStreamRouter::default();
        let idle_no_hud = CarPlayAudioDemand {
            connected: true,
            ..Default::default()
        };
        let idle_with_hud = CarPlayAudioDemand {
            connected: true,
            hud_hold_active: true,
            ..Default::default()
        };

        // 1. Opening Volume HUD while on Media MUST stay Media (zero spurious latch).
        assert!(router.sync(&mut st, true, idle_with_hud).is_none());
        assert_eq!(router.current, TauActiveAudioMode::Media);
        assert_eq!(st.tx_queue_len(), 0);

        // 2. Nav prompt starts + user adjusts volume -> Nav prompt ends while Volume HUD slider
        //    is still open -> MUST HOLD Bose/TAU on Navigation until slider dismisses!
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: true,
                        nav_active: true,
                        hud_hold_active: true,
                        ..Default::default()
                    }
                )
                .is_some()
        );
        assert_eq!(drain_msgs(&mut st), vec![(0x0187, vec![0xa0, 0x4d, 0x03, 0x01])]);
        assert_eq!(router.current, TauActiveAudioMode::Navigation);

        // Prompt ends (`nav_active = false`), slider still open (`hud_hold_active = true`):
        // stays continuously latched on Navigation across ticks (Mute + further turns stay on Nav!).
        assert!(router.sync(&mut st, true, idle_with_hud).is_none());
        assert!(router.sync(&mut st, true, idle_with_hud).is_none());
        assert_eq!(router.current, TauActiveAudioMode::Navigation);
        assert_eq!(st.tx_queue_len(), 0);

        // Exact tick slider dismisses (`hud_hold_active = false`): cleanly releases NAVI interrupt!
        let tr = router
            .sync(&mut st, true, idle_no_hud)
            .expect("Nav hold release -> Media");
        assert_eq!(tr.from, TauActiveAudioMode::Navigation);
        assert_eq!(tr.to, TauActiveAudioMode::Media);
        assert_eq!(drain_msgs(&mut st), vec![(0x0187, vec![0xa0, 0x4d, 0x01, 0x01])]);

        // 3. Siri prompt ends while Volume HUD slider is open -> HOLDS Siri -> releases on dismiss!
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: true,
                        speech_active: true,
                        hud_hold_active: true,
                        ..Default::default()
                    }
                )
                .is_some()
        );
        let _ = drain_msgs(&mut st);
        assert!(router.sync(&mut st, true, idle_with_hud).is_none());
        assert_eq!(router.current, TauActiveAudioMode::Siri);
        let tr = router
            .sync(&mut st, true, idle_no_hud)
            .expect("Siri hold release -> Media");
        assert_eq!(tr.from, TauActiveAudioMode::Siri);
        assert_eq!(tr.to, TauActiveAudioMode::Media);
        assert_eq!(drain_msgs(&mut st), vec![(0x01b4, vec![0xa0, 0x68, 0x10, 0x18])]);

        // 4. Higher-priority Call preempts held Nav immediately even while HUD slider is open!
        assert!(
            router
                .sync(
                    &mut st,
                    true,
                    CarPlayAudioDemand {
                        connected: true,
                        nav_active: true,
                        hud_hold_active: true,
                        ..Default::default()
                    }
                )
                .is_some()
        );
        let _ = drain_msgs(&mut st);
        assert!(router.sync(&mut st, true, idle_with_hud).is_none());
        assert_eq!(router.current, TauActiveAudioMode::Navigation);

        let tr_preempt = router
            .sync(
                &mut st,
                true,
                CarPlayAudioDemand {
                    connected: true,
                    call_active: true,
                    hud_hold_active: true,
                    ..Default::default()
                },
            )
            .expect("Call preempts held Nav");
        assert_eq!(tr_preempt.from, TauActiveAudioMode::Navigation);
        assert_eq!(tr_preempt.to, TauActiveAudioMode::Call);
        assert_eq!(
            drain_msgs(&mut st),
            vec![
                (0x0187, vec![0xa0, 0x4d, 0x01, 0x01]),
                (0x01b4, vec![0xa0, 0x68, 0x13, 0x10]),
            ]
        );

        // Call ends while slider still open -> holds Call -> releases cleanly on slider dismiss!
        assert!(router.sync(&mut st, true, idle_with_hud).is_none());
        assert_eq!(router.current, TauActiveAudioMode::Call);
        let tr_call_rel = router
            .sync(&mut st, true, idle_no_hud)
            .expect("Call hold release -> Media");
        assert_eq!(tr_call_rel.to, TauActiveAudioMode::Media);
        assert_eq!(drain_msgs(&mut st), vec![(0x01b4, vec![0xa0, 0x68, 0x10, 0x13])]);
    }
}
