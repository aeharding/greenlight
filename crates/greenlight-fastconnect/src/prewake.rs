//! Headless Door-Unlock Pre-Wake State Machine (Issue #3).
//!
//! When the Mazda BCM wakes the CMU on CAN door-unlock / key-fob before the driver turns
//! ACC/IGN ON, this controller boots the wireless CarPlay stack (`greenlight-vpu --daemon`,
//! `hostapd`, `bluetoothd`, immediate `fe80::` mDNS, active BT paging) while keeping the
//! LCD backlight strictly at `0`. When ACC/IGN turns ON, the display reveals smoothly with
//! CarPlay already connected or nearly ready (target 0-2 s perceived connect time).
//!
//! ## Hard Automotive Safety Invariants
//! 1. **Stealth Pre-Wake:** In [`PreWakeState::HeadlessPreWake`], backlight brightness is
//!    strictly clamped to `0`.
//! 2. **FMVSS 111 0 ms Reverse Override:** Engaging Reverse from *any* state (including
//!    `HeadlessPreWake`, `PreWakeTimedOut`, or `PoweringDown`) unconditionally wakes the
//!    display at `ramp_ms = 0`, asserts power hold, and inhibits sleep/powerdown for the
//!    entire duration Reverse remains active. Any active `Thermal`/`LowVoltage` shutdown is
//!    preserved across Reverse and resumes immediately when Reverse disengages.
//! 3. **12V Battery Fail-Safe Protection:**
//!    - Pre-wake fails **closed** if battery voltage is missing (`None`), stale (`> ttl`),
//!      or implausible (outside `6_000..=16_500 mV`, catching CAN SNA `0xFFFF`).
//!    - `min_battery_mv` is hard-floored at [`HARD_MIN_BATTERY_MV`] (`11_500 mV`).
//!    - Brief solenoid voltage dips during active pre-wake are debounced
//!      (`low_voltage_debounce_ms`), and recovery after a low-voltage trip requires
//!      `+battery_hysteresis_mv` (`+400 mV` default).
//!    - Unattended pre-wake is strictly bounded by BOTH per-wake deadline AND a cumulative
//!      per-ignition-off budget (`<= 90 s`, max 2 attempts, with cooldown) that ONLY resets
//!      when ACC/IGN actually turns ON — preventing infinite ajar-door battery drain loops.

use greenlight_hal::{
    CameraEvent, CarEvent, IgnitionState, PowerCommand, PowerEvent, ShutdownReason,
};
use serde::{Deserialize, Serialize};

/// Hard safety ceiling (90 s) on unattended headless pre-wake (per wake & cumulative per off-cycle).
pub const MAX_PREWAKE_TIMEOUT_MS: u64 = 90_000;
/// Minimum valid pre-wake timeout (5 s).
pub const MIN_PREWAKE_TIMEOUT_MS: u64 = 5_000;
/// Hard non-overridable minimum 12V battery floor (mV) — config can never disable low-V protection.
pub const HARD_MIN_BATTERY_MV: u16 = 11_500;
/// Minimum plausible automotive 12V rail reading (mV).
pub const MIN_PLAUSIBLE_BATTERY_MV: u16 = 6_000;
/// Maximum plausible automotive 12V rail reading (mV); rejects CAN SNA (`0xFFFF` = 65_535 mV).
pub const MAX_PLAUSIBLE_BATTERY_MV: u16 = 16_500;
/// Default battery telemetry freshness TTL (ms) required to authorize pre-wake entry.
pub const DEFAULT_BATTERY_TTL_MS: u64 = 10_000;
/// Default low-voltage transient debounce window (ms) during active pre-wake (solenoid dips).
pub const DEFAULT_LOW_VOLTAGE_DEBOUNCE_MS: u64 = 1_500;
/// Default re-entry hysteresis (mV) required after a low-voltage trip.
pub const DEFAULT_BATTERY_HYSTERESIS_MV: u16 = 400;
/// Default cooldown (ms) after a timed-out pre-wake before a second attempt may start.
pub const DEFAULT_REWAKE_COOLDOWN_MS: u64 = 30_000;
/// Hard cap on unattended pre-wake attempts per ignition-off cycle.
pub const MAX_PREWAKE_ATTEMPTS_PER_OFF_CYCLE: u8 = 2;
/// Minimum safe brightness for FMVSS 111 reverse camera visibility (0..=5000 hardware scale).
pub const MIN_REVERSE_BRIGHTNESS: u16 = 2500;
/// Maximum LVDS hardware backlight value on Mazda Gen-1 CMU.
pub const MAX_HARDWARE_BRIGHTNESS: u16 = 5000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PreWakeConfig {
    /// Whether door-unlock headless pre-wake is enabled.
    pub enabled: bool,
    /// Maximum single unattended headless pre-wake duration before powerdown (ms).
    /// Clamped to `[MIN_PREWAKE_TIMEOUT_MS, MAX_PREWAKE_TIMEOUT_MS]`.
    pub prewake_timeout_ms: u64,
    /// Cumulative pre-wake budget across an entire ignition-off cycle (ms, clamped `<= 90_000`).
    pub cumulative_prewake_budget_ms: u64,
    /// Maximum unattended pre-wake attempts per ignition-off cycle (clamped `1..=2`).
    pub max_attempts_per_off_cycle: u8,
    /// Minimum cooldown (ms) between a timed-out pre-wake and any subsequent attempt.
    pub rewake_cooldown_ms: u64,
    /// Minimum 12V rail voltage (mV) required to enter/remain in pre-wake (floored `>= 11_500 mV`).
    pub min_battery_mv: u16,
    /// Hysteresis margin (mV) above `min_battery_mv` required to re-enter after a low-voltage trip.
    pub battery_hysteresis_mv: u16,
    /// Maximum age (ms) of a battery voltage sample still considered fresh for pre-wake entry.
    pub battery_ttl_ms: u64,
    /// Debounce duration (ms) for brief low-voltage transients during active pre-wake.
    pub low_voltage_debounce_ms: u64,
    /// Smooth backlight reveal ramp duration (ms) when transitioning from pre-wake to ACC ON.
    pub reveal_ramp_ms: u32,
    /// Target normal daytime backlight brightness (0..=5000) when revealing on ACC ON.
    pub normal_brightness: u16,
    /// Target reverse-camera backlight brightness (clamped to `>= MIN_REVERSE_BRIGHTNESS`).
    pub reverse_brightness: u16,
}

impl Default for PreWakeConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            prewake_timeout_ms: 45_000,
            cumulative_prewake_budget_ms: MAX_PREWAKE_TIMEOUT_MS,
            max_attempts_per_off_cycle: MAX_PREWAKE_ATTEMPTS_PER_OFF_CYCLE,
            rewake_cooldown_ms: DEFAULT_REWAKE_COOLDOWN_MS,
            min_battery_mv: 11_800,
            battery_hysteresis_mv: DEFAULT_BATTERY_HYSTERESIS_MV,
            battery_ttl_ms: DEFAULT_BATTERY_TTL_MS,
            low_voltage_debounce_ms: DEFAULT_LOW_VOLTAGE_DEBOUNCE_MS,
            reveal_ramp_ms: 250,
            normal_brightness: 3800,
            reverse_brightness: 4200,
        }
    }
}

impl PreWakeConfig {
    /// Returns the battery-safe clamped single pre-wake timeout in milliseconds.
    pub fn effective_timeout_ms(&self) -> u64 {
        self.prewake_timeout_ms
            .clamp(MIN_PREWAKE_TIMEOUT_MS, MAX_PREWAKE_TIMEOUT_MS)
    }

    /// Returns the clamped cumulative ignition-off pre-wake budget in milliseconds.
    pub fn effective_cumulative_budget_ms(&self) -> u64 {
        self.cumulative_prewake_budget_ms
            .clamp(MIN_PREWAKE_TIMEOUT_MS, MAX_PREWAKE_TIMEOUT_MS)
    }

    /// Returns the clamped max unattended pre-wake attempts per ignition-off cycle (`1..=2`).
    pub fn effective_max_attempts(&self) -> u8 {
        self.max_attempts_per_off_cycle
            .clamp(1, MAX_PREWAKE_ATTEMPTS_PER_OFF_CYCLE)
    }

    /// Returns the hard-floored minimum 12V battery threshold (`>= HARD_MIN_BATTERY_MV`).
    pub fn effective_min_battery_mv(&self) -> u16 {
        self.min_battery_mv.clamp(HARD_MIN_BATTERY_MV, 13_500)
    }

    /// Returns the FMVSS 111 safe reverse brightness (`>= MIN_REVERSE_BRIGHTNESS`).
    pub fn effective_reverse_brightness(&self) -> u16 {
        self.reverse_brightness
            .clamp(MIN_REVERSE_BRIGHTNESS, MAX_HARDWARE_BRIGHTNESS)
    }

    /// Returns the clamped normal reveal brightness (`1..=5000`).
    pub fn effective_normal_brightness(&self) -> u16 {
        self.normal_brightness.clamp(1, MAX_HARDWARE_BRIGHTNESS)
    }
}

/// True if `mv` is within plausible automotive 12V rail bounds (rejects `0` and CAN SNA `0xFFFF`).
pub fn is_plausible_battery_mv(mv: u16) -> bool {
    (MIN_PLAUSIBLE_BATTERY_MV..=MAX_PLAUSIBLE_BATTERY_MV).contains(&mv)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PreWakeState {
    /// System idle/asleep prior to wake trigger.
    ColdSleep,
    /// Woken by CAN door-unlock before ACC/IGN ON; backlight strictly `0`.
    HeadlessPreWake {
        entered_ms: u64,
        deadline_ms: u64,
        carplay_ready: bool,
    },
    /// ACC/IGN turned ON; ramping LCD backlight up to reveal CarPlay/UI.
    Revealing {
        started_ms: u64,
        target_brightness: u16,
        carplay_ready: bool,
    },
    /// Fully awake under ACC/IGN ON.
    Awake,
    /// FMVSS 111 unconditional 0 ms reverse camera override; sleep inhibited.
    ReverseOverride,
    /// Headless pre-wake expired without ACC/IGN ON; battery-safe teardown.
    PreWakeTimedOut { timed_out_ms: u64 },
    /// Yielding to safe shutdown (low voltage, thermal, ACC off, or pre-wake timeout).
    PoweringDown { reason: ShutdownReason },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BacklightReason {
    HeadlessPreWakeDark,
    AccReveal,
    ReverseImmediateFmvss111,
    PowerdownDark,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PreWakeEvent {
    /// BCM CAN door-unlock / key-fob / door-ajar wake signal while ACC/IGN is still OFF.
    CanDoorUnlockWake { battery_mv: Option<u16> },
    /// Direct Open Car HAL event (`PowerEvent` / `CameraEvent`).
    Hal(CarEvent),
    /// Updated 12V vehicle battery telemetry in millivolts.
    BatteryVoltageMv(u16),
    /// Notification that Wireless CarPlay has reached stream-ready / first IDR decoded.
    CarPlayStreamReady { first_frame_ready: bool },
    /// Smooth ACC reveal ramp completed.
    RevealCompleted,
    /// Periodic monotonic clock tick (drives bounded pre-wake deadline & voltage debounce).
    Tick,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PreWakeAction {
    /// Set hardware LVDS backlight brightness (0..=5000) with specified ramp time (ms).
    SetBacklight {
        brightness: u16,
        ramp_ms: u32,
        reason: BacklightReason,
    },
    /// Force system-wide stealth audio mute across all streams during `HeadlessPreWake` /
    /// `ColdSleep` / `PoweringDown`, and release only on `ACC/IGN ON` reveal.
    SetStealthAudioMute { muted: bool },
    /// Emit Layer-1 Open Car HAL power command.
    HalPower(PowerCommand),
    /// Launch or ensure `greenlight-vpu --daemon` CODA960 pre-warm is running.
    StartVpuPrewarm,
    /// Bring up `hostapd`, `bluetoothd`, and `wlan0` IPv6 link-local networking early.
    StartRadioStack,
    /// Enable active Bluetooth paging toward the last-paired iPhone.
    EnableBtAutoPage,
    /// Stop pre-wake radio/paging activity prior to battery-safe powerdown.
    StopPreWakeServices,
    /// FMVSS 111 immediate 0 ms switch to reverse camera hardware overlay.
    EnterReverseCameraImmediate,
    /// Return from reverse camera hardware overlay to normal/pre-wake display state.
    ExitReverseCamera,
}

/// Deterministic headless door-unlock pre-wake state machine.
#[derive(Debug, Clone)]
pub struct PreWakeController {
    config: PreWakeConfig,
    state: PreWakeState,
    acc_on: bool,
    ignition: IgnitionState,
    reverse_engaged: bool,
    carplay_ready: bool,
    /// Latest plausible battery sample `(mv, sampled_ms)`; cleared on `AccOff`/powerdown.
    last_battery_sample: Option<(u16, u64)>,
    /// Monotonic timestamp when an active low-voltage transient began (for solenoid dip debounce).
    low_voltage_since_ms: Option<u64>,
    /// Latched after a low-voltage abort; requires `+battery_hysteresis_mv` to clear.
    low_voltage_tripped: bool,
    prewake_services_started: bool,
    prewake_entered_ms: Option<u64>,
    prewake_deadline_ms: Option<u64>,
    /// Cumulative pre-wake tracking across an ignition-off cycle (resets ONLY on ACC/IGN ON!).
    prewake_attempts_since_acc: u8,
    cumulative_prewake_ms: u64,
    last_prewake_end_ms: Option<u64>,
    pending_shutdown_reason: Option<ShutdownReason>,
    current_backlight: u16,
    audio_muted: bool,
}

impl PreWakeController {
    pub fn new(config: PreWakeConfig) -> Self {
        Self {
            config,
            state: PreWakeState::ColdSleep,
            acc_on: false,
            ignition: IgnitionState::Off,
            reverse_engaged: false,
            carplay_ready: false,
            last_battery_sample: None,
            low_voltage_since_ms: None,
            low_voltage_tripped: false,
            prewake_services_started: false,
            prewake_entered_ms: None,
            prewake_deadline_ms: None,
            prewake_attempts_since_acc: 0,
            cumulative_prewake_ms: 0,
            last_prewake_end_ms: None,
            pending_shutdown_reason: None,
            current_backlight: 0,
            audio_muted: true,
        }
    }

    pub fn config(&self) -> &PreWakeConfig {
        &self.config
    }

    pub fn state(&self) -> PreWakeState {
        self.state
    }

    pub fn current_backlight(&self) -> u16 {
        self.current_backlight
    }

    pub fn is_audio_muted(&self) -> bool {
        self.audio_muted
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn is_acc_or_ign_on(&self) -> bool {
        self.acc_on || self.ignition != IgnitionState::Off
    }

    pub fn is_carplay_ready(&self) -> bool {
        self.carplay_ready
    }

    /// Remaining milliseconds before unattended pre-wake times out, if currently pre-waking.
    pub fn remaining_prewake_ms(&self, now_ms: u64) -> Option<u64> {
        match self.state {
            PreWakeState::HeadlessPreWake { deadline_ms, .. } => {
                Some(deadline_ms.saturating_sub(now_ms))
            }
            _ => None,
        }
    }

    /// Advance the state machine with `event` at monotonic timestamp `now_ms`.
    pub fn handle_event(&mut self, now_ms: u64, event: PreWakeEvent) -> Vec<PreWakeAction> {
        let mut actions = Vec::new();
        match event {
            PreWakeEvent::CanDoorUnlockWake { battery_mv } => {
                if let Some(mv) = battery_mv {
                    self.record_battery_sample(mv, now_ms);
                }
                self.handle_door_unlock(now_ms, &mut actions);
            }
            PreWakeEvent::BatteryVoltageMv(mv) => {
                self.record_battery_sample(mv, now_ms);
                self.evaluate_active_prewake_voltage(now_ms, &mut actions);
            }
            PreWakeEvent::CarPlayStreamReady { first_frame_ready } => {
                self.carplay_ready = first_frame_ready;
                match &mut self.state {
                    PreWakeState::HeadlessPreWake { carplay_ready, .. }
                    | PreWakeState::Revealing { carplay_ready, .. } => {
                        *carplay_ready = first_frame_ready;
                    }
                    _ => {}
                }
            }
            PreWakeEvent::RevealCompleted => {
                if matches!(self.state, PreWakeState::Revealing { .. }) {
                    self.state = PreWakeState::Awake;
                }
            }
            PreWakeEvent::Tick => {
                self.handle_tick(now_ms, &mut actions);
            }
            PreWakeEvent::Hal(car_ev) => match car_ev {
                CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                    self.handle_reverse(now_ms, engaged, &mut actions);
                }
                CarEvent::Power(PowerEvent::AccChanged { on }) => {
                    self.acc_on = on;
                    self.handle_power_state_change(now_ms, &mut actions);
                }
                CarEvent::Power(PowerEvent::IgnitionChanged { state }) => {
                    self.ignition = state;
                    self.handle_power_state_change(now_ms, &mut actions);
                }
                CarEvent::Power(PowerEvent::ShutdownRequested { reason, .. }) => {
                    self.handle_shutdown_request(now_ms, reason, &mut actions);
                }
                CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv }) => {
                    // Saturate >u16::MAX to u16::MAX (CAN SNA) so overflow never wraps into a valid 12V reading!
                    let mv = u16::try_from(voltage_mv).unwrap_or(u16::MAX);
                    self.record_battery_sample(mv, now_ms);
                    self.evaluate_active_prewake_voltage(now_ms, &mut actions);
                }
                CarEvent::Power(PowerEvent::DoorUnlockWake) => {
                    self.handle_door_unlock(now_ms, &mut actions);
                }
                _ => {}
            },
        }
        actions
    }

    fn record_battery_sample(&mut self, mv: u16, now_ms: u64) {
        if !is_plausible_battery_mv(mv) {
            // Reject implausible / CAN SNA (e.g. 0xFFFF = 65_535 mV) and fail closed!
            self.last_battery_sample = None;
            return;
        }
        self.last_battery_sample = Some((mv, now_ms));
        let min_mv = self.config.effective_min_battery_mv();
        let recovery_mv = min_mv.saturating_add(self.config.battery_hysteresis_mv);
        if mv >= recovery_mv {
            self.low_voltage_tripped = false;
            self.low_voltage_since_ms = None;
        } else if mv >= min_mv {
            // Recovered above cutoff before debounce expired -> cancel transient timer.
            self.low_voltage_since_ms = None;
        } else if self.low_voltage_since_ms.is_none() {
            self.low_voltage_since_ms = Some(now_ms);
        }
    }

    /// Strict fail-closed check for ENTERING headless pre-wake (P0-4 + P1-8):
    /// requires a fresh, plausible battery sample above threshold (+ hysteresis if previously tripped).
    fn is_battery_healthy_for_entry(&self, now_ms: u64) -> bool {
        let Some((mv, sampled_ms)) = self.last_battery_sample else {
            return false;
        };
        if !is_plausible_battery_mv(mv) {
            return false;
        }
        if now_ms.saturating_sub(sampled_ms) > self.config.battery_ttl_ms {
            return false;
        }
        let min_mv = self.config.effective_min_battery_mv();
        let required_mv = if self.low_voltage_tripped {
            min_mv.saturating_add(self.config.battery_hysteresis_mv)
        } else {
            min_mv
        };
        mv >= required_mv
    }

    /// Check sustained low voltage (with 1.5 s solenoid-dip debounce) AND telemetry staleness
    /// (`> battery_ttl_ms`) during active `HeadlessPreWake`.
    fn evaluate_active_prewake_voltage(
        &mut self,
        now_ms: u64,
        actions: &mut Vec<PreWakeAction>,
    ) -> bool {
        if !matches!(self.state, PreWakeState::HeadlessPreWake { .. }) || self.reverse_engaged {
            return false;
        }
        let min_mv = self.config.effective_min_battery_mv();
        let Some((mv, sampled_ms)) = self.last_battery_sample else {
            // Missing or rejected implausible (e.g. CAN SNA 0xFFFF) telemetry -> debounced abort
            let since = *self.low_voltage_since_ms.get_or_insert(now_ms);
            if now_ms.saturating_sub(since) >= self.config.low_voltage_debounce_ms {
                self.begin_powerdown(now_ms, ShutdownReason::LowVoltage, actions);
                return true;
            }
            return false;
        };
        if !is_plausible_battery_mv(mv) || mv < min_mv {
            let since = *self.low_voltage_since_ms.get_or_insert(now_ms);
            if now_ms.saturating_sub(since) >= self.config.low_voltage_debounce_ms {
                self.low_voltage_tripped = true;
                self.begin_powerdown(now_ms, ShutdownReason::LowVoltage, actions);
                return true;
            }
            return false;
        }
        // Plausible and >= min_mv: verify ATOD telemetry has not gone stale (> battery_ttl_ms)!
        if now_ms.saturating_sub(sampled_ms) > self.config.battery_ttl_ms {
            self.begin_powerdown(now_ms, ShutdownReason::LowVoltage, actions);
            return true;
        }
        self.low_voltage_since_ms = None;
        false
    }

    fn accumulate_prewake_elapsed(&mut self, now_ms: u64) {
        if let Some(entered) = self.prewake_entered_ms.take() {
            let elapsed = now_ms.saturating_sub(entered);
            self.cumulative_prewake_ms = self.cumulative_prewake_ms.saturating_add(elapsed);
            self.last_prewake_end_ms = Some(now_ms);
        }
        self.prewake_deadline_ms = None;
    }

    fn emit_backlight(
        &mut self,
        brightness: u16,
        ramp_ms: u32,
        reason: BacklightReason,
        actions: &mut Vec<PreWakeAction>,
    ) {
        let clamped = brightness.min(MAX_HARDWARE_BRIGHTNESS);
        self.current_backlight = clamped;
        actions.push(PreWakeAction::SetBacklight {
            brightness: clamped,
            ramp_ms,
            reason,
        });
    }

    fn emit_stealth_audio_mute(&mut self, muted: bool, actions: &mut Vec<PreWakeAction>) {
        self.audio_muted = muted;
        actions.push(PreWakeAction::SetStealthAudioMute { muted });
    }

    fn ensure_services_started(&mut self, actions: &mut Vec<PreWakeAction>) {
        if !self.prewake_services_started {
            self.prewake_services_started = true;
            actions.push(PreWakeAction::StartVpuPrewarm);
            actions.push(PreWakeAction::StartRadioStack);
            actions.push(PreWakeAction::EnableBtAutoPage);
        }
    }

    fn handle_door_unlock(&mut self, now_ms: u64, actions: &mut Vec<PreWakeAction>) {
        if !self.config.enabled {
            return;
        }
        if self.reverse_engaged || self.is_acc_or_ign_on() {
            // Already active in Reverse or ACC/IGN ON; never darken the screen!
            return;
        }
        // Never pre-wake during Thermal shutdown.
        if matches!(
            self.state,
            PreWakeState::PoweringDown {
                reason: ShutdownReason::Thermal
            }
        ) {
            return;
        }

        match self.state {
            PreWakeState::HeadlessPreWake { .. } => {
                // Idempotent: do NOT extend the 12V battery deadline on repeated CAN door-unlock
                // or door-ajar frames; keep backlight strictly 0 and audio strictly muted.
                if self.current_backlight != 0 {
                    self.emit_backlight(0, 0, BacklightReason::HeadlessPreWakeDark, actions);
                }
                if !self.audio_muted {
                    self.emit_stealth_audio_mute(true, actions);
                }
                return;
            }
            PreWakeState::Revealing { .. }
            | PreWakeState::Awake
            | PreWakeState::ReverseOverride => return,
            PreWakeState::ColdSleep
            | PreWakeState::PreWakeTimedOut { .. }
            | PreWakeState::PoweringDown { .. } => {}
        }

        // P0-4: Enforce cumulative per-ignition-off pre-wake budget, attempt cap, & cooldown
        // so ajar doors or periodic CAN wakes can NEVER drain the 12V battery in an endless loop!
        if self.prewake_attempts_since_acc >= self.config.effective_max_attempts() {
            return;
        }
        let budget = self.config.effective_cumulative_budget_ms();
        let remaining_budget = budget.saturating_sub(self.cumulative_prewake_ms);
        if remaining_budget < MIN_PREWAKE_TIMEOUT_MS {
            return;
        }
        if let Some(last_end) = self.last_prewake_end_ms
            && now_ms.saturating_sub(last_end) < self.config.rewake_cooldown_ms
        {
            return;
        }

        // P0-4: Fail CLOSED on missing, stale, implausible (0xFFFF), or low battery voltage!
        if !self.is_battery_healthy_for_entry(now_ms) {
            if let Some((mv, _)) = self.last_battery_sample
                && mv < self.config.effective_min_battery_mv()
            {
                self.low_voltage_tripped = true;
            }
            self.begin_powerdown(now_ms, ShutdownReason::LowVoltage, actions);
            return;
        }

        let allowed_window = self.config.effective_timeout_ms().min(remaining_budget);
        let deadline_ms = now_ms.saturating_add(allowed_window);
        self.prewake_attempts_since_acc = self.prewake_attempts_since_acc.saturating_add(1);
        self.prewake_entered_ms = Some(now_ms);
        self.prewake_deadline_ms = Some(deadline_ms);
        self.low_voltage_since_ms = None;
        self.pending_shutdown_reason = None;
        self.state = PreWakeState::HeadlessPreWake {
            entered_ms: now_ms,
            deadline_ms,
            carplay_ready: self.carplay_ready,
        };
        // Force backlight strictly to 0 and audio strictly muted BEFORE bringing up VPU/radio!
        self.emit_backlight(0, 0, BacklightReason::HeadlessPreWakeDark, actions);
        self.emit_stealth_audio_mute(true, actions);
        actions.push(PreWakeAction::HalPower(PowerCommand::SetPowerHold {
            hold: true,
        }));
        self.ensure_services_started(actions);
    }

    fn handle_power_state_change(&mut self, now_ms: u64, actions: &mut Vec<PreWakeAction>) {
        if self.is_acc_or_ign_on() {
            // Driver actually started the car -> reset ignition-off cumulative pre-wake budget!
            self.prewake_attempts_since_acc = 0;
            self.cumulative_prewake_ms = 0;
            self.last_prewake_end_ms = None;
            self.prewake_entered_ms = None;
            self.prewake_deadline_ms = None;

            // P1-1: Only clear AccOff shutdown on ACC ON; NEVER discard an active Thermal shutdown!
            if self.pending_shutdown_reason == Some(ShutdownReason::AccOff) {
                self.pending_shutdown_reason = None;
            }
            if matches!(
                self.state,
                PreWakeState::PoweringDown {
                    reason: ShutdownReason::Thermal
                }
            ) || self.pending_shutdown_reason == Some(ShutdownReason::Thermal)
            {
                return;
            }

            if self.reverse_engaged {
                // Reverse holds screen priority while engaged; services can still warm up and
                // audio stealth mute lifts once ACC/IGN is ON.
                self.ensure_services_started(actions);
                if self.audio_muted {
                    self.emit_stealth_audio_mute(false, actions);
                }
                return;
            }
            match self.state {
                PreWakeState::Awake | PreWakeState::Revealing { .. } => {}
                _ => {
                    let target = self.config.effective_normal_brightness();
                    self.state = PreWakeState::Revealing {
                        started_ms: now_ms,
                        target_brightness: target,
                        carplay_ready: self.carplay_ready,
                    };
                    actions.push(PreWakeAction::HalPower(PowerCommand::SetPowerHold {
                        hold: true,
                    }));
                    actions.push(PreWakeAction::HalPower(PowerCommand::SignalNormalMode));
                    self.ensure_services_started(actions);
                    self.emit_stealth_audio_mute(false, actions);
                    self.emit_backlight(
                        target,
                        self.config.reveal_ramp_ms,
                        BacklightReason::AccReveal,
                        actions,
                    );
                }
            }
        } else {
            // ACC & IGN both OFF: clear cached running-alternator voltage so stale 14.2 V
            // readings can NEVER authorize future headless pre-wake (P0-4)!
            self.last_battery_sample = None;
            if self.reverse_engaged {
                // FMVSS 111: remember AccOff (without downgrading Thermal/LowVoltage!),
                // and NEVER darken or power down while in Reverse!
                if self.pending_shutdown_reason.is_none() {
                    self.pending_shutdown_reason = Some(ShutdownReason::AccOff);
                }
                return;
            }
            if matches!(
                self.state,
                PreWakeState::Awake | PreWakeState::Revealing { .. }
            ) {
                self.begin_powerdown(now_ms, ShutdownReason::AccOff, actions);
            }
        }
    }

    fn handle_reverse(&mut self, now_ms: u64, engaged: bool, actions: &mut Vec<PreWakeAction>) {
        if engaged == self.reverse_engaged {
            return;
        }
        self.reverse_engaged = engaged;
        if engaged {
            // P1-1: Preserve any active Thermal/LowVoltage/AccOff shutdown reason across Reverse
            // so a brief Reverse shift can never drop an active safety shutdown!
            if let PreWakeState::PoweringDown { reason } = self.state {
                self.pending_shutdown_reason = Some(reason);
            } else if matches!(self.state, PreWakeState::PreWakeTimedOut { .. })
                && self.pending_shutdown_reason.is_none()
            {
                self.pending_shutdown_reason = Some(ShutdownReason::AccOff);
            }
            // FMVSS 111 unconditional 0 ms wake & sleep-inhibit from ANY state!
            self.state = PreWakeState::ReverseOverride;
            actions.push(PreWakeAction::HalPower(PowerCommand::SetPowerHold {
                hold: true,
            }));
            actions.push(PreWakeAction::EnterReverseCameraImmediate);
            self.emit_backlight(
                self.config.effective_reverse_brightness(),
                0,
                BacklightReason::ReverseImmediateFmvss111,
                actions,
            );
        } else {
            actions.push(PreWakeAction::ExitReverseCamera);
            // P1-1: Thermal shutdown takes precedence over normal Awake once Reverse disengages!
            if self.pending_shutdown_reason == Some(ShutdownReason::Thermal) {
                let reason = self.pending_shutdown_reason.take().unwrap();
                self.begin_powerdown(now_ms, reason, actions);
            } else if self.is_acc_or_ign_on() {
                if self.pending_shutdown_reason == Some(ShutdownReason::AccOff) {
                    self.pending_shutdown_reason = None;
                }
                let target = self.config.effective_normal_brightness();
                self.state = PreWakeState::Awake;
                actions.push(PreWakeAction::HalPower(PowerCommand::SignalNormalMode));
                self.ensure_services_started(actions);
                if self.audio_muted {
                    self.emit_stealth_audio_mute(false, actions);
                }
                self.emit_backlight(target, 0, BacklightReason::AccReveal, actions);
            } else if let Some(reason) = self.pending_shutdown_reason.take() {
                self.begin_powerdown(now_ms, reason, actions);
            } else if let (Some(entered_ms), Some(deadline_ms)) =
                (self.prewake_entered_ms, self.prewake_deadline_ms)
            {
                if now_ms >= deadline_ms {
                    self.timeout_prewake(now_ms, actions);
                } else if self.is_battery_healthy_for_entry(now_ms) {
                    // Return to stealth headless pre-wake (screen dark + audio muted again!).
                    self.state = PreWakeState::HeadlessPreWake {
                        entered_ms,
                        deadline_ms,
                        carplay_ready: self.carplay_ready,
                    };
                    self.emit_backlight(0, 0, BacklightReason::HeadlessPreWakeDark, actions);
                    self.emit_stealth_audio_mute(true, actions);
                } else {
                    if let Some((mv, _)) = self.last_battery_sample
                        && mv < self.config.effective_min_battery_mv()
                    {
                        self.low_voltage_tripped = true;
                    }
                    self.begin_powerdown(now_ms, ShutdownReason::LowVoltage, actions);
                }
            } else {
                self.begin_powerdown(now_ms, ShutdownReason::AccOff, actions);
            }
        }
    }

    fn handle_shutdown_request(
        &mut self,
        now_ms: u64,
        reason: ShutdownReason,
        actions: &mut Vec<PreWakeAction>,
    ) {
        if reason == ShutdownReason::LowVoltage {
            self.low_voltage_tripped = true;
        }
        if self.reverse_engaged {
            // FMVSS 111: defer shutdown until Reverse disengages (never downgrade Thermal!).
            if self.pending_shutdown_reason != Some(ShutdownReason::Thermal) {
                self.pending_shutdown_reason = Some(reason);
            }
            return;
        }
        self.begin_powerdown(now_ms, reason, actions);
    }

    fn handle_tick(&mut self, now_ms: u64, actions: &mut Vec<PreWakeAction>) {
        match self.state {
            PreWakeState::HeadlessPreWake { deadline_ms, .. } => {
                // If an active low-voltage debounce has already matured, abort with LowVoltage;
                // otherwise check bounded pre-wake deadline before staleness so normal timeout
                // expiration reports PreWakeTimedOut cleanly.
                if let Some(since) = self.low_voltage_since_ms
                    && now_ms.saturating_sub(since) >= self.config.low_voltage_debounce_ms
                    && self.evaluate_active_prewake_voltage(now_ms, actions)
                {
                    return;
                }
                if now_ms >= deadline_ms {
                    self.timeout_prewake(now_ms, actions);
                    return;
                }
                let _ = self.evaluate_active_prewake_voltage(now_ms, actions);
            }
            PreWakeState::Revealing { started_ms, .. }
                if now_ms.saturating_sub(started_ms) >= u64::from(self.config.reveal_ramp_ms) =>
            {
                self.state = PreWakeState::Awake;
            }
            _ => {}
        }
    }

    fn timeout_prewake(&mut self, now_ms: u64, actions: &mut Vec<PreWakeAction>) {
        self.accumulate_prewake_elapsed(now_ms);
        self.last_battery_sample = None;
        self.low_voltage_since_ms = None;
        self.state = PreWakeState::PreWakeTimedOut {
            timed_out_ms: now_ms,
        };
        self.stop_services_and_release_power(actions);
    }

    fn begin_powerdown(
        &mut self,
        now_ms: u64,
        reason: ShutdownReason,
        actions: &mut Vec<PreWakeAction>,
    ) {
        // P1-1 & P0-4: Clear pre-wake window & cached voltage cleanly on powerdown.
        self.accumulate_prewake_elapsed(now_ms);
        self.last_battery_sample = None;
        self.low_voltage_since_ms = None;
        self.state = PreWakeState::PoweringDown { reason };
        self.stop_services_and_release_power(actions);
    }

    fn stop_services_and_release_power(&mut self, actions: &mut Vec<PreWakeAction>) {
        if self.prewake_services_started {
            self.prewake_services_started = false;
            actions.push(PreWakeAction::StopPreWakeServices);
        }
        self.emit_stealth_audio_mute(true, actions);
        self.emit_backlight(0, 0, BacklightReason::PowerdownDark, actions);
        actions.push(PreWakeAction::HalPower(PowerCommand::SetPowerHold {
            hold: false,
        }));
        actions.push(PreWakeAction::HalPower(PowerCommand::SignalPowerdownReady));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::ReverseSource;

    #[test]
    fn door_unlock_prewake_keeps_backlight_zero_until_acc_on() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        let acts = ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_400),
            },
        );
        assert!(matches!(
            ctrl.state(),
            PreWakeState::HeadlessPreWake {
                entered_ms: 1_000,
                deadline_ms: 46_000,
                carplay_ready: false
            }
        ));
        assert_eq!(ctrl.current_backlight(), 0);
        assert!(acts.contains(&PreWakeAction::SetBacklight {
            brightness: 0,
            ramp_ms: 0,
            reason: BacklightReason::HeadlessPreWakeDark,
        }));
        assert!(acts.contains(&PreWakeAction::StartVpuPrewarm));
        assert!(acts.contains(&PreWakeAction::StartRadioStack));
        assert!(acts.contains(&PreWakeAction::EnableBtAutoPage));

        // CarPlay finishes negotiating while still headless — backlight stays 0!
        let cp_acts = ctrl.handle_event(
            5_200,
            PreWakeEvent::CarPlayStreamReady {
                first_frame_ready: true,
            },
        );
        assert!(cp_acts.is_empty());
        assert_eq!(ctrl.current_backlight(), 0);
        assert!(ctrl.is_carplay_ready());

        // Driver pushes Start button (ACC ON) at t=8000ms -> smooth reveal with CarPlay ready!
        let reveal_acts = ctrl.handle_event(
            8_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::AccChanged { on: true })),
        );
        assert!(matches!(
            ctrl.state(),
            PreWakeState::Revealing {
                started_ms: 8_000,
                carplay_ready: true,
                ..
            }
        ));
        assert_eq!(ctrl.current_backlight(), 3800);
        assert!(reveal_acts.contains(&PreWakeAction::SetBacklight {
            brightness: 3800,
            ramp_ms: 250,
            reason: BacklightReason::AccReveal,
        }));
        assert!(reveal_acts.contains(&PreWakeAction::HalPower(PowerCommand::SignalNormalMode)));

        // Reveal completes automatically after ramp_ms
        ctrl.handle_event(8_250, PreWakeEvent::Tick);
        assert_eq!(ctrl.state(), PreWakeState::Awake);
    }

    #[test]
    fn p0_4_cumulative_budget_prevents_infinite_drain_loop_and_fails_closed_on_missing_or_sna_voltage()
    {
        // Try setting 5-minute timeout & 0 mV floor -> MUST clamp to 90s and 11_500 mV!
        let cfg = PreWakeConfig {
            prewake_timeout_ms: 300_000,
            min_battery_mv: 0,
            ..Default::default()
        };
        assert_eq!(cfg.effective_timeout_ms(), MAX_PREWAKE_TIMEOUT_MS);
        assert_eq!(cfg.effective_min_battery_mv(), HARD_MIN_BATTERY_MV);

        // Missing battery telemetry (None) -> FAILS CLOSED!
        let mut ctrl = PreWakeController::new(cfg);
        let missing_acts = ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake { battery_mv: None },
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(!missing_acts.contains(&PreWakeAction::StartRadioStack));

        // CAN SNA 0xFFFF (65_535 mV) -> FAILS CLOSED!
        let sna_acts = ctrl.handle_event(
            2_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(0xFFFF),
            },
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(!sna_acts.contains(&PreWakeAction::StartRadioStack));

        // Stale voltage (> battery_ttl_ms old) -> FAILS CLOSED!
        let mut ctrl2 = PreWakeController::new(PreWakeConfig::default());
        ctrl2.handle_event(1_000, PreWakeEvent::BatteryVoltageMv(14_200));
        let stale_acts = ctrl2.handle_event(
            20_000,
            PreWakeEvent::CanDoorUnlockWake { battery_mv: None },
        );
        assert_eq!(
            ctrl2.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(!stale_acts.contains(&PreWakeAction::StartRadioStack));

        // Cumulative 90 s off-cycle budget prevents infinite ajar-door re-entry!
        let mut ctrl3 = PreWakeController::new(PreWakeConfig::default());
        // Attempt 1 (45 s)
        ctrl3.handle_event(
            10_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_500),
            },
        );
        assert_eq!(ctrl3.remaining_prewake_ms(10_000), Some(45_000));
        // Repeated CAN spam during attempt 1 does NOT extend deadline!
        ctrl3.handle_event(
            30_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_500),
            },
        );
        assert_eq!(ctrl3.remaining_prewake_ms(30_000), Some(25_000));
        ctrl3.handle_event(55_000, PreWakeEvent::Tick);
        assert_eq!(
            ctrl3.state(),
            PreWakeState::PreWakeTimedOut {
                timed_out_ms: 55_000
            }
        );

        // Inside 30 s cooldown -> blocked!
        assert!(
            ctrl3
                .handle_event(
                    60_000,
                    PreWakeEvent::CanDoorUnlockWake {
                        battery_mv: Some(12_500),
                    },
                )
                .is_empty()
        );

        // Attempt 2 after cooldown (45 s, consuming remaining 45 s of 90 s cumulative budget)
        ctrl3.handle_event(
            90_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_500),
            },
        );
        assert!(matches!(
            ctrl3.state(),
            PreWakeState::HeadlessPreWake { .. }
        ));
        ctrl3.handle_event(135_000, PreWakeEvent::Tick);
        assert_eq!(
            ctrl3.state(),
            PreWakeState::PreWakeTimedOut {
                timed_out_ms: 135_000
            }
        );

        // Attempt 3 (even hours later!) MUST BE BLOCKED until ACC/IGN turns ON!
        assert!(
            ctrl3
                .handle_event(
                    500_000,
                    PreWakeEvent::CanDoorUnlockWake {
                        battery_mv: Some(12_500),
                    },
                )
                .is_empty()
        );
        assert_eq!(
            ctrl3.state(),
            PreWakeState::PreWakeTimedOut {
                timed_out_ms: 135_000
            }
        );
    }

    #[test]
    fn p1_8_solenoid_dip_debounce_and_hysteresis_on_low_voltage_recovery() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_400),
            },
        );

        // Brief 500 ms door-lock solenoid dip to 11_400 mV (< 1_500 ms debounce) -> survives!
        assert!(
            ctrl.handle_event(2_000, PreWakeEvent::BatteryVoltageMv(11_400))
                .is_empty()
        );
        assert!(ctrl.handle_event(2_500, PreWakeEvent::Tick).is_empty());
        assert!(matches!(ctrl.state(), PreWakeState::HeadlessPreWake { .. }));

        // Recovers to 12_200 mV -> cancels debounce cleanly!
        ctrl.handle_event(2_600, PreWakeEvent::BatteryVoltageMv(12_200));
        assert!(ctrl.handle_event(5_000, PreWakeEvent::Tick).is_empty());
        assert!(matches!(ctrl.state(), PreWakeState::HeadlessPreWake { .. }));

        // Sustained sag >= 1_500 ms -> aborts pre-wake and latches hysteresis (+400 mV -> 12_200 mV)!
        ctrl.handle_event(6_000, PreWakeEvent::BatteryVoltageMv(11_500));
        let sag_acts = ctrl.handle_event(7_500, PreWakeEvent::Tick);
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(sag_acts.contains(&PreWakeAction::StopPreWakeServices));

        // After cooldown, 11_900 mV (below 11_800 + 400 = 12_200 mV hysteresis!) still rejected!
        ctrl.handle_event(
            40_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(11_900),
            },
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );

        // At 12_300 mV (>= 12_200 mV hysteresis), pre-wake is permitted again!
        ctrl.handle_event(
            45_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_300),
            },
        );
        assert!(matches!(ctrl.state(), PreWakeState::HeadlessPreWake { .. }));
    }

    #[test]
    fn p1_1_reverse_preserves_thermal_and_low_voltage_shutdown_across_shift() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_300),
            },
        );
        // Thermal shutdown triggers during pre-wake!
        ctrl.handle_event(
            2_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::Thermal,
                deadline_ms: 500,
            })),
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::Thermal
            }
        );

        // FMVSS 111: Reverse still wakes camera immediately at 0 ms even during Thermal shutdown!
        let rev_on = ctrl.handle_event(
            2_100,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            })),
        );
        assert_eq!(ctrl.state(), PreWakeState::ReverseOverride);
        assert!(rev_on.contains(&PreWakeAction::EnterReverseCameraImmediate));

        // Even if ACC turns ON during Reverse, Thermal shutdown is NOT lost!
        ctrl.handle_event(
            2_200,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::AccChanged { on: true })),
        );
        assert_eq!(ctrl.state(), PreWakeState::ReverseOverride);

        // When Reverse disengages, Thermal shutdown resumes immediately instead of pre-waking!
        let rev_off = ctrl.handle_event(
            2_500,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: false,
                source: ReverseSource::Gpio,
            })),
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::Thermal
            }
        );
        assert!(rev_off.contains(&PreWakeAction::HalPower(
            PowerCommand::SignalPowerdownReady
        )));
    }

    #[test]
    fn fmvss111_reverse_overrides_headless_prewake_and_inhibits_shutdown_in_0ms() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_300),
            },
        );
        assert_eq!(ctrl.current_backlight(), 0);

        // Reverse engages while still in headless pre-wake!
        let rev_on = ctrl.handle_event(
            2_000,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            })),
        );
        assert_eq!(ctrl.state(), PreWakeState::ReverseOverride);
        assert!(ctrl.current_backlight() >= MIN_REVERSE_BRIGHTNESS);
        assert!(rev_on.contains(&PreWakeAction::EnterReverseCameraImmediate));
        assert!(rev_on.contains(&PreWakeAction::SetBacklight {
            brightness: 4200,
            ramp_ms: 0,
            reason: BacklightReason::ReverseImmediateFmvss111,
        }));

        // Even if pre-wake timeout elapses AND a shutdown request arrives, Reverse stays ON!
        assert!(ctrl.handle_event(999_000, PreWakeEvent::Tick).is_empty());
        assert_eq!(ctrl.state(), PreWakeState::ReverseOverride);

        let shut_acts = ctrl.handle_event(
            999_100,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::AccOff,
                deadline_ms: 500,
            })),
        );
        assert!(shut_acts.is_empty());
        assert_eq!(ctrl.state(), PreWakeState::ReverseOverride);

        // Once Reverse disengages (and ACC is still OFF), deferred powerdown executes cleanly!
        let rev_off = ctrl.handle_event(
            999_500,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: false,
                source: ReverseSource::Gpio,
            })),
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::AccOff
            }
        );
        assert!(rev_off.contains(&PreWakeAction::ExitReverseCamera));
        assert!(rev_off.contains(&PreWakeAction::HalPower(
            PowerCommand::SignalPowerdownReady
        )));
    }

    #[test]
    fn reverse_release_before_prewake_deadline_returns_to_stealth_dark() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_300),
            },
        );
        ctrl.handle_event(
            2_000,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            })),
        );
        assert!(ctrl.current_backlight() >= MIN_REVERSE_BRIGHTNESS);

        // Reverse disengages at t=4s (well before 46s deadline, voltage fresh) -> dark again!
        let acts = ctrl.handle_event(
            4_000,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: false,
                source: ReverseSource::Gpio,
            })),
        );
        assert!(matches!(ctrl.state(), PreWakeState::HeadlessPreWake { .. }));
        assert_eq!(ctrl.current_backlight(), 0);
        assert!(acts.contains(&PreWakeAction::SetBacklight {
            brightness: 0,
            ramp_ms: 0,
            reason: BacklightReason::HeadlessPreWakeDark,
        }));
    }

    #[test]
    fn disabled_prewake_ignores_door_unlock_but_honors_acc_and_reverse() {
        let cfg = PreWakeConfig {
            enabled: false,
            ..Default::default()
        };
        let mut ctrl = PreWakeController::new(cfg);
        assert!(
            ctrl.handle_event(
                1_000,
                PreWakeEvent::CanDoorUnlockWake {
                    battery_mv: Some(12_500),
                }
            )
            .is_empty()
        );
        assert_eq!(ctrl.state(), PreWakeState::ColdSleep);

        let acc_acts = ctrl.handle_event(
            2_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::AccChanged { on: true })),
        );
        assert!(matches!(ctrl.state(), PreWakeState::Revealing { .. }));
        assert!(acc_acts.contains(&PreWakeAction::StartVpuPrewarm));
        assert!(acc_acts.contains(&PreWakeAction::StartRadioStack));
    }

    #[test]
    fn hal_battery_voltage_and_door_unlock_events_enforce_stealth_mute_stale_and_u32_overflow() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        assert!(ctrl.is_audio_muted());

        // Overflow attack: 65_536 + 12_400 = 77_936 mV must NOT truncate to plausible 12_400 mV!
        ctrl.handle_event(
            1_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::BatteryVoltageMv {
                voltage_mv: 65_536 + 12_400,
            })),
        );
        ctrl.handle_event(
            1_100,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::DoorUnlockWake)),
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(ctrl.is_audio_muted());

        // Calibrated HAL BatteryVoltageMv + HAL DoorUnlockWake -> stealth dark + stealth audio muted!
        let mut ctrl2 = PreWakeController::new(PreWakeConfig::default());
        ctrl2.handle_event(
            1_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::BatteryVoltageMv {
                voltage_mv: 12_400,
            })),
        );
        let acts = ctrl2.handle_event(
            1_100,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::DoorUnlockWake)),
        );
        assert!(matches!(ctrl2.state(), PreWakeState::HeadlessPreWake { .. }));
        assert_eq!(ctrl2.current_backlight(), 0);
        assert!(ctrl2.is_audio_muted());
        assert!(acts.contains(&PreWakeAction::SetStealthAudioMute { muted: true }));

        // If ATOD telemetry goes stale (>10_000 ms) mid-pre-wake before deadline, fail closed!
        let stale_acts = ctrl2.handle_event(11_001, PreWakeEvent::Tick);
        assert_eq!(
            ctrl2.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(ctrl2.is_audio_muted());
        assert!(stale_acts.contains(&PreWakeAction::StopPreWakeServices));
        assert!(stale_acts.contains(&PreWakeAction::HalPower(
            PowerCommand::SignalPowerdownReady
        )));

        // Fresh pre-wake followed by ACC ON lifts stealth audio mute cleanly!
        let mut ctrl3 = PreWakeController::new(PreWakeConfig::default());
        ctrl3.handle_event(
            1_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::BatteryVoltageMv {
                voltage_mv: 12_500,
            })),
        );
        ctrl3.handle_event(
            1_050,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::DoorUnlockWake)),
        );
        assert!(ctrl3.is_audio_muted());
        let acc_acts = ctrl3.handle_event(
            3_000,
            PreWakeEvent::Hal(CarEvent::Power(PowerEvent::AccChanged { on: true })),
        );
        assert!(!ctrl3.is_audio_muted());
        assert!(acc_acts.contains(&PreWakeAction::SetStealthAudioMute { muted: false }));
    }
}
