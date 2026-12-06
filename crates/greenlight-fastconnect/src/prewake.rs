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
//!    entire duration Reverse remains active.
//! 3. **12V Battery Protection:** Pre-wake is strictly bounded by `prewake_timeout_ms`
//!    (hard-capped at [`MAX_PREWAKE_TIMEOUT_MS`]) and low-voltage protection
//!    (`min_battery_mv`). If the driver unlocks the door and walks away without starting
//!    the vehicle, pre-wake tears down cleanly and releases `PowerHold(false)`.

use greenlight_hal::{
    CameraEvent, CarEvent, IgnitionState, PowerCommand, PowerEvent, ShutdownReason,
};
use serde::{Deserialize, Serialize};

/// Hard safety ceiling (90 s) on unattended headless pre-wake to protect the 12V battery.
pub const MAX_PREWAKE_TIMEOUT_MS: u64 = 90_000;
/// Minimum valid pre-wake timeout (5 s).
pub const MIN_PREWAKE_TIMEOUT_MS: u64 = 5_000;
/// Minimum safe brightness for FMVSS 111 reverse camera visibility (0..=5000 hardware scale).
pub const MIN_REVERSE_BRIGHTNESS: u16 = 2500;
/// Maximum LVDS hardware backlight value on Mazda Gen-1 CMU.
pub const MAX_HARDWARE_BRIGHTNESS: u16 = 5000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PreWakeConfig {
    /// Whether door-unlock headless pre-wake is enabled.
    pub enabled: bool,
    /// Maximum unattended headless pre-wake duration before battery-safe powerdown (ms).
    /// Clamped to `[MIN_PREWAKE_TIMEOUT_MS, MAX_PREWAKE_TIMEOUT_MS]`.
    pub prewake_timeout_ms: u64,
    /// Minimum 12V rail voltage (mV) required to enter or remain in headless pre-wake.
    pub min_battery_mv: u16,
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
            min_battery_mv: 11_800,
            reveal_ramp_ms: 250,
            normal_brightness: 3800,
            reverse_brightness: 4200,
        }
    }
}

impl PreWakeConfig {
    /// Returns the battery-safe clamped pre-wake timeout in milliseconds.
    pub fn effective_timeout_ms(&self) -> u64 {
        self.prewake_timeout_ms
            .clamp(MIN_PREWAKE_TIMEOUT_MS, MAX_PREWAKE_TIMEOUT_MS)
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
    /// Periodic monotonic clock tick (drives bounded pre-wake deadline).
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
    last_battery_mv: Option<u16>,
    prewake_services_started: bool,
    prewake_entered_ms: Option<u64>,
    prewake_deadline_ms: Option<u64>,
    pending_shutdown_reason: Option<ShutdownReason>,
    current_backlight: u16,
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
            last_battery_mv: None,
            prewake_services_started: false,
            prewake_entered_ms: None,
            prewake_deadline_ms: None,
            pending_shutdown_reason: None,
            current_backlight: 0,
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
                    self.last_battery_mv = Some(mv);
                }
                self.handle_door_unlock(now_ms, &mut actions);
            }
            PreWakeEvent::BatteryVoltageMv(mv) => {
                self.last_battery_mv = Some(mv);
                if mv < self.config.min_battery_mv
                    && matches!(self.state, PreWakeState::HeadlessPreWake { .. })
                    && !self.reverse_engaged
                {
                    self.begin_powerdown(ShutdownReason::LowVoltage, &mut actions);
                }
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
                    self.handle_shutdown_request(reason, &mut actions);
                }
                _ => {}
            },
        }
        actions
    }

    fn is_battery_low(&self) -> bool {
        self.last_battery_mv
            .map(|mv| mv < self.config.min_battery_mv)
            .unwrap_or(false)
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
        if self.is_battery_low() {
            self.begin_powerdown(ShutdownReason::LowVoltage, actions);
            return;
        }

        match self.state {
            PreWakeState::ColdSleep
            | PreWakeState::PreWakeTimedOut { .. }
            | PreWakeState::PoweringDown {
                reason: ShutdownReason::AccOff,
            } => {
                let deadline_ms = now_ms.saturating_add(self.config.effective_timeout_ms());
                self.prewake_entered_ms = Some(now_ms);
                self.prewake_deadline_ms = Some(deadline_ms);
                self.pending_shutdown_reason = None;
                self.state = PreWakeState::HeadlessPreWake {
                    entered_ms: now_ms,
                    deadline_ms,
                    carplay_ready: self.carplay_ready,
                };
                // Force backlight strictly to 0 BEFORE bringing up VPU/radio!
                self.emit_backlight(0, 0, BacklightReason::HeadlessPreWakeDark, actions);
                actions.push(PreWakeAction::HalPower(PowerCommand::SetPowerHold {
                    hold: true,
                }));
                self.ensure_services_started(actions);
            }
            PreWakeState::HeadlessPreWake { .. } => {
                // Idempotent: do NOT extend the 12V battery deadline infinitely on repeated
                // CAN door-unlock / ajar frames; keep backlight strictly 0.
                if self.current_backlight != 0 {
                    self.emit_backlight(0, 0, BacklightReason::HeadlessPreWakeDark, actions);
                }
            }
            PreWakeState::Revealing { .. }
            | PreWakeState::Awake
            | PreWakeState::ReverseOverride
            | PreWakeState::PoweringDown { .. } => {}
        }
    }

    fn handle_power_state_change(&mut self, now_ms: u64, actions: &mut Vec<PreWakeAction>) {
        if self.is_acc_or_ign_on() {
            self.pending_shutdown_reason = None;
            if self.reverse_engaged {
                // Reverse holds screen priority while engaged; services can still warm up.
                self.ensure_services_started(actions);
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
                    self.emit_backlight(
                        target,
                        self.config.reveal_ramp_ms,
                        BacklightReason::AccReveal,
                        actions,
                    );
                }
            }
        } else {
            // ACC & IGN both OFF.
            if self.reverse_engaged {
                // FMVSS 111: remember AccOff, but NEVER darken or power down while in Reverse!
                self.pending_shutdown_reason = Some(ShutdownReason::AccOff);
                return;
            }
            if matches!(
                self.state,
                PreWakeState::Awake | PreWakeState::Revealing { .. }
            ) {
                self.begin_powerdown(ShutdownReason::AccOff, actions);
            }
        }
    }

    fn handle_reverse(&mut self, now_ms: u64, engaged: bool, actions: &mut Vec<PreWakeAction>) {
        if engaged == self.reverse_engaged {
            return;
        }
        self.reverse_engaged = engaged;
        if engaged {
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
            if self.is_acc_or_ign_on() {
                let target = self.config.effective_normal_brightness();
                self.state = PreWakeState::Awake;
                actions.push(PreWakeAction::HalPower(PowerCommand::SignalNormalMode));
                self.ensure_services_started(actions);
                self.emit_backlight(target, 0, BacklightReason::AccReveal, actions);
            } else if let Some(reason) = self.pending_shutdown_reason.take() {
                self.begin_powerdown(reason, actions);
            } else if let (Some(entered_ms), Some(deadline_ms)) =
                (self.prewake_entered_ms, self.prewake_deadline_ms)
            {
                if now_ms < deadline_ms && !self.is_battery_low() {
                    // Return to stealth headless pre-wake (screen dark again!).
                    self.state = PreWakeState::HeadlessPreWake {
                        entered_ms,
                        deadline_ms,
                        carplay_ready: self.carplay_ready,
                    };
                    self.emit_backlight(0, 0, BacklightReason::HeadlessPreWakeDark, actions);
                } else {
                    self.timeout_prewake(now_ms, actions);
                }
            } else {
                self.begin_powerdown(ShutdownReason::AccOff, actions);
            }
        }
    }

    fn handle_shutdown_request(&mut self, reason: ShutdownReason, actions: &mut Vec<PreWakeAction>) {
        if self.reverse_engaged {
            // FMVSS 111: defer shutdown until Reverse disengages!
            self.pending_shutdown_reason = Some(reason);
            return;
        }
        self.begin_powerdown(reason, actions);
    }

    fn handle_tick(&mut self, now_ms: u64, actions: &mut Vec<PreWakeAction>) {
        match self.state {
            PreWakeState::HeadlessPreWake { deadline_ms, .. } => {
                if self.is_battery_low() {
                    self.begin_powerdown(ShutdownReason::LowVoltage, actions);
                } else if now_ms >= deadline_ms {
                    self.timeout_prewake(now_ms, actions);
                }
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
        self.state = PreWakeState::PreWakeTimedOut {
            timed_out_ms: now_ms,
        };
        self.stop_services_and_release_power(actions);
    }

    fn begin_powerdown(&mut self, reason: ShutdownReason, actions: &mut Vec<PreWakeAction>) {
        self.state = PreWakeState::PoweringDown { reason };
        self.stop_services_and_release_power(actions);
    }

    fn stop_services_and_release_power(&mut self, actions: &mut Vec<PreWakeAction>) {
        if self.prewake_services_started {
            self.prewake_services_started = false;
            actions.push(PreWakeAction::StopPreWakeServices);
        }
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
    fn walk_away_timeout_protects_12v_battery_and_does_not_extend_on_spam() {
        let cfg = PreWakeConfig {
            prewake_timeout_ms: 300_000, // Try setting 5 minutes -> must clamp to 90s!
            ..Default::default()
        };
        assert_eq!(cfg.effective_timeout_ms(), MAX_PREWAKE_TIMEOUT_MS);

        let mut ctrl = PreWakeController::new(cfg);
        ctrl.handle_event(
            10_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_500),
            },
        );
        assert_eq!(ctrl.remaining_prewake_ms(10_000), Some(90_000));

        // Repeated CAN door-ajar frames at t=60s MUST NOT reset deadline!
        ctrl.handle_event(
            60_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_500),
            },
        );
        assert_eq!(ctrl.remaining_prewake_ms(60_000), Some(40_000));

        // Deadline expires at t=100_000ms -> stops services & releases PowerHold(false)!
        let acts = ctrl.handle_event(100_000, PreWakeEvent::Tick);
        assert_eq!(
            ctrl.state(),
            PreWakeState::PreWakeTimedOut {
                timed_out_ms: 100_000
            }
        );
        assert_eq!(ctrl.current_backlight(), 0);
        assert!(acts.contains(&PreWakeAction::StopPreWakeServices));
        assert!(acts.contains(&PreWakeAction::HalPower(PowerCommand::SetPowerHold {
            hold: false
        })));
        assert!(acts.contains(&PreWakeAction::HalPower(
            PowerCommand::SignalPowerdownReady
        )));
    }

    #[test]
    fn low_battery_voltage_aborts_prewake_immediately() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        let acts = ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(11_400),
            },
        );
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert_eq!(ctrl.current_backlight(), 0);
        assert!(!acts.contains(&PreWakeAction::StartRadioStack));
        assert!(acts.contains(&PreWakeAction::HalPower(PowerCommand::SetPowerHold {
            hold: false
        })));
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
        let tick_acts = ctrl.handle_event(999_000, PreWakeEvent::Tick);
        assert!(tick_acts.is_empty());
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
    fn battery_sag_mid_prewake_aborts_cleanly_and_reverse_recovers_from_powerdown() {
        let mut ctrl = PreWakeController::new(PreWakeConfig::default());
        ctrl.handle_event(
            1_000,
            PreWakeEvent::CanDoorUnlockWake {
                battery_mv: Some(12_400),
            },
        );
        assert!(matches!(ctrl.state(), PreWakeState::HeadlessPreWake { .. }));

        // Battery sags mid-prewake -> immediately aborts and releases power hold.
        let sag_acts = ctrl.handle_event(5_000, PreWakeEvent::BatteryVoltageMv(11_500));
        assert_eq!(
            ctrl.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(sag_acts.contains(&PreWakeAction::StopPreWakeServices));
        assert!(sag_acts.contains(&PreWakeAction::HalPower(PowerCommand::SetPowerHold {
            hold: false
        })));

        // FMVSS 111: Even from PoweringDown, Reverse wakes screen in 0ms!
        let rev_acts = ctrl.handle_event(
            5_100,
            PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            })),
        );
        assert_eq!(ctrl.state(), PreWakeState::ReverseOverride);
        assert!(rev_acts.contains(&PreWakeAction::EnterReverseCameraImmediate));
        assert!(rev_acts.contains(&PreWakeAction::HalPower(PowerCommand::SetPowerHold {
            hold: true
        })));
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

        // Reverse disengages at t=4s (well before 46s deadline) with ACC still OFF -> dark again!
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
}
