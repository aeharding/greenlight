//! Bounded Post-Drive Power-Hold state machine (Issue #4, Milestone 1 & Layer-2 HAL Migration).
//!
//! Strictly Layer-2 vehicle-agnostic: consumes [`greenlight_hal::CarEvent`] telemetry
//! (`PowerEvent::AccChanged`, `PowerEvent::BatteryVoltageMv`, `PowerEvent::ShutdownRequested`,
//! `CameraEvent::ReverseChanged`) emitted by any Layer-1 board HAL (e.g. Mazda Gen-1 VIP SPI
//! ATOD `0x0081`/`0x0083` decoded inside `greenlight-hal-mazda-gen1`).
//!
//! Safety guarantees:
//! 1. **Zero 12 V battery drain risk:** Enforces a strict wall-clock hold ceiling
//!    (default 90 s calibrated / 45 s uncalibrated, hard-capped at 180 s overall across
//!    quiesce + hold + teardown), a sustained low-voltage cutoff (`< 11_900 mV` across 2
//!    consecutive samples with `150 mV` recovery hysteresis), an immediate single-sample
//!    critical cutoff (`<= 11_500 mV` across all active post-drive states), fail-closed
//!    rejection of implausible `> 20_000 mV` readings, and mandatory stale-telemetry yield
//!    (`1–30 s`, never disabled) if calibrated voltage telemetry stops arriving.
//! 2. **Instant yield on HAL `ShutdownRequested` (e.g., VIP `MSG_SAFE_SHUTDOWN`):** Immediately
//!    aborts sync and emits `DisplayCommand::SetBrightness { level: 0 }`,
//!    `PowerCommand::SignalPowerdownReady`, and `PowerCommand::SetPowerHold { hold: false }`.
//! 3. **0.41 s ACC-OFF USB/SD power-cut sequencing:** Triggers removable storage RO quiesce
//!    immediately on `AccChanged { on: false }` BEFORE starting Home Wi-Fi STA sync.
//! 4. **FMVSS 111 unconditional Reverse inhibit:** Never darkens the display or drops
//!    power hold while hardware Reverse is engaged.

use greenlight_hal::{
    CameraEvent, CarEvent, DisplayCommand, MAX_PLAUSIBLE_BATTERY_MV, PowerCommand, PowerEvent,
};
use serde::{Deserialize, Serialize};

/// Whether Layer-1 vehicle HAL battery voltage telemetry is bench-calibrated.
///
/// - [`Self::Uncalibrated`]: Enforces the conservative [`UNCALIBRATED_MAX_HOLD_MS`] (45 s) ceiling
///   and does not expect calibrated [`PowerEvent::BatteryVoltageMv`] telemetry.
/// - [`Self::Calibrated`]: Permits up to [`ABSOLUTE_MAX_HOLD_MS`] (default 90 s) while enforcing
///   low-voltage cutoffs and the mandatory stale-telemetry guard.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum BatteryTelemetryMode {
    #[default]
    Uncalibrated,
    Calibrated,
}

impl BatteryTelemetryMode {
    pub const fn is_calibrated(self) -> bool {
        matches!(self, Self::Calibrated)
    }
}

/// Hard maximum post-drive hold ceiling (3 minutes — prevents runaway battery drain).
pub const ABSOLUTE_MAX_HOLD_MS: u64 = 180_000;

/// Conservative hold ceiling when ATOD voltage scaling is not yet bench-calibrated (45 s).
pub const UNCALIBRATED_MAX_HOLD_MS: u64 = 45_000;

/// Default calibrated post-drive hold ceiling (90 s — well inside stock Mazda 60–120 s budget).
pub const DEFAULT_CALIBRATED_HOLD_MS: u64 = 90_000;

/// Minimum allowable sustained low-voltage cutoff (11.5 V floor).
pub const MIN_LOW_VOLTAGE_CUTOFF_MV: u32 = 11_500;

/// Default sustained low-voltage cutoff (11.9 V — protects starter cranking reserve).
pub const DEFAULT_LOW_VOLTAGE_CUTOFF_MV: u32 = 11_900;

/// Default immediate single-sample critical voltage cutoff (11.5 V).
pub const DEFAULT_CRITICAL_VOLTAGE_MV: u32 = 11_500;

/// Hysteresis margin above `low_voltage_cutoff_mv` required to reset `low_voltage_streak` (150 mV).
/// Prevents ADC noise or Wi-Fi TX current ripple from defeating the 2-sample low-voltage cutoff.
pub const LOW_VOLTAGE_HYSTERESIS_MV: u32 = 150;

/// Maximum time allowed for removable SD/USB RO quiesce before 0.41 s USB rail drop.
pub const DEFAULT_STORAGE_QUIESCE_DEADLINE_MS: u64 = 250;

/// Timeout waiting for storage quiesce acknowledgment before proceeding with Wi-Fi STA sync.
pub const DEFAULT_STORAGE_QUIESCE_WAIT_MS: u64 = 350;

/// Hard upper bound for `storage_quiesce_wait_ms` (1 s).
pub const MAX_STORAGE_QUIESCE_WAIT_MS: u64 = 1_000;

/// Maximum time allowed for graceful Wi-Fi STA teardown before releasing VIP power hold.
pub const DEFAULT_TEARDOWN_TIMEOUT_MS: u64 = 1_500;

/// Hard upper bound for `teardown_timeout_ms` (5 s).
pub const MAX_TEARDOWN_TIMEOUT_MS: u64 = 5_000;

/// Minimum allowed calibrated ATOD stale timeout (1 s — never disabled).
pub const MIN_ATOD_STALE_TIMEOUT_MS: u64 = 1_000;

/// Maximum allowed calibrated ATOD stale timeout (30 s).
pub const MAX_ATOD_STALE_TIMEOUT_MS: u64 = 30_000;

/// Maximum consecutive low-voltage debounce samples (prevents misconfiguration disabling cutoff).
pub const MAX_LOW_VOLTAGE_DEBOUNCE: u8 = 5;

/// Default LVDS brightness restored on FMVSS 111 Reverse engage or ACC ON (Mazda Gen-1 day scale).
pub const DEFAULT_RESTORE_BRIGHTNESS: u16 = 5_000;

/// Minimum allowable restored LVDS brightness (matches Mazda Gen-1 `REVERSE_MIN_BRIGHTNESS`).
pub const MIN_RESTORE_BRIGHTNESS: u16 = 1_200;

/// Maximum allowable LVDS brightness (`LVDS_BRIGHTNESS_MAX`).
pub const MAX_RESTORE_BRIGHTNESS: u16 = 5_000;

/// Configuration for [`PostDriveController`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PostDrivePolicy {
    /// Whether post-drive Home Wi-Fi sync is enabled on ACC OFF.
    pub enabled: bool,
    /// Desired wall-clock hold ceiling in ms (clamped to `<= ABSOLUTE_MAX_HOLD_MS`,
    /// and `<= UNCALIBRATED_MAX_HOLD_MS` while ATOD is uncalibrated).
    pub max_hold_ms: u64,
    /// Sustained battery voltage cutoff in mV (requires `low_voltage_debounce` consecutive samples).
    pub low_voltage_cutoff_mv: u32,
    /// Immediate single-sample emergency voltage cutoff in mV.
    pub critical_voltage_mv: u32,
    /// Consecutive low-voltage samples before yielding (`1..=5`, default `2`).
    pub low_voltage_debounce: u8,
    /// If ATOD is calibrated and no voltage sample arrives for this long, yield cleanly (`1..=30 s`, default `15 s`).
    pub atod_stale_timeout_ms: u64,
    /// Removable SD/USB quiesce budget passed to `greenlight-persist` (default 250 ms < 410 ms cut, clamped `<= 1000 ms`).
    pub storage_quiesce_deadline_ms: u64,
    /// Max wait for storage quiesce completion before starting Wi-Fi sync (default 350 ms, clamped `<= 1000 ms`).
    pub storage_quiesce_wait_ms: u64,
    /// Max wait for Wi-Fi STA teardown before dropping VIP power hold (default 1500 ms, clamped `<= 5000 ms`).
    pub teardown_timeout_ms: u64,
    /// LVDS backlight brightness restored whenever Reverse engages or ACC returns ON (clamped `1200..=5000`).
    pub restore_brightness: u16,
}

impl Default for PostDrivePolicy {
    fn default() -> Self {
        Self {
            enabled: true,
            max_hold_ms: DEFAULT_CALIBRATED_HOLD_MS,
            low_voltage_cutoff_mv: DEFAULT_LOW_VOLTAGE_CUTOFF_MV,
            critical_voltage_mv: DEFAULT_CRITICAL_VOLTAGE_MV,
            low_voltage_debounce: 2,
            atod_stale_timeout_ms: 15_000,
            storage_quiesce_deadline_ms: DEFAULT_STORAGE_QUIESCE_DEADLINE_MS,
            storage_quiesce_wait_ms: DEFAULT_STORAGE_QUIESCE_WAIT_MS,
            teardown_timeout_ms: DEFAULT_TEARDOWN_TIMEOUT_MS,
            restore_brightness: DEFAULT_RESTORE_BRIGHTNESS,
        }
    }
}

impl PostDrivePolicy {
    /// Return a copy of this policy with all safety-critical bounds strictly clamped.
    pub fn sanitized(&self) -> Self {
        let low = self.effective_low_voltage_mv();
        let crit = self.effective_critical_voltage_mv();
        Self {
            enabled: self.enabled,
            max_hold_ms: self.max_hold_ms.clamp(1_000, ABSOLUTE_MAX_HOLD_MS),
            low_voltage_cutoff_mv: low,
            critical_voltage_mv: crit,
            low_voltage_debounce: self.low_voltage_debounce.clamp(1, MAX_LOW_VOLTAGE_DEBOUNCE),
            atod_stale_timeout_ms: self
                .atod_stale_timeout_ms
                .clamp(MIN_ATOD_STALE_TIMEOUT_MS, MAX_ATOD_STALE_TIMEOUT_MS),
            storage_quiesce_deadline_ms: self
                .storage_quiesce_deadline_ms
                .min(MAX_STORAGE_QUIESCE_WAIT_MS),
            storage_quiesce_wait_ms: self
                .storage_quiesce_wait_ms
                .min(MAX_STORAGE_QUIESCE_WAIT_MS),
            teardown_timeout_ms: self.teardown_timeout_ms.min(MAX_TEARDOWN_TIMEOUT_MS),
            restore_brightness: self
                .restore_brightness
                .clamp(MIN_RESTORE_BRIGHTNESS, MAX_RESTORE_BRIGHTNESS),
        }
    }

    /// Compute the effective wall-clock hold ceiling enforcing hard battery-safety bounds.
    pub fn effective_max_hold_ms(&self, telemetry_mode: BatteryTelemetryMode) -> u64 {
        let cap = if telemetry_mode.is_calibrated() {
            ABSOLUTE_MAX_HOLD_MS
        } else {
            UNCALIBRATED_MAX_HOLD_MS
        };
        self.max_hold_ms.clamp(1_000, cap)
    }

    pub fn effective_low_voltage_mv(&self) -> u32 {
        self.low_voltage_cutoff_mv.max(MIN_LOW_VOLTAGE_CUTOFF_MV)
    }

    pub fn effective_critical_voltage_mv(&self) -> u32 {
        self.critical_voltage_mv
            .clamp(MIN_LOW_VOLTAGE_CUTOFF_MV, self.effective_low_voltage_mv())
    }
}

/// Reason why the post-drive hold ended and yielded to deep sleep.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum YieldReason {
    /// Post-drive sync disabled by policy; sleep immediately after storage quiesce.
    SyncDisabled,
    /// Sync finished cleanly ahead of deadline.
    SyncCompleted,
    /// Sync failed or no Home Wi-Fi AP found.
    SyncFailed(String),
    /// Bounded wall-clock ceiling expired.
    WallClockCeilingReached { elapsed_ms: u64 },
    /// Sustained battery voltage below cutoff.
    LowBatteryVoltage { voltage_mv: u32, cutoff_mv: u32 },
    /// Single-sample critical battery voltage (immediate yield).
    CriticalBatteryVoltage { voltage_mv: u32, cutoff_mv: u32 },
    /// Calibrated ATOD battery telemetry went stale.
    AtodTelemetryStale { stale_ms: u64 },
    /// Layer-1 HAL signaled an immediate safe shutdown (`PowerEvent::ShutdownRequested`).
    VipSafeShutdown,
}

/// Current phase of the post-drive power-hold state machine.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PostDriveState {
    Driving,
    QuiescingStorage {
        started_ms: u64,
    },
    HoldingForSync {
        started_ms: u64,
        deadline_ms: u64,
        last_atod_ms: u64,
        low_voltage_streak: u8,
        last_voltage_mv: Option<u32>,
    },
    TearingDown {
        started_ms: u64,
        reason: YieldReason,
    },
    Sleeping {
        reason: YieldReason,
    },
}

/// Inputs fed into [`PostDriveController::on_event`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PowerHoldEvent {
    /// Ignition / ACC rail state changed (`CarEvent::Power(PowerEvent::AccChanged)`).
    AccChanged { on: bool },
    /// Hardware Reverse gear changed (FMVSS 111 safety guard).
    ReverseChanged { engaged: bool },
    /// Removable SD/USB persistence quiesce completed (`greenlight-persist`).
    RemovableStorageQuiesced,
    /// Calibrated vehicle battery voltage reading from Layer-1 HAL (`PowerEvent::BatteryVoltageMv`).
    BatteryVoltageMv { voltage_mv: u32 },
    /// Layer-1 HAL signaled an immediate safe shutdown (`PowerEvent::ShutdownRequested`).
    VipSafeShutdown,
    /// Home Wi-Fi STA sync completed cleanly.
    SyncCompleted,
    /// Home Wi-Fi STA sync failed or found no known Home AP.
    SyncFailed { reason: String },
    /// Wi-Fi STA teardown completed cleanly.
    WifiTeardownComplete,
    /// Periodic monotonic heartbeat tick.
    Tick,
}

impl PowerHoldEvent {
    /// Translate a vehicle-agnostic Layer-2 [`CarEvent`] into a [`PowerHoldEvent`].
    ///
    /// Implausible battery voltage readings (`> MAX_PLAUSIBLE_BATTERY_MV`) are rejected
    /// fail-closed (`None`) so pegged ADC faults never refresh the stale timer or clear
    /// a low-voltage streak. Unrelated HAL events return `None`.
    pub fn from_hal_event(event: &CarEvent) -> Option<Self> {
        match event {
            CarEvent::Power(PowerEvent::AccChanged { on }) => Some(Self::AccChanged { on: *on }),
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv }) => {
                if *voltage_mv > MAX_PLAUSIBLE_BATTERY_MV {
                    return None;
                }
                Some(Self::BatteryVoltageMv {
                    voltage_mv: *voltage_mv,
                })
            }
            CarEvent::Power(PowerEvent::ShutdownRequested { .. }) => Some(Self::VipSafeShutdown),
            CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                Some(Self::ReverseChanged { engaged: *engaged })
            }
            _ => None,
        }
    }
}

/// Side-effect actions emitted by [`PostDriveController`] for the host supervisor / daemon.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PowerHoldAction {
    Display(DisplayCommand),
    Power(PowerCommand),
    QuiesceRemovableStorage { deadline_ms: u64 },
    StartHomeWifiSync,
    AbortAndTeardownWifiSta,
    RestoreCarPlayAp,
    ResumeRemovableStorage,
}

/// Deterministic bounded post-drive power-hold state machine.
#[derive(Debug, Clone)]
pub struct PostDriveController {
    policy: PostDrivePolicy,
    telemetry_mode: BatteryTelemetryMode,
    state: PostDriveState,
    acc_on: bool,
    reverse_engaged: bool,
    deferred_safe_shutdown: bool,
    display_darkened: bool,
    wifi_ap_displaced: bool,
    storage_quiesced: bool,
    acc_off_started_ms: Option<u64>,
}

impl PostDriveController {
    pub fn new(policy: PostDrivePolicy, telemetry_mode: BatteryTelemetryMode) -> Self {
        Self {
            policy: policy.sanitized(),
            telemetry_mode,
            state: PostDriveState::Driving,
            acc_on: true,
            reverse_engaged: false,
            deferred_safe_shutdown: false,
            display_darkened: false,
            wifi_ap_displaced: false,
            storage_quiesced: false,
            acc_off_started_ms: None,
        }
    }

    pub fn state(&self) -> &PostDriveState {
        &self.state
    }

    pub fn policy(&self) -> &PostDrivePolicy {
        &self.policy
    }

    pub fn telemetry_mode(&self) -> BatteryTelemetryMode {
        self.telemetry_mode
    }

    /// Reconfigure sanitized policy and battery telemetry mode strictly while in
    /// [`PostDriveState::Driving`] (e.g. after asynchronous `/mnt/data` mount hydrates late
    /// ATOD calibration and profile overrides). Refuses mutation during any ACC-OFF state.
    pub fn reconfigure_while_driving(
        &mut self,
        policy: PostDrivePolicy,
        telemetry_mode: BatteryTelemetryMode,
    ) -> bool {
        if !matches!(self.state, PostDriveState::Driving) {
            return false;
        }
        self.policy = policy.sanitized();
        self.telemetry_mode = telemetry_mode;
        true
    }

    /// Consume a vehicle-agnostic Layer-2 [`CarEvent`] directly from `greenlight-hal`.
    /// Unrelated or implausible HAL events return an empty action vector.
    pub fn on_hal_event(&mut self, now_ms: u64, event: &CarEvent) -> Vec<PowerHoldAction> {
        match PowerHoldEvent::from_hal_event(event) {
            Some(ev) => self.on_event(now_ms, ev),
            None => Vec::new(),
        }
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn is_display_darkened(&self) -> bool {
        self.display_darkened
    }

    pub fn is_wifi_ap_displaced(&self) -> bool {
        self.wifi_ap_displaced
    }

    pub fn is_storage_quiesced(&self) -> bool {
        self.storage_quiesced
    }

    /// Process a monotonic timestamped event and return the ordered list of actions to execute.
    pub fn on_event(&mut self, now_ms: u64, event: PowerHoldEvent) -> Vec<PowerHoldAction> {
        let mut actions = Vec::new();

        match event {
            PowerHoldEvent::ReverseChanged { engaged } => {
                self.reverse_engaged = engaged;
                if engaged {
                    // FMVSS 111: NEVER leave LVDS backlight blanked (0) when Reverse engages!
                    if self.display_darkened {
                        actions.push(PowerHoldAction::Display(DisplayCommand::SetBrightness {
                            level: self.policy.restore_brightness,
                        }));
                        self.display_darkened = false;
                    }
                    // FMVSS 111: if Reverse engages during pre-sleep quiesce/hold/teardown/sleep, abort sleep!
                    if !matches!(self.state, PostDriveState::Driving) {
                        if matches!(
                            self.state,
                            PostDriveState::HoldingForSync { .. }
                                | PostDriveState::TearingDown { .. }
                        ) {
                            actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
                        }
                        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
                            hold: true,
                        }));
                        actions.push(PowerHoldAction::Power(PowerCommand::SignalNormalMode));
                        self.acc_off_started_ms = None;
                        self.state = PostDriveState::Driving;
                    }
                } else if self.deferred_safe_shutdown {
                    self.deferred_safe_shutdown = false;
                    self.enter_immediate_sleep(YieldReason::VipSafeShutdown, &mut actions);
                } else if !self.acc_on && matches!(self.state, PostDriveState::Driving) {
                    self.begin_acc_off_sequence(now_ms, &mut actions);
                }
            }

            PowerHoldEvent::AccChanged { on } => {
                self.acc_on = on;
                if on {
                    self.deferred_safe_shutdown = false;
                    let was_non_driving = !matches!(self.state, PostDriveState::Driving);
                    let need_wifi_abort = matches!(
                        self.state,
                        PostDriveState::HoldingForSync { .. } | PostDriveState::TearingDown { .. }
                    );
                    if need_wifi_abort {
                        actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
                    }
                    if self.wifi_ap_displaced {
                        actions.push(PowerHoldAction::RestoreCarPlayAp);
                        self.wifi_ap_displaced = false;
                    }
                    if was_non_driving {
                        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
                            hold: true,
                        }));
                        actions.push(PowerHoldAction::Power(PowerCommand::SignalNormalMode));
                    }
                    if self.display_darkened {
                        actions.push(PowerHoldAction::Display(DisplayCommand::SetBrightness {
                            level: self.policy.restore_brightness,
                        }));
                        self.display_darkened = false;
                    }
                    if self.storage_quiesced {
                        actions.push(PowerHoldAction::ResumeRemovableStorage);
                        self.storage_quiesced = false;
                    }
                    if was_non_driving {
                        self.acc_off_started_ms = None;
                        self.state = PostDriveState::Driving;
                    }
                } else if matches!(self.state, PostDriveState::Driving) && !self.reverse_engaged {
                    self.begin_acc_off_sequence(now_ms, &mut actions);
                }
            }

            PowerHoldEvent::VipSafeShutdown => {
                if self.reverse_engaged {
                    // FMVSS 111: inhibit powerdown while hardware Reverse is engaged!
                    self.deferred_safe_shutdown = true;
                } else if !matches!(self.state, PostDriveState::Sleeping { .. }) {
                    let was_syncing = matches!(
                        self.state,
                        PostDriveState::HoldingForSync { .. } | PostDriveState::TearingDown { .. }
                    );
                    if was_syncing {
                        actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
                    }
                    self.enter_immediate_sleep(YieldReason::VipSafeShutdown, &mut actions);
                }
            }

            PowerHoldEvent::RemovableStorageQuiesced => {
                if matches!(self.state, PostDriveState::QuiescingStorage { .. }) {
                    self.finish_quiesce_phase(now_ms, &mut actions);
                }
            }

            PowerHoldEvent::BatteryVoltageMv { voltage_mv } => {
                if voltage_mv > MAX_PLAUSIBLE_BATTERY_MV {
                    // Fail-closed defense in depth: never let an implausible/pegged reading
                    // refresh `last_atod_ms` or clear `low_voltage_streak`.
                    return actions;
                }
                if self.reverse_engaged {
                    return actions;
                }
                let crit = self.policy.effective_critical_voltage_mv();
                let low = self.policy.effective_low_voltage_mv();

                match self.state {
                    PostDriveState::QuiescingStorage { .. } => {
                        if voltage_mv <= crit {
                            self.enter_immediate_sleep(
                                YieldReason::CriticalBatteryVoltage {
                                    voltage_mv,
                                    cutoff_mv: crit,
                                },
                                &mut actions,
                            );
                        }
                    }
                    PostDriveState::TearingDown { .. } => {
                        if voltage_mv <= crit {
                            self.enter_immediate_sleep(
                                YieldReason::CriticalBatteryVoltage {
                                    voltage_mv,
                                    cutoff_mv: crit,
                                },
                                &mut actions,
                            );
                        }
                    }
                    PostDriveState::HoldingForSync {
                        ref mut last_atod_ms,
                        ref mut low_voltage_streak,
                        ref mut last_voltage_mv,
                        ..
                    } => {
                        *last_atod_ms = now_ms;
                        *last_voltage_mv = Some(voltage_mv);

                        if voltage_mv <= crit {
                            actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
                            self.enter_immediate_sleep(
                                YieldReason::CriticalBatteryVoltage {
                                    voltage_mv,
                                    cutoff_mv: crit,
                                },
                                &mut actions,
                            );
                        } else if voltage_mv < low {
                            *low_voltage_streak = low_voltage_streak.saturating_add(1);
                            let needed = self.policy.low_voltage_debounce;
                            if *low_voltage_streak >= needed {
                                self.begin_teardown(
                                    now_ms,
                                    YieldReason::LowBatteryVoltage {
                                        voltage_mv,
                                        cutoff_mv: low,
                                    },
                                    &mut actions,
                                );
                            }
                        } else if voltage_mv >= low.saturating_add(LOW_VOLTAGE_HYSTERESIS_MV) {
                            *low_voltage_streak = 0;
                        }
                    }
                    PostDriveState::Driving | PostDriveState::Sleeping { .. } => {}
                }
            }

            PowerHoldEvent::SyncCompleted => {
                if matches!(self.state, PostDriveState::HoldingForSync { .. }) {
                    self.begin_teardown(now_ms, YieldReason::SyncCompleted, &mut actions);
                }
            }

            PowerHoldEvent::SyncFailed { reason } => {
                if matches!(self.state, PostDriveState::HoldingForSync { .. }) {
                    self.begin_teardown(now_ms, YieldReason::SyncFailed(reason), &mut actions);
                }
            }

            PowerHoldEvent::WifiTeardownComplete => {
                if let PostDriveState::TearingDown { reason, .. } = self.state.clone() {
                    self.enter_immediate_sleep(reason, &mut actions);
                }
            }

            PowerHoldEvent::Tick => {
                // Hard overall ACC-OFF ceiling across quiesce + hold + teardown <= ABSOLUTE_MAX_HOLD_MS.
                if let Some(acc_started) = self.acc_off_started_ms {
                    let overall_elapsed = now_ms.saturating_sub(acc_started);
                    if overall_elapsed >= ABSOLUTE_MAX_HOLD_MS {
                        match self.state.clone() {
                            PostDriveState::QuiescingStorage { .. } => {
                                self.enter_immediate_sleep(
                                    YieldReason::WallClockCeilingReached {
                                        elapsed_ms: overall_elapsed,
                                    },
                                    &mut actions,
                                );
                                return actions;
                            }
                            PostDriveState::HoldingForSync { .. } => {
                                actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
                                self.enter_immediate_sleep(
                                    YieldReason::WallClockCeilingReached {
                                        elapsed_ms: overall_elapsed,
                                    },
                                    &mut actions,
                                );
                                return actions;
                            }
                            PostDriveState::TearingDown { reason, .. } => {
                                self.enter_immediate_sleep(reason, &mut actions);
                                return actions;
                            }
                            PostDriveState::Driving | PostDriveState::Sleeping { .. } => {}
                        }
                    }
                }

                match self.state.clone() {
                    PostDriveState::QuiescingStorage { started_ms } => {
                        if now_ms.saturating_sub(started_ms) >= self.policy.storage_quiesce_wait_ms
                        {
                            self.finish_quiesce_phase(now_ms, &mut actions);
                        }
                    }
                    PostDriveState::HoldingForSync {
                        started_ms,
                        deadline_ms,
                        last_atod_ms,
                        ..
                    } => {
                        if now_ms >= deadline_ms {
                            let elapsed_ms = self
                                .acc_off_started_ms
                                .map(|s| now_ms.saturating_sub(s))
                                .unwrap_or_else(|| now_ms.saturating_sub(started_ms));
                            self.begin_teardown(
                                now_ms,
                                YieldReason::WallClockCeilingReached { elapsed_ms },
                                &mut actions,
                            );
                        } else if self.telemetry_mode.is_calibrated()
                            && now_ms.saturating_sub(last_atod_ms)
                                >= self.policy.atod_stale_timeout_ms
                        {
                            self.begin_teardown(
                                now_ms,
                                YieldReason::AtodTelemetryStale {
                                    stale_ms: now_ms.saturating_sub(last_atod_ms),
                                },
                                &mut actions,
                            );
                        }
                    }
                    PostDriveState::TearingDown { started_ms, reason } => {
                        if now_ms.saturating_sub(started_ms) >= self.policy.teardown_timeout_ms {
                            self.enter_immediate_sleep(reason, &mut actions);
                        }
                    }
                    PostDriveState::Driving | PostDriveState::Sleeping { .. } => {}
                }
            }
        }

        actions
    }

    fn begin_acc_off_sequence(&mut self, now_ms: u64, actions: &mut Vec<PowerHoldAction>) {
        // Extinguish 7" LVDS backlight immediately + keep VIP power hold asserted during quiesce.
        actions.push(PowerHoldAction::Display(DisplayCommand::SetBrightness {
            level: 0,
        }));
        self.display_darkened = true;
        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
            hold: true,
        }));
        actions.push(PowerHoldAction::QuiesceRemovableStorage {
            deadline_ms: self.policy.storage_quiesce_deadline_ms,
        });
        self.storage_quiesced = true;
        self.acc_off_started_ms = Some(now_ms);
        self.state = PostDriveState::QuiescingStorage { started_ms: now_ms };
    }

    fn finish_quiesce_phase(&mut self, now_ms: u64, actions: &mut Vec<PowerHoldAction>) {
        if !self.policy.enabled {
            self.enter_immediate_sleep(YieldReason::SyncDisabled, actions);
            return;
        }
        let acc_started = self.acc_off_started_ms.unwrap_or(now_ms);
        let max_hold = self.policy.effective_max_hold_ms(self.telemetry_mode);
        let overall_sleep_deadline = acc_started.saturating_add(ABSOLUTE_MAX_HOLD_MS);
        let max_sync_before_hard_cut =
            overall_sleep_deadline.saturating_sub(self.policy.teardown_timeout_ms);
        let deadline_ms = acc_started
            .saturating_add(max_hold)
            .min(max_sync_before_hard_cut);
        if now_ms >= deadline_ms {
            self.enter_immediate_sleep(
                YieldReason::WallClockCeilingReached {
                    elapsed_ms: now_ms.saturating_sub(acc_started),
                },
                actions,
            );
            return;
        }
        actions.push(PowerHoldAction::StartHomeWifiSync);
        self.wifi_ap_displaced = true;
        self.state = PostDriveState::HoldingForSync {
            started_ms: now_ms,
            deadline_ms,
            last_atod_ms: now_ms,
            low_voltage_streak: 0,
            last_voltage_mv: None,
        };
    }

    fn begin_teardown(
        &mut self,
        now_ms: u64,
        reason: YieldReason,
        actions: &mut Vec<PowerHoldAction>,
    ) {
        actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
        self.state = PostDriveState::TearingDown {
            started_ms: now_ms,
            reason,
        };
    }

    fn enter_immediate_sleep(&mut self, reason: YieldReason, actions: &mut Vec<PowerHoldAction>) {
        actions.push(PowerHoldAction::Display(DisplayCommand::SetBrightness {
            level: 0,
        }));
        self.display_darkened = true;
        actions.push(PowerHoldAction::Power(PowerCommand::SignalPowerdownReady));
        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
            hold: false,
        }));
        self.acc_off_started_ms = None;
        self.state = PostDriveState::Sleeping { reason };
    }
}
