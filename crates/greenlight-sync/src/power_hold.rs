//! Bounded Post-Drive VIP Power-Hold state machine (Issue #4, Milestone 1).
//!
//! Safety guarantees:
//! 1. **Zero 12 V battery drain risk:** Enforces a strict wall-clock hold ceiling
//!    (default 90 s calibrated / 45 s uncalibrated, hard-capped at 180 s), a sustained
//!    low-voltage cutoff (`>= 11_900 mV` across 2 consecutive ATOD samples), an immediate
//!    single-sample critical cutoff (`<= 11_500 mV`), and stale-ATOD yield if voltage
//!    telemetry stops arriving.
//! 2. **Instant yield on `MSG_SAFE_SHUTDOWN (0x00e1)`:** Immediately aborts sync and
//!    emits `DisplayCommand::SetBrightness { level: 0 }`, `PowerCommand::SignalPowerdownReady`,
//!    and `PowerCommand::SetPowerHold { hold: false }` -> `0.002 A` deep sleep.
//! 3. **0.41 s ACC-OFF USB/SD power-cut sequencing:** Triggers removable storage RO quiesce
//!    immediately on `AccChanged { on: false }` BEFORE starting WL1285Q Home Wi-Fi STA sync.
//! 4. **FMVSS 111 unconditional Reverse inhibit:** Never darkens the display or drops VIP
//!    power hold while hardware Reverse is engaged.

use crate::atod::AtodCalibration;
use greenlight_hal::{DisplayCommand, PowerCommand};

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

/// Maximum time allowed for removable SD/USB RO quiesce before 0.41 s USB rail drop.
pub const DEFAULT_STORAGE_QUIESCE_DEADLINE_MS: u64 = 250;

/// Timeout waiting for storage quiesce acknowledgment before proceeding with Wi-Fi STA sync.
pub const DEFAULT_STORAGE_QUIESCE_WAIT_MS: u64 = 350;

/// Maximum time allowed for graceful Wi-Fi STA teardown before releasing VIP power hold.
pub const DEFAULT_TEARDOWN_TIMEOUT_MS: u64 = 1_500;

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
    /// Consecutive low-voltage samples before yielding (`>= 1`, default `2`).
    pub low_voltage_debounce: u8,
    /// If ATOD is calibrated and no voltage sample arrives for this long, yield cleanly (default 15 s).
    pub atod_stale_timeout_ms: u64,
    /// Removable SD/USB quiesce budget passed to `greenlight-persist` (default 250 ms < 410 ms cut).
    pub storage_quiesce_deadline_ms: u64,
    /// Max wait for storage quiesce completion before starting Wi-Fi sync (default 350 ms).
    pub storage_quiesce_wait_ms: u64,
    /// Max wait for Wi-Fi STA teardown before dropping VIP power hold (default 1500 ms).
    pub teardown_timeout_ms: u64,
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
        }
    }
}

impl PostDrivePolicy {
    /// Compute the effective wall-clock hold ceiling enforcing hard battery-safety bounds.
    pub fn effective_max_hold_ms(&self, cal: &AtodCalibration) -> u64 {
        let cap = if cal.is_calibrated() {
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
    /// Renesas VIP MCU asserted `MSG_SAFE_SHUTDOWN (0x00e1)` — immediate yield!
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
    /// Ignition / ACC rail state changed (`DI_ACC_SENSE` / VIP `0x0041` / `0x0044`).
    AccChanged { on: bool },
    /// Hardware Reverse gear changed (FMVSS 111 safety guard).
    ReverseChanged { engaged: bool },
    /// Removable SD/USB persistence quiesce completed (`greenlight-persist`).
    RemovableStorageQuiesced,
    /// Calibrated or raw ATOD battery voltage reading (`0x0081` / `0x0083`).
    BatteryVoltageMv { voltage_mv: u32 },
    /// Renesas VIP MCU asserted `MSG_SAFE_SHUTDOWN (0x00e1)`.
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

/// Deterministic bounded post-drive VIP power-hold state machine.
#[derive(Debug, Clone)]
pub struct PostDriveController {
    policy: PostDrivePolicy,
    calibration: AtodCalibration,
    state: PostDriveState,
    acc_on: bool,
    reverse_engaged: bool,
    deferred_safe_shutdown: bool,
}

impl PostDriveController {
    pub fn new(policy: PostDrivePolicy, calibration: AtodCalibration) -> Self {
        Self {
            policy,
            calibration,
            state: PostDriveState::Driving,
            acc_on: true,
            reverse_engaged: false,
            deferred_safe_shutdown: false,
        }
    }

    pub fn state(&self) -> &PostDriveState {
        &self.state
    }

    pub fn policy(&self) -> &PostDrivePolicy {
        &self.policy
    }

    pub fn calibration(&self) -> &AtodCalibration {
        &self.calibration
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    /// Process a monotonic timestamped event and return the ordered list of actions to execute.
    pub fn on_event(&mut self, now_ms: u64, event: PowerHoldEvent) -> Vec<PowerHoldAction> {
        let mut actions = Vec::new();

        match event {
            PowerHoldEvent::ReverseChanged { engaged } => {
                self.reverse_engaged = engaged;
                if engaged {
                    // FMVSS 111: if Reverse engages during pre-sleep quiesce/hold, abort sleep!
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
                    if !matches!(self.state, PostDriveState::Driving) {
                        let need_wifi_abort = matches!(
                            self.state,
                            PostDriveState::HoldingForSync { .. }
                                | PostDriveState::TearingDown { .. }
                        );
                        if need_wifi_abort {
                            actions.push(PowerHoldAction::AbortAndTeardownWifiSta);
                            actions.push(PowerHoldAction::RestoreCarPlayAp);
                        }
                        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
                            hold: true,
                        }));
                        actions.push(PowerHoldAction::Power(PowerCommand::SignalNormalMode));
                        actions.push(PowerHoldAction::ResumeRemovableStorage);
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
                if let PostDriveState::HoldingForSync {
                    ref mut last_atod_ms,
                    ref mut low_voltage_streak,
                    ref mut last_voltage_mv,
                    ..
                } = self.state
                {
                    *last_atod_ms = now_ms;
                    *last_voltage_mv = Some(voltage_mv);

                    let crit = self.policy.effective_critical_voltage_mv();
                    let low = self.policy.effective_low_voltage_mv();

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
                        let needed = self.policy.low_voltage_debounce.max(1);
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
                    } else {
                        *low_voltage_streak = 0;
                    }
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

            PowerHoldEvent::Tick => match self.state.clone() {
                PostDriveState::QuiescingStorage { started_ms } => {
                    if now_ms.saturating_sub(started_ms) >= self.policy.storage_quiesce_wait_ms {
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
                        self.begin_teardown(
                            now_ms,
                            YieldReason::WallClockCeilingReached {
                                elapsed_ms: now_ms.saturating_sub(started_ms),
                            },
                            &mut actions,
                        );
                    } else if self.calibration.is_calibrated()
                        && self.policy.atod_stale_timeout_ms > 0
                        && now_ms.saturating_sub(last_atod_ms) >= self.policy.atod_stale_timeout_ms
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
            },
        }

        actions
    }

    fn begin_acc_off_sequence(&mut self, now_ms: u64, actions: &mut Vec<PowerHoldAction>) {
        // Extinguish 7" LVDS backlight immediately + keep VIP power hold asserted during quiesce.
        actions.push(PowerHoldAction::Display(DisplayCommand::SetBrightness {
            level: 0,
        }));
        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
            hold: true,
        }));
        actions.push(PowerHoldAction::QuiesceRemovableStorage {
            deadline_ms: self.policy.storage_quiesce_deadline_ms,
        });
        self.state = PostDriveState::QuiescingStorage { started_ms: now_ms };
    }

    fn finish_quiesce_phase(&mut self, now_ms: u64, actions: &mut Vec<PowerHoldAction>) {
        if !self.policy.enabled {
            self.enter_immediate_sleep(YieldReason::SyncDisabled, actions);
            return;
        }
        let max_hold = self.policy.effective_max_hold_ms(&self.calibration);
        let deadline_ms = now_ms.saturating_add(max_hold);
        actions.push(PowerHoldAction::StartHomeWifiSync);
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
        actions.push(PowerHoldAction::Power(PowerCommand::SignalPowerdownReady));
        actions.push(PowerHoldAction::Power(PowerCommand::SetPowerHold {
            hold: false,
        }));
        self.state = PostDriveState::Sleeping { reason };
    }
}
