//! Mazda Gen-1 Day/Night & Smooth LVDS Backlight Ramp Controller
//!
//! Implements GitHub Issues #1 and #9:
//! - Automatic Day/Night illumination handoff from VIP `MSG_CAN_DAY_MODE (0x00e0)`
//!   (`VehicleEvent::IlluminationChanged`).
//! - Seamless 2-stage hardware (`0..=5000` via `/dev/ttymxc0`) + compositor black-scrim
//!   (`0..=255`) taper over ~800 ms to true LED screen-off (`0`) with zero visible step or pop.
//! - Instant `<30 ms` wake (`25 ms` smooth ramp) on Commander input, Touch tap, Navigation
//!   maneuvers (`wake_for_nav`), Telephony/Voice, or daylight transition — consuming the
//!   first wake blip on Commander/Touch so it never triggers an unintended UI selection.
//! - FMVSS 111 Unconditional Override: Hardware Reverse (`GPIO43` `DI_VIP_SHIFTR` /
//!   `MSG_REVERSE_LAMP`) snaps backlight immediately (`0 ms`) to active target with zero delay
//!   and is never consumed.

use greenlight_hal::{AutoScreenOffTimeout, BacklightState, HalError, VehicleEvent, WakeReason};

pub const LVDS_BRIGHTNESS_MAX: u16 = 5000;
pub const DEFAULT_DAY_BRIGHTNESS: u16 = 5000;
pub const DEFAULT_NIGHT_BRIGHTNESS: u16 = 1200;
/// Lowest flicker-free Mazda 7" LVDS LED duty cycle before software scrim takes over to black.
pub const DEFAULT_MIN_HW_DUTY: u16 = 180;
/// Total smooth fade-to-black duration (hardware ease + black-scrim taper -> LED off).
pub const DEFAULT_FADE_OUT_MS: u64 = 800;
/// Guaranteed `<30 ms` instant wake ramp duration.
pub const DEFAULT_WAKE_RAMP_MS: u64 = 25;
/// Smooth Day <-> Night transition duration while display is awake.
pub const DEFAULT_THEME_RAMP_MS: u64 = 350;

/// Hardware backlight sink abstraction (implemented by `lvds_uart::linux::LvdsUart` and mocks).
pub trait BacklightSink: Send {
    fn apply_brightness(&mut self, level: u16) -> Result<(), HalError>;
}

/// Deterministic mock backlight sink recording all hardware brightness commands.
#[derive(Debug, Default, Clone)]
pub struct MockBacklightSink {
    pub writes: Vec<u16>,
    pub last_level: Option<u16>,
}

impl MockBacklightSink {
    pub fn new() -> Self {
        Self::default()
    }
}

impl BacklightSink for MockBacklightSink {
    fn apply_brightness(&mut self, level: u16) -> Result<(), HalError> {
        let clamped = level.min(LVDS_BRIGHTNESS_MAX);
        self.last_level = Some(clamped);
        self.writes.push(clamped);
        Ok(())
    }
}

/// Event that can wake a dimmed or sleeping display.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WakeTrigger {
    Commander,
    Touch,
    ReverseGpio43,
    NavigationManeuver,
    TelephonyOrVoice,
    AudioControl,
    DaylightTransition,
    Manual,
}

impl WakeTrigger {
    const fn to_reason(self) -> WakeReason {
        match self {
            Self::Commander => WakeReason::CommanderInput,
            Self::Touch => WakeReason::TouchTap,
            Self::ReverseGpio43 => WakeReason::ReverseGear,
            Self::NavigationManeuver => WakeReason::NavigationManeuver,
            Self::TelephonyOrVoice => WakeReason::TelephonyOrVoice,
            Self::AudioControl => WakeReason::AudioControl,
            Self::DaylightTransition => WakeReason::DaylightTransition,
            Self::Manual => WakeReason::Manual,
        }
    }

    const fn consumes_first_blip(self) -> bool {
        matches!(self, Self::Commander | Self::Touch)
    }
}

/// Whether the triggering input should be forwarded to the UI or swallowed as a wake-only blip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WakeOutcome {
    PassThrough,
    ConsumedForWake,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BacklightConfig {
    pub day_brightness: u16,
    pub night_brightness: u16,
    pub min_hw_duty: u16,
    pub auto_screen_off: AutoScreenOffTimeout,
    /// If true, auto screen-off can also trigger during daylight (Issue #1 "Always" override).
    pub allow_in_daylight: bool,
    /// Wake automatically during turn-by-turn navigation maneuvers (Issue #1).
    pub wake_for_nav: bool,
    pub fade_out_ms: u64,
    pub wake_ramp_ms: u64,
    pub theme_ramp_ms: u64,
}

impl Default for BacklightConfig {
    fn default() -> Self {
        Self {
            day_brightness: DEFAULT_DAY_BRIGHTNESS,
            night_brightness: DEFAULT_NIGHT_BRIGHTNESS,
            min_hw_duty: DEFAULT_MIN_HW_DUTY,
            auto_screen_off: AutoScreenOffTimeout::Off,
            allow_in_daylight: false,
            wake_for_nav: true,
            fade_out_ms: DEFAULT_FADE_OUT_MS,
            wake_ramp_ms: DEFAULT_WAKE_RAMP_MS,
            theme_ramp_ms: DEFAULT_THEME_RAMP_MS,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RampPhase {
    Awake,
    ThemeRamp {
        start_ms: u64,
        from_hw: u16,
        to_hw: u16,
    },
    FadingOut {
        start_ms: u64,
        from_hw: u16,
    },
    ScreenOff,
    Waking {
        start_ms: u64,
        from_hw: u16,
        from_scrim: u8,
        to_hw: u16,
    },
}

/// Smooth hardware LVDS + compositor black-scrim Day/Night backlight controller.
pub struct DayNightBacklightController<S: BacklightSink> {
    sink: S,
    cfg: BacklightConfig,
    can_night_mode: bool,
    manual_night_override: Option<bool>,
    reverse_engaged: bool,
    nav_maneuver_active: bool,
    last_activity_ms: u64,
    phase: RampPhase,
    hw_level: u16,
    scrim_alpha: u8,
    last_written_hw: Option<u16>,
    last_wake: Option<WakeReason>,
}

impl<S: BacklightSink> DayNightBacklightController<S> {
    pub fn new(sink: S) -> Self {
        Self::with_config(sink, BacklightConfig::default())
    }

    pub fn with_config(sink: S, cfg: BacklightConfig) -> Self {
        let initial_hw = cfg.day_brightness.min(LVDS_BRIGHTNESS_MAX);
        Self {
            sink,
            cfg,
            can_night_mode: false,
            manual_night_override: None,
            reverse_engaged: false,
            nav_maneuver_active: false,
            last_activity_ms: 0,
            phase: RampPhase::Awake,
            hw_level: initial_hw,
            scrim_alpha: 0,
            last_written_hw: None,
            last_wake: None,
        }
    }

    pub fn sink(&self) -> &S {
        &self.sink
    }

    pub fn sink_mut(&mut self) -> &mut S {
        &mut self.sink
    }

    pub fn config(&self) -> BacklightConfig {
        self.cfg
    }

    pub fn set_config(&mut self, cfg: BacklightConfig, now_ms: u64) -> Result<(), HalError> {
        self.cfg = cfg;
        self.last_activity_ms = now_ms;
        if matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. }) {
            let target = self.active_target_brightness();
            self.hw_level = target;
            self.phase = RampPhase::Awake;
            self.write_if_changed()?;
        }
        Ok(())
    }

    pub fn set_auto_screen_off(&mut self, timeout: AutoScreenOffTimeout, now_ms: u64) {
        self.cfg.auto_screen_off = timeout;
        self.last_activity_ms = now_ms;
    }

    pub fn set_night_brightness(&mut self, level: u16, now_ms: u64) -> Result<(), HalError> {
        self.cfg.night_brightness = level.min(LVDS_BRIGHTNESS_MAX);
        if self.is_night_mode() && matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. })
        {
            self.hw_level = self.active_target_brightness();
            self.phase = RampPhase::Awake;
            self.last_activity_ms = now_ms;
            self.write_if_changed()?;
        }
        Ok(())
    }

    pub fn set_day_brightness(&mut self, level: u16, now_ms: u64) -> Result<(), HalError> {
        self.cfg.day_brightness = level.min(LVDS_BRIGHTNESS_MAX);
        if !self.is_night_mode() && matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. })
        {
            self.hw_level = self.active_target_brightness();
            self.phase = RampPhase::Awake;
            self.last_activity_ms = now_ms;
            self.write_if_changed()?;
        }
        Ok(())
    }

    /// Direct manual brightness override (e.g., from `DisplayCommand::SetBrightness`).
    pub fn set_manual_brightness(&mut self, level: u16, now_ms: u64) -> Result<(), HalError> {
        let clamped = level.min(LVDS_BRIGHTNESS_MAX);
        if self.is_night_mode() {
            self.cfg.night_brightness = clamped;
        } else {
            self.cfg.day_brightness = clamped;
        }
        self.phase = RampPhase::Awake;
        self.scrim_alpha = 0;
        self.hw_level = clamped;
        self.last_activity_ms = now_ms;
        self.write_if_changed()
    }

    pub fn is_night_mode(&self) -> bool {
        self.manual_night_override.unwrap_or(self.can_night_mode)
    }

    pub fn active_target_brightness(&self) -> u16 {
        if self.is_night_mode() {
            self.cfg.night_brightness.min(LVDS_BRIGHTNESS_MAX)
        } else {
            self.cfg.day_brightness.min(LVDS_BRIGHTNESS_MAX)
        }
    }

    pub fn is_sleeping_or_fading(&self) -> bool {
        matches!(self.phase, RampPhase::FadingOut { .. } | RampPhase::ScreenOff)
    }

    pub fn state(&self) -> BacklightState {
        BacklightState {
            hardware_level: self.hw_level,
            scrim_alpha: self.scrim_alpha,
            night_mode: self.is_night_mode(),
            screen_off: matches!(self.phase, RampPhase::ScreenOff),
            last_wake: self.last_wake,
        }
    }

    /// Handle VIP `MSG_CAN_DAY_MODE` (`0x00e0`) raw payload (`0` = night, non-zero = day).
    pub fn on_vip_can_day_mode(&mut self, day_flag: u8, now_ms: u64) -> Result<BacklightState, HalError> {
        self.on_illumination_changed(day_flag == 0, now_ms)
    }

    /// Handle standardized `VehicleEvent::IlluminationChanged`.
    pub fn on_vehicle_event(
        &mut self,
        event: &VehicleEvent,
        now_ms: u64,
    ) -> Result<Option<BacklightState>, HalError> {
        if let VehicleEvent::IlluminationChanged { night_mode, .. } = *event {
            Ok(Some(self.on_illumination_changed(night_mode, now_ms)?))
        } else {
            Ok(None)
        }
    }

    /// Update CAN headlight night mode (`true` = headlights on / night).
    pub fn on_illumination_changed(
        &mut self,
        night_mode: bool,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        let was_night = self.is_night_mode();
        self.can_night_mode = night_mode;
        let is_night = self.is_night_mode();
        if was_night != is_night {
            self.handle_theme_transition(is_night, now_ms)?;
        }
        Ok(self.state())
    }

    /// Set or clear a manual Day/Night theme override (`DisplayCommand::SetNightMode`).
    pub fn set_manual_night_override(
        &mut self,
        override_night: Option<bool>,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        let was_night = self.is_night_mode();
        self.manual_night_override = override_night;
        let is_night = self.is_night_mode();
        if was_night != is_night {
            self.handle_theme_transition(is_night, now_ms)?;
        }
        Ok(self.state())
    }

    fn handle_theme_transition(&mut self, now_night: bool, now_ms: u64) -> Result<(), HalError> {
        if !now_night && !self.cfg.allow_in_daylight && self.is_sleeping_or_fading() {
            // Transitioning Night -> Day wakes a night-dimmed screen immediately!
            let _ = self.trigger_wake(WakeTrigger::DaylightTransition, now_ms)?;
            return Ok(());
        }
        if matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. }) {
            let target = self.active_target_brightness();
            if self.cfg.theme_ramp_ms == 0 {
                self.hw_level = target;
                self.phase = RampPhase::Awake;
                self.write_if_changed()?;
            } else {
                self.phase = RampPhase::ThemeRamp {
                    start_ms: now_ms,
                    from_hw: self.hw_level,
                    to_hw: target,
                };
            }
        }
        if now_night {
            self.last_activity_ms = now_ms;
        }
        Ok(())
    }

    /// Update active turn-by-turn navigation maneuver state (Issue #1 `wake_for_nav`).
    pub fn set_nav_maneuver_active(
        &mut self,
        active: bool,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        self.nav_maneuver_active = active;
        if active && self.cfg.wake_for_nav {
            let _ = self.trigger_wake(WakeTrigger::NavigationManeuver, now_ms)?;
        } else if !active {
            // Reset inactivity timer so screen fades back to black cleanly after maneuver clears.
            self.last_activity_ms = now_ms;
        }
        Ok(self.state())
    }

    /// Update FMVSS 111 Reverse gear state (`GPIO43` / `MSG_REVERSE_LAMP`).
    /// Engaging Reverse wakes hardware backlight immediately in `0 ms`!
    pub fn set_reverse_engaged(
        &mut self,
        engaged: bool,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        self.reverse_engaged = engaged;
        if engaged {
            let _ = self.trigger_wake(WakeTrigger::ReverseGpio43, now_ms)?;
        } else {
            self.last_activity_ms = now_ms;
        }
        Ok(self.state())
    }

    /// Notify controller of user input or system wake trigger.
    ///
    /// Returns [`WakeOutcome::ConsumedForWake`] when a Commander blip or Touch tap woke
    /// a sleeping/fading display (so the UI swallows that first blip without accidental selection),
    /// and [`WakeOutcome::PassThrough`] otherwise (including FMVSS 111 Reverse!).
    pub fn trigger_wake(
        &mut self,
        trigger: WakeTrigger,
        now_ms: u64,
    ) -> Result<WakeOutcome, HalError> {
        self.last_activity_ms = now_ms;
        let target = self.active_target_brightness();

        // FMVSS 111 Reverse: unconditional 0 ms instant full-brightness cut!
        if trigger == WakeTrigger::ReverseGpio43 {
            self.phase = RampPhase::Awake;
            self.scrim_alpha = 0;
            self.hw_level = target;
            self.last_wake = Some(WakeReason::ReverseGear);
            self.write_if_changed()?;
            return Ok(WakeOutcome::PassThrough);
        }

        if self.is_sleeping_or_fading() {
            self.last_wake = Some(trigger.to_reason());
            if self.cfg.wake_ramp_ms == 0 {
                self.phase = RampPhase::Awake;
                self.scrim_alpha = 0;
                self.hw_level = target;
                self.write_if_changed()?;
            } else {
                // Jump hardware LED immediately to min_hw_duty so display is visible on frame 0
                // and finishes ramping smoothly to `target` within `wake_ramp_ms` (< 30 ms).
                let start_hw = self.hw_level.max(self.cfg.min_hw_duty.min(target));
                self.hw_level = start_hw;
                self.phase = RampPhase::Waking {
                    start_ms: now_ms,
                    from_hw: start_hw,
                    from_scrim: self.scrim_alpha,
                    to_hw: target,
                };
                self.write_if_changed()?;
            }
            return Ok(if trigger.consumes_first_blip() {
                WakeOutcome::ConsumedForWake
            } else {
                WakeOutcome::PassThrough
            });
        }

        Ok(WakeOutcome::PassThrough)
    }

    /// Advance inactivity timer and smooth hardware/scrim ramps at monotonic `now_ms`.
    pub fn tick(&mut self, now_ms: u64) -> Result<BacklightState, HalError> {
        let can_auto_dim = (self.is_night_mode() || self.cfg.allow_in_daylight)
            && !self.reverse_engaged
            && !(self.nav_maneuver_active && self.cfg.wake_for_nav);

        match self.phase {
            RampPhase::Awake => {
                if can_auto_dim
                    && let Some(timeout_ms) = self.cfg.auto_screen_off.as_ms()
                    && now_ms.saturating_sub(self.last_activity_ms) >= timeout_ms
                {
                    if self.cfg.fade_out_ms == 0 {
                        self.phase = RampPhase::ScreenOff;
                        self.scrim_alpha = 255;
                        self.hw_level = 0;
                    } else {
                        self.phase = RampPhase::FadingOut {
                            start_ms: now_ms,
                            from_hw: self.hw_level,
                        };
                    }
                }
            }
            RampPhase::ThemeRamp {
                start_ms,
                from_hw,
                to_hw,
            } => {
                let dur = self.cfg.theme_ramp_ms.max(1);
                let elapsed = now_ms.saturating_sub(start_ms);
                if elapsed >= dur {
                    self.hw_level = to_hw;
                    self.phase = RampPhase::Awake;
                } else {
                    let t = smoothstep_q16(elapsed, dur);
                    self.hw_level = lerp_u16_q16(from_hw, to_hw, t);
                }
            }
            RampPhase::FadingOut { start_ms, from_hw } => {
                if !can_auto_dim {
                    // Safety or daylight condition interrupted fade-out -> wake cleanly
                    let _ = self.trigger_wake(WakeTrigger::Manual, now_ms)?;
                    return Ok(self.state());
                }
                let dur = self.cfg.fade_out_ms.max(1);
                let elapsed = now_ms.saturating_sub(start_ms);
                if elapsed >= dur {
                    self.scrim_alpha = 255;
                    self.hw_level = 0;
                    self.phase = RampPhase::ScreenOff;
                } else {
                    // Stage 1 (0..55%): smooth hardware ease from `from_hw` -> `min_hw_duty`.
                    // Stage 2 (55..100%): hold `min_hw_duty` and taper black scrim 0 -> 255 so
                    // turning LED off at 100% has zero visible step or pop!
                    let split = (dur * 55) / 100;
                    let floor_hw = self.cfg.min_hw_duty.min(from_hw);
                    if elapsed <= split && split > 0 {
                        let t = smoothstep_q16(elapsed, split);
                        self.hw_level = lerp_u16_q16(from_hw, floor_hw, t);
                        self.scrim_alpha = 0;
                    } else {
                        let stage2_dur = (dur - split).max(1);
                        let t = smoothstep_q16(elapsed - split, stage2_dur);
                        self.hw_level = floor_hw;
                        self.scrim_alpha = lerp_u8_q16(0, 255, t);
                    }
                }
            }
            RampPhase::ScreenOff => {
                self.hw_level = 0;
                self.scrim_alpha = 255;
            }
            RampPhase::Waking {
                start_ms,
                from_hw,
                from_scrim,
                to_hw,
            } => {
                let dur = self.cfg.wake_ramp_ms.max(1);
                let elapsed = now_ms.saturating_sub(start_ms);
                if elapsed >= dur {
                    self.hw_level = to_hw;
                    self.scrim_alpha = 0;
                    self.phase = RampPhase::Awake;
                } else {
                    let t = smoothstep_q16(elapsed, dur);
                    self.hw_level = lerp_u16_q16(from_hw, to_hw, t);
                    self.scrim_alpha = lerp_u8_q16(from_scrim, 0, t);
                }
            }
        }

        self.write_if_changed()?;
        Ok(self.state())
    }

    fn write_if_changed(&mut self) -> Result<(), HalError> {
        if self.last_written_hw != Some(self.hw_level) {
            self.sink.apply_brightness(self.hw_level)?;
            self.last_written_hw = Some(self.hw_level);
        }
        Ok(())
    }
}

/// Pure-integer cubic smoothstep `3t^2 - 2t^3` scaled to `0..=65536` (zero float rounding drift).
fn smoothstep_q16(elapsed: u64, duration: u64) -> u32 {
    if elapsed >= duration {
        return 65_536;
    }
    let t = (elapsed << 16) / duration; // Q16
    let t2 = (t * t) >> 16;
    let t3 = (t2 * t) >> 16;
    (3 * t2).saturating_sub(2 * t3).min(65_536) as u32
}

fn lerp_u16_q16(from: u16, to: u16, t_q16: u32) -> u16 {
    let diff = to as i64 - from as i64;
    let v = from as i64 + ((diff * t_q16 as i64) >> 16);
    v.clamp(0, LVDS_BRIGHTNESS_MAX as i64) as u16
}

fn lerp_u8_q16(from: u8, to: u8, t_q16: u32) -> u8 {
    let diff = to as i64 - from as i64;
    let v = from as i64 + ((diff * t_q16 as i64) >> 16);
    v.clamp(0, 255) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vip_day_mode_switches_target_and_ramps_smoothly() {
        let mut ctrl = DayNightBacklightController::new(MockBacklightSink::new());
        let s0 = ctrl.tick(0).unwrap();
        assert_eq!(s0.hardware_level, DEFAULT_DAY_BRIGHTNESS);
        assert!(!s0.night_mode);

        // VIP MSG_CAN_DAY_MODE = 0 -> headlights ON (night mode)
        ctrl.on_vip_can_day_mode(0, 100).unwrap();
        let mid = ctrl.tick(100 + DEFAULT_THEME_RAMP_MS / 2).unwrap();
        assert!(mid.night_mode);
        assert!(mid.hardware_level < DEFAULT_DAY_BRIGHTNESS);
        assert!(mid.hardware_level > DEFAULT_NIGHT_BRIGHTNESS);

        let end = ctrl.tick(100 + DEFAULT_THEME_RAMP_MS).unwrap();
        assert_eq!(end.hardware_level, DEFAULT_NIGHT_BRIGHTNESS);
        assert_eq!(end.scrim_alpha, 0);
        assert!(!end.screen_off);
    }

    #[test]
    fn night_auto_dim_two_stage_hw_plus_scrim_to_true_screen_off_and_first_blip_wake() {
        let cfg = BacklightConfig {
            auto_screen_off: AutoScreenOffTimeout::Sec15,
            theme_ramp_ms: 0,
            ..Default::default()
        };
        let mut ctrl = DayNightBacklightController::with_config(MockBacklightSink::new(), cfg);
        ctrl.on_vip_can_day_mode(0, 1_000).unwrap();
        assert_eq!(ctrl.state().hardware_level, DEFAULT_NIGHT_BRIGHTNESS);

        // Before 15s inactivity -> still awake
        let st_before = ctrl.tick(15_999).unwrap();
        assert!(!st_before.screen_off);
        assert_eq!(st_before.scrim_alpha, 0);

        // At 16_000 ms (15s elapsed) -> enters FadingOut
        ctrl.tick(16_000).unwrap();
        // Stage 1 (at +220 ms): hardware dims toward min_hw_duty while scrim is still 0
        let st_s1 = ctrl.tick(16_220).unwrap();
        assert!(st_s1.hardware_level < DEFAULT_NIGHT_BRIGHTNESS);
        assert!(st_s1.hardware_level >= DEFAULT_MIN_HW_DUTY);
        assert_eq!(st_s1.scrim_alpha, 0);

        // Stage 2 (at +620 ms): hardware holds min_hw_duty while black scrim tapers upward
        let st_s2 = ctrl.tick(16_620).unwrap();
        assert_eq!(st_s2.hardware_level, DEFAULT_MIN_HW_DUTY);
        assert!(st_s2.scrim_alpha > 0 && st_s2.scrim_alpha < 255);

        // Completion (+800 ms): scrim = 255 and LED backlight = 0 (true screen-off!)
        let st_off = ctrl.tick(16_800).unwrap();
        assert!(st_off.screen_off);
        assert_eq!(st_off.scrim_alpha, 255);
        assert_eq!(st_off.hardware_level, 0);
        assert_eq!(ctrl.sink().last_level, Some(0));

        // First Commander blip wakes display cleanly in <30 ms AND is consumed!
        let outcome = ctrl.trigger_wake(WakeTrigger::Commander, 20_000).unwrap();
        assert_eq!(outcome, WakeOutcome::ConsumedForWake);
        assert!(ctrl.state().hardware_level >= DEFAULT_MIN_HW_DUTY);

        // By +25 ms (<30 ms), fully awake at night_brightness with zero scrim!
        let st_awake = ctrl.tick(20_025).unwrap();
        assert!(!st_awake.screen_off);
        assert_eq!(st_awake.scrim_alpha, 0);
        assert_eq!(st_awake.hardware_level, DEFAULT_NIGHT_BRIGHTNESS);
        assert_eq!(st_awake.last_wake, Some(WakeReason::CommanderInput));

        // Subsequent Commander blip passes through normally!
        let outcome2 = ctrl.trigger_wake(WakeTrigger::Commander, 20_100).unwrap();
        assert_eq!(outcome2, WakeOutcome::PassThrough);
    }

    #[test]
    fn fmvss111_reverse_wakes_immediately_in_0ms_and_never_consumes() {
        let cfg = BacklightConfig {
            auto_screen_off: AutoScreenOffTimeout::Sec15,
            theme_ramp_ms: 0,
            ..Default::default()
        };
        let mut ctrl = DayNightBacklightController::with_config(MockBacklightSink::new(), cfg);
        ctrl.on_vip_can_day_mode(0, 0).unwrap();
        ctrl.tick(15_000).unwrap();
        ctrl.tick(15_800).unwrap();
        assert!(ctrl.state().screen_off);

        let outcome = ctrl.trigger_wake(WakeTrigger::ReverseGpio43, 18_000).unwrap();
        assert_eq!(outcome, WakeOutcome::PassThrough);
        let st = ctrl.state();
        assert!(!st.screen_off);
        assert_eq!(st.scrim_alpha, 0);
        assert_eq!(st.hardware_level, DEFAULT_NIGHT_BRIGHTNESS);
        assert_eq!(ctrl.sink().last_level, Some(DEFAULT_NIGHT_BRIGHTNESS));
    }

    #[test]
    fn nav_maneuver_wakes_and_resumes_auto_dim_when_cleared() {
        let cfg = BacklightConfig {
            auto_screen_off: AutoScreenOffTimeout::Sec15,
            wake_for_nav: true,
            theme_ramp_ms: 0,
            ..Default::default()
        };
        let mut ctrl = DayNightBacklightController::with_config(MockBacklightSink::new(), cfg);
        ctrl.on_vip_can_day_mode(0, 0).unwrap();
        ctrl.tick(15_000).unwrap();
        ctrl.tick(15_800).unwrap();
        assert!(ctrl.state().screen_off);

        ctrl.set_nav_maneuver_active(true, 20_000).unwrap();
        let st_wake = ctrl.tick(20_025).unwrap();
        assert!(!st_wake.screen_off);
        assert_eq!(st_wake.last_wake, Some(WakeReason::NavigationManeuver));

        // While maneuver remains active, screen stays awake past 15s
        assert!(!ctrl.tick(40_000).unwrap().screen_off);

        // Once maneuver clears, screen fades back to black after 15s + 800ms
        ctrl.set_nav_maneuver_active(false, 41_000).unwrap();
        ctrl.tick(56_000).unwrap();
        assert!(ctrl.tick(56_800).unwrap().screen_off);
    }
}
