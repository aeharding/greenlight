//! Mazda Gen-1 Day/Night & Smooth LVDS Backlight Ramp Controller
//!
//! Implements GitHub Issues #1 and #9:
//! - Automatic Day/Night illumination handoff from VIP `MSG_CAN_DAY_MODE (0x00e0)`
//!   (`VehicleEvent::IlluminationChanged`).
//! - Verbatim Stock Mazda Connect 74.00.324A Day (`100..=9800`, default `DP0 = 5000`) & Night
//!   (`10..=1500`, default `NP0 = 150`) 11-step (`-5..=+5`) LVDS PWM lookup tables and Reverse
//!   camera brightness boost tables extracted from unstripped `svcjciblmsettings.so`
//!   (`SETTINGS_NvramBrightnessDayArrayVal @ 0x10ec9c`, `SETTINGS_NvramBrightnessNightArrayVal @ 0x10ecfc`)
//!   and `lvds_service` (`exchangeCameraBrightnessTable @ 0x57d50`, `LVDS_ExchangeCameraBrightness @ 0x3671c`).
//! - Seamless 2-stage hardware (`0..=10000` via `/dev/ttymxc0`) + compositor black-scrim
//!   (`0..=255`) taper over ~800 ms to true LED screen-off (`0`) with zero visible step or pop.
//! - Instant `<30 ms` wake (`25 ms` smooth ramp) on Commander input, Touch tap, Navigation
//!   maneuvers (`wake_for_nav`), Telephony/Voice, or daylight transition — consuming the
//!   first wake blip on Commander/Touch so it never triggers an unintended UI selection.
//! - FMVSS 111 Unconditional Override: Hardware Reverse (`GPIO43` `DI_VIP_SHIFTR` /
//!   `MSG_REVERSE_LAMP`) snaps backlight immediately (`0 ms`) to Stock Reverse camera brightness
//!   (`>= 233` Night / `>= 1500` Day) with zero delay and is never consumed.

use greenlight_hal::{AutoScreenOffTimeout, BacklightState, HalError, VehicleEvent, WakeReason};

/// Maximum Mazda Gen-1 LVDS UART1 backlight PWM value (`0..=10000`, `0.01%` duty units;
/// Stock Day `+5` = `9800` per `lvds_service::LVDS_SendBrightness @ 0x369bc`).
pub const LVDS_BRIGHTNESS_MAX: u16 = 10_000;
/// Verbatim Stock Mazda 74.00.324A Day default (`DP0`, step `0` = `5000`, `50.0%` duty).
pub const DEFAULT_DAY_BRIGHTNESS: u16 = 5_000;
/// Verbatim Stock Mazda 74.00.324A Night default (`NP0`, step `0` = `150`, `1.50%` duty).
pub const DEFAULT_NIGHT_BRIGHTNESS: u16 = 150;
/// FMVSS 111 unconditional minimum visible backlight during Night Reverse (Stock `NP0` camera
/// floor `233` from `lvds_service::exchangeCameraBrightnessTable @ 0x57d50`; never `0`!).
pub const REVERSE_MIN_BRIGHTNESS: u16 = 233;
/// FMVSS 111 minimum visible backlight during Daylight Reverse (Stock `DM5` camera floor `1500`
/// from `lvds_service::exchangeCameraBrightnessTable @ 0x57d50`).
pub const DAY_REVERSE_MIN_BRIGHTNESS: u16 = 1_500;
/// FMVSS 111 minimum visible backlight when waking directly into Reverse from stealth pre-wake
/// or cold-sleep/powerdown states (matches `greenlight_fastconnect::prewake::MIN_REVERSE_BRIGHTNESS`).
pub const PREWAKE_REVERSE_MIN_BRIGHTNESS: u16 = 2_500;
/// Lowest flicker-free Mazda 7" LVDS LED duty cycle before software scrim takes over to black
/// (Stock `NM5` minimum = `10`, `0.10%` duty).
pub const DEFAULT_MIN_HW_DUTY: u16 = 10;

/// Minimum Stock Mazda Settings brightness slider step (`-5`: `DM5` / `NM5`).
pub const STOCK_BRIGHTNESS_STEP_MIN: i8 = -5;
/// Maximum Stock Mazda Settings brightness slider step (`+5`: `DP5` / `NP5`).
pub const STOCK_BRIGHTNESS_STEP_MAX: i8 = 5;

/// Verbatim Stock Mazda Connect 74.00.324A Day brightness PWM table (`-5..=+5`, `DM5..DP5`)
/// extracted from `svcjciblmsettings.so::SETTINGS_NvramBrightnessDayArrayVal @ 0x10ec9c` and
/// `lvds_service::exchangeCameraBrightnessTable @ 0x57d50`.
pub const STOCK_DAY_BRIGHTNESS_CURVE: [u16; 11] = [
    100, 230, 500, 1140, 2430, 5000, 5890, 6670, 7440, 8450, 9800,
];

/// Verbatim Stock Mazda Connect 74.00.324A Night brightness PWM table (`-5..=+5`, `NM5..NP5`)
/// extracted from `svcjciblmsettings.so::SETTINGS_NvramBrightnessNightArrayVal @ 0x10ecfc` and
/// `lvds_service::exchangeCameraBrightnessTable @ 0x57d50`.
pub const STOCK_NIGHT_BRIGHTNESS_CURVE: [u16; 11] = [
    10, 20, 30, 50, 90, 150, 250, 390, 620, 940, 1500,
];

/// Verbatim Stock Mazda Connect 74.00.324A Day Reverse Camera PWM table (`-5..=+5`)
/// extracted from `lvds_service::exchangeCameraBrightnessTable @ 0x57d50`.
pub const STOCK_DAY_CAMERA_BRIGHTNESS_CURVE: [u16; 11] = [
    1500, 2200, 2900, 3600, 4300, 5000, 5890, 6670, 7440, 8450, 9800,
];

/// Verbatim Stock Mazda Connect 74.00.324A Night Reverse Camera PWM table (`-5..=+5`)
/// extracted from `lvds_service::exchangeCameraBrightnessTable @ 0x57d50`.
pub const STOCK_NIGHT_CAMERA_BRIGHTNESS_CURVE: [u16; 11] = [
    150, 167, 183, 200, 217, 233, 250, 390, 620, 940, 1500,
];

const fn stock_step_to_index(step: i8) -> usize {
    let clamped = if step < STOCK_BRIGHTNESS_STEP_MIN {
        STOCK_BRIGHTNESS_STEP_MIN
    } else if step > STOCK_BRIGHTNESS_STEP_MAX {
        STOCK_BRIGHTNESS_STEP_MAX
    } else {
        step
    };
    (clamped - STOCK_BRIGHTNESS_STEP_MIN) as usize
}

/// Map a Stock Mazda Day brightness step (`-5..=+5`, clamped) to its exact LVDS PWM value.
pub const fn stock_day_brightness_for_step(step: i8) -> u16 {
    STOCK_DAY_BRIGHTNESS_CURVE[stock_step_to_index(step)]
}

/// Map a Stock Mazda Night brightness step (`-5..=+5`, clamped) to its exact LVDS PWM value.
pub const fn stock_night_brightness_for_step(step: i8) -> u16 {
    STOCK_NIGHT_BRIGHTNESS_CURVE[stock_step_to_index(step)]
}

/// Map a Stock Mazda brightness step (`-5..=+5`, clamped) to its exact Reverse Camera PWM value.
pub const fn stock_camera_brightness_for_step(step: i8, night_mode: bool) -> u16 {
    let idx = stock_step_to_index(step);
    if night_mode {
        STOCK_NIGHT_CAMERA_BRIGHTNESS_CURVE[idx]
    } else {
        STOCK_DAY_CAMERA_BRIGHTNESS_CURVE[idx]
    }
}

const fn nearest_step_in_curve(curve: &[u16; 11], level: u16) -> i8 {
    let mut best_idx = 0usize;
    let mut best_dist = curve[0].abs_diff(level);
    let mut i = 1usize;
    while i < 11 {
        let d = curve[i].abs_diff(level);
        if d < best_dist {
            best_dist = d;
            best_idx = i;
        }
        i += 1;
    }
    (best_idx as i8) + STOCK_BRIGHTNESS_STEP_MIN
}

/// Find the closest Stock Mazda Night step (`-5..=+5`) for an arbitrary LVDS PWM `level`.
pub const fn nearest_stock_night_step(level: u16) -> i8 {
    nearest_step_in_curve(&STOCK_NIGHT_BRIGHTNESS_CURVE, level)
}

/// Find the closest Stock Mazda Day step (`-5..=+5`) for an arbitrary LVDS PWM `level`.
pub const fn nearest_stock_day_step(level: u16) -> i8 {
    nearest_step_in_curve(&STOCK_DAY_BRIGHTNESS_CURVE, level)
}

/// Exact Stock `lvds_service::LVDS_ExchangeCameraBrightness @ 0x3671c` lookup with FMVSS 111 floor.
///
/// If `normal_level` matches an entry in the active Day/Night Stock curve, returns the paired Stock
/// camera brightness value; otherwise enforces the active Day (`1500`) / Night (`233`) camera floor.
pub const fn stock_camera_brightness_for_level(normal_level: u16, night_mode: bool) -> u16 {
    let (norm, cam, floor) = if night_mode {
        (
            &STOCK_NIGHT_BRIGHTNESS_CURVE,
            &STOCK_NIGHT_CAMERA_BRIGHTNESS_CURVE,
            REVERSE_MIN_BRIGHTNESS,
        )
    } else {
        (
            &STOCK_DAY_BRIGHTNESS_CURVE,
            &STOCK_DAY_CAMERA_BRIGHTNESS_CURVE,
            DAY_REVERSE_MIN_BRIGHTNESS,
        )
    };
    let mut i = 0usize;
    while i < 11 {
        if norm[i] == normal_level {
            let v = cam[i];
            return if v < floor { floor } else { v };
        }
        i += 1;
    }
    let clamped = if normal_level > LVDS_BRIGHTNESS_MAX {
        LVDS_BRIGHTNESS_MAX
    } else {
        normal_level
    };
    if clamped < floor { floor } else { clamped }
}
/// Total smooth fade-to-black duration (hardware ease + black-scrim taper -> LED off).
pub const DEFAULT_FADE_OUT_MS: u64 = 800;
/// Guaranteed `<30 ms` instant wake ramp duration.
pub const DEFAULT_WAKE_RAMP_MS: u64 = 25;
/// Smooth Day <-> Night transition duration while display is awake.
pub const DEFAULT_THEME_RAMP_MS: u64 = 350;
/// Issue #58 ACC-OFF Horizon Exhale LVDS backlight ramp duration (fits inside `<= 250 ms` quiesce).
pub const DEFAULT_ACC_OFF_EXHALE_MS: u64 = 240;
/// Intermediate ramp step quantization threshold (reduces half-duplex UART1 traffic).
pub const RAMP_WRITE_MIN_DELTA: u16 = 10;
/// Minimum interval (ms) between intermediate ramp UART1 writes (`<= 25 Hz`; endpoints flush immediately).
pub const RAMP_WRITE_MIN_INTERVAL_MS: u64 = 40;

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
    AccOffExhale {
        start_ms: u64,
        from_hw: u16,
        duration_ms: u64,
    },
    ScreenOff,
    Waking {
        start_ms: u64,
        from_hw: u16,
        from_scrim: u8,
        to_hw: u16,
        ramp_ms: u64,
    },
}

/// Smooth hardware LVDS + compositor black-scrim Day/Night backlight controller.
pub struct DayNightBacklightController<S: BacklightSink> {
    sink: S,
    cfg: BacklightConfig,
    can_night_mode: bool,
    manual_night_override: Option<bool>,
    reverse_engaged: bool,
    stealth_dark: bool,
    nav_maneuver_active: bool,
    last_activity_ms: Option<u64>,
    phase: RampPhase,
    hw_level: u16,
    scrim_alpha: u8,
    last_written_hw: Option<u16>,
    last_written_ms: Option<u64>,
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
            stealth_dark: false,
            nav_maneuver_active: false,
            last_activity_ms: None,
            phase: RampPhase::Awake,
            hw_level: initial_hw,
            scrim_alpha: 0,
            last_written_hw: None,
            last_written_ms: None,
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

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn is_stealth_dark(&self) -> bool {
        self.stealth_dark
    }

    pub fn is_acc_off_exhaling(&self) -> bool {
        matches!(self.phase, RampPhase::AccOffExhale { .. })
    }

    /// Begin Issue #58 ACC-OFF Horizon Exhale: smoothly ramp LVDS backlight from current level to
    /// true `0` over `duration_ms` (default `240 ms`) using perceptual `pow(wake, 1.8)` curve while
    /// keeping `scrim_alpha = 0` so Kodo's pinpoint starlight collapse stays luminous until `0`.
    ///
    /// FMVSS 111 safety rule: ignored while hardware Reverse is engaged!
    pub fn start_acc_off_exhale(
        &mut self,
        duration_ms: u64,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        if self.reverse_engaged {
            return Ok(self.state());
        }
        if matches!(self.phase, RampPhase::ScreenOff) || self.hw_level == 0 {
            self.phase = RampPhase::ScreenOff;
            self.hw_level = 0;
            self.scrim_alpha = 255;
            self.write_if_changed(now_ms, true)?;
            return Ok(self.state());
        }
        if duration_ms == 0 {
            self.phase = RampPhase::ScreenOff;
            self.hw_level = 0;
            self.scrim_alpha = 255;
            self.write_if_changed(now_ms, true)?;
            return Ok(self.state());
        }
        self.scrim_alpha = 0;
        self.phase = RampPhase::AccOffExhale {
            start_ms: now_ms,
            from_hw: self.hw_level,
            duration_ms,
        };
        Ok(self.state())
    }

    /// Cancel an active or completed Issue #58 ACC-OFF Horizon Exhale at `0 ms` (e.g. driver turns
    /// ACC back ON before powerdown finishes), immediately restoring active Day/Night brightness.
    pub fn cancel_acc_off_exhale(&mut self, now_ms: u64) -> Result<BacklightState, HalError> {
        if self.stealth_dark && !self.reverse_engaged {
            return Ok(self.state());
        }
        if matches!(
            self.phase,
            RampPhase::AccOffExhale { .. } | RampPhase::ScreenOff | RampPhase::Waking { .. }
        ) {
            self.phase = RampPhase::Awake;
            self.scrim_alpha = 0;
            self.hw_level = self.effective_target_brightness();
            self.last_activity_ms = Some(now_ms);
            self.last_wake = Some(WakeReason::Manual);
            self.write_if_changed(now_ms, true)?;
        }
        Ok(self.state())
    }

    /// Enforce an immediate `0 ms` FMVSS 111 minimum visible hardware brightness during active
    /// Reverse without mutating the user's persisted `day_brightness` / `night_brightness`.
    pub fn enforce_reverse_floor(
        &mut self,
        min_level: u16,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        if self.reverse_engaged {
            let floor = min_level.min(LVDS_BRIGHTNESS_MAX);
            if self.hw_level < floor || self.scrim_alpha != 0 {
                self.phase = RampPhase::Awake;
                self.scrim_alpha = 0;
                self.hw_level = self.hw_level.max(floor);
                self.write_if_changed(now_ms, true)?;
            }
        }
        Ok(self.state())
    }

    /// Engage or release Issue #3 stealth headless pre-wake dark lock.
    ///
    /// - When `dark == true`: forces LVDS backlight strictly to `0` and scrim to `255`
    ///   (black), blocking ALL non-Reverse wakes/brightness writes until `dark == false`.
    ///   FMVSS 111 Reverse (`set_reverse_engaged(true)`) ALWAYS bypasses stealth dark in `0 ms`
    ///   to `>= PREWAKE_REVERSE_MIN_BRIGHTNESS` (`2500`), and returns cleanly to `0` on Reverse exit.
    /// - When `dark == false` (e.g. `ACC ON` reveal): clears the stealth lock and smoothly ramps
    ///   from `0` up to the active Day/Night target over `reveal_ramp_ms`.
    pub fn set_stealth_dark(
        &mut self,
        dark: bool,
        reveal_ramp_ms: u64,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        if dark {
            self.stealth_dark = true;
            if !self.reverse_engaged {
                self.phase = RampPhase::ScreenOff;
                self.hw_level = 0;
                self.scrim_alpha = 255;
                self.write_if_changed(now_ms, true)?;
            } else {
                // FMVSS 111: if already in Reverse, enforce >= 2500 immediately!
                let floor = self.reverse_brightness_floor();
                if self.hw_level < floor {
                    self.hw_level = self.active_target_brightness().max(floor);
                    self.scrim_alpha = 0;
                    self.phase = RampPhase::Awake;
                    self.write_if_changed(now_ms, true)?;
                }
            }
            return Ok(self.state());
        }

        let was_dark = self.stealth_dark;
        self.stealth_dark = false;
        self.last_activity_ms = Some(now_ms);
        if was_dark && !self.reverse_engaged {
            let target = self.effective_target_brightness();
            self.last_wake = Some(WakeReason::Manual);
            if reveal_ramp_ms == 0 {
                self.phase = RampPhase::Awake;
                self.scrim_alpha = 0;
                self.hw_level = target;
                self.write_if_changed(now_ms, true)?;
            } else {
                let start_hw = self.hw_level.max(self.cfg.min_hw_duty.min(target));
                self.hw_level = start_hw;
                self.phase = RampPhase::Waking {
                    start_ms: now_ms,
                    from_hw: start_hw,
                    from_scrim: self.scrim_alpha,
                    to_hw: target,
                    ramp_ms: reveal_ramp_ms,
                };
                self.write_if_changed(now_ms, true)?;
            }
        }
        Ok(self.state())
    }

    fn reverse_brightness_floor(&self) -> u16 {
        if self.stealth_dark {
            PREWAKE_REVERSE_MIN_BRIGHTNESS
        } else if self.is_night_mode() {
            REVERSE_MIN_BRIGHTNESS
        } else {
            DAY_REVERSE_MIN_BRIGHTNESS
        }
    }

    /// Stock Mazda Reverse camera brightness (`LVDS_ExchangeCameraBrightness`) clamped by FMVSS 111 floor.
    fn reverse_target_brightness(&self) -> u16 {
        let cam = stock_camera_brightness_for_level(
            self.active_target_brightness(),
            self.is_night_mode(),
        );
        cam.max(self.reverse_brightness_floor())
    }

    /// FMVSS 111 safe target brightness: enforces Stock camera boost + floor while Reverse is active.
    fn effective_target_brightness(&self) -> u16 {
        if self.reverse_engaged {
            self.reverse_target_brightness()
        } else {
            self.active_target_brightness()
        }
    }

    pub fn set_config(&mut self, cfg: BacklightConfig, now_ms: u64) -> Result<(), HalError> {
        self.cfg = cfg;
        self.last_activity_ms = Some(now_ms);
        if self.stealth_dark && !self.reverse_engaged {
            return Ok(());
        }
        if matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. }) {
            let target = self.effective_target_brightness();
            self.hw_level = target;
            self.phase = RampPhase::Awake;
            self.write_if_changed(now_ms, true)?;
        }
        Ok(())
    }

    pub fn set_auto_screen_off(&mut self, timeout: AutoScreenOffTimeout, now_ms: u64) {
        self.cfg.auto_screen_off = timeout;
        self.last_activity_ms = Some(now_ms);
    }

    pub fn set_night_brightness(&mut self, level: u16, now_ms: u64) -> Result<(), HalError> {
        self.cfg.night_brightness = level.min(LVDS_BRIGHTNESS_MAX);
        if self.stealth_dark && !self.reverse_engaged {
            return Ok(());
        }
        if self.is_night_mode()
            && matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. })
        {
            self.hw_level = self.effective_target_brightness();
            self.phase = RampPhase::Awake;
            self.last_activity_ms = Some(now_ms);
            self.write_if_changed(now_ms, true)?;
        }
        Ok(())
    }

    pub fn set_day_brightness(&mut self, level: u16, now_ms: u64) -> Result<(), HalError> {
        self.cfg.day_brightness = level.min(LVDS_BRIGHTNESS_MAX);
        if self.stealth_dark && !self.reverse_engaged {
            return Ok(());
        }
        if !self.is_night_mode()
            && matches!(self.phase, RampPhase::Awake | RampPhase::ThemeRamp { .. })
        {
            self.hw_level = self.effective_target_brightness();
            self.phase = RampPhase::Awake;
            self.last_activity_ms = Some(now_ms);
            self.write_if_changed(now_ms, true)?;
        }
        Ok(())
    }

    /// Direct manual brightness override (e.g., from `DisplayCommand::SetBrightness`).
    /// During active Reverse, hardware LED output is unconditionally clamped to `>= reverse_brightness_floor()`.
    /// During stealth headless pre-wake (`stealth_dark && !reverse_engaged`), config is updated but LED stays `0`.
    pub fn set_manual_brightness(&mut self, level: u16, now_ms: u64) -> Result<(), HalError> {
        let clamped = level.min(LVDS_BRIGHTNESS_MAX);
        if self.is_night_mode() {
            self.cfg.night_brightness = clamped;
        } else {
            self.cfg.day_brightness = clamped;
        }
        if self.stealth_dark && !self.reverse_engaged {
            return Ok(());
        }
        self.phase = RampPhase::Awake;
        self.scrim_alpha = 0;
        self.hw_level = if self.reverse_engaged {
            self.reverse_target_brightness()
        } else {
            clamped
        };
        self.last_activity_ms = Some(now_ms);
        self.write_if_changed(now_ms, true)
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
        (self.stealth_dark && !self.reverse_engaged)
            || matches!(self.phase, RampPhase::FadingOut { .. } | RampPhase::ScreenOff)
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
        if self.stealth_dark && !self.reverse_engaged {
            return Ok(());
        }
        if !now_night && !self.cfg.allow_in_daylight && self.is_sleeping_or_fading() {
            // Transitioning Night -> Day wakes a night-dimmed screen immediately!
            let _ = self.trigger_wake(WakeTrigger::DaylightTransition, now_ms)?;
            return Ok(());
        }
        let target = self.effective_target_brightness();
        match &mut self.phase {
            RampPhase::Awake | RampPhase::ThemeRamp { .. } => {
                if self.cfg.theme_ramp_ms == 0 {
                    self.hw_level = target;
                    self.phase = RampPhase::Awake;
                    self.write_if_changed(now_ms, true)?;
                } else {
                    self.phase = RampPhase::ThemeRamp {
                        start_ms: now_ms,
                        from_hw: self.hw_level,
                        to_hw: target,
                    };
                }
            }
            RampPhase::Waking { to_hw, .. } => {
                // P1-4: keep an active wake ramp targeting the updated Day/Night brightness!
                *to_hw = target;
            }
            RampPhase::FadingOut { .. }
            | RampPhase::AccOffExhale { .. }
            | RampPhase::ScreenOff => {}
        }
        if now_night {
            self.last_activity_ms = Some(now_ms);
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
            self.last_activity_ms = Some(now_ms);
        }
        Ok(self.state())
    }

    /// Update FMVSS 111 Reverse gear state (`GPIO43` / `MSG_REVERSE_LAMP`).
    /// Engaging Reverse wakes hardware backlight immediately in `0 ms` to `>= REVERSE_MIN_BRIGHTNESS`!
    pub fn set_reverse_engaged(
        &mut self,
        engaged: bool,
        now_ms: u64,
    ) -> Result<BacklightState, HalError> {
        let was_engaged = self.reverse_engaged;
        self.reverse_engaged = engaged;
        if engaged {
            let _ = self.trigger_wake(WakeTrigger::ReverseGpio43, now_ms)?;
        } else if self.stealth_dark {
            // Still in stealth pre-wake / powerdown: immediately return display to dark (`0`)!
            self.phase = RampPhase::ScreenOff;
            self.hw_level = 0;
            self.scrim_alpha = 255;
            self.write_if_changed(now_ms, true)?;
        } else {
            self.last_activity_ms = Some(now_ms);
            if was_engaged && matches!(self.phase, RampPhase::Awake) {
                // Cleanly restore user's configured brightness (e.g. if it was below REVERSE_MIN_BRIGHTNESS).
                self.hw_level = self.active_target_brightness();
                self.write_if_changed(now_ms, true)?;
            }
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
        self.last_activity_ms = Some(now_ms);

        // FMVSS 111 Reverse: unconditional 0 ms instant visible cut (>= reverse_brightness_floor())!
        if trigger == WakeTrigger::ReverseGpio43 {
            let reverse_target = self.reverse_target_brightness();
            self.phase = RampPhase::Awake;
            self.scrim_alpha = 0;
            self.hw_level = reverse_target;
            self.last_wake = Some(WakeReason::ReverseGear);
            self.write_if_changed(now_ms, true)?;
            return Ok(WakeOutcome::PassThrough);
        }

        // Issue #3 Stealth Pre-Wake: non-Reverse inputs/triggers NEVER wake the screen!
        if self.stealth_dark && !self.reverse_engaged {
            self.phase = RampPhase::ScreenOff;
            self.hw_level = 0;
            self.scrim_alpha = 255;
            self.write_if_changed(now_ms, false)?;
            return Ok(WakeOutcome::ConsumedForWake);
        }

        let target = self.effective_target_brightness();
        if self.is_sleeping_or_fading() {
            self.last_wake = Some(trigger.to_reason());
            if self.cfg.wake_ramp_ms == 0 {
                self.phase = RampPhase::Awake;
                self.scrim_alpha = 0;
                self.hw_level = target;
                self.write_if_changed(now_ms, true)?;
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
                    ramp_ms: self.cfg.wake_ramp_ms,
                };
                self.write_if_changed(now_ms, true)?;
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
        // Issue #3 Stealth Pre-Wake: unconditionally keep backlight 0 & scrim 255 until ACC reveal
        // or FMVSS 111 Reverse engages!
        if self.stealth_dark && !self.reverse_engaged {
            self.phase = RampPhase::ScreenOff;
            self.hw_level = 0;
            self.scrim_alpha = 255;
            self.write_if_changed(now_ms, false)?;
            return Ok(self.state());
        }

        // P1-5: seed inactivity baseline on first tick so late-boot init never immediately dims!
        let last_activity = *self.last_activity_ms.get_or_insert(now_ms);
        let can_auto_dim = (self.is_night_mode() || self.cfg.allow_in_daylight)
            && !self.reverse_engaged
            && !(self.nav_maneuver_active && self.cfg.wake_for_nav);

        let mut force_flush = false;
        match self.phase {
            RampPhase::Awake => {
                let rev_floor = self.reverse_brightness_floor();
                if self.reverse_engaged && self.hw_level < rev_floor {
                    self.hw_level = self.effective_target_brightness();
                    self.scrim_alpha = 0;
                    force_flush = true;
                } else if can_auto_dim
                    && let Some(timeout_ms) = self.cfg.auto_screen_off.as_ms()
                    && now_ms.saturating_sub(last_activity) >= timeout_ms
                {
                    if self.cfg.fade_out_ms == 0 {
                        self.phase = RampPhase::ScreenOff;
                        self.scrim_alpha = 255;
                        self.hw_level = 0;
                        force_flush = true;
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
                    force_flush = true;
                } else {
                    let t = smoothstep_q16(elapsed, dur);
                    self.hw_level = lerp_u16_q16(from_hw, to_hw, t);
                }
            }
            RampPhase::FadingOut { start_ms, from_hw } => {
                if !can_auto_dim {
                    // Safety or daylight condition interrupted fade-out -> wake cleanly
                    let trigger = if self.reverse_engaged {
                        WakeTrigger::ReverseGpio43
                    } else {
                        WakeTrigger::Manual
                    };
                    let _ = self.trigger_wake(trigger, now_ms)?;
                    return Ok(self.state());
                }
                let dur = self.cfg.fade_out_ms.max(1);
                let elapsed = now_ms.saturating_sub(start_ms);
                if elapsed >= dur {
                    self.scrim_alpha = 255;
                    self.hw_level = 0;
                    self.phase = RampPhase::ScreenOff;
                    force_flush = true;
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
                        if self.hw_level != floor_hw {
                            force_flush = true;
                        }
                        self.hw_level = floor_hw;
                        self.scrim_alpha = lerp_u8_q16(0, 255, t);
                    }
                }
            }
            RampPhase::AccOffExhale {
                start_ms,
                from_hw,
                duration_ms,
            } => {
                if self.reverse_engaged {
                    let _ = self.trigger_wake(WakeTrigger::ReverseGpio43, now_ms)?;
                    return Ok(self.state());
                }
                let dur = duration_ms.max(1);
                let elapsed = now_ms.saturating_sub(start_ms);
                if elapsed >= dur {
                    self.hw_level = 0;
                    self.scrim_alpha = 255;
                    self.phase = RampPhase::ScreenOff;
                    force_flush = true;
                } else {
                    let t = (elapsed as f32 / dur as f32).clamp(0.0, 1.0);
                    let ease = t * t * (3.0 - 2.0 * t);
                    let wake = (1.0 - ease).clamp(0.0, 1.0);
                    let gamma = wake.powf(1.8);
                    let lvl = ((from_hw as f32) * gamma)
                        .round()
                        .clamp(0.0, LVDS_BRIGHTNESS_MAX as f32) as u16;
                    self.hw_level = lvl;
                    self.scrim_alpha = 0;
                }
            }
            RampPhase::ScreenOff => {
                if self.reverse_engaged {
                    let _ = self.trigger_wake(WakeTrigger::ReverseGpio43, now_ms)?;
                    return Ok(self.state());
                }
                self.hw_level = 0;
                self.scrim_alpha = 255;
            }
            RampPhase::Waking {
                start_ms,
                from_hw,
                from_scrim,
                to_hw,
                ramp_ms,
            } => {
                let dur = ramp_ms.max(1);
                let elapsed = now_ms.saturating_sub(start_ms);
                if elapsed >= dur {
                    self.hw_level = to_hw;
                    self.scrim_alpha = 0;
                    self.phase = RampPhase::Awake;
                    force_flush = true;
                } else {
                    let t = smoothstep_q16(elapsed, dur);
                    self.hw_level = lerp_u16_q16(from_hw, to_hw, t);
                    self.scrim_alpha = lerp_u8_q16(from_scrim, 0, t);
                }
            }
        }

        self.write_if_changed(now_ms, force_flush)?;
        Ok(self.state())
    }

    fn write_if_changed(&mut self, now_ms: u64, force_flush: bool) -> Result<(), HalError> {
        let should_write = match (self.last_written_hw, self.last_written_ms) {
            (None, _) => true,
            (Some(prev), _) if prev == self.hw_level => false,
            (Some(_), _) if force_flush || self.hw_level == 0 => true,
            (Some(prev), Some(prev_ms)) => {
                prev.abs_diff(self.hw_level) >= RAMP_WRITE_MIN_DELTA
                    && now_ms.saturating_sub(prev_ms) >= RAMP_WRITE_MIN_INTERVAL_MS
            }
            (Some(prev), None) => prev.abs_diff(self.hw_level) >= RAMP_WRITE_MIN_DELTA,
        };
        if should_write {
            self.sink.apply_brightness(self.hw_level)?;
            self.last_written_hw = Some(self.hw_level);
            self.last_written_ms = Some(now_ms);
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
        // Stock 74.00.324A NP0 (150) boosts to camera brightness 233 (REVERSE_MIN_BRIGHTNESS) in Reverse!
        assert_eq!(st.hardware_level, REVERSE_MIN_BRIGHTNESS);
        assert_eq!(ctrl.sink().last_level, Some(REVERSE_MIN_BRIGHTNESS));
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

    #[test]
    fn p0_2_reverse_enforces_visible_floor_and_blocks_manual_blanking() {
        let mut ctrl = DayNightBacklightController::new(MockBacklightSink::new());
        ctrl.on_vip_can_day_mode(0, 100).unwrap();
        // User manually dialed brightness to 0 before shifting into Reverse!
        ctrl.set_manual_brightness(0, 200).unwrap();
        assert_eq!(ctrl.sink().last_level, Some(0));

        // Shifting into Reverse MUST wake LED to >= REVERSE_MIN_BRIGHTNESS!
        let st_rev = ctrl.set_reverse_engaged(true, 300).unwrap();
        assert!(st_rev.hardware_level >= REVERSE_MIN_BRIGHTNESS);
        assert_eq!(ctrl.sink().last_level, Some(REVERSE_MIN_BRIGHTNESS));

        // Manual brightness(0), night_brightness(0), and set_config(0) MUST NOT blank LED in Reverse!
        ctrl.set_manual_brightness(0, 350).unwrap();
        assert!(ctrl.state().hardware_level >= REVERSE_MIN_BRIGHTNESS);
        assert!(ctrl.sink().last_level.unwrap() >= REVERSE_MIN_BRIGHTNESS);

        ctrl.set_night_brightness(0, 400).unwrap();
        assert!(ctrl.state().hardware_level >= REVERSE_MIN_BRIGHTNESS);

        let mut zero_cfg = ctrl.config();
        zero_cfg.night_brightness = 0;
        zero_cfg.day_brightness = 0;
        ctrl.set_config(zero_cfg, 450).unwrap();
        assert!(ctrl.state().hardware_level >= REVERSE_MIN_BRIGHTNESS);

        // Disengaging Reverse cleanly restores user's configured level (0).
        let st_exit = ctrl.set_reverse_engaged(false, 600).unwrap();
        assert_eq!(st_exit.hardware_level, 0);
        assert_eq!(ctrl.sink().last_level, Some(0));
    }

    #[test]
    fn p1_3_p1_4_p1_5_ramp_quantization_waking_theme_update_and_late_boot_seed() {
        // P1-5: Late-boot init at now_ms=20_000 with Sec15 must NOT immediately dim on first tick!
        let cfg = BacklightConfig {
            auto_screen_off: AutoScreenOffTimeout::Sec15,
            allow_in_daylight: true,
            ..Default::default()
        };
        let mut ctrl = DayNightBacklightController::with_config(MockBacklightSink::new(), cfg);
        let first = ctrl.tick(20_000).unwrap();
        assert!(!first.screen_off);
        assert_eq!(first.hardware_level, DEFAULT_DAY_BRIGHTNESS);
        assert!(!ctrl.is_sleeping_or_fading());
        // Only starts fading after 15_000 ms FROM the first tick (t=35_000)!
        ctrl.tick(34_999).unwrap();
        assert!(!ctrl.is_sleeping_or_fading());
        ctrl.tick(35_000).unwrap();
        assert!(ctrl.is_sleeping_or_fading());

        // P1-3: 60 Hz ramp ticks over 800 ms fade-out quantize UART writes (<< 48 writes) and flush endpoints!
        ctrl.sink_mut().writes.clear();
        for ms in (35_016..=35_800).step_by(16) {
            ctrl.tick(ms).unwrap();
        }
        assert!(ctrl.state().screen_off);
        assert_eq!(ctrl.sink().last_level, Some(0));
        assert!(
            ctrl.sink().writes.len() <= 16,
            "expected quantized <=16 UART writes across 800ms fade, got {}",
            ctrl.sink().writes.len()
        );

        // P1-4: Theme transition during RampPhase::Waking updates to_hw to the new Day/Night target!
        ctrl.on_vip_can_day_mode(0, 40_000).unwrap();
        ctrl.trigger_wake(WakeTrigger::Commander, 40_100).unwrap();
        // Mid-wake (+10 ms), headlights turn OFF (Night -> Day) -> wake must finish at DAY brightness!
        ctrl.on_vip_can_day_mode(1, 40_110).unwrap();
        let awake = ctrl.tick(40_125).unwrap();
        assert_eq!(awake.hardware_level, DEFAULT_DAY_BRIGHTNESS);
        assert_eq!(ctrl.sink().last_level, Some(DEFAULT_DAY_BRIGHTNESS));
    }

    #[test]
    fn stealth_prewake_locks_dark_allows_2500_reverse_and_ramps_on_acc_reveal() {
        let mut ctrl = DayNightBacklightController::new(MockBacklightSink::new());
        // Night mode (default night brightness 1200) to prove pre-wake Reverse enforces >= 2500!
        ctrl.on_vip_can_day_mode(0, 100).unwrap();
        let dark = ctrl.set_stealth_dark(true, 0, 200).unwrap();
        assert!(ctrl.is_stealth_dark());
        assert_eq!(dark.hardware_level, 0);
        assert_eq!(dark.scrim_alpha, 255);
        assert_eq!(ctrl.sink().last_level, Some(0));
        assert!(ctrl.is_sleeping_or_fading());

        // Commander, Touch, Daylight, Nav, Manual brightness MUST NOT wake during stealth dark!
        assert_eq!(
            ctrl.trigger_wake(WakeTrigger::Commander, 300).unwrap(),
            WakeOutcome::ConsumedForWake
        );
        assert_eq!(
            ctrl.trigger_wake(WakeTrigger::Touch, 350).unwrap(),
            WakeOutcome::ConsumedForWake
        );
        ctrl.set_manual_brightness(4500, 400).unwrap();
        ctrl.on_vip_can_day_mode(0, 450).unwrap();
        ctrl.set_nav_maneuver_active(true, 500).unwrap();
        let still_dark = ctrl.tick(600).unwrap();
        assert_eq!(still_dark.hardware_level, 0);
        assert_eq!(still_dark.scrim_alpha, 255);
        assert_eq!(ctrl.sink().last_level, Some(0));

        // FMVSS 111 Reverse snaps in 0 ms to >= 2500 even when night brightness is lower!
        ctrl.set_night_brightness(1200, 650).unwrap();
        let rev = ctrl.set_reverse_engaged(true, 700).unwrap();
        assert!(rev.hardware_level >= PREWAKE_REVERSE_MIN_BRIGHTNESS);
        assert_eq!(rev.scrim_alpha, 0);
        assert_eq!(ctrl.sink().last_level, Some(rev.hardware_level));

        // Disengaging Reverse while still stealth-dark returns immediately to 0!
        let back_dark = ctrl.set_reverse_engaged(false, 900).unwrap();
        assert_eq!(back_dark.hardware_level, 0);
        assert_eq!(back_dark.scrim_alpha, 255);
        assert_eq!(ctrl.sink().last_level, Some(0));

        // ACC ON reveal clears stealth dark and smoothly ramps over 250 ms!
        let reveal_start = ctrl.set_stealth_dark(false, 250, 1_000).unwrap();
        assert!(!ctrl.is_stealth_dark());
        assert!(reveal_start.hardware_level > 0);
        let reveal_done = ctrl.tick(1_250).unwrap();
        assert_eq!(reveal_done.hardware_level, 1200);
        assert_eq!(reveal_done.scrim_alpha, 0);
    }

    #[test]
    fn issue_58_acc_off_exhale_pow18_ramp_0ms_reverse_and_acc_on_cancel() {
        let mut ctrl = DayNightBacklightController::new(MockBacklightSink::new());
        ctrl.tick(1_000).unwrap();
        assert_eq!(ctrl.state().hardware_level, DEFAULT_DAY_BRIGHTNESS);

        // Start 240 ms ACC-OFF exhale: keeps scrim=0 while ramping pow(wake, 1.8) -> 0
        ctrl.start_acc_off_exhale(DEFAULT_ACC_OFF_EXHALE_MS, 2_000)
            .unwrap();
        assert!(ctrl.is_acc_off_exhaling());

        // Mid-exhale (+120 ms, t=0.5 -> wake=0.5 -> 0.5^1.8 ~= 0.2872 * 5000 ~= 1436)
        let mid = ctrl.tick(2_120).unwrap();
        assert!(!mid.screen_off);
        assert_eq!(mid.scrim_alpha, 0);
        assert!(
            mid.hardware_level > 1200 && mid.hardware_level < 1700,
            "expected ~1436 at 120 ms pow(0.5, 1.8), got {}",
            mid.hardware_level
        );

        // Headlight CAN glitch during ACC-OFF exhale MUST NOT abort shutdown exhale!
        ctrl.on_vip_can_day_mode(0, 2_140).unwrap();
        assert!(ctrl.is_acc_off_exhaling());

        // Completion at +240 ms: exact hardware 0 + ScreenOff flushed to UART1!
        let done = ctrl.tick(2_240).unwrap();
        assert!(done.screen_off);
        assert_eq!(done.hardware_level, 0);
        assert_eq!(ctrl.sink().last_level, Some(0));

        // 0 ms cancel on ACC-ON restores brightness immediately
        ctrl.on_vip_can_day_mode(1, 2_500).unwrap();
        let awake = ctrl.cancel_acc_off_exhale(2_500).unwrap();
        assert!(!awake.screen_off);
        assert_eq!(awake.scrim_alpha, 0);
        assert_eq!(awake.hardware_level, DEFAULT_DAY_BRIGHTNESS);
        assert_eq!(ctrl.sink().last_level, Some(DEFAULT_DAY_BRIGHTNESS));

        // FMVSS 111: 0 ms Reverse override mid-exhale snaps immediately to full visible level!
        ctrl.start_acc_off_exhale(DEFAULT_ACC_OFF_EXHALE_MS, 3_000)
            .unwrap();
        ctrl.tick(3_160).unwrap();
        assert!(ctrl.state().hardware_level < 1000);
        let rev = ctrl.set_reverse_engaged(true, 3_170).unwrap();
        assert!(!ctrl.is_acc_off_exhaling());
        assert_eq!(rev.hardware_level, DEFAULT_DAY_BRIGHTNESS);
        assert_eq!(rev.scrim_alpha, 0);

        // Starting ACC-OFF exhale while Reverse is engaged is strictly ignored!
        ctrl.start_acc_off_exhale(DEFAULT_ACC_OFF_EXHALE_MS, 3_200)
            .unwrap();
        assert!(!ctrl.is_acc_off_exhaling());
        assert_eq!(ctrl.state().hardware_level, DEFAULT_DAY_BRIGHTNESS);
    }

    #[test]
    fn stock_74_day_night_and_camera_brightness_curves_match_firmware_verbatim() {
        assert_eq!(DEFAULT_DAY_BRIGHTNESS, 5_000);
        assert_eq!(DEFAULT_NIGHT_BRIGHTNESS, 150);
        assert_eq!(DEFAULT_MIN_HW_DUTY, 10);
        assert_eq!(REVERSE_MIN_BRIGHTNESS, 233);
        assert_eq!(DAY_REVERSE_MIN_BRIGHTNESS, 1_500);
        assert_eq!(LVDS_BRIGHTNESS_MAX, 10_000);

        // Exact verbatim Stock Day (-5..=+5) & Night (-5..=+5) curves
        assert_eq!(stock_day_brightness_for_step(-5), 100);
        assert_eq!(stock_day_brightness_for_step(0), 5000);
        assert_eq!(stock_day_brightness_for_step(5), 9800);
        assert_eq!(stock_day_brightness_for_step(-99), 100);
        assert_eq!(stock_day_brightness_for_step(99), 9800);

        assert_eq!(stock_night_brightness_for_step(-5), 10);
        assert_eq!(stock_night_brightness_for_step(-2), 50);
        assert_eq!(stock_night_brightness_for_step(-1), 90);
        assert_eq!(stock_night_brightness_for_step(0), 150);
        assert_eq!(stock_night_brightness_for_step(1), 250);
        assert_eq!(stock_night_brightness_for_step(2), 390);
        assert_eq!(stock_night_brightness_for_step(5), 1500);

        // Strictly monotonically increasing across all 11 steps
        for w in STOCK_DAY_BRIGHTNESS_CURVE.windows(2) {
            assert!(w[0] < w[1]);
        }
        for w in STOCK_NIGHT_BRIGHTNESS_CURVE.windows(2) {
            assert!(w[0] < w[1]);
        }

        // Round-trip nearest_stock_night_step & nearest_stock_day_step across all 11 exact levels
        for step in STOCK_BRIGHTNESS_STEP_MIN..=STOCK_BRIGHTNESS_STEP_MAX {
            assert_eq!(nearest_stock_night_step(stock_night_brightness_for_step(step)), step);
            assert_eq!(nearest_stock_day_step(stock_day_brightness_for_step(step)), step);
        }

        // Exact Stock LVDS_ExchangeCameraBrightness + FMVSS 111 floor
        assert_eq!(stock_camera_brightness_for_level(100, false), 1500);
        assert_eq!(stock_camera_brightness_for_level(500, false), 2900);
        assert_eq!(stock_camera_brightness_for_level(5000, false), 5000);
        assert_eq!(stock_camera_brightness_for_level(9800, false), 9800);
        assert_eq!(stock_camera_brightness_for_level(0, false), 1500);
        assert_eq!(stock_camera_brightness_for_level(150, true), 233);
        assert_eq!(stock_camera_brightness_for_level(50, true), 233);
        assert_eq!(stock_camera_brightness_for_level(620, true), 620);
        assert_eq!(stock_camera_brightness_for_level(1500, true), 1500);
        assert_eq!(stock_camera_brightness_for_step(-5, true), 150);
        assert_eq!(stock_camera_brightness_for_step(0, true), 233);
        assert_eq!(stock_camera_brightness_for_step(-5, false), 1500);

        // Controller boosts Day DM3 (500) -> 2900 in Reverse and restores 500 on exit!
        let mut ctrl = DayNightBacklightController::new(MockBacklightSink::new());
        ctrl.set_day_brightness(500, 100).unwrap();
        assert_eq!(ctrl.state().hardware_level, 500);
        let rev_day = ctrl.set_reverse_engaged(true, 200).unwrap();
        assert_eq!(rev_day.hardware_level, 2900);
        let exit_day = ctrl.set_reverse_engaged(false, 300).unwrap();
        assert_eq!(exit_day.hardware_level, 500);
    }
}
