//! Desktop Simulator HAL & Deterministic Driving Scenario Harness (`greenlight-hal-sim`)
//!
//! Enables developing, fuzzing, and end-to-end testing the entire Greenlight OS Layer 2 stack
//! (`greenlight-kodo`, `greenlight-compositor`, projection switchers, audio/backlight policies,
//! FMVSS 111 backup camera override, and black-box flight recorder) on macOS/Linux without
//! needing physical bench hardware.

use greenlight_hal::*;
use std::collections::{HashMap, VecDeque};

/// Deterministic fixed-step simulation clock (default 60 Hz = 16,667 us / frame).
/// Guarantees bit-for-bit reproducibility across runs with zero wall-clock nondeterminism.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimClock {
    now_us: u64,
    step_us: u64,
    frame: u64,
}

impl Default for SimClock {
    fn default() -> Self {
        Self::new_60hz()
    }
}

impl SimClock {
    /// Standard Mazda Gen-1 60 Hz LVDS frame cadence (`16_667 us` per tick).
    pub const fn new_60hz() -> Self {
        Self {
            now_us: 0,
            step_us: 16_667,
            frame: 0,
        }
    }

    pub const fn with_step_us(step_us: u64) -> Self {
        Self {
            now_us: 0,
            step_us: if step_us == 0 { 1 } else { step_us },
            frame: 0,
        }
    }

    #[inline]
    pub const fn now_us(&self) -> u64 {
        self.now_us
    }

    #[inline]
    pub const fn now_ms(&self) -> u64 {
        self.now_us / 1_000
    }

    #[inline]
    pub fn now_s(&self) -> f64 {
        self.now_us as f64 * 1e-6
    }

    #[inline]
    pub fn dt_s(&self) -> f32 {
        (self.step_us as f64 * 1e-6) as f32
    }

    #[inline]
    pub const fn frame(&self) -> u64 {
        self.frame
    }

    /// Advance by one deterministic frame step and return the new timestamp in microseconds.
    pub fn advance(&mut self) -> u64 {
        self.now_us = self.now_us.saturating_add(self.step_us);
        self.frame = self.frame.saturating_add(1);
        self.now_us
    }
}

/// One timestamped vehicle/hardware event in a deterministic `DrivingScript`.
#[derive(Debug, Clone, PartialEq)]
pub struct ScheduledEvent {
    pub at_ms: u64,
    pub event: CarEvent,
}

/// Declarative, stably-ordered timeline of `CarEvent`s for repeatable driving scenarios.
#[derive(Debug, Default, Clone)]
pub struct DrivingScript {
    events: Vec<ScheduledEvent>,
    cursor: usize,
}

impl DrivingScript {
    pub fn new() -> Self {
        Self::default()
    }

    /// Schedule `event` at `at_ms`. Insertion order is preserved for identical timestamps.
    pub fn at_ms(mut self, at_ms: u64, event: CarEvent) -> Self {
        self.events.push(ScheduledEvent { at_ms, event });
        self
    }

    /// Push `event` at `at_ms` in place.
    pub fn push(&mut self, at_ms: u64, event: CarEvent) {
        self.events.push(ScheduledEvent { at_ms, event });
    }

    /// Sort events stably by `at_ms` and rewind playback cursor to 0.
    pub fn finalize(mut self) -> Self {
        self.events.sort_by_key(|e| e.at_ms);
        self.cursor = 0;
        self
    }

    pub fn is_finished(&self) -> bool {
        self.cursor >= self.events.len()
    }

    pub fn len(&self) -> usize {
        self.events.len()
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    /// Drain all events scheduled at or before `now_ms` in exact chronological order.
    pub fn drain_due(&mut self, now_ms: u64) -> Vec<CarEvent> {
        let mut due = Vec::new();
        while self.cursor < self.events.len() && self.events[self.cursor].at_ms <= now_ms {
            due.push(self.events[self.cursor].event.clone());
            self.cursor += 1;
        }
        due
    }
}

/// Hardware-agnostic Desktop Simulator HAL enforcing Mazda Gen-1 & FMVSS 111 contracts.
pub struct SimHal {
    caps: HalCapabilities,
    events: VecDeque<CarEvent>,
    pub power_hold: bool,
    pub normal_mode: bool,
    pub powerdown_ready: bool,
    pub acc_on: bool,
    pub reverse_engaged: bool,
    pub camera_power: bool,
    pub test_pattern: bool,
    pub volume: u8,
    pub muted: bool,
    pub audio_focus: Option<AudioStream>,
    pub mic_power: bool,
    pub audio_eq: HashMap<AudioEqParam, i8>,
    pub brightness: u16,
    saved_brightness_before_reverse: Option<u16>,
    pub night_mode: bool,
    pub tuner_band: TunerBand,
    pub tuner_freq_khz: u32,
    pub vehicle_settings: HashMap<VehicleSettingKey, VehicleSettingValue>,
    pub last_hud: Option<HudCommand>,
    pub hud_history: VecDeque<HudCommand>,
    pub command_log: VecDeque<CarCommand>,
}

impl Default for SimHal {
    fn default() -> Self {
        Self::new()
    }
}

impl SimHal {
    /// FMVSS 111 minimum visible backlight floor while Reverse gear is engaged (never 0).
    pub const REVERSE_MIN_BRIGHTNESS: u16 = 1200;
    /// Maximum command history entries retained to prevent unbounded growth in long soak tests.
    pub const MAX_COMMAND_LOG: usize = 4096;
    /// Maximum HUD history entries retained to prevent unbounded growth in long soak tests.
    pub const MAX_HUD_HISTORY: usize = 1024;

    /// Default full-featured desktop simulator capabilities (all EQ, HUD, and BCM settings verified).
    pub fn default_capabilities() -> HalCapabilities {
        HalCapabilities {
            board_id: "sim-desktop-v1".into(),
            has_backup_camera: true,
            has_mfi_coprocessor: false,
            has_hud: true,
            has_commander_knob: true,
            display_width: 800,
            display_height: 480,
            hud_support: CapabilitySupport::Verified,
            hud_live_tx_enabled: true,
            supported_audio_eq: AudioEqParam::ALL
                .iter()
                .map(|&p| p.descriptor(CapabilitySupport::Verified, true))
                .collect(),
            supported_vehicle_settings: VehicleSettingKey::ALL
                .iter()
                .map(|&k| k.descriptor(CapabilitySupport::Verified, true))
                .collect(),
        }
    }

    pub fn new() -> Self {
        Self::with_capabilities(Self::default_capabilities())
    }

    /// Create a desktop simulator constrained to a specific vehicle trim's [`HalCapabilities`]
    /// (e.g. non-Bose `StandardLine`, no ADD HUD, or bench-default Mazda Gen-1).
    pub fn with_capabilities(caps: HalCapabilities) -> Self {
        Self {
            caps,
            events: VecDeque::new(),
            power_hold: false,
            normal_mode: false,
            powerdown_ready: false,
            acc_on: true,
            reverse_engaged: false,
            camera_power: false,
            test_pattern: false,
            volume: 20,
            muted: false,
            audio_focus: Some(AudioStream::Media),
            mic_power: false,
            audio_eq: HashMap::new(),
            brightness: 5000,
            saved_brightness_before_reverse: None,
            night_mode: false,
            tuner_band: TunerBand::Fm,
            tuner_freq_khz: 88700,
            vehicle_settings: HashMap::new(),
            last_hud: None,
            hud_history: VecDeque::new(),
            command_log: VecDeque::new(),
        }
    }

    /// Read current simulated value for an EQ/DSP control (falling back to its neutral default).
    pub fn audio_eq_value(&self, param: AudioEqParam) -> i8 {
        self.audio_eq
            .get(&param)
            .copied()
            .unwrap_or_else(|| param.default_value())
    }

    pub fn inject(&mut self, event: CarEvent) {
        self.events.push_back(event);
    }

    pub fn set_reverse(&mut self, engaged: bool) {
        self.set_reverse_with_source(engaged, ReverseSource::Simulated);
    }

    pub fn set_reverse_with_source(&mut self, engaged: bool, source: ReverseSource) {
        let was_engaged = self.reverse_engaged;
        self.reverse_engaged = engaged;
        if engaged && !was_engaged {
            self.saved_brightness_before_reverse = Some(self.brightness);
            if self.brightness < Self::REVERSE_MIN_BRIGHTNESS {
                self.brightness = Self::REVERSE_MIN_BRIGHTNESS;
            }
        } else if !engaged
            && was_engaged
            && let Some(prev) = self.saved_brightness_before_reverse.take()
        {
            self.brightness = prev;
        }
        self.inject(CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged,
            source,
        }));
    }

    pub fn set_acc(&mut self, on: bool) {
        self.acc_on = on;
        self.inject(CarEvent::Power(PowerEvent::AccChanged { on }));
        if !on {
            self.inject(CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::AccOff,
                deadline_ms: 3000,
            }));
        }
    }

    pub fn set_battery_voltage_mv(&mut self, voltage_mv: u32) {
        self.inject(CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv }));
    }

    pub fn set_illumination(&mut self, night_mode: bool, dimmer_level: u8) {
        self.night_mode = night_mode;
        self.inject(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
            night_mode,
            dimmer_level,
        }));
    }

    pub fn set_steering_angle(&mut self, deg_x10: i16) {
        self.inject(CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged {
            deg_x10,
        }));
    }

    pub fn set_speed(&mut self, kph_x10: u16) {
        self.inject(CarEvent::Vehicle(VehicleEvent::SpeedChanged { kph_x10 }));
    }

    pub fn set_gear(&mut self, gear: Gear) {
        self.inject(CarEvent::Vehicle(VehicleEvent::GearChanged { gear }));
    }

    pub fn set_parking_brake(&mut self, engaged: bool) {
        self.inject(CarEvent::Vehicle(VehicleEvent::ParkingBrakeChanged {
            engaged,
        }));
    }

    pub fn press_button(&mut self, key: CarKey, pressed: bool) {
        self.inject(CarEvent::Input(InputEvent::Button { key, pressed }));
    }

    pub fn rotate_encoder(&mut self, id: RotaryId, delta: i32) {
        self.inject(CarEvent::Input(InputEvent::Rotary { id, delta }));
    }

    pub fn touch_event(&mut self, slot: u8, x: u16, y: u16, phase: TouchPhase) {
        self.inject(CarEvent::Input(InputEvent::Touch { slot, x, y, phase }));
    }

    fn record_command(&mut self, cmd: CarCommand) {
        if self.command_log.len() >= Self::MAX_COMMAND_LOG {
            self.command_log.pop_front();
        }
        self.command_log.push_back(cmd);
    }
}

impl CarHal for SimHal {
    fn capabilities(&self) -> HalCapabilities {
        self.caps.clone()
    }

    fn poll_event(&mut self) -> Result<Option<CarEvent>, HalError> {
        Ok(self.events.pop_front())
    }

    fn send_command(&mut self, cmd: CarCommand) -> Result<(), HalError> {
        match cmd.clone() {
            CarCommand::Power(PowerCommand::SetPowerHold { hold }) => {
                if !hold && self.reverse_engaged {
                    return Err(HalError(
                        "FMVSS 111: cannot drop power hold while Reverse is engaged".into(),
                    ));
                }
                self.power_hold = hold;
            }
            CarCommand::Power(PowerCommand::SignalNormalMode) => self.normal_mode = true,
            CarCommand::Power(PowerCommand::SignalPowerdownReady) => {
                if self.reverse_engaged {
                    return Err(HalError(
                        "FMVSS 111: powerdown inhibited while Reverse is engaged".into(),
                    ));
                }
                self.powerdown_ready = true;
                self.power_hold = false;
            }
            CarCommand::Camera(CameraCommand::SetCameraPower { enabled }) => {
                self.camera_power = enabled;
                self.inject(CarEvent::Camera(CameraEvent::CameraPowerGood {
                    ok: enabled,
                }));
            }
            CarCommand::Camera(CameraCommand::SetTestPattern { enabled }) => {
                self.test_pattern = enabled;
            }
            CarCommand::Hud(hud) => {
                if matches!(
                    hud,
                    HudCommand::SetNavGuidance { active: true, .. }
                        | HudCommand::SetHudBrightness { .. }
                ) {
                    if !self.caps.has_hud || !self.caps.hud_support.is_supported() {
                        return Err(HalError(
                            "Active Driving Display (ADD HUD) unsupported by simulated trim".into(),
                        ));
                    }
                    if self.reverse_engaged {
                        return Err(HalError(
                            "FMVSS 111: HUD guidance/brightness inhibited while Reverse is engaged"
                                .into(),
                        ));
                    }
                }
                if self.hud_history.len() >= Self::MAX_HUD_HISTORY {
                    self.hud_history.pop_front();
                }
                self.hud_history.push_back(hud.clone());
                self.last_hud = Some(hud);
            }
            CarCommand::Audio(AudioCommand::SetVolume { level }) => {
                self.volume = level.min(63);
                self.inject(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level: self.volume,
                    max: 63,
                    muted: self.muted,
                    stream: self.audio_focus.unwrap_or(AudioStream::Media),
                }));
            }
            CarCommand::Audio(AudioCommand::SetMute { muted }) => {
                self.muted = muted;
                self.inject(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level: self.volume,
                    max: 63,
                    muted,
                    stream: self.audio_focus.unwrap_or(AudioStream::Media),
                }));
            }
            CarCommand::Audio(AudioCommand::RequestFocus { stream }) => {
                self.audio_focus = Some(stream);
            }
            CarCommand::Audio(AudioCommand::ReleaseFocus { stream }) => {
                if self.audio_focus == Some(stream) {
                    self.audio_focus = None;
                }
            }
            CarCommand::Audio(AudioCommand::SetMicPower { enabled }) => {
                self.mic_power = enabled;
            }
            CarCommand::Audio(AudioCommand::SetEqParam { param, value }) => {
                if !self.caps.audio_eq_support(param).is_supported() {
                    return Err(HalError(format!(
                        "audio EQ parameter '{}' unsupported by simulated trim",
                        param.as_str()
                    )));
                }
                let clamped = param.clamp(value);
                self.audio_eq.insert(param, clamped);
                self.inject(CarEvent::Audio(AudioEvent::EqParamChanged {
                    param,
                    value: clamped,
                }));
            }
            CarCommand::Tuner(TunerCommand::SetFrequency { band, freq_khz }) => {
                self.tuner_band = band;
                self.tuner_freq_khz = freq_khz;
                self.inject(CarEvent::Tuner(TunerEvent::Tuned {
                    band,
                    freq_khz,
                    station_name: None,
                    stereo: true,
                    signal_strength: 80,
                }));
            }
            CarCommand::Tuner(TunerCommand::Seek { up }) => {
                let next = match self.tuner_band {
                    TunerBand::Fm => {
                        let delta = if up { 200 } else { -200 };
                        (self.tuner_freq_khz as i32 + delta).clamp(88100, 107900) as u32
                    }
                    TunerBand::Am => {
                        let delta = if up { 10 } else { -10 };
                        (self.tuner_freq_khz as i32 + delta).clamp(530, 1710) as u32
                    }
                };
                self.tuner_freq_khz = next;
                self.inject(CarEvent::Tuner(TunerEvent::Tuned {
                    band: self.tuner_band,
                    freq_khz: next,
                    station_name: None,
                    stereo: self.tuner_band == TunerBand::Fm,
                    signal_strength: 80,
                }));
            }
            CarCommand::Display(DisplayCommand::SetBrightness { level }) => {
                let clamped = level.min(5000);
                if self.reverse_engaged {
                    self.saved_brightness_before_reverse = Some(clamped);
                    self.brightness = clamped.max(Self::REVERSE_MIN_BRIGHTNESS);
                } else {
                    self.brightness = clamped;
                }
            }
            CarCommand::Display(DisplayCommand::SetNightMode { enabled }) => {
                self.night_mode = enabled;
                self.inject(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                    night_mode: enabled,
                    dimmer_level: if enabled { 30 } else { 100 },
                }));
            }
            CarCommand::VehicleSetting(VehicleSettingCommand::Set { key, value }) => {
                if self.reverse_engaged {
                    return Err(HalError(
                        "FMVSS 111: vehicle setting mutation inhibited while Reverse is engaged"
                            .into(),
                    ));
                }
                if !self.caps.vehicle_setting_support(key).is_supported() {
                    return Err(HalError(format!(
                        "vehicle setting '{}' unsupported by simulated trim",
                        key.as_str()
                    )));
                }
                key.validate_value(&value)?;
                self.vehicle_settings.insert(key, value.clone());
                self.inject(CarEvent::VehicleSetting(VehicleSettingEvent::Changed {
                    key,
                    value,
                }));
            }
        }
        self.record_command(cmd);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_reverse_inhibits_powerdown_and_backlight_blanking_until_disengaged() {
        let mut sim = SimHal::new();
        sim.send_command(CarCommand::Power(PowerCommand::SetPowerHold { hold: true }))
            .unwrap();
        assert!(sim.power_hold);

        sim.set_reverse(true);
        assert_eq!(
            sim.poll_event().unwrap(),
            Some(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Simulated
            }))
        );

        // FMVSS 111: Cannot blank backlight to 0 during Reverse
        sim.send_command(CarCommand::Display(DisplayCommand::SetBrightness {
            level: 0,
        }))
        .unwrap();
        assert_eq!(sim.brightness, SimHal::REVERSE_MIN_BRIGHTNESS);

        // FMVSS 111: ACC-OFF powerdown MUST be rejected while Reverse is engaged
        sim.set_acc(false);
        assert_eq!(
            sim.poll_event().unwrap(),
            Some(CarEvent::Power(PowerEvent::AccChanged { on: false }))
        );
        assert_eq!(
            sim.poll_event().unwrap(),
            Some(CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::AccOff,
                deadline_ms: 3000
            }))
        );
        assert!(
            sim.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
                .is_err()
        );
        assert!(sim.power_hold);
        assert!(!sim.powerdown_ready);

        // Once Reverse disengages, pre-Reverse brightness restores and powerdown proceeds cleanly!
        sim.set_reverse(false);
        let _ = sim.poll_event().unwrap();
        assert_eq!(sim.brightness, 0);
        sim.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
            .unwrap();
        assert!(sim.powerdown_ready);
        assert!(!sim.power_hold);
    }

    #[test]
    fn sim_am_band_seek_and_bounded_histories() {
        let mut sim = SimHal::new();
        sim.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
            band: TunerBand::Am,
            freq_khz: 1000,
        }))
        .unwrap();
        sim.send_command(CarCommand::Tuner(TunerCommand::Seek { up: true }))
            .unwrap();
        assert_eq!(sim.tuner_freq_khz, 1010);

        for _ in 0..(SimHal::MAX_HUD_HISTORY + 16) {
            sim.send_command(CarCommand::Hud(HudCommand::ClearHud))
                .unwrap();
        }
        assert_eq!(sim.hud_history.len(), SimHal::MAX_HUD_HISTORY);
    }

    #[test]
    fn sim_tuner_display_and_vehicle_settings() {
        let mut sim = SimHal::new();
        sim.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
            band: TunerBand::Fm,
            freq_khz: 89900,
        }))
        .unwrap();
        assert_eq!(sim.tuner_freq_khz, 89900);
        assert!(matches!(
            sim.poll_event().unwrap(),
            Some(CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 89900,
                ..
            }))
        ));

        sim.send_command(CarCommand::Display(DisplayCommand::SetBrightness {
            level: 9999,
        }))
        .unwrap();
        assert_eq!(sim.brightness, 5000);

        sim.send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::WalkAwayLock,
            value: VehicleSettingValue::Bool(true),
        }))
        .unwrap();
        assert_eq!(
            sim.vehicle_settings.get(&VehicleSettingKey::WalkAwayLock),
            Some(&VehicleSettingValue::Bool(true))
        );
        assert!(matches!(
            sim.poll_event().unwrap(),
            Some(CarEvent::VehicleSetting(VehicleSettingEvent::Changed {
                key: VehicleSettingKey::WalkAwayLock,
                value: VehicleSettingValue::Bool(true),
            }))
        ));
    }

    #[test]
    fn deterministic_clock_and_script_preserve_insertion_order() {
        let mut clock = SimClock::new_60hz();
        let mut script = DrivingScript::new()
            .at_ms(33, CarEvent::Vehicle(VehicleEvent::SpeedChanged { kph_x10: 50 }))
            .at_ms(
                16,
                CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                    night_mode: true,
                    dimmer_level: 20,
                }),
            )
            .at_ms(
                16,
                CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged { deg_x10: -120 }),
            )
            .finalize();

        assert!(script.drain_due(clock.now_ms()).is_empty());
        clock.advance(); // 16.667 ms -> now_ms() == 16
        let due1 = script.drain_due(clock.now_ms());
        assert_eq!(due1.len(), 2);
        assert!(matches!(
            due1[0],
            CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                night_mode: true,
                ..
            })
        ));
        assert!(matches!(
            due1[1],
            CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged { deg_x10: -120 })
        ));
        clock.advance(); // 33.334 ms -> now_ms() == 33
        let due2 = script.drain_due(clock.now_ms());
        assert_eq!(due2.len(), 1);
        assert!(script.is_finished());
    }
}
