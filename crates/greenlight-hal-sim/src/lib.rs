//! Desktop Simulator HAL (`greenlight-hal-sim`)
//!
//! Enables developing and testing the entire Greenlight OS Layer 2 stack
//! (compositor, projection switcher, HUD API, camera override) on macOS/Linux
//! without needing physical bench hardware.

use greenlight_hal::*;
use std::collections::{HashMap, VecDeque};

pub struct SimHal {
    caps: HalCapabilities,
    events: VecDeque<CarEvent>,
    pub power_hold: bool,
    pub normal_mode: bool,
    pub powerdown_ready: bool,
    pub camera_power: bool,
    pub test_pattern: bool,
    pub volume: u8,
    pub muted: bool,
    pub brightness: u16,
    pub night_mode: bool,
    pub tuner_band: TunerBand,
    pub tuner_freq_khz: u32,
    pub vehicle_settings: HashMap<VehicleSettingKey, VehicleSettingValue>,
    pub last_hud: Option<HudCommand>,
}

impl Default for SimHal {
    fn default() -> Self {
        Self::new()
    }
}

impl SimHal {
    pub fn new() -> Self {
        Self {
            caps: HalCapabilities {
                board_id: "sim-desktop-v1".into(),
                has_backup_camera: true,
                has_mfi_coprocessor: false,
                has_hud: true,
                has_commander_knob: true,
                display_width: 800,
                display_height: 480,
            },
            events: VecDeque::new(),
            power_hold: false,
            normal_mode: false,
            powerdown_ready: false,
            camera_power: false,
            test_pattern: false,
            volume: 20,
            muted: false,
            brightness: 5000,
            night_mode: false,
            tuner_band: TunerBand::Fm,
            tuner_freq_khz: 88700,
            vehicle_settings: HashMap::new(),
            last_hud: None,
        }
    }

    pub fn inject(&mut self, event: CarEvent) {
        self.events.push_back(event);
    }

    pub fn set_reverse(&mut self, engaged: bool) {
        self.inject(CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged,
            source: ReverseSource::Simulated,
        }));
    }

    pub fn set_acc(&mut self, on: bool) {
        self.inject(CarEvent::Power(PowerEvent::AccChanged { on }));
        if !on {
            self.inject(CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::AccOff,
                deadline_ms: 3000,
            }));
        }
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
        match cmd {
            CarCommand::Power(PowerCommand::SetPowerHold { hold }) => self.power_hold = hold,
            CarCommand::Power(PowerCommand::SignalNormalMode) => self.normal_mode = true,
            CarCommand::Power(PowerCommand::SignalPowerdownReady) => {
                self.powerdown_ready = true;
                self.power_hold = false;
            }
            CarCommand::Camera(CameraCommand::SetCameraPower { enabled }) => {
                self.camera_power = enabled;
                self.inject(CarEvent::Camera(CameraEvent::CameraPowerGood { ok: enabled }));
            }
            CarCommand::Camera(CameraCommand::SetTestPattern { enabled }) => {
                self.test_pattern = enabled;
            }
            CarCommand::Hud(hud) => {
                self.last_hud = Some(hud);
            }
            CarCommand::Audio(AudioCommand::SetVolume { level }) => {
                self.volume = level;
                self.inject(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level,
                    max: 63,
                    muted: self.muted,
                }));
            }
            CarCommand::Audio(AudioCommand::SetMute { muted }) => {
                self.muted = muted;
                self.inject(CarEvent::Audio(AudioEvent::VolumeChanged {
                    level: self.volume,
                    max: 63,
                    muted,
                }));
            }
            CarCommand::Audio(_) => {}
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
                let delta = if up { 200 } else { -200 };
                let next = (self.tuner_freq_khz as i32 + delta).clamp(88100, 107900) as u32;
                self.tuner_freq_khz = next;
                self.inject(CarEvent::Tuner(TunerEvent::Tuned {
                    band: self.tuner_band,
                    freq_khz: next,
                    station_name: None,
                    stereo: true,
                    signal_strength: 80,
                }));
            }
            CarCommand::Display(DisplayCommand::SetBrightness { level }) => {
                self.brightness = level.min(5000);
            }
            CarCommand::Display(DisplayCommand::SetNightMode { enabled }) => {
                self.night_mode = enabled;
                self.inject(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                    night_mode: enabled,
                    dimmer_level: if enabled { 30 } else { 100 },
                }));
            }
            CarCommand::VehicleSetting(VehicleSettingCommand::Set { key, value }) => {
                self.vehicle_settings.insert(key, value.clone());
                self.inject(CarEvent::VehicleSetting(VehicleSettingEvent::Changed {
                    key,
                    value,
                }));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_reverse_and_acc_shutdown_flow() {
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
        sim.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
            .unwrap();
        assert!(sim.powerdown_ready);
        assert!(!sim.power_hold);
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
}
