//! Zero-allocation bridge between `greenlight-hal` Layer 1 hardware events/commands
//! and the `greenlight-kodo` UI state engine (`KodoInput` / `KodoAction`).
//!
//! Designed for `greenlight-daemon`'s 60 Hz event loop: zero heap allocations on
//! the hot path (events map directly to `Copy` inputs, and outbound actions map
//! into a stack-allocated `HalCommandBatch`).

use greenlight_hal::{
    AudioCommand, CameraEvent, CarCommand, CarEvent, CarKey, DisplayCommand, HudCommand,
    InputEvent, PowerCommand, PowerEvent, RotaryId, TouchPhase, TunerBand, TunerCommand,
    VehicleEvent, VehicleSettingCommand, VehicleSettingKey, VehicleSettingValue,
};

use crate::state::{AudioStream, HardKey, KodoAction, KodoInput, TouchEventKind};

/// Zero-allocation fixed-capacity container for 0..=2 `CarCommand`s emitted from a single `KodoAction`.
#[derive(Debug, Default)]
pub struct HalCommandBatch {
    slots: [Option<CarCommand>; 2],
    len: usize,
}

impl HalCommandBatch {
    #[inline]
    pub fn empty() -> Self {
        Self {
            slots: [None, None],
            len: 0,
        }
    }

    #[inline]
    pub fn one(cmd: CarCommand) -> Self {
        Self {
            slots: [Some(cmd), None],
            len: 1,
        }
    }

    #[inline]
    pub fn two(a: CarCommand, b: CarCommand) -> Self {
        Self {
            slots: [Some(a), Some(b)],
            len: 2,
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl IntoIterator for HalCommandBatch {
    type Item = CarCommand;
    type IntoIter = HalCommandBatchIter;

    fn into_iter(self) -> Self::IntoIter {
        HalCommandBatchIter {
            slots: self.slots,
            idx: 0,
            len: self.len,
        }
    }
}

pub struct HalCommandBatchIter {
    slots: [Option<CarCommand>; 2],
    idx: usize,
    len: usize,
}

impl Iterator for HalCommandBatchIter {
    type Item = CarCommand;

    fn next(&mut self) -> Option<Self::Item> {
        if self.idx >= self.len {
            return None;
        }
        let item = self.slots[self.idx].take();
        self.idx += 1;
        item
    }
}

/// Converts a Layer 1 `greenlight-hal` hardware event into a `KodoInput`.
///
/// Only primary touch (`slot == 0`) and rising button edges (`pressed == true`)
/// are forwarded into the Kodo UI engine. Returns `None` for events handled
/// outside the compositor (e.g., watchdog heartbeats, raw speed telemetry).
pub fn hal_event_to_kodo_input(event: &CarEvent) -> Option<KodoInput> {
    match event {
        // FMVSS 111 Reverse camera safety preemption (instant 0 ms cut)
        CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
            Some(KodoInput::ReverseChanged { engaged: *engaged })
        }

        // Power / ACC sleep-wake choreography
        CarEvent::Power(PowerEvent::AccChanged { on }) => {
            Some(KodoInput::WakeSleep { awake: *on })
        }
        CarEvent::Power(PowerEvent::ShutdownRequested { .. }) => {
            Some(KodoInput::WakeSleep { awake: false })
        }

        // Vehicle CAN/VIP illumination & steering wheel angle
        CarEvent::Vehicle(VehicleEvent::IlluminationChanged { night_mode, .. }) => {
            Some(KodoInput::IlluminationChanged {
                day_mode: !*night_mode,
            })
        }
        CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged { deg_x10 }) => {
            Some(KodoInput::SteeringAngleDeg(*deg_x10 as f32 * 0.1))
        }

        // Rotary encoders (Commander + Volume)
        CarEvent::Input(InputEvent::Rotary { id, delta }) => {
            let clamped = (*delta).clamp(i8::MIN as i32, i8::MAX as i32) as i8;
            if clamped == 0 {
                return None;
            }
            match id {
                RotaryId::Commander => Some(KodoInput::CommanderRotate(clamped)),
                RotaryId::Volume => Some(KodoInput::VolumeDelta(clamped)),
            }
        }

        // Hard keys & Commander D-pad (rising edge only)
        CarEvent::Input(InputEvent::Button { key, pressed }) => {
            if !*pressed {
                return None;
            }
            match key {
                CarKey::CommanderPush => Some(KodoInput::KeyPress(HardKey::CommanderPush)),
                CarKey::Back => Some(KodoInput::KeyPress(HardKey::Back)),
                CarKey::Home => Some(KodoInput::KeyPress(HardKey::Home)),
                CarKey::Nav => Some(KodoInput::KeyPress(HardKey::Nav)),
                CarKey::Music => Some(KodoInput::KeyPress(HardKey::Music)),
                CarKey::SwcMute => Some(KodoInput::KeyPress(HardKey::Mute)),
                CarKey::CommanderUp => Some(KodoInput::KeyPress(HardKey::Up)),
                CarKey::CommanderDown => Some(KodoInput::KeyPress(HardKey::Down)),
                CarKey::CommanderLeft => Some(KodoInput::CommanderRotate(-1)),
                CarKey::CommanderRight => Some(KodoInput::CommanderRotate(1)),
                CarKey::SwcVolumeUp => Some(KodoInput::VolumeDelta(1)),
                CarKey::SwcVolumeDown => Some(KodoInput::VolumeDelta(-1)),
                CarKey::Favorites
                | CarKey::SwcTrackNext
                | CarKey::SwcTrackPrev
                | CarKey::SwcVoice
                | CarKey::SwcCallAnswer
                | CarKey::SwcCallHangup => None,
            }
        }

        // Primary capacitive touchscreen (800x480 logical coordinates)
        CarEvent::Input(InputEvent::Touch { slot, x, y, phase }) => {
            if *slot != 0 {
                return None;
            }
            let kind = match phase {
                TouchPhase::Down => TouchEventKind::Down,
                TouchPhase::Move => TouchEventKind::Move,
                TouchPhase::Up => TouchEventKind::Up,
                TouchPhase::Cancel => TouchEventKind::Cancel,
            };
            Some(KodoInput::Touch {
                kind,
                x: *x as f32,
                y: *y as f32,
            })
        }

        // Events consumed directly by other daemon subsystems
        CarEvent::Power(_)
        | CarEvent::Camera(_)
        | CarEvent::Audio(_)
        | CarEvent::Vehicle(_)
        | CarEvent::Tuner(_)
        | CarEvent::VehicleSetting(_) => None,
    }
}

/// Converts a semantic `KodoAction` emitted by `KodoEngine::drain_actions()` into
/// zero or more Layer 1 `greenlight-hal` `CarCommand`s.
///
/// Projection-specific actions (`FocusCarPlay`, `ReturnFromCarPlay`, `SetAudioSource`,
/// `UsbSetPlaying`, `UsbSelectTrack`) are routed by `greenlight-daemon` to the CarPlay /
/// USB audio subsystem rather than Layer 1 hardware HAL, so they return an empty batch here.
pub fn kodo_action_to_hal_commands(action: KodoAction) -> HalCommandBatch {
    match action {
        KodoAction::SetFmFrequencyKhz(freq_khz) => {
            HalCommandBatch::one(CarCommand::Tuner(TunerCommand::SetFrequency {
                band: TunerBand::Fm,
                freq_khz,
            }))
        }

        // Mazda safety/UX invariant: only Music can be muted; adjusting Nav or Phone volume
        // MUST NEVER emit `SetMute { muted: false }` and accidentally unmute muted Music!
        KodoAction::SetVolume {
            stream: AudioStream::Music,
            level,
            muted,
        } => HalCommandBatch::two(
            CarCommand::Audio(AudioCommand::SetVolume { level }),
            CarCommand::Audio(AudioCommand::SetMute { muted }),
        ),

        KodoAction::SetVolume {
            stream: AudioStream::Nav | AudioStream::Phone,
            level,
            ..
        } => HalCommandBatch::one(CarCommand::Audio(AudioCommand::SetVolume { level })),

        KodoAction::SetDayMode(day_mode) => {
            HalCommandBatch::one(CarCommand::Display(DisplayCommand::SetNightMode {
                enabled: !day_mode,
            }))
        }

        // Night Trim (-2..=+2) maps onto Mazda Gen-1 LVDS UART1 backlight range (500..=5000).
        KodoAction::SetNightTrim(trim) => {
            let level = (2500 + (trim as i32) * 500).clamp(500, 5000) as u16;
            HalCommandBatch::one(CarCommand::Display(DisplayCommand::SetBrightness { level }))
        }

        // Vehicle settings category (cat_idx == 1) -> CAN/VIP body settings & Active Driving Display HUD
        KodoAction::SettingChanged {
            cat_idx: 1,
            row_idx,
            value,
        } => match row_idx {
            // Row 0: HUD Height (-5..=+5)
            0 => HalCommandBatch::one(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                key: VehicleSettingKey::HudHeight,
                value: VehicleSettingValue::Int(value),
            })),
            // Row 1: HUD Brightness (-3..=+3 -> 0..=100%)
            1 => {
                let percent = (((value + 3) * 100) / 6).clamp(0, 100) as u8;
                HalCommandBatch::one(CarCommand::Hud(HudCommand::SetHudBrightness { percent }))
            }
            // Row 2: Walk-Away Lock
            2 => HalCommandBatch::one(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                key: VehicleSettingKey::WalkAwayLock,
                value: VehicleSettingValue::Bool(value != 0),
            })),
            // Row 4: 3-Blink Turn Signal
            4 => HalCommandBatch::one(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                key: VehicleSettingKey::ThreeBlinkTurnSignal,
                value: VehicleSettingValue::Bool(value != 0),
            })),
            // Row 6: Auto Headlight Sensitivity (0=Low, 1=Normal, 2=High)
            6 => HalCommandBatch::one(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                key: VehicleSettingKey::AutoHeadlightSensitivity,
                value: VehicleSettingValue::Int(value),
            })),
            _ => HalCommandBatch::empty(),
        },

        KodoAction::RequestDeepSleep => {
            HalCommandBatch::one(CarCommand::Power(PowerCommand::SignalPowerdownReady))
        }

        // Handled by CarPlay / USB / DSP services inside greenlight-daemon
        KodoAction::FocusCarPlay { .. }
        | KodoAction::ReturnFromCarPlay
        | KodoAction::SetAudioSource(_)
        | KodoAction::UsbSetPlaying(_)
        | KodoAction::UsbSelectTrack(_)
        | KodoAction::SettingChanged { .. } => HalCommandBatch::empty(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::AudioStream;
    use greenlight_hal::ReverseSource;

    #[test]
    fn maps_reverse_illumination_steering_and_inputs() {
        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            })),
            Some(KodoInput::ReverseChanged { engaged: true })
        );

        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                night_mode: false,
                dimmer_level: 10,
            })),
            Some(KodoInput::IlluminationChanged { day_mode: true })
        );

        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged {
                deg_x10: -145,
            })),
            Some(KodoInput::SteeringAngleDeg(-14.5))
        );

        // Button release ignored; press mapped
        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Input(InputEvent::Button {
                key: CarKey::Nav,
                pressed: false,
            })),
            None
        );
        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Input(InputEvent::Button {
                key: CarKey::Nav,
                pressed: true,
            })),
            Some(KodoInput::KeyPress(HardKey::Nav))
        );

        // Secondary touch slot ignored; slot 0 mapped
        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Input(InputEvent::Touch {
                slot: 1,
                x: 100,
                y: 200,
                phase: TouchPhase::Down,
            })),
            None
        );
        assert_eq!(
            hal_event_to_kodo_input(&CarEvent::Input(InputEvent::Touch {
                slot: 0,
                x: 400,
                y: 240,
                phase: TouchPhase::Move,
            })),
            Some(KodoInput::Touch {
                kind: TouchEventKind::Move,
                x: 400.0,
                y: 240.0,
            })
        );
    }

    #[test]
    fn maps_kodo_actions_to_hal_commands_zero_alloc() {
        let cmds: Vec<CarCommand> = kodo_action_to_hal_commands(KodoAction::SetVolume {
            stream: AudioStream::Music,
            level: 28,
            muted: false,
        })
        .into_iter()
        .collect();
        assert_eq!(
            cmds,
            vec![
                CarCommand::Audio(AudioCommand::SetVolume { level: 28 }),
                CarCommand::Audio(AudioCommand::SetMute { muted: false }),
            ]
        );

        // Nav and Phone volume changes MUST NOT emit SetMute (never unmute muted Music!)
        for stream in [AudioStream::Nav, AudioStream::Phone] {
            let stream_cmds: Vec<CarCommand> = kodo_action_to_hal_commands(KodoAction::SetVolume {
                stream,
                level: 30,
                muted: false,
            })
            .into_iter()
            .collect();
            assert_eq!(
                stream_cmds,
                vec![CarCommand::Audio(AudioCommand::SetVolume { level: 30 })]
            );
        }

        let tune: Vec<CarCommand> =
            kodo_action_to_hal_commands(KodoAction::SetFmFrequencyKhz(91_500))
                .into_iter()
                .collect();
        assert_eq!(
            tune,
            vec![CarCommand::Tuner(TunerCommand::SetFrequency {
                band: TunerBand::Fm,
                freq_khz: 91_500,
            })]
        );

        let hud: Vec<CarCommand> = kodo_action_to_hal_commands(KodoAction::SettingChanged {
            cat_idx: 1,
            row_idx: 1,
            value: 3,
        })
        .into_iter()
        .collect();
        assert_eq!(
            hud,
            vec![CarCommand::Hud(HudCommand::SetHudBrightness { percent: 100 })]
        );

        let sleep: Vec<CarCommand> =
            kodo_action_to_hal_commands(KodoAction::RequestDeepSleep)
                .into_iter()
                .collect();
        assert_eq!(
            sleep,
            vec![CarCommand::Power(PowerCommand::SignalPowerdownReady)]
        );
    }
}
