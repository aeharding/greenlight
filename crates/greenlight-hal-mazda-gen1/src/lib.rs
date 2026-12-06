//! Mazda Connect Gen-1 CMU Board Support HAL (`greenlight-hal-mazda-gen1`)
//!
//! Hardware-verified addresses on i.MX6Q rev 1.2 (`74.00.324A NA`):
//! - `i2c-0 @ 0x18`: TI TLV320AIC310x stereo audio codec (`mazda-aic310x`, ALSA card 0)
//! - `i2c-1 @ 0x20`: Analog Devices ADV7180 CVBS backup camera decoder (IRQ GPIO6_IO16)
//! - `i2c-2 @ 0x10`: Apple MFi 2.0C Auth Coprocessor (Reset GPIO1_IO16)
//! - `spidev1.0` (`ecspi2 @ 0x0200c000`, 4 MHz, Mode 3): Renesas VIP MCU (IRQ GPIO2_IO10)
//! - `uart1` (`/dev/ttymxc0`, 230400 8E1): 7" Mazda LVDS Display MCU (Touch + Backlight `0..=5000`)
//! - `uart5` (`/dev/ttymxc4`, RS-485 `jciTds`): Live FM RDS/RBDS & HD Radio PAD metadata
//! - `ecspi1` (`mx25l6405d` NOR flash), `gpmi` NAND, `usdhc3` eMMC, `ocotp` eFuses:
//!   DISABLED for zero brick risk.

pub mod adv7180;
pub mod audio;
pub mod backlight;
pub mod carplay_ie;
pub mod hardkeys;
pub mod lvds_uart;
pub mod mfi;
pub mod tuner;
pub mod vip;

use crate::audio::{AudioDspRouter, AudioHardware, MockAudioHardware};
use crate::backlight::{BacklightSink, DayNightBacklightController, MockBacklightSink};
use crate::hardkeys::SmartHardKeyDecoder;
use crate::tuner::FmTunerController;
use crate::vip::{
    VipMessage, MSG_CAM_PWR_EN, MSG_MAP_NORMAL_MODE, MSG_MAP_POWERDOWN_READY, MSG_MIC_PWR_EN,
    MSG_POWER_HOLD,
};
use greenlight_hal::{
    AudioCommand, CameraCommand, CarCommand, CarEvent, CarHal, DisplayCommand, HalCapabilities,
    HalError, PowerCommand, VehicleEvent,
};
use std::collections::VecDeque;

pub fn mazda_gen1_capabilities() -> HalCapabilities {
    HalCapabilities {
        board_id: "mazda-gen1-imx6q".into(),
        has_backup_camera: true,
        has_mfi_coprocessor: true,
        has_hud: true,
        has_commander_knob: true,
        display_width: 800,
        display_height: 480,
    }
}

/// Integrated Mazda Gen-1 board HAL combining Audio/DSP polite ducking, dual-bus FM/RDS tuner,
/// Day/Night smooth LVDS backlight ramp, smart Commander/SWC hard-key decoding, and VIP SPI outbox.
pub struct MazdaGen1Hal<A: AudioHardware = MockAudioHardware, B: BacklightSink = MockBacklightSink>
{
    caps: HalCapabilities,
    pub audio: AudioDspRouter<A>,
    pub tuner: FmTunerController,
    pub backlight: DayNightBacklightController<B>,
    pub hardkeys: SmartHardKeyDecoder,
    now_ms: u64,
    events: VecDeque<CarEvent>,
    vip_outbox: VecDeque<VipMessage>,
}

impl Default for MazdaGen1Hal<MockAudioHardware, MockBacklightSink> {
    fn default() -> Self {
        Self::new()
    }
}

impl MazdaGen1Hal<MockAudioHardware, MockBacklightSink> {
    pub fn new() -> Self {
        Self::with_backends(MockAudioHardware::new(), MockBacklightSink::new())
    }
}

impl<A: AudioHardware, B: BacklightSink> MazdaGen1Hal<A, B> {
    pub fn with_backends(audio_hw: A, backlight_sink: B) -> Self {
        Self {
            caps: mazda_gen1_capabilities(),
            audio: AudioDspRouter::new(audio_hw),
            tuner: FmTunerController::new(),
            backlight: DayNightBacklightController::new(backlight_sink),
            hardkeys: SmartHardKeyDecoder::new(),
            now_ms: 0,
            events: VecDeque::new(),
            vip_outbox: VecDeque::new(),
        }
    }

    /// Advance the HAL's monotonic clock and tick backlight ramp & audio sticky-latch timers.
    pub fn tick(&mut self, now_ms: u64) -> Result<(), HalError> {
        self.now_ms = now_ms;
        self.audio.tick(now_ms)?;
        let _ = self.backlight.tick(now_ms)?;
        Ok(())
    }

    /// Pop the next outbound Renesas VIP SPI message queued by HAL commands (tuner/power/cam/mic).
    pub fn pop_vip_tx(&mut self) -> Option<VipMessage> {
        self.vip_outbox.pop_front()
    }
}

impl<A: AudioHardware, B: BacklightSink> CarHal for MazdaGen1Hal<A, B> {
    fn capabilities(&self) -> HalCapabilities {
        self.caps.clone()
    }

    fn poll_event(&mut self) -> Result<Option<CarEvent>, HalError> {
        Ok(self.events.pop_front())
    }

    fn send_command(&mut self, cmd: CarCommand) -> Result<(), HalError> {
        match cmd {
            CarCommand::Power(PowerCommand::SetPowerHold { hold }) => {
                self.vip_outbox
                    .push_back(VipMessage::ascii_bool(MSG_POWER_HOLD, hold));
            }
            CarCommand::Power(PowerCommand::SignalNormalMode) => {
                self.vip_outbox
                    .push_back(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true));
            }
            CarCommand::Power(PowerCommand::SignalPowerdownReady) => {
                self.vip_outbox
                    .push_back(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, false));
                self.vip_outbox
                    .push_back(VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, true));
                self.vip_outbox
                    .push_back(VipMessage::ascii_bool(MSG_POWER_HOLD, false));
            }
            CarCommand::Camera(CameraCommand::SetCameraPower { enabled }) => {
                self.vip_outbox
                    .push_back(VipMessage::ascii_bool(MSG_CAM_PWR_EN, enabled));
            }
            CarCommand::Camera(CameraCommand::SetTestPattern { .. }) => {}
            CarCommand::Hud(_) => {}
            CarCommand::Audio(audio_cmd) => {
                if let AudioCommand::SetMicPower { enabled } = audio_cmd {
                    self.vip_outbox
                        .push_back(VipMessage::ascii_bool(MSG_MIC_PWR_EN, enabled));
                }
                if let Some(ev) = self.audio.handle_command(audio_cmd, self.now_ms)? {
                    self.events.push_back(ev);
                }
            }
            CarCommand::Tuner(tuner_cmd) => {
                let (vip_msg, ev) = self.tuner.handle_command(tuner_cmd);
                self.vip_outbox.push_back(vip_msg);
                if let Some(e) = ev {
                    self.events.push_back(e);
                }
            }
            CarCommand::Display(DisplayCommand::SetBrightness { level }) => {
                self.backlight.set_manual_brightness(level, self.now_ms)?;
            }
            CarCommand::Display(DisplayCommand::SetNightMode { enabled }) => {
                let _ = self
                    .backlight
                    .set_manual_night_override(Some(enabled), self.now_ms)?;
                self.events.push_back(CarEvent::Vehicle(
                    VehicleEvent::IlluminationChanged {
                        night_mode: enabled,
                        dimmer_level: if enabled { 30 } else { 100 },
                    },
                ));
            }
            CarCommand::VehicleSetting(_) => {}
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::{AudioEvent, AudioStream, TunerBand, TunerCommand, TunerEvent};

    #[test]
    fn mazda_hal_end_to_end_audio_tuner_and_display_commands() {
        let mut hal = MazdaGen1Hal::new();
        hal.audio.init(0).unwrap();
        assert_eq!(hal.capabilities().board_id, "mazda-gen1-imx6q");

        // Audio polite ducking via CarCommand
        hal.send_command(CarCommand::Audio(AudioCommand::RequestFocus {
            stream: AudioStream::Navigation,
        }))
        .unwrap();
        assert!(matches!(
            hal.poll_event().unwrap(),
            Some(CarEvent::Audio(AudioEvent::VolumeChanged { muted: false, .. }))
        ));
        assert_eq!(hal.audio.hardware().last_duck_db, audio::DEFAULT_NAV_DUCK_DB);

        // FM Tuner tune queues VIP SPI 0x0101 frame and emits Tuned event
        hal.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
            band: TunerBand::Fm,
            freq_khz: 91_500,
        }))
        .unwrap();
        let tx = hal.pop_vip_tx().expect("expected VIP radio tune frame");
        assert_eq!(tx.msg_id, tuner::MSG_RADIO_TUNE_FREQ);
        assert!(matches!(
            hal.poll_event().unwrap(),
            Some(CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 91_500,
                ..
            }))
        ));

        // Display brightness updates LVDS backlight sink cleanly
        hal.send_command(CarCommand::Display(DisplayCommand::SetBrightness {
            level: 2400,
        }))
        .unwrap();
        assert_eq!(hal.backlight.sink().last_level, Some(2400));
    }
}
