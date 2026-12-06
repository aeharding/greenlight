//! Mazda Connect Gen-1 CMU Board Support HAL (`greenlight-hal-mazda-gen1`)
//!
//! Hardware-verified addresses on i.MX6Q rev 1.2 (`74.00.324A NA`):
//! - `i2c-0 @ 0x18`: TI TLV320AIC310x stereo audio codec (`mazda-aic310x`, ALSA card 0)
//! - `i2c-1 @ 0x20`: Analog Devices ADV7180 CVBS backup camera decoder (IRQ GPIO6_IO16)
//! - `i2c-2 @ 0x10`: Apple MFi 2.0C Auth Coprocessor (Reset GPIO1_IO16)
//! - `spidev1.0` (`ecspi2 @ 0x0200c000`, 4 MHz, Mode 3): Renesas VIP MCU (IRQ GPIO2_IO10)
//! - `uart1` (`/dev/ttymxc0`, 230400 8E1): 7" Mazda LVDS Display MCU (Touch + Backlight `0..=5000`)
//! - `uart5` (`/dev/ttymxc4`, 500 kbps 8N1 `O_RDONLY`, `DO_RS485_BUF_EN` `gpio-102` LOW): RS-485 `jciTds`/`SDLP` FM RDS/RBDS & HD Radio metadata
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

pub use crate::vip::{
    AtodByteOrder, AtodCalibration, AtodReading, AtodSample, AtodSampleWidth, decode_atod_frame,
};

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

/// Hard cap on pending `MazdaGen1Hal` outbound VIP SPI frames (matches `VipLinkState::enqueue`).
const MAX_VIP_OUTBOX: usize = 64;
/// Hard cap on pending `MazdaGen1Hal` HAL events for un-polled callers (P2-3).
const MAX_HAL_EVENTS: usize = 128;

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
    /// Explicit opt-in gate for verified stock Mazda v74 `VBS_RADIO`/`VBS_AM` VIP SPI TX frames
    /// (`0x0192`, `0x01a1`, `0x01b4`). Defaults to `false` until tested on a live vehicle/donor TAU.
    vip_radio_tx_enabled: bool,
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
            vip_radio_tx_enabled: false,
            events: VecDeque::new(),
            vip_outbox: VecDeque::new(),
        }
    }

    /// Enable or disable live VIP SPI transmission of verified stock Mazda v74 `VBS_RADIO`/`VBS_AM`
    /// frames (`0x0192`, `0x01a1`, `0x01b4`). Defaults to `false` until live vehicle/TAU testing.
    pub fn set_vip_radio_tx_enabled(&mut self, enabled: bool) {
        self.vip_radio_tx_enabled = enabled;
    }

    pub fn is_vip_radio_tx_enabled(&self) -> bool {
        self.vip_radio_tx_enabled
    }

    /// True if hardware Reverse is currently engaged (either hardkey GPIO43/bus or backlight state).
    pub fn is_reverse_active(&self) -> bool {
        self.hardkeys.is_reverse_active() || self.backlight.is_reverse_engaged()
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

    fn push_vip_tx(&mut self, msg: VipMessage) {
        if self.vip_outbox.len() >= MAX_VIP_OUTBOX {
            self.vip_outbox.pop_front();
        }
        self.vip_outbox.push_back(msg);
    }

    fn push_event(&mut self, ev: CarEvent) {
        if self.events.len() >= MAX_HAL_EVENTS {
            self.events.pop_front();
        }
        self.events.push_back(ev);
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
                if !hold && self.is_reverse_active() {
                    return Err(HalError(
                        "FMVSS 111: cannot release power hold while hardware Reverse is engaged"
                            .into(),
                    ));
                }
                self.push_vip_tx(VipMessage::ascii_bool(MSG_POWER_HOLD, hold));
            }
            CarCommand::Power(PowerCommand::SignalNormalMode) => {
                self.push_vip_tx(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true));
            }
            CarCommand::Power(PowerCommand::SignalPowerdownReady) => {
                if self.is_reverse_active() {
                    return Err(HalError(
                        "FMVSS 111: powerdown inhibited while hardware Reverse is engaged".into(),
                    ));
                }
                self.push_vip_tx(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, false));
                self.push_vip_tx(VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, true));
                self.push_vip_tx(VipMessage::ascii_bool(MSG_POWER_HOLD, false));
            }
            CarCommand::Camera(CameraCommand::SetCameraPower { enabled }) => {
                self.push_vip_tx(VipMessage::ascii_bool(MSG_CAM_PWR_EN, enabled));
            }
            CarCommand::Camera(CameraCommand::SetTestPattern { .. }) => {}
            CarCommand::Hud(_) => {}
            CarCommand::Audio(audio_cmd) => {
                if let AudioCommand::SetMicPower { enabled } = audio_cmd {
                    self.push_vip_tx(VipMessage::ascii_bool(MSG_MIC_PWR_EN, enabled));
                }
                if let Some(ev) = self.audio.handle_command(audio_cmd, self.now_ms)? {
                    self.push_event(ev);
                }
            }
            CarCommand::Tuner(tuner_cmd) => {
                // If switching bands (FM <-> AM), stock Mazda VBS sends `0x01b4` SourceSelect
                // before `0x01a1` DirectControl.
                let band_switch_msg = match tuner_cmd {
                    greenlight_hal::TunerCommand::SetFrequency { band, .. }
                        if band != self.tuner.band() =>
                    {
                        Some(tuner::encode_band_cmd(
                            band,
                            tuner::band_to_audio_source(self.tuner.band()),
                        ))
                    }
                    _ => None,
                };
                let (vip_msg, ev) = self.tuner.handle_command(tuner_cmd);
                if self.vip_radio_tx_enabled {
                    if let Some(sw) = band_switch_msg {
                        self.push_vip_tx(sw);
                    }
                    self.push_vip_tx(vip_msg);
                }
                if let Some(e) = ev {
                    self.push_event(e);
                }
            }
            CarCommand::Display(DisplayCommand::SetBrightness { level }) => {
                self.backlight.set_manual_brightness(level, self.now_ms)?;
            }
            CarCommand::Display(DisplayCommand::SetNightMode { enabled }) => {
                let _ = self
                    .backlight
                    .set_manual_night_override(Some(enabled), self.now_ms)?;
                self.push_event(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                    night_mode: enabled,
                    dimmer_level: if enabled { 30 } else { 100 },
                }));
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

        // FM Tuner tune does NOT emit provisional VIP SPI frames by default (P0-4 safety gate),
        // while still updating local state and emitting Tuned event!
        hal.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
            band: TunerBand::Fm,
            freq_khz: 91_500,
        }))
        .unwrap();
        assert!(hal.pop_vip_tx().is_none());
        assert!(matches!(
            hal.poll_event().unwrap(),
            Some(CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 91_500,
                ..
            }))
        ));

        // Explicit opt-in enables verified VIP SPI radio TX (0x01a1 DirectControl; 0x01b4 on band switch).
        hal.set_vip_radio_tx_enabled(true);
        hal.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
            band: TunerBand::Fm,
            freq_khz: 89_900,
        }))
        .unwrap();
        let tx = hal.pop_vip_tx().expect("expected opt-in VIP radio tune frame");
        assert_eq!(tx.msg_id, tuner::MSG_RADIO_DIRECT_CONTROL);
        assert_eq!(tx.payload, vec![0xA0, 0x09, 12, 0, 0, 0, 0, 0]);
        let _ = hal.poll_event().unwrap();

        // Band switch FM -> AM emits verified 0x01b4 SourceSelect BEFORE 0x01a1 DirectControl!
        hal.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
            band: TunerBand::Am,
            freq_khz: 1_010,
        }))
        .unwrap();
        let tx_sw = hal.pop_vip_tx().expect("expected 0x01b4 SourceSelect");
        assert_eq!(tx_sw.msg_id, tuner::MSG_AM_SOURCE_SELECT);
        assert_eq!(tx_sw.payload, vec![0xA0, 0x68, tuner::AUDIO_SRC_AM, tuner::AUDIO_SRC_FM]);
        let tx_am = hal.pop_vip_tx().expect("expected 0x01a1 AM DirectControl");
        assert_eq!(tx_am.msg_id, tuner::MSG_RADIO_DIRECT_CONTROL);
        assert_eq!(tx_am.payload, vec![0xA0, 0x09, 49, 0, 0, 0, 0, 0]);
        let _ = hal.poll_event().unwrap();

        // Display brightness updates LVDS backlight sink cleanly
        hal.send_command(CarCommand::Display(DisplayCommand::SetBrightness {
            level: 2400,
        }))
        .unwrap();
        assert_eq!(hal.backlight.sink().last_level, Some(2400));
    }

    #[test]
    fn p0_3_fmvss111_inhibits_powerdown_and_power_hold_drop_while_reverse_active() {
        let mut hal = MazdaGen1Hal::new();
        let _ = hal.hardkeys.on_reverse_gpio(true);
        assert!(hal.is_reverse_active());

        // Both SignalPowerdownReady and SetPowerHold(false) MUST be rejected with ZERO VIP TX!
        assert!(
            hal.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
                .is_err()
        );
        assert!(
            hal.send_command(CarCommand::Power(PowerCommand::SetPowerHold {
                hold: false
            }))
            .is_err()
        );
        assert!(hal.pop_vip_tx().is_none());

        // SetPowerHold(true) remains permitted during Reverse.
        hal.send_command(CarCommand::Power(PowerCommand::SetPowerHold {
            hold: true,
        }))
        .unwrap();
        assert_eq!(hal.pop_vip_tx().unwrap().msg_id, MSG_POWER_HOLD);

        // Once Reverse disengages, powerdown proceeds cleanly!
        let _ = hal.hardkeys.on_reverse_gpio(false);
        assert!(!hal.is_reverse_active());
        hal.send_command(CarCommand::Power(PowerCommand::SignalPowerdownReady))
            .unwrap();
        assert_eq!(hal.pop_vip_tx().unwrap().msg_id, MSG_MAP_NORMAL_MODE);
        assert_eq!(hal.pop_vip_tx().unwrap().msg_id, MSG_MAP_POWERDOWN_READY);
        assert_eq!(hal.pop_vip_tx().unwrap().msg_id, MSG_POWER_HOLD);
    }

    #[test]
    fn p2_3_hal_outbox_and_event_queues_stay_strictly_bounded() {
        let mut hal = MazdaGen1Hal::new();
        hal.set_vip_radio_tx_enabled(true);
        for i in 0..200u32 {
            hal.send_command(CarCommand::Tuner(TunerCommand::SetFrequency {
                band: TunerBand::Fm,
                freq_khz: 87_700 + (i % 100) * 200,
            }))
            .unwrap();
        }
        assert_eq!(hal.vip_outbox.len(), MAX_VIP_OUTBOX);
        assert_eq!(hal.events.len(), MAX_HAL_EVENTS);
    }
}
