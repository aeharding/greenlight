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
pub mod oem_controls;
pub mod tuner;
pub mod vip;

pub use crate::oem_controls::{
    HudGuidanceState, MazdaAddHudController, MazdaBcmSettingsController, MazdaBoseEqController,
    OemBusTxPolicy, VbsAmValueEncoding,
};
pub use crate::vip::{
    AtodByteOrder, AtodCalibration, AtodReading, AtodSample, AtodSampleWidth, DoorUnlockRule,
    decode_atod_frame,
};

use crate::audio::{AmplifierProfile, AudioDspRouter, AudioHardware, MockAudioHardware};
use crate::backlight::{BacklightSink, DayNightBacklightController, MockBacklightSink};
use crate::hardkeys::SmartHardKeyDecoder;
use crate::tuner::FmTunerController;
use crate::vip::{
    VipMessage, MSG_CAM_PWR_EN, MSG_MAP_NORMAL_MODE, MSG_MAP_POWERDOWN_READY, MSG_MIC_PWR_EN,
    MSG_POWER_HOLD,
};
use greenlight_hal::{
    AudioCommand, CameraCommand, CapabilitySupport, CarCommand, CarEvent, CarHal, DisplayCommand,
    HalCapabilities, HalError, PowerCommand, VehicleEvent,
};
use std::collections::VecDeque;

/// Build accurate, Kodo-Rule-05-compliant [`HalCapabilities`] for a specific Mazda Gen-1 vehicle
/// trim (amplifier profile + ADD HUD hardware presence) and [`OemBusTxPolicy`].
pub fn mazda_gen1_capabilities_for(
    amp_profile: AmplifierProfile,
    has_add_hud_hw: bool,
    tx_policy: OemBusTxPolicy,
) -> HalCapabilities {
    let eq = MazdaBoseEqController::new(amp_profile);
    let bcm = MazdaBcmSettingsController::new(has_add_hud_hw);
    HalCapabilities {
        board_id: "mazda-gen1-imx6q".into(),
        has_backup_camera: true,
        has_mfi_coprocessor: true,
        has_hud: has_add_hud_hw,
        has_commander_knob: true,
        display_width: 800,
        display_height: 480,
        hud_support: if has_add_hud_hw {
            CapabilitySupport::OptInExperimental
        } else {
            CapabilitySupport::Unsupported
        },
        hud_live_tx_enabled: has_add_hud_hw && tx_policy.add_hud_tx_enabled,
        supported_audio_eq: eq.descriptors(tx_policy.vbs_am_eq_tx_enabled),
        supported_vehicle_settings: bcm.descriptors(tx_policy.bcm_settings_tx_enabled),
    }
}

/// Default conservative Mazda Gen-1 capabilities (`StandardLine`, no ADD HUD assumed, all opt-in
/// OEM vehicle-bus TX disabled so zero phantom controls appear in production UI by default).
pub fn mazda_gen1_capabilities() -> HalCapabilities {
    mazda_gen1_capabilities_for(
        AmplifierProfile::StandardLine,
        false,
        OemBusTxPolicy::default(),
    )
}

/// Hard cap on pending `MazdaGen1Hal` outbound VIP SPI frames (matches `VipLinkState::enqueue`).
const MAX_VIP_OUTBOX: usize = 64;
/// Hard cap on pending `MazdaGen1Hal` HAL events for un-polled callers (P2-3).
const MAX_HAL_EVENTS: usize = 128;

/// Integrated Mazda Gen-1 board HAL combining Audio/DSP polite ducking, verified `VBS_AM` Bose EQ,
/// dual-bus FM/RDS tuner, Day/Night smooth LVDS backlight ramp, Active Driving Display (ADD HUD),
/// BCM vehicle settings, smart Commander/SWC hard-key decoding, and bounded VIP SPI outbox.
pub struct MazdaGen1Hal<A: AudioHardware = MockAudioHardware, B: BacklightSink = MockBacklightSink>
{
    caps: HalCapabilities,
    pub audio: AudioDspRouter<A>,
    bose_eq: MazdaBoseEqController,
    hud: MazdaAddHudController,
    bcm_settings: MazdaBcmSettingsController,
    pub tuner: FmTunerController,
    pub backlight: DayNightBacklightController<B>,
    pub hardkeys: SmartHardKeyDecoder,
    now_ms: u64,
    /// Explicit opt-in gate for verified stock Mazda v74 `VBS_RADIO`/`VBS_AM` VIP SPI TX frames
    /// (`0x0192`, `0x01a1`, `0x01b4`). Defaults to `false` until tested on a live vehicle/donor TAU.
    vip_radio_tx_enabled: bool,
    /// Explicit per-bus opt-in gate for `VBS_AM` EQ (`0x0189`), provisional ADD HUD, and provisional
    /// BCM vehicle-setting VIP SPI TX frames (`AGENTS.md` §4). All default to `false`.
    oem_tx_policy: OemBusTxPolicy,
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
        let oem_tx_policy = OemBusTxPolicy::default();
        let bose_eq = MazdaBoseEqController::new(AmplifierProfile::StandardLine);
        let hud = MazdaAddHudController::new(false);
        let bcm_settings = MazdaBcmSettingsController::new(false);
        let caps = mazda_gen1_capabilities_for(bose_eq.profile(), hud.is_present(), oem_tx_policy);
        Self {
            caps,
            audio: AudioDspRouter::new(audio_hw),
            bose_eq,
            hud,
            bcm_settings,
            tuner: FmTunerController::new(),
            backlight: DayNightBacklightController::new(backlight_sink),
            hardkeys: SmartHardKeyDecoder::new(),
            now_ms: 0,
            vip_radio_tx_enabled: false,
            oem_tx_policy,
            events: VecDeque::new(),
            vip_outbox: VecDeque::new(),
        }
    }

    fn refresh_capabilities(&mut self) {
        self.caps = mazda_gen1_capabilities_for(
            self.bose_eq.profile(),
            self.hud.is_present(),
            self.oem_tx_policy,
        );
    }

    /// Configure vehicle amplifier trim (`StandardLine` vs `BoseExternalAmp`) and refresh capabilities.
    pub fn set_amplifier_profile(&mut self, profile: AmplifierProfile) {
        self.bose_eq.set_profile(profile);
        self.refresh_capabilities();
    }

    pub fn amplifier_profile(&self) -> AmplifierProfile {
        self.bose_eq.profile()
    }

    /// Select wire byte encoding for signed `VBS_AM` `0x0189` EQ parameters (`ZeroOffset` vs `SignedTwosComplement`).
    pub fn set_vbs_am_value_encoding(&mut self, encoding: VbsAmValueEncoding) {
        self.bose_eq.set_encoding(encoding);
    }

    /// Read-only view of the `VBS_AM` amplifier / Bose EQ controller state.
    pub fn bose_eq(&self) -> &MazdaBoseEqController {
        &self.bose_eq
    }

    /// Read-only view of the Active Driving Display (ADD HUD) controller state.
    pub fn hud(&self) -> &MazdaAddHudController {
        &self.hud
    }

    /// Read-only view of the BCM / ADD HUD vehicle settings controller state.
    pub fn bcm_settings(&self) -> &MazdaBcmSettingsController {
        &self.bcm_settings
    }

    /// Configure whether this vehicle trim has a physical Active Driving Display (ADD HUD).
    pub fn set_add_hud_present(&mut self, present: bool) {
        self.hud.set_present(present);
        self.bcm_settings.set_add_hud_present(present);
        self.refresh_capabilities();
    }

    pub fn is_add_hud_present(&self) -> bool {
        self.hud.is_present()
    }

    /// Configure explicit opt-in VIP SPI TX policy for `VBS_AM` EQ, ADD HUD, and BCM settings.
    pub fn set_oem_tx_policy(&mut self, policy: OemBusTxPolicy) {
        self.oem_tx_policy = policy;
        self.refresh_capabilities();
    }

    pub fn oem_tx_policy(&self) -> OemBusTxPolicy {
        self.oem_tx_policy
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
            CarCommand::Hud(hud_cmd) => {
                let reverse = self.is_reverse_active();
                let frames = self.hud.handle_command(hud_cmd, reverse)?;
                if self.oem_tx_policy.add_hud_tx_enabled {
                    for frame in frames {
                        self.push_vip_tx(frame);
                    }
                }
            }
            CarCommand::Audio(AudioCommand::SetEqParam { param, value }) => {
                let (vip_msg, ev) = self.bose_eq.set_param(param, value)?;
                if self.oem_tx_policy.vbs_am_eq_tx_enabled {
                    self.push_vip_tx(vip_msg);
                }
                self.push_event(ev);
            }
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
            CarCommand::VehicleSetting(setting_cmd) => {
                let reverse = self.is_reverse_active();
                let (vip_msg, ev) = self.bcm_settings.handle_command(setting_cmd, reverse)?;
                if self.oem_tx_policy.bcm_settings_tx_enabled {
                    self.push_vip_tx(vip_msg);
                }
                self.push_event(ev);
            }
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

    #[test]
    fn oem_controls_enforce_default_off_tx_gates_bose_trim_and_fmvss111_reverse_interlock() {
        use greenlight_hal::{
            AudioEqParam, HudCommand, HudManeuver, VehicleSettingCommand, VehicleSettingEvent,
            VehicleSettingKey, VehicleSettingValue,
        };

        let mut hal = MazdaGen1Hal::new();

        // 1. Default safe capabilities: zero verified EQ/BCM/HUD controls until explicitly opted in.
        let default_caps = hal.capabilities();
        assert!(!default_caps.has_hud);
        assert!(!default_caps.supports_verified_hud());
        assert_eq!(default_caps.visible_audio_eq().count(), 0);
        assert_eq!(default_caps.visible_vehicle_settings().count(), 0);
        assert_eq!(
            default_caps.audio_eq_support(AudioEqParam::Centerpoint),
            CapabilitySupport::Unsupported
        );
        assert_eq!(
            default_caps.vehicle_setting_support(VehicleSettingKey::HudHeight),
            CapabilitySupport::Unsupported
        );

        // 2. Non-Bose StandardLine rejects Centerpoint/AudioPilot; accepts Bass with zero VIP TX.
        assert!(hal
            .send_command(CarCommand::Audio(AudioCommand::SetEqParam {
                param: AudioEqParam::Centerpoint,
                value: 1,
            }))
            .is_err());
        hal.send_command(CarCommand::Audio(AudioCommand::SetEqParam {
            param: AudioEqParam::Bass,
            value: 3,
        }))
        .unwrap();
        assert!(hal.pop_vip_tx().is_none(), "VBS_AM EQ TX must default OFF");
        assert_eq!(
            hal.poll_event().unwrap(),
            Some(CarEvent::Audio(AudioEvent::EqParamChanged {
                param: AudioEqParam::Bass,
                value: 3,
            }))
        );

        // 3. Opting into VBS_AM EQ on StandardLine exposes 5 verified EQ controls (still no Bose!).
        hal.set_oem_tx_policy(OemBusTxPolicy {
            vbs_am_eq_tx_enabled: true,
            add_hud_tx_enabled: false,
            bcm_settings_tx_enabled: false,
        });
        assert_eq!(hal.capabilities().visible_audio_eq().count(), 5);
        assert_eq!(
            hal.capabilities().audio_eq_support(AudioEqParam::AudioPilot),
            CapabilitySupport::Unsupported
        );

        // 4. Switching to BoseExternalAmp unlocks all 7 verified EQ controls and emits 0x0189 TX.
        hal.set_amplifier_profile(AmplifierProfile::BoseExternalAmp);
        assert_eq!(hal.capabilities().visible_audio_eq().count(), 7);
        hal.send_command(CarCommand::Audio(AudioCommand::SetEqParam {
            param: AudioEqParam::Centerpoint,
            value: 1,
        }))
        .unwrap();
        let eq_tx = hal.pop_vip_tx().expect("expected opt-in 0x0189 TX");
        assert_eq!(eq_tx.msg_id, tuner::MSG_AM_AUDIO_SETTINGS);
        assert_eq!(eq_tx.payload, vec![0xA0, 0x83, 1]);
        let _ = hal.poll_event().unwrap();

        // 5. Missing ADD HUD rejects SetNavGuidance, SetHudBrightness, and HudHeight (ClearHud is ok).
        assert!(hal
            .send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Right,
                distance_m: 100,
                road_name: Some("Main St".into()),
                speed_limit_kph: Some(50),
            }))
            .is_err());
        assert!(hal
            .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                key: VehicleSettingKey::HudHeight,
                value: VehicleSettingValue::Int(2),
            }))
            .is_err());
        hal.send_command(CarCommand::Hud(HudCommand::ClearHud)).unwrap();
        assert!(hal.pop_vip_tx().is_none());

        // 6. Enable ADD HUD hardware + provisional TX policy: HUD & BCM stay OptInExperimental
        //    (never falsely Verified!), validate inputs, and emit provisional frames only when opted in.
        hal.set_add_hud_present(true);
        hal.set_oem_tx_policy(OemBusTxPolicy {
            vbs_am_eq_tx_enabled: true,
            add_hud_tx_enabled: true,
            bcm_settings_tx_enabled: true,
        });
        let rich_caps = hal.capabilities();
        assert!(rich_caps.has_hud);
        assert_eq!(rich_caps.hud_support, CapabilitySupport::OptInExperimental);
        assert!(!rich_caps.supports_verified_hud());
        assert_eq!(rich_caps.visible_vehicle_settings().count(), 0);
        assert_eq!(rich_caps.experimental_vehicle_settings().count(), 10);

        hal.send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
            active: true,
            maneuver: HudManeuver::Left,
            distance_m: 250,
            road_name: Some("Congress Ave".into()),
            speed_limit_kph: Some(55),
        }))
        .unwrap();
        assert_eq!(
            hal.pop_vip_tx().unwrap().msg_id,
            oem_controls::PROVISIONAL_MSG_ADD_HUD_GUIDANCE
        );
        assert_eq!(
            hal.pop_vip_tx().unwrap().msg_id,
            oem_controls::PROVISIONAL_MSG_ADD_HUD_TEXT
        );

        hal.send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
            key: VehicleSettingKey::WalkAwayLock,
            value: VehicleSettingValue::Bool(true),
        }))
        .unwrap();
        assert_eq!(
            hal.pop_vip_tx().unwrap().msg_id,
            oem_controls::PROVISIONAL_MSG_BCM_SETTING_SET
        );
        assert_eq!(
            hal.poll_event().unwrap(),
            Some(CarEvent::VehicleSetting(VehicleSettingEvent::Changed {
                key: VehicleSettingKey::WalkAwayLock,
                value: VehicleSettingValue::Bool(true),
            }))
        );

        // 7. FMVSS 111 Reverse interlock inhibits HUD nav/brightness and BCM mutations with ZERO TX.
        let _ = hal.hardkeys.on_reverse_gpio(true);
        assert!(hal
            .send_command(CarCommand::Hud(HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Right,
                distance_m: 50,
                road_name: None,
                speed_limit_kph: None,
            }))
            .is_err());
        assert!(hal
            .send_command(CarCommand::Hud(HudCommand::SetHudBrightness { percent: 50 }))
            .is_err());
        assert!(hal
            .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                key: VehicleSettingKey::WalkAwayLock,
                value: VehicleSettingValue::Bool(false),
            }))
            .is_err());
        assert!(hal.pop_vip_tx().is_none());

        // ClearHud remains fail-safe during Reverse!
        hal.send_command(CarCommand::Hud(HudCommand::ClearHud)).unwrap();
        assert_eq!(
            hal.pop_vip_tx().unwrap().msg_id,
            oem_controls::PROVISIONAL_MSG_ADD_HUD_CLEAR
        );
        assert!(hal.hud().guidance().is_none());
    }
}
