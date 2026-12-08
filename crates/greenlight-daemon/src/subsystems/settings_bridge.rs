//! Persistence hydration, settings/preferences setters, tuner presets, and pairing vault hooks (#27).

use super::{DaemonSubsystems, mazda_vol_to_kodo};
use crate::pairing::TimezoneChoice;
use greenlight_carplay::{CommanderHomeMapping, FavoritesMapping, NightModeOverride};
use greenlight_hal::{
    AudioStream as HalAudioStream, AutoScreenOffTimeout, HalError, TunerBand, TunerPreset,
};
use greenlight_hal_mazda_gen1::audio::AudioHardware;
use greenlight_hal_mazda_gen1::backlight::{
    BacklightSink, LVDS_BRIGHTNESS_MAX, nearest_stock_night_step,
};
use greenlight_kodo::state::{
    AudioSource, AudioStream as KodoAudioStream, CARPLAY_ROW_COMMANDER_HOME, CAT_CARPLAY,
    CAT_DISPLAY, DISPLAY_ROW_AUTO_SCREEN_OFF, DISPLAY_ROW_ILLUMINATION, DISPLAY_ROW_NIGHT_TRIM,
    DISPLAY_ROW_TIME_FORMAT, DISPLAY_ROW_TIMEZONE, DISPLAY_ROW_WAKE_FOR_NAV, KodoEngine, KodoInput,
};
use greenlight_persist::{
    AudioSource as PersistAudioSource, AutoScreenOff, FavoritesAction, HomeButtonMode,
    IlluminationMode, PairedController, ScreenOffGate, UserSettings, sanitize_timezone,
};

impl<A: AudioHardware, B: BacklightSink> DaemonSubsystems<A, B> {
    /// Hydrate `DaemonSubsystems` and `KodoEngine` from persisted [`UserSettings`] at startup
    /// (or after late `GL_DATA` mount) without triggering spurious write-backs to disk (#27).
    pub fn hydrate_from_settings(
        &mut self,
        settings: &UserSettings,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.hydrating = true;

        // 1. Display backlight config (day/night brightness, Night Trim, ramp, gate, wake-for-nav)
        let mut bl_cfg = self.backlight.config();
        bl_cfg.day_brightness = settings.display.day_brightness;
        bl_cfg.night_brightness = settings.display.effective_night_brightness();
        bl_cfg.allow_in_daylight = settings.display.auto_screen_off_gate == ScreenOffGate::Always;
        bl_cfg.wake_for_nav = settings.display.wake_for_nav_guidance;
        bl_cfg.fade_out_ms = u64::from(settings.display.backlight_ramp_ms);
        bl_cfg.auto_screen_off = auto_screen_off_to_hal(settings.display.auto_screen_off);
        let _ = self.backlight.set_config(bl_cfg, now_ms);

        // Night Trim slider (-2..=2): maps persisted effective night brightness onto the verbatim
        // Stock 74.00.324A Night PWM curve (150 base -> -2..+2: 50, 90, 150, 250, 390), while
        // preserving clean hydration of legacy pre-Drive#10 vaults (1200 base with ±350 steps).
        let trim_step = if settings.display.night_brightness == 1200
            && settings.display.night_trim_offset != 0
            && settings.display.night_trim_offset % 350 == 0
        {
            (i32::from(settings.display.night_trim_offset) / 350).clamp(-2, 2)
        } else {
            i32::from(nearest_stock_night_step(
                settings.display.effective_night_brightness(),
            ))
            .clamp(-2, 2)
        };
        engine.set_setting_slider_silent(CAT_DISPLAY, DISPLAY_ROW_NIGHT_TRIM, trim_step);

        // Illumination override (Auto / Night / Day)
        let night_override = match settings.display.illumination_mode {
            IlluminationMode::Auto => NightModeOverride::AutoCarSync,
            IlluminationMode::Night => NightModeOverride::ForceNight,
            IlluminationMode::Day => NightModeOverride::ForceDay,
        };
        self.set_night_override_pref(night_override, now_ms, engine, now_s);

        // Auto Screen-Off & Wake for Nav
        self.set_auto_screen_off_pref(
            auto_screen_off_to_hal(settings.display.auto_screen_off),
            now_ms,
            engine,
        );
        self.set_wake_for_nav_pref(settings.display.wake_for_nav_guidance, now_ms, engine);

        // Time Format (12h/24h), Timezone
        engine.set_setting_cycle_silent(
            CAT_DISPLAY,
            DISPLAY_ROW_TIME_FORMAT,
            usize::from(settings.display.time_format_24h),
        );
        self.timezone = sanitize_timezone(&settings.display.timezone);
        engine.set_setting_cycle_silent(
            CAT_DISPLAY,
            DISPLAY_ROW_TIMEZONE,
            TimezoneChoice::from_iana(&self.timezone) as usize,
        );

        // 2. Commander Home & Favorites mapping (explicit GREENLIGHT_HOME_MODE env still wins if set)
        let env_home_override = std::env::var("GREENLIGHT_HOME_MODE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .is_some();
        if !env_home_override {
            let home_map = match settings.commander.home_button_mode {
                HomeButtonMode::StockMazda => CommanderHomeMapping::StockMazda,
                HomeButtonMode::ShortGreenlight => CommanderHomeMapping::ShortExitsToGreenlight,
            };
            let fav_map = match settings.commander.favorites_action {
                FavoritesAction::ToggleCarPlayHome => FavoritesMapping::ToggleCarPlayGreenlight,
                FavoritesAction::NativeFavorites
                | FavoritesAction::ToggleScreenOff
                | FavoritesAction::BookmarkFlightRecorder => FavoritesMapping::NativeFavorites,
            };
            let mut btn_cfg = self.buttons.config();
            btn_cfg.long_press_ms = u64::from(settings.commander.long_press_ms);
            self.buttons.set_config(btn_cfg);
            self.set_commander_mapping_pref(home_map, fav_map, engine);
        }

        // 3. FM/AM Tuner presets & last tuned frequency (v1.0 honest 4-category Settings drops Vehicle tab)
        for p in &settings.tuner.presets {
            self.tuner.save_preset(
                usize::from(p.slot),
                TunerPreset {
                    band: p.band,
                    freq_khz: p.freq_khz,
                    label: p.label.clone(),
                },
            );
        }
        let _ = self
            .tuner
            .tune(settings.tuner.active_band, settings.tuner.last_freq_khz);
        if settings.tuner.active_band == TunerBand::Fm {
            engine.set_tuned_freq_silent(settings.tuner.last_freq_khz);
        }

        // 4. Audio volumes, mute, and last native audio source (silent: no volume overlay flash at boot!)
        for (stream, vol) in [
            (HalAudioStream::Media, settings.audio.media_volume),
            (HalAudioStream::Navigation, settings.audio.nav_volume),
            (HalAudioStream::Voice, settings.audio.voice_volume),
            (HalAudioStream::Telephony, settings.audio.voice_volume),
        ] {
            let _ = self.audio.set_stream_volume(stream, vol, now_ms);
        }
        let _ = self.audio.set_music_mute(settings.audio.muted, now_ms);
        // Silent boot hydration must NEVER arm a transient Telephony/Nav sticky latch!
        self.audio.clear_sticky_latch();

        for (stream, level, muted) in [
            (
                KodoAudioStream::Nav,
                mazda_vol_to_kodo(settings.audio.nav_volume, true),
                false,
            ),
            (
                KodoAudioStream::Phone,
                mazda_vol_to_kodo(settings.audio.voice_volume, true),
                false,
            ),
            (
                KodoAudioStream::Music,
                mazda_vol_to_kodo(settings.audio.media_volume, false),
                settings.audio.muted,
            ),
        ] {
            engine.handle_input(
                KodoInput::AudioVolumeSync {
                    stream,
                    level,
                    muted,
                    show_overlay: false,
                },
                now_s,
            );
        }
        match settings.audio.last_source {
            PersistAudioSource::UsbMedia => engine.set_audio_source_silent(AudioSource::Usb),
            PersistAudioSource::FmRadio | PersistAudioSource::CarPlay => {
                engine.set_audio_source_silent(AudioSource::Fm);
            }
        }
        if self.continuity_hid_peer || self.modes.carplay_connected() {
            self.push_nav_gain_to_carplay();
        }

        self.hydrating = false;
    }

    pub(super) fn persist_audio_volumes_debounced(&self, now_ms: u64) {
        let media = self.audio.stream_volume(HalAudioStream::Media);
        let nav = self.audio.stream_volume(HalAudioStream::Navigation);
        let voice = self.audio.stream_volume(HalAudioStream::Telephony);
        let muted = self.audio.state(now_ms).music_muted;
        self.persist_settings_debounced(move |s| {
            s.audio.media_volume = media;
            s.audio.nav_volume = nav;
            s.audio.voice_volume = voice;
            s.audio.muted = muted;
        });
    }

    /// Direct manual brightness request (from CLI/UDP `glctl brightness <0..=10000>`).
    /// FMVSS 111 floor (`>= REVERSE_MIN_BRIGHTNESS`) is enforced inside `DayNightBacklightController`.
    pub fn set_manual_brightness(&mut self, level: u16, now_ms: u64) -> Result<u16, HalError> {
        self.backlight.set_manual_brightness(level, now_ms)?;
        let eff = self.backlight.state().hardware_level;
        let is_night = self.backlight.is_night_mode();
        self.persist_settings_debounced(move |s| {
            if is_night {
                s.display.night_brightness = level.min(LVDS_BRIGHTNESS_MAX);
                s.display.night_trim_offset = 0;
            } else {
                s.display.day_brightness = level.min(LVDS_BRIGHTNESS_MAX);
            }
        });
        Ok(eff)
    }

    /// Update Issue #1 auto screen-off timeout externally (CLI/UDP) and sync Kodo Settings UI.
    pub fn set_auto_screen_off_pref(
        &mut self,
        timeout: AutoScreenOffTimeout,
        now_ms: u64,
        engine: &mut KodoEngine,
    ) {
        self.backlight.set_auto_screen_off(timeout, now_ms);
        let (idx, persist_val) = match timeout {
            AutoScreenOffTimeout::Off => (0, AutoScreenOff::Off),
            AutoScreenOffTimeout::Sec15 => (1, AutoScreenOff::Sec15),
            AutoScreenOffTimeout::Sec30 => (2, AutoScreenOff::Sec30),
            AutoScreenOffTimeout::Sec60 => (3, AutoScreenOff::Sec60),
            AutoScreenOffTimeout::Sec120 => (4, AutoScreenOff::Sec120),
        };
        engine.set_setting_cycle_silent(CAT_DISPLAY, DISPLAY_ROW_AUTO_SCREEN_OFF, idx);
        self.persist_settings_immediate(move |s| {
            s.display.auto_screen_off = persist_val;
        });
    }

    /// Update Issue #1 `wake_for_nav` externally (CLI/UDP) and sync Kodo Settings UI.
    pub fn set_wake_for_nav_pref(
        &mut self,
        enabled: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
    ) {
        let mut cfg = self.backlight.config();
        cfg.wake_for_nav = enabled;
        let _ = self.backlight.set_config(cfg, now_ms);
        engine.set_setting_toggle_silent(CAT_DISPLAY, DISPLAY_ROW_WAKE_FOR_NAV, enabled);
        self.persist_settings_immediate(move |s| {
            s.display.wake_for_nav_guidance = enabled;
        });
    }

    /// Update Issue #1 manual Night override externally (CLI/UDP `night on|off|auto`) and sync Kodo + CarPlay.
    pub fn set_night_override_pref(
        &mut self,
        mode: NightModeOverride,
        now_ms: u64,
        engine: &mut KodoEngine,
        _now_s: f64,
    ) {
        let (bl_ov, row_idx, persist_mode) = match mode {
            NightModeOverride::AutoCarSync => (None, 0, IlluminationMode::Auto),
            NightModeOverride::ForceNight => (Some(true), 1, IlluminationMode::Night),
            NightModeOverride::ForceDay => (Some(false), 2, IlluminationMode::Day),
        };
        let _ = self.backlight.set_manual_night_override(bl_ov, now_ms);
        // Update Settings -> Display -> Theme silently WITHOUT clobbering KodoEngine's cached CAN
        // `day_mode`, so switching back to `Auto` immediately restores live CAN Day/Night (P2-3).
        engine.set_setting_cycle_silent(CAT_DISPLAY, DISPLAY_ROW_ILLUMINATION, row_idx);
        if let Some(cmd) = self.night_sync.set_override(mode)
            && self.modes.carplay_connected()
        {
            self.push_continuity(cmd);
        }
        self.persist_settings_immediate(move |s| {
            s.display.illumination_mode = persist_mode;
        });
    }

    /// Update Issue #2 Commander mapping externally (CLI/UDP `home-mode stock|fav|short`) and sync Kodo.
    pub fn set_commander_mapping_pref(
        &mut self,
        home_mapping: CommanderHomeMapping,
        favorites_mapping: FavoritesMapping,
        engine: &mut KodoEngine,
    ) {
        let mut cfg = self.buttons.config();
        cfg.home_mapping = home_mapping;
        cfg.favorites_mapping = favorites_mapping;
        self.buttons.set_config(cfg);
        let (idx, p_home, p_fav) = match (home_mapping, favorites_mapping) {
            (CommanderHomeMapping::ShortExitsToGreenlight, _) => (
                2,
                HomeButtonMode::ShortGreenlight,
                FavoritesAction::NativeFavorites,
            ),
            (CommanderHomeMapping::StockMazda, FavoritesMapping::NativeFavorites) => (
                1,
                HomeButtonMode::StockMazda,
                FavoritesAction::NativeFavorites,
            ),
            (CommanderHomeMapping::StockMazda, FavoritesMapping::ToggleCarPlayGreenlight) => (
                0,
                HomeButtonMode::StockMazda,
                FavoritesAction::ToggleCarPlayHome,
            ),
        };
        engine.set_setting_cycle_silent(CAT_CARPLAY, CARPLAY_ROW_COMMANDER_HOME, idx);
        self.persist_settings_immediate(move |s| {
            s.commander.home_button_mode = p_home;
            s.commander.favorites_action = p_fav;
        });
    }

    /// Update persisted timezone string (`UserSettings.display.timezone`) cleanly (#27).
    pub fn set_timezone_pref(&mut self, tz: &str) {
        let clean = sanitize_timezone(tz);
        self.timezone = clean.clone();
        self.persist_settings_immediate(move |s| {
            s.display.timezone = clean;
        });
    }

    /// Save a tuner preset slot in `FmTunerController` and persist atomically to `GL_DATA` (#27).
    pub fn save_tuner_preset(
        &mut self,
        slot: u8,
        band: TunerBand,
        freq_khz: u32,
        label: Option<String>,
    ) -> bool {
        if usize::from(slot) >= greenlight_persist::MAX_RADIO_PRESETS {
            return false;
        }
        self.tuner.save_preset(
            usize::from(slot),
            TunerPreset {
                band,
                freq_khz,
                label: label.clone(),
            },
        );
        self.persist_settings_immediate(move |s| {
            s.tuner.set_preset(slot, band, freq_khz, label);
        });
        true
    }

    /// Remove a tuner preset slot from `FmTunerController` and persisted `UserSettings` (#27).
    pub fn remove_tuner_preset(&mut self, slot: u8) -> bool {
        let removed = self.tuner.remove_preset(usize::from(slot));
        self.persist_settings_immediate(move |s| {
            s.tuner.remove_preset(slot);
        });
        removed
    }

    /// Record or update a paired CarPlay/HomeKit controller and sync runtime vaults (#27).
    pub fn record_carplay_pairing(&mut self, ctrl: PairedController) -> Result<(), String> {
        self.persist
            .as_ref()
            .map_or(Ok(()), |p| p.record_carplay_pairing(ctrl))
    }

    /// Remove a paired CarPlay controller (calling `clear_vault` when the last device is removed).
    pub fn remove_carplay_pairing(&mut self, controller_id: &str) -> bool {
        self.persist
            .as_ref()
            .is_some_and(|p| p.remove_carplay_pairing(controller_id))
    }

    /// Clear all CarPlay pairings and invoke `clear_vault(CarPlayHomeKit)` (#27).
    pub fn clear_all_carplay_pairings(&mut self) {
        if let Some(ref p) = self.persist {
            p.clear_all_carplay_pairings();
        }
    }

    /// Persist Bluetooth bond change (invoking `clear_vault(Bluez)` when `remaining_bonded == 0`).
    pub fn on_bluetooth_bond_change(&mut self, remaining_bonded: usize) {
        if let Some(ref p) = self.persist {
            p.on_bluetooth_bond_change(remaining_bonded);
        }
    }

    /// Trigger a non-blocking runtime key vault sync (`bluez.vault` & `carplay-homekit.vault`).
    pub fn sync_vaults_now(&self) {
        if let Some(ref p) = self.persist {
            p.request_vault_sync();
        }
    }
}

const fn auto_screen_off_to_hal(val: AutoScreenOff) -> AutoScreenOffTimeout {
    match val {
        AutoScreenOff::Off => AutoScreenOffTimeout::Off,
        AutoScreenOff::Sec15 => AutoScreenOffTimeout::Sec15,
        AutoScreenOff::Sec30 => AutoScreenOffTimeout::Sec30,
        AutoScreenOff::Sec60 => AutoScreenOffTimeout::Sec60,
        AutoScreenOff::Sec120 => AutoScreenOffTimeout::Sec120,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal_mazda_gen1::audio::MockAudioHardware;
    use greenlight_hal_mazda_gen1::backlight::{
        DEFAULT_NIGHT_BRIGHTNESS, MockBacklightSink, stock_night_brightness_for_step,
    };
    use greenlight_kodo::state::SettingKind;

    #[test]
    fn hydrate_maps_stock_night_curve_steps_and_legacy_1200_vaults_cleanly() {
        let mut subsys = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            greenlight_carplay::ButtonRouterConfig::default(),
            None,
        );
        let mut engine = KodoEngine::new_live();
        subsys.init(0);

        // Stock 74.00.324A Night curve (night_brightness=150, offset=level-150 for -2..=+2)
        for step in -2i8..=2 {
            let level = stock_night_brightness_for_step(step);
            let mut s = UserSettings::default();
            s.display.night_brightness = DEFAULT_NIGHT_BRIGHTNESS;
            s.display.night_trim_offset = (i32::from(level) - i32::from(DEFAULT_NIGHT_BRIGHTNESS)) as i16;
            subsys.hydrate_from_settings(&s, 0, &mut engine, 0.0);
            assert_eq!(subsys.backlight.config().night_brightness, level);
            assert!(
                matches!(
                    engine.settings_cats()[CAT_DISPLAY].rows[DISPLAY_ROW_NIGHT_TRIM].kind,
                    SettingKind::Slider { val, .. } if val == i32::from(step)
                ),
                "Stock step {step} (level={level}) should hydrate slider to {step}"
            );
        }

        // Legacy Drive #9a vault (night_brightness=1200, offset=-700) still hydrates slider to -2
        let mut legacy = UserSettings::default();
        legacy.display.night_brightness = 1200;
        legacy.display.night_trim_offset = -700;
        subsys.hydrate_from_settings(&legacy, 0, &mut engine, 0.0);
        assert!(matches!(
            engine.settings_cats()[CAT_DISPLAY].rows[DISPLAY_ROW_NIGHT_TRIM].kind,
            SettingKind::Slider { val: -2, .. }
        ));
    }
}
