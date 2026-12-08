//! Interactive Commander / SWC button routing, first-blip wake consumption, and Kodo UI actions.

use super::{
    AC_HOME_PULSE_MS, BUTTON_DEBOUNCE_MS, DaemonDirective, DaemonSubsystems,
    FAVORITES_SHORT_MAX_MS, InputWakeDisposition, kodo_stream_to_hal, kodo_vol_to_mazda,
    mazda_vol_to_kodo,
};
use crate::pairing::TimezoneChoice;
use greenlight_carplay::{
    ButtonRouterConfig, CarPlayHidAction, CarPlayUiUrl, CommanderHomeMapping, ContinuityCommand,
    Entity, FavoritesMapping, ModeEffect, NativeDestination, NightModeOverride, OemIconSet,
    ResourceKind, RouteAction,
};
use greenlight_hal::{
    AudioStream as HalAudioStream, AutoScreenOffTimeout, CarKey, TunerBand,
};
use greenlight_hal_mazda_gen1::audio::{AudioHardware, VOLUME_MAX};
use greenlight_hal_mazda_gen1::backlight::{BacklightSink, WakeOutcome, WakeTrigger};
use greenlight_kodo::state::{
    AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP, AudioSource, AudioStream as KodoAudioStream,
    CARPLAY_ROW_COMMANDER_HOME, CAT_AUDIO, CAT_CARPLAY, CAT_DISPLAY, DISPLAY_ROW_AUTO_SCREEN_OFF,
    DISPLAY_ROW_ILLUMINATION, DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIME_FORMAT,
    DISPLAY_ROW_TIMEZONE, DISPLAY_ROW_WAKE_FOR_NAV, HardKey, KodoAction, KodoEngine, KodoInput,
    Screen,
};
use greenlight_persist::AudioSource as PersistAudioSource;
use std::path::Path;

/// Parse `GREENLIGHT_HOME_MODE` env var into `ButtonRouterConfig` (matching Issue #2 & #7).
pub fn button_router_config_from_env() -> ButtonRouterConfig {
    let mut cfg = ButtonRouterConfig::default();
    match std::env::var("GREENLIGHT_HOME_MODE")
        .unwrap_or_default()
        .to_ascii_lowercase()
        .as_str()
    {
        "short" | "legacy" | "greenlight" => {
            cfg.home_mapping = CommanderHomeMapping::ShortExitsToGreenlight;
        }
        "favorites" | "fav" => {
            cfg.home_mapping = CommanderHomeMapping::StockMazda;
            cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
        }
        _ => {}
    }
    cfg
}

/// Attempt to load and CRC-32 validate brushed-silver Mazda OEM CarPlay return icons
/// (`120`/`180`/`256px` PNGs) from standard asset directories.
pub fn try_load_oem_icons() -> Option<OemIconSet> {
    let env_dir = std::env::var("GREENLIGHT_ASSETS_DIR").ok();
    let candidates = [
        env_dir.as_deref(),
        Some("/usr/share/greenlight/assets"),
        Some("/etc/greenlight/assets"),
        Some("crates/greenlight-kodo/assets"),
    ];
    for dir in candidates.into_iter().flatten() {
        let p = Path::new(dir);
        if p.is_dir() {
            match OemIconSet::load_from_dir(p) {
                Ok(set) => {
                    gl_log!(
                        "GREENLIGHT_CARPLAY_OEM_ICONS_READY: dir={} label={} sizes=[120,180,256]",
                        p.display(),
                        set.label
                    );
                    return Some(set);
                }
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_CARPLAY_OEM_ICONS_WARN: {} ({e:?})",
                        p.display()
                    );
                }
            }
        }
    }
    None
}

/// Unified Bose (external TAU amp) & non-Bose (`AudioDspRouter`) Volume HUD latch sync.
#[derive(Debug, Clone, Copy)]
struct VolumeHudSync {
    stream: KodoAudioStream,
    level: u8,
    muted: bool,
    active_stream: Option<KodoAudioStream>,
    show_overlay: bool,
}

impl VolumeHudSync {
    /// Unified Drive #10 continuous slider latch: boot-settle is silent; Music-only mute toggles
    /// always pass `show=true` (preserving open Nav/Phone lock in Kodo); otherwise an open slider
    /// stays locked to `locked` until dismissal and idle stream changes sync silently.
    fn should_show(
        locked: Option<KodoAudioStream>,
        stream: KodoAudioStream,
        in_boot_settle: bool,
        is_mute_toggle: bool,
        stream_changed: bool,
    ) -> bool {
        !in_boot_settle && (is_mute_toggle || locked.map_or(!stream_changed, |l| l == stream))
    }

    fn scale_amp_to_kodo(level: u8, max: u8) -> u8 {
        let step = if max == 0 {
            0
        } else if max == VOLUME_MAX {
            level.min(VOLUME_MAX)
        } else {
            ((u32::from(level.min(max)) * u32::from(VOLUME_MAX) + u32::from(max) / 2)
                / u32::from(max))
            .min(u32::from(VOLUME_MAX)) as u8
        };
        mazda_vol_to_kodo(step, false)
    }

    fn emit<A: AudioHardware, B: BacklightSink>(
        self,
        subsys: &mut DaemonSubsystems<A, B>,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if self.show_overlay {
            let _ = subsys.backlight.trigger_wake(WakeTrigger::AudioControl, now_ms);
        }
        if let Some(active) = self.active_stream {
            engine.handle_input(KodoInput::ActiveAudioStreamChanged(active), now_s);
        }
        engine.handle_input(
            KodoInput::AudioVolumeSync {
                stream: self.stream,
                level: self.level,
                muted: self.muted,
                show_overlay: self.show_overlay,
            },
            now_s,
        );
    }
}

impl<A: AudioHardware, B: BacklightSink> DaemonSubsystems<A, B> {
    fn sync_local_dsp_hud(
        &mut self,
        target_hal: HalAudioStream,
        locked: Option<KodoAudioStream>,
        is_mute_toggle: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let st = self.audio.state(now_ms);
        let stream = super::hal_stream_to_kodo(target_hal);
        let level = mazda_vol_to_kodo(
            self.audio.stream_volume(target_hal),
            target_hal.is_prompt_or_call(),
        );
        VolumeHudSync {
            stream,
            level,
            muted: target_hal.allows_user_mute() && st.music_muted,
            active_stream: Some(super::hal_stream_to_kodo(st.active_stream)),
            show_overlay: VolumeHudSync::should_show(locked, stream, false, is_mute_toggle, false),
        }
        .emit(self, now_ms, engine, now_s);
        self.persist_audio_volumes_debounced(now_ms);
    }

    /// Check Issue #1 wake-on-input for a touch event (`down` = Down/Move, `!down` = Up).
    /// Swallows the entire wake-up gesture (`Down` + `Move` + `Up`) so tapping a dark screen
    /// wakes it cleanly in `<30 ms` without firing an unintended tap on Kodo or CarPlay.
    pub fn on_touch_wake(&mut self, down: bool, now_ms: u64) -> InputWakeDisposition {
        if self.modes.is_reverse_active() {
            self.swallowing_wake_touch = false;
            return InputWakeDisposition::Processed;
        }
        if self.swallowing_wake_touch {
            if !down {
                self.swallowing_wake_touch = false;
            }
            return InputWakeDisposition::ConsumedForWake;
        }
        if down
            && self.on_wake_trigger(WakeTrigger::Touch, now_ms)
                == InputWakeDisposition::ConsumedForWake
        {
            self.swallowing_wake_touch = true;
            return InputWakeDisposition::ConsumedForWake;
        }
        InputWakeDisposition::Processed
    }

    /// Check Issue #1 wake-on-input for Commander rotary or Touch tap.
    /// Returns [`InputWakeDisposition::ConsumedForWake`] when the display was sleeping/fading
    /// so the first wake blip wakes the display cleanly WITHOUT triggering an accidental action.
    pub fn on_wake_trigger(
        &mut self,
        trigger: WakeTrigger,
        now_ms: u64,
    ) -> InputWakeDisposition {
        match self.backlight.trigger_wake(trigger, now_ms) {
            Ok(WakeOutcome::ConsumedForWake) => InputWakeDisposition::ConsumedForWake,
            Ok(WakeOutcome::PassThrough) => InputWakeDisposition::Processed,
            Err(e) => {
                gl_warn!("GREENLIGHT_BACKLIGHT_WAKE_WARN: {e}");
                InputWakeDisposition::Processed
            }
        }
    }

    /// Handle Mazda rotary volume knob delta (`RotaryId::Volume`) via `AudioDspRouter` (#9).
    pub fn on_volume_delta(
        &mut self,
        delta: i8,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if delta == 0 {
            return;
        }
        let locked = engine.latched_vol_stream();
        let target_hal = if let Some(locked_kodo) = locked {
            let hal = kodo_stream_to_hal(locked_kodo);
            let next = (self.audio.stream_volume(hal) as i32)
                .saturating_add(delta as i32)
                .clamp(0, VOLUME_MAX as i32) as u8;
            if let Err(e) = self.audio.set_stream_volume(hal, next, now_ms) {
                gl_warn!("GREENLIGHT_AUDIO_VOL_WARN: {e}");
            }
            hal
        } else {
            if let Err(e) = self.audio.adjust_volume(delta as i32, now_ms) {
                gl_warn!("GREENLIGHT_AUDIO_VOL_WARN: {e}");
            }
            self.audio.state(now_ms).latched_stream
        };
        if target_hal == HalAudioStream::Navigation {
            self.push_nav_gain_to_carplay();
        }
        self.sync_local_dsp_hud(target_hal, locked, false, now_ms, engine, now_s);
    }

    /// Handle physical Mute button (`CarKey::Mute`) via `AudioDspRouter` (Music-only Mute).
    pub fn on_mute_toggle(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if let Err(e) = self.audio.toggle_music_mute(now_ms) {
            gl_warn!("GREENLIGHT_AUDIO_MUTE_WARN: {e}");
        }
        self.sync_local_dsp_hud(
            HalAudioStream::Media,
            engine.latched_vol_stream(),
            true,
            now_ms,
            engine,
            now_s,
        );
    }

    /// Sync Kodo Volume HUD from external TAU/Bose amp for `Media` (test helper).
    #[cfg(test)]
    pub fn on_external_amp_volume(
        &mut self,
        level: u8,
        max: u8,
        muted: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.on_external_amp_volume_for_stream(
            HalAudioStream::Media,
            level,
            max,
            muted,
            now_ms,
            engine,
            now_s,
        );
    }

    /// Sync Kodo Volume HUD & mute state from external TAU/Bose amp feedback (`0x019b` / `0x01aa`).
    /// Applies 500 ms boot settle, stream-change silent baseline, cross-stream `0x01aa` Music mute,
    /// same-stream dedup, and unified Drive #10 continuous slider latch without touching TLV320.
    #[allow(clippy::too_many_arguments)]
    pub fn on_external_amp_volume_for_stream(
        &mut self,
        stream: HalAudioStream,
        level: u8,
        max: u8,
        muted: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let first_ms = *self.first_amp_rx_ms.get_or_insert(now_ms);
        let in_boot_settle =
            now_ms.saturating_sub(first_ms) < super::EXTERNAL_AMP_BOOT_SETTLE_MS;
        let snap = (stream, level, max, muted);
        let is_media_mute_toggle = !in_boot_settle
            && stream == HalAudioStream::Media
            && self.last_external_media_muted.is_some_and(|p| p != muted);
        if !is_media_mute_toggle && self.last_external_amp_vol == Some(snap) {
            return;
        }
        let stream_changed = self.last_external_hal_stream != Some(stream);
        if is_media_mute_toggle
            && self.last_external_hal_stream.is_some()
            && self.last_external_hal_stream != Some(HalAudioStream::Media)
        {
            self.last_external_media_muted = Some(muted);
        } else {
            self.last_external_amp_vol = Some(snap);
            self.last_external_hal_stream = Some(stream);
            if stream == HalAudioStream::Media {
                self.last_external_media_muted = Some(muted);
            }
        }

        let kodo_stream = super::hal_stream_to_kodo(stream);
        let kodo_level = VolumeHudSync::scale_amp_to_kodo(level, max);
        let show_overlay = VolumeHudSync::should_show(
            engine.latched_vol_stream(),
            kodo_stream,
            in_boot_settle,
            is_media_mute_toggle,
            stream_changed,
        );
        gl_log!(
            "VOL_HUD: source=amp stream={kodo_stream:?} amp={level}/{max} kodo={kodo_level}/40 muted={muted} show={show_overlay}"
        );
        VolumeHudSync {
            stream: kodo_stream,
            level: kodo_level,
            muted,
            active_stream: None,
            show_overlay,
        }
        .emit(self, now_ms, engine, now_s);
    }

    /// Handle a physical Mazda Commander / SWC button press/release edge (#1, #2, #9, #10).
    ///
    /// 1. First-blip wake consumption if display is sleeping/fading (Issue #1).
    /// 2. 40 ms mechanical switch debounce on press edges.
    /// 3. Routes `Home`, `Music`, `Nav`, `Favorites`, `Back`, and SWC media/voice/call keys
    ///    through `greenlight_carplay::ButtonRouter` + `ModeArbitrator`!
    /// 4. Routes `Mute` through `AudioDspRouter` (Music-only Mute).
    pub fn handle_button(
        &mut self,
        key: CarKey,
        pressed: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> InputWakeDisposition {
        // 1. Issue #1 first-blip wake: swallow press AND its matching release if display was asleep.
        //    Clear any stale wake-key marker on a fresh press edge so a previous wake release handled
        //    on the VIP fast-path never lingers (P1-6).
        if !pressed && self.swallowing_wake_key == Some(key) {
            self.swallowing_wake_key = None;
            return InputWakeDisposition::ConsumedForWake;
        }
        if pressed {
            self.swallowing_wake_key = None;
            if !self.modes.is_reverse_active()
                && self.on_wake_trigger(WakeTrigger::Commander, now_ms)
                    == InputWakeDisposition::ConsumedForWake
            {
                self.swallowing_wake_key = Some(key);
                return InputWakeDisposition::ConsumedForWake;
            }
        }

        // 2. 40 ms mechanical switch debounce on press edges
        if pressed {
            if let Some((prev_k, prev_t)) = self.last_key_press_ms
                && prev_k == key
                && now_ms.saturating_sub(prev_t) < BUTTON_DEBOUNCE_MS
            {
                return InputWakeDisposition::Processed;
            }
            self.last_key_press_ms = Some((key, now_ms));
        }

        // 3. Dedicated Music-only Mute & SWC Volume buttons via AudioDspRouter (#9)
        match key {
            CarKey::SwcMute => {
                if pressed {
                    self.on_mute_toggle(now_ms, engine, now_s);
                }
                return InputWakeDisposition::Processed;
            }
            CarKey::SwcVolumeUp => {
                if pressed {
                    self.on_volume_delta(1, now_ms, engine, now_s);
                }
                return InputWakeDisposition::Processed;
            }
            CarKey::SwcVolumeDown => {
                if pressed {
                    self.on_volume_delta(-1, now_ms, engine, now_s);
                }
                return InputWakeDisposition::Processed;
            }
            _ => {}
        }

        // 4. Favorites ★: fire on short-press release (< 1400 ms) so VIP >= 1500 ms bookmark hold
        //    never spuriously toggles CarPlay, while delegating mapping to ButtonRouter!
        if key == CarKey::Favorites {
            if pressed {
                self.fav_down_at_ms = Some(now_ms);
                return InputWakeDisposition::Processed;
            }
            let Some(down_at) = self.fav_down_at_ms.take() else {
                return InputWakeDisposition::Processed;
            };
            if now_ms.saturating_sub(down_at) > FAVORITES_SHORT_MAX_MS {
                return InputWakeDisposition::Processed;
            }
            let route = self
                .buttons
                .handle_button(CarKey::Favorites, true, now_ms, &self.modes);
            self.execute_route_action(route, now_ms, engine, now_s);
            return InputWakeDisposition::Processed;
        }

        // 5. Route Commander/SWC navigation keys through ButtonRouter + ModeArbitrator
        if matches!(
            key,
            CarKey::Home
                | CarKey::Music
                | CarKey::Nav
                | CarKey::Back
                | CarKey::SwcVoice
                | CarKey::SwcTrackNext
                | CarKey::SwcTrackPrev
                | CarKey::SwcCallAnswer
                | CarKey::SwcCallHangup
        ) {
            let route = self
                .buttons
                .handle_button(key, pressed, now_ms, &self.modes);
            self.execute_route_action(route, now_ms, engine, now_s);
            return InputWakeDisposition::Processed;
        }

        // 6. Native Kodo buttons (CommanderPush / 4-way directional arrows outside CarPlay)
        if pressed {
            match key {
                CarKey::CommanderPush => self.push_directive(DaemonDirective::ForwardToKodo(
                    HardKey::CommanderPush,
                )),
                CarKey::CommanderUp => {
                    engine.handle_input(KodoInput::KeyPress(HardKey::Up), now_s);
                }
                CarKey::CommanderDown => {
                    engine.handle_input(KodoInput::KeyPress(HardKey::Down), now_s);
                }
                CarKey::CommanderLeft => {
                    engine.handle_input(KodoInput::KeyPress(HardKey::Left), now_s);
                }
                CarKey::CommanderRight => {
                    engine.handle_input(KodoInput::KeyPress(HardKey::Right), now_s);
                }
                _ => {}
            }
        } else if key == CarKey::CommanderPush {
            self.push_directive(DaemonDirective::ForwardKeyReleaseToKodo(
                HardKey::CommanderPush,
            ));
        }
        InputWakeDisposition::Processed
    }

    pub(super) fn execute_route_action(
        &mut self,
        route: RouteAction,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match route {
            RouteAction::None | RouteAction::BlockedByReverse => {}
            RouteAction::CarPlayHid(action) => match action {
                // Single authoritative transport (P0-2): use Continuity IPC when a Continuity peer
                // is attached; otherwise use legacy UDP 127.0.0.1:49876 HID bridge without duplicating.
                CarPlayHidAction::AcHomePulse => {
                    if self.continuity_hid_peer {
                        self.push_continuity(ContinuityCommand::SendHid { action });
                    } else {
                        self.push_directive(DaemonDirective::CarPlayHidHome { pressed: true });
                        self.ac_home_release_at_ms = Some(now_ms.saturating_add(AC_HOME_PULSE_MS));
                    }
                }
                CarPlayHidAction::AcBack { pressed } => {
                    if self.continuity_hid_peer {
                        self.push_continuity(ContinuityCommand::SendHid { action });
                    } else {
                        self.push_directive(DaemonDirective::CarPlayHidBack { pressed });
                    }
                }
                _ => {
                    self.push_continuity(ContinuityCommand::SendHid { action });
                }
            },
            RouteAction::CarPlayRequestUi(url) => {
                self.push_continuity(ContinuityCommand::RequestUi {
                    url: url.as_url_str().to_string(),
                });
            }
            RouteAction::EnterCarPlay { request_ui } => {
                self.carplay_initial_focus_done = true;
                let effects = self
                    .modes
                    .take_resource(ResourceKind::Screen, Entity::Controller);
                self.apply_mode_effects(&effects, now_ms, engine, now_s);
                if engine.frame().screen != Screen::CarPlay && !self.modes.is_reverse_active() {
                    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                    self.push_directive(DaemonDirective::SendLegacyKeyframe);
                }
                if self.modes.carplay_connected() {
                    self.arm_carplay_focus_grace(now_ms);
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                    // Drive #9 hot-screen: omit empty `RequestUi("")` on plain return so iOS stays
                    // on the active app (e.g. Maps/Spotify); still send explicit deep links (`maps:` / `nowplaying:`).
                    if let Some(url) = request_ui {
                        self.push_continuity(ContinuityCommand::RequestUi {
                            url: url.as_url_str().to_string(),
                        });
                    }
                }
            }
            RouteAction::EnterNative(dest) => {
                match dest {
                    NativeDestination::Home => {
                        engine.handle_input(KodoInput::KeyPress(HardKey::Home), now_s);
                    }
                    NativeDestination::Entertainment | NativeDestination::Favorites => {
                        if engine.frame().screen == Screen::Fm {
                            // Pressing Music while already on FM toggles FM <-> USB (v1.3 micro-detail)
                            engine.handle_input(KodoInput::KeyPress(HardKey::Music), now_s);
                        } else {
                            engine.handle_input(KodoInput::GoScreen(Screen::Fm), now_s);
                        }
                    }
                    NativeDestination::Navigation => {
                        engine.handle_input(KodoInput::GoScreen(Screen::Maps), now_s);
                    }
                    NativeDestination::Settings => {
                        engine.handle_input(KodoInput::GoScreen(Screen::Settings), now_s);
                    }
                }
                // Reconcile ModeArbitrator to the exact resulting screen (handles both CarPlay->Home
                // and Kodo's Home->CarPlay press cleanly without double-driving KodoEngine!)
                let target_owner = if engine.frame().screen == Screen::CarPlay {
                    Entity::Controller
                } else {
                    Entity::Accessory
                };
                if self.modes.screen_permanent_owner() != target_owner {
                    self.carplay_initial_focus_done = true;
                    if target_owner == Entity::Controller {
                        self.arm_carplay_focus_grace(now_ms);
                    } else {
                        self.carplay_focus_grace_until_ms = None;
                    }
                    let effects = self
                        .modes
                        .take_resource(ResourceKind::Screen, target_owner);
                    for eff in effects {
                        match eff {
                            ModeEffect::SendModeChange(req) => {
                                self.push_continuity_mode_change(req);
                            }
                            ModeEffect::RequestCarPlayKeyframe => {
                                self.push_directive(DaemonDirective::SendLegacyKeyframe);
                                self.push_continuity(ContinuityCommand::RequestKeyframe);
                            }
                            _ => {}
                        }
                    }
                }
            }
            RouteAction::NativeBack => {
                engine.handle_input(KodoInput::KeyPress(HardKey::Back), now_s);
            }
        }
    }

    /// Process a semantic [`KodoAction`] emitted by `KodoEngine` after `step()`.
    pub fn on_kodo_action(
        &mut self,
        action: KodoAction,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match action {
            KodoAction::FocusCarPlay { deep_link_maps } => {
                self.carplay_initial_focus_done = true;
                // P0-4: Guard against redundant local ownership transitions / duplicate keyframe requests
                // if Controller already holds permanent Screen ownership (e.g. boot auto-launch).
                let need_take = self.modes.screen_permanent_owner() != Entity::Controller;
                if need_take {
                    let effects = self
                        .modes
                        .take_resource(ResourceKind::Screen, Entity::Controller);
                    self.apply_mode_effects(&effects, now_ms, engine, now_s);
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
                    self.persist_settings_immediate(|s| {
                        s.audio.last_source = PersistAudioSource::CarPlay;
                    });
                }
                if self.modes.carplay_connected() && (need_take || deep_link_maps) {
                    self.arm_carplay_focus_grace(now_ms);
                    self.push_directive(DaemonDirective::SendLegacyKeyframe);
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                    // Drive #9 hot-screen: AirPlay Screen TCP stays live in background, so plain
                    // return-to-CarPlay keeps iOS on its active app (zero `RequestUi("")` bounce to
                    // Dashboard); explicit Maps deep links still send `RequestUi("maps:")`.
                    if deep_link_maps {
                        self.push_continuity(ContinuityCommand::RequestUi {
                            url: CarPlayUiUrl::Maps.as_url_str().to_string(),
                        });
                    }
                }
            }
            KodoAction::ReturnFromCarPlay => {
                self.carplay_initial_focus_done = true;
                self.carplay_focus_grace_until_ms = None;
                // Update local ModeArbitrator ownership (`Accessory`) so ButtonRouter & HID gate
                // route to Greenlight without sending wire `ChangeModes(screen: Take(Accessory))`.
                if self.modes.screen_permanent_owner() != Entity::Accessory {
                    let effects = self
                        .modes
                        .take_resource(ResourceKind::Screen, Entity::Accessory);
                    self.apply_mode_effects(&effects, now_ms, engine, now_s);
                }
            }
            KodoAction::SetFmFrequencyKhz(freq_khz) => {
                let (_vip_msg, _ev) = self.tuner.tune(TunerBand::Fm, freq_khz);
                engine.clear_live_rds();
                // Trigger immediate bench RDS sim update if enabled
                if self.bench_rds_sim.is_some() {
                    self.last_sim_rds_ms = 0;
                }
                self.persist_settings_debounced(move |s| {
                    s.tuner.active_band = TunerBand::Fm;
                    s.tuner.last_freq_khz = freq_khz;
                });
            }
            KodoAction::SetAudioSource(src) => {
                if src == AudioSource::Fm {
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
                }
                let persist_src = match src {
                    AudioSource::Fm => PersistAudioSource::FmRadio,
                    AudioSource::Usb => PersistAudioSource::UsbMedia,
                };
                self.persist_settings_immediate(move |s| {
                    s.audio.last_source = persist_src;
                });
                // User starting native FM/USB takes permanent MainAudio ownership (#2)
                let effects = self
                    .modes
                    .take_resource(ResourceKind::MainAudio, Entity::Accessory);
                self.apply_mode_effects(&effects, now_ms, engine, now_s);
            }
            KodoAction::UsbSetPlaying(true) => {
                let effects = self
                    .modes
                    .take_resource(ResourceKind::MainAudio, Entity::Accessory);
                self.apply_mode_effects(&effects, now_ms, engine, now_s);
            }
            KodoAction::SetVolume {
                stream,
                level,
                muted,
            } => {
                let hal_stream = kodo_stream_to_hal(stream);
                let mazda_level = kodo_vol_to_mazda(level);
                let _ = self.audio.set_stream_volume(hal_stream, mazda_level, now_ms);
                if hal_stream == HalAudioStream::Media {
                    let _ = self.audio.set_music_mute(muted, now_ms);
                } else if hal_stream == HalAudioStream::Navigation {
                    self.push_nav_gain_to_carplay();
                } else if hal_stream == HalAudioStream::Telephony {
                    let _ = self
                        .audio
                        .set_stream_volume(HalAudioStream::Voice, mazda_level, now_ms);
                }
                self.persist_audio_volumes_debounced(now_ms);
            }
            KodoAction::SetNightTrim(trim) => {
                // Stock Mazda Connect 74.00.324A `svcjciblmsettings.so` / `lvds_service`
                // Night brightness curve (0..=10000 LVDS UART1 scale; trim 0 = Stock NP0 = 150;
                // Kodo UI -2..=+2 => 50, 90, 150, 250, 390; full clamped -5..=+5 table).
                const STOCK_NIGHT_TABLE: [u16; 11] =
                    [10, 20, 30, 50, 90, 150, 250, 390, 620, 940, 1500];
                const STOCK_NIGHT_NP0: u16 = 150;
                let night_level = STOCK_NIGHT_TABLE[(trim.clamp(-5, 5) + 5) as usize];
                let _ = self.backlight.set_night_brightness(night_level, now_ms);
                let trim_offset = (night_level as i16) - (STOCK_NIGHT_NP0 as i16);
                self.persist_settings_debounced(move |s| {
                    s.display.night_brightness = STOCK_NIGHT_NP0;
                    s.display.night_trim_offset = trim_offset;
                });
            }
            KodoAction::SettingChanged {
                cat_idx: CAT_AUDIO,
                row_idx,
                value,
            } => match row_idx {
                AUDIO_ROW_NAV_DUCKING => {
                    // P2-2: Options ["Gentle", "Balanced", "Strong", "Off"] with default idx=1 (-12 dB)
                    // matching AudioDspRouter::DEFAULT_NAV_DUCK_DB exactly!
                    let duck_db = match value {
                        0 => 8,  // Gentle (-8 dB)
                        1 => 12, // Balanced (-12 dB, AudioDspRouter default)
                        2 => 16, // Strong (-16 dB)
                        _ => 0,  // Off (0 dB)
                    };
                    if let Err(e) = self.audio.set_nav_duck_db(duck_db, now_ms) {
                        gl_warn!("GREENLIGHT_AUDIO_NAV_DUCK_WARN: {e}");
                    }
                    gl_log!("GREENLIGHT_NAV_DUCK_DB: {duck_db}");
                }
                AUDIO_ROW_STARTUP_VOL_CAP => {
                    self.startup_vol_cap = match value {
                        1 => Some(14), // Quiet
                        2 => Some(24), // Medium
                        _ => None,     // Last
                    };
                    gl_log!("GREENLIGHT_STARTUP_VOL_CAP: {:?}", self.startup_vol_cap);
                }
                _ => {}
            },
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx,
                value,
            } => match row_idx {
                DISPLAY_ROW_ILLUMINATION => {
                    let mode = match value {
                        1 => NightModeOverride::ForceNight,
                        2 => NightModeOverride::ForceDay,
                        _ => NightModeOverride::AutoCarSync,
                    };
                    self.set_night_override_pref(mode, now_ms, engine, now_s);
                }
                DISPLAY_ROW_TIME_FORMAT => {
                    let is_24h = value != 0;
                    self.persist_settings_immediate(move |s| {
                        s.display.time_format_24h = is_24h;
                    });
                }
                DISPLAY_ROW_AUTO_SCREEN_OFF => {
                    let timeout = match value {
                        1 => AutoScreenOffTimeout::Sec15,
                        2 => AutoScreenOffTimeout::Sec30,
                        3 => AutoScreenOffTimeout::Sec60,
                        4 => AutoScreenOffTimeout::Sec120,
                        _ => AutoScreenOffTimeout::Off,
                    };
                    self.set_auto_screen_off_pref(timeout, now_ms, engine);
                    gl_log!("GREENLIGHT_NIGHT_SCREEN_OFF: {timeout:?}");
                }
                DISPLAY_ROW_WAKE_FOR_NAV => {
                    let enabled = value != 0;
                    self.set_wake_for_nav_pref(enabled, now_ms, engine);
                    gl_log!("GREENLIGHT_WAKE_FOR_NAV: {enabled}");
                }
                DISPLAY_ROW_TIMEZONE => {
                    let tz_iana = TimezoneChoice::from_index(value).to_iana();
                    self.set_timezone_pref(tz_iana);
                    gl_log!("GREENLIGHT_TIMEZONE: {}", self.timezone);
                }
                DISPLAY_ROW_NIGHT_TRIM => {}
                _ => {}
            },
            KodoAction::SettingChanged {
                cat_idx: CAT_CARPLAY,
                row_idx: CARPLAY_ROW_COMMANDER_HOME,
                value,
            } => {
                let (home_map, fav_map) = match value {
                    // 1 = "Stock Mazda" (pure Stock Mazda: Favorites stays native)
                    1 => (
                        CommanderHomeMapping::StockMazda,
                        FavoritesMapping::NativeFavorites,
                    ),
                    // 2 = "Short Home" (short Home exits directly to Greenlight)
                    2 => (
                        CommanderHomeMapping::ShortExitsToGreenlight,
                        FavoritesMapping::NativeFavorites,
                    ),
                    // 0 (and fallback) = "Stock + Fav" (ButtonRouterConfig::default())
                    _ => (
                        CommanderHomeMapping::StockMazda,
                        FavoritesMapping::ToggleCarPlayGreenlight,
                    ),
                };
                self.set_commander_mapping_pref(home_map, fav_map, engine);
                gl_log!("GREENLIGHT_COMMANDER_MAPPING: {:?}", self.buttons.config());
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod external_amp_tests {
    use super::*;
    use greenlight_hal_mazda_gen1::audio::MockAudioHardware;
    use greenlight_hal_mazda_gen1::backlight::MockBacklightSink;

    #[test]
    fn external_tau_amp_volume_syncs_silently_on_boot_and_never_cosplays_phone_or_nav() {
        use greenlight_carplay::ContinuityEvent;
        use greenlight_persist::UserSettings;

        let mut subsys = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            None,
        );
        let mut engine = KodoEngine::new_live();
        subsys.init(0);
        // Exact Drive #7 boot repro: hydrate_from_settings() previously armed sticky_latch=Telephony!
        let settings = UserSettings::default();
        subsys.hydrate_from_settings(&settings, 0, &mut engine, 0.0);
        let baseline_step = subsys.audio.hardware().last_step;
        let baseline_muted = subsys.audio.hardware().last_muted;

        // 1. Initial unsolicited TAU boot status (9/63) MUST sync silently (NO boot popup, NO Phone!)
        subsys.on_external_amp_volume(9, 63, false, 2_051, &mut engine, 2.051);
        engine.step(0.05, 2.101);
        assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(9, false));
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
        assert_eq!(
            engine.frame().vol_alpha,
            0.0,
            "initial boot TAU status MUST NOT pop a volume HUD on boot"
        );
        assert_eq!(subsys.audio.hardware().last_step, baseline_step);
        assert_eq!(subsys.audio.hardware().last_muted, baseline_muted);
        assert!(subsys.pop_vip_tx().is_none());

        // Duplicate identical status repeat stays silent
        subsys.on_external_amp_volume(9, 63, false, 2_200, &mut engine, 2.2);
        engine.step(0.05, 2.25);
        assert_eq!(engine.frame().vol_alpha, 0.0);

        // 2. Real Bose volume turn (6/63) opens the ONE honest unified HUD (even during AltAudioState!)
        subsys.on_continuity_event(
            ContinuityEvent::AltAudioState { active: true },
            2_500,
            &mut engine,
            2.5,
        );
        let before_amp_step = subsys.audio.hardware().last_step;
        let before_amp_muted = subsys.audio.hardware().last_muted;
        subsys.on_external_amp_volume(6, 63, false, 2_600, &mut engine, 2.6);
        engine.step(0.05, 2.65);
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
        assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(6, false));
        assert!(!engine.frame().vol_muted);
        assert!(engine.frame().vol_alpha > 0.0);
        assert_eq!(subsys.audio.hardware().last_step, before_amp_step);
        assert_eq!(subsys.audio.hardware().last_muted, before_amp_muted);
        assert!(subsys.pop_vip_tx().is_none());

        // 3. Mute push -> muted=true reflected honestly, zero VIP TX echo
        subsys.on_external_amp_volume(1, 63, true, 3_000, &mut engine, 3.0);
        assert!(engine.frame().vol_muted);
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
        assert!(subsys.pop_vip_tx().is_none());

        // 4. Unmute + SWC Vol+ to 3/63 -> unmuted & bar restores honestly
        subsys.on_external_amp_volume(3, 63, false, 3_300, &mut engine, 3.3);
        assert!(!engine.frame().vol_muted);
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
        assert_eq!(engine.frame().vol_level, mazda_vol_to_kodo(3, false));
        assert!(subsys.pop_vip_tx().is_none());
    }

    #[test]
    fn drive7_visual_route_guidance_never_pins_bose_volume_hud_to_nav_vol_4() {
        use greenlight_carplay::{
            CarPlayManeuverType, CarPlayRouteGuidance, CarPlayRouteState, ContinuityEvent,
            DistanceUnits,
        };

        let mut subsys = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            None,
        );
        let mut engine = KodoEngine::new_live();
        subsys.init(0);

        // Exact live-car repro: active CarPlay visual turn-by-turn guidance at 16 m
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Active,
                    maneuver: CarPlayManeuverType::Right,
                    distance_to_maneuver_m: Some(16),
                    distance_units: Some(DistanceUnits::Meters),
                    road_name: Some("E Washington Ave".into()),
                    current_road_name: None,
                    destination_name: None,
                    speed_limit_kph: None,
                    eta_seconds: Some(180),
                },
            },
            1_000,
            &mut engine,
            1.0,
        );

        // Turning the Bose volume knob across steps 0..=7/63 MUST track Music volume honestly
        // (0 -> Muted/0, 1..7 -> 1..4) and NEVER get stuck at "Nav Vol 4"!
        for (i, amp_step) in (0u8..=7).enumerate() {
            let t_ms = 1_100 + (i as u64) * 100;
            subsys.on_external_amp_volume(amp_step, 63, false, t_ms, &mut engine, t_ms as f64 / 1000.0);
            engine.step(0.016, (t_ms + 16) as f64 / 1000.0);
            assert_eq!(
                engine.frame().vol_stream,
                KodoAudioStream::Music,
                "amp step {amp_step}/63 must show Music stream, not Nav"
            );
            assert_eq!(
                engine.frame().vol_level,
                mazda_vol_to_kodo(amp_step, false),
                "amp step {amp_step}/63 must map honestly without min-4 pin"
            );
            assert!(subsys.pop_vip_tx().is_none(), "never fight Bose amp over VIP");
        }
        assert_eq!(engine.frame().vol_level, 4);

        // Turning back down to 1/63 drops cleanly to Kodo level 1 (NOT stuck at 4!)
        subsys.on_external_amp_volume(1, 63, false, 2_500, &mut engine, 2.5);
        engine.step(0.016, 2.516);
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);
        assert_eq!(engine.frame().vol_level, 1);
    }
}
