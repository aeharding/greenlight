//! Greenlight OS Integrated Subsystem Coordinator (#1, #2, #9, #10).
//!
//! Wires the foundational Layer 1 & Layer 2 crates directly into `greenlight-daemon`:
//! - **Issue #1 (`DayNightBacklightController`)**: VIP `0x00e0` Day/Night illumination,
//!   2-stage 800 ms LVDS hardware (`0..=5000`) + Kodo compositor black-scrim (`0..=255`)
//!   ramp to true LED screen-off (`0`), `<30 ms` first-blip-consumed wake on Commander/Touch,
//!   `wake_for_nav` on upcoming maneuvers, and `0 ms` unconditional FMVSS 111 Reverse wake.
//! - **Issue #2 & #10 (`greenlight-carplay`)**: `ModeArbitrator` (Take vs. Borrow/Unborrow),
//!   `ButtonRouter` (Stock Mazda / Favorites Toggle / Short Home + Music/Nav owner routing),
//!   `NightModeSync`, `CallTimerTracker` -> Kodo `(400, 34)` `MM:SS` timer, TBT -> `car.hud`,
//!   brushed-silver Mazda OEM return icons (`120`/`180`/`256px`), and non-blocking
//!   `ContinuityUnixServer` (`/run/greenlight/carplay-continuity.sock`) + UDP IPC.
//! - **Issue #9 (`greenlight-hal-mazda-gen1`)**: `AudioDspRouter` (`Call > Voice > Nav > Music`
//!   polite ducking, prompt floor `4`, Music-only Mute, async non-blocking ALSA worker) and
//!   `FmTunerController` + UART5 RS-485 `jciTds` live RDS metadata feed.
//!
//! The pure-Rust [`DaemonSubsystems`] core is 100% deterministic and cross-platform tested on
//! macOS and Linux using mock backends; Linux hardware adapters live in [`linux_adapters`].

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use crate::pairing::TimezoneChoice;
use crate::persistence::PersistRuntime;
use greenlight_carplay::modes::ResourceTransfer;
use greenlight_carplay::{
    encode_nmea_bundle, BenchLocationFeed, BorrowReason, ButtonRouter, ButtonRouterConfig,
    CallTimerTracker, CarPlayHidAction, CarPlayRouteGuidance, CarPlayUiUrl, CommanderHomeMapping,
    ContinuityCommand, ContinuityEvent, Entity, FavoritesMapping, ModeArbitrator,
    ModeChangeRequest, ModeEffect, ModeStateSnapshot, ModeTransferType, NativeDestination,
    NightModeOverride, NightModeSync, NmeaSentenceMask, OemIconSet, ResourceConstraint,
    ResourceKind, RouteAction,
};
use greenlight_hal::{
    AudioStream as HalAudioStream, AutoScreenOffTimeout, BacklightState, CarCommand, CarKey,
    DisplayCommand, HalError, HudCommand, TunerBand, TunerPreset, VehicleEvent,
};
use greenlight_hal_mazda_gen1::audio::{AudioDspRouter, AudioHardware, VOLUME_MAX};
use greenlight_hal_mazda_gen1::backlight::{
    BacklightSink, DayNightBacklightController, WakeOutcome, WakeTrigger,
};
use greenlight_hal_mazda_gen1::tuner::{BenchRdsSimulator, FmTunerController};
use greenlight_hal_mazda_gen1::vip::{VipMessage, MSG_MIC_PWR_EN};
use greenlight_kodo::state::{
    AudioSource, AudioStream as KodoAudioStream, HardKey, KodoAction, KodoEngine, KodoInput,
    Screen, StackStr, AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP, CARPLAY_ROW_COMMANDER_HOME,
    CAT_AUDIO, CAT_CARPLAY, CAT_DISPLAY, CAT_SYSTEM, DISPLAY_ROW_AUTO_SCREEN_OFF,
    DISPLAY_ROW_ILLUMINATION, DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIMEZONE,
    DISPLAY_ROW_TIME_FORMAT, DISPLAY_ROW_WAKE_FOR_NAV, SYSTEM_ROW_REVERSE_GUIDES,
};
use greenlight_persist::{
    AudioSource as PersistAudioSource, AutoScreenOff, DEFAULT_TIMEZONE, FavoritesAction,
    HomeButtonMode, IlluminationMode, PairedController, ScreenOffGate, UserSettings,
    sanitize_timezone,
};
use std::collections::VecDeque;
use std::path::Path;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

/// Mechanical switch debounce window for Commander/SWC presses (40 ms).
pub const BUTTON_DEBOUNCE_MS: u64 = 40;
/// Non-blocking CarPlay HID `AC Home` pulse width (100 ms, Issue #23: wide enough so 40-50 ms
/// wireless Wi-Fi RTT never squashes short physical Commander Home pulses on iOS backboardd).
pub const AC_HOME_PULSE_MS: u64 = 100;
/// Grace window (ms) after locally focusing CarPlay (`Untake` + `RequestUi`) during which stale
/// in-flight `ModesChanged(screen=Accessory)` echoes are ignored until iOS confirms `Controller`.
/// Prevents 30 Hz Take/Untake oscillation & post-Reverse focus deadlocks while keeping Mazda OEM
/// Return Icon instant (grace clears immediately once `ModesChanged(Controller)` arrives).
pub const CARPLAY_FOCUS_GRACE_MS: u64 = 1_500;
/// Maximum Favorites press duration treated as short toggle (long >= 1500 ms is FlightRecorder bookmark).
pub const FAVORITES_SHORT_MAX_MS: u64 = 1_400;
/// Upcoming maneuver distance threshold (m) for Issue #1 `wake_for_nav`.
pub const DEFAULT_NAV_WAKE_THRESHOLD_M: u32 = 500;
/// Grace window (ms) before a legacy H.264/DMABUF video stream drop triggers CarPlay disconnect.
/// Prevents ~100 ms CODA960 VPU SPS-reconfiguration blips (Issue #22) from bouncing CarPlay -> Home.
pub const VIDEO_DISCONNECT_GRACE_MS: u64 = 750;
/// Bounded capacity for outbound Continuity IPC / HAL / VIP queues (prevents unbounded growth).
const MAX_OUTBOX_LEN: usize = 64;

/// Map Mazda OEM `0..=63` volume step onto Kodo's `0..=40` UI volume bar scale.
pub const fn mazda_vol_to_kodo(step: u8, is_prompt_or_call: bool) -> u8 {
    let clamped = if step > VOLUME_MAX { VOLUME_MAX } else { step };
    let scaled = ((clamped as u32 * 40 + (VOLUME_MAX as u32 / 2)) / VOLUME_MAX as u32) as u8;
    if is_prompt_or_call && scaled < 4 {
        4
    } else if scaled > 40 {
        40
    } else {
        scaled
    }
}

/// Map Kodo's `0..=40` UI touch-drag volume bar onto Mazda OEM `0..=63` step scale.
pub const fn kodo_vol_to_mazda(level: u8) -> u8 {
    let clamped = if level > 40 { 40 } else { level };
    let scaled = ((clamped as u32 * VOLUME_MAX as u32 + 20) / 40) as u8;
    if scaled > VOLUME_MAX {
        VOLUME_MAX
    } else {
        scaled
    }
}

/// Map `greenlight_hal::AudioStream` onto Kodo's 3-stream visual indicator (`Music`/`Nav`/`Phone`).
pub const fn hal_stream_to_kodo(stream: HalAudioStream) -> KodoAudioStream {
    match stream {
        HalAudioStream::Media => KodoAudioStream::Music,
        HalAudioStream::Navigation | HalAudioStream::Chime => KodoAudioStream::Nav,
        HalAudioStream::Voice | HalAudioStream::Telephony => KodoAudioStream::Phone,
    }
}

/// Map Kodo's 3-stream indicator onto `greenlight_hal::AudioStream`.
pub const fn kodo_stream_to_hal(stream: KodoAudioStream) -> HalAudioStream {
    match stream {
        KodoAudioStream::Music => HalAudioStream::Media,
        KodoAudioStream::Nav => HalAudioStream::Navigation,
        KodoAudioStream::Phone => HalAudioStream::Telephony,
    }
}

/// Side-effect directive emitted from [`DaemonSubsystems`] back to `supervisor.rs` for
/// thread-local CarPlay HID mutex synchronization, USB audio playback, or Kodo screen focus.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DaemonDirective {
    /// Pulse or release CarPlay HID `AC Home` (`home` bit inside `CarPlayHidState` mutex).
    CarPlayHidHome { pressed: bool },
    /// Hold or release CarPlay HID `AC Back` (`back` bit inside `CarPlayHidState` mutex).
    CarPlayHidBack { pressed: bool },
    /// Forward a legacy `"M keyframe"` IDR trigger over UDP `127.0.0.1:49876`.
    SendLegacyKeyframe,
    /// Stop native USB audio playback (e.g. CarPlay permanently took `mainAudio` or focused).
    StopNativeUsbAudio,
    /// Pause native USB audio playback transiently (e.g. Siri / Phone Call borrowed `mainAudio`).
    PauseNativeUsbAudio,
    /// Resume native USB audio playback after transient borrow ends.
    ResumeNativeUsbAudio,
    /// Forward a raw key event to `KodoEngine` (e.g. `CommanderPush`, `Back`, `Music`, `Nav`).
    ForwardToKodo(HardKey),
    /// Notify `PairingController` of real CarPlay session connectivity & iPhone device name (#28).
    CarPlaySessionUpdated {
        connected: bool,
        device_name: Option<String>,
    },
}

/// Outcome of handling a physical button through [`DaemonSubsystems::handle_button`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputWakeDisposition {
    /// Input was swallowed solely to wake the sleeping/fading display (Issue #1).
    ConsumedForWake,
    /// Input was processed normally while awake (or unconditional FMVSS 111 Reverse).
    Processed,
}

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
                    println!(
                        "GREENLIGHT_CARPLAY_OEM_ICONS_READY: dir={} label={} sizes=[120,180,256]",
                        p.display(),
                        set.label
                    );
                    return Some(set);
                }
                Err(e) => {
                    eprintln!(
                        "GREENLIGHT_CARPLAY_OEM_ICONS_WARN: {} ({e:?})",
                        p.display()
                    );
                }
            }
        }
    }
    None
}

/// Unified pure-Rust daemon coordinator combining Issues #1, #2, #9, and #10.
pub struct DaemonSubsystems<A: AudioHardware, B: BacklightSink> {
    pub backlight: DayNightBacklightController<B>,
    pub audio: AudioDspRouter<A>,
    pub tuner: FmTunerController,
    pub modes: ModeArbitrator,
    pub buttons: ButtonRouter,
    pub night_sync: NightModeSync,
    pub call_timer: CallTimerTracker,
    pub oem_icons: Option<OemIconSet>,

    persist: Option<Arc<PersistRuntime>>,
    hydrating: bool,
    timezone: String,

    nav_wake_threshold_m: u32,
    ac_home_release_at_ms: Option<u64>,
    last_key_press_ms: Option<(CarKey, u64)>,
    fav_down_at_ms: Option<u64>,
    swallowing_wake_touch: bool,
    swallowing_wake_key: Option<CarKey>,
    last_call_active: bool,
    last_call_secs_pushed: Option<u32>,
    last_nav_focus: bool,
    last_speech_focus: bool,
    last_mic_powered: bool,
    last_kodo_scrim_u8: u8,
    continuity_hid_peer: bool,
    continuity_session_active: bool,
    prev_video_live: bool,
    video_drop_since_ms: Option<u64>,
    remote_screen_borrow_owner: Option<Entity>,
    remote_audio_borrow_owner: Option<Entity>,
    last_remote_screen_owner: Option<Entity>,
    carplay_focus_grace_until_ms: Option<u64>,
    bench_rds_sim: Option<BenchRdsSimulator>,
    last_sim_rds_ms: u64,
    location_active: bool,
    location_mask: NmeaSentenceMask,
    bench_gps_feed: Option<BenchLocationFeed>,
    startup_vol_cap: Option<u8>,

    continuity_outbox: VecDeque<ContinuityCommand>,
    hal_outbox: VecDeque<CarCommand>,
    vip_tx_outbox: VecDeque<VipMessage>,
    directives: VecDeque<DaemonDirective>,
}

impl<A: AudioHardware, B: BacklightSink> DaemonSubsystems<A, B> {
    pub fn new(
        audio_hw: A,
        backlight_sink: B,
        button_cfg: ButtonRouterConfig,
        oem_icons: Option<OemIconSet>,
    ) -> Self {
        let sim_rds = std::env::var("GREENLIGHT_SIM_RDS")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        let now_utc_ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(1_764_966_000_000);
        // Issue #11 / #26: Bench mock GNSS (Madison, WI) is strictly opt-in via
        // `GREENLIGHT_BENCH_GPS=1` and NEVER active by default in production / in-car boots.
        let bench_gps_feed = BenchLocationFeed::madison_bench_if_enabled(now_utc_ms);
        Self {
            backlight: DayNightBacklightController::new(backlight_sink),
            audio: AudioDspRouter::new(audio_hw),
            tuner: FmTunerController::with_bench_presets(),
            modes: ModeArbitrator::new(),
            buttons: ButtonRouter::new(button_cfg),
            // Align NightModeSync initial state with DayNightBacklightController::new() (day=false night)
            // until VIP 0x00e0 CAN illumination arrives (P2-3).
            night_sync: NightModeSync::new(false),
            call_timer: CallTimerTracker::new(),
            oem_icons,
            persist: None,
            hydrating: false,
            timezone: DEFAULT_TIMEZONE.to_string(),
            nav_wake_threshold_m: DEFAULT_NAV_WAKE_THRESHOLD_M,
            ac_home_release_at_ms: None,
            last_key_press_ms: None,
            fav_down_at_ms: None,
            swallowing_wake_touch: false,
            swallowing_wake_key: None,
            last_call_active: false,
            last_call_secs_pushed: None,
            last_nav_focus: false,
            last_speech_focus: false,
            last_mic_powered: false,
            last_kodo_scrim_u8: 0,
            continuity_hid_peer: false,
            continuity_session_active: false,
            prev_video_live: false,
            video_drop_since_ms: None,
            remote_screen_borrow_owner: None,
            remote_audio_borrow_owner: None,
            last_remote_screen_owner: None,
            carplay_focus_grace_until_ms: None,
            bench_rds_sim: if sim_rds {
                Some(BenchRdsSimulator::new())
            } else {
                None
            },
            last_sim_rds_ms: 0,
            location_active: false,
            location_mask: NmeaSentenceMask::iap2_standard(),
            bench_gps_feed,
            startup_vol_cap: None, // Wired for future Issue #27 schema extension
            continuity_outbox: VecDeque::with_capacity(16),
            hal_outbox: VecDeque::with_capacity(16),
            vip_tx_outbox: VecDeque::with_capacity(8),
            directives: VecDeque::with_capacity(16),
        }
    }

    /// Explicit deterministic bench GNSS opt-in helper for unit tests and bench harnesses.
    /// Production in-car boots MUST NEVER enable `BenchLocationFeed` unless `GREENLIGHT_BENCH_GPS=1`.
    #[cfg(test)]
    pub fn set_bench_gps_opt_in(&mut self, enabled: bool, start_utc_ms: u64) {
        self.bench_gps_feed = enabled.then(|| BenchLocationFeed::madison_bench(start_utc_ms));
    }

    /// Returns `true` if indoor bench mock GNSS is currently enabled.
    #[cfg(test)]
    pub fn bench_gps_enabled(&self) -> bool {
        self.bench_gps_feed.is_some()
    }

    /// Attach a background [`PersistRuntime`] (Issue #27) so settings, tuner presets, debounced
    /// volumes, CarPlay/Bluetooth pairings, and ACC-OFF quiesce are persisted atomically on `GL_DATA`.
    pub fn with_persistence(mut self, persist: Arc<PersistRuntime>) -> Self {
        self.persist = Some(persist);
        self
    }

    pub fn timezone(&self) -> &str {
        &self.timezone
    }

    pub fn timezone_choice(&self) -> TimezoneChoice {
        TimezoneChoice::from_iana(&self.timezone)
    }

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

        // Night Trim slider (-2..=2, each step = 350 LVDS units)
        let trim_step = (i32::from(settings.display.night_trim_offset) / 350).clamp(-2, 2);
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

        // Reverse Guides, Time Format (12h/24h), Timezone
        engine.set_setting_toggle_silent(
            CAT_SYSTEM,
            SYSTEM_ROW_REVERSE_GUIDES,
            settings.display.reverse_guides,
        );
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

        // 5. Audio volumes, mute, and last native audio source (silent: no volume overlay flash at boot!)
        let _ = self
            .audio
            .set_stream_volume(HalAudioStream::Media, settings.audio.media_volume, now_ms);
        let _ = self.audio.set_stream_volume(
            HalAudioStream::Navigation,
            settings.audio.nav_volume,
            now_ms,
        );
        let _ = self
            .audio
            .set_stream_volume(HalAudioStream::Voice, settings.audio.voice_volume, now_ms);
        let _ = self.audio.set_stream_volume(
            HalAudioStream::Telephony,
            settings.audio.voice_volume,
            now_ms,
        );
        let _ = self.audio.set_music_mute(settings.audio.muted, now_ms);

        engine.handle_input(
            KodoInput::AudioVolumeSync {
                stream: KodoAudioStream::Nav,
                level: mazda_vol_to_kodo(settings.audio.nav_volume, true),
                muted: false,
                show_overlay: false,
            },
            now_s,
        );
        engine.handle_input(
            KodoInput::AudioVolumeSync {
                stream: KodoAudioStream::Phone,
                level: mazda_vol_to_kodo(settings.audio.voice_volume, true),
                muted: false,
                show_overlay: false,
            },
            now_s,
        );
        engine.handle_input(
            KodoInput::AudioVolumeSync {
                stream: KodoAudioStream::Music,
                level: mazda_vol_to_kodo(settings.audio.media_volume, false),
                muted: settings.audio.muted,
                show_overlay: false,
            },
            now_s,
        );
        match settings.audio.last_source {
            PersistAudioSource::UsbMedia => engine.set_audio_source_silent(AudioSource::Usb),
            PersistAudioSource::FmRadio | PersistAudioSource::CarPlay => {
                engine.set_audio_source_silent(AudioSource::Fm);
            }
        }

        self.hydrating = false;
    }

    fn persist_audio_volumes_debounced(&self, now_ms: u64) {
        if self.hydrating {
            return;
        }
        let Some(ref p) = self.persist else {
            return;
        };
        let media = self.audio.stream_volume(HalAudioStream::Media);
        let nav = self.audio.stream_volume(HalAudioStream::Navigation);
        let voice = self.audio.stream_volume(HalAudioStream::Telephony);
        let muted = self.audio.state(now_ms).music_muted;
        p.mutate_settings_debounced(move |s| {
            s.audio.media_volume = media;
            s.audio.nav_volume = nav;
            s.audio.voice_volume = voice;
            s.audio.muted = muted;
        });
    }

    /// Initialize codec routing once at startup.
    /// Note: `DayNightBacklightController` and `NightModeSync` start aligned in Day (`night=false`),
    /// while `KodoEngine::new_live()` renders Obsidian Night on unconnected bench harnesses until
    /// the first live VIP `0x00e0` CAN illumination frame aligns all three (P2-3).
    pub fn init(&mut self, now_ms: u64) {
        if let Err(e) = self.audio.init(now_ms) {
            eprintln!("GREENLIGHT_AUDIO_INIT_WARN: {e}");
        }
    }

    pub fn is_display_sleeping_or_fading(&self) -> bool {
        self.backlight.is_sleeping_or_fading()
    }

    pub fn backlight_state(&self) -> BacklightState {
        self.backlight.state()
    }

    #[allow(dead_code)] // Exposed for unit tests & future Issue #27 schema extension
    pub fn startup_vol_cap(&self) -> Option<u8> {
        self.startup_vol_cap
    }

    fn arm_carplay_focus_grace(&mut self, now_ms: u64) {
        self.carplay_focus_grace_until_ms = Some(now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS));
    }

    pub fn pop_continuity_cmd(&mut self) -> Option<ContinuityCommand> {
        self.continuity_outbox.pop_front()
    }

    pub fn pop_hal_cmd(&mut self) -> Option<CarCommand> {
        self.hal_outbox.pop_front()
    }

    pub fn pop_vip_tx(&mut self) -> Option<VipMessage> {
        self.vip_tx_outbox.pop_front()
    }

    pub fn pop_directive(&mut self) -> Option<DaemonDirective> {
        self.directives.pop_front()
    }

    fn push_continuity(&mut self, cmd: ContinuityCommand) {
        if self.continuity_outbox.len() >= MAX_OUTBOX_LEN {
            let _ = self.continuity_outbox.pop_front();
        }
        self.continuity_outbox.push_back(cmd);
    }

    fn push_hal(&mut self, cmd: CarCommand) {
        if self.hal_outbox.len() >= MAX_OUTBOX_LEN {
            let _ = self.hal_outbox.pop_front();
        }
        self.hal_outbox.push_back(cmd);
    }

    fn push_vip_tx(&mut self, msg: VipMessage) {
        if self.vip_tx_outbox.len() >= MAX_OUTBOX_LEN {
            let _ = self.vip_tx_outbox.pop_front();
        }
        self.vip_tx_outbox.push_back(msg);
    }

    fn push_directive(&mut self, dir: DaemonDirective) {
        if self.directives.len() >= MAX_OUTBOX_LEN {
            let _ = self.directives.pop_front();
        }
        self.directives.push_back(dir);
    }

    // ── 1. Vehicle / Hardware Events (#1, #9, #10) ───────────────────────────

    /// Handle VIP `MSG_CAN_DAY_MODE (0x00e0)` / `VehicleEvent::IlluminationChanged`.
    pub fn on_illumination_changed(
        &mut self,
        night_mode: bool,
        dimmer_level: u8,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if let Err(e) = self.backlight.on_illumination_changed(night_mode, now_ms) {
            eprintln!("GREENLIGHT_BACKLIGHT_ILLUM_WARN: {e}");
        }
        let ev = VehicleEvent::IlluminationChanged {
            night_mode,
            dimmer_level,
        };
        if let Some(cmd) = self.night_sync.on_vehicle_event(&ev)
            && self.modes.carplay_connected()
        {
            self.push_continuity(cmd);
        }
        engine.handle_input(
            KodoInput::IlluminationChanged {
                day_mode: !night_mode,
            },
            now_s,
        );
    }

    /// Handle FMVSS 111 hardware Reverse gear state change (`0 ms` unconditional wake + borrow).
    ///
    /// Dispatches `KodoInput::ReverseChanged` BEFORE `apply_mode_effects()` (P0-4):
    /// - On entry (`engaged == true`), Kodo immediately enters `Screen::Reverse` and latches its
    ///   FMVSS 111 lockout.
    /// - On exit (`engaged == false`), Kodo lifts its hardware Reverse lockout first so any
    ///   `ModeEffect::FocusCarPlayScreen` / `ShowNativeScreen` from ownership changes that occurred
    ///   while in Reverse (e.g., an incoming phone call) is honored rather than silently dropped!
    pub fn on_reverse_changed(
        &mut self,
        engaged: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if let Err(e) = self.backlight.set_reverse_engaged(engaged, now_ms) {
            eprintln!("GREENLIGHT_BACKLIGHT_REV_WARN: {e}");
        }
        if engaged {
            self.fav_down_at_ms = None;
            self.swallowing_wake_touch = false;
            self.swallowing_wake_key = None;
            // Clear scrim immediately in 0 ms
            self.last_kodo_scrim_u8 = 0;
            engine.handle_input(KodoInput::SetNightScrim(0.0), now_s);
        }
        engine.handle_input(KodoInput::ReverseChanged { engaged }, now_s);
        let effects = self.modes.set_reverse_engaged(engaged);
        self.apply_mode_effects(&effects, now_ms, engine, now_s);
        if !engaged
            && self.modes.carplay_connected()
            && self.modes.screen_owner() == Entity::Controller
        {
            // Protect returning from Reverse straight into CarPlay from stale Accessory echoes
            self.arm_carplay_focus_grace(now_ms);
        }
    }

    /// Update observed H.264/SHM CarPlay video stream liveness without falsely tearing down an
    /// active Continuity IPC session when video pauses while backgrounded or in Reverse (P0-5),
    /// and debounce legacy `video_live` `true -> false` drops by [`VIDEO_DISCONNECT_GRACE_MS`]
    /// (750 ms) so ~100 ms CODA960 VPU SPS reconfigurations never bounce CarPlay -> Home (Issue #22).
    /// Returns `true` ONLY when a rising `video_live` edge actually auto-focused `Screen::CarPlay`
    /// on a fresh connection (never fires when the user intentionally navigated to Home/Settings).
    pub fn on_video_stream_live(
        &mut self,
        video_live: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> bool {
        if video_live {
            self.video_drop_since_ms = None;
        }
        if video_live == self.prev_video_live {
            return false;
        }
        self.prev_video_live = video_live;
        let was_connected = self.modes.carplay_connected();
        if !self.continuity_session_active {
            if video_live {
                self.on_carplay_connected(true, now_ms, engine, now_s);
            } else if was_connected {
                self.video_drop_since_ms = Some(now_ms);
            }
        }
        video_live && !was_connected && engine.frame().screen == Screen::CarPlay
    }

    /// Handle CarPlay connectivity change (from either `video_ipc`/`projection_shm` or Continuity IPC).
    pub fn on_carplay_connected(
        &mut self,
        connected: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.on_carplay_connected_with_name(connected, None, now_ms, engine, now_s);
    }

    fn on_carplay_connected_with_name(
        &mut self,
        connected: bool,
        device_name: Option<String>,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if connected == self.modes.carplay_connected() {
            // If legacy video connected first and Continuity SessionState later arrives with the
            // real iPhone name, still forward the name update to PairingController (P1-3).
            if connected && device_name.is_some() {
                self.push_directive(DaemonDirective::CarPlaySessionUpdated {
                    connected: true,
                    device_name,
                });
            }
            return;
        }
        // P1-3: Always emit deduplicated CarPlaySessionUpdated on connectivity transitions
        // (including legacy video-only connects!) so BT discoverability shuts off immediately (#11).
        self.push_directive(DaemonDirective::CarPlaySessionUpdated {
            connected,
            device_name,
        });
        if connected {
            let effects = self.modes.on_carplay_connected();
            self.apply_mode_effects(&effects, now_ms, engine, now_s);
            let night_cmd = self.night_sync.on_carplay_connected();
            self.push_continuity(night_cmd);
            if let Some(ref icons) = self.oem_icons {
                self.push_continuity(icons.to_set_oem_icons_command());
            }
            engine.handle_input(KodoInput::CarPlayConnected(true), now_s);
            // If Kodo auto-focused CarPlay on boot, mirror permanent screen ownership into ModeArbitrator
            if engine.frame().screen == Screen::CarPlay {
                self.arm_carplay_focus_grace(now_ms);
                let eff = self
                    .modes
                    .take_resource(ResourceKind::Screen, Entity::Controller);
                self.apply_mode_effects(&eff, now_ms, engine, now_s);
            }
        } else {
            self.remote_screen_borrow_owner = None;
            self.remote_audio_borrow_owner = None;
            self.last_remote_screen_owner = None;
            self.carplay_focus_grace_until_ms = None;
            self.video_drop_since_ms = None;
            self.swallowing_wake_key = None;
            let effects = self.modes.on_carplay_disconnected();
            self.night_sync.on_carplay_disconnected();
            self.call_timer.clear();
            if self.last_nav_focus {
                self.last_nav_focus = false;
                let _ = self.backlight.set_nav_maneuver_active(false, now_ms);
                let _ = self.audio.release_focus(HalAudioStream::Navigation, now_ms);
                self.sync_audio_to_kodo(now_ms, false, engine, now_s);
            }
            // Releases Telephony/Voice focus, turns OFF hardware mic bias + VIP MSG_MIC_PWR_EN(false),
            // and clears the Kodo (400, 34) call timer cleanly (P0-3).
            self.sync_call_and_speech_effects(now_ms, engine, now_s);
            self.apply_mode_effects(&effects, now_ms, engine, now_s);
            engine.handle_input(KodoInput::CarPlayConnected(false), now_s);
        }
    }

    /// Notify `ModeArbitrator` when the local UI enters/exits CarPlay via touch/glctl/Kodo.
    pub fn sync_local_screen_owner(
        &mut self,
        screen: Screen,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if !self.modes.carplay_connected() || self.modes.is_reverse_active() {
            return;
        }
        let target = if screen == Screen::CarPlay {
            Entity::Controller
        } else {
            Entity::Accessory
        };
        if self.modes.screen_permanent_owner() != target {
            if target == Entity::Controller {
                self.arm_carplay_focus_grace(now_ms);
            } else {
                self.carplay_focus_grace_until_ms = None;
            }
            let effects = self.modes.take_resource(ResourceKind::Screen, target);
            // Only forward SendModeChange — local screen is already on `screen`
            for eff in effects {
                if let ModeEffect::SendModeChange(req) = eff {
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
            }
            if target == Entity::Controller {
                // On real iOS CarPlay, Untake alone does not reclaim MainScreen — pair with RequestUi!
                self.push_continuity(ContinuityCommand::RequestUi { url: String::new() });
                self.push_continuity(ContinuityCommand::RequestKeyframe);
            }
            let _ = (engine, now_s);
        }
    }

    // ── 2. Wake & Interactive Input Routing (#1, #2, #9) ─────────────────────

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

    /// Advertise current Night Mode and validated Mazda OEM icons immediately when a new
    /// `greenlight-carplay-rx` client connects on `/run/greenlight/carplay-continuity.sock`.
    pub fn on_continuity_client_accepted(&mut self) {
        self.continuity_hid_peer = true;
        self.push_continuity(ContinuityCommand::SetNightMode {
            enabled: self.night_sync.effective_night_mode(),
        });
        if let Some(ref icons) = self.oem_icons {
            self.push_continuity(icons.to_set_oem_icons_command());
        }
    }

    /// Handle Unix Continuity client EOF / disconnect (P0-2, P0-5): fall back to legacy HID
    /// transport and tear down the session if no active video stream remains.
    pub fn on_continuity_client_disconnected(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.continuity_hid_peer = false;
        self.last_remote_screen_owner = None;
        self.carplay_focus_grace_until_ms = None;
        if self.continuity_session_active {
            self.continuity_session_active = false;
            if !self.prev_video_live {
                self.on_carplay_connected(false, now_ms, engine, now_s);
            }
        }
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
                eprintln!("GREENLIGHT_BACKLIGHT_WAKE_WARN: {e}");
                InputWakeDisposition::Processed
            }
        }
    }

    /// Handle Mazda rotary volume knob delta (`RotaryId::Volume`) via `AudioDspRouter` (#9).
    /// Enforces `Call > Voice > Nav > Music` opportunistic latch, minimum prompt floor `4`,
    /// and Music-only unmute on volume up, syncing live state to Kodo's volume overlay.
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
        let _ = self.backlight.trigger_wake(WakeTrigger::AudioControl, now_ms);
        if let Err(e) = self.audio.adjust_volume(delta as i32, now_ms) {
            eprintln!("GREENLIGHT_AUDIO_VOL_WARN: {e}");
        }
        self.sync_audio_to_kodo(now_ms, true, engine, now_s);
        self.persist_audio_volumes_debounced(now_ms);
    }

    /// Handle physical Mute button (`CarKey::Mute`) via `AudioDspRouter` (Music-only Mute!).
    pub fn on_mute_toggle(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let _ = self.backlight.trigger_wake(WakeTrigger::AudioControl, now_ms);
        if let Err(e) = self.audio.toggle_music_mute(now_ms) {
            eprintln!("GREENLIGHT_AUDIO_MUTE_WARN: {e}");
        }
        self.sync_audio_to_kodo(now_ms, true, engine, now_s);
        self.persist_audio_volumes_debounced(now_ms);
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
        }
        InputWakeDisposition::Processed
    }

    fn execute_route_action(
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
                    self.push_continuity(ContinuityCommand::RequestUi {
                        url: request_ui
                            .map(|u| u.as_url_str().to_string())
                            .unwrap_or_default(),
                    });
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
                                self.push_continuity(ContinuityCommand::ChangeModes {
                                    request: req,
                                });
                            }
                            ModeEffect::RequestCarPlayKeyframe => {
                                self.push_directive(DaemonDirective::SendLegacyKeyframe);
                                self.push_continuity(ContinuityCommand::RequestKeyframe);
                            }
                            _ => {}
                        }
                    }
                    if target_owner == Entity::Controller && self.modes.carplay_connected() {
                        self.push_continuity(ContinuityCommand::RequestUi { url: String::new() });
                    }
                }
            }
            RouteAction::NativeBack => {
                engine.handle_input(KodoInput::KeyPress(HardKey::Back), now_s);
            }
        }
    }

    // ── 3. Kodo UI Actions -> HAL / Backlight / Audio / Tuner / CarPlay ──────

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
                // P0-4: Guard against redundant permanent ownership takeover / duplicate RequestUi
                // if Controller already holds permanent Screen ownership (e.g. boot auto-launch).
                let need_take = self.modes.screen_permanent_owner() != Entity::Controller;
                if need_take {
                    let effects = self
                        .modes
                        .take_resource(ResourceKind::Screen, Entity::Controller);
                    self.apply_mode_effects(&effects, now_ms, engine, now_s);
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
                    if !self.hydrating
                        && let Some(ref p) = self.persist
                    {
                        p.mutate_settings_immediate(|s| {
                            s.audio.last_source = PersistAudioSource::CarPlay;
                        });
                    }
                }
                if self.modes.carplay_connected() && (need_take || deep_link_maps) {
                    self.arm_carplay_focus_grace(now_ms);
                    self.push_directive(DaemonDirective::SendLegacyKeyframe);
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                    // On real iOS CarPlay, MainScreen:Untake alone does not prompt iOS to show
                    // CarPlay UI — always follow with RequestUi (empty URL or deep-link maps:).
                    let url = if deep_link_maps {
                        CarPlayUiUrl::Maps.as_url_str().to_string()
                    } else {
                        String::new()
                    };
                    self.push_continuity(ContinuityCommand::RequestUi { url });
                }
            }
            KodoAction::ReturnFromCarPlay => {
                self.carplay_focus_grace_until_ms = None;
                // P0-4: Guard against redundant ChangeModes(Take(Accessory)) echo when Accessory
                // already holds permanent Screen ownership (e.g. remote Mazda OEM Return Icon)!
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
                if !self.hydrating
                    && let Some(ref p) = self.persist
                {
                    p.mutate_settings_debounced(move |s| {
                        s.tuner.active_band = TunerBand::Fm;
                        s.tuner.last_freq_khz = freq_khz;
                    });
                }
            }
            KodoAction::SetAudioSource(src) => {
                if src == AudioSource::Fm {
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
                }
                if !self.hydrating
                    && let Some(ref p) = self.persist
                {
                    let persist_src = match src {
                        AudioSource::Fm => PersistAudioSource::FmRadio,
                        AudioSource::Usb => PersistAudioSource::UsbMedia,
                    };
                    p.mutate_settings_immediate(move |s| {
                        s.audio.last_source = persist_src;
                    });
                }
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
                } else if hal_stream == HalAudioStream::Telephony {
                    let _ = self
                        .audio
                        .set_stream_volume(HalAudioStream::Voice, mazda_level, now_ms);
                }
                self.persist_audio_volumes_debounced(now_ms);
            }
            KodoAction::SetNightTrim(trim) => {
                let night_level = (1200 + (trim as i32) * 350).clamp(350, 2600) as u16;
                let _ = self.backlight.set_night_brightness(night_level, now_ms);
                if !self.hydrating
                    && let Some(ref p) = self.persist
                {
                    let trim_offset = (i16::from(trim) * 350).clamp(-1000, 1000);
                    p.mutate_settings_debounced(move |s| {
                        s.display.night_brightness = 1200;
                        s.display.night_trim_offset = trim_offset;
                    });
                }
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
                        eprintln!("GREENLIGHT_AUDIO_NAV_DUCK_WARN: {e}");
                    }
                    println!("GREENLIGHT_NAV_DUCK_DB: {duck_db}");
                }
                AUDIO_ROW_STARTUP_VOL_CAP => {
                    self.startup_vol_cap = match value {
                        1 => Some(14), // Quiet
                        2 => Some(24), // Medium
                        _ => None,     // Last
                    };
                    println!("GREENLIGHT_STARTUP_VOL_CAP: {:?}", self.startup_vol_cap);
                }
                _ => {}
            },
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx,
                value,
            } => match row_idx {
                DISPLAY_ROW_ILLUMINATION => {
                    let (bl_override, cp_override, persist_mode) = match value {
                        1 => (
                            Some(true),
                            NightModeOverride::ForceNight,
                            IlluminationMode::Night,
                        ),
                        2 => (
                            Some(false),
                            NightModeOverride::ForceDay,
                            IlluminationMode::Day,
                        ),
                        _ => (
                            None,
                            NightModeOverride::AutoCarSync,
                            IlluminationMode::Auto,
                        ),
                    };
                    let _ = self.backlight.set_manual_night_override(bl_override, now_ms);
                    if let Some(cmd) = self.night_sync.set_override(cp_override)
                        && self.modes.carplay_connected()
                    {
                        self.push_continuity(cmd);
                    }
                    if !self.hydrating
                        && let Some(ref p) = self.persist
                    {
                        p.mutate_settings_immediate(move |s| {
                            s.display.illumination_mode = persist_mode;
                        });
                    }
                }
                DISPLAY_ROW_TIME_FORMAT => {
                    let is_24h = value != 0;
                    if !self.hydrating
                        && let Some(ref p) = self.persist
                    {
                        p.mutate_settings_immediate(move |s| {
                            s.display.time_format_24h = is_24h;
                        });
                    }
                }
                DISPLAY_ROW_AUTO_SCREEN_OFF => {
                    let (timeout, persist_timeout) = match value {
                        1 => (AutoScreenOffTimeout::Sec15, AutoScreenOff::Sec15),
                        2 => (AutoScreenOffTimeout::Sec30, AutoScreenOff::Sec30),
                        3 => (AutoScreenOffTimeout::Sec60, AutoScreenOff::Sec60),
                        4 => (AutoScreenOffTimeout::Sec120, AutoScreenOff::Sec120),
                        _ => (AutoScreenOffTimeout::Off, AutoScreenOff::Off),
                    };
                    self.backlight.set_auto_screen_off(timeout, now_ms);
                    if !self.hydrating
                        && let Some(ref p) = self.persist
                    {
                        p.mutate_settings_immediate(move |s| {
                            s.display.auto_screen_off = persist_timeout;
                        });
                    }
                    println!("GREENLIGHT_NIGHT_SCREEN_OFF: {timeout:?}");
                }
                DISPLAY_ROW_WAKE_FOR_NAV => {
                    let mut cfg = self.backlight.config();
                    cfg.wake_for_nav = value != 0;
                    let _ = self.backlight.set_config(cfg, now_ms);
                    if !self.hydrating
                        && let Some(ref p) = self.persist
                    {
                        let enabled = cfg.wake_for_nav;
                        p.mutate_settings_immediate(move |s| {
                            s.display.wake_for_nav_guidance = enabled;
                        });
                    }
                    println!("GREENLIGHT_WAKE_FOR_NAV: {}", cfg.wake_for_nav);
                }
                DISPLAY_ROW_TIMEZONE => {
                    let tz_iana = TimezoneChoice::from_index(value).to_iana();
                    self.set_timezone_pref(tz_iana);
                    println!("GREENLIGHT_TIMEZONE: {}", self.timezone);
                }
                DISPLAY_ROW_NIGHT_TRIM => {}
                _ => {}
            },
            KodoAction::SettingChanged {
                cat_idx: CAT_SYSTEM,
                row_idx: SYSTEM_ROW_REVERSE_GUIDES,
                value,
            } => {
                let on = value != 0;
                if !self.hydrating
                    && let Some(ref p) = self.persist
                {
                    p.mutate_settings_immediate(move |s| {
                        s.display.reverse_guides = on;
                    });
                }
            }
            KodoAction::SettingChanged {
                cat_idx: CAT_CARPLAY,
                row_idx: CARPLAY_ROW_COMMANDER_HOME,
                value,
            } => {
                let mut cfg = self.buttons.config();
                let (p_home, p_fav) = match value {
                    // 0 = "Stock + Fav" (ButtonRouterConfig::default())
                    0 => {
                        cfg.home_mapping = CommanderHomeMapping::StockMazda;
                        cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
                        (
                            HomeButtonMode::StockMazda,
                            FavoritesAction::ToggleCarPlayHome,
                        )
                    }
                    // 1 = "Stock Mazda" (pure Stock Mazda: Favorites stays native)
                    1 => {
                        cfg.home_mapping = CommanderHomeMapping::StockMazda;
                        cfg.favorites_mapping = FavoritesMapping::NativeFavorites;
                        (HomeButtonMode::StockMazda, FavoritesAction::NativeFavorites)
                    }
                    // 2 = "Short Home" (short Home exits directly to Greenlight)
                    2 => {
                        cfg.home_mapping = CommanderHomeMapping::ShortExitsToGreenlight;
                        cfg.favorites_mapping = FavoritesMapping::NativeFavorites;
                        (
                            HomeButtonMode::ShortGreenlight,
                            FavoritesAction::NativeFavorites,
                        )
                    }
                    _ => {
                        cfg.home_mapping = CommanderHomeMapping::StockMazda;
                        cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
                        (
                            HomeButtonMode::StockMazda,
                            FavoritesAction::ToggleCarPlayHome,
                        )
                    }
                };
                self.buttons.set_config(cfg);
                if !self.hydrating
                    && let Some(ref p) = self.persist
                {
                    p.mutate_settings_immediate(move |s| {
                        s.commander.home_button_mode = p_home;
                        s.commander.favorites_action = p_fav;
                    });
                }
                println!("GREENLIGHT_COMMANDER_MAPPING: {:?}", cfg);
            }
            _ => {}
        }
    }

    // ── 4. Incoming CarPlay Continuity IPC Events (#1, #2, #9, #10) ──────────

    /// Handle an incoming [`ContinuityEvent`] from `greenlight-carplay-rx`.
    pub fn on_continuity_event(
        &mut self,
        event: ContinuityEvent,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match event {
            ContinuityEvent::Hello {
                rx_version,
                capabilities,
            } => {
                self.continuity_hid_peer = true;
                println!(
                    "GREENLIGHT_CARPLAY_CONTINUITY_HELLO: rx={rx_version} caps={capabilities:?}"
                );
                // Immediately advertise current Night Mode + Mazda OEM return icons!
                let night_cmd = ContinuityCommand::SetNightMode {
                    enabled: self.night_sync.effective_night_mode(),
                };
                self.push_continuity(night_cmd);
                if let Some(ref icons) = self.oem_icons {
                    self.push_continuity(icons.to_set_oem_icons_command());
                }
            }
            ContinuityEvent::SessionState {
                connected,
                device_name,
                wireless,
            } => {
                self.continuity_session_active = connected;
                println!(
                    "GREENLIGHT_CARPLAY_SESSION: connected={connected} wireless={wireless} device={device_name:?}"
                );
                if connected
                    && let Some(ref p) = self.persist
                {
                    let epoch_s = SystemTime::now()
                        .duration_since(UNIX_EPOCH)
                        .map(|d| d.as_secs())
                        .unwrap_or(0);
                    p.on_carplay_session_connected(device_name.as_deref(), epoch_s);
                }
                if let Some(ref name) = device_name
                    && !name.trim().is_empty()
                {
                    engine.handle_input(
                        KodoInput::CarPlayDeviceName(StackStr::from_str_trunc(name.trim())),
                        now_s,
                    );
                }
                self.on_carplay_connected_with_name(connected, device_name, now_ms, engine, now_s);
            }
            ContinuityEvent::ModesChanged { snapshot } => {
                self.reconcile_remote_mode_snapshot(&snapshot, now_ms, engine, now_s);
            }
            ContinuityEvent::RouteGuidance { guidance } => {
                self.on_route_guidance(&guidance, now_ms, engine, now_s);
            }
            ContinuityEvent::CallState { call } => {
                let prev_timer = self.call_timer.is_in_call();
                self.call_timer.update(&call, now_ms);
                let now_timer = self.call_timer.is_in_call();
                // Only update ModeArbitrator phoneCall on an actual CallTimer active edge so an
                // initial CallState(Idle) never clobbers a prior ModesChanged{phone_call: Some} (P0-3).
                if now_timer != prev_timer {
                    let owner = if now_timer {
                        Some(Entity::Controller)
                    } else {
                        None
                    };
                    let effects = self.modes.set_phone_call(owner);
                    self.apply_mode_effects(&effects, now_ms, engine, now_s);
                }
                self.sync_call_and_speech_effects(now_ms, engine, now_s);
            }
            ContinuityEvent::OemIconRequested { sizes_px } => {
                println!("GREENLIGHT_CARPLAY_OEM_ICON_REQ: sizes={sizes_px:?}");
                if let Some(ref icons) = self.oem_icons {
                    self.push_continuity(icons.to_set_oem_icons_command());
                }
            }
            ContinuityEvent::NightModeAck { enabled } => {
                println!("GREENLIGHT_CARPLAY_NIGHT_MODE_ACK: enabled={enabled}");
            }
            ContinuityEvent::LocationControl { active, mask } => {
                self.location_active = active;
                self.location_mask = mask;
                println!(
                    "GREENLIGHT_CARPLAY_LOCATION_CTRL: active={active} mask={mask:?} bench_gps={}",
                    self.bench_gps_feed.is_some()
                );
            }
            ContinuityEvent::HidSetInputMode { uuid, mode } => {
                println!("GREENLIGHT_CARPLAY_HID_INPUT_MODE: uuid={uuid} mode={mode:?}");
            }
            ContinuityEvent::DisableBluetooth { device_id } => {
                println!("GREENLIGHT_CARPLAY_DISABLE_BT: device_id={device_id}");
            }
        }
    }

    fn reconcile_remote_mode_snapshot(
        &mut self,
        snap: &ModeStateSnapshot,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if snap.carplay_connected && !self.modes.carplay_connected() {
            self.continuity_session_active = true;
            self.on_carplay_connected(true, now_ms, engine, now_s);
        } else if !snap.carplay_connected && self.modes.carplay_connected() {
            self.continuity_session_active = false;
            self.on_carplay_connected(false, now_ms, engine, now_s);
            return;
        }

        let prev_remote_screen = self.last_remote_screen_owner;
        self.last_remote_screen_owner = Some(snap.screen_permanent_owner);
        if snap.screen_permanent_owner == Entity::Controller {
            // Remote iPhone confirmed CarPlay screen ownership — clear focus grace immediately so
            // a Mazda OEM Return Icon tap exits cleanly even moments later!
            self.carplay_focus_grace_until_ms = None;
        }

        let mut req = ModeChangeRequest::default();
        if snap.screen_permanent_owner != self.modes.screen_permanent_owner() {
            let allow_remote_screen_take = match snap.screen_permanent_owner {
                Entity::Controller => true,
                Entity::Accessory => {
                    // Only exit CarPlay -> Home on a genuine remote Controller -> Accessory edge
                    // (or first-ever snapshot after grace expires) strictly outside the FocusCarPlay
                    // grace window. Eliminates stale in-flight AccessoryHas echoes & 30 Hz oscillation!
                    let in_grace = self
                        .carplay_focus_grace_until_ms
                        .is_some_and(|until| now_ms < until);
                    !in_grace && prev_remote_screen != Some(Entity::Accessory)
                }
            };
            if allow_remote_screen_take {
                req.screen = Some(ResourceTransfer {
                    transfer: ModeTransferType::Take,
                    entity: snap.screen_permanent_owner,
                    reason: None,
                    take_constraint: Some(ResourceConstraint::Anytime),
                    borrow_constraint: Some(ResourceConstraint::Anytime),
                });
            }
        }
        if snap.main_audio_permanent_owner != self.modes.main_audio_permanent_owner() {
            req.main_audio = Some(ResourceTransfer {
                transfer: ModeTransferType::Take,
                entity: snap.main_audio_permanent_owner,
                reason: None,
                take_constraint: Some(ResourceConstraint::Anytime),
                borrow_constraint: Some(ResourceConstraint::Anytime),
            });
        }
        if snap.turn_by_turn != self.modes.turn_by_turn_owner() {
            req.turn_by_turn = Some(snap.turn_by_turn);
        }
        if snap.phone_call != self.modes.phone_call_owner() {
            req.phone_call = Some(snap.phone_call);
        }
        if snap.speech != self.modes.speech_state() {
            req.speech = Some(snap.speech);
        }

        let effects = self.modes.apply_remote_mode_change(&req);
        self.apply_mode_effects(&effects, now_ms, engine, now_s);

        // Reconcile remote transient Screen / MainAudio Borrow & Unborrow outside phoneCall/speech (P1-4)
        let mut borrow_req = ModeChangeRequest::default();
        let cur = self.modes.snapshot();
        if snap.screen_borrowed
            && !cur.screen_borrowed
            && snap.screen_owner != snap.screen_permanent_owner
        {
            borrow_req.screen = Some(ResourceTransfer {
                transfer: ModeTransferType::Borrow,
                entity: snap.screen_owner,
                reason: Some(BorrowReason::TransientUi),
                take_constraint: None,
                borrow_constraint: None,
            });
            self.remote_screen_borrow_owner = Some(snap.screen_owner);
        } else if !snap.screen_borrowed
            && let Some(prev_owner) = self.remote_screen_borrow_owner.take()
        {
            borrow_req.screen = Some(ResourceTransfer {
                transfer: ModeTransferType::Unborrow,
                entity: prev_owner,
                reason: Some(BorrowReason::TransientUi),
                take_constraint: None,
                borrow_constraint: None,
            });
        }
        if snap.main_audio_borrowed
            && !cur.main_audio_borrowed
            && snap.main_audio_owner != snap.main_audio_permanent_owner
        {
            borrow_req.main_audio = Some(ResourceTransfer {
                transfer: ModeTransferType::Borrow,
                entity: snap.main_audio_owner,
                reason: Some(BorrowReason::TransientUi),
                take_constraint: None,
                borrow_constraint: None,
            });
            self.remote_audio_borrow_owner = Some(snap.main_audio_owner);
        } else if !snap.main_audio_borrowed
            && let Some(prev_owner) = self.remote_audio_borrow_owner.take()
        {
            borrow_req.main_audio = Some(ResourceTransfer {
                transfer: ModeTransferType::Unborrow,
                entity: prev_owner,
                reason: Some(BorrowReason::TransientUi),
                take_constraint: None,
                borrow_constraint: None,
            });
        }
        if borrow_req.screen.is_some() || borrow_req.main_audio.is_some() {
            let borrow_effects = self.modes.apply_remote_mode_change(&borrow_req);
            self.apply_mode_effects(&borrow_effects, now_ms, engine, now_s);
        }

        self.sync_call_and_speech_effects(now_ms, engine, now_s);
    }

    fn on_route_guidance(
        &mut self,
        guidance: &CarPlayRouteGuidance,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let hud_cmd = guidance.to_hud_command();
        self.push_hal(CarCommand::Hud(hud_cmd));

        let wake_nav = guidance.should_wake_night_screen(self.nav_wake_threshold_m);
        let _ = self.backlight.set_nav_maneuver_active(wake_nav, now_ms);
        if wake_nav != self.last_nav_focus {
            self.last_nav_focus = wake_nav;
            if wake_nav {
                let _ = self.audio.request_focus(HalAudioStream::Navigation, now_ms);
            } else {
                let _ = self.audio.release_focus(HalAudioStream::Navigation, now_ms);
            }
            self.sync_audio_to_kodo(now_ms, false, engine, now_s);
        }
    }

    /// Unified call, Siri speech, and hardware microphone power coordinator (P0-3).
    /// Ensures `set_mic_power(need)` and VIP `MSG_MIC_PWR_EN(need)` assert on BOTH phone calls
    /// AND Siri speech and cleanly de-assert when both end or CarPlay disconnects.
    fn sync_call_and_speech_effects(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let mut audio_changed = false;

        let call_active = self.call_timer.is_in_call() || self.modes.phone_call_owner().is_some();
        if call_active != self.last_call_active {
            self.last_call_active = call_active;
            if call_active {
                let _ = self
                    .backlight
                    .trigger_wake(WakeTrigger::TelephonyOrVoice, now_ms);
                let _ = self.audio.request_focus(HalAudioStream::Telephony, now_ms);
            } else {
                let _ = self.audio.release_focus(HalAudioStream::Telephony, now_ms);
            }
            audio_changed = true;
        }

        let speech_active = self.modes.speech_state().is_some();
        if speech_active != self.last_speech_focus {
            self.last_speech_focus = speech_active;
            if speech_active {
                let _ = self
                    .backlight
                    .trigger_wake(WakeTrigger::TelephonyOrVoice, now_ms);
                let _ = self.audio.request_focus(HalAudioStream::Voice, now_ms);
            } else {
                let _ = self.audio.release_focus(HalAudioStream::Voice, now_ms);
            }
            audio_changed = true;
        }

        if audio_changed {
            self.sync_audio_to_kodo(now_ms, false, engine, now_s);
        }
        self.sync_mic_power();

        let secs = self.call_timer.elapsed_secs(now_ms);
        if secs != self.last_call_secs_pushed {
            self.last_call_secs_pushed = secs;
            engine.handle_input(KodoInput::CallTimerSync(secs), now_s);
        }
    }

    fn sync_mic_power(&mut self) {
        let need_mic = self.last_call_active || self.last_speech_focus;
        if need_mic != self.last_mic_powered {
            self.last_mic_powered = need_mic;
            let _ = self.audio.set_mic_power(need_mic);
            self.push_vip_tx(VipMessage::ascii_bool(MSG_MIC_PWR_EN, need_mic));
        }
    }

    fn apply_mode_effects(
        &mut self,
        effects: &[ModeEffect],
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        for eff in effects {
            match eff {
                ModeEffect::FocusCarPlayScreen => {
                    if !self.modes.is_reverse_active() {
                        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                    }
                }
                ModeEffect::RequestCarPlayKeyframe => {
                    self.push_directive(DaemonDirective::SendLegacyKeyframe);
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                }
                ModeEffect::ShowNativeScreen | ModeEffect::ReturnToNativeHome => {
                    if !self.modes.is_reverse_active() && engine.frame().screen == Screen::CarPlay {
                        engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                    }
                }
                ModeEffect::ShowReverseCamera => {
                    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now_s);
                }
                ModeEffect::StopNativeAudio => {
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
                }
                ModeEffect::PauseNativeAudio => {
                    self.push_directive(DaemonDirective::PauseNativeUsbAudio);
                }
                ModeEffect::ResumeNativeAudio => {
                    self.push_directive(DaemonDirective::ResumeNativeUsbAudio);
                }
                ModeEffect::ClearHudGuidance => {
                    self.push_hal(CarCommand::Hud(HudCommand::ClearHud));
                    if self.last_nav_focus {
                        self.last_nav_focus = false;
                        let _ = self.backlight.set_nav_maneuver_active(false, now_ms);
                        let _ = self.audio.release_focus(HalAudioStream::Navigation, now_ms);
                        self.sync_audio_to_kodo(now_ms, false, engine, now_s);
                    }
                }
                ModeEffect::ClearActiveCall => {
                    self.call_timer.clear();
                    self.last_call_secs_pushed = None;
                    engine.handle_input(KodoInput::CallTimerSync(None), now_s);
                }
                ModeEffect::CancelNativeNavigation => {}
                ModeEffect::SendModeChange(req) => {
                    self.push_continuity(ContinuityCommand::ChangeModes {
                        request: req.clone(),
                    });
                }
            }
        }
    }

    // ── 5. Live FM RDS Feed (#9) & CLI/UDP Control Hooks ─────────────────────

    /// Feed raw UART5 RS-485 `jciTds` bytes into `FmTunerController` and update Kodo live RDS!
    pub fn on_rs485_rds_bytes(&mut self, bytes: &[u8], engine: &mut KodoEngine) {
        if self.tuner.on_rs485_bytes(bytes).is_some() {
            let rds = self.tuner.rds();
            engine.set_live_rds(
                self.tuner.freq_khz(),
                rds.ps_name.as_deref(),
                rds.pty_label.as_deref(),
                rds.radio_text.as_deref(),
                self.tuner.is_stereo(),
            );
        }
    }

    /// Direct manual brightness request (from CLI/UDP `glctl brightness <0..=5000>`).
    /// FMVSS 111 floor (`>= REVERSE_MIN_BRIGHTNESS`) is enforced inside `DayNightBacklightController`.
    pub fn set_manual_brightness(&mut self, level: u16, now_ms: u64) -> Result<u16, HalError> {
        self.backlight.set_manual_brightness(level, now_ms)?;
        let eff = self.backlight.state().hardware_level;
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            let is_night = self.backlight.is_night_mode();
            p.mutate_settings_debounced(move |s| {
                if is_night {
                    s.display.night_brightness = level.min(5000);
                    s.display.night_trim_offset = 0;
                } else {
                    s.display.day_brightness = level.min(5000);
                }
            });
        }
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
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.display.auto_screen_off = persist_val;
            });
        }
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
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.display.wake_for_nav_guidance = enabled;
            });
        }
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
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.display.illumination_mode = persist_mode;
            });
        }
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
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.commander.home_button_mode = p_home;
                s.commander.favorites_action = p_fav;
            });
        }
    }

    /// Update persisted timezone string (`UserSettings.display.timezone`) cleanly (#27).
    pub fn set_timezone_pref(&mut self, tz: &str) {
        let clean = sanitize_timezone(tz);
        self.timezone = clean.clone();
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.display.timezone = clean;
            });
        }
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
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.tuner.set_preset(slot, band, freq_khz, label);
            });
        }
        true
    }

    /// Remove a tuner preset slot from `FmTunerController` and persisted `UserSettings` (#27).
    pub fn remove_tuner_preset(&mut self, slot: u8) -> bool {
        let removed = self.tuner.remove_preset(usize::from(slot));
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(move |s| {
                s.tuner.remove_preset(slot);
            });
        }
        removed
    }

    /// Record or update a paired CarPlay/HomeKit controller and sync runtime vaults (#27).
    pub fn record_carplay_pairing(&mut self, ctrl: PairedController) -> Result<(), String> {
        if let Some(ref p) = self.persist {
            p.record_carplay_pairing(ctrl)
        } else {
            Ok(())
        }
    }

    /// Remove a paired CarPlay controller (calling `clear_vault` when the last device is removed).
    pub fn remove_carplay_pairing(&mut self, controller_id: &str) -> bool {
        if let Some(ref p) = self.persist {
            p.remove_carplay_pairing(controller_id)
        } else {
            false
        }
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

    // ── 6. Per-Frame 60 Hz Tick ──────────────────────────────────────────────

    /// Advance all subsystem timers once per compositor frame (~60 Hz, zero hot-path blocking):
    /// - `DayNightBacklightController::tick` (2-stage 800 ms LVDS ramp + black scrim -> LED 0)
    /// - `AudioDspRouter::tick` (sticky volume-latch expiry)
    /// - `ButtonRouter::tick` (600 ms `Home` long-press threshold)
    /// - Scheduled 100 ms `AC Home` HID release pulse (Issue #23)
    /// - 1 Hz `CallTimerTracker` `MM:SS` update for Kodo `(400, 34)`
    /// - Optional bench RDS simulator (`GREENLIGHT_SIM_RDS=1`)
    pub fn tick(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) -> BacklightState {
        // 1. Backlight 2-stage ramp & scrim sync
        let bl = match self.backlight.tick(now_ms) {
            Ok(st) => st,
            Err(e) => {
                eprintln!("GREENLIGHT_BACKLIGHT_TICK_WARN: {e}");
                self.backlight.state()
            }
        };
        let eff_scrim = if self.modes.is_reverse_active() {
            0
        } else {
            bl.scrim_alpha
        };
        if eff_scrim != self.last_kodo_scrim_u8 {
            self.last_kodo_scrim_u8 = eff_scrim;
            engine.handle_input(KodoInput::SetNightScrim(eff_scrim as f32 / 255.0), now_s);
        }

        // 2. Audio sticky-latch expiry
        if let Err(e) = self.audio.tick(now_ms) {
            eprintln!("GREENLIGHT_AUDIO_TICK_WARN: {e}");
        }

        // 3. ButtonRouter 600 ms Home long-press
        let route = self.buttons.tick(now_ms, &self.modes);
        if route != RouteAction::None {
            self.execute_route_action(route, now_ms, engine, now_s);
        }

        // 4. Non-blocking 100 ms CarPlay HID AC Home release pulse (Issue #23)
        if let Some(deadline) = self.ac_home_release_at_ms
            && now_ms >= deadline
        {
            self.ac_home_release_at_ms = None;
            self.push_directive(DaemonDirective::CarPlayHidHome { pressed: false });
        }

        // 5. Issue #22: Debounced legacy video-stream disconnect grace timer (750 ms)
        if let Some(dropped_at) = self.video_drop_since_ms {
            if self.continuity_session_active || self.prev_video_live {
                self.video_drop_since_ms = None;
            } else if now_ms.saturating_sub(dropped_at) >= VIDEO_DISCONNECT_GRACE_MS {
                self.video_drop_since_ms = None;
                self.on_carplay_connected(false, now_ms, engine, now_s);
            }
        }

        // 6. Monotonic CarPlay active call MM:SS update for Kodo (400, 34)
        let call_secs = self.call_timer.elapsed_secs(now_ms);
        if call_secs != self.last_call_secs_pushed {
            self.last_call_secs_pushed = call_secs;
            engine.handle_input(KodoInput::CallTimerSync(call_secs), now_s);
        }

        // 7. Optional bench RDS simulator (opt-in via GREENLIGHT_SIM_RDS=1)
        if let Some(sim) = self.bench_rds_sim.as_ref()
            && (self.last_sim_rds_ms == 0 || now_ms.saturating_sub(self.last_sim_rds_ms) >= 5_000)
        {
            self.last_sim_rds_ms = now_ms;
            let bytes = sim.generate_jcitds_bytes(self.tuner.freq_khz(), now_ms);
            if !bytes.is_empty() {
                self.on_rs485_rds_bytes(&bytes, engine);
            }
        }

        // 7. Late-mount hydration when GL_DATA (p4) finishes enumerating after T=0 daemon start (#27)
        let late_hydrated = self
            .persist
            .as_ref()
            .and_then(|p| p.take_late_hydrated_settings());
        if let Some(hydrated) = late_hydrated {
            self.hydrate_from_settings(&hydrated, now_ms, engine, now_s);
        }

        // 8. Optional indoor bench GNSS pass-through (strictly opt-in via GREENLIGHT_BENCH_GPS=1;
        //    always None in-car so real driving Navigation never teleports to Madison, WI!).
        if self.location_active
            && let Some(feed) = self.bench_gps_feed.as_mut()
            && let Some(fix) = feed.tick(now_ms)
        {
            let nmea_sentences = encode_nmea_bundle(&fix, self.location_mask);
            if !nmea_sentences.is_empty() {
                self.push_continuity(ContinuityCommand::SendLocation {
                    fix,
                    nmea_sentences,
                });
            }
        }

        bl
    }

    /// Returns `true` while CarPlay currently owns `turnByTurn` (#2 / #24 mutual exclusion).
    pub fn is_carplay_tbt_active(&self) -> bool {
        self.modes.carplay_connected()
            && self.modes.turn_by_turn_owner() == Some(Entity::Controller)
    }

    /// Forward native `greenlight-maps` `GuidanceUpdate` into HAL HUD outbox, `ModeArbitrator`
    /// `turnByTurn` ownership (`docs/carplay-continuity.md §2`), and `#1` Wake-for-Nav!
    pub fn on_native_nav_guidance(
        &mut self,
        update: &greenlight_maps::GuidanceUpdate,
        now_ms: u64,
    ) {
        let native_active = matches!(
            update.state,
            greenlight_maps::GuidanceState::Navigating | greenlight_maps::GuidanceState::OffRoute
        );
        if native_active && self.modes.turn_by_turn_owner() != Some(Entity::Controller) {
            let effects = self.modes.set_turn_by_turn(Some(Entity::Accessory));
            for eff in effects {
                if let ModeEffect::SendModeChange(req) = eff {
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
            }
        } else if !native_active && self.modes.turn_by_turn_owner() == Some(Entity::Accessory) {
            let effects = self.modes.set_turn_by_turn(None);
            for eff in effects {
                if let ModeEffect::SendModeChange(req) = eff {
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
            }
        }
        if let Some(cmd) = update.hud_command.clone() {
            self.push_hal(cmd);
        }
        if update.wake_trigger.is_some()
            && self.backlight.config().wake_for_nav
            && !self.modes.is_reverse_active()
        {
            let _ = self
                .backlight
                .trigger_wake(WakeTrigger::NavigationManeuver, now_ms);
        }
    }

    /// Release `ModeArbitrator` Accessory `turnByTurn` ownership and forward any `HudCommand::ClearHud`
    /// when a native offline route or map pack is cancelled/cleared (`#24` P1-3).
    pub fn on_native_nav_cancelled(&mut self, hud_clear: Option<CarCommand>) {
        if self.modes.turn_by_turn_owner() == Some(Entity::Accessory) {
            let effects = self.modes.set_turn_by_turn(None);
            for eff in effects {
                if let ModeEffect::SendModeChange(req) = eff {
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
            }
        }
        if let Some(cmd) = hud_clear {
            self.push_hal(cmd);
        }
    }

    fn sync_audio_to_kodo(
        &self,
        now_ms: u64,
        show_overlay: bool,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let st = self.audio.state(now_ms);
        let kodo_active = hal_stream_to_kodo(st.active_stream);
        engine.handle_input(KodoInput::ActiveAudioStreamChanged(kodo_active), now_s);

        let kodo_latched = hal_stream_to_kodo(st.latched_stream);
        let raw_level = self.audio.stream_volume(st.latched_stream);
        let kodo_level = mazda_vol_to_kodo(raw_level, st.latched_stream.is_prompt_or_call());
        let reported_muted = st.latched_stream.allows_user_mute() && st.music_muted;
        engine.handle_input(
            KodoInput::AudioVolumeSync {
                stream: kodo_latched,
                level: kodo_level,
                muted: reported_muted,
                show_overlay,
            },
            now_s,
        );
    }

    /// Expose `DisplayCommand::SetBrightness` helper for legacy/telemetry sync.
    pub fn current_hal_brightness_cmd(&self) -> CarCommand {
        CarCommand::Display(DisplayCommand::SetBrightness {
            level: self.backlight.state().hardware_level,
        })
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

// ============================================================================
// Linux Runtime Adapters (Zero-Stall Async ALSA, Atomic LVDS Sink, Continuity
// Unix/UDP IPC, UART5 RS-485 jciTds Reader)
// ============================================================================

/// Zero-blocking [`BacklightSink`] writing directly into the shared `Arc<AtomicU16>`
/// consumed by the phase-locked 100 Hz LVDS UART1 (`/dev/ttymxc0`) thread!
pub struct AtomicBacklightSink {
    target: std::sync::Arc<std::sync::atomic::AtomicU16>,
    dark_override: std::sync::Arc<std::sync::atomic::AtomicBool>,
}

impl AtomicBacklightSink {
    pub fn new(target: std::sync::Arc<std::sync::atomic::AtomicU16>) -> Self {
        Self {
            target,
            dark_override: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        }
    }

    pub fn with_dark_override(
        mut self,
        dark_override: std::sync::Arc<std::sync::atomic::AtomicBool>,
    ) -> Self {
        self.dark_override = dark_override;
        self
    }
}

impl BacklightSink for AtomicBacklightSink {
    fn apply_brightness(&mut self, level: u16) -> Result<(), HalError> {
        let eff = if self
            .dark_override
            .load(std::sync::atomic::Ordering::Acquire)
        {
            0
        } else {
            level.min(5000)
        };
        self.target
            .store(eff, std::sync::atomic::Ordering::Release);
        Ok(())
    }
}

/// Latest-state coalescing mailbox shared between the 60 Hz compositor thread and the background
/// ALSA worker thread (P0-1). Producers overwrite the target desired state in O(1) without ever
/// blocking or silently dropping final mute/duck/gain/mic transitions under rapid rotary bursts.
#[derive(Default)]
struct PendingAlsaState {
    init_pending: bool,
    mic_power: Option<bool>,
    mute: Option<bool>,
    gain: Option<(u8, u8, u8)>,
    bg_duck_db: Option<u8>,
    shutdown: bool,
}

impl PendingAlsaState {
    fn has_work(&self) -> bool {
        self.init_pending
            || self.mic_power.is_some()
            || self.mute.is_some()
            || self.gain.is_some()
            || self.bg_duck_db.is_some()
    }

    fn take_batch(&mut self) -> Self {
        Self {
            init_pending: std::mem::take(&mut self.init_pending),
            mic_power: self.mic_power.take(),
            mute: self.mute.take(),
            gain: self.gain.take(),
            bg_duck_db: self.bg_duck_db.take(),
            shutdown: false,
        }
    }
}

/// Non-blocking [`AudioHardware`] wrapper offloading slow codec calls (`amixer`) onto a single
/// worker thread backed by a latest-state coalescing `Mutex + Condvar` mailbox (P0-1).
pub struct CoalescingAudioHardware<B: AudioHardware + Send + 'static> {
    mailbox: std::sync::Arc<(std::sync::Mutex<PendingAlsaState>, std::sync::Condvar)>,
    #[cfg_attr(not(test), allow(dead_code))]
    worker: Option<std::thread::JoinHandle<B>>,
}

impl<B: AudioHardware + Send + 'static> CoalescingAudioHardware<B> {
    pub fn spawn(mut backend: B) -> Self {
        let mailbox = std::sync::Arc::new((
            std::sync::Mutex::new(PendingAlsaState::default()),
            std::sync::Condvar::new(),
        ));
        let worker_box = std::sync::Arc::clone(&mailbox);
        let worker = std::thread::spawn(move || {
            let (lock, cvar) = &*worker_box;
            loop {
                let batch = {
                    let mut guard = match lock.lock() {
                        Ok(g) => g,
                        Err(poisoned) => poisoned.into_inner(),
                    };
                    while !guard.has_work() && !guard.shutdown {
                        guard = match cvar.wait(guard) {
                            Ok(g) => g,
                            Err(poisoned) => poisoned.into_inner(),
                        };
                    }
                    if !guard.has_work() && guard.shutdown {
                        break;
                    }
                    guard.take_batch()
                };

                // Apply in deterministic order so final codec state always converges cleanly:
                // init -> mic -> mute -> gain -> bg_duck
                if batch.init_pending
                    && let Err(e) = backend.init_codec_routing()
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some(enabled) = batch.mic_power
                    && let Err(e) = backend.set_mic_power(enabled)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some(muted) = batch.mute
                    && let Err(e) = backend.set_output_mute(muted)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some((step, max_step, duck_db)) = batch.gain
                    && let Err(e) = backend.set_output_gain(step, max_step, duck_db)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
                if let Some(duck_db) = batch.bg_duck_db
                    && let Err(e) = backend.set_background_music_duck_db(duck_db)
                {
                    eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                }
            }
            backend
        });
        Self {
            mailbox,
            worker: Some(worker),
        }
    }

    fn update<F: FnOnce(&mut PendingAlsaState)>(&self, f: F) {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut guard) = lock.lock() {
            f(&mut guard);
            cvar.notify_one();
        }
    }

    #[cfg(test)]
    pub fn shutdown_and_join(mut self) -> B {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut guard) = lock.lock() {
            guard.shutdown = true;
            cvar.notify_one();
        }
        self.worker
            .take()
            .expect("worker present")
            .join()
            .expect("worker thread clean exit")
    }
}

impl<B: AudioHardware + Send + 'static> Drop for CoalescingAudioHardware<B> {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut guard) = lock.lock() {
            guard.shutdown = true;
            cvar.notify_one();
        }
    }
}

impl<B: AudioHardware + Send + 'static> AudioHardware for CoalescingAudioHardware<B> {
    fn init_codec_routing(&mut self) -> Result<(), HalError> {
        self.update(|s| s.init_pending = true);
        Ok(())
    }

    fn set_output_gain(
        &mut self,
        step: u8,
        max_step: u8,
        duck_attenuation_db: u8,
    ) -> Result<(), HalError> {
        self.update(|s| s.gain = Some((step, max_step, duck_attenuation_db)));
        Ok(())
    }

    fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
        self.update(|s| s.bg_duck_db = Some(duck_db));
        Ok(())
    }

    fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
        self.update(|s| s.mute = Some(muted));
        Ok(())
    }

    fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
        self.update(|s| s.mic_power = Some(enabled));
        Ok(())
    }
}

#[cfg(unix)]
pub mod unix_ipc {
    use greenlight_carplay::ipc::MAX_IPC_LINE_BYTES;
    use greenlight_carplay::{
        ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityIpcError,
        ContinuityMessage, ContinuityUdpEndpoint, DEFAULT_CARPLAY_CMD_UDP_ADDR,
        DEFAULT_CARPLAY_EVT_UDP_ADDR, DEFAULT_CONTINUITY_SOCKET_PATH,
    };
    use std::collections::VecDeque;
    use std::io::{self, ErrorKind, Read, Write};
    use std::net::SocketAddr;
    use std::os::unix::fs::PermissionsExt;
    use std::os::unix::net::{UnixListener, UnixStream};
    use std::path::Path;

    /// Bounded non-blocking outbound Unix socket write buffer cap (64 KiB, P0-2).
    pub const MAX_CONTINUITY_TX_BYTES: usize = 64 * 1024;

    /// Outcome flags from [`ContinuityIpcBridge::poll_events`].
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub struct ContinuityPollResult {
        pub accepted: bool,
        pub unix_disconnected: bool,
    }

    /// Non-blocking streaming NDJSON Unix client with bounded RX & TX buffers (P0-2).
    /// Preserves exact partial-write suffixes across `WouldBlock` so outbound NDJSON lines can
    /// never interleave or corrupt framing; drops cleanly if the 64 KiB cap is exceeded.
    struct NonBlockingUnixClient {
        stream: UnixStream,
        read_buf: Vec<u8>,
        write_buf: VecDeque<u8>,
    }

    impl NonBlockingUnixClient {
        fn new(stream: UnixStream) -> Self {
            Self {
                stream,
                read_buf: Vec::with_capacity(1024),
                write_buf: VecDeque::with_capacity(4096),
            }
        }

        fn flush_tx(&mut self) -> io::Result<()> {
            while !self.write_buf.is_empty() {
                let (front, _) = self.write_buf.as_slices();
                match self.stream.write(front) {
                    Ok(0) => {
                        return Err(io::Error::new(
                            ErrorKind::WriteZero,
                            "continuity unix peer closed during write",
                        ));
                    }
                    Ok(n) => {
                        self.write_buf.drain(..n);
                    }
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(e) if e.kind() == ErrorKind::WouldBlock => return Ok(()),
                    Err(e) => return Err(e),
                }
            }
            Ok(())
        }

        fn queue_send(&mut self, env: &ContinuityEnvelope) -> Result<(), ContinuityIpcError> {
            let line = env.to_ndjson_line()?;
            let bytes = line.as_bytes();
            if self.write_buf.len().saturating_add(bytes.len()) > MAX_CONTINUITY_TX_BYTES {
                return Err(ContinuityIpcError::Io(io::Error::new(
                    ErrorKind::WriteZero,
                    "continuity tx buffer overflow (>64 KiB)",
                )));
            }
            self.write_buf.extend(bytes);
            self.flush_tx().map_err(ContinuityIpcError::Io)
        }

        fn recv(&mut self) -> Result<Option<ContinuityEnvelope>, ContinuityIpcError> {
            loop {
                if let Some(nl_pos) = self.read_buf.iter().position(|&b| b == b'\n') {
                    let line_len = nl_pos + 1;
                    if line_len > MAX_IPC_LINE_BYTES {
                        self.read_buf.clear();
                        return Err(ContinuityIpcError::MessageTooLarge {
                            max: MAX_IPC_LINE_BYTES,
                            actual: line_len,
                        });
                    }
                    let raw: Vec<u8> = self.read_buf.drain(..line_len).collect();
                    let line = std::str::from_utf8(&raw)
                        .map_err(|e| io::Error::new(ErrorKind::InvalidData, e))?;
                    return Ok(Some(ContinuityEnvelope::from_ndjson_line(line)?));
                }

                if self.read_buf.len() >= MAX_IPC_LINE_BYTES {
                    self.read_buf.clear();
                    return Err(ContinuityIpcError::MessageTooLarge {
                        max: MAX_IPC_LINE_BYTES,
                        actual: MAX_IPC_LINE_BYTES + 1,
                    });
                }

                let room = (MAX_IPC_LINE_BYTES - self.read_buf.len()).min(4096);
                let mut chunk = [0u8; 4096];
                match self.stream.read(&mut chunk[..room]) {
                    Ok(0) => return Ok(None),
                    Ok(n) => self.read_buf.extend_from_slice(&chunk[..n]),
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(e) => return Err(ContinuityIpcError::Io(e)),
                }
            }
        }
    }

    /// Non-blocking CarPlay Continuity IPC bridge (`/run/greenlight/carplay-continuity.sock`
    /// primary Unix NDJSON stream + localhost UDP `127.0.0.1:49878`/`49877` fallback ONLY when
    /// no Unix client is connected, eliminating dual-transport command duplication per P0-2).
    pub struct ContinuityIpcBridge {
        unix_server: Option<UnixListener>,
        unix_client: Option<NonBlockingUnixClient>,
        udp_rx: Option<ContinuityUdpEndpoint>,
        udp_cmd_target: Option<SocketAddr>,
    }

    impl ContinuityIpcBridge {
        pub fn bind_default() -> Self {
            Self::bind_at(
                Path::new(DEFAULT_CONTINUITY_SOCKET_PATH),
                true,
                DEFAULT_CARPLAY_EVT_UDP_ADDR,
                DEFAULT_CARPLAY_CMD_UDP_ADDR,
            )
        }

        pub fn bind_at(
            sock_path: &Path,
            restrict_parent_dir: bool,
            udp_evt_addr: &str,
            udp_cmd_addr: &str,
        ) -> Self {
            if let Some(parent) = sock_path.parent() {
                let _ = std::fs::create_dir_all(parent);
                if restrict_parent_dir {
                    let _ = std::fs::set_permissions(parent, std::fs::Permissions::from_mode(0o700));
                }
            }
            if sock_path.exists() {
                let _ = std::fs::remove_file(sock_path);
            }
            let unix_server = match UnixListener::bind(sock_path) {
                Ok(srv) => {
                    let _ = std::fs::set_permissions(
                        sock_path,
                        std::fs::Permissions::from_mode(0o600),
                    );
                    let _ = srv.set_nonblocking(true);
                    println!(
                        "GREENLIGHT_CONTINUITY_IPC_READY: {}",
                        sock_path.display()
                    );
                    Some(srv)
                }
                Err(e) => {
                    eprintln!("GREENLIGHT_CONTINUITY_UNIX_WARN: {e}");
                    None
                }
            };
            let udp_rx = match ContinuityUdpEndpoint::bind(udp_evt_addr) {
                Ok(ep) => {
                    let _ = ep.set_nonblocking(true);
                    Some(ep)
                }
                Err(e) => {
                    eprintln!("GREENLIGHT_CONTINUITY_UDP_WARN: {e}");
                    None
                }
            };
            let udp_cmd_target = udp_cmd_addr.parse::<SocketAddr>().ok();
            Self {
                unix_server,
                unix_client: None,
                udp_rx,
                udp_cmd_target,
            }
        }

        #[cfg(test)]
        pub fn has_unix_client(&self) -> bool {
            self.unix_client.is_some()
        }

        #[cfg(test)]
        pub fn pending_tx_bytes(&self) -> usize {
            self.unix_client
                .as_ref()
                .map(|c| c.write_buf.len())
                .unwrap_or(0)
        }

        /// Accept any new `greenlight-carplay-rx` Unix connection, flush any buffered outbound
        /// bytes, and drain up to `max_events` inbound [`ContinuityEvent`]s without blocking.
        pub fn poll_events(
            &mut self,
            out: &mut Vec<ContinuityEvent>,
            max_events: usize,
        ) -> ContinuityPollResult {
            let mut result = ContinuityPollResult::default();
            if let Some(ref srv) = self.unix_server {
                match srv.accept() {
                    Ok((stream, _)) => {
                        let _ = stream.set_nonblocking(true);
                        println!("GREENLIGHT_CONTINUITY_CLIENT_CONNECTED");
                        self.unix_client = Some(NonBlockingUnixClient::new(stream));
                        result.accepted = true;
                    }
                    Err(ref e) if e.kind() == ErrorKind::WouldBlock => {}
                    Err(e) => eprintln!("GREENLIGHT_CONTINUITY_ACCEPT_WARN: {e}"),
                }
            }

            let mut drop_client = false;
            if let Some(ref mut client) = self.unix_client
                && let Err(e) = client.flush_tx()
            {
                eprintln!("GREENLIGHT_CONTINUITY_FLUSH_ERR: {e}");
                drop_client = true;
            }
            if !drop_client
                && let Some(ref mut client) = self.unix_client
            {
                while out.len() < max_events {
                    match client.recv() {
                        Ok(Some(env)) => {
                            if let ContinuityMessage::Event(ev) = env.body {
                                out.push(ev);
                            }
                        }
                        Ok(None) => {
                            println!("GREENLIGHT_CONTINUITY_CLIENT_DISCONNECTED");
                            drop_client = true;
                            break;
                        }
                        Err(ContinuityIpcError::Io(ref e))
                            if e.kind() == ErrorKind::WouldBlock =>
                        {
                            break;
                        }
                        Err(e) => {
                            eprintln!("GREENLIGHT_CONTINUITY_RECV_ERR: {e}");
                            drop_client = true;
                            break;
                        }
                    }
                }
            }
            if drop_client {
                self.unix_client = None;
                result.unix_disconnected = true;
            }

            if let Some(ref udp) = self.udp_rx {
                while out.len() < max_events {
                    match udp.recv_from() {
                        Ok((env, _peer)) => {
                            if let ContinuityMessage::Event(ev) = env.body {
                                out.push(ev);
                            }
                        }
                        Err(ContinuityIpcError::Io(ref e))
                            if e.kind() == ErrorKind::WouldBlock =>
                        {
                            break;
                        }
                        Err(e) => {
                            eprintln!("GREENLIGHT_CONTINUITY_UDP_RECV_WARN: {e}");
                            break;
                        }
                    }
                }
            }
            result
        }

        /// Send a [`ContinuityCommand`] over the active Unix client (with framing-safe non-blocking
        /// write buffering), falling back to UDP `127.0.0.1:49877` ONLY when no Unix client is
        /// connected (eliminates dual-transport duplication per P0-2).
        /// Returns `true` if the Unix client was dropped due to fatal write error / TX cap overflow.
        pub fn send_command(&mut self, ts_ms: u64, cmd: ContinuityCommand) -> bool {
            let env = ContinuityEnvelope::command(ts_ms, cmd);
            if let Some(ref mut client) = self.unix_client {
                if let Err(e) = client.queue_send(&env) {
                    eprintln!("GREENLIGHT_CONTINUITY_SEND_ERR: {e}");
                    self.unix_client = None;
                    return true;
                }
                return false;
            }
            if let (Some(udp), Some(target)) = (self.udp_rx.as_ref(), self.udp_cmd_target) {
                let _ = udp.send_to(&env, target);
            }
            false
        }
    }
}

#[cfg(target_os = "linux")]
pub mod linux_adapters {
    pub use super::unix_ipc::ContinuityIpcBridge;
    use super::CoalescingAudioHardware;
    use greenlight_hal::HalError;
    use greenlight_hal_mazda_gen1::audio::{AlsaTlv320Backend, AmplifierProfile, AudioHardware};
    use greenlight_hal_mazda_gen1::tuner::linux::Rs485TdsPort;
    use greenlight_hal_mazda_gen1::tuner::RS485_UART_DEV;
    use std::sync::mpsc;
    use std::thread;

    /// Non-blocking [`AudioHardware`] wrapper offloading `amixer` subprocesses onto a single
    /// background worker thread backed by a latest-state coalescing mailbox (P0-1).
    pub struct AsyncAlsaAudioHardware(CoalescingAudioHardware<AlsaTlv320Backend>);

    impl AsyncAlsaAudioHardware {
        pub fn spawn(card: u32, profile: AmplifierProfile) -> Self {
            Self(CoalescingAudioHardware::spawn(AlsaTlv320Backend::new(
                card, profile,
            )))
        }
    }

    impl AudioHardware for AsyncAlsaAudioHardware {
        fn init_codec_routing(&mut self) -> Result<(), HalError> {
            self.0.init_codec_routing()
        }

        fn set_output_gain(
            &mut self,
            step: u8,
            max_step: u8,
            duck_attenuation_db: u8,
        ) -> Result<(), HalError> {
            self.0.set_output_gain(step, max_step, duck_attenuation_db)
        }

        fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
            self.0.set_background_music_duck_db(duck_db)
        }

        fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
            self.0.set_output_mute(muted)
        }

        fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
            self.0.set_mic_power(enabled)
        }
    }

    /// Spawn a background non-blocking reader for Mazda UART5 RS-485 `jciTds` (`/dev/ttymxc4`,
    /// verified `500_000` bps 8N1 via [`Rs485TdsPort::open_default`] with `DO_RS485_BUF_EN`
    /// `gpio-102` forced LOW for receive-only mode), forwarding raw RDS byte chunks over a
    /// bounded channel to the compositor thread. Fails silently if `/dev/ttymxc4` is unavailable.
    pub fn spawn_uart5_rds_reader() -> mpsc::Receiver<Vec<u8>> {
        let (tx, rx) = mpsc::sync_channel::<Vec<u8>>(32);
        thread::spawn(move || {
            let Ok(port) = Rs485TdsPort::open_default() else {
                return;
            };
            println!(
                "GREENLIGHT_UART5_RDS_READY: {RS485_UART_DEV} {} 8N1",
                port.baud()
            );
            run_uart5_rds_reader_loop(port, tx);
        });
        rx
    }

    pub(crate) fn run_uart5_rds_reader_loop(
        mut port: Rs485TdsPort,
        tx: mpsc::SyncSender<Vec<u8>>,
    ) {
        let mut buf = [0u8; 256];
        loop {
            match port.wait_readable(500) {
                Ok(false) => continue,
                Ok(true) => match port.read_available(&mut buf) {
                    Ok(0) => continue,
                    Ok(n) => {
                        if let Err(mpsc::TrySendError::Disconnected(_)) =
                            tx.try_send(buf[..n].to_vec())
                        {
                            break;
                        }
                    }
                    Err(e) => {
                        eprintln!("GREENLIGHT_UART5_RDS_STOP: {e}");
                        break;
                    }
                },
                Err(e) => {
                    eprintln!("GREENLIGHT_UART5_RDS_STOP: {e}");
                    break;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_carplay::{
        CallDirection, CallStatus, CarPlayCallState, CarPlayManeuverType, CarPlayRouteState,
        DistanceUnits,
    };
    use greenlight_hal::HudManeuver;
    use greenlight_hal_mazda_gen1::audio::{
        MockAudioHardware, DEFAULT_CALL_DUCK_DB, DEFAULT_NAV_DUCK_DB, MIN_PROMPT_VOLUME_FLOOR,
    };
    use greenlight_hal_mazda_gen1::backlight::{
        MockBacklightSink, DEFAULT_FADE_OUT_MS, DEFAULT_WAKE_RAMP_MS, REVERSE_MIN_BRIGHTNESS,
    };

    fn make_subsystems() -> DaemonSubsystems<MockAudioHardware, MockBacklightSink> {
        let icons = OemIconSet::load_from_dir(Path::new(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../greenlight-kodo/assets"
        )))
        .ok();
        let mut s = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            icons,
        );
        s.init(0);
        s
    }

    #[test]
    fn issue1_night_auto_screen_off_two_stage_ramp_and_first_blip_consumed_wake() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // VIP 0x00e0 reports headlights ON (night mode) and user selects Auto Screen-Off = 15s
        subsys.on_illumination_changed(true, 30, 100, &mut engine, 0.1);
        subsys.set_auto_screen_off_pref(AutoScreenOffTimeout::Sec15, 100, &mut engine);
        // Complete the 350ms Day -> Night theme ramp first
        let bl = subsys.tick(500, &mut engine, 0.5);
        assert!(bl.night_mode);
        assert!(!bl.screen_off);
        assert_eq!(engine.frame().night_scrim_alpha, 0.0);

        // Advance past 15s inactivity -> enters 2-stage 800ms fade-out ramp
        let fade_start = 100 + 15_000;
        let _ = subsys.tick(fade_start, &mut engine, fade_start as f64 / 1000.0);
        let mid_t = fade_start + (DEFAULT_FADE_OUT_MS / 2) + 150;
        let bl_mid = subsys.tick(mid_t, &mut engine, mid_t as f64 / 1000.0);
        assert!(subsys.is_display_sleeping_or_fading());
        assert!(bl_mid.scrim_alpha > 0 || bl_mid.hardware_level < 1200);

        // Finish 800ms ramp -> true LED screen-off (0) + full black scrim (255 -> 1.0)
        let off_t = fade_start + DEFAULT_FADE_OUT_MS + 50;
        let bl_off = subsys.tick(off_t, &mut engine, off_t as f64 / 1000.0);
        assert!(bl_off.screen_off);
        assert_eq!(bl_off.hardware_level, 0);
        assert_eq!(bl_off.scrim_alpha, 255);
        assert!((engine.frame().night_scrim_alpha - 1.0).abs() < 1e-3);

        // First Commander press wakes display in <30 ms and IS CONSUMED (no unintended selection!)
        let wake_t = off_t + 1_000;
        assert_eq!(
            subsys.handle_button(
                CarKey::CommanderPush,
                true,
                wake_t,
                &mut engine,
                wake_t as f64 / 1000.0
            ),
            InputWakeDisposition::ConsumedForWake
        );
        assert!(subsys.pop_directive().is_none());
        // Matching release of that wake press is also swallowed
        assert_eq!(
            subsys.handle_button(
                CarKey::CommanderPush,
                false,
                wake_t + 20,
                &mut engine,
                (wake_t + 20) as f64 / 1000.0
            ),
            InputWakeDisposition::ConsumedForWake
        );

        // Within <30ms (DEFAULT_WAKE_RAMP_MS = 25ms), backlight is fully awake and scrim is 0!
        let awake_t = wake_t + DEFAULT_WAKE_RAMP_MS + 1;
        let bl_awake = subsys.tick(awake_t, &mut engine, awake_t as f64 / 1000.0);
        assert!(!bl_awake.screen_off);
        assert_eq!(bl_awake.scrim_alpha, 0);
        assert!(bl_awake.hardware_level >= 1000);
        assert_eq!(engine.frame().night_scrim_alpha, 0.0);

        // Now fade back to black and verify Touch wake swallows BOTH Down and Up!
        let off_t2 = awake_t + 15_000 + DEFAULT_FADE_OUT_MS + 100;
        let _ = subsys.tick(awake_t + 15_000, &mut engine, (awake_t + 15_000) as f64 / 1000.0);
        let bl_off2 = subsys.tick(off_t2, &mut engine, off_t2 as f64 / 1000.0);
        assert!(bl_off2.screen_off);
        assert_eq!(
            subsys.on_touch_wake(true, off_t2 + 10),
            InputWakeDisposition::ConsumedForWake
        );
        assert_eq!(
            subsys.on_touch_wake(true, off_t2 + 30),
            InputWakeDisposition::ConsumedForWake
        );
        assert_eq!(
            subsys.on_touch_wake(false, off_t2 + 60),
            InputWakeDisposition::ConsumedForWake
        );
        // Subsequent tap once awake passes straight through!
        let _ = subsys.tick(off_t2 + 100, &mut engine, (off_t2 + 100) as f64 / 1000.0);
        assert_eq!(
            subsys.on_touch_wake(true, off_t2 + 120),
            InputWakeDisposition::Processed
        );
    }

    #[test]
    fn issue1_wake_for_nav_and_fmvss111_0ms_reverse_override() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // Enter Night + ScreenOff
        subsys.on_illumination_changed(true, 30, 0, &mut engine, 0.0);
        subsys.set_auto_screen_off_pref(AutoScreenOffTimeout::Sec15, 0, &mut engine);
        subsys.set_wake_for_nav_pref(true, 0, &mut engine);
        let _ = subsys.tick(15_000, &mut engine, 15.0);
        let bl_off = subsys.tick(15_900, &mut engine, 15.9);
        assert!(bl_off.screen_off);

        // CarPlay TBT maneuver within 500m -> wakes screen, emits car.hud, ducks music -12 dB!
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Active,
                    maneuver: CarPlayManeuverType::Left,
                    distance_to_maneuver_m: Some(320),
                    distance_units: Some(DistanceUnits::Meters),
                    road_name: Some("W Gorham St".into()),
                    current_road_name: None,
                    destination_name: None,
                    speed_limit_kph: Some(50),
                    eta_seconds: Some(420),
                },
            },
            16_000,
            &mut engine,
            16.0,
        );
        assert_eq!(
            subsys.pop_hal_cmd(),
            Some(CarCommand::Hud(HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Left,
                distance_m: 320,
                road_name: Some("W Gorham St".into()),
                speed_limit_kph: Some(50),
            }))
        );
        assert_eq!(subsys.audio.hardware().last_duck_db, DEFAULT_NAV_DUCK_DB);
        let bl_nav = subsys.tick(16_030, &mut engine, 16.03);
        assert!(!bl_nav.screen_off);
        assert_eq!(bl_nav.scrim_alpha, 0);

        // Route cancels -> emits ClearHud, unducks music, and lets screen return to black cleanly
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Cancelled,
                    maneuver: CarPlayManeuverType::NoTurn,
                    distance_to_maneuver_m: None,
                    distance_units: None,
                    road_name: None,
                    current_road_name: None,
                    destination_name: None,
                    speed_limit_kph: None,
                    eta_seconds: None,
                },
            },
            17_000,
            &mut engine,
            17.0,
        );
        assert_eq!(
            subsys.pop_hal_cmd(),
            Some(CarCommand::Hud(HudCommand::ClearHud))
        );
        assert_eq!(subsys.audio.hardware().last_duck_db, 0);

        // Re-enter ScreenOff, then engage FMVSS 111 Reverse -> 0 ms instant wake!
        let _ = subsys.tick(32_000, &mut engine, 32.0);
        let bl_off2 = subsys.tick(32_900, &mut engine, 32.9);
        assert!(bl_off2.screen_off);

        subsys.on_reverse_changed(true, 33_000, &mut engine, 33.0);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        assert_eq!(engine.frame().night_scrim_alpha, 0.0);
        assert!(subsys.backlight_state().hardware_level >= REVERSE_MIN_BRIGHTNESS);
        assert!(!subsys.backlight_state().screen_off);

        // Manual SetBrightness(0) during Reverse MUST NOT blank the backlight!
        let eff = subsys.set_manual_brightness(0, 33_100).unwrap();
        assert!(eff >= REVERSE_MIN_BRIGHTNESS);
    }

    #[test]
    fn issue2_issue10_mode_arbitrator_buttons_call_timer_night_sync_and_oem_icons() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // CarPlay connects over Continuity IPC -> receives SetNightMode + validated OEM icons!
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "1.0.0".into(),
                capabilities: vec!["modes".into(), "hud".into(), "call".into()],
            },
            100,
            &mut engine,
            0.1,
        );
        let mut cmds = Vec::new();
        while let Some(c) = subsys.pop_continuity_cmd() {
            cmds.push(c);
        }
        assert!(cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::SetNightMode { .. })));
        assert!(cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::SetOemIcons { icons, .. } if icons.len() == 3)));

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander's iPhone 17".into()),
                wireless: true,
            },
            200,
            &mut engine,
            0.2,
        );
        // Drain initial session sync commands
        while subsys.pop_continuity_cmd().is_some() {}
        while subsys.pop_directive().is_some() {}

        // VIP 0x00e0 Night mode toggle pushes deduplicated SetNightMode(true) to CarPlay
        subsys.on_illumination_changed(true, 30, 300, &mut engine, 0.3);
        assert_eq!(
            subsys.pop_continuity_cmd(),
            Some(ContinuityCommand::SetNightMode { enabled: true })
        );
        // Duplicate same illumination produces zero redundant IPC traffic
        subsys.on_illumination_changed(true, 30, 400, &mut engine, 0.4);
        assert_eq!(subsys.pop_continuity_cmd(), None);

        // Focus CarPlay, then verify Stock Mazda short Home -> single authoritative Continuity
        // SendHid(AcHomePulse) with ZERO duplicate legacy UDP 49876 CarPlayHidHome directive (P0-2).
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.handle_button(CarKey::Home, true, 1_000, &mut engine, 1.0);
        subsys.handle_button(CarKey::Home, false, 1_120, &mut engine, 1.12);
        assert_eq!(subsys.pop_directive(), None);
        assert!(matches!(
            subsys.pop_continuity_cmd(),
            Some(ContinuityCommand::SendHid {
                action: CarPlayHidAction::AcHomePulse
            })
        ));
        let _ = subsys.tick(1_170, &mut engine, 1.17);
        assert_eq!(subsys.pop_directive(), None);

        // Stock Mazda 600ms long Home -> exits CarPlay to Greenlight Home!
        subsys.handle_button(CarKey::Home, true, 2_000, &mut engine, 2.0);
        let _ = subsys.tick(2_600, &mut engine, 2.6);
        assert_eq!(engine.frame().screen, Screen::Home);
        subsys.handle_button(CarKey::Home, false, 2_700, &mut engine, 2.7);
        assert_eq!(engine.frame().screen, Screen::Home);

        // Favorites ★ short press-and-release toggles back into CarPlay; stray release ignored!
        subsys.handle_button(CarKey::Favorites, false, 2_800, &mut engine, 2.8);
        assert_eq!(engine.frame().screen, Screen::Home);
        subsys.handle_button(CarKey::Favorites, true, 3_000, &mut engine, 3.0);
        subsys.handle_button(CarKey::Favorites, false, 3_100, &mut engine, 3.1);
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // Active CarPlay phone call -> drives Kodo (400, 34) MM:SS timer, -36 dB duck, MIC power!
        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Active,
                    call_uuid: Some("call-1".into()),
                    display_name: Some("Mom".into()),
                    started_mono_ms: Some(4_000),
                    direction: Some(CallDirection::Incoming),
                    muted: false,
                },
            },
            4_000,
            &mut engine,
            4.0,
        );
        assert_eq!(subsys.audio.hardware().last_duck_db, DEFAULT_CALL_DUCK_DB);
        assert_eq!(
            subsys.pop_vip_tx().map(|m| m.msg_id),
            Some(MSG_MIC_PWR_EN)
        );
        let _ = subsys.tick(91_000, &mut engine, 91.0);
        assert_eq!(engine.frame().active_call_secs, Some(87));

        // Ending call clears Kodo timer, unducks audio, and powers OFF hardware mic (P0-3)
        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Idle,
                    call_uuid: None,
                    display_name: None,
                    started_mono_ms: None,
                    direction: None,
                    muted: false,
                },
            },
            92_000,
            &mut engine,
            92.0,
        );
        assert_eq!(engine.frame().active_call_secs, None);
        assert_eq!(subsys.audio.hardware().last_duck_db, 0);
        assert!(!subsys.audio.hardware().last_mic);
        let mic_off = subsys.pop_vip_tx().expect("MSG_MIC_PWR_EN(false) queued");
        assert_eq!(mic_off.msg_id, MSG_MIC_PWR_EN);
        assert_eq!(mic_off.payload, b"0");
    }

    #[test]
    fn issue9_audio_dsp_music_only_mute_prompt_floor_and_live_fm_rds() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // Music mute mutes hardware output during Music
        subsys.on_mute_toggle(100, &mut engine, 0.1);
        assert!(subsys.audio.hardware().last_muted);
        assert!(engine.frame().vol_muted);

        // Active Navigation prompt unmutes hardware output and enforces minimum floor 4!
        let _ = subsys.audio.request_focus(HalAudioStream::Navigation, 200);
        assert!(!subsys.audio.hardware().last_muted);
        subsys.on_volume_delta(-50, 250, &mut engine, 0.25);
        assert_eq!(
            subsys.audio.stream_volume(HalAudioStream::Navigation),
            MIN_PROMPT_VOLUME_FLOOR
        );
        // Pressing Mute during Navigation NEVER mutes the Nav prompt!
        subsys.on_mute_toggle(300, &mut engine, 0.3);
        assert!(!subsys.audio.hardware().last_muted);

        // Live UART5 RS-485 jciTds RDS bytes populate Kodo's zero-alloc LiveRdsOverlay!
        let _ = subsys.tuner.tune(TunerBand::Fm, 89_900);
        let sim = BenchRdsSimulator::new();
        let bytes = sim.generate_jcitds_bytes(89_900, 0);
        subsys.on_rs485_rds_bytes(&bytes, &mut engine);
        let rds = engine.live_rds().expect("live RDS populated");
        assert_eq!(rds.freq_khz, 89_900);
        assert_eq!(rds.ps.as_str(), "WORT");
        assert_eq!(rds.pty.as_str(), "Jazz");
        assert!(rds.rt.as_str().contains("Miles Davis"));
    }

    #[test]
    fn p0_1_coalescing_audio_hardware_never_drops_final_state_under_burst() {
        struct SlowMockAudio {
            inner: MockAudioHardware,
            delay: std::time::Duration,
        }
        impl AudioHardware for SlowMockAudio {
            fn init_codec_routing(&mut self) -> Result<(), HalError> {
                std::thread::sleep(self.delay);
                self.inner.init_codec_routing()
            }
            fn set_output_gain(
                &mut self,
                step: u8,
                max_step: u8,
                duck_db: u8,
            ) -> Result<(), HalError> {
                std::thread::sleep(self.delay);
                self.inner.set_output_gain(step, max_step, duck_db)
            }
            fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
                std::thread::sleep(self.delay);
                self.inner.set_background_music_duck_db(duck_db)
            }
            fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
                std::thread::sleep(self.delay);
                self.inner.set_output_mute(muted)
            }
            fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
                std::thread::sleep(self.delay);
                self.inner.set_mic_power(enabled)
            }
        }

        let mut hw = CoalescingAudioHardware::spawn(SlowMockAudio {
            inner: MockAudioHardware::new(),
            delay: std::time::Duration::from_millis(2),
        });
        hw.init_codec_routing().unwrap();
        // Rapid burst of 120 updates (> old 32-slot channel cap!) ending in unmuted, unducked, mic OFF, step 42
        for i in 0..120u8 {
            hw.set_output_mute(i % 2 == 0).unwrap();
            hw.set_background_music_duck_db(if i % 2 == 0 { 36 } else { 12 })
                .unwrap();
            hw.set_mic_power(i % 2 == 0).unwrap();
            hw.set_output_gain(i % 63, 63, 0).unwrap();
        }
        hw.set_output_mute(false).unwrap();
        hw.set_background_music_duck_db(0).unwrap();
        hw.set_mic_power(false).unwrap();
        hw.set_output_gain(42, 63, 0).unwrap();

        let final_hw = hw.shutdown_and_join().inner;
        assert_eq!(final_hw.init_calls, 1);
        assert_eq!(final_hw.last_step, Some(42));
        assert!(!final_hw.last_muted);
        assert_eq!(final_hw.last_duck_db, 0);
        assert!(!final_hw.last_mic);
        // Coalescing must execute far fewer calls than 120 raw detents
        assert!(final_hw.gain_history.len() < 40);
    }

    #[cfg(unix)]
    #[test]
    fn p0_2_continuity_ipc_single_transport_and_nonblocking_partial_write_framing() {
        use greenlight_carplay::{ContinuityEnvelope, ContinuityMessage};
        use std::io::Read;
        use std::net::UdpSocket;
        use std::os::unix::net::UnixStream;
        use unix_ipc::ContinuityIpcBridge;

        // Use short `/tmp` path so macOS `SUN_LEN` (104 bytes) is never exceeded
        let sock_path = std::path::PathBuf::from(format!("/tmp/gl_p02_{}.sock", std::process::id()));
        let _ = std::fs::remove_file(&sock_path);

        // Bind a UDP command receiver on an ephemeral port to catch any spurious UDP duplicates
        let udp_cmd_rx = UdpSocket::bind("127.0.0.1:0").unwrap();
        udp_cmd_rx.set_nonblocking(true).unwrap();
        let udp_cmd_addr = udp_cmd_rx.local_addr().unwrap().to_string();

        let mut bridge = ContinuityIpcBridge::bind_at(&sock_path, false, "127.0.0.1:0", &udp_cmd_addr);
        let mut client = UnixStream::connect(&sock_path).unwrap();
        client.set_nonblocking(true).unwrap();

        let mut events = Vec::new();
        let poll = bridge.poll_events(&mut events, 16);
        assert!(poll.accepted);
        assert!(bridge.has_unix_client());

        // 1. With Unix client connected, send_command MUST deliver ONLY on Unix (ZERO UDP duplicate!)
        let dropped = bridge.send_command(
            100,
            ContinuityCommand::SendHid {
                action: CarPlayHidAction::AcHomePulse,
            },
        );
        assert!(!dropped);
        let mut udp_buf = [0u8; 512];
        assert_eq!(
            udp_cmd_rx.recv(&mut udp_buf).unwrap_err().kind(),
            std::io::ErrorKind::WouldBlock,
            "UDP fallback MUST NOT fire when Unix client is connected"
        );

        let mut raw = vec![0u8; 512];
        let n = client.read(&mut raw).unwrap();
        let line = std::str::from_utf8(&raw[..n]).unwrap();
        let env = ContinuityEnvelope::from_ndjson_line(line).unwrap();
        assert!(matches!(
            env.body,
            ContinuityMessage::Command(ContinuityCommand::SendHid {
                action: CarPlayHidAction::AcHomePulse
            })
        ));

        // 2. Backpressure / partial-write test: push commands without reading until WouldBlock
        //    buffers bytes in write_buf, then drain from peer and verify EVERY NDJSON line is intact!
        let mut sent_count = 0usize;
        for i in 0..400u64 {
            let dropped = bridge.send_command(
                1000 + i,
                ContinuityCommand::RequestUi {
                    url: format!("maps://route/{i:04}/{}", "x".repeat(120)),
                },
            );
            assert!(!dropped);
            sent_count += 1;
            if bridge.pending_tx_bytes() > 0 {
                // Send 2 more lines while partially buffered to verify zero interleaving!
                assert!(!bridge.send_command(
                    2000,
                    ContinuityCommand::SetNightMode { enabled: true }
                ));
                assert!(!bridge.send_command(
                    2001,
                    ContinuityCommand::SetNightMode { enabled: false }
                ));
                sent_count += 2;
                break;
            }
        }
        // Now read and flush until empty
        let mut received = Vec::new();
        let mut tmp = [0u8; 4096];
        for _ in 0..500 {
            let _ = bridge.poll_events(&mut events, 16);
            match client.read(&mut tmp) {
                Ok(0) => break,
                Ok(n) => received.extend_from_slice(&tmp[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    if bridge.pending_tx_bytes() == 0 {
                        let got_lines = received.iter().filter(|&&b| b == b'\n').count();
                        if got_lines >= sent_count {
                            break;
                        }
                    }
                    std::thread::sleep(std::time::Duration::from_millis(1));
                }
                Err(e) => panic!("unexpected read err: {e}"),
            }
        }
        let all_text = String::from_utf8(received).expect("valid UTF-8 stream");
        let parsed_lines: Vec<_> = all_text
            .lines()
            .map(|l| ContinuityEnvelope::from_ndjson_line(l).expect("intact NDJSON framing"))
            .collect();
        assert_eq!(parsed_lines.len(), sent_count);

        // 3. Reconnect a second wedged client that never reads -> exceeding 64 KiB TX cap drops cleanly!
        drop(client);
        let poll2 = bridge.poll_events(&mut events, 16);
        assert!(poll2.unix_disconnected);
        assert!(!bridge.has_unix_client());

        // UDP fallback resumes cleanly once Unix client is gone!
        udp_cmd_rx.set_nonblocking(false).unwrap();
        udp_cmd_rx
            .set_read_timeout(Some(std::time::Duration::from_millis(500)))
            .unwrap();
        bridge.send_command(3000, ContinuityCommand::RequestKeyframe);
        let n_udp = udp_cmd_rx.recv(&mut udp_buf).unwrap();
        let udp_env =
            ContinuityEnvelope::from_ndjson_line(std::str::from_utf8(&udp_buf[..n_udp]).unwrap())
                .unwrap();
        assert!(matches!(
            udp_env.body,
            ContinuityMessage::Command(ContinuityCommand::RequestKeyframe)
        ));

        let _wedged = UnixStream::connect(&sock_path).unwrap();
        let poll3 = bridge.poll_events(&mut events, 16);
        assert!(poll3.accepted);
        let mut overflowed = false;
        for i in 0..2000u64 {
            if bridge.send_command(
                4000 + i,
                ContinuityCommand::RequestUi {
                    url: format!("maps://overflow/{i:04}/{}", "z".repeat(256)),
                },
            ) {
                overflowed = true;
                break;
            }
        }
        assert!(overflowed, "stalled Unix client must be dropped on >64 KiB TX overflow");
        assert!(!bridge.has_unix_client());

        // 4. Legacy non-Continuity mode sends AcHomePulse ONLY via DaemonDirective (zero Continuity dup)
        let mut legacy = make_subsystems();
        let mut legacy_engine = KodoEngine::new_live();
        legacy.on_video_stream_live(true, 100, &mut legacy_engine, 0.1);
        while legacy.pop_continuity_cmd().is_some() {}
        while legacy.pop_directive().is_some() {}
        legacy.handle_button(CarKey::Home, true, 1_000, &mut legacy_engine, 1.0);
        legacy.handle_button(CarKey::Home, false, 1_100, &mut legacy_engine, 1.1);
        assert_eq!(
            legacy.pop_directive(),
            Some(DaemonDirective::CarPlayHidHome { pressed: true })
        );
        assert_eq!(legacy.pop_continuity_cmd(), None);
        // Issue #23: 100 ms pulse stays held at 50 ms and releases cleanly at >= 100 ms
        let _ = legacy.tick(1_150, &mut legacy_engine, 1.15);
        assert_eq!(legacy.pop_directive(), None);
        let _ = legacy.tick(1_200, &mut legacy_engine, 1.20);
        assert_eq!(
            legacy.pop_directive(),
            Some(DaemonDirective::CarPlayHidHome { pressed: false })
        );

        let _ = std::fs::remove_file(&sock_path);
    }

    #[test]
    fn p0_3_mic_power_lifecycle_call_siri_disconnect_and_modes_callstate_ordering() {
        use greenlight_carplay::{SpeechMode, SpeechState};

        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone 17".into()),
                wireless: true,
            },
            100,
            &mut engine,
            0.1,
        );
        while subsys.pop_vip_tx().is_some() {}

        // 1. Siri speech activates -> mic power turns ON (TLV320 + VIP MSG_MIC_PWR_EN(1))
        let mut siri_snap = subsys.modes.snapshot();
        siri_snap.speech = Some(SpeechState {
            entity: Entity::Controller,
            mode: SpeechMode::Speaking,
        });
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged { snapshot: siri_snap },
            200,
            &mut engine,
            0.2,
        );
        assert!(subsys.audio.hardware().last_mic);
        let m_on = subsys.pop_vip_tx().expect("Siri mic ON");
        assert_eq!(m_on.msg_id, MSG_MIC_PWR_EN);
        assert_eq!(m_on.payload, b"1");
        // P1-2: Siri MUST NOT spawn a phantom green 0:00 phone call timer in live mode!
        assert_eq!(engine.frame().active_call_secs, None);

        // Siri ends -> mic power turns OFF cleanly
        let mut siri_off = subsys.modes.snapshot();
        siri_off.speech = None;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged { snapshot: siri_off },
            300,
            &mut engine,
            0.3,
        );
        assert!(!subsys.audio.hardware().last_mic);
        let m_off = subsys.pop_vip_tx().expect("Siri mic OFF");
        assert_eq!(m_off.msg_id, MSG_MIC_PWR_EN);
        assert_eq!(m_off.payload, b"0");

        // 2. ModesChanged { phone_call: Some } arrives BEFORE CallState(Active); an intervening
        //    CallState(Idle) snapshot MUST NOT clobber Telephony focus or drop mic power!
        let mut call_snap = subsys.modes.snapshot();
        call_snap.phone_call = Some(Entity::Controller);
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged { snapshot: call_snap },
            400,
            &mut engine,
            0.4,
        );
        assert!(subsys.audio.hardware().last_mic);
        assert_eq!(subsys.pop_vip_tx().map(|m| m.payload), Some(b"1".to_vec()));

        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Idle,
                    call_uuid: None,
                    display_name: None,
                    started_mono_ms: None,
                    direction: None,
                    muted: false,
                },
            },
            450,
            &mut engine,
            0.45,
        );
        assert!(subsys.audio.hardware().last_mic);
        assert_eq!(subsys.modes.phone_call_owner(), Some(Entity::Controller));

        // 3. Abrupt CarPlay disconnect mid-call MUST turn OFF mic power & emit MSG_MIC_PWR_EN(0)!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: None,
                wireless: true,
            },
            500,
            &mut engine,
            0.5,
        );
        assert!(!subsys.audio.hardware().last_mic);
        let disc_off = subsys.pop_vip_tx().expect("disconnect mic OFF");
        assert_eq!(disc_off.msg_id, MSG_MIC_PWR_EN);
        assert_eq!(disc_off.payload, b"0");
    }

    #[test]
    fn p0_4_reverse_exit_honors_mode_arbitrator_screen_transfer_during_reverse() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // Connect CarPlay, then user navigates to native Settings
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone 17".into()),
                wireless: true,
            },
            100,
            &mut engine,
            0.1,
        );
        engine.handle_input(KodoInput::GoScreen(Screen::Settings), 0.2);
        subsys.sync_local_screen_owner(Screen::Settings, 200, &mut engine, 0.2);
        assert_eq!(engine.frame().screen, Screen::Settings);

        // Engage hardware Reverse -> FMVSS 111 immediate cut
        subsys.on_reverse_changed(true, 300, &mut engine, 0.3);
        assert_eq!(engine.frame().screen, Screen::Reverse);

        // While in Reverse, an incoming CarPlay phone call arrives (borrows Screen for Controller!)
        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Active,
                    call_uuid: Some("rev-call".into()),
                    display_name: Some("Dispatch".into()),
                    started_mono_ms: Some(400),
                    direction: Some(CallDirection::Incoming),
                    muted: false,
                },
            },
            400,
            &mut engine,
            0.4,
        );
        // Still locked on Reverse during hardware gear engagement!
        assert_eq!(engine.frame().screen, Screen::Reverse);

        // Disengage Reverse -> Kodo lifts lockout BEFORE ModeArbitrator applies FocusCarPlayScreen,
        // landing directly on CarPlay instead of getting stuck on Settings!
        subsys.on_reverse_changed(false, 500, &mut engine, 0.5);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
    }

    #[test]
    fn p0_5_transient_video_pause_preserves_continuity_session_call_timer_and_hud() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone 17".into()),
                wireless: true,
            },
            100,
            &mut engine,
            0.1,
        );
        // SessionState(true) already connected & focused CarPlay -> video_live edge must NOT
        // claim a fresh auto-focus into CarPlay!
        assert!(!subsys.on_video_stream_live(true, 150, &mut engine, 0.15));

        // Start active call + route guidance
        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Active,
                    call_uuid: Some("c1".into()),
                    display_name: Some("Alex".into()),
                    started_mono_ms: Some(200),
                    direction: Some(CallDirection::Outgoing),
                    muted: false,
                },
            },
            200,
            &mut engine,
            0.2,
        );
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Active,
                    maneuver: CarPlayManeuverType::Right,
                    distance_to_maneuver_m: Some(250),
                    distance_units: Some(DistanceUnits::Meters),
                    road_name: Some("E Washington Ave".into()),
                    current_road_name: None,
                    destination_name: None,
                    speed_limit_kph: None,
                    eta_seconds: None,
                },
            },
            300,
            &mut engine,
            0.3,
        );
        let _ = subsys.tick(5_200, &mut engine, 5.2);
        assert_eq!(engine.frame().active_call_secs, Some(5));
        while subsys.pop_hal_cmd().is_some() {}

        // H.264 / VPU stream pauses while backgrounded -> MUST NOT tear down Continuity session!
        subsys.on_video_stream_live(false, 6_000, &mut engine, 6.0);
        assert!(subsys.modes.carplay_connected());
        let _ = subsys.tick(7_200, &mut engine, 7.2);
        assert_eq!(engine.frame().active_call_secs, Some(7));
        assert!(subsys.pop_hal_cmd().is_none());

        // Explicit SessionState(false) tears down cleanly EVEN IF video_live is still true!
        subsys.on_video_stream_live(true, 7_500, &mut engine, 7.5);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: false,
                device_name: None,
                wireless: true,
            },
            8_000,
            &mut engine,
            8.0,
        );
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().active_call_secs, None);
        // Repeated video_live=true with no edge does not spuriously reconnect
        assert!(!subsys.on_video_stream_live(true, 8_100, &mut engine, 8.1));
        assert!(!subsys.modes.carplay_connected());
    }

    #[test]
    fn p1_4_p1_5_p1_6_p2_2_p2_3_audit_regressions() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // P1-5: RouteGuidance syncs Nav audio stream to Kodo and restores Music on cancel
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Active,
                    maneuver: CarPlayManeuverType::Left,
                    distance_to_maneuver_m: Some(200),
                    distance_units: Some(DistanceUnits::Meters),
                    road_name: Some("State St".into()),
                    current_road_name: None,
                    destination_name: None,
                    speed_limit_kph: None,
                    eta_seconds: None,
                },
            },
            100,
            &mut engine,
            0.1,
        );
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Nav);
        subsys.on_continuity_event(
            ContinuityEvent::RouteGuidance {
                guidance: CarPlayRouteGuidance {
                    route_state: CarPlayRouteState::Cancelled,
                    maneuver: CarPlayManeuverType::NoTurn,
                    distance_to_maneuver_m: None,
                    distance_units: None,
                    road_name: None,
                    current_road_name: None,
                    destination_name: None,
                    speed_limit_kph: None,
                    eta_seconds: None,
                },
            },
            200,
            &mut engine,
            0.2,
        );
        assert_eq!(engine.frame().vol_stream, KodoAudioStream::Music);

        // P1-4: Remote transient mainAudio Borrow/Unborrow (without call/speech) pauses & resumes USB
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone 17".into()),
                wireless: true,
            },
            300,
            &mut engine,
            0.3,
        );
        // Native USB owns mainAudio permanently
        subsys.on_kodo_action(KodoAction::UsbSetPlaying(true), 310, &mut engine, 0.31);
        while subsys.pop_directive().is_some() {}

        let mut borrow_snap = subsys.modes.snapshot();
        borrow_snap.main_audio_permanent_owner = Entity::Accessory;
        borrow_snap.main_audio_owner = Entity::Controller;
        borrow_snap.main_audio_borrowed = true;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: borrow_snap.clone(),
            },
            350,
            &mut engine,
            0.35,
        );
        assert_eq!(
            subsys.pop_directive(),
            Some(DaemonDirective::PauseNativeUsbAudio)
        );

        borrow_snap.main_audio_owner = Entity::Accessory;
        borrow_snap.main_audio_borrowed = false;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: borrow_snap,
            },
            400,
            &mut engine,
            0.4,
        );
        assert_eq!(
            subsys.pop_directive(),
            Some(DaemonDirective::ResumeNativeUsbAudio)
        );

        // P2-2: Settings Commander Home options 0, 1, 2 are all distinct (moved to CAT_CARPLAY in #29)
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_CARPLAY,
                row_idx: CARPLAY_ROW_COMMANDER_HOME,
                value: 0,
            },
            450,
            &mut engine,
            0.45,
        );
        assert_eq!(subsys.buttons.config().home_mapping, CommanderHomeMapping::StockMazda);
        assert_eq!(
            subsys.buttons.config().favorites_mapping,
            FavoritesMapping::ToggleCarPlayGreenlight
        );

        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_CARPLAY,
                row_idx: CARPLAY_ROW_COMMANDER_HOME,
                value: 1,
            },
            460,
            &mut engine,
            0.46,
        );
        assert_eq!(subsys.buttons.config().home_mapping, CommanderHomeMapping::StockMazda);
        assert_eq!(
            subsys.buttons.config().favorites_mapping,
            FavoritesMapping::NativeFavorites
        );

        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_CARPLAY,
                row_idx: CARPLAY_ROW_COMMANDER_HOME,
                value: 2,
            },
            470,
            &mut engine,
            0.47,
        );
        assert_eq!(
            subsys.buttons.config().home_mapping,
            CommanderHomeMapping::ShortExitsToGreenlight
        );
        assert_eq!(
            subsys.buttons.config().favorites_mapping,
            FavoritesMapping::NativeFavorites
        );

        // #29 + P2-2: Audio -> Nav Ducking wires straight to AudioDspRouter.nav_duck_db
        // (-8 / -12 Balanced default / -16 / 0 dB)
        assert_eq!(subsys.audio.nav_duck_db(), DEFAULT_NAV_DUCK_DB);
        for (val, expected_db) in [(0, 8u8), (1, 12u8), (2, 16u8), (3, 0u8)] {
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_AUDIO,
                    row_idx: AUDIO_ROW_NAV_DUCKING,
                    value: val,
                },
                475 + val as u64,
                &mut engine,
                0.475,
            );
            assert_eq!(subsys.audio.nav_duck_db(), expected_db);
        }

        // #29: Display -> Timezone updates TimezoneChoice cleanly
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_DISPLAY,
                row_idx: DISPLAY_ROW_TIMEZONE,
                value: 3,
            },
            478,
            &mut engine,
            0.478,
        );
        assert_eq!(subsys.timezone_choice(), TimezoneChoice::Pacific);
        assert_eq!(subsys.timezone(), "America/Los_Angeles");

        // #29: Audio -> Startup Vol Cap updates accessor cleanly
        subsys.on_kodo_action(
            KodoAction::SettingChanged {
                cat_idx: CAT_AUDIO,
                row_idx: AUDIO_ROW_STARTUP_VOL_CAP,
                value: 1,
            },
            479,
            &mut engine,
            0.479,
        );
        assert_eq!(subsys.startup_vol_cap(), Some(14));

        // P2-3: Manual night override ForceDay -> AutoCarSync preserves cached CAN night mode!
        subsys.on_illumination_changed(true, 30, 500, &mut engine, 0.5);
        assert!(!engine.frame().effective_day_mode);
        subsys.set_night_override_pref(NightModeOverride::ForceDay, 510, &mut engine, 0.51);
        assert!(engine.frame().effective_day_mode);
        subsys.set_night_override_pref(NightModeOverride::AutoCarSync, 520, &mut engine, 0.52);
        assert!(
            !engine.frame().effective_day_mode,
            "returning to AutoCarSync must restore cached CAN night mode"
        );

        // P1-6: Stale swallowing_wake_key cleared on fresh press even if previous release bypassed UI
        subsys.set_auto_screen_off_pref(AutoScreenOffTimeout::Sec15, 600, &mut engine);
        let _ = subsys.tick(15_600, &mut engine, 15.6);
        let _ = subsys.tick(16_500, &mut engine, 16.5);
        assert_eq!(
            subsys.handle_button(CarKey::CommanderPush, true, 17_000, &mut engine, 17.0),
            InputWakeDisposition::ConsumedForWake
        );
        // Simulate release going via VIP fast-path (never reaches handle_button); next press clears stale key
        let _ = subsys.tick(17_050, &mut engine, 17.05);
        assert_eq!(
            subsys.handle_button(CarKey::Music, true, 17_100, &mut engine, 17.1),
            InputWakeDisposition::Processed
        );
        assert_eq!(
            subsys.handle_button(CarKey::CommanderPush, false, 17_150, &mut engine, 17.15),
            InputWakeDisposition::Processed
        );
    }

    #[test]
    fn issue22_video_disconnect_750ms_grace_prevents_vpu_reconfigure_bounce() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // Legacy non-Continuity CarPlay video starts -> enters Screen::CarPlay
        assert!(subsys.on_video_stream_live(true, 100, &mut engine, 0.1));
        assert!(subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // User navigates to Home then explicitly re-enters CarPlay (sets user_navigated_from_boot)
        engine.handle_input(KodoInput::GoScreen(Screen::Home), 0.5);
        subsys.sync_local_screen_owner(Screen::Home, 500, &mut engine, 0.5);
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        subsys.sync_local_screen_owner(Screen::CarPlay, 1_000, &mut engine, 1.0);
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // Simulate CODA960_VPU_RECONFIGURE_ON_SPS_CHANGE (~100 ms VideoEvent::Stopped blip!)
        subsys.on_video_stream_live(false, 1_020, &mut engine, 1.02);
        let _ = subsys.tick(1_120, &mut engine, 1.12);
        assert!(
            subsys.modes.carplay_connected(),
            "100 ms VPU reconfigure MUST NOT disconnect CarPlay"
        );
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "100 ms VPU reconfigure MUST NOT bounce CarPlay back to Home"
        );

        // VPU finishes re-registering DMABUFs -> grace window cancels cleanly (already connected, no spurious auto-focus!)
        assert!(!subsys.on_video_stream_live(true, 1_140, &mut engine, 1.14));
        let _ = subsys.tick(3_000, &mut engine, 3.0);
        assert!(subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // Genuine CarPlay unplug (video stays down >= 750 ms) disconnects cleanly after grace window
        subsys.on_video_stream_live(false, 4_000, &mut engine, 4.0);
        let _ = subsys.tick(4_749, &mut engine, 4.749);
        assert!(subsys.modes.carplay_connected());
        let _ = subsys.tick(4_750, &mut engine, 4.750);
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Home);
    }

    #[test]
    fn real_silicon_focus_carplay_sends_request_ui_and_blocks_30hz_mode_oscillation() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // 1. Connect CarPlay & receive initial Controller screen ownership snapshot
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alex's iPhone".into()),
                wireless: true,
            },
            100,
            &mut engine,
            0.1,
        );
        let mut ctrl_snap = subsys.modes.snapshot();
        ctrl_snap.carplay_connected = true;
        ctrl_snap.screen_owner = Entity::Controller;
        ctrl_snap.screen_permanent_owner = Entity::Controller;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ctrl_snap.clone(),
            },
            150,
            &mut engine,
            0.15,
        );
        while subsys.pop_continuity_cmd().is_some() {}

        // 2. Driver taps Mazda OEM Return Icon -> remote Controller -> Accessory edge exits to Home!
        let mut acc_snap = ctrl_snap.clone();
        acc_snap.screen_owner = Entity::Accessory;
        acc_snap.screen_permanent_owner = Entity::Accessory;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: acc_snap.clone(),
            },
            500,
            &mut engine,
            0.5,
        );
        assert_eq!(engine.frame().screen, Screen::Home);
        // Remote return MUST NOT echo a redundant ChangeModes back to iPhone!
        assert_eq!(subsys.pop_continuity_cmd(), None);

        // 3. Driver taps CarPlay on Kodo Home (FocusCarPlay) -> MUST send BOTH ChangeModes(Take(Controller))
        //    AND RequestUi { url: "" }, and ignore stale in-flight AccessoryHas snapshots!
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        subsys.on_kodo_action(
            KodoAction::FocusCarPlay {
                deep_link_maps: false,
            },
            1_000,
            &mut engine,
            1.0,
        );
        let mut cmds = Vec::new();
        while let Some(c) = subsys.pop_continuity_cmd() {
            cmds.push(c);
        }
        assert!(cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::ChangeModes { .. })));
        assert!(cmds
            .iter()
            .any(|c| matches!(c, ContinuityCommand::RequestUi { url } if url.is_empty())));

        // 17 ms later, stale in-flight ModesChanged(Accessory) arrives -> MUST NOT bounce to Home!
        for dt in [17u64, 50, 120, 400] {
            subsys.on_continuity_event(
                ContinuityEvent::ModesChanged {
                    snapshot: acc_snap.clone(),
                },
                1_000 + dt,
                &mut engine,
                (1_000 + dt) as f64 / 1000.0,
            );
            assert_eq!(
                engine.frame().screen,
                Screen::CarPlay,
                "stale Accessory snapshot at +{dt} ms MUST NOT bounce CarPlay back to Home"
            );
            assert_eq!(
                subsys.pop_continuity_cmd(),
                None,
                "stale Accessory snapshot MUST NOT spark 30 Hz Take/Untake oscillation"
            );
        }

        // 4. iPhone confirms ModesChanged(Controller) -> grace clears IMMEDIATELY so a Mazda OEM
        //    Return Icon tap even 100 ms later exits cleanly back to Home!
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ctrl_snap.clone(),
            },
            1_450,
            &mut engine,
            1.45,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: acc_snap.clone(),
            },
            1_550,
            &mut engine,
            1.55,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::Home,
            "Mazda OEM Return Icon after Controller confirmation must exit to Home immediately"
        );
        assert_eq!(subsys.pop_continuity_cmd(), None);

        // 5. Reverse -> Off -> glctl/sync_local_screen_owner(CarPlay) sends RequestUi + resists stale Accessory!
        subsys.on_reverse_changed(true, 2_000, &mut engine, 2.0);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        subsys.on_reverse_changed(false, 2_500, &mut engine, 2.5);
        assert_eq!(engine.frame().screen, Screen::Home);
        while subsys.pop_continuity_cmd().is_some() {}

        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 2.6);
        subsys.sync_local_screen_owner(Screen::CarPlay, 2_600, &mut engine, 2.6);
        let mut cmds2 = Vec::new();
        while let Some(c) = subsys.pop_continuity_cmd() {
            cmds2.push(c);
        }
        assert!(cmds2
            .iter()
            .any(|c| matches!(c, ContinuityCommand::RequestUi { url } if url.is_empty())));
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: acc_snap,
            },
            2_620,
            &mut engine,
            2.62,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // 6. Video stream resume while user intentionally stays on Home/Settings never auto-focuses CarPlay!
        engine.handle_input(KodoInput::GoScreen(Screen::Settings), 3.0);
        subsys.sync_local_screen_owner(Screen::Settings, 3_000, &mut engine, 3.0);
        assert!(!subsys.on_video_stream_live(false, 3_100, &mut engine, 3.1));
        assert!(!subsys.on_video_stream_live(true, 3_200, &mut engine, 3.2));
        assert_eq!(engine.frame().screen, Screen::Settings);
    }

    #[test]
    fn p0_4_and_p1_3_action_feedback_loop_preserves_call_borrow_maps_deeplink_oem_return_and_bt_coex() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // Helper mirroring supervisor.rs:2084-2088: drains KodoEngine actions right back into DaemonSubsystems!
        let pump_actions = |subsys: &mut DaemonSubsystems<MockAudioHardware, MockBacklightSink>,
                            engine: &mut KodoEngine,
                            now_ms: u64,
                            now_s: f64| {
            let actions: Vec<KodoAction> = engine.drain_actions().collect();
            for act in actions {
                subsys.on_kodo_action(act, now_ms, engine, now_s);
            }
        };

        // 1. P1-3: Legacy video-only connect MUST emit CarPlaySessionUpdated so BT discoverability stops!
        assert!(subsys.on_video_stream_live(true, 100, &mut engine, 0.1));
        pump_actions(&mut subsys, &mut engine, 100, 0.1);
        let mut saw_session_upd = false;
        while let Some(dir) = subsys.pop_directive() {
            if matches!(
                dir,
                DaemonDirective::CarPlaySessionUpdated {
                    connected: true,
                    device_name: None
                }
            ) {
                saw_session_upd = true;
            }
        }
        assert!(
            saw_session_upd,
            "legacy video-only CarPlay connect must notify PairingController to kill BT discoverability"
        );
        while subsys.pop_continuity_cmd().is_some() {}

        // 2. Establish Continuity session + Controller snapshot, then simulate Mazda OEM Return Icon!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alex's iPhone".into()),
                wireless: true,
            },
            150,
            &mut engine,
            0.15,
        );
        let mut ctrl_snap = subsys.modes.snapshot();
        ctrl_snap.carplay_connected = true;
        ctrl_snap.screen_owner = Entity::Controller;
        ctrl_snap.screen_permanent_owner = Entity::Controller;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ctrl_snap.clone(),
            },
            200,
            &mut engine,
            0.2,
        );
        pump_actions(&mut subsys, &mut engine, 200, 0.2);
        while subsys.pop_continuity_cmd().is_some() {}
        while subsys.pop_directive().is_some() {}

        // P0-4(2): Mazda OEM Return Icon (ModesChanged(Accessory)) + action feedback MUST emit ZERO ChangeModes!
        let mut acc_snap = ctrl_snap.clone();
        acc_snap.screen_owner = Entity::Accessory;
        acc_snap.screen_permanent_owner = Entity::Accessory;
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: acc_snap.clone(),
            },
            500,
            &mut engine,
            0.5,
        );
        pump_actions(&mut subsys, &mut engine, 500, 0.5);
        assert_eq!(engine.frame().screen, Screen::Home);
        assert_eq!(
            subsys.pop_continuity_cmd(),
            None,
            "remote OEM Return Icon must NOT echo ChangeModes(Take(Accessory))"
        );

        // 3. P0-4(1): User plays native USB audio on Home; incoming CarPlay Call borrows Screen & Audio!
        subsys.on_kodo_action(KodoAction::UsbSetPlaying(true), 600, &mut engine, 0.6);
        pump_actions(&mut subsys, &mut engine, 600, 0.6);
        while subsys.pop_continuity_cmd().is_some() {}
        while subsys.pop_directive().is_some() {}

        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Active,
                    call_uuid: Some("borrow-call".into()),
                    display_name: Some("Alex".into()),
                    started_mono_ms: Some(700),
                    direction: Some(CallDirection::Incoming),
                    muted: false,
                },
            },
            700,
            &mut engine,
            0.7,
        );
        pump_actions(&mut subsys, &mut engine, 700, 0.7);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(
            subsys.modes.screen_permanent_owner(),
            Entity::Accessory,
            "transient Call borrow MUST NOT overwrite permanent_owner to Controller!"
        );
        let mut dirs = Vec::new();
        while let Some(d) = subsys.pop_directive() {
            dirs.push(d);
        }
        assert!(dirs.contains(&DaemonDirective::PauseNativeUsbAudio));
        assert!(
            !dirs.contains(&DaemonDirective::StopNativeUsbAudio),
            "transient Call borrow MUST pause (not permanently stop) native USB audio!"
        );
        while subsys.pop_continuity_cmd().is_some() {}

        // Hanging up restores Home & resumes USB audio cleanly!
        subsys.on_continuity_event(
            ContinuityEvent::CallState {
                call: CarPlayCallState {
                    status: CallStatus::Idle,
                    call_uuid: None,
                    display_name: None,
                    started_mono_ms: None,
                    direction: None,
                    muted: false,
                },
            },
            1_200,
            &mut engine,
            1.2,
        );
        pump_actions(&mut subsys, &mut engine, 1_200, 1.2);
        assert_eq!(engine.frame().screen, Screen::Home);
        let mut end_dirs = Vec::new();
        while let Some(d) = subsys.pop_directive() {
            end_dirs.push(d);
        }
        assert!(end_dirs.contains(&DaemonDirective::ResumeNativeUsbAudio));
        while subsys.pop_continuity_cmd().is_some() {}

        // 4. P0-4(3): Nav hard key sends RequestUi("maps:") and action feedback NEVER clobbers with RequestUi("")!
        subsys.handle_button(CarKey::Nav, true, 2_000, &mut engine, 2.0);
        pump_actions(&mut subsys, &mut engine, 2_000, 2.0);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        let mut nav_urls = Vec::new();
        while let Some(c) = subsys.pop_continuity_cmd() {
            if let ContinuityCommand::RequestUi { url } = c {
                nav_urls.push(url);
            }
        }
        assert_eq!(
            nav_urls,
            vec!["maps:".to_string()],
            "Nav hard key RequestUi(\"maps:\") must NOT be clobbered by a trailing RequestUi(\"\")"
        );
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn uart5_rds_reader_uses_rs485_tds_port_b500000_and_exits_cleanly_on_eof() {
        use greenlight_hal_mazda_gen1::tuner::linux::Rs485TdsPort;
        use greenlight_hal_mazda_gen1::tuner::RS485_BAUD;

        let path = format!("/tmp/gl_uart5_rds_test_{}.bin", std::process::id());
        let sim = BenchRdsSimulator::new();
        let bytes = sim.generate_jcitds_bytes(89_900, 0);
        std::fs::write(&path, &bytes).unwrap();

        let port = Rs485TdsPort::open(&path).expect("Rs485TdsPort::open");
        assert_eq!(port.baud(), RS485_BAUD);

        let (tx, rx) = std::sync::mpsc::sync_channel::<Vec<u8>>(32);
        let handle = std::thread::spawn(move || {
            linux_adapters::run_uart5_rds_reader_loop(port, tx);
        });

        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();
        let _ = subsys.tuner.tune(TunerBand::Fm, 89_900);
        while let Ok(chunk) = rx.recv() {
            subsys.on_rs485_rds_bytes(&chunk, &mut engine);
        }
        handle.join().expect("reader thread exits cleanly on EOF");
        let rds = engine.live_rds().expect("live RDS decoded from Rs485TdsPort");
        assert_eq!(rds.ps.as_str(), "WORT");

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn issue26_bench_gps_is_disabled_by_default_and_strictly_opt_in() {
        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();

        // Production default: bench GPS MUST be OFF (never teleport real cars to Madison!)
        subsys.set_bench_gps_opt_in(false, 1_796_495_445_000);
        assert!(!subsys.bench_gps_enabled());

        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: true,
                mask: NmeaSentenceMask::iap2_standard(),
            },
            100,
            &mut engine,
            0.1,
        );
        let _ = subsys.tick(1_500, &mut engine, 1.5);
        let mut sent_loc = 0;
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            if matches!(cmd, ContinuityCommand::SendLocation { .. }) {
                sent_loc += 1;
            }
        }
        assert_eq!(
            sent_loc, 0,
            "default in-car mode must emit ZERO mock Madison GPS updates"
        );

        // Explicit GREENLIGHT_BENCH_GPS=1 opt-in: emits valid 1 Hz NMEA sentences when active
        subsys.set_bench_gps_opt_in(true, 1_796_495_445_000);
        assert!(subsys.bench_gps_enabled());
        let _ = subsys.tick(2_000, &mut engine, 2.0);
        let mut got_nmea = Vec::new();
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            if let ContinuityCommand::SendLocation { nmea_sentences, .. } = cmd {
                got_nmea = nmea_sentences;
            }
        }
        assert_eq!(got_nmea.len(), 3, "expected $GPGGA, $GPRMC, $GPHDT bundle");
        assert!(got_nmea[0].starts_with("$GPGGA,"));

        // StopLocationInformation stops emissions immediately
        subsys.on_continuity_event(
            ContinuityEvent::LocationControl {
                active: false,
                mask: NmeaSentenceMask::iap2_standard(),
            },
            2_500,
            &mut engine,
            2.5,
        );
        let _ = subsys.tick(4_000, &mut engine, 4.0);
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            assert!(
                !matches!(cmd, ContinuityCommand::SendLocation { .. }),
                "LocationControl(active=false) must stop bench GPS updates"
            );
        }
    }

    #[test]
    fn issue27_full_settings_hydration_debounced_volume_presets_pairings_and_in_memory_fallback() {
        use crate::persistence::{PersistRuntime, PersistRuntimeConfig};
        use greenlight_kodo::state::SettingKind;
        use greenlight_persist::{
            AutoScreenOff, IlluminationMode, PairedController, VaultBinding,
        };
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::time::Duration;

        static SEQ: AtomicU64 = AtomicU64::new(1);
        let n = SEQ.fetch_add(1, Ordering::Relaxed);
        let root = std::env::temp_dir().join(format!("gl-subsys-persist-{}-{n}", std::process::id()));
        let data_dir = root.join("data");
        let bt_dir = root.join("bt");
        let cp_dir = root.join("cp");
        std::fs::create_dir_all(&data_dir).unwrap();
        std::fs::create_dir_all(&bt_dir).unwrap();
        std::fs::create_dir_all(&cp_dir).unwrap();
        std::fs::write(bt_dir.join("bonded"), b"BT-KEY").unwrap();
        std::fs::write(cp_dir.join("hap"), b"CP-KEY").unwrap();

        let mut cfg = PersistRuntimeConfig::for_explicit_dir(&data_dir);
        cfg.persist = cfg
            .persist
            .with_vault(VaultBinding::bluez(&bt_dir))
            .with_vault(VaultBinding::carplay_homekit(&cp_dir));
        cfg.debounce = Duration::from_millis(30);

        // Session 1: mutate ALL 10 preferences + pairing through DaemonSubsystems & KodoActions
        {
            let rt = PersistRuntime::start_native(cfg.clone());
            let mut subsys = make_subsystems().with_persistence(Arc::clone(&rt));
            let mut engine = KodoEngine::new_live();
            subsys.init(0);

            // Illumination = Night, Night Trim = -2, Auto Screen-Off = 30s, Wake for Nav = false
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_DISPLAY,
                    row_idx: DISPLAY_ROW_ILLUMINATION,
                    value: 1,
                },
                10,
                &mut engine,
                0.01,
            );
            subsys.on_kodo_action(KodoAction::SetNightTrim(-2), 20, &mut engine, 0.02);
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_DISPLAY,
                    row_idx: DISPLAY_ROW_AUTO_SCREEN_OFF,
                    value: 2,
                },
                30,
                &mut engine,
                0.03,
            );
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_DISPLAY,
                    row_idx: DISPLAY_ROW_WAKE_FOR_NAV,
                    value: 0,
                },
                40,
                &mut engine,
                0.04,
            );
            // Commander Home = Short Home (2), Reverse Guides = false, Time Format = 24h, Timezone = LA
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_CARPLAY,
                    row_idx: CARPLAY_ROW_COMMANDER_HOME,
                    value: 2,
                },
                50,
                &mut engine,
                0.05,
            );
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_SYSTEM,
                    row_idx: SYSTEM_ROW_REVERSE_GUIDES,
                    value: 0,
                },
                60,
                &mut engine,
                0.06,
            );
            subsys.on_kodo_action(
                KodoAction::SettingChanged {
                    cat_idx: CAT_DISPLAY,
                    row_idx: DISPLAY_ROW_TIME_FORMAT,
                    value: 1,
                },
                70,
                &mut engine,
                0.07,
            );
            subsys.set_timezone_pref("America/Los_Angeles");

            // FM Preset + Tuned Frequency + Debounced Volume
            assert!(subsys.save_tuner_preset(
                0,
                TunerBand::Fm,
                93_100,
                Some("KCBS".into()),
            ));
            subsys.on_kodo_action(KodoAction::SetFmFrequencyKhz(93_100), 80, &mut engine, 0.08);
            subsys.on_volume_delta(6, 90, &mut engine, 0.09);

            // CarPlay Pairing + Unpair last device -> clear_vault!
            subsys
                .record_carplay_pairing(PairedController {
                    controller_id: "phone-a".into(),
                    ltpk_hex: "cc".repeat(32),
                    device_name: Some("iPhone 17".into()),
                    bt_mac: None,
                    is_admin: true,
                    paired_epoch_s: 1_765_000_000,
                    last_seen_epoch_s: 1_765_000_000,
                })
                .unwrap();
            assert!(rt.wait_until_synced(Duration::from_secs(2)));
            assert!(subsys.remove_carplay_pairing("phone-a"));
            subsys.on_bluetooth_bond_change(0);
            assert!(rt.wait_until_synced(Duration::from_secs(2)));
        }

        // Session 2 (cold reboot): load from GL_DATA and hydrate fresh KodoEngine + DaemonSubsystems!
        {
            let rt2 = PersistRuntime::start_native(cfg);
            let loaded = rt2.settings_snapshot();
            assert_eq!(loaded.display.illumination_mode, IlluminationMode::Night);
            assert_eq!(loaded.display.auto_screen_off, AutoScreenOff::Sec30);
            assert!(!loaded.display.wake_for_nav_guidance);
            assert!(!loaded.display.reverse_guides);
            assert!(loaded.display.time_format_24h);
            assert_eq!(loaded.display.timezone, "America/Los_Angeles");
            assert_eq!(loaded.tuner.last_freq_khz, 93_100);
            assert_eq!(loaded.tuner.preset(0).map(|p| p.freq_khz), Some(93_100));

            let mut subsys2 = make_subsystems().with_persistence(Arc::clone(&rt2));
            let mut engine2 = KodoEngine::new_live();
            subsys2.init(0);
            subsys2.hydrate_from_settings(&loaded, 0, &mut engine2, 0.0);

            // Verify KodoEngine + DaemonSubsystems reflect EVERY hydrated setting!
            assert_eq!(subsys2.timezone(), "America/Los_Angeles");
            assert!(!engine2.frame().reverse_guides_on);
            assert!(engine2.frame().is_24h);
            assert!((engine2.frame().tuned_freq - 93.1).abs() < 0.01);
            assert_eq!(subsys2.tuner.freq_khz(), 93_100);
            assert_eq!(subsys2.tuner.presets()[0].freq_khz, 93_100);
            // P2-6: Removing a preset updates in-memory `FmTunerController` AND persisted settings
            let presets_before = subsys2.tuner.presets().len();
            assert!(subsys2.remove_tuner_preset(0));
            assert_eq!(subsys2.tuner.presets().len(), presets_before - 1);
            assert!(rt2.wait_until_synced(Duration::from_secs(2)));
            assert!(rt2.settings_snapshot().tuner.preset(0).is_none());
            assert_eq!(
                subsys2.backlight.config().auto_screen_off,
                AutoScreenOffTimeout::Sec30
            );
            assert!(!subsys2.backlight.config().wake_for_nav);
            assert_eq!(
                subsys2.buttons.config().home_mapping,
                CommanderHomeMapping::ShortExitsToGreenlight
            );
            assert_eq!(
                subsys2.audio.stream_volume(HalAudioStream::Media),
                loaded.audio.media_volume
            );
            assert!(matches!(
                engine2.settings_cats()[CAT_DISPLAY].rows[DISPLAY_ROW_NIGHT_TRIM].kind,
                SettingKind::Slider { val: -2, .. }
            ));

            // ACC OFF quiesce must NEVER interfere with 0 ms FMVSS 111 Reverse preemption!
            assert!(rt2.trigger_acc_off_quiesce());
            subsys2.on_reverse_changed(true, 100, &mut engine2, 0.1);
            assert_eq!(engine2.frame().screen, Screen::Reverse);
            assert!(subsys2.backlight_state().hardware_level >= REVERSE_MIN_BRIGHTNESS);
            assert!(rt2.trigger_acc_on_resume());
            assert!(rt2.wait_until_synced(Duration::from_secs(2)));
        }

        // Graceful StorageMode::InMemory fallback (bench/sim without SD p4)
        {
            let rt_mem = PersistRuntime::start_native(PersistRuntimeConfig::in_memory());
            assert!(!rt_mem.storage_mode().is_persistent());
            let mut subsys_mem = make_subsystems().with_persistence(Arc::clone(&rt_mem));
            let mut engine_mem = KodoEngine::new_live();
            subsys_mem.init(0);
            subsys_mem.hydrate_from_settings(&rt_mem.settings_snapshot(), 0, &mut engine_mem, 0.0);
            subsys_mem.set_timezone_pref("UTC");
            assert!(rt_mem.trigger_acc_off_quiesce());
            assert!(rt_mem.trigger_acc_on_resume());
            assert!(rt_mem.wait_until_synced(Duration::from_secs(2)));
            assert_eq!(rt_mem.settings_snapshot().display.timezone, "UTC");
        }

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn issue_24_native_maps_nav_key_tbt_arbitration_and_0ms_reverse_override() {
        use greenlight_hal::{HudManeuver, ResourceOwner, WakeReason};
        use greenlight_kodo::state::HOME_STOP_MAPS;
        use greenlight_maps::{GuidanceState, GuidanceUpdate, NavWakeKind, WakeForNavTrigger};

        fn pump<A: AudioHardware, B: BacklightSink>(
            subsys: &mut DaemonSubsystems<A, B>,
            engine: &mut KodoEngine,
            now_ms: u64,
            now_s: f64,
        ) {
            let actions: Vec<_> = engine.drain_actions().collect();
            for action in actions {
                subsys.on_kodo_action(action, now_ms, engine, now_s);
            }
        }

        let mut subsys = make_subsystems();
        let mut engine = KodoEngine::new_live();
        subsys.init(0);
        let _ = engine.step(1.0, 1.0);

        // 1. CarPlay disconnected -> physical Nav opens Native Offline Maps directly!
        subsys.handle_button(CarKey::Nav, true, 100, &mut engine, 1.1);
        pump(&mut subsys, &mut engine, 100, 1.1);
        assert_eq!(engine.frame().screen, Screen::Maps);
        assert_eq!(engine.frame().home_idx, HOME_STOP_MAPS);

        // 2. Connect CarPlay (idle TBT) -> physical Nav routes to CarPlay Maps ("maps:")
        subsys.on_carplay_connected(true, 200, &mut engine, 1.2);
        pump(&mut subsys, &mut engine, 200, 1.2);
        while subsys.pop_continuity_cmd().is_some() {}

        engine.handle_input(KodoInput::GoScreen(Screen::Home), 1.3);
        subsys.sync_local_screen_owner(Screen::Home, 300, &mut engine, 1.3);
        while subsys.pop_continuity_cmd().is_some() {}

        subsys.handle_button(CarKey::Nav, true, 400, &mut engine, 1.4);
        pump(&mut subsys, &mut engine, 400, 1.4);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        let mut saw_maps_url = false;
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            if let ContinuityCommand::RequestUi { url } = cmd
                && url == "maps:"
            {
                saw_maps_url = true;
            }
        }
        assert!(
            saw_maps_url,
            "Nav key with CarPlay connected and idle native TBT must deep-link maps:"
        );

        // 3. Native Offline Maps claims active turn-by-turn guidance -> claims ModeArbitrator
        //    Accessory turnByTurn ownership AND wakes a dark screen via #1 WakeTrigger!
        let active_update = GuidanceUpdate {
            state: GuidanceState::Navigating,
            tbt_owner: ResourceOwner::Native,
            current_step_index: 0,
            maneuver: Some(HudManeuver::Left),
            road_name: Some("E Washington Ave".into()),
            distance_to_maneuver_m: 150,
            remaining_distance_m: 1_900,
            eta_seconds: 240,
            cross_track_error_m: 1.5,
            hud_command: None,
            wake_trigger: Some(WakeForNavTrigger {
                reason: WakeReason::NavigationManeuver,
                kind: NavWakeKind::ApproachThreshold { threshold_m: 150 },
                maneuver: HudManeuver::Left,
                distance_m: 150,
                road_name: Some("E Washington Ave".into()),
            }),
        };
        subsys.on_native_nav_guidance(&active_update, 500);
        assert!(!subsys.is_carplay_tbt_active());

        // While Native Offline Maps owns turnByTurn (even inside CarPlay!), Nav returns straight to Screen::Maps!
        subsys.handle_button(CarKey::Nav, true, 600, &mut engine, 1.6);
        pump(&mut subsys, &mut engine, 600, 1.6);
        assert_eq!(
            engine.frame().screen,
            Screen::Maps,
            "Nav key must return to Native Offline Maps while Native owns turnByTurn"
        );

        // 4. Hardware Reverse preempts Screen::Maps in 0 ms and restores Screen::Maps on exit!
        subsys.on_reverse_changed(true, 700, &mut engine, 1.7);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        assert_eq!(engine.frame().rev_w, 1.0);
        subsys.handle_button(CarKey::Nav, true, 750, &mut engine, 1.75);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        subsys.on_reverse_changed(false, 800, &mut engine, 1.8);
        assert_eq!(engine.frame().screen, Screen::Maps);
        assert_eq!(engine.frame().rev_w, 0.0);

        // 5. P1-3: Cancelling/clearing native route releases ModeArbitrator Accessory turnByTurn
        //    and sends ChangeModes(None) + ClearHud so physical Nav stops hijacking out of CarPlay!
        while subsys.pop_continuity_cmd().is_some() {}
        while subsys.pop_hal_cmd().is_some() {}
        subsys.on_native_nav_cancelled(Some(CarCommand::Hud(greenlight_hal::HudCommand::ClearHud)));
        let mut saw_mode_release = false;
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            if matches!(cmd, ContinuityCommand::ChangeModes { .. }) {
                saw_mode_release = true;
            }
        }
        assert!(
            saw_mode_release,
            "on_native_nav_cancelled must emit ChangeModes releasing Accessory turnByTurn"
        );
        assert!(
            matches!(
                subsys.pop_hal_cmd(),
                Some(CarCommand::Hud(greenlight_hal::HudCommand::ClearHud))
            ),
            "on_native_nav_cancelled must forward HudCommand::ClearHud to HAL outbox"
        );
        subsys.handle_button(CarKey::Nav, true, 1_000, &mut engine, 2.0);
        pump(&mut subsys, &mut engine, 1_000, 2.0);
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "After native route cancel, Nav key must resume routing to CarPlay Maps"
        );

        // 6. P1-2: Display -> Wake for Nav = Off must prevent native nav wake_trigger from waking a sleeping night screen!
        subsys.on_illumination_changed(true, 100, 2_000, &mut engine, 3.0);
        let mut bl_cfg = subsys.backlight.config();
        bl_cfg.auto_screen_off = AutoScreenOffTimeout::Sec15;
        bl_cfg.wake_for_nav = false;
        subsys.backlight.set_config(bl_cfg, 2_000).unwrap();
        // Complete Day->Night ramp, then enter & complete 2-stage 800 ms auto-screen-off fade
        let _ = subsys.tick(2_500, &mut engine, 3.5);
        let _ = subsys.tick(17_100, &mut engine, 18.1);
        let _ = subsys.tick(18_200, &mut engine, 19.2);
        assert_eq!(
            subsys.backlight_state().hardware_level,
            0,
            "night auto-screen-off should have slept backlight before P1-2 check"
        );
        subsys.on_native_nav_guidance(&active_update, 19_000);
        assert_eq!(
            subsys.backlight_state().hardware_level,
            0,
            "P1-2: Wake for Nav = Off must NOT wake sleeping night screen on native nav maneuver"
        );
        // Re-enable Wake for Nav and let display re-sleep if needed -> same maneuver now wakes the screen cleanly!
        let mut bl_cfg2 = subsys.backlight.config();
        bl_cfg2.wake_for_nav = true;
        subsys.backlight.set_config(bl_cfg2, 20_000).unwrap();
        let _ = subsys.tick(35_100, &mut engine, 36.1);
        let _ = subsys.tick(36_200, &mut engine, 37.2);
        assert_eq!(subsys.backlight_state().hardware_level, 0);
        subsys.on_native_nav_guidance(&active_update, 37_000);
        assert!(
            subsys.backlight_state().hardware_level > 0,
            "Wake for Nav = On must wake sleeping night screen on native nav maneuver"
        );
    }
}
