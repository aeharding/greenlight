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

use greenlight_carplay::modes::ResourceTransfer;
use greenlight_carplay::{
    ButtonRouter, ButtonRouterConfig, CallTimerTracker, CarPlayHidAction, CarPlayRouteGuidance,
    CarPlayUiUrl, CommanderHomeMapping, ContinuityCommand, ContinuityEvent, Entity,
    FavoritesMapping, ModeArbitrator, ModeChangeRequest, ModeEffect, ModeStateSnapshot,
    ModeTransferType, NativeDestination, NightModeOverride, NightModeSync, OemIconSet,
    ResourceConstraint, ResourceKind, RouteAction,
};
use greenlight_hal::{
    AudioStream as HalAudioStream, AutoScreenOffTimeout, BacklightState, CarCommand, CarKey,
    DisplayCommand, HalError, HudCommand, TunerBand, VehicleEvent,
};
use greenlight_hal_mazda_gen1::audio::{AudioDspRouter, AudioHardware, VOLUME_MAX};
use greenlight_hal_mazda_gen1::backlight::{
    BacklightSink, DayNightBacklightController, WakeOutcome, WakeTrigger,
};
use greenlight_hal_mazda_gen1::tuner::{BenchRdsSimulator, FmTunerController};
use greenlight_hal_mazda_gen1::vip::{VipMessage, MSG_MIC_PWR_EN};
use greenlight_kodo::state::{
    AudioSource, AudioStream as KodoAudioStream, HardKey, KodoAction, KodoEngine, KodoInput,
    Screen, DISPLAY_ROW_AUTO_SCREEN_OFF, DISPLAY_ROW_ILLUMINATION, DISPLAY_ROW_NIGHT_TRIM,
    DISPLAY_ROW_WAKE_FOR_NAV, VEHICLE_ROW_COMMANDER_HOME,
};
use std::collections::VecDeque;
use std::path::Path;

/// Mechanical switch debounce window for Commander/SWC presses (40 ms).
pub const BUTTON_DEBOUNCE_MS: u64 = 40;
/// Non-blocking CarPlay HID `AC Home` pulse width (45 ms).
pub const AC_HOME_PULSE_MS: u64 = 45;
/// Maximum Favorites press duration treated as short toggle (long >= 1500 ms is FlightRecorder bookmark).
pub const FAVORITES_SHORT_MAX_MS: u64 = 1_400;
/// Upcoming maneuver distance threshold (m) for Issue #1 `wake_for_nav`.
pub const DEFAULT_NAV_WAKE_THRESHOLD_M: u32 = 500;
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
    last_kodo_scrim_u8: u8,
    bench_rds_sim: Option<BenchRdsSimulator>,
    last_sim_rds_ms: u64,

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
        Self {
            backlight: DayNightBacklightController::new(backlight_sink),
            audio: AudioDspRouter::new(audio_hw),
            tuner: FmTunerController::with_bench_presets(),
            modes: ModeArbitrator::new(),
            buttons: ButtonRouter::new(button_cfg),
            // Default car state is day=false (night=true) until VIP 0x00e0 arrives, matching Kodo Obsidian default
            night_sync: NightModeSync::new(true),
            call_timer: CallTimerTracker::new(),
            oem_icons,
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
            last_kodo_scrim_u8: 0,
            bench_rds_sim: if sim_rds {
                Some(BenchRdsSimulator::new())
            } else {
                None
            },
            last_sim_rds_ms: 0,
            continuity_outbox: VecDeque::with_capacity(16),
            hal_outbox: VecDeque::with_capacity(16),
            vip_tx_outbox: VecDeque::with_capacity(8),
            directives: VecDeque::with_capacity(16),
        }
    }

    /// Initialize codec routing + initial hardware backlight state once at startup.
    pub fn init(&mut self, now_ms: u64) {
        if let Err(e) = self.audio.init(now_ms) {
            eprintln!("GREENLIGHT_AUDIO_INIT_WARN: {e}");
        }
        // Align initial night_sync with backlight default (day mode until VIP 0x00e0 says night)
        let _ = self.night_sync.on_vehicle_event(&VehicleEvent::IlluminationChanged {
            night_mode: self.backlight.is_night_mode(),
            dimmer_level: if self.backlight.is_night_mode() { 30 } else { 100 },
        });
    }

    pub fn is_display_sleeping_or_fading(&self) -> bool {
        self.backlight.is_sleeping_or_fading()
    }

    pub fn backlight_state(&self) -> BacklightState {
        self.backlight.state()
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
        let effects = self.modes.set_reverse_engaged(engaged);
        self.apply_mode_effects(&effects, now_ms, engine, now_s);
        engine.handle_input(KodoInput::ReverseChanged { engaged }, now_s);
    }

    /// Handle CarPlay connectivity change (from either `video_ipc`/`projection_shm` or Continuity IPC).
    pub fn on_carplay_connected(
        &mut self,
        connected: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if connected == self.modes.carplay_connected() {
            return;
        }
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
                let eff = self
                    .modes
                    .take_resource(ResourceKind::Screen, Entity::Controller);
                self.apply_mode_effects(&eff, now_ms, engine, now_s);
            }
        } else {
            let effects = self.modes.on_carplay_disconnected();
            self.night_sync.on_carplay_disconnected();
            self.call_timer.clear();
            self.sync_call_state_effects(now_ms, engine, now_s);
            if self.last_nav_focus {
                self.last_nav_focus = false;
                let _ = self.backlight.set_nav_maneuver_active(false, now_ms);
                let _ = self.audio.release_focus(HalAudioStream::Navigation, now_ms);
            }
            if self.last_speech_focus {
                self.last_speech_focus = false;
                let _ = self.audio.release_focus(HalAudioStream::Voice, now_ms);
            }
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
            let effects = self.modes.take_resource(ResourceKind::Screen, target);
            // Only forward SendModeChange — local screen is already on `screen`
            for eff in effects {
                if let ModeEffect::SendModeChange(req) = eff {
                    self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                }
            }
            let _ = (now_ms, engine, now_s);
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
        self.push_continuity(ContinuityCommand::SetNightMode {
            enabled: self.night_sync.effective_night_mode(),
        });
        if let Some(ref icons) = self.oem_icons {
            self.push_continuity(icons.to_set_oem_icons_command());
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
        // 1. Issue #1 first-blip wake: swallow press AND its matching release if display was asleep
        if !pressed && self.swallowing_wake_key == Some(key) {
            self.swallowing_wake_key = None;
            return InputWakeDisposition::ConsumedForWake;
        }
        if pressed
            && !self.modes.is_reverse_active()
            && self.on_wake_trigger(WakeTrigger::Commander, now_ms)
                == InputWakeDisposition::ConsumedForWake
        {
            self.swallowing_wake_key = Some(key);
            return InputWakeDisposition::ConsumedForWake;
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

        // 6. Native Kodo buttons (CommanderPush / directional arrows outside CarPlay)
        if pressed {
            match key {
                CarKey::CommanderPush => self.push_directive(DaemonDirective::ForwardToKodo(
                    HardKey::CommanderPush,
                )),
                CarKey::CommanderUp | CarKey::CommanderLeft => {
                    engine.handle_input(KodoInput::CommanderRotate(-1), now_s);
                }
                CarKey::CommanderDown | CarKey::CommanderRight => {
                    engine.handle_input(KodoInput::CommanderRotate(1), now_s);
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
            RouteAction::CarPlayHid(action) => {
                match action {
                    CarPlayHidAction::AcHomePulse => {
                        self.push_directive(DaemonDirective::CarPlayHidHome { pressed: true });
                        self.ac_home_release_at_ms = Some(now_ms.saturating_add(AC_HOME_PULSE_MS));
                    }
                    CarPlayHidAction::AcBack { pressed } => {
                        self.push_directive(DaemonDirective::CarPlayHidBack { pressed });
                    }
                    _ => {}
                }
                self.push_continuity(ContinuityCommand::SendHid { action });
            }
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
                if let Some(url) = request_ui {
                    self.push_continuity(ContinuityCommand::RequestUi {
                        url: url.as_url_str().to_string(),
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
                        engine.handle_input(KodoInput::KeyPress(HardKey::Nav), now_s);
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
                let effects = self
                    .modes
                    .take_resource(ResourceKind::Screen, Entity::Controller);
                self.apply_mode_effects(&effects, now_ms, engine, now_s);
                self.push_directive(DaemonDirective::StopNativeUsbAudio);
                if self.modes.carplay_connected() {
                    self.push_directive(DaemonDirective::SendLegacyKeyframe);
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                    if deep_link_maps {
                        self.push_continuity(ContinuityCommand::RequestUi {
                            url: CarPlayUiUrl::Maps.as_url_str().to_string(),
                        });
                    }
                }
            }
            KodoAction::ReturnFromCarPlay => {
                let effects = self
                    .modes
                    .take_resource(ResourceKind::Screen, Entity::Accessory);
                self.apply_mode_effects(&effects, now_ms, engine, now_s);
            }
            KodoAction::SetFmFrequencyKhz(freq_khz) => {
                let (_vip_msg, _ev) = self.tuner.tune(TunerBand::Fm, freq_khz);
                engine.clear_live_rds();
                // Trigger immediate bench RDS sim update if enabled
                if self.bench_rds_sim.is_some() {
                    self.last_sim_rds_ms = 0;
                }
            }
            KodoAction::SetAudioSource(src) => {
                if src == AudioSource::Fm {
                    self.push_directive(DaemonDirective::StopNativeUsbAudio);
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
                }
            }
            KodoAction::SetNightTrim(trim) => {
                let night_level = (1200 + (trim as i32) * 350).clamp(350, 2600) as u16;
                let _ = self.backlight.set_night_brightness(night_level, now_ms);
            }
            KodoAction::SettingChanged {
                cat_idx: 2,
                row_idx,
                value,
            } => match row_idx {
                DISPLAY_ROW_ILLUMINATION => {
                    let (bl_override, cp_override) = match value {
                        1 => (Some(true), NightModeOverride::ForceNight),
                        2 => (Some(false), NightModeOverride::ForceDay),
                        _ => (None, NightModeOverride::AutoCarSync),
                    };
                    let _ = self.backlight.set_manual_night_override(bl_override, now_ms);
                    if let Some(cmd) = self.night_sync.set_override(cp_override)
                        && self.modes.carplay_connected()
                    {
                        self.push_continuity(cmd);
                    }
                }
                DISPLAY_ROW_AUTO_SCREEN_OFF => {
                    let timeout = match value {
                        1 => AutoScreenOffTimeout::Sec15,
                        2 => AutoScreenOffTimeout::Sec30,
                        3 => AutoScreenOffTimeout::Sec60,
                        4 => AutoScreenOffTimeout::Sec120,
                        _ => AutoScreenOffTimeout::Off,
                    };
                    self.backlight.set_auto_screen_off(timeout, now_ms);
                    println!("GREENLIGHT_NIGHT_SCREEN_OFF: {timeout:?}");
                }
                DISPLAY_ROW_WAKE_FOR_NAV => {
                    let mut cfg = self.backlight.config();
                    cfg.wake_for_nav = value != 0;
                    let _ = self.backlight.set_config(cfg, now_ms);
                    println!("GREENLIGHT_WAKE_FOR_NAV: {}", cfg.wake_for_nav);
                }
                DISPLAY_ROW_NIGHT_TRIM => {}
                _ => {}
            },
            KodoAction::SettingChanged {
                cat_idx: 1,
                row_idx: VEHICLE_ROW_COMMANDER_HOME,
                value,
            } => {
                let mut cfg = self.buttons.config();
                match value {
                    1 => {
                        cfg.home_mapping = CommanderHomeMapping::StockMazda;
                        cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
                    }
                    2 => {
                        cfg.home_mapping = CommanderHomeMapping::ShortExitsToGreenlight;
                        cfg.favorites_mapping = FavoritesMapping::NativeFavorites;
                    }
                    _ => {
                        cfg.home_mapping = CommanderHomeMapping::StockMazda;
                        cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
                    }
                }
                self.buttons.set_config(cfg);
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
                println!(
                    "GREENLIGHT_CARPLAY_SESSION: connected={connected} wireless={wireless} device={device_name:?}"
                );
                self.on_carplay_connected(connected, now_ms, engine, now_s);
            }
            ContinuityEvent::ModesChanged { snapshot } => {
                self.reconcile_remote_mode_snapshot(&snapshot, now_ms, engine, now_s);
            }
            ContinuityEvent::RouteGuidance { guidance } => {
                self.on_route_guidance(&guidance, now_ms);
            }
            ContinuityEvent::CallState { call } => {
                self.call_timer.update(&call, now_ms);
                self.sync_call_state_effects(now_ms, engine, now_s);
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
                println!("GREENLIGHT_CARPLAY_LOCATION_CTRL: active={active} mask={mask:?}");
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
            self.on_carplay_connected(true, now_ms, engine, now_s);
        } else if !snap.carplay_connected && self.modes.carplay_connected() {
            self.on_carplay_connected(false, now_ms, engine, now_s);
            return;
        }

        let mut req = ModeChangeRequest::default();
        if snap.screen_permanent_owner != self.modes.screen_permanent_owner() {
            req.screen = Some(ResourceTransfer {
                transfer: ModeTransferType::Take,
                entity: snap.screen_permanent_owner,
                reason: None,
                take_constraint: Some(ResourceConstraint::Anytime),
                borrow_constraint: Some(ResourceConstraint::Anytime),
            });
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

        // Sync phone call audio focus if phoneCall changed via ModesChanged before CallState
        let call_active = self.call_timer.is_in_call() || self.modes.phone_call_owner().is_some();
        if call_active != self.last_call_active {
            self.last_call_active = call_active;
            if call_active {
                let _ = self
                    .backlight
                    .trigger_wake(WakeTrigger::TelephonyOrVoice, now_ms);
                let _ = self.audio.request_focus(HalAudioStream::Telephony, now_ms);
                let _ = self.audio.set_mic_power(true);
                self.push_vip_tx(VipMessage::ascii_bool(MSG_MIC_PWR_EN, true));
            } else {
                let _ = self.audio.release_focus(HalAudioStream::Telephony, now_ms);
            }
            self.sync_audio_to_kodo(now_ms, false, engine, now_s);
        }

        // Sync Siri / Voice speech focus into AudioDspRouter (-18 dB polite duck) + smart wake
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
            self.sync_audio_to_kodo(now_ms, false, engine, now_s);
        }
    }

    fn on_route_guidance(&mut self, guidance: &CarPlayRouteGuidance, now_ms: u64) {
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
        }
    }

    fn sync_call_state_effects(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let in_call = self.call_timer.is_in_call();
        if in_call != self.last_call_active {
            self.last_call_active = in_call;
            let owner = if in_call {
                Some(Entity::Controller)
            } else {
                None
            };
            let effects = self.modes.set_phone_call(owner);
            self.apply_mode_effects(&effects, now_ms, engine, now_s);

            if in_call {
                let _ = self
                    .backlight
                    .trigger_wake(WakeTrigger::TelephonyOrVoice, now_ms);
                let _ = self.audio.request_focus(HalAudioStream::Telephony, now_ms);
                let _ = self.audio.set_mic_power(true);
                self.push_vip_tx(VipMessage::ascii_bool(MSG_MIC_PWR_EN, true));
            } else {
                let _ = self.audio.release_focus(HalAudioStream::Telephony, now_ms);
            }
            self.sync_audio_to_kodo(now_ms, false, engine, now_s);
        }

        let secs = self.call_timer.elapsed_secs(now_ms);
        if secs != self.last_call_secs_pushed {
            self.last_call_secs_pushed = secs;
            engine.handle_input(KodoInput::CallTimerSync(secs), now_s);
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
        Ok(self.backlight.state().hardware_level)
    }

    /// Update Issue #1 auto screen-off timeout externally (CLI/UDP) and sync Kodo Settings UI.
    pub fn set_auto_screen_off_pref(
        &mut self,
        timeout: AutoScreenOffTimeout,
        now_ms: u64,
        engine: &mut KodoEngine,
    ) {
        self.backlight.set_auto_screen_off(timeout, now_ms);
        let idx = match timeout {
            AutoScreenOffTimeout::Off => 0,
            AutoScreenOffTimeout::Sec15 => 1,
            AutoScreenOffTimeout::Sec30 => 2,
            AutoScreenOffTimeout::Sec60 => 3,
            AutoScreenOffTimeout::Sec120 => 4,
        };
        engine.set_setting_cycle_silent(2, DISPLAY_ROW_AUTO_SCREEN_OFF, idx);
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
        engine.set_setting_toggle_silent(2, DISPLAY_ROW_WAKE_FOR_NAV, enabled);
    }

    /// Update Issue #1 manual Night override externally (CLI/UDP `night on|off|auto`) and sync Kodo + CarPlay.
    pub fn set_night_override_pref(
        &mut self,
        mode: NightModeOverride,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let (bl_ov, row_idx) = match mode {
            NightModeOverride::AutoCarSync => (None, 0),
            NightModeOverride::ForceNight => (Some(true), 1),
            NightModeOverride::ForceDay => (Some(false), 2),
        };
        let _ = self.backlight.set_manual_night_override(bl_ov, now_ms);
        engine.set_setting_cycle_silent(2, DISPLAY_ROW_ILLUMINATION, row_idx);
        engine.handle_input(
            KodoInput::IlluminationChanged {
                day_mode: !self.backlight.is_night_mode(),
            },
            now_s,
        );
        if let Some(cmd) = self.night_sync.set_override(mode)
            && self.modes.carplay_connected()
        {
            self.push_continuity(cmd);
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
        let idx = match (home_mapping, favorites_mapping) {
            (CommanderHomeMapping::ShortExitsToGreenlight, _) => 2,
            (CommanderHomeMapping::StockMazda, FavoritesMapping::ToggleCarPlayGreenlight) => 0,
            _ => 1,
        };
        engine.set_setting_cycle_silent(1, VEHICLE_ROW_COMMANDER_HOME, idx);
    }

    // ── 6. Per-Frame 60 Hz Tick ──────────────────────────────────────────────

    /// Advance all subsystem timers once per compositor frame (~60 Hz, zero hot-path blocking):
    /// - `DayNightBacklightController::tick` (2-stage 800 ms LVDS ramp + black scrim -> LED 0)
    /// - `AudioDspRouter::tick` (sticky volume-latch expiry)
    /// - `ButtonRouter::tick` (600 ms `Home` long-press threshold)
    /// - Scheduled 45 ms `AC Home` HID release pulse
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

        // 4. Non-blocking 45 ms CarPlay HID AC Home release pulse
        if let Some(deadline) = self.ac_home_release_at_ms
            && now_ms >= deadline
        {
            self.ac_home_release_at_ms = None;
            self.push_directive(DaemonDirective::CarPlayHidHome { pressed: false });
        }

        // 5. Monotonic CarPlay active call MM:SS update for Kodo (400, 34)
        let call_secs = self.call_timer.elapsed_secs(now_ms);
        if call_secs != self.last_call_secs_pushed {
            self.last_call_secs_pushed = call_secs;
            engine.handle_input(KodoInput::CallTimerSync(call_secs), now_s);
        }

        // 6. Optional bench RDS simulator (opt-in via GREENLIGHT_SIM_RDS=1)
        if let Some(sim) = self.bench_rds_sim.as_ref()
            && (self.last_sim_rds_ms == 0 || now_ms.saturating_sub(self.last_sim_rds_ms) >= 5_000)
        {
            self.last_sim_rds_ms = now_ms;
            let bytes = sim.generate_jcitds_bytes(self.tuner.freq_khz(), now_ms);
            if !bytes.is_empty() {
                self.on_rs485_rds_bytes(&bytes, engine);
            }
        }

        bl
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

// ============================================================================
// Linux Runtime Adapters (Zero-Stall Async ALSA, Atomic LVDS Sink, Continuity
// Unix/UDP IPC, UART5 RS-485 jciTds Reader)
// ============================================================================

/// Zero-blocking [`BacklightSink`] writing directly into the shared `Arc<AtomicU16>`
/// consumed by the phase-locked 100 Hz LVDS UART1 (`/dev/ttymxc0`) thread!
pub struct AtomicBacklightSink {
    target: std::sync::Arc<std::sync::atomic::AtomicU16>,
}

impl AtomicBacklightSink {
    pub fn new(target: std::sync::Arc<std::sync::atomic::AtomicU16>) -> Self {
        Self { target }
    }
}

impl BacklightSink for AtomicBacklightSink {
    fn apply_brightness(&mut self, level: u16) -> Result<(), HalError> {
        self.target
            .store(level.min(5000), std::sync::atomic::Ordering::Release);
        Ok(())
    }
}

#[cfg(target_os = "linux")]
pub mod linux_adapters {
    use greenlight_carplay::{
        ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityIpcError,
        ContinuityUdpEndpoint, ContinuityUnixConn, ContinuityUnixServer,
        DEFAULT_CARPLAY_CMD_UDP_ADDR, DEFAULT_CARPLAY_EVT_UDP_ADDR, DEFAULT_CONTINUITY_SOCKET_PATH,
    };
    use greenlight_hal::HalError;
    use greenlight_hal_mazda_gen1::audio::{AlsaTlv320Backend, AmplifierProfile, AudioHardware};
    use greenlight_hal_mazda_gen1::tuner::RS485_UART_DEV;
    use std::io::ErrorKind;
    use std::net::SocketAddr;
    use std::path::Path;
    use std::sync::mpsc::{self, SyncSender};
    use std::thread;

    enum AlsaWorkItem {
        Init,
        SetGain { step: u8, max_step: u8, duck_db: u8 },
        SetBgDuck { duck_db: u8 },
        SetMute { muted: bool },
        SetMic { enabled: bool },
    }

    /// Non-blocking [`AudioHardware`] wrapper offloading `amixer` subprocesses onto a single
    /// bounded background thread so the 60 Hz VSYNC compositor loop NEVER blocks on fork/exec!
    pub struct AsyncAlsaAudioHardware {
        tx: SyncSender<AlsaWorkItem>,
    }

    impl AsyncAlsaAudioHardware {
        pub fn spawn(card: u32, profile: AmplifierProfile) -> Self {
            let (tx, rx) = mpsc::sync_channel::<AlsaWorkItem>(32);
            thread::spawn(move || {
                let mut backend = AlsaTlv320Backend::new(card, profile);
                while let Ok(item) = rx.recv() {
                    let res = match item {
                        AlsaWorkItem::Init => backend.init_codec_routing(),
                        AlsaWorkItem::SetGain {
                            step,
                            max_step,
                            duck_db,
                        } => backend.set_output_gain(step, max_step, duck_db),
                        AlsaWorkItem::SetBgDuck { duck_db } => {
                            backend.set_background_music_duck_db(duck_db)
                        }
                        AlsaWorkItem::SetMute { muted } => backend.set_output_mute(muted),
                        AlsaWorkItem::SetMic { enabled } => backend.set_mic_power(enabled),
                    };
                    if let Err(e) = res {
                        eprintln!("GREENLIGHT_ALSA_WORKER_WARN: {e}");
                    }
                }
            });
            Self { tx }
        }
    }

    impl AudioHardware for AsyncAlsaAudioHardware {
        fn init_codec_routing(&mut self) -> Result<(), HalError> {
            let _ = self.tx.try_send(AlsaWorkItem::Init);
            Ok(())
        }

        fn set_output_gain(
            &mut self,
            step: u8,
            max_step: u8,
            duck_attenuation_db: u8,
        ) -> Result<(), HalError> {
            let _ = self.tx.try_send(AlsaWorkItem::SetGain {
                step,
                max_step,
                duck_db: duck_attenuation_db,
            });
            Ok(())
        }

        fn set_background_music_duck_db(&mut self, duck_db: u8) -> Result<(), HalError> {
            let _ = self.tx.try_send(AlsaWorkItem::SetBgDuck { duck_db });
            Ok(())
        }

        fn set_output_mute(&mut self, muted: bool) -> Result<(), HalError> {
            let _ = self.tx.try_send(AlsaWorkItem::SetMute { muted });
            Ok(())
        }

        fn set_mic_power(&mut self, enabled: bool) -> Result<(), HalError> {
            let _ = self.tx.try_send(AlsaWorkItem::SetMic { enabled });
            Ok(())
        }
    }

    /// Non-blocking dual-transport CarPlay Continuity IPC bridge (`ContinuityUnixServer` on
    /// `/run/greenlight/carplay-continuity.sock` + localhost UDP `127.0.0.1:49878`/`49877`).
    pub struct ContinuityIpcBridge {
        unix_server: Option<ContinuityUnixServer>,
        unix_client: Option<ContinuityUnixConn>,
        udp_rx: Option<ContinuityUdpEndpoint>,
        udp_cmd_target: Option<SocketAddr>,
    }

    impl ContinuityIpcBridge {
        pub fn bind_default() -> Self {
            let sock_path = Path::new(DEFAULT_CONTINUITY_SOCKET_PATH);
            if let Some(parent) = sock_path.parent() {
                let _ = std::fs::create_dir_all(parent);
            }
            let unix_server = match ContinuityUnixServer::bind(sock_path) {
                Ok(srv) => {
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
            let udp_rx = match ContinuityUdpEndpoint::bind(DEFAULT_CARPLAY_EVT_UDP_ADDR) {
                Ok(ep) => {
                    let _ = ep.set_nonblocking(true);
                    Some(ep)
                }
                Err(e) => {
                    eprintln!("GREENLIGHT_CONTINUITY_UDP_WARN: {e}");
                    None
                }
            };
            let udp_cmd_target = DEFAULT_CARPLAY_CMD_UDP_ADDR.parse::<SocketAddr>().ok();
            Self {
                unix_server,
                unix_client: None,
                udp_rx,
                udp_cmd_target,
            }
        }

        /// Accept any new `greenlight-carplay-rx` Unix connection and drain up to `max_events`
        /// inbound [`ContinuityEvent`]s without blocking the 60 Hz compositor loop.
        /// Returns `true` if a new Unix client was accepted on this tick.
        pub fn poll_events(&mut self, out: &mut Vec<ContinuityEvent>, max_events: usize) -> bool {
            let mut accepted = false;
            if let Some(ref srv) = self.unix_server {
                match srv.accept() {
                    Ok(conn) => {
                        let _ = conn.set_nonblocking(true);
                        println!("GREENLIGHT_CONTINUITY_CLIENT_CONNECTED");
                        self.unix_client = Some(conn);
                        accepted = true;
                    }
                    Err(ContinuityIpcError::Io(ref e)) if e.kind() == ErrorKind::WouldBlock => {}
                    Err(e) => eprintln!("GREENLIGHT_CONTINUITY_ACCEPT_WARN: {e}"),
                }
            }

            let mut drop_client = false;
            if let Some(ref mut client) = self.unix_client {
                while out.len() < max_events {
                    match client.recv() {
                        Ok(Some(env)) => {
                            if let greenlight_carplay::ContinuityMessage::Event(ev) = env.body {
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
            }

            if let Some(ref udp) = self.udp_rx {
                while out.len() < max_events {
                    match udp.recv_from() {
                        Ok((env, _peer)) => {
                            if let greenlight_carplay::ContinuityMessage::Event(ev) = env.body {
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
            accepted
        }

        /// Send a [`ContinuityCommand`] over the active Unix client (if connected) and UDP command port.
        pub fn send_command(&mut self, ts_ms: u64, cmd: ContinuityCommand) {
            let env = ContinuityEnvelope::command(ts_ms, cmd);
            let mut drop_client = false;
            if let Some(ref mut client) = self.unix_client
                && let Err(e) = client.send(&env)
                && !matches!(e, ContinuityIpcError::Io(ref io_e) if io_e.kind() == ErrorKind::WouldBlock)
            {
                eprintln!("GREENLIGHT_CONTINUITY_SEND_ERR: {e}");
                drop_client = true;
            }
            if drop_client {
                self.unix_client = None;
            }
            if let (Some(udp), Some(target)) = (self.udp_rx.as_ref(), self.udp_cmd_target) {
                let _ = udp.send_to(&env, target);
            }
        }
    }

    /// Spawn a background non-blocking reader for Mazda UART5 RS-485 `jciTds` (`/dev/ttymxc4`,
    /// 38400 8N1) forwarding raw RDS byte chunks over a bounded channel to the compositor thread.
    /// Fails silently if `/dev/ttymxc4` is unavailable on minimal bench setups.
    pub fn spawn_uart5_rds_reader() -> mpsc::Receiver<Vec<u8>> {
        let (tx, rx) = mpsc::sync_channel::<Vec<u8>>(32);
        thread::spawn(move || {
            use std::ffi::CString;
            use std::os::unix::io::{FromRawFd, RawFd};

            let Ok(cpath) = CString::new(RS485_UART_DEV) else {
                return;
            };
            let fd: RawFd = unsafe {
                libc::open(
                    cpath.as_ptr(),
                    libc::O_RDONLY | libc::O_NOCTTY | libc::O_NONBLOCK,
                )
            };
            if fd < 0 {
                return;
            }

            // Configure 38400 8N1 raw mode on UART5 (`/dev/ttymxc4`)
            unsafe {
                let mut tio: libc::termios = std::mem::zeroed();
                if libc::tcgetattr(fd, &mut tio) == 0 {
                    libc::cfmakeraw(&mut tio);
                    libc::cfsetispeed(&mut tio, libc::B38400);
                    libc::cfsetospeed(&mut tio, libc::B38400);
                    tio.c_cflag |= libc::CLOCAL | libc::CREAD;
                    let _ = libc::tcsetattr(fd, libc::TCSANOW, &tio);
                }
            }
            println!("GREENLIGHT_UART5_RDS_READY: {RS485_UART_DEV} 38400 8N1");
            // Wrap fd in File for RAII drop cleanup
            let _file = unsafe { std::fs::File::from_raw_fd(fd) };
            let mut buf = [0u8; 256];
            loop {
                let mut pfd = libc::pollfd {
                    fd,
                    events: libc::POLLIN,
                    revents: 0,
                };
                let rc = unsafe { libc::poll(&mut pfd, 1, 500) };
                if rc <= 0 {
                    continue;
                }
                let n = unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
                if n > 0 {
                    let _ = tx.try_send(buf[..n as usize].to_vec());
                } else if n < 0 {
                    let err = std::io::Error::last_os_error();
                    if err.kind() != ErrorKind::WouldBlock && err.kind() != ErrorKind::Interrupted {
                        break;
                    }
                }
            }
        });
        rx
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

        // Focus CarPlay, then verify Stock Mazda short Home -> AC Home pulse + 45ms release
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.handle_button(CarKey::Home, true, 1_000, &mut engine, 1.0);
        subsys.handle_button(CarKey::Home, false, 1_120, &mut engine, 1.12);
        assert_eq!(
            subsys.pop_directive(),
            Some(DaemonDirective::CarPlayHidHome { pressed: true })
        );
        assert!(matches!(
            subsys.pop_continuity_cmd(),
            Some(ContinuityCommand::SendHid {
                action: CarPlayHidAction::AcHomePulse
            })
        ));
        let _ = subsys.tick(1_170, &mut engine, 1.17);
        assert_eq!(
            subsys.pop_directive(),
            Some(DaemonDirective::CarPlayHidHome { pressed: false })
        );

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

        // Ending call clears Kodo timer and unducks audio cleanly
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
}
