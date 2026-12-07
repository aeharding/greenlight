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

mod button_routing;
mod continuity_bridge;
mod hw_adapters;
mod settings_bridge;
#[cfg(unix)]
pub mod unix_ipc;
#[cfg(test)]
mod tests;

#[cfg(target_os = "linux")]
pub use button_routing::{button_router_config_from_env, try_load_oem_icons};
#[cfg(any(target_os = "linux", test))]
pub use hw_adapters::AtomicBacklightSink;
#[cfg(test)]
pub use hw_adapters::CoalescingAudioHardware;
#[cfg(target_os = "linux")]
pub use hw_adapters::linux_adapters;

use crate::pairing::TimezoneChoice;
use crate::persistence::PersistRuntime;
use greenlight_carplay::{
    encode_nmea_bundle, BenchLocationFeed, BorrowReason, ButtonRouter, ButtonRouterConfig,
    CallTimerTracker, ContinuityCommand, Entity, ModeArbitrator, ModeChangeRequest, ModeEffect,
    ModeTransferType, NightModeSync, NmeaSentenceMask, OemIconSet, ResourceConstraint, RouteAction,
    MAX_NAV_GAIN_DB, MIN_NAV_GAIN_DB,
};
use greenlight_hal::{
    AudioStream as HalAudioStream, BacklightState, CarCommand, CarKey, DisplayCommand,
    VehicleEvent,
};
use greenlight_hal_mazda_gen1::audio::{AudioDspRouter, AudioHardware, VOLUME_MAX};
use greenlight_hal_mazda_gen1::backlight::{
    BacklightSink, DayNightBacklightController, WakeTrigger,
};
use greenlight_hal_mazda_gen1::tuner::{BenchRdsSimulator, FmTunerController};
use greenlight_hal_mazda_gen1::vip::VipMessage;
use greenlight_kodo::state::{AudioStream as KodoAudioStream, HardKey, KodoEngine, KodoInput};
use greenlight_persist::{DEFAULT_TIMEZONE, UserSettings};
use std::collections::VecDeque;
use std::sync::Arc;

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

/// Default Mazda OEM navigation prompt step (`28/63` -> `0.0 dB` unity offset in `carplay-rx`).
pub const DEFAULT_NAV_MAZDA_STEP: u8 = 28;

/// Map Mazda OEM navigation step (`4..=63`, default `28`) onto CarPlay `AltAudio` gain offset in
/// dB (`-24.0..=+12.0` dB, default `28 -> 0.0 dB`), matching `greenlight-carplay-rx` v3.6.0.
pub fn mazda_nav_step_to_gain_db(step: u8) -> f32 {
    let s = step.clamp(4, VOLUME_MAX);
    let raw = if s < DEFAULT_NAV_MAZDA_STEP {
        -f32::from(DEFAULT_NAV_MAZDA_STEP - s)
    } else if s > DEFAULT_NAV_MAZDA_STEP {
        let span = f32::from(VOLUME_MAX - DEFAULT_NAV_MAZDA_STEP);
        (f32::from(s - DEFAULT_NAV_MAZDA_STEP) * (MAX_NAV_GAIN_DB / span) * 10.0).round() / 10.0
    } else {
        0.0
    };
    raw.clamp(MIN_NAV_GAIN_DB, MAX_NAV_GAIN_DB)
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

fn push_bounded<T>(queue: &mut VecDeque<T>, item: T) {
    if queue.len() >= MAX_OUTBOX_LEN {
        let _ = queue.pop_front();
    }
    queue.push_back(item);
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
    /// Forward a raw key press event to `KodoEngine` (e.g. `CommanderPush`, `Back`, `Music`, `Nav`).
    ForwardToKodo(HardKey),
    /// Forward a physical key release event to `KodoEngine` (e.g. `CommanderPush` 2.0 s hold cancel).
    ForwardKeyReleaseToKodo(HardKey),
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

    pub(super) persist: Option<Arc<PersistRuntime>>,
    pub(super) hydrating: bool,
    pub(super) timezone: String,

    pub(super) nav_wake_threshold_m: u32,
    pub(super) ac_home_release_at_ms: Option<u64>,
    pub(super) last_key_press_ms: Option<(CarKey, u64)>,
    pub(super) fav_down_at_ms: Option<u64>,
    pub(super) swallowing_wake_touch: bool,
    pub(super) swallowing_wake_key: Option<CarKey>,
    pub(super) last_call_active: bool,
    pub(super) last_call_secs_pushed: Option<u32>,
    pub(super) last_nav_focus: bool,
    pub(super) last_speech_focus: bool,
    pub(super) last_mic_powered: bool,
    pub(super) last_kodo_scrim_u8: u8,
    pub(super) continuity_hid_peer: bool,
    pub(super) continuity_session_active: bool,
    /// Latched `true` after `force_local_teardown` (`DisconnectSession`) so stale in-flight
    /// DMABUF/SHM video frames or `ModesChanged` echoes cannot immediately re-flip `carplay_live`
    /// back to `true` before a genuinely NEW `SessionState { connected: true }` arrives (Drive #8 Gate 5).
    pub(super) suppress_stale_video_until_session: bool,
    pub(super) prev_video_live: bool,
    pub(super) video_drop_since_ms: Option<u64>,
    pub(super) remote_screen_borrow_owner: Option<Entity>,
    pub(super) remote_audio_borrow_owner: Option<Entity>,
    pub(super) last_remote_screen_owner: Option<Entity>,
    pub(super) carplay_focus_grace_until_ms: Option<u64>,
    pub(super) bench_rds_sim: Option<BenchRdsSimulator>,
    pub(super) last_sim_rds_ms: u64,
    pub(super) location_active: bool,
    pub(super) location_mask: NmeaSentenceMask,
    pub(super) bench_gps_feed: Option<BenchLocationFeed>,
    pub(super) startup_vol_cap: Option<u8>,
    /// Last external TAU/Bose amplifier volume snapshot `(stream, level, max, muted)`.
    /// `None` until the unsolicited boot status arrives (hydrated silently with zero popup!).
    pub(super) last_external_amp_vol: Option<(KodoAudioStream, u8, u8, bool)>,
    /// True once `ModeArbitrator` actually borrowed `MainScreen` for live Reverse camera video
    /// (deferred during ~1.2 s ADV7182 warmup so CarPlay stays live & crisp until CVBS locks).
    pub(super) reverse_screen_borrowed: bool,
    /// Deferred `ChangeModes(MainScreen Borrow Accessory)` request held until `CAMERA_SIGNAL: locked=true`
    /// or the 1.5 s FMVSS 111 warmup fault timer expires (Drive #8 zero-black-gap Reverse entry).
    pub(super) pending_reverse_borrow_req: Option<ModeChangeRequest>,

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
            suppress_stale_video_until_session: false,
            prev_video_live: false,
            video_drop_since_ms: None,
            remote_screen_borrow_owner: None,
            remote_audio_borrow_owner: None,
            last_remote_screen_owner: None,
            carplay_focus_grace_until_ms: None,
            bench_rds_sim: sim_rds.then(BenchRdsSimulator::new),
            last_sim_rds_ms: 0,
            location_active: false,
            location_mask: NmeaSentenceMask::iap2_standard(),
            bench_gps_feed,
            startup_vol_cap: None, // Wired for future Issue #27 schema extension
            last_external_amp_vol: None,
            reverse_screen_borrowed: false,
            pending_reverse_borrow_req: None,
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

    /// Initialize codec routing once at startup.
    /// Note: `DayNightBacklightController` and `NightModeSync` start aligned in Day (`night=false`),
    /// while `KodoEngine::new_live()` renders Obsidian Night on unconnected bench harnesses until
    /// the first live VIP `0x00e0` CAN illumination frame aligns all three (P2-3).
    pub fn init(&mut self, now_ms: u64) {
        if let Err(e) = self.audio.init(now_ms) {
            gl_warn!("GREENLIGHT_AUDIO_INIT_WARN: {e}");
        }
    }

    pub fn is_display_sleeping_or_fading(&self) -> bool {
        self.backlight.is_sleeping_or_fading()
    }

    pub fn backlight_state(&self) -> BacklightState {
        self.backlight.state()
    }

    /// Returns `true` while stale post-`DisconnectSession` video frames are being suppressed
    /// awaiting a genuinely new CarPlay `SessionState { connected: true }`.
    pub fn is_suppressing_stale_carplay_video(&self) -> bool {
        self.suppress_stale_video_until_session
    }

    /// Returns `true` once `ChangeModes(MainScreen Borrow Accessory)` has been dispatched to
    /// `carplay-rx` for the active Reverse engagement (false during ~1.2 s ADV7182 warmup).
    pub fn is_reverse_screen_borrowed(&self) -> bool {
        self.reverse_screen_borrowed
    }

    #[cfg(test)]
    pub fn startup_vol_cap(&self) -> Option<u8> {
        self.startup_vol_cap
    }

    pub(super) fn arm_carplay_focus_grace(&mut self, now_ms: u64) {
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

    pub(super) fn push_continuity(&mut self, cmd: ContinuityCommand) {
        push_bounded(&mut self.continuity_outbox, cmd);
    }

    pub(super) fn push_hal(&mut self, cmd: CarCommand) {
        push_bounded(&mut self.hal_outbox, cmd);
    }

    pub(super) fn push_vip_tx(&mut self, msg: VipMessage) {
        push_bounded(&mut self.vip_tx_outbox, msg);
    }

    pub(super) fn push_directive(&mut self, dir: DaemonDirective) {
        push_bounded(&mut self.directives, dir);
    }

    pub(super) fn current_nav_gain_db(&self) -> f32 {
        mazda_nav_step_to_gain_db(self.audio.stream_volume(HalAudioStream::Navigation))
    }

    pub(super) fn push_nav_gain_to_carplay(&mut self) {
        let gain_db = self.current_nav_gain_db();
        self.push_continuity(ContinuityCommand::SetNavGain { gain_db });
    }

    pub(super) fn persist_settings_immediate<F>(&self, f: F)
    where
        F: FnOnce(&mut UserSettings) + Send + 'static,
    {
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_immediate(f);
        }
    }

    pub(super) fn persist_settings_debounced<F>(&self, f: F)
    where
        F: FnOnce(&mut UserSettings) + Send + 'static,
    {
        if !self.hydrating
            && let Some(ref p) = self.persist
        {
            p.mutate_settings_debounced(f);
        }
    }

    pub(super) fn forward_mode_changes(&mut self, effects: Vec<ModeEffect>) {
        for eff in effects {
            if let ModeEffect::SendModeChange(req) = eff {
                self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            }
        }
    }

    pub(super) fn release_nav_focus_if_active(
        &mut self,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        let _ = self.backlight.set_nav_maneuver_active(false, now_ms);
        if self.last_nav_focus {
            self.last_nav_focus = false;
            let _ = self.audio.release_focus(HalAudioStream::Navigation, now_ms);
            self.sync_audio_to_kodo(now_ms, false, engine, now_s);
        }
    }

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
            gl_warn!("GREENLIGHT_BACKLIGHT_ILLUM_WARN: {e}");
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
            gl_warn!("GREENLIGHT_BACKLIGHT_REV_WARN: {e}");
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
        if engaged {
            self.reverse_screen_borrowed = false;
            self.pending_reverse_borrow_req = None;
            // Drive #8: Lock CarPlay HID & ModeArbitrator FMVSS 111 state at 0 ms, while deferring
            // ONLY the wire `ChangeModes(MainScreen Borrow ReverseCamera)` until `CAMERA_SIGNAL: locked=true`
            // (or >1.5 s fault) so iOS keeps streaming CarPlay cleanly during the ~1.2 s ADV7182 warmup!
            let mut immediate_effects = Vec::with_capacity(effects.len());
            for eff in effects {
                if let ModeEffect::SendModeChange(ref req) = eff
                    && req.screen.is_some_and(|s| {
                        s.transfer == ModeTransferType::Borrow
                            && s.reason == Some(BorrowReason::ReverseCamera)
                    })
                {
                    self.pending_reverse_borrow_req = Some(req.clone());
                } else {
                    immediate_effects.push(eff);
                }
            }
            self.apply_mode_effects(&immediate_effects, now_ms, engine, now_s);
        } else {
            self.pending_reverse_borrow_req = None;
            let was_borrowed = self.reverse_screen_borrowed;
            self.reverse_screen_borrowed = false;
            if was_borrowed {
                self.apply_mode_effects(&effects, now_ms, engine, now_s);
            } else {
                // Shifted R -> D before CVBS ever locked (never sent Borrow to iOS): suppress the
                // matching Unborrow so iOS never sees an orphan Unborrow, while keeping all local
                // focus restoration & pending permanent Take syncs intact!
                let filtered: Vec<ModeEffect> = effects
                    .into_iter()
                    .filter(|eff| {
                        !matches!(
                            eff,
                            ModeEffect::SendModeChange(req)
                                if req.screen.is_some_and(|s| {
                                    s.transfer == ModeTransferType::Unborrow
                                        && s.reason == Some(BorrowReason::ReverseCamera)
                                })
                        )
                    })
                    .collect();
                self.apply_mode_effects(&filtered, now_ms, engine, now_s);
            }
        }
        if !engaged
            && self.modes.carplay_connected()
            && self.modes.screen_owner() == Entity::Controller
        {
            // Protect returning from Reverse straight into CarPlay from stale Accessory echoes
            self.arm_carplay_focus_grace(now_ms);
        }
    }

    /// Flush the deferred CarPlay `ChangeModes(MainScreen Borrow Accessory)` once ADV7182 CVBS
    /// locks (`locked == true`) or the 1.5 s FMVSS 111 warmup timeout trips (`signal_unavailable`).
    pub fn on_reverse_camera_signal(&mut self, locked: bool, signal_unavailable: bool) {
        if !self.modes.is_reverse_active()
            || self.reverse_screen_borrowed
            || (!locked && !signal_unavailable)
        {
            return;
        }
        let req = self.pending_reverse_borrow_req.take().or_else(|| {
            self.modes.carplay_connected().then(|| ModeChangeRequest {
                screen: Some(greenlight_carplay::modes::ResourceTransfer {
                    transfer: ModeTransferType::Borrow,
                    entity: Entity::Accessory,
                    reason: Some(BorrowReason::ReverseCamera),
                    take_constraint: Some(ResourceConstraint::Never),
                    borrow_constraint: Some(ResourceConstraint::Never),
                }),
                ..Default::default()
            })
        });
        if let Some(request) = req {
            self.reverse_screen_borrowed = true;
            self.push_continuity(ContinuityCommand::ChangeModes { request });
            gl_log!(
                "REVERSE_SCREEN_BORROW: sent (locked={locked} unavailable={signal_unavailable})"
            );
        }
    }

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
                gl_warn!("GREENLIGHT_BACKLIGHT_TICK_WARN: {e}");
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
            gl_warn!("GREENLIGHT_AUDIO_TICK_WARN: {e}");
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

        // 8. Late-mount hydration when GL_DATA (p4) finishes enumerating after T=0 daemon start (#27)
        let late_hydrated = self
            .persist
            .as_ref()
            .and_then(|p| p.take_late_hydrated_settings());
        if let Some(hydrated) = late_hydrated {
            self.hydrate_from_settings(&hydrated, now_ms, engine, now_s);
        }

        // 9. Optional indoor bench GNSS pass-through (strictly opt-in via GREENLIGHT_BENCH_GPS=1;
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
            self.forward_mode_changes(effects);
        } else if !native_active && self.modes.turn_by_turn_owner() == Some(Entity::Accessory) {
            let effects = self.modes.set_turn_by_turn(None);
            self.forward_mode_changes(effects);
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
            self.forward_mode_changes(effects);
        }
        if let Some(cmd) = hud_clear {
            self.push_hal(cmd);
        }
    }

    pub(super) fn sync_audio_to_kodo(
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
