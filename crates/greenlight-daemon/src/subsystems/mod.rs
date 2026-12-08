// SPDX-License-Identifier: GPL-3.0-or-later
//! Layer-2 CarPlay Continuity, Mode Arbitration, Button Routing & Night-Mode Sync.
//!
//! Pure Layer-2 coordinator consuming `greenlight-carplay` and emitting pure
//! `mzd_protocol::HalCommand`s (ZERO `greenlight-hal-mazda-gen1` or `greenlight-persist` deps!).

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

#[cfg(unix)]
pub mod unix_ipc;

use greenlight_carplay::modes::ResourceTransfer;
use greenlight_carplay::{
    BenchLocationFeed, BorrowReason, ButtonRouter, ButtonRouterConfig, CallStatus,
    CallTimerTracker, CarPlayHidAction, CarPlayRouteGuidance, CarPlayRouteState, CarPlayUiUrl,
    CommanderHomeMapping, ContinuityCommand, ContinuityEvent, Entity, FavoritesMapping,
    MAX_NAV_GAIN_DB, MIN_NAV_GAIN_DB, ModeArbitrator, ModeChangeRequest, ModeEffect,
    ModeTransferType, NativeDestination, NightModeOverride, NightModeSync, NmeaSentenceMask,
    OemIconSet, ResourceConstraint, RouteAction, encode_nmea_bundle,
};
use greenlight_hal::{CarKey, VehicleEvent};
use greenlight_kodo::state::{HardKey, KodoEngine, KodoInput, Screen, StackStr};
use mzd_protocol::{AudioStream as MzdAudioStream, HalCommand, HudGuidanceSource};
use std::collections::VecDeque;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

pub const BUTTON_DEBOUNCE_MS: u64 = 40;
pub const AC_HOME_PULSE_MS: u64 = 100;
pub const CARPLAY_FOCUS_GRACE_MS: u64 = 500;
pub const VIDEO_DISCONNECT_GRACE_MS: u64 = 750;
pub const DEFAULT_NAV_MAZDA_STEP: u8 = 28;
const MAX_OUTBOX_LEN: usize = 64;

fn push_bounded<T>(q: &mut VecDeque<T>, item: T) {
    if q.len() >= MAX_OUTBOX_LEN {
        let _ = q.pop_front();
    }
    q.push_back(item);
}

const fn take_anytime(entity: Entity) -> ResourceTransfer {
    ResourceTransfer {
        transfer: ModeTransferType::Take,
        entity,
        reason: None,
        take_constraint: Some(ResourceConstraint::Anytime),
        borrow_constraint: Some(ResourceConstraint::Anytime),
    }
}

const fn transient_transfer(transfer: ModeTransferType, entity: Entity) -> ResourceTransfer {
    ResourceTransfer {
        transfer,
        entity,
        reason: Some(BorrowReason::TransientUi),
        take_constraint: None,
        borrow_constraint: None,
    }
}

pub fn mazda_nav_step_to_gain_db(step: u8, max_volume: u8) -> f32 {
    let max_v = max_volume.max(28);
    let s = step.clamp(4, max_v);
    let raw = if s < DEFAULT_NAV_MAZDA_STEP {
        -f32::from(DEFAULT_NAV_MAZDA_STEP - s)
    } else if s > DEFAULT_NAV_MAZDA_STEP {
        let span = f32::from(max_v - DEFAULT_NAV_MAZDA_STEP);
        (f32::from(s - DEFAULT_NAV_MAZDA_STEP) * (MAX_NAV_GAIN_DB / span) * 10.0).round() / 10.0
    } else {
        0.0
    };
    raw.clamp(MIN_NAV_GAIN_DB, MAX_NAV_GAIN_DB)
}

pub fn button_router_config_from_env() -> ButtonRouterConfig {
    let mut cfg = ButtonRouterConfig::default();
    if let Ok(v) = std::env::var("GREENLIGHT_HOME_MODE") {
        match v.trim().to_ascii_lowercase().as_str() {
            "fav" | "favorites" => {
                cfg.home_mapping = CommanderHomeMapping::StockMazda;
                cfg.favorites_mapping = FavoritesMapping::ToggleCarPlayGreenlight;
            }
            "short" => {
                cfg.home_mapping = CommanderHomeMapping::ShortExitsToGreenlight;
                cfg.favorites_mapping = FavoritesMapping::NativeFavorites;
            }
            _ => {}
        }
    }
    cfg
}

pub fn try_load_oem_icons() -> Option<OemIconSet> {
    let dir = std::env::var("GL_OEM_ICON_DIR")
        .unwrap_or_else(|_| "/usr/share/greenlight/assets".to_string());
    OemIconSet::load_from_dir(Path::new(&dir)).ok()
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DaemonDirective {
    CarPlayHidHome { pressed: bool },
    CarPlayHidBack { pressed: bool },
    SendLegacyKeyframe,
    StopNativeUsbAudio,
    PauseNativeUsbAudio,
    ResumeNativeUsbAudio,
    ForwardToKodo(HardKey),
    ForwardKeyReleaseToKodo(HardKey),
}

/// Pure Layer-2 CarPlay & Button Coordinator emitting `mzd_protocol::HalCommand`s.
pub struct GuestSubsystems {
    pub modes: ModeArbitrator,
    pub buttons: ButtonRouter,
    pub night_sync: NightModeSync,
    pub call_timer: CallTimerTracker,
    pub oem_icons: Option<OemIconSet>,

    continuity_session_active: bool,
    continuity_hid_peer: bool,
    bt_pairing_active: bool,
    suppress_stale_video_until_session: bool,
    prev_video_live: bool,
    video_drop_since_ms: Option<u64>,
    carplay_focus_grace_until_ms: u64,
    ac_home_release_at_ms: Option<u64>,
    last_button_press: Option<(CarKey, u64)>,
    call_active: bool,
    speech_active: bool,
    alt_audio_active: bool,
    reverse_borrowed: bool,
    bench_loc_feed: Option<BenchLocationFeed>,
    location_streaming: bool,
    location_mask: NmeaSentenceMask,

    pub outbox_continuity: VecDeque<ContinuityCommand>,
    pub outbox_hal: VecDeque<HalCommand>,
    pub outbox_directives: VecDeque<DaemonDirective>,
}

impl GuestSubsystems {
    pub fn new(button_cfg: ButtonRouterConfig, oem_icons: Option<OemIconSet>) -> Self {
        let start_utc_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(1_764_966_000_000);
        let bench_loc_feed = BenchLocationFeed::madison_bench_if_enabled(start_utc_ms);
        Self {
            modes: ModeArbitrator::new(),
            buttons: ButtonRouter::new(button_cfg),
            night_sync: NightModeSync::new(false),
            call_timer: CallTimerTracker::new(),
            oem_icons,
            continuity_session_active: false,
            continuity_hid_peer: false,
            bt_pairing_active: false,
            suppress_stale_video_until_session: false,
            prev_video_live: false,
            video_drop_since_ms: None,
            carplay_focus_grace_until_ms: 0,
            ac_home_release_at_ms: None,
            last_button_press: None,
            call_active: false,
            speech_active: false,
            alt_audio_active: false,
            reverse_borrowed: false,
            bench_loc_feed,
            location_streaming: false,
            location_mask: NmeaSentenceMask::default(),
            outbox_continuity: VecDeque::new(),
            outbox_hal: VecDeque::new(),
            outbox_directives: VecDeque::new(),
        }
    }

    pub fn push_continuity(&mut self, cmd: ContinuityCommand) {
        push_bounded(&mut self.outbox_continuity, cmd);
    }

    pub fn push_hal(&mut self, cmd: HalCommand) {
        push_bounded(&mut self.outbox_hal, cmd);
    }

    pub fn push_directive(&mut self, dir: DaemonDirective) {
        push_bounded(&mut self.outbox_directives, dir);
    }

    pub fn is_carplay_tbt_active(&self) -> bool {
        self.modes.turn_by_turn_owner() == Some(Entity::Controller)
    }

    pub const fn is_bt_pairing_active(&self) -> bool {
        self.bt_pairing_active
    }

    pub fn on_night_mode_changed(&mut self, night_mode: bool) {
        let ev = VehicleEvent::IlluminationChanged {
            night_mode,
            dimmer_level: 0,
        };
        if let Some(cmd) = self.night_sync.on_vehicle_event(&ev) {
            self.push_continuity(cmd);
        }
    }

    pub fn set_night_override(&mut self, ov: NightModeOverride) {
        if let Some(cmd) = self.night_sync.set_override(ov) {
            self.push_continuity(cmd);
        }
    }

    pub fn on_reverse_changed(
        &mut self,
        engaged: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if engaged && !self.reverse_borrowed {
            self.reverse_borrowed = true;
            let _ = self.modes.set_reverse_engaged(true);
            if self.modes.carplay_connected() {
                let req = ModeChangeRequest {
                    screen: Some(transient_transfer(
                        ModeTransferType::Borrow,
                        Entity::Accessory,
                    )),
                    ..Default::default()
                };
                self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            }
            engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now_s);
        } else if !engaged && self.reverse_borrowed {
            self.reverse_borrowed = false;
            let _ = self.modes.set_reverse_engaged(false);
            if self.modes.carplay_connected() {
                let req = ModeChangeRequest {
                    screen: Some(transient_transfer(
                        ModeTransferType::Unborrow,
                        Entity::Accessory,
                    )),
                    ..Default::default()
                };
                self.push_continuity(ContinuityCommand::ChangeModes { request: req });
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                self.push_directive(DaemonDirective::SendLegacyKeyframe);
            }
            engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now_s);
        }
        let _ = now_ms;
    }

    pub fn on_video_stream_live(
        &mut self,
        video_live: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> bool {
        if self.bt_pairing_active && video_live {
            return false;
        }
        if self.suppress_stale_video_until_session {
            if video_live {
                return false;
            }
            self.prev_video_live = false;
            self.video_drop_since_ms = None;
            if !self.continuity_hid_peer {
                self.suppress_stale_video_until_session = false;
            }
            return false;
        }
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

    pub fn on_disconnect_carplay_session(
        &mut self,
        bt_mac: Option<String>,
        clear_bt_last: bool,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.push_continuity(ContinuityCommand::DisconnectSession {
            clear_bt_last,
            bt_mac,
        });
        if force_local_teardown {
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
    }

    /// Notify `cprxd` when the Bluetooth pairing window opens or closes (`IPC_V1.md` §3.3).
    pub fn on_set_pairing_mode(&mut self, active: bool) {
        self.bt_pairing_active = active;
        if active {
            self.suppress_stale_video_until_session = true;
        } else if !self.continuity_hid_peer {
            self.suppress_stale_video_until_session = false;
        }
        self.push_continuity(ContinuityCommand::SetPairingMode { active });
    }

    /// Forget a single paired CarPlay/Bluetooth device in `cprxd` (`IPC_V1.md` §3.3).
    pub fn on_forget_carplay_device(
        &mut self,
        bt_mac: Option<String>,
        controller_id: Option<String>,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.push_continuity(ContinuityCommand::ForgetDevice {
            bt_mac,
            controller_id,
        });
        if force_local_teardown {
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
    }

    /// Clear all paired CarPlay controllers from `cprxd`'s HAP `PairingStore` (`IPC_V1.md` §3.3).
    pub fn on_clear_carplay_pairings(
        &mut self,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.push_continuity(ContinuityCommand::ClearPairings);
        if force_local_teardown {
            self.force_local_carplay_teardown(now_ms, engine, now_s);
        }
    }

    /// Handle EOF/drop on `/run/cprxd/control.sock` (e.g. `cprxd` restart): clear active
    /// CarPlay session state and immediately restore balanced Wi-Fi/BT radio coexistence in `mzdd`.
    pub fn on_continuity_disconnected(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        self.continuity_hid_peer = false;
        self.continuity_session_active = false;
        self.push_hal(HalCommand::SetRadioCoex {
            wifi_priority: false,
        });
        if self.modes.carplay_connected() {
            self.on_carplay_connected(false, now_ms, engine, now_s);
        }
    }

    fn force_local_carplay_teardown(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        self.suppress_stale_video_until_session = true;
        self.continuity_session_active = false;
        self.prev_video_live = false;
        self.video_drop_since_ms = None;
        self.on_carplay_connected(false, now_ms, engine, now_s);
    }

    pub fn on_carplay_connected(
        &mut self,
        connected: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if connected && self.bt_pairing_active {
            return;
        }
        let was = self.modes.carplay_connected();
        let effects = if connected {
            self.modes.on_carplay_connected()
        } else {
            self.modes.on_carplay_disconnected()
        };
        self.apply_mode_effects(&effects, now_ms, engine, now_s);
        engine.handle_input(KodoInput::CarPlayConnected(connected), now_s);
        if connected && !was {
            let night_cmd = self.night_sync.on_carplay_connected();
            self.push_continuity(night_cmd);
            if let Some(ref icons) = self.oem_icons {
                self.push_continuity(icons.to_set_oem_icons_command());
            }
            if !self.reverse_borrowed {
                self.carplay_focus_grace_until_ms = now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS);
                engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                self.push_continuity(ContinuityCommand::RequestKeyframe);
                self.push_directive(DaemonDirective::SendLegacyKeyframe);
                self.push_directive(DaemonDirective::StopNativeUsbAudio);
            }
        } else if !connected && was {
            self.night_sync.on_carplay_disconnected();
            self.call_active = false;
            self.speech_active = false;
            self.alt_audio_active = false;
            self.location_streaming = false;
            self.call_timer.clear();
            engine.handle_input(KodoInput::CallTimerSync(None), now_s);
            self.push_hal(HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Call,
                active: false,
            });
            self.push_hal(HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Voice,
                active: false,
            });
            self.push_hal(HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Nav,
                active: false,
            });
            self.push_hal(HalCommand::ClearHud {
                source: HudGuidanceSource::Carplay,
            });
        }
    }

    pub fn on_continuity_event(
        &mut self,
        ev: ContinuityEvent,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match ev {
            ContinuityEvent::Hello { .. } => {
                self.continuity_hid_peer = true;
                self.push_continuity(ContinuityCommand::SetNightMode {
                    enabled: self.night_sync.effective_night_mode(),
                });
                if self.bt_pairing_active {
                    self.push_continuity(ContinuityCommand::SetPairingMode { active: true });
                }
                if let Some(ref icons) = self.oem_icons {
                    self.push_continuity(icons.to_set_oem_icons_command());
                }
            }
            ContinuityEvent::SessionState {
                connected,
                device_name,
                ..
            } => {
                self.continuity_hid_peer = true;
                if connected && self.bt_pairing_active {
                    // P1: Never allow a bouncing/auto-reconnecting already-paired phone to hijack
                    // the screen or auto-cancel an active Bluetooth pairing window (`PAIR_COEX_1`).
                    self.continuity_session_active = false;
                    self.suppress_stale_video_until_session = true;
                    self.push_continuity(ContinuityCommand::SetPairingMode { active: true });
                    self.push_continuity(ContinuityCommand::DisconnectSession {
                        clear_bt_last: false,
                        bt_mac: None,
                    });
                    return;
                }
                self.continuity_session_active = connected;
                if connected {
                    self.suppress_stale_video_until_session = false;
                }
                if let Some(name) = device_name {
                    engine.handle_input(
                        KodoInput::CarPlayDeviceName(StackStr::from_str_trunc(&name)),
                        now_s,
                    );
                }
                self.on_carplay_connected(connected, now_ms, engine, now_s);
            }
            ContinuityEvent::ModesChanged { snapshot } => {
                let in_grace = now_ms < self.carplay_focus_grace_until_ms;
                let speech_now = snapshot.speech.is_some();
                if speech_now != self.speech_active {
                    self.speech_active = speech_now;
                    self.push_hal(HalCommand::SetAudioFocus {
                        stream: MzdAudioStream::Voice,
                        active: speech_now,
                    });
                }
                if !self.reverse_borrowed && !self.bt_pairing_active {
                    if snapshot.screen_owner == Entity::Controller {
                        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                        self.push_directive(DaemonDirective::SendLegacyKeyframe);
                    } else if !in_grace && engine.frame().screen == Screen::CarPlay {
                        engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                    }
                }
                let _ = self.modes.set_turn_by_turn(snapshot.turn_by_turn);
                let _ = self.modes.set_phone_call(snapshot.phone_call);
                let _ = self.modes.set_speech(snapshot.speech);
            }
            ContinuityEvent::CallState { call } => {
                let active = matches!(
                    call.status,
                    CallStatus::Active
                        | CallStatus::Dialing
                        | CallStatus::Incoming
                        | CallStatus::Holding
                );
                if active != self.call_active {
                    self.call_active = active;
                    self.push_hal(HalCommand::SetAudioFocus {
                        stream: MzdAudioStream::Call,
                        active,
                    });
                    if active {
                        self.push_directive(DaemonDirective::PauseNativeUsbAudio);
                    } else {
                        self.push_directive(DaemonDirective::ResumeNativeUsbAudio);
                    }
                }
                self.call_timer.update(&call, now_ms);
                engine.handle_input(
                    KodoInput::CallTimerSync(self.call_timer.elapsed_secs(now_ms)),
                    now_s,
                );
            }
            ContinuityEvent::AltAudioState { active } => {
                if active != self.alt_audio_active {
                    self.alt_audio_active = active;
                    self.push_hal(HalCommand::SetAudioFocus {
                        stream: MzdAudioStream::Nav,
                        active,
                    });
                }
            }
            ContinuityEvent::RouteGuidance { guidance } => {
                self.handle_route_guidance(&guidance);
            }
            ContinuityEvent::OemIconRequested { .. } => {
                if let Some(ref icons) = self.oem_icons {
                    self.push_continuity(icons.to_set_oem_icons_command());
                }
            }
            ContinuityEvent::LocationControl { active, mask } => {
                self.location_streaming = active;
                self.location_mask = mask;
            }
            ContinuityEvent::RadioPriority { wifi_priority } => {
                if !(self.bt_pairing_active && wifi_priority) {
                    self.push_hal(HalCommand::SetRadioCoex { wifi_priority });
                }
            }
            ContinuityEvent::DiagDump {
                uptime_ms,
                errors,
                sessions_connected,
                truncated,
                lines,
                ..
            } => {
                gl_log!(
                    "CPRXD_DIAG_DUMP: uptime_ms={uptime_ms} errors={errors} sessions={sessions_connected} lines={} truncated={truncated}",
                    lines.len()
                );
            }
            ContinuityEvent::NightModeAck { .. }
            | ContinuityEvent::HidSetInputMode { .. }
            | ContinuityEvent::DisableBluetooth { .. } => {}
        }
    }

    fn handle_route_guidance(&mut self, g: &CarPlayRouteGuidance) {
        if g.route_state != CarPlayRouteState::Active {
            self.push_hal(HalCommand::ClearHud {
                source: HudGuidanceSource::Carplay,
            });
            return;
        }
        let maneuver = format!("{:?}", g.maneuver);
        let road = g.road_name.clone().filter(|r| !r.is_empty());
        self.push_hal(HalCommand::SetHudNav {
            source: HudGuidanceSource::Carplay,
            maneuver,
            distance_m: g.distance_to_maneuver_m.unwrap_or(0),
            road,
            speed_limit_kph: None,
        });
    }

    pub fn sync_local_screen_owner(
        &mut self,
        screen: Screen,
        now_ms: u64,
        _engine: &mut KodoEngine,
        _now_s: f64,
    ) {
        if !self.modes.carplay_connected() {
            return;
        }
        let mut req = ModeChangeRequest::default();
        if screen == Screen::CarPlay {
            self.carplay_focus_grace_until_ms = now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS);
            req.screen = Some(take_anytime(Entity::Controller));
            self.push_continuity(ContinuityCommand::ChangeModes { request: req });
            self.push_continuity(ContinuityCommand::RequestKeyframe);
            self.push_directive(DaemonDirective::SendLegacyKeyframe);
        } else if screen != Screen::Reverse {
            req.screen = Some(take_anytime(Entity::Accessory));
            self.push_continuity(ContinuityCommand::ChangeModes { request: req });
        }
    }

    pub fn focus_carplay(
        &mut self,
        deep_link_maps: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if !self.modes.carplay_connected() {
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), now_s);
            return;
        }
        self.carplay_focus_grace_until_ms = now_ms.saturating_add(CARPLAY_FOCUS_GRACE_MS);
        let req = ModeChangeRequest {
            screen: Some(take_anytime(Entity::Controller)),
            ..Default::default()
        };
        self.push_continuity(ContinuityCommand::ChangeModes { request: req });
        let url = if deep_link_maps {
            CarPlayUiUrl::Maps.as_url_str().to_string()
        } else {
            String::new()
        };
        self.push_continuity(ContinuityCommand::RequestUi { url });
        self.push_continuity(ContinuityCommand::RequestKeyframe);
        self.push_directive(DaemonDirective::SendLegacyKeyframe);
        self.push_directive(DaemonDirective::StopNativeUsbAudio);
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
    }

    pub fn return_from_carplay(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
        self.sync_local_screen_owner(Screen::Home, now_ms, engine, now_s);
    }

    pub fn on_native_nav_cancelled(&mut self, clear_hud: bool) {
        if clear_hud {
            self.push_hal(HalCommand::ClearHud {
                source: HudGuidanceSource::NativeMaps,
            });
        }
    }

    pub fn handle_button(
        &mut self,
        key: CarKey,
        pressed: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if pressed {
            if let Some((prev_k, prev_ms)) = self.last_button_press
                && prev_k == key
                && now_ms.saturating_sub(prev_ms) < BUTTON_DEBOUNCE_MS
            {
                return;
            }
            self.last_button_press = Some((key, now_ms));
        }

        if !pressed {
            if let Some(hk) = car_key_to_hard_key(key) {
                self.push_directive(DaemonDirective::ForwardKeyReleaseToKodo(hk));
            }
            let act = self.buttons.handle_button(key, false, now_ms, &self.modes);
            self.apply_route_action(act, now_ms, engine, now_s);
            return;
        }

        let act = self.buttons.handle_button(key, true, now_ms, &self.modes);
        if matches!(act, RouteAction::None) {
            if let Some(hk) = car_key_to_hard_key(key) {
                self.push_directive(DaemonDirective::ForwardToKodo(hk));
            }
        } else {
            self.apply_route_action(act, now_ms, engine, now_s);
        }
    }

    fn apply_route_action(
        &mut self,
        act: RouteAction,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        match act {
            RouteAction::EnterNative(dest) => {
                let target = match dest {
                    NativeDestination::Home => Screen::Home,
                    NativeDestination::Entertainment | NativeDestination::Favorites => Screen::Fm,
                    NativeDestination::Navigation => Screen::Maps,
                    NativeDestination::Settings => Screen::Settings,
                };
                engine.handle_input(KodoInput::GoScreen(target), now_s);
                self.sync_local_screen_owner(target, now_ms, engine, now_s);
            }
            RouteAction::EnterCarPlay { request_ui } => {
                self.focus_carplay(
                    matches!(request_ui, Some(CarPlayUiUrl::Maps)),
                    now_ms,
                    engine,
                    now_s,
                );
            }
            RouteAction::CarPlayRequestUi(url) => {
                self.push_continuity(ContinuityCommand::RequestUi {
                    url: url.as_url_str().to_string(),
                });
            }
            RouteAction::CarPlayHid(hid) => match hid {
                CarPlayHidAction::AcHomePulse => {
                    self.push_directive(DaemonDirective::CarPlayHidHome { pressed: true });
                    self.ac_home_release_at_ms = Some(now_ms.saturating_add(AC_HOME_PULSE_MS));
                }
                CarPlayHidAction::AcBack { pressed } => {
                    self.push_directive(DaemonDirective::CarPlayHidBack { pressed });
                }
                other => {
                    self.push_continuity(ContinuityCommand::SendHid { action: other });
                }
            },
            RouteAction::NativeBack => {
                self.push_directive(DaemonDirective::ForwardToKodo(HardKey::Back));
            }
            RouteAction::None | RouteAction::BlockedByReverse => {}
        }
    }

    fn apply_mode_effects(
        &mut self,
        effects: &[ModeEffect],
        _now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        for eff in effects {
            match eff {
                ModeEffect::FocusCarPlayScreen => {
                    if !self.reverse_borrowed && !self.bt_pairing_active {
                        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
                        self.push_directive(DaemonDirective::SendLegacyKeyframe);
                    }
                }
                ModeEffect::RequestCarPlayKeyframe => {
                    self.push_continuity(ContinuityCommand::RequestKeyframe);
                    self.push_directive(DaemonDirective::SendLegacyKeyframe);
                }
                ModeEffect::ShowNativeScreen | ModeEffect::ReturnToNativeHome => {
                    if !self.reverse_borrowed && engine.frame().screen == Screen::CarPlay {
                        engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
                    }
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
                _ => {}
            }
        }
    }

    /// 60 Hz non-blocking timer tick (AC Home pulse release, long-press timers, call timer, bench GNSS).
    pub fn tick(&mut self, now_ms: u64, engine: &mut KodoEngine, now_s: f64) {
        if let Some(rel_at) = self.ac_home_release_at_ms
            && now_ms >= rel_at
        {
            self.ac_home_release_at_ms = None;
            self.push_directive(DaemonDirective::CarPlayHidHome { pressed: false });
        }

        if let Some(drop_since) = self.video_drop_since_ms
            && now_ms.saturating_sub(drop_since) >= VIDEO_DISCONNECT_GRACE_MS
        {
            self.video_drop_since_ms = None;
            if !self.continuity_session_active && !self.prev_video_live {
                self.on_carplay_connected(false, now_ms, engine, now_s);
            }
        }

        let timed = self.buttons.tick(now_ms, &self.modes);
        if !matches!(timed, RouteAction::None) {
            self.apply_route_action(timed, now_ms, engine, now_s);
        }

        if self.call_active {
            engine.handle_input(
                KodoInput::CallTimerSync(self.call_timer.elapsed_secs(now_ms)),
                now_s,
            );
        }

        if self.location_streaming
            && let Some(ref mut feed) = self.bench_loc_feed
            && let Some(fix) = feed.tick(now_ms)
        {
            let nmea_sentences = encode_nmea_bundle(&fix, self.location_mask);
            self.push_continuity(ContinuityCommand::SendLocation {
                fix,
                nmea_sentences,
            });
        }
    }
}

pub const fn car_key_to_hard_key(key: CarKey) -> Option<HardKey> {
    match key {
        CarKey::Home => Some(HardKey::Home),
        CarKey::Back => Some(HardKey::Back),
        CarKey::Nav => Some(HardKey::Nav),
        CarKey::Music => Some(HardKey::Music),
        CarKey::CommanderPush => Some(HardKey::CommanderPush),
        CarKey::CommanderUp => Some(HardKey::Up),
        CarKey::CommanderDown => Some(HardKey::Down),
        CarKey::CommanderLeft => Some(HardKey::Left),
        CarKey::CommanderRight => Some(HardKey::Right),
        CarKey::SwcMute => Some(HardKey::Mute),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_carplay::ModeStateSnapshot;
    use greenlight_kodo::state::KodoAction;

    #[test]
    fn v1_silicon_p1_pairing_mode_blocks_bouncing_carplay_session_video_modes_and_wifi_coex() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);

        // 1. Existing paired phone is live in CarPlay
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert!(subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        subsys.outbox_continuity.clear();
        subsys.outbox_hal.clear();
        let _ = engine.drain_actions().count();

        // 2. Enter Pair New Phone: SetPairingMode(true) MUST precede DisconnectSession!
        subsys.on_set_pairing_mode(true);
        subsys.on_disconnect_carplay_session(
            Some("AA:BB:CC:DD:EE:FF".into()),
            false,
            true,
            2_000,
            &mut engine,
            2.0,
        );
        engine.disarm_boot_auto_launch();
        engine.set_pairing_state(true, 120.0, false, "Mazda Greenlight");
        assert!(subsys.is_bt_pairing_active());
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Home);

        let cmds: Vec<ContinuityCommand> = subsys.outbox_continuity.drain(..).collect();
        assert_eq!(
            cmds.first(),
            Some(&ContinuityCommand::SetPairingMode { active: true }),
            "SetPairingMode(true) must precede DisconnectSession on wire"
        );
        assert!(matches!(
            cmds.get(1),
            Some(ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: Some(mac),
            }) if mac == "AA:BB:CC:DD:EE:FF"
        ));
        subsys.outbox_hal.clear();
        let _ = engine.drain_actions().count();

        // 3. Simulate +1.92 s already-paired phone bounce: SessionState, ModesChanged,
        //    RadioPriority(wifi=true), live video frames, and cprxd Hello reconnect!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            3_920,
            &mut engine,
            3.92,
        );
        subsys.on_continuity_event(
            ContinuityEvent::ModesChanged {
                snapshot: ModeStateSnapshot {
                    carplay_connected: true,
                    screen_owner: Entity::Controller,
                    screen_permanent_owner: Entity::Controller,
                    screen_borrowed: false,
                    main_audio_owner: Entity::Controller,
                    main_audio_permanent_owner: Entity::Controller,
                    main_audio_borrowed: false,
                    turn_by_turn: None,
                    phone_call: None,
                    speech: None,
                    reverse_active: false,
                },
            },
            3_930,
            &mut engine,
            3.93,
        );
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            3_940,
            &mut engine,
            3.94,
        );
        assert!(!subsys.on_video_stream_live(true, 3_950, &mut engine, 3.95));
        subsys.on_continuity_event(
            ContinuityEvent::Hello {
                rx_version: "1.0".into(),
                capabilities: vec!["pairing_control".into()],
            },
            4_000,
            &mut engine,
            4.0,
        );

        assert!(subsys.is_bt_pairing_active());
        assert!(!subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::Home);
        assert!(engine.frame().pairing_active);
        let kodo_actions: Vec<KodoAction> = engine.drain_actions().collect();
        assert!(
            !kodo_actions
                .iter()
                .any(|a| matches!(a, KodoAction::CancelBtPairing { .. })),
            "bouncing CarPlay reconnect must NEVER emit CancelBtPairing: {kodo_actions:?}"
        );
        assert!(
            !subsys.outbox_hal.iter().any(|c| matches!(
                c,
                HalCommand::SetRadioCoex {
                    wifi_priority: true
                }
            )),
            "wifi_priority=true must be suppressed while BT pairing is active"
        );
        let bounce_cmds: Vec<ContinuityCommand> = subsys.outbox_continuity.drain(..).collect();
        assert!(
            bounce_cmds.contains(&ContinuityCommand::SetPairingMode { active: true }),
            "must re-assert SetPairingMode(true) on bounce and Hello"
        );
        assert!(
            bounce_cmds.contains(&ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: None,
            }),
            "must disconnect unwanted bouncing CarPlay session during BT pairing"
        );

        // 4. Close pairing window (e.g. new phone paired) -> new CarPlay session connects cleanly!
        subsys.on_set_pairing_mode(false);
        engine.set_pairing_state(false, 0.0, false, "Mazda Greenlight");
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("New iPhone".into()),
                wireless: true,
            },
            6_000,
            &mut engine,
            6.0,
        );
        assert!(!subsys.is_bt_pairing_active());
        assert!(subsys.modes.carplay_connected());
        assert_eq!(engine.frame().screen, Screen::CarPlay);
    }
}
