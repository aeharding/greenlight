//! CarPlay Continuity event bridge, ModeArbitrator reconciliation, call/speech/mic focus, and HUD guidance.

use super::{DaemonDirective, DaemonSubsystems};
use crate::pairing::{BluetoothBackend, PairingController};
use greenlight_carplay::modes::ResourceTransfer;
use greenlight_carplay::{
    BorrowReason, CarPlayRouteGuidance, ContinuityCommand, ContinuityEvent, Entity,
    ModeChangeRequest, ModeEffect, ModeStateSnapshot, ModeTransferType, ResourceConstraint,
    ResourceKind,
};
use greenlight_hal::{AudioStream as HalAudioStream, CarCommand, HudCommand};
use greenlight_hal_mazda_gen1::audio::AudioHardware;
use greenlight_hal_mazda_gen1::backlight::{BacklightSink, WakeTrigger};
use greenlight_hal_mazda_gen1::vip::{MSG_MIC_PWR_EN, VipMessage};
use greenlight_kodo::state::{KodoEngine, KodoInput, Screen, StackStr};
use std::time::{SystemTime, UNIX_EPOCH};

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

impl<A: AudioHardware, B: BacklightSink> DaemonSubsystems<A, B> {
    /// Update observed H.264/SHM CarPlay video stream liveness without falsely tearing down an
    /// active Continuity IPC session when video pauses while backgrounded or in Reverse (P0-5),
    /// and debounce legacy `video_live` `true -> false` drops by [`super::VIDEO_DISCONNECT_GRACE_MS`]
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
        if self.suppress_stale_video_until_session {
            if video_live {
                // Ignore stale DMABUF/SHM frames trailing a forced DisconnectSession teardown
                // until a genuinely NEW CarPlay SessionState(connected=true) arrives (Gate 5 Bug B).
                return false;
            }
            self.prev_video_live = false;
            self.video_drop_since_ms = None;
            if !self.continuity_hid_peer {
                // Legacy video-only test/fallback without Continuity IPC: once video actually
                // drains to false, allow a future fresh stream to reconnect cleanly.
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

    /// Tear down the active CarPlay Wi-Fi RTSP/iAP2 session in `carplay-rx` (v3.7.0+) and clear
    /// `/var/lib/greenlight/carplay/bt-last.txt` when forgetting a paired phone or clearing all
    /// pairings (Drive #8 — eliminates the post-Forget `"Discoverability Paused"` loop!).
    pub fn on_disconnect_carplay_session(
        &mut self,
        bt_mac: Option<String>,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.on_disconnect_carplay_session_with_opts(
            bt_mac,
            true,
            force_local_teardown,
            now_ms,
            engine,
            now_s,
        );
    }

    /// Tear down the active CarPlay Wi-Fi RTSP/iAP2 session with explicit `clear_bt_last` control:
    /// - `clear_bt_last = true` on Forget / Clear All Pairings
    /// - `clear_bt_last = false` on non-destructive Disconnect, 1-step phone switch, or pairing handoff
    pub fn on_disconnect_carplay_session_with_opts(
        &mut self,
        bt_mac: Option<String>,
        clear_bt_last: bool,
        force_local_teardown: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        gl_log!(
            "CARPLAY_DISCONNECT_SESSION: bt_mac={bt_mac:?} clear_bt_last={clear_bt_last} force_local={force_local_teardown}"
        );
        self.push_continuity(ContinuityCommand::DisconnectSession {
            clear_bt_last,
            bt_mac,
        });
        if force_local_teardown {
            self.suppress_stale_video_until_session = true;
            self.continuity_session_active = false;
            self.prev_video_live = false;
            self.video_drop_since_ms = None;
            self.on_carplay_connected(false, now_ms, engine, now_s);
        }
    }

    /// Unified Bluetooth pairing entry point for BOTH `KodoAction::StartBtPairing` (UI
    /// *Settings -> Pair New Phone* / *Home -> Pair*) and `UiEvent::SetBtPairing(true)`
    /// (`glctl pair`):
    /// 1. Optionally moves Kodo to `Screen::CarPlayStandby` (`go_carplay_standby = true` for
    ///    `glctl pair`) BEFORE `start_pairing()` so `set_pairing_state(true, ...)` latches
    ///    `StandbyMode::Pairing`.
    /// 2. Gracefully disconnects any active or connecting phone (preserving bonds).
    /// 3. **Always** emits `ContinuityCommand::DisconnectSession { clear_bt_last: false, bt_mac }`
    ///    — even when `carplay_live == false` (e.g. during `cprxd`'s pre-live Wi-Fi handoff /
    ///    8 s connect-watchdog window where `bt_coex_state == 0`!) — so `cprxd` unconditionally
    ///    restores `bt_coex_state = 1` and pauses `_carplay-ctrl` mDNS auto-invites before BlueZ
    ///    opens the 120 s Discoverable window.
    /// 4. Starts the bounded 120 s Bluetooth Discoverable + Pairable window.
    ///
    /// Returns `true` when an active CarPlay session was torn down locally so the Linux
    /// supervisor also clears local DMABUF/SHM CarPlay video immediately.
    pub fn begin_bt_pairing_with_handoff<P: BluetoothBackend>(
        &mut self,
        pairing: &mut PairingController<P>,
        go_carplay_standby: bool,
        now_ms: u64,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> bool {
        if go_carplay_standby {
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), now_s);
        }
        let outcome = pairing.disconnect_active_for_handoff(engine);
        let bt_mac = outcome.as_ref().and_then(|o| o.bt_mac.clone());
        let force_local_teardown =
            outcome.as_ref().is_some_and(|o| o.was_active) || self.modes.carplay_connected();
        self.on_disconnect_carplay_session_with_opts(
            bt_mac,
            false,
            force_local_teardown,
            now_ms,
            engine,
            now_s,
        );
        pairing.start_pairing(now_ms, engine);
        force_local_teardown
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
            self.push_nav_gain_to_carplay();
            engine.handle_input(KodoInput::CarPlayConnected(true), now_s);
            // If Kodo auto-focused CarPlay on boot, mirror permanent screen ownership into ModeArbitrator
            if engine.frame().screen == Screen::CarPlay {
                self.arm_carplay_focus_grace(now_ms);
                let eff = self
                    .modes
                    .take_resource(ResourceKind::Screen, Entity::Controller);
                self.apply_mode_effects(&eff, now_ms, engine, now_s);
                self.carplay_initial_focus_done = true;
            }
        } else {
            self.remote_screen_borrow_owner = None;
            self.remote_audio_borrow_owner = None;
            self.carplay_initial_focus_done = false;
            self.carplay_focus_grace_until_ms = None;
            self.video_drop_since_ms = None;
            self.swallowing_wake_key = None;
            let effects = self.modes.on_carplay_disconnected();
            self.night_sync.on_carplay_disconnected();
            self.call_timer.clear();
            self.release_nav_focus_if_active(now_ms, engine, now_s);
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
            self.carplay_initial_focus_done = true;
            if target == Entity::Controller {
                self.arm_carplay_focus_grace(now_ms);
            } else {
                self.carplay_focus_grace_until_ms = None;
            }
            let effects = self.modes.take_resource(ResourceKind::Screen, target);
            // Drive #9 hot-screen: strips Screen Take so AirPlay Screen TCP stays live & hot!
            self.forward_mode_changes(effects);
            if target == Entity::Controller {
                // Keep iOS on its active app (e.g. Maps/Spotify) — send RequestKeyframe only!
                self.push_continuity(ContinuityCommand::RequestKeyframe);
            }
            let _ = (engine, now_s);
        }
    }

    fn send_continuity_bootstrap(&mut self) {
        self.push_continuity(ContinuityCommand::SetNightMode {
            enabled: self.night_sync.effective_night_mode(),
        });
        if let Some(ref icons) = self.oem_icons {
            self.push_continuity(icons.to_set_oem_icons_command());
        }
        self.push_nav_gain_to_carplay();
    }

    /// Advertise current Night Mode and validated Mazda OEM icons immediately when a new
    /// `greenlight-carplay-rx` client connects on `/run/greenlight/carplay-continuity.sock`.
    pub fn on_continuity_client_accepted(&mut self) {
        self.continuity_hid_peer = true;
        self.send_continuity_bootstrap();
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
        self.carplay_initial_focus_done = false;
        self.carplay_focus_grace_until_ms = None;
        if self.continuity_session_active {
            self.continuity_session_active = false;
            if !self.prev_video_live {
                self.on_carplay_connected(false, now_ms, engine, now_s);
            }
        }
    }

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
                gl_log!(
                    "GREENLIGHT_CARPLAY_CONTINUITY_HELLO: rx={rx_version} caps={capabilities:?}"
                );
                // Immediately advertise current Night Mode + Mazda OEM return icons!
                self.send_continuity_bootstrap();
            }
            ContinuityEvent::SessionState {
                connected,
                device_name,
                wireless,
            } => {
                if connected {
                    self.suppress_stale_video_until_session = false;
                }
                self.continuity_session_active = connected;
                gl_log!(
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
                    let owner = now_timer.then_some(Entity::Controller);
                    let effects = self.modes.set_phone_call(owner);
                    self.apply_mode_effects(&effects, now_ms, engine, now_s);
                }
                self.sync_call_and_speech_effects(now_ms, engine, now_s);
            }
            ContinuityEvent::OemIconRequested { sizes_px } => {
                gl_log!("GREENLIGHT_CARPLAY_OEM_ICON_REQ: sizes={sizes_px:?}");
                if let Some(ref icons) = self.oem_icons {
                    self.push_continuity(icons.to_set_oem_icons_command());
                }
            }
            ContinuityEvent::NightModeAck { enabled } => {
                gl_log!("GREENLIGHT_CARPLAY_NIGHT_MODE_ACK: enabled={enabled}");
            }
            ContinuityEvent::LocationControl { active, mask } => {
                self.location_active = active;
                self.location_mask = mask;
                gl_log!(
                    "GREENLIGHT_CARPLAY_LOCATION_CTRL: active={active} mask={mask:?} bench_gps={}",
                    self.bench_gps_feed.is_some()
                );
            }
            ContinuityEvent::HidSetInputMode { uuid, mode } => {
                gl_log!("GREENLIGHT_CARPLAY_HID_INPUT_MODE: uuid={uuid} mode={mode:?}");
            }
            ContinuityEvent::DisableBluetooth { device_id } => {
                gl_log!("GREENLIGHT_CARPLAY_DISABLE_BT: device_id={device_id}");
            }
            ContinuityEvent::AltAudioState { active } => {
                gl_log!("GREENLIGHT_CARPLAY_ALT_AUDIO: active={active}");
                if active {
                    if !self.last_nav_focus {
                        self.last_nav_focus = true;
                        let _ = self.audio.request_focus(HalAudioStream::Navigation, now_ms);
                        self.sync_audio_to_kodo(now_ms, false, engine, now_s);
                    }
                } else if self.last_nav_focus {
                    self.last_nav_focus = false;
                    let _ = self.audio.release_focus(HalAudioStream::Navigation, now_ms);
                    self.sync_audio_to_kodo(now_ms, false, engine, now_s);
                }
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
            if self.suppress_stale_video_until_session {
                return;
            }
            self.continuity_session_active = true;
            self.on_carplay_connected(true, now_ms, engine, now_s);
        } else if !snap.carplay_connected && self.modes.carplay_connected() {
            self.continuity_session_active = false;
            self.on_carplay_connected(false, now_ms, engine, now_s);
            return;
        }

        if snap.screen_permanent_owner == Entity::Controller {
            // Remote iPhone confirmed CarPlay screen ownership — clear focus grace immediately so
            // a Mazda OEM Return Icon tap exits cleanly even moments later!
            self.carplay_focus_grace_until_ms = None;
        }

        let mut req = ModeChangeRequest::default();
        if snap.screen_permanent_owner != self.modes.screen_permanent_owner() {
            let allow_remote_screen_take = match snap.screen_permanent_owner {
                Entity::Controller => {
                    // Drive #9 hot-screen (`GL_OEM_RETURN_TAKE_SCREEN=0`): iOS keeps permanent
                    // `Controller` Screen ownership while the driver views Greenlight Home/Settings/FM.
                    // Auto-focus CarPlay from `ModesChanged(Controller)` at most ONCE per session;
                    // ignore all subsequent repeated `Controller` snapshots (audio/TBT/Siri echoes)
                    // so unrelated iOS updates never yank the driver off native screens!
                    // (Phone calls & Siri still auto-focus via transient Screen borrows.)
                    !self.carplay_initial_focus_done
                }
                Entity::Accessory => {
                    // Discrete Mazda OEM Return Icon tap (`GL_OEM_RETURN_TAKE_SCREEN=0` emits
                    // `ModesChanged(Accessory)` on every tap without tearing down AirPlay Screen TCP):
                    // switch CarPlay -> Greenlight Home whenever outside the post-focus grace window,
                    // supporting repeat OEM Return taps #2/#3/#N even without an intervening
                    // `ModesChanged(Controller)` snapshot!
                    let in_grace = self
                        .carplay_focus_grace_until_ms
                        .is_some_and(|until| now_ms < until);
                    !in_grace
                }
            };
            if allow_remote_screen_take {
                req.screen = Some(take_anytime(snap.screen_permanent_owner));
                self.carplay_initial_focus_done = true;
            }
        } else if snap.screen_permanent_owner == Entity::Controller {
            self.carplay_initial_focus_done = true;
        }
        if snap.main_audio_permanent_owner != self.modes.main_audio_permanent_owner() {
            req.main_audio = Some(take_anytime(snap.main_audio_permanent_owner));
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
            borrow_req.screen = Some(transient_transfer(
                ModeTransferType::Borrow,
                snap.screen_owner,
            ));
            self.remote_screen_borrow_owner = Some(snap.screen_owner);
        } else if !snap.screen_borrowed
            && let Some(prev_owner) = self.remote_screen_borrow_owner.take()
        {
            borrow_req.screen = Some(transient_transfer(ModeTransferType::Unborrow, prev_owner));
        }
        if snap.main_audio_borrowed
            && !cur.main_audio_borrowed
            && snap.main_audio_owner != snap.main_audio_permanent_owner
        {
            borrow_req.main_audio = Some(transient_transfer(
                ModeTransferType::Borrow,
                snap.main_audio_owner,
            ));
            self.remote_audio_borrow_owner = Some(snap.main_audio_owner);
        } else if !snap.main_audio_borrowed
            && let Some(prev_owner) = self.remote_audio_borrow_owner.take()
        {
            borrow_req.main_audio =
                Some(transient_transfer(ModeTransferType::Unborrow, prev_owner));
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
        _engine: &mut KodoEngine,
        _now_s: f64,
    ) {
        let hud_cmd = guidance.to_hud_command();
        self.push_hal(CarCommand::Hud(hud_cmd));

        // Visual iAP2 turn-by-turn proximity wakes a night-dimmed screen (`wake_for_nav`),
        // but MUST NOT hijack `AudioDspRouter` onto `HalAudioStream::Navigation`: visual
        // route guidance stays active continuously during music playback even when no voice
        // prompt is speaking, which previously pinned the Bose volume HUD to "Nav Vol 4".
        let wake_nav = guidance.should_wake_night_screen(self.nav_wake_threshold_m);
        let _ = self.backlight.set_nav_maneuver_active(wake_nav, now_ms);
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

    pub(super) fn apply_mode_effects(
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
                    self.release_nav_focus_if_active(now_ms, engine, now_s);
                }
                ModeEffect::ClearActiveCall => {
                    self.call_timer.clear();
                    self.last_call_secs_pushed = None;
                    engine.handle_input(KodoInput::CallTimerSync(None), now_s);
                }
                ModeEffect::CancelNativeNavigation => {}
                ModeEffect::SendModeChange(req) => {
                    self.push_continuity_mode_change(req.clone());
                }
            }
        }
    }
}
