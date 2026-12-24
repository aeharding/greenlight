//! Apple CarPlay Modes & Resource Arbitration Engine + Smart Physical Button Router.
//!
//! Implements full CarPlay resource ownership (`screen`, `mainAudio`, `turnByTurn`,
//! `phoneCall`, `speech`) with **Take vs. Borrow/Unborrow** semantics per Issue #2,
//! unconditional FMVSS 111 Reverse camera priority, and deterministic short/long press
//! routing for Mazda Commander hardware buttons.

use mzd_protocol::CarKey;
use serde::{Deserialize, Serialize};

/// Default long-press threshold for the Mazda Commander `Home` button (~600 ms, Issue #2).
pub const DEFAULT_LONG_PRESS_MS: u64 = 600;

// ── USB HID Usage Page & Usage Constants (Apple CarPlay HID Specification) ────

/// USB HID Consumer Usage Page (`0x000C`).
pub const HID_CONSUMER_PAGE: u16 = 0x000C;
/// Apple CarPlay Home (`AC Home` — toggles App Grid <-> Dashboard inside CarPlay).
pub const HID_USAGE_AC_HOME: u16 = 0x0223;
/// Apple CarPlay Back (`AC Back`).
pub const HID_USAGE_AC_BACK: u16 = 0x0224;
/// Media next track (`Scan Next Track`).
pub const HID_USAGE_SCAN_NEXT_TRACK: u16 = 0x00B5;
/// Media previous track (`Scan Previous Track`).
pub const HID_USAGE_SCAN_PREV_TRACK: u16 = 0x00B6;
/// Media play/pause (`Play/Pause`).
pub const HID_USAGE_PLAY_PAUSE: u16 = 0x00CD;
/// Siri / Voice recognition (`Voice Command`).
pub const HID_USAGE_VOICE_COMMAND: u16 = 0x00CF;

/// USB HID Telephony Device Usage Page (`0x000B`).
pub const HID_TELEPHONY_PAGE: u16 = 0x000B;
/// Answer / active call hook switch (`Hook Switch`).
pub const HID_USAGE_HOOK_SWITCH: u16 = 0x0020;
/// Reject / end call (`Drop`).
pub const HID_USAGE_DROP_CALL: u16 = 0x0026;

// ── Core CarPlay Modes & Resource Types ───────────────────────────────────────

/// Owner of a CarPlay resource or application state (Apple CarPlay Modes terminology).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Entity {
    /// Apple iPhone / CarPlay controller.
    Controller,
    /// Mazda CMU / Greenlight OS native accessory.
    Accessory,
}

/// Transferable CarPlay hardware resources (`screen`, `mainAudio`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum ResourceKind {
    Screen,
    MainAudio,
}

/// Exclusive CarPlay application states (`turnByTurn`, `phoneCall`, `speech`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum AppStateKind {
    TurnByTurn,
    PhoneCall,
    Speech,
}

/// Speech recognition / TTS sub-state for the `speech` app state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum SpeechMode {
    Speaking,
    Recognizing,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct SpeechState {
    pub entity: Entity,
    pub mode: SpeechMode,
}

/// Apple CarPlay `/modes` transfer semantic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum ModeTransferType {
    /// Permanent transfer: replaces the base owner (last-started wins).
    Take,
    /// Transient borrow: temporarily overrides effective owner until [`ModeTransferType::Unborrow`].
    Borrow,
    /// Releases a prior transient borrow, restoring the next-highest borrow or permanent owner.
    Unborrow,
}

/// Apple CarPlay resource take/unborrow constraint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum ResourceConstraint {
    Anytime,
    UserInitiated,
    Never,
}

/// Semantic reason for a transient resource borrow, carrying a deterministic priority.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum BorrowReason {
    /// FMVSS 111 backup camera (priority 100 — unconditional top safety priority).
    ReverseCamera,
    /// Active / incoming phone call (priority 70).
    PhoneCall,
    /// Siri / native voice assistant (priority 60).
    Speech,
    /// Transient turn-by-turn maneuver alert / duck (priority 40).
    NavPrompt,
    /// General temporary overlay or chime (priority 20).
    TransientUi,
}

impl BorrowReason {
    /// Numeric priority (higher wins when overlapping borrows contend for the same resource).
    pub const fn priority(self) -> u8 {
        match self {
            Self::ReverseCamera => 100,
            Self::PhoneCall => 70,
            Self::Speech => 60,
            Self::NavPrompt => 40,
            Self::TransientUi => 20,
        }
    }
}

/// Active transient borrow entry stored in a resource's borrow stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BorrowEntry {
    pub entity: Entity,
    pub reason: BorrowReason,
    pub seq: u64,
}

/// Wire request representing an Apple CarPlay `/command changeModes` transition.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModeChangeRequest {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub screen: Option<ResourceTransfer>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub main_audio: Option<ResourceTransfer>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub turn_by_turn: Option<Option<Entity>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub phone_call: Option<Option<Entity>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub speech: Option<Option<SpeechState>>,
}

/// Single resource transfer clause inside [`ModeChangeRequest`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResourceTransfer {
    pub transfer: ModeTransferType,
    pub entity: Entity,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<BorrowReason>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub take_constraint: Option<ResourceConstraint>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub borrow_constraint: Option<ResourceConstraint>,
}

/// Immutable snapshot of all 5 CarPlay mode domains for IPC sync and UI inspection.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModeStateSnapshot {
    pub carplay_connected: bool,
    pub screen_owner: Entity,
    pub screen_permanent_owner: Entity,
    pub screen_borrowed: bool,
    pub main_audio_owner: Entity,
    pub main_audio_permanent_owner: Entity,
    pub main_audio_borrowed: bool,
    pub turn_by_turn: Option<Entity>,
    pub phone_call: Option<Entity>,
    pub speech: Option<SpeechState>,
    pub reverse_active: bool,
}

/// Side-effect directives emitted by [`ModeArbitrator`] for `greenlightd` & `cprxd`.
#[must_use]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ModeEffect {
    /// Switch compositor primary plane to CarPlay video stream.
    FocusCarPlayScreen,
    /// Request an immediate H.264 IDR keyframe from CarPlay so CODA960 renders cleanly.
    RequestCarPlayKeyframe,
    /// Switch compositor plane to native Greenlight UI (not Reverse).
    ShowNativeScreen,
    /// FMVSS 111 unconditional backup camera activation (0 ms cut).
    ShowReverseCamera,
    /// CarPlay disconnected while showing CarPlay — return cleanly to native Home.
    ReturnToNativeHome,
    /// Permanently stop native FM/USB playback (`mainAudio` taken by CarPlay).
    StopNativeAudio,
    /// Transiently pause/duck native FM/USB playback (`mainAudio` borrowed by Call/Siri).
    PauseNativeAudio,
    /// Resume previously paused native FM/USB playback after transient borrow ends.
    ResumeNativeAudio,
    /// Cancel native OSM navigation route because CarPlay took `turnByTurn`.
    CancelNativeNavigation,
    /// Clear pop-up HUD guidance (CarPlay route ended or CarPlay disconnected).
    ClearHudGuidance,
    /// Clear active call timer state (CarPlay disconnected during call).
    ClearActiveCall,
    /// Forward an Apple CarPlay `/command changeModes` update to `greenlight-carplay-rx`.
    SendModeChange(ModeChangeRequest),
}

#[derive(Debug, Clone)]
struct ResourceSlot {
    permanent_owner: Entity,
    borrows: Vec<BorrowEntry>,
}

impl ResourceSlot {
    fn new(owner: Entity) -> Self {
        Self {
            permanent_owner: owner,
            borrows: Vec::new(),
        }
    }

    fn effective_owner(&self) -> Entity {
        self.borrows
            .iter()
            .max_by_key(|b| (b.reason.priority(), b.seq))
            .map(|b| b.entity)
            .unwrap_or(self.permanent_owner)
    }

    fn upsert_borrow(&mut self, entry: BorrowEntry) {
        if let Some(existing) = self
            .borrows
            .iter_mut()
            .find(|b| b.entity == entry.entity && b.reason == entry.reason)
        {
            *existing = entry;
        } else {
            self.borrows.push(entry);
        }
    }

    fn remove_borrow(&mut self, entity: Entity, reason: BorrowReason) -> bool {
        let before = self.borrows.len();
        self.borrows
            .retain(|b| !(b.entity == entity && b.reason == reason));
        self.borrows.len() != before
    }

    fn remove_entity_borrows(&mut self, entity: Entity) -> bool {
        let before = self.borrows.len();
        self.borrows.retain(|b| b.entity != entity);
        self.borrows.len() != before
    }
}

/// Deterministic CarPlay Modes & Resource Arbitration state machine.
///
/// Enforces:
/// - **FMVSS 111 Unconditional Reverse Lockout:** hardware Reverse is held in a private
///   `reverse_engaged` flag exclusively controlled by [`ModeArbitrator::set_reverse_engaged`];
///   remote or local `Borrow`/`Unborrow` transfers targeting `ReverseCamera` are unconditionally
///   rejected so CarPlay can never cancel or hijack the backup camera.
/// - **Last-started wins** for permanent `Take` on `screen` and `mainAudio`.
/// - **Priority borrow stack** keyed by `(Entity, BorrowReason)` so overlapping Phone Call (70),
///   Siri (60), and Nav prompts (40) always resolve and restore cleanly without cross-entity clashes.
/// - **Mutual exclusion** on `turnByTurn` so CarPlay Maps and Native OSM never speak simultaneously.
#[derive(Debug, Clone)]
pub struct ModeArbitrator {
    carplay_connected: bool,
    reverse_engaged: bool,
    pending_screen_take_sync: bool,
    screen: ResourceSlot,
    main_audio: ResourceSlot,
    turn_by_turn: Option<Entity>,
    phone_call: Option<Entity>,
    speech: Option<SpeechState>,
    native_audio_paused_by_borrow: bool,
    next_seq: u64,
}

impl Default for ModeArbitrator {
    fn default() -> Self {
        Self::new()
    }
}

impl ModeArbitrator {
    pub fn new() -> Self {
        Self {
            carplay_connected: false,
            reverse_engaged: false,
            pending_screen_take_sync: false,
            screen: ResourceSlot::new(Entity::Accessory),
            main_audio: ResourceSlot::new(Entity::Accessory),
            turn_by_turn: None,
            phone_call: None,
            speech: None,
            native_audio_paused_by_borrow: false,
            next_seq: 1,
        }
    }

    pub fn carplay_connected(&self) -> bool {
        self.carplay_connected
    }

    pub fn screen_owner(&self) -> Entity {
        if self.reverse_engaged {
            Entity::Accessory
        } else {
            self.screen.effective_owner()
        }
    }

    pub fn screen_permanent_owner(&self) -> Entity {
        self.screen.permanent_owner
    }

    pub fn main_audio_owner(&self) -> Entity {
        self.main_audio.effective_owner()
    }

    pub fn main_audio_permanent_owner(&self) -> Entity {
        self.main_audio.permanent_owner
    }

    pub fn turn_by_turn_owner(&self) -> Option<Entity> {
        self.turn_by_turn
    }

    pub fn phone_call_owner(&self) -> Option<Entity> {
        self.phone_call
    }

    pub fn speech_state(&self) -> Option<SpeechState> {
        self.speech
    }

    pub fn is_reverse_active(&self) -> bool {
        self.reverse_engaged
    }

    pub fn is_borrowed(&self, resource: ResourceKind) -> bool {
        match resource {
            ResourceKind::Screen => self.reverse_engaged || !self.screen.borrows.is_empty(),
            ResourceKind::MainAudio => !self.main_audio.borrows.is_empty(),
        }
    }

    pub fn active_borrows(&self, resource: ResourceKind) -> &[BorrowEntry] {
        match resource {
            ResourceKind::Screen => &self.screen.borrows,
            ResourceKind::MainAudio => &self.main_audio.borrows,
        }
    }

    pub fn snapshot(&self) -> ModeStateSnapshot {
        ModeStateSnapshot {
            carplay_connected: self.carplay_connected,
            screen_owner: self.screen_owner(),
            screen_permanent_owner: self.screen.permanent_owner,
            screen_borrowed: self.is_borrowed(ResourceKind::Screen),
            main_audio_owner: self.main_audio_owner(),
            main_audio_permanent_owner: self.main_audio.permanent_owner,
            main_audio_borrowed: self.is_borrowed(ResourceKind::MainAudio),
            turn_by_turn: self.turn_by_turn,
            phone_call: self.phone_call,
            speech: self.speech,
            reverse_active: self.reverse_engaged,
        }
    }

    fn alloc_seq(&mut self) -> u64 {
        let s = self.next_seq;
        self.next_seq = self.next_seq.wrapping_add(1).max(1);
        s
    }

    /// Marks the CarPlay session connected. Does NOT hijack `screen` if the driver is on another view.
    pub fn on_carplay_connected(&mut self) -> Vec<ModeEffect> {
        self.carplay_connected = true;
        Vec::new()
    }

    /// Cleanly tears down all `Controller`-owned resources, borrows, call state, and TBT guidance.
    pub fn on_carplay_disconnected(&mut self) -> Vec<ModeEffect> {
        self.carplay_connected = false;
        self.pending_screen_take_sync = false;
        let mut effects = Vec::new();

        let prev_screen = self.screen_owner();
        let prev_audio = self.main_audio.effective_owner();

        self.screen.remove_entity_borrows(Entity::Controller);
        self.main_audio.remove_entity_borrows(Entity::Controller);
        if self.screen.permanent_owner == Entity::Controller {
            self.screen.permanent_owner = Entity::Accessory;
        }
        if self.main_audio.permanent_owner == Entity::Controller {
            self.main_audio.permanent_owner = Entity::Accessory;
        }

        if self.turn_by_turn == Some(Entity::Controller) {
            self.turn_by_turn = None;
            effects.push(ModeEffect::ClearHudGuidance);
        }
        if self.phone_call == Some(Entity::Controller) {
            self.phone_call = None;
            effects.push(ModeEffect::ClearActiveCall);
        }
        if self.speech.map(|s| s.entity) == Some(Entity::Controller) {
            self.speech = None;
        }

        if prev_screen == Entity::Controller && !self.reverse_engaged {
            effects.push(ModeEffect::ReturnToNativeHome);
        }
        if self.native_audio_paused_by_borrow {
            self.native_audio_paused_by_borrow = false;
            if prev_audio == Entity::Controller && self.main_audio_owner() == Entity::Accessory {
                effects.push(ModeEffect::ResumeNativeAudio);
            }
        }

        effects
    }

    /// Permanent resource takeover (`Take`): last-started wins for the base owner.
    ///
    /// If hardware Reverse or a higher-priority transient borrow (such as `PhoneCall`) is active
    /// on `resource`, `permanent_owner` is updated immediately so unborrowing lands on the new
    /// owner without preempting the active safety/call borrow.
    pub fn take_resource(&mut self, resource: ResourceKind, entity: Entity) -> Vec<ModeEffect> {
        self.take_resource_inner(resource, entity, false)
    }

    fn take_resource_inner(
        &mut self,
        resource: ResourceKind,
        entity: Entity,
        from_remote: bool,
    ) -> Vec<ModeEffect> {
        if entity == Entity::Controller && !self.carplay_connected {
            return Vec::new();
        }
        let mut effects = Vec::new();
        match resource {
            ResourceKind::Screen => {
                let prev_eff = self.screen_owner();
                self.screen.permanent_owner = entity;
                let new_eff = self.screen_owner();
                self.push_screen_transition_effects(prev_eff, new_eff, &mut effects);
                if !from_remote && self.carplay_connected {
                    if self.reverse_engaged {
                        self.pending_screen_take_sync = true;
                    } else {
                        self.pending_screen_take_sync = false;
                        effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                            screen: Some(ResourceTransfer {
                                transfer: ModeTransferType::Take,
                                entity,
                                reason: None,
                                take_constraint: Some(ResourceConstraint::Anytime),
                                borrow_constraint: Some(ResourceConstraint::Anytime),
                            }),
                            ..Default::default()
                        }));
                    }
                }
            }
            ResourceKind::MainAudio => {
                let prev_perm = self.main_audio.permanent_owner;
                let prev_eff = self.main_audio.effective_owner();
                self.main_audio.permanent_owner = entity;
                let new_eff = self.main_audio.effective_owner();

                if prev_perm == Entity::Accessory && entity == Entity::Controller {
                    // Permanent Take by CarPlay stops native FM/USB permanently (never auto-resumed),
                    // even if a transient borrow (Siri/Call) was already holding effective MainAudio.
                    self.native_audio_paused_by_borrow = false;
                    effects.push(ModeEffect::StopNativeAudio);
                } else if entity == Entity::Controller {
                    self.native_audio_paused_by_borrow = false;
                    if prev_eff == Entity::Accessory && new_eff == Entity::Controller {
                        effects.push(ModeEffect::StopNativeAudio);
                    }
                } else if prev_perm == Entity::Controller && entity == Entity::Accessory {
                    // Permanent MainAudio returned to native Accessory. If a Controller borrow still
                    // holds effective audio (e.g., active Siri/Call), mark paused so unborrow resumes.
                    self.native_audio_paused_by_borrow = new_eff == Entity::Controller;
                    if !from_remote && self.carplay_connected {
                        effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                            main_audio: Some(ResourceTransfer {
                                transfer: ModeTransferType::Take,
                                entity: Entity::Accessory,
                                reason: None,
                                take_constraint: Some(ResourceConstraint::Anytime),
                                borrow_constraint: Some(ResourceConstraint::Anytime),
                            }),
                            ..Default::default()
                        }));
                    }
                } else if !from_remote
                    && prev_eff == Entity::Controller
                    && new_eff == Entity::Accessory
                    && self.carplay_connected
                {
                    effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                        main_audio: Some(ResourceTransfer {
                            transfer: ModeTransferType::Take,
                            entity: Entity::Accessory,
                            reason: None,
                            take_constraint: Some(ResourceConstraint::Anytime),
                            borrow_constraint: Some(ResourceConstraint::Anytime),
                        }),
                        ..Default::default()
                    }));
                }
            }
        }
        effects
    }

    /// Acquires a transient resource borrow tagged with `(entity, reason)`.
    ///
    /// Rejects `BorrowReason::ReverseCamera` (FMVSS 111: Reverse is hardware-owned exclusively
    /// through [`Self::set_reverse_engaged`]).
    pub fn borrow_resource(
        &mut self,
        resource: ResourceKind,
        entity: Entity,
        reason: BorrowReason,
    ) -> Vec<ModeEffect> {
        self.borrow_resource_inner(resource, entity, reason, false)
    }

    fn borrow_resource_inner(
        &mut self,
        resource: ResourceKind,
        entity: Entity,
        reason: BorrowReason,
        from_remote: bool,
    ) -> Vec<ModeEffect> {
        // FMVSS 111 lockout: ReverseCamera can ONLY be controlled by hardware set_reverse_engaged.
        if reason == BorrowReason::ReverseCamera {
            return Vec::new();
        }
        if entity == Entity::Controller && !self.carplay_connected {
            return Vec::new();
        }
        let seq = self.alloc_seq();
        let entry = BorrowEntry {
            entity,
            reason,
            seq,
        };
        let mut effects = Vec::new();
        match resource {
            ResourceKind::Screen => {
                let prev_eff = self.screen_owner();
                self.screen.upsert_borrow(entry);
                let new_eff = self.screen_owner();
                self.push_screen_transition_effects(prev_eff, new_eff, &mut effects);
                if !from_remote
                    && entity == Entity::Accessory
                    && prev_eff == Entity::Controller
                    && new_eff == Entity::Accessory
                    && self.carplay_connected
                {
                    effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                        screen: Some(ResourceTransfer {
                            transfer: ModeTransferType::Borrow,
                            entity: Entity::Accessory,
                            reason: Some(reason),
                            take_constraint: None,
                            borrow_constraint: None,
                        }),
                        ..Default::default()
                    }));
                }
            }
            ResourceKind::MainAudio => {
                let prev_eff = self.main_audio.effective_owner();
                self.main_audio.upsert_borrow(entry);
                let new_eff = self.main_audio.effective_owner();
                if prev_eff == Entity::Accessory && new_eff == Entity::Controller {
                    self.native_audio_paused_by_borrow = true;
                    effects.push(ModeEffect::PauseNativeAudio);
                } else if !from_remote
                    && prev_eff == Entity::Controller
                    && new_eff == Entity::Accessory
                    && self.carplay_connected
                {
                    effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                        main_audio: Some(ResourceTransfer {
                            transfer: ModeTransferType::Borrow,
                            entity: Entity::Accessory,
                            reason: Some(reason),
                            take_constraint: None,
                            borrow_constraint: None,
                        }),
                        ..Default::default()
                    }));
                }
            }
        }
        effects
    }

    /// Releases a prior transient borrow for `(entity, reason)`, restoring the next-highest borrow
    /// or permanent owner cleanly. Rejects `BorrowReason::ReverseCamera` (FMVSS 111).
    pub fn unborrow_resource(
        &mut self,
        resource: ResourceKind,
        entity: Entity,
        reason: BorrowReason,
    ) -> Vec<ModeEffect> {
        self.unborrow_resource_inner(resource, entity, reason, false)
    }

    fn unborrow_resource_inner(
        &mut self,
        resource: ResourceKind,
        entity: Entity,
        reason: BorrowReason,
        from_remote: bool,
    ) -> Vec<ModeEffect> {
        if reason == BorrowReason::ReverseCamera {
            return Vec::new();
        }
        let mut effects = Vec::new();
        match resource {
            ResourceKind::Screen => {
                let prev_eff = self.screen_owner();
                if !self.screen.remove_borrow(entity, reason) {
                    return effects;
                }
                let new_eff = self.screen_owner();
                self.push_screen_transition_effects(prev_eff, new_eff, &mut effects);
                if !from_remote
                    && entity == Entity::Accessory
                    && prev_eff == Entity::Accessory
                    && new_eff == Entity::Controller
                    && self.carplay_connected
                {
                    effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                        screen: Some(ResourceTransfer {
                            transfer: ModeTransferType::Unborrow,
                            entity: Entity::Accessory,
                            reason: Some(reason),
                            take_constraint: None,
                            borrow_constraint: None,
                        }),
                        ..Default::default()
                    }));
                }
            }
            ResourceKind::MainAudio => {
                let prev_eff = self.main_audio.effective_owner();
                if !self.main_audio.remove_borrow(entity, reason) {
                    return effects;
                }
                let new_eff = self.main_audio.effective_owner();
                if prev_eff == Entity::Controller
                    && new_eff == Entity::Accessory
                    && self.native_audio_paused_by_borrow
                {
                    self.native_audio_paused_by_borrow = false;
                    effects.push(ModeEffect::ResumeNativeAudio);
                } else if !from_remote
                    && prev_eff == Entity::Accessory
                    && new_eff == Entity::Controller
                    && self.carplay_connected
                {
                    effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                        main_audio: Some(ResourceTransfer {
                            transfer: ModeTransferType::Unborrow,
                            entity: Entity::Accessory,
                            reason: Some(reason),
                            take_constraint: None,
                            borrow_constraint: None,
                        }),
                        ..Default::default()
                    }));
                }
            }
        }
        effects
    }

    /// FMVSS 111 hardware Reverse gear preemption on `Screen` (unconditional — never preempted or
    /// cancelled by remote `ModeChangeRequest` or non-hardware callers).
    pub fn set_reverse_engaged(&mut self, engaged: bool) -> Vec<ModeEffect> {
        if engaged == self.reverse_engaged {
            return Vec::new();
        }
        let mut effects = Vec::new();
        if engaged {
            self.reverse_engaged = true;
            effects.push(ModeEffect::ShowReverseCamera);
            if self.carplay_connected {
                effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                    screen: Some(ResourceTransfer {
                        transfer: ModeTransferType::Borrow,
                        entity: Entity::Accessory,
                        reason: Some(BorrowReason::ReverseCamera),
                        take_constraint: Some(ResourceConstraint::Never),
                        borrow_constraint: Some(ResourceConstraint::Never),
                    }),
                    ..Default::default()
                }));
            }
        } else {
            self.reverse_engaged = false;
            let new_eff = self.screen_owner();
            if self.carplay_connected {
                effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                    screen: Some(ResourceTransfer {
                        transfer: ModeTransferType::Unborrow,
                        entity: Entity::Accessory,
                        reason: Some(BorrowReason::ReverseCamera),
                        take_constraint: None,
                        borrow_constraint: None,
                    }),
                    ..Default::default()
                }));
                if self.pending_screen_take_sync {
                    self.pending_screen_take_sync = false;
                    effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                        screen: Some(ResourceTransfer {
                            transfer: ModeTransferType::Take,
                            entity: self.screen.permanent_owner,
                            reason: None,
                            take_constraint: Some(ResourceConstraint::Anytime),
                            borrow_constraint: Some(ResourceConstraint::Anytime),
                        }),
                        ..Default::default()
                    }));
                }
            } else {
                self.pending_screen_take_sync = false;
            }
            match new_eff {
                Entity::Controller => {
                    effects.push(ModeEffect::FocusCarPlayScreen);
                    effects.push(ModeEffect::RequestCarPlayKeyframe);
                }
                Entity::Accessory => {
                    effects.push(ModeEffect::ShowNativeScreen);
                }
            }
        }
        effects
    }

    /// Mutual-exclusion ownership of `turnByTurn` navigation guidance.
    pub fn set_turn_by_turn(&mut self, owner: Option<Entity>) -> Vec<ModeEffect> {
        self.set_turn_by_turn_inner(owner, false)
    }

    fn set_turn_by_turn_inner(
        &mut self,
        owner: Option<Entity>,
        from_remote: bool,
    ) -> Vec<ModeEffect> {
        if owner == Some(Entity::Controller) && !self.carplay_connected {
            return Vec::new();
        }
        let prev = self.turn_by_turn;
        if prev == owner {
            return Vec::new();
        }
        self.turn_by_turn = owner;
        let mut effects = Vec::new();
        match (prev, owner) {
            (Some(Entity::Accessory), Some(Entity::Controller)) => {
                effects.push(ModeEffect::CancelNativeNavigation);
            }
            (Some(Entity::Controller), Some(Entity::Accessory)) => {
                effects.push(ModeEffect::ClearHudGuidance);
            }
            (Some(Entity::Controller), None) => {
                effects.push(ModeEffect::ClearHudGuidance);
            }
            _ => {}
        }
        if !from_remote && self.carplay_connected {
            effects.push(ModeEffect::SendModeChange(ModeChangeRequest {
                turn_by_turn: Some(owner),
                ..Default::default()
            }));
        }
        effects
    }

    /// Transient `phoneCall` state: borrows `Screen` and `MainAudio` (priority 70) while active,
    /// and cleanly unborrows both when the call ends.
    pub fn set_phone_call(&mut self, owner: Option<Entity>) -> Vec<ModeEffect> {
        self.set_phone_call_inner(owner, false)
    }

    fn set_phone_call_inner(
        &mut self,
        owner: Option<Entity>,
        from_remote: bool,
    ) -> Vec<ModeEffect> {
        if owner == Some(Entity::Controller) && !self.carplay_connected {
            return Vec::new();
        }
        let prev = self.phone_call;
        if prev == owner {
            return Vec::new();
        }
        self.phone_call = owner;
        let mut effects = Vec::new();
        if let Some(prev_ent) = prev
            && owner != Some(prev_ent)
        {
            effects.extend(self.unborrow_resource_inner(
                ResourceKind::Screen,
                prev_ent,
                BorrowReason::PhoneCall,
                from_remote,
            ));
            effects.extend(self.unborrow_resource_inner(
                ResourceKind::MainAudio,
                prev_ent,
                BorrowReason::PhoneCall,
                from_remote,
            ));
        }
        if let Some(ent) = owner {
            effects.extend(self.borrow_resource_inner(
                ResourceKind::Screen,
                ent,
                BorrowReason::PhoneCall,
                from_remote,
            ));
            effects.extend(self.borrow_resource_inner(
                ResourceKind::MainAudio,
                ent,
                BorrowReason::PhoneCall,
                from_remote,
            ));
        }
        effects
    }

    /// Transient `speech` (Siri / Voice) state: borrows `Screen` and `MainAudio` (priority 60)
    /// while active, and cleanly unborrows both when finished.
    pub fn set_speech(&mut self, state: Option<SpeechState>) -> Vec<ModeEffect> {
        self.set_speech_inner(state, false)
    }

    fn set_speech_inner(
        &mut self,
        state: Option<SpeechState>,
        from_remote: bool,
    ) -> Vec<ModeEffect> {
        if state.map(|s| s.entity) == Some(Entity::Controller) && !self.carplay_connected {
            return Vec::new();
        }
        let prev = self.speech;
        if prev == state {
            return Vec::new();
        }
        self.speech = state;
        let mut effects = Vec::new();
        if let Some(prev_st) = prev
            && state.map(|s| s.entity) != Some(prev_st.entity)
        {
            effects.extend(self.unborrow_resource_inner(
                ResourceKind::Screen,
                prev_st.entity,
                BorrowReason::Speech,
                from_remote,
            ));
            effects.extend(self.unborrow_resource_inner(
                ResourceKind::MainAudio,
                prev_st.entity,
                BorrowReason::Speech,
                from_remote,
            ));
        }
        if let Some(st) = state {
            effects.extend(self.borrow_resource_inner(
                ResourceKind::Screen,
                st.entity,
                BorrowReason::Speech,
                from_remote,
            ));
            effects.extend(self.borrow_resource_inner(
                ResourceKind::MainAudio,
                st.entity,
                BorrowReason::Speech,
                from_remote,
            ));
        }
        effects
    }

    /// Applies an incoming `/command changeModes` request received from `greenlight-carplay-rx`.
    /// Never echoes `SendModeChange` back to the remote peer and never allows cancelling/borrowing
    /// hardware `ReverseCamera`.
    pub fn apply_remote_mode_change(&mut self, req: &ModeChangeRequest) -> Vec<ModeEffect> {
        let mut effects = Vec::new();

        if let Some(tbt) = req.turn_by_turn {
            effects.extend(self.set_turn_by_turn_inner(tbt, true));
        }
        if let Some(call) = req.phone_call {
            effects.extend(self.set_phone_call_inner(call, true));
        }
        if let Some(speech) = req.speech {
            effects.extend(self.set_speech_inner(speech, true));
        }
        if let Some(scr) = req.screen {
            effects.extend(self.apply_resource_transfer_remote(ResourceKind::Screen, scr));
        }
        if let Some(aud) = req.main_audio {
            effects.extend(self.apply_resource_transfer_remote(ResourceKind::MainAudio, aud));
        }

        effects
    }

    /// Reconcile `mainAudio` ownership & borrow state from an authoritative remote
    /// [`ModeStateSnapshot`] (`ContinuityEvent::ModesChanged`) without echoing `SendModeChange`.
    pub fn sync_main_audio_snapshot(
        &mut self,
        permanent_owner: Entity,
        effective_owner: Entity,
        borrowed: bool,
    ) {
        if !self.carplay_connected
            && (permanent_owner == Entity::Controller || effective_owner == Entity::Controller)
        {
            return;
        }
        self.main_audio.permanent_owner = permanent_owner;
        if !borrowed {
            self.main_audio
                .remove_borrow(Entity::Controller, BorrowReason::TransientUi);
            self.main_audio
                .remove_borrow(Entity::Accessory, BorrowReason::TransientUi);
            if self.main_audio.effective_owner() != effective_owner {
                self.main_audio.borrows.clear();
            }
            return;
        }
        let other = match effective_owner {
            Entity::Controller => Entity::Accessory,
            Entity::Accessory => Entity::Controller,
        };
        self.main_audio
            .remove_borrow(other, BorrowReason::TransientUi);
        if self.main_audio.effective_owner() != effective_owner {
            self.main_audio.remove_entity_borrows(other);
        }
        if self.main_audio.effective_owner() != effective_owner
            || !self.is_borrowed(ResourceKind::MainAudio)
        {
            let seq = self.alloc_seq();
            self.main_audio.upsert_borrow(BorrowEntry {
                entity: effective_owner,
                reason: BorrowReason::TransientUi,
                seq,
            });
        }
    }

    fn apply_resource_transfer_remote(
        &mut self,
        resource: ResourceKind,
        tr: ResourceTransfer,
    ) -> Vec<ModeEffect> {
        match tr.transfer {
            ModeTransferType::Take => self.take_resource_inner(resource, tr.entity, true),
            ModeTransferType::Borrow => self.borrow_resource_inner(
                resource,
                tr.entity,
                tr.reason.unwrap_or(BorrowReason::TransientUi),
                true,
            ),
            ModeTransferType::Unborrow => self.unborrow_resource_inner(
                resource,
                tr.entity,
                tr.reason.unwrap_or(BorrowReason::TransientUi),
                true,
            ),
        }
    }

    fn push_screen_transition_effects(
        &self,
        prev_eff: Entity,
        new_eff: Entity,
        effects: &mut Vec<ModeEffect>,
    ) {
        if prev_eff == new_eff {
            return;
        }
        match new_eff {
            Entity::Controller => {
                effects.push(ModeEffect::FocusCarPlayScreen);
                effects.push(ModeEffect::RequestCarPlayKeyframe);
            }
            Entity::Accessory => {
                if self.reverse_engaged {
                    effects.push(ModeEffect::ShowReverseCamera);
                } else {
                    effects.push(ModeEffect::ShowNativeScreen);
                }
            }
        }
    }
}

// ── Smart Physical Commander Button Router (Issue #2) ─────────────────────────

/// User preference for Mazda Commander `Home` button behavior inside CarPlay.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CommanderHomeMapping {
    /// Stock Mazda muscle memory (default): short press = CarPlay `AC Home` (`0x0223`),
    /// long press (~600 ms) = exit CarPlay to Greenlight Home.
    #[default]
    StockMazda,
    /// Legacy single-press: short press exits CarPlay straight to Greenlight Home.
    ShortExitsToGreenlight,
}

/// User preference for the Mazda Commander `Favorites ★` button.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum FavoritesMapping {
    /// 1-press instant toggle between CarPlay <-> Greenlight Home (zero hold required).
    #[default]
    ToggleCarPlayGreenlight,
    /// Open native FM / Favorites list.
    NativeFavorites,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ButtonRouterConfig {
    pub home_mapping: CommanderHomeMapping,
    pub favorites_mapping: FavoritesMapping,
    pub long_press_ms: u64,
}

impl Default for ButtonRouterConfig {
    fn default() -> Self {
        Self {
            home_mapping: CommanderHomeMapping::StockMazda,
            favorites_mapping: FavoritesMapping::ToggleCarPlayGreenlight,
            long_press_ms: DEFAULT_LONG_PRESS_MS,
        }
    }
}

/// Apple CarPlay `requestUI` URLs (AirPlay `/command requestUI`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CarPlayUiUrl {
    /// CarPlay Home / Dashboard (`""`).
    Home,
    /// Currently playing CarPlay audio app (`"nowplaying:"`).
    NowPlaying,
    /// CarPlay Maps (`"maps:"`).
    Maps,
    /// CarPlay Phone app (`"mobilephone:"`).
    Phone,
    /// CarPlay Messages (`"sms:"`).
    Messages,
    /// Custom `requestUI` URL string.
    Custom(String),
}

impl CarPlayUiUrl {
    pub fn as_url_str(&self) -> &str {
        match self {
            Self::Home => "",
            Self::NowPlaying => "nowplaying:",
            Self::Maps => "maps:",
            Self::Phone => "mobilephone:",
            Self::Messages => "sms:",
            Self::Custom(s) => s.as_str(),
        }
    }
}

/// Exact CarPlay HID Consumer / Telephony / Knob actions forwarded to `greenlight-carplay-rx`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase")]
pub enum CarPlayHidAction {
    /// Pulse Consumer Page `0x0C` / `AC Home` (`0x0223`): press then release.
    AcHomePulse,
    /// Hold or release Consumer Page `0x0C` / `AC Back` (`0x0224`).
    AcBack { pressed: bool },
    /// Pulse Consumer Page `0x0C` / `Voice Command` (`0x00CF`) to trigger Siri.
    SiriVoicePulse,
    /// Pulse Consumer Page `0x0C` / `Play/Pause` (`0x00CD`).
    PlayPausePulse,
    /// Pulse Consumer Page `0x0C` / `Scan Next Track` (`0x00B5`).
    NextTrackPulse,
    /// Pulse Consumer Page `0x0C` / `Scan Previous Track` (`0x00B6`).
    PrevTrackPulse,
    /// Pulse Telephony Page `0x0B` / `Hook Switch` (`0x0020`).
    CallAnswerPulse,
    /// Pulse Telephony Page `0x0B` / `Drop` (`0x0026`).
    CallHangupPulse,
}

impl CarPlayHidAction {
    /// Returns the `(usage_page, usage_id)` pair from the USB HID Usage Tables.
    pub const fn hid_usage(self) -> (u16, u16) {
        match self {
            Self::AcHomePulse => (HID_CONSUMER_PAGE, HID_USAGE_AC_HOME),
            Self::AcBack { .. } => (HID_CONSUMER_PAGE, HID_USAGE_AC_BACK),
            Self::SiriVoicePulse => (HID_CONSUMER_PAGE, HID_USAGE_VOICE_COMMAND),
            Self::PlayPausePulse => (HID_CONSUMER_PAGE, HID_USAGE_PLAY_PAUSE),
            Self::NextTrackPulse => (HID_CONSUMER_PAGE, HID_USAGE_SCAN_NEXT_TRACK),
            Self::PrevTrackPulse => (HID_CONSUMER_PAGE, HID_USAGE_SCAN_PREV_TRACK),
            Self::CallAnswerPulse => (HID_TELEPHONY_PAGE, HID_USAGE_HOOK_SWITCH),
            Self::CallHangupPulse => (HID_TELEPHONY_PAGE, HID_USAGE_DROP_CALL),
        }
    }
}

/// Native Greenlight OS UI destinations targeted by hardware buttons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum NativeDestination {
    Home,
    Entertainment,
    Navigation,
    Favorites,
    Settings,
}

/// Output routing decision for a physical Mazda Commander / SWC button event.
#[must_use]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "action", rename_all = "camelCase")]
pub enum RouteAction {
    /// No action (e.g. key-up after long-press already fired, or CarPlay not connected).
    None,
    /// Blocked unconditionally by FMVSS 111 Reverse camera safety interlock.
    BlockedByReverse,
    /// Send a CarPlay HID report (`AC Home`, `AC Back`, Siri, media/telephony).
    CarPlayHid(CarPlayHidAction),
    /// Already in CarPlay — ask CarPlay to navigate to a specific UI URL.
    CarPlayRequestUi(CarPlayUiUrl),
    /// Focus CarPlay screen (`take screen = Controller`) and optionally deep-link via `requestUI`.
    EnterCarPlay {
        #[serde(skip_serializing_if = "Option::is_none")]
        request_ui: Option<CarPlayUiUrl>,
    },
    /// Focus native Greenlight OS screen (`take screen = Accessory`).
    EnterNative(NativeDestination),
    /// Stateful OS-switcher return from CarPlay (Long-Press Home / Favorites toggle):
    /// restores the exact saved native screen, Home stop, and Settings subpage/row.
    ToggleReturnToNative,
    /// Native Back action (pop Settings zone / return to Home / return to CarPlay per Kodo grammar).
    NativeBack,
}

/// Stateful physical button router distinguishing short press vs. 600 ms long press
/// on `CarKey::Home` and routing `Home`, `Music`, `Nav`, `Favorites`, `Back` using live
/// [`ModeArbitrator`] resource ownership.
#[derive(Debug, Clone)]
pub struct ButtonRouter {
    config: ButtonRouterConfig,
    home_down_at_ms: Option<u64>,
    home_long_fired: bool,
}

impl Default for ButtonRouter {
    fn default() -> Self {
        Self::new(ButtonRouterConfig::default())
    }
}

impl ButtonRouter {
    pub fn new(config: ButtonRouterConfig) -> Self {
        Self {
            config,
            home_down_at_ms: None,
            home_long_fired: false,
        }
    }

    pub fn config(&self) -> ButtonRouterConfig {
        self.config
    }

    pub fn set_config(&mut self, config: ButtonRouterConfig) {
        self.config = config;
    }

    /// Cancel any in-flight `CarKey::Home` press/hold state so key-up or long-press timer expiry
    /// cannot fire behind a modal overlay or lifecycle screen.
    pub fn cancel_pending_home(&mut self) {
        self.home_down_at_ms = None;
        self.home_long_fired = false;
    }

    /// Advances long-press timers; call periodically (~20–50 ms) while buttons may be held.
    /// Fires the `Home` long-press action as soon as `now_ms - home_down_at_ms >= long_press_ms`.
    pub fn tick(&mut self, now_ms: u64, modes: &ModeArbitrator) -> RouteAction {
        let Some(down_at) = self.home_down_at_ms else {
            return RouteAction::None;
        };
        if self.home_long_fired {
            return RouteAction::None;
        }
        if now_ms.saturating_sub(down_at) >= self.config.long_press_ms {
            self.home_long_fired = true;
            if modes.is_reverse_active() {
                return RouteAction::BlockedByReverse;
            }
            return self.resolve_home_long_press(modes);
        }
        RouteAction::None
    }

    /// Routes a physical button press/release event at monotonic `now_ms`.
    pub fn handle_button(
        &mut self,
        key: CarKey,
        pressed: bool,
        now_ms: u64,
        modes: &ModeArbitrator,
    ) -> RouteAction {
        // FMVSS 111 safety rule: never navigate away from Reverse camera via Commander keys.
        if modes.is_reverse_active() {
            if key == CarKey::Home {
                self.home_down_at_ms = None;
                self.home_long_fired = false;
            }
            return match key {
                CarKey::Home | CarKey::Music | CarKey::Nav | CarKey::Favorites | CarKey::Back => {
                    if pressed {
                        RouteAction::BlockedByReverse
                    } else {
                        RouteAction::None
                    }
                }
                _ => RouteAction::None,
            };
        }

        let in_carplay = modes.carplay_connected() && modes.screen_owner() == Entity::Controller;

        match key {
            CarKey::Home => {
                if pressed {
                    self.home_down_at_ms = Some(now_ms);
                    self.home_long_fired = false;
                    RouteAction::None
                } else {
                    let already_fired = self.home_long_fired;
                    self.home_long_fired = false;
                    let Some(down_at) = self.home_down_at_ms.take() else {
                        // Ignore orphan key-up (e.g., key-down occurred during Reverse lockout).
                        return RouteAction::None;
                    };
                    if already_fired {
                        return RouteAction::None;
                    }
                    let held_ms = now_ms.saturating_sub(down_at);
                    if held_ms >= self.config.long_press_ms {
                        self.resolve_home_long_press(modes)
                    } else {
                        self.resolve_home_short_press(modes)
                    }
                }
            }
            CarKey::Music => {
                if !pressed {
                    return RouteAction::None;
                }
                if in_carplay {
                    if modes.main_audio_owner() == Entity::Accessory {
                        RouteAction::EnterNative(NativeDestination::Entertainment)
                    } else {
                        RouteAction::CarPlayRequestUi(CarPlayUiUrl::NowPlaying)
                    }
                } else if modes.carplay_connected()
                    && modes.main_audio_owner() == Entity::Controller
                {
                    RouteAction::EnterCarPlay {
                        request_ui: Some(CarPlayUiUrl::NowPlaying),
                    }
                } else {
                    RouteAction::EnterNative(NativeDestination::Entertainment)
                }
            }
            CarKey::Nav => {
                if !pressed {
                    return RouteAction::None;
                }
                if in_carplay {
                    if modes.turn_by_turn_owner() == Some(Entity::Accessory) {
                        RouteAction::EnterNative(NativeDestination::Navigation)
                    } else {
                        RouteAction::CarPlayRequestUi(CarPlayUiUrl::Maps)
                    }
                } else if modes.carplay_connected()
                    && modes.turn_by_turn_owner() != Some(Entity::Accessory)
                {
                    // Outside CarPlay: CarPlay owns turnByTurn OR no native route is active
                    RouteAction::EnterCarPlay {
                        request_ui: Some(CarPlayUiUrl::Maps),
                    }
                } else {
                    RouteAction::EnterNative(NativeDestination::Navigation)
                }
            }
            CarKey::Favorites => {
                if !pressed {
                    return RouteAction::None;
                }
                match self.config.favorites_mapping {
                    FavoritesMapping::ToggleCarPlayGreenlight => {
                        if in_carplay {
                            RouteAction::ToggleReturnToNative
                        } else if modes.carplay_connected() {
                            RouteAction::EnterCarPlay { request_ui: None }
                        } else {
                            RouteAction::EnterNative(NativeDestination::Favorites)
                        }
                    }
                    FavoritesMapping::NativeFavorites => {
                        RouteAction::EnterNative(NativeDestination::Favorites)
                    }
                }
            }
            CarKey::Back => {
                if in_carplay {
                    RouteAction::CarPlayHid(CarPlayHidAction::AcBack { pressed })
                } else if pressed {
                    RouteAction::NativeBack
                } else {
                    RouteAction::None
                }
            }
            CarKey::SwcVoice if pressed && modes.carplay_connected() => {
                RouteAction::CarPlayHid(CarPlayHidAction::SiriVoicePulse)
            }
            CarKey::SwcTrackNext if pressed && modes.main_audio_owner() == Entity::Controller => {
                RouteAction::CarPlayHid(CarPlayHidAction::NextTrackPulse)
            }
            CarKey::SwcTrackPrev if pressed && modes.main_audio_owner() == Entity::Controller => {
                RouteAction::CarPlayHid(CarPlayHidAction::PrevTrackPulse)
            }
            CarKey::SwcCallAnswer if pressed && modes.carplay_connected() => {
                RouteAction::CarPlayHid(CarPlayHidAction::CallAnswerPulse)
            }
            CarKey::SwcCallHangup if pressed && modes.carplay_connected() => {
                RouteAction::CarPlayHid(CarPlayHidAction::CallHangupPulse)
            }
            _ => RouteAction::None,
        }
    }

    fn resolve_home_short_press(&self, modes: &ModeArbitrator) -> RouteAction {
        let in_carplay = modes.carplay_connected() && modes.screen_owner() == Entity::Controller;
        if in_carplay {
            match self.config.home_mapping {
                CommanderHomeMapping::StockMazda => {
                    RouteAction::CarPlayHid(CarPlayHidAction::AcHomePulse)
                }
                CommanderHomeMapping::ShortExitsToGreenlight => {
                    RouteAction::EnterNative(NativeDestination::Home)
                }
            }
        } else {
            RouteAction::EnterNative(NativeDestination::Home)
        }
    }

    fn resolve_home_long_press(&self, modes: &ModeArbitrator) -> RouteAction {
        let in_carplay = modes.carplay_connected() && modes.screen_owner() == Entity::Controller;
        if in_carplay {
            RouteAction::ToggleReturnToNative
        } else if modes.carplay_connected() {
            RouteAction::EnterCarPlay { request_ui: None }
        } else {
            RouteAction::None
        }
    }
}
