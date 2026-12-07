//! Dedicated OEM Mazda Vehicle HAL Coordinator for `greenlightd` (#31 Track 3).
//!
//! Isolated from Kodo UI, post-drive sync, and door-unlock pre-wake. Wires:
//! - Kodo Rule 05 `HalCapabilities` discovery (`CapabilitiesSnapshot`) exposing ONLY live-verified
//!   controls so Kodo v1.1 never renders phantom settings across trims.
//! - Binary-verified `VBS_AM` `0x0189` Amplifier / Bose EQ (`0x2C..=0x84`), strictly rejecting
//!   `Centerpoint` / `AudioPilot` on non-Bose `StandardLine` trims.
//! - Provisional ADD HUD (`car.hud`) & BCM Vehicle Settings (`car.vehicle_settings`), strictly
//!   gated behind opt-in `OemBusTxPolicy` flags (`false` by default per `AGENTS.md` §4) — returning
//!   explicit [`VehicleHalStatus::DisabledByPolicy`] / [`VehicleHalStatus::Unsupported`] instead of
//!   silently reporting `Ok` on gated no-ops.
//! - FMVSS 111 Reverse safety interlock (0 ms non-blocking check) and Turn-by-Turn (`car.hud`)
//!   mutual exclusion aligned with `greenlight_carplay::ModeArbitrator`.
//! - Clean non-blocking persistence of accepted EQ & BCM settings through [`PersistRuntime`]
//!   (`GL_DATA p4` with RAM fallback).

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use crate::persistence::PersistRuntime;
use greenlight_carplay::Entity;
use greenlight_daemon::system_lifecycle::{
    SafetyInterlockBlock, SystemLifecycleController, SystemTransitionKind, monotonic_now_ms,
};
use greenlight_daemon::vehicle_hal_ipc::{
    CapabilitiesSnapshot, HudGuidanceSource, VehicleHalRequest, VehicleHalResponse,
    VehicleHalStatus, default_socket_path,
};
use greenlight_hal::{
    AudioCommand, AudioEqParam, CarCommand, CarHal, HudCommand, ResourceOwner,
    VehicleSettingCommand, VehicleSettingKey, VehicleSettingValue,
};
use greenlight_hal_mazda_gen1::audio::AmplifierProfile;
use greenlight_hal_mazda_gen1::oem_controls::{OemBusTxPolicy, VbsAmValueEncoding};
use greenlight_hal_mazda_gen1::vip::VipMessage;
use greenlight_hal_mazda_gen1::MazdaGen1Hal;
use greenlight_kodo::state::{KodoAction, KodoVehicleState};
use greenlight_persist::UserSettings;
use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::sync::{Arc, Mutex, mpsc};

/// Hard upper bound on queued outbound VIP SPI frames emitted by OEM controls.
const MAX_PENDING_VIP_TX: usize = 64;
/// Persistence key prefix for hardware EQ values stored in `UserSettings::vehicle.entries`.
pub const PERSIST_EQ_KEY_PREFIX: &str = "eq.";

/// Runtime configuration for [`VehicleHalCoordinator`], strictly fail-closed by default (`AGENTS.md` §4).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VehicleHalConfig {
    pub amp_profile: AmplifierProfile,
    pub has_add_hud_hw: bool,
    pub tx_policy: OemBusTxPolicy,
    pub vbs_am_encoding: VbsAmValueEncoding,
    pub ipc_socket_path: PathBuf,
}

impl Default for VehicleHalConfig {
    fn default() -> Self {
        Self {
            amp_profile: AmplifierProfile::StandardLine,
            has_add_hud_hw: false,
            tx_policy: OemBusTxPolicy::default(), // ALL 3 flags false by default!
            vbs_am_encoding: VbsAmValueEncoding::ZeroOffset,
            ipc_socket_path: default_socket_path(),
        }
    }
}

fn env_flag_enabled(name: &str) -> bool {
    std::env::var(name)
        .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
        .unwrap_or(false)
}

impl VehicleHalConfig {
    /// Parse strictly opt-in hardware trim and VIP SPI TX policy flags from env + CLI args.
    ///
    /// ALL live vehicle-bus TX gates (`vbs_am_eq_tx_enabled`, `add_hud_tx_enabled`,
    /// `bcm_settings_tx_enabled`) default to `false` unless explicitly opted in.
    pub fn from_env_and_args(args: &[String]) -> Self {
        let has_flag = |flag: &str| args.iter().any(|a| a == flag);
        let amp_profile = if has_flag("--amp-bose") || env_flag_enabled("GREENLIGHT_AMP_BOSE") {
            AmplifierProfile::BoseExternalAmp
        } else {
            AmplifierProfile::StandardLine
        };
        let has_add_hud_hw =
            has_flag("--add-hud-present") || env_flag_enabled("GREENLIGHT_ADD_HUD_PRESENT");
        let tx_policy = OemBusTxPolicy {
            vbs_am_eq_tx_enabled: has_flag("--enable-vbs-am-eq-tx")
                || env_flag_enabled("GREENLIGHT_VBS_AM_EQ_TX"),
            add_hud_tx_enabled: has_flag("--enable-add-hud-tx")
                || env_flag_enabled("GREENLIGHT_ADD_HUD_TX"),
            bcm_settings_tx_enabled: has_flag("--enable-bcm-settings-tx")
                || env_flag_enabled("GREENLIGHT_BCM_SETTINGS_TX"),
        };
        let vbs_am_encoding = match std::env::var("GREENLIGHT_VBS_AM_ENCODING")
            .unwrap_or_default()
            .to_ascii_lowercase()
            .as_str()
        {
            "twos" | "signed" | "twos_complement" => VbsAmValueEncoding::SignedTwosComplement,
            _ => VbsAmValueEncoding::ZeroOffset,
        };
        let mut ipc_socket_path = default_socket_path();
        if let Some(pos) = args.iter().position(|a| a == "--vehicle-hal-sock")
            && let Some(val) = args.get(pos + 1)
            && !val.trim().is_empty()
            && !val.starts_with('-')
        {
            ipc_socket_path = PathBuf::from(val);
        }
        Self {
            amp_profile,
            has_add_hud_hw,
            tx_policy,
            vbs_am_encoding,
            ipc_socket_path,
        }
    }
}

/// Stateful coordinator owning the Layer-1 `MazdaGen1Hal` OEM controllers (`bose_eq`, `hud`,
/// `bcm_settings`), TBT mutual-exclusion state, FMVSS 111 Reverse mirror, bounded VIP SPI outbox,
/// and optional [`PersistRuntime`] backing (`GL_DATA p4` w/ RAM fallback).
pub struct VehicleHalCoordinator {
    hal: MazdaGen1Hal,
    persist: Option<Arc<PersistRuntime>>,
    lifecycle: Option<Arc<Mutex<SystemLifecycleController>>>,
    transition_tx: Option<mpsc::SyncSender<SystemTransitionKind>>,
    reverse_active: bool,
    active_tbt_owner: Option<ResourceOwner>,
    pending_vip_tx: VecDeque<VipMessage>,
    state_revision: u64,
}

impl VehicleHalCoordinator {
    pub fn new(cfg: VehicleHalConfig, persist: Option<Arc<PersistRuntime>>) -> Self {
        let mut hal = MazdaGen1Hal::new();
        hal.set_amplifier_profile(cfg.amp_profile);
        hal.set_add_hud_present(cfg.has_add_hud_hw);
        hal.set_vbs_am_value_encoding(cfg.vbs_am_encoding);
        hal.set_oem_tx_policy(cfg.tx_policy);
        Self {
            hal,
            persist,
            lifecycle: None,
            transition_tx: None,
            reverse_active: false,
            active_tbt_owner: None,
            pending_vip_tx: VecDeque::new(),
            state_revision: 1,
        }
    }

    /// Attach the shared Phase 2B [`SystemLifecycleController`] and single-flight non-blocking
    /// transition dispatch channel (so IPC/UI requests NEVER block the 60 Hz compositor thread).
    pub fn attach_system_lifecycle(
        &mut self,
        lifecycle: Arc<Mutex<SystemLifecycleController>>,
        transition_tx: Option<mpsc::SyncSender<SystemTransitionKind>>,
    ) {
        self.lifecycle = Some(lifecycle);
        self.transition_tx = transition_tx;
    }

    /// Monotonic revision bumped whenever hydrated or mutated EQ/BCM/HUD state changes
    /// so the 60 Hz compositor loop syncs `KodoEngine` with zero polling overhead.
    pub fn state_revision(&self) -> u64 {
        self.state_revision
    }

    /// Build a zero-allocation, Rule-05-filtered [`KodoVehicleState`] snapshot for `KodoEngine`
    /// (`#31` Track 3): strictly hides any control whose `support != Verified` or `!live_tx_enabled`.
    pub fn kodo_vehicle_state(&self) -> KodoVehicleState {
        let caps = self.hal.capabilities();
        KodoVehicleState::from_hal_capabilities(
            &caps,
            self.hal.amplifier_profile() == AmplifierProfile::BoseExternalAmp,
            self.hal.hud().brightness_percent(),
            |param| self.hal.bose_eq().get(param),
            |key| self.hal.bcm_settings().get(key),
        )
    }

    /// Route an OEM capability-gated [`KodoAction`] (`SetAudioEq`, `SetVehicleSetting`,
    /// `SetHudBrightness`) through full `VehicleHalCoordinator` policy, Reverse interlock,
    /// VIP SPI outbox, and `PersistRuntime` validation. Returns `None` for non-OEM actions.
    pub fn apply_kodo_action(&mut self, action: KodoAction) -> Option<VehicleHalResponse> {
        match action {
            KodoAction::SetAudioEq { param, value } => {
                Some(self.handle_request(VehicleHalRequest::SetAudioEq { param, value }))
            }
            KodoAction::SetVehicleSetting { key, value } => {
                Some(self.handle_request(VehicleHalRequest::SetVehicleSetting {
                    key,
                    value: value.to_hal(),
                }))
            }
            KodoAction::SetHudBrightness { percent } => {
                Some(self.handle_request(VehicleHalRequest::SetHudBrightness { percent }))
            }
            _ => None,
        }
    }

    /// Synchronize live FMVSS 111 Reverse state (O(1), non-blocking).
    pub fn set_reverse_active(&mut self, engaged: bool) {
        self.reverse_active = engaged;
        let _ = self.hal.hardkeys.on_reverse_gpio(engaged);
    }

    /// Synchronize active Turn-by-Turn owner directly from `ModeArbitrator::turn_by_turn_owner()`.
    pub fn sync_tbt_owner_from_modes(&mut self, modes_tbt_owner: Option<Entity>) {
        self.active_tbt_owner = modes_tbt_owner.map(|entity| match entity {
            Entity::Controller => ResourceOwner::CarPlay,
            Entity::Accessory => ResourceOwner::Native,
        });
    }

    /// Hydrate local cached EQ & BCM state from persisted `UserSettings` at boot or late `GL_DATA`
    /// mount. Never emits unsolicited VIP SPI frames when TX policy flags are `false` (default),
    /// and skips any value that is unsupported on this trim or fails validation.
    ///
    /// Returns `true` when full hydration (including BCM settings) completed, or `false` if BCM
    /// hydration was deferred because FMVSS 111 Reverse is currently engaged (so the caller can
    /// re-hydrate cleanly once Reverse disengages).
    pub fn hydrate_from_settings(&mut self, settings: &UserSettings) -> bool {
        let saved_policy = self.hal.oem_tx_policy();
        // Temporarily silence wire TX during state hydration so boot never bursts unrequested bus writes.
        self.hal.set_oem_tx_policy(OemBusTxPolicy::default());

        for &param in &AudioEqParam::ALL {
            if param.is_bose_only()
                && self.hal.amplifier_profile() != AmplifierProfile::BoseExternalAmp
            {
                continue;
            }
            let persist_key = format!("{PERSIST_EQ_KEY_PREFIX}{}", param.as_str());
            if let Some(VehicleSettingValue::Int(v)) = settings.vehicle.entries.get(&persist_key)
                && *v >= i32::from(param.min_value())
                && *v <= i32::from(param.max_value())
            {
                let _ = self.hal.send_command(CarCommand::Audio(
                    AudioCommand::SetEqParam {
                        param,
                        value: *v as i8,
                    },
                ));
                let _ = self.hal.poll_event();
            }
        }

        let bcm_hydrated = !self.reverse_active;
        if bcm_hydrated {
            for &key in &VehicleSettingKey::ALL {
                if key.requires_hud() && !self.hal.is_add_hud_present() {
                    continue;
                }
                if let Some(val) = settings.vehicle.get(key)
                    && key.validate_value(val).is_ok()
                {
                    let _ = self
                        .hal
                        .send_command(CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                            key,
                            value: val.clone(),
                        }));
                    let _ = self.hal.poll_event();
                }
            }
        }

        self.hal.set_oem_tx_policy(saved_policy);
        self.state_revision = self.state_revision.wrapping_add(1);
        bcm_hydrated
    }

    /// Build a Kodo Rule 05 [`CapabilitiesSnapshot`] reflecting real hardware trim & opt-in gates.
    pub fn capabilities_snapshot(&self) -> CapabilitiesSnapshot {
        let hal_caps = self.hal.capabilities();
        let bose_eq_verified: Vec<AudioEqParam> =
            hal_caps.visible_audio_eq().map(|d| d.param).collect();
        let bcm_settings_verified: Vec<VehicleSettingKey> = hal_caps
            .visible_vehicle_settings()
            .map(|d| d.key)
            .collect();
        let add_hud_verified = hal_caps.supports_verified_hud();

        let mut audio_eq_values = BTreeMap::new();
        for &param in &AudioEqParam::ALL {
            if !param.is_bose_only()
                || self.hal.amplifier_profile() == AmplifierProfile::BoseExternalAmp
            {
                audio_eq_values.insert(param.as_str().to_string(), self.hal.bose_eq().get(param));
            }
        }

        let mut vehicle_setting_values = BTreeMap::new();
        for &key in &VehicleSettingKey::ALL {
            if !key.requires_hud() || self.hal.is_add_hud_present() {
                vehicle_setting_values
                    .insert(key.as_str().to_string(), self.hal.bcm_settings().get(key));
            }
        }

        CapabilitiesSnapshot {
            hal: hal_caps,
            bose_amp_present: self.hal.amplifier_profile() == AmplifierProfile::BoseExternalAmp,
            bose_eq_verified,
            add_hud_present: self.hal.is_add_hud_present(),
            add_hud_verified,
            bcm_settings_verified,
            tx_policy: self.hal.oem_tx_policy(),
            reverse_active: self.reverse_active,
            active_tbt_owner: self.active_tbt_owner,
            hud_guidance_active: self.hal.hud().guidance().is_some(),
            hud_brightness_percent: self.hal.hud().brightness_percent(),
            audio_eq_values,
            vehicle_setting_values,
        }
    }

    /// Pop the next queued VIP SPI frame to forward to `vip_tx_queue`.
    pub fn pop_vip_tx(&mut self) -> Option<VipMessage> {
        self.pending_vip_tx.pop_front()
    }

    #[cfg(test)]
    pub fn pending_vip_tx_len(&self) -> usize {
        self.pending_vip_tx.len()
    }

    /// Dispatch a [`VehicleHalRequest`] with strict fail-closed validation, FMVSS 111 Reverse
    /// protection, TBT mutual exclusion, `OemBusTxPolicy` enforcement, and persistence.
    pub fn handle_request(&mut self, req: VehicleHalRequest) -> VehicleHalResponse {
        match req {
            VehicleHalRequest::GetCapabilities => {
                VehicleHalResponse::ok_capabilities(self.capabilities_snapshot())
            }
            VehicleHalRequest::SetAudioEq { param, value } => self.handle_set_audio_eq(param, value),
            VehicleHalRequest::SetVehicleSetting { key, value } => {
                self.handle_set_vehicle_setting(key, value)
            }
            VehicleHalRequest::SetHudBrightness { percent } => {
                self.handle_set_hud_brightness(percent)
            }
            VehicleHalRequest::SetHudGuidance { source, cmd } => {
                self.handle_hud_command(source, cmd)
            }
            VehicleHalRequest::ClearHud { source } => {
                self.handle_hud_command(source, HudCommand::ClearHud)
            }
            VehicleHalRequest::GetSystemLifecycle => self.handle_get_system_lifecycle(),
            VehicleHalRequest::RebootToStock => {
                self.handle_system_transition(SystemTransitionKind::RebootToStock)
            }
            VehicleHalRequest::UninstallGreenlight => {
                self.handle_system_transition(SystemTransitionKind::Uninstall)
            }
            VehicleHalRequest::UsbUpdate => {
                self.handle_system_transition(SystemTransitionKind::Update)
            }
            VehicleHalRequest::DismissFirstBootNotice => self.handle_dismiss_first_boot(),
            VehicleHalRequest::DismissTransitionBlocked => self.handle_dismiss_transition_blocked(),
        }
    }

    fn handle_get_system_lifecycle(&self) -> VehicleHalResponse {
        let Some(ref lc_arc) = self.lifecycle else {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                "system lifecycle controller is not attached",
            );
        };
        let now_ms = monotonic_now_ms();
        let snap = lc_arc
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .snapshot(now_ms);
        VehicleHalResponse::ok_system_lifecycle("system lifecycle snapshot", snap)
    }

    fn handle_dismiss_first_boot(&self) -> VehicleHalResponse {
        let Some(ref lc_arc) = self.lifecycle else {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                "system lifecycle controller is not attached",
            );
        };
        let now_ms = monotonic_now_ms();
        let (snap, clear_boot1) = {
            let mut lc = lc_arc.lock().unwrap_or_else(|e| e.into_inner());
            lc.dismiss_first_boot_notice();
            let pending = lc.take_pending_clear_first_boot_flag();
            (lc.snapshot(now_ms), pending)
        };
        // Off-lock single-writer clear on gl-persist-worker (zero eMMC I/O on 60 Hz compositor!).
        if clear_boot1
            && let Some(ref persist) = self.persist
        {
            persist.request_clear_first_boot_usb_notice();
        }
        VehicleHalResponse::ok_system_lifecycle("dismissed first-boot USB notice", snap)
    }

    fn handle_dismiss_transition_blocked(&self) -> VehicleHalResponse {
        let Some(ref lc_arc) = self.lifecycle else {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                "system lifecycle controller is not attached",
            );
        };
        let now_ms = monotonic_now_ms();
        let mut lc = lc_arc.lock().unwrap_or_else(|e| e.into_inner());
        lc.dismiss_transition_blocked();
        VehicleHalResponse::ok_system_lifecycle(
            "dismissed blocked transition notice",
            lc.snapshot(now_ms),
        )
    }

    fn handle_system_transition(&self, kind: SystemTransitionKind) -> VehicleHalResponse {
        let Some(ref lc_arc) = self.lifecycle else {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                "system lifecycle controller is not attached",
            );
        };
        let now_ms = monotonic_now_ms();
        let mut lc = lc_arc.lock().unwrap_or_else(|e| e.into_inner());
        // Mirror live Reverse directly into lifecycle telemetry before Check #1.
        if self.reverse_active {
            lc.telemetry_mut().reverse_active = true;
        }
        if let Err(reason) = lc.begin_transition(kind, now_ms) {
            let snap = lc.snapshot(now_ms);
            return VehicleHalResponse::blocked_system_lifecycle(reason.user_message(), snap);
        }
        let Some(ref tx) = self.transition_tx else {
            lc.abort_unstarted_transition();
            return VehicleHalResponse::rejected(
                VehicleHalStatus::DisabledByPolicy,
                "system lifecycle executor is not enabled in this runtime",
            );
        };
        match tx.try_send(kind) {
            Ok(()) => {
                let snap = lc.snapshot(now_ms);
                VehicleHalResponse::ok_system_lifecycle(
                    format!("queued {kind:?} transition (Check #1 passed; Check #2 runs pre-kexec)"),
                    snap,
                )
            }
            Err(_) => {
                lc.finish_transition(kind, Err(SafetyInterlockBlock::Busy));
                let snap = lc.snapshot(now_ms);
                VehicleHalResponse::blocked_system_lifecycle(
                    SafetyInterlockBlock::Busy.user_message(),
                    snap,
                )
            }
        }
    }

    /// Route an internal daemon/projection `HudCommand` (from CarPlay Continuity, Android Auto,
    /// or Native Maps) through TBT mutual exclusion, FMVSS 111 Reverse interlock, and opt-in TX gate.
    pub fn apply_hud_command(
        &mut self,
        source: HudGuidanceSource,
        cmd: HudCommand,
    ) -> VehicleHalResponse {
        self.handle_hud_command(source, cmd)
    }

    fn drain_hal_vip_tx(&mut self) -> usize {
        let mut count = 0usize;
        while let Some(msg) = self.hal.pop_vip_tx() {
            if self.pending_vip_tx.len() >= MAX_PENDING_VIP_TX {
                let _ = self.pending_vip_tx.pop_front();
            }
            self.pending_vip_tx.push_back(msg);
            count += 1;
        }
        count
    }

    fn handle_set_audio_eq(&mut self, param: AudioEqParam, value: i8) -> VehicleHalResponse {
        // 1. Hardware presence gate (Kodo Rule 05 / Bose trim)
        if param.is_bose_only() && self.hal.amplifier_profile() != AmplifierProfile::BoseExternalAmp
        {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                format!(
                    "Bose EQ parameter '{}' requires AmplifierProfile::BoseExternalAmp",
                    param.as_str()
                ),
            );
        }
        // 2. Strict bounds check (no silent clamping on invalid IPC commands)
        if value < param.min_value() || value > param.max_value() {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::InvalidValue,
                format!(
                    "audio EQ '{}' value {value} out of allowed range {}..={}",
                    param.as_str(),
                    param.min_value(),
                    param.max_value()
                ),
            );
        }
        // 3. Explicit AGENTS.md §4 opt-in bus TX gate — NEVER silently report Ok on gated no-op!
        if !self.hal.oem_tx_policy().vbs_am_eq_tx_enabled {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::DisabledByPolicy,
                format!(
                    "VBS_AM 0x0189 TX disabled by default policy (enable --enable-vbs-am-eq-tx / GREENLIGHT_VBS_AM_EQ_TX=1 to transmit '{}')",
                    param.as_str()
                ),
            );
        }
        // 4. Execute via MazdaGen1Hal & drain verified 0x0189 VIP SPI frame
        if let Err(e) = self
            .hal
            .send_command(CarCommand::Audio(AudioCommand::SetEqParam { param, value }))
        {
            return VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, e.to_string());
        }
        let _ = self.hal.poll_event();
        let queued = self.drain_hal_vip_tx();

        // 5. Persist accepted EQ value cleanly via GL_DATA (w/ RAM fallback)
        let persisted = if let Some(ref persist) = self.persist {
            let persist_key = format!("{PERSIST_EQ_KEY_PREFIX}{}", param.as_str());
            persist.mutate_settings_immediate(move |s| {
                s.vehicle
                    .entries
                    .insert(persist_key, VehicleSettingValue::Int(i32::from(value)));
            });
            true
        } else {
            false
        };

        self.state_revision = self.state_revision.wrapping_add(1);
        VehicleHalResponse::ok(
            format!("set VBS_AM EQ {}={value}", param.as_str()),
            queued,
            persisted,
        )
    }

    fn handle_set_vehicle_setting(
        &mut self,
        key: VehicleSettingKey,
        value: VehicleSettingValue,
    ) -> VehicleHalResponse {
        // 1. Hardware presence gate (HUD settings require physical ADD HUD)
        if key.requires_hud() && !self.hal.is_add_hud_present() {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                format!(
                    "vehicle setting '{}' requires Active Driving Display (ADD HUD) hardware",
                    key.as_str()
                ),
            );
        }
        // 2. FMVSS 111 Reverse safety interlock
        if self.reverse_active {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::InhibitedByReverse,
                "FMVSS 111: vehicle setting mutation inhibited while Reverse is engaged",
            );
        }
        // 3. Strict type & range validation
        if let Err(e) = key.validate_value(&value) {
            return VehicleHalResponse::rejected(VehicleHalStatus::InvalidValue, e.to_string());
        }
        // 4. Explicit AGENTS.md §4 opt-in bus TX gate — NEVER silently report Ok on gated no-op!
        if !self.hal.oem_tx_policy().bcm_settings_tx_enabled {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::DisabledByPolicy,
                format!(
                    "provisional BCM VIP SPI TX disabled by default policy (enable --enable-bcm-settings-tx / GREENLIGHT_BCM_SETTINGS_TX=1 to transmit '{}')",
                    key.as_str()
                ),
            );
        }
        // 5. Execute via MazdaGen1Hal & drain provisional 0x0390 VIP SPI frame
        if let Err(e) = self.hal.send_command(CarCommand::VehicleSetting(
            VehicleSettingCommand::Set {
                key,
                value: value.clone(),
            },
        )) {
            return VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, e.to_string());
        }
        let _ = self.hal.poll_event();
        let queued = self.drain_hal_vip_tx();

        // 6. Persist accepted setting cleanly via GL_DATA (w/ RAM fallback)
        let persisted = if let Some(ref persist) = self.persist {
            let v_clone = value.clone();
            persist.mutate_settings_immediate(move |s| {
                s.vehicle.set(key, v_clone);
            });
            true
        } else {
            false
        };

        self.state_revision = self.state_revision.wrapping_add(1);
        VehicleHalResponse::ok(
            format!("set vehicle setting {}={value:?}", key.as_str()),
            queued,
            persisted,
        )
    }

    fn handle_set_hud_brightness(&mut self, percent: u8) -> VehicleHalResponse {
        if !self.hal.is_add_hud_present() {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                "Active Driving Display (ADD HUD) hardware not present on this vehicle",
            );
        }
        if self.reverse_active {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::InhibitedByReverse,
                "FMVSS 111: ADD HUD brightness mutation inhibited while Reverse is engaged",
            );
        }
        if percent > 100 {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::InvalidValue,
                format!("ADD HUD brightness {percent} exceeds 0..=100"),
            );
        }
        if !self.hal.oem_tx_policy().add_hud_tx_enabled {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::DisabledByPolicy,
                "provisional ADD HUD VIP SPI TX disabled by default policy (enable --enable-add-hud-tx / GREENLIGHT_ADD_HUD_TX=1)",
            );
        }
        if let Err(e) = self
            .hal
            .send_command(CarCommand::Hud(HudCommand::SetHudBrightness { percent }))
        {
            return VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, e.to_string());
        }
        let queued = self.drain_hal_vip_tx();
        self.state_revision = self.state_revision.wrapping_add(1);
        VehicleHalResponse::ok(format!("set ADD HUD brightness={percent}%"), queued, false)
    }

    fn is_hud_source_allowed(&self, source: HudGuidanceSource, is_clear: bool) -> bool {
        match (self.active_tbt_owner, source) {
            (None, _) => true,
            (Some(ResourceOwner::CarPlay), HudGuidanceSource::CarPlay) => true,
            (Some(ResourceOwner::CarPlay), HudGuidanceSource::Manual) => is_clear,
            (Some(ResourceOwner::CarPlay), _) => false,
            (Some(ResourceOwner::Native), HudGuidanceSource::NativeMaps) => true,
            (Some(ResourceOwner::Native), HudGuidanceSource::Manual) => is_clear,
            (Some(ResourceOwner::Native), _) => false,
        }
    }

    fn handle_hud_command(
        &mut self,
        source: HudGuidanceSource,
        cmd: HudCommand,
    ) -> VehicleHalResponse {
        if let HudCommand::SetHudBrightness { percent } = cmd {
            return self.handle_set_hud_brightness(percent);
        }
        let is_clear = matches!(
            cmd,
            HudCommand::ClearHud | HudCommand::SetNavGuidance { active: false, .. }
        );
        if !self.hal.is_add_hud_present() {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::Unsupported,
                "Active Driving Display (ADD HUD) hardware not present on this vehicle",
            );
        }
        if !is_clear && self.reverse_active {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::InhibitedByReverse,
                "FMVSS 111: ADD HUD navigation guidance inhibited while Reverse is engaged",
            );
        }
        if !self.is_hud_source_allowed(source, is_clear) {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::InhibitedByTbtOwner,
                format!(
                    "HUD command from {source:?} inhibited while {:?} owns Turn-by-Turn guidance",
                    self.active_tbt_owner
                ),
            );
        }
        if !self.hal.oem_tx_policy().add_hud_tx_enabled {
            return VehicleHalResponse::rejected(
                VehicleHalStatus::DisabledByPolicy,
                "provisional ADD HUD VIP SPI TX disabled by default policy (enable --enable-add-hud-tx / GREENLIGHT_ADD_HUD_TX=1)",
            );
        }
        if let Err(e) = self.hal.send_command(CarCommand::Hud(cmd)) {
            return VehicleHalResponse::rejected(VehicleHalStatus::BadRequest, e.to_string());
        }
        let queued = self.drain_hal_vip_tx();
        VehicleHalResponse::ok(
            if is_clear {
                format!("cleared ADD HUD ({source:?})")
            } else {
                format!("updated ADD HUD guidance ({source:?})")
            },
            queued,
            false,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::persistence::PersistRuntimeConfig;
    use greenlight_daemon::vehicle_hal_ipc::{
        VehicleHalIpcServer, send_vehicle_hal_request,
    };
    use greenlight_hal::HudManeuver;
    use greenlight_hal_mazda_gen1::oem_controls::{
        PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS, PROVISIONAL_MSG_ADD_HUD_CLEAR,
        PROVISIONAL_MSG_ADD_HUD_GUIDANCE, PROVISIONAL_MSG_ADD_HUD_TEXT,
        PROVISIONAL_MSG_BCM_SETTING_SET,
    };
    use greenlight_hal_mazda_gen1::tuner::MSG_AM_AUDIO_SETTINGS;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Duration;

    static SOCK_SEQ: AtomicU64 = AtomicU64::new(1);

    struct TempSockDir(PathBuf);

    impl TempSockDir {
        fn new(tag: &str) -> Self {
            let seq = SOCK_SEQ.fetch_add(1, Ordering::Relaxed);
            let dir = std::env::temp_dir().join(format!(
                "gl-vhal-{tag}-{}-{seq}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            Self(dir)
        }
    }

    impl Drop for TempSockDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn default_config_fails_closed_with_zero_verified_controls_and_explicit_disabled_by_policy() {
        let mut coord = VehicleHalCoordinator::new(VehicleHalConfig::default(), None);
        let caps = coord.capabilities_snapshot();
        assert!(!caps.bose_amp_present);
        assert!(caps.bose_eq_verified.is_empty());
        assert!(!caps.add_hud_present);
        assert!(!caps.add_hud_verified);
        assert!(caps.bcm_settings_verified.is_empty());
        assert_eq!(caps.tx_policy, OemBusTxPolicy::default());

        // Bose-only param on StandardLine -> explicit Unsupported (zero VIP TX).
        let r_bose = coord.handle_request(VehicleHalRequest::SetAudioEq {
            param: AudioEqParam::Centerpoint,
            value: 1,
        });
        assert_eq!(r_bose.status, VehicleHalStatus::Unsupported);
        assert_eq!(r_bose.vip_frames_queued, 0);

        // Non-Bose EQ param with default policy -> explicit DisabledByPolicy (NEVER silent Ok!).
        let r_bass = coord.handle_request(VehicleHalRequest::SetAudioEq {
            param: AudioEqParam::Bass,
            value: 3,
        });
        assert_eq!(r_bass.status, VehicleHalStatus::DisabledByPolicy);
        assert_eq!(r_bass.vip_frames_queued, 0);
        assert!(!r_bass.persisted);
        assert_eq!(coord.pending_vip_tx_len(), 0);

        // BCM setting with default policy -> explicit DisabledByPolicy.
        let r_bcm = coord.handle_request(VehicleHalRequest::SetVehicleSetting {
            key: VehicleSettingKey::WalkAwayLock,
            value: VehicleSettingValue::Bool(true),
        });
        assert_eq!(r_bcm.status, VehicleHalStatus::DisabledByPolicy);
        assert_eq!(coord.pending_vip_tx_len(), 0);

        // ADD HUD setting & HUD command without ADD HUD hardware -> explicit Unsupported.
        let r_hud_set = coord.handle_request(VehicleHalRequest::SetVehicleSetting {
            key: VehicleSettingKey::HudHeight,
            value: VehicleSettingValue::Int(2),
        });
        assert_eq!(r_hud_set.status, VehicleHalStatus::Unsupported);
        let r_hud_br = coord.handle_request(VehicleHalRequest::SetHudBrightness { percent: 70 });
        assert_eq!(r_hud_br.status, VehicleHalStatus::Unsupported);
    }

    #[test]
    fn opt_in_bose_eq_and_bcm_persist_across_gl_data_and_emit_verified_vip_frames() {
        let dir = TempSockDir::new("persist");
        let persist = PersistRuntime::start_native(
            PersistRuntimeConfig::for_explicit_dir(dir.0.join("gl-data")),
        );
        let cfg = VehicleHalConfig {
            amp_profile: AmplifierProfile::BoseExternalAmp,
            has_add_hud_hw: true,
            tx_policy: OemBusTxPolicy {
                vbs_am_eq_tx_enabled: true,
                add_hud_tx_enabled: true,
                bcm_settings_tx_enabled: true,
            },
            ..VehicleHalConfig::default()
        };
        let mut coord = VehicleHalCoordinator::new(cfg.clone(), Some(Arc::clone(&persist)));

        // Kodo Rule 05: All 7 verified VBS_AM EQ controls visible; provisional HUD & BCM stay non-verified!
        let caps = coord.capabilities_snapshot();
        assert!(caps.bose_amp_present);
        assert_eq!(caps.bose_eq_verified.len(), 7);
        assert!(caps.add_hud_present);
        assert!(!caps.add_hud_verified);
        assert!(caps.bcm_settings_verified.is_empty());

        // Invalid EQ range -> explicit InvalidValue (no silent clamping!).
        let bad_eq = coord.handle_request(VehicleHalRequest::SetAudioEq {
            param: AudioEqParam::Bass,
            value: 12,
        });
        assert_eq!(bad_eq.status, VehicleHalStatus::InvalidValue);
        assert_eq!(coord.pending_vip_tx_len(), 0);

        // Valid Centerpoint & Bass -> Ok, emits verified 0x0189 frames, persists to GL_DATA!
        let ok_cp = coord.handle_request(VehicleHalRequest::SetAudioEq {
            param: AudioEqParam::Centerpoint,
            value: 1,
        });
        assert_eq!(ok_cp.status, VehicleHalStatus::Ok);
        assert_eq!(ok_cp.vip_frames_queued, 1);
        assert!(ok_cp.persisted);
        let tx_cp = coord.pop_vip_tx().unwrap();
        assert_eq!(tx_cp.msg_id, MSG_AM_AUDIO_SETTINGS);
        assert_eq!(tx_cp.payload, vec![0xA0, 0x83, 1]);

        let ok_bcm = coord.handle_request(VehicleHalRequest::SetVehicleSetting {
            key: VehicleSettingKey::WalkAwayLock,
            value: VehicleSettingValue::Bool(true),
        });
        assert_eq!(ok_bcm.status, VehicleHalStatus::Ok);
        assert_eq!(ok_bcm.vip_frames_queued, 1);
        assert!(ok_bcm.persisted);
        let tx_bcm = coord.pop_vip_tx().unwrap();
        assert_eq!(tx_bcm.msg_id, PROVISIONAL_MSG_BCM_SETTING_SET);

        // Hydrating a fresh coordinator from persisted UserSettings restores both with ZERO unsolicited VIP TX!
        let saved = persist.settings_snapshot();
        assert_eq!(
            saved.vehicle.get(VehicleSettingKey::WalkAwayLock),
            Some(&VehicleSettingValue::Bool(true))
        );
        assert_eq!(
            saved.vehicle.entries.get("eq.centerpoint"),
            Some(&VehicleSettingValue::Int(1))
        );
        let mut hydrated = VehicleHalCoordinator::new(cfg, None);
        assert!(hydrated.hydrate_from_settings(&saved));
        assert_eq!(hydrated.pending_vip_tx_len(), 0);
        let h_caps = hydrated.capabilities_snapshot();
        assert_eq!(h_caps.audio_eq_values.get("centerpoint"), Some(&1));
        assert_eq!(
            h_caps.vehicle_setting_values.get("walk_away_lock"),
            Some(&VehicleSettingValue::Bool(true))
        );
    }

    #[test]
    fn late_hydration_during_reverse_defers_bcm_and_restores_cleanly_after_reverse_disengages() {
        let mut settings = UserSettings::default();
        settings
            .vehicle
            .entries
            .insert("eq.bass".to_string(), VehicleSettingValue::Int(4));
        settings
            .vehicle
            .set(VehicleSettingKey::WalkAwayLock, VehicleSettingValue::Bool(true));
        settings
            .vehicle
            .set(VehicleSettingKey::DoorLockMode, VehicleSettingValue::Int(3));

        let cfg = VehicleHalConfig {
            amp_profile: AmplifierProfile::BoseExternalAmp,
            has_add_hud_hw: true,
            tx_policy: OemBusTxPolicy {
                vbs_am_eq_tx_enabled: true,
                add_hud_tx_enabled: true,
                bcm_settings_tx_enabled: true,
            },
            ..VehicleHalConfig::default()
        };
        let mut coord = VehicleHalCoordinator::new(cfg, None);
        coord.set_reverse_active(true);

        // Hydrating while Reverse is engaged restores EQ immediately, defers BCM (returns false),
        // and emits ZERO unsolicited VIP SPI TX frames.
        assert!(!coord.hydrate_from_settings(&settings));
        assert_eq!(coord.pending_vip_tx_len(), 0);
        let rev_caps = coord.capabilities_snapshot();
        assert!(rev_caps.reverse_active);
        assert_eq!(rev_caps.audio_eq_values.get("bass"), Some(&4));
        assert_eq!(
            rev_caps.vehicle_setting_values.get("walk_away_lock"),
            Some(&VehicleSettingValue::Bool(false))
        );

        // Once Reverse disengages, re-hydrating completes BCM restoration (returns true) with 0 TX.
        coord.set_reverse_active(false);
        assert!(coord.hydrate_from_settings(&settings));
        assert_eq!(coord.pending_vip_tx_len(), 0);
        let drive_caps = coord.capabilities_snapshot();
        assert!(!drive_caps.reverse_active);
        assert_eq!(drive_caps.audio_eq_values.get("bass"), Some(&4));
        assert_eq!(
            drive_caps.vehicle_setting_values.get("walk_away_lock"),
            Some(&VehicleSettingValue::Bool(true))
        );
        assert_eq!(
            drive_caps.vehicle_setting_values.get("door_lock_mode"),
            Some(&VehicleSettingValue::Int(3))
        );
    }

    #[test]
    fn android_auto_hud_obeys_tbt_mutual_exclusion_and_reverse_interlock() {
        let cfg = VehicleHalConfig {
            amp_profile: AmplifierProfile::StandardLine,
            has_add_hud_hw: true,
            tx_policy: OemBusTxPolicy {
                vbs_am_eq_tx_enabled: false,
                add_hud_tx_enabled: true,
                bcm_settings_tx_enabled: false,
            },
            ..VehicleHalConfig::default()
        };
        let mut coord = VehicleHalCoordinator::new(cfg, None);

        // When no CarPlay/Native TBT owner is active, Android Auto HUD guidance publishes cleanly.
        let aa_ok = coord.apply_hud_command(
            HudGuidanceSource::AndroidAuto,
            HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Left,
                distance_m: 150,
                road_name: Some("Lamar Blvd".into()),
                speed_limit_kph: Some(65),
            },
        );
        assert_eq!(aa_ok.status, VehicleHalStatus::Ok);
        assert_eq!(aa_ok.vip_frames_queued, 2);
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_GUIDANCE
        );
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_TEXT
        );

        // During FMVSS 111 Reverse, AA guidance is inhibited while AA ClearHud remains fail-safe.
        coord.set_reverse_active(true);
        let aa_rev = coord.apply_hud_command(
            HudGuidanceSource::AndroidAuto,
            HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Right,
                distance_m: 50,
                road_name: None,
                speed_limit_kph: None,
            },
        );
        assert_eq!(aa_rev.status, VehicleHalStatus::InhibitedByReverse);
        assert_eq!(coord.pending_vip_tx_len(), 0);
        let aa_clear =
            coord.apply_hud_command(HudGuidanceSource::AndroidAuto, HudCommand::ClearHud);
        assert_eq!(aa_clear.status, VehicleHalStatus::Ok);
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_CLEAR
        );
        coord.set_reverse_active(false);

        // While CarPlay owns Turn-by-Turn, Android Auto HUD guidance is inhibited.
        coord.sync_tbt_owner_from_modes(Some(Entity::Controller));
        let aa_blocked = coord.apply_hud_command(
            HudGuidanceSource::AndroidAuto,
            HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Straight,
                distance_m: 200,
                road_name: None,
                speed_limit_kph: None,
            },
        );
        assert_eq!(aa_blocked.status, VehicleHalStatus::InhibitedByTbtOwner);
        assert_eq!(coord.pending_vip_tx_len(), 0);
    }

    #[test]
    fn cli_vehicle_hal_sock_rejects_flag_like_values() {
        let args = vec![
            "greenlightd".to_string(),
            "--vehicle-hal-sock".to_string(),
            "--amp-bose".to_string(),
        ];
        let cfg = VehicleHalConfig::from_env_and_args(&args);
        assert_eq!(cfg.amp_profile, AmplifierProfile::BoseExternalAmp);
        assert_eq!(cfg.ipc_socket_path, default_socket_path());
    }

    #[test]
    fn tbt_mutual_exclusion_and_fmvss111_reverse_interlock_protect_car_hud_and_bcm() {
        let cfg = VehicleHalConfig {
            amp_profile: AmplifierProfile::StandardLine,
            has_add_hud_hw: true,
            tx_policy: OemBusTxPolicy {
                vbs_am_eq_tx_enabled: true,
                add_hud_tx_enabled: true,
                bcm_settings_tx_enabled: true,
            },
            ..VehicleHalConfig::default()
        };
        let mut coord = VehicleHalCoordinator::new(cfg, None);

        // 1. CarPlay owns Turn-by-Turn -> NativeMaps HUD updates & ClearHud MUST be inhibited!
        coord.sync_tbt_owner_from_modes(Some(Entity::Controller));
        let cp_ok = coord.apply_hud_command(
            HudGuidanceSource::CarPlay,
            HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Right,
                distance_m: 300,
                road_name: Some("Congress Ave".into()),
                speed_limit_kph: Some(55),
            },
        );
        assert_eq!(cp_ok.status, VehicleHalStatus::Ok);
        assert_eq!(cp_ok.vip_frames_queued, 2); // guidance + 1 text chunk
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_GUIDANCE
        );
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_TEXT
        );

        let native_blocked = coord.apply_hud_command(
            HudGuidanceSource::NativeMaps,
            HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Left,
                distance_m: 120,
                road_name: Some("State St".into()),
                speed_limit_kph: None,
            },
        );
        assert_eq!(native_blocked.status, VehicleHalStatus::InhibitedByTbtOwner);
        let native_clear_blocked =
            coord.apply_hud_command(HudGuidanceSource::NativeMaps, HudCommand::ClearHud);
        assert_eq!(
            native_clear_blocked.status,
            VehicleHalStatus::InhibitedByTbtOwner
        );
        assert_eq!(coord.pending_vip_tx_len(), 0);
        assert!(coord.capabilities_snapshot().hud_guidance_active);

        // 2. FMVSS 111 Reverse inhibits HUD nav, HUD brightness, and BCM writes, while ClearHud remains fail-safe!
        coord.set_reverse_active(true);
        assert_eq!(
            coord
                .apply_hud_command(
                    HudGuidanceSource::CarPlay,
                    HudCommand::SetNavGuidance {
                        active: true,
                        maneuver: HudManeuver::Straight,
                        distance_m: 50,
                        road_name: None,
                        speed_limit_kph: None,
                    },
                )
                .status,
            VehicleHalStatus::InhibitedByReverse
        );
        assert_eq!(
            coord
                .handle_request(VehicleHalRequest::SetHudBrightness { percent: 40 })
                .status,
            VehicleHalStatus::InhibitedByReverse
        );
        assert_eq!(
            coord
                .handle_request(VehicleHalRequest::SetVehicleSetting {
                    key: VehicleSettingKey::DoorLockMode,
                    value: VehicleSettingValue::Int(2),
                })
                .status,
            VehicleHalStatus::InhibitedByReverse
        );
        assert_eq!(coord.pending_vip_tx_len(), 0);

        let clear_in_rev =
            coord.apply_hud_command(HudGuidanceSource::CarPlay, HudCommand::ClearHud);
        assert_eq!(clear_in_rev.status, VehicleHalStatus::Ok);
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_CLEAR
        );

        // Disengaging Reverse re-enables HUD brightness cleanly.
        coord.set_reverse_active(false);
        let br_ok = coord.handle_request(VehicleHalRequest::SetHudBrightness { percent: 85 });
        assert_eq!(br_ok.status, VehicleHalStatus::Ok);
        assert_eq!(
            coord.pop_vip_tx().unwrap().msg_id,
            PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS
        );
    }

    #[test]
    fn non_blocking_unix_ipc_roundtrip_serves_capabilities_and_honest_rejections() {
        let dir = TempSockDir::new("ipc");
        let sock_path = dir.0.join("vehicle-hal.sock");
        let mut server = VehicleHalIpcServer::bind(&sock_path, true).unwrap();
        let mut coord = VehicleHalCoordinator::new(VehicleHalConfig::default(), None);

        // Spawn client in background thread while main thread polls non-blocking (mirrors 60 Hz compositor).
        let sock_c = sock_path.clone();
        let client_handle = std::thread::spawn(move || {
            let caps_resp = send_vehicle_hal_request(
                &sock_c,
                VehicleHalRequest::GetCapabilities,
                Duration::from_millis(500),
            )
            .unwrap();
            let eq_resp = send_vehicle_hal_request(
                &sock_c,
                VehicleHalRequest::SetAudioEq {
                    param: AudioEqParam::Bass,
                    value: 2,
                },
                Duration::from_millis(500),
            )
            .unwrap();
            (caps_resp, eq_resp)
        });

        let deadline = std::time::Instant::now() + Duration::from_millis(500);
        let mut total_served = 0usize;
        while total_served < 2 && std::time::Instant::now() < deadline {
            total_served += server.poll_and_serve(4, |req| coord.handle_request(req));
            std::thread::sleep(Duration::from_millis(2));
        }

        let (caps_resp, eq_resp) = client_handle.join().unwrap();
        assert_eq!(caps_resp.status, VehicleHalStatus::Ok);
        let snap = caps_resp.capabilities.expect("capabilities payload");
        assert!(snap.bose_eq_verified.is_empty());
        assert!(!snap.add_hud_verified);
        assert!(snap.bcm_settings_verified.is_empty());

        assert_eq!(eq_resp.status, VehicleHalStatus::DisabledByPolicy);
        assert_eq!(eq_resp.vip_frames_queued, 0);
    }

    #[test]
    fn kodo_oem_settings_ui_roundtrip_capability_gating_glctl_sync_and_rejection_snapback() {
        use greenlight_kodo::state::{
            KodoEngine, KodoInput, KodoSettingValue, SettingCategoryId, SettingKind, SettingRowId,
        };

        // 1. Default fail-closed config -> 0 verified OEM rows, identical 4-tab v1.0 Settings!
        let coord_default = VehicleHalCoordinator::new(VehicleHalConfig::default(), None);
        let mut eng = KodoEngine::new_live();
        eng.handle_input(
            KodoInput::VehicleCapabilitiesUpdated(coord_default.kodo_vehicle_state()),
            1.0,
        );
        assert_eq!(eng.settings_cats().len(), 4);
        assert!(eng.category_index(SettingCategoryId::Vehicle).is_none());
        assert_eq!(eng.settings_cats()[0].rows.len(), 2); // Nav Ducking + Startup Vol Cap only
        assert!(eng.find_setting_row(SettingRowId::SystemAmplifier).is_none());

        // 2. Bose External Amp + opt-in VBS_AM EQ TX -> 7 verified EQ rows at top of Audio + Amplifier info row!
        let cfg_bose = VehicleHalConfig {
            amp_profile: AmplifierProfile::BoseExternalAmp,
            tx_policy: OemBusTxPolicy {
                vbs_am_eq_tx_enabled: true,
                ..OemBusTxPolicy::default()
            },
            ..VehicleHalConfig::default()
        };
        let mut coord_bose = VehicleHalCoordinator::new(cfg_bose, None);
        eng.handle_input(
            KodoInput::VehicleCapabilitiesUpdated(coord_bose.kodo_vehicle_state()),
            1.1,
        );
        assert_eq!(eng.settings_cats().len(), 4); // Vehicle stays hidden (BCM/HUD are still OptInExperimental)
        assert_eq!(eng.settings_cats()[0].rows.len(), 9); // 7 Bose EQ + Nav Ducking + Startup Vol Cap
        assert!(eng.find_setting_row(SettingRowId::SystemAmplifier).is_some());

        // Kodo action SetAudioEq(Bass, +3) -> accepted by coordinator, queues 0x0189 VIP TX, bumps revision!
        let rev0 = coord_bose.state_revision();
        let resp = coord_bose
            .apply_kodo_action(KodoAction::SetAudioEq {
                param: AudioEqParam::Bass,
                value: 3,
            })
            .expect("handled OEM action");
        assert!(resp.status.is_ok());
        assert_eq!(resp.vip_frames_queued, 1);
        assert!(coord_bose.state_revision() > rev0);
        assert_eq!(
            coord_bose.pop_vip_tx().unwrap().msg_id,
            greenlight_hal_mazda_gen1::tuner::MSG_AM_AUDIO_SETTINGS
        );

        // 3. External glctl IPC mutation (Centerpoint=1) -> revision bump -> Kodo live sync!
        let rev1 = coord_bose.state_revision();
        let ipc_resp = coord_bose.handle_request(VehicleHalRequest::SetAudioEq {
            param: AudioEqParam::Centerpoint,
            value: 1,
        });
        assert!(ipc_resp.status.is_ok());
        assert!(coord_bose.state_revision() > rev1);
        eng.handle_input(
            KodoInput::VehicleCapabilitiesUpdated(coord_bose.kodo_vehicle_state()),
            1.2,
        );
        assert!(matches!(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Centerpoint))
                .map(|r| r.kind),
            Some(SettingKind::Toggle { on: true })
        ));
        assert!(matches!(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Bass))
                .map(|r| r.kind),
            Some(SettingKind::Slider { val: 3, .. })
        ));

        // 4. FMVSS 111 Reverse rejection snap-back: rejected SetVehicleSetting NEVER lies or queues TX!
        coord_bose.set_reverse_active(true);
        let rej = coord_bose
            .apply_kodo_action(KodoAction::SetVehicleSetting {
                key: VehicleSettingKey::WalkAwayLock,
                value: KodoSettingValue::Bool(true),
            })
            .expect("handled OEM action");
        assert_eq!(rej.status, VehicleHalStatus::InhibitedByReverse);
        assert_eq!(rej.vip_frames_queued, 0);
    }

    #[test]
    fn system_lifecycle_ipc_enforces_interlocks_and_single_flight_dispatch() {
        use greenlight_daemon::system_lifecycle::{
            InstallMode, STOCK_FFX00_BACKUP_BYTES, SafetyInterlockBlock, SystemTransitionKind,
            SystemTransitionState, UsbKeyVerifier,
        };

        let dir = TempSockDir::new("syslife-ipc");
        let backup = dir.0.join("ffx00-stock.bin");
        let mut raw_backup = vec![0u8; STOCK_FFX00_BACKUP_BYTES as usize];
        raw_backup[0..4].copy_from_slice(b"TOOB");
        raw_backup[4..8].copy_from_slice(&1u32.to_le_bytes());
        let off = 0x40;
        raw_backup[off..off + 4].copy_from_slice(&0u32.to_le_bytes());
        raw_backup[off + 4..off + 8].copy_from_slice(&20u32.to_le_bytes());
        raw_backup[off + 8..off + 12].copy_from_slice(&4096u32.to_le_bytes());
        raw_backup[off + 12..off + 16].copy_from_slice(&1u32.to_le_bytes());
        raw_backup[off + 16..off + 20].copy_from_slice(&8u32.to_le_bytes());
        raw_backup[512 + 0x24..512 + 0x28].copy_from_slice(&0x016f_2818u32.to_le_bytes());
        std::fs::write(&backup, raw_backup).unwrap();

        let lc = Arc::new(Mutex::new(SystemLifecycleController::new(
            InstallMode::DirectIbc,
            false,
            backup,
            None,
            UsbKeyVerifier::production_default(),
        )));
        let (tx, rx) = mpsc::sync_channel::<SystemTransitionKind>(1);
        let mut coord = VehicleHalCoordinator::new(VehicleHalConfig::default(), None);
        coord.attach_system_lifecycle(Arc::clone(&lc), Some(tx));

        // 1. Absent VIP telemetry -> Uninstall fails closed with BLOCKED_BY_INTERLOCK!
        let r_blocked = coord.handle_request(VehicleHalRequest::UninstallGreenlight);
        assert_eq!(r_blocked.status, VehicleHalStatus::BlockedByInterlock);
        assert!(rx.try_recv().is_err(), "blocked transition must not enqueue");
        let snap_b = r_blocked.system_lifecycle.expect("lifecycle snapshot");
        assert_eq!(
            snap_b.transition,
            SystemTransitionState::Blocked {
                kind: SystemTransitionKind::Uninstall,
                reason: SafetyInterlockBlock::TelemetryUnavailable,
            }
        );

        // 2. Dismiss blocked banner -> returns to Idle.
        let r_dismiss = coord.handle_request(VehicleHalRequest::DismissTransitionBlocked);
        assert_eq!(r_dismiss.status, VehicleHalStatus::Ok);
        assert_eq!(
            r_dismiss.system_lifecycle.unwrap().transition,
            SystemTransitionState::Idle
        );

        // 3. Populate fresh passing VIP telemetry -> Check #1 passes, queues single-flight Uninstall!
        {
            let now_ms = monotonic_now_ms();
            let mut g = lc.lock().unwrap();
            g.telemetry_mut().acc_on = true;
            g.telemetry_mut().reverse_active = false;
            g.telemetry_mut().update_speed(0, now_ms);
            g.telemetry_mut().update_parked(true, now_ms);
            g.telemetry_mut().update_battery_mv(12_400, now_ms);
        }
        let r_ok = coord.handle_request(VehicleHalRequest::UninstallGreenlight);
        assert_eq!(r_ok.status, VehicleHalStatus::Ok);
        assert_eq!(rx.try_recv().unwrap(), SystemTransitionKind::Uninstall);
        assert!(matches!(
            r_ok.system_lifecycle.unwrap().transition,
            SystemTransitionState::InProgress {
                kind: SystemTransitionKind::Uninstall,
                ..
            }
        ));

        // 4. Duplicate request #2 while InProgress -> Busy WITHOUT corrupting live InProgress!
        let r_busy = coord.handle_request(VehicleHalRequest::RebootToStock);
        assert_eq!(r_busy.status, VehicleHalStatus::BlockedByInterlock);
        assert!(rx.try_recv().is_err(), "duplicate request #2 must not enqueue");
        assert!(
            matches!(
                r_busy.system_lifecycle.unwrap().transition,
                SystemTransitionState::InProgress {
                    kind: SystemTransitionKind::Uninstall,
                    ..
                }
            ),
            "Busy rejection MUST preserve active InProgress state instead of overwriting it"
        );

        // 5. Request #3 STILL gets Busy (proves single-flight cannot be bypassed after request #2)!
        let r_busy_3 = coord.handle_request(VehicleHalRequest::RebootToStock);
        assert_eq!(r_busy_3.status, VehicleHalStatus::BlockedByInterlock);
        assert!(rx.try_recv().is_err(), "duplicate request #3 must not enqueue");
        assert!(matches!(
            r_busy_3.system_lifecycle.unwrap().transition,
            SystemTransitionState::InProgress {
                kind: SystemTransitionKind::Uninstall,
                ..
            }
        ));
    }
}
