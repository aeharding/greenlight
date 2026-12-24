//! Zero-SD dual-boot lifecycle state, safety interlocks, and reusable Zero-Box Confirm Overlays (#28, #29, #54, #55).

use mzd_protocol::{
    BodyLightingWipersEvent, IgnitionState, MAINT_ACTION_RESET_AVG_FUEL, MaintenanceAction,
    SafetyAdasEvent, VehicleGear, VehicleWarningsEvent,
};

use super::nav::NavRoute;
use super::warnings::{
    WarningId, active_critical_mask, build_active_warnings_snapshot, clamp_warnings_list_window,
    compute_active_warning_mask, first_unacked_critical,
};
use super::{
    ConfirmKind, InterlockBlockReason, KodoAction, KodoEngine, LifecycleOpKind, LifecycleOpState,
    MaintenanceServiceId, Screen, SettingCategoryId, SettingRowId, SettingsZone,
    SystemLifecycleUiState, UsbKeyKind, UsbOsBundleUi, UsbUpdateMode, VehicleTab, VehicleZone,
};

impl KodoEngine {
    /// Read-only view of the active Zero-SD dual-boot, uninstall & USB Key lifecycle state (#55).
    pub fn system_lifecycle(&self) -> SystemLifecycleUiState {
        self.lifecycle
    }

    /// Active safety interlock block reason for `op`, or `None` if safely permitted (#54, #55).
    pub fn effective_interlock_block(&self, op: LifecycleOpKind) -> Option<InterlockBlockReason> {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return Some(InterlockBlockReason::ReverseEngaged);
        }
        if let Some(reason) = self.lifecycle.interlock_block {
            let applies = match reason {
                // BackupUnverified blocks Uninstall unconditionally and RebootToStock on Direct-IBC
                // (never blocks USB Update recovery or entering standalone `mzd-boot` Boot Options).
                InterlockBlockReason::BackupUnverified => {
                    op == LifecycleOpKind::Uninstall
                        || (op == LifecycleOpKind::RebootToStock
                            && self.lifecycle.direct_ibc_installed)
                }
                // LowBattery blocks flash-writing ops (Uninstall / USB Update); one-shot reboot
                // and entering standalone `mzd-boot` Boot Options do not write eMMC.
                InterlockBlockReason::LowBattery => !matches!(
                    op,
                    LifecycleOpKind::RebootToStock | LifecycleOpKind::BootOptions
                ),
                _ => true,
            };
            if applies {
                return Some(reason);
            }
        }
        if self.lifecycle.is_moving_or_unparked() {
            return Some(if self.lifecycle.speed_kph_x10 > 0 {
                InterlockBlockReason::VehicleMoving
            } else {
                InterlockBlockReason::NotParked
            });
        }
        None
    }

    /// Active safety interlock block for the native Kodo USB OS bundle modal (`Try` vs `Install`).
    ///
    /// Matches Layer-1 `interlock_block(require_battery)`: Reverse, moving/unparked, ACC off,
    /// stale telemetry, and Busy block both `Try` and `Install`; `LowBattery` blocks permanent
    /// `Install` only (RAM-only `Try` does not write eMMC).
    pub fn effective_usb_bundle_interlock_block(
        &self,
        is_install: bool,
    ) -> Option<InterlockBlockReason> {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return Some(InterlockBlockReason::ReverseEngaged);
        }
        if let Some(reason) = self.lifecycle.interlock_block {
            let applies = match reason {
                InterlockBlockReason::BackupUnverified => false,
                InterlockBlockReason::LowBattery => is_install,
                _ => true,
            };
            if applies {
                return Some(reason);
            }
        }
        if self.lifecycle.is_moving_or_unparked() {
            return Some(if self.lifecycle.speed_kph_x10 > 0 {
                InterlockBlockReason::VehicleMoving
            } else {
                InterlockBlockReason::NotParked
            });
        }
        None
    }

    /// Update live verified USB OS bundle state from Layer-1 `EvtUsbBundleReady` (`0x0015`).
    pub fn set_usb_os_bundle(&mut self, next: Option<UsbOsBundleUi>) {
        let prev = self.usb_os_bundle;
        self.usb_os_bundle = next;
        match next {
            None => {
                // Auto-dismiss at 0 ms on USB removal (`present == false`).
                self.usb_os_bundle_dismissed_fp = None;
                if matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. })) {
                    self.confirm = None;
                }
                if matches!(
                    self.paused_confirm,
                    Some(ConfirmKind::UsbOsBundlePrompt { .. })
                ) {
                    self.paused_confirm = None;
                }
            }
            Some(bundle) => {
                let swapped_bundle = prev.is_some_and(|p| p.fingerprint != bundle.fingerprint);
                if swapped_bundle {
                    self.usb_os_bundle_dismissed_fp = None;
                    if matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. })) {
                        self.confirm = None;
                    }
                    if matches!(
                        self.paused_confirm,
                        Some(ConfirmKind::UsbOsBundlePrompt { .. })
                    ) {
                        self.paused_confirm = None;
                    }
                } else if matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. }))
                    && prev != Some(bundle)
                {
                    // Refresh live metadata (e.g. `can_install` flipped) safely with `Cancel` default.
                    self.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle });
                    return;
                } else if matches!(
                    self.paused_confirm,
                    Some(ConfirmKind::UsbOsBundlePrompt { .. })
                ) && prev != Some(bundle)
                {
                    self.paused_confirm = Some(ConfirmKind::UsbOsBundlePrompt { bundle });
                }
                self.maybe_present_usb_os_bundle_prompt();
            }
        }
        self.sync_frame_immediate();
    }

    /// Update live vehicle speed (`0.1 km/h`) from `/run/mzd/state.shm` or `EvtVehicle`.
    /// Immediately hides/blocks USB OS prompts whenever `speed_kph_x10 > 0`.
    pub fn set_vehicle_speed_kph_x10(&mut self, speed_kph_x10: u16) {
        self.lifecycle.speed_kph_x10 = speed_kph_x10;
        self.vehicle_tel.speed_kph_x10 = speed_kph_x10;
        if speed_kph_x10 > 0 {
            if matches!(
                self.confirm,
                Some(
                    ConfirmKind::UsbOsBundlePrompt { .. }
                        | ConfirmKind::UsbKeyPrompt { .. }
                        | ConfirmKind::UsbUpdateConfirm { .. }
                        | ConfirmKind::MaintenanceReset { .. }
                )
            ) {
                self.confirm = None;
            }
            if matches!(
                self.paused_confirm,
                Some(
                    ConfirmKind::UsbOsBundlePrompt { .. }
                        | ConfirmKind::UsbKeyPrompt { .. }
                        | ConfirmKind::UsbUpdateConfirm { .. }
                        | ConfirmKind::MaintenanceReset { .. }
                )
            ) {
                self.paused_confirm = None;
            }
        } else {
            self.maybe_present_usb_os_bundle_prompt();
        }
        self.sync_frame_immediate();
    }

    /// Open the native Kodo USB OS bundle modal when a verified bundle is plugged in, not yet
    /// dismissed, not already running in live-USB Try mode, vehicle is safely stationary/parked,
    /// not in Reverse, awake, and no higher-priority confirm or lifecycle operation is active.
    pub(crate) fn maybe_present_usb_os_bundle_prompt(&mut self) {
        if self.lifecycle.live_usb_try {
            return;
        }
        let Some(bundle) = self.usb_os_bundle else {
            return;
        };
        if self.usb_os_bundle_dismissed_fp == Some(bundle.fingerprint) {
            return;
        }
        if self.hw_reverse_engaged
            || self.screen == Screen::Reverse
            || !self.awake
            || self.confirm.is_some()
            || !matches!(self.lifecycle.op_state, LifecycleOpState::Idle)
            || self.effective_usb_bundle_interlock_block(false).is_some()
        {
            return;
        }
        self.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle });
    }

    /// True when vehicle motion or gear state violates Layer-1's parked safety gate
    /// (`speed_kph_x10 > 0`, `Drive`/`Low`/`Reverse`, or `lifecycle.is_moving_or_unparked()`).
    pub(crate) fn is_vehicle_unparked_for_interlock(&self) -> bool {
        self.lifecycle.is_moving_or_unparked()
            || self.vehicle_tel.speed_kph_x10 > 0
            || matches!(
                self.vehicle_tel.gear,
                VehicleGear::Drive | VehicleGear::Low | VehicleGear::Reverse
            )
    }

    /// Returns the right-aligned disabled badge (`"Park Required"`, `"Low Battery"`, `"Backup Missing"`,
    /// `"Ignition Required"`, `"Busy"`) for safety-gated `Settings -> System` & `Settings -> Vehicle`
    /// rows when blocked (#55, Wave 29).
    pub fn setting_row_disabled_badge(&self, id: SettingRowId) -> Option<&'static str> {
        match id {
            SettingRowId::SystemBootOptions => self
                .effective_interlock_block(LifecycleOpKind::BootOptions)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::SystemRebootStock => self
                .effective_interlock_block(LifecycleOpKind::RebootToStock)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::SystemUsbKey => self
                .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::VehicleSetting(key) => {
                if self.hw_reverse_engaged || self.screen == Screen::Reverse {
                    Some("Park Required")
                } else if self.vehicle_tel.ignition != IgnitionState::Run {
                    Some("Ignition Required")
                } else if key.requires_parked() && self.is_vehicle_unparked_for_interlock() {
                    Some("Park Required")
                } else {
                    None
                }
            }
            SettingRowId::VehicleHudBrightnessPercent => {
                if self.hw_reverse_engaged || self.screen == Screen::Reverse {
                    Some("Park Required")
                } else if self.vehicle_tel.ignition != IgnitionState::Run {
                    Some("Ignition Required")
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// Disabled badge (`"Park Required"` / `"Ignition Required"`) for Vehicle app maintenance and
    /// average-fuel writes (`CmdMaintenanceAction`, matching Layer-1 `mzdd-core` Parked + IG-ON 1:1).
    pub fn maintenance_action_disabled_badge(&self) -> Option<&'static str> {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            Some("Park Required")
        } else if self.vehicle_tel.ignition != IgnitionState::Run {
            Some("Ignition Required")
        } else if self.is_vehicle_unparked_for_interlock() {
            Some("Park Required")
        } else {
            None
        }
    }

    /// Canonical confirm-gated Maintenance reset specification `(action, title, detail)` by Concept C service.
    pub const fn vehicle_service_reset_spec(
        service: MaintenanceServiceId,
        oil_flexible: bool,
    ) -> (MaintenanceAction, &'static str, &'static str) {
        match service {
            MaintenanceServiceId::Oil if oil_flexible => (
                MaintenanceAction::reset_oil_deterioration(),
                "Reset Oil Life?",
                "Resets flexible engine oil life monitor to 100%.",
            ),
            MaintenanceServiceId::Oil => (
                MaintenanceAction::clear_oil_change(),
                "Reset Oil Change?",
                "Resets oil change reminder & clears cluster wrench.",
            ),
            MaintenanceServiceId::Tires => (
                MaintenanceAction::clear_tire_rotation(),
                "Reset Tire Rotation?",
                "Resets tire rotation reminder & clears cluster wrench.",
            ),
            MaintenanceServiceId::Scheduled => (
                MaintenanceAction::clear_scheduled_maint(),
                "Reset Scheduled Service?",
                "Resets scheduled maintenance reminder & clears cluster wrench.",
            ),
        }
    }

    /// Canonical confirm-gated Vehicle reset specification `(action, title, detail)` by tab & index.
    pub const fn vehicle_reset_spec(
        tab: VehicleTab,
        idx: usize,
    ) -> Option<(MaintenanceAction, &'static str, &'static str)> {
        match (tab, idx) {
            (VehicleTab::Economy, 0) => Some((
                MaintenanceAction::reset_avg_fuel(),
                "Reset Average Fuel?",
                "Clears cluster average fuel economy & trip baseline.",
            )),
            (VehicleTab::Maintenance, 0) => Some(Self::vehicle_service_reset_spec(
                MaintenanceServiceId::Oil,
                true,
            )),
            (VehicleTab::Maintenance, 1) => Some(Self::vehicle_service_reset_spec(
                MaintenanceServiceId::Oil,
                false,
            )),
            (VehicleTab::Maintenance, 2) => Some(Self::vehicle_service_reset_spec(
                MaintenanceServiceId::Scheduled,
                false,
            )),
            (VehicleTab::Maintenance, 3) => Some(Self::vehicle_service_reset_spec(
                MaintenanceServiceId::Tires,
                false,
            )),
            _ => None,
        }
    }

    /// Open a confirm-gated Economy Average Fuel reset overlay if parked & IG-ON, else show calm notice.
    pub(crate) fn request_vehicle_avg_fuel_reset(&mut self) {
        if let Some(badge) = self.maintenance_action_disabled_badge() {
            let msg = match badge {
                "Ignition Required" => "Switch Ignition to ON to reset",
                _ => "Shift to Park to reset",
            };
            self.set_status_notice_for(msg, 3.0);
            return;
        }
        if let Some((action, title, detail)) = Self::vehicle_reset_spec(VehicleTab::Economy, 0) {
            self.open_confirm(ConfirmKind::MaintenanceReset {
                action,
                service: None,
                title,
                detail,
            });
        }
    }

    /// Open a confirm-gated Concept C Maintenance service reset overlay if parked & IG-ON.
    pub(crate) fn request_maint_service_reset(&mut self, service: MaintenanceServiceId) {
        if let Some(badge) = self.maintenance_action_disabled_badge() {
            let msg = match badge {
                "Ignition Required" => "Switch Ignition to ON to reset",
                _ => "Shift to Park to reset",
            };
            self.set_status_notice_for(msg, 3.0);
            return;
        }
        let (action, title, detail) = Self::vehicle_service_reset_spec(
            service,
            self.vehicle_tel.maint_schedules.oil_flexible,
        );
        self.open_confirm(ConfirmKind::MaintenanceReset {
            action,
            service: Some(service),
            title,
            detail,
        });
    }

    /// Dismiss the sticky first-boot removable-USB notice explicitly (also auto-clears at 0 ms on USB unplug, #55).
    pub fn dismiss_first_boot_notice(&mut self) {
        if self.lifecycle.first_boot_usb_notice {
            self.lifecycle.first_boot_usb_notice = false;
            self.push_action(KodoAction::DismissFirstBootNotice);
            self.sync_frame_immediate();
        }
    }

    /// Update live-USB Try mode immediately from `StateSnapshot.flags` (`MzdFlags::LIVE_USB`, bit 21)
    /// so Settings -> System (`"Return to Mazda Connect"`) and USB popup suppression stay coherent
    /// even before the first `HalEvent::Lifecycle` frame arrives.
    pub fn set_live_usb_try(&mut self, live_usb_try: bool) {
        if self.lifecycle.live_usb_try == live_usb_try {
            return;
        }
        self.lifecycle.live_usb_try = live_usb_try;
        self.rebuild_system_settings_rows_preserving_focus();
        if live_usb_try && matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. })) {
            self.confirm = None;
        }
        if live_usb_try
            && matches!(
                self.paused_confirm,
                Some(ConfirmKind::UsbOsBundlePrompt { .. })
            )
        {
            self.paused_confirm = None;
        }
        self.sync_frame_immediate();
    }

    /// Update Zero-SD storage mode, optional SD card presence, first-boot removable-USB notice,
    /// vehicle safety interlocks, verified Ed25519 USB Key, and Step-3 lifecycle op state (#54, #55).
    pub fn set_system_lifecycle(&mut self, next: SystemLifecycleUiState) {
        let prev = self.lifecycle;
        let usb_now_present = next.usb_key.is_some();
        let usb_freshly_inserted = usb_now_present && !self.last_usb_key_present;
        if !usb_now_present {
            self.usb_prompt_dismissed = false;
        }
        self.last_usb_key_present = usb_now_present;
        self.lifecycle = next;
        if !matches!(self.lifecycle.op_state, LifecycleOpState::Idle) {
            self.cancel_boot_veil_immediate();
        }

        // Keep Settings -> System -> Storage row synced honestly with live storage mode.
        let storage_changed = self.system_storage_text.as_str() != next.storage_mode.label();
        self.system_storage_text
            .set_trunc(next.storage_mode.label());
        if prev.direct_ibc_installed != next.direct_ibc_installed
            || prev.live_usb_try != next.live_usb_try
            || prev.usb_key != next.usb_key
            || prev.storage_mode != next.storage_mode
            || storage_changed
        {
            self.rebuild_system_settings_rows_preserving_focus();
        }

        // Defense-in-depth: live-USB Try mode never keeps a USB OS bundle modal open.
        if next.live_usb_try && matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. }))
        {
            self.confirm = None;
        }
        if next.live_usb_try
            && matches!(
                self.paused_confirm,
                Some(ConfirmKind::UsbOsBundlePrompt { .. })
            )
        {
            self.paused_confirm = None;
        }

        // Auto-dismiss passive USB Key prompt / USB Update confirm at 0 ms on unplug or motion!
        if !usb_now_present {
            if matches!(
                self.confirm,
                Some(ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbUpdateConfirm { .. })
            ) {
                self.confirm = None;
            }
            if matches!(
                self.paused_confirm,
                Some(ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbUpdateConfirm { .. })
            ) {
                self.paused_confirm = None;
            }
        }

        // If vehicle starts moving or an interlock trips mid-confirm -> 0 ms abort!
        if next.is_moving_or_unparked() || next.interlock_block.is_some() {
            if matches!(self.confirm, Some(ConfirmKind::MaintenanceReset { .. }))
                && self.maintenance_action_disabled_badge().is_some()
            {
                self.confirm = None;
            }
            if matches!(
                self.paused_confirm,
                Some(ConfirmKind::MaintenanceReset { .. })
            ) && self.maintenance_action_disabled_badge().is_some()
            {
                self.paused_confirm = None;
            }
            if matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. }))
                && self.effective_usb_bundle_interlock_block(false).is_some()
            {
                self.confirm = None;
            }
            if matches!(
                self.paused_confirm,
                Some(ConfirmKind::UsbOsBundlePrompt { .. })
            ) && self.effective_usb_bundle_interlock_block(false).is_some()
            {
                self.paused_confirm = None;
            }
            if let Some(ConfirmKind::UsbKeyPrompt { kind: usb_kind, .. }) = self.confirm
                && (next.is_moving_or_unparked()
                    || (usb_kind == UsbKeyKind::Update
                        && self
                            .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                            .is_some()))
            {
                self.confirm = None;
            }
            if let Some(ConfirmKind::UsbKeyPrompt { kind: usb_kind, .. }) = self.paused_confirm
                && (next.is_moving_or_unparked()
                    || (usb_kind == UsbKeyKind::Update
                        && self
                            .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                            .is_some()))
            {
                self.paused_confirm = None;
            }
            if matches!(self.confirm, Some(ConfirmKind::UsbUpdateConfirm { .. }))
                && let Some(reason) = self.effective_interlock_block(LifecycleOpKind::UsbUpdate)
            {
                self.confirm = None;
                if self.screen != Screen::Reverse {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::UsbUpdate), 3.0);
                }
            } else if self.confirm == Some(ConfirmKind::RebootToStock)
                && let Some(reason) = self.effective_interlock_block(LifecycleOpKind::RebootToStock)
            {
                self.confirm = None;
                if self.screen != Screen::Reverse {
                    self.set_status_notice_for(
                        reason.notice_text(LifecycleOpKind::RebootToStock),
                        3.0,
                    );
                }
            }
            if (matches!(
                self.paused_confirm,
                Some(ConfirmKind::UsbUpdateConfirm { .. })
            ) && self
                .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                .is_some())
                || (self.paused_confirm == Some(ConfirmKind::RebootToStock)
                    && self
                        .effective_interlock_block(LifecycleOpKind::RebootToStock)
                        .is_some())
            {
                self.paused_confirm = None;
            }
        }

        // Step-3 pure-obsidian op screen takes priority over non-SSP confirm overlays (both active
        // and any lower-priority confirm stashed behind a Critical warning).
        if !matches!(next.op_state, LifecycleOpState::Idle) {
            if !matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.confirm = None;
            }
            if !matches!(self.paused_confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.paused_confirm = None;
            }
        }
        if matches!(next.op_state, LifecycleOpState::Idle) {
            self.sync_critical_warning_modal();
        }

        // Calm zero-driving-hijack passive USB Key auto-prompt (ONLY when freshly inserted after boot,
        // NOT during first-boot removable-USB notice, strictly parked, NOT in Reverse/CarPlay, on Home/Settings!).
        if usb_freshly_inserted
            && !self.usb_prompt_dismissed
            && !next.first_boot_usb_notice
            && !next.is_moving_or_unparked()
            && !self.hw_reverse_engaged
            && matches!(self.screen, Screen::Home | Screen::Settings)
            && self.awake
            && self.confirm.is_none()
            && matches!(next.op_state, LifecycleOpState::Idle)
            && let Some(usb) = next.usb_key
            && usb.inserted_after_boot
            && (usb.kind == UsbKeyKind::Reinstall
                || self
                    .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                    .is_none())
        {
            self.open_confirm(ConfirmKind::UsbKeyPrompt {
                kind: usb.kind,
                version: usb.version,
            });
            return;
        }

        self.maybe_present_usb_os_bundle_prompt();
        self.sync_frame_immediate();
    }

    pub(crate) fn is_lifecycle_op_blocking_input(&self) -> bool {
        !matches!(self.lifecycle.op_state, LifecycleOpState::Idle)
    }

    pub(crate) fn try_dismiss_lifecycle_failure(&mut self) -> bool {
        if matches!(self.lifecycle.op_state, LifecycleOpState::Failed { .. }) {
            self.lifecycle.op_state = LifecycleOpState::Idle;
            self.push_action(KodoAction::DismissLifecycleFailure);
            self.sync_critical_warning_modal();
            self.sync_frame_immediate();
            true
        } else {
            false
        }
    }

    pub(crate) fn set_confirm_focus_idx(&mut self, idx: u8) {
        let max_idx = self
            .confirm
            .map_or(1, ConfirmKind::action_count)
            .saturating_sub(1);
        let clamped = idx.min(max_idx);
        self.confirm_focus_idx = clamped;
        self.confirm_focus_right = clamped > 0;
    }

    pub(crate) fn step_confirm_focus(&mut self, delta: i32) {
        let max_idx = self
            .confirm
            .map_or(1, ConfirmKind::action_count)
            .saturating_sub(1) as i32;
        let next = (i32::from(self.confirm_focus_idx) + delta).clamp(0, max_idx) as u8;
        self.set_confirm_focus_idx(next);
    }

    /// Open the Reusable Zero-Box Focus Confirmation Overlay (0 ms preempted by hardware Reverse!).
    ///
    /// Precedence contract:
    /// - FMVSS 111 Reverse always preempts every modal at 0 ms.
    /// - [`ConfirmKind::CriticalWarning`] supersedes non-critical overlays non-destructively by
    ///   stashing any active lower-priority overlay in `paused_confirm` and restoring it once all
    ///   queued Critical warnings are acknowledged via `OK`/`Back`.
    /// - If a [`ConfirmKind::CriticalWarning`] is currently displayed, any incoming lower-priority
    ///   overlay (such as `SspPasskey` or `UsbOsBundlePrompt`) is parked cleanly in `paused_confirm`
    ///   rather than replacing the Critical safety alert.
    pub fn open_confirm(&mut self, kind: ConfirmKind) {
        if self.hw_reverse_engaged && !matches!(kind, ConfirmKind::SspPasskey { .. }) {
            return;
        }
        if !matches!(kind, ConfirmKind::CriticalWarning { .. })
            && matches!(self.confirm, Some(ConfirmKind::CriticalWarning { .. }))
        {
            self.replace_paused_confirm(Some(kind));
            return;
        }
        if matches!(kind, ConfirmKind::CriticalWarning { .. }) {
            if let Some(prev) = self.confirm
                && !matches!(prev, ConfirmKind::CriticalWarning { .. })
            {
                self.replace_paused_confirm(Some(prev));
            }
        } else if matches!(kind, ConfirmKind::SspPasskey { .. }) {
            // `supervisor.rs` / BlueZ holds a single active SSP address slot and already replaced
            // it before calling `open_confirm(SspPasskey)`; clear any stashed earlier SSP passkey
            // directly without emitting `RespondSspConfirm { accepted: false }`, which would
            // silently reject the brand-new passkey!
            self.paused_confirm = None;
        } else {
            // Opening any other non-critical confirm supersedes any stashed `paused_confirm`,
            // cleanly declining any superseded SSP handshake.
            self.replace_paused_confirm(None);
        }
        // Any blocking confirmation modal (Critical warning, USB OS bundle, SSP passkey, USB key)
        // immediately yields the Boot Veil so the modal renders cleanly over the underlying plane.
        self.cancel_boot_veil_immediate();
        let default_idx = kind.default_focus_idx();
        // Cancel any in-flight Home/Map finger drag cleanly so async modals never pin scroll springs.
        self.home_dragging = false;
        self.map_dragging = false;
        self.drag = None;
        self.confirm = Some(kind);
        self.confirm_visual = Some(kind);
        self.set_confirm_focus_idx(default_idx);
        self.springs
            .confirm_focus_y
            .snap(crate::layout::confirm_action_y(
                kind.action_count(),
                default_idx,
            ));
        self.springs
            .confirm_danger
            .snap(kind.beam_danger_target(default_idx));
        self.sync_frame_immediate();
    }

    /// Close any open confirmation overlay cleanly (emitting `RespondSspConfirm { accepted: false }` if SSP).
    pub fn cancel_confirm(&mut self) {
        if let Some(kind) = self.confirm.take() {
            match kind {
                ConfirmKind::SspPasskey { .. } => {
                    self.push_action(KodoAction::RespondSspConfirm { accepted: false });
                }
                ConfirmKind::UsbKeyPrompt { .. } => {
                    self.usb_prompt_dismissed = true;
                }
                ConfirmKind::UsbOsBundlePrompt { bundle } => {
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                }
                ConfirmKind::CriticalWarning { id } => {
                    self.acknowledge_critical_warning(id, false);
                    return;
                }
                _ => {}
            }
            self.sync_critical_warning_modal();
        }
        self.sync_frame_immediate();
    }

    pub(crate) fn confirm_focused_overlay(&mut self) {
        let Some(kind) = self.confirm.take() else {
            return;
        };
        let focus_idx = self.confirm_focus_idx;
        let accepted = focus_idx > 0;
        match kind {
            ConfirmKind::SspPasskey { .. } => {
                self.push_action(KodoAction::RespondSspConfirm { accepted });
            }
            ConfirmKind::RebootToStock => {
                if accepted {
                    if let Some(reason) =
                        self.effective_interlock_block(LifecycleOpKind::RebootToStock)
                    {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::RebootToStock),
                            3.0,
                        );
                    } else {
                        // Do NOT paint a transient ~200-500 ms "Restarting…" / "Returning…"
                        // notice right before `mzdd` blanks LVDS and reboots; keep the UI calm
                        // until hardware blank (errors/interlocks still show a 3 s notice).
                        self.push_action(KodoAction::RequestRebootToStock);
                    }
                }
            }
            ConfirmKind::ClearPairings => {
                if accepted {
                    self.connecting_hold = None;
                    self.push_action(KodoAction::RequestClearPairings);
                }
            }
            ConfirmKind::UsbKeyPrompt { kind: usb_kind, .. } => {
                self.usb_prompt_dismissed = true;
                if accepted {
                    match usb_kind {
                        UsbKeyKind::Update => {
                            if let Some(reason) =
                                self.effective_interlock_block(LifecycleOpKind::UsbUpdate)
                            {
                                self.set_status_notice_for(
                                    reason.notice_text(LifecycleOpKind::UsbUpdate),
                                    3.0,
                                );
                            } else {
                                self.lifecycle.op_state = LifecycleOpState::InProgress {
                                    op: LifecycleOpKind::UsbUpdate,
                                    progress_pct: None,
                                };
                                self.push_action(KodoAction::RequestUsbUpdate);
                            }
                        }
                        UsbKeyKind::Reinstall => {
                            if let Some(sys_idx) = self.category_index(SettingCategoryId::System) {
                                self.set_cat_idx = sys_idx;
                                self.set_row_idx = 0;
                                self.set_scroll_idx = 0;
                                self.set_zone = SettingsZone::Pane;
                                self.disarm_boot_auto_launch();
                                self.go_screen(Screen::Settings);
                                self.sync_settings_scroll(true);
                            }
                        }
                    }
                }
            }
            ConfirmKind::UsbUpdateConfirm { .. } => {
                if accepted {
                    if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::UsbUpdate)
                    {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::UsbUpdate),
                            3.0,
                        );
                    } else {
                        self.lifecycle.op_state = LifecycleOpState::InProgress {
                            op: LifecycleOpKind::UsbUpdate,
                            progress_pct: None,
                        };
                        self.push_action(KodoAction::RequestUsbUpdate);
                    }
                }
            }
            ConfirmKind::UsbOsBundlePrompt { bundle } => match focus_idx {
                0 => {
                    // Cancel: dismiss modal cleanly until USB stick is removed or swapped.
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                }
                1 => {
                    // Try: non-destructive RAM boot from USB (still requires parked & non-Reverse).
                    if let Some(reason) = self.effective_usb_bundle_interlock_block(false) {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::UsbUpdate),
                            3.0,
                        );
                    } else {
                        self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                        // Keep UI calm until `mzdd` blanks LVDS and hands off to `mzd-boot`
                        // (no transient ~200-500 ms "Starting from USB…" flash).
                        self.push_action(KodoAction::RequestUsbOsUpdate {
                            mode: UsbUpdateMode::Try,
                        });
                    }
                }
                _ if bundle.can_install => {
                    // Install: hand off directly to standalone `mzd-boot`'s confirmation screen
                    // (zero double-confirm inside Greenlight; `Cancel` in `mzd-boot` returns here).
                    if let Some(reason) = self.effective_usb_bundle_interlock_block(true) {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::UsbUpdate),
                            3.0,
                        );
                    } else {
                        self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                        // Keep UI calm until `mzdd` blanks LVDS and hands off to `mzd-boot`
                        // (no transient ~200-500 ms "Restarting to installer…" flash).
                        self.push_action(KodoAction::RequestUsbOsUpdate {
                            mode: UsbUpdateMode::Install,
                        });
                    }
                }
                _ => {
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                }
            },
            ConfirmKind::MaintenanceReset {
                action, service, ..
            } => {
                if accepted {
                    if let Some(badge) = self.maintenance_action_disabled_badge() {
                        let msg = match badge {
                            "Ignition Required" => "Switch Ignition to ON to reset",
                            _ => "Shift to Park to reset",
                        };
                        self.set_status_notice_for(msg, 3.0);
                    } else {
                        if action.action == MAINT_ACTION_RESET_AVG_FUEL {
                            self.vehicle_tel.trip_start_odo_pulse =
                                Some(self.vehicle_tel.eco.odo_pulse_total);
                            self.vehicle_tel.trip_start_fuel_pulse =
                                Some(self.vehicle_tel.eco.fuel_pulse_total);
                            self.vehicle_tel.regen_wh_accum = 0.0;
                            self.vehicle_tel.skyline.reset();
                        }
                        if let Some(svc) = service {
                            let odo = self.vehicle_tel.powertrain.odometer_km;
                            let day = self.vehicle_tel.utc_day;
                            self.vehicle_tel
                                .maint_schedules
                                .reset_baseline(svc, odo, day);
                            self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                                self.vehicle_tel.maint_schedules,
                            ));
                        }
                        self.push_action(KodoAction::MaintenanceAction(action));
                        self.set_status_notice_for("Reset sent to vehicle", 2.5);
                    }
                }
            }
            ConfirmKind::CriticalWarning { id } => {
                self.acknowledge_critical_warning(id, accepted);
                return;
            }
        }
        self.sync_critical_warning_modal();
        self.sync_frame_immediate();
    }

    // -----------------------------------------------------------------------
    // Read-Only Vehicle Warnings Aggregation, Navigation & Critical Modal
    // -----------------------------------------------------------------------

    /// Merge a normalized `EvtVehicleWarnings` (`0x0022`) snapshot (or reset when `valid_mask == 0`).
    pub(crate) fn apply_vehicle_warnings(&mut self, ev: VehicleWarningsEvent) {
        if ev.valid_mask == 0 {
            self.raw_vehicle_warnings = VehicleWarningsEvent::default();
        } else {
            self.raw_vehicle_warnings.merge_from(&ev);
        }
        self.recompute_warnings();
    }

    /// Merge a normalized `EvtSafetyAndAdas` (`0x001B`) snapshot (or reset when `valid_mask == 0`).
    pub(crate) fn apply_safety_adas(&mut self, ev: SafetyAdasEvent) {
        if ev.valid_mask == 0 {
            self.raw_safety_adas = SafetyAdasEvent::default();
        } else {
            self.raw_safety_adas.merge_from(&ev);
        }
        self.recompute_warnings();
    }

    /// Merge a normalized `EvtBodyLightingWipers` (`0x001A`) snapshot (or reset when `valid_mask == 0`).
    pub(crate) fn apply_body_lighting_wipers(&mut self, ev: BodyLightingWipersEvent) {
        if ev.valid_mask == 0 {
            self.raw_body_lighting = BodyLightingWipersEvent::default();
        } else {
            self.raw_body_lighting.merge_from(&ev);
        }
        self.recompute_warnings();
    }

    /// Clear all cached warning snapshots and reset ignition-cycle acknowledgments cleanly
    /// (called on HAL disconnect/reconnect or ACC-off/sleep).
    pub(crate) fn clear_vehicle_warnings(&mut self) {
        self.raw_vehicle_warnings = VehicleWarningsEvent::default();
        self.raw_safety_adas = SafetyAdasEvent::default();
        self.raw_body_lighting = BodyLightingWipersEvent::default();
        self.warnings_active_mask = 0;
        self.critical_acked_mask = 0;
        self.ignition_run_observed = false;
        self.critical_ack_reset_on_next_run = false;
        self.warnings_list_idx = 0;
        self.warnings_list_scroll_top = 0;
        self.warnings_detail_id = None;
        if matches!(self.nav_stack.top(), NavRoute::VehicleWarningDetail(_)) {
            let _ = self.nav_stack.pop();
        }
        if matches!(self.confirm, Some(ConfirmKind::CriticalWarning { .. })) {
            self.confirm = None;
            self.try_restore_paused_confirm();
        }
        self.sync_frame_immediate();
    }

    /// Recompute active warning bitmask, reconcile live List/Detail navigation without jumps or
    /// panics, reset CAN-cleared acknowledgment latches, and update any Critical modal takeover.
    fn recompute_warnings(&mut self) {
        let next_mask = compute_active_warning_mask(
            &self.raw_vehicle_warnings,
            &self.raw_safety_adas,
            &self.raw_body_lighting,
        );
        self.warnings_active_mask = next_mask;
        // Clearing a warning on CAN resets its acknowledgment latch so a future recurrence re-alerts,
        // while keeping continuously-asserted warnings suppressed after dismissal.
        self.critical_acked_mask &= next_mask;

        let snap = build_active_warnings_snapshot(
            next_mask,
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            self.warnings_detail_id,
        );
        let (_, _, vis_rows) = crate::layout::vehicle_warnings_list_metrics(snap.count());

        if let NavRoute::VehicleWarningDetail(cur_id) = self.nav_stack.top() {
            if let Some(pos) = snap.position(cur_id) {
                // Keep Detail pinned to the exact same `WarningId` even if sibling warnings arrived/cleared!
                let (idx, top) = clamp_warnings_list_window(
                    pos,
                    self.warnings_list_scroll_top,
                    snap.count(),
                    vis_rows,
                );
                self.warnings_list_idx = idx;
                self.warnings_list_scroll_top = top;
                self.warnings_detail_id = Some(cur_id);
            } else {
                // The currently viewed warning cleared on CAN: return cleanly to Warnings List.
                let _ = self.nav_stack.pop();
                self.warnings_detail_id = None;
                let (idx, top) = clamp_warnings_list_window(
                    self.warnings_list_idx,
                    self.warnings_list_scroll_top,
                    snap.count(),
                    vis_rows,
                );
                self.warnings_list_idx = idx;
                self.warnings_list_scroll_top = top;
            }
        } else {
            let (idx, top) = clamp_warnings_list_window(
                self.warnings_list_idx,
                self.warnings_list_scroll_top,
                snap.count(),
                vis_rows,
            );
            self.warnings_list_idx = idx;
            self.warnings_list_scroll_top = top;
            if let Some(cur_id) = self.warnings_detail_id
                && !snap.contains(cur_id)
            {
                self.warnings_detail_id = None;
            }
        }

        self.sync_critical_warning_modal();
        self.sync_frame_immediate();
    }

    /// Reconcile the Pass-3 Critical Warning Alert modal against active unacknowledged Critical
    /// warnings, Reverse preemption, sleep state, lifecycle ops, and paused lower-priority confirms.
    pub(crate) fn sync_critical_warning_modal(&mut self) {
        let can_show = !self.hw_reverse_engaged
            && self.screen != Screen::Reverse
            && self.awake
            && !self.is_lifecycle_op_blocking_input();

        if let Some(ConfirmKind::CriticalWarning { id }) = self.confirm {
            let still_unacked_active = (self.warnings_active_mask & id.bit()) != 0
                && (self.critical_acked_mask & id.bit()) == 0;
            if !can_show {
                // Suppressed by Reverse / sleep / lifecycle op without marking acknowledged.
                self.confirm = None;
                return;
            }
            if !still_unacked_active {
                if let Some(next_id) =
                    first_unacked_critical(self.warnings_active_mask, self.critical_acked_mask)
                {
                    self.open_confirm(ConfirmKind::CriticalWarning { id: next_id });
                } else {
                    self.confirm = None;
                    self.try_restore_paused_confirm();
                }
            }
            return;
        }

        if !can_show {
            return;
        }

        if let Some(next_id) =
            first_unacked_critical(self.warnings_active_mask, self.critical_acked_mask)
        {
            self.open_confirm(ConfirmKind::CriticalWarning { id: next_id });
        } else {
            self.try_restore_paused_confirm();
        }
    }

    /// Acknowledge a Critical warning dismissed from the Pass-3 modal (`OK`/`Back` vs `Details`).
    pub(crate) fn acknowledge_critical_warning(&mut self, id: WarningId, open_details: bool) {
        self.critical_acked_mask |= id.bit();
        if open_details {
            // Driver explicitly requested Details: mark all currently active Critical warnings
            // acknowledged so subsequent CAN heartbeats do not re-ambush the driver while reading
            // Warnings Detail (`1 / N` + `Prev / Next` exposes every active warning), while any
            // brand-new Critical rising edge or CAN-cleared-then-reasserted fault still alerts.
            self.critical_acked_mask |= active_critical_mask(self.warnings_active_mask);
            self.replace_paused_confirm(None);
            self.open_warning_detail_from_modal(id);
            self.sync_frame_immediate();
            return;
        }
        if let Some(next_id) =
            first_unacked_critical(self.warnings_active_mask, self.critical_acked_mask)
        {
            self.open_confirm(ConfirmKind::CriticalWarning { id: next_id });
        } else {
            self.confirm = None;
            self.try_restore_paused_confirm();
            self.sync_frame_immediate();
        }
    }

    pub(crate) fn replace_paused_confirm(&mut self, next: Option<ConfirmKind>) {
        let prev = self.paused_confirm.replace_with_opt(next);
        if let Some(ConfirmKind::SspPasskey { .. }) = prev {
            // Never leave an unresponded BlueZ SSP handshake dangling if superseded/dropped.
            if !matches!(next, Some(ConfirmKind::SspPasskey { .. })) {
                self.push_action(KodoAction::RespondSspConfirm { accepted: false });
            }
        }
    }

    fn try_restore_paused_confirm(&mut self) {
        if self.confirm.is_some()
            || self.hw_reverse_engaged
            || self.screen == Screen::Reverse
            || !self.awake
            || self.is_lifecycle_op_blocking_input()
        {
            return;
        }
        let Some(paused) = self.paused_confirm.take() else {
            return;
        };
        let still_valid = match paused {
            ConfirmKind::SspPasskey { .. } | ConfirmKind::ClearPairings => true,
            ConfirmKind::RebootToStock => self
                .effective_interlock_block(LifecycleOpKind::RebootToStock)
                .is_none(),
            ConfirmKind::UsbKeyPrompt { kind, .. } => {
                self.lifecycle.usb_key.is_some()
                    && !self.lifecycle.is_moving_or_unparked()
                    && (kind == UsbKeyKind::Reinstall
                        || self
                            .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                            .is_none())
            }
            ConfirmKind::UsbUpdateConfirm { .. } => {
                self.lifecycle.usb_key.is_some()
                    && self
                        .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                        .is_none()
            }
            ConfirmKind::UsbOsBundlePrompt { bundle } => {
                !self.lifecycle.live_usb_try
                    && self.usb_os_bundle == Some(bundle)
                    && self.effective_usb_bundle_interlock_block(false).is_none()
            }
            ConfirmKind::MaintenanceReset { .. } => {
                self.maintenance_action_disabled_badge().is_none()
            }
            ConfirmKind::CriticalWarning { .. } => false,
        };
        if still_valid {
            self.open_confirm(paused);
        }
    }

    /// Push `NavRoute::VehicleWarningsList` under `Vehicle(Maintenance)`.
    pub(crate) fn open_vehicle_warnings_list(&mut self) {
        self.vehicle_tab = VehicleTab::Maintenance;
        self.vehicle_zone = VehicleZone::Actions;
        self.vehicle_maint_focus_row = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
        self.vehicle_action_idx = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
        self.vehicle_maint_editing = false;
        self.vehicle_maint_adjusting = false;
        let snap = build_active_warnings_snapshot(
            self.warnings_active_mask,
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            None,
        );
        let (_, _, vis_rows) = crate::layout::vehicle_warnings_list_metrics(snap.count());
        let (idx, top) = clamp_warnings_list_window(
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            snap.count(),
            vis_rows,
        );
        self.warnings_list_idx = idx;
        self.warnings_list_scroll_top = top;
        self.warnings_detail_id = None;
        self.nav_stack.reset_two_under_home(
            NavRoute::Vehicle(VehicleTab::Maintenance),
            NavRoute::VehicleWarningsList,
        );
    }

    /// Push `NavRoute::VehicleWarningDetail(id)` under `VehicleWarningsList`.
    pub(crate) fn open_vehicle_warning_detail(&mut self, id: WarningId) {
        let snap = build_active_warnings_snapshot(
            self.warnings_active_mask,
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            Some(id),
        );
        let Some(pos) = snap.position(id) else {
            self.open_vehicle_warnings_list();
            return;
        };
        let (_, _, vis_rows) = crate::layout::vehicle_warnings_list_metrics(snap.count());
        let (idx, top) =
            clamp_warnings_list_window(pos, self.warnings_list_scroll_top, snap.count(), vis_rows);
        self.vehicle_tab = VehicleTab::Maintenance;
        self.vehicle_zone = VehicleZone::Actions;
        self.vehicle_maint_focus_row = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
        self.vehicle_action_idx = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
        self.vehicle_maint_editing = false;
        self.vehicle_maint_adjusting = false;
        self.warnings_list_idx = idx;
        self.warnings_list_scroll_top = top;
        self.warnings_detail_id = Some(id);
        self.nav_stack.reset_three_under_home(
            NavRoute::Vehicle(VehicleTab::Maintenance),
            NavRoute::VehicleWarningsList,
            NavRoute::VehicleWarningDetail(id),
        );
    }

    /// Navigate directly from a Critical Warning modal's `Details` button into
    /// `Vehicle -> Maintenance -> Warnings -> Detail(id)` (exiting CarPlay cleanly if active).
    pub(crate) fn open_warning_detail_from_modal(&mut self, id: WarningId) {
        self.disarm_boot_auto_launch();
        self.pending_carplay_foreground = false;
        self.vehicle_tab = VehicleTab::Maintenance;
        self.vehicle_zone = VehicleZone::Actions;
        self.vehicle_maint_focus_row = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
        self.vehicle_action_idx = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
        self.vehicle_maint_editing = false;
        self.vehicle_maint_adjusting = false;
        self.go_screen(Screen::Vehicle);
        self.open_vehicle_warning_detail(id);
    }

    /// Step Warnings List focus/scroll cursor by `delta` rows (`1..=39` supported cleanly).
    pub(crate) fn step_warnings_list(&mut self, delta: i32) {
        if delta == 0 {
            return;
        }
        let snap = build_active_warnings_snapshot(
            self.warnings_active_mask,
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            self.warnings_detail_id,
        );
        let len = snap.count();
        if len == 0 {
            return;
        }
        let (_, _, vis_rows) = crate::layout::vehicle_warnings_list_metrics(len);
        let next = ((self.warnings_list_idx as i32) + delta).clamp(0, (len - 1) as i32) as usize;
        let (idx, top) =
            clamp_warnings_list_window(next, self.warnings_list_scroll_top, len, vis_rows);
        self.warnings_list_idx = idx;
        self.warnings_list_scroll_top = top;
    }

    /// Scrub Prev / Next active warning right inside `NavRoute::VehicleWarningDetail` without backing out.
    pub(crate) fn step_warning_detail(&mut self, delta: i32) {
        if delta == 0 {
            return;
        }
        let snap = build_active_warnings_snapshot(
            self.warnings_active_mask,
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            self.warnings_detail_id,
        );
        let len = snap.count();
        if len <= 1 {
            return;
        }
        let cur_idx = self
            .warnings_detail_id
            .and_then(|id| snap.position(id))
            .unwrap_or(self.warnings_list_idx.min(len - 1));
        let next_idx = ((cur_idx as i32) + delta).rem_euclid(len as i32) as usize;
        let next_id = snap.as_slice()[next_idx];
        let (_, _, vis_rows) = crate::layout::vehicle_warnings_list_metrics(len);
        let (idx, top) =
            clamp_warnings_list_window(next_idx, self.warnings_list_scroll_top, len, vis_rows);
        self.warnings_list_idx = idx;
        self.warnings_list_scroll_top = top;
        self.warnings_detail_id = Some(next_id);
        self.nav_stack
            .replace_top(NavRoute::VehicleWarningDetail(next_id));
    }
}

trait OptionReplaceExt<T> {
    fn replace_with_opt(&mut self, next: Option<T>) -> Option<T>;
}

impl<T> OptionReplaceExt<T> for Option<T> {
    #[inline]
    fn replace_with_opt(&mut self, next: Option<T>) -> Option<T> {
        core::mem::replace(self, next)
    }
}
