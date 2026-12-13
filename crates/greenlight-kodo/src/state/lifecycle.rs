//! Zero-SD dual-boot lifecycle state, safety interlocks, and reusable Zero-Box Confirm Overlays (#28, #29, #54, #55).

use super::{
    ConfirmKind, InterlockBlockReason, KodoAction, KodoEngine, LifecycleOpKind, LifecycleOpState,
    Screen, SettingCategoryId, SettingRowId, SettingsZone, SystemLifecycleUiState,
    UninstallHoldSource, UsbKeyKind, UsbOsBundleUi, UsbUpdateMode,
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
                // (never blocks USB Update recovery!).
                InterlockBlockReason::BackupUnverified => {
                    op == LifecycleOpKind::Uninstall
                        || (op == LifecycleOpKind::RebootToStock
                            && self.lifecycle.direct_ibc_installed)
                }
                // LowBattery blocks flash-writing ops (Uninstall / USB Update); one-shot reboot allowed.
                InterlockBlockReason::LowBattery => op != LifecycleOpKind::RebootToStock,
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
                if matches!(
                    self.confirm,
                    Some(
                        ConfirmKind::UsbOsBundlePrompt { .. }
                            | ConfirmKind::UsbOsBundleInstallConfirm { .. }
                    )
                ) {
                    self.confirm = None;
                }
            }
            Some(bundle) => {
                let swapped_bundle = prev.is_some_and(|p| p.fingerprint != bundle.fingerprint);
                if swapped_bundle {
                    self.usb_os_bundle_dismissed_fp = None;
                    if matches!(
                        self.confirm,
                        Some(
                            ConfirmKind::UsbOsBundlePrompt { .. }
                                | ConfirmKind::UsbOsBundleInstallConfirm { .. }
                        )
                    ) {
                        self.confirm = None;
                    }
                } else if matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. }))
                    && prev != Some(bundle)
                {
                    // Refresh live metadata (e.g. `can_install` flipped) safely with `Cancel` default.
                    self.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle });
                    return;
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
        if speed_kph_x10 > 0 {
            if matches!(
                self.confirm,
                Some(
                    ConfirmKind::UsbOsBundlePrompt { .. }
                        | ConfirmKind::UsbOsBundleInstallConfirm { .. }
                        | ConfirmKind::UsbKeyPrompt { .. }
                        | ConfirmKind::UsbUpdateConfirm { .. }
                )
            ) {
                self.confirm = None;
            }
        } else {
            self.maybe_present_usb_os_bundle_prompt();
        }
        self.sync_frame_immediate();
    }

    /// Open the native Kodo USB OS bundle modal when a verified bundle is plugged in, not yet
    /// dismissed, vehicle is safely stationary/parked, not in Reverse, awake, and no higher-priority
    /// confirm or lifecycle operation is active.
    pub(crate) fn maybe_present_usb_os_bundle_prompt(&mut self) {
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

    /// Returns the right-aligned disabled badge (`"Park Required"`, `"Low Battery"`, `"Backup Missing"`,
    /// `"Ignition Required"`, `"Busy"`) for safety-gated `Settings -> System` action rows when blocked (#55).
    pub fn setting_row_disabled_badge(&self, id: SettingRowId) -> Option<&'static str> {
        match id {
            SettingRowId::SystemRebootStock => self
                .effective_interlock_block(LifecycleOpKind::RebootToStock)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::SystemUninstall => self
                .effective_interlock_block(LifecycleOpKind::Uninstall)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::SystemUsbKey => self
                .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                .map(InterlockBlockReason::row_badge),
            _ => None,
        }
    }

    /// Dismiss the sticky first-boot removable-USB notice explicitly (also auto-clears at 0 ms on USB unplug, #55).
    pub fn dismiss_first_boot_notice(&mut self) {
        if self.lifecycle.first_boot_usb_notice {
            self.lifecycle.first_boot_usb_notice = false;
            self.push_action(KodoAction::DismissFirstBootNotice);
            self.sync_frame_immediate();
        }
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

        // Keep Settings -> System -> Storage row synced honestly with live storage mode.
        let storage_changed = self.system_storage_text.as_str() != next.storage_mode.label();
        self.system_storage_text
            .set_trunc(next.storage_mode.label());
        if prev.direct_ibc_installed != next.direct_ibc_installed
            || prev.usb_key != next.usb_key
            || prev.storage_mode != next.storage_mode
            || storage_changed
        {
            self.rebuild_system_settings_rows_preserving_focus();
        }

        // Auto-dismiss passive USB Key prompt / USB Update confirm at 0 ms on unplug or motion!
        if !usb_now_present
            && matches!(
                self.confirm,
                Some(ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbUpdateConfirm { .. })
            )
        {
            self.confirm = None;
        }

        // If vehicle starts moving or an interlock trips mid-confirm or mid-hold -> 0 ms abort!
        if next.is_moving_or_unparked() || next.interlock_block.is_some() {
            if matches!(self.confirm, Some(ConfirmKind::UsbOsBundlePrompt { .. }))
                && self.effective_usb_bundle_interlock_block(false).is_some()
            {
                self.confirm = None;
            } else if matches!(
                self.confirm,
                Some(ConfirmKind::UsbOsBundleInstallConfirm { .. })
            ) && let Some(reason) = self.effective_usb_bundle_interlock_block(true)
            {
                self.confirm = None;
                if self.screen != Screen::Reverse && !next.is_moving_or_unparked() {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::UsbUpdate), 3.0);
                }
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
            if matches!(
                self.confirm,
                Some(ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold)
            ) && let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall)
            {
                self.abort_uninstall_hold(true);
                self.confirm = None;
                if self.screen != Screen::Reverse {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::Uninstall), 3.0);
                }
            } else if matches!(self.confirm, Some(ConfirmKind::UsbUpdateConfirm { .. }))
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
        }

        // Hide uninstall confirm if boot mode flips to SD-only.
        if !next.direct_ibc_installed
            && matches!(
                self.confirm,
                Some(ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold)
            )
        {
            self.abort_uninstall_hold(true);
            self.confirm = None;
        }

        // Step-3 pure-obsidian op screen takes priority over non-SSP confirm overlays.
        if !matches!(next.op_state, LifecycleOpState::Idle) {
            self.abort_uninstall_hold(true);
            if !matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.confirm = None;
            }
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

    pub(crate) fn abort_uninstall_hold(&mut self, snap_zero: bool) {
        self.uninstall_hold_source = None;
        if snap_zero {
            self.uninstall_hold_elapsed_s = 0.0;
        }
    }

    pub(crate) fn is_lifecycle_op_blocking_input(&self) -> bool {
        !matches!(self.lifecycle.op_state, LifecycleOpState::Idle)
    }

    pub(crate) fn try_dismiss_lifecycle_failure(&mut self) -> bool {
        if matches!(self.lifecycle.op_state, LifecycleOpState::Failed { .. }) {
            self.lifecycle.op_state = LifecycleOpState::Idle;
            self.push_action(KodoAction::DismissLifecycleFailure);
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
    pub fn open_confirm(&mut self, kind: ConfirmKind) {
        if self.hw_reverse_engaged && !matches!(kind, ConfirmKind::SspPasskey { .. }) {
            return;
        }
        self.abort_uninstall_hold(true);
        let default_idx = kind.default_focus_idx();
        self.confirm = Some(kind);
        self.set_confirm_focus_idx(default_idx);
        self.springs
            .confirm_focus_x
            .snap(crate::layout::confirm_action_x(
                kind.action_count(),
                default_idx,
            ));
        self.sync_frame_immediate();
    }

    /// Close any open confirmation overlay cleanly (emitting `RespondSspConfirm { accepted: false }` if SSP).
    pub fn cancel_confirm(&mut self) {
        self.abort_uninstall_hold(true);
        if let Some(kind) = self.confirm.take() {
            match kind {
                ConfirmKind::SspPasskey { .. } => {
                    self.push_action(KodoAction::RespondSspConfirm { accepted: false });
                }
                ConfirmKind::UsbKeyPrompt { .. } => {
                    self.usb_prompt_dismissed = true;
                }
                ConfirmKind::UsbOsBundlePrompt { bundle }
                | ConfirmKind::UsbOsBundleInstallConfirm { bundle } => {
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                }
                _ => {}
            }
        }
        self.sync_frame_immediate();
    }

    pub(crate) fn start_uninstall_hold(&mut self, source: UninstallHoldSource) {
        if self.confirm != Some(ConfirmKind::UninstallHold) || self.screen == Screen::Reverse {
            return;
        }
        if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall) {
            self.abort_uninstall_hold(true);
            self.confirm = None;
            self.set_status_notice_for(reason.notice_text(LifecycleOpKind::Uninstall), 3.0);
            return;
        }
        self.set_confirm_focus_idx(1);
        self.uninstall_hold_source = Some(source);
        self.sync_frame_immediate();
    }

    pub(crate) fn confirm_focused_overlay(&mut self) {
        let Some(kind) = self.confirm else {
            return;
        };
        // Step 2 Hold-to-Uninstall NEVER fires on a single push/tap; right focus begins Commander hold!
        if kind == ConfirmKind::UninstallHold {
            if self.confirm_focus_idx == 0 {
                self.cancel_confirm();
            } else {
                self.start_uninstall_hold(UninstallHoldSource::Commander);
            }
            return;
        }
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
                        // Track 3 drives Step-3 `InProgress { RebootToStock }` authoritatively when
                        // executing `kexec-stock`, keeping bench/sim (no CMUBOOT) non-wedged.
                        self.push_action(KodoAction::RequestRebootToStock);
                    }
                }
            }
            ConfirmKind::ClearPairings => {
                if accepted {
                    self.push_action(KodoAction::RequestClearPairings);
                }
            }
            ConfirmKind::UninstallStep1 => {
                if accepted {
                    if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall)
                    {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::Uninstall),
                            3.0,
                        );
                    } else {
                        self.open_confirm(ConfirmKind::UninstallHold);
                        return;
                    }
                }
            }
            ConfirmKind::UninstallHold => {}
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
                        self.set_status_notice_for("Starting USB OS…", 3.0);
                        self.push_action(KodoAction::RequestUsbOsUpdate {
                            mode: UsbUpdateMode::Try,
                        });
                    }
                }
                _ if bundle.can_install => {
                    // Install: transition to standard Cancel-default 2-step confirmation!
                    if let Some(reason) = self.effective_usb_bundle_interlock_block(true) {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::UsbUpdate),
                            3.0,
                        );
                    } else {
                        self.open_confirm(ConfirmKind::UsbOsBundleInstallConfirm { bundle });
                        return;
                    }
                }
                _ => {
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                }
            },
            ConfirmKind::UsbOsBundleInstallConfirm { bundle } => {
                if focus_idx == 0 {
                    // Cancel on Step 2 returns cleanly to Step 1 with Cancel focused.
                    self.open_confirm(ConfirmKind::UsbOsBundlePrompt { bundle });
                    return;
                }
                if !bundle.can_install {
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                } else if let Some(reason) = self.effective_usb_bundle_interlock_block(true) {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::UsbUpdate), 3.0);
                } else {
                    self.usb_os_bundle_dismissed_fp = Some(bundle.fingerprint);
                    self.set_status_notice_for("Installing USB OS…", 3.0);
                    self.push_action(KodoAction::RequestUsbOsUpdate {
                        mode: UsbUpdateMode::Install,
                    });
                }
            }
        }
        self.sync_frame_immediate();
    }
}
