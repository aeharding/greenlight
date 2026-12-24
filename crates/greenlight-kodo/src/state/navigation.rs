//! Screen transitions, FMVSS 111 Reverse preemption, wake/sleep exhale, telemetry, and FM/USB hydration.

use super::nav::NavRoute;
use super::{
    AudioSource, BOOT_VEIL_TIMEOUT_SECS, BootVeilPhase, CARPLAY_EXIT_SECS, CARPLAY_UNBLUR_SECS,
    CarPlayReturnTarget, ConfirmKind, FM_PRESETS, FmMode, HOME_STOP_CARPLAY, HOME_STOP_MAPS,
    HOME_STOP_VEHICLE, KodoAction, KodoEngine, LiveRdsOverlay, REVERSE_ENTRY_TRANSITION_SECS,
    ReverseExitPhase, RowText, Screen, SettingKind, SettingRowId, SettingsZone, StackStr,
    StandbyMode, UsbDriveState, UsbTrack, VehicleTab, VehicleZone, WAKE_REVEAL_D, WAKE_REVEAL_K,
    WAKE_REVEAL_SECS, WAKE_SLEEP_D, WAKE_SLEEP_K, freq_to_x, preset_center_x,
};

impl KodoEngine {
    /// Update live hardware & persistence telemetry rows in `CarPlay` and `System` (#29).
    pub fn set_system_telemetry(
        &mut self,
        storage: &str,
        os_version: &str,
        vip_link: &str,
        carplay_status: &str,
    ) {
        self.carplay_status_text.set_trunc(carplay_status);
        self.system_storage_text.set_trunc(storage);
        self.system_os_text.set_trunc(os_version);
        self.system_vip_text.set_trunc(vip_link);
        if let Some(r) = self.find_setting_row_mut(SettingRowId::CarPlayStatus) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(carplay_status),
            };
        }
        if let Some(r) = self.find_setting_row_mut(SettingRowId::SystemStorage) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(storage),
            };
        }
        if let Some(r) = self.find_setting_row_mut(SettingRowId::SystemOsVersion) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(os_version),
            };
        }
        if let Some(r) = self.find_setting_row_mut(SettingRowId::SystemVipLink) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(vip_link),
            };
        }
        self.sync_frame_immediate();
    }

    /// Update the real USB drive state and scanned track list (#29).
    pub fn set_usb_tracks(&mut self, drive_state: UsbDriveState, tracks: &[UsbTrack]) {
        self.usb_drive_state = drive_state;
        self.usb_tracks.clear();
        self.usb_tracks.extend_from_slice(tracks);
        if self.usb_tracks.is_empty() {
            self.usb_idx = 0;
            self.usb_playing = false;
        } else if self.usb_idx >= self.usb_tracks.len() {
            self.usb_idx = 0;
        }
        self.sync_frame_immediate();
    }

    /// Display a brief, calm, zero-box status notice (e.g. if `CMUBOOT` is unavailable in bench/sim).
    pub fn set_status_notice(&mut self, msg: Option<&str>) {
        match msg {
            Some(s) if !s.is_empty() => {
                self.status_notice.set_trunc(s);
                self.status_notice_timer = 3.5;
            }
            _ => {
                self.status_notice.clear();
                self.status_notice_timer = 0.0;
            }
        }
        self.sync_frame_immediate();
    }

    /// Display a calm bottom status notice for an explicit duration in seconds (#55: 3.0 s Park guard).
    pub fn set_status_notice_for(&mut self, msg: &str, secs: f32) {
        if msg.is_empty() || secs <= 0.0 {
            self.status_notice.clear();
            self.status_notice_timer = 0.0;
        } else {
            self.status_notice.set_trunc(msg);
            self.status_notice_timer = secs;
        }
        self.sync_frame_immediate();
    }

    /// Cold-boot directly into Door-Open Stealth Pre-Wake (`awake = false`, `wake` snapped to
    /// exact `0.0`) so Frame 0 stays pure `#000000` with 0 shaders / 0 draw calls (never emitting
    /// a bright Frame 0 or a 220 ms `1.0 -> 0.0` exhale) and immediately enters `settled_stealth_dark`
    /// warmup while LVDS is asleep.
    pub fn enter_cold_stealth_sleep(&mut self) {
        self.awake = false;
        self.cold_boot_reveal_armed = false;
        self.cold_boot_reveal_step_clamps = 0;
        self.wake_reveal_elapsed_s = 0.0;
        self.dive_dragging = false;
        self.pending_carplay_foreground = false;
        self.pending_sleep_after_reverse = false;
        // Already cold-booted dark (LVDS is in stealth sleep mode 6); never emit a spurious
        // `RequestDeepSleep` (`SetScreenOff { off: true }`) before ACC-ON wakes the display.
        self.deep_sleep_requested = true;
        self.acc_off_exhale_elapsed_s = 0.0;
        self.acc_off_exhale_start_wake = 0.0;
        self.springs.wake.k = WAKE_SLEEP_K;
        self.springs.wake.d = WAKE_SLEEP_D;
        self.springs.wake.snap(0.0);
        self.sync_frame_immediate();
    }

    pub(crate) fn set_awake(&mut self, awake: bool) {
        if !awake && self.hw_reverse_engaged {
            // FMVSS 111 safety rule: NEVER sleep or emit RequestDeepSleep while hardware Reverse is engaged!
            self.pending_sleep_after_reverse = true;
            self.awake = true;
            self.springs.wake.target = 1.0;
            return;
        }
        self.cold_boot_reveal_armed = false;
        self.cold_boot_reveal_step_clamps = 0;
        let was_awake = self.awake;
        self.awake = awake;
        if !awake {
            self.springs.wake.k = WAKE_SLEEP_K;
            self.springs.wake.d = WAKE_SLEEP_D;
            if was_awake || self.acc_off_exhale_start_wake <= 0.0 {
                self.acc_off_exhale_elapsed_s = 0.0;
                self.acc_off_exhale_start_wake = self.springs.wake.v.clamp(0.0, 1.0);
            }
        } else {
            self.springs.wake.k = WAKE_REVEAL_K;
            self.springs.wake.d = WAKE_REVEAL_D;
            self.acc_off_exhale_elapsed_s = 0.0;
            self.acc_off_exhale_start_wake = 0.0;
            if !was_awake {
                self.wake_reveal_elapsed_s = self.springs.wake.v.clamp(0.0, 1.0) * WAKE_REVEAL_SECS;
                if self.springs.wake.v < 0.05 {
                    self.cold_boot_reveal_step_clamps = 48;
                }
            }
        }
        self.springs.wake.target = if awake { 1.0 } else { 0.0 };
        if awake {
            self.pending_sleep_after_reverse = false;
            self.deep_sleep_requested = false;
            self.sync_critical_warning_modal();
            self.maybe_present_usb_os_bundle_prompt();
            if !was_awake {
                let blocked_by_reverse = self.hw_reverse_engaged || self.screen == Screen::Reverse;
                let blocked_by_modal = self.confirm.is_some()
                    || self.is_lifecycle_op_blocking_input()
                    || self.pairing_active;
                if blocked_by_reverse || blocked_by_modal {
                    self.boot_veil_armed_for_wake = false;
                } else if self.carplay_live
                    && self.boot_auto_launch_armed
                    && self.screen == Screen::Home
                    && self.home_idx == HOME_STOP_CARPLAY
                    && !self.device_horizon_open
                {
                    // Wave 23B + Wave 25: Door-Open Stealth Pre-Wake already connected CarPlay in
                    // the dark before ACC ON! NEVER replay Boot Veil here (eliminates the startup
                    // "CarPlay blink -> Mazda animation -> CarPlay" glitch!). Always wake straight
                    // into `Screen::CarPlay` from pure `#000000` obsidian (`0` Home frames):
                    // - If IDR is already hot in `mzd-vpu`, lifts immediately over `320 ms`
                    //   phase-locked with PWM `0 -> 100% / 320 ms`.
                    // - If first IDR is still arriving, holds pure `#000000` + `0%` PWM cleanly
                    //   until `CarPlayVideoReady(true)` binds (with 4.0 s fallback to Home).
                    self.boot_auto_launch_armed = false;
                    self.boot_veil_armed_for_wake = false;
                    self.boot_veil_consumed = true;
                    self.pending_carplay_foreground = false;
                    self.stop_pairing_if_active();
                    self.close_device_horizon(false);
                    self.cold_boot_reveal_step_clamps = 0;
                    self.wake_reveal_elapsed_s = WAKE_REVEAL_SECS;
                    self.springs.wake.snap(1.0);
                    self.go_screen_from_dark_into_carplay();
                } else if self.boot_veil_armed_for_wake {
                    self.boot_veil_armed_for_wake = false;
                    let _ = self.try_arm_boot_veil();
                }
                // Strict one-shot invariant: once the display has woken/revealed once, Boot Veil
                // may never activate or replay on any subsequent ACC crank dip or wake bounce.
                self.boot_veil_consumed = true;
            }
        } else {
            // Only cancel/consume Boot Veil on a real `Awake -> Dark` transition (preserving
            // `boot_veil_armed_for_wake` across redundant `false -> false` Pre-Wake power ticks
            // while still enforcing strict one-shot crank-dip immunity after real wake!).
            if was_awake {
                self.cancel_boot_veil_immediate();
            }
            if matches!(
                self.confirm,
                Some(ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbOsBundlePrompt { .. })
            ) {
                self.confirm = None;
            }
            if matches!(
                self.paused_confirm,
                Some(ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbOsBundlePrompt { .. })
            ) {
                self.paused_confirm = None;
            }
            // ACC-off / sleep clears active vehicle warnings and resets the ignition-cycle
            // critical-warning acknowledgment set cleanly.
            self.clear_vehicle_warnings();
            self.pending_carplay_foreground = false;
            self.drag = None;
            self.home_dragging = false;
            self.dive_dragging = false;
            self.set_scroll_inertia_vy = 0.0;
            self.clear_map_drag_inertia();
        }
    }

    pub(crate) fn go_screen(&mut self, scr: Screen) {
        self.go_screen_inner(scr, true, false);
    }

    pub(crate) fn go_screen_silent(&mut self, scr: Screen) {
        self.go_screen_inner(scr, false, false);
    }

    /// Enter `Screen::CarPlay` straight from pure `#000000` Door-Open Stealth Pre-Wake dark
    /// (`0` Home frames, `0` wake spark, `0` Top Bar / outgoing Home dissolve) using the same
    /// `320 ms easeOutCubic` (`1.12x -> 1.00x`, `fade_from_dark = 1.0`) obsidian lift as
    /// Boot Veil -> CarPlay, phase-locked with hardware PWM `0 -> 100% / 320 ms`.
    fn go_screen_from_dark_into_carplay(&mut self) {
        self.go_screen_inner(Screen::CarPlay, false, false);
        self.cp_enter_from_boot_veil = true;
        self.cp_enter_start_bg_vis = 0.0;
        self.springs.home_w.snap(0.0);
        self.springs.set_w.snap(0.0);
        self.springs.fm_w.snap(0.0);
        self.springs.maps_w.snap(0.0);
        self.springs.vehicle_w.snap(0.0);
        self.springs.standby_w.snap(0.0);
        self.cp_unblur_elapsed_s = 0.0;
        self.springs.cp_w.snap(0.0);
        self.frame.screen_w = [0.0, 0.0, 0.0];
        self.frame.maps_w = 0.0;
        self.frame.vehicle_w = 0.0;
        self.frame.standby_w = 0.0;
        self.frame.cp_w = 0.0;
        self.sync_frame_immediate();
    }

    /// Stateful OS-switcher return from CarPlay (Long-Press Home / Favorites toggle):
    /// restores the exact saved `carplay_return_target` (screen + `home_idx` + Settings subpage/row)
    /// without clobbering `home_idx` back to Stop 0.
    pub(crate) fn return_from_carplay_stateful(&mut self) {
        if !self.awake {
            self.set_awake(true);
        }
        if self.screen == Screen::Reverse {
            if !self.hw_reverse_engaged {
                let target = self.prev_screen;
                self.exit_reverse_to(target);
            }
            return;
        }
        if self.is_lifecycle_op_blocking_input() {
            return;
        }
        if self.confirm.is_some() {
            self.cancel_confirm();
            return;
        }
        self.disarm_boot_auto_launch();
        let saved = self.carplay_return_target;
        let dest = match saved.screen {
            Screen::CarPlay | Screen::CarPlayStandby | Screen::Reverse => Screen::Home,
            other => other,
        };
        let clamped_home_idx = saved
            .home_idx
            .min(super::HOME_ITEMS.len().saturating_sub(1));
        self.home_idx = clamped_home_idx;
        if dest != Screen::Home {
            // Preserve Home carousel position silently without animating the Home strip on subpage restore.
            self.springs.home_scroll.snap(clamped_home_idx as f32);
            self.springs.dot_lead.snap(clamped_home_idx as f32);
            self.springs.dot_trail.snap(clamped_home_idx as f32);
        }
        // Programmatic `KodoInput::ToggleReturnFromCarPlay` is driven directly by `GuestSubsystems`
        // (which already calls `sync_local_screen_owner`), so keep `emit_focus_actions = false`
        // (matching `KodoInput::GoScreen`) to prevent a duplicate `KodoAction::ReturnFromCarPlay`
        // echo into `cprxd` (`P0-4` non-echo contract).
        self.go_screen_inner(dest, false, true);
    }

    fn go_screen_inner(&mut self, scr: Screen, emit_focus_actions: bool, preserve_home_idx: bool) {
        if !self.awake {
            self.set_awake(true);
        }
        if emit_focus_actions
            && scr == Screen::CarPlay
            && self.screen != Screen::CarPlay
            && self.carplay_post_idr_gate
        {
            // Lazy `Take Screen` post-IDR reveal gate is active: hold the outgoing native screen
            // crisp at 1.0 alpha while `greenlight-daemon` reclaims `Take(Controller)` + requests
            // a fresh IDR, instead of immediately flashing the stale pre-take buffer.
            self.disarm_boot_auto_launch();
            if self.confirm.is_some()
                && !matches!(self.confirm, Some(ConfirmKind::CriticalWarning { .. }))
            {
                self.confirm = None;
            }
            if self.screen != Screen::Reverse {
                self.replace_paused_confirm(None);
            }
            self.pending_carplay_foreground = true;
            self.push_action(KodoAction::FocusCarPlay {
                deep_link_maps: false,
            });
            self.sync_frame_immediate();
            return;
        }
        let prev_screen = self.screen;
        let was_carplay = prev_screen == Screen::CarPlay;
        let was_standby = prev_screen == Screen::CarPlayStandby;
        let was_maps = prev_screen == Screen::Maps;
        self.pending_carplay_foreground = false;
        if scr != prev_screen {
            self.set_scroll_inertia_vy = 0.0;
            self.collapse_expanded_phone(true);
            if prev_screen == Screen::Settings
                && scr != Screen::Reverse
                && let Some(group) = self.active_settings_group()
            {
                if self.set_zone == SettingsZone::Adjust {
                    self.set_zone = SettingsZone::Pane;
                }
                if let Some(v_idx) = self.category_index(super::SettingCategoryId::Vehicle) {
                    self.set_cat_idx = v_idx;
                    self.set_row_idx = self.settings[v_idx]
                        .rows
                        .iter()
                        .position(|r| r.id == SettingRowId::VehicleGroup(group))
                        .unwrap_or(0);
                } else {
                    self.set_row_idx = 0;
                }
                self.set_scroll_idx = 0;
            }
            if scr != Screen::Home && scr != Screen::Reverse {
                self.stop_pairing_if_active();
                self.close_device_horizon(true);
            }
            if matches!(scr, Screen::Fm | Screen::Maps | Screen::Vehicle) {
                self.explicit_launch_pending = false;
            }
            if scr == Screen::Vehicle {
                self.vehicle_maint_editing = false;
                self.vehicle_maint_adjusting = false;
                self.warnings_detail_id = None;
                self.ensure_valid_vehicle_tab(true);
            }
        }
        if scr == Screen::CarPlay && !was_carplay {
            self.boot_veil_consumed = true;
            self.boot_veil_armed_for_wake = false;
            let prev_cp_w = self.springs.cp_w.v.clamp(0.0, 1.0);
            self.cp_exit_to = None;
            self.cp_exit_elapsed_s = 0.0;
            if prev_screen != Screen::Reverse {
                let from_boot_veil = self.boot_veil_phase == BootVeilPhase::Active;
                if from_boot_veil {
                    self.boot_veil_armed_for_wake = false;
                    self.boot_veil_phase = BootVeilPhase::ExitingToCarPlay;
                    self.boot_veil_exit_elapsed_s = 0.0;
                    self.boot_auto_launch_armed = false;
                }
                self.cp_enter_from_boot_veil = from_boot_veil;
                let return_screen = if prev_screen == Screen::CarPlayStandby {
                    Screen::Home
                } else {
                    prev_screen
                };
                self.carplay_return_target = CarPlayReturnTarget {
                    screen: return_screen,
                    home_idx: self.home_idx,
                };
                self.cp_enter_from = Some(prev_screen);
                let raw_bg_vis = if from_boot_veil {
                    0.0
                } else {
                    self.springs.cp_bg_vis.v.clamp(0.0, 1.0)
                };
                self.cp_enter_start_bg_vis = if raw_bg_vis < 0.005 {
                    0.0
                } else if raw_bg_vis > 0.995 {
                    1.0
                } else {
                    raw_bg_vis
                };
                self.cp_enter_wait_s = 0.0;
                // Mid-flight reversal continuity: if re-entering CarPlay mid-exit while video is
                // already ready, invert `easeOutCubic` from current `cp_w` for zero visual jump!
                if !from_boot_veil
                    && self.carplay_video_ready
                    && prev_cp_w > 0.01
                    && prev_cp_w < 0.99
                {
                    let inv_u = (1.0 - (1.0 - prev_cp_w).cbrt()).clamp(0.0, 1.0);
                    self.cp_unblur_elapsed_s = inv_u * CARPLAY_UNBLUR_SECS;
                    self.springs.cp_w.snap(prev_cp_w);
                } else {
                    self.cp_unblur_elapsed_s = 0.0;
                    self.springs.cp_w.snap(0.0);
                }
            } else {
                self.cp_enter_from = None;
                self.cp_enter_from_boot_veil = false;
                self.cp_enter_start_bg_vis = 0.0;
                self.cp_enter_wait_s = 0.0;
                self.cp_unblur_elapsed_s = 0.0;
            }
            if self.confirm.is_some()
                && !matches!(self.confirm, Some(ConfirmKind::CriticalWarning { .. }))
            {
                self.confirm = None;
            }
            if prev_screen != Screen::Reverse {
                self.replace_paused_confirm(None);
            }
        } else if was_carplay && scr != Screen::CarPlay && scr != Screen::Reverse {
            // Symmetric `320 ms easeOutCubic` CarPlay -> Greenlight exit:
            // snap destination native plane to `1.0` (zero 150 ms spring dead delay!) and glide
            // `cp_w: 1.0 -> 0.0` (with continuous mid-flight reversal if interrupted mid-entry).
            let prev_cp_w = self.springs.cp_w.v.clamp(0.0, 1.0);
            self.cp_enter_from = None;
            self.cp_enter_from_boot_veil = false;
            self.cancel_boot_veil_immediate();
            self.cp_enter_start_bg_vis = 0.0;
            self.cp_enter_wait_s = 0.0;
            self.cp_unblur_elapsed_s = 0.0;
            self.springs
                .home_w
                .snap(if scr == Screen::Home { 1.0 } else { 0.0 });
            self.springs
                .set_w
                .snap(if scr == Screen::Settings { 1.0 } else { 0.0 });
            self.springs
                .fm_w
                .snap(if scr == Screen::Fm { 1.0 } else { 0.0 });
            self.springs
                .maps_w
                .snap(if scr == Screen::Maps { 1.0 } else { 0.0 });
            self.springs
                .vehicle_w
                .snap(if scr == Screen::Vehicle { 1.0 } else { 0.0 });
            self.springs
                .standby_w
                .snap(if scr == Screen::CarPlayStandby {
                    1.0
                } else {
                    0.0
                });
            if scr == Screen::Home && self.carplay_live && self.home_idx == 0 {
                self.springs.cp_bg_vis.snap(1.0);
            }
            if prev_cp_w > 0.01 {
                self.cp_exit_to = Some(scr);
                if prev_cp_w < 0.99 {
                    let exit_p = (1.0 - prev_cp_w).clamp(0.0, 1.0);
                    let inv_u = (1.0 - (1.0 - exit_p).cbrt()).clamp(0.0, 1.0);
                    self.cp_exit_elapsed_s = inv_u * CARPLAY_EXIT_SECS;
                } else {
                    self.cp_exit_elapsed_s = 0.0;
                }
            } else {
                self.cp_exit_to = None;
                self.cp_exit_elapsed_s = 0.0;
                self.springs.cp_w.snap(0.0);
            }
        } else if scr != Screen::CarPlay {
            self.cp_enter_from = None;
            self.cp_enter_from_boot_veil = false;
            self.cp_enter_start_bg_vis = 0.0;
            self.cp_enter_wait_s = 0.0;
            if scr != prev_screen {
                self.cp_exit_to = None;
                self.cp_exit_elapsed_s = 0.0;
                if scr != Screen::Home && scr != Screen::Reverse {
                    self.dismiss_boot_veil_to_home(false);
                }
            }
        }
        if was_standby && scr != Screen::CarPlayStandby && scr != Screen::Reverse {
            self.stop_pairing_if_active();
        }
        if was_maps && scr != Screen::Maps {
            self.clear_map_drag_inertia();
        }
        // Short-press / non-stateful return from CarPlay or Standby lands on Home Stop 0;
        // stateful Long-Press Home (`preserve_home_idx == true`) keeps the exact saved stop!
        if !preserve_home_idx && (was_carplay || was_standby) && scr == Screen::Home {
            self.home_idx = HOME_STOP_CARPLAY;
        }
        if !preserve_home_idx && scr == Screen::Maps {
            self.home_idx = HOME_STOP_MAPS;
        }
        if !preserve_home_idx && scr == Screen::Vehicle {
            self.home_idx = HOME_STOP_VEHICLE;
        }
        self.screen = scr;
        self.sync_nav_stack_for_screen(scr);

        // When exiting CarPlay directly onto a native screen (e.g. Long-Press Home -> Settings),
        // snap all atmospheric mist/camera/focus/color springs to the destination's settled values
        // so `MIST_FRAG` never replays a `cam_z: 0 -> 2` zoom/ribbon/focus fly-in behind the fade!
        if was_carplay && scr != Screen::CarPlay && scr != Screen::Reverse {
            self.snap_mist_state_for_screen(scr);
        }

        if emit_focus_actions {
            if scr == Screen::CarPlay && !was_carplay {
                self.push_action(KodoAction::FocusCarPlay {
                    deep_link_maps: false,
                });
            } else if was_carplay && scr != Screen::CarPlay && scr != Screen::Reverse {
                self.push_action(KodoAction::ReturnFromCarPlay);
            }
        }
    }

    /// Synchronize [`NavStack`] cleanly with a screen transition (`Screen::Reverse` is an FMVSS 111
    /// priority overlay and NEVER mutates or discards the underlying route stack).
    pub(crate) fn sync_nav_stack_for_screen(&mut self, scr: Screen) {
        match scr {
            Screen::Reverse => {}
            Screen::Home => self.nav_stack.reset_to(NavRoute::Home),
            Screen::CarPlay => self.nav_stack.reset_to(NavRoute::CarPlay),
            Screen::Fm => self.nav_stack.reset_to(NavRoute::Fm),
            Screen::Maps => self.nav_stack.reset_to(NavRoute::Maps),
            Screen::Vehicle => {
                if self.vehicle_tab == VehicleTab::Maintenance && self.vehicle_maint_editing {
                    let svc = super::MaintenanceServiceId::from_index(self.vehicle_maint_focus_row);
                    self.nav_stack.reset_two_under_home(
                        NavRoute::Vehicle(VehicleTab::Maintenance),
                        NavRoute::VehicleMaintDetail(svc),
                    );
                } else if self.vehicle_tab == VehicleTab::Maintenance
                    && matches!(
                        self.nav_stack.top(),
                        NavRoute::VehicleWarningsList | NavRoute::VehicleWarningDetail(_)
                    )
                {
                    // Preserve active Warnings List / Detail hierarchy on in-place sync.
                } else {
                    self.nav_stack.reset_to(NavRoute::Vehicle(self.vehicle_tab));
                }
            }
            Screen::Settings => {
                let cat_id = self.current_settings_cat_id();
                self.nav_stack.reset_to(NavRoute::Settings(cat_id));
                let row_len = self.active_settings_rows().len();
                self.set_row_idx = self.set_row_idx.min(row_len.saturating_sub(1));
                self.sync_settings_scroll(true);
            }
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::Pairing
                    && self.pairing_origin_screen == Screen::Settings
                {
                    self.nav_stack.reset_two_under_home(
                        NavRoute::Settings(self.current_settings_cat_id()),
                        NavRoute::CarPlayStandby,
                    );
                } else {
                    self.nav_stack.reset_to(NavRoute::CarPlayStandby);
                }
            }
        }
    }

    fn snap_mist_state_for_screen(&mut self, scr: Screen) {
        let dest_cam_z = if scr == Screen::Home { 1.0 } else { 2.0 };
        self.springs.cam_z.snap(dest_cam_z);
        let in_pane = 1.0 - self.springs.rail_act.v.clamp(0.0, 1.0);
        let dest_pitch = match scr {
            Screen::Home => 0.0,
            Screen::Settings => 0.07 + in_pane * 0.025,
            _ => 0.07,
        };
        self.springs.cam_roll.snap(0.0);
        self.springs.cam_yaw.snap(0.0);
        self.springs.cam_pitch.snap(dest_pitch);

        let set_layout = self.settings_list_layout();
        let cur_row_screen_y = (self.springs.row_y.v - self.springs.set_scroll_y.v)
            .clamp((set_layout.row_top - 34.0).max(80.0), 440.0);
        let (fx, fy) = match scr {
            Screen::Home => (400.0, 236.0),
            Screen::Maps => (400.0, if self.map_pack_loaded { 326.0 } else { 266.0 }),
            Screen::Vehicle => (
                if self.vehicle_zone == VehicleZone::Tabs {
                    self.springs.vehicle_tab_x.v
                } else {
                    400.0
                },
                if self.vehicle_zone == VehicleZone::Tabs {
                    98.0
                } else {
                    266.0
                },
            ),
            Screen::CarPlayStandby => (
                400.0,
                match self.standby_mode {
                    StandbyMode::DeviceList => self.springs.standby_row_y.target,
                    StandbyMode::Pairing | StandbyMode::Fault => 266.0,
                },
            ),
            Screen::Settings => {
                if self.active_slider_norm().is_some() {
                    (
                        crate::layout::slider_expand_norm_to_x(self.springs.slider_norm.v),
                        cur_row_screen_y,
                    )
                } else if self.set_zone == SettingsZone::Rail {
                    (self.springs.cat_x.v, 102.0)
                } else {
                    (400.0, cur_row_screen_y)
                }
            }
            Screen::Fm => {
                let on_wave =
                    self.audio_source == AudioSource::Usb || self.fm_mode == FmMode::FineTune;
                (
                    if on_wave {
                        self.springs.fm_needle_x.v
                    } else {
                        self.springs.fm_preset_x.v
                    },
                    if on_wave { 266.0 } else { 396.0 },
                )
            }
            Screen::CarPlay | Screen::Reverse => (self.springs.focus_x.v, self.springs.focus_y.v),
        };
        self.springs.focus_x.snap(fx);
        self.springs.focus_y.snap(fy);

        let cols = self.target_colors();
        self.springs.c_ar.snap(cols.col_a[0]);
        self.springs.c_ag.snap(cols.col_a[1]);
        self.springs.c_ab.snap(cols.col_a[2]);
        self.springs.c_br.snap(cols.col_b[0]);
        self.springs.c_bg.snap(cols.col_b[1]);
        self.springs.c_bb.snap(cols.col_b[2]);
    }

    pub(crate) fn handle_reverse_changed(&mut self, engaged: bool) {
        if engaged {
            self.enter_reverse(true);
        } else {
            self.hw_reverse_engaged = false;
            if self.screen == Screen::Reverse {
                // Wave 25: If CarPlay connected while in Reverse (cold-boot Reverse OR Boot Veil
                // Reverse) and the driver had not disarmed boot auto-launch on Home Stop 0, jump
                // STRAIGHT from Reverse -> CarPlay without dumping to Home!
                let jump_to_carplay = self.carplay_live
                    && !self.pending_sleep_after_reverse
                    && self.prev_screen == Screen::Home
                    && self.home_idx == HOME_STOP_CARPLAY
                    && !self.device_horizon_open
                    && !self.pairing_active
                    && self.boot_auto_launch_armed
                    && self.confirm.is_none()
                    && !self.is_lifecycle_op_blocking_input();
                let target = if jump_to_carplay {
                    self.boot_auto_launch_armed = false;
                    self.cancel_boot_veil_immediate();
                    Screen::CarPlay
                } else {
                    self.prev_screen
                };
                self.exit_reverse_to(target);
            }
            if self.pending_sleep_after_reverse {
                self.pending_sleep_after_reverse = false;
                self.set_awake(false);
            } else {
                self.sync_critical_warning_modal();
                self.maybe_present_usb_os_bundle_prompt();
            }
        }
    }

    /// Cold-boot or watchdog respawn directly into hardware Reverse (FMVSS 111):
    /// pre-seeds the live/warming camera state and sets `cold_reverse_boot = true` so the
    /// renderer skips Home/mist/Kawase crossfade compilation and presents Frame 1 on the
    /// single-pass Reverse shader in `< 20 ms`. Cleared cleanly on Reverse exit.
    pub fn enter_cold_reverse_boot(&mut self, camera_locked: bool, camera_warming_up: bool) {
        self.boot_veil_consumed = true;
        self.boot_veil_armed_for_wake = false;
        self.cold_reverse_boot = true;
        self.set_reverse_camera_signal(camera_locked, camera_warming_up);
        self.enter_reverse(true);
        self.sync_frame_immediate();
    }

    pub(crate) fn set_reverse_camera_signal(&mut self, locked: bool, warming_up: bool) {
        let prev_live = self.camera_signal_live;
        self.camera_signal_live = locked;
        self.camera_warming_up = !locked && warming_up;
        if locked {
            self.reverse_warmup_elapsed_s = 0.0;
            if self.screen == Screen::Reverse {
                self.reverse_had_lock_this_session = true;
                self.springs.rev_w.snap(1.0);
            }
            // Only start fade from 0.0 on fresh lock transition (never reset on repeated 60 Hz polls).
            // During a cold boot / watchdog respawn directly into Reverse, snap alpha = 1.0
            // immediately (0 ms FMVSS 111 cut, zero mist/Kawase shader compile stall!).
            if !prev_live {
                self.reverse_fade_elapsed_s = if self.cold_reverse_boot {
                    REVERSE_ENTRY_TRANSITION_SECS
                } else {
                    0.0
                };
            }
        } else {
            // Signal lost or warming up: immediately zero fade so zero stale video can linger.
            self.reverse_fade_elapsed_s = 0.0;
            if self.screen == Screen::Reverse
                && (!warming_up || self.cold_reverse_boot || self.reverse_had_lock_this_session)
            {
                self.springs.rev_w.snap(1.0);
            }
            // Only reset warm-up grace on fresh transition out of lock or when warming clears
            // (never reset on repeated 60 Hz warm-up polls so the 1.5 s fail-safe always fires!).
            if prev_live || !warming_up {
                self.reverse_warmup_elapsed_s = 0.0;
            }
        }
    }

    pub(crate) fn enter_reverse(&mut self, hardware: bool) {
        let from_cold_boot = self.cold_boot_reveal_armed;
        self.cold_boot_reveal_armed = false;
        self.cold_boot_reveal_step_clamps = 0;
        self.boot_veil_armed_for_wake = false;
        self.boot_veil_consumed = true;
        if from_cold_boot {
            self.cold_reverse_boot = true;
        }
        if hardware {
            self.hw_reverse_engaged = true;
        }
        if !self.awake {
            self.set_awake(true);
        }
        // FMVSS 111: dismiss any non-SSP confirmation overlay & inline phone expansion at 0 ms!
        // Note: `CriticalWarning` is suppressed WITHOUT marking acknowledged, so if it remains
        // active on CAN when Reverse disengages, `sync_critical_warning_modal()` re-surfaces it!
        self.collapse_expanded_phone(true);
        if matches!(
            self.confirm,
            Some(
                ConfirmKind::RebootToStock
                    | ConfirmKind::ClearPairings
                    | ConfirmKind::UsbKeyPrompt { .. }
                    | ConfirmKind::UsbUpdateConfirm { .. }
                    | ConfirmKind::UsbOsBundlePrompt { .. }
                    | ConfirmKind::MaintenanceReset { .. }
                    | ConfirmKind::CriticalWarning { .. }
            )
        ) {
            self.confirm = None;
        }
        if !matches!(self.paused_confirm, Some(ConfirmKind::SspPasskey { .. })) {
            self.paused_confirm = None;
        }
        if self.screen != Screen::Reverse {
            self.prev_screen = self.screen;
            self.reverse_had_lock_this_session = self.camera_signal_live;
            self.reverse_warmup_elapsed_s = 0.0;
            self.reverse_fade_elapsed_s = if self.cold_reverse_boot {
                REVERSE_ENTRY_TRANSITION_SECS
            } else {
                0.0
            };
        } else if self.cold_reverse_boot && self.camera_signal_live {
            self.reverse_had_lock_this_session = true;
            self.reverse_fade_elapsed_s = REVERSE_ENTRY_TRANSITION_SECS;
        }
        if matches!(
            self.boot_veil_phase,
            BootVeilPhase::ExitingToCarPlay | BootVeilPhase::ExitingToHome
        ) {
            self.boot_veil_phase = BootVeilPhase::Inactive;
            self.boot_veil_exit_elapsed_s = 0.0;
        }
        self.cp_enter_from_boot_veil = false;
        self.boot_veil_swallow_touch = false;
        self.reverse_exit_phase = ReverseExitPhase::Idle;
        self.reverse_exit_elapsed_s = 0.0;
        self.screen = Screen::Reverse;
        self.cp_exit_to = None;
        self.cp_exit_elapsed_s = 0.0;
        self.drag = None;
        self.home_dragging = false;
        self.dive_dragging = false;
        self.set_scroll_inertia_vy = 0.0;
        self.clear_map_drag_inertia();
        // FMVSS 111: 0 ms instant wake + modal/inline clear (keep outgoing view crisp while warming up!)
        self.wake_reveal_elapsed_s = WAKE_REVEAL_SECS;
        self.springs.wake.snap(1.0);
        self.springs.phone_expand_s.snap(0.0);
        self.springs.confirm_w.snap(0.0);
        let rev_active_visual = self.cold_reverse_boot
            || self.reverse_had_lock_this_session
            || self.camera_signal_live
            || !self.camera_warming_up;
        self.springs
            .rev_w
            .snap(if rev_active_visual { 1.0 } else { 0.0 });
    }

    pub(crate) fn exit_reverse_to(&mut self, target: Screen) {
        let had_live_camera = self.camera_signal_live;
        let was_cold_reverse = self.cold_reverse_boot;
        let prev_before_rev = self.prev_screen;
        self.cold_reverse_boot = false;
        self.reverse_had_lock_this_session = false;
        // Keep Boot Veil armed ONLY if returning to Home while still armed, paired, and within 8 s.
        let keep_boot_veil = target == Screen::Home
            && self.boot_veil_phase == BootVeilPhase::Active
            && self.boot_auto_launch_armed
            && !self.paired_devices.is_empty()
            && !self.carplay_live
            && self.boot_veil_elapsed_s < BOOT_VEIL_TIMEOUT_SECS
            && self.confirm.is_none()
            && !self.is_lifecycle_op_blocking_input();
        if !keep_boot_veil {
            self.cancel_boot_veil_immediate();
        }
        self.reverse_warmup_elapsed_s = 0.0;
        self.reverse_fade_elapsed_s = 0.0;
        self.reverse_exit_elapsed_s = 0.0;
        if target == Screen::CarPlay {
            if !self.carplay_live {
                self.screen = Screen::Home;
                self.sync_nav_stack_for_screen(Screen::Home);
                self.home_idx = HOME_STOP_CARPLAY;
                self.snap_native_plane_weights(Screen::Home);
                if was_cold_reverse {
                    self.snap_mist_state_for_screen(Screen::Home);
                }
                self.reverse_exit_phase = if had_live_camera {
                    ReverseExitPhase::DissolvingToNative
                } else {
                    ReverseExitPhase::Idle
                };
                self.springs.rev_w.snap(0.0);
                self.sync_critical_warning_modal();
                return;
            }
            self.screen = Screen::CarPlay;
            self.sync_nav_stack_for_screen(Screen::CarPlay);
            if prev_before_rev != Screen::CarPlay {
                self.carplay_return_target = CarPlayReturnTarget {
                    screen: Screen::Home,
                    home_idx: HOME_STOP_CARPLAY,
                };
                // Zero all native plane weights immediately so Home never peeks behind Reverse -> CarPlay!
                self.springs.home_w.snap(0.0);
                self.springs.set_w.snap(0.0);
                self.springs.fm_w.snap(0.0);
                self.springs.maps_w.snap(0.0);
                self.springs.vehicle_w.snap(0.0);
                self.springs.standby_w.snap(0.0);
                self.frame.screen_w = [0.0, 0.0, 0.0];
                self.frame.maps_w = 0.0;
                self.frame.vehicle_w = 0.0;
                self.frame.standby_w = 0.0;
            }
            if had_live_camera {
                // Single seamless 240 ms easeOutCubic cross-dissolve: Reverse (1.00x) -> CarPlay (1.00x).
                self.cp_enter_from = None;
                self.cp_enter_from_boot_veil = false;
                self.cp_enter_start_bg_vis = 0.0;
                self.cp_enter_wait_s = 0.0;
                if self.carplay_video_ready {
                    self.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
                    self.cp_unblur_elapsed_s = CARPLAY_UNBLUR_SECS;
                    self.springs.cp_w.snap(1.0);
                    self.frame.cp_w = 1.0;
                    self.springs.rev_w.snap(0.0);
                } else {
                    self.reverse_exit_phase = ReverseExitPhase::HoldingCarPlay;
                    self.springs.cp_w.snap(1.0);
                    self.frame.cp_w = 1.0;
                    self.springs.rev_w.snap(1.0);
                }
            } else {
                // Exited during < 1.5 s warmup or SignalUnavailable:
                // - If already on live crisp CarPlay, return instantaneously with 0 ms flash.
                // - If jumping from cold-Reverse / Home to CarPlay, lift cleanly out of `#000000`
                //   obsidian (with 4.0 s fallback if IDR is still arriving).
                self.reverse_exit_phase = ReverseExitPhase::Idle;
                self.springs.rev_w.snap(0.0);
                if prev_before_rev == Screen::CarPlay && self.carplay_video_ready {
                    self.cp_enter_from = None;
                    self.cp_enter_from_boot_veil = false;
                    self.cp_enter_start_bg_vis = 0.0;
                    self.cp_enter_wait_s = 0.0;
                    self.cp_unblur_elapsed_s = CARPLAY_UNBLUR_SECS;
                    self.springs.cp_w.snap(1.0);
                    self.frame.cp_w = 1.0;
                } else {
                    self.cp_enter_from = Some(Screen::Home);
                    self.cp_enter_from_boot_veil = true;
                    self.cp_enter_start_bg_vis = 0.0;
                    self.cp_enter_wait_s = 0.0;
                    self.cp_unblur_elapsed_s = 0.0;
                    self.springs.cp_w.snap(0.0);
                    self.frame.cp_w = 0.0;
                }
            }
        } else {
            self.screen = target;
            if self.nav_stack.top().screen() != target {
                self.sync_nav_stack_for_screen(target);
            }
            self.snap_native_plane_weights(target);
            if was_cold_reverse {
                self.snap_mist_state_for_screen(target);
            }
            if had_live_camera {
                self.reverse_exit_phase = ReverseExitPhase::DissolvingToNative;
                self.springs.rev_w.snap(0.0);
            } else {
                self.reverse_exit_phase = ReverseExitPhase::Idle;
                self.springs.rev_w.snap(0.0);
            }
        }
        self.sync_critical_warning_modal();
    }

    pub(super) fn snap_native_plane_weights(&mut self, dest: Screen) {
        let hw = if dest == Screen::Home { 1.0 } else { 0.0 };
        let sw = if dest == Screen::Settings { 1.0 } else { 0.0 };
        let fw = if dest == Screen::Fm { 1.0 } else { 0.0 };
        let mw = if dest == Screen::Maps { 1.0 } else { 0.0 };
        let vw = if dest == Screen::Vehicle { 1.0 } else { 0.0 };
        let stw = if dest == Screen::CarPlayStandby {
            1.0
        } else {
            0.0
        };
        self.springs.home_w.snap(hw);
        self.springs.set_w.snap(sw);
        self.springs.fm_w.snap(fw);
        self.springs.maps_w.snap(mw);
        self.springs.vehicle_w.snap(vw);
        self.springs.standby_w.snap(stw);
        self.springs.cp_w.snap(0.0);
        self.frame.screen_w = [hw, sw, fw];
        self.frame.maps_w = mw;
        self.frame.vehicle_w = vw;
        self.frame.standby_w = stw;
        self.frame.cp_w = 0.0;
    }

    pub(crate) fn set_audio_source(&mut self, src: AudioSource) {
        let changed = self.audio_source != src;
        self.audio_source = src;
        self.fm_mode = FmMode::Presets;
        if changed {
            self.push_action(KodoAction::SetAudioSource(src));
        }
    }

    pub(crate) fn set_tuned_freq(&mut self, freq: f32) {
        let changed = (self.tuned_freq - freq).abs() > 0.005;
        self.tuned_freq = freq;
        if changed {
            self.push_action(KodoAction::SetFmFrequencyKhz((freq * 1000.0).round() as u32));
        }
    }

    /// Update live UART5 RS-485 `jciTds` RDS metadata for the currently tuned FM station (zero-alloc).
    pub fn set_live_rds(
        &mut self,
        freq_khz: u32,
        ps: Option<&str>,
        pty: Option<&str>,
        rt: Option<&str>,
        stereo: bool,
    ) {
        let mut ps_buf = StackStr::<16>::new();
        if let Some(s) = ps {
            ps_buf.set_trunc(s.trim());
        }
        let mut pty_buf = StackStr::<24>::new();
        if let Some(s) = pty {
            pty_buf.set_trunc(s.trim());
        }
        let mut rt_buf = StackStr::<80>::new();
        if let Some(s) = rt {
            rt_buf.set_trunc(s.trim());
        }
        self.live_rds = Some(LiveRdsOverlay {
            freq_khz,
            ps: ps_buf,
            pty: pty_buf,
            rt: rt_buf,
            stereo,
        });
    }

    pub fn clear_live_rds(&mut self) {
        self.live_rds = None;
    }

    /// Silently hydrate the last tuned FM frequency (kHz) and matching preset highlight
    /// without emitting `KodoAction::SetFmFrequencyKhz` (used for boot hydration).
    pub fn set_tuned_freq_silent(&mut self, freq_khz: u32) {
        let freq_mhz = (freq_khz.clamp(87_500, 108_000) as f32) / 1000.0;
        self.tuned_freq = freq_mhz;
        if let Some((idx, _)) = FM_PRESETS
            .iter()
            .enumerate()
            .find(|(_, p)| (p.freq - freq_mhz).abs() < 0.06)
        {
            self.preset_idx = idx;
            self.springs.fm_preset_x.snap(preset_center_x(idx));
        }
        if self.audio_source == AudioSource::Fm {
            self.springs.fm_needle_x.snap(freq_to_x(freq_mhz));
        }
        self.sync_frame_immediate();
    }

    /// Silently hydrate the active native audio source (`Fm` vs `Usb`) without emitting
    /// `KodoAction::SetAudioSource` (used for boot hydration).
    pub fn set_audio_source_silent(&mut self, src: AudioSource) {
        self.audio_source = src;
        self.springs
            .usb_w
            .snap(if src == AudioSource::Usb { 1.0 } else { 0.0 });
        self.sync_frame_immediate();
    }

    /// Step the active native USB Audio track forward (`delta > 0`) or backward (`delta < 0`)
    /// regardless of the current foreground screen (used by steering-wheel `SwcTrackNext` /
    /// `SwcTrackPrev` when native USB audio owns playback).
    ///
    /// Resets elapsed track progress, marks USB playback active, updates `frame().usb_idx`, and
    /// queues `KodoAction::UsbSelectTrack(new_idx)` so `UsbAudioPlayer` switches tracks cleanly.
    pub fn step_usb_track(&mut self, delta: i32) -> Option<usize> {
        if self.usb_tracks.is_empty() || delta == 0 {
            return None;
        }
        let len = self.usb_tracks.len() as i32;
        let next = ((self.usb_idx as i32) + delta).rem_euclid(len) as usize;
        self.usb_idx = next;
        self.usb_tracks[next].pos_s = 0.0;
        self.usb_playing = true;
        self.ripple_energy = 1.0;
        self.push_action(KodoAction::UsbSelectTrack(next));
        self.sync_frame_immediate();
        Some(next)
    }
}
