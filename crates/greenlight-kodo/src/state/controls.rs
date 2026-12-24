//! Commander rotary knob, hard-key routing, and audio stream volume controls.

use super::nav::NavRoute;
use super::{
    AudioSource, AudioStream, BootVeilPhase, ConfirmKind, EconomyChartView, FM_PRESETS, FmMode,
    HOME_ITEMS, HOME_STOP_CARPLAY, HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS,
    HOME_STOP_VEHICLE, HardKey, KM_PER_MILE, KodoAction, KodoEngine, KodoMaintenanceSchedules,
    LifecycleOpState, MaintenanceAction, MaintenanceEditRowKind, MaintenanceServiceId,
    MapGuidanceUiState, PAIRING_WINDOW_SECS, Screen, SettingKind, SettingsRowAction, SettingsZone,
    StandbyMode, VehicleTab, VehicleZone,
};

impl KodoEngine {
    pub(crate) fn cmd_rotate(&mut self, delta: i32) {
        if !self.awake {
            self.set_awake(true);
            return;
        }
        if delta == 0 {
            return;
        }

        // FMVSS 111: Reverse ALWAYS handles input before any overlay!
        if self.screen == Screen::Reverse {
            if !self.hw_reverse_engaged {
                self.ripple_energy = 1.0;
                self.steer_deg = (self.steer_deg + (delta as f32) * 4.0).clamp(-32.0, 32.0);
                self.has_live_steering = true;
            }
            return;
        }

        // Step-3 pure-obsidian lifecycle op blocks navigation (only 0 ms Reverse preempts, #55)
        if self.is_lifecycle_op_blocking_input() {
            return;
        }

        // Reusable Zero-Box Confirmation Overlay captures Commander Rotate smoothly (Cancel <-> Action)
        if self.confirm.is_some() {
            self.ripple_energy = 1.0;
            self.step_confirm_focus(delta);
            return;
        }

        // Wave 22B + Wave 25: Commander turn dissolves Boot Veil to Home, EXCEPT ignore a stray
        // 1-detent bump (`boot-003`) while CarPlay is already actively handshaking in the dark
        // (`carplay_live || pending_carplay_foreground`); deliberate spins (`delta.abs() >= 2`),
        // CommanderPush, hard keys, and touch still dismiss immediately!
        if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
            if (self.carplay_live || self.pending_carplay_foreground) && delta.abs() <= 1 {
                return;
            }
            self.dismiss_boot_veil_to_home(true);
            return;
        }

        match self.screen {
            Screen::Reverse | Screen::CarPlay => {}
            Screen::Home => {
                self.home_dragging = false;
                if self.pairing_horizon_open {
                    // Calm Bluetooth pairing screen does not consume rotary scroll: zero BG pulse!
                    return;
                }
                self.ripple_energy = 1.0;
                if self.device_horizon_open {
                    self.disarm_boot_auto_launch();
                    self.pending_carplay_foreground = false;
                    let max_idx = self.paired_devices.len() as i32; // includes "Pair Phone" stop
                    let clamped = ((self.dev_idx as i32) + delta).clamp(0, max_idx) as usize;
                    if clamped == self.dev_idx {
                        self.springs.dev_pos_s.vel += (delta as f32) * 2.2;
                    } else {
                        self.dev_idx = clamped;
                    }
                    return;
                }
                let max_idx = HOME_ITEMS.len().saturating_sub(1) as i32;
                let clamped = ((self.home_idx as i32) + delta).clamp(0, max_idx) as usize;
                if clamped == self.home_idx {
                    self.springs.home_scroll.vel += (delta as f32) * 2.4;
                    self.springs.dot_lead.vel += (delta as f32) * 3.2;
                } else {
                    self.home_idx = clamped;
                    if self.home_idx != 0 {
                        self.disarm_boot_auto_launch();
                        self.pending_carplay_foreground = false;
                    }
                }
            }
            Screen::Maps => {
                self.pending_carplay_foreground = false;
                if self.map_pack_loaded {
                    self.ripple_energy = 1.0;
                    self.nudge_map_zoom(delta as f32);
                }
            }
            Screen::Vehicle => {
                self.disarm_boot_auto_launch();
                self.pending_carplay_foreground = false;
                self.ripple_energy = 1.0;
                match self.nav_stack.top() {
                    NavRoute::VehicleWarningsList => {
                        self.step_warnings_list(delta);
                        return;
                    }
                    NavRoute::VehicleWarningDetail(_) => {
                        self.step_warning_detail(delta);
                        return;
                    }
                    _ => {}
                }
                match self.vehicle_zone {
                    VehicleZone::Tabs => {
                        self.step_vehicle_tab(delta);
                    }
                    VehicleZone::Actions => match self.vehicle_tab {
                        VehicleTab::IEloop => {
                            self.vehicle_zone = VehicleZone::Tabs;
                        }
                        VehicleTab::Economy => {
                            let max_a = (VehicleTab::Economy.action_count() - 1) as i32;
                            self.vehicle_action_idx =
                                ((self.vehicle_action_idx as i32) + delta).clamp(0, max_a) as usize;
                        }
                        VehicleTab::Maintenance => {
                            if self.vehicle_maint_editing {
                                let svc =
                                    MaintenanceServiceId::from_index(self.vehicle_maint_focus_row);
                                let (rows, row_count) =
                                    self.vehicle_tel.maint_schedules.edit_rows(svc);
                                let row_idx =
                                    self.vehicle_maint_edit_row.min(row_count.saturating_sub(1));
                                self.vehicle_maint_edit_row = row_idx;
                                if self.vehicle_maint_adjusting {
                                    self.step_maint_slider(svc, rows[row_idx], delta);
                                } else {
                                    let max_r = row_count.saturating_sub(1) as i32;
                                    self.vehicle_maint_edit_row =
                                        ((row_idx as i32) + delta).clamp(0, max_r) as usize;
                                }
                            } else {
                                let max_row = (crate::layout::VEHICLE_MAINT_ROW_COUNT - 1) as i32;
                                let clamped = ((self.vehicle_maint_focus_row as i32) + delta)
                                    .clamp(0, max_row)
                                    as usize;
                                self.vehicle_maint_focus_row = clamped;
                                self.vehicle_action_idx = clamped;
                            }
                        }
                    },
                }
            }
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::DeviceList {
                    self.ripple_energy = 1.0;
                    let max_idx = self.paired_devices.len() as i32; // paired phones + "Pair New iPhone"
                    let clamped =
                        ((self.standby_row_idx as i32) + delta).clamp(0, max_idx) as usize;
                    if clamped == self.standby_row_idx {
                        self.springs.standby_row_y.vel += (delta as f32) * 145.0;
                    } else {
                        self.standby_row_idx = clamped;
                    }
                }
            }
            Screen::Settings => {
                self.disarm_boot_auto_launch();
                self.pending_carplay_foreground = false;
                self.set_scroll_inertia_vy = 0.0;
                match self.set_zone {
                    SettingsZone::Rail => {
                        if self.settings.is_empty() {
                            return;
                        }
                        self.ripple_energy = 1.0;
                        let max_cat = (self.settings.len() - 1) as i32;
                        let clamped =
                            ((self.set_cat_idx as i32) + delta).clamp(0, max_cat) as usize;
                        if clamped == self.set_cat_idx {
                            self.springs.cat_x.vel += (delta as f32) * 320.0;
                        } else {
                            self.collapse_expanded_phone(true);
                            self.set_cat_idx = clamped;
                            self.set_row_idx = 0;
                            self.set_scroll_idx = 0;
                            self.sync_settings_scroll(true);
                            self.nav_stack
                                .reset_to(NavRoute::Settings(self.current_settings_cat_id()));
                        }
                    }
                    SettingsZone::Pane => {
                        if self.expanded_phone_idx.is_some() {
                            self.ripple_energy = 1.0;
                            self.phone_inline_action =
                                ((self.phone_inline_action as i32) + delta).clamp(0, 1) as usize;
                            return;
                        }
                        let row_len = self.active_settings_rows().len();
                        if row_len == 0 {
                            return;
                        }
                        self.ripple_energy = 1.0;
                        let layout = self.settings_list_layout();
                        let max_row = (row_len - 1) as i32;
                        let clamped =
                            ((self.set_row_idx as i32) + delta).clamp(0, max_row) as usize;
                        if clamped == self.set_row_idx {
                            let cur_row_y = layout.row_top
                                + (self.set_row_idx as f32) * layout.row_pitch
                                - self.springs.set_scroll_y.v;
                            let target_row_y = layout.row_top
                                + (self.set_row_idx as f32) * layout.row_pitch
                                - self.springs.set_scroll_y.target;
                            let visible_band = (layout.row_top - 28.0)..=444.0;
                            if !visible_band.contains(&cur_row_y)
                                && !visible_band.contains(&target_row_y)
                            {
                                self.sync_settings_scroll(false);
                            } else {
                                self.springs.set_scroll_y.vel += (delta as f32) * 145.0;
                            }
                        } else {
                            self.set_row_idx = clamped;
                            self.sync_settings_scroll(false);
                        }
                    }
                    SettingsZone::Adjust => {
                        let target = self.active_settings_target();
                        let row_i = self.set_row_idx;
                        let Some(row) = self.active_settings_rows().get(row_i).copied() else {
                            self.set_zone = SettingsZone::Pane;
                            return;
                        };
                        match row.kind {
                            SettingKind::Slider {
                                val,
                                step,
                                min,
                                max,
                                ..
                            } => {
                                self.ripple_energy = 1.0;
                                let new_val = (val + delta * step).clamp(min, max);
                                self.set_row_slider_in(target, row_i, new_val);
                            }
                            SettingKind::Cycle { options, idx } => {
                                self.ripple_energy = 1.0;
                                let len = options.len() as i32;
                                let new_idx = ((idx as i32) + delta).rem_euclid(len) as usize;
                                self.set_row_cycle_in(target, row_i, new_idx);
                            }
                            _ => {}
                        }
                    }
                }
            }
            Screen::Fm => {
                self.pending_carplay_foreground = false;
                if self.audio_source == AudioSource::Usb {
                    if !self.usb_tracks.is_empty() {
                        self.ripple_energy = 1.0;
                        let len = self.usb_tracks.len() as i32;
                        self.usb_idx = ((self.usb_idx as i32) + delta).rem_euclid(len) as usize;
                        self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
                    }
                } else if self.fm_mode == FmMode::Presets {
                    self.ripple_energy = 1.0;
                    let len = FM_PRESETS.len() as i32;
                    self.preset_idx = ((self.preset_idx as i32) + delta).rem_euclid(len) as usize;
                    self.set_tuned_freq(FM_PRESETS[self.preset_idx].freq);
                } else {
                    self.ripple_energy = 1.0;
                    let mut f = ((self.tuned_freq + (delta as f32) * 0.2) * 10.0).round() / 10.0;
                    if f > 107.9 {
                        f = 87.9;
                    }
                    if f < 87.9 {
                        f = 107.9;
                    }
                    if let Some(m_idx) = FM_PRESETS.iter().position(|p| (p.freq - f).abs() < 0.06) {
                        self.preset_idx = m_idx;
                    }
                    self.set_tuned_freq(f);
                }
            }
        }
    }

    pub(crate) fn cmd_push(&mut self) {
        if !self.awake {
            self.set_awake(true);
            return;
        }

        if self.screen == Screen::Reverse {
            return;
        }

        if self.is_lifecycle_op_blocking_input() {
            if matches!(self.lifecycle.op_state, LifecycleOpState::Failed { .. }) {
                self.ripple_energy = 1.0;
            }
            self.try_dismiss_lifecycle_failure();
            return;
        }

        if self.confirm.is_some() {
            self.ripple_energy = 1.0;
            self.confirm_focused_overlay();
            return;
        }

        // Wave 22B: Commander push while on Boot Veil cleanly reveals Greenlight Home (no blind click!).
        if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
            self.dismiss_boot_veil_to_home(true);
            return;
        }

        self.ripple_energy = 1.0;

        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlay => {
                self.disarm_boot_auto_launch();
                self.go_screen(Screen::Home);
            }
            Screen::Home => {
                if self.pairing_horizon_open {
                    if self.pairing_active {
                        self.exit_pairing_horizon();
                    } else {
                        // Expired / paused -> "Pair Again"
                        self.pairing_active = true;
                        self.pairing_remaining_s = PAIRING_WINDOW_SECS;
                        self.pairing_expired = false;
                        self.push_action(KodoAction::StartBtPairing);
                    }
                    return;
                }
                if self.device_horizon_open {
                    if self.dev_idx >= self.paired_devices.len() {
                        // Focused on "Pair Phone" stop -> bloom Pairing right in place on same Horizon!
                        self.start_pairing_horizon(Screen::Home, true);
                    } else if self.is_device_carplay_connected(self.dev_idx) {
                        self.close_device_horizon(false);
                        self.go_screen(Screen::CarPlay);
                    } else if self.is_device_carplay_connecting(self.dev_idx) {
                        self.cancel_connecting_device();
                    } else {
                        // 1-step seamless phone switch (daemon sends ConnectSession to cprxd)
                        self.initiate_connect_device(self.dev_idx, true);
                    }
                    return;
                }
                match self.home_idx {
                    HOME_STOP_CARPLAY => {
                        if !self.carplay_live && self.carplay_fault.is_some() {
                            self.enter_carplay_standby(false);
                        } else if self.carplay_live {
                            self.go_screen(Screen::CarPlay);
                        } else if self.paired_devices.is_empty() {
                            // 0 phones paired -> immediately enters Pairing Horizon!
                            self.start_pairing_horizon(Screen::Home, false);
                        } else {
                            // 1+ phones paired -> ALWAYS connects primary displayed phone directly!
                            // (NEVER opens submenu — ONLY Mazda physical Down-Bump opens Device Horizon!)
                            let idx = self.primary_display_device_index().unwrap_or(0);
                            if self.is_device_carplay_connecting(idx) {
                                self.explicit_launch_pending = true;
                            } else {
                                self.initiate_connect_device(idx, true);
                            }
                        }
                    }
                    HOME_STOP_FM => {
                        self.disarm_boot_auto_launch();
                        self.go_screen(Screen::Fm);
                    }
                    HOME_STOP_MAPS => {
                        self.disarm_boot_auto_launch();
                        self.go_screen(Screen::Maps);
                    }
                    HOME_STOP_VEHICLE => {
                        self.disarm_boot_auto_launch();
                        self.vehicle_zone = VehicleZone::Tabs;
                        self.vehicle_action_idx = 0;
                        self.vehicle_maint_editing = false;
                        self.vehicle_maint_adjusting = false;
                        self.ensure_valid_vehicle_tab(true);
                        self.go_screen(Screen::Vehicle);
                    }
                    HOME_STOP_SETTINGS => {
                        self.disarm_boot_auto_launch();
                        self.set_zone = SettingsZone::Rail;
                        self.go_screen(Screen::Settings);
                    }
                    _ => {}
                }
            }
            Screen::Maps => {
                if self.map_pack_loaded {
                    if self.map_panned {
                        self.recenter_map();
                    } else {
                        self.toggle_map_orientation();
                    }
                }
            }
            Screen::Vehicle => {
                self.disarm_boot_auto_launch();
                self.pending_carplay_foreground = false;
                match self.nav_stack.top() {
                    NavRoute::VehicleWarningsList => {
                        let snap = super::warnings::build_active_warnings_snapshot(
                            self.warnings_active_mask,
                            self.warnings_list_idx,
                            self.warnings_list_scroll_top,
                            self.warnings_detail_id,
                        );
                        if let Some(&id) = snap.as_slice().get(snap.list_idx) {
                            self.open_vehicle_warning_detail(id);
                        }
                        return;
                    }
                    NavRoute::VehicleWarningDetail(_) => {
                        return;
                    }
                    _ => {}
                }
                match self.vehicle_zone {
                    VehicleZone::Tabs => {
                        if self.vehicle_tab.action_count() > 0 {
                            self.vehicle_zone = VehicleZone::Actions;
                            self.vehicle_action_idx = match self.vehicle_tab {
                                VehicleTab::Maintenance => self
                                    .vehicle_maint_focus_row
                                    .min(crate::layout::VEHICLE_MAINT_ROW_COUNT - 1),
                                _ => 0,
                            };
                        }
                    }
                    VehicleZone::Actions => match self.vehicle_tab {
                        VehicleTab::IEloop => {
                            self.vehicle_zone = VehicleZone::Tabs;
                        }
                        VehicleTab::Economy => {
                            if self.vehicle_action_idx == 0 {
                                self.toggle_vehicle_eco_chart_view();
                            } else {
                                self.request_vehicle_avg_fuel_reset();
                            }
                        }
                        VehicleTab::Maintenance => {
                            if !self.vehicle_maint_editing {
                                if self.vehicle_maint_focus_row
                                    == crate::layout::VEHICLE_MAINT_WARNINGS_ROW
                                {
                                    self.open_vehicle_warnings_list();
                                } else {
                                    let svc = MaintenanceServiceId::from_index(
                                        self.vehicle_maint_focus_row,
                                    );
                                    self.open_vehicle_maint_detail(svc);
                                }
                            } else if self.vehicle_maint_adjusting {
                                self.vehicle_maint_adjusting = false;
                            } else {
                                let svc =
                                    MaintenanceServiceId::from_index(self.vehicle_maint_focus_row);
                                self.activate_maint_edit_row(svc, self.vehicle_maint_edit_row);
                            }
                        }
                    },
                }
            }
            Screen::CarPlayStandby => match self.standby_mode {
                StandbyMode::Pairing => {
                    if self.pairing_active {
                        self.exit_pairing_screen();
                    } else {
                        // Expired / paused -> "Pair Again"
                        self.pairing_active = true;
                        self.pairing_remaining_s = PAIRING_WINDOW_SECS;
                        self.pairing_expired = false;
                        self.push_action(KodoAction::StartBtPairing);
                    }
                }
                StandbyMode::DeviceList => {
                    let row_i = self.standby_row_idx;
                    if row_i < self.paired_devices.len() {
                        if self.is_device_carplay_connecting(row_i) {
                            self.cancel_connecting_device();
                        } else if self.is_device_carplay_connected(row_i) {
                            self.go_screen(Screen::CarPlay);
                        } else {
                            self.initiate_connect_device(row_i, true);
                        }
                    } else {
                        self.start_pairing_horizon(Screen::Home, false);
                    }
                }
                StandbyMode::Fault => {
                    // Focused action: "Retry CarPlay"
                    self.carplay_fault = None;
                    self.push_action(KodoAction::RetryCarPlay);
                    if self.paired_devices.is_empty() {
                        self.start_pairing_horizon(Screen::Home, false);
                    } else {
                        self.home_idx = HOME_STOP_CARPLAY;
                        self.go_screen(Screen::Home);
                    }
                }
            },
            Screen::Settings => {
                self.set_scroll_inertia_vy = 0.0;
                match self.set_zone {
                    SettingsZone::Rail => {
                        self.set_zone = SettingsZone::Pane;
                        self.set_row_idx = 0;
                        self.set_scroll_idx = 0;
                        self.sync_settings_scroll(false);
                    }
                    SettingsZone::Pane => {
                        if self.expanded_phone_idx.is_some() {
                            self.execute_expanded_phone_action();
                            return;
                        }
                        let layout = self.settings_list_layout();
                        let cur_row_y = layout.row_top
                            + (self.set_row_idx as f32) * layout.row_pitch
                            - self.springs.set_scroll_y.v;
                        let target_row_y = layout.row_top
                            + (self.set_row_idx as f32) * layout.row_pitch
                            - self.springs.set_scroll_y.target;
                        let visible_band = (layout.row_top - 28.0)..=444.0;
                        // If the driver touch-scrolled the highlighted row off-screen (and no scroll
                        // animation is already bringing it back), Commander Push brings it into view
                        // rather than blindly toggling an invisible setting!
                        if !visible_band.contains(&cur_row_y)
                            && !visible_band.contains(&target_row_y)
                        {
                            self.sync_settings_scroll(false);
                            return;
                        }
                        let target = self.active_settings_target();
                        let row_i = self.set_row_idx;
                        let Some(row) = self.active_settings_rows().get(row_i).copied() else {
                            return;
                        };
                        match row.kind {
                            SettingKind::Toggle { on } => {
                                self.set_row_toggle_in(target, row_i, !on);
                            }
                            SettingKind::Slider { .. } | SettingKind::Cycle { .. } => {
                                if let Some(badge) = self.setting_row_disabled_badge(row.id) {
                                    self.set_status_notice_for(
                                        Self::vehicle_setting_block_notice(badge),
                                        3.0,
                                    );
                                } else {
                                    self.set_zone = SettingsZone::Adjust;
                                }
                            }
                            SettingKind::Action { action, .. } => {
                                if let SettingsRowAction::ConnectPairedDevice(dev_idx) = action {
                                    // Zero-CRUD Inline Expansion (Connect/Disconnect | instant 1-push Forget)
                                    self.expand_settings_phone_row(dev_idx);
                                } else {
                                    self.activate_settings_action(action);
                                }
                            }
                            SettingKind::Info { .. } => {}
                        }
                    }
                    SettingsZone::Adjust => {
                        self.set_zone = SettingsZone::Pane;
                    }
                }
            }
            Screen::Fm => {
                self.pending_carplay_foreground = false;
                if self.audio_source == AudioSource::Usb {
                    if !self.usb_tracks.is_empty() {
                        self.usb_playing = !self.usb_playing;
                        self.push_action(KodoAction::UsbSetPlaying(self.usb_playing));
                    }
                    return;
                }
                self.fm_mode = match self.fm_mode {
                    FmMode::Presets => FmMode::FineTune,
                    FmMode::FineTune => {
                        if let Some(m_idx) = FM_PRESETS
                            .iter()
                            .position(|p| (p.freq - self.tuned_freq).abs() < 0.06)
                        {
                            self.preset_idx = m_idx;
                        } else {
                            self.set_tuned_freq(FM_PRESETS[self.preset_idx].freq);
                        }
                        FmMode::Presets
                    }
                };
            }
        }
    }

    /// Single hierarchical Back router shared by BOTH `HardKey::Back` AND every top-left `<`
    /// touch chevron (`HIT_TOP_BACK*`), making physical Back and touch Back impossible to diverge.
    pub(crate) fn navigate_back(&mut self) {
        if !self.awake {
            return;
        }
        if self.screen == Screen::Reverse {
            if !self.hw_reverse_engaged {
                let target = self.prev_screen;
                self.exit_reverse_to(target);
            }
            return;
        }
        if self.is_lifecycle_op_blocking_input() {
            self.try_dismiss_lifecycle_failure();
            return;
        }
        if self.confirm.is_some() {
            self.cancel_confirm();
            return;
        }
        if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
            self.dismiss_boot_veil_to_home(true);
            return;
        }
        match self.nav_stack.top() {
            NavRoute::CarPlayStandby => {
                if self.standby_mode == StandbyMode::Pairing {
                    self.exit_pairing_screen();
                    return;
                }
                if self.standby_mode == StandbyMode::DeviceList && self.cancel_connecting_device() {
                    return;
                }
                self.stop_pairing_if_active();
                let _ = self.nav_stack.pop();
                match self.nav_stack.top() {
                    NavRoute::Settings(cat_id) => {
                        if let Some(idx) = self.category_index(cat_id) {
                            self.set_cat_idx = idx;
                        }
                        self.go_screen(Screen::Settings);
                    }
                    _ => self.go_screen(Screen::Home),
                }
            }
            NavRoute::SettingsGroup(_) => {
                self.set_scroll_inertia_vy = 0.0;
                if self.set_zone == SettingsZone::Adjust {
                    self.set_zone = SettingsZone::Pane;
                } else {
                    self.close_vehicle_settings_group();
                }
            }
            NavRoute::Settings(_) => {
                self.set_scroll_inertia_vy = 0.0;
                if self.expanded_phone_idx.is_some() {
                    self.collapse_expanded_phone(false);
                    return;
                }
                if self.set_zone == SettingsZone::Adjust {
                    self.set_zone = SettingsZone::Pane;
                    return;
                }
                let _ = self.nav_stack.pop();
                self.go_screen(Screen::Home);
            }
            NavRoute::Maps => {
                if self.map_pack_loaded && self.map_panned {
                    self.recenter_map();
                } else {
                    self.home_idx = HOME_STOP_MAPS;
                    let _ = self.nav_stack.pop();
                    self.go_screen(Screen::Home);
                }
            }
            NavRoute::VehicleWarningDetail(_) => {
                self.warnings_detail_id = None;
                let _ = self.nav_stack.pop();
            }
            NavRoute::VehicleWarningsList => {
                self.warnings_detail_id = None;
                self.vehicle_tab = VehicleTab::Maintenance;
                self.vehicle_zone = VehicleZone::Actions;
                self.vehicle_maint_focus_row = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
                self.vehicle_action_idx = crate::layout::VEHICLE_MAINT_WARNINGS_ROW;
                let _ = self.nav_stack.pop();
            }
            NavRoute::VehicleMaintDetail(_) => {
                if self.vehicle_maint_adjusting {
                    self.vehicle_maint_adjusting = false;
                } else {
                    self.close_vehicle_maint_detail();
                }
            }
            NavRoute::Vehicle(_) => {
                self.home_idx = HOME_STOP_VEHICLE;
                let _ = self.nav_stack.pop();
                self.go_screen(Screen::Home);
            }
            NavRoute::Fm => {
                if self.audio_source == AudioSource::Fm && self.fm_mode == FmMode::FineTune {
                    self.fm_mode = FmMode::Presets;
                } else {
                    let _ = self.nav_stack.pop();
                    self.go_screen(Screen::Home);
                }
            }
            NavRoute::Home => {
                if self.pairing_horizon_open {
                    self.exit_pairing_horizon();
                } else if self.device_horizon_open {
                    self.close_device_horizon(false);
                } else if self.carplay_live {
                    // CarPlay-Primary Spatial Model: Backing out from Native Home returns directly to CarPlay.
                    self.go_screen(Screen::CarPlay);
                } else {
                    self.springs.cam_z.vel -= 1.2;
                }
            }
            NavRoute::CarPlay => {}
        }
    }

    pub(super) fn cmd_back(&mut self) {
        self.navigate_back();
    }

    /// Push `NavRoute::VehicleMaintDetail(svc)` onto `NavStack` and enter the inline drill-down editor.
    pub(crate) fn open_vehicle_maint_detail(&mut self, svc: MaintenanceServiceId) {
        self.vehicle_tab = VehicleTab::Maintenance;
        self.vehicle_zone = VehicleZone::Actions;
        self.vehicle_maint_focus_row = svc.index();
        self.vehicle_action_idx = svc.index();
        self.vehicle_maint_editing = true;
        self.vehicle_maint_edit_row = 0;
        self.vehicle_maint_adjusting = false;
        self.nav_stack.reset_two_under_home(
            NavRoute::Vehicle(VehicleTab::Maintenance),
            NavRoute::VehicleMaintDetail(svc),
        );
    }

    /// Pop `NavRoute::VehicleMaintDetail` back to `NavRoute::Vehicle(VehicleTab::Maintenance)`.
    pub(crate) fn close_vehicle_maint_detail(&mut self) {
        self.vehicle_maint_editing = false;
        self.vehicle_maint_adjusting = false;
        if matches!(self.nav_stack.top(), NavRoute::VehicleMaintDetail(_)) {
            let _ = self.nav_stack.pop();
        }
    }

    /// Switch active `Screen::Vehicle` tab cleanly, popping any open Maintenance or Warnings drill-down first.
    pub(crate) fn select_vehicle_tab(&mut self, tab: VehicleTab) {
        self.vehicle_tab = tab;
        self.vehicle_zone = VehicleZone::Tabs;
        self.vehicle_action_idx = 0;
        self.vehicle_maint_editing = false;
        self.vehicle_maint_adjusting = false;
        self.warnings_detail_id = None;
        self.nav_stack.reset_to(NavRoute::Vehicle(tab));
    }

    pub(super) fn handle_key(&mut self, key: HardKey) {
        match key {
            HardKey::CommanderPush => self.cmd_push(),
            HardKey::Back => self.cmd_back(),
            HardKey::Home => {
                if !self.awake {
                    self.set_awake(true);
                    return;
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
                self.pending_carplay_foreground = false;
                if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
                    self.dismiss_boot_veil_to_home(true);
                    return;
                }
                match self.screen {
                    Screen::CarPlay | Screen::CarPlayStandby => {
                        self.home_idx = HOME_STOP_CARPLAY;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Home => {
                        if self.pairing_horizon_open || self.device_horizon_open {
                            self.stop_pairing_if_active();
                            self.close_device_horizon(false);
                            self.home_idx = HOME_STOP_CARPLAY;
                        } else if self.carplay_live && self.home_idx != HOME_STOP_SETTINGS {
                            self.go_screen(Screen::CarPlay);
                        } else {
                            self.home_idx = HOME_STOP_CARPLAY;
                        }
                    }
                    Screen::Fm => {
                        self.home_idx = HOME_STOP_FM;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Maps => {
                        self.home_idx = HOME_STOP_MAPS;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Vehicle => {
                        self.home_idx = HOME_STOP_VEHICLE;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Settings => {
                        self.home_idx = HOME_STOP_SETTINGS;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Reverse => {}
                }
            }
            HardKey::Nav => {
                if !self.awake {
                    self.set_awake(true);
                }
                if self.screen == Screen::Reverse && self.hw_reverse_engaged {
                    return;
                }
                if self.is_lifecycle_op_blocking_input() {
                    return;
                }
                if self.confirm.is_some() {
                    let was_critical =
                        matches!(self.confirm, Some(ConfirmKind::CriticalWarning { .. }));
                    self.cancel_confirm();
                    if was_critical || self.confirm.is_some() {
                        return;
                    }
                }
                self.dismiss_boot_veil_to_home(true);
                self.disarm_boot_auto_launch();
                let native_tbt_active = matches!(
                    self.map_guidance_state,
                    MapGuidanceUiState::Navigating | MapGuidanceUiState::OffRoute
                );
                if self.carplay_live && !native_tbt_active {
                    if self.screen != Screen::CarPlay && self.carplay_post_idr_gate {
                        if self.screen == Screen::Reverse {
                            let target = self.prev_screen;
                            self.exit_reverse_to(target);
                        }
                        self.pending_carplay_foreground = true;
                    } else if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::CarPlay);
                    } else {
                        self.go_screen_silent(Screen::CarPlay);
                    }
                    self.push_action(KodoAction::FocusCarPlay {
                        deep_link_maps: true,
                    });
                } else {
                    self.home_idx = HOME_STOP_MAPS;
                    if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::Maps);
                    } else {
                        self.go_screen(Screen::Maps);
                    }
                }
            }
            HardKey::Music => {
                if !self.awake {
                    self.set_awake(true);
                }
                if self.screen == Screen::Reverse && self.hw_reverse_engaged {
                    return;
                }
                if self.is_lifecycle_op_blocking_input() {
                    return;
                }
                if self.confirm.is_some() {
                    let was_critical =
                        matches!(self.confirm, Some(ConfirmKind::CriticalWarning { .. }));
                    self.cancel_confirm();
                    if was_critical || self.confirm.is_some() {
                        return;
                    }
                }
                self.dismiss_boot_veil_to_home(true);
                self.disarm_boot_auto_launch();
                if self.screen == Screen::Fm {
                    let next = match self.audio_source {
                        AudioSource::Fm => AudioSource::Usb,
                        AudioSource::Usb => AudioSource::Fm,
                    };
                    self.set_audio_source(next);
                } else {
                    self.go_screen(Screen::Fm);
                }
            }
            HardKey::Down => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.screen != Screen::Reverse && self.is_lifecycle_op_blocking_input() {
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.step_confirm_focus(1);
                    return;
                }
                if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
                    self.dismiss_boot_veil_to_home(true);
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(0.0, -85.0);
                    }
                } else if self.screen == Screen::Home {
                    if self.device_horizon_open || self.pairing_horizon_open {
                        // Already dropped into Spatial Device / Pairing Horizon
                    } else if self.home_idx == HOME_STOP_CARPLAY {
                        if self.can_down_bump_devices() {
                            // Consistent Mazda Down-Bump grammar: drop smoothly into Spatial Device Horizon!
                            self.open_device_horizon();
                        } else if self.paired_devices.is_empty() {
                            self.start_pairing_horizon(Screen::Home, false);
                        }
                        // 1 phone paired: stay cleanly collapsed (no unnecessary drawer!)
                    } else {
                        self.cmd_rotate(1);
                    }
                } else if self.screen == Screen::Settings && self.set_zone == SettingsZone::Rail {
                    self.disarm_boot_auto_launch();
                    self.set_zone = SettingsZone::Pane;
                    self.set_row_idx = 0;
                    self.set_scroll_idx = 0;
                    self.sync_settings_scroll(false);
                } else if self.screen == Screen::Settings && self.expanded_phone_idx.is_some() {
                    // Stay focused on inline action strip while expanded
                } else if self.screen == Screen::Vehicle {
                    match self.nav_stack.top() {
                        NavRoute::VehicleWarningsList => {
                            self.step_warnings_list(1);
                        }
                        NavRoute::VehicleWarningDetail(_) => {
                            self.step_warning_detail(1);
                        }
                        _ if self.vehicle_zone == VehicleZone::Tabs => {
                            if self.vehicle_tab.action_count() > 0 {
                                self.vehicle_zone = VehicleZone::Actions;
                                self.vehicle_action_idx = match self.vehicle_tab {
                                    VehicleTab::Maintenance => self
                                        .vehicle_maint_focus_row
                                        .min(crate::layout::VEHICLE_MAINT_ROW_COUNT - 1),
                                    _ => 0,
                                };
                            }
                        }
                        _ if !self.vehicle_maint_adjusting => {
                            self.cmd_rotate(1);
                        }
                        _ => {}
                    }
                } else {
                    self.cmd_rotate(1);
                }
            }
            HardKey::Up => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.screen != Screen::Reverse && self.is_lifecycle_op_blocking_input() {
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.step_confirm_focus(-1);
                    return;
                }
                if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
                    self.dismiss_boot_veil_to_home(true);
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(0.0, 85.0);
                    }
                } else if self.screen == Screen::Home && self.pairing_horizon_open {
                    self.exit_pairing_horizon();
                } else if self.screen == Screen::Home && self.device_horizon_open {
                    // Consistent Mazda Up-Bump grammar: lift smoothly back up to Home above Horizon!
                    self.close_device_horizon(false);
                } else if self.screen == Screen::Settings && self.expanded_phone_idx.is_some() {
                    self.collapse_expanded_phone(false);
                } else if self.screen == Screen::Settings
                    && self.active_settings_group().is_none()
                    && self.set_zone == SettingsZone::Pane
                    && self.set_row_idx == 0
                {
                    self.set_zone = SettingsZone::Rail;
                } else if self.screen == Screen::Vehicle {
                    match self.nav_stack.top() {
                        NavRoute::VehicleWarningsList => {
                            self.step_warnings_list(-1);
                        }
                        NavRoute::VehicleWarningDetail(_) => {
                            self.step_warning_detail(-1);
                        }
                        _ if self.vehicle_zone == VehicleZone::Actions => {
                            if self.vehicle_tab == VehicleTab::Maintenance
                                && self.vehicle_maint_editing
                            {
                                if self.vehicle_maint_adjusting {
                                    self.vehicle_maint_adjusting = false;
                                } else if self.vehicle_maint_edit_row == 0 {
                                    self.close_vehicle_maint_detail();
                                } else {
                                    self.vehicle_maint_edit_row -= 1;
                                }
                            } else if self.vehicle_tab == VehicleTab::Maintenance {
                                if self.vehicle_maint_focus_row == 0 {
                                    self.vehicle_zone = VehicleZone::Tabs;
                                } else {
                                    self.vehicle_maint_focus_row -= 1;
                                    self.vehicle_action_idx = self.vehicle_maint_focus_row;
                                }
                            } else if self.vehicle_action_idx == 0 {
                                self.vehicle_zone = VehicleZone::Tabs;
                            } else {
                                self.vehicle_action_idx -= 1;
                            }
                        }
                        _ => {}
                    }
                } else {
                    self.cmd_rotate(-1);
                }
            }
            HardKey::Left => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.screen != Screen::Reverse && self.is_lifecycle_op_blocking_input() {
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.step_confirm_focus(-1);
                    return;
                }
                if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
                    self.dismiss_boot_veil_to_home(true);
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(85.0, 0.0);
                    }
                } else if self.screen == Screen::Settings {
                    if self.active_settings_group().is_some() {
                        if self.set_zone == SettingsZone::Adjust {
                            self.cmd_rotate(-1);
                        }
                    } else {
                        self.step_settings_category(-1);
                    }
                } else if self.screen == Screen::Vehicle {
                    match self.nav_stack.top() {
                        NavRoute::VehicleWarningDetail(_) => self.step_warning_detail(-1),
                        NavRoute::VehicleWarningsList => {}
                        _ => self.step_vehicle_tab(-1),
                    }
                } else {
                    self.cmd_rotate(-1);
                }
            }
            HardKey::Right => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.screen != Screen::Reverse && self.is_lifecycle_op_blocking_input() {
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.step_confirm_focus(1);
                    return;
                }
                if self.boot_veil_phase == BootVeilPhase::Active && self.screen == Screen::Home {
                    self.dismiss_boot_veil_to_home(true);
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(-85.0, 0.0);
                    }
                } else if self.screen == Screen::Settings {
                    if self.active_settings_group().is_some() {
                        if self.set_zone == SettingsZone::Adjust {
                            self.cmd_rotate(1);
                        }
                    } else {
                        self.step_settings_category(1);
                    }
                } else if self.screen == Screen::Vehicle {
                    match self.nav_stack.top() {
                        NavRoute::VehicleWarningDetail(_) => self.step_warning_detail(1),
                        NavRoute::VehicleWarningsList => {}
                        _ => self.step_vehicle_tab(1),
                    }
                } else {
                    self.cmd_rotate(1);
                }
            }
        }
    }

    /// Toggle Economy tab lower chart view (`15-Min Skyline <-> Recent Drives`).
    pub(crate) fn toggle_vehicle_eco_chart_view(&mut self) {
        self.vehicle_eco_chart_view = match self.vehicle_eco_chart_view {
            EconomyChartView::Skyline15Min => EconomyChartView::RecentDrives,
            EconomyChartView::RecentDrives => EconomyChartView::Skyline15Min,
        };
    }

    /// Activate one Concept C Maintenance inline drill-down row (`Toggle`, `Mode`, `Slider`, `Reset`).
    pub(crate) fn activate_maint_edit_row(&mut self, svc: MaintenanceServiceId, row_idx: usize) {
        let (rows, row_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
        if row_count == 0 {
            return;
        }
        let idx = row_idx.min(row_count - 1);
        self.vehicle_maint_edit_row = idx;
        match rows[idx] {
            MaintenanceEditRowKind::ToggleEnabled => {
                let slot = self.vehicle_tel.maint_schedules.slot_mut(svc);
                slot.enabled = !slot.enabled;
                if slot.enabled {
                    let odo = self.vehicle_tel.powertrain.odometer_km;
                    let day = self.vehicle_tel.utc_day;
                    let _ = self
                        .vehicle_tel
                        .maint_schedules
                        .auto_seed_baselines(odo, day);
                }
                let (_, next_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
                self.vehicle_maint_edit_row = self
                    .vehicle_maint_edit_row
                    .min(next_count.saturating_sub(1));
                self.vehicle_maint_adjusting = false;
                self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                    self.vehicle_tel.maint_schedules,
                ));
            }
            MaintenanceEditRowKind::CycleOilMode => {
                if let Some(badge) = self.maintenance_action_disabled_badge() {
                    let msg = match badge {
                        "Ignition Required" => "Switch Ignition to ON to change oil mode",
                        _ => "Shift to Park to change oil mode",
                    };
                    self.set_status_notice_for(msg, 3.0);
                    return;
                }
                let next_flex = !self.vehicle_tel.maint_schedules.oil_flexible;
                self.vehicle_tel.maint_schedules.oil_flexible = next_flex;
                let odo = self.vehicle_tel.powertrain.odometer_km;
                let day = self.vehicle_tel.utc_day;
                let _ = self
                    .vehicle_tel
                    .maint_schedules
                    .auto_seed_baselines(odo, day);
                let (_, next_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
                self.vehicle_maint_edit_row = self
                    .vehicle_maint_edit_row
                    .min(next_count.saturating_sub(1));
                self.vehicle_maint_adjusting = false;
                // Wait for `mzdd` `AckStatus::Ok` before persisting `oil_flexible` into
                // `settings.json` (and roll back cleanly via `OilMonitorModeReverted` on rejection).
                self.push_action(KodoAction::MaintenanceAction(if next_flex {
                    MaintenanceAction::set_oil_monitor_flexible()
                } else {
                    MaintenanceAction::set_oil_monitor_fixed()
                }));
            }
            MaintenanceEditRowKind::DistanceSlider | MaintenanceEditRowKind::TimeSlider => {
                self.vehicle_maint_adjusting = !self.vehicle_maint_adjusting;
            }
            MaintenanceEditRowKind::ResetAction => {
                self.request_maint_service_reset(svc);
            }
        }
    }

    /// Step Concept C Maintenance Distance or Time slider by `delta` detents.
    pub(crate) fn step_maint_slider(
        &mut self,
        svc: MaintenanceServiceId,
        row_kind: MaintenanceEditRowKind,
        delta: i32,
    ) {
        if delta == 0 {
            return;
        }
        let imperial = self.vehicle_tel.is_imperial_units(&self.vehicle_state);
        match row_kind {
            MaintenanceEditRowKind::DistanceSlider => {
                let (min_u, max_u, step_u) =
                    KodoMaintenanceSchedules::distance_slider_bounds(svc, imperial);
                let slot = self.vehicle_tel.maint_schedules.slot_mut(svc);
                let cur_disp = if imperial {
                    ((slot.interval_km as f32 / KM_PER_MILE) / step_u as f32).round() as i32
                        * step_u as i32
                } else {
                    ((slot.interval_km as f32) / step_u as f32).round() as i32 * step_u as i32
                };
                let next_disp =
                    (cur_disp + delta * step_u as i32).clamp(min_u as i32, max_u as i32) as u32;
                let next_km = if imperial {
                    ((next_disp as f32) * KM_PER_MILE).round() as u32
                } else {
                    next_disp
                };
                if next_km != slot.interval_km {
                    slot.interval_km = next_km;
                    self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                        self.vehicle_tel.maint_schedules,
                    ));
                }
            }
            MaintenanceEditRowKind::TimeSlider => {
                let (min_m, max_m, step_m) = KodoMaintenanceSchedules::time_slider_bounds();
                let slot = self.vehicle_tel.maint_schedules.slot_mut(svc);
                let next_m = (i32::from(slot.interval_months) + delta * i32::from(step_m))
                    .clamp(i32::from(min_m), i32::from(max_m)) as u8;
                if next_m != slot.interval_months {
                    slot.interval_months = next_m;
                    self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                        self.vehicle_tel.maint_schedules,
                    ));
                }
            }
            _ => {}
        }
    }

    /// Set Concept C Maintenance Distance or Time slider from a normalized touch position `0..=1`.
    pub(crate) fn set_maint_slider_norm(
        &mut self,
        svc: MaintenanceServiceId,
        row_kind: MaintenanceEditRowKind,
        norm: f32,
    ) {
        let u = norm.clamp(0.0, 1.0);
        let imperial = self.vehicle_tel.is_imperial_units(&self.vehicle_state);
        match row_kind {
            MaintenanceEditRowKind::DistanceSlider => {
                let (min_u, max_u, step_u) =
                    KodoMaintenanceSchedules::distance_slider_bounds(svc, imperial);
                let steps = ((max_u - min_u) / step_u.max(1)) as f32;
                let snapped = min_u + ((u * steps).round() as u32) * step_u;
                let next_km = if imperial {
                    ((snapped as f32) * KM_PER_MILE).round() as u32
                } else {
                    snapped
                };
                let slot = self.vehicle_tel.maint_schedules.slot_mut(svc);
                if next_km != slot.interval_km {
                    slot.interval_km = next_km;
                    self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                        self.vehicle_tel.maint_schedules,
                    ));
                }
            }
            MaintenanceEditRowKind::TimeSlider => {
                let (min_m, max_m, _) = KodoMaintenanceSchedules::time_slider_bounds();
                let next_m = (f32::from(min_m) + u * f32::from(max_m - min_m)).round() as u8;
                let slot = self.vehicle_tel.maint_schedules.slot_mut(svc);
                if next_m != slot.interval_months {
                    slot.interval_months = next_m;
                    self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                        self.vehicle_tel.maint_schedules,
                    ));
                }
            }
            _ => {}
        }
    }

    /// Switch active tab inside `Screen::Vehicle` via Commander Rotate (in `Tabs` zone) or
    /// Left/Right bump, honoring trim-honest `ieloop_equipped()` gating (2-tab vs 3-tab, zero wrap).
    fn step_vehicle_tab(&mut self, delta: i32) {
        if delta == 0 {
            return;
        }
        self.ripple_energy = 1.0;
        self.disarm_boot_auto_launch();
        self.pending_carplay_foreground = false;
        let has_ieloop = self.vehicle_has_ieloop();
        let min_tab = if has_ieloop { 0i32 } else { 1i32 };
        let cur = (self.vehicle_tab.index() as i32).max(min_tab);
        let clamped = (cur + delta).clamp(min_tab, 2) as usize;
        if clamped == self.vehicle_tab.index() {
            self.springs.vehicle_tab_x.vel += (delta as f32) * 320.0;
        } else {
            self.vehicle_tab = VehicleTab::from_index(clamped);
            self.vehicle_action_idx = 0;
            self.vehicle_maint_editing = false;
            self.vehicle_maint_adjusting = false;
            if self.vehicle_tab.action_count() == 0 {
                self.vehicle_zone = VehicleZone::Tabs;
            }
            self.nav_stack.reset_to(NavRoute::Vehicle(self.vehicle_tab));
        }
    }

    /// Switch Settings category tabs via Commander Left/Right bump regardless of scroll position or
    /// `Rail`/`Pane`/`Adjust` zone (clamped at ends, zero wrap-around, auto-exits `Adjust` and
    /// collapses any inline-expanded phone row while preserving `Rail` vs `Pane` browse context).
    fn step_settings_category(&mut self, delta: i32) {
        if self.settings.is_empty() || delta == 0 || self.active_settings_group().is_some() {
            return;
        }
        self.ripple_energy = 1.0;
        self.disarm_boot_auto_launch();
        self.pending_carplay_foreground = false;
        let max_cat = (self.settings.len() - 1) as i32;
        let clamped = ((self.set_cat_idx as i32) + delta).clamp(0, max_cat) as usize;
        if clamped == self.set_cat_idx {
            self.springs.cat_x.vel += (delta as f32) * 320.0;
        } else {
            self.collapse_expanded_phone(true);
            self.set_cat_idx = clamped;
            self.set_row_idx = 0;
            self.set_scroll_idx = 0;
            if self.set_zone == SettingsZone::Adjust {
                self.set_zone = SettingsZone::Pane;
            }
            self.sync_settings_scroll(true);
            self.nav_stack
                .reset_to(NavRoute::Settings(self.current_settings_cat_id()));
        }
    }

    pub(crate) fn stream_volume(&self, stream: AudioStream) -> u8 {
        match stream {
            AudioStream::Music => self.vol_music,
            AudioStream::Nav => self.vol_nav,
            AudioStream::Phone => self.vol_phone,
        }
    }

    pub(crate) fn set_stream_volume(&mut self, stream: AudioStream, level: u8) {
        match stream {
            AudioStream::Music => self.vol_music = level,
            AudioStream::Nav => self.vol_nav = level,
            AudioStream::Phone => self.vol_phone = level,
        }
    }
}
