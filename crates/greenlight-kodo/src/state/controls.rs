//! Commander rotary knob, hard-key routing, and audio stream volume controls.

use super::{
    AudioSource, AudioStream, BootVeilPhase, FM_PRESETS, FmMode, HOME_ITEMS, HOME_STOP_CARPLAY,
    HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS, HOME_STOP_VEHICLE, HardKey, KodoAction,
    KodoEngine, LifecycleOpState, MapGuidanceUiState, PAIRING_WINDOW_SECS, SET_ROW_PITCH,
    SET_ROW_TOP, Screen, SettingKind, SettingsRowAction, SettingsZone, StandbyMode, VehicleTab,
    VehicleZone,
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
                match self.vehicle_zone {
                    VehicleZone::Tabs => {
                        self.step_vehicle_tab(delta);
                    }
                    VehicleZone::Actions => {
                        let count = self.vehicle_tab.action_count();
                        if count == 0 {
                            self.vehicle_zone = VehicleZone::Tabs;
                        } else {
                            let max_a = (count - 1) as i32;
                            self.vehicle_action_idx =
                                ((self.vehicle_action_idx as i32) + delta).clamp(0, max_a) as usize;
                        }
                    }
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
                        }
                    }
                    SettingsZone::Pane => {
                        if self.expanded_phone_idx.is_some() {
                            self.ripple_energy = 1.0;
                            self.phone_inline_action =
                                ((self.phone_inline_action as i32) + delta).clamp(0, 1) as usize;
                            return;
                        }
                        let row_len = self.settings[self.set_cat_idx].rows.len();
                        if row_len == 0 {
                            return;
                        }
                        self.ripple_energy = 1.0;
                        let max_row = (row_len - 1) as i32;
                        let clamped =
                            ((self.set_row_idx as i32) + delta).clamp(0, max_row) as usize;
                        if clamped == self.set_row_idx {
                            let cur_row_y = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH
                                - self.springs.set_scroll_y.v;
                            let target_row_y = SET_ROW_TOP
                                + (self.set_row_idx as f32) * SET_ROW_PITCH
                                - self.springs.set_scroll_y.target;
                            let visible_band = (SET_ROW_TOP - 28.0)..=444.0;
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
                        let cat_i = self.set_cat_idx;
                        let row_i = self.set_row_idx;
                        let kind = self.settings[cat_i].rows[row_i].kind;
                        match kind {
                            SettingKind::Slider {
                                val,
                                step,
                                min,
                                max,
                                ..
                            } => {
                                self.ripple_energy = 1.0;
                                let new_val = (val + delta * step).clamp(min, max);
                                self.set_setting_slider(cat_i, row_i, new_val);
                            }
                            SettingKind::Cycle { options, idx } => {
                                self.ripple_energy = 1.0;
                                let len = options.len() as i32;
                                let new_idx = ((idx as i32) + delta).rem_euclid(len) as usize;
                                self.set_setting_cycle(cat_i, row_i, new_idx);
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
                match self.vehicle_zone {
                    VehicleZone::Tabs => {
                        if self.vehicle_tab.action_count() > 0 {
                            self.vehicle_zone = VehicleZone::Actions;
                            self.vehicle_action_idx = 0;
                        }
                    }
                    VehicleZone::Actions => {
                        self.request_vehicle_reset(self.vehicle_tab, self.vehicle_action_idx);
                    }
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
                        let cur_row_y = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH
                            - self.springs.set_scroll_y.v;
                        let target_row_y = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH
                            - self.springs.set_scroll_y.target;
                        let visible_band = (SET_ROW_TOP - 28.0)..=444.0;
                        // If the driver touch-scrolled the highlighted row off-screen (and no scroll
                        // animation is already bringing it back), Commander Push brings it into view
                        // rather than blindly toggling an invisible setting!
                        if !visible_band.contains(&cur_row_y)
                            && !visible_band.contains(&target_row_y)
                        {
                            self.sync_settings_scroll(false);
                            return;
                        }
                        let cat_i = self.set_cat_idx;
                        let row_i = self.set_row_idx;
                        let row = self.settings[cat_i].rows[row_i];
                        match row.kind {
                            SettingKind::Toggle { on } => {
                                self.set_setting_toggle(cat_i, row_i, !on);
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

    pub(super) fn cmd_back(&mut self) {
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
        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::Pairing {
                    self.exit_pairing_screen();
                    return;
                }
                if self.standby_mode == StandbyMode::DeviceList && self.cancel_connecting_device() {
                    return;
                }
                self.stop_pairing_if_active();
                self.go_screen(Screen::Home);
            }
            Screen::Settings => {
                self.set_scroll_inertia_vy = 0.0;
                if self.expanded_phone_idx.is_some() {
                    self.collapse_expanded_phone(false);
                    return;
                }
                match self.set_zone {
                    SettingsZone::Adjust => self.set_zone = SettingsZone::Pane,
                    SettingsZone::Pane => self.set_zone = SettingsZone::Rail,
                    SettingsZone::Rail => self.go_screen(Screen::Home),
                }
            }
            Screen::Maps => {
                if self.map_pack_loaded && self.map_panned {
                    self.recenter_map();
                } else {
                    self.home_idx = HOME_STOP_MAPS;
                    self.go_screen(Screen::Home);
                }
            }
            Screen::Vehicle => match self.vehicle_zone {
                VehicleZone::Actions => self.vehicle_zone = VehicleZone::Tabs,
                VehicleZone::Tabs => {
                    self.home_idx = HOME_STOP_VEHICLE;
                    self.go_screen(Screen::Home);
                }
            },
            Screen::Fm => {
                if self.audio_source == AudioSource::Fm && self.fm_mode == FmMode::FineTune {
                    self.fm_mode = FmMode::Presets;
                } else {
                    self.go_screen(Screen::Home);
                }
            }
            Screen::Home => {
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
            Screen::CarPlay => {}
        }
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
                    self.cancel_confirm();
                }
                self.dismiss_boot_veil_to_home(true);
                self.disarm_boot_auto_launch();
                let native_tbt_active = matches!(
                    self.map_guidance_state,
                    MapGuidanceUiState::Navigating | MapGuidanceUiState::OffRoute
                );
                if self.carplay_live && !native_tbt_active {
                    if self.screen == Screen::Reverse {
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
                    self.cancel_confirm();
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
                    if self.vehicle_zone == VehicleZone::Tabs {
                        if self.vehicle_tab.action_count() > 0 {
                            self.vehicle_zone = VehicleZone::Actions;
                            self.vehicle_action_idx = 0;
                        }
                    } else {
                        self.cmd_rotate(1);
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
                    && self.set_zone == SettingsZone::Pane
                    && self.set_row_idx == 0
                {
                    self.set_zone = SettingsZone::Rail;
                } else if self.screen == Screen::Vehicle {
                    if self.vehicle_zone == VehicleZone::Actions {
                        if self.vehicle_action_idx == 0 {
                            self.vehicle_zone = VehicleZone::Tabs;
                        } else {
                            self.vehicle_action_idx -= 1;
                        }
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
                    self.step_settings_category(-1);
                } else if self.screen == Screen::Vehicle {
                    self.step_vehicle_tab(-1);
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
                    self.step_settings_category(1);
                } else if self.screen == Screen::Vehicle {
                    self.step_vehicle_tab(1);
                } else {
                    self.cmd_rotate(1);
                }
            }
        }
    }

    /// Switch active tab inside `Screen::Vehicle` (`i-ELOOP` / `Economy` / `Maintenance`) via
    /// Commander Rotate (in `Tabs` zone) or Left/Right bump (clamped `0..=2`, zero wrap-around).
    fn step_vehicle_tab(&mut self, delta: i32) {
        if delta == 0 {
            return;
        }
        self.ripple_energy = 1.0;
        self.disarm_boot_auto_launch();
        self.pending_carplay_foreground = false;
        let cur = self.vehicle_tab.index() as i32;
        let clamped = (cur + delta).clamp(0, 2) as usize;
        if clamped == self.vehicle_tab.index() {
            self.springs.vehicle_tab_x.vel += (delta as f32) * 320.0;
        } else {
            self.vehicle_tab = VehicleTab::from_index(clamped);
            self.vehicle_action_idx = 0;
            if self.vehicle_tab.action_count() == 0 {
                self.vehicle_zone = VehicleZone::Tabs;
            }
        }
    }

    /// Switch Settings category tabs via Commander Left/Right bump regardless of scroll position or
    /// `Rail`/`Pane`/`Adjust` zone (clamped at ends, zero wrap-around, auto-exits `Adjust` and
    /// collapses any inline-expanded phone row while preserving `Rail` vs `Pane` browse context).
    fn step_settings_category(&mut self, delta: i32) {
        if self.settings.is_empty() || delta == 0 {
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
