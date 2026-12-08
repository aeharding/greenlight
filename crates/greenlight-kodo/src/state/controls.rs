//! Commander rotary knob, hard-key routing, and audio stream volume controls.

use super::{
    AudioSource, AudioStream, FmMode, HardKey, KodoAction, KodoEngine, MapGuidanceUiState, Screen,
    SettingKind, SettingsRowAction, SettingsZone, StandbyMode, VolHudPhase, FM_PRESETS, HOME_ITEMS,
    HOME_STOP_CARPLAY, HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS, PAIRING_WINDOW_SECS,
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
        self.ripple_energy = 1.0;

        // FMVSS 111: Reverse ALWAYS handles input before any overlay!
        if self.screen == Screen::Reverse {
            if !self.hw_reverse_engaged {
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
            self.abort_uninstall_hold(false);
            self.confirm_focus_right = delta > 0;
            return;
        }

        match self.screen {
            Screen::Reverse | Screen::CarPlay => {}
            Screen::Home => {
                if self.pairing_horizon_open {
                    return;
                }
                if self.device_horizon_open {
                    self.disarm_boot_auto_launch();
                    let max_idx = self.paired_devices.len() as i32; // includes "Pair Phone" stop
                    let next = (self.dev_idx as i32) + delta;
                    if next < 0 || next > max_idx {
                        self.springs.dev_pos_s.vel += (delta as f32) * 2.2;
                    } else {
                        self.dev_idx = next as usize;
                    }
                    return;
                }
                let next = (self.home_idx as i32) + delta;
                if next < 0 || next >= HOME_ITEMS.len() as i32 {
                    self.springs.home_scroll.vel += (delta as f32) * 2.4;
                    self.springs.dot_lead.vel += (delta as f32) * 3.2;
                } else {
                    self.home_idx = next as usize;
                    if self.home_idx != 0 {
                        self.disarm_boot_auto_launch();
                    }
                }
            }
            Screen::Maps => {
                if self.map_pack_loaded {
                    self.nudge_map_zoom(delta as f32);
                }
            }
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::DeviceList {
                    let row_len = (self.paired_devices.len() + 1) as i32; // paired phones + "Pair New iPhone"
                    let next = (self.standby_row_idx as i32) + delta;
                    if next < 0 || next >= row_len {
                        self.springs.standby_row_y.vel += (delta as f32) * 145.0;
                    } else {
                        self.standby_row_idx = next as usize;
                    }
                }
            }
            Screen::Settings => {
                self.disarm_boot_auto_launch();
                match self.set_zone {
                    SettingsZone::Rail => {
                        let next_cat = (self.set_cat_idx as i32) + delta;
                        if next_cat < 0 || next_cat >= self.settings.len() as i32 {
                            self.springs.cat_x.vel += (delta as f32) * 320.0;
                        } else {
                            self.collapse_expanded_phone(true);
                            self.set_cat_idx = next_cat as usize;
                            self.set_row_idx = 0;
                            self.set_scroll_idx = 0;
                            self.sync_settings_scroll(true);
                        }
                    }
                    SettingsZone::Pane => {
                        if self.expanded_phone_idx.is_some() {
                            self.phone_inline_action =
                                ((self.phone_inline_action as i32) + delta).clamp(0, 1) as usize;
                            return;
                        }
                        let row_len = self.settings[self.set_cat_idx].rows.len() as i32;
                        let next_row = (self.set_row_idx as i32) + delta;
                        if next_row < 0 || next_row >= row_len {
                            self.springs.set_scroll_y.vel += (delta as f32) * 145.0;
                        } else {
                            self.set_row_idx = next_row as usize;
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
                                let new_val = (val + delta * step).clamp(min, max);
                                self.set_setting_slider(cat_i, row_i, new_val);
                            }
                            SettingKind::Cycle { options, idx } => {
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
                if self.audio_source == AudioSource::Usb {
                    if !self.usb_tracks.is_empty() {
                        let len = self.usb_tracks.len() as i32;
                        self.usb_idx = ((self.usb_idx as i32) + delta).rem_euclid(len) as usize;
                        self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
                    }
                } else if self.fm_mode == FmMode::Presets {
                    let len = FM_PRESETS.len() as i32;
                    self.preset_idx = ((self.preset_idx as i32) + delta).rem_euclid(len) as usize;
                    self.set_tuned_freq(FM_PRESETS[self.preset_idx].freq);
                } else {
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
        self.ripple_energy = 1.0;

        if self.screen == Screen::Reverse {
            return;
        }

        if self.is_lifecycle_op_blocking_input() {
            self.try_dismiss_lifecycle_failure();
            return;
        }

        if self.confirm.is_some() {
            self.confirm_focused_overlay();
            return;
        }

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
                    } else {
                        let dev = self.paired_devices[self.dev_idx];
                        if dev.connected && self.carplay_live {
                            self.close_device_horizon(false);
                            self.go_screen(Screen::CarPlay);
                        } else if dev.connecting {
                            self.cancel_connecting_device();
                        } else {
                            // 1-step seamless phone switch (daemon tears down any active other phone)
                            self.initiate_connect_device(self.dev_idx, true);
                        }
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
                            if self.paired_devices[idx].connecting {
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
                        if self.paired_devices[row_i].connecting {
                            self.cancel_connecting_device();
                        } else if self.paired_devices[row_i].connected && self.carplay_live {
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
            Screen::Settings => match self.set_zone {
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
                    let cat_i = self.set_cat_idx;
                    let row_i = self.set_row_idx;
                    match self.settings[cat_i].rows[row_i].kind {
                        SettingKind::Toggle { on } => {
                            self.set_setting_toggle(cat_i, row_i, !on);
                        }
                        SettingKind::Slider { .. } | SettingKind::Cycle { .. } => {
                            self.set_zone = SettingsZone::Adjust;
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
            },
            Screen::Fm => {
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
                        } else if self.carplay_live {
                            self.go_screen(Screen::CarPlay);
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
                self.disarm_boot_auto_launch();
                let native_tbt_active = matches!(
                    self.map_guidance_state,
                    MapGuidanceUiState::Navigating | MapGuidanceUiState::OffRoute
                );
                if self.carplay_live && !native_tbt_active {
                    if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::CarPlay);
                    } else {
                        self.screen = Screen::CarPlay;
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
            HardKey::Mute => {
                if !self.awake {
                    return;
                }
                // Drive #10 continuous latch + Stock Mazda Music-only Mute:
                // 1. Only Music can be muted/unmuted (never Nav or Phone).
                // 2. Music can be muted/unmuted at ANY point (even while Nav/Phone is latched).
                // 3. When the Volume HUD is ALREADY open & latched on Nav/Phone, keep the slider
                //    continuously locked on Nav/Phone (resetting its hold timer and never jumping
                //    to Music!) while updating `music_muted` honestly (subtle muted-speaker badge).
                // 4. When opened from Hidden, show Music mute honestly WITHOUT latching Music so a
                //    volume turn right after Mute still latches any active Nav/Phone stream!
                let was_hidden = self.vol_phase == VolHudPhase::Hidden;
                let prev_muted = self.music_muted || self.vol_music == 0;
                self.music_muted = !self.music_muted;
                if self.vol_music > 0 {
                    self.vol_remembered_music = self.vol_music;
                } else if !self.music_muted && self.vol_remembered_music > 0 {
                    // If external hardware reported level=0 while muted, unmuting restores the
                    // remembered listening level instead of staying stuck muted at 0!
                    self.vol_music = self.vol_remembered_music;
                }
                let locked_non_music = !was_hidden
                    && matches!(
                        self.latched_vol_stream,
                        Some(AudioStream::Nav | AudioStream::Phone)
                    );
                if locked_non_music {
                    self.wake_vol_hud(0, false);
                } else {
                    let prev_hud_stream = self.current_vol_hud_stream();
                    let stream_changed = !was_hidden && prev_hud_stream != AudioStream::Music;
                    self.vol_hud_stream = Some(AudioStream::Music);
                    let target_norm = self.current_vol_remembered_norm(AudioStream::Music);
                    let now_muted = self.music_muted || self.vol_music == 0;
                    self.vol_hud_display = Some(super::VolHudDisplaySnapshot {
                        level: if now_muted { 0 } else { self.vol_music },
                        remembered_norm: target_norm,
                        muted: now_muted,
                    });
                    if was_hidden || stream_changed {
                        self.springs.vol_norm.snap(target_norm);
                        self.springs.vol_mute_s.snap(if prev_muted { 1.0 } else { 0.0 });
                    }
                    self.springs.vol_norm.target = target_norm;
                    self.springs.vol_mute_s.target = if now_muted { 1.0 } else { 0.0 };
                    self.wake_vol_hud(if self.music_muted { -1 } else { 1 }, now_muted);
                }
                self.push_action(KodoAction::SetVolume {
                    stream: AudioStream::Music,
                    level: self.vol_music,
                    muted: self.music_muted,
                });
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
                    self.abort_uninstall_hold(false);
                    self.confirm_focus_right = true;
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
                    self.abort_uninstall_hold(false);
                    self.confirm_focus_right = false;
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
                    self.abort_uninstall_hold(false);
                    self.confirm_focus_right = false;
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(85.0, 0.0);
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
                    self.abort_uninstall_hold(false);
                    self.confirm_focus_right = true;
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(-85.0, 0.0);
                    }
                } else {
                    self.cmd_rotate(1);
                }
            }
        }
    }

    pub(super) fn adjust_volume(&mut self, delta: i32) {
        if !self.awake {
            return;
        }
        let was_hidden = self.vol_phase == VolHudPhase::Hidden;
        let prev_hud_stream = self.current_vol_hud_stream();
        if self.latched_vol_stream.is_none() || was_hidden {
            self.latched_vol_stream = Some(self.active_audio_stream);
        }
        let s = self.latched_vol_stream.unwrap_or(self.active_audio_stream);
        let stream_changed = !was_hidden && prev_hud_stream != s;
        self.vol_hud_stream = Some(s);
        let prev_muted = s == AudioStream::Music && (self.music_muted || self.vol_music == 0);
        let prev_norm = self.current_vol_remembered_norm(s);
        if s == AudioStream::Music && self.music_muted && delta > 0 {
            self.music_muted = false;
        }
        let min_vol: i32 = if s == AudioStream::Music { 0 } else { 4 };
        let cur = self.stream_volume(s) as i32;
        let next = (cur + delta).clamp(min_vol, 40) as u8;
        self.set_stream_volume(s, next);
        if s == AudioStream::Music && (next > 0 || !self.music_muted) {
            self.vol_remembered_music = next;
        }
        let target_norm = self.current_vol_remembered_norm(s);
        let now_muted = s == AudioStream::Music && (self.music_muted || self.vol_music == 0);
        self.vol_hud_display = Some(super::VolHudDisplaySnapshot {
            level: if now_muted { 0 } else { next },
            remembered_norm: target_norm,
            muted: now_muted,
        });
        if was_hidden || stream_changed {
            self.springs.vol_norm.snap(prev_norm);
            self.springs.vol_mute_s.snap(if prev_muted { 1.0 } else { 0.0 });
        }
        self.springs.vol_norm.target = target_norm;
        self.springs.vol_mute_s.target = if now_muted { 1.0 } else { 0.0 };
        self.wake_vol_hud(if delta >= 0 { 1 } else { -1 }, now_muted);
        self.push_action(KodoAction::SetVolume {
            stream: s,
            level: next,
            muted: s == AudioStream::Music && self.music_muted,
        });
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
