//! Zero-alloc hardware Commander, Touch, Audio, Maps, and Vehicle HAL input dispatch.

use mzd_protocol::{EEM_VALID_PULSES, IgnitionState, MAINT_VALID_OIL_DTR_ACTIVE, VehicleGear};

use super::{
    AudioStream, BootVeilPhase, CARPLAY_UNBLUR_SECS, ConfirmKind, GeoCoord, HOME_STOP_CARPLAY,
    KodoAction, KodoEngine, KodoInput, MAP_ZOOM_DEFAULT_DRIVING, MAP_ZOOM_DEFAULT_OVERVIEW,
    MAP_ZOOM_MAX, MAP_ZOOM_MIN, MapOrientation, RECENT_DRIVES_MAX, ReverseExitPhase, Screen,
    SettingsZone, StackStr, StandbyMode, VehicleTab, VolHudDisplaySnapshot, VolHudPhase,
};

impl KodoEngine {
    /// Processes a single hardware Commander, Touch, or Car HAL input with zero heap allocations.
    pub fn handle_input(&mut self, input: KodoInput, now_s: f64) {
        // Never swallow early driver interaction or First-IDR CarPlay attach while Frame-0 cold
        // reveal is armed: begin the ~300 ms First Breath reveal immediately (#43).
        if self.cold_boot_reveal_armed
            && matches!(
                input,
                KodoInput::CommanderRotate(_)
                    | KodoInput::KeyPress(_)
                    | KodoInput::Touch { .. }
                    | KodoInput::GoScreen(_)
                    | KodoInput::SspConfirmRequest { .. }
                    | KodoInput::UsbOsBundleChanged(Some(_))
                    | KodoInput::CarPlayConnected(true)
                    | KodoInput::VehicleWarningsUpdated(_)
                    | KodoInput::BodyLightingWipersUpdated(_)
            )
        {
            // Only lift cold-boot reveal on warning events when a Critical warning is actually
            // asserting; non-critical/clear frames keep pure-black Frame 0 untouched.
            let should_reveal = match &input {
                KodoInput::VehicleWarningsUpdated(ev) => {
                    let mut next = self.raw_vehicle_warnings;
                    if ev.valid_mask == 0 {
                        next = mzd_protocol::VehicleWarningsEvent::default();
                    } else {
                        next.merge_from(ev);
                    }
                    let mask = super::warnings::compute_active_warning_mask(
                        &next,
                        &self.raw_safety_adas,
                        &self.raw_body_lighting,
                    );
                    super::warnings::first_unacked_critical(mask, self.critical_acked_mask)
                        .is_some()
                }
                KodoInput::BodyLightingWipersUpdated(ev) => {
                    let mut next = self.raw_body_lighting;
                    if ev.valid_mask == 0 {
                        next = mzd_protocol::BodyLightingWipersEvent::default();
                    } else {
                        next.merge_from(ev);
                    }
                    let mask = super::warnings::compute_active_warning_mask(
                        &self.raw_vehicle_warnings,
                        &self.raw_safety_adas,
                        &next,
                    );
                    super::warnings::first_unacked_critical(mask, self.critical_acked_mask)
                        .is_some()
                }
                _ => true,
            };
            if should_reveal {
                self.begin_cold_boot_reveal();
            }
        }
        match input {
            KodoInput::CommanderRotate(delta) => self.cmd_rotate(delta as i32),
            KodoInput::KeyPress(key) => self.handle_key(key),
            KodoInput::KeyRelease(_) => {}
            KodoInput::ToggleReturnFromCarPlay => self.return_from_carplay_stateful(),
            KodoInput::Touch { kind, x, y } => self.handle_touch(kind, x, y, now_s),
            KodoInput::ReverseChanged { engaged } => self.handle_reverse_changed(engaged),
            KodoInput::IlluminationChanged { day_mode } => {
                let prev_eff = self.effective_day_mode();
                self.day_mode = day_mode;
                let new_eff = self.effective_day_mode();
                if new_eff != prev_eff {
                    self.push_action(KodoAction::SetDayMode(new_eff));
                }
            }
            KodoInput::SteeringAngleDeg(deg) => {
                if deg.is_finite() {
                    self.steer_deg = deg.clamp(-32.0, 32.0);
                    self.has_live_steering = true;
                }
            }
            KodoInput::CameraSignalChanged(live) => {
                self.set_reverse_camera_signal(live, false);
            }
            KodoInput::ReverseCameraSignal { locked, warming_up } => {
                self.set_reverse_camera_signal(locked, warming_up);
            }
            KodoInput::CarPlayConnected(connected) => self.handle_carplay_connected(connected),
            KodoInput::CarPlayDeviceName(name) => {
                if !name.is_empty() {
                    self.carplay_device_name = name;
                    self.rebuild_carplay_settings_rows();
                }
            }
            KodoInput::CarPlayFault(fault) => {
                self.carplay_fault = fault.filter(|s| !s.is_empty());
                if self.carplay_fault.is_some() {
                    self.connecting_hold = None;
                    self.just_paired_hint = false;
                    self.pending_carplay_foreground = false;
                    for d in &mut self.paired_devices {
                        d.connecting = false;
                    }
                    self.rebuild_carplay_settings_rows();
                    if self.boot_veil_phase == BootVeilPhase::Active {
                        self.dismiss_boot_veil_to_home(false);
                    }
                    if self.pairing_horizon_open {
                        // Fail loudly: never strand the driver on a blank Pairing Horizon still
                        // instructing "On phone: Settings › Bluetooth" with zero CTA and zero error!
                        // Exit Pairing Horizon to Home Stop 0 so the amber "CarPlay Unavailable" +
                        // exact fault banner displays immediately (never interrupting FMVSS 111 Reverse).
                        self.pairing_active = false;
                        self.pairing_remaining_s = 0.0;
                        self.pairing_expired = false;
                        self.home_idx = HOME_STOP_CARPLAY;
                        self.close_device_horizon(false);
                        if self.screen != Screen::Reverse && !self.hw_reverse_engaged {
                            self.go_screen_silent(Screen::Home);
                        }
                    }
                    if self.screen == Screen::CarPlayStandby && !self.carplay_live {
                        self.standby_mode = StandbyMode::Fault;
                    }
                }
            }
            KodoInput::SspConfirmRequest {
                device_name,
                passkey,
            } => {
                self.open_confirm(ConfirmKind::SspPasskey {
                    passkey,
                    device_name,
                });
            }
            KodoInput::SspConfirmCleared => {
                if matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                    self.confirm = None;
                    self.sync_critical_warning_modal();
                }
                if matches!(self.paused_confirm, Some(ConfirmKind::SspPasskey { .. })) {
                    self.paused_confirm = None;
                }
            }
            KodoInput::WakeSleep { awake } => self.set_awake(awake),
            KodoInput::ActiveAudioStreamChanged(stream) => {
                let prev = self.active_audio_stream;
                self.active_audio_stream = stream;
                if !self.live_mode {
                    if stream == AudioStream::Phone && prev != AudioStream::Phone {
                        self.call_elapsed_s = Some(0.0);
                    } else if stream != AudioStream::Phone {
                        self.call_elapsed_s = None;
                    }
                }
            }
            KodoInput::ExternalAudioRms(rms) => {
                self.external_audio_rms = rms.map(|v| {
                    if v.is_finite() {
                        v.clamp(0.0, 1.0)
                    } else {
                        0.0
                    }
                });
            }
            KodoInput::ClockSync {
                hour_24,
                minute,
                date_label,
                clock_valid,
                outside_temp_f,
            } => {
                self.frame.clock_hour_24 = hour_24.min(23);
                self.frame.clock_min = minute.min(59);
                self.frame.date_label = date_label;
                self.frame.clock_valid = clock_valid;
                self.frame.outside_temp_f = outside_temp_f;
            }
            KodoInput::SetTone(tone) => {
                self.tone = tone;
            }
            KodoInput::SetAudioSource(src) => {
                self.set_audio_source(src);
            }
            KodoInput::GoScreen(scr) => {
                if scr == Screen::Reverse {
                    self.enter_reverse(false);
                } else if !(self.screen == Screen::Reverse && self.hw_reverse_engaged) {
                    if scr != Screen::Home {
                        self.disarm_boot_auto_launch();
                    }
                    // Host-driven programmatic screen sync (e.g. ModeArbitrator / glctl) MUST NOT
                    // push FocusCarPlay / ReturnFromCarPlay actions back into DaemonSubsystems (P0-4).
                    self.go_screen_silent(scr);
                }
            }
            KodoInput::SetNightScrim(alpha) => {
                if alpha.is_finite() {
                    self.night_scrim_alpha = alpha.clamp(0.0, 1.0);
                }
            }
            KodoInput::CallTimerSync(secs) => {
                self.external_call_secs = secs;
                if secs.is_none() {
                    self.call_elapsed_s = None;
                }
            }
            KodoInput::VolumeUiSync {
                display_stream,
                latched_stream,
                level,
                music_muted,
                show_overlay,
                is_user_mute,
            } => {
                self.apply_volume_ui_sync(
                    display_stream,
                    latched_stream,
                    level,
                    music_muted,
                    show_overlay,
                    is_user_mute,
                );
            }
            KodoInput::MapPackChanged {
                loaded,
                region,
                center_lat,
                center_lon,
            } => {
                let was_loaded = self.map_pack_loaded;
                self.map_pack_loaded = loaded;
                self.map_pack_region = if loaded { region } else { StackStr::new() };
                if loaded {
                    if let Some(c) = GeoCoord::new(center_lat, center_lon) {
                        self.map_pack_center_lat = c.lat_deg;
                        self.map_pack_center_lon = c.lon_deg;
                    }
                    if !was_loaded && !self.map_gps_valid {
                        // Honest No-GPS overview zoom (z=12) centered on real pack bounds
                        self.springs.map_zoom.snap(MAP_ZOOM_DEFAULT_OVERVIEW);
                        self.map_panned = false;
                        self.map_pan_vx_px = 0.0;
                        self.map_pan_vy_px = 0.0;
                    }
                } else {
                    self.map_panned = false;
                    self.map_pan_vx_px = 0.0;
                    self.map_pan_vy_px = 0.0;
                }
            }
            KodoInput::MapGpsFix {
                lat_deg,
                lon_deg,
                heading_deg,
                speed_mps,
            } => {
                if let Some(c) = GeoCoord::new(lat_deg, lon_deg) {
                    let was_valid = self.map_gps_valid;
                    self.map_gps_valid = true;
                    self.map_vehicle_lat = c.lat_deg;
                    self.map_vehicle_lon = c.lon_deg;
                    if heading_deg.is_finite() {
                        self.map_vehicle_heading_deg = heading_deg.rem_euclid(360.0);
                    }
                    if speed_mps.is_finite() {
                        self.map_vehicle_speed_mps = speed_mps.clamp(0.0, 120.0);
                    }
                    if !was_valid {
                        // First GPS lock: glide smoothly into driving zoom (z=15) & vehicle heading
                        self.springs.map_zoom.target = MAP_ZOOM_DEFAULT_DRIVING;
                        if self.map_orientation == MapOrientation::HeadingUp {
                            self.map_heading_smoothed_deg = self.map_vehicle_heading_deg;
                        }
                    }
                }
            }
            KodoInput::MapGpsLost => {
                self.map_gps_valid = false;
                self.map_vehicle_speed_mps = 0.0;
                if !self.map_panned {
                    self.springs.map_zoom.target = MAP_ZOOM_DEFAULT_OVERVIEW;
                }
            }
            KodoInput::MapGuidanceUpdated {
                state,
                maneuver,
                distance_to_maneuver_m,
                remaining_distance_m,
                eta_seconds,
                road_name,
                destination_name,
            } => {
                self.map_guidance_state = state;
                self.map_maneuver = maneuver;
                self.map_distance_to_maneuver_m = distance_to_maneuver_m;
                self.map_remaining_distance_m = remaining_distance_m;
                self.map_eta_seconds = eta_seconds;
                self.map_road_name = road_name;
                self.map_destination_name = destination_name;
            }
            KodoInput::MapSetZoom(z) => {
                if z.is_finite() {
                    self.springs.map_zoom.target = z.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
                }
            }
            KodoInput::MapSetOrientation(orient) => {
                self.map_orientation = orient;
            }
            KodoInput::MapRecenter => {
                self.recenter_map();
            }
            KodoInput::VehicleCapabilitiesUpdated(state) => {
                self.apply_vehicle_capabilities(state);
            }
            KodoInput::FocusSettingsCategory(cat_id) => {
                if !(self.screen == Screen::Reverse && self.hw_reverse_engaged)
                    && let Some(idx) = self.category_index(cat_id)
                {
                    self.set_cat_idx = idx;
                    self.set_row_idx = 0;
                    self.set_scroll_idx = 0;
                    self.set_zone = SettingsZone::Rail;
                    if self.screen == Screen::Settings
                        || matches!(
                            self.nav_stack.top(),
                            super::NavRoute::Settings(_) | super::NavRoute::SettingsGroup(_)
                        )
                    {
                        self.nav_stack.reset_to(super::NavRoute::Settings(cat_id));
                    }
                    self.sync_settings_scroll(true);
                }
            }
            KodoInput::SystemLifecycleUpdated(state) => {
                self.set_system_lifecycle(state);
            }
            KodoInput::UsbOsBundleChanged(bundle) => {
                self.set_usb_os_bundle(bundle);
            }
            KodoInput::VehicleSpeedChanged(speed_kph_x10) => {
                self.set_vehicle_speed_kph_x10(speed_kph_x10);
            }
            KodoInput::CarPlayVideoReady(ready) => {
                let prev = self.carplay_video_ready;
                self.carplay_video_ready = ready;
                if ready && !prev {
                    if self.pending_carplay_foreground {
                        self.pending_carplay_foreground = false;
                        if self.carplay_live
                            && self.awake
                            && self.screen != Screen::Reverse
                            && !self.hw_reverse_engaged
                            && !self.pairing_active
                            && self.confirm.is_none()
                            && !self.is_lifecycle_op_blocking_input()
                        {
                            self.stop_pairing_if_active();
                            self.close_device_horizon(false);
                            self.go_screen_silent(Screen::CarPlay);
                        }
                    } else if self.screen == Screen::CarPlay
                        && self.reverse_exit_phase == ReverseExitPhase::Idle
                    {
                        self.cp_unblur_elapsed_s = 0.0;
                    } else if self.reverse_exit_phase == ReverseExitPhase::HoldingCarPlay {
                        self.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    }
                } else if !ready && self.screen == Screen::CarPlay {
                    // Keep blur ready if video drops before unblur completes.
                    if self.cp_unblur_elapsed_s < CARPLAY_UNBLUR_SECS {
                        self.cp_unblur_elapsed_s = 0.0;
                    }
                }
            }
            KodoInput::RightEdgeLuma(luma) => {
                self.right_edge_luma = luma;
                self.update_vol_pearl_target();
            }
            KodoInput::EnergyEconomyUpdated(ev) => {
                let was_ieloop = self.vehicle_tel.ieloop_equipped();
                if (ev.valid_mask & EEM_VALID_PULSES) != 0 {
                    match self.vehicle_tel.trip_start_odo_pulse {
                        None => self.vehicle_tel.trip_start_odo_pulse = Some(ev.odo_pulse_total),
                        Some(start) if ev.odo_pulse_total < start => {
                            self.vehicle_tel.trip_start_odo_pulse = Some(ev.odo_pulse_total);
                        }
                        _ => {}
                    }
                    match self.vehicle_tel.trip_start_fuel_pulse {
                        None => self.vehicle_tel.trip_start_fuel_pulse = Some(ev.fuel_pulse_total),
                        Some(start) if ev.fuel_pulse_total < start => {
                            self.vehicle_tel.trip_start_fuel_pulse = Some(ev.fuel_pulse_total);
                        }
                        _ => {}
                    }
                }
                self.vehicle_tel.skyline.ingest_pulses(&ev);
                self.vehicle_tel.eco = ev;
                let now_ieloop = self.vehicle_tel.ieloop_equipped();
                let in_vehicle = self.screen == Screen::Vehicle
                    || matches!(
                        self.nav_stack.top(),
                        super::NavRoute::Vehicle(_)
                            | super::NavRoute::VehicleMaintDetail(_)
                            | super::NavRoute::VehicleWarningsList
                            | super::NavRoute::VehicleWarningDetail(_)
                    );
                if now_ieloop && !was_ieloop && !in_vehicle {
                    self.vehicle_tab = VehicleTab::IEloop;
                }
                self.ensure_valid_vehicle_tab(!in_vehicle);
            }
            KodoInput::MaintenanceUpdated(ev) => {
                self.vehicle_tel.maint = ev;
                if (ev.valid_mask & MAINT_VALID_OIL_DTR_ACTIVE) != 0 {
                    self.vehicle_tel.maint_schedules.oil_flexible =
                        ev.oil_deterioration_active != 0;
                }
            }
            KodoInput::PowertrainUpdated(pt) => {
                self.vehicle_tel.powertrain.merge_from(&pt);
                if let Some(raw_fuel) = pt.fuel_level_raw {
                    self.vehicle_tel.ingest_fuel_level_raw(raw_fuel);
                }
                let odo = self.vehicle_tel.powertrain.odometer_km;
                let day = self.vehicle_tel.utc_day;
                if self
                    .vehicle_tel
                    .maint_schedules
                    .auto_seed_baselines(odo, day)
                {
                    self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                        self.vehicle_tel.maint_schedules,
                    ));
                }
            }
            KodoInput::BatteryVoltageUpdated(mv) => {
                self.vehicle_tel.battery_mv = mv;
            }
            KodoInput::UtcDayUpdated(day) => {
                self.vehicle_tel.utc_day = day;
                let odo = self.vehicle_tel.powertrain.odometer_km;
                if self
                    .vehicle_tel
                    .maint_schedules
                    .auto_seed_baselines(odo, day)
                {
                    self.push_action(KodoAction::MaintenanceSchedulesUpdated(
                        self.vehicle_tel.maint_schedules,
                    ));
                }
            }
            KodoInput::RecentDrivesLoaded { entries, len } => {
                let n = len.min(RECENT_DRIVES_MAX);
                self.vehicle_tel.recent_drives.set_from_slice(&entries[..n]);
            }
            KodoInput::MaintenanceSchedulesLoaded(mut sched) => {
                sched.sanitize();
                self.vehicle_tel.maint_schedules = sched;
            }
            KodoInput::MaintenanceResetConfirmed => {
                self.vehicle_maint_reset_wave = 1.0;
            }
            KodoInput::OilMonitorModeReverted(prev_flexible) => {
                self.vehicle_tel.maint_schedules.oil_flexible = prev_flexible;
                let svc =
                    super::vehicle::MaintenanceServiceId::from_index(self.vehicle_maint_focus_row);
                let (_, next_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
                self.vehicle_maint_edit_row = self
                    .vehicle_maint_edit_row
                    .min(next_count.saturating_sub(1));
                self.vehicle_maint_adjusting = false;
            }
            KodoInput::VehicleMotionUpdated {
                speed_kph_x10,
                gear,
                parking_brake,
            } => {
                self.vehicle_tel.speed_kph_x10 = speed_kph_x10;
                self.vehicle_tel.gear = gear;
                self.vehicle_tel.parking_brake = parking_brake;
                self.lifecycle.speed_kph_x10 = speed_kph_x10;
                self.lifecycle.vehicle_parked = speed_kph_x10 == 0
                    && !matches!(
                        gear,
                        VehicleGear::Drive | VehicleGear::Low | VehicleGear::Reverse
                    );
                if self.is_vehicle_unparked_for_interlock() {
                    self.vehicle_maint_adjusting = false;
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
                    // If driver was mid-Adjust on a parked-only Vehicle setting and shifted into
                    // Drive or rolled forward, exit Adjust cleanly!
                    if self.screen == Screen::Settings
                        && self.set_zone == SettingsZone::Adjust
                        && let Some(row) = self.active_settings_rows().get(self.set_row_idx)
                        && self.setting_row_disabled_badge(row.id).is_some()
                    {
                        self.set_zone = SettingsZone::Pane;
                    }
                } else {
                    self.maybe_present_usb_os_bundle_prompt();
                }
            }
            KodoInput::IgnitionStateChanged(ignition) => {
                let prev_ig = self.vehicle_tel.ignition;
                self.vehicle_tel.ignition = ignition;
                if ignition != IgnitionState::Run {
                    self.vehicle_maint_adjusting = false;
                    if matches!(self.confirm, Some(ConfirmKind::MaintenanceReset { .. })) {
                        self.confirm = None;
                    }
                    if matches!(
                        self.paused_confirm,
                        Some(ConfirmKind::MaintenanceReset { .. })
                    ) {
                        self.paused_confirm = None;
                    }
                }
                if ignition == IgnitionState::Run {
                    self.ignition_run_observed = true;
                    if self.critical_ack_reset_on_next_run {
                        self.critical_ack_reset_on_next_run = false;
                        self.critical_acked_mask = 0;
                        self.sync_critical_warning_modal();
                    }
                } else if prev_ig == IgnitionState::Run
                    && matches!(ignition, IgnitionState::Off | IgnitionState::Acc)
                    && self.ignition_run_observed
                {
                    // Defer clearing the critical-warning acknowledgment set until the next
                    // `IgnitionState::Run` so engine shutdown (`Run -> Off` or `Run -> Acc -> Off`)
                    // never spuriously re-pops already-acknowledged telltales, cranking
                    // (`Run -> Start -> Run`) never re-alerts, and initial ACC-only boot never
                    // double-alerts on first start, while `Run -> Off -> Run`,
                    // `Run -> Acc -> Off -> Run`, and `Run -> Acc -> Run` all reset cleanly.
                    self.critical_ack_reset_on_next_run = true;
                }
                if ignition != IgnitionState::Run
                    && self.screen == Screen::Settings
                    && self.set_zone == SettingsZone::Adjust
                    && let Some(row) = self.active_settings_rows().get(self.set_row_idx)
                    && self.setting_row_disabled_badge(row.id).is_some()
                {
                    self.set_zone = SettingsZone::Pane;
                }
            }
            KodoInput::SetCarPlayPostIdrGate(active) => {
                self.carplay_post_idr_gate = active;
            }
            KodoInput::VehicleWarningsUpdated(ev) => {
                self.apply_vehicle_warnings(ev);
            }
            KodoInput::SafetyAdasUpdated(ev) => {
                self.apply_safety_adas(ev);
            }
            KodoInput::BodyLightingWipersUpdated(ev) => {
                self.apply_body_lighting_wipers(ev);
            }
            KodoInput::ClearVehicleWarnings => {
                self.clear_vehicle_warnings();
            }
        }

        // Keep discrete & immediate fields (especially 0ms Reverse rev_w and 1:1 touch drag) live right away.
        self.sync_frame_immediate();
    }

    /// Apply a semantic, L1-deglitched `VolumeUiEvent` from `mzdd` (`EvtVolumeUi`, Fork C).
    ///
    /// Honors BOTH `display_stream` and `latched_stream` explicitly:
    /// - Always updates `self.music_muted` and `self.active_audio_stream = latched_stream`.
    /// - When the HUD is already open and latched on `Nav`/`Phone` and a Music-only `UserMute`
    ///   arrives (`is_user_mute && latched_stream != display_stream`), updates `self.music_muted`
    ///   (rendering the subtle muted-speaker badge) and refreshes the hold timer WITHOUT jumping
    ///   the open slider away from `latched_stream`.
    /// - When `show_overlay == false` (boot settle / `0x019b` double-burst / silent sync), updates
    ///   the background cache and snaps hidden springs with ZERO overlay popup.
    fn apply_volume_ui_sync(
        &mut self,
        display_stream: AudioStream,
        latched_stream: AudioStream,
        level: u8,
        music_muted: bool,
        show_overlay: bool,
        is_user_mute: bool,
    ) {
        let clamped = level.min(40);
        let prev_music_muted = self.music_muted;
        let prev_hud_stream = self.current_vol_hud_stream();
        let prev_level =
            if display_stream == AudioStream::Music && prev_music_muted && self.vol_music == 0 {
                self.vol_remembered_music
            } else {
                self.stream_volume(display_stream)
            };
        let prev_muted =
            display_stream == AudioStream::Music && (prev_music_muted || self.vol_music == 0);
        let was_hidden = self.vol_phase == VolHudPhase::Hidden;

        self.music_muted = music_muted;
        self.active_audio_stream = latched_stream;
        match display_stream {
            AudioStream::Music => {
                self.vol_music = clamped;
                if clamped > 0 || !music_muted {
                    self.vol_remembered_music = clamped;
                }
            }
            AudioStream::Nav => self.vol_nav = clamped,
            AudioStream::Phone => self.vol_phone = clamped,
        }

        let target_norm = self.current_vol_remembered_norm(display_stream);
        let now_muted =
            display_stream == AudioStream::Music && (self.music_muted || self.vol_music == 0);

        if show_overlay {
            if !was_hidden
                && is_user_mute
                && latched_stream != display_stream
                && prev_hud_stream == latched_stream
            {
                // Nav/Phone HUD is open and latched; keep slider locked on `latched_stream`
                // while `self.music_muted` updates the muted-music badge cleanly!
                self.vol_hud_stream = Some(latched_stream);
                self.latched_vol_stream = Some(latched_stream);
                self.wake_vol_hud(0, false);
                return;
            }

            let stream_changed = !was_hidden && prev_hud_stream != display_stream;
            self.vol_hud_stream = Some(display_stream);
            self.latched_vol_stream = Some(latched_stream);
            self.vol_hud_display = Some(VolHudDisplaySnapshot {
                level: if now_muted { 0 } else { clamped },
                remembered_norm: target_norm,
                muted: now_muted,
            });
            if was_hidden || stream_changed {
                let start_norm = if stream_changed
                    || is_user_mute
                    || (clamped as i32 - prev_level as i32).abs() > 3
                {
                    target_norm
                } else {
                    (prev_level.min(40) as f32) / 40.0
                };
                self.springs.vol_norm.snap(start_norm);
                self.springs
                    .vol_mute_s
                    .snap(if prev_muted { 1.0 } else { 0.0 });
            }
            let dir = if now_muted != prev_muted {
                if now_muted { -1 } else { 1 }
            } else if clamped >= prev_level {
                1
            } else {
                -1
            };
            self.springs.vol_norm.target = target_norm;
            self.springs.vol_mute_s.target = if now_muted { 1.0 } else { 0.0 };
            self.wake_vol_hud(dir, now_muted);
        } else if was_hidden {
            let cur_stream = self.current_vol_hud_stream();
            if cur_stream == display_stream {
                self.springs.vol_norm.snap(target_norm);
                self.springs
                    .vol_mute_s
                    .snap(if now_muted { 1.0 } else { 0.0 });
            } else if cur_stream == latched_stream {
                let latched_norm = self.current_vol_remembered_norm(latched_stream);
                let latched_muted = latched_stream == AudioStream::Music
                    && (self.music_muted || self.vol_music == 0);
                self.springs.vol_norm.snap(latched_norm);
                self.springs
                    .vol_mute_s
                    .snap(if latched_muted { 1.0 } else { 0.0 });
            }
        }
    }
}
