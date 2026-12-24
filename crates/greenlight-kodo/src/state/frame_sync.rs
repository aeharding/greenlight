//! Home backdrop weight targets and 0 ms immediate / 60 Hz frame snapshot synchronization.

use greenlight_maps::{GeoCoord, PIXELS_PER_TILE, geo_to_fractional_tile};

use super::data::{HOME_ITEMS, compute_map_scale_bar};
use super::glyph::morph_glyph_into;
use super::pose::ComputedPoses;
use super::{
    BOOT_VEIL_EXIT_SCALE_END, BOOT_VEIL_EXIT_SECS, BootVeilPhase, CARPLAY_ENTER_DISSOLVE_END,
    CARPLAY_UNBLUR_SECS, KodoEngine, LifecycleOpState, MAP_ZOOM_MAX, MAP_ZOOM_MIN, MapFrameState,
    MapOrientation, REVERSE_EXIT_CARPLAY_UNBLUR_SECS, REVERSE_EXIT_NATIVE_DISSOLVE_SECS,
    REVERSE_WARMUP_TIMEOUT_SECS, ReverseExitPhase, Screen, ease_out_cubic, ease_out_cubic_01,
    reverse_fade_ease_out, smoothstep,
};

impl KodoEngine {
    pub(super) fn update_home_backdrop_targets(&mut self, base_screen: Screen, is_rev: bool) {
        let max_s = (HOME_ITEMS.len() - 1) as f32;
        let hs = self.springs.home_scroll.v.clamp(0.0, max_s);
        self.springs.bg_w0.target = (1.0 - hs).max(0.0);
        self.springs.bg_w1.target = (1.0 - (hs - 1.0).abs()).max(0.0);
        self.springs.bg_w2.target = (1.0 - (hs - 2.0).abs()).max(0.0);
        self.springs.bg_w3.target = (1.0 - (hs - 3.0).abs()).max(0.0);
        self.springs.bg_w4.target = (hs - 3.0).max(0.0);
        let cp_live_scroll = (1.0 - hs).max(0.0);
        let warming_passthrough = is_rev
            && !self.camera_signal_live
            && self.camera_warming_up
            && self.reverse_warmup_elapsed_s <= REVERSE_WARMUP_TIMEOUT_SECS;
        let holding_home_for_cp_idr = base_screen == Screen::CarPlay
            && self.cp_enter_from == Some(Screen::Home)
            && !self.carplay_video_ready;
        self.springs.cp_bg_vis.target = if (base_screen == Screen::Home || holding_home_for_cp_idr)
            && self.carplay_live
            && (!is_rev || warming_passthrough)
        {
            cp_live_scroll
        } else {
            0.0
        };
        if self.home_dragging && base_screen == Screen::Home && !is_rev {
            self.sync_home_drag_backdrops();
        }
    }

    pub(crate) fn sync_home_drag_backdrops(&mut self) {
        let max_s = (HOME_ITEMS.len() - 1) as f32;
        let hs = self.springs.home_scroll.v.clamp(0.0, max_s);
        let w0 = (1.0 - hs).max(0.0);
        let w1 = (1.0 - (hs - 1.0).abs()).max(0.0);
        let w2 = (1.0 - (hs - 2.0).abs()).max(0.0);
        let w3 = (1.0 - (hs - 3.0).abs()).max(0.0);
        let w4 = (hs - 3.0).max(0.0);
        let cp_vis = if self.screen == Screen::Home && self.carplay_live {
            w0
        } else {
            0.0
        };
        self.springs.bg_w0.snap(w0);
        self.springs.bg_w1.snap(w1);
        self.springs.bg_w2.snap(w2);
        self.springs.bg_w3.snap(w3);
        self.springs.bg_w4.snap(w4);
        self.springs.cp_bg_vis.snap(cp_vis);
    }

    /// Mirrors discrete and immediate fields into `self.frame` right after `handle_input()`
    /// so safety cuts (`rev_w = 1.0`) and 1:1 touch drag positions are observable with 0ms latency.
    pub(super) fn sync_frame_immediate(&mut self) {
        let is_rev = self.screen == Screen::Reverse || self.hw_reverse_engaged;
        self.frame.awake = self.awake;
        self.frame.wake = self.springs.wake.v;
        let wake_u = self.springs.wake.v.clamp(0.0, 1.0);
        self.frame.wake_reveal_u = wake_u;
        self.frame.wake_text = if self.awake {
            ease_out_cubic_01((wake_u - 0.46) / 0.54)
        } else {
            ((self.springs.wake.v - 0.48) / 0.50).clamp(0.0, 1.0)
        };
        self.frame.screen = self.screen;
        self.frame.prev_screen = self.prev_screen;
        self.frame.rev_w = self.springs.rev_w.v;
        self.frame.effective_day_mode = self.effective_day_mode();
        self.frame.has_live_steering = self.has_live_steering;
        let warmup_active = is_rev
            && !self.camera_signal_live
            && self.camera_warming_up
            && self.reverse_warmup_elapsed_s <= REVERSE_WARMUP_TIMEOUT_SECS;
        self.frame.camera_signal_live = self.camera_signal_live;
        self.frame.camera_warming_up = warmup_active;
        self.frame.reverse_video_alpha = if is_rev && self.camera_signal_live {
            reverse_fade_ease_out(self.reverse_fade_elapsed_s)
        } else {
            0.0
        };
        self.frame.reverse_exit_phase = self.reverse_exit_phase;
        self.frame.reverse_exit_progress = match self.reverse_exit_phase {
            ReverseExitPhase::Idle => 0.0,
            ReverseExitPhase::HoldingCarPlay => 1.0,
            ReverseExitPhase::UnblurringCarPlay => ease_out_cubic(
                self.reverse_exit_elapsed_s,
                REVERSE_EXIT_CARPLAY_UNBLUR_SECS,
            ),
            ReverseExitPhase::DissolvingToNative => ease_out_cubic(
                self.reverse_exit_elapsed_s,
                REVERSE_EXIT_NATIVE_DISSOLVE_SECS,
            ),
        };
        self.frame.reverse_signal_unavailable =
            is_rev && !self.camera_signal_live && !warmup_active;
        self.frame.cold_reverse_boot = is_rev && self.cold_reverse_boot;
        self.frame.reverse_hold_black_during_warmup =
            is_rev && (self.cold_reverse_boot || self.reverse_had_lock_this_session);
        self.frame.carplay_video_ready = self.carplay_video_ready;
        self.frame.cp_unblur = if self.screen == Screen::CarPlay
            && self.reverse_exit_phase == ReverseExitPhase::Idle
        {
            if self.carplay_video_ready {
                ease_out_cubic(self.cp_unblur_elapsed_s, CARPLAY_UNBLUR_SECS)
            } else {
                0.0
            }
        } else if is_rev && warmup_active && self.prev_screen == Screen::CarPlay {
            if self.carplay_video_ready { 1.0 } else { 0.0 }
        } else {
            self.springs.cp_w.v.clamp(0.0, 1.0)
        };
        let active_cp_enter_from = if self.screen == Screen::CarPlay
            && self.reverse_exit_phase == ReverseExitPhase::Idle
        {
            self.cp_enter_from
        } else {
            None
        };
        self.frame.cp_enter_from = active_cp_enter_from;
        self.frame.cp_exit_to = if self.screen != Screen::CarPlay
            && self.screen != Screen::Reverse
            && self.reverse_exit_phase == ReverseExitPhase::Idle
        {
            self.cp_exit_to
        } else {
            None
        };
        self.frame.cp_enter_start_bg_vis = if active_cp_enter_from.is_some() {
            self.cp_enter_start_bg_vis
        } else {
            0.0
        };
        let (veil_a, veil_sc) = match self.boot_veil_phase {
            BootVeilPhase::Inactive => (0.0, 1.0),
            BootVeilPhase::Active => (1.0, 1.0),
            BootVeilPhase::ExitingToCarPlay | BootVeilPhase::ExitingToHome => {
                let p = ease_out_cubic(self.boot_veil_exit_elapsed_s, BOOT_VEIL_EXIT_SECS);
                (
                    (1.0 - p).clamp(0.0, 1.0),
                    1.0 - (1.0 - BOOT_VEIL_EXIT_SCALE_END) * p,
                )
            }
        };
        self.frame.boot_veil_phase = self.boot_veil_phase;
        self.frame.boot_veil_elapsed_s = self.boot_veil_elapsed_s;
        self.frame.boot_veil_alpha = veil_a;
        self.frame.boot_veil_scale = veil_sc;
        self.frame.cp_enter_from_boot_veil = self.cp_enter_from_boot_veil
            && self.screen == Screen::CarPlay
            && self.reverse_exit_phase == ReverseExitPhase::Idle;
        self.frame.cp_enter_plane_alpha =
            if active_cp_enter_from.is_some() && !self.frame.cp_enter_from_boot_veil {
                if !self.carplay_video_ready {
                    1.0
                } else {
                    1.0 - smoothstep(0.0, CARPLAY_ENTER_DISSOLVE_END, self.frame.cp_unblur)
                }
            } else {
                0.0
            };
        self.frame.pending_carplay_foreground = self.pending_carplay_foreground;
        self.frame.is_24h = self.is_24h_enabled();
        self.frame.ripple = self.ripple_energy;
        self.frame.cp_wave = self.cp_wave;

        self.frame.home_idx = self.home_idx;
        self.frame.home_scroll = self.springs.home_scroll.v;
        self.frame.home_scroll_vel = self.springs.home_scroll.vel;
        self.frame.dot_pos = [self.springs.dot_lead.v, self.springs.dot_trail.v];
        self.frame.bg_weights = [
            self.springs.bg_w0.v,
            self.springs.bg_w1.v,
            self.springs.bg_w2.v,
            self.springs.bg_w3.v,
            self.springs.bg_w4.v,
        ];
        self.frame.cp_bg_vis = self.springs.cp_bg_vis.v;
        self.frame.carplay_live = self.carplay_live;
        self.frame.carplay_status = self.compute_carplay_link_status();
        self.frame.carplay_device_name = self.carplay_device_name;
        self.frame.carplay_fault_reason = self.carplay_fault.unwrap_or_default();

        self.frame.standby_mode = self.standby_mode;
        self.frame.standby_row_idx = self.standby_row_idx;
        self.frame.standby_row_y = self.springs.standby_row_y.v;
        self.frame.pairing_active = self.pairing_active;
        self.frame.pairing_remaining_s = self.pairing_remaining_s;
        self.frame.pairing_expired = self.pairing_expired;
        self.frame.bt_adapter_name = self.bt_adapter_name;

        // Zero-CRUD Spatial Device Horizon, Boot Auto-Launch Latch & Settings inline phone expansion
        // (unconditionally suppressed at 0 ms during FMVSS 111 Reverse!)
        self.frame.boot_auto_launch_armed = self.boot_auto_launch_armed;
        self.frame.device_horizon_open = !is_rev && self.device_horizon_open;
        self.frame.pairing_horizon_open = !is_rev && self.pairing_horizon_open;
        self.frame.dive_s = if is_rev { 0.0 } else { self.springs.dive_s.v };
        self.frame.dev_idx = self.dev_idx;
        self.frame.dev_pos_s = self.springs.dev_pos_s.v;
        self.frame.pairing_morph_s = if is_rev {
            0.0
        } else {
            self.springs.pairing_morph_s.v
        };
        self.frame.expanded_phone_idx = if is_rev {
            None
        } else {
            self.expanded_phone_idx
        };
        self.frame.phone_expand_s = if is_rev {
            0.0
        } else {
            self.springs.phone_expand_s.v
        };
        self.frame.phone_inline_action = self.phone_inline_action;
        self.frame.phone_inline_action_s = self.springs.phone_inline_action_s.v;
        self.frame.can_down_bump_devices = self.can_down_bump_devices();
        self.frame.just_paired_hint = self.just_paired_hint;

        // FMVSS 111: Confirmation overlay, first-boot USB notice & Step-3 op overlay are
        // unconditionally suppressed at 0 ms during Reverse!
        self.frame.confirm_active = if is_rev { None } else { self.confirm };
        self.frame.confirm_w = if is_rev {
            0.0
        } else {
            self.springs.confirm_w.v
        };
        self.frame.confirm_visual = if is_rev {
            None
        } else {
            self.confirm.or(if self.springs.confirm_w.v > 0.005 {
                self.confirm_visual
            } else {
                None
            })
        };
        self.frame.confirm_focus_right = self.confirm_focus_right;
        self.frame.confirm_focus_idx = self.confirm_focus_idx;
        self.frame.confirm_focus_y = self.springs.confirm_focus_y.v;
        self.frame.confirm_focus_vel = self.springs.confirm_focus_y.vel;
        self.frame.confirm_danger = self.springs.confirm_danger.v.clamp(0.0, 1.0);
        self.frame.status_notice = self.status_notice;
        self.frame.first_boot_notice_visible = !is_rev
            && self.lifecycle.first_boot_usb_notice
            && matches!(self.lifecycle.op_state, LifecycleOpState::Idle)
            && self.effective_vol_alpha() < 0.05
            && self.springs.confirm_w.v < 0.05
            && self.springs.cp_w.v < 0.5;
        self.frame.lifecycle = self.lifecycle;
        self.frame.lifecycle_op_visible = if is_rev {
            LifecycleOpState::Idle
        } else {
            self.lifecycle.op_state
        };

        if self.home_dragging {
            morph_glyph_into(
                &self.glyph_shapes,
                self.springs.home_scroll.v,
                &mut self.frame.glyph_a,
                &mut self.frame.glyph_b,
            );
        }

        self.frame.nav_route = self.nav_stack.top();
        self.frame.nav_depth = self.nav_stack.depth();

        self.frame.set_zone = self.set_zone;
        self.frame.set_cat_idx = self.set_cat_idx;
        self.frame.set_row_idx = self.set_row_idx;
        self.frame.set_scroll_y = self.springs.set_scroll_y.v;
        self.frame.row_screen_y = self.springs.row_y.v - self.springs.set_scroll_y.v;

        self.frame.audio_source = self.audio_source;
        self.frame.usb_drive_state = self.usb_drive_state;
        self.frame.fm_mode = self.fm_mode;
        self.frame.preset_idx = self.preset_idx;
        self.frame.tuned_freq = self.tuned_freq;
        self.frame.usb_idx = self.usb_idx;
        self.frame.usb_playing = self.usb_playing;
        self.frame.usb_pos_s = self
            .usb_tracks
            .get(self.usb_idx)
            .map(|t| t.pos_s)
            .unwrap_or(0.0);

        let cur_vol_stream = self.current_vol_hud_stream();
        let is_muted = self.current_vol_hud_muted(cur_vol_stream);
        self.frame.vol_phase = self.vol_phase;
        self.frame.vol_anim_t = self.vol_anim_t;
        self.frame.vol_alpha = self.effective_vol_alpha();
        self.frame.vol_remembered_norm = self.current_vol_hud_remembered_norm(cur_vol_stream);
        self.frame.vol_stream = cur_vol_stream;
        self.frame.vol_muted = is_muted;
        self.frame.music_muted = self.music_muted;
        self.frame.vol_level = if is_muted {
            0
        } else {
            self.current_vol_hud_level(cur_vol_stream)
        };
        self.frame.vol_impulse = self.vol_impulse;
        self.frame.active_call_secs = if self.live_mode {
            self.external_call_secs
        } else {
            self.external_call_secs
                .or_else(|| self.call_elapsed_s.map(|s| s as u32))
        };
        // FMVSS 111: night-driving black scrim is unconditionally 0.0 during Reverse!
        self.frame.night_scrim_alpha = if is_rev { 0.0 } else { self.night_scrim_alpha };

        // Offline Vector Maps frame snapshot (#24, strictly zero-alloc)
        let (cam_lat, cam_lon) = if self.map_panned {
            (self.map_pan_lat, self.map_pan_lon)
        } else if self.map_gps_valid {
            (self.map_vehicle_lat, self.map_vehicle_lon)
        } else {
            (self.map_pack_center_lat, self.map_pack_center_lon)
        };
        let zoom_f32 = self.springs.map_zoom.v.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
        let cam_hdg = if self.map_gps_valid {
            self.map_heading_smoothed_deg
        } else {
            0.0
        };
        let anchor_y_frac = if self.map_gps_valid
            && !self.map_panned
            && self.map_orientation == MapOrientation::HeadingUp
        {
            0.68
        } else {
            0.50
        };
        let (veh_sx, veh_sy) = if self.map_gps_valid {
            if !self.map_panned {
                (400.0f32, 480.0 * anchor_y_frac)
            } else {
                let z_u8 = zoom_f32.floor() as u8;
                let px_per_tile =
                    PIXELS_PER_TILE * 2.0_f64.powf(f64::from(zoom_f32) - f64::from(z_u8));
                let cam_c = GeoCoord::new(cam_lat, cam_lon).unwrap_or(GeoCoord {
                    lat_deg: 0.0,
                    lon_deg: 0.0,
                });
                let veh_c =
                    GeoCoord::new(self.map_vehicle_lat, self.map_vehicle_lon).unwrap_or(cam_c);
                let (cfx, cfy) = geo_to_fractional_tile(cam_c, z_u8);
                let (vfx, vfy) = geo_to_fractional_tile(veh_c, z_u8);
                let wx = (vfx - cfx) * px_per_tile;
                let wy = (vfy - cfy) * px_per_tile;
                let theta = -f64::from(cam_hdg).to_radians();
                let (st, ct) = theta.sin_cos();
                let rx = wx * ct - wy * st;
                let ry = wx * st + wy * ct;
                (
                    (400.0 + rx) as f32,
                    (480.0 * f64::from(anchor_y_frac) + ry) as f32,
                )
            }
        } else {
            (400.0, 326.4)
        };
        let (scale_px, scale_lbl) = compute_map_scale_bar(cam_lat, zoom_f32);
        self.frame.map = MapFrameState {
            pack_loaded: self.map_pack_loaded,
            pack_region: self.map_pack_region,
            gps_valid: self.map_gps_valid,
            panned: self.map_panned,
            recenter_w: self.springs.map_recenter_w.v,
            orientation: self.map_orientation,
            camera_lat: cam_lat,
            camera_lon: cam_lon,
            camera_zoom_f32: zoom_f32,
            camera_heading_deg: cam_hdg,
            anchor_y_frac,
            show_vehicle_cursor: self.map_pack_loaded && self.map_gps_valid,
            vehicle_screen_x: veh_sx,
            vehicle_screen_y: veh_sy,
            vehicle_rel_heading_deg: (self.map_vehicle_heading_deg - cam_hdg).rem_euclid(360.0),
            scale_bar_px: scale_px,
            scale_bar_label: scale_lbl,
            guidance_state: self.map_guidance_state,
            maneuver: self.map_maneuver,
            distance_to_maneuver_m: self.map_distance_to_maneuver_m,
            remaining_distance_m: self.map_remaining_distance_m,
            eta_seconds: self.map_eta_seconds,
            road_name: self.map_road_name,
            destination_name: self.map_destination_name,
        };

        // Native Vehicle App v3.0 immediate frame snapshot
        self.frame.vehicle_tab = self.vehicle_tab;
        self.frame.vehicle_zone = self.vehicle_zone;
        self.frame.vehicle_action_idx = self.vehicle_action_idx;
        self.frame.vehicle_tab_x = self.springs.vehicle_tab_x.v;
        self.frame.vehicle_cap_s = self.springs.vehicle_cap_s.v;
        self.frame.vehicle_regen_glow = self.springs.vehicle_regen_glow.v;
        self.frame.vehicle_supply_glow = self.springs.vehicle_supply_glow.v;
        self.frame.vehicle_ieloop_equipped = self.vehicle_tel.ieloop_equipped();
        self.frame.vehicle_eco_chart_view = self.vehicle_eco_chart_view;
        self.frame.vehicle_fuel_unit = self.vehicle_tel.fuel_unit(&self.vehicle_state);
        self.frame.vehicle_maint_focus_row = self
            .vehicle_maint_focus_row
            .min(crate::layout::VEHICLE_MAINT_ROW_COUNT - 1);
        self.frame.vehicle_maint_editing = self.vehicle_maint_editing;
        self.frame.vehicle_maint_edit_row = self.vehicle_maint_edit_row;
        self.frame.vehicle_maint_adjusting = self.vehicle_maint_adjusting;
        self.frame.vehicle_maint_reset_wave = self.vehicle_maint_reset_wave;
        self.frame.vehicle_tel = self.vehicle_tel;
        self.frame.vehicle_imperial = self.vehicle_tel.is_imperial_units(&self.vehicle_state);
        self.frame.warnings = super::warnings::build_active_warnings_snapshot(
            self.warnings_active_mask,
            self.warnings_list_idx,
            self.warnings_list_scroll_top,
            self.warnings_detail_id,
        );
    }

    pub(super) fn sync_frame_from_state(&mut self, poses: ComputedPoses, audio_rms: f32) {
        self.sync_frame_immediate();

        self.frame.screen_w = [
            self.springs.home_w.v,
            self.springs.set_w.v,
            self.springs.fm_w.v,
        ];
        self.frame.maps_w = self.springs.maps_w.v;
        self.frame.vehicle_w = self.springs.vehicle_w.v;
        self.frame.standby_w = self.springs.standby_w.v;
        self.frame.cp_w = self.springs.cp_w.v;
        self.frame.day_w = self.springs.day_w.v;
        self.frame.steer_deg = self.springs.steer.v;

        self.frame.cam_z = self.springs.cam_z.v;
        self.frame.cam_vel = self.springs.cam_z.vel;
        self.frame.cam_pose = [
            self.springs.cam_roll.v,
            self.springs.cam_yaw.v,
            self.springs.cam_pitch.v,
            poses.motion,
        ];
        self.frame.col_a = [
            self.springs.c_ar.v,
            self.springs.c_ag.v,
            self.springs.c_ab.v,
        ];
        self.frame.col_b = [
            self.springs.c_br.v,
            self.springs.c_bg.v,
            self.springs.c_bb.v,
        ];

        self.frame.pose_cp = poses.cp;
        self.frame.pose_home = poses.home;
        self.frame.pose_set_rail = poses.set_rail;
        self.frame.pose_set_pane = poses.set_pane;
        self.frame.pose_fm = poses.fm;
        self.frame.pose_maps = poses.maps;
        self.frame.pose_vehicle = poses.vehicle;
        self.frame.pose_standby = poses.standby;

        self.frame.focus_pos = [self.springs.focus_x.v, self.springs.focus_y.v];

        // 48-point twin-contour morphing focal glyph (zero alloc)
        morph_glyph_into(
            &self.glyph_shapes,
            self.springs.home_scroll.v,
            &mut self.frame.glyph_a,
            &mut self.frame.glyph_b,
        );

        // Settings scroll metadata
        let set_layout = self.settings_list_layout();
        let row_count = self.active_settings_rows().len();
        let max_scroll_px = ((row_count.saturating_sub(set_layout.visible_rows) as f32)
            * set_layout.row_pitch)
            .max(1.0);
        let scroll_frac = (self.springs.set_scroll_y.v / max_scroll_px).clamp(0.0, 1.0);
        let track_top = set_layout.scroll_track_top;
        let track_span = (set_layout.scroll_track_bot - set_layout.scroll_track_top).max(40.0);
        let thumb_len = (track_span
            * ((set_layout.visible_rows as f32) / (row_count.max(1) as f32)).min(1.0))
        .max(40.0);
        let thumb_top = track_top + scroll_frac * (track_span - thumb_len);
        let last_sep_max_y =
            (((row_count as isize - 1) as f32) * set_layout.row_pitch - 14.0).max(0.0);

        self.frame.cat_x = self.springs.cat_x.v;
        self.frame.set_scroll_meta = [
            self.springs.set_scroll_y.v,
            last_sep_max_y,
            thumb_top,
            thumb_top + thumb_len,
        ];
        self.frame.scroll_vis = self.springs.scroll_vis.v;
        self.frame.rail_act = self.springs.rail_act.v;
        self.frame.adjust_w = self.springs.adjust_w.v;
        self.frame.takeover_w = self.springs.takeover_w.v;
        self.frame.slider_norm = self.springs.slider_norm.v;

        // FM / USB
        self.frame.usb_w = self.springs.usb_w.v;
        self.frame.fm_needle_x = self.springs.fm_needle_x.v;
        self.frame.fm_preset_x = self.springs.fm_preset_x.v;
        self.frame.fm_fine_w = self.springs.fm_fine_w.v;
        self.frame.fm_energy = self.springs.fm_energy.v;
        self.frame.audio_rms = audio_rms;

        // Volume (Concept #7 Sculpted Right Crescent)
        self.frame.vol_phase = self.vol_phase;
        self.frame.vol_anim_t = self.vol_anim_t;
        self.frame.vol_alpha = self.effective_vol_alpha();
        self.frame.vol_norm = self.springs.vol_norm.v;
        self.frame.vol_energy = self.springs.vol_energy.v;
        self.frame.vol_wave_pulse = self.springs.vol_wave_pulse.v;
        self.frame.vol_mute_s = self.springs.vol_mute_s.v;
        self.frame.vol_pearl_w = self.springs.vol_pearl_w.v;
        self.frame.vol_label_w = self.springs.vol_label_w.v;
        self.frame.vol_rgb = [
            self.springs.vol_cr.v,
            self.springs.vol_cg.v,
            self.springs.vol_cb.v,
        ];
    }
}
