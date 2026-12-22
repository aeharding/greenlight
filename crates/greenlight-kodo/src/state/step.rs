//! 60 Hz zero-alloc Kodo spring physics integration, transition timelines, and Volume HUD helpers.

use super::touch::DragMode;
use super::{
    ACC_OFF_EXHALE_SECS, AudioSource, AudioStream, BOOT_VEIL_EXIT_SECS, BOOT_VEIL_TIMEOUT_SECS,
    BootVeilPhase, CARPLAY_ENTER_DISSOLVE_END, CARPLAY_ENTER_HOLD_TIMEOUT_SECS, CARPLAY_EXIT_SECS,
    CARPLAY_UNBLUR_SECS, FmMode, HOME_STOP_CARPLAY, KodoAction, KodoEngine, KodoFrameState,
    MapOrientation, REVERSE_ENTRY_TRANSITION_SECS, REVERSE_EXIT_CARPLAY_UNBLUR_SECS,
    REVERSE_EXIT_HOLD_TIMEOUT_SECS, REVERSE_EXIT_NATIVE_DISSOLVE_SECS, REVERSE_WARMUP_TIMEOUT_SECS,
    ReverseExitPhase, STANDBY_ROW_PITCH, STANDBY_ROW_TOP, Screen, SettingsZone, StandbyMode,
    VOL_ENTER_SECS, VOL_EXIT_SECS, VOL_HOLD_ACTIVE_SECS, VOL_HOLD_MUTED_SECS, VOL_PEARL_OFF_LUMA,
    VOL_PEARL_ON_LUMA, VehicleZone, VolHudPhase, WAKE_REVEAL_SECS, acc_off_exhale_wake,
    compute_3d_poses_with_transitions, ease_out_cubic, ease_out_cubic_01, freq_to_x,
    get_vol_stream_colors, preset_center_x, settings_cat_x, station_for_freq,
};

impl KodoEngine {
    /// Advances all critically-damped springs, 3D projective poses, 48-point focal glyph morph,
    /// audio breath, USB progress, BT 120 s countdown, and timers by `dt_s` with strictly zero heap allocations.
    pub fn step(&mut self, dt_s: f32, now_s: f64) -> &KodoFrameState {
        // Anchor every step across the cold-boot First Breath reveal (`wake < 0.995`) to
        // <= 16.67 ms so early boot scheduling jitter never teleports or skips reveal frames;
        // clear the clamp immediately once `wake` settles (`>= 0.995`).
        if self.cold_boot_reveal_step_clamps > 0 && self.springs.wake.v >= 0.995 {
            self.cold_boot_reveal_step_clamps = 0;
        }
        let max_dt = if self.cold_boot_reveal_step_clamps > 0 {
            self.cold_boot_reveal_step_clamps -= 1;
            1.0 / 60.0
        } else {
            0.035
        };
        let dt = if dt_s.is_finite() {
            dt_s.clamp(0.0, max_dt)
        } else {
            0.0
        };
        let t_sec = now_s as f32;
        self.frame.time_s = t_sec;

        // Track standby reconnect wait time (`"Connecting…"` -> `"Waiting for iPhone"` after ~15 s)
        if !self.carplay_live && !self.paired_devices.is_empty() && self.carplay_fault.is_none() {
            self.standby_wait_elapsed_s = (self.standby_wait_elapsed_s + dt).min(60.0);
        } else {
            self.standby_wait_elapsed_s = 0.0;
        }

        // Local 120 s timed BT discoverability countdown (daemon enforces authoritative expiry too!)
        if self.pairing_active {
            self.pairing_remaining_s = (self.pairing_remaining_s - dt).max(0.0);
            if self.pairing_remaining_s <= 0.0 {
                self.pairing_active = false;
                self.pairing_expired = true;
                self.push_action(KodoAction::CancelBtPairing { expired: true });
            }
        }

        // Auto-expire calm 10 s BT -> Wi-Fi CarPlay handoff hold cleanly to "Paired"
        if let Some((_, ref mut rem)) = self.connecting_hold {
            *rem = (*rem - dt).max(0.0);
            if *rem <= 0.0 {
                self.connecting_hold = None;
                self.just_paired_hint = false;
                for d in &mut self.paired_devices {
                    d.connecting = false;
                }
                self.standby_wait_elapsed_s = super::STANDBY_RECONNECT_HINT_SECS;
                self.rebuild_carplay_settings_rows();
            }
        }

        // Auto-expire calm status notice
        if self.status_notice_timer > 0.0 {
            self.status_notice_timer = (self.status_notice_timer - dt).max(0.0);
            if self.status_notice_timer == 0.0 {
                self.status_notice.clear();
            }
        }

        // Clean-slate 60.0 FPS single-pass Reverse & Home<->CarPlay transitions:
        // 1. Reverse Entry: stay 100% crisp during <=1.5 s ADV7182 warmup; on locked=true run
        //    200 ms easeOutCubic single-pass optical crossfade from blurred outgoing -> live Reverse.
        // 2. Reverse Exit: ONE single seamless 240 ms easeOutCubic cross-dissolve directly into
        //    crisp CarPlay or native Home/Settings/FM/Maps (zero 2-phase blur-pause-unblur, zero
        //    scale zoom-out; holds calm 1.00x snapshot only if CarPlay video needs a fresh IDR).
        if self.screen == Screen::Reverse {
            self.reverse_exit_phase = ReverseExitPhase::Idle;
            self.reverse_exit_elapsed_s = 0.0;
            if self.camera_signal_live {
                self.reverse_fade_elapsed_s =
                    (self.reverse_fade_elapsed_s + dt).min(REVERSE_ENTRY_TRANSITION_SECS);
            } else if self.camera_warming_up {
                self.reverse_warmup_elapsed_s =
                    (self.reverse_warmup_elapsed_s + dt).min(REVERSE_WARMUP_TIMEOUT_SECS + 1.0);
            }
        } else {
            self.reverse_warmup_elapsed_s = 0.0;
            self.reverse_fade_elapsed_s = 0.0;
            match self.reverse_exit_phase {
                ReverseExitPhase::Idle => {
                    self.springs.rev_w.snap(0.0);
                }
                ReverseExitPhase::HoldingCarPlay => {
                    self.reverse_exit_elapsed_s = (self.reverse_exit_elapsed_s + dt)
                        .min(REVERSE_EXIT_HOLD_TIMEOUT_SECS + 1.0);
                    if self.screen != Screen::CarPlay {
                        self.reverse_exit_phase = ReverseExitPhase::DissolvingToNative;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    } else if self.carplay_video_ready {
                        self.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    } else if !self.carplay_live
                        || self.reverse_exit_elapsed_s >= REVERSE_EXIT_HOLD_TIMEOUT_SECS
                    {
                        if self.carplay_live {
                            self.push_action(KodoAction::ReturnFromCarPlay);
                        }
                        self.screen = Screen::Home;
                        self.sync_nav_stack_for_screen(Screen::Home);
                        self.home_idx = HOME_STOP_CARPLAY;
                        self.snap_native_plane_weights(Screen::Home);
                        self.reverse_exit_phase = ReverseExitPhase::DissolvingToNative;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    } else {
                        self.springs.rev_w.snap(1.0);
                    }
                }
                ReverseExitPhase::UnblurringCarPlay => {
                    self.springs.rev_w.snap(0.0);
                    if self.screen != Screen::CarPlay {
                        self.reverse_exit_phase = ReverseExitPhase::Idle;
                        self.reverse_exit_elapsed_s = 0.0;
                    } else {
                        self.reverse_exit_elapsed_s = (self.reverse_exit_elapsed_s + dt)
                            .min(REVERSE_EXIT_CARPLAY_UNBLUR_SECS);
                        if self.reverse_exit_elapsed_s >= REVERSE_EXIT_CARPLAY_UNBLUR_SECS {
                            self.reverse_exit_phase = ReverseExitPhase::Idle;
                            self.reverse_exit_elapsed_s = 0.0;
                            self.cp_unblur_elapsed_s = CARPLAY_UNBLUR_SECS;
                            self.springs.cp_w.snap(1.0);
                        }
                    }
                }
                ReverseExitPhase::DissolvingToNative => {
                    self.springs.rev_w.snap(0.0);
                    self.reverse_exit_elapsed_s =
                        (self.reverse_exit_elapsed_s + dt).min(REVERSE_EXIT_NATIVE_DISSOLVE_SECS);
                    if self.reverse_exit_elapsed_s >= REVERSE_EXIT_NATIVE_DISSOLVE_SECS {
                        self.reverse_exit_phase = ReverseExitPhase::Idle;
                        self.reverse_exit_elapsed_s = 0.0;
                    }
                }
            }
        }

        // Wave 22B: Sculpted Low-Profile Mazda Crest Boot Veil timeline & 8.0 s fallback.
        match self.boot_veil_phase {
            BootVeilPhase::Inactive => {}
            BootVeilPhase::Active => {
                if self.awake && self.screen != Screen::Reverse {
                    self.boot_veil_elapsed_s += dt;
                    if self.boot_veil_elapsed_s >= BOOT_VEIL_TIMEOUT_SECS
                        && !self.pending_carplay_foreground
                        && self.screen == Screen::Home
                    {
                        self.dismiss_boot_veil_to_home(false);
                    }
                }
            }
            BootVeilPhase::ExitingToCarPlay | BootVeilPhase::ExitingToHome => {
                self.boot_veil_elapsed_s += dt;
                self.boot_veil_exit_elapsed_s =
                    (self.boot_veil_exit_elapsed_s + dt).min(BOOT_VEIL_EXIT_SECS);
                if self.boot_veil_exit_elapsed_s >= BOOT_VEIL_EXIT_SECS {
                    self.boot_veil_phase = BootVeilPhase::Inactive;
                    self.boot_veil_exit_elapsed_s = 0.0;
                }
            }
        }

        // Unified Greenlight -> CarPlay rack-focus entry (`320 ms easeOutCubic`, exact 1:1 mirror of exit):
        // - Cold IDR wait (`!carplay_video_ready` on explicit FocusCarPlay): hold `p = 0.0` with
        //   outgoing plane completely crisp at `1.0` alpha (zero mid-animation dim-and-pause!),
        //   aborting safely back to outgoing screen if video still hasn't arrived after 4.0 s.
        // - Once `carplay_video_ready == true`: drive ONE single `320 ms easeOutCubic` timeline
        //   (`p: 0.0 -> 1.0`) unblurring CarPlay `1.18x -> 1.00x` while simultaneously receding
        //   (`tz: 0 -> -130`, `rx: +0.14 rad`) and dissolving the outgoing plane over `p: 0..0.55`.
        if self.screen == Screen::CarPlay && self.reverse_exit_phase == ReverseExitPhase::Idle {
            if self.boot_veil_phase == BootVeilPhase::ExitingToCarPlay {
                // Wave 25 Stage A (`140 ms`): finish fading the Mazda Crest cleanly to pure
                // `#000000` obsidian BEFORE Stage B lifts live CarPlay (masks iOS's blank first
                // IDR and prevents additive crest flare over emerging CarPlay).
                self.cp_unblur_elapsed_s = 0.0;
                self.cp_enter_wait_s = 0.0;
            } else if self.carplay_video_ready {
                self.cp_unblur_elapsed_s = (self.cp_unblur_elapsed_s + dt).min(CARPLAY_UNBLUR_SECS);
                if self.cp_unblur_elapsed_s >= CARPLAY_UNBLUR_SECS {
                    self.cp_enter_from_boot_veil = false;
                }
            } else {
                self.cp_unblur_elapsed_s = 0.0;
                if let Some(from_screen) = self.cp_enter_from {
                    self.cp_enter_wait_s =
                        (self.cp_enter_wait_s + dt).min(CARPLAY_ENTER_HOLD_TIMEOUT_SECS + 1.0);
                    if self.cp_enter_wait_s >= CARPLAY_ENTER_HOLD_TIMEOUT_SECS {
                        let dest = if from_screen == Screen::CarPlayStandby {
                            Screen::Home
                        } else {
                            from_screen
                        };
                        self.go_screen(dest);
                    }
                }
            }
        } else if self.screen != Screen::Reverse {
            self.cp_enter_from = None;
            self.cp_enter_from_boot_veil = false;
            self.cp_enter_start_bg_vis = 0.0;
            self.cp_enter_wait_s = 0.0;
            self.cp_unblur_elapsed_s = 0.0;
        }

        // Symmetric `320 ms easeOutCubic` CarPlay -> Greenlight exit timeline.
        let active_cp_exit = if self.cp_exit_to.is_some()
            && self.screen != Screen::CarPlay
            && self.screen != Screen::Reverse
            && self.reverse_exit_phase == ReverseExitPhase::Idle
        {
            self.cp_exit_elapsed_s = (self.cp_exit_elapsed_s + dt).min(CARPLAY_EXIT_SECS);
            Some(ease_out_cubic(self.cp_exit_elapsed_s, CARPLAY_EXIT_SECS))
        } else {
            if self.cp_exit_to.is_some() {
                self.cp_exit_to = None;
                self.cp_exit_elapsed_s = 0.0;
            }
            None
        };

        let unified_cp_entry = self.screen == Screen::CarPlay
            && self.reverse_exit_phase == ReverseExitPhase::Idle
            && self.cp_enter_from.is_some();
        let unified_cp_p = if unified_cp_entry && self.carplay_video_ready {
            ease_out_cubic(self.cp_unblur_elapsed_s, CARPLAY_UNBLUR_SECS)
        } else {
            0.0
        };
        let keep_outgoing = if unified_cp_entry
            && !self.cp_enter_from_boot_veil
            && unified_cp_p < CARPLAY_ENTER_DISSOLVE_END
        {
            self.cp_enter_from
        } else {
            None
        };

        self.springs.wake.target = if self.cold_boot_reveal_armed {
            0.0
        } else if self.awake {
            1.0
        } else {
            0.0
        };
        if !self.home_dragging {
            let target_stop = self.home_idx as f32;
            self.springs.home_scroll.target = target_stop;
            self.springs.dot_lead.target = target_stop;
            self.springs.dot_trail.target = target_stop;
        }

        let is_rev = self.screen == Screen::Reverse;
        let base_screen = if is_rev {
            self.prev_screen
        } else {
            self.screen
        };

        self.springs.home_w.target =
            if base_screen == Screen::Home || keep_outgoing == Some(Screen::Home) {
                1.0
            } else {
                0.0
            };
        self.springs.set_w.target =
            if base_screen == Screen::Settings || keep_outgoing == Some(Screen::Settings) {
                1.0
            } else {
                0.0
            };
        self.springs.fm_w.target = if base_screen == Screen::Fm || keep_outgoing == Some(Screen::Fm)
        {
            1.0
        } else {
            0.0
        };
        self.springs.maps_w.target =
            if base_screen == Screen::Maps || keep_outgoing == Some(Screen::Maps) {
                1.0
            } else {
                0.0
            };
        self.springs.vehicle_w.target =
            if base_screen == Screen::Vehicle || keep_outgoing == Some(Screen::Vehicle) {
                1.0
            } else {
                0.0
            };
        self.springs.map_recenter_w.target =
            if base_screen == Screen::Maps && self.map_pack_loaded && self.map_panned {
                1.0
            } else {
                0.0
            };
        self.springs.standby_w.target = if base_screen == Screen::CarPlayStandby
            || keep_outgoing == Some(Screen::CarPlayStandby)
        {
            1.0
        } else {
            0.0
        };

        // Smooth shortest-arc heading tracking & iOS inertial map pan deceleration (#24)
        let target_hdg = if self.map_gps_valid && self.map_orientation == MapOrientation::HeadingUp
        {
            self.map_vehicle_heading_deg
        } else {
            0.0
        };
        let mut hdg_diff = (target_hdg - self.map_heading_smoothed_deg).rem_euclid(360.0);
        if hdg_diff > 180.0 {
            hdg_diff -= 360.0;
        }
        let hdg_alpha = 1.0 - (-10.0 * dt).exp();
        self.map_heading_smoothed_deg =
            (self.map_heading_smoothed_deg + hdg_diff * hdg_alpha).rem_euclid(360.0);

        if self.screen == Screen::Maps
            && !self.map_dragging
            && self.map_pack_loaded
            && (self.map_pan_vx_px.abs() > 4.0 || self.map_pan_vy_px.abs() > 4.0)
        {
            let step_dx = self.map_pan_vx_px * dt;
            let step_dy = self.map_pan_vy_px * dt;
            self.apply_map_pan_screen_delta(step_dx, step_dy);
            let decay = (-5.5 * dt).exp();
            self.map_pan_vx_px *= decay;
            self.map_pan_vy_px *= decay;
        } else if !self.map_dragging || self.screen != Screen::Maps {
            self.map_dragging = false;
            self.map_pan_vx_px = 0.0;
            self.map_pan_vy_px = 0.0;
        }

        // True iOS exponential touch-scroll coast for Settings (`v(t) = v0 * exp(-6.5 * dt)`):
        // glides cleanly to rest with zero forced row-snap jump, and cushions into the
        // `set_scroll_y` rubber-band spring if coasting past top (`0`) or bottom (`max_px`).
        const SET_SCROLL_DECAY: f32 = 6.5;
        const SET_SCROLL_STOP_VY: f32 = 12.0;
        let set_layout = self.settings_list_layout();
        let set_dragging = self.drag.is_some_and(|d| d.mode == DragMode::SetScroll);
        if self.screen == Screen::Settings
            && !set_dragging
            && self.set_scroll_inertia_vy.abs() >= SET_SCROLL_STOP_VY
        {
            let row_len = self.active_settings_rows().len();
            let max_top = row_len.saturating_sub(set_layout.visible_rows);
            let max_px = (max_top as f32) * set_layout.row_pitch;
            let next_y = self.springs.set_scroll_y.v + self.set_scroll_inertia_vy * dt;
            if next_y < 0.0 || next_y > max_px {
                let edge_y = next_y.clamp(0.0, max_px);
                self.springs.set_scroll_y.v = next_y;
                self.springs.set_scroll_y.target = edge_y;
                self.springs.set_scroll_y.vel = self.set_scroll_inertia_vy * 0.35;
                self.set_scroll_idx = if edge_y <= 0.0 { 0 } else { max_top };
                self.set_scroll_inertia_vy = 0.0;
            } else {
                self.springs.set_scroll_y.snap(next_y);
                self.set_scroll_idx = ((next_y / set_layout.row_pitch).round() as isize)
                    .clamp(0, max_top as isize) as usize;
                self.set_scroll_inertia_vy *= (-SET_SCROLL_DECAY * dt).exp();
                if self.set_scroll_inertia_vy.abs() < SET_SCROLL_STOP_VY {
                    self.set_scroll_inertia_vy = 0.0;
                }
            }
        } else if !set_dragging || self.screen != Screen::Settings {
            self.set_scroll_inertia_vy = 0.0;
        }
        self.springs.standby_row_y.target =
            STANDBY_ROW_TOP + (self.standby_row_idx as f32) * STANDBY_ROW_PITCH;
        self.springs.cp_w.target = if base_screen == Screen::CarPlay {
            1.0
        } else {
            0.0
        };
        self.springs.day_w.target = if self.effective_day_mode() { 1.0 } else { 0.0 };
        self.springs.steer.target = if self.has_live_steering {
            self.steer_deg
        } else {
            0.0
        };

        // Spatial Device Horizon, In-Place Pairing, Settings inline expansion & Confirmation springs
        // (strictly 0.0 during FMVSS 111 Reverse; preserve 1:1 finger-tracked `dive_s` while dragging!)
        if is_rev || base_screen != Screen::Home {
            self.dive_dragging = false;
        }
        if !self.dive_dragging {
            self.springs.dive_s.target =
                if !is_rev && base_screen == Screen::Home && self.device_horizon_open {
                    1.0
                } else {
                    0.0
                };
        }
        self.springs.dev_pos_s.target = self.dev_idx.min(self.paired_devices.len()) as f32;
        self.springs.pairing_morph_s.target =
            if !is_rev && base_screen == Screen::Home && self.pairing_horizon_open {
                1.0
            } else {
                0.0
            };
        self.springs.phone_expand_s.target =
            if !is_rev && base_screen == Screen::Settings && self.expanded_phone_idx.is_some() {
                1.0
            } else {
                0.0
            };
        self.springs.phone_inline_action_s.target = (self.phone_inline_action.min(1)) as f32;
        // Alert open/dismiss spring: calm inhale (k=210, d=28), snappier exhale (k=260, d=31).
        if !is_rev && self.confirm.is_some() {
            self.springs.confirm_w.k = 210.0;
            self.springs.confirm_w.d = 28.0;
            self.springs.confirm_w.target = 1.0;
        } else {
            self.springs.confirm_w.k = 260.0;
            self.springs.confirm_w.d = 31.0;
            self.springs.confirm_w.target = 0.0;
        }
        if let Some(kind) = self.confirm {
            self.springs.confirm_focus_y.target =
                crate::layout::confirm_action_y(kind.action_count(), self.confirm_focus_idx);
            self.springs.confirm_danger.target =
                if kind.is_destructive_action(self.confirm_focus_idx) {
                    1.0
                } else {
                    0.0
                };
        }

        // Safety Rule (FMVSS 111): Reverse suppresses all modals/inline actions at 0 ms; `rev_w` is driven
        // cleanly by Reverse entry/exit state (0.0 during crisp WarmingUpPassthrough, 1.0 when locked/blurring).
        if is_rev {
            self.springs.phone_expand_s.snap(0.0);
            self.springs.confirm_w.snap(0.0);
            self.springs.confirm_danger.snap(0.0);
            self.confirm_visual = None;
            let rev_active_visual = self.cold_reverse_boot
                || self.reverse_had_lock_this_session
                || self.camera_signal_live
                || !(self.camera_warming_up
                    && self.reverse_warmup_elapsed_s <= REVERSE_WARMUP_TIMEOUT_SECS);
            self.springs
                .rev_w
                .snap(if rev_active_visual { 1.0 } else { 0.0 });
        }

        // Continuous live Home backdrop weights driven by home_scroll.v
        self.update_home_backdrop_targets(base_screen, is_rev);

        // CarPlay-Primary 3-Level Z-Depth Hierarchy: 0 = CarPlay, 1 = Home, 2 = FM/USB, Maps, Vehicle, Settings, or Standby
        self.springs.cam_z.target = match base_screen {
            Screen::CarPlay => 0.0,
            Screen::Home => 1.0,
            Screen::Fm
            | Screen::Maps
            | Screen::Vehicle
            | Screen::Settings
            | Screen::CarPlayStandby
            | Screen::Reverse => 2.0,
        };
        self.springs.cat_x.target = settings_cat_x(self.set_cat_idx, self.settings.len());
        self.ensure_valid_vehicle_tab(false);

        // Native Vehicle App v3.0 live energy integration, stability filter, skyline & slow whisper kinematics
        if let Some(regen_w) = self.vehicle_tel.regen_watts()
            && regen_w > 0
        {
            self.vehicle_tel.regen_wh_accum += (f32::from(regen_w) * dt) / 3600.0;
        }
        let raw_load_w = self.vehicle_tel.elec_load_watts();
        let raw_cap_pct = self.vehicle_tel.usable_cap_frac().map(|f| f * 100.0);
        let raw_bus_v = self.vehicle_tel.bus_volts();
        let raw_cap_v = self.vehicle_tel.cap_volts();
        let raw_regen_w = self.vehicle_tel.regen_watts();
        self.vehicle_tel.stability.step(
            dt,
            raw_load_w,
            raw_cap_pct,
            raw_bus_v,
            raw_cap_v,
            raw_regen_w,
        );
        let speed_kph_x10_now = self.vehicle_tel.speed_kph_x10;
        let pt_now = self.vehicle_tel.powertrain;
        let eco_now = self.vehicle_tel.eco;
        self.vehicle_tel
            .skyline
            .step(dt, speed_kph_x10_now, raw_regen_w, &pt_now, &eco_now);

        let speed_mps = f32::from(self.vehicle_tel.speed_kph_x10) / 36.0;
        if speed_mps > 0.05 {
            // Mazda3 205/60R16 / 215/45R18 rolling radius ≈ 0.326 m
            let omega = speed_mps / 0.326;
            self.vehicle_tel.wheel_angle_rad =
                (self.vehicle_tel.wheel_angle_rad + omega * dt).rem_euclid(core::f32::consts::TAU);
            self.vehicle_tel.road_scroll_px = (self.vehicle_tel.road_scroll_px
                + (speed_mps * 22.0).min(520.0) * dt)
                .rem_euclid(128.0);
        }
        let elec_state = self.vehicle_tel.electrical_state();
        let regen_active = elec_state == super::IeloopElectricalState::Regenerating;
        let supply_active = elec_state == super::IeloopElectricalState::CapacitorSupply;
        // Whisper-subtle v3.0 pulse drift: steady/bypass 24 px/s, regen 28 + 14 * regen_kw px/s
        if regen_active {
            let regen_kw = (f32::from(raw_regen_w.unwrap_or(800)) / 1000.0).clamp(0.0, 5.0);
            let regen_rate = 28.0 + 14.0 * regen_kw;
            self.vehicle_tel.regen_flow_px =
                (self.vehicle_tel.regen_flow_px + regen_rate * dt).rem_euclid(1000.0);
        }
        if supply_active || matches!(elec_state, super::IeloopElectricalState::Direct12V(_)) {
            self.vehicle_tel.supply_flow_px =
                (self.vehicle_tel.supply_flow_px + 24.0 * dt).rem_euclid(1000.0);
        }
        if self.vehicle_maint_reset_wave > 0.0 {
            self.vehicle_maint_reset_wave = (self.vehicle_maint_reset_wave - dt * 1.15).max(0.0);
        }
        self.springs.vehicle_cap_s.target = self
            .vehicle_tel
            .stability
            .display_cap_frac()
            .or_else(|| self.vehicle_tel.usable_cap_frac())
            .unwrap_or(0.0);
        self.springs.vehicle_regen_glow.target = if regen_active { 1.0 } else { 0.0 };
        self.springs.vehicle_supply_glow.target = if supply_active { 1.0 } else { 0.0 };

        self.springs.row_y.target =
            set_layout.row_top + (self.set_row_idx as f32) * set_layout.row_pitch;
        let set_row_len = self.active_settings_rows().len();
        let is_scrollable = set_row_len > set_layout.visible_rows;
        let scroll_vel_eff = self
            .springs
            .set_scroll_y
            .vel
            .abs()
            .max(self.set_scroll_inertia_vy.abs());
        let scroll_activity = if set_dragging {
            1.0
        } else {
            (scroll_vel_eff / 260.0).min(1.0)
        };
        self.springs.scroll_vis.target = if is_scrollable && self.set_zone != SettingsZone::Adjust {
            if self.set_zone == SettingsZone::Rail {
                0.30 + 0.56 * scroll_activity
            } else {
                0.48 + 0.44 * scroll_activity
            }
        } else {
            0.0
        };
        self.springs.rail_act.target = if self.set_zone == SettingsZone::Rail {
            1.0
        } else {
            0.0
        };
        self.springs.adjust_w.target = if self.set_zone == SettingsZone::Adjust {
            1.0
        } else {
            0.0
        };

        let active_slider = self.active_slider_norm();
        self.springs.takeover_w.target = if active_slider.is_some() { 1.0 } else { 0.0 };
        if let Some(norm) = active_slider {
            self.springs.slider_norm.target = norm;
        } else if let Some(norm) = self.focused_slider_norm()
            && self.springs.takeover_w.v < 0.04
        {
            self.springs.slider_norm.snap(norm);
        }

        // USB Lossless track playback progress tick
        let is_usb = self.audio_source == AudioSource::Usb;
        if is_usb
            && self.usb_playing
            && !self.music_muted
            && self.awake
            && !self.usb_tracks.is_empty()
        {
            let dur = self.usb_tracks[self.usb_idx].dur_s;
            let pos = self.usb_tracks[self.usb_idx].pos_s + dt;
            if pos >= dur {
                self.usb_tracks[self.usb_idx].pos_s = 0.0;
                self.usb_idx = (self.usb_idx + 1) % self.usb_tracks.len();
                self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
            } else {
                self.usb_tracks[self.usb_idx].pos_s = pos;
            }
        }

        let trk = self.usb_tracks.get(self.usb_idx).copied();
        let st = station_for_freq(self.tuned_freq);
        self.springs.usb_w.target = if is_usb { 1.0 } else { 0.0 };
        self.springs.fm_needle_x.target = if is_usb {
            let frac = trk
                .map(|t| (t.pos_s / t.dur_s.max(1.0)).clamp(0.0, 1.0))
                .unwrap_or(0.0);
            36.0 + frac * 728.0
        } else {
            freq_to_x(self.tuned_freq)
        };
        self.springs.fm_preset_x.target = preset_center_x(self.preset_idx);
        self.springs.fm_fine_w.target = if !is_usb && self.fm_mode == FmMode::FineTune {
            1.0
        } else {
            0.0
        };
        self.springs.fm_energy.target = if is_usb {
            if trk.is_none() {
                0.14
            } else if self.usb_playing {
                trk.map(|t| t.energy).unwrap_or(0.25)
            } else {
                0.25
            }
        } else {
            st.energy
        };

        // Smoothed musical low-pass RMS envelope (TLV320AIC310x external feed or synthetic fallback)
        let eff_music_vol = if self.music_muted { 0 } else { self.vol_music };
        let audio_running = !is_usb || (self.usb_playing && trk.is_some());
        let audio_rms = if self.audio_breath_enabled() && eff_music_vol > 0 && audio_running {
            if let Some(ext) = self.external_audio_rms {
                ext
            } else {
                let tempo = if is_usb {
                    trk.map(|t| t.tempo).unwrap_or(1.2)
                } else {
                    st.tempo
                };
                let phrase = 0.5 + 0.5 * (t_sec * tempo * 0.7 + (t_sec * 0.45).sin() * 1.4).sin();
                let pulse = (0.5 + 0.5 * (t_sec * tempo * 2.1).sin()).powi(2);
                (0.35 * phrase + 0.65 * pulse) * ((eff_music_vol as f32) / 24.0).min(1.0)
            }
        } else {
            0.0
        };

        // CarPlay wireless arrival shimmer sweep
        if self.cp_wave < 1.5 {
            self.cp_wave += dt * 1.15;
        }

        // Active phone call elapsed timer
        if let Some(elapsed) = self.call_elapsed_s.as_mut() {
            *elapsed += dt;
        }

        // Drive #8 Concept #7 Sculpted Right Crescent Volume HUD choreography:
        // 280 ms Kodo Crescent Ignition -> 1.8 s / 2.0 s Hold -> 320 ms Kodo Eclipse Retract.
        let vol_dragging = self.drag.is_some_and(|d| d.mode == DragMode::Vol);
        if !self.awake && self.vol_phase != VolHudPhase::Hidden {
            if self.vol_phase != VolHudPhase::Exiting {
                let cur_vis = self.effective_vol_alpha();
                self.vol_phase = VolHudPhase::Exiting;
                self.vol_anim_t = (1.0 - cur_vis).clamp(0.0, 1.0);
            }
            self.vol_timer = 0.0;
        }
        match self.vol_phase {
            VolHudPhase::Hidden => {
                self.vol_anim_t = 0.0;
                self.latched_vol_stream = None;
                self.vol_hud_stream = None;
                self.vol_hud_display = None;
            }
            VolHudPhase::Entering => {
                self.vol_anim_t = (self.vol_anim_t + dt / VOL_ENTER_SECS).min(1.0);
                if self.vol_anim_t >= 1.0 {
                    self.vol_phase = VolHudPhase::Shown;
                    self.vol_anim_t = 1.0;
                }
            }
            VolHudPhase::Shown => {
                self.vol_anim_t = 1.0;
                if !vol_dragging {
                    self.vol_timer = (self.vol_timer - dt).max(0.0);
                    if self.vol_timer <= 0.0 {
                        self.vol_phase = VolHudPhase::Exiting;
                        self.vol_anim_t = 0.0;
                    }
                }
            }
            VolHudPhase::Exiting => {
                self.vol_anim_t = (self.vol_anim_t + dt / VOL_EXIT_SECS).min(1.0);
                if self.vol_anim_t >= 1.0 {
                    self.vol_phase = VolHudPhase::Hidden;
                    self.vol_anim_t = 0.0;
                    self.latched_vol_stream = None;
                    self.vol_hud_stream = None;
                    self.vol_hud_display = None;
                    // Once fully hidden, snap springs cleanly to the live background cache.
                    let idle_stream = self.current_vol_hud_stream();
                    let idle_norm = self.current_vol_remembered_norm(idle_stream);
                    let idle_muted = idle_stream == AudioStream::Music
                        && (self.music_muted || self.vol_music == 0);
                    self.springs.vol_norm.snap(idle_norm);
                    self.springs
                        .vol_mute_s
                        .snap(if idle_muted { 1.0 } else { 0.0 });
                }
            }
        }

        let cur_vol_stream = self.current_vol_hud_stream();
        let is_cur_muted = self.current_vol_hud_muted(cur_vol_stream);
        let remembered_norm = self.current_vol_hud_remembered_norm(cur_vol_stream);
        let v_cols = get_vol_stream_colors(cur_vol_stream);
        let eff_vol_alpha = self.effective_vol_alpha();

        self.springs.vol_alpha.snap(eff_vol_alpha);
        self.springs.vol_norm.target = remembered_norm;
        self.springs.vol_mute_s.target = if is_cur_muted { 1.0 } else { 0.0 };
        self.springs.vol_energy.target = (self.springs.vol_energy.target - dt * 2.5).max(0.0);
        self.springs.vol_wave_pulse.target *= (-dt * 4.8).exp();
        self.springs.vol_label_w.target = 0.0;
        self.springs.vol_cr.target = v_cols[0];
        self.springs.vol_cg.target = v_cols[1];
        self.springs.vol_cb.target = v_cols[2];
        self.vol_impulse = (self.vol_impulse - dt * 3.0).max(0.0);
        self.update_vol_pearl_target();

        // Ambient focus aura target
        let cur_row_screen_y = (self.springs.row_y.v - self.springs.set_scroll_y.v)
            .clamp((set_layout.row_top - 34.0).max(80.0), 440.0);
        match base_screen {
            Screen::CarPlay | Screen::Reverse => {}
            Screen::Home => {
                self.springs.focus_x.target = 400.0;
                self.springs.focus_y.target = 236.0;
            }
            Screen::Maps => {
                self.springs.focus_x.target = 400.0;
                self.springs.focus_y.target = if self.map_pack_loaded { 326.0 } else { 266.0 };
            }
            Screen::Vehicle => {
                self.springs.focus_x.target = if self.vehicle_zone == VehicleZone::Tabs {
                    self.springs.vehicle_tab_x.target
                } else {
                    400.0
                };
                self.springs.focus_y.target = if self.vehicle_zone == VehicleZone::Tabs {
                    crate::layout::VEHICLE_TAB_BEAM_Y
                } else {
                    266.0
                };
            }
            Screen::CarPlayStandby => {
                self.springs.focus_x.target = 400.0;
                self.springs.focus_y.target = match self.standby_mode {
                    StandbyMode::Pairing => 266.0,
                    StandbyMode::DeviceList => self.springs.standby_row_y.target,
                    StandbyMode::Fault => 266.0,
                };
            }
            Screen::Settings => {
                if active_slider.is_some() {
                    self.springs.focus_x.target =
                        crate::layout::slider_expand_norm_to_x(self.springs.slider_norm.target);
                    self.springs.focus_y.target = cur_row_screen_y;
                } else {
                    self.springs.focus_x.target = if self.set_zone == SettingsZone::Rail {
                        self.springs.cat_x.target
                    } else {
                        400.0
                    };
                    self.springs.focus_y.target = if self.set_zone == SettingsZone::Rail {
                        102.0
                    } else {
                        cur_row_screen_y
                    };
                }
            }
            Screen::Fm => {
                let on_wave = is_usb || self.fm_mode == FmMode::FineTune;
                self.springs.focus_x.target = if on_wave {
                    self.springs.fm_needle_x.target
                } else {
                    self.springs.fm_preset_x.target
                };
                self.springs.focus_y.target = if on_wave { 266.0 } else { 396.0 };
            }
        }

        // Atmospheric two-stop target palette
        let cols = self.target_colors();
        self.springs.c_ar.target = cols.col_a[0];
        self.springs.c_ag.target = cols.col_a[1];
        self.springs.c_ab.target = cols.col_a[2];
        self.springs.c_br.target = cols.col_b[0];
        self.springs.c_bg.target = cols.col_b[1];
        self.springs.c_bb.target = cols.col_b[2];

        // Integrate all springs
        self.springs
            .step_all(dt, self.home_dragging, self.dive_dragging);

        // Cohesive 520 ms 4-stage First Breath reveal (`awake && !cold_boot_reveal_armed`) vs
        // Issue #58 deterministic 220 ms cubic ease-in-out ACC-OFF Horizon Exhale (`1.0 -> 0.0`).
        if self.awake && !self.cold_boot_reveal_armed {
            self.wake_reveal_elapsed_s = (self.wake_reveal_elapsed_s + dt).min(WAKE_REVEAL_SECS);
            let u = (self.wake_reveal_elapsed_s / WAKE_REVEAL_SECS).clamp(0.0, 1.0);
            self.springs.wake.snap(u);
        } else if !self.awake && !self.cold_boot_reveal_armed {
            self.acc_off_exhale_elapsed_s =
                (self.acc_off_exhale_elapsed_s + dt).min(ACC_OFF_EXHALE_SECS);
            let w = acc_off_exhale_wake(
                self.acc_off_exhale_elapsed_s,
                self.acc_off_exhale_start_wake,
            );
            self.springs.wake.snap(w);
            self.wake_reveal_elapsed_s = w.clamp(0.0, 1.0) * WAKE_REVEAL_SECS;
        }

        // Guarantee 0ms Reverse modal/inline suppression & 1:1 Home finger-drag backdrops stay exact
        if is_rev {
            self.springs.phone_expand_s.snap(0.0);
            self.springs.confirm_w.snap(0.0);
            self.springs.confirm_danger.snap(0.0);
            self.confirm_visual = None;
        } else if self.confirm.is_none()
            && self.springs.confirm_w.v <= 0.005
            && self.springs.confirm_w.vel.abs() < 0.05
        {
            self.springs.confirm_w.snap(0.0);
            self.springs.confirm_danger.snap(0.0);
            self.confirm_visual = None;
        }
        if self.home_dragging && base_screen == Screen::Home && !is_rev {
            self.sync_home_drag_backdrops();
        }

        // Lock unified `Greenlight -> CarPlay` weights cleanly onto the single `unified_cp_p` timeline:
        // - Outgoing plane stays pinned at weight `1.0` while dissolving (`p < 0.55`), then snaps to
        //   `0.0` once invisible so a future CarPlay exit springs smoothly back `0.0 -> 1.0`.
        // - `cp_w` tracks `unified_cp_p` 1:1 (zero dual-spring mismatch), clearing `cp_enter_from`
        //   once the symmetric 320 ms easeOutCubic entry finishes.
        if unified_cp_entry {
            self.springs.cp_w.snap(unified_cp_p);
            // Snap all 5 native planes to 0.0 first so a rapid `< 200 ms` `<Subscreen> <-> Home ->
            // CarPlay` transition never stacks 2 active UI planes over NV12 `UNBLUR_EXT_FRAG` and
            // never leaks stale `home_dive` into `pose_home`.
            self.springs.home_w.snap(0.0);
            self.springs.set_w.snap(0.0);
            self.springs.fm_w.snap(0.0);
            self.springs.maps_w.snap(0.0);
            self.springs.vehicle_w.snap(0.0);
            self.springs.standby_w.snap(0.0);
            match keep_outgoing {
                Some(Screen::Home) => self.springs.home_w.snap(1.0),
                Some(Screen::Settings) => self.springs.set_w.snap(1.0),
                Some(Screen::Fm) => self.springs.fm_w.snap(1.0),
                Some(Screen::Maps) => self.springs.maps_w.snap(1.0),
                Some(Screen::Vehicle) => self.springs.vehicle_w.snap(1.0),
                Some(Screen::CarPlayStandby) => self.springs.standby_w.snap(1.0),
                _ => {}
            }
            if self.carplay_video_ready && self.cp_unblur_elapsed_s >= CARPLAY_UNBLUR_SECS {
                self.cp_enter_from = None;
                self.cp_enter_start_bg_vis = 0.0;
                self.cp_enter_wait_s = 0.0;
            }
        } else if let Some(exit_p) = active_cp_exit {
            let cp_w_now = (1.0 - exit_p).clamp(0.0, 1.0);
            self.springs.cp_w.snap(cp_w_now);
            if self.cp_exit_elapsed_s >= CARPLAY_EXIT_SECS {
                self.cp_exit_to = None;
                self.cp_exit_elapsed_s = 0.0;
                self.springs.cp_w.snap(0.0);
            }
        }

        // Compute 3D projective poses (subtle -3% Z-recede on ACC-OFF exhale; symmetric -130 px / +0.14 rad
        // horizon glide on BOTH `Greenlight -> CarPlay` entry AND `CarPlay -> Greenlight` exit!).
        let exhale_recede = if !self.awake && !self.cold_boot_reveal_armed {
            let wt = ((self.springs.wake.v - 0.48) / 0.50).clamp(0.0, 1.0);
            1.0 - wt
        } else {
            0.0
        };
        let poses = compute_3d_poses_with_transitions(
            &self.springs,
            exhale_recede,
            if unified_cp_entry {
                self.cp_enter_from
            } else {
                None
            },
            unified_cp_p,
            self.cp_exit_to,
        );
        self.springs.cam_roll.target = poses.cam_target_roll;
        self.springs.cam_yaw.target = poses.cam_target_yaw;
        self.springs.cam_pitch.target = poses.cam_target_pitch;
        self.ripple_energy = (self.ripple_energy - dt * 2.8).max(0.0);

        // Emit RequestDeepSleep once ACC-Off sleep exhale completes (NEVER during hardware Reverse!)
        if !self.awake
            && !self.hw_reverse_engaged
            && self.springs.wake.v < 0.015
            && !self.deep_sleep_requested
        {
            self.deep_sleep_requested = true;
            self.push_action(KodoAction::RequestDeepSleep);
        }

        self.sync_frame_from_state(poses, audio_rms);
        &self.frame
    }

    /// Unified Concept #7 visibility scalar (`0.0` hidden, `easeOutCubic(t)` entering, `1.0` shown, `1-t` exiting).
    #[inline]
    pub(crate) fn effective_vol_alpha(&self) -> f32 {
        match self.vol_phase {
            VolHudPhase::Hidden => 0.0,
            VolHudPhase::Entering => ease_out_cubic_01(self.vol_anim_t),
            VolHudPhase::Shown => 1.0,
            VolHudPhase::Exiting => (1.0 - self.vol_anim_t).clamp(0.0, 1.0),
        }
    }

    /// Active stream rendered on the Concept #7 Volume HUD.
    #[inline]
    pub(crate) fn current_vol_hud_stream(&self) -> AudioStream {
        self.vol_hud_stream
            .or(self.latched_vol_stream)
            .unwrap_or(self.active_audio_stream)
    }

    /// Remembered non-muted volume fraction (`0.0..=1.0`) for `stream` (preserves pre-mute Music level
    /// so Concept #7 renders the muted crimson ghost arc and anchors Ignition/Retract at live level).
    #[inline]
    pub(crate) fn current_vol_remembered_norm(&self, stream: AudioStream) -> f32 {
        let level = if stream == AudioStream::Music && self.music_muted && self.vol_music == 0 {
            self.vol_remembered_music
        } else {
            self.stream_volume(stream)
        };
        (level.min(40) as f32) / 40.0
    }

    #[inline]
    pub(crate) fn current_vol_hud_level(&self, stream: AudioStream) -> u8 {
        if self.vol_phase != VolHudPhase::Hidden
            && let Some(disp) = self.vol_hud_display
        {
            return disp.level;
        }
        self.stream_volume(stream)
    }

    #[inline]
    pub(crate) fn current_vol_hud_remembered_norm(&self, stream: AudioStream) -> f32 {
        if self.vol_phase != VolHudPhase::Hidden
            && let Some(disp) = self.vol_hud_display
        {
            return disp.remembered_norm;
        }
        self.current_vol_remembered_norm(stream)
    }

    #[inline]
    pub(crate) fn current_vol_hud_muted(&self, stream: AudioStream) -> bool {
        if self.vol_phase != VolHudPhase::Hidden
            && let Some(disp) = self.vol_hud_display
        {
            return disp.muted;
        }
        stream == AudioStream::Music && (self.music_muted || self.vol_music == 0)
    }

    /// Trigger Concept #7 Kodo Crescent Ignition (280 ms) or seamless mid-retract reversal.
    pub(crate) fn wake_vol_hud(&mut self, dir: i32, muted: bool) {
        self.vol_timer = if muted {
            VOL_HOLD_MUTED_SECS
        } else {
            VOL_HOLD_ACTIVE_SECS
        };
        self.vol_impulse = 1.0;
        self.springs.vol_energy.target = 1.0;
        if dir != 0 {
            self.springs.vol_wave_pulse.target = if dir > 0 { 1.0 } else { -1.0 };
        }
        match self.vol_phase {
            VolHudPhase::Hidden => {
                self.vol_phase = VolHudPhase::Entering;
                self.vol_anim_t = 0.0;
            }
            VolHudPhase::Exiting => {
                self.vol_phase = VolHudPhase::Entering;
                self.vol_anim_t = (1.0 - self.vol_anim_t).clamp(0.0, 1.0);
            }
            VolHudPhase::Entering | VolHudPhase::Shown => {}
        }
    }

    /// Hysteretic Auto Daylight Pearl (`>=168`) <-> Night Smoked (`<=132`) target on video views;
    /// native dark Kodo views remain serene Night Smoked (`pearl_w -> 0.0`).
    pub(crate) fn update_vol_pearl_target(&mut self) {
        let on_video_screen = matches!(self.screen, Screen::CarPlay | Screen::Reverse);
        if !on_video_screen {
            self.vol_pearl_active = false;
        } else if let Some(y) = self.right_edge_luma {
            if y >= VOL_PEARL_ON_LUMA {
                self.vol_pearl_active = true;
            } else if y <= VOL_PEARL_OFF_LUMA {
                self.vol_pearl_active = false;
            }
        } else {
            self.vol_pearl_active = false;
        }
        let target = if self.vol_pearl_active { 1.0 } else { 0.0 };
        self.springs.vol_pearl_w.target = target;
        if self.vol_phase == VolHudPhase::Hidden {
            self.springs.vol_pearl_w.snap(target);
        }
    }
}
