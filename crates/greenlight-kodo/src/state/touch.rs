//! 100% iOS-grade direct-manipulation touch parity engine for Kodo Obsidian v1.3.
//!
//! Mirrors `initTouchParity()` in `index.html` lines 2994–3334 with zero heap allocations:
//! - 1:1 live drag tracking on Home Horizon, Settings Valley, inline Settings sliders,
//!   FM/USB woven silk wave, and active bottom Volume filament.
//! - EMA velocity smoothing + inertial flick projection + momentum handoff into springs.
//! - Mid-glide touch catch on `TouchEventKind::Down`.
//! - Apple `UIScrollView` rubber-band overscroll (`rubber_band`).
//! - 100% tap parity (1-tap cycle rows, top-left `<` back chevron, top-right CarPlay jump,
//!   Home top-left CarPlay jump, 3-bead liquid-mercury tap, FM/USB tabs & presets/tracks).
//! - FMVSS 111 safety rule: touch NEVER dismisses Reverse while hardware reverse is engaged.

use super::data::{
    FM_PRESETS, HOME_ITEMS, HOME_STOP_CARPLAY, SettingRowId, VehicleSettingsGroup, preset_center_x,
    settings_cat_index_at_x,
};
use super::nav::NavRoute;
use super::settings::{SettingsRowTarget, settings_row_screen_y_with_layout};
use super::springs::rubber_band;
use super::{
    AudioSource, AudioStream, BootVeilPhase, FmMode, KodoAction, KodoEngine, LifecycleOpState,
    MaintenanceEditRowKind, MaintenanceServiceId, STANDBY_ROW_PITCH, STANDBY_ROW_TOP, Screen,
    SettingKind, SettingsRowAction, SettingsZone, StandbyMode, TouchEventKind, VOL_TOUCH_Y_BOT,
    VOL_TOUCH_Y_TOP, VehicleTab, VehicleZone, VolHudPhase, ease_out_cubic_01,
    inverse_perceptual_volume_taper,
};
use crate::layout::{
    AUDIO_BOTTOM_SHELF_TOP_Y, DEV_HORIZON_LEFT_MAX_X, DEV_HORIZON_RIGHT_MIN_X, FM_FREQ_MIN,
    FM_FREQ_SPAN, HIT_AUDIO_WAVE, HIT_CARPLAY_OEM_RETURN, HIT_DEV_HORIZON_CENTER, HIT_FM_TAB,
    HIT_HOME_BEADS, HIT_HOME_CARPLAY_STATUS, HIT_HOME_DOWN_BUMP, HIT_HORIZON_BREADCRUMB,
    HIT_MAPS_CARPLAY_STATUS, HIT_MAPS_COMPASS, HIT_MAPS_RECENTER, HIT_MAPS_ZOOM_MINUS,
    HIT_MAPS_ZOOM_PLUS, HIT_MID_CALL_TIMER, HIT_OVERLAY_ACTION_BAND, HIT_PAIRING_HORIZON_CTA,
    HIT_SETTINGS_RAIL, HIT_STANDBY_DEVICE_LIST, HIT_STANDBY_FAULT_CTA, HIT_STANDBY_PAIRING_CTA,
    HIT_SUB_CARPLAY_STATUS, HIT_TOP_BACK, HIT_TOP_BACK_GROUP_TITLE, HIT_USB_TAB,
    HIT_VEHICLE_ECO_CHART_TOGGLE, HIT_VEHICLE_ECO_RESET, HIT_VEHICLE_SUBPAGE_BACK,
    HIT_VEHICLE_TABS, HIT_VOL_CRESCENT, HIT_WARNING_DETAIL_NEXT, HIT_WARNING_DETAIL_PREV,
    HOME_TAP_LEFT_MAX_X, HOME_TAP_RIGHT_MIN_X, PHONE_INLINE_DISMISS_BELOW_DY,
    SETTINGS_ROW_HALF_HIT_H, SLIDER_REST_HIT_X0, SLIDER_REST_HIT_X1, VEHICLE_MAINT_SLIDER_HIT_X0,
    VEHICLE_MAINT_SLIDER_HIT_X1, VEHICLE_MAINT_WARNINGS_ROW, audio_wave_x_to_frac,
    confirm_touch_action_idx, device_dot_index_at, home_bead_index_at_x, phone_inline_action_band,
    slider_expand_x_to_norm, slider_expanded_hit_rect, slider_rest_x_to_norm, top_back_hit_rect,
    usb_track_index_at_x, vehicle_maint_action_at, vehicle_maint_chassis_service_at,
    vehicle_maint_edit_row_at, vehicle_maint_slider_x_to_norm, vehicle_tab_index_at_x_for,
    vehicle_warnings_list_metrics, vehicle_warnings_list_row_at,
};
use crate::tokens::SCREEN_CENTER_X;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum DragMode {
    Tap,
    Vol,
    HomeSwipe,
    DeviceSwipe,
    DeviceDive,
    SetScroll,
    SetSlider,
    VehMaintSlider,
    WarnListScroll,
    FmWave,
    MapPan,
}

/// Vertical drag distance (`160 px`) for 1:1 full `0.0 -> 1.0` Home <-> Device Horizon dive.
const FULL_DIVE_PX: f32 = 160.0;
/// Zero-alloc sliding-window sample ring capacity (`8` samples = `~80 ms` at 100 Hz LVDS).
const TOUCH_SAMPLE_CAP: usize = 8;
/// Sliding-window span (`80 ms`) for release velocity estimation across all touch gestures.
const TOUCH_VEL_WINDOW_S: f64 = 0.080;
/// Minimum preferred window span (`25 ms`) to suppress single-sample capacitive quantization noise.
const TOUCH_VEL_MIN_DT_S: f64 = 0.025;
/// Rejects a final `< 8 ms` lift-jitter micro-sample on finger up when sufficient history exists.
const TOUCH_VEL_LIFT_JITTER_S: f64 = 0.008;
/// Pre-lift idle pause threshold (`65 ms`): pausing finger before lift zeroes release inertia.
const TOUCH_VEL_IDLE_CUTOFF_MS: f64 = 65.0;
/// Maximum Settings inertial coast velocity (`1,200 px/s`; `1200 / 6.5 = ~185 px` coast).
const MAX_SET_FLING_VY: f32 = 1_200.0;
/// Settings exponential coast stop floor (`12 px/s`).
const SET_SCROLL_STOP_VY: f32 = 12.0;

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct TouchSample {
    pub t: f64,
    pub x: f32,
    pub y: f32,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct TouchDrag {
    pub x0: f32,
    pub y0: f32,
    pub x: f32,
    pub y: f32,
    pub last_x: f32,
    pub last_y: f32,
    pub last_t: f64,
    pub samples: [TouchSample; TOUCH_SAMPLE_CAP],
    pub sample_len: usize,
    pub sample_head: usize,
    pub vx: f32,
    pub vy: f32,
    pub moved: bool,
    pub mode: DragMode,
    pub home_start_scroll: f32,
    pub dive_start: f32,
    pub scroll_start_y: f32,
    pub slider_group: Option<VehicleSettingsGroup>,
    pub slider_cat_idx: usize,
    pub slider_row_idx: usize,
    pub started_on_lifecycle_failed: bool,
}

impl TouchDrag {
    fn push_sample(&mut self, t: f64, x: f32, y: f32) {
        self.samples[self.sample_head] = TouchSample { t, x, y };
        self.sample_head = (self.sample_head + 1) % TOUCH_SAMPLE_CAP;
        self.sample_len = (self.sample_len + 1).min(TOUCH_SAMPLE_CAP);
    }

    fn sample_from_newest(&self, back: usize) -> Option<TouchSample> {
        if back >= self.sample_len {
            return None;
        }
        let idx = (self.sample_head + TOUCH_SAMPLE_CAP - 1 - back) % TOUCH_SAMPLE_CAP;
        Some(self.samples[idx])
    }

    /// Estimate velocity (`px/s`) across a 60–80 ms sliding window (`[TouchSample; 8]`).
    /// On release (`for_release == true`), applies a 65 ms pre-lift idle cutoff and skips a
    /// final `< 8 ms` lift-jitter micro-sample whenever `>= 15 ms` of prior motion exists.
    fn window_velocity(&self, now_s: f64, for_release: bool) -> (f32, f32) {
        if self.sample_len < 2 {
            return (0.0, 0.0);
        }
        let Some(newest) = self.sample_from_newest(0) else {
            return (0.0, 0.0);
        };
        if for_release && (now_s - newest.t) * 1000.0 > TOUCH_VEL_IDLE_CUTOFF_MS {
            return (0.0, 0.0);
        }

        let mut end_back = 0usize;
        if for_release
            && self.sample_len >= 3
            && let (Some(prev), Some(oldest_all)) = (
                self.sample_from_newest(1),
                self.sample_from_newest(self.sample_len - 1),
            )
            && (newest.t - prev.t) < TOUCH_VEL_LIFT_JITTER_S
            && (prev.t - oldest_all.t) >= 0.015
        {
            end_back = 1;
        }
        let Some(end) = self.sample_from_newest(end_back) else {
            return (0.0, 0.0);
        };

        let mut best_25ms: Option<TouchSample> = None;
        let mut best_any: Option<TouchSample> = None;
        for back in (end_back + 1)..self.sample_len {
            let Some(cand) = self.sample_from_newest(back) else {
                break;
            };
            let dt = end.t - cand.t;
            if dt > TOUCH_VEL_WINDOW_S {
                break;
            }
            if dt >= 0.004 {
                best_any = Some(cand);
                if dt >= TOUCH_VEL_MIN_DT_S {
                    best_25ms = Some(cand);
                }
            }
        }
        let Some(start) = best_25ms.or(best_any) else {
            if let Some(prev) = self.sample_from_newest(end_back + 1) {
                let dt = (end.t - prev.t) as f32;
                if dt >= 0.004 {
                    return ((end.x - prev.x) / dt, (end.y - prev.y) / dt);
                }
            }
            return (0.0, 0.0);
        };
        let dt = (end.t - start.t) as f32;
        ((end.x - start.x) / dt, (end.y - start.y) / dt)
    }
}

impl KodoEngine {
    pub(crate) fn handle_touch(&mut self, kind: TouchEventKind, x: f32, y: f32, now_s: f64) {
        if self.boot_veil_swallow_touch {
            match kind {
                TouchEventKind::Move => return,
                TouchEventKind::Up | TouchEventKind::Cancel => {
                    self.boot_veil_swallow_touch = false;
                    return;
                }
                TouchEventKind::Down => {
                    self.boot_veil_swallow_touch = false;
                }
            }
        }
        match kind {
            TouchEventKind::Down => self.touch_down(x, y, now_s),
            TouchEventKind::Move => self.touch_move(x, y, now_s),
            TouchEventKind::Up => self.touch_finish(x, y, now_s, false),
            TouchEventKind::Cancel => self.touch_finish(x, y, now_s, true),
        }
    }

    fn is_carplay_return_touch_target(&self, x: f32, y: f32) -> bool {
        if !self.carplay_live || self.confirm.is_some() || self.is_lifecycle_op_blocking_input() {
            return false;
        }
        match self.screen {
            Screen::Home if !self.device_horizon_open && !self.pairing_horizon_open => {
                HIT_HOME_CARPLAY_STATUS.contains_half_open(x, y)
            }
            Screen::Settings | Screen::Fm => {
                HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(x, y)
                    || (self.frame.active_call_secs.is_some() && HIT_MID_CALL_TIMER.contains(x, y))
            }
            Screen::Maps => {
                HIT_MAPS_CARPLAY_STATUS.contains_x_incl_y_excl(x, y)
                    || (self.frame.active_call_secs.is_some() && HIT_MID_CALL_TIMER.contains(x, y))
            }
            Screen::Vehicle => HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(x, y),
            _ => false,
        }
    }

    fn touch_down(&mut self, x: f32, y: f32, now_s: f64) {
        if !self.awake {
            self.set_awake(true);
            return;
        }
        // Any touch on a non-CarPlay native screen (Settings, FM, Maps, Home stops 1..3, or
        // Device/Pairing Horizons) cancels a pending CarPlay auto-foreground so the driver stays
        // cleanly in control of the visible screen — EXCEPT when landing directly on a CarPlay
        // return pill / mid-call pill, so re-tapping CarPlay during post-IDR reveal never aborts
        // the in-flight reclaim between `Touch::Down` and `Touch::Up`.
        if self.pending_carplay_foreground
            && !self.is_carplay_return_touch_target(x, y)
            && (self.screen != Screen::Home
                || self.home_idx != HOME_STOP_CARPLAY
                || self.device_horizon_open
                || self.pairing_horizon_open)
        {
            self.pending_carplay_foreground = false;
        }

        // Mid-glide iOS touch catch: touching while gliding catches right at current visual offset.
        if self.screen == Screen::Home {
            self.springs.home_scroll.vel = 0.0;
            self.springs.dev_pos_s.vel = 0.0;
            self.springs.dive_s.vel = 0.0;
        }
        if self.screen == Screen::Settings && y >= self.settings_list_layout().pane_top_y {
            self.springs.set_scroll_y.vel = 0.0;
            self.set_scroll_inertia_vy = 0.0;
        }
        if self.screen == Screen::Maps {
            // Mid-glide inertial pan catch on touch-down
            self.map_pan_vx_px = 0.0;
            self.map_pan_vy_px = 0.0;
        }

        let mut drag = TouchDrag {
            x0: x,
            y0: y,
            x,
            y,
            last_x: x,
            last_y: y,
            last_t: now_s,
            samples: [TouchSample::default(); TOUCH_SAMPLE_CAP],
            sample_len: 0,
            sample_head: 0,
            vx: 0.0,
            vy: 0.0,
            moved: false,
            mode: DragMode::Tap,
            home_start_scroll: if self.device_horizon_open {
                self.springs.dev_pos_s.v
            } else {
                self.springs.home_scroll.v
            },
            dive_start: self.springs.dive_s.v,
            scroll_start_y: self.springs.set_scroll_y.v,
            slider_group: None,
            slider_cat_idx: 0,
            slider_row_idx: 0,
            started_on_lifecycle_failed: self.screen != Screen::Reverse
                && matches!(self.lifecycle.op_state, LifecycleOpState::Failed { .. }),
        };
        drag.push_sample(now_s, x, y);

        // Priority 1: Direct vertical drag along active Macro Right Crescent (x >= 680, y = 34..=446)
        // (allowed during Reverse even when a non-Reverse confirmation overlay is hidden behind Reverse, P2-5).
        if self.vol_phase != VolHudPhase::Hidden
            && self.effective_vol_alpha() > 0.35
            && HIT_VOL_CRESCENT.contains(x, y)
            && (self.screen == Screen::Reverse
                || (self.confirm.is_none() && !self.is_lifecycle_op_blocking_input()))
        {
            drag.mode = DragMode::Vol;
            drag.moved = true;
            self.drag = Some(drag);
            self.apply_vol_touch_y(y);
            return;
        }

        // Priority 1b (Wave 22B): Any touch outside an active Volume crescent while on Boot Veil
        // immediately disarms boot auto-launch and dissolves Veil (`140 ms`) straight to Home
        // without blindly activating an unseen Home tile!
        if self.boot_veil_phase == BootVeilPhase::Active
            && self.screen == Screen::Home
            && self.confirm.is_none()
            && !self.is_lifecycle_op_blocking_input()
        {
            self.dismiss_boot_veil_to_home(true);
            self.boot_veil_swallow_touch = true;
            return;
        }

        // Step-3 pure-obsidian lifecycle overlay blocks background touch (only [Done] on Failed)
        if self.screen != Screen::Reverse && self.is_lifecycle_op_blocking_input() {
            self.drag = Some(drag);
            return;
        }

        // If Confirmation Overlay is active (and not in Reverse), capture cleanly!
        if self.screen != Screen::Reverse && self.confirm.is_some() {
            self.drag = Some(drag);
            return;
        }

        // Priority 2: Direct horizontal drag on active inline Settings slider
        if self.screen == Screen::Settings && self.has_active_slider_row() {
            let layout = self.settings_list_layout();
            let y_row = layout.row_top + (self.set_row_idx as f32) * layout.row_pitch
                - self.springs.set_scroll_y.v;
            if slider_expanded_hit_rect(y_row).contains(x, y) {
                let target = self.active_settings_target();
                drag.mode = DragMode::SetSlider;
                drag.slider_group = self.active_settings_group();
                drag.slider_cat_idx = self.set_cat_idx;
                drag.slider_row_idx = self.set_row_idx;
                self.drag = Some(drag);
                self.apply_slider_touch_x(target, self.set_row_idx, x);
                return;
            }
        }

        // Priority 2b: Direct horizontal drag on Concept C Maintenance Distance/Time slider
        if self.screen == Screen::Vehicle
            && self.vehicle_tab == VehicleTab::Maintenance
            && self.vehicle_maint_editing
            && (VEHICLE_MAINT_SLIDER_HIT_X0..=VEHICLE_MAINT_SLIDER_HIT_X1).contains(&x)
        {
            let svc = MaintenanceServiceId::from_index(self.vehicle_maint_focus_row);
            let (rows, row_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
            if let Some(er) = vehicle_maint_edit_row_at(x, y, row_count)
                && matches!(
                    rows[er],
                    MaintenanceEditRowKind::DistanceSlider | MaintenanceEditRowKind::TimeSlider
                )
            {
                self.vehicle_zone = VehicleZone::Actions;
                self.vehicle_maint_edit_row = er;
                self.vehicle_maint_adjusting = true;
                drag.mode = DragMode::VehMaintSlider;
                drag.slider_cat_idx = svc.index();
                drag.slider_row_idx = er;
                self.drag = Some(drag);
                self.set_maint_slider_norm(svc, rows[er], vehicle_maint_slider_x_to_norm(x));
                return;
            }
        }

        // Priority 3: Direct touch scrub/tune along FM/USB woven silk wave (when USB has tracks or FM active)
        if self.screen == Screen::Fm
            && HIT_AUDIO_WAVE.contains(x, y)
            && (self.audio_source == AudioSource::Fm || !self.usb_tracks.is_empty())
        {
            drag.mode = DragMode::FmWave;
        }

        self.drag = Some(drag);
    }

    fn touch_move(&mut self, x: f32, y: f32, now_s: f64) {
        let Some(mut drag) = self.drag else {
            return;
        };

        let step_dx = x - drag.last_x;
        let step_dy = y - drag.last_y;
        drag.push_sample(now_s, x, y);
        let (win_vx, win_vy) = drag.window_velocity(now_s, false);
        drag.vx = win_vx;
        drag.vy = win_vy;
        drag.last_x = x;
        drag.last_y = y;
        drag.last_t = now_s;

        let dx = x - drag.x0;
        let dy = y - drag.y0;
        drag.x = x;
        drag.y = y;

        // Never start background Home/Settings drags while Confirm or Step-3 overlay is open!
        if self.screen != Screen::Reverse
            && (self.confirm.is_some() || self.is_lifecycle_op_blocking_input())
        {
            self.drag = Some(drag);
            return;
        }

        if drag.mode == DragMode::Vol {
            self.drag = Some(drag);
            self.apply_vol_touch_y(y);
            return;
        }

        if drag.mode == DragMode::SetSlider {
            if dx.abs() > 4.0 {
                drag.moved = true;
            }
            let target = match drag.slider_group {
                Some(g) => SettingsRowTarget::VehicleGroup(g),
                None => SettingsRowTarget::Category(drag.slider_cat_idx),
            };
            let row_i = drag.slider_row_idx;
            self.drag = Some(drag);
            self.apply_slider_touch_x(target, row_i, x);
            return;
        }

        if drag.mode == DragMode::VehMaintSlider {
            if dx.abs() > 4.0 {
                drag.moved = true;
            }
            let svc = MaintenanceServiceId::from_index(drag.slider_cat_idx);
            let row_i = drag.slider_row_idx;
            let (rows, row_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
            self.drag = Some(drag);
            if row_i < row_count {
                self.set_maint_slider_norm(svc, rows[row_i], vehicle_maint_slider_x_to_norm(x));
            }
            return;
        }

        if drag.mode == DragMode::FmWave {
            if dx.abs() > 6.0 {
                drag.moved = true;
                self.drag = Some(drag);
                self.apply_fm_touch_x(x);
            } else {
                self.drag = Some(drag);
            }
            return;
        }

        if drag.mode == DragMode::MapPan {
            self.apply_map_pan_screen_delta(step_dx, step_dy);
            self.drag = Some(drag);
            return;
        }

        // Detect gesture intent once past 8px threshold
        if drag.mode == DragMode::Tap && (dx.abs() > 8.0 || dy.abs() > 8.0) {
            if self.screen == Screen::Maps && self.map_pack_loaded {
                drag.mode = DragMode::MapPan;
                drag.moved = true;
                self.map_dragging = true;
                self.apply_map_pan_screen_delta(dx, dy);
                self.drag = Some(drag);
                return;
            } else if self.screen == Screen::Home
                && !self.pairing_horizon_open
                && dy.abs() > dx.abs() * 1.15
                && ((!self.device_horizon_open
                    && self.home_idx == HOME_STOP_CARPLAY
                    && self.can_down_bump_devices()
                    && dy < 0.0
                    && (160.0..=640.0).contains(&drag.x0)
                    && (70.0..=405.0).contains(&drag.y0))
                    || (self.device_horizon_open && dy > 0.0 && drag.y0 >= 64.0))
            {
                drag.mode = DragMode::DeviceDive;
                drag.moved = true;
                self.dive_dragging = true;
                self.disarm_boot_auto_launch();
                self.pending_carplay_foreground = false;
                if !self.device_horizon_open {
                    let idx = self.primary_display_device_index().unwrap_or(0);
                    self.dev_idx = idx;
                    self.springs.dev_pos_s.snap(idx as f32);
                }
            } else if self.screen == Screen::Home && dx.abs() > dy.abs() {
                if self.pairing_horizon_open {
                    // Stay calm during Bluetooth pairing view
                } else if self.device_horizon_open {
                    drag.mode = DragMode::DeviceSwipe;
                    drag.moved = true;
                } else {
                    drag.mode = DragMode::HomeSwipe;
                    drag.moved = true;
                    self.home_dragging = true;
                }
            } else if self.screen == Screen::Settings
                && drag.y0 >= self.settings_list_layout().pane_top_y
                && self.expanded_phone_idx.is_none()
            {
                let layout = self.settings_list_layout();
                let hit_i = ((drag.y0 + self.springs.set_scroll_y.v - layout.row_top)
                    / layout.row_pitch)
                    .round() as isize;
                let active_rows = self.active_settings_rows();
                let row_len = active_rows.len() as isize;
                let hit_is_slider = if hit_i >= 0 && hit_i < row_len {
                    let hit_row = active_rows[hit_i as usize];
                    matches!(hit_row.kind, SettingKind::Slider { .. })
                        && self.setting_row_disabled_badge(hit_row.id).is_none()
                } else {
                    false
                };

                if hit_is_slider && dx.abs() > dy.abs() * 1.2 && drag.x0 >= 260.0 {
                    let row_i = hit_i as usize;
                    let target = self.active_settings_target();
                    self.set_zone = SettingsZone::Adjust;
                    self.set_row_idx = row_i;
                    self.sync_settings_scroll(false);
                    drag.mode = DragMode::SetSlider;
                    drag.slider_group = self.active_settings_group();
                    drag.slider_cat_idx = self.set_cat_idx;
                    drag.slider_row_idx = row_i;
                    drag.moved = true;
                    self.drag = Some(drag);
                    self.apply_slider_touch_x(target, row_i, x);
                    return;
                }
                drag.mode = DragMode::SetScroll;
                drag.moved = true;
            } else if self.screen == Screen::Vehicle
                && self.nav_stack.top() == NavRoute::VehicleWarningsList
                && drag.y0 >= 66.0
                && dy.abs() > dx.abs() * 1.1
            {
                let total = super::warnings::build_active_warnings_snapshot(
                    self.warnings_active_mask,
                    self.warnings_list_idx,
                    self.warnings_list_scroll_top,
                    None,
                )
                .count();
                let (_, _, vis_rows) = vehicle_warnings_list_metrics(total);
                if total > vis_rows {
                    drag.mode = DragMode::WarnListScroll;
                    drag.scroll_start_y = self.warnings_list_scroll_top as f32;
                    drag.moved = true;
                }
            }
        }

        if drag.mode == DragMode::DeviceDive {
            let raw = drag.dive_start - dy / FULL_DIVE_PX;
            let s = if raw < 0.0 {
                rubber_band(raw, 0.22).max(-0.08)
            } else if raw > 1.0 {
                (1.0 + rubber_band(raw - 1.0, 0.22)).min(1.08)
            } else {
                raw
            };
            self.springs.dive_s.v = s;
            self.springs.dive_s.target = s;
            self.springs.dive_s.vel = 0.0;
            self.drag = Some(drag);
            return;
        }

        if drag.mode == DragMode::DeviceSwipe {
            let max_stop = self.paired_devices.len() as f32;
            let raw = drag.home_start_scroll - dx / 250.0;
            let s = if raw < 0.0 {
                rubber_band(raw, 0.72)
            } else if raw > max_stop {
                max_stop + rubber_band(raw - max_stop, 0.72)
            } else {
                raw
            };
            self.springs.dev_pos_s.v = s;
            self.springs.dev_pos_s.target = s;
            self.springs.dev_pos_s.vel = ((-drag.vx / 250.0) * 0.35).clamp(-4.0, 4.0);
            let nearest = (s.round() as i32).clamp(0, max_stop as i32) as usize;
            self.dev_idx = nearest;
            self.drag = Some(drag);
            return;
        }

        if drag.mode == DragMode::HomeSwipe {
            // 1:1 live finger-tracked Home Horizon with Apple iOS dampened rubber-band overscroll
            let max_stop = (HOME_ITEMS.len() - 1) as f32;
            let raw = drag.home_start_scroll - dx / 260.0;
            let s = if raw < 0.0 {
                rubber_band(raw, 0.72)
            } else if raw > max_stop {
                max_stop + rubber_band(raw - max_stop, 0.72)
            } else {
                raw
            };
            self.springs.home_scroll.v = s;
            self.springs.home_scroll.target = s;
            self.springs.home_scroll.vel = ((-drag.vx / 260.0) * 0.35).clamp(-4.0, 4.0);
            let dot_clamped = s.clamp(-0.22, max_stop + 0.22);
            self.springs.dot_lead.v = dot_clamped;
            self.springs.dot_lead.target = dot_clamped;
            self.springs.dot_trail.target = dot_clamped;
            let nearest = (s.round() as i32).clamp(0, (HOME_ITEMS.len() - 1) as i32) as usize;
            if nearest != self.home_idx {
                self.home_idx = nearest;
                if nearest != 0 {
                    self.disarm_boot_auto_launch();
                    self.pending_carplay_foreground = false;
                }
            }
            self.sync_home_drag_backdrops();
            self.drag = Some(drag);
            return;
        }

        if drag.mode == DragMode::SetScroll {
            let layout = self.settings_list_layout();
            let row_len = self.active_settings_rows().len();
            let max_px = (row_len.saturating_sub(layout.visible_rows) as f32) * layout.row_pitch;
            let mut next_y = drag.scroll_start_y - dy;
            if next_y < 0.0 {
                next_y = rubber_band(next_y, 220.0);
            } else if next_y > max_px {
                next_y = max_px + rubber_band(next_y - max_px, 220.0);
            }
            self.springs.set_scroll_y.v = next_y;
            self.springs.set_scroll_y.target = next_y;
            self.springs.set_scroll_y.vel = 0.0;
            self.set_scroll_inertia_vy = 0.0;
        }

        if drag.mode == DragMode::WarnListScroll {
            let total = super::warnings::build_active_warnings_snapshot(
                self.warnings_active_mask,
                self.warnings_list_idx,
                self.warnings_list_scroll_top,
                None,
            )
            .count();
            let (_, row_pitch, vis_rows) = vehicle_warnings_list_metrics(total);
            let max_top = total.saturating_sub(vis_rows) as i32;
            let delta_rows = (-dy / row_pitch).round() as i32;
            let next_top = ((drag.scroll_start_y as i32) + delta_rows).clamp(0, max_top) as usize;
            self.warnings_list_scroll_top = next_top;
            if self.warnings_list_idx < next_top {
                self.warnings_list_idx = next_top;
            } else if self.warnings_list_idx >= next_top + vis_rows {
                self.warnings_list_idx = next_top + vis_rows - 1;
            }
        }

        self.drag = Some(drag);
    }

    fn touch_finish(&mut self, x: f32, y: f32, now_s: f64, is_cancel: bool) {
        let Some(d) = self.drag.take() else {
            return;
        };
        self.home_dragging = false;
        self.dive_dragging = false;
        self.map_dragging = false;

        let (rel_vx, rel_vy) = if is_cancel {
            (0.0, 0.0)
        } else {
            d.window_velocity(now_s, true)
        };

        match d.mode {
            DragMode::Vol => return,
            DragMode::MapPan => {
                // Smooth iOS inertial deceleration on 1-finger map drag release (#24)
                self.map_pan_vx_px = rel_vx.clamp(-2000.0, 2000.0);
                self.map_pan_vy_px = rel_vy.clamp(-2000.0, 2000.0);
                return;
            }
            DragMode::DeviceDive => {
                let s = self.springs.dive_s.v;
                let commit_open = if is_cancel {
                    self.device_horizon_open
                } else if !self.device_horizon_open {
                    s >= 0.35 || (rel_vy <= -380.0 && s >= 0.08)
                } else {
                    !(s <= 0.65 || (rel_vy >= 380.0 && s <= 0.92))
                };
                self.device_horizon_open = commit_open;
                self.pairing_horizon_open = false;
                self.springs.dive_s.target = if commit_open { 1.0 } else { 0.0 };
                self.springs.pairing_morph_s.target = 0.0;
                self.springs.dive_s.vel = (-rel_vy / FULL_DIVE_PX).clamp(-8.0, 8.0) * 0.85;
                return;
            }
            DragMode::DeviceSwipe => {
                let max_stop = self.paired_devices.len() as i32;
                let vel_stops = (-rel_vx / 250.0).clamp(-10.0, 10.0);
                let projected = self.springs.dev_pos_s.v + vel_stops * 0.22;
                let target_idx = (projected.round() as i32).clamp(0, max_stop) as usize;
                self.dev_idx = target_idx;
                self.springs.dev_pos_s.target = target_idx as f32;
                self.springs.dev_pos_s.vel = vel_stops;
                return;
            }
            DragMode::HomeSwipe => {
                // iOS inertial flick velocity projection + momentum handoff into spring
                let vel_stops = (-rel_vx / 260.0).clamp(-10.0, 10.0);
                let projected = self.springs.home_scroll.v + vel_stops * 0.22;
                let target_idx =
                    (projected.round() as i32).clamp(0, (HOME_ITEMS.len() - 1) as i32) as usize;
                self.home_idx = target_idx;
                if target_idx != 0 {
                    self.disarm_boot_auto_launch();
                }
                self.springs.home_scroll.target = target_idx as f32;
                self.springs.home_scroll.vel = vel_stops;
                self.springs.dot_lead.target = target_idx as f32;
                self.springs.dot_lead.vel = vel_stops * 1.15;
                self.springs.dot_trail.target = target_idx as f32;
                return;
            }
            DragMode::SetScroll => {
                // True iOS exponential decay coast (`v0` capped at `1,200 px/s`, `exp(-6.5 * dt)`):
                // leaves `set_zone` and `set_row_idx` untouched and cushions overscroll via spring.
                let layout = self.settings_list_layout();
                let row_len = self.active_settings_rows().len();
                let max_top = row_len.saturating_sub(layout.visible_rows);
                let max_px = (max_top as f32) * layout.row_pitch;
                let cur_y = self.springs.set_scroll_y.v;
                let vel_y = (-rel_vy).clamp(-MAX_SET_FLING_VY, MAX_SET_FLING_VY);
                if cur_y < 0.0 || cur_y > max_px {
                    let edge_y = cur_y.clamp(0.0, max_px);
                    self.set_scroll_idx = if edge_y <= 0.0 { 0 } else { max_top };
                    self.springs.set_scroll_y.target = edge_y;
                    self.springs.set_scroll_y.vel = vel_y * 0.35;
                    self.set_scroll_inertia_vy = 0.0;
                } else if !is_cancel && vel_y.abs() >= SET_SCROLL_STOP_VY {
                    self.springs.set_scroll_y.target = cur_y;
                    self.springs.set_scroll_y.vel = 0.0;
                    self.set_scroll_inertia_vy = vel_y;
                } else {
                    self.set_scroll_idx = ((cur_y / layout.row_pitch).round() as isize)
                        .clamp(0, max_top as isize)
                        as usize;
                    self.springs.set_scroll_y.target = cur_y;
                    self.springs.set_scroll_y.vel = 0.0;
                    self.set_scroll_inertia_vy = 0.0;
                }
                return;
            }
            DragMode::SetSlider => {
                // Dragged or tapped live on active slider — stay in adjust until outside tap or Push/Back
                return;
            }
            DragMode::VehMaintSlider => {
                self.vehicle_maint_adjusting = false;
                return;
            }
            DragMode::WarnListScroll => return,
            DragMode::FmWave if d.moved => return,
            DragMode::FmWave | DragMode::Tap => {}
        }

        let tap_dx = x - d.x0;
        let tap_dy = y - d.y0;
        if is_cancel || (tap_dx * tap_dx + tap_dy * tap_dy) > (22.0 * 22.0) {
            return;
        }

        // Clean TAP dispatch (100% Touch Parity!)
        if self.screen == Screen::Reverse {
            // FMVSS 111 safety rule: never dismiss Reverse via touchscreen while hardware reverse is active!
            if !self.hw_reverse_engaged {
                let target = self.prev_screen;
                self.exit_reverse_to(target);
            }
            return;
        }

        // Step-3 pure-obsidian lifecycle overlay: only a fresh tap starting on Failed [Done]
        // (y0>=330, y>=330) dismisses — releasing a 2.0 s hold finger that just transitioned to
        // Failed NEVER accidentally dismisses the error before the driver reads it!
        if self.is_lifecycle_op_blocking_input() {
            if d.started_on_lifecycle_failed
                && HIT_OVERLAY_ACTION_BAND.contains(d.x0, d.y0)
                && HIT_OVERLAY_ACTION_BAND.contains(x, y)
            {
                self.try_dismiss_lifecycle_failure();
            }
            return;
        }

        // B3 Spatial-Split Focus Confirmation / USB Overlay touch parity:
        // Right-column 78 px vertical rows with same-row touch-down == touch-up drag-across guard.
        // Wave 32 invariant: tapping top-left `<` back zone also routes straight into `navigate_back()`.
        if let Some(kind) = self.confirm {
            let back_rect = top_back_hit_rect(self.screen).unwrap_or(HIT_TOP_BACK);
            if back_rect.contains_half_open(d.x0, d.y0) && back_rect.contains_half_open(x, y) {
                self.navigate_back();
                return;
            }
            let count = kind.action_count();
            if let (Some(down_idx), Some(up_idx)) = (
                confirm_touch_action_idx(count, d.x0, d.y0),
                confirm_touch_action_idx(count, x, y),
            ) && down_idx == up_idx
            {
                self.set_confirm_focus_idx(up_idx);
                if up_idx == 0 {
                    self.cancel_confirm();
                } else {
                    self.confirm_focused_overlay();
                }
            }
            return;
        }

        // Wave 32 Hard Invariant (Impossible to Diverge): EVERY top-left `<` back chevron tap on
        // EVERY screen routes unconditionally into the EXACT SAME `navigate_back()` called by
        // `HardKey::Back` — zero per-screen ad-hoc jump-to-Home shortcuts anywhere in `touch.rs`!
        if let Some(back_rect) = top_back_hit_rect(self.screen)
            && back_rect.contains_half_open(d.x0, d.y0)
            && back_rect.contains_half_open(x, y)
        {
            self.navigate_back();
            return;
        }

        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlay => {
                if x < HIT_CARPLAY_OEM_RETURN.x1 && y > HIT_CARPLAY_OEM_RETURN.y0 {
                    self.disarm_boot_auto_launch();
                    self.go_screen(Screen::Home);
                }
            }
            Screen::CarPlayStandby => {
                match self.standby_mode {
                    StandbyMode::Pairing => {
                        // Bottom open-space action ("Cancel" / "Pair Again")
                        if HIT_STANDBY_PAIRING_CTA.contains(x, y) {
                            self.cmd_push();
                        }
                    }
                    StandbyMode::DeviceList => {
                        if HIT_STANDBY_DEVICE_LIST.contains(x, y) {
                            let row_count = self.paired_devices.len() + 1;
                            let scroll_top = self.standby_row_idx.saturating_sub(3);
                            let vis_i =
                                ((y - STANDBY_ROW_TOP) / STANDBY_ROW_PITCH).round() as isize;
                            if (0..4).contains(&vis_i) {
                                let idx = scroll_top + (vis_i as usize);
                                if idx < row_count {
                                    self.standby_row_idx = idx;
                                    if idx < self.paired_devices.len() {
                                        if self.is_device_carplay_connecting(idx) {
                                            self.cancel_connecting_device();
                                        } else if self.is_device_carplay_connected(idx) {
                                            self.go_screen(Screen::CarPlay);
                                        } else {
                                            self.initiate_connect_device(idx, true);
                                        }
                                    } else {
                                        self.start_pairing_horizon(Screen::Home, false);
                                    }
                                }
                            }
                        }
                    }
                    StandbyMode::Fault => {
                        // Centered "Retry CarPlay" action (y=382, touch target y>=330)
                        if HIT_STANDBY_FAULT_CTA.contains(x, y) {
                            self.cmd_push();
                        }
                    }
                }
            }
            Screen::Maps => {
                // Mid-call top-center timer tap target (140x64 centered at 400,34) jumps straight to CarPlay (P2-1)
                if self.frame.active_call_secs.is_some()
                    && self.carplay_live
                    && HIT_MID_CALL_TIMER.contains(x, y)
                {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Top-right CarPlay quick-return dot / Wi-Fi
                if HIT_MAPS_CARPLAY_STATUS.contains_x_incl_y_excl(x, y) && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                if !self.map_pack_loaded {
                    return;
                }
                // Quiet right-margin single-finger touch zoom ("+" at 758,212; "-" at 758,268; 56x56 hit)
                if HIT_MAPS_ZOOM_PLUS.contains(x, y) {
                    self.nudge_map_zoom(1.0);
                    return;
                }
                if HIT_MAPS_ZOOM_MINUS.contains(x, y) {
                    self.nudge_map_zoom(-1.0);
                    return;
                }
                // Bottom-right Compass (758,446; 72x68 hit) toggles Heading-Up <-> North-Up
                if HIT_MAPS_COMPASS.contains(x, y) {
                    self.toggle_map_orientation();
                    return;
                }
                // Bottom-center "Recenter" (400,446; 180x64 hit) when panned off vehicle
                if self.map_panned && HIT_MAPS_RECENTER.contains(x, y) {
                    self.recenter_map();
                }
            }
            Screen::Vehicle => {
                // Top-right live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(x, y) && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                match self.nav_stack.top() {
                    NavRoute::VehicleWarningsList => {
                        if HIT_VEHICLE_SUBPAGE_BACK.contains_half_open(d.x0, d.y0)
                            && HIT_VEHICLE_SUBPAGE_BACK.contains_half_open(x, y)
                        {
                            self.navigate_back();
                            return;
                        }
                        let snap = super::warnings::build_active_warnings_snapshot(
                            self.warnings_active_mask,
                            self.warnings_list_idx,
                            self.warnings_list_scroll_top,
                            self.warnings_detail_id,
                        );
                        let total = snap.count();
                        if total > 0 {
                            let (_, _, vis_rows) = vehicle_warnings_list_metrics(total);
                            let vis_count =
                                total.saturating_sub(snap.list_scroll_top).min(vis_rows);
                            if let Some(vis_i) =
                                vehicle_warnings_list_row_at(x, y, vis_count, total)
                                && vehicle_warnings_list_row_at(d.x0, d.y0, vis_count, total)
                                    == Some(vis_i)
                            {
                                let abs_i = snap.list_scroll_top + vis_i;
                                if let Some(&id) = snap.as_slice().get(abs_i) {
                                    self.open_vehicle_warning_detail(id);
                                }
                            }
                        }
                        return;
                    }
                    NavRoute::VehicleWarningDetail(_) => {
                        if HIT_VEHICLE_SUBPAGE_BACK.contains_half_open(d.x0, d.y0)
                            && HIT_VEHICLE_SUBPAGE_BACK.contains_half_open(x, y)
                        {
                            self.navigate_back();
                            return;
                        }
                        if HIT_WARNING_DETAIL_PREV.contains_half_open(d.x0, d.y0)
                            && HIT_WARNING_DETAIL_PREV.contains_half_open(x, y)
                        {
                            self.step_warning_detail(-1);
                            return;
                        }
                        if HIT_WARNING_DETAIL_NEXT.contains_half_open(d.x0, d.y0)
                            && HIT_WARNING_DETAIL_NEXT.contains_half_open(x, y)
                        {
                            self.step_warning_detail(1);
                            return;
                        }
                        return;
                    }
                    _ => {}
                }
                // Single-row top-bar Vehicle tabs (equipment-honest 3-tab or 2-tab layout;
                // tapping Maintenance while in detail pops cleanly back to the 4 Maintenance rows!)
                if HIT_VEHICLE_TABS.contains(x, y) {
                    if let Some(tab_idx) = vehicle_tab_index_at_x_for(x, self.vehicle_has_ieloop())
                    {
                        self.select_vehicle_tab(VehicleTab::from_index(tab_idx));
                    }
                    return;
                }
                match self.vehicle_tab {
                    VehicleTab::IEloop => {}
                    VehicleTab::Economy => {
                        if HIT_VEHICLE_ECO_CHART_TOGGLE.contains(x, y) {
                            self.vehicle_zone = VehicleZone::Actions;
                            self.vehicle_action_idx = 0;
                            self.toggle_vehicle_eco_chart_view();
                        } else if HIT_VEHICLE_ECO_RESET.contains(x, y) {
                            self.vehicle_zone = VehicleZone::Actions;
                            self.vehicle_action_idx = 1;
                            self.request_vehicle_avg_fuel_reset();
                        }
                    }
                    VehicleTab::Maintenance => {
                        // Left-half top-down Mazda3 chassis tap selects matching service
                        if let Some(svc_idx) = vehicle_maint_chassis_service_at(x, y) {
                            self.vehicle_zone = VehicleZone::Actions;
                            self.vehicle_maint_focus_row = svc_idx;
                            self.vehicle_action_idx = svc_idx;
                            self.vehicle_maint_edit_row = 0;
                            self.vehicle_maint_adjusting = false;
                            if self.vehicle_maint_editing {
                                self.nav_stack.replace_top(NavRoute::VehicleMaintDetail(
                                    MaintenanceServiceId::from_index(svc_idx),
                                ));
                            }
                            return;
                        }
                        if self.vehicle_maint_editing {
                            let svc =
                                MaintenanceServiceId::from_index(self.vehicle_maint_focus_row);
                            let (_, row_count) = self.vehicle_tel.maint_schedules.edit_rows(svc);
                            if let Some(er) = vehicle_maint_edit_row_at(x, y, row_count) {
                                self.vehicle_zone = VehicleZone::Actions;
                                self.activate_maint_edit_row(svc, er);
                            }
                        } else if let Some(idx) = vehicle_maint_action_at(x, y) {
                            if idx == VEHICLE_MAINT_WARNINGS_ROW {
                                self.open_vehicle_warnings_list();
                            } else {
                                self.open_vehicle_maint_detail(MaintenanceServiceId::from_index(
                                    idx,
                                ));
                            }
                        }
                    }
                }
            }
            Screen::Home => {
                // In-Place Bloomed Pairing Horizon touch parity
                if self.pairing_horizon_open {
                    if HIT_HORIZON_BREADCRUMB.contains_x_incl_y_excl(x, y) {
                        self.exit_pairing_horizon();
                    } else if HIT_PAIRING_HORIZON_CTA.contains(x, y) {
                        self.cmd_push();
                    }
                    return;
                }
                // Spatial Device Horizon touch parity (NO top-left `<`; top-center "CarPlay" lifts back!)
                if self.device_horizon_open {
                    if HIT_HORIZON_BREADCRUMB.contains_x_incl_y_excl(x, y) {
                        self.close_device_horizon(false);
                        return;
                    }
                    let stops_len = self.paired_devices.len() + 1;
                    if let Some(idx) = device_dot_index_at(x, y, stops_len) {
                        self.dev_idx = idx;
                        return;
                    }
                    if x < DEV_HORIZON_LEFT_MAX_X {
                        self.cmd_rotate(-1);
                    } else if x > DEV_HORIZON_RIGHT_MIN_X {
                        self.cmd_rotate(1);
                    } else if HIT_DEV_HORIZON_CENTER.contains(x, y) {
                        self.cmd_push();
                    }
                    return;
                }
                // Top-left live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if HIT_HOME_CARPLAY_STATUS.contains_half_open(x, y) && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Stop 0 below-horizon phone/⌄ cue triggers exact same Down-Bump into Spatial Device Horizon!
                if self.home_idx == HOME_STOP_CARPLAY
                    && self.can_down_bump_devices()
                    && HIT_HOME_DOWN_BUMP.contains(x, y)
                {
                    self.open_device_horizon();
                    return;
                }
                // Bottom 4-bead liquid-mercury indicator jumps straight to stop 0..3
                if HIT_HOME_BEADS.contains(x, y) {
                    let b = home_bead_index_at_x(x, HOME_ITEMS.len());
                    self.home_idx = b;
                    if b != 0 {
                        self.disarm_boot_auto_launch();
                        self.pending_carplay_foreground = false;
                    }
                    return;
                }
                if x < HOME_TAP_LEFT_MAX_X {
                    self.cmd_rotate(-1);
                } else if x > HOME_TAP_RIGHT_MIN_X {
                    self.cmd_rotate(1);
                } else {
                    self.cmd_push();
                }
            }
            Screen::Settings => {
                // Inside a SettingsGroup sub-page, tapping the flush-left `< <Group Name>` header
                // also routes straight into the single `navigate_back()` SSOT (clear of mid-call timer).
                if self.active_settings_group().is_some()
                    && HIT_TOP_BACK_GROUP_TITLE.contains_half_open(d.x0, d.y0)
                    && HIT_TOP_BACK_GROUP_TITLE.contains_half_open(x, y)
                {
                    self.navigate_back();
                    return;
                }
                // Mid-call top-center timer tap target (140x64 centered at 400,34) jumps straight to CarPlay
                if self.frame.active_call_secs.is_some()
                    && self.carplay_live
                    && HIT_MID_CALL_TIMER.contains(x, y)
                {
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Top-right live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(x, y) && self.carplay_live {
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                let layout = self.settings_list_layout();
                // Settings -> Phones Inline Expanded Row touch parity (x < 400 left action, x >= 400 instant Forget, outside collapses)
                if let Some(exp_dev) = self.expanded_phone_idx {
                    let rows = self.active_settings_rows();
                    if let Some(exp_row_i) = rows
                        .iter()
                        .position(|r| r.id == SettingRowId::CarPlayPairedDevice(exp_dev))
                    {
                        let exp_e =
                            ease_out_cubic_01(self.springs.phone_expand_s.v.clamp(0.0, 1.0));
                        let exp_y = settings_row_screen_y_with_layout(
                            rows,
                            exp_row_i,
                            Some(exp_dev),
                            exp_e,
                            self.springs.set_scroll_y.v,
                            layout,
                        );
                        if phone_inline_action_band(exp_y).contains(x, y) {
                            self.phone_inline_action = if x < SCREEN_CENTER_X { 0 } else { 1 };
                            self.springs.phone_inline_action_s.target =
                                self.phone_inline_action as f32;
                            self.execute_expanded_phone_action();
                            return;
                        }
                        if y < exp_y - SETTINGS_ROW_HALF_HIT_H
                            || y > exp_y + PHONE_INLINE_DISMISS_BELOW_DY
                        {
                            self.collapse_expanded_phone(false);
                            return;
                        }
                    } else {
                        self.collapse_expanded_phone(false);
                    }
                    return;
                }
                // If adjusting an inline slider, tapping outside its row commits cleanly
                if self.has_active_slider_row() {
                    let y_row = layout.row_top + (self.set_row_idx as f32) * layout.row_pitch
                        - self.springs.set_scroll_y.v;
                    if slider_expanded_hit_rect(y_row).contains(x, y) {
                        let target = self.active_settings_target();
                        self.apply_slider_touch_x(target, self.set_row_idx, x);
                    } else {
                        self.set_zone = SettingsZone::Pane;
                    }
                    return;
                }
                if self.active_settings_group().is_none()
                    && HIT_SETTINGS_RAIL.contains_x_incl_y_excl(x, y)
                {
                    if let Some(i) = settings_cat_index_at_x(x, self.settings.len()) {
                        self.collapse_expanded_phone(true);
                        self.set_cat_idx = i;
                        self.set_row_idx = 0;
                        self.set_scroll_idx = 0;
                        self.set_zone = SettingsZone::Rail;
                        self.nav_stack
                            .reset_to(NavRoute::Settings(self.current_settings_cat_id()));
                        self.sync_settings_scroll(true);
                    }
                } else if y >= layout.pane_top_y {
                    let i = ((y + self.springs.set_scroll_y.v - layout.row_top) / layout.row_pitch)
                        .round() as isize;
                    let row_len = self.active_settings_rows().len() as isize;
                    if i >= 0 && i < row_len {
                        let target = self.active_settings_target();
                        let row_i = i as usize;
                        self.set_zone = SettingsZone::Pane;
                        self.set_row_idx = row_i;
                        self.sync_settings_scroll(false);

                        let row = self.active_settings_rows()[row_i];
                        match row.kind {
                            SettingKind::Toggle { on } => {
                                let new_on = !on;
                                self.set_row_toggle_in(target, row_i, new_on);
                            }
                            SettingKind::Cycle { options, idx } => {
                                // 1-tap touch cycle — zero modal trap!
                                let new_idx = (idx + 1) % options.len();
                                self.set_row_cycle_in(target, row_i, new_idx);
                            }
                            SettingKind::Slider { min, max, step, .. } => {
                                if let Some(badge) = self.setting_row_disabled_badge(row.id) {
                                    self.set_status_notice_for(
                                        Self::vehicle_setting_block_notice(badge),
                                        3.0,
                                    );
                                } else {
                                    self.set_zone = SettingsZone::Adjust;
                                    if (SLIDER_REST_HIT_X0..=SLIDER_REST_HIT_X1).contains(&x) {
                                        let norm = slider_rest_x_to_norm(x);
                                        let raw = (min as f32) + norm * ((max - min) as f32);
                                        let snapped = ((raw / (step as f32)).round() as i32 * step)
                                            .clamp(min, max);
                                        self.set_row_slider_in(target, row_i, snapped);
                                    }
                                }
                            }
                            SettingKind::Action { action, .. } => {
                                if let SettingsRowAction::ConnectPairedDevice(dev_idx) = action {
                                    self.expand_settings_phone_row(dev_idx);
                                } else {
                                    self.activate_settings_action(action);
                                }
                            }
                            SettingKind::Info { .. } => {}
                        }
                    }
                }
            }
            Screen::Fm => {
                // Mid-call top-center timer tap target (140x64 centered at 400,34) jumps straight to CarPlay
                if self.frame.active_call_secs.is_some()
                    && self.carplay_live
                    && HIT_MID_CALL_TIMER.contains(x, y)
                {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Top-right live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(x, y) && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                if HIT_FM_TAB.contains_half_open(x, y) {
                    self.set_audio_source(AudioSource::Fm);
                    return;
                }
                if HIT_USB_TAB.contains_half_open(x, y) {
                    self.set_audio_source(AudioSource::Usb);
                    return;
                }

                if self.audio_source == AudioSource::Usb {
                    if self.usb_tracks.is_empty() {
                        return;
                    }
                    if y > AUDIO_BOTTOM_SHELF_TOP_Y {
                        if let Some(i) = usb_track_index_at_x(x, self.usb_tracks.len()) {
                            self.usb_idx = i;
                            self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
                        }
                    } else if HIT_AUDIO_WAVE.contains(x, y) {
                        self.apply_fm_touch_x(x);
                    } else {
                        self.usb_playing = !self.usb_playing;
                        self.push_action(KodoAction::UsbSetPlaying(self.usb_playing));
                    }
                    return;
                }

                if y > AUDIO_BOTTOM_SHELF_TOP_Y {
                    let mut best = 0usize;
                    let mut best_d = f32::MAX;
                    for i in 0..FM_PRESETS.len() {
                        let d = (x - preset_center_x(i)).abs();
                        if d < best_d {
                            best_d = d;
                            best = i;
                        }
                    }
                    self.fm_mode = FmMode::Presets;
                    self.preset_idx = best;
                    self.set_tuned_freq(FM_PRESETS[best].freq);
                } else if HIT_AUDIO_WAVE.contains(x, y) {
                    self.apply_fm_touch_x(x);
                }
            }
        }
    }

    fn apply_fm_touch_x(&mut self, x: f32) {
        if self.audio_source == AudioSource::Usb {
            if let Some(trk) = self.usb_tracks.get_mut(self.usb_idx) {
                let max_pos = (trk.dur_s - 1.0).max(0.0);
                trk.pos_s = (audio_wave_x_to_frac(x) * trk.dur_s).clamp(0.0, max_pos);
            }
        } else {
            let pct = audio_wave_x_to_frac(x).clamp(0.02, 0.98);
            let raw_freq = FM_FREQ_MIN + pct * FM_FREQ_SPAN;
            let odd_tenth = (((raw_freq - 0.1) * 5.0).round() / 5.0 + 0.1).clamp(87.9, 107.9);
            let new_freq = (odd_tenth * 10.0).round() / 10.0;
            self.fm_mode = FmMode::FineTune;
            if let Some(m_idx) = FM_PRESETS
                .iter()
                .position(|p| (p.freq - new_freq).abs() < 0.06)
            {
                self.preset_idx = m_idx;
            }
            self.set_tuned_freq(new_freq);
        }
    }

    fn apply_slider_touch_x(&mut self, target: SettingsRowTarget, row_idx: usize, x: f32) {
        let row = match target {
            SettingsRowTarget::Category(cat_idx) => self
                .settings
                .get(cat_idx)
                .and_then(|cat| cat.rows.get(row_idx))
                .copied(),
            SettingsRowTarget::VehicleGroup(group) => {
                self.vehicle_group_rows[group.index()].get(row_idx).copied()
            }
        };
        let Some(row) = row else {
            return;
        };
        if let SettingKind::Slider { min, max, step, .. } = row.kind {
            let norm = slider_expand_x_to_norm(x);
            let raw = (min as f32) + norm * ((max - min) as f32);
            let snapped = ((raw / (step as f32)).round() as i32 * step).clamp(min, max);
            self.set_row_slider_in(target, row_idx, snapped);
        }
    }

    fn apply_vol_touch_y(&mut self, y: f32) {
        // Pure UI touch-drag projection on the right crescent (0..=40): emits `KodoAction::SetVolume`
        // directly to Layer 1 (`mzdd`), which owns stream clamping/floors and echoes back `EvtVolumeUi`.
        let was_hidden = self.vol_phase == VolHudPhase::Hidden;
        let prev_hud_stream = self.current_vol_hud_stream();
        let s = self.latched_vol_stream.unwrap_or(self.active_audio_stream);
        let stream_changed = !was_hidden && prev_hud_stream != s;
        self.vol_hud_stream = Some(s);
        self.latched_vol_stream = Some(s);
        let vis_norm =
            ((VOL_TOUCH_Y_BOT - y) / (VOL_TOUCH_Y_BOT - VOL_TOUCH_Y_TOP)).clamp(0.0, 1.0);
        let norm = inverse_perceptual_volume_taper(vis_norm);
        let v = (norm * 40.0).round().clamp(0.0, 40.0) as u8;
        let prev_v = self.stream_volume(s);
        let prev_norm = self.current_vol_remembered_norm(s);
        let prev_muted = self.music_muted;
        let prev_stream_muted =
            s == AudioStream::Music && (self.music_muted || self.vol_music == 0);
        self.set_stream_volume(s, v);
        if s == AudioStream::Music && v > 0 && self.music_muted {
            self.music_muted = false;
        }
        if s == AudioStream::Music && (v > 0 || !self.music_muted) {
            self.vol_remembered_music = v;
        }
        let target_norm = self.current_vol_remembered_norm(s);
        let now_muted = s == AudioStream::Music && (self.music_muted || self.vol_music == 0);
        self.vol_hud_display = Some(super::VolHudDisplaySnapshot {
            level: if now_muted { 0 } else { v },
            remembered_norm: target_norm,
            muted: now_muted,
        });
        if was_hidden || stream_changed {
            self.springs.vol_norm.snap(prev_norm);
            self.springs
                .vol_mute_s
                .snap(if prev_stream_muted { 1.0 } else { 0.0 });
        }
        self.springs.vol_norm.target = target_norm;
        self.springs.vol_mute_s.target = if now_muted { 1.0 } else { 0.0 };
        let dir = if v > prev_v {
            1
        } else if v < prev_v {
            -1
        } else {
            0
        };
        self.wake_vol_hud(dir, now_muted);
        if v != prev_v || (s == AudioStream::Music && self.music_muted != prev_muted) {
            self.push_action(KodoAction::SetVolume {
                stream: s,
                level: v,
                muted: s == AudioStream::Music && self.music_muted,
            });
        }
    }
}
