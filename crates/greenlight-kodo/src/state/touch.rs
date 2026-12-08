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
    preset_center_x, settings_cat_index_at_x, SettingRowId, FM_PRESETS, HOME_ITEMS,
    HOME_STOP_CARPLAY, HOME_STOP_MAPS,
};
use super::settings::settings_row_screen_y;
use super::springs::rubber_band;
use super::{
    ease_out_cubic_01, inverse_perceptual_volume_taper, AudioSource, AudioStream, ConfirmKind,
    FmMode, KodoAction, KodoEngine, LifecycleOpState, Screen, SettingKind, SettingsRowAction,
    SettingsZone, StandbyMode, TouchEventKind, UninstallHoldSource, VolHudPhase, SET_ROW_PITCH,
    SET_ROW_TOP, SET_VISIBLE_ROWS, STANDBY_ROW_PITCH, STANDBY_ROW_TOP, VOL_TOUCH_Y_BOT,
    VOL_TOUCH_Y_TOP,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum DragMode {
    Tap,
    Vol,
    HomeSwipe,
    DeviceSwipe,
    SetScroll,
    SetSlider,
    FmWave,
    MapPan,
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
    pub vx: f32,
    pub vy: f32,
    pub moved: bool,
    pub mode: DragMode,
    pub home_start_scroll: f32,
    pub scroll_start_y: f32,
    pub slider_cat_idx: usize,
    pub slider_row_idx: usize,
    pub started_on_lifecycle_failed: bool,
}

impl KodoEngine {
    pub(crate) fn handle_touch(&mut self, kind: TouchEventKind, x: f32, y: f32, now_s: f64) {
        match kind {
            TouchEventKind::Down => self.touch_down(x, y, now_s),
            TouchEventKind::Move => self.touch_move(x, y, now_s),
            TouchEventKind::Up => self.touch_finish(x, y, now_s, false),
            TouchEventKind::Cancel => self.touch_finish(x, y, now_s, true),
        }
    }

    fn touch_down(&mut self, x: f32, y: f32, now_s: f64) {
        if !self.awake {
            self.set_awake(true);
            return;
        }

        // Mid-glide iOS touch catch: touching while gliding catches right at current visual offset.
        if self.screen == Screen::Home {
            self.springs.home_scroll.vel = 0.0;
            self.springs.dev_pos_s.vel = 0.0;
        }
        if self.screen == Screen::Settings && y >= 142.0 {
            self.springs.set_scroll_y.vel = 0.0;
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
            vx: 0.0,
            vy: 0.0,
            moved: false,
            mode: DragMode::Tap,
            home_start_scroll: if self.device_horizon_open {
                self.springs.dev_pos_s.v
            } else {
                self.springs.home_scroll.v
            },
            scroll_start_y: self.springs.set_scroll_y.v,
            slider_cat_idx: 0,
            slider_row_idx: 0,
            started_on_lifecycle_failed: self.screen != Screen::Reverse
                && matches!(self.lifecycle.op_state, LifecycleOpState::Failed { .. }),
        };

        // Priority 1: Direct vertical drag along active Macro Right Crescent (x >= 680, y = 34..=446)
        // (allowed during Reverse even when a non-Reverse confirmation overlay is hidden behind Reverse, P2-5).
        if self.vol_phase != VolHudPhase::Hidden
            && self.effective_vol_alpha() > 0.35
            && x >= 680.0
            && (34.0..=446.0).contains(&y)
            && (self.screen == Screen::Reverse
                || (self.confirm.is_none() && !self.is_lifecycle_op_blocking_input()))
        {
            drag.mode = DragMode::Vol;
            drag.moved = true;
            self.drag = Some(drag);
            self.apply_vol_touch_y(y);
            return;
        }

        // Step-3 pure-obsidian lifecycle overlay blocks background touch (only [Done] on Failed)
        if self.screen != Screen::Reverse && self.is_lifecycle_op_blocking_input() {
            self.drag = Some(drag);
            return;
        }

        // If Confirmation Overlay is active (and not in Reverse), capture cleanly!
        if self.screen != Screen::Reverse && self.confirm.is_some() {
            if self.confirm == Some(ConfirmKind::UninstallHold) {
                if y >= 340.0 && x >= 400.0 {
                    self.start_uninstall_hold(UninstallHoldSource::Touch);
                } else if y >= 340.0 && x < 400.0 {
                    self.abort_uninstall_hold(false);
                    self.confirm_focus_right = false;
                }
            }
            self.drag = Some(drag);
            return;
        }

        // Priority 2: Direct horizontal drag on active inline Settings slider
        if self.screen == Screen::Settings && self.has_active_slider_row() {
            let y_row = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH
                - self.springs.set_scroll_y.v;
            if (y - y_row).abs() < 34.0 && (270.0..=660.0).contains(&x) {
                drag.mode = DragMode::SetSlider;
                drag.slider_cat_idx = self.set_cat_idx;
                drag.slider_row_idx = self.set_row_idx;
                self.drag = Some(drag);
                self.apply_slider_touch_x(self.set_cat_idx, self.set_row_idx, x);
                return;
            }
        }

        // Priority 3: Direct touch scrub/tune along FM/USB woven silk wave (when USB has tracks or FM active)
        if self.screen == Screen::Fm
            && (210.0..=332.0).contains(&y)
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

        let dt_s = ((now_s - drag.last_t) as f32).max(0.004);
        let step_dx = x - drag.last_x;
        let step_dy = y - drag.last_y;
        let inst_vx = step_dx / dt_s;
        let inst_vy = step_dy / dt_s;
        drag.vx = drag.vx * 0.45 + inst_vx * 0.55;
        drag.vy = drag.vy * 0.45 + inst_vy * 0.55;
        drag.last_x = x;
        drag.last_y = y;
        drag.last_t = now_s;

        let dx = x - drag.x0;
        let dy = y - drag.y0;
        drag.x = x;
        drag.y = y;

        // Abort Touch Hold-to-Uninstall at 0 ms if finger drifts off the right action zone!
        if self.uninstall_hold_source == Some(UninstallHoldSource::Touch) {
            if x < 380.0 || y < 320.0 || self.confirm != Some(ConfirmKind::UninstallHold) {
                self.abort_uninstall_hold(false);
            }
            self.drag = Some(drag);
            return;
        }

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
            let cat_i = drag.slider_cat_idx;
            let row_i = drag.slider_row_idx;
            self.drag = Some(drag);
            self.apply_slider_touch_x(cat_i, row_i, x);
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
                && drag.y0 >= 142.0
                && self.expanded_phone_idx.is_none()
            {
                let hit_i = ((drag.y0 + self.springs.set_scroll_y.v - SET_ROW_TOP) / SET_ROW_PITCH)
                    .round() as isize;
                let row_len = self.settings[self.set_cat_idx].rows.len() as isize;
                let hit_is_slider = if hit_i >= 0 && hit_i < row_len {
                    matches!(
                        self.settings[self.set_cat_idx].rows[hit_i as usize].kind,
                        SettingKind::Slider { .. }
                    )
                } else {
                    false
                };

                if hit_is_slider && dx.abs() > dy.abs() * 1.2 && drag.x0 >= 260.0 {
                    let row_i = hit_i as usize;
                    let cat_i = self.set_cat_idx;
                    self.set_zone = SettingsZone::Adjust;
                    self.set_row_idx = row_i;
                    self.sync_settings_scroll(false);
                    drag.mode = DragMode::SetSlider;
                    drag.slider_cat_idx = cat_i;
                    drag.slider_row_idx = row_i;
                    drag.moved = true;
                    self.drag = Some(drag);
                    self.apply_slider_touch_x(cat_i, row_i, x);
                    return;
                }
                drag.mode = DragMode::SetScroll;
                drag.moved = true;
            }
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
                }
            }
            self.sync_home_drag_backdrops();
            self.drag = Some(drag);
            return;
        }

        if drag.mode == DragMode::SetScroll {
            let row_len = self.settings[self.set_cat_idx].rows.len();
            let max_px = (row_len.saturating_sub(SET_VISIBLE_ROWS) as f32) * SET_ROW_PITCH;
            let mut next_y = drag.scroll_start_y - dy;
            if next_y < 0.0 {
                next_y = rubber_band(next_y, 220.0);
            } else if next_y > max_px {
                next_y = max_px + rubber_band(next_y - max_px, 220.0);
            }
            self.springs.set_scroll_y.v = next_y;
            self.springs.set_scroll_y.target = next_y;
            self.springs.set_scroll_y.vel = 0.0;
            if self.set_zone != SettingsZone::Pane {
                self.set_zone = SettingsZone::Pane;
            }
        }

        self.drag = Some(drag);
    }

    fn touch_finish(&mut self, x: f32, y: f32, now_s: f64, is_cancel: bool) {
        let was_touch_holding = self.uninstall_hold_source == Some(UninstallHoldSource::Touch);
        if was_touch_holding {
            self.abort_uninstall_hold(false);
        }
        let Some(d) = self.drag.take() else {
            return;
        };
        self.home_dragging = false;
        self.map_dragging = false;

        let idle_ms = (now_s - d.last_t) * 1000.0;
        let rel_vx = if is_cancel || idle_ms > 90.0 { 0.0 } else { d.vx };
        let rel_vy = if is_cancel || idle_ms > 90.0 { 0.0 } else { d.vy };

        match d.mode {
            DragMode::Vol => return,
            DragMode::MapPan => {
                // Smooth iOS inertial deceleration on 1-finger map drag release (#24)
                self.map_pan_vx_px = rel_vx.clamp(-2000.0, 2000.0);
                self.map_pan_vy_px = rel_vy.clamp(-2000.0, 2000.0);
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
                // iOS inertial vertical flick projection + momentum handoff across Settings rows
                let row_len = self.settings[self.set_cat_idx].rows.len();
                let max_top = row_len.saturating_sub(SET_VISIBLE_ROWS);
                let vel_y = (-rel_vy).clamp(-2200.0, 2200.0);
                let proj_y = self.springs.set_scroll_y.v + vel_y * 0.24;
                let snapped_top = ((proj_y / SET_ROW_PITCH).round() as isize)
                    .clamp(0, max_top as isize) as usize;
                self.set_scroll_idx = snapped_top;
                self.springs.set_scroll_y.target = (snapped_top as f32) * SET_ROW_PITCH;
                self.springs.set_scroll_y.vel = vel_y * 0.65;
                if self.set_row_idx < snapped_top {
                    self.set_row_idx = snapped_top;
                } else if self.set_row_idx >= snapped_top + SET_VISIBLE_ROWS {
                    self.set_row_idx =
                        (snapped_top + SET_VISIBLE_ROWS - 1).min(row_len.saturating_sub(1));
                }
                return;
            }
            DragMode::SetSlider => {
                // Dragged or tapped live on active slider — stay in adjust until outside tap or Push/Back
                return;
            }
            DragMode::FmWave if d.moved => return,
            DragMode::FmWave | DragMode::Tap => {}
        }

        if is_cancel {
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
            if d.started_on_lifecycle_failed && d.y0 >= 330.0 && y >= 330.0 {
                self.try_dismiss_lifecycle_failure();
            }
            return;
        }

        // Reusable Zero-Box Focus Confirmation Overlay touch parity:
        // Invisible spacious touch targets x=0..400 (Cancel) & x=400..800 (Confirm) for y>=330.
        if let Some(kind) = self.confirm {
            if kind == ConfirmKind::UninstallHold {
                // Step 2 Hold-to-Uninstall: releasing early from right zone NEVER fires Uninstall,
                // and drifting left off a right-zone hold NEVER accidentally fires Cancel.
                if !was_touch_holding && d.x0 < 400.0 && d.y0 >= 330.0 && y >= 330.0 && x < 400.0 {
                    self.confirm_focus_right = false;
                    self.cancel_confirm();
                }
                return;
            }
            if y >= 330.0 {
                if x < 400.0 {
                    self.confirm_focus_right = false;
                    self.cancel_confirm();
                } else {
                    self.confirm_focus_right = true;
                    self.confirm_focused_overlay();
                }
            }
            return;
        }

        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlay => {
                if x < 84.0 && y > 395.0 {
                    self.disarm_boot_auto_launch();
                    self.go_screen(Screen::Home);
                }
            }
            Screen::CarPlayStandby => {
                // Unified top-left Touch Back chevron (<) returns cleanly to origin screen
                if y < 64.0 && x < 72.0 {
                    if self.standby_mode == StandbyMode::Pairing {
                        self.exit_pairing_screen();
                    } else {
                        self.stop_pairing_if_active();
                        self.go_screen(Screen::Home);
                    }
                    return;
                }
                match self.standby_mode {
                    StandbyMode::Pairing => {
                        // Bottom open-space action ("Cancel" / "Pair Again")
                        if y >= 360.0 {
                            self.cmd_push();
                        }
                    }
                    StandbyMode::DeviceList => {
                        if y >= 178.0 {
                            let row_count = self.paired_devices.len() + 1;
                            let scroll_top = self.standby_row_idx.saturating_sub(3);
                            let vis_i = ((y - STANDBY_ROW_TOP) / STANDBY_ROW_PITCH).round() as isize;
                            if (0..4).contains(&vis_i) {
                                let idx = scroll_top + (vis_i as usize);
                                if idx < row_count {
                                    self.standby_row_idx = idx;
                                    if idx < self.paired_devices.len() {
                                        if self.paired_devices[idx].connecting {
                                            self.cancel_connecting_device();
                                        } else if self.paired_devices[idx].connected
                                            && self.carplay_live
                                        {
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
                        if y >= 330.0 {
                            self.cmd_push();
                        }
                    }
                }
            }
            Screen::Maps => {
                // Unified top-left Touch Back chevron (<) (36,34; 68x64 hit)
                if y < 68.0 && x < 72.0 {
                    self.home_idx = HOME_STOP_MAPS;
                    self.go_screen(Screen::Home);
                    return;
                }
                // Mid-call top-center timer tap target (140x64 centered at 400,34) jumps straight to CarPlay (P2-1)
                if self.frame.active_call_secs.is_some()
                    && self.carplay_live
                    && (330.0..=470.0).contains(&x)
                    && (0.0..=64.0).contains(&y)
                {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Top-right CarPlay quick-return dot / Wi-Fi
                if y < 68.0 && (636.0..=724.0).contains(&x) && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                if !self.map_pack_loaded {
                    return;
                }
                // Quiet right-margin single-finger touch zoom ("+" at 758,212; "-" at 758,268; 56x56 hit)
                if x >= 730.0 && (184.0..=240.0).contains(&y) {
                    self.nudge_map_zoom(1.0);
                    return;
                }
                if x >= 730.0 && (240.0..=296.0).contains(&y) {
                    self.nudge_map_zoom(-1.0);
                    return;
                }
                // Bottom-right Compass (758,446; 72x68 hit) toggles Heading-Up <-> North-Up
                if x >= 720.0 && y >= 412.0 {
                    self.toggle_map_orientation();
                    return;
                }
                // Bottom-center "Recenter" (400,446; 180x64 hit) when panned off vehicle
                if self.map_panned && (310.0..=490.0).contains(&x) && y >= 414.0 {
                    self.recenter_map();
                }
            }
            Screen::Home => {
                // In-Place Bloomed Pairing Horizon touch parity
                if self.pairing_horizon_open {
                    if y < 78.0 && (280.0..=520.0).contains(&x) {
                        self.exit_pairing_horizon();
                    } else if y >= 365.0 {
                        self.cmd_push();
                    }
                    return;
                }
                // Spatial Device Horizon touch parity (NO top-left `<`; top-center "CarPlay" lifts back!)
                if self.device_horizon_open {
                    if y < 78.0 && (280.0..=520.0).contains(&x) {
                        self.close_device_horizon(false);
                        return;
                    }
                    let stops_len = self.paired_devices.len() + 1;
                    if (406.0..=462.0).contains(&y) {
                        let pitch = 26.0f32;
                        let sx = 400.0 - ((stops_len.saturating_sub(1)) as f32 * pitch) * 0.5;
                        let half_span = ((stops_len.saturating_sub(1)) as f32 * pitch) * 0.5 + 24.0;
                        if (x - 400.0).abs() <= half_span {
                            let idx = (((x - sx) / pitch).round() as i32)
                                .clamp(0, stops_len.saturating_sub(1) as i32)
                                as usize;
                            self.dev_idx = idx;
                            return;
                        }
                    }
                    if x < 245.0 {
                        self.cmd_rotate(-1);
                    } else if x > 555.0 {
                        self.cmd_rotate(1);
                    } else if (105.0..=375.0).contains(&y) {
                        self.cmd_push();
                    }
                    return;
                }
                // Top-left live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if y < 64.0 && x < 104.0 && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Stop 0 below-horizon phone/⌄ cue triggers exact same Down-Bump into Spatial Device Horizon!
                if self.home_idx == HOME_STOP_CARPLAY
                    && self.can_down_bump_devices()
                    && (220.0..=580.0).contains(&x)
                    && (295.0..=405.0).contains(&y)
                {
                    self.open_device_horizon();
                    return;
                }
                // Bottom 4-bead liquid-mercury indicator jumps straight to stop 0..3
                if (400.0..=458.0).contains(&y) && (315.0..=485.0).contains(&x) {
                    let max_b = (HOME_ITEMS.len() - 1) as i32;
                    let b = (((x - 346.0) / 36.0).round() as i32).clamp(0, max_b) as usize;
                    self.home_idx = b;
                    if b != 0 {
                        self.disarm_boot_auto_launch();
                    }
                    return;
                }
                if x < 250.0 {
                    self.cmd_rotate(-1);
                } else if x > 550.0 {
                    self.cmd_rotate(1);
                } else {
                    self.cmd_push();
                }
            }
            Screen::Settings => {
                // Unified top-left Touch Back chevron (<): collapses expanded phone row first, else returns to Home
                if y < 64.0 && x < 72.0 {
                    if self.expanded_phone_idx.is_some() {
                        self.collapse_expanded_phone(false);
                        return;
                    }
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                    self.go_screen(Screen::Home);
                    return;
                }
                // Mid-call top-center timer tap target (140x64 centered at 400,34) jumps straight to CarPlay
                if self.frame.active_call_secs.is_some()
                    && self.carplay_live
                    && (330.0..=470.0).contains(&x)
                    && (0.0..=64.0).contains(&y)
                {
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Top-right live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if y < 64.0 && (624.0..=718.0).contains(&x) && self.carplay_live {
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Settings -> Phones Inline Expanded Row touch parity (x < 400 left action, x >= 400 instant Forget, outside collapses)
                if let Some(exp_dev) = self.expanded_phone_idx {
                    let rows = &self.settings[self.set_cat_idx].rows;
                    if let Some(exp_row_i) = rows
                        .iter()
                        .position(|r| r.id == SettingRowId::CarPlayPairedDevice(exp_dev))
                    {
                        let exp_e = ease_out_cubic_01(self.springs.phone_expand_s.v.clamp(0.0, 1.0));
                        let exp_y = settings_row_screen_y(
                            rows,
                            exp_row_i,
                            Some(exp_dev),
                            exp_e,
                            self.springs.set_scroll_y.v,
                        );
                        let act_y = exp_y + 54.0;
                        if (y - act_y).abs() < 34.0 {
                            self.phone_inline_action = if x < 400.0 { 0 } else { 1 };
                            self.springs.phone_inline_action_s.target =
                                self.phone_inline_action as f32;
                            self.execute_expanded_phone_action();
                            return;
                        }
                        if y < exp_y - 34.0 || y > exp_y + 96.0 {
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
                    let y_row = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH
                        - self.springs.set_scroll_y.v;
                    if (y - y_row).abs() < 34.0 && (270.0..=660.0).contains(&x) {
                        self.apply_slider_touch_x(self.set_cat_idx, self.set_row_idx, x);
                    } else {
                        self.set_zone = SettingsZone::Pane;
                    }
                    return;
                }
                if (64.0..142.0).contains(&y) {
                    if let Some(i) = settings_cat_index_at_x(x, self.settings.len()) {
                        self.collapse_expanded_phone(true);
                        self.set_cat_idx = i;
                        self.set_row_idx = 0;
                        self.set_scroll_idx = 0;
                        self.set_zone = SettingsZone::Rail;
                        self.sync_settings_scroll(true);
                    }
                } else if y >= 142.0 {
                    let i = ((y + self.springs.set_scroll_y.v - SET_ROW_TOP) / SET_ROW_PITCH)
                        .round() as isize;
                    let row_len = self.settings[self.set_cat_idx].rows.len() as isize;
                    if i >= 0 && i < row_len {
                        let cat_i = self.set_cat_idx;
                        let row_i = i as usize;
                        self.set_zone = SettingsZone::Pane;
                        self.set_row_idx = row_i;
                        self.sync_settings_scroll(false);

                        let row = self.settings[cat_i].rows[row_i];
                        match row.kind {
                            SettingKind::Toggle { on } => {
                                let new_on = !on;
                                self.set_setting_toggle(cat_i, row_i, new_on);
                            }
                            SettingKind::Cycle { options, idx } => {
                                // 1-tap touch cycle — zero modal trap!
                                let new_idx = (idx + 1) % options.len();
                                self.set_setting_cycle(cat_i, row_i, new_idx);
                            }
                            SettingKind::Slider {
                                min, max, step, ..
                            } => {
                                self.set_zone = SettingsZone::Adjust;
                                if (428.0..=646.0).contains(&x) {
                                    let norm = ((x - 448.0) / 184.0).clamp(0.0, 1.0);
                                    let raw = (min as f32) + norm * ((max - min) as f32);
                                    let snapped = ((raw / (step as f32)).round() as i32 * step)
                                        .clamp(min, max);
                                    self.set_setting_slider(cat_i, row_i, snapped);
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
                // Unified top-left Touch Back chevron (<) returns cleanly to Home
                if y < 64.0 && x < 64.0 {
                    self.go_screen(Screen::Home);
                    return;
                }
                // Mid-call top-center timer tap target (140x64 centered at 400,34) jumps straight to CarPlay
                if self.frame.active_call_secs.is_some()
                    && self.carplay_live
                    && (330.0..=470.0).contains(&x)
                    && (0.0..=64.0).contains(&y)
                {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                // Top-right live CarPlay dot + Wi-Fi jumps straight back into CarPlay
                if y < 64.0 && (624.0..=718.0).contains(&x) && self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                    return;
                }
                if y < 64.0 && (64.0..122.0).contains(&x) {
                    self.set_audio_source(AudioSource::Fm);
                    return;
                }
                if y < 64.0 && (122.0..196.0).contains(&x) {
                    self.set_audio_source(AudioSource::Usb);
                    return;
                }

                if self.audio_source == AudioSource::Usb {
                    if self.usb_tracks.is_empty() {
                        return;
                    }
                    if y > 345.0 {
                        let i = ((x - 115.0) / 190.0).round() as isize;
                        if i >= 0 && (i as usize) < self.usb_tracks.len() {
                            self.usb_idx = i as usize;
                            self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
                        }
                    } else if (210.0..=332.0).contains(&y) {
                        self.apply_fm_touch_x(x);
                    } else {
                        self.usb_playing = !self.usb_playing;
                        self.push_action(KodoAction::UsbSetPlaying(self.usb_playing));
                    }
                    return;
                }

                if y > 345.0 {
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
                } else if (210.0..=332.0).contains(&y) {
                    self.apply_fm_touch_x(x);
                }
            }
        }
    }

    fn apply_fm_touch_x(&mut self, x: f32) {
        if self.audio_source == AudioSource::Usb {
            if let Some(trk) = self.usb_tracks.get_mut(self.usb_idx) {
                let max_pos = (trk.dur_s - 1.0).max(0.0);
                trk.pos_s = (((x - 36.0) / 728.0) * trk.dur_s).clamp(0.0, max_pos);
            }
        } else {
            let pct = ((x - 36.0) / 728.0).clamp(0.02, 0.98);
            let raw_freq = 87.5 + pct * (108.5 - 87.5);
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

    fn apply_slider_touch_x(&mut self, cat_idx: usize, row_idx: usize, x: f32) {
        let Some(cat) = self.settings.get(cat_idx) else {
            return;
        };
        let Some(row) = cat.rows.get(row_idx) else {
            return;
        };
        if let SettingKind::Slider {
            min, max, step, ..
        } = row.kind
        {
            let norm = ((x - 296.0) / 330.0).clamp(0.0, 1.0);
            let raw = (min as f32) + norm * ((max - min) as f32);
            let snapped = ((raw / (step as f32)).round() as i32 * step).clamp(min, max);
            self.set_setting_slider(cat_idx, row_idx, snapped);
        }
    }

    fn apply_vol_touch_y(&mut self, y: f32) {
        let was_hidden = self.vol_phase == VolHudPhase::Hidden;
        let prev_hud_stream = self.current_vol_hud_stream();
        let s = self.latched_vol_stream.unwrap_or(self.active_audio_stream);
        let stream_changed = !was_hidden && prev_hud_stream != s;
        self.latched_vol_stream = Some(s);
        self.vol_hud_stream = Some(s);
        let min_vol: u8 = if s == AudioStream::Music { 0 } else { 4 };
        // Macro Right Crescent vertical span: bottom tip y=436 -> 0.0, top tip y=44 -> 1.0,
        // inverted through the perceptual audio taper so finger position matches visual fill 1:1.
        let vis_norm = ((VOL_TOUCH_Y_BOT - y) / (VOL_TOUCH_Y_BOT - VOL_TOUCH_Y_TOP)).clamp(0.0, 1.0);
        let norm = inverse_perceptual_volume_taper(vis_norm);
        let v = ((norm * 40.0).round() as u8).clamp(min_vol, 40);
        let prev_v = self.stream_volume(s);
        let prev_norm = self.current_vol_remembered_norm(s);
        let prev_muted = self.music_muted;
        let prev_stream_muted = s == AudioStream::Music && (self.music_muted || self.vol_music == 0);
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
            self.springs.vol_mute_s.snap(if prev_stream_muted { 1.0 } else { 0.0 });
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
