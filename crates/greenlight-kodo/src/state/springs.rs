//! Critically-damped spring bank, smoothstep, and Apple iOS rubber-band overscroll math.
//!
//! Exact `k`/`d` constants and `step_spring` formula matching `index.html` lines 807–871.

use super::data::{SETTINGS_CATS, freq_to_x, preset_center_x, settings_cat_x};
use super::{SET_ROW_TOP, STANDBY_ROW_TOP};

/// Standard ignition/ACC-Off exhale wake spring constants (gentle ~700 ms breath).
pub const WAKE_SLEEP_K: f32 = 52.0;
pub const WAKE_SLEEP_D: f32 = 13.5;

/// Cold-boot zero-flash First Breath reveal constants (#43):
/// critically damped (0 overshoot, max = 1.00000), ~280-320 ms bloom synchronized with backlight lift.
pub const WAKE_REVEAL_K: f32 = 280.0;
pub const WAKE_REVEAL_D: f32 = 29.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spring {
    pub v: f32,
    pub vel: f32,
    pub target: f32,
    pub k: f32,
    pub d: f32,
}

impl Spring {
    pub const fn new(val: f32, k: f32, d: f32) -> Self {
        Self {
            v: val,
            vel: 0.0,
            target: val,
            k,
            d,
        }
    }

    pub fn snap(&mut self, val: f32) {
        self.v = val;
        self.target = val;
        self.vel = 0.0;
    }
}

/// Exact spring integrator from `index.html`:
/// `f = (target - v) * k; vel = (vel + f * dt) * exp(-d * dt); v += vel * dt;`
pub fn step_spring(s: &mut Spring, dt: f32) -> f32 {
    let f = (s.target - s.v) * s.k;
    s.vel = (s.vel + f * dt) * (-s.d * dt).exp();
    s.v += s.vel * dt;
    s.v
}

/// Hermite smoothstep matching GLSL `smoothstep(e0, e1, x)` and JS `smoothCurve(e0, e1, x)`.
pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    if (e1 - e0).abs() < 1e-7 {
        return if x >= e1 { 1.0 } else { 0.0 };
    }
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Apple iOS `UIScrollView` dampened rubber-band curve:
/// `sign(over) * (0.55 * |over| * dim) / (dim + 0.55 * |over|)`.
pub fn rubber_band(over: f32, dim: f32) -> f32 {
    if over == 0.0 || dim <= 0.0 {
        return 0.0;
    }
    let a = over.abs();
    over.signum() * ((0.55 * a * dim) / (dim + 0.55 * a))
}

/// Complete bank of 46 critically-damped Kodo UI springs (zero heap allocation).
#[derive(Debug, Clone)]
pub struct KodoSprings {
    pub home_scroll: Spring,
    pub dot_lead: Spring,
    pub dot_trail: Spring,

    // Ignition Wake / ACC-Off Sleep breath
    pub wake: Spring,

    // Driving-Past-the-Horizon 3D Camera Rig
    pub cam_z: Spring,
    pub cam_roll: Spring,
    pub cam_yaw: Spring,
    pub cam_pitch: Spring,
    pub cat_x: Spring,

    // Screen weights
    pub home_w: Spring,
    pub set_w: Spring,
    pub fm_w: Spring,
    pub maps_w: Spring,
    pub vehicle_w: Spring,
    pub map_zoom: Spring,
    pub map_recenter_w: Spring,
    pub standby_w: Spring,
    pub standby_row_y: Spring,
    // Zero-CRUD Spatial Device Horizon, In-Place Pairing & Inline Settings Phone Expansion (Drive #8)
    pub dive_s: Spring,
    pub dev_pos_s: Spring,
    pub pairing_morph_s: Spring,
    pub phone_expand_s: Spring,
    pub phone_inline_action_s: Spring,
    pub confirm_w: Spring,
    pub confirm_focus_y: Spring,
    pub confirm_danger: Spring,
    pub cp_w: Spring,
    pub cp_bg_vis: Spring,
    pub rev_w: Spring,
    pub day_w: Spring,
    pub steer: Spring,

    // Home stop backdrop weights (CarPlay, FM/USB, Maps, Vehicle, Settings)
    pub bg_w0: Spring,
    pub bg_w1: Spring,
    pub bg_w2: Spring,
    pub bg_w3: Spring,
    pub bg_w4: Spring,

    // Native 3-Tab Vehicle App (i-ELOOP / Economy / Maintenance)
    pub vehicle_tab_x: Spring,
    pub vehicle_cap_s: Spring,
    pub vehicle_regen_glow: Spring,
    pub vehicle_supply_glow: Spring,

    // Settings
    pub row_y: Spring,
    pub set_scroll_y: Spring,
    pub scroll_vis: Spring,
    pub rail_act: Spring,
    pub adjust_w: Spring,
    pub takeover_w: Spring,
    pub slider_norm: Spring,

    // FM / USB Audio
    pub usb_w: Spring,
    pub fm_needle_x: Spring,
    pub fm_preset_x: Spring,
    pub fm_fine_w: Spring,
    pub fm_energy: Spring,

    // Volume (Concept #7 Sculpted Right Crescent)
    pub vol_alpha: Spring,
    pub vol_norm: Spring,
    pub vol_energy: Spring,
    pub vol_wave_pulse: Spring,
    pub vol_mute_s: Spring,
    pub vol_pearl_w: Spring,
    pub vol_label_w: Spring,
    pub vol_cr: Spring,
    pub vol_cg: Spring,
    pub vol_cb: Spring,

    // Ambient focus aura
    pub focus_x: Spring,
    pub focus_y: Spring,

    // Atmospheric two-stop colors
    pub c_ar: Spring,
    pub c_ag: Spring,
    pub c_ab: Spring,
    pub c_br: Spring,
    pub c_bg: Spring,
    pub c_bb: Spring,
}

impl Default for KodoSprings {
    fn default() -> Self {
        Self::new()
    }
}

impl KodoSprings {
    pub fn new() -> Self {
        let mut wake = Spring::new(0.0, WAKE_SLEEP_K, WAKE_SLEEP_D);
        // Trigger signature Ignition Wake breath right on boot!
        wake.target = 1.0;

        Self {
            home_scroll: Spring::new(0.0, 195.0, 27.0),
            dot_lead: Spring::new(0.0, 230.0, 26.0),
            dot_trail: Spring::new(0.0, 115.0, 16.0),

            wake,

            cam_z: Spring::new(1.0, 155.0, 24.2),
            cam_roll: Spring::new(0.0, 150.0, 23.5),
            cam_yaw: Spring::new(0.0, 150.0, 23.5),
            cam_pitch: Spring::new(0.0, 150.0, 23.5),
            cat_x: Spring::new(settings_cat_x(0, SETTINGS_CATS.len()), 250.0, 30.5),

            home_w: Spring::new(1.0, 155.0, 24.2),
            set_w: Spring::new(0.0, 155.0, 24.2),
            fm_w: Spring::new(0.0, 155.0, 24.2),
            maps_w: Spring::new(0.0, 155.0, 24.2),
            vehicle_w: Spring::new(0.0, 155.0, 24.2),
            map_zoom: Spring::new(15.0, 220.0, 29.6),
            map_recenter_w: Spring::new(0.0, 180.0, 26.8),
            standby_w: Spring::new(0.0, 155.0, 24.2),
            standby_row_y: Spring::new(STANDBY_ROW_TOP, 210.0, 28.2),
            dive_s: Spring::new(0.0, 180.0, 25.0),
            dev_pos_s: Spring::new(0.0, 165.0, 22.0),
            pairing_morph_s: Spring::new(0.0, 150.0, 22.0),
            phone_expand_s: Spring::new(0.0, 185.0, 23.0),
            phone_inline_action_s: Spring::new(0.0, 210.0, 25.0),
            confirm_w: Spring::new(0.0, 210.0, 28.0),
            confirm_focus_y: Spring::new(201.0, 210.0, 28.2),
            confirm_danger: Spring::new(0.0, 180.0, 25.0),
            // Critically-damped ~250 ms CarPlay rack-focus & smoked glass ambient fade (#43)
            cp_w: Spring::new(0.0, 260.0, 27.5),
            cp_bg_vis: Spring::new(1.0, 220.0, 26.0),
            rev_w: Spring::new(0.0, 999.0, 99.0),
            day_w: Spring::new(0.0, 90.0, 18.0),
            steer: Spring::new(-14.0, 140.0, 22.0),

            bg_w0: Spring::new(1.0, 135.0, 22.0),
            bg_w1: Spring::new(0.0, 135.0, 22.0),
            bg_w2: Spring::new(0.0, 135.0, 22.0),
            bg_w3: Spring::new(0.0, 135.0, 22.0),
            bg_w4: Spring::new(0.0, 135.0, 22.0),

            vehicle_tab_x: Spring::new(crate::layout::VEHICLE_TAB_XS_2[0], 240.0, 29.0),
            vehicle_cap_s: Spring::new(0.0, 95.0, 18.0),
            vehicle_regen_glow: Spring::new(0.0, 110.0, 20.0),
            vehicle_supply_glow: Spring::new(0.0, 110.0, 20.0),

            row_y: Spring::new(SET_ROW_TOP, 210.0, 28.2),
            set_scroll_y: Spring::new(0.0, 210.0, 28.2),
            scroll_vis: Spring::new(0.0, 110.0, 20.0),
            rail_act: Spring::new(1.0, 165.0, 25.0),
            adjust_w: Spring::new(0.0, 185.0, 26.4),
            takeover_w: Spring::new(0.0, 185.0, 26.4),
            slider_norm: Spring::new(0.67, 240.0, 30.0),

            usb_w: Spring::new(0.0, 160.0, 24.0),
            fm_needle_x: Spring::new(freq_to_x(91.5), 220.0, 29.0),
            fm_preset_x: Spring::new(preset_center_x(2), 230.0, 29.0),
            fm_fine_w: Spring::new(0.0, 170.0, 25.0),
            fm_energy: Spring::new(0.74, 90.0, 18.0),

            vol_alpha: Spring::new(0.0, 95.0, 19.0),
            vol_norm: Spring::new(0.60, 210.0, 26.0),
            vol_energy: Spring::new(0.0, 75.0, 16.0),
            vol_wave_pulse: Spring::new(0.0, 140.0, 22.0),
            vol_mute_s: Spring::new(0.0, 210.0, 26.0),
            vol_pearl_w: Spring::new(0.0, 240.0, 31.0),
            vol_label_w: Spring::new(0.0, 160.0, 24.0),
            vol_cr: Spring::new(0.96, 90.0, 18.0),
            vol_cg: Spring::new(0.98, 90.0, 18.0),
            vol_cb: Spring::new(1.00, 90.0, 18.0),

            focus_x: Spring::new(400.0, 180.0, 26.0),
            focus_y: Spring::new(236.0, 180.0, 26.0),

            c_ar: Spring::new(0.22, 30.0, 12.0),
            c_ag: Spring::new(0.56, 30.0, 12.0),
            c_ab: Spring::new(0.42, 30.0, 12.0),
            c_br: Spring::new(0.12, 30.0, 12.0),
            c_bg: Spring::new(0.30, 30.0, 12.0),
            c_bb: Spring::new(0.28, 30.0, 12.0),
        }
    }

    /// Advances every spring by `dt` seconds.
    ///
    /// When `home_dragging` is true, `home_scroll.v` stays 1:1 pinned to the finger while its
    /// banking velocity decays smoothly, and `dot_lead.v` remains locked to the finger.
    /// When `dive_dragging` is true, `dive_s.v` stays 1:1 pinned to the vertical swipe finger.
    pub fn step_all(&mut self, dt: f32, home_dragging: bool, dive_dragging: bool) {
        if home_dragging {
            self.home_scroll.vel *= (-self.home_scroll.d * dt).exp();
            self.home_scroll.v = self.home_scroll.target;
            self.dot_lead.v = self.dot_lead.target;
            self.dot_lead.vel = 0.0;
        } else {
            step_spring(&mut self.home_scroll, dt);
            step_spring(&mut self.dot_lead, dt);
        }
        step_spring(&mut self.dot_trail, dt);

        step_spring(&mut self.wake, dt);

        step_spring(&mut self.cam_z, dt);
        step_spring(&mut self.cam_roll, dt);
        step_spring(&mut self.cam_yaw, dt);
        step_spring(&mut self.cam_pitch, dt);
        step_spring(&mut self.cat_x, dt);

        step_spring(&mut self.home_w, dt);
        step_spring(&mut self.set_w, dt);
        step_spring(&mut self.fm_w, dt);
        step_spring(&mut self.maps_w, dt);
        step_spring(&mut self.vehicle_w, dt);
        step_spring(&mut self.map_zoom, dt);
        step_spring(&mut self.map_recenter_w, dt);
        step_spring(&mut self.standby_w, dt);
        step_spring(&mut self.standby_row_y, dt);
        if dive_dragging {
            self.dive_s.v = self.dive_s.target;
            self.dive_s.vel = 0.0;
        } else {
            step_spring(&mut self.dive_s, dt);
        }
        step_spring(&mut self.dev_pos_s, dt);
        step_spring(&mut self.pairing_morph_s, dt);
        step_spring(&mut self.phone_expand_s, dt);
        step_spring(&mut self.phone_inline_action_s, dt);
        step_spring(&mut self.confirm_w, dt);
        step_spring(&mut self.confirm_focus_y, dt);
        step_spring(&mut self.confirm_danger, dt);
        step_spring(&mut self.cp_w, dt);
        step_spring(&mut self.cp_bg_vis, dt);
        // Note: rev_w is strictly instant 0ms hardware cut — never spring-delayed!
        step_spring(&mut self.day_w, dt);
        step_spring(&mut self.steer, dt);

        step_spring(&mut self.bg_w0, dt);
        step_spring(&mut self.bg_w1, dt);
        step_spring(&mut self.bg_w2, dt);
        step_spring(&mut self.bg_w3, dt);
        step_spring(&mut self.bg_w4, dt);

        step_spring(&mut self.vehicle_tab_x, dt);
        step_spring(&mut self.vehicle_cap_s, dt);
        step_spring(&mut self.vehicle_regen_glow, dt);
        step_spring(&mut self.vehicle_supply_glow, dt);

        step_spring(&mut self.row_y, dt);
        step_spring(&mut self.set_scroll_y, dt);
        step_spring(&mut self.scroll_vis, dt);
        step_spring(&mut self.rail_act, dt);
        step_spring(&mut self.adjust_w, dt);
        step_spring(&mut self.takeover_w, dt);
        step_spring(&mut self.slider_norm, dt);

        step_spring(&mut self.usb_w, dt);
        step_spring(&mut self.fm_needle_x, dt);
        step_spring(&mut self.fm_preset_x, dt);
        step_spring(&mut self.fm_fine_w, dt);
        step_spring(&mut self.fm_energy, dt);

        step_spring(&mut self.vol_alpha, dt);
        step_spring(&mut self.vol_norm, dt);
        step_spring(&mut self.vol_energy, dt);
        step_spring(&mut self.vol_wave_pulse, dt);
        step_spring(&mut self.vol_mute_s, dt);
        step_spring(&mut self.vol_pearl_w, dt);
        step_spring(&mut self.vol_label_w, dt);
        step_spring(&mut self.vol_cr, dt);
        step_spring(&mut self.vol_cg, dt);
        step_spring(&mut self.vol_cb, dt);

        step_spring(&mut self.focus_x, dt);
        step_spring(&mut self.focus_y, dt);

        step_spring(&mut self.c_ar, dt);
        step_spring(&mut self.c_ag, dt);
        step_spring(&mut self.c_ab, dt);
        step_spring(&mut self.c_br, dt);
        step_spring(&mut self.c_bg, dt);
        step_spring(&mut self.c_bb, dt);
    }
}
