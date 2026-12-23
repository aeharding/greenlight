//! PASS 5: Unified Spatial Home <-> Device Horizon <-> In-Place Pairing 3D plane (Z=1).

use core::fmt::Write;
use std::f32::consts::PI;

use super::{KodoRenderer, day_mix};
use crate::layout::{
    HOME_BEAD_PITCH, HOME_BEAD_START_X, HOME_BEAD_Y, HOME_DOWN_CHEVRON_Y,
    HORIZON_BREADCRUMB_CHEVRON_Y, HORIZON_BREADCRUMB_Y, PAIRING_CTA_RETRY_Y, PAIRING_CTA_STOP_Y,
    device_dot_x, home_bead_x,
};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::{StackStr, smoothstep};
use crate::state::{
    AudioSource, CarPlayLinkStatus, HOME_STOP_CARPLAY, HOME_STOP_FM, HOME_STOP_MAPS,
    HOME_STOP_SETTINGS, HOME_STOP_VEHICLE, KodoEngine, KodoFrameState, MapGuidanceUiState,
    PAIRING_WINDOW_SECS, VehicleWarningSeverity, ease_out_cubic_01, ease_out_quart_01,
    format_map_distance_imperial,
};
use crate::tokens::{
    DEVICE_DOT_HEIGHT, DEVICE_DOT_Y, FONT_ACTION, FONT_BODY_LG, FONT_CAPTION, FONT_HERO_PAIR,
    FONT_HOME_HERO, FONT_MICRO, FONT_ROW_TITLE, FONT_SUBHEAD, HINGE_HOME_Y, RGB_AMBER_FOCUS,
    RGB_AMBER_WARM, RGB_CRIMSON_DANGER, RGB_ICE_CYAN, RGB_MINT_CONNECTED, RGB_MINT_GLOW,
    RGB_SLATE_LIGHT, RGB_TEXT_BODY, RGB_TEXT_HINT, RGB_TEXT_SUB, RGB_WHITE, SCREEN_CENTER_X,
    STROKE_HAIRLINE, STROKE_STANDARD, SUB_HORIZON_Y, rgba,
};

impl KodoRenderer {
    pub(super) fn draw_home_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        home_vis: f32,
        ui_gate: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_home.to_mvp_800x480();
        let plane_text_gate = ui_gate * smoothstep(0.50, 0.90, f.screen_w[0]);
        // Cohesive 520 ms 4-stage First Breath choreography (per-stage easeOutCubic, zero Y-lift on ACC-OFF exhale):
        //   Stage 1 (0-260 ms, u 0.00..0.50): Mist halo & Curved Horizon
        //   Stage 2 (90-330 ms, u 0.17..0.63): Focal glyph & carrier arcs (+14 -> 0 px lift)
        //   Stage 3 (150-400 ms, u 0.29..0.77): Hero title (+10 -> 0 px); flanking (+30 ms, u 0.35..0.81)
        //   Stage 4 (240-520 ms, u 0.46..1.00): Live subtitle & Mercury beads (+6 -> 0 px); Top Bar pure fade
        let (stage1_horiz, stage2_glyph, stage3_hero, stage3_flank, stage4_sub, revealing) =
            if f.awake {
                let u = f.wake_reveal_u.clamp(0.0, 1.0);
                (
                    ease_out_cubic_01(u / 0.50),
                    ease_out_cubic_01((u - 0.17) / 0.46),
                    ease_out_cubic_01((u - 0.29) / 0.48),
                    ease_out_cubic_01((u - 0.35) / 0.46),
                    ease_out_cubic_01((u - 0.46) / 0.54),
                    u < 0.999,
                )
            } else {
                let hw = smoothstep(0.58, 0.94, f.wake);
                let wt = f.wake_text.clamp(0.0, 1.0);
                (hw, wt, wt, wt, wt, false)
            };
        let glyph_wake_lift = if revealing {
            (1.0 - stage2_glyph) * 14.0
        } else {
            0.0
        };
        let hero_wake_lift = if revealing {
            (1.0 - stage3_hero) * 10.0
        } else {
            0.0
        };
        let flank_wake_lift = if revealing {
            (1.0 - stage3_flank) * 10.0
        } else {
            0.0
        };
        let sub_wake_lift = if revealing {
            (1.0 - stage4_sub) * 6.0
        } else {
            0.0
        };
        let text_alpha = plane_text_gate * stage4_sub;
        let dive = f.dive_s.clamp(0.0, 1.0);
        let dive_e = ease_out_cubic_01(dive);
        let dive_travel = dive_e + (f.dive_s - dive).clamp(-0.08, 0.08);
        let pair_m = f.pairing_morph_s.clamp(0.0, 1.0);
        let home_fade = 1.0 - smoothstep(0.0, 0.75, dive);
        let glyph_a = home_fade * plane_text_gate * stage2_glyph;
        let hero_a = home_fade * plane_text_gate * stage3_hero;
        let flank_a = home_fade * plane_text_gate * stage3_flank;
        let devices = engine.paired_devices();
        let any_connected = f.carplay_live;
        let any_connecting = !f.carplay_live
            && ((0..devices.len()).any(|i| engine.is_device_carplay_connecting(i))
                || f.carplay_status == CarPlayLinkStatus::Connecting);
        // Actionable high-priority vehicle alert (`None` => 0 extra vertices, bit-exact calm Home!).
        let home_alert = f.vehicle_tel.home_high_priority_alert();
        let home_alert_rgb = home_alert.map(|a| {
            if a.severity == VehicleWarningSeverity::Critical {
                RGB_CRIMSON_DANGER
            } else {
                RGB_AMBER_FOCUS
            }
        });

        self.ribbons.clear();
        self.text.clear();

        // 0. Fallback radial glow ONLY if `fbo_mist` / `mist` / `composite` were not pre-warmed.
        let fb_w = (1.0 - self.mist_fade).clamp(0.0, 1.0)
            * home_vis
            * (1.0 - f.bg_weights[HOME_STOP_FM]).clamp(0.0, 1.0);
        if fb_w > 0.015 {
            let glow_rgb = [
                (f.col_a[0] + 0.14).min(1.0),
                (f.col_a[1] + 0.14).min(1.0),
                (f.col_a[2] + 0.14).min(1.0),
            ];
            self.ribbons.push_gaussian_aura(
                SCREEN_CENTER_X,
                250.0,
                88.0,
                22.0,
                rgba(glow_rgb, (0.14 + 0.06 * f.day_w) * fb_w),
            );
        }

        // 1. Shared Curved Kodo Horizon (y = 266) — Stage 1 blooms immediately with mist halo!
        let horiz_vis =
            (1.0 - f.bg_weights[HOME_STOP_FM] * 0.72 * home_fade) * stage1_horiz * home_vis;
        if dive <= 0.01 && pair_m <= 0.01 {
            self.ribbons.push_home_horizon(
                f.bg_weights[HOME_STOP_SETTINGS],
                f.bg_weights[HOME_STOP_MAPS],
                f.col_a,
                f.cp_wave,
                f.ripple,
                horiz_vis,
                day_boost,
            );
        } else {
            let horiz_rgb = if pair_m > 0.35 {
                [0.490, 0.827, 0.988] // #7DD3FC sapphire-ice Pairing Horizon
            } else if any_connected || any_connecting {
                [0.431, 0.906, 0.718] // #6EE7B7 emerald-mint Connected/Connecting Horizon
            } else {
                [0.847, 0.910, 0.980] // cool silver idle Horizon
            };
            let prog_frac = if pair_m > 0.15 {
                Some(if f.pairing_active {
                    (f.pairing_remaining_s / PAIRING_WINDOW_SECS).clamp(0.0, 1.0)
                } else {
                    0.0
                })
            } else {
                None
            };
            self.ribbons.push_tinted_curved_horizon(
                HINGE_HOME_Y,
                19.0,
                horiz_rgb,
                prog_frac,
                horiz_vis,
                day_boost,
            );
            // Quiet flowing luminous bead along the Horizon while connecting a phone
            if any_connecting && pair_m < 0.20 {
                let flow_t = (f.time_s * 0.72).rem_euclid(1.0);
                let px = 120.0 + 560.0 * flow_t;
                let hnx = (px - SCREEN_CENTER_X) / 350.0;
                let py = HINGE_HOME_Y + hnx * hnx * 19.0;
                let edge_fade = (flow_t * PI).sin();
                self.ribbons.push_radial_glow(
                    px,
                    py,
                    56.0,
                    0.06,
                    [0.431, 0.906, 0.718, 0.42 * edge_fade * horiz_vis],
                );
                self.ribbons.push_radial_glow(
                    px,
                    py,
                    20.0,
                    0.14,
                    [1.0, 1.0, 1.0, 0.78 * edge_fade * horiz_vis],
                );
            }
        }

        // 2. Stop-specific organic light sculptures (Stage 2: fade cleanly in with focal glyph & out on DeviceDive!)
        let sculpture_vis = home_vis * stage2_glyph * (1.0 - smoothstep(0.0, 0.65, dive));
        if sculpture_vis > 0.015 {
            if f.bg_weights[HOME_STOP_CARPLAY] > 0.03 {
                let connecting_breath = if f.carplay_status == CarPlayLinkStatus::Connecting {
                    0.92 + 0.16 * (f.time_s * 2.1).sin()
                } else {
                    1.0
                };
                self.ribbons.push_carplay_carrier_arcs(
                    f.col_a,
                    f.time_s,
                    f.bg_weights[HOME_STOP_CARPLAY] * sculpture_vis * connecting_breath,
                    day_boost,
                );
            }
            if f.bg_weights[HOME_STOP_FM] > 0.03 {
                let rgb = [
                    (f.col_a[0] + 0.36).min(1.0),
                    (f.col_a[1] + 0.36).min(1.0),
                    (f.col_a[2] + 0.36).min(1.0),
                ];
                let amp = (0.56 + 0.16 * f.audio_rms) * f.bg_weights[HOME_STOP_FM];
                self.ribbons.push_woven_silk_wave(
                    266.0,
                    400.0,
                    amp,
                    f.time_s,
                    rgb,
                    f.cp_wave,
                    0.75 * f.bg_weights[HOME_STOP_FM] * sculpture_vis * day_boost,
                );
            }
            if f.bg_weights[HOME_STOP_VEHICLE] > 0.03 {
                // Subtle kinetic energy pulse along the curved Kodo horizon for Stop 3 (Vehicle);
                // warms gently toward amber/crimson only when a high-priority vehicle alert is active.
                let vw = f.bg_weights[HOME_STOP_VEHICLE] * sculpture_vis * day_boost;
                let flow_u = (f.time_s * 0.24).rem_euclid(1.0);
                let px = 140.0 + 520.0 * flow_u;
                let hnx = (px - SCREEN_CENTER_X) / 350.0;
                let py = HINGE_HOME_Y + hnx * hnx * 19.0;
                let edge_fade = (flow_u * PI).sin();
                let (outer_rgb, inner_rgb) = match home_alert {
                    Some(a) if a.severity == VehicleWarningSeverity::Critical => (
                        RGB_CRIMSON_DANGER,
                        [252.0 / 255.0, 165.0 / 255.0, 165.0 / 255.0],
                    ),
                    Some(_) => (RGB_AMBER_FOCUS, RGB_AMBER_WARM),
                    None => ([0.220, 0.741, 0.973], [0.655, 0.953, 0.816]),
                };
                self.ribbons.push_radial_glow(
                    px,
                    py,
                    48.0,
                    0.07,
                    rgba(outer_rgb, 0.26 * edge_fade * vw),
                );
                self.ribbons.push_radial_glow(
                    px,
                    py,
                    16.0,
                    0.16,
                    rgba(inner_rgb, 0.52 * edge_fade * vw),
                );
            }
            if f.bg_weights[HOME_STOP_SETTINGS] > 0.03 {
                self.ribbons.push_settings_orbital_rings(
                    f.col_a,
                    f.time_s,
                    f.bg_weights[HOME_STOP_SETTINGS] * sculpture_vis,
                    day_boost,
                );
            }
        }

        // 3. 48-point twin-contour morphing focal glyph at (400, 144) (Stage 2: +14 -> 0 px upward lift!)
        if glyph_a > 0.015 {
            self.ribbons.push_morphing_glyph(
                &f.glyph_a,
                &f.glyph_b,
                400.0,
                144.0 + glyph_wake_lift - dive_travel * 32.0,
                f.home_scroll,
                glyph_a,
                f.time_s,
            );
        }

        // 4. LAYER A: Home arc destinations (Stop 0 shows "CarPlay" and morphs smoothly upward
        //    into the quiet top-center "⌃ CarPlay" breadcrumb on Down-Bump!)
        let inactive_floor = day_mix(0.60, 0.74, f.day_w);
        let items = engine.home_items();
        let fallback_names = ["CarPlay", "FM Radio", "Maps", "Vehicle", "Settings"];
        let count = if items.is_empty() { 5 } else { items.len() };
        for i in 0..count {
            let delta = i as f32 - f.home_scroll;
            let abs_d = delta.abs();
            if abs_d > 2.2 {
                continue;
            }
            let arc_a = delta * 0.42;
            let x = SCREEN_CENTER_X + arc_a.sin() * 630.0;
            let focus_f = (1.0 - abs_d * 0.92).max(0.0);
            let smooth_f = focus_f * focus_f * (3.0 - 2.0 * focus_f);
            let label = if i == HOME_STOP_CARPLAY {
                "CarPlay"
            } else if i == HOME_STOP_FM && f.audio_source == AudioSource::Usb {
                "USB Audio"
            } else if i < items.len() {
                items[i].name
            } else {
                fallback_names[i.min(4)]
            };

            if i == HOME_STOP_CARPLAY && dive > 0.005 {
                let y = 217.0 + (HORIZON_BREADCRUMB_Y - 217.0) * dive_travel;
                let sz = (FONT_HOME_HERO + (FONT_MICRO - FONT_HOME_HERO) * dive_e).round();
                let a = (1.0 + (0.72 - 1.0) * dive_e)
                    * (0.28 + 0.72 * smooth_f)
                    * plane_text_gate
                    * stage3_hero;
                self.text.push_text(
                    label,
                    x,
                    y,
                    FontWeight::Medium,
                    sz,
                    TextAlign::Center,
                    rgba(RGB_WHITE, a),
                );
                // Upward chevron right above "CarPlay" breadcrumb when in Spatial Device Horizon
                // (shows Mazda physical Up-Bump; hidden while Pairing is bloomed)
                if dive > 0.45 && !f.pairing_horizon_open {
                    let up_a = smoothstep(0.45, 1.0, dive) * 0.66 * text_alpha;
                    self.ribbons.push_small_chevron_v(
                        SCREEN_CENTER_X,
                        HORIZON_BREADCRUMB_CHEVRON_Y,
                        6.8,
                        3.2,
                        true,
                        STROKE_STANDARD,
                        [0.86, 0.91, 0.96, up_a],
                    );
                }
                continue;
            }

            let (item_a, item_wake_lift) = if i == f.home_idx {
                (hero_a, hero_wake_lift)
            } else {
                (flank_a, flank_wake_lift)
            };
            if item_a <= 0.01 {
                continue;
            }
            let y = 217.0 + delta * delta * 18.0 + item_wake_lift - dive_travel * 68.0;
            let z_sc = 1.0 - abs_d.min(1.6) * 0.08;
            let sx = z_sc * arc_a.cos().max(0.62);
            let sy = z_sc;
            let font_size = (FONT_ROW_TITLE + smooth_f * (FONT_HOME_HERO - FONT_ROW_TITLE)).round();
            let stop_fade = 1.0 - smoothstep(1.04, 1.36, abs_d);
            let bezel_fade = smoothstep(56.0, 136.0, x) * smoothstep(744.0, 664.0, x);
            // Yield right-flanking Home stops cleanly behind Volume HUD v2's 56px icon & 20px crescent
            let vol_yield = 1.0 - smoothstep(515.0, 620.0, x) * f.vol_alpha.clamp(0.0, 1.0) * 0.96;
            let edge_fade = stop_fade * bezel_fade * vol_yield;
            let op = ((inactive_floor + smooth_f * (1.0 - inactive_floor)) * edge_fade).max(0.0)
                * item_a;
            let weight = if smooth_f > 0.5 {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            };
            self.text.push_text_scaled(
                label,
                x,
                y,
                weight,
                font_size,
                TextAlign::Center,
                [1.0, 1.0, 1.0, op],
                sx,
                sy,
            );
            // Quiet superscript jewel beside "Vehicle" strictly when a high-priority warning is active.
            if i == HOME_STOP_VEHICLE
                && let Some(alert_rgb) = home_alert_rgb
                && op > 0.04
            {
                let lbl_w = self.text.measure_width(label, weight, font_size) * sx;
                let jx = x + lbl_w * 0.5 + 10.0 * z_sc;
                let jy = y - font_size * 0.28 * sy;
                self.ribbons.push_radial_glow(
                    jx,
                    jy,
                    11.0 * z_sc,
                    0.14,
                    rgba(alert_rgb, (0.44 * op * day_boost).min(1.0)),
                );
                self.ribbons
                    .push_disc(jx, jy, 4.0 * z_sc, rgba(alert_rgb, (0.96 * op).min(1.0)));
            }
        }

        // 5. Home below-horizon status (Stage 4: +6 -> 0 px lift; hands off to Device Horizon on Down-Bump/Swipe!)
        let settle_frac = (f.home_scroll - f.home_idx as f32).abs();
        let home_sub_a =
            (1.0 - settle_frac * 1.6).max(0.15) * (1.0 - smoothstep(0.0, 0.45, dive)) * text_alpha;
        let sub_lift = sub_wake_lift - dive_travel * 46.0;
        if home_sub_a > 0.01 {
            let mut main_str = StackStr::<96>::new();
            let mut sub_str = StackStr::<96>::new();
            match f.home_idx {
                HOME_STOP_CARPLAY => {
                    if f.carplay_status == CarPlayLinkStatus::Fault {
                        let _ = write!(main_str, "CarPlay Unavailable");
                        let cause = if f.carplay_fault_reason.is_empty() {
                            "Wi-Fi / MFi Fault"
                        } else {
                            f.carplay_fault_reason.as_str()
                        };
                        let _ = write!(sub_str, "{cause}");
                        let main_w = self.text.measure_width(
                            main_str.as_str(),
                            FontWeight::Medium,
                            FONT_ROW_TITLE,
                        );
                        let start_x = SCREEN_CENTER_X - (26.0 + main_w) * 0.5;
                        self.ribbons.push_disc(
                            start_x + 8.0,
                            322.0 + sub_lift,
                            5.8,
                            rgba(RGB_AMBER_FOCUS, home_sub_a),
                        );
                        self.text.push_text(
                            main_str.as_str(),
                            start_x + 26.0,
                            322.0 + sub_lift,
                            FontWeight::Medium,
                            FONT_ROW_TITLE,
                            TextAlign::Left,
                            rgba(RGB_WHITE, home_sub_a),
                        );
                        self.text.push_truncated(
                            sub_str.as_str(),
                            700.0,
                            SCREEN_CENTER_X,
                            356.0 + sub_lift,
                            FontWeight::Regular,
                            FONT_MICRO,
                            TextAlign::Center,
                            rgba(RGB_AMBER_WARM, 0.94 * home_sub_a),
                        );
                    } else if devices.is_empty() {
                        // 0 phones paired: calm sapphire-ice "Pair Phone", ZERO downward chevron!
                        self.text.push_text(
                            "Pair Phone",
                            SCREEN_CENTER_X,
                            SUB_HORIZON_Y + sub_lift,
                            FontWeight::Medium,
                            FONT_SUBHEAD,
                            TextAlign::Center,
                            rgba(RGB_ICE_CYAN, home_sub_a),
                        );
                    } else if let Some(p_idx) = engine.primary_display_device_index()
                        && let Some(p_dev) = devices.get(p_idx)
                    {
                        self.text.push_truncated(
                            p_dev.name.as_str(),
                            700.0,
                            SCREEN_CENTER_X,
                            320.0 + sub_lift,
                            FontWeight::Medium,
                            FONT_ROW_TITLE,
                            TextAlign::Center,
                            rgba(RGB_WHITE, 0.94 * home_sub_a),
                        );
                        let is_cp_connected =
                            engine.is_device_carplay_connected(p_idx) || f.carplay_live;
                        let is_cp_connecting = !is_cp_connected
                            && (engine.is_device_carplay_connecting(p_idx)
                                || f.carplay_status == CarPlayLinkStatus::Connecting);
                        let (st_txt, st_w, st_col) = if is_cp_connected {
                            (
                                "Connected",
                                FontWeight::Medium,
                                rgba(RGB_MINT_CONNECTED, home_sub_a),
                            )
                        } else if is_cp_connecting {
                            (
                                "Starting CarPlay…",
                                FontWeight::Medium,
                                rgba(RGB_MINT_GLOW, home_sub_a),
                            )
                        } else {
                            (
                                "Paired",
                                FontWeight::Regular,
                                [
                                    0.660,
                                    0.720,
                                    0.800,
                                    day_mix(0.88, 0.98, f.day_w) * home_sub_a,
                                ],
                            )
                        };
                        self.text.push_text(
                            st_txt,
                            SCREEN_CENTER_X,
                            354.0 + sub_lift,
                            st_w,
                            FONT_MICRO,
                            TextAlign::Center,
                            st_col,
                        );
                        let show_lock_hint = is_cp_connecting && f.just_paired_hint;
                        if show_lock_hint {
                            // Strictly one-shot hint after a brand-new pair (suppresses down-chevron
                            // while active so y = 384 never collides with HOME_DOWN_CHEVRON_Y = 386!).
                            self.text.push_text(
                                "You can lock your iPhone now",
                                SCREEN_CENTER_X,
                                384.0 + sub_lift,
                                FontWeight::Regular,
                                FONT_MICRO,
                                TextAlign::Center,
                                rgba(RGB_TEXT_HINT, 0.86 * home_sub_a),
                            );
                        } else if f.can_down_bump_devices {
                            // Whisper-subtle animated downward chevron STRICTLY when 2+ phones are paired!
                            // (0 or 1 phone collapses cleanly — zero unnecessary chevron!)
                            let bob = (f.time_s * 2.2).sin() * 1.4;
                            self.ribbons.push_small_chevron_v(
                                SCREEN_CENTER_X,
                                HOME_DOWN_CHEVRON_Y + bob + sub_lift,
                                9.0,
                                3.8,
                                false,
                                2.2,
                                [0.86, 0.91, 0.96, 0.62 * home_sub_a],
                            );
                        }
                    }
                }
                HOME_STOP_FM => {
                    if f.audio_source == AudioSource::Usb {
                        let tracks = engine.usb_tracks();
                        if let Some(trk) = tracks.get(f.usb_idx) {
                            if trk.artist.is_empty() {
                                let _ = write!(main_str, "{}", trk.title.as_str());
                            } else {
                                let _ = write!(
                                    main_str,
                                    "{} — {}",
                                    trk.artist.as_str(),
                                    trk.title.as_str()
                                );
                            }
                            let _ = write!(
                                sub_str,
                                "{} · {}",
                                if trk.fmt.is_empty() {
                                    "USB AUDIO"
                                } else {
                                    trk.fmt.as_str()
                                },
                                if f.usb_playing { "Playing" } else { "Paused" }
                            );
                        }
                    } else {
                        let live_rds = engine.live_rds().filter(|r| {
                            ((r.freq_khz as f32 / 1000.0) - f.tuned_freq).abs() < 0.06
                                && (!r.ps.as_str().is_empty() || !r.rt.as_str().is_empty())
                        });
                        if let Some(rds) = live_rds {
                            let ps = if rds.ps.as_str().is_empty() {
                                if rds.stereo { "FM STEREO" } else { "FM" }
                            } else {
                                rds.ps.as_str()
                            };
                            let _ = write!(main_str, "{:.1} · {ps}", f.tuned_freq);
                            if !rds.rt.as_str().is_empty() {
                                let rt_short = rds
                                    .rt
                                    .as_str()
                                    .split('·')
                                    .next()
                                    .unwrap_or(rds.rt.as_str())
                                    .trim();
                                let _ = write!(sub_str, "{rt_short}");
                            } else if !rds.pty.as_str().is_empty() {
                                let _ = write!(sub_str, "{}", rds.pty.as_str());
                            }
                        } else {
                            let _ = write!(main_str, "{:.1} MHz", f.tuned_freq);
                        }
                    }
                    if !main_str.as_str().is_empty() {
                        self.text.push_truncated(
                            main_str.as_str(),
                            700.0,
                            400.0,
                            326.0 + sub_lift,
                            FontWeight::Medium,
                            28.0,
                            TextAlign::Center,
                            [1.0, 1.0, 1.0, home_sub_a],
                        );
                    }
                    if !sub_str.as_str().is_empty() {
                        self.text.push_truncated(
                            sub_str.as_str(),
                            700.0,
                            400.0,
                            362.0 + sub_lift,
                            FontWeight::Regular,
                            22.0,
                            TextAlign::Center,
                            [
                                0.835,
                                0.871,
                                0.914,
                                day_mix(0.82, 0.94, f.day_w) * home_sub_a,
                            ],
                        );
                    }
                }
                HOME_STOP_MAPS
                    if f.map.pack_loaded
                        && f.map.guidance_state == MapGuidanceUiState::Navigating =>
                {
                    let dist = format_map_distance_imperial(f.map.distance_to_maneuver_m);
                    if !f.map.road_name.is_empty() {
                        let _ =
                            write!(main_str, "{} · {}", dist.as_str(), f.map.road_name.as_str());
                    } else {
                        let _ = write!(main_str, "Next Turn · {}", dist.as_str());
                    }
                    let eta_min = ((f.map.eta_seconds + 30) / 60).max(1);
                    let rem = format_map_distance_imperial(f.map.remaining_distance_m);
                    let _ = write!(sub_str, "{eta_min} min · {}", rem.as_str());
                    self.text.push_truncated(
                        main_str.as_str(),
                        700.0,
                        400.0,
                        326.0 + sub_lift,
                        FontWeight::Medium,
                        28.0,
                        TextAlign::Center,
                        [1.0, 1.0, 1.0, home_sub_a],
                    );
                    self.text.push_truncated(
                        sub_str.as_str(),
                        700.0,
                        400.0,
                        362.0 + sub_lift,
                        FontWeight::Regular,
                        22.0,
                        TextAlign::Center,
                        [
                            0.835,
                            0.871,
                            0.914,
                            day_mix(0.82, 0.94, f.day_w) * home_sub_a,
                        ],
                    );
                }
                HOME_STOP_VEHICLE => {
                    let avg = f.vehicle_tel.cluster_avg_in_unit(f.vehicle_fuel_unit);
                    let cap_pct = if f.vehicle_ieloop_equipped {
                        f.vehicle_tel
                            .stability
                            .display_cap_pct()
                            .or_else(|| f.vehicle_tel.cap_soc_pct())
                    } else {
                        None
                    };
                    let unit = f.vehicle_fuel_unit.label();
                    match (avg, cap_pct) {
                        (Some(a), Some(c)) => {
                            let _ = write!(main_str, "{a:.1} {unit}  ·  i-ELOOP {c}%");
                        }
                        (Some(a), None) => {
                            let _ = write!(main_str, "{a:.1} {unit}");
                        }
                        (None, Some(c)) => {
                            let _ = write!(main_str, "i-ELOOP  {c}%");
                        }
                        (None, None) => {
                            // Rule 05 / Wave 8 live-state-only honesty: keep horizon serene until live telemetry arrives!
                        }
                    }
                    if !main_str.as_str().is_empty() {
                        self.text.push_truncated(
                            main_str.as_str(),
                            700.0,
                            SCREEN_CENTER_X,
                            326.0 + sub_lift,
                            FontWeight::Medium,
                            26.0,
                            TextAlign::Center,
                            [1.0, 1.0, 1.0, home_sub_a],
                        );
                    }
                    if let Some(alert) = home_alert {
                        // Restrained top alert whisper line on Stop 3: sits at y=362 below live
                        // economy telemetry, or promotes cleanly to y=326 when main_str is empty.
                        let alert_y = if main_str.as_str().is_empty() {
                            SUB_HORIZON_Y
                        } else {
                            362.0
                        } + sub_lift;
                        let (dot_rgb, txt_rgb) =
                            if alert.severity == VehicleWarningSeverity::Critical {
                                (
                                    RGB_CRIMSON_DANGER,
                                    [252.0 / 255.0, 165.0 / 255.0, 165.0 / 255.0],
                                )
                            } else {
                                (RGB_AMBER_FOCUS, RGB_AMBER_WARM)
                            };
                        let max_w = 660.0;
                        let title_w = self
                            .text
                            .measure_width(alert.title.as_str(), FontWeight::Medium, FONT_CAPTION)
                            .min(max_w);
                        let dot_gap = 18.0;
                        let start_x = SCREEN_CENTER_X - (dot_gap + title_w) * 0.5;
                        self.ribbons.push_radial_glow(
                            start_x + 4.5,
                            alert_y,
                            11.0,
                            0.14,
                            rgba(dot_rgb, (0.42 * home_sub_a * day_boost).min(1.0)),
                        );
                        self.ribbons.push_disc(
                            start_x + 4.5,
                            alert_y,
                            4.2,
                            rgba(dot_rgb, (0.96 * home_sub_a).min(1.0)),
                        );
                        self.text.push_truncated(
                            alert.title.as_str(),
                            max_w,
                            start_x + dot_gap,
                            alert_y,
                            FontWeight::Medium,
                            FONT_CAPTION,
                            TextAlign::Left,
                            rgba(txt_rgb, 0.95 * home_sub_a),
                        );
                    } else if !sub_str.as_str().is_empty() {
                        self.text.push_truncated(
                            sub_str.as_str(),
                            700.0,
                            SCREEN_CENTER_X,
                            SUB_HORIZON_Y + sub_lift,
                            FontWeight::Regular,
                            FONT_CAPTION,
                            TextAlign::Center,
                            [
                                0.835,
                                0.871,
                                0.914,
                                day_mix(0.80, 0.92, f.day_w) * home_sub_a,
                            ],
                        );
                    }
                }
                _ => {
                    // Settings stop has no live state on Home — keep the horizon completely clean!
                }
            }
        }

        // 6. LAYER B: SPATIAL DEVICE HORIZON (rises seamlessly from below the Horizon on Down-Bump!)
        let dev_layer_a = smoothstep(0.18, 0.96, dive) * text_alpha;
        let carousel_a = dev_layer_a * (1.0 - smoothstep(0.0, 0.48, pair_m));
        if carousel_a > 0.01 {
            let rise_y =
                (1.0 - ease_out_quart_01(dive) - (f.dive_s - dive).clamp(-0.08, 0.08)) * 96.0;
            let total_stops = devices.len() + 1; // [paired phones..., Pair Phone]
            for idx in 0..total_stops {
                let dist = idx as f32 - f.dev_pos_s;
                let abs_d = dist.abs();
                if abs_d > 1.75 {
                    continue;
                }
                let foc = (1.0 - abs_d).max(0.0);
                let x = 400.0 + dist * 320.0;
                let y = 216.0 + abs_d * 16.0 + rise_y;
                let sc = 0.545 + 0.455 * ease_out_cubic_01(foc);
                let bezel_fade = smoothstep(12.0, 92.0, x) * smoothstep(788.0, 708.0, x);
                let a = (0.44 + 0.56 * ease_out_cubic_01(foc)) * bezel_fade * carousel_a;
                let is_pair = idx >= devices.len();

                if foc > 0.15 {
                    let glyph_a = a * smoothstep(0.15, 0.95, foc);
                    let gy = 142.0 + rise_y * 0.6;
                    if is_pair {
                        self.ribbons.push_bt_rune_only(
                            x,
                            gy,
                            1.14,
                            [0.490, 0.827, 0.988],
                            glyph_a * day_boost,
                        );
                    } else if devices.get(idx).is_some() {
                        self.ribbons.push_phone_glyph(
                            x,
                            gy,
                            1.14,
                            [1.0, 1.0, 1.0, glyph_a],
                            engine.is_device_carplay_connected(idx),
                            engine.is_device_carplay_connecting(idx),
                            f.time_s,
                        );
                    }
                }

                let title = if is_pair {
                    "Pair Phone"
                } else {
                    devices[idx].name.as_str()
                };
                let title_col = if is_pair {
                    [0.490, 0.827, 0.988, a]
                } else {
                    [1.0, 1.0, 1.0, a]
                };
                let title_w = if foc > 0.5 {
                    FontWeight::Medium
                } else {
                    FontWeight::Regular
                };
                let title_sz = (44.0 * sc).round();
                let max_w = 156.0 + 264.0 * foc;
                self.text.push_truncated(
                    title,
                    max_w,
                    x,
                    y,
                    title_w,
                    title_sz,
                    TextAlign::Center,
                    title_col,
                );
            }

            // Focused device stop subtitle below the Horizon
            let foc_idx = f.dev_idx.min(devices.len());
            if foc_idx >= devices.len() {
                self.text.push_text(
                    "Wireless CarPlay",
                    SCREEN_CENTER_X,
                    SUB_HORIZON_Y + rise_y * 0.35,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Center,
                    rgba(RGB_TEXT_HINT, 0.88 * carousel_a),
                );
            } else if devices.get(foc_idx).is_some() {
                if engine.is_device_carplay_connected(foc_idx) {
                    self.text.push_text(
                        "Connected  ·  CarPlay",
                        SCREEN_CENTER_X,
                        SUB_HORIZON_Y + rise_y * 0.35,
                        FontWeight::Medium,
                        FONT_BODY_LG,
                        TextAlign::Center,
                        rgba(RGB_MINT_CONNECTED, carousel_a),
                    );
                } else if engine.is_device_carplay_connecting(foc_idx) {
                    self.text.push_text(
                        "Starting CarPlay…",
                        SCREEN_CENTER_X,
                        SUB_HORIZON_Y + rise_y * 0.35,
                        FontWeight::Medium,
                        FONT_BODY_LG,
                        TextAlign::Center,
                        rgba(RGB_MINT_GLOW, carousel_a),
                    );
                    if f.just_paired_hint {
                        self.text.push_text(
                            "You can lock your iPhone now",
                            SCREEN_CENTER_X,
                            358.0 + rise_y * 0.35,
                            FontWeight::Regular,
                            FONT_MICRO,
                            TextAlign::Center,
                            rgba(RGB_TEXT_HINT, 0.86 * carousel_a),
                        );
                    }
                    let cancel_y = if f.just_paired_hint { 392.0 } else { 362.0 };
                    self.text.push_text(
                        "Cancel",
                        SCREEN_CENTER_X,
                        cancel_y + rise_y * 0.35,
                        FontWeight::Regular,
                        FONT_MICRO,
                        TextAlign::Center,
                        rgba(RGB_SLATE_LIGHT, 0.84 * carousel_a),
                    );
                } else {
                    self.text.push_text(
                        "CarPlay",
                        SCREEN_CENTER_X,
                        SUB_HORIZON_Y + rise_y * 0.35,
                        FontWeight::Regular,
                        FONT_CAPTION,
                        TextAlign::Center,
                        rgba(RGB_TEXT_HINT, 0.86 * carousel_a),
                    );
                }
            }

            // Bottom device stop capsule dots (+20% car-scale: y = 434, pitch = 26)
            for idx in 0..total_stops {
                let df = (1.0 - (idx as f32 - f.dev_pos_s).abs()).max(0.0);
                let w = DEVICE_DOT_HEIGHT + df * 15.8;
                self.ribbons.push_capsule_dot(
                    device_dot_x(idx, total_stops),
                    DEVICE_DOT_Y,
                    w,
                    DEVICE_DOT_HEIGHT,
                    rgba(RGB_WHITE, (0.36 + 0.60 * df) * carousel_a),
                );
            }
        }

        // 7. LAYER C: BLOOMED IN-PLACE PAIRING VIEW on the exact same Curved Horizon!
        let pair_vis = dev_layer_a * smoothstep(0.22, 1.0, pair_m);
        if pair_vis > 0.01 {
            let lift_y = (1.0 - ease_out_cubic_01(pair_vis)) * 12.0;
            let em_rgb = if f.pairing_active {
                RGB_ICE_CYAN
            } else {
                [0.745, 0.800, 0.870]
            };
            self.ribbons.push_bt_pairing_emblem(
                SCREEN_CENTER_X,
                142.0 + lift_y,
                1.26,
                f.time_s,
                f.pairing_active,
                em_rgb,
                pair_vis * day_boost,
            );
            self.text.push_text(
                "Pair Phone",
                SCREEN_CENTER_X,
                214.0 + lift_y,
                FontWeight::Medium,
                FONT_HERO_PAIR,
                TextAlign::Center,
                rgba(RGB_WHITE, pair_vis),
            );
            if !f.pairing_expired {
                self.text.push_text(
                    "On phone: Settings  ›  Bluetooth",
                    SCREEN_CENTER_X,
                    314.0 + lift_y,
                    FontWeight::Regular,
                    FONT_BODY_LG,
                    TextAlign::Center,
                    rgba(RGB_TEXT_BODY, 0.94 * pair_vis),
                );
                self.str_buf.clear();
                let bt_name = if f.bt_adapter_name.is_empty() {
                    "Mazda Greenlight"
                } else {
                    f.bt_adapter_name.as_str()
                };
                let _ = write!(self.str_buf, "Select \"{bt_name}\"");
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    720.0,
                    SCREEN_CENTER_X,
                    352.0 + lift_y,
                    FontWeight::Medium,
                    FONT_BODY_LG,
                    TextAlign::Center,
                    rgba(RGB_ICE_CYAN, pair_vis),
                );
            }
            if f.pairing_active {
                let rem = crate::state::format_mm_ss(f.pairing_remaining_s.ceil());
                self.text.push_text(
                    rem.as_str(),
                    370.0,
                    PAIRING_CTA_STOP_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Right,
                    rgba(RGB_TEXT_HINT, 0.90 * pair_vis),
                );
                self.text.push_text(
                    "·",
                    388.0,
                    PAIRING_CTA_STOP_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Center,
                    rgba(RGB_TEXT_HINT, 0.72 * pair_vis),
                );
                self.text.push_text(
                    "Stop",
                    440.0,
                    PAIRING_CTA_STOP_Y,
                    FontWeight::Medium,
                    FONT_ACTION,
                    TextAlign::Center,
                    rgba(RGB_WHITE, pair_vis),
                );
                self.ribbons.push_tapered_h_beam(
                    440.0,
                    PAIRING_CTA_STOP_Y + 22.0,
                    44.0,
                    STROKE_HAIRLINE,
                    4.2,
                    1.25,
                    [0.94, 0.97, 1.0, 0.82 * pair_vis * day_boost],
                    24,
                );
            } else if f.pairing_expired {
                self.text.push_text(
                    "Pairing timed out",
                    SCREEN_CENTER_X,
                    330.0 + lift_y,
                    FontWeight::Regular,
                    FONT_BODY_LG,
                    TextAlign::Center,
                    rgba(RGB_TEXT_SUB, 0.88 * pair_vis),
                );
                self.text.push_text(
                    "Pair Again",
                    SCREEN_CENTER_X,
                    PAIRING_CTA_RETRY_Y,
                    FontWeight::Medium,
                    FONT_SUBHEAD,
                    TextAlign::Center,
                    rgba(RGB_MINT_CONNECTED, pair_vis),
                );
                self.ribbons.push_tapered_h_beam(
                    SCREEN_CENTER_X,
                    PAIRING_CTA_RETRY_Y + 22.0,
                    78.0,
                    STROKE_HAIRLINE,
                    4.2,
                    1.25,
                    rgba(RGB_MINT_CONNECTED, 0.80 * pair_vis * day_boost),
                    24,
                );
            }
        }

        // 5-bead liquid-mercury Home indicator rendered cleanly via RibbonBatcher
        // (zero edits to `shaders.rs`, preserving Mesa 24.0.9 Vivante GC2000 shader disk cache!).
        let merc_vis = text_alpha * home_fade;
        if merc_vis > 0.015 {
            let bead_a = merc_vis * day_boost;
            let by = HOME_BEAD_Y + sub_wake_lift;
            let first_x = home_bead_x(0);
            let last_x = home_bead_x(count.saturating_sub(1));
            self.ribbons.push_segment(
                first_x - 14.0,
                by,
                last_x + 14.0,
                by,
                1.0,
                [0.96, 0.98, 1.0, (0.14 * bead_a).min(1.0)],
                true,
            );
            let max_s = count.saturating_sub(1) as f32;
            let lead_x =
                HOME_BEAD_START_X + f.dot_pos[0].clamp(-0.22, max_s + 0.22) * HOME_BEAD_PITCH;
            let trail_x =
                HOME_BEAD_START_X + f.dot_pos[1].clamp(-0.22, max_s + 0.22) * HOME_BEAD_PITCH;
            let glow_rgb = [
                (f.col_a[0] + 0.26).min(1.0),
                (f.col_a[1] + 0.26).min(1.0),
                (f.col_a[2] + 0.26).min(1.0),
            ];
            self.ribbons.push_radial_glow(
                lead_x,
                by,
                24.0,
                0.14,
                [
                    glow_rgb[0],
                    glow_rgb[1],
                    glow_rgb[2],
                    (0.30 * bead_a).min(1.0),
                ],
            );
            for i in 0..count {
                let bx = home_bead_x(i);
                let foc = (1.0 - (i as f32 - f.dot_pos[0]).abs()).clamp(0.0, 1.0);
                if i == HOME_STOP_VEHICLE
                    && let Some(alert_rgb) = home_alert_rgb
                {
                    let r = 3.2 + foc * 1.8;
                    self.ribbons.push_radial_glow(
                        bx,
                        by,
                        15.0,
                        0.14,
                        rgba(alert_rgb, (0.38 * bead_a).min(1.0)),
                    );
                    self.ribbons.push_disc(
                        bx,
                        by,
                        r,
                        rgba(alert_rgb, ((0.82 + 0.16 * foc) * bead_a).min(1.0)),
                    );
                } else {
                    let r = 2.6 + foc * 2.0;
                    self.ribbons.push_disc(
                        bx,
                        by,
                        r,
                        [0.96, 0.98, 1.0, ((0.36 + 0.56 * foc) * bead_a).min(1.0)],
                    );
                }
            }
            // Spring-lagged liquid-mercury droplet connecting trail -> lead bead cleanly!
            if (lead_x - trail_x).abs() > 0.5 {
                self.ribbons.push_segment(
                    trail_x,
                    by,
                    lead_x,
                    by,
                    8.4,
                    [0.97, 0.985, 1.0, (0.96 * bead_a).min(1.0)],
                    true,
                );
            } else {
                self.ribbons.push_disc(
                    lead_x,
                    by,
                    4.6,
                    [0.98, 0.99, 1.0, (0.98 * bead_a).min(1.0)],
                );
            }
            if let Some(alert_rgb) = home_alert_rgb
                && f.home_idx == HOME_STOP_VEHICLE
                && (lead_x - home_bead_x(HOME_STOP_VEHICLE)).abs() < 4.0
            {
                self.ribbons.push_arc_stroke(
                    lead_x,
                    by,
                    7.4,
                    0.0,
                    2.0 * PI,
                    1.8,
                    rgba(alert_rgb, (0.86 * bead_a).min(1.0)),
                    18,
                    false,
                );
            }
        }
        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }
}
