//! PASS 6: Settings category ridge and scrollable row plane (Z=2).

use core::fmt::Write;

use super::{KodoRenderer, day_mix};
use crate::layout::{
    PHONE_INLINE_ACTION_DY, PHONE_INLINE_FORGET_X, PHONE_INLINE_PRIMARY_X, slider_track_bounds,
};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::smoothstep;
use crate::state::{
    KodoEngine, KodoFrameState, NavRoute, SettingKind, SettingRowId, SettingsZone,
    VehicleSettingsGroup, ease_out_cubic_01, settings_cat_x, settings_cat_y,
    settings_row_screen_y_with_layout,
};
use crate::tokens::{
    ALPHA_NEIGHBOR_DIM, ALPHA_SECONDARY_MIN, FONT_BODY, FONT_BODY_LG, FONT_CAPTION, FONT_CTA,
    FONT_ROW_TITLE, FONT_SUBHEAD, RADIUS_SLIDER_KNOB, RADIUS_TOGGLE_KNOB, RGB_AMBER_WARM,
    RGB_FILAMENT_ICE, RGB_ICE_CYAN, RGB_MINT_BRIGHT, RGB_MINT_CONNECTED, RGB_MINT_GLOW,
    RGB_SILVER_COOL, RGB_TEXT_BODY, RGB_TEXT_HINT, RGB_TEXT_ROW, RGB_WHITE, ROW_MARGIN_LEFT_X,
    ROW_VALUE_RIGHT_X, SCREEN_CENTER_X, SCROLL_TRACK_X, STROKE_HAIRLINE, STROKE_SCROLL_THUMB,
    STROKE_SLIDER_FILL, STROKE_SLIDER_TRACK, STROKE_STANDARD, STROKE_TOGGLE_TRACK, rgba,
};

/// Real 7-inch Mazda backlit TN-LVDS floor for safety-inhibited Settings rows (`#55`).
/// Avoids double-dimming by `valley_dim` / `row_dim` so `"Park Required"` rows stay
/// unmistakably dimmed vs `1.0` active rows while remaining 100% legible under ambient glare.
#[inline]
pub(super) fn inhibited_row_alpha(day_w: f32) -> f32 {
    day_mix(ALPHA_SECONDARY_MIN, 0.72, day_w)
}

/// Computes `(row_alpha, label_alpha)` for a Settings row, ensuring safety-inhibited rows
/// are never double-dimmed by `valley_dim` (when browsing top tabs) or `row_dim` (unfocused pane).
#[inline]
pub(super) fn settings_row_alphas(
    in_rail: bool,
    is_foc: bool,
    is_adj: bool,
    is_inhibited: bool,
    adj_w: f32,
    browse_alpha: f32,
    day_w: f32,
) -> (f32, f32) {
    let valley_dim = day_mix(0.80, 0.90, day_w);
    let row_dim = day_mix(0.84, 0.92, day_w);
    if is_inhibited {
        let adj_fade = if is_foc { 1.0 } else { 1.0 - 0.72 * adj_w };
        let a = inhibited_row_alpha(day_w) * adj_fade * browse_alpha;
        (a, a)
    } else {
        let row_alpha = if in_rail {
            valley_dim
        } else if is_foc {
            1.0
        } else {
            1.0 - 0.72 * adj_w
        } * browse_alpha;
        let label_alpha = if is_foc || is_adj || in_rail {
            row_alpha
        } else {
            row_dim * row_alpha
        };
        (row_alpha, label_alpha)
    }
}

impl KodoRenderer {
    pub(super) fn draw_settings_planes(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        set_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let cats = engine.settings_cats();
        if cats.is_empty() {
            return;
        }
        let browse_alpha = ui_vis * smoothstep(0.50, 0.90, f.screen_w[1]);
        let adj_w = f.adjust_w.clamp(0.0, 1.0);
        let inline_s = f.takeover_w.clamp(0.0, 1.0);
        let active_group = match f.nav_route {
            NavRoute::SettingsGroup(raw) => VehicleSettingsGroup::from_u8(raw),
            _ => None,
        };
        let in_rail = active_group.is_none() && f.set_zone == SettingsZone::Rail;

        // ------------------------------------------------------------------
        // Plane 6a: Settings Horizon Ridge (y=126) + Category Headers
        // (Cleanly suppressed while inside a drilled-in `NavRoute::SettingsGroup` sub-page!)
        // ------------------------------------------------------------------
        let ridge_mvp = f.pose_set_rail.to_mvp_800x480();
        let ridge_alpha = browse_alpha * (1.0 - 0.36 * adj_w);
        if active_group.is_none() && ridge_alpha > 0.015 {
            self.ribbons.clear();
            self.text.clear();

            self.ribbons.push_settings_ridge(
                f.cat_x,
                f.rail_act,
                f.col_a,
                set_vis * (1.0 - 0.35 * adj_w),
                day_boost,
            );

            let dim_in = day_mix(0.76, 0.88, f.day_w);
            let dim_out = day_mix(0.64, 0.78, f.day_w);
            let cat_count = cats.len();
            for (i, cat) in cats.iter().enumerate() {
                let cx = settings_cat_x(i, cat_count);
                let cy = settings_cat_y(cx);
                let is_sel = i == f.set_cat_idx;
                let is_foc = in_rail && is_sel;
                let (w, sz, col) = if is_foc {
                    (FontWeight::Medium, 29.0, [1.0, 1.0, 1.0, ridge_alpha])
                } else if is_sel {
                    (
                        FontWeight::Medium,
                        25.0,
                        [1.0, 1.0, 1.0, day_mix(0.90, 0.98, f.day_w) * ridge_alpha],
                    )
                } else {
                    (
                        FontWeight::Regular,
                        23.0,
                        [
                            0.863,
                            0.902,
                            0.941,
                            (if in_rail { dim_in } else { dim_out }) * ridge_alpha,
                        ],
                    )
                };
                self.text
                    .push_text(cat.name, cx, cy, w, sz, TextAlign::Center, col);
            }

            self.flush_ribbons(&ridge_mvp, false);
            self.flush_text(&ridge_mvp, false);
        }

        // ------------------------------------------------------------------
        // Plane 6b: Settings Valley Rows (standard tab, 5-group Vehicle root, or group sub-page)
        // ------------------------------------------------------------------
        let pane_mvp = f.pose_set_pane.to_mvp_800x480();
        let rows = engine.active_settings_rows();
        let layout = engine.settings_list_layout();
        let pane_active = if active_group.is_some() {
            1.0
        } else {
            1.0 - f.rail_act
        };
        let exp_e = ease_out_cubic_01(f.phone_expand_s.clamp(0.0, 1.0));
        let has_exp = active_group.is_none() && f.expanded_phone_idx.is_some() && exp_e > 0.02;
        let vis_min_y = layout.feather_top0 - 18.0;
        let vis_max_y = layout.feather_bot_end + 18.0;

        self.ribbons.clear();
        self.text.clear();

        // 1. Scrolling horizon depth hairlines between rows (following inline expansion geometry)
        let hair_a =
            (0.042 + (0.090 - 0.042) * f.rail_act) * (1.0 - 0.55 * adj_w) * set_vis * day_boost;
        for i in 0..rows.len().saturating_sub(1) {
            let is_exp = active_group.is_none()
                && f.expanded_phone_idx.is_some()
                && matches!(rows[i].id, SettingRowId::CarPlayPairedDevice(di) if Some(di) == f.expanded_phone_idx);
            if is_exp && has_exp {
                continue;
            }
            let y_row = settings_row_screen_y_with_layout(
                rows,
                i,
                if active_group.is_some() {
                    None
                } else {
                    f.expanded_phone_idx
                },
                exp_e,
                f.set_scroll_y,
                layout,
            );
            let y_sep = y_row + layout.row_pitch * 0.5;
            if (layout.feather_top0..=layout.feather_bot_end).contains(&y_sep) {
                let dim_mul = if has_exp {
                    1.0 - (1.0 - ALPHA_NEIGHBOR_DIM) * exp_e
                } else {
                    1.0
                };
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    y_sep,
                    326.0,
                    1.55,
                    3.2,
                    1.45,
                    [0.88, 0.93, 1.0, hair_a * dim_mul],
                    16,
                );
            }
        }

        // 2. Full-width active row focus beam + soft aura (suppressed cleanly while a phone row is
        //    expanded inline OR when touch-scroll has moved the highlighted row off-screen!)
        if pane_active > 0.01 && !has_exp && (vis_min_y..=vis_max_y).contains(&f.row_screen_y) {
            let focus_dim = if rows
                .get(f.set_row_idx)
                .and_then(|r| engine.setting_row_disabled_badge(r.id))
                .is_some()
            {
                inhibited_row_alpha(f.day_w)
            } else {
                1.0
            };
            let beam_col = [
                0.94 + (0.68 - 0.94) * adj_w,
                0.97 + (0.94 - 0.97) * adj_w,
                1.00 + (0.82 - 1.00) * adj_w,
            ];
            let glow_col = [
                (f.col_a[0] + 0.22).min(1.0) * (1.0 - adj_w) + 0.45 * adj_w,
                (f.col_a[1] + 0.22).min(1.0) * (1.0 - adj_w) + 0.82 * adj_w,
                (f.col_a[2] + 0.22).min(1.0) * (1.0 - adj_w) + 0.64 * adj_w,
            ];
            self.ribbons.push_gaussian_aura(
                400.0,
                f.row_screen_y,
                188.0,
                19.0,
                [
                    glow_col[0],
                    glow_col[1],
                    glow_col[2],
                    0.14 * pane_active * set_vis * day_boost * focus_dim,
                ],
            );
            self.ribbons.push_tapered_h_beam(
                SCREEN_CENTER_X,
                f.row_screen_y + layout.focus_beam_dy,
                332.0,
                1.35,
                4.8,
                1.25,
                [
                    beam_col[0],
                    beam_col[1],
                    beam_col[2],
                    (0.54 + 0.34 * adj_w) * pane_active * set_vis * day_boost * focus_dim,
                ],
                24,
            );
        }

        // 3. Right-edge whisper-fine scroll filament (`x=774`)
        // Whisper-subtle on Horizon Ridge (~0.16), rises smoothly once pivoted into Valley rows.
        if f.scroll_vis > 0.01 {
            let ridge_damp = 0.16 + 0.84 * pane_active;
            let sv = f.scroll_vis * ridge_damp * set_vis * day_boost;
            self.ribbons.push_segment(
                SCROLL_TRACK_X,
                layout.scroll_track_top,
                SCROLL_TRACK_X,
                layout.scroll_track_bot,
                STROKE_HAIRLINE,
                rgba(RGB_FILAMENT_ICE, 0.06 * sv),
                true,
            );
            let t0 = f.set_scroll_meta[2];
            let t1 = f.set_scroll_meta[3];
            self.ribbons.push_segment(
                SCROLL_TRACK_X,
                t0,
                SCROLL_TRACK_X,
                t1,
                STROKE_SCROLL_THUMB,
                rgba(RGB_FILAMENT_ICE, 0.72 * sv),
                true,
            );
        }

        // 4. Settings rows (labels + toggles + resting/inline-silk sliders + cycles + actions + info)
        // Calibrated for Mazda 7" TN-LVDS panel: avoid double-dimming left labels when browsing
        // the top Horizon Ridge (`in_rail`) or when a safety-inhibited row shows `"Park Required"`.
        for (i, row) in rows.iter().enumerate() {
            let y = settings_row_screen_y_with_layout(
                rows,
                i,
                if active_group.is_some() {
                    None
                } else {
                    f.expanded_phone_idx
                },
                exp_e,
                f.set_scroll_y,
                layout,
            );
            if !(vis_min_y..=vis_max_y).contains(&y) {
                continue;
            }
            let is_exp = active_group.is_none()
                && f.expanded_phone_idx.is_some()
                && matches!(row.id, SettingRowId::CarPlayPairedDevice(di) if Some(di) == f.expanded_phone_idx);
            let is_foc = !in_rail && i == f.set_row_idx;
            let is_adj = f.set_zone == SettingsZone::Adjust && i == f.set_row_idx;
            let disabled_badge = engine.setting_row_disabled_badge(row.id);
            let (mut row_alpha, mut label_alpha) = settings_row_alphas(
                in_rail,
                is_foc || is_exp,
                is_adj,
                disabled_badge.is_some(),
                adj_w,
                browse_alpha,
                f.day_w,
            );
            // Smoothly dim neighboring rows to ALPHA_NEIGHBOR_DIM while a phone row is expanded inline!
            if has_exp && !is_exp {
                let neighbor_dim = 1.0 + (ALPHA_NEIGHBOR_DIM - 1.0) * exp_e;
                row_alpha *= neighbor_dim;
                label_alpha *= neighbor_dim;
            }

            let is_pair_new = row.id == SettingRowId::CarPlayPairNew;
            let (lw, lsz, lcol) = if is_pair_new {
                (
                    if is_foc {
                        FontWeight::Medium
                    } else {
                        FontWeight::Regular
                    },
                    if is_foc { FONT_CTA } else { FONT_BODY_LG },
                    rgba(RGB_ICE_CYAN, row_alpha),
                )
            } else if is_foc || is_adj || is_exp {
                (FontWeight::Medium, FONT_CTA, rgba(RGB_WHITE, label_alpha))
            } else {
                (
                    FontWeight::Regular,
                    FONT_BODY_LG,
                    rgba(RGB_TEXT_ROW, label_alpha),
                )
            };
            self.text.push_truncated(
                row.label_str(),
                410.0,
                ROW_MARGIN_LEFT_X,
                y,
                lw,
                lsz,
                TextAlign::Left,
                lcol,
            );

            match row.kind {
                SettingKind::Toggle { on } => {
                    if let Some(badge) = disabled_badge {
                        self.text.push_text(
                            badge,
                            ROW_VALUE_RIGHT_X,
                            y,
                            FontWeight::Regular,
                            FONT_CAPTION,
                            TextAlign::Right,
                            [0.82, 0.88, 0.94, row_alpha],
                        );
                    } else {
                        let tcol = if on {
                            rgba(RGB_WHITE, row_alpha)
                        } else {
                            rgba(RGB_SILVER_COOL, day_mix(0.76, 0.88, f.day_w) * row_alpha)
                        };
                        self.text.push_text(
                            if on { "On" } else { "Off" },
                            660.0,
                            y,
                            FontWeight::Medium,
                            FONT_CAPTION,
                            TextAlign::Right,
                            tcol,
                        );
                        let track_a = if on {
                            day_mix(ALPHA_SECONDARY_MIN, 0.78, f.day_w)
                        } else {
                            day_mix(0.28, 0.42, f.day_w)
                        } * row_alpha;
                        self.ribbons.push_segment(
                            682.0,
                            y,
                            732.0,
                            y,
                            STROKE_TOGGLE_TRACK,
                            rgba(RGB_WHITE, track_a),
                            true,
                        );
                        let knob_col = if on {
                            rgba(RGB_WHITE, row_alpha)
                        } else {
                            rgba(RGB_SILVER_COOL, day_mix(0.74, 0.88, f.day_w) * row_alpha)
                        };
                        self.ribbons.push_disc(
                            if on { 730.0 } else { 684.0 },
                            y,
                            RADIUS_TOGGLE_KNOB,
                            knob_col,
                        );
                    }
                }
                SettingKind::Slider {
                    val,
                    min,
                    max,
                    unit,
                    format,
                    ..
                } => {
                    if let Some(badge) = disabled_badge {
                        self.text.push_text(
                            badge,
                            ROW_VALUE_RIGHT_X,
                            y,
                            FontWeight::Regular,
                            FONT_CAPTION,
                            TextAlign::Right,
                            [0.82, 0.88, 0.94, row_alpha],
                        );
                    } else {
                        let s_expand = if is_foc { inline_s } else { 0.0 };
                        let norm = if is_foc && s_expand > 0.02 {
                            f.slider_norm.clamp(0.0, 1.0)
                        } else {
                            ((val - min) as f32 / (max - min).max(1) as f32).clamp(0.0, 1.0)
                        };
                        let (x0, x1) = slider_track_bounds(s_expand);
                        let fx = x0 + norm * (x1 - x0);
                        let is_bipolar = min < 0 && max > 0;
                        let zx = if is_bipolar {
                            x0 + ((0 - min) as f32 / (max - min) as f32) * (x1 - x0)
                        } else {
                            x0
                        };

                        if is_bipolar {
                            // Subtle hairline neutral center tick: 2x10px @ 0.28 resting -> 2x14px @ 0.42 expanded
                            let half_h = 5.0 + 2.0 * s_expand;
                            self.ribbons.push_segment(
                                zx,
                                y - half_h,
                                zx,
                                y + half_h,
                                STROKE_STANDARD,
                                rgba(RGB_WHITE, (0.28 + 0.14 * s_expand) * row_alpha),
                                false,
                            );
                        }

                        let rest_a = (1.0 - s_expand * 1.15).max(0.0) * row_alpha;
                        if rest_a > 0.02 {
                            self.ribbons.push_segment(
                                x0,
                                y,
                                x1,
                                y,
                                STROKE_SLIDER_TRACK,
                                rgba(RGB_WHITE, day_mix(0.18, 0.32, f.day_w) * rest_a),
                                true,
                            );
                            if is_bipolar {
                                // Bipolar sliders fill outward from neutral center (0 -> knob); at 0, only the dot sits on the tick!
                                if (fx - zx).abs() > 1.5 {
                                    let (fa, fb) = if fx < zx { (fx, zx) } else { (zx, fx) };
                                    self.ribbons.push_segment(
                                        fa,
                                        y,
                                        fb,
                                        y,
                                        STROKE_SLIDER_FILL,
                                        rgba(RGB_WHITE, rest_a),
                                        true,
                                    );
                                }
                            } else if (fx - x0).abs() > 1.5 {
                                self.ribbons.push_segment(
                                    x0,
                                    y,
                                    fx,
                                    y,
                                    STROKE_SLIDER_FILL,
                                    rgba(RGB_WHITE, rest_a),
                                    true,
                                );
                            }
                            self.ribbons.push_disc(
                                fx,
                                y,
                                RADIUS_SLIDER_KNOB,
                                rgba(RGB_WHITE, rest_a),
                            );
                        }

                        if s_expand > 0.01 {
                            let zero_norm = if is_bipolar {
                                Some(((0 - min) as f32 / (max - min) as f32).clamp(0.0, 1.0))
                            } else {
                                None
                            };
                            self.ribbons.push_inline_silk_slider(
                                y, s_expand, norm, zero_norm, f.time_s, set_vis, day_boost,
                            );
                        }

                        let val_label = crate::state::format_slider_value(val, unit, format);
                        let val_px = (FONT_BODY + 6.0 * s_expand).round();
                        let val_col = if s_expand > 0.25 {
                            rgba(RGB_MINT_BRIGHT, row_alpha)
                        } else {
                            rgba(RGB_WHITE, row_alpha)
                        };
                        self.text.push_text(
                            val_label.as_str(),
                            ROW_VALUE_RIGHT_X,
                            y,
                            FontWeight::Medium,
                            val_px,
                            TextAlign::Right,
                            val_col,
                        );
                    }
                }
                SettingKind::Cycle { options, idx } => {
                    if let Some(badge) = disabled_badge {
                        self.text.push_text(
                            badge,
                            ROW_VALUE_RIGHT_X,
                            y,
                            FontWeight::Regular,
                            FONT_CAPTION,
                            TextAlign::Right,
                            [0.82, 0.88, 0.94, row_alpha],
                        );
                    } else {
                        let opt = options.get(idx).copied().unwrap_or("");
                        self.str_buf.clear();
                        let _ = if is_adj {
                            write!(self.str_buf, "‹  {opt}  ›")
                        } else {
                            write!(self.str_buf, "{opt}  ›")
                        };
                        let (cw, csz, ccol) = if is_adj {
                            (
                                FontWeight::Medium,
                                FONT_SUBHEAD,
                                rgba(RGB_MINT_BRIGHT, row_alpha),
                            )
                        } else {
                            (
                                FontWeight::Regular,
                                FONT_BODY,
                                rgba(RGB_TEXT_BODY, day_mix(0.86, 0.96, f.day_w) * row_alpha),
                            )
                        };
                        self.text.push_text(
                            self.str_buf.as_str(),
                            ROW_VALUE_RIGHT_X,
                            y,
                            cw,
                            csz,
                            TextAlign::Right,
                            ccol,
                        );
                    }
                }
                SettingKind::Action { hint, .. } => {
                    if let Some(badge) = disabled_badge {
                        // Moving / interlock-guarded row (#55, real 7" TN-LVDS calibrated):
                        // crisp [0.82, 0.88, 0.94, inhibited_alpha], NO chevron, zero double-dim!
                        self.text.push_text(
                            badge,
                            732.0,
                            y,
                            FontWeight::Regular,
                            FONT_CAPTION,
                            TextAlign::Right,
                            [0.82, 0.88, 0.94, row_alpha],
                        );
                    } else if let SettingRowId::CarPlayPairedDevice(dev_idx) = row.id
                        && engine.paired_devices().get(dev_idx).is_some()
                    {
                        let is_cp_connected = engine.is_device_carplay_connected(dev_idx);
                        let is_cp_connecting = engine.is_device_carplay_connecting(dev_idx);
                        if is_cp_connected {
                            self.text.push_text(
                                if is_exp {
                                    "Connected"
                                } else {
                                    "Connected  ›"
                                },
                                ROW_VALUE_RIGHT_X,
                                y,
                                FontWeight::Medium,
                                FONT_BODY,
                                TextAlign::Right,
                                rgba(RGB_MINT_CONNECTED, row_alpha),
                            );
                        } else if is_cp_connecting {
                            self.text.push_text(
                                "Connecting…",
                                ROW_VALUE_RIGHT_X,
                                y,
                                FontWeight::Medium,
                                FONT_BODY,
                                TextAlign::Right,
                                rgba(RGB_MINT_GLOW, row_alpha),
                            );
                        } else {
                            self.text.push_text(
                                if is_exp { "CarPlay" } else { "CarPlay  ›" },
                                ROW_VALUE_RIGHT_X,
                                y,
                                FontWeight::Regular,
                                FONT_CAPTION,
                                TextAlign::Right,
                                rgba(RGB_TEXT_HINT, day_mix(0.84, 0.94, f.day_w) * row_alpha),
                            );
                        }

                        // Zero-CRUD Inline Expansion Action Strip (ZERO modal box, ZERO redundant Cancel!)
                        // Left (x=235): Connect / Disconnect / Cancel Connection
                        // Right (x=565): Instant 1-push Forget (warm amber #FDE68A)
                        if is_exp && exp_e > 0.02 {
                            let act_y = y + PHONE_INLINE_ACTION_DY;
                            let exp_a = exp_e * browse_alpha;
                            let pri_label = if is_cp_connected {
                                "Disconnect"
                            } else if is_cp_connecting {
                                "Cancel Connection"
                            } else {
                                "Connect"
                            };
                            let pri_x = PHONE_INLINE_PRIMARY_X;
                            let fgt_x = PHONE_INLINE_FORGET_X;
                            let act_t = f.phone_inline_action_s.clamp(0.0, 1.0);
                            let focus_x = pri_x + (fgt_x - pri_x) * act_t;
                            let is_fgt_foc = f.phone_inline_action == 1;

                            let aura_rgb = if is_fgt_foc {
                                [0.984, 0.749, 0.141] // #FBBF24 warm amber
                            } else {
                                RGB_MINT_CONNECTED
                            };
                            self.ribbons.push_gaussian_aura(
                                focus_x,
                                act_y + 4.0,
                                74.0,
                                22.0,
                                rgba(aura_rgb, 0.24 * exp_a * day_boost),
                            );

                            let beam_rgb = if is_fgt_foc {
                                RGB_AMBER_WARM
                            } else {
                                RGB_MINT_GLOW
                            };
                            let beam_hw = if is_fgt_foc {
                                58.0
                            } else if is_cp_connecting {
                                106.0
                            } else {
                                82.0
                            };
                            self.ribbons.push_tapered_h_beam(
                                focus_x,
                                act_y + 23.0,
                                beam_hw,
                                STROKE_HAIRLINE,
                                4.4,
                                1.25,
                                rgba(beam_rgb, (0.86 * exp_a * day_boost).min(1.0)),
                                28,
                            );

                            // Left action (Connect / Disconnect / Cancel Connection)
                            let (pri_w, pri_col) = if !is_fgt_foc {
                                let col = if is_cp_connected {
                                    rgba(RGB_WHITE, exp_a)
                                } else {
                                    rgba(RGB_MINT_CONNECTED, exp_a)
                                };
                                (FontWeight::Semibold, col)
                            } else {
                                (FontWeight::Regular, [0.680, 0.750, 0.840, 0.78 * exp_a])
                            };
                            self.text.push_text(
                                pri_label,
                                pri_x,
                                act_y,
                                pri_w,
                                FONT_BODY_LG,
                                TextAlign::Center,
                                pri_col,
                            );

                            // Right action (instant 1-push Forget)
                            let (fgt_w, fgt_col) = if is_fgt_foc {
                                (FontWeight::Semibold, rgba(RGB_AMBER_WARM, exp_a))
                            } else {
                                (FontWeight::Regular, rgba(RGB_AMBER_WARM, 0.70 * exp_a))
                            };
                            self.text.push_text(
                                "Forget",
                                fgt_x,
                                act_y,
                                fgt_w,
                                FONT_BODY_LG,
                                TextAlign::Center,
                                fgt_col,
                            );
                        }
                    } else if is_pair_new {
                        self.text.push_text(
                            "›",
                            ROW_VALUE_RIGHT_X,
                            y,
                            FontWeight::Medium,
                            FONT_ROW_TITLE,
                            TextAlign::Right,
                            rgba(RGB_ICE_CYAN, row_alpha),
                        );
                    } else if matches!(row.id, SettingRowId::VehicleGroup(_)) {
                        // Quiet right-aligned group item count + chevron (`6  ›`), pure Kodo open space.
                        let hcol = if is_foc {
                            rgba(RGB_WHITE, row_alpha)
                        } else {
                            rgba(RGB_TEXT_HINT, day_mix(0.76, 0.90, f.day_w) * row_alpha)
                        };
                        self.text.push_text(
                            hint.as_str(),
                            ROW_VALUE_RIGHT_X,
                            y,
                            if is_foc {
                                FontWeight::Medium
                            } else {
                                FontWeight::Regular
                            },
                            FONT_CAPTION,
                            TextAlign::Right,
                            hcol,
                        );
                    } else {
                        let hcol = if is_foc {
                            rgba(RGB_WHITE, row_alpha)
                        } else {
                            rgba(RGB_TEXT_BODY, day_mix(0.84, 0.94, f.day_w) * row_alpha)
                        };
                        self.text.push_text(
                            hint.as_str(),
                            ROW_VALUE_RIGHT_X,
                            y,
                            if is_foc {
                                FontWeight::Medium
                            } else {
                                FontWeight::Regular
                            },
                            FONT_BODY,
                            TextAlign::Right,
                            hcol,
                        );
                    }
                }
                SettingKind::Info { val } => {
                    self.text.push_truncated(
                        val.as_str(),
                        320.0,
                        ROW_VALUE_RIGHT_X,
                        y,
                        FontWeight::Regular,
                        FONT_CAPTION,
                        TextAlign::Right,
                        [
                            0.835,
                            0.875,
                            0.922,
                            day_mix(0.82, 0.94, f.day_w) * row_alpha,
                        ],
                    );
                }
            }
        }

        let feather = Some(layout.feather());
        self.flush_ribbons_with_feather(&pane_mvp, feather);
        self.flush_text_with_feather(&pane_mvp, feather);
    }
}
