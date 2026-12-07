//! PASS 6: Settings category ridge and scrollable row plane (Z=2).

use core::fmt::Write;

use super::{day_mix, KodoRenderer};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::smoothstep;
use crate::state::{
    format_mm_ss, settings_cat_x, settings_cat_y, KodoEngine, KodoFrameState, SettingKind,
    SettingRowId, SettingsZone,
};

/// Real 7-inch Mazda backlit TN-LVDS floor for safety-inhibited Settings rows (`#55`).
/// Avoids double-dimming by `valley_dim` / `row_dim` so `"Park Required"` rows stay
/// unmistakably dimmed vs `1.0` active rows while remaining 100% legible under ambient glare.
#[inline]
pub(super) fn inhibited_row_alpha(day_w: f32) -> f32 {
    day_mix(0.62, 0.72, day_w)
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
    let valley_dim = day_mix(0.76, 0.86, day_w);
    let row_dim = day_mix(0.80, 0.90, day_w);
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
        let browse_alpha = ui_vis * smoothstep(0.04, 0.58, f.screen_w[1]);
        let adj_w = f.adjust_w.clamp(0.0, 1.0);
        let inline_s = f.takeover_w.clamp(0.0, 1.0);
        let in_rail = f.set_zone == SettingsZone::Rail;

        // ------------------------------------------------------------------
        // Plane 6a: Settings Horizon Ridge (y=126) + Category Headers
        // ------------------------------------------------------------------
        let ridge_mvp = f.pose_set_rail.to_mvp_800x480();
        let ridge_alpha = browse_alpha * (1.0 - 0.36 * adj_w);
        if ridge_alpha > 0.015 {
            self.ribbons.clear();
            self.text.clear();

            self.ribbons.push_settings_ridge(
                f.cat_x,
                f.rail_act,
                f.col_a,
                set_vis * (1.0 - 0.35 * adj_w),
                day_boost,
            );

            let dim_in = day_mix(0.68, 0.82, f.day_w);
            let dim_out = day_mix(0.52, 0.68, f.day_w);
            let cat_count = cats.len();
            for (i, cat) in cats.iter().enumerate() {
                let cx = settings_cat_x(i, cat_count);
                let cy = settings_cat_y(cx);
                let is_sel = i == f.set_cat_idx;
                let is_foc = in_rail && is_sel;
                let (w, sz, col) = if is_foc {
                    (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, ridge_alpha])
                } else if is_sel {
                    (
                        FontWeight::Medium,
                        22.0,
                        [1.0, 1.0, 1.0, day_mix(0.88, 0.96, f.day_w) * ridge_alpha],
                    )
                } else {
                    (
                        FontWeight::Regular,
                        20.0,
                        [0.863, 0.902, 0.941, (if in_rail { dim_in } else { dim_out }) * ridge_alpha],
                    )
                };
                self.text
                    .push_text(cat.name, cx, cy, w, sz, TextAlign::Center, col);
            }

            self.flush_ribbons(&ridge_mvp, false);
            self.flush_text(&ridge_mvp, false);
        }

        // ------------------------------------------------------------------
        // Plane 6b: Settings Valley Rows (hinged at y=126, optical feather mask!)
        // ------------------------------------------------------------------
        let pane_mvp = f.pose_set_pane.to_mvp_800x480();
        let cat = &cats[f.set_cat_idx.min(cats.len() - 1)];
        let pane_active = 1.0 - f.rail_act;

        self.ribbons.clear();
        self.text.clear();

        // 1. Scrolling horizon depth hairlines between rows
        let hair_a = (0.042 + (0.090 - 0.042) * f.rail_act)
            * (1.0 - 0.55 * adj_w)
            * set_vis
            * day_boost;
        for i in 0..cat.rows.len().saturating_sub(1) {
            let y_sep = crate::state::SET_ROW_TOP + (i as f32 + 0.5) * crate::state::SET_ROW_PITCH
                - f.set_scroll_y;
            if (130.0..=476.0).contains(&y_sep) {
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    y_sep,
                    326.0,
                    1.55,
                    3.2,
                    1.45,
                    [0.88, 0.93, 1.0, hair_a],
                    36,
                );
            }
        }

        // 2. Full-width active row focus beam + soft aura
        if pane_active > 0.01 {
            let focus_dim = if cat
                .rows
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
                320.0,
                38.0,
                [
                    glow_col[0],
                    glow_col[1],
                    glow_col[2],
                    0.14 * pane_active * set_vis * day_boost * focus_dim,
                ],
            );
            self.ribbons.push_tapered_h_beam(
                400.0,
                f.row_screen_y + 28.0,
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
                44,
            );
        }

        // 3. Right-edge whisper-fine scroll filament (`x=774, y=166..414`)
        // Whisper-subtle on Horizon Ridge (~0.16), rises smoothly once pivoted into Valley rows.
        if f.scroll_vis > 0.01 {
            let ridge_damp = 0.16 + 0.84 * pane_active;
            let sv = f.scroll_vis * ridge_damp * set_vis * day_boost;
            self.ribbons
                .push_segment(774.0, 166.0, 774.0, 414.0, 1.4, [0.95, 0.98, 1.0, 0.06 * sv], true);
            let t0 = f.set_scroll_meta[2];
            let t1 = f.set_scroll_meta[3];
            self.ribbons
                .push_segment(774.0, t0, 774.0, t1, 2.7, [0.95, 0.98, 1.0, 0.72 * sv], true);
        }

        // 4. Settings rows (labels + toggles + resting/inline-silk sliders + cycles + info)
        // Calibrated for Mazda 7" TN-LVDS panel: avoid double-dimming left labels when browsing
        // the top Horizon Ridge (`in_rail`) or when a safety-inhibited row shows `"Park Required"`.
        for (i, row) in cat.rows.iter().enumerate() {
            let y = crate::state::SET_ROW_TOP + i as f32 * crate::state::SET_ROW_PITCH - f.set_scroll_y;
            if !(112.0..=494.0).contains(&y) {
                continue;
            }
            let is_foc = !in_rail && i == f.set_row_idx;
            let is_adj = f.set_zone == SettingsZone::Adjust && i == f.set_row_idx;
            let disabled_badge = engine.setting_row_disabled_badge(row.id);
            let (row_alpha, label_alpha) = settings_row_alphas(
                in_rail,
                is_foc,
                is_adj,
                disabled_badge.is_some(),
                adj_w,
                browse_alpha,
                f.day_w,
            );

            let (lw, lsz, lcol) = if is_foc || is_adj {
                (FontWeight::Medium, 27.0, [1.0, 1.0, 1.0, label_alpha])
            } else {
                (FontWeight::Regular, 22.0, [0.910, 0.941, 0.973, label_alpha])
            };
            self.text.push_truncated(
                row.label_str(),
                410.0,
                64.0,
                y,
                lw,
                lsz,
                TextAlign::Left,
                lcol,
            );

            match row.kind {
                SettingKind::Toggle { on } => {
                    let tcol = if on {
                        [1.0, 1.0, 1.0, row_alpha]
                    } else {
                        [0.765, 0.816, 0.875, day_mix(0.68, 0.82, f.day_w) * row_alpha]
                    };
                    self.text.push_text(
                        if on { "On" } else { "Off" },
                        662.0,
                        y,
                        FontWeight::Medium,
                        19.0,
                        TextAlign::Right,
                        tcol,
                    );
                    let track_a = if on {
                        day_mix(0.58, 0.75, f.day_w)
                    } else {
                        day_mix(0.22, 0.36, f.day_w)
                    } * row_alpha;
                    self.ribbons
                        .push_segment(682.0, y, 732.0, y, 3.0, [1.0, 1.0, 1.0, track_a], true);
                    let knob_col = if on {
                        [1.0, 1.0, 1.0, row_alpha]
                    } else {
                        [0.769, 0.816, 0.871, day_mix(0.65, 0.82, f.day_w) * row_alpha]
                    };
                    self.ribbons
                        .push_disc(if on { 730.0 } else { 684.0 }, y, 7.5, knob_col);
                }
                SettingKind::Slider {
                    val,
                    min,
                    max,
                    unit,
                    format,
                    ..
                } => {
                    let s_expand = if is_foc { inline_s } else { 0.0 };
                    let norm = if is_foc && s_expand > 0.02 {
                        f.slider_norm.clamp(0.0, 1.0)
                    } else {
                        ((val - min) as f32 / (max - min).max(1) as f32).clamp(0.0, 1.0)
                    };
                    let x0 = 448.0 + (296.0 - 448.0) * s_expand;
                    let x1 = 632.0 + (626.0 - 632.0) * s_expand;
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
                            2.0,
                            [1.0, 1.0, 1.0, (0.28 + 0.14 * s_expand) * row_alpha],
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
                            3.0,
                            [1.0, 1.0, 1.0, day_mix(0.18, 0.32, f.day_w) * rest_a],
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
                                    3.5,
                                    [1.0, 1.0, 1.0, rest_a],
                                    true,
                                );
                            }
                        } else if (fx - x0).abs() > 1.5 {
                            self.ribbons
                                .push_segment(x0, y, fx, y, 3.5, [1.0, 1.0, 1.0, rest_a], true);
                        }
                        self.ribbons.push_disc(fx, y, 5.5, [1.0, 1.0, 1.0, rest_a]);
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
                    let val_px = (21.0 + 6.0 * s_expand).round();
                    let val_col = if s_expand > 0.25 {
                        [0.820, 0.980, 0.898, row_alpha]
                    } else {
                        [1.0, 1.0, 1.0, row_alpha]
                    };
                    self.text.push_text(
                        val_label.as_str(),
                        736.0,
                        y,
                        FontWeight::Medium,
                        val_px,
                        TextAlign::Right,
                        val_col,
                    );
                }
                SettingKind::Cycle { options, idx } => {
                    let opt = options.get(idx).copied().unwrap_or("");
                    self.str_buf.clear();
                    let _ = if is_adj {
                        write!(self.str_buf, "‹  {opt}  ›")
                    } else {
                        write!(self.str_buf, "{opt}  ›")
                    };
                    let (cw, csz, ccol) = if is_adj {
                        (FontWeight::Medium, 24.0, [0.820, 0.980, 0.898, row_alpha])
                    } else {
                        (
                            FontWeight::Regular,
                            21.0,
                            [0.886, 0.910, 0.941, day_mix(0.84, 0.94, f.day_w) * row_alpha],
                        )
                    };
                    self.text.push_text(
                        self.str_buf.as_str(),
                        736.0,
                        y,
                        cw,
                        csz,
                        TextAlign::Right,
                        ccol,
                    );
                }
                SettingKind::Action { hint, .. } => {
                    if let Some(badge) = disabled_badge {
                        // Moving / interlock-guarded row (#55, real 7" TN-LVDS calibrated):
                        // crisp [0.80, 0.86, 0.92, inhibited_alpha], NO chevron, zero double-dim!
                        self.text.push_text(
                            badge,
                            732.0,
                            y,
                            FontWeight::Regular,
                            19.0,
                            TextAlign::Right,
                            [0.80, 0.86, 0.92, row_alpha],
                        );
                    } else if row.id == SettingRowId::CarPlayPairNew && f.pairing_active {
                        // Active BT pairing countdown + 1-step Cancel right on the Pair New iPhone row
                        let rem = format_mm_ss(f.pairing_remaining_s.ceil());
                        self.text.push_text(
                            rem.as_str(),
                            636.0,
                            y,
                            FontWeight::Medium,
                            19.0,
                            TextAlign::Right,
                            [0.655, 0.953, 0.816, row_alpha],
                        );
                        self.ribbons.push_segment(
                            652.0,
                            y - 9.0,
                            652.0,
                            y + 9.0,
                            1.2,
                            [1.0, 1.0, 1.0, 0.22 * row_alpha],
                            false,
                        );
                        let cancel_a = if is_foc {
                            row_alpha
                        } else {
                            day_mix(0.82, 0.92, f.day_w) * row_alpha
                        };
                        self.text.push_text(
                            "Cancel",
                            736.0,
                            y,
                            FontWeight::Medium,
                            20.0,
                            TextAlign::Right,
                            [1.0, 1.0, 1.0, cancel_a],
                        );
                        if is_foc {
                            self.ribbons.push_tapered_h_beam(
                                704.0,
                                y + 22.0,
                                29.0,
                                1.4,
                                3.6,
                                1.25,
                                [0.95, 0.98, 1.0, 0.78 * set_vis * day_boost],
                                16,
                            );
                        }
                    } else if let SettingRowId::CarPlayPairedDevice(dev_idx) = row.id
                        && let Some(dev) = engine.paired_devices().get(dev_idx)
                    {
                        if dev.connecting {
                            self.text.push_text(
                                "Connecting…",
                                636.0,
                                y,
                                FontWeight::Medium,
                                19.0,
                                TextAlign::Right,
                                [0.655, 0.953, 0.816, row_alpha],
                            );
                            self.ribbons.push_segment(
                                652.0,
                                y - 9.0,
                                652.0,
                                y + 9.0,
                                1.2,
                                [1.0, 1.0, 1.0, 0.22 * row_alpha],
                                false,
                            );
                            let cancel_a = if is_foc {
                                row_alpha
                            } else {
                                day_mix(0.82, 0.92, f.day_w) * row_alpha
                            };
                            self.text.push_text(
                                "Cancel",
                                736.0,
                                y,
                                FontWeight::Medium,
                                20.0,
                                TextAlign::Right,
                                [1.0, 1.0, 1.0, cancel_a],
                            );
                            if is_foc {
                                self.ribbons.push_tapered_h_beam(
                                    704.0,
                                    y + 22.0,
                                    29.0,
                                    1.4,
                                    3.6,
                                    1.25,
                                    [0.95, 0.98, 1.0, 0.78 * set_vis * day_boost],
                                    16,
                                );
                            }
                        } else if is_foc {
                            let (pri_txt, pri_w, pri_col) = if dev.connected {
                                (
                                    "Connected",
                                    FontWeight::Medium,
                                    [0.525, 0.937, 0.675, row_alpha],
                                )
                            } else if !f.row_forget_focus {
                                ("Connect", FontWeight::Medium, [1.0, 1.0, 1.0, row_alpha])
                            } else {
                                (
                                    "Connect",
                                    FontWeight::Regular,
                                    [0.796, 0.835, 0.882, day_mix(0.76, 0.88, f.day_w) * row_alpha],
                                )
                            };
                            self.text.push_text(
                                pri_txt,
                                636.0,
                                y,
                                pri_w,
                                19.0,
                                TextAlign::Right,
                                pri_col,
                            );
                            self.ribbons.push_segment(
                                652.0,
                                y - 9.0,
                                652.0,
                                y + 9.0,
                                1.2,
                                [1.0, 1.0, 1.0, 0.22 * row_alpha],
                                false,
                            );
                            let (fgt_w, fgt_col) = if f.row_forget_focus {
                                (FontWeight::Medium, [0.992, 0.902, 0.541, row_alpha])
                            } else {
                                (
                                    FontWeight::Regular,
                                    [0.992, 0.860, 0.560, day_mix(0.76, 0.88, f.day_w) * row_alpha],
                                )
                            };
                            self.text.push_text(
                                "Forget",
                                736.0,
                                y,
                                fgt_w,
                                19.0,
                                TextAlign::Right,
                                fgt_col,
                            );
                            if f.row_forget_focus {
                                self.ribbons.push_tapered_h_beam(
                                    705.0,
                                    y + 22.0,
                                    27.0,
                                    1.4,
                                    3.6,
                                    1.25,
                                    [0.992, 0.840, 0.480, 0.84 * set_vis * day_boost],
                                    16,
                                );
                            }
                        } else {
                            let hcol = if dev.connected {
                                [0.525, 0.937, 0.675, row_alpha]
                            } else {
                                [0.886, 0.910, 0.941, day_mix(0.80, 0.92, f.day_w) * row_alpha]
                            };
                            self.text.push_text(
                                hint.as_str(),
                                736.0,
                                y,
                                if dev.connected {
                                    FontWeight::Medium
                                } else {
                                    FontWeight::Regular
                                },
                                21.0,
                                TextAlign::Right,
                                hcol,
                            );
                        }
                    } else {
                        let hcol = if is_foc {
                            [1.0, 1.0, 1.0, row_alpha]
                        } else {
                            [0.886, 0.910, 0.941, day_mix(0.80, 0.92, f.day_w) * row_alpha]
                        };
                        self.text.push_text(
                            hint.as_str(),
                            736.0,
                            y,
                            if is_foc { FontWeight::Medium } else { FontWeight::Regular },
                            21.0,
                            TextAlign::Right,
                            hcol,
                        );
                    }
                }
                SettingKind::Info { val } => {
                    self.text.push_truncated(
                        val.as_str(),
                        320.0,
                        736.0,
                        y,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Right,
                        [0.804, 0.851, 0.902, day_mix(0.78, 0.90, f.day_w) * row_alpha],
                    );
                }
            }
        }

        self.flush_ribbons(&pane_mvp, true);
        self.flush_text(&pane_mvp, true);
    }
}
