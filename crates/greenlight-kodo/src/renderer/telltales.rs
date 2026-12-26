//! Zero-allocation procedural vector telltale icons and severity color tokens for Vehicle Warnings.
//!
//! Draws crisp ISO-inspired automotive telltales scaled cleanly around `(cx, cy)` using only
//! `RibbonBatcher` vector primitives (zero raster textures, zero heap allocations).

use core::f32::consts::{PI, TAU};

use super::geometry::RibbonBatcher;
use crate::state::{WarningIconKind, WarningSeverity};

/// Crimson `#F87171` (Critical spine / telltale) & warm rose `#FCA5A5` (Critical text).
pub(super) const RGB_WARN_CRIT_SPINE: [f32; 3] = [248.0 / 255.0, 113.0 / 255.0, 113.0 / 255.0];
pub(super) const RGB_WARN_CRIT_TEXT: [f32; 3] = [252.0 / 255.0, 165.0 / 255.0, 165.0 / 255.0];

/// Amber `#F59E0B` (Caution spine / telltale) & warm amber `#FDE68A` (Caution text).
pub(super) const RGB_WARN_CAUT_SPINE: [f32; 3] = [245.0 / 255.0, 158.0 / 255.0, 11.0 / 255.0];
pub(super) const RGB_WARN_CAUT_TEXT: [f32; 3] = [253.0 / 255.0, 230.0 / 255.0, 138.0 / 255.0];

/// Sky-ice `#7DD3FC` (Info spine / telltale) & soft ice `#BAE6FD` (Info text).
pub(super) const RGB_WARN_INFO_SPINE: [f32; 3] = [125.0 / 255.0, 211.0 / 255.0, 252.0 / 255.0];
pub(super) const RGB_WARN_INFO_TEXT: [f32; 3] = [186.0 / 255.0, 230.0 / 255.0, 253.0 / 255.0];

/// Returns `(spine_and_icon_rgb, warm_text_rgb)` for a [`WarningSeverity`].
#[inline]
pub(super) const fn warning_severity_palette(sev: WarningSeverity) -> ([f32; 3], [f32; 3]) {
    match sev {
        WarningSeverity::Critical => (RGB_WARN_CRIT_SPINE, RGB_WARN_CRIT_TEXT),
        WarningSeverity::Caution => (RGB_WARN_CAUT_SPINE, RGB_WARN_CAUT_TEXT),
        WarningSeverity::Info => (RGB_WARN_INFO_SPINE, RGB_WARN_INFO_TEXT),
    }
}

/// Push a 2D feathered left-to-right silk wash that melts organically to `0.0` alpha along the
/// top, bottom, and right edges (zero boxy card borders).
#[inline]
pub(super) fn push_horizontal_wash(
    r: &mut RibbonBatcher,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    left_col: [f32; 4],
    right_col: [f32; 4],
) {
    let ym = 0.5 * (y0 + y1);
    let zero_l = [left_col[0], left_col[1], left_col[2], 0.0];
    let zero_r = [right_col[0], right_col[1], right_col[2], 0.0];
    r.push_quad_4col(
        (x0, y0),
        (x1, y0),
        (x0, ym),
        (x1, ym),
        zero_l,
        zero_r,
        left_col,
        right_col,
    );
    r.push_quad_4col(
        (x0, ym),
        (x1, ym),
        (x0, y1),
        (x1, y1),
        left_col,
        right_col,
        zero_l,
        zero_r,
    );
}

/// Draw a procedural vector automotive telltale centered at `(cx, cy)` with nominal bounding box
/// `size × size` pixels (designed on a `24 × 24` unit grid, scaled cleanly by `size / 24.0`).
#[allow(clippy::too_many_arguments)]
pub(super) fn push_telltale_icon(
    r: &mut RibbonBatcher,
    kind: WarningIconKind,
    cx: f32,
    cy: f32,
    size: f32,
    stroke_w: f32,
    color: [f32; 4],
) {
    if size <= 1.0 || color[3] <= 0.002 {
        return;
    }
    let s = size / 24.0;
    let px = |x: f32| cx + x * s;
    let py = |y: f32| cy + y * s;
    let lw = stroke_w.max(1.2);

    match kind {
        WarningIconKind::Oil => {
            // Angled handle and shallow spout. Use round joins so the switchbacks stay intact.
            // Make taller negative spaces in the list, where the can is only 26 px across.
            let sy = s * if size < 34.0 { 1.26 } else { 1.10 };
            let py = |v: f32| cy + v * sy;
            let stroke = (1.21 * s).max(1.48);
            let line = |r: &mut RibbonBatcher, pts: &[(f32, f32)]| {
                for p in pts.windows(2) {
                    r.push_segment(
                        px(p[0].0),
                        py(p[0].1),
                        px(p[1].0),
                        py(p[1].1),
                        stroke,
                        color,
                        true,
                    );
                }
            };
            line(
                r,
                &[
                    (-7.0, 1.55),
                    (-10.85, -0.36),
                    (-9.8, -3.15),
                    (-7.0, -2.0),
                    (-7.0, 3.98),
                    (2.1, 3.98),
                    (8.88, -3.15),
                    (10.1, -1.6),
                ],
            );
            line(
                r,
                &[(-7.0, -1.20), (-0.88, -1.20), (0.76, 0.0), (8.88, -3.15)],
            );
            r.push_segment(
                px(-3.3),
                py(-1.2),
                px(-3.3),
                py(-3.0),
                stroke * 1.12,
                color,
                false,
            );
            r.push_rounded_rect_fill(px(-5.1), py(-4.85), px(-1.5), py(-2.75), 0.58 * s, color);
            let dx = if size < 34.0 {
                px(10.28).floor() + 0.5
            } else {
                px(10.28).round()
            };
            let base = py(2.42).floor() + 0.5;
            let radius = (1.25 * s).max(1.96);
            let top = py(-0.36);
            for i in 0..=5 {
                let t = i as f32 * 0.2;
                r.push_disc(
                    dx,
                    top + 0.48 + t * (base - top - 0.48),
                    0.50 + t * (radius - 0.50),
                    color,
                );
            }
        }
        WarningIconKind::GlowPlug => {
            // One continuous resistance wire. Both hanging loops cross the top arch.
            let stroke = (0.90 * s).max(1.28);
            r.push_arc_stroke(cx, cy, 11.0 * s, 0.0, TAU, stroke, color, 44, false);
            r.begin_path(px(-7.16), py(-3.9), color);
            r.path_cubic_to(
                px(-3.9),
                py(-6.0),
                px(-0.96),
                py(-2.5),
                px(-0.96),
                py(1.22),
                15,
                color,
            );
            r.path_cubic_to(
                px(-0.96),
                py(5.83),
                px(-4.3),
                py(5.83),
                px(-4.3),
                py(1.45),
                13,
                color,
            );
            r.path_cubic_to(
                px(-4.3),
                py(-1.52),
                px(-2.60),
                py(-4.65),
                cx,
                py(-4.65),
                14,
                color,
            );
            r.path_cubic_to(
                px(2.60),
                py(-4.65),
                px(4.3),
                py(-1.52),
                px(4.3),
                py(1.45),
                14,
                color,
            );
            r.path_cubic_to(
                px(4.3),
                py(5.83),
                px(0.96),
                py(5.83),
                px(0.96),
                py(1.22),
                13,
                color,
            );
            r.path_cubic_to(
                px(0.96),
                py(-2.5),
                px(3.9),
                py(-6.0),
                px(7.16),
                py(-3.9),
                15,
                color,
            );
            r.stroke_path(stroke, false, true);
        }
        WarningIconKind::Coolant => {
            // Thermometer stem + bulb + 3 graduated marks + wavy coolant horizon
            r.push_segment(px(0.0), py(-9.0), px(0.0), py(3.2), lw, color, true);
            r.push_disc(px(0.0), py(4.6), (2.4 * s).max(1.8), color);
            for &ty in &[-6.2f32, -3.2, -0.2] {
                r.push_segment(px(2.4), py(ty), px(5.8), py(ty), lw * 0.85, color, true);
            }
            // Twin coolant waves underneath
            for &(wy, hw) in &[(7.2f32, 9.5f32), (10.0f32, 7.2f32)] {
                r.begin_path(px(-hw), py(wy), color);
                r.path_quad_to(px(-hw * 0.5), py(wy - 1.8), px(0.0), py(wy), 4, color);
                r.path_quad_to(px(hw * 0.5), py(wy + 1.8), px(hw), py(wy), 4, color);
                r.stroke_path(lw * 0.85, false, true);
            }
        }
        WarningIconKind::Battery => {
            // Battery casing + top +/- terminals + minus & plus signs
            r.push_rounded_rect_stroke(px(-9.4), py(-4.8), px(9.4), py(6.8), 2.0 * s, lw, color);
            r.push_segment(px(-6.4), py(-7.2), px(-3.2), py(-7.2), lw, color, true);
            r.push_segment(px(3.2), py(-7.2), px(6.4), py(-7.2), lw, color, true);
            r.push_segment(
                px(-4.8),
                py(-7.2),
                px(-4.8),
                py(-4.8),
                lw * 0.9,
                color,
                true,
            );
            r.push_segment(px(4.8), py(-7.2), px(4.8), py(-4.8), lw * 0.9, color, true);
            // Minus bar on left, plus cross on right
            r.push_segment(px(-6.6), py(1.0), px(-2.6), py(1.0), lw * 0.9, color, true);
            r.push_segment(px(2.6), py(1.0), px(6.6), py(1.0), lw * 0.9, color, true);
            r.push_segment(px(4.6), py(-1.0), px(4.6), py(3.0), lw * 0.9, color, true);
        }
        WarningIconKind::Brake => {
            // Inner ring + flanking brake-shoe arcs + exclamation mark
            r.push_arc_stroke(cx, cy, 7.2 * s, 0.0, TAU, lw, color, 20, false);
            r.push_arc_stroke(cx, cy, 10.6 * s, PI - 0.72, PI + 0.72, lw, color, 10, true);
            r.push_arc_stroke(cx, cy, 10.6 * s, -0.72, 0.72, lw, color, 10, true);
            r.push_segment(px(0.0), py(-3.8), px(0.0), py(0.9), lw, color, true);
            r.push_disc(px(0.0), py(3.7), (1.35 * s).max(1.2), color);
        }
        WarningIconKind::Engine => {
            // Classic MIL engine block outline + top air cleaner cap
            r.push_segment(px(-3.6), py(-8.2), px(3.6), py(-8.2), lw, color, true);
            r.push_segment(px(0.0), py(-8.2), px(0.0), py(-5.2), lw, color, true);
            r.begin_path(px(-6.2), py(-5.2), color);
            r.path_line_to(px(4.2), py(-5.2), color);
            r.path_line_to(px(6.2), py(-2.6), color);
            r.path_line_to(px(9.2), py(-2.6), color);
            r.path_line_to(px(9.2), py(4.0), color);
            r.path_line_to(px(6.2), py(4.0), color);
            r.path_line_to(px(4.4), py(6.4), color);
            r.path_line_to(px(-4.4), py(6.4), color);
            r.path_line_to(px(-6.6), py(3.4), color);
            r.path_line_to(px(-9.2), py(3.4), color);
            r.path_line_to(px(-9.2), py(-2.4), color);
            r.path_line_to(px(-6.6), py(-2.4), color);
            r.stroke_path(lw, true, true);
        }
        WarningIconKind::Tpms => {
            // Tire cross-section U-bowl + bottom tread ticks + exclamation mark
            r.begin_path(px(-6.8), py(-6.6), color);
            r.path_quad_to(px(-10.8), py(0.6), px(-6.4), py(7.2), 6, color);
            r.path_line_to(px(6.4), py(7.2), color);
            r.path_quad_to(px(10.8), py(0.6), px(6.8), py(-6.6), 6, color);
            r.stroke_path(lw, false, true);
            for &tx in &[-4.4f32, 0.0, 4.4] {
                r.push_segment(px(tx), py(7.2), px(tx), py(9.6), lw * 0.85, color, true);
            }
            r.push_segment(px(0.0), py(-4.2), px(0.0), py(0.8), lw, color, true);
            r.push_disc(px(0.0), py(3.8), (1.35 * s).max(1.2), color);
        }
        WarningIconKind::Fuel => {
            // Fuel dispenser body + window + base + nozzle hose
            r.push_rounded_rect_stroke(px(-6.8), py(-8.2), px(3.2), py(8.4), 1.8 * s, lw, color);
            r.push_rounded_rect_stroke(
                px(-4.4),
                py(-5.6),
                px(0.8),
                py(-1.4),
                0.8 * s,
                lw * 0.8,
                color,
            );
            r.push_segment(px(-8.4), py(8.4), px(4.8), py(8.4), lw, color, true);
            r.begin_path(px(3.2), py(-2.2), color);
            r.path_line_to(px(6.4), py(-2.2), color);
            r.path_line_to(px(6.4), py(4.8), color);
            r.path_quad_to(px(9.2), py(4.8), px(9.2), py(1.6), 4, color);
            r.path_line_to(px(9.2), py(-4.6), color);
            r.path_line_to(px(6.6), py(-7.4), color);
            r.stroke_path(lw * 0.9, false, true);
        }
        WarningIconKind::Adas => {
            // Forward radar wave arcs + vehicle silhouette below
            r.push_arc_stroke(
                cx,
                py(1.0),
                5.4 * s,
                -PI * 0.78,
                -PI * 0.22,
                lw * 0.9,
                color,
                8,
                true,
            );
            r.push_arc_stroke(
                cx,
                py(1.0),
                9.4 * s,
                -PI * 0.78,
                -PI * 0.22,
                lw * 0.9,
                color,
                10,
                true,
            );
            // Compact front vehicle outline
            r.push_rounded_rect_stroke(px(-7.4), py(2.0), px(7.4), py(7.6), 1.8 * s, lw, color);
            r.push_segment(px(-5.2), py(2.0), px(-3.6), py(-1.2), lw * 0.9, color, true);
            r.push_segment(px(-3.6), py(-1.2), px(3.6), py(-1.2), lw * 0.9, color, true);
            r.push_segment(px(3.6), py(-1.2), px(5.2), py(2.0), lw * 0.9, color, true);
            r.push_segment(px(-5.6), py(7.6), px(-5.6), py(9.6), lw, color, true);
            r.push_segment(px(5.6), py(7.6), px(5.6), py(9.6), lw, color, true);
        }
        WarningIconKind::Snowflake => {
            // 6-spoke ice crystal with clean angled barbs (pure sin/cos geometry)
            const ANGLES: [f32; 3] = [0.0, PI / 3.0, 2.0 * PI / 3.0];
            for &ang in &ANGLES {
                let (sa, ca) = ang.sin_cos();
                r.push_segment(
                    px(-ca * 9.4),
                    py(-sa * 9.4),
                    px(ca * 9.4),
                    py(sa * 9.4),
                    lw * 0.9,
                    color,
                    true,
                );
                // Small V-barbs on both tips of each spoke
                for &sign in &[-1.0f32, 1.0] {
                    let bx = sign * ca * 6.2;
                    let by = sign * sa * 6.2;
                    for &off in &[-0.65f32, 0.65] {
                        let (sb, cb) = (ang + off).sin_cos();
                        r.push_segment(
                            px(bx),
                            py(by),
                            px(bx + sign * cb * 3.0),
                            py(by + sign * sb * 3.0),
                            lw * 0.78,
                            color,
                            true,
                        );
                    }
                }
            }
        }
        WarningIconKind::Washer => {
            // Fan-shaped glass with a single blade on the lower pivot.
            let stroke = (0.85 * s).max(1.34);
            r.begin_path(px(-10.9), cy, color);
            r.path_quad_to(cx, py(-7.7), px(10.9), cy, 20, color);
            r.stroke_path(stroke, false, true);
            for sign in [-1.0, 1.0] {
                r.push_segment(
                    px(10.9 * sign),
                    cy,
                    px(4.25 * sign),
                    py(6.42),
                    stroke,
                    color,
                    true,
                );
            }
            r.begin_path(px(-4.25), py(6.42), color);
            r.path_quad_to(cx, py(3.93), px(4.25), py(6.42), 12, color);
            r.stroke_path(stroke, false, true);
            r.push_segment(
                cx,
                py(8.15),
                px(-5.55),
                py(-1.25),
                stroke * 1.09,
                color,
                true,
            );
            r.push_disc(cx, py(8.15), s * 1.12, color);

            // Thin out the spray at list size so the jets stay dotted.
            let small = size < 34.0;
            let dot = if small { 1.05 } else { 1.10 };

            // Snap the spray to pairs of pixels, keeping both arcs even at 28 px.
            let spray = |r: &mut RibbonBatcher, dx: f32, dy: f32| {
                r.push_disc(px(dx).round(), py(dy).round(), dot, color);
            };
            spray(r, 0.0, -5.95);
            let jets: &[(f32, f32)] = if small {
                &[(1.80, -8.60), (4.26, -9.60), (6.75, -8.60), (7.44, -6.0)]
            } else {
                &[
                    (1.12, -7.95),
                    (2.65, -9.1),
                    (4.45, -9.1),
                    (6.0, -7.95),
                    (6.7, -5.95),
                ]
            };
            for &(dx, dy) in jets {
                spray(r, dx, dy);
                spray(r, -dx, dy);
            }
            let count = if small { 3 } else { 4 };
            for i in 0..count {
                spray(r, 0.0, -1.80 + 4.86 * i as f32 / (count - 1) as f32);
            }
        }
        WarningIconKind::WarningTriangle => {
            // Crisp automotive warning triangle + exclamation mark
            r.begin_path(px(0.0), py(-9.2), color);
            r.path_line_to(px(10.0), py(8.0), color);
            r.path_line_to(px(-10.0), py(8.0), color);
            r.stroke_path(lw, true, true);
            r.push_segment(px(0.0), py(-3.2), px(0.0), py(2.0), lw, color, true);
            r.push_disc(px(0.0), py(5.0), (1.35 * s).max(1.15), color);
        }
    }
}
