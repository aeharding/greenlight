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
            // Classic automotive oil can body + angled spout + rear handle + top filler cap + drop
            r.begin_path(px(-6.5), py(-1.0), color);
            r.path_line_to(px(3.2), py(-1.0), color);
            r.path_line_to(px(6.4), py(-3.8), color);
            r.path_line_to(px(10.0), py(-2.6), color);
            r.path_line_to(px(5.2), py(4.2), color);
            r.path_line_to(px(-6.0), py(4.2), color);
            r.stroke_path(lw, true, true);

            // Rear loop handle
            r.begin_path(px(-6.5), py(-0.8), color);
            r.path_line_to(px(-10.2), py(-3.6), color);
            r.path_line_to(px(-7.4), py(-6.0), color);
            r.path_line_to(px(-4.6), py(-3.2), color);
            r.stroke_path(lw * 0.92, false, true);

            // Filler cap on top
            r.push_segment(px(-2.4), py(-4.0), px(1.6), py(-4.0), lw, color, true);
            r.push_segment(px(-0.4), py(-4.0), px(-0.4), py(-1.0), lw, color, true);

            // Falling oil droplet below spout tip
            r.push_disc(px(10.2), py(2.8), (1.8 * s).max(1.4), color);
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
            // Curved windshield glass + twin spray arcs + droplets
            r.begin_path(px(-9.4), py(-3.8), color);
            r.path_quad_to(px(0.0), py(-8.2), px(9.4), py(-3.8), 8, color);
            r.path_line_to(px(6.4), py(5.6), color);
            r.path_quad_to(px(0.0), py(3.0), px(-6.4), py(5.6), 8, color);
            r.stroke_path(lw, true, true);

            // Twin spray arcs rising from center cowl
            r.begin_path(px(0.0), py(5.4), color);
            r.path_quad_to(px(-3.6), py(0.4), px(-4.8), py(-2.0), 5, color);
            r.stroke_path(lw * 0.82, false, true);
            r.begin_path(px(0.0), py(5.4), color);
            r.path_quad_to(px(3.6), py(0.4), px(4.8), py(-2.0), 5, color);
            r.stroke_path(lw * 0.82, false, true);
            r.push_disc(px(0.0), py(-2.2), (1.3 * s).max(1.1), color);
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
