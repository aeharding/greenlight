//! PASS 7c: Native 3-Tab Kodo Obsidian Vehicle App (`Screen::Vehicle`, Z=2, Wave 29).
//!
//! Renders `i-ELOOP` (2014-2016 BM Mazda3 5-Door Hatchback CAD wireframe + spinning 18" 10-spoke
//! wheels + live `Wheel -> ALT -> EDLC Capacitor -> DC-DC -> Cabin 12V` kinetic energy streams),
//! `Economy` (Cluster Average + Current Drive + Mazda 3-Icon i-stop Readiness Bar + confirm-gated
//! `Reset Average Fuel`), and `Maintenance` (Flexible Oil Life circular arc gauge + Oil Level &
//! Service Wrench status + 4 confirm-gated parked-only reset actions) with strictly zero heap
//! allocations and zero new GLSL shaders (`<= 2` draw calls per frame, `< 0.8 ms` on Vivante GC2000).

use core::fmt::Write;
use std::f32::consts::{PI, TAU};

use super::{KodoRenderer, day_mix};
use crate::layout::{
    HIT_VEHICLE_ECO_RESET, VEHICLE_MAINT_ROW_X0, VEHICLE_MAINT_ROW_X1, VEHICLE_TAB_BEAM_Y,
    VEHICLE_TAB_XS, VEHICLE_TAB_Y, vehicle_maint_row_y,
};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::{RibbonBatcher, StackStr, smoothstep};
use crate::state::{KodoEngine, KodoFrameState, OilLevelTone, VehicleTab, VehicleZone};
use crate::tokens::{
    FONT_ACTION, FONT_BODY, FONT_BODY_LG, FONT_CAPTION, FONT_MICRO, FONT_ROW_TITLE,
    RGB_AMBER_FOCUS, RGB_CRIMSON_DANGER, RGB_ICE_CYAN, RGB_MINT_CONNECTED, RGB_MINT_GLOW,
    RGB_SLATE_LIGHT, RGB_TEXT_HINT, RGB_TEXT_ROW, RGB_WHITE, SCREEN_CENTER_X, STROKE_HAIRLINE,
    STROKE_STANDARD, rgba,
};
use mzd_protocol::{EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW, EEM_VALID_IELOOP_TOTALS};

/// Exact 2014-2016 BM Mazda3 5-Door Hatchback CAD wireframe coordinates (1:1 match to `eloop-demo.js`).
const CAR_FX: f32 = -175.1;
const CAR_RX: f32 = 191.5;
const CAR_R_TIRE: f32 = 43.63;
const CAR_R_RIM: f32 = 33.26;
const CAR_R_ARCH: f32 = 50.10;
const CAR_CX: f32 = 400.0;
const CAR_SCALE: f32 = 0.98;

const ROAD_Y_APEX: f32 = 344.0;
const ROAD_BOW: f32 = 14.0;

const RGB_SKY_CYAN: [f32; 3] = [56.0 / 255.0, 189.0 / 255.0, 248.0 / 255.0];
const RGB_EMERALD: [f32; 3] = [52.0 / 255.0, 211.0 / 255.0, 153.0 / 255.0];
const RGB_ICE_LIGHT: [f32; 3] = [186.0 / 255.0, 230.0 / 255.0, 253.0 / 255.0];
const RGB_MINT_SOFT: [f32; 3] = [167.0 / 255.0, 243.0 / 255.0, 208.0 / 255.0];

#[inline]
fn road_arc_y(x: f32) -> f32 {
    let u = (x - 400.0) / 372.0;
    ROAD_Y_APEX + ROAD_BOW * u * u
}

#[inline]
fn tone_rgb(tone: OilLevelTone) -> [f32; 3] {
    match tone {
        OilLevelTone::Good => RGB_MINT_CONNECTED,
        OilLevelTone::Warn => RGB_AMBER_FOCUS,
        OilLevelTone::Fault => RGB_CRIMSON_DANGER,
        OilLevelTone::Muted => RGB_SLATE_LIGHT,
    }
}

/// Draw one glowing `Wheel -> ALT -> EDLC -> DC -> Cabin` energy stream with animated starlight pulses.
#[allow(clippy::too_many_arguments)]
fn push_energy_stream(
    r: &mut RibbonBatcher,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    rgb: [f32; 3],
    intensity: f32,
    flow_px: f32,
    vis: f32,
    day_boost: f32,
) {
    // Resting hairline conduit (tuned for 7" backlit TN-LVDS night legibility)
    r.push_segment(
        x0,
        y0,
        x1,
        y1,
        2.0,
        [
            168.0 / 255.0,
            186.0 / 255.0,
            208.0 / 255.0,
            (0.30 * vis).min(1.0),
        ],
        true,
    );
    if intensity <= 0.04 {
        return;
    }
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len = (dx * dx + dy * dy).sqrt().max(1.0);
    let ux = dx / len;
    let uy = dy / len;
    let act = intensity.clamp(0.0, 1.0) * vis * day_boost;

    // Soft outer luminous halo + crisp core filament
    r.begin_path(x0, y0, [rgb[0], rgb[1], rgb[2], (0.30 * act).min(1.0)]);
    r.path_line_to(x1, y1, [rgb[0], rgb[1], rgb[2], (0.30 * act).min(1.0)]);
    r.stroke_path_glow(9.0, 0.24, false);

    r.push_segment(
        x0,
        y0,
        x1,
        y1,
        2.6,
        [rgb[0], rgb[1], rgb[2], (0.90 * act).min(1.0)],
        true,
    );

    // Animated starlight charge packets flowing along the conduit
    let spacing = 30.0f32;
    let off = flow_px.rem_euclid(spacing);
    let mut d = off;
    while d < len {
        let raw = d / len;
        let px = x0 + dx * raw;
        let py = y0 + dy * raw;
        let edge_fade = (raw * PI).sin();
        let tail_len = d.min(15.0);
        if tail_len > 2.0 {
            let tx = px - ux * tail_len;
            let ty = py - uy * tail_len;
            r.push_segment_grad(
                tx,
                ty,
                px,
                py,
                3.2,
                [rgb[0], rgb[1], rgb[2], 0.0],
                [1.0, 1.0, 1.0, (0.76 * act * edge_fade).min(1.0)],
            );
        }
        r.push_radial_glow(
            px,
            py,
            12.0,
            0.22,
            [rgb[0], rgb[1], rgb[2], (0.78 * act * edge_fade).min(1.0)],
        );
        r.push_disc(
            px,
            py,
            2.8,
            [1.0, 1.0, 1.0, (0.95 * act * edge_fade).min(1.0)],
        );
        d += spacing;
    }
}

/// Draw the exact 2014-2016 BM Mazda3 5-Door Hatchback CAD wireframe (1:1 `eloop-demo.js` Béziers).
fn push_mazda3_wireframe(r: &mut RibbonBatcher, cx: f32, cy: f32, scale: f32, alpha: f32) {
    let tx = |x: f32| cx + x * scale;
    let ty = |y: f32| cy + y * scale;
    // Calibrated for real Mazda3 7" TN-LVDS night legibility while staying softer than
    // active cyan/emerald energy flows and bright 10-spoke alloy wheels.
    let col_body = [
        224.0 / 255.0,
        236.0 / 255.0,
        250.0 / 255.0,
        (0.74 * alpha).min(1.0),
    ];
    let col_glass = [
        206.0 / 255.0,
        224.0 / 255.0,
        244.0 / 255.0,
        (0.54 * alpha).min(1.0),
    ];
    let col_b_pillar = [
        196.0 / 255.0,
        214.0 / 255.0,
        236.0 / 255.0,
        (0.34 * alpha).min(1.0),
    ];
    let col_lamps = [224.0 / 255.0, 240.0 / 255.0, 1.0, (0.62 * alpha).min(1.0)];

    // 1. Continuous outer silhouette (front wheel arch -> nose -> hood -> A-pillar -> fastback roof -> hatch -> rear bumper)
    r.begin_path(tx(-221.8), ty(17.9), col_body);
    r.path_cubic_to(
        tx(-247.4),
        ty(19.2),
        tx(-274.1),
        ty(19.2),
        tx(-288.5),
        ty(17.6),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(-297.1),
        ty(14.9),
        tx(-297.9),
        ty(2.6),
        tx(-298.4),
        ty(-10.8),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(-299.2),
        ty(-19.0),
        tx(-300.0),
        ty(-26.2),
        tx(-299.8),
        ty(-32.3),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(-300.4),
        ty(-38.5),
        tx(-300.0),
        ty(-45.7),
        tx(-296.3),
        ty(-48.8),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(-281.3),
        ty(-60.1),
        tx(-256.7),
        ty(-68.7),
        tx(-229.0),
        ty(-74.0),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(-193.0),
        ty(-81.0),
        tx(-154.0),
        ty(-86.8),
        tx(-117.0),
        ty(-90.5),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(-80.1),
        ty(-110.4),
        tx(-39.0),
        ty(-131.5),
        tx(-1.0),
        ty(-141.8),
        7,
        col_body,
    );
    r.path_cubic_to(
        tx(22.6),
        ty(-147.9),
        tx(47.2),
        ty(-149.4),
        tx(70.8),
        ty(-149.2),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(116.0),
        ty(-148.8),
        tx(165.3),
        ty(-144.7),
        tx(201.2),
        ty(-137.7),
        6,
        col_body,
    );
    r.path_line_to(tx(236.8), ty(-138.9), col_body);
    r.path_line_to(tx(230.0), ty(-130.9), col_body);
    r.path_cubic_to(
        tx(246.4),
        ty(-120.6),
        tx(263.9),
        ty(-109.8),
        tx(277.2),
        ty(-100.7),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(288.5),
        ty(-96.0),
        tx(295.7),
        ty(-89.2),
        tx(295.7),
        ty(-80.6),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(295.5),
        ty(-73.4),
        tx(293.0),
        ty(-67.9),
        tx(290.6),
        ty(-63.1),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(297.5),
        ty(-51.8),
        tx(300.8),
        ty(-38.5),
        tx(300.0),
        ty(-25.2),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(299.8),
        ty(-13.9),
        tx(298.8),
        ty(-4.2),
        tx(295.7),
        ty(1.5),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(283.4),
        ty(9.3),
        tx(261.8),
        ty(12.2),
        tx(239.9),
        ty(12.9),
        6,
        col_body,
    );
    r.stroke_path(2.15, false, true);

    // 2. Rocker sill between front & rear arches
    r.push_segment(
        tx(-128.3),
        ty(18.0),
        tx(144.6),
        ty(17.6),
        2.15,
        col_body,
        true,
    );

    // 3. Front & rear wheel-well arches (clockwise over the top of each wheel, exact atan2 endpoints)
    let f_a0 = 17.9_f32.atan2(-221.8 - CAR_FX);
    let f_a1 = 18.0_f32.atan2(-128.3 - CAR_FX) + TAU;
    r.push_arc_stroke(
        tx(CAR_FX),
        ty(0.0),
        CAR_R_ARCH * scale,
        f_a0,
        f_a1,
        2.15,
        col_body,
        22,
        true,
    );
    let r_a0 = 17.6_f32.atan2(144.6 - CAR_RX);
    let r_a1 = 12.9_f32.atan2(239.9 - CAR_RX) + TAU;
    r.push_arc_stroke(
        tx(CAR_RX),
        ty(0.0),
        CAR_R_ARCH * scale,
        r_a0,
        r_a1,
        2.15,
        col_body,
        22,
        true,
    );

    // 4. Daylight opening (side greenhouse glass)
    r.begin_path(tx(-95.5), ty(-84.3), col_glass);
    r.path_cubic_to(
        tx(-55.4),
        ty(-112.4),
        tx(-6.2),
        ty(-136.0),
        tx(48.3),
        ty(-138.5),
        7,
        col_glass,
    );
    r.path_cubic_to(
        tx(107.8),
        ty(-140.6),
        tx(159.1),
        ty(-130.3),
        tx(183.8),
        ty(-115.9),
        7,
        col_glass,
    );
    r.path_cubic_to(
        tx(178.6),
        ty(-108.3),
        tx(167.4),
        ty(-101.5),
        tx(152.0),
        ty(-98.0),
        5,
        col_glass,
    );
    r.path_cubic_to(
        tx(87.3),
        ty(-90.5),
        tx(-19.5),
        ty(-85.7),
        tx(-95.5),
        ty(-84.3),
        7,
        col_glass,
    );
    r.stroke_path(1.60, true, false);

    // 5. Subtle B-pillar glass divider
    r.push_segment(
        tx(56.5),
        ty(-138.5),
        tx(45.2),
        ty(-89.2),
        1.35,
        col_b_pillar,
        true,
    );

    // 6. Kodo swept headlamp & rear taillamp accents
    r.begin_path(tx(-288.5), ty(-41.6), col_lamps);
    r.path_quad_to(tx(-252.6), ty(-60.1), tx(-212.5), ty(-63.1), 6, col_lamps);
    r.path_quad_to(tx(-241.3), ty(-46.1), tx(-273.1), ty(-38.5), 6, col_lamps);
    r.stroke_path(1.65, false, true);

    r.begin_path(tx(235.1), ty(-89.2), col_lamps);
    r.path_quad_to(tx(265.9), ty(-91.9), tx(293.0), ty(-87.2), 5, col_lamps);
    r.path_quad_to(tx(295.7), ty(-78.1), tx(290.6), ty(-69.3), 5, col_lamps);
    r.path_quad_to(tx(261.8), ty(-74.0), tx(235.1), ty(-89.2), 5, col_lamps);
    r.stroke_path(1.65, false, true);
}

/// Draw one transparent 18" 10-spoke Mazda3 alloy wheel with motion blur & optional regen aura.
#[allow(clippy::too_many_arguments)]
fn push_mazda3_wheel(
    r: &mut RibbonBatcher,
    wx: f32,
    wy: f32,
    tire_r: f32,
    rim_r: f32,
    wheel_angle: f32,
    motion_blur: f32,
    wheel_glow: f32,
    vis: f32,
    day_boost: f32,
) {
    let regen_hi = wheel_glow > 0.15;
    if wheel_glow > 0.05 {
        r.push_radial_glow(
            wx,
            wy,
            tire_r + 22.0,
            0.045,
            [
                RGB_SKY_CYAN[0],
                RGB_SKY_CYAN[1],
                RGB_SKY_CYAN[2],
                (0.42 * wheel_glow * vis * day_boost).min(1.0),
            ],
        );
    }

    // Outer tire circumference
    let tire_col = if regen_hi {
        [
            125.0 / 255.0,
            211.0 / 255.0,
            252.0 / 255.0,
            (0.88 * vis).min(1.0),
        ]
    } else {
        [
            186.0 / 255.0,
            208.0 / 255.0,
            232.0 / 255.0,
            (0.44 * vis).min(1.0),
        ]
    };
    r.push_arc_stroke(wx, wy, tire_r, 0.0, TAU, 1.75, tire_col, 32, false);

    // 4 sidewall rotational cues
    let sw_r = (tire_r + rim_r) * 0.5;
    for m in 0..4 {
        let ma = -wheel_angle + (m as f32) * (PI * 0.5);
        let sw_col = if regen_hi {
            [
                125.0 / 255.0,
                211.0 / 255.0,
                252.0 / 255.0,
                (0.34 * wheel_glow * (1.0 - 0.5 * motion_blur) * vis).min(1.0),
            ]
        } else {
            [
                186.0 / 255.0,
                208.0 / 255.0,
                232.0 / 255.0,
                (0.18 * (1.0 - 0.5 * motion_blur) * vis).min(1.0),
            ]
        };
        r.push_arc_stroke(wx, wy, sw_r, ma, ma + 0.26, 1.25, sw_col, 6, true);
    }

    // High-speed rim motion-blur ring
    if motion_blur > 0.05 {
        let mb_col = if regen_hi {
            [
                125.0 / 255.0,
                211.0 / 255.0,
                252.0 / 255.0,
                (0.24 * motion_blur * vis).min(1.0),
            ]
        } else {
            [
                216.0 / 255.0,
                230.0 / 255.0,
                246.0 / 255.0,
                (0.16 * motion_blur * vis).min(1.0),
            ]
        };
        r.push_arc_stroke(wx, wy, rim_r * 0.72, 0.0, TAU, 7.2, mb_col, 28, false);
    }

    // Outer & inner alloy rim rings
    let rim_col = if regen_hi {
        rgba(RGB_ICE_LIGHT, (0.94 * vis).min(1.0))
    } else {
        [
            224.0 / 255.0,
            236.0 / 255.0,
            248.0 / 255.0,
            (0.68 * vis).min(1.0),
        ]
    };
    r.push_arc_stroke(wx, wy, rim_r, 0.0, TAU, 1.9, rim_col, 30, false);
    let inner_col = if regen_hi {
        [
            125.0 / 255.0,
            211.0 / 255.0,
            252.0 / 255.0,
            (0.55 * vis).min(1.0),
        ]
    } else {
        [
            148.0 / 255.0,
            163.0 / 255.0,
            184.0 / 255.0,
            (0.26 * vis).min(1.0),
        ]
    };
    r.push_arc_stroke(wx, wy, rim_r * 0.56, 0.0, TAU, 1.15, inner_col, 24, false);

    // 10 crisp rotating alloy spokes
    let spoke_col = if regen_hi {
        [
            224.0 / 255.0,
            242.0 / 255.0,
            254.0 / 255.0,
            (0.92 * vis).min(1.0),
        ]
    } else {
        [
            226.0 / 255.0,
            238.0 / 255.0,
            250.0 / 255.0,
            (0.66 * (1.0 - 0.35 * motion_blur) * vis).min(1.0),
        ]
    };
    for k in 0..10 {
        let a = -wheel_angle + (k as f32) * (TAU / 10.0);
        let (sa, ca) = a.sin_cos();
        r.push_segment(
            wx + ca * 6.5,
            wy + sa * 6.5,
            wx + ca * (rim_r - 1.0),
            wy + sa * (rim_r - 1.0),
            1.45,
            spoke_col,
            true,
        );
    }

    // Center hub + lug center
    r.push_arc_stroke(wx, wy, 6.2, 0.0, TAU, 1.4, rim_col, 16, false);
    r.push_disc(
        wx,
        wy,
        2.1,
        if regen_hi {
            rgba(RGB_WHITE, vis)
        } else {
            [226.0 / 255.0, 238.0 / 255.0, 250.0 / 255.0, 0.84 * vis]
        },
    );
}

/// Draw one Mazda 3-Icon i-stop readiness emblem (`0 = Engine`, `1 = Battery`, `2 = Climate`).
fn push_istop_icon(
    r: &mut RibbonBatcher,
    cx: f32,
    cy: f32,
    kind: usize,
    ready: Option<bool>,
    vis: f32,
    day_boost: f32,
) {
    let (ring_col, icon_col) = match ready {
        Some(true) => (
            rgba(RGB_EMERALD, (0.86 * vis * day_boost).min(1.0)),
            rgba(RGB_MINT_SOFT, (0.96 * vis).min(1.0)),
        ),
        Some(false) => (
            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.34 * vis],
            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.56 * vis],
        ),
        None => (
            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.22 * vis],
            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.38 * vis],
        ),
    };
    if ready == Some(true) {
        r.push_radial_glow(
            cx,
            cy,
            34.0,
            0.09,
            [
                RGB_EMERALD[0],
                RGB_EMERALD[1],
                RGB_EMERALD[2],
                (0.28 * vis * day_boost).min(1.0),
            ],
        );
    }
    r.push_disc(cx, cy, 24.0, [0.03, 0.05, 0.08, 0.88 * vis]);
    r.push_arc_stroke(
        cx,
        cy,
        24.0,
        0.0,
        TAU,
        if ready == Some(true) { 2.1 } else { 1.5 },
        ring_col,
        28,
        false,
    );

    match kind {
        0 => {
            // Engine silhouette (valve cover + block + intake/exhaust)
            r.push_rounded_rect_stroke(cx - 10.0, cy - 5.0, cx + 9.0, cy + 7.0, 2.5, 1.8, icon_col);
            r.push_segment(cx - 5.0, cy - 8.5, cx + 4.0, cy - 8.5, 1.8, icon_col, true);
            r.push_segment(cx - 0.5, cy - 8.5, cx - 0.5, cy - 5.0, 1.8, icon_col, true);
            r.push_segment(
                cx - 13.0,
                cy - 2.0,
                cx - 10.0,
                cy - 2.0,
                1.8,
                icon_col,
                true,
            );
            r.push_segment(
                cx - 13.0,
                cy - 5.0,
                cx - 13.0,
                cy + 4.0,
                1.8,
                icon_col,
                true,
            );
            r.push_segment(cx + 9.0, cy - 2.0, cx + 12.5, cy - 2.0, 1.8, icon_col, true);
            r.push_segment(
                cx + 12.5,
                cy - 4.0,
                cx + 12.5,
                cy + 4.5,
                1.8,
                icon_col,
                true,
            );
        }
        1 => {
            // 12V Battery silhouette with terminals + plus/minus signs
            r.push_rounded_rect_stroke(
                cx - 11.5,
                cy - 6.0,
                cx + 11.5,
                cy + 8.5,
                2.5,
                1.8,
                icon_col,
            );
            r.push_segment(cx - 7.5, cy - 9.0, cx - 4.0, cy - 9.0, 2.2, icon_col, true);
            r.push_segment(cx + 4.0, cy - 9.0, cx + 7.5, cy - 9.0, 2.2, icon_col, true);
            // '+' on right, '-' on left
            r.push_segment(cx - 8.0, cy + 1.2, cx - 3.5, cy + 1.2, 1.7, icon_col, true);
            r.push_segment(cx + 3.5, cy + 1.2, cx + 8.0, cy + 1.2, 1.7, icon_col, true);
            r.push_segment(
                cx + 5.75,
                cy - 1.0,
                cx + 5.75,
                cy + 3.4,
                1.7,
                icon_col,
                true,
            );
        }
        _ => {
            // A/C Climate snowflake (3 intersecting axes + tiny crystalline ticks)
            for k in 0..3 {
                let ang = (k as f32) * (PI / 3.0);
                let (s, c) = ang.sin_cos();
                r.push_segment(
                    cx - c * 11.0,
                    cy - s * 11.0,
                    cx + c * 11.0,
                    cy + s * 11.0,
                    1.75,
                    icon_col,
                    true,
                );
            }
            r.push_disc(cx, cy, 2.6, icon_col);
        }
    }
}

impl KodoRenderer {
    pub(super) fn draw_vehicle_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        veh_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_vehicle.to_mvp_800x480();
        let text_a = ui_vis * smoothstep(0.50, 0.90, f.vehicle_w);
        if veh_vis <= 0.01 && text_a <= 0.01 {
            return;
        }
        self.ribbons.clear();
        self.text.clear();

        // 1. Shared 3-Tab Kodo Obsidian Rail (`i-ELOOP` · `Economy` · `Maintenance` at y = 78, beam y = 98)
        let in_tabs = f.vehicle_zone == VehicleZone::Tabs;
        let dim_tab = day_mix(0.56, 0.72, f.day_w);
        for tab in VehicleTab::ALL {
            let idx = tab.index();
            let tx = VEHICLE_TAB_XS[idx];
            let is_active = f.vehicle_tab == tab;
            let sz = if is_active { FONT_BODY } else { 19.0 };
            let weight = if is_active {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            };
            let col = if is_active {
                rgba(RGB_WHITE, (if in_tabs { 1.0 } else { 0.88 }) * text_a)
            } else {
                rgba(RGB_SLATE_LIGHT, dim_tab * text_a)
            };
            self.text.push_text(
                tab.title(),
                tx,
                VEHICLE_TAB_Y,
                weight,
                sz,
                TextAlign::Center,
                col,
            );
        }
        // Luminous sky-cyan focus beam gliding cleanly under the active tab
        let beam_a = (if in_tabs { 0.92 } else { 0.42 }) * veh_vis * day_boost;
        self.ribbons.push_tapered_h_beam(
            f.vehicle_tab_x,
            VEHICLE_TAB_BEAM_Y,
            60.0,
            1.45,
            5.8,
            0.55,
            [
                RGB_SKY_CYAN[0],
                RGB_SKY_CYAN[1],
                RGB_SKY_CYAN[2],
                (0.34 * beam_a).min(1.0),
            ],
            24,
        );
        self.ribbons.push_tapered_h_beam(
            f.vehicle_tab_x,
            VEHICLE_TAB_BEAM_Y,
            56.0,
            1.35,
            3.2,
            1.25,
            [
                RGB_SKY_CYAN[0],
                RGB_SKY_CYAN[1],
                RGB_SKY_CYAN[2],
                beam_a.min(1.0),
            ],
            24,
        );

        // 2. Active Tab Body
        match f.vehicle_tab {
            VehicleTab::IEloop => self.draw_vehicle_ieloop_tab(f, veh_vis, text_a, day_boost),
            VehicleTab::Economy => {
                self.draw_vehicle_economy_tab(engine, f, veh_vis, text_a, day_boost)
            }
            VehicleTab::Maintenance => {
                self.draw_vehicle_maintenance_tab(engine, f, veh_vis, text_a, day_boost)
            }
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }

    fn draw_vehicle_ieloop_tab(
        &mut self,
        f: &KodoFrameState,
        veh_vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;
        let regen_i = f.vehicle_regen_glow.clamp(0.0, 1.0);
        let supply_i = f.vehicle_supply_glow.clamp(0.0, 1.0);
        let cap_frac_opt = tel.cap_charge_frac();
        let cap_frac = if cap_frac_opt.is_some() {
            f.vehicle_cap_s.clamp(0.0, 1.0)
        } else {
            0.0
        };

        let front_x = CAR_CX + CAR_FX * CAR_SCALE;
        let rear_x = CAR_CX + CAR_RX * CAR_SCALE;
        let tire_r = CAR_R_TIRE * CAR_SCALE;
        let rim_r = CAR_R_RIM * CAR_SCALE;
        let wheel_y_front = road_arc_y(front_x) - tire_r;
        let wheel_y_rear = road_arc_y(rear_x) - tire_r;
        let wheel_y_mid = (wheel_y_front + wheel_y_rear) * 0.5;

        let speed_kph = f32::from(tel.speed_kph_x10) * 0.1;
        let speed_mph = speed_kph * 0.621_371;
        let mood_rgb = if regen_i > 0.25 {
            RGB_SKY_CYAN
        } else if supply_i > 0.25 {
            RGB_EMERALD
        } else {
            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0]
        };

        // Soft atmospheric sky + under-horizon aura
        self.ribbons.push_gaussian_aura(
            406.0,
            ROAD_Y_APEX - 48.0,
            245.0,
            88.0,
            [
                mood_rgb[0],
                mood_rgb[1],
                mood_rgb[2],
                ((0.16 + 0.10 * regen_i) * veh_vis * day_boost).min(1.0),
            ],
        );
        self.ribbons.push_gaussian_aura(
            400.0,
            ROAD_Y_APEX + 8.0,
            190.0,
            34.0,
            [
                mood_rgb[0],
                mood_rgb[1],
                mood_rgb[2],
                ((0.09 + 0.06 * regen_i) * veh_vis * day_boost).min(1.0),
            ],
        );

        // 2014-2016 BM Mazda3 5-Door Hatchback CAD Wireframe
        push_mazda3_wireframe(
            &mut self.ribbons,
            CAR_CX,
            wheel_y_mid,
            CAR_SCALE,
            veh_vis * day_boost,
        );

        // Curved Kodo Horizon road line (yApex=344, bow=14, x=28..772)
        const ROAD_STEPS: usize = 36;
        self.ribbons.begin_path(
            28.0,
            road_arc_y(28.0),
            [mood_rgb[0], mood_rgb[1], mood_rgb[2], 0.0],
        );
        for i in 1..=ROAD_STEPS {
            let u = i as f32 / ROAD_STEPS as f32;
            let x = 28.0 + 744.0 * u;
            let taper = (u * PI).sin().powf(0.85);
            self.ribbons.path_line_to(
                x,
                road_arc_y(x),
                [
                    mood_rgb[0],
                    mood_rgb[1],
                    mood_rgb[2],
                    (0.28 * taper * veh_vis * day_boost).min(1.0),
                ],
            );
        }
        self.ribbons.stroke_path_glow(6.4, 0.36, false);

        self.ribbons.begin_path(
            28.0,
            road_arc_y(28.0),
            [mood_rgb[0], mood_rgb[1], mood_rgb[2], 0.0],
        );
        for i in 1..=ROAD_STEPS {
            let u = i as f32 / ROAD_STEPS as f32;
            let x = 28.0 + 744.0 * u;
            let taper = (u * PI).sin().powf(0.80);
            self.ribbons.path_line_to(
                x,
                road_arc_y(x),
                [
                    mood_rgb[0],
                    mood_rgb[1],
                    mood_rgb[2],
                    (0.86 * taper * veh_vis * day_boost).min(1.0),
                ],
            );
        }
        self.ribbons.stroke_path_glow(3.0, 1.05, false);

        // Moving road velocity ticks
        let tick_spacing = 42.0f32;
        let road_off = tel.road_scroll_px.rem_euclid(tick_spacing);
        let mut rx = 38.0 + road_off;
        while rx <= 752.0 {
            let edge_fade = (((rx - 38.0) / 724.0) * PI).sin();
            self.ribbons.push_segment(
                rx,
                road_arc_y(rx),
                rx + 10.0,
                road_arc_y(rx + 10.0),
                2.0,
                [
                    226.0 / 255.0,
                    240.0 / 255.0,
                    1.0,
                    (0.44 * edge_fade * veh_vis).min(1.0),
                ],
                true,
            );
            rx += tick_spacing;
        }

        // Front & rear tire contact arcs on the road horizon
        for (wx, is_front) in [(front_x, true), (rear_x, false)] {
            let is_regen_contact = is_front && regen_i > 0.2 && speed_mph > 1.5;
            let c_rgb = if is_regen_contact {
                RGB_SKY_CYAN
            } else {
                [226.0 / 255.0, 240.0 / 255.0, 1.0]
            };
            let c_a = if is_regen_contact {
                0.90 * regen_i
            } else {
                0.48
            } * veh_vis
                * day_boost;
            self.ribbons.push_tapered_h_beam(
                wx,
                road_arc_y(wx),
                20.0,
                1.5,
                6.0,
                0.42,
                [c_rgb[0], c_rgb[1], c_rgb[2], (0.34 * c_a).min(1.0)],
                14,
            );
            self.ribbons.push_tapered_h_beam(
                wx,
                road_arc_y(wx),
                18.0,
                1.4,
                2.6,
                1.15,
                [c_rgb[0], c_rgb[1], c_rgb[2], c_a.min(1.0)],
                14,
            );
        }

        // Spinning 18" 10-spoke wheels
        let motion_blur = ((speed_mph - 24.0) / 38.0).clamp(0.0, 1.0);
        let front_glow = regen_i
            * (speed_mph / 6.0)
                .clamp(0.0, 1.0)
                .max(if regen_i > 0.25 { 0.45 } else { 0.0 });
        push_mazda3_wheel(
            &mut self.ribbons,
            front_x,
            wheel_y_front,
            tire_r,
            rim_r,
            tel.wheel_angle_rad,
            motion_blur,
            front_glow,
            veh_vis,
            day_boost,
        );
        push_mazda3_wheel(
            &mut self.ribbons,
            rear_x,
            wheel_y_rear,
            tire_r,
            rim_r,
            tel.wheel_angle_rad,
            motion_blur,
            0.0,
            veh_vis,
            day_boost,
        );

        // Live road speed readout above left road horizon
        let mut buf = StackStr::<32>::new();
        if f.vehicle_imperial {
            let _ = write!(buf, "{} mph", speed_mph.round() as u32);
        } else {
            let _ = write!(buf, "{} km/h", speed_kph.round() as u32);
        }
        self.text.push_tabular_text(
            buf.as_str(),
            44.0,
            road_arc_y(74.0) - 18.0,
            FontWeight::Medium,
            FONT_MICRO,
            TextAlign::Left,
            [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.78 * text_a],
        );

        // i-ELOOP power topology: Wheel -> ALT -> EDLC Capacitor -> DC-DC -> Cabin 12V
        let ny = 242.0f32;
        let alt_x = 291.0f32;
        let alt_r = 24.0f32;
        let cap_x = 408.0f32;
        let dc_x = 516.0f32;
        let cab_x = 610.0f32;
        let cab_y = 233.0f32;

        push_energy_stream(
            &mut self.ribbons,
            front_x + 6.0,
            wheel_y_front - 6.0,
            alt_x - 17.0,
            ny + 17.0,
            RGB_SKY_CYAN,
            regen_i,
            tel.regen_flow_px,
            veh_vis,
            day_boost,
        );
        push_energy_stream(
            &mut self.ribbons,
            alt_x + alt_r,
            ny,
            cap_x - 48.0,
            ny,
            RGB_SKY_CYAN,
            regen_i,
            tel.regen_flow_px,
            veh_vis,
            day_boost,
        );
        push_energy_stream(
            &mut self.ribbons,
            cap_x + 48.0,
            ny,
            dc_x - 23.0,
            ny,
            RGB_EMERALD,
            supply_i,
            tel.supply_flow_px,
            veh_vis,
            day_boost,
        );
        push_energy_stream(
            &mut self.ribbons,
            dc_x + 23.0,
            ny - 3.0,
            cab_x - 22.0,
            cab_y + 4.0,
            RGB_EMERALD,
            supply_i,
            tel.supply_flow_px,
            veh_vis,
            day_boost,
        );

        // 1. Variable Alternator (ALT) node
        let alt_regen = regen_i > 0.2;
        self.ribbons.push_disc(
            alt_x,
            ny,
            alt_r,
            if alt_regen {
                [14.0 / 255.0, 42.0 / 255.0, 68.0 / 255.0, 0.94 * veh_vis]
            } else {
                [12.0 / 255.0, 18.0 / 255.0, 28.0 / 255.0, 0.90 * veh_vis]
            },
        );
        self.ribbons.push_arc_stroke(
            alt_x,
            ny,
            alt_r,
            0.0,
            TAU,
            if alt_regen { 2.2 } else { 1.5 },
            if alt_regen {
                rgba(RGB_ICE_CYAN, veh_vis)
            } else {
                [
                    198.0 / 255.0,
                    216.0 / 255.0,
                    238.0 / 255.0,
                    (0.62 * veh_vis).min(1.0),
                ]
            },
            24,
            false,
        );
        self.text.push_text(
            "ALT",
            alt_x,
            ny,
            FontWeight::Semibold,
            FONT_MICRO,
            TextAlign::Center,
            if alt_regen {
                [224.0 / 255.0, 242.0 / 255.0, 254.0 / 255.0, text_a]
            } else {
                [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.80 * text_a]
            },
        );
        self.text.push_text(
            if alt_regen { "25V" } else { "Free" },
            alt_x,
            ny + 37.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Center,
            [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.74 * text_a],
        );

        // 2. EDLC Supercapacitor circular core (R = 46)
        let cap_r = 46.0f32;
        let cap_rgb = if regen_i > 0.25 {
            RGB_SKY_CYAN
        } else {
            RGB_EMERALD
        };
        let cap_col = if regen_i > 0.25 {
            RGB_ICE_CYAN
        } else {
            RGB_MINT_CONNECTED
        };
        self.ribbons.push_disc(
            cap_x,
            ny,
            cap_r,
            [5.0 / 255.0, 9.0 / 255.0, 15.0 / 255.0, 0.94 * veh_vis],
        );
        self.ribbons.push_radial_glow(
            cap_x,
            ny,
            cap_r,
            0.055,
            [
                cap_rgb[0],
                cap_rgb[1],
                cap_rgb[2],
                ((0.12 + 0.16 * cap_frac) * (1.0 + 0.45 * regen_i) * veh_vis * day_boost).min(1.0),
            ],
        );
        self.ribbons.push_arc_stroke(
            cap_x,
            ny,
            cap_r - 4.0,
            0.0,
            TAU,
            3.0,
            [1.0, 1.0, 1.0, 0.13 * veh_vis],
            36,
            false,
        );
        if cap_frac > 0.015 {
            let start_a = -PI * 0.5;
            let end_a = start_a + cap_frac.min(0.998) * TAU;
            self.ribbons.push_arc_glow(
                cap_x,
                ny,
                cap_r - 4.0,
                start_a,
                end_a,
                10.0,
                0.24,
                [
                    cap_rgb[0],
                    cap_rgb[1],
                    cap_rgb[2],
                    ((0.30 + 0.16 * regen_i) * veh_vis * day_boost).min(1.0),
                ],
                36,
            );
            self.ribbons.push_arc_stroke(
                cap_x,
                ny,
                cap_r - 4.0,
                start_a,
                end_a,
                4.2,
                [
                    cap_rgb[0],
                    cap_rgb[1],
                    cap_rgb[2],
                    (0.76 * veh_vis).min(1.0),
                ],
                36,
                true,
            );
            self.ribbons.push_arc_stroke(
                cap_x,
                ny,
                cap_r - 4.0,
                start_a,
                end_a,
                2.2,
                rgba(cap_col, veh_vis),
                36,
                true,
            );
            let (ts, tc) = end_a.sin_cos();
            let tip_x = cap_x + tc * (cap_r - 4.0);
            let tip_y = ny + ts * (cap_r - 4.0);
            self.ribbons.push_radial_glow(
                tip_x,
                tip_y,
                13.0 + regen_i * 5.0,
                0.20,
                [
                    cap_rgb[0],
                    cap_rgb[1],
                    cap_rgb[2],
                    (0.82 * veh_vis * day_boost).min(1.0),
                ],
            );
            self.ribbons
                .push_disc(tip_x, tip_y, 3.4, rgba(RGB_WHITE, veh_vis));
        }

        buf.clear();
        if let Some(pct) = tel.cap_soc_pct() {
            let _ = write!(buf, "{pct}%");
        } else if let Some(bars) = tel.cap_charge_bars() {
            let pct = ((u16::from(bars) * 100 + 3) / 6).min(100);
            let _ = write!(buf, "{pct}%");
        } else {
            let _ = write!(buf, "--");
        }
        self.text.push_tabular_text(
            buf.as_str(),
            cap_x,
            ny - 8.0,
            FontWeight::Semibold,
            26.0,
            TextAlign::Center,
            rgba(RGB_WHITE, text_a),
        );
        buf.clear();
        if let Some(bars) = tel.cap_charge_bars() {
            let _ = write!(buf, "{bars}/6");
        } else if tel.cap_soc_pct().is_some() {
            let _ = write!(buf, "EDLC");
        } else {
            let _ = write!(buf, "Idle");
        }
        self.text.push_tabular_text(
            buf.as_str(),
            cap_x,
            ny + 16.0,
            FontWeight::Medium,
            FONT_MICRO,
            TextAlign::Center,
            rgba(
                if regen_i > 0.25 {
                    RGB_ICE_LIGHT
                } else {
                    RGB_MINT_SOFT
                },
                text_a,
            ),
        );
        self.text.push_text(
            "EDLC Capacitor",
            cap_x,
            ny + cap_r + 16.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Center,
            [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.78 * text_a],
        );

        // 3. DC-DC Converter node
        let dc_active = supply_i > 0.15;
        self.ribbons.push_rounded_rect_fill(
            dc_x - 22.0,
            ny - 20.0,
            dc_x + 22.0,
            ny + 20.0,
            10.0,
            if dc_active {
                [10.0 / 255.0, 44.0 / 255.0, 36.0 / 255.0, 0.94 * veh_vis]
            } else {
                [12.0 / 255.0, 18.0 / 255.0, 28.0 / 255.0, 0.90 * veh_vis]
            },
        );
        self.ribbons.push_rounded_rect_stroke(
            dc_x - 22.0,
            ny - 20.0,
            dc_x + 22.0,
            ny + 20.0,
            10.0,
            if dc_active { 2.0 } else { 1.5 },
            if dc_active {
                rgba(RGB_MINT_CONNECTED, veh_vis)
            } else {
                [
                    198.0 / 255.0,
                    216.0 / 255.0,
                    238.0 / 255.0,
                    (0.60 * veh_vis).min(1.0),
                ]
            },
        );
        self.text.push_text(
            "DC",
            dc_x,
            ny,
            FontWeight::Semibold,
            FONT_MICRO,
            TextAlign::Center,
            if dc_active {
                [209.0 / 255.0, 250.0 / 255.0, 229.0 / 255.0, text_a]
            } else {
                [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.78 * text_a]
            },
        );
        self.text.push_text(
            "12V",
            dc_x,
            ny + 35.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Center,
            [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.74 * text_a],
        );

        // 4. Cabin 12V node (with lightning bolt)
        self.ribbons.push_disc(
            cab_x,
            cab_y,
            20.0,
            if dc_active {
                [10.0 / 255.0, 44.0 / 255.0, 36.0 / 255.0, 0.94 * veh_vis]
            } else {
                [12.0 / 255.0, 18.0 / 255.0, 28.0 / 255.0, 0.90 * veh_vis]
            },
        );
        self.ribbons.push_arc_stroke(
            cab_x,
            cab_y,
            20.0,
            0.0,
            TAU,
            if dc_active { 2.0 } else { 1.5 },
            if dc_active {
                rgba(RGB_MINT_CONNECTED, veh_vis)
            } else {
                [
                    198.0 / 255.0,
                    216.0 / 255.0,
                    238.0 / 255.0,
                    (0.60 * veh_vis).min(1.0),
                ]
            },
            24,
            false,
        );
        let bolt_col = if dc_active {
            rgba(RGB_MINT_SOFT, veh_vis)
        } else {
            [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.64 * veh_vis]
        };
        // Two crisp triangles forming the iconic lightning bolt
        self.ribbons.push_convex_poly(
            &[
                (cab_x + 3.0, cab_y - 10.0),
                (cab_x - 6.0, cab_y + 1.0),
                (cab_x + 1.5, cab_y + 1.0),
            ],
            bolt_col,
        );
        self.ribbons.push_convex_poly(
            &[
                (cab_x - 1.5, cab_y - 1.0),
                (cab_x + 6.0, cab_y - 1.0),
                (cab_x - 3.0, cab_y + 10.0),
            ],
            bolt_col,
        );
        self.text.push_text(
            "Cabin",
            cab_x,
            cab_y - 32.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Center,
            [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.74 * text_a],
        );

        // 5. Bottom 4 live tabular telemetry readouts (`x = [118, 306, 494, 682]`, `y = 396 / 428`)
        let has_any_ieloop = (tel.eco.valid_mask
            & (EEM_VALID_IELOOP_TOTALS | EEM_VALID_IELOOP_FLOW | EEM_VALID_IELOOP_BARS))
            != 0;
        let mut s0_val = StackStr::<24>::new();
        let (s0_lbl, s0_col) = if tel.is_regen_active() {
            if let Some(w) = tel.regen_watts()
                && w > 0
            {
                if w >= 1000 {
                    let _ = write!(s0_val, "+{:.1} kW", f32::from(w) * 0.001);
                } else {
                    let _ = write!(s0_val, "+{w} W");
                }
            } else if (tel.eco.valid_mask & EEM_VALID_IELOOP_BARS) != 0
                && (1..=10).contains(&tel.eco.regen_bar_lvl)
            {
                let _ = write!(s0_val, "{}/10", tel.eco.regen_bar_lvl);
            } else {
                let _ = write!(s0_val, "Charging");
            }
            ("Regen Power", RGB_ICE_CYAN)
        } else if tel.is_supply_active() {
            if let Some(w) = tel.elec_load_watts()
                && w > 0
            {
                let _ = write!(s0_val, "-{w} W");
            } else {
                let _ = write!(s0_val, "Active");
            }
            ("From Capacitor", RGB_MINT_SOFT)
        } else if has_any_ieloop {
            let _ = write!(s0_val, "Idle");
            ("Energy Flow", RGB_WHITE)
        } else {
            let _ = write!(s0_val, "--");
            ("Energy Flow", RGB_SLATE_LIGHT)
        };

        let mut s1_val = StackStr::<24>::new();
        let s1_col = if let Some(pct) = tel.cap_soc_pct() {
            let _ = write!(s1_val, "{pct}%");
            RGB_WHITE
        } else if let Some(bars) = tel.cap_charge_bars() {
            let _ = write!(s1_val, "{bars} / 6");
            RGB_WHITE
        } else {
            let _ = write!(s1_val, "--");
            RGB_SLATE_LIGHT
        };

        let mut s2_val = StackStr::<24>::new();
        let s2_col = if let Some(w) = tel.elec_load_watts() {
            let _ = write!(s2_val, "{w} W");
            RGB_WHITE
        } else {
            let _ = write!(s2_val, "--");
            RGB_SLATE_LIGHT
        };

        let mut s3_val = StackStr::<24>::new();
        let s3_col = if tel.regen_wh_accum >= 10.0 {
            let _ = write!(s3_val, "{:.0} Wh", tel.regen_wh_accum);
            RGB_ICE_LIGHT
        } else if tel.regen_wh_accum >= 0.05 {
            let _ = write!(s3_val, "{:.1} Wh", tel.regen_wh_accum);
            RGB_ICE_LIGHT
        } else if has_any_ieloop {
            let _ = write!(s3_val, "0.0 Wh");
            RGB_ICE_LIGHT
        } else {
            let _ = write!(s3_val, "--");
            RGB_SLATE_LIGHT
        };

        let stats = [
            (118.0f32, s0_val.as_str(), s0_lbl, s0_col),
            (306.0, s1_val.as_str(), "Capacitor", s1_col),
            (494.0, s2_val.as_str(), "12V Load", s2_col),
            (682.0, s3_val.as_str(), "Drive Regen", s3_col),
        ];
        for (sx, val, lbl, col) in stats {
            self.text.push_tabular_text(
                val,
                sx,
                396.0,
                FontWeight::Semibold,
                FONT_BODY_LG,
                TextAlign::Center,
                rgba(col, text_a),
            );
            self.text.push_text(
                lbl,
                sx,
                428.0,
                FontWeight::Regular,
                FONT_MICRO,
                TextAlign::Center,
                [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.76 * text_a],
            );
        }
    }

    fn draw_vehicle_economy_tab(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        veh_vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;
        let imperial = f.vehicle_imperial;
        let unit = if imperial { "MPG" } else { "L/100km" };

        // Subtle ambient aura behind hero fuel readouts
        self.ribbons.push_gaussian_aura(
            216.0,
            194.0,
            148.0,
            62.0,
            [
                RGB_SKY_CYAN[0],
                RGB_SKY_CYAN[1],
                RGB_SKY_CYAN[2],
                0.12 * veh_vis * day_boost,
            ],
        );
        self.ribbons.push_gaussian_aura(
            584.0,
            194.0,
            148.0,
            62.0,
            [
                RGB_EMERALD[0],
                RGB_EMERALD[1],
                RGB_EMERALD[2],
                0.11 * veh_vis * day_boost,
            ],
        );

        // Whisper-fine vertical divider between Cluster Average & Current Drive
        self.ribbons.push_tapered_v_beam(
            SCREEN_CENTER_X,
            192.0,
            52.0,
            1.6,
            1.8,
            1.5,
            [0.94, 0.97, 1.0, 0.22 * veh_vis * day_boost],
            18,
        );

        // Left: Cluster Average (`0x0124`)
        self.text.push_text(
            "CLUSTER AVERAGE",
            216.0,
            140.0,
            FontWeight::Medium,
            FONT_MICRO,
            TextAlign::Center,
            rgba(RGB_TEXT_HINT, 0.84 * text_a),
        );
        let mut buf = StackStr::<32>::new();
        let cluster_val = tel.cluster_avg_display(imperial);
        if let Some(v) = cluster_val {
            let _ = write!(buf, "{v:.1}");
        } else {
            let _ = write!(buf, "--");
        }
        self.text.push_tabular_text(
            buf.as_str(),
            216.0,
            192.0,
            FontWeight::Semibold,
            54.0,
            TextAlign::Center,
            rgba(
                if cluster_val.is_some() {
                    RGB_WHITE
                } else {
                    RGB_SLATE_LIGHT
                },
                text_a,
            ),
        );
        self.text.push_text(
            unit,
            216.0,
            238.0,
            FontWeight::Medium,
            FONT_CAPTION,
            TextAlign::Center,
            rgba(RGB_ICE_CYAN, 0.90 * text_a),
        );

        // Right: Current Drive (`0x0107` pulse integration, honest `>= 0.2 km` guard)
        self.text.push_text(
            "CURRENT DRIVE",
            584.0,
            140.0,
            FontWeight::Medium,
            FONT_MICRO,
            TextAlign::Center,
            rgba(RGB_TEXT_HINT, 0.84 * text_a),
        );
        buf.clear();
        let trip_val = tel.trip_avg_display(imperial);
        if let Some(v) = trip_val {
            let _ = write!(buf, "{v:.1}");
        } else {
            let _ = write!(buf, "--");
        }
        self.text.push_tabular_text(
            buf.as_str(),
            584.0,
            192.0,
            FontWeight::Semibold,
            54.0,
            TextAlign::Center,
            rgba(
                if trip_val.is_some() {
                    RGB_MINT_SOFT
                } else {
                    RGB_SLATE_LIGHT
                },
                text_a,
            ),
        );
        buf.clear();
        if let Some(km) = tel.trip_distance_km() {
            if imperial {
                let _ = write!(buf, "{unit}  ·  {:.1} mi", km * 0.621_371);
            } else {
                let _ = write!(buf, "{unit}  ·  {km:.1} km");
            }
        } else {
            let _ = write!(buf, "{unit}");
        }
        self.text.push_tabular_text(
            buf.as_str(),
            584.0,
            238.0,
            FontWeight::Regular,
            FONT_CAPTION,
            TextAlign::Center,
            rgba(RGB_SLATE_LIGHT, 0.88 * text_a),
        );

        // Tapered horizon hairline separating Fuel Economy from i-stop Readiness Bar
        self.ribbons.push_tapered_h_beam(
            SCREEN_CENTER_X,
            268.0,
            280.0,
            1.4,
            1.8,
            1.5,
            [0.94, 0.97, 1.0, 0.18 * veh_vis * day_boost],
            28,
        );

        // Mazda 3-Icon i-stop Readiness Bar (Engine · Battery · Climate)
        let (istop_lbl, istop_tone) = tel.istop_master_status();
        self.text.push_text(
            istop_lbl,
            SCREEN_CENTER_X,
            296.0,
            FontWeight::Medium,
            FONT_CAPTION,
            TextAlign::Center,
            rgba(tone_rgb(istop_tone), text_a),
        );
        let icons = [
            (208.0f32, 0usize, "Engine", tel.istop_engine_ready()),
            (400.0, 1usize, "Battery", tel.istop_battery_ready()),
            (592.0, 2usize, "Climate", tel.istop_ac_ready()),
        ];
        for (ix, kind, lbl, ready) in icons {
            push_istop_icon(
                &mut self.ribbons,
                ix,
                344.0,
                kind,
                ready,
                veh_vis,
                day_boost,
            );
            let lbl_col = if ready == Some(true) {
                rgba(RGB_WHITE, 0.92 * text_a)
            } else {
                rgba(RGB_SLATE_LIGHT, 0.72 * text_a)
            };
            self.text.push_text(
                lbl,
                ix,
                384.0,
                FontWeight::Regular,
                FONT_MICRO,
                TextAlign::Center,
                lbl_col,
            );
        }

        // Bottom confirm-gated `"Reset Average Fuel"` action (`HIT_VEHICLE_ECO_RESET`)
        let is_foc = f.vehicle_zone == VehicleZone::Actions && f.vehicle_action_idx == 0;
        let disabled_badge = engine.maintenance_action_disabled_badge();
        let (_, btn_cy) = HIT_VEHICLE_ECO_RESET.center();
        if is_foc {
            let aura_col = if disabled_badge.is_some() {
                [0.82, 0.88, 0.94, 0.11 * veh_vis * day_boost]
            } else {
                [
                    RGB_SKY_CYAN[0],
                    RGB_SKY_CYAN[1],
                    RGB_SKY_CYAN[2],
                    0.18 * veh_vis * day_boost,
                ]
            };
            self.ribbons
                .push_gaussian_aura(SCREEN_CENTER_X, btn_cy, 124.0, 24.0, aura_col);
            self.ribbons.push_tapered_h_beam(
                SCREEN_CENTER_X,
                btn_cy + 22.0,
                96.0,
                STROKE_HAIRLINE,
                3.6,
                1.25,
                rgba(
                    if disabled_badge.is_some() {
                        RGB_SLATE_LIGHT
                    } else {
                        RGB_ICE_CYAN
                    },
                    0.86 * veh_vis * day_boost,
                ),
                24,
            );
        }
        if let Some(badge) = disabled_badge {
            buf.clear();
            let _ = write!(buf, "Reset Average Fuel  ·  {badge}");
            self.text.push_text(
                buf.as_str(),
                SCREEN_CENTER_X,
                btn_cy,
                FontWeight::Regular,
                FONT_CAPTION,
                TextAlign::Center,
                [
                    0.82,
                    0.88,
                    0.94,
                    (if is_foc { 0.84 } else { 0.64 }) * text_a,
                ],
            );
        } else {
            self.text.push_text(
                "Reset Average Fuel",
                SCREEN_CENTER_X,
                btn_cy,
                if is_foc {
                    FontWeight::Medium
                } else {
                    FontWeight::Regular
                },
                if is_foc { FONT_ACTION } else { FONT_BODY },
                TextAlign::Center,
                rgba(
                    if is_foc { RGB_WHITE } else { RGB_ICE_LIGHT },
                    (if is_foc { 1.0 } else { 0.84 }) * text_a,
                ),
            );
        }
    }

    fn draw_vehicle_maintenance_tab(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        veh_vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;

        // 1. Left Column: Flexible Oil Life Circular Arc Gauge (`cx = 196, cy = 212, R = 70`)
        let gx = 196.0f32;
        let gy = 212.0f32;
        let gr = 70.0f32;
        let oil_pct = tel.oil_life_pct();
        let oil_warn = tel.is_oil_life_warn();
        let oil_rgb = if oil_warn {
            RGB_AMBER_FOCUS
        } else if oil_pct.is_some() {
            RGB_EMERALD
        } else {
            RGB_SLATE_LIGHT
        };
        let oil_hi = if oil_warn {
            RGB_AMBER_FOCUS
        } else {
            RGB_MINT_CONNECTED
        };

        self.ribbons.push_radial_glow(
            gx,
            gy,
            gr + 26.0,
            0.036,
            [
                oil_rgb[0],
                oil_rgb[1],
                oil_rgb[2],
                0.16 * veh_vis * day_boost,
            ],
        );
        self.ribbons.push_disc(
            gx,
            gy,
            gr,
            [5.0 / 255.0, 9.0 / 255.0, 15.0 / 255.0, 0.88 * veh_vis],
        );
        self.ribbons.push_arc_stroke(
            gx,
            gy,
            gr - 5.0,
            0.0,
            TAU,
            5.0,
            [1.0, 1.0, 1.0, 0.12 * veh_vis],
            44,
            false,
        );
        if let Some(pct) = oil_pct {
            let frac = (f32::from(pct) / 100.0).clamp(0.0, 0.998);
            if frac > 0.01 {
                let start_a = -PI * 0.5;
                let end_a = start_a + frac * TAU;
                self.ribbons.push_arc_glow(
                    gx,
                    gy,
                    gr - 5.0,
                    start_a,
                    end_a,
                    12.0,
                    0.22,
                    [
                        oil_rgb[0],
                        oil_rgb[1],
                        oil_rgb[2],
                        (0.34 * veh_vis * day_boost).min(1.0),
                    ],
                    44,
                );
                self.ribbons.push_arc_stroke(
                    gx,
                    gy,
                    gr - 5.0,
                    start_a,
                    end_a,
                    5.2,
                    rgba(oil_hi, veh_vis),
                    44,
                    true,
                );
                let (ts, tc) = end_a.sin_cos();
                let tip_x = gx + tc * (gr - 5.0);
                let tip_y = gy + ts * (gr - 5.0);
                self.ribbons.push_radial_glow(
                    tip_x,
                    tip_y,
                    14.0,
                    0.20,
                    [
                        oil_rgb[0],
                        oil_rgb[1],
                        oil_rgb[2],
                        (0.78 * veh_vis * day_boost).min(1.0),
                    ],
                );
                self.ribbons
                    .push_disc(tip_x, tip_y, 3.6, rgba(RGB_WHITE, veh_vis));
            }
        }

        let mut buf = StackStr::<24>::new();
        let (hero_sz, sub_lbl) = if let Some(pct) = oil_pct {
            let _ = write!(buf, "{pct}%");
            (38.0f32, "Oil Life")
        } else if tel.is_oil_life_fixed_mode() {
            let _ = write!(buf, "Fixed");
            (28.0f32, "Oil Monitor")
        } else {
            let _ = write!(buf, "--");
            (38.0f32, "Oil Life")
        };
        self.text.push_tabular_text(
            buf.as_str(),
            gx,
            gy - 8.0,
            FontWeight::Semibold,
            hero_sz,
            TextAlign::Center,
            rgba(if oil_warn { RGB_AMBER_FOCUS } else { RGB_WHITE }, text_a),
        );
        self.text.push_text(
            sub_lbl,
            gx,
            gy + 24.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Center,
            rgba(RGB_TEXT_HINT, 0.88 * text_a),
        );

        // 2. Left Column Bottom Status Readouts (`Oil Level` & `Service Wrench`)
        let (oil_lvl_str, oil_lvl_tone) = tel.oil_level_status();
        let (wrench_str, wrench_tone) = tel.maint_wrench_status();
        self.text.push_text(
            "Oil Level",
            56.0,
            336.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Left,
            rgba(RGB_TEXT_HINT, 0.86 * text_a),
        );
        self.text.push_text(
            oil_lvl_str,
            322.0,
            336.0,
            FontWeight::Medium,
            FONT_CAPTION,
            TextAlign::Right,
            rgba(tone_rgb(oil_lvl_tone), text_a),
        );
        self.ribbons.push_segment(
            56.0,
            366.0,
            322.0,
            366.0,
            1.0,
            [1.0, 1.0, 1.0, 0.12 * veh_vis],
            false,
        );
        self.text.push_text(
            "Service Wrench",
            56.0,
            396.0,
            FontWeight::Regular,
            FONT_MICRO,
            TextAlign::Left,
            rgba(RGB_TEXT_HINT, 0.86 * text_a),
        );
        self.text.push_text(
            wrench_str,
            322.0,
            396.0,
            FontWeight::Medium,
            FONT_CAPTION,
            TextAlign::Right,
            rgba(tone_rgb(wrench_tone), text_a),
        );

        // 3. Whisper-fine vertical spatial divider between Status & Reset Actions
        self.ribbons.push_tapered_v_beam(
            340.0,
            274.0,
            116.0,
            1.6,
            1.8,
            1.5,
            [0.94, 0.97, 1.0, 0.22 * veh_vis * day_boost],
            22,
        );

        // 4. Right Column: 4 Confirm-Gated Parked-Only Reset Actions (`VEHICLE_MAINT_ROW_TOP..`)
        let actions = [
            "Reset Oil Life",
            "Reset Oil Change",
            "Reset Scheduled",
            "Reset Tire Rotation",
        ];
        let disabled_badge = engine.maintenance_action_disabled_badge();
        let row_badge = disabled_badge.map(|b| match b {
            "Ignition Required" => "IG-ON",
            "Park Required" => "Park",
            other => other,
        });
        let in_actions = f.vehicle_zone == VehicleZone::Actions;

        for (idx, label) in actions.iter().enumerate() {
            let y = vehicle_maint_row_y(idx);
            let is_foc = in_actions && f.vehicle_action_idx == idx;
            let row_a = if disabled_badge.is_some() {
                if is_foc { 0.86 } else { 0.68 }
            } else if is_foc {
                1.0
            } else if in_actions {
                day_mix(0.76, 0.88, f.day_w)
            } else {
                day_mix(0.84, 0.92, f.day_w)
            } * text_a;

            if is_foc {
                let cx = (VEHICLE_MAINT_ROW_X0 + VEHICLE_MAINT_ROW_X1) * 0.5;
                self.ribbons.push_gaussian_aura(
                    cx,
                    y,
                    182.0,
                    26.0,
                    [0.902, 0.949, 1.0, 0.14 * veh_vis * day_boost],
                );
                self.ribbons.push_tapered_h_beam(
                    cx,
                    y + 24.0,
                    162.0,
                    STROKE_STANDARD,
                    3.6,
                    1.25,
                    [0.941, 0.969, 1.0, (0.78 * veh_vis * day_boost).min(1.0)],
                    24,
                );
            }

            if idx + 1 < actions.len() {
                self.ribbons.push_segment(
                    VEHICLE_MAINT_ROW_X0 + 8.0,
                    y + 35.0,
                    VEHICLE_MAINT_ROW_X1 - 8.0,
                    y + 35.0,
                    1.0,
                    [1.0, 1.0, 1.0, 0.10 * veh_vis],
                    false,
                );
            }

            self.text.push_truncated(
                label,
                276.0,
                VEHICLE_MAINT_ROW_X0 + 12.0,
                y,
                if is_foc {
                    FontWeight::Medium
                } else {
                    FontWeight::Regular
                },
                if is_foc { FONT_ROW_TITLE } else { FONT_BODY },
                TextAlign::Left,
                rgba(if is_foc { RGB_WHITE } else { RGB_TEXT_ROW }, row_a),
            );

            if let Some(short_badge) = row_badge {
                self.text.push_text(
                    short_badge,
                    VEHICLE_MAINT_ROW_X1 - 12.0,
                    y,
                    FontWeight::Medium,
                    FONT_MICRO,
                    TextAlign::Right,
                    [0.78, 0.86, 0.95, (0.92 * row_a).min(1.0)],
                );
            } else {
                self.text.push_text(
                    "Reset  ›",
                    VEHICLE_MAINT_ROW_X1 - 12.0,
                    y,
                    if is_foc {
                        FontWeight::Medium
                    } else {
                        FontWeight::Regular
                    },
                    FONT_CAPTION,
                    TextAlign::Right,
                    rgba(if is_foc { RGB_MINT_GLOW } else { RGB_TEXT_HINT }, row_a),
                );
            }
        }

        // Single calm interlock hint cleanly centered beneath the 4 rows when inhibited.
        if let Some(badge) = disabled_badge {
            let hint = match badge {
                "Ignition Required" => "Switch Ignition to ON to reset",
                "Park Required" => "Shift to Park to reset",
                other => other,
            };
            self.text.push_text(
                hint,
                (VEHICLE_MAINT_ROW_X0 + VEHICLE_MAINT_ROW_X1) * 0.5,
                432.0,
                FontWeight::Regular,
                FONT_MICRO,
                TextAlign::Center,
                [0.78, 0.86, 0.95, 0.78 * text_a],
            );
        }
    }
}
