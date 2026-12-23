//! PASS 7c: Native Kodo Obsidian Vehicle App v3.0 (`Screen::Vehicle`, Z=2, Wave 30).
//!
//! 1:1 zero-allocation GLES2 implementation of the Alexander-approved `v3.0` design:
//! - **Tab 1 (`i-ELOOP`):** Intact `1.13×` 2014–2016 BM Mazda3 5-door hatchback wireframe +
//!   curved Kodo horizon road + spinning 18" 10-spoke wheels + 3-node interior power topology
//!   (`ALT` / 6-segment `EDLC Cap` with `35 px %` or frosted 6-arm `❄` / `Cabin ⚡`) + taut
//!   low-profile Direct-Connect Bypass Relay arc (`0x0153`) + whisper-subtle current pulses + 3
//!   spacious `40 px` bottom telemetry columns (strictly zero `~` prefix, zero coarse rounding).
//! - **Tab 2 (`Economy`):** Monumental `62 px` Drive Average + Range / Trip A + equipment-gated
//!   `i-stop` dots + live Instantaneous efficiency ribbon with sculpted electric-cyan vector
//!   lemniscate (`∞`) on DFCO coast + toggleable `Last 15 Min Telemetry` Skyline (with cyan
//!   i-ELOOP harvest crests on evaluated quadratic spline) <-> `Recent Drives` 6 luminous pillars.
//! - **Tab 3 (`Maintenance` — Concept C):** Top-down BM Mazda3 CAD Bézier sculpture (engine bay
//!   inline-4 core + ripple, 4 wheels + animated dashed rotation arcs, nose-to-tail scan sweep,
//!   emerald reset wave) + vertical light seam + 3 silk-bar service rows with 10-tick Leica
//!   graduations + inline right-half Concept C drill-down editor (Toggle, Flexible/Fixed Mode,
//!   Distance/Time sliders, parked+IG-ON gated Reset).
//!
//! Strictly ZERO heap allocations, ZERO edits to `shaders.rs`, ZERO VBO reallocations (`<= 8,192`
//! ribbon verts per pass on Vivante GC2000!).

use core::fmt::Write;
use std::f32::consts::{PI, TAU};

use mzd_protocol::{
    BODY_VALID_DOORS, BODY_VALID_LIGHTS_WIPERS, KEYLESS_VALID_STATUS, SAFETY_VALID_TPMS,
};

use super::KodoRenderer;
use crate::layout::{
    VEHICLE_MAINT_DIVIDER_X, VEHICLE_MAINT_SLIDER_X0, VEHICLE_MAINT_SLIDER_X1,
    vehicle_maint_edit_row_y, vehicle_maint_row_y,
};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::{RibbonBatcher, StackStr, smoothstep};
use crate::state::{
    DOOR_AJAR_MOVING_KPH_X10, Direct12vSub, EconomyChartView, IeloopElectricalState, KM_PER_MILE,
    KodoEngine, KodoFrameState, KodoMaintenanceSchedules, MaintenanceEditRowKind,
    MaintenanceHealth, MaintenanceServiceEval, MaintenanceServiceId, OilLevelTone,
    SKYLINE_BUCKET_COUNT, VehicleTab, VehicleWarningSeverity, VehicleZone,
};
use crate::tokens::{
    RGB_AMBER_FOCUS, RGB_CRIMSON_DANGER, RGB_MINT_CONNECTED, RGB_SLATE_LIGHT, RGB_WHITE, rgba,
};

/// Exact 2014–2016 BM Mazda3 5-Door Hatchback CAD wireframe coordinates (`v3.0` intact `1.13×`).
const CAR_FX: f32 = -175.1;
const CAR_RX: f32 = 191.5;
const CAR_R_TIRE: f32 = 43.63;
const CAR_R_RIM: f32 = 33.26;
const CAR_R_ARCH: f32 = 50.10;
const CAR_CX: f32 = 400.0;
const CAR_SCALE: f32 = 1.13;

const ROAD_Y_APEX: f32 = 342.0;
const ROAD_BOW: f32 = 10.0;

const RGB_SKY_CYAN: [f32; 3] = [56.0 / 255.0, 189.0 / 255.0, 248.0 / 255.0];
const RGB_SKY_BRIGHT: [f32; 3] = [125.0 / 255.0, 211.0 / 255.0, 252.0 / 255.0];
const RGB_ICE_LIGHT: [f32; 3] = [186.0 / 255.0, 230.0 / 255.0, 253.0 / 255.0];
const RGB_ICE_FROST: [f32; 3] = [147.0 / 255.0, 197.0 / 255.0, 253.0 / 255.0];
const RGB_EMERALD: [f32; 3] = [52.0 / 255.0, 211.0 / 255.0, 153.0 / 255.0];
const RGB_EMERALD_BRIGHT: [f32; 3] = [110.0 / 255.0, 231.0 / 255.0, 183.0 / 255.0];
const RGB_MINT_SOFT: [f32; 3] = [167.0 / 255.0, 243.0 / 255.0, 208.0 / 255.0];
const RGB_AMBER_WARM: [f32; 3] = [253.0 / 255.0, 230.0 / 255.0, 138.0 / 255.0];
const RGB_AMBER_MID: [f32; 3] = [245.0 / 255.0, 158.0 / 255.0, 11.0 / 255.0];
const RGB_AMBER_RIB: [f32; 3] = [251.0 / 255.0, 191.0 / 255.0, 36.0 / 255.0];
const RGB_CRIMSON_SOFT: [f32; 3] = [248.0 / 255.0, 113.0 / 255.0, 113.0 / 255.0];
const RGB_CRIMSON_TEXT: [f32; 3] = [252.0 / 255.0, 165.0 / 255.0, 165.0 / 255.0];
const RGB_SILVER_COOL: [f32; 3] = [226.0 / 255.0, 232.0 / 255.0, 240.0 / 255.0];
const RGB_SILVER_BRIGHT: [f32; 3] = [241.0 / 255.0, 245.0 / 255.0, 249.0 / 255.0];
const RGB_SLATE_DIM: [f32; 3] = [100.0 / 255.0, 116.0 / 255.0, 139.0 / 255.0];
const RGB_SLATE_TEXT: [f32; 3] = [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0];

#[inline]
fn road_arc_y(x: f32) -> f32 {
    let u = (x - 400.0) / 372.0;
    ROAD_Y_APEX + ROAD_BOW * u * u
}

#[inline]
fn eval_quad(x0: f32, y0: f32, cx: f32, cy: f32, x1: f32, y1: f32, t: f32) -> (f32, f32) {
    let mt = 1.0 - t;
    (
        mt * mt * x0 + 2.0 * mt * t * cx + t * t * x1,
        mt * mt * y0 + 2.0 * mt * t * cy + t * t * y1,
    )
}

#[inline]
fn eval_cubic(p0: f32, c1: f32, c2: f32, p3: f32, t: f32) -> f32 {
    let mt = 1.0 - t;
    let mt2 = mt * mt;
    let t2 = t * t;
    mt2 * mt * p0 + 3.0 * mt2 * t * c1 + 3.0 * mt * t2 * c2 + t2 * t * p3
}

/// Format an integer with US thousands commas into `buf` (zero heap allocations).
fn write_commas<const N: usize>(buf: &mut StackStr<N>, val: u32) {
    if val >= 1_000_000 {
        let _ = write!(
            buf,
            "{},{:03},{:03}",
            val / 1_000_000,
            (val / 1_000) % 1_000,
            val % 1_000
        );
    } else if val >= 1_000 {
        let _ = write!(buf, "{},{:03}", val / 1_000, val % 1_000);
    } else {
        let _ = write!(buf, "{val}");
    }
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

#[derive(Clone, Copy)]
struct MaintPalette {
    main: [f32; 3],
    tip: [f32; 3],
    text: [f32; 3],
}

#[inline]
fn maint_palette(h: MaintenanceHealth) -> MaintPalette {
    match h {
        MaintenanceHealth::Overdue => MaintPalette {
            main: RGB_CRIMSON_SOFT,
            tip: [254.0 / 255.0, 226.0 / 255.0, 226.0 / 255.0],
            text: RGB_CRIMSON_TEXT,
        },
        MaintenanceHealth::DueSoon => MaintPalette {
            main: RGB_AMBER_MID,
            tip: [254.0 / 255.0, 240.0 / 255.0, 138.0 / 255.0],
            text: RGB_AMBER_WARM,
        },
        MaintenanceHealth::Off => MaintPalette {
            main: RGB_SLATE_DIM,
            tip: RGB_SLATE_TEXT,
            text: RGB_SLATE_LIGHT,
        },
        MaintenanceHealth::Ok => MaintPalette {
            main: RGB_SKY_BRIGHT,
            tip: [240.0 / 255.0, 249.0 / 255.0, 1.0],
            text: RGB_ICE_LIGHT,
        },
    }
}

/// Draw crisp 6-arm crystalline Kodo vector snowflake (`❄`) inside the capacitor ring on cold soak.
fn push_kodo_snowflake(
    r: &mut RibbonBatcher,
    cx: f32,
    cy: f32,
    rad: f32,
    vis: f32,
    day_boost: f32,
) {
    r.push_radial_glow(
        cx,
        cy,
        rad + 14.0,
        0.065,
        [
            RGB_ICE_FROST[0],
            RGB_ICE_FROST[1],
            RGB_ICE_FROST[2],
            (0.32 * vis * day_boost).min(1.0),
        ],
    );
    let col = rgba(RGB_ICE_LIGHT, (0.94 * vis).min(1.0));
    let b_len = rad * 0.34;
    for k in 0..6 {
        let a = -PI * 0.5 + (k as f32) * (PI / 3.0);
        let (sa, ca) = a.sin_cos();
        // Main crystalline arm
        r.push_segment(
            cx + ca * 4.0,
            cy + sa * 4.0,
            cx + ca * rad,
            cy + sa * rad,
            2.6,
            col,
            true,
        );
        // V-shaped crystal chevron at 58% along each spoke
        let bx = cx + ca * (rad * 0.58);
        let by = cy + sa * (rad * 0.58);
        for side in [-1.0f32, 1.0] {
            let ba = a + side * 0.72;
            let (bs, bc) = ba.sin_cos();
            r.push_segment(bx, by, bx + bc * b_len, by + bs * b_len, 2.1, col, true);
        }
    }
    r.push_arc_stroke(cx, cy, 4.2, 0.0, TAU, 2.0, col, 14, false);
    r.push_disc(cx, cy, 1.8, rgba(RGB_WHITE, vis));
}

/// Draw one `v3.0` whisper-subtle straight energy conduit (`spacing=48 px`, `halo r=7.5@0.38a`, `core r=1.8@0.52a`).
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
    rest_alpha: f32,
    vis: f32,
    day_boost: f32,
) {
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
            (rest_alpha * vis).min(1.0),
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

    r.begin_path(x0, y0, [rgb[0], rgb[1], rgb[2], (0.20 * act).min(1.0)]);
    r.path_line_to(x1, y1, [rgb[0], rgb[1], rgb[2], (0.20 * act).min(1.0)]);
    r.stroke_path_glow(8.5, 0.25, false);

    r.push_segment(
        x0,
        y0,
        x1,
        y1,
        2.6,
        [rgb[0], rgb[1], rgb[2], (0.82 * act).min(1.0)],
        true,
    );

    // Whisper-subtle, slower, wider-spaced Kodo current drift (`spacing = 48 px`)
    let spacing = 48.0f32;
    let off = flow_px.rem_euclid(spacing);
    let mut d = off;
    while d < len {
        let raw = d / len;
        let px = x0 + dx * raw;
        let py = y0 + dy * raw;
        let edge_fade = (raw * PI).sin().max(0.0).powf(1.2);
        let tail_len = d.min(16.0);
        if tail_len > 2.0 {
            let tx = px - ux * tail_len;
            let ty = py - uy * tail_len;
            r.push_segment_grad(
                tx,
                ty,
                px,
                py,
                2.6,
                [rgb[0], rgb[1], rgb[2], 0.0],
                [1.0, 1.0, 1.0, (0.36 * act * edge_fade).min(1.0)],
            );
        }
        r.push_radial_glow(
            px,
            py,
            7.5,
            0.28,
            [rgb[0], rgb[1], rgb[2], (0.38 * act * edge_fade).min(1.0)],
        );
        r.push_disc(
            px,
            py,
            1.8,
            [1.0, 1.0, 1.0, (0.52 * act * edge_fade).min(1.0)],
        );
        d += spacing;
    }
}

/// Draw the `v3.0` overhead Direct-Connect Bypass Relay quadratic Bézier arc (`ALT -> Cabin 12V`).
#[allow(clippy::too_many_arguments)]
fn push_bypass_arc_stream(
    r: &mut RibbonBatcher,
    x0: f32,
    y0: f32,
    cx: f32,
    cy: f32,
    x1: f32,
    y1: f32,
    rgb: [f32; 3],
    intensity: f32,
    flow_px: f32,
    vis: f32,
    day_boost: f32,
) {
    if intensity <= 0.04 {
        return;
    }
    let act = intensity.clamp(0.0, 1.0) * vis * day_boost;
    let glow_col = [rgb[0], rgb[1], rgb[2], (0.18 * act).min(1.0)];
    r.begin_path(x0, y0, glow_col);
    r.path_quad_to(cx, cy, x1, y1, 22, glow_col);
    r.stroke_path_glow(9.5, 0.24, false);

    let core_col = [rgb[0], rgb[1], rgb[2], (0.82 * act).min(1.0)];
    r.begin_path(x0, y0, core_col);
    r.path_quad_to(cx, cy, x1, y1, 22, core_col);
    r.stroke_path(2.8, false, true);

    // 3 calm, widely-spaced (~85 px) pulses gliding gently along the overhead bypass arc
    let phase = (flow_px * 0.0039).rem_euclid(1.0);
    for i in 0..3 {
        let t = ((i as f32) / 3.0 + phase).rem_euclid(1.0);
        let (px, py) = eval_quad(x0, y0, cx, cy, x1, y1, t);
        let edge_fade = (t * PI).sin().max(0.0).powf(1.2);
        let t0 = (t - 0.065).max(0.0);
        let (tx, ty) = eval_quad(x0, y0, cx, cy, x1, y1, t0);
        r.push_segment_grad(
            tx,
            ty,
            px,
            py,
            2.6,
            [rgb[0], rgb[1], rgb[2], 0.0],
            [1.0, 1.0, 1.0, (0.36 * act * edge_fade).min(1.0)],
        );
        r.push_radial_glow(
            px,
            py,
            7.5,
            0.28,
            [rgb[0], rgb[1], rgb[2], (0.38 * act * edge_fade).min(1.0)],
        );
        r.push_disc(
            px,
            py,
            1.8,
            [1.0, 1.0, 1.0, (0.52 * act * edge_fade).min(1.0)],
        );
    }
}

/// Draw the intact 2014–2016 BM Mazda3 5-Door Hatchback CAD wireframe (`0.96×`, `v3.0` alpha calibration).
fn push_mazda3_wireframe(r: &mut RibbonBatcher, cx: f32, cy: f32, scale: f32, body_alpha: f32) {
    let tx = |x: f32| cx + x * scale;
    let ty = |y: f32| cy + y * scale;
    let col_body = [
        220.0 / 255.0,
        234.0 / 255.0,
        250.0 / 255.0,
        body_alpha.min(1.0),
    ];
    let col_glass = [
        204.0 / 255.0,
        222.0 / 255.0,
        244.0 / 255.0,
        (body_alpha * 0.60).min(1.0),
    ];
    let col_b_pillar = [
        196.0 / 255.0,
        214.0 / 255.0,
        236.0 / 255.0,
        (body_alpha * 0.34).min(1.0),
    ];
    let col_lamps = [
        224.0 / 255.0,
        240.0 / 255.0,
        1.0,
        (body_alpha * 0.78).min(1.0),
    ];

    // 1. Continuous outer silhouette
    r.begin_path(tx(-221.8), ty(17.9), col_body);
    r.path_cubic_to(
        tx(-247.4),
        ty(19.2),
        tx(-274.1),
        ty(19.2),
        tx(-288.5),
        ty(17.6),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(-297.1),
        ty(14.9),
        tx(-297.9),
        ty(2.6),
        tx(-298.4),
        ty(-10.8),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(-299.2),
        ty(-19.0),
        tx(-300.0),
        ty(-26.2),
        tx(-299.8),
        ty(-32.3),
        4,
        col_body,
    );
    r.path_cubic_to(
        tx(-300.4),
        ty(-38.5),
        tx(-300.0),
        ty(-45.7),
        tx(-296.3),
        ty(-48.8),
        4,
        col_body,
    );
    r.path_cubic_to(
        tx(-281.3),
        ty(-60.1),
        tx(-256.7),
        ty(-68.7),
        tx(-229.0),
        ty(-74.0),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(-193.0),
        ty(-81.0),
        tx(-154.0),
        ty(-86.8),
        tx(-117.0),
        ty(-90.5),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(-80.1),
        ty(-110.4),
        tx(-39.0),
        ty(-131.5),
        tx(-1.0),
        ty(-141.8),
        6,
        col_body,
    );
    r.path_cubic_to(
        tx(22.6),
        ty(-147.9),
        tx(47.2),
        ty(-149.4),
        tx(70.8),
        ty(-149.2),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(116.0),
        ty(-148.8),
        tx(165.3),
        ty(-144.7),
        tx(201.2),
        ty(-137.7),
        5,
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
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(288.5),
        ty(-96.0),
        tx(295.7),
        ty(-89.2),
        tx(295.7),
        ty(-80.6),
        4,
        col_body,
    );
    r.path_cubic_to(
        tx(295.5),
        ty(-73.4),
        tx(293.0),
        ty(-67.9),
        tx(290.6),
        ty(-63.1),
        4,
        col_body,
    );
    r.path_cubic_to(
        tx(297.5),
        ty(-51.8),
        tx(300.8),
        ty(-38.5),
        tx(300.0),
        ty(-25.2),
        5,
        col_body,
    );
    r.path_cubic_to(
        tx(299.8),
        ty(-13.9),
        tx(298.8),
        ty(-4.2),
        tx(295.7),
        ty(1.5),
        4,
        col_body,
    );
    r.path_cubic_to(
        tx(283.4),
        ty(9.3),
        tx(261.8),
        ty(12.2),
        tx(239.9),
        ty(12.9),
        5,
        col_body,
    );
    r.stroke_path(2.0, false, true);

    // 2. Rocker sill & front/rear wheel arches
    r.push_segment(
        tx(-128.3),
        ty(18.0),
        tx(144.6),
        ty(17.6),
        2.0,
        col_body,
        true,
    );
    let f_a0 = 17.9_f32.atan2(-221.8 - CAR_FX);
    let f_a1 = 18.0_f32.atan2(-128.3 - CAR_FX) + TAU;
    r.push_arc_stroke(
        tx(CAR_FX),
        ty(0.0),
        CAR_R_ARCH * scale,
        f_a0,
        f_a1,
        2.0,
        col_body,
        18,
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
        2.0,
        col_body,
        18,
        true,
    );

    // 3. Daylight opening glass + B-pillar
    r.begin_path(tx(-95.5), ty(-84.3), col_glass);
    r.path_cubic_to(
        tx(-55.4),
        ty(-112.4),
        tx(-6.2),
        ty(-136.0),
        tx(48.3),
        ty(-138.5),
        6,
        col_glass,
    );
    r.path_cubic_to(
        tx(107.8),
        ty(-140.6),
        tx(159.1),
        ty(-130.3),
        tx(183.8),
        ty(-115.9),
        6,
        col_glass,
    );
    r.path_cubic_to(
        tx(178.6),
        ty(-108.3),
        tx(167.4),
        ty(-101.5),
        tx(152.0),
        ty(-98.0),
        4,
        col_glass,
    );
    r.path_cubic_to(
        tx(87.3),
        ty(-90.5),
        tx(-19.5),
        ty(-85.7),
        tx(-95.5),
        ty(-84.3),
        6,
        col_glass,
    );
    r.stroke_path(1.4, true, false);
    r.push_segment(
        tx(56.5),
        ty(-138.5),
        tx(45.2),
        ty(-89.2),
        1.3,
        col_b_pillar,
        true,
    );

    // 4. Swept headlamp & rear taillamp
    r.begin_path(tx(-288.5), ty(-41.6), col_lamps);
    r.path_quad_to(tx(-252.6), ty(-60.1), tx(-212.5), ty(-63.1), 5, col_lamps);
    r.path_quad_to(tx(-241.3), ty(-46.1), tx(-273.1), ty(-38.5), 5, col_lamps);
    r.stroke_path(1.55, false, true);

    r.begin_path(tx(235.1), ty(-89.2), col_lamps);
    r.path_quad_to(tx(265.9), ty(-91.9), tx(293.0), ty(-87.2), 4, col_lamps);
    r.path_quad_to(tx(295.7), ty(-78.1), tx(290.6), ty(-69.3), 4, col_lamps);
    r.path_quad_to(tx(261.8), ty(-74.0), tx(235.1), ty(-89.2), 4, col_lamps);
    r.stroke_path(1.55, false, true);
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
    let tire_col = if regen_hi {
        [
            125.0 / 255.0,
            211.0 / 255.0,
            252.0 / 255.0,
            (0.90 * vis).min(1.0),
        ]
    } else {
        [
            186.0 / 255.0,
            208.0 / 255.0,
            232.0 / 255.0,
            (0.44 * vis).min(1.0),
        ]
    };
    r.push_arc_stroke(wx, wy, tire_r, 0.0, TAU, 1.75, tire_col, 24, false);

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
                (0.15 * motion_blur * vis).min(1.0),
            ]
        };
        r.push_arc_stroke(wx, wy, rim_r * 0.72, 0.0, TAU, 7.0, mb_col, 20, false);
    }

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
    r.push_arc_stroke(wx, wy, rim_r, 0.0, TAU, 1.85, rim_col, 22, false);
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
    r.push_arc_stroke(wx, wy, rim_r * 0.56, 0.0, TAU, 1.1, inner_col, 18, false);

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
            (0.64 * (1.0 - 0.35 * motion_blur) * vis).min(1.0),
        ]
    };
    for k in 0..10 {
        let a = -wheel_angle + (k as f32) * (TAU / 10.0);
        let (sa, ca) = a.sin_cos();
        r.push_segment(
            wx + ca * 6.2,
            wy + sa * 6.2,
            wx + ca * (rim_r - 1.0),
            wy + sa * (rim_r - 1.0),
            1.45,
            spoke_col,
            true,
        );
    }
    r.push_arc_stroke(wx, wy, 6.0, 0.0, TAU, 1.4, rim_col, 12, false);
    r.push_disc(
        wx,
        wy,
        2.0,
        if regen_hi {
            rgba(RGB_WHITE, vis)
        } else {
            [226.0 / 255.0, 238.0 / 255.0, 250.0 / 255.0, 0.82 * vis]
        },
    );
}

/// Draw sculpted electric-cyan vector lemniscate (`∞`) for DFCO coast (`v3.0` exact cubic Béziers).
fn push_dfco_infinity(r: &mut RibbonBatcher, icx: f32, icy: f32, vis: f32, day_boost: f32) {
    let glow_col = [
        RGB_SKY_CYAN[0],
        RGB_SKY_CYAN[1],
        RGB_SKY_CYAN[2],
        (0.28 * vis * day_boost).min(1.0),
    ];
    let core_col = rgba(RGB_SKY_BRIGHT, (0.98 * vis).min(1.0));
    for (is_glow, col) in [(true, glow_col), (false, core_col)] {
        r.begin_path(icx, icy, col);
        r.path_cubic_to(
            icx + 6.0,
            icy - 10.5,
            icx + 18.0,
            icy - 10.5,
            icx + 18.0,
            icy,
            8,
            col,
        );
        r.path_cubic_to(
            icx + 18.0,
            icy + 10.5,
            icx + 6.0,
            icy + 10.5,
            icx,
            icy,
            8,
            col,
        );
        r.path_cubic_to(
            icx - 6.0,
            icy - 10.5,
            icx - 18.0,
            icy - 10.5,
            icx - 18.0,
            icy,
            8,
            col,
        );
        r.path_cubic_to(
            icx - 18.0,
            icy + 10.5,
            icx - 6.0,
            icy + 10.5,
            icx,
            icy,
            8,
            col,
        );
        if is_glow {
            r.stroke_path_glow(7.5, 0.28, false);
        } else {
            r.stroke_path(2.6, false, true);
        }
    }
}

/// Draw a dashed quadratic Bézier curve (used for Tire Rotation arrows on top-down Mazda3 chassis).
#[allow(clippy::too_many_arguments)]
fn push_dashed_quad(
    r: &mut RibbonBatcher,
    x0: f32,
    y0: f32,
    cx: f32,
    cy: f32,
    x1: f32,
    y1: f32,
    dash_px: f32,
    gap_px: f32,
    phase_px: f32,
    width: f32,
    col: [f32; 4],
) {
    const SAMPLES: usize = 36;
    let period = (dash_px + gap_px).max(1.0);
    let mut accum = phase_px.rem_euclid(period);
    let mut prev = (x0, y0);
    for i in 1..=SAMPLES {
        let t = (i as f32) / (SAMPLES as f32);
        let cur = eval_quad(x0, y0, cx, cy, x1, y1, t);
        let (sdx, sdy) = (cur.0 - prev.0, cur.1 - prev.1);
        let seg_len = (sdx * sdx + sdy * sdy).sqrt().max(0.01);
        let pos = accum.rem_euclid(period);
        if pos < dash_px {
            r.push_segment(prev.0, prev.1, cur.0, cur.1, width, col, true);
        }
        accum += seg_len;
        prev = cur;
    }
}

/// Draw the Concept C silk life bar with 10-tick Leica graduations, glow, orb & overdue pulse.
#[allow(clippy::too_many_arguments)]
fn push_maint_life_bar(
    r: &mut RibbonBatcher,
    x0: f32,
    x1: f32,
    y: f32,
    eval: &MaintenanceServiceEval,
    focused: bool,
    time_s: f32,
    reset_wave: f32,
    vis: f32,
    day_boost: f32,
) {
    let pal = maint_palette(eval.health);
    let pulse = if eval.health == MaintenanceHealth::Overdue {
        0.5 + 0.5 * (time_s * 4.6).sin()
    } else {
        0.0
    };
    // 10 Leica graduations below track
    for i in 0..=10 {
        let tx = x0 + (i as f32 / 10.0) * (x1 - x0);
        let major = i == 0 || i == 5 || i == 10;
        r.push_segment(
            tx,
            y + 5.0,
            tx,
            y + if major { 10.0 } else { 8.0 },
            if major { 1.4 } else { 1.1 },
            [1.0, 1.0, 1.0, (if major { 0.30 } else { 0.19 }) * vis],
            false,
        );
    }
    // Base silk rail
    r.push_segment(
        x0,
        y,
        x1,
        y,
        if focused { 3.0 } else { 2.2 },
        [1.0, 1.0, 1.0, 0.14 * vis],
        true,
    );
    if !eval.enabled {
        return;
    }
    if eval.health == MaintenanceHealth::Overdue {
        let g_col = rgba(pal.main, ((0.14 + 0.14 * pulse) * vis * day_boost).min(1.0));
        r.begin_path(x0, y, g_col);
        r.path_line_to(x1, y, g_col);
        r.stroke_path_glow(7.5, 0.28, false);
        r.push_segment(
            x0,
            y,
            x1,
            y,
            if focused { 3.2 } else { 2.4 },
            rgba(pal.main, ((0.78 + 0.22 * pulse) * vis).min(1.0)),
            true,
        );
    } else if eval.life_frac > 0.005 {
        let fx = x0 + eval.life_frac.max(0.02) * (x1 - x0);
        let glow_a = (if focused { 0.22 } else { 0.12 }) * vis * day_boost;
        let g_col = rgba(pal.main, glow_a.min(1.0));
        r.begin_path(x0, y, g_col);
        r.path_line_to(fx, y, g_col);
        r.stroke_path_glow(8.5 + reset_wave * 5.0, 0.26, false);

        let core_a = (if focused { 1.0 } else { 0.80 }) * vis;
        r.push_segment_grad(
            x0,
            y,
            fx,
            y,
            if focused { 3.4 } else { 2.5 },
            rgba(pal.main, (0.42 * core_a).min(1.0)),
            rgba(pal.main, core_a.min(1.0)),
        );
        r.push_disc(
            x0,
            y,
            if focused { 1.7 } else { 1.25 },
            rgba(pal.main, (0.42 * core_a).min(1.0)),
        );
        r.push_radial_glow(
            fx,
            y,
            12.0 + reset_wave * 8.0,
            0.22,
            rgba(pal.main, (0.60 * vis * day_boost).min(1.0)),
        );
        r.push_disc(fx, y, if focused { 4.2 } else { 3.2 }, rgba(RGB_WHITE, vis));
    }
}

/// Shared top-down BM Mazda3 Hatchback CAD Bézier base (dark obsidian fill, outer outline,
/// side mirrors, windshield/roof/hatch glass, Kodo hood creases, and 4 wheels) reused identically
/// by both `Maintenance` and `Status` at `(cx = 180.0, cy = 274.0, sc = 0.88)`.
#[allow(clippy::too_many_arguments)]
fn push_top_down_mazda_chassis_base(
    r: &mut RibbonBatcher,
    cx: f32,
    cy: f32,
    sc: f32,
    body_stroke: [f32; 4],
    body_stroke_w: f32,
    crease_col: [f32; 4],
    crease_w: f32,
    wheel_fill: [f32; 4],
    wheel_stroke: [f32; 4],
    wheel_stroke_w: f32,
    vis: f32,
) {
    let tx = |x: f32| cx + x * sc;
    let ty = |y: f32| cy + y * sc;

    // 1. Dark obsidian filled body silhouette (symmetric horizontal quads from the 4 right-side cubics!)
    type CubicSeg = ((f32, f32), (f32, f32), (f32, f32), (f32, f32));
    let body_fill = [6.0 / 255.0, 10.0 / 255.0, 16.0 / 255.0, 0.80 * vis];
    let right_segs: [CubicSeg; 4] = [
        (
            (0.0, -162.0),
            (36.0, -162.0),
            (56.0, -148.0),
            (60.0, -118.0),
        ),
        ((60.0, -118.0), (64.0, -84.0), (62.0, -52.0), (58.0, -16.0)),
        ((58.0, -16.0), (56.0, 26.0), (63.0, 72.0), (61.0, 114.0)),
        ((61.0, 114.0), (58.0, 144.0), (38.0, 158.0), (0.0, 158.0)),
    ];
    let mut prev_pt = (0.0f32, -162.0f32);
    for &(p0, c1, c2, p3) in &right_segs {
        for s in 1..=7 {
            let u = s as f32 / 7.0;
            let cur_x = eval_cubic(p0.0, c1.0, c2.0, p3.0, u);
            let cur_y = eval_cubic(p0.1, c1.1, c2.1, p3.1, u);
            r.push_trapezoid_grad(
                (tx(-prev_pt.0), ty(prev_pt.1)),
                (tx(prev_pt.0), ty(prev_pt.1)),
                (tx(-cur_x), ty(cur_y)),
                (tx(cur_x), ty(cur_y)),
                body_fill,
                body_fill,
            );
            prev_pt = (cur_x, cur_y);
        }
    }

    // 2. Continuous body outline stroke
    r.begin_path(tx(0.0), ty(-162.0), body_stroke);
    r.path_cubic_to(
        tx(36.0),
        ty(-162.0),
        tx(56.0),
        ty(-148.0),
        tx(60.0),
        ty(-118.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(64.0),
        ty(-84.0),
        tx(62.0),
        ty(-52.0),
        tx(58.0),
        ty(-16.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(56.0),
        ty(26.0),
        tx(63.0),
        ty(72.0),
        tx(61.0),
        ty(114.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(58.0),
        ty(144.0),
        tx(38.0),
        ty(158.0),
        tx(0.0),
        ty(158.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(-38.0),
        ty(158.0),
        tx(-58.0),
        ty(144.0),
        tx(-61.0),
        ty(114.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(-63.0),
        ty(72.0),
        tx(-56.0),
        ty(26.0),
        tx(-58.0),
        ty(-16.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(-62.0),
        ty(-52.0),
        tx(-64.0),
        ty(-84.0),
        tx(-60.0),
        ty(-118.0),
        6,
        body_stroke,
    );
    r.path_cubic_to(
        tx(-56.0),
        ty(-148.0),
        tx(-36.0),
        ty(-162.0),
        tx(0.0),
        ty(-162.0),
        6,
        body_stroke,
    );
    r.stroke_path(body_stroke_w, true, false);

    // 3. Side mirrors
    let mirror_col = [200.0 / 255.0, 216.0 / 255.0, 236.0 / 255.0, 0.34 * vis];
    for side in [1.0f32, -1.0] {
        r.begin_path(tx(side * 58.0), ty(-52.0), mirror_col);
        r.path_quad_to(
            tx(side * 74.0),
            ty(-48.0),
            tx(side * 72.0),
            ty(-37.0),
            4,
            mirror_col,
        );
        r.path_line_to(tx(side * 58.0), ty(-40.0), mirror_col);
        r.stroke_path(1.3, false, true);
    }

    // 4. Windshield, roofline & rear hatch glass
    let glass_col = [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.32 * vis];
    r.begin_path(tx(-45.0), ty(-56.0), glass_col);
    r.path_quad_to(tx(0.0), ty(-72.0), tx(45.0), ty(-56.0), 8, glass_col);
    r.path_line_to(tx(39.0), ty(-18.0), glass_col);
    r.path_quad_to(tx(0.0), ty(-24.0), tx(-39.0), ty(-18.0), 8, glass_col);
    r.stroke_path(1.3, true, false);

    r.begin_path(tx(-39.0), ty(-18.0), glass_col);
    r.path_cubic_to(
        tx(-41.0),
        ty(24.0),
        tx(-40.0),
        ty(68.0),
        tx(-35.0),
        ty(98.0),
        6,
        glass_col,
    );
    r.path_quad_to(tx(0.0), ty(108.0), tx(35.0), ty(98.0), 6, glass_col);
    r.path_cubic_to(
        tx(40.0),
        ty(68.0),
        tx(41.0),
        ty(24.0),
        tx(39.0),
        ty(-18.0),
        6,
        glass_col,
    );
    r.stroke_path(1.3, false, false);

    r.begin_path(tx(-36.0), ty(120.0), glass_col);
    r.path_quad_to(tx(0.0), ty(130.0), tx(36.0), ty(120.0), 6, glass_col);
    r.stroke_path(1.3, false, true);

    // 5. Kodo hood creases
    for side in [1.0f32, -1.0] {
        r.begin_path(tx(side * 34.0), ty(-148.0), crease_col);
        r.path_quad_to(
            tx(side * 38.0),
            ty(-104.0),
            tx(side * 42.0),
            ty(-62.0),
            6,
            crease_col,
        );
        r.stroke_path(crease_w, false, true);
    }

    // 6. All 4 wheels
    for &(wx, wy) in &[(-64.0, -92.0), (64.0, -92.0), (-64.0, 92.0), (64.0, 92.0)] {
        r.push_rounded_rect_fill(
            tx(wx - 6.5),
            ty(wy - 20.0),
            tx(wx + 6.5),
            ty(wy + 20.0),
            4.5 * sc,
            wheel_fill,
        );
        r.push_rounded_rect_stroke(
            tx(wx - 6.5),
            ty(wy - 20.0),
            tx(wx + 6.5),
            ty(wy + 20.0),
            4.5 * sc,
            wheel_stroke_w,
            wheel_stroke,
        );
    }
}

/// Draw the Concept C top-down BM Mazda3 Hatchback CAD Bézier sculpture on the left half (`x=180, y=274, sc=0.88`).
#[allow(clippy::too_many_arguments)]
fn push_top_down_mazda_chassis(
    r: &mut RibbonBatcher,
    cx: f32,
    cy: f32,
    sc: f32,
    eval: &MaintenanceServiceEval,
    time_s: f32,
    reset_wave: f32,
    vis: f32,
    day_boost: f32,
) {
    let tx = |x: f32| cx + x * sc;
    let ty = |y: f32| cy + y * sc;
    let pal = maint_palette(eval.health);
    let pulse = if eval.health == MaintenanceHealth::Overdue {
        0.5 + 0.5 * (time_s * 4.5).sin()
    } else {
        0.5 + 0.5 * (time_s * 2.2).sin()
    };
    let oil_focus = eval.id == MaintenanceServiceId::Oil;
    let tire_focus = eval.id == MaintenanceServiceId::Tires;
    let sched_focus = eval.id == MaintenanceServiceId::Scheduled;

    // 1. Ambient zone glow underneath chassis
    if oil_focus {
        let a = if eval.health == MaintenanceHealth::Overdue {
            0.34
        } else {
            0.25
        } + pulse * 0.12;
        r.push_radial_glow(
            tx(0.0),
            ty(-104.0),
            108.0 * sc,
            0.024,
            rgba(pal.main, (a * vis * day_boost).min(1.0)),
        );
    } else if tire_focus {
        for &(wx, wy) in &[(-64.0, -92.0), (64.0, -92.0), (-64.0, 92.0), (64.0, 92.0)] {
            r.push_radial_glow(
                tx(wx),
                ty(wy),
                52.0 * sc,
                0.045,
                rgba(pal.main, ((0.32 + pulse * 0.08) * vis * day_boost).min(1.0)),
            );
        }
    } else {
        let scan_y = -100.0 + (time_s * 72.0).rem_euclid(210.0);
        r.push_radial_glow(
            tx(0.0),
            ty(scan_y),
            108.0 * sc,
            0.025,
            rgba(pal.main, (0.24 * vis * day_boost).min(1.0)),
        );
    }

    if reset_wave > 0.01 {
        let wy = -150.0 + (1.0 - reset_wave) * 300.0;
        r.push_radial_glow(
            tx(0.0),
            ty(wy),
            118.0 * sc,
            0.022,
            [
                134.0 / 255.0,
                239.0 / 255.0,
                172.0 / 255.0,
                (0.48 * reset_wave * vis * day_boost).min(1.0),
            ],
        );
    }

    // 2. Shared top-down BM Mazda3 silhouette, mirrors, glass, hood creases & 4 wheels
    let body_stroke = if sched_focus {
        rgba(pal.main, ((0.78 + 0.16 * pulse) * vis).min(1.0))
    } else {
        [204.0 / 255.0, 222.0 / 255.0, 242.0 / 255.0, 0.48 * vis]
    };
    let crease_col = if oil_focus {
        rgba(pal.main, ((0.68 + 0.24 * pulse) * vis).min(1.0))
    } else {
        [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.20 * vis]
    };
    let wheel_fill = if tire_focus {
        rgba(pal.main, 0.30 * vis)
    } else {
        [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.12 * vis]
    };
    let wheel_stroke = if tire_focus {
        rgba(pal.main, vis)
    } else {
        [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.34 * vis]
    };
    push_top_down_mazda_chassis_base(
        r,
        cx,
        cy,
        sc,
        body_stroke,
        if sched_focus { 2.2 } else { 1.6 },
        crease_col,
        if oil_focus { 1.7 } else { 1.1 },
        wheel_fill,
        wheel_stroke,
        if tire_focus { 2.2 } else { 1.4 },
        vis,
    );

    // 3. Engine bay inline-4 core + animated pulse ring on Oil Change focus!
    if oil_focus {
        let eng_a = ((0.85 + 0.15 * pulse) * vis).min(1.0);
        r.push_rounded_rect_stroke(
            tx(-22.0),
            ty(-126.0),
            tx(22.0),
            ty(-84.0),
            8.0 * sc,
            2.0,
            rgba(pal.main, eng_a),
        );
        for &rx in &[-12.0f32, -4.0, 4.0, 12.0] {
            r.push_disc(tx(rx), ty(-105.0), 3.2 * sc, rgba(pal.tip, eng_a));
        }
        let rr = 34.0 + (time_s * 20.0).rem_euclid(28.0);
        let ra = (1.0 - (rr - 34.0) / 28.0).max(0.0) * 0.42 * vis;
        if ra > 0.01 {
            r.push_arc_stroke(
                tx(0.0),
                ty(-105.0),
                rr * sc,
                0.0,
                TAU,
                1.4,
                rgba(pal.main, ra),
                24,
                false,
            );
        }
    }

    // 4. Animated dashed curved rotation arcs on Tire Rotation focus!
    if tire_focus && eval.enabled {
        let arc_col = rgba(pal.main, (0.94 * vis).min(1.0));
        let phase = -time_s * 20.0;
        push_dashed_quad(
            r,
            tx(-48.0),
            ty(-68.0),
            tx(-30.0),
            ty(0.0),
            tx(-48.0),
            ty(68.0),
            5.0 * sc,
            5.0 * sc,
            phase,
            1.9,
            arc_col,
        );
        push_dashed_quad(
            r,
            tx(48.0),
            ty(68.0),
            tx(30.0),
            ty(0.0),
            tx(48.0),
            ty(-68.0),
            5.0 * sc,
            5.0 * sc,
            phase,
            1.9,
            arc_col,
        );
        // Arrowheads
        let tip_col = rgba(pal.tip, vis);
        r.push_convex_poly(
            &[
                (tx(-48.0), ty(74.0)),
                (tx(-53.0), ty(64.0)),
                (tx(-42.0), ty(66.0)),
            ],
            tip_col,
        );
        r.push_convex_poly(
            &[
                (tx(48.0), ty(-74.0)),
                (tx(53.0), ty(-64.0)),
                (tx(42.0), ty(-66.0)),
            ],
            tip_col,
        );
    }
}

/// Draw one 36-degree ajar cabin door overlay (spill wedge + swept hinge arc + luminous blade + tip glow).
#[allow(clippy::too_many_arguments)]
fn push_status_ajar_door(
    r: &mut RibbonBatcher,
    cx: f32,
    cy: f32,
    sc: f32,
    hinge_x: f32,
    hinge_y: f32,
    door_len: f32,
    left_side: bool,
    rgb: [f32; 3],
    vis: f32,
    day_boost: f32,
) {
    let tx = |x: f32| cx + x * sc;
    let ty = |y: f32| cy + y * sc;
    let open_rad = 36.0_f32.to_radians();
    let (s_ang, c_ang) = open_rad.sin_cos();
    let side = if left_side { -1.0f32 } else { 1.0f32 };
    let hx = tx(hinge_x);
    let hy = ty(hinge_y);
    let closed_x = tx(hinge_x);
    let closed_y = ty(hinge_y + door_len);
    let tip_x = tx(hinge_x + side * door_len * s_ang);
    let tip_y = ty(hinge_y + door_len * c_ang);

    // 1. Translucent cabin light-spill wedge
    r.push_convex_poly(
        &[(hx, hy), (closed_x, closed_y), (tip_x, tip_y)],
        rgba(rgb, (0.22 * vis * day_boost).min(1.0)),
    );
    // 2. Hinge sweep arc connecting closed latch to open door tip
    let (a0, a1) = if left_side {
        (PI * 0.5, PI * 0.5 + open_rad)
    } else {
        (PI * 0.5 - open_rad, PI * 0.5)
    };
    r.push_arc_stroke(
        hx,
        hy,
        door_len * sc,
        a0,
        a1,
        1.4,
        rgba(rgb, (0.45 * vis).min(1.0)),
        12,
        false,
    );
    // 3. Glowing open-door wing
    let glow_col = rgba(rgb, (0.30 * vis * day_boost).min(1.0));
    r.begin_path(hx, hy, glow_col);
    r.path_line_to(tip_x, tip_y, glow_col);
    r.stroke_path_glow(7.5, 0.28, false);
    r.push_segment(
        hx,
        hy,
        tip_x,
        tip_y,
        3.2,
        rgba(rgb, (0.98 * vis).min(1.0)),
        true,
    );
    // 4. Tip glow + bright specular bead
    r.push_radial_glow(
        tip_x,
        tip_y,
        13.0,
        0.16,
        rgba(rgb, (0.58 * vis * day_boost).min(1.0)),
    );
    r.push_disc(tip_x, tip_y, 2.6, rgba(RGB_WHITE, vis));
}

/// Draw one crisp amber turn-signal chevron pointing outward (`<` on left, `>` on right).
fn push_turn_chevron(
    r: &mut RibbonBatcher,
    cx: f32,
    cy: f32,
    left_side: bool,
    alpha: f32,
    day_boost: f32,
) {
    let dir = if left_side { -1.0f32 } else { 1.0f32 };
    let tip_x = cx + dir * 6.5;
    let back_x = cx - dir * 2.5;
    r.push_radial_glow(
        cx,
        cy,
        16.0,
        0.14,
        rgba(RGB_AMBER_MID, (0.44 * alpha * day_boost).min(1.0)),
    );
    let col = rgba(RGB_AMBER_RIB, (0.98 * alpha).min(1.0));
    r.begin_path(back_x, cy - 6.0, col);
    r.path_line_to(tip_x, cy, col);
    r.path_line_to(back_x, cy + 6.0, col);
    r.stroke_path(2.6, false, true);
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

        // Top-bar tabs now live in `overlays.rs::draw_top_bar` at `y = 34` (beam `y = 54`)
        // giving all 3 tabs +44 px of extra vertical breathing room!
        let active_tab = if !f.vehicle_ieloop_equipped && f.vehicle_tab == VehicleTab::IEloop {
            VehicleTab::Economy
        } else {
            f.vehicle_tab
        };

        match active_tab {
            VehicleTab::IEloop => self.draw_vehicle_ieloop_tab(f, veh_vis, text_a, day_boost),
            VehicleTab::Economy => {
                self.draw_vehicle_economy_tab(engine, f, veh_vis, text_a, day_boost);
            }
            VehicleTab::Status => {
                self.draw_vehicle_status_tab(f, veh_vis, text_a, day_boost);
            }
            VehicleTab::Maintenance => {
                self.draw_vehicle_maintenance_tab(engine, f, veh_vis, text_a, day_boost);
            }
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }

    fn draw_vehicle_ieloop_tab(
        &mut self,
        f: &KodoFrameState,
        vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;
        let elec_state = tel.electrical_state();
        let is_regen = elec_state == IeloopElectricalState::Regenerating;
        let is_supply = elec_state == IeloopElectricalState::CapacitorSupply;
        let is_direct = matches!(elec_state, IeloopElectricalState::Direct12V(_));
        let is_cold = tel.is_cold_soak_snowflake();
        let is_chg12v = elec_state == IeloopElectricalState::Direct12V(Direct12vSub::Charging12V);
        let is_engine_off = elec_state == IeloopElectricalState::EngineOff;

        let cap_frac = f.vehicle_cap_s.clamp(0.0, 1.0);
        let cap_pct_opt = tel
            .stability
            .display_cap_pct()
            .or_else(|| tel.cap_soc_pct());
        let cap_v_opt = tel.stability.display_cap_v().or_else(|| tel.cap_volts());
        let bus_v_opt = tel.stability.display_bus_v().or_else(|| tel.bus_volts());
        let load_w_opt = tel
            .stability
            .display_load_w()
            .or_else(|| tel.elec_load_watts());
        let regen_w_opt = tel
            .stability
            .display_regen_w()
            .or_else(|| tel.regen_watts());

        let regen_i = if is_regen {
            1.0
        } else {
            f.vehicle_regen_glow.clamp(0.0, 1.0)
        };
        let supply_i = if is_supply {
            1.0
        } else if is_regen && cap_frac > 0.05 {
            0.65
        } else {
            f.vehicle_supply_glow.clamp(0.0, 1.0)
        };
        let bypass_i = if is_direct { 1.0 } else { 0.0 };
        let bypass_rgb = if is_chg12v {
            RGB_AMBER_WARM
        } else {
            RGB_SILVER_COOL
        };
        let mood_rgb = if is_regen {
            RGB_SKY_CYAN
        } else if is_supply {
            RGB_EMERALD
        } else if is_direct {
            if is_chg12v {
                RGB_AMBER_RIB
            } else if is_cold {
                RGB_ICE_LIGHT
            } else {
                RGB_SILVER_COOL
            }
        } else {
            RGB_SLATE_DIM
        };

        // Layer 1: Atmospheric sky + under-horizon aura
        let sky_a = if is_regen {
            0.24
        } else if is_supply {
            0.19
        } else if is_direct {
            0.14
        } else {
            0.08
        };
        self.ribbons.push_gaussian_aura(
            406.0,
            ROAD_Y_APEX - 76.0,
            240.0,
            130.0,
            rgba(mood_rgb, (sky_a * vis * day_boost).min(1.0)),
        );
        self.ribbons.push_gaussian_aura(
            400.0,
            ROAD_Y_APEX + 8.0,
            195.0,
            48.0,
            rgba(mood_rgb, (sky_a * 0.48 * vis * day_boost).min(1.0)),
        );

        // Layer 2: Intact 1.13× BM Mazda3 wireframe + curved Kodo horizon road + spinning wheels
        let front_x = CAR_CX + CAR_FX * CAR_SCALE;
        let rear_x = CAR_CX + CAR_RX * CAR_SCALE;
        let tire_r = CAR_R_TIRE * CAR_SCALE;
        let rim_r = CAR_R_RIM * CAR_SCALE;
        let wheel_y_front = road_arc_y(front_x) - tire_r;
        let wheel_y_rear = road_arc_y(rear_x) - tire_r;
        let wheel_y_mid = (wheel_y_front + wheel_y_rear) * 0.5;

        push_mazda3_wireframe(
            &mut self.ribbons,
            CAR_CX,
            wheel_y_mid,
            CAR_SCALE,
            (if is_engine_off { 0.44 } else { 0.64 }) * vis,
        );

        // Curved Kodo Horizon Road Line (`x = 16..784`, `ROAD_Y_APEX = 342`, `ROAD_BOW = 10`)
        let peak_a = if is_engine_off { 0.45 } else { 0.85 };
        const ROAD_SEGS: usize = 24;
        for (is_glow, width) in [(true, 6.0f32), (false, 1.8f32)] {
            for i in 0..=ROAD_SEGS {
                let u = i as f32 / ROAD_SEGS as f32;
                let rx = 16.0 + u * 768.0;
                let ry = road_arc_y(rx);
                let edge_a = (u * PI).sin().max(0.0).powf(0.85);
                let a = if is_glow {
                    edge_a * 0.22 * vis * day_boost
                } else {
                    edge_a * peak_a * vis * day_boost
                };
                let col = rgba(mood_rgb, a.min(1.0));
                if i == 0 {
                    self.ribbons.begin_path(rx, ry, col);
                } else {
                    self.ribbons.path_line_to(rx, ry, col);
                }
            }
            if is_glow {
                self.ribbons.stroke_path_glow(width, 0.30, false);
            } else {
                self.ribbons.stroke_path(width, false, false);
            }
        }

        // Speed-driven road surface ticks
        let speed_mph = (f32::from(tel.speed_kph_x10) * 0.1) / KM_PER_MILE;
        if speed_mph > 0.5 {
            let tick_spacing = 44.0f32;
            let road_off = tel.road_scroll_px.rem_euclid(tick_spacing);
            let mut rx = 24.0 + road_off;
            while rx <= 766.0 {
                let edge_fade = (((rx - 24.0) / 752.0).clamp(0.0, 1.0) * PI).sin();
                self.ribbons.push_segment(
                    rx,
                    road_arc_y(rx),
                    rx + 11.0,
                    road_arc_y(rx + 11.0),
                    2.0,
                    [
                        226.0 / 255.0,
                        240.0 / 255.0,
                        1.0,
                        (0.36 * edge_fade * vis).min(1.0),
                    ],
                    true,
                );
                rx += tick_spacing;
            }
        }

        // Tire contact light pools on the horizon road
        for &(wx, is_front) in &[(front_x, true), (rear_x, false)] {
            let is_regen_contact = is_front && regen_i > 0.2;
            let c_rgb = if is_regen_contact {
                RGB_SKY_CYAN
            } else {
                [226.0 / 255.0, 240.0 / 255.0, 1.0]
            };
            let c_a = if is_regen_contact {
                0.88
            } else if is_engine_off {
                0.24
            } else {
                0.42
            } * vis
                * day_boost;
            self.ribbons.push_tapered_h_beam(
                wx,
                road_arc_y(wx),
                28.0,
                1.4,
                3.2,
                1.1,
                rgba(c_rgb, c_a.min(1.0)),
                10,
            );
        }

        let motion_blur = ((speed_mph - 24.0) / 38.0).clamp(0.0, 1.0);
        push_mazda3_wheel(
            &mut self.ribbons,
            front_x,
            wheel_y_front,
            tire_r,
            rim_r,
            tel.wheel_angle_rad,
            motion_blur,
            regen_i,
            vis,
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
            vis,
            day_boost,
        );

        // Layer 3: Scaled 3-Node Interior Power Topology (`ALT`, `Cap R=66`, `Cabin ⚡`)
        let (alt_x, alt_y, alt_r) = (278.0f32, 236.0f32, 28.0f32);
        let (cap_x, cap_y, cap_r, ring_thick) = (418.0f32, 234.0f32, 66.0f32, 7.0f32);
        let (cab_x, cab_y, cab_r) = (568.0f32, 228.0f32, 26.0f32);

        let rest_a = if is_direct {
            0.13
        } else if is_engine_off {
            0.16
        } else {
            0.24
        };
        let wa_dx = alt_x - front_x;
        let wa_dy = alt_y - wheel_y_front;
        let wa_len = (wa_dx * wa_dx + wa_dy * wa_dy).sqrt().max(1.0);
        let wa_x0 = front_x + (wa_dx / wa_len) * 10.0;
        let wa_y0 = wheel_y_front + (wa_dy / wa_len) * 10.0;
        let wa_x1 = alt_x - (wa_dx / wa_len) * (alt_r - 1.0);
        let wa_y1 = alt_y - (wa_dy / wa_len) * (alt_r - 1.0);
        push_energy_stream(
            &mut self.ribbons,
            wa_x0,
            wa_y0,
            wa_x1,
            wa_y1,
            RGB_SKY_CYAN,
            regen_i,
            tel.regen_flow_px,
            rest_a,
            vis,
            day_boost,
        );
        push_energy_stream(
            &mut self.ribbons,
            alt_x + alt_r,
            alt_y,
            cap_x - cap_r - 1.0,
            cap_y + 2.0,
            RGB_SKY_CYAN,
            regen_i,
            tel.regen_flow_px,
            rest_a,
            vis,
            day_boost,
        );
        push_energy_stream(
            &mut self.ribbons,
            cap_x + cap_r + 1.0,
            cap_y,
            cab_x - cab_r,
            cab_y + 2.0,
            RGB_EMERALD,
            supply_i,
            tel.supply_flow_px,
            rest_a,
            vis,
            day_boost,
        );
        push_bypass_arc_stream(
            &mut self.ribbons,
            alt_x + alt_r * 0.65,
            alt_y - alt_r * 0.76,
            422.0,
            100.0,
            cab_x - cab_r * 0.65,
            cab_y - cab_r * 0.76,
            bypass_rgb,
            bypass_i,
            tel.supply_flow_px,
            vis,
            day_boost,
        );

        // Node 1: ALT
        let alt_fill = if is_regen {
            [14.0 / 255.0, 42.0 / 255.0, 68.0 / 255.0, 0.96 * vis]
        } else if is_direct {
            if is_chg12v {
                [46.0 / 255.0, 34.0 / 255.0, 14.0 / 255.0, 0.96 * vis]
            } else {
                [30.0 / 255.0, 41.0 / 255.0, 59.0 / 255.0, 0.96 * vis]
            }
        } else {
            [10.0 / 255.0, 15.0 / 255.0, 24.0 / 255.0, 0.92 * vis]
        };
        let alt_stroke = if is_regen {
            rgba(RGB_SKY_BRIGHT, vis)
        } else if is_direct {
            rgba(
                if is_chg12v {
                    RGB_AMBER_WARM
                } else {
                    RGB_SILVER_BRIGHT
                },
                vis,
            )
        } else {
            [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.44 * vis]
        };
        if is_regen || is_direct {
            let glow_rgb = if is_regen { RGB_SKY_CYAN } else { bypass_rgb };
            let glow_a = if is_regen { 0.34 } else { 0.26 };
            self.ribbons.push_radial_glow(
                alt_x,
                alt_y,
                alt_r + 18.0,
                0.055,
                rgba(glow_rgb, (glow_a * vis * day_boost).min(1.0)),
            );
        }
        self.ribbons.push_disc(alt_x, alt_y, alt_r, alt_fill);
        self.ribbons.push_arc_stroke(
            alt_x,
            alt_y,
            alt_r,
            0.0,
            TAU,
            if is_regen || is_direct { 2.6 } else { 1.6 },
            alt_stroke,
            20,
            false,
        );
        self.text.push_text(
            "ALT",
            alt_x,
            alt_y + 1.0,
            FontWeight::Semibold,
            23.0,
            TextAlign::Center,
            if is_regen {
                [224.0 / 255.0, 242.0 / 255.0, 254.0 / 255.0, text_a]
            } else if is_direct {
                rgba(RGB_WHITE, text_a)
            } else {
                rgba(RGB_SLATE_TEXT, 0.66 * text_a)
            },
        );

        // Node 2: 6-Segment Supercapacitor Ring (`R = 66`, `35 px %` or `27 px ❄`)
        let cap_rgb = if is_regen {
            RGB_SKY_CYAN
        } else if is_supply {
            RGB_EMERALD
        } else if is_cold {
            RGB_ICE_FROST
        } else {
            RGB_SLATE_LIGHT
        };
        let cap_bright = if is_supply {
            RGB_MINT_SOFT
        } else {
            RGB_ICE_LIGHT
        };
        self.ribbons.push_disc(
            cap_x,
            cap_y,
            cap_r,
            [4.0 / 255.0, 7.0 / 255.0, 12.0 / 255.0, 0.96 * vis],
        );
        if is_cold {
            self.ribbons.push_radial_glow(
                cap_x,
                cap_y,
                cap_r,
                0.032,
                rgba(RGB_ICE_FROST, (0.16 * vis * day_boost).min(1.0)),
            );
        } else if cap_frac > 0.02 && !is_direct && !is_engine_off {
            self.ribbons.push_radial_glow(
                cap_x,
                cap_y,
                cap_r,
                0.030,
                rgba(
                    cap_rgb,
                    ((0.10 + 0.16 * cap_frac) * vis * day_boost).min(1.0),
                ),
            );
        }

        let ring_r = cap_r - (ring_thick + 0.5);
        let seg_count = 6usize;
        let seg_total = TAU / (seg_count as f32);
        let gap_rad = 0.16f32;
        let seg_arc = seg_total - gap_rad;
        let start_base = -PI * 0.5 + gap_rad * 0.5;
        let mut tip_end_angle: Option<f32> = None;

        let track_col = if is_cold {
            rgba(RGB_ICE_FROST, 0.22 * vis)
        } else if is_direct {
            rgba(RGB_SLATE_LIGHT, 0.16 * vis)
        } else {
            [1.0, 1.0, 1.0, 0.13 * vis]
        };
        for seg in 0..seg_count {
            let a0 = start_base + (seg as f32) * seg_total;
            let a1 = a0 + seg_arc;
            self.ribbons.push_arc_stroke(
                cap_x, cap_y, ring_r, a0, a1, ring_thick, track_col, 10, true,
            );
            if !is_cold && !is_engine_off {
                let seg_fill = (cap_frac * (seg_count as f32) - (seg as f32)).clamp(0.0, 1.0);
                if seg_fill > 0.015 {
                    let a_fill = a0 + seg_arc * seg_fill;
                    tip_end_angle = Some(a_fill);
                    self.ribbons.push_arc_glow(
                        cap_x,
                        cap_y,
                        ring_r,
                        a0,
                        a_fill,
                        ring_thick * 1.1,
                        0.26,
                        rgba(cap_rgb, (0.32 * vis * day_boost).min(1.0)),
                        10,
                    );
                    self.ribbons.push_arc_stroke(
                        cap_x,
                        cap_y,
                        ring_r,
                        a0,
                        a_fill,
                        ring_thick,
                        rgba(cap_rgb, (0.90 * vis).min(1.0)),
                        10,
                        true,
                    );
                    self.ribbons.push_arc_stroke(
                        cap_x,
                        cap_y,
                        ring_r,
                        a0,
                        a_fill,
                        ring_thick * 0.38,
                        rgba(cap_bright, (0.95 * vis).min(1.0)),
                        10,
                        true,
                    );
                }
            }
        }
        if let Some(tip_ang) = tip_end_angle
            && cap_frac > 0.02
            && cap_frac < 0.995
            && (is_regen || is_supply)
        {
            let (ts, tc) = tip_ang.sin_cos();
            let tx = cap_x + tc * ring_r;
            let ty = cap_y + ts * ring_r;
            self.ribbons.push_radial_glow(
                tx,
                ty,
                10.5,
                0.24,
                rgba(cap_rgb, (0.55 * vis * day_boost).min(1.0)),
            );
            self.ribbons
                .push_disc(tx, ty, 2.8, rgba(RGB_WHITE, 0.88 * vis));
        }

        if is_cold {
            push_kodo_snowflake(&mut self.ribbons, cap_x, cap_y, 27.0, vis, day_boost);
        } else {
            self.str_buf.clear();
            if let Some(pct) = cap_pct_opt {
                let _ = write!(self.str_buf, "{pct}%");
            } else {
                let _ = write!(self.str_buf, "--%");
            }
            let pct_col = if is_direct || is_engine_off {
                rgba(RGB_SLATE_TEXT, 0.70 * text_a)
            } else {
                rgba(RGB_WHITE, text_a)
            };
            self.text.push_text(
                self.str_buf.as_str(),
                cap_x,
                cap_y + 1.0,
                FontWeight::Semibold,
                35.0,
                TextAlign::Center,
                pct_col,
            );
        }

        // Node 3: Cabin ⚡
        let cab_active = supply_i > 0.15 || bypass_i > 0.15;
        let cab_fill = if supply_i > 0.15 {
            [10.0 / 255.0, 44.0 / 255.0, 36.0 / 255.0, 0.96 * vis]
        } else if bypass_i > 0.15 {
            if is_chg12v {
                [46.0 / 255.0, 34.0 / 255.0, 14.0 / 255.0, 0.96 * vis]
            } else {
                [30.0 / 255.0, 41.0 / 255.0, 59.0 / 255.0, 0.96 * vis]
            }
        } else {
            [10.0 / 255.0, 15.0 / 255.0, 24.0 / 255.0, 0.92 * vis]
        };
        let cab_stroke = if supply_i > 0.15 {
            rgba(RGB_EMERALD_BRIGHT, vis)
        } else if bypass_i > 0.15 {
            rgba(
                if is_chg12v {
                    RGB_AMBER_WARM
                } else {
                    RGB_SILVER_BRIGHT
                },
                vis,
            )
        } else {
            [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.44 * vis]
        };
        if cab_active {
            let glow_rgb = if supply_i > 0.15 {
                RGB_EMERALD
            } else {
                bypass_rgb
            };
            let glow_a = if supply_i > 0.15 { 0.32 } else { 0.26 };
            self.ribbons.push_radial_glow(
                cab_x,
                cab_y,
                cab_r + 18.0,
                0.055,
                rgba(glow_rgb, (glow_a * vis * day_boost).min(1.0)),
            );
        }
        self.ribbons.push_disc(cab_x, cab_y, cab_r, cab_fill);
        self.ribbons.push_arc_stroke(
            cab_x,
            cab_y,
            cab_r,
            0.0,
            TAU,
            if cab_active { 2.6 } else { 1.6 },
            cab_stroke,
            20,
            false,
        );
        // Lightning bolt rendered as two crisp convex triangles (exact v3.0 geometry!)
        let bolt_col = if supply_i > 0.15 {
            rgba(RGB_MINT_SOFT, vis)
        } else if bypass_i > 0.15 {
            if is_chg12v {
                rgba([254.0 / 255.0, 240.0 / 255.0, 138.0 / 255.0], vis)
            } else {
                rgba(RGB_WHITE, vis)
            }
        } else {
            [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.55 * vis]
        };
        let bs = 1.10f32;
        self.ribbons.push_convex_poly(
            &[
                (cab_x + 3.5 * bs, cab_y - 12.0 * bs),
                (cab_x - 7.5 * bs, cab_y + 1.5 * bs),
                (cab_x + 0.5 * bs, cab_y + 1.5 * bs),
                (cab_x - 0.5 * bs, cab_y - 1.5 * bs),
            ],
            bolt_col,
        );
        self.ribbons.push_convex_poly(
            &[
                (cab_x - 3.5 * bs, cab_y + 12.0 * bs),
                (cab_x + 7.5 * bs, cab_y - 1.5 * bs),
                (cab_x - 0.5 * bs, cab_y - 1.5 * bs),
                (cab_x + 0.5 * bs, cab_y + 1.5 * bs),
            ],
            bolt_col,
        );

        // Layer 4: 3 Spacious Bottom Telemetry Columns (`x = 148, 400, 652`, `40 px` at `y=402`, `22 px` at `y=442`)
        let mut col1_val = StackStr::<24>::new();
        let (col1_lbl, col1_col, col1_lbl_col) = match elec_state {
            IeloopElectricalState::Regenerating => {
                match regen_w_opt {
                    Some(w) if w >= 1000 => {
                        let _ = write!(col1_val, "+{:.1} kW", f32::from(w) * 0.001);
                    }
                    Some(w) => {
                        let _ = write!(col1_val, "+{w} W");
                    }
                    None => {
                        let _ = write!(col1_val, "--");
                    }
                }
                (
                    "Regen Power",
                    rgba(RGB_SKY_BRIGHT, text_a),
                    rgba(RGB_ICE_LIGHT, 0.88 * text_a),
                )
            }
            IeloopElectricalState::CapacitorSupply => {
                match cap_v_opt {
                    Some(v) => {
                        let _ = write!(col1_val, "{v:.1} V");
                    }
                    None => {
                        let _ = write!(col1_val, "-- V");
                    }
                }
                (
                    "Cap Voltage",
                    rgba(RGB_EMERALD_BRIGHT, text_a),
                    rgba(RGB_MINT_SOFT, 0.88 * text_a),
                )
            }
            IeloopElectricalState::Direct12V(sub) => {
                match bus_v_opt {
                    Some(v) => {
                        let _ = write!(col1_val, "{v:.1} V");
                    }
                    None => {
                        let _ = write!(col1_val, "-- V");
                    }
                }
                match sub {
                    Direct12vSub::DcDcStandby => (
                        "DC-DC Standby",
                        [224.0 / 255.0, 242.0 / 255.0, 254.0 / 255.0, text_a],
                        rgba(RGB_ICE_LIGHT, 0.86 * text_a),
                    ),
                    Direct12vSub::Charging12V => (
                        "Charging 12V",
                        rgba(RGB_AMBER_WARM, text_a),
                        rgba(RGB_AMBER_WARM, 0.88 * text_a),
                    ),
                    Direct12vSub::Normal => (
                        "Direct 12V",
                        rgba(RGB_SILVER_BRIGHT, text_a),
                        rgba(RGB_SLATE_TEXT, 0.86 * text_a),
                    ),
                }
            }
            IeloopElectricalState::EngineOff => {
                match bus_v_opt {
                    Some(v) => {
                        let _ = write!(col1_val, "{v:.1} V");
                    }
                    None => {
                        let _ = write!(col1_val, "-- V");
                    }
                }
                (
                    "Engine Off",
                    rgba(RGB_SLATE_LIGHT, text_a),
                    rgba(RGB_SLATE_LIGHT, 0.82 * text_a),
                )
            }
        };

        let mut col2_val = StackStr::<24>::new();
        match load_w_opt {
            Some(w) => {
                let _ = write!(col2_val, "{w} W");
            }
            None => {
                let _ = write!(col2_val, "-- W");
            }
        }

        let mut col3_val = StackStr::<24>::new();
        let _ = write!(col3_val, "{:.1} Wh", tel.regen_wh_accum);
        let col3_col = if tel.regen_wh_accum > 0.05 {
            rgba(RGB_ICE_LIGHT, text_a)
        } else {
            rgba(RGB_SLATE_LIGHT, text_a)
        };

        let cols = [
            (
                148.0f32,
                col1_val.as_str(),
                col1_lbl,
                col1_col,
                col1_lbl_col,
            ),
            (
                400.0,
                col2_val.as_str(),
                "Car Load",
                rgba(RGB_WHITE, text_a),
                rgba(RGB_SLATE_TEXT, 0.84 * text_a),
            ),
            (
                652.0,
                col3_val.as_str(),
                "Drive Regen",
                col3_col,
                rgba(RGB_SLATE_TEXT, 0.84 * text_a),
            ),
        ];
        for (cx, val, lbl, v_col, l_col) in cols {
            self.text.push_text(
                val,
                cx,
                402.0,
                FontWeight::Semibold,
                40.0,
                TextAlign::Center,
                v_col,
            );
            self.text.push_text(
                lbl,
                cx,
                442.0,
                FontWeight::Regular,
                22.0,
                TextAlign::Center,
                l_col,
            );
        }
    }

    fn draw_vehicle_economy_tab(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;
        let unit = f.vehicle_fuel_unit;
        let avg_opt = tel
            .cluster_avg_in_unit(unit)
            .or_else(|| tel.trip_avg_in_unit(unit));
        let trip_a_opt = tel.trip_avg_in_unit(unit);
        let is_fuel_cut = tel.skyline.instant_is_dfco;
        let inst_opt = if is_fuel_cut {
            None
        } else {
            tel.skyline
                .instant_l_per_100km
                .and_then(|l100| unit.from_l_per_100km(l100))
        };
        let above_avg = is_fuel_cut
            || match (inst_opt, avg_opt) {
                (Some(inst), Some(avg)) => {
                    if unit.higher_is_better() {
                        inst >= avg
                    } else {
                        inst <= avg
                    }
                }
                _ => true,
            };

        // Subtle atmospheric obsidian aura behind hero MPG & skyline (`180, 175`)
        let aura_rgb = if is_fuel_cut {
            RGB_SKY_CYAN
        } else {
            RGB_EMERALD
        };
        self.ribbons.push_gaussian_aura(
            180.0,
            175.0,
            170.0,
            120.0,
            rgba(aura_rgb, (0.13 * vis * day_boost).min(1.0)),
        );

        // UPPER LEFT: Monumental 62 px Drive Average + unit + Range · Trip A
        self.str_buf.clear();
        if let Some(avg) = avg_opt {
            let _ = write!(self.str_buf, "{avg:.1}");
        } else {
            let _ = write!(self.str_buf, "--.-");
        }
        let big_w = self
            .text
            .measure_width(self.str_buf.as_str(), FontWeight::Semibold, 62.0);
        self.text.push_text(
            self.str_buf.as_str(),
            58.0,
            166.0,
            FontWeight::Semibold,
            62.0,
            TextAlign::Left,
            rgba(RGB_WHITE, text_a),
        );
        self.text.push_text(
            unit.label(),
            58.0 + big_w + 10.0,
            180.0,
            FontWeight::Regular,
            22.0,
            TextAlign::Left,
            rgba(RGB_SLATE_TEXT, 0.84 * text_a),
        );

        // Honest Range · Trip A subtitle
        self.str_buf.clear();
        let range_opt = tel.estimated_range_km();
        let dist_unit = if f.vehicle_imperial { "mi" } else { "km" };
        match (range_opt, trip_a_opt) {
            (Some(r_km), Some(ta)) => {
                let r_disp = if f.vehicle_imperial {
                    (r_km / KM_PER_MILE).round() as u32
                } else {
                    r_km.round() as u32
                };
                let _ = write!(
                    self.str_buf,
                    "Range {r_disp} {dist_unit}  ·  Trip A {ta:.1}"
                );
            }
            (Some(r_km), None) => {
                let r_disp = if f.vehicle_imperial {
                    (r_km / KM_PER_MILE).round() as u32
                } else {
                    r_km.round() as u32
                };
                let _ = write!(self.str_buf, "Range {r_disp} {dist_unit}");
            }
            (None, Some(ta)) => {
                let _ = write!(self.str_buf, "Trip A {ta:.1} {}", unit.label());
            }
            (None, None) => {
                if let Some(km) = tel.trip_distance_km() {
                    let d = if f.vehicle_imperial {
                        km / KM_PER_MILE
                    } else {
                        km
                    };
                    let _ = write!(self.str_buf, "Trip {d:.1} {dist_unit}");
                } else {
                    let _ = write!(self.str_buf, "Range --  ·  Trip A --");
                }
            }
        }
        self.text.push_truncated(
            self.str_buf.as_str(),
            306.0,
            58.0,
            222.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Left,
            rgba(RGB_SLATE_TEXT, 0.78 * text_a),
        );

        // Equipment-honest compact i-stop readiness dots ONLY when `tel.istop_equipped()` is true!
        if tel.istop_equipped() {
            let mut sx = 58.0f32;
            self.text.push_text(
                "i-stop",
                sx,
                246.0,
                FontWeight::Regular,
                18.0,
                TextAlign::Left,
                rgba(RGB_SLATE_TEXT, 0.68 * text_a),
            );
            sx += self.text.measure_width("i-stop", FontWeight::Regular, 18.0) + 14.0;
            let items = [
                ("Eng", tel.istop_engine_ready()),
                ("Bat", tel.istop_battery_ready()),
                ("A/C", tel.istop_ac_ready()),
            ];
            for (lbl, ready) in items {
                let ok = ready == Some(true);
                let dot_col = if ok {
                    rgba(RGB_EMERALD, vis)
                } else {
                    rgba(RGB_SLATE_LIGHT, 0.45 * vis)
                };
                let lbl_col = if ok {
                    rgba(RGB_MINT_SOFT, 0.90 * text_a)
                } else {
                    rgba(RGB_SLATE_LIGHT, 0.66 * text_a)
                };
                self.ribbons.push_disc(sx, 246.0, 3.8, dot_col);
                self.text.push_text(
                    lbl,
                    sx + 8.0,
                    246.0,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Left,
                    lbl_col,
                );
                sx += 8.0 + self.text.measure_width(lbl, FontWeight::Regular, 18.0) + 16.0;
            }
        }

        // UPPER RIGHT: Live Instantaneous Efficiency Ribbon (`x = 378..744`, `y = 186`)
        let (bx0, bx1, by) = (378.0f32, 744.0f32, 186.0f32);
        let max_val = unit.ribbon_max();
        let inst_norm = if is_fuel_cut {
            if unit.higher_is_better() { 1.0 } else { 0.0 }
        } else {
            inst_opt
                .map(|v| (v / max_val).clamp(0.0, 1.0))
                .unwrap_or(0.0)
        };
        let avg_norm = avg_opt.map(|v| (v / max_val).clamp(0.0, 1.0));
        let fx = bx0 + inst_norm * (bx1 - bx0);

        self.text.push_text(
            "Instant",
            bx0,
            146.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Left,
            rgba(RGB_SLATE_TEXT, 0.80 * text_a),
        );
        let unit_lbl = unit.label();
        let uw = self.text.measure_width(unit_lbl, FontWeight::Medium, 22.0);
        self.text.push_text(
            unit_lbl,
            bx1,
            148.0,
            FontWeight::Medium,
            22.0,
            TextAlign::Right,
            if is_fuel_cut {
                rgba(RGB_ICE_LIGHT, 0.88 * text_a)
            } else {
                rgba(RGB_SLATE_TEXT, 0.80 * text_a)
            },
        );

        if is_fuel_cut && unit.higher_is_better() {
            push_dfco_infinity(&mut self.ribbons, bx1 - uw - 28.0, 146.0, vis, day_boost);
        } else if is_fuel_cut {
            // Metric L/100km fuel-cut coast is strictly `0.0 L/100km` (NEVER `∞ L/100km`!).
            self.text.push_text(
                "0.0",
                bx1 - uw - 10.0,
                146.0,
                FontWeight::Semibold,
                28.0,
                TextAlign::Right,
                rgba(RGB_ICE_LIGHT, text_a),
            );
        } else {
            self.str_buf.clear();
            if let Some(v) = inst_opt {
                let _ = write!(self.str_buf, "{v:.1}");
            } else {
                let _ = write!(self.str_buf, "--.-");
            }
            let inst_col = if inst_opt.is_none() {
                rgba(RGB_SLATE_LIGHT, 0.72 * text_a)
            } else if above_avg {
                [134.0 / 255.0, 239.0 / 255.0, 172.0 / 255.0, text_a]
            } else {
                rgba(RGB_AMBER_WARM, text_a)
            };
            self.text.push_text(
                self.str_buf.as_str(),
                bx1 - uw - 10.0,
                146.0,
                FontWeight::Semibold,
                28.0,
                TextAlign::Right,
                inst_col,
            );
        }

        // Calibrated scale ticks (`0 / 30 / 60+` or metric)
        let ticks = unit.ticks();
        for (idx, u) in [0.0f32, 0.5, 1.0].into_iter().enumerate() {
            let tx = bx0 + u * (bx1 - bx0);
            self.ribbons.push_segment(
                tx,
                by + 8.0,
                tx,
                by + 14.0,
                1.2,
                [1.0, 1.0, 1.0, 0.24 * vis],
                false,
            );
            let align = match idx {
                0 => TextAlign::Left,
                1 => TextAlign::Center,
                _ => TextAlign::Right,
            };
            self.text.push_text(
                ticks[idx],
                tx,
                by + 31.0,
                FontWeight::Regular,
                20.0,
                align,
                rgba(RGB_SLATE_LIGHT, 0.74 * text_a),
            );
        }

        // Base track + living efficiency ribbon + Drive Average notch + tip bead
        self.ribbons
            .push_segment(bx0, by, bx1, by, 4.8, [1.0, 1.0, 1.0, 0.16 * vis], true);
        if is_fuel_cut || inst_opt.is_some() {
            let rib_rgb = if is_fuel_cut {
                RGB_SKY_CYAN
            } else if above_avg {
                RGB_EMERALD
            } else {
                RGB_AMBER_RIB
            };
            if fx > bx0 + 1.0 {
                let glow_col = rgba(rib_rgb, (0.28 * vis * day_boost).min(1.0));
                self.ribbons.begin_path(bx0, by, glow_col);
                self.ribbons.path_line_to(fx, by, glow_col);
                self.ribbons.stroke_path_glow(10.0, 0.24, false);
                self.ribbons
                    .push_segment(bx0, by, fx, by, 4.8, rgba(rib_rgb, vis), true);
            } else if is_fuel_cut {
                self.ribbons.push_radial_glow(
                    fx,
                    by,
                    12.0,
                    0.22,
                    rgba(RGB_SKY_CYAN, (0.45 * vis * day_boost).min(1.0)),
                );
            }
            self.ribbons.push_disc(fx, by, 5.2, rgba(RGB_WHITE, vis));
        }
        if let Some(an) = avg_norm {
            let avg_x = bx0 + an * (bx1 - bx0);
            self.ribbons.push_segment(
                avg_x,
                by - 10.0,
                avg_x,
                by + 10.0,
                2.0,
                [1.0, 1.0, 1.0, 0.85 * vis],
                true,
            );
        }

        // LOWER STAGE (`gx0=58..744`, `gyTop=296..gyBot=420`, header `y=270`)
        let (gx0, gx1, gy_top, gy_bot) = (58.0f32, 744.0f32, 296.0f32, 420.0f32);
        let in_actions = f.vehicle_zone == VehicleZone::Actions;
        let toggle_focused = in_actions && f.vehicle_action_idx == 0;
        let reset_focused = in_actions && f.vehicle_action_idx == 1;
        let reset_blocked = engine.maintenance_action_disabled_badge().is_some();

        let (stage_title, toggle_lbl) = match f.vehicle_eco_chart_view {
            EconomyChartView::Skyline15Min => ("Last 15 Min Telemetry", "Recent Drives  ›"),
            EconomyChartView::RecentDrives => ("Recent Drives", "15-Min Skyline  ›"),
        };
        self.text.push_text(
            stage_title,
            gx0,
            270.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Left,
            rgba(RGB_SLATE_TEXT, 0.80 * text_a),
        );

        // Subtle confirm-gated `Reset` affordance (clear of both header labels!)
        let reset_col = if reset_focused {
            if reset_blocked {
                rgba(RGB_SLATE_TEXT, 0.72 * text_a)
            } else {
                rgba(RGB_WHITE, text_a)
            }
        } else if reset_blocked {
            rgba(RGB_SLATE_LIGHT, 0.42 * text_a)
        } else {
            rgba(RGB_SLATE_LIGHT, 0.68 * text_a)
        };
        self.text.push_text(
            "Reset",
            522.0,
            270.0,
            if reset_focused {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            },
            18.0,
            TextAlign::Center,
            reset_col,
        );
        if reset_focused {
            self.ribbons.push_tapered_h_beam(
                522.0,
                286.0,
                34.0,
                1.3,
                3.0,
                1.2,
                rgba(RGB_WHITE, (0.72 * vis * day_boost).min(1.0)),
                14,
            );
        }

        self.text.push_text(
            toggle_lbl,
            gx1,
            270.0,
            if toggle_focused {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            },
            20.0,
            TextAlign::Right,
            rgba(
                if toggle_focused {
                    RGB_WHITE
                } else {
                    RGB_SKY_BRIGHT
                },
                text_a,
            ),
        );
        if toggle_focused {
            self.ribbons.push_tapered_h_beam(
                gx1 - 74.0,
                286.0,
                68.0,
                1.3,
                3.4,
                1.2,
                rgba(RGB_SKY_BRIGHT, (0.85 * vis * day_boost).min(1.0)),
                16,
            );
        }

        match f.vehicle_eco_chart_view {
            EconomyChartView::Skyline15Min => {
                // Dashed Drive Average reference line
                if let Some(avg) = avg_opt {
                    let norm = (avg / max_val).clamp(0.0, 1.0);
                    let avg_y = gy_bot - norm * (gy_bot - gy_top);
                    let mut dx = gx0;
                    while dx < gx1 {
                        let x_end = (dx + 5.0).min(gx1);
                        self.ribbons.push_segment(
                            dx,
                            avg_y,
                            x_end,
                            avg_y,
                            1.2,
                            [1.0, 1.0, 1.0, 0.22 * vis],
                            false,
                        );
                        dx += 11.0;
                    }
                }

                // Collect valid skyline points into a fixed stack buffer (zero alloc!)
                let mut pts = [(0.0f32, 0.0f32, false); SKYLINE_BUCKET_COUNT + 1];
                let mut n_pts = 0usize;
                for &b in tel
                    .skyline
                    .buckets
                    .iter()
                    .take(tel.skyline.len.min(SKYLINE_BUCKET_COUNT))
                {
                    if b.valid
                        && let Some(val) = unit.from_l_per_100km(b.l_per_100km)
                    {
                        pts[n_pts] = (0.0, val.clamp(0.0, max_val), b.had_ieloop_harvest);
                        n_pts += 1;
                    }
                }
                if n_pts < SKYLINE_BUCKET_COUNT
                    && let Some(live_b) = tel.skyline.live_bucket()
                    && let Some(val) = unit.from_l_per_100km(live_b.l_per_100km)
                {
                    pts[n_pts] = (0.0, val.clamp(0.0, max_val), live_b.had_ieloop_harvest);
                    n_pts += 1;
                }

                if n_pts >= 2 {
                    let denom = (n_pts - 1) as f32;
                    for (i, p) in pts.iter_mut().take(n_pts).enumerate() {
                        let x = gx0 + (i as f32 / denom) * (gx1 - gx0);
                        let y = gy_bot - (p.1 / max_val).clamp(0.0, 1.0) * (gy_bot - gy_top);
                        p.0 = x;
                        p.1 = y;
                    }
                    let has_ie = f.vehicle_ieloop_equipped;
                    let fill_rgb = if has_ie { RGB_SKY_CYAN } else { RGB_EMERALD };
                    let fill_top_a = if has_ie { 0.28 } else { 0.26 } * vis;
                    let curve_glow_col = rgba(fill_rgb, (0.28 * vis * day_boost).min(1.0));
                    let curve_core_col = rgba(
                        if has_ie {
                            RGB_SKY_BRIGHT
                        } else {
                            RGB_EMERALD_BRIGHT
                        },
                        vis,
                    );

                    // Build evaluated smooth quadratic-midpoint spline into fixed stack buffer (<= 64 pts)
                    let mut spline = [(0.0f32, 0.0f32); 80];
                    let mut s_len = 0usize;
                    let push_sp = |arr: &mut [(f32, f32); 80], len: &mut usize, pt: (f32, f32)| {
                        if *len < arr.len() {
                            arr[*len] = pt;
                            *len += 1;
                        }
                    };
                    push_sp(&mut spline, &mut s_len, (pts[0].0, pts[0].1));
                    let mut cur_start = (pts[0].0, pts[0].1);
                    for j in 1..n_pts {
                        let prev = (pts[j - 1].0, pts[j - 1].1);
                        let cur = (pts[j].0, pts[j].1);
                        let mid = ((prev.0 + cur.0) * 0.5, (prev.1 + cur.1) * 0.5);
                        for st in 1..=4 {
                            let t = st as f32 / 4.0;
                            let q = eval_quad(
                                cur_start.0,
                                cur_start.1,
                                prev.0,
                                prev.1,
                                mid.0,
                                mid.1,
                                t,
                            );
                            push_sp(&mut spline, &mut s_len, q);
                        }
                        cur_start = mid;
                    }
                    push_sp(
                        &mut spline,
                        &mut s_len,
                        (pts[n_pts - 1].0, pts[n_pts - 1].1),
                    );

                    // Translucent vertical gradient fill beneath evaluated spline
                    for k in 0..s_len.saturating_sub(1) {
                        let (x0, y0) = spline[k];
                        let (x1, y1) = spline[k + 1];
                        let h0 = ((gy_bot - y0) / (gy_bot - gy_top)).clamp(0.0, 1.0);
                        let h1 = ((gy_bot - y1) / (gy_bot - gy_top)).clamp(0.0, 1.0);
                        let top_a = fill_top_a * (0.45 + 0.55 * ((h0 + h1) * 0.5));
                        self.ribbons.push_trapezoid_grad(
                            (x0, y0),
                            (x1, y1),
                            (x0, gy_bot),
                            (x1, gy_bot),
                            rgba(fill_rgb, top_a),
                            [fill_rgb[0], fill_rgb[1], fill_rgb[2], 0.0],
                        );
                    }

                    // Glowing silk crest curve
                    for (is_glow, col) in [(true, curve_glow_col), (false, curve_core_col)] {
                        self.ribbons.begin_path(spline[0].0, spline[0].1, col);
                        for &(sx, sy) in &spline[1..s_len] {
                            self.ribbons.path_line_to(sx, sy, col);
                        }
                        if is_glow {
                            self.ribbons.stroke_path_glow(7.5, 0.28, false);
                        } else {
                            self.ribbons.stroke_path(2.4, false, true);
                        }
                    }

                    // Cyan i-ELOOP harvest crest jewels seated on evaluated spline + white Now beacon!
                    for m in 0..n_pts {
                        let is_last = m == n_pts - 1;
                        let show_harvest = has_ie && pts[m].2;
                        if show_harvest || is_last {
                            let jy = if !is_last && m > 0 {
                                0.125 * pts[m - 1].1 + 0.75 * pts[m].1 + 0.125 * pts[m + 1].1
                            } else {
                                pts[m].1
                            };
                            if is_last {
                                self.ribbons.push_radial_glow(
                                    pts[m].0,
                                    jy,
                                    11.0,
                                    0.22,
                                    rgba(RGB_WHITE, 0.45 * vis),
                                );
                                self.ribbons
                                    .push_disc(pts[m].0, jy, 5.0, rgba(RGB_WHITE, vis));
                            } else {
                                self.ribbons.push_disc(
                                    pts[m].0,
                                    jy,
                                    3.8,
                                    rgba(RGB_SKY_BRIGHT, vis),
                                );
                            }
                        }
                    }
                } else {
                    // Honest empty skyline state before 2 minutes of driving have accumulated
                    self.ribbons.push_segment(
                        gx0,
                        gy_bot,
                        gx1,
                        gy_bot,
                        1.4,
                        [1.0, 1.0, 1.0, 0.16 * vis],
                        true,
                    );
                    self.text.push_text(
                        "Collecting live drive telemetry…",
                        400.0,
                        (gy_top + gy_bot) * 0.5,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Center,
                        rgba(RGB_SLATE_LIGHT, 0.70 * text_a),
                    );
                }

                // Clean time axis labels (`y = 446`)
                self.text.push_text(
                    "-15m",
                    gx0,
                    446.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Left,
                    rgba(RGB_SLATE_LIGHT, 0.74 * text_a),
                );
                if f.vehicle_ieloop_equipped {
                    let leg = "i-ELOOP harvest crests";
                    let leg_w = self.text.measure_width(leg, FontWeight::Regular, 20.0);
                    let dot_x = 400.0 - (leg_w * 0.5) - 10.0;
                    self.ribbons
                        .push_disc(dot_x, 446.0, 3.8, rgba(RGB_SKY_BRIGHT, 0.85 * vis));
                    self.text.push_text(
                        leg,
                        dot_x + 10.0,
                        446.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Left,
                        rgba(RGB_SKY_BRIGHT, 0.78 * text_a),
                    );
                }
                self.text.push_text(
                    "Now",
                    gx1,
                    446.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Right,
                    rgba(RGB_SLATE_LIGHT, 0.74 * text_a),
                );
            }
            EconomyChartView::RecentDrives => {
                // Up to 5 persisted prior drives + live `Now` drive = 6 luminous light pillars!
                let prior = tel.recent_drives.as_slice();
                let prior_show = prior.len().min(5);
                let prior_start = prior.len().saturating_sub(prior_show);
                let mut vals = [0.0f32; 6];
                let mut labels = [""; 6];
                let mut count = 0usize;
                let default_labels = ["-5d", "-4d", "-3d", "-2d", "Prev"];
                for i in 0..prior_show {
                    let e = prior[prior_start + i];
                    if let Some(v) = unit.from_l_per_100km(e.l_per_100km) {
                        vals[count] = v;
                        let lbl_idx = 5 - prior_show + i;
                        labels[count] = default_labels[lbl_idx.min(4)];
                        count += 1;
                    }
                }
                if let Some(now_v) = avg_opt {
                    vals[count] = now_v;
                    labels[count] = "Now";
                    count += 1;
                }

                if count == 0 {
                    self.ribbons.push_segment(
                        gx0,
                        gy_bot,
                        gx1,
                        gy_bot,
                        1.4,
                        [1.0, 1.0, 1.0, 0.16 * vis],
                        true,
                    );
                    self.text.push_text(
                        "Recent drives appear after each completed trip",
                        400.0,
                        (gy_top + gy_bot) * 0.5,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Center,
                        rgba(RGB_SLATE_LIGHT, 0.72 * text_a),
                    );
                } else {
                    let pillar_max = (max_val * 0.92).max(1.0);
                    let step = (gx1 - gx0) / (count as f32);
                    for ti in 0..count {
                        let cx = gx0 + step * (ti as f32 + 0.5);
                        let is_now = labels[ti] == "Now";
                        let v = vals[ti];
                        let ph = ((v.min(pillar_max)) / pillar_max) * (gy_bot - gy_top - 14.0);
                        let y_top = gy_bot - ph.max(8.0);
                        let col = if is_now { RGB_EMERALD } else { RGB_SKY_BRIGHT };
                        self.ribbons.push_segment_grad(
                            cx,
                            gy_bot,
                            cx,
                            y_top,
                            if is_now { 10.0 } else { 7.0 },
                            rgba(col, 0.06 * vis),
                            rgba(col, (if is_now { 0.95 } else { 0.72 }) * vis),
                        );
                        self.ribbons.push_disc(
                            cx,
                            y_top,
                            if is_now { 4.8 } else { 3.4 },
                            rgba(RGB_WHITE, vis),
                        );
                        self.str_buf.clear();
                        let _ = write!(self.str_buf, "{v:.1}");
                        self.text.push_text(
                            self.str_buf.as_str(),
                            cx,
                            y_top - 18.0,
                            if is_now {
                                FontWeight::Semibold
                            } else {
                                FontWeight::Medium
                            },
                            if is_now { 22.0 } else { 20.0 },
                            TextAlign::Center,
                            if is_now {
                                rgba(RGB_MINT_SOFT, text_a)
                            } else {
                                rgba(RGB_SILVER_COOL, text_a)
                            },
                        );
                        self.text.push_text(
                            labels[ti],
                            cx,
                            446.0,
                            FontWeight::Regular,
                            20.0,
                            TextAlign::Center,
                            rgba(RGB_SLATE_LIGHT, 0.78 * text_a),
                        );
                    }
                }
            }
        }
    }

    fn draw_vehicle_status_tab(
        &mut self,
        f: &KodoFrameState,
        vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;
        let status = &tel.status;
        let (warnings, warn_count) = tel.status_warnings();
        let highest_sev = (warn_count > 0).then_some(warnings[0].severity);
        let has_tel = status.has_any_telemetry();
        let tpms_warn = status.tpms_warning_active();
        let moving = tel.speed_kph_x10 >= DOOR_AJAR_MOVING_KPH_X10;
        let pulse_slow = 0.5 + 0.5 * (f.time_s * 2.4).sin();
        let pulse_fast = 0.5 + 0.5 * (f.time_s * 4.8).sin();

        let cx = 180.0f32;
        let cy = 274.0f32;
        let sc = 0.88f32;
        let tx = |x: f32| cx + x * sc;
        let ty = |y: f32| cy + y * sc;

        // ── 1. Left Stage: Top-Down BM Mazda3 Chassis + 5 Live Extended-Telemetry Overlays ──
        let (aura_rgb, aura_a) = match highest_sev {
            Some(VehicleWarningSeverity::Critical) => (RGB_CRIMSON_SOFT, 0.17 + 0.06 * pulse_fast),
            Some(VehicleWarningSeverity::Amber) => (RGB_AMBER_MID, 0.14 + 0.04 * pulse_slow),
            None if has_tel => (RGB_EMERALD, 0.11),
            None => (RGB_SLATE_DIM, 0.07),
        };
        self.ribbons.push_radial_glow(
            cx,
            cy,
            156.0 * sc,
            0.018,
            rgba(aura_rgb, (aura_a * vis * day_boost).min(1.0)),
        );

        // Overlay 4 (under-wheel halo): Indirect ABS TPMS highlights ALL 4 wheels identically!
        if tpms_warn {
            let tpms_a = (0.34 + 0.12 * pulse_fast) * vis * day_boost;
            for &(wx, wy) in &[(-64.0, -92.0), (64.0, -92.0), (-64.0, 92.0), (64.0, 92.0)] {
                self.ribbons.push_radial_glow(
                    tx(wx),
                    ty(wy),
                    48.0 * sc,
                    0.048,
                    rgba(RGB_AMBER_MID, tpms_a.min(1.0)),
                );
            }
        }

        // Overlay 2a (projected forward cones underneath chassis outline): Low & High Beams
        let high_beams = status.high_beams_on();
        let low_beams = status.low_beams_on();
        if high_beams {
            for side in [-1.0f32, 1.0] {
                let bx0 = tx(side * 28.0);
                let bx1 = tx(side * 46.0);
                let fx0 = tx(side * 16.0);
                let fx1 = tx(side * 76.0);
                let y_near = ty(-152.0);
                let y_far = ty(-228.0);
                self.ribbons.push_trapezoid_grad(
                    (fx0.min(fx1), y_far),
                    (fx0.max(fx1), y_far),
                    (bx0.min(bx1), y_near),
                    (bx0.max(bx1), y_near),
                    rgba(RGB_SKY_CYAN, 0.0),
                    rgba(RGB_SKY_BRIGHT, (0.42 * vis * day_boost).min(1.0)),
                );
                // Crisp inner high-beam core beam
                let cx0 = tx(side * 33.0);
                let cx1 = tx(side * 42.0);
                let cfx0 = tx(side * 26.0);
                let cfx1 = tx(side * 56.0);
                self.ribbons.push_trapezoid_grad(
                    (cfx0.min(cfx1), y_far + 6.0),
                    (cfx0.max(cfx1), y_far + 6.0),
                    (cx0.min(cx1), y_near),
                    (cx0.max(cx1), y_near),
                    rgba(RGB_ICE_LIGHT, 0.0),
                    rgba(RGB_WHITE, (0.48 * vis * day_boost).min(1.0)),
                );
            }
        } else if low_beams {
            for side in [-1.0f32, 1.0] {
                let bx0 = tx(side * 29.0);
                let bx1 = tx(side * 46.0);
                let fx0 = tx(side * 20.0);
                let fx1 = tx(side * 68.0);
                let y_near = ty(-152.0);
                let y_far = ty(-212.0);
                self.ribbons.push_trapezoid_grad(
                    (fx0.min(fx1), y_far),
                    (fx0.max(fx1), y_far),
                    (bx0.min(bx1), y_near),
                    (bx0.max(bx1), y_near),
                    rgba(RGB_ICE_LIGHT, 0.0),
                    rgba(RGB_SILVER_BRIGHT, (0.30 * vis * day_boost).min(1.0)),
                );
            }
        }

        // Shared top-down Mazda3 CAD chassis base (reused identically with Maintenance)
        let body_stroke = if has_tel {
            [208.0 / 255.0, 226.0 / 255.0, 246.0 / 255.0, 0.56 * vis]
        } else {
            [176.0 / 255.0, 194.0 / 255.0, 214.0 / 255.0, 0.36 * vis]
        };
        let crease_col = [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.22 * vis];
        let wheel_fill = if tpms_warn {
            rgba(RGB_AMBER_MID, (0.36 + 0.14 * pulse_fast) * vis)
        } else {
            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.12 * vis]
        };
        let wheel_stroke = if tpms_warn {
            rgba(RGB_AMBER_RIB, vis)
        } else {
            [186.0 / 255.0, 206.0 / 255.0, 230.0 / 255.0, 0.34 * vis]
        };
        push_top_down_mazda_chassis_base(
            &mut self.ribbons,
            cx,
            cy,
            sc,
            body_stroke,
            1.7,
            crease_col,
            1.1,
            wheel_fill,
            wheel_stroke,
            if tpms_warn { 2.3 } else { 1.4 },
            vis,
        );

        // Overlay 2b: Exterior Lamp jewels (Low/High, Park, Headlight Fault, Brake + CHMSL, Turn/Hazard)
        if high_beams || low_beams {
            let lamp_rgb = if high_beams {
                RGB_SKY_BRIGHT
            } else {
                RGB_WHITE
            };
            for side in [-1.0f32, 1.0] {
                self.ribbons.push_radial_glow(
                    tx(side * 38.0),
                    ty(-152.0),
                    15.0,
                    0.16,
                    rgba(lamp_rgb, (0.62 * vis * day_boost).min(1.0)),
                );
                self.ribbons
                    .push_disc(tx(side * 38.0), ty(-152.0), 3.4, rgba(RGB_WHITE, vis));
            }
        }
        if status.park_lamps_on() {
            for side in [-1.0f32, 1.0] {
                self.ribbons.push_radial_glow(
                    tx(side * 46.0),
                    ty(-142.0),
                    11.0,
                    0.16,
                    rgba(RGB_AMBER_WARM, (0.48 * vis * day_boost).min(1.0)),
                );
                self.ribbons.push_disc(
                    tx(side * 46.0),
                    ty(-142.0),
                    2.6,
                    rgba(RGB_AMBER_WARM, 0.92 * vis),
                );
                self.ribbons.push_segment(
                    tx(side * 28.0),
                    ty(150.0),
                    tx(side * 46.0),
                    ty(148.0),
                    2.4,
                    rgba(RGB_CRIMSON_SOFT, 0.65 * vis),
                    true,
                );
            }
        }
        if status.headlight_fault_active() {
            let fa = (0.55 + 0.45 * pulse_fast) * vis * day_boost;
            for side in [-1.0f32, 1.0] {
                self.ribbons.push_radial_glow(
                    tx(side * 38.0),
                    ty(-152.0),
                    19.0,
                    0.12,
                    rgba(RGB_AMBER_MID, (0.62 * fa).min(1.0)),
                );
                self.ribbons.push_arc_stroke(
                    tx(side * 38.0),
                    ty(-152.0),
                    8.5,
                    0.0,
                    TAU,
                    1.8,
                    rgba(RGB_AMBER_RIB, fa.min(1.0)),
                    16,
                    false,
                );
            }
        }
        if status.brake_lamp_on() {
            let brk_glow = rgba(RGB_CRIMSON_DANGER, (0.48 * vis * day_boost).min(1.0));
            let brk_core = rgba(RGB_CRIMSON_SOFT, (0.98 * vis).min(1.0));
            for side in [-1.0f32, 1.0] {
                let x0 = tx(side * 24.0);
                let x1 = tx(side * 48.0);
                self.ribbons.begin_path(x0, ty(150.0), brk_glow);
                self.ribbons.path_line_to(x1, ty(147.0), brk_glow);
                self.ribbons.stroke_path_glow(9.5, 0.25, false);
                self.ribbons
                    .push_segment(x0, ty(150.0), x1, ty(147.0), 3.6, brk_core, true);
            }
            // High-mount CHMSL brake bar centered across the rear hatch glass
            self.ribbons.begin_path(tx(-20.0), ty(124.0), brk_glow);
            self.ribbons.path_line_to(tx(20.0), ty(124.0), brk_glow);
            self.ribbons.stroke_path_glow(8.0, 0.28, false);
            self.ribbons.push_segment(
                tx(-20.0),
                ty(124.0),
                tx(20.0),
                ty(124.0),
                3.2,
                rgba(RGB_CRIMSON_TEXT, vis),
                true,
            );
        }
        let turn_blink = (0.46 + 0.54 * (0.5 + 0.5 * (f.time_s * 7.5).sin())) * vis;
        if status.turn_left_active() {
            push_turn_chevron(
                &mut self.ribbons,
                tx(-68.0),
                ty(-142.0),
                true,
                turn_blink,
                day_boost,
            );
            push_turn_chevron(
                &mut self.ribbons,
                tx(-60.0),
                ty(156.0),
                true,
                turn_blink,
                day_boost,
            );
        }
        if status.turn_right_active() {
            push_turn_chevron(
                &mut self.ribbons,
                tx(68.0),
                ty(-142.0),
                false,
                turn_blink,
                day_boost,
            );
            push_turn_chevron(
                &mut self.ribbons,
                tx(60.0),
                ty(156.0),
                false,
                turn_blink,
                day_boost,
            );
        }

        // Overlay 1: 4 Cabin Doors Ajar (strictly 4 cabin doors, NEVER trunk/hood!)
        let door_rgb = if moving {
            RGB_CRIMSON_SOFT
        } else {
            RGB_AMBER_RIB
        };
        if status.body.driver_door_ajar() {
            push_status_ajar_door(
                &mut self.ribbons,
                cx,
                cy,
                sc,
                -58.0,
                -42.0,
                58.0,
                true,
                door_rgb,
                vis,
                day_boost,
            );
        }
        if status.body.passenger_door_ajar() {
            push_status_ajar_door(
                &mut self.ribbons,
                cx,
                cy,
                sc,
                58.0,
                -42.0,
                58.0,
                false,
                door_rgb,
                vis,
                day_boost,
            );
        }
        if status.body.rear_left_door_ajar() {
            push_status_ajar_door(
                &mut self.ribbons,
                cx,
                cy,
                sc,
                -58.0,
                24.0,
                52.0,
                true,
                door_rgb,
                vis,
                day_boost,
            );
        }
        if status.body.rear_right_door_ajar() {
            push_status_ajar_door(
                &mut self.ribbons,
                cx,
                cy,
                sc,
                58.0,
                24.0,
                52.0,
                false,
                door_rgb,
                vis,
                day_boost,
            );
        }

        // Overlay 3: BSM / RCTA rear-quarter sweeping radar arcs (`r = 22, 34, 46 * sc` off `(±66, +118)`)
        let radar_radii = [22.0f32, 34.0, 46.0];
        if status.bsm_rcta_left_active() {
            let ox = tx(-66.0);
            let oy = ty(118.0);
            self.ribbons.push_radial_glow(
                ox,
                oy,
                42.0 * sc,
                0.045,
                rgba(RGB_AMBER_MID, (0.28 * vis * day_boost).min(1.0)),
            );
            for (ri, &rad) in radar_radii.iter().enumerate() {
                let wave = 0.48 + 0.52 * (0.5 + 0.5 * (f.time_s * 5.2 - (ri as f32) * 1.1).sin());
                let col = rgba(RGB_AMBER_RIB, (0.94 * wave * vis).min(1.0));
                self.ribbons.push_arc_stroke(
                    ox,
                    oy,
                    rad * sc,
                    1.92, // ~110 deg (rear-left)
                    3.40, // ~195 deg (outward-left)
                    2.6 - (ri as f32) * 0.25,
                    col,
                    14,
                    true,
                );
            }
        }
        if status.bsm_rcta_right_active() {
            let ox = tx(66.0);
            let oy = ty(118.0);
            self.ribbons.push_radial_glow(
                ox,
                oy,
                42.0 * sc,
                0.045,
                rgba(RGB_AMBER_MID, (0.28 * vis * day_boost).min(1.0)),
            );
            for (ri, &rad) in radar_radii.iter().enumerate() {
                let wave = 0.48 + 0.52 * (0.5 + 0.5 * (f.time_s * 5.2 - (ri as f32) * 1.1).sin());
                let col = rgba(RGB_AMBER_RIB, (0.94 * wave * vis).min(1.0));
                self.ribbons.push_arc_stroke(
                    ox,
                    oy,
                    rad * sc,
                    -0.26, // ~-15 deg (outward-right)
                    1.22,  // ~70 deg (rear-right)
                    2.6 - (ri as f32) * 0.25,
                    col,
                    14,
                    true,
                );
            }
        }

        // Overlay 5: Optional centered `"Driver {d}"` caption strictly when `driver_id() == Some(1..=5)`
        if let Some(driver) = status.keyless.driver_id() {
            self.str_buf.clear();
            let _ = write!(self.str_buf, "Driver {driver}");
            self.text.push_text(
                self.str_buf.as_str(),
                180.0,
                448.0,
                FontWeight::Regular,
                22.0,
                TextAlign::Center,
                rgba(RGB_SLATE_TEXT, 0.86 * text_a),
            );
        }

        // ── 2. Subtle Vertical Light Seam (`x = 344, y = 114..446`) ──────────────────────────
        self.ribbons.push_tapered_v_beam(
            VEHICLE_MAINT_DIVIDER_X,
            280.0,
            166.0,
            1.5,
            1.8,
            1.4,
            [1.0, 1.0, 1.0, 0.14 * vis],
            20,
        );

        // ── 3. Right Stage (`x = 368.0..754.0`, strictly `>= 22.0 px` ISO 15008 typography) ─
        if warn_count == 0 {
            // Calm Mode: "All Systems Normal" (when any valid_mask != 0) or "Waiting for Telemetry"
            let hdr_y = 132.0;
            let ring_cx = 386.0;
            if has_tel {
                self.ribbons.push_radial_glow(
                    ring_cx,
                    hdr_y,
                    26.0,
                    0.09,
                    rgba(RGB_EMERALD, (0.30 * vis * day_boost).min(1.0)),
                );
                self.ribbons.push_arc_stroke(
                    ring_cx,
                    hdr_y,
                    15.0,
                    0.0,
                    TAU,
                    2.0,
                    rgba(RGB_EMERALD_BRIGHT, 0.90 * vis),
                    24,
                    false,
                );
                let chk_col = rgba(RGB_MINT_SOFT, vis);
                self.ribbons.begin_path(ring_cx - 6.0, hdr_y + 0.5, chk_col);
                self.ribbons
                    .path_line_to(ring_cx - 1.5, hdr_y + 5.0, chk_col);
                self.ribbons
                    .path_line_to(ring_cx + 6.8, hdr_y - 4.8, chk_col);
                self.ribbons.stroke_path(2.4, false, true);
                self.text.push_text(
                    "All Systems Normal",
                    416.0,
                    hdr_y,
                    FontWeight::Semibold,
                    28.0,
                    TextAlign::Left,
                    rgba(RGB_WHITE, text_a),
                );
            } else {
                self.ribbons.push_arc_stroke(
                    ring_cx,
                    hdr_y,
                    15.0,
                    0.0,
                    TAU,
                    1.8,
                    rgba(RGB_SILVER_COOL, 0.45 * vis),
                    24,
                    false,
                );
                self.ribbons
                    .push_disc(ring_cx, hdr_y, 3.2, rgba(RGB_SILVER_COOL, 0.55 * vis));
                self.text.push_text(
                    "Waiting for Telemetry",
                    416.0,
                    hdr_y,
                    FontWeight::Semibold,
                    27.0,
                    TextAlign::Left,
                    rgba(RGB_SLATE_LIGHT, 0.88 * text_a),
                );
            }

            // Quiet separator below status header
            self.ribbons.push_segment(
                368.0,
                168.0,
                754.0,
                168.0,
                1.0,
                [1.0, 1.0, 1.0, 0.12 * vis],
                false,
            );

            // 4 scannable two-column summary rows (`Doors`, `Tires (ABS)`, `Safety / ADAS`, `Key & Lights`)
            let doors_obs = (status.body.valid_mask & BODY_VALID_DOORS) != 0;
            let tpms_obs = (status.safety.valid_mask & SAFETY_VALID_TPMS) != 0;
            let adas_obs = status.safety_adas_observed();
            let key_lights_obs = status.key_or_lights_observed();

            let mut key_lights_val = StackStr::<32>::new();
            if key_lights_obs {
                let has_key = (status.keyless.valid_mask & KEYLESS_VALID_STATUS) != 0;
                let has_lights = (status.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0;
                let light_str = if has_lights {
                    if status.high_beams_on() {
                        Some("High Beams")
                    } else if status.low_beams_on() {
                        Some("Low Beams")
                    } else if status.park_lamps_on() {
                        Some("Park Lamps")
                    } else {
                        Some("Lights Off")
                    }
                } else {
                    None
                };
                let key_str = if has_key {
                    if status.keyless.is_key_green() {
                        Some("Key OK")
                    } else {
                        Some("Key Ready")
                    }
                } else {
                    None
                };
                match (key_str, light_str) {
                    (Some(k), Some(l)) => {
                        let _ = write!(key_lights_val, "{k} · {l}");
                    }
                    (Some(k), None) => {
                        let _ = write!(key_lights_val, "{k}");
                    }
                    (None, Some(l)) => {
                        let _ = write!(key_lights_val, "{l}");
                    }
                    (None, None) => {
                        let _ = write!(key_lights_val, "Active");
                    }
                }
            } else {
                let _ = write!(key_lights_val, "—");
            }

            let rows: [(&str, &str, bool, [f32; 3]); 4] = [
                (
                    "Doors",
                    if doors_obs { "All Closed" } else { "—" },
                    doors_obs,
                    RGB_MINT_SOFT,
                ),
                (
                    "Tires (ABS)",
                    if tpms_obs { "Normal" } else { "—" },
                    tpms_obs,
                    RGB_MINT_SOFT,
                ),
                (
                    "Safety / ADAS",
                    if !adas_obs {
                        "—"
                    } else if status.bsm_system_off() {
                        "BSM Off"
                    } else {
                        "Ready"
                    },
                    adas_obs,
                    if status.bsm_system_off() {
                        RGB_SLATE_LIGHT
                    } else {
                        RGB_MINT_SOFT
                    },
                ),
                (
                    "Key & Lights",
                    key_lights_val.as_str(),
                    key_lights_obs,
                    if status.low_beams_on() || status.high_beams_on() {
                        RGB_ICE_LIGHT
                    } else {
                        RGB_SILVER_BRIGHT
                    },
                ),
            ];

            for (i, &(label, val, observed, val_rgb)) in rows.iter().enumerate() {
                let ry = 212.0 + (i as f32) * 64.0;
                if i > 0 {
                    self.ribbons.push_segment(
                        368.0,
                        ry - 32.0,
                        754.0,
                        ry - 32.0,
                        1.0,
                        [1.0, 1.0, 1.0, 0.07 * vis],
                        false,
                    );
                }
                self.text.push_text(
                    label,
                    368.0,
                    ry,
                    FontWeight::Regular,
                    23.0,
                    TextAlign::Left,
                    rgba(RGB_SLATE_TEXT, 0.88 * text_a),
                );
                self.text.push_truncated(
                    val,
                    242.0,
                    754.0,
                    ry,
                    if observed {
                        FontWeight::Medium
                    } else {
                        FontWeight::Regular
                    },
                    23.0,
                    TextAlign::Right,
                    if observed {
                        rgba(val_rgb, 0.96 * text_a)
                    } else {
                        rgba(RGB_SLATE_LIGHT, 0.62 * text_a)
                    },
                );
            }
        } else {
            // Active Warning Mode: severity beacon header + up to 4 borderless feathered cards
            let hdr_y = 122.0;
            let top_crit = highest_sev == Some(VehicleWarningSeverity::Critical);
            let hdr_rgb = if top_crit {
                RGB_CRIMSON_SOFT
            } else {
                RGB_AMBER_FOCUS
            };
            self.ribbons.push_radial_glow(
                380.0,
                hdr_y,
                16.0,
                0.12,
                rgba(
                    hdr_rgb,
                    ((0.44 + 0.16 * pulse_fast) * vis * day_boost).min(1.0),
                ),
            );
            self.ribbons
                .push_disc(380.0, hdr_y, 6.0, rgba(hdr_rgb, vis));
            self.str_buf.clear();
            if warn_count == 1 {
                let _ = write!(self.str_buf, "1 Active Warning");
            } else {
                let _ = write!(self.str_buf, "{warn_count} Active Warnings");
            }
            self.text.push_text(
                self.str_buf.as_str(),
                400.0,
                hdr_y,
                FontWeight::Semibold,
                26.0,
                TextAlign::Left,
                rgba(RGB_WHITE, text_a),
            );

            let card_ys = [182.0f32, 252.0, 322.0, 392.0];
            for (i, w) in warnings.iter().take(warn_count.min(4)).enumerate() {
                let card_y = card_ys[i];
                let is_crit = w.severity == VehicleWarningSeverity::Critical;
                let (spine_rgb, wash_rgb, wash_a, sub_rgb) = if is_crit {
                    (RGB_CRIMSON_SOFT, RGB_CRIMSON_SOFT, 0.13, RGB_CRIMSON_TEXT)
                } else {
                    (RGB_AMBER_FOCUS, RGB_AMBER_MID, 0.10, RGB_AMBER_WARM)
                };

                // Borderless vertical-feathered Kodo tint wash (`y = card_y ± 30`)
                let wa = (wash_a * vis * day_boost).min(1.0);
                self.ribbons.push_gradient_rect(
                    368.0,
                    card_y - 30.0,
                    754.0,
                    card_y,
                    [wash_rgb[0], wash_rgb[1], wash_rgb[2], 0.0],
                    rgba(wash_rgb, wa),
                );
                self.ribbons.push_gradient_rect(
                    368.0,
                    card_y,
                    754.0,
                    card_y + 30.0,
                    rgba(wash_rgb, wa),
                    [wash_rgb[0], wash_rgb[1], wash_rgb[2], 0.0],
                );

                // Luminous left spine (`3.0 px` core + `9.0 px` glow)
                let sg = rgba(spine_rgb, (0.28 * vis * day_boost).min(1.0));
                self.ribbons.begin_path(369.5, card_y - 22.0, sg);
                self.ribbons.path_line_to(369.5, card_y + 22.0, sg);
                self.ribbons.stroke_path_glow(9.0, 0.28, false);
                self.ribbons.push_segment(
                    369.5,
                    card_y - 22.0,
                    369.5,
                    card_y + 22.0,
                    3.0,
                    rgba(spine_rgb, (0.96 * vis).min(1.0)),
                    true,
                );

                // 24 px Semibold title + 22 px Regular subtitle (`push_truncated(..., 374.0)`)
                self.text.push_truncated(
                    w.title.as_str(),
                    374.0,
                    382.0,
                    card_y - 11.0,
                    FontWeight::Semibold,
                    24.0,
                    TextAlign::Left,
                    rgba(RGB_WHITE, text_a),
                );
                self.text.push_truncated(
                    w.subtitle.as_str(),
                    374.0,
                    382.0,
                    card_y + 15.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Left,
                    rgba(sub_rgb, 0.92 * text_a),
                );
            }

            if warn_count > 4 {
                let extra = warn_count - 4;
                self.str_buf.clear();
                if extra == 1 {
                    let _ = write!(self.str_buf, "+1 more warning");
                } else {
                    let _ = write!(self.str_buf, "+{extra} more warnings");
                }
                self.text.push_text(
                    self.str_buf.as_str(),
                    380.0,
                    446.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Left,
                    rgba(RGB_SLATE_TEXT, 0.84 * text_a),
                );
            }
        }
    }

    fn draw_vehicle_maintenance_tab(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        vis: f32,
        text_a: f32,
        day_boost: f32,
    ) {
        let tel = &f.vehicle_tel;
        let evals = [
            tel.evaluate_maint_service(MaintenanceServiceId::Oil),
            tel.evaluate_maint_service(MaintenanceServiceId::Tires),
            tel.evaluate_maint_service(MaintenanceServiceId::Scheduled),
        ];
        let focus_idx = f.vehicle_maint_focus_row.min(2);
        let focus_eval = &evals[focus_idx];

        // 1. Left Half: Architectural Top-Down BM Mazda3 Line Sculpture (`x=180, y=274, sc=0.88`)
        push_top_down_mazda_chassis(
            &mut self.ribbons,
            180.0,
            274.0,
            0.88,
            focus_eval,
            f.time_s,
            f.vehicle_maint_reset_wave,
            vis,
            day_boost,
        );

        // Equipment-honest Electronic Oil Level Sensor readout ONLY when `ols_variant > 0`!
        if tel.oil_level_sensor_equipped() {
            let (lvl_txt, lvl_tone) = tel.oil_level_status();
            self.str_buf.clear();
            let _ = write!(self.str_buf, "Oil Level  ·  {lvl_txt}");
            self.text.push_text(
                self.str_buf.as_str(),
                180.0,
                446.0,
                FontWeight::Regular,
                18.0,
                TextAlign::Center,
                rgba(tone_rgb(lvl_tone), 0.88 * text_a),
            );
        }

        // 2. Subtle vertical light seam (`x = 344, y = 114..446`)
        self.ribbons.push_tapered_v_beam(
            VEHICLE_MAINT_DIVIDER_X,
            280.0,
            166.0,
            1.5,
            1.8,
            1.4,
            [1.0, 1.0, 1.0, 0.14 * vis],
            20,
        );

        // Helper to format `(big, sub, status)` for one MaintenanceServiceEval (zero alloc!)
        let fmt_eval = |ev: &MaintenanceServiceEval,
                        imperial: bool,
                        big: &mut StackStr<24>,
                        sub: &mut StackStr<48>,
                        unit_tag: &mut &'static str| {
            big.clear();
            sub.clear();
            *unit_tag = "";
            if !ev.enabled {
                let _ = write!(big, "Off");
                let _ = write!(sub, "Reminder disabled");
                return;
            }
            if ev.flexible_oil {
                if let Some(p) = ev.oil_life_pct {
                    let _ = write!(big, "{p}%");
                } else {
                    let _ = write!(big, "--%");
                }
                let _ = write!(sub, "Flexible Oil Life");
                *unit_tag = match ev.health {
                    MaintenanceHealth::Overdue => "Due",
                    MaintenanceHealth::DueSoon => "Due soon",
                    _ => "",
                };
                return;
            }
            let dist_u = if imperial { "mi" } else { "km" };
            let int_disp = if imperial {
                ((ev.interval_km as f32) / KM_PER_MILE / 50.0).round() as u32 * 50
            } else {
                ((ev.interval_km as f32) / 100.0).round() as u32 * 100
            };
            if ev.health == MaintenanceHealth::Overdue {
                let _ = write!(big, "0 {dist_u}");
                *unit_tag = "Due";
                if ev.remaining_days.is_some_and(|d| d <= 0) {
                    let _ = write!(sub, "Time & distance due");
                } else {
                    let _ = write!(sub, "Interval ");
                    write_commas(sub, int_disp);
                    let _ = write!(sub, " {dist_u}");
                }
                return;
            }
            if let Some(rem_km) = ev.remaining_km {
                let rem_disp = if imperial {
                    ((rem_km.max(0) as f32) / KM_PER_MILE).round() as u32
                } else {
                    rem_km.max(0) as u32
                };
                write_commas(big, rem_disp);
                let _ = write!(big, " {dist_u}");
            } else {
                write_commas(big, int_disp);
                let _ = write!(big, " {dist_u}");
            }
            if let Some(rem_d) = ev.remaining_days {
                let mo = ((rem_d.max(0) + 15) / 30).max(0);
                if mo >= 1 {
                    let _ = write!(sub, "{mo} mo left  ·  of ");
                } else {
                    let _ = write!(sub, "{} d left  ·  of ", rem_d.max(0));
                }
                write_commas(sub, int_disp);
                let _ = write!(sub, " {dist_u}");
            } else if ev.interval_months > 0 {
                let _ = write!(sub, "{} mo  ·  of ", ev.interval_months);
                write_commas(sub, int_disp);
                let _ = write!(sub, " {dist_u}");
            } else {
                let _ = write!(sub, "of ");
                write_commas(sub, int_disp);
                let _ = write!(sub, " {dist_u}");
            }
            if ev.health == MaintenanceHealth::DueSoon {
                *unit_tag = "Due soon";
            }
        };

        let mut big_buf = StackStr::<24>::new();
        let mut sub_buf = StackStr::<48>::new();
        let mut status_tag = "";

        if !f.vehicle_maint_editing {
            // 3. Right Half: 3 Clean Silk-Bar Service Rows (`x=368..750`, `y=166, 270, 374`)
            let in_actions = f.vehicle_zone == VehicleZone::Actions;
            for (i, ev) in evals.iter().enumerate() {
                let y = vehicle_maint_row_y(i);
                let foc = i == focus_idx;
                let pal = maint_palette(ev.health);
                fmt_eval(
                    ev,
                    f.vehicle_imperial,
                    &mut big_buf,
                    &mut sub_buf,
                    &mut status_tag,
                );

                if foc {
                    let hi_a = (if in_actions { 0.09 } else { 0.06 }) * vis * day_boost;
                    self.ribbons.push_gradient_rect(
                        352.0,
                        y - 42.0,
                        768.0,
                        y + 3.0,
                        [pal.main[0], pal.main[1], pal.main[2], 0.0],
                        rgba(pal.main, hi_a),
                    );
                    self.ribbons.push_gradient_rect(
                        352.0,
                        y + 3.0,
                        768.0,
                        y + 48.0,
                        rgba(pal.main, hi_a),
                        [pal.main[0], pal.main[1], pal.main[2], 0.0],
                    );
                }

                self.text.push_text(
                    ev.id.title(),
                    368.0,
                    y - 12.0,
                    if foc {
                        FontWeight::Semibold
                    } else {
                        FontWeight::Regular
                    },
                    if foc { 25.0 } else { 22.0 },
                    TextAlign::Left,
                    if foc {
                        rgba(RGB_WHITE, text_a)
                    } else {
                        [232.0 / 255.0, 240.0 / 255.0, 248.0 / 255.0, 0.72 * text_a]
                    },
                );

                let big_col = match ev.health {
                    MaintenanceHealth::Overdue => rgba(RGB_CRIMSON_TEXT, text_a),
                    MaintenanceHealth::DueSoon => rgba(RGB_AMBER_WARM, text_a),
                    _ if foc => rgba(RGB_WHITE, text_a),
                    _ => [226.0 / 255.0, 236.0 / 255.0, 248.0 / 255.0, 0.72 * text_a],
                };
                self.text.push_text(
                    big_buf.as_str(),
                    750.0,
                    y - 12.0,
                    if foc {
                        FontWeight::Semibold
                    } else {
                        FontWeight::Medium
                    },
                    if foc { 28.0 } else { 23.0 },
                    TextAlign::Right,
                    big_col,
                );

                self.text.push_truncated(
                    sub_buf.as_str(),
                    286.0,
                    368.0,
                    y + 16.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Left,
                    rgba(RGB_SLATE_TEXT, (if foc { 0.84 } else { 0.66 }) * text_a),
                );

                if !status_tag.is_empty() {
                    self.text.push_text(
                        status_tag,
                        750.0,
                        y + 16.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Right,
                        rgba(pal.text, text_a),
                    );
                } else if foc {
                    self.text.push_text(
                        "Options ›",
                        750.0,
                        y + 16.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Right,
                        rgba(RGB_SKY_BRIGHT, 0.82 * text_a),
                    );
                }

                push_maint_life_bar(
                    &mut self.ribbons,
                    368.0,
                    750.0,
                    y + 38.0,
                    ev,
                    foc,
                    f.time_s,
                    if foc { f.vehicle_maint_reset_wave } else { 0.0 },
                    vis,
                    day_boost,
                );
            }
        } else {
            // 4. Concept C Inline Drill-Down Editor on Right Half (left Mazda3 chassis stays LIVE!)
            let svc = focus_eval.id;
            let pal = maint_palette(focus_eval.health);
            fmt_eval(
                focus_eval,
                f.vehicle_imperial,
                &mut big_buf,
                &mut sub_buf,
                &mut status_tag,
            );

            self.text.push_text(
                svc.title(),
                368.0,
                142.0,
                FontWeight::Semibold,
                28.0,
                TextAlign::Left,
                rgba(RGB_WHITE, text_a),
            );
            self.text.push_text(
                big_buf.as_str(),
                750.0,
                142.0,
                FontWeight::Semibold,
                28.0,
                TextAlign::Right,
                rgba(pal.main, text_a),
            );

            push_maint_life_bar(
                &mut self.ribbons,
                368.0,
                750.0,
                174.0,
                focus_eval,
                true,
                f.time_s,
                f.vehicle_maint_reset_wave,
                vis,
                day_boost,
            );

            let (rows, row_count) = tel.maint_schedules.edit_rows(svc);
            let edit_idx = f.vehicle_maint_edit_row.min(row_count.saturating_sub(1));
            let disabled_badge = engine.maintenance_action_disabled_badge();
            let slot = tel.maint_schedules.slot(svc);

            for (er, &kind) in rows.iter().enumerate().take(row_count) {
                let ry = vehicle_maint_edit_row_y(er, row_count);
                let rfoc = er == edit_idx;
                let half_h = if row_count >= 5 { 22.0 } else { 26.0 };
                let park_gated = matches!(
                    kind,
                    MaintenanceEditRowKind::ResetAction | MaintenanceEditRowKind::CycleOilMode
                ) && disabled_badge.is_some();

                if rfoc {
                    let bg_a = (if park_gated { 0.035 } else { 0.07 }) * vis * day_boost;
                    self.ribbons.push_gradient_rect(
                        358.0,
                        ry - half_h,
                        762.0,
                        ry,
                        [1.0, 1.0, 1.0, 0.0],
                        [1.0, 1.0, 1.0, bg_a],
                    );
                    self.ribbons.push_gradient_rect(
                        358.0,
                        ry,
                        762.0,
                        ry + half_h,
                        [1.0, 1.0, 1.0, bg_a],
                        [1.0, 1.0, 1.0, 0.0],
                    );
                    self.ribbons.push_tapered_h_beam(
                        560.0,
                        ry + half_h - 1.0,
                        104.0,
                        1.4,
                        3.6,
                        1.2,
                        [
                            235.0 / 255.0,
                            244.0 / 255.0,
                            1.0,
                            ((if park_gated { 0.34 } else { 0.65 }) * vis * day_boost).min(1.0),
                        ],
                        20,
                    );
                }

                let row_a = (if park_gated { 0.64 } else { 1.0 }) * text_a;
                let lbl = match kind {
                    MaintenanceEditRowKind::ToggleEnabled => "Reminder",
                    MaintenanceEditRowKind::CycleOilMode => "Mode",
                    MaintenanceEditRowKind::DistanceSlider => "Distance",
                    MaintenanceEditRowKind::TimeSlider => "Time",
                    MaintenanceEditRowKind::ResetAction => match svc {
                        MaintenanceServiceId::Oil if tel.maint_schedules.oil_flexible => {
                            "Reset Oil Life"
                        }
                        MaintenanceServiceId::Oil => "Reset Oil Change",
                        MaintenanceServiceId::Tires => "Reset Rotation",
                        MaintenanceServiceId::Scheduled => "Reset Scheduled",
                    },
                };
                self.text.push_text(
                    lbl,
                    368.0,
                    ry,
                    if rfoc {
                        FontWeight::Medium
                    } else {
                        FontWeight::Regular
                    },
                    if rfoc { 23.0 } else { 21.0 },
                    TextAlign::Left,
                    if rfoc {
                        rgba(RGB_WHITE, row_a)
                    } else {
                        [232.0 / 255.0, 240.0 / 255.0, 248.0 / 255.0, 0.80 * row_a]
                    },
                );

                match kind {
                    MaintenanceEditRowKind::ToggleEnabled => {
                        let on = slot.enabled;
                        self.text.push_text(
                            if on { "On" } else { "Off" },
                            684.0,
                            ry,
                            FontWeight::Medium,
                            20.0,
                            TextAlign::Right,
                            if on {
                                rgba(RGB_WHITE, row_a)
                            } else {
                                [195.0 / 255.0, 208.0 / 255.0, 223.0 / 255.0, 0.72 * row_a]
                            },
                        );
                        self.ribbons.push_segment(
                            700.0,
                            ry,
                            748.0,
                            ry,
                            3.0,
                            [1.0, 1.0, 1.0, (if on { 0.62 } else { 0.24 }) * vis],
                            true,
                        );
                        self.ribbons.push_disc(
                            if on { 746.0 } else { 702.0 },
                            ry,
                            6.8,
                            if on {
                                rgba(RGB_WHITE, vis)
                            } else {
                                rgba(RGB_SLATE_LIGHT, vis)
                            },
                        );
                    }
                    MaintenanceEditRowKind::CycleOilMode => {
                        if let Some(badge) = disabled_badge {
                            let short = if badge == "Ignition Required" {
                                "IG-ON"
                            } else {
                                "Park Required"
                            };
                            self.text.push_text(
                                short,
                                750.0,
                                ry,
                                FontWeight::Regular,
                                19.0,
                                TextAlign::Right,
                                [204.0 / 255.0, 219.0 / 255.0, 235.0 / 255.0, row_a],
                            );
                        } else {
                            let mode_txt = if tel.maint_schedules.oil_flexible {
                                "Flexible  ›"
                            } else {
                                "Fixed  ›"
                            };
                            self.text.push_text(
                                mode_txt,
                                750.0,
                                ry,
                                FontWeight::Medium,
                                21.0,
                                TextAlign::Right,
                                rgba(RGB_SKY_BRIGHT, row_a),
                            );
                        }
                    }
                    MaintenanceEditRowKind::DistanceSlider => {
                        let (min_u, max_u, step_u) =
                            KodoMaintenanceSchedules::distance_slider_bounds(
                                svc,
                                f.vehicle_imperial,
                            );
                        let cur_disp = if f.vehicle_imperial {
                            ((slot.interval_km as f32 / KM_PER_MILE) / step_u as f32).round() as u32
                                * step_u
                        } else {
                            ((slot.interval_km as f32) / step_u as f32).round() as u32 * step_u
                        }
                        .clamp(min_u, max_u);
                        let norm = ((cur_disp - min_u) as f32) / ((max_u - min_u).max(1) as f32);
                        let sfx = VEHICLE_MAINT_SLIDER_X0
                            + norm * (VEHICLE_MAINT_SLIDER_X1 - VEHICLE_MAINT_SLIDER_X0);
                        let adjusting_this = rfoc && f.vehicle_maint_adjusting;
                        self.ribbons.push_segment(
                            VEHICLE_MAINT_SLIDER_X0,
                            ry,
                            VEHICLE_MAINT_SLIDER_X1,
                            ry,
                            3.0,
                            [1.0, 1.0, 1.0, 0.22 * vis],
                            true,
                        );
                        self.ribbons.push_segment(
                            VEHICLE_MAINT_SLIDER_X0,
                            ry,
                            sfx,
                            ry,
                            3.2,
                            if adjusting_this {
                                rgba(RGB_SKY_BRIGHT, vis)
                            } else {
                                rgba(RGB_WHITE, vis)
                            },
                            true,
                        );
                        self.ribbons.push_disc(
                            sfx,
                            ry,
                            if adjusting_this { 6.2 } else { 4.8 },
                            rgba(RGB_WHITE, vis),
                        );
                        self.str_buf.clear();
                        write_commas(&mut self.str_buf, cur_disp);
                        let _ = write!(
                            self.str_buf,
                            " {}",
                            if f.vehicle_imperial { "mi" } else { "km" }
                        );
                        self.text.push_text(
                            self.str_buf.as_str(),
                            750.0,
                            ry,
                            FontWeight::Medium,
                            20.0,
                            TextAlign::Right,
                            rgba(RGB_WHITE, row_a),
                        );
                    }
                    MaintenanceEditRowKind::TimeSlider => {
                        let (min_m, max_m, _) = KodoMaintenanceSchedules::time_slider_bounds();
                        let cur_m = slot.interval_months.clamp(min_m, max_m);
                        let norm = f32::from(cur_m - min_m) / f32::from((max_m - min_m).max(1));
                        let sfx = VEHICLE_MAINT_SLIDER_X0
                            + norm * (VEHICLE_MAINT_SLIDER_X1 - VEHICLE_MAINT_SLIDER_X0);
                        let adjusting_this = rfoc && f.vehicle_maint_adjusting;
                        self.ribbons.push_segment(
                            VEHICLE_MAINT_SLIDER_X0,
                            ry,
                            VEHICLE_MAINT_SLIDER_X1,
                            ry,
                            3.0,
                            [1.0, 1.0, 1.0, 0.22 * vis],
                            true,
                        );
                        self.ribbons.push_segment(
                            VEHICLE_MAINT_SLIDER_X0,
                            ry,
                            sfx,
                            ry,
                            3.2,
                            if adjusting_this {
                                rgba(RGB_SKY_BRIGHT, vis)
                            } else {
                                rgba(RGB_WHITE, vis)
                            },
                            true,
                        );
                        self.ribbons.push_disc(
                            sfx,
                            ry,
                            if adjusting_this { 6.2 } else { 4.8 },
                            rgba(RGB_WHITE, vis),
                        );
                        self.str_buf.clear();
                        let _ = write!(self.str_buf, "{cur_m} mo");
                        self.text.push_text(
                            self.str_buf.as_str(),
                            750.0,
                            ry,
                            FontWeight::Medium,
                            20.0,
                            TextAlign::Right,
                            rgba(RGB_WHITE, row_a),
                        );
                    }
                    MaintenanceEditRowKind::ResetAction => {
                        if let Some(badge) = disabled_badge {
                            let short = if badge == "Ignition Required" {
                                "IG-ON Required"
                            } else {
                                "Park Required"
                            };
                            self.text.push_text(
                                short,
                                750.0,
                                ry,
                                FontWeight::Regular,
                                19.0,
                                TextAlign::Right,
                                [204.0 / 255.0, 219.0 / 255.0, 235.0 / 255.0, row_a],
                            );
                        } else {
                            let chev_col = if focus_eval.health == MaintenanceHealth::Overdue {
                                rgba(RGB_AMBER_WARM, row_a)
                            } else {
                                rgba(RGB_MINT_SOFT, row_a)
                            };
                            self.text.push_text(
                                "›",
                                750.0,
                                ry,
                                FontWeight::Medium,
                                22.0,
                                TextAlign::Right,
                                chev_col,
                            );
                        }
                    }
                }
            }
        }
    }
}
