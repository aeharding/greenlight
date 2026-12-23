//! Unit tests for the Kodo GLES2 renderer, shaders, cartography, and MSDF glyph budget.

use super::maps::{MAP_HUD_TEXT_GLYPH_RESERVE, map_label_fits_glyph_budget};
use super::*;
use crate::state::AudioStream;

#[test]
fn ortho_800x480_maps_corners_and_center() {
    let proj = |x: f32, y: f32| -> (f32, f32) {
        let m = &ORTHO_800X480;
        let nx = m[0] * x + m[4] * y + m[12];
        let ny = m[1] * x + m[5] * y + m[13];
        (nx, ny)
    };
    assert!((proj(0.0, 0.0).0 - (-1.0)).abs() < 1e-5);
    assert!((proj(0.0, 0.0).1 - 1.0).abs() < 1e-5);
    assert!((proj(800.0, 480.0).0 - 1.0).abs() < 1e-5);
    assert!((proj(800.0, 480.0).1 - (-1.0)).abs() < 1e-5);
    assert!(proj(400.0, 240.0).0.abs() < 1e-5);
    assert!(proj(400.0, 240.0).1.abs() < 1e-5);
}

#[test]
fn shaders_are_strict_gles2_without_standard_derivatives_or_pow_ub() {
    let all = [
        shaders::FULLSCREEN_VERT,
        shaders::MIST_FRAG,
        shaders::KAWASE_FRAG,
        shaders::KAWASE_EXT_FRAG,
        shaders::COMPOSITE_FRAG,
        shaders::UNBLUR_EXT_FRAG,
        shaders::BLIT_2D_FRAG,
        shaders::REVERSE_EXT_FRAG,
        shaders::RIBBON_VERT,
        shaders::RIBBON_FRAG,
        shaders::MERCURY_VERT,
        shaders::MERCURY_FRAG,
        shaders::VOL_VEIL_VERT,
        shaders::VOL_VEIL_FRAG,
        shaders::CREST_VEIL_VERT,
        shaders::CREST_VEIL_FRAG,
    ];
    for src in all {
        assert!(!src.contains("fwidth("), "GC2000 forbids fwidth()");
        assert!(!src.contains("dFdx("), "GC2000 forbids dFdx()");
        assert!(!src.contains("dFdy("), "GC2000 forbids dFdy()");
        assert!(
            !src.contains("pow("),
            "GLSL ES 1.00 §8.2 pow(x, y) is UB for x<=0; use explicit multiplication"
        );
        assert_eq!(
            src.matches('{').count(),
            src.matches('}').count(),
            "unbalanced braces in shader"
        );
        assert_eq!(
            src.matches('(').count(),
            src.matches(')').count(),
            "unbalanced parens in shader"
        );
        // Verify GLSL ES 1.00 §8.3: every numeric smoothstep(e0, e1, x) has e0 < e1
        let mut rest = src;
        while let Some(pos) = rest.find("smoothstep(") {
            rest = &rest[pos + "smoothstep(".len()..];
            let mut args = rest.splitn(3, ',');
            if let (Some(a0), Some(a1)) = (args.next(), args.next())
                && let (Ok(e0), Ok(e1)) = (a0.trim().parse::<f32>(), a1.trim().parse::<f32>())
            {
                assert!(
                    e0 < e1,
                    "GLSL ES 1.00 §8.3 forbids inverted smoothstep({e0}, {e1}, ...)"
                );
            }
        }
    }
    // Verify external OES shaders declare GL_OES_EGL_image_external + samplerExternalOES
    for ext in [
        shaders::KAWASE_EXT_FRAG,
        shaders::UNBLUR_EXT_FRAG,
        shaders::REVERSE_EXT_FRAG,
    ] {
        assert!(ext.contains("#extension GL_OES_EGL_image_external : require"));
        assert!(ext.contains("samplerExternalOES"));
    }
}

#[test]
fn ribbon_batcher_is_strictly_zero_alloc_under_load() {
    let mut batch = RibbonBatcher::new(2048);
    let cap0 = batch.vertices().len();
    assert_eq!(cap0, 0);
    batch.push_home_horizon(0.0, 0.0, [0.22, 0.56, 0.42], 0.5, 0.5, 1.0, 1.0);
    batch.push_woven_silk_wave(266.0, 400.0, 0.8, 1.0, [1.0, 1.0, 1.0], 2.0, 1.0);
    assert!(batch.vertices().len() <= 2048);
    batch.clear();
    assert_eq!(batch.vertices().len(), 0);
}

#[test]
fn stack_str_handles_utf8_truncation_safely() {
    let mut s = StackStr::<8>::new();
    let _ = write!(s, "71°F · CarPlay");
    assert!(core::str::from_utf8(s.as_str().as_bytes()).is_ok());
    assert!(s.as_str().len() <= 8);
}

#[test]
fn map_cartography_ear_clipping_polylines_and_maneuvers_zero_alloc() {
    use greenlight_compositor::HudManeuver;
    let mut batch = RibbonBatcher::new(MAX_RIBBON_VERTS);
    // Concave L-shaped lake polygon (must ear-clip cleanly into exactly 4 triangles = 12 verts)
    let concave_lake = [
        (100.0, 100.0),
        (300.0, 100.0),
        (300.0, 180.0),
        (180.0, 180.0),
        (180.0, 300.0),
        (100.0, 300.0),
    ];
    batch.push_filled_polygon(&concave_lake, [0.027, 0.078, 0.133, 1.0]);
    assert_eq!(batch.vertices().len(), 12);
    // P2-3: NaN/Inf polygon coordinates must be rejected cleanly with zero emitted vertices!
    let nan_poly = [(f32::NAN, 10.0), (100.0, 20.0), (50.0, 80.0)];
    batch.push_filled_polygon(&nan_poly, [0.027, 0.078, 0.133, 1.0]);
    assert_eq!(batch.vertices().len(), 12);
    // Consecutive duplicate vertices along a clipped tile edge must deduplicate cleanly without stalling!
    let dup_poly = [
        (100.0, 100.0),
        (100.0, 100.0),
        (300.0, 100.0),
        (300.0, 240.0),
        (300.0, 240.0),
        (100.0, 240.0),
    ];
    batch.push_filled_polygon(&dup_poly, [0.016, 0.043, 0.082, 1.0]);
    assert_eq!(batch.vertices().len(), 18); // +2 triangles = +6 verts

    // Arterial + glowing route polyline
    let road = [
        (50.0, 400.0),
        (240.0, 320.0),
        (420.0, 210.0),
        (700.0, 140.0),
    ];
    batch.push_map_polyline(&road, 4.0, None, [0.278, 0.337, 0.420, 1.0], true);
    batch.push_map_polyline(&road, 11.5, Some(0.52), [0.145, 0.388, 0.922, 0.35], false);
    batch.push_vehicle_chevron(400.0, 326.0, 0.4, 1.0);
    batch.push_compass_needle(758.0, 446.0, 0.4, 1.0);
    batch.push_map_zoom_controls(758.0, 212.0, 268.0, 1.0);
    batch.push_map_scale_bracket(28.0, 456.0, 96.0, 1.0);
    batch.push_recenter_reticle(400.0, 240.0, 1.0);

    for m in [
        HudManeuver::Straight,
        HudManeuver::SlightLeft,
        HudManeuver::Left,
        HudManeuver::SharpLeft,
        HudManeuver::SlightRight,
        HudManeuver::Right,
        HudManeuver::SharpRight,
        HudManeuver::UTurnLeft,
        HudManeuver::UTurnRight,
        HudManeuver::RoundaboutExit(2),
        HudManeuver::MergeLeft,
        HudManeuver::MergeRight,
        HudManeuver::KeepLeft,
        HudManeuver::KeepRight,
        HudManeuver::Arrive,
        HudManeuver::OffRoute,
    ] {
        batch.push_maneuver_arrow(96.0, 104.0, 36.0, m, [0.376, 0.647, 0.980, 1.0]);
    }
    assert!(batch.vertices().len() > 100);
    assert!(batch.vertices().len() <= MAX_RIBBON_VERTS);
}

#[test]
fn map_label_glyph_budget_preserves_hud_headroom_and_prevents_partial_halo() {
    use crate::msdf::{FontWeight, MsdfAtlas, TextAlign, TextBatcher};

    let atlas = MsdfAtlas::builtin();
    let mut batch = TextBatcher::new(atlas, MAX_TEXT_GLYPHS);
    let shadow = [0.0, 0.0, 0.0, 0.90];
    let fg = [0.85, 0.90, 0.95, 0.90];

    // Simulate a heavy Settings/FM -> Maps crossfade where prior passes already consumed
    // 600 glyphs (3_600 verts) of the shared per-frame vbo_text_cursor, followed by 32 dense
    // 22-character OSM street labels.
    let prior_vbo_verts = 600 * 6;
    let mut labels_emitted = 0usize;
    for i in 0..32 {
        let label = format!("W Washington Ave #{i:02}");
        let used_glyphs = (prior_vbo_verts + batch.vertices().len()) / 6;
        if !map_label_fits_glyph_budget(used_glyphs, &label, 5) {
            continue;
        }
        let before_verts = batch.vertices().len();
        for &(ox, oy) in &[(-1.2, -1.0), (1.2, -1.0), (-1.2, 1.3), (1.3, 1.3)] {
            batch.push_truncated(
                &label,
                220.0,
                200.0 + ox,
                200.0 + oy,
                FontWeight::Regular,
                18.0,
                TextAlign::Center,
                shadow,
            );
        }
        batch.push_truncated(
            &label,
            220.0,
            200.0,
            200.0,
            FontWeight::Regular,
            18.0,
            TextAlign::Center,
            fg,
        );
        let added_glyphs = (batch.vertices().len() - before_verts) / 6;
        // Every admitted label MUST emit all 5 passes completely (zero partial halo-only labels!)
        assert_eq!(
            added_glyphs % 5,
            0,
            "label '{label}' was truncated mid-halo (added_glyphs={added_glyphs})"
        );
        assert!(added_glyphs > 0);
        labels_emitted += 1;
    }
    assert!(
        labels_emitted >= 8,
        "should still admit primary labels cleanly"
    );
    assert!(
        labels_emitted < 32,
        "dense 32-label burst must hit reserve guard"
    );

    let total_used_after_maps = (prior_vbo_verts + batch.vertices().len()) / 6;
    assert!(
        MAX_TEXT_GLYPHS - total_used_after_maps >= MAP_HUD_TEXT_GLYPH_RESERVE,
        "HUD glyph reserve breached: remaining={} < {}",
        MAX_TEXT_GLYPHS - total_used_after_maps,
        MAP_HUD_TEXT_GLYPH_RESERVE
    );

    // Verify full TBT maneuver + ETA + scale bar + Top Bar + SSP 6-digit Confirm Overlay text
    // fits completely inside the preserved HUD reserve with zero dropped glyphs!
    let hud_before = batch.vertices().len();
    for hud_line in [
        "500 ft",
        "E Washington Ave",
        "4 min · 1.2 mi",
        "0.2 mi",
        "10:14",
        "Pair iPhone?",
        "482  913",
        "Cancel",
        "Pair",
    ] {
        batch.push_text(
            hud_line,
            400.0,
            200.0,
            FontWeight::Medium,
            24.0,
            TextAlign::Center,
            fg,
        );
    }
    let hud_glyphs = (batch.vertices().len() - hud_before) / 6;
    assert!(hud_glyphs < MAP_HUD_TEXT_GLYPH_RESERVE);
    assert!((prior_vbo_verts + batch.vertices().len()) / 6 <= MAX_TEXT_GLYPHS);
}

#[test]
fn issue_43_pure_black_frame0_predicate_respects_reverse_confirm_volume_and_carplay() {
    let mut f = KodoFrameState {
        wake: 0.0,
        rev_w: 0.0,
        cp_w: 0.0,
        vol_alpha: 0.0,
        confirm_w: 0.0,
        confirm_active: None,
        ..KodoFrameState::default()
    };
    assert!(
        is_pure_black_frame(&f),
        "cold-boot Frame 0 (wake=0, no overlays/Reverse/CarPlay) must hit zero-shader fast path"
    );

    // FMVSS 111 Reverse ALWAYS bypasses zero-shader pure-black fast path!
    f.rev_w = 1.0;
    assert!(!is_pure_black_frame(&f));
    f.rev_w = 0.0;

    // Wake spark (>0.001), CarPlay (>0.001), Volume (>0.015), or active Confirm must NOT bypass
    f.wake = 0.01;
    assert!(!is_pure_black_frame(&f));
    f.wake = 0.0;

    f.cp_w = 0.05;
    assert!(!is_pure_black_frame(&f));
    f.cp_w = 0.0;

    f.vol_alpha = 0.5;
    assert!(!is_pure_black_frame(&f));
    f.vol_alpha = 0.0;

    f.confirm_w = 0.5;
    f.confirm_active = Some(crate::state::ConfirmKind::RebootToStock);
    assert!(!is_pure_black_frame(&f));
    // Inactive confirm (confirm_active == None) does not keep screen lit
    f.confirm_active = None;
    assert!(is_pure_black_frame(&f));

    // #55: First-boot USB notice has alpha 0.90*wake_text (== 0.0 when wake==0), so cold-boot
    // Frame 0 still keeps its <=150 ms zero-shader pure-black fast path on Boot #1!
    f.first_boot_notice_visible = true;
    assert!(is_pure_black_frame(&f));
    f.first_boot_notice_visible = false;

    // #55: Active Step-3 lifecycle op screen MUST bypass pure-black fast path so progress/failed draws!
    f.lifecycle_op_visible = crate::state::LifecycleOpState::InProgress {
        op: crate::state::LifecycleOpKind::Uninstall,
        progress_pct: None,
    };
    assert!(!is_pure_black_frame(&f));
    f.lifecycle_op_visible = crate::state::LifecycleOpState::Complete {
        op: crate::state::LifecycleOpKind::Uninstall,
    };
    assert!(!is_pure_black_frame(&f));
    f.lifecycle_op_visible = crate::state::LifecycleOpState::Failed {
        op: crate::state::LifecycleOpKind::Uninstall,
        reason: Some(crate::state::InterlockBlockReason::VehicleMoving),
        detail: crate::state::StackStr::new(),
    };
    assert!(!is_pure_black_frame(&f));
    f.lifecycle_op_visible = crate::state::LifecycleOpState::Idle;
    assert!(is_pure_black_frame(&f));
}

#[test]
fn issue_43_worst_case_shared_vbo_crossfade_maps_and_confirm_zero_alloc() {
    use crate::msdf::{FontWeight, MsdfAtlas, TextAlign, TextBatcher};

    let atlas = MsdfAtlas::builtin();
    let mut ribbons = RibbonBatcher::new(MAX_RIBBON_VERTS);
    let mut text = TextBatcher::new(atlas, MAX_TEXT_GLYPHS);
    let rib_ptr_before = ribbons.vertices().as_ptr();
    let txt_ptr_before = text.vertices().as_ptr();

    // Worst-case simultaneous crossfade: Home horizon + CarPlay carrier arcs + FM silk wave +
    // Maps polygon burst + Volume filament + Confirm Overlay separator + 32x 5-pass OSM labels.
    ribbons.push_home_horizon(0.5, 0.5, [0.22, 0.56, 0.42], 0.3, 0.6, 1.0, 1.0);
    ribbons.push_carplay_carrier_arcs([0.22, 0.56, 0.42], 1.2, 1.0, 1.0);
    ribbons.push_woven_silk_wave(266.0, 400.0, 0.8, 1.2, [0.5, 0.7, 0.9], 0.2, 1.0);
    let poly = [(40.0, 40.0), (260.0, 50.0), (240.0, 220.0), (60.0, 210.0)];
    for _ in 0..80 {
        ribbons.push_filled_polygon(&poly, [0.016, 0.043, 0.082, 1.0]);
        ribbons.push_map_polyline(&poly, 4.0, None, [0.35, 0.48, 0.62, 1.0], true);
    }
    let mut vol_f = KodoFrameState {
        vol_phase: crate::state::VolHudPhase::Shown,
        vol_anim_t: 1.0,
        vol_alpha: 1.0,
        vol_norm: 0.75,
        vol_remembered_norm: 0.75,
        vol_energy: 0.8,
        vol_wave_pulse: 0.6,
        ..KodoFrameState::default()
    };
    let vol_m = crate::renderer::geometry::concept7_motion(vol_f.vol_phase, vol_f.vol_anim_t, 1.0);
    ribbons.push_volume_crescent(&vol_f, &vol_m);
    ribbons.push_volume_stream_icon(&vol_f, &vol_m);
    vol_f.vol_pearl_w = 1.0;
    ribbons.push_volume_crescent(&vol_f, &vol_m);
    ribbons.push_volume_stream_icon(&vol_f, &vol_m);
    ribbons.push_tapered_h_beam(
        400.0,
        388.0,
        140.0,
        1.0,
        3.0,
        1.0,
        [0.38, 0.65, 0.98, 0.9],
        32,
    );

    assert!(ribbons.vertices().len() <= MAX_RIBBON_VERTS);
    assert_eq!(
        ribbons.vertices().as_ptr(),
        rib_ptr_before,
        "RibbonBatcher must never heap-reallocate under worst-case crossfade burst"
    );

    // Simulate 750 prior crossfade glyphs + 32x 5-pass OSM street labels + full Confirm + HUD
    let prior_verts = 750 * 6;
    let shadow = [0.0, 0.0, 0.0, 0.9];
    let fg = [0.92, 0.95, 0.98, 0.95];
    for i in 0..32 {
        let label = format!("E Washington Ave #{i:02}");
        let used = (prior_verts + text.vertices().len()) / 6;
        if !map_label_fits_glyph_budget(used, &label, 5) {
            continue;
        }
        let before = text.vertices().len();
        for &(ox, oy) in &[(-1.2, -1.0), (1.2, -1.0), (-1.2, 1.3), (1.3, 1.3)] {
            text.push_truncated(
                &label,
                220.0,
                200.0 + ox,
                200.0 + oy,
                FontWeight::Regular,
                18.0,
                TextAlign::Center,
                shadow,
            );
        }
        text.push_truncated(
            &label,
            220.0,
            200.0,
            200.0,
            FontWeight::Regular,
            18.0,
            TextAlign::Center,
            fg,
        );
        assert_eq!((text.vertices().len() - before) / 6 % 5, 0);
    }
    let used_after_maps = (prior_verts + text.vertices().len()) / 6;
    assert!(MAX_TEXT_GLYPHS - used_after_maps >= MAP_HUD_TEXT_GLYPH_RESERVE);

    // Confirm Overlay + Top Bar + Volume + TBT still fit inside reserved headroom with 0 reallocs!
    for s in [
        "12:34",
        "Pair iPhone?",
        "482  913",
        "Cancel",
        "Pair",
        "500 ft",
        "S Blair St",
        "Muted",
    ] {
        text.push_text(
            s,
            400.0,
            240.0,
            FontWeight::Medium,
            24.0,
            TextAlign::Center,
            fg,
        );
    }
    assert!((prior_verts + text.vertices().len()) / 6 <= MAX_TEXT_GLYPHS);
    assert_eq!(
        text.vertices().as_ptr(),
        txt_ptr_before,
        "TextBatcher must never heap-reallocate under worst-case crossfade burst"
    );
}

#[test]
fn issue_55_tn_lvds_inhibited_settings_row_avoids_double_dimming() {
    use crate::renderer::settings::{inhibited_row_alpha, settings_row_alphas};

    // Real 7-inch Mazda backlit TN-LVDS floor: 0.62 Night -> 0.72 Day
    assert!((inhibited_row_alpha(0.0) - 0.62).abs() < 1e-5);
    assert!((inhibited_row_alpha(1.0) - 0.72).abs() < 1e-5);

    // While browsing top tabs (in_rail = true), inhibited rows MUST stay at 0.62 / 0.72
    // without multiplying by valley_dim (0.76 / 0.86) or row_dim (0.80 / 0.90)!
    for (day_w, expected) in [(0.0f32, 0.62f32), (1.0f32, 0.72f32)] {
        let (ra_rail, la_rail) = settings_row_alphas(true, false, false, true, 0.0, 1.0, day_w);
        assert!((ra_rail - expected).abs() < 1e-5);
        assert!((la_rail - expected).abs() < 1e-5);

        let (ra_pane_unfoc, la_pane_unfoc) =
            settings_row_alphas(false, false, false, true, 0.0, 1.0, day_w);
        assert!((ra_pane_unfoc - expected).abs() < 1e-5);
        assert!((la_pane_unfoc - expected).abs() < 1e-5);

        let (ra_pane_foc, la_pane_foc) =
            settings_row_alphas(false, true, false, true, 0.0, 1.0, day_w);
        assert!((ra_pane_foc - expected).abs() < 1e-5);
        assert!((la_pane_foc - expected).abs() < 1e-5);

        // Active rows stay distinctly brighter than inhibited rows (1.0 focused, 0.76..0.90 unfocused)
        let (active_foc, _) = settings_row_alphas(false, true, false, false, 0.0, 1.0, day_w);
        let (active_rail, _) = settings_row_alphas(true, false, false, false, 0.0, 1.0, day_w);
        assert!(active_foc > ra_pane_foc + 0.25);
        assert!(active_rail > ra_rail + 0.12);
    }
}

#[test]
fn drive3_reverse_renderer_fade_scrim_and_warmup_suppression() {
    // 1. Warm-up grace (<= 1.5 s): pure obsidian, NO "Camera Signal Unavailable" banner!
    let warmup_f = KodoFrameState {
        rev_w: 1.0,
        camera_signal_live: false,
        camera_warming_up: true,
        reverse_video_alpha: 0.0,
        reverse_signal_unavailable: false,
        ..KodoFrameState::default()
    };
    assert_eq!(
        reverse_visual_mode(&warmup_f),
        ReverseVisualMode::WarmingUpBlack
    );

    // 2. Locked but alpha == 0.0 (t = 0 ms frame before first fade step): still pure obsidian (no flash!)
    let lock_t0 = KodoFrameState {
        rev_w: 1.0,
        camera_signal_live: true,
        camera_warming_up: false,
        reverse_video_alpha: 0.0,
        reverse_signal_unavailable: false,
        ..KodoFrameState::default()
    };
    assert_eq!(
        reverse_visual_mode(&lock_t0),
        ReverseVisualMode::WarmingUpBlack
    );

    // 3. Mid-fade (0.0 < alpha < 1.0): live video blended via (1 - alpha) obsidian veil
    let mid_fade = KodoFrameState {
        rev_w: 1.0,
        camera_signal_live: true,
        camera_warming_up: false,
        reverse_video_alpha: 0.65,
        reverse_signal_unavailable: false,
        ..KodoFrameState::default()
    };
    assert_eq!(
        reverse_visual_mode(&mid_fade),
        ReverseVisualMode::LiveVideo { alpha: 0.65 }
    );

    // 4. Settled locked (alpha == 1.0): live video with zero extra veil
    let settled = KodoFrameState {
        rev_w: 1.0,
        camera_signal_live: true,
        camera_warming_up: false,
        reverse_video_alpha: 1.0,
        reverse_signal_unavailable: false,
        ..KodoFrameState::default()
    };
    assert_eq!(
        reverse_visual_mode(&settled),
        ReverseVisualMode::LiveVideo { alpha: 1.0 }
    );

    // 5. Fail-safe unavailable (> 1.5 s timeout or capture absent): pure black + calm direct warning
    let unavail = KodoFrameState {
        rev_w: 1.0,
        camera_signal_live: false,
        camera_warming_up: false,
        reverse_video_alpha: 0.0,
        reverse_signal_unavailable: true,
        ..KodoFrameState::default()
    };
    assert_eq!(
        reverse_visual_mode(&unavail),
        ReverseVisualMode::SignalUnavailable
    );
}

// ---------------------------------------------------------------------------
// Drive #4: Locked 60.0 fps Glass Native Home & Reverse (Red-to-Green TDD)
// ---------------------------------------------------------------------------

mod mock_gl {
    use core::ffi::{c_char, c_void};
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

    use crate::renderer::gl::*;

    pub static LOCK: Mutex<()> = Mutex::new(());
    static NEXT_ID: AtomicU32 = AtomicU32::new(1);
    static GL_MODE: AtomicUsize = AtomicUsize::new(0);

    pub static BUFFER_DATA_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static BUFFER_DATA_BYTES: AtomicUsize = AtomicUsize::new(0);
    pub static BUFFER_SUB_DATA_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static BUFFER_SUB_DATA_BYTES: AtomicUsize = AtomicUsize::new(0);
    pub static DRAW_ARRAYS_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static TEX_IMAGE_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static TEX_SUB_IMAGE_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_TEX_INTERNAL_FMT: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_TEX_FMT: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_TEX_TYPE: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_TEX_W: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_TEX_H: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_UPLOAD_TEX_ID: AtomicU32 = AtomicU32::new(0);
    pub static LAST_UNPACK_ALIGN: AtomicUsize = AtomicUsize::new(0);

    static BOUND_ARRAY_VBO: AtomicU32 = AtomicU32::new(0);
    static ACTIVE_TEX_UNIT: AtomicU32 = AtomicU32::new(0);
    static BOUND_TEX_2D: [AtomicU32; 4] = [
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
    ];
    pub static SUB_DATA_LOG: Mutex<Vec<(GLuint, GLintptr)>> = Mutex::new(Vec::new());

    pub fn bound_tex_2d(unit: usize) -> GLuint {
        BOUND_TEX_2D[unit].load(Ordering::SeqCst)
    }

    pub fn take_sub_data_log() -> Vec<(GLuint, GLintptr)> {
        let mut log = SUB_DATA_LOG.lock().unwrap_or_else(|e| e.into_inner());
        core::mem::take(&mut *log)
    }

    pub const MODE_GLES2_GC2000: usize = 0;
    #[allow(dead_code)]
    pub const MODE_DESKTOP_GL21: usize = 1;
    #[allow(dead_code)]
    pub const MODE_GLES2_NO_BGRA: usize = 2;

    pub fn reset_counters() {
        BUFFER_DATA_CALLS.store(0, Ordering::SeqCst);
        BUFFER_DATA_BYTES.store(0, Ordering::SeqCst);
        BUFFER_SUB_DATA_CALLS.store(0, Ordering::SeqCst);
        BUFFER_SUB_DATA_BYTES.store(0, Ordering::SeqCst);
        DRAW_ARRAYS_CALLS.store(0, Ordering::SeqCst);
        TEX_IMAGE_CALLS.store(0, Ordering::SeqCst);
        TEX_SUB_IMAGE_CALLS.store(0, Ordering::SeqCst);
        LAST_TEX_INTERNAL_FMT.store(0, Ordering::SeqCst);
        LAST_TEX_FMT.store(0, Ordering::SeqCst);
        LAST_TEX_TYPE.store(0, Ordering::SeqCst);
        LAST_TEX_W.store(0, Ordering::SeqCst);
        LAST_TEX_H.store(0, Ordering::SeqCst);
        LAST_UPLOAD_TEX_ID.store(0, Ordering::SeqCst);
        LAST_UNPACK_ALIGN.store(0, Ordering::SeqCst);
        SUB_DATA_LOG
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clear();
    }

    fn alloc_id() -> GLuint {
        NEXT_ID.fetch_add(1, Ordering::Relaxed)
    }

    unsafe extern "C" fn mock_active_texture(tex: GLenum) {
        let unit = tex.saturating_sub(GL_TEXTURE0);
        ACTIVE_TEX_UNIT.store(unit, Ordering::SeqCst);
    }
    unsafe extern "C" fn mock_attach_shader(_: GLuint, _: GLuint) {}
    unsafe extern "C" fn mock_bind_attrib_location(_: GLuint, _: GLuint, _: *const GLchar) {}
    unsafe extern "C" fn mock_bind_buffer(target: GLenum, vbo: GLuint) {
        if target == GL_ARRAY_BUFFER {
            BOUND_ARRAY_VBO.store(vbo, Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_bind_framebuffer(_: GLenum, _: GLuint) {}
    unsafe extern "C" fn mock_bind_texture(target: GLenum, tex: GLuint) {
        if target == GL_TEXTURE_2D {
            let unit = ACTIVE_TEX_UNIT.load(Ordering::SeqCst) as usize;
            if unit < BOUND_TEX_2D.len() {
                BOUND_TEX_2D[unit].store(tex, Ordering::SeqCst);
            }
        }
    }
    unsafe extern "C" fn mock_blend_func(_: GLenum, _: GLenum) {}
    unsafe extern "C" fn mock_buffer_data(
        _: GLenum,
        size: GLsizeiptr,
        _: *const c_void,
        _: GLenum,
    ) {
        BUFFER_DATA_CALLS.fetch_add(1, Ordering::SeqCst);
        if size > 0 {
            BUFFER_DATA_BYTES.fetch_add(size as usize, Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_buffer_sub_data(
        _: GLenum,
        offset: GLintptr,
        size: GLsizeiptr,
        _: *const c_void,
    ) {
        BUFFER_SUB_DATA_CALLS.fetch_add(1, Ordering::SeqCst);
        if size > 0 {
            BUFFER_SUB_DATA_BYTES.fetch_add(size as usize, Ordering::SeqCst);
        }
        let vbo = BOUND_ARRAY_VBO.load(Ordering::SeqCst);
        SUB_DATA_LOG
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push((vbo, offset));
    }
    unsafe extern "C" fn mock_check_framebuffer_status(_: GLenum) -> GLenum {
        GL_FRAMEBUFFER_COMPLETE
    }
    unsafe extern "C" fn mock_clear(_: GLbitfield) {}
    unsafe extern "C" fn mock_clear_color(_: GLfloat, _: GLfloat, _: GLfloat, _: GLfloat) {}
    unsafe extern "C" fn mock_compile_shader(_: GLuint) {}
    unsafe extern "C" fn mock_create_program() -> GLuint {
        alloc_id()
    }
    unsafe extern "C" fn mock_create_shader(_: GLenum) -> GLuint {
        alloc_id()
    }
    unsafe extern "C" fn mock_delete_handles(_: GLsizei, _: *const GLuint) {}
    unsafe extern "C" fn mock_delete_handle(_: GLuint) {}
    unsafe extern "C" fn mock_disable(_: GLenum) {}
    unsafe extern "C" fn mock_disable_vaa(_: GLuint) {}
    unsafe extern "C" fn mock_draw_arrays(_: GLenum, _: GLint, _: GLsizei) {
        DRAW_ARRAYS_CALLS.fetch_add(1, Ordering::SeqCst);
    }
    unsafe extern "C" fn mock_enable(_: GLenum) {}
    unsafe extern "C" fn mock_enable_vaa(_: GLuint) {}
    unsafe extern "C" fn mock_finish() {}
    unsafe extern "C" fn mock_fb_tex_2d(_: GLenum, _: GLenum, _: GLenum, _: GLuint, _: GLint) {}
    unsafe extern "C" fn mock_gen_handles(n: GLsizei, out: *mut GLuint) {
        for i in 0..(n.max(0) as usize) {
            unsafe {
                *out.add(i) = alloc_id();
            }
        }
    }
    unsafe extern "C" fn mock_get_attrib_location(_: GLuint, _: *const GLchar) -> GLint {
        0
    }
    unsafe extern "C" fn mock_get_error() -> GLenum {
        0
    }
    unsafe extern "C" fn mock_get_integer_v(_: GLenum, out: *mut GLint) {
        unsafe {
            *out = 0;
        }
    }
    unsafe extern "C" fn mock_get_info_log(
        _: GLuint,
        _: GLsizei,
        len: *mut GLsizei,
        _: *mut GLchar,
    ) {
        if !len.is_null() {
            unsafe {
                *len = 0;
            }
        }
    }
    unsafe extern "C" fn mock_get_iv(_: GLuint, pname: GLenum, out: *mut GLint) {
        let val = if pname == GL_COMPILE_STATUS || pname == GL_LINK_STATUS {
            1
        } else {
            0
        };
        unsafe {
            *out = val;
        }
    }
    unsafe extern "C" fn mock_get_string(name: GLenum) -> *const u8 {
        let mode = GL_MODE.load(Ordering::SeqCst);
        match (name, mode) {
            (GL_VERSION, MODE_DESKTOP_GL21) => c"2.1 Metal - 88".as_ptr().cast::<u8>(),
            (GL_VERSION, _) => c"OpenGL ES 2.0 Mesa 24.0.9".as_ptr().cast::<u8>(),
            (GL_RENDERER, MODE_DESKTOP_GL21) => c"Apple M2".as_ptr().cast::<u8>(),
            (GL_RENDERER, _) => c"Vivante GC2000 rev 5108".as_ptr().cast::<u8>(),
            (GL_EXTENSIONS, MODE_GLES2_GC2000) => {
                c"GL_OES_EGL_image_external GL_EXT_texture_format_BGRA8888"
                    .as_ptr()
                    .cast::<u8>()
            }
            (GL_EXTENSIONS, MODE_GLES2_NO_BGRA) => {
                c"GL_OES_EGL_image_external".as_ptr().cast::<u8>()
            }
            _ => c"".as_ptr().cast::<u8>(),
        }
    }
    pub static URIPPLE_1F_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static URIPPLE_4F_CALLS: AtomicUsize = AtomicUsize::new(0);
    const LOC_URIPPLE: GLint = 11;

    unsafe extern "C" fn mock_get_uniform_location(_: GLuint, name: *const GLchar) -> GLint {
        if !name.is_null() {
            let s = unsafe { std::ffi::CStr::from_ptr(name) }.to_bytes();
            if s == b"uRipple" {
                return LOC_URIPPLE;
            }
        }
        0
    }
    unsafe extern "C" fn mock_link_program(_: GLuint) {}
    unsafe extern "C" fn mock_pixel_store_i(pname: GLenum, param: GLint) {
        if pname == GL_UNPACK_ALIGNMENT {
            LAST_UNPACK_ALIGN.store(param.max(0) as usize, Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_read_pixels(
        _: GLint,
        _: GLint,
        _: GLsizei,
        _: GLsizei,
        _: GLenum,
        _: GLenum,
        _: *mut c_void,
    ) {
    }
    pub static SCISSOR_CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_SCISSOR_X: AtomicUsize = AtomicUsize::new(0);
    pub static LAST_SCISSOR_W: AtomicUsize = AtomicUsize::new(0);
    unsafe extern "C" fn mock_scissor(x: GLint, _y: GLint, width: GLsizei, _height: GLsizei) {
        SCISSOR_CALLS.fetch_add(1, Ordering::SeqCst);
        LAST_SCISSOR_X.store(x.max(0) as usize, Ordering::SeqCst);
        LAST_SCISSOR_W.store(width.max(0) as usize, Ordering::SeqCst);
    }
    unsafe extern "C" fn mock_shader_source(
        _: GLuint,
        _: GLsizei,
        _: *const *const c_char,
        _: *const GLint,
    ) {
    }
    unsafe extern "C" fn mock_tex_image_2d(
        _: GLenum,
        _: GLint,
        internalformat: GLint,
        width: GLsizei,
        height: GLsizei,
        _: GLint,
        format: GLenum,
        ty: GLenum,
        _: *const c_void,
    ) {
        TEX_IMAGE_CALLS.fetch_add(1, Ordering::SeqCst);
        LAST_TEX_INTERNAL_FMT.store(internalformat as usize, Ordering::SeqCst);
        LAST_TEX_FMT.store(format as usize, Ordering::SeqCst);
        LAST_TEX_TYPE.store(ty as usize, Ordering::SeqCst);
        LAST_TEX_W.store(width.max(0) as usize, Ordering::SeqCst);
        LAST_TEX_H.store(height.max(0) as usize, Ordering::SeqCst);
        let unit = ACTIVE_TEX_UNIT.load(Ordering::SeqCst) as usize;
        if unit < BOUND_TEX_2D.len() {
            LAST_UPLOAD_TEX_ID.store(BOUND_TEX_2D[unit].load(Ordering::SeqCst), Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_tex_parameter_i(_: GLenum, _: GLenum, _: GLint) {}
    unsafe extern "C" fn mock_tex_sub_image_2d(
        _: GLenum,
        _: GLint,
        _: GLint,
        _: GLint,
        width: GLsizei,
        height: GLsizei,
        format: GLenum,
        ty: GLenum,
        _: *const c_void,
    ) {
        TEX_SUB_IMAGE_CALLS.fetch_add(1, Ordering::SeqCst);
        LAST_TEX_FMT.store(format as usize, Ordering::SeqCst);
        LAST_TEX_TYPE.store(ty as usize, Ordering::SeqCst);
        LAST_TEX_W.store(width.max(0) as usize, Ordering::SeqCst);
        LAST_TEX_H.store(height.max(0) as usize, Ordering::SeqCst);
        let unit = ACTIVE_TEX_UNIT.load(Ordering::SeqCst) as usize;
        if unit < BOUND_TEX_2D.len() {
            LAST_UPLOAD_TEX_ID.store(BOUND_TEX_2D[unit].load(Ordering::SeqCst), Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_uniform_1f(loc: GLint, _: GLfloat) {
        if loc == LOC_URIPPLE {
            URIPPLE_1F_CALLS.fetch_add(1, Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_uniform_1i(_: GLint, _: GLint) {}
    unsafe extern "C" fn mock_uniform_2f(_: GLint, _: GLfloat, _: GLfloat) {}
    unsafe extern "C" fn mock_uniform_3f(_: GLint, _: GLfloat, _: GLfloat, _: GLfloat) {}
    unsafe extern "C" fn mock_uniform_4f(
        loc: GLint,
        _: GLfloat,
        _: GLfloat,
        _: GLfloat,
        _: GLfloat,
    ) {
        if loc == LOC_URIPPLE {
            URIPPLE_4F_CALLS.fetch_add(1, Ordering::SeqCst);
        }
    }
    unsafe extern "C" fn mock_uniform_matrix_4fv(
        _: GLint,
        _: GLsizei,
        _: GLboolean,
        _: *const GLfloat,
    ) {
    }
    unsafe extern "C" fn mock_use_program(_: GLuint) {}
    unsafe extern "C" fn mock_vertex_attrib_pointer(
        _: GLuint,
        _: GLint,
        _: GLenum,
        _: GLboolean,
        _: GLsizei,
        _: *const c_void,
    ) {
    }
    unsafe extern "C" fn mock_viewport(_: GLint, _: GLint, _: GLsizei, _: GLsizei) {}

    pub fn make_gl(mode: usize) -> Gl {
        GL_MODE.store(mode, Ordering::SeqCst);
        Gl::load_with(|name| match name {
            "glActiveTexture" => mock_active_texture as *const c_void,
            "glAttachShader" => mock_attach_shader as *const c_void,
            "glBindAttribLocation" => mock_bind_attrib_location as *const c_void,
            "glBindBuffer" => mock_bind_buffer as *const c_void,
            "glBindFramebuffer" => mock_bind_framebuffer as *const c_void,
            "glBindTexture" => mock_bind_texture as *const c_void,
            "glBlendFunc" => mock_blend_func as *const c_void,
            "glBufferData" => mock_buffer_data as *const c_void,
            "glBufferSubData" => mock_buffer_sub_data as *const c_void,
            "glCheckFramebufferStatus" => mock_check_framebuffer_status as *const c_void,
            "glClear" => mock_clear as *const c_void,
            "glClearColor" => mock_clear_color as *const c_void,
            "glCompileShader" => mock_compile_shader as *const c_void,
            "glCreateProgram" => mock_create_program as *const c_void,
            "glCreateShader" => mock_create_shader as *const c_void,
            "glDeleteBuffers" => mock_delete_handles as *const c_void,
            "glDeleteFramebuffers" => mock_delete_handles as *const c_void,
            "glDeleteProgram" => mock_delete_handle as *const c_void,
            "glDeleteShader" => mock_delete_handle as *const c_void,
            "glDeleteTextures" => mock_delete_handles as *const c_void,
            "glDisable" => mock_disable as *const c_void,
            "glDisableVertexAttribArray" => mock_disable_vaa as *const c_void,
            "glDrawArrays" => mock_draw_arrays as *const c_void,
            "glEnable" => mock_enable as *const c_void,
            "glEnableVertexAttribArray" => mock_enable_vaa as *const c_void,
            "glFinish" => mock_finish as *const c_void,
            "glFramebufferTexture2D" => mock_fb_tex_2d as *const c_void,
            "glGenBuffers" => mock_gen_handles as *const c_void,
            "glGenFramebuffers" => mock_gen_handles as *const c_void,
            "glGenTextures" => mock_gen_handles as *const c_void,
            "glGetAttribLocation" => mock_get_attrib_location as *const c_void,
            "glGetError" => mock_get_error as *const c_void,
            "glGetIntegerv" => mock_get_integer_v as *const c_void,
            "glGetProgramInfoLog" => mock_get_info_log as *const c_void,
            "glGetProgramiv" => mock_get_iv as *const c_void,
            "glGetShaderInfoLog" => mock_get_info_log as *const c_void,
            "glGetShaderiv" => mock_get_iv as *const c_void,
            "glGetString" => mock_get_string as *const c_void,
            "glGetUniformLocation" => mock_get_uniform_location as *const c_void,
            "glLinkProgram" => mock_link_program as *const c_void,
            "glPixelStorei" => mock_pixel_store_i as *const c_void,
            "glReadPixels" => mock_read_pixels as *const c_void,
            "glScissor" => mock_scissor as *const c_void,
            "glShaderSource" => mock_shader_source as *const c_void,
            "glTexImage2D" => mock_tex_image_2d as *const c_void,
            "glTexParameteri" => mock_tex_parameter_i as *const c_void,
            "glTexSubImage2D" => mock_tex_sub_image_2d as *const c_void,
            "glUniform1f" => mock_uniform_1f as *const c_void,
            "glUniform1i" => mock_uniform_1i as *const c_void,
            "glUniform2f" => mock_uniform_2f as *const c_void,
            "glUniform3f" => mock_uniform_3f as *const c_void,
            "glUniform4f" => mock_uniform_4f as *const c_void,
            "glUniformMatrix4fv" => mock_uniform_matrix_4fv as *const c_void,
            "glUseProgram" => mock_use_program as *const c_void,
            "glVertexAttribPointer" => mock_vertex_attrib_pointer as *const c_void,
            "glViewport" => mock_viewport as *const c_void,
            other => panic!("unexpected GL symbol requested by KodoRenderer: {other}"),
        })
        .expect("mock GL loader must succeed")
    }
}

fn triangle_pixel_area(verts: &[RibbonVertex]) -> f32 {
    verts
        .as_chunks::<3>()
        .0
        .iter()
        .map(|tri| {
            let ax = tri[1].x - tri[0].x;
            let ay = tri[1].y - tri[0].y;
            let bx = tri[2].x - tri[0].x;
            let by = tri[2].y - tri[0].y;
            0.5 * (ax * by - ay * bx).abs()
        })
        .sum()
}

#[test]
fn drive4_home_fast_scroll_zero_per_frame_vbo_orphaning() {
    use std::sync::atomic::Ordering;

    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // Wake cleanly to settled Home and warm up all lazy GPU resources.
    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }
    for _ in 0..4 {
        renderer.render_frame(&engine, 0);
    }

    // Drive #3 regression check: 120 consecutive 60 Hz frames of rapid Commander knob scrolling
    // across Home stops 0 -> 1 -> 2 -> 3 -> 2 -> 1 -> 0 MUST perform ZERO glBufferData VBO
    // orphaning/GEM reallocations (previously orphaned 2.68 MiB every single frame = 161 MiB/s!).
    mock_gl::reset_counters();
    let detents: [(usize, i8); 8] = [
        (5, 1),
        (16, 1),
        (27, 1),
        (45, -1),
        (56, -1),
        (67, -1),
        (85, 1),
        (96, 1),
    ];
    for frame in 0..120usize {
        for &(at, delta) in &detents {
            if frame == at {
                engine.handle_input(KodoInput::CommanderRotate(delta), now);
            }
        }
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }

    let buf_data_calls = mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst);
    let buf_data_bytes = mock_gl::BUFFER_DATA_BYTES.load(Ordering::SeqCst);
    let sub_data_calls = mock_gl::BUFFER_SUB_DATA_CALLS.load(Ordering::SeqCst);
    assert_eq!(
        buf_data_calls, 0,
        "steady-state fast Home scroll must not call glBufferData/orphan VBOs every frame \
         (got {buf_data_calls} calls / {buf_data_bytes} bytes in 120 frames)"
    );
    assert_eq!(buf_data_bytes, 0);
    assert!(
        sub_data_calls >= 240,
        "expected steady glBufferSubData uploads"
    );
}

#[test]
fn drive4_home_mid_scroll_vertex_and_fillrate_budget() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }

    // Sweep fast across all 4 Home stops (CarPlay -> FM -> Maps -> Settings -> CarPlay) and
    // measure peak per-frame ribbon vertex count emitted on Home mid-scroll (worst-case FM<->Maps).
    let mut max_home_ribbon_verts = 0usize;
    for (idx, &delta) in [1i8, 1, 1, -1, -1, -1].iter().enumerate() {
        engine.handle_input(KodoInput::CommanderRotate(delta), now);
        for _ in 0..24 {
            now += dt as f64;
            engine.step(dt, now);
            renderer.render_frame(&engine, 0);
            let rv = renderer.last_stats().ribbon_verts;
            if rv > max_home_ribbon_verts {
                max_home_ribbon_verts = rv;
            }
        }
        let _ = idx;
    }
    assert!(
        max_home_ribbon_verts <= 3_850,
        "worst-case Home fast-scroll emitted {max_home_ribbon_verts} ribbon verts (budget <= 3850 \
         for Vivante GC2000 60.0 fps; Drive #3 peaked near 6000+ verts during FM<->Maps)"
    );

    // Verify blended exp() ribbon fillrate budgets for the heaviest Home & Settings primitives.
    let mut batch = RibbonBatcher::new(MAX_RIBBON_VERTS);
    batch.push_woven_silk_wave(266.0, 400.0, 0.72, 1.5, [0.8, 0.9, 1.0], 2.0, 0.85);
    let silk_verts = batch.vertices().len();
    let silk_area = triangle_pixel_area(batch.vertices());
    assert!(
        silk_verts <= 2_400,
        "push_woven_silk_wave emitted {silk_verts} verts (budget <= 2400)"
    );
    assert!(
        silk_area <= 74_000.0,
        "push_woven_silk_wave blended exp() fill area is {silk_area:.0} px (budget <= 74000 px)"
    );

    batch.clear();
    batch.push_home_horizon(0.0, 0.5, [0.22, 0.56, 0.42], 2.0, 0.0, 1.0, 1.0);
    let horiz_verts = batch.vertices().len();
    let horiz_area = triangle_pixel_area(batch.vertices());
    assert!(
        horiz_verts <= 600,
        "push_home_horizon emitted {horiz_verts} verts (budget <= 600)"
    );
    assert!(
        horiz_area <= 46_000.0,
        "push_home_horizon blended exp() fill area is {horiz_area:.0} px (budget <= 46000 px)"
    );

    // Settings row focus Gaussian aura must not rasterize invisible sub-1-LSB outer tails beyond 2.15 sigma.
    batch.clear();
    batch.push_gaussian_aura(400.0, 200.0, 320.0, 38.0, [0.5, 0.7, 0.9, 0.14]);
    let min_y = batch
        .vertices()
        .iter()
        .map(|v| v.y)
        .fold(f32::INFINITY, f32::min);
    let max_y = batch
        .vertices()
        .iter()
        .map(|v| v.y)
        .fold(f32::NEG_INFINITY, f32::max);
    let aura_h = max_y - min_y;
    assert!(
        aura_h <= 168.0,
        "push_gaussian_aura(ry=38) height is {aura_h:.1} px (budget <= 168 px; 2.70 sigma wasted 37% fillrate)"
    );

    // Quarter-res atmospheric mist FBO sized for GC2000 60fps headroom (160x96 = 15,360 px).
    let mist_px = core::hint::black_box(MIST_W * MIST_H);
    assert!(
        mist_px <= 16_000,
        "MIST FBO is {MIST_W}x{MIST_H} = {mist_px} px (budget <= 16000 px)"
    );
}

#[test]
fn drive4_kawase_skips_when_carplay_black_or_static_on_home() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // Reproduce Drive #3 `GREENLIGHT_VIDEO_IPC_STOPPED`: engine returned to Home Stop 0 while
    // `carplay_live = true` (`cp_bg_vis > 0.8`), and renderer's CarPlay texture was reset to 1x1 black!
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::GoScreen(crate::state::Screen::Home), now);
    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.reset_carplay_to_black();
    assert!(
        engine.frame().cp_bg_vis > 0.5,
        "precondition: Home Stop 0 with carplay_live must request CarPlay bokeh underlay"
    );

    for i in 0..10 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert!(
            !renderer.last_stats().kawase_ran,
            "frame {i}: Kawase 4-pass pyramid must NOT run over a 1x1 black placeholder CarPlay texture"
        );
    }

    // Bind a real live external CarPlay surface -> cold `!blur_valid` captures 1-shot bokeh ONCE!
    renderer.set_external_carplay_texture(Some((77, true)));
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(
        renderer.last_stats().kawase_ran,
        "first Home frame after live CarPlay surface binds must capture initial bokeh snapshot"
    );

    // While CarPlay stays static (zero new video frames submitted), subsequent Home frames
    // MUST reuse the frozen bokeh snapshot with ZERO Kawase passes!
    for i in 0..10 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert!(
            !renderer.last_stats().kawase_ran,
            "static frame {i}: Kawase blur must NOT re-run when CarPlay texture has not updated"
        );
    }

    // Even when live hot-screen background CarPlay frames stream at 60 fps while settled on Home,
    // the 28px Gaussian bokeh MUST STAY FROZEN (0 Kawase passes -> locked 60.0 fps on GC2000!).
    for i in 0..20 {
        renderer.set_external_carplay_texture(Some((78 + i, true)));
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert!(
            !renderer.last_stats().kawase_ran,
            "settled_home background frame {i}: Kawase must stay frozen on hot-screen Home!"
        );
    }

    // Day/Night mode change refreshes bokeh vibrancy cleanly once settled on Home.
    engine.handle_input(KodoInput::IlluminationChanged { day_mode: true }, now);
    let mut refreshed_day = false;
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        if renderer.last_stats().kawase_ran {
            refreshed_day = true;
            break;
        }
    }
    assert!(
        refreshed_day,
        "Kawase must refresh bokeh vibrancy when Day/Night illumination changes"
    );
}

#[test]
fn drive4_reverse_zero_vbo_orphaning_in_steady_state() {
    use std::sync::atomic::Ordering;

    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    for _ in 0..15 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }

    mock_gl::reset_counters();
    for i in 0..60 {
        let steer = ((i as f32) * 0.1).sin() * 18.0;
        engine.handle_input(KodoInput::SteeringAngleDeg(steer), now);
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }

    let buf_data_calls = mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst);
    let buf_data_bytes = mock_gl::BUFFER_DATA_BYTES.load(Ordering::SeqCst);
    assert_eq!(
        buf_data_calls, 0,
        "steady-state view=Reverse must perform ZERO glBufferData VBO orphans \
         (got {buf_data_calls} calls / {buf_data_bytes} bytes in 60 frames)"
    );
}

#[test]
fn drive4_bgra_ext_upload_zero_swizzle_and_fallback() {
    use std::sync::atomic::Ordering;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let bgra_frame = vec![0xFF11_2233u32; (SCREEN_W * SCREEN_H) as usize];

    // 1. Vivante GC2000 GLES 2.0 with GL_EXT_texture_format_BGRA8888:
    //    internalformat MUST equal GL_BGRA_EXT (0x80E1), format = GL_BGRA_EXT;
    //    first frame allocates with texImage2D, subsequent frames update via texSubImage2D!
    {
        let mut renderer = KodoRenderer::new(
            mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
            MsdfAtlas::builtin(),
        )
        .expect("GLES2 GC2000 renderer");
        assert!(renderer.gl().is_gles);
        assert!(renderer.gl().has_bgra_ext);
        assert_eq!(
            bgra_upload_formats(true, true),
            Some((GL_BGRA_EXT as GLint, GL_BGRA_EXT))
        );

        mock_gl::reset_counters();
        renderer.upload_reverse_bgra_words(&bgra_frame);
        assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 0);
        assert_eq!(
            mock_gl::LAST_TEX_INTERNAL_FMT.load(Ordering::SeqCst),
            GL_BGRA_EXT as usize
        );
        assert_eq!(
            mock_gl::LAST_TEX_FMT.load(Ordering::SeqCst),
            GL_BGRA_EXT as usize
        );

        // Second frame warms up the second ping-pong tex_reverse slot via texImage2D;
        // third & fourth frames alternate both slots via pure texSubImage2D (0 reallocs, 0 swizzle!)
        renderer.upload_reverse_bgra_words(&bgra_frame);
        assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 2);
        assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 0);
        renderer.upload_reverse_bgra_words(&bgra_frame);
        assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 2);
        assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(
            mock_gl::LAST_TEX_FMT.load(Ordering::SeqCst),
            GL_BGRA_EXT as usize
        );
        assert!(
            renderer.rgba_fallback_scratch.is_empty(),
            "direct GL_BGRA_EXT path must not allocate any RGBA swizzle scratch buffer"
        );

        // Reset back to 1x1 black -> next BGRA upload cleanly re-allocates 800x480 BGRA.
        renderer.reset_reverse_to_black();
        assert_eq!(mock_gl::LAST_TEX_W.load(Ordering::SeqCst), 1);
        assert_eq!(mock_gl::LAST_TEX_H.load(Ordering::SeqCst), 1);
        renderer.upload_reverse_bgra_words(&bgra_frame);
        assert_eq!(
            mock_gl::LAST_TEX_W.load(Ordering::SeqCst),
            SCREEN_W as usize
        );
        assert_eq!(
            mock_gl::LAST_TEX_H.load(Ordering::SeqCst),
            SCREEN_H as usize
        );
    }

    // 2. Desktop OpenGL 2.1 (macOS CGL): internalformat = GL_RGBA, format = GL_BGRA_EXT!
    {
        let mut renderer = KodoRenderer::new(
            mock_gl::make_gl(mock_gl::MODE_DESKTOP_GL21),
            MsdfAtlas::builtin(),
        )
        .expect("Desktop GL 2.1 renderer");
        assert!(!renderer.gl().is_gles);
        assert!(renderer.gl().has_bgra_ext);
        mock_gl::reset_counters();
        renderer.upload_carplay_bgra_words(&bgra_frame);
        assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(
            mock_gl::LAST_TEX_INTERNAL_FMT.load(Ordering::SeqCst),
            GL_RGBA as usize
        );
        assert_eq!(
            mock_gl::LAST_TEX_FMT.load(Ordering::SeqCst),
            GL_BGRA_EXT as usize
        );
    }

    // 3. Fallback GLES 2.0 without GL_EXT_texture_format_BGRA8888: swizzles cleanly to GL_RGBA.
    {
        let mut renderer = KodoRenderer::new(
            mock_gl::make_gl(mock_gl::MODE_GLES2_NO_BGRA),
            MsdfAtlas::builtin(),
        )
        .expect("GLES2 no-BGRA renderer");
        assert!(renderer.gl().is_gles);
        assert!(!renderer.gl().has_bgra_ext);
        mock_gl::reset_counters();
        renderer.upload_reverse_bgra_words(&bgra_frame);
        assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(
            mock_gl::LAST_TEX_INTERNAL_FMT.load(Ordering::SeqCst),
            GL_RGBA as usize
        );
        assert_eq!(
            mock_gl::LAST_TEX_FMT.load(Ordering::SeqCst),
            GL_RGBA as usize
        );
        assert_eq!(
            &renderer.rgba_fallback_scratch[0..4],
            &[0x11, 0x22, 0x33, 0xFF]
        );
    }
}

#[test]
fn drive4_vbo_ring_grows_lazily_on_dense_maps_burst_without_overflow() {
    use std::sync::atomic::Ordering;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let gl = mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000);
    let mut ring = StreamingVboRing::new(
        &gl,
        INIT_PRIMARY_RIBBON_VBO_VERTS,
        INIT_SECONDARY_RIBBON_VBO_VERTS,
        MAX_RIBBON_VERTS,
    );

    // 1. Warm up all 3 ring frames for 2 per-flush slots (primary + secondary), then verify
    //    30 normal Home/Settings frames emit 0 glBufferData AND use DISTINCT VBOs per flush!
    for _ in 0..VBO_RING_LEN {
        ring.begin_frame();
        let (vbo0, first0, take0, grew0) =
            ring.reserve_slice(&gl, 3_200, size_of::<RibbonVertex>());
        let (vbo1, first1, take1, grew1) = ring.reserve_slice(&gl, 400, size_of::<RibbonVertex>());
        assert!(grew0 && grew1, "first frame per slot lazily allocates BO");
        assert_ne!(
            vbo0, vbo1,
            "per-flush VBO ring must never alias within one frame"
        );
        assert_eq!((first0, take0), (0, 3_200));
        assert_eq!((first1, take1), (0, 400));
    }
    mock_gl::reset_counters();
    for _ in 0..30 {
        ring.begin_frame();
        let (vbo0, first0, take0, grew0) =
            ring.reserve_slice(&gl, 3_200, size_of::<RibbonVertex>());
        let (vbo1, first1, take1, grew1) = ring.reserve_slice(&gl, 400, size_of::<RibbonVertex>());
        assert!(!grew0 && !grew1);
        assert_ne!(vbo0, vbo1);
        assert_eq!(first0, 0);
        assert_eq!(take0, 3_200);
        assert_eq!(first1, 0);
        assert_eq!(take1, 400);
        assert_eq!(ring.frame_verts(), 3_600);
    }
    assert_eq!(mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst), 0);

    // 2. Dense Maps burst (12,000 verts > 4,096 primary cap) across 3 frames:
    //    grows each of the 3 slots ONCE to 16,384, then stabilizes at 0 glBufferData forever!
    for _ in 0..VBO_RING_LEN {
        ring.begin_frame();
        let (vbo0, first0, take0, grew0) =
            ring.reserve_slice(&gl, 1_000, size_of::<RibbonVertex>());
        let (vbo1, first1, take1, grew1) =
            ring.reserve_slice(&gl, 12_000, size_of::<RibbonVertex>());
        assert!(!grew0 && grew1);
        assert_ne!(vbo0, vbo1);
        assert_eq!((first0, take0), (0, 1_000));
        assert_eq!((first1, take1), (0, 12_000));
        assert_eq!(ring.frame_verts(), 13_000);
    }
    assert_eq!(
        mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst),
        VBO_RING_LEN
    );

    mock_gl::reset_counters();
    for _ in 0..30 {
        ring.begin_frame();
        let (vbo0, first0, take0, grew0) =
            ring.reserve_slice(&gl, 1_000, size_of::<RibbonVertex>());
        let (vbo1, first1, take1, grew1) =
            ring.reserve_slice(&gl, 12_000, size_of::<RibbonVertex>());
        assert!(!grew0 && !grew1);
        assert_ne!(vbo0, vbo1);
        assert_eq!((first0, take0), (0, 1_000));
        assert_eq!((first1, take1), (0, 12_000));
    }
    assert_eq!(
        mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst),
        0,
        "after lazy growth to 16384 verts, dense Maps bursts must settle back to 0 glBufferData calls"
    );

    // 3. Overflow safety: > MAX_FLUSHES_PER_FRAME flushes in one frame must never panic or corrupt.
    ring.begin_frame();
    for _ in 0..(MAX_FLUSHES_PER_FRAME + 2) {
        let (vbo, first, take, _) = ring.reserve_slice(&gl, 64, size_of::<RibbonVertex>());
        assert_ne!(vbo, 0);
        assert_eq!((first, take), (0, 64));
    }

    unsafe {
        ring.delete(&gl);
    }
}

// ---------------------------------------------------------------------------
// Drive #5: Zero Intra-Frame VBO Aliasing & tex_reverse [2] Ping-Pong (RED->GREEN)
// ---------------------------------------------------------------------------

#[test]
fn drive5_vbo_ring_never_aliases_same_vbo_across_flushes_in_one_frame() {
    use std::sync::atomic::Ordering;

    use crate::state::{KodoInput, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // Wake cleanly to settled Home.
    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }

    // Verify all 3 multi-flush screens (Home, CarPlayStandby, Settings):
    // After 3-frame ring warmup, EVERY glBufferSubData within a single frame MUST target a
    // distinct VBO handle (0 intra-frame BO aliasing -> 0 Mesa etnaviv valid_buffer_range
    // mid-frame etna_flush() stalls!) AND emit 0 glBufferData calls!
    for screen in [Screen::Home, Screen::CarPlayStandby, Screen::Settings] {
        engine.handle_input(KodoInput::GoScreen(screen), now);
        for _ in 0..45 {
            now += dt as f64;
            engine.step(dt, now);
        }
        // Warm up all 3 ring frames for this screen.
        for _ in 0..4 {
            renderer.render_frame(&engine, 0);
        }
        mock_gl::reset_counters();
        for frame in 0..6 {
            now += dt as f64;
            engine.step(dt, now);
            let _ = mock_gl::take_sub_data_log();
            renderer.render_frame(&engine, 0);
            let uploads = mock_gl::take_sub_data_log();
            assert!(
                uploads.len() >= 3,
                "{screen:?} frame {frame}: expected >=3 multi-flush uploads (plane + top bar), got {}",
                uploads.len()
            );
            for i in 0..uploads.len() {
                for j in (i + 1)..uploads.len() {
                    assert_ne!(
                        uploads[i].0, uploads[j].0,
                        "{screen:?} frame {frame}: intra-frame VBO aliasing detected! \
                         flush #{i} and flush #{j} both called glBufferSubData on VBO {} \
                         (causes +5-6 ms mid-frame etna_flush stall on Mesa 24.0.9 etnaviv!)",
                        uploads[i].0
                    );
                }
            }
        }
        assert_eq!(
            mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst),
            0,
            "{screen:?}: steady-state multi-flush rendering must perform 0 glBufferData calls"
        );
    }
}

#[test]
fn drive5_tex_reverse_ping_pongs_across_consecutive_uploads_and_draws() {
    use std::sync::atomic::Ordering;

    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    for _ in 0..12 {
        now += dt as f64;
        engine.step(dt, now);
    }

    let bgra_frame = vec![0xFF22_4466u32; (SCREEN_W * SCREEN_H) as usize];
    mock_gl::reset_counters();

    // Frame 0 upload + draw
    renderer.upload_reverse_bgra_words(&bgra_frame);
    let up0 = mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst);
    assert_ne!(up0, 0);
    renderer.render_frame(&engine, 0);
    let drawn0 = mock_gl::bound_tex_2d(3); // uReverseTex is bound on GL_TEXTURE3
    assert_eq!(
        drawn0, up0,
        "render_frame must sample the freshly uploaded Reverse texture"
    );

    // Frame 1 upload MUST target the INACTIVE ping-pong texture (never the BO GC2000 just sampled!)
    renderer.upload_reverse_bgra_words(&bgra_frame);
    let up1 = mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst);
    assert_ne!(up1, 0);
    assert_ne!(
        up1, drawn0,
        "consecutive Reverse upload must ping-pong to inactive tex_reverse slot (not stall on GPU-busy VBO/tex {drawn0})"
    );
    renderer.render_frame(&engine, 0);
    let drawn1 = mock_gl::bound_tex_2d(3);
    assert_eq!(drawn1, up1);
    assert_ne!(drawn1, drawn0);

    // Frame 2 & 3 uploads reuse the two already-allocated 800x480 ping-pong slots via texSubImage2D!
    let tex_imgs_after_warmup = mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst);
    let sub_before = mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst);
    renderer.upload_reverse_bgra_words(&bgra_frame);
    let up2 = mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst);
    assert_eq!(up2, up0, "ping-pong must alternate back to slot 0");
    renderer.upload_reverse_bgra_words(&bgra_frame);
    let up3 = mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst);
    assert_eq!(up3, up1, "ping-pong must alternate back to slot 1");
    assert_eq!(
        mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst),
        tex_imgs_after_warmup,
        "steady-state ping-pong uploads must not reallocate textures via texImage2D"
    );
    assert_eq!(
        mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst),
        sub_before + 2
    );

    // FMVSS 111 safety: reset_reverse_to_black() MUST clear BOTH ping-pong slots to 1x1 black!
    mock_gl::reset_counters();
    renderer.reset_reverse_to_black();
    assert_eq!(
        mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst),
        2,
        "reset_reverse_to_black must reset BOTH ping-pong tex_reverse slots to 1x1 black"
    );
    assert_eq!(mock_gl::LAST_TEX_W.load(Ordering::SeqCst), 1);
    assert_eq!(mock_gl::LAST_TEX_H.load(Ordering::SeqCst), 1);
}

#[test]
fn drive5_upload_reverse_rgb565_720x480_ping_pong_and_bounds() {
    use std::sync::atomic::Ordering;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");

    let rgb565_720 = vec![0xAAu8; 720 * 480 * 2];
    mock_gl::reset_counters();

    // Invalid dimensions or short slices MUST be safe no-ops (0 GL calls).
    renderer.upload_reverse_rgb565(0, 480, &rgb565_720);
    renderer.upload_reverse_rgb565(720, 0, &rgb565_720);
    renderer.upload_reverse_rgb565(4096, 480, &rgb565_720);
    renderer.upload_reverse_rgb565(720, 480, &rgb565_720[..100]);
    assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 0);
    assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 0);

    // Frame 0 + Frame 1 warm both ping-pong slots to 720x480 GL_RGB / GL_UNSIGNED_SHORT_5_6_5.
    renderer.upload_reverse_rgb565(720, 480, &rgb565_720);
    let tex0 = mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst);
    assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 0);
    assert_eq!(
        mock_gl::LAST_TEX_INTERNAL_FMT.load(Ordering::SeqCst),
        GL_RGB as usize
    );
    assert_eq!(
        mock_gl::LAST_TEX_FMT.load(Ordering::SeqCst),
        GL_RGB as usize
    );
    assert_eq!(
        mock_gl::LAST_TEX_TYPE.load(Ordering::SeqCst),
        GL_UNSIGNED_SHORT_5_6_5 as usize
    );
    assert_eq!(mock_gl::LAST_TEX_W.load(Ordering::SeqCst), 720);
    assert_eq!(mock_gl::LAST_TEX_H.load(Ordering::SeqCst), 480);
    assert_eq!(mock_gl::LAST_UNPACK_ALIGN.load(Ordering::SeqCst), 2);

    renderer.upload_reverse_rgb565(720, 480, &rgb565_720);
    let tex1 = mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst);
    assert_ne!(
        tex0, tex1,
        "RGB565 uploads must ping-pong across both tex_reverse slots"
    );
    assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 2);
    assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 0);

    // Frames 2 + 3 reuse both slots cleanly via texSubImage2D (0 reallocations).
    renderer.upload_reverse_rgb565(720, 480, &rgb565_720);
    assert_eq!(mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst), tex0);
    renderer.upload_reverse_rgb565(720, 480, &rgb565_720);
    assert_eq!(mock_gl::LAST_UPLOAD_TEX_ID.load(Ordering::SeqCst), tex1);
    assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 2);
    assert_eq!(mock_gl::TEX_SUB_IMAGE_CALLS.load(Ordering::SeqCst), 2);

    // Dimension change (e.g. 640x480) cleanly reallocates via texImage2D (never GL_INVALID_VALUE!).
    let rgb565_640 = vec![0x34u8; 640 * 480 * 2];
    renderer.upload_reverse_rgb565(640, 480, &rgb565_640);
    assert_eq!(mock_gl::TEX_IMAGE_CALLS.load(Ordering::SeqCst), 3);
    assert_eq!(mock_gl::LAST_TEX_W.load(Ordering::SeqCst), 640);
    assert_eq!(mock_gl::LAST_TEX_H.load(Ordering::SeqCst), 480);

    // Switching back to 32-bit BGRA restores GL_UNPACK_ALIGNMENT = 4 cleanly.
    let bgra_800 = vec![0xFF00_88CCu32; (SCREEN_W * SCREEN_H) as usize];
    renderer.upload_reverse_bgra_words(&bgra_800);
    assert_eq!(mock_gl::LAST_UNPACK_ALIGN.load(Ordering::SeqCst), 4);
    assert_eq!(
        mock_gl::LAST_TEX_W.load(Ordering::SeqCst),
        SCREEN_W as usize
    );
}

#[test]
fn drive8_reverse_single_pass_entry_settled_exit_and_failsafe() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. WarmingUp (<= 1.5 s): stays 100% crisp & unblurred on outgoing screen (0 blended veil!)
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        now,
    );
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    now += dt as f64;
    engine.step(dt, now);
    assert!(engine.frame().camera_warming_up);
    assert_eq!(engine.frame().reverse_video_alpha, 0.0);
    renderer.render_frame(&engine, 0);
    let warmup_stats = renderer.last_stats();
    assert_eq!(warmup_stats.fullscreen_passes, 1);
    assert_eq!(warmup_stats.fullscreen_blended_passes, 0);

    // 2. LiveVideo 200 ms entry crossfade: 1-shot Kawase on frame 0, then 1 single GL_BLEND-OFF pass!
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    let entry_f0 = renderer.last_stats();
    assert!(
        entry_f0.kawase_ran,
        "frame 0 of Reverse entry must snapshot outgoing blur once"
    );
    assert_eq!(entry_f0.fullscreen_passes, 1);
    assert_eq!(entry_f0.fullscreen_blended_passes, 0);

    for _ in 0..4 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert!(
            !st.kawase_ran,
            "frames 1..N of Reverse entry MUST NOT re-run Kawase"
        );
        assert_eq!(st.fullscreen_passes, 1);
        assert_eq!(st.fullscreen_blended_passes, 0);
        assert_eq!(st.draw_calls, 1);
    }

    // 3. Settled LiveVideo (alpha >= 0.999, even with live CAN steering!): pure full-bleed camera feed (0 ribbons, 0 text)!
    engine.handle_input(KodoInput::SteeringAngleDeg(14.0), now);
    for _ in 0..15 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert!(engine.frame().reverse_video_alpha >= 0.999);
    renderer.render_frame(&engine, 0);
    let settled_stats = renderer.last_stats();
    assert_eq!(settled_stats.ribbon_verts, 0);
    assert_eq!(settled_stats.text_verts, 0);
    assert_eq!(settled_stats.draw_calls, 1);
    assert_eq!(settled_stats.fullscreen_passes, 1);
    assert_eq!(settled_stats.fullscreen_blended_passes, 0);

    // 4. SignalUnavailable (> 1.5 s timeout / signal loss): ZERO ribbons + FMVSS 111 unavailable banner!
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: false,
        },
        now,
    );
    now += dt as f64;
    engine.step(dt, now);
    assert!(engine.frame().reverse_signal_unavailable);
    renderer.render_frame(&engine, 0);
    let unavail_stats = renderer.last_stats();
    assert_eq!(unavail_stats.ribbon_verts, 0);
    assert!(
        unavail_stats.text_verts > 100,
        "SignalUnavailable must render full FMVSS 111 'Camera Signal Unavailable / Check surroundings directly' notice"
    );
}

#[test]
fn drive8_device_action_overlay_cancel_and_confirm_renderer_parity() {
    use crate::state::{HardKey, KodoInput, PairedDeviceUi, Screen, SettingCategoryId};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    engine.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("Sarah's iPhone", true, false),
    ]);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }

    // 1. Home Stop 0 with 2+ phones renders subtle downward chevron & primary phone status cleanly
    renderer.render_frame(&engine, 0);
    let home_stats = renderer.last_stats();
    assert!(home_stats.ribbon_verts > 0 && home_stats.text_verts > 0);
    assert!(home_stats.fullscreen_passes <= 1 && home_stats.fullscreen_blended_passes == 0);

    // 2. Mazda physical Down-Bump dives smoothly into Spatial Device Horizon (ZERO modals!)
    engine.handle_input(KodoInput::KeyPress(HardKey::Down), now);
    assert!(engine.frame().device_horizon_open);
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    let horizon_stats = renderer.last_stats();
    assert!(horizon_stats.ribbon_verts > 0 && horizon_stats.text_verts > 100);
    assert!(horizon_stats.fullscreen_passes <= 1 && horizon_stats.fullscreen_blended_passes == 0);

    // Rotate to "Pair Phone" stop -> Push blooms In-Place Pairing right on exact same Horizon!
    engine.handle_input(KodoInput::CommanderRotate(1), now);
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert!(engine.frame().pairing_horizon_open);
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    let pair_stats = renderer.last_stats();
    assert!(pair_stats.ribbon_verts > 0 && pair_stats.text_verts > 120);
    assert!(pair_stats.fullscreen_passes <= 1 && pair_stats.fullscreen_blended_passes == 0);

    // Stop Pairing -> Back to Device Horizon -> Up-Bump back to Home
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert!(!engine.frame().pairing_horizon_open);
    assert!(engine.frame().device_horizon_open);
    engine.handle_input(KodoInput::KeyPress(HardKey::Up), now);
    assert!(!engine.frame().device_horizon_open);

    // 3. Settings -> Phones inline expansion (Disconnect left <-> warm-amber Forget right, 0 modals!)
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    engine.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        now,
    );
    engine.handle_input(KodoInput::KeyPress(HardKey::Down), now); // Rail -> Pane row 0 (Pair New Phone)
    engine.handle_input(KodoInput::CommanderRotate(1), now); // row 1 (Alex's iPhone)
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now); // Expand inline!
    assert_eq!(engine.frame().expanded_phone_idx, Some(0));
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    let exp_left_stats = renderer.last_stats();
    assert!(exp_left_stats.ribbon_verts > 0 && exp_left_stats.text_verts > 100);
    assert!(exp_left_stats.fullscreen_passes <= 1 && exp_left_stats.fullscreen_blended_passes == 0);

    // Rotate to Forget (x=565, warm amber #FDE68A)
    engine.handle_input(KodoInput::CommanderRotate(1), now);
    assert_eq!(engine.frame().phone_inline_action, 1);
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    let exp_right_stats = renderer.last_stats();
    assert!(exp_right_stats.ribbon_verts > 0 && exp_right_stats.text_verts > 100);
    assert!(
        exp_right_stats.fullscreen_passes <= 1 && exp_right_stats.fullscreen_blended_passes == 0
    );
}

/// PERMANENT HARD GATE (Drive #8 — Alexander's 60.0 FPS Vivante GC2000 Fill-Rate Contract):
///
/// Exhaustively asserts across EVERY settled view AND EVERY 60 Hz frame of EVERY transition
/// phase (Reverse warmup, Reverse 200 ms entry crossfade, Reverse->CarPlay blur/hold/unblur,
/// Reverse->Home blur/dissolve, CarPlay->Home + DMABUF detach, Home->CarPlay exhale/hold/unblur,
/// and ACC-OFF exhale) that:
/// 1. `fullscreen_passes <= 1` on EVERY frame (never stack two 800x480 passes on GC2000!)
/// 2. `fullscreen_blended_passes == 0` on EVERY frame (never alpha-blend an 800x480 veil!)
/// 3. Kawase blur runs AT MOST ONCE per transition window (`0` during warmup, blur-hold,
///    unblur, native dissolve, retained Home->CarPlay, and ACC-OFF exhale!).
#[test]
fn gc2000_fillrate_pass_budget_hard_gate_all_views_and_transitions() {
    use crate::state::{AudioSource, HardKey, KodoInput, PairedDeviceUi, ReverseExitPhase, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    let assert_frame_budget = |label: &str, stats: FrameDrawStats| {
        assert!(
            stats.fullscreen_passes <= 1,
            "GC2000 HARD GATE FAILED [{label}]: fullscreen_passes={} > 1 ({stats:?})",
            stats.fullscreen_passes
        );
        assert_eq!(
            stats.fullscreen_blended_passes, 0,
            "GC2000 HARD GATE FAILED [{label}]: fullscreen_blended_passes={} != 0 ({stats:?})",
            stats.fullscreen_blended_passes
        );
        assert!(
            stats.active_ui_planes <= 1,
            "GC2000 HARD GATE FAILED [{label}]: active_ui_planes={} > 1 (dual-plane overdraw blows 16.67 ms! {stats:?})",
            stats.active_ui_planes
        );
        assert!(
            !(stats.kawase_ran && stats.sampled_ext_carplay_composite),
            "GC2000 HARD GATE FAILED [{label}]: 4-pass Kawase + 3-tex NV12 COMPOSITE_EXT stacked on same VSync! ({stats:?})"
        );
        assert!(
            !(stats.sampled_ext_carplay_composite && stats.active_ui_planes > 0)
                || (!stats.kawase_ran && !stats.mist_ran && stats.blended_ribbon_px <= 160_000),
            "GC2000 HARD GATE FAILED [{label}]: 3D UI plane stacked over NV12 without unified UNBLUR_EXT budget! ({stats:?})"
        );
    };

    // ── A. ALL SETTLED VIEWS ─────────────────────────────────────────────
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    assert_frame_budget("settled:Home_disconnected", renderer.last_stats());

    for (label, screen) in [
        ("settled:Settings", Screen::Settings),
        ("settled:Fm", Screen::Fm),
        ("settled:Maps_empty", Screen::Maps),
        ("settled:Standby_Pairing", Screen::CarPlayStandby),
    ] {
        engine.handle_input(KodoInput::GoScreen(screen), now);
        for _ in 0..40 {
            now += dt as f64;
            engine.step(dt, now);
        }
        renderer.render_frame(&engine, 0);
        assert_frame_budget(label, renderer.last_stats());
    }

    // Settled USB Audio
    engine.handle_input(KodoInput::GoScreen(Screen::Fm), now);
    engine.handle_input(KodoInput::SetAudioSource(AudioSource::Usb), now);
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    assert_frame_budget("settled:Usb", renderer.last_stats());

    // Settled & animated Zero-CRUD Spatial Device Horizon + In-Place Pairing + Settings -> Phones inline expansion!
    engine.set_paired_devices(&[
        PairedDeviceUi::new("Driver iPhone", true, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    engine.handle_input(KodoInput::KeyPress(HardKey::Down), now); // Dive into Spatial Device Horizon
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget(
            "transition:Home_to_SpatialDeviceHorizon",
            renderer.last_stats(),
        );
    }
    engine.handle_input(KodoInput::CommanderRotate(2), now); // -> Pair Phone stop
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now); // Bloom In-Place Pairing
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget(
            "transition:DeviceHorizon_to_InPlacePairing",
            renderer.last_stats(),
        );
    }
    engine.handle_input(KodoInput::KeyPress(HardKey::Up), now); // Exit Pairing
    engine.handle_input(KodoInput::KeyPress(HardKey::Up), now); // Up-Bump to Home
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget(
            "transition:SpatialDeviceHorizon_to_Home",
            renderer.last_stats(),
        );
    }
    // Settings -> Phones inline expansion pass-budget check
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    engine.handle_input(
        KodoInput::FocusSettingsCategory(crate::state::SettingCategoryId::CarPlay),
        now,
    );
    engine.handle_input(KodoInput::KeyPress(HardKey::Down), now);
    engine.handle_input(KodoInput::CommanderRotate(1), now);
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now); // Expand inline
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget(
            "transition:SettingsPhones_InlineExpand",
            renderer.last_stats(),
        );
    }
    engine.handle_input(KodoInput::KeyPress(HardKey::Back), now); // Collapse inline
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);

    // Settled live external-OES CarPlay
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    renderer.set_external_carplay_texture(Some((91, true)));
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    let cp_settled = renderer.last_stats();
    assert_frame_budget("settled:CarPlay_live", cp_settled);
    assert!(!cp_settled.kawase_ran);
    assert_eq!(cp_settled.draw_calls, 1);

    // ── B. CARPLAY -> REVERSE WARMUP (~1.2 s) ────────────────────────────
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        now,
    );
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    let mut warmup_kawase = 0u32;
    for _ in 0..72 {
        now += dt as f64;
        engine.step(dt, now);
        // Simulate live 60 fps NV12 CarPlay frames still arriving during warmup!
        renderer.set_external_carplay_texture(Some((91, true)));
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:CarPlay_to_Reverse_Warmup", st);
        if st.kawase_ran {
            warmup_kawase += 1;
        }
    }
    assert_eq!(
        warmup_kawase, 0,
        "Reverse warmup MUST run 0 Kawase passes (stayed crisp on live CarPlay!)"
    );

    // ── C. REVERSE LOCKED ENTRY CROSSFADE (200 ms) + MID-FADE DMABUF STOP ─
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    let mut entry_kawase = 0u32;
    for frame_i in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        if frame_i == 7 {
            // Simulate iOS pausing CarPlay stream 118 ms after Borrow mid-crossfade!
            renderer.snapshot_carplay_blur_before_detach(engine.frame().day_w);
            renderer.set_external_carplay_texture(None);
            engine.handle_input(KodoInput::CarPlayVideoReady(false), now);
        }
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Reverse_Entry_200ms", st);
        if st.kawase_ran {
            entry_kawase += 1;
        }
    }
    assert!(
        entry_kawase <= 1,
        "Reverse 200 ms entry crossfade MUST run <= 1 Kawase snapshot total, ran {entry_kawase}"
    );
    assert!(engine.frame().reverse_video_alpha >= 0.999);
    renderer.render_frame(&engine, 0);
    assert_frame_budget("settled:Reverse_LiveVideo", renderer.last_stats());

    // ── D. REVERSE -> CARPLAY (HOLD ON PAUSED VIDEO + SINGLE 240ms UNBLUR) ──
    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    let mut rev_exit_cp_kawase = 0u32;
    assert_eq!(
        engine.frame().reverse_exit_phase,
        ReverseExitPhase::HoldingCarPlay
    );
    // HoldingCarPlay (1-shot Reverse snapshot on Frame 0, then 0 Kawase passes while awaiting IDR)
    for frame_i in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Reverse_Exit_HoldingCarPlay", st);
        if st.kawase_ran {
            rev_exit_cp_kawase += 1;
        }
        if frame_i > 0 {
            assert!(
                !st.kawase_ran,
                "HoldingCarPlay frame {frame_i} MUST run 0 Kawase passes"
            );
        }
    }
    // Fresh CarPlay IDR binds -> single 240 ms UnblurringCarPlay (0 Kawase passes, 1.00x zoom!)
    renderer.set_external_carplay_texture(Some((92, true)));
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    for _ in 0..18 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Reverse_Exit_UnblurringCarPlay", st);
        assert!(!st.kawase_ran, "UnblurringCarPlay MUST run 0 Kawase passes");
    }
    assert_eq!(
        rev_exit_cp_kawase, 1,
        "Reverse->CarPlay MUST run exactly 1 Kawase snapshot"
    );
    assert_eq!(engine.frame().reverse_exit_phase, ReverseExitPhase::Idle);

    // ── E. CARPLAY -> HOME (+ LIVE NV12 FRAMES + MID-TRANSITION DETACH) ──
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    let mut cp_to_home_kawase = 0u32;
    for frame_i in 0..36 {
        now += dt as f64;
        engine.step(dt, now);
        if frame_i < 6 {
            // Exact Drive #7 stress repro: live NV12 CarPlay frames still arriving during Home exit!
            renderer.set_external_carplay_texture(Some((92, true)));
        } else if frame_i == 6 {
            renderer.snapshot_carplay_blur_before_detach(engine.frame().day_w);
            renderer.set_external_carplay_texture(None);
            engine.handle_input(KodoInput::CarPlayVideoReady(false), now);
        }
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:CarPlay_to_Home", st);
        if st.kawase_ran {
            cp_to_home_kawase += 1;
            // Gate 3 bench repro: Frame 0 NV12 Kawase capture MUST skip MIST & 3-tex NV12 COMPOSITE_EXT!
            assert!(
                !st.mist_ran,
                "CarPlay->Home Frame 0 NV12 Kawase capture must skip MIST pass ({st:?})"
            );
            assert!(
                !st.sampled_ext_carplay_composite,
                "CarPlay->Home Frame 0 NV12 Kawase capture must use 1-tex direct blit, not COMPOSITE_EXT ({st:?})"
            );
        }
    }
    assert!(
        cp_to_home_kawase <= 1,
        "CarPlay->Home MUST run <= 1 Kawase snapshot even with arriving NV12 frames, ran {cp_to_home_kawase}"
    );
    assert!(
        renderer.has_live_carplay_surface(),
        "Home must retain blurred CarPlay bokeh"
    );
    renderer.render_frame(&engine, 0);
    assert_frame_budget("settled:Home_RetainedCarPlayBlur", renderer.last_stats());

    // ── E2. GATE 3 BENCH REPRO: HOME -> SETTINGS & SETTINGS -> CARPLAY (0 MISSED VSYNC!) ──
    // Warm up all deferred shaders/FBOs/VBO ring slots (matching post-boot settled Home on CMU),
    // settle Home Stop 0 cleanly, then verify Home -> Settings emits 0 glBufferData CMA stalls,
    // <= 1 active UI plane, <= 8 draws, <= 2400 ribbon verts, and Settings -> CarPlay (with DMABUF
    // attaching at +150 ms!) never stacks Settings/Mist over NV12 COMPOSITE_EXT!
    for _ in 0..40 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());
    mock_gl::reset_counters();
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    for _ in 0..42 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Home_to_Settings_BenchGate3", st);
        assert!(
            st.draw_calls <= 8,
            "Home->Settings exceeded 8 draw calls on GC2000: {st:?}"
        );
        assert!(
            st.ribbon_verts <= 2_400,
            "Home->Settings ribbon verts exceeded 2400 GC2000 budget: {st:?}"
        );
    }
    assert_eq!(
        mock_gl::BUFFER_DATA_CALLS.load(std::sync::atomic::Ordering::SeqCst),
        0,
        "post-warmup Home->Settings MUST emit 0 glBufferData CMA/GEM allocations!"
    );

    // Settings -> CarPlay (exact bare-metal CMU bench sequence: DMABUF binds at +150 ms!)
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    let mut set_to_cp_kawase = 0u32;
    for frame_i in 0..42 {
        now += dt as f64;
        engine.step(dt, now);
        if frame_i == 9 {
            renderer.set_external_carplay_texture(Some((94, true)));
            engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
        }
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Settings_to_CarPlay_BenchGate3", st);
        if st.kawase_ran {
            set_to_cp_kawase += 1;
        }
        if frame_i < 9 {
            assert!(
                st.effective_cp_bg_vis <= 0.001,
                "Settings->CarPlay cold-IDR wait frame {frame_i} must keep dark mist (no instant blur pop; got {})",
                st.effective_cp_bg_vis
            );
            assert!(
                st.used_blit_2d && !st.backdrop_composited,
                "Settings->CarPlay cold-IDR wait frame {frame_i} must direct-blit fbo_mist via BLIT_2D_FRAG ({st:?})"
            );
        } else if frame_i >= 10
            && engine.frame().cp_unblur >= crate::state::CARPLAY_ENTER_DISSOLVE_END
        {
            assert!(
                !st.mist_ran && st.active_ui_planes == 0 && st.draw_calls <= 1,
                "Settings->CarPlay unblur after dissolve (p >= 0.55) must be 1 single-pass draw with 0 mist & 0 Settings planes ({st:?})"
            );
            if engine.frame().cp_unblur < 0.999 {
                assert!(
                    st.unblur_fade_from_dark >= 0.99,
                    "Settings->CarPlay UNBLUR_EXT must smoothly reveal from dark obsidian (got {})",
                    st.unblur_fade_from_dark
                );
            }
        } else if frame_i >= 10 && engine.frame().cp_unblur > 0.001 {
            assert!(
                !st.mist_ran
                    && st.kawase_passes == 0
                    && st.fullscreen_passes == 1
                    && st.fullscreen_blended_passes == 0
                    && st.active_ui_planes == 1
                    && st.unblur_fade_from_dark >= 0.99,
                "Settings->CarPlay unified dissolve (p < 0.55) must draw 1 receding plane over dark-revealing UNBLUR_EXT with 0 mist/kawase ({st:?})"
            );
        }
    }
    assert_eq!(
        set_to_cp_kawase, 0,
        "Settings->CarPlay with retained CarPlay blur MUST run 0 Kawase passes"
    );

    // ── E3. RAPID <200ms Settings -> Home -> CarPlay (P1-2) & PACKED MAPS -> CARPLAY (P1-3) ──
    // Rapid mid-transition `Settings -> Home -> CarPlay` (while `set_w > 0.50`!) must snap non-
    // outgoing plane weights to 0.0 so `active_ui_planes <= 1` and `pose_home.pos[2] <= 0.0`!
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
    }
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..3 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert!(
        engine.frame().screen_w[1] > 0.50,
        "sanity: Settings weight still > 0.50 mid-transition into Home"
    );
    renderer.set_external_carplay_texture(Some((95, true)));
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
        assert!(
            engine.frame().pose_home.pos[2] <= 0.001,
            "rapid Settings->Home->CarPlay must not leak stale home_dive into pose_home.z ({})",
            engine.frame().pose_home.pos[2]
        );
        renderer.render_frame(&engine, 0);
        assert_frame_budget(
            "transition:Rapid_Settings_Home_CarPlay_P1_2",
            renderer.last_stats(),
        );
    }

    // Packed Maps (`pack_loaded == true`) -> CarPlay with live NV12 must exclude the 384k-px
    // packed map canvas during `direct_cp_unblur` so GC2000 stays strictly inside <= 160k px!
    engine.handle_input(
        KodoInput::MapPackChanged {
            loaded: true,
            region: crate::state::StackStr::from_str_trunc("Madison"),
            center_lat: 43.0731,
            center_lon: -89.4012,
        },
        now,
    );
    engine.handle_input(KodoInput::GoScreen(Screen::Maps), now);
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.set_external_carplay_texture(Some((96, true)));
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..22 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget(
            "transition:PackedMaps_to_CarPlay_P1_3",
            renderer.last_stats(),
        );
    }
    engine.handle_input(
        KodoInput::MapPackChanged {
            loaded: false,
            region: crate::state::StackStr::from_str_trunc(""),
            center_lat: 0.0,
            center_lon: 0.0,
        },
        now,
    );

    // Settled CarPlay NV12 shader-variant pre-warm (gated on `deferred_warm_allowed` post-settle
    // and split across 3 separate calm idle frames: UNBLUR_EXT, REVERSE_EXT, KAWASE_EXT!)
    for _ in 0..22 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget("settled:CarPlay_pre_nv12_warm", renderer.last_stats());
    }
    assert!(renderer.is_deferred_warm_allowed());
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant());
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant());
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant());
    assert!(renderer.are_external_nv12_variants_warmed());
    assert!(!renderer.warm_next_external_nv12_variant());

    // Return cleanly to Home with retained CarPlay blur for section F below
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for frame_i in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
        if frame_i == 4 {
            renderer.snapshot_carplay_blur_before_detach(engine.frame().day_w);
            renderer.set_external_carplay_texture(None);
            engine.handle_input(KodoInput::CarPlayVideoReady(false), now);
        }
        renderer.render_frame(&engine, 0);
        assert_frame_budget("transition:CarPlay_to_Home_preF", renderer.last_stats());
    }

    // ── F. HOME -> CARPLAY (180ms EXHALE + BLUR HOLD + 240ms UNBLUR) ─────
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    let mut home_to_cp_kawase = 0u32;
    for frame_i in 0..42 {
        now += dt as f64;
        engine.step(dt, now);
        if frame_i == 18 {
            renderer.set_external_carplay_texture(Some((93, true)));
            engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
        }
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Home_to_CarPlay", st);
        if st.kawase_ran {
            home_to_cp_kawase += 1;
        }
    }
    assert_eq!(
        home_to_cp_kawase, 0,
        "Home->CarPlay with retained Home blur MUST run 0 Kawase passes"
    );

    // ── G. REVERSE -> HOME (SINGLE SEAMLESS 240ms DISSOLVE TO NATIVE) ────
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    renderer.set_external_carplay_texture(None);
    engine.handle_input(KodoInput::CarPlayVideoReady(false), now);
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
    }
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_frame_budget("transition:Home_to_Reverse", renderer.last_stats());
    }
    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    let mut rev_exit_home_kawase = 0u32;
    for frame_i in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        let phase = engine.frame().reverse_exit_phase;
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:Reverse_Exit_to_Home", st);
        if phase == ReverseExitPhase::DissolvingToNative && frame_i > 0 {
            assert!(
                !st.kawase_ran,
                "DissolvingToNative frame {frame_i} MUST run 0 Kawase passes"
            );
        }
        if phase != ReverseExitPhase::Idle && st.kawase_ran {
            rev_exit_home_kawase += 1;
        }
    }
    assert_eq!(
        rev_exit_home_kawase, 1,
        "Reverse->Home MUST run exactly 1 Kawase snapshot"
    );
    assert_eq!(engine.frame().reverse_exit_phase, ReverseExitPhase::Idle);

    // ── H. ACC-OFF HORIZON EXHALE (220 ms) ───────────────────────────────
    engine.handle_input(KodoInput::WakeSleep { awake: false }, now);
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("transition:ACC_OFF_Exhale", st);
        assert!(!st.kawase_ran, "ACC-OFF exhale MUST run 0 Kawase passes");
    }

    // ── I. CONCEPT #7 SCULPTED RIGHT CRESCENT VOLUME HUD (PEARL + NIGHT + REVERSE) ──
    // Wake cleanly back to live CarPlay, verify scissor-clipped x=528..800 right wing,
    // 0 words/digits (text_verts == 0), <= 1 fullscreen pass, 0 blended fullscreen passes,
    // 0 4-pass Kawase runs, and fbo_blur_b NEVER clobbered!
    engine.handle_input(KodoInput::WakeSleep { awake: true }, now);
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    renderer.set_external_carplay_texture(Some((77, true)));
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    // Bright Daylight Maps right-edge luma -> Pearl; trigger Volume Ignition -> Shown -> Retract
    engine.handle_input(KodoInput::RightEdgeLuma(Some(236)), now);
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 26,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    mock_gl::SCISSOR_CALLS.store(0, std::sync::atomic::Ordering::SeqCst);
    for _ in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("concept7:CarPlay_Daylight_Pearl", st);
        assert!(
            !st.kawase_ran,
            "Concept #7 Volume HUD on CarPlay MUST NOT run 4-pass Kawase (uses 1-pass 200x120 K1 frost in fbo_blur_a!)"
        );
        assert_eq!(
            st.text_verts, 0,
            "Concept #7 Pure Icon Volume HUD MUST emit ZERO text vertices (no words, no digits!)"
        );
    }
    assert!(mock_gl::SCISSOR_CALLS.load(std::sync::atomic::Ordering::SeqCst) > 0);
    assert_eq!(
        mock_gl::LAST_SCISSOR_X.load(std::sync::atomic::Ordering::SeqCst),
        528
    );
    assert_eq!(
        mock_gl::LAST_SCISSOR_W.load(std::sync::atomic::Ordering::SeqCst),
        272
    );

    // Concept #7 Volume HUD during settled Reverse: 0 4-pass Kawase, 0 text, <=1 fullscreen pass!
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(KodoInput::RightEdgeLuma(Some(42)), now);
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 25,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("concept7:Reverse_Night_Smoked", st);
        assert!(
            !st.kawase_ran,
            "Concept #7 Volume HUD in Reverse MUST NOT run 4-pass Kawase"
        );
        assert_eq!(
            st.text_verts, 0,
            "Concept #7 Pure Icon Volume HUD in Reverse MUST emit ZERO text vertices"
        );
    }

    // ── J. HOME + VOLUME HUD v2 (Drive #8 real-car 30 FPS regression hard gate!) ──
    // On native dark Kodo Home, Volume HUD MUST skip the 130,560-px VOL_VEIL_FRAG pass
    // (`vol_veil_ran == false`) and stay strictly inside the 60.0 FPS blended ribbon budget!
    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 26,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    for _ in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("vol_v2:Home_With_VolumeHUD", st);
        assert!(
            !st.vol_veil_ran,
            "Home + Volume HUD MUST skip 130k-px VOL_VEIL_FRAG (uses lightweight native cushion -> 60.0 fps!)"
        );
        assert!(
            !st.kawase_ran,
            "Home + Volume HUD MUST NOT run 4-pass Kawase"
        );
        assert!(
            st.blended_ribbon_px <= 125_000,
            "Home + Volume HUD blended ribbon fillrate exceeded 60 fps GC2000 budget: {} px",
            st.blended_ribbon_px
        );
    }

    // Let Volume HUD retract cleanly before measuring Settings -> Phones inline expansion alone!
    for _ in 0..160 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert_eq!(engine.frame().vol_phase, crate::state::VolHudPhase::Hidden);

    // ── K. SETTINGS + PHONES INLINE EXPANSION + SETTINGS VOLUME HUD (Drive #8 44 FPS hard gate!) ──
    // Eliminated the 268k-px 340x78 row background Gaussian aura so inline expansion stays <= 95k px!
    use crate::state::SettingCategoryId;
    engine.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", true, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    engine.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    engine.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        now,
    );
    engine.handle_input(KodoInput::KeyPress(HardKey::Down), now); // Rail -> Pane row 0
    engine.handle_input(KodoInput::CommanderRotate(1), now); // row 1 ("Alex's iPhone")
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("settings:Phones_Pane", st);
    }
    // Expand phone row inline (Drive #8 boot-009 t=222s dropped to 44.3 fps here!)
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("settings:Phones_Inline_Expanded", st);
        assert!(
            st.blended_ribbon_px <= 95_000,
            "Settings -> Phones inline expansion exceeded 60 fps GC2000 fillrate budget: {} px",
            st.blended_ribbon_px
        );
    }
    // Settings + Volume HUD simultaneously: MUST skip VOL_VEIL_FRAG and stay inside 60 fps budget!
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 23,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("vol_v2:Settings_With_VolumeHUD", st);
        assert!(
            !st.vol_veil_ran,
            "Settings + Volume HUD MUST skip 130k-px VOL_VEIL_FRAG"
        );
        assert!(
            st.blended_ribbon_px <= 155_000,
            "Settings + Volume HUD blended ribbon fillrate exceeded 60 fps GC2000 budget: {} px",
            st.blended_ribbon_px
        );
    }

    // Let Volume HUD retract cleanly before testing Drive #9b hot-screen Home Kawase & Daylight VolHUD!
    for _ in 0..160 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert_eq!(engine.frame().vol_phase, crate::state::VolHudPhase::Hidden);

    // ── L. DRIVE #9b HOT-SCREEN `settled_home` FROZEN BOKEH HARD GATE (ZERO KAWASE!) ──
    // Even a single GC2000 etnaviv FBO switch/resolve alongside Home costs 28-31 ms!
    // Once `CarPlay -> Home` captures a fresh 28px Gaussian bokeh snapshot (`blur_valid == true`),
    // settled Home MUST keep that bokeh FROZEN (`kawase_ran == false` on EVERY frame) even while
    // hot-screen CarPlay streams 60 fps Maps frames in the background (`carplay_dirty = true`)!
    // Re-visiting CarPlay (receiving fresh frames) -> returning to Home captures a fresh 1-shot
    // snapshot ONCE on transition entry, then freezes again at locked 60.0 fps!
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    renderer.set_external_carplay_texture(Some((99, true)));
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    let mut entry_kawase_runs = 0u32;
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("drive9b:carplay_to_home_entry_capture", st);
        if st.kawase_ran {
            entry_kawase_runs += 1;
        }
    }
    assert_eq!(
        entry_kawase_runs, 1,
        "CarPlay -> Home entry must capture fresh 28px bokeh snapshot EXACTLY ONCE (got {entry_kawase_runs})"
    );
    // Now settled on Home with `blur_valid == true` and CarPlay bokeh covering Home Stop 0:
    // pump 60 consecutive hot-screen background CarPlay DMABUF frames (simulating 60 fps Maps
    // behind Home!) -> ZERO Kawase passes AND ZERO offscreen mist FBO resolves (`cp_bokeh_covers_home`,
    // fixing Walk-Up #4's 55.1 fps Home+bokeh dip!).
    let mut settled_mist_runs = 0u32;
    for k in 0..60u32 {
        renderer.set_external_carplay_texture(Some((100 + k, true)));
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("drive9b:settled_home_hotscreen_frozen_bokeh", st);
        assert!(
            !st.kawase_ran,
            "frame {k}: settled_home MUST freeze CarPlay bokeh (ZERO Kawase passes on background carplay_dirty!)"
        );
        assert!(
            st.fullscreen_passes <= 1,
            "frame {k}: settled_home must stay <= 1 full-screen pass (got {})",
            st.fullscreen_passes
        );
        if st.mist_ran {
            settled_mist_runs += 1;
        }
        assert!(
            st.draw_calls <= 10,
            "frame {k}: settled_home mist+composite+home must stay within GC2000 draw budget (mist={}, draws={})",
            st.mist_ran,
            st.draw_calls
        );
    }
    assert_eq!(
        settled_mist_runs, 0,
        "settled Home Stop 0 covered by CarPlay bokeh must freeze mist at 0 Hz (got {settled_mist_runs}/60 frames)"
    );
    // Re-enter live CarPlay with a new frame -> return to Home -> captures fresh bokeh ONCE again!
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for k in 0..35u32 {
        renderer.set_external_carplay_texture(Some((200 + k, true)));
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    let mut revisit_kawase_runs = 0u32;
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("drive9b:carplay_revisit_to_home_capture", st);
        if st.kawase_ran {
            revisit_kawase_runs += 1;
        }
    }
    assert_eq!(
        revisit_kawase_runs, 1,
        "second CarPlay -> Home entry after new CarPlay frames must capture fresh bokeh ONCE (got {revisit_kawase_runs})"
    );

    // ── M. DRIVE #9b DAYLIGHT `HOME + VOLUME HUD v2` HARD GATE (ZERO VOL_VEIL_FRAG!) ──
    // Even in Daylight mode (`day_w=1.0`) AND immediately after jumping from Daylight Pearl CarPlay
    // (`vol_pearl_w=1.0` decaying smoothly) -> Home with Volume HUD still open, native dark Kodo Home
    // MUST skip the 130,560-px `VOL_VEIL_FRAG` pass (`vol_veil_ran == false`) and stay <= 125k px!
    engine.handle_input(KodoInput::IlluminationChanged { day_mode: true }, now);
    engine.handle_input(KodoInput::RightEdgeLuma(Some(220)), now);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..35 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    // Open Volume HUD on bright Daylight Pearl CarPlay (`vol_pearl_w == 1.0`), then jump straight to Home!
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 27,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    for _ in 0..5 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert!(
        engine.frame().vol_pearl_w > 0.90,
        "precondition: Volume HUD on bright Daylight CarPlay must be in Pearl mode"
    );
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for f_i in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("drive9b:daylight_carplay_pearl_to_home_vol_hud", st);
        if engine.frame().cp_w <= 0.5 {
            assert!(
                !st.vol_veil_ran,
                "Daylight Home + Volume HUD (frame {f_i}, pearl_w={:.2}) MUST skip 130k-px VOL_VEIL_FRAG!",
                engine.frame().vol_pearl_w
            );
            assert!(
                !st.kawase_ran,
                "Daylight Home + Volume HUD must NOT run Kawase while Volume HUD is active"
            );
            assert!(
                st.blended_ribbon_px <= 125_000,
                "Daylight Home + Volume HUD blended ribbon fillrate exceeded 60 fps GC2000 budget: {} px",
                st.blended_ribbon_px
            );
        }
    }
    // Fresh Volume HUD trigger on settled Daylight Home (`day_w == 1.0`) also skips VOL_VEIL_FRAG!
    for _ in 0..160 {
        now += dt as f64;
        engine.step(dt, now);
    }
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 26,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    for _ in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_frame_budget("drive9b:daylight_settled_home_vol_hud", st);
        assert!(
            !st.vol_veil_ran,
            "Daylight settled Home + Volume HUD MUST skip 130k-px VOL_VEIL_FRAG!"
        );
        assert!(!st.kawase_ran);
        assert!(
            st.blended_ribbon_px <= 125_000,
            "Daylight settled Home + Volume HUD blended ribbon fillrate exceeded 125k px: {} px",
            st.blended_ribbon_px
        );
    }
}

#[test]
fn drive7_retained_carplay_blur_exhale_and_issue60_zero_alloc() {
    use crate::state::{HardKey, KodoInput, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Live external CarPlay texture -> snapshot blur before DMABUF detach -> Home stays vibrant
    //    WITHOUT re-running Kawase on 1x1 black placeholder!
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.set_external_carplay_texture(Some((77, true)));
    assert!(renderer.has_sharp_carplay_surface());
    renderer.snapshot_carplay_blur_before_detach(engine.frame().day_w);
    renderer.set_external_carplay_texture(None);
    assert!(!renderer.has_sharp_carplay_surface());
    assert!(
        renderer.has_live_carplay_surface(),
        "retained 100x60 Kawase blur must stay live after transient DMABUF detach"
    );
    renderer.render_frame(&engine, 0);
    assert!(
        !renderer.last_stats().kawase_ran,
        "Kawase must NEVER run over 1x1 black placeholder and clobber retained Home blur"
    );

    // True CarPlay disconnect clears retained blur completely
    renderer.reset_carplay_to_black();
    assert!(!renderer.has_live_carplay_surface());

    // 2. #60a In-Place Pairing Horizon Bluetooth rune emblem renders cleanly
    engine.handle_input(KodoInput::CarPlayConnected(false), now);
    engine.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert_eq!(engine.frame().screen, Screen::Home);
    assert!(engine.frame().pairing_horizon_open);
    renderer.render_frame(&engine, 0);
    assert!(renderer.last_stats().ribbon_verts > 0 && renderer.last_stats().text_verts > 0);

    // 3. #60b Maps empty state (no .glmap pack) renders living mist + perspective road ribbons
    engine.handle_input(KodoInput::GoScreen(Screen::Maps), now);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    let maps_stats = renderer.last_stats();
    assert!(
        maps_stats.draw_calls >= 4 && maps_stats.ribbon_verts > 400,
        "Maps empty state must draw mist + composite + perspective road ribbons, got {:?}",
        maps_stats
    );

    // 4. #60c CarPlay carrier arcs are mathematically continuous across t=4.0s wrap AND move at
    //    the calm, unhurried Wave 10 shimmer pace (~2.5-2.8x slower than original 0.14/0.85 rates)!
    let mut b1 = RibbonBatcher::new(4096);
    let mut b2 = RibbonBatcher::new(4096);
    b1.push_carplay_carrier_arcs([0.22, 0.78, 0.56], 3.999, 1.0, 1.0);
    b2.push_carplay_carrier_arcs([0.22, 0.78, 0.56], 4.001, 1.0, 1.0);
    assert_eq!(b1.vertices().len(), b2.vertices().len());
    for (v1, v2) in b1.vertices().iter().zip(b2.vertices().iter()) {
        assert!(
            (v1.x - v2.x).abs() < 0.2 && (v1.y - v2.y).abs() < 0.2,
            "carrier arcs must have ZERO 4.0 s jump seam and calm pace: ({}, {}) vs ({}, {})",
            v1.x,
            v1.y,
            v2.x,
            v2.y
        );
    }
    let mut b_slow0 = RibbonBatcher::new(4096);
    let mut b_slow1 = RibbonBatcher::new(4096);
    b_slow0.push_carplay_carrier_arcs([0.22, 0.78, 0.56], 1.0, 1.0, 1.0);
    b_slow1.push_carplay_carrier_arcs([0.22, 0.78, 0.56], 2.0, 1.0, 1.0);
    assert_eq!(b_slow0.vertices().len(), b_slow1.vertices().len());
    let max_1s_shift = b_slow0
        .vertices()
        .iter()
        .zip(b_slow1.vertices().iter())
        .map(|(v0, v1)| (v1.x - v0.x).hypot(v1.y - v0.y))
        .fold(0.0f32, f32::max);
    assert!(
        max_1s_shift > 1.0 && max_1s_shift < 14.0,
        "Wave 10 carrier arcs must shimmer calmly (1 s max vertex shift={max_1s_shift:.2} px, old fast rate was ~25+ px)"
    );

    // 5. #58 ACC-OFF Horizon Exhale renders spark at mid-collapse and reaches pure black at 220 ms
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
    }
    engine.handle_input(KodoInput::WakeSleep { awake: false }, now);
    for _ in 0..7 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    assert!(renderer.last_stats().ribbon_verts > 0);
    for _ in 0..10 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert!(is_pure_black_frame(engine.frame()));
    renderer.render_frame(&engine, 0);
    assert_eq!(renderer.last_stats().draw_calls, 0);
}

#[test]
fn drive8_volume_v2_macro_crescent_geometry_taper_and_zero_dashes() {
    use crate::renderer::geometry::{RibbonBatcher, concept7_motion};
    use crate::state::{
        AudioStream, KodoFrameState, VOL_ARC_CX, VOL_ARC_CY, VOL_ARC_HALF_ANGLE, VOL_ARC_RADIUS,
        VolHudPhase, perceptual_volume_taper,
    };

    let m = concept7_motion(VolHudPhase::Shown, 1.0, 1.0);
    let mut f = KodoFrameState {
        vol_phase: VolHudPhase::Shown,
        vol_anim_t: 1.0,
        vol_alpha: 1.0,
        vol_stream: AudioStream::Music,
        vol_norm: 0.22, // realistic cruising volume (22% linear -> ~36% tapered)
        vol_remembered_norm: 0.22,
        vol_pearl_w: 1.0, // Daylight Pearl (100% flat, zero halo, zero quarter dashes)
        vol_mute_s: 0.0,
        vol_muted: false,
        ..KodoFrameState::default()
    };

    let mut pearl_arc = RibbonBatcher::new(16_384);
    pearl_arc.push_volume_crescent(&f, &m);
    let p_verts = pearl_arc.vertices();
    assert!(!p_verts.is_empty());

    // Macro crescent spans y ≈ 44..436 (±10px half-stroke -> y_min ~ 34, y_max ~ 446)
    let min_y = p_verts.iter().map(|v| v.y).fold(f32::INFINITY, f32::min);
    let max_y = p_verts
        .iter()
        .map(|v| v.y)
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        min_y < 40.0 && max_y > 440.0,
        "Macro 20px right crescent must span full y=44..436 (got y={min_y:.1}..{max_y:.1})"
    );
    // Zero quarter-tick dashes inside the inner crescent curve: minimum x of crescent geometry
    // must be >= inner edge of 20px stroke (1142 - 404 - 11 = 727px), never protruding inward!
    let min_x = p_verts.iter().map(|v| v.x).fold(f32::INFINITY, f32::min);
    assert!(
        min_x >= 726.0,
        "Macro crescent must have ZERO inward quarter-tick dashes (min_x={min_x:.1})"
    );

    // Night Smoked emits outer 36px halo + starlight bloom (more verts than 100% flat Pearl!)
    f.vol_pearl_w = 0.0;
    let mut night_arc = RibbonBatcher::new(16_384);
    night_arc.push_volume_crescent(&f, &m);
    assert!(
        night_arc.vertices().len() > p_verts.len(),
        "Night Smoked must include 36px outer halo & starlight bloom absent in flat Daylight Pearl"
    );

    // Verify tapered active tip height at 22% linear sits at ~36% up the 392px crescent
    let vis_22 = perceptual_volume_taper(0.22);
    let expected_ang =
        (std::f32::consts::PI - VOL_ARC_HALF_ANGLE) + vis_22 * (2.0 * VOL_ARC_HALF_ANGLE);
    let expected_tip_y = VOL_ARC_CY + expected_ang.sin() * VOL_ARC_RADIUS;
    assert!(
        expected_tip_y < 305.0 && expected_tip_y > 280.0,
        "22% linear cruising volume must taper up to y~295 (~36% visual fill), got {expected_tip_y:.1}"
    );
    let _ = VOL_ARC_CX;

    // 56px floating icon centered around (674, 240) cleanly clear of both x<=550 and x>=728 arc
    f.vol_pearl_w = 1.0;
    let mut icon = RibbonBatcher::new(8_192);
    icon.push_volume_stream_icon(&f, &m);
    let i_verts = icon.vertices();
    let ix_min = i_verts.iter().map(|v| v.x).fold(f32::INFINITY, f32::min);
    let ix_max = i_verts
        .iter()
        .map(|v| v.x)
        .fold(f32::NEG_INFINITY, f32::max);
    let iy_min = i_verts.iter().map(|v| v.y).fold(f32::INFINITY, f32::min);
    let iy_max = i_verts
        .iter()
        .map(|v| v.y)
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        ix_min > 635.0 && ix_max < 720.0,
        "56px floating icon at (674, 240) must stay cleanly clear of arc (x={ix_min:.1}..{ix_max:.1})"
    );
    assert!(
        (iy_max - iy_min) > 40.0,
        "56px floating icon must be noticeably larger than legacy 40px icon (h={:.1})",
        iy_max - iy_min
    );
}

#[test]
fn drive10_cold_boot_reveal_gates_warm_next_deferred_and_nav_music_muted_badge() {
    use crate::renderer::geometry::{RibbonBatcher, concept7_motion};
    use crate::state::{AudioStream, KodoFrameState, KodoInput, Screen, VolHudPhase};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Cold-boot Frame 0 (pure #000000): 0 shaders compiled, warm_next_deferred() strictly blocked!
    engine.arm_cold_boot_reveal();
    assert!(is_pure_black_frame(engine.frame()));
    renderer.render_frame(&engine, 0);
    assert_eq!(renderer.last_stats().draw_calls, 0);
    assert_eq!(renderer.compiled_shader_count(), 0);
    assert!(
        !renderer.warm_next_deferred(),
        "warm_next_deferred() MUST NOT run on cold-boot Frame 0 (wake == 0)"
    );
    assert_eq!(renderer.compiled_shader_count(), 0);

    // 2. Begin cold-boot reveal (`wake` ramps 0.0 -> 1.0 over 520 ms 4-stage First Breath):
    //    - Home fast-path pre-warms the 6 core Home shaders (`ribbon`, `msdf`, `blit_2d`, `mercury`,
    //      `composite`, `mist`) + `fbo_mist`/`fbo_backdrop` (~7-11 ms warm Mesa 24.0.9 cache) so
    //      real atmospheric mist halo renders right from Frame 1 with zero delayed pop-in.
    //    - Across EVERY single frame where `wake < 0.999` (including 0.96..0.999!), calling
    //      `warm_next_deferred()` MUST return `false` and compile ZERO additional shaders!
    engine.begin_cold_boot_reveal();
    now += dt as f64;
    engine.step(dt, now);
    assert!(engine.frame().wake > 0.001 && engine.frame().wake < 0.25);
    renderer.render_frame(&engine, 0);
    let core_shader_count = renderer.compiled_shader_count();
    assert_eq!(
        core_shader_count, 6,
        "Home fast-path Frame 1 must compile the 6 core Home shaders (ribbon, msdf, blit_2d, mercury, composite, mist), got {core_shader_count}"
    );
    assert!(!renderer.warm_next_deferred());

    let mut saw_high_wake_ramp = false;
    for _ in 0..80 {
        now += dt as f64;
        engine.step(dt, now);
        let w = engine.frame().wake;
        renderer.render_frame(&engine, 0);
        if w < 0.999 {
            if w >= 0.96 {
                saw_high_wake_ramp = true;
            }
            assert!(
                !renderer.warm_next_deferred(),
                "warm_next_deferred() MUST NOT execute while wake is still ramping (wake={w:.4})"
            );
            assert_eq!(
                renderer.compiled_shader_count(),
                core_shader_count,
                "zero deferred shaders may compile during wake reveal (wake={w:.4})"
            );
        } else {
            break;
        }
    }
    assert!(
        saw_high_wake_ramp,
        "test must exercise the 0.96..0.999 tail of the wake reveal ramp"
    );
    assert!(engine.frame().wake >= 0.999);

    // 3. Post-reveal settle window (2 calm settled frames = ~33 ms): deferred warming stays gated
    //    on the first >= 0.999 frame, then activates cleanly on frame 2 so all shaders/FBOs/VBOs
    //    finish warming in ~230 ms BEFORE `/init` releases `mmcblk0p4 remount,rw` & `mzd-vpu`!
    for settle_i in 0..1 {
        assert!(
            !renderer.warm_next_deferred(),
            "warm_next_deferred() must wait through post-reveal settle frame {settle_i}"
        );
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert!(
        renderer.warm_next_deferred(),
        "warm_next_deferred() must run cleanly once Home is fully revealed and settled"
    );

    // 4. Opening Volume HUD or starting a screen transition immediately pauses deferred warming
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 25,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(
        !renderer.warm_next_deferred(),
        "warm_next_deferred() must pause while Volume HUD is active"
    );

    // Dismiss Volume HUD -> deferred warming resumes and reaches 100% warmed cleanly
    for _ in 0..160 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert_eq!(engine.frame().vol_phase, VolHudPhase::Hidden);
    renderer.render_frame(&engine, 0);
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());

    // 5. Nav Volume HUD with `music_muted == true` renders the subtle muted-speaker micro-badge
    //    beneath the 56px Nav arrow (still clear of the crescent arc and within GC2000 125k px budget!)
    let m = concept7_motion(VolHudPhase::Shown, 1.0, 1.0);
    let mut nav_f = KodoFrameState {
        screen: Screen::Home,
        vol_phase: VolHudPhase::Shown,
        vol_anim_t: 1.0,
        vol_alpha: 1.0,
        vol_stream: AudioStream::Nav,
        vol_norm: 0.65,
        vol_remembered_norm: 0.65,
        vol_muted: false,
        music_muted: false,
        ..KodoFrameState::default()
    };
    let mut nav_unmuted = RibbonBatcher::new(8_192);
    nav_unmuted.push_volume_stream_icon(&nav_f, &m);
    let unmuted_count = nav_unmuted.vertices().len();

    nav_f.music_muted = true;
    let mut nav_muted_music = RibbonBatcher::new(8_192);
    nav_muted_music.push_volume_stream_icon(&nav_f, &m);
    let muted_verts = nav_muted_music.vertices();
    assert!(
        muted_verts.len() > unmuted_count,
        "Nav HUD with music_muted=true must emit secondary muted-speaker badge"
    );
    let max_x = muted_verts
        .iter()
        .map(|v| v.x)
        .fold(f32::NEG_INFINITY, f32::max);
    let max_y = muted_verts
        .iter()
        .map(|v| v.y)
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_x < 720.0,
        "Nav + Music-muted badge must stay clear of crescent (max_x={max_x:.1})"
    );
    assert!(
        max_y > 285.0 && max_y < 310.0,
        "Music-muted badge must sit cleanly below Nav arrow (max_y={max_y:.1})"
    );
}

#[test]
fn settled_home_with_valid_bokeh_skips_bg_carplay_dmabuf_bind_and_resumes_instantly() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    let mut engine = KodoEngine::new_live();
    let mut now = 0.0f64;
    let dt = 1.0 / 60.0;

    // 1. Before any CarPlay texture / bokeh exists: NEVER skip binding!
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(!renderer.should_skip_bg_carplay_bind());

    // 2. First external CarPlay frame binds on settled Home -> captures bokeh -> skip-bind activates!
    renderer.set_external_carplay_texture(Some((77, true)));
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    assert!(
        renderer.last_stats().kawase_ran,
        "first Home frame captures fresh bokeh"
    );
    assert!(
        renderer.should_skip_bg_carplay_bind(),
        "settled Home with valid bokeh must allow skipping redundant bg DMABUF binds"
    );

    // 3. Scrolling Home carousel stops (Gate 3B drag) & opening Volume HUD keep skip-bind active!
    engine.handle_input(KodoInput::CommanderRotate(1), now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(renderer.should_skip_bg_carplay_bind());

    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 25,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(renderer.should_skip_bg_carplay_bind());

    // 4. Tapping CarPlay immediately disables skip-bind on frame 0 so next VSync binds latest IDR!
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(
        !renderer.should_skip_bg_carplay_bind(),
        "switching Home -> CarPlay must immediately re-enable DMABUF binding"
    );

    // 5. Reverse or CarPlay disconnect immediately disables skip-bind too
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    assert!(renderer.should_skip_bg_carplay_bind());

    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(!renderer.should_skip_bg_carplay_bind());

    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    for _ in 0..90 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    assert!(renderer.should_skip_bg_carplay_bind());

    renderer.reset_carplay_to_black();
    assert!(!renderer.should_skip_bg_carplay_bind());
}

#[test]
fn v1_silicon_p0_cold_reverse_boot_compiles_only_composite_zero_home_mist_kawase_msdf() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    assert_eq!(renderer.compiled_shader_count(), 0);

    // 1. Cold respawn directly into Reverse (warming up first) + warm_reverse_path()
    let mut engine = KodoEngine::new_live();
    engine.enter_cold_reverse_boot(false, true);
    renderer.warm_reverse_path();
    assert_eq!(
        renderer.compiled_shader_count(),
        1,
        "warm_reverse_path() must compile ONLY the single-pass composite shader"
    );
    assert!(renderer.composite.is_ready());
    assert!(renderer.mist.is_uninit());
    assert!(renderer.kawase.is_uninit());
    assert!(renderer.ribbon_prog.is_uninit());
    assert!(renderer.mercury.is_uninit());
    assert!(renderer.msdf_prog.is_uninit());
    assert!(renderer.fbo_mist.is_uninit());
    assert!(renderer.fbo_blur_abc.is_uninit());
    assert!(renderer.tex_msdf.is_uninit());

    // 2. Frame 0 during WarmingUpBlack clears pure black with 0 Home/MSDF shader compiles!
    renderer.render_frame(&engine, 0);
    assert_eq!(renderer.compiled_shader_count(), 1);
    assert_eq!(renderer.last_stats().draw_calls, 0);
    assert!(!renderer.last_stats().kawase_ran);

    // 3. Frame 1 once ADV7182 locks: snaps alpha=1.0 and draws single-pass composite with ZERO
    //    mist/kawase/Home/MSDF compiles and ZERO FBO allocations (eliminates 643 ms GC2000 stall!)
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        0.016,
    );
    engine.step(1.0 / 60.0, 0.032);
    assert_eq!(engine.frame().reverse_video_alpha, 1.0);
    renderer.render_frame(&engine, 0);
    assert_eq!(
        renderer.compiled_shader_count(),
        1,
        "cold Reverse Frame 1 must compile ZERO extra shaders beyond pre-warmed composite"
    );
    assert!(renderer.mist.is_uninit());
    assert!(renderer.kawase.is_uninit());
    assert!(renderer.msdf_prog.is_uninit());
    assert!(renderer.fbo_mist.is_uninit());
    assert!(renderer.fbo_blur_abc.is_uninit());
    assert!(renderer.tex_msdf.is_uninit());
    assert_eq!(renderer.last_stats().fullscreen_passes, 1);
    assert_eq!(renderer.last_stats().fullscreen_blended_passes, 0);
    assert!(!renderer.last_stats().kawase_ran);
}

#[test]
fn b3_usb_modal_over_live_ext_carplay_runs_single_kawase_and_zero_blended_fullscreen_passes() {
    use crate::state::{KodoInput, Screen, SystemLifecycleUiState, UsbOsBundleUi};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    engine.set_system_lifecycle(SystemLifecycleUiState::default());
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Settle on live crisp external-OES CarPlay (simulating CODA960 DMABUF video).
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    renderer.set_external_carplay_texture(Some((77, true)));
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
    }
    assert_eq!(engine.frame().screen, Screen::CarPlay);
    assert!(engine.frame().cp_unblur >= 0.999);
    renderer.render_frame(&engine, 0);
    let crisp = renderer.last_stats();
    assert_eq!(crisp.fullscreen_passes, 1);
    assert_eq!(crisp.fullscreen_blended_passes, 0);
    assert!(!crisp.kawase_ran);

    // 2. Plug in verified USB bundle over live CarPlay -> MUST capture 28px Dual-Kawase blur
    //    AT MOST ONCE, NEVER stack Kawase + COMPOSITE_EXT on the same VSync, and keep
    //    fullscreen_passes <= 1 & fullscreen_blended_passes == 0 on EVERY frame!
    let bundle = UsbOsBundleUi::new("Greenlight", "2.1.0", "sha256-b3-gc2000", true);
    engine.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), now);
    let mut kawase_runs = 0u32;
    for frame_i in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        // Simulate incoming 60 Hz CarPlay video frames while B3 modal is open!
        renderer.set_external_carplay_texture(Some((77, true)));
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        if st.kawase_ran {
            kawase_runs += 1;
        }
        assert!(
            st.fullscreen_passes <= 1,
            "B3 modal frame {frame_i} blew GC2000 fullscreen pass budget: {st:?}"
        );
        assert_eq!(
            st.fullscreen_blended_passes, 0,
            "B3 modal frame {frame_i} must use Pass-3 non-blended radial scrim (0 blended fullscreen passes): {st:?}"
        );
        assert!(
            !(st.kawase_ran && st.sampled_ext_carplay_composite),
            "B3 modal frame {frame_i} stacked 4-pass Kawase + NV12 COMPOSITE_EXT on one VSync: {st:?}"
        );
    }
    assert_eq!(
        kawase_runs, 1,
        "B3 USB modal over live CarPlay must capture Kawase blur EXACTLY ONCE (got {kawase_runs})"
    );
    let settled = renderer.last_stats();
    assert!(settled.ribbon_verts > 0 && settled.text_verts > 0);
    assert!(!settled.kawase_ran);
    assert_eq!(settled.active_ui_planes, 0);
}

#[test]
fn bt_pairing_emblem_hides_wireless_waves_when_expired() {
    use crate::state::{HardKey, KodoInput, Screen, StandbyMode};

    // 1. Direct RibbonBatcher proof: when `active == false`, emit ONLY the soft ambient glow +
    //    Bluetooth rune polyline (zero wireless side-wave arcs across any timestamp). When
    //    `active == true`, emit the 4 side radio arcs (2 waves x 2 sides x 12 segments x 6 verts).
    let cx = 400.0f32;
    let cy = 142.0f32;
    let scale = 1.26f32;
    let rgb = [0.745, 0.800, 0.870];
    let alpha = 1.0f32;
    let expected_four_wave_arcs_verts = 4 * 12 * 6;

    let mut baseline = RibbonBatcher::new(4_096);
    baseline.push_radial_glow(
        cx,
        cy,
        46.0 * scale,
        0.085,
        [rgb[0], rgb[1], rgb[2], (0.14 + 0.12 * 0.2) * alpha],
    );
    let rune = [
        (cx - 10.0 * scale, cy + 10.0 * scale),
        (cx + 10.0 * scale, cy - 10.0 * scale),
        (cx, cy - 20.0 * scale),
        (cx, cy + 20.0 * scale),
        (cx + 10.0 * scale, cy + 10.0 * scale),
        (cx - 10.0 * scale, cy - 10.0 * scale),
    ];
    baseline.push_map_polyline(
        &rune,
        2.2 * scale,
        None,
        [rgb[0], rgb[1], rgb[2], (0.88 + 0.12 * 0.2) * alpha],
        true,
    );
    let baseline_verts = baseline.vertices().len();
    assert!(baseline_verts > 6, "baseline must contain glow + BT rune");

    for &t_sec in &[0.0f32, 0.5, 1.25, 12.0] {
        let mut expired = RibbonBatcher::new(4_096);
        expired.push_bt_pairing_emblem(cx, cy, scale, t_sec, false, rgb, alpha);
        assert_eq!(
            expired.vertices().len(),
            baseline_verts,
            "expired BT emblem at t={t_sec} must emit zero side radio wave arcs"
        );
    }

    let mut active = RibbonBatcher::new(4_096);
    active.push_bt_pairing_emblem(cx, cy, scale, 0.5, true, [0.490, 0.827, 0.988], alpha);
    assert_eq!(
        active.vertices().len(),
        baseline_verts + expected_four_wave_arcs_verts,
        "active BT emblem at t=0.5 must emit all 4 side radio wave arcs"
    );

    // 2. Full KodoRenderer proof across BOTH screens that call `push_bt_pairing_emblem`:
    //    (a) In-place Home Pairing Horizon (`renderer/home.rs`)
    //    (b) `Screen::CarPlayStandby` in `StandbyMode::Pairing` (`renderer/standby.rs`)
    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    let dt = 1.0 / 60.0;

    // 2a. Home Pairing Horizon: open Pair Phone, settle at t_sec where both waves emit, compare
    //     active vs expired (and verify natural 120 s countdown expiry + Pair Again recovery).
    let mut home_eng = KodoEngine::new_live();
    let mut now = 0.0f64;
    for _ in 0..90 {
        now += dt as f64;
        home_eng.step(dt, now);
    }
    home_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert!(home_eng.frame().pairing_horizon_open);
    assert!(home_eng.frame().pairing_active);
    for _ in 0..90 {
        now += dt as f64;
        home_eng.step(dt, now);
    }
    // Step until both wave phases are well inside their visible smoothstep envelope
    while {
        let t = home_eng.frame().time_s;
        let p0 = (t * 0.55).rem_euclid(1.0);
        let p1 = (t * 0.55 + 0.5).rem_euclid(1.0);
        !(p0 > 0.10 && p0 < 0.85 && p1 > 0.10 && p1 < 0.85)
    } {
        now += dt as f64;
        home_eng.step(dt, now);
    }

    // Isolate the emblem waves by setting remaining_s = 0.0 (progress whisper already 0 verts)
    home_eng.set_pairing_state(true, 0.0, false, "Mazda Greenlight");
    renderer.render_frame(&home_eng, 0);
    let home_active_no_prog = renderer.last_stats();

    home_eng.set_pairing_state(false, 0.0, true, "Mazda Greenlight");
    assert!(!home_eng.frame().pairing_active);
    assert!(home_eng.frame().pairing_expired);
    renderer.render_frame(&home_eng, 0);
    let home_expired = renderer.last_stats();
    assert_eq!(
        home_active_no_prog.ribbon_verts - home_expired.ribbon_verts,
        expected_four_wave_arcs_verts,
        "Home Pairing Horizon must drop exact 4 wireless wave arcs ({expected_four_wave_arcs_verts} verts) when expired"
    );
    assert!(
        home_expired.ribbon_verts > 0 && home_expired.text_verts > 0,
        "expired Home Pairing Horizon must keep calm BT rune, expired copy, and Pair Again CTA"
    );

    // Pressing Pair Again resumes active pairing and restores the wireless wave arcs
    home_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert!(home_eng.frame().pairing_active);
    assert!(!home_eng.frame().pairing_expired);
    renderer.render_frame(&home_eng, 0);
    let home_resumed = renderer.last_stats();
    assert!(
        home_resumed.ribbon_verts >= home_expired.ribbon_verts + expected_four_wave_arcs_verts,
        "Pair Again on Home Pairing Horizon must restore wireless wave arcs"
    );

    // 2b. CarPlayStandby::Pairing: enter standby pairing with zero paired phones, settle, expire!
    let mut standby_eng = KodoEngine::new_live();
    let mut s_now = 0.0f64;
    for _ in 0..90 {
        s_now += dt as f64;
        standby_eng.step(dt, s_now);
    }
    standby_eng.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), s_now);
    standby_eng.set_pairing_state(true, 120.0, false, "Mazda Greenlight");
    for _ in 0..90 {
        s_now += dt as f64;
        standby_eng.step(dt, s_now);
    }
    while {
        let t = standby_eng.frame().time_s;
        let p0 = (t * 0.55).rem_euclid(1.0);
        let p1 = (t * 0.55 + 0.5).rem_euclid(1.0);
        !(p0 > 0.10 && p0 < 0.85 && p1 > 0.10 && p1 < 0.85)
    } {
        s_now += dt as f64;
        standby_eng.step(dt, s_now);
    }
    assert_eq!(standby_eng.frame().screen, Screen::CarPlayStandby);
    assert_eq!(standby_eng.frame().standby_mode, StandbyMode::Pairing);

    standby_eng.set_pairing_state(true, 0.0, false, "Mazda Greenlight");
    renderer.render_frame(&standby_eng, 0);
    let standby_active_no_prog = renderer.last_stats();

    standby_eng.set_pairing_state(false, 0.0, true, "Mazda Greenlight");
    assert!(!standby_eng.frame().pairing_active);
    assert!(standby_eng.frame().pairing_expired);
    renderer.render_frame(&standby_eng, 0);
    let standby_expired = renderer.last_stats();
    assert_eq!(
        standby_active_no_prog.ribbon_verts - standby_expired.ribbon_verts,
        expected_four_wave_arcs_verts,
        "CarPlayStandby::Pairing must drop exact 4 wireless wave arcs ({expected_four_wave_arcs_verts} verts) when expired"
    );
    assert!(
        standby_expired.ribbon_verts > 0 && standby_expired.text_verts > 0,
        "expired CarPlayStandby::Pairing must keep calm BT rune, expired copy, and Pair Again CTA"
    );
}

#[test]
fn walkup3_home_scroll_with_carplay_blur_zero_kawase_skips_mist_and_gates_deferred_warm() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Reveal Home completely (populates `mist_valid = true`).
    for _ in 0..110 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert!(engine.frame().wake >= 0.999);

    // 2. Connect live external CarPlay -> render crisp CarPlay -> return to Home to capture 1-shot bokeh.
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    renderer.set_external_carplay_texture(Some((77, true)));
    for _ in 0..40 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    let mut entry_kawase = 0u32;
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        if renderer.last_stats().kawase_ran {
            entry_kawase += 1;
        }
    }
    assert_eq!(
        entry_kawase, 1,
        "CarPlay -> Home must capture bokeh exactly once"
    );
    assert!(
        renderer.should_skip_bg_carplay_bind(),
        "settled Home with valid frozen bokeh must skip background CarPlay DMABUF rebinds"
    );

    // 3. Scroll Home across ALL 4 stops (0 -> 1 -> 2 -> 3 -> 0) and back again while live CarPlay
    //    stays connected in background:
    //    - ZERO Kawase re-triggers on returning to Stop 0!
    //    - ZERO mist FBO resolves during active scroll frames!
    //    - ZERO deferred shader compiles mid-scroll!
    let mut scroll_kawase = 0u32;
    let mut scroll_mist_during_motion = 0u32;
    let mut scroll_warm_during_motion = 0u32;
    for step_delta in [1i8, 1, 1, -1, -1, -1, 3, -3] {
        engine.handle_input(KodoInput::CommanderRotate(step_delta), now);
        for _ in 0..18 {
            renderer.set_external_carplay_texture(Some((88, true)));
            now += dt as f64;
            engine.step(dt, now);
            let f = engine.frame().clone();
            let mid_scroll = (f.home_scroll - f.home_scroll.round()).abs() > 0.01
                || f.home_scroll_vel.abs() > 0.1;
            renderer.render_frame(&engine, 0);
            let st = renderer.last_stats();
            if st.kawase_ran {
                scroll_kawase += 1;
            }
            if mid_scroll {
                if st.mist_ran {
                    scroll_mist_during_motion += 1;
                }
                if renderer.warm_next_deferred() {
                    scroll_warm_during_motion += 1;
                }
            }
        }
    }
    assert_eq!(
        scroll_kawase, 0,
        "Home scrolling onto Stop 0 with CarPlay blur MUST run 0 Kawase passes"
    );
    assert!(
        scroll_mist_during_motion > 0,
        "Wave 12: Active Home scrolling keeps 160x96 mist LIVE at 30 Hz (zero debounce snap!)"
    );
    assert_eq!(
        scroll_warm_during_motion, 0,
        "warm_next_deferred() MUST NOT compile shaders during active Home scrolling"
    );

    // 4. Enter Settings & FM while CarPlay stays backgrounded: `should_skip_bg_carplay_bind()`
    //    must stay true on non-CarPlay native screens, and returning to Home runs 0 Kawase!
    for native_screen in [Screen::Settings, Screen::Fm, Screen::Home] {
        engine.handle_input(KodoInput::GoScreen(native_screen), now);
        for _ in 0..35 {
            now += dt as f64;
            engine.step(dt, now);
            renderer.render_frame(&engine, 0);
            assert!(
                !renderer.last_stats().kawase_ran,
                "switching to {native_screen:?} with valid frozen bokeh must run 0 Kawase passes"
            );
        }
        assert!(
            renderer.should_skip_bg_carplay_bind(),
            "{native_screen:?} with valid frozen bokeh must skip background CarPlay DMABUF binds"
        );
    }

    // 5. After settling calmly on Home past the spring decay + 12-frame post-scroll hold,
    //    `warm_next_deferred()` resumes cleanly!
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert!(
        renderer.warm_next_deferred() || renderer.is_all_warmed(),
        "warm_next_deferred() must resume cleanly once Home scroll has settled"
    );
}

#[test]
fn walkup3_stop_pairing_never_flashes_discoverability_paused_while_timeout_does() {
    use crate::state::{HardKey, KodoInput};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let dt = 1.0 / 60.0;

    let make_settled_pairing_home = || {
        let mut eng = KodoEngine::new_live();
        let mut now = 0.0f64;
        for _ in 0..90 {
            now += dt as f64;
            eng.step(dt, now);
        }
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
        for _ in 0..90 {
            now += dt as f64;
            eng.step(dt, now);
        }
        assert!(eng.frame().pairing_horizon_open);
        assert!(eng.frame().pairing_active);
        (eng, now)
    };

    // Branch A: real 120 s timeout expiry -> hides the 2 instruction lines (`<= 3` lines total:
    // `"Pair Phone"` + `"Pairing timed out"` + `"Pair Again"`, 37 glyphs = 222-240 verts) and
    // hides the wireless waves!
    let (mut eng_active, _) = make_settled_pairing_home();
    renderer.render_frame(&eng_active, 0);
    let active_stats = renderer.last_stats();

    let (mut eng_expired, _) = make_settled_pairing_home();
    eng_expired.set_pairing_state(false, 0.0, true, "Mazda Greenlight");
    assert!(eng_expired.frame().pairing_expired);
    renderer.render_frame(&eng_expired, 0);
    let expired_stats = renderer.last_stats();
    assert!(
        expired_stats.text_verts + 120 <= active_stats.text_verts,
        "Expired pairing must hide the 2 instruction lines (<= 3 lines total; expired={} vs active={})",
        expired_stats.text_verts,
        active_stats.text_verts
    );

    // Branch B: user presses Stop -> pairing_active=false, pairing_expired=false!
    // During the entire ~250 ms fade-out (while pair_vis > 0.01), instruction lines stay calm
    // (no layout jump!) and `"Pairing timed out"` + `"Pair Again"` NEVER render (`stop_f0` omits
    // the countdown + `"Stop"` CTA relative to `active_stats`, and never jumps to `expired_stats`).
    let (mut eng_stop, mut now) = make_settled_pairing_home();
    eng_stop.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert!(!eng_stop.frame().pairing_active);
    assert!(!eng_stop.frame().pairing_expired);
    assert!(!eng_stop.frame().pairing_horizon_open);

    // Frame 0 right after Stop (pairing_morph_s is still ~0.99 -> full pairing layer visible,
    // underlying Home still faded out):
    renderer.render_frame(&eng_stop, 0);
    let stop_f0 = renderer.last_stats();
    assert!(
        stop_f0.text_verts < active_stats.text_verts
            && stop_f0.text_verts > expired_stats.text_verts + 100,
        "Stop fade-out must drop Stop/countdown while preserving calm non-expired layout (stop_f0={} active={} expired={})",
        stop_f0.text_verts,
        active_stats.text_verts,
        expired_stats.text_verts
    );
    // Across the entire ~250 ms fade-out: pairing_expired stays false and never flashes expired copy!
    for _ in 0..25 {
        now += dt as f64;
        eng_stop.step(dt, now);
        assert!(
            !eng_stop.frame().pairing_expired,
            "Stop fade-out must never flip pairing_expired=true"
        );
        renderer.render_frame(&eng_stop, 0);
        let st = renderer.last_stats();
        if eng_stop.frame().dive_s >= 0.75 {
            assert_eq!(
                st.text_verts, stop_f0.text_verts,
                "Stop fade-out frame must never flash expired copy or layout jump (st={} vs stop_f0={})",
                st.text_verts, stop_f0.text_verts
            );
        }
    }

    // 2. CarPlayStandby::Pairing: same invariant on Stop vs timeout expiry (<= 3 lines on expiry)!
    let make_settled_standby = || {
        let mut sb = KodoEngine::new_live();
        let mut s_now = 0.0f64;
        for _ in 0..90 {
            s_now += dt as f64;
            sb.step(dt, s_now);
        }
        sb.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), s_now);
        sb.set_pairing_state(true, 120.0, false, "Mazda Greenlight");
        for _ in 0..90 {
            s_now += dt as f64;
            sb.step(dt, s_now);
        }
        sb
    };
    let sb_active_eng = make_settled_standby();
    renderer.render_frame(&sb_active_eng, 0);
    let sb_active = renderer.last_stats();

    let mut sb = make_settled_standby();
    sb.set_pairing_state(false, 0.0, true, "Mazda Greenlight");
    renderer.render_frame(&sb, 0);
    let sb_expired = renderer.last_stats();

    let mut sb_stop = make_settled_standby();
    sb_stop.set_pairing_state(false, 0.0, false, "Mazda Greenlight");
    renderer.render_frame(&sb_stop, 0);
    let sb_stopped = renderer.last_stats();
    assert!(
        sb_expired.text_verts + 120 <= sb_active.text_verts
            && sb_stopped.text_verts > sb_expired.text_verts + 100
            && sb_stopped.text_verts < sb_active.text_verts,
        "CarPlayStandby expiry must hide instructions (<= 3 lines) while Stop keeps calm fade (active={} stopped={} expired={})",
        sb_active.text_verts,
        sb_stopped.text_verts,
        sb_expired.text_verts
    );
    let _ = &mut eng_active;
}

#[test]
fn walkup3_bt_acl_shows_connecting_with_wifi_hint_and_connected_strictly_on_carplay_live() {
    use crate::state::{
        CARPLAY_PAIRED_START, KodoInput, PairedDeviceUi, SettingCategoryId, SettingKind,
    };

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;
    for _ in 0..100 {
        now += dt as f64;
        eng.step(dt, now);
    }

    // 1. Raw BlueZ ACL up (`connected=true`) while `!carplay_live` (pre-CarPlay iPhone popup phase):
    //    MUST show Connecting (NOT Connected!), and render the calm Wi-Fi handoff hint!
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", true, false)]);
    assert!(!eng.frame().carplay_live);
    assert!(
        !eng.is_device_carplay_connected(0),
        "raw BT ACL without carplay_live must NEVER report Connected"
    );
    assert!(
        eng.is_device_carplay_connecting(0),
        "raw BT ACL without carplay_live must report Connecting"
    );
    let cp_cat = eng
        .settings_cats()
        .iter()
        .find(|c| c.id == SettingCategoryId::CarPlay)
        .expect("Phones category");
    match cp_cat.rows[CARPLAY_PAIRED_START].kind {
        SettingKind::Action { hint, .. } => assert_eq!(hint.as_str(), "Connecting…"),
        other => panic!("expected Action row, got {other:?}"),
    }
    renderer.render_frame(&eng, 0);
    let bt_acl_connecting_verts = renderer.last_stats().text_verts;

    // 2. BT ACL drops while user taps "Use CarPlay" on iPhone (`connected=false`, `connecting=true`):
    //    Home Stop 0 stays cleanly on "Connecting…" + Wi-Fi handoff hint (zero bounce!).
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, true)]);
    assert!(!eng.is_device_carplay_connected(0));
    assert!(eng.is_device_carplay_connecting(0));
    renderer.render_frame(&eng, 0);
    let bt_drop_connecting_verts = renderer.last_stats().text_verts;
    assert_eq!(
        bt_acl_connecting_verts, bt_drop_connecting_verts,
        "BT ACL drop during iPhone popup must NOT bounce Connected <-> Connecting"
    );

    // 3. Live CarPlay comes up (`carplay_live=true`), then Apple sends DISABLE_BLUETOOTH (`connected=false`):
    //    MUST report Connected cleanly AND drop the pre-CarPlay Wi-Fi hint!
    eng.disarm_boot_auto_launch();
    eng.handle_input(
        KodoInput::CarPlayDeviceName(crate::state::StackStr::from_str_trunc("Alex's iPhone")),
        now,
    );
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, false)]);
    assert!(eng.frame().carplay_live);
    assert!(
        eng.is_device_carplay_connected(0),
        "live CarPlay must remain Connected even after iOS DISABLE_BLUETOOTH drops BT ACL"
    );
    assert!(!eng.is_device_carplay_connecting(0));
    let cp_cat2 = eng
        .settings_cats()
        .iter()
        .find(|c| c.id == SettingCategoryId::CarPlay)
        .expect("Phones category");
    match cp_cat2.rows[CARPLAY_PAIRED_START].kind {
        SettingKind::Action { hint, .. } => assert_eq!(hint.as_str(), "Connected  ›"),
        other => panic!("expected Action row, got {other:?}"),
    }
    renderer.render_frame(&eng, 0);
    let live_connected_verts = renderer.last_stats().text_verts;
    assert!(
        bt_acl_connecting_verts > live_connected_verts
            && bt_acl_connecting_verts < live_connected_verts + 100,
        "Connecting state must show clean 'Starting CarPlay…' without verbose iPhone hint (connecting={} vs connected={})",
        bt_acl_connecting_verts,
        live_connected_verts
    );
}

#[test]
fn walkup4_two_shader_fast_frame1_and_pipelined_2pass_carplay_transitions() {
    use crate::state::{KodoInput, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Wave 12 Cohesive Frame 1: Frame 0 black (0 shaders), `warm_home_fast_path()` pre-warms
    //    the 6 core Home shaders + `fbo_mist`/`fbo_backdrop` + `mist_fade = 1.0` (~7-11 ms warm
    //    Mesa 24.0.9 cache) so real atmospheric mist halo renders right from Frame 1 (ZERO delayed
    //    halo pop-in!) while blocking all deferred shaders during the 520 ms 4-stage reveal!
    eng.arm_cold_boot_reveal();
    renderer.render_frame(&eng, 0);
    assert_eq!(renderer.compiled_shader_count(), 0);

    renderer.warm_home_fast_path();
    assert_eq!(
        renderer.compiled_shader_count(),
        6,
        "warm_home_fast_path must pre-warm the 6 core Home shaders (ribbon, msdf, blit_2d, mercury, composite, mist)"
    );
    eng.begin_cold_boot_reveal();
    let mut saw_real_mist_frame1 = false;
    for frame_i in 0..80 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert_eq!(
            renderer.compiled_shader_count(),
            6,
            "zero deferred shaders may compile during 520 ms First Breath reveal"
        );
        assert!(
            st.blended_ribbon_px <= 125_000,
            "Home reveal must stay <= 125k blended ribbon px on GC2000 (got {})",
            st.blended_ribbon_px
        );
        assert!(
            !st.used_fast_home_clear,
            "Wave 12 pre-warmed Home Frame 1 must paint real mist halo (no fast_home_clear pop-in)"
        );
        if frame_i == 0 && st.mist_ran {
            saw_real_mist_frame1 = true;
        }
        if eng.frame().wake >= 0.999 {
            break;
        }
    }
    assert!(
        saw_real_mist_frame1,
        "Home Frame 1 must execute real 160x96 mist pass immediately (zero delayed halo pop-in!)"
    );

    // 2. Post-reveal settle + deferred warming brings remaining blur/OES shaders + VBO slots +
    //    1x1 pre-draws online cleanly while keeping GC2000 blended_ribbon_px <= 125,000 px!
    for _ in 0..20 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        assert!(
            renderer.last_stats().blended_ribbon_px <= 125_000,
            "post-reveal settle exceeded 125k px (got {})",
            renderer.last_stats().blended_ribbon_px
        );
    }
    let mut warmed_steps = 0u32;
    while renderer.warm_next_deferred() {
        warmed_steps += 1;
    }
    assert!(
        warmed_steps >= 6 && renderer.is_all_warmed(),
        "deferred warmer must warm remaining shaders/FBOs/VBOs cleanly (steps={warmed_steps})"
    );
    for ramp_f in 0..10 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert!(
            st.blended_ribbon_px <= 125_000,
            "post-warm frame {ramp_f} exceeded 125k blended ribbon px (got {})",
            st.blended_ribbon_px
        );
    }
    assert!(!renderer.last_stats().used_fast_home_clear);

    // 3. Enter live external-OES CarPlay, settle, then exit `CarPlay -> Home`:
    //    - Frame 0: ONLY 1 Kawase pass (`K1` 160x96) + fast direct blit (`mist_ran == false`, `active_ui_planes == 0`)
    //    - Frame 1: ONLY 1 Kawase pass (`K2` 80x48) + `COMPOSITE_FRAG` blur-only dissolve (`sampled_ext == false`, ZERO plane pop!)
    //    - Mid-transition detach (`Stopped`) preserves blur with ZERO Kawase re-run & ZERO mist!
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    renderer.set_external_carplay_texture(Some((77, true)));
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..40 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.frame().cp_unblur >= 0.999);

    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    // Frame 0 of CarPlay -> Home: pipelined K1 ONLY!
    now += dt as f64;
    eng.step(dt, now);
    renderer.render_frame(&eng, 0);
    let f0 = renderer.last_stats();
    assert!(f0.kawase_ran);
    assert_eq!(
        f0.kawase_passes, 1,
        "Frame 0 of CarPlay -> Home must run strictly 1 offscreen Kawase pass (K1)"
    );
    assert!(!f0.mist_ran, "Frame 0 must freeze mist");
    assert_eq!(f0.fullscreen_passes, 1);
    assert_eq!(f0.fullscreen_blended_passes, 0);
    assert_eq!(f0.active_ui_planes, 0);

    // Frame 1 of CarPlay -> Home: pipelined K2 ONLY + 2D blur-only COMPOSITE_FRAG!
    now += dt as f64;
    eng.step(dt, now);
    renderer.render_frame(&eng, 0);
    let f1 = renderer.last_stats();
    assert_eq!(
        f1.kawase_passes, 1,
        "Frame 1 of CarPlay -> Home must run strictly 1 offscreen Kawase pass (K2)"
    );
    assert!(!f1.mist_ran, "Frame 1 must keep mist frozen");
    assert!(!f1.sampled_ext_carplay_composite);
    assert_eq!(f1.fullscreen_passes, 1);
    assert_eq!(f1.fullscreen_blended_passes, 0);

    // Simulate mid-transition DmabufIpcEvent::Stopped -> detach external texture cleanly!
    renderer.snapshot_carplay_blur_before_detach(0.0);
    renderer.set_external_carplay_texture(None);
    for frame_i in 2..40 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert_eq!(
            st.kawase_passes, 0,
            "frame {frame_i}: zero Kawase after K1+K2"
        );
        assert!(
            !st.mist_ran,
            "frame {frame_i}: mist must stay frozen throughout CarPlay -> Home & CarPlay-bokeh Home"
        );
        assert!(!st.sampled_ext_carplay_composite);
        assert_eq!(st.fullscreen_passes, 1);
        assert_eq!(st.fullscreen_blended_passes, 0);
    }

    // 4. Re-enter `Home -> CarPlay` once fresh IDR binds: unified 240 ms timeline over dedicated
    //    2-tex `UNBLUR_EXT_FRAG` — receding Home dissolves over p: 0..0.55 (active_ui_planes == 1,
    //    0 Kawase, 0 Mist), then pure 1-draw-call UNBLUR_EXT_FRAG for p >= 0.55!
    renderer.set_external_carplay_texture(Some((88, true)));
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    let mut saw_dissolve_ext = false;
    let mut saw_pure_unblur_ext = false;
    for _ in 0..25 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        let p = eng.frame().cp_unblur;
        if p > 0.001 && p < 0.999 {
            assert!(
                st.sampled_ext_carplay_composite,
                "Home -> CarPlay rack-focus unblur must use UNBLUR_EXT_FRAG"
            );
            assert_eq!(st.fullscreen_passes, 1);
            assert_eq!(st.fullscreen_blended_passes, 0);
            assert_eq!(st.kawase_passes, 0);
            assert!(!st.mist_ran);
            if p < crate::state::CARPLAY_ENTER_DISSOLVE_END {
                saw_dissolve_ext = true;
                assert_eq!(
                    st.active_ui_planes, 1,
                    "outgoing Home plane must recede cleanly over UNBLUR_EXT during p < 0.55"
                );
            } else {
                saw_pure_unblur_ext = true;
                assert_eq!(st.draw_calls, 1);
                assert_eq!(st.active_ui_planes, 0);
            }
        }
    }
    assert!(
        saw_dissolve_ext,
        "must render unified receding Home dissolve for p < 0.55"
    );
    assert!(
        saw_pure_unblur_ext,
        "must drop to 1-draw-call UNBLUR_EXT for p >= 0.55"
    );
}

#[test]
fn wave8_home_live_state_only_subtitles_and_clean_connecting_copy() {
    use crate::state::{AudioSource, KodoInput, PairedDeviceUi, Screen, UsbDriveState, UsbTrack};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    let step_settle = |eng: &mut KodoEngine, now: &mut f64| {
        for _ in 0..45 {
            *now += dt as f64;
            eng.step(dt, *now);
        }
    };

    // 1. Settings Stop 4: visible arc titles (`|i - 4| <= 2.2`) are Stop 2 ("Maps", 4) +
    //    Stop 3 ("Vehicle", 7) + Stop 4 ("Settings", 8) = 19 non-space glyphs (114 verts), with
    //    ZERO below-horizon subtitle ("Display · Audio · Vehicle" removed!).
    step_settle(&mut eng, &mut now);
    eng.handle_input(KodoInput::CommanderRotate(4), now); // Settings Stop 4
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let settings_verts = renderer.last_stats().text_verts;
    assert_eq!(
        settings_verts,
        19 * 6,
        "Settings Stop 4 must emit 0 below-horizon subtitle glyphs (got {settings_verts})"
    );

    // 2. Maps Stop 2 when idle / no pack: all 5 titles visible (`CarPlay` 7 + `FM Radio` 7 +
    //    `Maps` 4 + `Vehicle` 7 + `Settings` 8 = 33 glyphs = 198 verts), ZERO below-horizon subtitle!
    eng.handle_input(KodoInput::CommanderRotate(-2), now); // Maps Stop 2
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let maps_idle_verts = renderer.last_stats().text_verts;
    assert_eq!(
        maps_idle_verts,
        33 * 6,
        "idle Maps Stop 2 must emit 0 below-horizon subtitle glyphs (got {maps_idle_verts})"
    );

    // 3. USB Audio Stop 1 when empty (no tracks): stops 0..=3 visible (`CarPlay` 7 +
    //    `USB Audio` 8 + `Maps` 4 + `Vehicle` 7 = 26 glyphs = 156 verts), ZERO subtitle!
    eng.handle_input(KodoInput::CommanderRotate(-1), now); // Audio Stop 1
    eng.handle_input(KodoInput::SetAudioSource(AudioSource::Usb), now);
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let usb_empty_verts = renderer.last_stats().text_verts;
    assert_eq!(
        usb_empty_verts,
        26 * 6,
        "empty USB Audio Stop 1 must emit 0 below-horizon subtitle glyphs (got {usb_empty_verts})"
    );

    // Adding a live USB track DOES render a live subtitle cleanly!
    let track = UsbTrack::new(
        "Midnight Run",
        "Kodo",
        "Drive",
        "FLAC",
        210.0,
        42.0,
        0.7,
        118.0,
    );
    eng.set_usb_tracks(UsbDriveState::Ready, &[track]);
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let usb_live_verts = renderer.last_stats().text_verts;
    assert!(
        usb_live_verts > usb_empty_verts + 60,
        "active USB track must show live track subtitle (live={usb_live_verts}, empty={usb_empty_verts})"
    );

    // 4. FM Radio without RDS: stops 0..=3 titles (25 glyphs) + live frequency "89.9 MHz" (7 non-space)
    //    = 32 glyphs (192 verts) — ZERO static "FM Stereo" / "Live RDS" 2nd line!
    eng.handle_input(KodoInput::SetAudioSource(AudioSource::Fm), now);
    eng.set_tuned_freq_silent(89_900);
    eng.clear_live_rds();
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let fm_no_rds_verts = renderer.last_stats().text_verts;
    assert_eq!(
        fm_no_rds_verts,
        32 * 6,
        "FM Radio without RDS must emit only live frequency with zero static 'FM Stereo' filler (fm={fm_no_rds_verts})"
    );
    // Live RDS PS + RT adds live station text cleanly!
    eng.set_live_rds(89_900, Some("KODO FM"), None, Some("Night Drive"), true);
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let fm_rds_verts = renderer.last_stats().text_verts;
    assert!(
        fm_rds_verts > fm_no_rds_verts + 60,
        "live RDS must render station + radio text cleanly (rds={fm_rds_verts}, no_rds={fm_no_rds_verts})"
    );

    // 5. Device Horizon connecting view (2 paired phones) omits "Tap Use CarPlay on iPhone" cleanly!
    eng.handle_input(KodoInput::CommanderRotate(-1), now); // CarPlay Stop 0
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex", true, true),
        PairedDeviceUi::new("Jordan", false, false),
    ]);
    step_settle(&mut eng, &mut now);
    assert_eq!(eng.frame().screen, Screen::Home);
    eng.handle_input(KodoInput::KeyPress(crate::state::HardKey::Down), now); // Open Device Horizon
    step_settle(&mut eng, &mut now);
    assert!(eng.frame().device_horizon_open);
    renderer.render_frame(&eng, 0);
    let dh_conn_verts = renderer.last_stats().text_verts;
    // "CarPlay"(7) + "Alex"(4) + "Jordan"(6) + "Starting CarPlay…"(16) + "Cancel"(6) + "Pair New"(7)
    // = ~46 non-space glyphs (~276 verts); old "Tap Use CarPlay on iPhone" added +126 verts (~402)!
    assert!(
        dh_conn_verts < 330,
        "Device Horizon connecting must omit 'Tap Use CarPlay on iPhone' (got {dh_conn_verts} verts)"
    );
}

#[test]
fn wave10_settings_cp_dark_reveal_and_blit2d_cached_fbo_backdrop() {
    use crate::state::{KodoInput, Screen, UsbOsBundleUi};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Settle cold-boot wake reveal + 2-frame settle hold, then warm all deferred shaders/FBOs/VBOs
    //    cleanly (including BLIT_2D_FRAG & 160x96 fbo_backdrop).
    eng.begin_cold_boot_reveal();
    for _ in 0..75 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert!(eng.frame().wake >= 0.999);
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());

    // 2. Settled Home (`carplay_live = false`) & settled Settings: direct `BLIT_2D_FRAG` over
    //    `fbo_mist` with ZERO `fbo_backdrop` extra pass and ZERO 4-sampler COMPOSITE_FRAG!
    for _ in 0..5 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert!(
            st.used_blit_2d && !st.backdrop_composited,
            "non-CarPlay Home must direct-blit fbo_mist via BLIT_2D_FRAG ({st:?})"
        );
        assert_eq!(st.fullscreen_passes, 1);
        assert_eq!(st.fullscreen_blended_passes, 0);
    }

    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    for _ in 0..35 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    let st_set = renderer.last_stats();
    assert!(
        st_set.used_blit_2d && !st_set.backdrop_composited,
        "settled Settings must direct-blit fbo_mist via BLIT_2D_FRAG ({st_set:?})"
    );

    // 3. Enter live external-OES CarPlay, exit to Home Stop 0, detach DMABUF (retained bokeh):
    //    - Settled Home (`carplay_live = true`) pre-composites `160x96 fbo_backdrop` ONCE, then
    //      hits `0 Hz` cache hits (`!backdrop_composited`, `!mist_ran`, `used_blit_2d == true`)!
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    renderer.set_external_carplay_texture(Some((77, true)));
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..25 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for f_i in 0..65 {
        now += dt as f64;
        eng.step(dt, now);
        if f_i == 4 {
            renderer.snapshot_carplay_blur_before_detach(0.0);
            renderer.set_external_carplay_texture(None);
            eng.handle_input(KodoInput::CarPlayVideoReady(false), now);
        }
        renderer.render_frame(&eng, 0);
    }
    // First settled frame may still finalize `cp_w`; render 1 settle frame then verify 0 Hz caching!
    now += dt as f64;
    eng.step(dt, now);
    renderer.render_frame(&eng, 0);
    for frame_i in 0..15 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert!(
            st.used_blit_2d && !st.backdrop_composited && !st.mist_ran && st.kawase_passes == 0,
            "settled Home with CarPlay bokeh frame {frame_i} must hit 0 Hz cached 160x96 fbo_backdrop + BLIT_2D_FRAG ({st:?})"
        );
        assert_eq!(st.fullscreen_passes, 1);
        assert_eq!(st.fullscreen_blended_passes, 0);
    }

    // 4. Cache invalidation proof: opening a B3 modal or toggling day mode invalidates `fbo_backdrop`
    //    cleanly (`backdrop_composited == true`), then settles right back to `0 Hz` cache hits!
    let bundle = UsbOsBundleUi::new("Greenlight", "2.1.0", "sha256-w10-cache", true);
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), now);
    let mut saw_modal_recomposite = false;
    for _ in 0..45 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert!(st.used_blit_2d);
        if st.backdrop_composited {
            saw_modal_recomposite = true;
        }
    }
    assert!(
        saw_modal_recomposite,
        "B3 modal inhale must invalidate & re-composite 160x96 fbo_backdrop"
    );
    eng.handle_input(KodoInput::UsbOsBundleChanged(None), now);
    for _ in 0..45 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }

    // 5. `Home Stop 0 -> CarPlay`: preserves bokeh (`effective_cp_bg_vis >= 0.99`) during cold-IDR
    //    wait and keeps `unblur_fade_from_dark == 0.0` (bit-exact unchanged!) once IDR binds.
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for wait_i in 0..6 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert!(
            st.effective_cp_bg_vis >= 0.99,
            "Home Stop 0 -> CarPlay wait frame {wait_i} must keep bokeh visible (got {})",
            st.effective_cp_bg_vis
        );
    }
    renderer.set_external_carplay_texture(Some((78, true)));
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    let mut saw_home_unblur = false;
    for _ in 0..20 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        if st.sampled_ext_carplay_composite {
            saw_home_unblur = true;
            assert_eq!(
                st.unblur_fade_from_dark, 0.0,
                "Home Stop 0 -> CarPlay must keep fade_from_dark == 0.0"
            );
        }
    }
    assert!(saw_home_unblur);

    // 6. `Settings / FM / Maps / Home Stop 2 -> CarPlay`: ZERO instant-blur pop during cold-IDR
    //    wait (`effective_cp_bg_vis == 0.0`), and `unblur_fade_from_dark == 1.0` during unblur!
    for origin in [Screen::Settings, Screen::Fm, Screen::Maps] {
        eng.handle_input(KodoInput::GoScreen(origin), now);
        for f_i in 0..35 {
            now += dt as f64;
            eng.step(dt, now);
            if f_i == 4 {
                renderer.snapshot_carplay_blur_before_detach(0.0);
                renderer.set_external_carplay_texture(None);
                eng.handle_input(KodoInput::CarPlayVideoReady(false), now);
            }
            renderer.render_frame(&eng, 0);
        }
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
        assert_eq!(
            eng.frame().cp_enter_start_bg_vis,
            0.0,
            "{origin:?} -> CarPlay must capture cp_enter_start_bg_vis == 0.0"
        );
        for wait_i in 0..10 {
            now += dt as f64;
            eng.step(dt, now);
            renderer.render_frame(&eng, 0);
            let st = renderer.last_stats();
            assert!(
                st.effective_cp_bg_vis < 0.01,
                "{origin:?} -> CarPlay cold-IDR wait frame {wait_i} must NOT snap blurred CarPlay (got {})",
                st.effective_cp_bg_vis
            );
            assert!(
                st.used_blit_2d && !st.backdrop_composited,
                "{origin:?} -> CarPlay cold-IDR wait must stay on pure fbo_mist BLIT_2D_FRAG"
            );
        }
        renderer.set_external_carplay_texture(Some((79, true)));
        eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
        let mut saw_dark_unblur = false;
        for _ in 0..22 {
            now += dt as f64;
            eng.step(dt, now);
            renderer.render_frame(&eng, 0);
            let st = renderer.last_stats();
            if st.sampled_ext_carplay_composite {
                saw_dark_unblur = true;
                assert_eq!(
                    st.unblur_fade_from_dark, 1.0,
                    "{origin:?} -> CarPlay UNBLUR_EXT must fade smoothly from dark (uParams.w == 1.0)"
                );
            }
        }
        assert!(
            saw_dark_unblur,
            "{origin:?} -> CarPlay must execute UNBLUR_EXT dark reveal"
        );
    }

    // 6b. `Home Stop 2 (Maps) -> CarPlay`: `cp_enter_from == Some(Home)` with `cp_bg_vis == 0.0`
    //     also keeps dark mist during cold-IDR wait and sets `unblur_fade_from_dark == 1.0`!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for f_i in 0..65 {
        now += dt as f64;
        eng.step(dt, now);
        if f_i == 4 {
            renderer.snapshot_carplay_blur_before_detach(0.0);
            renderer.set_external_carplay_texture(None);
            eng.handle_input(KodoInput::CarPlayVideoReady(false), now);
        }
        renderer.render_frame(&eng, 0);
    }
    eng.handle_input(KodoInput::CommanderRotate(2), now); // Home Stop 2 (Maps)
    for _ in 0..45 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    assert_eq!(eng.frame().cp_enter_start_bg_vis, 0.0);
    for _ in 0..6 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        assert!(st.effective_cp_bg_vis < 0.01);
        assert!(st.used_blit_2d && !st.backdrop_composited);
    }
    renderer.set_external_carplay_texture(Some((80, true)));
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    let mut saw_home_stop2_dark = false;
    for _ in 0..22 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        if st.sampled_ext_carplay_composite {
            saw_home_stop2_dark = true;
            assert_eq!(st.unblur_fade_from_dark, 1.0);
        }
    }
    assert!(saw_home_stop2_dark);

    // 7. Disconnect (`reset_carplay_to_black`): invalidates `fbo_backdrop` cache cleanly and returns
    //    Home to pure-mist `BLIT_2D_FRAG`!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    eng.handle_input(KodoInput::CarPlayConnected(false), now);
    eng.handle_input(KodoInput::CarPlayVideoReady(false), now);
    renderer.reset_carplay_to_black();
    for _ in 0..35 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    let st_disc = renderer.last_stats();
    assert!(
        st_disc.used_blit_2d && !st_disc.backdrop_composited,
        "post-disconnect Home must return cleanly to pure-mist BLIT_2D_FRAG ({st_disc:?})"
    );
}

// ---------------------------------------------------------------------------
// Wave 11: Full-App Micro-Stutter Crusher & Door-Open Stealth Pre-Wake
// ---------------------------------------------------------------------------

#[test]
fn wave11_settings_all_tabs_usb_and_volume_zero_vbo_grow_after_warmup() {
    use std::sync::atomic::Ordering;

    use crate::state::{
        AudioSource, AudioStream, HardKey, KodoInput, KodoVehicleState, PairedDeviceUi, Screen,
        StackStr, UsbDriveState, UsbTrack,
    };

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    let mut eng = KodoEngine::new_live();
    let mut now = 0.0f64;
    let dt = 1.0 / 60.0;

    // 1. Settle Home (`wake >= 0.999`) and finish full deferred warmup (shaders + FBOs + 6 VBO slots + 1x1 pre-draws).
    renderer.warm_home_fast_path();
    for _ in 0..90 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let _ = renderer.warm_next_deferred();
    }
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());
    assert!(renderer.is_predraw_warmed());

    // Populate heavy real-world state: 2 paired phones, full Audio EQ + BCM Vehicle tab, 4 long USB tracks.
    let veh = KodoVehicleState {
        bose_amp_present: true,
        eq_verified: [true; 7],
        eq_values: [2, -1, 0, 1, 1, 1, 1],
        hud_verified: true,
        hud_brightness_percent: 65,
        bcm_verified: [true; crate::state::VEHICLE_BCM_COUNT],
        ..KodoVehicleState::default()
    };
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh), now);
    eng.set_paired_devices(&[
        PairedDeviceUi {
            name: StackStr::from_str_trunc("Alexander\u{2019}s iPhone 17 Pro"),
            connected: true,
            connecting: false,
        },
        PairedDeviceUi {
            name: StackStr::from_str_trunc("Work Bench iPhone SE (3rd Gen)"),
            connected: false,
            connecting: false,
        },
    ]);
    eng.set_usb_tracks(
        UsbDriveState::Ready,
        &[
            UsbTrack::new(
                "01 - Midnight Express (Extended Remaster)",
                "The Midnight & FM-84",
                "Endless Summer",
                "FLAC 24-bit / 96 kHz",
                312.0,
                42.0,
                0.7,
                118.0,
            ),
            UsbTrack::new(
                "02 - Sunset Boulevard Drive (FLAC 24-bit)",
                "Timecop1983 feat. Josh Dally",
                "Night Drive",
                "FLAC 16-bit / 44.1 kHz",
                268.0,
                0.0,
                0.6,
                104.0,
            ),
            UsbTrack::new(
                "03 - Neon Highway Overdrive",
                "Kalax & Sunglasses Kid",
                "III",
                "MP3 320 kbps",
                245.0,
                0.0,
                0.8,
                122.0,
            ),
            UsbTrack::new(
                "04 - Pacific Coast Horizon",
                "NINA & LAU",
                "Synthian",
                "WAV 16-bit",
                289.0,
                0.0,
                0.65,
                110.0,
            ),
        ],
    );
    eng.set_system_telemetry(
        "4.0 GiB eMMC (Persist OK)",
        "Greenlight 2.0.0-w11",
        "VIP 115200bps OK",
        "Wireless Ready",
    );
    eng.set_status_notice_for("Shift to Park to Update", 3.0);

    // 2. Reset GL buffer allocation counter: every native screen/tab/overlay below MUST emit
    //    STRICTLY ZERO `glBufferData` reallocations (`vbo_grow_count == 0`)!
    mock_gl::reset_counters();

    // 2a. Home -> Settings across ALL 5 tabs (Audio, Vehicle, Display + scroll + slider, Phones + inline expand, System)
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    let mut step_and_assert_zero_grow =
        |eng: &mut KodoEngine, now_s: &mut f64, label: &str, frames: usize| {
            for i in 0..frames {
                *now_s += dt as f64;
                eng.step(dt, *now_s);
                renderer.render_frame(eng, 0);
                let st = renderer.last_stats();
                assert_eq!(
                    st.vbo_grow_count, 0,
                    "{label} frame {i} unexpectedly grew a streaming VBO ({st:?})"
                );
            }
        };
    step_and_assert_zero_grow(&mut eng, &mut now, "Home->Settings(Audio)", 35);

    // Traverse every Settings rail tab + scroll inside Display, expand inline actions in Phones, inspect System!
    let cat_count = eng.settings_cats().len();
    assert!(cat_count >= 5, "expected all 5 Settings categories");
    for cat_i in 0..cat_count {
        if cat_i > 0 {
            eng.handle_input(KodoInput::CommanderRotate(1), now);
            step_and_assert_zero_grow(
                &mut eng,
                &mut now,
                &format!("Settings rail tab {cat_i}"),
                12,
            );
        }
        // Enter pane, scroll down 5 rows, then expand row (slider or inline phone actions), then back out.
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
        step_and_assert_zero_grow(
            &mut eng,
            &mut now,
            &format!("Settings pane enter tab {cat_i}"),
            10,
        );
        for r in 0..5 {
            eng.handle_input(KodoInput::CommanderRotate(1), now);
            step_and_assert_zero_grow(
                &mut eng,
                &mut now,
                &format!("Settings tab {cat_i} row {r}"),
                6,
            );
        }
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
        step_and_assert_zero_grow(
            &mut eng,
            &mut now,
            &format!("Settings tab {cat_i} activate"),
            10,
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);
        step_and_assert_zero_grow(
            &mut eng,
            &mut now,
            &format!("Settings tab {cat_i} back1"),
            8,
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);
        step_and_assert_zero_grow(
            &mut eng,
            &mut now,
            &format!("Settings tab {cat_i} back2"),
            8,
        );
    }

    // 2b. Stack Volume HUD + bottom status notice + Night Scrim simultaneously over Settings!
    eng.set_status_notice_for("Shift to Park to Update", 3.0);
    eng.handle_input(KodoInput::SetNightScrim(0.35), now);
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 28,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    step_and_assert_zero_grow(&mut eng, &mut now, "Settings+Notice+VolumeHUD+Scrim", 20);

    // 2c. USB Audio screen with 4 long tracks + scrolling
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), now);
    eng.set_audio_source_silent(AudioSource::Usb);
    step_and_assert_zero_grow(&mut eng, &mut now, "USB Audio", 25);
    for _ in 0..3 {
        eng.handle_input(KodoInput::CommanderRotate(1), now);
        step_and_assert_zero_grow(&mut eng, &mut now, "USB Audio scroll", 8);
    }

    assert_eq!(
        mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst),
        0,
        "Wave 11 pre-sized 6-slot VBO ring must emit STRICTLY 0 glBufferData across all Settings tabs, Volume HUD + Notice + Scrim, and USB Audio"
    );
}

#[test]
fn wave11_mist_frozen_during_native_transitions_and_settings_micro_animations() {
    use crate::state::{HardKey, KodoInput, PairedDeviceUi, Screen, SettingCategoryId, StackStr};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    let mut eng = KodoEngine::new_live();
    let mut now = 0.0f64;
    let dt = 1.0 / 60.0;

    eng.set_paired_devices(&[
        PairedDeviceUi {
            name: StackStr::from_str_trunc("iPhone 17"),
            connected: false,
            connecting: false,
        },
        PairedDeviceUi {
            name: StackStr::from_str_trunc("iPhone SE"),
            connected: false,
            connecting: false,
        },
    ]);

    // Warm everything (`wake >= 0.999`) and let `mist_valid` populate cleanly on settled Home.
    renderer.warm_home_fast_path();
    for _ in 0..90 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        let _ = renderer.warm_next_deferred();
    }
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());
    let mut saw_initial_mist = false;
    for _ in 0..10 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        if renderer.last_stats().mist_ran {
            saw_initial_mist = true;
        }
    }
    assert!(
        saw_initial_mist,
        "expected initial Home mist pass before testing freeze"
    );

    // 1. Wave 12: Home -> Settings transition keeps 160x96 `MIST_FRAG` LIVE at 30 Hz
    //    (`mist_frame_skip = 1`, zero end-of-motion debounce snap!) and relaxes to 20 Hz when settled.
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    let mut trans_frames = 0usize;
    let mut trans_mist_runs = 0usize;
    let mut settled_frames = 0usize;
    let mut settled_mist_runs = 0usize;
    for _ in 0..80 {
        now += dt as f64;
        eng.step(dt, now);
        let f = eng.frame();
        let in_native_trans = (f.screen_w[0] > 0.005 && f.screen_w[0] < 0.995)
            || (f.screen_w[1] > 0.005 && f.screen_w[1] < 0.995)
            || f.cam_vel.abs() > 0.01;
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        if in_native_trans {
            trans_frames += 1;
            if st.mist_ran {
                trans_mist_runs += 1;
            }
        } else if trans_frames > 0 {
            settled_frames += 1;
            if st.mist_ran {
                settled_mist_runs += 1;
            }
        }
    }
    assert!(
        trans_frames >= 6 && trans_mist_runs >= 2,
        "MIST_FRAG must stay live at 30 Hz during Home -> Settings (trans_frames={trans_frames}, mist_runs={trans_mist_runs})"
    );
    assert!(
        trans_mist_runs <= (trans_frames / 2) + 2,
        "MIST_FRAG during motion must remain paced to <= 30 Hz (trans_frames={trans_frames}, mist_runs={trans_mist_runs})"
    );
    assert!(
        settled_frames >= 12
            && settled_mist_runs >= 2
            && settled_mist_runs <= (settled_frames / 3) + 2,
        "settled MIST_FRAG must pace cleanly at ~20 Hz (settled={settled_frames}, mist_runs={settled_mist_runs})"
    );

    // 2. Settings micro-animations (Rail <-> Pane `rail_act`) keep 160x96 mist smooth (zero snap!)
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        now,
    );
    for _ in 0..40 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    let mut rail_frames = 0usize;
    let mut rail_mist_runs = 0usize;
    for _ in 0..25 {
        now += dt as f64;
        eng.step(dt, now);
        let f = eng.frame();
        let rail_anim = f.rail_act > 0.005 && f.rail_act < 0.995;
        renderer.render_frame(&eng, 0);
        if rail_anim {
            rail_frames += 1;
            if renderer.last_stats().mist_ran {
                rail_mist_runs += 1;
            }
        }
    }
    assert!(
        rail_frames >= 4 && rail_mist_runs >= 1,
        "Settings rail -> pane animation keeps 30 Hz mist live (frames={rail_frames}, mist_runs={rail_mist_runs})"
    );

    // 3. Home -> FM and Home -> Maps native screen transitions keep mist smooth & within GC2000 budget
    for dest in [Screen::Home, Screen::Fm, Screen::Home, Screen::Maps] {
        eng.handle_input(KodoInput::GoScreen(dest), now);
        let mut dest_mist = 0usize;
        for _ in 0..35 {
            now += dt as f64;
            eng.step(dt, now);
            renderer.render_frame(&eng, 0);
            if renderer.last_stats().mist_ran {
                dest_mist += 1;
            }
        }
        assert!(
            dest_mist >= 2,
            "transition to {dest:?} should update mist smoothly with zero post-settle snap"
        );
    }

    // 4. Home Device Horizon dive (`dive_s`) on Home Stop 0 keeps mist smoothly live!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), now);
    for _ in 0..45 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert_eq!(
        eng.frame().home_idx,
        0,
        "expected Home Stop 0 before Down-Bump"
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), now);
    let mut dive_frames = 0usize;
    let mut dive_mist = 0usize;
    for _ in 0..25 {
        now += dt as f64;
        eng.step(dt, now);
        let f = eng.frame();
        let diving = f.dive_s > 0.005 && f.dive_s < 0.995;
        renderer.render_frame(&eng, 0);
        if diving {
            dive_frames += 1;
            if renderer.last_stats().mist_ran {
                dive_mist += 1;
            }
        }
    }
    assert!(
        dive_frames >= 4 && dive_mist >= 1,
        "Home Device Horizon dive keeps 30 Hz mist live (frames={dive_frames}, mist={dive_mist})"
    );
}

#[test]
fn wave11_stealth_prewake_dark_warms_all_shaders_fbos_vbos_while_staying_dark() {
    use std::sync::atomic::Ordering;

    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    let mut eng = KodoEngine::new_live();
    let mut now = 0.0f64;
    let dt = 1.0 / 60.0;

    // 1. Cold-boot directly into Door-Open Stealth Pre-Wake (`enter_cold_stealth_sleep`):
    //    MUST snap `awake=false, wake=0.0` IMMEDIATELY with ZERO pre-steps so Frame 0 stays
    //    pure `#000000` with 0 shaders and 0 draw calls (no bright Frame 0 or 220 ms exhale!).
    eng.enter_cold_stealth_sleep();
    assert!(!eng.frame().awake);
    assert_eq!(eng.frame().wake, 0.0);
    assert_eq!(renderer.compiled_shader_count(), 0);
    renderer.render_frame(&eng, 0);
    assert_eq!(
        renderer.last_stats().draw_calls,
        0,
        "Frame 0 in Door-Open Stealth Pre-Wake must stay pure #000000 with 0 draw calls"
    );
    assert_eq!(
        renderer.compiled_shader_count(),
        0,
        "Frame 0 in Door-Open Stealth Pre-Wake must compile 0 shaders"
    );

    // 2. Render pure-black stealth frames & pump `warm_next_deferred()` in the dark:
    //    MUST emit 0 display draw calls while dark AND warm ALL 11 shaders + FBOs + 6 VBO slots + pre-draws!
    let mut warm_steps = 0usize;
    for _ in 0..48 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        assert_eq!(
            renderer.last_stats().draw_calls,
            0,
            "stealth Pre-Wake display pass must stay pure #000000 with 0 draw calls"
        );
        if renderer.warm_next_deferred() {
            warm_steps += 1;
        }
    }
    assert!(
        warm_steps >= 20,
        "expected incremental stealth Pre-Wake warmup steps, got {warm_steps}"
    );
    assert!(
        renderer.is_all_warmed(),
        "stealth Pre-Wake must reach is_all_warmed() while staying visually dark"
    );
    assert!(
        renderer.is_predraw_warmed(),
        "stealth Pre-Wake must complete all 1x1 offscreen pre-draws while dark"
    );
    assert_eq!(
        renderer.compiled_shader_count(),
        12,
        "all 12 GC2000 shaders (including crest_veil + ribbon + msdf!) must be warmed before ACC-ON"
    );

    // 3. Pre-warm external-OES NV12 variants against a registered CODA960 slot BEFORE any CarPlay
    //    frame binds — split across 3 separate calm idle frames (UNBLUR_EXT, REVERSE_EXT, KAWASE_EXT)!
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant_with_tex(77));
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant_with_tex(77));
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant_with_tex(77));
    assert!(renderer.are_external_nv12_variants_warmed());
    assert!(!renderer.warm_next_external_nv12_variant_with_tex(77));

    // 4. ACC turns ON -> First Breath reveal (`wake: 0 -> 1`) runs with 0 shader compiles & 0 VBO allocs!
    mock_gl::reset_counters();
    eng.handle_input(KodoInput::WakeSleep { awake: true }, now);
    for _ in 0..35 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        assert_eq!(renderer.last_stats().vbo_grow_count, 0);
    }
    assert!(eng.frame().wake > 0.99);
    assert_eq!(
        mock_gl::BUFFER_DATA_CALLS.load(Ordering::SeqCst),
        0,
        "ACC-ON reveal after stealth Pre-Wake must emit 0 glBufferData allocations"
    );
}

#[test]
fn wave11_p1_2_predraw_preserves_live_blur_and_backdrop_cache_when_already_populated() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("mock KodoRenderer init");
    let mut eng = KodoEngine::new_live();
    let mut now = 0.0f64;
    let dt = 1.0 / 60.0;

    // 1. Connect CarPlay + populate live `fbo_blur_a`/`b` (`blur_valid = true`) and
    //    `fbo_backdrop_cache` BEFORE `warm_next_deferred()` reaches `warm_next_predraw_step()`!
    renderer.warm_home_fast_path();
    renderer.set_external_carplay_texture(Some((77, true)));
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..100 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    // Step deferred warmup + render until FBOs are ready & cached, strictly BEFORE pre-draws finish!
    for _ in 0..16 {
        if renderer.blur_valid && renderer.fbo_backdrop_cache.is_some() {
            break;
        }
        let _ = renderer.warm_next_deferred();
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert!(
        renderer.blur_valid && renderer.fbo_backdrop_cache.is_some(),
        "expected live CarPlay bokeh + cached fbo_backdrop before pre-draw steps"
    );
    assert!(
        !renderer.is_predraw_warmed(),
        "pre-draws must not have finished yet so the guard is actually exercised"
    );

    // Run remaining `warm_next_deferred()` steps through `warm_next_predraw_step()`:
    // live `fbo_blur_a`/`fbo_blur_b` and cached `fbo_backdrop_cache` MUST remain untouched!
    while renderer.warm_next_deferred() {
        assert!(renderer.blur_valid);
        assert!(
            renderer.fbo_backdrop_cache.is_some(),
            "warm_next_predraw_step() must NOT clear an already-populated fbo_backdrop_cache"
        );
    }
    assert!(renderer.is_all_warmed());
    assert!(renderer.is_predraw_warmed());
    renderer.render_frame(&eng, 0);
    assert!(
        !renderer.last_stats().backdrop_composited,
        "already-cached fbo_backdrop must stay valid across warm_next_predraw_step()"
    );
}

#[test]
fn wave12_nv12_prewarm_gated_on_deferred_warm_allowed_and_carplay_exit_mist_unfreezes_early() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Settle Home and finish core deferred warming (leaving NV12 variants unwarmed).
    for _ in 0..60 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());
    assert!(renderer.is_deferred_warm_allowed());
    assert!(!renderer.are_external_nv12_variants_warmed());

    // 2. Active Home scrolling MUST block `warm_next_external_nv12_variant_with_tex()` (kills the
    //    Walk-Up #7 49.8 ms ungated 2-shader NV12 compile hitch!).
    eng.handle_input(KodoInput::CommanderRotate(1), now);
    for _ in 0..8 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
        assert!(
            !renderer.is_deferred_warm_allowed(),
            "active Home scroll must disable deferred_warm_allowed"
        );
        assert!(
            !renderer.warm_next_external_nv12_variant_with_tex(91),
            "NV12 prewarm MUST return false while scrolling!"
        );
    }
    assert!(!renderer.are_external_nv12_variants_warmed());

    // 3. Once Home settles calm for > SCROLL_SETTLE_HOLD_FRAMES, NV12 prewarm runs strictly 1
    //    shader per frame across 3 separate frames (0b001 -> 0b011 -> 0b111).
    for _ in 0..55 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert!(renderer.is_deferred_warm_allowed());
    assert!(renderer.warm_next_external_nv12_variant_with_tex(91));
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant_with_tex(91));
    assert!(!renderer.are_external_nv12_variants_warmed());
    assert!(renderer.warm_next_external_nv12_variant_with_tex(91));
    assert!(renderer.are_external_nv12_variants_warmed());

    // 4. CarPlay -> Settings exit unfreezes `MIST_FRAG` mid-exit once `cp_w < 0.85` (zero end-of-exit snap)
    //    while staying frozen on Frame 0/1 during pipelined K1/K2 capture (`cp_w >= 0.85`)!
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    renderer.set_external_carplay_texture(Some((91, true)));
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..30 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    let mut saw_mid_exit_mist = false;
    for frame_i in 0..24 {
        now += dt as f64;
        eng.step(dt, now);
        let cp_w = eng.frame().cp_w;
        renderer.render_frame(&eng, 0);
        let st = renderer.last_stats();
        if frame_i == 0 {
            assert!(
                !st.mist_ran,
                "Frame 0 of CarPlay -> Settings (K1 capture) must keep mist frozen"
            );
        }
        if cp_w > 0.05 && cp_w < 0.85 && st.mist_ran {
            saw_mid_exit_mist = true;
        }
    }
    assert!(
        saw_mid_exit_mist,
        "CarPlay -> Settings exit MUST unfreeze MIST_FRAG once cp_w < 0.85 so mist blends smoothly"
    );

    // 5. P2-2: Negative DeviceDive rubber-band overscroll (`dive_s < -0.005`) must disable
    //    `deferred_warm_allowed` so NV12/deferred warmup never fires during elastic pull-up!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    eng.handle_input(KodoInput::CarPlayConnected(false), now);
    eng.handle_input(KodoInput::KeyPress(crate::state::HardKey::Home), now);
    eng.set_paired_devices(&[
        crate::state::PairedDeviceUi::new("Phone A", false, false),
        crate::state::PairedDeviceUi::new("Phone B", false, false),
    ]);
    for _ in 0..95 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert_eq!(eng.frame().home_idx, 0);
    assert!(renderer.is_deferred_warm_allowed());
    // Enter Device Horizon, then drag far downward (`dy > 0` = natural close) to hit negative overscroll (`dive_s < -0.005`).
    eng.handle_input(KodoInput::KeyPress(crate::state::HardKey::Down), now);
    for _ in 0..35 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    eng.handle_input(
        KodoInput::Touch {
            kind: crate::state::TouchEventKind::Down,
            x: 400.0,
            y: 120.0,
        },
        now,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: crate::state::TouchEventKind::Move,
            x: 400.0,
            y: 340.0,
        },
        now + 0.08,
    );
    now += dt as f64;
    eng.step(dt, now);
    assert!(
        eng.frame().dive_s < -0.005,
        "expected negative DeviceDive overscroll, got {}",
        eng.frame().dive_s
    );
    renderer.render_frame(&eng, 0);
    assert!(
        !renderer.is_deferred_warm_allowed(),
        "negative DeviceDive rubber-band overscroll must disable deferred_warm_allowed"
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: crate::state::TouchEventKind::Up,
            x: 400.0,
            y: 340.0,
        },
        now + 0.02,
    );
}

#[test]
fn wave12_just_paired_lock_hint_renders_only_one_shot_and_suppresses_home_chevron() {
    use crate::state::{HardKey, KodoInput, PairedDeviceUi};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    let step_settle = |eng: &mut KodoEngine, now: &mut f64| {
        for _ in 0..45 {
            *now += dt as f64;
            eng.step(dt, *now);
        }
    };

    // 1. Two paired phones, normal connecting state (`just_paired_hint == false`):
    //    Home Stop 0 renders down-chevron and ZERO "You can lock your iPhone now" hint.
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("iPhone SE", false, true),
    ]);
    step_settle(&mut eng, &mut now);
    renderer.render_frame(&eng, 0);
    let normal_text_verts = renderer.last_stats().text_verts;
    let normal_ribbon_verts = renderer.last_stats().ribbon_verts;
    assert!(!eng.frame().just_paired_hint);

    // 2. Brand-new paired phone (`on_new_bt_device_paired_named`):
    //    "You can lock your iPhone now" (23 non-space glyphs = 138 verts) appears AND down-chevron
    //    is suppressed (`ribbon_verts < normal_ribbon_verts`) to guarantee zero overlap at y=384!
    eng.on_new_bt_device_paired_named(Some("iPhone SE"));
    step_settle(&mut eng, &mut now);
    assert!(eng.frame().just_paired_hint);
    renderer.render_frame(&eng, 0);
    let hint_text_verts = renderer.last_stats().text_verts;
    let hint_ribbon_verts = renderer.last_stats().ribbon_verts;
    assert_eq!(
        hint_text_verts.saturating_sub(normal_text_verts),
        23 * 6,
        "Home Stop 0 must add exact 23-glyph 'You can lock your iPhone now' hint (normal={normal_text_verts}, hint={hint_text_verts})"
    );
    assert!(
        hint_ribbon_verts < normal_ribbon_verts,
        "down-chevron must be suppressed while just_paired_hint is active (normal={normal_ribbon_verts}, hint={hint_ribbon_verts})"
    );

    // 3. Inside Device Horizon (`HardKey::Down`), hint also renders cleanly (+23 glyphs) above Cancel!
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), now);
    step_settle(&mut eng, &mut now);
    assert!(eng.frame().device_horizon_open);
    renderer.render_frame(&eng, 0);
    let dev_hint_verts = renderer.last_stats().text_verts;

    // Clear hint via CarPlayConnected(false) + re-set connecting without `just_paired_hint`:
    eng.handle_input(
        KodoInput::CarPlayFault(Some(crate::state::StackStr::from_str_trunc("x"))),
        now,
    );
    eng.handle_input(KodoInput::CarPlayFault(None), now + 0.01);
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("iPhone SE", false, true),
    ]);
    step_settle(&mut eng, &mut now);
    assert!(!eng.frame().just_paired_hint);
    renderer.render_frame(&eng, 0);
    let dev_plain_verts = renderer.last_stats().text_verts;
    assert_eq!(
        dev_hint_verts.saturating_sub(dev_plain_verts),
        23 * 6,
        "Device Horizon connecting state must add exact 23-glyph lock hint (plain={dev_plain_verts}, hint={dev_hint_verts})"
    );
}

#[test]
fn wave14_device_horizon_long_name_zero_overlap_and_settings_offscreen_focus_cull() {
    use crate::state::{HardKey, KodoInput, PairedDeviceUi, TouchEventKind};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Item #8: `"Alexander’s iPhone"` next to `"Pair Phone"` has >= +32 px clearance across ALL
    //    fractional swipe positions (`dev_pos_s = 0.0..=1.0`) and renders untruncated at 44 px Med!
    let long_name = "Alexander\u{2019}s iPhone";
    let w_focused = renderer
        .text
        .measure_width(long_name, FontWeight::Medium, 44.0);
    assert!(
        w_focused <= 420.0,
        "focused 44 px '{long_name}' ({w_focused:.1} px) must fit untruncated inside 420 px max_w"
    );
    for step in 0..=10 {
        let u = step as f32 / 10.0;
        let foc0 = 1.0 - u;
        let foc1 = u;
        let x0 = 400.0 - u * 320.0;
        let x1 = 400.0 + (1.0 - u) * 320.0;
        let max_w0 = 156.0 + 264.0 * foc0;
        let max_w1 = 156.0 + 264.0 * foc1;
        let right0 = x0 + max_w0 * 0.5;
        let left1 = x1 - max_w1 * 0.5;
        assert!(
            left1 - right0 >= 31.9,
            "u={u:.1}: adjacent Device Horizon titles must keep >= 32 px clearance (gap={:.1} px)",
            left1 - right0
        );
    }

    eng.set_paired_devices(&[
        PairedDeviceUi::new(long_name, true, false),
        PairedDeviceUi::new("Work iPhone", false, false),
    ]);
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), now);
    for _ in 0..45 {
        now += dt as f64;
        eng.step(dt, now);
    }
    renderer.render_frame(&eng, 0);
    assert!(renderer.last_stats().text_verts > 0);

    // 2. Item #10: Scrolling Settings highlighted row off-screen MUST cull its focus aura & beam
    //    (fewer ribbon vertices emitted when `row_screen_y < 112.0` than when on-screen!).
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    eng.handle_input(KodoInput::CommanderRotate(1), now + 0.02); // Display (7 rows)
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now + 0.04); // Rail -> Pane row 0
    for _ in 0..45 {
        now += dt as f64;
        eng.step(dt, now);
    }
    renderer.render_frame(&eng, 0);
    assert!((112.0..=494.0).contains(&eng.frame().row_screen_y));
    let on_screen_ribbon_v = renderer.last_stats().ribbon_verts;

    // Touch-scroll Display down by 180 px so row 0 (`row_screen_y`) moves off the top (`< 112.0`)
    // while `set_row_idx` stays 0 and `set_zone` stays `Pane`.
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 320.0,
            y: 380.0,
        },
        now,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 320.0,
            y: 200.0,
        },
        now + 0.06,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 320.0,
            y: 200.0,
        },
        now + 0.14,
    );
    now += dt as f64;
    eng.step(dt, now);
    assert_eq!(eng.frame().set_row_idx, 0);
    assert!(eng.frame().row_screen_y < 112.0);
    renderer.render_frame(&eng, 0);
    let off_screen_ribbon_v = renderer.last_stats().ribbon_verts;
    assert!(
        off_screen_ribbon_v < on_screen_ribbon_v,
        "off-screen highlighted row must cull focus aura & beam (on={on_screen_ribbon_v}, off={off_screen_ribbon_v})"
    );

    // 3. Item #2: `Home -> CarPlay -> Settings` updates `last_mist_screen` to `Some(Screen::Settings)`
    //    immediately on the very first non-K1/K2 frame (even while `cp_w >= 0.85`!) so Settings never
    //    crossfades through stale Home mist!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    for _ in 0..40 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert_eq!(renderer.last_mist_screen, Some(Screen::Home));
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..30 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    // Exit CarPlay directly to Settings (no external_carplay_tex -> no K1/K2 stage):
    // Frame 0 has `cp_w > 0.85` yet MUST still run mist immediately because `last_mist_screen == Home != Settings`!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    now += dt as f64;
    eng.step(dt, now);
    assert!(eng.frame().cp_w >= 0.85);
    renderer.render_frame(&eng, 0);
    assert!(
        renderer.last_stats().mist_ran,
        "cross-screen CarPlay -> Settings exit must refresh fbo_mist immediately on first non-K1/K2 frame"
    );
    assert_eq!(renderer.last_mist_screen, Some(Screen::Settings));
}

#[test]
fn wave17a_mist_predraw_uses_gl_uniform_1f_for_scalar_uripple() {
    use std::sync::atomic::Ordering;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    mock_gl::URIPPLE_1F_CALLS.store(0, Ordering::SeqCst);
    mock_gl::URIPPLE_4F_CALLS.store(0, Ordering::SeqCst);

    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("KodoRenderer::new");
    let mut eng = KodoEngine::new_live();
    // Stealth-dark Door-Open Pre-Wake: `mist_valid` stays false so `warm_next_predraw_step()`
    // executes the 1x1 `MIST_FRAG` pre-draw branch directly.
    eng.handle_input(crate::state::KodoInput::WakeSleep { awake: false }, 0.0);
    for i in 1..=20 {
        eng.step(1.0 / 60.0, (i as f64) / 60.0);
    }
    renderer.render_frame(&eng, 0);
    assert!(!renderer.mist_valid);

    while renderer.warm_next_deferred() {}
    assert!(renderer.is_predraw_warmed());
    assert_eq!(
        mock_gl::URIPPLE_4F_CALLS.load(Ordering::SeqCst),
        0,
        "scalar uniform float uRipple must NEVER be uploaded via glUniform4f (GL_INVALID_OPERATION)"
    );
    assert!(
        mock_gl::URIPPLE_1F_CALLS.load(Ordering::SeqCst) >= 1,
        "MIST_FRAG pre-draw must upload uRipple via glUniform1f"
    );
}

#[test]
fn wave19c_reverse_exit_native_and_carplay_never_flash_backup_cam_on_any_frame() {
    use crate::state::{KodoInput, ReverseExitPhase, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // Warm all deferred shaders & FBOs on settled Home.
    for _ in 0..40 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    while renderer.warm_next_deferred() {}
    renderer.render_frame(&engine, 0);
    assert!(renderer.mist_valid);

    // ── A. Home -> Reverse -> Home (`DissolvingToNative` final frames `d <= 0.001`) ──
    // Proves: (1) Home->Reverse reuses already-valid `fbo_mist` (0 redundant `MIST_FRAG` pass),
    // and (2) `DissolvingToNative` NEVER false-triggers `unblurring_cp` / `COMPOSITE_FRAG:256`
    // on the final 1-2 frames (`d = 0.00075`, `0.000003`) to flash 100% backup cam!
    renderer.set_external_reverse_texture(Some((88, false)));
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    let entry_f0 = renderer.last_stats();
    assert!(entry_f0.kawase_ran);
    assert!(
        !entry_f0.mist_ran,
        "Home -> Reverse Frame 0 must reuse valid fbo_mist instead of running MIST_FRAG + 2-pass Kawase"
    );
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert!(engine.frame().reverse_video_alpha >= 0.999);

    // Exit Reverse back to Home and inspect EVERY SINGLE 60 Hz frame of Blurring + DissolvingToNative!
    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    let mut saw_dissolve_tail_d_le_001 = false;
    for _ in 0..40 {
        now += dt as f64;
        engine.step(dt, now);
        let phase = engine.frame().reverse_exit_phase;
        let prog = engine.frame().reverse_exit_progress;
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert!(
            !st.flashed_reverse_blur_in_composite,
            "Reverse -> Home must NEVER flash fbo_blur_b backup cam (phase={phase:?} prog={prog})"
        );
        if phase == ReverseExitPhase::DissolvingToNative {
            assert!(
                !st.composite_unblur_branch,
                "DissolvingToNative must NEVER enter unblurring_cp branch (prog={prog}, d={})",
                1.0 - prog
            );
            assert!(!st.sampled_ext_carplay_composite);
            if 1.0 - prog <= 0.001 {
                saw_dissolve_tail_d_le_001 = true;
            }
        }
    }
    assert!(
        saw_dissolve_tail_d_le_001,
        "test must exercise final DissolvingToNative frames where d = 1 - progress <= 0.001"
    );
    assert_eq!(engine.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!(!renderer.blur_holds_reverse);

    // ── B. CarPlay -> Reverse -> CarPlay + Mid-Unblur DMABUF Drop / Re-Negotiation ──
    renderer.set_external_carplay_texture(Some((92, true)));
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..30 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert_eq!(engine.frame().screen, Screen::CarPlay);

    // Enter Reverse from live NV12 CarPlay: Frame 0 clamps bm=1.0 so NV12 K1 never stacks with RG16!
    renderer.set_external_reverse_texture(Some((88, false)));
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    let cp_rev_f0 = renderer.last_stats();
    assert!(cp_rev_f0.kawase_ran);
    assert_eq!(
        cp_rev_f0.reverse_single_pass_bm,
        Some(1.0),
        "CarPlay NV12 -> Reverse Frame 0 must clamp bm=1.0 to avoid stacking NV12 K1 + RG16"
    );
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }

    // Exit Reverse back to CarPlay -> Blurring -> HoldingCarPlay -> UnblurringCarPlay.
    renderer.set_external_carplay_texture(None);
    engine.handle_input(KodoInput::CarPlayVideoReady(false), now);
    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    for _ in 0..12 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert_eq!(
        engine.frame().reverse_exit_phase,
        ReverseExitPhase::HoldingCarPlay
    );
    assert!(renderer.blur_holds_reverse);
    renderer.reset_reverse_to_black();

    // First IDR binds -> UnblurringCarPlay starts; progress to ~85%, then simulate mid-unblur
    // CarPlay DMABUF stop WITH snapshot_carplay_blur_before_detach!
    renderer.set_external_carplay_texture(Some((93, true)));
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    for _ in 0..8 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert_eq!(
        engine.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    assert!(engine.frame().reverse_exit_progress > 0.5);

    // Mid-unblur DMABUF detach with snapshot MUST replace fbo_blur_b with CarPlay blur & clear blur_holds_reverse!
    renderer.snapshot_carplay_blur_before_detach(engine.frame().day_w);
    renderer.set_external_carplay_texture(None);
    assert!(
        !renderer.blur_holds_reverse,
        "snapshot_carplay_blur_before_detach during live UnblurringCarPlay must clear blur_holds_reverse"
    );
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(!renderer.last_stats().flashed_reverse_blur_in_composite);

    // Defensive check: even if `blur_holds_reverse` were STILL true when `external_carplay_tex`
    // drops mid-UnblurringCarPlay (no snapshot), draw_base_composite MUST NOT flash backup cam!
    renderer.blur_holds_reverse = true;
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(!renderer.last_stats().flashed_reverse_blur_in_composite);

    // Finish UnblurringCarPlay -> Idle clears blur_holds_reverse cleanly!
    renderer.set_external_carplay_texture(Some((94, true)));
    for _ in 0..12 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert!(!renderer.last_stats().flashed_reverse_blur_in_composite);
    }
    assert_eq!(engine.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!(!renderer.blur_holds_reverse);

    // ── C. Settings -> Reverse never reuses stale CarPlay bokeh from earlier Home Stop 0 ──
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    renderer.snapshot_carplay_blur_before_detach(engine.frame().day_w);
    renderer.set_external_carplay_texture(None);
    assert!(renderer.retained_cp_blur);

    engine.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    for _ in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    renderer.set_external_reverse_texture(Some((88, false)));
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert!(
        renderer.last_stats().kawase_ran,
        "Settings -> Reverse must capture fresh Settings mist instead of flashing stale CarPlay bokeh"
    );
}

#[test]
fn wave20c_single_phase_reverse_exit_zero_zoom_out_and_frame0_paired_home() {
    use crate::state::{CarPlayLinkStatus, KodoInput, PairedDeviceUi, ReverseExitPhase, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    // Pillar 1: Hydrate cached paired phone strictly before Frame 1 -> Home Stop 0 renders
    // "Alexander's iPhone" + "Starting CarPlay…" (`Connecting`) on Frame 1 (zero "Pair Phone" flash!).
    engine.set_paired_devices(&[PairedDeviceUi::new("Alexander's iPhone", false, false)]);
    assert_eq!(engine.frame().carplay_status, CarPlayLinkStatus::Connecting);
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;
    for _ in 0..40 {
        now += dt as f64;
        engine.step(dt, now);
    }
    renderer.render_frame(&engine, 0);
    while renderer.warm_next_deferred() {}
    renderer.render_frame(&engine, 0);

    // Pillar 2A: Live CarPlay -> Reverse -> CarPlay (with live NV12 CarPlay still bound!)
    // MUST run ONE single seamless 240 ms dissolve with zoom == 1.00 (ZERO zoom-out!),
    // exactly 1 Kawase snapshot on Frame 0, and ZERO backup-cam flash frames!
    renderer.set_external_carplay_texture(Some((92, true)));
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now);
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }

    renderer.set_external_reverse_texture(Some((88, false)));
    engine.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    assert!(engine.frame().reverse_video_alpha >= 0.999);

    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    assert_eq!(
        engine.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    assert!(!renderer.has_captured_reverse_exit_blur());
    let mut cp_exit_kawase = 0u32;
    let mut cp_exit_frames = 0u32;
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
        let phase = engine.frame().reverse_exit_phase;
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert!(!st.flashed_reverse_blur_in_composite);
        if phase == ReverseExitPhase::UnblurringCarPlay {
            assert!(renderer.has_captured_reverse_exit_blur());
            cp_exit_frames += 1;
            if st.kawase_ran {
                cp_exit_kawase += 1;
            }
            assert_eq!(
                st.reverse_exit_zoom,
                Some(1.0),
                "Reverse -> CarPlay exit must use 1.00x zoom (zero zoom-out jump)"
            );
            assert!(st.fullscreen_passes <= 1 && st.fullscreen_blended_passes == 0);
        }
    }
    assert_eq!(
        cp_exit_kawase, 1,
        "Reverse -> CarPlay must run exactly 1 Kawase capture"
    );
    assert!(
        (12..=16).contains(&cp_exit_frames),
        "expected ~14 frames (240 ms), got {cp_exit_frames}"
    );
    assert_eq!(engine.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!(!renderer.has_captured_reverse_exit_blur());
    assert!(!renderer.blur_holds_reverse);

    // Pillar 2B: Reverse -> Home MUST also run ONE single seamless 240 ms dissolve with zoom == 1.00!
    engine.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..25 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    for _ in 0..16 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    engine.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    assert_eq!(
        engine.frame().reverse_exit_phase,
        ReverseExitPhase::DissolvingToNative
    );
    let mut home_exit_kawase = 0u32;
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
        let phase = engine.frame().reverse_exit_phase;
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert!(!st.flashed_reverse_blur_in_composite);
        if phase == ReverseExitPhase::DissolvingToNative {
            if st.kawase_ran {
                home_exit_kawase += 1;
            }
            assert_eq!(
                st.reverse_exit_zoom,
                Some(1.0),
                "Reverse -> Home exit must use 1.00x zoom (zero zoom-out jump)"
            );
        }
    }
    assert_eq!(
        home_exit_kawase, 1,
        "Reverse -> Home must run exactly 1 Kawase capture"
    );
    assert_eq!(engine.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!(!renderer.blur_holds_reverse);
}

#[test]
fn wave22b_boot_veil_renderer_fast_path_transitions_volume_and_zero_fullscreen_blend() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");

    let mut engine = KodoEngine::new_live();
    engine.set_paired_devices(&[crate::state::PairedDeviceUi::new(
        "Alexander’s iPhone",
        false,
        true,
    )]);
    assert!(engine.try_arm_boot_veil());

    // 1. Frame 1 Boot Veil fast path compiles ONLY 3 shaders (crest_veil, ribbon, msdf) —
    //    half of Home's 6 — with 3 draw calls, 0 UI planes, and 0 fullscreen blended passes!
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;
    renderer.warm_boot_veil_fast_path();
    assert_eq!(
        renderer.compiled_shader_count(),
        3,
        "Boot Veil fast path must compile strictly 3 shaders (crest_veil, ribbon, msdf)"
    );
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    let st0 = renderer.last_stats();
    assert!(st0.boot_veil_drawn);
    assert!((st0.boot_veil_alpha_drawn - 1.0).abs() < 1e-4);
    assert_eq!(st0.draw_calls, 3);
    assert_eq!(st0.active_ui_planes, 0);
    assert_eq!(st0.fullscreen_blended_passes, 0);
    assert!(
        !renderer.warm_next_deferred(),
        "deferred warmup must stay gated during 250 ms revealFade"
    );

    // 2. After 250 ms revealFade, calm Boot Veil silently warms all 12 shaders + FBOs + VBOs!
    for _ in 0..20 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());
    assert_eq!(renderer.compiled_shader_count(), 12);

    // 3. Volume HUD renders cleanly over Boot Veil with 0 fullscreen blended passes.
    engine.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: crate::state::AudioStream::Music,
            latched_stream: crate::state::AudioStream::Music,
            level: 28,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        now,
    );
    for _ in 0..10 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
    }
    let st_vol = renderer.last_stats();
    assert!(st_vol.boot_veil_drawn);
    assert_eq!(st_vol.active_ui_planes, 0);
    assert_eq!(st_vol.fullscreen_blended_passes, 0);

    // 4. Wave 25 2-stage Veil -> CarPlay:
    //    - Stage A (`ExitingToCarPlay`, `140 ms`): crest fades cleanly down to pure `#000000`
    //      with `0` CarPlay pixels drawn (`composite_unblur_branch == false`, zero additive flare!).
    //    - Stage B (`Inactive`, `320 ms`): `UNBLUR_EXT_FRAG` lifts live CarPlay from pure `#000000`
    //      (`unblur_fade_from_dark == 1.0`, `boot_veil_drawn == false`, `0` Home UI planes!).
    renderer.set_external_carplay_texture(Some((77, true)));
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    let mut saw_stage_a_crest_only = false;
    let mut saw_stage_b_unblur_only = false;
    for _ in 0..32 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_eq!(
            st.active_ui_planes, 0,
            "Home plane must never render during Veil -> CarPlay!"
        );
        assert_eq!(st.fullscreen_blended_passes, 0);
        if engine.frame().boot_veil_phase == crate::state::BootVeilPhase::ExitingToCarPlay {
            if st.boot_veil_drawn {
                saw_stage_a_crest_only = true;
            }
            assert!(
                !st.composite_unblur_branch,
                "Stage A crest fade MUST NOT overlap CarPlay unblur (zero additive flare!)"
            );
        } else if engine.frame().cp_unblur < 0.999 {
            saw_stage_b_unblur_only = true;
            assert!(
                !st.boot_veil_drawn,
                "Stage B CarPlay lift MUST NOT draw the Mazda crest"
            );
            assert!(
                st.composite_unblur_branch,
                "Stage B CarPlay lift must render through UNBLUR_EXT_FRAG"
            );
            assert!(
                (st.unblur_fade_from_dark - 1.0).abs() < 1e-4,
                "Stage B CarPlay lift must emerge cleanly from pure #000000 obsidian"
            );
        }
    }
    assert!(saw_stage_a_crest_only);
    assert!(saw_stage_b_unblur_only);

    // 5. Veil -> Home (`ExitingToHome`): 0 fullscreen blended passes while Home blooms behind!
    let mut eng_h = KodoEngine::new_live();
    eng_h.set_paired_devices(&[crate::state::PairedDeviceUi::new(
        "Alexander’s iPhone",
        false,
        true,
    )]);
    assert!(eng_h.try_arm_boot_veil());
    for _ in 0..20 {
        now += dt as f64;
        eng_h.step(dt, now);
        renderer.render_frame(&eng_h, 0);
    }
    eng_h.handle_input(KodoInput::CommanderRotate(1), now);
    let mut saw_veil_exit_home = false;
    for _ in 0..12 {
        now += dt as f64;
        eng_h.step(dt, now);
        renderer.render_frame(&eng_h, 0);
        let st = renderer.last_stats();
        assert_eq!(
            st.fullscreen_blended_passes, 0,
            "Veil -> Home dissolve must keep fullscreen_blended_passes == 0 on GC2000"
        );
        if st.boot_veil_drawn {
            saw_veil_exit_home = true;
        }
    }
    assert!(saw_veil_exit_home);
    assert!(!renderer.last_stats().boot_veil_drawn);
}

#[test]
fn wave23b_prewake_direct_carplay_renders_zero_home_frames_and_lifts_from_obsidian() {
    use crate::state::KodoInput;

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut engine = KodoEngine::new_live();
    engine.set_paired_devices(&[crate::state::PairedDeviceUi::new(
        "Alexander’s iPhone",
        false,
        true,
    )]);
    engine.enter_cold_stealth_sleep();
    engine.arm_boot_veil_for_wake();

    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;
    // Pre-warm shaders/FBOs calmly while dark (matching real Door-Open Stealth Pre-Wake!).
    for _ in 0..45 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        assert_eq!(renderer.last_stats().active_ui_planes, 0);
    }

    // Wireless CarPlay connects and binds its first NV12 DMABUF IDR in the dark before ACC ON.
    renderer.set_external_carplay_texture(Some((77, true)));
    engine.handle_input(KodoInput::CarPlayConnected(true), now);
    engine.handle_input(KodoInput::CarPlayVideoReady(true), now);
    now += dt as f64;
    engine.step(dt, now);
    renderer.render_frame(&engine, 0);
    assert_eq!(renderer.last_stats().active_ui_planes, 0);

    // ACC ON: wakes directly into CarPlay (`320 ms easeOutCubic` obsidian unblur, ZERO Home planes!).
    engine.handle_input(KodoInput::WakeSleep { awake: true }, now);
    let mut saw_obsidian_unblur = false;
    for _ in 0..24 {
        now += dt as f64;
        engine.step(dt, now);
        renderer.render_frame(&engine, 0);
        let st = renderer.last_stats();
        assert_eq!(
            st.active_ui_planes, 0,
            "Pre-wake direct CarPlay must NEVER render a Home/native UI plane!"
        );
        assert!(
            !st.mist_ran,
            "Pre-wake direct CarPlay must NEVER render mist!"
        );
        assert!(!st.boot_veil_drawn);
        assert_eq!(st.fullscreen_blended_passes, 0);
        if engine.frame().cp_unblur < 0.999 {
            saw_obsidian_unblur = true;
            assert!(
                (st.unblur_fade_from_dark - 1.0).abs() < 1e-4,
                "Pre-wake direct CarPlay must lift cleanly from pure #000000 obsidian"
            );
        }
    }
    assert!(saw_obsidian_unblur);
    assert!(engine.frame().cp_unblur >= 0.999);
    assert!(engine.frame().cp_w >= 0.999);
}

#[test]
fn wave25_cold_reverse_warms_when_settled_stale_blur_gates_dpfg_and_dark_idr_zero_topbar() {
    use crate::state::{KodoInput, ReverseExitPhase, Screen};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let dt = 1.0 / 60.0;
    let mut now = 0.0f64;

    // 1. Steady cold-boot Reverse unblocks `deferred_warm_allowed` & `warm_next_deferred()`
    //    so `GREENLIGHT_KODO_WARMED` never stalls 24-28 s while backing out of a garage!
    let mut eng = KodoEngine::new_live();
    eng.enter_cold_reverse_boot(true, false);
    renderer.warm_reverse_path();
    assert_eq!(renderer.compiled_shader_count(), 1);
    for _ in 0..20 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert!(
        renderer.is_deferred_warm_allowed(),
        "steady live cold-Reverse must allow paced deferred warmup"
    );
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());

    // 2. `Reverse -> CarPlay` exit keeps `has_stale_reverse_blur() == true` through `UnblurringCarPlay`
    //    and clears it on the first `Idle` GLES2 frame (prevents DP-FG from bypassing VRAM clear!).
    renderer.set_external_carplay_texture(Some((77, true)));
    eng.handle_input(KodoInput::CarPlayConnected(true), now);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), now);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, now);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    now += dt as f64;
    eng.step(dt, now);
    renderer.render_frame(&eng, 0);
    assert!(renderer.has_captured_reverse_exit_blur());
    assert!(renderer.has_stale_reverse_blur());
    // Finish 240 ms UnblurringCarPlay -> Idle, WITHOUT rendering the post-Idle GLES2 frame yet:
    for _ in 0..18 {
        now += dt as f64;
        eng.step(dt, now);
    }
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!(
        renderer.has_stale_reverse_blur(),
        "stale Reverse blur flag MUST stay true until 1 GLES2 Idle frame clears fbo_blur_b!"
    );
    renderer.render_frame(&eng, 0);
    assert!(
        !renderer.has_stale_reverse_blur(),
        "first GLES2 Idle frame must clear fbo_blur_b and release DP-FG gate"
    );

    // 3. Mid-Reverse camera lock loss holds pure #000000 (0 draw calls, 0 CarPlay/Home flash!).
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, now);
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        now,
    );
    for _ in 0..15 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        now,
    );
    now += dt as f64;
    eng.step(dt, now);
    renderer.render_frame(&eng, 0);
    assert_eq!(renderer.last_stats().draw_calls, 0);
    assert_eq!(renderer.last_stats().active_ui_planes, 0);

    // 4. Pre-wake direct CarPlay waiting for first IDR (`waiting_dark_cp_idr`): pure #000000,
    //    0 draw calls, 0 Top Bar, 0 Home planes, 0 Boot Veil replay!
    let mut eng_wait = KodoEngine::new_live();
    eng_wait.set_paired_devices(&[crate::state::PairedDeviceUi::new(
        "Alexander’s iPhone",
        false,
        true,
    )]);
    eng_wait.enter_cold_stealth_sleep();
    eng_wait.arm_boot_veil_for_wake();
    eng_wait.handle_input(KodoInput::CarPlayConnected(true), 5.0);
    eng_wait.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
    eng_wait.step(dt, 6.016);
    renderer.render_frame(&eng_wait, 0);
    assert_eq!(eng_wait.frame().screen, Screen::CarPlay);
    assert_eq!(renderer.last_stats().draw_calls, 0);
    assert_eq!(renderer.last_stats().active_ui_planes, 0);
    assert!(!renderer.last_stats().boot_veil_drawn);
}

#[test]
fn wave29_vehicle_app_all_tabs_zero_gl_errors_zero_vbo_grow_and_settings_badges() {
    use crate::state::{
        CapabilitySupport, HOME_STOP_VEHICLE, HalHello, HardKey, KodoInput, KodoVehicleState,
        Screen, SettingCategoryId, VEHICLE_BCM_UI_ORDER, VehicleSettingDescriptor,
        VehicleSettingValue, VehicleTab, vehicle_setting_default_i32,
    };
    use mzd_protocol::{
        EEM_VALID_CLUSTER_AVG, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW,
        EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN, EEM_VALID_ISTOP_READINESS,
        EEM_VALID_ISTOP_STATE, EEM_VALID_PULSES, EEM_VALID_UNITS, EnergyEconomyEvent,
        GuestStorageBacking, GuestStorageInfo, ISTOP_FLAG_DENY_AC, ISTOP_FLAG_PT_READY,
        IgnitionState, MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE,
        MAINT_VALID_OIL_DTR_PCT, MAINT_VALID_OIL_DTR_WARN, MAINT_VALID_OIL_LEVEL_MONITOR,
        MAINT_VALID_OIL_LEVEL_SENS_WARN, MaintenanceEvent, VehicleGear, VehicleRegion,
    };

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let dt = 1.0 / 60.0;
    let mut now = 1.0f64;

    let mut eng = KodoEngine::new_live();
    eng.handle_input(KodoInput::WakeSleep { awake: true }, now);
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), now);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 676,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        now,
    );

    // Populate all 31 Vehicle settings so Settings -> Vehicle exercises badges on Toggle/Slider/Cycle!
    let hello = HalHello {
        board_id: "mazda-gen1-imx6q".into(),
        display: [800, 480],
        has_backup_camera: true,
        has_carplay: true,
        has_tuner: true,
        has_hud: true,
        hud_support: CapabilitySupport::Verified,
        hud_live_tx_enabled: true,
        bose_amp: true,
        max_volume: 63,
        region: VehicleRegion::NorthAmerica,
        boot1_bytes: 0,
        verified_eq_mask: 0,
        verified_bcm_mask: VEHICLE_BCM_UI_ORDER
            .iter()
            .fold(0u32, |acc, &k| acc | k.mask_bit()),
        audio_eq: Vec::new(),
        vehicle_settings: VEHICLE_BCM_UI_ORDER
            .iter()
            .map(|&k| VehicleSettingDescriptor {
                key_id: k,
                key: k.as_str().to_string(),
                support: CapabilitySupport::Verified,
                value_kind: u8::from(!k.is_bool()),
                live_tx: true,
            })
            .collect(),
        guest_storage: GuestStorageInfo {
            path: "/var/lib/mzd/guest/greenlight".into(),
            backing: GuestStorageBacking::Memory,
            quota_bytes: 0,
        },
    };
    let veh_st = KodoVehicleState::from_hal_hello(
        &hello,
        65,
        |_| 0,
        |k| {
            if k.is_bool() {
                VehicleSettingValue::Bool(vehicle_setting_default_i32(k) != 0)
            } else {
                VehicleSettingValue::Int(vehicle_setting_default_i32(k))
            }
        },
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh_st), now);

    // Warm up streaming VBOs with peak i-ELOOP regen geometry before locking vbo_grow_count == 0
    let eco_regen = EnergyEconomyEvent {
        valid_mask: EEM_VALID_CLUSTER_AVG
            | EEM_VALID_PULSES
            | EEM_VALID_UNITS
            | mzd_protocol::EEM_VALID_REGEN_EQUIP
            | mzd_protocol::EEM_VALID_FUEL_EQUIP
            | EEM_VALID_IELOOP_FLOW
            | EEM_VALID_IELOOP_BARS
            | EEM_VALID_IELOOP_TOTALS
            | EEM_VALID_IELOOP_WARN
            | EEM_VALID_ISTOP_STATE
            | EEM_VALID_ISTOP_READINESS,
        odo_pulse_total: 20_000,
        fuel_pulse_total: 1_500,
        cluster_avg_fuel_raw: 749,
        dist_unit_cfg: 2,
        regen_type: 2,
        fuel_type: 10,
        cap_soc_level: 4,
        cap_charge_bar_lvl: 4,
        cap_soc_pct_warn: 72,
        energy_flow_state: 1,
        regen_bar_lvl: 4,
        regen_power_iel_raw: 1800,
        elec_load_iel_raw: 360,
        istop_flags: ISTOP_FLAG_PT_READY | ISTOP_FLAG_DENY_AC,
        ..EnergyEconomyEvent::default()
    };
    let maint = MaintenanceEvent {
        valid_mask: MAINT_VALID_OIL_DTR_PCT
            | MAINT_VALID_OIL_DTR_ACTIVE
            | MAINT_VALID_OIL_DTR_WARN
            | MAINT_VALID_OIL_LEVEL_MONITOR
            | MAINT_VALID_OIL_LEVEL_SENS_WARN
            | MAINT_VALID_MAINT_WRENCH,
        oil_deterioration_pct: 74,
        oil_deterioration_active: 1,
        oil_deterioration_warn: 0,
        oil_level_monitor: 4,
        oil_level_sens_warn: 0,
        maint_wrench_active: 0,
        ..MaintenanceEvent::default()
    };
    // Settle initial wake animation (~1.0 s) and complete paced deferred warmup (identical to live
    // greenlightd post-boot steady state) BEFORE opening Vehicle, proving even the VERY FIRST
    // Home -> Vehicle (i-ELOOP) crossfade emits strictly 0 mid-transition `glBufferData` allocations!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..60 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    assert!(renderer.is_deferred_warm_allowed());
    while renderer.warm_next_deferred() {}
    assert!(renderer.is_all_warmed());

    // Reset counters: ALL Wave 29 transitions & screens below MUST emit 0 VBO reallocations!
    mock_gl::reset_counters();

    let mut check_frames = |e: &mut KodoEngine, t: &mut f64, tag: &str, count: usize| {
        for i in 0..count {
            *t += dt as f64;
            e.step(dt, *t);
            renderer.render_frame(e, 0);
            let st = renderer.last_stats();
            assert_eq!(st.vbo_grow_count, 0, "{tag} frame {i} grew VBO: {st:?}");
            assert!(
                st.draw_calls <= 10,
                "{tag} frame {i} draw_calls={} > 10",
                st.draw_calls
            );
            if i + 1 == count {
                assert!(
                    st.ribbon_verts > 0 && st.text_verts > 0,
                    "{tag} final settled frame rendered empty: {st:?}"
                );
            }
        }
    };

    // 1. Live Home -> Vehicle (i-ELOOP regen) crossfade + steady regen + discharge + unobserved
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_regen), now);
    eng.handle_input(KodoInput::MaintenanceUpdated(maint), now);
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), now);
    check_frames(&mut eng, &mut now, "Home->Vehicle/i-ELOOP regen", 24);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            energy_flow_state: 2,
            cap_to_elec_active: 1,
            regen_power_iel_raw: 0,
            regen_bar_lvl: 0,
            ..eco_regen
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "Vehicle/i-ELOOP discharge", 12);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: mzd_protocol::EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "Vehicle/i-ELOOP unobserved", 8);

    // 2. Economy tab (restore live eco & advance trip)
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_regen), now);
    eng.handle_input(KodoInput::CommanderRotate(1), now);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
    check_frames(&mut eng, &mut now, "Vehicle/Economy", 15);

    // 3. Maintenance tab + Concept C inline drill-down + ConfirmKind::MaintenanceReset overlay while parked
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        now,
    );
    eng.handle_input(KodoInput::CommanderRotate(2), now);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now); // Actions zone (row 0 = Oil)
    check_frames(&mut eng, &mut now, "Vehicle/Maintenance", 12);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now); // Open inline drill-down
    assert!(eng.frame().vehicle_maint_editing);
    check_frames(&mut eng, &mut now, "Vehicle/Maintenance DrillDown", 8);
    // Navigate to Reset row & push to open ConfirmKind::MaintenanceReset
    eng.handle_input(KodoInput::CommanderRotate(5), now);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert!(eng.frame().confirm_active.is_some());
    check_frames(&mut eng, &mut now, "Vehicle/Maintenance Confirm", 12);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);

    // 4. Home Stop 3 (5-bead liquid mercury via RibbonBatcher!)
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    while eng.frame().home_idx < HOME_STOP_VEHICLE {
        eng.handle_input(KodoInput::CommanderRotate(1), now);
    }
    check_frames(&mut eng, &mut now, "Home/Stop 3 Vehicle", 15);

    // 5. Settings -> Vehicle with "Park Required" and "Ignition Required" badges across rows
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
        now,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 300,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        now,
    );
    for _ in 0..8 {
        eng.handle_input(KodoInput::CommanderRotate(1), now);
    }
    check_frames(&mut eng, &mut now, "Settings/Vehicle Park Required", 12);
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), now);
    check_frames(&mut eng, &mut now, "Settings/Vehicle Ignition Required", 10);
}

#[test]
fn wave30_vehicle_v3_all_4_ieloop_states_skyline_recent_drives_and_drilldown_zero_vbo_grow() {
    use crate::state::{
        HardKey, KodoInput, KodoMaintenanceSchedules, MaintenanceScheduleSlot, PowertrainTelemetry,
        RecentDriveEntry, Screen, VehicleTab,
    };
    use mzd_protocol::{
        DCDC_FLAG_CTL_START, DCDC_FLAG_DIR_CNNCT_RLY, EEM_VALID_CLUSTER_AVG, EEM_VALID_DCDC,
        EEM_VALID_FUEL_EQUIP, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW,
        EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN, EEM_VALID_PULSES, EEM_VALID_REGEN_EQUIP,
        EEM_VALID_UNITS, EnergyEconomyEvent, IgnitionState, MAINT_VALID_MAINT_WRENCH,
        MAINT_VALID_OIL_DTR_ACTIVE, MAINT_VALID_OIL_DTR_PCT, MAINT_VALID_OLS_VARIANT,
        MaintenanceEvent, VehicleGear,
    };

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    mock_gl::reset_counters();
    let mut renderer = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 1.0f64;

    eng.handle_input(KodoInput::WakeSleep { awake: true }, now);
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), now);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 676,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        now,
    );
    eng.handle_input(KodoInput::UtcDayUpdated(Some(20_808)), now);
    eng.handle_input(KodoInput::BatteryVoltageUpdated(Some(13_920)), now);
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            coolant_temp_c: Some(88),
            engine_rpm: Some(1_850),
            odometer_km: Some(98_420),
            fuel_level_raw: Some(124),
            accel_pedal_raw: Some(0),
            ..PowertrainTelemetry::default()
        }),
        now,
    );

    // Settle initial wake & complete paced deferred warmup before asserting vbo_grow_count == 0
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..60 {
        now += dt as f64;
        eng.step(dt, now);
        renderer.render_frame(&eng, 0);
    }
    while renderer.warm_next_deferred() {}
    mock_gl::reset_counters();

    let base_eco = EnergyEconomyEvent {
        valid_mask: EEM_VALID_CLUSTER_AVG
            | EEM_VALID_PULSES
            | EEM_VALID_UNITS
            | EEM_VALID_REGEN_EQUIP
            | EEM_VALID_FUEL_EQUIP
            | EEM_VALID_IELOOP_FLOW
            | EEM_VALID_IELOOP_BARS
            | EEM_VALID_IELOOP_TOTALS
            | EEM_VALID_IELOOP_WARN
            | EEM_VALID_DCDC,
        odo_pulse_total: 100_000,
        fuel_pulse_total: 10_000,
        cluster_avg_fuel_raw: 676,
        dist_unit_cfg: 2,
        fuel_unit_cfg: 1, // 0x0134 b11 real US Mazda3 default (dist=2 Miles -> MPG)
        regen_type: 2,
        fuel_type: 2,
        cap_charge_bar_lvl: 5,
        cap_soc_pct_warn: 78,
        regen_bar_lvl: 5,
        regen_power_iel_raw: 1800,
        elec_load_iel_raw: 360,
        dcdc_flags: DCDC_FLAG_CTL_START,
        dcdc_out_u_rq: 158,
        regen_ctl_stat: 2,
        ..EnergyEconomyEvent::default()
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(base_eco), now);
    eng.handle_input(
        KodoInput::MaintenanceUpdated(MaintenanceEvent {
            valid_mask: MAINT_VALID_OIL_DTR_PCT
                | MAINT_VALID_OIL_DTR_ACTIVE
                | MAINT_VALID_OLS_VARIANT
                | MAINT_VALID_MAINT_WRENCH,
            oil_deterioration_pct: 70,
            oil_deterioration_active: 1,
            ols_variant: 0,
            ..MaintenanceEvent::default()
        }),
        now,
    );
    eng.handle_input(
        KodoInput::MaintenanceSchedulesLoaded(KodoMaintenanceSchedules {
            oil_flexible: false,
            oil: MaintenanceScheduleSlot {
                enabled: true,
                interval_km: 12_070,
                interval_months: 6,
                last_reset_odo_km: Some(94_800),
                last_reset_utc_day: Some(20_740),
            },
            tires: MaintenanceScheduleSlot {
                enabled: true,
                interval_km: 12_070,
                interval_months: 0,
                last_reset_odo_km: Some(92_000),
                last_reset_utc_day: Some(20_700),
            },
            scheduled: MaintenanceScheduleSlot {
                enabled: false,
                interval_km: 24_140,
                interval_months: 12,
                last_reset_odo_km: None,
                last_reset_utc_day: None,
            },
        }),
        now,
    );
    eng.handle_input(
        KodoInput::RecentDrivesLoaded {
            entries: [
                RecentDriveEntry {
                    l_per_100km: 7.9,
                    dist_km: 14.0,
                    utc_day: 20_803,
                },
                RecentDriveEntry {
                    l_per_100km: 6.6,
                    dist_km: 29.0,
                    utc_day: 20_804,
                },
                RecentDriveEntry {
                    l_per_100km: 7.1,
                    dist_km: 18.0,
                    utc_day: 20_805,
                },
                RecentDriveEntry {
                    l_per_100km: 6.0,
                    dist_km: 41.0,
                    utc_day: 20_806,
                },
                RecentDriveEntry {
                    l_per_100km: 7.5,
                    dist_km: 12.0,
                    utc_day: 20_807,
                },
                RecentDriveEntry::default(),
            ],
            len: 5,
        },
        now,
    );
    eng.vehicle_telemetry_mut().skyline.seed_mpg_samples(
        &[
            26.0, 30.0, 35.0, 42.0, 31.0, 28.0, 36.0, 44.0, 39.0, 33.0, 30.0, 38.0, 41.0, 36.0,
            38.0,
        ],
        &[
            false, false, true, true, false, false, true, true, false, false, false, true, true,
            false, true,
        ],
    );

    let mut check_frames = |e: &mut KodoEngine, t: &mut f64, tag: &str, count: usize| {
        for i in 0..count {
            *t += dt as f64;
            e.step(dt, *t);
            renderer.render_frame(e, 0);
            let st = renderer.last_stats();
            assert_eq!(st.vbo_grow_count, 0, "{tag} frame {i} grew VBO: {st:?}");
            assert!(
                st.draw_calls <= 10,
                "{tag} frame {i} draws={}",
                st.draw_calls
            );
        }
    };

    // All 4 i-ELOOP states
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), now);
    check_frames(&mut eng, &mut now, "W30/i-ELOOP Regen", 16);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            regen_bar_lvl: 0,
            regen_power_iel_raw: 0,
            regen_ctl_stat: 1,
            cap_soc_pct_warn: 85,
            dcdc_flags: DCDC_FLAG_CTL_START,
            ..base_eco
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "W30/i-ELOOP CapacitorSupply", 12);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            regen_bar_lvl: 0,
            regen_power_iel_raw: 0,
            regen_ctl_stat: 1,
            cap_soc_pct_warn: 36,
            dcdc_flags: DCDC_FLAG_CTL_START | DCDC_FLAG_DIR_CNNCT_RLY,
            ..base_eco
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "W30/i-ELOOP Direct12V Normal", 12);
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            coolant_temp_c: Some(4),
            engine_rpm: Some(1_250),
            ..PowertrainTelemetry::default()
        }),
        now,
    );
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            regen_bar_lvl: 0,
            regen_power_iel_raw: 0,
            regen_ctl_stat: 0,
            cap_soc_pct_warn: 36,
            dcdc_flags: 0,
            ..base_eco
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "W30/i-ELOOP Cold DcDcStandby", 12);

    // Economy Skyline + Metric L/100km DFCO (0.0 L/100km) + Recent Drives toggle
    eng.handle_input(KodoInput::CommanderRotate(1), now);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
    check_frames(&mut eng, &mut now, "W30/Economy Skyline", 12);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dist_unit_cfg: 1, // Metric km
            fuel_unit_cfg: 1, // L/100km
            odo_pulse_total: base_eco.odo_pulse_total + 100,
            fuel_pulse_total: base_eco.fuel_pulse_total,
            ..base_eco
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "W30/Economy Metric L100 DFCO", 35);
    assert!(eng.vehicle_telemetry().skyline.instant_is_dfco);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    check_frames(&mut eng, &mut now, "W30/Economy RecentDrives", 12);
    eng.handle_input(KodoInput::KeyPress(HardKey::Up), now); // Actions -> Tabs on Economy

    // Maintenance Concept C summary + Fixed Oil drill-down + Tire Rotation drill-down
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        now,
    );
    eng.handle_input(KodoInput::CommanderRotate(2), now);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    check_frames(&mut eng, &mut now, "W30/Maint Summary Oil", 8);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    check_frames(&mut eng, &mut now, "W30/Maint DrillDown Oil Fixed", 10);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);
    eng.handle_input(KodoInput::CommanderRotate(1), now); // Tire Rotation
    check_frames(&mut eng, &mut now, "W30/Maint Summary Tires", 8);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    check_frames(&mut eng, &mut now, "W30/Maint DrillDown Tires", 10);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), now); // Pop Tire detail -> Maintenance summary
    eng.handle_input(KodoInput::KeyPress(HardKey::Up), now); // Actions -> Tabs on Maintenance

    // 2-tab non-i-ELOOP trim redirect renders cleanly with 0 VBO grows
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            regen_type: 0,
            ..base_eco
        }),
        now,
    );
    check_frames(&mut eng, &mut now, "W30/2Tab Non-iELOOP", 10);
}

#[test]
fn wave32b_grouped_vehicle_settings_subpages_and_system_units_zero_vbo_grow() {
    use crate::state::{
        CapabilitySupport, HalHello, HardKey, IgnitionState, KodoInput, KodoVehicleState, NavRoute,
        Screen, SettingCategoryId, VEHICLE_BCM_UI_ORDER, VehicleGear, VehicleSettingDescriptor,
        VehicleSettingValue, VehicleSettingsGroup, vehicle_setting_default_i32,
    };
    use mzd_protocol::{GuestStorageBacking, GuestStorageInfo, VehicleRegion};

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    mock_gl::reset_counters();
    let mut ren = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut eng = KodoEngine::new_live();
    let mut now = 1.0f64;
    eng.handle_input(KodoInput::WakeSleep { awake: true }, now);
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), now);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        now,
    );
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    for _ in 0..60 {
        now += 1.0 / 60.0;
        eng.step(1.0 / 60.0, now);
        ren.render_frame(&eng, 0);
    }
    assert!(ren.is_deferred_warm_allowed());
    while ren.warm_next_deferred() {}
    assert!(ren.is_all_warmed());
    mock_gl::reset_counters();
    let hello = HalHello {
        board_id: "mazda-gen1-imx6q".into(),
        display: [800, 480],
        has_backup_camera: true,
        has_carplay: true,
        has_tuner: true,
        has_hud: true,
        hud_support: CapabilitySupport::Verified,
        hud_live_tx_enabled: true,
        bose_amp: true,
        max_volume: 63,
        region: VehicleRegion::NorthAmerica,
        boot1_bytes: 0,
        verified_eq_mask: 0,
        verified_bcm_mask: VEHICLE_BCM_UI_ORDER
            .iter()
            .fold(0u32, |acc, &k| acc | k.mask_bit()),
        audio_eq: Vec::new(),
        vehicle_settings: VEHICLE_BCM_UI_ORDER
            .iter()
            .map(|&k| VehicleSettingDescriptor {
                key_id: k,
                key: k.as_str().into(),
                support: CapabilitySupport::Verified,
                value_kind: u8::from(!k.is_bool()),
                live_tx: true,
            })
            .collect(),
        guest_storage: GuestStorageInfo {
            path: "/var/lib/mzd/guest/greenlight".into(),
            backing: GuestStorageBacking::Memory,
            quota_bytes: 0,
        },
    };
    let veh_st = KodoVehicleState::from_hal_hello(
        &hello,
        75,
        |_| 0,
        |k| {
            if k.is_bool() {
                VehicleSettingValue::Bool(vehicle_setting_default_i32(k) != 0)
            } else {
                VehicleSettingValue::Int(vehicle_setting_default_i32(k))
            }
        },
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh_st), now);
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), now);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
        now,
    );
    for _ in 0..20 {
        now += 1.0 / 60.0;
        eng.step(1.0 / 60.0, now);
    }

    let mut check = |eng: &mut KodoEngine, now: &mut f64, tag: &str| {
        for _ in 0..8 {
            *now += 1.0 / 60.0;
            eng.step(1.0 / 60.0, *now);
            ren.render_frame(eng, 0);
            let st = ren.last_stats();
            assert_eq!(st.vbo_grow_count, 0, "[{tag}] unexpected VBO grow");
            assert!(st.draw_calls > 0, "[{tag}] expected active draw calls");
        }
    };

    // 1. Grouped Vehicle root (5 groups)
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    check(&mut eng, &mut now, "W32B/VehicleGroupsRoot");

    // 2. Drill into Door Locks & Lighting sub-pages (single flush-left `< <Group Name>` header)
    eng.handle_input(
        KodoInput::CommanderRotate(VehicleSettingsGroup::DoorLocks.index() as i8),
        now,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
    );
    check(&mut eng, &mut now, "W32B/GroupDoorLocks");

    eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);
    eng.handle_input(KodoInput::CommanderRotate(1), now); // Lighting
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::Lighting.as_u8())
    );
    check(&mut eng, &mut now, "W32B/GroupLighting");

    // 3. System tab with 3 regional units at top
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), now);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::System),
        now,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), now);
    check(&mut eng, &mut now, "W32B/SystemUnits");
}

#[test]
fn vehicle_status_tab_and_restrained_home_alert_zero_vbo_grow_and_calm_parity() {
    use crate::state::{HOME_STOP_VEHICLE, KodoInput, Screen, VehicleTab};
    use mzd_protocol::{
        ADAS_FAULT_SCBS_BLOCKED, BODY_VALID_DOORS, BODY_VALID_FBCM, BODY_VALID_LIGHTS_WIPERS,
        BODY_VALID_STOP_HAZARD, BSM_RCTA_LEFT, BSM_RCTA_RIGHT, BodyLightingWipersEvent,
        DOOR_AJAR_DRIVER, DOOR_AJAR_REAR_LEFT, EEM_VALID_REGEN_EQUIP, EXT_LAMP_HEADLIGHT_FAULT,
        EXT_LAMP_HIGH_BEAM, EXT_LAMP_PARK, EXT_LAMP_STOP, EnergyEconomyEvent, IgnitionState,
        KEY_FLAG_BATTERY_LOW, KEY_FLAG_GREEN, KEY_FLAG_NOT_FOUND, KEYLESS_VALID_START_KEY,
        KEYLESS_VALID_STATUS, KeylessDriverEvent, OCCUPANT_AIRBAG_WARN, SAFETY_VALID_BSM,
        SAFETY_VALID_DSC, SAFETY_VALID_RCM, SAFETY_VALID_SCBS, SAFETY_VALID_TPMS, SafetyAdasEvent,
        TURN_HAZARD_LEFT, VehicleGear,
    };

    let _guard = mock_gl::LOCK.lock().unwrap_or_else(|e| e.into_inner());
    mock_gl::reset_counters();
    let mut ren = KodoRenderer::new(
        mock_gl::make_gl(mock_gl::MODE_GLES2_GC2000),
        MsdfAtlas::builtin(),
    )
    .expect("GLES2 GC2000 renderer");
    let mut eng = KodoEngine::new_live();
    let dt = 1.0 / 60.0;
    let mut now = 1.0f64;

    eng.handle_input(KodoInput::WakeSleep { awake: true }, now);
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), now);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        now,
    );
    eng.handle_input(KodoInput::GoScreen(Screen::Home), now);
    while eng.frame().home_idx < HOME_STOP_VEHICLE {
        eng.handle_input(KodoInput::CommanderRotate(1), now);
    }
    for _ in 0..120 {
        now += dt as f64;
        eng.step(dt, now);
        ren.render_frame(&eng, 0);
    }
    assert!(
        ren.is_deferred_warm_allowed(),
        "Home must settle so deferred VBO prewarm runs"
    );
    while ren.warm_next_deferred() {}
    mock_gl::reset_counters();

    // 1. Calm Home parity: zero extra vertices when home_high_priority_alert() is None,
    //    even if low-priority BSM / Washer warnings are active!
    let mut eng_low = eng.clone();
    eng_low.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_LIGHTS_WIPERS,
            washer_fluid_level: 1,
            ..BodyLightingWipersEvent::default()
        }),
        now,
    );
    eng_low.handle_input(
        KodoInput::SafetyAndAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_BSM,
            bsm_warn_left: 1,
            ..SafetyAdasEvent::default()
        }),
        now,
    );
    assert_eq!(eng_low.vehicle_telemetry().home_high_priority_alert(), None);

    now += dt as f64;
    eng.step(dt, now);
    eng_low.step(dt, now);
    ren.render_frame(&eng, 0);
    let calm_stats = ren.last_stats();
    ren.render_frame(&eng_low, 0);
    let low_stats = ren.last_stats();
    assert_eq!(
        calm_stats.ribbon_verts, low_stats.ribbon_verts,
        "calm Home must draw 0 extra ribbon vertices for non-high-priority telemetry"
    );
    assert_eq!(
        calm_stats.text_verts, low_stats.text_verts,
        "calm Home must draw 0 extra text vertices for non-high-priority telemetry"
    );

    // 2. Active high-priority Home alert adds restrained indicator vertices/glyphs with 0 VBO grow.
    let mut eng_alert = eng.clone();
    eng_alert.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_DOORS,
            doors_ajar_mask: DOOR_AJAR_DRIVER,
            ..BodyLightingWipersEvent::default()
        }),
        now,
    );
    eng_alert.step(dt, now + dt as f64);
    ren.render_frame(&eng_alert, 0);
    let alert_stats = ren.last_stats();
    assert_eq!(alert_stats.vbo_grow_count, 0);
    assert!(
        alert_stats.ribbon_verts > calm_stats.ribbon_verts
            && alert_stats.text_verts > calm_stats.text_verts,
        "active high-priority Home alert must render restrained indicator + whisper line"
    );

    // 3. Render all 4 Vehicle -> Status states with 0 VBO grow and bounded draw calls / verts!
    let mut check_status = |e: &mut KodoEngine, t: &mut f64, tag: &str| {
        for i in 0..10 {
            *t += dt as f64;
            e.step(dt, *t);
            ren.render_frame(e, 0);
            let st = ren.last_stats();
            assert_eq!(st.vbo_grow_count, 0, "[{tag}] frame {i} grew VBO: {st:?}");
            assert!(
                st.draw_calls <= 10,
                "[{tag}] frame {i} draw_calls={}",
                st.draw_calls
            );
            assert!(
                st.ribbon_verts < 20_000,
                "[{tag}] frame {i} ribbon_verts={}",
                st.ribbon_verts
            );
        }
    };

    // 3a. Waiting for Telemetry (`valid_mask == 0`)
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), now);
    eng.handle_input(KodoInput::CommanderRotate(2), now);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Status);
    check_status(&mut eng, &mut now, "Status/Waiting");

    // 3b. All Systems Normal (observed calm telemetry + Driver 1)
    eng.handle_input(
        KodoInput::KeylessAndDriverUpdated(KeylessDriverEvent {
            valid_mask: KEYLESS_VALID_STATUS | KEYLESS_VALID_START_KEY,
            engine_start_key: 1,
            key_flags: KEY_FLAG_GREEN,
            ..KeylessDriverEvent::default()
        }),
        now,
    );
    eng.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_DOORS | BODY_VALID_LIGHTS_WIPERS | BODY_VALID_STOP_HAZARD,
            headlight_mode: 2,
            ..BodyLightingWipersEvent::default()
        }),
        now,
    );
    eng.handle_input(
        KodoInput::SafetyAndAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_RCM | SAFETY_VALID_BSM | SAFETY_VALID_TPMS | SAFETY_VALID_DSC,
            ..SafetyAdasEvent::default()
        }),
        now,
    );
    check_status(&mut eng, &mut now, "Status/AllNormal");

    // 3c. Doors + Exterior Lamps + BSM + TPMS + Moving Critical promotion
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 120,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        now,
    );
    eng.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_DOORS
                | BODY_VALID_LIGHTS_WIPERS
                | BODY_VALID_STOP_HAZARD
                | BODY_VALID_FBCM,
            doors_ajar_mask: DOOR_AJAR_DRIVER | DOOR_AJAR_REAR_LEFT,
            turn_hazard_mask: TURN_HAZARD_LEFT,
            exterior_lamp_mask: EXT_LAMP_HIGH_BEAM
                | EXT_LAMP_PARK
                | EXT_LAMP_STOP
                | EXT_LAMP_HEADLIGHT_FAULT,
            headlight_mode: 2,
            washer_fluid_level: 1,
            brake_fluid_level: 1,
            oil_pressure_warn: 1,
            ..BodyLightingWipersEvent::default()
        }),
        now,
    );
    eng.handle_input(
        KodoInput::KeylessAndDriverUpdated(KeylessDriverEvent {
            valid_mask: KEYLESS_VALID_STATUS | KEYLESS_VALID_START_KEY,
            engine_start_key: 2,
            key_flags: KEY_FLAG_NOT_FOUND | KEY_FLAG_BATTERY_LOW,
            ..KeylessDriverEvent::default()
        }),
        now,
    );
    eng.handle_input(
        KodoInput::SafetyAndAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_RCM
                | SAFETY_VALID_BSM
                | SAFETY_VALID_TPMS
                | SAFETY_VALID_DSC
                | SAFETY_VALID_SCBS,
            occupant_flags: OCCUPANT_AIRBAG_WARN,
            bsm_warn_left: 1,
            bsm_warn_right: 1,
            bsm_rcta_flags: BSM_RCTA_LEFT | BSM_RCTA_RIGHT,
            tpms_lamp: 1,
            abs_lamp: 1,
            adas_fault_flags: ADAS_FAULT_SCBS_BLOCKED,
            ..SafetyAdasEvent::default()
        }),
        now,
    );
    assert!(eng.vehicle_telemetry().status_warning_count() > 4);
    check_status(&mut eng, &mut now, "Status/MultiWarningsOverflow");
}
