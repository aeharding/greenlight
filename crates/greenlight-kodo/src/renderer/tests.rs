//! Unit tests for the Kodo GLES2 renderer, shaders, cartography, and MSDF glyph budget.

use super::maps::{map_label_fits_glyph_budget, MAP_HUD_TEXT_GLYPH_RESERVE};
use super::*;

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
        shaders::COMPOSITE_EXT_FRAG,
        shaders::REVERSE_EXT_FRAG,
        shaders::RIBBON_VERT,
        shaders::RIBBON_FRAG,
        shaders::MERCURY_VERT,
        shaders::MERCURY_FRAG,
        shaders::VOL_VEIL_VERT,
        shaders::VOL_VEIL_FRAG,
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
        shaders::COMPOSITE_EXT_FRAG,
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
    batch.push_home_horizon(0.0, [0.22, 0.56, 0.42], 0.5, 0.5, 1.0, 1.0);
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
    use greenlight_hal::HudManeuver;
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
    let road = [(50.0, 400.0), (240.0, 320.0), (420.0, 210.0), (700.0, 140.0)];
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
    assert!(labels_emitted >= 8, "should still admit primary labels cleanly");
    assert!(labels_emitted < 32, "dense 32-label burst must hit reserve guard");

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
    ribbons.push_home_horizon(0.5, [0.22, 0.56, 0.42], 0.3, 0.6, 1.0, 1.0);
    ribbons.push_carplay_carrier_arcs([0.22, 0.56, 0.42], 1.2, 1.0, 1.0);
    ribbons.push_woven_silk_wave(266.0, 400.0, 0.8, 1.2, [0.5, 0.7, 0.9], 0.2, 1.0);
    let poly = [(40.0, 40.0), (260.0, 50.0), (240.0, 220.0), (60.0, 210.0)];
    for _ in 0..80 {
        ribbons.push_filled_polygon(&poly, [0.016, 0.043, 0.082, 1.0]);
        ribbons.push_map_polyline(&poly, 4.0, None, [0.35, 0.48, 0.62, 1.0], true);
    }
    ribbons.push_volume_filament(0.75, 0.8, [0.96, 0.98, 1.0], 1.0, 1.2);
    ribbons.push_tapered_h_beam(400.0, 388.0, 140.0, 1.0, 3.0, 1.0, [0.38, 0.65, 0.98, 0.9], 32);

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
            text.push_truncated(&label, 220.0, 200.0 + ox, 200.0 + oy, FontWeight::Regular, 18.0, TextAlign::Center, shadow);
        }
        text.push_truncated(&label, 220.0, 200.0, 200.0, FontWeight::Regular, 18.0, TextAlign::Center, fg);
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
        text.push_text(s, 400.0, 240.0, FontWeight::Medium, 24.0, TextAlign::Center, fg);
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
    // 1. Warm-up grace (<= 1.5 s): pure obsidian + guides/badge, NO "Camera Signal Unavailable" banner!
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

    // 5. Fail-safe unavailable (> 1.5 s timeout or capture absent): pure black + error banner, zero guides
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
