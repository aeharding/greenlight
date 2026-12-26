//! Exhaustive unit test suite for the Kodo Obsidian v1.3 pure-Rust physics, 3D pose math,
//! 48-point morphing glyph, Commander/HardKey/HAL state machine, and iOS touch parity engine.

use super::*;

fn step_frames(eng: &mut KodoEngine, frames: usize, dt: f32, start_t: f64) -> f64 {
    let mut t = start_t;
    for _ in 0..frames {
        t += dt as f64;
        eng.step(dt, t);
    }
    t
}

fn wake_engine() -> KodoEngine {
    let mut eng = KodoEngine::new();
    // Settle ~1.2s ignition wake breath so engine is fully awake (wake ~ 1.0)
    step_frames(&mut eng, 75, 1.0 / 60.0, 0.0);
    eng
}

// ============================================================================
// 1. DATA & HELPERS
// ============================================================================

#[test]
fn data_tables_and_helpers_match_spec() {
    let eng = KodoEngine::new();

    // 5 honest Home destinations (CarPlay, FM Radio, Maps, Vehicle, Settings)
    assert_eq!(eng.home_items().len(), 5);
    assert_eq!(eng.home_items()[HOME_STOP_CARPLAY].id, "carplay");
    assert_eq!(eng.home_items()[HOME_STOP_FM].id, "fm");
    assert_eq!(eng.home_items()[HOME_STOP_MAPS].id, "maps");
    assert_eq!(eng.home_items()[HOME_STOP_VEHICLE].id, "vehicle");
    assert_eq!(eng.home_items()[HOME_STOP_SETTINGS].id, "settings");

    // 3 tones
    assert_eq!(TONES.len(), 3);
    assert!(tone_palette(TonePreset::Adaptive).is_none());
    assert_eq!(
        tone_palette(TonePreset::Obsidian).unwrap().col_a,
        [0.44, 0.50, 0.58]
    );
    assert_eq!(
        tone_palette(TonePreset::Takumi).unwrap().col_a,
        [0.56, 0.18, 0.24]
    );

    // 6 FM presets & exact X coords matching GLSL shader lines 1254-1255
    assert_eq!(eng.fm_presets().len(), 6);
    let expected_nx = [70.7, 119.2, 174.7, 230.1, 313.3, 562.9];
    for (p, exp_x) in eng.fm_presets().iter().zip(expected_nx.iter()) {
        assert!(
            (freq_to_x(p.freq) - exp_x).abs() < 0.08,
            "freq {} -> {} (expected ~{})",
            p.freq,
            freq_to_x(p.freq),
            exp_x
        );
    }
    assert!((preset_center_x(0) - 68.0).abs() < 1e-4);
    assert!((preset_center_x(2) - 333.6).abs() < 1e-4);

    // 4 USB sample tracks in desktop sim (new_live() boots with 0)
    assert_eq!(eng.usb_tracks().len(), 4);
    assert_eq!(eng.usb_tracks()[0].title, "Awake");
    assert_eq!(eng.usb_tracks()[3].title, "Instant Crush");

    // Honest v1.0 4 Settings categories with exact row counts (#29)
    assert_eq!(eng.settings_cats().len(), 4);
    assert_eq!(eng.settings_cats()[CAT_AUDIO].name, "Audio");
    assert_eq!(eng.settings_cats()[CAT_AUDIO].rows.len(), 2);
    assert_eq!(eng.settings_cats()[CAT_DISPLAY].name, "Display");
    assert_eq!(eng.settings_cats()[CAT_DISPLAY].rows.len(), 7);
    assert_eq!(eng.settings_cats()[CAT_CARPLAY].name, "Phones");
    assert_eq!(eng.settings_cats()[CAT_CARPLAY].rows.len(), 5); // Pair New Phone + 1 default paired + Commander Home + Status + Clear Pairings
    assert_eq!(eng.settings_cats()[CAT_SYSTEM].name, "System");
    assert_eq!(eng.settings_cats()[CAT_SYSTEM].rows.len(), 4);

    // Dynamic N-category Horizon Ridge spacing (#29: N=4 -> 130,310,490,670; N=5 -> 88,244,400,556,712)
    assert!((settings_cat_x(0, 4) - 130.0).abs() < 1e-4);
    assert!((settings_cat_x(1, 4) - 310.0).abs() < 1e-4);
    assert!((settings_cat_x(2, 4) - 490.0).abs() < 1e-4);
    assert!((settings_cat_x(3, 4) - 670.0).abs() < 1e-4);
    assert!((settings_cat_x(0, 5) - 88.0).abs() < 1e-4);
    assert!((settings_cat_x(2, 5) - 400.0).abs() < 1e-4);
    assert_eq!(format_ssp_passkey(482_910), "482  910");
    assert_eq!(format_ssp_passkey(7_042), "007  042");

    // Zero-alloc formatters
    assert_eq!(format_slider_val(2, " dB", true), "+2 dB");
    assert_eq!(format_slider_val(0, " dB", true), "0 dB");
    assert_eq!(format_slider_val(-4, " dB", true), "-4 dB");
    assert_eq!(format_slider_val(80, "%", false), "80%");
    assert_eq!(format_mm_ss(134.0), "2:14");
    assert_eq!(format_mm_ss(65.0), "1:05");

    // Volume stream RGB colors
    assert_eq!(get_vol_stream_colors(AudioStream::Music), [0.96, 0.98, 1.0]);
    assert_eq!(get_vol_stream_colors(AudioStream::Nav), [0.36, 0.72, 0.98]);
    assert_eq!(
        get_vol_stream_colors(AudioStream::Phone),
        [0.34, 0.86, 0.58]
    );
}

// ============================================================================
// 2. CRITICALLY-DAMPED SPRINGS, WAKE/SLEEP BREATH, AUDIO RMS & CP SHIMMER
// ============================================================================

#[test]
fn springs_critically_damped_and_fast_settle() {
    // Verify exact step_spring formula on a single step
    let mut s = Spring::new(0.0, 155.0, 24.2);
    s.target = 1.0;
    let dt = 1.0_f32 / 60.0;
    let expected_vel = (155.0_f32 * dt) * (-24.2_f32 * dt).exp();
    let expected_v = expected_vel * dt;
    step_spring(&mut s, dt);
    assert!((s.vel - expected_vel).abs() < 1e-6);
    assert!((s.v - expected_v).abs() < 1e-6);

    // Verify monotonic critically-damped settle (zero bounce)
    let mut max_v = s.v;
    for _ in 0..30 {
        step_spring(&mut s, dt);
        max_v = max_v.max(s.v);
    }
    assert!(
        s.v > 0.95,
        "screen spring should reach >95% by 500ms: v={}",
        s.v
    );
    for _ in 0..15 {
        step_spring(&mut s, dt);
        max_v = max_v.max(s.v);
    }
    assert!(
        s.v > 0.99,
        "screen spring should reach >99% by 750ms: v={}",
        s.v
    );
    assert!(
        max_v < 1.01,
        "critically-damped spring should not bounce: max_v={}",
        max_v
    );

    // smoothstep boundaries
    assert_eq!(smoothstep(0.0, 1.0, -0.5), 0.0);
    assert_eq!(smoothstep(0.0, 1.0, 0.5), 0.5);
    assert_eq!(smoothstep(0.0, 1.0, 1.5), 1.0);
}

#[test]
fn wake_sleep_breath_and_deep_sleep_action() {
    let mut eng = KodoEngine::new();
    // Boots at wake = 0.0 targeting 1.0
    assert!(eng.frame().wake < 0.01);
    assert_eq!(eng.frame().wake_text, 0.0);

    // After ~1.0s at 60Hz, ignition wake completes smoothly
    let t = step_frames(&mut eng, 65, 1.0 / 60.0, 0.0);
    assert!(eng.frame().wake > 0.95);
    assert!(eng.frame().wake_text > 0.95);

    // ACC OFF -> exhales smoothly back to 0 and emits RequestDeepSleep once settled
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t);
    assert!(!eng.frame().awake);
    let t = step_frames(&mut eng, 120, 1.0 / 60.0, t);
    assert!(eng.frame().wake < 0.015);
    assert_eq!(eng.frame().wake_text, 0.0);
    let actions: Vec<_> = eng.drain_actions().collect();
    assert_eq!(
        actions
            .iter()
            .filter(|a| matches!(a, KodoAction::RequestDeepSleep))
            .count(),
        1
    );

    // Additional sleep frames do NOT re-emit RequestDeepSleep
    step_frames(&mut eng, 30, 1.0 / 60.0, t);
    assert!(eng.drain_actions().next().is_none());
}

#[test]
fn audio_rms_external_and_synthetic_fallback() {
    let mut eng = wake_engine();

    // Synthetic fallback when ExternalAudioRms is None
    eng.step(1.0 / 60.0, 2.5);
    assert!(eng.frame().audio_rms > 0.0 && eng.frame().audio_rms <= 1.0);

    // Real TLV320AIC310x external RMS feed overrides synthetic envelope
    eng.handle_input(KodoInput::ExternalAudioRms(Some(0.42)), 2.52);
    eng.step(1.0 / 60.0, 2.54);
    assert!((eng.frame().audio_rms - 0.42).abs() < 1e-6);

    // Music muted silences audio_rms even with external feed
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 24,
            music_muted: true,
            show_overlay: true,
            is_user_mute: true,
        },
        2.55,
    );
    eng.step(1.0 / 60.0, 2.57);
    assert_eq!(eng.frame().audio_rms, 0.0);

    // Unmute restores external RMS
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 24,
            music_muted: false,
            show_overlay: true,
            is_user_mute: true,
        },
        2.58,
    );
    eng.step(1.0 / 60.0, 2.60);
    assert!((eng.frame().audio_rms - 0.42).abs() < 1e-6);
}

// ============================================================================
// 3. EXACT 3D PROJECTIVE HINGE POSES & MAT4 VS GLSL projPlane3D (< 1e-3 px!)
// ============================================================================

#[test]
fn pose3d_mat4_agrees_with_proj_plane_3d_under_1e_3_px() {
    let sample_points: &[[f32; 2]] = &[
        // 4 screen corners
        [0.0, 0.0],
        [800.0, 0.0],
        [0.0, 480.0],
        [800.0, 480.0],
        // Pivot center
        [400.0, 240.0],
        // Home / FM hinge line y = 266
        [0.0, 266.0],
        [200.0, 266.0],
        [400.0, 266.0],
        [600.0, 266.0],
        [800.0, 266.0],
        // Settings Horizon Ridge hinge line y = 126
        [0.0, 126.0],
        [200.0, 126.0],
        [400.0, 126.0],
        [600.0, 126.0],
        [800.0, 126.0],
    ];

    // Collect diverse real transition poses + general 3-axis rotations
    let mut poses = vec![
        Pose3D::default(),
        hinge_pose_x(266.0, 0.0, -10.0, 110.0, -0.26, 0.06, 0.0),
        hinge_pose_x(266.0, 0.0, 10.0, -130.0, 0.14, -0.05, 0.0),
        hinge_pose_x(126.0, 0.0, -24.0, -298.0, 0.47, 0.0, 0.0),
        hinge_pose_x(126.0, 0.0, -8.0, -336.0, 0.49, -0.045, 0.0),
        Pose3D {
            pos: [0.0, 0.0, 140.0],
            rot: [0.0, 0.0, 0.0],
        },
        Pose3D {
            pos: [25.0, -18.0, -180.0],
            rot: [0.31, -0.22, 0.17],
        },
    ];

    // Also include live computed engine poses mid-transition
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::CommanderRotate(1), 2.0);
    eng.handle_input(KodoInput::CommanderRotate(1), 2.02);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.04); // enter Settings
    step_frames(&mut eng, 5, 1.0 / 60.0, 2.04);
    let f = eng.frame().clone();
    poses.extend_from_slice(&[
        f.pose_cp,
        f.pose_home,
        f.pose_set_rail,
        f.pose_set_pane,
        f.pose_fm,
    ]);

    for pose in &poses {
        let m = pose.to_mvp_800x480();
        for &[u, v] in sample_points {
            // Explicit column-major OpenGL vertex transform: gl_Position = uMVP * vec4(u, v, 0.0, 1.0)
            let x_c = m[0] * u + m[4] * v + m[12];
            let y_c = m[1] * u + m[5] * v + m[13];
            let z_c = m[2] * u + m[6] * v + m[14];
            let w_c = m[3] * u + m[7] * v + m[15];

            assert!(w_c > 0.05, "w_c must be in front of camera: w_c={w_c}");
            assert!(
                z_c >= -w_c && z_c <= w_c,
                "vertex ({u},{v}) clipped by depth frustum: z_c={z_c}, w_c={w_c}"
            );

            let ndc_x = x_c / w_c;
            let ndc_y = y_c / w_c;
            let screen_p = [(ndc_x + 1.0) * 400.0, (1.0 - ndc_y) * 240.0];

            // Round-trip back through exact GLSL projPlane3D
            let recovered = proj_plane_3d(screen_p, pose.pos, pose.rot)
                .expect("proj_plane_3d must intersect valid projected point");

            let err_x = (recovered[0] - u).abs();
            let err_y = (recovered[1] - v).abs();
            assert!(
                err_x < 1e-3 && err_y < 1e-3,
                "mat4 vs projPlane3D mismatch > 1e-3 px for pose {:?} at ({u},{v}): err=({err_x}, {err_y})",
                pose
            );
        }
    }
}

#[test]
fn hinge_lines_y266_and_y126_remain_pinned_under_pitch() {
    for &(hinge_y, rx) in &[
        (266.0_f32, -0.26_f32),
        (266.0, 0.31),
        (126.0, 0.47),
        (126.0, -0.18),
    ] {
        let pose = hinge_pose_x(hinge_y, 0.0, 0.0, 0.0, rx, 0.0, 0.0);
        for &x in &[0.0_f32, 200.0, 400.0, 600.0, 800.0] {
            let p = pose
                .project_point_800x480(x, hinge_y)
                .expect("hinge point visible");
            assert!(
                (p[0] - x).abs() < 1e-3 && (p[1] - hinge_y).abs() < 1e-3,
                "hinge y={hinge_y} rx={rx} drifted at x={x}: got {:?}",
                p
            );
        }
    }
}

// ============================================================================
// 4. 48-POINT TWIN-CONTOUR MORPHING FOCAL GLYPH
// ============================================================================

#[test]
fn morphing_glyph_48_points_endpoints_and_smoothstep_midpoint() {
    let shapes = sample_all_glyphs();
    assert_eq!(shapes[0].a.len(), MORPH_N + 1);
    assert_eq!(shapes[0].b.len(), MORPH_N + 1);

    // The CarPlay ring leaves a 72° gap, centered on the positive X axis.
    let end_angle = std::f32::consts::PI / 5.0;
    let [x, y] = shapes[0].a[0];
    assert!((x - 14.6 * end_angle.cos()).abs() < 1e-4);
    assert!((y - 14.6 * end_angle.sin()).abs() < 1e-4);
    assert!((shapes[0].a[MORPH_N][0] - x).abs() < 1e-4);
    assert!((shapes[0].a[MORPH_N][1] + y).abs() < 1e-4);

    // The USB wave spans x = -19..+19 and zeroes at both ends.
    assert!((shapes[1].a[0][0] - (-19.0)).abs() < 1e-4);
    assert!(shapes[1].a[0][1].abs() < 1e-4);
    assert!((shapes[1].a[MORPH_N][0] - 19.0).abs() < 1e-4);
    assert!(shapes[1].a[MORPH_N][1].abs() < 1e-4);

    // Midpoint scroll_pos = 0.5 has smoothstep(0.5) = 0.5 (exact average of stop 0 and stop 1)
    let mut out_a = [[0.0f32; 2]; MORPH_N + 1];
    let mut out_b = [[0.0f32; 2]; MORPH_N + 1];
    morph_glyph_into(&shapes, 0.5, &mut out_a, &mut out_b);
    for k in 0..=MORPH_N {
        assert!((out_a[k][0] - 0.5 * (shapes[0].a[k][0] + shapes[1].a[k][0])).abs() < 1e-5);
        assert!((out_b[k][1] - 0.5 * (shapes[0].b[k][1] + shapes[1].b[k][1])).abs() < 1e-5);
    }

    // Smoothstep at 0.25 -> f = 0.25^2 * (3 - 0.5) = 0.15625
    morph_glyph_into(&shapes, 1.25, &mut out_a, &mut out_b);
    let f_q = 0.25_f32 * 0.25 * (3.0 - 0.5);
    assert!(
        (out_a[12][0] - (shapes[1].a[12][0] + (shapes[2].a[12][0] - shapes[1].a[12][0]) * f_q))
            .abs()
            < 1e-5
    );
}

// ============================================================================
// 5. COMMANDER, HARD KEYS, NON-HIJACKING AUTO-LAUNCH, 0ms REVERSE, CLOCK/TEMP
// ============================================================================

#[test]
fn settings_1_row_lookahead_scroll_window() {
    let mut eng = wake_engine();
    // Navigate to Settings -> Display (CAT_DISPLAY = 1, 7 rows, 4 visible, max_top = 3)
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 2.0);
    eng.handle_input(KodoInput::CommanderRotate(1), 2.01); // Audio -> Display
    assert_eq!(eng.frame().set_cat_idx, CAT_DISPLAY);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.02); // Rail -> Pane (row 0)
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
    assert_eq!(eng.frame().set_row_idx, 0);
    assert_eq!(eng.springs.set_scroll_y.target, 0.0);

    // Row 1 & 2 keep top = 0 (at least 1 row visible ahead)
    eng.handle_input(KodoInput::CommanderRotate(1), 2.04);
    assert_eq!(eng.frame().set_row_idx, 1);
    assert_eq!(eng.springs.set_scroll_y.target, 0.0);

    eng.handle_input(KodoInput::CommanderRotate(1), 2.06);
    assert_eq!(eng.frame().set_row_idx, 2);
    assert_eq!(eng.springs.set_scroll_y.target, 0.0);

    // Row 3 triggers 1-row lookahead: top advances to 1 (y = 68) so row 4 peeks ahead!
    eng.handle_input(KodoInput::CommanderRotate(1), 2.08);
    assert_eq!(eng.frame().set_row_idx, 3);
    assert_eq!(eng.springs.set_scroll_y.target, SET_ROW_PITCH);

    // Row 4 -> top = 2; Row 5 -> top = 3; Row 6 -> clamped at top = 3
    eng.handle_input(KodoInput::CommanderRotate(1), 2.10);
    assert_eq!(eng.springs.set_scroll_y.target, 2.0 * SET_ROW_PITCH);
    eng.handle_input(KodoInput::CommanderRotate(1), 2.12);
    assert_eq!(eng.springs.set_scroll_y.target, 3.0 * SET_ROW_PITCH);
    eng.handle_input(KodoInput::CommanderRotate(1), 2.14);
    assert_eq!(eng.frame().set_row_idx, 6);
    assert_eq!(eng.springs.set_scroll_y.target, 3.0 * SET_ROW_PITCH);

    // Elastic end-stop nudge past last row
    let prev_vel = eng.springs.set_scroll_y.vel;
    eng.handle_input(KodoInput::CommanderRotate(1), 2.16);
    assert_eq!(eng.frame().set_row_idx, 6);
    assert!(eng.springs.set_scroll_y.vel > prev_vel + 100.0);

    // Scrolling back up: rows 5, 4 stay at top = 3; row 3 pulls top back to 2 (1-row lookahead behind!)
    eng.handle_input(KodoInput::CommanderRotate(-1), 2.18); // row 5
    eng.handle_input(KodoInput::CommanderRotate(-1), 2.20); // row 4
    assert_eq!(eng.springs.set_scroll_y.target, 3.0 * SET_ROW_PITCH);
    eng.handle_input(KodoInput::CommanderRotate(-1), 2.22); // row 3 -> top = 2
    assert_eq!(eng.springs.set_scroll_y.target, 2.0 * SET_ROW_PITCH);
}

#[test]
fn hard_keys_nav_home_back_music_and_clock_temp_omission() {
    let mut eng = wake_engine();

    // ClockSync with None omits outside_temp_f cleanly (never flashes 0 deg!)
    eng.handle_input(
        KodoInput::ClockSync {
            hour_24: 17,
            minute: 8,
            date_label: StackStr::from_str_trunc("MON · JUN 1"),
            clock_valid: true,
            outside_temp_f: None,
        },
        2.0,
    );
    assert_eq!(eng.frame().clock_hour_24, 17);
    assert_eq!(eng.frame().clock_min, 8);
    assert!(eng.frame().clock_valid);
    assert_eq!(eng.frame().date_label, "MON · JUN 1");
    assert_eq!(eng.frame().outside_temp_f, None);

    // Back from Home steps to CarPlay (Z=1 -> Z=0)
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 2.05);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: false
        }));

    // Home from CarPlay returns to Greenlight Home Stop 0; pressing short Home on Home Stop 0
    // while CarPlay is live returns straight to CarPlay (Settings Stop 3 or offline glides to Stop 0).
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.10);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::ReturnFromCarPlay)
    );

    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.15);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(
        eng.drain_actions().any(|a| a
            == KodoAction::FocusCarPlay {
                deep_link_maps: false
            }),
        "short Home on Home Stop 0 with live CarPlay must enter CarPlay cleanly"
    );

    // Return to Home and jump to Settings stop (Stop 4): short Home glides to Stop 0 (no CarPlay!).
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.16);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::CommanderRotate(4), 2.17);
    assert_eq!(eng.frame().home_idx, HOME_STOP_SETTINGS);
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.18);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);
    assert!(
        eng.drain_actions().next().is_none(),
        "short Home on Settings Stop 4 must calmly glide to Stop 0 without entering CarPlay"
    );

    // Music jumps to active audio (FM/USB)
    eng.handle_input(KodoInput::KeyPress(HardKey::Music), 2.20);
    assert_eq!(eng.frame().screen, Screen::Fm);
    let _ = eng.drain_actions().count();

    // Nav jumps to CarPlay with deep_link_maps: true
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), 2.25);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: true
        }));
}

#[test]
fn non_hijacking_carplay_auto_launch_v1_3() {
    // Case 1: Fresh boot on Home stop 0, user hasn't navigated away -> auto-enters CarPlay!
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::CarPlayConnected(false), 1.5);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, 0);

    eng.handle_input(KodoInput::CarPlayConnected(true), 2.0);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: false
        }));

    // Case 2: User navigated to FM Radio before CarPlay connects -> NO hijack, triggers cp_wave = -0.18 shimmer!
    let mut eng2 = wake_engine();
    eng2.handle_input(KodoInput::CarPlayConnected(false), 1.5);
    eng2.handle_input(KodoInput::CommanderRotate(1), 1.6); // Stop 1 (FM)
    eng2.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.7); // Enter FM
    assert_eq!(eng2.frame().screen, Screen::Fm);
    let _ = eng2.drain_actions().count();

    eng2.handle_input(KodoInput::CarPlayConnected(true), 2.0);
    assert_eq!(eng2.frame().screen, Screen::Fm); // Did NOT hijack!
    assert!((eng2.frame().cp_wave - (-0.18)).abs() < 1e-5);
    assert!(eng2.drain_actions().next().is_none());

    // Shimmer advances across horizon on subsequent step() ticks
    step_frames(&mut eng2, 30, 1.0 / 60.0, 2.0);
    assert!(eng2.frame().cp_wave > 0.35);

    // Case 3: User rotated away from stop 0 and returned to stop 0 -> STILL no hijack!
    let mut eng3 = wake_engine();
    eng3.handle_input(KodoInput::CarPlayConnected(false), 1.5);
    eng3.handle_input(KodoInput::CommanderRotate(1), 1.6);
    eng3.handle_input(KodoInput::CommanderRotate(-1), 1.7);
    assert_eq!(eng3.frame().screen, Screen::Home);
    assert_eq!(eng3.frame().home_idx, 0);

    eng3.handle_input(KodoInput::CarPlayConnected(true), 2.0);
    assert_eq!(eng3.frame().screen, Screen::Home); // Did NOT hijack!
    assert!((eng3.frame().cp_wave - (-0.18)).abs() < 1e-5);
}

#[test]
fn reverse_fmvss_111_0ms_preemption_and_touch_lockout() {
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), 2.0);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert_eq!(eng.frame().rev_w, 0.0);

    // Hardware reverse engages -> rev_w == 1.0 IMMEDIATELY (0ms, zero spring delay, before step()!)
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 2.1);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().prev_screen, Screen::Fm);
    assert_eq!(eng.frame().rev_w, 1.0);

    // Touch tap MUST NOT dismiss hardware reverse!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 240.0,
        },
        2.2,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 240.0,
        },
        2.25,
    );
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);

    // Back / Home / Nav / Music keys also cannot dismiss active hardware reverse
    for k in [HardKey::Back, HardKey::Home, HardKey::Nav, HardKey::Music] {
        eng.handle_input(KodoInput::KeyPress(k), 2.3);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        assert_eq!(eng.frame().rev_w, 1.0);
    }

    // Hardware reverse disengages -> immediate screen return to prev_screen (FM) + single seamless 240 ms dissolve!
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 2.5);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::DissolvingToNative
    );
    let _ = step_frames(&mut eng, 20, 1.0 / 60.0, 2.5);
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert_eq!(eng.frame().rev_w, 0.0);
}

// ============================================================================
// 6. NORMALIZED VOLUME UI RENDERING (`EvtVolumeUi` -> `KodoInput::VolumeUiSync`)
// ============================================================================

#[test]
fn volume_ui_sync_renders_normalized_stream_latch_and_music_muted_badge() {
    let mut eng = wake_engine();

    // 1. Silent sync (`show_overlay: false`) updates cache without waking HUD
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 16,
            music_muted: false,
            show_overlay: false,
            is_user_mute: false,
        },
        2.0,
    );
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Hidden);

    // 2. User-initiated Nav EvtVolumeUi wakes HUD on Nav
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Nav,
            latched_stream: AudioStream::Nav,
            level: 26,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        2.05,
    );
    let t = step_frames(&mut eng, 25, 1.0 / 60.0, 2.05);
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Shown);
    assert_eq!(eng.frame().vol_stream, AudioStream::Nav);
    assert_eq!(eng.frame().vol_level, 26);
    assert!(!eng.frame().music_muted);

    // 3. Music-only UserMute while latched on Nav keeps slider locked on Nav & shows muted badge
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Nav,
            level: 16,
            music_muted: true,
            show_overlay: true,
            is_user_mute: true,
        },
        t,
    );
    assert_eq!(eng.frame().vol_stream, AudioStream::Nav);
    assert!(!eng.frame().vol_muted);
    assert!(eng.frame().music_muted);
    assert_eq!(eng.frame().vol_level, 26);
}

// ============================================================================
// 7. iOS DIRECT-MANIPULATION TOUCH PARITY (RUBBER-BAND, FLICK, CATCH, TAPS)
// ============================================================================

#[test]
fn ios_rubber_band_curve_and_home_live_swipe_inertial_flick() {
    // Verify Apple UIScrollView formula (0.55 * |over| * dim) / (dim + 0.55 * |over|)
    let rb = rubber_band(-1.0, 0.72);
    let expected = -((0.55 * 1.0 * 0.72) / (0.72 + 0.55 * 1.0));
    assert!((rb - expected).abs() < 1e-6);
    assert!(rb.abs() < 0.72);

    // 1:1 live drag + rubber-band overscroll past Stop 0 (dragging right from x=400 -> x=660)
    let mut eng = wake_engine();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 220.0,
        },
        2.0,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 660.0,
            y: 220.0,
        },
        2.05,
    );
    // raw = 0 - 260/260 = -1.0 -> rubber-banded to `expected`!
    assert!((eng.frame().home_scroll - expected).abs() < 1e-4);

    // Release bounces smoothly back to Stop 0
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 660.0,
            y: 220.0,
        },
        2.06,
    );
    let t = step_frames(&mut eng, 45, 1.0 / 60.0, 2.06);
    assert_eq!(eng.frame().home_idx, 0);
    assert!(eng.frame().home_scroll.abs() < 0.02);

    // Fast leftward inertial flick from Stop 0 -> projects past Stop 1 straight to Stop 2!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 600.0,
            y: 220.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 520.0,
            y: 220.0,
        },
        t + 0.016,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 400.0,
            y: 220.0,
        },
        t + 0.032,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 220.0,
        },
        t + 0.035,
    );
    assert_eq!(eng.frame().home_idx, HOME_STOP_VEHICLE);
    assert!(eng.springs.home_scroll.vel > 3.0);

    // Mid-glide touch catch zeros velocity immediately!
    let t2 = step_frames(&mut eng, 2, 1.0 / 60.0, t + 0.035);
    assert!(eng.springs.home_scroll.vel.abs() > 0.5);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 220.0,
        },
        t2,
    );
    assert_eq!(eng.springs.home_scroll.vel, 0.0);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Cancel,
            x: 400.0,
            y: 220.0,
        },
        t2 + 0.01,
    );
}

#[test]
fn touch_parity_1tap_cycle_back_chevron_carplay_jump_beads_sliders_and_fm() {
    let mut eng = wake_engine();

    // 5-bead mercury tap to Stop 4 (Settings): bead 4 is at x = 328 + 4*36 = 472, y = 430
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 472.0,
            y: 430.0,
        },
        2.0,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 472.0,
            y: 430.0,
        },
        2.05,
    );
    assert_eq!(eng.frame().home_idx, HOME_STOP_SETTINGS);

    // Tap center of Home to enter Settings
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 220.0,
        },
        2.1,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 220.0,
        },
        2.15,
    );
    assert_eq!(eng.frame().screen, Screen::Settings);

    // Tap Display category on Horizon Ridge (N=4: Display = cat 1 -> x = 310, y = 95)
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 310.0,
            y: 95.0,
        },
        2.2,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 310.0,
            y: 95.0,
        },
        2.25,
    );
    assert_eq!(eng.frame().set_cat_idx, CAT_DISPLAY);

    // 1-tap Cycle row (Display -> Illumination at row 0, y = 184): cycles Auto(0) -> Night(1) -> Day(2)
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 500.0,
            y: 184.0,
        },
        2.3,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 500.0,
            y: 184.0,
        },
        2.35,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 500.0,
            y: 184.0,
        },
        2.4,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 500.0,
            y: 184.0,
        },
        2.45,
    );
    assert!(eng.frame().effective_day_mode);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::SetDayMode(true))
    );

    // Direct horizontal drag on Night Trim slider (row 1, y = 252) without tapping first!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 461.0,
            y: 252.0,
        },
        2.5,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 626.0,
            y: 252.0,
        },
        2.55,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 626.0,
            y: 252.0,
        },
        2.58,
    );
    assert_eq!(eng.frame().set_zone, SettingsZone::Adjust);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::SetNightTrim(2))
    );

    // Wave 32 Back Invariant: first top-left '<' back chevron tap (36, 34) exits Adjust -> Pane
    // identically to HardKey::Back; second tap exits Settings -> Home!
    for ts in [2.60, 2.66] {
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: 36.0,
                y: 34.0,
            },
            ts,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: 36.0,
                y: 34.0,
            },
            ts + 0.02,
        );
        if ts < 2.65 {
            assert_eq!(eng.frame().screen, Screen::Settings);
            assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
        }
    }
    assert_eq!(eng.frame().screen, Screen::Home);

    // Enter FM, drag along silk wave to fine-tune, then tap top-right CarPlay dot (675, 34)
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), 2.7);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 200.0,
            y: 266.0,
        },
        2.75,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 420.0,
            y: 266.0,
        },
        2.80,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 420.0,
            y: 266.0,
        },
        2.85,
    );
    assert_eq!(eng.frame().fm_mode, FmMode::FineTune);
    assert!(eng.frame().tuned_freq > 96.0);

    // Tap top-right CarPlay indicator -> jumps straight to CarPlay
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 675.0,
            y: 34.0,
        },
        2.9,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 675.0,
            y: 34.0,
        },
        2.95,
    );
    assert_eq!(eng.frame().screen, Screen::CarPlay);
}

#[test]
fn zero_reallocation_in_step_and_handle_input_hot_loop() {
    let mut eng = KodoEngine::new();
    let act_cap = eng.actions.capacity();
    let act_ptr = eng.actions.as_ptr();
    let set_ptr = eng.settings.as_ptr();
    let usb_ptr = eng.usb_tracks.as_ptr();

    // Hammer handle_input + step across every mode for 600 frames (10 simulated seconds)
    let mut t = 0.0;
    for i in 0..600 {
        t += 1.0 / 60.0;
        match i % 10 {
            0 => eng.handle_input(KodoInput::CommanderRotate(1), t),
            1 => eng.handle_input(
                KodoInput::VolumeUiSync {
                    display_stream: AudioStream::Music,
                    latched_stream: AudioStream::Music,
                    level: ((i / 10) % 40) as u8,
                    music_muted: false,
                    show_overlay: true,
                    is_user_mute: false,
                },
                t,
            ),
            2 => eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t),
            3 => eng.handle_input(KodoInput::KeyPress(HardKey::Back), t),
            4 => eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Down,
                    x: 400.0,
                    y: 240.0,
                },
                t,
            ),
            5 => eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Move,
                    x: 340.0,
                    y: 240.0,
                },
                t,
            ),
            6 => eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Up,
                    x: 340.0,
                    y: 240.0,
                },
                t,
            ),
            7 => eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t),
            8 => eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t),
            _ => eng.handle_input(
                KodoInput::VolumeUiSync {
                    display_stream: AudioStream::Music,
                    latched_stream: AudioStream::Music,
                    level: 20,
                    music_muted: (i / 10) % 2 == 0,
                    show_overlay: true,
                    is_user_mute: true,
                },
                t,
            ),
        }
        eng.step(1.0 / 60.0, t);
        if i % 40 == 0 {
            let _ = eng.drain_actions().count();
        }
    }

    assert_eq!(eng.actions.capacity(), act_cap);
    assert_eq!(eng.actions.as_ptr(), act_ptr);
    assert_eq!(eng.settings.as_ptr(), set_ptr);
    assert_eq!(eng.usb_tracks.as_ptr(), usb_ptr);
}

#[test]
fn settings_vertical_touch_drag_rubber_band_and_inertial_flick() {
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 2.0);
    // Select Display category (cat 1, 7 rows -> max_top = 3, max_px = 204)
    eng.handle_input(KodoInput::CommanderRotate(1), 2.02);
    assert_eq!(eng.frame().set_cat_idx, CAT_DISPLAY);

    // Drag downward past top -> rubber-band overscroll (< 0, bounded by -220)
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 200.0,
            y: 220.0,
        },
        2.10,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 200.0,
            y: 340.0,
        },
        2.14,
    );
    let expected_rb = rubber_band(-120.0, 220.0);
    assert!((eng.frame().set_scroll_y - expected_rb).abs() < 1e-3);
    // Wave 14 Item #10: touch-scrolling while on Horizon Ridge leaves `set_zone == Rail` untouched!
    assert_eq!(eng.frame().set_zone, SettingsZone::Rail);

    // Cancel touch bounces smoothly back to y = 0 without firing a tap
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Cancel,
            x: 200.0,
            y: 340.0,
        },
        2.15,
    );
    let t = step_frames(&mut eng, 50, 1.0 / 60.0, 2.15);
    assert!(eng.frame().set_scroll_y.abs() < 1.0);

    // Fast upward inertial flick launches true iOS exponential coast (`exp(-6.5 * dt)`, capped
    // at 1,200 px/s) across multiple rows while leaving `set_row_idx` untouched!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 200.0,
            y: 380.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 200.0,
            y: 320.0,
        },
        t + 0.016,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 200.0,
            y: 230.0,
        },
        t + 0.032,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 200.0,
            y: 230.0,
        },
        t + 0.035,
    );
    assert!(eng.set_scroll_inertia_vy > 300.0);
    assert!(eng.set_scroll_inertia_vy <= 1_200.0);
    assert_eq!(eng.frame().set_row_idx, 0);
    let _ = step_frames(&mut eng, 60, 1.0 / 60.0, t + 0.035);
    assert!(eng.frame().set_scroll_y >= 2.0 * SET_ROW_PITCH);
    assert_eq!(eng.frame().set_row_idx, 0);
}

#[test]
fn volume_touch_drag_usb_scrub_wrap_and_tone_presets() {
    let mut eng = wake_engine();

    // Open Volume overlay via VolumeUiSync so vol_alpha rises above 0.35
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Nav,
            latched_stream: AudioStream::Nav,
            level: 29,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        2.0,
    );
    let t = step_frames(&mut eng, 25, 1.0 / 60.0, 2.0);
    assert!(eng.frame().vol_alpha > 0.35);

    // Touch drag along Macro Right Crescent (x >= 680, y=436 bottom -> y=44 top) adjusts
    // latched Nav stream with inverse perceptual taper across 0..=40 (Layer 1 owns floor policy)
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 760.0,
            y: 436.0,
        },
        t,
    );
    assert_eq!(eng.frame().vol_stream, AudioStream::Nav);
    assert_eq!(eng.frame().vol_level, 0);
    // Mid-drag at 36% visual height (~y=295) must invert v^0.68 back to ~22% linear (~9/40)!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 760.0,
            y: 436.0 - 0.36 * (436.0 - 44.0),
        },
        t + 0.01,
    );
    assert!(
        (8..=10).contains(&eng.frame().vol_level),
        "36% visual crescent drag must invert perceptual taper back to ~22% linear (9/40), got {}",
        eng.frame().vol_level
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 760.0,
            y: 44.0,
        },
        t + 0.02,
    );
    assert_eq!(eng.frame().vol_level, 40);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 760.0,
            y: 44.0,
        },
        t + 0.03,
    );

    // Let Concept #7 right-crescent Volume HUD retract cleanly before testing far-right x=764 USB scrub
    let t = step_frames(&mut eng, 160, 1.0 / 60.0, t + 0.03);
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Hidden);

    // Switch to FM -> tap USB header tab (x=140, y=34) -> scrub wave near end -> auto-advances track
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), t + 0.05);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 140.0,
            y: 34.0,
        },
        t + 0.06,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 140.0,
            y: 34.0,
        },
        t + 0.08,
    );
    assert_eq!(eng.frame().audio_source, AudioSource::Usb);

    // Scrub near track end (x = 764 -> pos = dur_s - 1.0) then step > 1.0s to wrap to track 1
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 764.0,
            y: 266.0,
        },
        t + 0.10,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 764.0,
            y: 266.0,
        },
        t + 0.12,
    );
    let _ = eng.drain_actions().count();
    step_frames(&mut eng, 70, 1.0 / 60.0, t + 0.12);
    assert_eq!(eng.frame().usb_idx, 1);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::UsbSelectTrack(1))
    );

    // TonePreset::Takumi converges col_a toward Takumi crimson
    eng.handle_input(KodoInput::SetTone(TonePreset::Takumi), t + 2.0);
    step_frames(&mut eng, 120, 1.0 / 60.0, t + 2.0);
    assert!((eng.frame().col_a[0] - TONE_TAKUMI.col_a[0]).abs() < 0.02);
    assert!((eng.frame().col_a[1] - TONE_TAKUMI.col_a[1]).abs() < 0.02);
    assert!((eng.frame().col_a[2] - TONE_TAKUMI.col_a[2]).abs() < 0.02);
}

#[test]
fn carplay_disconnect_during_reverse_restores_home_safely() {
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 2.0);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 2.05);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().prev_screen, Screen::CarPlay);

    // CarPlay disconnects while reversing
    eng.handle_input(KodoInput::CarPlayConnected(false), 2.10);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().prev_screen, Screen::Home);

    // Exiting reverse lands safely on Home Stop 0 instead of dead CarPlay
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 2.20);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, 0);
}

#[test]
fn mid_call_top_center_timer_tap_on_z2_jumps_to_carplay() {
    let mut eng = wake_engine();

    // Without active call: tapping (400, 34) on Settings or FM does NOT jump to CarPlay
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 2.0);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 34.0,
        },
        2.02,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 34.0,
        },
        2.05,
    );
    assert_eq!(eng.frame().screen, Screen::Settings);

    // Start active Phone call -> active_call_secs becomes Some
    eng.handle_input(
        KodoInput::ActiveAudioStreamChanged(AudioStream::Phone),
        2.10,
    );
    assert_eq!(eng.frame().active_call_secs, Some(0));

    // Tapping inside top-center 140x64 zone (330..=470, 0..=64) on Settings jumps straight to CarPlay
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 330.0,
            y: 64.0,
        },
        2.12,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 330.0,
            y: 64.0,
        },
        2.15,
    );
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // Same on FM/USB (Z=2)
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), 2.20);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 470.0,
            y: 0.0,
        },
        2.22,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 470.0,
            y: 0.0,
        },
        2.25,
    );
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // When carplay_live is false, tapping mid-call timer on FM does NOT enter CarPlay
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), 2.30);
    eng.handle_input(KodoInput::CarPlayConnected(false), 2.32);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 34.0,
        },
        2.34,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 34.0,
        },
        2.36,
    );
    assert_eq!(eng.frame().screen, Screen::Fm);
}

#[test]
fn hard_key_music_fm_usb_toggle_and_home_z2_stop_mapping() {
    let mut eng = wake_engine();

    // Music from Home enters FM; pressing Music again on FM toggles FM <-> USB
    eng.handle_input(KodoInput::KeyPress(HardKey::Music), 2.0);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert_eq!(eng.frame().audio_source, AudioSource::Fm);
    let _ = eng.drain_actions().count();

    eng.handle_input(KodoInput::KeyPress(HardKey::Music), 2.05);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert_eq!(eng.frame().audio_source, AudioSource::Usb);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::SetAudioSource(AudioSource::Usb))
    );

    eng.handle_input(KodoInput::KeyPress(HardKey::Music), 2.10);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert_eq!(eng.frame().audio_source, AudioSource::Fm);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::SetAudioSource(AudioSource::Fm))
    );

    // Home from Fm (Z=2) keeps matching Home stop (home_idx = 1)
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.15);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, 1);

    // Short Home on Home Stop 1 (Audio) while carplay_live jumps straight to CarPlay!
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.20);
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // Home from CarPlay always lands on home_idx = 0 for blurred rack-focus
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.25);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, 0);

    // Home from Maps (Z=2) keeps matching Home stop (HOME_STOP_MAPS = 2)
    eng.handle_input(KodoInput::GoScreen(Screen::Maps), 2.27);
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.28);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);

    // Home from Settings (Z=2) keeps matching Home stop (HOME_STOP_SETTINGS = 3);
    // pressing short Home again on Stop 3 calmly glides to Stop 0 without entering CarPlay.
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 2.30);
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.35);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, HOME_STOP_SETTINGS);
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 2.36);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);

    // Back from any Home stop (stop 2) -> CarPlay when carplay_live
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 2.40);
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // Music on FM when usb_tracks is empty still toggles cleanly to honest USB empty screen (#29)
    eng.handle_input(KodoInput::GoScreen(Screen::Fm), 2.45);
    eng.set_usb_tracks(UsbDriveState::Unplugged, &[]);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::Music), 2.50);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert_eq!(eng.frame().audio_source, AudioSource::Usb);
    assert_eq!(eng.frame().usb_drive_state, UsbDriveState::Unplugged);
    // Pushing play on empty USB never emits fake UsbSetPlaying(true)
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.55);
    assert!(!eng.frame().usb_playing);
    assert!(eng.drain_actions().next().is_none());
}

#[test]
fn fmvss_111_inhibits_sleep_and_commander_steering_during_hw_reverse() {
    let mut eng = wake_engine();
    let mut t = 1.5;
    let _ = eng.drain_actions().count();

    // Engage hardware Reverse and set real CAN steering angle
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    eng.handle_input(KodoInput::SteeringAngleDeg(-18.5), t);
    t = step_frames(&mut eng, 45, 1.0 / 60.0, t);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    assert!((eng.steer_deg - (-18.5)).abs() < 1e-4);
    assert!((eng.frame().steer_deg - (-18.5)).abs() < 0.15);

    // 1. CommanderRotate MUST NOT falsify steer_deg during hardware Reverse
    eng.handle_input(KodoInput::CommanderRotate(3), t);
    eng.handle_input(KodoInput::CommanderRotate(-2), t);
    t = step_frames(&mut eng, 30, 1.0 / 60.0, t);
    assert!(
        (eng.steer_deg - (-18.5)).abs() < 1e-4 && (eng.frame().steer_deg - (-18.5)).abs() < 0.1,
        "Commander knob must never overwrite vehicle steering angle in hw Reverse"
    );

    // Real CAN SteeringAngleDeg still updates guides normally
    eng.handle_input(KodoInput::SteeringAngleDeg(12.0), t);
    t = step_frames(&mut eng, 45, 1.0 / 60.0, t);
    assert!((eng.steer_deg - 12.0).abs() < 1e-4);
    assert!((eng.frame().steer_deg - 12.0).abs() < 0.15);

    // 2. WakeSleep { awake: false } MUST be inhibited while hw_reverse_engaged (zero RequestDeepSleep!)
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t);
    t = step_frames(&mut eng, 180, 1.0 / 60.0, t);
    assert!(
        eng.frame().awake,
        "must stay awake while hw Reverse is active"
    );
    assert_eq!(eng.frame().rev_w, 1.0);
    assert!(
        !eng.drain_actions()
            .any(|a| a == KodoAction::RequestDeepSleep),
        "RequestDeepSleep must never be emitted during live hardware Reverse"
    );

    // 3. Releasing hw Reverse initiates single seamless 240 ms exit dissolve & deferred sleep exhale -> RequestDeepSleep
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::DissolvingToNative,
        "Reverse exit starts single seamless 240 ms cross-dissolve directly into Home"
    );
    assert!(
        !eng.frame().awake,
        "deferred sleep should begin once hw Reverse disengages"
    );
    t = step_frames(&mut eng, 16, 1.0 / 60.0, t);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::Idle,
        "Reverse exit crossfade must complete within 240 ms"
    );
    assert_eq!(eng.frame().rev_w, 0.0);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::RequestDeepSleep),
        "RequestDeepSleep must fire cleanly once deferred exhale finishes after Reverse"
    );

    // 4. WakeSleep { awake: true } before Reverse exits cancels pending deferred sleep
    eng.handle_input(KodoInput::WakeSleep { awake: true }, t);
    t = step_frames(&mut eng, 90, 1.0 / 60.0, t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t);
    eng.handle_input(KodoInput::WakeSleep { awake: true }, t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert!(eng.frame().awake);

    // 5. Simulated Reverse (non-hardware GoScreen) still permits knob demo + immediate Nav exit
    eng.handle_input(KodoInput::GoScreen(Screen::Reverse), t);
    assert!(!eng.hw_reverse_engaged());
    let before = eng.steer_deg;
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert!((eng.steer_deg - (before + 4.0)).abs() < 1e-4);
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    t = step_frames(&mut eng, 30, 1.0 / 60.0, t);
    let _ = t;
    assert_eq!(eng.frame().rev_w, 0.0);
}

#[test]
fn night_scrim_call_timer_sync_and_live_rds_respect_fmvss111_reverse() {
    let mut eng = KodoEngine::new_live();
    eng.handle_input(KodoInput::SetNightScrim(0.85), 0.1);
    assert!((eng.frame().night_scrim_alpha - 0.85).abs() < 1e-4);

    // FMVSS 111: Hardware Reverse unconditionally forces night_scrim_alpha to 0.0!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.2);
    assert_eq!(eng.frame().night_scrim_alpha, 0.0);

    // Exiting Reverse restores current scrim cleanly
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 0.3);
    assert!((eng.frame().night_scrim_alpha - 0.85).abs() < 1e-4);

    // Authoritative CallTimerSync drives active_call_secs for Kodo (400, 34)
    eng.handle_input(KodoInput::CallTimerSync(Some(125)), 0.4);
    assert_eq!(eng.frame().active_call_secs, Some(125));
    eng.handle_input(KodoInput::CallTimerSync(None), 0.5);
    assert_eq!(eng.frame().active_call_secs, None);

    // Zero-alloc live RDS overlay stores callsign, genre, and radio text cleanly
    eng.set_live_rds(
        91_500,
        Some("WERN-FM"),
        Some("Public"),
        Some("Morning Edition"),
        true,
    );
    let rds = eng.live_rds().unwrap();
    assert_eq!(rds.freq_khz, 91_500);
    assert_eq!(rds.ps.as_str(), "WERN-FM");
    assert_eq!(rds.pty.as_str(), "Public");
    assert_eq!(rds.rt.as_str(), "Morning Edition");
    eng.clear_live_rds();
    assert!(eng.live_rds().is_none());
}

#[test]
fn issue_28_standby_modes_120s_expiry_ssp_confirm_and_0ms_reverse_preemption() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 75, 1.0 / 60.0, 0.0);
    let _ = eng.drain_actions().count();

    // Cold live boot: 0 paired phones, honest NoDevicesPaired, clock_valid=false, no steering/cam lock
    assert_eq!(
        eng.frame().carplay_status,
        CarPlayLinkStatus::NoDevicesPaired
    );
    assert!(!eng.frame().clock_valid);
    assert!(!eng.frame().has_live_steering);
    assert!(!eng.frame().camera_signal_live);
    assert!(eng.usb_tracks().is_empty());
    assert_eq!(eng.frame().usb_drive_state, UsbDriveState::Unplugged);

    // Pushing CarPlay on Home Stop 0 with 0 phones NEVER silently no-ops -> blooms In-Place Pairing Horizon!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.frame().device_horizon_open);
    assert!(eng.frame().pairing_horizon_open);
    assert!(eng.frame().pairing_active);
    assert!(eng.drain_actions().any(|a| a == KodoAction::StartBtPairing));

    // Incoming 6-digit SSP numeric comparison opens Zero-Box Confirm with default focus Right ("Pair")
    eng.handle_input(
        KodoInput::SspConfirmRequest {
            device_name: StackStr::from_str_trunc("Sarah's iPhone"),
            passkey: 482_910,
        },
        t + 0.1,
    );
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::SspPasskey {
            passkey: 482_910,
            device_name: StackStr::from_str_trunc("Sarah's iPhone"),
        })
    );
    assert!(
        eng.frame().confirm_focus_right,
        "SSP must default focus to Pair"
    );

    // FMVSS 111: Hardware Reverse preempts SSP overlay in 0 ms!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.2);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    assert_eq!(eng.frame().confirm_active, None);
    assert_eq!(eng.frame().confirm_w, 0.0);

    // Exiting Reverse restores Pairing Horizon + SSP cleanly; CommanderPush accepts Pair
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.3);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.frame().pairing_horizon_open);
    assert!(eng.frame().confirm_active.is_some());
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.4);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::RespondSspConfirm { accepted: true })
    );
    assert!(eng.frame().confirm_active.is_none());

    // 120 s timed discoverability auto-expires to CancelBtPairing (WL1285Q coex #11!)
    eng.set_pairing_state(true, 0.15, false, "Mazda Greenlight");
    let _ = eng.drain_actions().count();
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t + 0.5);
    assert!(!eng.frame().pairing_active);
    assert!(eng.frame().pairing_expired);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::CancelBtPairing { expired: true })
    );

    // Exit Pairing Horizon -> Home Stop 0 with 2 paired phones transitions Connecting -> WaitingForPhone after 15 s
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t);
    assert!(!eng.frame().pairing_horizon_open);
    assert!(!eng.frame().device_horizon_open);
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    assert_eq!(eng.frame().carplay_status, CarPlayLinkStatus::Connecting);
    assert_eq!(eng.frame().carplay_device_name, "Alex's iPhone");
    // Step 16 seconds (960 frames @ 60Hz)
    t = step_frames(&mut eng, 960, 1.0 / 60.0, t);
    assert_eq!(
        eng.frame().carplay_status,
        CarPlayLinkStatus::WaitingForPhone
    );

    // Pushing Home Stop 0 when disconnected IMMEDIATELY connects the primary phone directly (NEVER opens submenu!)
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert!(!eng.frame().device_horizon_open);
    assert!(eng.paired_devices()[0].connecting);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::ConnectPairedDevice(0))
    );

    // CarPlay connecting after explicit Push arms pending foreground while waiting on first IDR,
    // then seamlessly sweeps straight into CarPlay as soon as CarPlayVideoReady(true) arrives!
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.1);
    assert!(eng.is_pending_carplay_foreground());
    assert_eq!(eng.frame().screen, Screen::Home);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t + 0.15);
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // Mode 3: CarPlay fault displays amber Fault status and RetryCarPlay action
    eng.handle_input(KodoInput::CarPlayConnected(false), t + 0.2);
    eng.handle_input(
        KodoInput::CarPlayFault(Some(StackStr::from_str_trunc("MFi Auth Chip Fault"))),
        t + 0.25,
    );
    assert_eq!(eng.frame().carplay_status, CarPlayLinkStatus::Fault);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.3);
    assert_eq!(eng.frame().screen, Screen::CarPlayStandby);
    assert_eq!(eng.frame().standby_mode, StandbyMode::Fault);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.35);
    assert!(eng.drain_actions().any(|a| a == KodoAction::RetryCarPlay));
}

#[test]
fn issue_29_reboot_and_clear_pairings_confirm_default_to_cancel_for_safety() {
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 2.0);
    // Navigate to System category (CAT_SYSTEM = 3)
    for _ in 0..3 {
        eng.handle_input(KodoInput::CommanderRotate(1), 2.05);
    }
    assert_eq!(eng.frame().set_cat_idx, CAT_SYSTEM);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.10); // Rail -> Pane (row 0 = Storage)

    // Scroll to bottom row (row 3 = "Boot Options…" in installed mode -> hands off directly to `mzd-boot`).
    eng.handle_input(KodoInput::CommanderRotate(3), 2.12);
    assert_eq!(eng.frame().set_row_idx, SYSTEM_ROW_BOOT_OPTIONS);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.15);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestEnterBootMenu]
    );

    // In Live-USB Try mode, bottom row ("Return to Mazda Connect") opens ConfirmKind::RebootToStock defaulting to Cancel!
    eng.set_live_usb_try(true);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.20); // open confirm

    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::RebootToStock));
    assert!(
        !eng.frame().confirm_focus_right,
        "Return to Mazda Connect MUST default focus to Cancel!"
    );

    // Immediate Push cancels safely (zero reboot emitted!)
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.25);
    assert!(eng.frame().confirm_active.is_none());
    assert!(eng.drain_actions().next().is_none());

    // Re-open, rotate Right to "Restart", push -> emits RequestRebootToStock!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.30);
    eng.handle_input(KodoInput::CommanderRotate(1), 2.35);
    assert!(eng.frame().confirm_focus_right);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.40);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::RequestRebootToStock)
    );

    // Wave 14 Item #12: Clear Pairings lives at the bottom of `Phones` (`CAT_CARPLAY`)!
    // Default focus Cancel, drag from Cancel -> Clear All is blocked, and clean touch tap on
    // right-column row 1 (`Clear All`, y=279) confirms ClearPairings!
    eng.handle_input(KodoInput::KeyPress(HardKey::Left), 2.42); // System -> Phones directly from Pane
    assert_eq!(eng.frame().set_cat_idx, CAT_CARPLAY);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
    let last_phones_idx = eng.settings_cats()[CAT_CARPLAY].rows.len() - 1;
    eng.handle_input(KodoInput::CommanderRotate(last_phones_idx as i8), 2.45);
    assert_eq!(eng.frame().set_row_idx, last_phones_idx);
    assert_eq!(
        eng.settings_cats()[CAT_CARPLAY].rows[last_phones_idx].id,
        SettingRowId::CarPlayClearPairings
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.50);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::ClearPairings));
    assert!(
        !eng.frame().confirm_focus_right,
        "Clear Pairings MUST default focus to Cancel!"
    );
    // P2-2 same-row drag-across guard: dragging Cancel (y=201) -> Clear All (y=279) MUST NOT fire!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 580.0,
            y: crate::layout::confirm_action_y(2, 0),
        },
        2.52,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 580.0,
            y: crate::layout::confirm_action_y(2, 1),
        },
        2.54,
    );
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::ClearPairings));
    assert!(eng.drain_actions().next().is_none());

    // Clean touch tap on Clear All row (x=580, y=279) confirms ClearPairings!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 580.0,
            y: crate::layout::confirm_action_y(2, 1),
        },
        2.55,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 580.0,
            y: crate::layout::confirm_action_y(2, 1),
        },
        2.60,
    );
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::RequestClearPairings)
    );
}

#[test]
fn p0_4_p2_2_p2_5_silent_goscreen_nav_ducking_default_live_call_tap_and_reverse_vol_drag() {
    let mut eng = KodoEngine::new_live();
    let _ = step_frames(&mut eng, 120, 1.0 / 60.0, 0.0);
    let _ = eng.drain_actions().count();

    // P2-2: Nav Ducking default is Balanced (idx=1, -12 dB matching AudioDspRouter::DEFAULT_NAV_DUCK_DB)
    match eng.settings_cats()[CAT_AUDIO].rows[AUDIO_ROW_NAV_DUCKING].kind {
        SettingKind::Cycle { options, idx } => {
            assert_eq!(idx, 1);
            assert_eq!(options[idx], "Balanced");
        }
        other => panic!("expected Cycle for Nav Ducking, got {other:?}"),
    }

    // P0-4: Programmatic KodoInput::GoScreen does NOT emit FocusCarPlay / ReturnFromCarPlay actions!
    eng.handle_input(KodoInput::CarPlayConnected(true), 2.1);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::GoScreen(Screen::Home), 2.2);
    assert!(eng.drain_actions().next().is_none());
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 2.3);
    assert!(eng.drain_actions().next().is_none());

    // P2-5(a): Live CallTimerSync(Some(42)) (with call_elapsed_s == None) enables top-center tap to CarPlay!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 2.4);
    eng.handle_input(KodoInput::CallTimerSync(Some(42)), 2.45);
    assert_eq!(eng.frame().active_call_secs, Some(42));
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 34.0,
        },
        2.5,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 34.0,
        },
        2.52,
    );
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // P2-5(b): Volume drag during hardware Reverse works even when an SSP confirm overlay is hidden behind Reverse!
    eng.handle_input(
        KodoInput::SspConfirmRequest {
            device_name: StackStr::from_str_trunc("iPhone"),
            passkey: 482_910,
        },
        2.6,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 2.65);
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 26,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        2.68,
    );
    let _ = step_frames(&mut eng, 20, 1.0 / 60.0, 2.70);
    let before_vol = eng.frame().vol_level;
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 760.0,
            y: 120.0,
        },
        3.1,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 760.0,
            y: 120.0,
        },
        3.12,
    );
    assert_ne!(
        eng.frame().vol_level,
        before_vol,
        "Concept #7 right-crescent volume drag during Reverse must still work when SSP confirm is hidden behind Reverse"
    );
}

#[test]
fn issue_24_maps_honest_empty_no_gps_ergonomics_and_0ms_reverse_preemption() {
    // 1. Fresh live engine starts 100% honest: no pack loaded, no GPS lock, zero fake cities!
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 90, 1.0 / 60.0, 0.0);
    assert!(!eng.frame().map.pack_loaded);
    assert!(!eng.frame().map.gps_valid);
    assert!(!eng.frame().map.show_vehicle_cursor);
    assert!(eng.map_viewport_camera().is_none());

    // Pressing Nav when CarPlay is disconnected enters Native Offline Maps directly!
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), t);
    assert_eq!(eng.frame().screen, Screen::Maps);
    assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t);
    assert!(eng.frame().maps_w > 0.95);

    // 2. Load a real .glmap pack WITHOUT GPS lock -> centers on real pack center at overview z=12, cursor hidden!
    eng.handle_input(
        KodoInput::MapPackChanged {
            loaded: true,
            region: StackStr::from_str_trunc("Great Lakes"),
            center_lat: 43.0747,
            center_lon: -89.3841,
        },
        t,
    );
    assert!(eng.frame().map.pack_loaded);
    assert!(!eng.frame().map.gps_valid);
    assert!(!eng.frame().map.show_vehicle_cursor);
    assert!((eng.frame().map.camera_lat - 43.0747).abs() < 1e-4);
    assert!((eng.frame().map.camera_zoom_f32 - MAP_ZOOM_DEFAULT_OVERVIEW).abs() < 0.05);
    let (cam_no_gps, _) = eng.map_viewport_camera().expect("pack loaded -> camera");
    assert_eq!(cam_no_gps.zoom, 12);

    // 3. Receive valid GNSS fix -> glides to driving zoom (z=15), shows vehicle cursor at lower-third y=68%!
    eng.handle_input(
        KodoInput::MapGpsFix {
            lat_deg: 43.0700,
            lon_deg: -89.3800,
            heading_deg: 45.0,
            speed_mps: 12.5,
        },
        t,
    );
    t = step_frames(&mut eng, 60, 1.0 / 60.0, t);
    assert!(eng.frame().map.gps_valid);
    assert!(eng.frame().map.show_vehicle_cursor);
    assert_eq!(eng.frame().map.orientation, MapOrientation::HeadingUp);
    assert!((eng.frame().map.anchor_y_frac - 0.68).abs() < 1e-3);
    assert!((eng.frame().map.camera_zoom_f32 - MAP_ZOOM_DEFAULT_DRIVING).abs() < 0.15);

    // 4. Commander Rotate zooms smoothly; 4-way Nudge pans & detaches; Push recenters; 2nd Push toggles North-Up!
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t);
    assert!((eng.frame().map.camera_zoom_f32 - 16.0).abs() < 0.15);

    let lat_before_pan = eng.frame().map.camera_lat;
    let lon_before_pan = eng.frame().map.camera_lon;
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t);
    assert!(eng.frame().map.panned);
    assert!(
        (eng.frame().map.camera_lat - lat_before_pan).abs() > 1e-5
            || (eng.frame().map.camera_lon - lon_before_pan).abs() > 1e-5
    );
    // Back while panned Recenters first (does NOT leave Maps!)
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.02);
    assert_eq!(eng.frame().screen, Screen::Maps);
    assert!(!eng.frame().map.panned);

    // Push while centered toggles Heading-Up <-> North-Up
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04);
    assert_eq!(eng.frame().map.orientation, MapOrientation::NorthUp);
    // Touch tap Compass (758, 446) toggles back to Heading-Up
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 758.0,
            y: 446.0,
        },
        t + 0.06,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 758.0,
            y: 446.0,
        },
        t + 0.08,
    );
    assert_eq!(eng.frame().map.orientation, MapOrientation::HeadingUp);

    // Touch tap "+" (758, 212) zooms in to 17.0, "-" (758, 268) zooms out to 16.0
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 758.0,
            y: 212.0,
        },
        t + 0.10,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 758.0,
            y: 212.0,
        },
        t + 0.12,
    );
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t + 0.12);
    assert!((eng.frame().map.camera_zoom_f32 - 17.0).abs() < 0.15);

    // 5. 1-finger touch drag pans 1:1 and tap bottom-center "Recenter" (400, 446) snaps back
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 240.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 460.0,
            y: 290.0,
        },
        t + 0.02,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 460.0,
            y: 290.0,
        },
        t + 0.04,
    );
    assert!(eng.frame().map.panned);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 446.0,
        },
        t + 0.06,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 446.0,
        },
        t + 0.08,
    );
    assert!(!eng.frame().map.panned);

    // 6. FMVSS 111: Hardware Reverse unconditionally preempts Maps in 0 ms and restores Maps on exit!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.10);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.12);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.14);
    assert_eq!(eng.frame().screen, Screen::Maps);
    assert_eq!(eng.frame().rev_w, 0.0);

    // 7. Distance & geodesic scale bar helpers
    assert_eq!(format_map_distance_imperial(150).as_str(), "500 ft");
    assert_eq!(format_map_distance_imperial(480).as_str(), "0.3 mi");
    let (scale_px, scale_lbl) = compute_map_scale_bar(43.0747, 15.0);
    assert!((48.0..=160.0).contains(&scale_px));
    assert!(!scale_lbl.is_empty());
}

#[test]
fn issue_24_nav_key_routing_respects_active_native_tbt_vs_carplay() {
    let mut eng = KodoEngine::new_live();
    let t = step_frames(&mut eng, 90, 1.0 / 60.0, 0.0);

    // 1. CarPlay connected + Native Maps idle -> Nav deep-links CarPlay Maps
    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.02);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), t + 0.04);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(
        eng.drain_actions().any(|a| a
            == KodoAction::FocusCarPlay {
                deep_link_maps: true
            }),
        "Nav key with CarPlay live & idle native maps must emit FocusCarPlay(deep_link_maps: true)"
    );

    // 2. Native Maps active TBT (Navigating) while CarPlay is connected -> Nav returns to Screen::Maps!
    eng.handle_input(
        KodoInput::MapGuidanceUpdated {
            state: MapGuidanceUiState::Navigating,
            maneuver: HudManeuver::Left,
            distance_to_maneuver_m: 150,
            remaining_distance_m: 1_900,
            eta_seconds: 240,
            road_name: StackStr::from_str_trunc("E Washington Ave"),
            destination_name: StackStr::from_str_trunc("Capitol Square"),
        },
        t + 0.06,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), t + 0.08);
    assert_eq!(eng.frame().screen, Screen::Maps);
    assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);

    // 3. CarPlay takes TBT (YieldedToCarPlay) -> Nav returns to CarPlay Maps!
    eng.handle_input(
        KodoInput::MapGuidanceUpdated {
            state: MapGuidanceUiState::YieldedToCarPlay,
            maneuver: HudManeuver::Straight,
            distance_to_maneuver_m: 0,
            remaining_distance_m: 0,
            eta_seconds: 0,
            road_name: StackStr::new(),
            destination_name: StackStr::new(),
        },
        t + 0.10,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), t + 0.12);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: true
        }));

    // 4. Home -> Stop 2 (Maps) ALWAYS opens Screen::Maps even while CarPlay is connected!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.14);
    eng.handle_input(KodoInput::GoScreen(Screen::Maps), t + 0.16);
    assert_eq!(eng.frame().screen, Screen::Maps);
    assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);
}

#[test]
fn issue_24_audit_regressions_confirm_lr_reverse_drag_cleanup_call_tap_and_anchor_continuity() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 90, 1.0 / 60.0, 0.0);

    // Load pack + Heading-Up GPS fix at heading 45 deg
    eng.handle_input(KodoInput::GoScreen(Screen::Maps), t);
    eng.handle_input(
        KodoInput::MapPackChanged {
            loaded: true,
            region: StackStr::from_str_trunc("Great Lakes"),
            center_lat: 43.0747,
            center_lon: -89.3841,
        },
        t,
    );
    eng.handle_input(
        KodoInput::MapGpsFix {
            lat_deg: 43.0700,
            lon_deg: -89.3800,
            heading_deg: 45.0,
            speed_mps: 12.0,
        },
        t,
    );
    t = step_frames(&mut eng, 60, 1.0 / 60.0, t);
    assert_eq!(eng.frame().map.orientation, MapOrientation::HeadingUp);
    assert!((eng.frame().map.vehicle_screen_x - 400.0).abs() < 0.5);
    assert!((eng.frame().map.vehicle_screen_y - 326.4).abs() < 0.5);

    // P2-2: Starting a touch pan from HeadingUp compensates the 0.68 -> 0.50 (86.4 px) anchor
    // shift so the vehicle/ground moves 1:1 with the drag delta (ZERO 86.4 px upward jump)!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 240.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 420.0,
            y: 250.0,
        },
        t + 0.016,
    );
    t = step_frames(&mut eng, 1, 1.0 / 60.0, t + 0.016);
    assert!(eng.frame().map.panned);
    assert!(
        (eng.frame().map.vehicle_screen_x - 420.0).abs() < 2.5
            && (eng.frame().map.vehicle_screen_y - 336.4).abs() < 2.5,
        "P2-2: expected vehicle at ~(420.0, 336.4) after (+20,+10) pan from (400,326.4), got ({:.1}, {:.1})",
        eng.frame().map.vehicle_screen_x,
        eng.frame().map.vehicle_screen_y
    );

    // P1-4(b): Engaging hardware Reverse mid-drag clears map_dragging AND zeros inertial pan
    // velocity so stepping inside Reverse never drifts camera coordinates!
    let cam_lat_at_rev = eng.frame().map.camera_lat;
    let cam_lon_at_rev = eng.frame().map.camera_lon;
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.01);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t + 0.01);
    assert!(
        (eng.frame().map.camera_lat - cam_lat_at_rev).abs() < 1e-7
            && (eng.frame().map.camera_lon - cam_lon_at_rev).abs() < 1e-7,
        "P1-4(b): map camera must not drift while in Reverse"
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().screen, Screen::Maps);
    // Also verify inertial flick velocity is killed cleanly when Reverse engages mid-glide
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 240.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 520.0,
            y: 240.0,
        },
        t + 0.016,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 520.0,
            y: 240.0,
        },
        t + 0.032,
    );
    let cam_lat_before_rev2 = eng.frame().map.camera_lat;
    let cam_lon_before_rev2 = eng.frame().map.camera_lon;
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.033);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t + 0.033);
    assert!(
        (eng.frame().map.camera_lat - cam_lat_before_rev2).abs() < 1e-7
            && (eng.frame().map.camera_lon - cam_lon_before_rev2).abs() < 1e-7,
        "P1-4(b): inertial pan velocity must be cleared immediately on Reverse entry"
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    eng.handle_input(KodoInput::MapRecenter, t);
    t = step_frames(&mut eng, 2, 1.0 / 60.0, t);

    // P1-4(a): SSP Confirm prompt over Screen::Maps captures HardKey::Left/Right without panning!
    eng.handle_input(
        KodoInput::SspConfirmRequest {
            device_name: StackStr::from_str_trunc("iPhone"),
            passkey: 482_913,
        },
        t,
    );
    let lat_before_confirm = eng.frame().map.camera_lat;
    let lon_before_confirm = eng.frame().map.camera_lon;
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.02);
    assert!(eng.frame().confirm_focus_right);
    assert!(!eng.frame().map.panned);
    assert!((eng.frame().map.camera_lat - lat_before_confirm).abs() < 1e-7);
    assert!((eng.frame().map.camera_lon - lon_before_confirm).abs() < 1e-7);
    eng.handle_input(KodoInput::KeyPress(HardKey::Left), t + 0.04);
    assert!(!eng.frame().confirm_focus_right);
    assert!(!eng.frame().map.panned);
    // Cancel SSP prompt cleanly
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.06);

    // P2-1: Mid-call top-center timer tap (400, 34) on Screen::Maps jumps straight to CarPlay!
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.08);
    eng.handle_input(KodoInput::GoScreen(Screen::Maps), t + 0.10);
    eng.handle_input(KodoInput::CallTimerSync(Some(42)), t + 0.12);
    t = step_frames(&mut eng, 2, 1.0 / 60.0, t + 0.12);
    assert_eq!(eng.frame().screen, Screen::Maps);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 34.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 34.0,
        },
        t + 0.02,
    );
    assert_eq!(
        eng.frame().screen,
        Screen::CarPlay,
        "P2-1: tapping top-center call timer on Screen::Maps must jump straight to CarPlay"
    );
}

#[test]
fn issue_31_capability_gated_oem_settings_trims_formatting_actions_focus_and_0ms_reverse() {
    use mzd_protocol::{
        AudioEqDescriptor, AudioEqParam, CapabilitySupport, GuestStorageBacking, GuestStorageInfo,
        HalHello, VehicleRegion, VehicleSettingDescriptor, VehicleSettingKey, VehicleSettingValue,
    };

    let eq_desc = |param: AudioEqParam, support: CapabilitySupport, live_tx: bool| {
        let (min, max) = audio_eq_bounds(param);
        AudioEqDescriptor {
            param,
            support,
            min,
            max,
            default: 0,
            live_tx,
        }
    };
    let bcm_desc = |key: VehicleSettingKey, support: CapabilitySupport, live_tx: bool| {
        let is_bool = matches!(
            key,
            VehicleSettingKey::WalkAwayLock
                | VehicleSettingKey::ThreeBlinkTurnSignal
                | VehicleSettingKey::RainSensingWipers
        );
        VehicleSettingDescriptor {
            key_id: key,
            key: key.as_str().to_string(),
            support,
            value_kind: u8::from(!is_bool),
            live_tx,
        }
    };
    let bcm_default = |key: VehicleSettingKey| match key {
        VehicleSettingKey::WalkAwayLock
        | VehicleSettingKey::ThreeBlinkTurnSignal
        | VehicleSettingKey::RainSensingWipers => {
            VehicleSettingValue::Bool(vehicle_setting_default_i32(key) != 0)
        }
        _ => VehicleSettingValue::Int(vehicle_setting_default_i32(key)),
    };

    // 1. Default fail-closed HalHello (OptInExperimental / Unsupported) -> 0 OEM rows!
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 60, 1.0 / 60.0, 0.0);
    let hello_default = HalHello {
        board_id: "mazda-gen1-imx6q".into(),
        display: [800, 480],
        has_backup_camera: true,
        has_carplay: true,
        has_tuner: true,
        has_hud: true,
        hud_support: CapabilitySupport::OptInExperimental,
        hud_live_tx_enabled: true, // Experimental even with TX on -> MUST stay hidden!
        bose_amp: true,
        max_volume: 63,
        region: VehicleRegion::NorthAmerica,
        boot1_bytes: 0,
        verified_eq_mask: 0,
        verified_bcm_mask: 0,
        audio_eq: AUDIO_EQ_UI_ORDER
            .iter()
            .map(|&p| eq_desc(p, CapabilitySupport::OptInExperimental, true))
            .collect(),
        vehicle_settings: VEHICLE_BCM_UI_ORDER
            .iter()
            .map(|&k| bcm_desc(k, CapabilitySupport::OptInExperimental, true))
            .collect(),
        guest_storage: GuestStorageInfo {
            path: "/var/lib/mzd/guest/greenlight".into(),
            backing: GuestStorageBacking::Memory,
            quota_bytes: 0,
        },
    };
    let st_default = KodoVehicleState::from_hal_hello(&hello_default, 75, |_| 0, bcm_default);
    assert!(!st_default.has_any_eq());
    assert!(!st_default.has_any_vehicle());
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(st_default), t);
    assert_eq!(eng.settings_cats().len(), 4);
    assert!(eng.category_index(SettingCategoryId::Vehicle).is_none());
    assert_eq!(eng.settings_cats()[CAT_AUDIO].rows.len(), 2);
    assert!(
        eng.find_setting_row(SettingRowId::SystemAmplifier)
            .is_none()
    );

    // 2. StandardLine + Verified VBS_AM EQ -> 5 EQ rows (Bose Centerpoint/AudioPilot hidden!), 4 tabs
    let hello_std_eq = HalHello {
        bose_amp: false,
        audio_eq: AUDIO_EQ_UI_ORDER
            .iter()
            .map(|&p| {
                if matches!(p, AudioEqParam::Centerpoint | AudioEqParam::Audiopilot) {
                    eq_desc(p, CapabilitySupport::Unsupported, false)
                } else {
                    eq_desc(p, CapabilitySupport::Verified, true)
                }
            })
            .collect(),
        ..hello_default.clone()
    };
    let st_std_eq = KodoVehicleState::from_hal_hello(
        &hello_std_eq,
        60,
        |p| match p {
            AudioEqParam::Bass => 3,
            AudioEqParam::Fade => -4,
            AudioEqParam::Balance => 0,
            AudioEqParam::SpeedVolume => 0,
            _ => 0,
        },
        bcm_default,
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(st_std_eq), t + 0.02);
    assert_eq!(eng.settings_cats().len(), 4);
    let audio_rows_std: Vec<&str> = eng.settings_cats()[0]
        .rows
        .iter()
        .map(|r| r.label_str())
        .collect();
    assert_eq!(
        audio_rows_std,
        vec![
            "Bass",
            "Treble",
            "Fade",
            "Balance",
            "Speed Volume",
            "Nav Ducking",
            "Startup Vol Cap",
        ]
    );
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Bass))
                .unwrap()
        )
        .as_str(),
        "+3"
    );
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Fade))
                .unwrap()
        )
        .as_str(),
        "R4"
    );
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Balance))
                .unwrap()
        )
        .as_str(),
        "Center"
    );
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::SpeedVolume))
                .unwrap()
        )
        .as_str(),
        "Off"
    );
    assert!(matches!(
        eng.find_setting_row(SettingRowId::SystemAmplifier).map(|r| r.kind),
        Some(SettingKind::Info { val }) if val.as_str() == "Standard"
    ));

    // 3. Full Verified 5-tab trim (Bose External Amp EQ + Verified ADD HUD + Verified BCM!)
    //    Verify focus preservation while focused on Display -> Night Trim across 4-tab -> 5-tab shift!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t + 0.04);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Display),
        t + 0.05,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.06); // Enter Display Pane
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.07); // Focus Night Trim
    assert_eq!(eng.frame().set_cat_idx, 1); // Display was index 1 in 4-tab layout

    let hello_full = HalHello {
        hud_support: CapabilitySupport::Verified,
        hud_live_tx_enabled: true,
        audio_eq: AUDIO_EQ_UI_ORDER
            .iter()
            .map(|&p| eq_desc(p, CapabilitySupport::Verified, true))
            .collect(),
        vehicle_settings: VEHICLE_BCM_UI_ORDER
            .iter()
            .map(|&k| bcm_desc(k, CapabilitySupport::Verified, true))
            .collect(),
        ..hello_default
    };
    let st_full = KodoVehicleState::from_hal_hello(
        &hello_full,
        75,
        |p| match p {
            AudioEqParam::Bass => 3,
            AudioEqParam::Treble => 1,
            AudioEqParam::Fade => 2,
            AudioEqParam::Balance => -3,
            AudioEqParam::Centerpoint => 1,
            AudioEqParam::SpeedVolume => 4,
            _ => 0,
        },
        |k| match k {
            VehicleSettingKey::HudHeight => VehicleSettingValue::Int(2),
            VehicleSettingKey::HudBrightness => VehicleSettingValue::Int(-4),
            VehicleSettingKey::WalkAwayLock => VehicleSettingValue::Bool(true),
            VehicleSettingKey::DoorLockMode => VehicleSettingValue::Int(2),
            _ => bcm_default(k),
        },
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(st_full), t + 0.08);
    // 5 tabs in canonical Kodo order: Audio · Vehicle · Display · Phones · System!
    let tab_names: Vec<&str> = eng.settings_cats().iter().map(|c| c.name).collect();
    assert_eq!(
        tab_names,
        vec!["Audio", "Vehicle", "Display", "Phones", "System"]
    );
    assert_eq!(settings_cat_span(5), 156.0);
    // Display focus + Night Trim row MUST be preserved seamlessly at new index 2!
    assert_eq!(eng.frame().set_cat_idx, 2);
    assert_eq!(
        eng.settings_cats()[2].rows[eng.frame().set_row_idx].id,
        SettingRowId::DisplayNightTrim
    );
    // Verify Bose Audio order & System Amplifier = "Bose External"
    let audio_rows_bose: Vec<&str> = eng.settings_cats()[0]
        .rows
        .iter()
        .map(|r| r.label_str())
        .collect();
    assert_eq!(
        audio_rows_bose,
        vec![
            "Bass",
            "Treble",
            "Fade",
            "Balance",
            "Centerpoint",
            "AudioPilot",
            "Speed Volume",
            "Nav Ducking",
            "Startup Vol Cap",
        ]
    );
    assert!(matches!(
        eng.find_setting_row(SettingRowId::SystemAmplifier).map(|r| r.kind),
        Some(SettingKind::Info { val }) if val.as_str() == "Bose External"
    ));
    // Verify Vehicle root exposes the 5 OEM-aligned groups (28 keys total) and System top
    // absorbs the 3 OEM regional/cluster items (Distance Units, Temperature Units, Sync Avg Fuel & Trip A)
    let vehicle_rows: Vec<&str> = eng.settings_cats()[1]
        .rows
        .iter()
        .map(|r| r.label_str())
        .collect();
    assert_eq!(
        vehicle_rows,
        vec![
            "Active Driving Display",
            "Safety",
            "Door Locks",
            "Lighting",
            "Turn Signals & Wipers",
        ]
    );
    assert!(eng.is_vehicle_group_mode());
    let total_grouped: usize = VehicleSettingsGroup::ALL
        .iter()
        .map(|&g| eng.vehicle_group_rows(g).len())
        .sum();
    assert_eq!(total_grouped, 28);
    let sys_idx = eng.category_index(SettingCategoryId::System).unwrap();
    let sys_top: Vec<&str> = eng.settings_cats()[sys_idx]
        .rows
        .iter()
        .take(3)
        .map(|r| r.label_str())
        .collect();
    assert_eq!(
        sys_top,
        vec![
            "Distance Units",
            "Temperature Units",
            "Sync Avg Fuel & Trip A",
        ]
    );
    assert_eq!(total_grouped + 3, VEHICLE_BCM_COUNT);
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Fade))
                .unwrap()
        )
        .as_str(),
        "F2"
    );
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::Balance))
                .unwrap()
        )
        .as_str(),
        "L3"
    );
    assert_eq!(
        format_slider_row(
            eng.find_setting_row(SettingRowId::AudioEq(AudioEqParam::SpeedVolume))
                .unwrap()
        )
        .as_str(),
        "4"
    );

    // 4. Semantic actions: mutating Nav Ducking (now row 7 in Audio!) still emits canonical
    //    (CAT_AUDIO, AUDIO_ROW_NAV_DUCKING); mutating Bass emits SetAudioEq; mutating Walk-Away Lock
    //    & Auto Relock inside Door Locks group + Distance Units in System emits SetVehicleSetting!
    let _ = eng.drain_actions().count();
    eng.set_setting_slider(0, 0, 4); // Audio row 0 = Bass -> +4
    eng.set_setting_cycle(0, 7, 2); // Audio row 7 = Nav Ducking -> Strong (2)
    let walk_away_row = eng
        .vehicle_group_rows(VehicleSettingsGroup::DoorLocks)
        .iter()
        .position(|r| r.id == SettingRowId::VehicleSetting(VehicleSettingKey::WalkAwayLock))
        .unwrap();
    let auto_relock_row = eng
        .vehicle_group_rows(VehicleSettingsGroup::DoorLocks)
        .iter()
        .position(|r| r.id == SettingRowId::VehicleSetting(VehicleSettingKey::AutoRelockTimeSec))
        .unwrap();
    eng.set_row_toggle_in(
        super::settings::SettingsRowTarget::VehicleGroup(VehicleSettingsGroup::DoorLocks),
        walk_away_row,
        false,
    );
    eng.set_row_cycle_in(
        super::settings::SettingsRowTarget::VehicleGroup(VehicleSettingsGroup::DoorLocks),
        auto_relock_row,
        2,
    ); // Auto Relock -> 90s
    eng.set_setting_cycle(sys_idx, 0, 0); // System row 0 = Distance Units -> km (false)
    let actions: Vec<KodoAction> = eng.drain_actions().collect();
    assert!(actions.contains(&KodoAction::SetAudioEq {
        param: AudioEqParam::Bass,
        value: 4,
    }));
    assert!(actions.contains(&KodoAction::SettingChanged {
        cat_idx: CAT_AUDIO,
        row_idx: AUDIO_ROW_NAV_DUCKING,
        value: 2,
    }));
    assert!(actions.contains(&KodoAction::SetVehicleSetting {
        key: VehicleSettingKey::WalkAwayLock,
        value: KodoSettingValue::Bool(false),
    }));
    assert!(actions.contains(&KodoAction::SetVehicleSetting {
        key: VehicleSettingKey::AutoRelockTimeSec,
        value: KodoSettingValue::Int(90),
    }));
    assert!(actions.contains(&KodoAction::SetVehicleSetting {
        key: VehicleSettingKey::DistanceUnitMiles,
        value: KodoSettingValue::Bool(false),
    }));

    // 5. Silent canonical hydration STILL hits Display -> Night Trim even when Display is at index 2!
    eng.set_setting_slider_silent(CAT_DISPLAY, DISPLAY_ROW_NIGHT_TRIM, -2);
    assert!(matches!(
        eng.find_setting_row(SettingRowId::DisplayNightTrim)
            .map(|r| r.kind),
        Some(SettingKind::Slider { val: -2, .. })
    ));

    // 6. FMVSS 111: 0 ms hardware Reverse preempts 5-tab Vehicle Settings and restores cleanly!
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
        t + 0.12,
    );
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t + 0.12);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.02);
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert_eq!(eng.frame().set_cat_idx, 1); // Vehicle tab restored!
}

#[test]
fn issue_43_cold_boot_frame0_black_reveal_early_input_and_reverse_t0_snap() {
    // 1. Frame 0 armed: wake stays strictly 0.0 across step() so pure-#000000 fast-path holds
    let mut eng = KodoEngine::new_live();
    eng.arm_cold_boot_reveal();
    assert!(eng.is_cold_boot_reveal_armed());
    assert!(eng.frame().awake);
    assert_eq!(eng.frame().wake, 0.0);
    assert_eq!(eng.frame().wake_text, 0.0);
    let mut t = step_frames(&mut eng, 5, 1.0 / 60.0, 0.0);
    assert_eq!(
        eng.frame().wake,
        0.0,
        "armed cold boot must hold wake=0.0 until released"
    );
    assert_eq!(eng.frame().wake_text, 0.0);

    // 2. begin_cold_boot_reveal(): cohesive 520 ms 4-stage First Breath (zero overshoot)
    eng.begin_cold_boot_reveal();
    assert!(!eng.is_cold_boot_reveal_armed());
    let mut max_wake = 0.0f32;
    let mut wake_at_520ms = 0.0f32;
    for i in 1..=36 {
        t += 1.0 / 60.0;
        eng.step(1.0 / 60.0, t);
        let w = eng.frame().wake;
        max_wake = max_wake.max(w);
        if i == 32 {
            // 32 / 60s = 533 ms (>= 520 ms 4-stage reveal)
            wake_at_520ms = w;
        }
    }
    assert!(
        wake_at_520ms >= 0.999,
        "First Breath 4-stage reveal should reach 1.0 by 520 ms: got {wake_at_520ms}"
    );
    assert!(
        max_wake <= 1.001,
        "First Breath reveal must have zero overshoot: max={max_wake}"
    );

    // 3. Early interactive input during armed cold boot is NEVER swallowed & marks user navigation
    let mut early = KodoEngine::new_live();
    early.arm_cold_boot_reveal();
    early.handle_input(KodoInput::CommanderRotate(1), 0.02);
    assert!(!early.is_cold_boot_reveal_armed());
    assert_eq!(early.frame().home_idx, HOME_STOP_FM);
    // Subsequent First-IDR CarPlay attach MUST NOT hijack because user already navigated!
    early.handle_input(KodoInput::CarPlayConnected(true), 0.04);
    assert_eq!(early.frame().screen, Screen::Home);
    assert_eq!(early.frame().home_idx, HOME_STOP_FM);

    // 4. FMVSS 111 Reverse at t=0 (and mid-reveal) snaps wake=1.0 & rev_w=1.0 at 0 ms!
    let mut rev_t0 = KodoEngine::new_live();
    rev_t0.arm_cold_boot_reveal();
    assert_eq!(rev_t0.frame().wake, 0.0);
    rev_t0.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.01);
    assert!(!rev_t0.is_cold_boot_reveal_armed());
    assert_eq!(rev_t0.frame().screen, Screen::Reverse);
    assert_eq!(rev_t0.frame().rev_w, 1.0);
    assert_eq!(rev_t0.frame().wake, 1.0);
    assert_eq!(rev_t0.frame().wake_text, 1.0);

    // arm_cold_boot_reveal() is a strict no-op while hardware Reverse is engaged!
    rev_t0.arm_cold_boot_reveal();
    assert!(!rev_t0.is_cold_boot_reveal_armed());
    assert_eq!(rev_t0.frame().wake, 1.0);
    assert_eq!(rev_t0.frame().rev_w, 1.0);

    // Mid-reveal Reverse snap (e.g. wake=0.35 -> instant 1.0)
    let mut rev_mid = KodoEngine::new_live();
    rev_mid.arm_cold_boot_reveal();
    rev_mid.begin_cold_boot_reveal();
    let tm = step_frames(&mut rev_mid, 5, 1.0 / 60.0, 0.0);
    assert!(rev_mid.frame().wake > 0.05 && rev_mid.frame().wake < 0.85);
    rev_mid.handle_input(KodoInput::ReverseChanged { engaged: true }, tm);
    assert_eq!(rev_mid.frame().wake, 1.0);
    assert_eq!(rev_mid.frame().rev_w, 1.0);
}

#[test]
fn issue_43_first_idr_carplay_attach_mid_reveal_non_hijack_and_cross_interrupts() {
    // 1. Pre-IDR Stage 1 (paired phone, carplay_live=false): Connecting status, cp_bg_vis==0.0, stays Home
    let mut eng = KodoEngine::new_live();
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, true)]);
    eng.arm_cold_boot_reveal();
    eng.begin_cold_boot_reveal();
    let mut t = step_frames(&mut eng, 5, 1.0 / 60.0, 0.0);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().carplay_status, CarPlayLinkStatus::Connecting);
    assert!(!eng.frame().carplay_live);
    assert_eq!(eng.frame().cp_bg_vis, 0.0);

    // 2. Mid-reveal First IDR bound -> overlaps wake->1.0 & unified cp_w/cp_unblur->1.0 cleanly into Screen::CarPlay!
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.frame().carplay_live);
    let mut max_cp = 0.0f32;
    let mut cp_at_267ms = 0.0f32;
    for i in 1..=35 {
        t += 1.0 / 60.0;
        eng.step(1.0 / 60.0, t);
        max_cp = max_cp.max(eng.frame().cp_w);
        if i == 16 {
            cp_at_267ms = eng.frame().cp_w;
        }
    }
    assert!(
        cp_at_267ms >= 0.90,
        "CarPlay rack-focus should be >=90% by ~267ms: got {cp_at_267ms}"
    );
    assert!(
        max_cp <= 1.001,
        "CarPlay rack-focus must be critically damped: max={max_cp}"
    );
    assert!(eng.frame().wake >= 0.99);
    assert!(eng.frame().cp_w >= 0.99);

    // 3. Cross-interrupt matrix: SSP Confirm + Reverse 0ms + Sleep inhibit + CarPlay disconnect
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t);
    eng.handle_input(
        KodoInput::SspConfirmRequest {
            device_name: StackStr::from_str_trunc("Guest iPhone"),
            passkey: 482_913,
        },
        t + 0.02,
    );
    t = step_frames(&mut eng, 10, 1.0 / 60.0, t + 0.02);
    assert!(eng.frame().confirm_active.is_some());
    // HardKey::Right moves focus inside Confirm Overlay (does NOT rotate underlying Home!)
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t);
    assert!(eng.frame().confirm_focus_right);
    assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);

    // Reverse preempts Confirm Overlay at 0ms AND inhibits sleep!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.01);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    assert_eq!(eng.frame().confirm_w, 0.0);
    assert!(eng.frame().confirm_active.is_none());
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t + 0.02);
    assert!(
        eng.frame().awake,
        "FMVSS 111 must inhibit sleep during Reverse"
    );
    // Cancel pending sleep, exit Reverse, then disconnect CarPlay while on CarPlay
    eng.handle_input(KodoInput::WakeSleep { awake: true }, t + 0.03);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.04);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t + 0.05);
    eng.handle_input(KodoInput::CarPlayConnected(false), t + 0.06);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, HOME_STOP_CARPLAY);
    assert!(!eng.frame().carplay_live);
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t + 0.06);
    assert!(
        eng.frame().cp_bg_vis < 0.02,
        "cp_bg_vis must decay to 0 on CarPlay disconnect"
    );
    let _ = t;
}

#[test]
fn issue_55_first_boot_usb_notice_storage_and_optional_sd_maps() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 40, 1.0 / 60.0, 0.0);

    // 1. Zero-SD Direct-IBC first boot with installer USB still plugged in:
    //    sticky notice visible, Storage == "Internal · Persistent", optional SD absent,
    //    and passive USB Key auto-popup MUST be suppressed while first-boot notice is active!
    let boot1 = SystemLifecycleUiState {
        storage_mode: StorageMode::InternalPersistent,
        sd_card_present: false,
        direct_ibc_installed: true,
        live_usb_try: false,
        first_boot_usb_notice: true,
        vehicle_parked: true,
        speed_kph_x10: 0,
        interlock_block: None,
        usb_key: Some(VerifiedUsbKeyUi::new(UsbKeyKind::Reinstall, "v2.0", true)),
        op_state: LifecycleOpState::Idle,
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(boot1), t);
    assert!(eng.frame().first_boot_notice_visible);
    assert!(!eng.frame().lifecycle.sd_card_present);
    assert!(
        eng.frame().confirm_active.is_none(),
        "UsbKeyPrompt MUST stay silent during Boot #1 first-boot notice"
    );
    assert_eq!(
        eng.find_setting_row(SettingRowId::SystemStorage)
            .map(|r| match r.kind {
                SettingKind::Info { val } => val,
                _ => panic!("Storage row must be Info"),
            }),
        Some(RowText::from_dynamic("Internal · Persistent"))
    );

    // 2. Notice hides cleanly while Volume, Confirm, CarPlay, or Reverse is active
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 25,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        t + 0.02,
    );
    t = step_frames(&mut eng, 6, 1.0 / 60.0, t + 0.02);
    assert!(eng.frame().vol_alpha >= 0.05);
    assert!(!eng.frame().first_boot_notice_visible);
    t = step_frames(&mut eng, 160, 1.0 / 60.0, t);
    assert!(eng.frame().vol_alpha < 0.05);
    assert!(eng.frame().first_boot_notice_visible);

    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert!(!eng.frame().first_boot_notice_visible);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.02);
    assert!(eng.frame().first_boot_notice_visible);

    // 3. USB unplug clears notice at 0 ms; optional SD hot-plug flips storage + sd_card_present live
    let unplugged_with_sd = SystemLifecycleUiState {
        storage_mode: StorageMode::SdCardGlData,
        sd_card_present: true,
        first_boot_usb_notice: false,
        usb_key: None,
        ..boot1
    };
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(unplugged_with_sd),
        t + 0.04,
    );
    assert!(!eng.frame().first_boot_notice_visible);
    assert!(eng.frame().lifecycle.sd_card_present);
    assert_eq!(
        eng.find_setting_row(SettingRowId::SystemStorage)
            .map(|r| match r.kind {
                SettingKind::Info { val } => val,
                _ => panic!("Storage row must be Info"),
            }),
        Some(RowText::from_dynamic("SD Card · GL_DATA"))
    );

    // 4. Explicit dismissal clears sticky flag and emits DismissFirstBootNotice
    eng.handle_input(KodoInput::SystemLifecycleUpdated(boot1), t + 0.06);
    assert!(eng.frame().first_boot_notice_visible);
    let _ = eng.drain_actions().count();
    eng.dismiss_first_boot_notice();
    assert!(!eng.frame().first_boot_notice_visible);
    let actions: Vec<KodoAction> = eng.drain_actions().collect();
    assert!(actions.contains(&KodoAction::DismissFirstBootNotice));
}

#[test]
fn issue_55_system_row_order_capability_gates_and_moving_park_required_guard() {
    let mut eng = KodoEngine::new_live();
    let t = step_frames(&mut eng, 30, 1.0 / 60.0, 0.0);

    // 1. Installed / SD boot without USB Key: unified 5-row order starting with "Boot Options…"
    let sd_only = SystemLifecycleUiState {
        storage_mode: StorageMode::SdCardGlData,
        sd_card_present: true,
        direct_ibc_installed: false,
        ..SystemLifecycleUiState::default()
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(sd_only), t);
    let sys_idx = eng.category_index(SettingCategoryId::System).unwrap();
    let sd_ids: Vec<SettingRowId> = eng.settings_cats()[sys_idx]
        .rows
        .iter()
        .map(|r| r.id)
        .collect();
    assert_eq!(
        sd_ids,
        vec![
            SettingRowId::SystemStorage,
            SettingRowId::SystemOsVersion,
            SettingRowId::SystemVipLink,
            SettingRowId::SystemBootOptions,
        ]
    );
    assert_eq!(
        eng.settings_cats()[sys_idx]
            .rows
            .last()
            .unwrap()
            .label_str(),
        "Boot Options…"
    );

    // 2. Direct-IBC + verified Update USB Key + Bose VBS_AM verified -> exact 7-row capability order
    //    (single unified "Boot Options…" row at the bottom; no duplicate Reboot/Restore rows!)
    let mut veh = KodoVehicleState {
        bose_amp_present: true,
        ..KodoVehicleState::default()
    };
    veh.eq_verified[0] = true;
    eng.apply_vehicle_capabilities(veh);

    let direct_update = SystemLifecycleUiState {
        storage_mode: StorageMode::InternalPersistent,
        sd_card_present: false,
        direct_ibc_installed: true,
        vehicle_parked: true,
        speed_kph_x10: 0,
        usb_key: Some(VerifiedUsbKeyUi::new(UsbKeyKind::Update, "v2.1", false)),
        ..SystemLifecycleUiState::default()
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(direct_update), t + 0.02);
    let sys_idx = eng.category_index(SettingCategoryId::System).unwrap();
    let rows = &eng.settings_cats()[sys_idx].rows;
    let ids: Vec<SettingRowId> = rows.iter().map(|r| r.id).collect();
    assert_eq!(
        ids,
        vec![
            SettingRowId::SystemUsbKey,
            SettingRowId::SystemAmplifier,
            SettingRowId::SystemStorage,
            SettingRowId::SystemOsVersion,
            SettingRowId::SystemVipLink,
            SettingRowId::SystemBootOptions,
        ]
    );
    assert_eq!(rows[0].label_str(), "Update Greenlight");
    assert!(matches!(
        rows[0].kind,
        SettingKind::Action { hint, .. } if hint.as_str() == "v2.1 · USB  ›"
    ));
    assert_eq!(rows.last().unwrap().label_str(), "Boot Options…");
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemUsbKey),
        None
    );

    // Reinstall USB Key label check
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            usb_key: Some(VerifiedUsbKeyUi::new(UsbKeyKind::Reinstall, "v2.0", false)),
            ..direct_update
        }),
        t + 0.04,
    );
    let usb_row = eng.find_setting_row(SettingRowId::SystemUsbKey).unwrap();
    assert_eq!(usb_row.label_str(), "Reinstall from USB");

    // 3. Moving vehicle guard: rows stay visible (never disappear mid-drive!) with "Park Required",
    //    tapping/pushing opens ZERO confirm overlay and shows exact 3.0 s bottom notice!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t + 0.05);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::System),
        t + 0.06,
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: false,
            speed_kph_x10: 420,
            ..direct_update
        }),
        t + 0.07,
    );
    assert!(
        eng.find_setting_row(SettingRowId::SystemBootOptions)
            .is_some()
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        Some("Park Required")
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemUsbKey),
        Some("Park Required")
    );

    // Push Boot Options row while moving (bottom row 5: UsbKey, Amp, Storage, OS, VIP, Boot Options…) -> ZERO action + notice
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.08); // Rail -> Pane row 0 (UsbKey)
    eng.handle_input(KodoInput::CommanderRotate(5), t + 0.09);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.10);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.frame().status_notice.as_str(),
        "Shift to Park for Boot Options"
    );

    // Push USB Update row while moving (back to row 0) -> ZERO confirm overlay + "Shift to Park to Update"
    eng.handle_input(KodoInput::CommanderRotate(-5), t + 0.11);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.12);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.frame().status_notice.as_str(),
        "Shift to Park to Update"
    );

    // 4. Typed interlock badges: LowBattery blocks USB Update but allows Boot Options (no eMMC write!),
    //    BackupUnverified leaves both unlocked, AccOff & Busy block both!
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            interlock_block: Some(InterlockBlockReason::LowBattery),
            ..direct_update
        }),
        t + 0.14,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemUsbKey),
        Some("Low Battery")
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            interlock_block: Some(InterlockBlockReason::BackupUnverified),
            ..direct_update
        }),
        t + 0.16,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemUsbKey),
        None,
        "BackupUnverified never blocks Boot Options or USB Update!"
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            interlock_block: Some(InterlockBlockReason::AccOff),
            ..direct_update
        }),
        t + 0.18,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        Some("Ignition Required")
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            interlock_block: Some(InterlockBlockReason::Busy),
            ..direct_update
        }),
        t + 0.19,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        Some("Busy")
    );

    // 5. Restores immediately to full interactive state when parked & clear
    eng.handle_input(KodoInput::SystemLifecycleUpdated(direct_update), t + 0.20);
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemUsbKey),
        None
    );
}

#[test]
fn boot_options_direct_handoff_commander_touch_and_interlock_safety() {
    let mut eng = KodoEngine::new_live();
    let parked_ibc = SystemLifecycleUiState {
        storage_mode: StorageMode::InternalPersistent,
        sd_card_present: false,
        direct_ibc_installed: true,
        vehicle_parked: true,
        speed_kph_x10: 0,
        ..SystemLifecycleUiState::default()
    };
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);
    eng.handle_input(KodoInput::SystemLifecycleUpdated(parked_ibc), t);
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::System),
        t,
    );
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);

    // Enter Pane and scroll to bottom row ("Boot Options…")
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    eng.handle_input(KodoInput::CommanderRotate(4), t + 0.01);
    t = step_frames(&mut eng, 25, 1.0 / 60.0, t + 0.01);
    assert_eq!(eng.frame().set_row_idx, SYSTEM_ROW_BOOT_OPTIONS);

    // 1. Commander Push on Boot Options… hands off directly to standalone `mzd-boot`
    //    (ZERO double-confirm modal in Kodo, ZERO local InProgress wedge!).
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.02);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
    assert!(
        eng.frame().status_notice.is_empty(),
        "BootOptions happy path must not flash transient Opening notice: {:?}",
        eng.frame().status_notice.as_str()
    );
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestEnterBootMenu]
    );

    // 2. Touch tap on Boot Options… row (bottom row -> settled screen Y) also hands off directly!
    let boot_row_y = SET_ROW_TOP + (SYSTEM_ROW_BOOT_OPTIONS as f32) * SET_ROW_PITCH
        - eng.frame().set_scroll_meta[0];
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: boot_row_y,
        },
        t + 0.10,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: boot_row_y,
        },
        t + 0.14,
    );
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestEnterBootMenu]
    );

    // 3. Moving vehicle / AccOff / Busy block Boot Options fail-closed!
    for (state, expected_notice) in [
        (
            SystemLifecycleUiState {
                vehicle_parked: false,
                speed_kph_x10: 150,
                ..parked_ibc
            },
            "Shift to Park for Boot Options",
        ),
        (
            SystemLifecycleUiState {
                interlock_block: Some(InterlockBlockReason::AccOff),
                ..parked_ibc
            },
            "Turn ignition ON to continue",
        ),
        (
            SystemLifecycleUiState {
                interlock_block: Some(InterlockBlockReason::Busy),
                ..parked_ibc
            },
            "Operation already in progress",
        ),
    ] {
        eng.handle_input(KodoInput::SystemLifecycleUpdated(state), t + 0.20);
        let _ = eng.drain_actions().count();
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.22);
        assert!(eng.frame().confirm_active.is_none());
        assert_eq!(eng.drain_actions().count(), 0);
        assert_eq!(eng.frame().status_notice.as_str(), expected_notice);
    }

    // LowBattery & BackupUnverified still permit entering standalone `mzd-boot` (no eMMC write).
    for reason in [
        InterlockBlockReason::LowBattery,
        InterlockBlockReason::BackupUnverified,
    ] {
        eng.handle_input(
            KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
                interlock_block: Some(reason),
                ..parked_ibc
            }),
            t + 0.25,
        );
        let _ = eng.drain_actions().count();
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.27);
        assert_eq!(
            eng.drain_actions().collect::<Vec<_>>(),
            vec![KodoAction::RequestEnterBootMenu]
        );
    }

    // 4. Reverse gear blocks Settings Boot Options unconditionally at 0 ms!
    eng.handle_input(KodoInput::SystemLifecycleUpdated(parked_ibc), t + 0.30);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.32);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.34);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.drain_actions().count(), 0);
    let _ = t;
}

#[test]
fn issue_55_step3_lifecycle_op_gating_and_reverse_preemption() {
    let mut eng = KodoEngine::new_live();
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. InProgress blocks all Commander/HardKey/Touch navigation EXCEPT 0 ms Reverse!
    let in_prog = SystemLifecycleUiState {
        storage_mode: StorageMode::InternalPersistent,
        direct_ibc_installed: true,
        op_state: LifecycleOpState::InProgress {
            op: LifecycleOpKind::Uninstall,
            progress_pct: Some(45),
        },
        ..SystemLifecycleUiState::default()
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(in_prog), t);
    assert_eq!(eng.frame().lifecycle_op_visible, in_prog.op_state);
    let _ = eng.drain_actions().count();
    for input in [
        KodoInput::CommanderRotate(1),
        KodoInput::KeyPress(HardKey::CommanderPush),
        KodoInput::KeyPress(HardKey::Back),
        KodoInput::KeyPress(HardKey::Home),
        KodoInput::KeyPress(HardKey::Nav),
        KodoInput::KeyPress(HardKey::Music),
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 388.0,
        },
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 388.0,
        },
    ] {
        eng.handle_input(input, t + 0.02);
    }
    assert_eq!(eng.frame().lifecycle_op_visible, in_prog.op_state);
    assert_eq!(eng.drain_actions().count(), 0);

    // FMVSS 111 Reverse preempts Step-3 at 0 ms and restores it on Reverse release!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.04);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    assert_eq!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.06);
    assert_eq!(eng.frame().lifecycle_op_visible, in_prog.op_state);

    // 2. Failed screen dismisses cleanly via [Done] (Touch or CommanderPush/Back) -> DismissLifecycleFailure!
    let failed = SystemLifecycleUiState {
        op_state: LifecycleOpState::Failed {
            op: LifecycleOpKind::Uninstall,
            reason: Some(InterlockBlockReason::VehicleMoving),
            detail: StackStr::new(),
        },
        ..in_prog
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(failed), t + 0.08);
    assert_eq!(eng.frame().lifecycle_op_visible, failed.op_state);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 388.0,
        },
        t + 0.10,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 388.0,
        },
        t + 0.11,
    );
    assert_eq!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
    let actions: Vec<KodoAction> = eng.drain_actions().collect();
    assert!(actions.contains(&KodoAction::DismissLifecycleFailure));
}

#[test]
fn issue_55_zero_driving_hijack_passive_usb_key_prompt_and_zero_alloc() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);
    let usb_update = VerifiedUsbKeyUi::new(UsbKeyKind::Update, "v2.1", true);
    let usb_reinstall = VerifiedUsbKeyUi::new(UsbKeyKind::Reinstall, "v2.0", true);

    // 1. 100% SILENT while driving (speed > 0 / unparked)
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: false,
            speed_kph_x10: 500,
            usb_key: Some(usb_update),
            ..SystemLifecycleUiState::default()
        }),
        t,
    );
    assert!(eng.frame().confirm_active.is_none());
    assert!(eng.find_setting_row(SettingRowId::SystemUsbKey).is_some());

    // Unplug so next insertion is fresh
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState::default()),
        t + 0.02,
    );

    // 2. 100% SILENT inside active CarPlay even while parked!
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t + 0.03);
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.04);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: true,
            usb_key: Some(usb_update),
            ..SystemLifecycleUiState::default()
        }),
        t + 0.06,
    );
    assert!(eng.frame().confirm_active.is_none());

    // Return to Home, unplug, then insert fresh Update USB Key while parked -> opens calm prompt!
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), t + 0.08);
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState::default()),
        t + 0.10,
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: true,
            usb_key: Some(usb_update),
            ..SystemLifecycleUiState::default()
        }),
        t + 0.12,
    );
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbKeyPrompt {
            kind: UsbKeyKind::Update,
            version: StackStr::from_str_trunc("v2.1"),
        })
    );
    assert!(
        !eng.frame().confirm_focus_right,
        "USB prompt MUST default LEFT (Not Now)"
    );

    // Auto-dismiss at 0 ms when vehicle starts moving!
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: false,
            speed_kph_x10: 80,
            usb_key: Some(usb_update),
            ..SystemLifecycleUiState::default()
        }),
        t + 0.14,
    );
    assert!(eng.frame().confirm_active.is_none());

    // Unplug & re-insert Reinstall USB Key parked on Home -> [Dismiss] · System -> jumps to System tab!
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState::default()),
        t + 0.16,
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            direct_ibc_installed: true,
            vehicle_parked: true,
            usb_key: Some(usb_reinstall),
            ..SystemLifecycleUiState::default()
        }),
        t + 0.18,
    );
    assert!(matches!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbKeyPrompt {
            kind: UsbKeyKind::Reinstall,
            ..
        })
    ));
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.20);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.22);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert_eq!(
        eng.settings_cats()[eng.frame().set_cat_idx].id,
        SettingCategoryId::System
    );

    // Auto-dismiss at 0 ms on USB unplug and Reverse; Update right-confirm emits RequestUsbUpdate!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.24);
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState::default()),
        t + 0.26,
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: true,
            usb_key: Some(usb_update),
            ..SystemLifecycleUiState::default()
        }),
        t + 0.28,
    );
    assert!(eng.frame().confirm_active.is_some());
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState::default()),
        t + 0.30,
    );
    assert!(eng.frame().confirm_active.is_none());

    // Confirm Update -> emits RequestUsbUpdate + enters Step-3 InProgress { UsbUpdate }
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            vehicle_parked: true,
            usb_key: Some(usb_update),
            ..SystemLifecycleUiState::default()
        }),
        t + 0.32,
    );
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.34);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.36);
    let actions: Vec<KodoAction> = eng.drain_actions().collect();
    assert!(actions.contains(&KodoAction::RequestUsbUpdate));
    assert_eq!(
        eng.frame().lifecycle_op_visible,
        LifecycleOpState::InProgress {
            op: LifecycleOpKind::UsbUpdate,
            progress_pct: None,
        }
    );

    // Zero-alloc step() check while stepping lifecycle states
    t = step_frames(&mut eng, 60, 1.0 / 60.0, t + 0.36);
    assert_eq!(
        eng.frame().lifecycle_op_visible,
        LifecycleOpState::InProgress {
            op: LifecycleOpKind::UsbUpdate,
            progress_pct: None,
        }
    );
    let _ = t;
}

#[test]
fn issue_55_reboot_to_stock_interlocks_fail_closed_and_hold_lift_on_failed() {
    let mut eng = KodoEngine::new_live();
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. P2-2: fail_closed() constructor blocks BootOptions, RebootToStock, and UsbUpdate until live Park
    let fc = SystemLifecycleUiState {
        direct_ibc_installed: true,
        usb_key: Some(VerifiedUsbKeyUi::new(UsbKeyKind::Update, "v2.1", false)),
        ..SystemLifecycleUiState::fail_closed()
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(fc), t);
    assert!(!eng.system_lifecycle().vehicle_parked);
    assert_eq!(
        eng.system_lifecycle().interlock_block,
        Some(InterlockBlockReason::VipTelemetryStale)
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        Some("Park Required")
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
        Some("Park Required")
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemUsbKey),
        Some("Park Required")
    );

    // 2. P1-1: Moving vehicle blocks Exit Try Mode (RebootToStock) across badge, activation, and 0 ms mid-confirm abort!
    let parked_try = SystemLifecycleUiState {
        storage_mode: StorageMode::LiveUsbPersistent,
        sd_card_present: false,
        direct_ibc_installed: true,
        live_usb_try: true,
        vehicle_parked: true,
        speed_kph_x10: 0,
        ..SystemLifecycleUiState::default()
    };
    let moving_try = SystemLifecycleUiState {
        vehicle_parked: false,
        speed_kph_x10: 420,
        ..parked_try
    };
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::System),
        t,
    );
    eng.handle_input(KodoInput::SystemLifecycleUpdated(moving_try), t);
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
        Some("Park Required")
    );
    // Navigate to Return to Mazda Connect (bottom row when live_usb_try) & push while moving -> ZERO overlay!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.02); // Rail -> Pane
    eng.handle_input(KodoInput::CommanderRotate(4), t + 0.03); // bottom row = Return to Mazda Connect
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.frame().status_notice.as_str(),
        "Shift to Park to Reboot"
    );

    // LowBattery allows one-shot RebootToStock & BootOptions (no flash write), while BackupUnverified blocks
    // Direct-IBC RebootToStock (and allows non-Direct-IBC RebootToStock & BootOptions).
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            interlock_block: Some(InterlockBlockReason::LowBattery),
            ..parked_try
        }),
        t + 0.06,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemBootOptions),
        None
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            interlock_block: Some(InterlockBlockReason::BackupUnverified),
            ..parked_try
        }),
        t + 0.08,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
        Some("Backup Missing")
    );
    eng.handle_input(
        KodoInput::SystemLifecycleUpdated(SystemLifecycleUiState {
            direct_ibc_installed: false,
            interlock_block: Some(InterlockBlockReason::BackupUnverified),
            ..parked_try
        }),
        t + 0.09,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
        None
    );

    // Park & open RebootToStock confirm -> vehicle starts moving mid-confirm -> 0 ms auto-dismiss!
    eng.handle_input(KodoInput::SystemLifecycleUpdated(parked_try), t + 0.10);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.12);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::RebootToStock));
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::SystemLifecycleUpdated(moving_try), t + 0.14);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.frame().status_notice.as_str(),
        "Shift to Park to Reboot"
    );
    assert_eq!(eng.drain_actions().count(), 0);

    // 3. P2-1: Finger lifted right after a lifecycle op transitions to Failed while pressed MUST NOT
    //    accidentally dismiss the fail-closed error screen before the driver reads it!
    eng.handle_input(KodoInput::SystemLifecycleUpdated(parked_try), t + 0.16);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 388.0,
        },
        t + 0.18,
    );
    let failed_state = SystemLifecycleUiState {
        op_state: LifecycleOpState::Failed {
            op: LifecycleOpKind::Uninstall,
            reason: Some(InterlockBlockReason::LowBattery),
            detail: StackStr::new(),
        },
        ..parked_try
    };
    eng.handle_input(KodoInput::SystemLifecycleUpdated(failed_state), t + 0.20);
    let _ = eng.drain_actions().count();
    // Driver lifts the already-pressed finger -> Failed screen MUST remain visible!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 388.0,
        },
        t + 0.22,
    );
    assert_eq!(
        eng.frame().lifecycle_op_visible,
        failed_state.op_state,
        "lifting pre-existing touch must NOT dismiss immediate Failed error screen!"
    );
    assert_eq!(eng.drain_actions().count(), 0);

    // A fresh tap on [Done] (y>=330) dismisses Failed cleanly!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 388.0,
        },
        t + 0.20,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 388.0,
        },
        t + 0.25,
    );
    assert_eq!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::DismissLifecycleFailure)
    );
}

#[test]
fn drive3_reverse_camera_warmup_suppresses_error_and_fades_in_150ms() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // (a) Shift into Reverse while ADV7182 is warming up (IN_LOCK == 0):
    //     instant 0 ms cut to Screen::Reverse on pure #000000 obsidian with error banner SUPPRESSED!
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        t,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(
        eng.frame().rev_w,
        0.0,
        "Drive #8: keep outgoing view crisp during ADV7182 warmup while FMVSS 111 locks Screen::Reverse at 0 ms"
    );
    assert!(!eng.frame().camera_signal_live);
    assert!(eng.frame().camera_warming_up);
    assert!(
        !eng.frame().reverse_signal_unavailable,
        "must suppress 'Camera Signal Unavailable' during <= 1.5 s OEM camera warm-up"
    );
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    // Hold warm-up across ~350 ms OEM camera power-up with repeated 60 Hz polling inputs
    for _ in 0..21 {
        t += 1.0 / 60.0;
        eng.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: false,
                warming_up: true,
            },
            t,
        );
        eng.step(1.0 / 60.0, t);
        assert!(eng.frame().camera_warming_up);
        assert!(!eng.frame().reverse_signal_unavailable);
        assert_eq!(eng.frame().reverse_video_alpha, 0.0);
    }

    // (b) ADV7182 locks (IN_LOCK == 1): smoothly ramp reverse_video_alpha 0.0 -> 1.0 over 200 ms
    //     using cubic ease-out 1 - (1 - t)^3 (zero harsh pop, unaffected by 60 Hz repeated ticks!).
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t,
    );
    assert_eq!(eng.frame().rev_w, 1.0);
    assert!(eng.frame().camera_signal_live);
    assert!(!eng.frame().camera_warming_up);
    assert!(!eng.frame().reverse_signal_unavailable);
    assert_eq!(
        eng.frame().reverse_video_alpha,
        0.0,
        "first instant of lock starts fade cleanly at 0.0 (no harsh pop)"
    );

    let mut prev_alpha = 0.0f32;
    let mut mid_alpha = 0.0f32;
    for i in 1..=12 {
        t += 1.0 / 60.0;
        eng.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: true,
                warming_up: false,
            },
            t,
        );
        eng.step(1.0 / 60.0, t);
        let a = eng.frame().reverse_video_alpha;
        assert!(
            a > prev_alpha,
            "fade-in alpha must be strictly increasing at step {i}: prev={prev_alpha}, cur={a}"
        );
        if i == 3 {
            // 50 ms / 200 ms -> t = 0.25 -> 1 - 0.75^3 = 0.578125
            mid_alpha = a;
        }
        prev_alpha = a;
    }
    assert!(
        (mid_alpha - (1.0 - 0.75_f32.powi(3))).abs() < 0.03,
        "50 ms cubic ease-out over 200 ms should be ~0.578, got {mid_alpha}"
    );
    assert!(
        (eng.frame().reverse_video_alpha - 1.0).abs() < 1e-4,
        "alpha must reach 1.0 by 200 ms (12 frames), got {}",
        eng.frame().reverse_video_alpha
    );
}

#[test]
fn drive3_reverse_camera_warmup_timeout_and_dead_capture_fail_safe() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // (c) Warm-up that never locks (> 1.5 s) MUST trip FMVSS 111 fail-safe even under 60 Hz polls!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        t,
    );
    // At 1.45 s (87 frames): still within 1.5 s grace window
    for _ in 0..87 {
        t += 1.0 / 60.0;
        eng.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: false,
                warming_up: true,
            },
            t,
        );
        eng.step(1.0 / 60.0, t);
    }
    assert!(eng.frame().camera_warming_up);
    assert!(!eng.frame().reverse_signal_unavailable);

    // Cross 1.50 s -> fail-safe triggers "Camera Signal Unavailable"!
    for _ in 0..5 {
        t += 1.0 / 60.0;
        eng.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: false,
                warming_up: true,
            },
            t,
        );
        eng.step(1.0 / 60.0, t);
    }
    assert!(!eng.frame().camera_warming_up);
    assert!(
        eng.frame().reverse_signal_unavailable,
        "unlocked warm-up > 1.5 s must fall back to 'Camera Signal Unavailable'"
    );
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    // Dead / absent capture process (warming_up=false, locked=false) triggers error immediately at t=0!
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.02);
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: false,
        },
        t + 0.04,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.06);
    assert!(!eng.frame().camera_warming_up);
    assert!(
        eng.frame().reverse_signal_unavailable,
        "dead/absent capture process must immediately show 'Camera Signal Unavailable'"
    );
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    // Mid-Reverse signal drop (locked -> dead) immediately blacks out & shows unavailable!
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t + 0.08,
    );
    t = step_frames(&mut eng, 12, 1.0 / 60.0, t + 0.08);
    assert!((eng.frame().reverse_video_alpha - 1.0).abs() < 1e-4);
    eng.handle_input(KodoInput::CameraSignalChanged(false), t + 0.02);
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);
    assert!(eng.frame().reverse_signal_unavailable);
}

#[test]
fn drive3_reverse_camera_legacy_bench_fade_and_exit_reset() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // (d) Legacy bench mode: CameraSignalChanged(true) before Reverse still gets crisp 150 ms fade-in!
    eng.handle_input(KodoInput::CameraSignalChanged(true), t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().rev_w, 1.0);
    assert!(eng.frame().camera_signal_live);
    assert!(!eng.frame().reverse_signal_unavailable);
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    // Step 4 frames (66.7 ms): mid-fade; duplicate ReverseChanged { engaged: true } MUST NOT reset fade!
    t = step_frames(&mut eng, 4, 1.0 / 60.0, t);
    let mid = eng.frame().reverse_video_alpha;
    assert!(
        mid > 0.5 && mid < 0.95,
        "expected mid-fade alpha, got {mid}"
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert!(
        (eng.frame().reverse_video_alpha - mid).abs() < 1e-5,
        "duplicate ReverseChanged(true) must not reset active fade"
    );

    // Finish 200 ms fade to 1.0 (12 frames total at 60 Hz)
    t = step_frames(&mut eng, 9, 1.0 / 60.0, t);
    assert!((eng.frame().reverse_video_alpha - 1.0).abs() < 1e-4);

    // (e) Exit Reverse resets fade cleanly -> next Reverse shift fades in freshly from 0.0!
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.02);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.04);
    assert_eq!(
        eng.frame().reverse_video_alpha,
        0.0,
        "second Reverse entry must reset fade cleanly back to 0.0"
    );
    t = step_frames(&mut eng, 13, 1.0 / 60.0, t + 0.04);
    assert!((eng.frame().reverse_video_alpha - 1.0).abs() < 1e-4);
    let _ = t;
}

#[test]
fn drive8_single_pass_reverse_transitions_home_carplay_choreography_and_acc_off_exhale() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 30, 1.0 / 60.0, 0.0);
    let home_tz_awake = eng.frame().pose_home.pos[2];

    // 1. Reverse entry during <= 1.5 s ADV7182 warmup: stays 100% crisp & unblurred on outgoing
    //    view (ZERO dimming veil, ZERO black cut, camera_warming_up=true, reverse_video_alpha=0.0).
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        t,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    t = step_frames(&mut eng, 6, 1.0 / 60.0, t);
    assert!(eng.frame().camera_warming_up);
    assert!(!eng.frame().reverse_signal_unavailable);
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    // 2. Lock CVBS -> smooth 200 ms easeOutCubic optical crossfade (0.0 -> 1.0)!
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t,
    );
    t = step_frames(&mut eng, 6, 1.0 / 60.0, t); // 100 ms mid-crossfade
    assert!(
        eng.frame().reverse_video_alpha > 0.5 && eng.frame().reverse_video_alpha < 0.99,
        "100 ms easeOutCubic Reverse entry should be mid-crossfade, got {}",
        eng.frame().reverse_video_alpha
    );
    t = step_frames(&mut eng, 8, 1.0 / 60.0, t); // 233 ms >= 200 ms
    assert!((eng.frame().reverse_video_alpha - 1.0).abs() < 1e-4);

    // 3. Reverse -> Native Home exit: single seamless 240 ms easeOutCubic DissolvingToNative -> Idle!
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::DissolvingToNative
    );
    t = step_frames(&mut eng, 6, 1.0 / 60.0, t); // 100 ms mid-dissolve
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::DissolvingToNative
    );
    assert!(
        eng.frame().reverse_exit_progress > 0.4 && eng.frame().reverse_exit_progress < 0.99,
        "100 ms Reverse exit dissolve should be mid-ramp, got {}",
        eng.frame().reverse_exit_progress
    );
    t = step_frames(&mut eng, 10, 1.0 / 60.0, t); // >= 240 ms -> Idle
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert_eq!(eng.frame().rev_w, 0.0);

    // 4. Reverse -> CarPlay exit when video paused during Reverse: HoldingCarPlay -> 240 ms UnblurringCarPlay -> Idle!
    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);

    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    t = step_frames(&mut eng, 15, 1.0 / 60.0, t);
    // Simulate iOS pausing CarPlay video after Borrow
    eng.handle_input(KodoInput::CarPlayVideoReady(false), t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::HoldingCarPlay
    );
    // Stays serenely holding 1.00x Reverse snapshot while awaiting fresh CarPlay DMABUF
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::HoldingCarPlay
    );
    // Fresh CarPlay IDR binds -> immediately transitions to single 240 ms UnblurringCarPlay!
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    assert_eq!(eng.frame().rev_w, 0.0);
    t = step_frames(&mut eng, 4, 1.0 / 60.0, t);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    t = step_frames(&mut eng, 16, 1.0 / 60.0, t); // >= 240 ms -> settled CarPlay
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);

    // 5. Unified Home -> CarPlay choreography: holds outgoing Home plane calm during cold IDR
    //    grace (<= 350 ms at 1.0 alpha), then executes ONE unified 240 ms easeOutQuart mirror
    //    timeline (`cp_unblur` 0 -> 1 while outgoing Home recedes -130 px and dissolves over 0..0.55)!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);
    eng.handle_input(KodoInput::CarPlayVideoReady(false), t);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    t = step_frames(&mut eng, 6, 1.0 / 60.0, t); // 100 ms cold IDR grace (< 350 ms)
    assert_eq!(eng.frame().cp_enter_from, Some(Screen::Home));
    assert!(
        (eng.frame().cp_enter_plane_alpha - 1.0).abs() < 1e-4,
        "<= 350 ms cold IDR grace must keep outgoing Home plane calm at alpha=1.0, got {}",
        eng.frame().cp_enter_plane_alpha
    );
    assert_eq!(
        eng.frame().cp_unblur,
        0.0,
        "Home->CarPlay must hold blurred until fresh CarPlay DMABUF binds"
    );
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    t = step_frames(&mut eng, 3, 1.0 / 60.0, t); // 50 ms into symmetric 320 ms easeOutCubic
    assert!(
        eng.frame().cp_unblur > 0.3 && eng.frame().cp_unblur < 0.55,
        "50 ms unified entry should be mid-dissolve, got {}",
        eng.frame().cp_unblur
    );
    assert!(
        eng.frame().cp_enter_plane_alpha > 0.0 && eng.frame().cp_enter_plane_alpha < 1.0,
        "outgoing Home plane should dissolve smoothly over p in 0..0.55, got {}",
        eng.frame().cp_enter_plane_alpha
    );
    assert!(
        eng.frame().pose_home.pos[2] < -20.0 && eng.frame().pose_home.rot[0] > 0.03,
        "outgoing Home plane must recede -130 px and hinge +0.14 rad in lockstep with unblur"
    );
    t = step_frames(&mut eng, 4, 1.0 / 60.0, t); // 117 ms: p >= 0.55 -> foreground dissolved!
    assert!(
        eng.frame().cp_unblur > 0.55 && eng.frame().cp_unblur < 1.0,
        "117 ms unified entry should be past dissolve end, got {}",
        eng.frame().cp_unblur
    );
    assert_eq!(
        eng.frame().cp_enter_plane_alpha,
        0.0,
        "outgoing plane alpha must reach 0.0 once p >= 0.55"
    );
    t = step_frames(&mut eng, 14, 1.0 / 60.0, t);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);
    assert_eq!(eng.frame().cp_enter_from, None);

    // 6. Quick R -> D during warmup (never locked!) snaps cleanly back with ZERO blur exit
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t);
    t = step_frames(&mut eng, 15, 1.0 / 60.0, t);
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        t,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    t = step_frames(&mut eng, 5, 1.0 / 60.0, t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert_eq!(eng.frame().rev_w, 0.0);

    // 7. Issue #58 ACC-OFF Horizon Exhale: deterministic 220 ms cubic ease-in-out + -3% Z-recede + <=250 ms RequestDeepSleep
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t);
    t = step_frames(&mut eng, 6, 1.0 / 60.0, t); // 100 ms
    assert!(
        eng.frame().wake > 0.30 && eng.frame().wake < 0.70,
        "100 ms ACC-OFF exhale should be mid-collapse, got {}",
        eng.frame().wake
    );
    assert!(
        eng.frame().pose_home.pos[2] < home_tz_awake - 10.0,
        "ACC-OFF exhale must apply subtle -3% Z-recede (awake tz={home_tz_awake}, exhale tz={})",
        eng.frame().pose_home.pos[2]
    );

    // 0 ms cancel on ACC-ON mid-exhale
    eng.handle_input(KodoInput::WakeSleep { awake: true }, t);
    assert!(eng.frame().awake);
    t = step_frames(&mut eng, 30, 1.0 / 60.0, t);
    assert!(eng.frame().wake > 0.98);

    // 0 ms FMVSS 111 Reverse preempt mid-exhale
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t);
    t = step_frames(&mut eng, 4, 1.0 / 60.0, t);
    assert!(eng.frame().wake < 0.90);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert!(eng.frame().awake);
    assert_eq!(
        eng.frame().wake,
        1.0,
        "Reverse must snap wake=1.0 at 0 ms mid-exhale"
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);

    // Complete 220 ms exhale emits RequestDeepSleep within <= 250 ms
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t);
    t = step_frames(&mut eng, 14, 1.0 / 60.0, t); // 233 ms <= 250 ms
    assert!(
        eng.frame().wake < 0.015,
        "220 ms exhale must reach black, got {}",
        eng.frame().wake
    );
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::RequestDeepSleep),
        "RequestDeepSleep must fire within <= 250 ms quiesce window"
    );

    // 8. Drive #8 volume sync: authoritative amp level 0..3 is trusted without synthetic min-4 clamp
    //    and ActiveAudioStreamChanged NEVER mutates an already-open Volume HUD stream!
    eng.handle_input(KodoInput::WakeSleep { awake: true }, t);
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 2,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        t,
    );
    eng.step(1.0 / 60.0, t + 1.0 / 60.0);
    assert_eq!(eng.frame().vol_stream, AudioStream::Music);
    assert_eq!(eng.frame().vol_level, 2);
    eng.handle_input(
        KodoInput::ActiveAudioStreamChanged(AudioStream::Phone),
        t + 0.05,
    );
    assert_eq!(
        eng.frame().vol_stream,
        AudioStream::Music,
        "an open Music Volume HUD must NEVER mutate into Phone mid-display"
    );
}

#[test]
fn drive8_zero_crud_spatial_down_bump_boot_latch_and_settings_inline_phones() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. Clean collapse for <2 phones:
    //    - 0 phones: can_down_bump_devices == false, Down-Bump or Push enters Pairing Horizon directly!
    assert!(!eng.frame().can_down_bump_devices);
    assert!(eng.frame().boot_auto_launch_armed);
    //    - 1 phone: can_down_bump_devices == false, Down-Bump stays cleanly collapsed (no drawer!),
    //      Push connects primary phone directly!
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, false)]);
    assert!(!eng.frame().can_down_bump_devices);
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.02);
    assert!(
        !eng.frame().device_horizon_open,
        "1 paired phone MUST keep Down-Bump cleanly collapsed!"
    );

    // 2. 2+ paired phones (with Alex's iPhone live on CarPlay): can_down_bump_devices == true!
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", true, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    eng.handle_input(
        KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Alex's iPhone")),
        t + 0.025,
    );
    eng.disarm_boot_auto_launch();
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.03);
    assert!(eng.frame().can_down_bump_devices);

    // Down-Bump on Home Stop 0 drops smoothly into Spatial Device Horizon & disarms boot auto-launch latch!
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.04);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.frame().device_horizon_open);
    assert!(!eng.frame().pairing_horizon_open);
    assert!(!eng.frame().boot_auto_launch_armed);
    assert_eq!(eng.frame().dev_idx, 0); // Focused on primary displayed phone!

    // Rotate across [Phone 0, Phone 1, Pair Phone]
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.06);
    assert_eq!(eng.frame().dev_idx, 1);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.08);
    assert_eq!(eng.frame().dev_idx, 2); // "Pair Phone" stop

    // Pushing "Pair Phone" blooms full Bluetooth Pairing RIGHT IN PLACE on the exact same Horizon!
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.10);
    assert!(eng.frame().pairing_horizon_open);
    assert!(eng.frame().pairing_active);
    assert!(eng.drain_actions().any(|a| a == KodoAction::StartBtPairing));

    // Pushing "Stop" stops BT pairing and unfolds cleanly back to Spatial Device Horizon!
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.12);
    assert!(!eng.frame().pairing_horizon_open);
    assert!(eng.frame().device_horizon_open);
    assert!(!eng.frame().pairing_active);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::CancelBtPairing { expired: false })
    );

    // 1-step seamless switch: rotate back to Phone 1 (idle) and Push -> ConnectPairedDevice(1)!
    eng.handle_input(KodoInput::CommanderRotate(-1), t + 0.14);
    assert_eq!(eng.frame().dev_idx, 1);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.16);
    assert!(eng.paired_devices()[1].connecting);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::ConnectPairedDevice(1))
    );

    // 1-push Cancel while connecting on Spatial Device Horizon!
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.18);
    assert!(!eng.paired_devices()[1].connecting);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::CancelBtConnect)
    );

    // Up-Bump lifts smoothly back to Home Stop 0!
    eng.handle_input(KodoInput::KeyPress(HardKey::Up), t + 0.20);
    assert!(!eng.frame().device_horizon_open);

    // Touch parity: tapping below-horizon phone/⌄ zone (x=400, y=350) triggers Down-Bump;
    // tapping top-center "CarPlay" breadcrumb (x=400, y=36) lifts cleanly back to Home!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 350.0,
        },
        t + 0.22,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 350.0,
        },
        t + 0.24,
    );
    assert!(eng.frame().device_horizon_open);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 36.0,
        },
        t + 0.26,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 36.0,
        },
        t + 0.28,
    );
    assert!(!eng.frame().device_horizon_open);

    // 3. Settings -> Phones Zero-CRUD Inline Expansion (ZERO modals, ZERO hold-to-forget!):
    //    Tab renamed "Phones", row 0 = "Pair New Phone", rows 1..=N = paired phones!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t + 0.30);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        t + 0.32,
    );
    let phones_cat = &eng.settings_cats()[eng.frame().set_cat_idx];
    assert_eq!(phones_cat.name, "Phones");
    assert_eq!(
        phones_cat.rows[CARPLAY_ROW_PAIR_NEW].label_str(),
        "Pair New Phone"
    );
    assert_eq!(
        phones_cat.rows[CARPLAY_PAIRED_START].label_str(),
        "Alex's iPhone"
    );

    // Down-Bump enters Pane row 0 -> Rotate to Phone 0 (Connected) -> Push expands INLINE!
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.34);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.36);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.38);
    assert_eq!(eng.frame().expanded_phone_idx, Some(0));
    assert_eq!(eng.frame().phone_inline_action, 0); // Left = Disconnect
    assert!(eng.frame().confirm_active.is_none());

    // Push Disconnect (action 0) -> emits DisconnectPairedDevice (preserves bond!) & collapses!
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.40);
    assert_eq!(eng.frame().expanded_phone_idx, None);
    assert_eq!(eng.paired_devices().len(), 2); // Bond NOT deleted!
    assert!(!eng.paired_devices()[0].connected);
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::DisconnectPairedDevice {
            index: 0,
            name: StackStr::from_str_trunc("Alex's iPhone"),
        }));
    // Same-frame CarPlayConnected(false) echo from daemon MUST NOT reset standby_wait_elapsed_s
    // and flash "Connecting…" on Home Stop 0 right after explicit Disconnect!
    eng.handle_input(KodoInput::CarPlayConnected(false), t + 0.405);
    assert_eq!(
        eng.frame().carplay_status,
        CarPlayLinkStatus::WaitingForPhone,
        "explicit Disconnect + same-frame CarPlayConnected(false) must settle calmly to WaitingForPhone/Paired"
    );

    // Async paired-device list reorder while an inline phone row is expanded MUST keep BOTH
    // expanded_phone_idx AND set_row_idx aligned with the moved phone row!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.41);
    assert_eq!(eng.frame().expanded_phone_idx, Some(0));
    assert_eq!(eng.frame().set_row_idx, CARPLAY_PAIRED_START);
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Sarah's iPhone", false, false),
        PairedDeviceUi::new("Alex's iPhone", false, false),
    ]);
    assert_eq!(eng.frame().expanded_phone_idx, Some(1));
    assert_eq!(eng.frame().set_row_idx, CARPLAY_PAIRED_START + 1);
    // Reorder back to original order before continuing Forget check
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    assert_eq!(eng.frame().expanded_phone_idx, Some(0));
    assert_eq!(eng.frame().set_row_idx, CARPLAY_PAIRED_START);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.415);
    assert_eq!(eng.frame().expanded_phone_idx, None);

    // Expand Phone 0 again -> Rotate to Right (1 = Forget) -> Instant 1-push Forget (ZERO modal!)
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.42);
    assert_eq!(eng.frame().expanded_phone_idx, Some(0));
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.44);
    assert_eq!(eng.frame().phone_inline_action, 1);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.46);
    assert!(
        eng.frame().confirm_active.is_none(),
        "Forget MUST be instant 1-push with ZERO modal!"
    );
    assert_eq!(eng.frame().expanded_phone_idx, None);
    assert_eq!(eng.paired_devices().len(), 1);
    assert_eq!(eng.paired_devices()[0].name.as_str(), "Sarah's iPhone");
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::ForgetPairedDevice {
            index: 0,
            name: StackStr::from_str_trunc("Alex's iPhone"),
        }));

    // 4. "Pair New Phone" in Settings -> Phones blooms Pairing Horizon & returns cleanly to Settings -> Phones on Back!
    eng.handle_input(KodoInput::CommanderRotate(-1), t + 0.48); // back to row 0 ("Pair New Phone")
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.50);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.frame().pairing_horizon_open);
    assert!(eng.frame().pairing_active);
    assert!(eng.drain_actions().any(|a| a == KodoAction::StartBtPairing));
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.52);
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert!(!eng.frame().pairing_horizon_open);
    assert!(!eng.frame().pairing_active);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::CancelBtPairing { expired: false })
    );

    // 5. FMVSS 111 0 ms Reverse preemption collapses expanded inline phone row unconditionally!
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.54); // row 1 ("Sarah's Pixel 9")
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.56); // Expand inline
    assert_eq!(eng.frame().expanded_phone_idx, Some(0));
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.58);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().expanded_phone_idx, None);
    assert_eq!(eng.frame().phone_expand_s, 0.0);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.60);
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert_eq!(eng.frame().expanded_phone_idx, None);

    // 6. Boot auto-launch latch verification: once disarmed by Down-Bump, background auto-connect
    //    does NOT hijack Home; explicit phone push DOES open live CarPlay once connected!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.62);
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.64);
    assert_eq!(
        eng.frame().screen,
        Screen::Home,
        "Disarmed boot auto-launch latch MUST NOT hijack Home on background connect!"
    );
    eng.handle_input(KodoInput::CarPlayConnected(false), t + 0.66);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.68); // explicit connect!
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.70);
    assert!(
        eng.is_pending_carplay_foreground(),
        "Explicitly pushing a phone to connect must arm pending foreground until first IDR"
    );
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t + 0.72);
    assert_eq!(
        eng.frame().screen,
        Screen::CarPlay,
        "Explicitly pushing a phone to connect MUST open live CarPlay once first IDR arrives!"
    );
    t = step_frames(&mut eng, 2, 1.0 / 60.0, t + 0.70);
    let _ = t;
}

#[test]
fn drive8_concept7_crescent_ignition_retract_pearl_hysteresis_and_wave_pulse() {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 2.0;

    // 1. Silent boot TAU volume sync (`show_overlay: false`) MUST keep HUD hidden (zero boot popup!)
    //    and snap vol_norm directly to live level so next Ignition has zero fake 0->N sweep!
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 16,
            music_muted: false,
            show_overlay: false,
            is_user_mute: false,
        },
        t,
    );
    t = step_frames(&mut eng, 3, dt, t);
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(eng.frame().vol_alpha, 0.0);
    assert!((eng.frame().vol_norm - 0.40).abs() < 0.005);

    // 2. Auto Daylight Pearl <-> Night Smoked hysteresis on CarPlay vs native dark Kodo Home
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    eng.handle_input(KodoInput::RightEdgeLuma(Some(180)), t);
    t = step_frames(&mut eng, 2, dt, t);
    assert!(
        eng.frame().vol_pearl_w > 0.99,
        "hidden HUD on bright CarPlay (>=168) snaps immediately to Pearl so Ignition never flashes dark"
    );
    // Middle hysteresis band (133..=167) MUST hold Pearl cleanly
    eng.handle_input(KodoInput::RightEdgeLuma(Some(150)), t);
    t = step_frames(&mut eng, 2, dt, t);
    assert!(eng.frame().vol_pearl_w > 0.99);
    // Drop <= 132 -> Night Smoked
    eng.handle_input(KodoInput::RightEdgeLuma(Some(120)), t);
    t = step_frames(&mut eng, 2, dt, t);
    assert!(eng.frame().vol_pearl_w < 0.01);
    // Native dark Kodo Home ALWAYS stays Night Smoked even if CarPlay right-edge luma was bright
    eng.handle_input(KodoInput::RightEdgeLuma(Some(240)), t);
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t);
    t = step_frames(&mut eng, 2, dt, t);
    assert!(eng.frame().vol_pearl_w < 0.01);

    // 3. Kodo Crescent Ignition (280 ms) + directional wave breath + Perceptual Taper + Hold + Retract (320 ms)
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 22,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        t,
    );
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Entering);
    t = step_frames(&mut eng, 5, dt, t); // ~83 ms into 280 ms Ignition
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Entering);
    assert!(eng.frame().vol_anim_t > 0.20 && eng.frame().vol_anim_t < 0.40);
    assert!(
        eng.frame().vol_wave_pulse > 0.15,
        "volume UP must expand directional acoustic waves (+pulse), got {}",
        eng.frame().vol_wave_pulse
    );
    t = step_frames(&mut eng, 16, dt, t); // past 280 ms -> Shown
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Shown);

    // Strictly monotonic perceptual audio taper (0->0, 1->1, cruising 0.22 -> ~0.357, exact inverse!)
    assert_eq!(perceptual_volume_taper(0.0), 0.0);
    assert_eq!(perceptual_volume_taper(1.0), 1.0);
    assert_eq!(inverse_perceptual_volume_taper(0.0), 0.0);
    assert_eq!(inverse_perceptual_volume_taper(1.0), 1.0);
    let cruise_vis = perceptual_volume_taper(0.22);
    assert!(
        (cruise_vis - 0.357).abs() < 0.01,
        "cruising 22% linear volume must taper to ~36% visually, got {cruise_vis}"
    );
    let mut prev_taper = -1.0f32;
    for step in 0..=63 {
        let lin = step as f32 / 63.0;
        let vis = perceptual_volume_taper(lin);
        assert!(
            vis > prev_taper,
            "perceptual taper must be strictly monotonic"
        );
        assert!(
            (inverse_perceptual_volume_taper(vis) - lin).abs() < 1e-4,
            "inverse perceptual taper must round-trip cleanly"
        );
        prev_taper = vis;
    }

    // Volume DOWN drives negative directional wave breath (reverses cleanly within ~150 ms)
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 18,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        t,
    );
    t = step_frames(&mut eng, 10, dt, t);
    assert!(
        eng.frame().vol_wave_pulse < -0.10,
        "volume DOWN must contract directional acoustic waves (-pulse), got {}",
        eng.frame().vol_wave_pulse
    );

    // Wait 1.8 s hold -> mid-Exiting (~50%), then verify seamless mid-retract reversal!
    t = step_frames(&mut eng, 108, dt, t);
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Exiting);
    let mid_exit_t = eng.frame().vol_anim_t;
    assert!(mid_exit_t > 0.10 && mid_exit_t < 0.90);
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 19,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        t,
    );
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Entering);
    assert!(
        (eng.frame().vol_anim_t - (1.0 - mid_exit_t)).abs() < 0.02,
        "mid-retract reversal must resume seamlessly at 1.0 - exit_t"
    );

    // 4. Mute preserves remembered level (vol_remembered_norm) while cross-morphing mute_s -> 1.0
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 19,
            music_muted: true,
            show_overlay: true,
            is_user_mute: true,
        },
        t,
    );
    t = step_frames(&mut eng, 25, dt, t);
    assert!(eng.frame().vol_muted);
    assert_eq!(eng.frame().vol_level, 0);
    assert!(eng.frame().vol_remembered_norm > 0.40);
    assert!(eng.frame().vol_mute_s > 0.90);

    // Full Eclipse Retract after 2.0 s muted hold -> Hidden
    t = step_frames(&mut eng, 150, dt, t);
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(eng.frame().vol_alpha, 0.0);
    let _ = t;
}

#[test]
fn cold_boot_reveal_anchors_first_post_frame1_steps_to_one_vsync() {
    // Reference engine stepping strictly at 1/60s from Frame 1 onward
    let mut ref_eng = KodoEngine::new_live();
    ref_eng.arm_cold_boot_reveal();
    ref_eng.begin_cold_boot_reveal();

    // Real-silicon engine experiencing a 50 ms Frame-1 shader-compile stall before Frame 2
    let mut hw_eng = KodoEngine::new_live();
    hw_eng.arm_cold_boot_reveal();
    hw_eng.begin_cold_boot_reveal();

    let vsync = 1.0 / 60.0;
    ref_eng.step(vsync, vsync as f64);
    hw_eng.step(vsync, vsync as f64);
    assert!((hw_eng.frame().wake - ref_eng.frame().wake).abs() < 1e-6);

    // Frame 2 arrives 50 ms later (0.05 s): MUST clamp to <= 1/60 s so the reveal sweeps smoothly
    // without a 2.1x jump!
    ref_eng.step(vsync, (2.0 * vsync) as f64);
    hw_eng.step(0.050, (vsync + 0.050) as f64);
    assert!(
        (hw_eng.frame().wake - ref_eng.frame().wake).abs() < 1e-6,
        "post-Frame-1 stall dt=0.05s must anchor identically to 16.67ms (hw={}, ref={})",
        hw_eng.frame().wake,
        ref_eng.frame().wake
    );

    // Frame 3 arriving 35 ms later while reveal is still active (wake < 0.995) MUST ALSO clamp
    // to <= 1/60 s so early boot jitter never teleports mid-reveal!
    ref_eng.step(vsync, (3.0 * vsync) as f64);
    hw_eng.step(0.035, (vsync + 0.085) as f64);
    assert!(
        (hw_eng.frame().wake - ref_eng.frame().wake).abs() < 1e-6,
        "all reveal frames while wake < 0.995 must stay anchored to <= 16.67ms (hw={}, ref={})",
        hw_eng.frame().wake,
        ref_eng.frame().wake
    );

    // Once wake settles >= 0.995, the reveal clamp clears cleanly and normal dt resumes!
    let mut t = 0.2;
    for _ in 0..35 {
        t += vsync as f64;
        ref_eng.step(vsync, t);
        hw_eng.step(vsync, t);
    }
    assert!(hw_eng.frame().wake >= 0.995);
    ref_eng.handle_input(KodoInput::CommanderRotate(1), t);
    hw_eng.handle_input(KodoInput::CommanderRotate(1), t);
    ref_eng.step(vsync, t + vsync as f64);
    hw_eng.step(0.035, t + 0.035);
    assert!(
        hw_eng.frame().home_scroll > ref_eng.frame().home_scroll,
        "after wake settles >= 0.995, normal dt clamping resumes cleanly"
    );
}

#[test]
fn fork_c_volume_ui_sync_preserves_nav_latch_on_music_mute_and_suppresses_boot_flash() {
    let mut eng = KodoEngine::new_live();

    // 1. Silent boot-muted sync (show_overlay = false): zero HUD flash, music_muted = true.
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 16,
            music_muted: true,
            show_overlay: false,
            is_user_mute: false,
        },
        0.1,
    );
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Hidden);
    assert!(eng.frame().music_muted);

    // 2. Driver turns volume knob during spoken Nav prompt -> Nav HUD opens, music stays muted!
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Nav,
            latched_stream: AudioStream::Nav,
            level: 24,
            music_muted: true,
            show_overlay: true,
            is_user_mute: false,
        },
        1.0,
    );
    assert_ne!(eng.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(eng.frame().vol_stream, AudioStream::Nav);
    assert_eq!(eng.latched_vol_stream(), Some(AudioStream::Nav));
    assert_eq!(eng.frame().vol_level, 24);
    assert!(!eng.frame().vol_muted);
    assert!(eng.frame().music_muted);

    // 3. While Nav HUD is open, driver toggles SwcMute (display=Music, latched=Nav, is_user_mute=true):
    //    Slider MUST stay locked on Nav while `music_muted` flips cleanly to false!
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Nav,
            level: 16,
            music_muted: false,
            show_overlay: true,
            is_user_mute: true,
        },
        1.5,
    );
    assert_eq!(eng.frame().vol_stream, AudioStream::Nav);
    assert_eq!(eng.latched_vol_stream(), Some(AudioStream::Nav));
    assert_eq!(eng.frame().vol_level, 24);
    assert!(!eng.frame().music_muted);
}

#[test]
fn v1_silicon_p0_cold_reverse_boot_snaps_alpha_1_and_restores_mid_drive_fade() {
    // 1. Cold boot / watchdog respawn into Reverse while ADV7182 is still warming up:
    let mut eng = KodoEngine::new_live();
    eng.enter_cold_reverse_boot(false, true);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert!(eng.frame().cold_reverse_boot);
    assert!(eng.frame().camera_warming_up);
    assert!(!eng.frame().reverse_signal_unavailable);
    assert_eq!(eng.frame().rev_w, 1.0);
    assert_eq!(eng.frame().reverse_video_alpha, 0.0);

    // ADV7182 locks -> direct 0 ms FMVSS 111 cut (alpha == 1.0 immediately, zero mist/Kawase fade!)
    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        0.02,
    );
    assert_eq!(eng.frame().reverse_video_alpha, 1.0);
    assert!(eng.frame().cold_reverse_boot);

    // 2. Cold respawn mid-Reverse when camera is ALREADY locked (`camera_sig_state == 2`):
    let mut eng_locked = KodoEngine::new_live();
    eng_locked.enter_cold_reverse_boot(true, false);
    assert_eq!(eng_locked.frame().screen, Screen::Reverse);
    assert!(eng_locked.frame().cold_reverse_boot);
    assert!(eng_locked.frame().camera_signal_live);
    assert_eq!(eng_locked.frame().reverse_video_alpha, 1.0);
    assert_eq!(eng_locked.frame().rev_w, 1.0);

    // 3. Shifting out of Reverse clears `cold_reverse_boot`; next mid-drive Reverse shift
    //    restores the normal 200 ms optical crossfade starting at alpha == 0.0!
    eng_locked.handle_input(KodoInput::ReverseChanged { engaged: false }, 0.5);
    assert_eq!(eng_locked.frame().screen, Screen::Home);
    assert!(!eng_locked.frame().cold_reverse_boot);

    let t = step_frames(&mut eng_locked, 30, 1.0 / 60.0, 0.5);
    eng_locked.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    assert_eq!(eng_locked.frame().screen, Screen::Reverse);
    assert!(!eng_locked.frame().cold_reverse_boot);
    assert_eq!(
        eng_locked.frame().reverse_video_alpha,
        0.0,
        "subsequent mid-drive Reverse entry must keep smooth 200 ms fade-in"
    );
}

#[test]
fn v1_silicon_p1_active_bt_pairing_never_auto_cancels_on_bouncing_carplay_connect() {
    let mut eng = KodoEngine::new_live();
    eng.set_paired_devices(&[PairedDeviceUi::new("Driver iPhone", false, false)]);
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // Enter Pairing Horizon (triggers StartBtPairing, pairing_active = true)
    eng.start_pairing_horizon(Screen::Home, false);
    eng.step(1.0 / 60.0, t + 1.0 / 60.0);
    assert!(eng.frame().pairing_horizon_open);
    assert!(eng.frame().pairing_active);
    assert!(eng.drain_actions().any(|a| a == KodoAction::StartBtPairing));

    // Simulate an already-paired phone bouncing back CarPlay while BT pairing is active:
    // MUST NOT cancel pairing, MUST NOT emit CancelBtPairing, MUST NOT hijack to Screen::CarPlay!
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 1.9);
    let actions: Vec<KodoAction> = eng.drain_actions().collect();
    assert!(
        eng.frame().pairing_active,
        "bouncing CarPlay reconnect MUST NOT cancel active BT pairing"
    );
    assert!(eng.frame().pairing_horizon_open);
    assert_ne!(eng.frame().screen, Screen::CarPlay);
    assert!(
        !actions
            .iter()
            .any(|a| matches!(a, KodoAction::CancelBtPairing { .. })),
        "unexpected CancelBtPairing emitted on CarPlay bounce: {actions:?}"
    );

    // Once a brand-new phone finishes pairing (discoverable -> false while still on Pairing Horizon),
    // its CarPlay connection launches seamlessly into Screen::CarPlay once first IDR binds!
    eng.handle_input(KodoInput::CarPlayConnected(false), t + 2.0);
    eng.set_pairing_state(false, 0.0, false, "Mazda Greenlight");
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 2.5);
    assert!(eng.is_pending_carplay_foreground());
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t + 2.55);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(!eng.frame().pairing_horizon_open);
}

#[test]
fn usb_os_bundle_modal_commander_touch_single_screen_install_and_try() {
    use crate::layout::confirm_action_y;
    use crate::tokens::CONFIRM_B3_ACTION_TEXT_X;

    let mut eng = KodoEngine::new_live();
    eng.set_system_lifecycle(SystemLifecycleUiState::default()); // parked, speed = 0
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. Insert installable USB bundle -> opens single-screen B3 prompt with Cancel (idx 0) focused.
    let bundle = UsbOsBundleUi::new("Demo OS", "1.2.3", "sha256-demo-123", true);
    assert_eq!(bundle.name.as_str(), "Demo OS");
    assert_eq!(bundle.version.as_str(), "1.2.3");
    assert_eq!(bundle.label.as_str(), "Demo OS 1.2.3");
    // Verify split_os_name_version handles embedded versions, duplicate versions, non-version words & unnamed cleanly.
    assert_eq!(
        split_os_name_version("Greenlight 2.1.0", "2.1.0"),
        ("Greenlight", "2.1.0")
    );
    assert_eq!(
        split_os_name_version("Greenlight 2.1.0", ""),
        ("Greenlight", "2.1.0")
    );
    assert_eq!(split_os_name_version("MyOS v0.5.0", ""), ("MyOS", "v0.5.0"));
    assert_eq!(
        split_os_name_version("Mazda Connect vNext", ""),
        ("Mazda Connect vNext", "")
    );
    assert_eq!(split_os_name_version("", "0.5.0"), ("<unnamed>", "0.5.0"));
    assert_eq!(split_os_name_version("", ""), ("<unnamed>", ""));
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t);
    t = step_frames(&mut eng, 15, 1.0 / 60.0, t);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );
    assert_eq!(eng.frame().confirm_focus_idx, 0);
    assert!(!eng.frame().confirm_focus_right);
    assert!((eng.frame().confirm_focus_y - confirm_action_y(3, 0)).abs() < 2.0);

    // 2. Commander rotate steps Cancel(0) -> Try(1) -> Install(2) vertically, clamping cleanly.
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.frame().confirm_focus_idx, 1);
    t = step_frames(&mut eng, 45, 1.0 / 60.0, t);
    assert!((eng.frame().confirm_focus_y - confirm_action_y(3, 1)).abs() < 2.0);

    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.frame().confirm_focus_idx, 2);
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.frame().confirm_focus_idx, 2); // clamps at Install
    t = step_frames(&mut eng, 45, 1.0 / 60.0, t);
    assert!((eng.frame().confirm_focus_y - confirm_action_y(3, 2)).abs() < 2.0);

    // 3. Touch drag guards: swipe from left title column OR drag from Cancel -> Install MUST NOT fire!
    let _ = eng.drain_actions().count();
    let row_x = CONFIRM_B3_ACTION_TEXT_X + 60.0;
    let cancel_y = confirm_action_y(3, 0);
    let install_y = confirm_action_y(3, 2);
    for (x0, y0, x1, y1) in [
        (200.0, install_y, row_x, install_y), // left title column -> Install
        (row_x, 60.0, row_x, install_y),      // above list -> Install
        (row_x, cancel_y, row_x, install_y),  // P2-2: Cancel row -> Install row drag-across!
    ] {
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: x0,
                y: y0,
            },
            t,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: x1,
                y: y1,
            },
            t + 0.05,
        );
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::UsbOsBundlePrompt { bundle })
        );
        assert!(eng.drain_actions().next().is_none());
    }

    // 4. Push Install on single-screen modal -> IMMEDIATELY emits RequestUsbOsUpdate { Install }
    //    and dismisses cleanly with ZERO transient ~200-500 ms "Restarting to installer…" flash!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.10);
    assert!(eng.frame().confirm_active.is_none());
    assert!(
        eng.frame().status_notice.is_empty(),
        "happy-path Install trigger must not flash transient Restarting notice: {:?}",
        eng.frame().status_notice.as_str()
    );
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestUsbOsUpdate {
            mode: UsbUpdateMode::Install
        }]
    );

    // Replaying the exact same bundle MUST NOT re-pop after action/dismissal.
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t + 0.15);
    assert!(eng.frame().confirm_active.is_none());

    // 5. Swap to a new installable bundle -> clean same-row touch tap on Install also emits directly!
    let bundle_touch = UsbOsBundleUi::new("Greenlight", "2.1.0", "sha256-touch-install", true);
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle_touch)), t + 0.20);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt {
            bundle: bundle_touch
        })
    );
    let _ = eng.drain_actions().count();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: row_x,
            y: install_y,
        },
        t + 0.25,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: row_x,
            y: install_y,
        },
        t + 0.29,
    );
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestUsbOsUpdate {
            mode: UsbUpdateMode::Install
        }]
    );

    // 6. Unplug + re-insert try-only unnamed bundle (`can_install = false`) -> 2 vertical rows (Cancel · Try).
    eng.handle_input(KodoInput::UsbOsBundleChanged(None), t + 0.40);
    let unnamed = UsbOsBundleUi::new("", "", "fp-unnamed", false);
    assert_eq!(unnamed.label.as_str(), "<unnamed>");
    assert_eq!(unnamed.name.as_str(), "<unnamed>");
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(unnamed)), t + 0.50);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle: unnamed })
    );
    assert_eq!(
        ConfirmKind::UsbOsBundlePrompt { bundle: unnamed }.action_count(),
        2
    );
    assert!((eng.frame().confirm_focus_y - confirm_action_y(2, 0)).abs() < 2.0);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.55);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.57);
    assert_eq!(eng.frame().confirm_focus_idx, 1); // clamps at Try (no Install)

    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.60);
    assert!(eng.frame().confirm_active.is_none());
    assert!(
        eng.frame().status_notice.is_empty(),
        "happy-path Try trigger must not flash transient Starting notice: {:?}",
        eng.frame().status_notice.as_str()
    );
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestUsbOsUpdate {
            mode: UsbUpdateMode::Try
        }]
    );
}

#[test]
fn usb_os_bundle_modal_safety_reverse_motion_unplug_sleep_and_low_battery() {
    let mut eng = KodoEngine::new_live();
    eng.set_system_lifecycle(SystemLifecycleUiState::default()); // parked, speed = 0
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);
    let bundle = UsbOsBundleUi::new("Greenlight", "2.1.0", "fp-gl-210", true);

    // 1. Active Reverse: inserting bundle MUST NOT interrupt Reverse; exiting Reverse opens prompt.
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t + 0.05);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert!(eng.frame().confirm_active.is_none());
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.10);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );

    // Focus Install, then engage Reverse -> 0 ms clear; exiting Reverse resets focus to Cancel (0).
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.15);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.16);
    assert_eq!(eng.frame().confirm_focus_idx, 2);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.20);
    assert!(eng.frame().confirm_active.is_none());
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.25);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );
    assert_eq!(eng.frame().confirm_focus_idx, 0);

    // 2. Vehicle moving (speed > 0) hides modal at 0 ms; coming to stop restores prompt.
    eng.handle_input(KodoInput::VehicleSpeedChanged(250), t + 0.30);
    assert!(eng.frame().confirm_active.is_none());
    eng.handle_input(KodoInput::VehicleSpeedChanged(0), t + 0.35);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );

    // 3. Sleep hides modal; waking restores prompt.
    eng.handle_input(KodoInput::WakeSleep { awake: false }, t + 0.40);
    assert!(eng.frame().confirm_active.is_none());
    eng.handle_input(KodoInput::WakeSleep { awake: true }, t + 0.45);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );

    // 4. LowBattery blocks Install fail-closed while still permitting RAM-only Try!
    eng.set_system_lifecycle(SystemLifecycleUiState {
        interlock_block: Some(InterlockBlockReason::LowBattery),
        ..SystemLifecycleUiState::default()
    });
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.50);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.51);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.52);
    assert!(eng.frame().confirm_active.is_none());
    assert!(eng.drain_actions().next().is_none());
    assert_eq!(
        eng.frame().status_notice.as_str(),
        "Start engine to continue"
    );

    // Re-open (same stick was NOT marked dismissed when Install was interlock-blocked) and pick Try -> succeeds!
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t + 0.55);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.56);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.57);
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestUsbOsUpdate {
            mode: UsbUpdateMode::Try
        }]
    );

    // 5. Unplug (`None`) auto-dismisses cleanly and clears dismissed latch.
    eng.set_system_lifecycle(SystemLifecycleUiState::default());
    let bundle2 = UsbOsBundleUi::new("Other", "2.0", "fp-other-20", true);
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle2)), t + 0.60);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle: bundle2 })
    );
    eng.handle_input(KodoInput::UsbOsBundleChanged(None), t + 0.65);
    assert!(eng.frame().confirm_active.is_none());

    // 6. Explicit Cancel (and Back) stays dismissed across motion/Reverse/lifecycle refreshes until unplug!
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle2)), t + 0.70);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle: bundle2 })
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.72);
    assert!(eng.frame().confirm_active.is_none());
    eng.handle_input(KodoInput::VehicleSpeedChanged(150), t + 0.75);
    eng.handle_input(KodoInput::VehicleSpeedChanged(0), t + 0.78);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.80);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.82);
    eng.set_system_lifecycle(SystemLifecycleUiState::default());
    assert!(eng.frame().confirm_active.is_none());
}

#[test]
fn b3_z_depth_inhale_exhale_velocity_danger_and_reverse_preempt_springs() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. Inhale uses k=210/d=28 and ramps confirm_w -> 1.0 with confirm_visual set
    eng.open_confirm(ConfirmKind::ClearPairings);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::ClearPairings));
    assert_eq!(eng.frame().confirm_visual, Some(ConfirmKind::ClearPairings));
    t = step_frames(&mut eng, 2, 1.0 / 60.0, t);
    assert!((eng.springs.confirm_w.k - 210.0).abs() < 1e-4);
    assert!((eng.springs.confirm_w.d - 28.0).abs() < 1e-4);
    assert!(eng.frame().confirm_w > 0.01 && eng.frame().confirm_w < 0.99);
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t);
    assert!(eng.frame().confirm_w > 0.99);
    assert_eq!(eng.frame().confirm_danger, 0.0);

    // 2. Commander CW onto destructive "Clear All" glides row_y (k=210, d=28.2) with live velocity
    //    and smoothly crossfades confirm_danger (k=180, d=25) from 0 -> 1.
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    t = step_frames(&mut eng, 3, 1.0 / 60.0, t);
    assert!(eng.frame().confirm_focus_vel.abs() > 20.0);
    assert!(eng.frame().confirm_danger > 0.01 && eng.frame().confirm_danger < 0.99);
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t);
    assert!((eng.frame().confirm_focus_y - 279.0).abs() < 0.5);
    assert!(eng.frame().confirm_danger > 0.99);

    // 3. Cancel switches to snappier exhale (k=260, d=31), keeps confirm_visual alive during smooth
    //    Z-recede while confirm_active is immediately None, and clears confirm_visual once settled.
    eng.cancel_confirm();
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(eng.frame().confirm_visual, Some(ConfirmKind::ClearPairings));
    t = step_frames(&mut eng, 3, 1.0 / 60.0, t);
    assert!((eng.springs.confirm_w.k - 260.0).abs() < 1e-4);
    assert!((eng.springs.confirm_w.d - 31.0).abs() < 1e-4);
    assert!(eng.frame().confirm_w > 0.05 && eng.frame().confirm_w < 0.99);
    assert_eq!(eng.frame().confirm_visual, Some(ConfirmKind::ClearPairings));
    t = step_frames(&mut eng, 45, 1.0 / 60.0, t);
    assert_eq!(eng.frame().confirm_w, 0.0);
    assert!(eng.frame().confirm_visual.is_none());

    // 4. FMVSS 111 Reverse snaps confirm_w, confirm_danger, confirm_active, and confirm_visual to 0 at 0 ms!
    eng.open_confirm(ConfirmKind::ClearPairings);
    t = step_frames(&mut eng, 30, 1.0 / 60.0, t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    eng.step(1.0 / 60.0, t + 1.0 / 60.0);
    assert_eq!(eng.frame().confirm_w, 0.0);
    assert_eq!(eng.frame().confirm_danger, 0.0);
    assert!(eng.frame().confirm_active.is_none());
    assert!(eng.frame().confirm_visual.is_none());
}

#[test]
fn walkup_bug2_multi_detent_rotary_clamps_and_post_usb_dismiss_scrolls_all_stops() {
    let mut eng = KodoEngine::new_live();
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Phone A", false, false),
        PairedDeviceUi::new("Phone B", false, false),
    ]);
    let mut t = step_frames(&mut eng, 25, 1.0 / 60.0, 0.0);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.frame().home_idx, 0);

    // 1. Multi-detent spins on Home clamp cleanly to [0, 4] instead of dropping overshoot!
    eng.handle_input(KodoInput::CommanderRotate(5), t);
    assert_eq!(eng.frame().home_idx, 4, "+5 from 0 must clamp to stop 4");
    // Already at boundary -> tactile bounce only, stays on 4
    eng.handle_input(KodoInput::CommanderRotate(2), t + 0.02);
    assert_eq!(eng.frame().home_idx, 4);
    assert!(eng.springs.home_scroll.vel > 0.0);
    eng.handle_input(KodoInput::CommanderRotate(-6), t + 0.04);
    assert_eq!(eng.frame().home_idx, 0, "-6 from 4 must clamp to stop 0");
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.06);
    assert_eq!(eng.frame().home_idx, 1);
    eng.handle_input(KodoInput::CommanderRotate(4), t + 0.08);
    assert_eq!(eng.frame().home_idx, 4, "+4 from 1 must clamp to stop 4");
    eng.handle_input(KodoInput::CommanderRotate(-3), t + 0.10);
    assert_eq!(eng.frame().home_idx, 1);
    eng.handle_input(KodoInput::CommanderRotate(-4), t + 0.12);
    assert_eq!(eng.frame().home_idx, 0);

    // 2. Device Horizon multi-detent clamp (2 phones + "Pair Phone" => max_idx = 2)
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.14);
    assert!(eng.frame().device_horizon_open);
    eng.handle_input(KodoInput::CommanderRotate(5), t + 0.16);
    assert_eq!(eng.frame().dev_idx, 2);
    eng.handle_input(KodoInput::CommanderRotate(-5), t + 0.18);
    assert_eq!(eng.frame().dev_idx, 0);
    eng.handle_input(KodoInput::KeyPress(HardKey::Up), t + 0.20);
    assert!(!eng.frame().device_horizon_open);

    // 3. CarPlayStandby DeviceList multi-detent clamp (2 phones + "Pair New iPhone" => max_idx = 2)
    eng.standby_mode = StandbyMode::DeviceList;
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t + 0.21);
    assert_eq!(eng.frame().screen, Screen::CarPlayStandby);
    eng.handle_input(KodoInput::CommanderRotate(5), t + 0.22);
    assert_eq!(eng.frame().standby_row_idx, 2);
    eng.handle_input(KodoInput::CommanderRotate(-5), t + 0.24);
    assert_eq!(eng.frame().standby_row_idx, 0);
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.26);

    // 4. Settings Rail & Pane multi-detent clamp
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t + 0.28);
    let last_cat = eng.settings.len() - 1;
    eng.handle_input(KodoInput::CommanderRotate(8), t + 0.30);
    assert_eq!(eng.frame().set_cat_idx, last_cat);
    eng.handle_input(KodoInput::CommanderRotate(-8), t + 0.32);
    assert_eq!(eng.frame().set_cat_idx, 0);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.34);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
    let last_row = eng.settings[0].rows.len() - 1;
    eng.handle_input(KodoInput::CommanderRotate(10), t + 0.36);
    assert_eq!(eng.frame().set_row_idx, last_row);
    eng.handle_input(KodoInput::CommanderRotate(-10), t + 0.38);
    assert_eq!(eng.frame().set_row_idx, 0);
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.40);

    // 5. Post-UsbOsBundlePrompt dismissal via Cancel Push, Back, Home, and Touch (including
    //    async popup opening mid-Home finger drag!) -> immediate single- & multi-tick Home scroll!
    eng.set_system_lifecycle(SystemLifecycleUiState::default());
    let dismiss_modes: [(&str, u8); 4] = [
        ("push-cancel", 0),
        ("back", 1),
        ("home", 2),
        ("touch-cancel", 3),
    ];
    for (tag, mode) in dismiss_modes {
        let bundle = UsbOsBundleUi::new("Greenlight", "2.1.0", tag, true);
        // Simulate an active Home drag interrupted by USB insertion on the first pass.
        if mode == 0 {
            eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Down,
                    x: 400.0,
                    y: 260.0,
                },
                t,
            );
            eng.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Move,
                    x: 340.0,
                    y: 260.0,
                },
                t + 0.016,
            );
            assert!(eng.home_dragging);
        }
        eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t + 0.02);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::UsbOsBundlePrompt { bundle })
        );
        assert!(
            !eng.home_dragging,
            "open_confirm must clear any in-flight Home finger drag"
        );
        t = step_frames(&mut eng, 10, 1.0 / 60.0, t + 0.03);
        match mode {
            0 => eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t),
            1 => eng.handle_input(KodoInput::KeyPress(HardKey::Back), t),
            2 => eng.handle_input(KodoInput::KeyPress(HardKey::Home), t),
            _ => {
                eng.handle_input(
                    KodoInput::Touch {
                        kind: TouchEventKind::Down,
                        x: 560.0,
                        y: 162.0,
                    },
                    t,
                );
                eng.handle_input(
                    KodoInput::Touch {
                        kind: TouchEventKind::Up,
                        x: 560.0,
                        y: 162.0,
                    },
                    t + 0.02,
                );
            }
        }
        assert!(
            eng.frame().confirm_active.is_none(),
            "mode={tag} must dismiss UsbOsBundlePrompt"
        );
        // Immediately rotate across all 5 stops with single- and multi-detent deltas!
        eng.handle_input(KodoInput::CommanderRotate(1), t + 0.03);
        assert_eq!(eng.frame().home_idx, 1, "mode={tag} +1");
        eng.handle_input(KodoInput::CommanderRotate(1), t + 0.05);
        assert_eq!(eng.frame().home_idx, 2, "mode={tag} +1 -> 2");
        eng.handle_input(KodoInput::CommanderRotate(1), t + 0.07);
        assert_eq!(eng.frame().home_idx, 3, "mode={tag} +1 -> 3");
        eng.handle_input(KodoInput::CommanderRotate(1), t + 0.08);
        assert_eq!(eng.frame().home_idx, 4, "mode={tag} +1 -> 4");
        eng.handle_input(KodoInput::CommanderRotate(-5), t + 0.09);
        assert_eq!(eng.frame().home_idx, 0, "mode={tag} -5 -> 0");
        eng.handle_input(KodoInput::CommanderRotate(6), t + 0.11);
        assert_eq!(eng.frame().home_idx, 4, "mode={tag} +6 -> 4");
        eng.handle_input(KodoInput::CommanderRotate(-4), t + 0.13);
        assert_eq!(eng.frame().home_idx, 0, "mode={tag} -4 -> 0");
        t = step_frames(&mut eng, 40, 1.0 / 60.0, t + 0.15);
        assert!((eng.frame().home_scroll - 0.0).abs() < 0.05);
        eng.handle_input(KodoInput::UsbOsBundleChanged(None), t);
    }
}

#[test]
fn walkup_bug1_and_bug4_live_usb_try_mode_suppresses_usb_popup_and_uses_exit_try_mode() {
    let mut eng = KodoEngine::new_live();
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. Default installed/normal mode shows unified "Boot Options…" at the bottom of System!
    let sys_idx = eng.category_index(SettingCategoryId::System).unwrap();
    let bottom_sys_row = |e: &KodoEngine| -> (SettingRowId, String) {
        let r = e.settings[sys_idx].rows.last().unwrap();
        (r.id, r.label_str().to_owned())
    };
    assert_eq!(
        bottom_sys_row(&eng),
        (SettingRowId::SystemBootOptions, "Boot Options…".to_owned())
    );
    assert!(
        eng.find_setting_row(SettingRowId::SystemRebootStock)
            .is_none()
    );

    // 2. Enabling live-USB Try mode switches Settings -> System bottom row to "Return to Mazda Connect"
    //    AND suppresses UsbOsBundlePrompt (Bug #1 defense-in-depth)!
    let bundle = UsbOsBundleUi::new("Greenlight", "2.1.0", "fp-try-stick", true);
    eng.set_system_lifecycle(SystemLifecycleUiState {
        live_usb_try: true,
        vehicle_parked: true,
        ..SystemLifecycleUiState::default()
    });
    assert_eq!(
        bottom_sys_row(&eng),
        (
            SettingRowId::SystemRebootStock,
            "Return to Mazda Connect".to_owned()
        )
    );
    assert!(
        eng.find_setting_row(SettingRowId::SystemBootOptions)
            .is_none()
    );
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t);
    assert!(
        eng.frame().confirm_active.is_none(),
        "live_usb_try must suppress UsbOsBundlePrompt"
    );

    // 3. Activating Return to Mazda Connect opens ConfirmKind::RebootToStock and emits RequestRebootToStock
    //    with ZERO transient half-second "Returning to Mazda Connect…" flash!
    let _ = eng.drain_actions().count();
    eng.activate_settings_action(SettingsRowAction::RebootToStock);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::RebootToStock));
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.02);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04);
    assert!(eng.frame().confirm_active.is_none());
    assert!(
        eng.frame().status_notice.is_empty(),
        "happy-path Return to Mazda Connect must not flash transient Restarting notice: {:?}",
        eng.frame().status_notice.as_str()
    );
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestRebootToStock]
    );

    // 4. Turning live_usb_try off restores "Boot Options…" and allows UsbOsBundlePrompt;
    //    flipping set_live_usb_try(true) while UsbOsBundlePrompt is open auto-dismisses it!
    eng.set_live_usb_try(false);
    assert_eq!(
        bottom_sys_row(&eng),
        (SettingRowId::SystemBootOptions, "Boot Options…".to_owned())
    );
    eng.handle_input(KodoInput::UsbOsBundleChanged(Some(bundle)), t + 0.10);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { bundle })
    );
    eng.set_live_usb_try(true);
    assert!(eng.frame().confirm_active.is_none());
    assert_eq!(
        bottom_sys_row(&eng),
        (
            SettingRowId::SystemRebootStock,
            "Return to Mazda Connect".to_owned()
        )
    );
    let _ = t;
}

#[test]
fn new_bt_device_paired_exits_pairing_ui_and_arms_instant_carplay_launch() {
    // 1. In-Place Home Pairing Horizon: brand-new phone paired closes horizon cleanly (zero
    //    duplicate CancelBtPairing action) and arms instant CarPlay foreground launch!
    let mut eng = KodoEngine::new_live();
    let mut t = 0.0;
    t = step_frames(&mut eng, 60, 1.0 / 60.0, t);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert!(eng.frame().pairing_horizon_open);
    assert!(eng.frame().pairing_active);
    let _ = eng.drain_actions().count();

    eng.set_paired_devices(&[PairedDeviceUi::new("New iPhone", false, true)]);
    eng.on_new_bt_device_paired();
    assert!(!eng.frame().pairing_active);
    assert!(!eng.frame().pairing_expired);
    assert!(!eng.frame().pairing_horizon_open);
    assert!(!eng.frame().device_horizon_open);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(
        eng.drain_actions().next().is_none(),
        "on_new_bt_device_paired must not emit a duplicate CancelBtPairing action"
    );

    // Arriving CarPlay session holds crisp until first IDR, then sweeps into foreground!
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.5);
    assert!(eng.is_pending_carplay_foreground());
    assert_eq!(eng.frame().screen, Screen::Home);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t + 0.6);
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // 2. CarPlayStandby::Pairing: switches cleanly to StandbyMode::DeviceList without interrupting Reverse.
    let mut standby = KodoEngine::new_live();
    standby.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), 0.1);
    standby.set_pairing_state(true, 110.0, false, "Mazda Greenlight");
    assert_eq!(standby.frame().standby_mode, StandbyMode::Pairing);
    standby.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.2);
    assert_eq!(standby.frame().screen, Screen::Reverse);
    standby.set_paired_devices(&[PairedDeviceUi::new("Passenger iPhone", false, true)]);
    standby.on_new_bt_device_paired();
    assert_eq!(standby.frame().screen, Screen::Reverse);
    assert!(!standby.frame().pairing_active);
    standby.handle_input(KodoInput::ReverseChanged { engaged: false }, 0.3);
    assert_eq!(standby.frame().screen, Screen::CarPlayStandby);
    assert_eq!(standby.frame().standby_mode, StandbyMode::DeviceList);
}

#[test]
fn two_phone_hotswap_shows_connected_phone_a_and_connecting_phone_b_simultaneously() {
    let mut eng = KodoEngine::new_live();
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // Phone A holds live Wireless CarPlay (iOS DISABLE_BLUETOOTH dropped its BT ACL),
    // while driver initiates hot-swap to Phone B (connecting = true).
    eng.handle_input(
        KodoInput::CarPlayDeviceName(StackStr::from_str_trunc("Phone A")),
        t,
    );
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.02);
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Phone A", false, false),
        PairedDeviceUi::new("Phone B", false, true),
    ]);

    assert!(eng.is_device_carplay_connected(0));
    assert!(!eng.is_device_carplay_connecting(0));
    assert!(!eng.is_device_carplay_connected(1));
    assert!(
        eng.is_device_carplay_connecting(1),
        "2-phone hot-swap must keep Phone B in Connecting… state while Phone A is still live"
    );

    let cp_idx = eng.category_index(SettingCategoryId::CarPlay).unwrap();
    let rows = &eng.settings_cats()[cp_idx].rows;
    assert!(matches!(
        rows[CARPLAY_PAIRED_START].kind,
        SettingKind::Action { hint, .. } if hint.as_str() == "Connected  ›"
    ));
    assert!(matches!(
        rows[CARPLAY_PAIRED_START + 1].kind,
        SettingKind::Action { hint, .. } if hint.as_str() == "Connecting…"
    ));

    // A stray raw BlueZ ACL on Phone B (connected=true, connecting=false) while Phone A is live
    // CarPlay MUST NOT falsely label Phone B as Connecting… or Connected!
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Phone A", false, false),
        PairedDeviceUi::new("Phone B", true, false),
    ]);
    assert!(eng.is_device_carplay_connected(0));
    assert!(!eng.is_device_carplay_connected(1));
    assert!(!eng.is_device_carplay_connecting(1));
}

#[test]
fn walkup4_bt_handoff_10s_hold_prevents_strobe_and_settings_inline_cancel_vs_disconnect() {
    let mut eng = KodoEngine::new_live();
    let mut t = step_frames(&mut eng, 20, 1.0 / 60.0, 0.0);

    // 1. Raw BlueZ ACL up while !carplay_live: Settings -> Phones inline action 0 MUST emit
    //    CancelBtConnect (NEVER DisconnectPairedDevice, which would arm indefinite suppression!).
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", true, false)]);
    assert!(!eng.is_device_carplay_connected(0));
    assert!(eng.is_device_carplay_connecting(0));
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        t + 0.01,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.02); // Rail -> Pane row 0 (Pair New)
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.03); // Phone 0
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04); // Expand inline
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.05); // Action 0 = Cancel Connection
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::CancelBtConnect],
        "pre-CarPlay BT ACL inline action 0 must cancel connecting, never disconnect!"
    );
    assert!(!eng.is_device_carplay_connecting(0));

    // 2. Explicit Connect -> arms 10 s connecting_hold; subsequent idle BT event (connected=false,
    //    connecting=false) MUST stay Connecting without strobing back to Paired!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.06); // Re-expand
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.07); // Action 0 = Connect
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::ConnectPairedDevice(0)]
    );
    assert!(eng.is_device_carplay_connecting(0));
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, false)]);
    assert!(
        eng.is_device_carplay_connecting(0),
        "10 s handoff hold must survive BT snapshot without strobing back to Paired"
    );

    // Cancel during handoff hold clears hold immediately and emits CancelBtConnect!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.08);
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.09);
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::CancelBtConnect]
    );
    assert!(!eng.is_device_carplay_connecting(0));

    // 3. Automatic BT ACL connected -> disconnected drop while !carplay_live (iOS Wi-Fi handoff)
    //    arms 10 s handoff hold, stays steady across 9 s, and expires calmly to Paired after 10 s!
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", true, false)]);
    assert!(eng.is_device_carplay_connecting(0));
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, false)]);
    assert!(
        eng.is_device_carplay_connecting(0),
        "BT ACL drop during Wi-Fi handoff must arm 10 s hold (0 strobe)"
    );
    t = step_frames(&mut eng, 540, 1.0 / 60.0, t + 0.10); // +9.0 s
    assert!(
        eng.is_device_carplay_connecting(0),
        "handoff hold must remain active at 9.0 s"
    );
    t = step_frames(&mut eng, 70, 1.0 / 60.0, t); // +1.17 s -> past 10.0 s
    assert!(
        !eng.is_device_carplay_connecting(0),
        "handoff hold must settle calmly back to Paired after 10.0 s timeout"
    );

    // 4. CarPlayFault immediately clears an active handoff hold!
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", true, false)]);
    eng.set_paired_devices(&[PairedDeviceUi::new("Alex's iPhone", false, false)]);
    assert!(eng.is_device_carplay_connecting(0));
    eng.handle_input(
        KodoInput::CarPlayFault(Some(StackStr::from_str_trunc("Wi-Fi Fault"))),
        t + 0.02,
    );
    assert!(!eng.is_device_carplay_connecting(0));

    // 5. P1-2 Fail-Loudly: Bluetooth pairing failure (`CarPlayFault(Some(...))`) while on the
    //    in-place Pairing Horizon MUST exit Pairing Horizon cleanly back to Home Stop 0 so the
    //    amber "CarPlay Unavailable" + fault banner surfaces loudly (and never interrupts Reverse!).
    let mut fail_eng = KodoEngine::new_live();
    let mut ft = step_frames(&mut fail_eng, 30, 1.0 / 60.0, 0.0);
    fail_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ft); // 0 phones -> Pairing Horizon
    assert!(fail_eng.frame().pairing_horizon_open);
    assert!(fail_eng.frame().pairing_active);

    fail_eng.handle_input(
        KodoInput::CarPlayFault(Some(StackStr::from_str_trunc(
            "Bluetooth adapter unavailable",
        ))),
        ft + 0.1,
    );
    ft = step_frames(&mut fail_eng, 40, 1.0 / 60.0, ft + 0.1);
    assert!(
        !fail_eng.frame().pairing_horizon_open,
        "BT pairing fault must exit Pairing Horizon loudly instead of stranding blank instructions"
    );
    assert!(!fail_eng.frame().pairing_active);
    assert!(!fail_eng.frame().pairing_expired);
    assert_eq!(fail_eng.frame().screen, Screen::Home);
    assert_eq!(fail_eng.frame().home_idx, HOME_STOP_CARPLAY);
    assert_eq!(fail_eng.frame().carplay_status, CarPlayLinkStatus::Fault);
    assert_eq!(
        fail_eng.frame().carplay_fault_reason.as_str(),
        "Bluetooth adapter unavailable"
    );

    // Same fault during active FMVSS 111 Reverse clears pairing state without leaving Screen::Reverse!
    fail_eng.handle_input(KodoInput::CarPlayFault(None), ft + 0.05);
    fail_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ft + 0.10);
    assert!(fail_eng.frame().pairing_horizon_open);
    fail_eng.handle_input(KodoInput::ReverseChanged { engaged: true }, ft + 0.15);
    assert_eq!(fail_eng.frame().screen, Screen::Reverse);
    fail_eng.handle_input(
        KodoInput::CarPlayFault(Some(StackStr::from_str_trunc("hci0 down"))),
        ft + 0.20,
    );
    assert_eq!(fail_eng.frame().screen, Screen::Reverse);
    assert!(!fail_eng.frame().pairing_horizon_open);
    assert!(!fail_eng.frame().pairing_active);
}

#[test]
fn wave8_unified_carplay_entry_from_settings_cold_idr_grace_and_stateful_return() {
    let mut eng = wake_engine();
    let mut t = 2.0;
    eng.disarm_boot_auto_launch();
    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);

    // Navigate deep into Settings -> Display -> Pane -> Row 2 (leaving home_idx at 1 beforehand
    // to prove stateful CarPlay return preserves both Settings subpage AND home_idx!).
    eng.handle_input(KodoInput::CommanderRotate(1), t); // Home Stop 1
    assert_eq!(eng.frame().home_idx, 1);
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t + 0.01);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Display),
        t + 0.02,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.03); // Enter Pane
    eng.handle_input(KodoInput::CommanderRotate(2), t + 0.04); // Row 2
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t + 0.05);
    assert_eq!(eng.frame().screen, Screen::Settings);
    let saved_cat = eng.frame().set_cat_idx;
    let saved_zone = eng.frame().set_zone;
    let saved_row = eng.frame().set_row_idx;
    assert_eq!(saved_zone, SettingsZone::Pane);
    assert_eq!(saved_row, 2);

    // 1. Hot unified entry from Settings -> CarPlay: recedes Settings rail+pane (-130 px, +0.14 rad)
    //    and dissolves alpha 1 -> 0 over p in 0..0.55 on the symmetric 320 ms easeOutCubic timeline!
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(eng.frame().cp_enter_from, Some(Screen::Settings));

    t = step_frames(&mut eng, 3, 1.0 / 60.0, t); // ~50 ms -> p ~ 0.40 (mid-dissolve)
    let f_mid = eng.frame();
    assert!(
        (f_mid.cp_w - f_mid.cp_unblur).abs() < 1e-4,
        "cp_w ({}) and cp_unblur ({}) must move on one locked unified timeline",
        f_mid.cp_w,
        f_mid.cp_unblur
    );
    assert!(f_mid.cp_unblur > 0.30 && f_mid.cp_unblur < 0.55);
    assert!(f_mid.cp_enter_plane_alpha > 0.05 && f_mid.cp_enter_plane_alpha < 0.95);
    assert!(
        f_mid.pose_set_rail.pos[2] < -20.0 && f_mid.pose_set_pane.pos[2] < -20.0,
        "outgoing Settings rail & pane must recede smoothly into Z"
    );
    assert!(
        f_mid.pose_set_rail.rot[0] > 0.03 && f_mid.pose_set_pane.rot[0] > 0.03,
        "outgoing Settings rail & pane must hinge forward (+0.14 rad * p)"
    );
    assert_eq!(
        f_mid.screen_w[1], 1.0,
        "outgoing plane weight stays pinned while dissolving"
    );

    // Past p >= 0.55 (~117 ms): outgoing plane alpha hits 0.0 and screen_w[1] snaps to 0.0!
    t = step_frames(&mut eng, 4, 1.0 / 60.0, t);
    assert!(eng.frame().cp_unblur >= 0.55);
    assert_eq!(eng.frame().cp_enter_plane_alpha, 0.0);
    assert_eq!(eng.frame().screen_w[1], 0.0);

    // Settled at >= 320 ms: cp_enter_from clears cleanly
    t = step_frames(&mut eng, 14, 1.0 / 60.0, t);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);
    assert_eq!(eng.frame().cp_enter_from, None);

    // 2. Stateful ToggleReturnFromCarPlay restores exact Settings -> Display -> Pane -> Row 2!
    eng.handle_input(KodoInput::ToggleReturnFromCarPlay, t);
    t = step_frames(&mut eng, 22, 1.0 / 60.0, t);
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert_eq!(eng.frame().set_cat_idx, saved_cat);
    assert_eq!(eng.frame().set_zone, saved_zone);
    assert_eq!(eng.frame().set_row_idx, saved_row);
    assert_eq!(eng.frame().home_idx, 1);

    // 3. Wave 12: Cold IDR wait stays CRISP at 1.0 alpha (zero 0.35 dim-and-freeze!),
    //    then immediately sweeps ONE unbroken 320 ms easeOutCubic once CarPlayVideoReady(true) arrives!
    eng.handle_input(KodoInput::CarPlayVideoReady(false), t);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    t = step_frames(&mut eng, 18, 1.0 / 60.0, t); // 300 ms -> still calm 1.0
    assert!((eng.frame().cp_enter_plane_alpha - 1.0).abs() < 1e-4);
    assert_eq!(eng.frame().cp_unblur, 0.0);

    t = step_frames(&mut eng, 36, 1.0 / 60.0, t); // 900 ms -> STILL crisp 1.0 (zero 0.35 dim!)
    assert!(
        (eng.frame().cp_enter_plane_alpha - 1.0).abs() < 1e-4,
        "Wave 12 cold IDR wait must stay crisp at 1.0 alpha (zero 0.35 dim!), got {}",
        eng.frame().cp_enter_plane_alpha
    );
    assert_eq!(eng.frame().cp_unblur, 0.0);

    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    t = step_frames(&mut eng, 3, 1.0 / 60.0, t);
    assert!(eng.frame().cp_unblur > 0.30);
    assert!(eng.frame().cp_enter_plane_alpha > 0.05 && eng.frame().cp_enter_plane_alpha < 0.95);
    let _ = step_frames(&mut eng, 18, 1.0 / 60.0, t);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);
    assert_eq!(eng.frame().cp_enter_from, None);
}

#[test]
fn wave12_symmetric_320ms_carplay_transitions_3d_pose_all_screens_and_midflight_reversal() {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 1.0;

    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    t = step_frames(&mut eng, 25, dt, t);

    // 1. Verify symmetric 320 ms easeOutCubic entry AND exit 3D Z/Y/pitch glide across ALL 4 native screens!
    for screen in [Screen::Home, Screen::Settings, Screen::Fm, Screen::Maps] {
        eng.handle_input(KodoInput::GoScreen(screen), t);
        t = step_frames(&mut eng, 25, dt, t);
        assert_eq!(eng.frame().screen, screen);

        // Entry: Native -> CarPlay
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
        assert_eq!(eng.frame().cp_enter_from, Some(screen));
        t = step_frames(&mut eng, 4, dt, t); // 66.7 ms (~0.50 progress)
        let f_in = eng.frame().clone();
        let in_pose = match screen {
            Screen::Home => f_in.pose_home,
            Screen::Settings => f_in.pose_set_pane,
            Screen::Fm => f_in.pose_fm,
            Screen::Maps => f_in.pose_maps,
            _ => unreachable!(),
        };
        assert!(
            in_pose.pos[2] < -40.0 && in_pose.rot[0] > 0.05,
            "{screen:?} -> CarPlay entry must recede Z & pitch forward, got pos={:?} rot={:?}",
            in_pose.pos,
            in_pose.rot
        );
        t = step_frames(&mut eng, 18, dt, t); // settle >= 320 ms
        assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);
        assert_eq!(eng.frame().cp_enter_from, None);

        // Exit: CarPlay -> Native (exact mirror via `cp_exit_to`!)
        eng.handle_input(KodoInput::GoScreen(screen), t);
        assert_eq!(eng.frame().cp_exit_to, Some(screen));
        assert!(
            (eng.frame().cp_w - 1.0).abs() < 1e-4,
            "CarPlay -> {screen:?} exit must start smoothly at cp_w=1.0"
        );
        t = step_frames(&mut eng, 4, dt, t); // 66.7 ms -> cp_w ~ 0.50
        let f_out = eng.frame().clone();
        let out_pose = match screen {
            Screen::Home => f_out.pose_home,
            Screen::Settings => f_out.pose_set_pane,
            Screen::Fm => f_out.pose_fm,
            Screen::Maps => f_out.pose_maps,
            _ => unreachable!(),
        };
        assert!(
            f_out.cp_w > 0.40 && f_out.cp_w < 0.65,
            "CarPlay -> {screen:?} exit at 67 ms must follow 320 ms easeOutCubic, got cp_w={}",
            f_out.cp_w
        );
        assert!(
            out_pose.pos[2] < -40.0 && out_pose.rot[0] > 0.05,
            "CarPlay -> {screen:?} exit must glide symmetrically from -130 px / +0.14 rad, got pos={:?} rot={:?}",
            out_pose.pos,
            out_pose.rot
        );
        t = step_frames(&mut eng, 18, dt, t); // settle >= 320 ms
        assert_eq!(eng.frame().cp_w, 0.0);
        assert_eq!(eng.frame().cp_exit_to, None);
        let settled_pose = match screen {
            Screen::Home => eng.frame().pose_home,
            Screen::Settings => eng.frame().pose_set_rail,
            Screen::Fm => eng.frame().pose_fm,
            Screen::Maps => eng.frame().pose_maps,
            _ => unreachable!(),
        };
        assert!(
            settled_pose.pos[2].abs() < 0.5 && settled_pose.rot[0].abs() < 0.005,
            "Settled {screen:?} pose must return to (0,0), got {:?}",
            settled_pose
        );
    }

    // 2. Mid-flight reversal: CarPlay -> Settings reversed at 50% back to CarPlay continues smoothly!
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    t = step_frames(&mut eng, 22, dt, t);
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    t = step_frames(&mut eng, 4, dt, t);
    let mid_cp_w = eng.frame().cp_w;
    assert!(mid_cp_w > 0.35 && mid_cp_w < 0.70);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    assert!(
        (eng.frame().cp_unblur - mid_cp_w).abs() < 0.05,
        "mid-flight reversal must preserve visual continuity (mid_cp_w={mid_cp_w}, cp_unblur={})",
        eng.frame().cp_unblur
    );
    t = step_frames(&mut eng, 22, dt, t);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);

    // 3. Explicit cold-IDR safety timeout (4.0 s): returns safely to outgoing screen AND emits
    //    `KodoAction::ReturnFromCarPlay` so `GuestSubsystems` restores `Entity::Accessory`!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    t = step_frames(&mut eng, 22, dt, t);
    eng.handle_input(KodoInput::CarPlayVideoReady(false), t);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    let _ = eng.drain_actions().count();
    t = step_frames(&mut eng, 180, dt, t); // 3.0 s < 4.0 s -> still crisp at 1.0 alpha
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!((eng.frame().cp_enter_plane_alpha - 1.0).abs() < 1e-4);
    t = step_frames(&mut eng, 70, dt, t); // > 4.0 s -> aborts back to Settings cleanly
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert_eq!(eng.frame().cp_enter_from, None);
    assert!(
        eng.drain_actions()
            .any(|a| a == KodoAction::ReturnFromCarPlay),
        "4.0 s cold-IDR abort MUST emit KodoAction::ReturnFromCarPlay so daemon yields Entity::Accessory"
    );
    let _ = t;
}

#[test]
fn wave12_device_dive_vertical_touch_swipe_down_up_overscroll_and_guards() {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 1.0;

    // 1. With < 2 paired phones, vertical swipe-up on Home Stop 0 MUST NOT open Device Horizon.
    eng.set_paired_devices(&[PairedDeviceUi::new("Only iPhone", false, false)]);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 340.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 402.0,
            y: 230.0,
        },
        t + 0.05,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 402.0,
            y: 230.0,
        },
        t + 0.08,
    );
    t = step_frames(&mut eng, 10, dt, t + 0.1);
    assert!(!eng.frame().device_horizon_open);
    assert_eq!(eng.frame().dive_s, 0.0);

    // 2. With 2+ paired phones:
    //    - Swiping DOWN (`dy > 0`) on Home Stop 0 MUST NOT open Device Horizon (Wave 14 Item #7!).
    //    - Natural swipe-UP (`dy < 0`) tracks 1:1 (`-dy / 160`) EVEN ACROSS 60 Hz `step()` ticks,
    //      overscrolls with rubber band into `(1.0, 1.08]`, and commits open past 0.35 (56 px)!
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("Work iPhone", false, false),
    ]);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 140.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 402.0,
            y: 260.0,
        },
        t + 0.05,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 402.0,
            y: 260.0,
        },
        t + 0.08,
    );
    assert!(
        !eng.frame().device_horizon_open && eng.frame().dive_s == 0.0,
        "downward swipe on Home Stop 0 must NOT open Device Horizon (natural direction is swipe UP)"
    );

    t += 0.10;
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 340.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 402.0,
            y: 260.0,
        },
        t + 0.05,
    ); // -80 px -> 0.50
    // Step 3 live 60 Hz frames MID-DRAG: `dive_s` MUST stay 1:1 pinned at 0.50 (never snap to 0.0)!
    t = step_frames(&mut eng, 3, dt, t + 0.05);
    assert!(
        (eng.frame().dive_s - 0.50).abs() < 0.02,
        "80 px upward swipe must stay 1:1 pinned at dive_s ~ 0.50 across 60 Hz step(), got {}",
        eng.frame().dive_s
    );
    // Overscroll upward past 160 px -> rubber-banded into (1.0, 1.08] and preserved across 60 Hz step()!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 402.0,
            y: 100.0,
        },
        t + 0.05,
    );
    t = step_frames(&mut eng, 2, dt, t + 0.05);
    assert!(
        eng.frame().dive_s > 1.00 && eng.frame().dive_s <= 1.08,
        "overscroll up must rubber-band into (1.0, 1.08] across 60 Hz step(), got {}",
        eng.frame().dive_s
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 402.0,
            y: 100.0,
        },
        t + 0.02,
    );
    assert!(
        eng.frame().device_horizon_open,
        "releasing upward swipe after 60 Hz step() must commit Device Horizon open"
    );
    t = step_frames(&mut eng, 30, dt, t + 0.05);
    assert!((eng.frame().dive_s - 1.0).abs() < 0.02);

    // 3. Natural swipe-DOWN inside Device Horizon pulls Home back down (`dive_s: 1 -> 0`),
    //    cancels if small, and commits closed past <= 0.65!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 140.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 400.0,
            y: 170.0,
        },
        t + 0.25,
    ); // slow +30 px -> 0.81
    t = step_frames(&mut eng, 2, dt, t + 0.25);
    assert!(eng.frame().dive_s > 0.75 && eng.frame().dive_s < 0.90);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 170.0,
        },
        t + 0.10,
    );
    assert!(
        eng.frame().device_horizon_open,
        "small slow downward drag must cancel back open"
    );
    t = step_frames(&mut eng, 25, dt, t + 0.15);

    // Full downward swipe across 60 Hz step() closes Device Horizon cleanly
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 120.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 400.0,
            y: 340.0,
        },
        t + 0.12,
    ); // +220 px -> rubber-band < 0
    t = step_frames(&mut eng, 2, dt, t + 0.12);
    assert!(
        eng.frame().dive_s < 0.0 && eng.frame().dive_s >= -0.08,
        "overscroll down must rubber-band into [-0.08, 0.0) across 60 Hz step(), got {}",
        eng.frame().dive_s
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 340.0,
        },
        t + 0.02,
    );
    assert!(
        !eng.frame().device_horizon_open,
        "releasing swipe-down after 60 Hz step() must close Device Horizon"
    );
    t = step_frames(&mut eng, 30, dt, t + 0.05);
    assert!(eng.frame().dive_s.abs() < 0.02);

    // 4. P2-1: Tapping bottom Home 4-bead indicator onto Stop 1..3 clears `pending_carplay_foreground`!
    eng.arm_pending_carplay_foreground();
    assert!(eng.is_pending_carplay_foreground());
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 472.0,
            y: 430.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 472.0,
            y: 430.0,
        },
        t + 0.03,
    );
    assert_eq!(eng.frame().home_idx, HOME_STOP_SETTINGS);
    assert!(!eng.is_pending_carplay_foreground());
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), t + 0.05);
    t = step_frames(&mut eng, 30, dt, t + 0.06);

    // 5. Reverse engagement during an active DeviceDive drag cleanly clears `dive_dragging`!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 340.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 400.0,
            y: 260.0,
        },
        t + 0.05,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.06);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.10);
    t = step_frames(&mut eng, 30, dt, t + 0.12);
    assert!(eng.frame().dive_s.abs() < 0.02);
    let _ = t;
}

#[test]
fn wave12_settings_left_right_always_switches_tabs_clamped_and_exits_adjust_and_phone_expand() {
    let mut eng = wake_engine();
    let t = 1.0;

    eng.set_paired_devices(&[
        PairedDeviceUi::new("Phone A", false, false),
        PairedDeviceUi::new("Phone B", false, false),
    ]);
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    let cat_count = eng.settings_cats().len();
    assert!(cat_count >= 4);

    // 1. In Rail zone: Right/Left switches tabs clamped (no wrap!) and stays in Rail.
    assert_eq!(eng.frame().set_zone, SettingsZone::Rail);
    assert_eq!(eng.frame().set_cat_idx, 0);
    eng.handle_input(KodoInput::KeyPress(HardKey::Left), t + 0.01);
    assert_eq!(
        eng.frame().set_cat_idx,
        0,
        "Left at tab 0 must clamp (no wrap)"
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.02);
    assert_eq!(eng.frame().set_cat_idx, 1);
    assert_eq!(eng.frame().set_zone, SettingsZone::Rail);

    // 2. Deep in Pane zone (scrolled down to row 3): Right switches tab to cat 2, resets row=0, keeps Pane!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.03);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
    eng.handle_input(KodoInput::CommanderRotate(3), t + 0.04);
    assert!(eng.frame().set_row_idx >= 2);
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.05);
    assert_eq!(eng.frame().set_cat_idx, 2);
    assert_eq!(eng.frame().set_row_idx, 0);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);

    // 3. Inside Adjust slider mode (Display -> Brightness): Right exits Adjust -> Pane & switches tab!
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Display),
        t + 0.06,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.07); // Rail -> Pane (row 0 = Brightness slider)
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.08); // Pane -> Adjust
    assert_eq!(eng.frame().set_zone, SettingsZone::Adjust);
    let disp_cat = eng.frame().set_cat_idx;
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.09);
    assert_eq!(eng.frame().set_cat_idx, disp_cat + 1);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);

    // 4. Inside Phones inline expanded row: Right/Left collapses expanded phone row & switches tab!
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        t + 0.10,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.11); // Rail -> Pane (row 0 = Pair New)
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.115); // row 1 = Phone A
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.12); // Expand Phone A
    assert_eq!(eng.frame().expanded_phone_idx, Some(0));
    let cp_cat = eng.frame().set_cat_idx;
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.13);
    assert_eq!(eng.frame().expanded_phone_idx, None);
    assert_eq!(eng.frame().set_cat_idx, cp_cat + 1);

    // 5. Right at final tab clamps without wrapping!
    for _ in 0..cat_count {
        eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.20);
    }
    assert_eq!(eng.frame().set_cat_idx, cat_count - 1);
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), t + 0.21);
    assert_eq!(
        eng.frame().set_cat_idx,
        cat_count - 1,
        "Right at last tab must clamp (no wrap)"
    );
}

#[test]
fn wave12_just_paired_hint_is_strictly_one_shot_and_clears_on_connect_expiry_cancel_or_fault() {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 1.0;

    // 1. Normal manual connect on an already-paired phone NEVER sets `just_paired_hint`!
    eng.set_paired_devices(&[PairedDeviceUi::new("Existing iPhone", false, false)]);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert!(!eng.frame().just_paired_hint);

    // 2. Brand-new phone paired via `on_new_bt_device_paired_named()` sets `just_paired_hint = true`
    //    AND clears immediately on `CarPlayConnected(true)`!
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Existing iPhone", false, false),
        PairedDeviceUi::new("iPhone SE", false, true),
    ]);
    eng.on_new_bt_device_paired_named(Some("iPhone SE"));
    assert!(eng.frame().just_paired_hint);
    eng.handle_input(KodoInput::CarPlayConnected(true), t + 0.5);
    assert!(!eng.frame().just_paired_hint);

    // 3. Also clears cleanly on 10 s connecting_hold expiry if CarPlay never arrives!
    eng.handle_input(KodoInput::CarPlayConnected(false), t + 1.0);
    eng.on_new_bt_device_paired_named(Some("iPhone SE"));
    assert!(eng.frame().just_paired_hint);
    t = step_frames(&mut eng, 640, dt, t + 1.1); // > 10.0 s
    assert!(
        !eng.frame().just_paired_hint,
        "just_paired_hint must clear when connecting_hold expires"
    );

    // 4. Also clears on CarPlayFault(Some(_))!
    eng.on_new_bt_device_paired_named(Some("iPhone SE"));
    assert!(eng.frame().just_paired_hint);
    eng.handle_input(
        KodoInput::CarPlayFault(Some(StackStr::from_str_trunc("Wi-Fi Error"))),
        t + 0.1,
    );
    assert!(!eng.frame().just_paired_hint);

    // 5. P1-3: Tapping shifted "Cancel" at (400, 392) inside Device Horizon while `just_paired_hint`
    //    is active MUST cancel the BT connect cleanly (zero dead zone below y=375!).
    eng.handle_input(KodoInput::CarPlayFault(None), t + 0.2);
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Existing iPhone", false, false),
        PairedDeviceUi::new("iPhone SE", false, true),
    ]);
    eng.on_new_bt_device_paired_named(Some("iPhone SE"));
    assert!(eng.frame().just_paired_hint);
    eng.handle_input(KodoInput::KeyPress(HardKey::Down), t + 0.25);
    assert!(eng.frame().device_horizon_open);
    let _ = eng.drain_actions().count();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 392.0,
        },
        t + 0.30,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 392.0,
        },
        t + 0.34,
    );
    assert!(
        eng.drain_actions()
            .any(|a| matches!(a, KodoAction::CancelBtConnect)),
        "tapping Cancel at (400, 392) while just_paired_hint is active must emit CancelBtConnect"
    );
    assert!(!eng.frame().just_paired_hint);

    // 6. Also clears on start_pairing_horizon!
    eng.on_new_bt_device_paired_named(Some("iPhone SE"));
    assert!(eng.frame().just_paired_hint);
    eng.start_pairing_horizon(Screen::Home, false);
    assert!(!eng.frame().just_paired_hint);
}

#[test]
fn wave14_carplay_exit_to_settings_snaps_mist_cam_z_focus_and_palette_zero_replay() {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 2.0;

    // 1. Navigate to Settings -> Display -> Pane row 2 so Settings focus/palette is fully settled.
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.02); // Display
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04); // Rail -> Pane
    eng.handle_input(KodoInput::CommanderRotate(2), t + 0.06);
    t = step_frames(&mut eng, 90, dt, t + 0.08);
    let set_fx = eng.springs.focus_x.v;
    let set_fy = eng.springs.focus_y.v;
    let set_col_a = eng.frame().col_a;
    assert!((eng.springs.cam_z.v - 2.0).abs() < 0.02);

    // 2. Enter live CarPlay and settle 45 frames (`cam_z -> 0.0`):
    //    `focus_x/y` MUST NOT drift to FM (`y = 396`) while in CarPlay!
    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    t = step_frames(&mut eng, 45, dt, t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(eng.springs.cam_z.v.abs() < 0.02);
    assert!(
        (eng.springs.focus_y.v - set_fy).abs() < 2.0,
        "CarPlay must not pull focus_y toward FM (expected ~{set_fy}, got {})",
        eng.springs.focus_y.v
    );

    // 3. Long-Press Home (`ToggleReturnFromCarPlay`) back to Settings:
    //    `cam_z`, `cam_z.vel`, `focus_x/y`, and `col_a/b` MUST snap immediately to Settings values
    //    so zero `cam_z: 0 -> 2` zoom/gradient replay happens behind the CarPlay fade!
    eng.handle_input(KodoInput::ToggleReturnFromCarPlay, t);
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert_eq!(eng.springs.cam_z.v, 2.0);
    assert_eq!(eng.springs.cam_z.vel, 0.0);
    assert!((eng.springs.focus_x.v - set_fx).abs() < 1.0);
    assert!((eng.springs.focus_y.v - set_fy).abs() < 1.0);
    for (got, expected) in eng.frame().col_a.iter().zip(set_col_a.iter()) {
        assert!((got - expected).abs() < 0.02);
    }

    // Across the entire 320 ms exit glide, `cam_z` stays locked at 2.0 with zero velocity spike!
    for _ in 0..24 {
        t += dt as f64;
        eng.step(dt, t);
        assert!(
            (eng.springs.cam_z.v - 2.0).abs() < 1e-4 && eng.springs.cam_z.vel.abs() < 1e-3,
            "Settings exit must hold cam_z=2.0 with zero replay velocity (v={}, vel={})",
            eng.springs.cam_z.v,
            eng.springs.cam_z.vel
        );
    }
}

#[test]
fn wave14_pairing_screen_commander_rotate_zero_bg_ripple() {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 2.0;

    // 1. In-place Pairing Horizon: rotary scroll is a no-op -> strictly zero `ripple_energy`!
    eng.start_pairing_horizon(Screen::Home, false);
    t = step_frames(&mut eng, 20, dt, t);
    assert_eq!(eng.ripple_energy, 0.0);
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    eng.handle_input(KodoInput::CommanderRotate(-2), t + 0.02);
    assert_eq!(
        eng.ripple_energy, 0.0,
        "Commander rotate on Pairing Horizon must produce zero BG ripple"
    );

    // 2. CarPlayStandby Pairing & Fault modes: rotary scroll is a no-op -> strictly zero ripple!
    eng.exit_pairing_horizon();
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t + 0.04);
    eng.standby_mode = StandbyMode::Pairing;
    t = step_frames(&mut eng, 20, dt, t + 0.06);
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.ripple_energy, 0.0);
    eng.standby_mode = StandbyMode::Fault;
    eng.handle_input(KodoInput::CommanderRotate(-1), t + 0.02);
    assert_eq!(eng.ripple_energy, 0.0);

    // 3. Active Home screen still produces normal ripple energy on Commander rotate!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t + 0.04);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.06);
    assert_eq!(eng.ripple_energy, 1.0);
}

#[test]
fn wave14_settings_touch_scroll_exponential_momentum_preserves_highlight_and_offscreen_push_scrolls_back()
 {
    let mut eng = wake_engine();
    let dt = 1.0 / 60.0;
    let mut t = 2.0;

    // Enter Settings -> Display (7 rows, max_top = 3, max_px = 204), focus row 0 in Pane!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), t);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.02); // Display
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04); // Rail -> Pane row 0
    t = step_frames(&mut eng, 20, dt, t + 0.06);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
    assert_eq!(eng.frame().set_row_idx, 0);
    let initial_illum = match eng.settings_cats()[CAT_DISPLAY].rows[0].kind {
        SettingKind::Cycle { idx, .. } => idx,
        _ => panic!("expected Cycle row 0"),
    };

    // 1. 100 Hz upward touch-fling with a 3 ms lift-jitter micro-sample at the end:
    //    must ignore lift jitter, launch smooth exponential coast (`<= 1200 px/s`), and NEVER
    //    mutate `set_row_idx`!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 320.0,
            y: 380.0,
        },
        t,
    );
    for step in 1..=6 {
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Move,
                x: 320.0,
                y: 380.0 - (step as f32) * 14.0,
            },
            t + (step as f64) * 0.010,
        );
    }
    // 3 ms capacitive lift-jitter micro-sample (0 px displacement) right before Up!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 320.0,
            y: 380.0 - 84.0,
        },
        t + 0.063,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 320.0,
            y: 380.0 - 84.0,
        },
        t + 0.066,
    );
    assert!(
        eng.set_scroll_inertia_vy > 1_000.0 && eng.set_scroll_inertia_vy <= 1_200.0,
        "expected ~1200 px/s capped Settings coast ignoring 3 ms lift jitter, got {}",
        eng.set_scroll_inertia_vy
    );
    assert_eq!(eng.frame().set_row_idx, 0);

    // Coast to rest -> scrolled cleanly to bottom while highlight stayed on row 0 (now off-screen!).
    t = step_frames(&mut eng, 75, dt, t + 0.08);
    assert_eq!(eng.frame().set_row_idx, 0);
    assert!(
        eng.frame().set_scroll_y > 140.0,
        "exponential coast must travel past > 2 rows, got {}",
        eng.frame().set_scroll_y
    );
    assert!(eng.frame().row_screen_y < 100.0);

    // 2. Pressing Commander Push while row 0 is scrolled off-screen MUST scroll row 0 back into
    //    view instead of blindly entering Adjust / mutating an invisible setting!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);
    assert_eq!(eng.springs.set_scroll_y.target, 0.0);
    assert_eq!(
        match eng.settings_cats()[CAT_DISPLAY].rows[0].kind {
            SettingKind::Cycle { idx, .. } => idx,
            _ => unreachable!(),
        },
        initial_illum
    );
    t = step_frames(&mut eng, 45, dt, t + 0.02);
    assert!(eng.frame().set_scroll_y < 2.0);

    // 3. Pre-lift 80 ms idle pause (> 65 ms cutoff) MUST yield strictly zero coast inertia!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 320.0,
            y: 360.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 320.0,
            y: 300.0,
        },
        t + 0.030,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 320.0,
            y: 300.0,
        },
        t + 0.110, // 80 ms idle pause before lifting!
    );
    assert_eq!(
        eng.set_scroll_inertia_vy, 0.0,
        "pausing > 65 ms before lifting must zero coast velocity"
    );
}

#[test]
fn wave14_clear_pairings_lives_at_bottom_of_phones_tab_not_system() {
    let mut eng = KodoEngine::new_live();
    let check_layout = |eng: &KodoEngine, expected_phones_len: usize| {
        let phones = &eng.settings_cats()[CAT_CARPLAY].rows;
        let system = &eng.settings_cats()[CAT_SYSTEM].rows;
        assert_eq!(phones.len(), expected_phones_len);
        assert_eq!(
            phones.last().unwrap().id,
            SettingRowId::CarPlayClearPairings
        );
        assert_eq!(phones.last().unwrap().label_str(), "Clear Pairings");
        assert!(
            !system
                .iter()
                .any(|r| r.id == SettingRowId::CarPlayClearPairings
                    || r.label_str() == "Clear Pairings"),
            "Clear Pairings must NOT appear under System tab"
        );
    };

    // 0 paired phones -> Pair New Phone, Commander Home, Status, Clear Pairings (4 rows)
    check_layout(&eng, 4);

    // 3 paired phones -> Clear Pairings stays cleanly at bottom (7 rows)
    eng.set_paired_devices(&[
        PairedDeviceUi::new("Phone 1", true, false),
        PairedDeviceUi::new("Phone 2", false, false),
        PairedDeviceUi::new("Phone 3", false, false),
    ]);
    check_layout(&eng, 7);
}

#[test]
fn wave19c_double_mute_while_hud_shows_music_during_nav_latch_unmutes_cleanly() {
    let mut eng = KodoEngine::new_live();

    // Seed baseline Music volume silently (HUD hidden) while Nav is latched.
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Nav,
            level: 16,
            music_muted: false,
            show_overlay: false,
            is_user_mute: false,
        },
        0.1,
    );
    assert_eq!(eng.frame().vol_phase, VolHudPhase::Hidden);

    // Press #1 Mute while HUD is hidden & Nav latched -> HUD opens showing Music muted!
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Nav,
            level: 16,
            music_muted: true,
            show_overlay: true,
            is_user_mute: true,
        },
        1.0,
    );
    assert_ne!(eng.frame().vol_phase, VolHudPhase::Hidden);
    assert_eq!(eng.frame().vol_stream, AudioStream::Music);
    assert_eq!(eng.latched_vol_stream(), Some(AudioStream::Nav));
    assert!(eng.frame().vol_muted);
    assert!(eng.frame().music_muted);
    assert_eq!(eng.frame().vol_level, 0);

    // Press #2 Mute while HUD is STILL open displaying Music -> MUST unmute Music cleanly
    // instead of flipping the open HUD into a broken muted Nav slider at level 0!
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Nav,
            level: 16,
            music_muted: false,
            show_overlay: true,
            is_user_mute: true,
        },
        1.4,
    );
    assert_eq!(eng.frame().vol_stream, AudioStream::Music);
    assert_eq!(eng.latched_vol_stream(), Some(AudioStream::Nav));
    assert!(!eng.frame().vol_muted);
    assert!(!eng.frame().music_muted);
    assert_eq!(eng.frame().vol_level, 16);
}

#[test]
fn wave19c_touch_drag_pins_latched_vol_stream_against_background_sync() {
    let mut eng = KodoEngine::new_live();
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Nav,
            latched_stream: AudioStream::Nav,
            level: 20,
            music_muted: false,
            show_overlay: false,
            is_user_mute: false,
        },
        0.1,
    );
    // Open HUD first and step until vol_alpha > 0.35 so right-edge crescent hit-test is active.
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Nav,
            latched_stream: AudioStream::Nav,
            level: 20,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        0.5,
    );
    for i in 1..=12 {
        eng.step(1.0 / 60.0, 0.5 + (i as f64) / 60.0);
    }
    assert!(eng.frame().vol_alpha > 0.35);
    // Clear latched_vol_stream to simulate an unpinned drag start where active_audio_stream == Nav.
    eng.latched_vol_stream = None;
    let _ = eng.drain_actions().count();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 760.0,
            y: 220.0,
        },
        0.75,
    );
    assert_eq!(eng.latched_vol_stream(), Some(AudioStream::Nav));

    // Silent background VolumeUiSync changing active_audio_stream mid-drag must NOT hijack stream!
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 12,
            music_muted: false,
            show_overlay: false,
            is_user_mute: false,
        },
        0.80,
    );
    let _ = eng.drain_actions().count();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 760.0,
            y: 160.0,
        },
        0.85,
    );
    let actions: Vec<_> = eng.drain_actions().collect();
    assert!(
        actions.iter().any(|a| matches!(
            a,
            KodoAction::SetVolume {
                stream: AudioStream::Nav,
                ..
            }
        )),
        "ongoing touch drag must remain pinned to Nav: {actions:?}"
    );
}

#[test]
fn wave20c_single_phase_reverse_exit_and_zero_transient_restarting_flash() {
    let mut eng = wake_engine();
    let mut t = 2.0;

    // 1. Pillar 2: Live CarPlay -> Reverse -> CarPlay enters UnblurringCarPlay on Frame 0 (single
    //    240 ms easeOutCubic cross-dissolve, zero 2-phase Blurring step!).
    eng.handle_input(KodoInput::CarPlayConnected(true), t);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), t);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
    t = step_frames(&mut eng, 24, 1.0 / 60.0, t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    eng.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    t = step_frames(&mut eng, 16, 1.0 / 60.0, t);
    assert_eq!(eng.frame().screen, Screen::Reverse);

    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    assert_eq!(eng.frame().rev_w, 0.0);
    // Mid-sweep progress is monotonic easeOutCubic over 240 ms and settles cleanly to Idle.
    let mut prev_p = 0.0f32;
    for _ in 0..14 {
        t += 1.0 / 60.0;
        eng.step(1.0 / 60.0, t);
        if eng.frame().reverse_exit_phase == ReverseExitPhase::UnblurringCarPlay {
            assert!(eng.frame().reverse_exit_progress > prev_p);
            prev_p = eng.frame().reverse_exit_progress;
        }
    }
    t = step_frames(&mut eng, 2, 1.0 / 60.0, t);
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!((eng.frame().cp_unblur - 1.0).abs() < 1e-4);

    // 2. Pillar 2 edge case: CarPlay disconnects while in Reverse -> exits cleanly into Home
    //    via single-phase DissolvingToNative (never stuck in HoldingCarPlay!).
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    t = step_frames(&mut eng, 16, 1.0 / 60.0, t);
    eng.handle_input(KodoInput::CarPlayVideoReady(false), t);
    eng.handle_input(KodoInput::CarPlayConnected(false), t);
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(
        eng.frame().reverse_exit_phase,
        ReverseExitPhase::DissolvingToNative
    );
    t = step_frames(&mut eng, 1, 1.0 / 60.0, t);
    assert!((eng.frame().screen_w[0] - 1.0).abs() < 1e-4);
    t = step_frames(&mut eng, 15, 1.0 / 60.0, t);
    assert_eq!(eng.frame().reverse_exit_phase, ReverseExitPhase::Idle);

    // 3. Pillar 3: Boot Options & RebootToStock emit their KodoAction cleanly with ZERO transient
    //    "Opening Boot Options…" / "Restarting to Mazda Connect…" flash, while interlocks STILL show!
    eng.set_system_lifecycle(SystemLifecycleUiState::default()); // parked, no interlocks
    let _ = eng.drain_actions().count();
    eng.activate_settings_action(SettingsRowAction::BootOptions);
    assert!(
        eng.frame().status_notice.is_empty(),
        "BootOptions must not flash transient Opening notice: {:?}",
        eng.frame().status_notice.as_str()
    );
    assert!(matches!(
        eng.frame().lifecycle_op_visible,
        LifecycleOpState::Idle
    ));
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestEnterBootMenu]
    );

    eng.activate_settings_action(SettingsRowAction::RebootToStock);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::RebootToStock));
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.02);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.04);
    assert!(eng.frame().confirm_active.is_none());
    assert!(
        eng.frame().status_notice.is_empty(),
        "RebootToStock confirm must not flash transient Restarting notice: {:?}",
        eng.frame().status_notice.as_str()
    );
    assert!(matches!(
        eng.frame().lifecycle_op_visible,
        LifecycleOpState::Idle
    ));
    assert_eq!(
        eng.drain_actions().collect::<Vec<_>>(),
        vec![KodoAction::RequestRebootToStock]
    );

    // Safety interlock block MUST still display clear 3 s feedback (does NOT reboot!).
    eng.set_vehicle_speed_kph_x10(120);
    eng.activate_settings_action(SettingsRowAction::BootOptions);
    assert!(
        !eng.frame().status_notice.is_empty(),
        "interlock block must still display park-required notice"
    );
    assert!(eng.drain_actions().next().is_none());
}

#[test]
fn wave22b_boot_veil_lifecycle_carplay_user_inputs_timeout_modals_and_reverse() {
    let dt = 1.0 / 60.0;

    // 1. Cold boot with 0 paired phones MUST skip Boot Veil cleanly to Home.
    let mut empty = KodoEngine::new_live();
    assert!(!empty.try_arm_boot_veil());
    assert_eq!(empty.boot_veil_phase(), BootVeilPhase::Inactive);
    assert_eq!(empty.boot_veil_device_label(), "Connecting…");

    // 2. Cold boot with cached paired phone arms Boot Veil with exact device label.
    let mut eng = KodoEngine::new_live();
    eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng.try_arm_boot_veil());
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::Active);
    assert!(eng.frame().boot_veil_visible());
    assert_eq!(eng.boot_veil_device_label(), "Alexander’s iPhone");
    assert_eq!(eng.frame().boot_veil_alpha, 1.0);
    assert_eq!(eng.frame().boot_veil_scale, 1.0);

    // 3. Volume knob + right-edge Volume crescent touch drag over Boot Veil MUST NOT disarm
    //    boot_auto_launch_armed or dismiss the Boot Veil!
    let mut t = 0.0f64;
    eng.handle_input(
        KodoInput::VolumeUiSync {
            display_stream: AudioStream::Music,
            latched_stream: AudioStream::Music,
            level: 28,
            music_muted: false,
            show_overlay: true,
            is_user_mute: false,
        },
        t,
    );
    t = step_frames(&mut eng, 20, dt, t);
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::Active);
    assert!(eng.frame().boot_auto_launch_armed);
    assert_ne!(eng.frame().vol_phase, VolHudPhase::Hidden);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 720.0,
            y: 240.0,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 720.0,
            y: 220.0,
        },
        t + 0.05,
    );
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::Active);
    assert!(eng.frame().boot_auto_launch_armed);
    let _ = eng.drain_actions().count();

    // 4. Touching glass outside Volume crescent disarms boot_auto_launch_armed, dissolves Veil
    //    (140 ms, 1.00 -> 0.96 scale, 1 -> 0 alpha), and swallows matching Up without blind click!
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 240.0,
        },
        t + 0.1,
    );
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::ExitingToHome);
    assert!(!eng.frame().boot_auto_launch_armed);
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 240.0,
        },
        t + 0.15,
    );
    assert!(
        eng.drain_actions().next().is_none(),
        "dismiss tap on Boot Veil must not blindly trigger a Home Stop 0 action"
    );
    t = step_frames(&mut eng, 4, dt, t + 0.2);
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::ExitingToHome);
    assert!(eng.frame().boot_veil_alpha > 0.05 && eng.frame().boot_veil_alpha < 0.95);
    assert!(eng.frame().boot_veil_scale < 1.0 && eng.frame().boot_veil_scale >= 0.96);
    let _ = step_frames(&mut eng, 10, dt, t);
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(!eng.frame().boot_veil_visible());

    // 5. HardKey::Music & HardKey::Nav disarm auto-launch, dissolve Veil, AND jump straight to target!
    let mut eng_m = KodoEngine::new_live();
    eng_m.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_m.try_arm_boot_veil());
    eng_m.handle_input(KodoInput::KeyPress(HardKey::Music), 1.0);
    assert_eq!(eng_m.frame().screen, Screen::Fm);
    assert_eq!(eng_m.boot_veil_phase(), BootVeilPhase::ExitingToHome);
    assert!(!eng_m.frame().boot_auto_launch_armed);

    let mut eng_n = KodoEngine::new_live();
    eng_n.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_n.try_arm_boot_veil());
    eng_n.handle_input(KodoInput::KeyPress(HardKey::Nav), 1.0);
    assert_eq!(eng_n.frame().screen, Screen::Maps);
    assert_eq!(eng_n.boot_veil_phase(), BootVeilPhase::ExitingToHome);
    assert!(!eng_n.frame().boot_auto_launch_armed);

    // 6. Phone-absent 8.0 s fallback cleanly dissolves Veil to Home (never stuck on black!).
    let mut eng_to = KodoEngine::new_live();
    eng_to.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_to.try_arm_boot_veil());
    let mut t_to = 0.0f64;
    t_to = step_frames(&mut eng_to, 470, dt, t_to); // ~7.83 s
    assert_eq!(eng_to.boot_veil_phase(), BootVeilPhase::Active);
    t_to = step_frames(&mut eng_to, 15, dt, t_to); // >= 8.0 s
    assert_eq!(eng_to.boot_veil_phase(), BootVeilPhase::ExitingToHome);
    let _ = step_frames(&mut eng_to, 12, dt, t_to);
    assert_eq!(eng_to.boot_veil_phase(), BootVeilPhase::Inactive);
    assert_eq!(eng_to.frame().screen, Screen::Home);

    // 7. BlueZ `bt_ready=true && devices=[]` immediately exits Veil to Home.
    let mut eng_bt = KodoEngine::new_live();
    eng_bt.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_bt.try_arm_boot_veil());
    eng_bt.set_paired_devices(&[]);
    assert_eq!(eng_bt.boot_veil_phase(), BootVeilPhase::ExitingToHome);

    // 8. Blocking modal (USB OS bundle prompt / SSP passkey) immediately clears Veil.
    let mut eng_usb = KodoEngine::new_live();
    eng_usb.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_usb.try_arm_boot_veil());
    eng_usb.handle_input(
        KodoInput::UsbOsBundleChanged(Some(UsbOsBundleUi::new(
            "Greenlight",
            "2.2.0",
            "fp-w22b",
            true,
        ))),
        1.0,
    );
    assert_eq!(eng_usb.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(matches!(
        eng_usb.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { .. })
    ));

    // 9. CarPlay connects before first IDR (`pending_carplay_foreground`): Veil holds smooth, then
    //    first live IDR (`CarPlayVideoReady(true)`) triggers 140 ms `ExitingToCarPlay` + 320 ms unblur!
    let mut eng_cp = KodoEngine::new_live();
    eng_cp.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_cp.try_arm_boot_veil());
    let mut t_cp = step_frames(&mut eng_cp, 120, dt, 0.0);
    eng_cp.handle_input(KodoInput::CarPlayConnected(true), t_cp);
    assert!(eng_cp.is_pending_carplay_foreground());
    assert_eq!(
        eng_cp.boot_veil_phase(),
        BootVeilPhase::Active,
        "Veil must hold cleanly while waiting on first CarPlay IDR"
    );
    eng_cp.handle_input(KodoInput::CarPlayVideoReady(true), t_cp + 0.2);
    assert_eq!(eng_cp.frame().screen, Screen::CarPlay);
    assert_eq!(eng_cp.boot_veil_phase(), BootVeilPhase::ExitingToCarPlay);
    assert!(eng_cp.frame().cp_enter_from_boot_veil);
    assert_eq!(
        eng_cp.frame().cp_enter_plane_alpha,
        0.0,
        "Home plane must never flash during Veil -> CarPlay!"
    );
    // Stage A (`140 ms`): ExitingToCarPlay fades crest to pure black while holding cp_unblur == 0.0.
    t_cp = step_frames(&mut eng_cp, 5, dt, t_cp + 0.2); // 83 ms
    assert_eq!(eng_cp.boot_veil_phase(), BootVeilPhase::ExitingToCarPlay);
    assert_eq!(eng_cp.frame().cp_unblur, 0.0);
    t_cp = step_frames(&mut eng_cp, 5, dt, t_cp); // 167 ms: Stage A done, Stage B lift just started
    assert_eq!(eng_cp.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(eng_cp.frame().cp_enter_from_boot_veil);
    let _ = step_frames(&mut eng_cp, 22, dt, t_cp); // >= 320 ms Stage B: fully settled CarPlay
    assert!(!eng_cp.frame().cp_enter_from_boot_veil);
    assert!(eng_cp.frame().cp_unblur >= 0.999);

    // 10. Reverse gear preemption & return:
    //     (a) Still disconnected & < 8 s -> resumes Boot Veil cleanly!
    let mut eng_rev = KodoEngine::new_live();
    eng_rev.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_rev.try_arm_boot_veil());
    let mut t_rev = step_frames(&mut eng_rev, 60, dt, 0.0); // 1.0 s elapsed
    eng_rev.handle_input(KodoInput::ReverseChanged { engaged: true }, t_rev);
    assert_eq!(eng_rev.frame().screen, Screen::Reverse);
    t_rev = step_frames(&mut eng_rev, 120, dt, t_rev); // 2 s in Reverse (does NOT eat 8 s budget!)
    assert!((eng_rev.frame().boot_veil_elapsed_s - 1.0).abs() < 0.05);
    eng_rev.handle_input(KodoInput::ReverseChanged { engaged: false }, t_rev);
    assert_eq!(eng_rev.frame().screen, Screen::Home);
    assert_eq!(eng_rev.boot_veil_phase(), BootVeilPhase::Active);

    //     (b) CarPlay connects during Reverse -> Reverse exit goes straight to CarPlay!
    eng_rev.handle_input(KodoInput::ReverseChanged { engaged: true }, t_rev + 0.1);
    eng_rev.handle_input(KodoInput::CarPlayConnected(true), t_rev + 0.2);
    eng_rev.handle_input(KodoInput::CarPlayVideoReady(true), t_rev + 0.3);
    eng_rev.handle_input(KodoInput::ReverseChanged { engaged: false }, t_rev + 0.4);
    assert_eq!(eng_rev.frame().screen, Screen::CarPlay);
    assert_eq!(eng_rev.boot_veil_phase(), BootVeilPhase::Inactive);

    // 11. Door-Open Stealth Pre-Wake: armed during sleep, wakes directly into Boot Veil at t=0!
    let mut eng_pw = KodoEngine::new_live();
    eng_pw.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_pw.enter_cold_stealth_sleep();
    eng_pw.arm_boot_veil_for_wake();
    assert!(!eng_pw.frame().awake);
    assert_eq!(eng_pw.boot_veil_phase(), BootVeilPhase::Inactive);
    eng_pw.handle_input(KodoInput::WakeSleep { awake: true }, 2.0);
    assert!(eng_pw.frame().awake);
    assert_eq!(eng_pw.boot_veil_phase(), BootVeilPhase::Active);
    assert_eq!(eng_pw.frame().boot_veil_elapsed_s, 0.0);
}

#[test]
fn wave23b_stealth_prewake_acc_on_direct_carplay_pending_idr_veil_modal_and_reverse() {
    let dt = 1.0 / 60.0;

    // 1. Pre-wake + CarPlay live + DMABUF IDR ready -> ACC ON wakes straight into Screen::CarPlay
    //    with ZERO Home frames (`cp_enter_from_boot_veil = true`, `cp_enter_plane_alpha = 0.0`,
    //    `home_w = 0.0`, `wake = 1.0`)!
    let mut eng = KodoEngine::new_live();
    eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng.enter_cold_stealth_sleep();
    eng.arm_boot_veil_for_wake();
    assert!(!eng.frame().awake);
    assert!(eng.frame().boot_auto_launch_armed);

    eng.handle_input(KodoInput::CarPlayConnected(true), 5.8);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), 6.0);
    assert!(!eng.frame().awake);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.frame().boot_auto_launch_armed);
    assert!(eng.frame().carplay_live);
    assert!(eng.frame().carplay_video_ready);

    // ACC ON at t = 24.5 s: wakes straight into CarPlay!
    eng.handle_input(KodoInput::WakeSleep { awake: true }, 24.5);
    assert!(eng.frame().awake);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(eng.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(!eng.frame().boot_auto_launch_armed);
    assert!(!eng.is_pending_carplay_foreground());
    assert!(eng.frame().cp_enter_from_boot_veil);
    assert_eq!(eng.frame().cp_enter_start_bg_vis, 0.0);
    assert_eq!(eng.frame().cp_enter_plane_alpha, 0.0);
    assert!((eng.frame().wake - 1.0).abs() < 1e-4);
    assert_eq!(eng.frame().screen_w[0], 0.0);

    let mut t = 24.5;
    for _ in 0..24 {
        t += dt as f64;
        eng.step(dt, t);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(eng.frame().screen_w[0], 0.0);
        assert_eq!(eng.frame().cp_enter_plane_alpha, 0.0);
    }
    assert!(eng.frame().cp_unblur >= 0.999);
    assert!(eng.frame().cp_w >= 0.999);
    assert_eq!(eng.carplay_return_target.screen, Screen::Home);
    assert_eq!(eng.carplay_return_target.home_idx, HOME_STOP_CARPLAY);

    // 2. Wave 25: Pre-wake + CarPlay live WITHOUT first IDR yet -> ACC ON opens directly into
    //    dark `Screen::CarPlay` (NEVER replays Boot Veil!) with `cp_enter_from_boot_veil = true`
    //    and `cp_unblur = 0.0`, then lifts smoothly over `320 ms` once `CarPlayVideoReady(true)` binds!
    let mut eng_no_idr = KodoEngine::new_live();
    eng_no_idr.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_no_idr.enter_cold_stealth_sleep();
    eng_no_idr.arm_boot_veil_for_wake();
    eng_no_idr.handle_input(KodoInput::CarPlayConnected(true), 5.95);
    assert!(!eng_no_idr.frame().carplay_video_ready);

    eng_no_idr.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
    assert!(eng_no_idr.frame().awake);
    assert_eq!(eng_no_idr.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(!eng_no_idr.is_pending_carplay_foreground());
    assert_eq!(eng_no_idr.frame().screen, Screen::CarPlay);
    assert!(eng_no_idr.frame().cp_enter_from_boot_veil);
    assert_eq!(eng_no_idr.frame().cp_unblur, 0.0);
    assert!(!eng_no_idr.frame().boot_auto_launch_armed);

    eng_no_idr.handle_input(KodoInput::CarPlayVideoReady(true), 6.1);
    assert_eq!(eng_no_idr.frame().screen, Screen::CarPlay);
    assert_eq!(eng_no_idr.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(eng_no_idr.frame().cp_enter_from_boot_veil);
    let _ = step_frames(&mut eng_no_idr, 24, dt, 6.1);
    assert!(eng_no_idr.frame().cp_unblur >= 0.999);
    assert!(!eng_no_idr.frame().cp_enter_from_boot_veil);

    // 3. Pre-wake + CarPlay live + Reverse engaged -> FMVSS 111 Reverse wins (0 ms)!
    let mut eng_rev = KodoEngine::new_live();
    eng_rev.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_rev.enter_cold_stealth_sleep();
    eng_rev.arm_boot_veil_for_wake();
    eng_rev.handle_input(KodoInput::CarPlayConnected(true), 5.0);
    eng_rev.handle_input(KodoInput::CarPlayVideoReady(true), 5.1);
    eng_rev.handle_input(KodoInput::ReverseChanged { engaged: true }, 5.5);
    eng_rev.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
    assert_eq!(eng_rev.frame().screen, Screen::Reverse);
    assert_eq!(eng_rev.boot_veil_phase(), BootVeilPhase::Inactive);

    // 4. Pre-wake + CarPlay live + USB OS Bundle modal -> blocking modal wins over direct CarPlay!
    let mut eng_modal = KodoEngine::new_live();
    eng_modal.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_modal.enter_cold_stealth_sleep();
    eng_modal.arm_boot_veil_for_wake();
    eng_modal.handle_input(KodoInput::CarPlayConnected(true), 5.0);
    eng_modal.handle_input(KodoInput::CarPlayVideoReady(true), 5.1);
    eng_modal.handle_input(
        KodoInput::UsbOsBundleChanged(Some(UsbOsBundleUi {
            label: StackStr::from_str_trunc("Greenlight 2.3.0"),
            name: StackStr::from_str_trunc("Greenlight"),
            version: StackStr::from_str_trunc("2.3.0"),
            fingerprint: StackStr::from_str_trunc("fp-w23b"),
            can_install: true,
        })),
        5.2,
    );
    eng_modal.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
    assert!(eng_modal.frame().awake);
    assert_eq!(eng_modal.frame().screen, Screen::Home);
    assert_eq!(eng_modal.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(matches!(
        eng_modal.frame().confirm_active,
        Some(ConfirmKind::UsbOsBundlePrompt { .. })
    ));
}

#[test]
fn wave25_cold_reverse_exit_to_carplay_mid_reverse_lock_loss_oneshot_veil_and_stray_rotary() {
    let dt = 1.0 / 60.0;

    // 1. Cold-boot Reverse (`boot-004`/`boot-005`): `sig=1` (`locked: false, warming_up: true`)
    //    holds pure obsidian with ZERO `"Camera Signal Unavailable"` for `0..1.5 s`, then fires
    //    cleanly after `1.5 s` if camera never locks.
    let mut eng_cold = KodoEngine::new_live();
    eng_cold.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_cold.enter_cold_reverse_boot(false, true);
    assert_eq!(eng_cold.frame().screen, Screen::Reverse);
    assert!(eng_cold.is_in_reverse());
    assert!(eng_cold.frame().cold_reverse_boot);
    assert!(eng_cold.frame().reverse_hold_black_during_warmup);
    assert!(!eng_cold.frame().reverse_signal_unavailable);

    let mut t = step_frames(&mut eng_cold, 60, dt, 0.0); // 1.0 s < 1.5 s
    assert!(!eng_cold.frame().reverse_signal_unavailable);
    assert!(eng_cold.frame().camera_warming_up);
    t = step_frames(&mut eng_cold, 40, dt, t); // 1.67 s > 1.5 s
    assert!(eng_cold.frame().reverse_signal_unavailable);

    // Camera locks -> live video snaps immediately on cold boot!
    eng_cold.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t,
    );
    t = step_frames(&mut eng_cold, 2, dt, t);
    assert!(eng_cold.frame().camera_signal_live);
    assert!(!eng_cold.frame().reverse_signal_unavailable);
    assert_eq!(eng_cold.frame().reverse_video_alpha, 1.0);

    // CarPlay connects during cold Reverse -> exiting Reverse jumps STRAIGHT to Screen::CarPlay
    // (NOT Home!) with `ReverseExitPhase::UnblurringCarPlay`!
    eng_cold.handle_input(KodoInput::CarPlayConnected(true), t);
    eng_cold.handle_input(KodoInput::CarPlayVideoReady(true), t + 0.05);
    assert_eq!(eng_cold.frame().screen, Screen::Reverse);
    eng_cold.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.1);
    assert_eq!(eng_cold.frame().screen, Screen::CarPlay);
    assert_eq!(
        eng_cold.frame().reverse_exit_phase,
        ReverseExitPhase::UnblurringCarPlay
    );
    assert!(!eng_cold.frame().cold_reverse_boot);
    assert_eq!(eng_cold.frame().screen_w[0], 0.0);
    t = step_frames(&mut eng_cold, 20, dt, t + 0.1);
    assert_eq!(eng_cold.frame().reverse_exit_phase, ReverseExitPhase::Idle);
    assert!(eng_cold.frame().cp_unblur >= 0.999);

    // 2. Mid-Reverse camera lock loss (`CarPlay -> Reverse locked -> unlocked`): holds pure
    //    `#000000` obsidian (`reverse_hold_black_during_warmup == true`, `rev_w == 1.0`) for
    //    `1.5 s` without flashing CarPlay, then shows `reverse_signal_unavailable` after `1.5 s`.
    eng_cold.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
    eng_cold.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: true,
            warming_up: false,
        },
        t + 0.05,
    );
    t = step_frames(&mut eng_cold, 15, dt, t + 0.05);
    assert_eq!(eng_cold.frame().screen, Screen::Reverse);
    assert!(eng_cold.frame().camera_signal_live);

    // Sudden signal drop mid-Reverse (`sig = 1` warming):
    eng_cold.handle_input(
        KodoInput::ReverseCameraSignal {
            locked: false,
            warming_up: true,
        },
        t,
    );
    t = step_frames(&mut eng_cold, 30, dt, t); // 0.5 s
    assert!(eng_cold.frame().reverse_hold_black_during_warmup);
    assert_eq!(eng_cold.frame().rev_w, 1.0);
    assert!(!eng_cold.frame().reverse_signal_unavailable);
    t = step_frames(&mut eng_cold, 70, dt, t); // 1.67 s > 1.5 s
    assert!(eng_cold.frame().reverse_signal_unavailable);

    // Rapid `R -> D -> R -> D` stress cycles stay clean and return to CarPlay!
    for _ in 0..4 {
        eng_cold.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
        t = step_frames(&mut eng_cold, 4, dt, t);
        assert_eq!(eng_cold.frame().screen, Screen::CarPlay);
        eng_cold.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
        eng_cold.handle_input(
            KodoInput::ReverseCameraSignal {
                locked: true,
                warming_up: false,
            },
            t,
        );
        t = step_frames(&mut eng_cold, 4, dt, t);
        assert_eq!(eng_cold.frame().screen, Screen::Reverse);
    }
    eng_cold.handle_input(KodoInput::ReverseChanged { engaged: false }, t);
    let _ = step_frames(&mut eng_cold, 20, dt, t);
    assert_eq!(eng_cold.frame().screen, Screen::CarPlay);
    assert_eq!(eng_cold.frame().reverse_exit_phase, ReverseExitPhase::Idle);

    // 3. Strict one-shot BootVeil invariant: NEVER replays after ACC crank dip (`true->false->true`)
    //    or after CarPlay disconnect!
    let mut eng_once = KodoEngine::new_live();
    eng_once.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_once.try_arm_boot_veil());
    assert!(!eng_once.try_arm_boot_veil(), "second arm must fail");
    eng_once.handle_input(KodoInput::WakeSleep { awake: false }, 1.0);
    eng_once.arm_boot_veil_for_wake(); // MUST no-op because boot_veil_consumed == true!
    eng_once.handle_input(KodoInput::WakeSleep { awake: true }, 1.2);
    assert_eq!(eng_once.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(!eng_once.try_arm_boot_veil());

    // 4. `boot-003` stray single-detent CommanderRotate(±1) during active CarPlay handshake on
    //    BootVeil is ignored; deliberate spin (`delta >= 2`) and `CommanderPush` still dismiss!
    let mut eng_rot = KodoEngine::new_live();
    eng_rot.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    assert!(eng_rot.try_arm_boot_veil());
    eng_rot.handle_input(KodoInput::CarPlayConnected(true), 1.0);
    assert!(eng_rot.is_pending_carplay_foreground());
    assert_eq!(eng_rot.boot_veil_phase(), BootVeilPhase::Active);
    eng_rot.handle_input(KodoInput::CommanderRotate(1), 1.05);
    eng_rot.handle_input(KodoInput::CommanderRotate(-1), 1.10);
    assert_eq!(
        eng_rot.boot_veil_phase(),
        BootVeilPhase::Active,
        "stray +-1 rotary detent during active CarPlay handshake must NOT dismiss Boot Veil"
    );
    assert!(eng_rot.is_pending_carplay_foreground());
    // Deliberate 2-detent spin DOES dismiss immediately!
    eng_rot.handle_input(KodoInput::CommanderRotate(2), 1.20);
    assert_eq!(eng_rot.boot_veil_phase(), BootVeilPhase::ExitingToHome);
    assert!(!eng_rot.is_pending_carplay_foreground());
}

#[test]
fn wave25b_prewake_redundant_sleep_preserves_boot_veil_while_crank_dip_stays_oneshot() {
    let dt = 1.0 / 60.0;

    // 1. Cold Door-Open Stealth Pre-Wake (CarPlay NOT yet live) + redundant `WakeSleep(false)`
    //    MUST preserve `boot_veil_armed_for_wake = true` & `boot_veil_consumed = false`, so ACC ON
    //    wakes directly into Sculpted Mazda Crest Boot Veil with ZERO Home screen reveal!
    let mut eng_veil = KodoEngine::new_live();
    eng_veil.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_veil.enter_cold_stealth_sleep();
    eng_veil.arm_boot_veil_for_wake();
    assert!(!eng_veil.frame().awake);
    assert!(eng_veil.boot_veil_armed_for_wake);
    assert!(!eng_veil.boot_veil_consumed);

    // Redundant `false -> false` sleep ticks during Pre-Wake:
    eng_veil.handle_input(KodoInput::WakeSleep { awake: false }, 0.5);
    eng_veil.handle_input(KodoInput::WakeSleep { awake: false }, 1.0);
    let _ = step_frames(&mut eng_veil, 10, dt, 1.0);
    assert!(!eng_veil.frame().awake);
    assert_eq!(eng_veil.frame().wake, 0.0);
    assert!(
        eng_veil.boot_veil_armed_for_wake,
        "redundant Pre-Wake set_awake(false) MUST NOT disarm boot_veil_armed_for_wake"
    );
    assert!(
        !eng_veil.boot_veil_consumed,
        "redundant Pre-Wake set_awake(false) MUST NOT prematurely set boot_veil_consumed"
    );

    // ACC ON (`false -> true`): arms Boot Veil immediately (zero Home flash!) and consumes one-shot.
    eng_veil.handle_input(KodoInput::WakeSleep { awake: true }, 5.42);
    assert!(eng_veil.frame().awake);
    assert_eq!(eng_veil.boot_veil_phase(), BootVeilPhase::Active);
    assert!(eng_veil.boot_veil_consumed);
    assert!(!eng_veil.boot_veil_armed_for_wake);

    // Real `Awake -> Dark -> Awake` crank dip MUST cancel Boot Veil and NEVER replay it!
    eng_veil.handle_input(KodoInput::WakeSleep { awake: false }, 5.60);
    assert_eq!(eng_veil.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(eng_veil.boot_veil_consumed);
    eng_veil.arm_boot_veil_for_wake(); // one-shot latch blocks re-arming
    assert!(!eng_veil.boot_veil_armed_for_wake);
    eng_veil.handle_input(KodoInput::WakeSleep { awake: true }, 5.80);
    assert_eq!(
        eng_veil.boot_veil_phase(),
        BootVeilPhase::Inactive,
        "crank-dip Awake -> Dark -> Awake must never replay Boot Veil"
    );

    // 2. Cold Door-Open Stealth Pre-Wake + redundant `WakeSleep(false)` + CarPlay connects in the
    //    dark -> ACC ON wakes straight into `Screen::CarPlay` from obsidian (zero Home flash!).
    let mut eng_cp = KodoEngine::new_live();
    eng_cp.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
    eng_cp.enter_cold_stealth_sleep();
    eng_cp.arm_boot_veil_for_wake();
    eng_cp.handle_input(KodoInput::WakeSleep { awake: false }, 0.5);
    eng_cp.handle_input(KodoInput::CarPlayConnected(true), 4.0);
    eng_cp.handle_input(KodoInput::CarPlayVideoReady(true), 4.2);
    eng_cp.handle_input(KodoInput::WakeSleep { awake: false }, 4.5);
    eng_cp.handle_input(KodoInput::WakeSleep { awake: true }, 5.42);
    assert!(eng_cp.frame().awake);
    assert_eq!(eng_cp.frame().screen, Screen::CarPlay);
    assert_eq!(eng_cp.boot_veil_phase(), BootVeilPhase::Inactive);
    assert!(eng_cp.frame().cp_enter_from_boot_veil);
    assert_eq!(eng_cp.frame().screen_w[0], 0.0);
    assert_eq!(eng_cp.frame().cp_enter_plane_alpha, 0.0);
}

#[test]
fn wave25c_usb_bundle_install_action_label_uses_upgrade_only_for_installed_greenlight() {
    use crate::renderer::usb_bundle_install_action_label;

    let gl_bundle = UsbOsBundleUi::new("Greenlight", "2.5.0", "fp-gl", true);
    let gl_lower = UsbOsBundleUi::new("greenlight", "2.5.0", "fp-gl-lc", true);
    let gl_upper = UsbOsBundleUi::new("GREENLIGHT", "2.5.0", "fp-gl-uc", true);
    let other_os = UsbOsBundleUi::new("Hello CMU", "1.0.0", "fp-hello", true);
    let empty_name = UsbOsBundleUi::new("", "1.0.0", "fp-empty", true);

    // 1. Installed Greenlight + Greenlight USB bundle -> "Upgrade" (case-insensitive)
    assert_eq!(
        usb_bundle_install_action_label(&gl_bundle, false),
        "Upgrade"
    );
    assert_eq!(usb_bundle_install_action_label(&gl_lower, false), "Upgrade");
    assert_eq!(usb_bundle_install_action_label(&gl_upper, false), "Upgrade");

    // 2. Live-USB Try + Greenlight USB bundle -> "Install" (first-time install, NOT Upgrade)
    assert_eq!(usb_bundle_install_action_label(&gl_bundle, true), "Install");

    // 3. Installed Greenlight (or Live-USB Try) + different OS USB bundle -> "Install"
    assert_eq!(usb_bundle_install_action_label(&other_os, false), "Install");
    assert_eq!(usb_bundle_install_action_label(&other_os, true), "Install");
    assert_eq!(
        usb_bundle_install_action_label(&empty_name, false),
        "Install"
    );
}

#[test]
fn wave29_all_31_vehicle_settings_roundtrip_door_lock_slicing_and_interlocks() {
    use mzd_protocol::{
        CapabilitySupport, GuestStorageBacking, GuestStorageInfo, HalHello, IgnitionState,
        VehicleGear, VehicleRegion, VehicleSettingDescriptor, VehicleSettingKey,
        VehicleSettingValue,
    };

    // 1. All 31 VEHICLE_BCM_UI_ORDER keys map to unique 0..31 slots, build valid SettingRows,
    //    and roundtrip every cycle option cleanly through vehicle_setting_cycle_to_value.
    let mut seen_slots = [false; VEHICLE_BCM_COUNT];
    let full_state = KodoVehicleState {
        bcm_verified: [true; VEHICLE_BCM_COUNT],
        ..Default::default()
    };
    for &key in &VEHICLE_BCM_UI_ORDER {
        let slot = vehicle_setting_key_slot(key).expect("every UI-ordered BCM key must have slot");
        assert!(slot < VEHICLE_BCM_COUNT);
        assert!(!seen_slots[slot], "duplicate BCM slot {slot} for {key:?}");
        seen_slots[slot] = true;

        let row = full_state.build_vehicle_setting_row(key);
        assert_eq!(row.id, SettingRowId::VehicleSetting(key));
        assert!(!row.label.as_str().is_empty(), "empty label for {key:?}");
        if let SettingKind::Cycle { options, .. } = row.kind {
            assert!(!options.is_empty(), "empty cycle options for {key:?}");
            for idx in 0..options.len() {
                let raw = vehicle_setting_cycle_to_value(key, idx)
                    .expect("cycle index must map to wire value");
                let mut check_st = full_state;
                check_st.bcm_values[slot] = match raw {
                    VehicleSettingValue::Bool(b) => i32::from(b),
                    VehicleSettingValue::Int(v) => v,
                };
                let rebuilt = check_st.build_vehicle_setting_row(key);
                if let SettingKind::Cycle {
                    idx: rebuilt_idx, ..
                } = rebuilt.kind
                {
                    assert_eq!(
                        rebuilt_idx, idx,
                        "cycle roundtrip mismatch for {key:?} idx={idx} raw={raw:?}"
                    );
                } else {
                    panic!("expected Cycle row for {key:?}");
                }
            }
        }
    }
    assert!(
        seen_slots.iter().all(|&b| b),
        "all 31 slots must be covered"
    );

    // 2. Dynamic DoorLockMode slicing: MT (max=2 -> 3 opts), AT5 (max=4 -> 5 opts), AT6 (max=5 -> 6 opts).
    let dlm_slot = vehicle_setting_key_slot(VehicleSettingKey::DoorLockMode).unwrap();
    for (max_val, expected_len) in [(2, 3), (4, 5), (5, 6)] {
        let mut st = full_state;
        st.bcm_max_values[dlm_slot] = max_val;
        st.bcm_values[dlm_slot] = 5; // out-of-range value must clamp safely into slice
        let row = st.build_vehicle_setting_row(VehicleSettingKey::DoorLockMode);
        match row.kind {
            SettingKind::Cycle { options, idx } => {
                assert_eq!(options.len(), expected_len, "DoorLockMode max={max_val}");
                assert!(idx < options.len());
            }
            other => panic!("expected Cycle for DoorLockMode, got {other:?}"),
        }
    }

    // 3. Rule 05 fail-closed: empty bench hides Settings -> Vehicle tab completely.
    let mut eng = wake_engine();
    assert_eq!(eng.category_index(SettingCategoryId::Vehicle), None);

    // Populate all 31 verified BCM keys via HalHello -> Vehicle tab appears with all 31 rows!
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
    let veh_state = KodoVehicleState::from_hal_hello(
        &hello,
        50,
        |_| 0,
        |k| {
            if k.is_bool() {
                VehicleSettingValue::Bool(vehicle_setting_default_i32(k) != 0)
            } else {
                VehicleSettingValue::Int(vehicle_setting_default_i32(k))
            }
        },
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh_state), 1.0);
    let veh_cat_idx = eng
        .category_index(SettingCategoryId::Vehicle)
        .expect("Vehicle tab must appear");
    assert_eq!(
        eng.settings_cats()[veh_cat_idx].rows.len(),
        VehicleSettingsGroup::COUNT
    );
    let grouped_total: usize = VehicleSettingsGroup::ALL
        .iter()
        .map(|&g| eng.vehicle_group_rows(g).len())
        .sum();
    assert_eq!(grouped_total + SYSTEM_BCM_UI_ORDER.len(), VEHICLE_BCM_COUNT);

    // 4. Parked + Ignition Run: both HUD & Chassis rows are interactive (0 badges).
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.1);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.1,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(
            VehicleSettingKey::WalkAwayLock
        )),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(VehicleSettingKey::HudHeight)),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(
            VehicleSettingKey::DistanceUnitMiles
        )),
        None
    );

    // 5. Moving / Drive in Run: Chassis/Locks/Lighting show "Park Required" & block writes/Adjust,
    //    while ADD HUD & Cluster Units stay interactive!
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 1.2);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
        1.2,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.2); // Enter Vehicle group list
    eng.handle_input(
        KodoInput::CommanderRotate(VehicleSettingsGroup::DoorLocks.index() as i8),
        1.22,
    ); // Focus Door Locks group
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.24); // Drill into Door Locks
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
    );
    // Focus DoorLockMode (parked-only) inside Door Locks while moving -> blocked!
    let dlm_row = eng
        .active_settings_rows()
        .iter()
        .position(|r| r.id == SettingRowId::VehicleSetting(VehicleSettingKey::DoorLockMode))
        .unwrap();
    eng.handle_input(KodoInput::CommanderRotate(dlm_row as i8), 1.3);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 250,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        1.4,
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(
            VehicleSettingKey::DoorLockMode
        )),
        Some("Park Required")
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(VehicleSettingKey::HudHeight)),
        None
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(
            VehicleSettingKey::DistanceUnitMiles
        )),
        None
    );
    let _ = eng.drain_actions();
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.5);
    assert!(
        eng.drain_actions()
            .into_iter()
            .all(|a| !matches!(a, KodoAction::SetVehicleSetting { .. })),
        "Park Required must block SetVehicleSetting while driving"
    );

    // 6. Ignition Acc / Off: ALL Settings -> Vehicle rows (including HUD & Units) show "Ignition Required"
    //    matching Layer-1 mzdd-core engine.rs:3558!
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.6,
    );
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), 1.6);
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(VehicleSettingKey::HudHeight)),
        Some("Ignition Required")
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(
            VehicleSettingKey::DistanceUnitMiles
        )),
        Some("Ignition Required")
    );
    assert_eq!(
        eng.setting_row_disabled_badge(SettingRowId::VehicleSetting(
            VehicleSettingKey::WalkAwayLock
        )),
        Some("Ignition Required")
    );
}

#[test]
fn wave29_vehicle_app_3_tab_navigation_touch_confirm_resets_and_telemetry_math() {
    use crate::layout::{
        HIT_TOP_BACK, HIT_VEHICLE_ECO_RESET, VEHICLE_TAB_XS_3, VEHICLE_TAB_Y,
        vehicle_maint_edit_row_y, vehicle_maint_row_y,
    };
    use mzd_protocol::{
        EEM_VALID_CLUSTER_AVG, EEM_VALID_FUEL_EQUIP, EEM_VALID_IELOOP_FLOW,
        EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN, EEM_VALID_ISTOP_READINESS,
        EEM_VALID_ISTOP_STATE, EEM_VALID_PULSES, EEM_VALID_REGEN_EQUIP, EEM_VALID_UNITS,
        EnergyEconomyEvent, ISTOP_FLAG_DENY_AC, ISTOP_FLAG_PT_READY, IgnitionState,
        MAINT_ACTION_RESET_AVG_FUEL, MAINT_ACTION_RESET_OIL_CHANGE,
        MAINT_ACTION_RESET_OIL_DETERIORATION, MAINT_ACTION_RESET_SCHEDULED_MAINT,
        MAINT_ACTION_RESET_TIRE_ROTATION, MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE,
        MAINT_VALID_OIL_DTR_PCT, MAINT_VALID_OIL_DTR_WARN, MAINT_VALID_OIL_LEVEL_MONITOR,
        MAINT_VALID_OIL_LEVEL_SENS_WARN, MaintenanceEvent, VehicleGear,
    };

    // 1. Telemetry math: Cluster Avg, Current Drive (<0.2 km None, >=0.2 km exact, wrap reset),
    //    regen Wh integration, i-stop flags, Oil Life / Level / Wrench.
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.0,
    );

    // SNA cluster_avg_fuel_raw (0 / 0xFFFF) -> None
    let eco_sna = EnergyEconomyEvent {
        valid_mask: EEM_VALID_CLUSTER_AVG | EEM_VALID_PULSES | EEM_VALID_UNITS,
        cluster_avg_fuel_raw: 0xFFFF,
        odo_pulse_total: 1_000,
        fuel_pulse_total: 100,
        dist_unit_cfg: 2,
        ..EnergyEconomyEvent::default()
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_sna), 1.0);
    assert_eq!(eng.vehicle_telemetry().cluster_avg_display(true), None);
    assert_eq!(eng.vehicle_telemetry().trip_avg_display(true), None);

    // Valid cluster avg 7.49 L/100km (~31.40 MPG) + <0.2 km trip stays None
    let eco_short = EnergyEconomyEvent {
        valid_mask: EEM_VALID_CLUSTER_AVG
            | EEM_VALID_PULSES
            | EEM_VALID_UNITS
            | EEM_VALID_REGEN_EQUIP
            | EEM_VALID_FUEL_EQUIP
            | EEM_VALID_IELOOP_FLOW
            | EEM_VALID_IELOOP_TOTALS
            | EEM_VALID_IELOOP_WARN
            | EEM_VALID_ISTOP_STATE
            | EEM_VALID_ISTOP_READINESS,
        cluster_avg_fuel_raw: 749,
        odo_pulse_total: 1_500, // +500 * 0.2m = 0.10 km (< 0.2 km threshold!)
        fuel_pulse_total: 150,
        dist_unit_cfg: 2,
        regen_type: 2, // i-ELOOP equipped
        fuel_type: 10, // i-stop equipped
        cap_soc_pct_warn: 80,
        cap_soc_level: 5,
        energy_flow_state: 1,
        regen_power_iel_raw: 1800, // +1.8 kW regen
        istop_flags: ISTOP_FLAG_PT_READY | ISTOP_FLAG_DENY_AC,
        ..EnergyEconomyEvent::default()
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_short), 1.1);
    let mpg = eng.vehicle_telemetry().cluster_avg_display(true).unwrap();
    assert!((mpg - 31.403).abs() < 0.05, "got {mpg}");
    let l100 = eng.vehicle_telemetry().cluster_avg_display(false).unwrap();
    assert!((l100 - 7.49).abs() < 0.01, "got {l100}");
    assert_eq!(eng.vehicle_telemetry().trip_avg_display(true), None);
    assert_eq!(eng.vehicle_telemetry().istop_engine_ready(), Some(true));
    assert_eq!(eng.vehicle_telemetry().istop_battery_ready(), Some(true));
    assert_eq!(eng.vehicle_telemetry().istop_ac_ready(), Some(false));

    // Step 2.0 s at +1800 W regen -> integrates 1.0 Wh cleanly!
    let mut t = step_frames(&mut eng, 120, 1.0 / 60.0, 1.2);
    assert!(
        (eng.vehicle_telemetry().regen_wh_accum - 1.0).abs() < 0.05,
        "expected ~1.0 Wh regen, got {}",
        eng.vehicle_telemetry().regen_wh_accum
    );

    // Advance >= 0.2 km (+10_000 odo pulses = 2.0 km, +700 fuel pulses = 0.14 L -> 7.0 L/100km = 33.6 MPG)
    let eco_trip = EnergyEconomyEvent {
        odo_pulse_total: 11_000,
        fuel_pulse_total: 800,
        regen_power_iel_raw: 0,
        energy_flow_state: 2,
        cap_to_elec_active: 1,
        ..eco_short
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_trip), t);
    let trip_l100 = eng.vehicle_telemetry().trip_avg_display(false).unwrap();
    assert!((trip_l100 - 7.0).abs() < 0.05, "got {trip_l100}");

    // Counter wrap/drop resets baseline cleanly without panicking or producing bogus spike
    let eco_wrap = EnergyEconomyEvent {
        odo_pulse_total: 50,
        fuel_pulse_total: 5,
        ..eco_trip
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_wrap), t);
    assert_eq!(eng.vehicle_telemetry().trip_distance_km(), Some(0.0));
    assert_eq!(eng.vehicle_telemetry().trip_avg_display(true), None);

    // Oil life, level monitor, sensor warn override, wrench
    let maint = MaintenanceEvent {
        valid_mask: MAINT_VALID_OIL_DTR_PCT
            | MAINT_VALID_OIL_DTR_ACTIVE
            | MAINT_VALID_OIL_DTR_WARN
            | MAINT_VALID_OIL_LEVEL_MONITOR
            | MAINT_VALID_OIL_LEVEL_SENS_WARN
            | MAINT_VALID_MAINT_WRENCH,
        oil_deterioration_pct: 15,
        oil_deterioration_active: 1,
        oil_deterioration_warn: 1,
        oil_level_monitor: 4,
        oil_level_sens_warn: 0,
        maint_wrench_active: 1,
        ..MaintenanceEvent::default()
    };
    eng.handle_input(KodoInput::MaintenanceUpdated(maint), t);
    assert_eq!(eng.vehicle_telemetry().oil_life_pct(), Some(15));
    assert!(eng.vehicle_telemetry().is_oil_life_warn());
    assert_eq!(
        eng.vehicle_telemetry().oil_level_status(),
        ("Level OK", OilLevelTone::Good)
    );
    assert_eq!(
        eng.vehicle_telemetry().maint_wrench_status(),
        ("Service Due", OilLevelTone::Warn)
    );
    let maint_fault = MaintenanceEvent {
        oil_level_sens_warn: 1,
        ..maint
    };
    eng.handle_input(KodoInput::MaintenanceUpdated(maint_fault), t);
    assert_eq!(
        eng.vehicle_telemetry().oil_level_status(),
        ("Sensor Fault", OilLevelTone::Fault)
    );

    // 2. Home Stop 3 (Vehicle) -> Screen::Vehicle -> Commander & Touch 3-tab navigation!
    eng.handle_input(KodoInput::GoScreen(Screen::Home), t);
    while eng.frame().home_idx < HOME_STOP_VEHICLE {
        eng.handle_input(KodoInput::CommanderRotate(1), t);
    }
    assert_eq!(eng.frame().home_idx, HOME_STOP_VEHICLE);
    assert_eq!(HOME_STOP_VEHICLE, 3);
    assert_eq!(HOME_STOP_SETTINGS, 4);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert_eq!(eng.frame().screen, Screen::Vehicle);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::IEloop);
    assert_eq!(eng.frame().vehicle_zone, VehicleZone::Tabs);

    // Rotate through Tabs: IEloop -> Economy -> Maintenance -> clamp
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);
    eng.handle_input(KodoInput::CommanderRotate(1), t);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);

    // Push enters Actions on Maintenance; Up at row 0 returns to Tabs; Back exits straight to Home!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
    assert_eq!(eng.frame().vehicle_zone, VehicleZone::Actions);
    assert_eq!(eng.frame().vehicle_action_idx, 0);
    eng.handle_input(KodoInput::KeyPress(HardKey::Up), t);
    assert_eq!(eng.frame().vehicle_zone, VehicleZone::Tabs);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t);
    assert_eq!(eng.frame().screen, Screen::Home);

    // Re-enter Vehicle & test Touch tabs + confirm-gated resets for ALL 5 actions!
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
    t = step_frames(&mut eng, 20, 1.0 / 60.0, t);
    let tap = |e: &mut KodoEngine, x: f32, y: f32, ts: f64| {
        e.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x,
                y,
            },
            ts,
        );
        e.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x,
                y,
            },
            ts + 0.02,
        );
    };

    // Tap Economy tab -> tap Reset Average Fuel -> Cancel emits 0 actions -> Confirm emits MAINT_ACTION_RESET_AVG_FUEL!
    tap(&mut eng, VEHICLE_TAB_XS_3[1], VEHICLE_TAB_Y, t);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
    let (rx, ry) = HIT_VEHICLE_ECO_RESET.center();
    tap(&mut eng, rx, ry, t + 0.05);
    assert!(matches!(
        eng.frame().confirm_active,
        Some(ConfirmKind::MaintenanceReset { .. })
    ));
    let _ = eng.drain_actions();
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.10); // Cancel
    assert!(eng.frame().confirm_active.is_none());
    assert!(eng.drain_actions().next().is_none());

    // Confirm Reset Average Fuel -> emits valid wire MaintenanceAction & zeroes regen_wh_accum!
    tap(&mut eng, rx, ry, t + 0.15);
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.18); // Focus "Reset"
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.20);
    let acts: Vec<_> = eng.drain_actions().collect();
    assert!(acts.iter().any(|a| match a {
        KodoAction::MaintenanceAction(m) => {
            m.action == MAINT_ACTION_RESET_AVG_FUEL && m.value_u8 == 1 && m.validate().is_ok()
        }
        _ => false,
    }));
    assert_eq!(eng.vehicle_telemetry().regen_wh_accum, 0.0);

    // Tap Maintenance tab & verify Concept C confirm-gated resets emit valid wire payloads (`value_u8 == 0`!)
    tap(&mut eng, VEHICLE_TAB_XS_3[2], VEHICLE_TAB_Y, t + 0.25);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);
    // Oil Flexible -> MAINT_ACTION_RESET_OIL_DETERIORATION (0); Tire Rotation -> MAINT_ACTION_RESET_TIRE_ROTATION (0);
    // Scheduled -> MAINT_ACTION_RESET_SCHEDULED_MAINT (0).
    let expected = [
        (0usize, MAINT_ACTION_RESET_OIL_DETERIORATION, 0u8),
        (1usize, MAINT_ACTION_RESET_TIRE_ROTATION, 0u8),
        (2usize, MAINT_ACTION_RESET_SCHEDULED_MAINT, 0u8),
    ];
    for (row_idx, exp_code, exp_val) in expected {
        let ts = t + 0.30 + row_idx as f64 * 0.2;
        // Tap summary row to open Concept C inline drill-down
        tap(&mut eng, 560.0, vehicle_maint_row_y(row_idx), ts);
        assert!(eng.frame().vehicle_maint_editing);
        let svc = MaintenanceServiceId::from_index(row_idx);
        let (rows, row_count) = eng.vehicle_telemetry().maint_schedules.edit_rows(svc);
        let reset_er = rows[..row_count]
            .iter()
            .position(|&k| k == MaintenanceEditRowKind::ResetAction)
            .unwrap();
        tap(
            &mut eng,
            560.0,
            vehicle_maint_edit_row_y(reset_er, row_count),
            ts + 0.04,
        );
        assert!(matches!(
            eng.frame().confirm_active,
            Some(ConfirmKind::MaintenanceReset { .. })
        ));
        eng.handle_input(KodoInput::CommanderRotate(1), ts + 0.08);
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), ts + 0.10);
        let acts: Vec<_> = eng.drain_actions().collect();
        assert!(
            acts.iter().any(|a| match a {
                KodoAction::MaintenanceAction(m) => {
                    m.action == exp_code && m.value_u8 == exp_val && m.validate().is_ok()
                }
                _ => false,
            }),
            "row {row_idx} expected action {exp_code} val {exp_val}, got {acts:?}"
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::Back), ts + 0.14); // Exit inline drill-down
        assert!(!eng.frame().vehicle_maint_editing);
    }

    // Oil Fixed mode also emits MAINT_ACTION_RESET_OIL_CHANGE with `value_u8 == 0`!
    eng.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
    tap(&mut eng, 560.0, vehicle_maint_row_y(0), t + 0.90);
    let (oil_rows, oil_rc) = eng
        .vehicle_telemetry()
        .maint_schedules
        .edit_rows(MaintenanceServiceId::Oil);
    let oil_reset_er = oil_rows[..oil_rc]
        .iter()
        .position(|&k| k == MaintenanceEditRowKind::ResetAction)
        .unwrap();
    tap(
        &mut eng,
        560.0,
        vehicle_maint_edit_row_y(oil_reset_er, oil_rc),
        t + 0.92,
    );
    eng.handle_input(KodoInput::CommanderRotate(1), t + 0.94);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.96);
    assert!(eng.drain_actions().any(|a| matches!(
        a,
        KodoAction::MaintenanceAction(m)
            if m.action == MAINT_ACTION_RESET_OIL_CHANGE && m.value_u8 == 0 && m.validate().is_ok()
    )));

    // 3. Motion / Ignition-Off auto-dismisses open MaintenanceReset confirm at 0 ms & blocks new ones!
    let reset_y = vehicle_maint_edit_row_y(oil_reset_er, oil_rc);
    tap(&mut eng, 560.0, reset_y, t + 1.0);
    assert!(matches!(
        eng.frame().confirm_active,
        Some(ConfirmKind::MaintenanceReset { .. })
    ));
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 50,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        t + 1.05,
    );
    assert!(
        eng.frame().confirm_active.is_none(),
        "motion must dismiss confirm at 0 ms"
    );
    assert_eq!(
        eng.maintenance_action_disabled_badge(),
        Some("Park Required")
    );
    tap(&mut eng, 560.0, reset_y, t + 1.10);
    assert!(eng.frame().confirm_active.is_none(), "blocked while moving");

    // Parked + Ignition Off also dismisses/blocks with "Ignition Required"
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        t + 1.15,
    );
    tap(&mut eng, 560.0, reset_y, t + 1.20);
    assert!(matches!(
        eng.frame().confirm_active,
        Some(ConfirmKind::MaintenanceReset { .. })
    ));
    eng.handle_input(
        KodoInput::IgnitionStateChanged(IgnitionState::Off),
        t + 1.25,
    );
    assert!(
        eng.frame().confirm_active.is_none(),
        "Ignition Off must dismiss confirm at 0 ms"
    );
    assert_eq!(
        eng.maintenance_action_disabled_badge(),
        Some("Ignition Required")
    );

    // Wave 32 Back Invariant: first top-left '<' tap pops VehicleMaintDetail -> Vehicle(Maintenance);
    // second '<' tap pops Vehicle(Maintenance) -> Home!
    let (back_x, back_y) = HIT_TOP_BACK.center();
    tap(&mut eng, back_x, back_y, t + 1.30);
    assert_eq!(eng.frame().screen, Screen::Vehicle);
    assert!(!eng.frame().vehicle_maint_editing);
    assert_eq!(eng.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
    tap(&mut eng, back_x, back_y, t + 1.36);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng.nav_route(), NavRoute::Home);
}

#[test]
fn wave30_stability_filter_schmitt_deadband_zero_rounding_and_endpoint_latch() {
    let mut f = DisplayStabilityFilter::default();

    // Seed initial values immediately with zero lag
    f.step(
        0.016,
        Some(342),
        Some(50.0),
        Some(13.92),
        Some(18.50),
        Some(1200),
    );
    assert_eq!(f.display_load_w(), Some(342));
    assert_eq!(f.display_cap_pct(), Some(50));
    assert_eq!(f.display_regen_w(), Some(1200));

    // ±1..2 W chatter stays rock-steady inside ±3 W deadband (zero 5 W / 10 W quantization!)
    for i in 0..10 {
        let w = if i % 2 == 0 { 343 } else { 341 };
        f.step(
            0.016,
            Some(w),
            Some(50.8),
            Some(13.94),
            Some(18.53),
            Some(1208),
        );
        assert_eq!(f.display_load_w(), Some(342));
        assert_eq!(f.display_cap_pct(), Some(50));
    }

    // Sustained +2 W shift converges to EXACT 344 W after 450 ms dwell (ZERO rounding bias!)
    for _ in 0..45 {
        f.step(
            0.02,
            Some(344),
            Some(50.0),
            Some(13.92),
            Some(18.50),
            Some(1200),
        );
    }
    assert_eq!(f.display_load_w(), Some(344));

    // Endpoint latch at 100% resists 99.0% (<2% drop) and unlatches cleanly on 97.5% (>=2% drop)
    for _ in 0..60 {
        f.step(
            0.02,
            Some(344),
            Some(100.0),
            Some(13.92),
            Some(25.0),
            Some(0),
        );
    }
    assert_eq!(f.display_cap_pct(), Some(100));
    assert_eq!(f.display_regen_w(), Some(0)); // immediate snap to 0 W!

    for _ in 0..40 {
        f.step(
            0.02,
            Some(344),
            Some(99.0),
            Some(13.92),
            Some(24.87),
            Some(0),
        );
    }
    assert_eq!(
        f.display_cap_pct(),
        Some(100),
        "100% endpoint latch must hold 99.0%"
    );

    for _ in 0..60 {
        f.step(
            0.02,
            Some(344),
            Some(97.5),
            Some(13.92),
            Some(24.67),
            Some(0),
        );
    }
    assert_eq!(
        f.display_cap_pct(),
        Some(98),
        "endpoint must unlatch cleanly at >=2% drop"
    );

    // 0% endpoint latch resists 1.0% jitter
    for _ in 0..60 {
        f.step(0.02, Some(344), Some(0.0), Some(13.92), Some(12.0), Some(0));
    }
    assert_eq!(f.display_cap_pct(), Some(0));
    for _ in 0..40 {
        f.step(
            0.02,
            Some(344),
            Some(1.0),
            Some(13.92),
            Some(12.13),
            Some(0),
        );
    }
    assert_eq!(
        f.display_cap_pct(),
        Some(0),
        "0% endpoint latch must hold 1.0%"
    );
}

#[test]
fn wave30_ieloop_0x0153_4state_boot_shadow_immunity_voltage_and_bars() {
    use mzd_protocol::{
        DCDC_FLAG_CTL_START, DCDC_FLAG_DIR_CNNCT_RLY, DCDC_FLAG_FORCED_TERM, EEM_VALID_DCDC,
        EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW, EEM_VALID_IELOOP_TOTALS,
        EEM_VALID_IELOOP_WARN, EEM_VALID_REGEN_EQUIP, EnergyEconomyEvent, IgnitionState,
    };

    let mut eng = wake_engine();
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            engine_rpm: Some(1_600),
            coolant_temp_c: Some(4),
            can_battery_mv: Some(13_750),
            ..PowertrainTelemetry::default()
        }),
        1.0,
    );

    // 1. Boot-time `0x0179 = [01, 00, 00]` shadow MUST NOT fake active Regen when `0x0153` says DcDcStandby!
    let eco_shadow = EnergyEconomyEvent {
        valid_mask: EEM_VALID_REGEN_EQUIP
            | EEM_VALID_DCDC
            | EEM_VALID_IELOOP_FLOW
            | EEM_VALID_IELOOP_BARS
            | EEM_VALID_IELOOP_TOTALS
            | EEM_VALID_IELOOP_WARN,
        regen_type: 2,
        energy_flow_state: 1, // boot-time 0x0179 shadow!
        cap_soc_level: 0,     // 0x0179 NOTAPPLY shadow!
        cap_charge_bar_lvl: 4,
        cap_soc_pct_warn: 36, // 0% usable -> 12.0 V
        regen_bar_lvl: 0,
        regen_power_iel_raw: 0,
        dcdc_flags: 0, // CTL_START == 0 -> DcDcStandby
        dcdc_out_u_rq: 163,
        ..EnergyEconomyEvent::default()
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_shadow), 1.1);
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::Direct12V(Direct12vSub::DcDcStandby)
    );
    assert!(eng.vehicle_telemetry().is_cold_soak_snowflake());
    assert_eq!(eng.vehicle_telemetry().cap_charge_bars(), Some(4));
    assert_eq!(eng.vehicle_telemetry().cap_soc_pct(), Some(0));
    assert!((eng.vehicle_telemetry().cap_volts().unwrap() - 12.0).abs() < 0.05);

    // 2. Warm coolant (>= 12 C) hides snowflake even in DcDcStandby; ForcedTermination also maps to Standby
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            engine_rpm: Some(1_600),
            coolant_temp_c: Some(88),
            can_battery_mv: Some(13_750),
            ..PowertrainTelemetry::default()
        }),
        1.2,
    );
    assert!(!eng.vehicle_telemetry().is_cold_soak_snowflake());
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dcdc_flags: DCDC_FLAG_CTL_START | DCDC_FLAG_FORCED_TERM,
            ..eco_shadow
        }),
        1.25,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::Direct12V(Direct12vSub::DcDcStandby)
    );

    // 3. Direct12V Normal & Charging12V (DcdcSocChrgOver_U_Rq == 17)
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dcdc_flags: DCDC_FLAG_CTL_START | DCDC_FLAG_DIR_CNNCT_RLY,
            dcdc_soc_chrg_over_u_rq: 31,
            ..eco_shadow
        }),
        1.3,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::Direct12V(Direct12vSub::Normal)
    );
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dcdc_flags: DCDC_FLAG_CTL_START | DCDC_FLAG_DIR_CNNCT_RLY,
            dcdc_soc_chrg_over_u_rq: 17,
            ..eco_shadow
        }),
        1.35,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::Direct12V(Direct12vSub::Charging12V)
    );

    // 4. CapacitorSupply (CTL_START=1, DIR_CNNCT_RLY=0) & [36..=94] -> [0..=100%] / [12..=25 V]
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dcdc_flags: DCDC_FLAG_CTL_START,
            cap_soc_pct_warn: 94,
            ..eco_shadow
        }),
        1.4,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::CapacitorSupply
    );
    assert_eq!(eng.vehicle_telemetry().cap_soc_pct(), Some(100));
    assert!((eng.vehicle_telemetry().cap_volts().unwrap() - 25.0).abs() < 0.05);

    // 5. Regenerating (regen_power_iel_raw > 0), Drive 30 stale 0x0147 bar guard, & EngineOff (rpm == 0)
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            regen_power_iel_raw: 1800,
            regen_bar_lvl: 6,
            regen_ctl_stat: 2,
            ..eco_shadow
        }),
        1.5,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::Regenerating
    );

    // Real Drive 30 regression guard: when `0x0149` drops to `0 W`, a stale latched
    // `0x0147 regen_bar_lvl == 6` MUST NOT keep the UI stuck in `Regenerating`!
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dcdc_flags: DCDC_FLAG_CTL_START, // bypass open -> CapacitorSupply
            regen_power_iel_raw: 0,
            regen_bar_lvl: 6, // latched for 29 s on real Drive 30!
            regen_ctl_stat: 1,
            cap_soc_pct_warn: 85,
            ..eco_shadow
        }),
        1.52,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::CapacitorSupply,
        "live 0x0149 == 0 W must override stale latched 0x0147 regen_bar_lvl == 6"
    );
    assert!(!eng.vehicle_telemetry().is_regen_active());

    // When `0x0149` is SNA (`0xFFFF`), fallback to `0x0147 regen_bar_lvl == 6` works cleanly
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            dcdc_flags: DCDC_FLAG_CTL_START,
            regen_power_iel_raw: 0xFFFF,
            regen_bar_lvl: 6,
            ..eco_shadow
        }),
        1.55,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::Regenerating
    );

    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            engine_rpm: Some(0),
            ..PowertrainTelemetry::default()
        }),
        1.6,
    );
    assert_eq!(
        eng.vehicle_telemetry().electrical_state(),
        IeloopElectricalState::EngineOff
    );

    // 6. bus_volts() 3-tier precedence: 0x0153 dcdc_out_u_rq < can_battery_mv < calibrated battery_mv
    let mut eng_v = wake_engine();
    eng_v.handle_input(KodoInput::EnergyEconomyUpdated(eco_shadow), 1.0);
    // Tier 3: 0.0368 * 163 + 8.11 = 14.1084 V (before ATOD or CAN GCC rail arrive)
    assert!((eng_v.vehicle_telemetry().bus_volts().unwrap() - 14.1084).abs() < 0.02);
    // Tier 2: CAN GCC coarse rail overrides 0x0153
    eng_v.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            can_battery_mv: Some(13_750),
            ..PowertrainTelemetry::default()
        }),
        1.1,
    );
    assert!((eng_v.vehicle_telemetry().bus_volts().unwrap() - 13.75).abs() < 0.01);
    // Tier 1: calibrated ATOD ADC rail overrides CAN GCC
    eng_v.handle_input(KodoInput::BatteryVoltageUpdated(Some(14_050)), 1.2);
    assert!((eng_v.vehicle_telemetry().bus_volts().unwrap() - 14.05).abs() < 0.01);

    // 7. 0x0179 cap_soc_level == 0 (NOTAPPLY) / 8 (KEEP_PRIOR) MUST return None when 0x0147 is absent
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_IELOOP_FLOW,
            cap_soc_level: 0,
            ..EnergyEconomyEvent::default()
        }),
        2.0,
    );
    assert_eq!(eng.vehicle_telemetry().cap_charge_bars(), None);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_IELOOP_FLOW,
            cap_soc_level: 8,
            ..EnergyEconomyEvent::default()
        }),
        2.1,
    );
    assert_eq!(eng.vehicle_telemetry().cap_charge_bars(), None);
}

#[test]
fn wave30_equipment_honest_trim_gating_and_dynamic_2tab_redirect() {
    use crate::layout::{VEHICLE_TAB_XS_2, VEHICLE_TAB_Y};
    use mzd_protocol::{
        EEM_VALID_FUEL_EQUIP, EEM_VALID_REGEN_EQUIP, EnergyEconomyEvent, MAINT_VALID_OLS_VARIANT,
        MaintenanceEvent,
    };

    let mut eng = wake_engine();
    // Base US trim without i-ELOOP / i-stop / OLS
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP | EEM_VALID_FUEL_EQUIP,
            regen_type: 1, // NOT i-ELOOP (2)
            fuel_type: 2,  // NOT i-stop (10/11)
            ..EnergyEconomyEvent::default()
        }),
        1.0,
    );
    eng.handle_input(
        KodoInput::MaintenanceUpdated(MaintenanceEvent {
            valid_mask: MAINT_VALID_OLS_VARIANT,
            ols_variant: 0,
            ..MaintenanceEvent::default()
        }),
        1.0,
    );
    assert!(!eng.vehicle_has_ieloop());
    assert!(!eng.vehicle_telemetry().istop_equipped());
    assert!(!eng.vehicle_telemetry().oil_level_sensor_equipped());

    // Entering Screen::Vehicle lands directly on Economy (NEVER hidden IEloop!)
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 1.1);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
    eng.handle_input(KodoInput::CommanderRotate(-1), 1.2);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
    eng.handle_input(KodoInput::CommanderRotate(1), 1.3);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);
    eng.handle_input(KodoInput::CommanderRotate(1), 1.4);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Maintenance);

    // Touch tap on 2-tab Economy X returns cleanly to Economy
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: VEHICLE_TAB_XS_2[0],
            y: VEHICLE_TAB_Y,
        },
        1.5,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: VEHICLE_TAB_XS_2[0],
            y: VEHICLE_TAB_Y,
        },
        1.52,
    );
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);

    // Live equipment switch: if car reports i-ELOOP, user enters IEloop, then equipment drops -> auto-redirects to Economy!
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        1.6,
    );
    assert!(eng.vehicle_has_ieloop());
    eng.handle_input(KodoInput::CommanderRotate(-1), 1.7);
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::IEloop);
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 0,
            ..EnergyEconomyEvent::default()
        }),
        1.8,
    );
    assert_eq!(eng.frame().vehicle_tab, VehicleTab::Economy);
}

#[test]
fn wave30_economy_skyline_dfco_and_recent_drives() {
    use crate::layout::HIT_VEHICLE_ECO_CHART_TOGGLE;
    use mzd_protocol::{EEM_VALID_PULSES, EnergyEconomyEvent, IgnitionState, VehicleGear};

    let mut eng = wake_engine();
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 700,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        1.0,
    );
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            engine_rpm: Some(2_000),
            accel_pedal_raw: Some(0),
            ..PowertrainTelemetry::default()
        }),
        1.0,
    );
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_PULSES,
            odo_pulse_total: 10_000,
            fuel_pulse_total: 1_000,
            ..EnergyEconomyEvent::default()
        }),
        1.0,
    );
    // 1. SvdFuelRate_D_Actl == 0 MUST NOT false-trigger DFCO when real 0x0107 fuel pulses are firing!
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_PULSES | mzd_protocol::EEM_VALID_IELOOP_TOTALS,
            odo_pulse_total: 10_100,
            fuel_pulse_total: 1_010, // nonzero real fuel injection!
            svd_fuel_rate_raw: 0,
            ..EnergyEconomyEvent::default()
        }),
        1.1,
    );
    let mut t = step_frames(&mut eng, 50, 1.0 / 60.0, 1.1);
    assert!(
        !eng.vehicle_telemetry().skyline.instant_is_dfco,
        "svd_fuel_rate_raw == 0 must NOT trigger DFCO while 0x0107 fuel pulses are firing"
    );

    // 2. Real 0x0107 zero-fuel coast pulses (+100 odo = 20 m <= 250 guard, +0 fuel) DO trigger DFCO cleanly!
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_PULSES | mzd_protocol::EEM_VALID_IELOOP_TOTALS,
            odo_pulse_total: 10_200,
            fuel_pulse_total: 1_010,
            svd_fuel_rate_raw: 32_500, // constant real-car Mazda3 SvdFuelRate value!
            ..EnergyEconomyEvent::default()
        }),
        t,
    );
    t = step_frames(&mut eng, 40, 1.0 / 60.0, t);
    assert!(eng.vehicle_telemetry().skyline.instant_is_dfco);

    // Load 6 recent drives & verify 7th push evicts oldest cleanly (cap == RECENT_DRIVES_MAX)
    eng.handle_input(
        KodoInput::RecentDrivesLoaded {
            entries: [
                RecentDriveEntry {
                    l_per_100km: 8.0,
                    dist_km: 10.0,
                    utc_day: 20_001,
                },
                RecentDriveEntry {
                    l_per_100km: 7.5,
                    dist_km: 12.0,
                    utc_day: 20_002,
                },
                RecentDriveEntry {
                    l_per_100km: 7.0,
                    dist_km: 15.0,
                    utc_day: 20_003,
                },
                RecentDriveEntry {
                    l_per_100km: 6.5,
                    dist_km: 20.0,
                    utc_day: 20_004,
                },
                RecentDriveEntry {
                    l_per_100km: 6.0,
                    dist_km: 25.0,
                    utc_day: 20_005,
                },
                RecentDriveEntry {
                    l_per_100km: 5.5,
                    dist_km: 30.0,
                    utc_day: 20_006,
                },
            ],
            len: 6,
        },
        t,
    );
    assert_eq!(eng.vehicle_telemetry().recent_drives.len, 6);
    eng.vehicle_telemetry_mut()
        .recent_drives
        .push(RecentDriveEntry {
            l_per_100km: 6.8,
            dist_km: 18.0,
            utc_day: 20_007,
        });
    assert_eq!(eng.vehicle_telemetry().recent_drives.len, 6);
    assert_eq!(
        eng.vehicle_telemetry().recent_drives.entries[0].utc_day,
        20_002
    );
    assert_eq!(
        eng.vehicle_telemetry().recent_drives.entries[5].utc_day,
        20_007
    );

    // Touch toggle switches Skyline15Min <-> RecentDrives cleanly
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
    t = step_frames(&mut eng, 5, 1.0 / 60.0, t);
    assert_eq!(
        eng.frame().vehicle_eco_chart_view,
        EconomyChartView::Skyline15Min
    );
    let (tx, ty) = HIT_VEHICLE_ECO_CHART_TOGGLE.center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: tx,
            y: ty,
        },
        t,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: tx,
            y: ty,
        },
        t + 0.02,
    );
    assert_eq!(
        eng.frame().vehicle_eco_chart_view,
        EconomyChartView::RecentDrives
    );
}

#[test]
fn wave30_maintenance_concept_c_drilldown_sliders_cluster_sync_and_interlock() {
    use mzd_protocol::{
        IgnitionState, MAINT_ACTION_RESET_TIRE_ROTATION, MAINT_SCHED_DIST_MAX, VehicleGear,
    };

    // 1. Exact Mazda `0xD9 31` period encoder (NEVER emits 31!)
    assert_eq!(encode_mazda_maint_period_days(None), 67);
    assert_eq!(encode_mazda_maint_period_days(Some(-5)), 0);
    assert_eq!(encode_mazda_maint_period_days(Some(0)), 0);
    assert_eq!(encode_mazda_maint_period_days(Some(1)), 1);
    assert_eq!(encode_mazda_maint_period_days(Some(30)), 30);
    assert_eq!(encode_mazda_maint_period_days(Some(31)), 32); // NEVER 31!
    assert_eq!(encode_mazda_maint_period_days(Some(60)), 32);
    assert_eq!(encode_mazda_maint_period_days(Some(61)), 33);
    assert_eq!(encode_mazda_maint_period_days(Some(1080)), 66);
    assert_eq!(encode_mazda_maint_period_days(Some(1081)), 67);

    // 2. Cluster sync plan computes exact min remaining km/days, 0x1FFFF sentinel when all off, and valid wire actions
    let mut sched = KodoMaintenanceSchedules::default();
    assert!(sched.auto_seed_baselines(Some(50_000), Some(20_500)));
    let maint_empty = mzd_protocol::MaintenanceEvent::default();
    let plan = sched.compute_cluster_sync_plan(Some(55_000), Some(20_590), &maint_empty);
    assert_eq!(plan.sched_dist_km, 3_047); // 8047 - 5000
    assert_eq!(plan.sched_due, 0);
    assert_eq!(plan.tire_due, 0);
    assert_eq!(plan.oil_due, 0);
    for act in plan.to_actions() {
        assert!(act.validate().is_ok(), "invalid wire action: {act:?}");
    }
    let off_sched = KodoMaintenanceSchedules {
        oil_flexible: false,
        oil: MaintenanceScheduleSlot {
            enabled: false,
            ..sched.oil
        },
        tires: MaintenanceScheduleSlot {
            enabled: false,
            ..sched.tires
        },
        scheduled: MaintenanceScheduleSlot {
            enabled: false,
            ..sched.scheduled
        },
    };
    let off_plan = off_sched.compute_cluster_sync_plan(Some(55_000), Some(20_590), &maint_empty);
    assert_eq!(off_plan.sched_dist_km, MAINT_SCHED_DIST_MAX);
    assert_eq!(off_plan.sched_period_u8, 67);

    // 3. Strict IgnitionState::Acc vs Run interlock parity + Concept C reset wave on ACK
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), 1.0);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.0,
    );
    assert_eq!(
        eng.maintenance_action_disabled_badge(),
        Some("Ignition Required"),
        "ACC must match Layer-1 mzdd-core Run-only write interlock"
    );

    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.1);
    assert_eq!(eng.maintenance_action_disabled_badge(), None);
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            odometer_km: Some(60_000),
            ..PowertrainTelemetry::default()
        }),
        1.1,
    );
    eng.handle_input(KodoInput::UtcDayUpdated(Some(20_800)), 1.1);
    let _ = eng.drain_actions();

    // Open Tire Rotation Concept C drill-down -> confirm reset -> emits MaintenanceAction(0) + MaintenanceSchedulesUpdated!
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 1.15);
    eng.handle_input(KodoInput::CommanderRotate(1), 1.16); // Economy -> Maintenance (no i-ELOOP)
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.17); // Actions (row 0 = Oil)
    eng.handle_input(KodoInput::CommanderRotate(1), 1.18); // Focus Tire Rotation
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.19); // Enter drill-down
    eng.handle_input(KodoInput::CommanderRotate(5), 1.20); // Focus Reset Rotation
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.21); // Open confirm
    eng.handle_input(KodoInput::CommanderRotate(1), 1.22); // Focus Reset button
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.23); // Confirm reset!
    let acts: Vec<_> = eng.drain_actions().collect();
    assert!(acts.iter().any(|a| matches!(
        a,
        KodoAction::MaintenanceAction(m)
            if m.action == MAINT_ACTION_RESET_TIRE_ROTATION && m.value_u8 == 0
    )));
    assert!(
        acts.iter()
            .any(|a| matches!(a, KodoAction::MaintenanceSchedulesUpdated(_)))
    );
    assert_eq!(
        eng.vehicle_telemetry()
            .maint_schedules
            .tires
            .last_reset_odo_km,
        Some(60_000)
    );

    // Layer-1 OK ACK triggers celebratory emerald reset wave!
    eng.handle_input(KodoInput::MaintenanceResetConfirmed, 1.25);
    let _ = step_frames(&mut eng, 1, 1.0 / 60.0, 1.25);
    assert!(eng.frame().vehicle_maint_reset_wave > 0.8);

    // OilMonitorModeReverted rolls back `oil_flexible` and clamps `vehicle_maint_edit_row` cleanly!
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 1.30); // Exit Tire drill-down
    eng.handle_input(KodoInput::CommanderRotate(-1), 1.31); // Focus Oil Change
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.32); // Enter Oil drill-down (Fixed=5 or Flex=3)
    eng.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
    eng.handle_input(KodoInput::CommanderRotate(4), 1.33); // row 4 (5-row Fixed mode)
    assert_eq!(eng.frame().vehicle_maint_edit_row, 4);
    eng.handle_input(KodoInput::OilMonitorModeReverted(true), 1.34); // Roll back to 3-row Flexible
    assert!(eng.vehicle_telemetry().maint_schedules.oil_flexible);
    assert!(eng.frame().vehicle_maint_edit_row <= 2);
}

#[test]
fn wave30_audit_p1_fuel_unit_stock_svcjcieem_and_p2_fuel_level_slosh_damping() {
    use mzd_protocol::{
        EEM_VALID_CLUSTER_AVG, EEM_VALID_UNITS, EnergyEconomyEvent, VehicleGear, VehicleSettingKey,
    };

    let mut tel = KodoVehicleTelemetry::default();
    let mut veh = KodoVehicleState::default();

    // P1-1: Stock `svcjcieem.so :: EEM_GET_FuelEconomyUnit` + `EEM_GET_FuelEconomyUnit_KM` matrix:
    // 1. Imperial (dist_unit_cfg=2 Miles) ALWAYS returns MpgUs regardless of fuel_unit_cfg (`0/1/2`)!
    for fuel_cfg in [0u8, 1, 2] {
        tel.eco = EnergyEconomyEvent {
            valid_mask: EEM_VALID_UNITS,
            dist_unit_cfg: 2,
            fuel_unit_cfg: fuel_cfg,
            ..EnergyEconomyEvent::default()
        };
        assert_eq!(
            tel.fuel_unit(&veh),
            FuelEconomyUnit::MpgUs,
            "dist=2 (Miles) with fuel_unit_cfg={fuel_cfg} must return MpgUs"
        );
    }

    // 2. Metric (dist_unit_cfg=1 km): `0 | 1 => LPer100Km`, `2 => KmPerL`
    for (fuel_cfg, exp) in [
        (0u8, FuelEconomyUnit::LPer100Km),
        (1, FuelEconomyUnit::LPer100Km),
        (2, FuelEconomyUnit::KmPerL),
    ] {
        tel.eco = EnergyEconomyEvent {
            valid_mask: EEM_VALID_UNITS,
            dist_unit_cfg: 1,
            fuel_unit_cfg: fuel_cfg,
            ..EnergyEconomyEvent::default()
        };
        assert_eq!(
            tel.fuel_unit(&veh),
            exp,
            "dist=1 (km) with fuel_unit_cfg={fuel_cfg} expected {exp:?}"
        );
    }

    // 3. Verified BCM `DistanceUnitMiles` overrides `dist_unit_cfg` cleanly in both directions!
    let slot = vehicle_setting_key_slot(VehicleSettingKey::DistanceUnitMiles).unwrap();
    veh.bcm_verified[slot] = true;
    veh.bcm_values[slot] = 1; // Miles
    tel.eco.dist_unit_cfg = 1;
    tel.eco.fuel_unit_cfg = 2; // km/L in metric, MUST still be MpgUs when BCM says Miles!
    assert_eq!(tel.fuel_unit(&veh), FuelEconomyUnit::MpgUs);
    veh.bcm_values[slot] = 0; // Metric km
    assert_eq!(tel.fuel_unit(&veh), FuelEconomyUnit::KmPerL);
    tel.eco.fuel_unit_cfg = 1;
    assert_eq!(tel.fuel_unit(&veh), FuelEconomyUnit::LPer100Km);

    // P2-1: Real Drive 9a 1 Hz driving slosh (`17..74`) keeps `estimated_range_km()` rock-smooth,
    // while sustained parked refuel (`59 -> 180` for 4 samples) snaps cleanly!
    let mut eng = wake_engine();
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_CLUSTER_AVG,
            cluster_avg_fuel_raw: 710, // 7.10 L/100km
            ..EnergyEconomyEvent::default()
        }),
        1.0,
    );
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.0,
    );
    // Parked steady seed at 59 units (`14.75 L -> 207.7 km`)
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            fuel_level_raw: Some(59),
            ..PowertrainTelemetry::default()
        }),
        1.1,
    );
    let initial_range = eng.vehicle_telemetry().estimated_range_km().unwrap();
    assert!((initial_range - 207.7).abs() < 1.0);

    // Driving with real Drive 9a 1 Hz slosh (`17..74` would bounce 60..260 km raw!)
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 650,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        2.0,
    );
    let slosh = [
        26u8, 17, 18, 32, 43, 32, 22, 35, 48, 53, 39, 32, 60, 74, 41, 25, 58, 66,
    ];
    let mut min_r = f32::INFINITY;
    let mut max_r = f32::NEG_INFINITY;
    for (i, &raw) in slosh.iter().enumerate() {
        eng.handle_input(
            KodoInput::PowertrainUpdated(PowertrainTelemetry {
                fuel_level_raw: Some(raw),
                ..PowertrainTelemetry::default()
            }),
            2.0 + (i as f64),
        );
        let r = eng.vehicle_telemetry().estimated_range_km().unwrap();
        min_r = min_r.min(r);
        max_r = max_r.max(r);
    }
    assert!(
        max_r - min_r < 8.0,
        "driving slosh range spread must stay < 8 km, got {min_r:.1}..{max_r:.1} km"
    );

    // Parked refuel (`~59 -> 180` = 45 L -> ~633.8 km): 1 glitch ignored, 4 sustained snaps!
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        30.0,
    );
    for i in 0..3 {
        eng.handle_input(
            KodoInput::PowertrainUpdated(PowertrainTelemetry {
                fuel_level_raw: Some(180),
                ..PowertrainTelemetry::default()
            }),
            31.0 + i as f64,
        );
    }
    assert!(eng.vehicle_telemetry().estimated_range_km().unwrap() < 250.0);
    eng.handle_input(
        KodoInput::PowertrainUpdated(PowertrainTelemetry {
            fuel_level_raw: Some(180),
            ..PowertrainTelemetry::default()
        }),
        34.0,
    );
    let refueled = eng.vehicle_telemetry().estimated_range_km().unwrap();
    assert!(
        (refueled - 633.8).abs() < 2.0,
        "sustained parked refuel must snap cleanly, got {refueled:.1} km"
    );
}

#[test]
fn wave29_ieloop_sna_0xffff_and_regen_bar_lvl_1_to_10_guards() {
    use mzd_protocol::{EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_TOTALS, EnergyEconomyEvent};

    let mut eng = wake_engine();

    // 1. 0x0149 SNA (`0xFFFF`) for regen_power_iel_raw & elec_load_iel_raw MUST return None,
    //    never latch `is_regen_active()`, and never integrate bogus +18.2 Wh/s into regen_wh_accum!
    let eco_sna = EnergyEconomyEvent {
        valid_mask: EEM_VALID_IELOOP_TOTALS | EEM_VALID_IELOOP_BARS,
        regen_power_iel_raw: 0xFFFF,
        elec_load_iel_raw: 0xFFFF,
        regen_bar_lvl: 0x0F, // reserved/SNA (`11..=15`) MUST NOT latch regen!
        ..EnergyEconomyEvent::default()
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_sna), 1.0);
    assert_eq!(eng.vehicle_telemetry().regen_watts(), None);
    assert_eq!(eng.vehicle_telemetry().elec_load_watts(), None);
    assert!(!eng.vehicle_telemetry().is_regen_active());

    let t = step_frames(&mut eng, 60, 1.0 / 60.0, 1.0);
    assert_eq!(
        eng.vehicle_telemetry().regen_wh_accum,
        0.0,
        "0xFFFF SNA regen_power_iel_raw must never integrate into regen_wh_accum"
    );

    // 2. 0x0147 `regen_bar_lvl` valid Mazda UI range is `1..=10`; `0` and `11..=15` are inactive/SNA.
    for lvl in 0..=15u8 {
        let eco_bar = EnergyEconomyEvent {
            valid_mask: EEM_VALID_IELOOP_BARS,
            regen_bar_lvl: lvl,
            ..EnergyEconomyEvent::default()
        };
        eng.handle_input(KodoInput::EnergyEconomyUpdated(eco_bar), t);
        let expected_active = (1..=10).contains(&lvl);
        assert_eq!(
            eng.vehicle_telemetry().is_regen_active(),
            expected_active,
            "regen_bar_lvl={lvl} active mismatch"
        );
    }

    // 3. Initial/SHM VehicleSpeedChanged syncs both lifecycle & vehicle_tel speed cleanly.
    eng.handle_input(KodoInput::VehicleSpeedChanged(450), t + 0.1);
    assert_eq!(eng.vehicle_telemetry().speed_kph_x10, 450);
    assert_eq!(
        eng.maintenance_action_disabled_badge(),
        Some("Park Required")
    );
}

#[test]
fn back_key_and_top_back_touch_never_diverge() {
    use crate::layout::{HIT_TOP_BACK, top_back_hit_rect};
    use mzd_protocol::{
        CapabilitySupport, EEM_VALID_REGEN_EQUIP, EnergyEconomyEvent, GuestStorageBacking,
        GuestStorageInfo, HalHello, IgnitionState, VehicleGear, VehicleRegion,
        VehicleSettingDescriptor,
    };

    /// Clones `eng` into A and B, runs `HardKey::Back` on A and `TouchDown + TouchUp` inside the
    /// active top-left `<` back hit target on B, and asserts 100% bit-exact equivalence across
    /// NavStack, screen, focus zones, editing flags, overlays, and emitted actions.
    fn assert_back_equiv(eng: &KodoEngine, label: &str, ts: f64) -> KodoEngine {
        let mut a = eng.clone();
        let mut b = eng.clone();
        let _ = a.drain_actions().count();
        let _ = b.drain_actions().count();

        let rect = top_back_hit_rect(eng.frame().screen).unwrap_or(HIT_TOP_BACK);
        let (bx, by) = rect.center();

        a.handle_input(KodoInput::KeyPress(HardKey::Back), ts);
        b.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: bx,
                y: by,
            },
            ts,
        );
        b.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: bx,
                y: by,
            },
            ts + 0.02,
        );

        let acts_a: Vec<_> = a.drain_actions().collect();
        let acts_b: Vec<_> = b.drain_actions().collect();
        assert_eq!(
            a.nav_stack(),
            b.nav_stack(),
            "[{label}] NavStack diverged between HardKey::Back and top-left '<' touch"
        );
        assert_eq!(
            a.frame().nav_route,
            b.frame().nav_route,
            "[{label}] frame.nav_route diverged"
        );
        assert_eq!(
            a.frame().nav_depth,
            b.frame().nav_depth,
            "[{label}] frame.nav_depth diverged"
        );
        assert_eq!(
            a.frame().screen,
            b.frame().screen,
            "[{label}] screen diverged"
        );
        assert_eq!(
            a.frame().prev_screen,
            b.frame().prev_screen,
            "[{label}] prev_screen diverged"
        );
        assert_eq!(
            a.frame().home_idx,
            b.frame().home_idx,
            "[{label}] home_idx diverged"
        );
        assert_eq!(
            a.frame().set_zone,
            b.frame().set_zone,
            "[{label}] set_zone diverged"
        );
        assert_eq!(
            a.frame().set_cat_idx,
            b.frame().set_cat_idx,
            "[{label}] set_cat_idx diverged"
        );
        assert_eq!(
            a.frame().set_row_idx,
            b.frame().set_row_idx,
            "[{label}] set_row_idx diverged"
        );
        assert_eq!(
            a.frame().expanded_phone_idx,
            b.frame().expanded_phone_idx,
            "[{label}] expanded_phone_idx diverged"
        );
        assert_eq!(
            a.frame().vehicle_tab,
            b.frame().vehicle_tab,
            "[{label}] vehicle_tab diverged"
        );
        assert_eq!(
            a.frame().vehicle_zone,
            b.frame().vehicle_zone,
            "[{label}] vehicle_zone diverged"
        );
        assert_eq!(
            a.frame().vehicle_maint_editing,
            b.frame().vehicle_maint_editing,
            "[{label}] vehicle_maint_editing diverged"
        );
        assert_eq!(
            a.frame().vehicle_maint_adjusting,
            b.frame().vehicle_maint_adjusting,
            "[{label}] vehicle_maint_adjusting diverged"
        );
        assert_eq!(
            a.frame().map.panned,
            b.frame().map.panned,
            "[{label}] map.panned diverged"
        );
        assert_eq!(
            a.frame().fm_mode,
            b.frame().fm_mode,
            "[{label}] fm_mode diverged"
        );
        assert_eq!(
            a.frame().standby_mode,
            b.frame().standby_mode,
            "[{label}] standby_mode diverged"
        );
        assert_eq!(
            a.frame().pairing_active,
            b.frame().pairing_active,
            "[{label}] pairing_active diverged"
        );
        assert_eq!(
            a.frame().confirm_active,
            b.frame().confirm_active,
            "[{label}] confirm_active diverged"
        );
        assert_eq!(
            acts_a, acts_b,
            "[{label}] emitted KodoActions diverged between HardKey::Back and top-left '<' touch"
        );
        a
    }

    // Build a fully-equipped engine (i-ELOOP + Vehicle settings + paired phones + offline map + USB tracks)
    let mut base = wake_engine();
    base.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
    base.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.0,
    );
    base.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        1.0,
    );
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
        60,
        |_| 0,
        |k| VehicleSettingValue::Int(vehicle_setting_default_i32(k)),
    );
    base.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh_st), 1.0);
    base.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", false, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    base.handle_input(
        KodoInput::MapPackChanged {
            loaded: true,
            region: StackStr::from_str_trunc("Wisconsin"),
            center_lat: 43.0747,
            center_lon: -89.3842,
        },
        1.0,
    );
    base.handle_input(
        KodoInput::MapGpsFix {
            lat_deg: 43.0747,
            lon_deg: -89.3842,
            heading_deg: 90.0,
            speed_mps: 0.0,
        },
        1.0,
    );
    let t = step_frames(&mut base, 20, 1.0 / 60.0, 1.0);

    // 1. FM Radio: FineTune -> Presets -> Home, plus USB Audio -> Home
    {
        let mut e = base.clone();
        e.handle_input(KodoInput::GoScreen(Screen::Fm), t);
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Presets -> FineTune
        assert_eq!(e.frame().fm_mode, FmMode::FineTune);
        let e = assert_back_equiv(&e, "Fm/FineTune", t + 0.1);
        assert_eq!(e.frame().screen, Screen::Fm);
        assert_eq!(e.frame().fm_mode, FmMode::Presets);
        let e = assert_back_equiv(&e, "Fm/Presets", t + 0.2);
        assert_eq!(e.frame().screen, Screen::Home);
        assert_eq!(e.nav_route(), NavRoute::Home);

        let mut e_usb = base.clone();
        e_usb.handle_input(KodoInput::GoScreen(Screen::Fm), t);
        e_usb.handle_input(KodoInput::SetAudioSource(AudioSource::Usb), t);
        let e_usb = assert_back_equiv(&e_usb, "Fm/Usb", t + 0.3);
        assert_eq!(e_usb.frame().screen, Screen::Home);
    }

    // 2. Maps: panned -> recenter -> Home, plus Confirm overlay over Maps
    {
        let mut e = base.clone();
        e.handle_input(KodoInput::GoScreen(Screen::Maps), t);
        e.handle_input(KodoInput::KeyPress(HardKey::Right), t); // pan
        assert!(e.frame().map.panned);
        let e = assert_back_equiv(&e, "Maps/Panned", t + 0.1);
        assert_eq!(e.frame().screen, Screen::Maps);
        assert!(!e.frame().map.panned);
        let e = assert_back_equiv(&e, "Maps/Centered", t + 0.2);
        assert_eq!(e.frame().screen, Screen::Home);

        let mut e_conf = base.clone();
        e_conf.handle_input(KodoInput::GoScreen(Screen::Maps), t);
        e_conf.handle_input(
            KodoInput::SspConfirmRequest {
                device_name: StackStr::from_str_trunc("iPhone"),
                passkey: 123_456,
            },
            t,
        );
        assert!(e_conf.frame().confirm_active.is_some());
        let e_conf = assert_back_equiv(&e_conf, "Maps/ConfirmDialog", t + 0.3);
        assert!(e_conf.frame().confirm_active.is_none());
        assert_eq!(e_conf.frame().screen, Screen::Maps);
    }

    // 3. Vehicle: all 3 tabs, Actions, Maintenance Detail (Oil/Tires/Scheduled), Slider Adjust, and Confirm!
    {
        for (tab_idx, expected_tab) in [
            (0usize, VehicleTab::IEloop),
            (1, VehicleTab::Economy),
            (2, VehicleTab::Maintenance),
        ] {
            let mut e = base.clone();
            e.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
            if tab_idx > 0 {
                e.handle_input(KodoInput::CommanderRotate(tab_idx as i8), t);
            }
            assert_eq!(e.frame().vehicle_tab, expected_tab);
            let e_tabs = assert_back_equiv(&e, &format!("Vehicle/{expected_tab:?}/Tabs"), t + 0.1);
            assert_eq!(e_tabs.frame().screen, Screen::Home);

            if expected_tab.action_count() > 0 {
                let mut e_act = e.clone();
                e_act.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
                assert_eq!(e_act.frame().vehicle_zone, VehicleZone::Actions);
                let e_act = assert_back_equiv(
                    &e_act,
                    &format!("Vehicle/{expected_tab:?}/Actions"),
                    t + 0.2,
                );
                assert_eq!(e_act.frame().screen, Screen::Home);
            }
        }

        // Maintenance Detail (Fixed Oil) -> Distance Slider Adjust -> Detail -> Summary -> Home
        let mut e = base.clone();
        e.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
        e.vehicle_telemetry_mut().maint_schedules.oil.enabled = true;
        e.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
        e.handle_input(KodoInput::CommanderRotate(2), t); // Maintenance
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Actions (Oil)
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Open Oil Detail
        assert_eq!(
            e.nav_route(),
            NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
        );
        assert_eq!(e.nav_stack().depth(), 3);
        e.handle_input(KodoInput::CommanderRotate(2), t); // Distance slider
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Enter slider adjust
        assert!(e.frame().vehicle_maint_adjusting);

        // Step 1: Slider Adjust -> Detail
        let e = assert_back_equiv(&e, "Vehicle/MaintDetail/SliderAdjust", t + 0.1);
        assert!(!e.frame().vehicle_maint_adjusting);
        assert!(e.frame().vehicle_maint_editing);
        assert_eq!(
            e.nav_route(),
            NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
        );

        // Step 2: ConfirmDialog inside Detail -> cancels confirm, stays in Detail!
        let mut e_conf = e.clone();
        let (edit_rows, edit_rc) = e_conf
            .vehicle_telemetry()
            .maint_schedules
            .edit_rows(MaintenanceServiceId::Oil);
        let reset_er = edit_rows[..edit_rc]
            .iter()
            .position(|&k| k == MaintenanceEditRowKind::ResetAction)
            .unwrap();
        e_conf.activate_maint_edit_row(MaintenanceServiceId::Oil, reset_er);
        assert!(e_conf.frame().confirm_active.is_some());
        let e_conf = assert_back_equiv(&e_conf, "Vehicle/MaintDetail/Confirm", t + 0.15);
        assert!(e_conf.frame().confirm_active.is_none());
        assert_eq!(
            e_conf.nav_route(),
            NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
        );

        // Step 3: Detail -> Maintenance summary
        let e = assert_back_equiv(&e, "Vehicle/MaintDetail/Oil", t + 0.2);
        assert!(!e.frame().vehicle_maint_editing);
        assert_eq!(e.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
        assert_eq!(e.nav_stack().depth(), 2);

        // Step 4: Maintenance summary -> Home
        let e = assert_back_equiv(&e, "Vehicle/MaintSummary", t + 0.3);
        assert_eq!(e.frame().screen, Screen::Home);
        assert_eq!(e.nav_route(), NavRoute::Home);
    }

    // 4. Settings: all 5 tabs (Rail + Pane + Adjust slider + Expanded phone + SettingsGroup + Confirm)
    {
        for cat_id in [
            SettingCategoryId::Audio,
            SettingCategoryId::Vehicle,
            SettingCategoryId::Display,
            SettingCategoryId::CarPlay,
            SettingCategoryId::System,
        ] {
            let mut e = base.clone();
            e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
            e.handle_input(KodoInput::FocusSettingsCategory(cat_id), t);
            assert_eq!(e.nav_route(), NavRoute::Settings(cat_id));
            let e_rail = assert_back_equiv(&e, &format!("Settings/{cat_id:?}/Rail"), t + 0.1);
            assert_eq!(e_rail.frame().screen, Screen::Home);

            let mut e_pane = e.clone();
            e_pane.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            assert_eq!(e_pane.frame().set_zone, SettingsZone::Pane);
            let e_pane = assert_back_equiv(&e_pane, &format!("Settings/{cat_id:?}/Pane"), t + 0.2);
            assert_eq!(e_pane.frame().screen, Screen::Home);
        }

        // Settings -> Display Slider Adjust -> Pane -> Home
        let mut e = base.clone();
        e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
        e.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::Display),
            t,
        );
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Rail -> Pane
        e.handle_input(KodoInput::CommanderRotate(1), t); // row 1 = Night Trim slider
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Pane -> Adjust
        assert_eq!(e.frame().set_zone, SettingsZone::Adjust);
        let e = assert_back_equiv(&e, "Settings/Display/SliderAdjust", t + 0.1);
        assert_eq!(e.frame().screen, Screen::Settings);
        assert_eq!(e.frame().set_zone, SettingsZone::Pane);
        let e = assert_back_equiv(&e, "Settings/Display/PostAdjustPane", t + 0.2);
        assert_eq!(e.frame().screen, Screen::Home);

        // Settings -> Phones inline expanded phone -> collapse -> Home
        let mut e = base.clone();
        e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
        e.handle_input(
            KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
            t,
        );
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Rail -> Pane
        e.handle_input(KodoInput::CommanderRotate(1), t); // row 1 = Alex's iPhone
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Expand inline
        assert_eq!(e.frame().expanded_phone_idx, Some(0));
        let e = assert_back_equiv(&e, "Settings/Phones/ExpandedPhone", t + 0.1);
        assert_eq!(e.frame().screen, Screen::Settings);
        assert_eq!(e.frame().expanded_phone_idx, None);
        let e = assert_back_equiv(&e, "Settings/Phones/CollapsedPane", t + 0.2);
        assert_eq!(e.frame().screen, Screen::Home);

        // Wave 32B: ALL 5 OEM Vehicle SettingsGroups (0..=4) in BOTH Pane AND Adjust!
        for group in VehicleSettingsGroup::ALL {
            let mut e = base.clone();
            e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
            e.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
                t,
            );
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Rail -> Vehicle group list
            if group.index() > 0 {
                e.handle_input(KodoInput::CommanderRotate(group.index() as i8), t);
            }
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Open SettingsGroup(g)
            assert_eq!(e.nav_route(), NavRoute::SettingsGroup(group.as_u8()));
            assert_eq!(e.frame().set_zone, SettingsZone::Pane);

            // Focus the first Slider or Cycle row in this group and enter SettingsZone::Adjust
            let adj_row = e
                .active_settings_rows()
                .iter()
                .position(|r| {
                    matches!(
                        r.kind,
                        SettingKind::Slider { .. } | SettingKind::Cycle { .. }
                    )
                })
                .expect("every OEM Vehicle group has at least one Slider or Cycle row");
            if adj_row > 0 {
                e.handle_input(KodoInput::CommanderRotate(adj_row as i8), t);
            }
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t); // Pane -> Adjust
            assert_eq!(e.frame().set_zone, SettingsZone::Adjust);

            let e = assert_back_equiv(
                &e,
                &format!("Settings/SettingsGroup({group:?})/Adjust"),
                t + 0.1,
            );
            assert_eq!(e.nav_route(), NavRoute::SettingsGroup(group.as_u8()));
            assert_eq!(e.frame().set_zone, SettingsZone::Pane);

            let e = assert_back_equiv(
                &e,
                &format!("Settings/SettingsGroup({group:?})/Pop"),
                t + 0.2,
            );
            assert_eq!(
                e.nav_route(),
                NavRoute::Settings(SettingCategoryId::Vehicle)
            );
            assert_eq!(
                e.frame().set_row_idx,
                group.index(),
                "popping {group:?} must preserve focus on that group's row in Vehicle root"
            );

            let e = assert_back_equiv(
                &e,
                &format!("Settings/SettingsGroup({group:?})/ParentToHome"),
                t + 0.3,
            );
            assert_eq!(e.frame().screen, Screen::Home);
        }

        // ConfirmDialog over Settings -> cancels confirm cleanly
        let mut e = base.clone();
        e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
        e.open_confirm(ConfirmKind::ClearPairings);
        let e = assert_back_equiv(&e, "Settings/ConfirmDialog", t + 0.1);
        assert!(e.frame().confirm_active.is_none());
        assert_eq!(e.frame().screen, Screen::Settings);
    }

    // 5. CarPlayStandby: DeviceList (idle & connecting), Pairing (from Home & from Settings), Fault
    {
        let mut e = base.clone();
        e.carplay_live = false;
        e.standby_mode = StandbyMode::DeviceList;
        e.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        let e_idle = assert_back_equiv(&e, "CarPlayStandby/DeviceListIdle", t + 0.1);
        assert_eq!(e_idle.frame().screen, Screen::Home);

        let mut e_conn = e.clone();
        e_conn.initiate_connect_device(0, true);
        let e_conn = assert_back_equiv(&e_conn, "CarPlayStandby/DeviceListConnecting", t + 0.1);
        assert_eq!(e_conn.frame().screen, Screen::CarPlayStandby); // cancelled hold first!
        let e_conn = assert_back_equiv(&e_conn, "CarPlayStandby/DeviceListPostCancel", t + 0.2);
        assert_eq!(e_conn.frame().screen, Screen::Home);

        let mut e_pair_settings = base.clone();
        e_pair_settings.carplay_live = false;
        e_pair_settings.standby_mode = StandbyMode::Pairing;
        e_pair_settings.pairing_active = true;
        e_pair_settings.pairing_origin_screen = Screen::Settings;
        e_pair_settings.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        assert_eq!(e_pair_settings.nav_stack().depth(), 3);
        let e_pair_settings = assert_back_equiv(
            &e_pair_settings,
            "CarPlayStandby/PairingFromSettings",
            t + 0.1,
        );
        assert_eq!(e_pair_settings.frame().screen, Screen::Settings);

        let mut e_fault = base.clone();
        e_fault.carplay_live = false;
        e_fault.standby_mode = StandbyMode::Fault;
        e_fault.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        let e_fault = assert_back_equiv(&e_fault, "CarPlayStandby/Fault", t + 0.1);
        assert_eq!(e_fault.frame().screen, Screen::Home);
    }

    // 6. Vehicle Warnings drill-down (`WarningDetail` -> `WarningsList` -> `Maintenance(row 3)` -> `Home`)
    //    + Empty `WarningsList` -> `Maintenance(row 3)` + Critical Warning modal over Vehicle!
    {
        use mzd_protocol::{
            VehicleWarningsEvent, WARN_OIL_PRESSURE, WARN_SRC_0143, WARN_SRC_0157, WARN_TPMS,
        };

        // 6a. Populated Warnings Detail -> List -> Maintenance(row 3) -> Home
        let mut e = base.clone();
        e.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
                warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
                ..Default::default()
            }),
            t,
        );
        // Critical modal is open over Home -> dismiss via OK first, then test back on modal over Vehicle
        assert_eq!(
            e.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t + 0.02);
        assert_eq!(e.frame().confirm_active, None);

        e.handle_input(KodoInput::GoScreen(Screen::Vehicle), t + 0.04);
        e.select_vehicle_tab(VehicleTab::Maintenance);
        e.open_vehicle_warning_detail(WarningId::OilPressure);
        assert_eq!(
            e.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::OilPressure)
        );
        assert_eq!(e.nav_stack().depth(), 4);

        let e = assert_back_equiv(&e, "Vehicle/WarningDetail", t + 0.1);
        assert_eq!(e.nav_route(), NavRoute::VehicleWarningsList);
        assert_eq!(e.nav_stack().depth(), 3);

        let e = assert_back_equiv(&e, "Vehicle/WarningsListPopulated", t + 0.2);
        assert_eq!(e.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
        assert_eq!(
            e.frame().vehicle_maint_focus_row,
            crate::layout::VEHICLE_MAINT_WARNINGS_ROW
        );
        assert_eq!(e.nav_stack().depth(), 2);

        let e = assert_back_equiv(&e, "Vehicle/MaintPostWarnings", t + 0.3);
        assert_eq!(e.frame().screen, Screen::Home);
        assert_eq!(e.nav_route(), NavRoute::Home);

        // 6b. Empty Warnings List -> Maintenance(row 3)
        let mut e_empty = base.clone();
        e_empty.handle_input(KodoInput::GoScreen(Screen::Vehicle), t + 0.04);
        e_empty.select_vehicle_tab(VehicleTab::Maintenance);
        e_empty.open_vehicle_warnings_list();
        assert_eq!(e_empty.nav_route(), NavRoute::VehicleWarningsList);
        let e_empty = assert_back_equiv(&e_empty, "Vehicle/WarningsListEmpty", t + 0.1);
        assert_eq!(
            e_empty.nav_route(),
            NavRoute::Vehicle(VehicleTab::Maintenance)
        );
        assert_eq!(
            e_empty.frame().vehicle_maint_focus_row,
            crate::layout::VEHICLE_MAINT_WARNINGS_ROW
        );

        // 6c. Critical Warning modal open over Vehicle -> Back and top-left '<' both dismiss (ack) cleanly
        let mut e_crit = base.clone();
        e_crit.handle_input(KodoInput::GoScreen(Screen::Vehicle), t + 0.04);
        e_crit.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157,
                warning_bits_lo: WARN_OIL_PRESSURE,
                ..Default::default()
            }),
            t + 0.06,
        );
        assert_eq!(
            e_crit.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        let e_crit = assert_back_equiv(&e_crit, "Vehicle/CriticalWarningModal", t + 0.1);
        assert_eq!(e_crit.frame().confirm_active, None);
        assert_eq!(e_crit.frame().screen, Screen::Vehicle);
    }
    let _ = t;
}

#[test]
fn wave32a_nav_stack_lifecycle_maint_detail_single_back_and_reverse_preservation() {
    use crate::layout::{HIT_TOP_BACK, VEHICLE_TAB_XS_3, VEHICLE_TAB_Y, vehicle_maint_row_y};
    use mzd_protocol::{EEM_VALID_REGEN_EQUIP, EnergyEconomyEvent};

    // 1. Unit checks on fixed-capacity zero-alloc NavStack
    let mut stack = NavStack::new();
    assert_eq!(stack.len(), 1);
    assert_eq!(stack.depth(), 1);
    assert_eq!(stack.top(), NavRoute::Home);
    assert_eq!(stack.parent(), None);
    assert_eq!(stack.pop(), None, "root Home must never pop");
    assert!(stack.push(NavRoute::Vehicle(VehicleTab::Maintenance)));
    assert!(
        !stack.push(NavRoute::Vehicle(VehicleTab::Maintenance)),
        "idempotent top push"
    );
    assert!(stack.push(NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)));
    assert_eq!(stack.depth(), 3);
    assert_eq!(
        stack.parent(),
        Some(NavRoute::Vehicle(VehicleTab::Maintenance))
    );
    assert_eq!(
        stack.pop(),
        Some(NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil))
    );
    assert_eq!(stack.top(), NavRoute::Vehicle(VehicleTab::Maintenance));
    assert_eq!(stack.depth(), 2);

    // 2. Maintenance detail: single '<' top-left, tapping old inner header is a no-op,
    //    tapping Maintenance top tab pops cleanly, and Reverse preserves NavStack untouched!
    let mut eng = wake_engine();
    eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        1.0,
    );
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 1.0);
    let t = step_frames(&mut eng, 20, 1.0 / 60.0, 1.0);
    let tap = |e: &mut KodoEngine, x: f32, y: f32, ts: f64| {
        e.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x,
                y,
            },
            ts,
        );
        e.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x,
                y,
            },
            ts + 0.02,
        );
    };

    // Tap Maintenance tab -> tap Oil Change row -> enters VehicleMaintDetail(Oil)
    tap(&mut eng, VEHICLE_TAB_XS_3[2], VEHICLE_TAB_Y, t);
    assert_eq!(eng.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
    tap(&mut eng, 560.0, vehicle_maint_row_y(0), t + 0.05);
    assert!(eng.frame().vehicle_maint_editing);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
    );
    assert_eq!(eng.nav_stack().depth(), 3);

    // Tapping the old right-column header ("Oil Change" at 420, 142) MUST NOT pop detail anymore!
    tap(&mut eng, 420.0, 142.0, t + 0.10);
    assert!(eng.frame().vehicle_maint_editing);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
    );

    // FMVSS 111 Hardware Reverse preempts at 0 ms & restores VehicleMaintDetail(Oil) with NavStack intact!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, t + 0.15);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.20);
    assert_eq!(eng.frame().screen, Screen::Vehicle);
    assert!(eng.frame().vehicle_maint_editing);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
    );

    // Tapping "Maintenance" in the top tab bar pops cleanly back to the 3 summary rows!
    tap(&mut eng, VEHICLE_TAB_XS_3[2], VEHICLE_TAB_Y, t + 0.25);
    assert!(!eng.frame().vehicle_maint_editing);
    assert_eq!(eng.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
    assert_eq!(eng.nav_stack().depth(), 2);

    // Re-open Tire Rotation detail, then tap single top-left '<' to pop back to summary!
    tap(&mut eng, 560.0, vehicle_maint_row_y(1), t + 0.30);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Tires)
    );
    let (bx, by) = HIT_TOP_BACK.center();
    tap(&mut eng, bx, by, t + 0.35);
    assert!(!eng.frame().vehicle_maint_editing);
    assert_eq!(eng.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
}

#[test]
fn wave32a_audit_regressions_pairing_origin_reverse_ieloop_replace_top_and_focus_cat() {
    use crate::layout::HIT_TOP_BACK;
    use mzd_protocol::{EEM_VALID_REGEN_EQUIP, EnergyEconomyEvent};

    // P2-1: NavStack::replace_top() never overwrites root entries[0] == Home, and push saturates at NAV_STACK_CAP.
    let mut stack = NavStack::new();
    stack.replace_top(NavRoute::Fm);
    assert_eq!(stack.as_slice(), &[NavRoute::Home, NavRoute::Fm]);
    assert_eq!(stack.len(), 2);
    stack.replace_top(NavRoute::Maps);
    assert_eq!(stack.as_slice(), &[NavRoute::Home, NavRoute::Maps]);
    let mut root_only = NavStack::new();
    root_only.replace_top(NavRoute::Home);
    assert_eq!(root_only.as_slice(), &[NavRoute::Home]);
    assert_eq!(root_only.len(), 1);
    assert!(root_only.push(NavRoute::Settings(SettingCategoryId::Vehicle)));
    assert!(root_only.push(NavRoute::SettingsGroup(1)));
    assert!(root_only.push(NavRoute::CarPlayStandby));
    assert_eq!(root_only.len(), NAV_STACK_CAP);
    assert!(root_only.push(NavRoute::Fm)); // saturates top cleanly without exceeding NAV_STACK_CAP
    assert_eq!(root_only.len(), NAV_STACK_CAP);
    assert_eq!(root_only.as_slice()[0], NavRoute::Home);
    assert_eq!(root_only.top(), NavRoute::Fm);

    // P1-1: Pairing opened from Settings -> Phones and exited MUST NOT poison subsequent
    // CarPlayStandby (Fault) opened from Home into popping back to Settings!
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::CarPlayConnected(false), 1.0);
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 1.0);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
        1.0,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.02); // Rail -> Pane (row 0 = Pair New)
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.04); // Open Pairing Horizon from Settings!
    assert!(eng.frame().pairing_horizon_open);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 1.06); // Exit Pairing back to Settings
    assert_eq!(eng.frame().screen, Screen::Settings);
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 1.08); // Back to Home
    assert_eq!(eng.frame().screen, Screen::Home);
    eng.handle_input(KodoInput::KeyPress(HardKey::Home), 1.10); // Ensure Home Stop 0
    eng.handle_input(
        KodoInput::CarPlayFault(Some(StackStr::from_str_trunc("Wi-Fi unavailable"))),
        1.12,
    );
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.14); // Enter Fault standby from Home
    assert_eq!(eng.frame().screen, Screen::CarPlayStandby);
    assert_eq!(eng.frame().standby_mode, StandbyMode::Fault);
    assert_eq!(
        eng.nav_stack().as_slice(),
        &[NavRoute::Home, NavRoute::CarPlayStandby]
    );
    let mut eng_touch = eng.clone();
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 1.16);
    let (bx, by) = HIT_TOP_BACK.center();
    eng_touch.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: bx,
            y: by,
        },
        1.16,
    );
    eng_touch.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: bx,
            y: by,
        },
        1.18,
    );
    assert_eq!(eng.frame().screen, Screen::Home);
    assert_eq!(eng_touch.frame().screen, Screen::Home);
    assert_eq!(eng.nav_stack(), eng_touch.nav_stack());

    // P1-2: EnergyEconomyUpdated(regen_type=2) arriving during FMVSS 111 Reverse over
    // VehicleMaintDetail(Oil) MUST NOT hijack vehicle_tab to IEloop or desync NavStack!
    let mut rev_eng = wake_engine();
    assert!(!rev_eng.vehicle_has_ieloop());
    rev_eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 2.0);
    assert_eq!(rev_eng.frame().vehicle_tab, VehicleTab::Economy);
    rev_eng.handle_input(KodoInput::CommanderRotate(1), 2.02); // Economy -> Maintenance
    rev_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.04); // Actions (Oil)
    rev_eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.06); // Enter Oil Detail
    assert!(rev_eng.frame().vehicle_maint_editing);
    assert_eq!(
        rev_eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
    );
    rev_eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 2.08);
    assert_eq!(rev_eng.frame().screen, Screen::Reverse);
    // Late 0x0148 i-ELOOP frame arrives during Reverse!
    rev_eng.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        2.10,
    );
    rev_eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 2.12);
    assert_eq!(rev_eng.frame().screen, Screen::Vehicle);
    assert_eq!(rev_eng.frame().vehicle_tab, VehicleTab::Maintenance);
    assert!(rev_eng.frame().vehicle_maint_editing);
    assert_eq!(
        rev_eng.nav_route(),
        NavRoute::VehicleMaintDetail(MaintenanceServiceId::Oil)
    );
    // Single Back pops Oil detail -> Maintenance summary cleanly (never swallowed!)
    rev_eng.handle_input(KodoInput::KeyPress(HardKey::Back), 2.14);
    assert_eq!(rev_eng.frame().screen, Screen::Vehicle);
    assert!(!rev_eng.frame().vehicle_maint_editing);
    assert_eq!(
        rev_eng.nav_route(),
        NavRoute::Vehicle(VehicleTab::Maintenance)
    );
    rev_eng.handle_input(KodoInput::KeyPress(HardKey::Back), 2.16);
    assert_eq!(rev_eng.frame().screen, Screen::Home);

    // P2-2: FocusSettingsCategory arriving during non-hw Reverse over Screen::Settings keeps NavStack synced!
    let mut cat_eng = wake_engine();
    cat_eng.handle_input(KodoInput::GoScreen(Screen::Settings), 3.0);
    assert_eq!(
        cat_eng.nav_route(),
        NavRoute::Settings(SettingCategoryId::Audio)
    );
    cat_eng.handle_input(KodoInput::GoScreen(Screen::Reverse), 3.02); // non-hw Reverse preview
    assert_eq!(cat_eng.frame().screen, Screen::Reverse);
    cat_eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Display),
        3.04,
    );
    cat_eng.handle_input(KodoInput::KeyPress(HardKey::Back), 3.06); // Exit non-hw Reverse -> Settings
    assert_eq!(cat_eng.frame().screen, Screen::Settings);
    assert_eq!(
        cat_eng.nav_route(),
        NavRoute::Settings(SettingCategoryId::Display)
    );
    assert_eq!(
        cat_eng.frame().set_cat_idx,
        cat_eng
            .category_index(SettingCategoryId::Display)
            .expect("Display category")
    );
}

#[test]
fn wave32b_oem_grouped_vehicle_settings_system_units_bypass_and_dynamic_resilience() {
    use crate::layout::{
        HIT_SETTINGS_RAIL, HIT_SUB_CARPLAY_STATUS, HIT_TOP_BACK_GROUP_TITLE,
        SETTINGS_LIST_GROUP_SUBPAGE, SETTINGS_LIST_VEHICLE_GROUPS,
    };
    use mzd_protocol::{
        CapabilitySupport, EEM_VALID_CLUSTER_AVG, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_TOTALS,
        EEM_VALID_IELOOP_WARN, EEM_VALID_UNITS, EnergyEconomyEvent, GuestStorageBacking,
        GuestStorageInfo, HalHello, IgnitionState, MAINT_VALID_OIL_DTR_PCT, MaintenanceAction,
        MaintenanceEvent, VehicleGear, VehicleRegion, VehicleSettingDescriptor,
    };

    fn make_veh_state(keys: &[VehicleSettingKey], hud_verified: bool) -> KodoVehicleState {
        let hello = HalHello {
            board_id: "mazda-gen1-imx6q".into(),
            display: [800, 480],
            has_backup_camera: true,
            has_carplay: true,
            has_tuner: true,
            has_hud: hud_verified,
            hud_support: if hud_verified {
                CapabilitySupport::Verified
            } else {
                CapabilitySupport::Unsupported
            },
            hud_live_tx_enabled: hud_verified,
            bose_amp: true,
            max_volume: 63,
            region: VehicleRegion::NorthAmerica,
            boot1_bytes: 0,
            verified_eq_mask: 0,
            verified_bcm_mask: keys.iter().fold(0u32, |acc, &k| acc | k.mask_bit()),
            audio_eq: Vec::new(),
            vehicle_settings: keys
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
        KodoVehicleState::from_hal_hello(
            &hello,
            70,
            |_| 0,
            |k| {
                if k.is_bool() {
                    VehicleSettingValue::Bool(vehicle_setting_default_i32(k) != 0)
                } else {
                    VehicleSettingValue::Int(vehicle_setting_default_i32(k))
                }
            },
        )
    }

    // 1. Exact 1:1 partition of all 31 typed VehicleSettingKey entries across 5 Vehicle groups (28) + System (3)
    let mut seen = [false; VEHICLE_BCM_COUNT];
    let mut total_count = 0usize;
    for group in VehicleSettingsGroup::ALL {
        assert_eq!(VehicleSettingsGroup::from_u8(group.as_u8()), Some(group));
        for &key in group.keys() {
            assert_eq!(VehicleSettingsGroup::for_key(key), Some(group));
            let slot = vehicle_setting_key_slot(key).expect("typed key slot");
            assert!(!seen[slot], "duplicate VehicleSettingsGroup key {key:?}");
            seen[slot] = true;
            total_count += 1;
        }
    }
    for &key in &SYSTEM_BCM_UI_ORDER {
        assert_eq!(VehicleSettingsGroup::for_key(key), None);
        let slot = vehicle_setting_key_slot(key).expect("system bcm key slot");
        assert!(!seen[slot], "duplicate SYSTEM_BCM_UI_ORDER key {key:?}");
        seen[slot] = true;
        total_count += 1;
    }
    assert_eq!(total_count, VEHICLE_BCM_COUNT);
    assert!(seen.iter().all(|&b| b));

    // 2. System-only regional keys MUST NOT create an empty Vehicle tab (`has_any_vehicle() == false`)!
    let mut eng = wake_engine();
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.0,
    );
    let sys_only = make_veh_state(&SYSTEM_BCM_UI_ORDER, false);
    assert!(!sys_only.has_any_vehicle());
    assert!(sys_only.has_any_system_vehicle_units());
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(sys_only), 1.0);
    assert_eq!(eng.settings_cats().len(), 4);
    assert!(eng.category_index(SettingCategoryId::Vehicle).is_none());
    let sys_idx = eng.category_index(SettingCategoryId::System).unwrap();
    assert_eq!(
        eng.settings_cats()[sys_idx].rows[0].id,
        SettingRowId::VehicleSetting(VehicleSettingKey::DistanceUnitMiles)
    );
    assert_eq!(
        eng.settings_cats()[sys_idx].rows[1].id,
        SettingRowId::VehicleSetting(VehicleSettingKey::TempUnitFahrenheit)
    );
    assert_eq!(
        eng.settings_cats()[sys_idx].rows[2].id,
        SettingRowId::VehicleSetting(VehicleSettingKey::FuelTripASync)
    );
    assert_eq!(
        eng.settings_cats()[sys_idx].rows[2].label_str(),
        "Sync Avg Fuel & Trip A"
    );

    // 3. Smart single-group bypass: only Door Locks live -> 5 tabs, Vehicle shows Door Locks rows directly!
    let locks_only = make_veh_state(VehicleSettingsGroup::DoorLocks.keys(), false);
    assert!(locks_only.has_any_vehicle());
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(locks_only), 1.1);
    assert!(!eng.is_vehicle_group_mode());
    let v_idx = eng.category_index(SettingCategoryId::Vehicle).unwrap();
    assert_eq!(
        eng.settings_cats()[v_idx].rows.len(),
        VehicleSettingsGroup::DoorLocks.keys().len()
    );
    assert_eq!(
        eng.settings_cats()[v_idx].rows[0].id,
        SettingRowId::VehicleSetting(VehicleSettingKey::WalkAwayLock)
    );
    // Strict zero-duplicate invariant in bypass mode: vehicle_group_rows stays empty
    for group in VehicleSettingsGroup::ALL {
        assert!(eng.vehicle_group_rows(group).is_empty());
    }

    // 4. Empty-group auto-hide: 2 non-empty groups (ADD + Door Locks) -> shows ONLY those 2 group rows!
    let two_groups = make_veh_state(
        &[
            VehicleSettingKey::HudHeight,
            VehicleSettingKey::WalkAwayLock,
            VehicleSettingKey::DoorLockMode,
        ],
        true,
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(two_groups), 1.2);
    assert!(eng.is_vehicle_group_mode());
    let v_idx = eng.category_index(SettingCategoryId::Vehicle).unwrap();
    let group_ids: Vec<SettingRowId> = eng.settings_cats()[v_idx]
        .rows
        .iter()
        .map(|r| r.id)
        .collect();
    assert_eq!(
        group_ids,
        vec![
            SettingRowId::VehicleGroup(VehicleSettingsGroup::ActiveDrivingDisplay),
            SettingRowId::VehicleGroup(VehicleSettingsGroup::DoorLocks),
        ]
    );
    // ADD group has HudHeight + VehicleHudBrightnessPercent fallback (`2` rows)
    assert_eq!(
        eng.vehicle_group_rows(VehicleSettingsGroup::ActiveDrivingDisplay)
            .len(),
        2
    );

    // 5. Full 31-key trim: touch tap opens group, suppressed rail/Up/Left/Right inside group,
    //    live BCM echo updates row without losing focus/Adjust, and dynamic capability removal pops safely!
    let all_state = make_veh_state(&VEHICLE_BCM_UI_ORDER, true);
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(all_state), 1.3);
    assert!(eng.is_vehicle_group_mode());
    eng.handle_input(KodoInput::GoScreen(Screen::Settings), 1.32);
    eng.handle_input(
        KodoInput::FocusSettingsCategory(SettingCategoryId::Vehicle),
        1.34,
    );
    assert_eq!(eng.settings_list_layout(), SETTINGS_LIST_VEHICLE_GROUPS);
    assert_eq!(eng.active_settings_rows().len(), 5);

    // Touch tap row 2 ("Door Locks") directly on Vehicle root!
    let locks_y =
        SETTINGS_LIST_VEHICLE_GROUPS.row_top + 2.0 * SETTINGS_LIST_VEHICLE_GROUPS.row_pitch;
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 300.0,
            y: locks_y,
        },
        1.40,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 300.0,
            y: locks_y,
        },
        1.42,
    );
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
    );
    assert_eq!(eng.settings_list_layout(), SETTINGS_LIST_GROUP_SUBPAGE);
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);

    // Tapping row 0 at y = 114 (inside hidden HIT_SETTINGS_RAIL band 64..142!) MUST toggle row 0
    // (WalkAwayLock), NOT jump to an invisible sibling category tab!
    let _ = eng.drain_actions().count();
    let row0_y = SETTINGS_LIST_GROUP_SUBPAGE.row_top;
    assert!(HIT_SETTINGS_RAIL.contains(300.0, row0_y));
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 300.0,
            y: row0_y,
        },
        1.45,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 300.0,
            y: row0_y,
        },
        1.47,
    );
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
    );
    assert!(eng.drain_actions().any(|a| matches!(
        a,
        KodoAction::SetVehicleSetting {
            key: VehicleSettingKey::WalkAwayLock,
            value: KodoSettingValue::Bool(true)
        }
    )));

    // HardKey::Up at row 0 and HardKey::Left/Right in Pane inside SettingsGroup MUST NOT enter Rail or switch tabs!
    eng.handle_input(KodoInput::KeyPress(HardKey::Up), 1.50);
    eng.handle_input(KodoInput::KeyPress(HardKey::Left), 1.51);
    eng.handle_input(KodoInput::KeyPress(HardKey::Right), 1.52);
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
    );
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);

    // Focus DoorLockMode (row 1) -> Adjust -> live BCM CAN echo updates WalkAwayLock without losing Adjust!
    eng.handle_input(KodoInput::CommanderRotate(1), 1.55);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.56);
    assert_eq!(eng.frame().set_zone, SettingsZone::Adjust);
    let mut echoed = all_state;
    echoed.set_bcm_value(
        VehicleSettingKey::WalkAwayLock,
        &VehicleSettingValue::Bool(true),
    );
    echoed.set_bcm_value(
        VehicleSettingKey::DistanceUnitMiles,
        &VehicleSettingValue::Bool(false),
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(echoed), 1.58);
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::DoorLocks.as_u8())
    );
    assert_eq!(eng.frame().set_zone, SettingsZone::Adjust);
    assert_eq!(eng.frame().set_row_idx, 1);
    assert!(matches!(
        eng.find_setting_row(SettingRowId::VehicleSetting(
            VehicleSettingKey::WalkAwayLock
        ))
        .map(|r| r.kind),
        Some(SettingKind::Toggle { on: true })
    ));
    assert!(matches!(
        eng.find_setting_row(SettingRowId::VehicleSetting(
            VehicleSettingKey::DistanceUnitMiles
        ))
        .map(|r| r.kind),
        Some(SettingKind::Cycle { idx: 0, .. })
    ));

    // Dynamic capability removal #1: Door Locks disappears while open mid-Adjust -> pops cleanly to Settings(Vehicle) + Pane!
    let without_locks = make_veh_state(
        &[
            VehicleSettingKey::HudActive,
            VehicleSettingKey::HighBeamControl,
        ],
        true,
    );
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(without_locks), 1.60);
    assert_eq!(
        eng.nav_route(),
        NavRoute::Settings(SettingCategoryId::Vehicle)
    );
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);

    // Dynamic capability collapse #2: open Lighting mid-Adjust -> trim collapses to 1 group (single-group bypass) -> pops cleanly!
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(all_state), 1.65);
    eng.open_vehicle_settings_group(VehicleSettingsGroup::Lighting);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.66); // Adjust row 0 (Headlight Sens.)
    assert_eq!(eng.frame().set_zone, SettingsZone::Adjust);
    let lighting_only = make_veh_state(VehicleSettingsGroup::Lighting.keys(), false);
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(lighting_only), 1.68);
    assert!(!eng.is_vehicle_group_mode());
    assert_eq!(
        eng.nav_route(),
        NavRoute::Settings(SettingCategoryId::Vehicle)
    );
    assert_eq!(eng.frame().set_zone, SettingsZone::Pane);

    // Dynamic capability wipe #3: open ADD -> all Vehicle items disappear -> Vehicle tab removed cleanly!
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(all_state), 1.70);
    eng.open_vehicle_settings_group(VehicleSettingsGroup::ActiveDrivingDisplay);
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(sys_only), 1.72);
    assert!(eng.category_index(SettingCategoryId::Vehicle).is_none());
    assert_eq!(
        eng.nav_route(),
        NavRoute::Settings(SettingCategoryId::Audio)
    );
    assert_eq!(eng.frame().set_zone, SettingsZone::Rail);

    // Tapping `< <Group Name>` title label routes straight through `navigate_back()`!
    eng.handle_input(KodoInput::VehicleCapabilitiesUpdated(all_state), 1.75);
    eng.open_vehicle_settings_group(VehicleSettingsGroup::Lighting);
    assert_eq!(
        eng.nav_route(),
        NavRoute::SettingsGroup(VehicleSettingsGroup::Lighting.as_u8())
    );
    let (tx, ty) = (
        HIT_TOP_BACK_GROUP_TITLE.x0 + 180.0,
        HIT_TOP_BACK_GROUP_TITLE.center().1,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: tx,
            y: ty,
        },
        1.78,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: tx,
            y: ty,
        },
        1.80,
    );
    assert_eq!(
        eng.nav_route(),
        NavRoute::Settings(SettingCategoryId::Vehicle)
    );
    assert_eq!(
        eng.frame().set_row_idx,
        VehicleSettingsGroup::Lighting.index()
    );

    // Leaving Lighting at row 8 via top-right CarPlay dot + ToggleReturnFromCarPlay never panics OOB!
    eng.handle_input(KodoInput::CarPlayConnected(true), 1.85);
    eng.open_vehicle_settings_group(VehicleSettingsGroup::Lighting);
    eng.handle_input(KodoInput::CommanderRotate(8), 1.86);
    assert_eq!(eng.frame().set_row_idx, 8);
    let (cx, cy) = HIT_SUB_CARPLAY_STATUS.center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: cx,
            y: cy,
        },
        1.88,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: cx,
            y: cy,
        },
        1.90,
    );
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    eng.handle_input(KodoInput::ToggleReturnFromCarPlay, 1.92);
    assert_eq!(eng.frame().screen, Screen::Settings);
    assert!(eng.frame().set_row_idx < eng.active_settings_rows().len());

    // 6. Verify canonical `mzd-protocol @ e95cbbe` helper parity
    let eco = EnergyEconomyEvent {
        valid_mask: EEM_VALID_CLUSTER_AVG
            | EEM_VALID_UNITS
            | EEM_VALID_IELOOP_BARS
            | EEM_VALID_IELOOP_TOTALS
            | EEM_VALID_IELOOP_WARN,
        cluster_avg_fuel_raw: 749,
        dist_unit_cfg: 1,
        fuel_unit_cfg: 2,
        cap_charge_bar_lvl: 5,
        cap_soc_pct_warn: 82,
        regen_power_iel_raw: 1_500,
        elec_load_iel_raw: 340,
        ..EnergyEconomyEvent::default()
    };
    eng.handle_input(KodoInput::EnergyEconomyUpdated(eco), 2.0);
    let tel = eng.vehicle_telemetry();
    assert_eq!(tel.cap_charge_bars(), eco.cap_charge_bars());
    assert_eq!(tel.cap_soc_raw_valid(), eco.cap_soc_pct());
    assert_eq!(tel.regen_watts(), eco.regen_watts());
    assert_eq!(tel.elec_load_watts(), eco.elec_load_watts());
    assert_eq!(
        tel.cluster_avg_in_unit(FuelEconomyUnit::MpgUs),
        eco.cluster_avg_fuel_us_mpg_x10()
            .map(|v| f32::from(v) * 0.1)
    );
    assert_eq!(
        tel.cluster_avg_in_unit(FuelEconomyUnit::KmPerL),
        eco.cluster_avg_fuel_km_per_l_x10()
            .map(|v| f32::from(v) * 0.1)
    );
    let maint = MaintenanceEvent {
        valid_mask: MAINT_VALID_OIL_DTR_PCT,
        oil_deterioration_pct: 64,
        ..MaintenanceEvent::default()
    };
    eng.handle_input(KodoInput::MaintenanceUpdated(maint), 2.02);
    assert_eq!(eng.vehicle_telemetry().oil_life_pct(), maint.oil_life_pct());
    assert_eq!(
        encode_mazda_maint_period_days(Some(45)),
        MaintenanceAction::encode_scheduled_period_days(Some(45))
    );
    assert_eq!(
        VehicleSettingKey::AutoRelockTimeSec.discrete_values(),
        Some(&[30, 60, 90][..])
    );
}

#[test]
fn wave32b_exhaustive_reverse_interrupt_state_machine_matrix() {
    use crate::layout::{HIT_TOP_BACK, top_back_hit_rect};
    use mzd_protocol::{
        CapabilitySupport, EEM_VALID_REGEN_EQUIP, EnergyEconomyEvent, GuestStorageBacking,
        GuestStorageInfo, HalHello, IgnitionState, VehicleGear, VehicleRegion,
        VehicleSettingDescriptor,
    };

    // Fully-equipped deterministic baseline engine (CarPlay live, 2 paired phones, i-ELOOP,
    // all 31 Vehicle/System BCM settings, offline Maps pack + GPS, FM/USB tracks).
    let mut base = wake_engine();
    base.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
    base.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 0,
            gear: VehicleGear::Park,
            parking_brake: true,
        },
        1.0,
    );
    base.handle_input(KodoInput::CarPlayConnected(true), 1.0);
    base.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
    base.set_paired_devices(&[
        PairedDeviceUi::new("Alex's iPhone", true, false),
        PairedDeviceUi::new("Sarah's iPhone", false, false),
    ]);
    base.handle_input(
        KodoInput::EnergyEconomyUpdated(EnergyEconomyEvent {
            valid_mask: EEM_VALID_REGEN_EQUIP,
            regen_type: 2,
            ..EnergyEconomyEvent::default()
        }),
        1.0,
    );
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
    base.handle_input(KodoInput::VehicleCapabilitiesUpdated(veh_st), 1.0);
    base.handle_input(
        KodoInput::MapPackChanged {
            loaded: true,
            region: StackStr::from_str_trunc("Wisconsin"),
            center_lat: 43.0747,
            center_lon: -89.3842,
        },
        1.0,
    );
    base.handle_input(
        KodoInput::MapGpsFix {
            lat_deg: 43.0747,
            lon_deg: -89.3842,
            heading_deg: 90.0,
            speed_mps: 0.0,
        },
        1.0,
    );
    let t0 = step_frames(&mut base, 20, 1.0 / 60.0, 1.0);

    // Helper: engages Reverse (both hw=true and hw=false), verifies FMVSS 111 invariants while in
    // Reverse, exits Reverse, verifies exact route/NavStack restoration, and checks post-Reverse
    // HardKey::Back == top-left '<' touch tap equivalence on every screen with a back chevron!
    let run_matrix_case =
        |label: &str, setup: &dyn Fn(&mut KodoEngine, f64), expect_confirm_preserved: bool| {
            for hw_reverse in [true, false] {
                let mode_tag = if hw_reverse { "hw" } else { "sw" };
                let full_label = format!("{label}/{mode_tag}");
                let mut e = base.clone();
                setup(&mut e, t0);
                let t = step_frames(&mut e, 6, 1.0 / 60.0, t0 + 0.05);

                let expected_screen = e.frame().screen;
                let expected_stack = *e.nav_stack();
                let expected_route = e.nav_route();
                let expected_set_zone = e.frame().set_zone;
                let expected_set_cat = e.frame().set_cat_idx;
                let expected_set_row = e.frame().set_row_idx;
                let expected_veh_tab = e.frame().vehicle_tab;
                let expected_maint_edit = e.frame().vehicle_maint_editing;
                let expected_maint_adj = e.frame().vehicle_maint_adjusting;
                let expected_confirm = if expect_confirm_preserved {
                    e.frame().confirm_active
                } else {
                    None
                };

                // Engage Reverse
                if hw_reverse {
                    e.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
                } else {
                    e.handle_input(KodoInput::GoScreen(Screen::Reverse), t);
                }
                e.handle_input(
                    KodoInput::ReverseCameraSignal {
                        locked: true,
                        warming_up: false,
                    },
                    t + 0.02,
                );
                let t = step_frames(&mut e, 8, 1.0 / 60.0, t + 0.03);

                // FMVSS 111 Reverse priority invariants
                assert_eq!(
                    e.frame().screen,
                    Screen::Reverse,
                    "[{full_label}] must enter Reverse"
                );
                assert_eq!(
                    e.hw_reverse_engaged(),
                    hw_reverse,
                    "[{full_label}] hw flag mismatch"
                );
                assert_eq!(
                    e.frame().confirm_active,
                    None,
                    "[{full_label}] FMVSS 111 must hide Confirm during Reverse"
                );
                assert_eq!(
                    e.frame().expanded_phone_idx,
                    None,
                    "[{full_label}] FMVSS 111 must collapse expanded phone during Reverse"
                );
                assert_eq!(
                    e.frame().night_scrim_alpha,
                    0.0,
                    "[{full_label}] FMVSS 111 must zero night scrim during Reverse"
                );
                assert_eq!(
                    e.nav_stack(),
                    &expected_stack,
                    "[{full_label}] Reverse must never mutate underlying NavStack"
                );

                // While hw_reverse == true, Back / Home / Touch MUST NOT dismiss Reverse!
                if hw_reverse {
                    e.handle_input(KodoInput::KeyPress(HardKey::Back), t);
                    e.handle_input(KodoInput::KeyPress(HardKey::Home), t + 0.01);
                    assert_eq!(
                        e.frame().screen,
                        Screen::Reverse,
                        "[{full_label}] hw Reverse must ignore Back/Home"
                    );
                }

                // Exit Reverse
                if hw_reverse {
                    e.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.05);
                } else {
                    e.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.05);
                }
                let t = step_frames(&mut e, 24, 1.0 / 60.0, t + 0.06);

                // Verify exact route, stack & sub-state restoration!
                assert_eq!(
                    e.frame().screen,
                    expected_screen,
                    "[{full_label}] screen not restored after Reverse exit"
                );
                assert_eq!(
                    e.nav_stack(),
                    &expected_stack,
                    "[{full_label}] NavStack not restored after Reverse exit"
                );
                assert_eq!(
                    e.nav_route(),
                    expected_route,
                    "[{full_label}] NavRoute not restored after Reverse exit"
                );
                assert_eq!(
                    e.frame().confirm_active,
                    expected_confirm,
                    "[{full_label}] confirm restoration mismatch"
                );
                assert_eq!(
                    e.frame().expanded_phone_idx,
                    None,
                    "[{full_label}] expanded phone must stay cleanly collapsed after Reverse"
                );
                if expected_screen == Screen::Settings {
                    assert_eq!(
                        e.frame().set_zone,
                        expected_set_zone,
                        "[{full_label}] set_zone"
                    );
                    assert_eq!(
                        e.frame().set_cat_idx,
                        expected_set_cat,
                        "[{full_label}] set_cat"
                    );
                    assert_eq!(
                        e.frame().set_row_idx,
                        expected_set_row,
                        "[{full_label}] set_row"
                    );
                }
                if expected_screen == Screen::Vehicle {
                    assert_eq!(
                        e.frame().vehicle_tab,
                        expected_veh_tab,
                        "[{full_label}] veh_tab"
                    );
                    assert_eq!(
                        e.frame().vehicle_maint_editing,
                        expected_maint_edit,
                        "[{full_label}] maint_editing"
                    );
                    assert_eq!(
                        e.frame().vehicle_maint_adjusting,
                        expected_maint_adj,
                        "[{full_label}] maint_adjusting"
                    );
                }

                // Post-Reverse HardKey::Back == top-left '<' touch tap equivalence check!
                if let Some(back_rect) = top_back_hit_rect(e.frame().screen) {
                    let mut a = e.clone();
                    let mut b = e.clone();
                    let _ = a.drain_actions().count();
                    let _ = b.drain_actions().count();
                    let (bx, by) = back_rect.center();
                    a.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.1);
                    b.handle_input(
                        KodoInput::Touch {
                            kind: TouchEventKind::Down,
                            x: bx,
                            y: by,
                        },
                        t + 0.1,
                    );
                    b.handle_input(
                        KodoInput::Touch {
                            kind: TouchEventKind::Up,
                            x: bx,
                            y: by,
                        },
                        t + 0.12,
                    );
                    assert_eq!(
                        a.nav_stack(),
                        b.nav_stack(),
                        "[{full_label}] post-Reverse Back != '<' NavStack"
                    );
                    assert_eq!(
                        a.frame().screen,
                        b.frame().screen,
                        "[{full_label}] post-Reverse Back != '<' screen"
                    );
                    assert_eq!(
                        a.frame().set_zone,
                        b.frame().set_zone,
                        "[{full_label}] post-Reverse Back != '<' set_zone"
                    );
                    assert_eq!(
                        a.frame().set_row_idx,
                        b.frame().set_row_idx,
                        "[{full_label}] post-Reverse Back != '<' set_row_idx"
                    );
                    assert_eq!(
                        a.frame().confirm_active,
                        b.frame().confirm_active,
                        "[{full_label}] post-Reverse Back != '<' confirm_active"
                    );
                    let acts_a: Vec<_> = a.drain_actions().collect();
                    let acts_b: Vec<_> = b.drain_actions().collect();
                    assert_eq!(
                        acts_a, acts_b,
                        "[{full_label}] post-Reverse Back != '<' emitted actions"
                    );
                }
            }
        };

    // 1. Home (Stop 0 with auto-launch disarmed, Stop 2 Maps, Device Horizon open)
    run_matrix_case(
        "Home/Stop0",
        &|e, t| {
            e.disarm_boot_auto_launch();
            e.handle_input(KodoInput::GoScreen(Screen::Home), t);
        },
        false,
    );
    run_matrix_case(
        "Home/Stop2",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Home), t);
            e.handle_input(KodoInput::CommanderRotate(2), t);
        },
        false,
    );
    run_matrix_case(
        "Home/DeviceHorizon",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Home), t);
            e.handle_input(KodoInput::KeyPress(HardKey::Down), t);
            assert!(e.frame().device_horizon_open);
        },
        false,
    );

    // 2. CarPlay
    run_matrix_case(
        "CarPlay",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::CarPlay), t);
        },
        false,
    );

    // 3. FM (Presets, FineTune) & USB
    run_matrix_case(
        "Fm/Presets",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Fm), t);
        },
        false,
    );
    run_matrix_case(
        "Fm/FineTune",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Fm), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
        },
        false,
    );
    run_matrix_case(
        "Fm/Usb",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Fm), t);
            e.handle_input(KodoInput::SetAudioSource(AudioSource::Usb), t);
        },
        false,
    );

    // 4. Maps (centered & panned)
    run_matrix_case(
        "Maps/Centered",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Maps), t);
        },
        false,
    );
    run_matrix_case(
        "Maps/Panned",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Maps), t);
            e.handle_input(KodoInput::KeyPress(HardKey::Right), t);
        },
        false,
    );

    // 5. Vehicle (IEloop, Economy, Maintenance) & 6. VehicleMaintDetail (Browse & Slider Adjust)
    for (tab_idx, tab_name) in [(0i8, "IEloop"), (1, "Economy"), (2, "Maintenance")] {
        run_matrix_case(
            &format!("Vehicle/{tab_name}"),
            &move |e, t| {
                e.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
                if tab_idx > 0 {
                    e.handle_input(KodoInput::CommanderRotate(tab_idx), t);
                }
            },
            false,
        );
    }
    run_matrix_case(
        "VehicleMaintDetail/OilBrowse",
        &|e, t| {
            e.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
            e.vehicle_telemetry_mut().maint_schedules.oil.enabled = true;
            e.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
            e.handle_input(KodoInput::CommanderRotate(2), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
        },
        false,
    );
    run_matrix_case(
        "VehicleMaintDetail/OilSliderAdjust",
        &|e, t| {
            e.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
            e.vehicle_telemetry_mut().maint_schedules.oil.enabled = true;
            e.handle_input(KodoInput::GoScreen(Screen::Vehicle), t);
            e.handle_input(KodoInput::CommanderRotate(2), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            e.handle_input(KodoInput::CommanderRotate(2), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            assert!(e.frame().vehicle_maint_adjusting);
        },
        false,
    );

    // 7. Settings (Audio, Vehicle, Display, CarPlay + inline expanded phone, System)
    for cat_id in [
        SettingCategoryId::Audio,
        SettingCategoryId::Vehicle,
        SettingCategoryId::Display,
        SettingCategoryId::CarPlay,
        SettingCategoryId::System,
    ] {
        run_matrix_case(
            &format!("Settings/{cat_id:?}"),
            &move |e, t| {
                e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
                e.handle_input(KodoInput::FocusSettingsCategory(cat_id), t);
                e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            },
            false,
        );
    }
    run_matrix_case(
        "Settings/PhonesExpandedCollapse",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
            e.handle_input(
                KodoInput::FocusSettingsCategory(SettingCategoryId::CarPlay),
                t,
            );
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            e.handle_input(KodoInput::CommanderRotate(1), t);
            e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
            assert_eq!(e.frame().expanded_phone_idx, Some(0));
        },
        false,
    );

    // 8. ALL 5 SettingsGroup(0..=4) in BOTH Pane AND mid-Adjust!
    for group in VehicleSettingsGroup::ALL {
        run_matrix_case(
            &format!("SettingsGroup/{group:?}/Pane"),
            &move |e, t| {
                e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
                e.open_vehicle_settings_group(group);
            },
            false,
        );
        run_matrix_case(
            &format!("SettingsGroup/{group:?}/Adjust"),
            &move |e, t| {
                e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
                e.open_vehicle_settings_group(group);
                let adj_row = e
                    .active_settings_rows()
                    .iter()
                    .position(|r| {
                        matches!(
                            r.kind,
                            SettingKind::Slider { .. } | SettingKind::Cycle { .. }
                        )
                    })
                    .unwrap();
                if adj_row > 0 {
                    e.handle_input(KodoInput::CommanderRotate(adj_row as i8), t);
                }
                e.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), t);
                assert_eq!(e.frame().set_zone, SettingsZone::Adjust);
            },
            false,
        );
    }

    // 9. CarPlayStandby (Pairing from Home & Settings, Fault, DeviceList)
    run_matrix_case(
        "CarPlayStandby/PairingFromHome",
        &|e, t| {
            e.carplay_live = false;
            e.standby_mode = StandbyMode::Pairing;
            e.pairing_active = true;
            e.pairing_origin_screen = Screen::Home;
            e.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        },
        false,
    );
    run_matrix_case(
        "CarPlayStandby/PairingFromSettings",
        &|e, t| {
            e.carplay_live = false;
            e.standby_mode = StandbyMode::Pairing;
            e.pairing_active = true;
            e.pairing_origin_screen = Screen::Settings;
            e.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        },
        false,
    );
    run_matrix_case(
        "CarPlayStandby/Fault",
        &|e, t| {
            e.carplay_live = false;
            e.standby_mode = StandbyMode::Fault;
            e.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        },
        false,
    );
    run_matrix_case(
        "CarPlayStandby/DeviceList",
        &|e, t| {
            e.carplay_live = false;
            e.standby_mode = StandbyMode::DeviceList;
            e.handle_input(KodoInput::GoScreen(Screen::CarPlayStandby), t);
        },
        false,
    );

    // 10. Active Confirm modals (non-SSP cleared at 0 ms; SSP hidden during Reverse & restored on exit)
    run_matrix_case(
        "Overlay/ConfirmClearPairings",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
            e.open_confirm(ConfirmKind::ClearPairings);
            assert!(e.frame().confirm_active.is_some());
        },
        false,
    );
    run_matrix_case(
        "Overlay/ConfirmSspPasskey",
        &|e, t| {
            e.handle_input(KodoInput::GoScreen(Screen::Settings), t);
            e.handle_input(
                KodoInput::SspConfirmRequest {
                    device_name: StackStr::from_str_trunc("Alex's iPhone"),
                    passkey: 482_910,
                },
                t,
            );
            assert!(matches!(
                e.frame().confirm_active,
                Some(ConfirmKind::SspPasskey { .. })
            ));
        },
        true,
    );

    // 11. Active VolumeHud (Music & Nav latched): safe over Reverse, cleanly dismisses after timeout
    //     without corrupting the underlying SettingsGroup route or Back == '<' equivalence!
    for (stream, tag) in [(AudioStream::Music, "Music"), (AudioStream::Nav, "Nav")] {
        for hw_reverse in [true, false] {
            let mut e = base.clone();
            e.handle_input(KodoInput::GoScreen(Screen::Settings), t0);
            e.open_vehicle_settings_group(VehicleSettingsGroup::Lighting);
            e.handle_input(
                KodoInput::VolumeUiSync {
                    display_stream: stream,
                    latched_stream: stream,
                    level: 22,
                    music_muted: false,
                    show_overlay: true,
                    is_user_mute: false,
                },
                t0 + 0.02,
            );
            let t = step_frames(&mut e, 20, 1.0 / 60.0, t0 + 0.04);
            assert_eq!(
                e.frame().vol_phase,
                VolHudPhase::Shown,
                "VolumeHud/{tag} should be shown before Reverse"
            );

            if hw_reverse {
                e.handle_input(KodoInput::ReverseChanged { engaged: true }, t);
            } else {
                e.handle_input(KodoInput::GoScreen(Screen::Reverse), t);
            }
            e.handle_input(
                KodoInput::ReverseCameraSignal {
                    locked: true,
                    warming_up: false,
                },
                t + 0.02,
            );
            let t = step_frames(&mut e, 10, 1.0 / 60.0, t + 0.03);
            assert_eq!(e.frame().screen, Screen::Reverse);

            if hw_reverse {
                e.handle_input(KodoInput::ReverseChanged { engaged: false }, t + 0.02);
            } else {
                e.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.02);
            }
            // Step past Volume HUD hold + 320 ms retract (~2.5 s) -> cleanly dismisses to Hidden!
            let t = step_frames(&mut e, 160, 1.0 / 60.0, t + 0.04);
            assert_eq!(
                e.frame().vol_phase,
                VolHudPhase::Hidden,
                "VolumeHud/{tag} must cleanly dismiss to Hidden"
            );
            assert_eq!(e.frame().screen, Screen::Settings);
            assert_eq!(
                e.nav_route(),
                NavRoute::SettingsGroup(VehicleSettingsGroup::Lighting.as_u8())
            );

            // Post-Reverse Back == '<' equivalence still holds!
            let mut a = e.clone();
            let mut b = e.clone();
            let (bx, by) = HIT_TOP_BACK.center();
            a.handle_input(KodoInput::KeyPress(HardKey::Back), t + 0.1);
            b.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Down,
                    x: bx,
                    y: by,
                },
                t + 0.1,
            );
            b.handle_input(
                KodoInput::Touch {
                    kind: TouchEventKind::Up,
                    x: bx,
                    y: by,
                },
                t + 0.12,
            );
            assert_eq!(a.nav_stack(), b.nav_stack());
            assert_eq!(
                a.nav_route(),
                NavRoute::Settings(SettingCategoryId::Vehicle)
            );
        }
    }
}

#[test]
fn carplay_post_idr_gate_holds_native_screen_across_commander_touch_back_and_nav() {
    use crate::layout::{HIT_HOME_CARPLAY_STATUS, HIT_SUB_CARPLAY_STATUS};

    let mut eng = KodoEngine::new_live();
    eng.handle_input(KodoInput::CarPlayConnected(true), 0.1);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.15);
    eng.handle_input(KodoInput::GoScreen(Screen::Home), 0.2);
    eng.handle_input(KodoInput::SetCarPlayPostIdrGate(true), 0.25);
    assert!(eng.carplay_post_idr_gate());
    let _ = eng.drain_actions().count();

    // 1. CommanderPush on Home Stop 0 holds Home crisp & emits FocusCarPlay { deep_link_maps: false }.
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 0.3);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.is_pending_carplay_foreground());
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: false
        }));

    // 2. Back from Home holds Home crisp & emits FocusCarPlay.
    eng.clear_pending_carplay_foreground();
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 0.4);
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.is_pending_carplay_foreground());
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: false
        }));

    // 3. Touch tap on Home top-left CarPlay pill holds Home crisp & emits FocusCarPlay.
    eng.clear_pending_carplay_foreground();
    let (hx, hy) = HIT_HOME_CARPLAY_STATUS.center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: hx,
            y: hy,
        },
        0.5,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: hx,
            y: hy,
        },
        0.52,
    );
    assert_eq!(eng.frame().screen, Screen::Home);
    assert!(eng.is_pending_carplay_foreground());
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: false
        }));

    // 4. Touch tap on Settings & FM top-right CarPlay pill holds native screen crisp & emits FocusCarPlay.
    let (sx, sy) = HIT_SUB_CARPLAY_STATUS.center();
    for scr in [Screen::Settings, Screen::Fm] {
        eng.handle_input(KodoInput::GoScreen(scr), 0.6);
        let _ = eng.drain_actions().count();
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: sx,
                y: sy,
            },
            0.7,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: sx,
                y: sy,
            },
            0.72,
        );
        assert_eq!(eng.frame().screen, scr);
        assert!(eng.is_pending_carplay_foreground());
        assert!(eng.drain_actions().any(|a| a
            == KodoAction::FocusCarPlay {
                deep_link_maps: false
            }));
    }

    // 5. HardKey::Nav holds FM crisp & emits FocusCarPlay { deep_link_maps: true }.
    eng.clear_pending_carplay_foreground();
    eng.handle_input(KodoInput::KeyPress(HardKey::Nav), 0.8);
    assert_eq!(eng.frame().screen, Screen::Fm);
    assert!(eng.is_pending_carplay_foreground());
    assert!(eng.drain_actions().any(|a| a
        == KodoAction::FocusCarPlay {
            deep_link_maps: true
        }));

    // 6. Programmatic GoScreen(Screen::CarPlay) (fresh IDR reveal) STILL transitions immediately!
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 0.9);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(!eng.is_pending_carplay_foreground());
}

#[test]
fn touch_down_on_carplay_return_pills_preserves_pending_carplay_foreground_while_other_touches_cancel()
 {
    use crate::layout::{
        HIT_HOME_CARPLAY_STATUS, HIT_MAPS_CARPLAY_STATUS, HIT_MID_CALL_TIMER,
        HIT_SUB_CARPLAY_STATUS,
    };

    let mut eng = KodoEngine::new_live();
    eng.handle_input(KodoInput::CarPlayConnected(true), 0.1);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), 0.15);
    eng.handle_input(KodoInput::CallTimerSync(Some(42)), 0.18);
    eng.handle_input(KodoInput::SetCarPlayPostIdrGate(true), 0.2);

    let cases = [
        (
            Screen::Settings,
            HIT_SUB_CARPLAY_STATUS.center(),
            (400.0, 240.0),
        ),
        (
            Screen::Settings,
            HIT_MID_CALL_TIMER.center(),
            (400.0, 240.0),
        ),
        (Screen::Fm, HIT_SUB_CARPLAY_STATUS.center(), (400.0, 240.0)),
        (Screen::Fm, HIT_MID_CALL_TIMER.center(), (400.0, 240.0)),
        (
            Screen::Maps,
            HIT_MAPS_CARPLAY_STATUS.center(),
            (400.0, 240.0),
        ),
        (Screen::Maps, HIT_MID_CALL_TIMER.center(), (400.0, 240.0)),
        (
            Screen::Vehicle,
            HIT_SUB_CARPLAY_STATUS.center(),
            (400.0, 240.0),
        ),
    ];

    for (idx, &(scr, pill_pt, other_pt)) in cases.iter().enumerate() {
        let t = 1.0 + (idx as f64) * 0.5;
        eng.handle_input(KodoInput::GoScreen(scr), t);
        eng.arm_pending_carplay_foreground();
        assert!(eng.is_pending_carplay_foreground());

        // Touch::Down directly on CarPlay return / mid-call pill MUST preserve pending foreground.
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: pill_pt.0,
                y: pill_pt.1,
            },
            t + 0.05,
        );
        assert!(
            eng.is_pending_carplay_foreground(),
            "Touch::Down on CarPlay return pill on {scr:?} must preserve pending_carplay_foreground"
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Cancel,
                x: pill_pt.0,
                y: pill_pt.1,
            },
            t + 0.08,
        );

        // Touch::Down elsewhere on the same screen MUST still cancel pending foreground immediately.
        eng.arm_pending_carplay_foreground();
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: other_pt.0,
                y: other_pt.1,
            },
            t + 0.12,
        );
        assert!(
            !eng.is_pending_carplay_foreground(),
            "Touch::Down outside CarPlay pill on {scr:?} must cancel pending_carplay_foreground"
        );
    }

    // Home stops 1..3: Touch::Down on top-left CarPlay pill preserves pending foreground,
    // while Touch::Down elsewhere on Home stop 2 cancels immediately.
    eng.handle_input(KodoInput::GoScreen(Screen::Home), 10.0);
    eng.handle_input(KodoInput::CommanderRotate(-4), 10.02);
    eng.handle_input(KodoInput::CommanderRotate(2), 10.05);
    assert_eq!(eng.frame().home_idx, 2);
    eng.arm_pending_carplay_foreground();
    let (hx, hy) = HIT_HOME_CARPLAY_STATUS.center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: hx,
            y: hy,
        },
        10.1,
    );
    assert!(eng.is_pending_carplay_foreground());
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Cancel,
            x: hx,
            y: hy,
        },
        10.12,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 240.0,
        },
        10.15,
    );
    assert!(!eng.is_pending_carplay_foreground());
}

#[test]
fn warnings_catalog_covers_all_29_0x0022_7_adas_3_body_valid_mask_sna_and_sorting() {
    use mzd_protocol::{
        ADAS_FAULT_ACC_FAIL, ADAS_FAULT_CAM_OVERTEMP, ADAS_FAULT_DRSS_FAIL, ADAS_FAULT_PCS_FAIL,
        ADAS_FAULT_RADAR_BLOCKED, ADAS_FAULT_SCBS_BLOCKED, ADAS_FAULT_SCBS_UNAVAIL,
        BODY_VALID_FBCM, BODY_VALID_LIGHTS_WIPERS, BodyLightingWipersEvent,
        EXT_LAMP_HEADLIGHT_FAULT, SAFETY_VALID_CCM, SAFETY_VALID_SCBS, SAFETY_VALID_SMARTBRAKE,
        SafetyAdasEvent, VehicleWarningsEvent, WARN_ACTIVE_BONNET, WARN_AFTER_RUN_COOL,
        WARN_AWD_4X4, WARN_BATTERY_CHARGING, WARN_BMS, WARN_BRAKE_SW_FAIL, WARN_COOLANT_TEMP_HIGH,
        WARN_DPF, WARN_EPB_MALFUNCTION, WARN_EPB_RED, WARN_ETC, WARN_EVP_MALFUNCTION,
        WARN_FREEZE_ICE, WARN_FUEL_CAP_OFF, WARN_FUEL_FILTER, WARN_GLOBAL_CONFIG, WARN_GLOWPLUG,
        WARN_LOW_FUEL, WARN_MIL, WARN_OIL_DETERIORATE, WARN_OIL_LEVEL, WARN_OIL_LEVEL_PT,
        WARN_OIL_PRESSURE, WARN_OIL_PSOL, WARN_OVER_REV, WARN_REGEN_BRK_FAIL, WARN_RUNFLAT,
        WARN_SEDIMENT, WARN_SRC_0102, WARN_SRC_0106, WARN_SRC_0143, WARN_SRC_0157, WARN_SRC_0158,
        WARN_TPMS,
    };

    // 1. Catalog structural invariants: 40 entries, index == discriminant, monotonic severity order,
    //    non-empty original clean-room strings, 100% embedded MSDF glyph coverage (zero tofu boxes!),
    //    and zero truncation/overflow against the live 800×480 List & Detail pixel budgets.
    let atlas = crate::msdf::MsdfAtlas::builtin();
    let text_meas = crate::msdf::TextBatcher::new(atlas, 0);
    assert_eq!(WARNING_CATALOG.len(), WARNING_CATALOG_LEN);
    assert_eq!(WARNING_CATALOG_LEN, 40);
    const {
        assert!(MAX_ACTIVE_WARNINGS >= WARNING_CATALOG_LEN);
    }
    let mut prev_sev = WarningSeverity::Critical;
    let wrapped_line_count =
        |text: &str, max_w: f32, weight: crate::msdf::FontWeight, size_px: f32| -> usize {
            let space_w = text_meas.measure_width(" ", weight, size_px);
            let mut lines = 0usize;
            let mut line_w = 0.0f32;
            for word in text.split_whitespace() {
                let ww = text_meas.measure_width(word, weight, size_px);
                assert!(
                    ww <= max_w,
                    "single word '{word}' ({ww:.1} px) exceeds wrap width {max_w:.1} px"
                );
                if lines == 0 {
                    lines = 1;
                    line_w = ww;
                } else if line_w + space_w + ww <= max_w {
                    line_w += space_w + ww;
                } else {
                    lines += 1;
                    line_w = ww;
                }
            }
            lines
        };
    for (idx, spec) in WARNING_CATALOG.iter().enumerate() {
        assert_eq!(spec.id.index(), idx, "catalog index mismatch at {idx}");
        assert!(
            spec.severity >= prev_sev,
            "catalog must be sorted Critical < Caution < Info at {idx}"
        );
        prev_sev = spec.severity;
        for (field, text) in [
            ("title", spec.title),
            ("action", spec.action),
            ("guidance", spec.guidance),
            ("subsystem", spec.subsystem),
            ("eyebrow", spec.eyebrow),
        ] {
            assert!(!text.is_empty(), "empty {field} at {idx}");
            for ch in text.chars() {
                if ch == ' ' {
                    continue;
                }
                assert!(
                    atlas
                        .lookup_exact(crate::msdf::FontWeight::Regular, ch)
                        .is_some()
                        && atlas
                            .lookup_exact(crate::msdf::FontWeight::Semibold, ch)
                            .is_some(),
                    "warning {idx} ({}) field {field} contains missing MSDF glyph '{ch}' (U+{:04X})",
                    spec.title,
                    ch as u32
                );
            }
        }
        let list_title_w =
            text_meas.measure_width(spec.title, crate::msdf::FontWeight::Semibold, 25.0);
        assert!(
            list_title_w <= 504.0,
            "warning {idx} ({}) list title width {list_title_w:.1} > 504.0 px",
            spec.title
        );
        let list_action_w =
            text_meas.measure_width(spec.action, crate::msdf::FontWeight::Regular, 19.5);
        assert!(
            list_action_w <= 512.0,
            "warning {idx} ({}) list action width {list_action_w:.1} > 512.0 px",
            spec.title
        );
        let detail_title_w =
            text_meas.measure_width(spec.title, crate::msdf::FontWeight::Semibold, 28.0);
        assert!(
            detail_title_w <= 620.0,
            "warning {idx} ({}) detail title width {detail_title_w:.1} > 620.0 px",
            spec.title
        );
        let detail_action_w =
            text_meas.measure_width(spec.action, crate::msdf::FontWeight::Semibold, 24.0);
        assert!(
            detail_action_w <= 672.0,
            "warning {idx} ({}) detail action width {detail_action_w:.1} > 672.0 px",
            spec.title
        );
        let detail_sub_w =
            text_meas.measure_width(spec.subsystem, crate::msdf::FontWeight::Regular, 18.0);
        assert!(
            detail_sub_w <= 440.0,
            "warning {idx} ({}) detail subsystem width {detail_sub_w:.1} > 440.0 px",
            spec.title
        );
        let guidance_lines =
            wrapped_line_count(spec.guidance, 668.0, crate::msdf::FontWeight::Regular, 22.0);
        assert!(
            guidance_lines <= 4,
            "warning {idx} ({}) guidance wraps to {guidance_lines} lines (> 4)",
            spec.title
        );
    }
    for ch in "Saved in Maintenance › Warnings"
        .chars()
        .filter(|&c| c != ' ')
    {
        assert!(
            atlas
                .lookup_exact(crate::msdf::FontWeight::Regular, ch)
                .is_some(),
            "modal footer contains missing MSDF glyph '{ch}' (U+{:04X})",
            ch as u32
        );
    }

    // 2. All 29 `0x0022` WARN_* bits strictly gated by their owning WARN_SRC_* frame bit.
    let warn_0x0022_cases: &[(u32, u64, WarningId)] = &[
        (WARN_SRC_0157, WARN_OIL_PRESSURE, WarningId::OilPressure),
        (
            WARN_SRC_0157,
            WARN_BATTERY_CHARGING,
            WarningId::BatteryCharging,
        ),
        (WARN_SRC_0157, WARN_MIL, WarningId::CheckEngine),
        (WARN_SRC_0157, WARN_ETC, WarningId::ElectronicThrottle),
        (WARN_SRC_0157, WARN_OIL_LEVEL, WarningId::OilLevel),
        (
            WARN_SRC_0157,
            WARN_OIL_DETERIORATE,
            WarningId::OilDeteriorate,
        ),
        (WARN_SRC_0157, WARN_DPF, WarningId::ParticulateFilter),
        (WARN_SRC_0157, WARN_FUEL_FILTER, WarningId::FuelFilter),
        (WARN_SRC_0157, WARN_SEDIMENT, WarningId::FuelSediment),
        (WARN_SRC_0157, WARN_FUEL_CAP_OFF, WarningId::FuelCapOff),
        (WARN_SRC_0157, WARN_GLOWPLUG, WarningId::GlowPlug),
        (
            WARN_SRC_0157,
            WARN_AFTER_RUN_COOL,
            WarningId::AfterRunCooling,
        ),
        (WARN_SRC_0106, WARN_GLOBAL_CONFIG, WarningId::GlobalConfig),
        (WARN_SRC_0106, WARN_OIL_PSOL, WarningId::OilPressureSolenoid),
        (
            WARN_SRC_0106,
            WARN_BRAKE_SW_FAIL,
            WarningId::BrakeSwitchFail,
        ),
        (WARN_SRC_0106, WARN_BMS, WarningId::BatteryManagement),
        (
            WARN_SRC_0106,
            WARN_REGEN_BRK_FAIL,
            WarningId::RegenBrakeFail,
        ),
        (
            WARN_SRC_0143,
            WARN_COOLANT_TEMP_HIGH,
            WarningId::CoolantTempHigh,
        ),
        (WARN_SRC_0143, WARN_FREEZE_ICE, WarningId::FreezeIce),
        (WARN_SRC_0143, WARN_LOW_FUEL, WarningId::LowFuel),
        (WARN_SRC_0143, WARN_TPMS, WarningId::Tpms),
        (WARN_SRC_0143, WARN_AWD_4X4, WarningId::AwdSystem),
        (WARN_SRC_0102, WARN_EPB_RED, WarningId::EpbRed),
        (
            WARN_SRC_0102,
            WARN_EPB_MALFUNCTION,
            WarningId::EpbMalfunction,
        ),
        (WARN_SRC_0102, WARN_ACTIVE_BONNET, WarningId::ActiveBonnet),
        (
            WARN_SRC_0102,
            WARN_EVP_MALFUNCTION,
            WarningId::BrakeBoosterVacuum,
        ),
        (WARN_SRC_0102, WARN_RUNFLAT, WarningId::RunFlatTire),
        (
            WARN_SRC_0158,
            WARN_OIL_LEVEL_PT,
            WarningId::OilLevelPowertrain,
        ),
        (WARN_SRC_0158, WARN_OVER_REV, WarningId::EngineOverRev),
    ];
    assert_eq!(warn_0x0022_cases.len(), 29);

    let all_src = WARN_SRC_0157 | WARN_SRC_0106 | WARN_SRC_0143 | WARN_SRC_0102 | WARN_SRC_0158;
    for &(src, bit, expected_id) in warn_0x0022_cases {
        // Without owning source valid bit -> MUST stay 0!
        let wrong_src = VehicleWarningsEvent {
            valid_mask: all_src & !src,
            warning_bits_lo: bit,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(
                &wrong_src,
                &SafetyAdasEvent::default(),
                &BodyLightingWipersEvent::default(),
            ),
            0,
            "{expected_id:?} must stay masked when its WARN_SRC bit is clear"
        );
        // With owning source valid bit -> exact single WarningId bit!
        let valid_ev = VehicleWarningsEvent {
            valid_mask: src,
            warning_bits_lo: bit,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(
                &valid_ev,
                &SafetyAdasEvent::default(),
                &BodyLightingWipersEvent::default(),
            ),
            expected_id.bit(),
            "{expected_id:?} must map cleanly when its WARN_SRC bit is set"
        );
    }

    // 3. All 7 `0x001B` ADAS_FAULT_* bits strictly gated per owning group valid bit.
    let adas_cases: &[(u32, u8, WarningId)] = &[
        (
            SAFETY_VALID_SCBS,
            ADAS_FAULT_SCBS_UNAVAIL,
            WarningId::AdasScbsUnavailable,
        ),
        (
            SAFETY_VALID_SCBS,
            ADAS_FAULT_SCBS_BLOCKED,
            WarningId::AdasScbsBlocked,
        ),
        (
            SAFETY_VALID_SCBS,
            ADAS_FAULT_CAM_OVERTEMP,
            WarningId::AdasCameraOvertemp,
        ),
        (
            SAFETY_VALID_SMARTBRAKE,
            ADAS_FAULT_PCS_FAIL,
            WarningId::AdasPreCollisionFault,
        ),
        (
            SAFETY_VALID_SMARTBRAKE,
            ADAS_FAULT_ACC_FAIL,
            WarningId::AdasCruiseFault,
        ),
        (
            SAFETY_VALID_CCM,
            ADAS_FAULT_RADAR_BLOCKED,
            WarningId::AdasRadarBlocked,
        ),
        (
            SAFETY_VALID_CCM,
            ADAS_FAULT_DRSS_FAIL,
            WarningId::AdasDistanceFault,
        ),
    ];
    assert_eq!(adas_cases.len(), 7);
    let all_adas_valid = SAFETY_VALID_SCBS | SAFETY_VALID_SMARTBRAKE | SAFETY_VALID_CCM;
    for &(grp, fault_bit, expected_id) in adas_cases {
        let wrong_grp = SafetyAdasEvent {
            valid_mask: all_adas_valid & !grp,
            adas_fault_flags: fault_bit,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(
                &VehicleWarningsEvent::default(),
                &wrong_grp,
                &BodyLightingWipersEvent::default(),
            ),
            0,
            "{expected_id:?} must stay masked when its SAFETY_VALID group is clear"
        );
        let right_grp = SafetyAdasEvent {
            valid_mask: grp,
            adas_fault_flags: fault_bit,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(
                &VehicleWarningsEvent::default(),
                &right_grp,
                &BodyLightingWipersEvent::default(),
            ),
            expected_id.bit(),
            "{expected_id:?} must activate when its SAFETY_VALID group is set"
        );
    }

    // 4. All 3 non-overlapping `0x001A` body/fluid faults + strict fail-closed on `0` (normal),
    //    `2` (unused/unequipped), and `3+` (SNA) + zero double-counting of `0x001A` `oil_pressure_warn`.
    for raw_fail_closed in [0u8, 2u8, 3u8, 4u8] {
        let ev = BodyLightingWipersEvent {
            valid_mask: BODY_VALID_LIGHTS_WIPERS | BODY_VALID_FBCM,
            brake_fluid_level: raw_fail_closed,
            washer_fluid_level: raw_fail_closed,
            oil_pressure_warn: 1, // MUST NOT double-count 0x0022 WARN_OIL_PRESSURE!
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(
                &VehicleWarningsEvent::default(),
                &SafetyAdasEvent::default(),
                &ev,
            ),
            0,
            "brake/washer fluid raw={raw_fail_closed} & 0x001A oil_pressure_warn must remain inactive"
        );
    }
    let active_body = BodyLightingWipersEvent {
        valid_mask: BODY_VALID_LIGHTS_WIPERS | BODY_VALID_FBCM,
        brake_fluid_level: 1,
        washer_fluid_level: 1,
        exterior_lamp_mask: EXT_LAMP_HEADLIGHT_FAULT,
        ..Default::default()
    };
    assert_eq!(
        compute_active_warning_mask(
            &VehicleWarningsEvent::default(),
            &SafetyAdasEvent::default(),
            &active_body,
        ),
        WarningId::BrakeFluidLow.bit()
            | WarningId::HeadlightFault.bit()
            | WarningId::WasherFluidLow.bit()
    );
    // Without owning valid_mask bits, 0x001A stays 0.
    let unvalid_body = BodyLightingWipersEvent {
        valid_mask: 0,
        brake_fluid_level: 1,
        washer_fluid_level: 1,
        exterior_lamp_mask: EXT_LAMP_HEADLIGHT_FAULT,
        ..Default::default()
    };
    assert_eq!(
        compute_active_warning_mask(
            &VehicleWarningsEvent::default(),
            &SafetyAdasEvent::default(),
            &unvalid_body,
        ),
        0
    );

    // 5. Priority sorting check: Info + Caution + Critical -> Critical first, Caution second, Info last.
    let snap = build_active_warnings_snapshot(
        WarningId::WasherFluidLow.bit() | WarningId::Tpms.bit() | WarningId::OilPressure.bit(),
        0,
        0,
        None,
    );
    assert_eq!(
        snap.as_slice(),
        &[
            WarningId::OilPressure,
            WarningId::Tpms,
            WarningId::WasherFluidLow,
        ]
    );
    assert_eq!(snap.highest_severity, Some(WarningSeverity::Critical));
}

#[test]
fn warnings_tpms_0120_non_hev_and_0143_hev_distinction_sna_and_no_critical_modal() {
    use mzd_protocol::{
        ADAS_FAULT_SCBS_UNAVAIL, BodyLightingWipersEvent, SAFETY_VALID_CCM, SAFETY_VALID_SCBS,
        SAFETY_VALID_SMARTBRAKE, SAFETY_VALID_TPMS, SafetyAdasEvent, VehicleWarningsEvent,
        WARN_SRC_0143, WARN_SRC_0157, WARN_TPMS,
    };

    let empty_veh = VehicleWarningsEvent::default();
    let empty_body = BodyLightingWipersEvent::default();
    let empty_safety = SafetyAdasEvent::default();

    // 1. Non-HEV 0x0120 (`EvtSafetyAndAdas` + `SAFETY_VALID_TPMS`):
    //    (a) `!SAFETY_VALID_TPMS` MUST ignore all TPMS fields even when other safety groups are valid.
    let unvalid_tpms = SafetyAdasEvent {
        valid_mask: SAFETY_VALID_SCBS | SAFETY_VALID_SMARTBRAKE | SAFETY_VALID_CCM,
        tpms_display: 1,
        tpms_lamp: 2,
        tpms_buzzer: 1,
        ..Default::default()
    };
    assert_eq!(
        compute_active_warning_mask(&empty_veh, &unvalid_tpms, &empty_body),
        0
    );

    //    (b) `tpms_display == 1` -> `Tpms` (authoritative even with other lamp/buzzer values).
    for (lamp, buzzer) in [(0, 0), (1, 0), (2, 1), (3, 1)] {
        let ev = SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 1,
            tpms_lamp: lamp,
            tpms_buzzer: buzzer,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&empty_veh, &ev, &empty_body),
            WarningId::Tpms.bit(),
            "tpms_display=1 (lamp={lamp}, buzzer={buzzer}) must map to Tpms"
        );
    }

    //    (c) `tpms_display == 2` -> `TpmsMalfunction` (authoritative even with lamp=1/buzzer=1).
    for (lamp, buzzer) in [(0, 0), (1, 1), (2, 0), (2, 1)] {
        let ev = SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 2,
            tpms_lamp: lamp,
            tpms_buzzer: buzzer,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&empty_veh, &ev, &empty_body),
            WarningId::TpmsMalfunction.bit(),
            "tpms_display=2 (lamp={lamp}, buzzer={buzzer}) must map to TpmsMalfunction"
        );
    }

    //    (d) `tpms_display == 0` fallback:
    //        - `tpms_lamp == 2` (blinking) -> `TpmsMalfunction` (with or without buzzer)
    //        - `tpms_lamp == 1` (solid) -> `Tpms`
    //        - `tpms_lamp == 0 && tpms_buzzer == 1` -> `Tpms`
    for buzzer in [0u8, 1u8] {
        let ev_blink = SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 0,
            tpms_lamp: 2,
            tpms_buzzer: buzzer,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&empty_veh, &ev_blink, &empty_body),
            WarningId::TpmsMalfunction.bit()
        );
        let ev_solid = SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 0,
            tpms_lamp: 1,
            tpms_buzzer: buzzer,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&empty_veh, &ev_solid, &empty_body),
            WarningId::Tpms.bit()
        );
    }
    let ev_buzzer_only = SafetyAdasEvent {
        valid_mask: SAFETY_VALID_TPMS,
        tpms_display: 0,
        tpms_lamp: 0,
        tpms_buzzer: 1,
        ..Default::default()
    };
    assert_eq!(
        compute_active_warning_mask(&empty_veh, &ev_buzzer_only, &empty_body),
        WarningId::Tpms.bit()
    );

    //    (e) Fail-closed on `0` (calm) and `3+` SNA across display/lamp/buzzer (and unused buzzer=2).
    for (disp, lamp, buzzer) in [
        (0, 0, 0),
        (0, 3, 0),
        (0, 4, 1),
        (0, 0xFF, 0),
        (0, 0, 2),
        (0, 0, 3),
        (0, 0, 0xFF),
        (3, 0, 0),
        (3, 1, 1),
        (0xFF, 2, 1),
    ] {
        let ev = SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: disp,
            tpms_lamp: lamp,
            tpms_buzzer: buzzer,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&empty_veh, &ev, &empty_body),
            0,
            "calm/SNA (disp={disp}, lamp={lamp}, buzzer={buzzer}) must fail closed"
        );
    }

    // 2. HEV `0x0143` (`EvtVehicleWarnings` + `WARN_SRC_0143` + `WARN_TPMS` + `tpms_state_raw`):
    //    - `0 | 1` -> `Tpms`
    //    - `2..=5` -> `TpmsMalfunction`
    //    - Clear `WARN_TPMS` or clear `WARN_SRC_0143` -> `0` regardless of `tpms_state_raw`.
    for raw in [0u8, 1u8] {
        let ev = VehicleWarningsEvent {
            valid_mask: WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS,
            tpms_state_raw: raw,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&ev, &empty_safety, &empty_body),
            WarningId::Tpms.bit(),
            "HEV WARN_TPMS with tpms_state_raw={raw} must map to Tpms"
        );
    }
    for raw in 2u8..=5u8 {
        let ev = VehicleWarningsEvent {
            valid_mask: WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS,
            tpms_state_raw: raw,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&ev, &empty_safety, &empty_body),
            WarningId::TpmsMalfunction.bit(),
            "HEV WARN_TPMS with tpms_state_raw={raw} must map to TpmsMalfunction"
        );
        // Without WARN_TPMS bit asserted -> must stay 0!
        let ev_bit_clear = VehicleWarningsEvent {
            valid_mask: WARN_SRC_0143,
            warning_bits_lo: 0,
            tpms_state_raw: raw,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&ev_bit_clear, &empty_safety, &empty_body),
            0
        );
        // Without WARN_SRC_0143 -> must stay 0!
        let ev_src_clear = VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157,
            warning_bits_lo: WARN_TPMS,
            tpms_state_raw: raw,
            ..Default::default()
        };
        assert_eq!(
            compute_active_warning_mask(&ev_src_clear, &empty_safety, &empty_body),
            0
        );
    }

    // 3. End-to-end KodoEngine: neither `Tpms` nor `TpmsMalfunction` ever pops a Critical modal
    //    over live CarPlay; `0x001B` TPMS merges cleanly with ADAS faults and clears on reset.
    assert!(!WarningId::Tpms.is_critical());
    assert!(!WarningId::TpmsMalfunction.is_critical());
    assert_eq!(
        WarningId::TpmsMalfunction.severity(),
        WarningSeverity::Caution
    );
    assert_eq!(
        WarningId::TpmsMalfunction.spec().icon,
        WarningIconKind::Tpms
    );

    let mut eng = wake_engine();
    eng.handle_input(KodoInput::CarPlayConnected(true), 1.0);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // Non-HEV 0x0120 Low Tire Pressure -> Caution badge only, zero modal.
    eng.handle_input(
        KodoInput::SafetyAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 1,
            tpms_lamp: 1,
            ..Default::default()
        }),
        1.1,
    );
    assert_eq!(eng.frame().confirm_active, None);
    assert_eq!(eng.frame().warnings.as_slice(), &[WarningId::Tpms]);
    assert_eq!(
        eng.frame().warnings.highest_severity,
        Some(WarningSeverity::Caution)
    );

    // Unrelated SCBS delta must NOT clobber latched SAFETY_VALID_TPMS; both coexist cleanly.
    eng.handle_input(
        KodoInput::SafetyAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_SCBS,
            adas_fault_flags: ADAS_FAULT_SCBS_UNAVAIL,
            ..Default::default()
        }),
        1.2,
    );
    assert_eq!(
        eng.frame().warnings.as_slice(),
        &[WarningId::Tpms, WarningId::AdasScbsUnavailable]
    );
    assert_eq!(eng.frame().confirm_active, None);

    // Escalate 0x0120 to TPMS System Malfunction -> replaces Tpms cleanly, still zero modal.
    eng.handle_input(
        KodoInput::SafetyAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 2,
            tpms_lamp: 2,
            ..Default::default()
        }),
        1.3,
    );
    assert_eq!(
        eng.frame().warnings.as_slice(),
        &[WarningId::TpmsMalfunction, WarningId::AdasScbsUnavailable]
    );
    assert_eq!(eng.frame().confirm_active, None);

    // Clear 0x0120 TPMS cleanly -> ADAS fault stays intact.
    eng.handle_input(
        KodoInput::SafetyAdasUpdated(SafetyAdasEvent {
            valid_mask: SAFETY_VALID_TPMS,
            tpms_display: 0,
            tpms_lamp: 0,
            tpms_buzzer: 0,
            ..Default::default()
        }),
        1.4,
    );
    assert_eq!(
        eng.frame().warnings.as_slice(),
        &[WarningId::AdasScbsUnavailable]
    );

    // ClearVehicleWarnings wipes all cached safety_adas / vehicle_warnings state.
    eng.handle_input(KodoInput::ClearVehicleWarnings, 1.5);
    assert!(eng.frame().warnings.is_empty());

    // HEV 0x0143 TPMS System Malfunction over live CarPlay -> zero Critical modal.
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS,
            tpms_state_raw: 3,
            ..Default::default()
        }),
        1.6,
    );
    assert_eq!(eng.frame().confirm_active, None);
    assert_eq!(
        eng.frame().warnings.as_slice(),
        &[WarningId::TpmsMalfunction]
    );
}

#[test]
fn warnings_critical_modal_dedup_queue_can_clear_reverse_preemption_and_paused_confirm() {
    use mzd_protocol::{
        BODY_VALID_LIGHTS_WIPERS, BodyLightingWipersEvent, IgnitionState, VehicleWarningsEvent,
        WARN_COOLANT_TEMP_HIGH, WARN_OIL_PRESSURE, WARN_SRC_0143, WARN_SRC_0157, WARN_TPMS,
    };

    let mut eng = wake_engine();
    eng.handle_input(KodoInput::CarPlayConnected(true), 1.0);
    eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
    eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
    let _ = eng.drain_actions().count();
    assert_eq!(eng.frame().screen, Screen::CarPlay);

    // 1. Caution + Info warnings MUST NEVER open a modal takeover over CarPlay!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS,
            ..Default::default()
        }),
        2.0,
    );
    eng.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_LIGHTS_WIPERS,
            washer_fluid_level: 1,
            ..Default::default()
        }),
        2.02,
    );
    assert_eq!(eng.frame().warnings.count(), 2);
    assert_eq!(
        eng.frame().warnings.highest_severity,
        Some(WarningSeverity::Caution)
    );
    assert_eq!(eng.frame().confirm_active, None);

    // 2. Rising-edge Critical (OilPressure) opens native Pass-3 CriticalWarning modal over CarPlay
    //    with default focus `OK` (idx 0), keeping Screen::CarPlay intact behind blur!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
            ..Default::default()
        }),
        3.0,
    );
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );
    assert_eq!(eng.frame().confirm_focus_idx, 0); // OK default

    // 3. 1-push OK dismisses modal cleanly with 0 CarPlay drop & dedups identical repeat CAN frames.
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 3.1);
    assert_eq!(eng.frame().confirm_active, None);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert!(
        eng.drain_actions()
            .all(|a| !matches!(a, KodoAction::ReturnFromCarPlay)),
        "OK dismissal must keep CarPlay foreground active"
    );
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
            ..Default::default()
        }),
        3.5,
    );
    assert_eq!(
        eng.frame().confirm_active,
        None,
        "continuously asserted Critical warning must remain deduped after OK"
    );

    // 4. CAN clear resets the ack latch -> subsequent rising edge re-triggers the Critical modal!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS,
            ..Default::default()
        }),
        4.0,
    );
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
            ..Default::default()
        }),
        4.5,
    );
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );

    // 5. Multi-critical queue + CAN-clear auto-advance + 0 ms FMVSS 111 Reverse preemption!
    eng.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_LIGHTS_WIPERS,
            brake_fluid_level: 1,
            washer_fluid_level: 1,
            ..Default::default()
        }),
        4.6,
    );
    // OilPressure is still showing (priority 0 < BrakeFluidLow priority 1).
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );
    // Reverse engages -> 0 ms preemption WITHOUT acknowledging OilPressure!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 4.7);
    assert_eq!(eng.frame().screen, Screen::Reverse);
    assert_eq!(eng.frame().confirm_active, None);
    // Reverse exits while OilPressure is still active -> re-surfaces immediately!
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 5.0);
    assert_eq!(eng.frame().screen, Screen::CarPlay);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );
    // CAN clears OilPressure while modal is open -> auto-advances immediately to BrakeFluidLow!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS,
            ..Default::default()
        }),
        5.2,
    );
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::BrakeFluidLow
        })
    );
    // Reverse engages, BrakeFluidLow clears on CAN during Reverse, Reverse exits -> stays closed!
    eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 5.3);
    assert_eq!(eng.frame().confirm_active, None);
    eng.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_LIGHTS_WIPERS,
            brake_fluid_level: 0,
            washer_fluid_level: 1,
            ..Default::default()
        }),
        5.4,
    );
    eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 5.5);
    assert_eq!(eng.frame().confirm_active, None);

    // 6. Non-destructive paused_confirm stash & restore on OK!
    eng.open_confirm(ConfirmKind::ClearPairings);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::ClearPairings));
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
            ..Default::default()
        }),
        6.0,
    );
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );
    // OK dismisses Critical -> restores ClearPairings cleanly!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 6.1);
    assert_eq!(eng.frame().confirm_active, Some(ConfirmKind::ClearPairings));
    eng.cancel_confirm();
    assert_eq!(eng.frame().confirm_active, None);

    // 7. Ignition shutdown (`Run -> Off`) MUST NOT spuriously re-pop an acked warning while awake;
    //    the next `IgnitionState::Run` resets the ack set cleanly and re-alerts if still active.
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 6.2);
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Off), 6.3);
    assert_eq!(
        eng.frame().confirm_active,
        None,
        "Run -> Off while awake must NOT spuriously re-pop an acknowledged Critical warning"
    );
    eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 6.35);
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );

    // 8. `Details` action over live CarPlay with 2 active criticals + paused SSP:
    //    - drops paused SSP with RespondSspConfirm(false)
    //    - acks currently active criticals so subsequent CAN heartbeats do NOT hijack Detail
    //    - emits ReturnFromCarPlay and lands on VehicleWarningDetail(OilPressure)
    //    - brand-new 3rd Critical (CoolantTempHigh) still triggers a fresh modal!
    eng.open_confirm(ConfirmKind::SspPasskey {
        passkey: 123_456,
        device_name: StackStr::from_str_trunc("Test iPhone"),
    });
    // Incoming SSP while CriticalWarning is active is stashed in paused_confirm!
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::OilPressure
        })
    );
    eng.handle_input(
        KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
            valid_mask: BODY_VALID_LIGHTS_WIPERS,
            brake_fluid_level: 1,
            washer_fluid_level: 1,
            ..Default::default()
        }),
        6.45,
    );
    let _ = eng.drain_actions().count();
    eng.handle_input(KodoInput::CommanderRotate(1), 6.5); // focus `Details` (idx 1)
    assert_eq!(eng.frame().confirm_focus_idx, 1);
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 6.55);
    let acts: Vec<_> = eng.drain_actions().collect();
    assert!(
        acts.iter()
            .any(|a| matches!(a, KodoAction::RespondSspConfirm { accepted: false })),
        "Details must decline any paused SSP passkey cleanly: {acts:?}"
    );
    assert!(
        acts.iter()
            .any(|a| matches!(a, KodoAction::ReturnFromCarPlay)),
        "Details from CarPlay must emit ReturnFromCarPlay: {acts:?}"
    );
    assert_eq!(eng.frame().screen, Screen::Vehicle);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleWarningDetail(WarningId::OilPressure)
    );
    assert_eq!(eng.nav_stack().depth(), 4);
    assert_eq!(eng.frame().confirm_active, None);

    // Identical heartbeat does NOT ambush the Detail screen with BrakeFluidLow!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
            ..Default::default()
        }),
        6.8,
    );
    assert_eq!(eng.frame().confirm_active, None);

    // Brand-new rising-edge Critical (CoolantTempHigh) STILL alerts!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_COOLANT_TEMP_HIGH | WARN_TPMS,
            ..Default::default()
        }),
        7.0,
    );
    assert_eq!(
        eng.frame().confirm_active,
        Some(ConfirmKind::CriticalWarning {
            id: WarningId::CoolantTempHigh
        })
    );

    // 9. WakeSleep(false) clears active warnings & modal & ack latches cleanly.
    eng.handle_input(KodoInput::WakeSleep { awake: false }, 7.5);
    assert_eq!(eng.frame().warnings.count(), 0);
    assert_eq!(eng.frame().confirm_active, None);
    assert_eq!(eng.nav_route(), NavRoute::VehicleWarningsList);
}

#[test]
fn warnings_list_detail_scroll_windowing_live_mutations_and_zero_speed_lockout() {
    use crate::layout::{
        HIT_WARNING_DETAIL_NEXT, HIT_WARNING_DETAIL_PREV, VEHICLE_MAINT_WARNINGS_ROW,
        vehicle_maint_action_rect, vehicle_warnings_list_row_rect,
    };
    use mzd_protocol::{
        VehicleGear, VehicleWarningsEvent, WARN_AWD_4X4, WARN_BMS, WARN_DPF, WARN_EPB_MALFUNCTION,
        WARN_ETC, WARN_EVP_MALFUNCTION, WARN_FUEL_CAP_OFF, WARN_FUEL_FILTER, WARN_GLOWPLUG,
        WARN_LOW_FUEL, WARN_MIL, WARN_OIL_DETERIORATE, WARN_OIL_LEVEL, WARN_OIL_PRESSURE,
        WARN_RUNFLAT, WARN_SEDIMENT, WARN_SRC_0102, WARN_SRC_0106, WARN_SRC_0143, WARN_SRC_0157,
        WARN_TPMS,
    };

    let mut eng = wake_engine();
    // Simulate highway driving (`100 km/h`, Drive) — Warnings List & Detail MUST have ZERO lockout!
    eng.handle_input(
        KodoInput::VehicleMotionUpdated {
            speed_kph_x10: 1000,
            gear: VehicleGear::Drive,
            parking_brake: false,
        },
        1.0,
    );
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_TPMS | WARN_MIL | WARN_LOW_FUEL,
            ..Default::default()
        }),
        1.1,
    );

    // Enter Vehicle -> Maintenance and tap row 3 (`Warnings`) at 100 km/h!
    eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 1.2);
    eng.select_vehicle_tab(VehicleTab::Maintenance);
    assert_eq!(VehicleTab::Maintenance.action_count(), 4);
    let (wx, wy) = vehicle_maint_action_rect(VEHICLE_MAINT_WARNINGS_ROW).center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: wx,
            y: wy,
        },
        1.3,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: wx,
            y: wy,
        },
        1.32,
    );
    assert_eq!(eng.nav_route(), NavRoute::VehicleWarningsList);
    assert_eq!(eng.frame().warnings.count(), 3);

    // Open row 0 (`Tpms`) via touch tap in Warnings List.
    let (rx, ry) = vehicle_warnings_list_row_rect(0, 3).center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: rx,
            y: ry,
        },
        1.4,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: rx,
            y: ry,
        },
        1.42,
    );
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleWarningDetail(WarningId::Tpms)
    );

    // Live higher-priority warning (`OilPressure`) arrives while viewing `Tpms` Detail:
    // Detail MUST remain pinned to `WarningId::Tpms` even though its index shifted from 0 -> 1!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS | WARN_MIL | WARN_LOW_FUEL,
            ..Default::default()
        }),
        1.5,
    );
    // Dismiss the Critical modal via OK -> still pinned cleanly to Tpms at list_idx == 1!
    eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.55);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleWarningDetail(WarningId::Tpms)
    );
    assert_eq!(eng.frame().warnings.list_idx, 1);

    // Scrub Prev/Next via Commander rotary AND touch Prev/Next buttons!
    eng.handle_input(KodoInput::CommanderRotate(1), 1.6);
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleWarningDetail(WarningId::CheckEngine)
    );
    let (px, py) = HIT_WARNING_DETAIL_PREV.center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: px,
            y: py,
        },
        1.7,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: px,
            y: py,
        },
        1.72,
    );
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleWarningDetail(WarningId::Tpms)
    );
    let (nx, ny) = HIT_WARNING_DETAIL_NEXT.center();
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: nx,
            y: ny,
        },
        1.8,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: nx,
            y: ny,
        },
        1.82,
    );
    assert_eq!(
        eng.nav_route(),
        NavRoute::VehicleWarningDetail(WarningId::CheckEngine)
    );

    // Live clear of currently viewed warning (`CheckEngine`) -> pops cleanly back to `WarningsList`!
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
            warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS | WARN_LOW_FUEL,
            ..Default::default()
        }),
        1.9,
    );
    assert_eq!(eng.nav_route(), NavRoute::VehicleWarningsList);

    // Scroll windowing test with 15 simultaneous active Caution/Info warnings (> 4 visible rows!).
    let many_bits = WARN_TPMS
        | WARN_MIL
        | WARN_ETC
        | WARN_EPB_MALFUNCTION
        | WARN_EVP_MALFUNCTION
        | WARN_OIL_LEVEL
        | WARN_OIL_DETERIORATE
        | WARN_LOW_FUEL
        | WARN_BMS
        | WARN_AWD_4X4
        | WARN_RUNFLAT
        | WARN_DPF
        | WARN_FUEL_FILTER
        | WARN_SEDIMENT
        | WARN_FUEL_CAP_OFF
        | WARN_GLOWPLUG;
    eng.handle_input(
        KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157 | WARN_SRC_0106 | WARN_SRC_0143 | WARN_SRC_0102,
            warning_bits_lo: many_bits,
            ..Default::default()
        }),
        2.0,
    );
    assert_eq!(eng.frame().warnings.count(), 16);
    assert_eq!(eng.frame().warnings.list_scroll_top, 0);
    let start_idx = eng.frame().warnings.list_idx;

    // Rotate CW 7 detents -> list_idx advances by 7 and scroll_top shifts cleanly to keep row in view!
    for step in 0..7 {
        eng.handle_input(KodoInput::CommanderRotate(1), 2.1 + f64::from(step) * 0.02);
    }
    let expected_idx = (start_idx + 7).min(15);
    assert_eq!(eng.frame().warnings.list_idx, expected_idx);
    let scroll_before_drag = eng.frame().warnings.list_scroll_top;
    assert_eq!(scroll_before_drag, expected_idx + 1 - 4);

    // Vertical touch drag down (scroll upward by 2 rows) -> clamps cleanly without panic.
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Down,
            x: 400.0,
            y: 160.0,
        },
        2.5,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Move,
            x: 400.0,
            y: 340.0,
        },
        2.55,
    );
    eng.handle_input(
        KodoInput::Touch {
            kind: TouchEventKind::Up,
            x: 400.0,
            y: 340.0,
        },
        2.58,
    );
    assert!(
        eng.frame().warnings.list_scroll_top < scroll_before_drag,
        "downward drag should scroll Warnings List back toward top"
    );

    // Back from WarningsList lands on Maintenance with row 3 (`Warnings`) still focused!
    eng.handle_input(KodoInput::KeyPress(HardKey::Back), 2.7);
    assert_eq!(eng.nav_route(), NavRoute::Vehicle(VehicleTab::Maintenance));
    assert_eq!(
        eng.frame().vehicle_maint_focus_row,
        VEHICLE_MAINT_WARNINGS_ROW
    );
}

#[test]
fn warnings_audit_regressions_paused_confirm_ignition_cycles_hardkeys_and_detail_touch() {
    use crate::layout::{HIT_WARNING_DETAIL_NEXT, HIT_WARNING_DETAIL_PREV};
    use mzd_protocol::{
        BODY_VALID_LIGHTS_WIPERS, BodyLightingWipersEvent, IgnitionState, VehicleWarningsEvent,
        WARN_OIL_PRESSURE, WARN_SRC_0143, WARN_SRC_0157, WARN_TPMS,
    };

    let ssp = ConfirmKind::SspPasskey {
        passkey: 482_910,
        device_name: StackStr::from_str_trunc("Driver iPhone"),
    };
    let crit_oil = VehicleWarningsEvent {
        valid_mask: WARN_SRC_0157,
        warning_bits_lo: WARN_OIL_PRESSURE,
        ..Default::default()
    };
    let clear_oil = VehicleWarningsEvent {
        valid_mask: WARN_SRC_0157,
        warning_bits_lo: 0,
        ..Default::default()
    };

    // 1a. Paused SspPasskey across Reverse preemption when Critical clears during Reverse
    //     (both normal CarPlay return and `!carplay_live` fallback return path).
    for carplay_drops_in_reverse in [false, true] {
        let mut eng = wake_engine();
        eng.handle_input(KodoInput::CarPlayConnected(true), 1.0);
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        eng.open_confirm(ssp);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 1.2);
        assert_eq!(eng.frame().confirm_active, None);
        if carplay_drops_in_reverse {
            eng.handle_input(KodoInput::CarPlayConnected(false), 1.25);
        }
        eng.handle_input(KodoInput::VehicleWarningsUpdated(clear_oil), 1.3);
        eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 1.4);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ssp),
            "paused SspPasskey must restore on Reverse exit (cp_drop={carplay_drops_in_reverse})"
        );
    }

    // 1b. Paused SspPasskey across LifecycleOpState::InProgress -> Idle preemption.
    {
        let mut eng = wake_engine();
        eng.open_confirm(ssp);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        let mut op_ui = eng.frame().lifecycle;
        op_ui.op_state = LifecycleOpState::InProgress {
            op: LifecycleOpKind::UsbUpdate,
            progress_pct: Some(50),
        };
        eng.handle_input(KodoInput::SystemLifecycleUpdated(op_ui), 1.2);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(clear_oil), 1.3);
        op_ui.op_state = LifecycleOpState::Idle;
        eng.handle_input(KodoInput::SystemLifecycleUpdated(op_ui), 1.4);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ssp),
            "paused SspPasskey must restore once LifecycleOpState returns to Idle"
        );
    }

    // 1c. Paused SspPasskey across WakeSleep(false) -> WakeSleep(true).
    {
        let mut eng = wake_engine();
        eng.open_confirm(ssp);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng.handle_input(KodoInput::WakeSleep { awake: false }, 1.2);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::WakeSleep { awake: true }, 1.5);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ssp),
            "paused SspPasskey must restore cleanly on wake after sleep cleared CriticalWarning"
        );
    }

    // 2. Ignition cycles: initial Unknown/Acc -> Run must NOT double-alert; Run -> Off / Run -> Acc
    //    must NOT spuriously pop while shutting down; Run -> Off -> Run, Run -> Acc -> Off -> Run,
    //    and Run -> Acc -> Run MUST all reset acks on the next Run!
    {
        let mut eng = wake_engine();
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), 1.0);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.2);
        assert_eq!(eng.frame().confirm_active, None);

        // Initial Acc -> Run (never previously Run): must NOT double-alert!
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.3);
        assert_eq!(eng.frame().confirm_active, None);

        // Cycle A: Run -> Off (no spurious popup!) -> Run (resets & re-alerts!).
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Off), 1.4);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.5);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.6);
        assert_eq!(eng.frame().confirm_active, None);

        // Cycle B: Run -> Acc -> Off (no spurious popup at Acc or Off!) -> Run (resets & re-alerts!).
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), 1.7);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Off), 1.8);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.9);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 2.0);
        assert_eq!(eng.frame().confirm_active, None);

        // Cycle C: Run -> Acc -> Run (stall / refuel restart without Off -> resets & re-alerts!).
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), 2.1);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 2.2);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
    }

    // 3. HardKey::Nav & HardKey::Music with 1 and 2 queued Critical warnings over live CarPlay:
    //    MUST dismiss/advance modal cleanly without emitting FocusCarPlay/ReturnFromCarPlay or
    //    switching screen underneath the modal!
    for key in [HardKey::Nav, HardKey::Music] {
        // 3a. 1 active Critical warning over live CarPlay
        let mut eng = wake_engine();
        eng.handle_input(KodoInput::CarPlayConnected(true), 1.0);
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        let _ = eng.drain_actions().count();
        eng.handle_input(KodoInput::KeyPress(key), 1.2);
        let acts: Vec<_> = eng.drain_actions().collect();
        assert_eq!(
            eng.frame().confirm_active,
            None,
            "{key:?} must dismiss modal"
        );
        assert_eq!(
            eng.frame().screen,
            Screen::CarPlay,
            "{key:?} dismissing Critical modal must keep Screen::CarPlay"
        );
        assert!(
            acts.iter().all(|a| !matches!(
                a,
                KodoAction::ReturnFromCarPlay | KodoAction::FocusCarPlay { .. }
            )),
            "{key:?} dismissing Critical modal must not leak CarPlay navigation: {acts:?}"
        );

        // 3b. 2 queued Critical warnings over live CarPlay
        let mut eng2 = wake_engine();
        eng2.handle_input(KodoInput::CarPlayConnected(true), 1.0);
        eng2.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        eng2.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        eng2.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng2.handle_input(
            KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
                valid_mask: BODY_VALID_LIGHTS_WIPERS,
                brake_fluid_level: 1,
                ..Default::default()
            }),
            1.15,
        );
        let _ = eng2.drain_actions().count();
        eng2.handle_input(KodoInput::KeyPress(key), 1.2);
        let acts2: Vec<_> = eng2.drain_actions().collect();
        assert_eq!(
            eng2.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::BrakeFluidLow
            }),
            "{key:?} must advance to next queued Critical warning"
        );
        assert_eq!(
            eng2.frame().screen,
            Screen::CarPlay,
            "{key:?} must not switch screen underneath queued Critical warning"
        );
        assert!(
            acts2.iter().all(|a| !matches!(
                a,
                KodoAction::ReturnFromCarPlay | KodoAction::FocusCarPlay { .. }
            )),
            "{key:?} must not emit CarPlay actions under queued Critical warning: {acts2:?}"
        );
    }

    // 4. Warning Detail Prev/Next touch geometry (right edge of `"‹ Prev"` at x=654.0 + dot split
    //    at x=672.0) and Down==Up guard rejecting cross-drags from Prev to Next!
    {
        let mut eng = wake_engine();
        eng.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
                warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
                ..Default::default()
            }),
            1.0,
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.05); // OK
        eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 1.1);
        eng.open_vehicle_warning_detail(WarningId::OilPressure);
        assert_eq!(
            eng.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::OilPressure)
        );

        // Drag starting inside Prev and ending inside Next -> MUST NOT fire Next or Prev!
        let (px, py) = HIT_WARNING_DETAIL_PREV.center();
        let (nx, ny) = HIT_WARNING_DETAIL_NEXT.center();
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: px,
                y: py,
            },
            1.2,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: nx,
                y: ny,
            },
            1.22,
        );
        assert_eq!(
            eng.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::OilPressure),
            "cross-drag from Prev to Next must not trigger navigation"
        );

        // Tap right edge of `"‹ Prev"` glyph (`x = 654.0`, `y = 438.0`) -> steps Prev cleanly!
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: 654.0,
                y: 438.0,
            },
            1.3,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: 654.0,
                y: 438.0,
            },
            1.32,
        );
        assert_eq!(
            eng.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::Tpms),
            "tapping right edge of '‹ Prev' at x=654 must trigger Prev"
        );

        // Tap separator center (`x = 672.0`, `y = 438.0`) -> belongs cleanly to Next!
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: 672.0,
                y: 438.0,
            },
            1.4,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: 672.0,
                y: 438.0,
            },
            1.42,
        );
        assert_eq!(
            eng.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::OilPressure),
            "tapping x=672.0 boundary must trigger Next cleanly"
        );
    }

    // 5. Paused non-SSP confirm MUST be cleared by LifecycleOpState::InProgress (zero stale
    //    resurrection once op finishes & Critical clears), while a second SspPasskey arriving
    //    during Reverse MUST decline the stashed earlier SspPasskey with zero ghost resurrection.
    {
        let mut eng = wake_engine();
        eng.open_confirm(ConfirmKind::ClearPairings);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        assert_eq!(
            eng.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        let mut op_ui = eng.frame().lifecycle;
        op_ui.op_state = LifecycleOpState::InProgress {
            op: LifecycleOpKind::UsbUpdate,
            progress_pct: Some(25),
        };
        eng.handle_input(KodoInput::SystemLifecycleUpdated(op_ui), 1.2);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(clear_oil), 1.3);
        op_ui.op_state = LifecycleOpState::Idle;
        eng.handle_input(KodoInput::SystemLifecycleUpdated(op_ui), 1.4);
        assert_eq!(
            eng.frame().confirm_active,
            None,
            "non-SSP ClearPairings stashed before LifecycleOpState::InProgress must NOT resurrect"
        );

        // Second SspPasskey(B) arriving during Reverse supersedes paused SspPasskey(A)!
        let ssp_a = ConfirmKind::SspPasskey {
            passkey: 111_111,
            device_name: StackStr::from_str_trunc("Phone A"),
        };
        let ssp_b = ConfirmKind::SspPasskey {
            passkey: 222_222,
            device_name: StackStr::from_str_trunc("Phone B"),
        };
        let mut eng2 = wake_engine();
        eng2.open_confirm(ssp_a);
        eng2.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng2.handle_input(KodoInput::ReverseChanged { engaged: true }, 1.2);
        eng2.handle_input(KodoInput::VehicleWarningsUpdated(clear_oil), 1.25);
        let _ = eng2.drain_actions().count();
        eng2.open_confirm(ssp_b);
        let acts: Vec<_> = eng2.drain_actions().collect();
        assert!(
            acts.iter()
                .all(|a| !matches!(a, KodoAction::RespondSspConfirm { accepted: false })),
            "opening SspPasskey(B) must NOT emit RespondSspConfirm(false) that would decline brand-new B: {acts:?}"
        );
        // FMVSS 111 suppresses confirm_active visually while Reverse is engaged, then reveals B on exit!
        assert_eq!(eng2.frame().confirm_active, None);
        eng2.handle_input(KodoInput::ReverseChanged { engaged: false }, 1.3);
        assert_eq!(eng2.frame().confirm_active, Some(ssp_b));
        eng2.cancel_confirm();
        assert_eq!(
            eng2.frame().confirm_active,
            None,
            "closing SspPasskey(B) must NOT resurrect superseded ghost SspPasskey(A)"
        );

        // Conversely, opening a non-SSP confirm while SspPasskey(A) is paused (e.g. during sleep)
        // MUST emit RespondSspConfirm(false) so BlueZ is not left dangling!
        let mut eng3 = wake_engine();
        eng3.open_confirm(ssp_a);
        eng3.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng3.handle_input(KodoInput::WakeSleep { awake: false }, 1.2);
        let _ = eng3.drain_actions().count();
        eng3.open_confirm(ConfirmKind::ClearPairings);
        let acts3: Vec<_> = eng3.drain_actions().collect();
        assert!(
            acts3
                .iter()
                .any(|a| matches!(a, KodoAction::RespondSspConfirm { accepted: false })),
            "non-SSP confirm superseding paused SspPasskey(A) must decline A cleanly: {acts3:?}"
        );
        eng3.cancel_confirm();
        assert_eq!(eng3.frame().confirm_active, None);
    }

    // 6. IgnitionState::Start cranking (`Run -> Start -> Run`) MUST NOT re-pop acknowledged
    //    critical warnings, and cold-boot ACC-only warning acknowledged before first EvtPower(Acc)
    //    MUST NOT double-alert when starting the engine (`Acc -> Run`).
    {
        let mut eng = wake_engine();
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.0);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.2);
        assert_eq!(eng.frame().confirm_active, None);

        // Cranking / i-stop restart (`Run -> Start -> Run`) preserves ack!
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Start), 1.3);
        assert_eq!(eng.frame().confirm_active, None);
        eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.4);
        assert_eq!(
            eng.frame().confirm_active,
            None,
            "Run -> Start -> Run cranking must NOT re-alert acknowledged Critical warnings"
        );

        // Aborted re-crank (`Run -> Start -> Acc -> Run` and `Run -> Start -> Off -> Run`) MUST
        // reset acks cleanly on the next Run!
        for abort_state in [IgnitionState::Acc, IgnitionState::Off] {
            eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Start), 1.5);
            assert_eq!(eng.frame().confirm_active, None);
            eng.handle_input(KodoInput::IgnitionStateChanged(abort_state), 1.6);
            assert_eq!(eng.frame().confirm_active, None);
            eng.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.7);
            assert_eq!(
                eng.frame().confirm_active,
                Some(ConfirmKind::CriticalWarning {
                    id: WarningId::OilPressure
                }),
                "aborted re-crank Run -> Start -> {abort_state:?} -> Run must reset acks on next Run"
            );
            eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.8);
            assert_eq!(eng.frame().confirm_active, None);
        }

        // Cold boot in ACC where warning arrives & is acked BEFORE first EvtPower(Acc):
        let mut eng_acc = wake_engine();
        eng_acc.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.0);
        assert_eq!(
            eng_acc.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        eng_acc.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.1);
        assert_eq!(eng_acc.frame().confirm_active, None);
        eng_acc.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Acc), 1.2);
        assert_eq!(eng_acc.frame().confirm_active, None);
        eng_acc.handle_input(KodoInput::IgnitionStateChanged(IgnitionState::Run), 1.3);
        assert_eq!(
            eng_acc.frame().confirm_active,
            None,
            "initial ACC-only boot ack before EvtPower(Acc) must NOT double-alert on Acc -> Run"
        );
    }

    // 7. Warnings List row tap requires down_row == up_row (drifting across a row boundary with
    //    <= 4 warnings must NOT open the neighbor row!).
    {
        use crate::layout::vehicle_warnings_list_row_rect;

        let mut eng = wake_engine();
        eng.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157 | WARN_SRC_0143,
                warning_bits_lo: WARN_OIL_PRESSURE | WARN_TPMS,
                ..Default::default()
            }),
            1.0,
        );
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.05);
        eng.handle_input(KodoInput::GoScreen(Screen::Vehicle), 1.1);
        eng.open_vehicle_warnings_list();
        assert_eq!(eng.nav_route(), NavRoute::VehicleWarningsList);

        let r0 = vehicle_warnings_list_row_rect(0, 2);
        let r1 = vehicle_warnings_list_row_rect(1, 2);
        // Touch down near bottom of row 0, drift 12 px down across border into top of row 1, release.
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Down,
                x: r0.center().0,
                y: r0.y1 - 6.0,
            },
            1.2,
        );
        eng.handle_input(
            KodoInput::Touch {
                kind: TouchEventKind::Up,
                x: r1.center().0,
                y: r1.y0 + 6.0,
            },
            1.22,
        );
        assert_eq!(
            eng.nav_route(),
            NavRoute::VehicleWarningsList,
            "cross-border drift from row 0 into row 1 must NOT open row 1"
        );
    }

    // 8. Pairing completion (`on_new_bt_device_paired_named`) & `CarPlayConnected(true)` MUST
    //    clear any stashed `SspPasskey` in `paused_confirm` so dismissing a CriticalWarning never
    //    resurrects a dead pairing prompt.
    {
        let mut eng = wake_engine();
        eng.open_confirm(ssp);
        eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng.on_new_bt_device_paired_named(Some("Driver iPhone"));
        eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.2); // OK
        assert_eq!(
            eng.frame().confirm_active,
            None,
            "completed BT pairing must clear paused SspPasskey without resurrecting it"
        );

        let mut eng2 = wake_engine();
        eng2.open_confirm(ssp);
        eng2.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
        eng2.handle_input(KodoInput::CarPlayConnected(true), 1.2);
        eng2.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.3); // OK
        assert_eq!(
            eng2.frame().confirm_active,
            None,
            "CarPlayConnected(true) must clear paused SspPasskey without resurrecting it"
        );
    }

    // 9. Entering `Screen::CarPlay` (both direct and post-IDR gated) while `CriticalWarning` is
    //    open MUST clear screen-scoped modals (`ClearPairings`, `MaintenanceReset`) from
    //    `paused_confirm` so dismissing `CriticalWarning` never pops them over live CarPlay!
    {
        for post_idr_gate in [false, true] {
            let mut eng = wake_engine();
            eng.handle_input(KodoInput::CarPlayConnected(true), 1.0);
            eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
            eng.handle_input(KodoInput::GoScreen(Screen::Settings), 1.0);
            eng.open_confirm(ConfirmKind::ClearPairings);
            eng.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
            assert_eq!(
                eng.frame().confirm_active,
                Some(ConfirmKind::CriticalWarning {
                    id: WarningId::OilPressure
                })
            );
            if post_idr_gate {
                eng.handle_input(KodoInput::SetCarPlayPostIdrGate(true), 1.15);
            }
            eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.2);
            eng.handle_input(KodoInput::KeyPress(HardKey::CommanderPush), 1.3); // OK
            assert_eq!(
                eng.frame().confirm_active,
                None,
                "screen-scoped ClearPairings must NOT resurrect over CarPlay (post_idr={post_idr_gate})"
            );
        }
    }
}
