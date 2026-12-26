//! PASS 7a: Offline Vector Maps 3D horizon plane (Z=2, `#24`).

use core::fmt::Write;

use greenlight_maps::{FeatureLayer, GeometryKind, ViewportFrame};

use super::{KodoRenderer, MAX_TEXT_GLYPHS, day_mix};
use crate::layout::{
    MAPS_COMPASS_X, MAPS_COMPASS_Y, MAPS_RECENTER_X, MAPS_RECENTER_Y, MAPS_ZOOM_MINUS_Y,
    MAPS_ZOOM_PLUS_Y, MAPS_ZOOM_X,
};
use crate::msdf::{FontWeight, TextAlign};
use crate::state::{KodoFrameState, MapGuidanceUiState, format_map_distance_imperial};
use crate::{SCREEN_H, SCREEN_W};

/// Guaranteed per-frame MSDF glyph headroom reserved for TBT guidance, scale bar, ETA, Top Bar,
/// Volume overlay, and SSP/Reboot Confirm Overlays so dense vector map packs can never starve HUD
/// text or emit partial halo-only labels (`#24` P1-1).
pub(super) const MAP_HUD_TEXT_GLYPH_RESERVE: usize = 384;

#[inline]
pub(super) fn map_label_fits_glyph_budget(used_glyphs: usize, text: &str, passes: usize) -> bool {
    let needed = text.chars().count().max(1).saturating_mul(passes);
    used_glyphs
        .saturating_add(needed)
        .saturating_add(MAP_HUD_TEXT_GLYPH_RESERVE)
        <= MAX_TEXT_GLYPHS
}

impl KodoRenderer {
    /// PASS 7a: Offline Vector Maps 3D Horizon Plane (Z=2, #24).
    ///
    /// Strictly implements the Kodo Obsidian Cartography & Quiet Edge HUD spec:
    /// - 100% zero-allocation on the 60 Hz render loop (reuses `self.ribbons`, `self.text`,
    ///   and pre-allocated `self.map_pts_scratch`).
    /// - Batches ALL Water/Park polygons, Local Roads, Arterial casings/cores, Brushed-Cobalt
    ///   RouteOverlay glow+core, Vehicle Chevron, Compass Needle, Scale Bar, Zoom strokes, and
    ///   TBT Maneuver Arrow into ONE single `RibbonBatcher` GLES2 draw call + ONE `MsdfTextBatcher`
    ///   draw call for locked 60.0 fps on Vivante GC2000!
    /// - Honest empty state (`!pack_loaded`): pure obsidian + calm cobalt-silver horizon silk
    ///   with ZERO hardcoded demo cities.
    /// - Honest No-GPS state (`pack_loaded && !gps_valid`): overview zoom centered on real `.glmap`
    ///   pack bounds, vehicle cursor hidden, quiet `"Searching for GPS…"`.
    pub(super) fn draw_maps_plane(
        &mut self,
        f: &KodoFrameState,
        map_frame: Option<&ViewportFrame>,
        maps_vis: f32,
        ui_vis: f32,
        day_boost: f32,
        already_cleared_canvas: bool,
    ) {
        let mvp = f.pose_maps.to_mvp_800x480();
        let alpha = (maps_vis * ui_vis).clamp(0.0, 1.0);
        let m = &f.map;

        self.ribbons.clear();
        self.text.clear();

        // 1. Honest Empty State: No `.glmap` pack installed (#60b: living cobalt mist + weaving
        //    perspective road ribbons below y=266, zero opaque black void!)
        if !m.pack_loaded {
            // Weaving cobalt-silver perspective road ribbons below the horizon
            self.ribbons
                .push_maps_empty_perspective_roads(f.time_s, maps_vis, day_boost);
            // Calm low-amp (0.14) cobalt-silver horizon silk arc at y=266
            self.ribbons.push_woven_silk_wave(
                266.0,
                400.0,
                0.14,
                f.time_s,
                [0.52, 0.72, 0.96],
                f.cp_wave,
                0.62 * maps_vis * day_boost,
            );
            // Soft dark obsidian cushion behind subtitle so text stays razor-crisp over dashes
            self.ribbons.push_gaussian_aura(
                400.0,
                326.0,
                300.0,
                32.0,
                [0.0, 0.0, 0.0, 0.52 * maps_vis],
            );
            let (empty_title, empty_sub) = if f.lifecycle.sd_card_present {
                (
                    "No Offline Map Installed",
                    "Copy a .glmap region pack to the maps folder",
                )
            } else {
                (
                    "Insert SD Card for Offline Maps",
                    "Optional — CarPlay Maps works anytime · SD slot free",
                )
            };
            self.text.push_text(
                empty_title,
                400.0,
                196.0,
                FontWeight::Medium,
                32.0,
                TextAlign::Center,
                [1.0, 1.0, 1.0, alpha],
            );
            self.text.push_text(
                empty_sub,
                400.0,
                326.0,
                FontWeight::Regular,
                23.0,
                TextAlign::Center,
                [0.680, 0.740, 0.820, day_mix(0.88, 0.96, f.day_w) * alpha],
            );
            self.flush_ribbons(&mvp, false);
            self.flush_text(&mvp, false);
            return;
        }

        // 2. Kodo Obsidian Cartography Palette (Night -> Day smooth `day_mix` for 133-PPI LVDS)
        let d = f.day_w;
        let canvas_col = [
            day_mix(0.0, 0.055, d),
            day_mix(0.0, 0.075, d),
            day_mix(0.0, 0.106, d),
            maps_vis,
        ];
        if !already_cleared_canvas {
            self.ribbons.push_gradient_rect(
                0.0,
                0.0,
                SCREEN_W as f32,
                SCREEN_H as f32,
                canvas_col,
                canvas_col,
            );
        }

        // Deepened obsidian-indigo Night Water (#040B15) calibrated for backlit 133-PPI TN-LVDS glass
        let water_col = [
            day_mix(0.016, 0.063, d),
            day_mix(0.043, 0.145, d),
            day_mix(0.082, 0.235, d),
            maps_vis,
        ];
        let park_col = [
            day_mix(0.031, 0.063, d),
            day_mix(0.094, 0.157, d),
            day_mix(0.071, 0.118, d),
            maps_vis,
        ];
        let road_col = [
            day_mix(0.133, 0.227, d),
            day_mix(0.169, 0.282, d),
            day_mix(0.220, 0.361, d),
            maps_vis,
        ];
        let arterial_casing_col = [
            day_mix(0.392, 0.118, d),
            day_mix(0.455, 0.161, d),
            day_mix(0.545, 0.231, d),
            day_mix(0.25, 0.34, d) * maps_vis,
        ];
        let arterial_core_col = [
            day_mix(0.278, 0.482, d),
            day_mix(0.337, 0.553, d),
            day_mix(0.420, 0.651, d),
            maps_vis,
        ];
        let route_glow_col = [
            day_mix(0.145, 0.114, d),
            day_mix(0.388, 0.306, d),
            day_mix(0.922, 0.847, d),
            day_mix(0.35, 0.42, d) * maps_vis,
        ];
        let route_core_col = [
            day_mix(0.376, 0.576, d),
            day_mix(0.647, 0.773, d),
            day_mix(0.980, 0.992, d),
            maps_vis,
        ];
        let route_filament_col = [
            day_mix(0.729, 1.0, d),
            day_mix(0.902, 1.0, d),
            day_mix(0.992, 1.0, d),
            0.92 * maps_vis,
        ];

        // Smooth continuous zoom scale factor in [1.0, 2.0) relative to integer cull zoom
        let cull_z = m.camera_zoom_f32.floor().clamp(11.0, 17.0);
        let zoom_scale = 2.0_f32.powf((m.camera_zoom_f32 - cull_z).clamp(0.0, 1.0));
        let ax = 400.0f32;
        let ay = 480.0 * m.anchor_y_frac;

        let tbt_active = matches!(
            m.guidance_state,
            MapGuidanceUiState::Navigating
                | MapGuidanceUiState::OffRoute
                | MapGuidanceUiState::Arrived
        );

        // 3. Emit back-to-front vector cartography primitives from zero-alloc ViewportFrame
        if let Some(vf) = map_frame {
            for prim in &vf.primitives {
                let raw_verts = vf.primitive_vertices(prim);
                if raw_verts.is_empty() {
                    continue;
                }
                self.map_pts_scratch.clear();
                for sv in raw_verts.iter().take(512) {
                    let sx = ax + (sv.x - ax) * zoom_scale;
                    let sy = ay + (sv.y - ay) * zoom_scale;
                    self.map_pts_scratch.push((sx, sy));
                }
                let pts = self.map_pts_scratch.as_slice();
                match (prim.layer, prim.kind) {
                    (FeatureLayer::Water, GeometryKind::Polygon) => {
                        self.ribbons.push_filled_polygon(pts, water_col);
                    }
                    (FeatureLayer::Park, GeometryKind::Polygon) => {
                        self.ribbons.push_filled_polygon(pts, park_col);
                    }
                    (FeatureLayer::Road, GeometryKind::Polyline) => {
                        let w = (prim.width_px * 0.55)
                            .clamp(day_mix(1.6, 1.8, d), day_mix(2.2, 2.5, d));
                        self.ribbons.push_map_polyline(pts, w, None, road_col, true);
                    }
                    (FeatureLayer::Arterial, GeometryKind::Polyline) => {
                        let w = (prim.width_px * 0.80)
                            .clamp(day_mix(3.2, 3.5, d), day_mix(4.4, 4.6, d));
                        self.ribbons.push_map_polyline(
                            pts,
                            w + 2.0,
                            None,
                            arterial_casing_col,
                            true,
                        );
                        self.ribbons
                            .push_map_polyline(pts, w, None, arterial_core_col, true);
                    }
                    (FeatureLayer::RouteOverlay, GeometryKind::Polyline) => {
                        // Outer feathered cobalt glow (11.5 px) + cobalt-ice core (4.4 px) + filament,
                        // all with silky circular corner joins (zero V-notches on 90° turns!)
                        self.ribbons
                            .push_map_polyline(pts, 11.5, Some(0.52), route_glow_col, true);
                        self.ribbons
                            .push_map_polyline(pts, 4.4, None, route_core_col, true);
                        self.ribbons
                            .push_map_polyline(pts, 2.0, None, route_filament_col, true);
                    }
                    _ => {}
                }
            }

            // 4. Layer 5: 18 px hard-floor MSDF street & landmark labels with 4-corner obsidian halo
            //    shadow (zero extra draw calls!) + 2D MSDF AABB de-overlap so labels stay razor-crisp
            //    even over backlit water and bright cobalt route ribbons!
            let label_shadow = [0.0, 0.0, 0.0, 0.90 * alpha];
            let mut placed_boxes = [(0.0f32, 0.0f32, 0.0f32, 0.0f32); 32];
            let mut placed_count = 0usize;
            // Two-pass priority: Arterials & Landmarks first, then local Roads/Parks/Water
            for pass in 0..2 {
                for lbl in &vf.labels {
                    if placed_count >= placed_boxes.len() {
                        break;
                    }
                    let is_primary =
                        matches!(lbl.layer, FeatureLayer::Arterial | FeatureLayer::Label);
                    if (pass == 0) != is_primary {
                        continue;
                    }
                    let text = lbl.as_str();
                    if text.is_empty() {
                        continue;
                    }
                    let lx = ax + (lbl.x - ax) * zoom_scale;
                    let ly = ay + (lbl.y - ay) * zoom_scale;
                    // Respect quiet edge HUD safe zones so labels never collide with chrome
                    if !(56.0..=706.0).contains(&lx) || !(72.0..=410.0).contains(&ly) {
                        continue;
                    }
                    if tbt_active && lx < 484.0 && ly < 162.0 {
                        continue;
                    }
                    let half_w = self
                        .text
                        .measure_width(text, FontWeight::Regular, 20.0)
                        .min(230.0)
                        * 0.5
                        + 10.0;
                    let half_h = 14.5f32;
                    let (x0, y0, x1, y1) = (lx - half_w, ly - half_h, lx + half_w, ly + half_h);
                    if x0 < 20.0 || x1 > 716.0 {
                        continue;
                    }
                    // Keep the white vehicle chevron cleanly unobstructed by map labels
                    if m.show_vehicle_cursor
                        && x0 < m.vehicle_screen_x + 26.0
                        && x1 > m.vehicle_screen_x - 26.0
                        && y0 < m.vehicle_screen_y + 26.0
                        && y1 > m.vehicle_screen_y - 26.0
                    {
                        continue;
                    }
                    let mut overlaps = false;
                    for &(bx0, by0, bx1, by1) in &placed_boxes[..placed_count] {
                        if x0 < bx1 && x1 > bx0 && y0 < by1 && y1 > by0 {
                            overlaps = true;
                            break;
                        }
                    }
                    if overlaps {
                        continue;
                    }
                    // Atomic 5-pass (4 halo + 1 fg) glyph budget guard: never starve TBT/Top Bar/
                    // Confirm Overlay text and never emit partial halo-only map labels (#24 P1-1).
                    let used_glyphs =
                        (self.vbo_text_ring.frame_verts() + self.text.vertices().len()) / 6;
                    if !map_label_fits_glyph_budget(used_glyphs, text, 5) {
                        continue;
                    }
                    placed_boxes[placed_count] = (x0, y0, x1, y1);
                    placed_count += 1;

                    let fg_col = if is_primary {
                        [
                            day_mix(0.824, 0.945, d),
                            day_mix(0.863, 0.961, d),
                            day_mix(0.910, 0.976, d),
                            day_mix(0.90, 0.96, d) * alpha,
                        ]
                    } else {
                        // Backlit TN-LVDS calibrated landmark/water/park label (#8CA3BD @ 0.80 Night)
                        [
                            day_mix(0.549, 0.796, d),
                            day_mix(0.639, 0.835, d),
                            day_mix(0.741, 0.882, d),
                            day_mix(0.80, 0.90, d) * alpha,
                        ]
                    };
                    for &(ox, oy) in &[(-1.2, -1.0), (1.2, -1.0), (-1.2, 1.3), (1.3, 1.3)] {
                        self.text.push_truncated(
                            text,
                            230.0,
                            lx + ox,
                            ly + oy,
                            FontWeight::Regular,
                            20.0,
                            TextAlign::Center,
                            label_shadow,
                        );
                    }
                    self.text.push_truncated(
                        text,
                        230.0,
                        lx,
                        ly,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Center,
                        fg_col,
                    );
                }
            }
        }

        // 5. Vehicle Cursor (ONLY when GPS fix is valid; anchored at (400, 326) when following!)
        if m.show_vehicle_cursor {
            self.ribbons.push_vehicle_chevron(
                m.vehicle_screen_x,
                m.vehicle_screen_y,
                m.vehicle_rel_heading_deg.to_radians(),
                maps_vis,
            );
        }

        // 6. Quiet Edge HUD (Zero Boxes / Zero Pills!)
        // 6a. Top 0..64 px feathered obsidian gradient (0.78 -> 0.0) under unified Top Bar
        self.ribbons.push_gradient_rect(
            0.0,
            0.0,
            SCREEN_W as f32,
            64.0,
            [0.0, 0.0, 0.0, 0.78 * maps_vis],
            [0.0, 0.0, 0.0, 0.0],
        );

        // 6b. Active Turn-by-Turn Banner (ONLY when Navigating / OffRoute / Arrived — zero free-drive chrome!)
        if tbt_active {
            // Deep feathered upper-left obsidian shadow (zero hard card box!) so bright arterials
            // passing behind "500 ft / E Washington Ave" never compete with text legibility!
            self.ribbons.push_gaussian_aura(
                220.0,
                104.0,
                215.0,
                58.0,
                [0.0, 0.0, 0.0, 0.72 * maps_vis],
            );
            self.ribbons.push_gaussian_aura(
                205.0,
                104.0,
                148.0,
                38.0,
                [0.0, 0.0, 0.0, 0.84 * maps_vis],
            );
            match m.guidance_state {
                MapGuidanceUiState::OffRoute => {
                    self.ribbons.push_maneuver_arrow(
                        96.0,
                        104.0,
                        36.0,
                        greenlight_compositor::HudManeuver::OffRoute,
                        [0.961, 0.620, 0.043, alpha],
                    );
                    self.text.push_text(
                        "Off Route",
                        133.2,
                        92.2,
                        FontWeight::Medium,
                        30.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        "Off Route",
                        132.0,
                        91.0,
                        FontWeight::Medium,
                        30.0,
                        TextAlign::Left,
                        [0.992, 0.902, 0.541, alpha],
                    );
                    self.text.push_text(
                        "Return to highlighted route",
                        133.0,
                        127.0,
                        FontWeight::Regular,
                        23.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        "Return to highlighted route",
                        132.0,
                        126.0,
                        FontWeight::Regular,
                        23.0,
                        TextAlign::Left,
                        [0.835, 0.871, 0.914, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        248.0,
                        146.0,
                        178.0,
                        1.0,
                        3.2,
                        1.2,
                        [0.961, 0.620, 0.043, 0.72 * maps_vis],
                        36,
                    );
                }
                MapGuidanceUiState::Arrived => {
                    // Calm emerald mark (#34D399) + "Arrived" (32px Med #A7F3D0) + destination
                    self.ribbons.push_maneuver_arrow(
                        96.0,
                        104.0,
                        36.0,
                        greenlight_compositor::HudManeuver::Arrive,
                        [0.204, 0.827, 0.600, alpha],
                    );
                    self.text.push_text(
                        "Arrived",
                        133.2,
                        92.2,
                        FontWeight::Medium,
                        32.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        "Arrived",
                        132.0,
                        91.0,
                        FontWeight::Medium,
                        32.0,
                        TextAlign::Left,
                        [0.655, 0.953, 0.816, alpha],
                    );
                    let dest = if !m.destination_name.is_empty() {
                        m.destination_name.as_str()
                    } else {
                        "Destination Reached"
                    };
                    self.text.push_truncated(
                        dest,
                        340.0,
                        133.0,
                        127.0,
                        FontWeight::Regular,
                        23.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_truncated(
                        dest,
                        340.0,
                        132.0,
                        126.0,
                        FontWeight::Regular,
                        23.0,
                        TextAlign::Left,
                        [0.835, 0.871, 0.914, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        248.0,
                        146.0,
                        178.0,
                        1.0,
                        3.2,
                        1.2,
                        [0.204, 0.827, 0.600, 0.72 * maps_vis],
                        36,
                    );
                }
                _ => {
                    // Navigating: 38px cobalt maneuver arrow + 36px distance + 23px road + 2px cobalt underline
                    self.ribbons.push_maneuver_arrow(
                        96.0,
                        104.0,
                        38.0,
                        m.maneuver,
                        [0.376, 0.647, 0.980, alpha],
                    );
                    if let greenlight_compositor::HudManeuver::RoundaboutExit(exit) = m.maneuver
                        && exit > 0
                    {
                        let mut number = super::geometry::StackStr::<3>::new();
                        write!(number, "{exit}").expect("u8 fits in three digits");
                        let sx = match exit {
                            1..=9 => 1.0,
                            10..=99 => 0.69,
                            _ => 0.46,
                        };
                        self.text.push_text_scaled(
                            number.as_str(),
                            96.0,
                            104.0,
                            FontWeight::Semibold,
                            22.0,
                            TextAlign::Center,
                            [0.85, 0.94, 1.0, alpha],
                            sx,
                            1.0,
                        );
                    }
                    let dist_str = format_map_distance_imperial(m.distance_to_maneuver_m);
                    self.text.push_text(
                        dist_str.as_str(),
                        133.2,
                        91.2,
                        FontWeight::Medium,
                        36.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        dist_str.as_str(),
                        132.0,
                        90.0,
                        FontWeight::Medium,
                        36.0,
                        TextAlign::Left,
                        [1.0, 1.0, 1.0, alpha],
                    );
                    if !m.road_name.is_empty() {
                        self.text.push_truncated(
                            m.road_name.as_str(),
                            340.0,
                            133.0,
                            127.0,
                            FontWeight::Regular,
                            23.0,
                            TextAlign::Left,
                            [0.0, 0.0, 0.0, 0.85 * alpha],
                        );
                        self.text.push_truncated(
                            m.road_name.as_str(),
                            340.0,
                            132.0,
                            126.0,
                            FontWeight::Regular,
                            23.0,
                            TextAlign::Left,
                            [0.835, 0.871, 0.914, alpha],
                        );
                    }
                    self.ribbons.push_tapered_h_beam(
                        248.0,
                        146.0,
                        178.0,
                        1.0,
                        3.2,
                        1.2,
                        [0.376, 0.647, 0.980, 0.72 * maps_vis],
                        36,
                    );
                }
            }
        }

        // 6c. Bottom-Left Real Ground Scale Bar (GPS locked) OR quiet "Searching for GPS…" (No GPS)
        if m.gps_valid {
            self.ribbons
                .push_map_scale_bracket(28.0, 456.0, m.scale_bar_px, maps_vis);
            self.text.push_text(
                m.scale_bar_label.as_str(),
                29.2,
                437.2,
                FontWeight::Regular,
                22.0,
                TextAlign::Left,
                [0.0, 0.0, 0.0, 0.85 * alpha],
            );
            self.text.push_text(
                m.scale_bar_label.as_str(),
                28.0,
                436.0,
                FontWeight::Regular,
                22.0,
                TextAlign::Left,
                [0.835, 0.871, 0.914, 0.94 * alpha],
            );
        } else {
            self.text.push_text(
                "Searching for GPS…",
                29.2,
                449.2,
                FontWeight::Regular,
                22.0,
                TextAlign::Left,
                [0.0, 0.0, 0.0, 0.85 * alpha],
            );
            self.text.push_text(
                "Searching for GPS…",
                28.0,
                448.0,
                FontWeight::Regular,
                22.0,
                TextAlign::Left,
                [0.680, 0.740, 0.820, 0.94 * alpha],
            );
        }

        // 6d. Bottom-Right Minimal North Compass Needle (758, 446)
        self.ribbons.push_compass_needle(
            MAPS_COMPASS_X,
            MAPS_COMPASS_Y,
            m.camera_heading_deg.to_radians(),
            maps_vis,
        );

        // 6e. Quiet Right-Margin Single-Finger Touch Zoom ("+" at 758,212; "-" at 758,268)
        self.ribbons.push_map_zoom_controls(
            MAPS_ZOOM_X,
            MAPS_ZOOM_PLUS_Y,
            MAPS_ZOOM_MINUS_Y,
            maps_vis,
        );

        // 6f. Bottom-Center Dynamic Whisper:
        // - When panned (`recenter_w > 0.01`): center crosshair reticle + "Recenter" + cobalt underline
        // - When following & Navigating (`1.0 - recenter_w`): quiet ETA & remaining distance ("4 min · 1.2 mi")
        // - When following & YieldedToCarPlay: quiet "CarPlay Nav Active" (emerald-silver whisper)
        let follow_vis = (1.0 - m.recenter_w).clamp(0.0, 1.0) * maps_vis;
        if follow_vis > 0.02 && m.guidance_state == MapGuidanceUiState::Navigating {
            let eta_min = ((m.eta_seconds + 30) / 60).max(1);
            let rem_str = format_map_distance_imperial(m.remaining_distance_m);
            self.str_buf.clear();
            let _ = write!(self.str_buf, "{eta_min} min  ·  {}", rem_str.as_str());
            self.ribbons.push_gaussian_aura(
                400.0,
                450.0,
                112.0,
                22.0,
                [0.0, 0.0, 0.0, 0.62 * follow_vis],
            );
            self.text.push_text(
                self.str_buf.as_str(),
                401.2,
                450.2,
                FontWeight::Regular,
                23.0,
                TextAlign::Center,
                [0.0, 0.0, 0.0, 0.85 * follow_vis * ui_vis],
            );
            self.text.push_text(
                self.str_buf.as_str(),
                400.0,
                449.0,
                FontWeight::Regular,
                23.0,
                TextAlign::Center,
                [0.835, 0.871, 0.914, 0.95 * follow_vis * ui_vis],
            );
        } else if follow_vis > 0.02 && m.guidance_state == MapGuidanceUiState::YieldedToCarPlay {
            self.ribbons.push_gaussian_aura(
                400.0,
                450.0,
                118.0,
                20.0,
                [0.0, 0.0, 0.0, 0.56 * follow_vis],
            );
            self.text.push_text(
                "CarPlay Nav Active",
                401.2,
                450.2,
                FontWeight::Regular,
                22.0,
                TextAlign::Center,
                [0.0, 0.0, 0.0, 0.85 * follow_vis * ui_vis],
            );
            self.text.push_text(
                "CarPlay Nav Active",
                400.0,
                449.0,
                FontWeight::Regular,
                22.0,
                TextAlign::Center,
                [0.655, 0.953, 0.816, 0.86 * follow_vis * ui_vis],
            );
        }

        if m.recenter_w > 0.01 {
            let rw = (m.recenter_w * maps_vis).clamp(0.0, 1.0);
            self.ribbons.push_recenter_reticle(400.0, 240.0, rw);
            self.ribbons
                .push_gaussian_aura(400.0, 448.0, 84.0, 24.0, [0.0, 0.0, 0.0, 0.62 * rw]);
            self.text.push_text(
                "Recenter",
                MAPS_RECENTER_X + 1.2,
                MAPS_RECENTER_Y + 1.2,
                FontWeight::Medium,
                23.0,
                TextAlign::Center,
                [0.0, 0.0, 0.0, 0.85 * rw * ui_vis],
            );
            self.text.push_text(
                "Recenter",
                MAPS_RECENTER_X,
                MAPS_RECENTER_Y,
                FontWeight::Medium,
                23.0,
                TextAlign::Center,
                [0.729, 0.902, 0.992, rw * ui_vis],
            );
            self.ribbons.push_tapered_h_beam(
                MAPS_RECENTER_X,
                MAPS_RECENTER_Y + 19.0,
                64.0,
                1.2,
                3.6,
                1.2,
                [0.576, 0.773, 0.992, 0.78 * rw],
                28,
            );
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }
}
