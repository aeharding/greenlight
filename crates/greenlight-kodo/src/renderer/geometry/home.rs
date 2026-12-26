//! Home emblems drawn from the scroll position, including reversible transitions on drag.
use core::f32::consts::PI;

use super::{RibbonBatcher, smoothstep};
use crate::state::{HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_VEHICLE, MORPH_N};

impl RibbonBatcher {
    fn push_play_mark(&mut self, vertices: [(f32, f32); 3], ink: [f32; 4]) {
        self.push_convex_poly(&vertices, ink);
        for i in 0..3 {
            let (x0, y0) = vertices[i];
            let (x1, y1) = vertices[(i + 1) % 3];
            self.push_segment(x0, y0, x1, y1, 1.42, ink, true);
        }
    }

    /// A shared two-tone pointer for the compass and the last part of the radio transition.
    fn push_home_pointer(
        &mut self,
        top: (f32, f32),
        right: (f32, f32),
        notch: (f32, f32),
        left: (f32, f32),
        alpha: f32,
    ) {
        let light = [1.0, 1.0, 1.0, alpha];
        let shade = [1.0, 1.0, 1.0, 0.82 * alpha];
        self.push_flat_tri(top, right, notch, shade);
        self.push_flat_tri(top, notch, left, light);
        for (u, v, col) in [
            (top, right, shade),
            (right, notch, shade),
            (top, left, light),
            (left, notch, light),
        ] {
            self.push_segment(u.0, u.1, v.0, v.1, 1.08, col, true);
        }
    }

    /// One reversible geometry for CarPlay ↔ FM ↔ Maps. The USB wave is a separate source.
    pub(in crate::renderer) fn push_radio_transition(
        &mut self,
        cx: f32,
        cy: f32,
        pos: f32,
        t: f32,
        alpha: f32,
    ) {
        let scale = 1.0 + (1.4 * t).sin() * 0.025;
        let white = |a: f32| [1.0, 1.0, 1.0, alpha * a];
        let from_play = pos <= HOME_STOP_FM as f32;
        let travel = if from_play {
            pos
        } else {
            HOME_STOP_MAPS as f32 - pos
        };
        let u = smoothstep(0.0, 1.0, travel);
        let mix = |a: f32, b: f32| a + (b - a) * u;
        let center = cy - 4.65 * u * scale;
        let outer_radius = scale * mix(if from_play { 20.0 } else { 19.6 }, 20.2);
        let line = mix(2.40, 2.52);
        let inner = smoothstep(0.27, 0.86, travel);
        for side in [0.0, PI] {
            let half = if !from_play {
                mix(0.5 * PI, 0.81)
            } else if side == 0.0 {
                0.81 * smoothstep(0.05, 0.87, travel)
            } else {
                mix(PI * 0.8, 0.81)
            };
            let vis = if from_play && side == 0.0 {
                smoothstep(0.17, 0.39, travel)
            } else {
                1.0
            };
            if half > 0.01 && vis > 0.005 {
                // At a 21 px radius a 10° segment deviates from the arc by < 0.1 px.
                // As the carrier splits, draw fewer segments in each shorter arc.
                let steps = ((half * 36.0 / PI).ceil() as usize).max(3);
                self.push_arc_glow(
                    cx,
                    center,
                    outer_radius,
                    side - half,
                    side + half,
                    6.6,
                    0.44,
                    white(0.21 * vis),
                    steps,
                );
                self.push_arc_stroke(
                    cx,
                    center,
                    outer_radius,
                    side - half,
                    side + half,
                    line,
                    white(vis * mix(1.0, 0.82)),
                    steps,
                    true,
                );
            }
            if inner > 0.005 {
                let r = scale * (17.0 - 4.95 * inner);
                let h = 0.775 * inner;
                self.push_arc_stroke(
                    cx,
                    center,
                    r,
                    side - h,
                    side + h,
                    2.65,
                    white(inner),
                    9,
                    true,
                );
            }
        }

        // The play or navigation tip contracts to the transmitter before the legs open.
        let core = smoothstep(0.0, 0.62, travel);
        let extent = scale * (1.0 - core);
        let p = |x: f32, y: f32| (cx + x * extent, center + y * extent);
        let bright = white(1.0);
        if core < 0.99 {
            if from_play {
                self.push_play_mark([p(-4.41, -8.41), p(10.12, 0.0), p(-4.41, 8.41)], bright);
            } else {
                self.push_home_pointer(
                    p(0.0, -11.2),
                    p(9.0, 9.2),
                    p(0.0, 4.7),
                    p(-9.0, 9.2),
                    alpha * (1.0 - core * core),
                );
            }
        }
        let tower = smoothstep(0.34, 0.98, travel);
        if tower > 0.005 {
            let foot = scale * tower;
            for sign in [-1.0, 1.0] {
                self.begin_path(cx, center, white(tower));
                self.path_quad_to(
                    cx + 2.55 * foot * sign,
                    center + 13.2 * foot,
                    cx + 8.9 * foot * sign,
                    center + 23.4 * foot,
                    6,
                    white(tower),
                );
                self.stroke_path(2.72, false, true);
            }
            let bridge = smoothstep(0.67, 1.0, travel);
            if bridge > 0.01 {
                self.begin_path(cx - 4.95 * foot, center + 17.6 * foot, white(0.80 * bridge));
                self.path_quad_to(
                    cx,
                    center + 15.2 * foot,
                    cx + 4.95 * foot,
                    center + 17.6 * foot,
                    8,
                    white(0.80 * bridge),
                );
                self.stroke_path(2.25, false, false);
            }
        }
        if core > 0.005 {
            self.push_radial_glow(cx, center, 13.0, 0.23, white(0.29 * core));
            self.push_disc(cx, center, 4.1 * scale * core, bright);
        }
    }

    /// Home 48-point twin-contour morphing focal glyph at `(cx, cy)` with subtle breathing scale & glow.
    ///
    /// During mid-drag morphs (`home_scroll` off an integer stop), crumpled or hairpin-reversing
    /// segments where a closed contour transitions into an open wave softly feather down so
    /// mid-morph strokes stay silky without crossover spikes or bright additive knots.
    #[allow(clippy::too_many_arguments)]
    pub fn push_morphing_glyph(
        &mut self,
        glyph_a: &[[f32; 2]; MORPH_N + 1],
        glyph_b: &[[f32; 2]; MORPH_N + 1],
        cx: f32,
        cy: f32,
        home_scroll: f32,
        alpha: f32,
        t_sec: f32,
    ) {
        if alpha <= 0.03 {
            return;
        }
        let compass_to_car =
            (HOME_STOP_MAPS as f32..HOME_STOP_VEHICLE as f32).contains(&home_scroll);
        let phase = smoothstep(HOME_STOP_MAPS as f32, HOME_STOP_VEHICLE as f32, home_scroll);
        let vehicle = if compass_to_car {
            smoothstep(0.32, 0.96, phase)
        } else {
            1.0 - smoothstep(0.0, 0.47, (home_scroll - HOME_STOP_VEHICLE as f32).abs())
        };
        let maps = 1.0 - smoothstep(0.0, 0.43, (home_scroll - HOME_STOP_MAPS as f32).abs());
        let scale = 1.37 * (1.0 + (t_sec * 1.4).sin() * 0.025);
        let mid_morph = ((home_scroll - home_scroll.round()).abs() * 2.0).clamp(0.0, 1.0);

        let push_contour = |this: &mut Self,
                            pts: &[[f32; 2]; MORPH_N + 1],
                            base_alpha: f32,
                            half_w: f32,
                            falloff: f32| {
            this.pts_scratch.clear();
            let n = pts.len();
            for i in 0..n {
                let x = cx + pts[i][0] * scale;
                let y = cy + pts[i][1] * scale;
                let mut damp = 1.0f32;
                if mid_morph > 0.01 && !compass_to_car {
                    // Measure local segment length & turn cosine to softly dissolve hairpin/knot kinks
                    let (ax, ay) = if i > 0 {
                        (
                            (pts[i][0] - pts[i - 1][0]) * scale,
                            (pts[i][1] - pts[i - 1][1]) * scale,
                        )
                    } else {
                        (
                            (pts[1][0] - pts[0][0]) * scale,
                            (pts[1][1] - pts[0][1]) * scale,
                        )
                    };
                    let (bx, by) = if i + 1 < n {
                        (
                            (pts[i + 1][0] - pts[i][0]) * scale,
                            (pts[i + 1][1] - pts[i][1]) * scale,
                        )
                    } else {
                        (ax, ay)
                    };
                    let la = (ax * ax + ay * ay).sqrt();
                    let lb = (bx * bx + by * by).sqrt();
                    let seg_len = la.min(lb);
                    let len_w = smoothstep(0.35, 1.55, seg_len);
                    let dot_t = if la > 1e-4 && lb > 1e-4 {
                        (ax * bx + ay * by) / (la * lb)
                    } else {
                        -1.0
                    };
                    let turn_w = smoothstep(-0.25, 0.55, dot_t);
                    // Feather the open/closing seam near u=0 and u=1 during mid-morph
                    let u = i as f32 / (n - 1) as f32;
                    let seam_w = smoothstep(0.0, 0.14, u) * smoothstep(1.0, 0.86, u);
                    let k = (len_w * turn_w * seam_w).clamp(0.0, 1.0);
                    damp = 1.0 + (k - 1.0) * mid_morph;
                }
                this.pts_scratch
                    .push((x, y, [1.0, 1.0, 1.0, base_alpha * damp]));
            }
            this.extrude_scratch(half_w, falloff, false);
        };

        // Soft halo behind primary contour A
        push_contour(self, glyph_a, alpha * 0.24, 7.8 - 3.9 * vehicle, 0.39);
        let carplay = 1.0 - smoothstep(0.0, 0.34, home_scroll.abs());
        let carrier_width = if compass_to_car {
            1.78 + 0.21 * phase
        } else {
            2.35 - 0.62 * carplay - 0.57 * maps - 0.36 * vehicle
        };
        push_contour(
            self,
            glyph_a,
            alpha * (0.94 + 0.06 * (carplay + maps + vehicle)),
            carrier_width,
            -0.28,
        );
        if carplay > 0.01 {
            let at = |v: [f32; 2]| (cx + scale * v[0], cy + scale * v[1]);
            let ink = [1.0, 1.0, 1.0, alpha * carplay];
            for v in [glyph_a[0], glyph_a[MORPH_N]] {
                let (x, y) = at(v);
                self.push_disc(x, y, 1.25, ink);
            }
            let vertices = [
                at(glyph_b[0]),
                at(glyph_b[MORPH_N / 3]),
                at(glyph_b[MORPH_N * 2 / 3]),
            ];
            self.push_play_mark(vertices, ink);
        }
        if compass_to_car {
            let at = |x: f32, y: f32| {
                (
                    cx + scale * x,
                    cy + scale * (5.3 * phase + y * (1.0 - phase)),
                )
            };
            let span = 6.57 + 1.13 * phase;
            self.push_home_pointer(
                at(0.0, -8.18),
                at(span, 6.72),
                at(0.0, 3.4),
                at(-span, 6.72),
                alpha * (1.0 - smoothstep(0.65, 0.99, phase)),
            );
            let sill = alpha * 0.83 * smoothstep(0.6, 0.96, phase);
            self.push_segment(
                cx - 7.7 * scale,
                cy + 5.25 * scale,
                cx + 7.7 * scale,
                cy + 5.25 * scale,
                2.4,
                [1.0, 1.0, 1.0, sill],
                false,
            );
        } else {
            // Secondary ribbon and the wheel rings fade separately at the ends of the morph.
            push_contour(
                self,
                glyph_b,
                alpha * (0.68 + 0.15 * vehicle) * (1.0 - carplay) * (1.0 - maps),
                1.85,
                -0.30,
            );
            if maps > 0.005 {
                let at = |i: usize| (cx + scale * glyph_b[i][0], cy + scale * glyph_b[i][1]);
                let quarter = MORPH_N / 4;
                self.push_home_pointer(
                    at(0),
                    at(quarter),
                    at(2 * quarter),
                    at(3 * quarter),
                    alpha * maps,
                );
            }
        }
        if vehicle > 0.01 {
            let ink = [1.0, 1.0, 1.0, alpha * 0.86 * vehicle];
            for x in [-11.55, 11.55] {
                self.push_arc_stroke(
                    cx + scale * x,
                    cy + 5.3 * scale,
                    3.85 * scale * (0.50 + 0.50 * vehicle),
                    0.0,
                    2.0 * PI,
                    2.20,
                    ink,
                    24,
                    false,
                );
            }
        }
    }
}
