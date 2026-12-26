//! Turn-by-turn geometry for the map overlay.
use core::f32::consts::PI;

use greenlight_compositor::HudManeuver;

use super::RibbonBatcher;

impl RibbonBatcher {
    /// Draw on a 38 px grid. A mirrored path keeps either handedness at the same optical weight.
    pub fn push_maneuver_arrow(
        &mut self,
        cx: f32,
        cy: f32,
        size: f32,
        maneuver: HudManeuver,
        color: [f32; 4],
    ) {
        if color[3] <= 0.005 || size <= 0.0 {
            return;
        }
        use HudManeuver::*;
        let s = size / 38.0;
        let hand = if matches!(
            maneuver,
            Left | KeepLeft | SlightLeft | SharpLeft | MergeLeft | UTurnLeft
        ) {
            -1.0
        } else {
            1.0
        };
        let x = |v: f32| cx + hand * s * v;
        let y = |v: f32| cy + s * v;
        let stroke = 4.4 * s;
        let muted = [color[0], color[1], color[2], color[3] * 0.46];
        // Short concave shoulders leave the shaft visible right up to the point.
        let head = |r: &mut Self, tx: f32, ty: f32, ux: f32, uy: f32| {
            let at = |d: f32, v: f32| (x(tx - d * ux - v * uy), y(ty - d * uy + v * ux));
            let points = [at(0.0, 0.0), at(10.3, 7.3), at(8.7, 0.0), at(10.3, -7.3)];
            r.push_convex_poly(&points, color);
            for (p, q) in points.iter().zip(points.iter().cycle().skip(1)) {
                r.push_segment(p.0, p.1, q.0, q.1, s * 1.35, color, true);
            }
        };
        let diag = std::f32::consts::FRAC_1_SQRT_2;
        match maneuver {
            Straight => {
                self.push_segment(cx, y(15.0), cx, y(-10.0), stroke, color, true);
                head(self, 0.0, -17.0, 0.0, -1.0);
            }
            KeepLeft | KeepRight => {
                // A fork separates a keep instruction from a single gentle turn.
                self.begin_path(x(-11.5), y(-12.0), muted);
                self.path_line_to(x(-3.2), y(-3.7), muted);
                self.path_quad_to(cx, y(-0.5), cx, y(5.5), 6, muted);
                self.stroke_path(stroke * 0.82, false, true);
                self.begin_path(cx, y(15.0), color);
                self.path_line_to(cx, y(6.0), color);
                self.path_quad_to(cx, y(-0.4), x(4.0), y(-4.4), 7, color);
                self.path_line_to(x(9.0), y(-9.4), color);
                self.stroke_path(stroke, false, true);
                head(self, 14.0, -14.4, diag, -diag);
            }
            SlightLeft | SlightRight => {
                self.begin_path(x(-8.8), y(15.0), color);
                self.path_line_to(x(-8.8), y(6.8), color);
                self.path_quad_to(x(-8.8), y(1.8), x(-4.3), y(-2.7), 7, color);
                self.path_line_to(x(4.2), y(-11.2), color);
                self.stroke_path(stroke, false, true);
                head(self, 9.0, -16.0, diag, -diag);
            }
            Left | Right => {
                self.begin_path(x(-11.0), y(14.5), color);
                self.path_line_to(x(-11.0), y(1.0), color);
                self.path_quad_to(x(-11.0), y(-7.0), x(-3.0), y(-7.0), 8, color);
                self.path_line_to(x(9.5), y(-7.0), color);
                self.stroke_path(stroke, false, true);
                head(self, 16.0, -7.0, 1.0, 0.0);
            }
            SharpLeft | SharpRight => {
                self.begin_path(x(-11.5), y(14.0), color);
                self.path_line_to(x(-11.5), y(-5.0), color);
                self.path_cubic_to(
                    x(-11.5),
                    y(-14.0),
                    x(-4.8),
                    y(-16.8),
                    x(1.4),
                    y(-10.6),
                    13,
                    color,
                );
                self.path_line_to(x(10.0), y(-2.0), color);
                self.stroke_path(stroke, false, true);
                head(self, 15.0, 3.0, diag, diag);
            }
            MergeLeft | MergeRight => {
                // The existing lane stays subdued. The entering lane curves into it.
                self.push_segment(x(6.0), y(15.0), x(6.0), y(-4.0), stroke * 0.84, muted, true);
                self.begin_path(x(-11.0), y(15.0), color);
                self.path_cubic_to(x(-11.0), y(3.0), x(6.0), y(3.0), x(6.0), y(-8.4), 14, color);
                self.path_line_to(x(6.0), y(-10.0), color);
                self.stroke_path(stroke, false, true);
                head(self, 6.0, -17.0, 0.0, -1.0);
            }
            UTurnLeft | UTurnRight => {
                self.begin_path(x(-11.0), y(15.0), color);
                self.path_line_to(x(-11.0), y(-5.5), color);
                self.path_cubic_to(
                    x(-11.0),
                    y(-18.5),
                    x(7.5),
                    y(-18.5),
                    x(7.5),
                    y(-5.5),
                    20,
                    color,
                );
                self.path_line_to(x(7.5), y(6.4), color);
                self.stroke_path(stroke, false, true);
                head(self, 7.5, 13.4, 0.0, 1.0);
            }
            RoundaboutExit(exit) => {
                // Three circulating arrows enclose the exit number without assigning an exit bearing.
                let radius = if (1..=9).contains(&exit) { 16.4 } else { 18.0 };
                for i in 0..3 {
                    let end = -PI * 0.5 + (i as f32) * PI * 2.0 / 3.0;
                    let begin = end + PI * 2.0 / 3.0 - 0.245;
                    self.push_arc_stroke(
                        cx,
                        cy,
                        radius * s,
                        begin,
                        end + 0.29,
                        3.0 * s,
                        color,
                        15,
                        true,
                    );
                    let pt = |a: f32, r: f32| (x(r * a.cos()), y(r * a.sin()));
                    let p = pt(end, radius);
                    let l = pt(end + 0.455, radius - 3.8);
                    let r = pt(end + 0.39, radius + 4.2);
                    self.push_convex_poly(&[p, l, r], color);
                    self.push_segment(p.0, p.1, l.0, l.1, s, color, true);
                    self.push_segment(p.0, p.1, r.0, r.1, s, color, true);
                }
            }
            Arrive => {
                self.begin_path(cx, y(16.0), color);
                self.path_cubic_to(
                    x(-4.0),
                    y(11.0),
                    x(-12.3),
                    y(3.0),
                    x(-12.3),
                    y(-4.3),
                    12,
                    color,
                );
                self.path_cubic_to(
                    x(-12.3),
                    y(-20.1),
                    x(12.3),
                    y(-20.1),
                    x(12.3),
                    y(-4.3),
                    18,
                    color,
                );
                self.path_cubic_to(x(12.3), y(3.0), x(4.0), y(11.0), cx, y(16.0), 12, color);
                self.stroke_path(3.7 * s, false, true);
                self.push_disc(cx, y(-4.3), s * 4.4, color);
            }
            OffRoute => {
                // A broken course and a warning mark, without a false turn instruction.
                self.push_arc_stroke(
                    x(-12.0),
                    y(11.8),
                    4.4 * s,
                    0.0,
                    2.0 * PI,
                    s * 3.1,
                    color,
                    20,
                    false,
                );
                self.begin_path(x(-12.0), y(7.4), color);
                self.path_line_to(x(-12.0), y(5.6), color);
                self.path_cubic_to(
                    x(-12.0),
                    y(-4.3),
                    x(1.0),
                    y(-3.0),
                    x(1.0),
                    y(-14.6),
                    14,
                    color,
                );
                self.stroke_path(s * 3.7, false, true);
                for i in 0..3 {
                    let h = -1.5 - 7.0 * i as f32;
                    self.push_segment(x(-12.0), y(h), x(-12.0), y(h - 2.0), 3.0 * s, muted, true);
                }
                self.push_segment(x(12.0), y(-8.0), x(12.0), y(4.0), 4.35 * s, color, true);
                self.push_disc(x(12.0), y(12.2), 2.65 * s, color);
            }
        }
    }
}
