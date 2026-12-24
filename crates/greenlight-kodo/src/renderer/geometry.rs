//! Zero-allocation geometry-tight ribbon, glow, vector-glyph, and stack-string builders.
//!
//! Strictly obeys Rule 06: pre-allocates its vertex buffer ONCE at init (`MAX_RIBBON_VERTS`),
//! extruding tight triangle-strip meshes right around every luminous curve (<12% screen fill)
//! instead of evaluating full-screen fragment SDF loops on the Vivante GC2000.

use core::fmt::{self, Write};
use std::f32::consts::PI;

use greenlight_compositor::HudManeuver;

use crate::state::{
    AudioStream, KodoFrameState, MORPH_N, VOL_ARC_CX, VOL_ARC_CY, VOL_ARC_HALF_ANGLE,
    VOL_ARC_RADIUS, VOL_ARC_STROKE_W, VOL_ICON_SIZE, VOL_ICON_X, VOL_ICON_Y, VolHudPhase,
    ease_in_cubic_01, ease_in_out_cubic_01, ease_out_cubic_01, ease_out_quart_01,
    perceptual_volume_taper,
};
use crate::tokens::{
    COLOR_SLATE_MUTE_DAY, COLOR_SLATE_MUTE_NIGHT, RGB_OBSIDIAN_CUSHION, RGB_PEARL_INK, RGB_WHITE,
    rgba,
};

/// Choreographed Concept #7 Sculpted Right Crescent motion channels (exact `design-volume/index.html`
/// 280 ms Kodo Crescent Ignition & 320 ms Kodo Eclipse Retract curves).
#[derive(Debug, Clone, Copy, Default)]
pub struct Concept7Motion {
    pub veil_a: f32,
    pub veil_reach: f32,
    pub arc_a: f32,
    pub arc_unfurl: f32,
    pub arc_x: f32,
    pub orb_a: f32,
    pub orb_spark: f32,
    pub icon_a: f32,
    pub icon_x: f32,
    pub icon_scale: f32,
}

impl Concept7Motion {
    #[inline]
    pub fn any_visible(&self) -> bool {
        self.veil_a > 0.005 || self.arc_a > 0.005 || self.orb_a > 0.005 || self.icon_a > 0.005
    }

    #[inline]
    pub fn scale_alpha(mut self, mul: f32) -> Self {
        let m = mul.clamp(0.0, 1.0);
        self.veil_a *= m;
        self.arc_a *= m;
        self.orb_a *= m;
        self.icon_a *= m;
        self
    }
}

/// Evaluate exact Concept #7 choreography channels for `(phase, anim_t)`.
/// If `phase == Hidden` while `fallback_alpha > 0.015` (synthetic unit-test frames), falls back
/// gracefully to settled `Shown` scaled by `fallback_alpha`.
pub fn concept7_motion(phase: VolHudPhase, anim_t: f32, fallback_alpha: f32) -> Concept7Motion {
    let t = anim_t.clamp(0.0, 1.0);
    match phase {
        VolHudPhase::Hidden => {
            if fallback_alpha > 0.015 {
                let a = fallback_alpha.clamp(0.0, 1.0);
                Concept7Motion {
                    veil_a: a,
                    veil_reach: 1.0,
                    arc_a: a,
                    arc_unfurl: 1.0,
                    arc_x: 0.0,
                    orb_a: a,
                    orb_spark: 0.0,
                    icon_a: a,
                    icon_x: 0.0,
                    icon_scale: 1.0,
                }
            } else {
                Concept7Motion {
                    arc_x: 24.0,
                    icon_x: 16.0,
                    icon_scale: 0.90,
                    ..Concept7Motion::default()
                }
            }
        }
        VolHudPhase::Shown => Concept7Motion {
            veil_a: 1.0,
            veil_reach: 1.0,
            arc_a: 1.0,
            arc_unfurl: 1.0,
            arc_x: 0.0,
            orb_a: 1.0,
            orb_spark: 0.0,
            icon_a: 1.0,
            icon_x: 0.0,
            icon_scale: 1.0,
        },
        VolHudPhase::Entering => {
            let icon_e = ease_out_quart_01(smoothstep(0.18, 0.90, t));
            Concept7Motion {
                veil_a: ease_out_cubic_01(t / 0.70),
                veil_reach: ease_out_cubic_01(t),
                arc_a: ease_out_cubic_01(t / 0.48),
                arc_unfurl: ease_in_out_cubic_01(smoothstep(0.06, 0.92, t)),
                arc_x: (1.0 - ease_out_quart_01(t)) * 22.0,
                orb_a: ease_out_cubic_01(t / 0.24),
                orb_spark: ((t / 0.46).clamp(0.0, 1.0) * PI).sin() * 0.85,
                icon_a: ease_out_cubic_01(smoothstep(0.20, 0.84, t)),
                icon_x: (1.0 - icon_e) * 16.0,
                icon_scale: 0.90 + 0.10 * icon_e,
            }
        }
        VolHudPhase::Exiting => {
            let icon_out = ease_in_cubic_01(t / 0.48);
            Concept7Motion {
                veil_a: 1.0 - smoothstep(0.28, 1.0, t),
                veil_reach: 1.0 - ease_in_cubic_01(smoothstep(0.24, 1.0, t)),
                arc_a: 1.0 - smoothstep(0.68, 0.92, t),
                arc_unfurl: 1.0 - ease_in_out_cubic_01(smoothstep(0.10, 0.80, t)),
                arc_x: ease_in_cubic_01(smoothstep(0.20, 1.0, t)) * 24.0,
                orb_a: 1.0 - smoothstep(0.76, 1.0, t),
                orb_spark: (smoothstep(0.58, 0.94, t) * PI).sin() * 0.45,
                icon_a: 1.0 - smoothstep(0.00, 0.44, t),
                icon_x: icon_out * 14.0,
                icon_scale: 1.0 - 0.09 * icon_out,
            }
        }
    }
}

/// Night stream accent RGB matching `STREAM_PAL[*].accentRgb` in `design-volume/index.html`.
#[inline]
pub const fn concept7_night_accent(stream: AudioStream) -> [f32; 3] {
    match stream {
        AudioStream::Music => [216.0 / 255.0, 232.0 / 255.0, 250.0 / 255.0],
        AudioStream::Nav => [56.0 / 255.0, 189.0 / 255.0, 248.0 / 255.0],
        AudioStream::Phone => [52.0 / 255.0, 211.0 / 255.0, 153.0 / 255.0],
    }
}

#[inline]
const fn concept7_night_hex(stream: AudioStream) -> [f32; 3] {
    match stream {
        AudioStream::Music => [1.0, 1.0, 1.0],
        AudioStream::Nav => [125.0 / 255.0, 211.0 / 255.0, 252.0 / 255.0],
        AudioStream::Phone => [110.0 / 255.0, 231.0 / 255.0, 183.0 / 255.0],
    }
}

#[inline]
const fn concept7_pearl_hex(stream: AudioStream) -> [f32; 3] {
    match stream {
        AudioStream::Music => [15.0 / 255.0, 23.0 / 255.0, 42.0 / 255.0],
        AudioStream::Nav => [3.0 / 255.0, 105.0 / 255.0, 161.0 / 255.0],
        AudioStream::Phone => [4.0 / 255.0, 120.0 / 255.0, 87.0 / 255.0],
    }
}

#[inline]
const fn concept7_pearl_rgb(stream: AudioStream) -> [f32; 3] {
    match stream {
        AudioStream::Music => [15.0 / 255.0, 23.0 / 255.0, 42.0 / 255.0],
        AudioStream::Nav => [2.0 / 255.0, 132.0 / 255.0, 199.0 / 255.0],
        AudioStream::Phone => [5.0 / 255.0, 150.0 / 255.0, 105.0 / 255.0],
    }
}

#[inline]
fn lerp_f32(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

#[inline]
fn lerp_rgb(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [
        lerp_f32(a[0], b[0], t),
        lerp_f32(a[1], b[1], t),
        lerp_f32(a[2], b[2], t),
    ]
}

#[inline]
fn lerp_rgba(a: [f32; 4], b: [f32; 4], t: f32) -> [f32; 4] {
    [
        lerp_f32(a[0], b[0], t),
        lerp_f32(a[1], b[1], t),
        lerp_f32(a[2], b[2], t),
        lerp_f32(a[3], b[3], t),
    ]
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct RibbonVertex {
    pub x: f32,
    pub y: f32,
    pub dx: f32,
    pub dy: f32,
    pub falloff: f32,
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
}

/// Fixed-capacity stack string formatter so the 60 FPS render loop performs ZERO heap allocations.
pub struct StackStr<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackStr<N> {
    pub fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }

    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> Default for StackStr<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Write for StackStr<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        let avail = N.saturating_sub(self.len);
        let take = bytes.len().min(avail);
        // Ensure we don't split a UTF-8 codepoint if truncated
        let mut valid = take;
        while valid > 0 && core::str::from_utf8(&bytes[..valid]).is_err() {
            valid -= 1;
        }
        self.buf[self.len..self.len + valid].copy_from_slice(&bytes[..valid]);
        self.len += valid;
        Ok(())
    }
}

/// Pre-allocated triangle vertex batcher for all Kodo luminous ribbons, glows, discs, icons,
/// and offline vector map cartography (zero heap allocations per frame).
pub struct RibbonBatcher {
    verts: Vec<RibbonVertex>,
    /// Reusable scratch for curve/map polylines (pre-allocated to `MAX_VERTICES_PER_FEATURE = 512`).
    pts_scratch: Vec<(f32, f32, [f32; 4])>,
    /// Reusable index ring for zero-alloc ear-clipping polygon triangulation (Water & Parks).
    poly_idx_scratch: Vec<u16>,
}

impl RibbonBatcher {
    pub fn new(max_verts: usize) -> Self {
        Self {
            verts: Vec::with_capacity(max_verts),
            pts_scratch: Vec::with_capacity(512),
            poly_idx_scratch: Vec::with_capacity(512),
        }
    }

    pub fn clear(&mut self) {
        self.verts.clear();
    }

    pub fn vertices(&self) -> &[RibbonVertex] {
        &self.verts
    }

    #[inline]
    fn push_quad(
        &mut self,
        tl: RibbonVertex,
        tr: RibbonVertex,
        bl: RibbonVertex,
        br: RibbonVertex,
    ) {
        if self.verts.len() + 6 <= self.verts.capacity() {
            self.verts.extend_from_slice(&[tl, bl, tr, tr, bl, br]);
        }
    }

    #[inline]
    fn push_flat_tri(&mut self, a: (f32, f32), b: (f32, f32), c: (f32, f32), color: [f32; 4]) {
        if self.verts.len() + 3 <= self.verts.capacity() {
            let mk = |(x, y): (f32, f32)| RibbonVertex {
                x,
                y,
                dx: 0.0,
                dy: 0.0,
                falloff: 0.0,
                r: color[0],
                g: color[1],
                b: color[2],
                a: color[3],
            };
            self.verts.extend_from_slice(&[mk(a), mk(b), mk(c)]);
        }
    }

    /// Solid or vertical-gradient quad (`falloff = 0.0`).
    pub fn push_gradient_rect(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        top_col: [f32; 4],
        bot_col: [f32; 4],
    ) {
        self.push_trapezoid_grad((x0, y0), (x1, y0), (x0, y1), (x1, y1), top_col, bot_col);
    }

    /// Solid or linearly-interpolated trapezoid quad (`falloff = 0.0`, zero heap allocations).
    pub fn push_trapezoid_grad(
        &mut self,
        tl_xy: (f32, f32),
        tr_xy: (f32, f32),
        bl_xy: (f32, f32),
        br_xy: (f32, f32),
        top_col: [f32; 4],
        bot_col: [f32; 4],
    ) {
        let mk = |(x, y): (f32, f32), c: [f32; 4]| RibbonVertex {
            x,
            y,
            dx: 0.0,
            dy: 0.0,
            falloff: 0.0,
            r: c[0],
            g: c[1],
            b: c[2],
            a: c[3],
        };
        self.push_quad(
            mk(tl_xy, top_col),
            mk(tr_xy, top_col),
            mk(bl_xy, bot_col),
            mk(br_xy, bot_col),
        );
    }

    /// Four-corner interpolated quad (`falloff = 0.0`, zero heap allocations) for 2D feathered
    /// silk washes that melt smoothly to `0.0` alpha along both vertical and horizontal edges.
    #[allow(clippy::too_many_arguments)]
    pub fn push_quad_4col(
        &mut self,
        tl_xy: (f32, f32),
        tr_xy: (f32, f32),
        bl_xy: (f32, f32),
        br_xy: (f32, f32),
        tl_col: [f32; 4],
        tr_col: [f32; 4],
        bl_col: [f32; 4],
        br_col: [f32; 4],
    ) {
        let mk = |(x, y): (f32, f32), c: [f32; 4]| RibbonVertex {
            x,
            y,
            dx: 0.0,
            dy: 0.0,
            falloff: 0.0,
            r: c[0],
            g: c[1],
            b: c[2],
            a: c[3],
        };
        self.push_quad(
            mk(tl_xy, tl_col),
            mk(tr_xy, tr_col),
            mk(bl_xy, bl_col),
            mk(br_xy, br_col),
        );
    }

    /// Anti-aliased crisp filled circle (`z = -aa_norm`).
    pub fn push_disc(&mut self, cx: f32, cy: f32, radius: f32, color: [f32; 4]) {
        if radius <= 0.05 || color[3] <= 0.002 {
            return;
        }
        let pad = radius + 1.5;
        let inv = pad / radius;
        let aa = -(0.65 / radius).clamp(0.04, 0.24);
        let mk = |ox: f32, oy: f32| RibbonVertex {
            x: cx + ox * pad,
            y: cy + oy * pad,
            dx: ox * inv,
            dy: oy * inv,
            falloff: aa,
            r: color[0],
            g: color[1],
            b: color[2],
            a: color[3],
        };
        self.push_quad(mk(-1.0, -1.0), mk(1.0, -1.0), mk(-1.0, 1.0), mk(1.0, 1.0));
    }

    /// Radial exponential glow (`exp(-length(px) * rate)`), clamped tightly to `max_radius`.
    pub fn push_radial_glow(
        &mut self,
        cx: f32,
        cy: f32,
        max_radius: f32,
        rate: f32,
        color: [f32; 4],
    ) {
        if max_radius <= 0.5 || color[3] <= 0.002 {
            return;
        }
        let eff_falloff = (rate * max_radius).max(0.01);
        let mk = |ox: f32, oy: f32| RibbonVertex {
            x: cx + ox * max_radius,
            y: cy + oy * max_radius,
            dx: ox,
            dy: oy,
            falloff: eff_falloff,
            r: color[0],
            g: color[1],
            b: color[2],
            a: color[3],
        };
        self.push_quad(mk(-1.0, -1.0), mk(1.0, -1.0), mk(-1.0, 1.0), mk(1.0, 1.0));
    }

    /// Elliptical Gaussian aura (`exp(-((dx/rx)^2 + (dy/ry)^2))`) in a tight bounding quad.
    pub fn push_gaussian_aura(&mut self, cx: f32, cy: f32, rx: f32, ry: f32, color: [f32; 4]) {
        if rx <= 1.0 || ry <= 1.0 || color[3] <= 0.002 {
            return;
        }
        // 2.15 sigma reaches exp(-4.62) ~= 0.0098 (< 0.5/255 for 0.17 glow auras) and feathers
        // smoothly to exact 0.0 across [1.60, 2.15] in RIBBON_FRAG (-37% GC2000 fillrate vs 2.70!).
        const SIGMA: f32 = 2.15;
        let hw = rx * SIGMA;
        let hh = ry * SIGMA;
        let mk = |ox: f32, oy: f32| RibbonVertex {
            x: cx + ox * hw,
            y: cy + oy * hh,
            dx: ox * SIGMA,
            dy: oy * SIGMA,
            falloff: -2.0, // -z - 1.0 == 1.0 => exp(-dot(xy, xy))
            r: color[0],
            g: color[1],
            b: color[2],
            a: color[3],
        };
        self.push_quad(mk(-1.0, -1.0), mk(1.0, -1.0), mk(-1.0, 1.0), mk(1.0, 1.0));
    }

    /// Extrude a tight luminous polyline ribbon from `pts_scratch` with half-width `half_w`
    /// and exponential falloff `rate` (`exp(-|perp_px| * rate)`), or AA solid stroke if `rate < 0`.
    fn extrude_scratch(&mut self, half_w: f32, falloff: f32, closed: bool) {
        let n = self.pts_scratch.len();
        if n < 2 || half_w <= 0.05 {
            return;
        }
        let seg_count = if closed { n } else { n - 1 };
        let d_edge = 1.0f32;
        let eff_falloff = if falloff > 0.0 {
            (falloff * half_w).max(0.01)
        } else {
            falloff
        };

        // Compute smooth miter/average normals at each vertex
        let mut prev_l = RibbonVertex::default();
        let mut prev_r = RibbonVertex::default();
        let mut first_l = RibbonVertex::default();
        let mut first_r = RibbonVertex::default();

        for i in 0..n {
            let (x, y, col) = self.pts_scratch[i];
            let (tx, ty) = if closed {
                let (px, py, _) = self.pts_scratch[(i + n - 1) % n];
                let (nx, ny, _) = self.pts_scratch[(i + 1) % n];
                (nx - px, ny - py)
            } else if i == 0 {
                let (nx, ny, _) = self.pts_scratch[1];
                (nx - x, ny - y)
            } else if i + 1 == n {
                let (px, py, _) = self.pts_scratch[i - 1];
                (x - px, y - py)
            } else {
                let (px, py, _) = self.pts_scratch[i - 1];
                let (nx, ny, _) = self.pts_scratch[i + 1];
                (nx - px, ny - py)
            };
            let len = (tx * tx + ty * ty).sqrt().max(1e-4);
            let nx = -ty / len;
            let ny = tx / len;

            let vl = RibbonVertex {
                x: x + nx * half_w,
                y: y + ny * half_w,
                dx: d_edge,
                dy: 0.0,
                falloff: eff_falloff,
                r: col[0],
                g: col[1],
                b: col[2],
                a: col[3],
            };
            let vr = RibbonVertex {
                x: x - nx * half_w,
                y: y - ny * half_w,
                dx: -d_edge,
                dy: 0.0,
                falloff: eff_falloff,
                r: col[0],
                g: col[1],
                b: col[2],
                a: col[3],
            };

            if i == 0 {
                first_l = vl;
                first_r = vr;
            } else {
                self.push_quad(prev_l, vl, prev_r, vr);
            }
            prev_l = vl;
            prev_r = vr;
        }
        if closed && seg_count == n {
            self.push_quad(prev_l, first_l, prev_r, first_r);
        }
    }

    /// Draw a single anti-aliased line segment with optional rounded end caps.
    #[allow(clippy::too_many_arguments)]
    pub fn push_segment(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        width: f32,
        color: [f32; 4],
        round_caps: bool,
    ) {
        if color[3] <= 0.002 {
            return;
        }
        let half_w = (width * 0.5 + 0.85).max(1.0);
        let aa = -(0.85 / half_w).clamp(0.08, 0.35);
        self.pts_scratch.clear();
        self.pts_scratch.push((x0, y0, color));
        self.pts_scratch.push((x1, y1, color));
        self.extrude_scratch(half_w, aa, false);
        if round_caps {
            let r = width * 0.5;
            self.push_disc(x0, y0, r, color);
            self.push_disc(x1, y1, r, color);
        }
    }

    /// Draw a single segment whose alpha/color linearly interpolates from `col0` to `col1`.
    #[allow(clippy::too_many_arguments)]
    pub fn push_segment_grad(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        width: f32,
        col0: [f32; 4],
        col1: [f32; 4],
    ) {
        if col0[3] <= 0.002 && col1[3] <= 0.002 {
            return;
        }
        let half_w = (width * 0.5 + 0.85).max(1.0);
        let aa = -(0.85 / half_w).clamp(0.08, 0.35);
        self.pts_scratch.clear();
        self.pts_scratch.push((x0, y0, col0));
        self.pts_scratch.push((x1, y1, col1));
        self.extrude_scratch(half_w, aa, false);
    }

    /// Draw an anti-aliased polyline with optional closing & rounded end caps (zero alloc).
    pub fn push_polyline(
        &mut self,
        pts: &[(f32, f32)],
        width: f32,
        color: [f32; 4],
        closed: bool,
        round_caps: bool,
    ) {
        if pts.len() < 2 || color[3] <= 0.002 {
            return;
        }
        let half_w = (width * 0.5 + 0.85).max(1.0);
        let aa = -(0.85 / half_w).clamp(0.08, 0.35);
        self.pts_scratch.clear();
        let cap = self.pts_scratch.capacity();
        for &(x, y) in pts.iter().take(cap) {
            self.pts_scratch.push((x, y, color));
        }
        self.extrude_scratch(half_w, aa, closed);
        if round_caps && !closed {
            let r = width * 0.5;
            if let (Some(&(x0, y0)), Some(&(x1, y1))) = (pts.first(), pts.last()) {
                self.push_disc(x0, y0, r, color);
                self.push_disc(x1, y1, r, color);
            }
        }
    }

    /// Begin a zero-allocation vector path in `pts_scratch` (supports line, quad & cubic Bézier).
    pub fn begin_path(&mut self, x: f32, y: f32, color: [f32; 4]) {
        self.pts_scratch.clear();
        if self.pts_scratch.len() < self.pts_scratch.capacity() {
            self.pts_scratch.push((x, y, color));
        }
    }

    /// Append a straight segment to the active vector path in `pts_scratch` (zero alloc).
    pub fn path_line_to(&mut self, x: f32, y: f32, color: [f32; 4]) {
        if self.pts_scratch.len() < self.pts_scratch.capacity() {
            self.pts_scratch.push((x, y, color));
        }
    }

    /// Append a sampled quadratic Bézier curve from the last path point to `(x, y)` (zero alloc).
    #[allow(clippy::too_many_arguments)]
    pub fn path_quad_to(
        &mut self,
        cx: f32,
        cy: f32,
        x: f32,
        y: f32,
        steps: usize,
        color: [f32; 4],
    ) {
        let Some(&(x0, y0, _)) = self.pts_scratch.last() else {
            self.begin_path(x, y, color);
            return;
        };
        let steps = steps.max(1);
        for i in 1..=steps {
            if self.pts_scratch.len() >= self.pts_scratch.capacity() {
                break;
            }
            let t = i as f32 / steps as f32;
            let mt = 1.0 - t;
            let px = mt * mt * x0 + 2.0 * mt * t * cx + t * t * x;
            let py = mt * mt * y0 + 2.0 * mt * t * cy + t * t * y;
            self.pts_scratch.push((px, py, color));
        }
    }

    /// Append a sampled cubic Bézier curve from the last path point to `(x, y)` (zero alloc).
    #[allow(clippy::too_many_arguments)]
    pub fn path_cubic_to(
        &mut self,
        c1x: f32,
        c1y: f32,
        c2x: f32,
        c2y: f32,
        x: f32,
        y: f32,
        steps: usize,
        color: [f32; 4],
    ) {
        let Some(&(x0, y0, _)) = self.pts_scratch.last() else {
            self.begin_path(x, y, color);
            return;
        };
        let steps = steps.max(1);
        for i in 1..=steps {
            if self.pts_scratch.len() >= self.pts_scratch.capacity() {
                break;
            }
            let t = i as f32 / steps as f32;
            let mt = 1.0 - t;
            let mt2 = mt * mt;
            let t2 = t * t;
            let px = mt2 * mt * x0 + 3.0 * mt2 * t * c1x + 3.0 * mt * t2 * c2x + t2 * t * x;
            let py = mt2 * mt * y0 + 3.0 * mt2 * t * c1y + 3.0 * mt * t2 * c2y + t2 * t * y;
            self.pts_scratch.push((px, py, color));
        }
    }

    /// Stroke the active `pts_scratch` path with anti-aliased constant width (zero alloc).
    pub fn stroke_path(&mut self, width: f32, closed: bool, round_caps: bool) {
        if self.pts_scratch.len() < 2 {
            return;
        }
        let half_w = (width * 0.5 + 0.85).max(1.0);
        let aa = -(0.85 / half_w).clamp(0.08, 0.35);
        self.extrude_scratch(half_w, aa, closed);
        if round_caps && !closed {
            let r = width * 0.5;
            if let (Some(&(x0, y0, c0)), Some(&(x1, y1, c1))) =
                (self.pts_scratch.first(), self.pts_scratch.last())
            {
                self.push_disc(x0, y0, r, c0);
                self.push_disc(x1, y1, r, c1);
            }
        }
    }

    /// Stroke the active `pts_scratch` path as an exponential-falloff luminous ribbon (zero alloc).
    pub fn stroke_path_glow(&mut self, half_w: f32, falloff_rate: f32, closed: bool) {
        if self.pts_scratch.len() < 2 {
            return;
        }
        self.extrude_scratch(half_w, falloff_rate, closed);
    }

    /// Draw an anti-aliased circular arc stroke (`start_ang -> end_ang` radians, zero alloc).
    #[allow(clippy::too_many_arguments)]
    pub fn push_arc_stroke(
        &mut self,
        cx: f32,
        cy: f32,
        radius: f32,
        start_ang: f32,
        end_ang: f32,
        width: f32,
        color: [f32; 4],
        steps: usize,
        round_caps: bool,
    ) {
        if radius <= 0.5 || color[3] <= 0.002 || steps < 2 {
            return;
        }
        let closed = (end_ang - start_ang).abs() >= core::f32::consts::TAU - 1e-3;
        let max_steps = self.pts_scratch.capacity().saturating_sub(1);
        let n = steps.min(max_steps);
        let half_w = (width * 0.5 + 0.85).max(1.0);
        let aa = -(0.85 / half_w).clamp(0.08, 0.35);
        self.pts_scratch.clear();
        let count = if closed { n } else { n + 1 };
        for i in 0..count {
            let u = i as f32 / n as f32;
            let ang = start_ang + (end_ang - start_ang) * u;
            let (s, c) = ang.sin_cos();
            self.pts_scratch
                .push((cx + c * radius, cy + s * radius, color));
        }
        self.extrude_scratch(half_w, aa, closed);
        if round_caps && !closed {
            let r = width * 0.5;
            let (s0, c0) = start_ang.sin_cos();
            let (s1, c1) = end_ang.sin_cos();
            self.push_disc(cx + c0 * radius, cy + s0 * radius, r, color);
            self.push_disc(cx + c1 * radius, cy + s1 * radius, r, color);
        }
    }

    /// Draw a luminous exponential-falloff circular arc glow (zero alloc).
    #[allow(clippy::too_many_arguments)]
    pub fn push_arc_glow(
        &mut self,
        cx: f32,
        cy: f32,
        radius: f32,
        start_ang: f32,
        end_ang: f32,
        half_w: f32,
        falloff_rate: f32,
        color: [f32; 4],
        steps: usize,
    ) {
        if radius <= 0.5 || color[3] <= 0.002 || steps < 2 {
            return;
        }
        let closed = (end_ang - start_ang).abs() >= core::f32::consts::TAU - 1e-3;
        let max_steps = self.pts_scratch.capacity().saturating_sub(1);
        let n = steps.min(max_steps);
        self.pts_scratch.clear();
        let count = if closed { n } else { n + 1 };
        for i in 0..count {
            let u = i as f32 / n as f32;
            let ang = start_ang + (end_ang - start_ang) * u;
            let (s, c) = ang.sin_cos();
            self.pts_scratch
                .push((cx + c * radius, cy + s * radius, color));
        }
        self.extrude_scratch(half_w, falloff_rate, closed);
    }

    /// Draw a flat-filled convex polygon fan (e.g. lightning bolt, simple icons; zero alloc).
    pub fn push_convex_poly(&mut self, pts: &[(f32, f32)], color: [f32; 4]) {
        if pts.len() < 3 || color[3] <= 0.002 {
            return;
        }
        let p0 = pts[0];
        for i in 1..(pts.len() - 1) {
            self.push_flat_tri(p0, pts[i], pts[i + 1], color);
        }
    }

    /// Draw a filled rounded rectangle using flat triangles + 4 corner quarter-fans (zero alloc).
    pub fn push_rounded_rect_fill(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        radius: f32,
        color: [f32; 4],
    ) {
        if x1 <= x0 || y1 <= y0 || color[3] <= 0.002 {
            return;
        }
        let r = radius.clamp(0.0, ((x1 - x0) * 0.5).min((y1 - y0) * 0.5));
        if r <= 0.5 {
            self.push_gradient_rect(x0, y0, x1, y1, color, color);
            return;
        }
        // Center core + left/right strips
        self.push_gradient_rect(x0 + r, y0, x1 - r, y1, color, color);
        self.push_gradient_rect(x0, y0 + r, x0 + r, y1 - r, color, color);
        self.push_gradient_rect(x1 - r, y0 + r, x1, y1 - r, color, color);
        // 4 corner quarter-fans
        let corners = [
            (x1 - r, y0 + r, -PI * 0.5, 0.0),
            (x1 - r, y1 - r, 0.0, PI * 0.5),
            (x0 + r, y1 - r, PI * 0.5, PI),
            (x0 + r, y0 + r, PI, PI * 1.5),
        ];
        const SEGS: usize = 6;
        for (ccx, ccy, a0, a1) in corners {
            let mut prev = (ccx + a0.cos() * r, ccy + a0.sin() * r);
            for s in 1..=SEGS {
                let ang = a0 + (a1 - a0) * (s as f32 / SEGS as f32);
                let cur = (ccx + ang.cos() * r, ccy + ang.sin() * r);
                self.push_flat_tri((ccx, ccy), prev, cur, color);
                prev = cur;
            }
        }
    }

    /// Draw an anti-aliased rounded rectangle outline (zero alloc).
    #[allow(clippy::too_many_arguments)]
    pub fn push_rounded_rect_stroke(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        radius: f32,
        width: f32,
        color: [f32; 4],
    ) {
        if x1 <= x0 || y1 <= y0 || color[3] <= 0.002 {
            return;
        }
        let r = radius.clamp(0.0, ((x1 - x0) * 0.5).min((y1 - y0) * 0.5));
        let half_w = (width * 0.5 + 0.85).max(1.0);
        let aa = -(0.85 / half_w).clamp(0.08, 0.35);
        self.pts_scratch.clear();
        let corners = [
            (x1 - r, y0 + r, -PI * 0.5, 0.0),
            (x1 - r, y1 - r, 0.0, PI * 0.5),
            (x0 + r, y1 - r, PI * 0.5, PI),
            (x0 + r, y0 + r, PI, PI * 1.5),
        ];
        const SEGS: usize = 6;
        for (ccx, ccy, a0, a1) in corners {
            for s in 0..=SEGS {
                let ang = a0 + (a1 - a0) * (s as f32 / SEGS as f32);
                self.pts_scratch
                    .push((ccx + ang.cos() * r, ccy + ang.sin() * r, color));
            }
        }
        self.extrude_scratch(half_w, aa, true);
    }

    /// Draw a luminous tapered horizontal filament (Settings depth hairlines, focus beams, preset beam).
    #[allow(clippy::too_many_arguments)]
    pub fn push_tapered_h_beam(
        &mut self,
        cx: f32,
        y: f32,
        span_radius: f32,
        taper_power: f32,
        half_w: f32,
        falloff_rate: f32,
        color: [f32; 4],
        steps: usize,
    ) {
        let steps = steps.min(self.pts_scratch.capacity().saturating_sub(1));
        if color[3] <= 0.002 || steps < 2 {
            return;
        }
        let x0 = (cx - span_radius * 1.9).max(0.0);
        let x1 = (cx + span_radius * 1.9).min(800.0);
        self.pts_scratch.clear();
        for i in 0..=steps {
            let u = i as f32 / steps as f32;
            let x = x0 + (x1 - x0) * u;
            let nx = (x - cx) / span_radius;
            let taper = (-nx * nx * taper_power).exp();
            self.pts_scratch
                .push((x, y, [color[0], color[1], color[2], color[3] * taper]));
        }
        self.extrude_scratch(half_w, falloff_rate, false);
    }

    /// Draw a luminous tapered vertical filament (B3 Confirm / USB overlay spatial divider).
    #[allow(clippy::too_many_arguments)]
    pub fn push_tapered_v_beam(
        &mut self,
        x: f32,
        cy: f32,
        span_radius: f32,
        taper_power: f32,
        half_w: f32,
        falloff_rate: f32,
        color: [f32; 4],
        steps: usize,
    ) {
        let steps = steps.min(self.pts_scratch.capacity().saturating_sub(1));
        if color[3] <= 0.002 || steps < 2 || span_radius <= 0.5 {
            return;
        }
        let y0 = (cy - span_radius * 1.9).max(0.0);
        let y1 = (cy + span_radius * 1.9).min(480.0);
        self.pts_scratch.clear();
        for i in 0..=steps {
            let u = i as f32 / steps as f32;
            let y = y0 + (y1 - y0) * u;
            let ny = (y - cy) / span_radius;
            let taper = (-ny * ny * taper_power).exp();
            self.pts_scratch
                .push((x, y, [color[0], color[1], color[2], color[3] * taper]));
        }
        self.extrude_scratch(half_w, falloff_rate, false);
    }

    /// Draw the signature Home 3D Curved Horizon Line + soft mist + emerald CarPlay arrival shimmer
    /// + subtle cobalt meridian tint when near Stop 2 (Offline Maps), in a single ribbon pair!
    #[allow(clippy::too_many_arguments)]
    pub fn push_home_horizon(
        &mut self,
        bg_z: f32,
        cobalt_tint: f32,
        col_a: [f32; 3],
        cp_wave: f32,
        ripple: f32,
        vis: f32,
        day_boost: f32,
    ) {
        if vis <= 0.005 {
            return;
        }
        const STEPS: usize = 40;
        let curve_drop = 19.0 * (1.0 - bg_z * 0.45);
        let has_cp_pulse = (-0.25..=1.25).contains(&cp_wave);
        let cobalt = cobalt_tint.clamp(0.0, 1.0);

        // Precompute column (x, y, taper) once instead of evaluating exp() twice on ARMv7.
        let mut cols = [(0.0f32, 0.0f32, 0.0f32); STEPS + 1];
        for (i, slot) in cols.iter_mut().enumerate() {
            let x = 20.0 + (760.0 * i as f32) / STEPS as f32;
            let hnx = (x - 400.0) / 350.0;
            let y = 266.0 + hnx * hnx * curve_drop;
            let taper = (-hnx * hnx * 1.85).exp();
            *slot = (x, y, taper);
        }

        // 1. Soft atmospheric horizon mist ribbon (24px half-width preserves core 0..16.3px identically)
        let base_mr = (col_a[0] + 0.28).min(1.0);
        let base_mg = (col_a[1] + 0.28).min(1.0);
        let base_mb = (col_a[2] + 0.28).min(1.0);
        let cob_mist_mix = cobalt * 0.42;
        let mr = base_mr + (0.42 - base_mr) * cob_mist_mix;
        let mg = base_mg + (0.70 - base_mg) * cob_mist_mix;
        let mb = base_mb + (0.98 - base_mb) * cob_mist_mix;
        let mist_gain = 0.14 * (1.0 + 0.35 * cobalt) * day_boost * vis;

        self.pts_scratch.clear();
        for &(x, y, taper) in &cols {
            self.pts_scratch
                .push((x, y, [mr, mg, mb, taper * mist_gain]));
        }
        self.extrude_scratch(19.0, 0.085, false);

        // 2. Razor-crisp 1.57 px FWHM luminous core line + emerald CarPlay arrival shimmer pulse
        let cob_core_mix = cobalt * 0.34;
        let cr_base = 0.95 + (0.42 - 0.95) * cob_core_mix;
        let cg_base = 0.97 + (0.70 - 0.97) * cob_core_mix;
        let cb_base = 1.00 + (0.98 - 1.00) * cob_core_mix;
        let core_gain = (0.62 + 0.20 * ripple) * (1.0 + 0.14 * cobalt) * day_boost;

        self.pts_scratch.clear();
        for &(x, y, taper) in &cols {
            let cp_pulse = if has_cp_pulse {
                let d = (x / 800.0 - cp_wave) / 0.09;
                (-d * d).exp()
            } else {
                0.0
            };
            let mix_t = cp_pulse * 0.85;
            let r = cr_base + (0.32 - cr_base) * mix_t;
            let g = cg_base + (0.96 - cg_base) * mix_t;
            let b = cb_base + (0.62 - cb_base) * mix_t;
            let a = (taper * core_gain + cp_pulse * 0.72) * vis;
            self.pts_scratch.push((x, y, [r, g, b, a.min(1.0)]));
        }
        // Issue #19 real-glass 133-PPI LVDS anti-aliasing: ~1.57 px FWHM (2*ln(2)/0.88)
        // eliminates scanline beading along the shallow parabola while staying razor-delicate.
        self.extrude_scratch(5.0, 0.88, false);
    }

    /// Ignition Wake / Issue #58 ACC-OFF Horizon Exhale pinpoint starlight spark + horizon line.
    ///
    /// - Wake (`exhaling == false`): pinpoint starlight at `(400, 240)` rises to `y = 266` and
    ///   draws the curved horizon outward.
    /// - ACC-OFF Exhale (`exhaling == true`): stays anchored on `y = 266`, collapsing the curved
    ///   horizon filament symmetrically inward into a serene pinpoint starlight ember at `(400, 266)`.
    pub fn push_wake_spark(&mut self, wake: f32, exhaling: bool) {
        let max_wake = if exhaling { 0.985 } else { 0.96 };
        if wake <= 0.005 || wake >= max_wake {
            return;
        }
        let w = wake.clamp(0.0, 1.0);
        if exhaling {
            let cy = 266.0f32;
            // Coincident handoff from the receding 3D Home horizon (which fades out over 0.94..0.58)
            // into a single inward-collapsing filament centered on (400, 266) — zero double horizon!
            let wake_len = (350.0 * smoothstep(0.04, 0.76, w)).max(2.0);
            let line_fade = smoothstep(0.02, 0.22, w) * (1.0 - smoothstep(0.62, 0.88, w)) * 0.82;
            if line_fade > 0.01 && wake_len > 4.0 {
                let steps = 40usize;
                let curve_drop = 18.4 * smoothstep(0.06, 0.76, w);
                self.pts_scratch.clear();
                for i in 0..=steps {
                    let wnx = -1.6 + 3.2 * (i as f32 / steps as f32);
                    let x = 400.0 + wnx * wake_len;
                    let y = cy + wnx * wnx * curve_drop;
                    let a = (-wnx * wnx * 1.9).exp() * line_fade;
                    self.pts_scratch.push((x, y, [0.95, 0.97, 1.0, a]));
                }
                self.extrude_scratch(5.0, 1.12, false);
            }
            let ember_a = (smoothstep(0.0, 0.22, w) * smoothstep(0.84, 0.26, w)).clamp(0.0, 1.0);
            if ember_a > 0.005 {
                self.push_radial_glow(400.0, cy, 46.0, 0.12, [0.95, 0.97, 1.0, ember_a * 0.88]);
                self.push_disc(
                    400.0,
                    cy,
                    2.6 * smoothstep(0.02, 0.26, w),
                    [1.0, 1.0, 1.0, ember_a],
                );
            }
            return;
        }

        let s0 = smoothstep(0.0, 0.72, w);
        let cy = 240.0 + (266.0 - 240.0) * s0;
        let spark_a = (w * PI).sin();
        self.push_radial_glow(400.0, cy, 42.0, 0.14, [0.95, 0.97, 1.0, spark_a.min(1.0)]);

        let wake_len = (350.0 * smoothstep(0.04, 0.88, w)).max(2.0);
        let line_fade = (1.0 - smoothstep(0.65, 0.96, w)) * 0.65;
        if line_fade > 0.01 && wake_len > 4.0 {
            let steps = 40usize;
            self.pts_scratch.clear();
            for i in 0..=steps {
                let wnx = -1.6 + 3.2 * (i as f32 / steps as f32);
                let x = 400.0 + wnx * wake_len;
                let y = cy + wnx * wnx * 19.0;
                let a = (-wnx * wnx * 1.9).exp() * line_fade;
                self.pts_scratch.push((x, y, [0.95, 0.97, 1.0, a]));
            }
            self.extrude_scratch(5.0, 1.28, false);
        }
    }

    /// Stop 0: CarPlay upper wireless carrier arcs (3 continuously expanding seamless ribbons
    /// around `(400, 206)`, #60c — zero 4.0 s wrap seam!).
    pub fn push_carplay_carrier_arcs(
        &mut self,
        col_a: [f32; 3],
        t_sec: f32,
        weight: f32,
        day_boost: f32,
    ) {
        if weight <= 0.01 {
            return;
        }
        let rgb = [
            (col_a[0] + 0.32).min(1.0),
            (col_a[1] + 0.32).min(1.0),
            (col_a[2] + 0.32).min(1.0),
        ];
        let steps = 28usize;
        for k in 0..3 {
            let p = (t_sec * 0.055 + (k as f32) / 3.0).rem_euclid(1.0);
            let base_rad = 68.0 + p * 168.0;
            let life_alpha =
                smoothstep(0.0, 0.22, p) * smoothstep(1.0, 0.38, p) * 0.18 * weight * day_boost;
            if life_alpha <= 0.002 {
                continue;
            }
            self.pts_scratch.clear();
            for i in 0..=steps {
                // Extend slightly below horizontal so smoothstep(0.18, -0.35, sin_a) fades both ends to 0.0
                let u = i as f32 / steps as f32;
                let ang = -PI * 1.12 + u * (PI * 1.24);
                let wave = 4.2 * (ang * 3.0 + t_sec * 0.30 - base_rad * 0.022).sin();
                let rad = base_rad + wave;
                let sin_a = ang.sin();
                let upper_mask = smoothstep(0.18, -0.35, sin_a);
                let a = life_alpha * upper_mask;
                self.pts_scratch.push((
                    400.0 + ang.cos() * rad,
                    206.0 + sin_a * rad,
                    [rgb[0], rgb[1], rgb[2], a],
                ));
            }
            self.extrude_scratch(5.2, 0.52, false);
        }
    }

    /// Stop 2: Settings brushed-titanium dual orbital rings around `(400, 206)`.
    pub fn push_settings_orbital_rings(
        &mut self,
        col_a: [f32; 3],
        t_sec: f32,
        weight: f32,
        day_boost: f32,
    ) {
        if weight <= 0.01 {
            return;
        }
        let rgb = [
            (col_a[0] + 0.34).min(1.0),
            (col_a[1] + 0.34).min(1.0),
            (col_a[2] + 0.34).min(1.0),
        ];
        let steps = 44usize;
        for (base_r, phase_sign, speed, rate, alpha_mul) in [
            (106.0f32, 1.0f32, 0.40f32, 0.65f32, 0.14f32),
            (126.0f32, -1.0f32, 0.35f32, 0.55f32, 0.10f32),
        ] {
            self.pts_scratch.clear();
            for i in 0..steps {
                let ang = (i as f32 / steps as f32) * PI * 2.0;
                let osc = if phase_sign > 0.0 {
                    (ang * 3.0 + t_sec * speed).sin()
                } else {
                    (ang * 3.0 - t_sec * speed).cos()
                };
                let rad = base_r + 5.0 * osc;
                self.pts_scratch.push((
                    400.0 + ang.cos() * rad,
                    206.0 + ang.sin() * rad,
                    [rgb[0], rgb[1], rgb[2], alpha_mul * weight * day_boost],
                ));
            }
            self.extrude_scratch(6.5, rate, true);
        }
    }

    /// 7-Strand Audio-Breathing Woven Silk Wave (shared by Home Stop 1 & FM/USB Audio screen!).
    /// Geometry-tight extruded triangle strips with per-column precomputed wave envelopes
    /// (zero redundant exp()/sin() across strands, < 71k blended px for Vivante GC2000 60fps!).
    #[allow(clippy::too_many_arguments)]
    pub fn push_woven_silk_wave(
        &mut self,
        base_y: f32,
        focus_x: f32,
        amp_scale: f32,
        t_sec: f32,
        base_rgb: [f32; 3],
        cp_wave: f32,
        alpha: f32,
    ) {
        if alpha <= 0.005 || amp_scale <= 0.005 {
            return;
        }
        const STEPS: usize = 36;
        let has_cp_pulse = (-0.25..=1.25).contains(&cp_wave);

        // Precompute per-column envelope & macro wave ONCE instead of 8x across mist + 7 strands!
        #[derive(Clone, Copy, Default)]
        struct SilkCol {
            x: f32,
            edge: f32,
            env: f32,
            macro_y: f32,
            cp_pulse: f32,
            r: f32,
            g: f32,
            b: f32,
        }
        let mut cols = [SilkCol::default(); STEPS + 1];
        for (i, slot) in cols.iter_mut().enumerate() {
            let x = 16.0 + (768.0 * i as f32) / STEPS as f32;
            let edge = smoothstep(0.0, 68.0, x) * smoothstep(800.0, 732.0, x);
            let env = 0.55 + 0.45 * (-((x - focus_x) / 210.0).powi(2)).exp();
            let macro_y = (x * 0.0155 - t_sec * 0.85).sin() * 19.0 * amp_scale * env
                + (x * 0.0085 + t_sec * 0.42).sin() * 9.0 * amp_scale;
            let cp_pulse = if has_cp_pulse {
                let d = (x / 800.0 - cp_wave) / 0.09;
                (-d * d).exp()
            } else {
                0.0
            };
            let mix_t = cp_pulse * 0.90;
            *slot = SilkCol {
                x,
                edge,
                env,
                macro_y,
                cp_pulse,
                r: base_rgb[0] + (0.72 - base_rgb[0]) * mix_t,
                g: base_rgb[1] + (0.95 - base_rgb[1]) * mix_t,
                b: base_rgb[2] + (0.84 - base_rgb[2]) * mix_t,
            };
        }

        // 1. Soft center mist ribbon underneath the 7 strands (24px half-width keeps core identical)
        let mist_gain = 0.14 * amp_scale * alpha;
        self.pts_scratch.clear();
        for c in &cols {
            self.pts_scratch.push((
                c.x,
                base_y + c.macro_y,
                [base_rgb[0], base_rgb[1], base_rgb[2], mist_gain * c.edge],
            ));
        }
        self.extrude_scratch(24.0, 0.065, false);

        // 2. 7 woven silk strands (3.1px half-width keeps 0..2.1px core identical, trims discarded outer px)
        for s in 0..7 {
            let fi = s as f32 - 3.0;
            let strand_w = 1.0 - fi.abs() * 0.17;
            let strand_gain = 0.34 * strand_w * alpha;
            let spread_mul = 5.2 * fi * amp_scale;
            let phase_off = fi * 0.14 - t_sec * 0.65;
            self.pts_scratch.clear();
            for c in &cols {
                let spread = (c.x * 0.0135 + phase_off).sin() * spread_mul * c.env;
                let a = (strand_gain * c.edge * (1.0 + c.cp_pulse * 0.85)).min(1.0);
                self.pts_scratch
                    .push((c.x, base_y + c.macro_y + spread, [c.r, c.g, c.b, a]));
            }
            self.extrude_scratch(3.1, 1.15, false);
        }
    }

    /// Evaluate the exact macro center-line Y of `push_woven_silk_wave` at `node_x` (for starlight preset nodes).
    pub fn silk_wave_y(node_x: f32, base_y: f32, focus_x: f32, amp_scale: f32, t_sec: f32) -> f32 {
        let env = 0.55 + 0.45 * (-((node_x - focus_x) / 210.0).powi(2)).exp();
        let macro_y = (node_x * 0.0155 - t_sec * 0.85).sin() * 19.0 * amp_scale * env
            + (node_x * 0.0085 + t_sec * 0.42).sin() * 9.0 * amp_scale;
        base_y + macro_y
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
                if mid_morph > 0.01 {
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
        push_contour(self, glyph_a, alpha * 0.24, 7.8, 0.39);
        // Crisp primary contour A (+16% automotive car-scale legibility)
        push_contour(self, glyph_a, alpha * 0.94, 2.35, -0.28);
        // Secondary contour B
        push_contour(self, glyph_b, alpha * 0.68, 1.85, -0.30);
    }

    /// Settings 3D Curved Horizon Ridge (`y = 126 + ridgeX^2 * 6`) + active category crest & aura.
    #[allow(clippy::too_many_arguments)]
    pub fn push_settings_ridge(
        &mut self,
        cat_x: f32,
        rail_act: f32,
        col_a: [f32; 3],
        vis: f32,
        day_boost: f32,
    ) {
        if vis <= 0.005 {
            return;
        }
        // Category glow aura above ridge
        if rail_act > 0.02 {
            self.push_gaussian_aura(
                cat_x,
                96.0,
                82.0,
                26.0,
                [
                    (col_a[0] + 0.28).min(1.0),
                    (col_a[1] + 0.28).min(1.0),
                    (col_a[2] + 0.28).min(1.0),
                    0.17 * rail_act * vis * day_boost,
                ],
            );
        }

        const STEPS: usize = 44;
        let mut cols = [(0.0f32, 0.0f32, 0.0f32); STEPS + 1];
        for (i, slot) in cols.iter_mut().enumerate() {
            let x = 22.0 + (756.0 * i as f32) / STEPS as f32;
            let rx = (x - 400.0) / 362.0;
            let y = 126.0 + rx * rx * 6.0;
            let taper = (-rx * rx * 1.85).exp();
            *slot = (x, y, taper);
        }
        // Soft mist ribbon
        let mr = (col_a[0] + 0.28).min(1.0);
        let mg = (col_a[1] + 0.28).min(1.0);
        let mb = (col_a[2] + 0.28).min(1.0);
        let mist_gain = 0.10 * day_boost * vis;
        self.pts_scratch.clear();
        for &(x, y, taper) in &cols {
            self.pts_scratch
                .push((x, y, [mr, mg, mb, taper * mist_gain]));
        }
        self.extrude_scratch(17.0, 0.088, false);

        // Crisp luminous core + active category crest
        let crest_boost = 0.42 + (1.0 - 0.42) * rail_act;
        let core_taper_gain = 0.36 + 0.16 * rail_act;
        let core_scale = day_boost * vis;
        self.pts_scratch.clear();
        for &(x, y, taper) in &cols {
            let crest = (-((x - cat_x) / 56.0).powi(2)).exp() * crest_boost;
            let a = (taper * core_taper_gain + crest) * core_scale;
            self.pts_scratch.push((x, y, [0.96, 0.98, 1.0, a.min(1.0)]));
        }
        self.extrude_scratch(4.2, 1.25, false);
    }

    /// Settings in-place 3-strand living silk inline slider + crystal crest node.
    #[allow(clippy::too_many_arguments)]
    pub fn push_inline_silk_slider(
        &mut self,
        row_y: f32,
        takeover_w: f32,
        slider_norm: f32,
        zero_norm: Option<f32>,
        t_sec: f32,
        vis: f32,
        day_boost: f32,
    ) {
        if takeover_w <= 0.01 || vis <= 0.005 {
            return;
        }
        let (sx0, sx1) = crate::layout::slider_track_bounds(takeover_w);
        let fill_x = sx0 + (sx1 - sx0) * slider_norm;
        let steps = 44usize;
        let silk_rgb = [
            0.95 + (0.70 - 0.95) * 0.42,
            0.98 + (0.96 - 0.98) * 0.42,
            1.00 + (0.84 - 1.00) * 0.42,
        ];

        for s in 0..3 {
            let fi = s as f32 - 1.0;
            self.pts_scratch.clear();
            for i in 0..=steps {
                let x = sx0 + (sx1 - sx0) * (i as f32 / steps as f32);
                let in_span =
                    smoothstep(sx0 - 6.0, sx0 + 8.0, x) * smoothstep(sx1 + 6.0, sx1 - 8.0, x);
                let lit = if let Some(zn) = zero_norm {
                    let zx = sx0 + (sx1 - sx0) * zn;
                    let lo = zx.min(fill_x);
                    let hi = zx.max(fill_x);
                    if hi - lo < 2.0 {
                        0.0
                    } else {
                        smoothstep(lo - 4.0, lo + 4.0, x) * smoothstep(hi + 4.0, hi - 4.0, x)
                    }
                } else {
                    smoothstep(fill_x + 6.0, fill_x - 4.0, x) * smoothstep(sx0 - 4.0, sx0 + 6.0, x)
                };
                let crest_env = (-((x - fill_x) / 76.0).powi(2)).exp();
                let wave = (x * 0.032 - t_sec * 1.4 + fi * 0.65).sin()
                    * (0.9 + 3.4 * crest_env)
                    * (0.45 + 0.55 * slider_norm)
                    * (1.0 - fi.abs() * 0.25);
                let spread_y = fi * (1.2 + 2.4 * crest_env) * (0.35 + 0.65 * lit);
                let ws = (1.0 - fi.abs() * 0.28) * (0.18 + 0.48 * lit);
                let a = ws * in_span * takeover_w * vis * day_boost;
                self.pts_scratch.push((
                    x,
                    row_y + wave + spread_y,
                    [silk_rgb[0], silk_rgb[1], silk_rgb[2], a],
                ));
            }
            self.extrude_scratch(3.6, 1.50, false);
        }

        // Crystal crest node + emerald halo (generous 46px radius so tail hits 0.0 well inside quad)
        let crest_y = row_y + (fill_x * 0.032 - t_sec * 1.4).sin() * 1.2;
        self.push_radial_glow(
            fill_x,
            crest_y,
            46.0,
            0.095,
            [0.45, 0.86, 0.66, 0.28 * takeover_w * vis * day_boost],
        );
        self.push_radial_glow(
            fill_x,
            crest_y,
            16.0,
            0.52,
            [
                silk_rgb[0],
                silk_rgb[1],
                silk_rgb[2],
                0.96 * takeover_w * vis * day_boost,
            ],
        );
    }

    /// Top-bar 3-arc Wi-Fi signal icon (`cx, cy, scale`).
    pub fn push_wifi_icon(&mut self, cx: f32, cy: f32, scale: f32, color: [f32; 4]) {
        if color[3] <= 0.005 {
            return;
        }
        let start_a = -PI * 0.76;
        let end_a = -PI * 0.24;
        let cy_arc = cy + 6.2 * scale;
        let width = 2.1 * scale;
        let half_w = (width * 0.5 + 0.75).max(1.0);
        let aa = -(0.75 / half_w).clamp(0.10, 0.35);

        for &(r, mul) in &[(12.2f32, 0.90f32), (8.0f32, 0.95f32), (4.1f32, 1.0f32)] {
            let rad = r * scale;
            let c = [color[0], color[1], color[2], color[3] * mul];
            self.pts_scratch.clear();
            let segs = 6usize;
            for i in 0..=segs {
                let ang = start_a + (end_a - start_a) * (i as f32 / segs as f32);
                self.pts_scratch
                    .push((cx + ang.cos() * rad, cy_arc + ang.sin() * rad, c));
            }
            self.extrude_scratch(half_w, aa, false);
        }
        // Bottom dot
        self.push_disc(cx, cy_arc - 0.5 * scale, 1.55 * scale, color);
    }

    /// Unified sub-screen top-left hairline Back chevron `<` at `(36, 34)` (+16% car-scale).
    pub fn push_back_chevron(&mut self, color: [f32; 4]) {
        let cx = crate::layout::BACK_CHEVRON_X;
        let cy = crate::layout::BACK_CHEVRON_Y;
        self.push_segment(cx + 6.0, cy - 11.5, cx - 5.5, cy, 2.8, color, true);
        self.push_segment(cx - 5.5, cy, cx + 6.0, cy + 11.5, 2.8, color, true);
    }

    /// Seamless outward semicircular round cap at `(cx, cy)` facing outward along unit `(tx, ty)`.
    /// Uses a watertight horizontal-chord triangle strip anchored directly to the base diameter
    /// `(cx ± half_w * n)` with ZERO center hub vertex (eliminating T-junction pinholes along
    /// the join with `extrude_scratch`) and ZERO overlap onto the ribbon body so translucent
    /// strokes (0.16/0.18 groove, 0.30/0.34 muted ghost, fading waves) have clean seamless tips.
    #[allow(clippy::too_many_arguments)]
    fn push_round_cap_outward(
        &mut self,
        cx: f32,
        cy: f32,
        tx: f32,
        ty: f32,
        half_w: f32,
        aa: f32,
        color: [f32; 4],
    ) {
        if half_w <= 0.1 || color[3] <= 0.002 {
            return;
        }
        let len = (tx * tx + ty * ty).sqrt().max(1e-4);
        let ux = tx / len;
        let uy = ty / len;
        let nx = -uy;
        let ny = ux;
        const CAP_RINGS: usize = 7;
        let mk = |st: f32, ct: f32| RibbonVertex {
            x: cx + (ct * ux + st * nx) * half_w,
            y: cy + (ct * uy + st * ny) * half_w,
            dx: st,
            dy: ct,
            falloff: aa,
            r: color[0],
            g: color[1],
            b: color[2],
            a: color[3],
        };
        let mut prev_l = mk(1.0, 0.0);
        let mut prev_r = mk(-1.0, 0.0);
        for k in 1..CAP_RINGS {
            let phi = (k as f32 / CAP_RINGS as f32) * (0.5 * PI);
            let (ct, st) = phi.sin_cos(); // ct: 0 -> 1 outward along u, st: 1 -> 0 along n
            let cur_l = mk(st, ct);
            let cur_r = mk(-st, ct);
            self.push_quad(prev_l, cur_l, prev_r, cur_r);
            prev_l = cur_l;
            prev_r = cur_r;
        }
        let apex = mk(0.0, 1.0);
        if self.verts.len() + 3 <= self.verts.capacity() {
            self.verts.extend_from_slice(&[prev_l, prev_r, apex]);
        }
    }

    /// Seamless AA line segment with non-overlapping outward semicircular round caps (exact
    /// HTML5 Canvas 2D `lineWidth` + `lineCap = 'round'` even at low translucency).
    #[allow(clippy::too_many_arguments)]
    fn push_segment_outward_caps(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        width: f32,
        color: [f32; 4],
    ) {
        if color[3] <= 0.002 || width <= 0.05 {
            return;
        }
        let dx = x1 - x0;
        let dy = y1 - y0;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-4 {
            return;
        }
        let aa_px = 0.75_f32;
        let half_w = (width * 0.5 + aa_px * 0.5).max(0.8);
        let aa = -(aa_px / (2.0 * half_w)).clamp(0.04, 0.28);
        self.pts_scratch.clear();
        self.pts_scratch.push((x0, y0, color));
        self.pts_scratch.push((x1, y1, color));
        self.extrude_scratch(half_w, aa, false);
        self.push_round_cap_outward(x0, y0, -dx, -dy, half_w, aa, color);
        self.push_round_cap_outward(x1, y1, dx, dy, half_w, aa, color);
    }

    /// Seamless closed mitered AA polygon outline (zero overlapping corner discs even at low alpha
    /// during Concept #7 Ignition / Eclipse Retract fades!).
    fn push_closed_polygon_stroke(&mut self, pts: &[(f32, f32)], width: f32, color: [f32; 4]) {
        let n = pts.len();
        if n < 3 || width <= 0.05 || color[3] <= 0.002 {
            return;
        }
        let aa_px = 0.75_f32;
        let half_w = (width * 0.5 + aa_px * 0.5).max(0.8);
        let aa = -(aa_px / (2.0 * half_w)).clamp(0.04, 0.28);

        let mut prev_l = RibbonVertex::default();
        let mut prev_r = RibbonVertex::default();
        let mut first_l = RibbonVertex::default();
        let mut first_r = RibbonVertex::default();

        for i in 0..n {
            let p_prev = pts[(i + n - 1) % n];
            let p = pts[i];
            let p_next = pts[(i + 1) % n];

            let mut d0x = p.0 - p_prev.0;
            let mut d0y = p.1 - p_prev.1;
            let l0 = (d0x * d0x + d0y * d0y).sqrt().max(1e-4);
            d0x /= l0;
            d0y /= l0;

            let mut d1x = p_next.0 - p.0;
            let mut d1y = p_next.1 - p.1;
            let l1 = (d1x * d1x + d1y * d1y).sqrt().max(1e-4);
            d1x /= l1;
            d1y /= l1;

            // Left normals of incoming and outgoing segments
            let n0x = -d0y;
            let n0y = d0x;
            let n1x = -d1y;
            let n1y = d1x;

            let mut bx = n0x + n1x;
            let mut by = n0y + n1y;
            let bl = (bx * bx + by * by).sqrt();
            let (mx, my, scale) = if bl < 1e-3 {
                (n1x, n1y, 1.0_f32)
            } else {
                bx /= bl;
                by /= bl;
                let denom = (bx * n1x + by * n1y).max(0.45);
                (bx, by, (1.0 / denom).min(2.1))
            };
            let off = half_w * scale;

            let vl = RibbonVertex {
                x: p.0 + mx * off,
                y: p.1 + my * off,
                dx: 1.0,
                dy: 0.0,
                falloff: aa,
                r: color[0],
                g: color[1],
                b: color[2],
                a: color[3],
            };
            let vr = RibbonVertex {
                x: p.0 - mx * off,
                y: p.1 - my * off,
                dx: -1.0,
                dy: 0.0,
                falloff: aa,
                r: color[0],
                g: color[1],
                b: color[2],
                a: color[3],
            };
            if i == 0 {
                first_l = vl;
                first_r = vr;
            } else {
                self.push_quad(prev_l, vl, prev_r, vr);
            }
            prev_l = vl;
            prev_r = vr;
        }
        self.push_quad(prev_l, first_l, prev_r, first_r);
    }

    /// Circular arc stroke with per-point color callback and seamless non-overlapping outward
    /// semicircular round caps at both ends (`a_start < a_end`).
    #[allow(clippy::too_many_arguments)]
    fn push_arc_stroke_grad<F>(
        &mut self,
        cx: f32,
        cy: f32,
        radius: f32,
        a_start: f32,
        a_end: f32,
        width: f32,
        steps: usize,
        mut color_fn: F,
    ) where
        F: FnMut(f32, f32, f32) -> [f32; 4],
    {
        let span = a_end - a_start;
        if span <= 0.002 || width <= 0.05 || steps < 2 {
            return;
        }
        let aa_px = 0.75_f32;
        let half_w = (width * 0.5 + aa_px * 0.5).max(0.8);
        let aa = -(aa_px / (2.0 * half_w)).clamp(0.04, 0.28);
        self.pts_scratch.clear();
        for i in 0..=steps {
            let u = i as f32 / steps as f32;
            let ang = a_start + span * u;
            let (sa, ca) = ang.sin_cos();
            let px = cx + ca * radius;
            let py = cy + sa * radius;
            let col = color_fn(ang, px, py);
            self.pts_scratch.push((px, py, col));
        }
        let start_pt = self.pts_scratch[0];
        let start_next = self.pts_scratch[1];
        let end_prev = self.pts_scratch[steps - 1];
        let end_pt = self.pts_scratch[steps];
        self.extrude_scratch(half_w, aa, false);
        // Use exact first/last segment chord tangents so cap base diameter vertices coincide
        // identically with `extrude_scratch` (zero wedge gap or T-junction pinhole!).
        self.push_round_cap_outward(
            start_pt.0,
            start_pt.1,
            start_pt.0 - start_next.0,
            start_pt.1 - start_next.1,
            half_w,
            aa,
            start_pt.2,
        );
        self.push_round_cap_outward(
            end_pt.0,
            end_pt.1,
            end_pt.0 - end_prev.0,
            end_pt.1 - end_prev.1,
            half_w,
            aa,
            end_pt.2,
        );
    }

    /// Smooth-rotating `24x24 px` Kodo mint-to-white (`#a7f3d0 -> #f8fafc`) luminous arc spinner
    /// with subtle `rgba(226, 232, 240, 0.12)` track (`1.25 s/rev`) for the Sculpted Crest Boot Veil.
    pub fn push_kodo_spinner(&mut self, cx: f32, cy: f32, radius: f32, elapsed_s: f32, alpha: f32) {
        let a = alpha.clamp(0.0, 1.0);
        if a <= 0.005 || radius <= 1.0 {
            return;
        }
        let tau = 2.0 * PI;
        let track_steps = 32usize;
        let track_w = (radius * (2.2 / 10.5)).max(1.2);
        let aa_px = 0.75_f32;
        let track_hw = (track_w * 0.5 + aa_px * 0.5).max(0.8);
        let track_aa = -(aa_px / (2.0 * track_hw)).clamp(0.04, 0.28);
        let track_col = [226.0 / 255.0, 232.0 / 255.0, 240.0 / 255.0, 0.12 * a];
        self.pts_scratch.clear();
        for i in 0..track_steps {
            let ang = (i as f32 / track_steps as f32) * tau;
            let (sa, ca) = ang.sin_cos();
            self.pts_scratch
                .push((cx + ca * radius, cy + sa * radius, track_col));
        }
        self.extrude_scratch(track_hw, track_aa, true);

        // 1.25 s/rev clockwise rotation; 255.7 deg (4.463 rad) sweeping mint-to-white arc.
        let spin_phase = (elapsed_s / 1.25).rem_euclid(1.0);
        let arc_span = 4.463_f32;
        let a_start = spin_phase * tau - 0.5 * PI;
        let a_end = a_start + arc_span;

        let mint_r = 167.0 / 255.0;
        let mint_g = 243.0 / 255.0;
        let mint_b = 208.0 / 255.0;
        let white_r = 248.0 / 255.0;
        let white_g = 250.0 / 255.0;
        let white_b = 252.0 / 255.0;

        // Subtle soft mint ambient halo behind the leading arc (matches SVG drop-shadow).
        let glow_w = (radius * (4.6 / 10.5)).max(2.6);
        self.push_arc_stroke_grad(cx, cy, radius, a_start, a_end, glow_w, 28, |ang, _, _| {
            let u = ((ang - a_start) / arc_span).clamp(0.0, 1.0);
            [mint_r, mint_g, mint_b, (u * u) * 0.14 * a]
        });

        // Crisp 2.06 px mint-to-white gradient arc (#a7f3d0 0% -> 55% -> #f8fafc 100%).
        let arc_w = (radius * (2.4 / 10.5)).max(1.4);
        self.push_arc_stroke_grad(cx, cy, radius, a_start, a_end, arc_w, 32, |ang, _, _| {
            let u = ((ang - a_start) / arc_span).clamp(0.0, 1.0);
            if u <= 0.55 {
                let k = u / 0.55;
                [mint_r, mint_g, mint_b, (0.52 * k) * a]
            } else {
                let k = (u - 0.55) / 0.45;
                [
                    mint_r + (white_r - mint_r) * k,
                    mint_g + (white_g - mint_g) * k,
                    mint_b + (white_b - mint_b) * k,
                    (0.52 + (0.96 - 0.52) * k) * a,
                ]
            }
        });
    }

    /// Lightweight zero-texture curved obsidian cushion for Volume HUD v2 on native dark Kodo
    /// screens (Home, Settings, FM, Maps, Standby). Replaces the 130,560-px `VOL_VEIL_FRAG` pass
    /// with ~38k silhouette-hugging ribbon pixels batched into the exact same ribbon draw call
    /// (0 texture fetches, 0 shader switches, 0 extra draw calls -> locked 60.0 fps on GC2000!).
    pub fn push_volume_native_cushion(&mut self, f: &KodoFrameState, m: &Concept7Motion) {
        if m.veil_a <= 0.005 || m.veil_reach <= 0.01 {
            return;
        }
        let acx = VOL_ARC_CX + m.arc_x;
        let acy = VOL_ARC_CY;
        let r = VOL_ARC_RADIUS;
        let a_bot = PI - VOL_ARC_HALF_ANGLE;
        let a_top = PI + VOL_ARC_HALF_ANGLE;
        let sweep = a_top - a_bot;

        let vis_norm = perceptual_volume_taper(f.vol_norm);
        let vis_mem_norm = perceptual_volume_taper(f.vol_remembered_norm);
        let a_anchor = if f.vol_muted && vis_mem_norm > 0.005 {
            a_bot + vis_mem_norm * sweep
        } else {
            a_bot + vis_norm * sweep
        };
        let pad = 0.04 * m.arc_unfurl;
        let start_a = lerp_f32(a_anchor, a_bot, m.arc_unfurl) - pad;
        let end_a = lerp_f32(a_anchor, a_top, m.arc_unfurl) + pad;

        let dark = RGB_OBSIDIAN_CUSHION;
        if (end_a - start_a) > 0.01 {
            const STEPS: usize = 20;
            self.pts_scratch.clear();
            for i in 0..=STEPS {
                let u = i as f32 / STEPS as f32;
                let ang = start_a + (end_a - start_a) * u;
                let (sa, ca) = ang.sin_cos();
                let end_fade = smoothstep(0.0, 0.14, u) * smoothstep(1.0, 0.86, u);
                self.pts_scratch.push((
                    acx + ca * r,
                    acy + sa * r,
                    rgba(dark, 0.80 * m.veil_a * end_fade),
                ));
            }
            self.extrude_scratch(21.0, 0.072, false);
        }

        // Tight circular cushion directly behind the 56px floating icon at (674, 240)
        // cleanly separates it from Home's flanking stop title or Settings right-aligned values.
        let icon_r = 42.0 * (0.65 + 0.35 * m.veil_reach);
        self.push_radial_glow(
            VOL_ICON_X + m.icon_x,
            VOL_ICON_Y,
            icon_r,
            0.050,
            rgba(dark, 0.82 * m.veil_a),
        );
    }

    /// Volume HUD v2: Macro 20px Right Crescent (pure sculptural silhouette — ZERO quarter dashes,
    /// perceptual audio taper `v^0.68`, Auto Daylight Pearl <-> Night Smoked materials):
    /// - Concentric arc `(1142 + arc_x, 240)`, `R = 404`, `aBot = PI - 0.505`, `aTop = PI + 0.505`
    ///   (spans `y = 44..436` = 392 px tall, `20.0 px` stroke with seamless outward semicircular caps).
    /// - **Daylight Pearl (`pearl_w == 1.0`)**: 100% FLAT architectural satin ink (`#0F172A` /
    ///   `#0369A1` / `#047857`, alpha `0.82 -> 1.0`), `0.18` empty groove, flush `r=10.0` cap,
    ///   Quiescent Slate `#64748B` mute, ZERO shadow/halo/center-wire!
    /// - **Night Smoked (`pearl_w == 0.0`)**: `0.16` empty track, `36px` soft outer halo, smooth
    ///   `20px` OLED blade gradient (`rgba(accent,0.56) -> hex -> #FFFFFF`, NO 2px center wire),
    ///   leading starlight bloom (`r = 19 + 5*surge`), Quiescent Slate `#94A3B8` mute.
    #[cfg(test)]
    pub fn push_volume_crescent(&mut self, f: &KodoFrameState, m: &Concept7Motion) {
        self.push_volume_crescent_with_pearl(f, m, f.vol_pearl_w);
    }

    pub fn push_volume_crescent_with_pearl(
        &mut self,
        f: &KodoFrameState,
        m: &Concept7Motion,
        pearl_w: f32,
    ) {
        if m.arc_a <= 0.005 && m.orb_a <= 0.005 {
            return;
        }
        let acx = VOL_ARC_CX + m.arc_x;
        let acy = VOL_ARC_CY;
        let r = VOL_ARC_RADIUS;
        let a_bot = PI - VOL_ARC_HALF_ANGLE;
        let a_top = PI + VOL_ARC_HALF_ANGLE;
        let sweep = a_top - a_bot;
        let thick = VOL_ARC_STROKE_W;
        let cap_r_base = thick * 0.5; // flush r = 10.0

        let pearl_w = pearl_w.clamp(0.0, 1.0);
        let night_w = 1.0 - pearl_w;
        let m_prog = f.vol_mute_s.clamp(0.0, 1.0);
        let live_vis = 1.0 - m_prog;
        let vis_norm = perceptual_volume_taper(f.vol_norm);
        let vis_mem_norm = perceptual_volume_taper(f.vol_remembered_norm);
        let surge = f.vol_energy.clamp(0.0, 1.0);

        let a_cur = a_bot + vis_norm * sweep;
        let a_mem = a_bot + vis_mem_norm * sweep;
        let a_anchor = if f.vol_muted && vis_mem_norm > 0.005 {
            a_mem
        } else {
            a_cur
        };

        let track_start = lerp_f32(a_anchor, a_bot, m.arc_unfurl);
        let track_end = lerp_f32(a_anchor, a_top, m.arc_unfurl);

        let n_hex = concept7_night_hex(f.vol_stream);
        let n_acc = concept7_night_accent(f.vol_stream);
        let p_hex = concept7_pearl_hex(f.vol_stream);
        let p_rgb = concept7_pearl_rgb(f.vol_stream);

        // 2a. Pure borderless 20px sculptural crescent track, muted slate ghost, and active blade
        if m.arc_a > 0.005 && (track_end - track_start) > 0.004 {
            let arc_a = m.arc_a;

            // Empty track groove (Pearl 0.18, Night 0.16 — zero quarter dashes, zero outer rim!)
            let groove_rgb = lerp_rgb(RGB_WHITE, RGB_PEARL_INK, pearl_w);
            let groove_a = lerp_f32(0.16, 0.18, pearl_w) * arc_a;
            let groove_steps = (((track_end - track_start) / sweep) * 36.0)
                .ceil()
                .clamp(6.0, 40.0) as usize;
            let groove_col = rgba(groove_rgb, groove_a);
            self.push_arc_stroke_grad(
                acx,
                acy,
                r,
                track_start,
                track_end,
                thick,
                groove_steps,
                |_, _, _| groove_col,
            );

            // Remembered-level quiescent neutral slate ghost arc (audio energy powered down)
            if m_prog > 0.01 && vis_mem_norm > 0.005 {
                let ghost_start = track_start.max(lerp_f32(a_mem, a_bot, m.arc_unfurl));
                let ghost_end = track_end.min(a_mem);
                if (ghost_end - ghost_start) > 0.004 {
                    let g_rgb = lerp_rgb(COLOR_SLATE_MUTE_NIGHT, COLOR_SLATE_MUTE_DAY, pearl_w);
                    let g_alpha = lerp_f32(0.30, 0.34, pearl_w) * m_prog * arc_a;
                    let g_steps = (((ghost_end - ghost_start) / sweep) * 32.0)
                        .ceil()
                        .clamp(4.0, 36.0) as usize;
                    let g_col = rgba(g_rgb, g_alpha);
                    self.push_arc_stroke_grad(
                        acx,
                        acy,
                        r,
                        ghost_start,
                        ghost_end,
                        thick,
                        g_steps,
                        |_, _, _| g_col,
                    );
                }
            }

            // Active 20px OLED Blade / Flat Architectural Ink (zero downward catch-up ghost!)
            if live_vis > 0.01 && vis_norm > 0.005 {
                let fill_start = lerp_f32(a_cur, a_bot, m.arc_unfurl);
                if (a_cur - fill_start) > 0.004 {
                    let blade_a = arc_a * live_vis;
                    let fill_steps = (((a_cur - fill_start) / sweep) * 36.0)
                        .ceil()
                        .clamp(4.0, 40.0) as usize;

                    // Night-only 36px soft outer halo (EXACTLY 0.0 / skipped in Daylight Pearl!)
                    if night_w > 0.01 {
                        let halo_a = (0.14 + 0.08 * surge) * blade_a * night_w;
                        let halo_col = [n_acc[0], n_acc[1], n_acc[2], halo_a];
                        self.push_arc_stroke_grad(
                            acx,
                            acy,
                            r,
                            fill_start,
                            a_cur,
                            thick + 16.0,
                            fill_steps,
                            |_, _, _| halo_col,
                        );
                    }

                    // Primary 20px macro blade: flat architectural Pearl <-> silky OLED Night gradient
                    // (NO 2px white center wire on the 20px macro blade!)
                    let ty = acy + a_cur.sin() * r;
                    let y_top = ty.min(420.0);
                    let y_span = (436.0 - y_top).max(1.0);
                    self.push_arc_stroke_grad(
                        acx,
                        acy,
                        r,
                        fill_start,
                        a_cur,
                        thick,
                        fill_steps,
                        |_, _, py| {
                            let gt = ((436.0 - py) / y_span).clamp(0.0, 1.0);
                            // Daylight Pearl: 0.00 -> rgba(p_rgb, 0.82), 0.75..1.00 -> p_hex @ 1.0
                            let p_col = if gt < 0.75 {
                                let u = gt / 0.75;
                                let rgb = lerp_rgb(p_rgb, p_hex, u);
                                [rgb[0], rgb[1], rgb[2], lerp_f32(0.82, 1.0, u)]
                            } else {
                                [p_hex[0], p_hex[1], p_hex[2], 1.0]
                            };
                            // Night Smoked: 0.00 -> rgba(n_acc, 0.56), 0.84 -> n_hex @ 1.0, 1.0 -> #FFF @ 1.0
                            let n_col = if gt < 0.84 {
                                let u = gt / 0.84;
                                let rgb = lerp_rgb(n_acc, n_hex, u);
                                [rgb[0], rgb[1], rgb[2], lerp_f32(0.56, 1.0, u)]
                            } else {
                                let u = (gt - 0.84) / 0.16;
                                let rgb = lerp_rgb(n_hex, [1.0, 1.0, 1.0], u);
                                [rgb[0], rgb[1], rgb[2], 1.0]
                            };
                            let mut c = lerp_rgba(n_col, p_col, pearl_w);
                            c[3] *= blade_a;
                            c
                        },
                    );
                }
            }
        }

        // 2b. Anchor Point / Leading Starlight Bloom (Pearl: clean flush r=10.0 cap; Night: r=19+5*surge bloom!)
        if m.orb_a > 0.005 {
            let (sa, ca) = a_anchor.sin_cos();
            let ex = acx + ca * r;
            let ey = acy + sa * r;
            let orb_a = m.orb_a;

            if m_prog > 0.01 && vis_mem_norm > 0.005 {
                // Quiescent Neutral Slate Mute: calm matte r=10.0 flush cap (zero halo when settled!)
                let n_dot_rgb = [186.0 / 255.0, 200.0 / 255.0, 218.0 / 255.0];
                let p_dot_rgb = [100.0 / 255.0, 116.0 / 255.0, 139.0 / 255.0];
                let m_rgb = lerp_rgb(n_dot_rgb, p_dot_rgb, pearl_w);
                if night_w > 0.01 && m.orb_spark > 0.02 {
                    let mr = 14.0 + 6.0 * m.orb_spark;
                    self.push_radial_glow(
                        ex,
                        ey,
                        mr,
                        2.3 / mr,
                        [
                            148.0 / 255.0,
                            163.0 / 255.0,
                            184.0 / 255.0,
                            0.30 * m.orb_spark * m_prog * orb_a * night_w,
                        ],
                    );
                }
                let dot_r = cap_r_base + 0.50 + 0.5 * m.orb_spark;
                let dot_a = lerp_f32(0.86, 0.88, pearl_w) * m_prog * orb_a;
                self.push_disc(ex, ey, dot_r, [m_rgb[0], m_rgb[1], m_rgb[2], dot_a]);
            }

            if live_vis > 0.01 && (vis_norm > 0.005 || m.orb_spark > 0.05) {
                if night_w > 0.01 {
                    let orb_r = 19.0 + 5.0 * surge + 7.0 * m.orb_spark;
                    self.push_radial_glow(
                        ex,
                        ey,
                        orb_r,
                        2.25 / orb_r,
                        [
                            n_acc[0],
                            n_acc[1],
                            n_acc[2],
                            (0.38 + 0.14 * surge + 0.16 * m.orb_spark) * live_vis * orb_a * night_w,
                        ],
                    );
                    self.push_radial_glow(
                        ex,
                        ey,
                        orb_r * 0.52,
                        2.35 / (orb_r * 0.52),
                        [1.0, 1.0, 1.0, 0.92 * live_vis * orb_a * night_w],
                    );
                }
                // Flush r=10.0 anchor cap during Ignition/Retract or at 0% (when settled & active,
                // the 20px blade's own outward semicircular cap at a_cur is already flush r=10.0!)
                let need_anchor_disc = if vis_norm <= 0.005 {
                    1.0
                } else {
                    1.0 - smoothstep(0.18, 0.65, m.arc_unfurl)
                };
                if need_anchor_disc > 0.01 {
                    let cap_rgb = lerp_rgb([1.0, 1.0, 1.0], p_hex, pearl_w);
                    let cap_r = cap_r_base + 0.50 + 0.5 * m.orb_spark;
                    self.push_disc(
                        ex,
                        ey,
                        cap_r,
                        [
                            cap_rgb[0],
                            cap_rgb[1],
                            cap_rgb[2],
                            live_vis * orb_a * need_anchor_disc,
                        ],
                    );
                }
            }
        }
    }

    /// Volume HUD v2 Living 56px Floating Stream Icon at `(674 + icon_x, 240)`:
    /// - Music speaker (0.22 interior fill + 3 directional breathing acoustic waves keyed to
    ///   perceptual audio taper `v^0.68` + smooth `x` cross-morph via `vol_mute_s`), Nav arrow, Call handset.
    /// - Night-only subtle drop shadow; Daylight Pearl has ZERO drop shadow (razor-crisp flat vector!).
    #[cfg(test)]
    pub fn push_volume_stream_icon(&mut self, f: &KodoFrameState, m: &Concept7Motion) {
        self.push_volume_stream_icon_with_pearl(f, m, f.vol_pearl_w);
    }

    pub fn push_volume_stream_icon_with_pearl(
        &mut self,
        f: &KodoFrameState,
        m: &Concept7Motion,
        pearl_w: f32,
    ) {
        if m.icon_a <= 0.005 {
            return;
        }
        let cx = VOL_ICON_X + m.icon_x;
        let cy = VOL_ICON_Y;
        let s = (VOL_ICON_SIZE / 24.0) * m.icon_scale;
        let lw = 2.0 * s;
        let pearl_w = pearl_w.clamp(0.0, 1.0);
        let night_w = 1.0 - pearl_w;
        let m_prog = f.vol_mute_s.clamp(0.0, 1.0);
        let vis_norm = perceptual_volume_taper(f.vol_norm);
        let dp = f.vol_wave_pulse.clamp(-1.0, 1.0);

        let active_rgb = lerp_rgb(
            concept7_night_hex(f.vol_stream),
            concept7_pearl_hex(f.vol_stream),
            pearl_w,
        );
        let muted_rgb = lerp_rgb(COLOR_SLATE_MUTE_NIGHT, COLOR_SLATE_MUTE_DAY, pearl_w);
        let icon_rgb = lerp_rgb(active_rgb, muted_rgb, m_prog);

        // Night-only soft backing shadow (EXACTLY 0.0 / skipped in Daylight Pearl!)
        if night_w > 0.02 {
            let sh_a = 0.24 * m.icon_a * night_w;
            self.push_radial_glow(
                cx,
                cy + 1.5,
                28.0 * m.icon_scale,
                0.10,
                [0.0, 0.0, 0.0, sh_a],
            );
            self.push_stream_icon_pass(
                f.vol_stream,
                cx,
                cy + 1.5,
                s,
                lw + 2.4,
                [0.0, 0.0, 0.0],
                0.28 * m.icon_a * night_w,
                false,
                vis_norm,
                m_prog,
                dp,
            );
        }

        // Foreground razor-crisp floating vector stream icon
        self.push_stream_icon_pass(
            f.vol_stream,
            cx,
            cy,
            s,
            lw,
            icon_rgb,
            m.icon_a,
            true,
            vis_norm,
            m_prog,
            dp,
        );

        // Drive #10 continuous Nav/Phone lock + Music-only Mute indicator:
        // When the slider stays locked on Nav or Phone while Music is muted, render a sleek
        // 22px Quiescent Slate muted-speaker micro-badge centered beneath the primary stream
        // icon (zero new shaders/FBOs, ~250 blended px) so Music mute status is 100% honest
        // and unambiguous without ever switching the open slider away from Nav/Phone!
        if f.vol_stream != AudioStream::Music && f.music_muted {
            let badge_y = cy + 44.0 * m.icon_scale;
            let s_mini = (22.0 / 24.0) * m.icon_scale;
            let lw_mini = 2.0 * s_mini;
            let badge_a = m.icon_a * 0.92;
            if night_w > 0.02 {
                self.push_stream_icon_pass(
                    AudioStream::Music,
                    cx,
                    badge_y + 1.0,
                    s_mini,
                    lw_mini + 1.6,
                    [0.0, 0.0, 0.0],
                    0.26 * badge_a * night_w,
                    false,
                    0.0,
                    1.0,
                    0.0,
                );
            }
            self.push_stream_icon_pass(
                AudioStream::Music,
                cx,
                badge_y,
                s_mini,
                lw_mini,
                muted_rgb,
                badge_a,
                true,
                0.0,
                1.0,
                0.0,
            );
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push_stream_icon_pass(
        &mut self,
        stream: AudioStream,
        cx: f32,
        cy: f32,
        s: f32,
        lw: f32,
        rgb: [f32; 3],
        alpha: f32,
        draw_fill: bool,
        raw_norm: f32,
        m_prog: f32,
        dp: f32,
    ) {
        if alpha <= 0.004 {
            return;
        }
        let stroke = [rgb[0], rgb[1], rgb[2], alpha];
        let pt = |lx: f32, ly: f32| (cx + lx * s, cy + ly * s);

        match stream {
            AudioStream::Nav => {
                let p0 = pt(0.0, -10.5);
                let p1 = pt(8.5, 9.5);
                let p2 = pt(0.0, 5.2);
                let p3 = pt(-8.5, 9.5);
                if draw_fill {
                    let fill = [rgb[0], rgb[1], rgb[2], 0.25 * alpha];
                    self.push_flat_tri(p0, p1, p2, fill);
                    self.push_flat_tri(p0, p2, p3, fill);
                }
                self.push_closed_polygon_stroke(&[p0, p1, p2, p3], lw, stroke);
            }
            AudioStream::Phone => {
                // Sleek minimalist handset (exact closed quadratic-Bezier loop from index.html:750-761,
                // zero overlapping corner dots even at low alpha!)
                let quad_pt = |a: (f32, f32), c: (f32, f32), b: (f32, f32), t: f32| {
                    let inv = 1.0 - t;
                    let lx = inv * inv * a.0 + 2.0 * inv * t * c.0 + t * t * b.0;
                    let ly = inv * inv * a.1 + 2.0 * inv * t * c.1 + t * t * b.1;
                    pt(lx, ly)
                };
                let mut loop_pts: [(f32, f32); 24] = [(0.0, 0.0); 24];
                let mut k = 0usize;
                for i in 0..=6 {
                    loop_pts[k] = quad_pt((-7.5, -8.5), (-9.5, -4.0), (-5.5, 3.0), i as f32 / 6.0);
                    k += 1;
                }
                for i in 1..=6 {
                    loop_pts[k] = quad_pt((-5.5, 3.0), (-1.0, 9.5), (6.5, 9.0), i as f32 / 6.0);
                    k += 1;
                }
                loop_pts[k] = pt(9.5, 5.8);
                k += 1;
                loop_pts[k] = pt(5.8, 2.5);
                k += 1;
                for i in 0..=6 {
                    loop_pts[k] = quad_pt((3.4, 4.4), (-1.2, 2.5), (-3.5, -2.5), i as f32 / 6.0);
                    k += 1;
                }
                loop_pts[k] = pt(-1.6, -5.0);
                k += 1;
                loop_pts[k] = pt(-4.8, -9.0);
                k += 1;
                self.push_closed_polygon_stroke(&loop_pts[..k], lw, stroke);
            }
            AudioStream::Music => {
                // Speaker body polygon: (-10.5,-3.8) -> (-5.8,-3.8) -> (0.2,-9.2) -> (0.2,9.2) -> (-5.8,3.8) -> (-10.5,3.8)
                let p0 = pt(-10.5, -3.8);
                let p1 = pt(-5.8, -3.8);
                let p2 = pt(0.2, -9.2);
                let p3 = pt(0.2, 9.2);
                let p4 = pt(-5.8, 3.8);
                let p5 = pt(-10.5, 3.8);
                if draw_fill {
                    let fill = [rgb[0], rgb[1], rgb[2], 0.22 * alpha];
                    self.push_flat_tri(p0, p1, p4, fill);
                    self.push_flat_tri(p0, p4, p5, fill);
                    self.push_flat_tri(p1, p2, p3, fill);
                    self.push_flat_tri(p1, p3, p4, fill);
                }
                self.push_closed_polygon_stroke(&[p0, p1, p2, p3, p4, p5], lw, stroke);

                // Smooth acoustic waves <-> mute `x` cross-morph!
                let wave_master = if raw_norm <= 0.005 {
                    0.0
                } else {
                    1.0 - smoothstep(0.0, 0.52, m_prog)
                };
                let cross_master = smoothstep(0.38, 0.96, m_prog);

                if wave_master > 0.01 {
                    let waves: [(f32, f32, f32, f32); 3] = [
                        (4.6, 0.00, 0.16, 0.78),
                        (8.2, 0.24, 0.18, 0.82),
                        (11.6, 0.58, 0.18, 0.84),
                    ];
                    let wcx = cx + 1.2 * s;
                    for (idx, &(wr, thresh, span, max_a)) in waves.iter().enumerate() {
                        let vis = smoothstep(thresh, thresh + span, raw_norm) * wave_master;
                        if vis > 0.02 {
                            let r_delta = dp * (0.58 + idx as f32 * 0.28);
                            let rad = (wr * (0.84 + 0.16 * wave_master) + r_delta).max(2.9) * s;
                            let half_span =
                                ((max_a + dp * (0.07 + idx as f32 * 0.02)) * vis).max(0.28);
                            let w_col = [rgb[0], rgb[1], rgb[2], alpha * vis];
                            self.push_arc_stroke_grad(
                                wcx,
                                cy,
                                rad,
                                -half_span,
                                half_span,
                                lw,
                                12,
                                |_, _, _| w_col,
                            );
                        }
                    }
                }

                if cross_master > 0.01 {
                    let sc = 0.72 + 0.28 * ease_out_cubic_01(cross_master);
                    let xcx = cx + 7.6 * s;
                    let hx = 3.4 * sc * s;
                    let hy = 4.2 * sc * s;
                    let c_col = [rgb[0], rgb[1], rgb[2], alpha * cross_master];
                    self.push_segment_outward_caps(
                        xcx - hx,
                        cy - hy,
                        xcx + hx,
                        cy + hy,
                        lw * sc,
                        c_col,
                    );
                    self.push_segment_outward_caps(
                        xcx + hx,
                        cy - hy,
                        xcx - hx,
                        cy + hy,
                        lw * sc,
                        c_col,
                    );
                }
            }
        }
    }

    /// Tinted 1.57 px FWHM Curved Horizon Line for CarPlay Standby, 120 s BT Pairing Progress Whisper,
    /// and Reusable Zero-Box Focus Confirmation Overlays (#28 & #29).
    ///
    /// When `progress_frac` is `Some(0.0..=1.0)`, draws a quiet full-span silver track underneath
    /// a symmetrically draining emerald-silver luminous progress filament around `x = 400`.
    #[allow(clippy::too_many_arguments)]
    pub fn push_tinted_curved_horizon(
        &mut self,
        base_y: f32,
        curve_drop: f32,
        rgb: [f32; 3],
        progress_frac: Option<f32>,
        vis: f32,
        day_boost: f32,
    ) {
        if vis <= 0.005 {
            return;
        }
        let steps = 44usize;

        // 1. Soft atmospheric horizon mist ribbon
        self.pts_scratch.clear();
        for i in 0..=steps {
            let x = 20.0 + (760.0 * i as f32) / steps as f32;
            let hnx = (x - 400.0) / 350.0;
            let y = base_y + hnx * hnx * curve_drop;
            let taper = (-hnx * hnx * 1.85).exp();
            let prog_m = match progress_frac {
                Some(frac) => {
                    let half = (355.0 * frac.clamp(0.0, 1.0)).max(2.0);
                    0.28 + 0.72 * smoothstep(half + 18.0, half - 18.0, (x - 400.0).abs())
                }
                None => 1.0,
            };
            let a = taper * 0.13 * prog_m * day_boost * vis;
            self.pts_scratch.push((x, y, [rgb[0], rgb[1], rgb[2], a]));
        }
        self.extrude_scratch(19.0, 0.085, false);

        // 2. Razor-crisp 1.57 px FWHM curved core (same 0.88 falloff as Home horizon!)
        if let Some(frac) = progress_frac {
            let clamped = frac.clamp(0.0, 1.0);
            // Quiet full-span silver track
            self.pts_scratch.clear();
            for i in 0..=steps {
                let x = 20.0 + (760.0 * i as f32) / steps as f32;
                let hnx = (x - 400.0) / 350.0;
                let y = base_y + hnx * hnx * curve_drop;
                let taper = (-hnx * hnx * 1.85).exp();
                let a = taper * 0.24 * day_boost * vis;
                self.pts_scratch.push((x, y, [0.92, 0.95, 1.0, a]));
            }
            self.extrude_scratch(4.8, 0.92, false);

            // Draining emerald-silver progress whisper symmetric around x = 400
            if clamped > 0.005 {
                let half = 355.0 * clamped;
                self.pts_scratch.clear();
                for i in 0..=steps {
                    let u = i as f32 / steps as f32;
                    let x = (400.0 - half) + (2.0 * half) * u;
                    let hnx = (x - 400.0) / 350.0;
                    let y = base_y + hnx * hnx * curve_drop;
                    let edge_taper = smoothstep(0.0, 0.10, u) * smoothstep(1.0, 0.90, u);
                    let a = (0.86 * edge_taper * day_boost * vis).min(1.0);
                    self.pts_scratch.push((x, y, [rgb[0], rgb[1], rgb[2], a]));
                }
                self.extrude_scratch(5.0, 0.88, false);
            }
        } else {
            self.pts_scratch.clear();
            for i in 0..=steps {
                let x = 20.0 + (760.0 * i as f32) / steps as f32;
                let hnx = (x - 400.0) / 350.0;
                let y = base_y + hnx * hnx * curve_drop;
                let taper = (-hnx * hnx * 1.85).exp();
                let a = (taper * 0.66 * day_boost * vis).min(1.0);
                self.pts_scratch.push((x, y, [rgb[0], rgb[1], rgb[2], a]));
            }
            self.extrude_scratch(5.0, 0.88, false);
        }
    }

    /// Breathing 3-arc wireless pairing emblem centered at `(cx, cy)` for CarPlay Standby (#28).
    #[allow(clippy::too_many_arguments)]
    pub fn push_pairing_emblem(
        &mut self,
        cx: f32,
        cy: f32,
        scale: f32,
        t_sec: f32,
        active: bool,
        rgb: [f32; 3],
        alpha: f32,
    ) {
        if alpha <= 0.005 {
            return;
        }
        let breath = if active {
            0.5 + 0.5 * (t_sec * 1.9).sin()
        } else {
            0.2
        };
        let cy_arc = cy + 16.0 * scale;

        // Soft ambient glow behind emblem
        self.push_radial_glow(
            cx,
            cy,
            46.0 * scale,
            0.085,
            [rgb[0], rgb[1], rgb[2], (0.14 + 0.12 * breath) * alpha],
        );

        let start_a = -PI * 0.78;
        let end_a = -PI * 0.22;
        let segs = 18usize;
        for (k, &(base_r, base_mul)) in [(14.0f32, 0.96f32), (24.0, 0.74), (34.0, 0.48)]
            .iter()
            .enumerate()
        {
            let phase = if active {
                0.65 + 0.35 * (t_sec * 2.1 - (k as f32) * 0.85).sin()
            } else {
                0.55
            };
            let rad = (base_r + if active { 1.4 * breath } else { 0.0 }) * scale;
            let c = [rgb[0], rgb[1], rgb[2], base_mul * phase * alpha];
            self.pts_scratch.clear();
            for i in 0..=segs {
                let u = i as f32 / segs as f32;
                let ang = start_a + (end_a - start_a) * u;
                let end_fade = smoothstep(0.0, 0.12, u) * smoothstep(1.0, 0.88, u);
                self.pts_scratch.push((
                    cx + ang.cos() * rad,
                    cy_arc + ang.sin() * rad,
                    [c[0], c[1], c[2], c[3] * end_fade],
                ));
            }
            self.extrude_scratch(2.2 * scale, -0.30, false);
        }
        // Center beacon dot
        self.push_disc(
            cx,
            cy_arc - 2.0 * scale,
            3.4 * scale,
            [rgb[0], rgb[1], rgb[2], (0.85 + 0.15 * breath) * alpha],
        );
    }

    /// Bluetooth rune + outward-breathing side radio waves centered at `(cx, cy)` for
    /// Pairing Horizon & `StandbyMode::Pairing` (#60a). Emits the animated side radio waves
    /// ONLY while `active` is `true` — when pairing expires (`!active`), the wireless waves
    /// are completely hidden (not frozen), leaving the calm Bluetooth rune and soft ambient glow.
    /// Transitions cleanly to `push_pairing_emblem` Wi-Fi arcs once paired (`StandbyMode::DeviceList`).
    /// Zero heap allocations.
    #[allow(clippy::too_many_arguments)]
    pub fn push_bt_pairing_emblem(
        &mut self,
        cx: f32,
        cy: f32,
        scale: f32,
        t_sec: f32,
        active: bool,
        rgb: [f32; 3],
        alpha: f32,
    ) {
        if alpha <= 0.005 {
            return;
        }
        let breath = if active {
            0.5 + 0.5 * (t_sec * 1.9).sin()
        } else {
            0.2
        };

        // Soft ambient radial glow behind Bluetooth rune
        self.push_radial_glow(
            cx,
            cy,
            46.0 * scale,
            0.085,
            [rgb[0], rgb[1], rgb[2], (0.14 + 0.12 * breath) * alpha],
        );

        // Crisp continuous Bluetooth rune polyline with round corner joints (zero miter spikes!)
        let rune = [
            (cx - 10.0 * scale, cy + 10.0 * scale),
            (cx + 10.0 * scale, cy - 10.0 * scale),
            (cx, cy - 20.0 * scale),
            (cx, cy + 20.0 * scale),
            (cx + 10.0 * scale, cy + 10.0 * scale),
            (cx - 10.0 * scale, cy - 10.0 * scale),
        ];
        self.push_map_polyline(
            &rune,
            2.2 * scale,
            None,
            [rgb[0], rgb[1], rgb[2], (0.88 + 0.12 * breath) * alpha],
            true,
        );

        if !active {
            return;
        }

        // 2 outward-breathing symmetric side radio arcs (±32 deg left & right) while actively pairing
        let half_arc = 32.0f32.to_radians();
        let segs = 12usize;
        for k in 0..2 {
            let p = (t_sec * 0.55 + (k as f32) * 0.5).rem_euclid(1.0);
            let rad = (23.0 + p * 14.0) * scale;
            let arc_alpha = smoothstep(0.0, 0.24, p) * smoothstep(1.0, 0.34, p) * 0.80 * alpha;
            if arc_alpha <= 0.004 {
                continue;
            }
            for &center_ang in &[0.0f32, PI] {
                self.pts_scratch.clear();
                for i in 0..=segs {
                    let u = i as f32 / segs as f32;
                    let ang = center_ang - half_arc + (2.0 * half_arc) * u;
                    let end_fade = smoothstep(0.0, 0.16, u) * smoothstep(1.0, 0.84, u);
                    self.pts_scratch.push((
                        cx + ang.cos() * rad,
                        cy + ang.sin() * rad,
                        [rgb[0], rgb[1], rgb[2], arc_alpha * end_fade],
                    ));
                }
                self.extrude_scratch(1.8 * scale, -0.32, false);
            }
        }
    }

    /// Pure resting Bluetooth rune (`ᛒ`) without side radio arcs for the Spatial Device Horizon's
    /// `"Pair Phone"` carousel stop (exact match to `design-carplay-connect/index.html`).
    pub fn push_bt_rune_only(&mut self, cx: f32, cy: f32, scale: f32, rgb: [f32; 3], alpha: f32) {
        if alpha <= 0.005 || scale <= 0.05 {
            return;
        }
        let rune = [
            (cx - 8.5 * scale, cy - 10.0 * scale),
            (cx + 8.5 * scale, cy + 7.5 * scale),
            (cx, cy + 16.5 * scale),
            (cx, cy - 16.5 * scale),
            (cx + 8.5 * scale, cy - 7.5 * scale),
            (cx - 8.5 * scale, cy + 10.0 * scale),
        ];
        self.push_map_polyline(
            &rune,
            2.2 * scale,
            None,
            [rgb[0], rgb[1], rgb[2], alpha],
            true,
        );
    }

    /// Minimalist rounded phone outline glyph centered at `(cx, cy)` for the Spatial Device Horizon
    /// (zero-overlap `push_closed_polygon_stroke` body + speaker pill + home bar + emerald dot/arcs).
    #[allow(clippy::too_many_arguments)]
    pub fn push_phone_glyph(
        &mut self,
        cx: f32,
        cy: f32,
        scale: f32,
        color: [f32; 4],
        connected: bool,
        connecting: bool,
        t_sec: f32,
    ) {
        let alpha = color[3];
        if alpha <= 0.005 || scale <= 0.05 {
            return;
        }
        if connected || connecting {
            let pulse = if connecting {
                0.55 + 0.45 * (t_sec * 4.4).sin()
            } else {
                1.0
            };
            self.push_radial_glow(
                cx,
                cy,
                34.0 * scale,
                2.3 / (34.0 * scale),
                [
                    110.0 / 255.0,
                    231.0 / 255.0,
                    183.0 / 255.0,
                    0.26 * pulse * alpha,
                ],
            );
        }

        // Rounded 22x38 rectangle (r = 4.5) built as one seamless closed mitered loop (0 corner overlap!)
        let hw = 11.0 * scale;
        let hh = 19.0 * scale;
        let cr = 4.5 * scale;
        let corners: [(f32, f32, f32, f32); 4] = [
            (cx + hw - cr, cy - hh + cr, -PI * 0.5, 0.0), // top-right
            (cx + hw - cr, cy + hh - cr, 0.0, PI * 0.5),  // bottom-right
            (cx - hw + cr, cy + hh - cr, PI * 0.5, PI),   // bottom-left
            (cx - hw + cr, cy - hh + cr, PI, PI * 1.5),   // top-left
        ];
        let mut pts = [(0.0f32, 0.0f32); 20];
        let mut k = 0usize;
        for &(ox, oy, a0, a1) in &corners {
            for j in 0..=4 {
                let ang = a0 + (a1 - a0) * (j as f32 / 4.0);
                let (sa, ca) = ang.sin_cos();
                pts[k] = (ox + ca * cr, oy + sa * cr);
                k += 1;
            }
        }
        self.push_closed_polygon_stroke(&pts[..k], 1.9 * scale, color);

        // Top speaker pill (-3.5..3.5, y=-13.9) and bottom home indicator (-4.5..4.5, y=15.25)
        self.push_segment_outward_caps(
            cx - 3.5 * scale,
            cy - 13.9 * scale,
            cx + 3.5 * scale,
            cy - 13.9 * scale,
            1.8 * scale,
            color,
        );
        self.push_segment_outward_caps(
            cx - 4.5 * scale,
            cy + 15.25 * scale,
            cx + 4.5 * scale,
            cy + 15.25 * scale,
            1.5 * scale,
            [color[0], color[1], color[2], alpha * 0.65],
        );

        if connected {
            self.push_disc(
                cx,
                cy,
                3.2 * scale,
                [52.0 / 255.0, 211.0 / 255.0, 153.0 / 255.0, alpha],
            );
        } else if connecting {
            let p = (t_sec * 0.85).rem_euclid(1.0);
            let arc_a = (1.0 - p) * 0.75 * alpha;
            if arc_a > 0.005 {
                let rad = (14.0 + p * 18.0) * scale;
                let arc_col = [110.0 / 255.0, 231.0 / 255.0, 183.0 / 255.0, arc_a];
                self.push_arc_stroke_grad(cx, cy, rad, -0.55, 0.55, 1.5 * scale, 10, |_, _, _| {
                    arc_col
                });
                self.push_arc_stroke_grad(
                    cx,
                    cy,
                    rad,
                    PI - 0.55,
                    PI + 0.55,
                    1.5 * scale,
                    10,
                    |_, _, _| arc_col,
                );
            }
        }
    }

    /// Clean mitered small vertical chevron (`⌄` when `up == false`, `⌃` when `up == true`)
    /// with outward round caps and ZERO overlapping vertex disc at low alpha!
    #[allow(clippy::too_many_arguments)]
    pub fn push_small_chevron_v(
        &mut self,
        cx: f32,
        cy: f32,
        half_w: f32,
        half_h: f32,
        up: bool,
        width: f32,
        color: [f32; 4],
    ) {
        if color[3] <= 0.004 || width <= 0.05 {
            return;
        }
        let (y_end, y_tip) = if up {
            (cy + half_h, cy - half_h)
        } else {
            (cy - half_h, cy + half_h)
        };
        let p0 = (cx - half_w, y_end);
        let p1 = (cx, y_tip);
        let p2 = (cx + half_w, y_end);

        let aa_px = 0.75_f32;
        let half_t = (width * 0.5 + aa_px * 0.5).max(0.8);
        let aa = -(aa_px / (2.0 * half_t)).clamp(0.06, 0.30);

        let dx0 = p1.0 - p0.0;
        let dy0 = p1.1 - p0.1;
        let l0 = (dx0 * dx0 + dy0 * dy0).sqrt().max(1e-4);
        let u0x = dx0 / l0;
        let u0y = dy0 / l0;
        let n0x = -u0y;
        let n0y = u0x;

        let dx1 = p2.0 - p1.0;
        let dy1 = p2.1 - p1.1;
        let l1 = (dx1 * dx1 + dy1 * dy1).sqrt().max(1e-4);
        let u1x = dx1 / l1;
        let u1y = dy1 / l1;
        let n1x = -u1y;
        let n1y = u1x;

        // Exact miter normal at the tip p1
        let mut bx = n0x + n1x;
        let mut by = n0y + n1y;
        let bl = (bx * bx + by * by).sqrt().max(1e-4);
        bx /= bl;
        by /= bl;
        let denom = (bx * n0x + by * n0y).max(0.45);
        let m_off = (half_t / denom).min(half_t * 2.0);

        let mk = |x: f32, y: f32, edge: f32| RibbonVertex {
            x,
            y,
            dx: edge,
            dy: 0.0,
            falloff: aa,
            r: color[0],
            g: color[1],
            b: color[2],
            a: color[3],
        };
        let v0l = mk(p0.0 + n0x * half_t, p0.1 + n0y * half_t, 1.0);
        let v0r = mk(p0.0 - n0x * half_t, p0.1 - n0y * half_t, -1.0);
        let v1l = mk(p1.0 + bx * m_off, p1.1 + by * m_off, 1.0);
        let v1r = mk(p1.0 - bx * m_off, p1.1 - by * m_off, -1.0);
        let v2l = mk(p2.0 + n1x * half_t, p2.1 + n1y * half_t, 1.0);
        let v2r = mk(p2.0 - n1x * half_t, p2.1 - n1y * half_t, -1.0);
        self.push_quad(v0l, v1l, v0r, v1r);
        self.push_quad(v1l, v2l, v1r, v2r);
        self.push_round_cap_outward(p0.0, p0.1, -u0x, -u0y, half_t, aa, color);
        self.push_round_cap_outward(p2.0, p2.1, u1x, u1y, half_t, aa, color);
    }

    /// Smooth rounded capsule indicator dot centered at `(cx, cy)` (Device Horizon bottom stop dots).
    pub fn push_capsule_dot(&mut self, cx: f32, cy: f32, width: f32, height: f32, color: [f32; 4]) {
        if color[3] <= 0.004 || height <= 0.2 {
            return;
        }
        let r = height * 0.5;
        let span = (width - height).max(0.0);
        if span <= 0.3 {
            self.push_disc(cx, cy, r, color);
        } else {
            self.push_segment_outward_caps(cx - span * 0.5, cy, cx + span * 0.5, cy, height, color);
        }
    }

    /// Weaving cobalt-silver perspective road ribbons below `y = 266` for the Offline Maps
    /// optional-SD / empty state (#60b). Zero new shaders, zero heap allocations.
    pub fn push_maps_empty_perspective_roads(&mut self, t_sec: f32, vis: f32, day_boost: f32) {
        if vis <= 0.005 {
            return;
        }
        let sway = |u: f32| -> f32 { (u * 2.6 - t_sec * 0.55).sin() * 42.0 * u * u };
        let half_w = |u: f32| -> f32 { 8.0 + 290.0 * u.powf(1.45) };
        let road_y = |u: f32| -> f32 { 266.0 + 214.0 * u.powf(1.55) };

        const STEPS: usize = 30;
        // 1. Outer road edges (±1.0) with soft cobalt glow + crisp core
        for &side in &[-1.0f32, 1.0f32] {
            self.pts_scratch.clear();
            for i in 0..=STEPS {
                let u = i as f32 / STEPS as f32;
                let x = 400.0 + sway(u) + side * half_w(u);
                let y = road_y(u);
                let fade = smoothstep(0.03, 0.26, u) * smoothstep(1.0, 0.86, u);
                let a = (0.11 * fade * vis * day_boost).min(1.0);
                self.pts_scratch.push((x, y, [0.42, 0.68, 0.98, a]));
            }
            self.extrude_scratch(11.0, 0.22, false);

            self.pts_scratch.clear();
            for i in 0..=STEPS {
                let u = i as f32 / STEPS as f32;
                let x = 400.0 + sway(u) + side * half_w(u);
                let y = road_y(u);
                let fade = smoothstep(0.03, 0.24, u) * smoothstep(1.0, 0.86, u);
                let a = (0.34 * fade * vis * day_boost).min(1.0);
                self.pts_scratch.push((x, y, [0.42, 0.68, 0.98, a]));
            }
            self.extrude_scratch(2.8, 0.82, false);
        }

        // 2. Inner perspective lane shoulders (±0.46)
        for &side in &[-0.46f32, 0.46f32] {
            self.pts_scratch.clear();
            for i in 0..=STEPS {
                let u = i as f32 / STEPS as f32;
                let x = 400.0 + sway(u) + side * half_w(u);
                let y = road_y(u);
                let fade = smoothstep(0.04, 0.28, u) * smoothstep(1.0, 0.84, u);
                let a = (0.16 * fade * vis * day_boost).min(1.0);
                self.pts_scratch.push((x, y, [0.55, 0.78, 1.0, a]));
            }
            self.extrude_scratch(1.8, 1.05, false);
        }

        // 3. 5 smoothly traveling perspective center dashes along the weaving centerline
        for k in 0..5 {
            let u_k = ((k as f32) / 5.0 + t_sec * 0.14).rem_euclid(1.0);
            let dash_half = 0.032 + 0.028 * u_k;
            let u0 = (u_k - dash_half).max(0.03);
            let u1 = (u_k + dash_half).min(0.98);
            if u1 - u0 < 0.01 {
                continue;
            }
            let base_a =
                smoothstep(0.04, 0.26, u_k) * smoothstep(1.0, 0.80, u_k) * 0.36 * vis * day_boost;
            if base_a <= 0.004 {
                continue;
            }
            const DASH_SEGS: usize = 6;
            self.pts_scratch.clear();
            for i in 0..=DASH_SEGS {
                let s = i as f32 / DASH_SEGS as f32;
                let u = u0 + (u1 - u0) * s;
                let x = 400.0 + sway(u);
                let y = 266.0 + 214.0 * u.powf(1.7);
                let end_fade = smoothstep(0.0, 0.22, s) * smoothstep(1.0, 0.78, s);
                self.pts_scratch
                    .push((x, y, [0.65, 0.86, 1.0, (base_a * end_fade).min(1.0)]));
            }
            let stroke_hw = 1.6 + 1.4 * u_k;
            self.extrude_scratch(stroke_hw, 0.85, false);
        }
    }

    // ── Issue #24: Zero-Alloc Offline Vector Map Cartography Primitives ──────

    /// Zero-allocation ear-clipping triangulator for arbitrary simple convex & concave map
    /// polygons (Water lakes, Parks). Uses pre-allocated `poly_idx_scratch` with flat `falloff = 0.0`
    /// triangles for maximum Vivante GC2000 throughput.
    pub fn push_filled_polygon(&mut self, pts: &[(f32, f32)], color: [f32; 4]) {
        if color[3] <= 0.002 || pts.len() < 3 {
            return;
        }
        // Build deduplicated vertex index ring in pre-allocated scratch (zero heap allocs)
        // so consecutive quantized/tile-edge duplicate vertices never stall ear-clipping.
        let cap = self.poly_idx_scratch.capacity();
        self.poly_idx_scratch.clear();
        for (i, &p) in pts.iter().take(cap).enumerate() {
            if !p.0.is_finite() || !p.1.is_finite() {
                return;
            }
            if let Some(&prev_idx) = self.poly_idx_scratch.last() {
                let prev = pts[prev_idx as usize];
                if (p.0 - prev.0).abs() < 0.05 && (p.1 - prev.1).abs() < 0.05 {
                    continue;
                }
            }
            self.poly_idx_scratch.push(i as u16);
        }
        while self.poly_idx_scratch.len() >= 3 {
            let first = pts[self.poly_idx_scratch[0] as usize];
            let last = pts[*self.poly_idx_scratch.last().unwrap() as usize];
            if (first.0 - last.0).abs() < 0.05 && (first.1 - last.1).abs() < 0.05 {
                self.poly_idx_scratch.pop();
            } else {
                break;
            }
        }
        let n = self.poly_idx_scratch.len();
        if n < 3 {
            return;
        }

        // Signed area in screen coordinates (+Y down) to determine polygon orientation
        let mut area2 = 0.0f32;
        for i in 0..n {
            let p0 = pts[self.poly_idx_scratch[i] as usize];
            let p1 = pts[self.poly_idx_scratch[(i + 1) % n] as usize];
            area2 += p0.0 * p1.1 - p1.0 * p0.1;
        }
        if !area2.is_finite() || area2.abs() < 0.25 {
            return;
        }
        let winding_sign = if area2 > 0.0 { 1.0f32 } else { -1.0f32 };

        let cross = |a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> f32 {
            (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
        };
        let point_in_tri = |p: (f32, f32), a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> bool {
            let c1 = cross(a, b, p) * winding_sign;
            let c2 = cross(b, c, p) * winding_sign;
            let c3 = cross(c, a, p) * winding_sign;
            c1 >= -1e-3 && c2 >= -1e-3 && c3 >= -1e-3
        };

        let mut guard = n * 4;
        while self.poly_idx_scratch.len() > 3 && guard > 0 {
            guard -= 1;
            let m = self.poly_idx_scratch.len();
            let mut clipped = false;
            for i in 0..m {
                let ia = self.poly_idx_scratch[(i + m - 1) % m] as usize;
                let ib = self.poly_idx_scratch[i] as usize;
                let ic = self.poly_idx_scratch[(i + 1) % m] as usize;
                let (a, b, c) = (pts[ia], pts[ib], pts[ic]);
                if cross(a, b, c) * winding_sign <= 1e-4 {
                    continue;
                }
                let mut contains_other = false;
                for &raw_idx in &self.poly_idx_scratch {
                    let idx = raw_idx as usize;
                    if idx == ia || idx == ib || idx == ic {
                        continue;
                    }
                    if point_in_tri(pts[idx], a, b, c) {
                        contains_other = true;
                        break;
                    }
                }
                if !contains_other {
                    self.push_flat_tri(a, b, c, color);
                    self.poly_idx_scratch.remove(i);
                    clipped = true;
                    break;
                }
            }
            if !clipped {
                // Safe bounded fallback for degenerate/self-intersecting OSM rings
                let a = pts[self.poly_idx_scratch[0] as usize];
                for k in 1..m.saturating_sub(1) {
                    let b = pts[self.poly_idx_scratch[k] as usize];
                    let c = pts[self.poly_idx_scratch[k + 1] as usize];
                    self.push_flat_tri(a, b, c, color);
                }
                return;
            }
        }
        if self.poly_idx_scratch.len() == 3 {
            let a = pts[self.poly_idx_scratch[0] as usize];
            let b = pts[self.poly_idx_scratch[1] as usize];
            let c = pts[self.poly_idx_scratch[2] as usize];
            self.push_flat_tri(a, b, c, color);
        }
    }

    /// Zero-allocation anti-aliased vector map polyline (local road, arterial casing/core, or
    /// feathered cobalt active route ribbon). Emits independent per-segment AA quads joined by
    /// circular corner discs so 90°/180° turns have uniform stroke width with ZERO V-notches!
    pub fn push_map_polyline(
        &mut self,
        pts: &[(f32, f32)],
        width: f32,
        glow_rate: Option<f32>,
        color: [f32; 4],
        round_joints: bool,
    ) {
        if color[3] <= 0.002 || pts.len() < 2 || width <= 0.1 {
            return;
        }
        let max_n = self.pts_scratch.capacity();
        self.pts_scratch.clear();
        for &(x, y) in pts.iter().take(max_n) {
            if let Some(&(px, py, _)) = self.pts_scratch.last()
                && ((x - px) * (x - px) + (y - py) * (y - py)) < 0.35 * 0.35
            {
                continue;
            }
            self.pts_scratch.push((x, y, color));
        }
        let count = self.pts_scratch.len();
        if count < 2 {
            return;
        }
        if let Some(rate) = glow_rate {
            let half_w = (width * 0.5).max(1.0);
            let eff_falloff = (rate * half_w).max(0.01);
            for i in 0..(count - 1) {
                let (x0, y0, c0) = self.pts_scratch[i];
                let (x1, y1, c1) = self.pts_scratch[i + 1];
                let dx = x1 - x0;
                let dy = y1 - y0;
                let len = (dx * dx + dy * dy).sqrt();
                if len < 0.2 {
                    continue;
                }
                let nx = -dy / len * half_w;
                let ny = dx / len * half_w;
                let mk = |x: f32, y: f32, edge: f32, c: [f32; 4]| RibbonVertex {
                    x,
                    y,
                    dx: edge,
                    dy: 0.0,
                    falloff: eff_falloff,
                    r: c[0],
                    g: c[1],
                    b: c[2],
                    a: c[3],
                };
                self.push_quad(
                    mk(x0 + nx, y0 + ny, 1.0, c0),
                    mk(x1 + nx, y1 + ny, 1.0, c1),
                    mk(x0 - nx, y0 - ny, -1.0, c0),
                    mk(x1 - nx, y1 - ny, -1.0, c1),
                );
            }
            if round_joints {
                for i in 0..count {
                    let (x, y, c) = self.pts_scratch[i];
                    self.push_radial_glow(x, y, half_w, rate, [c[0], c[1], c[2], c[3] * 0.72]);
                }
            }
        } else {
            let half_w = (width * 0.5 + 0.75).max(0.95);
            let aa = -(0.75 / half_w).clamp(0.08, 0.38);
            for i in 0..(count - 1) {
                let (x0, y0, c0) = self.pts_scratch[i];
                let (x1, y1, c1) = self.pts_scratch[i + 1];
                let dx = x1 - x0;
                let dy = y1 - y0;
                let len = (dx * dx + dy * dy).sqrt();
                if len < 0.2 {
                    continue;
                }
                let nx = -dy / len * half_w;
                let ny = dx / len * half_w;
                let mk = |x: f32, y: f32, edge: f32, c: [f32; 4]| RibbonVertex {
                    x,
                    y,
                    dx: edge,
                    dy: 0.0,
                    falloff: aa,
                    r: c[0],
                    g: c[1],
                    b: c[2],
                    a: c[3],
                };
                self.push_quad(
                    mk(x0 + nx, y0 + ny, 1.0, c0),
                    mk(x1 + nx, y1 + ny, 1.0, c1),
                    mk(x0 - nx, y0 - ny, -1.0, c0),
                    mk(x1 - nx, y1 - ny, -1.0, c1),
                );
            }
            if round_joints {
                let r = width * 0.5;
                if r >= 0.75 {
                    for i in 0..count {
                        let (x, y, c) = self.pts_scratch[i];
                        self.push_disc(x, y, r, c);
                    }
                }
            }
        }
    }

    /// Sculpted `22x26 px` `#FFFFFF` Kodo directional vehicle chevron + subtle cobalt-cyan pulse
    /// ring (`#38BDF8@0.28`, `r = 22 px`), rotated clockwise by `heading_rad` (`0` = pointing Up).
    pub fn push_vehicle_chevron(&mut self, cx: f32, cy: f32, heading_rad: f32, alpha: f32) {
        if alpha <= 0.005 {
            return;
        }
        // Subtle cobalt-cyan halo & crisp outer ring (#38BDF8 @ 0.28, r = 22 px)
        self.push_radial_glow(cx, cy, 30.0, 0.095, [0.220, 0.741, 0.973, 0.22 * alpha]);
        let segs = 32usize;
        let ring_r = 22.0f32;
        self.pts_scratch.clear();
        for i in 0..segs {
            let a = (i as f32 / segs as f32) * PI * 2.0;
            self.pts_scratch.push((
                cx + a.cos() * ring_r,
                cy + a.sin() * ring_r,
                [0.220, 0.741, 0.973, 0.28 * alpha],
            ));
        }
        self.extrude_scratch(1.5, -0.32, true);

        let (sin_h, cos_h) = heading_rad.sin_cos();
        let xform = |lx: f32, ly: f32, ox: f32, oy: f32| -> (f32, f32) {
            (
                cx + ox + lx * cos_h - ly * sin_h,
                cy + oy + lx * sin_h + ly * cos_h,
            )
        };

        // 22x26 px sculpted chevron vertices in local coordinates (nose at -13, tail wings at +13)
        let tip = (0.0f32, -13.0f32);
        let right = (11.0f32, 13.0f32);
        let notch = (0.0f32, 6.2f32);
        let left = (-11.0f32, 13.0f32);

        // Soft dark obsidian under-shadow so white chevron pops cleanly over bright arterials/routes
        let shadow_col = [0.0, 0.0, 0.0, 0.72 * alpha];
        let s_tip = xform(tip.0 * 1.12, tip.1 * 1.12, 0.0, 1.8);
        let s_r = xform(right.0 * 1.12, right.1 * 1.12, 0.0, 1.8);
        let s_n = xform(notch.0 * 1.12, notch.1 * 1.12, 0.0, 1.8);
        let s_l = xform(left.0 * 1.12, left.1 * 1.12, 0.0, 1.8);
        self.push_flat_tri(s_tip, s_r, s_n, shadow_col);
        self.push_flat_tri(s_tip, s_n, s_l, shadow_col);

        // Two-tone sculpted white chevron (left facet pure #FFF, right facet #E2E8F0)
        let w_tip = xform(tip.0, tip.1, 0.0, 0.0);
        let w_r = xform(right.0, right.1, 0.0, 0.0);
        let w_n = xform(notch.0, notch.1, 0.0, 0.0);
        let w_l = xform(left.0, left.1, 0.0, 0.0);
        self.push_flat_tri(w_tip, w_n, w_l, [1.0, 1.0, 1.0, alpha]);
        self.push_flat_tri(w_tip, w_r, w_n, [0.886, 0.910, 0.941, alpha]);
    }

    /// Minimal `28 px` Zero-Box North compass needle at `(cx, cy)` rotated by `-heading_rad`:
    /// `#F87171` red-coral North tip + `#94A3B8` slate South tail (t6w spec).
    pub fn push_compass_needle(&mut self, cx: f32, cy: f32, heading_rad: f32, alpha: f32) {
        if alpha <= 0.005 {
            return;
        }
        // Subtle backing shadow disc (zero card border!)
        self.push_radial_glow(cx, cy, 24.0, 0.11, [0.0, 0.0, 0.0, 0.55 * alpha]);

        let rot = -heading_rad;
        let (sr, cr) = rot.sin_cos();
        let xform =
            |lx: f32, ly: f32| -> (f32, f32) { (cx + lx * cr - ly * sr, cy + lx * sr + ly * cr) };

        let n_tip = xform(0.0, -14.0);
        let s_tip = xform(0.0, 14.0);
        let left = xform(-4.2, 0.0);
        let right = xform(4.2, 0.0);

        // North half: #F87171 red-coral
        self.push_flat_tri(n_tip, right, left, [0.973, 0.443, 0.443, 0.96 * alpha]);
        // South half: #94A3B8 muted slate
        self.push_flat_tri(s_tip, left, right, [0.580, 0.639, 0.722, 0.80 * alpha]);
        // Center pivot jewel
        self.push_disc(cx, cy, 2.0, [0.05, 0.07, 0.10, alpha]);
    }

    /// Crisp `36 px` Kodo Obsidian vector maneuver arrow centered at `(cx, cy)` for active TBT.
    pub fn push_maneuver_arrow(
        &mut self,
        cx: f32,
        cy: f32,
        size: f32,
        maneuver: HudManeuver,
        color: [f32; 4],
    ) {
        if color[3] <= 0.005 {
            return;
        }
        let s = size * 0.5; // 18 px radius for 36 px glyph
        let stroke = (size * 0.105).max(3.0);
        let head = size * 0.24;

        let draw_head = |batch: &mut Self, tx: f32, ty: f32, dir_x: f32, dir_y: f32| {
            let len = (dir_x * dir_x + dir_y * dir_y).sqrt().max(1e-4);
            let ux = dir_x / len;
            let uy = dir_y / len;
            let px = -uy;
            let py = ux;
            let bx = tx - ux * head;
            let by = ty - uy * head;
            batch.push_segment(
                tx,
                ty,
                bx + px * head * 0.72,
                by + py * head * 0.72,
                stroke,
                color,
                true,
            );
            batch.push_segment(
                tx,
                ty,
                bx - px * head * 0.72,
                by - py * head * 0.72,
                stroke,
                color,
                true,
            );
        };

        match maneuver {
            HudManeuver::Straight | HudManeuver::KeepLeft | HudManeuver::KeepRight => {
                let tilt = match maneuver {
                    HudManeuver::KeepLeft => -s * 0.28,
                    HudManeuver::KeepRight => s * 0.28,
                    _ => 0.0,
                };
                self.push_segment(
                    cx,
                    cy + s * 0.82,
                    cx + tilt,
                    cy - s * 0.78,
                    stroke,
                    color,
                    true,
                );
                draw_head(self, cx + tilt, cy - s * 0.78, tilt, -s * 1.6);
            }
            HudManeuver::Left
            | HudManeuver::SlightLeft
            | HudManeuver::SharpLeft
            | HudManeuver::MergeLeft => {
                let (dx, dy) = match maneuver {
                    HudManeuver::SlightLeft | HudManeuver::MergeLeft => (-s * 0.68, -s * 0.72),
                    HudManeuver::SharpLeft => (-s * 0.76, s * 0.25),
                    _ => (-s * 0.80, -s * 0.24),
                };
                let elbow_y = if matches!(maneuver, HudManeuver::SharpLeft) {
                    cy - s * 0.40
                } else {
                    cy - s * 0.24
                };
                self.push_segment(
                    cx + s * 0.26,
                    cy + s * 0.82,
                    cx + s * 0.26,
                    elbow_y,
                    stroke,
                    color,
                    true,
                );
                self.push_segment(
                    cx + s * 0.26,
                    elbow_y,
                    cx + dx,
                    cy + dy,
                    stroke,
                    color,
                    true,
                );
                draw_head(self, cx + dx, cy + dy, dx - s * 0.26, (cy + dy) - elbow_y);
            }
            HudManeuver::Right
            | HudManeuver::SlightRight
            | HudManeuver::SharpRight
            | HudManeuver::MergeRight => {
                let (dx, dy) = match maneuver {
                    HudManeuver::SlightRight | HudManeuver::MergeRight => (s * 0.68, -s * 0.72),
                    HudManeuver::SharpRight => (s * 0.76, s * 0.25),
                    _ => (s * 0.80, -s * 0.24),
                };
                let elbow_y = if matches!(maneuver, HudManeuver::SharpRight) {
                    cy - s * 0.40
                } else {
                    cy - s * 0.24
                };
                self.push_segment(
                    cx - s * 0.26,
                    cy + s * 0.82,
                    cx - s * 0.26,
                    elbow_y,
                    stroke,
                    color,
                    true,
                );
                self.push_segment(
                    cx - s * 0.26,
                    elbow_y,
                    cx + dx,
                    cy + dy,
                    stroke,
                    color,
                    true,
                );
                draw_head(self, cx + dx, cy + dy, dx + s * 0.26, (cy + dy) - elbow_y);
            }
            HudManeuver::UTurnLeft | HudManeuver::UTurnRight => {
                let dir = if matches!(maneuver, HudManeuver::UTurnRight) {
                    -1.0f32
                } else {
                    1.0f32
                };
                let rx = s * 0.42;
                let top_y = cy - s * 0.36;
                self.push_segment(
                    cx + dir * rx,
                    cy + s * 0.82,
                    cx + dir * rx,
                    top_y,
                    stroke,
                    color,
                    true,
                );
                self.pts_scratch.clear();
                for i in 0..=12 {
                    let a = -(i as f32 / 12.0) * PI;
                    self.pts_scratch
                        .push((cx + dir * a.cos() * rx, top_y + a.sin() * rx, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, false);
                self.push_segment(
                    cx - dir * rx,
                    top_y,
                    cx - dir * rx,
                    cy + s * 0.48,
                    stroke,
                    color,
                    true,
                );
                draw_head(self, cx - dir * rx, cy + s * 0.48, 0.0, 1.0);
            }
            HudManeuver::RoundaboutExit(_) => {
                let r = s * 0.46;
                self.pts_scratch.clear();
                for i in 0..20 {
                    let a = (i as f32 / 20.0) * PI * 2.0;
                    self.pts_scratch
                        .push((cx + a.cos() * r, cy + a.sin() * r, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, true);
                self.push_segment(cx, cy + s * 0.90, cx, cy + r, stroke, color, true);
                self.push_segment(
                    cx + r * 0.70,
                    cy - r * 0.70,
                    cx + s * 0.80,
                    cy - s * 0.80,
                    stroke,
                    color,
                    true,
                );
                draw_head(self, cx + s * 0.80, cy - s * 0.80, 1.0, -1.0);
            }
            HudManeuver::Arrive => {
                // Sculpted destination pin beacon (ring + filled inner jewel)
                let r = s * 0.55;
                self.pts_scratch.clear();
                for i in 0..24 {
                    let a = (i as f32 / 24.0) * PI * 2.0;
                    self.pts_scratch
                        .push((cx + a.cos() * r, cy - s * 0.14 + a.sin() * r, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, true);
                self.push_disc(cx, cy - s * 0.14, r * 0.38, color);
                self.push_segment(
                    cx,
                    cy + s * 0.42,
                    cx,
                    cy + s * 0.82,
                    stroke * 0.9,
                    color,
                    true,
                );
            }
            HudManeuver::OffRoute => {
                // Circular reroute arc with arrowhead
                let r = s * 0.56;
                self.pts_scratch.clear();
                for i in 0..=18 {
                    let a = -PI * 0.20 + (i as f32 / 18.0) * PI * 1.45;
                    self.pts_scratch
                        .push((cx + a.cos() * r, cy + a.sin() * r, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, false);
                let end_a = -PI * 0.20 + PI * 1.45;
                draw_head(
                    self,
                    cx + end_a.cos() * r,
                    cy + end_a.sin() * r,
                    -end_a.sin(),
                    end_a.cos(),
                );
            }
        }
    }

    /// Quiet right-margin single-finger touch zoom strokes (`+` at `(x, y_plus)`, `-` at `(x, y_minus)`).
    /// Whisper-clean hairline `20 px`, `#CBD5E1 @ 0.72` with subtle dark under-shadow — ZERO boxes!
    pub fn push_map_zoom_controls(&mut self, x: f32, y_plus: f32, y_minus: f32, alpha: f32) {
        if alpha <= 0.005 {
            return;
        }
        let half = 10.0f32;
        let shadow = [0.0, 0.0, 0.0, 0.75 * alpha];
        let fg = [0.796, 0.835, 0.882, 0.72 * alpha];

        // Subtle soft dark backing glows so strokes stay legible over bright Day arterials
        self.push_radial_glow(x, y_plus, 20.0, 0.12, [0.0, 0.0, 0.0, 0.42 * alpha]);
        self.push_radial_glow(x, y_minus, 20.0, 0.12, [0.0, 0.0, 0.0, 0.42 * alpha]);

        // "+"
        self.push_segment(
            x - half,
            y_plus + 1.0,
            x + half,
            y_plus + 1.0,
            3.2,
            shadow,
            true,
        );
        self.push_segment(
            x,
            y_plus - half + 1.0,
            x,
            y_plus + half + 1.0,
            3.2,
            shadow,
            true,
        );
        self.push_segment(x - half, y_plus, x + half, y_plus, 2.0, fg, true);
        self.push_segment(x, y_plus - half, x, y_plus + half, 2.0, fg, true);

        // "-"
        self.push_segment(
            x - half,
            y_minus + 1.0,
            x + half,
            y_minus + 1.0,
            3.2,
            shadow,
            true,
        );
        self.push_segment(x - half, y_minus, x + half, y_minus, 2.0, fg, true);
    }

    /// Minimal `2 px` hairline L-bracket ground scale bar at `(x, y)` (t6w spec).
    pub fn push_map_scale_bracket(&mut self, x: f32, y: f32, width_px: f32, alpha: f32) {
        if alpha <= 0.005 || width_px < 12.0 {
            return;
        }
        let tick_h = 6.0f32;
        let shadow = [0.0, 0.0, 0.0, 0.80 * alpha];
        let fg = [0.796, 0.835, 0.882, 0.88 * alpha];
        // Under-shadow
        self.push_segment(x, y + 1.0, x + width_px, y + 1.0, 3.4, shadow, false);
        self.push_segment(x, y - tick_h, x, y + 1.0, 3.4, shadow, false);
        self.push_segment(
            x + width_px,
            y - tick_h,
            x + width_px,
            y + 1.0,
            3.4,
            shadow,
            false,
        );
        // Foreground 2 px hairline bracket
        self.push_segment(x, y, x + width_px, y, 2.0, fg, false);
        self.push_segment(x, y - tick_h, x, y, 2.0, fg, false);
        self.push_segment(x + width_px, y - tick_h, x + width_px, y, 2.0, fg, false);
    }

    /// Subtle `18 px` center crosshair reticle shown ONLY when panned off vehicle (`#94A3B8 @ 0.55`).
    pub fn push_recenter_reticle(&mut self, cx: f32, cy: f32, alpha: f32) {
        if alpha <= 0.005 {
            return;
        }
        let inner = 3.5f32;
        let outer = 9.0f32;
        let fg = [0.580, 0.639, 0.722, 0.55 * alpha];
        self.push_segment(cx - outer, cy, cx - inner, cy, 1.5, fg, true);
        self.push_segment(cx + inner, cy, cx + outer, cy, 1.5, fg, true);
        self.push_segment(cx, cy - outer, cx, cy - inner, 1.5, fg, true);
        self.push_segment(cx, cy + inner, cx, cy + outer, 1.5, fg, true);
    }
}

#[inline]
pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
