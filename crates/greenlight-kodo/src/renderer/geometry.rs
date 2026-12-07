//! Zero-allocation geometry-tight ribbon, glow, vector-glyph, and stack-string builders.
//!
//! Strictly obeys Rule 06: pre-allocates its vertex buffer ONCE at init (`MAX_RIBBON_VERTS`),
//! extruding tight triangle-strip meshes right around every luminous curve (<12% screen fill)
//! instead of evaluating full-screen fragment SDF loops on the Vivante GC2000.

use core::fmt::{self, Write};
use std::f32::consts::PI;

use greenlight_hal::HudManeuver;

use crate::state::{AudioStream, MORPH_N};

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
    fn push_quad(&mut self, tl: RibbonVertex, tr: RibbonVertex, bl: RibbonVertex, br: RibbonVertex) {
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
        let mk = |x, y, c: [f32; 4]| RibbonVertex {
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
            mk(x0, y0, top_col),
            mk(x1, y0, top_col),
            mk(x0, y1, bot_col),
            mk(x1, y1, bot_col),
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
    pub fn push_gaussian_aura(
        &mut self,
        cx: f32,
        cy: f32,
        rx: f32,
        ry: f32,
        color: [f32; 4],
    ) {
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
            self.pts_scratch.push((x, y, [mr, mg, mb, taper * mist_gain]));
        }
        self.extrude_scratch(24.0, 0.075, false);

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
            let p = (t_sec * 0.14 + (k as f32) / 3.0).rem_euclid(1.0);
            let base_rad = 68.0 + p * 168.0;
            let life_alpha = smoothstep(0.0, 0.22, p)
                * smoothstep(1.0, 0.38, p)
                * 0.18
                * weight
                * day_boost;
            if life_alpha <= 0.002 {
                continue;
            }
            self.pts_scratch.clear();
            for i in 0..=steps {
                // Extend slightly below horizontal so smoothstep(0.18, -0.35, sin_a) fades both ends to 0.0
                let u = i as f32 / steps as f32;
                let ang = -PI * 1.12 + u * (PI * 1.24);
                let wave = 4.2 * (ang * 3.0 + t_sec * 0.85 - base_rad * 0.022).sin();
                let rad = base_rad + wave;
                let sin_a = ang.sin();
                let upper_mask = smoothstep(0.18, -0.35, sin_a);
                let a = life_alpha * upper_mask;
                self.pts_scratch
                    .push((400.0 + ang.cos() * rad, 206.0 + sin_a * rad, [rgb[0], rgb[1], rgb[2], a]));
            }
            self.extrude_scratch(7.0, 0.50, false);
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
        let scale = 1.18 * (1.0 + (t_sec * 1.4).sin() * 0.025);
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
        push_contour(self, glyph_a, alpha * 0.24, 7.0, 0.42);
        // Crisp primary contour A
        push_contour(self, glyph_a, alpha * 0.94, 2.1, -0.30);
        // Secondary contour B
        push_contour(self, glyph_b, alpha * 0.62, 1.65, -0.32);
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
                96.0,
                36.0,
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
            self.pts_scratch.push((x, y, [mr, mg, mb, taper * mist_gain]));
        }
        self.extrude_scratch(22.0, 0.075, false);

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
        let sx0 = 448.0 + (296.0 - 448.0) * takeover_w;
        let sx1 = 632.0 + (626.0 - 632.0) * takeover_w;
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
                let in_span = smoothstep(sx0 - 6.0, sx0 + 8.0, x) * smoothstep(sx1 + 6.0, sx1 - 8.0, x);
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
                    smoothstep(fill_x + 6.0, fill_x - 4.0, x)
                        * smoothstep(sx0 - 4.0, sx0 + 6.0, x)
                };
                let crest_env = (-((x - fill_x) / 76.0).powi(2)).exp();
                let wave = (x * 0.032 - t_sec * 1.4 + fi * 0.65).sin()
                    * (0.9 + 3.4 * crest_env)
                    * (0.45 + 0.55 * slider_norm)
                    * (1.0 - fi.abs() * 0.25);
                let spread_y = fi * (1.2 + 2.4 * crest_env) * (0.35 + 0.65 * lit);
                let ws = (1.0 - fi.abs() * 0.28) * (0.18 + 0.48 * lit);
                let a = ws * in_span * takeover_w * vis * day_boost;
                self.pts_scratch
                    .push((x, row_y + wave + spread_y, [silk_rgb[0], silk_rgb[1], silk_rgb[2], a]));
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
            [silk_rgb[0], silk_rgb[1], silk_rgb[2], 0.96 * takeover_w * vis * day_boost],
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
                self.pts_scratch.push((cx + ang.cos() * rad, cy_arc + ang.sin() * rad, c));
            }
            self.extrude_scratch(half_w, aa, false);
        }
        // Bottom dot
        self.push_disc(cx, cy_arc - 0.5 * scale, 1.55 * scale, color);
    }

    /// Unified sub-screen top-left hairline Back chevron `<` at `(36, 34)`.
    pub fn push_back_chevron(&mut self, color: [f32; 4]) {
        self.push_segment(41.0, 24.0, 31.0, 34.0, 2.4, color, true);
        self.push_segment(31.0, 34.0, 41.0, 44.0, 2.4, color, true);
    }

    /// Volume stream glyph at `(cx, cy)`: Music speaker, Nav wing, or Phone crescent.
    pub fn push_volume_stream_glyph(
        &mut self,
        stream: AudioStream,
        cx: f32,
        cy: f32,
        muted: bool,
        alpha: f32,
    ) {
        if alpha <= 0.005 {
            return;
        }
        match stream {
            AudioStream::Nav => {
                // Bright #E0F2FE sky-crystal tint for instant noon-sunlight legibility at 32"
                let c = [0.878, 0.949, 0.996, alpha];
                self.push_segment(cx, cy - 11.0, cx + 9.0, cy + 9.0, 2.0, c, true);
                self.push_segment(cx + 9.0, cy + 9.0, cx, cy + 4.5, 2.0, c, true);
                self.push_segment(cx, cy + 4.5, cx - 9.0, cy + 9.0, 2.0, c, true);
                self.push_segment(cx - 9.0, cy + 9.0, cx, cy - 11.0, 2.0, c, true);
            }
            AudioStream::Phone => {
                let c = [0.525, 0.937, 0.675, alpha];
                // Cubic Bezier crescent from (-7.5,-8) to (8.5,7.5)
                self.pts_scratch.clear();
                let segs = 14usize;
                for i in 0..=segs {
                    let t = i as f32 / segs as f32;
                    let inv = 1.0 - t;
                    let px = inv * inv * inv * -7.5
                        + 3.0 * inv * inv * t * -10.0
                        + 3.0 * inv * t * t * -2.5
                        + t * t * t * 8.5;
                    let py = inv * inv * inv * -8.0
                        - 3.0 * inv * inv * t
                        + 3.0 * inv * t * t * 9.0
                        + t * t * t * 7.5;
                    self.pts_scratch.push((cx + px, cy + py, c));
                }
                self.extrude_scratch(1.8, -0.32, false);
                // Resonance arc
                self.pts_scratch.clear();
                for i in 0..=10 {
                    let ang = -1.25 + 1.50 * (i as f32 / 10.0);
                    self.pts_scratch
                        .push((cx + 2.5 + ang.cos() * 5.5, cy - 2.5 + ang.sin() * 5.5, c));
                }
                self.extrude_scratch(1.5, -0.32, false);
            }
            AudioStream::Music => {
                let c = if muted {
                    [0.722, 0.769, 0.831, alpha * 0.65]
                } else {
                    [1.0, 1.0, 1.0, alpha]
                };
                let pts = [
                    (cx - 9.0, cy - 4.0),
                    (cx - 4.0, cy - 4.0),
                    (cx + 2.0, cy - 9.0),
                    (cx + 2.0, cy + 9.0),
                    (cx - 4.0, cy + 4.0),
                    (cx - 9.0, cy + 4.0),
                ];
                for i in 0..pts.len() {
                    let a = pts[i];
                    let b = pts[(i + 1) % pts.len()];
                    self.push_segment(a.0, a.1, b.0, b.1, 1.9, c, true);
                }
                if !muted {
                    for &(r, span) in &[(5.5f32, 0.70f32), (9.5f32, 0.65f32)] {
                        self.pts_scratch.clear();
                        for i in 0..=10 {
                            let ang = -span + 2.0 * span * (i as f32 / 10.0);
                            self.pts_scratch
                                .push((cx + 3.0 + ang.cos() * r, cy + ang.sin() * r, c));
                        }
                        self.extrude_scratch(1.65, -0.32, false);
                    }
                } else {
                    self.push_segment(cx + 6.0, cy - 4.0, cx + 12.0, cy + 4.0, 2.0, c, true);
                    self.push_segment(cx + 12.0, cy - 4.0, cx + 6.0, cy + 4.0, 2.0, c, true);
                }
            }
        }
    }

    /// Whisper-quiet bottom-edge Volume filament + 2 low-amplitude silk threads + pinpoint crest tip.
    pub fn push_volume_filament(
        &mut self,
        vol_norm: f32,
        vol_impulse: f32,
        rgb: [f32; 3],
        alpha: f32,
        t_sec: f32,
    ) {
        if alpha <= 0.01 {
            return;
        }
        let vy = 477.5;
        let vx0 = 10.0;
        let vx1 = 790.0;
        let v_fill = vx0 + vol_norm.clamp(0.0, 1.0) * (vx1 - vx0);
        let energy = (0.08 + 0.92 * vol_norm.clamp(0.0, 1.0).powf(0.9)) * (1.0 + 0.14 * vol_impulse);

        // 1. Subtle full-width bottom edge hairline
        self.push_tapered_h_beam(400.0, vy, 380.0, 0.25, 2.4, 1.5, [rgb[0], rgb[1], rgb[2], 0.16 * alpha], 24);

        if v_fill > vx0 + 2.0 {
            // 2. Barely-there 14px upward light whisper hugging only the bottom edge
            self.push_gradient_rect(
                vx0,
                462.0,
                v_fill,
                vy,
                [rgb[0], rgb[1], rgb[2], 0.0],
                [rgb[0], rgb[1], rgb[2], 0.08 * energy * alpha],
            );

            // 3. 2 whisper-delicate silk threads gliding gently off the bottom edge
            let span_w = (v_fill - vx0).max(1.0);
            let steps = ((span_w / 10.0).ceil() as usize).clamp(12, 80);
            for i in 1..=2 {
                let fi = i as f32;
                let col = [rgb[0], rgb[1], rgb[2], (0.22 - fi * 0.055) * alpha];
                self.pts_scratch.clear();
                for s in 0..=steps {
                    let u = s as f32 / steps as f32;
                    let x = vx0 + u * span_w;
                    let end_taper = (u * PI).sin().max(0.0).powf(0.6);
                    let crest_env = 0.30 + 0.70 * (-((x - v_fill) / 160.0).powi(2)).exp();
                    let arch = 0.5
                        + 0.5
                            * (x * (0.014 + fi * 0.003) - t_sec * (0.72 + 0.42 * vol_norm) + fi * 1.1)
                                .sin();
                    let y = vy - (0.8 + arch * (2.2 * fi) * energy * crest_env) * end_taper;
                    self.pts_scratch.push((x, y, col));
                }
                self.extrude_scratch(2.2, 1.4, false);
            }

            // 4. Precision fine luminous edge line + subtle glow
            self.pts_scratch.clear();
            self.pts_scratch.push((vx0, vy, [rgb[0], rgb[1], rgb[2], 0.86 * alpha]));
            self.pts_scratch.push((v_fill, vy, [rgb[0], rgb[1], rgb[2], 0.86 * alpha]));
            self.extrude_scratch(3.4, 1.35, false);
        }

        // 5. Refined small pinpoint crest halo + bright dot right on bottom edge
        let halo_r = 13.0 + 5.0 * vol_norm;
        self.push_radial_glow(
            v_fill,
            vy - 0.5,
            halo_r,
            0.22,
            [rgb[0], rgb[1], rgb[2], (if vol_norm > 0.01 { 0.55 } else { 0.25 }) * alpha],
        );
        self.push_disc(
            v_fill,
            vy - 0.5,
            if vol_norm > 0.01 { 2.1 } else { 1.5 },
            [1.0, 1.0, 1.0, (if vol_norm > 0.01 { 0.92 } else { 0.55 }) * alpha],
        );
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
        self.extrude_scratch(24.0, 0.075, false);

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
    /// `StandbyMode::Pairing` (#60a). Transitions cleanly to `push_pairing_emblem` Wi-Fi arcs
    /// once paired (`StandbyMode::DeviceList`). Zero heap allocations.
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

        // 2 outward-breathing symmetric side radio arcs (±32 deg left & right)
        let half_arc = 32.0f32.to_radians();
        let segs = 12usize;
        for k in 0..2 {
            let (rad, arc_alpha) = if active {
                let p = (t_sec * 0.55 + (k as f32) * 0.5).rem_euclid(1.0);
                let r = (23.0 + p * 14.0) * scale;
                let a = smoothstep(0.0, 0.24, p) * smoothstep(1.0, 0.34, p) * 0.80 * alpha;
                (r, a)
            } else {
                let r = (25.5 + (k as f32) * 8.5) * scale;
                let a = (0.48 - (k as f32) * 0.18) * alpha;
                (r, a)
            };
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
            let base_a = smoothstep(0.04, 0.26, u_k) * smoothstep(1.0, 0.80, u_k) * 0.36 * vis * day_boost;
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
                && (x - px).hypot(y - py) < 0.35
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
                let len = dx.hypot(dy);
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
                let len = dx.hypot(dy);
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
        let xform = |lx: f32, ly: f32| -> (f32, f32) {
            (cx + lx * cr - ly * sr, cy + lx * sr + ly * cr)
        };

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
            let len = dir_x.hypot(dir_y).max(1e-4);
            let ux = dir_x / len;
            let uy = dir_y / len;
            let px = -uy;
            let py = ux;
            let bx = tx - ux * head;
            let by = ty - uy * head;
            batch.push_segment(tx, ty, bx + px * head * 0.72, by + py * head * 0.72, stroke, color, true);
            batch.push_segment(tx, ty, bx - px * head * 0.72, by - py * head * 0.72, stroke, color, true);
        };

        match maneuver {
            HudManeuver::Straight | HudManeuver::KeepLeft | HudManeuver::KeepRight => {
                let tilt = match maneuver {
                    HudManeuver::KeepLeft => -s * 0.28,
                    HudManeuver::KeepRight => s * 0.28,
                    _ => 0.0,
                };
                self.push_segment(cx, cy + s * 0.82, cx + tilt, cy - s * 0.78, stroke, color, true);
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
                self.push_segment(cx + s * 0.26, cy + s * 0.82, cx + s * 0.26, elbow_y, stroke, color, true);
                self.push_segment(cx + s * 0.26, elbow_y, cx + dx, cy + dy, stroke, color, true);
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
                self.push_segment(cx - s * 0.26, cy + s * 0.82, cx - s * 0.26, elbow_y, stroke, color, true);
                self.push_segment(cx - s * 0.26, elbow_y, cx + dx, cy + dy, stroke, color, true);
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
                self.push_segment(cx + dir * rx, cy + s * 0.82, cx + dir * rx, top_y, stroke, color, true);
                self.pts_scratch.clear();
                for i in 0..=12 {
                    let a = -(i as f32 / 12.0) * PI;
                    self.pts_scratch.push((cx + dir * a.cos() * rx, top_y + a.sin() * rx, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, false);
                self.push_segment(cx - dir * rx, top_y, cx - dir * rx, cy + s * 0.48, stroke, color, true);
                draw_head(self, cx - dir * rx, cy + s * 0.48, 0.0, 1.0);
            }
            HudManeuver::RoundaboutExit(_) => {
                let r = s * 0.46;
                self.pts_scratch.clear();
                for i in 0..20 {
                    let a = (i as f32 / 20.0) * PI * 2.0;
                    self.pts_scratch.push((cx + a.cos() * r, cy + a.sin() * r, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, true);
                self.push_segment(cx, cy + s * 0.90, cx, cy + r, stroke, color, true);
                self.push_segment(cx + r * 0.70, cy - r * 0.70, cx + s * 0.80, cy - s * 0.80, stroke, color, true);
                draw_head(self, cx + s * 0.80, cy - s * 0.80, 1.0, -1.0);
            }
            HudManeuver::Arrive => {
                // Sculpted destination pin beacon (ring + filled inner jewel)
                let r = s * 0.55;
                self.pts_scratch.clear();
                for i in 0..24 {
                    let a = (i as f32 / 24.0) * PI * 2.0;
                    self.pts_scratch.push((cx + a.cos() * r, cy - s * 0.14 + a.sin() * r, color));
                }
                let half_w = (stroke * 0.5 + 0.75).max(1.0);
                let aa = -(0.75 / half_w).clamp(0.08, 0.35);
                self.extrude_scratch(half_w, aa, true);
                self.push_disc(cx, cy - s * 0.14, r * 0.38, color);
                self.push_segment(cx, cy + s * 0.42, cx, cy + s * 0.82, stroke * 0.9, color, true);
            }
            HudManeuver::OffRoute => {
                // Circular reroute arc with arrowhead
                let r = s * 0.56;
                self.pts_scratch.clear();
                for i in 0..=18 {
                    let a = -PI * 0.20 + (i as f32 / 18.0) * PI * 1.45;
                    self.pts_scratch.push((cx + a.cos() * r, cy + a.sin() * r, color));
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
        self.push_segment(x - half, y_plus + 1.0, x + half, y_plus + 1.0, 3.2, shadow, true);
        self.push_segment(x, y_plus - half + 1.0, x, y_plus + half + 1.0, 3.2, shadow, true);
        self.push_segment(x - half, y_plus, x + half, y_plus, 2.0, fg, true);
        self.push_segment(x, y_plus - half, x, y_plus + half, 2.0, fg, true);

        // "-"
        self.push_segment(x - half, y_minus + 1.0, x + half, y_minus + 1.0, 3.2, shadow, true);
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
        self.push_segment(x + width_px, y - tick_h, x + width_px, y + 1.0, 3.4, shadow, false);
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
