//! 48-point twin-contour morphing focal glyph (`CarPlay` <-> `FM / USB` <-> `Settings`).
//!
//! Exact sampling equations from `index.html` lines 764–802 and smoothstep interpolation
//! from lines 1600–1644, strictly zero-allocation.

use core::f32::consts::PI;

use super::MORPH_N;

/// Twin 49-vertex contours (`0..=MORPH_N`) for one Home focal emblem.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlyphShape {
    pub a: [[f32; 2]; MORPH_N + 1],
    pub b: [[f32; 2]; MORPH_N + 1],
}

/// Samples the exact 49-point twin-contour focal emblem for stop `idx`:
/// - `0`: CarPlay — sculpted superellipse aperture (A) + curved inner play-drop (B)
/// - `1`: FM / USB Audio — primary harmonic sine wave (A) + counter-harmonic silk wave (B)
/// - `2` (or any `>= 2`): Settings — interlocking fluid dual-orbital rings tilted ±34° (`0.58 rad`)
pub fn sample_glyph(idx: usize) -> GlyphShape {
    let mut a = [[0.0f32; 2]; MORPH_N + 1];
    let mut b = [[0.0f32; 2]; MORPH_N + 1];

    let (s1, c1) = 0.58_f32.sin_cos();

    for i in 0..=MORPH_N {
        let u = (i as f32) / (MORPH_N as f32);
        let th = u * PI * 2.0;

        if idx == 0 {
            // CarPlay: Sculpted superellipse aperture (A) + curved inner play-drop (B)
            let (s, c) = th.sin_cos();
            let ax = if c == 0.0 {
                0.0
            } else {
                c.signum() * c.abs().powf(0.65) * 16.0
            };
            let ay = if s == 0.0 {
                0.0
            } else {
                s.signum() * s.abs().powf(0.65) * 12.0
            };
            a[i] = [ax, ay];

            let tri_a = u * 3.0;
            let p0 = [-4.2_f32, -5.5_f32];
            let p1 = [6.5_f32, 0.0_f32];
            let p2 = [-4.2_f32, 5.5_f32];
            let (bx, by) = if tri_a < 1.0 {
                (p0[0] + (p1[0] - p0[0]) * tri_a, p0[1] + (p1[1] - p0[1]) * tri_a)
            } else if tri_a < 2.0 {
                let f = tri_a - 1.0;
                (p1[0] + (p2[0] - p1[0]) * f, p1[1] + (p2[1] - p1[1]) * f)
            } else {
                let f = tri_a - 2.0;
                (
                    p2[0] + (p0[0] - p2[0]) * f + (f * PI).sin() * 1.8,
                    p2[1] + (p0[1] - p2[1]) * f,
                )
            };
            b[i] = [bx, by];
        } else if idx == 1 {
            // FM / USB Audio: Flowing primary harmonic sine wave (A) + counter-harmonic silk wave (B)
            let x = -19.0 + u * 38.0;
            let env = (u * PI).sin();
            a[i] = [x, -(u * PI * 3.0).sin() * 11.5 * env];
            b[i] = [x, (u * PI * 2.5 + 0.5).sin() * 8.5 * env];
        } else {
            // Settings: Interlocking fluid dual-orbital rings (A tilted +34°, B tilted -34°)
            let rx = 15.5_f32;
            let ry = 7.4_f32;
            let (sth, cth) = th.sin_cos();
            let px = cth * rx;
            let py = sth * ry;
            a[i] = [px * c1 - py * s1, px * s1 + py * c1];
            b[i] = [px * c1 + py * s1, -px * s1 + py * c1];
        }
    }

    GlyphShape { a, b }
}

/// Precomputes all 3 focal glyph stops once at `KodoEngine::new()`.
pub fn sample_all_glyphs() -> [GlyphShape; 3] {
    [sample_glyph(0), sample_glyph(1), sample_glyph(2)]
}

/// Smoothstep-interpolates the 49 twin-contour vertices for continuous `scroll_pos` (`0.0..=2.0`)
/// directly into `out_a` and `out_b` with zero heap allocations.
pub fn morph_glyph_into(
    shapes: &[GlyphShape; 3],
    scroll_pos: f32,
    out_a: &mut [[f32; 2]; MORPH_N + 1],
    out_b: &mut [[f32; 2]; MORPH_N + 1],
) {
    let clamped = scroll_pos.clamp(0.0, 2.0);
    let i0 = (clamped.floor() as usize).min(2);
    let i1 = (i0 + 1).min(2);
    let raw_f = clamped - (i0 as f32);
    let f = raw_f * raw_f * (3.0 - 2.0 * raw_f);

    let g0 = &shapes[i0];
    let g1 = &shapes[i1];

    for k in 0..=MORPH_N {
        out_a[k][0] = g0.a[k][0] + (g1.a[k][0] - g0.a[k][0]) * f;
        out_a[k][1] = g0.a[k][1] + (g1.a[k][1] - g0.a[k][1]) * f;
        out_b[k][0] = g0.b[k][0] + (g1.b[k][0] - g0.b[k][0]) * f;
        out_b[k][1] = g0.b[k][1] + (g1.b[k][1] - g0.b[k][1]) * f;
    }
}
