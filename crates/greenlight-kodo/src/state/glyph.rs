//! Precomputed Home contours for USB audio and the native Home transitions.
//! FM shares the CarPlay and Maps arcs directly in the renderer.

use core::f32::consts::PI;

use super::MORPH_N;

/// Twin 49-vertex contours (`0..=MORPH_N`) for one Home focal emblem.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlyphShape {
    pub a: [[f32; 2]; MORPH_N + 1],
    pub b: [[f32; 2]; MORPH_N + 1],
}

/// Samples the exact 49-point twin-contour focal emblem for stop `idx`:
/// - `0`: CarPlay — open ring (A) and rounded play mark (B)
/// - `1`: USB Audio — primary harmonic sine wave (A) + counter-harmonic silk wave (B)
/// - `2`: Offline Maps (#24) — compass meridian ring (A) + sculpted navigation chevron (B)
/// - `3`: Vehicle (Wave 29) — aerodynamic Kodo fastback roof/horizon sweep (A) + rocker panel (B)
/// - `4` (or any `>= 4`): Settings — interlocking fluid dual-orbital rings tilted ±34° (`0.58 rad`)
pub fn sample_glyph(idx: usize) -> GlyphShape {
    let mut a = [[0.0f32; 2]; MORPH_N + 1];
    let mut b = [[0.0f32; 2]; MORPH_N + 1];

    let (s1, c1) = 0.58_f32.sin_cos();

    for i in 0..=MORPH_N {
        let u = (i as f32) / (MORPH_N as f32);
        let th = u * PI * 2.0;

        if idx == 0 {
            // The ring opens 72 degrees toward a softly rounded, upright play mark.
            let (sin, cos) = (PI * (0.2 + 1.6 * u)).sin_cos();
            a[i] = [14.6 * cos, 14.6 * sin];
            let j = 3.0 * u;
            b[i] = if j <= 1.0 {
                [-3.22 + 10.61 * j, -6.14 * (1.0 - j)]
            } else if j <= 2.0 {
                [7.39 - 10.61 * (j - 1.0), 6.14 * (j - 1.0)]
            } else {
                [-3.22, 6.14 - 12.28 * (j - 2.0)]
            };
        } else if idx == 1 {
            // USB Audio: Flowing primary harmonic sine wave (A) + counter-harmonic silk wave (B)
            let x = -19.0 + u * 38.0;
            let env = (u * PI).sin();
            a[i] = [x, -(u * PI * 3.0).sin() * 11.5 * env];
            b[i] = [x, (u * PI * 2.5 + 0.5).sin() * 8.5 * env];
        } else if idx == 2 {
            // Offline Maps (#24): Compass bezel ring (A) + sculpted directional chevron (B)
            let (s, c) = th.sin_cos();
            // Start at six o'clock so the ring opens into the shoulder of the car.
            a[i] = [-s * 14.3, c * 14.3];

            // Closed 4-segment directional chevron centered inside compass ring
            let seg = u * 4.0;
            let p0 = [0.0_f32, -8.18_f32];
            let p1 = [6.57_f32, 6.72_f32];
            let p2 = [0.0_f32, 3.4_f32];
            let p3 = [-6.57_f32, 6.72_f32];
            let (bx, by) = if seg < 1.0 {
                (p0[0] + (p1[0] - p0[0]) * seg, p0[1] + (p1[1] - p0[1]) * seg)
            } else if seg < 2.0 {
                let f = seg - 1.0;
                (p1[0] + (p2[0] - p1[0]) * f, p1[1] + (p2[1] - p1[1]) * f)
            } else if seg < 3.0 {
                let f = seg - 2.0;
                (p2[0] + (p3[0] - p2[0]) * f, p2[1] + (p3[1] - p2[1]) * f)
            } else {
                let f = seg - 3.0;
                (p3[0] + (p0[0] - p3[0]) * f, p3[1] + (p0[1] - p3[1]) * f)
            };
            b[i] = [bx, by];
        } else if idx == 3 {
            // The ends of the bright shoulder line land at the outside tangents of the tires.
            let (start, c1, c2, end, t) = match i {
                0..=7 => (
                    [-16.7, 5.3],
                    [-21.2, 5.1],
                    [-22.0, 4.2],
                    [-21.0, 0.6],
                    u * 48.0 / 7.0,
                ),
                8..=15 => (
                    [-21.0, 0.6],
                    [-20.3, -2.0],
                    [-14.0, -2.6],
                    [-9.0, -3.4],
                    (u * 48.0 - 7.0) / 8.0,
                ),
                16..=27 => (
                    [-9.0, -3.4],
                    [-3.6, -7.1],
                    [-1.4, -9.0],
                    [3.7, -9.0],
                    (u * 48.0 - 15.0) / 12.0,
                ),
                28..=39 => (
                    [3.7, -9.0],
                    [12.4, -9.0],
                    [12.4, -4.7],
                    [19.9, -4.7],
                    (u * 48.0 - 27.0) / 12.0,
                ),
                _ => (
                    [19.9, -4.7],
                    [21.0, -3.9],
                    [24.0, 5.3],
                    [16.7, 5.3],
                    (u * 48.0 - 39.0) / 9.0,
                ),
            };
            let v = 1.0 - t;
            for k in 0..2 {
                a[i][k] = v * v * v * start[k]
                    + 3.0 * v * t * (v * c1[k] + t * c2[k])
                    + t * t * t * end[k];
            }
            a[i][0] *= 0.92;
            b[i] = [-7.7 + 15.4 * u, 5.3 - 0.18 * (PI * u).sin()];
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

/// Precomputes all 5 focal glyph stops once at `KodoEngine::new()`.
pub fn sample_all_glyphs() -> [GlyphShape; 5] {
    [
        sample_glyph(0),
        sample_glyph(1),
        sample_glyph(2),
        sample_glyph(3),
        sample_glyph(4),
    ]
}

/// Smoothstep-interpolates the 49 twin-contour vertices for continuous `scroll_pos` (`0.0..=4.0`)
/// directly into `out_a` and `out_b` with zero heap allocations.
pub fn morph_glyph_into(
    shapes: &[GlyphShape; 5],
    scroll_pos: f32,
    out_a: &mut [[f32; 2]; MORPH_N + 1],
    out_b: &mut [[f32; 2]; MORPH_N + 1],
) {
    let max_idx = shapes.len() - 1;
    let clamped = scroll_pos.clamp(0.0, max_idx as f32);
    let i0 = (clamped.floor() as usize).min(max_idx);
    let i1 = (i0 + 1).min(max_idx);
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
