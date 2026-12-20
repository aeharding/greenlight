//! Wave 22B: Sculpted Low-Profile Mazda Crest Boot Veil (`Obsidian Ghost`) + bottom-right
//! Kodo luminous arc spinner & paired device whisper.
//!
//! Renders 100% locked optical physics from `crest.html`:
//! - Pure `#000000` obsidian glass + tight `~303x243 px` textured quad (`272 px` visual crest width)
//!   centered at `(400, 230.4)` (`< 0.35 ms` on Vivante GC2000).
//! - Slow `7.2 s` architectural traveling point-light pass starting at `u = 0.16` (grazing left
//!   flank immediately on LCD reveal) with `250 ms` smooth cold-boot reveal fade-in.
//! - Bottom-right ISO 15008 `22 px` Regular Inter paired device name (`x_right = 764, y = 438`)
//!   + `12 px` gap + `24x24 px` rotating Kodo mint-to-white arc spinner (`1.25 s/rev`).

use std::f32::consts::PI;

use super::{KodoRenderer, ORTHO_800X480};
use crate::crest_normal::{CREST_NORMAL_HEIGHT, CREST_NORMAL_WIDTH};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::gl::*;
use crate::state::{
    BOOT_VEIL_REVEAL_FADE_SECS, BOOT_VEIL_SWEEP_PERIOD_SECS, BOOT_VEIL_SWEEP_START_U, KodoEngine,
    KodoFrameState,
};

/// Visual sculpted Mazda emblem width in logical 800x480 pixels (`crest.html` locked spec).
pub const CREST_VISUAL_WIDTH_PX: f32 = 272.0;
/// Fraction of normal-map texture width occupied by the outer Mazda shield (`1.456 / 1.62`).
const CREST_TEX_FILL_RATIO: f32 = 1.456 / 1.62;
/// Textured quad width in logical pixels (`~302.64 px`).
pub const CREST_QUAD_W_PX: f32 = CREST_VISUAL_WIDTH_PX / CREST_TEX_FILL_RATIO;
/// Textured quad height in logical pixels (`~242.74 px`, preserving `384:308` square texels).
pub const CREST_QUAD_H_PX: f32 =
    CREST_QUAD_W_PX * (CREST_NORMAL_HEIGHT as f32 / CREST_NORMAL_WIDTH as f32);
/// Quad center X in logical 800x480 pixels (metric `0.0`).
pub const CREST_CENTER_X_PX: f32 = 400.0;
/// Quad center Y in logical 800x480 pixels (metric `+0.02` in Cartesian +Y up -> `230.4 px`).
pub const CREST_CENTER_Y_PX: f32 = (0.5 - 0.02) * 480.0;
/// Point-light elevation above glass plane in metric units (`crest.html` locked `lightZ = 0.17`).
pub const CREST_LIGHT_Z: f32 = 0.17;

/// Bottom-right anchor layout (`right: 36 px, bottom: 30 px`, `24 px` spinner -> center `y = 438`).
const WHISPER_RIGHT_X: f32 = 764.0;
const WHISPER_CENTER_Y: f32 = 438.0;
const WHISPER_FONT_PX: f32 = 22.0;
const WHISPER_GAP_PX: f32 = 12.0;
const WHISPER_SPINNER_BOX_PX: f32 = 24.0;
const WHISPER_SPINNER_RADIUS_PX: f32 = 9.0;
const WHISPER_MAX_TEXT_W_PX: f32 = 420.0;
const WHISPER_OPACITY: f32 = 0.64;

/// Instantaneous 3D point-light position & smooth envelope in Cartesian metric coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrestLightState {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub energy: f32,
}

/// Evaluate the locked `Obsidian Ghost` traveling point-light sweep at `elapsed_s` seconds after
/// LCD reveal (`7.2 s` period, `u = 0.16` initial phase, `250 ms` reveal fade-in, `easeInOutQuad`).
pub fn compute_crest_light_state(elapsed_s: f32) -> CrestLightState {
    let t = elapsed_s.max(0.0);
    let u = (t / BOOT_VEIL_SWEEP_PERIOD_SECS + BOOT_VEIL_SWEEP_START_U).rem_euclid(1.0);
    let s = if u < 0.5 {
        2.0 * u * u
    } else {
        let m = -2.0 * u + 2.0;
        1.0 - 0.5 * m * m
    };
    let lx = -0.76 + 1.52 * s;
    let ly = 0.18 * (s * PI * 0.92).cos() + 0.03;

    let reveal_fade = (t / BOOT_VEIL_REVEAL_FADE_SECS).min(1.0);
    let fade_in = (u / 0.14).clamp(0.0, 1.0);
    let fade_out = ((1.0 - u) / 0.16).clamp(0.0, 1.0);
    let ss_in = fade_in * fade_in * (3.0 - 2.0 * fade_in);
    let ss_out = fade_out * fade_out * (3.0 - 2.0 * fade_out);

    CrestLightState {
        x: lx,
        y: ly,
        z: CREST_LIGHT_Z,
        energy: reveal_fade * ss_in * ss_out,
    }
}

impl KodoRenderer {
    /// Draw the Sculpted Low-Profile Mazda Crest quad + bottom-right Kodo spinner & paired device
    /// whisper onto the currently bound framebuffer with `(alpha, scale)`.
    ///
    /// Expects the backdrop behind it to already be rendered (pure `#000000` on steady `Active`
    /// Boot Veil, live `UNBLUR_EXT_FRAG` on `ExitingToCarPlay`, or dimmed Home on `ExitingToHome`).
    pub(super) fn draw_boot_veil_layer(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        alpha: f32,
        scale: f32,
    ) {
        let a = alpha.clamp(0.0, 1.0);
        if a <= 0.002 {
            return;
        }
        #[cfg(test)]
        {
            self.last_stats.boot_veil_drawn = true;
            self.last_stats.boot_veil_alpha_drawn = a;
        }
        let sc = scale.clamp(0.85, 1.15);
        let light = compute_crest_light_state(f.boot_veil_elapsed_s);

        if let (Some(prog), Some(tex_normal)) =
            (self.ensure_crest_veil(), self.ensure_tex_crest_normal())
        {
            let half_w = CREST_QUAD_W_PX * 0.5 * sc;
            let half_h = CREST_QUAD_H_PX * 0.5 * sc;
            let gl = &self.gl;
            let opaque_mask = if a >= 0.999
                || f.boot_veil_phase == crate::state::BootVeilPhase::ExitingToCarPlay
            {
                1.0
            } else {
                0.0
            };
            unsafe {
                (gl.enable)(GL_BLEND);
                (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                (gl.use_program)(prog.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_2D, tex_normal);
                (gl.uniform_1i)(prog.u_normal_map, 0);
                (gl.uniform_4f)(
                    prog.u_quad_rect,
                    CREST_CENTER_X_PX,
                    CREST_CENTER_Y_PX,
                    half_w,
                    half_h,
                );
                (gl.uniform_3f)(prog.u_light_pos, light.x, light.y, light.z);
                (gl.uniform_4f)(prog.u_veil_params, light.energy, a, opaque_mask, 0.0);
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.bind_texture)(GL_TEXTURE_2D, 0);
            }
            self.last_stats.draw_calls += 1;
        }

        // Bottom-right paired device whisper (`22 px` Regular Inter) + `24x24` Kodo arc spinner.
        let label = engine.boot_veil_device_label();
        let text_w = self.text.measure_truncated(
            label,
            WHISPER_MAX_TEXT_W_PX,
            FontWeight::Regular,
            WHISPER_FONT_PX,
        );
        let spinner_cx = WHISPER_RIGHT_X - text_w - WHISPER_GAP_PX - WHISPER_SPINNER_BOX_PX * 0.5;
        let whisper_a = WHISPER_OPACITY * a;

        self.ribbons.clear();
        self.ribbons.push_kodo_spinner(
            spinner_cx,
            WHISPER_CENTER_Y,
            WHISPER_SPINNER_RADIUS_PX,
            f.boot_veil_elapsed_s,
            whisper_a,
        );
        self.flush_ribbons(&ORTHO_800X480, false);

        self.text.clear();
        self.text.push_truncated(
            label,
            WHISPER_MAX_TEXT_W_PX,
            WHISPER_RIGHT_X,
            WHISPER_CENTER_Y,
            FontWeight::Regular,
            WHISPER_FONT_PX,
            TextAlign::Right,
            [241.0 / 255.0, 245.0 / 255.0, 249.0 / 255.0, whisper_a],
        );
        self.flush_text(&ORTHO_800X480, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crest_light_sweep_matches_crest_html_locked_trajectory() {
        // At t = 0.0 s: u = 0.16 (grazing left flank!), revealFade = 0.0 -> energy = 0.0
        let s0 = compute_crest_light_state(0.0);
        assert!(s0.x < -0.65 && s0.x > -0.72, "t=0 lx={}", s0.x);
        assert!(s0.y > 0.19 && s0.y < 0.22, "t=0 ly={}", s0.y);
        assert_eq!(s0.z, CREST_LIGHT_Z);
        assert_eq!(s0.energy, 0.0);

        // At t = 0.30 s: revealFade = 1.0, u ~ 0.2017 -> left rim catches full light!
        let s03 = compute_crest_light_state(0.30);
        assert!(s03.x < -0.58 && s03.x > -0.68, "t=0.3 lx={}", s03.x);
        assert!(
            (s03.energy - 1.0).abs() < 1e-4,
            "t=0.3 energy={}",
            s03.energy
        );

        // At t = 2.0 s: u ~ 0.4378 -> sweeping across left/center gull-wing V!
        let s20 = compute_crest_light_state(2.0);
        assert!(s20.x > -0.25 && s20.x < 0.0, "t=2.0 lx={}", s20.x);
        assert!(
            (s20.energy - 1.0).abs() < 1e-4,
            "t=2.0 energy={}",
            s20.energy
        );

        // Periodicity at 7.2 s: exact same position after full architectural sweep
        let s_next = compute_crest_light_state(0.30 + BOOT_VEIL_SWEEP_PERIOD_SECS);
        assert!((s_next.x - s03.x).abs() < 1e-4);
        assert!((s_next.y - s03.y).abs() < 1e-4);
    }
}
