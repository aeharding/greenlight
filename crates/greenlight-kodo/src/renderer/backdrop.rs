//! PASS 1–4: Quarter-res atmospheric mist, 3-level Dual-Kawase blur pyramid, and base composite.

use super::{FboTarget, KodoRenderer, BLUR_A_H, BLUR_A_W, BLUR_B_H, BLUR_B_W, BLUR_C_H, BLUR_C_W};
use crate::renderer::gl::*;
use crate::state::KodoFrameState;
use crate::{SCREEN_H, SCREEN_W};

impl KodoRenderer {
    pub(super) fn run_mist_pass(&mut self, f: &KodoFrameState) {
        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, self.fbo_mist.fbo);
            (gl.viewport)(0, 0, self.fbo_mist.w, self.fbo_mist.h);
            (gl.disable)(GL_BLEND);
            (gl.use_program)(self.mist.prog);
            (gl.uniform_1f)(self.mist.u_time, f.time_s);
            (gl.uniform_3f)(self.mist.u_col_a, f.col_a[0], f.col_a[1], f.col_a[2]);
            (gl.uniform_3f)(self.mist.u_col_b, f.col_b[0], f.col_b[1], f.col_b[2]);
            (gl.uniform_1f)(self.mist.u_set_w, f.screen_w[1]);
            (gl.uniform_1f)(self.mist.u_wake, f.wake);
            (gl.uniform_1f)(self.mist.u_cam_z, f.cam_z);
            (gl.uniform_1f)(self.mist.u_cam_vel, f.cam_vel);
            (gl.uniform_4f)(
                self.mist.u_cam_pose,
                f.cam_pose[0],
                f.cam_pose[1],
                f.cam_pose[2],
                f.cam_pose[3],
            );
            (gl.uniform_2f)(self.mist.u_focus_pos, f.focus_pos[0], f.focus_pos[1]);
            (gl.uniform_1f)(self.mist.u_home_shift, f.home_scroll);
            (gl.uniform_1f)(self.mist.u_day_w, f.day_w);
            (gl.uniform_1f)(self.mist.u_ripple, f.ripple);
            self.draw_static_2d_strip(self.vbo_fs_quad);
        }
        self.last_stats.draw_calls += 1;
    }

    pub(super) fn run_kawase_pyramid(
        &mut self,
        src_tex: GLuint,
        is_external: bool,
        fallback_2d_tex: GLuint,
        sat_boost: f32,
        vib_gain: f32,
    ) {
        // K1: 800x480 (top-down texture) -> 200x120 (fbo_blur_a, flipped to bottom-up FBO orientation!)
        self.kawase_pass(
            src_tex,
            is_external,
            fallback_2d_tex,
            &self.fbo_blur_a,
            1.0 / SCREEN_W as f32,
            1.0 / SCREEN_H as f32,
            1.5,
            sat_boost,
            1.0,
            0.0,
        );
        // K2: 200x120 -> 100x60 (fbo_blur_b)
        self.kawase_pass(
            self.fbo_blur_a.tex,
            false,
            self.fbo_blur_a.tex,
            &self.fbo_blur_b,
            0.5 / BLUR_A_W as f32,
            0.5 / BLUR_A_H as f32,
            1.5,
            1.0,
            0.0,
            0.0,
        );
        // K3: 100x60 -> 50x30 (fbo_blur_c)
        self.kawase_pass(
            self.fbo_blur_b.tex,
            false,
            self.fbo_blur_b.tex,
            &self.fbo_blur_c,
            0.5 / BLUR_B_W as f32,
            0.5 / BLUR_B_H as f32,
            1.75,
            1.0,
            0.0,
            0.0,
        );
        // K4: 50x30 -> 100x60 (fbo_blur_b, final smooth ~28px optical blur + optional Apple Dark Vibrancy!)
        self.kawase_pass(
            self.fbo_blur_c.tex,
            false,
            self.fbo_blur_c.tex,
            &self.fbo_blur_b,
            0.5 / BLUR_C_W as f32,
            0.5 / BLUR_C_H as f32,
            1.25,
            1.0,
            0.0,
            vib_gain,
        );
        self.last_stats.draw_calls += 4;
    }

    #[allow(clippy::too_many_arguments)]
    fn kawase_pass(
        &self,
        src_tex: GLuint,
        is_external: bool,
        fallback_2d_tex: GLuint,
        dst: &FboTarget,
        half_px_x: f32,
        half_px_y: f32,
        offset: f32,
        sat: f32,
        flip_y: f32,
        vib_gain: f32,
    ) {
        let gl = &self.gl;
        // Strictly pair `GL_TEXTURE_EXTERNAL_OES` with `samplerExternalOES` (never bind an
        // external texture object to `GL_TEXTURE_2D`, which causes GL_INVALID_OPERATION on etnaviv!).
        let (prog_info, target, bound_tex, used_ext) = if is_external {
            if let Some(ref ext) = self.kawase_ext {
                (ext, GL_TEXTURE_EXTERNAL_OES, src_tex, true)
            } else {
                (&self.kawase, GL_TEXTURE_2D, fallback_2d_tex, false)
            }
        } else {
            (&self.kawase, GL_TEXTURE_2D, src_tex, false)
        };
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, dst.fbo);
            (gl.viewport)(0, 0, dst.w, dst.h);
            (gl.disable)(GL_BLEND);
            (gl.use_program)(prog_info.prog);
            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(target, bound_tex);
            (gl.uniform_1i)(prog_info.u_tex, 0);
            (gl.uniform_2f)(prog_info.u_half_pixel, half_px_x, half_px_y);
            (gl.uniform_1f)(prog_info.u_offset, offset);
            (gl.uniform_1f)(prog_info.u_sat, sat);
            (gl.uniform_1f)(prog_info.u_flip_y, flip_y);
            if prog_info.u_vib_gain >= 0 {
                (gl.uniform_1f)(prog_info.u_vib_gain, vib_gain);
            }
            self.draw_static_2d_strip(self.vbo_fs_quad);
            if used_ext {
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
        }
    }

    pub(super) fn draw_base_composite(&mut self, f: &KodoFrameState, target_fbo: GLuint) {
        let gl = &self.gl;

        // FMVSS 111 external zero-copy ADV7180 CSI Reverse camera path (`GL_TEXTURE_EXTERNAL_OES`)
        if let (true, Some((rev_tex, true)), Some(rev_ext)) =
            (f.rev_w > 0.5, self.external_reverse_tex, &self.reverse_ext)
        {
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.use_program)(rev_ext.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, rev_tex);
                (gl.uniform_1i)(rev_ext.u_rev_tex, 0);
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            self.last_stats.draw_calls += 1;
            return;
        }

        // Vivante GC2000 60.0 FPS fast-path: settled fullscreen live external-OES CarPlay
        // (zero mist, zero blur, zero zoom) -> single-texture `REVERSE_EXT_FRAG` blit.
        // Eliminates 2 wasted full-screen DRAM fetches (`uMistTex` + `uCarPlayBlur`) and all
        // composite mix/zoom ALU while CODA960 decodes 12+ Mbps H.264 on shared LPDDR2.
        if let (true, Some((cp_tex, true)), Some(direct_ext)) = (
            f.cp_w >= 0.999 && f.rev_w <= 0.001 && f.wake >= 0.999,
            self.external_carplay_tex,
            &self.reverse_ext,
        ) {
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.use_program)(direct_ext.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, cp_tex);
                (gl.uniform_1i)(direct_ext.u_rev_tex, 0);
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            self.last_stats.draw_calls += 1;
            return;
        }

        // Pair `GL_TEXTURE_EXTERNAL_OES` strictly with `COMPOSITE_EXT_FRAG` (`samplerExternalOES`).
        // When settled outside sharp CarPlay (`f.cp_w <= 0.001`), `blurMix == 1.0` so `uCarPlaySharp`
        // is never sampled: select pure-2D `COMPOSITE_FRAG` so Vivante GC2000 avoids binding
        // `GL_TEXTURE_EXTERNAL_OES` / NV12 multi-plane shader lowering on Home/Settings/FM!
        let use_ext_sharp = f.cp_w > 0.001;
        let (comp, cp_target, cp_tex, cp_used_ext) =
            match (use_ext_sharp, self.external_carplay_tex, &self.composite_ext) {
                (true, Some((tex, true)), Some(comp_ext)) => {
                    (comp_ext, GL_TEXTURE_EXTERNAL_OES, tex, true)
                }
                (true, Some((tex, false)), _) => (&self.composite, GL_TEXTURE_2D, tex, false),
                _ => (&self.composite, GL_TEXTURE_2D, self.tex_carplay, false),
            };
        let rev_tex_2d = match self.external_reverse_tex {
            Some((tex, false)) => tex,
            _ => self.tex_reverse,
        };

        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
            (gl.disable)(GL_BLEND);
            (gl.use_program)(comp.prog);

            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, self.fbo_mist.tex);
            (gl.uniform_1i)(comp.u_mist_tex, 0);

            (gl.active_texture)(GL_TEXTURE1);
            (gl.bind_texture)(cp_target, cp_tex);
            (gl.uniform_1i)(comp.u_cp_sharp, 1);

            (gl.active_texture)(GL_TEXTURE0 + 2);
            (gl.bind_texture)(GL_TEXTURE_2D, self.fbo_blur_b.tex);
            (gl.uniform_1i)(comp.u_cp_blur, 2);

            (gl.active_texture)(GL_TEXTURE0 + 3);
            (gl.bind_texture)(GL_TEXTURE_2D, rev_tex_2d);
            (gl.uniform_1i)(comp.u_rev_tex, 3);

            (gl.uniform_1f)(comp.u_cp_w, f.cp_w);
            (gl.uniform_1f)(comp.u_cp_bg_vis, f.cp_bg_vis);
            (gl.uniform_1f)(comp.u_wake, f.wake);
            (gl.uniform_1f)(comp.u_day_w, f.day_w);
            (gl.uniform_1f)(comp.u_rev_w, f.rev_w);

            self.draw_static_2d_strip(self.vbo_fs_quad);

            if cp_used_ext {
                (gl.active_texture)(GL_TEXTURE1);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            (gl.active_texture)(GL_TEXTURE0);
        }
        self.last_stats.draw_calls += 1;
    }
}
