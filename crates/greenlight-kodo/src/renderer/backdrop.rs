//! PASS 1–4: Quarter-res atmospheric mist, 3-level Dual-Kawase blur pyramid, and base composite.

use super::{FboTarget, KodoRenderer, BLUR_A_H, BLUR_A_W, BLUR_B_H, BLUR_B_W, BLUR_C_H, BLUR_C_W};
use crate::renderer::gl::*;
use crate::state::KodoFrameState;
use crate::{SCREEN_H, SCREEN_W};

impl KodoRenderer {
    pub(super) fn run_mist_pass(&mut self, f: &KodoFrameState) {
        let Some(fbo_mist) = self.ensure_fbo_mist() else {
            return;
        };
        let Some(mist) = self.ensure_mist() else {
            return;
        };
        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo_mist.fbo);
            (gl.viewport)(0, 0, fbo_mist.w, fbo_mist.h);
            (gl.disable)(GL_BLEND);
            (gl.use_program)(mist.prog);
            (gl.uniform_1f)(mist.u_time, f.time_s);
            (gl.uniform_3f)(mist.u_col_a, f.col_a[0], f.col_a[1], f.col_a[2]);
            (gl.uniform_3f)(mist.u_col_b, f.col_b[0], f.col_b[1], f.col_b[2]);
            (gl.uniform_1f)(mist.u_set_w, f.screen_w[1]);
            (gl.uniform_1f)(mist.u_wake, f.wake);
            (gl.uniform_1f)(mist.u_cam_z, f.cam_z);
            (gl.uniform_1f)(mist.u_cam_vel, f.cam_vel);
            (gl.uniform_4f)(
                mist.u_cam_pose,
                f.cam_pose[0],
                f.cam_pose[1],
                f.cam_pose[2],
                f.cam_pose[3],
            );
            (gl.uniform_2f)(mist.u_focus_pos, f.focus_pos[0], f.focus_pos[1]);
            (gl.uniform_1f)(mist.u_home_shift, f.home_scroll);
            (gl.uniform_1f)(mist.u_day_w, f.day_w);
            (gl.uniform_1f)(mist.u_ripple, f.ripple);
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
        let Some((fbo_blur_a, fbo_blur_b, fbo_blur_c)) = self.ensure_blur_fbos() else {
            return;
        };
        let Some(kawase_2d) = self.ensure_kawase() else {
            return;
        };
        let kawase_ext = if is_external {
            self.ensure_kawase_ext()
        } else {
            None
        };
        // K1: 800x480 (top-down texture) -> 200x120 (fbo_blur_a, flipped to bottom-up FBO orientation!)
        self.kawase_pass(
            kawase_2d,
            kawase_ext,
            src_tex,
            is_external,
            fallback_2d_tex,
            &fbo_blur_a,
            1.0 / SCREEN_W as f32,
            1.0 / SCREEN_H as f32,
            1.5,
            sat_boost,
            1.0,
            0.0,
        );
        // K2: 200x120 -> 100x60 (fbo_blur_b)
        self.kawase_pass(
            kawase_2d,
            None,
            fbo_blur_a.tex,
            false,
            fbo_blur_a.tex,
            &fbo_blur_b,
            0.5 / BLUR_A_W as f32,
            0.5 / BLUR_A_H as f32,
            1.5,
            1.0,
            0.0,
            0.0,
        );
        // K3: 100x60 -> 50x30 (fbo_blur_c)
        self.kawase_pass(
            kawase_2d,
            None,
            fbo_blur_b.tex,
            false,
            fbo_blur_b.tex,
            &fbo_blur_c,
            0.5 / BLUR_B_W as f32,
            0.5 / BLUR_B_H as f32,
            1.75,
            1.0,
            0.0,
            0.0,
        );
        // K4: 50x30 -> 100x60 (fbo_blur_b, final smooth ~28px optical blur + optional Apple Dark Vibrancy!)
        self.kawase_pass(
            kawase_2d,
            None,
            fbo_blur_c.tex,
            false,
            fbo_blur_c.tex,
            &fbo_blur_b,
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
        kawase_2d: super::KawaseProgram,
        kawase_ext: Option<super::KawaseProgram>,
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
            if let Some(ext) = kawase_ext {
                (ext, GL_TEXTURE_EXTERNAL_OES, src_tex, true)
            } else {
                (kawase_2d, GL_TEXTURE_2D, fallback_2d_tex, false)
            }
        } else {
            (kawase_2d, GL_TEXTURE_2D, src_tex, false)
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

    /// Render Reverse camera video either opaque (`alpha >= 0.999`, `GL_BLEND` disabled: 1-draw-call
    /// FMVSS 111 fast path) or premultiplied alpha-blended (`0.001 < alpha < 0.999`, `GL_BLEND` on:
    /// smooth 160 ms fade-in / 220 ms exit crossfade over destination scene with zero new shaders!).
    pub(super) fn draw_reverse_pass(&mut self, alpha: f32, target_fbo: GLuint, blend: bool) {
        let rev_a = alpha.clamp(0.0, 1.0);
        if rev_a <= 0.001 {
            return;
        }
        // FMVSS 111 external zero-copy ADV7180 CSI Reverse camera path (`GL_TEXTURE_EXTERNAL_OES`)
        if let Some((rev_tex, true)) = self.external_reverse_tex
            && let Some(rev_ext) = self.ensure_reverse_ext()
        {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                if blend {
                    (gl.enable)(GL_BLEND);
                    (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                } else {
                    (gl.disable)(GL_BLEND);
                }
                (gl.use_program)(rev_ext.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, rev_tex);
                (gl.uniform_1i)(rev_ext.u_rev_tex, 0);
                if rev_ext.u_rev_alpha >= 0 {
                    (gl.uniform_1f)(rev_ext.u_rev_alpha, rev_a);
                }
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            self.last_stats.draw_calls += 1;
            return;
        }

        let Some(comp) = self.ensure_composite() else {
            return;
        };
        let rev_tex_2d = match self.external_reverse_tex {
            Some((tex, false)) => tex,
            _ => self.active_reverse_tex(),
        };
        let mist_tex_2d = self.fbo_mist.get().map(|t| t.tex).unwrap_or(self.tex_carplay);
        let blur_tex_2d = self
            .fbo_blur_abc
            .get()
            .map(|(_, b, _)| b.tex)
            .unwrap_or(self.tex_carplay);

        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
            if blend {
                (gl.enable)(GL_BLEND);
                (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            } else {
                (gl.disable)(GL_BLEND);
            }
            (gl.use_program)(comp.prog);

            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, mist_tex_2d);
            (gl.uniform_1i)(comp.u_mist_tex, 0);

            (gl.active_texture)(GL_TEXTURE1);
            (gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
            (gl.uniform_1i)(comp.u_cp_sharp, 1);

            (gl.active_texture)(GL_TEXTURE0 + 2);
            (gl.bind_texture)(GL_TEXTURE_2D, blur_tex_2d);
            (gl.uniform_1i)(comp.u_cp_blur, 2);

            (gl.active_texture)(GL_TEXTURE0 + 3);
            (gl.bind_texture)(GL_TEXTURE_2D, rev_tex_2d);
            (gl.uniform_1i)(comp.u_rev_tex, 3);

            (gl.uniform_1f)(comp.u_cp_w, 0.0);
            (gl.uniform_1f)(comp.u_cp_bg_vis, 0.0);
            (gl.uniform_1f)(comp.u_wake, 1.0);
            (gl.uniform_1f)(comp.u_day_w, 0.0);
            (gl.uniform_1f)(comp.u_rev_w, rev_a);

            self.draw_static_2d_strip(self.vbo_fs_quad);
            (gl.active_texture)(GL_TEXTURE0);
        }
        self.last_stats.draw_calls += 1;
    }

    pub(super) fn draw_base_composite(&mut self, f: &KodoFrameState, target_fbo: GLuint) {
        let has_sharp_cp = self.has_sharp_carplay_surface();

        // Vivante GC2000 60.0 FPS fast-path: settled fullscreen live external-OES CarPlay
        // (zero mist, zero blur, zero zoom) -> single-texture `REVERSE_EXT_FRAG` blit.
        // Eliminates 2 wasted full-screen DRAM fetches (`uMistTex` + `uCarPlayBlur`) and all
        // composite mix/zoom ALU while CODA960 decodes 12+ Mbps H.264 on shared LPDDR2.
        if let (true, Some((cp_tex, true))) = (
            f.cp_w >= 0.999 && f.rev_w <= 0.001 && f.wake >= 0.999,
            self.external_carplay_tex,
        ) && let Some(direct_ext) = self.ensure_reverse_ext()
        {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.use_program)(direct_ext.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, cp_tex);
                (gl.uniform_1i)(direct_ext.u_rev_tex, 0);
                if direct_ext.u_rev_alpha >= 0 {
                    (gl.uniform_1f)(direct_ext.u_rev_alpha, 1.0);
                }
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            self.last_stats.draw_calls += 1;
            return;
        }

        // When only a retained 100x60 Kawase blur frame is alive (transient H.264 stream pause
        // while CarPlay session stays connected), keep `u_cp_w = 0.0` so `COMPOSITE_FRAG` samples
        // ONLY right-side-up `uCarPlayBlur` until the fresh sharp IDR texture binds (zero black cut!).
        let effective_cp_w = if has_sharp_cp { f.cp_w } else { 0.0 };
        let effective_cp_bg_vis = if has_sharp_cp {
            self.effective_cp_bg_vis(f)
        } else if self.retained_cp_blur {
            f.cp_bg_vis.max(f.cp_w)
        } else {
            0.0
        };

        // Pair `GL_TEXTURE_EXTERNAL_OES` strictly with `COMPOSITE_EXT_FRAG` (`samplerExternalOES`).
        // When settled outside sharp CarPlay (`effective_cp_w <= 0.001`), `blurMix == 1.0` so `uCarPlaySharp`
        // is never sampled: select pure-2D `COMPOSITE_FRAG` so Vivante GC2000 avoids binding
        // `GL_TEXTURE_EXTERNAL_OES` / NV12 multi-plane shader lowering on Home/Settings/FM!
        let use_ext_sharp = effective_cp_w > 0.001;
        let (comp, cp_target, cp_tex, cp_used_ext) = match (use_ext_sharp, self.external_carplay_tex)
        {
            (true, Some((tex, true))) => {
                if let Some(comp_ext) = self.ensure_composite_ext() {
                    (comp_ext, GL_TEXTURE_EXTERNAL_OES, tex, true)
                } else if let Some(comp_2d) = self.ensure_composite() {
                    (comp_2d, GL_TEXTURE_2D, self.tex_carplay, false)
                } else {
                    return;
                }
            }
            (true, Some((tex, false))) => {
                let Some(comp_2d) = self.ensure_composite() else {
                    return;
                };
                (comp_2d, GL_TEXTURE_2D, tex, false)
            }
            _ => {
                let Some(comp_2d) = self.ensure_composite() else {
                    return;
                };
                (comp_2d, GL_TEXTURE_2D, self.tex_carplay, false)
            }
        };
        let rev_tex_2d = match self.external_reverse_tex {
            Some((tex, false)) => tex,
            _ => self.active_reverse_tex(),
        };
        // Bind valid 2D textures even when mist/blur FBOs haven't been allocated yet.
        let mist_tex_2d = self.fbo_mist.get().map(|t| t.tex).unwrap_or(self.tex_carplay);
        let blur_tex_2d = self
            .fbo_blur_abc
            .get()
            .map(|(_, b, _)| b.tex)
            .unwrap_or(self.tex_carplay);

        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
            (gl.disable)(GL_BLEND);
            (gl.use_program)(comp.prog);

            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, mist_tex_2d);
            (gl.uniform_1i)(comp.u_mist_tex, 0);

            (gl.active_texture)(GL_TEXTURE1);
            (gl.bind_texture)(cp_target, cp_tex);
            (gl.uniform_1i)(comp.u_cp_sharp, 1);

            (gl.active_texture)(GL_TEXTURE0 + 2);
            (gl.bind_texture)(GL_TEXTURE_2D, blur_tex_2d);
            (gl.uniform_1i)(comp.u_cp_blur, 2);

            (gl.active_texture)(GL_TEXTURE0 + 3);
            (gl.bind_texture)(GL_TEXTURE_2D, rev_tex_2d);
            (gl.uniform_1i)(comp.u_rev_tex, 3);

            (gl.uniform_1f)(comp.u_cp_w, effective_cp_w);
            (gl.uniform_1f)(comp.u_cp_bg_vis, effective_cp_bg_vis);
            (gl.uniform_1f)(comp.u_wake, f.wake);
            (gl.uniform_1f)(comp.u_day_w, f.day_w);
            (gl.uniform_1f)(comp.u_rev_w, 0.0);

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
