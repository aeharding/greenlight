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
        self.last_stats.mist_ran = true;
        self.mist_valid = true;
    }

    /// Stage 1 of the 2-frame GC2000 background Kawase split: downsample `800x480` source
    /// (`NV12 EXTERNAL_OES` or 2D RGBA) into `fbo_blur_a` (`200x120`) ONLY — 1 single draw call.
    /// Leaves `fbo_blur_b` (`100x60`) 100% untouched so Home keeps presenting the prior completed
    /// optical bokeh seamlessly until Stage 2 runs on the next VSync!
    pub(super) fn run_kawase_stage1_down1(
        &mut self,
        src_tex: GLuint,
        is_external: bool,
        fallback_2d_tex: GLuint,
        sat_boost: f32,
    ) -> bool {
        let Some((fbo_blur_a, _, _)) = self.ensure_blur_fbos() else {
            return false;
        };
        let Some(kawase_2d) = self.ensure_kawase() else {
            return false;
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
        self.last_stats.draw_calls += 1;
        self.last_stats.kawase_passes += 1;
        self.vol_frost_valid = true;
        true
    }

    /// Stage 2 of the 2-frame GC2000 background Kawase split: finish K2 -> K3 -> K4 purely on
    /// tiny 2D RGBA FBOs (`200x120 -> 100x60 -> 50x30 -> 100x60`, 13,500 px total, zero NV12 OES!)
    /// and atomically update `fbo_blur_b` before `draw_base_composite` reads it.
    pub(super) fn run_kawase_stage2_finish(&mut self, vib_gain: f32) -> bool {
        let Some((fbo_blur_a, fbo_blur_b, fbo_blur_c)) = self.ensure_blur_fbos() else {
            return false;
        };
        let Some(kawase_2d) = self.ensure_kawase() else {
            return false;
        };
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
        self.last_stats.draw_calls += 3;
        self.last_stats.kawase_passes += 3;
        true
    }

    pub(super) fn run_kawase_pyramid(
        &mut self,
        src_tex: GLuint,
        is_external: bool,
        fallback_2d_tex: GLuint,
        sat_boost: f32,
        vib_gain: f32,
    ) {
        self.bg_kawase_stage1_ready = false;
        if self.run_kawase_stage1_down1(src_tex, is_external, fallback_2d_tex, sat_boost) {
            let _ = self.run_kawase_stage2_finish(vib_gain);
        }
    }

    /// Single-pass 200x120 K1 optical frost into `fbo_blur_a` ONLY (6.25% screen area, `<0.3 ms`
    /// on GC2000) for the Concept #7 Sculpted Right Crescent frosted wing.
    /// NEVER writes `fbo_blur_b` or `fbo_blur_c` so retained CarPlay bokeh and Reverse exit blur
    /// remain 100% untouched!
    pub(super) fn run_vol_wing_frost(
        &mut self,
        src_tex: GLuint,
        is_external: bool,
        fallback_2d_tex: GLuint,
    ) {
        let Some((fbo_blur_a, _, _)) = self.ensure_blur_fbos() else {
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
        self.kawase_pass(
            kawase_2d,
            kawase_ext,
            src_tex,
            is_external,
            fallback_2d_tex,
            &fbo_blur_a,
            1.0 / SCREEN_W as f32,
            1.0 / SCREEN_H as f32,
            1.8,
            1.08,
            1.0,
            0.0,
        );
        self.bg_kawase_stage1_ready = false;
        self.last_stats.draw_calls += 1;
        self.vol_frost_valid = true;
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

    /// Render Reverse camera video (settled live, 200 ms blurred-outgoing -> crisp entry, 160 ms
    /// crisp -> blurred exit, or serene blurred hold) in ONE single non-blended (`GL_BLEND` OFF)
    /// full-screen pass (Drive #8 — 0 stacked alpha-blended passes, locked 60.0 fps on GC2000!).
    pub(super) fn draw_reverse_single_pass(
        &mut self,
        target_fbo: GLuint,
        rev_blur_mix: f32,
        rev_zoom: f32,
        rev_smoke: f32,
    ) {
        let bm = rev_blur_mix.clamp(0.0, 1.0);
        // FMVSS 111 external zero-copy ADV7180 CSI Reverse camera direct blit when settled crisp
        if bm <= 0.001
            && let Some((rev_tex, true)) = self.external_reverse_tex
            && let Some(rev_ext) = self.ensure_reverse_ext()
        {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.use_program)(rev_ext.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, rev_tex);
                (gl.uniform_1i)(rev_ext.u_rev_tex, 0);
                if rev_ext.u_rev_alpha >= 0 {
                    (gl.uniform_1f)(rev_ext.u_rev_alpha, 1.0);
                }
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            self.last_stats.draw_calls += 1;
            self.last_stats.fullscreen_passes += 1;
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
            (gl.disable)(GL_BLEND);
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
            (gl.uniform_1f)(comp.u_rev_w, 1.0);
            if comp.u_transition >= 0 {
                (gl.uniform_4f)(comp.u_transition, bm, rev_zoom.max(1.0), rev_smoke, 0.0);
            }

            self.draw_static_2d_strip(self.vbo_fs_quad);
            (gl.active_texture)(GL_TEXTURE0);
        }
        self.last_stats.draw_calls += 1;
        self.last_stats.fullscreen_passes += 1;
    }

    pub(super) fn draw_base_composite(
        &mut self,
        f: &KodoFrameState,
        target_fbo: GLuint,
        transition: [f32; 4],
        force_direct_cp_blit: bool,
    ) {
        let has_sharp_cp = self.has_sharp_carplay_surface();
        let unblurring_cp = transition[1] > 0.5 && transition[3] <= 0.001;
        let unblurring_from_rev = unblurring_cp
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::UnblurringCarPlay;

        // Effective optical CarPlay un-blur weight (`0.0` = serene blurred hold until fresh DMABUF
        // binds, `1.0` = crisp 1.00x live CarPlay!).
        let optical_cp_w = if unblurring_from_rev {
            f.reverse_exit_progress.clamp(0.0, 1.0)
        } else if f.screen == crate::state::Screen::CarPlay
            || (f.screen == crate::state::Screen::Reverse
                && f.camera_warming_up
                && f.prev_screen == crate::state::Screen::CarPlay)
        {
            f.cp_unblur.clamp(0.0, 1.0)
        } else {
            f.cp_w.clamp(0.0, 1.0)
        };

        // Vivante GC2000 60.0 FPS fast-path: settled fullscreen live external-OES CarPlay
        // (OR the 1-shot CarPlay->Home Kawase capture frame where `force_direct_cp_blit` keeps
        // Frame 0 under 10 ms instead of stacking 4-pass NV12 Kawase + 3-tex NV12 COMPOSITE_EXT!)
        // -> single-texture `REVERSE_EXT_FRAG` blit.
        let direct_ext_eligible = force_direct_cp_blit
            || (optical_cp_w >= 0.999
                && transition[3] <= 0.001
                && f.wake >= 0.999
                && (f.screen == crate::state::Screen::CarPlay
                    || (f.screen == crate::state::Screen::Reverse
                        && f.camera_warming_up
                        && f.prev_screen == crate::state::Screen::CarPlay)));
        if let (true, Some((cp_tex, true))) = (direct_ext_eligible, self.external_carplay_tex)
            && let Some(direct_ext) = self.ensure_reverse_ext()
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
            self.last_stats.fullscreen_passes += 1;
            return;
        }

        // When only a retained 100x60 Kawase blur frame is alive (waiting for fresh CarPlay IDR on
        // Home -> CarPlay or sitting on Home), keep `u_cp_w = 0.0` so `COMPOSITE_FRAG` samples ONLY
        // right-side-up `uCarPlayBlur` until the fresh sharp IDR texture binds (zero black cut!).
        let effective_cp_w = if has_sharp_cp { optical_cp_w } else { 0.0 };
        let effective_cp_bg_vis = if unblurring_cp {
            1.0
        } else if has_sharp_cp && (self.blur_valid || f.screen == crate::state::Screen::CarPlay) {
            self.effective_cp_bg_vis(f).max(if f.screen == crate::state::Screen::CarPlay {
                1.0
            } else {
                0.0
            })
        } else if self.retained_cp_blur {
            f.cp_bg_vis.max(f.cp_w).max(if f.screen == crate::state::Screen::CarPlay {
                1.0
            } else {
                0.0
            })
        } else {
            0.0
        };

        // Pair `GL_TEXTURE_EXTERNAL_OES` strictly with `COMPOSITE_EXT_FRAG` (`samplerExternalOES`).
        // Outside explicit rack-focus un-blur, drop back to lightweight 2D `COMPOSITE_FRAG` once
        // `effective_cp_w <= 0.132` (`blurMix = (1 - uCpW)*1.15 >= 1.0`, so `uCarPlaySharp` is unused!).
        let use_ext_sharp = effective_cp_w > 0.132 || (unblurring_cp && has_sharp_cp);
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
            if comp.u_transition >= 0 {
                (gl.uniform_4f)(
                    comp.u_transition,
                    transition[0],
                    transition[1],
                    transition[2],
                    transition[3],
                );
            }

            self.draw_static_2d_strip(self.vbo_fs_quad);

            if cp_used_ext {
                (gl.active_texture)(GL_TEXTURE1);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            (gl.active_texture)(GL_TEXTURE0);
        }
        self.last_stats.draw_calls += 1;
        self.last_stats.fullscreen_passes += 1;
        if cp_used_ext {
            self.last_stats.sampled_ext_carplay_composite = true;
        }
    }
}
