//! PASS 1–4: Quarter-res atmospheric mist, 3-level Dual-Kawase blur pyramid, and base composite.

use super::{BLUR_A_H, BLUR_A_W, FboTarget, KodoRenderer};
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
        // Smoothly breathe atmospheric mist in over ~300 ms once deferred mist/composite finish
        // warming post-reveal (avoids any visual pop after the 2-shader ultra-fast Frame 1).
        let eff_wake = if self.mist_fade < 0.999 {
            f.wake * (0.18 + 0.82 * self.mist_fade.clamp(0.0, 1.0))
        } else {
            f.wake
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
            (gl.uniform_1f)(mist.u_wake, eff_wake);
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
        self.mist_valid = true;
        self.last_mist_day_w = f.day_w;
        self.last_stats.draw_calls += 1;
        self.last_stats.mist_ran = true;
    }

    /// Stage 1 of the pipelined 2-pass Kawase bokeh capture (`800x480 -> 160x96` into `fbo_blur_a`,
    /// 1 single FBO resolve so Frame 0 stays `< 11 ms` alongside direct CarPlay blit on GC2000!).
    pub(super) fn run_kawase_k1(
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
        self.kawase_pass(
            kawase_2d,
            kawase_ext,
            src_tex,
            is_external,
            fallback_2d_tex,
            &fbo_blur_a,
            1.0 / SCREEN_W as f32,
            1.0 / SCREEN_H as f32,
            1.75,
            sat_boost,
            1.0,
            0.0,
        );
        self.last_stats.draw_calls += 1;
        self.last_stats.kawase_passes = self.last_stats.kawase_passes.saturating_add(1);
        self.vol_frost_valid = true;
        true
    }

    /// Stage 2 of the pipelined 2-pass Kawase bokeh capture (`160x96` `fbo_blur_a` -> `80x48`
    /// `fbo_blur_b` with pre-baked Apple Dark Vibrancy; 3,840 px `GL_TEXTURE_2D` `< 0.5 ms`!).
    pub(super) fn run_kawase_k2_from_a(&mut self, vib_gain: f32) -> bool {
        let Some((fbo_blur_a, fbo_blur_b, _)) = self.ensure_blur_fbos() else {
            return false;
        };
        let Some(kawase_2d) = self.ensure_kawase() else {
            return false;
        };
        self.kawase_pass(
            kawase_2d,
            None,
            fbo_blur_a.tex,
            false,
            fbo_blur_a.tex,
            &fbo_blur_b,
            0.5 / BLUR_A_W as f32,
            0.5 / BLUR_A_H as f32,
            2.25,
            1.0,
            0.0,
            vib_gain,
        );
        self.last_stats.draw_calls += 1;
        self.last_stats.kawase_passes = self.last_stats.kawase_passes.saturating_add(1);
        true
    }

    /// Complete 2-pass Kawase bokeh capture (`800x480 -> 160x96 -> 80x48`, 2 FBO resolves instead
    /// of 4) for Reverse transitions, cold connect already on Home, and detach snapshots.
    pub(super) fn run_kawase_2pass(
        &mut self,
        src_tex: GLuint,
        is_external: bool,
        fallback_2d_tex: GLuint,
        sat_boost: f32,
        vib_gain: f32,
    ) {
        if self.run_kawase_k1(src_tex, is_external, fallback_2d_tex, sat_boost) {
            let _ = self.run_kawase_k2_from_a(vib_gain);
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
        let mist_tex_2d = self
            .fbo_mist
            .get()
            .map(|t| t.tex)
            .unwrap_or(self.tex_carplay);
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
        let modal_scrim_w = transition[0].clamp(0.0, 1.0);
        let unblurring_cp = transition[1] > 0.5 && transition[3] <= 0.001;
        let unblurring_from_rev = unblurring_cp
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::UnblurringCarPlay;

        // Effective optical CarPlay un-blur weight (`0.0` = serene blurred hold until fresh DMABUF
        // binds or while a B3 Confirm / USB Overlay is active, `1.0` = crisp 1.00x live CarPlay!).
        let optical_cp_w = if unblurring_from_rev {
            f.reverse_exit_progress.clamp(0.0, 1.0)
        } else if f.screen == crate::state::Screen::CarPlay
            || (f.screen == crate::state::Screen::Reverse
                && f.camera_warming_up
                && f.prev_screen == crate::state::Screen::CarPlay)
        {
            f.cp_unblur.clamp(0.0, 1.0) * (1.0 - modal_scrim_w)
        } else {
            f.cp_w.clamp(0.0, 1.0) * (1.0 - modal_scrim_w)
        };

        // Vivante GC2000 60.0 FPS fast-path: settled fullscreen live external-OES CarPlay
        // (OR the 1-shot CarPlay->Home Kawase capture frame where `force_direct_cp_blit` keeps
        // Frame 0 under 10 ms instead of stacking 4-pass NV12 Kawase + 3-tex NV12 COMPOSITE_EXT!)
        // -> single-texture `REVERSE_EXT_FRAG` blit.
        let direct_ext_eligible = force_direct_cp_blit
            || (optical_cp_w >= 0.999
                && modal_scrim_w <= 0.001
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

        let blur_tex_2d = self
            .fbo_blur_abc
            .get()
            .map(|(_, b, _)| b.tex)
            .unwrap_or(self.tex_carplay);

        // Vivante GC2000 60.0 FPS dedicated 2-texture optical rack-focus un-blur (`Home -> CarPlay`
        // and `Reverse -> CarPlay`): samples ONLY `uCarPlayBlur` (`80x48` 2D) + `uCarPlaySharp`
        // (NV12 `samplerExternalOES`) with zero `uMistTex`/smoke/modal branches!
        if unblurring_cp
            && let Some((cp_tex, true)) = self.external_carplay_tex
            && let Some(unblur_ext) = self.ensure_unblur_ext()
        {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.use_program)(unblur_ext.prog);

                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, cp_tex);
                (gl.uniform_1i)(unblur_ext.u_cp_sharp, 0);

                (gl.active_texture)(GL_TEXTURE0 + 1);
                (gl.bind_texture)(GL_TEXTURE_2D, blur_tex_2d);
                (gl.uniform_1i)(unblur_ext.u_cp_blur, 1);

                (gl.uniform_4f)(
                    unblur_ext.u_params,
                    optical_cp_w,
                    transition[1],
                    transition[2],
                    0.0,
                );

                self.draw_static_2d_strip(self.vbo_fs_quad);

                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
            }
            self.last_stats.draw_calls += 1;
            self.last_stats.fullscreen_passes += 1;
            self.last_stats.sampled_ext_carplay_composite = true;
            return;
        }

        // All non-unblur CarPlay backdrop frames (`CarPlay -> Home`, settled Home bokeh, B3 modal
        // over CarPlay) dissolve purely from `GL_TEXTURE_2D` `uCarPlayBlur` (`80x48`) inside
        // `COMPOSITE_FRAG`: zero NV12 `samplerExternalOES` sampling, zero `plane_gate` pop, and
        // 100% immune to mid-transition `DmabufIpcEvent::Stopped` snap-jumps!
        let blur_only_cp = transition[3] <= 0.001
            && transition[1] <= 0.5
            && (self.external_carplay_tex.is_some()
                || !has_sharp_cp
                || (self.blur_valid
                    && !self.blur_holds_reverse
                    && f.screen != crate::state::Screen::CarPlay));

        let effective_cp_w = if has_sharp_cp || (blur_only_cp && self.has_live_carplay_surface()) {
            optical_cp_w
        } else {
            0.0
        };
        let effective_cp_bg_vis = if unblurring_cp {
            1.0
        } else if has_sharp_cp && (self.blur_valid || f.screen == crate::state::Screen::CarPlay) {
            self.effective_cp_bg_vis(f)
                .max(if f.screen == crate::state::Screen::CarPlay {
                    1.0
                } else {
                    0.0
                })
        } else if self.retained_cp_blur {
            f.cp_bg_vis
                .max(f.cp_w)
                .max(if f.screen == crate::state::Screen::CarPlay {
                    1.0
                } else {
                    0.0
                })
        } else {
            0.0
        };

        let Some(comp) = self.ensure_composite() else {
            return;
        };
        let cp_tex_2d = match self.external_carplay_tex {
            Some((tex, false)) if !blur_only_cp => tex,
            _ => self.tex_carplay,
        };
        let rev_tex_2d = match self.external_reverse_tex {
            Some((tex, false)) => tex,
            _ => self.active_reverse_tex(),
        };
        let mist_tex_2d = self
            .fbo_mist
            .get()
            .map(|t| t.tex)
            .unwrap_or(self.tex_carplay);
        let transition_z = if blur_only_cp { 1.0 } else { transition[2] };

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
            (gl.bind_texture)(GL_TEXTURE_2D, cp_tex_2d);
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
                    transition_z,
                    transition[3],
                );
            }

            self.draw_static_2d_strip(self.vbo_fs_quad);
            (gl.active_texture)(GL_TEXTURE0);
        }
        self.last_stats.draw_calls += 1;
        self.last_stats.fullscreen_passes += 1;
    }
}
