//! PASS 1–4: Quarter-res atmospheric mist, 3-level Dual-Kawase blur pyramid, and base composite.

use super::{
    BLUR_A_H, BLUR_A_W, BackdropCacheKey, Blit2dProgram, CompositeProgram, FboTarget, KodoRenderer,
};
use crate::renderer::gl::*;
use crate::state::KodoFrameState;
use crate::{SCREEN_H, SCREEN_W};

#[inline]
fn q1000(v: f32) -> u16 {
    (v.clamp(0.0, 4.0) * 1000.0).round() as u16
}

impl KodoRenderer {
    pub(super) fn run_mist_pass(&mut self, f: &KodoFrameState) {
        let Some(fbo_mist) = self.ensure_fbo_mist() else {
            return;
        };
        let Some(mist) = self.ensure_mist() else {
            return;
        };
        // Stage 1 of the 520 ms First Breath reveal (`0..260 ms`, `wake_reveal_u: 0.0 -> 0.50`):
        // map `easeOutCubic(u / 0.50)` directly onto `MIST_FRAG`'s `smoothstep(0.18, 0.96, uWake)`
        // so the real `fbo_mist` halo blooms smoothly from Frame 1 without altering `MIST_FRAG` GLSL
        // (preserving Mesa 24.0.9 on-disk shader cache hits!).
        let veil_home_reveal = if f.boot_veil_phase == crate::state::BootVeilPhase::ExitingToHome
            && f.boot_veil_alpha > 0.002
        {
            (1.0 - f.boot_veil_alpha).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let stage1_wake = if f.awake {
            let s1 = crate::state::ease_out_cubic_01(f.wake_reveal_u / 0.50) * veil_home_reveal;
            if s1 <= 0.001 { 0.0 } else { 0.18 + 0.82 * s1 }
        } else {
            f.wake
        };
        let eff_wake = if self.mist_fade < 0.999 {
            stage1_wake * (0.18 + 0.82 * self.mist_fade.clamp(0.0, 1.0))
        } else {
            stage1_wake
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
        self.mist_gen = self.mist_gen.wrapping_add(1);
        self.last_mist_day_w = f.day_w;
        self.last_mist_screen = Some(f.screen);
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
        self.blur_b_gen = self.blur_b_gen.wrapping_add(1);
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

    /// Clear `fbo_blur_b` (`80x48` = 3,840 px, `< 0.02 ms`) to pure `#000000` when Reverse exit
    /// completes so zero stale backup-camera pixels can ever survive in `fbo_blur_b` VRAM.
    pub(super) fn clear_blur_b_to_black(&mut self, restore_fbo: GLuint) {
        let Some((_, fbo_b, _)) = self.fbo_blur_abc.get() else {
            return;
        };
        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo_b.fbo);
            (gl.viewport)(0, 0, fbo_b.w, fbo_b.h);
            (gl.disable)(GL_BLEND);
            (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
            (gl.clear)(GL_COLOR_BUFFER_BIT);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, restore_fbo);
            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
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
        #[cfg(test)]
        {
            self.last_stats.reverse_single_pass_bm = Some(bm);
        }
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
        // Future-proof external-OES camera optical blur mix (0.001 < bm < 0.999): route through
        // `UNBLUR_EXT_FRAG` (`t = 1 - bm`) instead of falling back to 1x1 black 2D `tex_reverse`.
        if bm > 0.001
            && bm < 0.999
            && let Some((rev_tex, true)) = self.external_reverse_tex
            && let Some(unblur_ext) = self.ensure_unblur_ext()
        {
            let blur_tex_2d = self
                .fbo_blur_abc
                .get()
                .map(|(_, b, _)| b.tex)
                .unwrap_or(self.tex_carplay);
            let t = (1.0 - bm).clamp(0.0, 1.0);
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.use_program)(unblur_ext.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, rev_tex);
                (gl.uniform_1i)(unblur_ext.u_cp_sharp, 0);
                (gl.active_texture)(GL_TEXTURE0 + 1);
                (gl.bind_texture)(GL_TEXTURE_2D, blur_tex_2d);
                (gl.uniform_1i)(unblur_ext.u_cp_blur, 1);
                (gl.uniform_4f)(
                    unblur_ext.u_params,
                    t,
                    rev_zoom.max(1.0),
                    rev_smoke.clamp(0.0, 1.0),
                    0.0,
                );
                self.draw_static_2d_strip(self.vbo_fs_quad);
                (gl.active_texture)(GL_TEXTURE0);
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

    fn draw_blit_2d(&mut self, target_fbo: GLuint, tex: GLuint, blit: Blit2dProgram) {
        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
            (gl.disable)(GL_BLEND);
            (gl.use_program)(blit.prog);
            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, tex);
            (gl.uniform_1i)(blit.u_tex, 0);
            self.draw_static_2d_strip(self.vbo_fs_quad);
        }
        self.last_stats.used_blit_2d = true;
        self.last_stats.draw_calls += 1;
        self.last_stats.fullscreen_passes += 1;
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_composite_to_fbo(
        &self,
        comp: CompositeProgram,
        dst_fbo: GLuint,
        dst_w: GLsizei,
        dst_h: GLsizei,
        mist_tex_2d: GLuint,
        cp_tex_2d: GLuint,
        blur_tex_2d: GLuint,
        rev_tex_2d: GLuint,
        effective_cp_w: f32,
        effective_cp_bg_vis: f32,
        wake: f32,
        day_w: f32,
        t0: f32,
        t1: f32,
        t2: f32,
        t3: f32,
    ) {
        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, dst_fbo);
            (gl.viewport)(0, 0, dst_w, dst_h);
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
            (gl.uniform_1f)(comp.u_wake, wake);
            (gl.uniform_1f)(comp.u_day_w, day_w);
            (gl.uniform_1f)(comp.u_rev_w, 0.0);
            if comp.u_transition >= 0 {
                (gl.uniform_4f)(comp.u_transition, t0, t1, t2, t3);
            }

            self.draw_static_2d_strip(self.vbo_fs_quad);
            (gl.active_texture)(GL_TEXTURE0);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn draw_base_composite(
        &mut self,
        f: &KodoFrameState,
        target_fbo: GLuint,
        transition: [f32; 4],
        unblurring_cp: bool,
        unblur_fade_from_dark: f32,
        force_direct_cp_blit: bool,
    ) {
        let has_sharp_cp = self.has_sharp_carplay_surface();
        let modal_scrim_w = transition[0].clamp(0.0, 1.0);
        let unblurring_from_rev = unblurring_cp
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::UnblurringCarPlay;
        let fade_from_dark = if unblurring_cp && !unblurring_from_rev {
            unblur_fade_from_dark.clamp(0.0, 1.0)
        } else {
            0.0
        };
        #[cfg(test)]
        {
            self.last_stats.unblur_fade_from_dark = fade_from_dark;
            self.last_stats.composite_unblur_branch = unblurring_cp;
        }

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

        // Guard against full-screen backup-cam flash during `ReverseExitPhase::UnblurringCarPlay`
        // if CarPlay video drops/re-negotiates (`external_carplay_tex == None`) mid-unblur while
        // `fbo_blur_b` still holds blurred Reverse: NEVER collapse `t` back to `0.0` sampling
        // backup cam! Once CarPlay has begun revealing (`optical_cp_w > 0.05`), hold calm obsidian
        // `#000000` until the fresh IDR binds instead of flashing Reverse back onto glass.
        if unblurring_from_rev && !has_sharp_cp && self.blur_holds_reverse && optical_cp_w > 0.05 {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                (gl.clear)(GL_COLOR_BUFFER_BIT);
            }
            self.last_stats.fullscreen_passes += 1;
            return;
        }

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

        // Vivante GC2000 60.0 FPS dedicated 2-texture optical rack-focus un-blur (`Home/Settings/Native
        // -> CarPlay` and `Reverse -> CarPlay`): samples ONLY `uCarPlayBlur` (`80x48` 2D) + `uCarPlaySharp`
        // (NV12 `samplerExternalOES`) with zero `uMistTex`/smoke/modal branches!
        // `uParams.w` carries `fade_from_dark` (`0.0` on Home Stop 0 / Reverse, `1.0` on Settings/FM/Maps)
        // so dark native screens smoothly lift CarPlay out of obsidian instead of snapping blurred bokeh.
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
                    fade_from_dark,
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
        // Only force CarPlay bokeh to `1.0` when entering CarPlay without an outgoing native plane
        // (e.g. cold attach or post-Reverse). During unified `cp_enter_from.is_some()` cold-IDR wait
        // (`166-366 ms`), Settings / FM / Maps / Home Stops 1..3 keep `effective_cp_bg_vis == 0.0`
        // (calm dark mist), while Home Stop 0 preserves `1.0` via `holding_home_for_cp_idr`.
        let force_cp_bg = f.screen == crate::state::Screen::CarPlay && f.cp_enter_from.is_none();
        let effective_cp_bg_vis = if unblurring_cp {
            1.0
        } else if has_sharp_cp && (self.blur_valid || force_cp_bg) {
            self.effective_cp_bg_vis(f)
                .max(if force_cp_bg { 1.0 } else { 0.0 })
        } else if self.retained_cp_blur {
            f.cp_bg_vis
                .max(f.cp_w)
                .max(if force_cp_bg { 1.0 } else { 0.0 })
        } else {
            0.0
        };
        #[cfg(test)]
        {
            self.last_stats.effective_cp_bg_vis = effective_cp_bg_vis;
        }

        // Vivante GC2000 60.0 FPS Fast-Path 3 (Pure Mist Direct Blit, 0 extra passes):
        // When no CarPlay underlay, B3 modal scrim, or Reverse dissolve is active (Settings,
        // non-CarPlay Home, FM, empty Maps, Standby, or Settings->CarPlay cold-IDR wait), sample
        // `fbo_mist` directly with the 1-sampler, 0-branch `BLIT_2D_FRAG` (avoids 120-line 4-sampler
        // `COMPOSITE_FRAG` register pressure on GC2000!).
        let cp_underlay_vis = effective_cp_w.max(effective_cp_bg_vis * f.wake);
        if !unblurring_cp
            && cp_underlay_vis <= 0.01
            && modal_scrim_w <= 0.001
            && transition[3] <= 0.001
            && self.mist_valid
            && let Some(fbo_mist) = self.fbo_mist.get()
            && let Some(blit) = self.ensure_blit_2d()
        {
            self.draw_blit_2d(target_fbo, fbo_mist.tex, blit);
            return;
        }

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

        // Vivante GC2000 60.0 FPS Fast-Path 4 (Cached 160x96 Pre-Composited Blur-Only Backdrop):
        // Every input on blur-only frames (`uMistTex` 160x96, `uCarPlayBlur` 80x48, `vig` 160x96)
        // has resolution <= 160x96 (25x fewer pixels than 800x480!). Pre-compositing into `160x96`
        // `fbo_backdrop` (< 0.25 ms, cached at 0 Hz on settled Home bokeh!) and blitting with
        // 1-sampler 0-branch `BLIT_2D_FRAG` saves ~3.5-5.0 ms/frame and locks Home at 60.0 fps!
        let lowres_backdrop_eligible =
            !unblurring_cp && (blur_only_cp || effective_cp_w <= 0.001) && self.mist_valid;
        if lowres_backdrop_eligible
            && let (Some(fbo_bg), Some(blit)) = (self.ensure_fbo_backdrop(), self.ensure_blit_2d())
        {
            let cache_key = BackdropCacheKey {
                mist_tex: mist_tex_2d,
                blur_tex: blur_tex_2d,
                mist_gen: self.mist_gen,
                blur_b_gen: self.blur_b_gen,
                cp_w_q: q1000(effective_cp_w),
                cp_bg_vis_q: q1000(effective_cp_bg_vis),
                wake_q: q1000(f.wake),
                day_w_q: q1000(f.day_w),
                modal_w_q: q1000(transition[0]),
                zoom_q: q1000(transition[1]),
                smoke_q: q1000(transition_z),
                dissolve_q: q1000(transition[3]),
            };
            if self.fbo_backdrop_cache != Some(cache_key) {
                self.draw_composite_to_fbo(
                    comp,
                    fbo_bg.fbo,
                    fbo_bg.w,
                    fbo_bg.h,
                    mist_tex_2d,
                    cp_tex_2d,
                    blur_tex_2d,
                    rev_tex_2d,
                    effective_cp_w,
                    effective_cp_bg_vis,
                    f.wake,
                    f.day_w,
                    transition[0],
                    transition[1],
                    transition_z,
                    transition[3],
                );
                self.fbo_backdrop_cache = Some(cache_key);
                self.last_stats.draw_calls += 1;
                self.last_stats.backdrop_composited = true;
            }
            self.draw_blit_2d(target_fbo, fbo_bg.tex, blit);
            return;
        }

        // Full-res 800x480 fallback (`GL_TEXTURE_2D` sharp CarPlay SW/desktop preview & un-blur):
        let comp_t0 = if unblurring_cp {
            fade_from_dark
        } else {
            transition[0]
        };
        // Never allow `COMPOSITE_FRAG`'s `uTransition.y > 0.5 && uTransition.w <= 0.001` unblur
        // branch to false-trigger when `!unblurring_cp` (e.g. final frames of `DissolvingToNative`
        // where `d <= 0.001` would otherwise flash 100% `fbo_blur_b` backup cam onto Home!).
        let (comp_t1, comp_t2, comp_t3) = if !unblurring_cp && transition[3] <= 0.001 {
            (0.0, transition_z, 0.0)
        } else {
            (transition[1], transition_z, transition[3])
        };
        #[cfg(test)]
        {
            if comp_t1 > 0.5 && comp_t3 <= 0.001 && self.blur_holds_reverse {
                self.last_stats.flashed_reverse_blur_in_composite =
                    !unblurring_from_rev || effective_cp_w <= 0.001 && optical_cp_w > 0.05;
            }
        }
        self.draw_composite_to_fbo(
            comp,
            target_fbo,
            SCREEN_W as GLsizei,
            SCREEN_H as GLsizei,
            mist_tex_2d,
            cp_tex_2d,
            blur_tex_2d,
            rev_tex_2d,
            effective_cp_w,
            effective_cp_bg_vis,
            f.wake,
            f.day_w,
            comp_t0,
            comp_t1,
            comp_t2,
            comp_t3,
        );
        self.last_stats.draw_calls += 1;
        self.last_stats.fullscreen_passes += 1;
    }
}
