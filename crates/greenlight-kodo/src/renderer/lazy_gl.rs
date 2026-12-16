//! On-demand lazy GLSL ES 1.00 shader compilation, FBO allocation, MSDF atlas upload,
//! and incremental post-boot idle warmup (`#43` Milestone #2: `<= 150 ms` cold TTFF).
//!
//! Empirical Mesa 22.3.6 `etnaviv` (Vivante GC2000) measurements proved `GL_NUM_PROGRAM_BINARY_FORMATS == 0`
//! and no on-disk shader cache, while eager compilation of all 10 programs took ~660 ms on boot.
//! Deferring shaders, FBOs, and the 1024x512 MSDF upload off `KodoRenderer::new()` cuts Frame-0
//! pure-`#000000` scanout + `drmModeSetCrtc` to ~100 ms, cuts Reverse-at-t=0 by >5x, and warms
//! remaining non-Home shaders 1-per-idle-frame post-reveal so CarPlay attach / Volume have zero
//! mid-animation hitch and strictly zero hot-loop heap allocations once warmed.

use core::mem::size_of;
use std::time::Instant;

use super::{
    BLUR_A_H, BLUR_A_W, BLUR_B_H, BLUR_B_W, BLUR_C_H, BLUR_C_W, Blit2dProgram, CompositeProgram,
    FboTarget, INIT_PRIMARY_RIBBON_VBO_VERTS, INIT_PRIMARY_TEXT_VBO_VERTS,
    INIT_SECONDARY_RIBBON_VBO_VERTS, INIT_SECONDARY_TEXT_VBO_VERTS, KawaseProgram, KodoRenderer,
    MIST_H, MIST_W, MercuryProgram, MistProgram, MsdfProgram, ReverseExtProgram, RibbonProgram,
    UnblurExtProgram, VolVeilProgram, create_fbo, create_rgba_texture, shaders,
};
use crate::msdf::{MSDF_FRAG_SRC, MSDF_VERT_SRC, TextVertex};
use crate::renderer::geometry::RibbonVertex;
use crate::renderer::gl::*;
use crate::{SCREEN_H, SCREEN_W};

/// Three-state lazy GPU resource slot: initializes once on demand (or idle warmup) and never
/// retries in the 60 Hz hot loop if compilation/allocation fails.
#[derive(Clone, Copy)]
pub(super) enum LazySlot<T: Copy> {
    Uninit,
    Ready(T),
    Failed,
}

impl<T: Copy> LazySlot<T> {
    #[inline]
    pub(super) fn get(self) -> Option<T> {
        match self {
            Self::Ready(v) => Some(v),
            Self::Uninit | Self::Failed => None,
        }
    }

    #[inline]
    pub(super) fn is_uninit(self) -> bool {
        matches!(self, Self::Uninit)
    }

    #[inline]
    pub(super) fn is_ready(self) -> bool {
        matches!(self, Self::Ready(_))
    }
}

impl KodoRenderer {
    fn log_lazy_ms(&self, label: &str, t0: Instant) {
        if self.profile_init {
            println!(
                "KODO_PROFILE_LAZY: {label}={:.2}ms",
                t0.elapsed().as_secs_f64() * 1000.0
            );
        }
    }

    fn ensure_fullscreen_vs(&mut self) -> Option<GLuint> {
        match self.vs_fullscreen {
            LazySlot::Ready(vs) => Some(vs),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match self
                    .gl
                    .compile_vertex_shader("fullscreen_vs", shaders::FULLSCREEN_VERT)
                {
                    Ok(vs) => {
                        self.log_lazy_ms("fullscreen_vs", t0);
                        self.vs_fullscreen = LazySlot::Ready(vs);
                        Some(vs)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(fullscreen_vs): {e}");
                        self.vs_fullscreen = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_mist(&mut self) -> Option<MistProgram> {
        match self.mist {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.mist = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "mist",
                    vs,
                    shaders::MIST_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = MistProgram {
                            u_time: self.gl.uniform_loc(prog, "uTime"),
                            u_col_a: self.gl.uniform_loc(prog, "uColA"),
                            u_col_b: self.gl.uniform_loc(prog, "uColB"),
                            u_set_w: self.gl.uniform_loc(prog, "uSetW"),
                            u_wake: self.gl.uniform_loc(prog, "uWake"),
                            u_cam_z: self.gl.uniform_loc(prog, "uCamZ"),
                            u_cam_vel: self.gl.uniform_loc(prog, "uCamVel"),
                            u_cam_pose: self.gl.uniform_loc(prog, "uCamPose"),
                            u_focus_pos: self.gl.uniform_loc(prog, "uFocusPos"),
                            u_home_shift: self.gl.uniform_loc(prog, "uHomeShift"),
                            u_day_w: self.gl.uniform_loc(prog, "uDayW"),
                            u_ripple: self.gl.uniform_loc(prog, "uRipple"),
                            prog,
                        };
                        self.log_lazy_ms("mist", t0);
                        self.mist = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(mist): {e}");
                        self.mist = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_kawase(&mut self) -> Option<KawaseProgram> {
        match self.kawase {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.kawase = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "kawase",
                    vs,
                    shaders::KAWASE_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = KawaseProgram {
                            u_tex: self.gl.uniform_loc(prog, "uTex"),
                            u_half_pixel: self.gl.uniform_loc(prog, "uHalfPixel"),
                            u_offset: self.gl.uniform_loc(prog, "uOffset"),
                            u_sat: self.gl.uniform_loc(prog, "uSat"),
                            u_flip_y: self.gl.uniform_loc(prog, "uFlipY"),
                            u_vib_gain: self.gl.uniform_loc(prog, "uVibGain"),
                            prog,
                        };
                        self.log_lazy_ms("kawase", t0);
                        self.kawase = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(kawase): {e}");
                        self.kawase = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_kawase_ext(&mut self) -> Option<KawaseProgram> {
        if !(self.gl.is_gles && self.gl.has_external_oes) {
            return None;
        }
        match self.kawase_ext {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.kawase_ext = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "kawase_ext",
                    vs,
                    shaders::KAWASE_EXT_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = KawaseProgram {
                            u_tex: self.gl.uniform_loc(prog, "uTex"),
                            u_half_pixel: self.gl.uniform_loc(prog, "uHalfPixel"),
                            u_offset: self.gl.uniform_loc(prog, "uOffset"),
                            u_sat: self.gl.uniform_loc(prog, "uSat"),
                            u_flip_y: self.gl.uniform_loc(prog, "uFlipY"),
                            u_vib_gain: -1,
                            prog,
                        };
                        self.log_lazy_ms("kawase_ext", t0);
                        self.kawase_ext = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(kawase_ext): {e}");
                        self.kawase_ext = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_composite(&mut self) -> Option<CompositeProgram> {
        match self.composite {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.composite = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "composite",
                    vs,
                    shaders::COMPOSITE_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = CompositeProgram {
                            u_mist_tex: self.gl.uniform_loc(prog, "uMistTex"),
                            u_cp_sharp: self.gl.uniform_loc(prog, "uCarPlaySharp"),
                            u_cp_blur: self.gl.uniform_loc(prog, "uCarPlayBlur"),
                            u_rev_tex: self.gl.uniform_loc(prog, "uReverseTex"),
                            u_cp_w: self.gl.uniform_loc(prog, "uCpW"),
                            u_cp_bg_vis: self.gl.uniform_loc(prog, "uCpBgVis"),
                            u_wake: self.gl.uniform_loc(prog, "uWake"),
                            u_day_w: self.gl.uniform_loc(prog, "uDayW"),
                            u_rev_w: self.gl.uniform_loc(prog, "uRevW"),
                            u_transition: self.gl.uniform_loc(prog, "uTransition"),
                            prog,
                        };
                        self.log_lazy_ms("composite", t0);
                        self.composite = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(composite): {e}");
                        self.composite = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_blit_2d(&mut self) -> Option<Blit2dProgram> {
        match self.blit_2d {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.blit_2d = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "blit_2d",
                    vs,
                    shaders::BLIT_2D_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = Blit2dProgram {
                            u_tex: self.gl.uniform_loc(prog, "uTex"),
                            prog,
                        };
                        self.log_lazy_ms("blit_2d", t0);
                        self.blit_2d = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(blit_2d): {e}");
                        self.blit_2d = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_unblur_ext(&mut self) -> Option<UnblurExtProgram> {
        if !(self.gl.is_gles && self.gl.has_external_oes) {
            return None;
        }
        match self.unblur_ext {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.unblur_ext = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "unblur_ext",
                    vs,
                    shaders::UNBLUR_EXT_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = UnblurExtProgram {
                            u_cp_sharp: self.gl.uniform_loc(prog, "uCarPlaySharp"),
                            u_cp_blur: self.gl.uniform_loc(prog, "uCarPlayBlur"),
                            u_params: self.gl.uniform_loc(prog, "uParams"),
                            prog,
                        };
                        self.log_lazy_ms("unblur_ext", t0);
                        self.unblur_ext = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(unblur_ext): {e}");
                        self.unblur_ext = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_reverse_ext(&mut self) -> Option<ReverseExtProgram> {
        if !(self.gl.is_gles && self.gl.has_external_oes) {
            return None;
        }
        match self.reverse_ext {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let Some(vs) = self.ensure_fullscreen_vs() else {
                    self.reverse_ext = LazySlot::Failed;
                    return None;
                };
                let t0 = Instant::now();
                match self.gl.compile_program_with_vert(
                    "reverse_ext",
                    vs,
                    shaders::REVERSE_EXT_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = ReverseExtProgram {
                            u_rev_tex: self.gl.uniform_loc(prog, "uReverseTex"),
                            u_rev_alpha: self.gl.uniform_loc(prog, "uRevAlpha"),
                            prog,
                        };
                        self.log_lazy_ms("reverse_ext", t0);
                        self.reverse_ext = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(reverse_ext): {e}");
                        self.reverse_ext = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_ribbon(&mut self) -> Option<RibbonProgram> {
        match self.ribbon_prog {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match self.gl.compile_program(
                    "ribbon",
                    shaders::RIBBON_VERT,
                    shaders::RIBBON_FRAG,
                    &[(0, "aPos"), (1, "aDist"), (2, "aColor")],
                ) {
                    Ok(prog) => {
                        let p = RibbonProgram {
                            u_mvp: self.gl.uniform_loc(prog, "uMVP"),
                            u_feather: self.gl.uniform_loc(prog, "uFeather"),
                            u_feather_bot: self.gl.uniform_loc(prog, "uFeatherBot"),
                            prog,
                        };
                        self.log_lazy_ms("ribbon", t0);
                        self.ribbon_prog = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(ribbon): {e}");
                        self.ribbon_prog = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_mercury(&mut self) -> Option<MercuryProgram> {
        match self.mercury {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match self.gl.compile_program(
                    "mercury",
                    shaders::MERCURY_VERT,
                    shaders::MERCURY_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = MercuryProgram {
                            u_mvp: self.gl.uniform_loc(prog, "uMVP"),
                            u_dot_pos: self.gl.uniform_loc(prog, "uDotPos"),
                            u_col_a: self.gl.uniform_loc(prog, "uColA"),
                            u_alpha: self.gl.uniform_loc(prog, "uAlpha"),
                            u_day_boost: self.gl.uniform_loc(prog, "uDayBoost"),
                            prog,
                        };
                        self.log_lazy_ms("mercury", t0);
                        self.mercury = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(mercury): {e}");
                        self.mercury = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_vol_veil(&mut self) -> Option<VolVeilProgram> {
        match self.vol_veil {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match self.gl.compile_program(
                    "vol_veil",
                    shaders::VOL_VEIL_VERT,
                    shaders::VOL_VEIL_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = VolVeilProgram {
                            u_blur_tex: self.gl.uniform_loc(prog, "uBlurTex"),
                            u_vol_params: self.gl.uniform_loc(prog, "uVolParams"),
                            u_tip_glow: self.gl.uniform_loc(prog, "uTipGlow"),
                            u_accent_rgb: self.gl.uniform_loc(prog, "uAccentRgb"),
                            prog,
                        };
                        self.log_lazy_ms("vol_veil", t0);
                        self.vol_veil = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(vol_veil): {e}");
                        self.vol_veil = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_msdf(&mut self) -> Option<MsdfProgram> {
        match self.msdf_prog {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match self.gl.compile_program(
                    "msdf",
                    MSDF_VERT_SRC,
                    MSDF_FRAG_SRC,
                    &[(0, "aPos"), (1, "aUv"), (2, "aColor"), (3, "aPxRange")],
                ) {
                    Ok(prog) => {
                        let p = MsdfProgram {
                            u_mvp: self.gl.uniform_loc(prog, "uMVP"),
                            u_atlas: self.gl.uniform_loc(prog, "uAtlas"),
                            u_feather: self.gl.uniform_loc(prog, "uFeather"),
                            u_feather_bot: self.gl.uniform_loc(prog, "uFeatherBot"),
                            prog,
                        };
                        self.log_lazy_ms("msdf", t0);
                        self.msdf_prog = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(msdf): {e}");
                        self.msdf_prog = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_fbo_mist(&mut self) -> Option<FboTarget> {
        match self.fbo_mist {
            LazySlot::Ready(f) => Some(f),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match create_fbo(&self.gl, MIST_W, MIST_H) {
                    Ok(f) => {
                        self.log_lazy_ms("fbo_mist", t0);
                        self.fbo_mist = LazySlot::Ready(f);
                        Some(f)
                    }
                    Err(e) => {
                        eprintln!("KODO_FBO_ERR(fbo_mist): {e}");
                        self.fbo_mist = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_fbo_backdrop(&mut self) -> Option<FboTarget> {
        match self.fbo_backdrop {
            LazySlot::Ready(f) => Some(f),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match create_fbo(&self.gl, MIST_W, MIST_H) {
                    Ok(f) => {
                        self.log_lazy_ms("fbo_backdrop", t0);
                        self.fbo_backdrop = LazySlot::Ready(f);
                        self.fbo_backdrop_cache = None;
                        Some(f)
                    }
                    Err(e) => {
                        eprintln!("KODO_FBO_ERR(fbo_backdrop): {e}");
                        self.fbo_backdrop = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_blur_fbos(&mut self) -> Option<(FboTarget, FboTarget, FboTarget)> {
        match self.fbo_blur_abc {
            LazySlot::Ready(fbos) => Some(fbos),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                let a = match create_fbo(&self.gl, BLUR_A_W, BLUR_A_H) {
                    Ok(f) => f,
                    Err(e) => {
                        eprintln!("KODO_FBO_ERR(fbo_blur_a): {e}");
                        self.fbo_blur_abc = LazySlot::Failed;
                        return None;
                    }
                };
                let b = match create_fbo(&self.gl, BLUR_B_W, BLUR_B_H) {
                    Ok(f) => f,
                    Err(e) => {
                        eprintln!("KODO_FBO_ERR(fbo_blur_b): {e}");
                        unsafe {
                            (self.gl.delete_framebuffers)(1, &a.fbo);
                            (self.gl.delete_textures)(1, &a.tex);
                        }
                        self.fbo_blur_abc = LazySlot::Failed;
                        return None;
                    }
                };
                let c = match create_fbo(&self.gl, BLUR_C_W, BLUR_C_H) {
                    Ok(f) => f,
                    Err(e) => {
                        eprintln!("KODO_FBO_ERR(fbo_blur_c): {e}");
                        unsafe {
                            let fbos = [a.fbo, b.fbo];
                            let texs = [a.tex, b.tex];
                            (self.gl.delete_framebuffers)(2, fbos.as_ptr());
                            (self.gl.delete_textures)(2, texs.as_ptr());
                        }
                        self.fbo_blur_abc = LazySlot::Failed;
                        return None;
                    }
                };
                self.log_lazy_ms("fbo_blur_abc", t0);
                let triad = (a, b, c);
                self.fbo_blur_abc = LazySlot::Ready(triad);
                Some(triad)
            }
        }
    }

    pub(super) fn ensure_tex_msdf(&mut self) -> Option<GLuint> {
        match self.tex_msdf {
            LazySlot::Ready(tex) => Some(tex),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                // Expand packed RGB8 MSDF atlas to 4-byte-aligned RGBA8 once at init so Mesa 22.3.6
                // `etnaviv` takes the fast 32-bit `GL_RGBA` + `GL_UNPACK_ALIGNMENT=4` upload path
                // instead of byte-by-byte CPU `GL_RGB` unpack conversion.
                let px_count = (self.atlas.width as usize)
                    .saturating_mul(self.atlas.height as usize)
                    .min(self.atlas.rgb_pixels.len() / 3);
                let mut rgba = vec![255u8; px_count.saturating_mul(4)];
                let rgb = self.atlas.rgb_pixels;
                for i in 0..px_count {
                    let s = i * 3;
                    let d = i * 4;
                    rgba[d] = rgb[s];
                    rgba[d + 1] = rgb[s + 1];
                    rgba[d + 2] = rgb[s + 2];
                }
                let tex = create_rgba_texture(
                    &self.gl,
                    self.atlas.width as _,
                    self.atlas.height as _,
                    &rgba,
                );
                self.log_lazy_ms("tex_msdf_rgba8", t0);
                self.tex_msdf = LazySlot::Ready(tex);
                Some(tex)
            }
        }
    }

    /// Pre-compile ONLY the 2 tiny Home fast-boot shaders (`ribbon` + `msdf`) and upload the
    /// 4-byte-aligned `RGBA8` MSDF atlas so cold-boot Frame 1 paints real Kodo Home in `< 300 ms`
    /// while deferring heavy `mist`, `composite`, `mercury`, and `fbo_mist` to quiet idle frames!
    pub fn warm_home_fast_path(&mut self) {
        let _ = self.ensure_ribbon();
        let _ = self.ensure_tex_msdf();
        let _ = self.ensure_msdf();
    }

    /// Pre-compile ONLY the single-pass `GL_TEXTURE_2D` Reverse camera blit shader (`vs_fullscreen`
    /// + `composite`) when cold-booting or watchdog-respawning directly into hardware Reverse.
    ///
    /// Strictly avoids compiling Home/mist/Kawase/MSDF shaders or allocating FBOs/atlas so
    /// Frame 1 presents live Reverse camera frames in `< 20 ms` (FMVSS 111 watchdog safety).
    pub fn warm_reverse_path(&mut self) {
        let _ = self.ensure_composite();
    }

    /// Incrementally warm at most ONE deferred shader/FBO/atlas resource on settled post-boot
    /// idle frames so atmospheric mist, mercury indicator, wireless CarPlay transitions, Volume
    /// veil, and Reverse experience zero mid-animation shader compile stalls.
    ///
    /// Automatically stays gated (`false`, zero GPU work) while the startup/wake reveal animation
    /// is ramping (`wake < 0.999`), during its brief post-reveal settle window, or during any
    /// active screen transition / scroll / Volume HUD / Reverse frame.
    ///
    /// Returns `true` if a resource was warmed this call, or `false` when gated or once 100%
    /// warmed (after which calls are a single branch with zero GPU work and zero heap allocations).
    pub fn warm_next_deferred(&mut self) -> bool {
        if self.all_warmed || !self.deferred_warm_allowed {
            return false;
        }
        let has_oes = self.gl.is_gles && self.gl.has_external_oes;

        // 1. Deferred Home atmospheric resources (smoothly fade in post-reveal, fastest-first!)
        if self.fbo_mist.is_uninit() {
            let _ = self.ensure_fbo_mist();
            return true;
        }
        if self.blit_2d.is_uninit() {
            let _ = self.ensure_blit_2d();
            return true;
        }
        if self.fbo_backdrop.is_uninit() {
            let _ = self.ensure_fbo_backdrop();
            return true;
        }
        if self.mercury.is_uninit() {
            let _ = self.ensure_mercury();
            return true;
        }
        if self.composite.is_uninit() {
            let _ = self.ensure_composite();
            return true;
        }
        if self.mist.is_uninit() {
            let _ = self.ensure_mist();
            return true;
        }

        // 2. CarPlay / Volume / Reverse-OES deferred shaders (zero 90-line COMPOSITE_EXT!)
        if self.fbo_blur_abc.is_uninit() {
            let _ = self.ensure_blur_fbos();
            return true;
        }
        if has_oes && self.reverse_ext.is_uninit() {
            let _ = self.ensure_reverse_ext();
            return true;
        }
        if has_oes && self.kawase_ext.is_uninit() {
            let _ = self.ensure_kawase_ext();
            return true;
        }
        if has_oes && self.unblur_ext.is_uninit() {
            let _ = self.ensure_unblur_ext();
            return true;
        }
        if self.kawase.is_uninit() {
            let _ = self.ensure_kawase();
            return true;
        }
        if self.vol_veil.is_uninit() {
            let _ = self.ensure_vol_veil();
            return true;
        }

        // 3. Cover fast-boot Home shaders skipped when cold-booting directly into Reverse-at-t=0
        if self.ribbon_prog.is_uninit() {
            let _ = self.ensure_ribbon();
            return true;
        }
        if self.tex_msdf.is_uninit() {
            let _ = self.ensure_tex_msdf();
            return true;
        }
        if self.msdf_prog.is_uninit() {
            let _ = self.ensure_msdf();
            return true;
        }

        // 4. Pre-allocate triple-buffered VBO ring flush slots 0..4 (1 slot per idle frame) so
        // entering multi-flush screens like `Home -> Settings` incurs ZERO mid-transition
        // `glBufferData` CMA/GEM allocations on Vivante GC2000 `etnaviv`!
        const PREWARM_FLUSH_SLOTS: u8 = 4;
        if self.vbo_ring_warmed_slots < PREWARM_FLUSH_SLOTS {
            let fidx = self.vbo_ring_warmed_slots as usize;
            let rib_cap = match fidx {
                0 => INIT_PRIMARY_RIBBON_VBO_VERTS,
                1 | 2 => INIT_SECONDARY_RIBBON_VBO_VERTS * 2,
                _ => INIT_SECONDARY_RIBBON_VBO_VERTS,
            };
            let txt_cap = match fidx {
                0 | 2 => INIT_PRIMARY_TEXT_VBO_VERTS,
                _ => INIT_SECONDARY_TEXT_VBO_VERTS,
            };
            self.vbo_ribbon_ring.prewarm_flush_slot(
                &self.gl,
                fidx,
                rib_cap,
                size_of::<RibbonVertex>(),
            );
            self.vbo_text_ring
                .prewarm_flush_slot(&self.gl, fidx, txt_cap, size_of::<TextVertex>());
            self.vbo_ring_warmed_slots += 1;
            return true;
        }

        self.all_warmed = true;
        false
    }

    /// Pre-warm Mesa `etnaviv` Vivante GC2000 hardware ISA variants for `KAWASE_EXT_FRAG` and
    /// `UNBLUR_EXT_FRAG` with an already-bound live NV12 `GL_TEXTURE_EXTERNAL_OES` texture.
    ///
    /// `glLinkProgram()` compiles generic NIR only; Mesa `etnaviv` JIT-compiles the actual
    /// GC2000 2-plane NV12 lowering shader variant on the FIRST draw call that samples an NV12
    /// `EGLImage`. Running a single 1x1-pixel draw into scratch `fbo_blur_c` during a light
    /// settled CarPlay frame (~5 ms GPU) eliminates the 1-frame JIT hitch on Cycle 1
    /// `Reverse -> CarPlay`, `Home -> CarPlay`, and `CarPlay -> Home`!
    ///
    /// Never modifies `fbo_blur_a`, `fbo_blur_b`, or the default framebuffer (`0`).
    /// Returns `true` if a variant was warmed this call, `false` once both variants are ready.
    pub fn warm_next_external_nv12_variant(&mut self) -> bool {
        if self.ext_nv12_warmed_mask == 0b11 {
            return false;
        }
        let Some((cp_tex, true)) = self.external_carplay_tex else {
            return false;
        };
        let Some((_, _, fbo_c)) = self.ensure_blur_fbos() else {
            return false;
        };

        if (self.ext_nv12_warmed_mask & 0b01) == 0 {
            self.ext_nv12_warmed_mask |= 0b01;
            if let Some(kawase_ext) = self.ensure_kawase_ext() {
                let gl = &self.gl;
                unsafe {
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo_c.fbo);
                    (gl.viewport)(0, 0, 1, 1);
                    (gl.disable)(GL_BLEND);
                    (gl.use_program)(kawase_ext.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, cp_tex);
                    (gl.uniform_1i)(kawase_ext.u_tex, 0);
                    (gl.uniform_2f)(
                        kawase_ext.u_half_pixel,
                        1.0 / SCREEN_W as f32,
                        1.0 / SCREEN_H as f32,
                    );
                    (gl.uniform_1f)(kawase_ext.u_offset, 1.75);
                    (gl.uniform_1f)(kawase_ext.u_sat, 1.22);
                    (gl.uniform_1f)(kawase_ext.u_flip_y, 1.0);
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                    (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, 0);
                    (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                }
            }
            return true;
        }

        if (self.ext_nv12_warmed_mask & 0b10) == 0 {
            self.ext_nv12_warmed_mask |= 0b10;
            if let Some(unblur_ext) = self.ensure_unblur_ext() {
                let gl = &self.gl;
                unsafe {
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo_c.fbo);
                    (gl.viewport)(0, 0, 1, 1);
                    (gl.disable)(GL_BLEND);
                    (gl.use_program)(unblur_ext.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, cp_tex);
                    (gl.uniform_1i)(unblur_ext.u_cp_sharp, 0);
                    (gl.active_texture)(GL_TEXTURE0 + 1);
                    (gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
                    (gl.uniform_1i)(unblur_ext.u_cp_blur, 1);
                    (gl.uniform_4f)(unblur_ext.u_params, 0.5, 1.18, 0.48, 0.0);
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, 0);
                    (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                }
            }
            return true;
        }

        false
    }

    /// Returns `true` once both external-OES NV12 shader variants (`kawase_ext` + `unblur_ext`)
    /// have been pre-warmed against a real NV12 DMABUF surface.
    pub fn are_external_nv12_variants_warmed(&self) -> bool {
        self.ext_nv12_warmed_mask == 0b11
    }

    /// Returns `true` once all applicable shader programs, FBOs, and the MSDF atlas are warmed.
    pub fn is_all_warmed(&self) -> bool {
        self.all_warmed
    }

    /// Number of currently compiled GLSL shader programs (for profiling and cold-boot tests).
    pub fn compiled_shader_count(&self) -> usize {
        usize::from(self.mist.is_ready())
            + usize::from(self.kawase.is_ready())
            + usize::from(self.kawase_ext.is_ready())
            + usize::from(self.composite.is_ready())
            + usize::from(self.blit_2d.is_ready())
            + usize::from(self.unblur_ext.is_ready())
            + usize::from(self.reverse_ext.is_ready())
            + usize::from(self.ribbon_prog.is_ready())
            + usize::from(self.mercury.is_ready())
            + usize::from(self.vol_veil.is_ready())
            + usize::from(self.msdf_prog.is_ready())
    }
}
