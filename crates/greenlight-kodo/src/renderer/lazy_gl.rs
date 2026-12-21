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
    CrestVeilProgram, FboTarget, INIT_PRIMARY_RIBBON_VBO_VERTS, INIT_PRIMARY_TEXT_VBO_VERTS,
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

    pub(super) fn ensure_crest_veil(&mut self) -> Option<CrestVeilProgram> {
        match self.crest_veil {
            LazySlot::Ready(p) => Some(p),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                match self.gl.compile_program(
                    "crest_veil",
                    shaders::CREST_VEIL_VERT,
                    shaders::CREST_VEIL_FRAG,
                    &[(0, "aPos")],
                ) {
                    Ok(prog) => {
                        let p = CrestVeilProgram {
                            u_quad_rect: self.gl.uniform_loc(prog, "uQuadRect"),
                            u_normal_map: self.gl.uniform_loc(prog, "uNormalMap"),
                            u_light_pos: self.gl.uniform_loc(prog, "uLightPos"),
                            u_veil_params: self.gl.uniform_loc(prog, "uVeilParams"),
                            prog,
                        };
                        self.log_lazy_ms("crest_veil", t0);
                        self.crest_veil = LazySlot::Ready(p);
                        Some(p)
                    }
                    Err(e) => {
                        eprintln!("KODO_SHADER_ERR(crest_veil): {e}");
                        self.crest_veil = LazySlot::Failed;
                        None
                    }
                }
            }
        }
    }

    pub(super) fn ensure_tex_crest_normal(&mut self) -> Option<GLuint> {
        match self.tex_crest_normal {
            LazySlot::Ready(t) => Some(t),
            LazySlot::Failed => None,
            LazySlot::Uninit => {
                let t0 = Instant::now();
                let map = crate::crest_normal::decode_embedded();
                let tex = create_rgba_texture(&self.gl, map.width as _, map.height as _, &map.rgba);
                self.log_lazy_ms("tex_crest_normal", t0);
                self.tex_crest_normal = LazySlot::Ready(tex);
                Some(tex)
            }
        }
    }

    /// Pre-compile ONLY the Wave 22B Sculpted Mazda Crest Boot Veil shaders (`crest_veil`,
    /// `ribbon`, `msdf`) + `384x308` normal map + `RGBA8` MSDF atlas (3 shaders total — half of
    /// `warm_home_fast_path()`) so Frame 1 swaps pure `#000000` obsidian + traveling point-light
    /// Mazda crest + bottom-right paired device whisper strictly BEFORE `backlight_revealed`!
    pub fn warm_boot_veil_fast_path(&mut self) {
        let _ = self.ensure_tex_crest_normal();
        let _ = self.ensure_crest_veil();
        let _ = self.ensure_ribbon();
        let _ = self.ensure_tex_msdf();
        let _ = self.ensure_msdf();
    }

    /// Pre-compile the Home cold-boot shaders (`ribbon`, `msdf`, `mist`, `blit_2d`, `mercury`,
    /// `composite`) + `fbo_mist` / `fbo_backdrop` + 4-byte-aligned `RGBA8` MSDF atlas (~7-11 ms
    /// total on warm Mesa 24.0.9 cache) so Frame 1 ALREADY renders the real atmospheric halo and
    /// mercury indicator with zero delayed 18-frame `mist_fade` pop-in and faster `guest-warmed`!
    pub fn warm_home_fast_path(&mut self) {
        let _ = self.ensure_ribbon();
        let _ = self.ensure_tex_msdf();
        let _ = self.ensure_msdf();
        let _ = self.ensure_fbo_mist();
        let _ = self.ensure_blit_2d();
        let _ = self.ensure_fbo_backdrop();
        let _ = self.ensure_mercury();
        let _ = self.ensure_composite();
        let _ = self.ensure_mist();
        if self.is_mist_composite_ready() {
            self.mist_fade = 1.0;
        }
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

        // 0. Cover fast-boot Veil & Home shaders FIRST when booting in Door-Open Pre-Wake stealth
        //    dark or Reverse-at-t=0 (already Ready on normal boots -> single-branch no-ops!)
        //    so even a brief < 200 ms stealth Pre-Wake has Frame-1 Veil/Home shaders warmed first!
        if self.tex_crest_normal.is_uninit() {
            let _ = self.ensure_tex_crest_normal();
            return true;
        }
        if self.crest_veil.is_uninit() {
            let _ = self.ensure_crest_veil();
            return true;
        }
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

        // 4. Pre-allocate triple-buffered VBO ring flush slots 0..6 (1 slot per idle frame) so
        // entering multi-flush screens (`Home -> Settings`, `System`/`Phones`/`Display`, `USB Audio`,
        // and `Volume HUD`/`Night Scrim` stacked over Settings!) incurs ZERO mid-transition
        // `glBufferData` CMA/GEM allocations on Vivante GC2000 `etnaviv`!
        const PREWARM_FLUSH_SLOTS: u8 = 6;
        if self.vbo_ring_warmed_slots < PREWARM_FLUSH_SLOTS {
            let fidx = self.vbo_ring_warmed_slots as usize;
            let rib_cap = match fidx {
                // Flush slots 0 and 1 both need primary ribbon capacity so crossfading
                // Home <-> Vehicle (`i-ELOOP` Mazda3 wireframe ~6.7k verts) never grows a VBO!
                0 | 1 => INIT_PRIMARY_RIBBON_VBO_VERTS,
                2 => INIT_SECONDARY_RIBBON_VBO_VERTS * 2,
                _ => INIT_SECONDARY_RIBBON_VBO_VERTS,
            };
            let txt_cap = match fidx {
                0..=2 => INIT_PRIMARY_TEXT_VBO_VERTS,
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

        // 5. 1x1-pixel pre-draw warmup for deferred offscreen shaders & FBOs (1 per idle frame):
        //    `glLinkProgram()` compiles generic NIR only and `glTexImage2D(..., NULL)` defers
        //    Vivante GC2000 Tile-Status (TS) CMA/GEM allocation until the very first draw call!
        //    Pre-drawing 1x1 into `fbo_blur_a`, `fbo_blur_b`, `fbo_backdrop`, and `fbo_blur_c`
        //    eliminates the ~100 ms first-ever `CarPlay -> Home` / Volume HUD ISA+TS hitch!
        if self.warm_next_predraw_step() {
            return true;
        }

        self.all_warmed = true;
        false
    }

    /// Scoped helper for tiny offscreen pre-draw passes: binds `fbo`, sets viewport `(0, 0, w, h)`
    /// and blend state, runs `draw`, and unconditionally restores `GL_TEXTURE0`, `GL_BLEND` off,
    /// default framebuffer `0`, and full `800x480` viewport.
    fn with_offscreen_predraw_viewport(
        &self,
        fbo: GLuint,
        w: GLsizei,
        h: GLsizei,
        blend: bool,
        draw: impl FnOnce(&Gl),
    ) {
        let gl = &self.gl;
        unsafe {
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.viewport)(0, 0, w, h);
            if blend {
                (gl.enable)(GL_BLEND);
                (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            } else {
                (gl.disable)(GL_BLEND);
            }
            draw(gl);
            (gl.active_texture)(GL_TEXTURE0);
            if blend {
                (gl.disable)(GL_BLEND);
            }
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, 0);
            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
        }
    }

    /// Execute at most ONE tiny offscreen pre-draw pass (`KAWASE_FRAG` into `fbo_blur_a`/`b`,
    /// `COMPOSITE_FRAG` into `fbo_backdrop`, `VOL_VEIL_FRAG` into `fbo_blur_c`, plus `MIST_FRAG`
    /// and `BLIT_2D_FRAG`/`MERCURY_FRAG` for Door-Open stealth Pre-Wake) without mutating
    /// `blur_valid`, `vol_frost_valid`, `mist_valid`, live populated FBOs, or default FBO `0`.
    fn warm_next_predraw_step(&mut self) -> bool {
        if self.predraw_warmed_mask == 0b0011_1111 {
            return false;
        }
        if (self.predraw_warmed_mask & 0b0001) == 0 {
            self.predraw_warmed_mask |= 0b0001;
            // Skip if `fbo_blur_a` already holds live CarPlay blur, Reverse blur, in-flight K1->K2, or Volume frost.
            if !self.blur_valid
                && !self.blur_holds_reverse
                && !self.vol_frost_valid
                && matches!(self.blur_stage, super::CarPlayBlurStage::Empty)
                && let (Some((fbo_a, _, _)), Some(kawase)) =
                    (self.fbo_blur_abc.get(), self.kawase.get())
            {
                let cp_tex = self.tex_carplay;
                self.with_offscreen_predraw_viewport(fbo_a.fbo, 1, 1, false, |gl| unsafe {
                    (gl.use_program)(kawase.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_2D, cp_tex);
                    (gl.uniform_1i)(kawase.u_tex, 0);
                    (gl.uniform_2f)(
                        kawase.u_half_pixel,
                        1.0 / SCREEN_W as f32,
                        1.0 / SCREEN_H as f32,
                    );
                    (gl.uniform_1f)(kawase.u_offset, 1.75);
                    (gl.uniform_1f)(kawase.u_sat, 1.22);
                    (gl.uniform_1f)(kawase.u_flip_y, 1.0);
                    if kawase.u_vib_gain >= 0 {
                        (gl.uniform_1f)(kawase.u_vib_gain, 0.0);
                    }
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                });
            }
            return true;
        }
        if (self.predraw_warmed_mask & 0b0010) == 0 {
            self.predraw_warmed_mask |= 0b0010;
            // Skip if `fbo_blur_b` already holds a live CarPlay/Reverse blur snapshot.
            if !self.blur_valid
                && !self.blur_holds_reverse
                && let (Some((fbo_a, fbo_b, _)), Some(kawase)) =
                    (self.fbo_blur_abc.get(), self.kawase.get())
            {
                self.with_offscreen_predraw_viewport(fbo_b.fbo, 1, 1, false, |gl| unsafe {
                    (gl.use_program)(kawase.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_2D, fbo_a.tex);
                    (gl.uniform_1i)(kawase.u_tex, 0);
                    (gl.uniform_2f)(
                        kawase.u_half_pixel,
                        0.5 / BLUR_A_W as f32,
                        0.5 / BLUR_A_H as f32,
                    );
                    (gl.uniform_1f)(kawase.u_offset, 2.25);
                    (gl.uniform_1f)(kawase.u_sat, 1.0);
                    (gl.uniform_1f)(kawase.u_flip_y, 0.0);
                    if kawase.u_vib_gain >= 0 {
                        (gl.uniform_1f)(kawase.u_vib_gain, 0.78);
                    }
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                });
            }
            return true;
        }
        if (self.predraw_warmed_mask & 0b0100) == 0 {
            self.predraw_warmed_mask |= 0b0100;
            // Skip if `fbo_backdrop` already holds a valid cached backdrop composite.
            if self.fbo_backdrop_cache.is_none()
                && let (Some(fbo_bg), Some(comp)) = (self.fbo_backdrop.get(), self.composite.get())
            {
                let mist_tex = self.fbo_mist.get().map_or(self.tex_carplay, |m| m.tex);
                let blur_tex = self
                    .fbo_blur_abc
                    .get()
                    .map_or(self.tex_carplay, |(_, b, _)| b.tex);
                let rev_tex = self.active_reverse_tex();
                let cp_tex = self.tex_carplay;
                self.with_offscreen_predraw_viewport(fbo_bg.fbo, 1, 1, false, |gl| unsafe {
                    (gl.use_program)(comp.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_2D, mist_tex);
                    (gl.uniform_1i)(comp.u_mist_tex, 0);
                    (gl.active_texture)(GL_TEXTURE1);
                    (gl.bind_texture)(GL_TEXTURE_2D, cp_tex);
                    (gl.uniform_1i)(comp.u_cp_sharp, 1);
                    (gl.active_texture)(GL_TEXTURE0 + 2);
                    (gl.bind_texture)(GL_TEXTURE_2D, blur_tex);
                    (gl.uniform_1i)(comp.u_cp_blur, 2);
                    (gl.active_texture)(GL_TEXTURE0 + 3);
                    (gl.bind_texture)(GL_TEXTURE_2D, rev_tex);
                    (gl.uniform_1i)(comp.u_rev_tex, 3);
                    (gl.uniform_1f)(comp.u_cp_w, 0.0);
                    (gl.uniform_1f)(comp.u_cp_bg_vis, 1.0);
                    (gl.uniform_1f)(comp.u_wake, 1.0);
                    (gl.uniform_1f)(comp.u_day_w, 0.0);
                    (gl.uniform_1f)(comp.u_rev_w, 0.0);
                    if comp.u_transition >= 0 {
                        (gl.uniform_4f)(comp.u_transition, 0.0, 0.0, 1.0, 0.0);
                    }
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                });
                self.fbo_backdrop_cache = None;
            }
            return true;
        }
        if (self.predraw_warmed_mask & 0b1000) == 0 {
            self.predraw_warmed_mask |= 0b1000;
            if let (Some((fbo_a, _, fbo_c)), Some(vol_veil)) =
                (self.fbo_blur_abc.get(), self.vol_veil.get())
            {
                // `VOL_VEIL_VERT` maps `vbo_vol_strip` (`aPos.x in [528..800]`) to `ndcX in
                // [+0.32..+1.0]`. A `2x1` viewport maps that span to `winX in [1.32..2.00]`,
                // cleanly rasterizing pixel `(1, 0)` center `(1.5, 0.5)` inside `50x30` `fbo_c`
                // (a `1x1` viewport would miss pixel `(0, 0)` center `0.5` with 0 fragments!).
                self.with_offscreen_predraw_viewport(fbo_c.fbo, 2, 1, true, |gl| unsafe {
                    (gl.use_program)(vol_veil.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_2D, fbo_a.tex);
                    (gl.uniform_1i)(vol_veil.u_blur_tex, 0);
                    (gl.uniform_4f)(vol_veil.u_vol_params, 1.0, 1.0, 0.0, 1.0);
                    (gl.uniform_4f)(vol_veil.u_tip_glow, 700.0, 240.0, 0.05, 0.0);
                    (gl.uniform_3f)(vol_veil.u_accent_rgb, 0.85, 0.91, 0.98);
                    self.draw_static_2d_strip(self.vbo_vol_strip);
                });
            }
            return true;
        }
        if (self.predraw_warmed_mask & 0b01_0000) == 0 {
            self.predraw_warmed_mask |= 0b01_0000;
            // On normal Home boots `mist_valid` is already true after full-res `run_mist_pass()`;
            // during Door-Open Pre-Wake stealth dark, `mist_valid == false` so pre-draw 1x1 into
            // `fbo_mist` to fault Vivante GC2000 TS + `MIST_FRAG` ISA without setting `mist_valid`.
            if !self.mist_valid
                && let (Some(fbo_mist), Some(mist)) = (self.fbo_mist.get(), self.mist.get())
            {
                self.with_offscreen_predraw_viewport(fbo_mist.fbo, 1, 1, false, |gl| unsafe {
                    (gl.use_program)(mist.prog);
                    (gl.uniform_1f)(mist.u_time, 0.0);
                    (gl.uniform_3f)(mist.u_col_a, 0.25, 0.35, 0.50);
                    (gl.uniform_3f)(mist.u_col_b, 0.10, 0.16, 0.28);
                    (gl.uniform_1f)(mist.u_set_w, 0.0);
                    (gl.uniform_1f)(mist.u_wake, 1.0);
                    (gl.uniform_1f)(mist.u_cam_z, 0.0);
                    (gl.uniform_1f)(mist.u_cam_vel, 0.0);
                    (gl.uniform_4f)(mist.u_cam_pose, 0.0, 0.0, 0.0, 0.0);
                    (gl.uniform_2f)(mist.u_focus_pos, 0.5, 0.5);
                    (gl.uniform_1f)(mist.u_home_shift, 0.0);
                    (gl.uniform_1f)(mist.u_day_w, 0.0);
                    (gl.uniform_1f)(mist.u_ripple, 0.0);
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                });
            }
            return true;
        }
        if (self.predraw_warmed_mask & 0b10_0000) == 0 {
            self.predraw_warmed_mask |= 0b10_0000;
            if let Some((_, _, fbo_c)) = self.fbo_blur_abc.get() {
                if let Some(blit) = self.blit_2d.get() {
                    let src_tex = self.fbo_mist.get().map_or(self.tex_carplay, |m| m.tex);
                    self.with_offscreen_predraw_viewport(fbo_c.fbo, 1, 1, false, |gl| unsafe {
                        (gl.use_program)(blit.prog);
                        (gl.active_texture)(GL_TEXTURE0);
                        (gl.bind_texture)(GL_TEXTURE_2D, src_tex);
                        (gl.uniform_1i)(blit.u_tex, 0);
                        self.draw_static_2d_strip(self.vbo_fs_quad);
                    });
                }
                if let Some(merc) = self.mercury.get() {
                    let identity_mvp: [f32; 16] = [
                        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                        1.0,
                    ];
                    self.with_offscreen_predraw_viewport(fbo_c.fbo, 1, 1, true, |gl| unsafe {
                        (gl.use_program)(merc.prog);
                        (gl.uniform_matrix_4fv)(merc.u_mvp, 1, GL_FALSE, identity_mvp.as_ptr());
                        (gl.uniform_2f)(merc.u_dot_pos, 0.0, 0.0);
                        (gl.uniform_3f)(merc.u_col_a, 0.85, 0.91, 0.98);
                        (gl.uniform_1f)(merc.u_alpha, 0.0);
                        (gl.uniform_1f)(merc.u_day_boost, 0.0);
                        self.draw_static_2d_strip(self.vbo_fs_quad);
                    });
                }
            }
            return true;
        }
        false
    }

    /// Pre-warm Mesa `etnaviv` Vivante GC2000 hardware ISA variants for `UNBLUR_EXT_FRAG`,
    /// `REVERSE_EXT_FRAG`, and `KAWASE_EXT_FRAG` with an already-bound live NV12
    /// `GL_TEXTURE_EXTERNAL_OES` texture.
    ///
    /// `glLinkProgram()` compiles generic NIR only; Mesa `etnaviv` JIT-compiles the actual
    /// GC2000 2-plane NV12 lowering shader variant on the FIRST draw call that samples an NV12
    /// `EGLImage`. Running a single 1x1-pixel draw into scratch `fbo_blur_c` during a quiet idle
    /// frame (~5 ms GPU) eliminates the 1-frame JIT hitch on Cycle 1 `Home -> CarPlay`,
    /// `Reverse -> CarPlay`, and `CarPlay -> Home`!
    ///
    /// Never modifies `fbo_blur_a`, `fbo_blur_b`, or the default framebuffer (`0`).
    /// Returns `true` if a variant was warmed this call, `false` once all variants are ready.
    pub fn warm_next_external_nv12_variant(&mut self) -> bool {
        let Some((cp_tex, true)) = self.external_carplay_tex else {
            return false;
        };
        self.warm_next_external_nv12_variant_with_tex(cp_tex)
    }

    /// Pre-warm one external-OES NV12 shader variant step using an explicit `GL_TEXTURE_EXTERNAL_OES`
    /// texture bound by the host (e.g., an already-registered prewarmed CODA960 DMABUF slot while
    /// settled idle on Home or in stealth Pre-Wake BEFORE the first CarPlay IDR arrives!).
    ///
    /// Strictly gated on `self.deferred_warm_allowed` (matching `warm_next_deferred()`) and split
    /// across 3 separate calm idle frames (`UNBLUR_EXT`, `REVERSE_EXT`, `KAWASE_EXT`) so active
    /// Home/Settings scrolling never hits a multi-shader NV12 ISA compile hitch!
    pub fn warm_next_external_nv12_variant_with_tex(&mut self, cp_tex: GLuint) -> bool {
        if !self.deferred_warm_allowed || self.ext_nv12_warmed_mask == 0b111 || cp_tex == 0 {
            return false;
        }
        if !(self.gl.is_gles && self.gl.has_external_oes) {
            return false;
        }
        let Some((_, _, fbo_c)) = self.ensure_blur_fbos() else {
            return false;
        };

        // Step 1 (`0b001`): Warm `UNBLUR_EXT_FRAG` on its own calm idle frame so first
        // `Home/Settings -> CarPlay` attach hits 0 cold NV12 ISA compiles.
        if (self.ext_nv12_warmed_mask & 0b001) == 0 {
            self.ext_nv12_warmed_mask |= 0b001;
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

        // Step 2 (`0b010`): Warm `REVERSE_EXT_FRAG` on its own calm idle frame so settled direct
        // CarPlay blit & Reverse OES hit 0 cold NV12 ISA compiles.
        if (self.ext_nv12_warmed_mask & 0b010) == 0 {
            self.ext_nv12_warmed_mask |= 0b010;
            if let Some(rev_ext) = self.ensure_reverse_ext() {
                let gl = &self.gl;
                unsafe {
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo_c.fbo);
                    (gl.viewport)(0, 0, 1, 1);
                    (gl.disable)(GL_BLEND);
                    (gl.use_program)(rev_ext.prog);
                    (gl.active_texture)(GL_TEXTURE0);
                    (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, cp_tex);
                    (gl.uniform_1i)(rev_ext.u_rev_tex, 0);
                    if rev_ext.u_rev_alpha >= 0 {
                        (gl.uniform_1f)(rev_ext.u_rev_alpha, 1.0);
                    }
                    self.draw_static_2d_strip(self.vbo_fs_quad);
                    (gl.bind_texture)(GL_TEXTURE_EXTERNAL_OES, 0);
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, 0);
                    (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                }
            }
            return true;
        }

        // Step 3 (`0b100`): Warm `KAWASE_EXT_FRAG` so the very first `CarPlay -> Home` K1 capture
        // hits 0 cold NV12 ISA compiles!
        if (self.ext_nv12_warmed_mask & 0b100) == 0 {
            self.ext_nv12_warmed_mask |= 0b100;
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

        false
    }

    /// Returns `true` when the most recently rendered frame is calm & settled and permits
    /// incremental deferred shader/FBO/NV12 prewarming without risking a mid-scroll hitch.
    #[inline]
    pub fn is_deferred_warm_allowed(&self) -> bool {
        self.deferred_warm_allowed
    }

    /// Returns `true` once all 1x1-pixel offscreen pre-draw passes (`KAWASE_FRAG`, `COMPOSITE_FRAG`,
    /// `VOL_VEIL_FRAG`, `MIST_FRAG`, `BLIT_2D_FRAG`, `MERCURY_FRAG` across `fbo_blur_a`/`b`/`c`,
    /// `fbo_backdrop`, and `fbo_mist`) have completed.
    pub fn is_predraw_warmed(&self) -> bool {
        self.predraw_warmed_mask == 0b0011_1111
    }

    /// Returns `true` once all external-OES NV12 shader variants (`unblur_ext` + `reverse_ext` +
    /// `kawase_ext`) have been pre-warmed against a real NV12 DMABUF surface.
    pub fn are_external_nv12_variants_warmed(&self) -> bool {
        self.ext_nv12_warmed_mask == 0b111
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
            + usize::from(self.crest_veil.is_ready())
    }
}
