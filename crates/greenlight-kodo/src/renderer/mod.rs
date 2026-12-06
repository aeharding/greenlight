//! Kodo Obsidian v1.3 Zero-Allocation GLES2 Renderer (`<= 8.0 ms` Vivante GC2000 budget).
//!
//! Strictly implements Rule 06 from `fundamentals.html`:
//! - 1/4-res `200x120` FBO for atmospheric mist + starlight + road ribs (<0.3 ms)
//! - 3-level Dual-Kawase blur pyramid (`200x120 -> 100x60 -> 50x30 -> 100x60`, <0.3 ms) over live CarPlay
//! - Pre-allocated geometry-tight triangle-strip ribbons (<12% screen fill)
//! - Tight `136x52` `smin()` liquid-mercury indicator quad (<1.8% screen fill)
//! - Pre-warmed MSDF atlas with 1 draw call per 3D plane (zero `fwidth` / zero runtime rasterization)
//! - Zero heap allocations, zero shader compiles, zero blocking I/O in `render_frame()`.

mod audio;
mod backdrop;
mod demo_textures;
pub mod geometry;
pub mod gl;
mod home;
mod maps;
mod overlays;
mod settings;
pub mod shaders;
mod standby;

#[cfg(test)]
mod tests;

pub use demo_textures::{fill_demo_carplay_rgba, fill_demo_reverse_rgba};

use core::ffi::c_void;
use core::fmt::Write;
use core::mem::size_of;

use crate::msdf::{
    FontWeight, MsdfAtlas, TextAlign, TextBatcher, TextVertex, MSDF_FRAG_SRC, MSDF_VERT_SRC,
};
use crate::renderer::geometry::{smoothstep, RibbonBatcher, RibbonVertex, StackStr};
use crate::renderer::gl::*;
use crate::state::KodoEngine;
use crate::{SCREEN_H, SCREEN_W};
use greenlight_maps::ViewportFrame;

const MIST_W: GLsizei = 200;
const MIST_H: GLsizei = 120;
const BLUR_A_W: GLsizei = 200;
const BLUR_A_H: GLsizei = 120;
const BLUR_B_W: GLsizei = 100;
const BLUR_B_H: GLsizei = 60;
const BLUR_C_W: GLsizei = 50;
const BLUR_C_H: GLsizei = 30;

const MAX_RIBBON_VERTS: usize = 65_536;
const MAX_TEXT_GLYPHS: usize = 2_048;
const MAX_TEXT_VERTS: usize = MAX_TEXT_GLYPHS * 6;

/// Flat orthographic 800x480 column-major `mat4` (top-left origin `(0, 0)` -> `(-1, +1)`).
pub const ORTHO_800X480: [f32; 16] = [
    2.0 / 800.0, 0.0, 0.0, 0.0,
    0.0, -2.0 / 480.0, 0.0, 0.0,
    0.0, 0.0, -1.0, 0.0,
    -1.0, 1.0, 0.0, 1.0,
];

struct FboTarget {
    fbo: GLuint,
    tex: GLuint,
    w: GLsizei,
    h: GLsizei,
}

struct MistProgram {
    prog: GLuint,
    u_time: GLint,
    u_col_a: GLint,
    u_col_b: GLint,
    u_set_w: GLint,
    u_wake: GLint,
    u_cam_z: GLint,
    u_cam_vel: GLint,
    u_cam_pose: GLint,
    u_focus_pos: GLint,
    u_home_shift: GLint,
    u_day_w: GLint,
    u_ripple: GLint,
}

struct KawaseProgram {
    prog: GLuint,
    u_tex: GLint,
    u_half_pixel: GLint,
    u_offset: GLint,
    u_sat: GLint,
    u_flip_y: GLint,
    u_vib_gain: GLint,
}

struct CompositeProgram {
    prog: GLuint,
    u_mist_tex: GLint,
    u_cp_sharp: GLint,
    u_cp_blur: GLint,
    u_rev_tex: GLint,
    u_cp_w: GLint,
    u_cp_bg_vis: GLint,
    u_wake: GLint,
    u_day_w: GLint,
    u_rev_w: GLint,
}

struct ReverseExtProgram {
    prog: GLuint,
    u_rev_tex: GLint,
}

struct RibbonProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_feather: GLint,
    u_feather_bot: GLint,
}

struct MercuryProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_dot_pos: GLint,
    u_col_a: GLint,
    u_alpha: GLint,
    u_day_boost: GLint,
}

struct VolVeilProgram {
    prog: GLuint,
    u_blur_tex: GLint,
    u_alpha: GLint,
    u_use_blur: GLint,
}

struct MsdfProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_atlas: GLint,
    u_feather: GLint,
    u_feather_bot: GLint,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct FrameDrawStats {
    pub draw_calls: u32,
    pub ribbon_verts: usize,
    pub text_verts: usize,
    pub kawase_ran: bool,
}

pub struct KodoRenderer {
    gl: Gl,
    mist: MistProgram,
    kawase: KawaseProgram,
    kawase_ext: Option<KawaseProgram>,
    composite: CompositeProgram,
    composite_ext: Option<CompositeProgram>,
    reverse_ext: Option<ReverseExtProgram>,
    ribbon_prog: RibbonProgram,
    mercury: MercuryProgram,
    vol_veil: VolVeilProgram,
    msdf_prog: MsdfProgram,

    fbo_mist: FboTarget,
    fbo_blur_a: FboTarget,
    fbo_blur_b: FboTarget,
    fbo_blur_c: FboTarget,

    tex_msdf: GLuint,
    tex_carplay: GLuint,
    tex_reverse: GLuint,
    external_carplay_tex: Option<(GLuint, bool)>,
    external_reverse_tex: Option<(GLuint, bool)>,

    vbo_fs_quad: GLuint,
    vbo_mercury_quad: GLuint,
    vbo_vol_strip: GLuint,
    vbo_ribbon: GLuint,
    vbo_text: GLuint,
    vbo_ribbon_cursor: usize,
    vbo_text_cursor: usize,
    vbo_ribbon_orphaned: bool,
    vbo_text_orphaned: bool,

    // GC2000 60.0 FPS Home bokeh cache: throttles 4-pass Kawase pyramid to 20 Hz on settled Home
    // while refreshing immediately on transitions, Volume veil, Day/Night shifts, or fresh uploads.
    blur_valid: bool,
    blur_vib_q: i32,
    blur_frame_skip: u8,
    prev_cp_underlay_vis: bool,

    ribbons: RibbonBatcher,
    text: TextBatcher,
    str_buf: StackStr<128>,
    map_pts_scratch: Vec<(f32, f32)>,
    last_stats: FrameDrawStats,
}

impl KodoRenderer {
    pub fn new(gl: Gl, atlas: &'static MsdfAtlas) -> Result<Self, String> {
        let mist = {
            let prog = gl.compile_program(
                "mist",
                shaders::FULLSCREEN_VERT,
                shaders::MIST_FRAG,
                &[(0, "aPos")],
            )?;
            MistProgram {
                u_time: gl.uniform_loc(prog, "uTime"),
                u_col_a: gl.uniform_loc(prog, "uColA"),
                u_col_b: gl.uniform_loc(prog, "uColB"),
                u_set_w: gl.uniform_loc(prog, "uSetW"),
                u_wake: gl.uniform_loc(prog, "uWake"),
                u_cam_z: gl.uniform_loc(prog, "uCamZ"),
                u_cam_vel: gl.uniform_loc(prog, "uCamVel"),
                u_cam_pose: gl.uniform_loc(prog, "uCamPose"),
                u_focus_pos: gl.uniform_loc(prog, "uFocusPos"),
                u_home_shift: gl.uniform_loc(prog, "uHomeShift"),
                u_day_w: gl.uniform_loc(prog, "uDayW"),
                u_ripple: gl.uniform_loc(prog, "uRipple"),
                prog,
            }
        };

        let kawase = {
            let prog = gl.compile_program(
                "kawase",
                shaders::FULLSCREEN_VERT,
                shaders::KAWASE_FRAG,
                &[(0, "aPos")],
            )?;
            KawaseProgram {
                u_tex: gl.uniform_loc(prog, "uTex"),
                u_half_pixel: gl.uniform_loc(prog, "uHalfPixel"),
                u_offset: gl.uniform_loc(prog, "uOffset"),
                u_sat: gl.uniform_loc(prog, "uSat"),
                u_flip_y: gl.uniform_loc(prog, "uFlipY"),
                u_vib_gain: gl.uniform_loc(prog, "uVibGain"),
                prog,
            }
        };

        let kawase_ext = if gl.is_gles && gl.has_external_oes {
            gl.compile_program(
                "kawase_ext",
                shaders::FULLSCREEN_VERT,
                shaders::KAWASE_EXT_FRAG,
                &[(0, "aPos")],
            )
            .ok()
            .map(|prog| KawaseProgram {
                u_tex: gl.uniform_loc(prog, "uTex"),
                u_half_pixel: gl.uniform_loc(prog, "uHalfPixel"),
                u_offset: gl.uniform_loc(prog, "uOffset"),
                u_sat: gl.uniform_loc(prog, "uSat"),
                u_flip_y: gl.uniform_loc(prog, "uFlipY"),
                u_vib_gain: -1,
                prog,
            })
        } else {
            None
        };

        let composite = {
            let prog = gl.compile_program(
                "composite",
                shaders::FULLSCREEN_VERT,
                shaders::COMPOSITE_FRAG,
                &[(0, "aPos")],
            )?;
            CompositeProgram {
                u_mist_tex: gl.uniform_loc(prog, "uMistTex"),
                u_cp_sharp: gl.uniform_loc(prog, "uCarPlaySharp"),
                u_cp_blur: gl.uniform_loc(prog, "uCarPlayBlur"),
                u_rev_tex: gl.uniform_loc(prog, "uReverseTex"),
                u_cp_w: gl.uniform_loc(prog, "uCpW"),
                u_cp_bg_vis: gl.uniform_loc(prog, "uCpBgVis"),
                u_wake: gl.uniform_loc(prog, "uWake"),
                u_day_w: gl.uniform_loc(prog, "uDayW"),
                u_rev_w: gl.uniform_loc(prog, "uRevW"),
                prog,
            }
        };

        let composite_ext = if gl.is_gles && gl.has_external_oes {
            gl.compile_program(
                "composite_ext",
                shaders::FULLSCREEN_VERT,
                shaders::COMPOSITE_EXT_FRAG,
                &[(0, "aPos")],
            )
            .ok()
            .map(|prog| CompositeProgram {
                u_mist_tex: gl.uniform_loc(prog, "uMistTex"),
                u_cp_sharp: gl.uniform_loc(prog, "uCarPlaySharp"),
                u_cp_blur: gl.uniform_loc(prog, "uCarPlayBlur"),
                u_rev_tex: gl.uniform_loc(prog, "uReverseTex"),
                u_cp_w: gl.uniform_loc(prog, "uCpW"),
                u_cp_bg_vis: gl.uniform_loc(prog, "uCpBgVis"),
                u_wake: gl.uniform_loc(prog, "uWake"),
                u_day_w: gl.uniform_loc(prog, "uDayW"),
                u_rev_w: gl.uniform_loc(prog, "uRevW"),
                prog,
            })
        } else {
            None
        };

        let reverse_ext = if gl.is_gles && gl.has_external_oes {
            gl.compile_program(
                "reverse_ext",
                shaders::FULLSCREEN_VERT,
                shaders::REVERSE_EXT_FRAG,
                &[(0, "aPos")],
            )
            .ok()
            .map(|prog| ReverseExtProgram {
                u_rev_tex: gl.uniform_loc(prog, "uReverseTex"),
                prog,
            })
        } else {
            None
        };

        let ribbon_prog = {
            let prog = gl.compile_program(
                "ribbon",
                shaders::RIBBON_VERT,
                shaders::RIBBON_FRAG,
                &[(0, "aPos"), (1, "aDist"), (2, "aColor")],
            )?;
            RibbonProgram {
                u_mvp: gl.uniform_loc(prog, "uMVP"),
                u_feather: gl.uniform_loc(prog, "uFeather"),
                u_feather_bot: gl.uniform_loc(prog, "uFeatherBot"),
                prog,
            }
        };

        let mercury = {
            let prog = gl.compile_program(
                "mercury",
                shaders::MERCURY_VERT,
                shaders::MERCURY_FRAG,
                &[(0, "aPos")],
            )?;
            MercuryProgram {
                u_mvp: gl.uniform_loc(prog, "uMVP"),
                u_dot_pos: gl.uniform_loc(prog, "uDotPos"),
                u_col_a: gl.uniform_loc(prog, "uColA"),
                u_alpha: gl.uniform_loc(prog, "uAlpha"),
                u_day_boost: gl.uniform_loc(prog, "uDayBoost"),
                prog,
            }
        };

        let vol_veil = {
            let prog = gl.compile_program(
                "vol_veil",
                shaders::VOL_VEIL_VERT,
                shaders::VOL_VEIL_FRAG,
                &[(0, "aPos")],
            )?;
            VolVeilProgram {
                u_blur_tex: gl.uniform_loc(prog, "uBlurTex"),
                u_alpha: gl.uniform_loc(prog, "uAlpha"),
                u_use_blur: gl.uniform_loc(prog, "uUseBlur"),
                prog,
            }
        };

        let msdf_prog = {
            let prog = gl.compile_program(
                "msdf",
                MSDF_VERT_SRC,
                MSDF_FRAG_SRC,
                &[(0, "aPos"), (1, "aUv"), (2, "aColor"), (3, "aPxRange")],
            )?;
            MsdfProgram {
                u_mvp: gl.uniform_loc(prog, "uMVP"),
                u_atlas: gl.uniform_loc(prog, "uAtlas"),
                u_feather: gl.uniform_loc(prog, "uFeather"),
                u_feather_bot: gl.uniform_loc(prog, "uFeatherBot"),
                prog,
            }
        };

        // Pre-allocate FBOs ONCE at boot
        let fbo_mist = create_fbo(&gl, MIST_W, MIST_H)?;
        let fbo_blur_a = create_fbo(&gl, BLUR_A_W, BLUR_A_H)?;
        let fbo_blur_b = create_fbo(&gl, BLUR_B_W, BLUR_B_H)?;
        let fbo_blur_c = create_fbo(&gl, BLUR_C_W, BLUR_C_H)?;

        // Upload MSDF RGB8 atlas ONCE at boot
        let tex_msdf = create_rgb_texture(&gl, atlas.width as GLsizei, atlas.height as GLsizei, atlas.rgb_pixels);

        // Pre-allocate 800x480 CarPlay & Reverse underlay textures initialized to pure opaque black.
        // FMVSS 111 safety rule: NEVER default live Reverse to synthetic demo imagery!
        // Preview/simulator tools opt in explicitly via `seed_demo_textures()` or `upload_*_rgba()`.
        let black_rgba = [0u8, 0, 0, 255].repeat((SCREEN_W * SCREEN_H) as usize);
        let tex_carplay =
            create_rgba_texture(&gl, SCREEN_W as GLsizei, SCREEN_H as GLsizei, &black_rgba);
        let tex_reverse =
            create_rgba_texture(&gl, SCREEN_W as GLsizei, SCREEN_H as GLsizei, &black_rgba);

        // Pre-allocate static & dynamic VBOs ONCE at boot
        let fs_verts: [f32; 8] = [-1.0, -1.0, 1.0, -1.0, -1.0, 1.0, 1.0, 1.0];
        let vbo_fs_quad = create_static_vbo(&gl, &fs_verts);

        // Tight 170x52 quad for liquid-mercury 4-stop indicator (`x=315..485, y=400..452`)
        let merc_verts: [f32; 8] = [315.0, 400.0, 485.0, 400.0, 315.0, 452.0, 485.0, 452.0];
        let vbo_mercury_quad = create_static_vbo(&gl, &merc_verts);

        // Tight 800x112 bottom strip for Volume progressive blur + scrim (`y=368..480`)
        let vol_verts: [f32; 8] = [0.0, 368.0, 800.0, 368.0, 0.0, 480.0, 800.0, 480.0];
        let vbo_vol_strip = create_static_vbo(&gl, &vol_verts);

        let vbo_ribbon = create_dynamic_vbo(&gl, MAX_RIBBON_VERTS * size_of::<RibbonVertex>());
        let vbo_text = create_dynamic_vbo(&gl, MAX_TEXT_GLYPHS * 6 * size_of::<TextVertex>());

        unsafe {
            (gl.disable)(GL_DEPTH_TEST);
            (gl.disable)(GL_CULL_FACE);
            (gl.disable)(GL_SCISSOR_TEST);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, 0);
        }

        Ok(Self {
            gl,
            mist,
            kawase,
            kawase_ext,
            composite,
            composite_ext,
            reverse_ext,
            ribbon_prog,
            mercury,
            vol_veil,
            msdf_prog,
            fbo_mist,
            fbo_blur_a,
            fbo_blur_b,
            fbo_blur_c,
            tex_msdf,
            tex_carplay,
            tex_reverse,
            external_carplay_tex: None,
            external_reverse_tex: None,
            vbo_fs_quad,
            vbo_mercury_quad,
            vbo_vol_strip,
            vbo_ribbon,
            vbo_text,
            vbo_ribbon_cursor: 0,
            vbo_text_cursor: 0,
            vbo_ribbon_orphaned: false,
            vbo_text_orphaned: false,
            blur_valid: false,
            blur_vib_q: -1,
            blur_frame_skip: 0,
            prev_cp_underlay_vis: false,
            ribbons: RibbonBatcher::new(MAX_RIBBON_VERTS),
            text: TextBatcher::new(atlas, MAX_TEXT_GLYPHS),
            str_buf: StackStr::new(),
            map_pts_scratch: Vec::with_capacity(512),
            last_stats: FrameDrawStats::default(),
        })
    }

    pub fn gl(&self) -> &Gl {
        &self.gl
    }

    pub fn last_stats(&self) -> FrameDrawStats {
        self.last_stats
    }

    /// Upload a new 800x480 RGBA8 CarPlay frame (desktop simulator / CPU fallback path).
    pub fn upload_carplay_rgba(&mut self, rgba: &[u8]) {
        if rgba.len() < (SCREEN_W * SCREEN_H * 4) as usize {
            return;
        }
        self.blur_valid = false;
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
            (self.gl.tex_sub_image_2d)(
                GL_TEXTURE_2D,
                0,
                0,
                0,
                SCREEN_W as GLsizei,
                SCREEN_H as GLsizei,
                GL_RGBA,
                GL_UNSIGNED_BYTE,
                rgba.as_ptr() as *const c_void,
            );
        }
    }

    /// Upload a new 800x480 RGBA8 ADV7180 Reverse Camera frame.
    pub fn upload_reverse_rgba(&mut self, rgba: &[u8]) {
        if rgba.len() < (SCREEN_W * SCREEN_H * 4) as usize {
            return;
        }
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_reverse);
            (self.gl.tex_sub_image_2d)(
                GL_TEXTURE_2D,
                0,
                0,
                0,
                SCREEN_W as GLsizei,
                SCREEN_H as GLsizei,
                GL_RGBA,
                GL_UNSIGNED_BYTE,
                rgba.as_ptr() as *const c_void,
            );
        }
    }

    /// Bind a zero-copy CODA960 `EGLImage` CarPlay texture (ARMv7 Etnaviv path).
    /// Tuple is `(gl_tex_id, is_texture_external_oes)`.
    pub fn set_external_carplay_texture(&mut self, tex_id: Option<(GLuint, bool)>) {
        if self.external_carplay_tex.is_some() != tex_id.is_some() {
            self.blur_valid = false;
        }
        self.external_carplay_tex = tex_id;
    }

    /// Bind a zero-copy ADV7180 CSI `EGLImage` Reverse Camera texture (ARMv7 Etnaviv path).
    /// Tuple is `(gl_tex_id, is_texture_external_oes)`.
    pub fn set_external_reverse_texture(&mut self, tex_id: Option<(GLuint, bool)>) {
        self.external_reverse_tex = tex_id;
    }

    /// Explicitly opt in to synthetic demo CarPlay & Reverse textures for desktop preview/sim harnesses.
    /// Never called by `KodoRenderer::new()` so live automotive builds never display fake camera imagery.
    pub fn seed_demo_textures(&mut self, day_mode: bool) {
        let mut demo_cp = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
        fill_demo_carplay_rgba(&mut demo_cp, day_mode);
        self.upload_carplay_rgba(&demo_cp);

        let mut demo_rev = vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize];
        fill_demo_reverse_rgba(&mut demo_rev, day_mode);
        self.upload_reverse_rgba(&demo_rev);
    }

    /// Render one complete Kodo Obsidian v1.3 frame into `target_fbo` (0 for default window/GBM surface).
    /// Performs ZERO heap allocations.
    pub fn render_frame(&mut self, engine: &KodoEngine, target_fbo: GLuint) {
        self.render_frame_with_map(engine, target_fbo, None);
    }

    /// Render one complete Kodo Obsidian v1.3 frame with optional zero-alloc culled offline vector
    /// map [`ViewportFrame`] (`#24`) into `target_fbo`. Performs ZERO heap allocations.
    pub fn render_frame_with_map(
        &mut self,
        engine: &KodoEngine,
        target_fbo: GLuint,
        map_frame: Option<&ViewportFrame>,
    ) {
        let f = engine.frame();
        self.last_stats = FrameDrawStats::default();
        self.begin_frame_vbos();

        // ------------------------------------------------------------------
        // SAFETY FAST-PATH (FMVSS 111): Instant 0ms Reverse Camera Cut
        // Preempts CarPlay Standby, BT Pairing, and ALL Confirmation Overlays at 0 ms!
        // ------------------------------------------------------------------
        if f.rev_w > 0.5 {
            if f.camera_signal_live {
                if f.vol_alpha > 0.015 {
                    let (rev_src, rev_ext) = self.external_reverse_tex.unwrap_or((self.tex_reverse, false));
                    self.run_kawase_pyramid(rev_src, rev_ext, self.tex_reverse, 1.0, 0.0);
                    // Reverse overwrote fbo_blur_b — force immediate CarPlay re-blur on exit!
                    self.blur_valid = false;
                    self.last_stats.kawase_ran = true;
                }
                self.draw_base_composite(f, target_fbo);
            } else {
                // FMVSS 111 degraded no-signal path (P2-1): unconditionally clear target_fbo to
                // pure #000000 black and skip draw_base_composite so a stale zero-copy external
                // camera EGLImage can NEVER bleed behind "Camera Signal Unavailable"!
                let gl = &self.gl;
                unsafe {
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                    (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                    (gl.disable)(GL_BLEND);
                    (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                    (gl.clear)(GL_COLOR_BUFFER_BIT);
                }
            }

            self.ribbons.clear();
            self.text.clear();

            if f.camera_signal_live {
                // Live ADV7180 video: dynamic curved silk guides (straight center when CAN steer absent)
                if f.reverse_guides_on {
                    let eff_steer = if f.has_live_steering { f.steer_deg } else { 0.0 };
                    self.ribbons.push_reverse_silk_guides(eff_steer);
                }
            } else {
                // Degraded FMVSS 111 state: NO video lock -> pure black, ZERO guides, calm direct warning!
                self.text.push_text(
                    "Camera Signal Unavailable",
                    400.0,
                    224.0,
                    FontWeight::Medium,
                    28.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, 0.96],
                );
                self.text.push_text(
                    "Check surroundings directly",
                    400.0,
                    264.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.796, 0.835, 0.882, 0.86],
                );
            }

            // Minimal top-left gear readout: hide "· 0°" completely unless CAN steering is live (#29)
            self.str_buf.clear();
            if f.has_live_steering {
                let deg = f.steer_deg.round() as i32;
                let _ = if deg > 0 {
                    write!(self.str_buf, "R  ·  +{deg}°")
                } else {
                    write!(self.str_buf, "R  ·  {deg}°")
                };
            } else {
                let _ = write!(self.str_buf, "R");
            }
            self.text.push_text(
                self.str_buf.as_str(),
                28.0,
                34.0,
                FontWeight::Medium,
                20.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, 0.88],
            );
            self.flush_ribbons(&ORTHO_800X480, false);
            self.flush_text(&ORTHO_800X480, false);

            if f.vol_alpha > 0.015 {
                self.draw_volume_layer(f, f.camera_signal_live);
            }
            return;
        }

        // ------------------------------------------------------------------
        // PASS 1: 1/4-Res (200x120) Obsidian Atmospheric Mist FBO (<0.3 ms)
        // Skip entirely during 100% opaque fullscreen CarPlay OR settled fullscreen Maps!
        // ------------------------------------------------------------------
        let settled_opaque_maps = f.maps_w >= 0.995 && f.wake >= 0.96 && f.vol_alpha <= 0.015;
        if f.cp_w < 0.999 && !settled_opaque_maps {
            self.run_mist_pass(f);
        }

        // ------------------------------------------------------------------
        // PASS 2: Dual-Kawase Blur Pyramid over Live CarPlay (GC2000 60.0 FPS budget!)
        // Pre-bakes Apple Dark Vibrancy at 100x60 K4 (64x fewer pixels than 800x480) and
        // refreshes settled Home bokeh at 20 Hz (every 3rd frame) while keeping transitions,
        // Volume veil, Day/Night changes, and first-frame previews 100% immediate.
        // ------------------------------------------------------------------
        let cp_underlay_vis = f.cp_w.max(f.cp_bg_vis * f.wake);
        let cp_underlay_now = cp_underlay_vis > 0.015;
        if cp_underlay_now && !self.prev_cp_underlay_vis {
            self.blur_valid = false;
        }
        self.prev_cp_underlay_vis = cp_underlay_now;

        let need_cp_blur = (cp_underlay_now && f.cp_w < 0.99)
            || (f.vol_alpha > 0.015 && f.cp_w > 0.02);
        if need_cp_blur {
            let vib_gain = if f.cp_w < 0.99 {
                0.56 + (0.42 - 0.56) * f.day_w
            } else {
                0.0
            };
            let vib_q = (vib_gain * 100.0).round() as i32;
            let settled_home = f.cp_w <= 0.001 && f.vol_alpha <= 0.015;
            let must_refresh =
                !self.blur_valid || !settled_home || vib_q != self.blur_vib_q || self.blur_frame_skip == 0;
            if must_refresh {
                let (src_tex, is_ext) = self.external_carplay_tex.unwrap_or((self.tex_carplay, false));
                self.run_kawase_pyramid(src_tex, is_ext, self.tex_carplay, 1.22, vib_gain);
                self.blur_valid = true;
                self.blur_vib_q = vib_q;
                self.blur_frame_skip = 2;
                self.last_stats.kawase_ran = true;
            } else {
                self.blur_frame_skip -= 1;
            }
        }

        // ------------------------------------------------------------------
        // PASS 3: Full-Screen Base Composite (Mist + Rack-Focused CarPlay Glass)
        // ------------------------------------------------------------------
        if settled_opaque_maps {
            let gl = &self.gl;
            let bg_r = if f.map.pack_loaded { day_mix(0.0, 0.055, f.day_w) } else { 0.0 };
            let bg_g = if f.map.pack_loaded { day_mix(0.0, 0.075, f.day_w) } else { 0.0 };
            let bg_b = if f.map.pack_loaded { day_mix(0.0, 0.106, f.day_w) } else { 0.0 };
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.clear_color)(bg_r, bg_g, bg_b, 1.0);
                (gl.clear)(GL_COLOR_BUFFER_BIT);
            }
        } else {
            self.draw_base_composite(f, target_fbo);
        }

        // ------------------------------------------------------------------
        // PASS 4: Ignition Wake / ACC-Off Sleep Spark (pinpoint starlight -> horizon)
        // ------------------------------------------------------------------
        if f.wake > 0.005 && f.wake < 0.96 {
            self.ribbons.clear();
            self.ribbons.push_wake_spark(f.wake);
            self.flush_ribbons(&ORTHO_800X480, false);
        }

        let mist_vis = smoothstep(0.18, 0.96, f.wake);
        // Dissolve underlying foreground text cleanly while Confirm Overlay is active so hero
        // SSP digits & Reboot/Clear questions have 100% razor-sharp zero-ghosting contrast!
        let confirm_att = 1.0 - 0.96 * f.confirm_w.clamp(0.0, 1.0);
        let ui_vis = f.wake_text * (1.0 - f.rev_w) * confirm_att;
        let top_bar_vis = f.wake_text * (1.0 - 0.65 * f.confirm_w.clamp(0.0, 1.0));
        let day_boost = 1.0 + 0.25 * f.day_w;

        // ------------------------------------------------------------------
        // PASS 5: HOME 3D HORIZON PLANE (Z=1)
        // ------------------------------------------------------------------
        let home_vis = smoothstep(0.36, 0.90, f.screen_w[0]) * mist_vis * (1.0 - f.cp_w);
        if home_vis > 0.015 {
            self.draw_home_plane(engine, f, home_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 6: SETTINGS 3D HORIZON RIDGE & VALLEY PLANES (Z=2)
        // ------------------------------------------------------------------
        let set_vis = smoothstep(0.04, 0.58, f.screen_w[1]) * mist_vis;
        if set_vis > 0.015 {
            self.draw_settings_planes(engine, f, set_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 7: FM / USB AUDIO 3D HORIZON PLANE (Z=2)
        // ------------------------------------------------------------------
        let fm_vis = smoothstep(0.04, 0.58, f.screen_w[2]) * mist_vis;
        if fm_vis > 0.015 {
            self.draw_fm_plane(engine, f, fm_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 7a: OFFLINE VECTOR MAPS 3D HORIZON PLANE (Z=2, #24)
        // ------------------------------------------------------------------
        let maps_vis = smoothstep(0.04, 0.58, f.maps_w) * mist_vis;
        if maps_vis > 0.015 {
            self.draw_maps_plane(f, map_frame, maps_vis, ui_vis, day_boost, settled_opaque_maps);
        }

        // ------------------------------------------------------------------
        // PASS 7b: CARPLAY STANDBY / PAIRING 3D HORIZON PLANE (Z=2, #28)
        // ------------------------------------------------------------------
        let standby_vis = smoothstep(0.04, 0.58, f.standby_w)
            * mist_vis
            * (1.0 - 0.88 * f.confirm_w.clamp(0.0, 1.0));
        if standby_vis > 0.015 {
            self.draw_carplay_standby_plane(engine, f, standby_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 8: FOREGROUND HUD (Rock-Steady Top Bar + Status Notice + Volume)
        // ------------------------------------------------------------------
        self.draw_top_bar(engine, f, top_bar_vis);
        if !f.status_notice.is_empty() && f.vol_alpha < 0.05 && f.confirm_w < 0.05 && f.cp_w < 0.5 {
            self.ribbons.clear();
            self.text.clear();
            self.text.push_truncated(
                f.status_notice.as_str(),
                720.0,
                400.0,
                454.0,
                FontWeight::Regular,
                19.0,
                TextAlign::Center,
                [0.980, 0.860, 0.560, 0.90 * f.wake_text],
            );
            self.flush_text(&ORTHO_800X480, false);
        }
        if f.vol_alpha * f.wake_text > 0.015 {
            self.draw_volume_layer(f, f.cp_w > 0.02);
        }

        // ------------------------------------------------------------------
        // PASS 8b: REUSABLE ZERO-BOX FOCUS CONFIRMATION OVERLAY (#28 & #29)
        // 0 draw calls when hidden or preempted by FMVSS 111 Reverse!
        // ------------------------------------------------------------------
        if f.confirm_w > 0.01 && f.confirm_active.is_some() && f.rev_w <= 0.0 {
            self.draw_confirm_overlay(f, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 9: ISSUE #1 NIGHT-DRIVING BLACK SCRIM (0 draw calls when awake or in Reverse!)
        // ------------------------------------------------------------------
        if f.night_scrim_alpha > 0.002 && f.rev_w <= 0.0 {
            let a = f.night_scrim_alpha.clamp(0.0, 1.0);
            self.ribbons.clear();
            self.ribbons.push_gradient_rect(
                0.0,
                0.0,
                SCREEN_W as f32,
                SCREEN_H as f32,
                [0.0, 0.0, 0.0, a],
                [0.0, 0.0, 0.0, a],
            );
            self.flush_ribbons(&ORTHO_800X480, false);
        }
    }


    /// Orphan both dynamic streaming VBOs once at frame start and reset monotonic append cursors.
    /// Prevents Vivante GC2000 / Mesa etnaviv mid-frame pipeline stalls from overwriting offset 0
    /// while earlier draws in the same frame's command buffer still reference the VBO.
    fn begin_frame_vbos(&mut self) {
        self.vbo_ribbon_cursor = 0;
        self.vbo_text_cursor = 0;
        // Lazy-orphan streaming VBOs on the first flush of each frame that actually emits
        // vertices, avoiding ~1.1 MiB/frame of unused etnaviv GEM allocations during settled
        // fullscreen CarPlay video playback.
        self.vbo_ribbon_orphaned = false;
        self.vbo_text_orphaned = false;
    }

    fn flush_ribbons(&mut self, mvp: &[f32; 16], feather: bool) {
        let verts = self.ribbons.vertices();
        let avail = MAX_RIBBON_VERTS.saturating_sub(self.vbo_ribbon_cursor);
        let count = verts.len().min(avail);
        if count == 0 {
            return;
        }
        let orphan_now = !self.vbo_ribbon_orphaned;
        self.vbo_ribbon_orphaned = true;
        let gl = &self.gl;
        let stride = size_of::<RibbonVertex>() as GLsizei;
        let first_vert = self.vbo_ribbon_cursor;
        let byte_offset = (first_vert * size_of::<RibbonVertex>()) as GLintptr;
        let byte_len = (count * size_of::<RibbonVertex>()) as GLsizeiptr;
        unsafe {
            (gl.enable)(GL_BLEND);
            (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            (gl.use_program)(self.ribbon_prog.prog);
            (gl.uniform_matrix_4fv)(self.ribbon_prog.u_mvp, 1, GL_FALSE, mvp.as_ptr());
            if feather {
                (gl.uniform_4f)(self.ribbon_prog.u_feather, 1.0, 130.0, 161.0, 424.0);
                (gl.uniform_2f)(self.ribbon_prog.u_feather_bot, 458.0, 476.0);
            } else {
                (gl.uniform_4f)(self.ribbon_prog.u_feather, 0.0, 0.0, 0.0, 0.0);
                (gl.uniform_2f)(self.ribbon_prog.u_feather_bot, 0.0, 0.0);
            }

            (gl.bind_buffer)(GL_ARRAY_BUFFER, self.vbo_ribbon);
            if orphan_now {
                (gl.buffer_data)(
                    GL_ARRAY_BUFFER,
                    (MAX_RIBBON_VERTS * size_of::<RibbonVertex>()) as GLsizeiptr,
                    core::ptr::null(),
                    GL_STREAM_DRAW,
                );
            }
            (gl.buffer_sub_data)(
                GL_ARRAY_BUFFER,
                byte_offset,
                byte_len,
                verts.as_ptr() as *const c_void,
            );

            (gl.enable_vertex_attrib_array)(0);
            (gl.enable_vertex_attrib_array)(1);
            (gl.enable_vertex_attrib_array)(2);
            (gl.disable_vertex_attrib_array)(3);
            (gl.vertex_attrib_pointer)(0, 2, GL_FLOAT, GL_FALSE, stride, core::ptr::null());
            (gl.vertex_attrib_pointer)(1, 3, GL_FLOAT, GL_FALSE, stride, (2 * 4) as *const c_void);
            (gl.vertex_attrib_pointer)(2, 4, GL_FLOAT, GL_FALSE, stride, (5 * 4) as *const c_void);

            (gl.draw_arrays)(GL_TRIANGLES, first_vert as GLint, count as GLsizei);

            (gl.disable_vertex_attrib_array)(2);
            (gl.disable_vertex_attrib_array)(1);
            (gl.disable_vertex_attrib_array)(0);
        }
        self.vbo_ribbon_cursor += count;
        self.last_stats.draw_calls += 1;
        self.last_stats.ribbon_verts += count;
    }

    fn flush_text(&mut self, mvp: &[f32; 16], feather: bool) {
        let verts = self.text.vertices();
        let avail = MAX_TEXT_VERTS.saturating_sub(self.vbo_text_cursor);
        let count = verts.len().min(avail);
        if count == 0 {
            return;
        }
        let orphan_now = !self.vbo_text_orphaned;
        self.vbo_text_orphaned = true;
        let gl = &self.gl;
        let stride = size_of::<TextVertex>() as GLsizei;
        let first_vert = self.vbo_text_cursor;
        let byte_offset = (first_vert * size_of::<TextVertex>()) as GLintptr;
        let byte_len = (count * size_of::<TextVertex>()) as GLsizeiptr;
        unsafe {
            (gl.enable)(GL_BLEND);
            (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            (gl.use_program)(self.msdf_prog.prog);
            (gl.uniform_matrix_4fv)(self.msdf_prog.u_mvp, 1, GL_FALSE, mvp.as_ptr());
            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, self.tex_msdf);
            (gl.uniform_1i)(self.msdf_prog.u_atlas, 0);
            if feather {
                (gl.uniform_4f)(self.msdf_prog.u_feather, 1.0, 130.0, 161.0, 424.0);
                (gl.uniform_2f)(self.msdf_prog.u_feather_bot, 458.0, 476.0);
            } else {
                (gl.uniform_4f)(self.msdf_prog.u_feather, 0.0, 0.0, 0.0, 0.0);
                (gl.uniform_2f)(self.msdf_prog.u_feather_bot, 0.0, 0.0);
            }

            (gl.bind_buffer)(GL_ARRAY_BUFFER, self.vbo_text);
            if orphan_now {
                (gl.buffer_data)(
                    GL_ARRAY_BUFFER,
                    (MAX_TEXT_VERTS * size_of::<TextVertex>()) as GLsizeiptr,
                    core::ptr::null(),
                    GL_STREAM_DRAW,
                );
            }
            (gl.buffer_sub_data)(
                GL_ARRAY_BUFFER,
                byte_offset,
                byte_len,
                verts.as_ptr() as *const c_void,
            );

            (gl.enable_vertex_attrib_array)(0);
            (gl.enable_vertex_attrib_array)(1);
            (gl.enable_vertex_attrib_array)(2);
            (gl.enable_vertex_attrib_array)(3);
            (gl.vertex_attrib_pointer)(0, 2, GL_FLOAT, GL_FALSE, stride, core::ptr::null());
            (gl.vertex_attrib_pointer)(1, 2, GL_FLOAT, GL_FALSE, stride, (2 * 4) as *const c_void);
            (gl.vertex_attrib_pointer)(2, 4, GL_FLOAT, GL_FALSE, stride, (4 * 4) as *const c_void);
            (gl.vertex_attrib_pointer)(3, 1, GL_FLOAT, GL_FALSE, stride, (8 * 4) as *const c_void);

            (gl.draw_arrays)(GL_TRIANGLES, first_vert as GLint, count as GLsizei);

            (gl.disable_vertex_attrib_array)(3);
            (gl.disable_vertex_attrib_array)(2);
            (gl.disable_vertex_attrib_array)(1);
            (gl.disable_vertex_attrib_array)(0);
        }
        self.vbo_text_cursor += count;
        self.last_stats.draw_calls += 1;
        self.last_stats.text_verts += count;
    }

    unsafe fn draw_static_2d_strip(&self, vbo: GLuint) {
        let gl = &self.gl;
        unsafe {
            (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
            (gl.enable_vertex_attrib_array)(0);
            (gl.disable_vertex_attrib_array)(1);
            (gl.disable_vertex_attrib_array)(2);
            (gl.disable_vertex_attrib_array)(3);
            (gl.vertex_attrib_pointer)(0, 2, GL_FLOAT, GL_FALSE, 0, core::ptr::null());
            (gl.draw_arrays)(GL_TRIANGLE_STRIP, 0, 4);
            (gl.disable_vertex_attrib_array)(0);
        }
    }
}

impl Drop for KodoRenderer {
    fn drop(&mut self) {
        let gl = &self.gl;
        unsafe {
            let fbos = [self.fbo_mist.fbo, self.fbo_blur_a.fbo, self.fbo_blur_b.fbo, self.fbo_blur_c.fbo];
            (gl.delete_framebuffers)(fbos.len() as GLsizei, fbos.as_ptr());
            let texs = [
                self.fbo_mist.tex,
                self.fbo_blur_a.tex,
                self.fbo_blur_b.tex,
                self.fbo_blur_c.tex,
                self.tex_msdf,
                self.tex_carplay,
                self.tex_reverse,
            ];
            (gl.delete_textures)(texs.len() as GLsizei, texs.as_ptr());
            let vbos = [
                self.vbo_fs_quad,
                self.vbo_mercury_quad,
                self.vbo_vol_strip,
                self.vbo_ribbon,
                self.vbo_text,
            ];
            (gl.delete_buffers)(vbos.len() as GLsizei, vbos.as_ptr());
            (gl.delete_program)(self.mist.prog);
            (gl.delete_program)(self.kawase.prog);
            if let Some(ref k) = self.kawase_ext {
                (gl.delete_program)(k.prog);
            }
            (gl.delete_program)(self.composite.prog);
            if let Some(ref c) = self.composite_ext {
                (gl.delete_program)(c.prog);
            }
            if let Some(ref r) = self.reverse_ext {
                (gl.delete_program)(r.prog);
            }
            (gl.delete_program)(self.ribbon_prog.prog);
            (gl.delete_program)(self.mercury.prog);
            (gl.delete_program)(self.vol_veil.prog);
            (gl.delete_program)(self.msdf_prog.prog);
        }
    }
}

#[inline]
fn day_mix(night_a: f32, day_a: f32, day_w: f32) -> f32 {
    night_a + (day_a - night_a) * day_w.clamp(0.0, 1.0)
}

fn format_mm_ss<const N: usize>(buf: &mut StackStr<N>, sec: f32) {
    buf.clear();
    let s = sec.max(0.0) as u32;
    let _ = write!(buf, "{:02}:{:02}", s / 60, s % 60);
}

fn create_fbo(gl: &Gl, w: GLsizei, h: GLsizei) -> Result<FboTarget, String> {
    let mut fbo: GLuint = 0;
    let mut tex: GLuint = 0;
    unsafe {
        (gl.gen_textures)(1, &mut tex);
        (gl.bind_texture)(GL_TEXTURE_2D, tex);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        (gl.tex_image_2d)(
            GL_TEXTURE_2D,
            0,
            GL_RGBA as GLint,
            w,
            h,
            0,
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            core::ptr::null(),
        );

        (gl.gen_framebuffers)(1, &mut fbo);
        (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
        (gl.framebuffer_texture_2d)(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
        let status = (gl.check_framebuffer_status)(GL_FRAMEBUFFER);
        (gl.bind_framebuffer)(GL_FRAMEBUFFER, 0);
        if status != GL_FRAMEBUFFER_COMPLETE {
            (gl.delete_framebuffers)(1, &fbo);
            (gl.delete_textures)(1, &tex);
            return Err(format!("FBO {w}x{h} incomplete: 0x{status:x}"));
        }
    }
    Ok(FboTarget { fbo, tex, w, h })
}

fn create_rgb_texture(gl: &Gl, w: GLsizei, h: GLsizei, pixels: &[u8]) -> GLuint {
    let mut tex: GLuint = 0;
    unsafe {
        (gl.gen_textures)(1, &mut tex);
        (gl.bind_texture)(GL_TEXTURE_2D, tex);
        (gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 1);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        (gl.tex_image_2d)(
            GL_TEXTURE_2D,
            0,
            GL_RGB as GLint,
            w,
            h,
            0,
            GL_RGB,
            GL_UNSIGNED_BYTE,
            pixels.as_ptr() as *const c_void,
        );
    }
    tex
}

fn create_rgba_texture(gl: &Gl, w: GLsizei, h: GLsizei, pixels: &[u8]) -> GLuint {
    let mut tex: GLuint = 0;
    unsafe {
        (gl.gen_textures)(1, &mut tex);
        (gl.bind_texture)(GL_TEXTURE_2D, tex);
        (gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        (gl.tex_image_2d)(
            GL_TEXTURE_2D,
            0,
            GL_RGBA as GLint,
            w,
            h,
            0,
            GL_RGBA,
            GL_UNSIGNED_BYTE,
            pixels.as_ptr() as *const c_void,
        );
    }
    tex
}

fn create_static_vbo(gl: &Gl, data: &[f32]) -> GLuint {
    let mut vbo: GLuint = 0;
    unsafe {
        (gl.gen_buffers)(1, &mut vbo);
        (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
        (gl.buffer_data)(
            GL_ARRAY_BUFFER,
            core::mem::size_of_val(data) as GLsizeiptr,
            data.as_ptr() as *const c_void,
            GL_STATIC_DRAW,
        );
    }
    vbo
}

fn create_dynamic_vbo(gl: &Gl, byte_size: usize) -> GLuint {
    let mut vbo: GLuint = 0;
    unsafe {
        (gl.gen_buffers)(1, &mut vbo);
        (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
        (gl.buffer_data)(
            GL_ARRAY_BUFFER,
            byte_size as GLsizeiptr,
            core::ptr::null(),
            GL_STREAM_DRAW,
        );
    }
    vbo
}
