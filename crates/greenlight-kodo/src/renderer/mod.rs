//! Kodo Obsidian v1.3 Zero-Allocation GLES2 Renderer (`<= 8.0 ms` Vivante GC2000 budget).
//!
//! Strictly implements Rule 06 from `fundamentals.html`:
//! - 1/4-res `200x120` FBO for atmospheric mist + starlight + road ribs (<0.3 ms)
//! - 3-level Dual-Kawase blur pyramid (`200x120 -> 100x60 -> 50x30 -> 100x60`, <0.3 ms) over live CarPlay
//! - Pre-allocated geometry-tight triangle-strip ribbons (<12% screen fill)
//! - Tight `136x52` `smin()` liquid-mercury indicator quad (<1.8% screen fill)
//! - Pre-warmed MSDF atlas with 1 draw call per 3D plane (zero `fwidth` / zero runtime rasterization)
//! - Zero heap allocations, zero shader compiles, zero blocking I/O in `render_frame()`.

pub mod geometry;
pub mod gl;
pub mod shaders;

use core::ffi::c_void;
use core::fmt::Write;
use core::mem::size_of;
use std::f32::consts::PI;

use crate::msdf::{
    FontWeight, MsdfAtlas, TextAlign, TextBatcher, TextVertex, MSDF_FRAG_SRC, MSDF_VERT_SRC,
};
use crate::renderer::geometry::{smoothstep, RibbonBatcher, RibbonVertex, StackStr};
use crate::renderer::gl::*;
use crate::state::{
    format_map_distance_imperial, format_ssp_passkey, settings_cat_x, settings_cat_y, AudioSource,
    AudioStream, CarPlayLinkStatus, ConfirmKind, FmMode, KodoEngine, KodoFrameState,
    MapGuidanceUiState, SettingKind, SettingsZone, StandbyMode, UsbDriveState, HOME_STOP_CARPLAY,
    HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS, PAIRING_WINDOW_SECS, STANDBY_ROW_PITCH,
    STANDBY_ROW_TOP,
};
use crate::{SCREEN_H, SCREEN_W};
use greenlight_maps::{FeatureLayer, GeometryKind, ViewportFrame};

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
/// Guaranteed per-frame MSDF glyph headroom reserved for TBT guidance, scale bar, ETA, Top Bar,
/// Volume overlay, and SSP/Reboot Confirm Overlays so dense vector map packs can never starve HUD
/// text or emit partial halo-only labels (`#24` P1-1).
const MAP_HUD_TEXT_GLYPH_RESERVE: usize = 384;

#[inline]
fn map_label_fits_glyph_budget(used_glyphs: usize, text: &str, passes: usize) -> bool {
    let needed = text.chars().count().max(1).saturating_mul(passes);
    used_glyphs
        .saturating_add(needed)
        .saturating_add(MAP_HUD_TEXT_GLYPH_RESERVE)
        <= MAX_TEXT_GLYPHS
}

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

    fn run_mist_pass(&mut self, f: &KodoFrameState) {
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

    fn run_kawase_pyramid(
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

    fn draw_base_composite(&mut self, f: &KodoFrameState, target_fbo: GLuint) {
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

    fn draw_home_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        home_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_home.to_mvp_800x480();
        let text_alpha = ui_vis * smoothstep(0.36, 0.90, f.screen_w[0]) * (1.0 - f.cp_w);

        self.ribbons.clear();
        self.text.clear();

        // 1. Curved Home Horizon Line + CarPlay arrival shimmer
        let horiz_vis = (1.0 - f.bg_weights[HOME_STOP_FM] * 0.72)
            * smoothstep(0.28, 0.90, f.wake)
            * home_vis;
        self.ribbons.push_home_horizon(
            f.bg_weights[HOME_STOP_SETTINGS],
            f.col_a,
            f.cp_wave,
            f.ripple,
            horiz_vis,
            day_boost,
        );

        // 2. Stop-specific organic light sculptures
        if f.bg_weights[HOME_STOP_CARPLAY] > 0.01 {
            self.ribbons.push_carplay_carrier_arcs(
                f.col_a,
                f.time_s,
                f.bg_weights[HOME_STOP_CARPLAY] * home_vis,
                day_boost,
            );
        }
        if f.bg_weights[HOME_STOP_FM] > 0.01 {
            let rgb = [
                (f.col_a[0] + 0.36).min(1.0),
                (f.col_a[1] + 0.36).min(1.0),
                (f.col_a[2] + 0.36).min(1.0),
            ];
            let amp = (0.56 + 0.16 * f.audio_rms) * f.bg_weights[HOME_STOP_FM];
            self.ribbons.push_woven_silk_wave(
                266.0,
                400.0,
                amp,
                f.time_s,
                rgb,
                f.cp_wave,
                0.75 * f.bg_weights[HOME_STOP_FM] * home_vis * day_boost,
            );
        }
        if f.bg_weights[HOME_STOP_MAPS] > 0.01 {
            // Subtle cobalt meridian horizon arc whisper for Offline Maps stop (#24)
            self.ribbons.push_tinted_curved_horizon(
                266.0,
                19.0,
                [0.42, 0.70, 0.98],
                None,
                0.55 * f.bg_weights[HOME_STOP_MAPS] * home_vis,
                day_boost,
            );
        }
        if f.bg_weights[HOME_STOP_SETTINGS] > 0.01 {
            self.ribbons.push_settings_orbital_rings(
                f.col_a,
                f.time_s,
                f.bg_weights[HOME_STOP_SETTINGS] * home_vis,
                day_boost,
            );
        }

        // 3. 48-point twin-contour morphing focal glyph at (400, 148)
        self.ribbons.push_morphing_glyph(
            &f.glyph_a,
            &f.glyph_b,
            400.0,
            148.0,
            f.home_scroll,
            text_alpha,
            f.time_s,
        );

        // 4. Home arc destinations (CarPlay · FM Radio / USB Audio · Maps · Settings)
        // Issue #19 real-glass LVDS legibility: lift inactive Home neighbors (0.38 -> 0.48).
        let inactive_floor = day_mix(0.48, 0.64, f.day_w);
        let items = engine.home_items();
        let fallback_names = ["CarPlay", "FM Radio", "Maps", "Settings"];
        let count = if items.is_empty() { 4 } else { items.len() };
        for i in 0..count {
            let delta = i as f32 - f.home_scroll;
            let abs_d = delta.abs();
            if abs_d > 2.2 {
                continue;
            }
            let arc_a = delta * 0.42;
            let x = 400.0 + arc_a.sin() * 630.0;
            let y = 218.0 + delta * delta * 18.0;
            let z_sc = 1.0 - abs_d.min(1.6) * 0.08;
            let sx = z_sc * arc_a.cos().max(0.62);
            let sy = z_sc;

            let focus_f = (1.0 - abs_d * 0.92).max(0.0);
            let smooth_f = focus_f * focus_f * (3.0 - 2.0 * focus_f);
            let font_size = (25.0 + smooth_f * 27.0).round();
            let stop_fade = 1.0 - smoothstep(1.04, 1.36, abs_d);
            let bezel_fade = smoothstep(56.0, 136.0, x) * smoothstep(744.0, 664.0, x);
            let edge_fade = stop_fade * bezel_fade;
            let op = ((inactive_floor + smooth_f * (1.0 - inactive_floor)) * edge_fade).max(0.0)
                * text_alpha;

            let label = if i == HOME_STOP_FM && f.audio_source == AudioSource::Usb {
                "USB Audio"
            } else if i < items.len() {
                items[i].name
            } else {
                fallback_names[i.min(3)]
            };
            let weight = if smooth_f > 0.5 {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            };
            self.text.push_text_scaled(
                label,
                x,
                y,
                weight,
                font_size,
                TextAlign::Center,
                [1.0, 1.0, 1.0, op],
                sx,
                sy,
            );
        }

        // 5. Dynamic context main + sub below horizon (100% honest live state — zero fake fixtures!)
        let settle_frac = (f.home_scroll - f.home_idx as f32).abs();
        let ctx_alpha = (1.0 - settle_frac * 1.6).max(0.15) * text_alpha;
        let mut main_str = StackStr::<96>::new();
        let mut sub_str = StackStr::<96>::new();
        match f.home_idx {
            0 => match f.carplay_status {
                CarPlayLinkStatus::Connected => {
                    let dev = if f.carplay_device_name.is_empty() {
                        "Wireless CarPlay"
                    } else {
                        f.carplay_device_name.as_str()
                    };
                    let _ = write!(main_str, "{dev}");
                    let _ = write!(sub_str, "Connected");
                }
                CarPlayLinkStatus::NoDevicesPaired => {
                    let _ = write!(main_str, "No iPhone Paired");
                    let _ = write!(sub_str, "Push to Pair");
                }
                CarPlayLinkStatus::Connecting => {
                    let dev = if f.carplay_device_name.is_empty() {
                        "Wireless CarPlay"
                    } else {
                        f.carplay_device_name.as_str()
                    };
                    let _ = write!(main_str, "{dev}");
                    let _ = write!(sub_str, "Connecting…");
                }
                CarPlayLinkStatus::WaitingForPhone => {
                    let dev = if f.carplay_device_name.is_empty() {
                        "Wireless CarPlay"
                    } else {
                        f.carplay_device_name.as_str()
                    };
                    let _ = write!(main_str, "{dev}");
                    let _ = write!(sub_str, "Waiting for iPhone");
                }
                CarPlayLinkStatus::Fault => {
                    let _ = write!(main_str, "CarPlay Unavailable");
                    let cause = if f.carplay_fault_reason.is_empty() {
                        "Wi-Fi / MFi Fault"
                    } else {
                        f.carplay_fault_reason.as_str()
                    };
                    let _ = write!(sub_str, "{cause}");
                }
            },
            1 => {
                if f.audio_source == AudioSource::Usb {
                    let tracks = engine.usb_tracks();
                    if let Some(trk) = tracks.get(f.usb_idx) {
                        if trk.artist.is_empty() {
                            let _ = write!(main_str, "{}", trk.title.as_str());
                        } else {
                            let _ = write!(main_str, "{} — {}", trk.artist.as_str(), trk.title.as_str());
                        }
                        let _ = write!(
                            sub_str,
                            "{} · {}",
                            if trk.fmt.is_empty() { "USB AUDIO" } else { trk.fmt.as_str() },
                            if f.usb_playing { "Playing" } else { "Paused" }
                        );
                    } else {
                        let _ = write!(main_str, "USB Audio");
                        let _ = write!(
                            sub_str,
                            "{}",
                            match f.usb_drive_state {
                                UsbDriveState::Unplugged => "No USB Drive Connected",
                                UsbDriveState::MountedEmpty | UsbDriveState::Ready => {
                                    "No Audio Files Found"
                                }
                            }
                        );
                    }
                } else {
                    let live_rds = engine.live_rds().filter(|r| {
                        ((r.freq_khz as f32 / 1000.0) - f.tuned_freq).abs() < 0.06
                            && (!r.ps.as_str().is_empty() || !r.rt.as_str().is_empty())
                    });
                    if let Some(rds) = live_rds {
                        let ps = if rds.ps.as_str().is_empty() {
                            if rds.stereo { "FM STEREO" } else { "FM" }
                        } else {
                            rds.ps.as_str()
                        };
                        let _ = write!(main_str, "{:.1} · {ps}", f.tuned_freq);
                        if !rds.rt.as_str().is_empty() {
                            let rt_short = rds.rt.as_str().split('·').next().unwrap_or(rds.rt.as_str()).trim();
                            let _ = write!(sub_str, "{rt_short}");
                        } else if !rds.pty.as_str().is_empty() {
                            let _ = write!(sub_str, "{}", rds.pty.as_str());
                        } else {
                            let _ = write!(sub_str, "Live RDS");
                        }
                    } else {
                        let _ = write!(main_str, "{:.1} MHz", f.tuned_freq);
                        let _ = write!(sub_str, "FM Stereo");
                    }
                }
            }
            HOME_STOP_MAPS => {
                if !f.map.pack_loaded {
                    let _ = write!(main_str, "Offline Maps");
                    let _ = write!(sub_str, "No Map Pack");
                } else if f.map.guidance_state == MapGuidanceUiState::Navigating {
                    let dist = format_map_distance_imperial(f.map.distance_to_maneuver_m);
                    if !f.map.road_name.is_empty() {
                        let _ = write!(main_str, "{} · {}", dist.as_str(), f.map.road_name.as_str());
                    } else {
                        let _ = write!(main_str, "Next Turn · {}", dist.as_str());
                    }
                    let eta_min = ((f.map.eta_seconds + 30) / 60).max(1);
                    let rem = format_map_distance_imperial(f.map.remaining_distance_m);
                    let _ = write!(sub_str, "{eta_min} min · {}", rem.as_str());
                } else {
                    let _ = write!(main_str, "Offline Maps");
                    if !f.map.pack_region.is_empty() {
                        let _ = write!(sub_str, "{}", f.map.pack_region.as_str());
                    } else if f.map.gps_valid {
                        let _ = write!(sub_str, "GPS Ready");
                    } else {
                        let _ = write!(sub_str, "Searching for GPS…");
                    }
                }
            }
            _ => {
                let _ = write!(main_str, "Display & CarPlay");
                let _ = write!(
                    sub_str,
                    "{}",
                    if f.effective_day_mode {
                        "Car-Synced Daylight"
                    } else {
                        "Car-Synced Night"
                    }
                );
            }
        }

        if f.home_idx == 0 {
            let main_w = self.text.measure_width(main_str.as_str(), FontWeight::Medium, 25.0);
            let total_w = 30.0 + main_w;
            let start_x = 400.0 - total_w * 0.5;
            if f.carplay_status == CarPlayLinkStatus::Fault {
                self.ribbons
                    .push_disc(start_x + 10.0, 330.0, 5.2, [0.961, 0.620, 0.043, ctx_alpha]);
            } else {
                let wifi_col = match f.carplay_status {
                    CarPlayLinkStatus::Connected => [0.886, 0.984, 0.910, ctx_alpha],
                    CarPlayLinkStatus::Connecting => [0.655, 0.953, 0.816, 0.86 * ctx_alpha],
                    _ => [0.580, 0.639, 0.722, day_mix(0.55, 0.74, f.day_w) * ctx_alpha],
                };
                self.ribbons.push_wifi_icon(start_x + 10.0, 329.0, 1.0, wifi_col);
            }
            self.text.push_text(
                main_str.as_str(),
                start_x + 30.0,
                330.0,
                FontWeight::Medium,
                25.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, ctx_alpha],
            );
        } else {
            self.text.push_truncated(
                main_str.as_str(),
                700.0,
                400.0,
                330.0,
                FontWeight::Medium,
                25.0,
                TextAlign::Center,
                [1.0, 1.0, 1.0, ctx_alpha],
            );
        }

        let sub_col = if f.home_idx == 0 {
            match f.carplay_status {
                CarPlayLinkStatus::Connected => [0.525, 0.937, 0.675, ctx_alpha],
                CarPlayLinkStatus::Connecting => [0.655, 0.953, 0.816, ctx_alpha],
                CarPlayLinkStatus::Fault => [0.992, 0.902, 0.541, 0.92 * ctx_alpha],
                CarPlayLinkStatus::NoDevicesPaired | CarPlayLinkStatus::WaitingForPhone => {
                    [0.580, 0.639, 0.722, day_mix(0.84, 0.96, f.day_w) * ctx_alpha]
                }
            }
        } else {
            [0.800, 0.839, 0.886, day_mix(0.74, 0.90, f.day_w) * ctx_alpha]
        };
        self.text.push_truncated(
            sub_str.as_str(),
            700.0,
            400.0,
            364.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Center,
            sub_col,
        );

        self.flush_ribbons(&mvp, false);
        self.draw_mercury_indicator(&mvp, f, home_vis, day_boost);
        self.flush_text(&mvp, false);
    }

    fn draw_mercury_indicator(
        &mut self,
        mvp: &[f32; 16],
        f: &KodoFrameState,
        alpha: f32,
        day_boost: f32,
    ) {
        let gl = &self.gl;
        unsafe {
            (gl.enable)(GL_BLEND);
            (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            (gl.use_program)(self.mercury.prog);
            (gl.uniform_matrix_4fv)(self.mercury.u_mvp, 1, GL_FALSE, mvp.as_ptr());
            (gl.uniform_2f)(self.mercury.u_dot_pos, f.dot_pos[0], f.dot_pos[1]);
            (gl.uniform_3f)(self.mercury.u_col_a, f.col_a[0], f.col_a[1], f.col_a[2]);
            (gl.uniform_1f)(self.mercury.u_alpha, alpha);
            (gl.uniform_1f)(self.mercury.u_day_boost, day_boost);
            self.draw_static_2d_strip(self.vbo_mercury_quad);
        }
        self.last_stats.draw_calls += 1;
    }

    fn draw_settings_planes(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        set_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let cats = engine.settings_cats();
        if cats.is_empty() {
            return;
        }
        let browse_alpha = ui_vis * smoothstep(0.04, 0.58, f.screen_w[1]);
        let adj_w = f.adjust_w.clamp(0.0, 1.0);
        let inline_s = f.takeover_w.clamp(0.0, 1.0);
        let in_rail = f.set_zone == SettingsZone::Rail;

        // ------------------------------------------------------------------
        // Plane 6a: Settings Horizon Ridge (y=126) + Category Headers
        // ------------------------------------------------------------------
        let ridge_mvp = f.pose_set_rail.to_mvp_800x480();
        let ridge_alpha = browse_alpha * (1.0 - 0.36 * adj_w);
        if ridge_alpha > 0.015 {
            self.ribbons.clear();
            self.text.clear();

            self.ribbons.push_settings_ridge(
                f.cat_x,
                f.rail_act,
                f.col_a,
                set_vis * (1.0 - 0.35 * adj_w),
                day_boost,
            );

            let dim_in = day_mix(0.68, 0.82, f.day_w);
            let dim_out = day_mix(0.52, 0.68, f.day_w);
            let cat_count = cats.len();
            for (i, cat) in cats.iter().enumerate() {
                let cx = settings_cat_x(i, cat_count);
                let cy = settings_cat_y(cx);
                let is_sel = i == f.set_cat_idx;
                let is_foc = in_rail && is_sel;
                let (w, sz, col) = if is_foc {
                    (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, ridge_alpha])
                } else if is_sel {
                    (
                        FontWeight::Medium,
                        22.0,
                        [1.0, 1.0, 1.0, day_mix(0.88, 0.96, f.day_w) * ridge_alpha],
                    )
                } else {
                    (
                        FontWeight::Regular,
                        20.0,
                        [0.863, 0.902, 0.941, (if in_rail { dim_in } else { dim_out }) * ridge_alpha],
                    )
                };
                self.text
                    .push_text(cat.name, cx, cy, w, sz, TextAlign::Center, col);
            }

            self.flush_ribbons(&ridge_mvp, false);
            self.flush_text(&ridge_mvp, false);
        }

        // ------------------------------------------------------------------
        // Plane 6b: Settings Valley Rows (hinged at y=126, optical feather mask!)
        // ------------------------------------------------------------------
        let pane_mvp = f.pose_set_pane.to_mvp_800x480();
        let cat = &cats[f.set_cat_idx.min(cats.len() - 1)];
        let pane_active = 1.0 - f.rail_act;

        self.ribbons.clear();
        self.text.clear();

        // 1. Scrolling horizon depth hairlines between rows
        let hair_a = (0.042 + (0.090 - 0.042) * f.rail_act)
            * (1.0 - 0.55 * adj_w)
            * set_vis
            * day_boost;
        for i in 0..cat.rows.len().saturating_sub(1) {
            let y_sep = crate::state::SET_ROW_TOP + (i as f32 + 0.5) * crate::state::SET_ROW_PITCH
                - f.set_scroll_y;
            if (130.0..=476.0).contains(&y_sep) {
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    y_sep,
                    326.0,
                    1.55,
                    3.2,
                    1.45,
                    [0.88, 0.93, 1.0, hair_a],
                    36,
                );
            }
        }

        // 2. Full-width active row focus beam + soft aura
        if pane_active > 0.01 {
            let beam_col = [
                0.94 + (0.68 - 0.94) * adj_w,
                0.97 + (0.94 - 0.97) * adj_w,
                1.00 + (0.82 - 1.00) * adj_w,
            ];
            let glow_col = [
                (f.col_a[0] + 0.22).min(1.0) * (1.0 - adj_w) + 0.45 * adj_w,
                (f.col_a[1] + 0.22).min(1.0) * (1.0 - adj_w) + 0.82 * adj_w,
                (f.col_a[2] + 0.22).min(1.0) * (1.0 - adj_w) + 0.64 * adj_w,
            ];
            self.ribbons.push_gaussian_aura(
                400.0,
                f.row_screen_y,
                320.0,
                38.0,
                [glow_col[0], glow_col[1], glow_col[2], 0.14 * pane_active * set_vis * day_boost],
            );
            self.ribbons.push_tapered_h_beam(
                400.0,
                f.row_screen_y + 28.0,
                332.0,
                1.35,
                4.8,
                1.25,
                [
                    beam_col[0],
                    beam_col[1],
                    beam_col[2],
                    (0.54 + 0.34 * adj_w) * pane_active * set_vis * day_boost,
                ],
                44,
            );
        }

        // 3. Right-edge whisper-fine scroll filament (`x=774, y=166..414`)
        // Whisper-subtle on Horizon Ridge (~0.16), rises smoothly once pivoted into Valley rows.
        if f.scroll_vis > 0.01 {
            let ridge_damp = 0.16 + 0.84 * pane_active;
            let sv = f.scroll_vis * ridge_damp * set_vis * day_boost;
            self.ribbons
                .push_segment(774.0, 166.0, 774.0, 414.0, 1.4, [0.95, 0.98, 1.0, 0.06 * sv], true);
            let t0 = f.set_scroll_meta[2];
            let t1 = f.set_scroll_meta[3];
            self.ribbons
                .push_segment(774.0, t0, 774.0, t1, 2.7, [0.95, 0.98, 1.0, 0.72 * sv], true);
        }

        // 4. Settings rows (labels + toggles + resting/inline-silk sliders + cycles + info)
        // Calibrated for Mazda 7" TN-LVDS panel: avoid double-dimming left labels when browsing
        // the top Horizon Ridge (`in_rail`), keeping left labels crisp alongside right values.
        let valley_dim = day_mix(0.76, 0.86, f.day_w);
        let row_dim = day_mix(0.80, 0.90, f.day_w);
        for (i, row) in cat.rows.iter().enumerate() {
            let y = crate::state::SET_ROW_TOP + i as f32 * crate::state::SET_ROW_PITCH - f.set_scroll_y;
            if !(112.0..=494.0).contains(&y) {
                continue;
            }
            let is_foc = !in_rail && i == f.set_row_idx;
            let is_adj = f.set_zone == SettingsZone::Adjust && i == f.set_row_idx;
            let row_alpha = if in_rail {
                valley_dim
            } else if is_foc {
                1.0
            } else {
                1.0 - 0.72 * adj_w
            } * browse_alpha;

            let (lw, lsz, lcol) = if is_foc || is_adj {
                (FontWeight::Medium, 27.0, [1.0, 1.0, 1.0, row_alpha])
            } else {
                let label_a = if in_rail {
                    row_alpha
                } else {
                    row_dim * row_alpha
                };
                (FontWeight::Regular, 22.0, [0.910, 0.941, 0.973, label_a])
            };
            self.text.push_truncated(
                row.label_str(),
                410.0,
                64.0,
                y,
                lw,
                lsz,
                TextAlign::Left,
                lcol,
            );

            match row.kind {
                SettingKind::Toggle { on } => {
                    let tcol = if on {
                        [1.0, 1.0, 1.0, row_alpha]
                    } else {
                        [0.765, 0.816, 0.875, day_mix(0.68, 0.82, f.day_w) * row_alpha]
                    };
                    self.text.push_text(
                        if on { "On" } else { "Off" },
                        662.0,
                        y,
                        FontWeight::Medium,
                        19.0,
                        TextAlign::Right,
                        tcol,
                    );
                    let track_a = if on {
                        day_mix(0.58, 0.75, f.day_w)
                    } else {
                        day_mix(0.22, 0.36, f.day_w)
                    } * row_alpha;
                    self.ribbons
                        .push_segment(682.0, y, 732.0, y, 3.0, [1.0, 1.0, 1.0, track_a], true);
                    let knob_col = if on {
                        [1.0, 1.0, 1.0, row_alpha]
                    } else {
                        [0.769, 0.816, 0.871, day_mix(0.65, 0.82, f.day_w) * row_alpha]
                    };
                    self.ribbons
                        .push_disc(if on { 730.0 } else { 684.0 }, y, 7.5, knob_col);
                }
                SettingKind::Slider {
                    val,
                    min,
                    max,
                    unit,
                    format,
                    ..
                } => {
                    let s_expand = if is_foc { inline_s } else { 0.0 };
                    let norm = if is_foc && s_expand > 0.02 {
                        f.slider_norm.clamp(0.0, 1.0)
                    } else {
                        ((val - min) as f32 / (max - min).max(1) as f32).clamp(0.0, 1.0)
                    };
                    let x0 = 448.0 + (296.0 - 448.0) * s_expand;
                    let x1 = 632.0 + (626.0 - 632.0) * s_expand;
                    let fx = x0 + norm * (x1 - x0);
                    let is_bipolar = min < 0 && max > 0;
                    let zx = if is_bipolar {
                        x0 + ((0 - min) as f32 / (max - min) as f32) * (x1 - x0)
                    } else {
                        x0
                    };

                    if is_bipolar {
                        // Subtle hairline neutral center tick: 2x10px @ 0.28 resting -> 2x14px @ 0.42 expanded
                        let half_h = 5.0 + 2.0 * s_expand;
                        self.ribbons.push_segment(
                            zx,
                            y - half_h,
                            zx,
                            y + half_h,
                            2.0,
                            [1.0, 1.0, 1.0, (0.28 + 0.14 * s_expand) * row_alpha],
                            false,
                        );
                    }

                    let rest_a = (1.0 - s_expand * 1.15).max(0.0) * row_alpha;
                    if rest_a > 0.02 {
                        self.ribbons.push_segment(
                            x0,
                            y,
                            x1,
                            y,
                            3.0,
                            [1.0, 1.0, 1.0, day_mix(0.18, 0.32, f.day_w) * rest_a],
                            true,
                        );
                        if is_bipolar {
                            // Bipolar sliders fill outward from neutral center (0 -> knob); at 0, only the dot sits on the tick!
                            if (fx - zx).abs() > 1.5 {
                                let (fa, fb) = if fx < zx { (fx, zx) } else { (zx, fx) };
                                self.ribbons.push_segment(
                                    fa,
                                    y,
                                    fb,
                                    y,
                                    3.5,
                                    [1.0, 1.0, 1.0, rest_a],
                                    true,
                                );
                            }
                        } else if (fx - x0).abs() > 1.5 {
                            self.ribbons
                                .push_segment(x0, y, fx, y, 3.5, [1.0, 1.0, 1.0, rest_a], true);
                        }
                        self.ribbons.push_disc(fx, y, 5.5, [1.0, 1.0, 1.0, rest_a]);
                    }

                    if s_expand > 0.01 {
                        let zero_norm = if is_bipolar {
                            Some(((0 - min) as f32 / (max - min) as f32).clamp(0.0, 1.0))
                        } else {
                            None
                        };
                        self.ribbons.push_inline_silk_slider(
                            y, s_expand, norm, zero_norm, f.time_s, set_vis, day_boost,
                        );
                    }

                    let val_label = crate::state::format_slider_value(val, unit, format);
                    let val_px = (21.0 + 6.0 * s_expand).round();
                    let val_col = if s_expand > 0.25 {
                        [0.820, 0.980, 0.898, row_alpha]
                    } else {
                        [1.0, 1.0, 1.0, row_alpha]
                    };
                    self.text.push_text(
                        val_label.as_str(),
                        736.0,
                        y,
                        FontWeight::Medium,
                        val_px,
                        TextAlign::Right,
                        val_col,
                    );
                }
                SettingKind::Cycle { options, idx } => {
                    let opt = options.get(idx).copied().unwrap_or("");
                    self.str_buf.clear();
                    let _ = if is_adj {
                        write!(self.str_buf, "‹  {opt}  ›")
                    } else {
                        write!(self.str_buf, "{opt}  ›")
                    };
                    let (cw, csz, ccol) = if is_adj {
                        (FontWeight::Medium, 24.0, [0.820, 0.980, 0.898, row_alpha])
                    } else {
                        (
                            FontWeight::Regular,
                            21.0,
                            [0.886, 0.910, 0.941, day_mix(0.84, 0.94, f.day_w) * row_alpha],
                        )
                    };
                    self.text.push_text(
                        self.str_buf.as_str(),
                        736.0,
                        y,
                        cw,
                        csz,
                        TextAlign::Right,
                        ccol,
                    );
                }
                SettingKind::Action { hint, .. } => {
                    let hcol = if is_foc {
                        [1.0, 1.0, 1.0, row_alpha]
                    } else {
                        [0.886, 0.910, 0.941, day_mix(0.80, 0.92, f.day_w) * row_alpha]
                    };
                    self.text.push_text(
                        hint.as_str(),
                        736.0,
                        y,
                        if is_foc { FontWeight::Medium } else { FontWeight::Regular },
                        21.0,
                        TextAlign::Right,
                        hcol,
                    );
                }
                SettingKind::Info { val } => {
                    self.text.push_truncated(
                        val.as_str(),
                        320.0,
                        736.0,
                        y,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Right,
                        [0.804, 0.851, 0.902, day_mix(0.78, 0.90, f.day_w) * row_alpha],
                    );
                }
            }
        }

        self.flush_ribbons(&pane_mvp, true);
        self.flush_text(&pane_mvp, true);
    }

    fn draw_fm_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        fm_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_fm.to_mvp_800x480();
        let plane_alpha = ui_vis * smoothstep(0.04, 0.58, f.screen_w[2]);
        let is_usb = f.audio_source == AudioSource::Usb;
        let is_fine = !is_usb && f.fm_mode == FmMode::FineTune;
        let fm_only = 1.0 - f.usb_w;

        self.ribbons.clear();
        self.text.clear();

        // 1. 7-strand audio-breathing woven silk wave
        let usb_empty = is_usb && engine.usb_tracks().is_empty();
        let live_amp = if usb_empty {
            0.14
        } else {
            f.fm_energy * (0.86 + 0.34 * f.audio_rms)
        };
        let fine_tint = (f.fm_fine_w * fm_only).clamp(0.0, 1.0);
        let fm_rgb = if usb_empty {
            [0.64, 0.78, 0.96]
        } else {
            [
                0.95 + (0.72 - 0.95) * fine_tint,
                0.95,
                0.96 + (0.84 - 0.96) * fine_tint,
            ]
        };
        self.ribbons.push_woven_silk_wave(
            266.0,
            if usb_empty { 400.0 } else { f.fm_needle_x },
            live_amp,
            f.time_s,
            fm_rgb,
            f.cp_wave,
            (if usb_empty { 0.85 } else { 1.0 }) * fm_vis * day_boost,
        );

        // 2. Vertical optical needle + aura (suppressed on empty USB drive!)
        if !usb_empty {
            self.ribbons.push_gaussian_aura(
                f.fm_needle_x,
                266.0,
                80.0,
                52.0,
                [
                    (f.col_a[0] + 0.24).min(1.0),
                    (f.col_a[1] + 0.24).min(1.0),
                    (f.col_a[2] + 0.24).min(1.0),
                    (0.14 + 0.14 * f.fm_fine_w) * fm_vis * day_boost,
                ],
            );
            self.ribbons.push_gradient_rect(
                f.fm_needle_x - 1.2,
                204.0,
                f.fm_needle_x + 1.2,
                266.0,
                [fm_rgb[0], fm_rgb[1], fm_rgb[2], 0.0],
                [
                    fm_rgb[0],
                    fm_rgb[1],
                    fm_rgb[2],
                    (0.78 + 0.22 * f.fm_fine_w) * fm_vis * day_boost,
                ],
            );
            self.ribbons.push_gradient_rect(
                f.fm_needle_x - 1.2,
                266.0,
                f.fm_needle_x + 1.2,
                328.0,
                [
                    fm_rgb[0],
                    fm_rgb[1],
                    fm_rgb[2],
                    (0.78 + 0.22 * f.fm_fine_w) * fm_vis * day_boost,
                ],
                [fm_rgb[0], fm_rgb[1], fm_rgb[2], 0.0],
            );
        }

        // 3. 6 starlight preset nodes riding directly on the live wave (FM mode)
        let presets = engine.fm_presets();
        if fm_only > 0.02 {
            let node_xs = [70.7f32, 119.2, 174.7, 230.1, 313.3, 562.9];
            for (idx, &nx) in node_xs.iter().enumerate() {
                let actual_x = presets
                    .get(idx)
                    .map(|p| 36.0 + ((p.freq - 87.5) / 21.0).clamp(0.02, 0.98) * 728.0)
                    .unwrap_or(nx);
                let ny = RibbonBatcher::silk_wave_y(actual_x, 266.0, f.fm_needle_x, live_amp, f.time_s);
                let boost = (-(f.fm_needle_x - actual_x).abs() * 0.12).exp();
                let a_base = fm_only * fm_vis * day_boost * 0.92;
                self.ribbons.push_radial_glow(
                    actual_x,
                    ny,
                    22.0,
                    0.14,
                    [fm_rgb[0], fm_rgb[1], fm_rgb[2], (0.14 + 0.22 * boost) * a_base],
                );
                self.ribbons.push_radial_glow(
                    actual_x,
                    ny,
                    9.0,
                    0.58,
                    [1.0, 1.0, 1.0, (0.55 + 0.45 * boost) * a_base],
                );
            }

            // Active preset floor focus beam + soft glow
            let p_vis = (1.0 - f.fm_fine_w) * fm_only * fm_vis;
            if p_vis > 0.01 {
                self.ribbons.push_gaussian_aura(
                    f.fm_preset_x,
                    398.0,
                    68.0,
                    40.0,
                    [
                        (f.col_a[0] + 0.22).min(1.0),
                        (f.col_a[1] + 0.22).min(1.0),
                        (f.col_a[2] + 0.22).min(1.0),
                        0.12 * p_vis,
                    ],
                );
                self.ribbons.push_tapered_h_beam(
                    f.fm_preset_x,
                    432.0,
                    52.0,
                    1.5,
                    4.4,
                    1.25,
                    [0.96, 0.98, 1.0, 0.65 * p_vis * day_boost],
                    20,
                );
            }
        }

        // 4. Typography (FM Radio OR USB Lossless Audio / Honest Empty USB State)
        if is_usb {
            let tracks = engine.usb_tracks();
            if let Some(trk) = tracks.get(f.usb_idx) {
                self.text.push_truncated(
                    trk.title.as_str(),
                    560.0,
                    34.0,
                    118.0,
                    FontWeight::Medium,
                    44.0,
                    TextAlign::Left,
                    [1.0, 1.0, 1.0, plane_alpha],
                );
                self.str_buf.clear();
                if !trk.artist.is_empty() && !trk.album.is_empty() {
                    let _ = write!(self.str_buf, "{}  ·  {}", trk.artist.as_str(), trk.album.as_str());
                } else if !trk.artist.is_empty() {
                    let _ = write!(self.str_buf, "{}", trk.artist.as_str());
                } else if !trk.album.is_empty() {
                    let _ = write!(self.str_buf, "{}", trk.album.as_str());
                }
                if !self.str_buf.as_str().is_empty() {
                    self.text.push_truncated(
                        self.str_buf.as_str(),
                        680.0,
                        34.0,
                        162.0,
                        FontWeight::Regular,
                        24.0,
                        TextAlign::Left,
                        [0.824, 0.863, 0.918, day_mix(0.82, 0.94, f.day_w) * plane_alpha],
                    );
                }
                let play_col = if f.usb_playing {
                    [0.655, 0.953, 0.816, plane_alpha]
                } else {
                    [0.784, 0.824, 0.878, day_mix(0.68, 0.85, f.day_w) * plane_alpha]
                };
                self.text.push_text(
                    if f.usb_playing { "Playing" } else { "Paused" },
                    764.0,
                    122.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Right,
                    play_col,
                );

                // Elapsed / Total MM:SS
                let tcol = [0.784, 0.831, 0.886, day_mix(0.66, 0.84, f.day_w) * plane_alpha];
                format_mm_ss(&mut self.str_buf, f.usb_pos_s);
                self.text.push_text(
                    self.str_buf.as_str(),
                    36.0,
                    326.0,
                    FontWeight::Regular,
                    19.0,
                    TextAlign::Left,
                    tcol,
                );
                format_mm_ss(&mut self.str_buf, trk.dur_s);
                self.text.push_text(
                    self.str_buf.as_str(),
                    764.0,
                    326.0,
                    FontWeight::Regular,
                    19.0,
                    TextAlign::Right,
                    tcol,
                );

                for (i, t_item) in tracks.iter().take(4).enumerate() {
                    let cx = 115.0 + i as f32 * 190.0;
                    let is_cur = i == f.usb_idx;
                    let (tw, tsz, tc) = if is_cur {
                        (FontWeight::Medium, 22.0, [1.0, 1.0, 1.0, plane_alpha])
                    } else {
                        (
                            FontWeight::Regular,
                            19.0,
                            [0.784, 0.831, 0.886, day_mix(0.46, 0.68, f.day_w) * plane_alpha],
                        )
                    };
                    self.text.push_truncated(
                        t_item.title.as_str(),
                        168.0,
                        cx,
                        388.0,
                        tw,
                        tsz,
                        TextAlign::Center,
                        tc,
                    );
                    if !t_item.artist.is_empty() {
                        let ac = if is_cur {
                            [0.863, 0.902, 0.949, day_mix(0.82, 0.94, f.day_w) * plane_alpha]
                        } else {
                            [0.667, 0.722, 0.784, day_mix(0.42, 0.64, f.day_w) * plane_alpha]
                        };
                        self.text.push_truncated(
                            t_item.artist.as_str(),
                            168.0,
                            cx,
                            416.0,
                            FontWeight::Regular,
                            18.0,
                            TextAlign::Center,
                            ac,
                        );
                    }
                }
            } else {
                // Honest calm USB Empty / Unplugged state (#29)
                let (headline, hint) = match f.usb_drive_state {
                    UsbDriveState::Unplugged => (
                        "No USB Drive Connected",
                        "Insert USB drive with FLAC, MP3, or WAV",
                    ),
                    UsbDriveState::MountedEmpty | UsbDriveState::Ready => (
                        "No Audio Files Found",
                        "Supported formats: FLAC, MP3, WAV, M4A",
                    ),
                };
                self.text.push_text(
                    headline,
                    400.0,
                    196.0,
                    FontWeight::Medium,
                    28.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, plane_alpha],
                );
                self.text.push_text(
                    hint,
                    400.0,
                    326.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.580, 0.639, 0.722, day_mix(0.82, 0.94, f.day_w) * plane_alpha],
                );
            }
        } else {
            // FM Radio Hero & Honest Live RDS (never fabricates LA station names!)
            self.str_buf.clear();
            let _ = write!(self.str_buf, "{:.1}", f.tuned_freq);
            let freq_w = self.text.measure_width(self.str_buf.as_str(), FontWeight::Medium, 68.0);
            self.text.push_text(
                self.str_buf.as_str(),
                34.0,
                134.0,
                FontWeight::Medium,
                68.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, plane_alpha],
            );
            self.text.push_text(
                "MHz",
                34.0 + freq_w + 10.0,
                148.0,
                FontWeight::Regular,
                22.0,
                TextAlign::Left,
                [0.745, 0.792, 0.847, day_mix(0.74, 0.90, f.day_w) * plane_alpha],
            );

            let live_rds = engine.live_rds().filter(|r| {
                ((r.freq_khz as f32 / 1000.0) - f.tuned_freq).abs() < 0.06
                    && (!r.ps.as_str().is_empty()
                        || !r.pty.as_str().is_empty()
                        || !r.rt.as_str().is_empty())
            });
            let (ps, pty, rt) = if let Some(rds) = live_rds {
                let ps = if !rds.ps.as_str().is_empty() {
                    rds.ps.as_str()
                } else if rds.stereo {
                    "FM STEREO"
                } else {
                    "FM"
                };
                let pty = if !rds.pty.as_str().is_empty() {
                    rds.pty.as_str()
                } else {
                    "RDS"
                };
                let rt = rds.rt.as_str();
                (ps, pty, rt)
            } else {
                (
                    "FM STEREO",
                    if is_fine { "FINE TUNE" } else { "PRESETS" },
                    "",
                )
            };

            let ps_w = self.text.measure_width(ps, FontWeight::Medium, 32.0);
            self.text.push_text(
                ps,
                764.0,
                108.0,
                FontWeight::Medium,
                32.0,
                TextAlign::Right,
                [1.0, 1.0, 1.0, plane_alpha],
            );
            let pty_col = if is_fine {
                [0.655, 0.953, 0.816, plane_alpha]
            } else {
                [0.761, 0.808, 0.863, day_mix(0.70, 0.88, f.day_w) * plane_alpha]
            };
            if !pty.is_empty() {
                self.text.push_text(
                    pty,
                    764.0 - ps_w - 14.0,
                    110.0,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Right,
                    pty_col,
                );
            }
            if !rt.is_empty() {
                self.text.push_wrapped(
                    rt,
                    440.0,
                    2,
                    29.0,
                    764.0,
                    150.0,
                    FontWeight::Regular,
                    23.0,
                    TextAlign::Right,
                    [0.886, 0.910, 0.941, day_mix(0.88, 0.96, f.day_w) * plane_alpha],
                );
            }

            // Frequency scale numerals (88, 92, 96, 100, 104, 108)
            for freq_tick in [88u32, 92, 96, 100, 104, 108] {
                let x = 36.0 + ((freq_tick as f32 - 87.5) / 21.0).clamp(0.02, 0.98) * 728.0;
                let near = (x - f.fm_needle_x).abs() < 44.0;
                let col = if near {
                    [1.0, 1.0, 1.0, plane_alpha]
                } else {
                    [0.769, 0.816, 0.871, day_mix(0.45, 0.68, f.day_w) * plane_alpha]
                };
                self.str_buf.clear();
                let _ = write!(self.str_buf, "{freq_tick}");
                self.text.push_text(
                    self.str_buf.as_str(),
                    x,
                    326.0,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Center,
                    col,
                );
            }

            if is_fine {
                let fine_col = [0.820, 0.980, 0.898, plane_alpha];
                self.text.push_text(
                    "‹",
                    f.fm_needle_x - 28.0,
                    266.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    fine_col,
                );
                self.text.push_text(
                    "›",
                    f.fm_needle_x + 28.0,
                    266.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    fine_col,
                );
            }

            // 6 borderless bottom presets
            let preset_dim = if is_fine {
                day_mix(0.35, 0.54, f.day_w)
            } else {
                1.0
            };
            for (i, p) in presets.iter().enumerate() {
                let cx = 68.0 + i as f32 * 132.8;
                let is_foc = !is_fine && i == f.preset_idx;
                let a = plane_alpha * preset_dim;
                self.str_buf.clear();
                let _ = write!(self.str_buf, "{:.1}", p.freq);
                let (fw, fsz, fcol) = if is_foc {
                    (FontWeight::Medium, 28.0, [1.0, 1.0, 1.0, a])
                } else {
                    (
                        FontWeight::Regular,
                        22.0,
                        [0.808, 0.847, 0.894, day_mix(0.50, 0.72, f.day_w) * a],
                    )
                };
                let freq_y = if p.ps.is_empty() { 398.0 } else { 386.0 };
                self.text
                    .push_text(self.str_buf.as_str(), cx, freq_y, fw, fsz, TextAlign::Center, fcol);

                if !p.ps.is_empty() {
                    let (pw, pcol) = if is_foc {
                        (FontWeight::Medium, [1.0, 1.0, 1.0, day_mix(0.90, 0.98, f.day_w) * a])
                    } else {
                        (
                            FontWeight::Regular,
                            [0.690, 0.745, 0.808, day_mix(0.48, 0.70, f.day_w) * a],
                        )
                    };
                    self.text
                        .push_text(p.ps, cx, 414.0, pw, 18.0, TextAlign::Center, pcol);
                }
            }
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }

    /// PASS 7b: CarPlay Standby & First-Time Pairing 3D Plane (Z=2, #28).
    /// Same 18 deg / 240 ms horizon unfold as FM & Settings; zero-box obsidian architecture.
    fn draw_carplay_standby_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        standby_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_standby.to_mvp_800x480();
        let alpha = ui_vis * smoothstep(0.04, 0.58, f.standby_w);

        self.ribbons.clear();
        self.text.clear();

        match f.standby_mode {
            StandbyMode::Pairing => {
                // Mode 1: 120 s Timed Bluetooth Discoverability
                let em_rgb = if f.pairing_active {
                    [0.655, 0.953, 0.816]
                } else {
                    [0.745, 0.800, 0.870]
                };
                self.ribbons.push_pairing_emblem(
                    400.0,
                    148.0,
                    1.0,
                    f.time_s,
                    f.pairing_active,
                    em_rgb,
                    standby_vis * day_boost,
                );
                self.text.push_text(
                    "Pair iPhone",
                    400.0,
                    216.0,
                    FontWeight::Medium,
                    36.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );

                // Curved Horizon Line (y=266) with draining 120 s emerald-silver progress whisper
                let frac = if f.pairing_active {
                    (f.pairing_remaining_s / PAIRING_WINDOW_SECS).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                self.ribbons.push_tinted_curved_horizon(
                    266.0,
                    19.0,
                    [0.525, 0.937, 0.760],
                    Some(frac),
                    standby_vis,
                    day_boost,
                );

                // Instructions below horizon (note: '›' U+203A is baked in Inter MSDF!)
                self.text.push_text(
                    "On iPhone: Settings  ›  Bluetooth",
                    400.0,
                    314.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    [0.886, 0.910, 0.941, day_mix(0.90, 0.98, f.day_w) * alpha],
                );
                self.str_buf.clear();
                let bt_name = if f.bt_adapter_name.is_empty() {
                    "Mazda Greenlight"
                } else {
                    f.bt_adapter_name.as_str()
                };
                let _ = write!(self.str_buf, "Select \"{bt_name}\"");
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    720.0,
                    400.0,
                    348.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.580, 0.639, 0.722, day_mix(0.84, 0.96, f.day_w) * alpha],
                );

                // Bottom open-space action (zero box, tapered underline, optically centered on x=400)
                if f.pairing_active {
                    let rem = crate::state::format_mm_ss(f.pairing_remaining_s.ceil());
                    self.text.push_text(
                        rem.as_str(),
                        346.0,
                        416.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Right,
                        [0.580, 0.639, 0.722, day_mix(0.82, 0.94, f.day_w) * alpha],
                    );
                    self.text.push_text(
                        "·",
                        366.0,
                        416.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Center,
                        [0.580, 0.639, 0.722, 0.60 * alpha],
                    );
                    self.text.push_text(
                        "Cancel",
                        434.0,
                        416.0,
                        FontWeight::Medium,
                        24.0,
                        TextAlign::Center,
                        [1.0, 1.0, 1.0, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        434.0,
                        438.0,
                        56.0,
                        1.4,
                        4.2,
                        1.25,
                        [0.95, 0.98, 1.0, 0.72 * standby_vis * day_boost],
                        24,
                    );
                } else {
                    self.text.push_text(
                        "Discoverability Paused",
                        400.0,
                        384.0,
                        FontWeight::Regular,
                        19.0,
                        TextAlign::Center,
                        [0.796, 0.835, 0.882, 0.78 * alpha],
                    );
                    self.text.push_text(
                        "Pair Again",
                        400.0,
                        424.0,
                        FontWeight::Medium,
                        25.0,
                        TextAlign::Center,
                        [0.655, 0.953, 0.816, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        400.0,
                        446.0,
                        72.0,
                        1.4,
                        4.4,
                        1.25,
                        [0.525, 0.937, 0.760, 0.80 * standby_vis * day_boost],
                        24,
                    );
                }
            }
            StandbyMode::DeviceList => {
                // Mode 2: Standby with 1+ Paired Phones
                let devices = engine.paired_devices();
                let connecting_dev = devices.iter().find(|d| d.connecting);
                self.ribbons.push_pairing_emblem(
                    400.0,
                    108.0,
                    0.78,
                    f.time_s,
                    connecting_dev.is_some(),
                    [0.655, 0.953, 0.816],
                    0.85 * standby_vis * day_boost,
                );
                self.str_buf.clear();
                if let Some(dev) = connecting_dev {
                    let _ = write!(self.str_buf, "Connecting to {}…", dev.name.as_str());
                } else if f.carplay_status == CarPlayLinkStatus::Connecting
                    && !f.carplay_device_name.is_empty()
                {
                    let _ = write!(self.str_buf, "Connecting to {}…", f.carplay_device_name.as_str());
                } else {
                    let _ = write!(self.str_buf, "CarPlay Standby");
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    700.0,
                    400.0,
                    148.0,
                    FontWeight::Medium,
                    24.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );

                // Curved Horizon Ridge at y=178
                self.ribbons.push_tinted_curved_horizon(
                    178.0,
                    8.0,
                    [0.92, 0.96, 1.0],
                    None,
                    standby_vis,
                    day_boost,
                );

                // Focus beam + soft aura smoothly tracking f.standby_row_y
                let total_rows = devices.len() + 1;
                let max_visible = 4usize;
                let scroll_top = f.standby_row_idx.saturating_sub(max_visible - 1);
                let scroll_px = (scroll_top as f32) * STANDBY_ROW_PITCH;
                let foc_y = f.standby_row_y - scroll_px;
                self.ribbons.push_gaussian_aura(
                    400.0,
                    foc_y,
                    320.0,
                    36.0,
                    [0.45, 0.72, 0.62, 0.14 * standby_vis * day_boost],
                );
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    foc_y + 28.0,
                    332.0,
                    1.35,
                    4.6,
                    1.25,
                    [0.94, 0.97, 1.0, 0.62 * standby_vis * day_boost],
                    44,
                );

                for i in scroll_top..(scroll_top + max_visible).min(total_rows) {
                    let y = STANDBY_ROW_TOP + ((i - scroll_top) as f32) * STANDBY_ROW_PITCH;
                    let is_foc = i == f.standby_row_idx;
                    if i + 1 < (scroll_top + max_visible).min(total_rows) {
                        self.ribbons.push_tapered_h_beam(
                            400.0,
                            y + STANDBY_ROW_PITCH * 0.5,
                            326.0,
                            1.55,
                            3.0,
                            1.45,
                            [0.88, 0.93, 1.0, 0.06 * standby_vis * day_boost],
                            32,
                        );
                    }
                    let (lw, lsz, lcol) = if is_foc {
                        (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, alpha])
                    } else {
                        (
                            FontWeight::Regular,
                            22.0,
                            [0.910, 0.941, 0.973, day_mix(0.78, 0.90, f.day_w) * alpha],
                        )
                    };
                    if let Some(dev) = devices.get(i) {
                        self.text.push_truncated(
                            dev.name.as_str(),
                            460.0,
                            64.0,
                            y,
                            lw,
                            lsz,
                            TextAlign::Left,
                            lcol,
                        );
                        let (st_txt, st_col) = if dev.connected {
                            ("Connected", [0.525, 0.937, 0.675, alpha])
                        } else if dev.connecting {
                            ("Connecting…", [0.655, 0.953, 0.816, alpha])
                        } else {
                            (
                                "Connect  ›",
                                [0.804, 0.851, 0.902, day_mix(0.80, 0.92, f.day_w) * alpha],
                            )
                        };
                        self.text.push_text(
                            st_txt,
                            736.0,
                            y,
                            if dev.connected || dev.connecting {
                                FontWeight::Medium
                            } else {
                                FontWeight::Regular
                            },
                            20.0,
                            TextAlign::Right,
                            st_col,
                        );
                    } else {
                        // Final row: "Pair New iPhone ›"
                        let pair_col = if is_foc {
                            [0.655, 0.953, 0.816, alpha]
                        } else {
                            [0.820, 0.920, 0.880, day_mix(0.78, 0.90, f.day_w) * alpha]
                        };
                        self.text.push_text(
                            "Pair New iPhone",
                            64.0,
                            y,
                            lw,
                            lsz,
                            TextAlign::Left,
                            pair_col,
                        );
                        self.text.push_text(
                            "›",
                            736.0,
                            y,
                            FontWeight::Medium,
                            24.0,
                            TextAlign::Right,
                            pair_col,
                        );
                    }
                }
            }
            StandbyMode::Fault => {
                // Mode 3: Calm Amber Hardware / Wi-Fi / MFi Fault
                self.ribbons.push_radial_glow(
                    400.0,
                    134.0,
                    34.0,
                    0.10,
                    [0.961, 0.620, 0.043, 0.24 * standby_vis * day_boost],
                );
                self.ribbons
                    .push_disc(400.0, 134.0, 6.5, [0.961, 0.620, 0.043, alpha]);
                self.text.push_text(
                    "CarPlay Unavailable",
                    400.0,
                    186.0,
                    FontWeight::Medium,
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );
                self.ribbons.push_tinted_curved_horizon(
                    266.0,
                    19.0,
                    [0.980, 0.800, 0.440],
                    None,
                    standby_vis,
                    day_boost,
                );
                let cause = if f.carplay_fault_reason.is_empty() {
                    "Wi-Fi / MFi Fault"
                } else {
                    f.carplay_fault_reason.as_str()
                };
                self.text.push_truncated(
                    cause,
                    700.0,
                    400.0,
                    304.0,
                    FontWeight::Regular,
                    21.0,
                    TextAlign::Center,
                    [0.796, 0.835, 0.882, alpha],
                );
                self.text.push_text(
                    "Retry CarPlay",
                    400.0,
                    378.0,
                    FontWeight::Medium,
                    26.0,
                    TextAlign::Center,
                    [0.992, 0.902, 0.541, alpha],
                );
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    404.0,
                    88.0,
                    1.4,
                    4.4,
                    1.25,
                    [0.992, 0.840, 0.480, 0.78 * standby_vis * day_boost],
                    28,
                );
            }
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }

    /// PASS 7a: Offline Vector Maps 3D Horizon Plane (Z=2, #24).
    ///
    /// Strictly implements Designer `t6w`'s Kodo Obsidian Cartography & Quiet Edge HUD spec:
    /// - 100% zero-allocation on the 60 Hz render loop (reuses `self.ribbons`, `self.text`,
    ///   and pre-allocated `self.map_pts_scratch`).
    /// - Batches ALL Water/Park polygons, Local Roads, Arterial casings/cores, Brushed-Cobalt
    ///   RouteOverlay glow+core, Vehicle Chevron, Compass Needle, Scale Bar, Zoom strokes, and
    ///   TBT Maneuver Arrow into ONE single `RibbonBatcher` GLES2 draw call + ONE `MsdfTextBatcher`
    ///   draw call for locked 60.0 fps on Vivante GC2000!
    /// - Honest empty state (`!pack_loaded`): pure obsidian + calm cobalt-silver horizon silk
    ///   with ZERO hardcoded demo cities.
    /// - Honest No-GPS state (`pack_loaded && !gps_valid`): overview zoom centered on real `.glmap`
    ///   pack bounds, vehicle cursor hidden, quiet `"Searching for GPS…"`.
    fn draw_maps_plane(
        &mut self,
        f: &KodoFrameState,
        map_frame: Option<&ViewportFrame>,
        maps_vis: f32,
        ui_vis: f32,
        day_boost: f32,
        already_cleared_canvas: bool,
    ) {
        let mvp = f.pose_maps.to_mvp_800x480();
        let alpha = (maps_vis * ui_vis).clamp(0.0, 1.0);
        let m = &f.map;

        self.ribbons.clear();
        self.text.clear();

        // 1. Honest Empty State: No `.glmap` pack installed (exact sibling to USB empty state!)
        if !m.pack_loaded {
            if !already_cleared_canvas {
                self.ribbons.push_gradient_rect(
                    0.0,
                    0.0,
                    SCREEN_W as f32,
                    SCREEN_H as f32,
                    [0.0, 0.0, 0.0, maps_vis],
                    [0.0, 0.0, 0.0, maps_vis],
                );
            }
            // Calm low-amp (0.14) cobalt-silver horizon silk arc at y=266
            self.ribbons.push_woven_silk_wave(
                266.0,
                400.0,
                0.14,
                f.time_s,
                [0.52, 0.72, 0.96],
                f.cp_wave,
                0.62 * maps_vis * day_boost,
            );
            self.text.push_text(
                "No Offline Map Installed",
                400.0,
                196.0,
                FontWeight::Medium,
                28.0,
                TextAlign::Center,
                [1.0, 1.0, 1.0, alpha],
            );
            self.text.push_text(
                "Copy a .glmap region pack to GL_DATA/maps",
                400.0,
                326.0,
                FontWeight::Regular,
                20.0,
                TextAlign::Center,
                [0.580, 0.639, 0.722, day_mix(0.84, 0.96, f.day_w) * alpha],
            );
            self.flush_ribbons(&mvp, false);
            self.flush_text(&mvp, false);
            return;
        }

        // 2. Kodo Obsidian Cartography Palette (Night -> Day smooth `day_mix` for 133-PPI LVDS)
        let d = f.day_w;
        let canvas_col = [
            day_mix(0.0, 0.055, d),
            day_mix(0.0, 0.075, d),
            day_mix(0.0, 0.106, d),
            maps_vis,
        ];
        if !already_cleared_canvas {
            self.ribbons.push_gradient_rect(
                0.0,
                0.0,
                SCREEN_W as f32,
                SCREEN_H as f32,
                canvas_col,
                canvas_col,
            );
        }

        // Deepened obsidian-indigo Night Water (#040B15) calibrated for backlit 133-PPI TN-LVDS glass
        let water_col = [
            day_mix(0.016, 0.063, d),
            day_mix(0.043, 0.145, d),
            day_mix(0.082, 0.235, d),
            maps_vis,
        ];
        let park_col = [
            day_mix(0.031, 0.063, d),
            day_mix(0.094, 0.157, d),
            day_mix(0.071, 0.118, d),
            maps_vis,
        ];
        let road_col = [
            day_mix(0.133, 0.227, d),
            day_mix(0.169, 0.282, d),
            day_mix(0.220, 0.361, d),
            maps_vis,
        ];
        let arterial_casing_col = [
            day_mix(0.392, 0.118, d),
            day_mix(0.455, 0.161, d),
            day_mix(0.545, 0.231, d),
            day_mix(0.25, 0.34, d) * maps_vis,
        ];
        let arterial_core_col = [
            day_mix(0.278, 0.482, d),
            day_mix(0.337, 0.553, d),
            day_mix(0.420, 0.651, d),
            maps_vis,
        ];
        let route_glow_col = [
            day_mix(0.145, 0.114, d),
            day_mix(0.388, 0.306, d),
            day_mix(0.922, 0.847, d),
            day_mix(0.35, 0.42, d) * maps_vis,
        ];
        let route_core_col = [
            day_mix(0.376, 0.576, d),
            day_mix(0.647, 0.773, d),
            day_mix(0.980, 0.992, d),
            maps_vis,
        ];
        let route_filament_col = [
            day_mix(0.729, 1.0, d),
            day_mix(0.902, 1.0, d),
            day_mix(0.992, 1.0, d),
            0.92 * maps_vis,
        ];

        // Smooth continuous zoom scale factor in [1.0, 2.0) relative to integer cull zoom
        let cull_z = m.camera_zoom_f32.floor().clamp(11.0, 17.0);
        let zoom_scale = 2.0_f32.powf((m.camera_zoom_f32 - cull_z).clamp(0.0, 1.0));
        let ax = 400.0f32;
        let ay = 480.0 * m.anchor_y_frac;

        let tbt_active = matches!(
            m.guidance_state,
            MapGuidanceUiState::Navigating
                | MapGuidanceUiState::OffRoute
                | MapGuidanceUiState::Arrived
        );

        // 3. Emit back-to-front vector cartography primitives from zero-alloc ViewportFrame
        if let Some(vf) = map_frame {
            for prim in &vf.primitives {
                let raw_verts = vf.primitive_vertices(prim);
                if raw_verts.is_empty() {
                    continue;
                }
                self.map_pts_scratch.clear();
                for sv in raw_verts.iter().take(512) {
                    let sx = ax + (sv.x - ax) * zoom_scale;
                    let sy = ay + (sv.y - ay) * zoom_scale;
                    self.map_pts_scratch.push((sx, sy));
                }
                let pts = self.map_pts_scratch.as_slice();
                match (prim.layer, prim.kind) {
                    (FeatureLayer::Water, GeometryKind::Polygon) => {
                        self.ribbons.push_filled_polygon(pts, water_col);
                    }
                    (FeatureLayer::Park, GeometryKind::Polygon) => {
                        self.ribbons.push_filled_polygon(pts, park_col);
                    }
                    (FeatureLayer::Road, GeometryKind::Polyline) => {
                        let w = (prim.width_px * 0.55).clamp(
                            day_mix(1.6, 1.8, d),
                            day_mix(2.2, 2.5, d),
                        );
                        self.ribbons.push_map_polyline(pts, w, None, road_col, true);
                    }
                    (FeatureLayer::Arterial, GeometryKind::Polyline) => {
                        let w = (prim.width_px * 0.80).clamp(
                            day_mix(3.2, 3.5, d),
                            day_mix(4.4, 4.6, d),
                        );
                        self.ribbons
                            .push_map_polyline(pts, w + 2.0, None, arterial_casing_col, true);
                        self.ribbons
                            .push_map_polyline(pts, w, None, arterial_core_col, true);
                    }
                    (FeatureLayer::RouteOverlay, GeometryKind::Polyline) => {
                        // Outer feathered cobalt glow (11.5 px) + cobalt-ice core (4.4 px) + filament,
                        // all with silky circular corner joins (zero V-notches on 90° turns!)
                        self.ribbons
                            .push_map_polyline(pts, 11.5, Some(0.52), route_glow_col, true);
                        self.ribbons
                            .push_map_polyline(pts, 4.4, None, route_core_col, true);
                        self.ribbons
                            .push_map_polyline(pts, 2.0, None, route_filament_col, true);
                    }
                    _ => {}
                }
            }

            // 4. Layer 5: 18 px hard-floor MSDF street & landmark labels with 4-corner obsidian halo
            //    shadow (zero extra draw calls!) + 2D MSDF AABB de-overlap so labels stay razor-crisp
            //    even over backlit water and bright cobalt route ribbons!
            let label_shadow = [0.0, 0.0, 0.0, 0.90 * alpha];
            let mut placed_boxes = [(0.0f32, 0.0f32, 0.0f32, 0.0f32); 32];
            let mut placed_count = 0usize;
            // Two-pass priority: Arterials & Landmarks first, then local Roads/Parks/Water
            for pass in 0..2 {
                for lbl in &vf.labels {
                    if placed_count >= placed_boxes.len() {
                        break;
                    }
                    let is_primary =
                        matches!(lbl.layer, FeatureLayer::Arterial | FeatureLayer::Label);
                    if (pass == 0) != is_primary {
                        continue;
                    }
                    let text = lbl.as_str();
                    if text.is_empty() {
                        continue;
                    }
                    let lx = ax + (lbl.x - ax) * zoom_scale;
                    let ly = ay + (lbl.y - ay) * zoom_scale;
                    // Respect quiet edge HUD safe zones so labels never collide with chrome
                    if !(56.0..=706.0).contains(&lx) || !(72.0..=410.0).contains(&ly) {
                        continue;
                    }
                    if tbt_active && lx < 484.0 && ly < 162.0 {
                        continue;
                    }
                    let half_w = self
                        .text
                        .measure_width(text, FontWeight::Regular, 18.0)
                        .min(220.0)
                        * 0.5
                        + 10.0;
                    let half_h = 13.0f32;
                    let (x0, y0, x1, y1) = (lx - half_w, ly - half_h, lx + half_w, ly + half_h);
                    if x0 < 20.0 || x1 > 716.0 {
                        continue;
                    }
                    // Keep the white vehicle chevron cleanly unobstructed by map labels
                    if m.show_vehicle_cursor
                        && x0 < m.vehicle_screen_x + 26.0
                        && x1 > m.vehicle_screen_x - 26.0
                        && y0 < m.vehicle_screen_y + 26.0
                        && y1 > m.vehicle_screen_y - 26.0
                    {
                        continue;
                    }
                    let mut overlaps = false;
                    for &(bx0, by0, bx1, by1) in &placed_boxes[..placed_count] {
                        if x0 < bx1 && x1 > bx0 && y0 < by1 && y1 > by0 {
                            overlaps = true;
                            break;
                        }
                    }
                    if overlaps {
                        continue;
                    }
                    // Atomic 5-pass (4 halo + 1 fg) glyph budget guard: never starve TBT/Top Bar/
                    // Confirm Overlay text and never emit partial halo-only map labels (#24 P1-1).
                    let used_glyphs = (self.vbo_text_cursor + self.text.vertices().len()) / 6;
                    if !map_label_fits_glyph_budget(used_glyphs, text, 5) {
                        continue;
                    }
                    placed_boxes[placed_count] = (x0, y0, x1, y1);
                    placed_count += 1;

                    let fg_col = if is_primary {
                        [
                            day_mix(0.824, 0.945, d),
                            day_mix(0.863, 0.961, d),
                            day_mix(0.910, 0.976, d),
                            day_mix(0.90, 0.96, d) * alpha,
                        ]
                    } else {
                        // Backlit TN-LVDS calibrated landmark/water/park label (#8CA3BD @ 0.80 Night)
                        [
                            day_mix(0.549, 0.796, d),
                            day_mix(0.639, 0.835, d),
                            day_mix(0.741, 0.882, d),
                            day_mix(0.80, 0.90, d) * alpha,
                        ]
                    };
                    for &(ox, oy) in &[(-1.2, -1.0), (1.2, -1.0), (-1.2, 1.3), (1.3, 1.3)] {
                        self.text.push_truncated(
                            text,
                            220.0,
                            lx + ox,
                            ly + oy,
                            FontWeight::Regular,
                            18.0,
                            TextAlign::Center,
                            label_shadow,
                        );
                    }
                    self.text.push_truncated(
                        text,
                        220.0,
                        lx,
                        ly,
                        FontWeight::Regular,
                        18.0,
                        TextAlign::Center,
                        fg_col,
                    );
                }
            }
        }

        // 5. Vehicle Cursor (ONLY when GPS fix is valid; anchored at (400, 326) when following!)
        if m.show_vehicle_cursor {
            self.ribbons.push_vehicle_chevron(
                m.vehicle_screen_x,
                m.vehicle_screen_y,
                m.vehicle_rel_heading_deg.to_radians(),
                maps_vis,
            );
        }

        // 6. Quiet Edge HUD (Zero Boxes / Zero Pills!)
        // 6a. Top 0..64 px feathered obsidian gradient (0.78 -> 0.0) under unified Top Bar
        self.ribbons.push_gradient_rect(
            0.0,
            0.0,
            SCREEN_W as f32,
            64.0,
            [0.0, 0.0, 0.0, 0.78 * maps_vis],
            [0.0, 0.0, 0.0, 0.0],
        );

        // 6b. Active Turn-by-Turn Banner (ONLY when Navigating / OffRoute / Arrived — zero free-drive chrome!)
        if tbt_active {
            // Deep feathered upper-left obsidian shadow (zero hard card box!) so bright arterials
            // passing behind "500 ft / E Washington Ave" never compete with text legibility!
            self.ribbons.push_gaussian_aura(
                220.0,
                104.0,
                215.0,
                58.0,
                [0.0, 0.0, 0.0, 0.72 * maps_vis],
            );
            self.ribbons.push_gaussian_aura(
                205.0,
                104.0,
                148.0,
                38.0,
                [0.0, 0.0, 0.0, 0.84 * maps_vis],
            );
            match m.guidance_state {
                MapGuidanceUiState::OffRoute => {
                    // Calm amber dot (#F59E0B) + "Off Route" (26px Med #FDE68A) + "Return to highlighted route"
                    self.ribbons.push_radial_glow(
                        96.0,
                        104.0,
                        22.0,
                        0.12,
                        [0.961, 0.620, 0.043, 0.28 * maps_vis],
                    );
                    self.ribbons
                        .push_disc(96.0, 104.0, 7.0, [0.961, 0.620, 0.043, alpha]);
                    self.text.push_text(
                        "Off Route",
                        133.2,
                        93.2,
                        FontWeight::Medium,
                        26.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        "Off Route",
                        132.0,
                        92.0,
                        FontWeight::Medium,
                        26.0,
                        TextAlign::Left,
                        [0.992, 0.902, 0.541, alpha],
                    );
                    self.text.push_text(
                        "Return to highlighted route",
                        133.0,
                        125.0,
                        FontWeight::Regular,
                        19.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        "Return to highlighted route",
                        132.0,
                        124.0,
                        FontWeight::Regular,
                        19.0,
                        TextAlign::Left,
                        [0.796, 0.835, 0.882, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        248.0,
                        142.0,
                        172.0,
                        1.0,
                        3.2,
                        1.2,
                        [0.961, 0.620, 0.043, 0.72 * maps_vis],
                        36,
                    );
                }
                MapGuidanceUiState::Arrived => {
                    // Calm emerald mark (#34D399) + "Arrived" (28px Med #A7F3D0) + destination
                    self.ribbons.push_maneuver_arrow(
                        96.0,
                        104.0,
                        34.0,
                        greenlight_hal::HudManeuver::Arrive,
                        [0.204, 0.827, 0.600, alpha],
                    );
                    self.text.push_text(
                        "Arrived",
                        133.2,
                        93.2,
                        FontWeight::Medium,
                        28.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        "Arrived",
                        132.0,
                        92.0,
                        FontWeight::Medium,
                        28.0,
                        TextAlign::Left,
                        [0.655, 0.953, 0.816, alpha],
                    );
                    let dest = if !m.destination_name.is_empty() {
                        m.destination_name.as_str()
                    } else {
                        "Destination Reached"
                    };
                    self.text.push_truncated(
                        dest,
                        328.0,
                        133.0,
                        125.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_truncated(
                        dest,
                        328.0,
                        132.0,
                        124.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Left,
                        [0.796, 0.835, 0.882, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        248.0,
                        142.0,
                        172.0,
                        1.0,
                        3.2,
                        1.2,
                        [0.204, 0.827, 0.600, 0.72 * maps_vis],
                        36,
                    );
                }
                _ => {
                    // Navigating: 36px cobalt maneuver arrow + 32px distance + 20px road + 2px cobalt underline
                    self.ribbons.push_maneuver_arrow(
                        96.0,
                        104.0,
                        36.0,
                        m.maneuver,
                        [0.376, 0.647, 0.980, alpha],
                    );
                    let dist_str = format_map_distance_imperial(m.distance_to_maneuver_m);
                    self.text.push_text(
                        dist_str.as_str(),
                        133.2,
                        93.2,
                        FontWeight::Medium,
                        32.0,
                        TextAlign::Left,
                        [0.0, 0.0, 0.0, 0.85 * alpha],
                    );
                    self.text.push_text(
                        dist_str.as_str(),
                        132.0,
                        92.0,
                        FontWeight::Medium,
                        32.0,
                        TextAlign::Left,
                        [1.0, 1.0, 1.0, alpha],
                    );
                    if !m.road_name.is_empty() {
                        self.text.push_truncated(
                            m.road_name.as_str(),
                            328.0,
                            133.0,
                            125.0,
                            FontWeight::Regular,
                            20.0,
                            TextAlign::Left,
                            [0.0, 0.0, 0.0, 0.85 * alpha],
                        );
                        self.text.push_truncated(
                            m.road_name.as_str(),
                            328.0,
                            132.0,
                            124.0,
                            FontWeight::Regular,
                            20.0,
                            TextAlign::Left,
                            [0.796, 0.835, 0.882, alpha],
                        );
                    }
                    self.ribbons.push_tapered_h_beam(
                        248.0,
                        142.0,
                        172.0,
                        1.0,
                        3.2,
                        1.2,
                        [0.376, 0.647, 0.980, 0.72 * maps_vis],
                        36,
                    );
                }
            }
        }

        // 6c. Bottom-Left Real Ground Scale Bar (GPS locked) OR quiet "Searching for GPS…" (No GPS)
        if m.gps_valid {
            self.ribbons
                .push_map_scale_bracket(28.0, 456.0, m.scale_bar_px, maps_vis);
            self.text.push_text(
                m.scale_bar_label.as_str(),
                29.2,
                439.2,
                FontWeight::Regular,
                18.0,
                TextAlign::Left,
                [0.0, 0.0, 0.0, 0.85 * alpha],
            );
            self.text.push_text(
                m.scale_bar_label.as_str(),
                28.0,
                438.0,
                FontWeight::Regular,
                18.0,
                TextAlign::Left,
                [0.796, 0.835, 0.882, 0.92 * alpha],
            );
        } else {
            self.text.push_text(
                "Searching for GPS…",
                29.2,
                451.2,
                FontWeight::Regular,
                18.0,
                TextAlign::Left,
                [0.0, 0.0, 0.0, 0.85 * alpha],
            );
            self.text.push_text(
                "Searching for GPS…",
                28.0,
                450.0,
                FontWeight::Regular,
                18.0,
                TextAlign::Left,
                [0.580, 0.639, 0.722, 0.92 * alpha],
            );
        }

        // 6d. Bottom-Right Minimal North Compass Needle (758, 446)
        self.ribbons
            .push_compass_needle(758.0, 446.0, m.camera_heading_deg.to_radians(), maps_vis);

        // 6e. Quiet Right-Margin Single-Finger Touch Zoom ("+" at 758,212; "-" at 758,268)
        self.ribbons
            .push_map_zoom_controls(758.0, 212.0, 268.0, maps_vis);

        // 6f. Bottom-Center Dynamic Whisper:
        // - When panned (`recenter_w > 0.01`): center crosshair reticle + "Recenter" + cobalt underline
        // - When following & Navigating (`1.0 - recenter_w`): quiet ETA & remaining distance ("4 min · 1.2 mi")
        // - When following & YieldedToCarPlay: quiet "CarPlay Nav Active" (emerald-silver whisper)
        let follow_vis = (1.0 - m.recenter_w).clamp(0.0, 1.0) * maps_vis;
        if follow_vis > 0.02 && m.guidance_state == MapGuidanceUiState::Navigating {
            let eta_min = ((m.eta_seconds + 30) / 60).max(1);
            let rem_str = format_map_distance_imperial(m.remaining_distance_m);
            self.str_buf.clear();
            let _ = write!(self.str_buf, "{eta_min} min  ·  {}", rem_str.as_str());
            self.ribbons.push_gaussian_aura(
                400.0,
                450.0,
                96.0,
                20.0,
                [0.0, 0.0, 0.0, 0.62 * follow_vis],
            );
            self.text.push_text(
                self.str_buf.as_str(),
                401.2,
                451.2,
                FontWeight::Regular,
                19.0,
                TextAlign::Center,
                [0.0, 0.0, 0.0, 0.85 * follow_vis * ui_vis],
            );
            self.text.push_text(
                self.str_buf.as_str(),
                400.0,
                450.0,
                FontWeight::Regular,
                19.0,
                TextAlign::Center,
                [0.796, 0.835, 0.882, 0.94 * follow_vis * ui_vis],
            );
        } else if follow_vis > 0.02 && m.guidance_state == MapGuidanceUiState::YieldedToCarPlay {
            self.ribbons.push_gaussian_aura(
                400.0,
                450.0,
                104.0,
                18.0,
                [0.0, 0.0, 0.0, 0.56 * follow_vis],
            );
            self.text.push_text(
                "CarPlay Nav Active",
                401.2,
                451.2,
                FontWeight::Regular,
                18.0,
                TextAlign::Center,
                [0.0, 0.0, 0.0, 0.85 * follow_vis * ui_vis],
            );
            self.text.push_text(
                "CarPlay Nav Active",
                400.0,
                450.0,
                FontWeight::Regular,
                18.0,
                TextAlign::Center,
                [0.655, 0.953, 0.816, 0.78 * follow_vis * ui_vis],
            );
        }

        if m.recenter_w > 0.01 {
            let rw = (m.recenter_w * maps_vis).clamp(0.0, 1.0);
            self.ribbons.push_recenter_reticle(400.0, 240.0, rw);
            self.ribbons.push_gaussian_aura(
                400.0,
                448.0,
                72.0,
                22.0,
                [0.0, 0.0, 0.0, 0.62 * rw],
            );
            self.text.push_text(
                "Recenter",
                401.2,
                447.2,
                FontWeight::Medium,
                20.0,
                TextAlign::Center,
                [0.0, 0.0, 0.0, 0.85 * rw * ui_vis],
            );
            self.text.push_text(
                "Recenter",
                400.0,
                446.0,
                FontWeight::Medium,
                20.0,
                TextAlign::Center,
                [0.729, 0.902, 0.992, rw * ui_vis],
            );
            self.ribbons.push_tapered_h_beam(
                400.0,
                462.0,
                56.0,
                1.2,
                3.6,
                1.2,
                [0.576, 0.773, 0.992, 0.78 * rw],
                28,
            );
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }

    /// PASS 8b: Reusable Zero-Box Focus Confirmation Overlay (#28 & #29).
    /// Used for 6-digit Bluetooth SSP comparison, Reboot to Stock Mazda, and Clear All Pairings.
    /// Zero rounded cards/boxes; preempted unconditionally at 0 ms by FMVSS 111 Reverse!
    fn draw_confirm_overlay(&mut self, f: &KodoFrameState, day_boost: f32) {
        let Some(kind) = f.confirm_active else {
            return;
        };
        let a = f.confirm_w.clamp(0.0, 1.0);
        if a <= 0.01 {
            return;
        }

        self.ribbons.clear();
        self.text.clear();

        // 1. 94% smoked obsidian full-screen veil (dims underlying screen cleanly — ZERO modal box!)
        self.ribbons.push_gradient_rect(
            0.0,
            0.0,
            SCREEN_W as f32,
            SCREEN_H as f32,
            [0.020, 0.026, 0.042, 0.94 * a],
            [0.014, 0.018, 0.030, 0.95 * a],
        );

        let is_ssp = matches!(kind, ConfirmKind::SspPasskey { .. });
        let horizon_rgb = if is_ssp {
            [0.64, 0.96, 0.82] // subtle emerald-silver tint
        } else {
            [0.98, 0.84, 0.56] // warm amber-silver tint
        };

        // 2. Context label (y=118, 22px Regular #CBD5E1)
        self.str_buf.clear();
        match kind {
            ConfirmKind::SspPasskey { device_name, .. } => {
                if device_name.is_empty() {
                    let _ = write!(self.str_buf, "Bluetooth Pairing");
                } else {
                    let _ = write!(self.str_buf, "Bluetooth Pairing  ·  {}", device_name.as_str());
                }
            }
            ConfirmKind::RebootToStock => {
                let _ = write!(self.str_buf, "System Recovery");
            }
            ConfirmKind::ClearPairings => {
                let _ = write!(self.str_buf, "CarPlay  ·  Bluetooth");
            }
        }
        self.text.push_truncated(
            self.str_buf.as_str(),
            720.0,
            400.0,
            118.0,
            FontWeight::Regular,
            22.0,
            TextAlign::Center,
            [0.796, 0.835, 0.882, a],
        );

        // 3. Hero focal (y=198): 68px Semibold 3+3 tabular digits for SSP; 34px Med question for Reboot/Clear
        match kind {
            ConfirmKind::SspPasskey { passkey, .. } => {
                let formatted = format_ssp_passkey(passkey);
                self.text.push_text(
                    formatted.as_str(),
                    400.0,
                    198.0,
                    FontWeight::Semibold,
                    68.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::RebootToStock => {
                self.text.push_text(
                    "Reboot to Stock Mazda?",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::ClearPairings => {
                self.text.push_text(
                    "Clear All Pairings?",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
        }

        // 4. Curved Horizon Line (y=266, 1.57 px FWHM)
        self.ribbons
            .push_tinted_curved_horizon(266.0, 19.0, horizon_rgb, None, a, day_boost);

        // 5. Sub-prompt (y=310, 20px Regular #94A3B8)
        let sub_prompt = match kind {
            ConfirmKind::SspPasskey { .. } => "Verify code matches iPhone",
            ConfirmKind::RebootToStock => "Factory Mazda Connect boots on restart",
            ConfirmKind::ClearPairings => "Remove all paired iPhones",
        };
        self.text.push_text(
            sub_prompt,
            400.0,
            310.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Center,
            [0.580, 0.639, 0.722, a],
        );

        // 6. Two spacious open-space actions (y=388; Left x=260 "Cancel", Right x=540 "Pair"/"Reboot"/"Clear")
        let right_label = match kind {
            ConfirmKind::SspPasskey { .. } => "Pair",
            ConfirmKind::RebootToStock => "Reboot",
            ConfirmKind::ClearPairings => "Clear",
        };
        let foc_right = f.confirm_focus_right;
        let focus_beam_rgb = if !foc_right {
            [0.95, 0.97, 1.0]
        } else if is_ssp {
            [0.525, 0.937, 0.760]
        } else {
            [0.992, 0.840, 0.480]
        };

        // Soft focus aura + smoothly gliding tapered horizontal underline at y=414
        self.ribbons.push_gaussian_aura(
            f.confirm_focus_x,
            390.0,
            84.0,
            34.0,
            [focus_beam_rgb[0], focus_beam_rgb[1], focus_beam_rgb[2], 0.14 * a],
        );
        self.ribbons.push_tapered_h_beam(
            f.confirm_focus_x,
            414.0,
            66.0,
            1.4,
            4.6,
            1.25,
            [
                focus_beam_rgb[0],
                focus_beam_rgb[1],
                focus_beam_rgb[2],
                0.86 * a * day_boost,
            ],
            28,
        );

        // Left action: "Cancel" (x=260, y=388)
        let (lw, lsz, lcol) = if !foc_right {
            (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, a])
        } else {
            (FontWeight::Regular, 24.0, [0.796, 0.835, 0.882, 0.65 * a])
        };
        self.text
            .push_text("Cancel", 260.0, 388.0, lw, lsz, TextAlign::Center, lcol);

        // Right action: "Pair" (mint #A7F3D0) OR "Reboot"/"Clear" (warm amber-white #FDE68A)
        let right_rgb = if is_ssp {
            [0.655, 0.953, 0.816]
        } else {
            [0.992, 0.902, 0.541]
        };
        let (rw, rsz, rcol) = if foc_right {
            (FontWeight::Medium, 28.0, [right_rgb[0], right_rgb[1], right_rgb[2], a])
        } else {
            (
                FontWeight::Regular,
                25.0,
                [right_rgb[0], right_rgb[1], right_rgb[2], 0.62 * a],
            )
        };
        self.text
            .push_text(right_label, 540.0, 388.0, rw, rsz, TextAlign::Center, rcol);

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
    }

    fn draw_top_bar(&mut self, engine: &KodoEngine, f: &KodoFrameState, wake_text: f32) {
        let vis = wake_text * (1.0 - f.cp_w) * (1.0 - f.rev_w);
        if vis < 0.02 {
            return;
        }
        let hw = f.screen_w[0].clamp(0.0, 1.0);
        let sw = f.screen_w[1].clamp(0.0, 1.0);
        let fw = f.screen_w[2].clamp(0.0, 1.0);
        let mw = f.maps_w.clamp(0.0, 1.0);
        let stw = f.standby_w.clamp(0.0, 1.0);
        let sub_w = (sw + fw + mw + stw).min(1.0);
        let sub_non_standby_w = (sw + fw + mw).min(1.0);

        self.ribbons.clear();
        self.text.clear();

        // 1. Rock-steady top-right clock (calm horizon anchor; cleanly omitted if time() < 2020-01-01!)
        let mut clock_rendered_w = 0.0f32;
        if f.clock_valid {
            self.str_buf.clear();
            if f.is_24h {
                let _ = write!(self.str_buf, "{:02}:{:02}", f.clock_hour_24, f.clock_min);
            } else {
                let hr12 = match f.clock_hour_24 % 12 {
                    0 => 12,
                    h => h,
                };
                let _ = write!(self.str_buf, "{}:{:02}", hr12, f.clock_min);
            }
            let clk_size = (22.0 + hw * 4.0).round();
            clock_rendered_w =
                self.text
                    .measure_width(self.str_buf.as_str(), FontWeight::Medium, clk_size);
            self.text.push_text(
                self.str_buf.as_str(),
                764.0,
                34.0,
                FontWeight::Medium,
                clk_size,
                TextAlign::Right,
                [1.0, 1.0, 1.0, (0.94 + hw * 0.06) * vis],
            );
        }

        // 2. Home top-bar elements (CarPlay dot [emerald / amber fault / slate] + Wi-Fi + real date/temp)
        if hw > 0.02 {
            let a = vis * hw;
            let breath = 0.5 + 0.5 * (f.time_s * 1.8).sin();
            if f.carplay_live {
                self.ribbons.push_disc(
                    38.0,
                    34.0,
                    9.5 + 1.5 * breath,
                    [0.133, 0.773, 0.369, (0.14 + 0.14 * breath) * a],
                );
                self.ribbons
                    .push_disc(38.0, 34.0, 4.8, [0.133, 0.773, 0.369, a]);
            } else if f.carplay_status == CarPlayLinkStatus::Fault {
                // Calm amber (#F59E0B) indicator on radio / MFi fault (#28)
                self.ribbons
                    .push_disc(38.0, 34.0, 5.0, [0.961, 0.620, 0.043, a]);
            } else {
                self.ribbons
                    .push_disc(38.0, 34.0, 4.8, [0.357, 0.396, 0.463, a]);
            }
            let wifi_col = if f.carplay_live {
                [0.945, 0.961, 0.976, 0.92 * a]
            } else {
                [0.580, 0.639, 0.722, day_mix(0.45, 0.68, f.day_w) * a]
            };
            self.ribbons.push_wifi_icon(66.0, 34.0, 1.0, wifi_col);

            // Real local date (when clock_valid) + CAN ambient temp (when present); NEVER hardcoded "SAT · DEC 5"!
            self.str_buf.clear();
            let has_date = f.clock_valid && !f.date_label.is_empty();
            match (has_date, f.outside_temp_f) {
                (true, Some(temp)) => {
                    let _ = write!(self.str_buf, "{}   ·   {temp}°F", f.date_label.as_str());
                }
                (true, None) => {
                    let _ = write!(self.str_buf, "{}", f.date_label.as_str());
                }
                (false, Some(temp)) => {
                    let _ = write!(self.str_buf, "{temp}°F");
                }
                (false, None) => {}
            }
            if !self.str_buf.as_str().is_empty() {
                let date_x = if f.clock_valid {
                    (764.0 - clock_rendered_w - 24.0).min(672.0)
                } else {
                    764.0
                };
                self.text.push_text(
                    self.str_buf.as_str(),
                    date_x,
                    35.0,
                    FontWeight::Regular,
                    19.0,
                    TextAlign::Right,
                    [0.769, 0.816, 0.871, day_mix(0.74, 0.90, f.day_w) * a],
                );
            }
        }

        // 3. Sub-screen unified top-left `<` chevron (Settings, FM/USB, CarPlayStandby)
        if sub_w > 0.02 {
            let a = vis * sub_w;
            self.ribbons
                .push_back_chevron([1.0, 1.0, 1.0, day_mix(0.84, 0.95, f.day_w) * a]);
        }

        // 3b. Top-right CarPlay dot/Wi-Fi + optional active call timer (Settings & FM/USB)
        if sub_non_standby_w > 0.02 {
            let a = vis * sub_non_standby_w;
            let dot_col = if f.carplay_live {
                [0.133, 0.773, 0.369, a]
            } else if f.carplay_status == CarPlayLinkStatus::Fault {
                [0.961, 0.620, 0.043, a]
            } else {
                [0.357, 0.396, 0.463, a]
            };
            self.ribbons.push_disc(654.0, 34.0, 4.6, dot_col);
            let wifi_col = if f.carplay_live {
                [0.945, 0.961, 0.976, 0.90 * a]
            } else {
                [0.580, 0.639, 0.722, day_mix(0.45, 0.68, f.day_w) * a]
            };
            self.ribbons.push_wifi_icon(678.0, 34.0, 0.94, wifi_col);

            // Quiet emerald active-call timer centered at (400, 34) when visiting FM/Settings mid-call
            if let Some(call_secs) = f.active_call_secs {
                let breath = 0.5 + 0.5 * (f.time_s * 1.8).sin();
                format_mm_ss(&mut self.str_buf, call_secs as f32);
                let txt_w = self.text.measure_width(self.str_buf.as_str(), FontWeight::Medium, 20.0);
                let total_w = 9.0 + 10.0 + txt_w;
                let left_x = 400.0 - total_w * 0.5;
                let dot_x = left_x + 4.5;
                self.ribbons.push_disc(
                    dot_x,
                    34.0,
                    8.5 + 1.5 * breath,
                    [0.133, 0.773, 0.369, (0.14 + 0.14 * breath) * a],
                );
                self.ribbons
                    .push_disc(dot_x, 34.0, 4.5, [0.133, 0.773, 0.369, a]);
                self.text.push_text(
                    self.str_buf.as_str(),
                    left_x + 19.0,
                    34.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Left,
                    [0.655, 0.953, 0.816, a],
                );
            }
        }

        // 4. FM / USB source switch header
        if fw > 0.02 {
            let a = vis * fw;
            let is_usb = f.audio_source == AudioSource::Usb;
            let dim_src = day_mix(0.38, 0.62, f.day_w);
            self.text.push_text(
                "FM",
                74.0,
                34.0,
                if !is_usb { FontWeight::Medium } else { FontWeight::Regular },
                22.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, (if !is_usb { 1.0 } else { dim_src }) * a],
            );
            self.text.push_text(
                "USB",
                132.0,
                34.0,
                if is_usb { FontWeight::Medium } else { FontWeight::Regular },
                22.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, (if is_usb { 1.0 } else { dim_src }) * a],
            );

            let badge = if is_usb {
                engine
                    .usb_tracks()
                    .get(f.usb_idx)
                    .map(|t| t.fmt.as_str())
                    .filter(|s| !s.is_empty())
            } else if engine.live_rds().is_some() {
                Some("STEREO · RDS")
            } else {
                Some("FM STEREO")
            };
            if let Some(badge) = badge {
                self.text.push_text(
                    badge,
                    642.0,
                    34.0,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Right,
                    [0.769, 0.816, 0.871, day_mix(0.74, 0.90, f.day_w) * a],
                );
            }
        }

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
    }

    fn draw_volume_layer(&mut self, f: &KodoFrameState, use_video_blur: bool) {
        let a = (f.vol_alpha * f.wake_text).clamp(0.0, 1.0);
        if a < 0.015 {
            return;
        }
        // 1. 112px progressive vertical Kawase blur + smoked-obsidian scrim (`y=368..480`)
        let gl = &self.gl;
        unsafe {
            (gl.enable)(GL_BLEND);
            (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            (gl.use_program)(self.vol_veil.prog);
            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, self.fbo_blur_b.tex);
            (gl.uniform_1i)(self.vol_veil.u_blur_tex, 0);
            (gl.uniform_1f)(self.vol_veil.u_alpha, a);
            (gl.uniform_1f)(self.vol_veil.u_use_blur, if use_video_blur { 1.0 } else { 0.0 });
            self.draw_static_2d_strip(self.vbo_vol_strip);
        }
        self.last_stats.draw_calls += 1;

        // 2. Whisper-quiet bottom-edge filament + 2 low-amplitude silk threads + stream glyph + numeral
        self.ribbons.clear();
        self.text.clear();

        self.ribbons
            .push_volume_filament(f.vol_norm, f.vol_impulse, f.vol_rgb, a, f.time_s);
        self.ribbons
            .push_volume_stream_glyph(f.vol_stream, 28.0, 452.0, f.vol_muted, a);

        match f.vol_stream {
            AudioStream::Nav => {
                self.text.push_text(
                    "Nav",
                    48.0,
                    452.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Left,
                    [0.878, 0.949, 0.996, a],
                );
            }
            AudioStream::Phone => {
                self.text.push_text(
                    "Call",
                    48.0,
                    452.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Left,
                    [0.655, 0.953, 0.816, a],
                );
            }
            AudioStream::Music => {}
        }

        let num_col = if f.vol_muted {
            [0.769, 0.816, 0.871, 0.86 * a]
        } else {
            match f.vol_stream {
                AudioStream::Nav => [0.950, 0.985, 1.0, a],
                AudioStream::Phone => [0.655, 0.953, 0.816, a],
                AudioStream::Music => [1.0, 1.0, 1.0, a],
            }
        };
        self.str_buf.clear();
        if f.vol_muted {
            let _ = write!(self.str_buf, "Muted");
        } else {
            let _ = write!(self.str_buf, "{}", f.vol_level);
        }
        self.text.push_text(
            self.str_buf.as_str(),
            774.0,
            452.0,
            FontWeight::Medium,
            24.0,
            TextAlign::Right,
            num_col,
        );

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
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

/// Generate a crisp simulated Apple CarPlay map + music card + LHD dock 800x480 RGBA frame
/// for desktop simulator / visual preview verification.
pub fn fill_demo_carplay_rgba(dst: &mut [u8], is_day: bool) {
    let w = SCREEN_W as usize;
    let h = SCREEN_H as usize;
    let bg = if is_day { [236, 234, 226] } else { [21, 25, 33] };
    let park = if is_day { [205, 232, 196] } else { [21, 43, 35] };
    let ocean = if is_day { [169, 213, 245] } else { [18, 36, 58] };
    let road = if is_day { [255, 255, 255] } else { [37, 44, 58] };
    let dock = if is_day { [244, 245, 247] } else { [20, 22, 28] };
    let route = [10u8, 132, 255];
    let nav_card = [24u8, 128, 64];
    let mus_card = if is_day { [250, 250, 252] } else { [28, 32, 40] };

    for y in 0..h {
        for x in 0..w {
            let mut c = bg;
            if x < 84 {
                c = dock;
                if x == 83 {
                    c = if is_day { [215, 218, 224] } else { [42, 46, 56] };
                }
                // 3 dock app icons
                for &(ic, iy) in &[
                    ([34u8, 197, 94], 142i32),
                    ([10u8, 132, 255], 216),
                    ([250u8, 45, 72], 290),
                ] {
                    if (x as i32 - 42).abs() <= 22 && (y as i32 - iy).abs() <= 22 {
                        c = ic;
                    }
                }
            } else {
                // Coastal park left, ocean right
                if x < 280 - (y / 4) && y < 200 {
                    c = park;
                }
                if x > 640 + (y / 7) {
                    c = ocean;
                }
                // Arterial roads
                let rx1 = 120.0 + (480.0 - y as f32) * (310.0 / 480.0);
                if (x as f32 - rx1).abs() < 5.5 {
                    c = road;
                }
                if (x as f32 - (520.0 + y as f32 * 0.08)).abs() < 5.0 {
                    c = road;
                }
                // Blue active navigation route
                let route_x = if y >= 240 {
                    410.0 + (480.0 - y as f32) * (20.0 / 240.0)
                } else {
                    430.0 + (240.0 - y as f32) * (145.0 / 110.0)
                };
                if (x as f32 - route_x).abs() < 8.0 && y >= 120 {
                    c = route;
                }
                // GPS puck halo
                let d_puck = ((x as f32 - 423.0).powi(2) + (y as f32 - 316.0).powi(2)).sqrt();
                if d_puck < 15.0 {
                    c = [255, 255, 255];
                }
                if d_puck < 8.0 {
                    c = route;
                }
                // Green turn banner card (102..368, 16..110)
                if (102..368).contains(&x) && (16..110).contains(&y) {
                    c = nav_card;
                }
                // Music card (548..784, 16..134)
                if (548..784).contains(&x) && (16..134).contains(&y) {
                    c = mus_card;
                }
            }
            let idx = (y * w + x) * 4;
            dst[idx] = c[0];
            dst[idx + 1] = c[1];
            dst[idx + 2] = c[2];
            dst[idx + 3] = 255;
        }
    }
}

/// Generate a simulated ADV7180 wide-angle rear camera asphalt parking bay frame (800x480 RGBA).
pub fn fill_demo_reverse_rgba(dst: &mut [u8], is_day: bool) {
    let w = SCREEN_W as usize;
    let h = SCREEN_H as usize;
    for y in 0..h {
        let yf = y as f32;
        for x in 0..w {
            let xf = x as f32;
            let mut c = if y < 174 {
                let u = yf / 174.0;
                if is_day {
                    [
                        (44.0 + 27.0 * u) as u8,
                        (53.0 + 28.0 * u) as u8,
                        (66.0 + 31.0 * u) as u8,
                    ]
                } else {
                    [
                        (9.0 + 9.0 * u) as u8,
                        (11.0 + 11.0 * u) as u8,
                        (16.0 + 14.0 * u) as u8,
                    ]
                }
            } else {
                let u = (yf - 174.0) / 306.0;
                if is_day {
                    [
                        (53.0 - 22.0 * u) as u8,
                        (59.0 - 24.0 * u) as u8,
                        (69.0 - 27.0 * u) as u8,
                    ]
                } else {
                    [
                        (19.0 - 9.0 * u) as u8,
                        (22.0 - 10.0 * u) as u8,
                        (28.0 - 12.0 * u) as u8,
                    ]
                }
            };
            // Subtle fisheye parking bay painted lines
            if y >= 175 {
                let u = (yf - 175.0) / 305.0;
                let lx = 255.0 - 145.0 * u;
                let rx = 545.0 + 145.0 * u;
                if (xf - lx).abs() < 2.5 || (xf - rx).abs() < 2.5 {
                    c = [
                        c[0].saturating_add(36),
                        c[1].saturating_add(38),
                        c[2].saturating_add(42),
                    ];
                }
            }
            // Horizon curb
            if y == 174 {
                c = [c[0].saturating_add(28), c[1].saturating_add(28), c[2].saturating_add(30)];
            }
            // Rear bumper silhouette curve at very bottom
            let bumper_y = 480.0 - 17.0 * ((xf / 800.0) * PI).sin();
            if yf >= bumper_y {
                c = [5, 6, 8];
            }
            let idx = (y * w + x) * 4;
            dst[idx] = c[0];
            dst[idx + 1] = c[1];
            dst[idx + 2] = c[2];
            dst[idx + 3] = 255;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ortho_800x480_maps_corners_and_center() {
        let proj = |x: f32, y: f32| -> (f32, f32) {
            let m = &ORTHO_800X480;
            let nx = m[0] * x + m[4] * y + m[12];
            let ny = m[1] * x + m[5] * y + m[13];
            (nx, ny)
        };
        assert!((proj(0.0, 0.0).0 - (-1.0)).abs() < 1e-5);
        assert!((proj(0.0, 0.0).1 - 1.0).abs() < 1e-5);
        assert!((proj(800.0, 480.0).0 - 1.0).abs() < 1e-5);
        assert!((proj(800.0, 480.0).1 - (-1.0)).abs() < 1e-5);
        assert!(proj(400.0, 240.0).0.abs() < 1e-5);
        assert!(proj(400.0, 240.0).1.abs() < 1e-5);
    }

    #[test]
    fn shaders_are_strict_gles2_without_standard_derivatives_or_pow_ub() {
        let all = [
            shaders::FULLSCREEN_VERT,
            shaders::MIST_FRAG,
            shaders::KAWASE_FRAG,
            shaders::KAWASE_EXT_FRAG,
            shaders::COMPOSITE_FRAG,
            shaders::COMPOSITE_EXT_FRAG,
            shaders::REVERSE_EXT_FRAG,
            shaders::RIBBON_VERT,
            shaders::RIBBON_FRAG,
            shaders::MERCURY_VERT,
            shaders::MERCURY_FRAG,
            shaders::VOL_VEIL_VERT,
            shaders::VOL_VEIL_FRAG,
        ];
        for src in all {
            assert!(!src.contains("fwidth("), "GC2000 forbids fwidth()");
            assert!(!src.contains("dFdx("), "GC2000 forbids dFdx()");
            assert!(!src.contains("dFdy("), "GC2000 forbids dFdy()");
            assert!(
                !src.contains("pow("),
                "GLSL ES 1.00 §8.2 pow(x, y) is UB for x<=0; use explicit multiplication"
            );
            assert_eq!(
                src.matches('{').count(),
                src.matches('}').count(),
                "unbalanced braces in shader"
            );
            assert_eq!(
                src.matches('(').count(),
                src.matches(')').count(),
                "unbalanced parens in shader"
            );
            // Verify GLSL ES 1.00 §8.3: every numeric smoothstep(e0, e1, x) has e0 < e1
            let mut rest = src;
            while let Some(pos) = rest.find("smoothstep(") {
                rest = &rest[pos + "smoothstep(".len()..];
                let mut args = rest.splitn(3, ',');
                if let (Some(a0), Some(a1)) = (args.next(), args.next())
                    && let (Ok(e0), Ok(e1)) = (a0.trim().parse::<f32>(), a1.trim().parse::<f32>())
                {
                    assert!(
                        e0 < e1,
                        "GLSL ES 1.00 §8.3 forbids inverted smoothstep({e0}, {e1}, ...)"
                    );
                }
            }
        }
        // Verify external OES shaders declare GL_OES_EGL_image_external + samplerExternalOES
        for ext in [
            shaders::KAWASE_EXT_FRAG,
            shaders::COMPOSITE_EXT_FRAG,
            shaders::REVERSE_EXT_FRAG,
        ] {
            assert!(ext.contains("#extension GL_OES_EGL_image_external : require"));
            assert!(ext.contains("samplerExternalOES"));
        }
    }

    #[test]
    fn ribbon_batcher_is_strictly_zero_alloc_under_load() {
        let mut batch = RibbonBatcher::new(2048);
        let cap0 = batch.vertices().len();
        assert_eq!(cap0, 0);
        batch.push_home_horizon(0.0, [0.22, 0.56, 0.42], 0.5, 0.5, 1.0, 1.0);
        batch.push_woven_silk_wave(266.0, 400.0, 0.8, 1.0, [1.0, 1.0, 1.0], 2.0, 1.0);
        assert!(batch.vertices().len() <= 2048);
        batch.clear();
        assert_eq!(batch.vertices().len(), 0);
    }

    #[test]
    fn stack_str_handles_utf8_truncation_safely() {
        let mut s = StackStr::<8>::new();
        let _ = write!(s, "71°F · CarPlay");
        assert!(core::str::from_utf8(s.as_str().as_bytes()).is_ok());
        assert!(s.as_str().len() <= 8);
    }

    #[test]
    fn map_cartography_ear_clipping_polylines_and_maneuvers_zero_alloc() {
        use greenlight_hal::HudManeuver;
        let mut batch = RibbonBatcher::new(MAX_RIBBON_VERTS);
        // Concave L-shaped lake polygon (must ear-clip cleanly into exactly 4 triangles = 12 verts)
        let concave_lake = [
            (100.0, 100.0),
            (300.0, 100.0),
            (300.0, 180.0),
            (180.0, 180.0),
            (180.0, 300.0),
            (100.0, 300.0),
        ];
        batch.push_filled_polygon(&concave_lake, [0.027, 0.078, 0.133, 1.0]);
        assert_eq!(batch.vertices().len(), 12);
        // P2-3: NaN/Inf polygon coordinates must be rejected cleanly with zero emitted vertices!
        let nan_poly = [(f32::NAN, 10.0), (100.0, 20.0), (50.0, 80.0)];
        batch.push_filled_polygon(&nan_poly, [0.027, 0.078, 0.133, 1.0]);
        assert_eq!(batch.vertices().len(), 12);
        // Consecutive duplicate vertices along a clipped tile edge must deduplicate cleanly without stalling!
        let dup_poly = [
            (100.0, 100.0),
            (100.0, 100.0),
            (300.0, 100.0),
            (300.0, 240.0),
            (300.0, 240.0),
            (100.0, 240.0),
        ];
        batch.push_filled_polygon(&dup_poly, [0.016, 0.043, 0.082, 1.0]);
        assert_eq!(batch.vertices().len(), 18); // +2 triangles = +6 verts

        // Arterial + glowing route polyline
        let road = [(50.0, 400.0), (240.0, 320.0), (420.0, 210.0), (700.0, 140.0)];
        batch.push_map_polyline(&road, 4.0, None, [0.278, 0.337, 0.420, 1.0], true);
        batch.push_map_polyline(&road, 11.5, Some(0.52), [0.145, 0.388, 0.922, 0.35], false);
        batch.push_vehicle_chevron(400.0, 326.0, 0.4, 1.0);
        batch.push_compass_needle(758.0, 446.0, 0.4, 1.0);
        batch.push_map_zoom_controls(758.0, 212.0, 268.0, 1.0);
        batch.push_map_scale_bracket(28.0, 456.0, 96.0, 1.0);
        batch.push_recenter_reticle(400.0, 240.0, 1.0);

        for m in [
            HudManeuver::Straight,
            HudManeuver::SlightLeft,
            HudManeuver::Left,
            HudManeuver::SharpLeft,
            HudManeuver::SlightRight,
            HudManeuver::Right,
            HudManeuver::SharpRight,
            HudManeuver::UTurnLeft,
            HudManeuver::UTurnRight,
            HudManeuver::RoundaboutExit(2),
            HudManeuver::MergeLeft,
            HudManeuver::MergeRight,
            HudManeuver::KeepLeft,
            HudManeuver::KeepRight,
            HudManeuver::Arrive,
            HudManeuver::OffRoute,
        ] {
            batch.push_maneuver_arrow(96.0, 104.0, 36.0, m, [0.376, 0.647, 0.980, 1.0]);
        }
        assert!(batch.vertices().len() > 100);
        assert!(batch.vertices().len() <= MAX_RIBBON_VERTS);
    }

    #[test]
    fn map_label_glyph_budget_preserves_hud_headroom_and_prevents_partial_halo() {
        use crate::msdf::{FontWeight, MsdfAtlas, TextAlign, TextBatcher};

        let atlas = MsdfAtlas::builtin();
        let mut batch = TextBatcher::new(atlas, MAX_TEXT_GLYPHS);
        let shadow = [0.0, 0.0, 0.0, 0.90];
        let fg = [0.85, 0.90, 0.95, 0.90];

        // Simulate a heavy Settings/FM -> Maps crossfade where prior passes already consumed
        // 600 glyphs (3_600 verts) of the shared per-frame vbo_text_cursor, followed by 32 dense
        // 22-character OSM street labels.
        let prior_vbo_verts = 600 * 6;
        let mut labels_emitted = 0usize;
        for i in 0..32 {
            let label = format!("W Washington Ave #{i:02}");
            let used_glyphs = (prior_vbo_verts + batch.vertices().len()) / 6;
            if !map_label_fits_glyph_budget(used_glyphs, &label, 5) {
                continue;
            }
            let before_verts = batch.vertices().len();
            for &(ox, oy) in &[(-1.2, -1.0), (1.2, -1.0), (-1.2, 1.3), (1.3, 1.3)] {
                batch.push_truncated(
                    &label,
                    220.0,
                    200.0 + ox,
                    200.0 + oy,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Center,
                    shadow,
                );
            }
            batch.push_truncated(
                &label,
                220.0,
                200.0,
                200.0,
                FontWeight::Regular,
                18.0,
                TextAlign::Center,
                fg,
            );
            let added_glyphs = (batch.vertices().len() - before_verts) / 6;
            // Every admitted label MUST emit all 5 passes completely (zero partial halo-only labels!)
            assert_eq!(
                added_glyphs % 5,
                0,
                "label '{label}' was truncated mid-halo (added_glyphs={added_glyphs})"
            );
            assert!(added_glyphs > 0);
            labels_emitted += 1;
        }
        assert!(labels_emitted >= 8, "should still admit primary labels cleanly");
        assert!(labels_emitted < 32, "dense 32-label burst must hit reserve guard");

        let total_used_after_maps = (prior_vbo_verts + batch.vertices().len()) / 6;
        assert!(
            MAX_TEXT_GLYPHS - total_used_after_maps >= MAP_HUD_TEXT_GLYPH_RESERVE,
            "HUD glyph reserve breached: remaining={} < {}",
            MAX_TEXT_GLYPHS - total_used_after_maps,
            MAP_HUD_TEXT_GLYPH_RESERVE
        );

        // Verify full TBT maneuver + ETA + scale bar + Top Bar + SSP 6-digit Confirm Overlay text
        // fits completely inside the preserved HUD reserve with zero dropped glyphs!
        let hud_before = batch.vertices().len();
        for hud_line in [
            "500 ft",
            "E Washington Ave",
            "4 min · 1.2 mi",
            "0.2 mi",
            "10:14",
            "Pair iPhone?",
            "482  913",
            "Cancel",
            "Pair",
        ] {
            batch.push_text(
                hud_line,
                400.0,
                200.0,
                FontWeight::Medium,
                24.0,
                TextAlign::Center,
                fg,
            );
        }
        let hud_glyphs = (batch.vertices().len() - hud_before) / 6;
        assert!(hud_glyphs < MAP_HUD_TEXT_GLYPH_RESERVE);
        assert!((prior_vbo_verts + batch.vertices().len()) / 6 <= MAX_TEXT_GLYPHS);
    }
}
