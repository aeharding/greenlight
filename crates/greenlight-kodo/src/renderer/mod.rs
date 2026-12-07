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
#[cfg(any(test, feature = "preview"))]
mod demo_textures;
pub mod geometry;
pub mod gl;
mod home;
mod lazy_gl;
mod maps;
mod overlays;
mod settings;
pub mod shaders;
mod standby;

#[cfg(test)]
mod tests;

#[cfg(any(test, feature = "preview"))]
pub use demo_textures::{fill_demo_carplay_rgba, fill_demo_reverse_rgba};

use core::ffi::c_void;
use core::fmt::Write;
use core::mem::size_of;

use lazy_gl::LazySlot;

use crate::msdf::{FontWeight, MsdfAtlas, TextAlign, TextBatcher, TextVertex};
use crate::renderer::geometry::{smoothstep, RibbonBatcher, RibbonVertex, StackStr};
use crate::renderer::gl::*;
use crate::state::{KodoEngine, KodoFrameState, LifecycleOpState, FIRST_BOOT_USB_NOTICE};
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

#[derive(Clone, Copy)]
struct FboTarget {
    fbo: GLuint,
    tex: GLuint,
    w: GLsizei,
    h: GLsizei,
}

#[derive(Clone, Copy)]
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

#[derive(Clone, Copy)]
struct KawaseProgram {
    prog: GLuint,
    u_tex: GLint,
    u_half_pixel: GLint,
    u_offset: GLint,
    u_sat: GLint,
    u_flip_y: GLint,
    u_vib_gain: GLint,
}

#[derive(Clone, Copy)]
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

#[derive(Clone, Copy)]
struct ReverseExtProgram {
    prog: GLuint,
    u_rev_tex: GLint,
}

#[derive(Clone, Copy)]
struct RibbonProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_feather: GLint,
    u_feather_bot: GLint,
}

#[derive(Clone, Copy)]
struct MercuryProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_dot_pos: GLint,
    u_col_a: GLint,
    u_alpha: GLint,
    u_day_boost: GLint,
}

#[derive(Clone, Copy)]
struct VolVeilProgram {
    prog: GLuint,
    u_blur_tex: GLint,
    u_alpha: GLint,
    u_use_blur: GLint,
}

#[derive(Clone, Copy)]
struct MsdfProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_atlas: GLint,
    u_feather: GLint,
    u_feather_bot: GLint,
}

/// Visual rendering mode for the FMVSS 111 Reverse screen (Drive #3, zero new shaders).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum ReverseVisualMode {
    /// Camera video is locked and fading in (`0.0 < alpha < 1.0`, draw `(1 - alpha)` obsidian veil)
    /// or fully settled (`alpha >= 0.999`, zero extra veil draw call).
    LiveVideo { alpha: f32 },
    /// OEM camera is warming up (`<= 1.5 s`): pure `#000000` obsidian + `'R'` badge & silk guides,
    /// suppressing the harsh `"Camera Signal Unavailable"` notice.
    WarmingUpBlack,
    /// Signal unavailable (`> 1.5 s` timeout or capture process absent/dead): pure `#000000` obsidian,
    /// zero guides, calm `"Camera Signal Unavailable / Check surroundings directly"` notice.
    SignalUnavailable,
}

#[inline]
pub(super) fn reverse_visual_mode(f: &KodoFrameState) -> ReverseVisualMode {
    if f.camera_signal_live {
        let alpha = f.reverse_video_alpha.clamp(0.0, 1.0);
        if alpha > 0.001 {
            ReverseVisualMode::LiveVideo { alpha }
        } else {
            ReverseVisualMode::WarmingUpBlack
        }
    } else if f.reverse_signal_unavailable || !f.camera_warming_up {
        ReverseVisualMode::SignalUnavailable
    } else {
        ReverseVisualMode::WarmingUpBlack
    }
}

/// Returns `true` when the entire 800x480 frame is mathematically pure `#000000` obsidian
/// (e.g. cold-boot Frame 0 with `arm_cold_boot_reveal()` or fully asleep) so we can clear
/// directly with 0 GLSL shader compiles, 0 FBOs, and 0 draw calls (`#43`).
#[inline]
pub(super) fn is_pure_black_frame(f: &KodoFrameState) -> bool {
    f.rev_w <= 0.5
        && f.wake <= 0.001
        && f.cp_w <= 0.001
        && f.vol_alpha <= 0.015
        && (f.confirm_w <= 0.01 || f.confirm_active.is_none())
        && matches!(f.lifecycle_op_visible, LifecycleOpState::Idle)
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
    atlas: &'static MsdfAtlas,
    profile_init: bool,
    all_warmed: bool,

    vs_fullscreen: LazySlot<GLuint>,
    mist: LazySlot<MistProgram>,
    kawase: LazySlot<KawaseProgram>,
    kawase_ext: LazySlot<KawaseProgram>,
    composite: LazySlot<CompositeProgram>,
    composite_ext: LazySlot<CompositeProgram>,
    reverse_ext: LazySlot<ReverseExtProgram>,
    ribbon_prog: LazySlot<RibbonProgram>,
    mercury: LazySlot<MercuryProgram>,
    vol_veil: LazySlot<VolVeilProgram>,
    msdf_prog: LazySlot<MsdfProgram>,

    fbo_mist: LazySlot<FboTarget>,
    fbo_blur_abc: LazySlot<(FboTarget, FboTarget, FboTarget)>,

    tex_msdf: LazySlot<GLuint>,
    tex_carplay: GLuint,
    tex_carplay_full: bool,
    tex_reverse: GLuint,
    tex_reverse_full: bool,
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
    /// Initialize lightweight static/streaming VBOs and 1x1 opaque black placeholder textures
    /// (`< 2 ms` on Vivante GC2000). All GLSL ES 1.00 shaders, FBOs, and the 1024x512 MSDF atlas
    /// initialize lazily on first use or via incremental post-boot `warm_next_deferred()` (`#43`).
    pub fn new(gl: Gl, atlas: &'static MsdfAtlas) -> Result<Self, String> {
        let profile = std::env::var_os("GREENLIGHT_KODO_PROFILE_INIT").is_some();
        let t_all = std::time::Instant::now();

        // 1x1 opaque black placeholder textures (<0.05 ms instead of 26.7 ms for 2x 800x480!).
        // FMVSS 111 safety rule: NEVER default live Reverse to synthetic demo imagery!
        // Upgraded to 800x480 lazily only if CPU `upload_*_rgba()` or `seed_demo_textures()` runs.
        let black_px: [u8; 4] = [0, 0, 0, 255];
        let tex_carplay = create_rgba_texture(&gl, 1, 1, &black_px);
        let tex_reverse = create_rgba_texture(&gl, 1, 1, &black_px);

        // Pre-allocate static & dynamic VBOs ONCE at boot (~0.49 ms)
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
        if profile {
            println!(
                "KODO_PROFILE_RESOURCES: mode=lazy_init tex_black_1x1+vbos={:.2}ms shaders_compiled=0",
                t_all.elapsed().as_secs_f64() * 1000.0
            );
        }

        Ok(Self {
            gl,
            atlas,
            profile_init: profile,
            all_warmed: false,
            vs_fullscreen: LazySlot::Uninit,
            mist: LazySlot::Uninit,
            kawase: LazySlot::Uninit,
            kawase_ext: LazySlot::Uninit,
            composite: LazySlot::Uninit,
            composite_ext: LazySlot::Uninit,
            reverse_ext: LazySlot::Uninit,
            ribbon_prog: LazySlot::Uninit,
            mercury: LazySlot::Uninit,
            vol_veil: LazySlot::Uninit,
            msdf_prog: LazySlot::Uninit,
            fbo_mist: LazySlot::Uninit,
            fbo_blur_abc: LazySlot::Uninit,
            tex_msdf: LazySlot::Uninit,
            tex_carplay,
            tex_carplay_full: false,
            tex_reverse,
            tex_reverse_full: false,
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
            if self.tex_carplay_full {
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
            } else {
                (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA as GLint,
                    SCREEN_W as GLsizei,
                    SCREEN_H as GLsizei,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    rgba.as_ptr() as *const c_void,
                );
                self.tex_carplay_full = true;
            }
        }
    }

    /// Reset CarPlay underlay texture back to 1x1 pure opaque black and clear external OES binding
    /// on disconnect/Stopped so zero stale frame ever lingers (`#43`). Zero heap allocations.
    pub fn reset_carplay_to_black(&mut self) {
        self.external_carplay_tex = None;
        self.blur_valid = false;
        if self.tex_carplay_full {
            let black_px: [u8; 4] = [0, 0, 0, 255];
            unsafe {
                (self.gl.active_texture)(GL_TEXTURE0);
                (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
                (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA as GLint,
                    1,
                    1,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    black_px.as_ptr() as *const c_void,
                );
            }
            self.tex_carplay_full = false;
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
            if self.tex_reverse_full {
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
            } else {
                (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA as GLint,
                    SCREEN_W as GLsizei,
                    SCREEN_H as GLsizei,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    rgba.as_ptr() as *const c_void,
                );
                self.tex_reverse_full = true;
            }
        }
    }

    /// Reset Reverse camera texture back to 1x1 pure opaque black in `< 0.05 ms` (FMVSS 111:
    /// zero stale frozen camera frame, zero 1.54 MiB CPU clear or GPU upload).
    pub fn reset_reverse_to_black(&mut self) {
        self.external_reverse_tex = None;
        if self.tex_reverse_full {
            let black_px: [u8; 4] = [0, 0, 0, 255];
            unsafe {
                (self.gl.active_texture)(GL_TEXTURE0);
                (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_reverse);
                (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA as GLint,
                    1,
                    1,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    black_px.as_ptr() as *const c_void,
                );
            }
            self.tex_reverse_full = false;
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
    /// Compiled only under `#[cfg(any(test, feature = "preview"))]` so production automotive builds
    /// cannot link or display synthetic camera imagery.
    #[cfg(any(test, feature = "preview"))]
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
        // COLD-BOOT / SLEEP ZERO-SHADER PURE #000000 FAST-PATH (#43)
        // Guarantees Frame 0 + drmModeSetCrtc finishes in <= 150 ms on GC2000
        // with 0 GLSL shader compiles, 0 FBOs, and zero TN-LVDS modeset flash!
        // Never triggers when Reverse, CarPlay, Volume, or Confirm is active.
        // ------------------------------------------------------------------
        if is_pure_black_frame(f) {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                (gl.clear)(GL_COLOR_BUFFER_BIT);
            }
            return;
        }

        // ------------------------------------------------------------------
        // SAFETY FAST-PATH (FMVSS 111): Instant 0ms Reverse Camera Cut
        // Preempts CarPlay Standby, BT Pairing, and ALL Confirmation Overlays at 0 ms!
        // Drive #3: Crisp 150 ms cubic ease-out fade-in from pure #000000 obsidian on lock
        // (0 new shaders!) while suppressing "Camera Signal Unavailable" during <= 1.5 s warm-up.
        // ------------------------------------------------------------------
        if f.rev_w > 0.5 {
            let rev_mode = reverse_visual_mode(f);
            let live_video_drawn = matches!(rev_mode, ReverseVisualMode::LiveVideo { .. });
            if live_video_drawn {
                if f.vol_alpha > 0.015 {
                    let (rev_src, rev_ext) =
                        self.external_reverse_tex.unwrap_or((self.tex_reverse, false));
                    self.run_kawase_pyramid(rev_src, rev_ext, self.tex_reverse, 1.0, 0.0);
                    // Reverse overwrote fbo_blur_b — force immediate CarPlay re-blur on exit!
                    self.blur_valid = false;
                    self.last_stats.kawase_ran = true;
                }
                self.draw_base_composite(f, target_fbo);
            } else {
                // Pure #000000 obsidian during <= 1.5 s warm-up OR degraded no-signal path (P2-1):
                // unconditionally clear target_fbo and skip draw_base_composite so a stale zero-copy
                // external camera EGLImage can NEVER bleed!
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

            match rev_mode {
                ReverseVisualMode::LiveVideo { alpha } => {
                    // Crisp 150 ms ease-out fade-in using a single zero-shader obsidian veil
                    // beneath the silk guides (0 extra geometry once settled at alpha >= 0.999!).
                    if alpha < 0.999 {
                        let veil_a = (1.0 - alpha).clamp(0.0, 1.0);
                        self.ribbons.push_gradient_rect(
                            0.0,
                            0.0,
                            SCREEN_W as f32,
                            SCREEN_H as f32,
                            [0.0, 0.0, 0.0, veil_a],
                            [0.0, 0.0, 0.0, veil_a],
                        );
                    }
                    if f.reverse_guides_on {
                        let eff_steer = if f.has_live_steering { f.steer_deg } else { 0.0 };
                        self.ribbons.push_reverse_silk_guides(eff_steer);
                    }
                }
                ReverseVisualMode::WarmingUpBlack => {
                    // OEM camera power-up (<= 1.5 s): pure #000000 obsidian + calm silk guides & 'R'
                    // badge; suppress the harsh "Camera Signal Unavailable" banner while locking!
                    if f.reverse_guides_on {
                        let eff_steer = if f.has_live_steering { f.steer_deg } else { 0.0 };
                        self.ribbons.push_reverse_silk_guides(eff_steer);
                    }
                }
                ReverseVisualMode::SignalUnavailable => {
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
                self.draw_volume_layer(f, live_video_drawn);
            }
            return;
        }

        // ------------------------------------------------------------------
        // PASS 8c: PURE-OBSIDIAN STEP-3 LIFECYCLE OP SCREEN (#55)
        // Pure #000000 100% obsidian veil for Uninstall / USB Update / Dual-Boot
        // Progress, Complete, and Fail-Closed Cancel screens.
        // Strictly BELOW FMVSS 111 Reverse (0 ms Reverse preempts unconditionally!).
        // ------------------------------------------------------------------
        if !matches!(f.lifecycle_op_visible, LifecycleOpState::Idle) {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                (gl.clear)(GL_COLOR_BUFFER_BIT);
            }
            let day_boost = 1.0 + 0.25 * f.day_w;
            self.draw_lifecycle_op_overlay(f, day_boost);
            if f.vol_alpha * f.wake_text > 0.015 {
                self.draw_volume_layer(f, false);
            }
            if f.night_scrim_alpha > 0.002 {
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
            return;
        }

        // ------------------------------------------------------------------
        // PASS 1 & 2: Quarter-res Mist + Dual-Kawase Blur over Live CarPlay
        // Skip Mist + Base Composite when wake <= 0.18 with no CarPlay underlay:
        // both MIST_FRAG (mistVis == 0.0) and COMPOSITE_FRAG output exact #000000,
        // so clearing directly keeps early wake-spark frames shader-light (#43)!
        // ------------------------------------------------------------------
        let mist_vis = smoothstep(0.18, 0.96, f.wake);
        let cp_underlay_vis = f.cp_w.max(f.cp_bg_vis * f.wake);
        let cp_underlay_now = cp_underlay_vis > 0.015;
        if cp_underlay_now && !self.prev_cp_underlay_vis {
            self.blur_valid = false;
        }
        self.prev_cp_underlay_vis = cp_underlay_now;

        let settled_opaque_maps = f.maps_w >= 0.995 && f.wake >= 0.96 && f.vol_alpha <= 0.015;
        let pure_black_backdrop = !cp_underlay_now && mist_vis <= 0.0;
        if f.cp_w < 0.999 && !settled_opaque_maps && !pure_black_backdrop {
            self.run_mist_pass(f);
        }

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
        if settled_opaque_maps || pure_black_backdrop {
            let gl = &self.gl;
            let (bg_r, bg_g, bg_b) = if settled_opaque_maps && f.map.pack_loaded {
                (
                    day_mix(0.0, 0.055, f.day_w),
                    day_mix(0.0, 0.075, f.day_w),
                    day_mix(0.0, 0.106, f.day_w),
                )
            } else {
                (0.0, 0.0, 0.0)
            };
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
        let bottom_notice = if !f.status_notice.is_empty() {
            Some(f.status_notice.as_str())
        } else if f.first_boot_notice_visible {
            Some(FIRST_BOOT_USB_NOTICE)
        } else {
            None
        };
        if let Some(notice) = bottom_notice
            && f.wake_text > 0.015
            && f.vol_alpha < 0.05
            && f.confirm_w < 0.05
            && f.cp_w < 0.5
            && f.rev_w <= 0.0
        {
            self.ribbons.clear();
            self.text.clear();
            // Soft feathered obsidian bottom edge when over Settings valley rows so the notice
            // never visually competes with a peeking 5th row at y=456 (zero box/pill!).
            if f.screen_w[1] > 0.15 {
                let scrim_a = (0.94 * f.wake_text * f.screen_w[1]).clamp(0.0, 0.94);
                self.ribbons.push_gradient_rect(
                    0.0,
                    412.0,
                    SCREEN_W as f32,
                    SCREEN_H as f32,
                    [0.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, scrim_a],
                );
                self.flush_ribbons(&ORTHO_800X480, false);
            }
            self.text.push_truncated(
                notice,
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
        let count = self
            .ribbons
            .vertices()
            .len()
            .min(MAX_RIBBON_VERTS.saturating_sub(self.vbo_ribbon_cursor));
        if count == 0 {
            return;
        }
        let Some(ribbon_prog) = self.ensure_ribbon() else {
            return;
        };
        let verts = self.ribbons.vertices();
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
            (gl.use_program)(ribbon_prog.prog);
            (gl.uniform_matrix_4fv)(ribbon_prog.u_mvp, 1, GL_FALSE, mvp.as_ptr());
            if feather {
                (gl.uniform_4f)(ribbon_prog.u_feather, 1.0, 130.0, 161.0, 424.0);
                (gl.uniform_2f)(ribbon_prog.u_feather_bot, 458.0, 476.0);
            } else {
                (gl.uniform_4f)(ribbon_prog.u_feather, 0.0, 0.0, 0.0, 0.0);
                (gl.uniform_2f)(ribbon_prog.u_feather_bot, 0.0, 0.0);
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
        let count = self
            .text
            .vertices()
            .len()
            .min(MAX_TEXT_VERTS.saturating_sub(self.vbo_text_cursor));
        if count == 0 {
            return;
        }
        let Some(msdf_prog) = self.ensure_msdf() else {
            return;
        };
        let Some(tex_msdf) = self.ensure_tex_msdf() else {
            return;
        };
        let verts = self.text.vertices();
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
            (gl.use_program)(msdf_prog.prog);
            (gl.uniform_matrix_4fv)(msdf_prog.u_mvp, 1, GL_FALSE, mvp.as_ptr());
            (gl.active_texture)(GL_TEXTURE0);
            (gl.bind_texture)(GL_TEXTURE_2D, tex_msdf);
            (gl.uniform_1i)(msdf_prog.u_atlas, 0);
            if feather {
                (gl.uniform_4f)(msdf_prog.u_feather, 1.0, 130.0, 161.0, 424.0);
                (gl.uniform_2f)(msdf_prog.u_feather_bot, 458.0, 476.0);
            } else {
                (gl.uniform_4f)(msdf_prog.u_feather, 0.0, 0.0, 0.0, 0.0);
                (gl.uniform_2f)(msdf_prog.u_feather_bot, 0.0, 0.0);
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
            let mut fbos = [0u32; 4];
            let mut fbo_n = 0usize;
            let mut texs = [0u32; 7];
            let mut tex_n = 0usize;
            if let Some(m) = self.fbo_mist.get() {
                fbos[fbo_n] = m.fbo;
                fbo_n += 1;
                texs[tex_n] = m.tex;
                tex_n += 1;
            }
            if let Some((a, b, c)) = self.fbo_blur_abc.get() {
                for target in [a, b, c] {
                    fbos[fbo_n] = target.fbo;
                    fbo_n += 1;
                    texs[tex_n] = target.tex;
                    tex_n += 1;
                }
            }
            if let Some(t) = self.tex_msdf.get() {
                texs[tex_n] = t;
                tex_n += 1;
            }
            texs[tex_n] = self.tex_carplay;
            tex_n += 1;
            texs[tex_n] = self.tex_reverse;
            tex_n += 1;

            if fbo_n > 0 {
                (gl.delete_framebuffers)(fbo_n as GLsizei, fbos.as_ptr());
            }
            (gl.delete_textures)(tex_n as GLsizei, texs.as_ptr());
            let vbos = [
                self.vbo_fs_quad,
                self.vbo_mercury_quad,
                self.vbo_vol_strip,
                self.vbo_ribbon,
                self.vbo_text,
            ];
            (gl.delete_buffers)(vbos.len() as GLsizei, vbos.as_ptr());
            if let Some(p) = self.mist.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.kawase.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.kawase_ext.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.composite.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.composite_ext.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.reverse_ext.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.ribbon_prog.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.mercury.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.vol_veil.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.msdf_prog.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(vs) = self.vs_fullscreen.get() {
                (gl.delete_shader)(vs);
            }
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
