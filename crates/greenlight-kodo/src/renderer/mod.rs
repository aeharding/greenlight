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
use crate::state::{KodoEngine, KodoFrameState, LifecycleOpState, Screen, FIRST_BOOT_USB_NOTICE};
use crate::{SCREEN_H, SCREEN_W};
use greenlight_maps::ViewportFrame;

const MIST_W: GLsizei = 160;
const MIST_H: GLsizei = 96;
const BLUR_A_W: GLsizei = 200;
const BLUR_A_H: GLsizei = 120;
const BLUR_B_W: GLsizei = 100;
const BLUR_B_H: GLsizei = 60;
const BLUR_C_W: GLsizei = 50;
const BLUR_C_H: GLsizei = 30;

const MAX_RIBBON_VERTS: usize = 65_536;
const MAX_TEXT_GLYPHS: usize = 2_048;
const MAX_TEXT_VERTS: usize = MAX_TEXT_GLYPHS * 6;

/// Triple-buffered per-flush lazy-grow streaming VBO ring eliminates BOTH:
/// 1. Drive #3's 2.68 MiB/frame (`161 MiB/s`) `glBufferData(NULL)` CMA/GEM VBO orphaning, AND
/// 2. Drive #4's +5–6 ms Mesa 24.0.9 `etnaviv` `valid_buffer_range` intra-frame BO aliasing stall
///    (where flush #2 Top Bar wrote to `offset > 0` of flush #1's VBO, triggering a synchronous
///    mid-frame `etna_flush()` + `etna_bo_cpu_prep()` GPU drain!).
///
/// Every flush within a frame writes at offset `0` into its own dedicated VBO slot
/// `vbos[frame_slot][flush_idx]` that is 3 VSyncs (~50 ms) old and guaranteed GPU-idle.
const VBO_RING_LEN: usize = 3;
const MAX_FLUSHES_PER_FRAME: usize = 8;
const INIT_PRIMARY_RIBBON_VBO_VERTS: usize = 8_192;
const INIT_SECONDARY_RIBBON_VBO_VERTS: usize = 1_024;
const INIT_PRIMARY_TEXT_VBO_VERTS: usize = 1_024;
const INIT_SECONDARY_TEXT_VBO_VERTS: usize = 512;

#[derive(Clone, Copy, PartialEq, Eq)]
enum TextureStorage {
    Black1x1,
    FullRgba,
    FullBgra,
    Rgb565 { w: u32, h: u32 },
}

struct StreamingVboRing {
    vbos: [[GLuint; MAX_FLUSHES_PER_FRAME]; VBO_RING_LEN],
    caps: [[usize; MAX_FLUSHES_PER_FRAME]; VBO_RING_LEN],
    primary_init_verts: usize,
    secondary_init_verts: usize,
    max_verts: usize,
    slot: usize,
    flush_idx: usize,
    frame_verts: usize,
}

impl StreamingVboRing {
    fn new(
        gl: &Gl,
        primary_init_verts: usize,
        secondary_init_verts: usize,
        max_verts: usize,
    ) -> Self {
        // Generate VBO names once at boot (<0.05 ms, 0 bytes CMA until each flush slot is used!).
        let mut flat = [0u32; VBO_RING_LEN * MAX_FLUSHES_PER_FRAME];
        unsafe {
            (gl.gen_buffers)(flat.len() as GLsizei, flat.as_mut_ptr());
        }
        let mut vbos = [[0u32; MAX_FLUSHES_PER_FRAME]; VBO_RING_LEN];
        for (f, row) in vbos.iter_mut().enumerate() {
            let base = f * MAX_FLUSHES_PER_FRAME;
            row.copy_from_slice(&flat[base..base + MAX_FLUSHES_PER_FRAME]);
        }
        Self {
            vbos,
            caps: [[0; MAX_FLUSHES_PER_FRAME]; VBO_RING_LEN],
            primary_init_verts: primary_init_verts.min(max_verts),
            secondary_init_verts: secondary_init_verts.min(max_verts),
            max_verts,
            slot: 0,
            flush_idx: 0,
            frame_verts: 0,
        }
    }

    #[inline]
    fn begin_frame(&mut self) {
        self.slot = (self.slot + 1) % VBO_RING_LEN;
        self.flush_idx = 0;
        self.frame_verts = 0;
    }

    #[inline]
    pub(super) fn frame_verts(&self) -> usize {
        self.frame_verts
    }

    /// Reserve a dedicated per-flush VBO at offset `0` in the current frame's ring slot.
    /// Steady-state frames emit ZERO `glBufferData` calls and ZERO intra-frame VBO aliases;
    /// each flush slot allocates lazily on first use and grows power-of-two only on denser bursts.
    fn reserve_slice(
        &mut self,
        gl: &Gl,
        count: usize,
        elem_bytes: usize,
    ) -> (GLuint, usize, usize) {
        let remaining = self.max_verts.saturating_sub(self.frame_verts);
        let want = count.min(remaining);
        if want == 0 {
            return (0, 0, 0);
        }
        let slot = self.slot;
        let overflow = self.flush_idx >= MAX_FLUSHES_PER_FRAME;
        let fidx = self.flush_idx.min(MAX_FLUSHES_PER_FRAME - 1);
        let vbo = self.vbos[slot][fidx];
        let min_init = if fidx == 0 {
            self.primary_init_verts
        } else {
            self.secondary_init_verts
        };
        if overflow || want > self.caps[slot][fidx] {
            let new_cap = want
                .next_power_of_two()
                .max(min_init)
                .max(self.caps[slot][fidx])
                .min(self.max_verts);
            unsafe {
                (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
                (gl.buffer_data)(
                    GL_ARRAY_BUFFER,
                    (new_cap * elem_bytes) as GLsizeiptr,
                    core::ptr::null(),
                    GL_STREAM_DRAW,
                );
            }
            self.caps[slot][fidx] = new_cap;
        }
        let take = want.min(self.caps[slot][fidx]);
        self.flush_idx = self.flush_idx.saturating_add(1);
        self.frame_verts += take;
        (vbo, 0, take)
    }

    unsafe fn delete(&self, gl: &Gl) {
        for row in &self.vbos {
            unsafe {
                (gl.delete_buffers)(row.len() as GLsizei, row.as_ptr());
            }
        }
    }
}

/// Resolve `(internalformat, format)` for direct zero-swizzle `0xAARRGGBB` (`[B, G, R, A]`) uploads.
/// - GLES 2.0 (`GL_EXT_texture_format_BGRA8888`): `internalformat` MUST match `GL_BGRA_EXT`.
/// - Desktop OpenGL 2.1 (macOS CGL / GLX): `internalformat` MUST be `GL_RGBA`, `format = GL_BGRA_EXT`.
#[inline]
pub(super) fn bgra_upload_formats(is_gles: bool, has_bgra_ext: bool) -> Option<(GLint, GLenum)> {
    if !cfg!(target_endian = "little") || !has_bgra_ext {
        return None;
    }
    if is_gles {
        Some((GL_BGRA_EXT as GLint, GL_BGRA_EXT))
    } else {
        Some((GL_RGBA as GLint, GL_BGRA_EXT))
    }
}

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
    u_rev_alpha: GLint,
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
    f.screen != Screen::Reverse
        && f.rev_w <= 0.001
        && f.reverse_entry_veil_alpha <= 0.001
        && f.wake <= 0.001
        && (f.cp_w <= 0.001 || !f.awake)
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
    tex_carplay_storage: TextureStorage,
    /// Double-buffered ping-pong Reverse camera textures so `glTexSubImage2D` ALWAYS uploads into
    /// the inactive BO (never stalling on the texture GC2000 sampled on frame `N-1`).
    tex_reverse: [GLuint; 2],
    tex_reverse_storage: [TextureStorage; 2],
    tex_reverse_active: usize,
    external_carplay_tex: Option<(GLuint, bool)>,
    external_reverse_tex: Option<(GLuint, bool)>,

    vbo_fs_quad: GLuint,
    vbo_mercury_quad: GLuint,
    vbo_vol_strip: GLuint,
    vbo_ribbon_ring: StreamingVboRing,
    vbo_text_ring: StreamingVboRing,

    // GC2000 60.0 FPS Home bokeh cache: runs 4-pass Kawase ONLY when a live CarPlay surface
    // exists AND has either invalidated or received a fresh frame (<= 20 Hz on settled Home,
    // 0 Hz when static or 1x1 black placeholder!).
    // `retained_cp_blur` keeps the last blurred CarPlay frame alive in `fbo_blur_b` across
    // transient H.264 stream pauses (CarPlay -> Home/Reverse) while session stays connected.
    blur_valid: bool,
    retained_cp_blur: bool,
    blur_vib_q: i32,
    blur_frame_skip: u8,
    prev_cp_underlay_vis: bool,
    carplay_dirty: bool,

    ribbons: RibbonBatcher,
    text: TextBatcher,
    str_buf: StackStr<128>,
    map_pts_scratch: Vec<(f32, f32)>,
    rgba_fallback_scratch: Vec<u8>,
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
        let tex_reverse = [
            create_rgba_texture(&gl, 1, 1, &black_px),
            create_rgba_texture(&gl, 1, 1, &black_px),
        ];

        // Pre-allocate static & dynamic VBOs ONCE at boot (~0.49 ms)
        let fs_verts: [f32; 8] = [-1.0, -1.0, 1.0, -1.0, -1.0, 1.0, 1.0, 1.0];
        let vbo_fs_quad = create_static_vbo(&gl, &fs_verts);

        // Tight 170x52 quad for liquid-mercury 4-stop indicator (`x=315..485, y=400..452`)
        let merc_verts: [f32; 8] = [315.0, 400.0, 485.0, 400.0, 315.0, 452.0, 485.0, 452.0];
        let vbo_mercury_quad = create_static_vbo(&gl, &merc_verts);

        // Tight 800x112 bottom strip for Volume progressive blur + scrim (`y=368..480`)
        let vol_verts: [f32; 8] = [0.0, 368.0, 800.0, 368.0, 0.0, 480.0, 800.0, 480.0];
        let vbo_vol_strip = create_static_vbo(&gl, &vol_verts);

        let vbo_ribbon_ring = StreamingVboRing::new(
            &gl,
            INIT_PRIMARY_RIBBON_VBO_VERTS,
            INIT_SECONDARY_RIBBON_VBO_VERTS,
            MAX_RIBBON_VERTS,
        );
        let vbo_text_ring = StreamingVboRing::new(
            &gl,
            INIT_PRIMARY_TEXT_VBO_VERTS,
            INIT_SECONDARY_TEXT_VBO_VERTS,
            MAX_TEXT_VERTS,
        );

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
            tex_carplay_storage: TextureStorage::Black1x1,
            tex_reverse,
            tex_reverse_storage: [TextureStorage::Black1x1; 2],
            tex_reverse_active: 0,
            external_carplay_tex: None,
            external_reverse_tex: None,
            vbo_fs_quad,
            vbo_mercury_quad,
            vbo_vol_strip,
            vbo_ribbon_ring,
            vbo_text_ring,
            blur_valid: false,
            retained_cp_blur: false,
            blur_vib_q: -1,
            blur_frame_skip: 0,
            prev_cp_underlay_vis: false,
            carplay_dirty: false,
            ribbons: RibbonBatcher::new(MAX_RIBBON_VERTS),
            text: TextBatcher::new(atlas, MAX_TEXT_GLYPHS),
            str_buf: StackStr::new(),
            map_pts_scratch: Vec::with_capacity(512),
            rgba_fallback_scratch: Vec::new(),
            last_stats: FrameDrawStats::default(),
        })
    }

    pub fn gl(&self) -> &Gl {
        &self.gl
    }

    pub fn last_stats(&self) -> FrameDrawStats {
        self.last_stats
    }

    #[inline]
    pub(super) fn has_sharp_carplay_surface(&self) -> bool {
        self.external_carplay_tex.is_some() || self.tex_carplay_storage != TextureStorage::Black1x1
    }

    #[inline]
    pub(super) fn has_live_carplay_surface(&self) -> bool {
        self.has_sharp_carplay_surface() || self.retained_cp_blur
    }

    /// Capture the current live CarPlay texture into the renderer-owned 100x60 Kawase blur FBO
    /// (`fbo_blur_b`) BEFORE detaching external CODA960 DMABUF textures on a transient stream stop
    /// (e.g. switching CarPlay -> Home/Reverse while the CarPlay session remains connected).
    /// Preserves the vibrant blurred CarPlay Home backdrop with ZERO leaked DMABUF FDs!
    pub fn snapshot_carplay_blur_before_detach(&mut self, day_w: f32) {
        if !self.has_sharp_carplay_surface() {
            return;
        }
        let vib_gain = 0.78 + (0.68 - 0.78) * day_w.clamp(0.0, 1.0);
        let vib_q = (vib_gain * 100.0).round() as i32;
        let (src_tex, is_ext) = self.external_carplay_tex.unwrap_or((self.tex_carplay, false));
        self.run_kawase_pyramid(src_tex, is_ext, self.tex_carplay, 1.22, vib_gain);
        self.blur_valid = true;
        self.blur_vib_q = vib_q;
        self.blur_frame_skip = 0;
        self.carplay_dirty = false;
        self.retained_cp_blur = true;
    }

    #[inline]
    pub(super) fn effective_cp_bg_vis(&self, f: &KodoFrameState) -> f32 {
        if self.has_live_carplay_surface() {
            f.cp_bg_vis
        } else {
            0.0
        }
    }

    #[inline]
    pub(super) fn active_reverse_tex(&self) -> GLuint {
        self.tex_reverse[self.tex_reverse_active]
    }

    /// Upload a new 800x480 RGBA8 CarPlay frame (desktop simulator / CPU fallback path).
    pub fn upload_carplay_rgba(&mut self, rgba: &[u8]) {
        if rgba.len() < (SCREEN_W * SCREEN_H * 4) as usize {
            return;
        }
        self.blur_valid = false;
        self.retained_cp_blur = false;
        self.carplay_dirty = true;
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
            (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
            if self.tex_carplay_storage == TextureStorage::FullRgba {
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
                self.tex_carplay_storage = TextureStorage::FullRgba;
            }
        }
    }

    /// Upload a new 800x480 `0xAARRGGBB` (`[B, G, R, A]` on little-endian) CarPlay frame directly
    /// via `GL_EXT_texture_format_BGRA8888` with ZERO CPU byte-swizzle on Vivante GC2000 etnaviv.
    pub fn upload_carplay_bgra_words(&mut self, bgra: &[u32]) {
        let pixels = (SCREEN_W * SCREEN_H) as usize;
        if bgra.len() < pixels {
            return;
        }
        if let Some((internal_fmt, fmt)) =
            bgra_upload_formats(self.gl.is_gles, self.gl.has_bgra_ext)
        {
            self.blur_valid = false;
            self.retained_cp_blur = false;
            self.carplay_dirty = true;
            unsafe {
                (self.gl.active_texture)(GL_TEXTURE0);
                (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
                (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
                if self.tex_carplay_storage == TextureStorage::FullBgra {
                    (self.gl.tex_sub_image_2d)(
                        GL_TEXTURE_2D,
                        0,
                        0,
                        0,
                        SCREEN_W as GLsizei,
                        SCREEN_H as GLsizei,
                        fmt,
                        GL_UNSIGNED_BYTE,
                        bgra.as_ptr() as *const c_void,
                    );
                } else {
                    (self.gl.tex_image_2d)(
                        GL_TEXTURE_2D,
                        0,
                        internal_fmt,
                        SCREEN_W as GLsizei,
                        SCREEN_H as GLsizei,
                        0,
                        fmt,
                        GL_UNSIGNED_BYTE,
                        bgra.as_ptr() as *const c_void,
                    );
                    self.tex_carplay_storage = TextureStorage::FullBgra;
                }
            }
            return;
        }
        self.swizzle_bgra_into_fallback(bgra);
        self.upload_carplay_fallback_scratch();
    }

    /// Reset CarPlay underlay texture back to 1x1 pure opaque black and clear external OES binding
    /// on disconnect/Stopped so zero stale frame ever lingers (`#43`). Zero heap allocations.
    pub fn reset_carplay_to_black(&mut self) {
        self.external_carplay_tex = None;
        self.blur_valid = false;
        self.retained_cp_blur = false;
        self.carplay_dirty = false;
        if self.tex_carplay_storage != TextureStorage::Black1x1 {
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
            self.tex_carplay_storage = TextureStorage::Black1x1;
        }
    }

    /// Upload a new 800x480 RGBA8 ADV7180 Reverse Camera frame into the inactive ping-pong slot.
    pub fn upload_reverse_rgba(&mut self, rgba: &[u8]) {
        if rgba.len() < (SCREEN_W * SCREEN_H * 4) as usize {
            return;
        }
        let next = self.tex_reverse_active ^ 1;
        let tex = self.tex_reverse[next];
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, tex);
            (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
            if self.tex_reverse_storage[next] == TextureStorage::FullRgba {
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
                self.tex_reverse_storage[next] = TextureStorage::FullRgba;
            }
        }
        self.tex_reverse_active = next;
    }

    /// Upload a new 800x480 `0xAARRGGBB` (`[B, G, R, A]` on little-endian) ADV7180/ADV7182 Reverse
    /// Camera frame directly via `GL_EXT_texture_format_BGRA8888` into the inactive ping-pong slot,
    /// eliminating both the 1.54 MiB scalar CPU swizzle and `etnaviv` GPU-busy texture BO stalls.
    pub fn upload_reverse_bgra_words(&mut self, bgra: &[u32]) {
        let pixels = (SCREEN_W * SCREEN_H) as usize;
        if bgra.len() < pixels {
            return;
        }
        if let Some((internal_fmt, fmt)) =
            bgra_upload_formats(self.gl.is_gles, self.gl.has_bgra_ext)
        {
            let next = self.tex_reverse_active ^ 1;
            let tex = self.tex_reverse[next];
            unsafe {
                (self.gl.active_texture)(GL_TEXTURE0);
                (self.gl.bind_texture)(GL_TEXTURE_2D, tex);
                (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
                if self.tex_reverse_storage[next] == TextureStorage::FullBgra {
                    (self.gl.tex_sub_image_2d)(
                        GL_TEXTURE_2D,
                        0,
                        0,
                        0,
                        SCREEN_W as GLsizei,
                        SCREEN_H as GLsizei,
                        fmt,
                        GL_UNSIGNED_BYTE,
                        bgra.as_ptr() as *const c_void,
                    );
                } else {
                    (self.gl.tex_image_2d)(
                        GL_TEXTURE_2D,
                        0,
                        internal_fmt,
                        SCREEN_W as GLsizei,
                        SCREEN_H as GLsizei,
                        0,
                        fmt,
                        GL_UNSIGNED_BYTE,
                        bgra.as_ptr() as *const c_void,
                    );
                    self.tex_reverse_storage[next] = TextureStorage::FullBgra;
                }
            }
            self.tex_reverse_active = next;
            return;
        }
        self.swizzle_bgra_into_fallback(bgra);
        self.upload_reverse_fallback_scratch();
    }

    /// Upload a native `width x height` 16-bit little-endian `RGB565`
    /// (`GL_RGB` / `GL_UNSIGNED_SHORT_5_6_5`) Reverse Camera frame (e.g. `720x480` = `691 KiB`,
    /// `-55%` upload/tiling bandwidth vs `800x480` BGRA8888, scaled free by GC2000's hardware
    /// bilinear sampler) directly from a byte slice into the inactive ping-pong slot.
    pub fn upload_reverse_rgb565(&mut self, width: u32, height: u32, rgb565_bytes: &[u8]) {
        if width == 0 || height == 0 || width > 2048 || height > 2048 {
            return;
        }
        let Some(needed_bytes) = (width as usize)
            .checked_mul(height as usize)
            .and_then(|px| px.checked_mul(2))
        else {
            return;
        };
        if rgb565_bytes.len() < needed_bytes {
            return;
        }
        let next = self.tex_reverse_active ^ 1;
        let tex = self.tex_reverse[next];
        let target = TextureStorage::Rgb565 {
            w: width,
            h: height,
        };
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, tex);
            (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 2);
            if self.tex_reverse_storage[next] == target {
                (self.gl.tex_sub_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    0,
                    0,
                    width as GLsizei,
                    height as GLsizei,
                    GL_RGB,
                    GL_UNSIGNED_SHORT_5_6_5,
                    rgb565_bytes.as_ptr() as *const c_void,
                );
            } else {
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGB as GLint,
                    width as GLsizei,
                    height as GLsizei,
                    0,
                    GL_RGB,
                    GL_UNSIGNED_SHORT_5_6_5,
                    rgb565_bytes.as_ptr() as *const c_void,
                );
                self.tex_reverse_storage[next] = target;
            }
        }
        self.tex_reverse_active = next;
    }

    fn swizzle_bgra_into_fallback(&mut self, bgra: &[u32]) {
        let needed = (SCREEN_W * SCREEN_H * 4) as usize;
        if self.rgba_fallback_scratch.len() < needed {
            self.rgba_fallback_scratch.resize(needed, 0);
        }
        let pixels = (SCREEN_W * SCREEN_H) as usize;
        let (rgba_chunks, _) = self.rgba_fallback_scratch[..needed].as_chunks_mut::<4>();
        for (&px, out) in bgra.iter().take(pixels).zip(rgba_chunks.iter_mut()) {
            out[0] = ((px >> 16) & 0xff) as u8;
            out[1] = ((px >> 8) & 0xff) as u8;
            out[2] = (px & 0xff) as u8;
            out[3] = 0xff;
        }
    }

    fn upload_carplay_fallback_scratch(&mut self) {
        self.blur_valid = false;
        self.retained_cp_blur = false;
        self.carplay_dirty = true;
        let ptr = self.rgba_fallback_scratch.as_ptr() as *const c_void;
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_carplay);
            (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
            if self.tex_carplay_storage == TextureStorage::FullRgba {
                (self.gl.tex_sub_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    0,
                    0,
                    SCREEN_W as GLsizei,
                    SCREEN_H as GLsizei,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    ptr,
                );
            } else {
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA as GLint,
                    SCREEN_W as GLsizei,
                    SCREEN_H as GLsizei,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    ptr,
                );
                self.tex_carplay_storage = TextureStorage::FullRgba;
            }
        }
    }

    fn upload_reverse_fallback_scratch(&mut self) {
        let next = self.tex_reverse_active ^ 1;
        let tex = self.tex_reverse[next];
        let ptr = self.rgba_fallback_scratch.as_ptr() as *const c_void;
        unsafe {
            (self.gl.active_texture)(GL_TEXTURE0);
            (self.gl.bind_texture)(GL_TEXTURE_2D, tex);
            (self.gl.pixel_store_i)(GL_UNPACK_ALIGNMENT, 4);
            if self.tex_reverse_storage[next] == TextureStorage::FullRgba {
                (self.gl.tex_sub_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    0,
                    0,
                    SCREEN_W as GLsizei,
                    SCREEN_H as GLsizei,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    ptr,
                );
            } else {
                (self.gl.tex_image_2d)(
                    GL_TEXTURE_2D,
                    0,
                    GL_RGBA as GLint,
                    SCREEN_W as GLsizei,
                    SCREEN_H as GLsizei,
                    0,
                    GL_RGBA,
                    GL_UNSIGNED_BYTE,
                    ptr,
                );
                self.tex_reverse_storage[next] = TextureStorage::FullRgba;
            }
        }
        self.tex_reverse_active = next;
    }

    /// Reset BOTH ping-pong Reverse camera textures back to 1x1 pure opaque black in `< 0.05 ms`
    /// (FMVSS 111: zero stale frozen camera frame in either slot, zero 1.54 MiB CPU clear/upload).
    pub fn reset_reverse_to_black(&mut self) {
        self.external_reverse_tex = None;
        let black_px: [u8; 4] = [0, 0, 0, 255];
        for slot in 0..self.tex_reverse.len() {
            if self.tex_reverse_storage[slot] != TextureStorage::Black1x1 {
                unsafe {
                    (self.gl.active_texture)(GL_TEXTURE0);
                    (self.gl.bind_texture)(GL_TEXTURE_2D, self.tex_reverse[slot]);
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
                self.tex_reverse_storage[slot] = TextureStorage::Black1x1;
            }
        }
    }

    /// Bind a zero-copy CODA960 `EGLImage` CarPlay texture (ARMv7 Etnaviv path).
    /// Tuple is `(gl_tex_id, is_texture_external_oes)`.
    pub fn set_external_carplay_texture(&mut self, tex_id: Option<(GLuint, bool)>) {
        if tex_id.is_some() {
            if self.external_carplay_tex.is_none() {
                self.blur_valid = false;
            }
            self.retained_cp_blur = false;
            self.carplay_dirty = true;
        } else if !self.retained_cp_blur {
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
        // SAFETY FAST-PATH (FMVSS 111): Instant 0 ms Reverse Camera Cut
        // Preempts CarPlay Standby, BT Pairing, and ALL Confirmation Overlays at 0 ms!
        // Drive #7 (0 new GLSL shaders, 0 new FBOs):
        // - Settled LiveVideo (alpha >= 0.999): 1-draw-call unobstructed FMVSS 111 fast path.
        // - SignalUnavailable (> 1.5 s no-lock): pure #000000 + calm safety notice.
        // - WarmingUpBlack / fade-in (alpha < 0.999) / 220 ms exit crossfade: render underlying
        //   destination scene cleanly, then composite obsidian entry veil & alpha-blended Reverse
        //   video on top for zero abrupt black cuts in or out!
        // ------------------------------------------------------------------
        let in_reverse_screen = f.screen == Screen::Reverse;
        let rev_mode = if in_reverse_screen {
            Some(reverse_visual_mode(f))
        } else {
            None
        };
        if let Some(mode) = rev_mode {
            match mode {
                ReverseVisualMode::LiveVideo { alpha } if alpha >= 0.999 => {
                    if f.vol_alpha > 0.015 {
                        let rev_2d = self.active_reverse_tex();
                        let (rev_src, rev_ext) =
                            self.external_reverse_tex.unwrap_or((rev_2d, false));
                        self.run_kawase_pyramid(rev_src, rev_ext, rev_2d, 1.0, 0.0);
                        // Reverse overwrote fbo_blur_b — force immediate CarPlay re-blur on exit!
                        self.blur_valid = false;
                        self.retained_cp_blur = false;
                        self.last_stats.kawase_ran = true;
                    }
                    self.draw_reverse_pass(1.0, target_fbo, false);
                    if f.vol_alpha > 0.015 {
                        self.draw_volume_layer(f, true);
                    }
                    return;
                }
                ReverseVisualMode::SignalUnavailable => {
                    // Degraded FMVSS 111 state: NO video lock -> pure #000000 obsidian + direct warning!
                    // Unconditionally clear target_fbo so a stale external camera EGLImage NEVER bleeds.
                    let gl = &self.gl;
                    unsafe {
                        (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                        (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                        (gl.disable)(GL_BLEND);
                        (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                        (gl.clear)(GL_COLOR_BUFFER_BIT);
                    }
                    self.ribbons.clear();
                    self.text.clear();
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
                    self.flush_text(&ORTHO_800X480, false);
                    if f.vol_alpha > 0.015 {
                        self.draw_volume_layer(f, false);
                    }
                    return;
                }
                _ => {
                    // WarmingUpBlack (0..140 ms 0.0->0.82 dimming veil) or LiveVideo fade-in
                    // (0..160 ms 0.0->1.0): render underlying scene below, then composite veil/video!
                }
            }
        }

        // ------------------------------------------------------------------
        // PASS 8c: PURE-OBSIDIAN STEP-3 LIFECYCLE OP SCREEN (#55)
        // Pure #000000 100% obsidian veil for Uninstall / USB Update / Dual-Boot
        // Progress, Complete, and Fail-Closed Cancel screens.
        // Strictly BELOW FMVSS 111 Reverse (0 ms Reverse preempts unconditionally!).
        // ------------------------------------------------------------------
        if !in_reverse_screen && !matches!(f.lifecycle_op_visible, LifecycleOpState::Idle) {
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
            if f.rev_w > 0.001 {
                self.draw_reverse_pass(f.rev_w, target_fbo, true);
            }
            if f.vol_alpha * f.wake_text > 0.015 {
                self.draw_volume_layer(f, false);
            }
            if f.night_scrim_alpha > 0.002 && f.rev_w <= 0.001 {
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
        let has_sharp_cp = self.has_sharp_carplay_surface();
        let has_live_cp = self.has_live_carplay_surface();
        let eff_cp_bg_vis = self.effective_cp_bg_vis(f);
        let cp_underlay_vis = if has_live_cp {
            f.cp_w.max(eff_cp_bg_vis * f.wake)
        } else {
            0.0
        };
        let cp_underlay_now = cp_underlay_vis > 0.015;
        if cp_underlay_now && !self.prev_cp_underlay_vis && has_sharp_cp {
            self.blur_valid = false;
        }
        self.prev_cp_underlay_vis = cp_underlay_now;

        let settled_opaque_maps =
            f.maps_w >= 0.995 && f.map.pack_loaded && f.wake >= 0.96 && f.vol_alpha <= 0.015;
        let pure_black_backdrop = !cp_underlay_now && mist_vis <= 0.0;
        if (f.cp_w < 0.999 || !has_sharp_cp) && !settled_opaque_maps && !pure_black_backdrop {
            self.run_mist_pass(f);
        }

        // CRITICAL: Gate Kawase refresh strictly on `has_sharp_cp` (NEVER `has_live_cp`!), so when
        // CODA960 detaches DMABUFs during CarPlay -> Home, `fbo_blur_b` is NEVER overwritten with
        // the 1x1 black placeholder!
        let need_cp_blur = has_sharp_cp
            && ((cp_underlay_now && f.cp_w < 0.99) || (f.vol_alpha > 0.015 && f.cp_w > 0.02));
        if need_cp_blur {
            let vib_gain = if f.cp_w < 0.99 {
                0.78 + (0.68 - 0.78) * f.day_w
            } else {
                0.0
            };
            let vib_q = (vib_gain * 100.0).round() as i32;
            let settled_home = f.cp_w <= 0.001 && f.vol_alpha <= 0.015;
            let must_refresh = !self.blur_valid
                || vib_q != self.blur_vib_q
                || (self.carplay_dirty && (!settled_home || self.blur_frame_skip == 0));
            if must_refresh {
                let (src_tex, is_ext) = self.external_carplay_tex.unwrap_or((self.tex_carplay, false));
                self.run_kawase_pyramid(src_tex, is_ext, self.tex_carplay, 1.22, vib_gain);
                self.blur_valid = true;
                self.blur_vib_q = vib_q;
                self.blur_frame_skip = 2;
                self.carplay_dirty = false;
                self.last_stats.kawase_ran = true;
            } else {
                self.blur_frame_skip = self.blur_frame_skip.saturating_sub(1);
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
        // PASS 4: Ignition Wake / #58 ACC-OFF Horizon Exhale Spark
        // ------------------------------------------------------------------
        let exhaling = !f.awake;
        let spark_max = if exhaling { 0.985 } else { 0.96 };
        if f.wake > 0.005 && f.wake < spark_max {
            self.ribbons.clear();
            self.ribbons.push_wake_spark(f.wake, exhaling);
            self.flush_ribbons(&ORTHO_800X480, false);
        }

        // Dissolve underlying foreground text cleanly while Confirm Overlay is active so hero
        // SSP digits & Reboot/Clear questions have 100% razor-sharp zero-ghosting contrast!
        let confirm_att = 1.0 - 0.96 * f.confirm_w.clamp(0.0, 1.0);
        let ui_vis = f.wake_text * confirm_att;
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
        // PASS 8: FOREGROUND HUD (Rock-Steady Top Bar + Status Notice)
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
            && !in_reverse_screen
            && f.wake_text > 0.015
            && f.vol_alpha < 0.05
            && f.confirm_w < 0.05
            && f.cp_w < 0.5
            && f.rev_w <= 0.001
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

        // ------------------------------------------------------------------
        // PASS 8a: REVERSE ENTRY DIMMING VEIL & SMOOTH FADE-IN / EXIT CROSSFADE
        // 0 draw calls outside Reverse transitions; exact C0 continuity into settled LiveVideo!
        // ------------------------------------------------------------------
        if f.reverse_entry_veil_alpha > 0.002 {
            let a = f.reverse_entry_veil_alpha.clamp(0.0, 1.0);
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
        let rev_overlay_alpha = match rev_mode {
            Some(ReverseVisualMode::LiveVideo { alpha }) => alpha,
            Some(_) => 0.0,
            None => f.rev_w,
        };
        if rev_overlay_alpha > 0.001 {
            self.draw_reverse_pass(rev_overlay_alpha, target_fbo, true);
        }

        // Volume overlay ALWAYS renders on top of Reverse transitions so driver can hear/see level!
        if f.vol_alpha * f.wake_text > 0.015 || (in_reverse_screen && f.vol_alpha > 0.015) {
            let use_blur = !in_reverse_screen && f.rev_w <= 0.001 && f.cp_w > 0.02 && has_live_cp;
            self.draw_volume_layer(f, use_blur);
        }

        // ------------------------------------------------------------------
        // PASS 8b: REUSABLE ZERO-BOX FOCUS CONFIRMATION OVERLAY (#28 & #29)
        // 0 draw calls when hidden or preempted by FMVSS 111 Reverse!
        // ------------------------------------------------------------------
        if !in_reverse_screen
            && f.confirm_w > 0.01
            && f.confirm_active.is_some()
            && f.rev_w <= 0.001
        {
            self.draw_confirm_overlay(f, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 9: ISSUE #1 NIGHT-DRIVING BLACK SCRIM (0 draw calls when awake or in Reverse!)
        // ------------------------------------------------------------------
        if !in_reverse_screen && f.night_scrim_alpha > 0.002 && f.rev_w <= 0.001 {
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


    /// Advance the triple-buffered streaming VBO ring to the next GPU-idle slot and reset
    /// monotonic per-frame append cursors (zero per-frame `glBufferData` CMA/GEM orphaning!).
    fn begin_frame_vbos(&mut self) {
        self.vbo_ribbon_ring.begin_frame();
        self.vbo_text_ring.begin_frame();
    }

    fn flush_ribbons(&mut self, mvp: &[f32; 16], feather: bool) {
        let req_count = self.ribbons.vertices().len();
        if req_count == 0 {
            return;
        }
        let Some(ribbon_prog) = self.ensure_ribbon() else {
            return;
        };
        let (vbo, first_vert, count) =
            self.vbo_ribbon_ring
                .reserve_slice(&self.gl, req_count, size_of::<RibbonVertex>());
        if count == 0 {
            return;
        }
        let verts = self.ribbons.vertices();
        let gl = &self.gl;
        let stride = size_of::<RibbonVertex>() as GLsizei;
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

            (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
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
        self.last_stats.draw_calls += 1;
        self.last_stats.ribbon_verts += count;
    }

    fn flush_text(&mut self, mvp: &[f32; 16], feather: bool) {
        let req_count = self.text.vertices().len();
        if req_count == 0 {
            return;
        }
        let Some(msdf_prog) = self.ensure_msdf() else {
            return;
        };
        let Some(tex_msdf) = self.ensure_tex_msdf() else {
            return;
        };
        let (vbo, first_vert, count) =
            self.vbo_text_ring
                .reserve_slice(&self.gl, req_count, size_of::<TextVertex>());
        if count == 0 {
            return;
        }
        let verts = self.text.vertices();
        let gl = &self.gl;
        let stride = size_of::<TextVertex>() as GLsizei;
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

            (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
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
            let mut texs = [0u32; 8];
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
            for &rev_tex in &self.tex_reverse {
                texs[tex_n] = rev_tex;
                tex_n += 1;
            }

            if fbo_n > 0 {
                (gl.delete_framebuffers)(fbo_n as GLsizei, fbos.as_ptr());
            }
            (gl.delete_textures)(tex_n as GLsizei, texs.as_ptr());
            let vbos = [
                self.vbo_fs_quad,
                self.vbo_mercury_quad,
                self.vbo_vol_strip,
            ];
            (gl.delete_buffers)(vbos.len() as GLsizei, vbos.as_ptr());
            self.vbo_ribbon_ring.delete(gl);
            self.vbo_text_ring.delete(gl);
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
