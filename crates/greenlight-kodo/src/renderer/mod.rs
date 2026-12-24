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
mod boot_veil;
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
mod telltales;
mod vehicle;

#[cfg(test)]
mod tests;

pub use boot_veil::{CrestLightState, compute_crest_light_state};
#[cfg(any(test, feature = "preview"))]
pub use demo_textures::{fill_demo_carplay_rgba, fill_demo_reverse_rgba};
#[cfg(test)]
pub(crate) use overlays::usb_bundle_install_action_label;

use core::ffi::c_void;
use core::fmt::Write;
use core::mem::size_of;

use lazy_gl::LazySlot;

use crate::msdf::{FontWeight, MsdfAtlas, TextAlign, TextBatcher, TextVertex};
use crate::renderer::geometry::{RibbonBatcher, RibbonVertex, StackStr, smoothstep};
use crate::renderer::gl::*;
use crate::state::{FIRST_BOOT_USB_NOTICE, KodoEngine, KodoFrameState, LifecycleOpState, Screen};
use crate::tokens::{FONT_CAPTION, FONT_HEADING, RGB_TEXT_SUB, RGB_WHITE, SCREEN_CENTER_X, rgba};
use crate::{SCREEN_H, SCREEN_W};
use greenlight_maps::ViewportFrame;

const MIST_W: GLsizei = 160;
const MIST_H: GLsizei = 96;
const BLUR_A_W: GLsizei = 160;
const BLUR_A_H: GLsizei = 96;
const BLUR_B_W: GLsizei = 80;
const BLUR_B_H: GLsizei = 48;
const BLUR_C_W: GLsizei = 40;
const BLUR_C_H: GLsizei = 24;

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
const INIT_PRIMARY_TEXT_VBO_VERTS: usize = 2_048;
const INIT_SECONDARY_TEXT_VBO_VERTS: usize = 1_024;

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
    /// Returns `(vbo, first_vert, count, grew)` where `grew` is `true` iff `glBufferData` ran.
    fn reserve_slice(
        &mut self,
        gl: &Gl,
        count: usize,
        elem_bytes: usize,
    ) -> (GLuint, usize, usize, bool) {
        let remaining = self.max_verts.saturating_sub(self.frame_verts);
        let want = count.min(remaining);
        if want == 0 {
            return (0, 0, 0, false);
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
        let mut grew = false;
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
            grew = true;
        }
        let take = want.min(self.caps[slot][fidx]);
        self.flush_idx = self.flush_idx.saturating_add(1);
        self.frame_verts += take;
        (vbo, 0, take, grew)
    }

    /// Pre-allocate all triple-buffered VBOs for flush index `fidx` ONCE during idle post-boot
    /// warmup so multi-flush transitions (`Home -> Settings`, `System`/`Phones`/`Display`,
    /// `USB Audio`, `Volume HUD`) incur ZERO mid-animation `glBufferData` CMA/GEM allocations on
    /// Vivante GC2000 `etnaviv`. Touches each BO with a 1-vertex `glBufferSubData` so Mesa faults
    /// backing pages strictly before `kodo_warmed`!
    fn prewarm_flush_slot(&mut self, gl: &Gl, fidx: usize, min_verts: usize, elem_bytes: usize) {
        if fidx >= MAX_FLUSHES_PER_FRAME {
            return;
        }
        let target_cap = min_verts.min(self.max_verts);
        let zero_vert = [0u8; 64];
        let touch_bytes = elem_bytes.min(zero_vert.len());
        for slot in 0..VBO_RING_LEN {
            if self.caps[slot][fidx] < target_cap {
                let vbo = self.vbos[slot][fidx];
                unsafe {
                    (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
                    (gl.buffer_data)(
                        GL_ARRAY_BUFFER,
                        (target_cap * elem_bytes) as GLsizeiptr,
                        core::ptr::null(),
                        GL_STREAM_DRAW,
                    );
                    if touch_bytes > 0 {
                        (gl.buffer_sub_data)(
                            GL_ARRAY_BUFFER,
                            0,
                            touch_bytes as GLsizeiptr,
                            zero_vert.as_ptr() as *const c_void,
                        );
                    }
                }
                self.caps[slot][fidx] = target_cap;
            }
        }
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
    2.0 / 800.0,
    0.0,
    0.0,
    0.0,
    0.0,
    -2.0 / 480.0,
    0.0,
    0.0,
    0.0,
    0.0,
    -1.0,
    0.0,
    -1.0,
    1.0,
    0.0,
    1.0,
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
    u_transition: GLint,
}

#[derive(Clone, Copy)]
struct ReverseExtProgram {
    prog: GLuint,
    u_rev_tex: GLint,
    u_rev_alpha: GLint,
}

#[derive(Clone, Copy)]
struct UnblurExtProgram {
    prog: GLuint,
    u_cp_sharp: GLint,
    u_cp_blur: GLint,
    u_params: GLint,
}

#[derive(Clone, Copy)]
struct Blit2dProgram {
    prog: GLuint,
    u_tex: GLint,
}

/// Exact quantized input key for the `160x96` pre-composited `fbo_backdrop` cache.
/// Covers 100% of inputs read by `COMPOSITE_FRAG` on blur-only frames so settled Home bokeh
/// hits `0 Hz` offscreen passes while any mist/blur/weight/day/modal change re-composites in `< 0.25 ms`.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct BackdropCacheKey {
    pub(super) mist_tex: GLuint,
    pub(super) blur_tex: GLuint,
    pub(super) mist_gen: u64,
    pub(super) blur_b_gen: u64,
    pub(super) cp_w_q: u16,
    pub(super) cp_bg_vis_q: u16,
    pub(super) wake_q: u16,
    pub(super) day_w_q: u16,
    pub(super) modal_w_q: u16,
    pub(super) zoom_q: u16,
    pub(super) smoke_q: u16,
    pub(super) dissolve_q: u16,
}

/// Pipelined 2-pass Kawase bokeh capture stage (`K1 160x96` on Frame 0 alongside direct CarPlay
/// blit -> `K2 80x48` with baked vibrancy on Frame 1 -> `<= 1` offscreen FBO resolve/frame!).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CarPlayBlurStage {
    Empty,
    Stage1PendingK2 { vib_gain_q: i32 },
    Ready,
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
    u_vol_params: GLint,
    u_tip_glow: GLint,
    u_accent_rgb: GLint,
}

#[derive(Clone, Copy)]
struct MsdfProgram {
    prog: GLuint,
    u_mvp: GLint,
    u_atlas: GLint,
    u_feather: GLint,
    u_feather_bot: GLint,
}

#[derive(Clone, Copy)]
struct CrestVeilProgram {
    prog: GLuint,
    u_quad_rect: GLint,
    u_normal_map: GLint,
    u_light_pos: GLint,
    u_veil_params: GLint,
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
        && !f.boot_veil_visible()
        && f.rev_w <= 0.001
        && f.reverse_exit_phase == crate::state::ReverseExitPhase::Idle
        && f.wake <= 0.001
        && (f.cp_w <= 0.001 || !f.awake)
        && f.vol_phase == crate::state::VolHudPhase::Hidden
        && f.vol_alpha <= 0.015
        && (f.confirm_w <= 0.01 || (f.confirm_active.is_none() && f.confirm_visual.is_none()))
        && matches!(f.lifecycle_op_visible, LifecycleOpState::Idle)
}

#[derive(Debug, Clone, Copy, Default)]
pub struct FrameDrawStats {
    pub draw_calls: u32,
    pub ribbon_verts: usize,
    pub text_verts: usize,
    pub kawase_ran: bool,
    /// Number of individual offscreen Kawase FBO passes executed this frame (`<= 1` during
    /// pipelined `CarPlay -> Home` transitions on Vivante GC2000!).
    pub kawase_passes: u8,
    /// `true` when Frame 1 / pre-warmup Home used the zero-FBO `glClearColor` fast backdrop
    /// (2-shader ultra-fast boot path: `ribbon` + `msdf` only, zero `mist`/`composite` stall!).
    pub used_fast_home_clear: bool,
    /// Full-screen 800x480 framebuffer write passes executed this frame (target <= 1).
    pub fullscreen_passes: u32,
    /// Full-screen 800x480 passes executed with GL_BLEND enabled (MUST be 0 on all views & transitions!).
    pub fullscreen_blended_passes: u32,
    /// Number of 3D foreground UI planes (`Home`, `Settings`, `FM`, `Maps`, `Standby`) drawn this frame
    /// (MUST be `<= 1` on every frame of every transition to keep Vivante GC2000 locked at 60.0 fps!).
    pub active_ui_planes: u8,
    /// `true` when full-screen 800x480 `UNBLUR_EXT_FRAG` (NV12 external-OES + 80x48 blur mix) executed.
    pub sampled_ext_carplay_composite: bool,
    /// `true` when full-screen 800x480 Pass 3 ran ultra-lightweight 1-sampler `BLIT_2D_FRAG`.
    pub used_blit_2d: bool,
    /// `true` when the `160x96` `fbo_backdrop` pre-composite ran this frame (cache miss);
    /// `false` on `0 Hz` cache hit or direct `fbo_mist` blit!
    pub backdrop_composited: bool,
    /// `true` when quarter-res `MIST_FRAG` FBO pass executed this frame.
    pub mist_ran: bool,
    /// `true` when scissor-clipped `VOL_VEIL_FRAG` frosted right wing executed this frame
    /// (MUST be `false` on native dark Kodo Home/Settings/FM to keep GC2000 locked at 60.0 fps!).
    pub vol_veil_ran: bool,
    /// Number of dynamic streaming VBO `glBufferData` growths triggered this frame (target: 0!).
    pub vbo_grow_count: u8,
    /// Total screen-clipped blended ribbon triangle area emitted this frame (tracked for GC2000
    /// fillrate hard-gate tests; zero cost in release builds!).
    #[cfg(test)]
    pub blended_ribbon_px: u32,
    /// Effective `uCpBgVis` passed to base composite this frame (test observability for cold-IDR wait).
    #[cfg(test)]
    pub effective_cp_bg_vis: f32,
    /// Dark-obsidian reveal weight passed in `UNBLUR_EXT_FRAG` `uParams.w` / `COMPOSITE_FRAG` unblur.
    #[cfg(test)]
    pub unblur_fade_from_dark: f32,
    /// True when Pass 3 entered the optical CarPlay un-blur path (`reverse_unblur_cp || direct_cp_unblur`).
    #[cfg(test)]
    pub composite_unblur_branch: bool,
    /// True if `COMPOSITE_FRAG` mistakenly took the unblur branch with `blur_holds_reverse` (MUST be false!).
    #[cfg(test)]
    pub flashed_reverse_blur_in_composite: bool,
    /// `bm` weight passed into `draw_reverse_single_pass` this frame (`None` if not called).
    #[cfg(test)]
    pub reverse_single_pass_bm: Option<f32>,
    /// Scale zoom factor passed on Reverse exit (`Some(1.0)` = zero scale zoom-out!).
    #[cfg(test)]
    pub reverse_exit_zoom: Option<f32>,
    /// True when the Wave 22B Sculpted Mazda Crest Boot Veil drew this frame (test observability).
    #[cfg(test)]
    pub boot_veil_drawn: bool,
    /// Opacity passed to `draw_boot_veil_layer` this frame (test observability).
    #[cfg(test)]
    pub boot_veil_alpha_drawn: f32,
}

pub struct KodoRenderer {
    gl: Gl,
    atlas: &'static MsdfAtlas,
    profile_init: bool,
    all_warmed: bool,
    vbo_ring_warmed_slots: u8,
    predraw_warmed_mask: u8,
    ext_nv12_warmed_mask: u8,

    vs_fullscreen: LazySlot<GLuint>,
    mist: LazySlot<MistProgram>,
    kawase: LazySlot<KawaseProgram>,
    kawase_ext: LazySlot<KawaseProgram>,
    composite: LazySlot<CompositeProgram>,
    blit_2d: LazySlot<Blit2dProgram>,
    unblur_ext: LazySlot<UnblurExtProgram>,
    reverse_ext: LazySlot<ReverseExtProgram>,
    ribbon_prog: LazySlot<RibbonProgram>,
    mercury: LazySlot<MercuryProgram>,
    vol_veil: LazySlot<VolVeilProgram>,
    msdf_prog: LazySlot<MsdfProgram>,
    crest_veil: LazySlot<CrestVeilProgram>,

    fbo_mist: LazySlot<FboTarget>,
    fbo_backdrop: LazySlot<FboTarget>,
    fbo_blur_abc: LazySlot<(FboTarget, FboTarget, FboTarget)>,

    tex_msdf: LazySlot<GLuint>,
    tex_crest_normal: LazySlot<GLuint>,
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

    // GC2000 60.0 FPS Home bokeh cache: captures a 1-shot 4-pass 28px Gaussian bokeh snapshot on
    // `CarPlay -> Home` entry (or cold connect when `!blur_valid` / Day-Night vibrancy change) and
    // stays FROZEN at 0 Hz while settled on Home — ZERO per-frame FBO switch/resolve stalls even
    // when hot-screen CarPlay streams 60 fps Maps behind Home!
    // `retained_cp_blur` keeps the last blurred CarPlay frame alive in `fbo_blur_b` across
    // transient H.264 stream pauses (CarPlay -> Home/Reverse) while session stays connected.
    blur_valid: bool,
    blur_stage: CarPlayBlurStage,
    retained_cp_blur: bool,
    blur_vib_q: i32,
    carplay_dirty: bool,
    /// True once `fbo_mist` has rendered at least one valid frame so active Home/Settings scroll
    /// frames can skip the 160x96 offscreen FBO resolve and calm frames can throttle to ~20 Hz.
    mist_valid: bool,
    /// Monotonic generation bumped on every `run_mist_pass()` write to `fbo_mist`.
    mist_gen: u64,
    /// Monotonic generation bumped on every write or invalidation of `fbo_blur_b`.
    blur_b_gen: u64,
    /// Cached key describing the exact inputs currently baked into `160x96` `fbo_backdrop`.
    fbo_backdrop_cache: Option<BackdropCacheKey>,
    /// Smooth `0.0 -> 1.0` post-boot mist fade-in once deferred `fbo_mist` + `mist` + `composite`
    /// finish warming on quiet idle frames (eliminates any pop after 2-shader ultra-fast Frame 1).
    mist_fade: f32,
    mist_frame_skip: u8,
    last_mist_day_w: f32,
    last_mist_screen: Option<Screen>,
    last_mist_veil_exiting: bool,
    /// Previous-frame `(home_scroll, set_scroll_y, cat_x, row_screen_y, dev_pos_s, slider_norm)`
    /// sample for active-scroll & micro-animation detection (zero allocations, gates `run_mist_pass`
    /// and `warm_next_deferred`).
    prev_scroll_sample: Option<(f32, f32, f32, f32, f32, f32)>,
    /// 1-shot Kawase guards guaranteeing <=1 Kawase run per transition (zero per-frame stalls!).
    reverse_entry_blur_captured: bool,
    reverse_exit_blur_captured: bool,
    blur_holds_reverse: bool,
    /// Validated 1-pass 200x120 K1 optical frost in `fbo_blur_a` for Concept #7 frosted right wing
    /// (NEVER clobbers `fbo_blur_b`!).
    vol_frost_valid: bool,
    vol_frost_skip: u8,
    /// True only when the most recently rendered frame is calm & settled (`wake >= 0.999`,
    /// post-reveal and post-scroll settle windows complete, no active transition / scroll /
    /// Volume HUD / modal / Reverse) so `warm_next_deferred()` never compiles cold shaders
    /// during startup reveal or interactive scrolling.
    deferred_warm_allowed: bool,
    /// Post-reveal settle frames remaining before `warm_next_deferred()` may run after `wake < 0.999`.
    wake_settle_hold_frames: u8,
    /// Post-scroll settle frames remaining before `warm_next_deferred()` may run after scroll/motion.
    scroll_settle_hold_frames: u8,
    /// True when the last rendered frame was on a non-CarPlay native screen with a valid frozen
    /// bokeh snapshot (`blur_valid && !blur_holds_reverse && f.cp_w <= 0.001`), allowing the GL
    /// host to skip redundant background CarPlay DMABUF `GL_TEXTURE_EXTERNAL_OES` rebinds while
    /// keeping `< 16 ms` hot-screen CarPlay resume.
    skip_bg_cp_bind: bool,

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

        // Tight 170x52 quad for liquid-mercury 4-stop indicator (`x=315..485, y=404..456`)
        let merc_verts = crate::layout::HOME_MERCURY_QUAD.to_strip_verts();
        let vbo_mercury_quad = create_static_vbo(&gl, &merc_verts);

        // Tight 272x480 right-wing quad for Concept #7 frosted volume crescent (`x=528..800`)
        let vol_verts = crate::layout::VOL_VEIL_QUAD.to_strip_verts();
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
            vbo_ring_warmed_slots: 0,
            predraw_warmed_mask: 0,
            ext_nv12_warmed_mask: 0,
            vs_fullscreen: LazySlot::Uninit,
            mist: LazySlot::Uninit,
            kawase: LazySlot::Uninit,
            kawase_ext: LazySlot::Uninit,
            composite: LazySlot::Uninit,
            blit_2d: LazySlot::Uninit,
            unblur_ext: LazySlot::Uninit,
            reverse_ext: LazySlot::Uninit,
            ribbon_prog: LazySlot::Uninit,
            mercury: LazySlot::Uninit,
            vol_veil: LazySlot::Uninit,
            msdf_prog: LazySlot::Uninit,
            crest_veil: LazySlot::Uninit,
            fbo_mist: LazySlot::Uninit,
            fbo_backdrop: LazySlot::Uninit,
            fbo_blur_abc: LazySlot::Uninit,
            tex_msdf: LazySlot::Uninit,
            tex_crest_normal: LazySlot::Uninit,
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
            blur_stage: CarPlayBlurStage::Empty,
            retained_cp_blur: false,
            blur_vib_q: -1,
            carplay_dirty: false,
            mist_valid: false,
            mist_gen: 0,
            blur_b_gen: 0,
            fbo_backdrop_cache: None,
            mist_fade: 0.0,
            mist_frame_skip: 0,
            last_mist_day_w: -1.0,
            last_mist_screen: None,
            last_mist_veil_exiting: false,
            prev_scroll_sample: None,
            reverse_entry_blur_captured: false,
            reverse_exit_blur_captured: false,
            blur_holds_reverse: false,
            vol_frost_valid: false,
            vol_frost_skip: 0,
            deferred_warm_allowed: true,
            wake_settle_hold_frames: 0,
            scroll_settle_hold_frames: 0,
            skip_bg_cp_bind: false,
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

    /// Returns `true` when the renderer is on a non-CarPlay native screen with a valid frozen
    /// CarPlay bokeh snapshot (`blur_valid && !blur_holds_reverse`) so the GL host can skip
    /// redundant background `GL_TEXTURE_EXTERNAL_OES` DMABUF rebinds while keeping `< 16 ms`
    /// hot-screen CarPlay resume.
    #[inline]
    pub fn should_skip_bg_carplay_bind(&self) -> bool {
        self.skip_bg_cp_bind && self.blur_valid && !self.blur_holds_reverse
    }

    #[inline]
    pub(super) fn has_sharp_carplay_surface(&self) -> bool {
        self.external_carplay_tex.is_some() || self.tex_carplay_storage != TextureStorage::Black1x1
    }

    #[inline]
    pub(super) fn has_live_carplay_surface(&self) -> bool {
        self.has_sharp_carplay_surface() || self.retained_cp_blur
    }

    /// Returns `true` when deferred atmospheric mist + composite + `blit_2d` + `fbo_backdrop`
    /// resources are warmed and ready to blend over the 2-shader ultra-fast Home clear backdrop.
    #[inline]
    pub(super) fn is_mist_composite_ready(&self) -> bool {
        self.fbo_mist.is_ready()
            && self.mist.is_ready()
            && self.composite.is_ready()
            && self.blit_2d.is_ready()
            && self.fbo_backdrop.is_ready()
    }

    /// Capture the current live CarPlay texture into the renderer-owned 80x48 Kawase blur FBO
    /// (`fbo_blur_b`) BEFORE detaching external CODA960 DMABUF textures on a transient stream stop
    /// (e.g. switching CarPlay -> Home/Reverse while the CarPlay session remains connected).
    /// Preserves the vibrant blurred CarPlay Home backdrop with ZERO leaked DMABUF FDs!
    pub fn snapshot_carplay_blur_before_detach(&mut self, day_w: f32) {
        if self.reverse_entry_blur_captured {
            // Active Reverse entry already owns `fbo_blur_b` — never overwrite or re-run Kawase!
            return;
        }
        if self.blur_holds_reverse && !self.has_sharp_carplay_surface() {
            // Reverse exit Blurring/HoldingCarPlay owns `fbo_blur_b` until sharp CarPlay arrives.
            // Once CarPlay IS sharp (e.g. `UnblurringCarPlay` mid-flight re-negotiation), fall
            // through to replace `fbo_blur_b` with blurred live CarPlay and clear `blur_holds_reverse`
            // so detaching CarPlay mid-unblur NEVER flashes blurred backup cam back onto screen!
            return;
        }
        if let CarPlayBlurStage::Stage1PendingK2 { vib_gain_q } = self.blur_stage {
            // Frame 0 already captured GPU-owned `160x96` K1 in `fbo_blur_a`: finish the tiny
            // `< 0.5 ms` 2D K2 pass into `fbo_blur_b` without touching any external DMABUF!
            if self.run_kawase_k2_from_a(vib_gain_q as f32 / 100.0) {
                self.blur_stage = CarPlayBlurStage::Ready;
                self.blur_valid = true;
                self.blur_holds_reverse = false;
                self.blur_vib_q = vib_gain_q;
                self.carplay_dirty = false;
                self.retained_cp_blur = true;
                return;
            }
        }
        if !self.has_sharp_carplay_surface() {
            return;
        }
        let vib_gain = 0.78 + (0.68 - 0.78) * day_w.clamp(0.0, 1.0);
        let vib_q = (vib_gain * 100.0).round() as i32;
        if self.blur_valid && !self.blur_holds_reverse && self.blur_vib_q == vib_q {
            // Already have a fresh Kawase blur in fbo_blur_b from this transition — retain in 0.00 ms!
            self.blur_stage = CarPlayBlurStage::Ready;
            self.retained_cp_blur = true;
            return;
        }
        let (src_tex, is_ext) = self
            .external_carplay_tex
            .unwrap_or((self.tex_carplay, false));
        self.run_kawase_2pass(src_tex, is_ext, self.tex_carplay, 1.22, vib_gain);
        self.blur_stage = CarPlayBlurStage::Ready;
        self.blur_valid = true;
        self.blur_holds_reverse = false;
        self.blur_vib_q = vib_q;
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

    /// True once Frame 0 of the active Reverse exit has captured its 1-shot Kawase snapshot into
    /// `fbo_blur_b` (resets to `false` once `ReverseExitPhase::Idle` is reached).
    #[inline]
    pub fn has_captured_reverse_exit_blur(&self) -> bool {
        self.reverse_exit_blur_captured
    }

    /// True while `fbo_blur_b` still contains a Reverse-exit backup-camera snapshot that has not
    /// yet been cleared back to black (gates `DP-FG` direct overlay handoff so 1 GLES2 frame runs
    /// `clear_blur_b_to_black()` cleanly after `Reverse -> CarPlay` finishes).
    #[inline]
    pub fn has_stale_reverse_blur(&self) -> bool {
        self.blur_holds_reverse
    }

    /// Upload a new 800x480 RGBA8 CarPlay frame (desktop simulator / CPU fallback path).
    pub fn upload_carplay_rgba(&mut self, rgba: &[u8]) {
        if rgba.len() < (SCREEN_W * SCREEN_H * 4) as usize {
            return;
        }
        self.blur_valid = false;
        self.blur_stage = CarPlayBlurStage::Empty;
        self.retained_cp_blur = false;
        self.carplay_dirty = true;
        self.vol_frost_valid = false;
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
            self.blur_stage = CarPlayBlurStage::Empty;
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
        self.blur_stage = CarPlayBlurStage::Empty;
        self.retained_cp_blur = false;
        self.blur_b_gen = self.blur_b_gen.wrapping_add(1);
        self.fbo_backdrop_cache = None;
        self.carplay_dirty = false;
        self.vol_frost_valid = false;
        self.skip_bg_cp_bind = false;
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
        self.blur_stage = CarPlayBlurStage::Empty;
        self.retained_cp_blur = false;
        self.carplay_dirty = true;
        self.vol_frost_valid = false;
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
            // Preserve an already-retained Home blur across first IDR bind so Home -> CarPlay
            // unblurs smoothly in 0 Kawase passes without a 1-frame blur jump!
            if self.external_carplay_tex.is_none() && !self.retained_cp_blur {
                self.blur_valid = false;
                self.blur_stage = CarPlayBlurStage::Empty;
            }
            self.retained_cp_blur = false;
            self.carplay_dirty = true;
        } else {
            self.skip_bg_cp_bind = false;
            if !self.retained_cp_blur
                && !matches!(self.blur_stage, CarPlayBlurStage::Stage1PendingK2 { .. })
            {
                self.blur_valid = false;
                self.blur_stage = CarPlayBlurStage::Empty;
            }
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
        self.skip_bg_cp_bind = false;
        self.begin_frame_vbos();

        let (prev_hs, prev_ss, prev_cx, prev_ry, prev_dp, prev_sn) =
            self.prev_scroll_sample.unwrap_or((
                f.home_scroll,
                f.set_scroll_y,
                f.cat_x,
                f.row_screen_y,
                f.dev_pos_s,
                f.slider_norm,
            ));
        self.prev_scroll_sample = Some((
            f.home_scroll,
            f.set_scroll_y,
            f.cat_x,
            f.row_screen_y,
            f.dev_pos_s,
            f.slider_norm,
        ));
        let home_scroll_active = f.screen == Screen::Home
            && ((f.home_scroll - f.home_scroll.round()).abs() > 0.005
                || f.home_scroll_vel.abs() > 0.05
                || (f.home_scroll - prev_hs).abs() > 0.001
                || (f.dev_pos_s - prev_dp).abs() > 0.002);
        let settings_scroll_active = f.screen == Screen::Settings
            && ((f.set_scroll_y - prev_ss).abs() > 0.05
                || (f.cat_x - prev_cx).abs() > 0.05
                || (f.row_screen_y - prev_ry).abs() > 0.05);
        let native_screen_transition = f.cam_vel.abs() > 0.01
            || f.screen_w.iter().any(|&w| w > 0.005 && w < 0.995)
            || (f.maps_w > 0.005 && f.maps_w < 0.995)
            || (f.standby_w > 0.005 && f.standby_w < 0.995);
        let settings_micro_animating = f.screen == Screen::Settings
            && ((f.rail_act > 0.005 && f.rail_act < 0.995)
                || (f.adjust_w > 0.005 && f.adjust_w < 0.995)
                || (f.takeover_w > 0.005 && f.takeover_w < 0.995)
                || (f.phone_expand_s > 0.005 && f.phone_expand_s < 0.995)
                || (f.phone_inline_action_s > 0.005 && f.phone_inline_action_s < 0.995)
                || (f.slider_norm - prev_sn).abs() > 0.002);
        let home_micro_animating = f.screen == Screen::Home
            && ((f.dive_s.abs() > 0.005 && (f.dive_s - 1.0).abs() > 0.005)
                || (f.pairing_morph_s > 0.005 && f.pairing_morph_s < 0.995));
        let fm_micro_animating = f.screen == Screen::Fm
            && ((f.fm_fine_w > 0.005 && f.fm_fine_w < 0.995)
                || (f.usb_w > 0.005 && f.usb_w < 0.995));
        let active_scroll = home_scroll_active || settings_scroll_active;
        let native_motion_active = native_screen_transition
            || settings_micro_animating
            || home_micro_animating
            || fm_micro_animating;
        let modal_animating =
            f.confirm_active.is_some() || f.confirm_visual.is_some() || f.confirm_w > 0.005;
        let any_motion_for_warm = active_scroll || native_motion_active || modal_animating;

        // Gate `warm_next_deferred()` cleanly off startup/wake reveal AND interactive scrolling:
        // - Door-Open Pre-Wake stealth dark (`!awake && wake <= 0.001 && cp_w <= 0.001`, never
        //   Cold-Boot Frame 0 where `awake == true`!): warms all shaders/FBOs/VBOs/pre-draws
        //   silently while LVDS is asleep so ACC-ON reveal runs at locked 60.0 fps!
        // - Any active wake reveal/exhale (`0.001 < wake < 0.999` or Cold-Boot Frame 0 `awake && wake < 0.999`)
        //   arms a brief 2-frame (~33 ms) post-reveal settle hold so First Breath runs with 0 shader stalls.
        // - Any active Home/Settings scroll, native transition, or modal animation arms a 12-frame
        //   post-scroll settle hold so rapid multi-detent knob spins never hit cold shader compiles.
        const WAKE_SETTLE_HOLD_FRAMES: u8 = 2;
        const SCROLL_SETTLE_HOLD_FRAMES: u8 = 12;
        let vol_visible_now =
            f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015;
        let in_rev_now = f.screen == Screen::Reverse
            || f.rev_w > 0.001
            || f.reverse_exit_phase != crate::state::ReverseExitPhase::Idle;
        let settled_stealth_dark = !f.awake
            && f.wake <= 0.001
            && f.cp_w <= 0.001
            && !in_rev_now
            && !vol_visible_now
            && !modal_animating;
        let settled_home_for_warm = f.screen == Screen::Home
            && !f.boot_veil_visible()
            && f.screen_w[0] >= 0.99
            && f.cp_w <= 0.005
            && f.dive_s.abs() <= 0.005
            && f.pairing_morph_s <= 0.005
            && !f.device_horizon_open
            && !f.pairing_horizon_open
            && !any_motion_for_warm;
        let settled_cp_for_warm = f.screen == Screen::CarPlay
            && f.cp_w >= 0.995
            && f.cp_unblur >= 0.999
            && !modal_animating;
        let settled_boot_veil_for_warm = f.boot_veil_phase == crate::state::BootVeilPhase::Active
            && f.boot_veil_elapsed_s >= crate::state::BOOT_VEIL_REVEAL_FADE_SECS
            && !in_rev_now
            && !vol_visible_now
            && !modal_animating;
        // Wave 25: Unblock deferred shader/FBO/NV12 warming during steady cold/live Reverse
        // (strictly after Reverse entry fade settles or SignalUnavailable, with zero Volume HUD
        // or modal motion; host further paces calls to every 2nd frame after 30 frames swapped).
        let settled_reverse_for_warm = f.screen == Screen::Reverse
            && f.awake
            && f.wake >= 0.999
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::Idle
            && !vol_visible_now
            && !modal_animating
            && ((f.camera_signal_live && f.reverse_video_alpha >= 0.999)
                || f.reverse_signal_unavailable);
        let calm_settled_frame = !vol_visible_now
            && ((!in_rev_now
                && (settled_home_for_warm || settled_cp_for_warm || settled_boot_veil_for_warm))
                || settled_reverse_for_warm);
        if any_motion_for_warm && !settled_cp_for_warm && !settled_reverse_for_warm {
            self.scroll_settle_hold_frames = SCROLL_SETTLE_HOLD_FRAMES;
        }
        if settled_stealth_dark {
            self.wake_settle_hold_frames = 0;
            self.scroll_settle_hold_frames = 0;
            self.deferred_warm_allowed = true;
        } else if f.wake < 0.999 {
            self.wake_settle_hold_frames = WAKE_SETTLE_HOLD_FRAMES;
            self.deferred_warm_allowed = false;
        } else if calm_settled_frame {
            self.wake_settle_hold_frames = self.wake_settle_hold_frames.saturating_sub(1);
            self.scroll_settle_hold_frames = self.scroll_settle_hold_frames.saturating_sub(1);
            self.deferred_warm_allowed =
                self.wake_settle_hold_frames == 0 && self.scroll_settle_hold_frames == 0;
        } else {
            self.deferred_warm_allowed = false;
        }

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

        // Cohesive Home Frame-1 pre-warm (Mesa 24.0.9 warm cache: ~7-11 ms total):
        // warm `ribbon`, `msdf`, `fbo_mist`, `mist`, `blit_2d`, `mercury`, `fbo_backdrop`, and
        // `composite` before Frame 1 paints so the real atmospheric halo and mercury beads bloom
        // from Frame 1 with zero delayed 18-frame `mist_fade` pop-in!
        // Frame 0 (`is_pure_black_frame`) still returns above with 0 shaders / 0 draw calls (#43).
        if f.boot_veil_phase == crate::state::BootVeilPhase::Active && !in_rev_now {
            if self.tex_crest_normal.is_uninit()
                || self.crest_veil.is_uninit()
                || self.ribbon_prog.is_uninit()
                || self.tex_msdf.is_uninit()
                || self.msdf_prog.is_uninit()
            {
                self.warm_boot_veil_fast_path();
            }
            if self.is_mist_composite_ready() {
                self.mist_fade = 1.0;
            }
        } else if f.screen == Screen::Home
            && !in_rev_now
            && (self.ribbon_prog.is_uninit()
                || self.tex_msdf.is_uninit()
                || self.msdf_prog.is_uninit()
                || !self.is_mist_composite_ready()
                || self.mercury.is_uninit())
        {
            self.warm_home_fast_path();
        }

        // ------------------------------------------------------------------
        // SAFETY & 60.0 FPS SINGLE-PASS REVERSE PIPELINE (Drive #8):
        // - Reverse WarmingUp (<= 1.5 s): stay 100% crisp & unblurred on outgoing screen (0 veil!).
        // - Reverse Locked Entry (200 ms easeOutCubic): 1-shot Kawase snapshot of outgoing scene on
        //   frame 0, then 1 single GL_BLEND-OFF pass mixing blurred outgoing (1.04x->1.00x) -> Reverse.
        // - Reverse Settled LiveVideo: 1 single GL_BLEND-OFF pass sampling Reverse directly (60.0 fps).
        // - Reverse SignalUnavailable (> 1.5 s fault): pure #000000 + FMVSS 111 safety notice.
        // - Reverse Exit Blurring (160 ms easeOutCubic): 1-shot Kawase snapshot of last live Reverse
        //   on frame 0, then 1 single GL_BLEND-OFF pass blurring 1.00x -> 1.06x + 0.14 smoked veil.
        // - Reverse Exit HoldingCarPlay: 1 single GL_BLEND-OFF pass holding serene still 1.06x blur.
        // ------------------------------------------------------------------
        let in_reverse_screen = f.screen == Screen::Reverse;
        let rev_mode = if in_reverse_screen {
            Some(reverse_visual_mode(f))
        } else {
            None
        };
        if !in_reverse_screen {
            self.reverse_entry_blur_captured = false;
        }
        if f.reverse_exit_phase == crate::state::ReverseExitPhase::Idle {
            self.reverse_exit_blur_captured = false;
            if self.blur_holds_reverse {
                // Reverse exit finished — clear `fbo_blur_b` VRAM (`80x48`, `< 0.02 ms`) so zero
                // stale backup-camera pixels can ever leak as CarPlay Home bokeh or cold-unblur bleed!
                self.clear_blur_b_to_black(target_fbo);
                self.blur_holds_reverse = false;
                self.blur_valid = false;
                self.blur_stage = CarPlayBlurStage::Empty;
                self.retained_cp_blur = false;
                self.blur_b_gen = self.blur_b_gen.wrapping_add(1);
                self.fbo_backdrop_cache = None;
            }
        }

        if let Some(mode) = rev_mode {
            match mode {
                ReverseVisualMode::LiveVideo { alpha } => {
                    if alpha < 0.999 {
                        // 200 ms easeOutCubic single-pass optical crossfade: blurred outgoing -> crisp Reverse
                        let mut frame0_ext_cp_kawase = false;
                        if !self.reverse_entry_blur_captured {
                            self.reverse_entry_blur_captured = true;
                            let outgoing_matches_cp_blur = f.prev_screen == Screen::CarPlay
                                || (f.prev_screen == Screen::Home
                                    && f.carplay_live
                                    && f.cp_bg_vis >= 0.5);
                            let already_has_blur = outgoing_matches_cp_blur
                                && !self.carplay_dirty
                                && (self.blur_valid || self.retained_cp_blur)
                                && !self.blur_holds_reverse;
                            if !already_has_blur {
                                if self.has_sharp_carplay_surface()
                                    && (f.prev_screen == Screen::CarPlay
                                        || (f.prev_screen == Screen::Home
                                            && f.carplay_live
                                            && f.cp_bg_vis >= 0.5))
                                {
                                    let (src_tex, is_ext) = self
                                        .external_carplay_tex
                                        .unwrap_or((self.tex_carplay, false));
                                    frame0_ext_cp_kawase = is_ext;
                                    self.run_kawase_2pass(
                                        src_tex,
                                        is_ext,
                                        self.tex_carplay,
                                        1.10,
                                        0.0,
                                    );
                                    self.last_stats.kawase_ran = true;
                                } else if f.boot_veil_phase == crate::state::BootVeilPhase::Active {
                                    // Entering Reverse from pure-black Boot Veil: clear `fbo_blur_b`
                                    // to black so zero unseen blue mist flashes during the 200 ms fade!
                                    self.clear_blur_b_to_black(target_fbo);
                                } else if self.is_mist_composite_ready() {
                                    // Reuse already-valid `fbo_mist` to avoid a redundant `MIST_FRAG`
                                    // pass on Frame 0 (kills the 26.2 ms `Home -> Reverse` hitch!).
                                    if !self.mist_valid {
                                        self.run_mist_pass(f);
                                    }
                                    if let Some(m) = self.fbo_mist.get() {
                                        self.run_kawase_2pass(m.tex, false, m.tex, 1.0, 0.0);
                                        self.last_stats.kawase_ran = true;
                                    }
                                } else {
                                    self.run_kawase_2pass(
                                        self.tex_carplay,
                                        false,
                                        self.tex_carplay,
                                        1.0,
                                        0.0,
                                    );
                                    self.last_stats.kawase_ran = true;
                                }
                                self.blur_valid = false;
                                self.blur_stage = CarPlayBlurStage::Empty;
                                self.retained_cp_blur = false;
                                self.blur_holds_reverse = false;
                            }
                        }
                        // On Frame 0 when `K1` just sampled 800x480 NV12 CarPlay, draw `bm = 1.0`
                        // (single 80x48 blur fetch, zero 800x480 RG16 fetch stacked on the same
                        // frame -> stays strictly < 12 ms on GC2000 with 0 missed VSync!).
                        let blur_mix = if frame0_ext_cp_kawase {
                            1.0
                        } else {
                            (1.0 - alpha).clamp(0.0, 1.0)
                        };
                        let rev_zoom = 1.0 + 0.04 * blur_mix;
                        self.draw_reverse_single_pass(target_fbo, blur_mix, rev_zoom, 0.0);
                        if f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015 {
                            self.draw_volume_layer(f, false);
                        }
                        return;
                    }
                    // Settled LiveVideo (alpha >= 0.999): 1-pass unobstructed FMVSS 111 fast path!
                    self.reverse_entry_blur_captured = true;
                    let vol_on =
                        f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015;
                    if vol_on {
                        // 1 tiny 200x120 K1 frost into fbo_blur_a ONLY (<=30 Hz; NEVER touches fbo_blur_b!)
                        if !self.vol_frost_valid || self.vol_frost_skip == 0 {
                            let rev_2d = self.active_reverse_tex();
                            let (rev_src, rev_ext) =
                                self.external_reverse_tex.unwrap_or((rev_2d, false));
                            self.run_vol_wing_frost(rev_src, rev_ext, rev_2d);
                            self.vol_frost_skip = 1;
                        } else {
                            self.vol_frost_skip = self.vol_frost_skip.saturating_sub(1);
                        }
                    } else {
                        self.vol_frost_valid = false;
                        self.vol_frost_skip = 0;
                    }
                    self.draw_reverse_single_pass(target_fbo, 0.0, 1.0, 0.0);
                    if vol_on {
                        self.draw_volume_layer(f, true);
                    }
                    return;
                }
                ReverseVisualMode::SignalUnavailable => {
                    // Degraded FMVSS 111 state: NO video lock -> pure #000000 obsidian + direct warning!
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
                        SCREEN_CENTER_X,
                        220.0,
                        FontWeight::Medium,
                        FONT_HEADING,
                        TextAlign::Center,
                        rgba(RGB_WHITE, 0.96),
                    );
                    self.text.push_text(
                        "Check surroundings directly",
                        SCREEN_CENTER_X,
                        266.0,
                        FontWeight::Regular,
                        FONT_CAPTION,
                        TextAlign::Center,
                        rgba(RGB_TEXT_SUB, 0.90),
                    );
                    self.flush_text(&ORTHO_800X480, false);
                    if f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015 {
                        self.draw_volume_layer(f, false);
                    }
                    return;
                }
                ReverseVisualMode::WarmingUpBlack => {
                    if f.cold_reverse_boot || f.reverse_hold_black_during_warmup {
                        // Cold boot / watchdog respawn directly into hardware Reverse, OR mid-Reverse
                        // camera re-lock after already displaying live video: hold pure #000000
                        // obsidian without compiling Home/mist shaders or flashing CarPlay/Home!
                        let gl = &self.gl;
                        unsafe {
                            (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                            (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                            (gl.disable)(GL_BLEND);
                            (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                            (gl.clear)(GL_COLOR_BUFFER_BIT);
                        }
                        if f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015 {
                            self.draw_volume_layer(f, false);
                        }
                        return;
                    }
                    // Drive #8: Stay 100% CRISP and UNBLURRED on outgoing view while ADV7182 warms up!
                    // Zero dimming veil, zero black cut, locked 60.0 fps!
                }
            }
        }

        // Single-phase seamless Reverse Exit: capture 1-shot Reverse snapshot ONCE on Frame 0 for
        // whichever exit phase begins (`HoldingCarPlay`, `UnblurringCarPlay`, or `DissolvingToNative`).
        if !in_reverse_screen
            && f.reverse_exit_phase != crate::state::ReverseExitPhase::Idle
            && !self.reverse_exit_blur_captured
        {
            self.reverse_exit_blur_captured = true;
            let rev_2d = self.active_reverse_tex();
            let (rev_src, rev_ext) = self.external_reverse_tex.unwrap_or((rev_2d, false));
            self.run_kawase_2pass(rev_src, rev_ext, rev_2d, 1.0, 0.0);
            self.blur_valid = false;
            self.blur_stage = CarPlayBlurStage::Empty;
            self.retained_cp_blur = false;
            self.blur_holds_reverse = true;
            self.blur_b_gen = self.blur_b_gen.wrapping_add(1);
            self.fbo_backdrop_cache = None;
            self.last_stats.kawase_ran = true;
        }

        // Reverse Exit `HoldingCarPlay` (rare `!carplay_video_ready` wait): hold calm `1.00x`
        // Reverse snapshot (ZERO 1.06x zoom-in, ZERO 0.14 smoke bounce!) until first IDR binds.
        if !in_reverse_screen
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::HoldingCarPlay
        {
            #[cfg(test)]
            {
                self.last_stats.reverse_exit_zoom = Some(1.0);
            }
            self.draw_reverse_single_pass(target_fbo, 1.0, 1.0, 0.0);
            if f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015 {
                self.draw_volume_layer(f, true);
            }
            return;
        }

        // ------------------------------------------------------------------
        // PASS 8c: PURE-OBSIDIAN STEP-3 LIFECYCLE OP SCREEN (#55)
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
            if (f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015)
                && f.wake_text > 0.015
            {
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
        // PASS 8d: WAVE 22B + WAVE 25 SCULPTED MAZDA CREST BOOT VEIL (`Obsidian Ghost`)
        // Pure #000000 backdrop + 1 tight 303x243 normal-map quad + bottom-right Kodo spinner
        // & device whisper (`< 0.35 ms` on Vivante GC2000; zero mist/Home draw calls!).
        // Also owns Stage A (`ExitingToCarPlay`, `140 ms`): fades crest cleanly down to pure
        // `#000000` with `0` CarPlay pixels drawn (zero additive flare, masks blank first IDR!)
        // before Stage B lifts live painted CarPlay out of obsidian!
        // ------------------------------------------------------------------
        let boot_veil_obsidian_frame = matches!(
            f.boot_veil_phase,
            crate::state::BootVeilPhase::Active | crate::state::BootVeilPhase::ExitingToCarPlay
        ) && f.confirm_active.is_none()
            && f.confirm_visual.is_none()
            && (!in_reverse_screen
                || (matches!(rev_mode, Some(ReverseVisualMode::WarmingUpBlack))
                    && !f.cold_reverse_boot
                    && !f.reverse_hold_black_during_warmup));
        if boot_veil_obsidian_frame {
            let rev_dissolve_to_veil = !in_reverse_screen
                && f.boot_veil_phase == crate::state::BootVeilPhase::Active
                && f.reverse_exit_phase == crate::state::ReverseExitPhase::DissolvingToNative;
            let (veil_a, veil_sc) = if rev_dissolve_to_veil {
                let rev_d = (1.0 - f.reverse_exit_progress.clamp(0.0, 1.0)).clamp(0.0, 1.0);
                #[cfg(test)]
                {
                    self.last_stats.reverse_exit_zoom = Some(1.0);
                }
                self.draw_reverse_single_pass(target_fbo, 1.0, 1.0, 1.0 - rev_d);
                ((1.0 - rev_d).clamp(0.0, 1.0), 1.0)
            } else {
                let gl = &self.gl;
                unsafe {
                    (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                    (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                    (gl.disable)(GL_BLEND);
                    (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                    (gl.clear)(GL_COLOR_BUFFER_BIT);
                }
                (f.boot_veil_alpha, f.boot_veil_scale)
            };
            self.draw_boot_veil_layer(engine, f, veil_a, veil_sc);
            if f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015 {
                self.draw_volume_layer(f, false);
            }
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
                self.last_stats.fullscreen_passes += 1;
                self.last_stats.fullscreen_blended_passes += 1;
            }
            return;
        }

        // Wave 25: Holding pure `#000000` obsidian while waiting for first live CarPlay IDR on
        // Door-Open Pre-Wake direct CarPlay entry or no-camera Reverse -> CarPlay lift (zero Home
        // flash, zero Top Bar flash, zero Boot Veil replay; Volume HUD still renders cleanly!).
        let waiting_dark_cp_idr = !in_reverse_screen
            && f.screen == Screen::CarPlay
            && f.cp_enter_from_boot_veil
            && !f.carplay_video_ready
            && f.confirm_active.is_none()
            && f.confirm_visual.is_none()
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::Idle;
        if waiting_dark_cp_idr {
            let gl = &self.gl;
            unsafe {
                (gl.bind_framebuffer)(GL_FRAMEBUFFER, target_fbo);
                (gl.viewport)(0, 0, SCREEN_W as GLsizei, SCREEN_H as GLsizei);
                (gl.disable)(GL_BLEND);
                (gl.clear_color)(0.0, 0.0, 0.0, 1.0);
                (gl.clear)(GL_COLOR_BUFFER_BIT);
            }
            if f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015 {
                self.draw_volume_layer(f, false);
            }
            return;
        }

        // ------------------------------------------------------------------
        // PASS 1 & 2: Quarter-res Mist + 1-Shot Dual-Kawase Blur over Live CarPlay
        // ------------------------------------------------------------------
        let reverse_unblur_cp = !in_reverse_screen
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::UnblurringCarPlay;
        let reverse_dissolve_native = !in_reverse_screen
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::DissolvingToNative;

        let mist_vis = if f.awake {
            crate::state::ease_out_cubic_01(f.wake_reveal_u / 0.50)
        } else {
            smoothstep(0.18, 0.96, f.wake)
        };
        let has_sharp_cp = self.has_sharp_carplay_surface();
        let has_live_cp = self.has_live_carplay_surface();
        let eff_cp_bg_vis = self.effective_cp_bg_vis(f);
        let cp_underlay_vis = if has_live_cp {
            f.cp_w.max(eff_cp_bg_vis * f.wake)
        } else {
            0.0
        };
        let cp_underlay_now = cp_underlay_vis > 0.015;

        let vol_visible = f.vol_phase != crate::state::VolHudPhase::Hidden || f.vol_alpha > 0.015;
        if !vol_visible {
            // Invalidate transient K1 wing frost once HUD hides so the next fresh Ignition never
            // samples a 1-frame stale `fbo_blur_a` from a prior screen/transition.
            self.vol_frost_valid = false;
            self.vol_frost_skip = 0;
        }
        let modal_w = if !in_reverse_screen
            && f.rev_w <= 0.001
            && (f.confirm_active.is_some() || f.confirm_visual.is_some())
        {
            f.confirm_w.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let modal_active = modal_w > 0.005;
        let modal_blur_cp =
            modal_active && f.screen == Screen::CarPlay && has_sharp_cp && !self.blur_holds_reverse;
        let settled_opaque_maps = f.screen == Screen::Maps
            && f.maps_w >= 0.995
            && f.map.pack_loaded
            && f.wake >= 0.96
            && !vol_visible
            && !modal_active
            && !reverse_dissolve_native;
        let pure_black_backdrop = !cp_underlay_now
            && mist_vis <= 0.0
            && !modal_active
            && !reverse_unblur_cp
            && !reverse_dissolve_native;
        let direct_crisp_cp = (f.screen == Screen::CarPlay
            || (in_reverse_screen && f.prev_screen == Screen::CarPlay))
            && f.cp_unblur >= 0.999
            && has_sharp_cp
            && !modal_active
            && !reverse_unblur_cp;
        // Fast single-pass CarPlay rack-focus un-blur (Home/Settings/Native -> CarPlay once fresh
        // sharp DMABUF IDR binds): uses the exact same 1-draw-call GL_BLEND-OFF early-return path
        // as Reverse->CarPlay (0 mist pass, 0 foreground planes, 0 Top Bar -> locked 60.0 fps!).
        let direct_cp_unblur = !in_reverse_screen
            && f.screen == Screen::CarPlay
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::Idle
            && has_sharp_cp
            && !modal_active
            && f.cp_unblur > 0.001
            && f.cp_unblur < 0.999;
        if direct_crisp_cp && self.carplay_dirty && !self.blur_holds_reverse {
            // Mark blur stale while settled on live crisp CarPlay so the next CarPlay -> Home,
            // CarPlay -> Confirm/USB modal, or CarPlay -> Reverse transition captures a fresh
            // pipelined 2-pass snapshot of the current frame.
            self.blur_valid = false;
            self.blur_stage = CarPlayBlurStage::Empty;
            self.retained_cp_blur = false;
        }

        // CRITICAL 60.0 FPS RULE (Walk-Up #4 P0 — Locked 60.0 fps CarPlay <-> Home):
        // - NEVER overwrite `fbo_blur_b` while it holds the Reverse exit blur (`blur_holds_reverse`).
        // - Pipeline CarPlay bokeh capture across 2 consecutive frames (`<= 1` offscreen FBO resolve
        //   per frame, `< 11 ms` GPU on GC2000!):
        //     * Frame 0: ONLY `K1` (`800x480 -> 160x96` into `fbo_blur_a`) + fast 1-tex direct blit
        //       (0 mist, 0 Home planes!).
        //     * Frame 1: ONLY `K2` (`160x96 -> 80x48` into `fbo_blur_b` with baked vibrancy,
        //       `< 0.5 ms`!) -> `COMPOSITE_FRAG` blur-only dissolve + smooth Home 3D plane entry!
        // - Freeze `fbo_mist` throughout `CarPlay <-> Home` transitions AND whenever CarPlay bokeh
        //   covers settled Home Stop 0 (`cp_bg_vis >= 0.99`, fixing the 55.1 fps Home+bokeh dip!).
        // - Keep settled Home bokeh strictly FROZEN at 0 Hz even while hot-screen CarPlay streams.
        let need_cp_blur = has_sharp_cp
            && !self.blur_holds_reverse
            && !reverse_unblur_cp
            && !reverse_dissolve_native
            && !direct_cp_unblur
            && cp_underlay_now
            && (f.cp_unblur < 0.99 || modal_blur_cp);
        let cp_blur_vib_gain = if f.cp_unblur < 0.99 || modal_blur_cp {
            0.78 + (0.68 - 0.78) * f.day_w
        } else {
            0.0
        };
        let cp_blur_vib_q = (cp_blur_vib_gain * 100.0).round() as i32;
        let entering_cp_dissolve = !in_reverse_screen
            && f.screen == Screen::CarPlay
            && f.reverse_exit_phase == crate::state::ReverseExitPhase::Idle
            && f.cp_enter_from.is_some()
            && f.cp_enter_plane_alpha > 0.005
            // Packed Maps pushes a full-screen 800x480 (384k px) blended canvas rect + cartography:
            // exclude it during `direct_cp_unblur` so GC2000 stays strictly inside the <= 160k px
            // NV12 `UNBLUR_EXT_FRAG` fill-rate budget (empty Maps still dissolves cleanly!).
            && !(direct_cp_unblur
                && f.cp_enter_from == Some(Screen::Maps)
                && f.map.pack_loaded);
        let animating_cp_transition = (f.cp_w > 0.001 && f.cp_w < 0.999)
            || entering_cp_dissolve
            || (f.screen == Screen::CarPlay && f.cp_unblur < 0.999);
        let animating_transition = animating_cp_transition || (modal_blur_cp && modal_w < 0.99);
        let pending_k2_stage = matches!(self.blur_stage, CarPlayBlurStage::Stage1PendingK2 { .. });
        let run_cp_kawase = need_cp_blur
            && !pending_k2_stage
            && (!self.blur_valid
                || (!animating_transition && !vol_visible && cp_blur_vib_q != self.blur_vib_q));
        let pipeline_k1_frame0 = run_cp_kawase
            && ((!modal_active && f.cp_w > 0.65) || (modal_blur_cp && modal_w < 0.50))
            && self.external_carplay_tex.is_some();
        let kawase_capture_fast_blit = pipeline_k1_frame0;

        // Two-shader ultra-fast Home clear backdrop while deferred `fbo_mist` / `mist` / `composite`
        // have not yet warmed on quiet idle frames (strictly scoped to `Screen::Home` so entering
        // Settings / FM / Maps / Reverse WarmingUp still compiles & renders mist+composite cleanly!).
        let fast_home_clear_backdrop = !self.is_mist_composite_ready()
            && f.screen == Screen::Home
            && f.screen_w[0] > 0.5
            && !cp_underlay_now
            && !modal_active
            && !reverse_unblur_cp
            && !reverse_dissolve_native
            && !settled_opaque_maps
            && !pure_black_backdrop;

        let cp_bokeh_covers_home = f.screen == Screen::Home
            && has_live_cp
            && self.blur_valid
            && !self.blur_holds_reverse
            && (eff_cp_bg_vis >= 0.99
                || (f.cp_w > 0.001
                    && f.carplay_live
                    && f.home_idx == crate::state::HOME_STOP_CARPLAY
                    && !f.device_horizon_open
                    && !f.pairing_horizon_open));

        let mist_eligible = !fast_home_clear_backdrop
            && !direct_crisp_cp
            && !direct_cp_unblur
            && !kawase_capture_fast_blit
            && !settled_opaque_maps
            && !pure_black_backdrop
            && !reverse_unblur_cp;
        let veil_exiting_home = f.boot_veil_phase == crate::state::BootVeilPhase::ExitingToHome
            && f.boot_veil_alpha > 0.002;
        let veil_home_reveal = if veil_exiting_home {
            (1.0 - f.boot_veil_alpha).clamp(0.0, 1.0)
        } else {
            1.0
        };
        if mist_eligible {
            if self.mist_fade < 1.0 {
                self.mist_fade = (self.mist_fade + (1.0 / 18.0)).min(1.0);
            }
            let day_w_changed = (f.day_w - self.last_mist_day_w).abs() > 0.005;
            let mist_screen_changed = f.screen != Screen::CarPlay
                && !cp_bokeh_covers_home
                && self.last_mist_screen != Some(f.screen);
            let mist_fading_in = self.mist_fade < 0.999;
            let mist_force_now = !self.mist_valid
                || f.wake < 0.999
                || day_w_changed
                || mist_screen_changed
                || veil_exiting_home
                || self.last_mist_veil_exiting;
            self.last_mist_veil_exiting = veil_exiting_home;
            // Keep `160x96` `MIST_FRAG` (`~0.35 ms` GPU) LIVE during Home/Settings scroll and
            // native transitions, refresh immediately on the first non-K1/K2 frame when returning
            // from CarPlay to a different native screen (e.g. `Home -> CarPlay -> Settings`), and
            // unfreeze during `CarPlay -> Greenlight` exit once `cp_w < 0.85`.
            let freeze_cp_mist = animating_cp_transition
                && (f.screen == Screen::CarPlay || (f.cp_w >= 0.85 && !mist_screen_changed));
            let freeze_mist = freeze_cp_mist
                || modal_animating
                || pending_k2_stage
                || (cp_bokeh_covers_home && !day_w_changed && f.wake >= 0.999);
            let mist_motion_30hz = active_scroll
                || native_motion_active
                || (f.screen != Screen::CarPlay && f.cp_w > 0.001 && f.cp_w < 0.85);
            let next_skip = if mist_motion_30hz { 1 } else { 2 };
            if mist_force_now && !(self.mist_valid && freeze_mist) {
                self.run_mist_pass(f);
                self.mist_frame_skip = next_skip;
            } else if freeze_mist {
                // Clear skip counter so the very first unfrozen frame refreshes mist immediately
                // (zero 2-frame debounce snap after exit!).
                self.mist_frame_skip = 0;
            } else if mist_fading_in {
                self.run_mist_pass(f);
                self.mist_frame_skip = 1;
            } else if self.mist_frame_skip == 0 {
                self.run_mist_pass(f);
                self.mist_frame_skip = next_skip;
            } else {
                self.mist_frame_skip -= 1;
            }
        }

        if let CarPlayBlurStage::Stage1PendingK2 { vib_gain_q } = self.blur_stage
            && !self.blur_holds_reverse
            && !reverse_unblur_cp
            && !reverse_dissolve_native
            && !direct_cp_unblur
            && !direct_crisp_cp
        {
            // Frame 1: finish tiny `< 0.5 ms` `160x96 -> 80x48` K2 pass from `fbo_blur_a` -> `fbo_blur_b`
            // with pre-baked vibrancy (ZERO external NV12 sampling!).
            if self.run_kawase_k2_from_a(vib_gain_q as f32 / 100.0) {
                self.blur_stage = CarPlayBlurStage::Ready;
                self.blur_valid = true;
                self.blur_holds_reverse = false;
                self.blur_vib_q = vib_gain_q;
                self.carplay_dirty = false;
            } else {
                self.blur_stage = CarPlayBlurStage::Empty;
            }
        } else if need_cp_blur {
            if run_cp_kawase {
                let (src_tex, is_ext) = self
                    .external_carplay_tex
                    .unwrap_or((self.tex_carplay, false));
                let sat_boost = if modal_blur_cp { 1.16 } else { 1.22 };
                if pipeline_k1_frame0 {
                    // Frame 0: ONLY 1 offscreen pass (`K1` `160x96` into `fbo_blur_a`) alongside
                    // direct CarPlay blit -> `< 11 ms` GPU, ZERO missed VSync!
                    if self.run_kawase_k1(src_tex, is_ext, self.tex_carplay, sat_boost) {
                        self.blur_stage = CarPlayBlurStage::Stage1PendingK2 {
                            vib_gain_q: cp_blur_vib_q,
                        };
                        self.blur_holds_reverse = false;
                        self.last_stats.kawase_ran = true;
                    }
                } else {
                    self.run_kawase_2pass(
                        src_tex,
                        is_ext,
                        self.tex_carplay,
                        sat_boost,
                        cp_blur_vib_gain,
                    );
                    self.blur_stage = CarPlayBlurStage::Ready;
                    self.blur_valid = true;
                    self.blur_holds_reverse = false;
                    self.blur_vib_q = cp_blur_vib_q;
                    self.carplay_dirty = false;
                    self.last_stats.kawase_ran = true;
                }
            }
        } else if vol_visible
            && has_sharp_cp
            && f.cp_w > 0.5
            && !reverse_unblur_cp
            && !direct_cp_unblur
        {
            // Concept #7 Frosted Right Wing on live CarPlay: 1 tiny 160x96 K1 pass into
            // `fbo_blur_a` ONLY (<=30 Hz, NEVER touches `fbo_blur_b`!).
            if !self.vol_frost_valid || (self.carplay_dirty && self.vol_frost_skip == 0) {
                let (src_tex, is_ext) = self
                    .external_carplay_tex
                    .unwrap_or((self.tex_carplay, false));
                self.run_vol_wing_frost(src_tex, is_ext, self.tex_carplay);
                self.vol_frost_skip = 1;
            } else {
                self.vol_frost_skip = self.vol_frost_skip.saturating_sub(1);
            }
        }
        self.skip_bg_cp_bind = !in_rev_now
            && f.screen != Screen::CarPlay
            && f.cp_w <= 0.001
            && f.cp_unblur <= 0.001
            && !direct_cp_unblur
            && !kawase_capture_fast_blit
            && self.blur_valid
            && !self.blur_holds_reverse;

        // ------------------------------------------------------------------
        // PASS 3: Single Non-Blended Full-Screen Base Composite (GL_BLEND OFF!)
        // ------------------------------------------------------------------
        let composite_transition = if reverse_unblur_cp {
            #[cfg(test)]
            {
                self.last_stats.reverse_exit_zoom = Some(1.0);
            }
            // Single seamless 240 ms easeOutCubic cross-dissolve: Reverse (1.00x) -> crisp CarPlay (1.00x).
            [0.0, 1.0, 0.0, 0.0]
        } else if direct_cp_unblur {
            if f.cp_enter_from_boot_veil {
                // Wave 22B Boot Veil -> CarPlay: smooth 1.12x -> 1.00x lift from pure #000000 obsidian!
                [0.0, 1.12, 1.0, 0.0]
            } else if self.blur_valid && !self.blur_holds_reverse {
                // Optical 1.18x -> 1.00x rack-focus un-blur from retained CarPlay bokeh
                [0.0, 1.18, 0.48, 0.0]
            } else {
                // Cold CarPlay attach without prior bokeh: smooth obsidian -> crisp CarPlay reveal
                [0.0, 1.04, 1.0, 0.0]
            }
        } else if reverse_dissolve_native {
            let d = (1.0 - f.reverse_exit_progress.clamp(0.0, 1.0)).clamp(0.0, 1.0);
            #[cfg(test)]
            {
                self.last_stats.reverse_exit_zoom = Some(1.0);
            }
            // CRITICAL: once `d <= 0.001` (final 1-2 frames of 240 ms easeOutCubic), clear
            // `transition[1]` back to `0.0` so `COMPOSITE_FRAG`'s `uTransition.y > 0.5 &&
            // uTransition.w <= 0.001` branch NEVER false-triggers and flashes 100% backup cam!
            if d > 0.001 {
                [modal_w, 1.0, 0.0, d]
            } else {
                [modal_w, 0.0, 0.0, 0.0]
            }
        } else {
            [modal_w, 0.0, 0.0, 0.0]
        };
        let unblurring_cp = reverse_unblur_cp || direct_cp_unblur;

        let unblur_fade_from_dark = if direct_cp_unblur && f.cp_enter_from.is_some() {
            (1.0 - f.cp_enter_start_bg_vis).clamp(0.0, 1.0)
        } else {
            0.0
        };

        if settled_opaque_maps || pure_black_backdrop || fast_home_clear_backdrop {
            let gl = &self.gl;
            let (bg_r, bg_g, bg_b) = if settled_opaque_maps && f.map.pack_loaded {
                (
                    day_mix(0.0, 0.055, f.day_w),
                    day_mix(0.0, 0.075, f.day_w),
                    day_mix(0.0, 0.106, f.day_w),
                )
            } else if fast_home_clear_backdrop {
                self.last_stats.used_fast_home_clear = true;
                (
                    day_mix(0.0, 0.028, f.day_w) * mist_vis,
                    day_mix(0.0, 0.033, f.day_w) * mist_vis,
                    day_mix(0.0, 0.044, f.day_w) * mist_vis,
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
            self.draw_base_composite(
                f,
                target_fbo,
                composite_transition,
                unblurring_cp,
                unblur_fade_from_dark,
                kawase_capture_fast_blit,
            );
        }

        // During ReverseExitPhase::UnblurringCarPlay, the 1-shot CarPlay->Home Kawase capture
        // frame, or the tail of `direct_cp_unblur` once the outgoing Greenlight plane has finished
        // dissolving (`p >= 0.55`), render ONLY the single-pass composite and optional Volume HUD
        // (0 overlapping foreground planes -> locked 60.0 fps!). During `p in 0.0..0.55`, allow
        // ONLY the single outgoing native plane + Top Bar to dissolve simultaneously over
        // `UNBLUR_EXT_FRAG` (exact unified mirror of `CarPlay -> Greenlight`!).
        if reverse_unblur_cp
            || kawase_capture_fast_blit
            || (direct_cp_unblur && !entering_cp_dissolve)
        {
            if f.boot_veil_visible() {
                self.draw_boot_veil_layer(engine, f, f.boot_veil_alpha, f.boot_veil_scale);
            }
            if vol_visible && f.wake_text > 0.015 {
                self.draw_volume_layer(f, false);
            }
            return;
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

        // Dissolve underlying foreground planes & Top Bar cleanly while B3 Confirm Overlay is open
        // (skips occluded 3D foreground plane draw calls completely once settled at modal_w >= 0.99!).
        let confirm_att = (1.0 - modal_w).clamp(0.0, 1.0);
        let native_reveal = if reverse_dissolve_native {
            f.reverse_exit_progress.clamp(0.0, 1.0)
        } else {
            1.0
        };
        let cp_att = if entering_cp_dissolve {
            f.cp_enter_plane_alpha.clamp(0.0, 1.0)
        } else {
            (1.0 - f.cp_w) * (1.0 - f.cp_unblur.clamp(0.0, 1.0))
        };
        // Strict non-overlapping Z-plane crossfade (0.50..0.90) guarantees AT MOST ONE 3D foreground
        // UI plane renders on any frame of any transition (eliminates dual-plane overdraw on GC2000!)
        // AND suppresses all native planes cleanly while settled NV12 CarPlay or B3 Confirm is active.
        // During unified `Greenlight -> CarPlay` entry (`entering_cp_dissolve`, `p < 0.55`), the
        // single outgoing native plane dissolves smoothly over `UNBLUR_EXT_FRAG`.
        let plane_gate = if self.last_stats.sampled_ext_carplay_composite && !entering_cp_dissolve {
            0.0
        } else {
            mist_vis * cp_att * confirm_att * veil_home_reveal
        };
        let ui_gate = confirm_att * native_reveal * cp_att * veil_home_reveal;
        let ui_vis = f.wake_text * ui_gate;
        let top_bar_vis = if entering_cp_dissolve {
            f.wake_text
                * confirm_att
                * native_reveal
                * f.cp_enter_plane_alpha.clamp(0.0, 1.0)
                * veil_home_reveal
        } else {
            f.wake_text
                * confirm_att
                * native_reveal
                * (1.0 - f.cp_unblur.clamp(0.0, 1.0))
                * veil_home_reveal
        };
        let day_boost = 1.0 + 0.25 * f.day_w;

        // ------------------------------------------------------------------
        // PASS 5: HOME 3D HORIZON PLANE (Z=1; symmetric 320 ms easeOutCubic + 4-stage First Breath!)
        // ------------------------------------------------------------------
        let home_vis = smoothstep(0.50, 0.90, f.screen_w[0]) * plane_gate;
        if home_vis > 0.015 {
            self.last_stats.active_ui_planes += 1;
            self.draw_home_plane(engine, f, home_vis, ui_gate, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 6: SETTINGS 3D HORIZON RIDGE & VALLEY PLANES (Z=2)
        // ------------------------------------------------------------------
        let set_vis = smoothstep(0.50, 0.90, f.screen_w[1]) * plane_gate;
        if set_vis > 0.015 {
            self.last_stats.active_ui_planes += 1;
            self.draw_settings_planes(engine, f, set_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 7: FM / USB AUDIO 3D HORIZON PLANE (Z=2)
        // ------------------------------------------------------------------
        let fm_vis = smoothstep(0.50, 0.90, f.screen_w[2]) * plane_gate;
        if fm_vis > 0.015 {
            self.last_stats.active_ui_planes += 1;
            self.draw_fm_plane(engine, f, fm_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 7a: OFFLINE VECTOR MAPS 3D HORIZON PLANE (Z=2, #24)
        // ------------------------------------------------------------------
        let maps_vis = smoothstep(0.50, 0.90, f.maps_w) * plane_gate;
        if maps_vis > 0.015 {
            self.last_stats.active_ui_planes += 1;
            self.draw_maps_plane(
                f,
                map_frame,
                maps_vis,
                ui_vis,
                day_boost,
                settled_opaque_maps,
            );
        }

        // ------------------------------------------------------------------
        // PASS 7b: CARPLAY STANDBY / PAIRING 3D HORIZON PLANE (Z=2, #28)
        // ------------------------------------------------------------------
        let standby_vis = smoothstep(0.50, 0.90, f.standby_w) * plane_gate * (1.0 - 0.88 * modal_w);
        if standby_vis > 0.015 {
            self.last_stats.active_ui_planes += 1;
            self.draw_carplay_standby_plane(engine, f, standby_vis, ui_vis, day_boost);
        }

        // ------------------------------------------------------------------
        // PASS 7c: NATIVE 3-TAB VEHICLE APP 3D HORIZON PLANE (Z=2, Wave 29)
        // ------------------------------------------------------------------
        let veh_vis = smoothstep(0.50, 0.90, f.vehicle_w) * plane_gate;
        if veh_vis > 0.015 {
            self.last_stats.active_ui_planes += 1;
            self.draw_vehicle_plane(engine, f, veh_vis, ui_vis, day_boost);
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
            && modal_w < 0.05
            && f.cp_w < 0.5
            && f.rev_w <= 0.001
        {
            self.ribbons.clear();
            self.text.clear();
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
                22.0,
                TextAlign::Center,
                [0.980, 0.860, 0.560, 0.94 * f.wake_text],
            );
            self.flush_text(&ORTHO_800X480, false);
        }

        // Dissolving Wave 22B Boot Veil (`ExitingToHome` or fallback `ExitingToCarPlay` over 140 ms).
        if !in_reverse_screen && f.boot_veil_visible() {
            self.draw_boot_veil_layer(engine, f, f.boot_veil_alpha, f.boot_veil_scale);
        }

        // Volume overlay renders on top of active view (Concept #7 Sculpted Right Crescent)
        if vol_visible && (in_reverse_screen || f.wake_text > 0.015) {
            let use_blur = !in_reverse_screen
                && f.rev_w <= 0.001
                && f.cp_w > 0.5
                && has_sharp_cp
                && self.vol_frost_valid;
            self.draw_volume_layer(f, use_blur);
        }

        // ------------------------------------------------------------------
        // PASS 8b: CONFIRMATION OVERLAY (SSP, Reboot, Clear Pairings, Uninstall, USB Key)
        // 0 draw calls when hidden or preempted by FMVSS 111 Reverse!
        // ------------------------------------------------------------------
        if !in_reverse_screen
            && f.rev_w <= 0.001
            && f.confirm_w > 0.01
            && (f.confirm_active.is_some() || f.confirm_visual.is_some())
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
            self.last_stats.fullscreen_passes += 1;
            self.last_stats.fullscreen_blended_passes += 1;
        }
    }

    /// Advance the triple-buffered streaming VBO ring to the next GPU-idle slot and reset
    /// monotonic per-frame append cursors (zero per-frame `glBufferData` CMA/GEM orphaning!).
    fn begin_frame_vbos(&mut self) {
        self.vbo_ribbon_ring.begin_frame();
        self.vbo_text_ring.begin_frame();
    }

    fn flush_ribbons(&mut self, mvp: &[f32; 16], feather: bool) {
        self.flush_ribbons_with_feather(
            mvp,
            feather.then_some(crate::layout::SETTINGS_LIST_STANDARD.feather()),
        );
    }

    pub(super) fn flush_ribbons_with_feather(
        &mut self,
        mvp: &[f32; 16],
        feather: Option<[f32; 5]>,
    ) {
        let req_count = self.ribbons.vertices().len();
        if req_count == 0 {
            return;
        }
        let Some(ribbon_prog) = self.ensure_ribbon() else {
            return;
        };
        let (vbo, first_vert, count, grew) =
            self.vbo_ribbon_ring
                .reserve_slice(&self.gl, req_count, size_of::<RibbonVertex>());
        if grew {
            self.last_stats.vbo_grow_count = self.last_stats.vbo_grow_count.saturating_add(1);
        }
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
            if let Some([top0, top1, bot0, bot_mid, bot_end]) = feather {
                (gl.uniform_4f)(ribbon_prog.u_feather, 1.0, top0, top1, bot0);
                (gl.uniform_2f)(ribbon_prog.u_feather_bot, bot_mid, bot_end);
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
        #[cfg(test)]
        {
            let mut area_px = 0.0f32;
            let mut i = 0usize;
            while i + 3 <= count {
                let x0 = verts[i].x.clamp(0.0, SCREEN_W as f32);
                let y0 = verts[i].y.clamp(0.0, SCREEN_H as f32);
                let x1 = verts[i + 1].x.clamp(0.0, SCREEN_W as f32);
                let y1 = verts[i + 1].y.clamp(0.0, SCREEN_H as f32);
                let x2 = verts[i + 2].x.clamp(0.0, SCREEN_W as f32);
                let y2 = verts[i + 2].y.clamp(0.0, SCREEN_H as f32);
                area_px += 0.5 * ((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)).abs();
                i += 3;
            }
            self.last_stats.blended_ribbon_px = self
                .last_stats
                .blended_ribbon_px
                .saturating_add(area_px.round() as u32);
        }
    }

    fn flush_text(&mut self, mvp: &[f32; 16], feather: bool) {
        self.flush_text_with_feather(
            mvp,
            feather.then_some(crate::layout::SETTINGS_LIST_STANDARD.feather()),
        );
    }

    pub(super) fn flush_text_with_feather(&mut self, mvp: &[f32; 16], feather: Option<[f32; 5]>) {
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
        let (vbo, first_vert, count, grew) =
            self.vbo_text_ring
                .reserve_slice(&self.gl, req_count, size_of::<TextVertex>());
        if grew {
            self.last_stats.vbo_grow_count = self.last_stats.vbo_grow_count.saturating_add(1);
        }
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
            if let Some([top0, top1, bot0, bot_mid, bot_end]) = feather {
                (gl.uniform_4f)(msdf_prog.u_feather, 1.0, top0, top1, bot0);
                (gl.uniform_2f)(msdf_prog.u_feather_bot, bot_mid, bot_end);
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
            let mut fbos = [0u32; 5];
            let mut fbo_n = 0usize;
            let mut texs = [0u32; 10];
            let mut tex_n = 0usize;
            if let Some(m) = self.fbo_mist.get() {
                fbos[fbo_n] = m.fbo;
                fbo_n += 1;
                texs[tex_n] = m.tex;
                tex_n += 1;
            }
            if let Some(bg) = self.fbo_backdrop.get() {
                fbos[fbo_n] = bg.fbo;
                fbo_n += 1;
                texs[tex_n] = bg.tex;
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
            if let Some(t) = self.tex_crest_normal.get() {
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
            let vbos = [self.vbo_fs_quad, self.vbo_mercury_quad, self.vbo_vol_strip];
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
            if let Some(p) = self.blit_2d.get() {
                (gl.delete_program)(p.prog);
            }
            if let Some(p) = self.unblur_ext.get() {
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
            if let Some(p) = self.crest_veil.get() {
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
