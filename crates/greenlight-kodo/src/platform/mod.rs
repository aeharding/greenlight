//! Platform GLES2 / DRM+GBM+EGL backend abstraction.
//!
//! Owned by the `Kodo Etnaviv` specialist (`t71`).

use core::ffi::c_void;

/// FourCC code `'XR24'` (`DRM_FORMAT_XRGB8888` / `GBM_FORMAT_XRGB8888`).
pub const DRM_FORMAT_XRGB8888: u32 = 0x3432_5258;
/// FourCC code `'AR24'` (`DRM_FORMAT_ARGB8888` / `GBM_FORMAT_ARGB8888`).
pub const DRM_FORMAT_ARGB8888: u32 = 0x3432_5241;
/// FourCC code `'NV12'` (`DRM_FORMAT_NV12`: 2-plane Y + interleaved UV 4:2:0).
pub const DRM_FORMAT_NV12: u32 = 0x3231_564e;
/// FourCC code `'YU12'` (`DRM_FORMAT_YUV420`: 3-plane Y + U + V 4:2:0).
pub const DRM_FORMAT_YUV420: u32 = 0x3231_5559;
/// FourCC code `'RG16'` (`DRM_FORMAT_RGB565`: 1-plane packed 16-bit RGB565, LINEAR).
/// Matches V4L2 `V4L2_PIX_FMT_RGB565` (`'RGBP'`) exported from i.MX6Q IPU2 IC `prpvf`.
pub const DRM_FORMAT_RGB565: u32 = 0x3631_4752;

/// VSYNC miss threshold in microseconds (Mazda 7" LVDS runs at 60.011 Hz = 16,664 us nominal).
pub const VSYNC_MISS_THRESHOLD_US: u64 = 17_500;

// EGL_EXT_image_dma_buf_import constants (from Khronos EGL/eglext.h)
pub const EGL_NONE: i32 = 0x3038;
pub const EGL_HEIGHT: i32 = 0x3056;
pub const EGL_WIDTH: i32 = 0x3057;
pub const EGL_LINUX_DMA_BUF_EXT: u32 = 0x3270;
pub const EGL_LINUX_DRM_FOURCC_EXT: i32 = 0x3271;
pub const EGL_DMA_BUF_PLANE0_FD_EXT: i32 = 0x3272;
pub const EGL_DMA_BUF_PLANE0_OFFSET_EXT: i32 = 0x3273;
pub const EGL_DMA_BUF_PLANE0_PITCH_EXT: i32 = 0x3274;
pub const EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT: i32 = 0x3443;
pub const EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT: i32 = 0x3444;
pub const EGL_DMA_BUF_PLANE1_FD_EXT: i32 = 0x3275;
pub const EGL_DMA_BUF_PLANE1_OFFSET_EXT: i32 = 0x3276;
pub const EGL_DMA_BUF_PLANE1_PITCH_EXT: i32 = 0x3277;
pub const EGL_DMA_BUF_PLANE2_FD_EXT: i32 = 0x3278;
pub const EGL_DMA_BUF_PLANE2_OFFSET_EXT: i32 = 0x3279;
pub const EGL_DMA_BUF_PLANE2_PITCH_EXT: i32 = 0x327A;
pub const EGL_YUV_COLOR_SPACE_HINT_EXT: i32 = 0x327B;
pub const EGL_SAMPLE_RANGE_HINT_EXT: i32 = 0x327C;
pub const EGL_YUV_CHROMA_HORIZONTAL_SITING_HINT_EXT: i32 = 0x327D;
pub const EGL_YUV_CHROMA_VERTICAL_SITING_HINT_EXT: i32 = 0x327E;
pub const EGL_ITU_REC709_EXT: i32 = 0x3280;
pub const EGL_YUV_NARROW_RANGE_EXT: i32 = 0x3283;
pub const EGL_YUV_CHROMA_SITING_0_EXT: i32 = 0x3284;

/// Maximum attribute array length for 3-plane YU12 + BT.709 hints + `EGL_NONE`.
pub const MAX_DMABUF_EGL_ATTRIBS: usize = 35;

#[derive(Debug, Clone, Copy, Default)]
pub struct SwapTelemetry {
    pub frame_delta_us: u64,
    pub missed_vsync: bool,
    pub gpu_wait_us: u64,
}

#[derive(Debug, Clone, Copy)]
pub struct ExternalVideoFrame {
    pub dmabuf_fd: i32,
    pub width: u32,
    pub height: u32,
    pub fourcc: u32,
    pub y_stride: u32,
    pub uv_offset: u32,
    pub uv_stride: u32,
}

/// Candidate probe result for `/dev/dri/card0..=card7` KMS selection (Issue #16).
///
/// On real Mazda i.MX6Q hardware with Vivante GC2000 enabled, `etnaviv` probes first and
/// claims `/dev/dri/card0` (0 connectors) while `imx-drm` binds ~125 ms later on `/dev/dri/card1`.
/// Always scan `card0..=card7`, skip render-only nodes (`!has_kms`), and prefer connected LVDS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DrmCardProbe {
    pub card_index: usize,
    pub has_kms: bool,
    pub is_lvds: bool,
}

/// Select the best KMS `/dev/dri/cardN` index from probed cards (prefer connected LVDS,
/// else first connected KMS card; never select a 0-connector render node like `etnaviv`).
pub fn select_kms_card(probes: &[DrmCardProbe]) -> Option<usize> {
    probes
        .iter()
        .find(|p| p.has_kms && p.is_lvds)
        .or_else(|| probes.iter().find(|p| p.has_kms))
        .map(|p| p.card_index)
}

/// Pure-Rust scanout BO ownership state machine for `drmModePageFlip` VSYNC flips.
///
/// Enforces the double-buffer safety invariant:
/// - `front_bo` (currently scanning out) is NEVER released when a page flip times out.
/// - `pending_bo` (submitted to `drmModePageFlip`) is promoted to `front_bo` and the old
///   `front_bo` is returned for `gbm_surface_release_buffer` ONLY when the kernel page-flip
///   completion handler actually fires.
#[derive(Debug, Clone, Copy)]
pub struct PageFlipTracker<B: Copy> {
    front_bo: Option<B>,
    pending_bo: Option<B>,
}

impl<B: Copy> Default for PageFlipTracker<B> {
    fn default() -> Self {
        Self::new()
    }
}

impl<B: Copy> PageFlipTracker<B> {
    pub const fn new() -> Self {
        Self {
            front_bo: None,
            pending_bo: None,
        }
    }

    pub const fn has_pending_flip(&self) -> bool {
        self.pending_bo.is_some()
    }

    /// Record the initial `drmModeSetCrtc` scanout buffer.
    pub fn on_initial_modeset(&mut self, bo: B) -> Option<B> {
        self.front_bo.replace(bo)
    }

    /// Record a BO submitted to `drmModePageFlip` (prior `front_bo` stays alive until VSYNC!).
    pub fn on_flip_submitted(&mut self, next_bo: B) {
        debug_assert!(self.pending_bo.is_none(), "overlapping page flip submitted");
        self.pending_bo = Some(next_bo);
    }

    /// Called ONLY after `drmHandleEvent` / `page_flip_handler` confirms VSYNC latch.
    /// Promotes `pending_bo` to `front_bo` and returns the superseded `front_bo` to release.
    pub fn on_flip_completed(&mut self) -> Option<B> {
        if let Some(next_bo) = self.pending_bo.take() {
            self.front_bo.replace(next_bo)
        } else {
            None
        }
    }

    /// Recovery path when `drmModePageFlip` fails immediately and `drmModeSetCrtc` takes over.
    /// Returns any superseded `front_bo` to release.
    pub fn on_set_crtc_recovery(&mut self, next_bo: B) -> Option<B> {
        self.front_bo.replace(next_bo)
    }

    /// Take both BOs during surface teardown so each locked GBM BO is released cleanly.
    pub fn take_all(&mut self) -> (Option<B>, Option<B>) {
        (self.front_bo.take(), self.pending_bo.take())
    }
}

pub trait GlSurface {
    fn width(&self) -> u32;
    fn height(&self) -> u32;
    fn get_proc_address(&self, name: &str) -> *const c_void;
    fn make_current(&mut self) -> Result<(), String>;
    fn swap_buffers(&mut self) -> Result<SwapTelemetry, String>;
}

/// Build a `SwapTelemetry` sample from exact frame delta and GPU/VSYNC wait durations.
///
/// Flags `missed_vsync` strictly when `frame_delta_us > VSYNC_MISS_THRESHOLD_US` (17,500 us).
#[inline]
pub fn compute_swap_telemetry(frame_delta_us: u64, gpu_wait_us: u64) -> SwapTelemetry {
    SwapTelemetry {
        frame_delta_us,
        missed_vsync: frame_delta_us > VSYNC_MISS_THRESHOLD_US,
        gpu_wait_us,
    }
}

/// Build a zero-allocation `EGL_EXT_image_dma_buf_import` attribute list for:
/// - CODA960 `NV12` (2-plane) or `YU12` (3-plane `DRM_FORMAT_YUV420`) video frames with BT.709
///   narrow-range color space hints matching Apple CarPlay H.264 output.
/// - IPU2 IC `RG16` (1-plane packed `DRM_FORMAT_RGB565`, LINEAR) rear-camera frames with no
///   Plane 1/2 attributes and no `EGL_YUV_*` hints (forbidden on RGB formats by Khronos spec).
///
/// For `YU12`, if `explicit_v_offset` is `None`, the V plane offset is derived as
/// `frame.uv_offset + frame.uv_stride * (frame.height / 2)` (matching `greenlight-vpu`).
pub fn build_dmabuf_egl_attribs(
    frame: &ExternalVideoFrame,
    explicit_v_offset: Option<u32>,
) -> Result<([i32; MAX_DMABUF_EGL_ATTRIBS], usize), String> {
    build_dmabuf_egl_attribs_with_modifier(frame, explicit_v_offset, None)
}

/// Same as [`build_dmabuf_egl_attribs`], with an optional Plane 0 DRM format modifier
/// (`EGL_EXT_image_dma_buf_import_modifiers`, e.g. `Some(0)` for `DRM_FORMAT_MOD_LINEAR` on
/// packed `DRM_FORMAT_RGB565` camera DMABUFs).
pub fn build_dmabuf_egl_attribs_with_modifier(
    frame: &ExternalVideoFrame,
    explicit_v_offset: Option<u32>,
    plane0_modifier: Option<u64>,
) -> Result<([i32; MAX_DMABUF_EGL_ATTRIBS], usize), String> {
    if frame.dmabuf_fd < 0 {
        return Err(format!("invalid DMABUF fd: {}", frame.dmabuf_fd));
    }
    if frame.width == 0 || frame.height == 0 {
        return Err(format!(
            "invalid video dimensions: {}x{}",
            frame.width, frame.height
        ));
    }

    let mut attrs = [EGL_NONE; MAX_DMABUF_EGL_ATTRIBS];
    let mut i = 0usize;
    let mut push = |k: i32, v: i32| {
        attrs[i] = k;
        attrs[i + 1] = v;
        i += 2;
    };

    if frame.fourcc == DRM_FORMAT_RGB565 {
        let min_stride = frame
            .width
            .checked_mul(2)
            .ok_or_else(|| format!("RGB565 width overflow: {}", frame.width))?;
        if frame.y_stride < min_stride {
            return Err(format!(
                "RGB565 y_stride ({}) smaller than width * 2 ({})",
                frame.y_stride, min_stride
            ));
        }

        push(EGL_WIDTH, frame.width as i32);
        push(EGL_HEIGHT, frame.height as i32);
        push(EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_RGB565 as i32);

        // Plane 0: packed 16-bit RGB565 (no Plane 1/2, no EGL_YUV_* hints).
        push(EGL_DMA_BUF_PLANE0_FD_EXT, frame.dmabuf_fd);
        push(EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0);
        push(EGL_DMA_BUF_PLANE0_PITCH_EXT, frame.y_stride as i32);
        if let Some(modifier) = plane0_modifier {
            push(
                EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT,
                (modifier & 0xFFFF_FFFF) as u32 as i32,
            );
            push(
                EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT,
                ((modifier >> 32) & 0xFFFF_FFFF) as u32 as i32,
            );
        }

        attrs[i] = EGL_NONE;
        i += 1;
        return Ok((attrs, i));
    }

    if (frame.width & 1) != 0 || (frame.height & 1) != 0 {
        return Err(format!(
            "4:2:0 video dimensions must be even, got {}x{}",
            frame.width, frame.height
        ));
    }
    if frame.y_stride < frame.width {
        return Err(format!(
            "y_stride ({}) smaller than width ({})",
            frame.y_stride, frame.width
        ));
    }
    if frame.uv_stride == 0 {
        return Err("uv_stride must be non-zero".to_string());
    }

    let is_yu12 = match frame.fourcc {
        DRM_FORMAT_NV12 => false,
        DRM_FORMAT_YUV420 => true,
        other => {
            return Err(format!(
                "unsupported DMABUF fourcc 0x{other:08x} (expected NV12, YU12, or RG16)"
            ));
        }
    };

    push(EGL_WIDTH, frame.width as i32);
    push(EGL_HEIGHT, frame.height as i32);
    push(EGL_LINUX_DRM_FOURCC_EXT, frame.fourcc as i32);

    // Plane 0: Luma (Y)
    push(EGL_DMA_BUF_PLANE0_FD_EXT, frame.dmabuf_fd);
    push(EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0);
    push(EGL_DMA_BUF_PLANE0_PITCH_EXT, frame.y_stride as i32);

    // Plane 1: Interleaved UV (NV12) or U (YU12)
    push(EGL_DMA_BUF_PLANE1_FD_EXT, frame.dmabuf_fd);
    push(EGL_DMA_BUF_PLANE1_OFFSET_EXT, frame.uv_offset as i32);
    push(EGL_DMA_BUF_PLANE1_PITCH_EXT, frame.uv_stride as i32);

    // Plane 2: V plane (YU12 only)
    if is_yu12 {
        let v_offset = explicit_v_offset.unwrap_or_else(|| {
            frame
                .uv_offset
                .saturating_add(frame.uv_stride.saturating_mul(frame.height / 2))
        });
        push(EGL_DMA_BUF_PLANE2_FD_EXT, frame.dmabuf_fd);
        push(EGL_DMA_BUF_PLANE2_OFFSET_EXT, v_offset as i32);
        push(EGL_DMA_BUF_PLANE2_PITCH_EXT, frame.uv_stride as i32);
    }

    // Apple CarPlay H.264 stream colorimetry: ITU-R BT.709 limited (narrow) range, cosited chroma.
    push(EGL_YUV_COLOR_SPACE_HINT_EXT, EGL_ITU_REC709_EXT);
    push(EGL_SAMPLE_RANGE_HINT_EXT, EGL_YUV_NARROW_RANGE_EXT);
    push(
        EGL_YUV_CHROMA_HORIZONTAL_SITING_HINT_EXT,
        EGL_YUV_CHROMA_SITING_0_EXT,
    );
    push(
        EGL_YUV_CHROMA_VERTICAL_SITING_HINT_EXT,
        EGL_YUV_CHROMA_SITING_0_EXT,
    );

    attrs[i] = EGL_NONE;
    i += 1;

    Ok((attrs, i))
}

#[cfg(all(target_os = "linux", feature = "drm-egl"))]
pub mod drm_egl;

#[cfg(test)]
mod tests {
    use super::*;

    fn kv_lookup(attrs: &[i32], key: i32) -> Option<i32> {
        let mut idx = 0;
        while idx + 1 < attrs.len() && attrs[idx] != EGL_NONE {
            if attrs[idx] == key {
                return Some(attrs[idx + 1]);
            }
            idx += 2;
        }
        None
    }

    #[test]
    fn swap_telemetry_flags_missed_vsync_above_17500_us() {
        let ok_nominal = compute_swap_telemetry(16_664, 4_200);
        assert_eq!(ok_nominal.frame_delta_us, 16_664);
        assert_eq!(ok_nominal.gpu_wait_us, 4_200);
        assert!(!ok_nominal.missed_vsync);

        let ok_boundary = compute_swap_telemetry(17_500, 5_000);
        assert!(!ok_boundary.missed_vsync);

        let missed = compute_swap_telemetry(17_501, 12_100);
        assert!(missed.missed_vsync);
        assert_eq!(missed.frame_delta_us, 17_501);
        assert_eq!(missed.gpu_wait_us, 12_100);
    }

    #[test]
    fn dmabuf_egl_attribs_nv12_bt709_narrow() {
        let frame = ExternalVideoFrame {
            dmabuf_fd: 17,
            width: 800,
            height: 480,
            fourcc: DRM_FORMAT_NV12,
            y_stride: 800,
            uv_offset: 800 * 480,
            uv_stride: 800,
        };
        let (attrs, len) = build_dmabuf_egl_attribs(&frame, None).expect("NV12 attribs");
        assert_eq!(len, 27);
        assert_eq!(attrs[len - 1], EGL_NONE);

        assert_eq!(kv_lookup(&attrs[..len], EGL_WIDTH), Some(800));
        assert_eq!(kv_lookup(&attrs[..len], EGL_HEIGHT), Some(480));
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_LINUX_DRM_FOURCC_EXT),
            Some(DRM_FORMAT_NV12 as i32)
        );
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_FD_EXT), Some(17));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_OFFSET_EXT), Some(0));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_PITCH_EXT), Some(800));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE1_FD_EXT), Some(17));
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE1_OFFSET_EXT),
            Some(384_000)
        );
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE1_PITCH_EXT), Some(800));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE2_FD_EXT), None);
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_YUV_COLOR_SPACE_HINT_EXT),
            Some(EGL_ITU_REC709_EXT)
        );
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_SAMPLE_RANGE_HINT_EXT),
            Some(EGL_YUV_NARROW_RANGE_EXT)
        );
    }

    #[test]
    fn dmabuf_egl_attribs_yu12_three_planes_derived_and_explicit_v() {
        let frame = ExternalVideoFrame {
            dmabuf_fd: 21,
            width: 800,
            height: 480,
            fourcc: DRM_FORMAT_YUV420,
            y_stride: 800,
            uv_offset: 800 * 480,
            uv_stride: 400,
        };
        let (attrs, len) = build_dmabuf_egl_attribs(&frame, None).expect("YU12 attribs");
        assert_eq!(len, 33);
        assert_eq!(attrs[len - 1], EGL_NONE);
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE2_FD_EXT), Some(21));
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE2_OFFSET_EXT),
            Some(384_000 + 400 * 240)
        );
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE2_PITCH_EXT), Some(400));

        let (attrs_exp, len_exp) =
            build_dmabuf_egl_attribs(&frame, Some(500_000)).expect("YU12 explicit V");
        assert_eq!(
            kv_lookup(&attrs_exp[..len_exp], EGL_DMA_BUF_PLANE2_OFFSET_EXT),
            Some(500_000)
        );
    }

    #[test]
    fn dmabuf_egl_attribs_rg16_single_plane_no_yuv_hints() {
        let frame = ExternalVideoFrame {
            dmabuf_fd: 31,
            width: 800,
            height: 480,
            fourcc: DRM_FORMAT_RGB565,
            y_stride: 1600,
            uv_offset: 0,
            uv_stride: 0,
        };
        let (attrs, len) = build_dmabuf_egl_attribs(&frame, None).expect("RG16 attribs");
        assert_eq!(len, 13);
        assert_eq!(attrs[len - 1], EGL_NONE);

        assert_eq!(kv_lookup(&attrs[..len], EGL_WIDTH), Some(800));
        assert_eq!(kv_lookup(&attrs[..len], EGL_HEIGHT), Some(480));
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_LINUX_DRM_FOURCC_EXT),
            Some(DRM_FORMAT_RGB565 as i32)
        );
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_FD_EXT), Some(31));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_OFFSET_EXT), Some(0));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_PITCH_EXT), Some(1600));
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT), None);
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT), None);
        // Single-plane packed RGB565 must NOT emit Plane 1/2 or any EGL_YUV_* hint.
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE1_FD_EXT), None);
        assert_eq!(kv_lookup(&attrs[..len], EGL_DMA_BUF_PLANE2_FD_EXT), None);
        assert_eq!(kv_lookup(&attrs[..len], EGL_YUV_COLOR_SPACE_HINT_EXT), None);
        assert_eq!(kv_lookup(&attrs[..len], EGL_SAMPLE_RANGE_HINT_EXT), None);
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_YUV_CHROMA_HORIZONTAL_SITING_HINT_EXT),
            None
        );
        assert_eq!(
            kv_lookup(&attrs[..len], EGL_YUV_CHROMA_VERTICAL_SITING_HINT_EXT),
            None
        );

        // With explicit DRM_FORMAT_MOD_LINEAR (0) modifier (verified on GC2000 Etnaviv silicon)
        let (mod_attrs, mod_len) =
            build_dmabuf_egl_attribs_with_modifier(&frame, None, Some(0)).expect("RG16 linear mod");
        assert_eq!(mod_len, 17);
        assert_eq!(mod_attrs[mod_len - 1], EGL_NONE);
        assert_eq!(
            kv_lookup(&mod_attrs[..mod_len], EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT),
            Some(0)
        );
        assert_eq!(
            kv_lookup(&mod_attrs[..mod_len], EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT),
            Some(0)
        );
        assert_eq!(kv_lookup(&mod_attrs[..mod_len], EGL_DMA_BUF_PLANE1_FD_EXT), None);
        assert_eq!(kv_lookup(&mod_attrs[..mod_len], EGL_YUV_COLOR_SPACE_HINT_EXT), None);
    }

    #[test]
    fn dmabuf_egl_attribs_rg16_rejects_too_narrow_stride() {
        let frame = ExternalVideoFrame {
            dmabuf_fd: 31,
            width: 800,
            height: 480,
            fourcc: DRM_FORMAT_RGB565,
            y_stride: 1599,
            uv_offset: 0,
            uv_stride: 0,
        };
        assert!(build_dmabuf_egl_attribs(&frame, None).is_err());
        assert!(build_dmabuf_egl_attribs(&ExternalVideoFrame { dmabuf_fd: -1, ..frame }, None).is_err());
    }

    #[test]
    fn dmabuf_egl_attribs_rejects_invalid_inputs() {
        let base = ExternalVideoFrame {
            dmabuf_fd: 9,
            width: 800,
            height: 480,
            fourcc: DRM_FORMAT_NV12,
            y_stride: 800,
            uv_offset: 384_000,
            uv_stride: 800,
        };
        assert!(build_dmabuf_egl_attribs(&ExternalVideoFrame { dmabuf_fd: -1, ..base }, None).is_err());
        assert!(build_dmabuf_egl_attribs(&ExternalVideoFrame { width: 801, ..base }, None).is_err());
        assert!(build_dmabuf_egl_attribs(&ExternalVideoFrame { y_stride: 400, ..base }, None).is_err());
        assert!(build_dmabuf_egl_attribs(&ExternalVideoFrame { fourcc: DRM_FORMAT_XRGB8888, ..base }, None).is_err());
    }

    struct MockSurface {
        swaps: u32,
    }

    impl GlSurface for MockSurface {
        fn width(&self) -> u32 {
            800
        }
        fn height(&self) -> u32 {
            480
        }
        fn get_proc_address(&self, _name: &str) -> *const c_void {
            core::ptr::null()
        }
        fn make_current(&mut self) -> Result<(), String> {
            Ok(())
        }
        fn swap_buffers(&mut self) -> Result<SwapTelemetry, String> {
            self.swaps += 1;
            Ok(compute_swap_telemetry(16_664, 3_500))
        }
    }

    #[test]
    fn select_kms_card_skips_etnaviv_card0_and_prefers_imx_drm_lvds() {
        // Real Mazda GC2000 boot: etnaviv claims card0 (no connectors), imx-drm claims card1 (LVDS)
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe { card_index: 0, has_kms: false, is_lvds: false },
                DrmCardProbe { card_index: 1, has_kms: true, is_lvds: true },
            ]),
            Some(1)
        );
        // Prefer LVDS card over non-LVDS KMS card even if non-LVDS comes earlier
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe { card_index: 0, has_kms: true, is_lvds: false },
                DrmCardProbe { card_index: 2, has_kms: true, is_lvds: true },
            ]),
            Some(2)
        );
        // Fallback to non-LVDS KMS card when no LVDS connector exists
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe { card_index: 0, has_kms: false, is_lvds: false },
                DrmCardProbe { card_index: 1, has_kms: true, is_lvds: false },
            ]),
            Some(1)
        );
        // Render-only etnaviv card0 alone -> None (triggers retry while waiting for imx-drm)
        assert_eq!(
            select_kms_card(&[
                DrmCardProbe { card_index: 0, has_kms: false, is_lvds: false },
            ]),
            None
        );
    }

    #[test]
    fn page_flip_tracker_preserves_front_bo_on_timeout_until_completion() {
        let mut tracker = PageFlipTracker::<u32>::new();
        assert!(!tracker.has_pending_flip());

        // Frame 0: initial SetCrtc
        assert_eq!(tracker.on_initial_modeset(101), None);
        assert!(!tracker.has_pending_flip());

        // Frame 1: submit flip to BO 102; simulate poll timeout -> NO BO released yet!
        tracker.on_flip_submitted(102);
        assert!(tracker.has_pending_flip());

        // Delayed VSYNC completion arrives later -> promotes 102 and releases ONLY old front 101
        assert_eq!(tracker.on_flip_completed(), Some(101));
        assert!(!tracker.has_pending_flip());

        // Frame 2: normal flip to BO 103 completes -> releases 102
        tracker.on_flip_submitted(103);
        assert_eq!(tracker.on_flip_completed(), Some(102));

        // Teardown with a pending flip still in flight returns both locked BOs cleanly
        tracker.on_flip_submitted(104);
        assert_eq!(tracker.take_all(), (Some(103), Some(104)));
        assert!(!tracker.has_pending_flip());
    }

    #[test]
    fn gl_surface_trait_contract_preserved() {
        let mut s = MockSurface { swaps: 0 };
        assert_eq!(s.width(), 800);
        assert_eq!(s.height(), 480);
        assert!(s.get_proc_address("glClear").is_null());
        s.make_current().unwrap();
        let t = s.swap_buffers().unwrap();
        assert!(!t.missed_vsync);
        assert_eq!(s.swaps, 1);
    }
}
