//! Linux ARMv7 DRM/KMS + GBM + EGL (`imx-drm` + `etnaviv` kmsro) & zero-copy
//! `EGL_EXT_image_dma_buf_import` backend for Vivante GC2000.
//!
//! Architecture & Safety Guarantees:
//! - **Zero build-time `.so` link dependencies**: runtime `libc::dlopen` / `libc::dlsym`
//!   of `libdrm.so.2`, `libgbm.so.1`, `libEGL.so.1`, and `libGLESv2.so.2`, so `greenlight-kodo`
//!   cross-compiles cleanly on macOS and ARMv7 Docker without target Mesa dev headers/libs.
//! - **Split KMS + Render (`kmsro`)**: opens `/dev/dri/card0` (`imx-drm` LVDS 800x480@60)
//!   as sole DRM master; Mesa's `imx-drm_dri.so` transparently pairs with `/dev/dri/renderD128`
//!   (`etnaviv` Vivante GC2000/GC320) via `gbm_create_device(drm_fd)` and
//!   `eglGetPlatformDisplay(EGL_PLATFORM_GBM_KHR, gbm_dev, NULL)`.
//! - **Double-buffered VSYNC scanout**: `GBM_FORMAT_XRGB8888` (`GBM_BO_USE_SCANOUT |
//!   GBM_BO_USE_RENDERING`) with per-BO cached KMS `fb_id` (`gbm_bo_set_user_data`) and
//!   blocking `poll()` + `drmModePageFlip` + `drmHandleEvent` tracking exact kernel VSYNC
//!   `frame_delta_us` and flagging `missed_vsync` when `> 17_500 us`.
//! - **Zero-copy CODA960 CarPlay video**: `EglDmabufImporter` caches `EGLImageKHR` handles
//!   created via `eglCreateImageKHR(EGL_LINUX_DMA_BUF_EXT)` for `NV12` / `YU12` frames with
//!   `EGL_ITU_REC709_EXT` + `EGL_YUV_NARROW_RANGE_EXT` hints and binds them to
//!   `GL_TEXTURE_EXTERNAL_OES` via `glEGLImageTargetTexture2DOES`.
//! - **0ms FMVSS 111 Reverse preemption**: `disable_overlay_plane()` / `preempt_for_reverse()`
//!   executes a single immediate `drmModeSetPlane(fd, overlay_plane_id, 0, ...)` matching
//!   `crates/greenlight-daemon/src/display.rs`.

use crate::platform::{
    build_dmabuf_egl_attribs_with_modifier, compute_swap_telemetry, ExternalVideoFrame, GlSurface,
    PageFlipTracker, SwapTelemetry, DRM_FORMAT_ARGB8888, DRM_FORMAT_NV12, DRM_FORMAT_RGB565,
    DRM_FORMAT_XRGB8888, DRM_FORMAT_YUV420, EGL_LINUX_DMA_BUF_EXT, EGL_NONE,
};
use core::ffi::{c_char, c_int, c_uint, c_ulong, c_void, CStr};
use std::ffi::CString;
use std::fs::{File, OpenOptions};
use std::os::unix::io::{AsRawFd, RawFd};
use std::ptr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

// ---------------------------------------------------------------------------
// DRM / GBM / EGL / GLES2 C ABI Constants (verified against Bookworm armhf)
// ---------------------------------------------------------------------------

const DRM_CLIENT_CAP_UNIVERSAL_PLANES: u64 = 2;
const DRM_MODE_OBJECT_PLANE: u32 = 0xeeee_eeee;
const DRM_MODE_CONNECTED: u32 = 1;
const DRM_MODE_CONNECTOR_LVDS: u32 = 7;
const DRM_MODE_TYPE_PREFERRED: u32 = 1 << 3;
const DRM_MODE_PAGE_FLIP_EVENT: u32 = 0x01;
const DRM_EVENT_CONTEXT_VERSION: c_int = 2;

const GBM_FORMAT_XRGB8888: u32 = DRM_FORMAT_XRGB8888;
const GBM_BO_USE_SCANOUT: u32 = 1 << 0;
const GBM_BO_USE_RENDERING: u32 = 1 << 2;

const EGL_FALSE: u32 = 0;
const EGL_PLATFORM_GBM_KHR: u32 = 0x31D7;
const EGL_OPENGL_ES_API: u32 = 0x30A0;
const EGL_OPENGL_ES2_BIT: i32 = 0x0004;
const EGL_WINDOW_BIT: i32 = 0x0004;
const EGL_SURFACE_TYPE: i32 = 0x3033;
const EGL_RED_SIZE: i32 = 0x3024;
const EGL_GREEN_SIZE: i32 = 0x3023;
const EGL_BLUE_SIZE: i32 = 0x3022;
const EGL_ALPHA_SIZE: i32 = 0x3021;
const EGL_DEPTH_SIZE: i32 = 0x3025;
const EGL_STENCIL_SIZE: i32 = 0x3026;
const EGL_NATIVE_VISUAL_ID: i32 = 0x302E;
const EGL_RENDERABLE_TYPE: i32 = 0x3040;
const EGL_CONTEXT_CLIENT_VERSION: i32 = 0x3098;
const EGL_EXTENSIONS: i32 = 0x3055;

const GL_VENDOR: u32 = 0x1F00;
const GL_RENDERER: u32 = 0x1F01;
const GL_VERSION: u32 = 0x1F02;
const GL_TEXTURE_2D: u32 = 0x0DE1;
const GL_TEXTURE_EXTERNAL_OES: u32 = 0x8D65;
const GL_TEXTURE0: u32 = 0x84C0;
const GL_ACTIVE_TEXTURE: u32 = 0x84E0;
const GL_TEXTURE_MAG_FILTER: u32 = 0x2800;
const GL_TEXTURE_MIN_FILTER: u32 = 0x2801;
const GL_TEXTURE_WRAP_S: u32 = 0x2802;
const GL_TEXTURE_WRAP_T: u32 = 0x2803;
const GL_LINEAR: i32 = 0x2601;
const GL_CLAMP_TO_EDGE: i32 = 0x812F;

// ---------------------------------------------------------------------------
// Opaque & C-Layout FFI Types (libdrm 2.4.114 / Mesa GBM / Khronos EGL)
// ---------------------------------------------------------------------------

type GbmDevice = c_void;
type GbmSurface = c_void;
type GbmBo = c_void;
type EglDisplay = *mut c_void;
type EglConfig = *mut c_void;
type EglContext = *mut c_void;
type EglSurface = *mut c_void;
type EglImageKhr = *mut c_void;

const EGL_NO_DISPLAY: EglDisplay = ptr::null_mut();
const EGL_NO_CONTEXT: EglContext = ptr::null_mut();
const EGL_NO_SURFACE: EglSurface = ptr::null_mut();
const EGL_NO_IMAGE_KHR: EglImageKhr = ptr::null_mut();

#[repr(C)]
union GbmBoHandle {
    ptr: *mut c_void,
    s32: i32,
    u32_: u32,
    s64: i64,
    u64_: u64,
}

#[repr(C)]
struct DrmModeRes {
    count_fbs: c_int,
    fbs: *mut u32,
    count_crtcs: c_int,
    crtcs: *mut u32,
    count_connectors: c_int,
    connectors: *mut u32,
    count_encoders: c_int,
    encoders: *mut u32,
    min_width: u32,
    max_width: u32,
    min_height: u32,
    max_height: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct DrmModeModeInfo {
    clock: u32,
    hdisplay: u16,
    hsync_start: u16,
    hsync_end: u16,
    htotal: u16,
    hskew: u16,
    vdisplay: u16,
    vsync_start: u16,
    vsync_end: u16,
    vtotal: u16,
    vscan: u16,
    vrefresh: u32,
    flags: u32,
    type_: u32,
    name: [c_char; 32],
}

#[repr(C)]
struct DrmModeCrtc {
    crtc_id: u32,
    buffer_id: u32,
    x: u32,
    y: u32,
    width: u32,
    height: u32,
    mode_valid: c_int,
    mode: DrmModeModeInfo,
    gamma_size: c_int,
}

#[repr(C)]
struct DrmModeEncoder {
    encoder_id: u32,
    encoder_type: u32,
    crtc_id: u32,
    possible_crtcs: u32,
    possible_clones: u32,
}

#[repr(C)]
struct DrmModeConnector {
    connector_id: u32,
    encoder_id: u32,
    connector_type: u32,
    connector_type_id: u32,
    connection: u32,
    mm_width: u32,
    mm_height: u32,
    subpixel: u32,
    count_modes: c_int,
    modes: *mut DrmModeModeInfo,
    count_props: c_int,
    props: *mut u32,
    prop_values: *mut u64,
    count_encoders: c_int,
    encoders: *mut u32,
}

#[repr(C)]
struct DrmModePlaneRes {
    count_planes: u32,
    planes: *mut u32,
}

#[repr(C)]
struct DrmModePlane {
    count_formats: u32,
    formats: *mut u32,
    plane_id: u32,
    crtc_id: u32,
    fb_id: u32,
    crtc_x: u32,
    crtc_y: u32,
    x: u32,
    y: u32,
    possible_crtcs: u32,
    gamma_size: u32,
}

#[repr(C)]
struct DrmModeObjectProperties {
    count_props: u32,
    props: *mut u32,
    prop_values: *mut u64,
}

#[repr(C)]
struct DrmModePropertyRes {
    prop_id: u32,
    flags: u32,
    name: [c_char; 32],
    count_values: c_int,
    values: *mut u64,
    count_enums: c_int,
    enums: *mut c_void,
    count_blobs: c_int,
    blob_ids: *mut u32,
}

#[repr(C)]
struct DrmEventContext {
    version: c_int,
    vblank_handler: Option<
        unsafe extern "C" fn(
            fd: c_int,
            sequence: c_uint,
            tv_sec: c_uint,
            tv_usec: c_uint,
            user_data: *mut c_void,
        ),
    >,
    page_flip_handler: Option<
        unsafe extern "C" fn(
            fd: c_int,
            sequence: c_uint,
            tv_sec: c_uint,
            tv_usec: c_uint,
            user_data: *mut c_void,
        ),
    >,
}

// ---------------------------------------------------------------------------
// Runtime Dynamic Library Loader (dlopen / dlsym — ZERO build-time links!)
// ---------------------------------------------------------------------------

type GbmBoDestroyFn = unsafe extern "C" fn(bo: *mut GbmBo, data: *mut c_void);

type EglCreateImageKhrFn = unsafe extern "C" fn(
    dpy: EglDisplay,
    ctx: EglContext,
    target: u32,
    buffer: *mut c_void,
    attrib_list: *const i32,
) -> EglImageKhr;

type EglDestroyImageKhrFn = unsafe extern "C" fn(dpy: EglDisplay, image: EglImageKhr) -> u32;

type GlEglImageTargetTexture2DOesFn = unsafe extern "C" fn(target: u32, image: EglImageKhr);

type EglGetPlatformDisplayFn = unsafe extern "C" fn(
    platform: u32,
    native_display: *mut c_void,
    attrib_list: *const isize,
) -> EglDisplay;

type EglGetPlatformDisplayExtFn = unsafe extern "C" fn(
    platform: u32,
    native_display: *mut c_void,
    attrib_list: *const i32,
) -> EglDisplay;

type EglCreatePlatformWindowSurfaceFn = unsafe extern "C" fn(
    dpy: EglDisplay,
    config: EglConfig,
    native_window: *mut c_void,
    attrib_list: *const isize,
) -> EglSurface;

struct DrmFns {
    set_client_cap: unsafe extern "C" fn(fd: c_int, cap: u64, val: u64) -> c_int,
    get_resources: unsafe extern "C" fn(fd: c_int) -> *mut DrmModeRes,
    free_resources: unsafe extern "C" fn(ptr: *mut DrmModeRes),
    get_connector: unsafe extern "C" fn(fd: c_int, connector_id: u32) -> *mut DrmModeConnector,
    free_connector: unsafe extern "C" fn(ptr: *mut DrmModeConnector),
    get_encoder: unsafe extern "C" fn(fd: c_int, encoder_id: u32) -> *mut DrmModeEncoder,
    free_encoder: unsafe extern "C" fn(ptr: *mut DrmModeEncoder),
    get_crtc: unsafe extern "C" fn(fd: c_int, crtc_id: u32) -> *mut DrmModeCrtc,
    free_crtc: unsafe extern "C" fn(ptr: *mut DrmModeCrtc),
    set_crtc: unsafe extern "C" fn(
        fd: c_int,
        crtc_id: u32,
        buffer_id: u32,
        x: u32,
        y: u32,
        connectors: *mut u32,
        count: c_int,
        mode: *mut DrmModeModeInfo,
    ) -> c_int,
    add_fb: unsafe extern "C" fn(
        fd: c_int,
        width: u32,
        height: u32,
        depth: u8,
        bpp: u8,
        pitch: u32,
        bo_handle: u32,
        buf_id: *mut u32,
    ) -> c_int,
    add_fb2: unsafe extern "C" fn(
        fd: c_int,
        width: u32,
        height: u32,
        pixel_format: u32,
        bo_handles: *const u32,
        pitches: *const u32,
        offsets: *const u32,
        buf_id: *mut u32,
        flags: u32,
    ) -> c_int,
    rm_fb: unsafe extern "C" fn(fd: c_int, buffer_id: u32) -> c_int,
    page_flip: unsafe extern "C" fn(
        fd: c_int,
        crtc_id: u32,
        fb_id: u32,
        flags: u32,
        user_data: *mut c_void,
    ) -> c_int,
    handle_event: unsafe extern "C" fn(fd: c_int, evctx: *mut DrmEventContext) -> c_int,
    get_plane_resources: unsafe extern "C" fn(fd: c_int) -> *mut DrmModePlaneRes,
    free_plane_resources: unsafe extern "C" fn(ptr: *mut DrmModePlaneRes),
    get_plane: unsafe extern "C" fn(fd: c_int, plane_id: u32) -> *mut DrmModePlane,
    free_plane: unsafe extern "C" fn(ptr: *mut DrmModePlane),
    set_plane: unsafe extern "C" fn(
        fd: c_int,
        plane_id: u32,
        crtc_id: u32,
        fb_id: u32,
        flags: u32,
        crtc_x: i32,
        crtc_y: i32,
        crtc_w: u32,
        crtc_h: u32,
        src_x: u32,
        src_y: u32,
        src_w: u32,
        src_h: u32,
    ) -> c_int,
    object_get_properties:
        unsafe extern "C" fn(fd: c_int, obj_id: u32, obj_type: u32) -> *mut DrmModeObjectProperties,
    free_object_properties: unsafe extern "C" fn(ptr: *mut DrmModeObjectProperties),
    get_property: unsafe extern "C" fn(fd: c_int, prop_id: u32) -> *mut DrmModePropertyRes,
    free_property: unsafe extern "C" fn(ptr: *mut DrmModePropertyRes),
}

struct GbmFns {
    create_device: unsafe extern "C" fn(fd: c_int) -> *mut GbmDevice,
    device_destroy: unsafe extern "C" fn(gbm: *mut GbmDevice),
    surface_create: unsafe extern "C" fn(
        gbm: *mut GbmDevice,
        width: u32,
        height: u32,
        format: u32,
        flags: u32,
    ) -> *mut GbmSurface,
    surface_destroy: unsafe extern "C" fn(surface: *mut GbmSurface),
    surface_lock_front_buffer: unsafe extern "C" fn(surface: *mut GbmSurface) -> *mut GbmBo,
    surface_release_buffer: unsafe extern "C" fn(surface: *mut GbmSurface, bo: *mut GbmBo),
    bo_get_width: unsafe extern "C" fn(bo: *mut GbmBo) -> u32,
    bo_get_height: unsafe extern "C" fn(bo: *mut GbmBo) -> u32,
    bo_get_stride: unsafe extern "C" fn(bo: *mut GbmBo) -> u32,
    bo_get_handle: unsafe extern "C" fn(bo: *mut GbmBo) -> GbmBoHandle,
    bo_set_user_data:
        unsafe extern "C" fn(bo: *mut GbmBo, data: *mut c_void, destroy_cb: Option<GbmBoDestroyFn>),
    bo_get_user_data: unsafe extern "C" fn(bo: *mut GbmBo) -> *mut c_void,
}

struct EglFns {
    get_display: unsafe extern "C" fn(display_id: *mut c_void) -> EglDisplay,
    get_platform_display: Option<EglGetPlatformDisplayFn>,
    create_platform_window_surface: Option<EglCreatePlatformWindowSurfaceFn>,
    initialize: unsafe extern "C" fn(dpy: EglDisplay, major: *mut i32, minor: *mut i32) -> u32,
    terminate: unsafe extern "C" fn(dpy: EglDisplay) -> u32,
    bind_api: unsafe extern "C" fn(api: u32) -> u32,
    choose_config: unsafe extern "C" fn(
        dpy: EglDisplay,
        attrib_list: *const i32,
        configs: *mut EglConfig,
        config_size: i32,
        num_config: *mut i32,
    ) -> u32,
    get_config_attrib: unsafe extern "C" fn(
        dpy: EglDisplay,
        config: EglConfig,
        attribute: i32,
        value: *mut i32,
    ) -> u32,
    create_context: unsafe extern "C" fn(
        dpy: EglDisplay,
        config: EglConfig,
        share_context: EglContext,
        attrib_list: *const i32,
    ) -> EglContext,
    destroy_context: unsafe extern "C" fn(dpy: EglDisplay, ctx: EglContext) -> u32,
    create_window_surface: unsafe extern "C" fn(
        dpy: EglDisplay,
        config: EglConfig,
        win: c_ulong,
        attrib_list: *const i32,
    ) -> EglSurface,
    destroy_surface: unsafe extern "C" fn(dpy: EglDisplay, surface: EglSurface) -> u32,
    make_current: unsafe extern "C" fn(
        dpy: EglDisplay,
        draw: EglSurface,
        read: EglSurface,
        ctx: EglContext,
    ) -> u32,
    swap_buffers: unsafe extern "C" fn(dpy: EglDisplay, surface: EglSurface) -> u32,
    get_proc_address: unsafe extern "C" fn(procname: *const c_char) -> *const c_void,
    query_string: unsafe extern "C" fn(dpy: EglDisplay, name: i32) -> *const c_char,
    get_error: unsafe extern "C" fn() -> i32,
}

struct Gles2Fns {
    handle: *mut c_void,
    get_string: unsafe extern "C" fn(name: u32) -> *const u8,
    get_integerv: unsafe extern "C" fn(pname: u32, data: *mut i32),
    active_texture: unsafe extern "C" fn(texture: u32),
    bind_texture: unsafe extern "C" fn(target: u32, texture: u32),
    tex_parameteri: unsafe extern "C" fn(target: u32, pname: u32, param: i32),
}

struct PlatformLibs {
    drm: DrmFns,
    gbm: GbmFns,
    egl: EglFns,
    gles2: Gles2Fns,
}

// SAFETY: Resolved function pointers and `dlopen` library handles are immutable process-wide
// symbols kept alive for the lifetime of the process via `OnceLock`.
unsafe impl Send for PlatformLibs {}
unsafe impl Sync for PlatformLibs {}

static PLATFORM_LIBS: OnceLock<Result<PlatformLibs, String>> = OnceLock::new();

fn last_dlerror() -> String {
    unsafe {
        let err = libc::dlerror();
        if err.is_null() {
            "unknown dlerror".to_string()
        } else {
            CStr::from_ptr(err).to_string_lossy().into_owned()
        }
    }
}

fn dlopen_any(candidates: &[&str]) -> Result<*mut c_void, String> {
    let mut errors = Vec::with_capacity(candidates.len());
    for &name in candidates {
        let cname = CString::new(name).map_err(|_| format!("invalid soname: {name}"))?;
        let handle = unsafe { libc::dlopen(cname.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
        if !handle.is_null() {
            return Ok(handle);
        }
        errors.push(format!("{name}: {}", last_dlerror()));
    }
    Err(format!("dlopen failed ({})", errors.join("; ")))
}

unsafe fn dlsym_req<T: Copy>(handle: *mut c_void, symbol: &str) -> Result<T, String> {
    let csym = CString::new(symbol).map_err(|_| format!("invalid symbol: {symbol}"))?;
    let ptr = unsafe { libc::dlsym(handle, csym.as_ptr()) };
    if ptr.is_null() {
        return Err(format!("dlsym({symbol}) failed: {}", last_dlerror()));
    }
    Ok(unsafe { core::mem::transmute_copy(&ptr) })
}

unsafe fn dlsym_opt<T: Copy>(handle: *mut c_void, symbol: &str) -> Option<T> {
    let csym = CString::new(symbol).ok()?;
    let ptr = unsafe { libc::dlsym(handle, csym.as_ptr()) };
    if ptr.is_null() {
        None
    } else {
        Some(unsafe { core::mem::transmute_copy(&ptr) })
    }
}

fn load_platform_libs() -> Result<&'static PlatformLibs, String> {
    let res = PLATFORM_LIBS.get_or_init(|| unsafe {
        let drm_h = dlopen_any(&["libdrm.so.2", "libdrm.so"])?;
        let gbm_h = dlopen_any(&["libgbm.so.1", "libgbm.so"])?;
        let egl_h = dlopen_any(&["libEGL.so.1", "libEGL.so"])?;
        let gles2_h = dlopen_any(&["libGLESv2.so.2", "libGLESv2.so"])?;

        let drm = DrmFns {
            set_client_cap: dlsym_req(drm_h, "drmSetClientCap")?,
            get_resources: dlsym_req(drm_h, "drmModeGetResources")?,
            free_resources: dlsym_req(drm_h, "drmModeFreeResources")?,
            get_connector: dlsym_req(drm_h, "drmModeGetConnector")?,
            free_connector: dlsym_req(drm_h, "drmModeFreeConnector")?,
            get_encoder: dlsym_req(drm_h, "drmModeGetEncoder")?,
            free_encoder: dlsym_req(drm_h, "drmModeFreeEncoder")?,
            get_crtc: dlsym_req(drm_h, "drmModeGetCrtc")?,
            free_crtc: dlsym_req(drm_h, "drmModeFreeCrtc")?,
            set_crtc: dlsym_req(drm_h, "drmModeSetCrtc")?,
            add_fb: dlsym_req(drm_h, "drmModeAddFB")?,
            add_fb2: dlsym_req(drm_h, "drmModeAddFB2")?,
            rm_fb: dlsym_req(drm_h, "drmModeRmFB")?,
            page_flip: dlsym_req(drm_h, "drmModePageFlip")?,
            handle_event: dlsym_req(drm_h, "drmHandleEvent")?,
            get_plane_resources: dlsym_req(drm_h, "drmModeGetPlaneResources")?,
            free_plane_resources: dlsym_req(drm_h, "drmModeFreePlaneResources")?,
            get_plane: dlsym_req(drm_h, "drmModeGetPlane")?,
            free_plane: dlsym_req(drm_h, "drmModeFreePlane")?,
            set_plane: dlsym_req(drm_h, "drmModeSetPlane")?,
            object_get_properties: dlsym_req(drm_h, "drmModeObjectGetProperties")?,
            free_object_properties: dlsym_req(drm_h, "drmModeFreeObjectProperties")?,
            get_property: dlsym_req(drm_h, "drmModeGetProperty")?,
            free_property: dlsym_req(drm_h, "drmModeFreeProperty")?,
        };

        let gbm = GbmFns {
            create_device: dlsym_req(gbm_h, "gbm_create_device")?,
            device_destroy: dlsym_req(gbm_h, "gbm_device_destroy")?,
            surface_create: dlsym_req(gbm_h, "gbm_surface_create")?,
            surface_destroy: dlsym_req(gbm_h, "gbm_surface_destroy")?,
            surface_lock_front_buffer: dlsym_req(gbm_h, "gbm_surface_lock_front_buffer")?,
            surface_release_buffer: dlsym_req(gbm_h, "gbm_surface_release_buffer")?,
            bo_get_width: dlsym_req(gbm_h, "gbm_bo_get_width")?,
            bo_get_height: dlsym_req(gbm_h, "gbm_bo_get_height")?,
            bo_get_stride: dlsym_req(gbm_h, "gbm_bo_get_stride")?,
            bo_get_handle: dlsym_req(gbm_h, "gbm_bo_get_handle")?,
            bo_set_user_data: dlsym_req(gbm_h, "gbm_bo_set_user_data")?,
            bo_get_user_data: dlsym_req(gbm_h, "gbm_bo_get_user_data")?,
        };

        let egl = EglFns {
            get_display: dlsym_req(egl_h, "eglGetDisplay")?,
            get_platform_display: dlsym_opt(egl_h, "eglGetPlatformDisplay"),
            create_platform_window_surface: dlsym_opt(egl_h, "eglCreatePlatformWindowSurface"),
            initialize: dlsym_req(egl_h, "eglInitialize")?,
            terminate: dlsym_req(egl_h, "eglTerminate")?,
            bind_api: dlsym_req(egl_h, "eglBindAPI")?,
            choose_config: dlsym_req(egl_h, "eglChooseConfig")?,
            get_config_attrib: dlsym_req(egl_h, "eglGetConfigAttrib")?,
            create_context: dlsym_req(egl_h, "eglCreateContext")?,
            destroy_context: dlsym_req(egl_h, "eglDestroyContext")?,
            create_window_surface: dlsym_req(egl_h, "eglCreateWindowSurface")?,
            destroy_surface: dlsym_req(egl_h, "eglDestroySurface")?,
            make_current: dlsym_req(egl_h, "eglMakeCurrent")?,
            swap_buffers: dlsym_req(egl_h, "eglSwapBuffers")?,
            get_proc_address: dlsym_req(egl_h, "eglGetProcAddress")?,
            query_string: dlsym_req(egl_h, "eglQueryString")?,
            get_error: dlsym_req(egl_h, "eglGetError")?,
        };

        let gles2 = Gles2Fns {
            handle: gles2_h,
            get_string: dlsym_req(gles2_h, "glGetString")?,
            get_integerv: dlsym_req(gles2_h, "glGetIntegerv")?,
            active_texture: dlsym_req(gles2_h, "glActiveTexture")?,
            bind_texture: dlsym_req(gles2_h, "glBindTexture")?,
            tex_parameteri: dlsym_req(gles2_h, "glTexParameteri")?,
        };

        Ok(PlatformLibs {
            drm,
            gbm,
            egl,
            gles2,
        })
    });

    match res {
        Ok(libs) => Ok(libs),
        Err(e) => Err(e.clone()),
    }
}

// ---------------------------------------------------------------------------
// Per-BO Cached KMS Framebuffer Metadata + VSYNC Flip Callback
// ---------------------------------------------------------------------------

struct DrmFbData {
    drm_fd: RawFd,
    fb_id: u32,
    rm_fb: unsafe extern "C" fn(fd: c_int, buffer_id: u32) -> c_int,
}

unsafe extern "C" fn drm_fb_destroy_callback(_bo: *mut GbmBo, data: *mut c_void) {
    if data.is_null() {
        return;
    }
    unsafe {
        let fb = Box::from_raw(data as *mut DrmFbData);
        if fb.fb_id != 0 {
            let _ = (fb.rm_fb)(fb.drm_fd, fb.fb_id);
        }
    }
}

/// Heap-pinned VSYNC flip completion state owned by `DrmEglSurface`.
///
/// Passed by stable heap pointer (`Box<PageFlipState>`) as `user_data` to `drmModePageFlip`
/// so a delayed kernel `DRM_EVENT_FLIP_COMPLETE` after a `poll()` timeout NEVER dereferences
/// a popped stack frame.
#[derive(Default)]
struct PageFlipState {
    waiting: AtomicBool,
    vsync_us: AtomicU64,
}

/// Shared refcounted owner of the DRM master fd, GBM device, and initialized `EGLDisplay`.
///
/// Both `DrmEglSurface` and every `EglDmabufImporter` created from it hold an `Arc` clone,
/// guaranteeing `eglTerminate`, `gbm_device_destroy`, and closing `drm_file` happen ONLY
/// after all EGLImages, EGL contexts/surfaces, and GBM surfaces have been destroyed —
/// regardless of Rust struct field drop order.
struct EglDisplayOwner {
    libs: &'static PlatformLibs,
    drm_file: File,
    gbm_device: *mut GbmDevice,
    egl_display: EglDisplay,
}

// SAFETY: `EglDisplayOwner` encapsulates immutable process-wide handles whose teardown runs
// exactly once when the last `Arc` drops (after all surface/importer handles are gone).
unsafe impl Send for EglDisplayOwner {}
unsafe impl Sync for EglDisplayOwner {}

impl Drop for EglDisplayOwner {
    fn drop(&mut self) {
        unsafe {
            let _ = (self.libs.egl.terminate)(self.egl_display);
            (self.libs.gbm.device_destroy)(self.gbm_device);
        }
        // `self.drm_file` closes immediately after `gbm_device` is destroyed.
    }
}

unsafe extern "C" fn page_flip_handler(
    _fd: c_int,
    _sequence: c_uint,
    tv_sec: c_uint,
    tv_usec: c_uint,
    user_data: *mut c_void,
) {
    if !user_data.is_null() {
        let st = unsafe { &*(user_data as *const PageFlipState) };
        let ts = (tv_sec as u64)
            .saturating_mul(1_000_000)
            .saturating_add(tv_usec as u64);
        st.vsync_us.store(ts, Ordering::Release);
        st.waiting.store(false, Ordering::Release);
    }
}

// ---------------------------------------------------------------------------
// DrmEglSurface: /dev/dri/card0 LVDS 800x480@60 + GBM + EGL/GLES2 + VSYNC
// ---------------------------------------------------------------------------

pub struct DrmEglSurface {
    libs: &'static PlatformLibs,
    display: Arc<EglDisplayOwner>,
    crtc_id: u32,
    connector_id: u32,
    mode: DrmModeModeInfo,
    saved_crtc: *mut DrmModeCrtc,
    overlay_plane_id: Option<u32>,
    gbm_surface: *mut GbmSurface,
    egl_context: EglContext,
    egl_surface: EglSurface,
    flip_state: Box<PageFlipState>,
    flip_tracker: PageFlipTracker<*mut GbmBo>,
    modeset_done: bool,
    last_vsync_us: Option<u64>,
    last_swap_instant: Option<Instant>,
    width: u32,
    height: u32,
    card_path: String,
    renderer_info: String,
}

// SAFETY: `DrmEglSurface` owns its DRM master fd, GBM device/surface, and EGL context
// exclusively and is intended to stay pinned to the single UI compositor thread.
unsafe impl Send for DrmEglSurface {}

const MAX_DRM_CARD_SCAN: usize = 8;
const KMS_DISCOVERY_TIMEOUT: Duration = Duration::from_millis(1_000);
const KMS_DISCOVERY_POLL: Duration = Duration::from_millis(5);

struct DiscoveredCard {
    file: File,
    is_lvds: bool,
    conn_id: u32,
    crtc_id: u32,
    crtc_index: usize,
    mode: DrmModeModeInfo,
}

impl DrmEglSurface {
    /// Scan `/dev/dri/card0..=card7` for the KMS display node (`count_connectors > 0`,
    /// preferring connected LVDS — e.g. `imx-drm` on `card1` when `etnaviv` claims `card0`)
    /// and initialize GBM + EGL + GLES2 (`etnaviv` kmsro on Vivante GC2000).
    ///
    /// Retries up to 1000 ms if `imx-drm` binds asynchronously after `etnaviv` (~125 ms gap).
    pub fn open() -> Result<Self, String> {
        let profile = std::env::var_os("GREENLIGHT_KODO_PROFILE_INIT").is_some();
        let t_all = Instant::now();
        let libs = load_platform_libs()?;
        let dlopen_ms = t_all.elapsed().as_secs_f64() * 1000.0;
        let t0 = Instant::now();
        let mut last_err = String::from("no /dev/dri/card0..card7 KMS node found");

        loop {
            let mut probes = Vec::with_capacity(MAX_DRM_CARD_SCAN);
            let mut details: [Option<DiscoveredCard>; MAX_DRM_CARD_SCAN] =
                std::array::from_fn(|_| None);

            for (idx, detail_slot) in details.iter_mut().enumerate() {
                let path = format!("/dev/dri/card{idx}");
                let Ok(file) = OpenOptions::new().read(true).write(true).open(&path) else {
                    continue;
                };
                match Self::discover_lvds_mode(libs, file.as_raw_fd()) {
                    Ok((is_lvds, conn_id, crtc_id, crtc_index, mode)) => {
                        probes.push(super::DrmCardProbe {
                            card_index: idx,
                            has_kms: true,
                            is_lvds,
                        });
                        *detail_slot = Some(DiscoveredCard {
                            file,
                            is_lvds,
                            conn_id,
                            crtc_id,
                            crtc_index,
                            mode,
                        });
                    }
                    Err(e) => {
                        probes.push(super::DrmCardProbe {
                            card_index: idx,
                            has_kms: false,
                            is_lvds: false,
                        });
                        last_err = format!("{path}: {e}");
                    }
                }
            }

            if let Some(chosen_idx) = super::select_kms_card(&probes) {
                let scan_ms = t0.elapsed().as_secs_f64() * 1000.0;
                let path = format!("/dev/dri/card{chosen_idx}");
                if let Some(card) = details[chosen_idx].take() {
                    // Close any other probed card fds BEFORE initializing GBM/EGL on the chosen card.
                    drop(details);
                    eprintln!(
                        "GREENLIGHT_DRM_CARD_SELECTED: {path} (lvds={} conn={} crtc={} mode={}x{}@{}Hz)",
                        card.is_lvds,
                        card.conn_id,
                        card.crtc_id,
                        card.mode.hdisplay,
                        card.mode.vdisplay,
                        card.mode.vrefresh
                    );
                    if profile {
                        println!(
                            "KODO_PROFILE_DRM_SCAN: dlopen={dlopen_ms:.2}ms scan={scan_ms:.2}ms"
                        );
                    }
                    return Self::open_discovered(
                        libs,
                        &path,
                        card.file,
                        (card.conn_id, card.crtc_id, card.crtc_index, card.mode),
                        profile,
                    );
                }
                return Self::open_path(&path);
            }

            if t0.elapsed() >= KMS_DISCOVERY_TIMEOUT {
                return Err(format!(
                    "no KMS DRM card with connected display found in /dev/dri/card0..card{} after {} ms (last: {last_err})",
                    MAX_DRM_CARD_SCAN - 1,
                    t0.elapsed().as_millis()
                ));
            }
            thread::sleep(KMS_DISCOVERY_POLL);
        }
    }

    /// Open an explicit DRM KMS device path (e.g., `/dev/dri/card1`) and initialize GBM+EGL.
    pub fn open_path(card_path: &str) -> Result<Self, String> {
        let profile = std::env::var_os("GREENLIGHT_KODO_PROFILE_INIT").is_some();
        let libs = load_platform_libs()?;
        let drm_file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(card_path)
            .map_err(|e| format!("failed to open {card_path}: {e}"))?;
        let (_is_lvds, connector_id, crtc_id, crtc_index, mode) =
            Self::discover_lvds_mode(libs, drm_file.as_raw_fd())?;
        Self::open_discovered(
            libs,
            card_path,
            drm_file,
            (connector_id, crtc_id, crtc_index, mode),
            profile,
        )
    }

    fn open_discovered(
        libs: &'static PlatformLibs,
        card_path: &str,
        drm_file: File,
        discovered: (u32, u32, usize, DrmModeModeInfo),
        profile: bool,
    ) -> Result<Self, String> {
        let t_path = Instant::now();
        let (connector_id, crtc_id, crtc_index, mode) = discovered;
        let fd = drm_file.as_raw_fd();

        // Expose all planes (PRIMARY + OVERLAY) for FMVSS 111 Reverse preemption discovery.
        unsafe {
            let _ = (libs.drm.set_client_cap)(fd, DRM_CLIENT_CAP_UNIVERSAL_PLANES, 1);
        }

        let saved_crtc = unsafe { (libs.drm.get_crtc)(fd, crtc_id) };
        let overlay_plane_id = Self::find_yuv420_overlay_plane(libs, fd, crtc_index);
        let drm_ms = t_path.elapsed().as_secs_f64() * 1000.0;

        let width = mode.hdisplay as u32;
        let height = mode.vdisplay as u32;

        // Create GBM device on imx-drm card0 fd (Mesa kmsro automatically pairs with etnaviv renderD128).
        let t_gbm = Instant::now();
        let gbm_device = unsafe { (libs.gbm.create_device)(fd) };
        if gbm_device.is_null() {
            unsafe {
                if !saved_crtc.is_null() {
                    (libs.drm.free_crtc)(saved_crtc);
                }
            }
            return Err("gbm_create_device failed on DRM KMS fd".to_string());
        }

        let gbm_surface = unsafe {
            (libs.gbm.surface_create)(
                gbm_device,
                width,
                height,
                GBM_FORMAT_XRGB8888,
                GBM_BO_USE_SCANOUT | GBM_BO_USE_RENDERING,
            )
        };
        if gbm_surface.is_null() {
            unsafe {
                (libs.gbm.device_destroy)(gbm_device);
                if !saved_crtc.is_null() {
                    (libs.drm.free_crtc)(saved_crtc);
                }
            }
            return Err(format!(
                "gbm_surface_create({width}x{height}, XRGB8888, SCANOUT|RENDERING) failed"
            ));
        }

        let gbm_ms = t_gbm.elapsed().as_secs_f64() * 1000.0;
        let t_egl = Instant::now();
        let init_egl = Self::init_egl_context(libs, gbm_device, gbm_surface);
        let (egl_display, egl_context, egl_surface, renderer_info) = match init_egl {
            Ok(v) => v,
            Err(err) => {
                unsafe {
                    (libs.gbm.surface_destroy)(gbm_surface);
                    (libs.gbm.device_destroy)(gbm_device);
                    if !saved_crtc.is_null() {
                        (libs.drm.free_crtc)(saved_crtc);
                    }
                }
                return Err(err);
            }
        };
        let egl_ms = t_egl.elapsed().as_secs_f64() * 1000.0;
        if profile {
            println!(
                "KODO_PROFILE_DRM_OPEN: drm_probe={drm_ms:.2}ms gbm={gbm_ms:.2}ms egl={egl_ms:.2}ms total={:.2}ms",
                t_path.elapsed().as_secs_f64() * 1000.0
            );
        }

        let display = Arc::new(EglDisplayOwner {
            libs,
            drm_file,
            gbm_device,
            egl_display,
        });

        Ok(Self {
            libs,
            display,
            crtc_id,
            connector_id,
            mode,
            saved_crtc,
            overlay_plane_id,
            gbm_surface,
            egl_context,
            egl_surface,
            flip_state: Box::new(PageFlipState::default()),
            flip_tracker: PageFlipTracker::new(),
            modeset_done: false,
            last_vsync_us: None,
            last_swap_instant: None,
            width,
            height,
            card_path: card_path.to_string(),
            renderer_info,
        })
    }

    fn discover_lvds_mode(
        libs: &PlatformLibs,
        fd: RawFd,
    ) -> Result<(bool, u32, u32, usize, DrmModeModeInfo), String> {
        unsafe {
            let res = (libs.drm.get_resources)(fd);
            if res.is_null() {
                return Err("drmModeGetResources returned NULL".to_string());
            }
            let crtcs = if (*res).count_crtcs > 0 && !(*res).crtcs.is_null() {
                core::slice::from_raw_parts((*res).crtcs, (*res).count_crtcs as usize).to_vec()
            } else {
                Vec::new()
            };
            let connectors = if (*res).count_connectors > 0 && !(*res).connectors.is_null() {
                core::slice::from_raw_parts((*res).connectors, (*res).count_connectors as usize)
                    .to_vec()
            } else {
                Vec::new()
            };
            (libs.drm.free_resources)(res);

            if crtcs.is_empty() || connectors.is_empty() {
                return Err("DRM device exposes no CRTCs or connectors".to_string());
            }

            let mut best: Option<(bool, u32, u32, usize, DrmModeModeInfo)> = None;

            for &cid in &connectors {
                let conn = (libs.drm.get_connector)(fd, cid);
                if conn.is_null() {
                    continue;
                }
                let connected = (*conn).connection == DRM_MODE_CONNECTED && (*conn).count_modes > 0;
                if !connected || (*conn).modes.is_null() {
                    (libs.drm.free_connector)(conn);
                    continue;
                }

                let modes = core::slice::from_raw_parts((*conn).modes, (*conn).count_modes as usize);
                // Prefer exact 800x480@60 LVDS mode, then preferred flag, then first listed mode.
                let chosen_mode = modes
                    .iter()
                    .find(|m| m.hdisplay == 800 && m.vdisplay == 480 && m.vrefresh >= 58)
                    .or_else(|| modes.iter().find(|m| m.hdisplay == 800 && m.vdisplay == 480))
                    .or_else(|| {
                        modes
                            .iter()
                            .find(|m| (m.type_ & DRM_MODE_TYPE_PREFERRED) != 0)
                    })
                    .copied()
                    .unwrap_or(modes[0]);

                let mut chosen_crtc = crtcs[0];
                let enc_id = (*conn).encoder_id;
                if enc_id != 0 {
                    let enc = (libs.drm.get_encoder)(fd, enc_id);
                    if !enc.is_null() {
                        if (*enc).crtc_id != 0 {
                            chosen_crtc = (*enc).crtc_id;
                        } else if (*enc).possible_crtcs != 0 {
                            for (idx, &cr) in crtcs.iter().enumerate() {
                                if ((*enc).possible_crtcs & (1u32 << idx)) != 0 {
                                    chosen_crtc = cr;
                                    break;
                                }
                            }
                        }
                        (libs.drm.free_encoder)(enc);
                    }
                } else if (*conn).count_encoders > 0 && !(*conn).encoders.is_null() {
                    let encs = core::slice::from_raw_parts(
                        (*conn).encoders,
                        (*conn).count_encoders as usize,
                    );
                    for &eid in encs {
                        let enc = (libs.drm.get_encoder)(fd, eid);
                        if enc.is_null() {
                            continue;
                        }
                        if (*enc).possible_crtcs != 0 {
                            for (idx, &cr) in crtcs.iter().enumerate() {
                                if ((*enc).possible_crtcs & (1u32 << idx)) != 0 {
                                    chosen_crtc = cr;
                                    break;
                                }
                            }
                            (libs.drm.free_encoder)(enc);
                            break;
                        }
                        (libs.drm.free_encoder)(enc);
                    }
                }

                let is_lvds = (*conn).connector_type == DRM_MODE_CONNECTOR_LVDS;
                let crtc_index = crtcs.iter().position(|&c| c == chosen_crtc).unwrap_or(0);
                (libs.drm.free_connector)(conn);

                let candidate = (is_lvds, cid, chosen_crtc, crtc_index, chosen_mode);
                if is_lvds {
                    best = Some(candidate);
                    break;
                } else if best.is_none() {
                    best = Some(candidate);
                }
            }

            let (is_lvds, cid, crtc_id, crtc_index, mode) =
                best.ok_or_else(|| "no connected DRM display connector found".to_string())?;
            Ok((is_lvds, cid, crtc_id, crtc_index, mode))
        }
    }

    fn find_yuv420_overlay_plane(libs: &PlatformLibs, fd: RawFd, crtc_index: usize) -> Option<u32> {
        unsafe {
            let pres = (libs.drm.get_plane_resources)(fd);
            if pres.is_null() {
                return None;
            }
            let planes = if (*pres).count_planes > 0 && !(*pres).planes.is_null() {
                core::slice::from_raw_parts((*pres).planes, (*pres).count_planes as usize).to_vec()
            } else {
                Vec::new()
            };
            (libs.drm.free_plane_resources)(pres);

            let crtc_bit = 1u32 << crtc_index;
            let mut fallback_overlay = None;
            for &pid in &planes {
                let p = (libs.drm.get_plane)(fd, pid);
                if p.is_null() {
                    continue;
                }
                let matches_crtc = ((*p).possible_crtcs & crtc_bit) != 0;
                let has_yuv = if (*p).count_formats > 0 && !(*p).formats.is_null() {
                    let fmts =
                        core::slice::from_raw_parts((*p).formats, (*p).count_formats as usize);
                    fmts.contains(&DRM_FORMAT_YUV420) || fmts.contains(&DRM_FORMAT_NV12)
                } else {
                    false
                };
                (libs.drm.free_plane)(p);

                if matches_crtc && Self::get_plane_type(libs, fd, pid) == Some(0) {
                    if has_yuv {
                        return Some(pid);
                    }
                    if fallback_overlay.is_none() {
                        fallback_overlay = Some(pid);
                    }
                }
            }
            fallback_overlay
        }
    }

    fn get_plane_type(libs: &PlatformLibs, fd: RawFd, plane_id: u32) -> Option<u64> {
        unsafe {
            let props = (libs.drm.object_get_properties)(fd, plane_id, DRM_MODE_OBJECT_PLANE);
            if props.is_null() {
                return None;
            }
            let mut result = None;
            if (*props).count_props > 0
                && !(*props).props.is_null()
                && !(*props).prop_values.is_null()
            {
                let ids = core::slice::from_raw_parts((*props).props, (*props).count_props as usize);
                let vals =
                    core::slice::from_raw_parts((*props).prop_values, (*props).count_props as usize);
                for (i, &prop_id) in ids.iter().enumerate() {
                    let prop = (libs.drm.get_property)(fd, prop_id);
                    if prop.is_null() {
                        continue;
                    }
                    let name = CStr::from_ptr((*prop).name.as_ptr()).to_string_lossy();
                    let is_type = name == "type";
                    (libs.drm.free_property)(prop);
                    if is_type {
                        result = Some(vals[i]);
                        break;
                    }
                }
            }
            (libs.drm.free_object_properties)(props);
            result
        }
    }

    fn init_egl_context(
        libs: &PlatformLibs,
        gbm_device: *mut GbmDevice,
        gbm_surface: *mut GbmSurface,
    ) -> Result<(EglDisplay, EglContext, EglSurface, String), String> {
        unsafe {
            // Prefer EGL 1.5 eglGetPlatformDisplay(EGL_PLATFORM_GBM_KHR), falling back to
            // eglGetPlatformDisplayEXT and eglGetDisplay for older EGL stacks.
            let egl_display = if let Some(get_plat) = libs.egl.get_platform_display {
                get_plat(EGL_PLATFORM_GBM_KHR, gbm_device, ptr::null())
            } else {
                let ext_name = CString::new("eglGetPlatformDisplayEXT").unwrap();
                let ext_ptr = (libs.egl.get_proc_address)(ext_name.as_ptr());
                if !ext_ptr.is_null() {
                    let get_plat_ext: EglGetPlatformDisplayExtFn =
                        core::mem::transmute(ext_ptr);
                    get_plat_ext(EGL_PLATFORM_GBM_KHR, gbm_device, ptr::null())
                } else {
                    (libs.egl.get_display)(gbm_device)
                }
            };
            if egl_display == EGL_NO_DISPLAY {
                return Err(format!(
                    "eglGetPlatformDisplay(EGL_PLATFORM_GBM_KHR) failed (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            let mut major: i32 = 0;
            let mut minor: i32 = 0;
            if (libs.egl.initialize)(egl_display, &mut major, &mut minor) == EGL_FALSE {
                return Err(format!(
                    "eglInitialize failed (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            if (libs.egl.bind_api)(EGL_OPENGL_ES_API) == EGL_FALSE {
                (libs.egl.terminate)(egl_display);
                return Err(format!(
                    "eglBindAPI(EGL_OPENGL_ES_API) failed (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            let cfg_attribs: [i32; 17] = [
                EGL_SURFACE_TYPE,
                EGL_WINDOW_BIT,
                EGL_RENDERABLE_TYPE,
                EGL_OPENGL_ES2_BIT,
                EGL_RED_SIZE,
                8,
                EGL_GREEN_SIZE,
                8,
                EGL_BLUE_SIZE,
                8,
                EGL_ALPHA_SIZE,
                0,
                EGL_DEPTH_SIZE,
                0,
                EGL_STENCIL_SIZE,
                0,
                EGL_NONE,
            ];

            let mut configs: [EglConfig; 128] = [ptr::null_mut(); 128];
            let mut num_configs: i32 = 0;
            if (libs.egl.choose_config)(
                egl_display,
                cfg_attribs.as_ptr(),
                configs.as_mut_ptr(),
                configs.len() as i32,
                &mut num_configs,
            ) == EGL_FALSE
                || num_configs <= 0
            {
                (libs.egl.terminate)(egl_display);
                return Err(format!(
                    "eglChooseConfig(GLES2 XRGB8888) returned 0 configs (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            // Match exact GBM_FORMAT_XRGB8888 native visual ID so kmsro scanout format never mismatches.
            let mut chosen_cfg = configs[0];
            let mut found_argb = None;
            for &cfg in &configs[..num_configs as usize] {
                let mut visual_id: i32 = 0;
                if (libs.egl.get_config_attrib)(
                    egl_display,
                    cfg,
                    EGL_NATIVE_VISUAL_ID,
                    &mut visual_id,
                ) != EGL_FALSE
                {
                    if visual_id as u32 == GBM_FORMAT_XRGB8888 {
                        chosen_cfg = cfg;
                        found_argb = None;
                        break;
                    } else if visual_id as u32 == DRM_FORMAT_ARGB8888 && found_argb.is_none() {
                        found_argb = Some(cfg);
                    }
                }
            }
            if let Some(argb_cfg) = found_argb {
                chosen_cfg = argb_cfg;
            }

            let ctx_attribs: [i32; 3] = [EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE];
            let egl_context = (libs.egl.create_context)(
                egl_display,
                chosen_cfg,
                EGL_NO_CONTEXT,
                ctx_attribs.as_ptr(),
            );
            if egl_context == EGL_NO_CONTEXT {
                (libs.egl.terminate)(egl_display);
                return Err(format!(
                    "eglCreateContext(GLES2) failed (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            let egl_surface = if let Some(create_plat) = libs.egl.create_platform_window_surface {
                create_plat(egl_display, chosen_cfg, gbm_surface, ptr::null())
            } else {
                (libs.egl.create_window_surface)(
                    egl_display,
                    chosen_cfg,
                    gbm_surface as c_ulong,
                    ptr::null(),
                )
            };
            if egl_surface == EGL_NO_SURFACE {
                (libs.egl.destroy_context)(egl_display, egl_context);
                (libs.egl.terminate)(egl_display);
                return Err(format!(
                    "eglCreateWindowSurface(gbm_surface) failed (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            if (libs.egl.make_current)(egl_display, egl_surface, egl_surface, egl_context)
                == EGL_FALSE
            {
                (libs.egl.destroy_surface)(egl_display, egl_surface);
                (libs.egl.destroy_context)(egl_display, egl_context);
                (libs.egl.terminate)(egl_display);
                return Err(format!(
                    "eglMakeCurrent failed (eglError=0x{:x})",
                    (libs.egl.get_error)()
                ));
            }

            let gl_str = |en: u32| -> String {
                let p = (libs.gles2.get_string)(en);
                if p.is_null() {
                    "unknown".to_string()
                } else {
                    CStr::from_ptr(p as *const c_char)
                        .to_string_lossy()
                        .into_owned()
                }
            };
            let renderer_info = format!(
                "EGL {major}.{minor} | {} | {} | {}",
                gl_str(GL_VENDOR),
                gl_str(GL_RENDERER),
                gl_str(GL_VERSION)
            );

            Ok((egl_display, egl_context, egl_surface, renderer_info))
        }
    }

    fn get_or_create_fb(&self, bo: *mut GbmBo) -> Result<u32, String> {
        unsafe {
            let existing = (self.libs.gbm.bo_get_user_data)(bo);
            if !existing.is_null() {
                let fb = &*(existing as *const DrmFbData);
                return Ok(fb.fb_id);
            }

            let w = (self.libs.gbm.bo_get_width)(bo);
            let h = (self.libs.gbm.bo_get_height)(bo);
            let stride = (self.libs.gbm.bo_get_stride)(bo);
            let handle = (self.libs.gbm.bo_get_handle)(bo).u32_;
            let fd = self.display.drm_file.as_raw_fd();

            let handles = [handle, 0, 0, 0];
            let pitches = [stride, 0, 0, 0];
            let offsets = [0u32; 4];
            let mut fb_id: u32 = 0;

            let rc = (self.libs.drm.add_fb2)(
                fd,
                w,
                h,
                GBM_FORMAT_XRGB8888,
                handles.as_ptr(),
                pitches.as_ptr(),
                offsets.as_ptr(),
                &mut fb_id,
                0,
            );
            if rc != 0 {
                let rc2 = (self.libs.drm.add_fb)(fd, w, h, 24, 32, stride, handle, &mut fb_id);
                if rc2 != 0 {
                    return Err(format!(
                        "drmModeAddFB2/AddFB failed for GBM BO ({w}x{h} stride={stride} handle={handle}): {}",
                        std::io::Error::last_os_error()
                    ));
                }
            }

            let fb_data = Box::new(DrmFbData {
                drm_fd: fd,
                fb_id,
                rm_fb: self.libs.drm.rm_fb,
            });
            (self.libs.gbm.bo_set_user_data)(
                bo,
                Box::into_raw(fb_data) as *mut c_void,
                Some(drm_fb_destroy_callback),
            );
            Ok(fb_id)
        }
    }

    /// Raw DRM master file descriptor (`/dev/dri/card0`).
    pub fn drm_fd(&self) -> RawFd {
        self.display.drm_file.as_raw_fd()
    }

    /// Discovered hardware YUV420 overlay plane ID (`IPU1 DP FG`), if present on this CRTC.
    pub fn overlay_plane_id(&self) -> Option<u32> {
        self.overlay_plane_id
    }

    /// Selected DRM KMS device node path (e.g. `/dev/dri/card1` when `etnaviv` claims `card0`).
    pub fn card_path(&self) -> &str {
        &self.card_path
    }

    /// EGL / GLES2 renderer identification string (e.g. `etnaviv | Vivante GC2000`).
    pub fn renderer_info(&self) -> &str {
        &self.renderer_info
    }

    /// Create a zero-copy `EGL_EXT_image_dma_buf_import` importer sharing ownership of this EGL display.
    pub fn create_dmabuf_importer(&self) -> Result<EglDmabufImporter, String> {
        EglDmabufImporter::new(Arc::clone(&self.display))
    }

    /// Wait up to `timeout_ms` for an in-flight kernel `DRM_EVENT_FLIP_COMPLETE`.
    /// Releases the previous scanout `front_bo` ONLY once `page_flip_handler` confirms VSYNC latch.
    fn wait_pending_flip(&mut self, timeout_ms: i32) -> Option<u64> {
        if !self.flip_state.waiting.load(Ordering::Acquire) {
            return None;
        }
        let fd = self.display.drm_file.as_raw_fd();
        let mut evctx = DrmEventContext {
            version: DRM_EVENT_CONTEXT_VERSION,
            vblank_handler: None,
            page_flip_handler: Some(page_flip_handler),
        };
        let mut pfd = libc::pollfd {
            fd,
            events: libc::POLLIN,
            revents: 0,
        };
        while self.flip_state.waiting.load(Ordering::Acquire) {
            let prc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if prc < 0 {
                let err = std::io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::EINTR) {
                    continue;
                }
                break;
            }
            if prc == 0 {
                // VSYNC watchdog timeout — never deadlock compositor loop; keep both BOs held
                // until the delayed flip event is drained on a subsequent call or teardown.
                break;
            }
            if (pfd.revents & libc::POLLIN) != 0 {
                let _ = unsafe { (self.libs.drm.handle_event)(fd, &mut evctx) };
            }
        }
        if !self.flip_state.waiting.load(Ordering::Acquire) {
            if let Some(old_front) = self.flip_tracker.on_flip_completed() {
                unsafe {
                    (self.libs.gbm.surface_release_buffer)(self.gbm_surface, old_front);
                }
            }
            let ts = self.flip_state.vsync_us.load(Ordering::Acquire);
            if ts != 0 {
                return Some(ts);
            }
        }
        None
    }

    /// Instant 1-ioctl disable of the hardware YUV420 overlay plane (`IPU1 DP FG`),
    /// matching `DrmDisplay::disable_overlay()` in `crates/greenlight-daemon/src/display.rs`.
    pub fn disable_overlay_plane(&mut self) -> Result<(), String> {
        let Some(plane_id) = self.overlay_plane_id else {
            return Ok(());
        };
        let rc = unsafe {
            (self.libs.drm.set_plane)(
                self.display.drm_file.as_raw_fd(),
                plane_id,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )
        };
        if rc != 0 {
            return Err(format!(
                "drmModeSetPlane(disable overlay plane {plane_id}) failed: {}",
                std::io::Error::last_os_error()
            ));
        }
        Ok(())
    }

    /// Unconditional 0ms FMVSS 111 Reverse Camera preemption hook: immediately hides any
    /// active CarPlay YUV420 hardware overlay plane so Reverse scanout takes priority with
    /// zero frame delay.
    pub fn preempt_for_reverse(&mut self) -> Result<(), String> {
        self.disable_overlay_plane()
    }
}

impl GlSurface for DrmEglSurface {
    fn width(&self) -> u32 {
        self.width
    }

    fn height(&self) -> u32 {
        self.height
    }

    fn get_proc_address(&self, name: &str) -> *const c_void {
        let Ok(cname) = CString::new(name) else {
            return ptr::null();
        };
        unsafe {
            let p = (self.libs.egl.get_proc_address)(cname.as_ptr());
            if !p.is_null() {
                return p;
            }
            libc::dlsym(self.libs.gles2.handle, cname.as_ptr()) as *const c_void
        }
    }

    fn make_current(&mut self) -> Result<(), String> {
        let ok = unsafe {
            (self.libs.egl.make_current)(
                self.display.egl_display,
                self.egl_surface,
                self.egl_surface,
                self.egl_context,
            )
        };
        if ok == EGL_FALSE {
            Err(format!(
                "eglMakeCurrent failed (eglError=0x{:x})",
                unsafe { (self.libs.egl.get_error)() }
            ))
        } else {
            Ok(())
        }
    }

    fn swap_buffers(&mut self) -> Result<SwapTelemetry, String> {
        let t_swap_start = Instant::now();

        // If a previous frame's page flip timed out, drain it BEFORE locking another GBM BO
        // or issuing a new flip so we never release an active scanout BO or overlap flips.
        if self.flip_state.waiting.load(Ordering::Acquire) {
            if let Some(ts) = self.wait_pending_flip(100) {
                self.last_vsync_us = Some(ts);
            }
            if self.flip_state.waiting.load(Ordering::Acquire) {
                return Err(
                    "previous DRM page flip still pending; skipping overlapping swap".to_string(),
                );
            }
        }

        let ok = unsafe {
            (self.libs.egl.swap_buffers)(self.display.egl_display, self.egl_surface)
        };
        if ok == EGL_FALSE {
            return Err(format!(
                "eglSwapBuffers failed (eglError=0x{:x})",
                unsafe { (self.libs.egl.get_error)() }
            ));
        }

        let next_bo = unsafe { (self.libs.gbm.surface_lock_front_buffer)(self.gbm_surface) };
        if next_bo.is_null() {
            return Err("gbm_surface_lock_front_buffer returned NULL".to_string());
        }

        let fb_id = match self.get_or_create_fb(next_bo) {
            Ok(id) => id,
            Err(e) => {
                unsafe {
                    (self.libs.gbm.surface_release_buffer)(self.gbm_surface, next_bo);
                }
                return Err(e);
            }
        };

        let fd = self.display.drm_file.as_raw_fd();
        let mut kernel_vsync_us: Option<u64> = None;

        if !self.modeset_done {
            let mut conn_id = self.connector_id;
            let rc = unsafe {
                (self.libs.drm.set_crtc)(
                    fd,
                    self.crtc_id,
                    fb_id,
                    0,
                    0,
                    &mut conn_id,
                    1,
                    &mut self.mode,
                )
            };
            if rc != 0 {
                unsafe {
                    (self.libs.gbm.surface_release_buffer)(self.gbm_surface, next_bo);
                }
                return Err(format!(
                    "initial drmModeSetCrtc(crtc={}, fb={}) failed: {}",
                    self.crtc_id,
                    fb_id,
                    std::io::Error::last_os_error()
                ));
            }
            if let Some(old_front) = self.flip_tracker.on_initial_modeset(next_bo) {
                unsafe {
                    (self.libs.gbm.surface_release_buffer)(self.gbm_surface, old_front);
                }
            }
            self.modeset_done = true;
        } else {
            self.flip_state.waiting.store(true, Ordering::Release);
            self.flip_state.vsync_us.store(0, Ordering::Release);
            let state_ptr = (&*self.flip_state) as *const PageFlipState as *mut c_void;
            let flip_rc = unsafe {
                (self.libs.drm.page_flip)(
                    fd,
                    self.crtc_id,
                    fb_id,
                    DRM_MODE_PAGE_FLIP_EVENT,
                    state_ptr,
                )
            };

            if flip_rc == 0 {
                self.flip_tracker.on_flip_submitted(next_bo);
                kernel_vsync_us = self.wait_pending_flip(100);
            } else {
                self.flip_state.waiting.store(false, Ordering::Release);
                // CRTC lost mode (e.g., external preemption) — recover cleanly via SetCrtc.
                let mut conn_id = self.connector_id;
                let set_rc = unsafe {
                    (self.libs.drm.set_crtc)(
                        fd,
                        self.crtc_id,
                        fb_id,
                        0,
                        0,
                        &mut conn_id,
                        1,
                        &mut self.mode,
                    )
                };
                if set_rc == 0 {
                    if let Some(old_front) = self.flip_tracker.on_set_crtc_recovery(next_bo) {
                        unsafe {
                            (self.libs.gbm.surface_release_buffer)(self.gbm_surface, old_front);
                        }
                    }
                } else {
                    unsafe {
                        (self.libs.gbm.surface_release_buffer)(self.gbm_surface, next_bo);
                    }
                    return Err(format!(
                        "drmModePageFlip and fallback SetCrtc both failed (crtc={}, fb={}): {}",
                        self.crtc_id,
                        fb_id,
                        std::io::Error::last_os_error()
                    ));
                }
            }
        }

        let now = Instant::now();
        let gpu_wait_us = now.duration_since(t_swap_start).as_micros() as u64;

        let frame_delta_us = match (kernel_vsync_us, self.last_vsync_us) {
            (Some(cur), Some(prev)) if cur >= prev => cur - prev,
            _ => self
                .last_swap_instant
                .map(|prev| now.duration_since(prev).as_micros() as u64)
                .unwrap_or(0),
        };

        if let Some(ts) = kernel_vsync_us {
            self.last_vsync_us = Some(ts);
        }
        self.last_swap_instant = Some(now);

        Ok(compute_swap_telemetry(frame_delta_us, gpu_wait_us))
    }
}

impl Drop for DrmEglSurface {
    fn drop(&mut self) {
        // Drain any in-flight kernel page flip before restoring CRTC or releasing GBM BOs.
        if self.flip_state.waiting.load(Ordering::Acquire) {
            let _ = self.wait_pending_flip(250);
        }
        let _ = self.disable_overlay_plane();
        let fd = self.display.drm_file.as_raw_fd();

        unsafe {
            if !self.saved_crtc.is_null() {
                let mut conn_id = self.connector_id;
                let _ = (self.libs.drm.set_crtc)(
                    fd,
                    (*self.saved_crtc).crtc_id,
                    (*self.saved_crtc).buffer_id,
                    (*self.saved_crtc).x,
                    (*self.saved_crtc).y,
                    &mut conn_id,
                    1,
                    &mut (*self.saved_crtc).mode,
                );
                (self.libs.drm.free_crtc)(self.saved_crtc);
                self.saved_crtc = ptr::null_mut();
            }

            let (front_bo, pending_bo) = self.flip_tracker.take_all();
            if let Some(bo) = front_bo {
                (self.libs.gbm.surface_release_buffer)(self.gbm_surface, bo);
            }
            if let Some(bo) = pending_bo {
                (self.libs.gbm.surface_release_buffer)(self.gbm_surface, bo);
            }

            let _ = (self.libs.egl.make_current)(
                self.display.egl_display,
                EGL_NO_SURFACE,
                EGL_NO_SURFACE,
                EGL_NO_CONTEXT,
            );
            let _ = (self.libs.egl.destroy_surface)(self.display.egl_display, self.egl_surface);
            let _ = (self.libs.egl.destroy_context)(self.display.egl_display, self.egl_context);
            (self.libs.gbm.surface_destroy)(self.gbm_surface);
        }

        // If a wedged kernel still holds a pending flip pointer even after 250ms drain + SetCrtc,
        // intentionally keep that 16-byte PageFlipState heap allocation alive rather than risk UAF.
        if self.flip_state.waiting.load(Ordering::Acquire) {
            let leaked = core::mem::replace(&mut self.flip_state, Box::new(PageFlipState::default()));
            let _ = Box::into_raw(leaked);
        }
        // `self.display` (`Arc<EglDisplayOwner>`) drops last; `eglTerminate` / `gbm_device_destroy`
        // / `drm_file` close happen ONLY after every `EglDmabufImporter` clone also drops.
    }
}

// ---------------------------------------------------------------------------
// EglDmabufImporter: Zero-Copy CODA960 NV12 / YU12 (GL_TEXTURE_EXTERNAL_OES)
// and IPU2 IC RGB565 'RG16' (GL_TEXTURE_2D)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DmabufCacheKey {
    dmabuf_fd: i32,
    width: u32,
    height: u32,
    fourcc: u32,
    y_stride: u32,
    uv_offset: u32,
    uv_stride: u32,
    explicit_v_offset: Option<u32>,
}

const MAX_CACHED_IMAGES: usize = 16;

pub struct EglDmabufImporter {
    display: Arc<EglDisplayOwner>,
    create_image_khr: EglCreateImageKhrFn,
    destroy_image_khr: EglDestroyImageKhrFn,
    egl_image_target_tex2d: GlEglImageTargetTexture2DOesFn,
    has_dmabuf_modifiers: bool,
    cache: Vec<(DmabufCacheKey, EglImageKhr)>,
}

// SAFETY: `EglDmabufImporter` is bound to the single EGL compositor thread and keeps
// `EGLDisplay` alive via `Arc<EglDisplayOwner>` until after all cached images are destroyed.
unsafe impl Send for EglDmabufImporter {}

impl EglDmabufImporter {
    fn new(display: Arc<EglDisplayOwner>) -> Result<Self, String> {
        let libs = display.libs;
        let egl_display = display.egl_display;
        unsafe {
            let ext_ptr = (libs.egl.query_string)(egl_display, EGL_EXTENSIONS);
            let exts = if ext_ptr.is_null() {
                String::new()
            } else {
                CStr::from_ptr(ext_ptr).to_string_lossy().into_owned()
            };
            if !exts.split_whitespace().any(|e| e == "EGL_EXT_image_dma_buf_import") {
                return Err("EGL_EXT_image_dma_buf_import extension not supported".to_string());
            }
            let has_dmabuf_modifiers = exts
                .split_whitespace()
                .any(|e| e == "EGL_EXT_image_dma_buf_import_modifiers");

            let resolve = |name: &str| -> Result<*const c_void, String> {
                let cname = CString::new(name).map_err(|_| format!("invalid proc name: {name}"))?;
                let p = (libs.egl.get_proc_address)(cname.as_ptr());
                if p.is_null() {
                    Err(format!("eglGetProcAddress({name}) returned NULL"))
                } else {
                    Ok(p)
                }
            };

            let create_image_khr: EglCreateImageKhrFn =
                core::mem::transmute(resolve("eglCreateImageKHR")?);
            let destroy_image_khr: EglDestroyImageKhrFn =
                core::mem::transmute(resolve("eglDestroyImageKHR")?);
            let egl_image_target_tex2d: GlEglImageTargetTexture2DOesFn =
                core::mem::transmute(resolve("glEGLImageTargetTexture2DOES")?);

            Ok(Self {
                display,
                create_image_khr,
                destroy_image_khr,
                egl_image_target_tex2d,
                has_dmabuf_modifiers,
                cache: Vec::with_capacity(MAX_CACHED_IMAGES),
            })
        }
    }

    /// Bind a DMABUF frame to `texture_id` with zero CPU copies:
    /// - `NV12` / `YU12` (CODA960 CarPlay): `GL_TEXTURE_EXTERNAL_OES` with BT.709 narrow-range hints.
    /// - `RG16` (`DRM_FORMAT_RGB565`, IPU2 IC Reverse Camera): `GL_TEXTURE_2D` with `DRM_FORMAT_MOD_LINEAR`.
    ///
    /// Imported `EGLImageKHR` handles are cached across frames for the lifetime of the
    /// capture buffer ring; callers MUST call [`Self::clear`] when a video session stops or
    /// re-registers DMABUF file descriptors so recycled fd numbers are never aliased.
    pub fn bind_frame(
        &mut self,
        frame: &ExternalVideoFrame,
        texture_id: u32,
    ) -> Result<(), String> {
        self.bind_frame_with_v_offset(frame, None, texture_id)
    }

    /// Same as [`Self::bind_frame`], with an optional explicit V-plane byte offset for `YU12`.
    pub fn bind_frame_with_v_offset(
        &mut self,
        frame: &ExternalVideoFrame,
        explicit_v_offset: Option<u32>,
        texture_id: u32,
    ) -> Result<(), String> {
        if texture_id == 0 {
            return Err("invalid GL texture_id 0".to_string());
        }

        let key = DmabufCacheKey {
            dmabuf_fd: frame.dmabuf_fd,
            width: frame.width,
            height: frame.height,
            fourcc: frame.fourcc,
            y_stride: frame.y_stride,
            uv_offset: frame.uv_offset,
            uv_stride: frame.uv_stride,
            explicit_v_offset,
        };

        let image = if let Some(&(_, img)) = self.cache.iter().find(|(k, _)| *k == key) {
            img
        } else {
            // Evict any stale EGLImage previously cached for a recycled fd with different geometry/fourcc.
            self.evict_fd(frame.dmabuf_fd);
            let plane0_mod = if frame.fourcc == DRM_FORMAT_RGB565 && self.has_dmabuf_modifiers {
                Some(0u64) // DRM_FORMAT_MOD_LINEAR — proven OK on Vivante GC2000 Etnaviv
            } else {
                None
            };
            let (attribs, _len) =
                build_dmabuf_egl_attribs_with_modifier(frame, explicit_v_offset, plane0_mod)?;
            let mut img = unsafe {
                (self.create_image_khr)(
                    self.display.egl_display,
                    EGL_NO_CONTEXT,
                    EGL_LINUX_DMA_BUF_EXT,
                    ptr::null_mut(),
                    attribs.as_ptr(),
                )
            };
            // Defensive fallback: if driver advertised modifiers ext but rejected explicit mod=0, retry without modifier attribs.
            if img == EGL_NO_IMAGE_KHR && plane0_mod.is_some() {
                let (fallback_attribs, _) =
                    build_dmabuf_egl_attribs_with_modifier(frame, explicit_v_offset, None)?;
                img = unsafe {
                    (self.create_image_khr)(
                        self.display.egl_display,
                        EGL_NO_CONTEXT,
                        EGL_LINUX_DMA_BUF_EXT,
                        ptr::null_mut(),
                        fallback_attribs.as_ptr(),
                    )
                };
            }
            if img == EGL_NO_IMAGE_KHR {
                return Err(format!(
                    "eglCreateImageKHR(DMA_BUF fd={} {}x{} fourcc=0x{:08x}) failed (eglError=0x{:x})",
                    frame.dmabuf_fd,
                    frame.width,
                    frame.height,
                    frame.fourcc,
                    unsafe { (self.display.libs.egl.get_error)() }
                ));
            }
            if self.cache.len() >= MAX_CACHED_IMAGES {
                let (_, evicted) = self.cache.remove(0);
                unsafe {
                    let _ = (self.destroy_image_khr)(self.display.egl_display, evicted);
                }
            }
            self.cache.push((key, img));
            img
        };

        // Packed RGB565 ('RG16') binds to GL_TEXTURE_2D (zero samplerExternalOES needed; proven on GC2000).
        // Multi-planar NV12 / YU12 bind to GL_TEXTURE_EXTERNAL_OES.
        let gl_target = if frame.fourcc == DRM_FORMAT_RGB565 {
            GL_TEXTURE_2D
        } else {
            GL_TEXTURE_EXTERNAL_OES
        };

        let gles2 = &self.display.libs.gles2;
        unsafe {
            // Save and restore GL_ACTIVE_TEXTURE so binding does not silently clobber caller units.
            let mut prev_unit: i32 = GL_TEXTURE0 as i32;
            (gles2.get_integerv)(GL_ACTIVE_TEXTURE, &mut prev_unit);
            (gles2.active_texture)(GL_TEXTURE0);
            (gles2.bind_texture)(gl_target, texture_id);
            (gles2.tex_parameteri)(gl_target, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            (gles2.tex_parameteri)(gl_target, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            (gles2.tex_parameteri)(gl_target, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            (gles2.tex_parameteri)(gl_target, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            (self.egl_image_target_tex2d)(gl_target, image);
            (gles2.bind_texture)(gl_target, 0);
            (gles2.active_texture)(prev_unit as u32);
        }
        Ok(())
    }

    /// Evict and destroy any cached `EGLImageKHR` bound to `dmabuf_fd`.
    pub fn evict_fd(&mut self, dmabuf_fd: i32) {
        let mut idx = 0;
        while idx < self.cache.len() {
            if self.cache[idx].0.dmabuf_fd == dmabuf_fd {
                let (_, img) = self.cache.swap_remove(idx);
                unsafe {
                    let _ = (self.destroy_image_khr)(self.display.egl_display, img);
                }
            } else {
                idx += 1;
            }
        }
    }

    /// Destroy all cached `EGLImageKHR` handles (call on CarPlay disconnect / renegotiation).
    pub fn clear(&mut self) {
        for (_, img) in self.cache.drain(..) {
            unsafe {
                let _ = (self.destroy_image_khr)(self.display.egl_display, img);
            }
        }
    }

    /// Number of currently cached `EGLImageKHR` handles.
    pub fn cached_count(&self) -> usize {
        self.cache.len()
    }
}

impl Drop for EglDmabufImporter {
    fn drop(&mut self) {
        self.clear();
    }
}
