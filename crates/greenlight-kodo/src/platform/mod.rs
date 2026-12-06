//! Platform GLES2 / DRM+GBM+EGL backend abstraction.
//!
//! Owned by the `Kodo Etnaviv` specialist (`t71`).

use core::ffi::c_void;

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

pub trait GlSurface {
    fn width(&self) -> u32;
    fn height(&self) -> u32;
    fn get_proc_address(&self, name: &str) -> *const c_void;
    fn make_current(&mut self) -> Result<(), String>;
    fn swap_buffers(&mut self) -> Result<SwapTelemetry, String>;
}

#[cfg(all(target_os = "linux", feature = "drm-egl"))]
pub mod drm_egl;
