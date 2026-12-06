//! Greenlight OS — Kodo Obsidian v1.3 60.0 FPS GLES2 Compositor Engine.
//!
//! Architecture (strictly obeying Rule 06 for i.MX6Q Vivante GC2000 <= 8.0 ms frame budget):
//! - `state`: Pure-Rust, zero-alloc 60 Hz spring physics, 3D projective hinge poses,
//!   48-point twin-contour morphing focal glyph, and 100% Commander + Touch iOS direct-manipulation engine.
//! - `msdf`: Pre-baked offline Inter 400/500/600 MSDF font atlas & zero-alloc GLES2 vertex batcher.
//! - `renderer`: Geometry-tight GLES2 renderer (200x120 1/4-res mist FBO, 100x60->50x30 Dual-Kawase
//!   blur over live CarPlay, pre-allocated triangle-strip silk ribbons, mat4 3D hinges).
//! - `platform`: Linux ARMv7 DRM/KMS + GBM + EGL (`imx-drm` + `etnaviv` kmsro) & zero-copy
//!   `EGL_EXT_image_dma_buf_import` for CODA960 CarPlay video, plus desktop offscreen preview hosts.

pub const SCREEN_W: u32 = 800;
pub const SCREEN_H: u32 = 480;
pub const SCREEN_W_F: f32 = 800.0;
pub const SCREEN_H_F: f32 = 480.0;

pub mod hal_bridge;
pub mod msdf;
pub mod platform;
pub mod renderer;
pub mod state;
