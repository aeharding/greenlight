// SPDX-License-Identifier: GPL-3.0-or-later
//! Emergency FMVSS 111 Reverse-Only CPU Display Fallback backed by `mzd-display::Display`.
//!
//! Primary UI runs exclusively on 60 FPS GLES2 (`KodoGlesHost` via `mzd-display::GlDisplay`).
//! This lean pure-2D fallback activates only if GLES2 initialization fails (or `GREENLIGHT_UI=cpu`),
//! delegating all `$MZD_SIM_DISPLAY_SHM` vs `$MZD_DRM_DEVICE` discovery, `mmap64` dumb-buffer
//! allocation, and `drop_master()` / `reclaim_master()` handoffs to `mzd-display::Display`.

use crate::kodo_host::kodo_frame_to_active_view;
use greenlight_compositor::ui::{ActiveView, SCREEN_H, SCREEN_W};
use greenlight_kodo::state::KodoEngine;
use mzd_display::{Display, DisplayBackendKind};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Clone, Copy, PartialEq, Eq)]
enum FallbackFrame {
    None,
    Black,
    Camera,
    CarPlay,
}

/// Lean FMVSS 111 emergency CPU framebuffer fallback driven by the unified supervisor loop
/// if `GlDisplay` is unavailable.
pub struct CpuDrmDisplay {
    display: Option<Display>,
    black_frame: Vec<u32>,
    last_frame: FallbackFrame,
}

pub struct CpuPresentArgs<'a> {
    pub engine: &'a KodoEngine,
    pub rev_hw: bool,
    pub now_live_cp: bool,
    pub shm_carplay_live: bool,
    pub proj_frame_updated: bool,
    pub proj_buf: &'a [u32],
    pub cam_live: bool,
    pub cam_buf: &'a [u32],
    pub frame_start: Instant,
}

impl CpuDrmDisplay {
    pub fn open() -> Self {
        let mut display = match Display::open() {
            Ok(d) => {
                gl_log!(
                    "GREENLIGHT_DRM_READY: {} {}x{}@60Hz (cpu-2d: {:?})",
                    d.device_path().display(),
                    d.width(),
                    d.height(),
                    d.backend()
                );
                Some(d)
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_DRM_OPEN_ERR: display unavailable ({e})");
                None
            }
        };
        let black_frame = vec![0u32; SCREEN_W * SCREEN_H];
        let last_frame = if let Some(ref mut d) = display {
            if d.present_xrgb8888(&black_frame).is_ok() {
                gl_log!("GREENLIGHT_UI_PAINTED_800x480_DRM");
                FallbackFrame::Black
            } else {
                FallbackFrame::None
            }
        } else {
            FallbackFrame::None
        };
        Self {
            display,
            black_frame,
            last_frame,
        }
    }

    pub fn has_drm(&self) -> bool {
        self.display
            .as_ref()
            .is_some_and(|d| d.backend() == DisplayBackendKind::DrmKms)
    }

    pub fn drop_master(&mut self) -> Result<(), String> {
        if let Some(ref mut d) = self.display {
            d.drop_master().map_err(|e| e.to_string())?;
        }
        Ok(())
    }

    pub fn reclaim_master(&mut self) -> Result<(), String> {
        if let Some(ref mut d) = self.display {
            d.reclaim_master().map_err(|e| e.to_string())?;
            self.last_frame = FallbackFrame::None;
        }
        Ok(())
    }

    pub fn present_frame(&mut self, args: CpuPresentArgs<'_>) -> bool {
        let rendered_view = kodo_frame_to_active_view(args.engine, args.rev_hw);
        let frame_pixels = SCREEN_W * SCREEN_H;

        let mut presented = false;
        if let Some(ref mut d) = self.display
            && d.is_master()
        {
            match rendered_view {
                ActiveView::BackupCamera => {
                    if args.cam_live && args.cam_buf.len() >= frame_pixels {
                        if d.present_xrgb8888(&args.cam_buf[..frame_pixels]).is_ok() {
                            self.last_frame = FallbackFrame::Camera;
                            presented = true;
                        }
                    } else if self.last_frame != FallbackFrame::Black
                        && d.present_xrgb8888(&self.black_frame).is_ok()
                    {
                        self.last_frame = FallbackFrame::Black;
                        presented = true;
                    }
                }
                ActiveView::CarPlay
                    if args.now_live_cp
                        && args.shm_carplay_live
                        && args.proj_buf.len() >= frame_pixels =>
                {
                    if (args.proj_frame_updated || self.last_frame != FallbackFrame::CarPlay)
                        && d.present_xrgb8888(&args.proj_buf[..frame_pixels]).is_ok()
                    {
                        self.last_frame = FallbackFrame::CarPlay;
                        presented = true;
                    }
                }
                _ => {
                    if self.last_frame != FallbackFrame::Black
                        && d.present_xrgb8888(&self.black_frame).is_ok()
                    {
                        self.last_frame = FallbackFrame::Black;
                        presented = true;
                    }
                }
            }
        }

        let elapsed = args.frame_start.elapsed();
        let target = Duration::from_micros(16_667);
        if elapsed < target {
            thread::sleep(target - elapsed);
        }
        presented
    }
}
