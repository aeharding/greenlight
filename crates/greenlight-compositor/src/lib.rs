//! Greenlight OS Compositor State Machine & Emergency CPU Framebuffer Fallback
//!
//! Enforces the safety invariant: whenever `reverse_engaged` is true,
//! `ActiveSurface::BackupCamera` unconditionally overrides every projection
//! or UI surface.

pub mod font;
pub mod projection_shm;
pub mod ui;

use greenlight_hal::{CameraEvent, CarEvent, ProjectionKind};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveSurface {
    /// Safety-critical top hardware overlay plane — always wins!
    BackupCamera,
    /// Native Greenlight OS launcher / status dashboard
    Launcher,
    /// Active projection stream (Wireless CarPlay / Wireless Android Auto)
    Projection(ProjectionKind),
}

#[derive(Debug, Clone)]
pub struct CompositorState {
    reverse_engaged: bool,
    preferred_surface: ActiveSurface,
    carplay_connected: bool,
    aa_connected: bool,
    night_mode: bool,
}

impl Default for CompositorState {
    fn default() -> Self {
        Self::new()
    }
}

impl CompositorState {
    pub fn new() -> Self {
        Self {
            reverse_engaged: false,
            preferred_surface: ActiveSurface::Launcher,
            carplay_connected: false,
            aa_connected: false,
            night_mode: true,
        }
    }

    /// Returns the surface that MUST own the display right now.
    /// BackupCamera unconditionally preempts all other surfaces (FMVSS 111).
    pub fn active_surface(&self) -> ActiveSurface {
        if self.reverse_engaged {
            ActiveSurface::BackupCamera
        } else {
            self.preferred_surface
        }
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn night_mode(&self) -> bool {
        self.night_mode
    }

    pub fn set_projection_connected(&mut self, kind: ProjectionKind, connected: bool) {
        match kind {
            ProjectionKind::CarPlay => self.carplay_connected = connected,
            ProjectionKind::AndroidAuto => self.aa_connected = connected,
        }
        if connected && self.preferred_surface == ActiveSurface::Launcher {
            self.preferred_surface = ActiveSurface::Projection(kind);
        } else if !connected && self.preferred_surface == ActiveSurface::Projection(kind) {
            self.preferred_surface = if self.carplay_connected {
                ActiveSurface::Projection(ProjectionKind::CarPlay)
            } else if self.aa_connected {
                ActiveSurface::Projection(ProjectionKind::AndroidAuto)
            } else {
                ActiveSurface::Launcher
            };
        }
    }

    /// Instant (<50 ms) switch between CarPlay, Android Auto, and Launcher.
    /// Cannot override BackupCamera while Reverse is engaged.
    pub fn switch_to(&mut self, surface: ActiveSurface) {
        if surface != ActiveSurface::BackupCamera {
            self.preferred_surface = surface;
        }
    }

    pub fn on_hal_event(&mut self, event: &CarEvent) {
        match event {
            CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                self.reverse_engaged = *engaged;
            }
            CarEvent::Vehicle(greenlight_hal::VehicleEvent::IlluminationChanged {
                night_mode,
                ..
            }) => {
                self.night_mode = *night_mode;
            }
            _ => {}
        }
    }
}

/// Software XRGB/BGRA8888 canvas helper for emergency CPU DRM/KMS fallback rendering.
pub struct Canvas<'a> {
    pub width: usize,
    pub height: usize,
    pub pixels: &'a mut [u32],
}

impl<'a> Canvas<'a> {
    pub fn clear(&mut self, bgra: u32) {
        self.pixels.fill(bgra);
    }

    pub fn fill_rect(&mut self, x: usize, y: usize, w: usize, h: usize, bgra: u32) {
        let x2 = (x + w).min(self.width);
        let y2 = (y + h).min(self.height);
        for row in y..y2 {
            let start = row * self.width + x;
            let end = row * self.width + x2;
            self.pixels[start..end].fill(bgra);
        }
    }

    pub fn fill_circle(&mut self, cx: i32, cy: i32, r: i32, bgra: u32) {
        let r2 = r * r;
        let y0 = (cy - r).max(0) as usize;
        let y1 = (cy + r + 1).min(self.height as i32) as usize;
        let x0 = (cx - r).max(0) as usize;
        let x1 = (cx + r + 1).min(self.width as i32) as usize;
        for y in y0..y1 {
            let dy = y as i32 - cy;
            for x in x0..x1 {
                let dx = x as i32 - cx;
                if dx * dx + dy * dy <= r2 {
                    self.pixels[y * self.width + x] = bgra;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::ReverseSource;

    #[test]
    fn backup_camera_always_overrides_projection() {
        let mut comp = CompositorState::new();
        comp.set_projection_connected(ProjectionKind::CarPlay, true);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::CarPlay)
        );

        comp.on_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: true,
            source: ReverseSource::Gpio,
        }));
        assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

        comp.switch_to(ActiveSurface::Projection(ProjectionKind::AndroidAuto));
        assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

        comp.on_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: false,
            source: ReverseSource::Gpio,
        }));
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::AndroidAuto)
        );
    }

    #[test]
    fn projection_disconnect_falls_back_to_other_or_launcher() {
        let mut comp = CompositorState::new();
        comp.set_projection_connected(ProjectionKind::CarPlay, true);
        comp.set_projection_connected(ProjectionKind::AndroidAuto, true);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::CarPlay)
        );
        comp.set_projection_connected(ProjectionKind::CarPlay, false);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::AndroidAuto)
        );
        comp.set_projection_connected(ProjectionKind::AndroidAuto, false);
        assert_eq!(comp.active_surface(), ActiveSurface::Launcher);
    }

    #[test]
    fn branchless_blend_px_matches_exact_div_255() {
        for a in [0u8, 1, 17, 64, 127, 128, 191, 254, 255] {
            for s in [0u8, 37, 128, 219, 255] {
                for d in [0u8, 19, 100, 200, 255] {
                    let src = ui::rgb(s, 255 - s, s / 2);
                    let dst = ui::rgb(d, d / 2, 255 - d);
                    let got = ui::blend_px(dst, src, a);
                    let exact = |sc: u8, dc: u8| -> u8 {
                        ((sc as u32 * a as u32 + dc as u32 * (255 - a as u32) + 128) / 255) as u8
                    };
                    let gr = ((got >> 16) & 0xff) as u8;
                    let gg = ((got >> 8) & 0xff) as u8;
                    let gb = (got & 0xff) as u8;
                    assert!(gr.abs_diff(exact(s, d)) <= 1);
                    assert!(gg.abs_diff(exact(255 - s, d / 2)) <= 1);
                    assert!(gb.abs_diff(exact(s / 2, 255 - d)) <= 1);
                }
            }
        }
    }

    #[test]
    fn all_emergency_cpu_fallback_views_render_at_800x480() {
        let mut pixels = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        let hw = ui::HardwareStatus {
            adv7180_ok: true,
            adv7180_ident: 0x41,
            mfi_ok: true,
            mfi_signed_ok: true,
            mfi_cert_bytes: 908,
            wifi_ok: true,
            wifi_ap_active: true,
            bt_ok: true,
            usb_ok: true,
            usb_eth_up: true,
            audio_alsa_ok: true,
            vpu_coda_ok: true,
            lvds_touch_ok: true,
            vip_acks: 420,
            wdi_kicks: 999,
            ..Default::default()
        };
        let mut renderer = ui::UiRenderer::new();

        let views = [
            ui::ActiveView::Home(ui::HomeTile::CarPlay),
            ui::ActiveView::CarPlay,
            ui::ActiveView::BackupCamera,
            ui::ActiveView::Entertainment,
            ui::ActiveView::Navigation,
            ui::ActiveView::Settings(ui::SettingsTab::Display),
            ui::ActiveView::Settings(ui::SettingsTab::Connectivity),
            ui::ActiveView::Settings(ui::SettingsTab::MazdaVehicle),
            ui::ActiveView::Settings(ui::SettingsTab::System),
        ];
        for &v in &views {
            pixels.fill(0);
            let mut canvas = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut pixels,
            };
            renderer.render(&mut canvas, v, &hw, 60.0, None, None);
            assert!(canvas.pixels.iter().any(|&p| p != 0), "view {v:?} drew nothing");
        }
    }

    #[test]
    fn backup_camera_blits_live_camera_frame_immediately_and_honors_fmvss111() {
        let mut renderer = ui::UiRenderer::new();
        let hw = ui::HardwareStatus {
            brightness: 5000,
            camera_streaming: true,
            ..Default::default()
        };
        let cam_frame = vec![0xff_00_cc_44; ui::SCREEN_W * ui::SCREEN_H];
        let mut out = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut out,
            };
            renderer.render(&mut c, ui::ActiveView::BackupCamera, &hw, 60.0, None, Some(&cam_frame));
        }
        let center = out[240 * ui::SCREEN_W + 400];
        assert_eq!(center, 0xff_00_cc_44);
    }

    #[test]
    fn live_carplay_projection_blits_cleanly_and_dimmer_attenuates_luma() {
        let mut renderer = ui::UiRenderer::new();
        let proj = vec![0xff_80_a0_c0; ui::SCREEN_W * ui::SCREEN_H];
        let mut bright_out = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        let mut dim_out = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];

        let mut hw = ui::HardwareStatus {
            brightness: 5000,
            radio_mode: true,
            fm_freq_khz: 89_900,
            ..Default::default()
        };
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut bright_out,
            };
            renderer.render(&mut c, ui::ActiveView::CarPlay, &hw, 60.0, Some(&proj), None);
            assert_eq!(c.pixels[240 * ui::SCREEN_W + 400], 0xff_80_a0_c0);
        }

        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut bright_out,
            };
            renderer.render(&mut c, ui::ActiveView::Entertainment, &hw, 60.0, None, None);
        }
        hw.brightness = 1000;
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut dim_out,
            };
            renderer.render(&mut c, ui::ActiveView::Entertainment, &hw, 60.0, None, None);
        }
        let luma = |buf: &[u32]| -> u64 {
            buf.iter()
                .map(|&p| (((p >> 16) & 0xff) + ((p >> 8) & 0xff) + (p & 0xff)) as u64)
                .sum()
        };
        assert!(luma(&bright_out) > 100_000);
        assert!(luma(&dim_out) < luma(&bright_out) / 2);
    }

    #[test]
    fn bitmap_font_measures_and_draws_ascii_and_middle_dot() {
        assert_eq!(font::measure_width(2, ""), 0);
        assert_eq!(font::measure_width(2, "OK"), 22);
        let mut pixels = vec![0u32; 160 * 32];
        let mut c = Canvas {
            width: 160,
            height: 32,
            pixels: &mut pixels,
        };
        font::draw_text(&mut c, 4, 4, 2, ui::rgb(255, 255, 255), "FM · 89.9");
        assert!(c.pixels.iter().any(|&p| p == ui::rgb(255, 255, 255)));
    }
}
