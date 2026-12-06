//! Greenlight OS Compositor State Machine & Emergency CPU Framebuffer Fallback
//!
//! Enforces the safety invariant: whenever `reverse_engaged` is true,
//! `ActiveSurface::BackupCamera` unconditionally overrides every projection
//! or UI surface.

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
            renderer.render(
                &mut c,
                ui::ActiveView::BackupCamera,
                &hw,
                60.0,
                None,
                Some(&cam_frame),
            );
        }
        assert!(out.iter().all(|&p| p == 0xff_00_cc_44));

        // Without CVBS signal, emergency fallback clears strictly to pure black (never fake imagery).
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut out,
            };
            renderer.render(&mut c, ui::ActiveView::BackupCamera, &hw, 60.0, None, None);
        }
        assert!(out.iter().all(|&p| p == 0xff00_0000));
    }

    #[test]
    fn emergency_fallback_blits_live_carplay_and_blacks_out_non_camera_views() {
        let mut renderer = ui::UiRenderer::new();
        let hw = ui::HardwareStatus::default();
        let proj = vec![0xff_80_a0_c0; ui::SCREEN_W * ui::SCREEN_H];
        let mut out = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];

        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut out,
            };
            renderer.render(
                &mut c,
                ui::ActiveView::CarPlay,
                &hw,
                60.0,
                Some(&proj),
                None,
            );
        }
        assert!(out.iter().all(|&p| p == 0xff_80_a0_c0));

        let non_live_views = [
            ui::ActiveView::Home(ui::HomeTile::CarPlay),
            ui::ActiveView::CarPlay,
            ui::ActiveView::Entertainment,
            ui::ActiveView::Navigation,
            ui::ActiveView::Settings(ui::SettingsTab::Display),
            ui::ActiveView::Settings(ui::SettingsTab::System),
        ];
        for v in non_live_views {
            out.fill(0xff_11_22_33);
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut out,
            };
            renderer.render(&mut c, v, &hw, 60.0, None, None);
            assert!(
                c.pixels.iter().all(|&p| p == 0xff00_0000),
                "legacy view {v:?} must clear to pure black in emergency fallback"
            );
        }
    }
}
