// SPDX-License-Identifier: GPL-3.0-or-later
//! Greenlight OS Compositor Surface State Machine & Shared Guest Display Types.
//!
//! Enforces the safety invariant: whenever `reverse_engaged` is true,
//! `ActiveSurface::BackupCamera` unconditionally overrides every projection
//! or UI surface.

pub mod guest_types;
pub mod projection_shm;
pub mod ui;

pub use guest_types::{
    AppCategory, AppDescriptor, AppRegistry, AutoScreenOffTimeout, HudCommand, HudManeuver,
    ProjectionKind, ResourceOwner, WakeReason,
};
use mzd_protocol::HalEvent;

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

    pub fn on_hal_event(&mut self, event: &HalEvent) {
        match event {
            HalEvent::Reverse { engaged, .. } => {
                self.reverse_engaged = *engaged;
            }
            HalEvent::Display { night_mode, .. } | HalEvent::Vehicle { night_mode, .. } => {
                self.night_mode = *night_mode;
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mzd_protocol::ReverseSource;

    #[test]
    fn backup_camera_always_overrides_projection() {
        let mut comp = CompositorState::new();
        comp.set_projection_connected(ProjectionKind::CarPlay, true);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::CarPlay)
        );

        comp.on_hal_event(&HalEvent::Reverse {
            engaged: true,
            source: ReverseSource::Gpio,
        });
        assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

        comp.switch_to(ActiveSurface::Projection(ProjectionKind::AndroidAuto));
        assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

        comp.on_hal_event(&HalEvent::Reverse {
            engaged: false,
            source: ReverseSource::Gpio,
        });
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
}
