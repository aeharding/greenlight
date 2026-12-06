//! Pluggable Multi-Provider Projection Switcher (`< 50 ms` CarPlay ↔ Android Auto + FMVSS 111 Reverse).
//!
//! Coordinates concurrent warm `ProjectionProvider` sessions (`CarPlay` + `AndroidAuto`)
//! so switching between Wireless CarPlay, Wireless Android Auto, and native Greenlight OS
//! UI is an atomic plane + audio focus swap with zero session teardown and unconditional
//! `0 ms` FMVSS 111 Backup Camera preemption.

use greenlight_hal::{
    AudioCommand, AudioStream, CarCommand, HalError, InputEvent, ProjectionKind,
    ProjectionProvider, VehicleEvent,
};
use serde::{Deserialize, Serialize};

/// Focus state assigned by `ProjectionSwitcher` to each registered provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ProjectionFocusMode {
    /// Owns the projection DRM overlay plane, foreground input, and media audio focus.
    Active,
    /// Session stays warm on Wi-Fi/TCP, but display plane & media audio belong elsewhere.
    BackgroundWarm,
    /// Transient interruption by FMVSS 111 Reverse Camera; session stays hot for instant resume.
    ReverseTransient,
}

/// Top-level surface arbitration state matching `greenlight_compositor::ActiveSurface`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectionSurface {
    /// Safety-critical top hardware overlay plane — unconditionally wins when Reverse is engaged!
    BackupCamera,
    /// Native Greenlight OS launcher / FM / USB / Settings UI.
    Native,
    /// Active projection stream (`CarPlay` or `AndroidAuto`).
    Projection(ProjectionKind),
}

/// Concrete DRM plane transition emitted by `ProjectionSwitcher` for the compositor/daemon.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneSwapAction {
    /// Active surface did not change.
    Unchanged,
    /// FMVSS 111 Reverse Camera took the top hardware overlay plane immediately (`0 ms`).
    ShowBackupCamera {
        suspended_projection: Option<ProjectionKind>,
    },
    /// Swapped back to Native Greenlight OS UI.
    ShowNative {
        deactivated_projection: Option<ProjectionKind>,
    },
    /// Atomic `< 50 ms` plane swap to `target` projection (keeping `deactivated` warm!).
    ActivateProjection {
        target: ProjectionKind,
        deactivated: Option<ProjectionKind>,
        request_keyframe: bool,
    },
}

/// Complete deterministic result of any switch, Reverse edge, or connectivity change.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwitchOutcome {
    pub active_surface: ProjectionSurface,
    pub plane_action: PlaneSwapAction,
    pub hal_commands: Vec<CarCommand>,
}

/// Extended projection provider trait layering warm focus modes, vehicle sensor fanout,
/// and held-input cleanup directly on top of `greenlight_hal::ProjectionProvider`.
pub trait ManagedProjectionProvider: ProjectionProvider {
    fn set_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), HalError>;

    fn on_vehicle_event(&mut self, _event: &VehicleEvent) -> Result<(), HalError> {
        Ok(())
    }

    fn release_held_inputs(&mut self) -> Result<(), HalError> {
        Ok(())
    }

    fn drain_hal_commands(&mut self) -> Vec<CarCommand> {
        Vec::new()
    }
}

/// Concurrent CarPlay ↔ Android Auto ↔ Native switcher enforcing:
/// 1. Unconditional `0 ms` FMVSS 111 Backup Camera override (`reverse_engaged == true`).
/// 2. `< 50 ms` atomic plane + audio focus swap between warm sessions (zero reconnect!).
/// 3. Zero stuck keys/fingers across swaps or Reverse edges.
/// 4. Vehicle event fanout (night mode, driving status, parking brake) to all connected providers.
pub struct ProjectionSwitcher {
    carplay: Option<Box<dyn ManagedProjectionProvider>>,
    android_auto: Option<Box<dyn ManagedProjectionProvider>>,
    reverse_engaged: bool,
    preferred_surface: ProjectionSurface,
    active_surface: ProjectionSurface,
}

impl Default for ProjectionSwitcher {
    fn default() -> Self {
        Self::new()
    }
}

impl ProjectionSwitcher {
    pub fn new() -> Self {
        Self {
            carplay: None,
            android_auto: None,
            reverse_engaged: false,
            preferred_surface: ProjectionSurface::Native,
            active_surface: ProjectionSurface::Native,
        }
    }

    pub fn register(&mut self, provider: Box<dyn ManagedProjectionProvider>) {
        match provider.kind() {
            ProjectionKind::CarPlay => self.carplay = Some(provider),
            ProjectionKind::AndroidAuto => self.android_auto = Some(provider),
        }
    }

    pub fn provider(&self, kind: ProjectionKind) -> Option<&dyn ManagedProjectionProvider> {
        match kind {
            ProjectionKind::CarPlay => self.carplay.as_deref(),
            ProjectionKind::AndroidAuto => self.android_auto.as_deref(),
        }
    }

    pub fn provider_mut(
        &mut self,
        kind: ProjectionKind,
    ) -> Option<&mut Box<dyn ManagedProjectionProvider>> {
        match kind {
            ProjectionKind::CarPlay => self.carplay.as_mut(),
            ProjectionKind::AndroidAuto => self.android_auto.as_mut(),
        }
    }

    pub fn is_connected(&self, kind: ProjectionKind) -> bool {
        self.provider(kind).is_some_and(|p| p.is_connected())
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn active_surface(&self) -> ProjectionSurface {
        self.active_surface
    }

    pub fn preferred_surface(&self) -> ProjectionSurface {
        self.preferred_surface
    }

    fn active_projection(&self) -> Option<ProjectionKind> {
        match self.active_surface {
            ProjectionSurface::Projection(k) => Some(k),
            _ => None,
        }
    }

    /// FMVSS 111 `0 ms` Reverse preemption & instant warm restoration.
    pub fn on_reverse_changed(&mut self, engaged: bool) -> Result<SwitchOutcome, HalError> {
        if self.reverse_engaged == engaged {
            return Ok(SwitchOutcome {
                active_surface: self.active_surface,
                plane_action: PlaneSwapAction::Unchanged,
                hal_commands: Vec::new(),
            });
        }
        self.reverse_engaged = engaged;
        let mut hal_commands = Vec::new();

        if engaged {
            let suspended = self.active_projection();
            if let Some(kind) = suspended
                && let Some(p) = self.provider_mut(kind)
            {
                p.release_held_inputs()?;
                p.set_focus_mode(ProjectionFocusMode::ReverseTransient)?;
                hal_commands.extend(p.drain_hal_commands());
            }
            self.active_surface = ProjectionSurface::BackupCamera;
            return Ok(SwitchOutcome {
                active_surface: self.active_surface,
                plane_action: PlaneSwapAction::ShowBackupCamera {
                    suspended_projection: suspended,
                },
                hal_commands,
            });
        }

        // Disengaging Reverse: immediately restore preferred connected projection or Native
        self.reconcile_preferred_surface()
    }

    /// Switch display & audio focus to `ProjectionKind` (`CarPlay` or `AndroidAuto`).
    /// Keeps the outgoing provider warm in `BackgroundWarm` for instant `< 50 ms` swap-back!
    /// Never overrides BackupCamera while Reverse is engaged (updates `preferred_surface` only).
    pub fn switch_to_projection(
        &mut self,
        target: ProjectionKind,
    ) -> Result<SwitchOutcome, HalError> {
        if !self.is_connected(target) {
            return Err(HalError(format!("{target:?} provider is not connected")));
        }
        self.preferred_surface = ProjectionSurface::Projection(target);
        if self.reverse_engaged {
            // FMVSS 111 invariant: BackupCamera always wins until Reverse disengages!
            return Ok(SwitchOutcome {
                active_surface: ProjectionSurface::BackupCamera,
                plane_action: PlaneSwapAction::Unchanged,
                hal_commands: Vec::new(),
            });
        }
        self.reconcile_preferred_surface()
    }

    /// Switch back to native Greenlight OS launcher while keeping connected projections warm.
    pub fn switch_to_native(&mut self) -> Result<SwitchOutcome, HalError> {
        self.preferred_surface = ProjectionSurface::Native;
        if self.reverse_engaged {
            return Ok(SwitchOutcome {
                active_surface: ProjectionSurface::BackupCamera,
                plane_action: PlaneSwapAction::Unchanged,
                hal_commands: Vec::new(),
            });
        }
        self.reconcile_preferred_surface()
    }

    /// Reconcile live connectivity (call after a provider connects or disconnects):
    /// - If active projection disconnects, automatically falls back to the other warm
    ///   connected projection (if any) or Native launcher and releases stale audio focus.
    /// - If on Native and a projection just connected (with `auto_focus == true`), activates it.
    pub fn sync_connectivity(&mut self, auto_focus: bool) -> Result<SwitchOutcome, HalError> {
        // Handle disconnect of preferred projection
        if let ProjectionSurface::Projection(pref) = self.preferred_surface
            && !self.is_connected(pref)
        {
            let other = match pref {
                ProjectionKind::CarPlay => ProjectionKind::AndroidAuto,
                ProjectionKind::AndroidAuto => ProjectionKind::CarPlay,
            };
            self.preferred_surface = if self.is_connected(other) {
                ProjectionSurface::Projection(other)
            } else {
                ProjectionSurface::Native
            };
        } else if auto_focus && self.preferred_surface == ProjectionSurface::Native {
            if self.is_connected(ProjectionKind::CarPlay) {
                self.preferred_surface = ProjectionSurface::Projection(ProjectionKind::CarPlay);
            } else if self.is_connected(ProjectionKind::AndroidAuto) {
                self.preferred_surface =
                    ProjectionSurface::Projection(ProjectionKind::AndroidAuto);
            }
        }

        if self.reverse_engaged {
            return Ok(SwitchOutcome {
                active_surface: ProjectionSurface::BackupCamera,
                plane_action: PlaneSwapAction::Unchanged,
                hal_commands: Vec::new(),
            });
        }
        self.reconcile_preferred_surface()
    }

    fn reconcile_preferred_surface(&mut self) -> Result<SwitchOutcome, HalError> {
        let target_surface = match self.preferred_surface {
            ProjectionSurface::Projection(k) if self.is_connected(k) => {
                ProjectionSurface::Projection(k)
            }
            _ => ProjectionSurface::Native,
        };

        if target_surface == self.active_surface {
            return Ok(SwitchOutcome {
                active_surface: self.active_surface,
                plane_action: PlaneSwapAction::Unchanged,
                hal_commands: Vec::new(),
            });
        }

        let prev_proj = self.active_projection();
        let mut hal_commands = Vec::new();

        // 1. Deactivate outgoing projection cleanly (releases held inputs & media focus, stays warm!)
        if let Some(old) = prev_proj
            && target_surface != ProjectionSurface::Projection(old)
        {
            if let Some(p) = self.provider_mut(old) {
                p.release_held_inputs()?;
                p.set_focus_mode(ProjectionFocusMode::BackgroundWarm)?;
                hal_commands.extend(p.drain_hal_commands());
            }
            if !hal_commands.iter().any(|c| {
                matches!(
                    c,
                    CarCommand::Audio(AudioCommand::ReleaseFocus {
                        stream: AudioStream::Media
                    })
                )
            }) {
                hal_commands.push(CarCommand::Audio(AudioCommand::ReleaseFocus {
                    stream: AudioStream::Media,
                }));
            }
        }

        // 2. Activate incoming target
        let plane_action = match target_surface {
            ProjectionSurface::Projection(new_kind) => {
                if let Some(p) = self.provider_mut(new_kind) {
                    p.set_focus_mode(ProjectionFocusMode::Active)?;
                    hal_commands.extend(p.drain_hal_commands());
                }
                hal_commands.push(CarCommand::Audio(AudioCommand::RequestFocus {
                    stream: AudioStream::Media,
                }));
                PlaneSwapAction::ActivateProjection {
                    target: new_kind,
                    deactivated: prev_proj.filter(|&k| k != new_kind),
                    request_keyframe: true,
                }
            }
            ProjectionSurface::Native => PlaneSwapAction::ShowNative {
                deactivated_projection: prev_proj,
            },
            ProjectionSurface::BackupCamera => PlaneSwapAction::ShowBackupCamera {
                suspended_projection: prev_proj,
            },
        };

        self.active_surface = target_surface;
        Ok(SwitchOutcome {
            active_surface: self.active_surface,
            plane_action,
            hal_commands,
        })
    }

    /// Route an `InputEvent` to the currently active projection provider.
    /// Returns `Ok(false)` (never forwarding!) while Reverse is engaged or Native UI owns the screen.
    pub fn route_input(&mut self, event: &InputEvent) -> Result<bool, HalError> {
        if self.reverse_engaged {
            return Ok(false);
        }
        let Some(active) = self.active_projection() else {
            return Ok(false);
        };
        if let Some(p) = self.provider_mut(active)
            && p.is_connected()
        {
            p.handle_input(event)?;
            return Ok(true);
        }
        Ok(false)
    }

    /// Fan out vehicle telemetry (night mode, gear, speed, parking brake) to ALL connected
    /// providers so background warm sessions stay in sync for instant `< 50 ms` swaps.
    pub fn broadcast_vehicle_event(&mut self, event: &VehicleEvent) -> Result<(), HalError> {
        if let Some(p) = self.carplay.as_mut()
            && p.is_connected()
        {
            p.on_vehicle_event(event)?;
        }
        if let Some(p) = self.android_auto.as_mut()
            && p.is_connected()
        {
            p.on_vehicle_event(event)?;
        }
        Ok(())
    }
}
