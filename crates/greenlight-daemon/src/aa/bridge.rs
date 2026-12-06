//! Adapter #4 (`docs/wireless-android-auto.md` §7): `ProjectionSwitcher` Coordinator,
//! `CarPlayProjectionAdapter`, and `AaProjectionProxy`.
//!
//! Bridges `greenlight_aa::ProjectionSwitcher` into `greenlight-daemon`'s 60 Hz compositor
//! supervisor so Wireless CarPlay and Wireless Android Auto coexist warm concurrently with:
//! - `< 50 ms` atomic plane + audio focus swaps (`PlaneSwapAction::ActivateProjection`)
//! - Unconditional `0 ms` FMVSS 111 `BackupCamera` preemption releasing held inputs on BOTH
//!   CarPlay and Android Auto immediately (never blocked by background worker I/O)
//! - Vehicle event fanout (`Illumination`, `Gear`, `ParkingBrake`, `Speed`) to both providers.

use crate::aa::transport::{AaWorkerCmd, AaWorkerShared};
use greenlight_aa::{
    ManagedProjectionProvider, PlaneSwapAction, ProjectionFocusMode, ProjectionSurface,
    ProjectionSwitcher, SwitchOutcome,
};
use greenlight_hal::{
    CarCommand, HalError, InputEvent, ProjectionKind, ProjectionProvider, VehicleEvent,
};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

const MAX_CARPLAY_DIRECTIVES: usize = 64;

/// Directives emitted by `CarPlayProjectionAdapter` for `supervisor.rs` to apply to the
/// existing CarPlay HID UDP / Continuity IPC path.
#[derive(Debug, Clone, PartialEq)]
pub enum CarPlayDirective {
    SetFocusMode(ProjectionFocusMode),
    ReleaseHeldInputs,
    RouteInput(InputEvent),
    VehicleEvent(VehicleEvent),
}

/// Shared CarPlay projection bridge state between `supervisor.rs` and `ProjectionSwitcher`.
#[derive(Debug, Default)]
pub struct CarPlayBridgeShared {
    connected: AtomicBool,
    directives: Mutex<VecDeque<CarPlayDirective>>,
}

impl CarPlayBridgeShared {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_connected(&self, connected: bool) {
        self.connected.store(connected, Ordering::Release);
    }

    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    fn push_directive(&self, dir: CarPlayDirective) {
        if let Ok(mut q) = self.directives.lock() {
            if q.len() >= MAX_CARPLAY_DIRECTIVES {
                q.pop_front();
            }
            q.push_back(dir);
        }
    }

    pub fn drain_directives(&self) -> Vec<CarPlayDirective> {
        if let Ok(mut q) = self.directives.lock() {
            q.drain(..).collect()
        } else {
            Vec::new()
        }
    }
}

/// `ManagedProjectionProvider` adapter wrapping `greenlight-daemon`'s Wireless CarPlay path.
pub struct CarPlayProjectionAdapter {
    shared: Arc<CarPlayBridgeShared>,
    focus_mode: ProjectionFocusMode,
}

impl CarPlayProjectionAdapter {
    pub fn new(shared: Arc<CarPlayBridgeShared>) -> Self {
        Self {
            shared,
            focus_mode: ProjectionFocusMode::BackgroundWarm,
        }
    }
}

impl ProjectionProvider for CarPlayProjectionAdapter {
    fn kind(&self) -> ProjectionKind {
        ProjectionKind::CarPlay
    }

    fn is_connected(&self) -> bool {
        self.shared.is_connected()
    }

    fn set_focus(&mut self, focused: bool) -> Result<(), HalError> {
        if focused {
            self.set_focus_mode(ProjectionFocusMode::Active)
        } else {
            self.release_held_inputs()?;
            self.set_focus_mode(ProjectionFocusMode::BackgroundWarm)
        }
    }

    fn handle_input(&mut self, event: &InputEvent) -> Result<(), HalError> {
        if self.focus_mode == ProjectionFocusMode::Active {
            self.shared
                .push_directive(CarPlayDirective::RouteInput(event.clone()));
        }
        Ok(())
    }
}

impl ManagedProjectionProvider for CarPlayProjectionAdapter {
    fn set_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), HalError> {
        self.focus_mode = mode;
        self.shared
            .push_directive(CarPlayDirective::SetFocusMode(mode));
        Ok(())
    }

    fn on_vehicle_event(&mut self, event: &VehicleEvent) -> Result<(), HalError> {
        self.shared
            .push_directive(CarPlayDirective::VehicleEvent(event.clone()));
        Ok(())
    }

    fn release_held_inputs(&mut self) -> Result<(), HalError> {
        self.shared
            .push_directive(CarPlayDirective::ReleaseHeldInputs);
        Ok(())
    }
}

/// Non-blocking `ManagedProjectionProvider` proxy forwarding supervisor switcher decisions to
/// the background `gl-aa-tcp` worker thread via `AaWorkerShared`.
pub struct AaProjectionProxy {
    shared: Arc<AaWorkerShared>,
    focus_mode: ProjectionFocusMode,
}

impl AaProjectionProxy {
    pub fn new(shared: Arc<AaWorkerShared>) -> Self {
        Self {
            shared,
            focus_mode: ProjectionFocusMode::BackgroundWarm,
        }
    }
}

impl ProjectionProvider for AaProjectionProxy {
    fn kind(&self) -> ProjectionKind {
        ProjectionKind::AndroidAuto
    }

    fn is_connected(&self) -> bool {
        self.shared.connected.load(Ordering::Acquire)
    }

    fn set_focus(&mut self, focused: bool) -> Result<(), HalError> {
        if focused {
            self.set_focus_mode(ProjectionFocusMode::Active)
        } else {
            self.release_held_inputs()?;
            self.set_focus_mode(ProjectionFocusMode::BackgroundWarm)
        }
    }

    fn handle_input(&mut self, event: &InputEvent) -> Result<(), HalError> {
        if self.focus_mode == ProjectionFocusMode::Active {
            self.shared.send_cmd(AaWorkerCmd::RouteInput(event.clone()));
        }
        Ok(())
    }
}

impl ManagedProjectionProvider for AaProjectionProxy {
    fn set_focus_mode(&mut self, mode: ProjectionFocusMode) -> Result<(), HalError> {
        self.focus_mode = mode;
        self.shared.send_cmd(AaWorkerCmd::SetFocusMode(mode));
        Ok(())
    }

    fn on_vehicle_event(&mut self, event: &VehicleEvent) -> Result<(), HalError> {
        self.shared
            .send_cmd(AaWorkerCmd::VehicleEvent(event.clone()));
        Ok(())
    }

    fn release_held_inputs(&mut self) -> Result<(), HalError> {
        self.shared.send_cmd(AaWorkerCmd::ReleaseHeldInputs);
        Ok(())
    }

    fn drain_hal_commands(&mut self) -> Vec<CarCommand> {
        self.shared.drain_hal_cmds()
    }
}

/// Result of applying a supervisor event to `ProjectionCoordinator`.
#[derive(Debug, Clone, PartialEq)]
pub struct CoordinatorStep {
    pub active_surface: ProjectionSurface,
    pub plane_action: PlaneSwapAction,
    pub hal_commands: Vec<CarCommand>,
    pub carplay_directives: Vec<CarPlayDirective>,
}

/// Top-level projection coordinator owned by `greenlight-daemon`'s supervisor loop.
///
/// Registers both `CarPlayProjectionAdapter` and `AaProjectionProxy` into
/// `greenlight_aa::ProjectionSwitcher` and exposes non-blocking surface transitions,
/// FMVSS 111 `0 ms` Reverse overrides, input routing, and HAL/directive draining.
pub struct ProjectionCoordinator {
    switcher: ProjectionSwitcher,
    carplay_shared: Arc<CarPlayBridgeShared>,
    aa_shared: Arc<AaWorkerShared>,
}

impl ProjectionCoordinator {
    pub fn new(aa_shared: Arc<AaWorkerShared>) -> Self {
        let carplay_shared = Arc::new(CarPlayBridgeShared::new());
        let mut switcher = ProjectionSwitcher::new();
        switcher.register(Box::new(CarPlayProjectionAdapter::new(Arc::clone(
            &carplay_shared,
        ))));
        switcher.register(Box::new(AaProjectionProxy::new(Arc::clone(&aa_shared))));
        Self {
            switcher,
            carplay_shared,
            aa_shared,
        }
    }

    pub fn is_android_auto_active(&self) -> bool {
        !self.switcher.is_reverse_engaged()
            && self.switcher.active_surface()
                == ProjectionSurface::Projection(ProjectionKind::AndroidAuto)
            && self.aa_shared.connected.load(Ordering::Acquire)
    }

    pub fn is_android_auto_connected(&self) -> bool {
        self.aa_shared.connected.load(Ordering::Acquire)
    }

    #[cfg(test)]
    pub fn is_carplay_connected(&self) -> bool {
        self.carplay_shared.is_connected()
    }

    pub fn request_aa_disconnect(&self) {
        self.aa_shared.send_cmd(AaWorkerCmd::Disconnect);
    }

    fn wrap_outcome(&self, outcome: SwitchOutcome) -> CoordinatorStep {
        let mut hal_commands = outcome.hal_commands;
        hal_commands.extend(self.aa_shared.drain_hal_cmds());
        CoordinatorStep {
            active_surface: outcome.active_surface,
            plane_action: outcome.plane_action,
            hal_commands,
            carplay_directives: self.carplay_shared.drain_directives(),
        }
    }

    /// FMVSS 111 `0 ms` Reverse transition (never fails; always forces `BackupCamera` when `true`).
    pub fn on_reverse_changed(&mut self, engaged: bool) -> CoordinatorStep {
        let outcome = self
            .switcher
            .on_reverse_changed(engaged)
            .unwrap_or(SwitchOutcome {
                active_surface: if engaged {
                    ProjectionSurface::BackupCamera
                } else {
                    self.switcher.active_surface()
                },
                plane_action: if engaged {
                    PlaneSwapAction::ShowBackupCamera {
                        suspended_projection: None,
                    }
                } else {
                    PlaneSwapAction::Unchanged
                },
                hal_commands: Vec::new(),
            });
        self.wrap_outcome(outcome)
    }

    /// Update live connectivity flags for both CarPlay and Android Auto and reconcile surface fallback.
    pub fn sync_connectivity(&mut self, carplay_live: bool) -> CoordinatorStep {
        self.carplay_shared.set_connected(carplay_live);
        let outcome = self
            .switcher
            .sync_connectivity(false)
            .unwrap_or(SwitchOutcome {
                active_surface: self.switcher.active_surface(),
                plane_action: PlaneSwapAction::Unchanged,
                hal_commands: Vec::new(),
            });
        self.wrap_outcome(outcome)
    }

    /// Atomically swap to Wireless CarPlay or Wireless Android Auto (`< 50 ms`, warm handoff).
    pub fn switch_to_projection(&mut self, kind: ProjectionKind) -> Result<CoordinatorStep, HalError> {
        let outcome = self.switcher.switch_to_projection(kind)?;
        Ok(self.wrap_outcome(outcome))
    }

    /// Return to Native Greenlight OS UI while keeping connected projections warm in background.
    pub fn switch_to_native(&mut self) -> CoordinatorStep {
        let outcome = self.switcher.switch_to_native().unwrap_or(SwitchOutcome {
            active_surface: self.switcher.active_surface(),
            plane_action: PlaneSwapAction::Unchanged,
            hal_commands: Vec::new(),
        });
        self.wrap_outcome(outcome)
    }

    /// Route foreground Touch / Commander / SWC input to whichever projection currently owns the screen
    /// (blocked unconditionally while FMVSS 111 Reverse is engaged).
    pub fn route_input(&mut self, event: &InputEvent) -> Result<bool, HalError> {
        self.switcher.route_input(event)
    }

    /// Fan out vehicle sensor events (Night Mode, Gear, Parking Brake, Speed) to ALL connected providers.
    pub fn broadcast_vehicle_event(&mut self, event: &VehicleEvent) {
        let _ = self.switcher.broadcast_vehicle_event(event);
    }

    /// Drain asynchronous HAL commands (`AudioCommand` / `HudCommand`) emitted by the AA worker
    /// and any pending CarPlay directives.
    pub fn poll_background_events(&self) -> (Vec<CarCommand>, Vec<CarPlayDirective>) {
        (
            self.aa_shared.drain_hal_cmds(),
            self.carplay_shared.drain_directives(),
        )
    }
}
