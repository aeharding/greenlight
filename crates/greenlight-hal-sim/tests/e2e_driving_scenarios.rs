// SPDX-License-Identifier: GPL-3.0-or-later
//! Pure Layer-2 Deterministic Driving Scenario, Recorder & Safety-Gate Harness.
//!
//! Exercises `SimHal` <-> `greenlight-kodo` (`KodoEngine` + zero-alloc `hal_bridge`)
//! <-> `greenlight-compositor` (`CompositorState`) <-> `greenlight-recorder` (`.glrec`)
//! completely free of board-specific Layer-1 hardware code, and verifies `scripts/check-safety-invariants.sh`.

use greenlight_compositor::{ActiveSurface, CompositorState};
use greenlight_hal::{
    CameraEvent, CarCommand, CarEvent, CarHal, CarKey, Gear, InputEvent, PowerCommand,
    ProjectionKind, ReverseSource, RotaryId, VehicleEvent,
};
use greenlight_hal_sim::{SimClock, SimHal};
use greenlight_kodo::hal_bridge::{hal_event_to_kodo_input, kodo_action_to_hal_commands};
use greenlight_kodo::state::{KodoEngine, KodoInput, Screen};
use greenlight_recorder::{FlightEvent, FlightRecord, GlrecWriter, read_glrec};
use std::io::Cursor;
use std::path::PathBuf;
use std::process::Command;

struct Layer2Rig {
    clock: SimClock,
    hal: SimHal,
    kodo: KodoEngine,
    compositor: CompositorState,
    recorder: GlrecWriter<Vec<u8>>,
}

impl Layer2Rig {
    fn new() -> Self {
        Self {
            clock: SimClock::new_60hz(),
            hal: SimHal::new(),
            kodo: KodoEngine::new(),
            compositor: CompositorState::new(),
            recorder: GlrecWriter::new(Vec::new()),
        }
    }

    fn drain_and_step(&mut self, frames: usize) {
        while let Some(ev) = self.hal.poll_event().unwrap() {
            self.compositor.on_hal_event(&ev);
            if let Some(ki) = hal_event_to_kodo_input(&ev) {
                self.kodo.handle_input(ki, self.clock.now_s());
            }
        }
        for _ in 0..frames {
            self.clock.advance();
            self.kodo.step(1.0 / 60.0, self.clock.now_s());
            for act in self.kodo.drain_actions() {
                for cmd in kodo_action_to_hal_commands(act) {
                    let _ = self.hal.send_command(cmd);
                }
            }
        }
    }
}

#[test]
fn fmvss111_reverse_preempts_carplay_and_returns_cleanly() {
    let mut rig = Layer2Rig::new();
    rig.hal
        .send_command(CarCommand::Power(PowerCommand::SignalNormalMode))
        .unwrap();

    rig.compositor
        .set_projection_connected(ProjectionKind::CarPlay, true);
    rig.kodo
        .handle_input(KodoInput::CarPlayConnected(true), rig.clock.now_s());
    rig.kodo
        .handle_input(KodoInput::GoScreen(Screen::CarPlay), rig.clock.now_s());
    rig.drain_and_step(4);
    assert_eq!(
        rig.compositor.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
    assert_eq!(rig.kodo.frame().screen, Screen::CarPlay);

    // Engage Reverse -> FMVSS 111 camera MUST preempt CarPlay immediately.
    rig.hal.set_reverse(true);
    rig.drain_and_step(2);
    assert_eq!(rig.compositor.active_surface(), ActiveSurface::BackupCamera);
    assert_eq!(rig.kodo.frame().screen, Screen::Reverse);

    // Try pushing Home while in Reverse -> Reverse MUST remain pinned!
    let ev = CarEvent::Input(InputEvent::Button {
        key: CarKey::Home,
        pressed: true,
    });
    if let Some(ki) = hal_event_to_kodo_input(&ev) {
        rig.kodo.handle_input(ki, rig.clock.now_s());
    }
    rig.drain_and_step(2);
    assert_eq!(rig.kodo.frame().screen, Screen::Reverse);

    // Release Reverse -> returns cleanly to CarPlay!
    rig.hal.set_reverse(false);
    rig.drain_and_step(4);
    assert_eq!(
        rig.compositor.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
}

#[test]
fn rotary_steering_and_flight_recorder_roundtrip() {
    let mut rig = Layer2Rig::new();
    let evs = [
        CarEvent::Vehicle(VehicleEvent::GearChanged { gear: Gear::Drive }),
        CarEvent::Vehicle(VehicleEvent::SteeringAngleChanged { deg_x10: -145 }),
        CarEvent::Input(InputEvent::Rotary {
            id: RotaryId::Commander,
            delta: 1,
        }),
        CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: false,
            source: ReverseSource::Simulated,
        }),
    ];
    for ev in evs {
        rig.compositor.on_hal_event(&ev);
        if let Some(ki) = hal_event_to_kodo_input(&ev) {
            rig.kodo.handle_input(ki, rig.clock.now_s());
        }
    }
    rig.recorder
        .push_record(&FlightRecord {
            ts_us: rig.clock.now_us(),
            src: "sim".into(),
            ev: FlightEvent::Mark {
                reason: "drive_ok".into(),
                manual: false,
            },
        })
        .unwrap();
    rig.drain_and_step(10);

    let bytes = rig.recorder.into_inner().expect("flush glrec");
    let (records, corrupt) = read_glrec(Cursor::new(&bytes));
    assert_eq!(corrupt, 0);
    assert_eq!(records.len(), 1);
}

#[test]
fn repository_passes_guest_safety_invariants_gate() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root");
    let script = repo_root.join("scripts/check-safety-invariants.sh");
    let out = Command::new("bash")
        .arg(&script)
        .arg("--root")
        .arg(repo_root)
        .arg("--strict")
        .output()
        .expect("run check-safety-invariants.sh");
    assert!(
        out.status.success(),
        "check-safety-invariants.sh failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}
