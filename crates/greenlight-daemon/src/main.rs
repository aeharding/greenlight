// SPDX-License-Identifier: GPL-3.0-or-later
//! `greenlightd` — Greenlight OS Pure Layer-2 Infotainment Guest for `mzd-kit` (`PROTOCOL_V1.md`).
//!
//! Modes:
//! - `--cmu` (Linux/CMU): 60 FPS Vivante GC2000 Kodo Obsidian GLES2 compositor consuming
//!   `/run/mzd/state.shm` (`< 50 ns`), `/run/mzd/input.sock` (16 B binary), `/run/mzd/hal.sock`
//!   (binary C-ABI + TLV), and zero-copy DMABUF `/run/mzd/camera.sock` + `/run/mzd/video.sock`.
//! - `--mzd-smoke [run_dir]`: Headless `/run/mzd/*` protocol smoke test against `mzdd-sim`/`mzdd`.
//! - `--sim` (host): Desktop simulator self-test verifying Open Car HAL + Reverse override.

#[allow(unused_macros)]
macro_rules! gl_log {
    ($($arg:tt)*) => {
        greenlight_daemon::gl_log!($($arg)*)
    };
}

#[allow(unused_macros)]
macro_rules! gl_warn {
    ($($arg:tt)*) => {
        greenlight_daemon::gl_warn!($($arg)*)
    };
}

use greenlight_daemon::mzd_adapter;
#[cfg(target_os = "linux")]
use greenlight_daemon::{carplay_hid, guest_storage, log_ts, subsystems};

#[cfg(target_os = "linux")]
mod display;
#[cfg(target_os = "linux")]
mod input;
mod kodo_host;
mod maps;
mod media;
mod pairing;
#[cfg(target_os = "linux")]
mod supervisor;
#[cfg(target_os = "linux")]
mod video_ipc;

#[cfg(not(target_arch = "arm"))]
use greenlight_compositor::{ActiveSurface, CompositorState};
#[cfg(not(target_arch = "arm"))]
use greenlight_hal::{CarCommand, CarHal, PowerCommand, ProjectionKind};
#[cfg(not(target_arch = "arm"))]
use greenlight_hal_sim::SimHal;
use std::path::PathBuf;

#[cfg(not(target_arch = "arm"))]
fn run_sim_selftest() {
    let mut hal = SimHal::new();
    let mut comp = CompositorState::new();
    let caps = hal.capabilities();
    println!(
        "greenlightd[sim]: board={} display={}x{} camera={} hud={}",
        caps.board_id,
        caps.display_width,
        caps.display_height,
        caps.has_backup_camera,
        caps.has_hud
    );
    hal.send_command(CarCommand::Power(PowerCommand::SetPowerHold { hold: true }))
        .unwrap();
    hal.send_command(CarCommand::Power(PowerCommand::SignalNormalMode))
        .unwrap();

    comp.set_projection_connected(ProjectionKind::CarPlay, true);
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );

    hal.set_reverse(true);
    while let Some(ev) = hal.poll_event().unwrap() {
        comp.on_hal_event(&ev);
    }
    assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

    hal.set_reverse(false);
    while let Some(ev) = hal.poll_event().unwrap() {
        comp.on_hal_event(&ev);
    }
    assert_eq!(
        comp.active_surface(),
        ActiveSurface::Projection(ProjectionKind::CarPlay)
    );
    println!("GREENLIGHT_SIM_OK");
}

fn main() {
    std::panic::set_hook(Box::new(|info| {
        let msg = info.to_string();
        gl_warn!("GREENLIGHTD_PANIC: {msg}");
        let em = greenlight_recorder::FlightEmitter::new("daemon");
        em.emit(greenlight_recorder::FlightEvent::Crash {
            proc_name: "greenlightd".into(),
            detail: msg,
        });
    }));
    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--mzd-smoke") {
        let run_dir = args
            .get(pos + 1)
            .filter(|a| !a.starts_with('-'))
            .map(PathBuf::from)
            .unwrap_or_else(mzd_protocol::runtime_dir);
        if let Err(e) = mzd_adapter::run_mzd_smoke(&run_dir) {
            eprintln!("GREENLIGHT_MZD_SMOKE_FAIL: {e}");
            std::process::exit(1);
        }
        return;
    }
    if args.iter().any(|a| a == "--cmu") {
        #[cfg(target_os = "linux")]
        supervisor::run_cmu_supervisor();
        #[cfg(not(target_os = "linux"))]
        eprintln!("--cmu is only supported on Linux CMU targets");
        return;
    }
    #[cfg(not(target_arch = "arm"))]
    run_sim_selftest();
    #[cfg(target_arch = "arm")]
    {
        eprintln!(
            "greenlightd: --sim is only supported on host/desktop builds; pass --cmu or --mzd-smoke"
        );
        std::process::exit(2);
    }
}
