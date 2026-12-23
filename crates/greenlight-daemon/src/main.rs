// SPDX-License-Identifier: GPL-3.0-or-later
//! `greenlightd` — Greenlight OS Pure Layer-2 Infotainment Guest for `mzd-kit` (`PROTOCOL_V1.md`).
//!
//! Modes:
//! - `--cmu [--exit-on-shutdown]`: 60 FPS Kodo Obsidian GLES2/GL compositor via
//!   `mzd-display::GlDisplay` (runs identically on Mazda Connect Gen-1 hardware AND locally inside
//!   `mzd-vm --gui` / `mzd-vm screenshot`), consuming `/run/mzd/state.shm`, `/run/mzd/input.sock`,
//!   `/run/mzd/hal.sock`, and zero-copy DMABUF `/run/mzd/camera.sock` + `/run/mzd/video.sock`.
//! - `--mzd-smoke [run_dir]`: Headless `/run/mzd/*` protocol smoke test against `mzd-vm` / `mzdd`.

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

use greenlight_daemon::{carplay_hid, clock_sync, guest_storage, log_ts, mzd_adapter, subsystems};
use std::path::PathBuf;

mod display;
mod input;
mod kodo_host;
mod maps;
mod media;
mod pairing;
mod supervisor;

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
        let exit_on_shutdown = args.iter().any(|a| a == "--exit-on-shutdown");
        supervisor::run_cmu_supervisor(exit_on_shutdown);
        return;
    }
    eprintln!("Usage: greenlightd --cmu [--exit-on-shutdown] | --mzd-smoke [run_dir]");
    std::process::exit(2);
}
