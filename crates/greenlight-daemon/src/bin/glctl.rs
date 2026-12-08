// SPDX-License-Identifier: GPL-3.0-or-later
//! `glctl` — Lightweight Guest UI Control & `/run/mzd/state.shm` Inspector CLI.
//!
//! Sends UI/bench commands to `greenlightd`'s UDP control socket (`127.0.0.1:49875`,
//! `GREENLIGHT_CTL_ADDR`) and inspects live `/run/mzd/state.shm` via `mzd-protocol`.
//! For low-level Layer-1 hardware inspection & control, use `mzdctl` from `mzd-kit`.

use mzd_protocol::StateShmReader;
use std::net::UdpSocket;
use std::process::ExitCode;

const DEFAULT_UDP_CTL_ADDR: &str = "127.0.0.1:49875";

fn usage() -> &'static str {
    "Usage:
  glctl status                    Print live /run/mzd/state.shm snapshot
  glctl <ui-udp-command...>       Send command to greenlightd UDP control socket
                                  (e.g. home, view carplay|settings, knob 1, vol 1, reverse 1, mark <reason>)"
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help") {
        println!("{}", usage());
        return ExitCode::SUCCESS;
    }

    if args[0] == "status" {
        match StateShmReader::open_default() {
            Ok(reader) => {
                let s = reader.read();
                println!(
                    "mzd_state: seq={} rev={} acc={} night={} screen_off={} drm_failover={} bl={}% vol={}/{} batt={}mV",
                    s.seq,
                    s.is_reverse(),
                    s.is_acc_on(),
                    s.is_night_mode(),
                    (s.flags & mzd_protocol::MzdFlags::SCREEN_OFF) != 0,
                    s.is_drm_failover(),
                    s.backlight_pct,
                    s.volume,
                    s.max_volume,
                    s.battery_mv,
                );
                return ExitCode::SUCCESS;
            }
            Err(e) => {
                eprintln!("glctl status error: {e}");
                return ExitCode::from(1);
            }
        }
    }

    let addr =
        std::env::var("GREENLIGHT_CTL_ADDR").unwrap_or_else(|_| DEFAULT_UDP_CTL_ADDR.to_string());
    let line = args.join(" ");
    match UdpSocket::bind("127.0.0.1:0").and_then(|sock| sock.send_to(line.as_bytes(), &addr)) {
        Ok(_) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("glctl udp error ({addr}): {e}");
            ExitCode::from(1)
        }
    }
}
