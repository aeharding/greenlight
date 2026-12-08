// SPDX-License-Identifier: GPL-3.0-or-later
//! Shared CarPlay Commander & Touch HID bridge (`K sel back home dx dy wheel` / `T` / `MT`).
//!
//! Sends low-latency ASCII HID frames to `/run/mzd/carplay-hid.sock` (when present) or
//! `cprxd`'s localhost UDP `127.0.0.1:49876` endpoint.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_hal::CarKey;
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::net::UdpSocket;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::time::{Duration, Instant};

pub const CARPLAY_HID_UDP_ADDR: &str = "127.0.0.1:49876";
const CARPLAY_DPAD_DEFLECTION: i8 = 127;
const CARPLAY_KEY_DEBOUNCE: Duration = Duration::from_millis(35);

/// Non-blocking CarPlay HID transport (Unix DGRAM `/run/mzd/carplay-hid.sock` or UDP `:49876`).
pub struct CarPlayHidSender {
    udp: Option<UdpSocket>,
    unix: Option<UnixDatagram>,
    unix_path: PathBuf,
}

impl CarPlayHidSender {
    pub fn open() -> Self {
        let udp = UdpSocket::bind("127.0.0.1:0").ok();
        if let Some(ref s) = udp {
            let _ = s.set_nonblocking(true);
        }
        let unix = UnixDatagram::unbound().ok();
        if let Some(ref u) = unix {
            let _ = u.set_nonblocking(true);
        }
        let unix_path = mzd_protocol::runtime_dir().join(mzd_protocol::CARPLAY_HID_SOCK_FILE);
        Self {
            udp,
            unix,
            unix_path,
        }
    }

    pub fn send(&self, msg: &str) {
        if let Some(ref u) = self.unix
            && self.unix_path.exists()
            && u.send_to(msg.as_bytes(), &self.unix_path).is_ok()
        {
            return;
        }
        if let Some(ref s) = self.udp {
            let _ = s.send_to(msg.as_bytes(), CARPLAY_HID_UDP_ADDR);
        }
    }
}

/// Single CarPlay Commander HID report (`K sel back home dx dy wheel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CarPlayHidReport {
    pub sel: bool,
    pub back: bool,
    pub home: bool,
    pub dx: i8,
    pub dy: i8,
    pub wheel: i8,
}

impl CarPlayHidReport {
    pub const ALL_RELEASED: Self = Self {
        sel: false,
        back: false,
        home: false,
        dx: 0,
        dy: 0,
        wheel: 0,
    };

    pub fn format_wire(self) -> String {
        format!(
            "K {} {} {} {} {} {}",
            i32::from(self.sel),
            i32::from(self.back),
            i32::from(self.home),
            self.dx,
            self.dy,
            self.wheel
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CarPlayKeyResult {
    NotCarPlayKey,
    NotLive,
    Debounced,
    NoChange,
    Send(CarPlayHidReport),
}

/// Commander HID state machine preserving held axes/buttons across rotary detents and
/// guaranteeing a clean `"K 0 0 0 0 0 0"` release whenever live CarPlay focus ends.
#[derive(Debug, Default)]
pub struct CarPlayHidState {
    live: bool,
    sel: bool,
    back: bool,
    home: bool,
    left: bool,
    right: bool,
    up: bool,
    down: bool,
    last_press: Option<(CarKey, Instant)>,
}

impl CarPlayHidState {
    pub fn is_carplay_key(key: CarKey) -> bool {
        matches!(
            key,
            CarKey::CommanderPush
                | CarKey::Back
                | CarKey::CommanderUp
                | CarKey::CommanderDown
                | CarKey::CommanderLeft
                | CarKey::CommanderRight
        )
    }

    pub fn any_held(&self) -> bool {
        self.sel || self.back || self.home || self.left || self.right || self.up || self.down
    }

    fn dx(&self) -> i8 {
        match (self.left, self.right) {
            (true, false) => -CARPLAY_DPAD_DEFLECTION,
            (false, true) => CARPLAY_DPAD_DEFLECTION,
            _ => 0,
        }
    }

    fn dy(&self) -> i8 {
        match (self.up, self.down) {
            (true, false) => -CARPLAY_DPAD_DEFLECTION,
            (false, true) => CARPLAY_DPAD_DEFLECTION,
            _ => 0,
        }
    }

    pub fn current_report(&self, wheel: i8) -> CarPlayHidReport {
        CarPlayHidReport {
            sel: self.sel,
            back: self.back,
            home: self.home,
            dx: self.dx(),
            dy: self.dy(),
            wheel,
        }
    }

    pub fn set_home(&mut self, pressed: bool) -> Option<CarPlayHidReport> {
        if (pressed && !self.live) || self.home == pressed {
            return None;
        }
        self.home = pressed;
        Some(self.current_report(0))
    }

    pub fn set_back(&mut self, pressed: bool) -> Option<CarPlayHidReport> {
        if (pressed && !self.live) || self.back == pressed {
            return None;
        }
        self.back = pressed;
        Some(self.current_report(0))
    }

    pub fn set_live(&mut self, live: bool) -> Option<CarPlayHidReport> {
        let was_live = self.live;
        self.live = live;
        if !live {
            let had_held = self.any_held();
            self.sel = false;
            self.back = false;
            self.home = false;
            self.left = false;
            self.right = false;
            self.up = false;
            self.down = false;
            self.last_press = None;
            if was_live && had_held {
                return Some(CarPlayHidReport::ALL_RELEASED);
            }
        }
        None
    }

    pub fn handle_rotary(&self, delta: i32) -> Option<(CarPlayHidReport, usize)> {
        if !self.live || delta == 0 {
            return None;
        }
        let step = delta.signum() as i8;
        let count = delta.abs().min(8) as usize;
        Some((self.current_report(step), count))
    }

    pub fn handle_key(&mut self, key: CarKey, pressed: bool, now: Instant) -> CarPlayKeyResult {
        if !Self::is_carplay_key(key) {
            return CarPlayKeyResult::NotCarPlayKey;
        }
        if !self.live {
            return CarPlayKeyResult::NotLive;
        }
        if pressed {
            if let Some((prev_k, prev_t)) = self.last_press
                && prev_k == key
                && now.saturating_duration_since(prev_t) < CARPLAY_KEY_DEBOUNCE
            {
                return CarPlayKeyResult::Debounced;
            }
            self.last_press = Some((key, now));
        }

        let before = self.current_report(0);
        match key {
            CarKey::CommanderPush => self.sel = pressed,
            CarKey::Back => self.back = pressed,
            CarKey::CommanderLeft => self.left = pressed,
            CarKey::CommanderRight => self.right = pressed,
            CarKey::CommanderUp => self.up = pressed,
            CarKey::CommanderDown => self.down = pressed,
            _ => unreachable!(),
        }
        let after = self.current_report(0);
        if after != before {
            CarPlayKeyResult::Send(after)
        } else {
            CarPlayKeyResult::NoChange
        }
    }
}

pub fn emit_carplay_hid_report(
    sender: &CarPlayHidSender,
    rec: &FlightEmitter,
    report: CarPlayHidReport,
) {
    let wire = report.format_wire();
    sender.send(&wire);
    rec.emit(FlightEvent::KnobHid {
        sel: report.sel,
        back: report.back,
        home: report.home,
        dx: report.dx,
        dy: report.dy,
        wheel: report.wheel,
    });
}
