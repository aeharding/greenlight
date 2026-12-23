// SPDX-License-Identifier: GPL-3.0-or-later
//! Shared CarPlay Commander & Touch HID bridge (`K sel back home dx dy wheel` / `T` / `MT`).
//!
//! Sends low-latency ASCII HID datagrams strictly over `cprxd`-bound `/run/cprxd/hid.sock`
//! (`CPRX_HID_SOCK` / `$CPRX_RUN_DIR/hid.sock`, symlink-safe Unix `SOCK_DGRAM`).

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_carplay::DEFAULT_CPRXD_HID_SOCK;
use greenlight_recorder::{FlightEmitter, FlightEvent};
use mzd_protocol::CarKey;
use std::io::ErrorKind;
use std::os::unix::fs::FileTypeExt;
use std::os::unix::net::UnixDatagram;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Mutex, RwLock};
use std::time::{Duration, Instant};

const CARPLAY_DPAD_DEFLECTION: i8 = 127;
const CARPLAY_KEY_DEBOUNCE: Duration = Duration::from_millis(35);
const HID_ERR_LOG_INTERVAL: Duration = Duration::from_secs(5);

/// Resolve the `cprxd`-bound Unix `SOCK_DGRAM` HID socket path (`/run/cprxd/hid.sock`).
pub fn resolve_cprxd_hid_sock_path() -> PathBuf {
    if let Some(p) = std::env::var_os("CPRX_HID_SOCK").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    if let Some(dir) = std::env::var_os("CPRX_RUN_DIR").filter(|v| !v.is_empty()) {
        return PathBuf::from(dir).join("hid.sock");
    }
    PathBuf::from(DEFAULT_CPRXD_HID_SOCK)
}

/// Non-blocking, thread-safe CarPlay HID transport (Unix `SOCK_DGRAM` `/run/cprxd/hid.sock`).
/// Shared safely between the 60 Hz compositor thread (Commander keys) and the real-time
/// `gl-input-rt` touch & rotary forwarder thread.
///
/// Validates `symlink_metadata()` (fail-closed symlink & socket-type check) ONCE per connection
/// and sends over a connected `UnixDatagram` in a single `send(2)` syscall on the hot path
/// (ZERO `lstat(2)` or path lookup per touch/click), automatically re-validating & reconnecting
/// if `cprxd` restarts.
pub struct CarPlayHidSender {
    conn: RwLock<Option<UnixDatagram>>,
    unix_path: PathBuf,
    last_err_log: Mutex<Option<Instant>>,
    suppressed_err_count: AtomicU64,
    send_err_count: AtomicU64,
    logged_first_key: AtomicBool,
    logged_first_touch: AtomicBool,
}

impl CarPlayHidSender {
    pub fn open() -> Self {
        Self::open_at(resolve_cprxd_hid_sock_path())
    }

    pub fn open_at(unix_path: PathBuf) -> Self {
        Self {
            conn: RwLock::new(None),
            unix_path,
            last_err_log: Mutex::new(None),
            suppressed_err_count: AtomicU64::new(0),
            send_err_count: AtomicU64::new(0),
            logged_first_key: AtomicBool::new(false),
            logged_first_touch: AtomicBool::new(false),
        }
    }

    #[allow(dead_code)]
    pub fn unix_path(&self) -> &Path {
        &self.unix_path
    }

    /// Reset once-per-session first-TX diagnostic latches when a CarPlay session starts or ends.
    pub fn reset_session_log(&self) {
        self.logged_first_key.store(false, Ordering::Relaxed);
        self.logged_first_touch.store(false, Ordering::Relaxed);
    }

    #[allow(dead_code)]
    pub fn send_err_count(&self) -> u64 {
        self.send_err_count.load(Ordering::Relaxed)
    }

    #[allow(dead_code)]
    pub fn suppressed_err_count(&self) -> u64 {
        self.suppressed_err_count.load(Ordering::Relaxed)
    }

    #[allow(dead_code)]
    pub fn logged_first_key(&self) -> bool {
        self.logged_first_key.load(Ordering::Relaxed)
    }

    #[allow(dead_code)]
    pub fn logged_first_touch(&self) -> bool {
        self.logged_first_touch.load(Ordering::Relaxed)
    }

    fn log_err_rate_limited(&self, kind: &str, detail: &str) {
        self.send_err_count.fetch_add(1, Ordering::Relaxed);
        let now = Instant::now();
        let mut guard = self.last_err_log.lock().unwrap_or_else(|e| e.into_inner());
        if guard.is_none_or(|prev| now.saturating_duration_since(prev) >= HID_ERR_LOG_INTERVAL) {
            let suppressed = self.suppressed_err_count.swap(0, Ordering::Relaxed);
            *guard = Some(now);
            drop(guard);
            crate::gl_warn!(
                "CARPLAY_HID_SEND_ERR: kind={kind} path={} err={detail} suppressed={suppressed}",
                self.unix_path.display()
            );
        } else {
            self.suppressed_err_count.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn connect_verified(&self) -> Result<UnixDatagram, (&'static str, String)> {
        let meta = std::fs::symlink_metadata(&self.unix_path)
            .map_err(|e| ("missing_sock", e.to_string()))?;
        if meta.file_type().is_symlink() {
            return Err(("symlink_refused", "refusing symlink hid.sock target".into()));
        }
        if !meta.file_type().is_socket() {
            return Err(("not_socket", "target path is not a unix socket".into()));
        }
        let u = UnixDatagram::unbound().map_err(|e| ("unbound", e.to_string()))?;
        if let Err(e) = u.set_nonblocking(true) {
            crate::gl_warn!(
                "CARPLAY_HID_NONBLOCK_ERR: path={} err={e}",
                self.unix_path.display()
            );
        }
        u.connect(&self.unix_path)
            .map_err(|e| ("connect", e.to_string()))?;
        Ok(u)
    }

    fn record_sent(&self, msg: &str, written: usize) -> bool {
        if written == msg.len() {
            if msg.starts_with("K ") && !self.logged_first_key.swap(true, Ordering::Relaxed) {
                crate::gl_log!(
                    "CARPLAY_HID_FIRST_KEY_TX: path={} msg='{msg}'",
                    self.unix_path.display()
                );
            } else if (msg.starts_with("T ") || msg.starts_with("MT "))
                && !self.logged_first_touch.swap(true, Ordering::Relaxed)
            {
                crate::gl_log!(
                    "CARPLAY_HID_FIRST_TOUCH_TX: path={} msg='{msg}'",
                    self.unix_path.display()
                );
            }
            true
        } else {
            self.log_err_rate_limited(
                "short_send",
                &format!("wrote {written}/{} bytes", msg.len()),
            );
            false
        }
    }

    pub fn send(&self, msg: &str) -> bool {
        // Hot path: single connected `send(2)` syscall under uncontended shared `RwLock::read()`,
        // zero `lstat(2)` and zero kernel path resolution!
        let fast_res = {
            let guard = self.conn.read().unwrap_or_else(|e| e.into_inner());
            guard.as_ref().map(|u| u.send(msg.as_bytes()))
        };
        match fast_res {
            Some(Ok(n)) => return self.record_sent(msg, n),
            Some(Err(e)) if e.kind() == ErrorKind::WouldBlock => {
                self.log_err_rate_limited("would_block", &e.to_string());
                return false;
            }
            Some(Err(_)) => {
                // Peer restarted or unlinked (`ECONNREFUSED` / `ENOTCONN` / `EPIPE`): drop stale
                // socket and fall through to symlink-verified reconnect + 1 retry.
                let mut guard = self.conn.write().unwrap_or_else(|e| e.into_inner());
                *guard = None;
            }
            None => {}
        }

        let sock = match self.connect_verified() {
            Ok(s) => s,
            Err((kind, detail)) => {
                self.log_err_rate_limited(kind, &detail);
                return false;
            }
        };
        match sock.send(msg.as_bytes()) {
            Ok(n) => {
                let mut guard = self.conn.write().unwrap_or_else(|e| e.into_inner());
                *guard = Some(sock);
                drop(guard);
                self.record_sent(msg, n)
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                let mut guard = self.conn.write().unwrap_or_else(|e| e.into_inner());
                *guard = Some(sock);
                drop(guard);
                self.log_err_rate_limited("would_block", &e.to_string());
                false
            }
            Err(e) => {
                self.log_err_rate_limited("send", &e.to_string());
                false
            }
        }
    }
}

/// Bitmask constants for lock-free held-button mirroring into `gl-input-rt`.
pub const HID_MASK_SEL: u8 = 1 << 0;
pub const HID_MASK_BACK: u8 = 1 << 1;
pub const HID_MASK_HOME: u8 = 1 << 2;
pub const HID_MASK_LEFT: u8 = 1 << 3;
pub const HID_MASK_RIGHT: u8 = 1 << 4;
pub const HID_MASK_UP: u8 = 1 << 5;
pub const HID_MASK_DOWN: u8 = 1 << 6;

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

    /// Build a CarPlay HID report from the lock-free held-button bitmask + rotary `wheel` detent.
    pub const fn from_held_mask(mask: u8, wheel: i8) -> Self {
        let left = (mask & HID_MASK_LEFT) != 0;
        let right = (mask & HID_MASK_RIGHT) != 0;
        let up = (mask & HID_MASK_UP) != 0;
        let down = (mask & HID_MASK_DOWN) != 0;
        let dx = match (left, right) {
            (true, false) => -CARPLAY_DPAD_DEFLECTION,
            (false, true) => CARPLAY_DPAD_DEFLECTION,
            _ => 0,
        };
        let dy = match (up, down) {
            (true, false) => -CARPLAY_DPAD_DEFLECTION,
            (false, true) => CARPLAY_DPAD_DEFLECTION,
            _ => 0,
        };
        Self {
            sel: (mask & HID_MASK_SEL) != 0,
            back: (mask & HID_MASK_BACK) != 0,
            home: (mask & HID_MASK_HOME) != 0,
            dx,
            dy,
            wheel,
        }
    }

    /// Zero-allocation stack formatter (`<= 22 B`) for real-time `gl-input-rt` rotary dispatch.
    pub fn format_wire_buf(self, buf: &mut [u8; 32]) -> &str {
        use std::io::Write as _;
        let mut cur = std::io::Cursor::new(&mut buf[..]);
        let _ = write!(
            cur,
            "K {} {} {} {} {} {}",
            i32::from(self.sel),
            i32::from(self.back),
            i32::from(self.home),
            self.dx,
            self.dy,
            self.wheel
        );
        let len = cur.position() as usize;
        std::str::from_utf8(&buf[..len]).unwrap_or("K 0 0 0 0 0 0")
    }

    pub fn format_wire(self) -> String {
        let mut buf = [0u8; 32];
        self.format_wire_buf(&mut buf).to_owned()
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

    /// Compact held-button bitmask mirrored atomically into `gl-input-rt` for `< 1 ms` CarPlay
    /// rotary forwarding without dropping held `sel`/`back`/`home`/D-pad chords.
    pub const fn held_mask(&self) -> u8 {
        let mut m = 0u8;
        if self.sel {
            m |= HID_MASK_SEL;
        }
        if self.back {
            m |= HID_MASK_BACK;
        }
        if self.home {
            m |= HID_MASK_HOME;
        }
        if self.left {
            m |= HID_MASK_LEFT;
        }
        if self.right {
            m |= HID_MASK_RIGHT;
        }
        if self.up {
            m |= HID_MASK_UP;
        }
        if self.down {
            m |= HID_MASK_DOWN;
        }
        m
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hid_sender_delivers_unix_dgram_and_rejects_symlinks() {
        let dir = std::env::temp_dir().join(format!("gl-cprxd-hid-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("hid.sock");

        let rx = UnixDatagram::bind(&sock_path).unwrap();
        rx.set_read_timeout(Some(Duration::from_millis(250)))
            .unwrap();

        let tx = CarPlayHidSender::open_at(sock_path.clone());
        assert_eq!(tx.unix_path(), sock_path.as_path());
        assert!(!tx.logged_first_key());
        assert!(!tx.logged_first_touch());

        assert!(tx.send("K 1 0 0 0 0 2"));
        assert!(tx.logged_first_key());
        assert!(!tx.logged_first_touch());
        let mut buf = [0u8; 64];
        let n = rx.recv(&mut buf).unwrap();
        assert_eq!(&buf[..n], b"K 1 0 0 0 0 2");

        assert!(tx.send("T 1 200 240"));
        assert!(tx.logged_first_touch());
        let n = rx.recv(&mut buf).unwrap();
        assert_eq!(&buf[..n], b"T 1 200 240");
        assert_eq!(tx.send_err_count(), 0);

        // Session reset clears once-per-session first-TX diagnostic latches cleanly
        tx.reset_session_log();
        assert!(!tx.logged_first_key());
        assert!(!tx.logged_first_touch());
        assert!(tx.send("MT 2 0 1 240 240 1 1 560 240"));
        assert!(tx.logged_first_touch());
        let n = rx.recv(&mut buf).unwrap();
        assert_eq!(&buf[..n], b"MT 2 0 1 240 240 1 1 560 240");

        // Refuses symlink targets fail-closed and counts/rate-limits errors loudly
        let link_path = dir.join("hid-link.sock");
        std::os::unix::fs::symlink(&sock_path, &link_path).unwrap();
        let bad_tx = CarPlayHidSender::open_at(link_path);
        assert!(!bad_tx.send("K 0 0 0 0 0 0"));
        assert!(!bad_tx.send("K 0 0 0 0 0 0"));
        assert_eq!(bad_tx.send_err_count(), 2);
        assert_eq!(bad_tx.suppressed_err_count(), 1);
        rx.set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        assert!(rx.recv(&mut buf).is_err());

        // Missing socket & regular non-socket file fail loudly (never silently swallowed)
        let missing_tx = CarPlayHidSender::open_at(dir.join("does-not-exist.sock"));
        assert!(!missing_tx.send("T 1 10 20"));
        assert_eq!(missing_tx.send_err_count(), 1);

        let reg_path = dir.join("not-a-sock.txt");
        std::fs::write(&reg_path, b"nope").unwrap();
        let reg_tx = CarPlayHidSender::open_at(reg_path);
        assert!(!reg_tx.send("K 0 0 0 0 0 1"));
        assert_eq!(reg_tx.send_err_count(), 1);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave14_hid_sender_reconnects_after_peer_restart_and_refuses_post_restart_symlink() {
        let dir = std::env::temp_dir().join(format!(
            "gl-cprxd-hid-reconnect-test-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("hid.sock");
        let decoy_path = dir.join("decoy.sock");

        let rx1 = UnixDatagram::bind(&sock_path).unwrap();
        rx1.set_read_timeout(Some(Duration::from_millis(250)))
            .unwrap();
        let tx = CarPlayHidSender::open_at(sock_path.clone());
        assert!(tx.send("K 0 0 0 0 0 1"));
        let mut buf = [0u8; 64];
        let n1 = rx1.recv(&mut buf).unwrap();
        assert_eq!(&buf[..n1], b"K 0 0 0 0 0 1");

        // Simulate `cprxd` restart: drop old socket, unlink, re-bind new inode at same path!
        drop(rx1);
        let _ = std::fs::remove_file(&sock_path);
        let rx2 = UnixDatagram::bind(&sock_path).unwrap();
        rx2.set_read_timeout(Some(Duration::from_millis(250)))
            .unwrap();

        // Single `send()` detects stale connected peer, re-verifies symlink safety, reconnects,
        // and delivers the packet with zero lost clicks!
        assert!(tx.send("K 0 0 0 0 0 -1"));
        let n2 = rx2.recv(&mut buf).unwrap();
        assert_eq!(&buf[..n2], b"K 0 0 0 0 0 -1");
        assert_eq!(tx.send_err_count(), 0);

        // If after peer shutdown the path is replaced by a symlink, reconnect MUST refuse fail-closed!
        drop(rx2);
        let _ = std::fs::remove_file(&sock_path);
        let decoy = UnixDatagram::bind(&decoy_path).unwrap();
        decoy
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        std::os::unix::fs::symlink(&decoy_path, &sock_path).unwrap();
        assert!(!tx.send("K 0 0 0 0 0 1"));
        assert!(decoy.recv(&mut buf).is_err());

        // Verify zero-alloc `format_wire_buf` & `held_mask` / `from_held_mask` parity!
        let mut st = CarPlayHidState::default();
        st.set_live(true);
        let _ = st.handle_key(CarKey::CommanderPush, true, Instant::now());
        let _ = st.handle_key(CarKey::CommanderLeft, true, Instant::now());
        let rep = CarPlayHidReport::from_held_mask(st.held_mask(), -1);
        let mut wire_buf = [0u8; 32];
        assert_eq!(rep.format_wire_buf(&mut wire_buf), "K 1 0 0 -127 0 -1");
        assert_eq!(rep.format_wire(), "K 1 0 0 -127 0 -1");

        let _ = std::fs::remove_dir_all(&dir);
    }
}
