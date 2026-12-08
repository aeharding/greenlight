// SPDX-License-Identifier: GPL-3.0-or-later
//! Non-blocking CarPlay Continuity Unix NDJSON client (`cprxd` `IPC_V1.md` §3).
//!
//! Under Fork B, `cprxd` binds and owns `/run/cprxd/control.sock` (`AF_UNIX`, `SOCK_STREAM`,
//! mode `0660`). `greenlightd` connects strictly as a non-blocking client with 150 ms paced
//! reconnects, bounded 64 KiB TX / 16 KiB RX framing buffers, symlink-safe socket verification,
//! and zero default loopback UDP listeners (UDP `:49877`/`:49878` is opt-in via
//! `CPRX_DEBUG_UDP=1` or `GL_DEBUG_UDP=1` only).

use greenlight_carplay::ipc::MAX_IPC_LINE_BYTES;
use greenlight_carplay::{
    ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityIpcError, ContinuityMessage,
    ContinuityUdpEndpoint, DEFAULT_CARPLAY_CMD_UDP_ADDR, DEFAULT_CARPLAY_EVT_UDP_ADDR,
    DEFAULT_CPRXD_CONTROL_SOCK,
};
use std::collections::VecDeque;
use std::io::{self, ErrorKind, Read, Write};
use std::net::SocketAddr;
use std::os::unix::fs::FileTypeExt;
use std::os::unix::io::FromRawFd;
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Open a non-blocking `AF_UNIX` `SOCK_STREAM` socket and initiate `connect()` without ever
/// stalling the 60 Hz compositor loop even if `cprxd`'s listen backlog is full.
fn connect_unix_nonblocking(path: &Path) -> io::Result<UnixStream> {
    let bytes = path.as_os_str().as_encoded_bytes();
    let mut addr: libc::sockaddr_un = unsafe { std::mem::zeroed() };
    addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
    if bytes.is_empty() || bytes.len() >= addr.sun_path.len() {
        return Err(io::Error::new(
            ErrorKind::InvalidInput,
            "unix socket path empty or too long",
        ));
    }
    for (dst, &b) in addr.sun_path.iter_mut().zip(bytes.iter()) {
        *dst = b as libc::c_char;
    }

    #[cfg(target_os = "linux")]
    let fd = unsafe {
        libc::socket(
            libc::AF_UNIX,
            libc::SOCK_STREAM | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
            0,
        )
    };
    #[cfg(not(target_os = "linux"))]
    let fd = unsafe {
        let s = libc::socket(libc::AF_UNIX, libc::SOCK_STREAM, 0);
        if s >= 0 {
            let _ = libc::fcntl(s, libc::F_SETFD, libc::FD_CLOEXEC);
            let flags = libc::fcntl(s, libc::F_GETFL, 0);
            if flags >= 0 {
                let _ = libc::fcntl(s, libc::F_SETFL, flags | libc::O_NONBLOCK);
            }
        }
        s
    };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }

    let rc = unsafe {
        libc::connect(
            fd,
            &addr as *const libc::sockaddr_un as *const libc::sockaddr,
            std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
        )
    };
    if rc != 0 {
        let err = io::Error::last_os_error();
        if err.raw_os_error() != Some(libc::EINPROGRESS) {
            unsafe { libc::close(fd) };
            return Err(err);
        }
    }
    Ok(unsafe { UnixStream::from_raw_fd(fd) })
}

/// Bounded non-blocking outbound Unix socket write buffer cap (64 KiB, P0-2).
pub const MAX_CONTINUITY_TX_BYTES: usize = 64 * 1024;
const RECONNECT_INTERVAL: Duration = Duration::from_millis(150);

/// Resolve the `cprxd`-bound Unix `SOCK_STREAM` control socket path (`/run/cprxd/control.sock`).
pub fn resolve_cprxd_control_sock_path() -> PathBuf {
    if let Some(p) = std::env::var_os("CPRX_CONTROL_SOCK").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    if let Some(p) = std::env::var_os("GL_CONTINUITY_SOCK").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    if let Some(dir) = std::env::var_os("CPRX_RUN_DIR").filter(|v| !v.is_empty()) {
        return PathBuf::from(dir).join("control.sock");
    }
    PathBuf::from(DEFAULT_CPRXD_CONTROL_SOCK)
}

/// Returns `true` only when opt-in loopback UDP debug mode is explicitly requested.
pub fn debug_udp_enabled() -> bool {
    std::env::var("CPRX_DEBUG_UDP").is_ok_and(|v| v == "1")
        || std::env::var("GL_DEBUG_UDP").is_ok_and(|v| v == "1")
}

/// Outcome flags from [`ContinuityIpcBridge::poll_events`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ContinuityPollResult {
    /// `true` on the tick that the client establishes (or re-establishes) a Unix connection to `cprxd`.
    pub connected: bool,
    /// `true` on the tick that the active Unix connection to `cprxd` closed or errored.
    pub unix_disconnected: bool,
}

/// Non-blocking streaming NDJSON Unix client with bounded RX & TX buffers (P0-2).
/// Preserves exact partial-write suffixes across `WouldBlock` so outbound NDJSON lines can
/// never interleave or corrupt framing; drops cleanly if the 64 KiB cap is exceeded.
struct NonBlockingUnixClient {
    stream: UnixStream,
    read_buf: Vec<u8>,
    write_buf: VecDeque<u8>,
}

impl NonBlockingUnixClient {
    fn new(stream: UnixStream) -> Self {
        Self {
            stream,
            read_buf: Vec::with_capacity(1024),
            write_buf: VecDeque::with_capacity(4096),
        }
    }

    fn flush_tx(&mut self) -> io::Result<()> {
        while !self.write_buf.is_empty() {
            let (front, _) = self.write_buf.as_slices();
            match self.stream.write(front) {
                Ok(0) => {
                    return Err(io::Error::new(
                        ErrorKind::WriteZero,
                        "continuity unix peer closed during write",
                    ));
                }
                Ok(n) => {
                    self.write_buf.drain(..n);
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == ErrorKind::WouldBlock => return Ok(()),
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    fn queue_send(&mut self, env: &ContinuityEnvelope) -> Result<(), ContinuityIpcError> {
        let line = env.to_ndjson_line()?;
        let bytes = line.as_bytes();
        if self.write_buf.len().saturating_add(bytes.len()) > MAX_CONTINUITY_TX_BYTES {
            return Err(ContinuityIpcError::Io(io::Error::new(
                ErrorKind::WriteZero,
                "continuity tx buffer overflow (>64 KiB)",
            )));
        }
        self.write_buf.extend(bytes);
        self.flush_tx().map_err(ContinuityIpcError::Io)
    }

    fn recv(&mut self) -> Result<Option<ContinuityEnvelope>, ContinuityIpcError> {
        loop {
            if let Some(nl_pos) = self.read_buf.iter().position(|&b| b == b'\n') {
                let line_len = nl_pos + 1;
                if line_len > MAX_IPC_LINE_BYTES {
                    self.read_buf.clear();
                    return Err(ContinuityIpcError::MessageTooLarge {
                        max: MAX_IPC_LINE_BYTES,
                        actual: line_len,
                    });
                }
                let raw: Vec<u8> = self.read_buf.drain(..line_len).collect();
                let line = std::str::from_utf8(&raw)
                    .map_err(|e| io::Error::new(ErrorKind::InvalidData, e))?;
                return Ok(Some(ContinuityEnvelope::from_ndjson_line(line)?));
            }

            if self.read_buf.len() >= MAX_IPC_LINE_BYTES {
                self.read_buf.clear();
                return Err(ContinuityIpcError::MessageTooLarge {
                    max: MAX_IPC_LINE_BYTES,
                    actual: MAX_IPC_LINE_BYTES + 1,
                });
            }

            let room = (MAX_IPC_LINE_BYTES - self.read_buf.len()).min(4096);
            let mut chunk = [0u8; 4096];
            match self.stream.read(&mut chunk[..room]) {
                Ok(0) => return Ok(None),
                Ok(n) => self.read_buf.extend_from_slice(&chunk[..n]),
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(ContinuityIpcError::Io(e)),
            }
        }
    }
}

/// Non-blocking CarPlay Continuity IPC client connecting to `cprxd`-bound
/// `/run/cprxd/control.sock` (with opt-in debug-only localhost UDP `:49878`/`:49877`).
pub struct ContinuityIpcBridge {
    sock_path: PathBuf,
    unix_client: Option<NonBlockingUnixClient>,
    last_connect_attempt: Option<Instant>,
    udp_rx: Option<ContinuityUdpEndpoint>,
    udp_cmd_target: Option<SocketAddr>,
}

impl ContinuityIpcBridge {
    pub fn connect_default() -> Self {
        Self::connect_at(
            resolve_cprxd_control_sock_path(),
            debug_udp_enabled(),
            DEFAULT_CARPLAY_EVT_UDP_ADDR,
            DEFAULT_CARPLAY_CMD_UDP_ADDR,
        )
    }

    pub fn connect_at(
        sock_path: impl Into<PathBuf>,
        enable_udp: bool,
        udp_evt_addr: &str,
        udp_cmd_addr: &str,
    ) -> Self {
        let sock_path = sock_path.into();
        let (udp_rx, udp_cmd_target) = if enable_udp {
            let rx = match ContinuityUdpEndpoint::bind(udp_evt_addr) {
                Ok(ep) => {
                    let _ = ep.set_nonblocking(true);
                    Some(ep)
                }
                Err(e) => {
                    gl_warn!("GREENLIGHT_CONTINUITY_UDP_WARN: {e}");
                    None
                }
            };
            (rx, udp_cmd_addr.parse::<SocketAddr>().ok())
        } else {
            (None, None)
        };
        let mut bridge = Self {
            sock_path,
            unix_client: None,
            last_connect_attempt: None,
            udp_rx,
            udp_cmd_target,
        };
        let _ = bridge.try_connect();
        bridge
    }

    #[allow(dead_code)]
    pub fn sock_path(&self) -> &Path {
        &self.sock_path
    }

    #[allow(dead_code)]
    pub fn is_connected(&self) -> bool {
        self.unix_client.is_some()
    }

    #[allow(dead_code)]
    pub fn has_udp_fallback(&self) -> bool {
        self.udp_rx.is_some()
    }

    /// Attempt a single non-blocking symlink-safe `connect()` to `cprxd`'s control socket.
    pub fn try_connect(&mut self) -> bool {
        if self.unix_client.is_some() {
            return true;
        }
        self.last_connect_attempt = Some(Instant::now());

        let Ok(meta) = std::fs::symlink_metadata(&self.sock_path) else {
            return false;
        };
        if meta.file_type().is_symlink() || !meta.file_type().is_socket() {
            return false;
        }

        let Ok(stream) = connect_unix_nonblocking(&self.sock_path) else {
            return false;
        };
        gl_log!(
            "GREENLIGHT_CONTINUITY_CONNECTED: {}",
            self.sock_path.display()
        );
        self.unix_client = Some(NonBlockingUnixClient::new(stream));
        true
    }

    fn maybe_reconnect(&mut self) -> bool {
        if self.unix_client.is_some() {
            return false;
        }
        if self
            .last_connect_attempt
            .is_some_and(|t| t.elapsed() < RECONNECT_INTERVAL)
        {
            return false;
        }
        self.try_connect()
    }

    /// Maintain the non-blocking connection to `cprxd`, flush any buffered outbound bytes,
    /// and drain up to `max_events` inbound [`ContinuityEvent`]s without blocking.
    pub fn poll_events(
        &mut self,
        out: &mut Vec<ContinuityEvent>,
        max_events: usize,
    ) -> ContinuityPollResult {
        let mut result = ContinuityPollResult::default();
        if self.unix_client.is_none() && self.maybe_reconnect() {
            result.connected = true;
        }

        let mut drop_client = false;
        if let Some(ref mut client) = self.unix_client
            && let Err(e) = client.flush_tx()
        {
            gl_warn!("GREENLIGHT_CONTINUITY_FLUSH_ERR: {e}");
            drop_client = true;
        }
        if !drop_client && let Some(ref mut client) = self.unix_client {
            while out.len() < max_events {
                match client.recv() {
                    Ok(Some(env)) => {
                        if let ContinuityMessage::Event(ev) = env.body {
                            out.push(ev);
                        }
                    }
                    Ok(None) => {
                        gl_log!("GREENLIGHT_CONTINUITY_DISCONNECTED");
                        drop_client = true;
                        break;
                    }
                    Err(ContinuityIpcError::Io(ref e)) if e.kind() == ErrorKind::WouldBlock => {
                        break;
                    }
                    Err(e) => {
                        gl_warn!("GREENLIGHT_CONTINUITY_RECV_ERR: {e}");
                        drop_client = true;
                        break;
                    }
                }
            }
        }
        if drop_client {
            self.unix_client = None;
            result.unix_disconnected = true;
        }

        if let Some(ref udp) = self.udp_rx {
            while out.len() < max_events {
                match udp.recv_from() {
                    Ok((env, _peer)) => {
                        if let ContinuityMessage::Event(ev) = env.body {
                            out.push(ev);
                        }
                    }
                    Err(ContinuityIpcError::Io(ref e)) if e.kind() == ErrorKind::WouldBlock => {
                        break;
                    }
                    Err(e) => {
                        gl_warn!("GREENLIGHT_CONTINUITY_UDP_RECV_WARN: {e}");
                        break;
                    }
                }
            }
        }
        result
    }

    /// Send a [`ContinuityCommand`] over the active `cprxd` Unix stream (with framing-safe
    /// non-blocking write buffering), falling back to opt-in debug UDP ONLY if enabled and
    /// no Unix connection is active.
    /// Returns `true` if the active Unix connection dropped due to fatal write error / TX cap.
    pub fn send_command(&mut self, ts_ms: u64, cmd: ContinuityCommand) -> bool {
        let env = ContinuityEnvelope::command(ts_ms, cmd);
        if let Some(ref mut client) = self.unix_client {
            if let Err(e) = client.queue_send(&env) {
                gl_warn!("GREENLIGHT_CONTINUITY_SEND_ERR: {e}");
                self.unix_client = None;
                return true;
            }
            return false;
        }
        if let (Some(udp), Some(target)) = (self.udp_rx.as_ref(), self.udp_cmd_target) {
            let _ = udp.send_to(&env, target);
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_carplay::ContinuityUnixConn;
    use std::os::unix::net::UnixListener;

    #[test]
    fn client_connects_exchanges_fork_b_events_and_detects_disconnect() {
        let dir = std::env::temp_dir().join(format!("gl-cprxd-ctl-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("control.sock");

        let listener = UnixListener::bind(&sock_path).unwrap();
        listener.set_nonblocking(true).unwrap();

        let mut bridge = ContinuityIpcBridge::connect_at(
            &sock_path,
            false,
            DEFAULT_CARPLAY_EVT_UDP_ADDR,
            DEFAULT_CARPLAY_CMD_UDP_ADDR,
        );
        assert!(bridge.is_connected());
        assert!(!bridge.has_udp_fallback());

        let (peer_stream, _) = listener.accept().unwrap();
        peer_stream
            .set_read_timeout(Some(Duration::from_millis(250)))
            .unwrap();
        let mut server = ContinuityUnixConn::new(peer_stream);

        // Server pushes Hello + RadioPriority { wifi_priority: true }
        server
            .send(&ContinuityEnvelope::event(
                100,
                ContinuityEvent::Hello {
                    rx_version: "cprxd-0.1.0".into(),
                    capabilities: vec!["radio_priority".into(), "pairing_control".into()],
                },
            ))
            .unwrap();
        server
            .send(&ContinuityEnvelope::event(
                101,
                ContinuityEvent::RadioPriority {
                    wifi_priority: true,
                },
            ))
            .unwrap();

        let mut events = Vec::new();
        let poll = bridge.poll_events(&mut events, 16);
        assert!(!poll.unix_disconnected);
        assert_eq!(events.len(), 2);
        assert!(matches!(events[0], ContinuityEvent::Hello { .. }));
        assert_eq!(
            events[1],
            ContinuityEvent::RadioPriority {
                wifi_priority: true
            }
        );

        // Client sends SetPairingMode + ForgetDevice + ClearPairings
        assert!(!bridge.send_command(200, ContinuityCommand::SetPairingMode { active: true }));
        assert!(!bridge.send_command(
            201,
            ContinuityCommand::ForgetDevice {
                bt_mac: Some("02:00:00:00:00:01".into()),
                controller_id: None,
            }
        ));
        assert!(!bridge.send_command(202, ContinuityCommand::ClearPairings));

        let c1 = server.recv().unwrap().unwrap();
        assert_eq!(
            c1.body,
            ContinuityMessage::Command(ContinuityCommand::SetPairingMode { active: true })
        );
        let c2 = server.recv().unwrap().unwrap();
        assert_eq!(
            c2.body,
            ContinuityMessage::Command(ContinuityCommand::ForgetDevice {
                bt_mac: Some("02:00:00:00:00:01".into()),
                controller_id: None,
            })
        );
        let c3 = server.recv().unwrap().unwrap();
        assert_eq!(
            c3.body,
            ContinuityMessage::Command(ContinuityCommand::ClearPairings)
        );

        // Server drops -> client detects clean disconnect
        drop(server);
        events.clear();
        let poll2 = bridge.poll_events(&mut events, 16);
        assert!(poll2.unix_disconnected);
        assert!(!bridge.is_connected());

        // Reconnect succeeds once socket is ready
        assert!(bridge.try_connect());
        assert!(bridge.is_connected());

        let _ = std::fs::remove_dir_all(&dir);
    }
}
