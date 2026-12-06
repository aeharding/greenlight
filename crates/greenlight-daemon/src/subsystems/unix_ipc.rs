//! Non-blocking CarPlay Continuity Unix NDJSON + localhost UDP IPC transport (P0-2).

use greenlight_carplay::ipc::MAX_IPC_LINE_BYTES;
use greenlight_carplay::{
    ContinuityCommand, ContinuityEnvelope, ContinuityEvent, ContinuityIpcError, ContinuityMessage,
    ContinuityUdpEndpoint, DEFAULT_CARPLAY_CMD_UDP_ADDR, DEFAULT_CARPLAY_EVT_UDP_ADDR,
    DEFAULT_CONTINUITY_SOCKET_PATH,
};
use std::collections::VecDeque;
use std::io::{self, ErrorKind, Read, Write};
use std::net::SocketAddr;
use std::os::unix::fs::PermissionsExt;
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::Path;

/// Bounded non-blocking outbound Unix socket write buffer cap (64 KiB, P0-2).
pub const MAX_CONTINUITY_TX_BYTES: usize = 64 * 1024;

/// Outcome flags from [`ContinuityIpcBridge::poll_events`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ContinuityPollResult {
    pub accepted: bool,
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

/// Non-blocking CarPlay Continuity IPC bridge (`/run/greenlight/carplay-continuity.sock`
/// primary Unix NDJSON stream + localhost UDP `127.0.0.1:49878`/`49877` fallback ONLY when
/// no Unix client is connected, eliminating dual-transport command duplication per P0-2).
pub struct ContinuityIpcBridge {
    unix_server: Option<UnixListener>,
    unix_client: Option<NonBlockingUnixClient>,
    udp_rx: Option<ContinuityUdpEndpoint>,
    udp_cmd_target: Option<SocketAddr>,
}

impl ContinuityIpcBridge {
    pub fn bind_default() -> Self {
        Self::bind_at(
            Path::new(DEFAULT_CONTINUITY_SOCKET_PATH),
            true,
            DEFAULT_CARPLAY_EVT_UDP_ADDR,
            DEFAULT_CARPLAY_CMD_UDP_ADDR,
        )
    }

    pub fn bind_at(
        sock_path: &Path,
        restrict_parent_dir: bool,
        udp_evt_addr: &str,
        udp_cmd_addr: &str,
    ) -> Self {
        if let Some(parent) = sock_path.parent() {
            let _ = std::fs::create_dir_all(parent);
            if restrict_parent_dir {
                let _ = std::fs::set_permissions(parent, std::fs::Permissions::from_mode(0o700));
            }
        }
        if sock_path.exists() {
            let _ = std::fs::remove_file(sock_path);
        }
        let unix_server = match UnixListener::bind(sock_path) {
            Ok(srv) => {
                let _ = std::fs::set_permissions(sock_path, std::fs::Permissions::from_mode(0o600));
                let _ = srv.set_nonblocking(true);
                println!("GREENLIGHT_CONTINUITY_IPC_READY: {}", sock_path.display());
                Some(srv)
            }
            Err(e) => {
                eprintln!("GREENLIGHT_CONTINUITY_UNIX_WARN: {e}");
                None
            }
        };
        let udp_rx = match ContinuityUdpEndpoint::bind(udp_evt_addr) {
            Ok(ep) => {
                let _ = ep.set_nonblocking(true);
                Some(ep)
            }
            Err(e) => {
                eprintln!("GREENLIGHT_CONTINUITY_UDP_WARN: {e}");
                None
            }
        };
        let udp_cmd_target = udp_cmd_addr.parse::<SocketAddr>().ok();
        Self {
            unix_server,
            unix_client: None,
            udp_rx,
            udp_cmd_target,
        }
    }

    #[cfg(test)]
    pub fn has_unix_client(&self) -> bool {
        self.unix_client.is_some()
    }

    #[cfg(test)]
    pub fn pending_tx_bytes(&self) -> usize {
        self.unix_client
            .as_ref()
            .map(|c| c.write_buf.len())
            .unwrap_or(0)
    }

    /// Accept any new `greenlight-carplay-rx` Unix connection, flush any buffered outbound
    /// bytes, and drain up to `max_events` inbound [`ContinuityEvent`]s without blocking.
    pub fn poll_events(
        &mut self,
        out: &mut Vec<ContinuityEvent>,
        max_events: usize,
    ) -> ContinuityPollResult {
        let mut result = ContinuityPollResult::default();
        if let Some(ref srv) = self.unix_server {
            match srv.accept() {
                Ok((stream, _)) => {
                    let _ = stream.set_nonblocking(true);
                    println!("GREENLIGHT_CONTINUITY_CLIENT_CONNECTED");
                    self.unix_client = Some(NonBlockingUnixClient::new(stream));
                    result.accepted = true;
                }
                Err(ref e) if e.kind() == ErrorKind::WouldBlock => {}
                Err(e) => eprintln!("GREENLIGHT_CONTINUITY_ACCEPT_WARN: {e}"),
            }
        }

        let mut drop_client = false;
        if let Some(ref mut client) = self.unix_client
            && let Err(e) = client.flush_tx()
        {
            eprintln!("GREENLIGHT_CONTINUITY_FLUSH_ERR: {e}");
            drop_client = true;
        }
        if !drop_client
            && let Some(ref mut client) = self.unix_client
        {
            while out.len() < max_events {
                match client.recv() {
                    Ok(Some(env)) => {
                        if let ContinuityMessage::Event(ev) = env.body {
                            out.push(ev);
                        }
                    }
                    Ok(None) => {
                        println!("GREENLIGHT_CONTINUITY_CLIENT_DISCONNECTED");
                        drop_client = true;
                        break;
                    }
                    Err(ContinuityIpcError::Io(ref e)) if e.kind() == ErrorKind::WouldBlock => {
                        break;
                    }
                    Err(e) => {
                        eprintln!("GREENLIGHT_CONTINUITY_RECV_ERR: {e}");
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
                        eprintln!("GREENLIGHT_CONTINUITY_UDP_RECV_WARN: {e}");
                        break;
                    }
                }
            }
        }
        result
    }

    /// Send a [`ContinuityCommand`] over the active Unix client (with framing-safe non-blocking
    /// write buffering), falling back to UDP `127.0.0.1:49877` ONLY when no Unix client is
    /// connected (eliminates dual-transport duplication per P0-2).
    /// Returns `true` if the Unix client was dropped due to fatal write error / TX cap overflow.
    pub fn send_command(&mut self, ts_ms: u64, cmd: ContinuityCommand) -> bool {
        let env = ContinuityEnvelope::command(ts_ms, cmd);
        if let Some(ref mut client) = self.unix_client {
            if let Err(e) = client.queue_send(&env) {
                eprintln!("GREENLIGHT_CONTINUITY_SEND_ERR: {e}");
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
