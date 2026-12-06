//! Mazda Gen-1 Wireless Android Auto TCP `:5277` Socket Tuning & TLS Clock Gate.
//!
//! Captures live-verified embedded Wi-Fi / TCP invariants:
//! - `TCP_NODELAY = 1` (zero Nagle batching on Touch/Commander input & Video ACKs)
//! - `SO_RCVBUF = 256 KiB` (absorbs 60 fps H.264 IDR bursts without TCP zero-window stalls)
//! - One-shot `TCP_QUICKACK` flush (`1` then `0`) after positive `recv()`: flushes trailing
//!   40 ms delayed ACKs without disabling `pingpong=1` (1:2 ACK decimation) on multi-segment
//!   video frames over half-duplex Wi-Fi!
//! - Wall-clock sanity gate (`>= 2020-01-01`) before starting AAP TLS so head units booting
//!   at `1970-01-01` (prior to NTP/GPS/VIP time sync) surface a clear actionable error instead
//!   of an opaque phone certificate rejection.

use std::io;
use std::net::TcpStream;
use std::time::{SystemTime, UNIX_EPOCH};

/// Minimum sane Unix timestamp (`2020-01-01T00:00:00Z`) required for AAP mTLS cert validation.
pub const MIN_TLS_UNIX_SECS: u64 = 1_577_836_800;
/// Recommended TCP receive buffer for 60 fps H.264 Wireless AA (`256 KiB`).
pub const AAP_TCP_RCVBUF_BYTES: usize = 256 * 1024;

/// Verify that wall-clock time is past `2020-01-01` before starting AAP TLS.
pub fn is_tls_clock_valid(unix_secs: u64) -> bool {
    unix_secs >= MIN_TLS_UNIX_SECS
}

/// Check the local system wall clock for AAP TLS certificate validity.
pub fn check_system_clock_for_tls() -> Result<u64, String> {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    if is_tls_clock_valid(secs) {
        Ok(secs)
    } else {
        Err(format!(
            "system clock ({secs}s since epoch) is pre-2020; sync NTP/RTC before AAP TLS"
        ))
    }
}

/// Apply Mazda Gen-1 low-latency TCP options (`TCP_NODELAY=1`, `SO_RCVBUF=256 KiB`).
///
/// Daemon callers integrating a live TCP `:5277` socket should also set non-blocking mode
/// (`set_nonblocking(true)`) or explicit read/write timeouts and suppress `SIGPIPE`
/// (`MSG_NOSIGNAL` / `SIG_IGN`) so abrupt peer Wi-Fi drops never stall or kill `greenlightd`.
pub fn configure_aap_tcp_stream(stream: &TcpStream) -> io::Result<()> {
    stream.set_nodelay(true)?;
    #[cfg(target_os = "linux")]
    {
        use std::os::unix::io::AsRawFd;
        let sz: libc::c_int = AAP_TCP_RCVBUF_BYTES as libc::c_int;
        let rc = unsafe {
            libc::setsockopt(
                stream.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_RCVBUF,
                &sz as *const _ as *const libc::c_void,
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

/// Perform a one-shot `TCP_QUICKACK` flush (`1` followed immediately by `0`) on Linux
/// after positive `recv()` calls to eliminate 40 ms delayed-ACK HOL stalls while
/// preserving 1:2 ACK decimation (`pingpong=1`) during multi-segment H.264 video bursts.
pub fn flush_tcp_quickack_oneshot(stream: &TcpStream) {
    #[cfg(target_os = "linux")]
    unsafe {
        use std::os::unix::io::AsRawFd;
        let fd = stream.as_raw_fd();
        let one: libc::c_int = 1;
        let zero: libc::c_int = 0;
        let _ = libc::setsockopt(
            fd,
            libc::IPPROTO_TCP,
            libc::TCP_QUICKACK,
            &one as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
        let _ = libc::setsockopt(
            fd,
            libc::IPPROTO_TCP,
            libc::TCP_QUICKACK,
            &zero as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
    }
    #[cfg(not(target_os = "linux"))]
    let _ = stream;
}
