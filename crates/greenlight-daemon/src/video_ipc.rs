// SPDX-License-Identifier: GPL-3.0-or-later
//! Zero-copy Unix `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF Video IPC Client for `mzd-kit` v1.
//!
//! Under Fork A (`PROTOCOL_V1.md` §7.1, Wayland/PipeWire polarity), Layer-1 producers
//! (`mzd-vpu` CODA960 and `mzd-cam` IPU2 IC `RG16`) bind and own `/run/mzd/video.sock` and
//! `/run/mzd/camera.sock` (`0660`). `greenlightd` connects strictly as a non-blocking client
//! (zero Guest socket binding in `/run/mzd/`), receives `REGISTER_BUFFERS` / `REGISTER_BUFFERS_V2`
//! with `SCM_RIGHTS` DMABUF FDs, streams `PRESENT` / `STOP` frames, and sends `RELEASE` strictly
//! after VSYNC flips away from each buffer.
//!
//! Socket path resolution:
//! - Video (`mzd-vpu`): `$MZD_VPU_VIDEO_SOCK` -> `$MZD_RUN_DIR/video.sock`
//! - Camera (`mzd-cam`): `$MZD_CAM_SOCK` -> `$MZD_RUN_DIR/camera.sock`

use mzd_protocol::dmabuf::{
    DMABUF_CMD_PRESENT, DMABUF_CMD_REGISTER_V1, DMABUF_CMD_REGISTER_V2, DMABUF_CMD_STOP,
    DmabufPresent, DmabufRegV1, DmabufRegV2, DmabufRelease, MAX_DMABUF_FDS,
    PRESENT_FLAG_CAM_SIGNAL, PRESENT_FLAG_RIGHT_EDGE_LUMA,
};
use std::fs;
use std::os::unix::fs::FileTypeExt;
use std::os::unix::io::RawFd;
use std::path::{Path, PathBuf};
use std::ptr;
use std::time::{Duration, Instant};

const RECONNECT_INTERVAL: Duration = Duration::from_millis(150);
const LEGACY_PRESENT_MSG_LEN: usize = 16;

/// Properly aligned ancillary control message buffer for `CMSG_FIRSTHDR`/`CMSG_NXTHDR`
/// (prevents unaligned `cmsghdr` dereference UB on 32-bit ARMv7 Cortex-A9).
#[repr(C)]
union AlignedCmsgBuf {
    buf: [u8; 256],
    _align: libc::cmsghdr,
}

/// Resolve the L1-bound CODA960 CarPlay DMABUF socket path (`/run/mzd/video.sock`).
pub fn resolve_video_sock_path() -> PathBuf {
    if let Some(p) = std::env::var_os("MZD_VPU_VIDEO_SOCK").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    mzd_protocol::default_video_sock_path()
}

/// Resolve the L1-bound IPU2 IC Reverse Camera DMABUF socket path (`/run/mzd/camera.sock`).
pub fn resolve_camera_sock_path() -> PathBuf {
    if let Some(p) = std::env::var_os("MZD_CAM_SOCK").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    mzd_protocol::default_camera_sock_path()
}

pub enum VideoEvent {
    Registered {
        info: DmabufRegV2,
        fds: Vec<RawFd>,
    },
    Present {
        buf_idx: u32,
        right_edge_luma: Option<u8>,
    },
    Stopped,
}

#[derive(Debug)]
pub enum VideoIpcEvent {
    Registered {
        info: DmabufRegV2,
        fds: Vec<RawFd>,
    },
    Present {
        buf_idx: u32,
        #[allow(dead_code)]
        seq: u32,
        #[allow(dead_code)]
        fps_x10: u32,
        right_edge_luma: Option<u8>,
        camera_signal_state: Option<u8>,
    },
    Stopped,
}

/// Non-blocking `AF_UNIX` `SOCK_SEQPACKET` DMABUF client connecting to L1-bound
/// `/run/mzd/video.sock` (`mzd-vpu`) or `/run/mzd/camera.sock` (`mzd-cam`).
///
/// Zero `Instant::now() - Duration` subtractions (cold-boot safe); fail-closed against symlinks.
pub struct VideoIpcClient {
    sock_path: PathBuf,
    fd: Option<RawFd>,
    last_connect_attempt: Option<Instant>,
}

impl VideoIpcClient {
    pub fn new(sock_path: impl Into<PathBuf>) -> Self {
        let mut client = Self {
            sock_path: sock_path.into(),
            fd: None,
            last_connect_attempt: None,
        };
        let _ = client.try_connect();
        client
    }

    #[allow(dead_code)]
    pub fn sock_path(&self) -> &Path {
        &self.sock_path
    }

    pub fn is_connected(&self) -> bool {
        self.fd.is_some()
    }

    /// 150 ms-paced non-blocking reconnect whenever the L1 producer starts or restarts.
    pub fn maybe_reconnect(&mut self) -> bool {
        if self.fd.is_some() {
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

    /// Attempt a single non-blocking `connect()` to the L1-bound `SOCK_SEQPACKET` listener.
    pub fn try_connect(&mut self) -> bool {
        if self.fd.is_some() {
            return true;
        }
        self.last_connect_attempt = Some(Instant::now());

        // Symlink-safe fail-closed check: only connect to an actual Unix socket, never symlinks.
        let Ok(meta) = fs::symlink_metadata(&self.sock_path) else {
            return false;
        };
        if meta.file_type().is_symlink() || !meta.file_type().is_socket() {
            return false;
        }

        let bytes = self.sock_path.as_os_str().as_encoded_bytes();
        let mut addr: libc::sockaddr_un = unsafe { std::mem::zeroed() };
        addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        if bytes.is_empty() || bytes.len() >= addr.sun_path.len() {
            return false;
        }
        for (dst, &b) in addr.sun_path.iter_mut().zip(bytes.iter()) {
            *dst = b as libc::c_char;
        }

        let fd = unsafe {
            libc::socket(
                libc::AF_UNIX,
                libc::SOCK_SEQPACKET | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                0,
            )
        };
        if fd < 0 {
            return false;
        }

        let rc = unsafe {
            libc::connect(
                fd,
                &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            unsafe { libc::close(fd) };
            return false;
        }

        self.fd = Some(fd);
        gl_log!(
            "GREENLIGHT_VIDEO_IPC_CONNECTED: path={} fd={fd}",
            self.sock_path.display()
        );
        true
    }

    /// Non-blocking poll for the next DMABUF IPC event (`v1` & `v2` with `MSG_CMSG_CLOEXEC`).
    pub fn try_recv_v2(&mut self) -> Option<VideoIpcEvent> {
        let fd = self.fd?;
        let mut payload = [0u8; 64];
        let mut iov = libc::iovec {
            iov_base: payload.as_mut_ptr() as *mut libc::c_void,
            iov_len: payload.len(),
        };
        let mut cbuf = AlignedCmsgBuf { buf: [0u8; 256] };
        let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = unsafe { cbuf.buf.as_mut_ptr() } as *mut libc::c_void;
        msg.msg_controllen = std::mem::size_of::<AlignedCmsgBuf>() as _;

        let n = unsafe { libc::recvmsg(fd, &mut msg, libc::MSG_DONTWAIT | libc::MSG_CMSG_CLOEXEC) };
        if n < 0 {
            let err = std::io::Error::last_os_error().raw_os_error();
            if err == Some(libc::EAGAIN)
                || err == Some(libc::EWOULDBLOCK)
                || err == Some(libc::EINTR)
            {
                return None;
            }
            self.disconnect();
            return Some(VideoIpcEvent::Stopped);
        }
        if n == 0 {
            self.disconnect();
            return Some(VideoIpcEvent::Stopped);
        }

        let mut received_fds = Vec::new();
        unsafe {
            let mut cmsg = libc::CMSG_FIRSTHDR(&msg);
            while !cmsg.is_null() {
                if (*cmsg).cmsg_level == libc::SOL_SOCKET && (*cmsg).cmsg_type == libc::SCM_RIGHTS {
                    let data_len =
                        ((*cmsg).cmsg_len as usize).saturating_sub(libc::CMSG_LEN(0) as usize);
                    let fd_count = data_len / std::mem::size_of::<RawFd>();
                    let data_ptr = libc::CMSG_DATA(cmsg) as *const RawFd;
                    for i in 0..fd_count {
                        let rfd = ptr::read_unaligned(data_ptr.add(i));
                        if rfd >= 0 {
                            received_fds.push(rfd);
                        }
                    }
                }
                cmsg = libc::CMSG_NXTHDR(&msg, cmsg);
            }
        }

        // Fail closed on truncated payload or control ancillary data (closing any partial FDs).
        if (msg.msg_flags & (libc::MSG_CTRUNC | libc::MSG_TRUNC)) != 0 {
            close_fds(&received_fds);
            return None;
        }

        let n = n as usize;
        if n < 4 {
            close_fds(&received_fds);
            return None;
        }
        let cmd = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
        match cmd {
            DMABUF_CMD_REGISTER_V1 if n >= std::mem::size_of::<DmabufRegV1>() => {
                let info: DmabufRegV1 =
                    unsafe { ptr::read_unaligned(payload.as_ptr() as *const DmabufRegV1) };
                let expected = (info.count as usize).min(MAX_DMABUF_FDS);
                if received_fds.len() < expected || expected == 0 {
                    close_fds(&received_fds);
                    return None;
                }
                if received_fds.len() > expected {
                    close_fds(&received_fds[expected..]);
                    received_fds.truncate(expected);
                }
                Some(VideoIpcEvent::Registered {
                    info: DmabufRegV2::from_v1(info),
                    fds: received_fds,
                })
            }
            DMABUF_CMD_REGISTER_V2 if n >= std::mem::size_of::<DmabufRegV2>() => {
                let info: DmabufRegV2 =
                    unsafe { ptr::read_unaligned(payload.as_ptr() as *const DmabufRegV2) };
                let expected = (info.count as usize).min(MAX_DMABUF_FDS);
                if received_fds.len() < expected || expected == 0 {
                    close_fds(&received_fds);
                    return None;
                }
                if received_fds.len() > expected {
                    close_fds(&received_fds[expected..]);
                    received_fds.truncate(expected);
                }
                Some(VideoIpcEvent::Registered {
                    info,
                    fds: received_fds,
                })
            }
            DMABUF_CMD_PRESENT if n >= LEGACY_PRESENT_MSG_LEN => {
                close_fds(&received_fds);
                let mut pm = DmabufPresent::default();
                let copy_len = n.min(std::mem::size_of::<DmabufPresent>());
                unsafe {
                    ptr::copy_nonoverlapping(
                        payload.as_ptr(),
                        (&mut pm as *mut DmabufPresent) as *mut u8,
                        copy_len,
                    );
                }
                let has_meta = copy_len >= std::mem::size_of::<DmabufPresent>();
                let right_edge_luma =
                    if has_meta && (pm.meta_word & PRESENT_FLAG_RIGHT_EDGE_LUMA) != 0 {
                        Some((pm.meta_word & 0xff) as u8)
                    } else {
                        None
                    };
                let camera_signal_state =
                    if has_meta && (pm.meta_word & PRESENT_FLAG_CAM_SIGNAL) != 0 {
                        Some((pm.meta_word & 0xff) as u8)
                    } else {
                        None
                    };
                Some(VideoIpcEvent::Present {
                    buf_idx: pm.buf_idx,
                    seq: pm.seq,
                    fps_x10: pm.fps_x10,
                    right_edge_luma,
                    camera_signal_state,
                })
            }
            DMABUF_CMD_STOP => {
                close_fds(&received_fds);
                Some(VideoIpcEvent::Stopped)
            }
            _ => {
                close_fds(&received_fds);
                None
            }
        }
    }

    pub fn try_recv(&mut self) -> Option<VideoEvent> {
        match self.try_recv_v2()? {
            VideoIpcEvent::Registered { info, fds } => Some(VideoEvent::Registered { info, fds }),
            VideoIpcEvent::Present {
                buf_idx,
                right_edge_luma,
                ..
            } => Some(VideoEvent::Present {
                buf_idx,
                right_edge_luma,
            }),
            VideoIpcEvent::Stopped => Some(VideoEvent::Stopped),
        }
    }

    /// Return a buffer index back to the L1 producer (`mzd-vpu` or `mzd-cam`) strictly after VSYNC.
    pub fn send_release(&self, buf_idx: u32) {
        let Some(fd) = self.fd else {
            return;
        };
        let msg = DmabufRelease::new(buf_idx);
        let _ = unsafe {
            libc::send(
                fd,
                &msg as *const DmabufRelease as *const libc::c_void,
                std::mem::size_of::<DmabufRelease>(),
                libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL,
            )
        };
    }

    pub fn disconnect(&mut self) {
        if let Some(old) = self.fd.take() {
            unsafe { libc::close(old) };
            gl_log!(
                "GREENLIGHT_VIDEO_IPC_DISCONNECTED: path={}",
                self.sock_path.display()
            );
        }
    }
}

impl Drop for VideoIpcClient {
    fn drop(&mut self) {
        self.disconnect();
    }
}

fn close_fds(fds: &[RawFd]) {
    for &fd in fds {
        if fd >= 0 {
            unsafe { libc::close(fd) };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mzd_protocol::dmabuf::{DMABUF_CMD_RELEASE, FOURCC_RG16};
    use std::os::unix::io::AsRawFd;

    fn tmp_sock(tag: &str) -> PathBuf {
        let ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        PathBuf::from(format!(
            "/tmp/gl-vid-cli-{tag}-{}-{}.sock",
            std::process::id(),
            ns % 1_000_000
        ))
    }

    fn bind_mock_l1_seqpacket(path: &Path) -> RawFd {
        let _ = fs::remove_file(path);
        let fd = unsafe {
            libc::socket(
                libc::AF_UNIX,
                libc::SOCK_SEQPACKET | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                0,
            )
        };
        assert!(fd >= 0);
        let mut addr: libc::sockaddr_un = unsafe { std::mem::zeroed() };
        addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        for (dst, &b) in addr
            .sun_path
            .iter_mut()
            .zip(path.as_os_str().as_encoded_bytes().iter())
        {
            *dst = b as libc::c_char;
        }
        let rc = unsafe {
            libc::bind(
                fd,
                &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
            )
        };
        assert_eq!(rc, 0);
        assert_eq!(unsafe { libc::listen(fd, 4) }, 0);
        fd
    }

    #[test]
    fn video_ipc_client_connects_to_l1_server_handles_register_v2_present_release_stop_and_rejects_symlink()
     {
        let sock = tmp_sock("l1");
        let l1_listen = bind_mock_l1_seqpacket(&sock);

        // Guest connects as client (never binds or unlinks L1 socket!).
        let mut client = VideoIpcClient::new(&sock);
        assert!(client.is_connected());

        let prod_fd = unsafe {
            libc::accept4(
                l1_listen,
                ptr::null_mut(),
                ptr::null_mut(),
                libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
            )
        };
        assert!(prod_fd >= 0);

        // L1 sends REGISTER_BUFFERS_V2 with 1 DMABUF fd + 1 excess fd (client closes excess).
        let f1 = fs::File::open("/dev/null").unwrap();
        let f2 = fs::File::open("/dev/null").unwrap();
        let reg = DmabufRegV2 {
            cmd: DMABUF_CMD_REGISTER_V2,
            count: 1,
            width: 800,
            height: 480,
            y_stride: 1600,
            u_offset: 0,
            v_offset: 0,
            uv_stride: 0,
            buf_size: 800 * 480 * 2,
            fourcc: FOURCC_RG16,
        };
        let mut iov = libc::iovec {
            iov_base: &reg as *const DmabufRegV2 as *mut libc::c_void,
            iov_len: std::mem::size_of::<DmabufRegV2>(),
        };
        let fds_to_send: [RawFd; 2] = [f1.as_raw_fd(), f2.as_raw_fd()];
        let mut cbuf = AlignedCmsgBuf { buf: [0u8; 256] };
        let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = unsafe { cbuf.buf.as_mut_ptr() } as *mut libc::c_void;
        msg.msg_controllen =
            unsafe { libc::CMSG_SPACE(std::mem::size_of_val(&fds_to_send) as _) } as _;
        unsafe {
            let cmsg = libc::CMSG_FIRSTHDR(&msg);
            (*cmsg).cmsg_level = libc::SOL_SOCKET;
            (*cmsg).cmsg_type = libc::SCM_RIGHTS;
            (*cmsg).cmsg_len = libc::CMSG_LEN(std::mem::size_of_val(&fds_to_send) as _) as _;
            ptr::copy_nonoverlapping(
                fds_to_send.as_ptr() as *const u8,
                libc::CMSG_DATA(cmsg),
                std::mem::size_of_val(&fds_to_send),
            );
            assert!(libc::sendmsg(prod_fd, &msg, 0) > 0);
        }

        match client.try_recv_v2().expect("REGISTER_BUFFERS_V2") {
            VideoIpcEvent::Registered { info, fds } => {
                assert_eq!(info.fourcc, FOURCC_RG16);
                assert_eq!(fds.len(), 1);
                close_fds(&fds);
            }
            other => panic!("unexpected event: {other:?}"),
        }

        // PRESENT with camera signal locked (0x200 | 2)
        let pm = DmabufPresent {
            cmd: DMABUF_CMD_PRESENT,
            buf_idx: 0,
            seq: 7,
            fps_x10: 599,
            meta_word: PRESENT_FLAG_CAM_SIGNAL | 2,
        };
        unsafe {
            assert!(
                libc::send(
                    prod_fd,
                    &pm as *const DmabufPresent as *const libc::c_void,
                    std::mem::size_of::<DmabufPresent>(),
                    0
                ) > 0
            );
        }
        match client.try_recv_v2().expect("PRESENT") {
            VideoIpcEvent::Present {
                buf_idx,
                camera_signal_state,
                ..
            } => {
                assert_eq!(buf_idx, 0);
                assert_eq!(camera_signal_state, Some(2));
            }
            other => panic!("unexpected event: {other:?}"),
        }

        // RELEASE client -> L1 producer
        client.send_release(0);
        let mut rel = DmabufRelease::default();
        let rn = unsafe {
            libc::recv(
                prod_fd,
                &mut rel as *mut DmabufRelease as *mut libc::c_void,
                std::mem::size_of::<DmabufRelease>(),
                libc::MSG_DONTWAIT,
            )
        };
        assert_eq!(rn as usize, std::mem::size_of::<DmabufRelease>());
        assert_eq!(rel.cmd, DMABUF_CMD_RELEASE);
        assert_eq!(rel.buf_idx, 0);

        // STOP
        let stop = DMABUF_CMD_STOP;
        unsafe {
            assert!(libc::send(prod_fd, &stop as *const u32 as *const libc::c_void, 4, 0) > 0);
        }
        assert!(matches!(client.try_recv_v2(), Some(VideoIpcEvent::Stopped)));
        unsafe {
            libc::close(prod_fd);
            libc::close(l1_listen);
        }
        drop(client);
        // Dropping client MUST NEVER unlink the L1-owned socket!
        assert!(sock.exists());
        let _ = fs::remove_file(&sock);

        // Symlink refusal check
        let real_sock = tmp_sock("real");
        let l1_real = bind_mock_l1_seqpacket(&real_sock);
        let link = tmp_sock("link");
        let _ = fs::remove_file(&link);
        std::os::unix::fs::symlink(&real_sock, &link).unwrap();
        let bad_client = VideoIpcClient::new(&link);
        assert!(!bad_client.is_connected());
        unsafe { libc::close(l1_real) };
        let _ = fs::remove_file(&link);
        let _ = fs::remove_file(&real_sock);
    }
}
