// SPDX-License-Identifier: GPL-3.0-or-later
//! Zero-copy Unix `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF Client (`PROTOCOL_V1.md` §7).
//!
//! Connects as a Layer-2 Guest client to Layer-1 media servers bound by `mzd-kit`:
//! - `/run/mzd/video.sock` (`mzd-vpu` CODA960 H.264 decoder, `'NV12'`/`'YU12'`)
//! - `/run/mzd/camera.sock` (`mzd-cam` IPU2 IC / VDIC 60p rear camera, `'RG16'`)
//!
//! Automatic 150 ms non-blocking reconnect allows crash-proof Guest restarts without
//! tearing down CODA960 pre-warm or ADV7182 camera lock. Zero `Instant - Duration` calls.

use std::os::unix::io::RawFd;
use std::path::PathBuf;
use std::ptr;
use std::time::{Duration, Instant};

pub const MAX_VIDEO_DMABUFS: usize = 16;
const RECONNECT_INTERVAL: Duration = Duration::from_millis(150);

const CMD_REGISTER_BUFFERS: u32 = 1;
const CMD_PRESENT: u32 = 2;
const CMD_STOP: u32 = 3;
const CMD_REGISTER_BUFFERS_V2: u32 = 4;
const CMD_RELEASE: u32 = 10;

const DRM_FOURCC_NV12: u32 = 0x3231_564e;
const DRM_FOURCC_YU12: u32 = 0x3231_5559;

/// `PresentMsg.right_edge_luma` flag bit indicating `low 8 bits = right-edge Y luma`.
pub const PRESENT_FLAG_RIGHT_EDGE_LUMA: u32 = 0x100;
/// `PresentMsg.right_edge_luma` flag bit indicating `low 8 bits = camera signal state (0..=2)`.
pub const PRESENT_FLAG_CAM_SIGNAL_STATE: u32 = 0x200;

/// Resolve `/run/mzd/video.sock` (honoring `MZD_VPU_VIDEO_SOCK`, `GL_VPU_VIDEO_SOCK`, `$MZD_RUN_DIR`).
pub fn resolve_video_sock_path() -> PathBuf {
    for key in ["MZD_VPU_VIDEO_SOCK", "GL_VPU_VIDEO_SOCK"] {
        if let Some(v) = std::env::var_os(key).filter(|v| !v.is_empty()) {
            return PathBuf::from(v);
        }
    }
    mzd_protocol::default_video_sock_path()
}

/// Resolve `/run/mzd/camera.sock` (honoring `MZD_CAM_SOCK`, `$MZD_RUN_DIR`).
pub fn resolve_camera_sock_path() -> PathBuf {
    if let Some(v) = std::env::var_os("MZD_CAM_SOCK").filter(|v| !v.is_empty()) {
        return PathBuf::from(v);
    }
    mzd_protocol::default_camera_sock_path()
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct RegisterBuffersMsg {
    pub cmd: u32,
    pub count: u32,
    pub width: u32,
    pub height: u32,
    pub y_stride: u32,
    pub u_offset: u32,
    pub v_offset: u32,
    pub uv_stride: u32,
    pub buf_size: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct RegisterBuffersV2Msg {
    pub cmd: u32,
    pub count: u32,
    pub width: u32,
    pub height: u32,
    pub y_stride: u32,
    pub u_offset: u32,
    pub v_offset: u32,
    pub uv_stride: u32,
    pub buf_size: u32,
    pub fourcc: u32,
}

impl RegisterBuffersV2Msg {
    pub fn from_v1(info: RegisterBuffersMsg) -> Self {
        let inferred_fourcc = if info.v_offset == 0 {
            DRM_FOURCC_NV12
        } else {
            DRM_FOURCC_YU12
        };
        Self {
            cmd: info.cmd,
            count: info.count,
            width: info.width,
            height: info.height,
            y_stride: info.y_stride,
            u_offset: info.u_offset,
            v_offset: info.v_offset,
            uv_stride: info.uv_stride,
            buf_size: info.buf_size,
            fourcc: inferred_fourcc,
        }
    }

    pub fn to_v1(self) -> RegisterBuffersMsg {
        RegisterBuffersMsg {
            cmd: self.cmd,
            count: self.count,
            width: self.width,
            height: self.height,
            y_stride: self.y_stride,
            u_offset: self.u_offset,
            v_offset: self.v_offset,
            uv_stride: self.uv_stride,
            buf_size: self.buf_size,
        }
    }
}

const LEGACY_PRESENT_MSG_LEN: usize = 16;

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct PresentMsg {
    pub cmd: u32,
    pub buf_idx: u32,
    pub seq: u32,
    pub fps_x10: u32,
    pub right_edge_luma: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ReleaseMsg {
    cmd: u32,
    buf_idx: u32,
}

pub enum VideoEvent {
    Registered {
        info: RegisterBuffersMsg,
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
        info: RegisterBuffersV2Msg,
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

/// Non-blocking Layer-2 `SOCK_SEQPACKET` client connecting to `mzd-vpu` or `mzd-cam`.
pub struct VideoIpcClient {
    sock_path: String,
    fd: Option<RawFd>,
    last_attempt: Option<Instant>,
}

impl VideoIpcClient {
    pub fn new(path: impl Into<String>) -> Self {
        let mut client = Self {
            sock_path: path.into(),
            fd: None,
            last_attempt: None,
        };
        client.poll_connect();
        client
    }

    pub fn is_connected(&self) -> bool {
        self.fd.is_some()
    }

    #[allow(dead_code)]
    pub fn raw_fd(&self) -> Option<RawFd> {
        self.fd
    }

    /// Attempt non-blocking connect to Layer-1 producer every `150 ms` while disconnected.
    pub fn poll_connect(&mut self) -> bool {
        if self.fd.is_some() {
            return true;
        }
        if self
            .last_attempt
            .is_some_and(|t| t.elapsed() < RECONNECT_INTERVAL)
        {
            return false;
        }
        self.last_attempt = Some(Instant::now());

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
        let mut addr: libc::sockaddr_un = unsafe { std::mem::zeroed() };
        addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        let bytes = self.sock_path.as_bytes();
        if bytes.is_empty() || bytes.len() >= addr.sun_path.len() {
            unsafe { libc::close(fd) };
            return false;
        }
        for (i, &b) in bytes.iter().enumerate() {
            addr.sun_path[i] = b as libc::c_char;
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
            self.sock_path
        );
        true
    }

    /// Non-blocking receive supporting v1 `REGISTER_BUFFERS` (36 B), v2 `REGISTER_BUFFERS_V2`
    /// (40 B), `PRESENT` (16/20 B), and `STOP` (4 B). Closes excess/unexpected `SCM_RIGHTS` FDs.
    pub fn try_recv_v2(&mut self) -> Option<VideoIpcEvent> {
        let cfd = self.fd?;
        let mut payload = [0u8; 64];
        let mut iov = libc::iovec {
            iov_base: payload.as_mut_ptr() as *mut libc::c_void,
            iov_len: payload.len(),
        };
        let mut cbuf = [0u8; 256];
        let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = cbuf.as_mut_ptr() as *mut libc::c_void;
        msg.msg_controllen = cbuf.len() as _;

        let n =
            unsafe { libc::recvmsg(cfd, &mut msg, libc::MSG_DONTWAIT | libc::MSG_CMSG_CLOEXEC) };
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

        let mut fds = Vec::new();
        unsafe {
            let mut cmsg = libc::CMSG_FIRSTHDR(&msg);
            while !cmsg.is_null() {
                if (*cmsg).cmsg_level == libc::SOL_SOCKET && (*cmsg).cmsg_type == libc::SCM_RIGHTS {
                    let hdr_len = libc::CMSG_LEN(0) as usize;
                    let cmsg_len = (*cmsg).cmsg_len as usize;
                    if cmsg_len >= hdr_len {
                        let data_len = cmsg_len - hdr_len;
                        let total = data_len / std::mem::size_of::<RawFd>();
                        let fd_ptr = libc::CMSG_DATA(cmsg) as *const RawFd;
                        for i in 0..total {
                            let rfd = ptr::read_unaligned(fd_ptr.add(i));
                            if fds.len() < MAX_VIDEO_DMABUFS {
                                fds.push(rfd);
                            } else if rfd >= 0 {
                                libc::close(rfd);
                            }
                        }
                    }
                }
                cmsg = libc::CMSG_NXTHDR(&msg, cmsg);
            }
        }
        let close_fds = |fds: Vec<RawFd>| {
            for rfd in fds {
                if rfd >= 0 {
                    unsafe { libc::close(rfd) };
                }
            }
        };

        let n = n as usize;
        if n < 4 {
            close_fds(fds);
            return None;
        }
        let cmd = u32::from_ne_bytes([payload[0], payload[1], payload[2], payload[3]]);
        match cmd {
            CMD_REGISTER_BUFFERS if n >= std::mem::size_of::<RegisterBuffersMsg>() => {
                let info_v1 =
                    unsafe { ptr::read_unaligned(payload.as_ptr() as *const RegisterBuffersMsg) };
                Some(VideoIpcEvent::Registered {
                    info: RegisterBuffersV2Msg::from_v1(info_v1),
                    fds,
                })
            }
            CMD_REGISTER_BUFFERS_V2 if n >= std::mem::size_of::<RegisterBuffersV2Msg>() => {
                let info =
                    unsafe { ptr::read_unaligned(payload.as_ptr() as *const RegisterBuffersV2Msg) };
                Some(VideoIpcEvent::Registered { info, fds })
            }
            CMD_PRESENT if n >= LEGACY_PRESENT_MSG_LEN => {
                close_fds(fds);
                let buf_idx = u32::from_ne_bytes([payload[4], payload[5], payload[6], payload[7]]);
                let seq = u32::from_ne_bytes([payload[8], payload[9], payload[10], payload[11]]);
                let fps_x10 =
                    u32::from_ne_bytes([payload[12], payload[13], payload[14], payload[15]]);
                let (right_edge_luma, camera_signal_state) = if n
                    >= std::mem::size_of::<PresentMsg>()
                {
                    let raw =
                        u32::from_ne_bytes([payload[16], payload[17], payload[18], payload[19]]);
                    if (raw & PRESENT_FLAG_CAM_SIGNAL_STATE) != 0 {
                        (None, Some((raw & 0xFF) as u8))
                    } else if (raw & PRESENT_FLAG_RIGHT_EDGE_LUMA) != 0 {
                        (Some((raw & 0xFF) as u8), None)
                    } else {
                        (None, None)
                    }
                } else {
                    (None, None)
                };
                Some(VideoIpcEvent::Present {
                    buf_idx,
                    seq,
                    fps_x10,
                    right_edge_luma,
                    camera_signal_state,
                })
            }
            CMD_STOP => {
                close_fds(fds);
                Some(VideoIpcEvent::Stopped)
            }
            _ => {
                close_fds(fds);
                None
            }
        }
    }

    pub fn try_recv(&mut self) -> Option<VideoEvent> {
        match self.try_recv_v2()? {
            VideoIpcEvent::Registered { info, fds } => Some(VideoEvent::Registered {
                info: info.to_v1(),
                fds,
            }),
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

    pub fn send_release(&self, buf_idx: u32) {
        if let Some(cfd) = self.fd {
            let msg = ReleaseMsg {
                cmd: CMD_RELEASE,
                buf_idx,
            };
            unsafe {
                let _ = libc::send(
                    cfd,
                    &msg as *const ReleaseMsg as *const libc::c_void,
                    std::mem::size_of::<ReleaseMsg>(),
                    libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL,
                );
            }
        }
    }

    pub fn disconnect(&mut self) {
        if let Some(cfd) = self.fd.take() {
            unsafe { libc::close(cfd) };
        }
    }
}

impl Drop for VideoIpcClient {
    fn drop(&mut self) {
        self.disconnect();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEST_SOCK_SEQ: AtomicU32 = AtomicU32::new(1);

    fn temp_sock_path(tag: &str) -> String {
        let seq = TEST_SOCK_SEQ.fetch_add(1, Ordering::Relaxed);
        format!("/tmp/gl-vipc-{tag}-{}-{seq}.sock", std::process::id())
    }

    fn bind_mock_l1_server(path: &str) -> RawFd {
        let _ = std::fs::remove_file(path);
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
        for (i, &b) in path.as_bytes().iter().enumerate() {
            addr.sun_path[i] = b as libc::c_char;
        }
        assert_eq!(
            unsafe {
                libc::bind(
                    fd,
                    &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                    std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
                )
            },
            0
        );
        assert_eq!(unsafe { libc::listen(fd, 4) }, 0);
        fd
    }

    #[test]
    fn client_receives_v2_present_and_sends_release_to_l1_server() {
        let path = temp_sock_path("c2s");
        let lfd = bind_mock_l1_server(&path);

        let mut client = VideoIpcClient::new(&path);
        assert!(client.is_connected());

        let sfd = unsafe {
            libc::accept4(
                lfd,
                ptr::null_mut(),
                ptr::null_mut(),
                libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
            )
        };
        assert!(sfd >= 0);

        let present = PresentMsg {
            cmd: CMD_PRESENT,
            buf_idx: 2,
            seq: 42,
            fps_x10: 599,
            right_edge_luma: PRESENT_FLAG_CAM_SIGNAL_STATE | 2,
        };
        let n = unsafe {
            libc::send(
                sfd,
                &present as *const PresentMsg as *const libc::c_void,
                std::mem::size_of::<PresentMsg>(),
                0,
            )
        };
        assert_eq!(n as usize, std::mem::size_of::<PresentMsg>());

        match client.try_recv_v2().expect("present event") {
            VideoIpcEvent::Present {
                buf_idx,
                seq,
                fps_x10,
                right_edge_luma,
                camera_signal_state,
            } => {
                assert_eq!(buf_idx, 2);
                assert_eq!(seq, 42);
                assert_eq!(fps_x10, 599);
                assert_eq!(right_edge_luma, None);
                assert_eq!(camera_signal_state, Some(2));
            }
            other => panic!("unexpected event: {other:?}"),
        }

        client.send_release(2);
        let mut rel = ReleaseMsg { cmd: 0, buf_idx: 0 };
        let rn = unsafe {
            libc::recv(
                sfd,
                &mut rel as *mut ReleaseMsg as *mut libc::c_void,
                std::mem::size_of::<ReleaseMsg>(),
                0,
            )
        };
        assert_eq!(rn as usize, std::mem::size_of::<ReleaseMsg>());
        assert_eq!(rel.cmd, CMD_RELEASE);
        assert_eq!(rel.buf_idx, 2);

        unsafe {
            libc::close(sfd);
            libc::close(lfd);
        }
        let _ = std::fs::remove_file(&path);
    }
}
