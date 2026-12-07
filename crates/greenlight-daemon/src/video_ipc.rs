//! Zero-copy Unix `SOCK_SEQPACKET` + `SCM_RIGHTS` video IPC between `greenlight-vpu` (CODA960)
//! and `greenlightd` (sole DRM Master).
//!
//! Protocol (`/run/greenlight/video.sock`):
//! - `REGISTER_BUFFERS` (cmd=1, 36 bytes + `SCM_RIGHTS` DMABUF fds): sent once when CODA960
//!   negotiates stream geometry (800x480 YUV420).
//! - `PRESENT` (cmd=2, 16 or 20 bytes): sent for every decoded VPU capture buffer index,
//!   optionally carrying `< 1 us` right-edge NV12 Y-plane luma (`0x100 | avg_y`) for Auto Pearl <-> Night!
//! - `STOP` (cmd=3, 4 bytes): sent when stream ends.
//! - `RELEASE` (cmd=10, 8 bytes, server -> client): sent immediately once IPU1 VSYNC has flipped
//!   away from a buffer (or when a frame is skipped/overlay hidden) so CODA960 can QBUF it safely!

use std::os::unix::io::RawFd;
use std::ptr;

pub const VIDEO_SOCK_PATH: &str = "/run/greenlight/video.sock";
pub const MAX_VIDEO_DMABUFS: usize = 16;

const CMD_REGISTER_BUFFERS: u32 = 1;
const CMD_PRESENT: u32 = 2;
const CMD_STOP: u32 = 3;
const CMD_RELEASE: u32 = 10;

#[repr(C)]
#[derive(Clone, Copy, Default)]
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

const LEGACY_PRESENT_MSG_LEN: usize = 16;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct PresentMsg {
    pub cmd: u32,
    pub buf_idx: u32,
    pub seq: u32,
    pub fps_x10: u32,
    /// Optional Drive #8 Auto Pearl <-> Night right-edge luma: `0x100 | avg_y` when valid, `0` otherwise.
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

pub struct VideoIpcServer {
    listen_fd: RawFd,
    client_fd: Option<RawFd>,
}

impl VideoIpcServer {
    pub fn bind(path: &str) -> Option<Self> {
        let _ = std::fs::create_dir_all("/run/greenlight");
        let _ = std::fs::remove_file(path);

        let fd = unsafe {
            libc::socket(
                libc::AF_UNIX,
                libc::SOCK_SEQPACKET | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                0,
            )
        };
        if fd < 0 {
            return None;
        }
        let mut addr: libc::sockaddr_un = unsafe { std::mem::zeroed() };
        addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        let bytes = path.as_bytes();
        if bytes.len() >= addr.sun_path.len() {
            unsafe { libc::close(fd) };
            return None;
        }
        for (i, &b) in bytes.iter().enumerate() {
            addr.sun_path[i] = b as libc::c_char;
        }
        let rc = unsafe {
            libc::bind(
                fd,
                &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            unsafe { libc::close(fd) };
            return None;
        }
        if unsafe { libc::listen(fd, 4) } != 0 {
            unsafe { libc::close(fd) };
            return None;
        }
        gl_log!("GREENLIGHT_VIDEO_IPC_READY: unix://{path}");
        Some(Self {
            listen_fd: fd,
            client_fd: None,
        })
    }

    /// Accept any newly connected `greenlight-vpu` client (replacing any stale client).
    pub fn accept_if_ready(&mut self) -> bool {
        let cfd = unsafe {
            libc::accept4(
                self.listen_fd,
                ptr::null_mut(),
                ptr::null_mut(),
                libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
            )
        };
        if cfd >= 0 {
            if let Some(old) = self.client_fd.take() {
                unsafe { libc::close(old) };
            }
            self.client_fd = Some(cfd);
            gl_log!("GREENLIGHT_VIDEO_IPC_CONNECTED: fd={cfd}");
            return true;
        }
        false
    }

    /// Non-blocking poll for the next IPC event from `greenlight-vpu`.
    pub fn try_recv(&mut self) -> Option<VideoEvent> {
        let cfd = self.client_fd?;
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

        let n = unsafe { libc::recvmsg(cfd, &mut msg, libc::MSG_DONTWAIT | libc::MSG_CMSG_CLOEXEC) };
        if n < 0 {
            let err = std::io::Error::last_os_error().raw_os_error();
            if err == Some(libc::EAGAIN) || err == Some(libc::EWOULDBLOCK) || err == Some(libc::EINTR) {
                return None;
            }
            self.disconnect();
            return Some(VideoEvent::Stopped);
        }
        if n == 0 {
            self.disconnect();
            return Some(VideoEvent::Stopped);
        }
        let n = n as usize;
        if n < 4 {
            return None;
        }
        let cmd = u32::from_ne_bytes([payload[0], payload[1], payload[2], payload[3]]);
        match cmd {
            CMD_REGISTER_BUFFERS if n >= std::mem::size_of::<RegisterBuffersMsg>() => {
                let info = unsafe { ptr::read_unaligned(payload.as_ptr() as *const RegisterBuffersMsg) };
                let mut fds = Vec::new();
                unsafe {
                    let mut cmsg = libc::CMSG_FIRSTHDR(&msg);
                    while !cmsg.is_null() {
                        if (*cmsg).cmsg_level == libc::SOL_SOCKET && (*cmsg).cmsg_type == libc::SCM_RIGHTS {
                            let data_len = (*cmsg).cmsg_len as usize - libc::CMSG_LEN(0) as usize;
                            let count = (data_len / std::mem::size_of::<RawFd>()).min(MAX_VIDEO_DMABUFS);
                            let fd_ptr = libc::CMSG_DATA(cmsg) as *const RawFd;
                            for i in 0..count {
                                fds.push(ptr::read_unaligned(fd_ptr.add(i)));
                            }
                        }
                        cmsg = libc::CMSG_NXTHDR(&msg, cmsg);
                    }
                }
                Some(VideoEvent::Registered { info, fds })
            }
            CMD_PRESENT if n >= LEGACY_PRESENT_MSG_LEN => {
                let buf_idx = u32::from_ne_bytes([payload[4], payload[5], payload[6], payload[7]]);
                let right_edge_luma = if n >= std::mem::size_of::<PresentMsg>() {
                    let raw =
                        u32::from_ne_bytes([payload[16], payload[17], payload[18], payload[19]]);
                    ((raw & 0x100) != 0).then_some((raw & 0xFF) as u8)
                } else {
                    None
                };
                Some(VideoEvent::Present {
                    buf_idx,
                    right_edge_luma,
                })
            }
            CMD_STOP => Some(VideoEvent::Stopped),
            _ => None,
        }
    }

    /// Release a previously presented buffer index back to `greenlight-vpu` so `CODA960` can reuse it.
    pub fn send_release(&self, buf_idx: u32) {
        if let Some(cfd) = self.client_fd {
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
        if let Some(cfd) = self.client_fd.take() {
            unsafe { libc::close(cfd) };
        }
    }
}

impl Drop for VideoIpcServer {
    fn drop(&mut self) {
        self.disconnect();
        unsafe { libc::close(self.listen_fd) };
        let _ = std::fs::remove_file(VIDEO_SOCK_PATH);
    }
}
