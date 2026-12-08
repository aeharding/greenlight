//! Zero-copy Unix `SOCK_SEQPACKET` + `SCM_RIGHTS` video IPC between media producers
//! (`greenlight-vpu` CODA960 on `/run/greenlight/video.sock`, `greenlight-v4l2-cam` IPU2 IC
//! RGB565 on `/run/greenlight/camera.sock`) and `greenlightd` (sole DRM Master).
//!
//! Protocol:
//! - `REGISTER_BUFFERS` (cmd=1, 36 bytes + `SCM_RIGHTS` DMABUF fds): legacy CODA960 registration
//!   (`NV12` when `v_offset == 0`, `YU12` otherwise).
//! - `REGISTER_BUFFERS_V2` (cmd=4, 40 bytes + `SCM_RIGHTS` DMABUF fds): explicit DRM fourcc
//!   registration (e.g., `'RG16'` = `0x3631_4752` for 1-plane packed RGB565 rear camera).
//! - `PRESENT` (cmd=2, 16 or 20 bytes): sent for every decoded/captured buffer index;
//!   word 4 optionally carries:
//!   - `0x100 | avg_y`: `< 1 us` right-edge NV12 Y-plane luma for Auto Pearl <-> Night.
//!   - `0x200 | sig_state`: camera analog signal state (`0=unknown`, `1=no_signal`, `2=locked`).
//! - `STOP` (cmd=3, 4 bytes): sent when stream ends.
//! - `RELEASE` (cmd=10, 8 bytes, server -> client): sent immediately once VSYNC has flipped
//!   away from a buffer (or when a frame is skipped/overtaken) so the producer can QBUF it safely.

use std::os::unix::io::RawFd;
use std::path::Path;
use std::ptr;

pub const VIDEO_SOCK_PATH: &str = "/run/greenlight/video.sock";
#[allow(dead_code)] // Wired into supervisor.rs camera IPC once Drive #8 renderer merges
pub const CAMERA_SOCK_PATH: &str = "/run/greenlight/camera.sock";
pub const MAX_VIDEO_DMABUFS: usize = 16;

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
#[allow(dead_code)] // Wired into supervisor.rs camera IPC once Drive #8 renderer merges
pub const PRESENT_FLAG_CAM_SIGNAL_STATE: u32 = 0x200;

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
    /// Explicit DRM fourcc (`0x3631_4752` `'RG16'`, `0x3231_564e` `'NV12'`, `0x3231_5559` `'YU12'`).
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
    /// Optional metadata word:
    /// - `0x100 | avg_y`: Drive #8 Auto Pearl <-> Night right-edge luma (CarPlay VPU)
    /// - `0x200 | sig_state`: Drive #9 camera signal state (`0=unknown`, `1=no_signal`, `2=locked`)
    /// - `0`: unused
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

#[allow(dead_code)] // Wired into supervisor.rs camera IPC once Drive #8 renderer merges
#[derive(Debug)]
pub enum VideoIpcEvent {
    Registered {
        info: RegisterBuffersV2Msg,
        fds: Vec<RawFd>,
    },
    Present {
        buf_idx: u32,
        seq: u32,
        fps_x10: u32,
        right_edge_luma: Option<u8>,
        camera_signal_state: Option<u8>,
    },
    Stopped,
}

pub struct VideoIpcServer {
    listen_fd: RawFd,
    client_fd: Option<RawFd>,
    sock_path: String,
}

impl VideoIpcServer {
    pub fn bind(path: &str) -> Option<Self> {
        if let Some(parent) = Path::new(path).parent()
            && !parent.as_os_str().is_empty()
        {
            let _ = std::fs::create_dir_all(parent);
        }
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
            let _ = std::fs::remove_file(path);
            return None;
        }
        gl_log!("GREENLIGHT_VIDEO_IPC_READY: unix://{path}");
        Some(Self {
            listen_fd: fd,
            client_fd: None,
            sock_path: path.to_string(),
        })
    }

    #[allow(dead_code)] // Used by unit tests and supervisor.rs camera IPC diagnostics
    pub fn sock_path(&self) -> &str {
        &self.sock_path
    }

    #[allow(dead_code)] // Used by supervisor.rs camera IPC diagnostics
    pub fn is_connected(&self) -> bool {
        self.client_fd.is_some()
    }

    /// Accept any newly connected client (replacing any stale client).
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
            gl_log!(
                "GREENLIGHT_VIDEO_IPC_CONNECTED: path={} fd={cfd}",
                self.sock_path
            );
            return true;
        }
        false
    }

    /// Non-blocking poll for the next IPC event (supports both v1 `REGISTER_BUFFERS` and
    /// v2 `REGISTER_BUFFERS_V2` with explicit DRM fourcc, plus camera signal metadata).
    pub fn try_recv_v2(&mut self) -> Option<VideoIpcEvent> {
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
            return Some(VideoIpcEvent::Stopped);
        }
        if n == 0 {
            self.disconnect();
            return Some(VideoIpcEvent::Stopped);
        }

        // Always collect any ancillary SCM_RIGHTS FDs first so malformed packets never leak them.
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
                let (right_edge_luma, camera_signal_state) =
                    if n >= std::mem::size_of::<PresentMsg>() {
                        let raw = u32::from_ne_bytes([
                            payload[16],
                            payload[17],
                            payload[18],
                            payload[19],
                        ]);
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

    /// Legacy v1 non-blocking poll wrapper used by `greenlight-vpu` (`video.sock`).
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

    /// Release a previously presented buffer index back to the producer so it can QBUF safely.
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
        let _ = std::fs::remove_file(&self.sock_path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEST_SOCK_SEQ: AtomicU32 = AtomicU32::new(1);

    fn temp_sock_path(tag: &str) -> String {
        let seq = TEST_SOCK_SEQ.fetch_add(1, Ordering::Relaxed);
        format!(
            "/tmp/greenlight-test-{tag}-{}-{seq}.sock",
            std::process::id()
        )
    }

    fn connect_client(path: &str) -> RawFd {
        let fd = unsafe {
            libc::socket(
                libc::AF_UNIX,
                libc::SOCK_SEQPACKET | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                0,
            )
        };
        assert!(fd >= 0, "client socket failed");
        let mut addr: libc::sockaddr_un = unsafe { std::mem::zeroed() };
        addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        for (i, &b) in path.as_bytes().iter().enumerate() {
            addr.sun_path[i] = b as libc::c_char;
        }
        let rc = unsafe {
            libc::connect(
                fd,
                &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
            )
        };
        assert_eq!(rc, 0, "client connect failed");
        fd
    }

    fn send_with_fds(cfd: RawFd, payload: &[u8], fds: &[RawFd]) {
        let mut iov = libc::iovec {
            iov_base: payload.as_ptr() as *mut libc::c_void,
            iov_len: payload.len(),
        };
        let mut cbuf = [0u8; 256];
        let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        if !fds.is_empty() {
            let fds_bytes = std::mem::size_of_val(fds);
            msg.msg_control = cbuf.as_mut_ptr() as *mut libc::c_void;
            msg.msg_controllen = unsafe { libc::CMSG_SPACE(fds_bytes as u32) as _ };
            unsafe {
                let cmsg = libc::CMSG_FIRSTHDR(&msg);
                (*cmsg).cmsg_level = libc::SOL_SOCKET;
                (*cmsg).cmsg_type = libc::SCM_RIGHTS;
                (*cmsg).cmsg_len = libc::CMSG_LEN(fds_bytes as u32) as _;
                ptr::copy_nonoverlapping(
                    fds.as_ptr() as *const u8,
                    libc::CMSG_DATA(cmsg),
                    fds_bytes,
                );
            }
        }
        let sent = unsafe { libc::sendmsg(cfd, &msg, libc::MSG_NOSIGNAL) };
        assert_eq!(sent as usize, payload.len());
    }

    #[test]
    fn wire_struct_sizes_match_c_abi() {
        assert_eq!(std::mem::size_of::<RegisterBuffersMsg>(), 36);
        assert_eq!(std::mem::size_of::<RegisterBuffersV2Msg>(), 40);
        assert_eq!(std::mem::size_of::<PresentMsg>(), 20);
        assert_eq!(std::mem::size_of::<ReleaseMsg>(), 8);
    }

    #[test]
    fn v2_rg16_register_present_signal_and_release_roundtrip() {
        let path = temp_sock_path("cam-rg16");
        let mut srv = VideoIpcServer::bind(&path).expect("bind camera sock");
        assert_eq!(srv.sock_path(), path);

        let client = connect_client(&path);
        assert!(srv.accept_if_ready());
        assert!(srv.is_connected());

        // Create 4 pipe read-ends as real kernel FDs to send via SCM_RIGHTS
        let mut send_fds = Vec::new();
        let mut write_ends = Vec::new();
        for _ in 0..4 {
            let mut p = [0i32; 2];
            assert_eq!(unsafe { libc::pipe(p.as_mut_ptr()) }, 0);
            send_fds.push(p[0]);
            write_ends.push(p[1]);
        }

        let reg = RegisterBuffersV2Msg {
            cmd: CMD_REGISTER_BUFFERS_V2,
            count: 4,
            width: 800,
            height: 480,
            y_stride: 1600,
            u_offset: 0,
            v_offset: 0,
            uv_stride: 0,
            buf_size: 768_000,
            fourcc: 0x3631_4752, // DRM_FORMAT_RGB565 'RG16'
        };
        let reg_bytes = unsafe {
            std::slice::from_raw_parts(
                &reg as *const RegisterBuffersV2Msg as *const u8,
                std::mem::size_of::<RegisterBuffersV2Msg>(),
            )
        };
        send_with_fds(client, reg_bytes, &send_fds);

        match srv.try_recv_v2().expect("Registered v2 event") {
            VideoIpcEvent::Registered { info, fds } => {
                assert_eq!(info, reg);
                assert_eq!(fds.len(), 4);
                for fd in fds {
                    assert!(fd >= 0);
                    unsafe { libc::close(fd) };
                }
            }
            other => panic!("unexpected event: {other:?}"),
        }

        // PRESENT with camera signal state (0x200 | 2 = LOCKED)
        let pres = PresentMsg {
            cmd: CMD_PRESENT,
            buf_idx: 2,
            seq: 42,
            fps_x10: 299,
            right_edge_luma: PRESENT_FLAG_CAM_SIGNAL_STATE | 2,
        };
        let pres_bytes = unsafe {
            std::slice::from_raw_parts(
                &pres as *const PresentMsg as *const u8,
                std::mem::size_of::<PresentMsg>(),
            )
        };
        send_with_fds(client, pres_bytes, &[]);

        match srv.try_recv_v2().expect("Present event") {
            VideoIpcEvent::Present {
                buf_idx,
                seq,
                fps_x10,
                right_edge_luma,
                camera_signal_state,
            } => {
                assert_eq!(buf_idx, 2);
                assert_eq!(seq, 42);
                assert_eq!(fps_x10, 299);
                assert_eq!(right_edge_luma, None);
                assert_eq!(camera_signal_state, Some(2));
            }
            other => panic!("unexpected event: {other:?}"),
        }

        // Server -> client RELEASE(2)
        srv.send_release(2);
        let mut rel = ReleaseMsg { cmd: 0, buf_idx: 0 };
        let got = unsafe {
            libc::recv(
                client,
                &mut rel as *mut ReleaseMsg as *mut libc::c_void,
                std::mem::size_of::<ReleaseMsg>(),
                libc::MSG_DONTWAIT,
            )
        };
        assert_eq!(got as usize, std::mem::size_of::<ReleaseMsg>());
        assert_eq!(rel.cmd, CMD_RELEASE);
        assert_eq!(rel.buf_idx, 2);

        // Clean up pipes and client
        for fd in send_fds.into_iter().chain(write_ends) {
            unsafe { libc::close(fd) };
        }
        unsafe { libc::close(client) };
        // EOF turns into Stopped
        assert!(matches!(srv.try_recv_v2(), Some(VideoIpcEvent::Stopped)));
    }

    #[test]
    fn legacy_v1_register_and_luma_present_preserved() {
        let path = temp_sock_path("vpu-v1");
        let mut srv = VideoIpcServer::bind(&path).expect("bind vpu sock");
        let client = connect_client(&path);
        assert!(srv.accept_if_ready());

        let mut p = [0i32; 2];
        assert_eq!(unsafe { libc::pipe(p.as_mut_ptr()) }, 0);
        let reg = RegisterBuffersMsg {
            cmd: CMD_REGISTER_BUFFERS,
            count: 1,
            width: 800,
            height: 480,
            y_stride: 800,
            u_offset: 384_000,
            v_offset: 0,
            uv_stride: 800,
            buf_size: 576_000,
        };
        let reg_bytes = unsafe {
            std::slice::from_raw_parts(
                &reg as *const RegisterBuffersMsg as *const u8,
                std::mem::size_of::<RegisterBuffersMsg>(),
            )
        };
        send_with_fds(client, reg_bytes, &[p[0]]);

        match srv.try_recv().expect("legacy Registered event") {
            VideoEvent::Registered { info, fds } => {
                assert_eq!(info, reg);
                assert_eq!(fds.len(), 1);
                unsafe { libc::close(fds[0]) };
            }
            _ => panic!("expected VideoEvent::Registered"),
        }

        let pres = PresentMsg {
            cmd: CMD_PRESENT,
            buf_idx: 0,
            seq: 7,
            fps_x10: 600,
            right_edge_luma: PRESENT_FLAG_RIGHT_EDGE_LUMA | 185,
        };
        let pres_bytes = unsafe {
            std::slice::from_raw_parts(
                &pres as *const PresentMsg as *const u8,
                std::mem::size_of::<PresentMsg>(),
            )
        };
        send_with_fds(client, pres_bytes, &[]);

        match srv.try_recv().expect("legacy Present event") {
            VideoEvent::Present {
                buf_idx,
                right_edge_luma,
            } => {
                assert_eq!(buf_idx, 0);
                assert_eq!(right_edge_luma, Some(185));
            }
            _ => panic!("expected VideoEvent::Present"),
        }

        unsafe {
            libc::close(p[0]);
            libc::close(p[1]);
            libc::close(client);
        }
    }

    #[test]
    fn drop_unlinks_only_its_own_socket_path() {
        let video_path = temp_sock_path("drop-video");
        let cam_path = temp_sock_path("drop-cam");
        let video_srv = VideoIpcServer::bind(&video_path).expect("bind video");
        {
            let cam_srv = VideoIpcServer::bind(&cam_path).expect("bind cam");
            assert!(Path::new(&video_path).exists());
            assert!(Path::new(&cam_path).exists());
            drop(cam_srv);
        }
        // Dropping camera socket MUST NOT unlink video socket!
        assert!(!Path::new(&cam_path).exists());
        assert!(Path::new(&video_path).exists());
        drop(video_srv);
        assert!(!Path::new(&video_path).exists());
    }

    #[test]
    fn restart_stop_and_close_isolates_stale_pre_restart_release_from_reconnected_client() {
        let path = temp_sock_path("cam-restart-iso");
        let mut srv = VideoIpcServer::bind(&path).expect("bind cam sock");

        // Pre-restart connection
        let client1 = connect_client(&path);
        assert!(srv.accept_if_ready());

        // Server queues a pre-restart RELEASE(3) that client1 has NOT read yet!
        srv.send_release(3);

        // Client1 resets IPC for restart_stream(): sends CMD_STOP and closes client1!
        let stop_bytes = CMD_STOP.to_ne_bytes();
        send_with_fds(client1, &stop_bytes, &[]);
        unsafe { libc::close(client1) };

        // Server receives Stopped (clearing camera_dmabuf_ring + cached signal state)
        assert!(matches!(srv.try_recv_v2(), Some(VideoIpcEvent::Stopped)));

        // Client reconnects on a fresh SOCK_SEQPACKET socket after STREAMON
        let client2 = connect_client(&path);
        assert!(srv.accept_if_ready());

        // Kernel boundary dropped the unread pre-restart RELEASE(3) when client1 closed:
        // client2 MUST see EAGAIN (zero stale RELEASE(3) leaking into post-restart ring!).
        let mut rel = ReleaseMsg { cmd: 0, buf_idx: 0 };
        let got = unsafe {
            libc::recv(
                client2,
                &mut rel as *mut ReleaseMsg as *mut libc::c_void,
                std::mem::size_of::<ReleaseMsg>(),
                libc::MSG_DONTWAIT,
            )
        };
        assert_eq!(got, -1);
        let err = std::io::Error::last_os_error().raw_os_error();
        assert!(err == Some(libc::EAGAIN) || err == Some(libc::EWOULDBLOCK));

        unsafe { libc::close(client2) };
    }
}
