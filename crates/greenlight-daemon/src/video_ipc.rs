// SPDX-License-Identifier: GPL-3.0-or-later
//! Zero-copy Unix `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF Video IPC Server for `mzd-kit`.
//!
//! `greenlightd` (sole DRM Master) binds the `/run/mzd/video.sock` and `/run/mzd/camera.sock`
//! `SOCK_SEQPACKET` endpoints; Layer-1 media producers (`mzd-vpu` CODA960 and `mzd-cam` IPU2 IC
//! RG16) `connect()` to them (with bounded boot/reconnect retry), send `REGISTER_BUFFERS` /
//! `REGISTER_BUFFERS_V2` with `SCM_RIGHTS` DMABUF FDs, and stream `PRESENT` / `STOP` frames while
//! `greenlightd` replies with `RELEASE` strictly after VSYNC flips away from each buffer.
//!
//! Socket path resolution (honoring `mzd-kit` & legacy overrides):
//! - Video (`mzd-vpu`): `$MZD_VPU_VIDEO_SOCK` -> `$GL_VPU_VIDEO_SOCK` -> `$MZD_RUN_DIR/video.sock`
//! - Camera (`mzd-cam`): `$MZD_CAM_SOCK` -> `$GL_CAM_SOCK` -> `$MZD_RUN_DIR/camera.sock`

use std::fs;
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
use std::os::unix::io::RawFd;
use std::path::{Path, PathBuf};
use std::ptr;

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
pub const PRESENT_FLAG_CAM_SIGNAL_STATE: u32 = 0x200;

/// Resolve the CODA960 CarPlay DMABUF socket path.
pub fn resolve_video_sock_path() -> PathBuf {
    for var in ["MZD_VPU_VIDEO_SOCK", "GL_VPU_VIDEO_SOCK"] {
        if let Some(p) = std::env::var_os(var).filter(|v| !v.is_empty()) {
            return PathBuf::from(p);
        }
    }
    mzd_protocol::runtime_dir().join(mzd_protocol::VIDEO_SOCK_FILE)
}

/// Resolve the IPU2 IC Reverse Camera DMABUF socket path.
pub fn resolve_camera_sock_path() -> PathBuf {
    for var in ["MZD_CAM_SOCK", "GL_CAM_SOCK"] {
        if let Some(p) = std::env::var_os(var).filter(|v| !v.is_empty()) {
            return PathBuf::from(p);
        }
    }
    mzd_protocol::runtime_dir().join(mzd_protocol::CAMERA_SOCK_FILE)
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

/// Hardened non-blocking `SOCK_SEQPACKET` DMABUF IPC server bound by `greenlightd`.
///
/// Layer-1 producers (`mzd-vpu`, `mzd-cam`) `connect()` to this socket and automatically
/// re-register their DMABUF rings whenever `greenlightd` starts or restarts.
pub struct VideoIpcServer {
    listen_fd: RawFd,
    client_fd: Option<RawFd>,
    sock_path: String,
}

impl VideoIpcServer {
    /// Bind a hardened `AF_UNIX` `SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC` listener at
    /// `path` (`0o660`, fail-closed on symlink parent or symlink/non-socket existing target).
    pub fn bind(path: &str) -> Option<Self> {
        let p = Path::new(path);
        if let Some(parent) = p.parent()
            && !parent.as_os_str().is_empty()
        {
            if let Err(e) = fs::create_dir_all(parent) {
                gl_warn!("GREENLIGHT_VIDEO_IPC_MKDIR_ERR: {}: {e}", parent.display());
                return None;
            }
            if let Ok(meta) = fs::symlink_metadata(parent)
                && meta.file_type().is_symlink()
            {
                gl_warn!(
                    "GREENLIGHT_VIDEO_IPC_SYMLINK_PARENT: refusing symlink dir {}",
                    parent.display()
                );
                return None;
            }
        }

        // Symlink-safe stale socket cleanup: only unlink an existing Unix socket, never symlinks
        // or regular files.
        match fs::symlink_metadata(p) {
            Ok(meta) => {
                if meta.file_type().is_symlink() || !meta.file_type().is_socket() {
                    gl_warn!(
                        "GREENLIGHT_VIDEO_IPC_UNSAFE_PATH: refusing non-socket/symlink {path}"
                    );
                    return None;
                }
                if let Err(e) = fs::remove_file(p) {
                    gl_warn!("GREENLIGHT_VIDEO_IPC_UNLINK_ERR: {path}: {e}");
                    return None;
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => {
                gl_warn!("GREENLIGHT_VIDEO_IPC_STAT_ERR: {path}: {e}");
                return None;
            }
        }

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
        let _ = fs::set_permissions(p, fs::Permissions::from_mode(0o660));
        if unsafe { libc::listen(fd, 4) } != 0 {
            unsafe { libc::close(fd) };
            let _ = fs::remove_file(p);
            return None;
        }
        gl_log!("GREENLIGHT_VIDEO_IPC_READY: unix://{path}");
        Some(Self {
            listen_fd: fd,
            client_fd: None,
            sock_path: path.to_string(),
        })
    }

    #[allow(dead_code)]
    pub fn sock_path(&self) -> &str {
        &self.sock_path
    }

    pub fn is_connected(&self) -> bool {
        self.client_fd.is_some()
    }

    /// Accept any newly connected producer (`mzd-vpu` or `mzd-cam`), replacing any stale client.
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

    /// Non-blocking poll for the next DMABUF IPC event (`v1` & `v2` with `MSG_CMSG_CLOEXEC`).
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
                        let fd = ptr::read_unaligned(data_ptr.add(i));
                        if fd >= 0 {
                            received_fds.push(fd);
                        }
                    }
                }
                cmsg = libc::CMSG_NXTHDR(&msg, cmsg);
            }
        }

        let n = n as usize;
        if n < 4 {
            close_fds(&received_fds);
            return None;
        }
        let cmd = u32::from_ne_bytes([payload[0], payload[1], payload[2], payload[3]]);
        match cmd {
            CMD_REGISTER_BUFFERS if n >= std::mem::size_of::<RegisterBuffersMsg>() => {
                let info: RegisterBuffersMsg =
                    unsafe { ptr::read_unaligned(payload.as_ptr() as *const RegisterBuffersMsg) };
                let expected = (info.count as usize).min(MAX_VIDEO_DMABUFS);
                if received_fds.len() < expected || expected == 0 {
                    close_fds(&received_fds);
                    return None;
                }
                if received_fds.len() > expected {
                    close_fds(&received_fds[expected..]);
                    received_fds.truncate(expected);
                }
                Some(VideoIpcEvent::Registered {
                    info: RegisterBuffersV2Msg::from_v1(info),
                    fds: received_fds,
                })
            }
            CMD_REGISTER_BUFFERS_V2 if n >= std::mem::size_of::<RegisterBuffersV2Msg>() => {
                let info: RegisterBuffersV2Msg =
                    unsafe { ptr::read_unaligned(payload.as_ptr() as *const RegisterBuffersV2Msg) };
                let expected = (info.count as usize).min(MAX_VIDEO_DMABUFS);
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
            CMD_PRESENT if n >= LEGACY_PRESENT_MSG_LEN => {
                close_fds(&received_fds);
                let mut pm = PresentMsg::default();
                let copy_len = n.min(std::mem::size_of::<PresentMsg>());
                unsafe {
                    ptr::copy_nonoverlapping(
                        payload.as_ptr(),
                        (&mut pm as *mut PresentMsg) as *mut u8,
                        copy_len,
                    );
                }
                let has_meta = copy_len >= std::mem::size_of::<PresentMsg>();
                let right_edge_luma =
                    if has_meta && (pm.right_edge_luma & PRESENT_FLAG_RIGHT_EDGE_LUMA) != 0 {
                        Some((pm.right_edge_luma & 0xff) as u8)
                    } else {
                        None
                    };
                let camera_signal_state =
                    if has_meta && (pm.right_edge_luma & PRESENT_FLAG_CAM_SIGNAL_STATE) != 0 {
                        Some((pm.right_edge_luma & 0xff) as u8)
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
            CMD_STOP => {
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

    /// Return a buffer index back to the connected producer (`mzd-vpu` or `mzd-cam`) after VSYNC.
    pub fn send_release(&self, buf_idx: u32) {
        let Some(cfd) = self.client_fd else {
            return;
        };
        let msg = ReleaseMsg {
            cmd: CMD_RELEASE,
            buf_idx,
        };
        let _ = unsafe {
            libc::send(
                cfd,
                &msg as *const ReleaseMsg as *const libc::c_void,
                std::mem::size_of::<ReleaseMsg>(),
                libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL,
            )
        };
    }

    fn disconnect(&mut self) {
        if let Some(old) = self.client_fd.take() {
            unsafe { libc::close(old) };
            gl_log!("GREENLIGHT_VIDEO_IPC_DISCONNECTED: path={}", self.sock_path);
        }
    }
}

impl Drop for VideoIpcServer {
    fn drop(&mut self) {
        self.disconnect();
        if self.listen_fd >= 0 {
            unsafe { libc::close(self.listen_fd) };
            self.listen_fd = -1;
        }
        let p = Path::new(&self.sock_path);
        if let Ok(meta) = fs::symlink_metadata(p)
            && !meta.file_type().is_symlink()
            && meta.file_type().is_socket()
        {
            let _ = fs::remove_file(p);
        }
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
    use std::os::unix::io::AsRawFd;

    fn tmp_sock(tag: &str) -> String {
        let ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        format!(
            "/tmp/gl-vid-{tag}-{}-{}.sock",
            std::process::id(),
            ns % 1_000_000
        )
    }

    fn connect_seqpacket_client(path: &str) -> RawFd {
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
        let rc = unsafe {
            libc::connect(
                fd,
                &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
            )
        };
        assert_eq!(
            rc, 0,
            "producer connect() must succeed on bound VideoIpcServer"
        );
        fd
    }

    #[test]
    fn video_ipc_server_binds_accepts_register_v2_present_release_stop_and_rejects_symlink() {
        let sock = tmp_sock("srv");
        let mut server = VideoIpcServer::bind(&sock).expect("bind VideoIpcServer");

        // Verify 0o660 mode on bound socket.
        let mode = fs::symlink_metadata(&sock).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o660);

        // Producer (`mzd-vpu` / `mzd-cam`) calls connect().
        let client_fd = connect_seqpacket_client(&sock);
        assert!(server.accept_if_ready());
        assert!(server.is_connected());

        // Send REGISTER_BUFFERS_V2 with 1 SCM_RIGHTS fd + 1 excess fd (server must close excess).
        let f1 = fs::File::open("/dev/null").unwrap();
        let f2 = fs::File::open("/dev/null").unwrap();
        let reg = RegisterBuffersV2Msg {
            cmd: CMD_REGISTER_BUFFERS_V2,
            count: 1,
            width: 800,
            height: 480,
            y_stride: 1600,
            u_offset: 0,
            v_offset: 0,
            uv_stride: 0,
            buf_size: 800 * 480 * 2,
            fourcc: 0x3631_4752,
        };
        let mut iov = libc::iovec {
            iov_base: &reg as *const RegisterBuffersV2Msg as *mut libc::c_void,
            iov_len: std::mem::size_of::<RegisterBuffersV2Msg>(),
        };
        let fds_to_send: [RawFd; 2] = [f1.as_raw_fd(), f2.as_raw_fd()];
        let mut cbuf = [0u8; 64];
        let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = cbuf.as_mut_ptr() as *mut libc::c_void;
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
            assert!(libc::sendmsg(client_fd, &msg, 0) > 0);
        }

        match server.try_recv_v2().expect("REGISTER_BUFFERS_V2") {
            VideoIpcEvent::Registered { info, fds } => {
                assert_eq!(info.fourcc, 0x3631_4752);
                assert_eq!(fds.len(), 1);
                close_fds(&fds);
            }
            other => panic!("unexpected event: {other:?}"),
        }

        // PRESENT with camera signal locked (0x200 | 2)
        let pm = PresentMsg {
            cmd: CMD_PRESENT,
            buf_idx: 0,
            seq: 7,
            fps_x10: 599,
            right_edge_luma: PRESENT_FLAG_CAM_SIGNAL_STATE | 2,
        };
        unsafe {
            assert!(
                libc::send(
                    client_fd,
                    &pm as *const PresentMsg as *const libc::c_void,
                    std::mem::size_of::<PresentMsg>(),
                    0
                ) > 0
            );
        }
        match server.try_recv_v2().expect("PRESENT") {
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

        // RELEASE server -> producer
        server.send_release(0);
        let mut rel = ReleaseMsg {
            cmd: 0,
            buf_idx: 99,
        };
        let rn = unsafe {
            libc::recv(
                client_fd,
                &mut rel as *mut ReleaseMsg as *mut libc::c_void,
                std::mem::size_of::<ReleaseMsg>(),
                libc::MSG_DONTWAIT,
            )
        };
        assert_eq!(rn as usize, std::mem::size_of::<ReleaseMsg>());
        assert_eq!(rel.cmd, CMD_RELEASE);
        assert_eq!(rel.buf_idx, 0);

        // STOP
        let stop = CMD_STOP;
        unsafe {
            assert!(libc::send(client_fd, &stop as *const u32 as *const libc::c_void, 4, 0) > 0);
        }
        assert!(matches!(server.try_recv_v2(), Some(VideoIpcEvent::Stopped)));
        unsafe { libc::close(client_fd) };
        drop(server);
        assert!(!Path::new(&sock).exists());

        // Symlink refusal check
        let decoy = tmp_sock("decoy");
        let link = tmp_sock("link");
        fs::write(&decoy, "safe").unwrap();
        std::os::unix::fs::symlink(&decoy, &link).unwrap();
        assert!(VideoIpcServer::bind(&link).is_none());
        assert_eq!(fs::read_to_string(&decoy).unwrap(), "safe");
        let _ = fs::remove_file(&link);
        let _ = fs::remove_file(&decoy);
    }
}
