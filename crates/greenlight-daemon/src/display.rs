//! Emergency FMVSS 111 Reverse-Only Linux DRM/KMS Dumb-Buffer Fallback (`imx-drm` + `panel-lvds`).
//!
//! Primary UI runs exclusively on Vivante GC2000 `etnaviv` GLES2 (`greenlight-kodo`). This lean
//! dumb-buffer fallback activates only if GLES2 initialization fails:
//! - Sole DRM Master discovered dynamically across `/dev/dri/card0..=card7` (never hardcodes card0).
//! - Double-buffered write-combined CMA XRGB8888 dumb buffers with `DRM_IOCTL_MODE_PAGE_FLIP` and
//!   `SETCRTC` fallback — zero heap scratch buffers, zero legacy CPU UI or font code.
//! - Unconditional `0 ms` FMVSS 111 Backup Camera live frame scanout (pure `#000000` black when no
//!   CVBS signal is locked — never synthetic/demo imagery) and live CarPlay SHM passthrough.

use crate::health::DaemonHealthGate;
use crate::kodo_host::kodo_frame_to_active_view;
use greenlight_compositor::ui::{ActiveView, HardwareStatus, SCREEN_H, SCREEN_W};
use greenlight_kodo::state::KodoEngine;
use std::fs::{File, OpenOptions};
use std::os::unix::io::{AsRawFd, RawFd};
use std::ptr;
use std::sync::Mutex;
use std::thread;
use std::time::{Duration, Instant};

// Exact ARMv7 / Linux UAPI DRM ioctl numbers (verified against linux-7.3.7 UAPI headers)
const DRM_IOCTL_MODE_GETRESOURCES: libc::c_ulong = 0xc040_64a0;
const DRM_IOCTL_MODE_SETCRTC: libc::c_ulong = 0xc068_64a2;
const DRM_IOCTL_MODE_GETENCODER: libc::c_ulong = 0xc014_64a6;
const DRM_IOCTL_MODE_GETCONNECTOR: libc::c_ulong = 0xc050_64a7;
const DRM_IOCTL_MODE_RMFB: libc::c_ulong = 0xc004_64af;
const DRM_IOCTL_MODE_PAGE_FLIP: libc::c_ulong = 0xc018_64b0;
const DRM_IOCTL_MODE_CREATE_DUMB: libc::c_ulong = 0xc020_64b2;
const DRM_IOCTL_MODE_MAP_DUMB: libc::c_ulong = 0xc010_64b3;
const DRM_IOCTL_MODE_DESTROY_DUMB: libc::c_ulong = 0xc004_64b4;
const DRM_IOCTL_MODE_ADDFB2: libc::c_ulong = 0xc068_64b8;

const DRM_MODE_PAGE_FLIP_EVENT: u32 = 0x01;
const DRM_MODE_CONNECTED: u32 = 1;
const DRM_MODE_CONNECTOR_LVDS: u32 = 7;
const DRM_FORMAT_XRGB8888: u32 = 0x3432_5258; // 'XR24'

#[repr(C)]
#[derive(Default)]
struct DrmModeCardRes {
    fb_id_ptr: u64,
    crtc_id_ptr: u64,
    connector_id_ptr: u64,
    encoder_id_ptr: u64,
    count_fbs: u32,
    count_crtcs: u32,
    count_connectors: u32,
    count_encoders: u32,
    min_width: u32,
    max_width: u32,
    min_height: u32,
    max_height: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct DrmModeModeInfo {
    clock: u32,
    hdisplay: u16,
    hsync_start: u16,
    hsync_end: u16,
    htotal: u16,
    hskew: u16,
    vdisplay: u16,
    vsync_start: u16,
    vsync_end: u16,
    vtotal: u16,
    vscan: u16,
    vrefresh: u32,
    flags: u32,
    type_: u32,
    name: [u8; 32],
}

impl Default for DrmModeModeInfo {
    fn default() -> Self {
        unsafe { std::mem::zeroed() }
    }
}

#[repr(C)]
#[derive(Default)]
struct DrmModeGetConnector {
    encoders_ptr: u64,
    modes_ptr: u64,
    props_ptr: u64,
    prop_values_ptr: u64,
    count_modes: u32,
    count_props: u32,
    count_encoders: u32,
    encoder_id: u32,
    connector_id: u32,
    connector_type: u32,
    connector_type_id: u32,
    connection: u32,
    mm_width: u32,
    mm_height: u32,
    subpixel: u32,
    pad: u32,
}

#[repr(C)]
#[derive(Default)]
struct DrmModeGetEncoder {
    encoder_id: u32,
    encoder_type: u32,
    crtc_id: u32,
    possible_crtcs: u32,
    possible_clones: u32,
}

#[repr(C)]
#[derive(Default)]
struct DrmModeCrtc {
    set_connectors_ptr: u64,
    count_connectors: u32,
    crtc_id: u32,
    fb_id: u32,
    x: u32,
    y: u32,
    gamma_size: u32,
    mode_valid: u32,
    mode: DrmModeModeInfo,
}

#[repr(C)]
#[derive(Default)]
struct DrmModeCreateDumb {
    height: u32,
    width: u32,
    bpp: u32,
    flags: u32,
    handle: u32,
    pitch: u32,
    size: u64,
}

#[repr(C)]
#[derive(Default)]
struct DrmModeMapDumb {
    handle: u32,
    pad: u32,
    offset: u64,
}

#[repr(C)]
#[derive(Default)]
struct DrmModeDestroyDumb {
    handle: u32,
}

#[repr(C)]
#[derive(Default)]
struct DrmModeFbCmd2 {
    fb_id: u32,
    width: u32,
    height: u32,
    pixel_format: u32,
    flags: u32,
    handles: [u32; 4],
    pitches: [u32; 4],
    offsets: [u32; 4],
    modifier: [u64; 4],
}

#[repr(C)]
#[derive(Default)]
struct DrmModeCrtcPageFlip {
    crtc_id: u32,
    fb_id: u32,
    flags: u32,
    reserved: u32,
    user_data: u64,
}

fn drm_ioctl<T>(fd: RawFd, req: libc::c_ulong, arg: &mut T) -> Result<(), std::io::Error> {
    loop {
        if unsafe { libc::ioctl(fd, req as _, arg as *mut T) } == 0 {
            return Ok(());
        }
        let err = std::io::Error::last_os_error();
        if matches!(err.raw_os_error(), Some(libc::EINTR | libc::EAGAIN)) {
            continue;
        }
        return Err(err);
    }
}

struct DumbBuffer {
    handle: u32,
    fb_id: u32,
    pitch: u32,
    size: usize,
    map: *mut u32,
}

pub struct DrmDisplay {
    file: File,
    crtc_id: u32,
    connector_id: u32,
    mode: DrmModeModeInfo,
    buffers: [DumbBuffer; 2],
    front: usize,
    flip_pending: bool,
}

// SAFETY: `DrmDisplay` owns its DRM fd and CMA mmap pointers and stays on the UI compositor thread.
unsafe impl Send for DrmDisplay {}

impl DrmDisplay {
    fn pick_crtc(fd: RawFd, conn: &DrmModeGetConnector, encs: &[u32], crtcs: &[u32]) -> u32 {
        let try_enc = |eid: u32| -> Option<u32> {
            let mut enc = DrmModeGetEncoder {
                encoder_id: eid,
                ..Default::default()
            };
            drm_ioctl(fd, DRM_IOCTL_MODE_GETENCODER, &mut enc).ok()?;
            if enc.crtc_id != 0 {
                return Some(enc.crtc_id);
            }
            crtcs
                .iter()
                .enumerate()
                .find(|(idx, _)| (enc.possible_crtcs & (1u32 << idx)) != 0)
                .map(|(_, &cr)| cr)
        };

        if conn.encoder_id != 0
            && let Some(cr) = try_enc(conn.encoder_id)
        {
            return cr;
        }
        let enc_count = (conn.count_encoders as usize).min(encs.len());
        for &eid in &encs[..enc_count] {
            if eid != 0
                && let Some(cr) = try_enc(eid)
            {
                return cr;
            }
        }
        crtcs.first().copied().unwrap_or(0)
    }

    /// Probe a single `/dev/dri/cardN` node for connected KMS display outputs, preferring LVDS.
    fn probe_kms_node(card_path: &str) -> Option<(File, bool, u32, u32, DrmModeModeInfo)> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(card_path)
            .ok()?;
        let fd = file.as_raw_fd();

        let mut res = DrmModeCardRes::default();
        drm_ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res).ok()?;
        if res.count_connectors == 0 || res.count_crtcs == 0 {
            return None;
        }
        let mut crtcs = vec![0u32; res.count_crtcs as usize];
        let mut connectors = vec![0u32; res.count_connectors as usize];
        let mut encoders = vec![0u32; res.count_encoders.max(1) as usize];
        let mut fbs = vec![0u32; res.count_fbs.max(1) as usize];
        res.crtc_id_ptr = crtcs.as_mut_ptr() as u64;
        res.connector_id_ptr = connectors.as_mut_ptr() as u64;
        res.encoder_id_ptr = encoders.as_mut_ptr() as u64;
        res.fb_id_ptr = fbs.as_mut_ptr() as u64;
        drm_ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &mut res).ok()?;
        crtcs.truncate(res.count_crtcs as usize);
        connectors.truncate(res.count_connectors as usize);

        let mut best: Option<(bool, u32, u32, DrmModeModeInfo)> = None;
        for &cid in &connectors {
            let mut conn = DrmModeGetConnector {
                connector_id: cid,
                ..Default::default()
            };
            if drm_ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &mut conn).is_err()
                || conn.connection != DRM_MODE_CONNECTED
                || conn.count_modes == 0
            {
                continue;
            }
            let mut modes = vec![DrmModeModeInfo::default(); conn.count_modes as usize];
            let mut encs = vec![0u32; conn.count_encoders.max(1) as usize];
            let mut props = vec![0u32; conn.count_props.max(1) as usize];
            let mut prop_vals = vec![0u64; conn.count_props.max(1) as usize];
            conn.modes_ptr = modes.as_mut_ptr() as u64;
            conn.encoders_ptr = encs.as_mut_ptr() as u64;
            conn.props_ptr = props.as_mut_ptr() as u64;
            conn.prop_values_ptr = prop_vals.as_mut_ptr() as u64;
            if drm_ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &mut conn).is_err() {
                continue;
            }
            let chosen_crtc = Self::pick_crtc(fd, &conn, &encs, &crtcs);
            if chosen_crtc == 0 {
                continue;
            }
            let is_lvds = conn.connector_type == DRM_MODE_CONNECTOR_LVDS;
            let cand = (is_lvds, cid, chosen_crtc, modes[0]);
            if is_lvds {
                best = Some(cand);
                break;
            } else if best.is_none() {
                best = Some(cand);
            }
        }
        let (is_lvds, connector_id, chosen_crtc, chosen_mode) = best?;
        Some((file, is_lvds, connector_id, chosen_crtc, chosen_mode))
    }

    /// Resolve optional `$MZD_DRM_DEVICE` (must be a clean `/dev/dri/cardN` char device).
    fn env_drm_device() -> Option<String> {
        let dev = std::env::var(mzd_protocol::ENV_DRM_DEVICE).ok()?;
        let trimmed = dev.trim();
        if trimmed.starts_with("/dev/dri/card") && !trimmed.contains("..") {
            Some(trimmed.to_string())
        } else {
            None
        }
    }

    /// Open `$MZD_DRM_DEVICE` when exported by `mzd-kit`, falling back to a dynamic scan of
    /// `/dev/dri/card0..=card7` (skipping 0-connector render nodes and preferring connected LVDS
    /// `imx-drm`, retrying up to 1000 ms for async driver probe).
    pub fn open() -> Option<Self> {
        let env_dev = Self::env_drm_device();
        let t0 = Instant::now();
        let (card_path, file, connector_id, chosen_crtc, chosen_mode) = loop {
            if let Some(ref path) = env_dev
                && let Some((f, _is_lvds, cid, crtc, mode)) = Self::probe_kms_node(path)
            {
                break (path.clone(), f, cid, crtc, mode);
            }
            let mut fallback = None;
            let mut found_lvds = None;
            for idx in 0..8usize {
                let path = format!("/dev/dri/card{idx}");
                if let Some((f, is_lvds, cid, crtc, mode)) = Self::probe_kms_node(&path) {
                    if is_lvds {
                        found_lvds = Some((path, f, cid, crtc, mode));
                        break;
                    } else if fallback.is_none() {
                        fallback = Some((path, f, cid, crtc, mode));
                    }
                }
            }
            if let Some(hit) = found_lvds.or(fallback) {
                break hit;
            }
            if t0.elapsed() >= Duration::from_millis(1_000) {
                return None;
            }
            thread::sleep(Duration::from_millis(25));
        };
        let fd = file.as_raw_fd();

        let b0 = Self::create_dumb_buffer(fd, SCREEN_W as u32, SCREEN_H as u32)?;
        let Some(b1) = Self::create_dumb_buffer(fd, SCREEN_W as u32, SCREEN_H as u32) else {
            Self::destroy_dumb_buffer(fd, &b0);
            return None;
        };

        let mut conn_arr = [connector_id];
        let mut set_crtc = DrmModeCrtc {
            set_connectors_ptr: conn_arr.as_mut_ptr() as u64,
            count_connectors: 1,
            crtc_id: chosen_crtc,
            fb_id: b0.fb_id,
            mode_valid: 1,
            mode: chosen_mode,
            ..Default::default()
        };
        if let Err(e) = drm_ioctl(fd, DRM_IOCTL_MODE_SETCRTC, &mut set_crtc) {
            gl_warn!("DRM_SETCRTC_ERR: {e}");
            Self::destroy_dumb_buffer(fd, &b1);
            Self::destroy_dumb_buffer(fd, &b0);
            return None;
        }

        gl_log!(
            "GREENLIGHT_DRM_READY: {} crtc={} conn={} mode={}x{}@{}Hz fb=[{},{}]",
            card_path,
            chosen_crtc,
            connector_id,
            chosen_mode.hdisplay,
            chosen_mode.vdisplay,
            chosen_mode.vrefresh,
            b0.fb_id,
            b1.fb_id
        );

        Some(Self {
            file,
            crtc_id: chosen_crtc,
            connector_id,
            mode: chosen_mode,
            buffers: [b0, b1],
            front: 0,
            flip_pending: false,
        })
    }

    fn create_dumb_buffer(fd: RawFd, width: u32, height: u32) -> Option<DumbBuffer> {
        let mut create = DrmModeCreateDumb {
            height,
            width,
            bpp: 32,
            ..Default::default()
        };
        drm_ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &mut create).ok()?;

        let mut addfb = DrmModeFbCmd2 {
            width,
            height,
            pixel_format: DRM_FORMAT_XRGB8888,
            handles: [create.handle, 0, 0, 0],
            pitches: [create.pitch, 0, 0, 0],
            ..Default::default()
        };
        drm_ioctl(fd, DRM_IOCTL_MODE_ADDFB2, &mut addfb).ok()?;

        let mut map_req = DrmModeMapDumb {
            handle: create.handle,
            ..Default::default()
        };
        drm_ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &mut map_req).ok()?;

        let map = unsafe {
            libc::mmap(
                ptr::null_mut(),
                create.size as usize,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                map_req.offset as libc::off_t,
            )
        };
        if map == libc::MAP_FAILED {
            return None;
        }
        unsafe {
            ptr::write_bytes(map as *mut u8, 0, create.size as usize);
        }

        Some(DumbBuffer {
            handle: create.handle,
            fb_id: addfb.fb_id,
            pitch: create.pitch,
            size: create.size as usize,
            map: map as *mut u32,
        })
    }

    fn destroy_dumb_buffer(fd: RawFd, buf: &DumbBuffer) {
        if !buf.map.is_null() {
            unsafe {
                libc::munmap(buf.map as *mut libc::c_void, buf.size);
            }
        }
        let mut fb_id = buf.fb_id;
        let _ = drm_ioctl(fd, DRM_IOCTL_MODE_RMFB, &mut fb_id);
        let mut destroy = DrmModeDestroyDumb { handle: buf.handle };
        let _ = drm_ioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &mut destroy);
    }

    pub fn wait_flip_complete(&mut self) {
        if !self.flip_pending {
            return;
        }
        let fd = self.file.as_raw_fd();
        let mut pfd = libc::pollfd {
            fd,
            events: libc::POLLIN,
            revents: 0,
        };
        if unsafe { libc::poll(&mut pfd, 1, 50) } > 0 && (pfd.revents & libc::POLLIN) != 0 {
            let mut ev_buf = [0u8; 256];
            let _ =
                unsafe { libc::read(fd, ev_buf.as_mut_ptr() as *mut libc::c_void, ev_buf.len()) };
        }
        self.flip_pending = false;
    }

    fn submit_back_buffer(&mut self, back: usize) {
        let fb_id = self.buffers[back].fb_id;
        let mut flip = DrmModeCrtcPageFlip {
            crtc_id: self.crtc_id,
            fb_id,
            flags: DRM_MODE_PAGE_FLIP_EVENT,
            reserved: 0,
            user_data: back as u64,
        };
        if drm_ioctl(self.file.as_raw_fd(), DRM_IOCTL_MODE_PAGE_FLIP, &mut flip).is_ok() {
            self.front = back;
            self.flip_pending = true;
        } else {
            let mut conn_arr = [self.connector_id];
            let mut set_crtc = DrmModeCrtc {
                set_connectors_ptr: conn_arr.as_mut_ptr() as u64,
                count_connectors: 1,
                crtc_id: self.crtc_id,
                fb_id,
                mode_valid: 1,
                mode: self.mode,
                ..Default::default()
            };
            let _ = drm_ioctl(self.file.as_raw_fd(), DRM_IOCTL_MODE_SETCRTC, &mut set_crtc);
            self.front = back;
        }
    }

    pub fn present_words(&mut self, src: &[u32]) {
        if src.len() < SCREEN_W * SCREEN_H {
            return;
        }
        self.wait_flip_complete();
        let back = 1 - self.front;
        let dst_buf = &self.buffers[back];
        let row_bytes = SCREEN_W * 4;
        if (dst_buf.pitch as usize) < row_bytes
            || dst_buf.size < SCREEN_H.saturating_mul(dst_buf.pitch as usize)
        {
            return;
        }
        unsafe {
            if dst_buf.pitch as usize == row_bytes {
                ptr::copy_nonoverlapping(src.as_ptr(), dst_buf.map, SCREEN_W * SCREEN_H);
            } else {
                let dst_bytes = dst_buf.map as *mut u8;
                let src_bytes = src.as_ptr() as *const u8;
                for y in 0..SCREEN_H {
                    ptr::copy_nonoverlapping(
                        src_bytes.add(y * row_bytes),
                        dst_bytes.add(y * dst_buf.pitch as usize),
                        row_bytes,
                    );
                }
            }
        }
        self.submit_back_buffer(back);
    }

    /// Clear the back CMA dumb buffer directly to pure `#000000` black and page-flip
    /// (zero intermediate heap scratch allocation).
    pub fn present_black(&mut self) {
        self.wait_flip_complete();
        let back = 1 - self.front;
        let dst_buf = &self.buffers[back];
        unsafe {
            ptr::write_bytes(dst_buf.map as *mut u8, 0, dst_buf.size);
        }
        self.submit_back_buffer(back);
    }
}

impl Drop for DrmDisplay {
    fn drop(&mut self) {
        self.wait_flip_complete();
        let fd = self.file.as_raw_fd();
        for buf in &self.buffers {
            Self::destroy_dumb_buffer(fd, buf);
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum FallbackFrame {
    None,
    Black,
    Camera,
    CarPlay,
}

/// Lean FMVSS 111 emergency CPU DRM/KMS dumb-buffer fallback driven by the unified supervisor loop
/// if Vivante GC2000 `etnaviv` GLES2 is unavailable.
pub struct CpuDrmDisplay {
    drm: Option<DrmDisplay>,
    last_frame: FallbackFrame,
}

pub struct CpuPresentArgs<'a> {
    pub engine: &'a KodoEngine,
    pub rev_hw: bool,
    pub now_live_cp: bool,
    pub carplay_live: bool,
    pub shm_carplay_live: bool,
    pub proj_frame_updated: bool,
    pub proj_buf: &'a [u32],
    pub cam_live: bool,
    pub cam_buf: &'a [u32],
    pub ui_status: &'a Mutex<HardwareStatus>,
    pub dt: f32,
    pub frame_start: Instant,
}

impl CpuDrmDisplay {
    pub fn open(
        _engine: &KodoEngine,
        _init_rev: bool,
        _ui_status: &Mutex<HardwareStatus>,
        health_gate: &mut DaemonHealthGate,
    ) -> Self {
        let mut drm = DrmDisplay::open();
        let last_frame = if let Some(ref mut disp) = drm {
            disp.present_black();
            health_gate.mark_drm_painted("cpu_drm");
            gl_log!("GREENLIGHT_UI_PAINTED_800x480_DRM");
            FallbackFrame::Black
        } else {
            gl_warn!("GREENLIGHT_DRM_OPEN_ERR: KMS display node unavailable");
            FallbackFrame::None
        };
        Self { drm, last_frame }
    }

    pub fn set_measured_fps(&mut self, _fps: f32) {}

    pub fn present_frame(&mut self, args: CpuPresentArgs<'_>) -> bool {
        let _ = (args.dt, args.carplay_live, args.ui_status);
        let rendered_view = kodo_frame_to_active_view(args.engine, args.rev_hw);
        let frame_pixels = SCREEN_W * SCREEN_H;

        let mut presented = false;
        if let Some(ref mut d) = self.drm {
            match rendered_view {
                ActiveView::BackupCamera => {
                    if args.cam_live && args.cam_buf.len() >= frame_pixels {
                        d.present_words(args.cam_buf);
                        self.last_frame = FallbackFrame::Camera;
                        presented = true;
                    } else if self.last_frame != FallbackFrame::Black {
                        d.present_black();
                        self.last_frame = FallbackFrame::Black;
                        presented = true;
                    }
                }
                ActiveView::CarPlay
                    if args.now_live_cp
                        && args.shm_carplay_live
                        && args.proj_buf.len() >= frame_pixels =>
                {
                    if args.proj_frame_updated || self.last_frame != FallbackFrame::CarPlay {
                        d.present_words(args.proj_buf);
                        self.last_frame = FallbackFrame::CarPlay;
                        presented = true;
                    }
                }
                _ => {
                    if self.last_frame != FallbackFrame::Black {
                        d.present_black();
                        self.last_frame = FallbackFrame::Black;
                        presented = true;
                    }
                }
            }
        }

        let elapsed = args.frame_start.elapsed();
        let target = Duration::from_micros(16_667);
        if elapsed < target {
            thread::sleep(target - elapsed);
        }
        presented
    }
}
