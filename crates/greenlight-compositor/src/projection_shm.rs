//! Zero-copy shared-memory projection surface (`/dev/shm/greenlight-projection.bgra`).
//!
//! Pluggable `ProjectionProvider` daemons (Wireless/Wired CarPlay, Android Auto) decode
//! H.264 frames into this shared BGRA8888 surface and bump `frame_seq`. `greenlightd`
//! composites it seamlessly at 60 fps while guaranteeing that Reverse Backup Camera
//! ALWAYS wins unconditionally!

pub const PROJECTION_SHM_PATH: &str = "/dev/shm/greenlight-projection.bgra";
pub const PROJECTION_MAGIC: u32 = 0x474C_5052; // "GLPR"
pub const PROJECTION_HEADER_BYTES: usize = 64;
pub const PROJECTION_W: usize = 800;
pub const PROJECTION_H: usize = 480;
pub const PROJECTION_FRAME_BYTES: usize = PROJECTION_W * PROJECTION_H * 4;
pub const PROJECTION_SHM_TOTAL_BYTES: usize = PROJECTION_HEADER_BYTES + PROJECTION_FRAME_BYTES;

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct ProjectionHeader {
    pub magic: u32,
    pub active: u32,      // 1 = live projection streaming, 0 = disconnected/idle
    pub frame_seq: u32,   // incremented after each complete 800x480 BGRA frame write
    pub width: u32,
    pub height: u32,
    pub fps_x10: u32,
    pub provider_kind: u32, // 1 = CarPlay, 2 = Android Auto
    pub reserved: [u32; 9],
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::*;
    use std::fs::OpenOptions;
    use std::os::unix::io::AsRawFd;
    use std::sync::atomic::{fence, Ordering};

    pub struct ProjectionShmReader {
        ptr: *mut u8,
        len: usize,
    }

    // SAFETY: Shared projection memory mapping (header reserved[0] holds demand flag).
    unsafe impl Send for ProjectionShmReader {}

    impl ProjectionShmReader {
        pub fn open_or_create(path: &str) -> std::io::Result<Self> {
            let f = OpenOptions::new()
                .read(true)
                .write(true)
                .create(true)
                .truncate(false)
                .open(path)?;
            f.set_len(PROJECTION_SHM_TOTAL_BYTES as u64)?;
            let ptr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    PROJECTION_SHM_TOTAL_BYTES,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    f.as_raw_fd(),
                    0,
                )
            };
            if ptr == libc::MAP_FAILED {
                return Err(std::io::Error::last_os_error());
            }
            Ok(Self {
                ptr: ptr as *mut u8,
                len: PROJECTION_SHM_TOTAL_BYTES,
            })
        }

        pub fn set_demand(&self, needed: bool) {
            unsafe {
                let hdr = self.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(&mut (*hdr).reserved[0], u32::from(needed));
            }
            fence(Ordering::Release);
        }

        /// Signal projection decoder whether it may render directly into FB page 0 (`0x18000000`).
        /// Always cleared immediately to `false` on Reverse, Home, Settings, or dimming!
        pub fn set_direct_fb(&self, allowed: bool) {
            unsafe {
                let hdr = self.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(&mut (*hdr).reserved[1], u32::from(allowed));
            }
            fence(Ordering::Release);
        }

        pub fn header(&self) -> ProjectionHeader {
            fence(Ordering::Acquire);
            unsafe { std::ptr::read_volatile(self.ptr as *const ProjectionHeader) }
        }

        pub fn is_active(&self) -> bool {
            let h = self.header();
            h.magic == PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0
        }

        /// Direct read-only pointer to the 800x480 BGRA pixel buffer in SHM (zero intermediate copy!).
        pub fn pixels_ptr(&self) -> *const u32 {
            unsafe { self.ptr.add(PROJECTION_HEADER_BYTES) as *const u32 }
        }

        /// Copy the latest live 800x480 BGRA frame into `dst`. Returns `Some(seq)` if active.
        pub fn copy_frame_if_active(&self, dst: &mut [u32]) -> Option<u32> {
            let h = self.header();
            if h.magic != PROJECTION_MAGIC || h.active != 1 || h.frame_seq == 0 {
                return None;
            }
            let n = dst.len().min(PROJECTION_W * PROJECTION_H);
            unsafe {
                let src = self.ptr.add(PROJECTION_HEADER_BYTES) as *const u32;
                std::ptr::copy_nonoverlapping(src, dst.as_mut_ptr(), n);
            }
            fence(Ordering::Acquire);
            Some(h.frame_seq)
        }
    }

    impl Drop for ProjectionShmReader {
        fn drop(&mut self) {
            unsafe {
                libc::munmap(self.ptr as *mut libc::c_void, self.len);
            }
        }
    }
}
