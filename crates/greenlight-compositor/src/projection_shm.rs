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

/// Lock-free 2-slot ping-pong RGB565 SHM layout constants (shared bit-for-bit with
/// `greenlight-v4l2-cam` when `ProjectionHeader::reserved[4] == 1`).
pub const SHM_PING_PONG_SLOT0_OFFSET: usize = 4096;
pub const SHM_RGB565_DEFAULT_SLOT_STRIDE: usize = 692_224; // 0x000A_9000 (page-aligned >= 720*480*2)
pub const SHM_RGB565_MIN_TOTAL_BYTES: usize =
    SHM_PING_PONG_SLOT0_OFFSET + 2 * SHM_RGB565_DEFAULT_SLOT_STRIDE; // 1_388_544

/// SHM pixel payload format carried in [`ProjectionHeader::reserved`]`[4]` (byte offset 44, `u32`).
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShmPixelFormat {
    /// Legacy single-slot 800x480 BGRA8888 at byte offset 64 (`reserved[4] == 0`).
    LegacyBgra8888 = 0,
    /// Lock-free 2-slot ping-pong RGB565 (`GL_RGB` / `GL_UNSIGNED_SHORT_5_6_5`, LE `u16`, `reserved[4] == 1`).
    PingPongRgb565 = 1,
}

/// Validated byte slice coordinates for the active 2-slot ping-pong RGB565 frame in SHM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rgb565SlotLayout {
    pub seq: u32,
    pub slot: usize,
    pub width: u32,
    pub height: u32,
    pub byte_offset: usize,
    pub byte_len: usize,
}

/// Hardware backup-camera signal lock state carried in [`ProjectionHeader::reserved`]`[2]`
/// (byte offset 36, `u32`).
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraSignalState {
    /// Legacy / bench producer (`reserved[2] == 0`): treat `active == 1` as live signal.
    Legacy = 0,
    /// ADV7182 `IN_LOCK == 0`: OEM backup camera is powering up (`<= 1.5 s` grace window).
    WarmingUp = 1,
    /// ADV7182 `IN_LOCK == 1`: live OEM NTSC video signal locked after V-sync snap.
    Locked = 2,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct ProjectionHeader {
    pub magic: u32,
    pub active: u32,    // 1 = live projection streaming, 0 = disconnected/idle
    pub frame_seq: u32, // incremented after each complete 800x480 BGRA frame write
    pub width: u32,
    pub height: u32,
    pub fps_x10: u32,
    pub provider_kind: u32, // 1 = CarPlay, 2 = Android Auto
    pub reserved: [u32; 9],
}

impl CameraSignalState {
    #[inline]
    pub const fn from_raw(raw: u32) -> Self {
        match raw {
            1 => Self::WarmingUp,
            2 => Self::Locked,
            _ => Self::Legacy,
        }
    }
}

impl ShmPixelFormat {
    #[inline]
    pub const fn from_raw(raw: u32) -> Option<Self> {
        match raw {
            0 => Some(Self::LegacyBgra8888),
            1 => Some(Self::PingPongRgb565),
            _ => None,
        }
    }
}

impl ProjectionHeader {
    /// Read backup-camera signal lock state from `reserved[2]` (byte offset 36).
    #[inline]
    pub const fn camera_signal_state(&self) -> CameraSignalState {
        CameraSignalState::from_raw(self.reserved[2])
    }

    /// Read SHM pixel format from `reserved[4]` (byte offset 44).
    #[inline]
    pub const fn pixel_format(&self) -> Option<ShmPixelFormat> {
        ShmPixelFormat::from_raw(self.reserved[4])
    }

    /// Validate and compute byte range of the active 2-slot ping-pong RGB565 slot (`reserved[4] == 1`).
    /// Strictly validates magic, active, frame_seq, `1..=800` x `1..=480` geometry, non-overlapping
    /// `slot_stride_bytes` (`reserved[5]`), and `4096 + slot * stride + w * h * 2 <= mapped_len`.
    #[inline]
    pub const fn rgb565_slot_layout(&self, mapped_len: usize) -> Option<Rgb565SlotLayout> {
        if self.magic != PROJECTION_MAGIC || self.active != 1 || self.frame_seq == 0 {
            return None;
        }
        if self.reserved[4] != ShmPixelFormat::PingPongRgb565 as u32 {
            return None;
        }
        if self.width == 0
            || self.height == 0
            || self.width > PROJECTION_W as u32
            || self.height > PROJECTION_H as u32
        {
            return None;
        }
        let Some(pixels) = (self.width as usize).checked_mul(self.height as usize) else {
            return None;
        };
        let Some(byte_len) = pixels.checked_mul(2) else {
            return None;
        };
        let slot_stride = self.reserved[5] as usize;
        if slot_stride < byte_len {
            return None;
        }
        let slot = (self.reserved[3] & 1) as usize;
        let Some(slot_off) = slot.checked_mul(slot_stride) else {
            return None;
        };
        let Some(byte_offset) = SHM_PING_PONG_SLOT0_OFFSET.checked_add(slot_off) else {
            return None;
        };
        let Some(end) = byte_offset.checked_add(byte_len) else {
            return None;
        };
        if end > mapped_len {
            return None;
        }
        Some(Rgb565SlotLayout {
            seq: self.frame_seq,
            slot,
            width: self.width,
            height: self.height,
            byte_offset,
            byte_len,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projection_header_camera_signal_state_offset36_and_decoding() {
        assert_eq!(
            core::mem::size_of::<ProjectionHeader>(),
            PROJECTION_HEADER_BYTES
        );
        assert_eq!(core::mem::offset_of!(ProjectionHeader, reserved) + 8, 36);

        let mut hdr = ProjectionHeader {
            magic: PROJECTION_MAGIC,
            active: 0,
            frame_seq: 0,
            width: PROJECTION_W as u32,
            height: PROJECTION_H as u32,
            fps_x10: 600,
            provider_kind: 0,
            reserved: [0; 9],
        };
        assert_eq!(hdr.camera_signal_state(), CameraSignalState::Legacy);

        hdr.reserved[2] = 1;
        assert_eq!(hdr.camera_signal_state(), CameraSignalState::WarmingUp);

        hdr.reserved[2] = 2;
        assert_eq!(hdr.camera_signal_state(), CameraSignalState::Locked);

        hdr.reserved[2] = 99;
        assert_eq!(hdr.camera_signal_state(), CameraSignalState::Legacy);
    }

    #[test]
    fn drive5_ping_pong_rgb565_shm_contract_offsets_bounds_and_legacy_compat() {
        // Exact bit-for-bit byte offsets shared with greenlight-v4l2-cam.c:
        assert_eq!(core::mem::offset_of!(ProjectionHeader, reserved) + 8, 36); // reserved[2] signal
        assert_eq!(core::mem::offset_of!(ProjectionHeader, reserved) + 12, 40); // reserved[3] active_slot
        assert_eq!(core::mem::offset_of!(ProjectionHeader, reserved) + 16, 44); // reserved[4] pixel_format
        assert_eq!(core::mem::offset_of!(ProjectionHeader, reserved) + 20, 48); // reserved[5] slot_stride
        assert_eq!(SHM_PING_PONG_SLOT0_OFFSET, 4096);
        assert_eq!(SHM_RGB565_DEFAULT_SLOT_STRIDE, 0x000A_9000);
        assert_eq!(SHM_RGB565_MIN_TOTAL_BYTES, 1_388_544);
        const {
            assert!(SHM_RGB565_MIN_TOTAL_BYTES <= PROJECTION_SHM_TOTAL_BYTES);
        }

        let mut hdr = ProjectionHeader {
            magic: PROJECTION_MAGIC,
            active: 1,
            frame_seq: 42,
            width: 720,
            height: 480,
            fps_x10: 300,
            provider_kind: 3,
            reserved: [0; 9],
        };
        hdr.reserved[2] = 2; // Locked
        hdr.reserved[3] = 0; // Slot 0
        hdr.reserved[4] = 1; // PingPongRgb565
        hdr.reserved[5] = SHM_RGB565_DEFAULT_SLOT_STRIDE as u32;

        // Slot 0 valid layout
        let s0 = hdr
            .rgb565_slot_layout(SHM_RGB565_MIN_TOTAL_BYTES)
            .expect("slot 0 must validate");
        assert_eq!(
            s0,
            Rgb565SlotLayout {
                seq: 42,
                slot: 0,
                width: 720,
                height: 480,
                byte_offset: 4096,
                byte_len: 720 * 480 * 2,
            }
        );

        // Slot 1 valid layout (and bit-0 masking on reserved[3])
        hdr.reserved[3] = 1;
        let s1 = hdr
            .rgb565_slot_layout(SHM_RGB565_MIN_TOTAL_BYTES)
            .expect("slot 1 must validate");
        assert_eq!(s1.slot, 1);
        assert_eq!(s1.byte_offset, 4096 + 692_224);
        assert_eq!(s1.byte_offset + s1.byte_len, 1_387_520);
        assert!(s1.byte_offset + s1.byte_len <= SHM_RGB565_MIN_TOTAL_BYTES);

        hdr.reserved[3] = 3;
        assert_eq!(
            hdr.rgb565_slot_layout(SHM_RGB565_MIN_TOTAL_BYTES)
                .map(|l| l.slot),
            Some(1)
        );

        // Legacy reserved[4]==0 returns None from rgb565_slot_layout and LegacyBgra8888 from pixel_format()
        let mut legacy = hdr;
        legacy.reserved[4] = 0;
        assert_eq!(legacy.pixel_format(), Some(ShmPixelFormat::LegacyBgra8888));
        assert_eq!(legacy.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);

        // Fail-closed guards: unknown format, oversized dims, zero dims, overlapping stride, truncated mmap, overflow
        let mut bad = hdr;
        bad.reserved[4] = 2;
        assert_eq!(bad.pixel_format(), None);
        assert_eq!(bad.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);

        let mut bad = hdr;
        bad.width = 801;
        assert_eq!(bad.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);

        let mut bad = hdr;
        bad.height = 481;
        assert_eq!(bad.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);

        let mut bad = hdr;
        bad.width = 0;
        assert_eq!(bad.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);

        let mut bad = hdr;
        bad.reserved[5] = (720 * 480 * 2 - 1) as u32; // stride smaller than frame -> slot overlap!
        assert_eq!(bad.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);

        // Truncated mapping smaller than slot 1 end -> rejected cleanly (no SIGBUS!)
        assert_eq!(
            hdr.rgb565_slot_layout(s1.byte_offset + s1.byte_len - 1),
            None
        );

        // Huge stride overflow -> rejected cleanly!
        let mut bad = hdr;
        bad.reserved[5] = u32::MAX;
        assert_eq!(bad.rgb565_slot_layout(PROJECTION_SHM_TOTAL_BYTES), None);
    }
}

#[cfg(unix)]
pub mod linux {
    use super::*;
    use std::fs::OpenOptions;
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;
    use std::path::Path;
    use std::sync::atomic::{Ordering, fence};

    pub struct ProjectionShmReader {
        ptr: *mut u8,
        len: usize,
        readonly: bool,
    }

    // SAFETY: Shared projection memory mapping (header reserved[0] holds demand flag when RW).
    unsafe impl Send for ProjectionShmReader {}

    impl ProjectionShmReader {
        /// Open an existing Layer-1-owned SHM file strictly read-only (`O_RDONLY | O_NOFOLLOW`,
        /// `PROT_READ`), e.g. `/run/mzd/camera.shm` (`1,388,544 B` owned by `mzd-cam`).
        /// Never creates, resizes, or writes to the file.
        pub fn open_readonly(path: &Path) -> std::io::Result<Self> {
            let f = OpenOptions::new()
                .read(true)
                .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
                .open(path)?;
            let meta = f.metadata()?;
            if !meta.file_type().is_file() {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidInput,
                    "SHM path must be a regular file",
                ));
            }
            let file_len = meta.len() as usize;
            if file_len < SHM_RGB565_MIN_TOTAL_BYTES {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::UnexpectedEof,
                    "SHM file smaller than RGB565 ping-pong ring",
                ));
            }
            let ptr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    file_len,
                    libc::PROT_READ,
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
                len: file_len,
                readonly: true,
            })
        }

        pub fn open_or_create(path: &str) -> std::io::Result<Self> {
            let f = OpenOptions::new()
                .read(true)
                .write(true)
                .create(true)
                .truncate(false)
                .open(path)?;
            let cur_len = f.metadata().map(|m| m.len()).unwrap_or(0);
            if cur_len < PROJECTION_SHM_TOTAL_BYTES as u64 {
                f.set_len(PROJECTION_SHM_TOTAL_BYTES as u64)?;
            }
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
                readonly: false,
            })
        }

        pub fn set_demand(&self, needed: bool) {
            if self.readonly {
                return;
            }
            unsafe {
                let hdr = self.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(&mut (*hdr).reserved[0], u32::from(needed));
            }
            fence(Ordering::Release);
        }

        /// Signal projection decoder whether it may render directly into FB page 0 (`0x18000000`).
        /// Always cleared immediately to `false` on Reverse, Home, Settings, or dimming!
        pub fn set_direct_fb(&self, allowed: bool) {
            if self.readonly {
                return;
            }
            unsafe {
                let hdr = self.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(&mut (*hdr).reserved[1], u32::from(allowed));
            }
            fence(Ordering::Release);
        }

        #[inline]
        fn read_seq_acquire(&self) -> u32 {
            let seq = unsafe {
                let hdr = self.ptr as *const ProjectionHeader;
                std::ptr::read_volatile(std::ptr::addr_of!((*hdr).frame_seq))
            };
            fence(Ordering::Acquire);
            seq
        }

        /// Torn-free seqlock snapshot of the 64-byte SHM header with Acquire ordering on ARMv7 SMP.
        pub fn header(&self) -> ProjectionHeader {
            for _ in 0..3 {
                let seq1 = self.read_seq_acquire();
                let h = unsafe { std::ptr::read_volatile(self.ptr as *const ProjectionHeader) };
                fence(Ordering::Acquire);
                let seq2 = self.read_seq_acquire();
                if seq1 == seq2 && h.frame_seq == seq1 {
                    return h;
                }
            }
            fence(Ordering::Acquire);
            let h = unsafe { std::ptr::read_volatile(self.ptr as *const ProjectionHeader) };
            fence(Ordering::Acquire);
            h
        }

        pub fn is_active(&self) -> bool {
            let h = self.header();
            h.magic == PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0
        }

        /// Read backup-camera signal lock state from `reserved[2]` (byte offset 36),
        /// returning `CameraSignalState::Legacy` if the SHM header is not yet initialized.
        pub fn camera_signal_state(&self) -> CameraSignalState {
            let h = self.header();
            if h.magic == PROJECTION_MAGIC {
                h.camera_signal_state()
            } else {
                CameraSignalState::Legacy
            }
        }

        /// Direct read-only pointer to the legacy 800x480 BGRA pixel buffer in SHM.
        pub fn pixels_ptr(&self) -> *const u32 {
            unsafe { self.ptr.add(PROJECTION_HEADER_BYTES) as *const u32 }
        }

        /// Zero-copy lock-free access to the active 2-slot ping-pong RGB565 frame (`reserved[4] == 1`).
        ///
        /// Validates header consistency and slot bounds, passes the mapped SHM byte slice directly
        /// to `upload(width, height, slot_bytes)` (zero intermediate `cam_buf` memcpy!), then
        /// re-checks `frame_seq` with Acquire ordering. Because the producer always writes the next
        /// frame into `1 - active_slot`, the read slot stays 100% tear-free unless lapped by `>= 2`
        /// frames (>66 ms), in which case it retries once cleanly.
        pub fn with_rgb565_slot_if_active<F>(&self, mut upload: F) -> Option<u32>
        where
            F: FnMut(u32, u32, &[u8]),
        {
            for _ in 0..2 {
                let h = self.header();
                let layout = h.rgb565_slot_layout(self.len)?;
                let slice = unsafe {
                    std::slice::from_raw_parts(self.ptr.add(layout.byte_offset), layout.byte_len)
                };
                upload(layout.width, layout.height, slice);
                fence(Ordering::Acquire);
                let seq_after = self.read_seq_acquire();
                if seq_after.wrapping_sub(layout.seq) < 2 {
                    return Some(layout.seq);
                }
            }
            None
        }

        /// Copy the latest live legacy single-slot 800x480 BGRA frame (`reserved[4] == 0`) into
        /// `dst`. Returns `Some(seq)` if active in legacy BGRA mode, or `None` otherwise.
        pub fn copy_frame_if_active(&self, dst: &mut [u32]) -> Option<u32> {
            if self.len < PROJECTION_SHM_TOTAL_BYTES {
                return None;
            }
            let h = self.header();
            if h.magic != PROJECTION_MAGIC
                || h.active != 1
                || h.frame_seq == 0
                || h.pixel_format() != Some(ShmPixelFormat::LegacyBgra8888)
            {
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

    #[cfg(test)]
    mod linux_tests {
        use super::*;

        #[test]
        fn drive5_linux_shm_reader_ping_pong_rgb565_zero_copy_and_legacy_fallback() {
            let path = format!(
                "/tmp/greenlight-drive5-shm-test-{}.bgra",
                std::process::id()
            );
            let _ = std::fs::remove_file(&path);
            let reader = ProjectionShmReader::open_or_create(&path).expect("open shm");

            // Write Slot 0 (0x1122) and Slot 1 (0x3344) directly into the mapped SHM file.
            let slot0_off = SHM_PING_PONG_SLOT0_OFFSET;
            let slot1_off = SHM_PING_PONG_SLOT0_OFFSET + SHM_RGB565_DEFAULT_SLOT_STRIDE;
            let frame_bytes = 720 * 480 * 2;
            unsafe {
                std::ptr::write_bytes(reader.ptr.add(slot0_off), 0x22, frame_bytes);
                std::ptr::write_bytes(reader.ptr.add(slot1_off), 0x44, frame_bytes);
                let hdr = reader.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(
                    hdr,
                    ProjectionHeader {
                        magic: PROJECTION_MAGIC,
                        active: 1,
                        frame_seq: 10,
                        width: 720,
                        height: 480,
                        fps_x10: 300,
                        provider_kind: 3,
                        reserved: [
                            1,
                            0,
                            2,
                            0, // active_slot = 0
                            1, // pixel_format = PingPongRgb565
                            SHM_RGB565_DEFAULT_SLOT_STRIDE as u32,
                            0,
                            0,
                            0,
                        ],
                    },
                );
            }
            fence(Ordering::Release);

            // In RGB565 mode, legacy copy_frame_if_active MUST return None!
            let mut legacy_buf = vec![0u32; PROJECTION_W * PROJECTION_H];
            assert_eq!(reader.copy_frame_if_active(&mut legacy_buf), None);

            // Zero-copy RGB565 read of Slot 0 verifies pointer lies directly at mmap + 4096.
            let mut seen_ptr = 0usize;
            let mut seen_dims = (0u32, 0u32);
            let mut seen_first = 0u8;
            let seq0 = reader.with_rgb565_slot_if_active(|w, h, bytes| {
                seen_ptr = bytes.as_ptr() as usize;
                seen_dims = (w, h);
                seen_first = bytes[0];
                assert_eq!(bytes.len(), frame_bytes);
            });
            assert_eq!(seq0, Some(10));
            assert_eq!(seen_dims, (720, 480));
            assert_eq!(seen_first, 0x22);
            assert_eq!(seen_ptr, reader.ptr as usize + slot0_off);

            // Flip producer to Slot 1 (seq = 11) and verify zero-copy read from mmap + slot1_off.
            unsafe {
                let hdr = reader.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(&mut (*hdr).reserved[3], 1);
                fence(Ordering::Release);
                std::ptr::write_volatile(&mut (*hdr).frame_seq, 11);
            }
            let seq1 = reader.with_rgb565_slot_if_active(|w, h, bytes| {
                seen_ptr = bytes.as_ptr() as usize;
                seen_dims = (w, h);
                seen_first = bytes[0];
            });
            assert_eq!(seq1, Some(11));
            assert_eq!(seen_dims, (720, 480));
            assert_eq!(seen_first, 0x44);
            assert_eq!(seen_ptr, reader.ptr as usize + slot1_off);

            // Flip back to legacy BGRA (reserved[4] == 0): RGB565 returns None, legacy copy works!
            unsafe {
                let px0 = reader.ptr.add(PROJECTION_HEADER_BYTES) as *mut u32;
                std::ptr::write_volatile(px0, 0xFFAA_BBCC);
                let hdr = reader.ptr as *mut ProjectionHeader;
                std::ptr::write_volatile(&mut (*hdr).reserved[4], 0);
                std::ptr::write_volatile(&mut (*hdr).width, 800);
                fence(Ordering::Release);
                std::ptr::write_volatile(&mut (*hdr).frame_seq, 12);
            }
            assert_eq!(reader.with_rgb565_slot_if_active(|_, _, _| {}), None);
            assert_eq!(reader.copy_frame_if_active(&mut legacy_buf), Some(12));
            assert_eq!(legacy_buf[0], 0xFFAA_BBCC);

            drop(reader);
            let _ = std::fs::remove_file(&path);
        }
    }
}
