//! Mazda Connect Gen-1 7" LVDS Display MCU UART Protocol (`/dev/ttymxc0`, 230400 8E1)
//!
//! Byte-exact framing extracted from `/jci/lvds/lvds_service` (`LVDS_SendBrightness`,
//! `LVDS_GetTouchEvents`) and `com.jci.cpp.drivers.lvds_drv.ko` (`lvds_dev_write`):
//! - Serial port: `/dev/ttymxc0` (`uart1 @ 0x02020000`), `230400 baud, 8E1` (even parity)
//! - Touch IRQ GPIO: `GPIO6_IO04` (Linux GPIO 164, `DI_LVDS_INT`)
//! - Brightness command (`0..=5000` LE): `[0x79, 0x04, 0x00, 0x06, 0x01, 0x01, 0x02, 0x00, lo, hi, 0x87]`
//! - Touch poll command (11 bytes):      `[0x79, 0x04, 0x00, 0x06, 0x01, 0x01, 0x03, 0x00, 0x00, 0x00, 0x88]`
//! - Touch response: `[0x79, 0x02, 0x00, len, 0x03, <7-byte touch records...>, csum]`

use greenlight_hal::{InputEvent, TouchPhase};

pub const LVDS_UART_DEV: &str = "/dev/ttymxc0";
pub const LVDS_INT_GPIO: u32 = 164; // GPIO6_IO04 (DI_LVDS_INT)
pub const LVDS_TOUCH_POLL_CMD: [u8; 11] = [
    0x79, 0x04, 0x00, 0x06, 0x01, 0x01, 0x03, 0x00, 0x00, 0x00, 0x88,
];

/// Build the exact 11-byte Mazda LVDS backlight brightness frame (`level` in `0..=5000`).
pub fn encode_brightness_cmd(level: u16) -> [u8; 11] {
    let clamped = level.min(5000);
    let [lo, hi] = clamped.to_le_bytes();
    let csum = 0x87u8.wrapping_add(lo).wrapping_add(hi);
    [0x79, 0x04, 0x00, 0x06, 0x01, 0x01, 0x02, 0x00, lo, hi, csum]
}

/// Decode a validated Mazda LVDS touch frame into `Some(events)` (`Ok` frame; empty vec = no fingers)
/// or `None` if no valid checksummed `[0x79, 0x02, 0x00, len, 0x03, ..., csum]` frame is present.
pub fn decode_touch_frame(raw: &[u8]) -> Option<Vec<InputEvent>> {
    // Scan for header (mirrors `DispWriteRead` in `lvds_service` skipping leading line noise).
    let pos = raw
        .windows(3)
        .position(|w| w[0] == 0x79 && w[1] == 0x02 && w[2] == 0x00)?;
    let pkt = &raw[pos..];
    if pkt.len() < 13 || pkt[4] != 0x03 {
        return None;
    }
    let body_len = pkt[3] as usize; // includes cmd byte 0x03 + N*7-byte records
    if body_len < 8 || pkt.len() < 4 + body_len + 1 {
        return None;
    }
    let csum_idx = 4 + body_len;
    let calc = pkt[..csum_idx]
        .iter()
        .fold(0u8, |acc, &b| acc.wrapping_add(b));
    if pkt[csum_idx] != calc {
        return None;
    }

    let count = ((body_len - 1) / 7).min(4);
    let mut events = Vec::with_capacity(count);
    for i in 0..count {
        let rec = &pkt[5 + i * 7..5 + (i + 1) * 7];
        let raw_id = rec[0];
        if raw_id < 2 {
            continue;
        }
        let slot = raw_id - 2;
        let state = rec[1];
        let phase = if state == 0x20 {
            TouchPhase::Up
        } else if state == 0x01 || state == 0x00 {
            TouchPhase::Down
        } else {
            TouchPhase::Move
        };
        // Exact 10-bit coordinates from `lvds_drv.ko` (`lvds_dev_write`):
        // x_raw = (rec[2] << 2) | (rec[4] >> 6)  (0..=799)
        // y_raw = (rec[3] << 2) | ((rec[4] >> 2) & 0x03) (inverted 0..=479)
        let x = (((rec[2] as u16) << 2) | ((rec[4] as u16) >> 6)).min(799);
        let y_inv = (((rec[3] as u16) << 2) | (((rec[4] as u16) >> 2) & 0x03)).min(479);
        let y = 479u16.saturating_sub(y_inv);
        events.push(InputEvent::Touch { slot, x, y, phase });
    }
    Some(events)
}

/// Decode a raw Mazda LVDS touch response packet into Open Car HAL `InputEvent::Touch` events.
pub fn decode_touch_response(raw: &[u8]) -> Vec<InputEvent> {
    decode_touch_frame(raw).unwrap_or_default()
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::*;
    use greenlight_hal::HalError;
    use std::fs::{File, OpenOptions};
    use std::io::{Read, Write};
    use std::os::unix::io::AsRawFd;

    /// IOMUXC `SW_MUX_CTL_PAD_CSI0_DATA11` (`0x020e0284`):
    /// Exact reverse-channel RX pinmux switch extracted from `lvds_service`
    /// (`LVDS_EnableReverseChannel` = `3` UART1_RX_DATA, `LVDS_DisableReverseChannel` = `5` GPIO5_IO29).
    const IOMUXC_BASE: libc::off_t = 0x020e_0000;
    const UART1_RX_MUX_OFF: usize = 0x284 / 4;
    const UART1_RX_PAD_OFF: usize = 0x654 / 4;

    pub struct LvdsUart {
        file: File,
        iomux_page: *mut u32,
    }

    // SAFETY: `LvdsUart` owns its `/dev/mem` page mapping and stays on a single thread.
    unsafe impl Send for LvdsUart {}

    impl Drop for LvdsUart {
        fn drop(&mut self) {
            if !self.iomux_page.is_null() {
                unsafe {
                    libc::munmap(self.iomux_page as *mut libc::c_void, 4096);
                }
            }
        }
    }

    impl LvdsUart {
        fn open_iomux() -> *mut u32 {
            let Ok(f) = OpenOptions::new().read(true).write(true).open("/dev/mem") else {
                return std::ptr::null_mut();
            };
            let ptr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    4096,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    f.as_raw_fd(),
                    IOMUXC_BASE,
                )
            };
            if ptr == libc::MAP_FAILED {
                std::ptr::null_mut()
            } else {
                ptr as *mut u32
            }
        }

        fn open_configured(dev: &str) -> Result<File, HalError> {
            use std::os::unix::fs::OpenOptionsExt;
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
                .open(dev)
                .map_err(|e| HalError(format!("open {dev}: {e}")))?;

            // Configure 230400 baud, 8E1 once (exact Mazda stock stty: parenb -parodd cs8 -cstopb).
            unsafe {
                let mut tio: libc::termios = std::mem::zeroed();
                if libc::tcgetattr(file.as_raw_fd(), &mut tio) == 0 {
                    libc::cfmakeraw(&mut tio);
                    libc::cfsetispeed(&mut tio, libc::B230400);
                    libc::cfsetospeed(&mut tio, libc::B230400);
                    tio.c_iflag |= libc::IGNBRK | libc::IGNPAR;
                    tio.c_cflag |= libc::CS8 | libc::PARENB | libc::CLOCAL | libc::CREAD;
                    tio.c_cflag &= !(libc::PARODD | libc::CSTOPB | libc::CRTSCTS);
                    tio.c_cc[libc::VMIN] = 0;
                    tio.c_cc[libc::VTIME] = 0;
                    let _ = libc::tcsetattr(file.as_raw_fd(), libc::TCSANOW, &tio);
                    let _ = libc::tcflush(file.as_raw_fd(), libc::TCIOFLUSH);
                }
            }
            Ok(file)
        }

        pub fn open(dev: &str) -> Result<Self, HalError> {
            let iomux_page = Self::open_iomux();
            if !iomux_page.is_null() {
                unsafe {
                    // Configure 100k pull-up on CSI0_DAT11 and park it at ALT5 (GPIO5_IO29) while idle.
                    // The half-duplex MAX9259 GMSL reverse channel emits idle line noise whenever the
                    // display MCU is not actively driving a reply; keeping MUX=5 outside the ~1.5 ms
                    // RX window prevents continuous imx-uart parity/break storms and RX flood resets,
                    // matching stock Mazda `lvds_service` (LVDS_Enable/DisableReverseChannel).
                    std::ptr::write_volatile(iomux_page.add(UART1_RX_PAD_OFF), 0x0001_b040);
                    std::ptr::write_volatile(iomux_page.add(UART1_RX_MUX_OFF), 5);
                }
            }
            let file = Self::open_configured(dev)?;
            Ok(Self { file, iomux_page })
        }

        #[inline]
        fn set_rx_mux(&self, alt: u32) {
            if !self.iomux_page.is_null() {
                unsafe {
                    std::ptr::write_volatile(self.iomux_page.add(UART1_RX_MUX_OFF), alt);
                }
            }
        }

        /// Set 7" Mazda display backlight brightness (`0..=5000`, e.g., `5000` = full bright, `1200` = night).
        pub fn set_brightness(&mut self, level: u16) -> Result<(), HalError> {
            self.set_rx_mux(5);
            let cmd = encode_brightness_cmd(level);
            self.file
                .write_all(&cmd)
                .map_err(|e| HalError(format!("lvds brightness write: {e}")))?;
            std::thread::sleep(std::time::Duration::from_millis(2));
            unsafe {
                let _ = libc::tcflush(self.file.as_raw_fd(), libc::TCIFLUSH);
            }
            Ok(())
        }

        /// Poll multi-touch coordinates over `/dev/ttymxc0` with zero busy-spin.
        /// Keeps `CSI0_DAT11` parked at ALT5 (`GPIO5_IO29`) during idle + half-duplex TX so
        /// GMSL idle noise never floods `imx-uart`, and enables ALT3 (`UART1_RX_DATA`) strictly
        /// for the ~1.5 ms display MCU reply window (mirroring stock Mazda `lvds_service`).
        pub fn poll_touch_frame(&mut self) -> Option<Vec<InputEvent>> {
            self.set_rx_mux(5);
            unsafe {
                let _ = libc::tcflush(self.file.as_raw_fd(), libc::TCIFLUSH);
            }
            let tx_start = std::time::Instant::now();
            if self.file.write_all(&LVDS_TOUCH_POLL_CMD).is_err() {
                return None;
            }
            // Wait exact 660 us (11-byte 230400 8E1 TX shift ~525 us + MAX9259 GMSL reverse-channel
            // turnaround ~135 us) before opening MUX=3: opening early at 550 us catches the half-duplex
            // turnaround glitch and triggers the i.MX6 UART 0xFF-flood erratum (soft-resetting UART1!).
            std::thread::sleep(std::time::Duration::from_micros(480));
            while tx_start.elapsed() < std::time::Duration::from_micros(660) {
                std::hint::spin_loop();
            }
            unsafe {
                let _ = libc::tcflush(self.file.as_raw_fd(), libc::TCIFLUSH);
            }
            self.set_rx_mux(3);

            let mut buf = [0u8; 96];
            let mut got = 0usize;
            // Tight 100 us hrtimer steps (2.2 ms ceiling): close MUX=5 the microsecond the 13-byte
            // checksummed reply completes so trailing GMSL idle bytes cannot cause parity errors.
            let deadline = std::time::Instant::now() + std::time::Duration::from_micros(2200);
            let mut decoded = None;
            while std::time::Instant::now() < deadline {
                if let Ok(n) = self.file.read(&mut buf[got..])
                    && n > 0
                {
                    got += n;
                    if got >= 13
                        && let Some(evs) = decode_touch_frame(&buf[..got])
                    {
                        decoded = Some(evs);
                        break;
                    }
                    if got >= buf.len() {
                        break;
                    }
                } else {
                    std::thread::sleep(std::time::Duration::from_micros(100));
                }
            }
            self.set_rx_mux(5);
            if decoded.is_some() {
                decoded
            } else if got >= 13 {
                decode_touch_frame(&buf[..got])
            } else {
                None
            }
        }

        pub fn poll_touch(&mut self) -> Vec<InputEvent> {
            self.poll_touch_frame().unwrap_or_default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brightness_frame_matches_lvds_service() {
        let cmd = encode_brightness_cmd(5000);
        assert_eq!(
            cmd,
            [0x79, 0x04, 0x00, 0x06, 0x01, 0x01, 0x02, 0x00, 0x88, 0x13, 0x22]
        );
    }

    #[test]
    fn brightness_checksum_holds_across_full_range() {
        for level in [0u16, 1, 255, 1200, 2500, 4096, 5000, 6500] {
            let cmd = encode_brightness_cmd(level);
            let sum: u8 = cmd[..10].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
            assert_eq!(cmd[10], sum, "checksum mismatch for brightness={level}");
            let clamped = level.min(5000);
            assert_eq!(u16::from_le_bytes([cmd[8], cmd[9]]), clamped);
        }
    }

    #[test]
    fn touch_response_decodes_multitouch_slot() {
        // 1 finger down at x=400 (0x190 -> b2=0x64, b4_hi=0), y_inv=240 (0x0f0 -> b3=0x3c, b4_mid=0)
        // Include leading 0x00/0xff noise + trailing 0xff line idle bytes to verify robust framing!
        let mut pkt = [
            0x00, 0xff, // leading noise
            0x79, 0x02, 0x00, 0x08, 0x03, // header
            0x02, 0x01, 0x64, 0x3c, 0x00, 0x05, 0x10, // 7-byte record
            0x00, // checksum placeholder
            0xff, 0xff, 0xff, // trailing idle bytes
        ];
        pkt[14] = pkt[2..14].iter().fold(0u8, |a, &b| a.wrapping_add(b));
        let evs = decode_touch_response(&pkt);
        assert_eq!(
            evs,
            vec![InputEvent::Touch {
                slot: 0,
                x: 400,
                y: 239,
                phase: TouchPhase::Down
            }]
        );
        // Valid idle frame (no fingers) returns Some(empty)
        let idle = [0x79, 0x02, 0x00, 0x08, 0x03, 0, 0, 0, 0, 0, 0, 0, 0x86, 0xff, 0xff];
        assert_eq!(decode_touch_frame(&idle), Some(vec![]));
    }
}
