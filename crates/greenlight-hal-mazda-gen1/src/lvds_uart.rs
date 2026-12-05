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

/// Decode a raw Mazda LVDS touch response packet into Open Car HAL `InputEvent::Touch` events.
///
/// Header: `[0x79, 0x02, 0x00, _, 0x03]`, followed by `N` 7-byte records (`N <= 4`) + 1 trailing byte.
pub fn decode_touch_response(raw: &[u8]) -> Vec<InputEvent> {
    if raw.len() < 13 || raw[0] != 0x79 || raw[1] != 0x02 || raw[2] != 0x00 || raw[4] != 0x03 {
        return Vec::new();
    }
    let payload_len = raw.len().saturating_sub(6);
    let count = (payload_len / 7).min(4);
    let mut events = Vec::with_capacity(count);
    for i in 0..count {
        let rec = &raw[5 + i * 7..5 + (i + 1) * 7];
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
    events
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::*;
    use greenlight_hal::HalError;
    use std::fs::{File, OpenOptions};
    use std::io::{Read, Write};
    use std::os::unix::io::AsRawFd;

    pub struct LvdsUart {
        dev: String,
        int_gpio_path: Option<String>,
    }

    impl LvdsUart {
        fn open_configured(dev: &str, enable_rx: bool) -> Result<File, HalError> {
            use std::os::unix::fs::OpenOptionsExt;
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NONBLOCK)
                .open(dev)
                .map_err(|e| HalError(format!("open {dev}: {e}")))?;

            // Configure 230400 baud, 8E1 (exact Mazda stock stty: parenb -parodd cs8 -cstopb).
            unsafe {
                let mut tio: libc::termios = std::mem::zeroed();
                if libc::tcgetattr(file.as_raw_fd(), &mut tio) == 0 {
                    libc::cfmakeraw(&mut tio);
                    libc::cfsetispeed(&mut tio, libc::B230400);
                    libc::cfsetospeed(&mut tio, libc::B230400);
                    tio.c_cflag |= libc::CS8 | libc::PARENB | libc::CLOCAL;
                    if enable_rx {
                        tio.c_cflag |= libc::CREAD;
                    } else {
                        tio.c_cflag &= !libc::CREAD;
                    }
                    tio.c_cflag &= !(libc::PARODD | libc::CSTOPB | libc::CRTSCTS);
                    tio.c_cc[libc::VMIN] = 0;
                    tio.c_cc[libc::VTIME] = 1;
                    let _ = libc::tcsetattr(file.as_raw_fd(), libc::TCSANOW, &tio);
                    let _ = libc::tcflush(file.as_raw_fd(), libc::TCIOFLUSH);
                }
            }
            Ok(file)
        }

        pub fn open(dev: &str) -> Result<Self, HalError> {
            // Verify device node exists and is accessible, then close while idle so
            // mainline imx-uart never hits spurious RX-flood soft resets on UART1.
            let _probe = Self::open_configured(dev, false)?;

            // Export DI_LVDS_INT (GPIO6_IO04 = Linux GPIO 164, active-low) so we only poll
            // /dev/ttymxc0 when a touch interrupt is asserted.
            let val_path = format!("/sys/class/gpio/gpio{LVDS_INT_GPIO}/value");
            if !std::path::Path::new(&val_path).exists() {
                let _ = std::fs::write("/sys/class/gpio/export", LVDS_INT_GPIO.to_string());
            }
            let int_gpio_path = if std::path::Path::new(&val_path).exists() {
                Some(val_path)
            } else {
                None
            };

            Ok(Self {
                dev: dev.to_string(),
                int_gpio_path,
            })
        }

        /// Returns true when DI_LVDS_INT (active-low) indicates a pending touch frame.
        fn touch_irq_active(&self) -> bool {
            match &self.int_gpio_path {
                Some(path) => std::fs::read_to_string(path)
                    .map(|s| s.trim() == "0")
                    .unwrap_or(false),
                None => false,
            }
        }

        /// Set 7" Mazda display backlight brightness (`0..=5000`, e.g., `5000` = full bright, `1200` = night).
        pub fn set_brightness(&mut self, level: u16) -> Result<(), HalError> {
            let mut file = Self::open_configured(&self.dev, false)?;
            let cmd = encode_brightness_cmd(level);
            file.write_all(&cmd)
                .map_err(|e| HalError(format!("lvds brightness write: {e}")))?;
            std::thread::sleep(std::time::Duration::from_millis(2));
            Ok(())
        }

        /// Poll multi-touch coordinates over `/dev/ttymxc0` when `DI_LVDS_INT` is asserted.
        pub fn poll_touch(&mut self) -> Vec<InputEvent> {
            if !self.touch_irq_active() {
                return Vec::new();
            }
            let Ok(mut file) = Self::open_configured(&self.dev, true) else {
                return Vec::new();
            };
            if file.write_all(&LVDS_TOUCH_POLL_CMD).is_err() {
                return Vec::new();
            }
            std::thread::sleep(std::time::Duration::from_millis(4));
            let mut buf = [0u8; 40];
            match file.read(&mut buf) {
                Ok(n) if n >= 13 => decode_touch_response(&buf[..n]),
                _ => Vec::new(),
            }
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
        let pkt = [
            0x79, 0x02, 0x00, 0x08, 0x03, // header
            0x02, 0x01, 0x64, 0x3c, 0x00, 0x05, 0x10, // 7-byte record
            0x00, // trailing checksum
        ];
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
    }
}
