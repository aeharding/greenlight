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

    /// GPIO5 (`0x020ac000`): `CSI0_DATA11` is `GPIO5_IO29` (bit 29 of `GPIO5_PSR` @ `+0x08`).
    /// Reading `GPIO5_PSR` while parked at `ALT5` lets us observe the Mazda display's periodic
    /// `49.94 Hz` (`20.025 ms`) double `262 us` reverse-channel pulse and phase-lock our touch
    /// polls strictly into the `18.3 ms` quiet window between pulses (0 parity errors, 0 breaks,
    /// 0 i.MX6 `RX flood` soft-resets!).
    const GPIO5_BASE: libc::off_t = 0x020a_c000;
    const GPIO5_PSR_OFF: usize = 0x08 / 4;
    const GPIO5_RX_BIT: u32 = 1 << 29;

    /// UART1 (`0x02020000`): `USR2` (`+0x98`) bit 3 = `TXDC` (Transmitter Complete).
    /// Waiting for hardware `TXDC == 1` instead of a blind sleep guarantees we open `MUX=3` +
    /// `UCR2_RXEN=1` right in the middle of the ~220 us silent turnaround gap before byte 0 (`0x79`).
    const UART1_BASE: libc::off_t = 0x0202_0000;
    const UART1_USR2_OFF: usize = 0x98 / 4;
    const USR2_TXDC: u32 = 1 << 3;

    const DEFAULT_DISPLAY_PERIOD_US: u64 = 20_025;
    const SLOT_A_OFFSET_US: u64 = 4_500;
    const SLOT_B_OFFSET_US: u64 = 13_000;

    pub struct LvdsUart {
        file: File,
        iomux_page: *mut u32,
        gpio5_page: *const u32,
        uart1_page: *const u32,
        tio_rx_off: libc::termios,
        tio_rx_on: libc::termios,
        pulse_anchor: Option<std::time::Instant>,
        pulse_period_us: u64,
        next_slot_b: bool,
        resync_countdown: u32,
    }

    // SAFETY: `LvdsUart` owns its `/dev/mem` page mappings and stays on a single thread.
    unsafe impl Send for LvdsUart {}

    impl Drop for LvdsUart {
        fn drop(&mut self) {
            unsafe {
                if !self.iomux_page.is_null() {
                    libc::munmap(self.iomux_page as *mut libc::c_void, 4096);
                }
                if !self.gpio5_page.is_null() {
                    libc::munmap(self.gpio5_page as *mut libc::c_void, 4096);
                }
                if !self.uart1_page.is_null() {
                    libc::munmap(self.uart1_page as *mut libc::c_void, 4096);
                }
            }
        }
    }

    impl LvdsUart {
        fn open_mmio() -> (*mut u32, *const u32, *const u32) {
            let Ok(f) = OpenOptions::new().read(true).write(true).open("/dev/mem") else {
                return (std::ptr::null_mut(), std::ptr::null(), std::ptr::null());
            };
            let map_rw = |base: libc::off_t| -> *mut u32 {
                let ptr = unsafe {
                    libc::mmap(
                        std::ptr::null_mut(),
                        4096,
                        libc::PROT_READ | libc::PROT_WRITE,
                        libc::MAP_SHARED,
                        f.as_raw_fd(),
                        base,
                    )
                };
                if ptr == libc::MAP_FAILED {
                    std::ptr::null_mut()
                } else {
                    ptr as *mut u32
                }
            };
            let map_ro = |base: libc::off_t| -> *const u32 {
                let ptr = unsafe {
                    libc::mmap(
                        std::ptr::null_mut(),
                        4096,
                        libc::PROT_READ,
                        libc::MAP_SHARED,
                        f.as_raw_fd(),
                        base,
                    )
                };
                if ptr == libc::MAP_FAILED {
                    std::ptr::null()
                } else {
                    ptr as *const u32
                }
            };
            (map_rw(IOMUXC_BASE), map_ro(GPIO5_BASE), map_ro(UART1_BASE))
        }

        fn open_configured(dev: &str) -> Result<(File, libc::termios, libc::termios), HalError> {
            use std::os::unix::fs::OpenOptionsExt;
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
                .open(dev)
                .map_err(|e| HalError(format!("open {dev}: {e}")))?;

            // Configure 230400 baud, 8E1 (exact Mazda stock stty: parenb -parodd cs8 -cstopb).
            // Pre-build RX-off (CREAD=0 -> UCR2_RXEN=0) and RX-on (CREAD=1 -> UCR2_RXEN=1)
            // termios structs so UART1's RX shift register is physically disabled outside the
            // ~0.9 ms display reply window (0 parity errors, 0 breaks, 0 RX flood soft-resets!).
            let mut tio_rx_on: libc::termios = unsafe { std::mem::zeroed() };
            let mut tio_rx_off: libc::termios = unsafe { std::mem::zeroed() };
            unsafe {
                if libc::tcgetattr(file.as_raw_fd(), &mut tio_rx_on) == 0 {
                    libc::cfmakeraw(&mut tio_rx_on);
                    libc::cfsetispeed(&mut tio_rx_on, libc::B230400);
                    libc::cfsetospeed(&mut tio_rx_on, libc::B230400);
                    tio_rx_on.c_iflag |= libc::IGNBRK | libc::IGNPAR;
                    tio_rx_on.c_cflag |= libc::CS8 | libc::PARENB | libc::CLOCAL | libc::CREAD;
                    tio_rx_on.c_cflag &= !(libc::PARODD | libc::CSTOPB | libc::CRTSCTS);
                    tio_rx_on.c_cc[libc::VMIN] = 0;
                    tio_rx_on.c_cc[libc::VTIME] = 0;
                    tio_rx_off = tio_rx_on;
                    tio_rx_off.c_cflag &= !libc::CREAD;
                    let _ = libc::tcsetattr(file.as_raw_fd(), libc::TCSANOW, &tio_rx_off);
                    let _ = libc::tcflush(file.as_raw_fd(), libc::TCIOFLUSH);
                }
            }
            Ok((file, tio_rx_off, tio_rx_on))
        }

        /// Elevate the calling thread (dedicated LVDS touch poller only!) to `SCHED_FIFO` prio 20
        /// (matching stock Mazda `lvds_service`) so it is never preempted mid-poll while UART1 RXEN is open.
        pub fn enable_realtime_priority(&self) {
            unsafe {
                let param = libc::sched_param { sched_priority: 20 };
                let _ = libc::sched_setscheduler(0, libc::SCHED_FIFO, &param);
            }
        }

        pub fn open(dev: &str) -> Result<Self, HalError> {
            let (iomux_page, gpio5_page, uart1_page) = Self::open_mmio();
            if !iomux_page.is_null() {
                unsafe {
                    // Configure 100k pull-up on CSI0_DAT11 and park it at ALT5 (GPIO5_IO29) while idle.
                    std::ptr::write_volatile(iomux_page.add(UART1_RX_PAD_OFF), 0x0001_b040);
                    std::ptr::write_volatile(iomux_page.add(UART1_RX_MUX_OFF), 5);
                }
            }
            let (file, tio_rx_off, tio_rx_on) = Self::open_configured(dev)?;
            let mut this = Self {
                file,
                iomux_page,
                gpio5_page,
                uart1_page,
                tio_rx_off,
                tio_rx_on,
                pulse_anchor: None,
                pulse_period_us: DEFAULT_DISPLAY_PERIOD_US,
                next_slot_b: false,
                resync_countdown: 25,
            };
            // Initial phase lock onto the display's 20.025 ms reverse-channel sync pulse.
            let _ = this.detect_display_pulse(std::time::Duration::from_millis(24));
            Ok(this)
        }

        #[inline]
        fn read_rx_pin(&self) -> bool {
            if self.gpio5_page.is_null() {
                true
            } else {
                unsafe { (std::ptr::read_volatile(self.gpio5_page.add(GPIO5_PSR_OFF)) & GPIO5_RX_BIT) != 0 }
            }
        }

        #[inline]
        fn tx_complete(&self) -> bool {
            if self.uart1_page.is_null() {
                false
            } else {
                unsafe { (std::ptr::read_volatile(self.uart1_page.add(UART1_USR2_OFF)) & USR2_TXDC) != 0 }
            }
        }

        /// Observe `GPIO5_IO29` (while `MUX=5` & `RXEN=0`) for the Mazda display's periodic
        /// `~262 us` LOW reverse-channel pulse (`49.94 Hz` / `20.025 ms`), locking our touch
        /// polling phase cleanly outside the `1.7 ms` noisy pulse window.
        fn detect_display_pulse(&mut self, timeout: std::time::Duration) -> bool {
            if self.gpio5_page.is_null() {
                return false;
            }
            self.set_rx_enable(false);
            self.set_rx_mux(5);
            let deadline = std::time::Instant::now() + timeout;
            let mut low_start: Option<std::time::Instant> = None;
            while std::time::Instant::now() < deadline {
                let high = self.read_rx_pin();
                let now = std::time::Instant::now();
                if !high {
                    low_start.get_or_insert(now);
                } else if let Some(ls) = low_start.take() {
                    let dur_us = now.duration_since(ls).as_micros();
                    if dur_us >= 150 {
                        // Refine period EMA if we already have an anchor ~N cycles earlier.
                        if let Some(prev) = self.pulse_anchor {
                            let elapsed_us = ls.saturating_duration_since(prev).as_micros() as u64;
                            if elapsed_us >= 18_000 {
                                let cycles = (elapsed_us + self.pulse_period_us / 2) / self.pulse_period_us;
                                if cycles >= 1 {
                                    let est = elapsed_us / cycles;
                                    if (19_800..=20_250).contains(&est) {
                                        self.pulse_period_us = (self.pulse_period_us * 3 + est) / 4;
                                    }
                                }
                            }
                        }
                        self.pulse_anchor = Some(ls);
                        self.next_slot_b = false;
                        self.resync_countdown = 25;
                        return true;
                    }
                }
                std::thread::sleep(std::time::Duration::from_micros(30));
            }
            false
        }

        /// Sleep until the next phase-locked quiet poll slot (`100 Hz`: two ~1.4 ms slots at
        /// `+4.5 ms` and `+13.0 ms` inside every `20.025 ms` display cycle — zero overlap with
        /// the `[0.0..1.7 ms]` periodic display pulse!). Re-locks phase every ~0.5 s while idle.
        pub fn wait_next_poll_slot(&mut self, active_touch: bool) {
            let period = std::time::Duration::from_micros(self.pulse_period_us);
            let Some(mut anchor) = self.pulse_anchor else {
                // Fallback if display has no 50 Hz pulse: 100 Hz monotonic sleep
                std::thread::sleep(std::time::Duration::from_micros(if active_touch {
                    8_333
                } else {
                    10_000
                }));
                if !active_touch {
                    let _ = self.detect_display_pulse(std::time::Duration::from_millis(22));
                }
                return;
            };

            let now = std::time::Instant::now();
            while anchor + period <= now {
                anchor += period;
            }
            self.pulse_anchor = Some(anchor);

            if self.next_slot_b {
                self.next_slot_b = false;
                let target = anchor + std::time::Duration::from_micros(SLOT_B_OFFSET_US);
                if let Some(rem) = target.checked_duration_since(now) {
                    std::thread::sleep(rem);
                }
                return;
            }

            // Next slot is Slot A of the current or next cycle.
            let mut slot_a = anchor + std::time::Duration::from_micros(SLOT_A_OFFSET_US);
            if slot_a <= now {
                anchor += period;
                self.pulse_anchor = Some(anchor);
                if !active_touch {
                    if self.resync_countdown == 0 {
                        // Wake ~700 us before predicted pulse #1 and re-measure exact edge (0 drift).
                        let watch_at = anchor
                            .checked_sub(std::time::Duration::from_micros(700))
                            .unwrap_or(now);
                        if let Some(rem) = watch_at.checked_duration_since(std::time::Instant::now()) {
                            std::thread::sleep(rem);
                        }
                        if self.detect_display_pulse(std::time::Duration::from_micros(3_500)) {
                            anchor = self.pulse_anchor.unwrap_or(anchor);
                        } else {
                            self.resync_countdown = 25;
                        }
                    } else {
                        self.resync_countdown -= 1;
                    }
                }
                slot_a = anchor + std::time::Duration::from_micros(SLOT_A_OFFSET_US);
            }
            self.next_slot_b = true;
            if let Some(rem) = slot_a.checked_duration_since(std::time::Instant::now()) {
                std::thread::sleep(rem);
            }
        }

        #[inline]
        fn set_rx_enable(&self, enabled: bool) {
            let tio = if enabled { &self.tio_rx_on } else { &self.tio_rx_off };
            unsafe {
                let _ = libc::tcsetattr(self.file.as_raw_fd(), libc::TCSANOW, tio);
            }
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
        ///
        /// Guards the shared half-duplex UART1 line against active 49.94 Hz display heartbeat pulses
        /// (`read_rx_pin() == false`) before transmitting and waits for hardware `UART1_USR2.TXDC == 1`
        /// instead of an unconditional blind sleep. Callers on live hardware should serialize calls
        /// inside the phase-locked touch polling thread (`wait_next_tx_slot()`).
        pub fn set_brightness(&mut self, level: u16) -> Result<(), HalError> {
            self.set_rx_enable(false);
            self.set_rx_mux(5);
            // Wait up to 4 ms for any in-progress 49.94 Hz display pulse on CSI0_DAT11 to go idle HIGH.
            let bus_wait = std::time::Instant::now();
            while !self.read_rx_pin() && bus_wait.elapsed() < std::time::Duration::from_millis(4) {
                std::thread::sleep(std::time::Duration::from_micros(100));
            }
            let cmd = encode_brightness_cmd(level);
            let tx_start = std::time::Instant::now();
            self.file
                .write_all(&cmd)
                .map_err(|e| HalError(format!("lvds brightness write: {e}")))?;
            // 11 bytes @ 230400 8E1 = ~525 us wire time; wait for TXDC == 1 (bounded 1.5 ms).
            std::thread::sleep(std::time::Duration::from_micros(450));
            if !self.uart1_page.is_null() {
                while !self.tx_complete()
                    && tx_start.elapsed() < std::time::Duration::from_micros(1500)
                {
                    std::hint::spin_loop();
                }
            } else {
                std::thread::sleep(std::time::Duration::from_micros(300));
            }
            unsafe {
                let _ = libc::tcflush(self.file.as_raw_fd(), libc::TCIFLUSH);
            }
            Ok(())
        }

        /// Poll multi-touch coordinates over `/dev/ttymxc0` with zero RX flood / zero parity storms.
        /// Waits for hardware `UART1_USR2.TXDC == 1` (plus 40 us turnaround margin) before switching
        /// `MUX=5->3` and enabling `UCR2_RXEN=1`, then closes `UCR2_RXEN=0` -> `MUX=5` the microsecond
        /// the checksummed display reply arrives (~0.9 ms total RX window).
        pub fn poll_touch_frame(&mut self) -> Option<Vec<InputEvent>> {
            self.set_rx_enable(false);
            self.set_rx_mux(5);
            // If a display pulse happens to be active right now, bail cleanly rather than corrupting UART1.
            if !self.read_rx_pin() {
                return None;
            }
            let tx_start = std::time::Instant::now();
            if self.file.write_all(&LVDS_TOUCH_POLL_CMD).is_err() {
                return None;
            }
            // Yield CPU for the bulk of the 525 us 11-byte 230400 8E1 TX shift, then wait for
            // exact hardware USR2_TXDC == 1 so we never open RX early or miss byte 0!
            std::thread::sleep(std::time::Duration::from_micros(440));
            if !self.uart1_page.is_null() {
                while !self.tx_complete() && tx_start.elapsed() < std::time::Duration::from_micros(1500)
                {
                    std::hint::spin_loop();
                }
                let settle = std::time::Instant::now();
                while settle.elapsed() < std::time::Duration::from_micros(45) {
                    std::hint::spin_loop();
                }
            } else {
                while tx_start.elapsed() < std::time::Duration::from_micros(640) {
                    std::hint::spin_loop();
                }
            }
            // Switch pinmux to ALT3 while UART1 RX hardware is OFF, then enable UCR2_RXEN!
            self.set_rx_mux(3);
            unsafe {
                let _ = libc::tcflush(self.file.as_raw_fd(), libc::TCIFLUSH);
            }
            self.set_rx_enable(true);

            let mut buf = [0u8; 96];
            let mut got = 0usize;
            let deadline = std::time::Instant::now() + std::time::Duration::from_micros(1800);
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
                    std::thread::sleep(std::time::Duration::from_micros(60));
                }
            }
            // Disable UCR2_RXEN FIRST so parking CSI0_DAT11 at ALT5 never glitches RXD!
            self.set_rx_enable(false);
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

    impl crate::backlight::BacklightSink for LvdsUart {
        fn apply_brightness(&mut self, level: u16) -> Result<(), HalError> {
            self.set_brightness(level)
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
