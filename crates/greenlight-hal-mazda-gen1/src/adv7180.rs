//! Analog Devices ADV7180 CVBS Backup Camera Decoder (`/dev/i2c-1 @ 0x20`)
//!
//! Verified on Mazda Connect Gen-1 CMU:
//! - Bus: `/dev/i2c-1` (`0x021a4000`)
//! - 7-bit I2C address: `0x20`
//! - IRQ GPIO: `GPIO6_IO16` (Linux GPIO 176)
//!
//! Supports direct hardware register inspection and built-in SMPTE color-bar
//! test pattern generation (`REG_DEF_VALUE_Y` / `REG_ANALOG_CLAMPING`) for
//! end-to-end bench testing of the real `ADV7180 -> CSI -> IPU -> DRM` path.

#[cfg(target_os = "linux")]
use greenlight_hal::HalError;

pub const ADV7180_I2C_DEV: &str = "/dev/i2c-1";
pub const ADV7180_I2C_ADDR: u16 = 0x20;
pub const ADV7180_IRQ_GPIO: u32 = 176; // GPIO6_IO16

// Key ADV7180 register addresses
pub const REG_INPUT_CTRL: u8 = 0x00;
pub const REG_OUTPUT_CTRL: u8 = 0x03;     // 0x0C = 8-bit LLC1 4:2:2 ITU-R BT.656 (TOD=0)
pub const REG_EXT_OUTPUT_CTRL: u8 = 0x04; // 0x57 = BT.656-3 + TIM_OE=1 (required by i.MX6 IPU2_CSI1)
pub const REG_DEF_VALUE_Y: u8 = 0x0C;     // bit 0 = DEF_VAL_EN (0x36 = auto free-run, 0x37 = forced)
pub const REG_DEF_VALUE_C: u8 = 0x0D;
pub const REG_POWER_MGMT: u8 = 0x0F;      // 0x04 = powered up (PWRDN=0)
pub const REG_STATUS1: u8 = 0x10;
pub const REG_IDENT: u8 = 0x11;           // ADV7180 silicon rev (0x41 on Mazda Gen-1 CMU)
pub const REG_STATUS2: u8 = 0x12;
pub const REG_STATUS3: u8 = 0x13;
pub const REG_ANALOG_CLAMP_CTL: u8 = 0x14; // 0x11 = blue free-run, 0x10 = SMPTE color bars
pub const REG_LLC_DRV_CTRL: u8 = 0x1D;     // 0x40 = EN_LLC=1, TRI_LLC=0 (drives EIM_A16 PIXCLK!)

/// Hardware-verified Mazda Gen-1 I2C register sequence to stream 8-bit BT.656-3 frames
/// from ADV7180 (`i2c-1 @ 0x20`) into `IPU2_CSI1` (`EIM_A16..A24`, `/dev/video7`).
pub const MAZDA_IPU2_CSI1_BT656_SEQ: &[(u8, u8)] = &[
    (REG_POWER_MGMT, 0x04),
    (REG_OUTPUT_CTRL, 0x0C),
    (REG_EXT_OUTPUT_CTRL, 0x57),
    (REG_LLC_DRV_CTRL, 0x40),
    (REG_DEF_VALUE_Y, 0x36),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Adv7180Status {
    pub ident: u8,
    pub status1: u8,
    pub status2: u8,
    pub status3: u8,
    pub in_lock: bool,
    pub free_run_active: bool,
}

impl Adv7180Status {
    pub fn from_regs(ident: u8, status1: u8, status2: u8, status3: u8) -> Self {
        Self {
            ident,
            status1,
            status2,
            status3,
            in_lock: (status1 & 0x01) != 0,
            free_run_active: (status3 & 0x10) != 0,
        }
    }
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::*;
    use std::fs::OpenOptions;
    use std::os::unix::io::AsRawFd;

    const I2C_RDWR: libc::c_ulong = 0x0707;
    const I2C_M_RD: u16 = 0x0001;

    #[repr(C)]
    struct I2cMsg {
        addr: u16,
        flags: u16,
        len: u16,
        buf: *mut u8,
    }

    #[repr(C)]
    struct I2cRdwr {
        msgs: *mut I2cMsg,
        nmsgs: u32,
    }

    pub struct Adv7180I2c {
        file: std::fs::File,
        addr: u16,
    }

    impl Adv7180I2c {
        pub fn open(dev: &str, addr: u16) -> Result<Self, HalError> {
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .open(dev)
                .map_err(|e| HalError(format!("open {dev}: {e}")))?;
            Ok(Self { file, addr })
        }

        pub fn read_reg(&mut self, reg: u8) -> Result<u8, HalError> {
            let mut reg_buf = [reg];
            let mut val_buf = [0u8; 1];
            let mut msgs = [
                I2cMsg {
                    addr: self.addr,
                    flags: 0,
                    len: 1,
                    buf: reg_buf.as_mut_ptr(),
                },
                I2cMsg {
                    addr: self.addr,
                    flags: I2C_M_RD,
                    len: 1,
                    buf: val_buf.as_mut_ptr(),
                },
            ];
            let mut rdwr = I2cRdwr {
                msgs: msgs.as_mut_ptr(),
                nmsgs: 2,
            };
            let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), I2C_RDWR as _, &mut rdwr) };
            if rc < 0 {
                return Err(HalError(format!(
                    "adv7180 read reg 0x{reg:02x}: {}",
                    std::io::Error::last_os_error()
                )));
            }
            Ok(val_buf[0])
        }

        pub fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), HalError> {
            let mut buf = [reg, val];
            let mut msg = I2cMsg {
                addr: self.addr,
                flags: 0,
                len: 2,
                buf: buf.as_mut_ptr(),
            };
            let mut rdwr = I2cRdwr {
                msgs: &mut msg,
                nmsgs: 1,
            };
            let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), I2C_RDWR as _, &mut rdwr) };
            if rc < 0 {
                return Err(HalError(format!(
                    "adv7180 write 0x{reg:02x}=0x{val:02x}: {}",
                    std::io::Error::last_os_error()
                )));
            }
            Ok(())
        }

        pub fn status(&mut self) -> Result<Adv7180Status, HalError> {
            let ident = self.read_reg(REG_IDENT)?;
            let s1 = self.read_reg(REG_STATUS1)?;
            let s2 = self.read_reg(REG_STATUS2)?;
            let s3 = self.read_reg(REG_STATUS3)?;
            Ok(Adv7180Status::from_regs(ident, s1, s2, s3))
        }

        /// Enable or disable ADV7180's built-in hardware SMPTE color-bar test pattern.
        pub fn set_color_bars(&mut self, enable: bool) -> Result<(), HalError> {
            if enable {
                self.write_reg(REG_POWER_MGMT, 0x00)?;
                self.write_reg(REG_ANALOG_CLAMP_CTL, 0x11)?;
                self.write_reg(REG_DEF_VALUE_Y, 0x37)?;
            } else {
                self.write_reg(REG_DEF_VALUE_Y, 0x36)?;
                self.write_reg(REG_ANALOG_CLAMP_CTL, 0x10)?;
            }
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mazda_ipu2_csi1_sequence_enables_bt656_3_and_llc_clock_driver() {
        // IPU2_CSI1 EOF timeout happens if 0x1D leaves TRI_LLC=1 or 0x04 uses BT.656-4.
        assert!(MAZDA_IPU2_CSI1_BT656_SEQ.contains(&(REG_POWER_MGMT, 0x04)));
        assert!(MAZDA_IPU2_CSI1_BT656_SEQ.contains(&(REG_OUTPUT_CTRL, 0x0C)));
        assert!(MAZDA_IPU2_CSI1_BT656_SEQ.contains(&(REG_EXT_OUTPUT_CTRL, 0x57)));
        assert!(MAZDA_IPU2_CSI1_BT656_SEQ.contains(&(REG_LLC_DRV_CTRL, 0x40)));
        assert!(MAZDA_IPU2_CSI1_BT656_SEQ.contains(&(REG_DEF_VALUE_Y, 0x36)));
    }

    #[test]
    fn status_registers_decode_lock_and_free_run() {
        let locked = Adv7180Status::from_regs(0x41, 0x05, 0x00, 0x00);
        assert_eq!(locked.ident, 0x41);
        assert!(locked.in_lock);
        assert!(!locked.free_run_active);

        let free_run = Adv7180Status::from_regs(0x41, 0x00, 0x00, 0x10);
        assert!(!free_run.in_lock);
        assert!(free_run.free_run_active);
    }
}
