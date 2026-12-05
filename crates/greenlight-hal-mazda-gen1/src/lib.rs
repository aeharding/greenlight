//! Mazda Connect Gen-1 CMU Board Support HAL (`greenlight-hal-mazda-gen1`)
//!
//! Hardware-verified addresses on i.MX6Q rev 1.2 (`74.00.324A NA`):
//! - `i2c-0 @ 0x18`: TI TLV320AIC310x stereo audio codec
//! - `i2c-1 @ 0x20`: Analog Devices ADV7180 CVBS backup camera decoder (IRQ GPIO6_IO16)
//! - `i2c-2 @ 0x10`: Apple MFi 2.0C Auth Coprocessor (Reset GPIO1_IO16)
//! - `spidev1.0` (`ecspi2 @ 0x0200c000`, 4 MHz, Mode 3): Renesas VIP MCU (IRQ GPIO2_IO10)
//! - `ecspi1` (`mx25l6405d` NOR flash), `gpmi` NAND, `usdhc3` eMMC: DISABLED for zero brick risk.

pub mod adv7180;
pub mod carplay_ie;
pub mod lvds_uart;
pub mod mfi;
pub mod vip;

use greenlight_hal::{CarCommand, CarEvent, CarHal, HalCapabilities, HalError};

pub fn mazda_gen1_capabilities() -> HalCapabilities {
    HalCapabilities {
        board_id: "mazda-gen1-imx6q".into(),
        has_backup_camera: true,
        has_mfi_coprocessor: true,
        has_hud: true,
        has_commander_knob: true,
        display_width: 800,
        display_height: 480,
    }
}

pub struct MazdaGen1Hal {
    caps: HalCapabilities,
}

impl Default for MazdaGen1Hal {
    fn default() -> Self {
        Self::new()
    }
}

impl MazdaGen1Hal {
    pub fn new() -> Self {
        Self {
            caps: mazda_gen1_capabilities(),
        }
    }
}

impl CarHal for MazdaGen1Hal {
    fn capabilities(&self) -> HalCapabilities {
        self.caps.clone()
    }

    fn poll_event(&mut self) -> Result<Option<CarEvent>, HalError> {
        Ok(None)
    }

    fn send_command(&mut self, _cmd: CarCommand) -> Result<(), HalError> {
        Ok(())
    }
}
