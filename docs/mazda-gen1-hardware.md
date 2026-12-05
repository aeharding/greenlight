# Mazda Connect Gen-1 CMU — M0 Hardware Dossier

*Empirically verified on real bench silicon: Mazda Connect Gen-1 CMU (`74.00.324A NA`, i.MX6Q rev 1.2 Dual Cortex-A9 SMP, 1 GiB DDR3).*

---

## 1. SoC, Memory & Boot

| Component | Details |
|---|---|
| **SoC** | NXP/Freescale i.MX6Q rev 1.2 (Dual Cortex-A9 active, `0x412fc09a`, 1 MiB PL310 L2 cache) |
| **RAM** | 1 GiB DDR3 (`0x10000000`–`0x4fffffff`); stock 3.0.35 reserves `0x18000000` (`0x2ee000` B) for `fb0` (`DISP3 BG` 800×480×32 double-buffered) and `0x2f800000` (`8 MiB`) for `v4l2out` |
| **Bootloader** | IBC `1.68.21` / IBS `1.68.10` (`BOOTSEL=1`) |
| **Console UART** | `UART2` (`ttymxc1 @ 0x021e8000`, IRQ 59, 115200 8N1) |
| **Stock Power Draw** | Active: `~0.79 A @ 12.02 V` (`~9.5 W`); Deep Sleep (ACC OFF): **`0.002 A @ 12.02 V` (`0.025 W`)** |

---

## 2. Flash Storage (MUST REMAIN DISABLED IN GREENLIGHT DTB!)

To maintain **zero brick risk**, all internal flash controllers stay disabled in Greenlight OS's device tree:

| Controller | MMIO Base | Device | Greenlight Policy |
|---|---|---|---|
| `ecspi1` (`spi0.0`) | `0x02008000` | Macronix `mx25l6405d` 8 MiB NOR boot flash | **`status = "disabled"`** |
| `gpmi` (`mxs-dma`) | `0x00112000` | Stock NAND rootfs (`/dev/ffx01p1`) | **`status = "disabled"`** |
| `usdhc3` (`mmc1`) | `0x02198000` | `MMC04G` 3.66 GiB internal eMMC (`/tmp/mnt/data_persist`) | **`status = "disabled"`** |
| `ocotp` | `0x021bc000` | i.MX6 eFuses | **`status = "disabled"`** |

---

## 3. I2C Bus Map (Verified Live on Silicon!)

All three i.MX6 I2C controllers host key automotive peripherals with upstream Linux 7 support:

| Bus | MMIO Base | Addr | Stock Name | Chip | Greenlight Role |
|---|---|---|---|---|---|
| **`i2c-0`** (`i2c1`) | `0x021a0000` | **`0x18`** | `aic310x` | **TI TLV320AIC310x** stereo audio codec | Main ALSA audio (`imx-ssi.0`, 48 kHz I2S) |
| **`i2c-1`** (`i2c2`) | `0x021a4000` | **`0x20`** | `adv7180` | **Analog Devices ADV7180** CVBS video decoder (`ident=0x41`) | **Backup camera** (`EIM_A16..A24` ALT2 → **`IPU2_CSI1`** → `/dev/video7`, BT.656-3 `0x04=0x57`, `LLC1` `0x1D=0x40`, IRQ `GPIO6_IO16` = GPIO 176) |
| **`i2c-2`** (`i2c3`) | `0x021a8000` | **`0x10`** | `auth-ic` | **Apple MFi 2.0C Auth Coprocessor** (`DeviceVersion=0x0003`) | **Native CarPlay auth!** Reset **`GPIO1_IO16`** (GPIO 16): assert `1` to wake/open session, `0` on close |

---

## 4. SPI Buses & Renesas VIP MCU

| Bus | MMIO Base | Device | Notes |
|---|---|---|---|
| `ecspi1` (`spi0.0`) | `0x02008000` | `mx25l6405d` NOR flash | **DISABLED in Greenlight!** |
| **`ecspi2` (`spi1.0`)** | **`0x0200c000`** | **Renesas VIP MCU** (`spidev1.0`) | **4 MHz (`4000000 Hz`), `SPI_MODE_3` (CPOL=1, CPHA=1), 8-bit** |
| `ecspi4` (`spi3.0`) | `0x02014000` | `spidev3.0` | Auxiliary SPI (unused in normal idle) |

### Complete Verified SoC GPIO Map (`/tmp/dbg/gpio` on `74.00.324A NA`)

| Linux GPIO | i.MX6 Pad | Stock Name | Direction / Polarity | Greenlight Role |
|---|---|---|---|---|
| **`gpio-16`** | `GPIO1_IO16` | `i2css_reset` | Output (`0` = sleep/reset, `1` = awake) | Apple MFi 2.0C reset/wake (`0` 30 ms → `1` 35 ms) |
| `gpio-19` | `GPIO1_IO19` | `DI_TV_DET` | Input | TV tuner detect |
| `gpio-21` | `GPIO1_IO21` | `DI_CAMERA_SEL` | Input | Camera select strap |
| **`gpio-42`** | `GPIO2_IO10` | `VIP SPI IRQ` | Input (falling-edge IRQ 298) | 1:1 Renesas VIP 20-byte SPI frame pacing |
| **`gpio-43`** | `GPIO2_IO11` | `DI_VIP_SHIFTR` | Input | Direct hardware Reverse gear sense (FMVSS 111!) |
| **`gpio-84`** | `GPIO3_IO20` | **`DO_WDI`** | Output (`1` → 300 µs → `0` every ≤ 500 ms) | **External Hardware Watchdog Kick (`SmWatchdog::touch`) — required for unlimited uptime!** |
| `gpio-87` | `GPIO3_IO23` | `DO_WDI_DISABLE` | Output (`0` = armed, `1` = disabled) | External watchdog arm/disable |
| `gpio-90` | `GPIO3_IO26` | `DO_SW_RESET` | Output (`hi`) | System reset |
| **`gpio-95`** | `GPIO3_IO31` | `DO_HOST1_PWR` | Output (`hi`) | 5 V VBUS enable for `usbh1` (SD card reader + USB Ethernet) |
| `gpio-101` | `GPIO4_IO05` | `DO_DEBUG_LED` | Output | Board debug LED |
| `gpio-103` | `GPIO4_IO07` | `DO_VIP_RESET` | Output (`hi`) | Renesas VIP reset |
| **`gpio-106`** | `GPIO4_IO10` | `DI_ACC_SENSE` | Input (`0` = ACC ON, `1` = ACC OFF) | Hardware ACC ignition sense |
| **`gpio-111`** | `GPIO4_IO15` | `DO_OTG_PWR` | Output (`hi`) | 5 V VBUS enable for `usbotg` (CarPlay USB hub) |
| **`gpio-112`** | `GPIO4_IO16` | `DO_BT_EN` | Output (`hi`) | TI `WL1285Q` Bluetooth enable |
| **`gpio-121`** | `GPIO4_IO25` | `DO_WL_EN` | Output (`hi`) | TI `WL1285Q` Wi-Fi power enable (`vmmc-supply`) |
| **`gpio-122`** | `GPIO4_IO26` | `DO_WL_IRQ` | Input (`IRQ_TYPE_LEVEL_HIGH`) | TI `WL1285Q` SDIO host wakeup IRQ |
| `gpio-134` | `GPIO5_IO06` | `DO_CODEC_RESET` | Output (`hi`) | TI `TLV320AIC310x` codec reset |
| `gpio-164/165` | `GPIO6_IO04/05` | `DI_LVDS_INT` / `LVDS_Line Fault` | Input | 7" LVDS serializer/touch IRQ & fault |
| `gpio-176` | `GPIO6_IO16` | `ADV7180 IRQ` | Input | `ADV7180` CVBS lock/status IRQ |

### Verified Renesas VIP SPI Wire Protocol (`ecspi2` / `/dev/spidev1.0`)
- **Bus config:** `4 MHz`, `SPI_MODE_3` (`CPOL=1, CPHA=1`), 8-bit, `cs_change = 0` in mainline Linux `spidev`, fixed 20-byte full-duplex transfer paced 1:1 by falling edge on `GPIO2_IO10` (GPIO 42).
- **Framing:** `[id_lo, id_hi, len(0..16), payload..., 0..., sum(frame[0..19]) & 0xff]`. Control frames (byte 19 = `0x00`): IDLE `[0x00, 0x00]`, ACK `[0xc1, 0x03]`, NACK `[0xc2, 0x03]`.
- **TX (i.MX6 → VIP, ASCII `'0'`/`'1'` payload):** `0x0002` SysHello (len 0), `0x0030` Heartbeat Resp (len 0), `0x0043` Power Hold, `0x004a` Mic Pwr, `0x004b` Cam Pwr, `0x0050` MAP Normal Mode, `0x0051` MAP Powerdown Ready.
- **RX (VIP → i.MX6, binary payload):** `0x0002` VIP Hello, `0x0031` HB Req, `0x0039` system ping, `0x0041`/`0x0044` Power Mode (`[02, 00]` = ACC OFF / Standby), `0x0084`/`0x0085` Commander rotary, `0x0086`/`0x0087` Commander/SWC buttons, `0x00c0` GPIO status (`[1]=CamPwrGood`, `[3]=Reverse`), `0x00e0` Day Mode, `0x00e1` `Safe_Shutdown` (len 0), `0x00e2` Ignition, `0x0118` Reverse Lamp (`[1]`).
- **Real-Silicon Verification:** **9,409 seconds (2 h 36 m) continuous uninterrupted endurance soak** on Mainline Linux `7.3.7-greenlight` with **`10,426 / 10,426` ACKs, `0` NACKs, `0` bad checksums, `1,778,807` VIP IRQs, `23,286` `DO_WDI` kicks, `0` kernel warnings, `107,362` live Wireless CarPlay frames, and `0 B` daemon RSS leak**, followed by clean ACC-OFF handshake directly to **`0.001–0.002 A @ 12.02 V` (`0.02 W`, `cmu_power_state = sleep`)** on DPS-150! *(Operational note discovered during the 2.6 h soak: run projection daemon logging at `RUST_LOG=warn` or bounded ring buffer — never unbounded `debug` logging to RAM tmpfs.)*

---

## 5. Display, GPU, VPU & Camera

| Subsystem | Hardware | Mainline Driver | Notes |
|---|---|---|---|
| **Display** | 7" 800×480×32 LVDS (`ldb=sin0`) | `imx-drm` + `imx-ldb` | Preserves `PLL5_VIDEO` across soft-kexec; `fb0 @ 0x18000000` |
| **GPU** | Vivante GC2000 (3D `0x00130000`), GC320 (2D `0x00134000`), GC355 (VG `0x02204000`) | `etnaviv` | Upstream Mesa OpenGL ES 2.0 |
| **Video Decode** | Chips&Media CODA960 (`0x02040000`, IRQ 44) | `coda-vpu` + ARMv7 NEON | `coda-video-decoder` at `/dev/video12` (stock v2.1.8 fw vs mainline v3.1.1); OpenH264 + ARMv7 NEON SIMD (`3.14 ms` CSC, `13.48 ms` total) |
| **Backup Camera** | `ADV7180` (`i2c-1 @ 0x20`) → **`IPU2_CSI1`** (`EIM_A16..A24` ALT2, daisy-chain `0x1`) | `adv7180` + `imx-media` | **Verified live `/dev/video7` (720×480 UYVY BT.656-3)**: requires `0x04=0x57` (BT.656-3 + `TIM_OE`) and `0x1D=0x40` (`EN_LLC=1, TRI_LLC=0`); `IPU1` skips reset while `IPU2` runs clean reset |
| **Touchscreen** | `LVDS TouchScreen` (`/dev/ttymxc0` 230400 8E1 + `DI_LVDS_INT` GPIO 164) | Transient open/close in `lvds_uart.rs` | Keeping `/dev/ttymxc0` closed when `DI_LVDS_INT` is idle eliminates `imx-uart` RX-flood soft resets (`RX_FLOOD_COUNT = 0`) |

---

## 6. Audio, Wi-Fi, Bluetooth & USB

| Subsystem | Hardware | Details |
|---|---|---|
| **Main Audio** | `TLV320AIC310x` (`i2c-0 @ 0x18`) ↔ `imx-ssi.0` (`0x02028000`) | 48 kHz I2S playback & capture |
| **BT Voice Audio** | `WL1285Q` ↔ `imx-ssi.1` (`0x0202c000`) | SCO/HFP voice path |
| **Wi-Fi (2.4 GHz AP)** | **TI WL1285Q** on `usdhc2` (`0x02194000`, SDIO `mmc0`) | Power enable `GPIO4_IO25` (GPIO 121), IRQ `GPIO4_IO26` (GPIO 122), firmware `wl128x-fw-5-mr.bin` (`Rev 7.3.10.0.142`). **Wireless CarPlay discovery requires:** (1) stripping `0x7f`/`0x3b` IEs in `wlcore` AP templates (`SCAN_RESULT_NET_FLAGS = ()`) and (2) Apple's `00:A0:40` CarPlay Vendor IE (`vendor_elements` + `assocresp_elements` with `0x0022` flags + BT & Wi-Fi MAC TLVs — implemented cleanly in `crates/greenlight-hal-mazda-gen1/src/carplay_ie.rs`) |
| **Bluetooth** | **TI WL1285Q** (`TI_ST` / `hci_ll`) | RFKILL/enable **`GPIO4_IO16`** (GPIO 112), firmware `TIInit_10.6.15.bts` |
| **USB OTG (`usb1`)** | `fsl-ehci.0` / `fsl-usb2-udc` (`0x02184000`, IRQ 75) | CarPlay USB Hub (`0508:b002` + `0424:2530` bridge) |
| **USB Host (`usb2`)** | `fsl-ehci.1` (`0x02184200`, IRQ 72) | Internal Hub (`0424:2640`) → **SD Card Reader (`0424:4040`)** + bench USB Ethernet (`05ac:1402` ASIX AX88772) |

---

## 7. Factory Cold-Boot Timeline (Why Early Kexec Beats ~28 s Stock)

- `+0.17 s`: `IBC 1.68.21`
- `+0.67 s`: Stock 3.0.35 kernel decompress
- `+1.05 s`: `mxc_sdc_fb` initializes `fb0 @ 0x18000000`
- `+1.25 s`: `v4lcapture` starts streaming `ADV7180`
- `+1.64 s`: `LVDS[61] BrightNessLevel = 5000` (7" backlight ON)
- `+5.71 s`: `vim_app` attaches to `cmu_io` (GPIO 42) + `spidev1.0`
- `+6.52 s` → `+8.70 s`: `boot-select` hook (proven **8.86 s** cold boot to live Linux 7.3.7 UI!)
- `+28.0 s`: Stock Mazda Connect Opera UI finally interactive
