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
| **`gpio-43`** | `GPIO2_IO11` | `DI_VIP_SHIFTR` | Input (**raw active-HIGH**: `0` = normal, `1` = Reverse; stock 3.0.35 sysfs inverted via `active_low=1`) | Direct hardware Reverse gear sense (FMVSS 111!) |
| **`gpio-84`** | `GPIO3_IO20` | **`DO_WDI`** | Output (`1` → 300 µs → `0` every ≤ 500 ms) | **External Hardware Watchdog Kick (`SmWatchdog::touch`) — required for unlimited uptime!** |
| `gpio-87` | `GPIO3_IO23` | `DO_WDI_DISABLE` | Output (`0` = armed, `1` = disabled) | External watchdog arm/disable |
| `gpio-90` | `GPIO3_IO26` | `DO_SW_RESET` | Output (`hi`) | System reset |
| **`gpio-95`** | `GPIO3_IO31` | `DO_HOST1_PWR` | Output (`hi`) | 5 V VBUS enable for `usbh1` (SD card reader + USB Ethernet) |
| `gpio-101` | `GPIO4_IO05` | `DO_DEBUG_LED` | Output | Board debug LED |
| **`gpio-102`** | `GPIO4_IO06` (`KEY_COL0`, `0x020e01f8 = 0x15`) | **`DO_RS485_BUF_EN`** | Output (`lo` = `0`, RS-485 RX enable) | **`UART5` (`/dev/ttymxc4`) RS-485 transceiver direction enable (`jciTds` / `SDLP`)** |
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
- **TX (i.MX6 → VIP, ASCII `'0'`/`'1'` payload):** `0x0002` SysHello (len 0), `0x0030` Heartbeat Resp (len 0), `0x0043` Power Hold, `0x0048` Emergency, `0x004a` Mic Pwr, `0x004b` Cam Pwr, `0x0050` MAP Normal Mode, `0x0051` MAP Powerdown Ready, `0x0160` SPI Comm Ready (len 0, `vim_app::iuc_sendSPICommReady @ 0xf338`), `0x020a` MAP Boot Fail.
- **RX (VIP → i.MX6, binary payload; 10-bit `msg_id` masked `0x000..=0x3ff` in `vim_app::iuc_Rx_Process_Request @ 0xd60c`):** `0x0002` VIP Hello, `0x0031` HB Req, `0x0037` self-reset/status, `0x0039` system ping, `0x0041`/`0x0044` Power Mode (`[02, 00]` = ACC OFF / Standby), `0x0081`/`0x0083` ATOD / Battery Monitor response (`0xda84..0xdaf8`), `0x0084`/`0x0085` Volume rotary, `0x0086`/`0x0087` Commander rotary, `0x008a` all buttons released + `0x008b..=0x00bb` Commander/SWC buttons, `0x00c0` GPIO status (`[1]=CamPwrGood`, `[3]=Reverse`), `0x00e0` Day Mode, `0x00e1` `Safe_Shutdown` (len 0; also asserted by VIP on battery voltage OOB), `0x00e2` Ignition, `0x0100` Wheel Speed (`0xdc34`), `0x0116` Yaw Rate (`0xdc50`/`0xdef0`), `0x0118` Reverse Lamp (`[1]`, `0xdc70`), `0x011e` Engine Info 1 (`0xdce0`/`0xdf04`), `0x0144` VBS Ready (`0xdd00`), `0x0175` periodic bench VBS frame (`[02, 0f, ff, ff]`).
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
| **Wi-Fi (2.4 GHz AP)** | **TI WL1285Q** on `usdhc2` (`0x02194000`, SDIO `mmc0`) | Power enable `GPIO4_IO25` (GPIO 121), IRQ `GPIO4_IO26` (GPIO 122), firmware `wl128x-fw-5-sr.bin` (`Rev 7.3.10.0.142`, single-VIF AP/STA). **Wireless CarPlay discovery requires:** (1) stripping `0x7f`/`0x3b` IEs in `wlcore` AP templates (`SCAN_RESULT_NET_FLAGS = ()`) and (2) Apple's `00:A0:40` CarPlay Vendor IE (`vendor_elements` + `assocresp_elements` with `0x0022` flags + BT & Wi-Fi MAC TLVs — implemented cleanly in `crates/greenlight-hal-mazda-gen1/src/carplay_ie.rs`) |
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

---

## 8. Issue #4 Milestone 3 Recon — `VBS_RADIO`/`VBS_AM`, `UART5` RS-485 (`jciTds` / `SDLP`), `ATOD 0x0081`/`0x0083`, & `GPIO43` Polarity

*All facts below are strictly separated into **evidence-backed binary/hardware observations** vs. **remaining stock-NAND / bench items** (never extrapolated; live TAU TX/RX stays opt-in until vehicle testing per `AGENTS.md` §4).*

### 8.1 Verified Stock Mazda v74 `VBS_RADIO` & `VBS_AM` VIP SPI Protocol (`0x0100..=0x01ff`)

Extracted directly from unstripped `74.00.324A NA` binaries `/jci/vim/vim_app`, `/jci/vbs/modules/libjcimod_can.so`, `/jci/vbs/modules/libjcimod_radio.so`, and `/jci/vbs/modules/libjcimod_am.so`:

- **1:1 MsgID pass-through:**
  - **TX:** `libjcimod_can.so::VBS_BUS_CAN_SendHandler @ 0x89d8` sends `(msg_id, len, data[])` straight via `VIMC_SendMessage` → `vim_app` → 20-byte VIP SPI frame (`ecspi2`).
  - **RX:** `vim_app::iuc_Rx_Process_Request @ 0xd60c..0xdd64` masks RX `msg_id` to 10 bits (`0x000..=0x3ff`), intercepts five non-radio VBS IDs (`0x0100` Wheel Speed @ `0xdc34`, `0x0116` Yaw Rate @ `0xdc50`/`0xdef0`, `0x0118` Reverse Lamp @ `0xdc70`, `0x011e` Engine Info 1 @ `0xdce0`/`0xdf04`, `0x0144` VBS Ready @ `0xdd00`/`0x1be18`; plus TX `0x0160` SPI Comm Ready @ `0xf338` and live-bench periodic `0x0175` `[02, 0f, ff, ff]`), and forwards **every** `0x0100..=0x01ff` frame verbatim via `iuc_queueMessage @ 0xdd60` → `libjcimod_can.so::VBS_BUS_CAN_VIM_Data_Received_Cb @ 0xa8b0` → `MODCAN_DataReadyToParse_Private @ 0x19018`.

#### Verified TX MsgIDs (CMU → VIP SPI → Private CAN → TAU/AMP)

| MsgID | Len | Payload Layout | Source Binary & VA Offset |
|---|---|---|---|
| **`0x0182`** | 3+ | `[0xA0, sub_cmd, ...]` (`0x0D` ElectricField, `0x0E` TestMode, `0x11` AutoStore, `0x12` Control1) | `libjcimod_radio.so` |
| **`0x0183`** | 3 | `[0xA0, sub_cmd, val]` (`0x13` PTY, `0x14` AF, `0x15` REG, `0x16` HD On/Off, `0x17` TA) | `libjcimod_radio.so` |
| **`0x0187`** | 3–4 | Volume: `[0xA0, 0x25, vol (0..64)]`; Mute: `[0xA0, 0x24, 0x01(unmute)\|0x02(mute), mute_type]` | `libjcimod_am.so @ 0x4f68, 0x5368, 0x64bc`, `libjcimod_radio.so @ 0x19264, 0x19594` |
| **`0x0189`** | 3 | `[0xA0, param, val]` (`0x2C` Bass, `0x2E` Treble, `0x30` Fader, `0x32` Balance, `0x34` ASL, `0x83` Centerpoint, `0x84` AudioPilot) | `libjcimod_am.so @ 0x4644` |
| **`0x0192`** | 3 | Tune Up: `[0xA0, 0x01, steps]`; Tune Down: `[0xA0, 0x02, (-steps)&0xff]`; Seek: `[0xA0, 0x03, arg]`; QuickSeek: `[0xA0, 0x05, arg]`; Scan: `[0xA0, 0x06, arg]` | `libjcimod_radio.so @ 0x163c8, 0x165d0, 0x166e8, 0x16808` |
| **`0x019f`** | 3 | `[0xA0, 0x53, arg]` (HD Radio PSD request) | `libjcimod_radio.so` |
| **`0x01a1`** | 8 | **Direct Tune:** `[0xA0, 0x09, step_lo, step_hi, pi_lo, pi_hi, sps_no, sub_band]` (`sub_band = 0` for NA FM & NA AM) | `libjcimod_radio.so::VBS_RADIO_DirectControl_svc @ 0x1692c, 0x17de0` |
| **`0x01b4`** | 4 | **Audio Source / Band Switch:** `[0xA0, 0x68, new_src, old_src]` | `libjcimod_am.so::VBS_AM_SourceSelect_svc @ 0x5d6c, 0x5f2c` |
| **`0x01bb`** | 3 | `[0xA0, 0x45, arg]` (RDS RadioText request) | `libjcimod_radio.so` |
| **`0x01bd`** | 3 | `[0xA0, 0x4B, arg]` (HD Radio SIS request) | `libjcimod_radio.so` |
| **`0x01d5`** | 2 | `[0x95, 0x01]` (Poll TAU connection status → triggers RX `0x0195`) | `libjcimod_radio.so::vbs_radio_getTauStatus @ 0x14b18` |

- **Verified `VBS_AM` Source Indices (`libjcimod_am.so::VBS_AM_GetSourceString @ 0x8eb4..0x9060`):**
  `0x00`=`NONE`, `0x02`=`AM`, `0x03`=`FM`, `0x09`=`DAB`, `0x0E`=`CD`, `0x0F`=`AUX`, **`0x10`=`CMUMEDIA`** (CMU I2S/PCM audio through TAU!), `0x13`=`BTHF`, `0x14`=`NAVI`, `0x17`=`XM`.
- **Verified North America (`region == 2`) Frequency ↔ Step Formulas (`libjcimod_radio.so`):**
  - **NA FM (`0x16a24..0x16a74`, `0x1a7e0..0x1a840`, doubles `0x16d98`/`0x1abd8 = 87.7`, `0x16da0`/`0x1abe0 = 0.2`, `0x1abe8 = 107.9`):**
    `step = ((freq_khz - 87_700) / 200) + 1` (`1..=102` → **`87.7..=107.9 MHz`**; note base is **`87.7 MHz`**, NOT `87.5 MHz`!).
  - **NA AM (`0x16f94..0x16fd8`, `0x1ad7c..0x1addc`, `0x17258 = 530`, `mov r3, #10`, doubles `0x1b104 = 530.0`, `0x1b108 = 10.0`, `0x1b10c = 1710.0`):**
    `step = ((freq_khz - 530) / 10) + 1` (`1..=119` → **`530..=1710 kHz`**; `sub_band = 0`).

#### Verified RX MsgIDs (TAU/AMP → Private CAN → VIP SPI → CMU)

All RX messages use **LSB-first packed PID bitmasks** (`libjcimod_can.so::MODCAN_GetDataOnePIDMask @ 0x9c88`, `MODCAN_GetDataTwoPIDMask @ 0x9550`) with **little-endian 16-bit fields** (`MODCAN_GetIndividualData @ 0x9310..0x9344`). Present fields pack sequentially with zero padding starting at `data[1]` (or `data[2]` when `data[0] & 0x80` extends to a 2-byte mask on `0x0197`).

| MsgID | Mask | Verified Field Table (LSB-first) | Source Binary & VA Offset |
|---|---|---|---|
| **`0x0195`** | 1B | bit0 TAU Type (1B), bit1 Dest Code (1B), bit2 XM Config (1B), **bit3 ConnectStandby (1B: `0`=Standby, `1`=Connected, `2`=Disconnected)**, bit4 RSES (1B), bit5 AUX (1B), bit6 DAB (1B) | `libjcimod_can.so @ 0x19e44 -> VBS_BUS_CAN_TAU_Status @ 0x147e0` |
| **`0x0196`** | 1B | bit0 `0xa090` AntB Status (1B), **bit1 `0xa091` Stereo Indicator (1B)**, bit2 `0xa092` Preset Ch Num (1B) | `libjcimod_can.so @ 0x19c2c -> VBS_BUS_CAN_Radio_Status @ 0x144d0` |
| **`0x0197`** | 1B/2B | **bit0 `0xa095` `[ReceivedPTY, SelectedPTY]` (2B)**, bit1 AF (1B), **bit2 TP (1B)**, bit3 REG (1B), bit4 TPTA (1B), bit5 RcvdPSN (1B), bit6 NewData (1B); if `data[0]&0x80`: bit7 RDS Msg (1B), bit8 Alarm (1B), **bit9 TrafficInt/TA (1B)**, bit10 RDS Rx Status (1B), **bit11 `0xa0a1` RDS PI Code (`u16_le`)** | `libjcimod_can.so @ 0x19b20 -> VBS_BUS_CAN_RDS_Status @ 0x13754` |
| **`0x0198`** | 1B | **bit0 `0xa08e` `[mode, band_type]` (2B)** (`band_type`: `0x00`=FM, `0x10`/`0x11`/`0x21`=AM; `mode`: `0`=Normal, `6`/`7`/`8`/`10`=Seek/Scan/AutoStore), **bit1 `0xa050` Tuned Frequency Step (`u16_le`)**, **bit2 `0xa0a3` 8-byte RDS PS Station Name (8B)** | `libjcimod_can.so @ 0x198f8 -> VBS_BUS_CAN_PSN_Status @ 0x188b8` (`0x18914..0x18d98`) |
| **`0x0199`** | 1B | HD Radio Status | `libjcimod_can.so @ 0x19c84` |
| **`0x019d`** | 1B | AMP SoundSelect (`sourceIndex`, `interruptIndex`, `duckingState`) | `libjcimod_can.so @ 0x1a6f0` |
| **`0x01b3`** | 1B | TAU Source Change (`[SourceOn, SourceOff]`) | `libjcimod_can.so @ 0x198c0` |
| **`0x01b5`** | 1B | bit0 `0xa03e` 7-byte RF metrics: **`[electric_strength (RSSI), offset, contiguity, multipath, quality, auto_gain, pilot]`** | `libjcimod_can.so @ 0x1a6b8 -> VBS_BUS_CAN_TAU_TestMode_Response` |
| **`0x01bc`** | 1B | Multi-frame RDS RadioText response | `libjcimod_can.so @ 0x1a680` |

### 8.2 Verified `UART5` RS-485 (`jciTds` / `SDLP`), `ATOD 0x0081`/`0x0083`, & `GPIO43` Polarity

1. **`UART5` (`/dev/ttymxc4`) RS-485 + `DO_RS485_BUF_EN` + IOMUXC Pinmux:**
   - **Controller & IRQ:** `imx-uart.4` (`&uart5` / `serial@21f4000`, `0x021f4000..0x021f4fff`, GIC **IRQ 62** = SPI 30 + 32, `/dev/ttymxc4` major 207 minor 20). Stock 3.0.35 kernel logs `imx-uart imx-uart.4: Enable IRTS and CTSC` (no HW RTS/CTS) and `UCR1 = 0x00000221` (`cmu-recon.txt:350-351`, `m5-regs-and-fds.txt:122`).
   - **Direction Enable GPIO:** **`gpio-102` = `GPIO4_IO06` = `MX6QDL_PAD_KEY_COL0__GPIO4_IO06` (`DO_RS485_BUF_EN`)**, verified by live `devmem 0x020e01f8 = 0x15` (ALT5 GPIO), `/tmp/dbg/gpio` (`out lo`), and `/sys/devices/virtual/gpio/DO_RS485_BUF_EN` (`dir=out val=0`, `active_low = 0`). Stays `LOW` (`0`) for receive-only RS-485 operation.
   - **UART5 TX/RX Pads:** `CSI0_DAT14/15` are **proven eliminated** (`devmem 0x020e0290`/`0x020e0294 = 0x15` ALT5 GPIO, `gpio-161 DO_GPS_RESET` on `CSI0_DAT15`), and both UART5 RTS/CTS pad pairs are claimed as GPIOs (`gpio-110/111`, `gpio-164/165`). **`KEY_COL1` (`0x020e0200`, ALT4) / `KEY_ROW1` (`0x020e0204`, ALT4)** is the only remaining i.MX6Q pad pair for `UART5` — right next to `KEY_COL0` (`DO_RS485_BUF_EN`). Because TX/RX swap orientation (`IOMUXC_UART5_UART_RX_DATA_SELECT_INPUT @ 0x020e0940`) has not yet been read via `devmem` on stock boot, `board/mazda-gen1/imx6q-mazda-cmu.dts` safely **omits `pinctrl-0`** (preserving stock IOMUXC across kexec) and deletes `dmas`/`dma-names` for deterministic PIO RX.
   - **Serial Mode & Baud Rate:** Stock Mazda v74 `jciTds` (`/jci/tds/svcjcitds.so`) uses Harman/JCI **SDLP (Serial Data Link Protocol)** (`uart-greenlight-hw10e.log:909-918`):
     - `sdlp_serial_if.c:276`: `Initialized ChBuf with size 16384 bytes`
     - `sdlp_serial_if.c:310`: `Success in opening the serial port device for read-only!` (`O_RDONLY`)
     - `sdlp_serial_if.c:369`: `Success in setting baud rate as 4101 kbps` — **`4101` decimal == `0o10005` == `libc::B500000` (`500,000 bps`)** in Linux `<asm-generic/termbits.h>` (JCI printed the `speed_t` enum constant verbatim).
     - `sdlp_protocol.c:454`: `RX Memory: Allocated 100 x 16 blocks of data memory`; `sm.conf:514-515` pins `jciTds` to CPU1 (`affinity_mask="0x02"`) matching IRQ 62 (`SW00126089`).

2. **`ATOD 0x0080 [0x03]` → `0x0081` Battery Monitor & VIP Hard-Cut Ceiling *(Bench-Calibrated on Real Silicon!)*:**
   - Disassembly of `/jci/vim/vim_app::iuc_Rx_Process_Request @ 0xda84..0xdaf8` and stock `libjcitaplgatodl.so` plus live 16-channel sweep (`12.02 V` vs `13.20 V`) verified the exact request/response protocol:
     - **Host TX request:** `msg_id = 0x0080`, `len = 1`, `payload = [0x03]` (ADC channel 3; responds live throughout ACC-OFF power-hold; `0x0082` returns empty `0x0083 len=0`).
     - **VIP RX response:** `msg_id = 0x0081`, `len = 2`, `byte_offset = 0`, `width = U16 LittleEndian` (10-bit ADC count).
   - **7-point PSU calibration (`11.50 V`..`14.20 V`):** `14.20 V → 763`, `13.20 V → 708`, `12.60 V → 675`, `12.20 V → 654`, `12.02 V → 646`, `11.90 V → 638`, `11.50 V → 616` → **`18.367 mV/LSB + 186 mV`** (`board/mazda-gen1/atod-calibration.json`, all 5 intermediate residuals within `±31 mV`). Staged into initramfs RAM `/etc/greenlight/atod-calibration.json`; Layer-1 `vip.rs` remains fail-closed unless an explicit `AtodCalibration` is loaded.
   - **Empirical VIP Power-Hold Hard-Cut Ceiling (`MSG_POWER_HOLD 0x0043='1'`):** With ACC OFF at `T = 0.000 s`, USB/SD rail drops at `T + 0.130 s`, `gpio106` rises at `T + 0.238 s`, VIP sends `0x0044 [02, 00]` at `T + 1.032 s` and `0x0041 [02, 00]` at `T + 3.716 s`, secondary rail drops at `T + 18–20 s` (`0.52 A → 0.336 A`), and VIP **hard-cuts power at `T + 63.82 s` (exact `60.0 s` post-`0x0041`, zero `0x00e1` warning)** → `0.002 A` deep sleep at `64.58 s`. Mazda Gen-1 daemon post-drive/pre-wake holds are clamped to `<= 50 s` (`45 s` calibrated / `35 s` uncalibrated; `53 s` Pre-Wake VIP ceiling) to guarantee `>= 10 s` clean-teardown margin.

3. **`GPIO43` (`GPIO2_IO11` / `DI_VIP_SHIFTR`) Active-HIGH 5-Way Double-Inversion Proof:**
   - Raw hardware pin in live stock `/tmp/dbg/gpio` at idle (not in Reverse): `gpio-43 (DI_VIP_SHIFTR) in lo` (`0`).
   - Stock 3.0.35 sysfs `/sys/devices/virtual/gpio/Reverse/value` at idle (`m0-gpio-and-init.txt:38`): `'1'` → proves stock 3.0.35 exported `Reverse` with `active_low = 1`.
   - All three stock Reverse consumers independently invert back:
     - `/jci/lvds/lvds_service::lvds_reverse_thread @ 0x137f0..0x1382c`: `'0'` → Reverse ON (`LVDS_PostToQue(3)`), `'1'` → Reverse OFF (`LVDS_PostToQue(4)`).
     - `/jci/system/svcjciblmsystem.so::system_hsrm_ReverseGearPoller @ 0xf8590..0xf8750`: `'0'` → `SYSTEM_SMM_ReverseOn()`, `'1'` → `SYSTEM_SMM_ReverseOff()`.
     - `/usr/bin/v4lcapture::CV4LPortPinListener::process @ 0x1feec`: `eor r0, r0, #1` (`'0'` → Reverse active, `'1'` → inactive).
   - Therefore, on raw Mainline Linux 7 `/sys/class/gpio/gpio43/value` (`active_low = 0`), **`GPIO43` is active-HIGH (`1` = Reverse ON, `0` = Normal)**.

### 8.3 Remaining Stock-NAND & Live-Bench Verification Items

| Item | Why Still Gated / Deferred | Exact Target to Pull / Measure |
|---|---|---|
| **Live vehicle / donor TAU validation of `VBS_RADIO` (`0x0192`, `0x01a1`, `0x01b4`, `0x0195..0x0198`, `0x01b5`)** | Wire framing & NA step math are 100% binary-verified from `74.00.324A NA` `libjcimod_{radio,am,can}.so`, but bench lacks a physical TAU so `vip_radio_tx_enabled` / `vip_radio_rx_enabled` stay opt-in (`false`) by default. | Enable opt-in flags on vehicle / donor TAU; also confirm `0x0192` `SUBCMD_SEEK (0x03)` `arg` (`0x01`=Up / `0x02`=Down) live. |
| **Exact `SDLP` binary packet framing on `UART5`** | `RS485_BAUD = 500_000`, `O_RDONLY`, and `gpio-102` `LOW` are verified, while `JciTdsParser` `0xA5 0x5A` / `$TDS,...` framing remains provisional bench/sim framing. | Pull `/jci/tds/svcjcitds.so` (`sdlp_protocol.c`) from stock NAND rootfs (read-only) + capture live `/dev/ttymxc4` bytes with a TAU attached. |
| **Explicit `pinctrl_uart5` DTS node (optional)** | Omitting `pinctrl-0` works safely across soft-kexec, preserving stock `KEY_COL1`/`KEY_ROW1` muxing. | Read 5 IOMUXC registers via `devmem` on stock boot (`0x020e0200`, `0x020e0204`, `0x020e05d0`, `0x020e05d4`, `0x020e0940`) if explicit `pinctrl_uart5` is ever desired for cold boot. |
| **`GPIO43` live Reverse transition edge** | 5-way double-inversion proof establishes raw active-HIGH (`0` idle → `1` Reverse). | Confirm `0 -> 1` transition on `/sys/class/gpio/gpio43/value` when asserting bench Reverse trigger before enabling `LinuxReverseGpio` live. |
