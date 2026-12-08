# Greenlight OS Architecture

> For a concise 1-page overview, see the root [`ARCHITECTURE.md`](../ARCHITECTURE.md).

## 1. Philosophy: Two-Layer Pure-Rust Car HAL

Greenlight OS enforces a strict **two-layer hardware abstraction boundary** (audited by CI in `scripts/check-safety-invariants.sh --strict`):

- **Layer 1 (`greenlight-hal-mazda-gen1`):** The only crate that speaks directly to Mazda Gen-1 silicon and OEM buses — Renesas VIP SPI (`/dev/spidev1.0`), GPIO43 hardware Reverse (`DI_VIP_SHIFTR`), LVDS UART1 touch & backlight (`/dev/ttymxc0`), UART5 RS-485 tuner RDS, ADV7182 I2C status, Apple MFi 2.0C (`/dev/i2c-2 @ 0x10`), and TAU/Bose amplifier routing. Contains zero UI logic.
- **Layer 2 (All Other Workspace Crates):** Hardware-agnostic Rust depending strictly on `greenlight-hal` traits plus standard Linux interfaces (DRM/KMS, EGL/GLES2, V4L2 M2M, ALSA, BlueZ/D-Bus). Every Layer 2 crate builds and passes full unit/simulation suites on macOS and Linux using `greenlight-hal-sim`.

---

## 2. Product Deployment Modes & Zero-Brick Boot Model

### Strictly Two Deployment Modes

Greenlight OS does **not** deploy 4-partition SD card OS installs. The removable SD card slot is reserved strictly for user offline map packs, USB/SD music, and media files.

1. **Mode 1 — Plain 1-Partition FAT32 Live USB (Try-It-Out & Daily Testing):**
   - Uses `jci-autoupdate` + `greenlight-boot` staged kexec to launch Greenlight OS cleanly into RAM from a standard single-partition FAT32 USB drive.
   - On-demand crash-safe persistence (`greenlight-persist`) writes settings, presets, Wi-Fi PSK, and Bluetooth/CarPlay pairing state in atomic bursts into `greenlight-data/` alongside the `GLV1`-framed `greenlight-vault.bin` bundle, serialized across processes by `/run/greenlight/usb-fat32.lock` and unmounted cleanly between bursts.
   - Removing the USB drive guarantees a 100% stock factory Mazda Connect boot on the next power cycle.
2. **Mode 2 — `mzd-boot` (Planned Permanent Boot Path):**
   - Planned permanent non-USB boot integration that leaves stock OEM root partitions intact.

### Decoupled kexec & Zero-Brick Hardware Partitioning

- **Single-stage LZ4 boot:** A decoupled ~7.8 KiB `oc_kexec_jump-hw11.ko` module copies a verified single-stage **LZ4 `zImage`** (Mainline Linux `7.3.7`) into DDR3 staging memory and jumps on CPU0 without tripping the stock 3.0.35 kernel's `MODULES_VADDR` ceiling.
- **Default DTS hardware locks:** Internal non-volatile memories and unused blocks are disabled at the Device Tree level so Greenlight OS cannot brick the CMU:
  - `ecspi1` (`mx25l6405d` SPI NOR boot flash): `status = "disabled"`
  - `gpmi` (stock NAND rootfs): `status = "disabled"`
  - `usdhc3` (internal eMMC): `status = "disabled"`
  - `ocotp` (SoC eFuses): `status = "disabled"`
  - `gpu_vg` (Vivante 2D/VG core): `status = "disabled"`
- **Kconfig & CI guardrails:** 13 mandatory Zero-Brick Kconfig symbols (`# ... is not set`) and 11 automated safety/hygiene checks are enforced by `scripts/check-safety-invariants.sh --strict`.

---

## 3. Hardware Silicon Reality (Mazda Connect Gen-1 CMU)

| Hardware Block | Mainline Linux 7.3.7 Driver | Greenlight OS Role |
|---|---|---|
| **Dual-Core i.MX6D Cortex-A9** (`1 GiB` DDR3) | `arm` / `imx6q` | Primary application CPU running `greenlightd`, VPU/camera helpers, and networking |
| **Vivante GC2000 3D + GC320 2D** | `etnaviv` (Mesa GLES2 / `kmsro`) | Pure-Rust **60.0 fps** Kodo GLES2 compositor & EGLImage video/camera blending |
| **IPUv3 + LDB LVDS (`800×480 @ 60 Hz`)** | `imx-drm` + `imx-ldb` | Single DRM Master (`greenlightd`) VSYNC-locked scanout |
| **Chips&Media CODA960 VPU** | `coda` (V4L2 M2M) | Zero-copy hardware H.264 decode to NV12 DMABUF (`greenlight-vpu`) |
| **ADV7182 Differential CVBS + IPU2 IC** | `adv7180` (Patch `0012`) + `imx6-csi` | Hardware BT.601 CSC + `720→800` scale to `800×480` `RG16` DMABUF (`greenlight-v4l2-cam`) |
| **TI WL1285Q Combo** | `wl12xx` (`usdhc2`) + `hci_ll` | **2.4 GHz-only 1×1** Wi-Fi AP (Wireless CarPlay) + Bluetooth BR/EDR/LE |
| **TI TLV320AIC3106 Codec** | `snd-soc-tlv320aic3x` + `fsl-ssi` | 48 kHz I2S media/nav/voice/telephony playback & mic capture (Patch `0013`) |
| **Apple MFi 2.0C Coprocessor** | Direct `/dev/i2c-2 @ 0x10` + `GPIO1_IO16` | Native hardware authentication for Wireless & Wired CarPlay |
| **LVDS Display Controller** | `/dev/ttymxc0` (UART1) | 50 Hz 4-slot multi-touch input + hardware backlight duty (`0..=5000`) |

### TI WL1285Q 2.4 GHz Wi-Fi & TCP Tuning

The factory TI WL1285Q radio is **2.4 GHz-only 1×1** (it does not support 5 GHz). To keep wireless CarPlay smooth over 2.4 GHz on a 1×1 link:

- **AP & Firmware Power Mode:** `beacon_int=40`, `uapsd=0`, and kernel Patch `0014` (`WL1271_PSM_CAM=0` on first AP bring-up) eliminate ELP chip-sleep wakeup jitter.
- **Stock AP EDCA Queues:** `hostapd` configures Stock AP EDCA parameters (`tx_queue_data0..3`) alongside Patch `0004` (`beacon_int` resync on AP enable).
- **Early Channel Selection & TCP Bounds:** Early boot performs a fast 2.4 GHz scan with Channel 6 preference when clear, and sets Open Connect-aligned TCP socket buffer bounds (`tcp_rmem = 4096 262144 1048576`, `tcp_wmem = 4096 65536 770048`, `rmem_max`/`wmem_max = 4194304`).

---

## 4. Safety-Critical Backup Camera Pipeline (FMVSS 111)

Federal Motor Vehicle Safety Standard **FMVSS 111** (49 CFR § 571.111) mandates rear visibility within **2.0 seconds** of shifting into Reverse.

```text
  [Analog CVBS Camera]
          │
          ▼
  [ADV7182 @ i2c-1:0x20] ──► [IPU2 CSI1] ──► [IC_PRP] ──► [IC_PRPVF]
                                                           • Hardware BT.601 YUV->RGB CSC
                                                           • Hardware 720->800 horiz. scale
                                                           • 800x480 RG16 (RGB565) x4 CMA bufs
                                                                      │
                                                    VIDIOC_EXPBUF + SCM_RIGHTS
                                                    (/run/greenlight/camera.sock)
                                                                      ▼
  [GPIO43 (5 ms) OR VIP SPI] ──► greenlightd (0 ms preemption) ──► Isolated GC2000
                                                                   GL_TEXTURE_2D EGLImage
                                                                   (SHM fallback if needed)
```

1. **0 ms Unconditional Preemption:** Dual-source Reverse detection (`GPIO43` `DI_VIP_SHIFTR` sampled at `T=0` and polled every `5 ms`, OR-ed with VIP SPI) immediately preempts Kodo UI, CarPlay, and Night Auto Screen-Off, enforces safety minimum brightness, and blocks all Commander/touch HID forwarding to CarPlay.
2. **Zero-Copy Hardware Pipeline (`greenlight-v4l2-cam`):** `ADV7182` differential CVBS and BT.656-4 framing are owned exclusively by the kernel driver (Patch `0012`); `greenlight-v4l2-cam` captures `800×480` `V4L2_PIX_FMT_RGB565` (`RG16`), exports 4 CMA buffers once via `VIDIOC_EXPBUF`, and transfers them over `/run/greenlight/camera.sock` (`REGISTER_BUFFERS_V2`) into an isolated GC2000 `GL_TEXTURE_2D` `EGLImage` in `greenlightd` (with automatic 2-slot RGB565 SHM fallback at `/dev/shm/greenlight-camera.bgra`).
3. **Speed-Aware VIP `0x004b` Smart Keep-Warm:** Rather than cold-starting the camera on every shift into Reverse, `vip_loop.rs` drives `MSG_CAM_PWR_EN` (`0x004b`) using vehicle speed (`VIP 0x0100`):
   - **Boot Detect (`30 s`):** Powers camera on ACC-ON to verify physical ADV7182 signal lock.
   - **Low-Speed Pre-Warm (`< 15 km/h` ON):** Keeps `0x004b='1'` while parking/maneuvering so `greenlight-v4l2-cam` pre-locks ADV7182 in the background for near-instant Reverse display.
   - **Highway Shutoff (`>= 20 km/h` for `10 s` OFF):** Drops `0x004b='0'` at cruising speed to avoid continuous camera heat/wear.
   - **ACC-OFF Immediate `'0'`:** Drops camera power immediately on ACC-OFF.

---

## 5. Wireless CarPlay Pipeline & `< 16 ms` Hot-Screen Switching

Greenlight OS keeps a clean external receiver boundary — **no proprietary or unlicensed CarPlay stack is vendored into this repository**. Any compatible receiver attaches over documented local IPC contracts:

- **Continuity & Mode Arbitration (`/run/greenlight/carplay-continuity.sock`):** Non-blocking NDJSON Unix IPC (`greenlight-carplay`) for session state, `NightModeSync`, `CallTimerTracker`, turn-by-turn HUD guidance, `AltAudioState` / nav gain, and non-screen mode domains (`mainAudio`, `turnByTurn`, `phoneCall`, `speech`).
- **Low-Latency Input (`UDP 127.0.0.1:49876`):** `greenlightd` forwards multi-touch (`T`/`MT`, 4.0 ms burst guard so all jittered 50 Hz LVDS polls reach the receiver's **50→60 Hz PWL-EMA touch resampler** + video-frame PLL) and coalesced rotary/media HID reports strictly when `!reverse && screen == Screen::CarPlay && !sleeping`.
- **Zero-Copy Video (`/run/greenlight/vpu-stream.sock` → `/run/greenlight/video.sock`):** The receiver streams H.264 NALUs over `/run/greenlight/vpu-stream.sock` directly into `greenlight-vpu` (CODA960 V4L2 M2M hardware decode, Patch `0001` `disable_reorder`), which exports NV12 DMABUFs via `SCM_RIGHTS` on `/run/greenlight/video.sock` straight into `greenlightd`'s GC2000 `GL_TEXTURE_EXTERNAL_OES` `EGLImage` (with `< 1 us` right-edge luma sampling for automatic Daylight Pearl / Night Smoked adaptation).
- **Instant `< 16 ms` Home / Reverse ↔ CarPlay Hot-Screen:** `greenlightd` never tears down AirPlay Screen TCP via wire `ChangeModes(screen: Take/Borrow)` when switching to Home or Reverse (paired with `GL_OEM_RETURN_TAKE_SCREEN=0`). AirPlay Screen TCP and CODA960 DMABUF decoding stay live in background while local HID gates route touch/knob input to Greenlight. A per-session `carplay_initial_focus_done` guard blocks unrelated repeated `ModesChanged(Controller)` snapshots from yanking the driver off Home/Settings/FM, while discrete OEM return requests work repeatedly, transient Call/Siri borrows still auto-focus, and the 600 ms Commander `Home` long-press gesture is preserved.
- **Android Auto Status:** Android Auto support was **archived at `v1.0.2`**; current active development focuses exclusively on Wireless CarPlay and native Greenlight OS functionality.

---

## 6. Kodo GLES2 Compositor, TAU Audio Parity & `0.002 A` Deep Sleep

### Kodo GLES2 60.0 FPS UI (`greenlight-kodo`)
- Pure-Rust GLSL ES 1.00 renderer on Vivante GC2000 (`etnaviv`) with MSDF typography, spring-physics rotary navigation, and zero webviews.
- **GC2000 Pass & Fillrate Hard Gates:** Unit tests enforce single fullscreen pass, zero fullscreen blended passes, zero hot-loop allocations, `vol_veil_ran == false` on native dark screens (`<= 125k` blended px on Home + Volume HUD), and `<= 95k` blended px on Settings inline phone expansion.
- **Real-Car Ergonomics:** Macro Right Crescent Volume HUD v2 (`20 px` arc, `56 px` stream icon, zero quarter dashes, strictly monotonic `v^0.68` perceptual audio taper with exact `v^(1/0.68)` touch drag, flat Daylight Pearl vs smooth Night OLED materials, Quiescent Slate Mute) and a subtle **+15% ISO 15008 readability scale pass** (`>= 22 px` floor).

### Bose & Non-Bose TAU Audio Parity
- Both Bose (`AmpTypes=1`) and Non-Bose (`AmpTypes=0`) amplifiers share identical VIP TAU framing (`0x019b` live status, `0x01aa` entertainment mute, `0x01b4` route/stream, `0x0187` mute/nav control, `0x0240`/`0x0242` last mode, `0x0100` wheel speed) with `0..=63` per-stream levels.
- **Stock Mazda Mute Latch:** Mute affects **Music only** at any time (even while Nav or Phone volume is latched) without overwriting the active Nav/Phone volume latch.
- **Zero-Unsolicited Volume HUD:** A `500 ms` initial boot settle window (`first_amp_rx_ms`) swallows TAU's double-`0x019b` boot burst, and `last_external_hal_stream` silently syncs stream-switch echoes (`TX 0x01b4` / `TX 0x0187`) with zero timer blind spot so a real knob turn `55 ms` later opens the HUD immediately.

### Power Management (`0.002 A` ACC-OFF Deep Sleep)
1. **Boot & Active:** `vip_loop.rs` maintains Renesas VIP SPI keepalive (`DO_WDI` + `VIP_HBMON`) and tracks `ACC_Sense` / ignition / battery voltage (`0x0080` A/D).
2. **ACC-OFF Shutdown:** Immediately drops camera power (`0x004b='0'`), stops projection, completes crash-safe `greenlight-persist` flush + RO unmount well ahead of Mazda's `410 ms` USB power cut, signals `MAP_Powerdown_Ready=1`, releases `Power Hold=0`, and halts so the VIP MCU cuts i.MX6 rails cleanly to factory **`0.002 A`** deep sleep.
