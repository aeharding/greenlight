# Greenlight OS Architecture

Greenlight OS replaces legacy OEM infotainment software on 2014+ Mazda Connect Gen-1 CMUs with a memory-safe **Mainline Linux 7.3.7 + Rust** daily-driver stack built around zero-brick hardware isolation, FMVSS 111 backup-camera safety, and locked **60.0 fps** GLES2 graphics. For detailed protocol and subsystem notes, see [`docs/architecture.md`](docs/architecture.md).

```text
                       ┌──────────────────────────────────────────────────────────┐
                       │         greenlightd (Sole DRM Master, 800x480@60Hz)      │
                       │  Kodo GLES2 UI (Vivante GC2000) │ Subsystems & Power FSM │
                       └──────▲──────────────────▲─────────────────▲──────────────┘
                              │                  │                 │
     /run/greenlight/         │ DMABUF NV12      │ DMABUF RG16     │ Continuity NDJSON +
     vpu-stream.sock          │ (video.sock)     │ (camera.sock)   │ UDP HID (50->60 Hz)
  ┌───────────────────┐  ┌────┴───────────┐ ┌────┴──────────────┐ ┌┴─────────────────────┐
  │ External CarPlay  ├──► greenlight-vpu │ │greenlight-v4l2-cam│ │ greenlight-hal       │
  │ Receiver (ABI)    │  │ (CODA960 VPU)  │ │(ADV7182->IPU2 IC) │ │  ├─ hal-mazda-gen1   │
  └─────────▲─────────┘  └────────────────┘ └─────────▲─────────┘ │  └─ hal-sim (host)   │
            │                                         │           └──────────▲───────────┘
   MFi 2.0C │ WL1285Q 2.4 GHz AP + BlueZ      ADV7182 CVBS         VIP SPI / LVDS / ALSA / GPIO43
```

## 1. Deployment Modes (Strictly Two)

Greenlight OS does **not** use 4-partition SD card OS installs. The removable SD card slot is reserved strictly for user offline maps, music, and media.

1. **Plain 1-Partition FAT32 Live USB (Try-It-Out & Daily Testing):** Boots via `jci-autoupdate` + `greenlight-boot` staged kexec directly into RAM. Crash-safe persistence writes on-demand bursts to `greenlight-data/` plus the `GLV1` `greenlight-vault.bin` bundle, serialized by `/run/greenlight/usb-fat32.lock` and cleanly unmounted between writes. Pulling the USB drive returns to stock Mazda Connect on the next power cycle.
2. **`mzd-boot` (Planned Permanent Boot Path):** Permanent non-USB boot integration without modifying stock OS root partitions.

## 2. Zero-Brick Hardware Partitioning & Single-Stage LZ4 Boot

- **Decoupled kexec handoff:** A ~7.8 KiB `oc_kexec_jump-hw11.ko` trampoline jumps from the stock kernel into a single-stage **LZ4 `zImage`** (Mainline Linux `7.3.7`) staged in DDR3, bypassing the stock kernel's module address-space ceiling.
- **Hardware-disabled internal flash in default DTS:** `ecspi1` (NOR), `gpmi` (NAND), `usdhc3` (eMMC), `ocotp` (eFuses), and `gpu_vg` are explicitly `status = "disabled"`.
- **CI enforcement:** 13 mandatory Zero-Brick Kconfig locks and 11 automated safety/hygiene invariants run in `scripts/check-safety-invariants.sh --strict`.

## 3. Target Silicon & Verified Subsystem Stack

Target hardware is the **Dual-Core i.MX6D Cortex-A9** (`1 GiB` DDR3), Vivante **GC2000 3D + GC320 2D** (`etnaviv` / Mesa GLES2), Chips&Media **CODA960** VPU, **IPUv3**, TI **WL1285Q** (2.4 GHz-only 1×1 Wi-Fi + BT), TI **TLV320AIC3106** audio codec, **ADV7182** differential CVBS decoder, **Apple MFi 2.0C** coprocessor (`/dev/i2c-2 @ 0x10`), and **50 Hz LVDS UART1** multi-touch display (`800×480 @ 60 Hz`).

| Subsystem | Current-Truth Architecture |
|---|---|
| **2-Layer Car HAL** | Layer 1 (`greenlight-hal-mazda-gen1`) isolates VIP SPI, GPIO43, LVDS UART1, ADV7182, MFi, and TAU audio; Layer 2 crates depend only on `greenlight-hal` and run on macOS/Linux via `greenlight-hal-sim`. |
| **2.4 GHz Wi-Fi (WL1285Q)** | 2.4 GHz-only 1×1 AP tuned for low jitter: `beacon_int=40`, `uapsd=0`, kernel Patch `0014` (`WL1271_PSM_CAM=0`), Stock AP EDCA (`tx_queue_data0..3`), early Ch 6-preferred channel scan, and Open Connect TCP buffer bounds (`tcp_rmem`/`tcp_wmem`). |
| **Wireless CarPlay ABI** | Pluggable external receiver (no proprietary stack vendored) over `/run/greenlight/carplay-continuity.sock`, UDP HID (`50→60 Hz` PWL-EMA touch resampler, video-frame PLL, rotary coalescing), and direct `/run/greenlight/vpu-stream.sock` → CODA960 NV12 zero-copy DMABUF (`/run/greenlight/video.sock`) → GC2000 `EGLImage` OES. Hot-screen switching keeps AirPlay Screen TCP live in background (`< 16 ms` Home/Reverse ↔ CarPlay). Android Auto was archived at `v1.0.2`. |
| **FMVSS 111 Rear Camera** | `ADV7182 → IPU2 CSI1 → IC_PRP → IC_PRPVF` performs hardware BT.601 CSC + `720→800` scale into `800×480` `RG16` (`RGB565`) `VIDIOC_EXPBUF` DMABUFs (`/run/greenlight/camera.sock` → isolated GC2000 `GL_TEXTURE_2D` `EGLImage`, 2-slot RGB565 SHM fallback). Speed-aware VIP `0x004b` keep-warm (`30 s` boot detect, `< 15 km/h` ON, `>= 20 km/h` for `10 s` OFF, ACC-OFF immediate `'0'`) pre-locks ADV7182 in background. |
| **Audio, TAU & Power** | Unified Bose & Non-Bose TAU parity over VIP (`0x019b`, `0x01aa`, `0x01b4`, `0x0187`, `0x0240`, `0x0100` wheel speed): Music-only mute preserving active Nav/Phone latch, zero-unsolicited Volume HUD (500 ms boot settle + silent stream-switch baseline sync), and `0.002 A` ACC-OFF deep sleep. |
| **Kodo GLES2 UI** | Pure-Rust 60.0 fps GLSL ES 1.00 compositor (`greenlight-kodo`) with unit-tested GC2000 pass & blended-pixel hard gates, Macro Right Crescent Volume HUD v2 (`v^0.68` perceptual taper, zero dashes), and +15% ISO 15008 readability scale pass (`>= 22 px` floor). |

## 4. Runtime IPC Contracts

| Endpoint | Transport | Role |
|---|---|---|
| `/run/greenlight/carplay-continuity.sock` | Unix NDJSON (`0600`) | Session state, Night Mode, Call Timer, TBT HUD, `AltAudioState`, non-screen `ChangeModes` |
| `/run/greenlight/vpu-stream.sock` | Unix `SOCK_STREAM` | Direct H.264 NALU stream from CarPlay receiver into `greenlight-vpu` (CODA960) |
| `/run/greenlight/video.sock` | Unix `SOCK_SEQPACKET` | Zero-copy CODA960 NV12 DMABUFs (`SCM_RIGHTS`) + `< 1 us` edge luma into `greenlightd` |
| `/run/greenlight/camera.sock` | Unix `SOCK_SEQPACKET` | Zero-copy IPU2 `800×480` `RG16` DMABUFs (`REGISTER_BUFFERS_V2`) into `greenlightd` |
| `127.0.0.1:49876` | Localhost UDP | Multi-touch (`T`/`MT`, 4 ms burst guard → 50→60 Hz PWL-EMA) + coalesced rotary HID |
| `/run/greenlight/usb-fat32.lock` | Kernel `flock` file | Serializes on-demand FAT32 Live USB persistence bursts (`greenlight-data/` + `GLV1` vault) |

## 5. Workspace Crate Map

- **Layer 1 & Simulation:** `greenlight-hal`, `greenlight-hal-mazda-gen1`, `greenlight-hal-sim`.
- **UI, Media & Navigation:** `greenlight-kodo`, `greenlight-compositor`, `greenlight-carplay`, `greenlight-media`, `greenlight-maps`.
- **Boot, Persistence & System:** `greenlight-daemon`, `greenlight-boot`, `greenlight-persist`, `greenlight-fastconnect`, `greenlight-recorder`, `greenlight-sync`.
- **Native Media Daemons (`tools/`):** `greenlight-vpu` (CODA960 H.264 decoder), `greenlight-v4l2-cam` (ADV7182/IPU2 zero-copy camera).
