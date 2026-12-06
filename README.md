# Greenlight OS

**Instant-boot, zero-webview, pure-Rust automotive OS with an open Car HAL.**

> Turn the key → green light → go.

> **Experimental Software — No Warranty / Use at Your Own Risk:**
> Greenlight OS is experimental open-source software licensed under the
> **GNU General Public License v3.0 or later ([`LICENSE`](LICENSE))** and
> provided **AS IS**, without warranty of any kind. It interacts with automotive
> infotainment hardware; bench-test thoroughly and comply with all applicable
> motor-vehicle safety regulations. **No proprietary CarPlay receiver binary or
> vendor firmware blobs are included in this repository** (see [`NOTICE`](NOTICE)
> and [`SECURITY.md`](SECURITY.md)).

Greenlight OS replaces legacy OEM infotainment stacks (starting with Mazda Connect Gen-1 i.MX6 CMUs) with a modern, memory-safe **Mainline Linux 7 + Rust** appliance built from the ground up for speed, safety, and hackability — with **zero flash writes and zero brick risk** via RAM soft-kexec from an SD card or bootloader hook.

---

## Core Design Pillars

1. **Fastest Possible Cold Boot:** Target **< 4 s** from dead-cold `0.002 A` deep sleep to live GPU UI, and **< 2.0 s** rearview camera readiness (FMVSS 111 compliant).
2. **Backup Camera Always Wins:** Rearview capture (`ADV7180` CVBS → i.MX6 CSI → dedicated hardware DRM overlay plane) is supervised independently of the UI compositor. Even if an app hangs, Reverse takes the top hardware plane unconditionally.
3. **Zero Webviews, Pure Rust Stack:** No Chromium, no Electron, no Opera, no JCI service soup. Lightweight DRM/KMS + `etnaviv` (GLES2) compositor + `coda` hardware H.264 video decode.
4. **Instant Wireless CarPlay & Android Auto Switching:** Pluggable `ProjectionProvider` architecture with zero-copy DMA-BUF DRM planes so switching between Wireless CarPlay, Wireless Android Auto, and native UI is a **< 50 ms** plane swap. No legacy Bluetooth-only mode.
5. **Open, Standardized Car HAL (`greenlight-hal`):** Write board-specific OEM protocol glue *once* (e.g., Mazda's Renesas VIP SPI bus). Every app, compositor, HUD provider, and third-party extension talks only to the clean, documented, versioned **Open Car HAL** — and runs identically on a laptop via `greenlight-hal-sim`.
6. **Zero-Brick Install & Instant Stock Escape Hatch:** Boots into RAM via a generic SD-card chainload spec (`docs/boot-spec.md`). Pull the SD card (or reboot) and the car is 100% factory stock. Boot flash (`ecspi1` NOR) and internal eMMC write paths stay disabled in the device tree.

---

## MVP Scope (v0.1)

- **Safety & Power:** Renesas VIP MCU keepalive (unlimited uptime, 0 NACKs) + clean ACC-OFF deep sleep (`0.001–0.002 A` verified on DPS-150) + live hardware **Backup Camera** (`ADV7180 @ 0x20` → `IPU2_CSI1` → V4L2 `/dev/video7` → unconditional Reverse preemption over CarPlay).
- **Real Wireless CarPlay:** Live Wireless CarPlay from a real iPhone SE (`iPhone8,4`, iOS 15.8.8) over the CMU's native **Apple MFi 2.0C I2C coprocessor** (`i2c-2 @ 0x10`, 908 B cert + 128 B RSA sign) + **TI WL1285Q** 2.4 GHz AP with Apple `00:A0:40` CarPlay Vendor IE & Bluetooth HCI + **ARMv7 NEON SIMD** (`3.14 ms` YUV420→BGRA) H.264 video + **`tlv320aic310x` ALSA 48 kHz audio** + live Touch, Commander Knob, and instant Home ↔ CarPlay swapping.
- **Refined 60 FPS Mazda Gen-2 Native Apps:** Pure obsidian `#000000` home screen with machined watch-bezel rotary dial & analog clock, **Real USB ALSA Audio Player + FM Radio Tuner**, **Offline OpenStreetMap Vector Maps** (Madison, WI Isthmus with 60 FPS zoom/pan), and **Interactive Settings** (live display dimming & silicon telemetry).

---

## Architecture at a Glance

```
┌─────────────────────────────────────────────────────────────────────────┐
│                    Layer 2 — Hardware-Agnostic Rust OS                  │
│                                                                         │
│  ┌─────────────────────┐  ┌─────────────────────┐  ┌─────────────────┐  │
│  │ Wireless CarPlay    │  │ Wireless Android    │  │ Native Launcher │  │
│  │ (ProjectionProvider)│  │ Auto (Post-MVP)     │  │ & Settings UI   │  │
│  └──────────┬──────────┘  └──────────┬──────────┘  └────────┬────────┘  │
│             │ DMA-BUF H.264 (coda)   │                      │           │
│  ┌──────────▼────────────────────────▼──────────────────────▼────────┐  │
│  │        greenlight-compositor (DRM/KMS + etnaviv GLES2)            │  │
│  │   [Top HW Plane: Backup Camera Supervisor — Always Wins!]         │  │
│  └───────────────────────────────┬───────────────────────────────────┘  │
│                                  │                                      │
│           ═══ Open Car HAL Protocol (greenlight-hal v1) ═══             │
│   car.power | car.camera | car.input | car.hud | car.audio | car.veh   │
└──────────────────────────────────┬──────────────────────────────────────┘
                                   │
┌──────────────────────────────────▼──────────────────────────────────────┐
│                   Layer 1 — Board HAL (Written ONCE)                    │
│                                                                         │
│  ┌──────────────────────────────┐   ┌────────────────────────────────┐  │
│  │  greenlight-hal-mazda-gen1   │   │       greenlight-hal-sim       │  │
│  │  • VIP SPI (ecspi2 @ 4 MHz)  │   │  • Laptop macOS/Linux mock     │  │
│  │  • ADV7180 + IPU CSI camera  │   │  • Keyboard/GUI simulated car  │  │
│  │  • Apple MFi 2.0C (i2c-2)    │   │  • Instant dev without bench   │  │
│  │  • TLV320AIC310x + WL1285Q   │   └────────────────────────────────┘  │
│  └──────────────────────────────┘                                       │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## Repository Layout

| Path | Description |
|---|---|
| `docs/architecture.md` | Full 2-layer system architecture, FMVSS 111 camera pipeline, DRM/VPU media path |
| `docs/car-hal-spec.md` | Standardized, versioned Open Car HAL protocol (`v1`) |
| `docs/boot-spec.md` | Generic SD-card / RAM chainload boot specification (for Open Connect or standalone bootstrapper) |
| `docs/mazda-gen1-hardware.md` | Real-silicon M0 hardware dossier for Mazda Connect Gen-1 (i.MX6Q rev 1.2) |
| `crates/greenlight-hal` | Core Car HAL types, traits, and wire protocol (`no_std`-friendly schema + Unix socket transport) |
| `crates/greenlight-hal-sim` | Desktop simulator HAL for local development & automated testing |
| `crates/greenlight-hal-mazda-gen1` | Mazda Gen-1 Renesas VIP SPI protocol, power/sleep, camera, MFi, and input HAL |
| `crates/greenlight-compositor` | Lightweight DRM/KMS framebuffer & plane compositor with safety-first camera override |
| `crates/greenlight-daemon` | Top-level `greenlightd` system supervisor & projection switcher |
| `board/mazda-gen1/` | Mainline Linux 7 device tree (`.dts`), kernel defconfig fragment, and initramfs builder |

---

## Hardware Bring-Up Milestones (Verified Live on Mazda Gen-1 Silicon!)

- [x] **Proof of Life & 210 ms Boot-to-UI:** Mainline Linux `7.3.7-greenlight` SMP live in RAM on real Mazda Gen-1 CMU (`74.00.324A NA`, `88 MB` total RAM used / `936 MB` free) with locked **59.7 fps** 800×480 LVDS scanout (`210 ms` kernel-to-painted-UI, `RX_FLOOD_COUNT = 0` via transient `/dev/ttymxc0` open/close).
- [x] **M0 — Silicon Hardware Dossier:** Exact I2C (`aic310x @ 0-0018`, `adv7180 @ 1-0020`, `auth-ic MFi 2.0C @ 2-0010`), SPI (`ecspi2` VIP @ 4 MHz Mode 3; `ecspi1` NOR / `gpmi` NAND / `usdhc3` eMMC / `ocotp` kept **disabled** for zero brick risk), complete GPIO map (`DO_WDI` `gpio-84`, `DI_VIP_SHIFTR` `gpio-43`, `DI_ACC_SENSE` `gpio-106`, `DO_WL_EN` `gpio-121`, `DO_WL_IRQ` `gpio-122`, `DI_LVDS_INT` `gpio-164`), and exact `ADV7180 → IPU2_CSI1` (`EIM_A16..A24` ALT2 + daisy-chain `0x1`) PCB pinout verified.
- [x] **M1 — Unlimited Uptime & `0.002 A` Deep Sleep (Verified Live!):** Pure-Rust `greenlightd` feeds external hardware watchdog `DO_WDI` (`gpio-84`) + byte-exact Renesas VIP SPI protocol (`0` NACKs, `0` bad checksums) and cleanly handles ACC-OFF (`0x0044`/`0x0041`/`0x00e1`) → `MAP_Powerdown_Ready='1'` + `Power Hold='0'` straight into **`0.001–0.002 A` (`0.02 W`) factory deep sleep** on DPS-150!
- [x] **M2 — Live Hardware `ADV7180 → IPU2_CSI1` V4L2 Backup Camera & Reverse Preemption (Verified Live!):** Discovered exact Mazda Gen-1 `ADV7180` BT.656-3 + `LLC1` clock-driver sequence (`0x04=0x57`, `0x1D=0x40`, `0x0C=0x36`), streaming live `720×480 UYVY` hardware frames from `/dev/video7` into `/dev/shm/greenlight-camera.bgra` (demand-gated hot V4L2 ring at `0%` background CPU for `<16 ms` FMVSS 111 Reverse preemption directly over live CarPlay, composited under pre-baked sparse anti-aliased parking guidelines at **56.9 fps**!).
- [x] **M3 — Refined 60 FPS Mazda Gen-2 Pure-Rust UI & Native Apps (Verified Live!):** Pure obsidian `#000000` monochrome interface in a single **~744 KB ARMv7 binary** with division-free Cortex-A9 alpha blending (`57.8–59.7 fps` across Home, Entertainment, Navigation, Settings, and CarPlay):
  - **Refined Home Screen:** Etched metallic watch-bezel rotary dial, critically damped 60 FPS spring physics, minimalist analog clock.
  - **Real USB Media Player & FM Radio:** Scans `/mnt/usb` & `/tmp/usb-music`, streams real 48 kHz stereo PCM via ALSA `hw:0,0` (`mazda-aic310x`, `state: RUNNING`), with minimalist monochrome analog FM frequency dial (`88.1–107.9 MHz`, `car.tuner` HAL events) and automatic CarPlay ALSA audio arbitration.
  - **Offline OpenStreetMap Vector Maps:** Real WGS-84 Madison, WI Isthmus lakes & arterials with pre-cached vector layer + 60 FPS Commander Knob zoom/pan (`59.6 fps`).
  - **Interactive Settings:** Live display dimmer + UART1 LVDS brightness framing + real-time silicon diagnostics (`59.5 fps`).
- [x] **M4 — Apple MFi 2.0C Crypto + TI `WL1285Q` AP & Apple `00:A0:40` CarPlay Vendor IE (Verified Live!):** Real **Apple MFi 2.0C (`i2c-2 @ 0x10`, 40 kHz)** 908-byte X.509 cert + 128-byte RSA signature, TI `WL1285Q` (`Rev 7.3.10.0.142`) AP with dynamic pure-Rust `carplay_ie` (`00:A0:40` OUI, Wireless CarPlay `0x0022`, BT + Wi-Fi MAC TLVs) and `wlcore` `0x7f`/`0x3b` IE stripping.
- [x] **M5 — REAL Live iPhone SE Wireless CarPlay End-to-End & 2.6-Hour Endurance Soak (Verified Live on 7" Mazda LCD!):** Real bench iPhone SE (`iPhone8,4`, iOS `15.8.8`) auto-joins `Greenlight-CarPlay` (`0` initial TX retries, `-17..-19 dBm`), establishes Bonjour + HAP + RTSP + ChaCha20-Poly1305 encrypted 800×480 H.264 stream, decodes via **ARMv7 NEON SIMD (`3.14 ms` CSC, `13.48 ms` total frame decode)**, and runs live **Touch** (`TouchScreenSingleReport`), live **Commander Knob** (`KnobReport` opening Apple Maps), seamless **Home ↔ CarPlay swapping**, and **FMVSS 111 Reverse Camera preemption** at **58.8 fps** UI cadence!
  - **2.6-Hour Uninterrupted Real-Silicon Endurance Soak:** **`9,409 s` (2 h 36 m)** continuous uptime on `7.3.7-greenlight`, **`107,362` live CarPlay H.264 frames** decoded (`9,273 s` unbroken Wi-Fi session), **`10,426 / 10,426` VIP SPI ACKs (`0` NACKs, `0` bad checksums, `1,778,807` IRQs, `23,286` `DO_WDI` kicks)**, **`0` kernel warnings / `0` UART1 RX floods**, and **0-byte daemon RSS leak** (`greenlightd` `14.7 MB`, `greenlight-h264` `14.9 MB`, `greenlight-v4l2` `2.5 MB`).
- [ ] **M6 (Next) — CODA960 VPU v3.1.1 Firmware Bring-Up, Native Rust Wireless Android Auto, & Sub-4 s SD-Card Chainloader.**

## Quick Start (Desktop Simulator & Cross-Compile)

```bash
# Run unit tests & simulator self-test on macOS/Linux (zero hardware required!)
cargo test --workspace
cargo run -p greenlight-daemon -- --sim

# Cross-compile static ARMv7 binary for Mazda Gen-1 CMU (requires musl target)
rustup target add armv7-unknown-linux-musleabihf
cargo build --release --target armv7-unknown-linux-musleabihf -p greenlight-daemon
```
