# Greenlight OS

**Instant-boot, zero-webview, pure-Rust automotive OS with an open Car HAL.**

> Turn the key → green light → go.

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

- **Safety & Power:** Renesas VIP MCU keepalive (unlimited uptime) + clean ACC-OFF deep sleep (`0.002 A` verified on DPS-150) + hardware-plane **Backup Camera** (`ADV7180` + CSI + Reverse trigger).
- **Wireless CarPlay:** Pure-Rust Wireless CarPlay over the CMU's native **Apple MFi 2.0C I2C coprocessor** (`i2c-2 @ 0x10`) + **TI WL1285Q** 5 GHz Wi-Fi AP & Bluetooth + **`coda` HW H.264 decode** + **`tlv320aic310x` ALSA audio** + touch & commander knob input.
- *(Next after MVP: Native Rust Wireless Android Auto receiver + Open HUD Navigation API + atomic A/B OTA with modern TLS 1.3 / PQ crypto.)*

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

- [x] **Proof of Life:** Mainline Linux `7.3.7` SMP live in RAM on real i.MX6Q rev 1.2 CMU (`74.00.324A NA`) with 60 fps 800×480 LVDS scanout (`8.86 s` cold boot from `0.002 A` sleep, `0.15 s` kernel-to-UI).
- [x] **M0 — Silicon Hardware Dossier:** Exact I2C (`aic310x @ 0-0018`, `adv7180 @ 1-0020`, `auth-ic MFi 2.0C @ 2-0010`), SPI (`ecspi2` VIP @ 4 MHz Mode 3; `ecspi1` NOR flash kept disabled), complete `/tmp/dbg/gpio` map (`DO_WDI` `gpio-84`, `DI_VIP_SHIFTR` `gpio-43`, `DI_ACC_SENSE` `gpio-106`, `DO_WL_EN` `gpio-121`, `DO_WL_IRQ` `gpio-122`), USB, Wi-Fi/BT (`WL1285Q`), and boot timeline mapped.
- [x] **M1 — Unlimited Uptime & `0.001 A` Deep Sleep (Verified Live!):** Pure-Rust `greenlightd` feeds external hardware watchdog `DO_WDI` (`gpio-84`) + byte-exact Renesas VIP SPI protocol (`0` NACKs, `0` bad checksums, **480+ s continuous uptime verified!**) and cleanly handles ACC-OFF (`0x0044`/`0x0041`/`0x00e1`) → `MAP_Powerdown_Ready='1'` + `Power Hold='0'` straight into **`0.001–0.002 A` (`0.02 W`) factory deep sleep** on DPS-150!
- [x] **M2 — Backup Camera Decoder & Safety Overlay (Verified Live!):** Real `ADV7180` (`i2c-1 @ 0x20`, `ident=0x41`) probed + hardware SMPTE free-run color-bar test pattern verified + safety-first `CompositorState` (Backup Camera unconditionally preempts CarPlay/AA/UI) + dynamic perspective guidelines rendered live on the 7" Mazda LCD!
- [x] **M3 — Pure-Rust Zero-WebView Multi-App UI (Verified Live!):** Six native 800×480 automotive views running in a single **444 KB static ARMv7 Rust binary** on Mainline Linux 7.3.7: **Home Screen**, **Wireless CarPlay Engine**, **Backup Camera (FMVSS 111)**, **USB Media & FM Radio**, **Offline Vector Maps (Zero Phone GPS)**, and **Settings (Greenlight OS + Mazda Vehicle HAL)**.
- [x] **M4 — Apple MFi 2.0C Crypto + TI `WL1285Q` 5 GHz Wi-Fi (Verified Live!):** Real **Apple MFi 2.0C (`i2c-2 @ 0x10`, 40 kHz)** 908-byte X.509 Apple certificate read + **128-byte RSA hardware challenge-response signature** verified on Mainline Linux 7.3.7! Real **TI `WL1285Q` (`wlan0`, `0c:d9:c1:8d:89:38`)** firmware (`Rev 7.3.10.0.142`) booted in `2.87 s` and brought UP cleanly!
- [ ] **M5 — Live iPhone Wireless CarPlay Video/Audio Session, `imx-media` CSI Live Camera Capture, `etnaviv` GPU Handoff, & Sub-4 s SD-Card Chainloader.**

## Quick Start (Desktop Simulator & Cross-Compile)

```bash
# Run unit tests & simulator self-test on macOS/Linux (zero hardware required!)
cargo test --workspace
cargo run -p greenlight-daemon -- --sim

# Cross-compile static ARMv7 binary for Mazda Gen-1 CMU (requires musl target)
rustup target add armv7-unknown-linux-musleabihf
cargo build --release --target armv7-unknown-linux-musleabihf -p greenlight-daemon
```
