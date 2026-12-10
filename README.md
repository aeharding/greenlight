# Greenlight OS

[![CI & Safety Gate](https://github.com/aeharding/greenlight/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/aeharding/greenlight/actions/workflows/ci.yml)
[![License: GPL-3.0-or-later](https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg)](LICENSE)

**Instant-boot, zero-webview, pure-Rust automotive infotainment Guest built on [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit).**

> [!WARNING]
> **Not ready for public testing:** Greenlight and mzd-kit are still under active development. Please give us a few weeks.

> Turn the key → green light → go.

Greenlight OS is the **Layer-2 infotainment application** running on top of [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) (`PROTOCOL_V1`): locked **60.0 fps** Vivante GC2000 GLES2 UI (`greenlight-kodo` on `mzd-display::GlDisplay`), unconditional **0 ms FMVSS 111** backup camera overlay, wireless CarPlay Continuity bridge targeting [`aeharding/cprxd`](https://github.com/aeharding/cprxd), offline vector maps (`.glmap`), native USB FLAC/MP3/WAV playback, and a black-box flight recorder (`.glrec`).

> **Experimental Automotive Software — GPL-3.0-or-later, No Warranty:** Licensed under **GNU GPL-3.0-or-later** ([`LICENSE`](LICENSE); Inter font `SIL OFL-1.1` — see [`NOTICE`](NOTICE)) and provided **AS IS**. No proprietary firmware blobs or unlicensed CarPlay binaries are included in this repo.

## How the 3 Repos Snap Together

```text
aeharding/mzd-kit                  Reusable Mazda Gen-1 platform: boot/, bsp/, mzdd/, sdk/ (mzd-vm, mzd-pack)
        │  pinned mzd-kit-base + binary /run/mzd/* API (daemon-bound convention)
        ▼
aeharding/greenlight (this repo)   Flagship daily-driver infotainment OS (pure Guest UI; zero board/kernel dup)
        ▲  optional pinned mzd-pack sidecar layer (/run/cprxd/{control,hid}.sock)
aeharding/cprxd                    Standalone head-unit-agnostic GPL-3.0 Wireless CarPlay receiver (zero Mazda deps)
```

- **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** provides Linux 7.3.7, `mzd-boot`, optional `mzdd` (binding `/run/mzd/*` by convention with `mzdd`-owned `/run/mzd/healthy`), `mzd-cam`, `mzd-vpu`, `mzd-persist`, `mzd-vm`, and `mzd-pack`.
- **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)** is the standalone, head-unit-agnostic GPL-3.0 Wireless CarPlay receiver sidecar quarantined at `/run/cprxd/{control,hid}.sock` (zero Mazda dependencies; connects to `/run/mzd/vpu-stream.sock` when layered onto `mzd-kit`).
- **`aeharding/greenlight`** *(this repo)* is the pure Layer-2 Guest UI/OS consuming pinned `mzd-kit-base` + optional `cprxd` `mzd-pack` sidecar layer (zero board/kernel duplication; compiles and tests on macOS & Linux).

## Architecture: Pure Layer-2 Guest on `mzd-kit`

All Mazda Connect Gen-1 hardware drivers, Renesas VIP SPI, 400 ms `DO_WDI` watchdog, LVDS UART1 touch/backlight curves, ADV7182/IPU2 60p VDIC camera capture (`mzd-cam`), CODA960 H.264 decode (`mzd-vpu`), BlueZ D-Bus pairing, crash-safe `mmcblk0boot1` / Live-USB persistence (`mzd-persist`), and zero-brick kernel/bootloader live in **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)**.

`greenlightd` connects strictly as a Layer-2 client using the upstream `mzd-kit` SDK crates — zero vendored Layer-1 code and zero duplicated DRM/GBM/DMABUF plumbing:

- **`mzd-protocol`** — `/run/mzd/{state.shm,input.sock,hal.sock}` binary C-ABI + TLV contract (documented in the **[`mzd-kit` Reference Docs](https://aeharding.github.io/mzd-kit/)**).
- **`mzd-display`** — zero-opinion `GlDisplay` / `Display` abstraction over Mazda DRM/KMS + Vivante GC2000 EGL on hardware and `$MZD_SIM_DISPLAY_SHM` inside `mzd-vm` on macOS/Linux.
- **`mzd-dmabuf-egl`** — zero-copy Vivante GC2000 `EGLImageKHR` + `SOCK_SEQPACKET` DMABUF client for `/run/mzd/{video,camera}.sock`.
- **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)** — optional CarPlay Continuity sidecar over `/run/cprxd/{control,hid}.sock`.
- **`$MZD_GUEST_DIR`** — atomic Guest-local UI preferences synced inside `mzd-kit`'s 250 ms ACC-OFF quiesce window.

## Quickstart (Zero Hardware, Runs on macOS & Linux)

```bash
# 1. Run full pure-Rust workspace tests & zero-warning Clippy
cargo test --locked --workspace

# 2. Run static pure-Guest safety gate (9/9 checks)
./scripts/check-safety-invariants.sh --strict

# 3. Boot live 60 fps Kodo Obsidian inside mzd-kit's virtual CMU simulator (macOS & Linux)
cargo build -p greenlight-daemon --bin greenlightd
mzd-vm run --gui -- ./target/debug/greenlightd --cmu
```

## Packing for Real Mazda Connect Gen-1 Hardware (`~2 s`, Zero Kernel Compile)

This repository includes canonical [`mzd-guest.toml`](mzd-guest.toml) and [`mzd-kit.lock`](mzd-kit.lock) manifests consumed directly by `mzd-pack` and `mzd-check` from [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit):

```bash
# Cross-compile ARMv7 greenlightd, validate ABI/GLSL/manifest, and pack a Live-USB or Split-TOOB bundle
cargo build --release --target armv7-unknown-linux-gnueabihf -p greenlight-daemon --bin greenlightd
mzd-check elf target/armv7-unknown-linux-gnueabihf/release/greenlightd --max-glibc 2.34
mzd-check manifest mzd-guest.toml
mzd-pack pack --guest mzd-guest.toml --lock mzd-kit.lock --out dist/live-usb
```

## Repository Map

| Area | Paths | Role |
|---|---|---|
| **UI & Compositor** | `crates/greenlight-kodo`, `crates/greenlight-compositor` | 60 fps Vivante GC2000 GLES2 Kodo Obsidian UI + fallback CPU DRM compositor |
| **CarPlay & Media** | `crates/greenlight-carplay`, `crates/greenlight-media`, `crates/greenlight-maps` | CarPlay Continuity/ModeArbitrator/ButtonRouter, native USB audio, offline `.glmap` maps |
| **Guest Daemon** | `crates/greenlight-daemon` | `greenlightd` (`/run/mzd/*` client, `mzd-display` host, DMABUF video/camera client, `$MZD_GUEST_DIR` store) + `glctl` |
| **Telemetry & Sync** | `crates/greenlight-recorder`, `crates/greenlight-fastconnect`, `crates/greenlight-sync` | `.glrec` flight recorder, boot waterfall profiler, and Guest storage/Wi-Fi/OTA helpers |
| **Packaging & Tools** | `mzd-guest.toml`, `mzd-kit.lock`, `tools/{kodo-atlas-baker,bench-probes}`, `scripts/` | `mzd-pack` manifests, offline MSDF/icon bakers, HIL smoke & Guest safety gate |

## Documentation

- **This Repo (Layer-2 Guest):** [`ARCHITECTURE.md`](ARCHITECTURE.md) · [`docs/architecture.md`](docs/architecture.md) · [`docs/developing.md`](docs/developing.md) · [`docs/quickstart.md`](docs/quickstart.md) · [`docs/carplay-continuity.md`](docs/carplay-continuity.md) · [`docs/offline-maps.md`](docs/offline-maps.md) · [`docs/usb-media.md`](docs/usb-media.md) · [`docs/experiments.md`](docs/experiments.md)
- **Layer-1 Platform & SDK Docs:** **[`aeharding.github.io/mzd-kit`](https://aeharding.github.io/mzd-kit/)** · **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** · crates.io: [`mzd-protocol`](https://crates.io/crates/mzd-protocol), [`mzd-dmabuf-egl`](https://crates.io/crates/mzd-dmabuf-egl).
- **Wireless CarPlay Receiver ABI:** **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)**.
