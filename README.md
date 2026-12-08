# Greenlight OS

[![CI & Safety Gate](https://github.com/aeharding/greenlight/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/aeharding/greenlight/actions/workflows/ci.yml)
[![License: GPL-3.0-or-later](https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg)](LICENSE)

**Instant-boot, zero-webview, pure-Rust automotive infotainment Guest built on [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit).**

> Turn the key → green light → go.

Greenlight OS is the **Layer-2 infotainment application** running on top of [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) (`PROTOCOL_V1`): locked **60.0 fps** Vivante GC2000 GLES2 UI (`greenlight-kodo`), unconditional **0 ms FMVSS 111** backup camera overlay (with crash-proof Layer-1 DRM failover inside `mzdd`), wireless CarPlay Continuity bridge targeting [`aeharding/cprxd`](https://github.com/aeharding/cprxd), offline vector maps (`.glmap`), native USB FLAC/MP3/WAV playback, and a black-box flight recorder (`.glrec`).

> **Experimental Automotive Software — GPL-3.0-or-later, No Warranty:** Licensed under **GNU GPL-3.0-or-later** ([`LICENSE`](LICENSE); Inter font `SIL OFL-1.1` — see [`NOTICE`](NOTICE)) and provided **AS IS**. No proprietary firmware blobs or unlicensed CarPlay binaries are included in this repo.

## How the 3 Repos Snap Together

```text
aeharding/mzd-kit                  Reusable Mazda Gen-1 platform: boot/, bsp/, mzdd/, sdk/ (mzd-vm, mzd-pack)
        │  pinned mzd-kit-base + binary /run/mzd/* API (0750, L1-binds-all)
        ▼
aeharding/greenlight (this repo)   Flagship daily-driver infotainment OS (pure Guest UI; zero board/kernel dup)
        ▲  optional pinned mzd-pack sidecar layer (/run/cprxd/{control,hid}.sock)
aeharding/cprxd                    Standalone head-unit-agnostic GPL-3.0 Wireless CarPlay receiver (zero Mazda deps)
```

- **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** owns `/run/mzd/*` (`0750`, L1-binds-all, binary C-ABI + `camera.shm` + `mzdd`-owned `/run/mzd/healthy`), Linux 7.3.7, `mzd-boot`, `mzdd`, `mzd-cam`, `mzd-vpu`, `mzd-persist`, and `mzd-pack`.
- **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)** is the standalone, head-unit-agnostic GPL-3.0 Wireless CarPlay receiver sidecar quarantined at `/run/cprxd/{control,hid}.sock` (zero Mazda dependencies; connects to `/run/mzd/vpu-stream.sock` when layered onto `mzd-kit`).
- **`aeharding/greenlight`** *(this repo)* is the pure Layer-2 Guest UI/OS consuming pinned `mzd-kit-base` + optional `cprxd` `mzd-pack` sidecar layer (zero board/kernel duplication; compiles and tests on macOS & Linux).

## Architecture: Pure Layer-2 Guest on `mzd-kit`

All Mazda Connect Gen-1 hardware drivers, Renesas VIP SPI, 400 ms `DO_WDI` watchdog, LVDS UART1 touch/backlight curves, ADV7182/IPU2 60p VDIC camera capture (`mzd-cam`), CODA960 H.264 decode (`mzd-vpu`), BlueZ D-Bus pairing, crash-safe `mmcblk0boot1` / Live-USB persistence (`mzd-persist`), and zero-brick kernel/bootloader live in **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)**.

`greenlightd` connects exclusively as a zero-overhead binary Layer-2 client via `mzd-protocol`:

| Endpoint | Direction | Wire Format | Purpose |
|---|---|---|---|
| `/run/mzd/state.shm` | `mzdd` → Guest | 64 B `MZDS` atomic seqlock (`< 50 ns`) | Zero-syscall 60 Hz Reverse, ACC, brightness, scrim, volume & CAN snapshot |
| `/run/mzd/input.sock` | `mzdd` → Guest | 16 B binary `SOCK_SEQPACKET` (`< 5 µs`) | 100 Hz LVDS multi-touch, Commander/Volume dials & all 18 Mazda buttons |
| `/run/mzd/hal.sock` | Bidirectional | Binary C-ABI + 4 B-aligned TLV | Control commands, capabilities, RDS, HUD, BT pairing, lifecycle & shutdown quiesce |
| `/run/mzd/camera.sock` | `mzd-cam` → Guest | `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF | Zero-copy `'RG16'` (`800×480` 60p VDIC / 30i weave) rear camera frames |
| `/run/mzd/video.sock` | `mzd-vpu` → Guest | `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF | Zero-copy CODA960 `'NV12'`/`'YU12'` CarPlay video frames |
| `GL_CONTINUITY_SOCK` | `cprxd` ↔ Guest | Unix `SOCK_STREAM` NDJSON (`v1`) | Wireless CarPlay Continuity modes, route guidance, calls & HID bridge |
| `$MZD_GUEST_DIR` | Guest local | Atomic JSON (`O_NOFOLLOW` + `fsync`) | Crash-safe Guest UI preferences synced inside `mzd-kit`'s 250 ms ACC-OFF window |

## Quickstart (Zero Hardware, Runs on macOS & Linux)

```bash
# 1. Run full pure-Rust workspace tests & desktop simulator self-test
cargo test --workspace
cargo run -p greenlight-daemon --bin greenlightd -- --sim

# 2. Run static pure-Guest safety gate (9/9 checks)
./scripts/check-safety-invariants.sh --strict

# 3. Smoke-test greenlightd live against mzd-kit's mzdd-sim
cargo run -p greenlight-daemon --bin greenlightd -- --mzd-smoke /tmp/mzd-sim-run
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
| **Guest Daemon** | `crates/greenlight-daemon` | `greenlightd` (`/run/mzd/*` client, DMABUF video/camera client, `$MZD_GUEST_DIR` store) + `glctl` |
| **Core & Sim** | `crates/greenlight-hal`, `crates/greenlight-hal-sim`, `crates/greenlight-recorder`, `crates/greenlight-fastconnect`, `crates/greenlight-sync` | Board-agnostic HAL types, desktop simulator, `.glrec` flight recorder, boot waterfall & sync |
| **Packaging & Tools** | `mzd-guest.toml`, `mzd-kit.lock`, `tools/{kodo-atlas-baker,bench-probes}`, `scripts/` | `mzd-pack` manifests, offline MSDF/icon bakers, HIL smoke & Guest safety gate |

## Documentation

- **This Repo (Layer-2 Guest):** [`ARCHITECTURE.md`](ARCHITECTURE.md) · [`docs/architecture.md`](docs/architecture.md) · [`docs/developing.md`](docs/developing.md) · [`docs/quickstart.md`](docs/quickstart.md) · [`docs/carplay-continuity.md`](docs/carplay-continuity.md) · [`docs/offline-maps.md`](docs/offline-maps.md) · [`docs/usb-media.md`](docs/usb-media.md) · [`docs/experiments.md`](docs/experiments.md)
- **Layer-1 Hardware, Boot, Car HAL & Persistence Specs:** Moved cleanly to **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** (Mazda Gen-1 silicon notes, `PROTOCOL_V1`, `mzd-boot`, `mzdd`, `mzd-persist`, kernel/DTS).
- **Wireless CarPlay Receiver ABI:** Moved cleanly to **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)**.
