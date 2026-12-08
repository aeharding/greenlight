# Greenlight OS

[![CI & Safety Gate](https://github.com/aeharding/greenlight/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/aeharding/greenlight/actions/workflows/ci.yml)
[![License: GPL-3.0-or-later](https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg)](LICENSE)

**Instant-boot, zero-webview, pure-Rust automotive OS with an open Car HAL.**

> Turn the key → green light → go.

Greenlight OS replaces legacy OEM infotainment software (starting with 2014+ Mazda Connect Gen-1 i.MX6 CMUs) with **Mainline Linux 7.3.7 + Rust**: locked **60.0 fps** Vivante GC2000 GLES2 UI (`greenlight-kodo`), unconditional **0 ms FMVSS 111** hardware backup camera, direct BlueZ D-Bus pairing, hardware CODA960 H.264 video, and verified **0.002 A** ACC-OFF deep sleep.

> **Experimental Automotive Software — GPL-3.0-or-later, No Warranty:** Licensed under **GNU GPL-3.0-or-later** ([`LICENSE`](LICENSE); kernel/DTS interfaces `GPL-2.0-only`, Inter font `SIL OFL-1.1`, Kenatia `jci-autoupdate` trigger `MIT` — see [`NOTICE`](NOTICE)) and provided **AS IS**. No proprietary firmware blobs or unlicensed CarPlay binaries are included in this repo. Greenlight OS talks to a pluggable CarPlay receiver over a documented 3-socket ABI ([`docs/carplay-receiver-abi.md`](docs/carplay-receiver-abi.md)), with a clean-room GPL-3.0-or-later Rust receiver under active bring-up at **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)**.

## Two Ways to Run

| Mode | Boot Time | Internal Flash | Persistence | Back to Stock |
|---|---|---|---|---|
| **Live USB** *(Try-It-Out)* | Stock hook → Linux 7 in RAM | **Zero writes** | Coalesced FAT32 bursts (`greenlight-data/` + Mesa shader cache) | Unplug USB |
| **[`aeharding/mzd-boot`](https://github.com/aeharding/mzd-boot)** *(Daily Driver)* | **1.67 s** kernel / **3.36 s** IBC-to-glass (`12.45 s` cold USB Live-CD override) | Zero SPI-NOR/eFuse writes; kernel hard-RO eMMC except `boot1` | Raw A/B `/dev/mmcblk0boot1` (`60 ms` restore, zero SD card) | 1-tap `Reboot to Stock` or `2.0 s` `Hold to Uninstall` |

*(The center-console SD slot is never used for OS installs — it stays free for optional offline `.glmap` maps or media.)*

## Try It on Your Laptop (3 Lines, Zero Hardware)

```bash
git clone https://github.com/aeharding/greenlight.git && cd greenlight
cargo test --locked --workspace
cargo run -p greenlight-daemon -- --sim
```

## Documentation

- **[Quickstart & 1-Tap Uninstall](docs/quickstart.md)** — Live USB setup, `mzd-boot` fast boot, Fast USB Live-CD dev override, and instant Stock recovery.
- **[Developer & Bench Guide](docs/developing.md)** — 5-minute laptop loop, ARMv7 Docker CMU builds, Fast USB iteration, and push-button HIL bench smoke.
- **[Architecture](ARCHITECTURE.md)** ([deep dive](docs/architecture.md)) — 2-layer Open Car HAL, FMVSS 111 camera pipeline, IPC contracts, and zero-brick hardware locks.
- **[CarPlay Receiver ABI](docs/carplay-receiver-abi.md)** — Clean-room 3-socket contract (`vpu-stream.sock`, `carplay-continuity.sock`, UDP HID) targeting [`aeharding/cprxd`](https://github.com/aeharding/cprxd).

<details>
<summary>Technical Reference Index</summary>

- [`docs/boot-spec.md`](docs/boot-spec.md) — `cmu-boot.toml` chainload spec, DDR3 staging ABI, and `mzd-boot` Live-USB dev override
- [`docs/persistence.md`](docs/persistence.md) — Live-USB burst persistence, `mmcblk0boot1` raw A/B vaults, `GLM1` Mesa shader cache, and ACC-OFF quiesce
- [`docs/car-hal-spec.md`](docs/car-hal-spec.md) — Versioned Open Car HAL v1 protocol
- [`docs/mazda-gen1-hardware.md`](docs/mazda-gen1-hardware.md) — Mazda Connect Gen-1 silicon hardware dossier
- [`docs/experiments.md`](docs/experiments.md) — Silicon measurements, benchmarks, and proven dead ends
- [`docs/carplay-continuity.md`](docs/carplay-continuity.md) · [`docs/usb-media.md`](docs/usb-media.md) · [`docs/offline-maps.md`](docs/offline-maps.md) · [`docs/postdrive-sync.md`](docs/postdrive-sync.md)
- [`SECURITY.md`](SECURITY.md) · [`NOTICE`](NOTICE) · [`CHANGELOG.md`](CHANGELOG.md)

</details>

## Core Safety Guarantees

1. **Zero-Brick Hardware Isolation:** Default Live-USB builds disable `ecspi1` (NOR), `gpmi` (NAND), `usdhc3` (eMMC), and `ocotp` (eFuses) in DTS + 13 Kconfig locks. Opt-in `mzd-boot` builds keep NOR/NAND/eFuses permanently disabled and enforce a 3-layer kernel hard-RO lock on eMMC so **only** unused `/dev/mmcblk0boot1` is writable (`11/11` CI gate in `scripts/check-safety-invariants.sh`).
2. **FMVSS 111 Backup Camera Always Wins (`0 ms`):** Hardware `GPIO43` (`DI_VIP_SHIFTR`) + Renesas VIP SPI preempt every UI, CarPlay, and screen-off state onto `800×480` `ADV7182 → IPU2` DMABUF video; early-boot Reverse defers safely (`exit 13`) and retries once back in Park.
3. **Strict 2-Layer Open Car HAL:** OEM protocol glue stays inside `crates/greenlight-hal-mazda-gen1`; everything above builds and tests identically on macOS/Linux via `crates/greenlight-hal-sim`.
4. **Bounded Memory on 1 GiB Silicon:** Explicit IPC/file/parser ceilings, `O_NOFOLLOW` containment, and zero-allocation 60 fps hot paths.

## Repository Map

| Area | Paths | Role |
|---|---|---|
| **HAL & Sim** | `crates/greenlight-hal`, `greenlight-hal-mazda-gen1`, `greenlight-hal-sim` | Versioned Car HAL v1, Gen-1 VIP/GPIO/LVDS/TAU/MFi backend, desktop simulator |
| **UI & Media** | `crates/greenlight-kodo`, `greenlight-compositor`, `greenlight-carplay`, `greenlight-media`, `greenlight-maps` | 60 fps GLES2 UI, DRM/KMS compositor, CarPlay Continuity/ABI, USB audio, `.glmap` maps |
| **Core Runtime** | `crates/greenlight-daemon`, `greenlight-boot`, `greenlight-persist`, `greenlight-recorder`, `greenlight-sync`, `greenlight-fastconnect` | `greenlightd` supervisor + direct BlueZ D-Bus, static ARMv7 chainloader, crash-safe vaults, flight recorder |
| **Board & Native** | `board/mazda-gen1/`, `tools/{greenlight-vpu,greenlight-v4l2-cam,option-a2-ffx00,kodo-atlas-baker,bench-probes}` | Linux 7.3.7 DTS/patches/init, CODA960 VPU & IPU2 camera daemons, Split-TOOB flasher, HIL probes |
| **Scripts** | `scripts/{build-cmu-image.sh,check-safety-invariants.sh,bench-hil-smoke.py,bootstrap/,usb-key/}` | Reproducible image builds, 11/11 safety gates, HIL smoke harness, USB bootstrapper & signed USB Key |
