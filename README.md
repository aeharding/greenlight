# Greenlight OS

[![CI & Safety Gate](https://github.com/aeharding/greenlight/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/aeharding/greenlight/actions/workflows/ci.yml)
[![License: GPL-3.0-or-later](https://img.shields.io/badge/License-GPL--3.0--or--later-blue.svg)](LICENSE)

**Instant-boot, zero-webview, pure-Rust automotive OS with an open Car HAL.**

> Turn the key → green light → go.

> **Experimental Automotive Software — No Warranty / Use at Your Own Risk:**
> Greenlight OS is experimental, community-developed open-source software licensed
> under the **GNU General Public License v3.0 or later ([`LICENSE`](LICENSE))**
> (`GPL-2.0-only` for Linux kernel/kexec/DTS interfaces in `board/mazda-gen1/`,
> `SIL OFL-1.1` for Inter font assets — see [`NOTICE`](NOTICE)) and provided
> **AS IS**, without warranty of any kind. It interacts with automotive
> infotainment hardware; bench-test thoroughly and comply with all applicable
> motor-vehicle safety regulations. **No proprietary or unlicensed CarPlay
> receiver binary or vendor firmware blobs are included in this repository**
> (see [`NOTICE`](NOTICE) and [`SECURITY.md`](SECURITY.md)).

Greenlight OS replaces legacy OEM infotainment stacks (starting with 2014+ Mazda Connect Gen-1 i.MX6Q CMUs) with a memory-safe **Mainline Linux 7.3.7 + Rust** daily-driver OS built for speed, FMVSS 111 safety, and hackability — running from RAM and a removable SD card with **zero internal flash writes and zero brick risk**.

### Try It on Your Laptop in 3 Lines (Zero Hardware Required)

```bash
git clone https://github.com/aeharding/greenlight.git && cd greenlight
cargo test --locked --workspace --all-features
cargo run -p greenlight-daemon -- --sim
```

- **In-Car SD Install & Recovery:** [`docs/in-car-install.md`](docs/in-car-install.md)
- **Building, ARMv7 Cross-Compile & CMU Images:** [`docs/building.md`](docs/building.md)
- **v1.0 Ship-Gate & Acceptance Checklist:** [`docs/v1-acceptance-checklist.md`](docs/v1-acceptance-checklist.md)

---

## v1.0 Daily Driver vs. v1.1+ Roadmap

### v1.0 Daily Driver Highlights
- **Mainline Linux `7.3.7` on 2014 i.MX6Q & 60.0 FPS Kodo Obsidian GLES2:** Pure-Rust DRM/KMS + lean Mesa `etnaviv` (`kmsro`) GLSL ES 1.00 compositor on Vivante GC2000 (`greenlight-kodo`) with MSDF typography, spring-physics rotary controls, real-time silk-wave visualization, and zero webviews (no Chromium/Opera/JCI service soup).
- **FMVSS 111 Unconditional `0 ms` Rearview Camera:** Dual-source hardware **`GPIO43` (`DI_VIP_SHIFTR`)** (synchronous `T=0` boot sample + `5 ms` zero-alloc poller) OR-ed with **Renesas VIP SPI**, unconditionally preempting UI, CarPlay, and Night Auto Screen-Off onto full-width `800×480` `ADV7180 → IPU2_CSI1` V4L2 video with `>= 1200` safety minimum brightness (`REVERSE_MIN_BRIGHTNESS`) and `< 5 ms` HID release. Early-boot Reverse defers cleanly to stock (`exit 13`) without burning a boot attempt.
- **Night Auto-Dim & Auto Screen-Off:** Automatic day/night LVDS backlight ramps (`100..=3000 ms`) and Night Auto Screen-Off with `< 30 ms` wake on Commander or Touch input (first wake blip swallowed so it never triggers an unintended tap).
- **Wireless CarPlay Bridge, First-Time Pairing & Honest Settings:** Native Apple MFi 2.0C (`i2c-2 @ 0x10`), TI `WL1285Q` AP (`00:A0:40` Vendor IE), CODA960 hardware H.264 VPU (zero-cold-reconfigure in-band SPS policy + ARMv7 NEON fallback), `tlv320aic310x` 48 kHz ALSA audio, CarPlay Continuity & iAP2 IPC bridge (`greenlight-carplay`), native first-time Bluetooth pairing, honest 4-category Settings (zero phantom controls or demo strings), and one-shot **Reboot to Stock Mazda** (`greenlight-boot skip-once`).
  - **Honest CarPlay Receiver Boundary:** Greenlight OS provides the open Car HAL, Kodo GLES2 compositor, CODA960 VPU pipeline, and CarPlay Continuity IPC bridge, and **does not bundle a proprietary or unlicensed CarPlay receiver binary**. Users supply a compatible receiver binary at runtime via `--carplay-rx-bin`.
- **Crash-Safe `GL_DATA` (`p4`) Persistence & `0.41 s` ACC-OFF `0.002 A` Deep Sleep:** Double-buffered `GLP1` CRC32-framed settings, FM/AM presets, per-car Wi-Fi PSK, and `0600` owner-only BlueZ/CarPlay vaults (`greenlight-persist`) on removable SD `p4`. On ACC OFF, a dedicated worker thread completes `syncfs` + `MS_RDONLY` remount within a `250 ms` budget — well ahead of Mazda's `410 ms` (`0.41 s`) pin-1K USB/SD power cut — transitioning straight into verified **`0.001–0.002 A`** factory deep sleep.
- **Native USB FLAC/MP3/WAV Audio & Dual-Bus FM/AM RDS:** Zero-brick `greenlight-media` scanner (`O_NOFOLLOW` + `/proc/mounts` policy gate, bounded WAV/FLAC/MP3 tag parser, streaming 48 kHz stereo PCM with Q15 software polite ducking and lock-free 60 Hz Silk RMS) wired into `greenlightd`, alongside Mazda Gen-1 dual-bus FM/AM RDS.
- **Offline 4-Partition SD Boot & 7/7 Safety/Privacy CI Gate:** Unprivileged, loop-free [`scripts/pack-sd-card.sh`](scripts/pack-sd-card.sh) (`CMUBOOT` FAT32, A/B `GL_SYS_A`/`GL_SYS_B` ext4, `GL_DATA` ext4), decoupled ~5.1 KiB `oc_kexec_jump.ko` + DDR3 stager (`<= 64 MiB`, bypassing stock Linux 3.0.35's `11.86 MiB` `MODULES_VADDR` ceiling), automatic `greenlight-boot settle`, and 7/7 strict CI enforcement (`scripts/check-safety-invariants.sh --strict`).

### `v1.1+` Roadmap
- **Live Wireless Android Auto Bring-Up:** Clean-room GPLv3 AAP engine & pluggable `ProjectionProvider` switcher (`crates/greenlight-aa`, `#15`) are already in-tree and tested offline; live phone bring-up targets `v1.1`.
- **Post-Drive Home Wi-Fi STA Sync & Ed25519-Signed OTA:** Bounded post-drive VIP power-hold, `WL1285Q` STA sync, and A/B OTA staging (`crates/greenlight-sync`, `#4`).
- **Headless Door-Unlock Pre-Wake & `< 4 s` Early Boot:** Headless pre-wake orchestration (`crates/greenlight-fastconnect`, `#3`) and live bench validation of the pre-`autostart` early-boot spike (`docs/early-boot-and-pnp-research.md`).
- **Interactive Offline Vector Maps UI:** Wiring `crates/greenlight-maps` (`.glmap` v1 tile store + 60 fps culler + HUD TBT engine, `#24`) into the Kodo UI.
- **OEM BCM & Active Driving Display (HUD) Integration:** Native vehicle settings and pop-up HUD turn-by-turn output.
- **Evergreen Userspace Bump:** Debian Trixie + Mesa 25/26 userspace refresh (`#34`).

---

## Two-Phase In-Car Install Model (Honest `v70` / `v74` Positioning)

Plugging a Greenlight SD card into an untouched factory Mazda Connect Gen-1 CMU will **not** auto-boot on its own — stock Linux `3.0.35` does not execute binaries from the SD slot, and locked `v70`/`v74` firmware disabled factory USB autorun. Installation follows a strict, reversible two-phase model (full steps in [`docs/in-car-install.md`](docs/in-car-install.md)):

1. **Phase 1 — One-Time Reversible Carrier Hook (`greenlight-bootstrap`):**
   Greenlight ships its own tiny, auditable POSIX `sh` bootstrapper ([`scripts/bootstrap/`](scripts/bootstrap)) with **zero bootloader, NOR, NAND, eMMC, or OCOTP eFuse writes** and **100% side-by-side compatibility with Open Connect** (both share the identical [`docs/boot-spec.md`](docs/boot-spec.md) `CMUBOOT` SD contract):
   - **Pre-`59.00.502` (`v55`–`59.00.449`):** Plug-and-play FAT32 USB (`./scripts/bootstrap/build-usb-bootstrapper.sh`), zero serial required.
   - **Existing Open Connect, SSH, or Mazda AIO:** One-command co-resident install (`greenlight-bootstrap.sh install`) — automatically defers without modifying Open Connect if Open Connect already dispatches `greenlight-boot`, and never clobbers `/usr/bin/autostart` or Open Connect files.
   - **Bone-Stock Locked `v70` / `v74` (No Existing Shell):** Guided one-time serial installer (`./scripts/bootstrap/serial-install.sh`) — or install Open Connect first on supported `74.00.324A+` units as a 100% co-resident carrier.
   - Completely reversible via `greenlight-bootstrap.sh uninstall`.
2. **Phase 2 — Forever Plug-SD-and-Drive, Pull-SD-to-Stock:**
   Eject your **factory Mazda Navigation SD card** and store it safely in the glovebox, then insert your Greenlight SD card. From that point on, all boots, updates, settings, and Bluetooth/CarPlay vaults live exclusively on the removable SD card — **zero internal flash writes**. Pull the SD card (or reinsert your factory Nav SD card, or select **Reboot to Stock Mazda**) at any time to boot 100% factory stock Mazda Connect.

---

## Core Safety & Architecture Principles

1. **Zero-Brick Hardware Partitioning:** Internal boot flash (`ecspi1` NOR), stock rootfs (`gpmi` NAND), internal eMMC (`usdhc3`), and eFuses (`ocotp`) stay hardware-disabled in both `board/mazda-gen1/imx6q-mazda-cmu.dts` and `board/mazda-gen1/kernel.fragment` (all 13 mandatory Kconfig locks verified in CI).
2. **Backup Camera Always Wins (FMVSS 111):** Hardware Reverse sense (`GPIO43` || Renesas VIP SPI) overrides UI, projection, backlight dimming, and powerdown/sleep transitions unconditionally.
3. **Strict 2-Layer Open Car HAL (`greenlight-hal` v1):** Board-specific OEM protocol glue lives strictly in Layer 1 (`greenlight-hal-mazda-gen1`). Every Layer 2 app, compositor, and projection engine talks only to the versioned Car HAL — and runs deterministically on macOS/Linux via `greenlight-hal-sim`.
4. **Bounded Memory on 1 GiB Embedded Silicon:** IPC sockets, VFAT/ext4 mounts, metadata parsers, map packs, and flight-recorder rings enforce strict size/depth ceilings, `O_NOFOLLOW` containment, and zero-allocation 60 fps hot loops.

```text
┌─────────────────────────────────────────────────────────────────────────────┐
│                   Layer 2 — Hardware-Agnostic Rust OS                       │
│                                                                             │
│  ┌──────────────────┐ ┌──────────────────┐ ┌──────────────┐ ┌────────────┐  │
│  │ CarPlay Bridge   │ │ Wireless Android │ │ Native Media │ │ Offline    │  │
│  │ (Continuity/iAP2)│ │ Auto (v1.1 AAP)  │ │ & Silk RMS   │ │ Maps (v1.1)│  │
│  └────────┬─────────┘ └────────┬─────────┘ └──────┬───────┘ └──────┬─────┘  │
│           │ CODA960 VPU /      │                  │                │        │
│           │ DMA-BUF Overlay    │                  │                │        │
│  ┌────────▼────────────────────▼──────────────────▼────────────────▼─────┐  │
│  │     greenlight-kodo (Etnaviv GLES2) + greenlight-compositor (DRM)     │  │
│  │   [Top HW Plane: FMVSS 111 GPIO43 || VIP Reverse — Always Wins!]      │  │
│  └────────────────────────────────┬──────────────────────────────────────┘  │
│                                   │                                         │
│            ═══ Open Car HAL Protocol (greenlight-hal v1) ═══                │
│  car.power | car.camera | car.input | car.hud | car.audio | car.tuner | veh │
└───────────────────────────────────┬─────────────────────────────────────────┘
                                    │
┌───────────────────────────────────▼─────────────────────────────────────────┐
│                   Layer 1 — Board HAL (Written ONCE)                        │
│                                                                             │
│  ┌───────────────────────────────┐   ┌───────────────────────────────────┐  │
│  │    greenlight-hal-mazda-gen1  │   │         greenlight-hal-sim        │  │
│  │  • VIP SPI (ecspi2 @ 4 MHz)   │   │  • macOS/Linux desktop simulator  │  │
│  │  • GPIO43 + ADV7180 CSI cam   │   │  • Deterministic E2E driving &    │  │
│  │  • Apple MFi 2.0C (i2c-2)     │   │    v1.0 daily-driver ship gates   │  │
│  │  • TLV320AIC310x + WL1285Q    │   │  • Zero bench hardware required   │  │
│  └───────────────────────────────┘   └───────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────────────────┘
```

---

## Repository Layout & Crate Inventory

### Rust Workspace Crates (`crates/`)

| Crate | Layer | Description |
|---|---|---|
| [`crates/greenlight-hal`](crates/greenlight-hal) | HAL Spec | Versioned Open Car HAL v1 types, traits, bounded NDJSON wire protocol, and Unix socket transport |
| [`crates/greenlight-hal-mazda-gen1`](crates/greenlight-hal-mazda-gen1) | Layer 1 | Mazda Connect Gen-1 Renesas VIP SPI protocol, `DO_WDI` watchdog, `GPIO43` Reverse, `ADV7180` camera, `TLV320AIC310x` DSP ducking, dual-bus FM/AM RDS, Day/Night LVDS ramp, Apple MFi 2.0C, and Commander hard keys |
| [`crates/greenlight-hal-sim`](crates/greenlight-hal-sim) | Layer 1 | Desktop simulator HAL, deterministic E2E driving scenarios, soak tests, and v1.0 daily-driver ship-gate test suite |
| [`crates/greenlight-boot`](crates/greenlight-boot) | Boot | Zero-brick static ARMv7 (`musl`) SD-card chainloader (`greenlight-boot` v1): `boot`, `verify`, `dry-run`, `settle`, `skip-once`, `pack`, DDR3 stager (`<= 64 MiB`), and Linux 3.0.35 ABI compatibility |
| [`crates/greenlight-persist`](crates/greenlight-persist) | Storage | Crash-safe `GL_DATA` (`p4`) `GLP1` CRC32 state store, `0600` BlueZ/CarPlay secret vaults, zero-brick removable-only mount guard, and worker-thread `0.41 s` ACC-OFF quiesce |
| [`crates/greenlight-compositor`](crates/greenlight-compositor) | Layer 2 | Lightweight DRM/KMS compositor, dynamic `/dev/dri/card0..7` discovery, and FMVSS 111 safety-first hardware camera override |
| [`crates/greenlight-kodo`](crates/greenlight-kodo) | Layer 2 | Kodo Obsidian v1.3 60 fps GLSL ES 1.00 compositor, spring physics engine, MSDF text batcher, silk visualizer, and Vivante GC2000 `etnaviv` DRM/EGL backend |
| [`crates/greenlight-carplay`](crates/greenlight-carplay) | Layer 2 | CarPlay Continuity & iAP2 bridge: Modes resource arbitration, smart Commander routing, NDJSON IPC, pop-up HUD turn-by-turn mapper, mid-call timer, and iAP2 NMEA/Location pass-through |
| [`crates/greenlight-aa`](crates/greenlight-aa) | Layer 2 | Clean-room GPLv3 pure-Rust Wireless Android Auto (AAP) engine and pluggable `ProjectionProvider` switcher (`v1.1+` bring-up) |
| [`crates/greenlight-fastconnect`](crates/greenlight-fastconnect) | Layer 2 | Wireless CarPlay fast-connect orchestration: headless door-unlock pre-wake (`v1.1+`), race-free active BT paging, immediate IPv6 `fe80::` mDNS readiness, and `greenlight-boot-prof` profiler |
| [`crates/greenlight-media`](crates/greenlight-media) | Layer 2 | Zero-brick removable USB audio library scanner (`O_NOFOLLOW`), bounded WAV/FLAC/MP3 tag parser, streaming 48 kHz PCM resampler with Q15 polite ducking, and 60 Hz Silk RMS analyzer |
| [`crates/greenlight-maps`](crates/greenlight-maps) | Layer 2 | Clean-room offline `.glmap` v1 binary vector tile store (double CRC32 + anti-rollback OTA hot-swap), zero-alloc 60 fps 800×480 culler, and turn-by-turn guidance engine (`v1.1+` UI wiring) |
| [`crates/greenlight-sync`](crates/greenlight-sync) | Layer 2 | Bounded post-drive VIP power-hold, `WL1285Q` Home Wi-Fi STA sync, and Ed25519-signed OTA staging (`v1.1+` bring-up) |
| [`crates/greenlight-recorder`](crates/greenlight-recorder) | Diagnostics | Bounded black-box flight recorder (`greenlight-recorder`) and deterministic replay harness (`greenlight-replay`) |
| [`crates/greenlight-daemon`](crates/greenlight-daemon) | Runtime | Top-level `greenlightd` system supervisor integrating HAL, `GPIO43` dual-source Reverse, Kodo GLES2, `greenlight-persist`, `greenlight-media`, `greenlight-carplay`, and projection switching |

### Board Support, Native Tools & Scripts

| Path | Description |
|---|---|
| [`board/mazda-gen1/`](board/mazda-gen1) | Mainline Linux 7 device tree (`imx6q-mazda-cmu.dts`), Zero-Brick `kernel.fragment`, decoupled `oc_kexec_jump.ko` DDR3 trampoline (`GPL-2.0-only`), and offline `/init` scripts |
| [`tools/greenlight-vpu/`](tools/greenlight-vpu) | Event-driven CODA960 hardware H.264 VPU decoder daemon (`greenlight_vpu.cpp`), zero-`SEQ_INIT` pre-warm frame, and in-band SPS policy unit tests |
| [`tools/kodo-atlas-baker/`](tools/kodo-atlas-baker) | Offline host C++17 MSDF font & UI asset baker |
| [`scripts/`](scripts) | `pack-sd-card.sh` (loop-free 4-partition SD builder/verifier), `build-cmu-image.sh`, `check-safety-invariants.sh` (`7/7` strict gate), `v1-offline-acceptance.sh`, `bootstrap/` (`greenlight-bootstrap`), `carrier-hook/`, `early-boot/`, and offline regression suites (`test-*.sh`) |

---

## Documentation Index

| Document | Topic |
|---|---|
| [`docs/in-car-install.md`](docs/in-car-install.md) | Two-phase install (`greenlight-bootstrap` & Open Connect co-residency), 4-partition SD flashing, and Pull-SD-to-Stock recovery |
| [`docs/v1-acceptance-checklist.md`](docs/v1-acceptance-checklist.md) | v1.0 Daily-Driver ship-gate & unplugged no-`eth0` live CMU acceptance checklist (7 gates + offline artifact scorecard) |
| [`docs/building.md`](docs/building.md) | Desktop builds, static `armv7-unknown-linux-musleabihf` Linux 3.0.35 ABI compatibility, and reproducible CMU image builds |
| [`docs/architecture.md`](docs/architecture.md) | 2-layer system architecture, FMVSS 111 camera pipeline, and DRM/VPU media path |
| [`docs/car-hal-spec.md`](docs/car-hal-spec.md) | Standardized, versioned Open Car HAL protocol (`greenlight-hal` v1) |
| [`docs/boot-spec.md`](docs/boot-spec.md) | Generic `CMUBOOT` SD-card chainload boot specification (`cmu-boot.toml` schema v1, exit codes `10..15`, Open Connect interoperability) |
| [`docs/carrier-hook.md`](docs/carrier-hook.md) | Minimal reversible stock Mazda Connect carrier hook reference |
| [`docs/early-boot-and-pnp-research.md`](docs/early-boot-and-pnp-research.md) | Early-boot (`< 4 s`) hook engineering spike, Open Connect co-residency contract, and honest `v70`/`v74` plug-and-play research |
| [`docs/persistence.md`](docs/persistence.md) | Crash-safe `GL_DATA` (`p4`) persistence, `0600` key vaults, removable-only guard, and `0.41 s` ACC-OFF quiesce |
| [`docs/usb-media.md`](docs/usb-media.md) | Native USB audio library, bounded WAV/FLAC/MP3 tag parser, Q15 ducking, and 60 Hz Silk RMS engine |
| [`docs/offline-maps.md`](docs/offline-maps.md) | Offline `.glmap` v1 binary vector tile store, 60 fps viewport culler, and turn-by-turn engine |
| [`docs/carplay-continuity.md`](docs/carplay-continuity.md) | CarPlay Continuity, Modes arbitration, smart Commander routing, and iAP2 HUD/NMEA bridge |
| [`docs/carplay-fast-connect.md`](docs/carplay-fast-connect.md) | Wireless CarPlay fast-connect orchestration and boot-stage latency profiler |
| [`docs/wireless-android-auto.md`](docs/wireless-android-auto.md) | Clean-room Wireless Android Auto (AAP) engine and pluggable `ProjectionProvider` switching |
| [`docs/postdrive-sync.md`](docs/postdrive-sync.md) | Bounded post-drive VIP power-hold, Home Wi-Fi STA sync, and Ed25519-signed OTA staging |
| [`docs/etnaviv-gc2000-plan.md`](docs/etnaviv-gc2000-plan.md) | Vivante GC2000 (`etnaviv` + `kmsro`) enablement and ARMv7 lean Mesa plan |
| [`docs/mazda-gen1-hardware.md`](docs/mazda-gen1-hardware.md) | Real-silicon M0 hardware dossier for Mazda Connect Gen-1 (i.MX6Q rev 1.2) |
| [`CHANGELOG.md`](CHANGELOG.md) | Release changelog summarizing v1.0.0 Daily Driver readiness |
| [`SECURITY.md`](SECURITY.md) & [`NOTICE`](NOTICE) | Safety invariants, vulnerability reporting, and component license boundaries |

---

## Hardware Verification Status (Mazda Connect Gen-1 Silicon)

### Verified Live on Real i.MX6Q Bench Silicon (`74.00.324A NA`)
- **Mainline Linux `7.3.7-greenlight` SMP & 60.0 FPS Kodo Obsidian GLES2:** Live RAM kexec boot (~`88 MB` RAM used / `936 MB` free), dynamic KMS discovery, `60.0 fps` Vivante GC2000 `etnaviv` GLES2 scanout (`800×480` LVDS, `0` UART1 RX floods).
- **Zero-Brick Hardware Partitioning & `0.002 A` Deep Sleep:** Internal NOR (`ecspi1`), NAND (`gpmi`), eMMC (`usdhc3`), and eFuses (`ocotp`) disabled; pure-Rust `DO_WDI` (`gpio-84`) watchdog + Renesas VIP SPI keepalive (`0` NACKs, `0` bad checksums) transitioning cleanly on ACC OFF into **`0.001–0.002 A` (`0.02 W`)** factory deep sleep.
- **FMVSS 111 Hardware Backup Camera & `GPIO43` Polarity:** Live `720×480 UYVY` `ADV7180 → IPU2_CSI1` (`/dev/video7`) scaled full-width `800×480` with unconditional Reverse preemption over live CarPlay, plus live Linux `7.3.7` confirmation of `GPIO43` (`gpiochip1 = 20a0000.gpio`, `GPIO2_IO11`, `active_low=0`, idle `value=0`).
- **Wireless CarPlay Bridge & 2.6-Hour Endurance Soak:** Live Apple MFi 2.0C (`i2c-2 @ 0x10`) auth + TI `WL1285Q` AP (`00:A0:40` Vendor IE) + CODA960 hardware H.264 / ARMv7 NEON decode + 48 kHz `tlv320aic310x` ALSA audio + live Touch & Commander Knob. Verified across a **`9,409 s` (2 h 36 m)** continuous soak (`107,362` H.264 frames decoded, `10,426 / 10,426` VIP SPI ACKs, `0` kernel warnings, `0`-byte RSS leak).
- **Automated Offline CI & Ship Gates (100% Green):** Full workspace tests, zero-warning Clippy (Linux + ARMv7), `7/7` strict safety/privacy gate, loop-free 4-partition SD packer + `fsck.fat`/`e2fsck`, offline init, `greenlight-bootstrap` (`75/75`), early-boot co-residency (`59/59`), CODA960 VPU SPS policy tests, and `v1-offline-acceptance.sh --mode sim`.

### Remaining Live-Bench Sign-Off for v1.0.0 Tag
- **Unplugged No-`eth0` 7-Gate Live Bench Acceptance ([`docs/v1-acceptance-checklist.md`](docs/v1-acceptance-checklist.md)):** Final end-to-end live CMU verification with bench Ethernet physically disconnected (3× SD cold-boot settle, native Bluetooth/CarPlay pairing, Night Auto Screen-Off, `GPIO43` Reverse preemption across all states, `<= 250 ms` ACC-OFF `GL_DATA` quiesce to `0.002 A`, warm auto-reconnect, and stock recovery).
- **Early-Boot `< 4 s` Bench Timing Probe ([`docs/early-boot-and-pnp-research.md`](docs/early-boot-and-pnp-research.md)):** Read-only `scripts/early-boot/bench-probe-early-boot.sh` capture on stock Linux `3.0.35` before enabling pre-`autostart` hooks by default.

---

## Verification & Cross-Compilation Commands

```bash
# Run the 7/7 static safety, zero-brick, licensing & privacy gate
./scripts/check-safety-invariants.sh --strict

# Run the automated v1.0 offline daily-driver ship gate & offline script suites
./scripts/v1-offline-acceptance.sh --mode sim
./scripts/test-greenlight-bootstrap.sh
./scripts/test-early-boot-spike.sh

# Cross-compile the static Linux 3.0.35-compatible SD chainloader (~520 KiB)
rustup target add armv7-unknown-linux-musleabihf
cargo build --locked --release --target armv7-unknown-linux-musleabihf -p greenlight-boot

# Type-check the full Linux 7.3.7 ARMv7 workspace
rustup target add armv7-unknown-linux-gnueabihf
cargo check --locked --target armv7-unknown-linux-gnueabihf --workspace --all-features
```
