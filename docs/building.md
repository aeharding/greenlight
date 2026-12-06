# Building Greenlight OS & Packing a Verified `CMUBOOT` SD Card

This guide covers reproducible builds for:
1. Desktop unit tests and simulator (`macOS` / `Linux`),
2. The zero-brick SD-card chainloader (`greenlight-boot` v1) — including **Linux 3.0.35 ARMv7 static linking & ABI compatibility**,
3. The full Mazda Connect Gen-1 CMU image (`scripts/build-cmu-image.sh`), and
4. Packing, verifying, and deploying a FAT32 `CMUBOOT` SD card.

---

## 1. Prerequisites

- **Rust toolchain** (edition 2024; on Homebrew macOS ensure `/opt/homebrew/opt/rustup/bin` is on `PATH`).
- **ARMv7 static musl target** (for `greenlight-boot` on stock Mazda Connect Linux 3.0.35):
  ```bash
  rustup target add armv7-unknown-linux-musleabihf
  ```
- **Docker** (only needed for full CMU glibc userspace + Linux 7.3.7 kernel image builds).

Run all host tests (no hardware or Docker required):

```bash
cargo test --workspace
cargo test -p greenlight-boot
cargo clippy -p greenlight-boot --all-targets -- -D warnings
```

---

## 2. Building `greenlight-boot` (ARMv7 Linux 3.0.35 Compatibility)

### Why Static `armv7-unknown-linux-musleabihf` Is Mandatory for Stock Mazda Carrier

The stock Mazda Connect Gen-1 CMU (`74.00.324A NA`) runs **Linux 3.0.35** on an i.MX6Q rev 1.2 (Dual Cortex-A9, VFPv3-D32 + NEON, `CONFIG_AEABI=y`, `CONFIG_VFP=y`, `CONFIG_ARM_THUMB=y`, `CONFIG_MODULES=y`, `CONFIG_VFAT_FS=y`, `CONFIG_GPIO_SYSFS=y`, `CONFIG_INPUT_EVDEV=m`).

| Target Triple | Linking | `.note.ABI-tag` | Runs on Stock Linux 3.0.35? | Runs on Mainline Linux 7.3.7? |
|---|---|---|---|---|
| **`armv7-unknown-linux-musleabihf`** *(recommended)* | Static (`+crt-static`, `-static`, `rust-lld`) | None (`SYSV`, zero `PT_INTERP`) | **Yes** (`boot`, `verify`, `dry-run`) | **Yes** (`settle`, `verify`, `pack`) |
| `armv7-unknown-linux-gnueabihf` (Bookworm glibc 2.36) | Dynamic (`libc.so.6`, `libgcc_s.so.1`) | `OS: Linux, ABI: 3.2.0` | **No** (`FATAL: kernel too old` + missing `GLIBC_2.3x`) | **Yes** (`settle`, `verify`, `pack`) |

Key Linux 3.0.35 syscall & ABI invariants enforced in `crates/greenlight-boot`:
- **Zero dynamic libraries & zero kernel-version ABI gate:** `.cargo/config.toml` configures `armv7-unknown-linux-musleabihf` with `linker = "rust-lld"` and `["-C", "target-feature=+crt-static", "-C", "link-arg=-static"]`, producing a single ~520 KiB stripped static ELF (`ARMv7-A`, `Thumb-2`, `VFPv3-D16`, hard-float EABI) that cross-compiles directly on macOS or Linux without an external C cross-linker.
- **`SYS_init_module` (ARM EABI #128), NOT `SYS_finit_module`:** `finit_module` was introduced in Linux 3.8 and fails with `-ENOSYS` on 3.0.35. `greenlight-boot` reads `oc_kexec*.ko` into a bounded buffer once (zero TOCTOU), verifies its SHA-256 in memory, enforces stock Linux 3.0.35's `11.86 MiB` (`12,435,456 B`) `MODULES_VADDR` ceiling, and calls `SYS_init_module(ptr, len, params)`.
- **Decoupled DDR3 stager (`kexec_mode = "staged"`, recommended):** For images with lean Mesa `etnaviv` / GC2000 that exceed stock 3.0.35's `11.86 MiB` monolithic `.ko` ceiling, `greenlight-boot` streams verified `zImage || dtb` (up to `64 MiB`) via `/dev/mem` (`O_RDWR | O_SYNC | O_CLOEXEC | O_NOFOLLOW`, `mmap2`) into `0x38000000` inside the `galcore` carveout, verifies FNV-1a + SHA-256 directly on DDR3 readback, publishes the `"GLKX"` header at `0x37ff1000` (cleared on any late Reverse abort or kexec error), and invokes the ~5.1 KiB `oc_kexec_jump.ko`.
- **Classic POSIX atomic persistence & `openat(O_NOFOLLOW)` containment on FAT32/VFAT:** State transitions unlink any stale `.tmp`, create a fresh file via `open(O_CREAT|O_EXCL|O_NOFOLLOW)` -> `write` -> `fsync(file_fd)` -> `rename(2)` -> `fsync(parent_dir_fd)` (deliberately avoiding `O_TMPFILE` [Linux 3.11] and `renameat2` [Linux 3.15]). Payload reads walk `boot_dir` step-by-step via `openat(O_NOFOLLOW|O_CLOEXEC)` (Linux 2.6.16+) and verify ELF/FDT/`zImage` binary magic and non-empty size bounds before burning an attempt.
- **Classic `evdev` + `sysfs` interlocks (zero-TOCTOU FMVSS 111 Reverse):** Reverse gear sense reads `/sys/class/gpio/Reverse/value` (falling back to a temporary export/unexport of `/sys/class/gpio/gpio43/value`, `DI_VIP_SHIFTR`, so stock `cmu_io`/`vim_app` never sees `-EBUSY`) **three times**: before hashing, after hashing (before burning an attempt), and immediately before `SYS_init_module` (remounting `/tmp/mnt/data_persist` back RW if a late Reverse abort or failed `SYS_init_module` occurs). Escape-hatch polling checks `/tmp/greenlight-escape-hatch`, `/run/greenlight-escape-hatch`, and Linux 2.6+ `EVIOCGKEY` (`0x80604518`, opened `O_NONBLOCK|O_CLOEXEC`) across `/dev/input/event*`. *(Note: during very early stock 3.0.35 boot before `vim_app` spawns a uinput device, the physical Commander Back button is delivered over VIP SPI; carrier hooks running pre-`vim_app` should assert `/tmp/greenlight-escape-hatch` if VIP reports Back held.)*
- **Lean, auditable dependency graph:** `crates/greenlight-boot` depends **only** on `libc` (pure-Rust FIPS 180-4 SHA-256 and strict TOML schema v1 parser with zero proc-macro or crypto supply-chain bloat).

### Build Commands

```bash
# 1. Static ARMv7 binary for BOTH stock Linux 3.0.35 carrier AND mainline Linux 7.3.7 (~520 KiB)
cargo build --release --target armv7-unknown-linux-musleabihf -p greenlight-boot
# Output: target/armv7-unknown-linux-musleabihf/release/greenlight-boot

# Verify ELF attributes (no PT_INTERP, no .note.ABI-tag 3.2.0):
file target/armv7-unknown-linux-musleabihf/release/greenlight-boot

# 2. Optional: host binary (macOS/Linux) for packing & verifying SD cards on your workstation
cargo build --release -p greenlight-boot
```

---

## 3. Reproducible CMU Image Build (`scripts/build-cmu-image.sh`)

Runtime-only proprietary blobs (Bookworm armhf sysroot, TI WL1285Q firmware, NXP CODA960 VPU firmware, SDMA firmware, regulatory DB, and `oc_kexec` trampoline sources) are **never committed to git**. All paths are configured via environment variables with clean repo-local defaults (`./work/...`, `./dist`) — zero hardcoded personal or scratch directories.

### Environment Variables

| Variable | Default | Description |
|---|---|---|
| `GREENLIGHT_SYSROOT_DIR` | `<repo>/work/sysroot` | External host root containing `arm-tools/rootfs`, base `initramfs.cpio.gz`, `wl128x-fw5/`, `cmu-bins/lib/firmware/`, `sdma-imx6q.bin`, `regulatory.db*`, and OpenH264 `codec_api.h` |
| `GREENLIGHT_KEXEC_DIR` | `<repo>/work/kexec` | Optional external kexec source dir (`staged` mode uses in-repo `board/mazda-gen1/kexec/{oc_kexec_jump.c,oc_kexec_jump_tramp.S}` automatically; `embedded`/`both` require `oc_kexec.c` + `oc_kexec_tramp.S`) |
| `GREENLIGHT_KEXEC_MODE` | `staged` | `staged` (~5.1 KiB `oc_kexec_jump.ko`, 64 MiB DDR3 payload ceiling), `embedded` (legacy monolithic `.ko`, hard-gated at `11.86 MiB`), or `both` |
| `GREENLIGHT_INITRAMFS_COMPRESS` | `gzip` | `gzip` (`initramfs-*.cpio.gz`) or `xz` (`initramfs-*.cpio.xz` using `xz --check=crc32 --arm --lzma2=dict=1MiB -6` + `CONFIG_RD_XZ=y`, saving ~2.5–3 MiB) |
| `GREENLIGHT_KEXEC_MAX_BYTES` | `12435456` | Hard ceiling (`11.86 MiB`) enforced on monolithic `embedded` `.ko` builds to prevent stock 3.0.35 `vmap allocation failed` |
| `GREENLIGHT_OUT_DIR` | `<repo>/dist` | Output directory for compiled artifacts (`oc_kexec_greenlight-*.ko`, `zImage-*`, `imx6q-mazda-cmu.dtb`, `initramfs-*.cpio.gz`, `greenlight-overlay.cpio.gz`) |
| `GREENLIGHT_BLOBS_DIR` | *(unset; checks `GREENLIGHT_OUT_DIR`)* | Optional separate directory holding prebuilt `libopenh264.so.7` and `vpu_fw_imx6q_311.bin` (staged into `GREENLIGHT_OUT_DIR` automatically) |
| `GREENLIGHT_IMAGE_TAG` | `hw11` | Artifact version tag |
| `GREENLIGHT_RUST_IMAGE` | `greenlight-rust-armhf:latest` | Docker image with Rust + `armv7-unknown-linux-gnueabihf` + `arm-linux-gnueabihf-g++` |
| `GREENLIGHT_KERNEL_IMAGE` | `mazda-linux6-builder:latest` | Docker image for ARMv7 kernel/DTB/kexec build |
| `GREENLIGHT_KERNEL_VOL` | `linux7-build` | Docker volume containing the configured Linux 7.3.7 source tree at `/build/linux` |
| `GREENLIGHT_CARGO_REG_VOL` | `greenlight-cargo-reg` | Docker volume caching Cargo crates.io registry across builds |
| `GREENLIGHT_CARGO_GIT_VOL` | `greenlight-cargo-git` | Docker volume caching Cargo git dependencies across builds |

*(Legacy aliases `SCRATCH_DIR`, `KEXEC_DIR`, `OUT_DIR`, and `IMAGE_TAG` remain accepted as fallbacks if the `GREENLIGHT_*` equivalents are unset.)*

### Expected External Host Blob Layout

```text
$GREENLIGHT_SYSROOT_DIR/
├── arm-tools/rootfs/
│   ├── lib/arm-linux-gnueabihf/ld-linux-armhf.so.3
│   ├── usr/sbin/hostapd
│   └── ... (Debian Bookworm armhf rootfs + OpenH264 codec_api.h)
├── initramfs.cpio.gz                         # Base busybox initramfs
├── wl128x-fw5/
│   ├── wl128x-fw-5-mr.bin
│   └── wl128x-fw-5-sr.bin
├── cmu-bins/lib/firmware/
│   ├── ti-connectivity/wl1271-nvs.bin
│   ├── TI128x_INIT.bts
│   └── TIInit_10.6.15.bts
├── sdma-imx6q.bin
├── regulatory.db
└── regulatory.db.p7s

$GREENLIGHT_KEXEC_DIR/
├── oc_kexec.c
└── oc_kexec_tramp.S

$GREENLIGHT_BLOBS_DIR/ (or $GREENLIGHT_OUT_DIR/)
├── libopenh264.so.7
└── vpu_fw_imx6q_311.bin
```

### Preflight Check & Full Build

Always run `--check-deps` first to verify all Docker images, volumes, and external blobs before starting a build:

```bash
export GREENLIGHT_SYSROOT_DIR=/path/to/sysroot-and-fw
export GREENLIGHT_KEXEC_DIR=/path/to/kexec-src
export GREENLIGHT_BLOBS_DIR=/path/to/prebuilt-blobs
export GREENLIGHT_OUT_DIR="$PWD/dist"

# 1. Verify all dependencies (exits 0 if ready, 1 with exact missing list otherwise)
./scripts/build-cmu-image.sh --check-deps

# 2. Run the full reproducible build (runs --check-deps automatically first,
#    merges board/mazda-gen1/kernel.fragment into .config, and enforces BOTH
#    the fail-closed Zero-Brick Kconfig gate [MTD/SPI-NOR/GPMI/NVMEM/OCOTP/IMX_THERMAL
#    unset + CONFIG_ARM_APPENDED_DTB=y] AND the Compiled-DTB gate [fdtget asserting
#    status="disabled" on ecspi1, gpmi, usdhc3, and ocotp])
./scripts/build-cmu-image.sh
```

On completion, `$GREENLIGHT_OUT_DIR` contains all four SD-card chainload payloads:
- `oc_kexec_jump-<tag>.ko` (~5.1 KiB, default `GREENLIGHT_KEXEC_MODE=staged`; or `oc_kexec_greenlight-<tag>.ko` under `embedded`/`both`)
- `zImage-7.3.7-greenlight-<tag>` (plus `zImage-7.3.7-greenlight-<tag>-dtb`)
- `imx6q-mazda-cmu.dtb`
- `initramfs-<tag>.cpio.gz` (or `initramfs-<tag>.cpio.xz` when `GREENLIGHT_INITRAMFS_COMPRESS=xz`)

---

## 4. Packing & Verifying a FAT32 `CMUBOOT` SD Card

Format partition 1 of your SD card as **FAT32** with volume label **`CMUBOOT`** (see `docs/boot-spec.md` for the full 4-partition layout).

### Step A — Pack the SD Card (`pack`)

```bash
# Auto-discovers oc_kexec*.ko, zImage*, *.dtb, initramfs*.cpio.gz from $GREENLIGHT_OUT_DIR,
# copies them into <CMUBOOT>/boot/, computes streaming SHA-256 digests, writes cmu-boot.toml
# (schema = 1), initializes settled cmu-boot.state, and re-verifies every file on disk:
cargo run --release -p greenlight-boot -- pack \
  --artifact-dir "$GREENLIGHT_OUT_DIR" \
  --out-dir /Volumes/CMUBOOT \
  --name "Greenlight OS 0.1.0" \
  --board "mazda-gen1-imx6q" \
  --cmdline "console=ttymxc1,115200 cma=96M loglevel=3 clk_ignore_unused rdinit=/init" \
  --max-unsettled-boots 2 \
  --defer-on-reverse true \
  --escape-hatch hold-back
```

Also copy the static ARMv7 chainloader binary onto the SD card (or carrier hook path):

```bash
cp target/armv7-unknown-linux-musleabihf/release/greenlight-boot /Volumes/CMUBOOT/greenlight-boot
```

*(If artifacts are already placed inside `/Volumes/CMUBOOT/boot/`, pass `--in-place` to hash them without copying.)*

### Step B — Verify & Dry-Run (`verify`, `dry-run`)

```bash
# Validate schema v1 manifest, path safety, and streaming SHA-256 of all 4 payloads:
cargo run --release -p greenlight-boot -- verify --boot-dir /Volumes/CMUBOOT

# Simulate full preflight (manifest + interlocks + anti-bootloop state + SHA-256) with ZERO writes:
cargo run --release -p greenlight-boot -- dry-run --boot-dir /Volumes/CMUBOOT
```

### Step C — Carrier Execution (`boot`) & Healthy Settle (`settle`)

On stock Mazda Connect (Linux 3.0.35), the early boot hook runs:

```sh
/mnt/cmuboot/greenlight-boot boot --boot-dir /mnt/cmuboot
# If greenlight-boot returns non-zero (e.g. Reverse engaged, Hold-Back pressed,
# SHA-256 mismatch, or boot attempts exhausted), fall straight through to stock Mazda Connect!
```

Once Greenlight OS boots cleanly in mainline Linux 7.3.7 (after `greenlightd` reaches DRM + VIP alive), settle the anti-bootloop counter:

```sh
/mnt/cmuboot/greenlight-boot settle --boot-dir /mnt/cmuboot
```

### Carrier Exit Codes & Safety Notes

| Exit Code | Meaning | Action by Carrier Boot Hook |
|---|---|---|
| `0` | Success (`verify`/`dry-run`/`settle`/`pack`); on live `boot`, `SYS_init_module` does not return | — |
| `1` | CLI usage or unexpected error | Fall through to stock Mazda Connect |
| `10` | `cmu-boot.toml` missing or invalid schema/path | Fall through to stock Mazda Connect |
| `11` | Payload missing, symlink rejected, or SHA-256 mismatch | Fall through to stock Mazda Connect |
| `12` | Anti-bootloop attempts exhausted (`0` remaining) or corrupt `cmu-boot.state` | Fall through to stock Mazda Connect |
| `13` | Deferred: Reverse gear GPIO asserted or unreadable (**FMVSS 111**) | Fall through to stock Mazda Connect (backup camera preserved; attempt counter NOT decremented) |
| `14` | Skipped: `hold-back` escape hatch asserted | Fall through to stock Mazda Connect (attempt counter NOT decremented) |
| `15` | Pre-kexec state `fsync`, storage quiesce (`MS_REMOUNT\|MS_RDONLY`), or `SYS_init_module` failed | Fall through to stock Mazda Connect |

> **Reverse GPIO Polarity Note:** Raw hardware `GPIO43` (`DI_VIP_SHIFTR`, `GPIO2_IO11`) is **active-HIGH** (`0` = Park, `1` = Reverse), while stock Mazda Connect Gen-1 (`74.00.324A NA`, Linux 3.0.35) exports `/sys/class/gpio/Reverse` with `active_low = 1` so `/sys/class/gpio/Reverse/value` reads `1` in Park and `0` in Reverse (`docs/mazda-gen1-hardware.md` §8.2). `greenlight-boot` inspects the sibling sysfs `active_low` file automatically so BOTH `/sys/class/gpio/Reverse/value` (`active_low = 1`) and raw `/sys/class/gpio/gpio43/value` (`active_low = 0`) decode accurately; pass `--reverse-active-low` / `--reverse-active-high` or `--reverse-gpio <PATH>` to override explicitly.
>
> **v1 `kexec_mode` (`staged` vs `embedded`) & `cmdline` Note:** In `kexec_mode = "staged"` (default for `oc_kexec_jump*.ko`), `greenlight-boot` composes the verified `kernel` (`zImage`) + `dtb` (`imx6q-mazda-cmu.dtb`) directly into physical DDR3 `0x38000000` (replacing any stale embedded DTB so `cmu-boot.toml`'s `dtb` entry is authoritative) and passes the ~5.1 KiB `oc_kexec_jump.ko` to `SYS_init_module`. In legacy `kexec_mode = "embedded"`, `oc_kexec.ko` embeds `zImage+dtb` via `.incbin` and is hard-capped at `11.86 MiB` (`12,435,456 B`). In both modes, Linux 7 consumes bootargs from DTB `chosen/bootargs` (`board/mazda-gen1/imx6q-mazda-cmu.dts`), while `greenlight-boot` validates `cmdline` in `cmu-boot.toml` and forwards `--module-params` to `SYS_init_module`.

---

## 5. Bench HIL & Flight Recorder Script Environment Variables

All helper scripts in `scripts/` use clean repo-local defaults (`./dist/...`) with optional overrides:
- `scripts/bench-e2e.sh`: `CMU_IP`, `CMU_PORT`, `GREENLIGHT_E2E_OUT_DIR` (default `<repo>/dist/e2e-latest`)
- `scripts/bench-recorder-collector.py`: `GREENLIGHT_RECORDER_DIR` or `--dir` (default `<repo>/dist/recorder`), `--bind`, `--udp-port`, `--tcp-port`
- `scripts/bench-snapshot.sh`: `CMU_IP`, `CMU_PORT`, `GREENLIGHT_RECORDER_DIR` (default `<repo>/dist/recorder`), optional `GREENLIGHT_PREVIEW_URL`
