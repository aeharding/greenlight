# Developer & Bench Guide

Everything you need to build, test on your laptop, iterate fast on real hardware, and run the push-button HIL bench smoke suite.

---

## 1. 5-Minute Laptop Loop (No Hardware, No Docker)

Requires Rust (edition 2024; on Homebrew macOS put `/opt/homebrew/opt/rustup/bin` on `PATH`).

```bash
# Unit & integration tests + zero-warning Clippy
cargo test --locked --workspace
cargo clippy --locked --workspace --all-targets -- -D warnings

# Interactive desktop simulator (greenlight-hal-sim)
cargo run -p greenlight-daemon -- --sim

# Mandatory 11/11 safety & zero-brick gates (BOTH profiles must pass before merge)
./scripts/check-safety-invariants.sh --strict
./scripts/check-safety-invariants.sh --strict --fastboot-emmc-boot1
```

---

## 2. ARMv7 Cross-Compile & CMU Image Build

```bash
# Static Linux 3.0.35 + Linux 7.3.7 chainloader (~520 KiB, zero glibc / .note.ABI-tag)
rustup target add armv7-unknown-linux-musleabihf
cargo build --locked --release --target armv7-unknown-linux-musleabihf -p greenlight-boot

# Type-check full Linux 7.3.7 ARMv7 workspace (via Docker builder image)
docker run --rm -v "$PWD:/work" -v greenlight-cargo-reg:/usr/local/cargo/registry \
  -v greenlight-cargo-git:/usr/local/cargo/git -w /work greenlight-rust-armhf:latest \
  cargo check --locked --target armv7-unknown-linux-gnueabihf --workspace
```

### Reproducible CMU Images (`scripts/build-cmu-image.sh`)

Runtime proprietary blobs (Bookworm/Trixie `armhf` sysroot, TI `WL1285Q` firmware, NXP CODA960 VPU firmware, SDMA firmware, `regulatory.db*`, optional external `--carplay-rx-bin`) are **never committed to git**. Point env vars at your local host paths (`./work/...` and `./dist` by default):

| Variable / Flag | Purpose |
|---|---|
| `GREENLIGHT_SYSROOT_DIR` | External sysroot + TI/NXP/SDMA firmware (`default: ./work/sysroot`) |
| `GREENLIGHT_BLOBS_DIR` / `GREENLIGHT_OUT_DIR` | Prebuilt blobs dir & compiled output dir (`default: ./dist`) |
| `--fastboot-emmc-boot1` + `--kernel-comp gzip\|lz4` | Opt-in `mzd-boot` Split-TOOB Fast-Boot build (hard-RO eMMC except `boot1`) |
| `--mzd-boot-bin <PATH>` | Stage ARMv7 [`aeharding/mzd-boot`](https://github.com/aeharding/mzd-boot) binary for Fast USB Live-CD dev boot & Stock escape |
| `--option-a2-bin <PATH>` | Prebuilt static ARMv7 musl `option-a2-ffx00` for zero-USB PID-1 uninstall |
| `--carplay-rx-bin <PATH>` | Optional pluggable CarPlay receiver binary (e.g. [`aeharding/cprxd`](https://github.com/aeharding/cprxd)) |
| `--sysroot-profile bookworm\|trixie` | Default `bookworm` (Mesa `24.0.9`) or opt-in evergreen `trixie` (`#34`) |

```bash
./scripts/build-cmu-image.sh --check-deps
./scripts/build-cmu-image.sh --fastboot-emmc-boot1 --kernel-comp gzip \
  --mzd-boot-bin /path/to/mzd-boot --carplay-rx-bin /path/to/cprxd
```

---

## 3. Fast USB Live-CD Dev Loop (`12.45 s` Cold Override)

On a `mzd-boot` bench unit or test car (staged with `--mzd-boot-bin`), skip Stock `jci-autoupdate` (~45 s) completely during development:

1. Copy your freshly built `greenlight-boot`, `cmu-boot.toml`, and `boot/` payloads onto a plain 1-partition FAT32 USB stick (`/dev/sda1`).
2. Plug in and cold-boot: `mzd-boot` detects the Live USB and kexecs straight into your dev build in **12.45 s** (`1.54 s` post-kexec to glass, `mzd_boot.live_usb=1`, zero internal flash writes, zero kexec loop).
3. Unplug the USB stick to return immediately to your known-good internal boot (`+3.59 s`).

---

## 4. Push-Button HIL Bench Smoke (`scripts/bench-hil-smoke.py`)

Standardized bare-metal verification harness covering cold-`eth0`, 60 Hz CarPlay drag (`drag_60fps`), frame/flight-recorder telemetry (`glrec_stat`), UDP HID (`udp_send`), and wire profiling (`ab_wire_prof`):

```bash
# 1. Offline parser/harness self-tests (zero hardware required)
python3 scripts/bench-hil-smoke.py --selftest
./scripts/test-hil-harness.sh

# 2. Cross-compile ARMv7 bench probes via Docker
make -C tools/bench-probes docker-armhf OUT_DIR="$PWD/dist/bench-probes"

# 3. Run live HIL smoke (or --profile full | cprxd) over UART2
python3 scripts/bench-hil-smoke.py \
  --uart /dev/cu.usbserial-XXXX \
  --serve-probes-dir "$PWD/dist/bench-probes" \
  --host-ip <HOST_LAN_IP> \
  --cmu-ip <CMU_CIDR> \
  --profile smoke \
  --require-cold-eth0 \
  --out-dir ./dist/hil-smoke
```

Use `--dry-run` to render the gate script without opening UART, and repeatable `--expect-sha /path=sha256` to assert exact deployed binary hashes.

---

## 5. Safety & KISS Contributor Rules

- **Zero-Brick First:** Default `imx6q-mazda-cmu.dts` keeps `ecspi1`, `gpmi`, `usdhc3`, and `ocotp` disabled; opt-in `mzd-boot` unlocks **only** `/dev/mmcblk0boot1` behind the 3-layer `block.c` hard-RO guard (`AGENTS.md`).
- **0 ms FMVSS 111 Reverse:** Backup camera preemption always wins over every UI, projection, and sleep state.
- **Delete Before Adding (KISS):** Remove superseded legacy paths in the same PR, keep modules cohesive, and log failed silicon experiments in [`docs/experiments.md`](experiments.md) so dead ends are never repeated.
- **Strict Clean-Room Licensing:** GNU `GPL-3.0-or-later`; never commit proprietary firmware blobs, unlicensed third-party code, personal paths, or private LAN IPs/hostnames. CarPlay receiver work lives cleanly in [`aeharding/cprxd`](https://github.com/aeharding/cprxd) behind [`docs/carplay-receiver-abi.md`](carplay-receiver-abi.md).
