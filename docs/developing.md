# Developer & Bench Guide

Everything you need to build, test on your laptop, cross-compile `greenlightd` for ARMv7, pack onto [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit), and run the HIL bench smoke suite.

> **Looking for Layer-1 kernel, DTS, `mzd-boot`, `mzdd` HAL, or `mzd-persist` build instructions?** Those moved cleanly to **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)**. Wireless CarPlay receiver build & ABI docs live in **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)**.

---

## 1. 5-Minute Laptop Loop (No Hardware, No Docker)

Requires Rust (edition 2024; on Homebrew macOS put `/opt/homebrew/opt/rustup/bin` on `PATH`).

```bash
# Unit & integration tests + zero-warning Clippy
cargo test --locked --workspace
cargo clippy --locked --workspace --all-targets -- -D warnings

# Boot live 60 fps Kodo Obsidian inside mzd-kit's virtual CMU simulator (macOS & Linux)
cargo build --locked -p greenlight-daemon --bin greenlightd
mzd-vm run --gui -- ./target/debug/greenlightd --cmu

# Mandatory 9/9 pure-Guest static safety, GLSL ES 1.00, DRM & privacy gate
./scripts/check-safety-invariants.sh --strict

# Optional: headless /run/mzd/* protocol smoke test against mzd-vm or mzdd
cargo run --locked -p greenlight-daemon --bin greenlightd -- --mzd-smoke /tmp/mzd-vm-run
```

---

## 2. ARMv7 Cross-Compile & `mzd-pack` Guest Packaging (`~2 s`)

```bash
# Type-check & cross-compile ARMv7 greenlightd (via Docker builder image)
docker run --rm -v "$PWD:/work:ro" -v greenlight-cargo-reg:/usr/local/cargo/registry \
  -v greenlight-cargo-git:/usr/local/cargo/git -w /work greenlight-rust-armhf:latest \
  cargo clippy --locked --target armv7-unknown-linux-gnueabihf --workspace --all-targets -- -D warnings

cargo build --locked --release --target armv7-unknown-linux-gnueabihf \
  -p greenlight-daemon --bin greenlightd
```

Validate the binary & manifest and pack a Live-USB or Split-TOOB bundle using `mzd-check` and `mzd-pack` from [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit):

```bash
mzd-check elf target/armv7-unknown-linux-gnueabihf/release/greenlightd --max-glibc 2.34
mzd-check manifest mzd-guest.toml
mzd-pack pack --guest mzd-guest.toml --lock mzd-kit.lock --out dist/live-usb
```

All Layer-1 board payloads (Linux 7.3.7 `zImage`, DTS, sysroot, `mzdd`, `mzd-cam`, `mzd-vpu`, `mzd-persist`, `mzd-boot`) are assembled and locked by [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) and pinned via [`mzd-kit.lock`](../mzd-kit.lock).

---

## 3. Push-Button HIL Bench Smoke (`scripts/bench-hil-smoke.py`)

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

## 4. Safety & KISS Contributor Rules

- **Strict Layer-2 Isolation:** Zero direct `/dev/spidev*`, `/sys/class/gpio*`, `/dev/ttymxc*`, `/dev/mem`, `/dev/mtd*`, `mmcblk0boot1`, or hardcoded `/dev/dri/card0` calls inside this repo — all Mazda Gen-1 silicon access belongs in [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit).
- **0 ms FMVSS 111 Reverse:** Backup camera preemption always wins over every UI, projection, and sleep state (backed by `mzdd`'s crash-only Layer-1 DRM failover).
- **Zero Cold-Boot `Instant` Panics:** Never write `Instant::now() - Duration` in production Rust code (`CLOCK_MONOTONIC < Duration` panics on `< 60 s` cold boots; use `Option<Instant>` or `checked_sub()`, enforced by `scripts/check-safety-invariants.sh --strict`).
- **Delete Before Adding (KISS):** Remove superseded legacy paths in the same PR, keep draw coordinates and touch `HitRect`s unified in `crates/greenlight-kodo/src/layout.rs`, and log failed silicon experiments in [`docs/experiments.md`](experiments.md) so dead ends are never repeated.
- **Strict Clean-Room Licensing:** GNU `GPL-3.0-or-later`; never commit proprietary firmware blobs, unlicensed third-party code, personal paths, or private LAN IPs/hostnames. CarPlay receiver work lives cleanly in [`aeharding/cprxd`](https://github.com/aeharding/cprxd).
