# Greenlight OS — Agent & Team Operating Guide

Read [README.md](README.md), [ARCHITECTURE.md](ARCHITECTURE.md), [docs/architecture.md](docs/architecture.md), [docs/developing.md](docs/developing.md), and [docs/experiments.md](docs/experiments.md) for system architecture and proven silicon dead ends. Layer-1 Mazda Gen-1 hardware/boot/HAL/persistence specs live in `aeharding/mzd-kit`; CarPlay receiver ABI lives in `aeharding/cprxd`. Use GitHub Issues (`aeharding/greenlight`) as the live work queue and decision record.

## Team Culture: Colleagues, Trust & Real Ownership

- **Colleagues, not bosses:** Every agent is an equal peer with room to challenge designs, hardware assumptions, and unnecessary complexity.
- **Delegate outcomes and invariants, not recipes:** Give clear goals, safety constraints, and clean ownership boundaries — then trust the owner to make implementation calls and talk directly to peers (`Designer`, `Reviewer`, `CMU Controller`, `Orchestrator`) without routing micro-decisions through a hierarchy.
- **Shift specialties rather than retiring:** Keep teammates warm and move them onto new tracks as milestones land, keeping active file/branch ownership strictly non-overlapping.
- **Ephemeral `agy` subagents welcome:** Any teammate may spin up ephemeral `agy` subagents (`invoke_subagent`) for larger focused work (codebase research, parallel module/test work, deep audits), as long as they stay strictly inside your worktree/ownership boundary and never touch live bench hardware.
- **Serialized hardware ownership:** All live bench CMU (`$CMU_IP`), iPhone SE, DPS-150, ACC relay, UART, and camera operations go through the **CMU Controller** (check `hc ls` for the live tab). Never touch bench hardware directly without coordinating a slot.
- **Concise communication:** Keep updates and `hc send` messages tight, concrete, and outcome-focused. Report results or blockers; skip empty acknowledgment ping-pong.

## Non-Negotiable Safety & Architecture Invariants

1. **Zero-Brick Hardware Locks:** `ecspi1` (NOR flash), `gpmi` (NAND), `usdhc3` (internal eMMC), and `ocotp` (eFuses) MUST remain `status = "disabled"` in the default SD-only `board/mazda-gen1/imx6q-mazda-cmu.dts` and locked off in `board/mazda-gen1/kernel.fragment`. Default runtime Linux builds and SD-card installs never write to internal CMU flash; pulling the SD card must always restore 100% factory stock. **SPI NOR (`ecspi1` / `mtd0..8`), raw GPMI NAND (`gpmi`), and eFuses (`ocotp`) remain permanently off-limits across ALL builds and tiers.**
   - **Gated Stage-1 Fast-Boot Tier (Opt-In Option A2 / Phase 2B Only):** Any isolated, opt-in Stage-1 NAND fast-boot tooling (strictly outside default SD-only builds and SD-card scripts) requires **4 mandatory fail-closed gates BEFORE any flash write**:
     1. Verified off-device factory backup (`mtd0..8` + `ffx00` SHA-256) **and a bench-proven external hardware recovery drill**;
     2. Proven Linux cold peripheral initialization without Stock 3.0.35 (LVDS/VIP/ADV7180/radio/audio), untouched Stock sectors, and verified 1-command revert;
     3. Independent `Reviewer` binary/offset/checksum audit (`0` P0/P1 findings);
     4. **Explicit per-flash human sign-off from the project owner** (never autonomous flashing; executed strictly by the `CMU Controller`).
   - **Opt-In Phase 2B Fast-Boot eMMC `boot1` Persistence Exception (`--fastboot-emmc-boot1` ONLY, Issue #52):** Strictly opt-in Zero-SD Split-TOOB Fast-Boot builds (`board/mazda-gen1/imx6q-mazda-cmu-fastboot.dts` + `board/mazda-gen1/kernel-fastboot.fragment`, NEVER enabled in default SD-only builds) may enable internal eMMC (`&usdhc3`) **exclusively** with DT property `mazda,boot1-only-rw` AND the 3-layer kernel-enforced hard-RO guard (`board/mazda-gen1/patches/0010-mmc-block-mazda-boot1-only-rw.patch`, gated on `mazda,cmu-gen1` + `mazda,boot1-only-rw`):
     1. **Un-bypassable partition RO:** `mmcblk0` user area (`p1`/`p2`), `mmcblk0boot0`, and GP partitions are locked hard-RO via `md->read_only = 1` + `set_disk_ro(disk, 1)`, rejecting sysfs `force_ro` clears (`-EROFS`), `BLKROSET` RW clears (`-EROFS`), and `O_RDWR` opens (`-EROFS`);
     2. **Zero RPMB & zero raw MMC/EXT_CSD ioctls:** `mmc_blk_alloc_rpmb_part()` is skipped (zero `/dev/mmcblk0rpmb`), `MMC_IOC_CMD` / `MMC_IOC_MULTI_CMD` and `ro_lock_until_next_power_on` (`EXT_CSD[173]` `BOOT_WP`) fail closed with `-EPERM`, and `mmc_blk_shutdown()` restores `EXT_CSD[179]` `PARTITION_ACCESS = 0` before `kexec-stock`;
     3. **Request-layer defense-in-depth:** write/discard/secure-erase/write-zeroes ops on any `md->read_only` partition are rejected in both `mmc_blk_mq_issue_rq()` and `mmc_blk_rw_rq_prep()`, exposing **only** `/dev/mmcblk0boot1` (dynamic `>= 512 KiB`, verified 100% unused `0x00` on factory silicon) writable.
     - Permanent locks (`ecspi1`, `gpmi`, `ocotp`, all 13 Zero-Brick Kconfig locks) stay disabled identically in both profiles, enforced by `./scripts/check-safety-invariants.sh --strict` (SD-only) and `--strict --fastboot-emmc-boot1` (Phase 2B Fast-Boot).
2. **FMVSS 111 Unconditional Reverse (`0 ms`):**
   - Rearview backup camera preemption always wins over every UI, compositor, and projection layer.
   - Never default live Reverse buffers/textures to synthetic or demo imagery (default black; keep demo fixtures explicitly opt-in for offline previews/tests).
   - Inhibit sleep/powerdown requests while hardware Reverse is engaged, never let brightness controls blank the backlight to `0` during Reverse, and never allow remote/CarPlay mode requests to cancel or borrow hardware Reverse (`reverse_engaged` is strictly hardware-owned).
   - Never let non-vehicle inputs (e.g. Commander knob rotation) overwrite vehicle steering-angle trajectory guides during Reverse.
   - Re-check hardware Reverse right before destructive handoffs (e.g. `SYS_init_module`) — never rely on a check made seconds earlier before payload hashing.
3. **Strict 2-Layer Car HAL Boundary:** Board-specific registers, VIP SPI, I2C, and UART glue stay inside `crates/greenlight-hal-<board>`. Everything above talks to `greenlight-hal` v1 and standard Linux subsystems, and must build and test cleanly on macOS/Linux via `greenlight-hal-sim`.
4. **Embedded Real-Time & Vivante GC2000 Discipline:**
   - Strict GLSL ES 1.00: zero `fwidth()` / `OES_standard_derivatives`, never pass potentially negative values to `pow(x, y)` (use `x * x`), and never pass `edge0 >= edge1` to `smoothstep(edge0, edge1, x)` (§8.3 UB — use `1.0 - smoothstep(lo, hi, x)`).
   - Bind zero-copy CODA960 DMABUF frames via `GL_TEXTURE_EXTERNAL_OES` + `samplerExternalOES` (never `GL_TEXTURE_2D` / `sampler2D`).
   - Zero heap allocations in hot frame/input loops (`step`, `handle_input`, `render`, text batching).
   - Pin/own state across async kernel/DRM callbacks (never pass stack pointers into `drmModePageFlip` or let raw EGL handles outlive their display).
   - Never hardcode `/dev/dri/card0`: on i.MX6Q with `etnaviv` enabled, `etnaviv` probes first (`card0` + `renderD128`, 0 connectors) and `imx-drm` claims `card1`. Always scan `/dev/dri/card0..card7` for the KMS-capable node (`count_connectors > 0`, preferring connected LVDS).
   - Bound all IPC/file/parser reads explicitly on the 1 GiB CMU (no unbounded `read_line()`/`fs::read()`; verify frame checksums before draining parser buffers; reject non-finite `NaN`/`Inf` floats before wire serialization).
   - Gate unverified/provisional OEM VIP SPI or CAN IDs behind an explicit opt-in/sim flag until verified against stock NAND or live bench hardware, and never apply polite audio ducking to a shared master DAC stage carrying foreground Call/Nav prompts.
   - **TN-LVDS Backlit Min-Contrast Floor:** Inhibited/disabled rows and secondary badges on the 7" TN-LVDS panel must hold at least `>= 0.62` night / `>= 0.72` day alpha/luminance, with zero `valley_dim` double-dimming.
5. **Licensing Hygiene:** Never vendor or commit proprietary/unlicensed CarPlay stacks (e.g., `catplay-eval`) or proprietary runtime blobs (NXP VPU / TI WL1285 firmware) into git.
6. **Greenfield Dependencies & Protocols Only — Delete Legacy With Prejudice:**
   - Greenlight OS is a greenfield project — choose modern, minimal, actively maintained crates and protocols, and **delete legacy compatibility shims with prejudice** unless physically mandated by the Mazda Connect Gen-1 hardware or `mzd-kit` `PROTOCOL_V1`.
   - Desktop preview/simulator tooling targets modern native platforms only: **Linux Wayland-only (zero X11 / XWayland deps or backends)**, native macOS (Cocoa), and native Windows (Win32).
   - Never duplicate Layer-1/SDK plumbing already published by `aeharding/mzd-kit` (`mzd-protocol`, `mzd-dmabuf-egl`) or `aeharding/cprxd`.
7. **Empirical Silicon, Latency & Target-Contract Discipline:**
   - **Cold-silicon & real-glass truth:** Boot, kexec, power/sleep, and radio/projection milestones require `>=3` consecutive `0.002 A` deep-sleep cold boots with monotonic `UART2` + `BOOT_STAGE` ms waterfalls (clean bench — no stray USB sticks) plus an opt-in verbose trace mode (`RUST_LOG=info`, `hostapd -t`) with zero unexplained `>250 ms` dead air. UI, shader, and cartography changes require real 7" TN-LVDS glass verification and worst-case shared-VBO/cross-interrupt tests (Reverse `0 ms`, sleep, Confirm).
   - **Event-driven readiness & single-owner lifecycle:** Ban unjustified `>500 ms` fixed sleeps/polls on boot or projection paths; one process owns each radio (`hci0`/`wlan0`) lifecycle at boot; explicitly reap every `Command::spawn()` (`0` zombie processes in `ps`, `0` crash-looping services, `0` silent fallback flags such as `prewarmed=0` or `RuntimeEmpty`).
   - **Mechanical target-contract & artifact gates:** Enforce producer↔consumer env/path contracts (`GL_*`, `RESTORE_OK`), BusyBox `ash` POSIX syntax (Alpine `sh -n`), stripped release ELFs, no double-compressed `zImage+initramfs`, and `DT_NEEDED`/RAM-stage closure in `scripts/check-safety-invariants.sh` and build/pack scripts.
   - **Verify kernel/HW in source/registers first:** Never guess target kernel or hardware mechanics (e.g. `phys_mem_access_prot`, CAAM/`ocotp`, VIP timers) — verify against actual source or hardware registers before coding.
   - **20-Second Renesas VIP Watchdog Budget:** Any pre-daemon or PID-1 operation running `> 10 s` (e.g. Stock 3.0.35 PID-1 `Uninstall` or `UsbUpdate` NAND flashing) MUST feed a live Renesas VIP SPI heartbeat (`0x0030`, `4 MHz MODE_3`, GPIO 42 IRQ) exclusively via `/dev/spidev1.0` (`ecspi2` — **never** `spidev0.0`/`ecspi1` SPI-NOR or `mtd`) alongside `DO_WDI` (`gpio84`/`gpio87`), proven live on silicon.
   - **Hardware-Truth Interlocks:** Every safety interlock or gated UI check MUST cite a live emitter in `crates/greenlight-hal-mazda-gen1/src/vip.rs` — never gate on unemitted/mock-only HAL events (e.g. PRNDL `GearChanged`/`ParkingBrakeChanged` on Mazda Gen-1), and keep `ign_run` (`0x00e2`) separate from `acc_on` so ACC-ON driveways and 6MT cars are never falsely locked out.
   - **Simplicity & single-path deletion:** Delete superseded legacy paths in the same PR and keep modules cohesive (`<1.5k LOC` target).
   - **Log dead ends & failed experiments:** Check [docs/experiments.md](docs/experiments.md) before starting hardware/perf spikes, and append any failed, stalled, or abandoned experiment with its exact silicon measurements and root cause so the team never repeats dead ends.

## Layer-1 / Layer-2 Design Principles

Greenlight is a Layer-2 Guest running on `aeharding/mzd-kit` and follows its shared architecture principles (`aeharding/mzd-kit` `docs/NORTH_STAR.md`):

- **Consume normalized observations; own Guest policy:** `mzd-kit` absorbs Mazda hardware quirks below `/run/mzd/*` and reports normalized facts (with validity and freshness); Greenlight owns UI presentation, source arbitration, and user-facing policy — never duplicate Mazda hardware filtering or bus decoding in Guest crates.
- **Opt in / override explicitly, never by omission:** `mzd-kit` keeps baseline car safety on by default (cooperative Reverse takeover, hosted USB OS boot prompt, clean power-down, backlight floors); on live display surfaces (`DrmKms` and `mzd-vm` `SimShm`), Greenlight explicitly opts in via `GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI` to draw its own 0 ms Kodo Reverse camera view from `camera.sock` / `camera.shm` and its own native Kodo USB OS modal from `EvtUsbBundleReady`, while headless runs (`--mzd-smoke`) send `caps = 0` so safe-by-default failover remains active.
- **Use plain Linux where Linux already works:** Talk to `/run/mzd/*` only for Mazda hardware interfaces; use plain Linux directly for DRM/GBM/GLES2 (`$MZD_DRM_DEVICE`), ALSA, and system time.
- **Test strictly against the normalized API:** Guest tests run against `mzd-vm` and the normalized `/run/mzd/*` contract (hardware-level trace tests live in `mzd-kit`).
- **Be explicit about what's proven & document sharp edges:** Render only verified capabilities (`CapabilitySupport::Verified` / `EvtHello` masks) by default, and record car/silicon footguns and dead ends in [docs/experiments.md](docs/experiments.md).

## Bench & Field Regression Gates

Every candidate Drive build MUST clear all three gates on the bench CMU before cutting a field USB:

1. **Clean Zero-Vault / Zero-SD Bench Smoke Gate:** Boot the exact Drive image with no pre-seeded Stage-1 vault and no SD persistence (`GL_DATA` empty/absent) to prove fresh-car first-time bring-up (KMS, VIP, Wi-Fi AP, BlueZ, CarPlay invite, backup camera, and audio) works cleanly without relying on bench-cached state.
2. **Live `bluetoothctl` Agent Registration + ALSA Unity PCM Assertion:** After `greenlightd` finishes hydrating settings on the bench CMU, assert live `bluetoothctl` reports `Agent registered` (`NoInputNoOutput`) AND `amixer -c 0 sget PCM` remains at unity `127` (`0 dB`, unmuted) for the external Mazda TAU/Bose amplifier — never letting stealth-mute or startup hydration drop PCM gain.
3. **Unwrapped Diagnostic Logs From Drive #1:** Diagnostic builds (`GREENLIGHT_DRIVE_DIAG` / verbose field drives) must configure service log rotation and collector copy caps large enough to keep `T=0` boot through shutdown unwrapped across the full drive (no truncated startup/first-connect diagnostics).

## Repo, Worktrees, Issues & Review Workflow

- **Isolated worktrees:** Keep the primary `main` checkout clean. Do feature work in a dedicated git worktree (`../greenlight-wt-<slug>`, branch `feat/...` or `fix/...`). Prefer splitting kernel/DTS/platform changes into their own smaller PRs so bench bisecting stays fast.
- **GitHub Issues (`aeharding/greenlight`):** Track active tracks, bench bugs, and review findings in issues; reference `#<id>` in commits and PRs. Open a dedicated **Live Silicon Acceptance** issue on Day 1 of every hardware milestone (cold-boot, glass, interlock, and escape-hatch receipts) before feature tracks merge.
- **Independent Review Gate & Autonomous Merge:** Every non-trivial branch gets an independent read-only review before merging to `main` (and before bench deploy for kernel/DTS/safety changes). Once reviewed with zero open P0s and aligned with the Orchestrator, peers are welcome to rebase/merge their own work onto `main`, push to `origin/main`, and schedule live bench deploy/E2E slots through the CMU Controller autonomously. The Orchestrator holds final call on project/architectural ties (overridden only by Alexander).

## Build, Verification & Preview Quickstart

```bash
# Safety & public-hygiene invariants (must pass 11/11 on BOTH profiles before merge/push)
./scripts/check-safety-invariants.sh --strict
./scripts/check-safety-invariants.sh --strict --fastboot-emmc-boot1

# Host Rust toolchain (macOS)
export PATH="/opt/homebrew/opt/rustup/bin:$PATH"
cargo test --locked --workspace
cargo clippy --locked --workspace --all-targets -- -D warnings

# ARMv7 hard-float & static musl chainloader cross-checks (Docker)
docker run --rm \
  -v "$(pwd):/work" \
  -v greenlight-cargo-reg:/usr/local/cargo/registry \
  -v greenlight-cargo-git:/usr/local/cargo/git \
  -w /work greenlight-rust-armhf:latest \
  cargo check --locked --target armv7-unknown-linux-gnueabihf --workspace

docker run --rm \
  -v "$(pwd):/work" \
  -v greenlight-cargo-reg:/usr/local/cargo/registry \
  -v greenlight-cargo-git:/usr/local/cargo/git \
  -w /work greenlight-rust-armhf:latest \
  cargo check --locked --target armv7-unknown-linux-musleabihf -p greenlight-boot
```

- **Sharing visual previews / reports:** Write previews/reports under `~/.local/share/mini-preview/greenlight/<slug>/` (or `$GREENLIGHT_PREVIEW_DIR/<slug>/`) and share via your local preview server URL (`http://<PREVIEW_HOST>:8787/greenlight/<slug>/`) rather than raw `file://` links when reviewing remotely.
