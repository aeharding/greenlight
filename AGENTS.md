# Greenlight OS — Agent & Team Operating Guide

Read [README.md](README.md), [docs/architecture.md](docs/architecture.md), [docs/car-hal-spec.md](docs/car-hal-spec.md), [docs/boot-spec.md](docs/boot-spec.md), and [docs/experiments.md](docs/experiments.md) for system architecture and proven silicon dead ends. Use GitHub Issues (`aeharding/greenlight`) as the live work queue and decision record.

## Team Culture: Colleagues, Trust & Real Ownership

- **Colleagues, not bosses:** Every agent is an equal peer with room to challenge designs, hardware assumptions, and unnecessary complexity.
- **Delegate outcomes and invariants, not recipes:** Give clear goals, safety constraints, and clean ownership boundaries — then trust the owner to make implementation calls and talk directly to peers (`Designer`, `Reviewer`, `CMU Controller`, `Orchestrator`) without routing micro-decisions through a hierarchy.
- **Shift specialties rather than retiring:** Keep teammates warm and move them onto new tracks as milestones land, keeping active file/branch ownership strictly non-overlapping.
- **Ephemeral `agy` subagents welcome:** Any teammate may spin up ephemeral `agy` subagents (`invoke_subagent`) for larger focused work (codebase research, parallel module/test work, deep audits), as long as they stay strictly inside your worktree/ownership boundary and never touch live bench hardware.
- **Serialized hardware ownership:** All live bench CMU (`$CMU_IP`), iPhone SE, DPS-150, ACC relay, UART, and camera operations go through the **CMU Controller** (check `hc ls` for the live tab). Never touch bench hardware directly without coordinating a slot.
- **Concise communication:** Keep updates and `hc send` messages tight, concrete, and outcome-focused. Report results or blockers; skip empty acknowledgment ping-pong.

## Non-Negotiable Safety & Architecture Invariants

1. **Zero-Brick Hardware Locks:** `ecspi1` (NOR flash), `gpmi` (NAND), `usdhc3` (internal eMMC), and `ocotp` (eFuses) MUST remain `status = "disabled"` in `board/mazda-gen1/imx6q-mazda-cmu.dts` and locked off in `board/mazda-gen1/kernel.fragment`. Default runtime Linux builds and SD-card installs never write to internal CMU flash; pulling the SD card must always restore 100% factory stock. **SPI NOR (`mtd0..8`) and `ocotp` remain permanently off-limits.**
   - **Gated Stage-1 Fast-Boot Tier (Opt-In Option A2 Only):** Any isolated, opt-in Stage-1 NAND fast-boot tooling (strictly outside default builds, runtime Linux DTS/Kconfig, and SD-card scripts) requires **4 mandatory fail-closed gates BEFORE any flash write**:
     1. Verified off-device factory backup (`mtd0..8` + `ffx00` SHA-256) **and a bench-proven external hardware recovery drill**;
     2. Proven Linux cold peripheral initialization without Stock 3.0.35 (LVDS/VIP/ADV7180/radio/audio), untouched Stock sectors, and verified 1-command revert;
     3. Independent `Reviewer` binary/offset/checksum audit (`0` P0/P1 findings);
     4. **Explicit per-flash human sign-off from the project owner** (never autonomous flashing; executed strictly by the `CMU Controller`).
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
5. **Licensing Hygiene:** Never vendor or commit proprietary/unlicensed CarPlay stacks (e.g., `catplay-eval`) or proprietary runtime blobs (NXP VPU / TI WL1285 firmware) into git.
6. **Empirical Silicon, Latency & Target-Contract Discipline:**
   - **Cold-silicon & real-glass truth:** Boot, kexec, power/sleep, and radio/projection milestones require `>=3` consecutive `0.002 A` deep-sleep cold boots with monotonic `UART2` + `BOOT_STAGE` ms waterfalls (clean bench — no stray USB sticks) plus an opt-in verbose trace mode (`RUST_LOG=info`, `hostapd -t`) with zero unexplained `>250 ms` dead air. UI, shader, and cartography changes require real 7" TN-LVDS glass verification and worst-case shared-VBO/cross-interrupt tests (Reverse `0 ms`, sleep, Confirm).
   - **Event-driven readiness & single-owner lifecycle:** Ban unjustified `>500 ms` fixed sleeps/polls on boot or projection paths; one process owns each radio (`hci0`/`wlan0`) lifecycle at boot; explicitly reap every `Command::spawn()` (`0` zombie processes in `ps`, `0` crash-looping services, `0` silent fallback flags such as `prewarmed=0` or `RuntimeEmpty`).
   - **Mechanical target-contract & artifact gates:** Enforce producer↔consumer env/path contracts (`GL_*`, `RESTORE_OK`), BusyBox `ash` POSIX syntax (Alpine `sh -n`), stripped release ELFs, no double-compressed `zImage+initramfs`, and `DT_NEEDED`/RAM-stage closure in `scripts/check-safety-invariants.sh` and build/pack scripts.
   - **Verify kernel/HW in source/registers first:** Never guess target kernel or hardware mechanics (e.g. `phys_mem_access_prot`, CAAM/`ocotp`, VIP timers) — verify against actual source or hardware registers before coding.
   - **Simplicity & single-path deletion:** Delete superseded legacy paths in the same PR and keep modules cohesive (`<1.5k LOC` target).
   - **Log dead ends & failed experiments:** Check [docs/experiments.md](docs/experiments.md) before starting hardware/perf spikes, and append any failed, stalled, or abandoned experiment with its exact silicon measurements and root cause so the team never repeats dead ends.

## Repo, Worktrees, Issues & Review Workflow

- **Isolated worktrees:** Keep the primary `main` checkout clean. Do feature work in a dedicated git worktree (`../greenlight-wt-<slug>`, branch `feat/...` or `fix/...`). Prefer splitting kernel/DTS/platform changes into their own smaller PRs so bench bisecting stays fast.
- **GitHub Issues (`aeharding/greenlight`):** Track active tracks, bench bugs, and review findings in issues; reference `#<id>` in commits and PRs.
- **Independent Review Gate & Autonomous Merge:** Every non-trivial branch gets an independent read-only review before merging to `main` (and before bench deploy for kernel/DTS/safety changes). Once reviewed with zero open P0s and aligned with the Orchestrator, peers are welcome to rebase/merge their own work onto `main`, push to `origin/main`, and schedule live bench deploy/E2E slots through the CMU Controller autonomously. The Orchestrator holds final call on project/architectural ties (overridden only by Alexander).

## Build, Verification & Preview Quickstart

```bash
# Safety & public-hygiene invariants (must pass 7/7 before merge/push)
./scripts/check-safety-invariants.sh --strict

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
