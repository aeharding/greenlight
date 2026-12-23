# Greenlight OS — Agent & Team Operating Guide

Read [README.md](README.md), [ARCHITECTURE.md](ARCHITECTURE.md), [docs/architecture.md](docs/architecture.md), [docs/developing.md](docs/developing.md), and [docs/experiments.md](docs/experiments.md) for system architecture and proven silicon dead ends. Layer-1 Mazda Gen-1 hardware/boot/HAL/persistence specs and Zero-Brick flash locks live in `aeharding/mzd-kit`; the Wireless CarPlay receiver ABI lives in `aeharding/cprxd`. Use GitHub Issues (`aeharding/greenlight`) as the live work queue and decision record.

## Team Culture: Colleagues, Trust & Real Ownership

- **Colleagues, not bosses:** Every agent is an equal peer with room to challenge designs, hardware assumptions, and unnecessary complexity.
- **Delegate outcomes and invariants, not recipes:** Give clear goals, safety constraints, and clean ownership boundaries — then trust the owner to make implementation calls and talk directly to peers (`Designer`, `Reviewer`, `CMU Controller`, `Orchestrator`) without routing micro-decisions through a hierarchy.
- **Shift specialties rather than retiring:** Keep teammates warm and move them onto new tracks as milestones land, keeping active file/branch ownership strictly non-overlapping.
- **Ephemeral subagents welcome:** Any teammate may spin up ephemeral subagents (`invoke_subagent`) for larger focused work (codebase research, parallel module/test work, deep audits), as long as they stay strictly inside their worktree/ownership boundary and never touch live bench hardware.
- **Serialized hardware ownership:** All live bench CMU (`$CMU_IP`), iPhone, power supply, ACC relay, UART, and camera operations go through the **CMU Controller**. Never touch bench hardware directly without coordinating a slot.
- **Concise communication:** Keep updates and peer messages tight, concrete, and outcome-focused. Report results or blockers; skip empty acknowledgment ping-pong.

## Non-Negotiable Safety & Engineering Invariants

1. **Fail Loudly (`fail loud compile time >>>> fail loud runtime >>>> swallowing`):**
   - Prefer **compile-time** enforcement first (typed state machines and enums such as `CarPlayFocus` and `LazyTakeScreenPhase`, `#[must_use]` on fallible HAL/IPC send helpers and command/effect return types, compile-time `include_bytes!` asset checks) so illegal states and dropped commands are unrepresentable at compile time.
   - Prefer **loud runtime failure** second and **silent swallowing NEVER**:
     - **Zero Silent `let _ =` on HAL / IPC / User Commands:** Never hide failures on `/run/mzd/hal.sock`, `/run/cprxd/{control,hid}.sock`, `/run/mzd/{video,camera}.sock`, `GuestStorage` mutations, or user-triggered actions behind silent `.ok()`, silent `return;`, or `let _ =`.
     - **Track & Surface Every Non-OK `HalAck`:** Dispatch state-changing and user-initiated HAL commands with `want_ack: true` tracked by command ID/name, loudly log every non-OK `HalAck` (`id`, command kind, `AckStatus`, `detail`), and surface concise Kodo status feedback for user-facing failures.
     - **Rate-Limit Hot-Path Diagnostics:** High-frequency paths (`hid.sock`, `vpu-stream.sock`, `video.sock`/`camera.sock`, 60 Hz IPC/frame loops) must emit bounded, rate-limited `gl_warn!` diagnostics (with suppressed-error counters) so failures remain visible without flooding logs.
2. **Engineering Guardrails & Soft Limits (Never Code-Golf Around a Soft Limit):**
   - **Never code-golf around a soft limit** (such as a self-imposed CI binary size cap like `MAX_BINARY_BYTES`, a line-count budget, or a heuristic guardrail). Never distort idiomatic, maintainable code (hand-rolling boilerplate deserializers, stripping diagnostics, or obfuscating logic) just to squeeze under a soft threshold.
   - When legitimate functionality approaches or exceeds a soft limit: inspect what grew, verify zero unintended bloat or performance/boot-time regression, justify the delta clearly, and raise the soft limit cleanly. Only hard physical, flash-partition, protocol, or ABI boundaries are rigid ceilings.
3. **Strict Layer-1 / Layer-2 Boundary (`aeharding/mzd-kit` `PROTOCOL_V1`):**
   - Zero-Brick flash locks (`ecspi1`/`gpmi`/`ocotp`/`usdhc3` hard-RO), Renesas VIP SPI heartbeats, ADV7182/IPU2 capture, ALSA/TAU audio routing, BlueZ D-Bus, and `mzd-boot` live strictly in `aeharding/mzd-kit`.
   - Greenlight is a pure Layer-2 Guest talking exclusively to `/run/mzd/*` (`mzd-protocol`, `mzd-dmabuf-egl`, `mzd-display`) and `/run/cprxd/*` (`cprxd` `IPC_V1`). Never duplicate Mazda hardware decoding, bus filtering, or bootloader confirm flows in Guest crates.
4. **FMVSS 111 Unconditional Reverse (`0 ms`):**
   - Rearview backup camera preemption always wins over every UI, overlay, modal, and projection layer (`0 ms` snap, zero animation delay).
   - Never default live Reverse buffers/textures to synthetic or demo imagery (default pure black; keep demo fixtures explicitly opt-in for offline previews/tests).
   - Inhibit sleep/powerdown requests while hardware Reverse is engaged, never let brightness controls blank the backlight to `0` during Reverse, and never allow remote/CarPlay mode requests to cancel or borrow hardware Reverse (`reverse_engaged` is strictly hardware-owned).
   - Never let non-vehicle inputs (e.g. Commander knob rotation) overwrite vehicle steering-angle trajectory guides during Reverse.
   - Never interrupt active Reverse or a moving vehicle (`speed > 0` / unparked) with USB/lifecycle modals.
5. **Embedded Real-Time & Vivante GC2000 Discipline (`60.0 fps`):**
   - Strict GLSL ES 1.00: zero `fwidth()` / `OES_standard_derivatives`, never pass potentially negative values to `pow(x, y)` (use `x * x`), and never pass `edge0 >= edge1` to `smoothstep(edge0, edge1, x)` (§8.3 UB — use `1.0 - smoothstep(lo, hi, x)`).
   - Bind zero-copy CODA960 DMABUF frames via `GL_TEXTURE_EXTERNAL_OES` + `samplerExternalOES` (never `GL_TEXTURE_2D` / `sampler2D`).
   - Zero heap allocations in hot 60 Hz frame/input loops (`step`, `handle_input`, `render`, text batching).
   - Keep `fullscreen_passes <= 1`, `fullscreen_blended_passes == 0`, freeze settled CarPlay bokeh at `0` Kawase passes during Home/native scrolling, throttle/skip offscreen mist FBO resolves during active scroll, and gate `warm_next_deferred()` strictly to calm idle frames.
   - Never hardcode `/dev/dri/card0`: always use `mzd-display::GlDisplay` (`$MZD_DRM_DEVICE` / connector probe across `/dev/dri/card0..card7`).
   - Bound all IPC/file/parser reads explicitly on the 1 GiB CMU (no unbounded `read_line()`/`fs::read()`; reject symlinks via `O_NOFOLLOW` on runtime writes; reject non-finite `NaN`/`Inf` floats before wire serialization).
   - **TN-LVDS Backlit Min-Contrast & ISO 15008 Floor:** Keep primary/secondary readable copy at `>= 22 px` (`FONT_MICRO`) with at least `>= 0.62` night / `>= 0.72` day alpha/luminance and zero `valley_dim` double-dimming.
6. **Licensing Hygiene:** Never vendor or commit proprietary/unlicensed CarPlay stacks or proprietary runtime blobs (NXP VPU / TI WL1285 firmware) into git.
7. **Greenfield Dependencies & Single-Path Deletion:**
   - Choose modern, minimal, actively maintained crates and protocols, and **delete superseded legacy paths and dead modules with prejudice** in the same PR.
   - Desktop preview/simulator tooling targets modern native platforms only: **Linux Wayland-only (zero X11 / XWayland deps or backends)**, native macOS (Cocoa), and native Windows (Win32).
   - Never duplicate Layer-1/SDK plumbing already published by `aeharding/mzd-kit` (`mzd-protocol`, `mzd-dmabuf-egl`, `mzd-display`) or `aeharding/cprxd`.
   - Keep modules cohesive (`<1.5k LOC` target) and verify every safety interlock against live Layer-1 `mzd-protocol` fields (`StateSnapshot` / `EvtVehicle` / `EvtLifecycle`) — never gate on unemitted mock-only events.
8. **Empirical Silicon & Log Discipline:**
   - UI, shader, input, and CarPlay continuity changes require real 7" TN-LVDS glass verification and deterministic regression tests covering cross-interrupts (Reverse `0 ms`, sleep, Confirm, multi-detent Commander spins, `mzd-vm` loopback).
   - Log failed experiments and silicon dead ends in [docs/experiments.md](docs/experiments.md) with exact measurements and root causes so the team never repeats them.

## Layer-1 / Layer-2 Design Principles

Greenlight is a Layer-2 Guest running on `aeharding/mzd-kit` and follows its shared architecture principles (`aeharding/mzd-kit` `docs/NORTH_STAR.md`):

- **Consume normalized observations; own Guest policy:** `mzd-kit` absorbs Mazda hardware quirks below `/run/mzd/*` and reports normalized facts (with validity and freshness); Greenlight owns UI presentation, source arbitration, and user-facing policy.
- **Opt in / override explicitly, never by omission:** `mzd-kit` keeps baseline car safety on by default (cooperative Reverse takeover, hosted USB boot prompt, clean power-down, backlight floors); on live display surfaces (`DrmKms` and `mzd-vm` `SimShm`), Greenlight explicitly opts in via `GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI` to draw its own 0 ms Kodo Reverse camera view from `camera.sock` / `camera.shm` and its own native Kodo USB popup from `EvtUsbBundleReady`, while headless runs (`--mzd-smoke`) send `caps = 0` so safe-by-default failover remains active.
- **Use plain Linux where Linux already works:** Talk to `/run/mzd/*` only for Mazda hardware interfaces; use plain Linux directly for DRM/GBM/GLES2 (`mzd-display`), ALSA, and system time.
- **Test strictly against the normalized API:** Guest tests run against `mzd-vm` and the normalized `/run/mzd/*` contract (hardware-level trace tests live in `mzd-kit`).
- **Be explicit about what's proven & document sharp edges:** Render only verified capabilities (`CapabilitySupport::Verified` / `EvtHello` masks) by default, and record car/silicon footguns in [docs/experiments.md](docs/experiments.md).

## Repo, Worktrees, Issues & Review Workflow

- **Isolated worktrees:** Keep the primary `main` checkout clean. Do feature work in a dedicated git worktree (`../greenlight-wt-<slug>`, branch `feat/...` or `fix/...`).
- **GitHub Issues (`aeharding/greenlight`):** Track active tracks, bench bugs, and review findings in issues; reference `#<id>` in commits and PRs.
- **Independent Review Gate & Autonomous Merge:** Every non-trivial branch gets an independent read-only review (`0` P0/P1 findings) before merging to `main`. Once reviewed and aligned with the Orchestrator, fast-forward push onto `main` and clean up the temporary worktree.

## Build, Verification & Preview Quickstart

```bash
# 1. Guest safety & public-hygiene invariants (9/9 strict) + HIL script harness (6/6)
./scripts/check-safety-invariants.sh --strict
./scripts/test-hil-harness.sh

# 2. Host Rust toolchain (macOS / Linux)
cargo fmt --all -- --check
cargo clippy --locked --workspace --all-features --all-targets -- -D warnings
cargo test --locked --workspace --all-features

# 3. Live mzd-vm + real cprxd --sim 3-process loopback integration suite (fail-closed)
MZD_REQUIRE_REAL_3PROC_TEST=1 \
  MZD_VM_BIN=../mzd-kit/target/debug/mzd-vm \
  CPRXD_SIM_BIN=../cprxd/target/debug/cprxd \
  cargo test --locked -p greenlight-daemon --test mzd_v1_loopback

# 4. Bullseye Linux (glibc 2.31) ARMv7 hard-float release & mzd-check 4/4 verification (Docker)
docker run --rm --cpus=2 \
  -v "$(pwd):/work:ro" \
  -w /work mirror.gcr.io/library/rust:1-bullseye \
  bash -euo pipefail -c '
    apt-get update -qq && apt-get install -y -qq --no-install-recommends gcc-arm-linux-gnueabihf libc6-dev-armhf-cross
    rustup toolchain install 1.100.1 --profile minimal --component clippy --target armv7-unknown-linux-gnueabihf
    rustup default 1.100.1
    export CARGO_TARGET_DIR=/tmp/t CARGO_TARGET_ARMV7_UNKNOWN_LINUX_GNUEABIHF_LINKER=arm-linux-gnueabihf-gcc RUSTFLAGS="-C target-cpu=cortex-a9"
    cargo clippy --locked --target armv7-unknown-linux-gnueabihf --workspace --all-features --all-targets -- -D warnings
    cargo build --locked --release --target armv7-unknown-linux-gnueabihf -p greenlight-daemon --bin greenlightd
  '
```

- **ARMv7 binary contract:** Release `greenlightd` must stay `ELF32 ARMv7-A` (`VFPv3-D16`), `max_glibc <= 2.34`, `0 libatomic`, `0 __atomic_*_8`, `0 X11`, and pass `mzd-check manifest` / `mzd-check elf --max-glibc 2.34` / `mzd-check package`.
- **Sharing visual previews / reports:** Write previews/reports under `~/.local/share/mini-preview/<slug>/` and share via the preview HTTP URL rather than raw `file://` links when reviewing remotely.
