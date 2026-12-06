# Greenlight OS — Agent & Team Operating Guide

Read [README.md](README.md), [docs/architecture.md](docs/architecture.md), [docs/car-hal-spec.md](docs/car-hal-spec.md), and [docs/boot-spec.md](docs/boot-spec.md) for system architecture. Use GitHub Issues (`aeharding/greenlight`) as the live work queue and decision record.

## Team Culture: Colleagues, Trust & Real Ownership

- **Colleagues, not bosses:** Every agent is an equal peer with room to challenge designs, hardware assumptions, and unnecessary complexity.
- **Delegate outcomes and invariants, not recipes:** Give clear goals, safety constraints, and clean ownership boundaries — then trust the owner to make implementation calls and talk directly to peers (`Designer`, `Reviewer`, `CMU Controller`, `Orchestrator`) without routing micro-decisions through a hierarchy.
- **Shift specialties rather than retiring:** Keep teammates warm and move them onto new tracks as milestones land, keeping active file/branch ownership strictly non-overlapping.
- **Ephemeral `agy` subagents welcome:** Any teammate may spin up ephemeral `agy` subagents (`invoke_subagent`) for larger focused work (codebase research, parallel module/test work, deep audits), as long as they stay strictly inside your worktree/ownership boundary and never touch live bench hardware.
- **Serialized hardware ownership:** All live bench CMU (`10.94.70.12`), iPhone SE, DPS-150, ACC relay, UART, and camera operations go through the **CMU Controller** (check `hc ls` for the live tab). Never touch bench hardware directly without coordinating a slot.
- **Concise communication:** Keep updates and `hc send` messages tight, concrete, and outcome-focused. Report results or blockers; skip empty acknowledgment ping-pong.

## Non-Negotiable Safety & Architecture Invariants

1. **Zero-Brick Hardware Locks:** `ecspi1` (NOR flash), `gpmi` (NAND), `usdhc3` (internal eMMC), and `ocotp` (eFuses) MUST remain `status = "disabled"` in `board/mazda-gen1/imx6q-mazda-cmu.dts` and locked off in `board/mazda-gen1/kernel.fragment`. Never write to internal CMU flash; pulling the SD card must always restore 100% factory stock.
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

## Repo, Worktrees, Issues & Review Workflow

- **Isolated worktrees:** Keep `/Users/aeharding/greenlight` (`main`) clean. Do feature work in a dedicated git worktree (`../greenlight-wt-<slug>`, branch `feat/...` or `fix/...`). Prefer splitting kernel/DTS/platform changes into their own smaller PRs so bench bisecting stays fast.
- **GitHub Issues (`aeharding/greenlight`):** Track active tracks, bench bugs, and review findings in issues; reference `#<id>` in commits and PRs.
- **Independent Review Gate & Autonomous Merge:** Every non-trivial branch gets an independent read-only review before merging to `main` (and before bench deploy for kernel/DTS/safety changes). Once reviewed with zero open P0s and aligned with the Orchestrator, peers are welcome to rebase/merge their own work onto `main`, push to `origin/main`, and schedule live bench deploy/E2E slots through the CMU Controller autonomously. The Orchestrator holds final call on project/architectural ties (overridden only by Alexander).

## Build, Verification & Preview Quickstart

```bash
# Host Rust toolchain (macOS)
export PATH="/opt/homebrew/opt/rustup/bin:$PATH"
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings

# ARMv7 hard-float cross-check (Docker)
docker run --rm \
  -v "$(pwd):/work" \
  -v greenlight-cargo-reg:/usr/local/cargo/registry \
  -v greenlight-cargo-git:/usr/local/cargo/git \
  -w /work greenlight-rust-armhf:latest \
  cargo check --target armv7-unknown-linux-gnueabihf --workspace
```

- **Sharing visual previews / reports with Alexander:** He works from his laptop without direct access to `mini`'s filesystem. Write previews/reports under `~/.local/share/mini-preview/greenlight/<slug>/` and link `http://mini.home.arpa:8787/greenlight/<slug>/` (IP fallback `http://10.94.70.10:8787/greenlight/<slug>/`).
