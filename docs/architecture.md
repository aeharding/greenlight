# Greenlight OS Architecture (Layer-2 Guest)

> For the 1-page diagram & crate map, see root [`ARCHITECTURE.md`](../ARCHITECTURE.md).
> For Layer-1 hardware drivers, Renesas VIP SPI, zero-brick kernel/DTS, `mzd-boot`, `mzdd`, `mzd-cam`, `mzd-vpu`, and `mzd-persist`, see **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)**.
> For the pluggable wireless CarPlay receiver ABI & daemon, see **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)**.

---

## 1. Pure Layer-2 Guest Isolation

Greenlight OS enforces a strict **Layer-1 / Layer-2 repository & ABI boundary** verified on every commit by `scripts/check-safety-invariants.sh --strict`:

- **Layer 1 ([`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)):** Owns all Mazda Connect Gen-1 silicon and OEM buses (Renesas VIP SPI, `DO_WDI` watchdog, GPIO43 Reverse, LVDS UART1 touch/backlight, UART5 RDS, ADV7182/IPU2 60p VDIC camera capture, CODA960 H.264 decode, TI WL1285Q Wi-Fi/BT, Apple MFi 2.0C, TAU/Bose audio routing, crash-safe persistence, and zero-brick boot).
- **Layer 2 (`aeharding/greenlight`):** Hardware-agnostic pure-Rust infotainment Guest connecting strictly as a client to L1-bound `/run/mzd/*` (`mzd-protocol`, pinned by [`mzd-kit.lock`](../mzd-kit.lock)), `cprxd`-bound `/run/cprxd/{control,hid}.sock`, standard Linux DRM/KMS + GBM/EGL (`$MZD_DRM_DEVICE`), and ALSA. Guests never bind sockets or write files inside `/run/mzd/` (`mzdd` owns `/run/mzd/healthy` and `mzd-cam` owns `/run/mzd/camera.shm`). Every crate builds and passes its full unit/simulation test suite on macOS and Linux with zero hardware access.

---

## 2. Runtime IPC Surface (`greenlightd`)

| Endpoint | Direction | Wire Format | Purpose |
|---|---|---|---|
| `/run/mzd/state.shm` | `mzdd` → Guest (RO) | 64 B `MZDS` atomic seqlock (`< 50 ns`) | Zero-syscall 60 Hz Reverse, ACC, brightness, scrim, volume & CAN snapshot |
| `/run/mzd/input.sock` | `mzdd` → Guest (L1-bound) | 16 B binary `SOCK_SEQPACKET` (`< 5 µs`) | LVDS multi-touch, Commander dial & non-volume Mazda buttons (L1-owned volume/mute arrive purely via `EvtVolumeUi`) |
| `/run/mzd/hal.sock` | Bidirectional (L1-bound) | Binary C-ABI + 4 B-aligned TLV | `CmdGuestReady(CAP_REVERSE_RENDER)`, `EvtVolumeUi`, `EvtYieldDrmMaster`/`CmdDrmYielded`/`CmdClaimDrmMaster`, `SetNightTrimStep`, `SetRadioCoex`, RDS, HUD, BT & quiesce |
| `/run/mzd/camera.sock` | `mzd-cam` → Guest (L1-bound) | `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF | Zero-copy `'RG16'` (`800×480` 60p VDIC / 30i weave) rear camera frames |
| `/run/mzd/camera.shm` | `mzd-cam` → Guest (RO) | 1.38 MiB 2-slot ping-pong RGB565 SHM | Read-only fallback rear camera ring owned by `mzd-cam` |
| `/run/mzd/video.sock` | `mzd-vpu` → Guest (L1-bound) | `SOCK_SEQPACKET` + `SCM_RIGHTS` DMABUF | Zero-copy CODA960 `'NV12'`/`'YU12'` CarPlay video frames |
| `/run/cprxd/control.sock` | `cprxd` ↔ Guest (`cprxd`-bound) | Unix `SOCK_STREAM` NDJSON (`v1`) | Wireless CarPlay Continuity modes, `RadioPriority`, pairing control, route guidance & calls |
| `/run/cprxd/hid.sock` | Guest → `cprxd` (`cprxd`-bound) | Unix `SOCK_DGRAM` ASCII (`<= 128 B`) | Low-latency multi-touch (`T`/`MT`), Commander knob (`K`) & keyframe (`M`) bridge |
| `$MZD_GUEST_DIR` | Guest local | Atomic JSON (`O_NOFOLLOW` + `fsync`) | Crash-safe Guest UI preferences synced inside `mzd-kit`'s 250 ms ACC-OFF window |

---

## 3. Safety-Critical Backup Camera Pipeline (FMVSS 111)

Federal Motor Vehicle Safety Standard **FMVSS 111** (49 CFR § 571.111) mandates rear visibility within **2.0 seconds** of shifting into Reverse.

1. **0 ms Unconditional Preemption:** `greenlightd` reads `MzdFlags::REVERSE` from `/run/mzd/state.shm` on every frame/tick and unconditionally overrides Kodo UI, CarPlay, Confirmation/Lifecycle overlays, and Night Auto Screen-Off while locking out CarPlay touch/HID forwarding.
2. **Zero-Copy Hardware Import:** `mzd-cam` exports `800×480` `RG16` (`RGB565`) CMA buffers over `/run/mzd/camera.sock` (`REGISTER_BUFFERS_V2`), imported directly into an isolated GC2000 `GL_TEXTURE_2D` `EGLImage` inside `greenlight-kodo` (with zero-allocation ping-pong RGB565 SHM fallback if needed).
3. **Explicit Opt-Out vs Safe-by-Default Failover (`mzd-kit#29`):** Before any Guest sends `CmdGuestReady` (or whenever a Guest sends `caps = 0`, such as headless `--mzd-smoke` sessions), `mzdd` keeps safe-by-default cooperative DRM Reverse & USB boot-prompt failover active (`EvtYieldDrmMaster` → `CmdDrmYielded` → `CmdClaimDrmMaster`). On live display surfaces (`DrmKms` on Mazda hardware and `SimShm` inside `mzd-vm`), `greenlightd` explicitly opts out with `CmdGuestReady { caps: GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI }` for true zero DRM interference while owning 60 fps optical Reverse rendering over `/run/mzd/camera.sock` / `/run/mzd/camera.shm` and native Kodo USB OS prompts over `EvtUsbBundleReady`.

---

## 4. Wireless CarPlay Continuity & `< 16 ms` Hot-Screen Switching

Greenlight OS keeps a strict clean-room receiver boundary — **no proprietary or unlicensed CarPlay stack is vendored into this repository**. Any compatible receiver (such as [`aeharding/cprxd`](https://github.com/aeharding/cprxd)) attaches over local IPC:

- **Continuity & Mode Arbitration (`crates/greenlight-carplay`):** Non-blocking NDJSON Unix IPC (`docs/carplay-continuity.md`) for session state, `NightModeSync`, `CallTimerTracker`, turn-by-turn HUD guidance, `AltAudioState` / nav gain, and non-screen mode domains (`mainAudio`, `turnByTurn`, `phoneCall`, `speech`).
- **Low-Latency Input (`crates/greenlight-daemon/src/carplay_hid.rs`):** Forwards multi-touch and coalesced rotary/media HID reports strictly when `!reverse && screen == Screen::CarPlay && !sleeping`.
- **Zero-Copy Video (`mzd-dmabuf-egl` + `crates/greenlight-daemon/src/kodo_host.rs`):** Imports CODA960 `NV12`/`YU12` DMABUFs via `SCM_RIGHTS` on `/run/mzd/video.sock` straight into GC2000 `GL_TEXTURE_EXTERNAL_OES` `EGLImage` (with `< 1 µs` right-edge luma sampling for automatic Daylight Pearl / Night Smoked adaptation).
- **Instant `< 16 ms` Home / Reverse ↔ CarPlay Hot-Screen:** `greenlightd` keeps AirPlay Screen TCP live in background while local HID gates route input to Greenlight. Settled Home reuses a frozen 1-shot Kawase bokeh cache and skips redundant background CarPlay DMABUF rebinds without adding resume latency.
- **Android Auto Status:** Android Auto support was **archived at `v1.0.2`**; active development focuses exclusively on Wireless CarPlay and native Greenlight OS features.

---

## 5. Kodo GLES2 60.0 FPS Compositor (`crates/greenlight-kodo`)

- **Vivante GC2000 GLSL ES 1.00 Budget:** Strictly single-pass (`fullscreen_passes <= 1`, `fullscreen_blended_passes == 0`, `active_ui_planes <= 1`, zero `fwidth`/`dFdx`, zero hot-loop heap allocations, triple-buffered per-flush VBO ring with zero intra-frame BO aliasing).
- **Single Source of Truth:**
  - `tokens.rs`: ISO 15008 typography scale (`>= 22 px` floor), Kodo Obsidian color palette, stroke weights, and anchor constants.
  - `layout.rs`: Unified `HitRect` + anchor geometry shared by `renderer/*` draw calls, `state/step.rs` spring targets, and `state/touch.rs` hit-testing, with unit tests guaranteeing every interactive visual anchor lands strictly inside its `HitRect`.
- **Real-Car Ergonomics:** Macro Right Crescent Volume HUD v2 (`20 px` arc, `56 px` stream icon, strictly monotonic `v^0.68` perceptual audio taper with exact inverse touch drag, flat Daylight Pearl on bright video vs Night OLED cushion on native dark screens, Quiescent Slate Mute).
- **Bose & Non-Bose Audio Parity:** `greenlightd` consumes `mzdd`'s semantic, L1-deglitched `EvtVolumeUi` (`display_stream`, `latched_stream`, `music_muted`, `user_initiated`, `event_origin`); volume/mute hardware inputs are handled strictly in Layer 1, preserving Music-only mute across active Nav/Phone latches and suppressing boot/stream-switch HUD flashes.
