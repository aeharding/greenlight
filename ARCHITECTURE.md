# Greenlight OS Architecture

Greenlight OS is a pure-Rust **Layer-2 automotive infotainment Guest** running on **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** (`PROTOCOL_V1`) for 2014+ Mazda Connect Gen-1 CMUs (`800×480 @ 60 Hz`, i.MX6Q / Vivante GC2000). For subsystem details, see [`docs/architecture.md`](docs/architecture.md).

```text
┌─────────────────────────────────────────────────────────────────────────┐
│  greenlightd (Layer-2 Guest — Sole DRM Master while active, 800x480@60) │
│  Kodo GLES2 UI (Vivante GC2000) │ Maps │ USB Audio │ Continuity / State │
└──────────────────▲──────────────────────────────────▲───────────────────┘
                   │ /run/mzd/* (L1-bound PROTOCOL_V1)│ /run/cprxd/* (cprxd IPC_V1)
                   │  • state.shm (64 B seqlock)      │  • control.sock (NDJSON v1)
                   │  • input.sock (16 B SEQPACKET)   │  • hid.sock (DGRAM ASCII)
                   │  • hal.sock (C-ABI + TLV)        │
                   │  • camera.sock (RG16 DMABUF)     │
                   │  • video.sock (NV12 DMABUF)      │
                   │  • camera.shm (RO RGB565 SHM)    │
┌──────────────────┴───────────────────────┐  ┌───────┴───────────────────┐
│  aeharding/mzd-kit (Layer-1 OS & HAL)    │  │  aeharding/cprxd (Sidecar)│
│  Linux 7.3.7 · mzdd · mzd-cam · mzd-vpu  │  │  Pluggable wireless       │
│  mzd-persist · mzd-boot · drm_failover   │  │  CarPlay receiver daemon  │
└──────────────────────────────────────────┘  └───────────────────────────┘
```

## 1. Strict 3-Repo Boundary

| Repository | Responsibility |
|---|---|
| **[`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit)** | Layer-1 OS & hardware platform: Mainline Linux 7.3.7 + zero-brick DTS, `mzd-boot` chainloader, `mzdd` (VIP SPI, `DO_WDI` watchdog, LVDS touch/backlight, GPIO43 Reverse, TAU/Bose audio, BlueZ D-Bus, crash-only `drm_failover`), `mzd-cam` (ADV7182/IPU2 `RG16` DMABUF), `mzd-vpu` (CODA960 `NV12` DMABUF), `mzd-persist` (Live-USB & `mmcblk0boot1` A/B persistence), and `mzd-pack`/`mzd-check`. |
| **[`aeharding/cprxd`](https://github.com/aeharding/cprxd)** | Optional clean-room wireless CarPlay receiver sidecar streaming H.264 into `mzd-vpu` and Continuity/HID events to the Guest. Zero proprietary blobs are vendored in `greenlight`. |
| **`aeharding/greenlight`** *(this repo)* | Pure Layer-2 Guest: locked **60.0 fps** Vivante GC2000 GLES2 UI (`greenlight-kodo` on `mzd-display::GlDisplay`), CarPlay Continuity & ModeArbitrator (`greenlight-carplay`), offline vector maps (`greenlight-maps`), native USB FLAC/MP3/WAV playback (`greenlight-media`), and flight recorder (`greenlight-recorder`), tested live on macOS & Linux via `mzd-vm`. Zero direct hardware paths (enforced by `scripts/check-safety-invariants.sh --strict`). |

**Design Principle Boundary:** Per [`mzd-kit`'s Design Principles](https://github.com/aeharding/mzd-kit/blob/main/docs/NORTH_STAR.md#design-principles), Layer 1 absorbs Mazda hardware quirks below `/run/mzd/*`, reports normalized observations without encoding UX taste, leaves standard Linux subsystems (DRM, ALSA, system clock) plain Linux, and keeps baseline car safety on by default (explicit opt-out). Greenlight owns Guest policy and presentation—explicitly opting into `GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI` on live display surfaces (`DrmKms` and `mzd-vm` `SimShm`, while keeping `caps = 0` safe-by-default when headless), rendering both Reverse camera and native Kodo USB OS prompts (`EvtUsbBundleReady`) with zero DRM interference, gating UI controls on verified capabilities, and testing strictly against the normalized API (`mzd-vm`).

## 2. Key Layer-2 Subsystems

| Subsystem | Architecture |
|---|---|
| **Kodo GLES2 60.0 FPS UI** (`greenlight-kodo`) | Pure-Rust GLSL ES 1.00 renderer on Vivante GC2000 (`etnaviv`) via `mzd-display::GlDisplay` with offline-baked Inter MSDF typography, unified ISO 15008 tokens (`tokens.rs`), single-source layout/touch `HitRect`s (`layout.rs`), zero-alloc 60 Hz spring engine (`state/`), Macro Right Crescent Volume HUD v2 (`v^0.68` perceptual taper), and unit-tested GC2000 pass & blended-pixel hard gates. |
| **0 ms FMVSS 111 Reverse & Native USB Popup** | On live display surfaces (`DrmKms` and `mzd-vm` `SimShm`), `greenlightd` declares `GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI` in `CmdGuestReady` (explicit zero-interference opt-out from `mzdd` Reverse DRM takeover and hosted `mzd-boot usb-prompt`), polls `/run/mzd/state.shm` (`< 50 ns` atomic seqlock), preempts every UI/projection/sleep state at `0 ms` on Reverse, renders zero-copy `RG16` DMABUFs from `/run/mzd/camera.sock` or read-only `/run/mzd/camera.shm`, and renders a parked-only single-screen Kodo USB popup (`Cancel` · `Try` · `Install`) on `EvtUsbBundleReady` that hands `Install` and installed `Settings → System → Boot Options…` (`HalCommand::EnterBootMenu`) straight off to standalone `mzd-boot` (zero double-confirm; Live-USB Try mode exposes `Return to Mazda Connect`). Headless runs (`--mzd-smoke` / no display) send `caps = 0` so safe-by-default cooperative DRM yield (`EvtYieldDrmMaster` / `CmdDrmYielded` / `CmdClaimDrmMaster`) stays active. |
| **Hot-Screen Wireless CarPlay** (`greenlight-carplay`) | Non-blocking client to `cprxd`-bound `/run/cprxd/control.sock` (`NightModeSync`, `CallTimerTracker`, TBT HUD, `AltAudioState`, `RadioPriority` -> `SetRadioCoex`, pairing commands) + `/run/cprxd/hid.sock` Unix `SOCK_DGRAM` HID (`50→60 Hz` multi-touch + coalesced rotary) paired with zero-copy `NV12` DMABUFs from L1-bound `/run/mzd/video.sock` (`< 16 ms` Home/Reverse ↔ CarPlay switching). Android Auto was archived at `v1.0.2`. |
| **Offline Maps & USB Audio** | `greenlight-maps` renders `.glmap` vector cartography in a single `RibbonBatcher` + `MsdfTextBatcher` draw call with `openat(O_NOFOLLOW)` pack loading; `greenlight-media` decodes native USB FLAC/MP3/WAV into ALSA without third-party audio bloat. |
| **Guest Preferences & Flight Recorder** | `guest_storage.rs` writes atomic JSON (`O_NOFOLLOW` + `fsync`) inside `$MZD_GUEST_DIR` and triggers `HalCommand::SyncGuestStorage` so `mzd-persist` commits safely within Mazda's `250 ms` ACC-OFF quiesce window. `greenlight-recorder` emits `.glrec` telemetry. |

## 3. Repository & Workspace Map

| Area | Paths | Role |
|---|---|---|
| **UI & Compositor** | `crates/greenlight-kodo`, `crates/greenlight-compositor` | 60 fps Vivante GC2000 GLES2 Kodo Obsidian UI + fallback CPU DRM compositor |
| **CarPlay & Media** | `crates/greenlight-carplay`, `crates/greenlight-media`, `crates/greenlight-maps` | CarPlay Continuity/ModeArbitrator/ButtonRouter, native USB audio, offline `.glmap` maps |
| **Guest Daemon** | `crates/greenlight-daemon` | `greenlightd` (`/run/mzd/*` client, `mzd-display` host, DMABUF video/camera client, `BOOT_STAGE` profiler, `$MZD_GUEST_DIR` store) + `glctl` |
| **Telemetry & Sync** | `crates/greenlight-recorder`, `crates/greenlight-sync` | `.glrec` flight recorder and Guest storage/Wi-Fi/OTA helpers |
| **Packaging & Tools** | `mzd-guest.toml`, `mzd-kit.lock`, `assets/carplay-oem/`, `tools/{kodo-atlas-baker,bench-probes}`, `scripts/` | `mzd-pack` manifests & OEM CarPlay icons, offline MSDF/icon bakers, HIL smoke & Guest safety gate |

## 4. Technical Documentation

- **Layer-2 Guest Guides:** [`docs/architecture.md`](docs/architecture.md) · [`docs/developing.md`](docs/developing.md) · [`docs/quickstart.md`](docs/quickstart.md) · [`docs/carplay-continuity.md`](docs/carplay-continuity.md) · [`docs/offline-maps.md`](docs/offline-maps.md) · [`docs/usb-media.md`](docs/usb-media.md) · [`docs/experiments.md`](docs/experiments.md)
- **Layer-1 Platform & SDK:** [`aeharding.github.io/mzd-kit`](https://aeharding.github.io/mzd-kit/) · [`aeharding/mzd-kit`](https://github.com/aeharding/mzd-kit) · crates.io: [`mzd-protocol`](https://crates.io/crates/mzd-protocol), [`mzd-dmabuf-egl`](https://crates.io/crates/mzd-dmabuf-egl)
- **Wireless CarPlay Receiver:** [`aeharding/cprxd`](https://github.com/aeharding/cprxd)
