# Wireless Android Auto (`crates/greenlight-aa`) & Pluggable Projection Switching

> **Milestone M6 Foundation — GitHub Issue #15**  
> Clean-room pure-Rust Layer-2 implementation of the Wireless Android Auto Protocol (AAP) and multi-provider CarPlay ↔ Android Auto switcher, strictly isolated above `greenlight-hal` v1.

---

## 1. Design Philosophy & Layer-2 Boundaries

`crates/greenlight-aa` enforces Greenlight OS's two-layer HAL split ([`docs/architecture.md`](architecture.md)):

- **100% Clean-Room Pure Rust (MIT / Apache-2.0):** Zero vendored OEM binaries, zero GPL/LGPL stacks, and zero heavyweight build-time codegen (`prost`, `protoc`, `openssl-sys`, `tokio`). Only depends on `greenlight-hal`, `serde`, `serde_json`, and Linux-only `libc` for socket options (`TCP_QUICKACK` / `SO_RCVBUF`).
- **Sans-I/O Protocol Core:** Both `WppBootstrapSession` (Bluetooth RFCOMM) and `AaSession<C, V, A>` (TCP `:5277` AAP) operate purely on byte slices (`feed_*` / `take_tx_bytes`), making the entire stack deterministic, fuzzable, and directly testable on macOS and Linux hosts without kernel sockets or a live phone.
- **Pluggable Cryptography & Media Sinks:** In-band AAP TLS runs behind the `AapCipher` trait, H.264 video runs behind `VideoSink` (with a built-in `VpuPipeVideoSink` matching `greenlight-vpu`), and PCM audio runs behind `AudioSink`.

### Module Map

| Module | Responsibility |
|---|---|
| `proto` | Bounds-checked, allocation-minimal Protobuf wire encoder/decoder (`ProtoWriter`, `ProtoReader`, ZigZag `sint32`, varint & 29-bit field-tag guards) |
| `wpp` | Bluetooth RFCOMM Wi-Fi Projection Bootstrap (SDP UUID `4de17a00-52cb-11e6-bdf4-0800200c9a66`, AP credentials, BT A2DP-block / HFP-keepalive directives) |
| `frame` | AAP multiplexed framing (`FIRST`/`LAST`/`CONTROL`/`ENCRYPTED`), 16 KiB fragmentation, bounded 1 MiB per-channel `AapDeframer`, pluggable `AapCipher` |
| `tcp_tuning` | Mazda Gen-1 TCP `:5277` tuning (`TCP_NODELAY`, 256 KiB `SO_RCVBUF`, Linux one-shot `TCP_QUICKACK` flush) + pre-TLS wall-clock sanity gate |
| `channels` | Control channel (`0x0001..0x0013`), Mazda Gen-1 `800×480@60` + Coolwalk DPI `ServiceDiscoveryResponse`, audio focus arbitration, vehicle sensors, ADD HUD nav cluster |
| `video` | AAP video channel (`0x0000`, `0x0001`, `0x8000..0x8008`), Annex-B SPS/PPS/IDR parser, `VpuPipeVideoSink` (`[u32_le len][Annex-B NAL]`), SPS/PPS cache & re-injection |
| `input` | Mazda Commander rotary/D-pad/SWC → Android `KEYCODE_*` / `REL_SCAN_ROTARY_WHEEL` + Gearhead `"Fling fix"` 10-slot touch tracker & stuck-input cleanup |
| `session` | Sans-I/O `AaSession<C, V, A>` implementing both `greenlight_hal::ProjectionProvider` and `ManagedProjectionProvider` |
| `switcher` | `ProjectionSwitcher` orchestrating concurrent warm CarPlay + Android Auto sessions with `< 50 ms` plane/audio swaps and `0 ms` FMVSS 111 Reverse override |

---

## 2. Wireless Bootstrap & Radio Coexistence

```
[Android Phone]                                          [Greenlight OS CMU]
      │                                                           │
      │◄── BT SDP Advert: 4de17a00-52cb-11e6-bdf4-0800200c9a66 ───│
      │                                                           │
      │══════════════ BT RFCOMM Connect ═════════════════════════►│  WppBootstrapSession::on_rfcomm_connected()
      │                                                           │   ├─► Block inbound BT A2DP/AVDTP
      │                                                           │   └─► Keep BT HFP (eSCO) alive for calls!
      │◄── WifiStartRequest (192.168.100.1 : 5277) ───────────────│
      │─── WifiVersionRequest / WifiInfoRequest ─────────────────►│
      │◄── WifiVersionResponse / WifiInfoResponse ────────────────│  security_mode = 8 (WPA2_PERSONAL)
      │    (SSID, WPA2 key, uppercase BSSID, AP type = 0 STATIC)  │
      │─── WifiConnectStatus (0 = OK) ───────────────────────────►│
      │                                                           │
      │══════════════ 5 GHz Wi-Fi Assoc + TCP :5277 ═════════════►│  configure_aap_tcp_stream() + wall-clock gate
      │◄── AAP VersionRequest (1.7) ──────────────────────────────│
      │─── AAP VersionResponse ──────────────────────────────────►│
      │◄──► In-Band AAP TLS Handshake (CTRL_SSL_HANDSHAKE) ◄─────►│  AapCipher (OpenSSL BIO_s_mem / rustls)
      │◄── CTRL_AUTH_COMPLETE (0) ────────────────────────────────│
      │─── CTRL_SERVICE_DISCOVERY_REQUEST ───────────────────────►│
      │◄── CTRL_SERVICE_DISCOVERY_RESPONSE (Mazda 800×480@60) ────│
      │◄──► Open Channels 1..8 + Start H.264 / Audio / Input ◄───►│
```

### Mazda Gen-1 Radio & Transport Invariants

1. **BT A2DP vs. HFP Coexistence:** Unlike Wireless CarPlay (which carries telephony over AirPlay/Wi-Fi), Wireless Android Auto routes phone calls over **Bluetooth HFP (eSCO)**. On RFCOMM connect, `WppBootstrapSession` emits `WppAction::ConfigureBtCoex { block_a2dp_avdtp: true, keep_hfp_alive: true }` to prevent Android from hijacking media audio via A2DP while keeping HFP active for voice calls.
2. **WL1285Q TCP `:5277` Low-Latency Tuning (`tcp_tuning`):**
   - `TCP_NODELAY = 1` (disables Nagle on input reports and `MediaAck` credits).
   - `SO_RCVBUF = 256 KiB` (absorbs 60 fps H.264 IDR bursts over 5 GHz Wi-Fi).
   - **One-shot `TCP_QUICKACK` flush** (`setsockopt(1)` immediately followed by `setsockopt(0)` after positive `recv()`) prevents 40 ms delayed-ACK stalls without triggering Wi-Fi ACK storms on TI WL1285Q.
3. **Pre-TLS Wall-Clock Gate (`is_tls_clock_valid` / `check_system_clock_for_tls`):** Mazda Gen-1 CMUs without a cached RTC/GPS fix can boot near `1970-01-01`, causing Android to immediately drop the AAP TLS handshake due to certificate validity checks. `AaSession::on_tcp_connected()` rejects timestamps prior to `2020-01-01` before transmitting `CTRL_VERSION_REQUEST`.

---

## 3. AAP Wire Framing & Mazda Gen-1 Channel Map

### Multiplexed Frame Header (`frame.rs`)

```
 Byte 0       Byte 1       Bytes 2..3        [Bytes 4..7 if FIRST && !LAST]   Payload
┌───────────┬────────────┬─────────────────┬────────────────────────────────┬─────────┐
│ channel_id│   flags    │  frame_len (BE) │        total_len (BE)          │ payload │
└───────────┴────────────┴─────────────────┴────────────────────────────────┴─────────┘
```

- `FLAG_FIRST = 0x01`, `FLAG_LAST = 0x02` (`0x03` = complete single-frame message).
- `FLAG_CONTROL = 0x04` (channel-0 control / channel-open control frames).
- `FLAG_ENCRYPTED = 0x08` (payload encrypted via `AapCipher` once TLS completes).
- Outgoing messages exceeding `MAX_FRAME_PAYLOAD` (`16 384` bytes) are automatically segmented into `FIRST` → middle → `LAST` frames.
- `AapDeframer` maintains independent per-`(channel, is_control)` reassembly buffers capped at `1 MiB` (`MAX_MESSAGE_BYTES`), `10` concurrent partials (`MAX_CONCURRENT_PARTIALS`), `2 MiB` aggregate partial RAM (`MAX_TOTAL_PARTIAL_BYTES`), and `128 KiB` `rx_buf` (`MAX_RX_BUF_BYTES`), enforcing pre-TLS (channel `0` plaintext `<= 64 KiB` only) and post-TLS encryption directly before buffering.

### Channel Allocation (`channels.rs`)

| Channel | Role | Key Parameters |
|---|---|---|
| `0` (`CH_CONTROL`) | Version, TLS handshake, Auth, Service Discovery, Audio Focus, Nav Focus, Ping/Pong, ByeBye | AAP `1.7` |
| `1` (`CH_INPUT`) | Touchscreen + Mazda Commander rotary/D-pad/SWC | Physical `800×480`, `MAZDA_SUPPORTED_KEYCODES` |
| `2` (`CH_SENSOR`) | Night mode, driving status, parking brake, gear, speed | Driven directly by `greenlight_hal::VehicleEvent` |
| `3` (`CH_VIDEO`) | H.264 Annex-B video sink | `800×480 @ 60 fps`, `154×85 mm`, `PAR = 10000`, `decoder_additional_depth = 3`, Coolwalk DPI (`160` / `120` / `110`) |
| `4` (`CH_AUDIO_MEDIA`) | Music / media audio sink | 48 kHz, 16-bit stereo PCM |
| `5` (`CH_AUDIO_GUIDANCE`) | Turn-by-turn navigation voice prompts | 16 kHz, 16-bit mono PCM (ducks media) |
| `6` (`CH_AUDIO_SYSTEM`) | Google Assistant / alerts | 16 kHz, 16-bit mono PCM |
| `7` (`CH_MIC_INPUT`) | Voice recognition microphone source | 16 kHz, 16-bit mono PCM |
| `8` (`CH_NAV_STATUS`) | Instrument cluster / Active Driving Display (HUD) | Translated to `greenlight_hal::HudCommand` (`HudManeuver`) |

### Coolwalk Display Density Presets (`DisplayDensity`)

- `Stock160` (`160 dpi`): Stock Mazda 7" scaling.
- `CoolwalkSidebar120` (`120 dpi`, default in `HeadUnitProfile::mazda_gen1()`): Unlocks Android Auto Coolwalk split-screen sidebar on `800×480`.
- `CoolwalkCompact110` (`110 dpi`): Higher information density while keeping touch coordinates in native physical `800×480` pixels.

---

## 4. Zero-Copy H.264 Video & Audio Focus Contract

### CODA960 `video_ipc` Integration (`video.rs`)

`greenlight-vpu` (`tools/greenlight-vpu/greenlight_vpu.cpp`) decodes H.264 Annex-B bitstreams in hardware on the i.MX6 Chips&Media **CODA960 VPU** and passes zero-copy YUV420 DMA-BUFs to the compositor over `/run/greenlight/video.sock` (`SOCK_SEQPACKET` + `SCM_RIGHTS`).

`VpuPipeVideoSink<W: Write>` implements `VideoSink` and writes the exact stdin wire format expected by `greenlight-vpu`:

```
[u32_le payload_length][raw Annex-B H.264 NAL bytes]
```

Additional video invariants enforced by `AaVideoChannel`:
- **SPS/PPS Caching & Seamless Focus Regain:** `MEDIA_DATA` (codec config) and any inline SPS/PPS NALs (`nal_type == 7 || 8`) are cached. When returning from CarPlay or Reverse Camera, `AaVideoChannel` re-injects the cached SPS/PPS header automatically before the first non-IDR/IDR frame so CODA960 never stalls waiting for parameter sets.
- **Backpressure Credits:** Every decoded video frame returns `MEDIA_ACK_INDICATION` (`session_id`, `ack = 1`) so Android's encoder pacing stays locked at 60 fps.
- **Audio Focus Arbitration:** `resolve_audio_focus_request()` grants `Gain`, `GainTransient` (voice), `GainTransientGuidanceOnly` (navigation ducking), and `Loss` cleanly and emits matching `CarCommand::Audio(AudioCommand::{RequestFocus, ReleaseFocus})` commands to the HAL/VIP amp.

---

## 5. Touch ("Fling Fix") & Mazda Commander Input Hygiene

`AaInputEncoder` (`input.rs`) eliminates the two classic automotive Android Auto input bugs:

1. **Gearhead "Fling Fix" Multi-Touch Hygiene:** Android Auto's Gearhead process ignores `InputReport.timestamp` and stamps TCP receive time instead. `AaInputEncoder` enforces:
   - Strictly 0-based `pointer_id` tracking across up to 10 simultaneous slots (`MAX_TOUCH_SLOTS`).
   - Suppression of zero-delta duplicate `TOUCH_ACTION_MOVE` packets (prevents zero-dt velocity spikes).
   - Fresh lift coordinates on `TOUCH_ACTION_UP` / `TOUCH_ACTION_POINTER_UP`.
   - Clamping to physical `800×480` bounds.
2. **Commander Rotary, D-Pad & Zero Stuck Inputs:**
   - `RotaryId::Commander` emits `RelativeEvent(REL_SCAN_ROTARY_WHEEL, delta)` (scrolls Coolwalk focus cleanly without synthetic key spam).
   - `CarKey::{CommanderUp, CommanderDown, CommanderLeft, CommanderRight, CommanderPush, Back, Home, Nav, Music, SwcVoice, SwcCallAnswer, SwcCallHangup, SwcTrackNext, SwcTrackPrev}` map to standard Android `KEYCODE_*` events.
   - `release_all_inputs()` synthesizes clean `UP` / `POINTER_UP` and key-release reports for every active finger and held button whenever focus drops, Reverse engages, or the provider swaps — guaranteeing zero stuck keys or phantom flings.

---

## 6. Pluggable `ProjectionProvider` & `< 50 ms` CarPlay ↔ AA Switcher

`ProjectionSwitcher` (`switcher.rs`) coordinates both `ProjectionKind::CarPlay` and `ProjectionKind::AndroidAuto` behind `ManagedProjectionProvider` (which extends `greenlight_hal::ProjectionProvider`):

| Event | Switcher Behavior | Latency / Safety Guarantee |
|---|---|---|
| CarPlay ↔ Android Auto swap (`switch_to_projection` / `switch_to_native`) | Calls `release_held_inputs()` + `set_focus_mode(BackgroundWarm)` on outgoing provider; calls `set_focus_mode(Active)` on incoming provider; emits `PlaneSwapAction::ActivateProjection { request_keyframe: true }` + HAL `AudioCommand::{ReleaseFocus, RequestFocus}` | **< 50 ms** (both sessions stay warm on Wi-Fi/TCP — zero reconnect; SPS/PPS + `VideoFocusMode::Projected` force immediate IDR) |
| `on_reverse_changed(true)` | **Unconditionally** forces `ProjectionSurface::BackupCamera`, emits `PlaneSwapAction::ShowBackupCamera`, calls `release_held_inputs()` + `set_focus_mode(ReverseTransient)` on active projection (preserving media audio during brief backing), and **blocks** all `route_input()` calls while Reverse is engaged | **`0 ms` FMVSS 111** hardware safety preemption; cannot be overridden by `switch_to_projection()` or a new phone connecting |
| `on_reverse_changed(false)` | Restores the latest `preferred_surface` (even if the user switched preference or a phone disconnected mid-Reverse!) and re-activates focus cleanly | Instant resume without black screen or leaked touch state |
| Vehicle sensor update (`broadcast_vehicle_event`) | Fans out `Illumination`, `Gear`, `ParkingBrake`, `Speed` to **all** connected providers (foreground and warm background) | Night mode & driving-status lockouts stay synchronized across both projections |
| Connectivity change (`sync_connectivity`) | Automatically falls back to the other connected warm provider if the active provider disconnects, or `ProjectionSurface::Native` | Zero hung surfaces |

---

## 7. Daemon OS Glue Adapters & Live Hardware Bring-Up (`crates/greenlight-daemon/src/aa/`)

`crates/greenlight-aa` stays cleanly decoupled from `greenlight-daemon` and `greenlight-hal-mazda-gen1`. All four thin OS glue adapters live inside `crates/greenlight-daemon/src/aa/` behind an explicit opt-in flag (`--aa-enable` or `GREENLIGHT_AA_ENABLE=1`; disabled by default for v1.0 so the CarPlay + Kodo path incurs zero overhead):

1. **TLS Cipher Adapter (`aa/tls.rs` — `OpenSslBioCipher`):** Dynamically loads OpenSSL 3.x (`libssl.so.3` / `libcrypto.so.3`, zero external Rust C-binding crates) via `BIO_s_mem()`, enforces TLS 1.2 (`0x0303`) with `SSL_OP_NO_COMPRESSION`, loads head-unit PEM cert chains and keys via `O_NOFOLLOW | O_NONBLOCK` (`<= 64 KiB`), checks key match, and volatile-zeroizes key buffers after load. Configure paths via `--aa-cert` / `--aa-key` (or `GREENLIGHT_AA_CERT` / `GREENLIGHT_AA_KEY`, defaulting to `/var/lib/greenlight/aa/hu-{cert,key}.pem`).
2. **BlueZ RFCOMM SDP Listener & Coex (`aa/rfcomm.rs`):** Binds a Linux `AF_BLUETOOTH` / `BTPROTO_RFCOMM` non-blocking listener (default channel `8`, `GREENLIGHT_AA_RFCOMM_CHANNEL`), advertises SDP UUID `4de17a00-52cb-11e6-bdf4-0800200c9a66`, loads live per-car AP credentials (rejecting symlinks and legacy hardcoded passphrases), drives `WppBootstrapSession::feed_rfcomm()`, and executes `WppAction::ConfigureBtCoex` (selectively disconnecting A2DP profiles while preserving BT HFP eSCO calls).
3. **TCP `:5277` Loop, VPU Stream & ALSA Sinks (`aa/transport.rs`):** Accepts connections on `192.168.100.1:5277` (`--aa-tcp-bind` / `GREENLIGHT_AA_TCP_BIND`), calls `configure_aap_tcp_stream()`, rejects pre-2020 wall clocks via `check_system_clock_for_tls()` before TLS, drives `AaSession::feed_tcp()` + `flush_tcp_quickack_oneshot()` + 3 s/10 s keepalive probes, streams H.264 Annex-B via `VpuStreamVideoSink` (`VpuPipeVideoSink` over `MSG_NOSIGNAL` `/run/greenlight/vpu-stream.sock` with automatic SPS/PPS re-injection on VPU restart), and routes PCM streams through bounded `AlsaAaAudioSink`.
4. **Switcher & Supervisor Wiring (`aa/bridge.rs` + `supervisor.rs`):** `ProjectionCoordinator` registers `CarPlayProjectionAdapter` and `AaProjectionProxy` into `ProjectionSwitcher`, routing foreground Touch/Commander inputs, fanning out vehicle illumination events to both providers, releasing `/run/greenlight/vpu-stream.sock` when inactive, and enforcing unconditional `0 ms` FMVSS 111 Reverse preemption.

### Verification Suite

```bash
# Host macOS / Linux tests (incl. real OpenSSL 3.x TLS 1.2 loopback TCP -> VPU Unix socket E2E)
cargo test --locked -p greenlight-aa -p greenlight-daemon --all-features
cargo clippy --locked --workspace --all-targets --all-features -- -D warnings

# ARMv7 cross-compile check (Mazda Gen-1 i.MX6 target)
cargo check --locked --target armv7-unknown-linux-gnueabihf --workspace --all-features
cargo clippy --locked --target armv7-unknown-linux-gnueabihf --workspace --all-targets --all-features -- -D warnings
```
