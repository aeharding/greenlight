# Pluggable CarPlay Receiver ABI & Clean-Room Release Gate (`--carplay-rx-bin`)

This document specifies the complete binary, environment, IPC, video, HID, and safety contract between **Greenlight OS** (`greenlightd` + `greenlight-vpu` + `board/mazda-gen1/init/init`) and any out-of-repo CarPlay receiver executable staged at `/usr/bin/greenlight-carplay-rx`.

It serves two purposes for **Issue #31 (Track 4)**:

1. **Drop-in Receiver Specification:** Any clean-room or appropriately licensed CarPlay receiver that implements this ABI works identically with `greenlightd`, `greenlight-kodo`, `greenlight-vpu`, and the Mazda Gen-1 offline SD boot flow without modifying Greenlight OS.
2. **Public Binary Release Gate:** Defines the licensing separation boundary and automated CI conformance checks required before publishing prebuilt public binary SD images with CarPlay enabled.

---

## 1. Licensing Boundary & Public Binary Release Gate

Greenlight OS is licensed under **`GPL-3.0-or-later`** and maintains a strict clean-room repository boundary (`AGENTS.md` §5, `docs/architecture.md` §6):

- **Zero proprietary receiver code or firmware in git:** Greenlight OS ships open-source Layer 1/2 OS infrastructure, the hardware CODA960 VPU daemon (`greenlight-vpu`), the Continuity & iAP2 protocol library (`crates/greenlight-carplay`), and the conformance harness — never an unlicensed or proprietary CarPlay receiver stack.
- **Process-isolated out-of-repo staging:** At image build time, an external receiver binary is optionally supplied from a host path outside git:
  ```bash
  ./scripts/build-cmu-image.sh --carplay-rx-bin /path/to/greenlight-carplay-rx
  ```
  (Alternatively via `GREENLIGHT_CARPLAY_RX_BIN=/path/to/bin` or `$GREENLIGHT_BLOBS_DIR/greenlight-carplay-rx`.)
  The build script stages the executable at `/usr/bin/greenlight-carplay-rx` (`0755`) inside the rootfs/overlay. When omitted, Greenlight OS boots normally with native FM/USB media, Kodo Obsidian UI, FMVSS 111 Reverse camera, offline maps, and opt-in Wireless Android Auto.
- **Public Binary Release Checklist (required before shipping public prebuilt CarPlay SD images):**
  1. Receiver binary is either clean-room open-source under a GPL-3.0-compatible license or distributed separately under explicit upstream license authorization (never vendored into this repository).
  2. Receiver passes **100%** of the conformance invariants in §6 (`cargo test -p greenlight-carplay --test receiver_conformance`).
  3. `./scripts/check-safety-invariants.sh --strict` passes `7/7` with zero vendored proprietary stacks, zero personal paths, and zero internal flash drivers enabled.

---

## 2. Process Lifecycle & Runtime Environment ABI

When `/usr/bin/greenlight-carplay-rx` is present and executable, `board/mazda-gen1/init/init` launches it under `board/mazda-gen1/init/supervise.sh`:

- **Startup sequencing:** `/init` waits up to `3 s` (`12 × 250 ms`) for `/run/greenlight/vpu-stream.sock` to exist so the first CarPlay video session attaches to pre-warmed CODA960 in `< 1 ms`.
- **Log cap:** Supervised stdout/stderr writes to `/tmp/carplay-rx.log` with a hard `524,288` B (`512 KiB`) rotation cap. Receivers MUST avoid unbounded per-frame debug logging.
- **Environment variables exported by `/init` (verified in `board/mazda-gen1/init/init`):**

| Variable | Value on Mazda Gen-1 | Contract / Receiver Behavior |
|---|---|---|
| `GL_PRIMARY_INPUT` | `knob` | Maps to AirPlay `/info` `displays[].primaryInputDevice` (`knob` → `3`, `touchpad` → `2`, `touch` → `1`). Advertising `Knob (3)` alongside `KNOBS \| HIGHFI_TOUCH` keeps iOS UIKit Focus Engine rings visible across widget transitions. |
| `GL_IFACE` | `wlan0` | Wireless AP network interface used for Bonjour/mDNS and AirPlay/CarPlay TCP/UDP listeners. |
| `GL_SSID` | Runtime AP SSID | Wi-Fi AP SSID advertised during Bluetooth iAP2/wireless CarPlay bootstrap. |
| `GL_PASS` | Runtime WPA2-PSK | Wi-Fi AP passphrase. **MUST NEVER be logged in plaintext.** |
| `GL_DECODER` | `/usr/bin/greenlight-vpu` | Path to the H.264 decoder relay. Spawning `$GL_DECODER` and piping length-prefixed Annex-B frames to stdin auto-attaches to `/run/greenlight/vpu-stream.sock` in `< 1 ms`; receivers may also connect directly to `/run/greenlight/vpu-stream.sock`. |
| `GL_OEM_ICON_DIR` | `/usr/share/greenlight/assets` | Directory holding square return-to-host-OS PNG icons (`120×120`, `180×180`, `256×256`, `≤ 512 KiB` each). Receivers MUST validate regular files, reject symlinks/`..` traversal, and verify PNG CRC-32 integrity via `greenlight_carplay::OemIconSet`. |
| `GL_CONTINUITY_SOCK` | `/run/greenlight/carplay-continuity.sock` | Primary Unix domain stream socket for Continuity Control & Metadata IPC (§3). |

Optional bench/development environment variable:

- `GREENLIGHT_BENCH_GPS=1`: Enables deterministic indoor bench NMEA 0183 feed via `ContinuityCommand::SendLocation` to prevent iOS `locationd` periodic Wi-Fi scan hitches during indoor testing.

### Clean Shutdown & Reconnect

- Receivers MUST handle `SIGTERM` cleanly (flush/close sockets, emit `SessionState { connected: false, .. }` if connected, exit `0`).
- If `greenlight-carplay-rx` restarts while `greenlightd` stays alive, `greenlightd` detects Unix EOF, resets transient CarPlay borrows/HUD/call state, and accepts the new client's reconnect + `Hello` without restarting the compositor.

---

## 3. Channel 1 — Continuity Control & Metadata IPC

`greenlightd` binds the Continuity IPC server via `ContinuityIpcBridge` (`crates/greenlight-carplay/src/ipc.rs` + `crates/greenlight-daemon/src/subsystems.rs`):

| Transport | Endpoint | Direction | Framing & Size Cap |
|---|---|---|---|
| **Primary (Unix stream)** | `/run/greenlight/carplay-continuity.sock` (`0600` in `0700` dir) | Bidirectional | `\n`-delimited JSON (`v: 1`), **max `16,384` B (`16 KiB`) per line** |
| **Fallback (UDP, only when no Unix peer is connected)** | `127.0.0.1:49877` (cmd) / `127.0.0.1:49878` (event) | Unidirectional pairs | Single NDJSON line per datagram, **max `8,192` B (`8 KiB`)** |

**Single-Authoritative-Transport Invariant:** Once a receiver connects over Unix and sends `Hello`, `greenlightd` sends Continuity commands **strictly** over Unix (zero duplicate UDP `:49877` sends) and routes `AcHomePulse` / `AcBack` via `ContinuityCommand::SendHid` ONLY (zero duplicate legacy UDP `:49876` button pulses).

### Envelope Schema (`CONTINUITY_API_VERSION = 1`)

Every line MUST be a single UTF-8 JSON object terminated by `\n`:

```json
{"v":1,"ts_ms":1000,"event":{"type":"hello","rx_version":"cleanroom-1.0","capabilities":["modes","night_mode","hid","hud","call_state","location"]}}
{"v":1,"ts_ms":1005,"cmd":{"type":"set_night_mode","enabled":true}}
```

- `v`: Required protocol version (`1`). Any other value MUST be rejected with `UnsupportedVersion`.
- `ts_ms`: Monotonic millisecond timestamp.
- Body: Externally tagged enum key `"cmd"` (`greenlightd → receiver`) or `"event"` (`receiver → greenlightd`), with internally tagged `"type"` (`snake_case`).

### Commands (`greenlightd → receiver`)

| `"type"` | Required Fields | Bounds & Semantics |
|---|---|---|
| `set_night_mode` | `enabled: bool` | Update CarPlay Day/Night appearance (`nightMode`). Receiver MUST reply with `night_mode_ack`. |
| `change_modes` | `request: ModeChangeRequest` | Apply Apple CarPlay `/command changeModes` (`screen`, `main_audio`, `turn_by_turn`, `phone_call`, `speech` with `take`/`borrow`/`unborrow`). |
| `request_ui` | `url: String` | Open CarPlay UI (`""` for default surface, `"maps:"`, `"nowplaying:"`, etc.). Max **`256` B**, zero control chars. |
| `request_keyframe` | *(none)* | Request immediate H.264 SPS+PPS+IDR refresh frame from CarPlay video pipeline. |
| `send_hid` | `action: CarPlayHidAction` | Emit USB HID Consumer (`0x000C`) or Telephony (`0x000B`) report (`ac_home_pulse`, `ac_back`, `voice_command`, `play_pause`, `next_track`, `prev_track`, `hook_switch`, `drop_call`). |
| `set_oem_icons` | `label: String`, `icons: Vec<OemIconDescriptor>` | Advertise return-to-host-OS icon descriptors. Label max **`64` B** (no control chars), max **`8`** icons, path max **`256` B** (no control chars, no `..`). |
| `send_location` | `fix: GnssFix`, `nmea_sentences: Vec<String>` | Forward vehicle/bench NMEA 0183 sentences into iAP2 `LocationInformation` (`0xFFFB`). |

### Events (`receiver → greenlightd`)

| `"type"` | Fields | Semantics |
|---|---|---|
| `hello` | `rx_version: String`, `capabilities: Vec<String>` | Initial handshake upon socket connect. Triggers immediate `set_night_mode` (and optional `set_oem_icons`) sync from `greenlightd`. |
| `session_state` | `connected: bool`, `device_name?: String`, `wireless: bool` | CarPlay session lifecycle edge. `connected: false` cleanly clears HUD, call timer, and active CarPlay borrows. |
| `modes_changed` | `snapshot: ModeStateSnapshot` | Authoritative remote CarPlay mode state snapshot (`screen`, `main_audio`, borrows, `turn_by_turn`, `phone_call`, `speech`, `reverse_active`). |
| `route_guidance` | `guidance: CarPlayRouteGuidance` | Turn-by-turn navigation guidance mapped to `greenlight_hal::HudCommand` and night-mode `wake_for_nav`. |
| `call_state` | `call: CarPlayCallState` | Active telephony status + monotonic `started_mono_ms` driving Kodo's mid-call timer and mic power. |
| `oem_icon_requested` | `sizes_px: Vec<u16>` | Phone requested return-to-host-OS icon assets (`120`/`180`/`256`). Triggers fresh `set_oem_icons`. |
| `location_control` | `active: bool`, `mask: NmeaSentenceMask` | Phone sent iAP2 `StartLocationInformation` (`0xFFFA`) or `StopLocationInformation` (`0xFFFC`). |
| `night_mode_ack` | `enabled: bool` | Confirmation that CarPlay applied `set_night_mode`. |
| `hid_set_input_mode` | `uuid: String`, `mode: HidInputMode` | Phone sent AirPlay `/command hidSetInputMode` (`default`, `character`, `scrolling`, `scrollingWithCharacters`, `dialPad`). |
| `disable_bluetooth` | `device_id: String` | Phone sent AirPlay `/command disableBluetooth` once Wi-Fi CarPlay + iAP2 came online. |

---

## 4. Channel 2 — H.264 Video Stream ABI (`/run/greenlight/vpu-stream.sock`)

Video frames flow from the receiver to `greenlight-vpu --daemon` over `AF_UNIX`, `SOCK_STREAM` at `/run/greenlight/vpu-stream.sock` (or via stdin pipe to `$GL_DECODER`, which auto-relays `< 1 ms` to the same socket):

```text
+-----------------------+------------------------------------------+
| body_len (u32 LE, 4B) | H.264 Annex-B NAL unit(s) (body_len B)   |
+-----------------------+------------------------------------------+
```

Exact decoder contract (`tools/greenlight-vpu/greenlight_vpu.cpp::StdinFrameReader`):

1. **Length prefix:** 4-byte unsigned little-endian integer (`u32::to_le_bytes`).
2. **Zero-length frame (`body_len == 0`):** Ignored safely as a no-op keepalive.
3. **Hard upper bound (`MAX_VPU_FRAME_BYTES = 4,194,304` = `4 MiB`):** Any frame declaring `body_len > 4 MiB` triggers immediate fail-closed EOF/disconnect to protect the 1 GiB CMU from OOM.
4. **Bitstream format:** `800×480 @ 60 fps` H.264 Annex-B (`00 00 00 01` start codes; YUV420). Receivers MUST prepend valid SPS (`NAL type 7`) + PPS (`NAL type 8`) before the first IDR (`NAL type 5`), after any socket reconnect, and in response to `RequestKeyframe` / `M keyframe`.
5. **Reconfiguration & background pause resilience:** `greenlightd` keeps Continuity sessions intact when video pauses while backgrounded or in Reverse, and debounces legacy video-only drops by `750 ms` (`VIDEO_DISCONNECT_GRACE_MS`) so CODA960 SPS reconfigurations never bounce CarPlay back to Home.

---

## 5. Channel 3 — Ultra-Low-Latency HID / Touch / Keyframe Bridge (`127.0.0.1:49876`)

For sub-millisecond touch/knob latency (and backward compatibility with receivers that do not yet implement Continuity `send_hid`), `greenlightd` emits single-line ASCII UDP datagrams to `127.0.0.1:49876`:

| Prefix | Exact Wire Grammar | Semantics |
|---|---|---|
| `T` | `T <down:0\|1> <x:0..=800> <y:0..=480>` | Multi-touch primary slot (`0`). `Down` (`1`) and `Up` (`0`) edges fire in `< 50 µs`; `Move` coordinates are deduplicated and paced `≤ 60 Hz`. On lift, `greenlightd` flushes the final unsent `T 1 x y` immediately before `T 0 x y` to preserve iOS fling velocity. |
| `K` | `K <sel:0\|1> <back:0\|1> <home:0\|1> <dx:i8> <dy:i8> <wheel:i8>` | 4-byte Commander Knob HID report matching `greenlight_carplay::CommanderKnobProfile` (`MazdaFull` `±127` + `Wheel 0x38` or `AppleSpecDial` `±1` + `Dial 0x37`, validated 70-byte USB HID 1.11 descriptor). On every focus exit, Reverse entry, or disconnect, `greenlightd` flushes neutral `K 0 0 0 0 0 0` so no control sticks. |
| `M` | `M keyframe` | Legacy IDR keyframe refresh request (equivalent to `ContinuityCommand::RequestKeyframe`). |

---

## 6. Mandatory Behavioral & Safety Invariants (Verified in CI)

Every compliant `--carplay-rx-bin` implementation MUST satisfy all eight invariants below, verified automatically by `crates/greenlight-carplay/src/conformance.rs` and `crates/greenlight-carplay/tests/receiver_conformance.rs`:

1. **Handshake & Night-Mode Sync:** Connect to `GL_CONTINUITY_SOCK`, emit `Hello`, handle immediate `SetNightMode { enabled }`, and reply `NightModeAck { enabled }`. Subsequent Day/Night transitions MUST track accurately with zero spurious echoes.
2. **Take/Untake Focus Race Resistance (`1500 ms` Focus Grace):** When `greenlightd` focuses CarPlay (`ChangeModes(Take Screen=Controller)` + `RequestUi { url: "" }`), stale in-flight `ModesChanged { screen_permanent_owner: Accessory }` echoes arriving during the `1,500 ms` `CARPLAY_FOCUS_GRACE_MS` window MUST NOT bounce Kodo back to Home or trigger a 30 Hz Take/Untake oscillation loop. Once the receiver confirms `ModesChanged { screen_permanent_owner: Controller }`, the grace window clears immediately.
3. **Zero Return-Icon Bounce (`0/6` Spurious Bounces):** When the driver taps the in-CarPlay return-to-host-OS icon after `Controller` confirmation, the receiver emits `ModesChanged { screen_permanent_owner: Accessory }`. `greenlightd` returns immediately to native Home with **zero** echoed `ChangeModes` back to the phone and **zero** bounce back into CarPlay across repeated Home ↔ CarPlay cycles.
4. **`soft_home` `100 ms` `AC Home` Pulse (`AC_HOME_PULSE_MS = 100 ms`):** Short physical Commander `Home` presses (`< 600 ms`) inside CarPlay map to `AC Home` (`0x000C / 0x0223`) without exiting CarPlay. When delivered via Continuity IPC, the receiver handles `SendHid { action: AcHomePulse }` cleanly (emitting a `≥ 100 ms` press/release pulse to iOS so 40–50 ms wireless Wi-Fi RTT never squashes it); when delivered via legacy UDP `:49876`, `greenlightd` holds `K 0 0 1 0 0 0` for `100 ms` before releasing `K 0 0 0 0 0 0`.
5. **FMVSS 111 Unconditional Reverse Preemption (Priority `100`):** On hardware Reverse engagement, `greenlightd` sends `ChangeModes(Borrow Screen=Accessory, reason=ReverseCamera)` and flushes neutral HID `K 0 0 0 0 0 0`. While Reverse is engaged, the receiver MUST NOT reclaim the screen (even on incoming phone call, Siri, or `Take(Screen)`). When Reverse disengages (`Unborrow` + `RequestKeyframe`), the receiver resumes cleanly with a fresh Annex-B SPS+PPS+IDR frame.
6. **Take vs. Borrow Audio Arbitration:** Permanent `Take(mainAudio=Controller)` stops native FM/USB playback; transient `Borrow(mainAudio=Controller)` (PhoneCall priority `70` / Speech priority `60`) pauses native playback and restores it cleanly on `Unborrow`.
7. **Bounded Frames & Fail-Closed Validation:** Oversized Continuity NDJSON lines (`> 16 KiB`), oversized UDP datagrams (`> 8 KiB`), unsupported protocol versions (`v != 1`), control characters in `RequestUi.url` or icon paths, `..` traversal in `SetOemIcons`, invalid legacy HID lines, and oversized VPU H.264 frames (`> 4 MiB`) MUST all fail closed without panicking or allocating unbounded memory.
8. **Clean Disconnect & Reconnect:** Closing the Continuity socket or sending `SessionState { connected: false, .. }` clears all transient CarPlay borrows, HUD guidance, and call timers, and allows an immediate subsequent reconnect + `Hello` cycle.

---

## 7. Running the Conformance Harness

Run the clean-room receiver ABI conformance suite locally or in CI:

```bash
cargo test --locked -p greenlight-carplay --test receiver_conformance
```

Third-party and future clean-room receiver implementations can reuse `greenlight_carplay::conformance::{ConformanceHost, MockCarPlayReceiver, VpuStreamFrame, LegacyHidDatagram}` directly against their own binary or socket loop to prove drop-in ABI compliance prior to bench HIL testing.
