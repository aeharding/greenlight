# CarPlay Continuity & iAP2 Bridge (`greenlight-carplay`)

Implements the clean-room, hardware-agnostic Layer 2 continuity layer for **Issue #10** (coordinating with **Issue #2** Commander ergonomics and **Issue #1** VIP `0x00e0` night dimming). Zero unlicensed third-party code is vendored (`docs/architecture.md §6`).

---

## 1. Process Boundary & Transport Endpoints

| Channel | Endpoint | Direction / Owner | Wire Format |
|---|---|---|---|
| Continuity Control & Metadata (Unix) | `/run/cprxd/control.sock` (`CPRX_CONTROL_SOCK` / `$CPRX_RUN_DIR/control.sock`) | Bidirectional (`cprxd` binds `0660`; `greenlightd` connects as client) | Versioned NDJSON (`v: 1`, `<= 16 KiB/line`) |
| Low-Latency HID Bridge (Unix) | `/run/cprxd/hid.sock` (`CPRX_HID_SOCK` / `$CPRX_RUN_DIR/hid.sock`) | `greenlightd` → `cprxd` (`cprxd` binds `0660`) | `T`/`MT`/`K` ASCII `SOCK_DGRAM` (`<= 128 B`) |

Every continuity message is wrapped in `ContinuityEnvelope { v: 1, ts_ms, cmd | event }`:

```json
{"v":1,"ts_ms":4200,"cmd":{"type":"set_night_mode","enabled":true}}
{"v":1,"ts_ms":4310,"cmd":{"type":"request_ui","url":"maps:"}}
{"v":1,"ts_ms":4520,"event":{"type":"route_guidance","guidance":{"route_state":"active","maneuver":{"kind":"roundabout_exit","exit_number":2},"distance_to_maneuver_m":250,"road_name":"E Washington Ave","speed_limit_kph":50}}}
{"v":1,"ts_ms":5100,"event":{"type":"call_state","call":{"status":"active","call_uuid":"c1","display_name":"Alex","started_mono_ms":5100,"direction":"incoming","muted":false}}}
```

---

## 2. Apple CarPlay Modes & Resource Arbitration (`modes.rs`)

`ModeArbitrator` tracks all 5 Apple CarPlay mode domains:

- **Permanent `Take` (`screen`, `mainAudio`)**: Last-started wins. Viewing CarPlay Maps (`screen = Controller`) while listening to Native FM (`mainAudio = Accessory`) keeps FM playing until Apple Music/Spotify takes `mainAudio = Controller` (emitting `ModeEffect::StopNativeAudio`).
- **Priority `Borrow` / `Unborrow` Stack**: Overlapping transient borrows resolve by strict safety-first priority and unwind cleanly:
  1. `BorrowReason::ReverseCamera` (`100` — FMVSS 111 unconditional screen owner; never preempted by calls, Siri, or CarPlay `Take`)
  2. `BorrowReason::PhoneCall` (`70` — borrows `screen` + `mainAudio`, pauses Native FM via `PauseNativeAudio` and restores via `ResumeNativeAudio`)
  3. `BorrowReason::Speech` (`60` — Siri borrows `screen` + `mainAudio`)
  4. `BorrowReason::NavPrompt` (`40`) / `TransientUi` (`20`)
- **Mutual Exclusion (`turnByTurn`)**: Starting a route on CarPlay emits `CancelNativeNavigation`; starting a native OSM route emits `ClearHudGuidance` + `SendModeChange` so two navigation engines never talk over each other.

### Native FM handoff in Live USB Try

The experimental path requires `GREENLIGHT_NATIVE_FM=1` in the guest environment and a matching Live USB HAL with FM enabled. Leave it unset for released kits. The guest uses the existing V1 commands and never sends vehicle bus messages directly.

- Entering the FM page requests the current dial position even when FM was already the selected tab. Further detents replace the queued target. A successful command acknowledgment only means queued. Greenlight waits for a matching `EvtTuner` station before requesting accessory main audio. Steering seek requires a confirmed station.
- Explicit CarPlay return or a permanent phone main-audio takeover requests `SetAudioFocus(Media, true)`. The HAL reports frequency zero when it has released FM. Greenlight waits for that response before returning main audio to the phone. Selecting USB also releases FM and keeps accessory ownership.
- Opening Maps, temporary screen borrows and guidance do not request permanent phone audio. Reverse, calls, speech, navigation prompts and unavailable output defer source changes. The guest surfaces rejected or unconfirmed requests and retains the wireless session.

Validate actual reception, phone handoff, mute and restoration after prompts on the vehicle. Disable the guest and matching HAL opt-ins together to restore the previous behavior.

### Smart Physical Button Routing (`ButtonRouter`, Issue #2)

| Mazda Commander Key | Inside CarPlay (`screen = Controller`) | Outside CarPlay (`screen = Accessory`) |
|---|---|---|
| `Home` (short `< 600 ms`) | HID `AC Home` (`0x0C / 0x0223`) via `K 0 0 1 0 0 0` → `K 0 0 0 0 0 0` | Greenlight Home |
| `Home` (long `≥ 600 ms`) | Exit CarPlay → Greenlight Home (`take screen = Accessory`) | Enter CarPlay (if connected) |
| `Music ♪` | Native `mainAudio` → Entertainment; CarPlay `mainAudio` → `requestUI("nowplaying:")` | CarPlay `mainAudio` → Enter CarPlay `"nowplaying:"`; else Native Entertainment |
| `Nav 🧭` | Native `turnByTurn` → Native Nav; else `requestUI("maps:")` | CarPlay `turnByTurn` (or idle) → Enter CarPlay `"maps:"`; else Native Nav |
| `Favorites ★` (default) | 1-press toggle → Greenlight Home | 1-press toggle → Enter CarPlay |
| `Back` | HID `AC Back` (`0x0C / 0x0224`) press/release | Native Back |

While `ReverseCamera` borrow is active, all Commander navigation keys return `RouteAction::BlockedByReverse`.

---

## 3. Exact Integration Hookups

### A. Inside `greenlight-daemon` (`crates/greenlight-daemon/src/supervisor.rs`)

1. **Instantiate at startup**:
   - `ModeArbitrator::new()`, `ButtonRouter::default()`, `NightModeSync::new(true)`, `CallTimerTracker::new()`, `BenchLocationFeed::madison_bench(now_utc_ms)`.
   - Load Mazda OEM icons once: `OemIconSet::load_from_dir(Path::new("/usr/share/greenlight/assets"))` (or `crates/greenlight-kodo/assets/`).
   - Connect `ContinuityIpcBridge::connect_default()` as a non-blocking Unix client to `/run/cprxd/control.sock` and open `CarPlayHidSender::open()` targeting `/run/cprxd/hid.sock`.
   - Forward `ContinuityEvent::RadioPriority { wifi_priority }` to `mzdd` via `HalCommand::SetRadioCoex { wifi_priority }` (restoring `wifi_priority: false` on `cprxd` disconnect), and send `SetPairingMode { active }`, `ForgetDevice`, and `ClearPairings` during Bluetooth/CarPlay pairing lifecycle transitions.
2. **On VIP `0x00e0` `VehicleEvent::IlluminationChanged`**:
   - Feed `night_sync.on_vehicle_event(&ev)` → if `Some(cmd)`, send `ContinuityEnvelope::command(ts_ms, cmd)` over `/run/cprxd/control.sock`.
3. **On VIP `InputEvent::Button { key, pressed }` + 20 ms tick**:
   - Call `router.handle_button(key, pressed, now_ms, &modes)` and `router.tick(now_ms, &modes)`.
   - Dispatch `RouteAction::CarPlayHid(h)` over `/run/cprxd/hid.sock` (`K` reports for `AC Home`/`AC Back`) and `ContinuityCommand::SendHid` over `/run/cprxd/control.sock` for media/Siri/telephony usages.
   - Dispatch `RouteAction::CarPlayRequestUi(url)` via `ContinuityCommand::RequestUi { url: url.as_url_str().into() }`.
4. **On Reverse GPIO / VIP `ReverseChanged { engaged }`**:
   - Call `modes.set_reverse_engaged(engaged)` immediately (0 ms FMVSS 111 cut) and forward emitted `ModeEffect::SendModeChange` to `greenlight-carplay-rx`.
5. **On incoming `ContinuityEvent` from `greenlight-carplay-rx`**:
   - `SessionState { connected: true, .. }`: call `modes.on_carplay_connected()`, push `night_sync.on_carplay_connected()`, and advertise `oem_icons.to_set_oem_icons_command()`.
   - `RouteGuidance { guidance }`: convert via `guidance.to_hud_command()` → emit `CarCommand::Hud(...)` over `greenlight-hal`; check `guidance.should_wake_night_screen(500)` for Issue #1 night-mode auto-wake.
   - `CallState { call }`: call `call_timer.update(&call, now_mono_ms)` + `modes.set_phone_call(call_timer.is_in_call().then_some(Entity::Controller))`; feed `call_timer.elapsed_secs(now_mono_ms)` into Kodo's `(400, 34)` top-bar mid-call timer.
   - `LocationControl { active, mask }`: enable/disable 1 Hz `SendLocation` push from vehicle GNSS or `BenchLocationFeed`.

### B. Inside `greenlight-carplay-rx`

1. **AirPlay `/info` OEM Return Icons**:
   - Serve `carplay-mazda-oem-{120,180,256}.png` validated by `OemIconSet` (`prerendered: true`, label `"Mazda"`).
2. **AirPlay `/command` Control**:
   - Handle `ContinuityCommand::SetNightMode { enabled }` → send RTSP `/command nightMode` (`nightMode: enabled`).
   - Handle `ContinuityCommand::RequestUi { url }` → call `sess.request_ui(&url)`.
   - Handle `ContinuityCommand::ChangeModes { request }` → send RTSP `/command changeModes`.
   - Handle `ContinuityCommand::SendHid { action }` → emit HID Consumer (`0x0C`) / Telephony (`0x0B`) report for `action.hid_usage()`.
3. **iAP2 Location Pass-Through (`location.rs`)**:
   - Declare `LocationInformationComponent` (`Iap2LocationComponentConfig::default()`, `component_id = 4001`, `name = "LOC_USE"`, `sent = [0xFFFB]`, `recv = [0xFFFA, 0xFFFC]`) during iAP2 `IdentificationInformation`.
   - On iOS `StartLocationInformation` (`0xFFFA`): decode with `decode_iap2_start_location_request(frame)` (`param 1 = GPGGA`, `2 = GPRMC`, `7 = GPHDT`, plus optional min-interval `32768..=32775` in ms) → emit `ContinuityEvent::LocationControl { active: true, mask }`.
   - On `ContinuityCommand::SendLocation { nmea_sentences, .. }`: frame via `encode_iap2_location_information(&nmea_sentences)` (`0xFFFB`, NUL-terminated UTF-8 TLV param `0x0000`) and write to the iAP2 Control Session. Continuous 1 Hz valid `$GPGGA`/`$GPRMC`/`$GPHDT` eliminates iOS `locationd`'s periodic ~6-second indoor Wi-Fi scan storms.
   - On iOS `StopLocationInformation` (`0xFFFC`, checked via `is_iap2_stop_location(frame)`): emit `LocationControl { active: false, .. }`.
4. **iAP2 Route Guidance & Telephony**:
   - Translate incoming iAP2 `RouteGuidanceUpdate`/`RouteGuidanceManeuverUpdate` codes via `CarPlayManeuverType::from_iap2_code(code, exit)` and emit `ContinuityEvent::RouteGuidance`.
   - Emit `ContinuityEvent::CallState` with monotonic `started_mono_ms` when telephony call state changes.

---

## 4. Live Bench Research Findings & Protocol Fixes (Issues #11 & #12)

Read-only protocol inspection of the `catplay-eval` evaluation stack alongside live bench telemetry (`cd7eddd`) identified the exact protocol-level root causes and fixes required in `greenlight-carplay-rx` and `greenlightd`:

### Issue #11 — Eliminating 322–956 ms Video Hitches (`locationd` Scans + WL1285Q SoftGemini BT Coex)

1. **Indoor `locationd` ~6 s Wi-Fi Scans (`Apple80211ScanAsync`)**:
   - When CarPlay Maps is visible indoors without vehicle GNSS, iOS `locationd` periodically scans off-channel (~40 ms/ch), producing 322–956 ms video gaps.
   - **Fix**: Feed 1 Hz valid NMEA 0183 (`$GPGGA`, `$GPRMC`, `$GPHDT` — or `BenchLocationFeed::madison_bench` indoors) encoded as NUL-terminated UTF-8 strings in iAP2 `LocationInformation` (`0xFFFB`, param `0x0000`) over the live **iAP2-over-Wi-Fi** session.

2. **Why `carkitd` Triggered BT Page Storms & Why BT Coex Drove `+202` Wi-Fi TX Retries**:
   - During BT bootstrap, `iap2_session` declares `WirelessCarPlayTransportComponent { transport_supports_iap2_connection: Yes, transport_supports_car_play: Yes }`, and AirPlay `/info` advertises `bluetooth_ids = [bt_mac]`, prompting iOS to send AirPlay `/command disableBluetooth { deviceID }` once Wi-Fi CarPlay is live.
   - **Root Protocol Gap in `greenlight-carplay-rx` / `catplay-eval`**:
     - `GreenlightCarPlaySink` does **not** implement `AirPlayReceiverSink::open_iap2()` (returns `None`), so `receiver.rs::handle_command(Command::IApSendMessage)` drops every Wi-Fi iAP2 frame (`"Ignoring incoming iAP2 data because pipe is inactive"`).
     - Furthermore, `catplay_carplay::receiver::flush_iap2()` constructs `let fut = handle.send_command(Command::IApSendMessage { ... })?;` without awaiting/spawning `fut`, so outbound Wi-Fi iAP2 messages never transmit until that future is driven.
     - Because no Wi-Fi iAP2 session ever comes online, disconnecting BT makes iOS `carkitd` observe `connectedAccessories == 0` on Wallpaper/Appearance updates and launch a 15-second BT Page storm. Keeping the BT ACL alive (`bt_coex_state = 1`) avoids the storm but forces WL1285Q SoftGemini 2.4 GHz coex arbitration (`+202` Wi-Fi `tx_retries`).
   - **Clean Protocol Fix (Eliminates BOTH BT Storms AND Coex Retries)**:
     1. Implement `open_iap2()` in `greenlight-carplay-rx` and await/spawn `flush_iap2()` so the iPhone establishes an active **iAP2-over-Wi-Fi (`iAPSendMessage`)** session directly over CarPlay TCP RTSP.
     2. Complete iAP2 Identification over Wi-Fi declaring `LocationInformationComponent` (`has_gps = true`), `VehicleInformationComponent`, and RouteGuidance/CallState components.
     3. Once Wi-Fi iAP2 is identified (`connectedAccessories == 1` over Wi-Fi), honor iOS's `Command::DisableBluetooth { deviceID }` (forwarded via `ContinuityEvent::DisableBluetooth`) to cleanly disconnect the BT ACL and silence WL1285Q BT coex (`bt_coex_state = 0`).

### Issue #12 — Commander Focus Highlight Drops & Mixed Touch + Knob Handling (`hid.rs`)

Alongside the real-hardware VIP fast-path bug fixed in `supervisor.rs` (P0 #7), protocol inspection found four HID/focus-layer discrepancies:

1. **`primaryInputDevice` Default (`TouchScreen` vs. Mazda `Knob`)**:
   - `greenlight_carplay_rx` defaults AirPlay `/info` `displays[0].primary_input_device` to `PrimaryInputDevice::TouchScreen (1)` unless `GL_PRIMARY_INPUT=knob` (`3`) is set.
   - With `TouchScreen (1)` + `DisplayFeature::KNOBS | HIGHFI_TOUCH`, iOS UIKit Focus Engine treats touch as primary and aggressively drops the knob focus ring after interacting with or rotating off the Dashboard Map widget.
   - **Fix**: Default `primaryInputDevice` to [`PrimaryInputDevice::Knob`] (`3`) on Mazda Gen-1 (matching factory `/jci/carplay/blmjcicarplay.so`).

2. **HID Descriptor Audit (`KnobReport` vs. `KnobBasicReport` vs. Apple Rotary Spec)**:
   - `catplay_hid::KnobBasicReport::descriptor()` contains a 1-bit descriptor bug: `0x95, 0x03` (`Report Count (3)`) for only 2 Consumer usages (`AC Home`, `AC Back`), followed by 5 pad bits = 9 bits (non-byte-aligned!). Never use `KnobBasicReport`.
   - `catplay_hid::KnobReport::descriptor()` (70 bytes, 4-byte report `[buttons, x, y, wheel]`) is byte-aligned (32 bits), using `Pointer { X, Y }` (`-127..127` Absolute) + `Wheel` (`0x38`, `-127..127` Relative). Because `X/Y` has range `-127..127`, deflections below iOS's ~50% deadzone (like `±1`) are ignored or drop focus; full `±127` is mandatory for `MazdaFull`, or use [`CommanderKnobProfile::AppleSpecDial`] (`X/Y` `-1..+1` zero-deadzone + `Dial 0x37` Relative).
   - Never use `KnobMode::ZeroReset` on Relative (`0x81, 0x06`) rotary axes: sending a synthetic trailing `wheel = 0` report is redundant for relative axes and can provoke spurious idle focus checks.
   - All descriptors in `crates/greenlight-carplay/src/hid.rs` are verified at test time by `validate_hid_descriptor_byte_aligned()`.

3. **Ignored AirPlay `HidSetInputMode` (`hidSetInputMode`)**:
   - `receiver.rs::handle_command()` currently ignores `Command::HidSetInputMode` (`Default=0`, `Character=1`, `Scrolling=2`, `ScrollingWithCharacters=3`, `DialPad=4`).
   - **Fix**: Forward via `ContinuityEvent::HidSetInputMode { uuid, mode }` into `MixedInputFocusTracker::on_hid_set_input_mode(mode)`.

4. **Mixed Touch + Knob Focus & Stuck Held-State Hygiene (`MixedInputFocusTracker`)**:
   - Route both real-hardware VIP fast-path and main-loop Commander events through `MixedInputFocusTracker` (`hid.rs`):
     - Always preserves held `Select` / `Back` / `Home` bits across detents while clearing stale `X`/`Y` nudge axes (`dpad_x = 0, dpad_y = 0`) on rotary rotation so pointer axes never fight `Wheel`/`Dial`.
     - Calls `reset_held_state()` on Reverse engagement, view switch, or CarPlay disconnect to emit a single neutral `K 0 0 0 0 0 0` release report whenever any button or D-pad axis was held.
