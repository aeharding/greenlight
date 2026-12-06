# CarPlay Continuity & iAP2 Bridge (`greenlight-carplay`)

Implements the clean-room, hardware-agnostic Layer 2 continuity layer for **Issue #10** (coordinating with **Issue #2** Commander ergonomics and **Issue #1** VIP `0x00e0` night dimming). Zero unlicensed third-party code is vendored (`docs/architecture.md §6`).

---

## 1. Process Boundary & Transport Endpoints

| Channel | Endpoint | Direction | Wire Format |
|---|---|---|---|
| Continuity Control & Metadata (Unix) | `/run/greenlight/carplay-continuity.sock` | Bidirectional | Versioned NDJSON (`v: 1`) |
| Continuity Commands (UDP fallback) | `127.0.0.1:49877` | `greenlightd` → `greenlight-carplay-rx` | Versioned NDJSON (`v: 1`) |
| Continuity Events (UDP fallback) | `127.0.0.1:49878` | `greenlight-carplay-rx` → `greenlightd` | Versioned NDJSON (`v: 1`) |
| Ultra-low-latency HID Bridge (existing) | `127.0.0.1:49876` | `greenlightd` → `greenlight-carplay-rx` | `T`/`K`/`M` ASCII datagrams |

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
   - Bind `ContinuityUdpEndpoint::bind(DEFAULT_CARPLAY_EVT_UDP_ADDR)` (or `ContinuityUnixServer::bind(DEFAULT_CONTINUITY_SOCKET_PATH)`).
2. **On VIP `0x00e0` `VehicleEvent::IlluminationChanged`**:
   - Feed `night_sync.on_vehicle_event(&ev)` → if `Some(cmd)`, send `ContinuityEnvelope::command(ts_ms, cmd)` to `greenlight-carplay-rx` (`127.0.0.1:49877`).
3. **On VIP `InputEvent::Button { key, pressed }` + 20 ms tick**:
   - Call `router.handle_button(key, pressed, now_ms, &modes)` and `router.tick(now_ms, &modes)`.
   - Dispatch `RouteAction::CarPlayHid(h)` via `h.to_legacy_udp_frames()` to `127.0.0.1:49876` (and `ContinuityCommand::SendHid` on `:49877` for media/Siri/telephony usages).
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
   - On iOS `StartLocationInformation` (`0xFFFA`): decode with `decode_iap2_start_location(frame)` → emit `ContinuityEvent::LocationControl { active: true, mask }`.
   - On `ContinuityCommand::SendLocation { nmea_sentences, .. }`: frame via `encode_iap2_location_information(&nmea_sentences)` (`0xFFFB`, TLV param `0x0000`) and write to the iAP2 Control Session. Continuous 1 Hz valid `$GPGGA`/`$GPRMC`/`$GPVTG` eliminates iOS `locationd`'s periodic ~6-second indoor Wi-Fi scan storms.
   - On iOS `StopLocationInformation` (`0xFFFC`, checked via `is_iap2_stop_location(frame)`): emit `LocationControl { active: false, .. }`.
4. **iAP2 Route Guidance & Telephony**:
   - Translate incoming iAP2 `RouteGuidanceUpdate`/`RouteGuidanceManeuverUpdate` codes via `CarPlayManeuverType::from_iap2_code(code, exit)` and emit `ContinuityEvent::RouteGuidance`.
   - Emit `ContinuityEvent::CallState` with monotonic `started_mono_ms` when telephony call state changes.
