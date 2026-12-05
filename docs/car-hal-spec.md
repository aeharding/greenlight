# Open Car HAL Specification (`greenlight-hal` v1)

## Goal

Define a **clean, versioned, vehicle-agnostic hardware abstraction protocol** so application developers, UI authors, projection engines (CarPlay/AA), and HUD/telemetry extensions **never have to reverse-engineer OEM CAN/SPI protocols or touch board-specific drivers**.

Every Greenlight OS board port implements `greenlight-hal` v1 once. Everything above it is portable across vehicles — and testable on a desktop laptop via `greenlight-hal-sim`.

---

## Transport & Framing

- **Local IPC:** Unix domain socket at `/run/greenlight/hal.sock` (mode `0660`, group `greenlight`).
- **Framing:** Newline-delimited JSON (`NDJSON`) in v1.0 for effortless human inspection, CLI debugging (`socat`), and multi-language extensibility (Rust, Python, Go, C), with a clean migration path to length-prefixed CBOR/Protobuf if sub-millisecond high-rate CAN telemetry is later required.
- **Protocol Version:** Every connection begins with a `Hello` capability handshake advertising `api_version: 1`, `board_id`, and supported domains.

---

## Standardized Car Domains

### 1. `car.power` — Ignition, Keepalive & Deep Sleep
- **Events (HAL → OS):**
  - `AccChanged { on: bool }`
  - `IgnitionChanged { state: IgnitionState }` (`Off | Acc | Run | Start`)
  - `ShutdownRequested { reason: ShutdownReason, deadline_ms: u32 }`
  - `WatchdogHeartbeat { seq: u32, uptime_ms: u64 }`
- **Commands (OS → HAL):**
  - `SetPowerHold { hold: bool }`
  - `SignalNormalMode`
  - `SignalPowerdownReady` — triggers final MCU power cut to `0.002 A` deep sleep.

### 2. `car.camera` — Safety-Critical Rearview & Aux Video
- **Events (HAL → OS):**
  - `ReverseChanged { engaged: bool, source: ReverseSource }` (`Gpio | VehicleBus`)
  - `CameraPowerGood { ok: bool }`
  - `SignalLocked { locked: bool, standard: VideoStandard }` (`Ntsc | Pal | Unknown`)
- **Commands (OS → HAL):**
  - `SetCameraPower { enabled: bool }`
  - `SetTestPattern { enabled: bool }` *(bench/diagnostic mode via `ADV7180` color bars)*

### 3. `car.input` — Commander Knob, Steering Wheel & Touch
- **Events (HAL → OS):**
  - `Rotary { id: RotaryId, delta: i32 }` (`Commander`, `Volume`)
  - `Button { key: CarKey, pressed: bool }`
    - Standardized keys: `Nav`, `Home`, `Music`, `Back`, `Favorites`, `CommanderPush`, `CommanderUp`, `CommanderDown`, `CommanderLeft`, `CommanderRight`, `SwcVolumeUp`, `SwcVolumeDown`, `SwcMute`, `SwcTrackNext`, `SwcTrackPrev`, `SwcVoice`, `SwcCallAnswer`, `SwcCallHangup`
  - `Touch { slot: u8, x: u16, y: u16, phase: TouchPhase }` *(normalized `0..=65535` or display pixels)*

### 4. `car.hud` — Open Head-Up Display / Instrument Cluster API
Standardizes turn-by-turn navigation & alerts so CarPlay, Android Auto, or any native navigation/OBD app can drive the windshield HUD cleanly:
- **Commands (OS → HAL):**
  - `SetNavGuidance { active: bool, maneuver: HudManeuver, distance_m: u32, road_name: Option<String>, speed_limit_kph: Option<u16> }`
  - `SetHudBrightness { percent: u8 }`
  - `ClearHud`
- **Standard `HudManeuver` enum:** `Straight`, `SlightLeft`, `Left`, `SharpLeft`, `SlightRight`, `Right`, `SharpRight`, `UTurnLeft`, `UTurnRight`, `RoundaboutExit(u8)`, `MergeLeft`, `MergeRight`, `KeepLeft`, `KeepRight`, `Arrive`, `OffRoute`.

### 5. `car.audio` — Amp Routing, Focus & Volume
- **Events (HAL → OS):**
  - `VolumeChanged { level: u8, max: u8, muted: bool }`
- **Commands (OS → HAL):**
  - `RequestFocus { stream: AudioStream }` (`Media | Navigation | Voice | Telephony | Chime`)
  - `ReleaseFocus { stream: AudioStream }`
  - `SetVolume { level: u8 }`
  - `SetMute { muted: bool }`
  - `SetMicPower { enabled: bool }`

### 6. `car.vehicle` — Telemetry, Dimmer & Safety Interlocks
- **Events (HAL → OS):**
  - `SpeedChanged { kph_x10: u16 }`
  - `SteeringAngleChanged { deg_x10: i16 }` *(for dynamic backup camera guidelines)*
  - `IlluminationChanged { night_mode: bool, dimmer_level: u8 }` *(auto CarPlay/UI dark mode!)*
  - `ParkingBrakeChanged { engaged: bool }`
  - `GearChanged { gear: Gear }` (`Park | Reverse | Neutral | Drive | Low | Unknown`)

### 7. `car.tuner` — Broadcast FM / AM Radio Tuner
- **Events (HAL → OS):**
  - `Tuned { band: TunerBand, freq_khz: u32, station_name: Option<String>, stereo: bool, signal_strength: u8 }`
- **Commands (OS → HAL):**
  - `SetFrequency { band: TunerBand, freq_khz: u32 }` *(e.g. `Fm`, `89900` = `89.9 MHz`)*
  - `Seek { up: bool }`

### 8. `car.display` & `car.vehicle_settings` — Display Dimming & OEM Body Settings
- **Display Commands (OS → HAL):**
  - `SetBrightness { level: u16 }` *(`0..=5000`, framed onto Mazda Gen-1 LVDS UART1 with exact modular checksum)*
  - `SetNightMode { enabled: bool }`
- **Vehicle Setting Events & Commands (OS ↔ HAL):**
  - `Set { key: VehicleSettingKey, value: VehicleSettingValue }` / `Changed { key, value }`
  - Extensible keys: `WalkAwayLock`, `ThreeBlinkTurnSignal`, `AutoHeadlightSensitivity`, `HudHeight`, `InteriorLightTimeoutSec`.

---

## Extensible Application Registry (`AppRegistry`)

Greenlight OS provides a priority-ordered `AppRegistry` (`AppDescriptor` + `AppCategory`) in `greenlight-hal` so built-in apps (`CarPlay`, `Entertainment`, `Camera`, `Navigation`, `Settings`) and future plugins (`OBD-II Gauges`, `Android Auto`, `Dashcam`, custom vehicle tools) register through one vehicle-agnostic interface with Commander Knob and Touch capability flags.

---

## Example Wire Messages (`NDJSON`)

```json
{"v":1,"ts_ms":1640,"event":{"Camera":{"ReverseChanged":{"engaged":true,"source":"Gpio"}}}}
{"v":1,"ts_ms":2110,"event":{"Input":{"Rotary":{"id":"Commander","delta":1}}}}
{"v":1,"ts_ms":2450,"cmd":{"Hud":{"SetNavGuidance":{"active":true,"maneuver":"Right","distance_m":250,"road_name":"Congress Ave","speed_limit_kph":55}}}}
{"v":1,"ts_ms":4820,"cmd":{"Tuner":{"SetFrequency":{"band":"Fm","freq_khz":89900}}}}
{"v":1,"ts_ms":99010,"event":{"Power":{"ShutdownRequested":{"reason":"AccOff","deadline_ms":3000}}}}
```
