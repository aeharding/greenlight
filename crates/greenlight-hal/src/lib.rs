//! Open Car HAL (`greenlight-hal` v1)
//!
//! Vehicle-agnostic types, traits, and wire messages bridging board-specific
//! hardware daemons (Layer 1) with the Greenlight OS compositor, projection
//! engines (CarPlay / Android Auto), HUD, and third-party apps (Layer 2).

use serde::{Deserialize, Serialize};
use std::fmt;

pub const HAL_API_VERSION: u16 = 1;
pub const DEFAULT_SOCKET_PATH: &str = "/run/greenlight/hal.sock";

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HalEnvelope {
    pub v: u16,
    pub ts_ms: u64,
    #[serde(flatten)]
    pub body: HalMessage,
}

impl HalEnvelope {
    pub fn event(ts_ms: u64, event: CarEvent) -> Self {
        Self {
            v: HAL_API_VERSION,
            ts_ms,
            body: HalMessage::Event(event),
        }
    }

    pub fn command(ts_ms: u64, cmd: CarCommand) -> Self {
        Self {
            v: HAL_API_VERSION,
            ts_ms,
            body: HalMessage::Command(cmd),
        }
    }

    pub fn to_ndjson_line(&self) -> Result<String, serde_json::Error> {
        let mut s = serde_json::to_string(self)?;
        s.push('\n');
        Ok(s)
    }

    pub fn from_ndjson_line(line: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(line.trim())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum HalMessage {
    #[serde(rename = "hello")]
    Hello(HalCapabilities),
    #[serde(rename = "event")]
    Event(CarEvent),
    #[serde(rename = "cmd")]
    Command(CarCommand),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HalCapabilities {
    pub board_id: String,
    pub has_backup_camera: bool,
    pub has_mfi_coprocessor: bool,
    pub has_hud: bool,
    pub has_commander_knob: bool,
    pub display_width: u16,
    pub display_height: u16,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum CarEvent {
    Power(PowerEvent),
    Camera(CameraEvent),
    Input(InputEvent),
    Audio(AudioEvent),
    Vehicle(VehicleEvent),
    Tuner(TunerEvent),
    VehicleSetting(VehicleSettingEvent),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum CarCommand {
    Power(PowerCommand),
    Camera(CameraCommand),
    Hud(HudCommand),
    Audio(AudioCommand),
    Tuner(TunerCommand),
    Display(DisplayCommand),
    VehicleSetting(VehicleSettingCommand),
}

// ── 1. car.power ─────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum IgnitionState {
    Off,
    Acc,
    Run,
    Start,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ShutdownReason {
    AccOff,
    LowVoltage,
    Thermal,
    UserRequested,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PowerEvent {
    AccChanged { on: bool },
    IgnitionChanged { state: IgnitionState },
    ShutdownRequested { reason: ShutdownReason, deadline_ms: u32 },
    WatchdogHeartbeat { seq: u32, uptime_ms: u64 },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PowerCommand {
    SetPowerHold { hold: bool },
    SignalNormalMode,
    SignalPowerdownReady,
}

// ── 2. car.camera ────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReverseSource {
    Gpio,
    VehicleBus,
    Simulated,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VideoStandard {
    Ntsc,
    Pal,
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum CameraEvent {
    ReverseChanged { engaged: bool, source: ReverseSource },
    CameraPowerGood { ok: bool },
    SignalLocked { locked: bool, standard: VideoStandard },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum CameraCommand {
    SetCameraPower { enabled: bool },
    SetTestPattern { enabled: bool },
}

// ── 3. car.input ─────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RotaryId {
    Commander,
    Volume,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CarKey {
    Nav,
    Home,
    Music,
    Back,
    Favorites,
    CommanderPush,
    CommanderUp,
    CommanderDown,
    CommanderLeft,
    CommanderRight,
    SwcVolumeUp,
    SwcVolumeDown,
    SwcMute,
    SwcTrackNext,
    SwcTrackPrev,
    SwcVoice,
    SwcCallAnswer,
    SwcCallHangup,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TouchPhase {
    Down,
    Move,
    Up,
    Cancel,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum InputEvent {
    Rotary { id: RotaryId, delta: i32 },
    Button { key: CarKey, pressed: bool },
    Touch { slot: u8, x: u16, y: u16, phase: TouchPhase },
}

// ── 4. car.hud ───────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HudManeuver {
    Straight,
    SlightLeft,
    Left,
    SharpLeft,
    SlightRight,
    Right,
    SharpRight,
    UTurnLeft,
    UTurnRight,
    RoundaboutExit(u8),
    MergeLeft,
    MergeRight,
    KeepLeft,
    KeepRight,
    Arrive,
    OffRoute,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum HudCommand {
    SetNavGuidance {
        active: bool,
        maneuver: HudManeuver,
        distance_m: u32,
        road_name: Option<String>,
        speed_limit_kph: Option<u16>,
    },
    SetHudBrightness {
        percent: u8,
    },
    ClearHud,
}

// ── 5. car.audio ─────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioStream {
    Media,
    Navigation,
    Voice,
    Telephony,
    Chime,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioEvent {
    VolumeChanged { level: u8, max: u8, muted: bool },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioCommand {
    RequestFocus { stream: AudioStream },
    ReleaseFocus { stream: AudioStream },
    SetVolume { level: u8 },
    SetMute { muted: bool },
    SetMicPower { enabled: bool },
}

// ── 6. car.vehicle ───────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Gear {
    Park,
    Reverse,
    Neutral,
    Drive,
    Low,
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleEvent {
    SpeedChanged { kph_x10: u16 },
    SteeringAngleChanged { deg_x10: i16 },
    IlluminationChanged { night_mode: bool, dimmer_level: u8 },
    ParkingBrakeChanged { engaged: bool },
    GearChanged { gear: Gear },
}

// ── 7. car.tuner ─────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TunerBand {
    Fm,
    Am,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum TunerEvent {
    Tuned {
        band: TunerBand,
        freq_khz: u32,
        station_name: Option<String>,
        stereo: bool,
        signal_strength: u8,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum TunerCommand {
    SetFrequency { band: TunerBand, freq_khz: u32 },
    Seek { up: bool },
}

// ── 8. car.display & car.vehicle_settings ────────────────────────────────────

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DisplayCommand {
    /// Hardware backlight brightness (`0..=5000` on Mazda Gen-1 LVDS UART1).
    SetBrightness { level: u16 },
    SetNightMode { enabled: bool },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VehicleSettingKey {
    WalkAwayLock,
    ThreeBlinkTurnSignal,
    AutoHeadlightSensitivity,
    HudHeight,
    InteriorLightTimeoutSec,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleSettingValue {
    Bool(bool),
    Int(i32),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleSettingEvent {
    Changed {
        key: VehicleSettingKey,
        value: VehicleSettingValue,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleSettingCommand {
    Set {
        key: VehicleSettingKey,
        value: VehicleSettingValue,
    },
}

// ── Extensible Greenlight App Registry ───────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AppCategory {
    Projection,
    Safety,
    Media,
    Navigation,
    Vehicle,
    Plugin,
}

/// Metadata descriptor for built-in and third-party Greenlight OS applications.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AppDescriptor {
    pub id: String,
    pub title: String,
    pub category: AppCategory,
    pub priority: u8,
    pub supports_commander_knob: bool,
    pub supports_touch: bool,
}

/// Deterministic, priority-sorted registry for built-in and extensible apps.
#[derive(Debug, Default, Clone)]
pub struct AppRegistry {
    apps: Vec<AppDescriptor>,
}

impl AppRegistry {
    pub fn new() -> Self {
        Self { apps: Vec::new() }
    }

    pub fn with_builtin_defaults() -> Self {
        let mut reg = Self::new();
        for app in [
            AppDescriptor {
                id: "greenlight.carplay".into(),
                title: "CarPlay".into(),
                category: AppCategory::Projection,
                priority: 10,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.entertainment".into(),
                title: "Entertainment".into(),
                category: AppCategory::Media,
                priority: 20,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.camera".into(),
                title: "Camera".into(),
                category: AppCategory::Safety,
                priority: 30,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.navigation".into(),
                title: "Navigation".into(),
                category: AppCategory::Navigation,
                priority: 40,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.settings".into(),
                title: "Settings".into(),
                category: AppCategory::Vehicle,
                priority: 50,
                supports_commander_knob: true,
                supports_touch: true,
            },
        ] {
            reg.register(app);
        }
        reg
    }

    /// Register or replace an app by `id`, maintaining stable ascending priority order.
    pub fn register(&mut self, app: AppDescriptor) {
        if let Some(existing) = self.apps.iter_mut().find(|a| a.id == app.id) {
            *existing = app;
        } else {
            self.apps.push(app);
        }
        self.apps.sort_by_key(|a| a.priority);
    }

    pub fn unregister(&mut self, id: &str) -> bool {
        let before = self.apps.len();
        self.apps.retain(|a| a.id != id);
        self.apps.len() != before
    }

    pub fn get(&self, id: &str) -> Option<&AppDescriptor> {
        self.apps.iter().find(|a| a.id == id)
    }

    pub fn list(&self) -> &[AppDescriptor] {
        &self.apps
    }
}

// ── Layer 1 Trait ────────────────────────────────────────────────────────────

#[derive(Debug)]
pub struct HalError(pub String);

impl fmt::Display for HalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for HalError {}

/// Every board port (`mazda-gen1`, `sim`, etc.) implements this trait.
pub trait CarHal: Send {
    fn capabilities(&self) -> HalCapabilities;
    fn poll_event(&mut self) -> Result<Option<CarEvent>, HalError>;
    fn send_command(&mut self, cmd: CarCommand) -> Result<(), HalError>;
}

/// Pluggable projection provider trait (Wireless CarPlay / Wireless Android Auto).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectionKind {
    CarPlay,
    AndroidAuto,
}

pub trait ProjectionProvider: Send {
    fn kind(&self) -> ProjectionKind;
    fn is_connected(&self) -> bool;
    fn set_focus(&mut self, focused: bool) -> Result<(), HalError>;
    fn handle_input(&mut self, event: &InputEvent) -> Result<(), HalError>;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_ndjson_camera_and_hud() {
        let env = HalEnvelope::event(
            1640,
            CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::Gpio,
            }),
        );
        let line = env.to_ndjson_line().unwrap();
        let parsed = HalEnvelope::from_ndjson_line(&line).unwrap();
        assert_eq!(env, parsed);

        let hud = HalEnvelope::command(
            2450,
            CarCommand::Hud(HudCommand::SetNavGuidance {
                active: true,
                maneuver: HudManeuver::Right,
                distance_m: 250,
                road_name: Some("Congress Ave".into()),
                speed_limit_kph: Some(55),
            }),
        );
        let line2 = hud.to_ndjson_line().unwrap();
        let parsed2 = HalEnvelope::from_ndjson_line(&line2).unwrap();
        assert_eq!(hud, parsed2);
    }

    #[test]
    fn roundtrip_tuner_display_and_vehicle_settings() {
        let messages = [
            HalEnvelope::command(
                100,
                CarCommand::Tuner(TunerCommand::SetFrequency {
                    band: TunerBand::Fm,
                    freq_khz: 89900,
                }),
            ),
            HalEnvelope::event(
                101,
                CarEvent::Tuner(TunerEvent::Tuned {
                    band: TunerBand::Fm,
                    freq_khz: 89900,
                    station_name: Some("WORT".into()),
                    stereo: true,
                    signal_strength: 85,
                }),
            ),
            HalEnvelope::command(
                102,
                CarCommand::Display(DisplayCommand::SetBrightness { level: 3200 }),
            ),
            HalEnvelope::command(
                103,
                CarCommand::VehicleSetting(VehicleSettingCommand::Set {
                    key: VehicleSettingKey::WalkAwayLock,
                    value: VehicleSettingValue::Bool(true),
                }),
            ),
            HalEnvelope::event(
                104,
                CarEvent::VehicleSetting(VehicleSettingEvent::Changed {
                    key: VehicleSettingKey::HudHeight,
                    value: VehicleSettingValue::Int(2),
                }),
            ),
        ];

        for env in messages {
            let line = env.to_ndjson_line().unwrap();
            assert!(line.ends_with('\n'));
            let parsed = HalEnvelope::from_ndjson_line(&line).unwrap();
            assert_eq!(env, parsed);
        }
    }

    #[test]
    fn app_registry_supports_priority_ordering_and_plugins() {
        let mut reg = AppRegistry::with_builtin_defaults();
        assert_eq!(reg.list().len(), 5);
        assert_eq!(reg.list()[0].id, "greenlight.carplay");

        reg.register(AppDescriptor {
            id: "community.obd2".into(),
            title: "Gauges".into(),
            category: AppCategory::Plugin,
            priority: 25,
            supports_commander_knob: true,
            supports_touch: true,
        });
        assert_eq!(reg.list().len(), 6);
        assert_eq!(reg.list()[2].id, "community.obd2");

        // Re-registering same ID updates in place without duplicating.
        reg.register(AppDescriptor {
            id: "community.obd2".into(),
            title: "OBD-II Live".into(),
            category: AppCategory::Plugin,
            priority: 15,
            supports_commander_knob: true,
            supports_touch: true,
        });
        assert_eq!(reg.list().len(), 6);
        assert_eq!(reg.list()[1].title, "OBD-II Live");
        assert!(reg.unregister("community.obd2"));
        assert!(reg.get("community.obd2").is_none());
    }
}
