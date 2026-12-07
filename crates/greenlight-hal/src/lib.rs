//! Open Car HAL (`greenlight-hal` v1)
//!
//! Vehicle-agnostic types, traits, and wire messages bridging board-specific
//! hardware daemons (Layer 1) with the Greenlight OS compositor, projection
//! engines (CarPlay / Android Auto), HUD, and third-party apps (Layer 2).

use serde::{Deserialize, Serialize};
use std::fmt;

pub const HAL_API_VERSION: u16 = 1;
pub const DEFAULT_SOCKET_PATH: &str = "/run/greenlight/hal.sock";
/// Upper bound of plausible 12 V automotive battery/alternator rail readings (20.0 V).
/// Readings above this (e.g. pegged `0xFFFF` ADC / CAN SNA) must be rejected fail-closed.
pub const MAX_PLAUSIBLE_BATTERY_MV: u32 = 20_000;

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

/// Readiness / verification tier for an optional vehicle capability (Kodo Rule 05 + `AGENTS.md` §4).
///
/// Kodo's default production UI MUST only render controls reporting [`CapabilitySupport::Verified`],
/// guaranteeing zero dead or phantom controls across vehicle trims (e.g. non-Bose, non-HUD, or
/// unverified buses).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CapabilitySupport {
    /// Hardware present, protocol verified, and live bus/HAL path active.
    Verified,
    /// Controller/encoder exists, but live vehicle-bus TX is opt-in experimental or awaiting
    /// stock-firmware / live-vehicle verification. Hidden in default production UI.
    OptInExperimental,
    /// Hardware absent on this vehicle trim or not supported by this board port.
    #[default]
    Unsupported,
}

impl CapabilitySupport {
    pub const fn is_verified(self) -> bool {
        matches!(self, Self::Verified)
    }

    pub const fn is_supported(self) -> bool {
        !matches!(self, Self::Unsupported)
    }
}

/// Metadata descriptor for one discoverable hardware EQ/DSP control (`car.audio`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AudioEqDescriptor {
    pub param: AudioEqParam,
    pub support: CapabilitySupport,
    pub min_value: i8,
    pub max_value: i8,
    pub default_value: i8,
    pub is_bool: bool,
    /// True when live hardware/bus TX for this control is currently enabled on this HAL.
    #[serde(default)]
    pub live_tx_enabled: bool,
}

/// Allowed value domain for an OEM vehicle setting (`car.vehicle_settings`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SettingValueSpec {
    Bool,
    IntRange { min: i32, max: i32 },
}

/// Metadata descriptor for one discoverable OEM BCM/HUD vehicle setting (`car.vehicle_settings`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VehicleSettingDescriptor {
    pub key: VehicleSettingKey,
    pub support: CapabilitySupport,
    pub value_spec: SettingValueSpec,
    pub default_value: VehicleSettingValue,
    /// True when live vehicle-bus TX for this setting is currently enabled on this HAL.
    #[serde(default)]
    pub live_tx_enabled: bool,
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
    /// Verification/readiness tier of `car.hud` (Active Driving Display).
    #[serde(default)]
    pub hud_support: CapabilitySupport,
    /// True when live vehicle-bus TX for `car.hud` is currently enabled.
    #[serde(default)]
    pub hud_live_tx_enabled: bool,
    /// Discoverable hardware amplifier EQ/DSP controls (`car.audio`).
    #[serde(default)]
    pub supported_audio_eq: Vec<AudioEqDescriptor>,
    /// Discoverable OEM BCM / ADD HUD vehicle settings (`car.vehicle_settings`).
    #[serde(default)]
    pub supported_vehicle_settings: Vec<VehicleSettingDescriptor>,
}

impl HalCapabilities {
    /// True only when ADD HUD hardware is present AND its live HAL path is verified.
    pub fn supports_verified_hud(&self) -> bool {
        self.has_hud && self.hud_support.is_verified()
    }

    pub fn audio_eq_descriptor(&self, param: AudioEqParam) -> Option<&AudioEqDescriptor> {
        self.supported_audio_eq.iter().find(|d| d.param == param)
    }

    pub fn audio_eq_support(&self, param: AudioEqParam) -> CapabilitySupport {
        self.audio_eq_descriptor(param)
            .map_or(CapabilitySupport::Unsupported, |d| d.support)
    }

    pub fn vehicle_setting_descriptor(
        &self,
        key: VehicleSettingKey,
    ) -> Option<&VehicleSettingDescriptor> {
        self.supported_vehicle_settings.iter().find(|d| d.key == key)
    }

    pub fn vehicle_setting_support(&self, key: VehicleSettingKey) -> CapabilitySupport {
        self.vehicle_setting_descriptor(key)
            .map_or(CapabilitySupport::Unsupported, |d| d.support)
    }

    /// Kodo Rule 05 filter: returns ONLY verified hardware EQ controls safe to display by default.
    pub fn visible_audio_eq(&self) -> impl Iterator<Item = &AudioEqDescriptor> {
        self.supported_audio_eq
            .iter()
            .filter(|d| d.support.is_verified())
    }

    /// Kodo Rule 05 filter: returns ONLY verified OEM vehicle settings safe to display by default.
    pub fn visible_vehicle_settings(&self) -> impl Iterator<Item = &VehicleSettingDescriptor> {
        self.supported_vehicle_settings
            .iter()
            .filter(|d| d.support.is_verified())
    }

    /// Developer/opt-in filter: returns experimental EQ controls with live bus TX explicitly enabled.
    pub fn experimental_audio_eq(&self) -> impl Iterator<Item = &AudioEqDescriptor> {
        self.supported_audio_eq
            .iter()
            .filter(|d| d.support == CapabilitySupport::OptInExperimental && d.live_tx_enabled)
    }

    /// Developer/opt-in filter: returns experimental vehicle settings with live bus TX explicitly enabled.
    pub fn experimental_vehicle_settings(&self) -> impl Iterator<Item = &VehicleSettingDescriptor> {
        self.supported_vehicle_settings
            .iter()
            .filter(|d| d.support == CapabilitySupport::OptInExperimental && d.live_tx_enabled)
    }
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
    /// Calibrated, plausibility-checked 12 V vehicle battery rail reading in millivolts
    /// emitted by Layer-1 board HALs (e.g. Mazda Gen-1 VIP SPI ATOD `0x0081`/`0x0083`).
    BatteryVoltageMv { voltage_mv: u32 },
    /// Vehicle BCM door-unlock / key-fob wake trigger emitted by Layer-1 board HALs
    /// when a bench/in-car verified door-unlock CAN/VIP frame arrives (Issue #3 / #31).
    DoorUnlockWake,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum AudioStream {
    Media,
    Navigation,
    Voice,
    Telephony,
    Chime,
}

impl AudioStream {
    /// Arbitration priority (`Call > Voice > Nav/Chime > Music`).
    pub const fn priority(self) -> u8 {
        match self {
            Self::Telephony => 4,
            Self::Voice => 3,
            Self::Navigation | Self::Chime => 2,
            Self::Media => 1,
        }
    }

    /// True for transient prompt/communication streams that politely duck music
    /// and enforce a non-zero minimum volume floor.
    pub const fn is_prompt_or_call(self) -> bool {
        !matches!(self, Self::Media)
    }

    /// Music-only mute rule: only `Media` can be muted by the user Mute key.
    pub const fn allows_user_mute(self) -> bool {
        matches!(self, Self::Media)
    }
}

/// Snapshot of active Audio/DSP routing, per-stream volumes, and polite ducking state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AudioRoutingState {
    pub active_stream: AudioStream,
    pub latched_stream: AudioStream,
    pub music_volume: u8,
    pub nav_volume: u8,
    pub phone_volume: u8,
    pub max_volume: u8,
    pub music_muted: bool,
    pub ducked: bool,
    pub duck_attenuation_db: u8,
    pub effective_volume: u8,
    pub mic_enabled: bool,
}

/// Hardware amplifier / DSP equalizer & sound-processing parameter (`car.audio`).
///
/// Mapped on Mazda Connect Gen-1 to binary-verified stock `VBS_AM` VIP SPI MsgID `0x0189`
/// (`libjcimod_am.so @ 0x4644`): `0x2C` Bass, `0x2E` Treble, `0x30` Fader, `0x32` Balance,
/// `0x34` Speed Volume (ALC/ASL), `0x83` Bose Centerpoint, `0x84` Bose AudioPilot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum AudioEqParam {
    /// Bass tone (`-6..=+6`, neutral `0`).
    Bass,
    /// Treble tone (`-6..=+6`, neutral `0`).
    Treble,
    /// Front/rear speaker fade (`-8..=+8`, neutral `0`; negative = rear, positive = front).
    Fade,
    /// Left/right speaker balance (`-8..=+8`, neutral `0`; negative = left, positive = right).
    Balance,
    /// Speed-compensated volume / Automatic Level Control (`0..=7`, `0` = off).
    SpeedVolume,
    /// Bose Centerpoint surround processing (`0` = off, `1` = on; Bose amp trims only).
    Centerpoint,
    /// Bose AudioPilot ambient noise compensation (`0` = off, `1` = on; Bose amp trims only).
    AudioPilot,
}

impl AudioEqParam {
    pub const ALL: [Self; 7] = [
        Self::Bass,
        Self::Treble,
        Self::Fade,
        Self::Balance,
        Self::SpeedVolume,
        Self::Centerpoint,
        Self::AudioPilot,
    ];

    pub const fn min_value(self) -> i8 {
        match self {
            Self::Bass | Self::Treble => -6,
            Self::Fade | Self::Balance => -8,
            Self::SpeedVolume | Self::Centerpoint | Self::AudioPilot => 0,
        }
    }

    pub const fn max_value(self) -> i8 {
        match self {
            Self::Bass | Self::Treble => 6,
            Self::Fade | Self::Balance => 8,
            Self::SpeedVolume => 7,
            Self::Centerpoint | Self::AudioPilot => 1,
        }
    }

    pub const fn default_value(self) -> i8 {
        0
    }

    pub const fn is_bool(self) -> bool {
        matches!(self, Self::Centerpoint | Self::AudioPilot)
    }

    pub const fn is_bose_only(self) -> bool {
        matches!(self, Self::Centerpoint | Self::AudioPilot)
    }

    pub const fn clamp(self, value: i8) -> i8 {
        let min = self.min_value();
        let max = self.max_value();
        if value < min {
            min
        } else if value > max {
            max
        } else {
            value
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Bass => "bass",
            Self::Treble => "treble",
            Self::Fade => "fade",
            Self::Balance => "balance",
            Self::SpeedVolume => "speed_volume",
            Self::Centerpoint => "centerpoint",
            Self::AudioPilot => "audiopilot",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Bass => "Bass",
            Self::Treble => "Treble",
            Self::Fade => "Fade",
            Self::Balance => "Balance",
            Self::SpeedVolume => "Speed Volume",
            Self::Centerpoint => "Centerpoint",
            Self::AudioPilot => "AudioPilot",
        }
    }

    pub const fn descriptor(
        self,
        support: CapabilitySupport,
        live_tx_enabled: bool,
    ) -> AudioEqDescriptor {
        AudioEqDescriptor {
            param: self,
            support,
            min_value: self.min_value(),
            max_value: self.max_value(),
            default_value: self.default_value(),
            is_bool: self.is_bool(),
            live_tx_enabled,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioEvent {
    VolumeChanged {
        level: u8,
        max: u8,
        muted: bool,
        stream: AudioStream,
    },
    EqParamChanged { param: AudioEqParam, value: i8 },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum AudioCommand {
    RequestFocus { stream: AudioStream },
    ReleaseFocus { stream: AudioStream },
    SetVolume { level: u8 },
    SetMute { muted: bool },
    SetMicPower { enabled: bool },
    SetEqParam { param: AudioEqParam, value: i8 },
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

/// Live broadcast RDS / RBDS / HD Radio PAD metadata (e.g. from Mazda UART5 RS-485 `jciTds`).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RdsMetadata {
    /// 16-bit Program Identification (PI) call-sign code.
    pub pi_code: Option<u16>,
    /// 8-character Program Service (PS) station name (trimmed).
    pub ps_name: Option<String>,
    /// Up to 64-character RadioText (RT) song/artist string (trimmed).
    pub radio_text: Option<String>,
    /// RBDS/RDS Program Type code (`0..=31`).
    pub pty_code: u8,
    /// Human-readable North American RBDS genre name (e.g. `"Jazz"`, `"Rock"`).
    pub pty_label: Option<String>,
    /// True when stereo pilot is locked.
    pub stereo: bool,
    /// Traffic Program (TP) flag.
    pub tp: bool,
    /// Traffic Announcement (TA) active flag.
    pub ta: bool,
    /// Optional HD Radio multicast subchannel (`1..=8`).
    pub hd_subchannel: Option<u8>,
}

/// Saved broadcast tuner preset entry.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TunerPreset {
    pub band: TunerBand,
    pub freq_khz: u32,
    pub label: Option<String>,
}

/// Map a North American RBDS Program Type code (`0..=31`) to its standard genre label.
pub const fn rbds_pty_name(code: u8) -> &'static str {
    match code {
        0 => "None",
        1 => "News",
        2 => "Information",
        3 => "Sports",
        4 => "Talk",
        5 => "Rock",
        6 => "Classic Rock",
        7 => "Adult Hits",
        8 => "Soft Rock",
        9 => "Top 40",
        10 => "Country",
        11 => "Oldies",
        12 => "Soft",
        13 => "Nostalgia",
        14 => "Jazz",
        15 => "Classical",
        16 => "Rhythm & Blues",
        17 => "Soft R&B",
        18 => "Foreign Language",
        19 => "Religious Music",
        20 => "Religious Talk",
        21 => "Personality",
        22 => "Public",
        23 => "College",
        24 => "Spanish Talk",
        25 => "Spanish Music",
        26 => "Hip-Hop",
        27 => "Unassigned",
        28 => "Unassigned",
        29 => "Weather",
        30 => "Emergency Test",
        31 => "Emergency",
        _ => "Unknown",
    }
}

// ── 8. car.display & car.vehicle_settings ────────────────────────────────────

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DisplayCommand {
    /// Hardware backlight brightness (`0..=5000` on Mazda Gen-1 LVDS UART1).
    SetBrightness { level: u16 },
    SetNightMode { enabled: bool },
}

/// Auto screen-off inactivity delay for night-driving mode (GitHub Issue #1).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum AutoScreenOffTimeout {
    #[default]
    Off,
    Sec15,
    Sec30,
    Sec60,
    Sec120,
}

impl AutoScreenOffTimeout {
    pub const fn as_ms(self) -> Option<u64> {
        match self {
            Self::Off => None,
            Self::Sec15 => Some(15_000),
            Self::Sec30 => Some(30_000),
            Self::Sec60 => Some(60_000),
            Self::Sec120 => Some(120_000),
        }
    }
}

/// Reason a dimmed/sleeping display woke back up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WakeReason {
    CommanderInput,
    TouchTap,
    ReverseGear,
    NavigationManeuver,
    TelephonyOrVoice,
    AudioControl,
    DaylightTransition,
    Manual,
}

/// Combined hardware backlight + compositor scrim state for flicker-free night auto-dim.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BacklightState {
    /// Hardware LVDS backlight duty (`0..=5000`; `0` = LED backlight off).
    pub hardware_level: u16,
    /// Compositor black scrim opacity (`0` = transparent/awake, `255` = full black).
    pub scrim_alpha: u8,
    /// Active night-mode illumination state (from CAN headlights or manual override).
    pub night_mode: bool,
    /// True once both scrim has reached full black (`255`) and hardware LED is off (`0`).
    pub screen_off: bool,
    /// Most recent wake trigger, if any.
    pub last_wake: Option<WakeReason>,
}

/// Commander Home & Favorites mapping mode (GitHub Issue #2).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommanderMappingMode {
    /// Default stock Mazda muscle memory: Short Home = CarPlay Home inside CarPlay,
    /// Long Home (600 ms) = toggle CarPlay <-> Greenlight, Favorites = instant toggle.
    #[default]
    StockMazda,
    /// Favorites is dedicated 1-press toggle; Home short stays within current owner,
    /// Home long switches CarPlay <-> Greenlight.
    FavoritesToggle,
    /// Legacy Greenlight mode: Short Home exits CarPlay immediately to Greenlight Home,
    /// Long Home sends CarPlay HID AC Home.
    ShortGreenlight,
}

/// Active owner of a CarPlay/Native shared automotive resource (Apple CarPlay Modes spec).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ResourceOwner {
    #[default]
    Native,
    CarPlay,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VehicleSettingKey {
    WalkAwayLock,
    ThreeBlinkTurnSignal,
    AutoHeadlightSensitivity,
    HudHeight,
    InteriorLightTimeoutSec,
    AutoRelockTimeSec,
    RainSensingWipers,
    DoorLockMode,
    HudBrightness,
    HudTilt,
}

impl VehicleSettingKey {
    pub const ALL: [Self; 10] = [
        Self::WalkAwayLock,
        Self::ThreeBlinkTurnSignal,
        Self::AutoHeadlightSensitivity,
        Self::InteriorLightTimeoutSec,
        Self::AutoRelockTimeSec,
        Self::RainSensingWipers,
        Self::DoorLockMode,
        Self::HudHeight,
        Self::HudBrightness,
        Self::HudTilt,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::WalkAwayLock => "walk_away_lock",
            Self::ThreeBlinkTurnSignal => "three_blink_turn_signal",
            Self::AutoHeadlightSensitivity => "auto_headlight_sensitivity",
            Self::HudHeight => "hud_height",
            Self::InteriorLightTimeoutSec => "interior_light_timeout_sec",
            Self::AutoRelockTimeSec => "auto_relock_time_sec",
            Self::RainSensingWipers => "rain_sensing_wipers",
            Self::DoorLockMode => "door_lock_mode",
            Self::HudBrightness => "hud_brightness",
            Self::HudTilt => "hud_tilt",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::WalkAwayLock => "Walk-Away Lock",
            Self::ThreeBlinkTurnSignal => "Three-Blink Turn Signal",
            Self::AutoHeadlightSensitivity => "Auto Headlight Sensitivity",
            Self::HudHeight => "HUD Height",
            Self::InteriorLightTimeoutSec => "Interior Light Timeout",
            Self::AutoRelockTimeSec => "Auto Relock Time",
            Self::RainSensingWipers => "Rain-Sensing Wipers",
            Self::DoorLockMode => "Auto Door Lock Mode",
            Self::HudBrightness => "HUD Brightness",
            Self::HudTilt => "HUD Tilt",
        }
    }

    /// True for settings that physically require an Active Driving Display (ADD HUD).
    pub const fn requires_hud(self) -> bool {
        matches!(self, Self::HudHeight | Self::HudBrightness | Self::HudTilt)
    }

    pub const fn value_spec(self) -> SettingValueSpec {
        match self {
            Self::WalkAwayLock | Self::ThreeBlinkTurnSignal | Self::RainSensingWipers => {
                SettingValueSpec::Bool
            }
            Self::AutoHeadlightSensitivity => SettingValueSpec::IntRange { min: 1, max: 5 },
            Self::InteriorLightTimeoutSec => SettingValueSpec::IntRange { min: 0, max: 60 },
            Self::AutoRelockTimeSec => SettingValueSpec::IntRange { min: 30, max: 90 },
            Self::DoorLockMode => SettingValueSpec::IntRange { min: 0, max: 4 },
            Self::HudHeight => SettingValueSpec::IntRange { min: -15, max: 15 },
            Self::HudBrightness => SettingValueSpec::IntRange { min: -20, max: 20 },
            Self::HudTilt => SettingValueSpec::IntRange { min: -5, max: 5 },
        }
    }

    pub const fn default_value(self) -> VehicleSettingValue {
        match self {
            Self::WalkAwayLock => VehicleSettingValue::Bool(false),
            Self::ThreeBlinkTurnSignal | Self::RainSensingWipers => VehicleSettingValue::Bool(true),
            Self::AutoHeadlightSensitivity => VehicleSettingValue::Int(3),
            Self::InteriorLightTimeoutSec => VehicleSettingValue::Int(15),
            Self::AutoRelockTimeSec => VehicleSettingValue::Int(60),
            Self::DoorLockMode => VehicleSettingValue::Int(1),
            Self::HudHeight | Self::HudBrightness | Self::HudTilt => VehicleSettingValue::Int(0),
        }
    }

    /// Validate that `value` matches this key's expected type and inclusive bounds.
    pub fn validate_value(self, value: &VehicleSettingValue) -> Result<(), HalError> {
        match (self.value_spec(), value) {
            (SettingValueSpec::Bool, VehicleSettingValue::Bool(_)) => Ok(()),
            (SettingValueSpec::IntRange { min, max }, VehicleSettingValue::Int(v)) => {
                if *v >= min && *v <= max {
                    Ok(())
                } else {
                    Err(HalError(format!(
                        "vehicle setting '{}' value {v} out of allowed range {min}..={max}",
                        self.as_str()
                    )))
                }
            }
            (SettingValueSpec::Bool, VehicleSettingValue::Int(_)) => Err(HalError(format!(
                "vehicle setting '{}' expects Bool, got Int",
                self.as_str()
            ))),
            (SettingValueSpec::IntRange { .. }, VehicleSettingValue::Bool(_)) => {
                Err(HalError(format!(
                    "vehicle setting '{}' expects Int, got Bool",
                    self.as_str()
                )))
            }
        }
    }

    pub const fn descriptor(
        self,
        support: CapabilitySupport,
        live_tx_enabled: bool,
    ) -> VehicleSettingDescriptor {
        VehicleSettingDescriptor {
            key: self,
            support,
            value_spec: self.value_spec(),
            default_value: self.default_value(),
            live_tx_enabled,
        }
    }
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
            HalEnvelope::event(
                105,
                CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_450 }),
            ),
            HalEnvelope::event(106, CarEvent::Power(PowerEvent::DoorUnlockWake)),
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

    #[test]
    fn audio_stream_priority_and_rds_backlight_helpers() {
        assert!(AudioStream::Telephony.priority() > AudioStream::Voice.priority());
        assert!(AudioStream::Voice.priority() > AudioStream::Navigation.priority());
        assert!(AudioStream::Navigation.priority() > AudioStream::Media.priority());
        assert!(AudioStream::Media.allows_user_mute());
        assert!(!AudioStream::Navigation.allows_user_mute());
        assert!(!AudioStream::Telephony.allows_user_mute());

        assert_eq!(rbds_pty_name(14), "Jazz");
        assert_eq!(rbds_pty_name(22), "Public");
        assert_eq!(rbds_pty_name(31), "Emergency");
        assert_eq!(AutoScreenOffTimeout::Off.as_ms(), None);
        assert_eq!(AutoScreenOffTimeout::Sec30.as_ms(), Some(30_000));

        let rds = RdsMetadata {
            pi_code: Some(0x8A12),
            ps_name: Some("WORT".into()),
            radio_text: Some("Miles Davis - So What".into()),
            pty_code: 14,
            pty_label: Some(rbds_pty_name(14).into()),
            stereo: true,
            tp: true,
            ta: false,
            hd_subchannel: Some(1),
        };
        let json = serde_json::to_string(&rds).unwrap();
        let back: RdsMetadata = serde_json::from_str(&json).unwrap();
        assert_eq!(rds, back);
    }

    #[test]
    fn capabilities_fail_closed_deserialization_and_kodo_rule05_filtering() {
        // Legacy HalCapabilities JSON without new capability fields MUST default fail-closed.
        let legacy_json = r#"{
            "v": 1,
            "ts_ms": 42,
            "hello": {
                "board_id": "legacy-board",
                "has_backup_camera": true,
                "has_mfi_coprocessor": true,
                "has_hud": true,
                "has_commander_knob": true,
                "display_width": 800,
                "display_height": 480
            }
        }"#;
        let parsed = HalEnvelope::from_ndjson_line(legacy_json).unwrap();
        let HalMessage::Hello(caps) = parsed.body else {
            panic!("expected Hello message");
        };
        assert_eq!(caps.hud_support, CapabilitySupport::Unsupported);
        assert!(!caps.hud_live_tx_enabled);
        assert!(!caps.supports_verified_hud());
        assert_eq!(caps.visible_audio_eq().count(), 0);
        assert_eq!(caps.visible_vehicle_settings().count(), 0);

        // Capability filtering exposes ONLY Verified items in visible_* iterators.
        let rich = HalCapabilities {
            board_id: "test-board".into(),
            has_backup_camera: true,
            has_mfi_coprocessor: true,
            has_hud: true,
            has_commander_knob: true,
            display_width: 800,
            display_height: 480,
            hud_support: CapabilitySupport::OptInExperimental,
            hud_live_tx_enabled: true,
            supported_audio_eq: vec![
                AudioEqParam::Bass.descriptor(CapabilitySupport::Verified, true),
                AudioEqParam::Centerpoint.descriptor(CapabilitySupport::Unsupported, false),
                AudioEqParam::SpeedVolume.descriptor(CapabilitySupport::OptInExperimental, true),
            ],
            supported_vehicle_settings: vec![
                VehicleSettingKey::WalkAwayLock
                    .descriptor(CapabilitySupport::OptInExperimental, true),
                VehicleSettingKey::HudHeight.descriptor(CapabilitySupport::Unsupported, false),
            ],
        };
        assert!(!rich.supports_verified_hud());
        let visible_eq: Vec<_> = rich.visible_audio_eq().map(|d| d.param).collect();
        assert_eq!(visible_eq, vec![AudioEqParam::Bass]);
        let exp_eq: Vec<_> = rich.experimental_audio_eq().map(|d| d.param).collect();
        assert_eq!(exp_eq, vec![AudioEqParam::SpeedVolume]);
        assert_eq!(rich.visible_vehicle_settings().count(), 0);
        let exp_settings: Vec<_> = rich.experimental_vehicle_settings().map(|d| d.key).collect();
        assert_eq!(exp_settings, vec![VehicleSettingKey::WalkAwayLock]);
    }

    #[test]
    fn audio_eq_and_vehicle_setting_validation_and_ndjson_roundtrip() {
        for param in AudioEqParam::ALL {
            assert!(param.min_value() <= param.default_value());
            assert!(param.default_value() <= param.max_value());
            assert_eq!(param.clamp(i8::MIN), param.min_value());
            assert_eq!(param.clamp(i8::MAX), param.max_value());
            assert!(!param.as_str().is_empty());
            assert!(!param.label().is_empty());
        }

        for key in VehicleSettingKey::ALL {
            assert!(key.validate_value(&key.default_value()).is_ok());
            assert!(!key.as_str().is_empty());
            assert!(!key.label().is_empty());
        }
        assert!(VehicleSettingKey::WalkAwayLock
            .validate_value(&VehicleSettingValue::Int(1))
            .is_err());
        assert!(VehicleSettingKey::AutoHeadlightSensitivity
            .validate_value(&VehicleSettingValue::Bool(true))
            .is_err());
        assert!(VehicleSettingKey::AutoHeadlightSensitivity
            .validate_value(&VehicleSettingValue::Int(6))
            .is_err());
        assert!(VehicleSettingKey::HudHeight
            .validate_value(&VehicleSettingValue::Int(-16))
            .is_err());

        let eq_cmd = HalEnvelope::command(
            200,
            CarCommand::Audio(AudioCommand::SetEqParam {
                param: AudioEqParam::Centerpoint,
                value: 1,
            }),
        );
        assert_eq!(
            HalEnvelope::from_ndjson_line(&eq_cmd.to_ndjson_line().unwrap()).unwrap(),
            eq_cmd
        );
        let eq_ev = HalEnvelope::event(
            201,
            CarEvent::Audio(AudioEvent::EqParamChanged {
                param: AudioEqParam::Bass,
                value: -3,
            }),
        );
        assert_eq!(
            HalEnvelope::from_ndjson_line(&eq_ev.to_ndjson_line().unwrap()).unwrap(),
            eq_ev
        );
    }
}
