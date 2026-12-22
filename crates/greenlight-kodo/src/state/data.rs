//! Static real-Mazda data, tone palettes, FM presets, USB track specs, Honest v1.0 Settings IA,
//! dynamic N-category Horizon Ridge math, and zero-allocation formatting helpers for Kodo Obsidian v1.3.

use core::fmt::{self, Write as _};
use core::ops::Deref;

use mzd_protocol::{
    AudioEqParam, CapabilitySupport, HalHello, VehicleSettingKey, VehicleSettingValue,
};

use super::{
    AudioStream, FmPreset, HomeItemSpec, RowText, SettingCategory, SettingKind, SettingRow,
    SettingsRowAction, TonePreset, UsbTrack,
};

/// Named Home horizon stop indices (CarPlay -> FM/USB Audio -> Offline Maps -> Vehicle -> Settings).
pub const HOME_STOP_CARPLAY: usize = 0;
pub const HOME_STOP_FM: usize = 1;
pub const HOME_STOP_MAPS: usize = 2;
pub const HOME_STOP_VEHICLE: usize = 3;
pub const HOME_STOP_SETTINGS: usize = 4;

/// 5 honest real-car native Home destinations (`CarPlay` is primary `Z=0`).
pub const HOME_ITEMS: [HomeItemSpec; 5] = [
    HomeItemSpec {
        id: "carplay",
        name: "CarPlay",
        default_main: "Wireless CarPlay",
        default_sub: "Standby",
        col_a: [0.22, 0.56, 0.42],
        col_b: [0.12, 0.30, 0.28],
    },
    HomeItemSpec {
        id: "fm",
        name: "FM Radio",
        default_main: "88.7 MHz",
        default_sub: "FM Stereo",
        col_a: [0.64, 0.46, 0.26],
        col_b: [0.34, 0.22, 0.16],
    },
    HomeItemSpec {
        id: "maps",
        name: "Maps",
        default_main: "Offline Maps",
        default_sub: "No Map Pack",
        col_a: [0.22, 0.44, 0.72],
        col_b: [0.10, 0.22, 0.42],
    },
    HomeItemSpec {
        id: "vehicle",
        name: "Vehicle",
        default_main: "i-ELOOP · Eco · Maint",
        default_sub: "Live Vehicle Telemetry",
        col_a: [0.16, 0.54, 0.56],
        col_b: [0.08, 0.28, 0.34],
    },
    HomeItemSpec {
        id: "settings",
        name: "Settings",
        default_main: "Display & Phones",
        default_sub: "Audio · Display · Phones · System",
        col_a: [0.46, 0.50, 0.58],
        col_b: [0.22, 0.26, 0.32],
    },
];

/// Two-stop atmospheric color palette (`uColA`, `uColB`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TonePalette {
    pub col_a: [f32; 3],
    pub col_b: [f32; 3],
}

pub const TONE_OBSIDIAN: TonePalette = TonePalette {
    col_a: [0.44, 0.50, 0.58],
    col_b: [0.22, 0.26, 0.34],
};

pub const TONE_TAKUMI: TonePalette = TonePalette {
    col_a: [0.56, 0.18, 0.24],
    col_b: [0.24, 0.09, 0.15],
};

/// All 3 Kodo tone presets (`Adaptive` = `None`, dynamically follows active stop/source).
pub const TONES: [(TonePreset, Option<TonePalette>); 3] = [
    (TonePreset::Adaptive, None),
    (TonePreset::Obsidian, Some(TONE_OBSIDIAN)),
    (TonePreset::Takumi, Some(TONE_TAKUMI)),
];

pub const CARPLAY_STANDBY_PALETTE: TonePalette = TonePalette {
    col_a: [0.40, 0.46, 0.54],
    col_b: [0.20, 0.24, 0.30],
};

pub const USB_AUDIO_PALETTE: TonePalette = TonePalette {
    col_a: [0.34, 0.46, 0.68],
    col_b: [0.18, 0.24, 0.42],
};

/// Returns the fixed palette for `Obsidian` / `Takumi`, or `None` for `Adaptive`.
pub const fn tone_palette(tone: TonePreset) -> Option<TonePalette> {
    match tone {
        TonePreset::Adaptive => None,
        TonePreset::Obsidian => Some(TONE_OBSIDIAN),
        TonePreset::Takumi => Some(TONE_TAKUMI),
    }
}

/// 6 default FM radio preset slots (neutral in live automotive mode: no hardcoded regional callsigns;
/// live RDS PS/PTY/RT from UART5 RS-485 `jciTds` populates station info when broadcast is decoded).
pub const FM_PRESETS: [FmPreset; 6] = [
    FmPreset {
        freq: 88.5,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.72,
        tempo: 1.4,
    },
    FmPreset {
        freq: 89.9,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.68,
        tempo: 1.2,
    },
    FmPreset {
        freq: 91.5,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.74,
        tempo: 1.1,
    },
    FmPreset {
        freq: 93.1,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.78,
        tempo: 1.6,
    },
    FmPreset {
        freq: 95.5,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.80,
        tempo: 1.7,
    },
    FmPreset {
        freq: 102.7,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.76,
        tempo: 1.5,
    },
];

/// Static spec for desktop simulator / preview USB tracks (never loaded by `KodoEngine::new_live()`!).
#[derive(Debug, Clone, Copy)]
pub struct UsbTrackSpec {
    pub title: &'static str,
    pub artist: &'static str,
    pub album: &'static str,
    pub fmt: &'static str,
    pub dur_s: f32,
    pub pos_s: f32,
    pub energy: f32,
    pub tempo: f32,
}

impl UsbTrackSpec {
    pub fn to_track(self) -> UsbTrack {
        UsbTrack::new(
            self.title,
            self.artist,
            self.album,
            self.fmt,
            self.dur_s,
            self.pos_s,
            self.energy,
            self.tempo,
        )
    }
}

/// Optional preview/simulator sample tracks (used by `KodoEngine::new()` desktop sim;
/// `KodoEngine::new_live()` strictly boots with 0 tracks until real mounted USB media is scanned).
pub const USB_TRACKS: [UsbTrackSpec; 4] = [
    UsbTrackSpec {
        title: "Awake",
        artist: "Tycho",
        album: "Awake (2014)",
        fmt: "24-BIT · FLAC",
        dur_s: 283.0,
        pos_s: 134.0,
        energy: 0.88,
        tempo: 1.65,
    },
    UsbTrackSpec {
        title: "Midnight City",
        artist: "M83",
        album: "Hurry Up, We're Dreaming",
        fmt: "24-BIT · FLAC",
        dur_s: 243.0,
        pos_s: 68.0,
        energy: 1.02,
        tempo: 2.10,
    },
    UsbTrackSpec {
        title: "Time",
        artist: "Hans Zimmer",
        album: "Inception OST",
        fmt: "24-BIT · ALAC",
        dur_s: 275.0,
        pos_s: 112.0,
        energy: 0.72,
        tempo: 0.95,
    },
    UsbTrackSpec {
        title: "Instant Crush",
        artist: "Daft Punk",
        album: "Random Access Memories",
        fmt: "24-BIT · FLAC",
        dur_s: 337.0,
        pos_s: 95.0,
        energy: 0.95,
        tempo: 1.95,
    },
];

// ============================================================================
// HONEST v1.0 4-CATEGORY SETTINGS IA (#28 & #29 — 100% REAL WIRED CONTROLS)
// ============================================================================

/// Named Settings category indices for default 4-tab `greenlight-daemon` wiring (#1, #2, #28, #29).
pub const CAT_AUDIO: usize = 0;
pub const CAT_DISPLAY: usize = 1;
pub const CAT_CARPLAY: usize = 2;
pub const CAT_SYSTEM: usize = 3;

/// Stable semantic identity for every Settings category (invariant across 4-tab vs 5-tab layouts).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SettingCategoryId {
    Audio,
    /// Dynamically shown ONLY when >=1 verified ADD HUD or BCM vehicle capability is live (`#31`).
    Vehicle,
    Display,
    CarPlay,
    System,
}

impl SettingCategoryId {
    pub const fn title(self) -> &'static str {
        match self {
            Self::Audio => "Audio",
            Self::Vehicle => "Vehicle",
            Self::Display => "Display",
            Self::CarPlay => "Phones",
            Self::System => "System",
        }
    }
}

/// OEM-aligned Mazda3 `Settings -> Vehicle` sub-groups mapped 1:1 onto `NavRoute::SettingsGroup(u8)`.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum VehicleSettingsGroup {
    ActiveDrivingDisplay = 0,
    Safety = 1,
    DoorLocks = 2,
    Lighting = 3,
    TurnSignalsAndWipers = 4,
}

impl VehicleSettingsGroup {
    pub const COUNT: usize = 5;
    pub const ALL: [Self; Self::COUNT] = [
        Self::ActiveDrivingDisplay,
        Self::Safety,
        Self::DoorLocks,
        Self::Lighting,
        Self::TurnSignalsAndWipers,
    ];

    #[inline]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    #[inline]
    pub const fn index(self) -> usize {
        self as usize
    }

    #[inline]
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::ActiveDrivingDisplay),
            1 => Some(Self::Safety),
            2 => Some(Self::DoorLocks),
            3 => Some(Self::Lighting),
            4 => Some(Self::TurnSignalsAndWipers),
            _ => None,
        }
    }

    #[inline]
    pub const fn title(self) -> &'static str {
        match self {
            Self::ActiveDrivingDisplay => "Active Driving Display",
            Self::Safety => "Safety",
            Self::DoorLocks => "Door Locks",
            Self::Lighting => "Lighting",
            Self::TurnSignalsAndWipers => "Turn Signals & Wipers",
        }
    }

    /// Ordered canonical Mazda OEM [`VehicleSettingKey`] members belonging to this sub-group.
    #[inline]
    pub const fn keys(self) -> &'static [VehicleSettingKey] {
        match self {
            Self::ActiveDrivingDisplay => &[
                VehicleSettingKey::HudActive,
                VehicleSettingKey::HudHeight,
                VehicleSettingKey::HudBrightness,
                VehicleSettingKey::HudAutoBrightness,
                VehicleSettingKey::HudCalibration,
                VehicleSettingKey::HudTilt,
            ],
            Self::Safety => &[
                VehicleSettingKey::BsmEnabled,
                VehicleSettingKey::BsmVolume,
                VehicleSettingKey::LdwsAlertSound,
                VehicleSettingKey::LdwsVolume,
            ],
            Self::DoorLocks => &[
                VehicleSettingKey::WalkAwayLock,
                VehicleSettingKey::DoorLockMode,
                VehicleSettingKey::AutoRelockTimeSec,
                VehicleSettingKey::KeylessUnlockMode,
                VehicleSettingKey::KeylessBeepVolume,
            ],
            Self::Lighting => &[
                VehicleSettingKey::AutoHeadlightSensitivity,
                VehicleSettingKey::HeadlightOffTimerSec,
                VehicleSettingKey::HighBeamControl,
                VehicleSettingKey::AfsEnabled,
                VehicleSettingKey::DrlEnabled,
                VehicleSettingKey::ComingHomeLightSec,
                VehicleSettingKey::LeavingHomeLight,
                VehicleSettingKey::HeadlightOnWarningVol,
                VehicleSettingKey::InteriorLightTimeoutSec,
                VehicleSettingKey::InteriorLightDoorOpenMin,
            ],
            Self::TurnSignalsAndWipers => &[
                VehicleSettingKey::ThreeBlinkTurnSignal,
                VehicleSettingKey::TurnSignalVolume,
                VehicleSettingKey::RainSensingWipers,
            ],
        }
    }

    /// Returns the OEM [`VehicleSettingsGroup`] owning `key`, or `None` if `key` lives in `System`
    /// (`DistanceUnitMiles`, `TempUnitFahrenheit`, `FuelTripASync`) or is `Custom`.
    #[inline]
    pub const fn for_key(key: VehicleSettingKey) -> Option<Self> {
        match key {
            VehicleSettingKey::HudActive
            | VehicleSettingKey::HudHeight
            | VehicleSettingKey::HudBrightness
            | VehicleSettingKey::HudAutoBrightness
            | VehicleSettingKey::HudCalibration
            | VehicleSettingKey::HudTilt => Some(Self::ActiveDrivingDisplay),
            VehicleSettingKey::BsmEnabled
            | VehicleSettingKey::BsmVolume
            | VehicleSettingKey::LdwsAlertSound
            | VehicleSettingKey::LdwsVolume => Some(Self::Safety),
            VehicleSettingKey::WalkAwayLock
            | VehicleSettingKey::DoorLockMode
            | VehicleSettingKey::AutoRelockTimeSec
            | VehicleSettingKey::KeylessUnlockMode
            | VehicleSettingKey::KeylessBeepVolume => Some(Self::DoorLocks),
            VehicleSettingKey::AutoHeadlightSensitivity
            | VehicleSettingKey::HeadlightOffTimerSec
            | VehicleSettingKey::HighBeamControl
            | VehicleSettingKey::AfsEnabled
            | VehicleSettingKey::DrlEnabled
            | VehicleSettingKey::ComingHomeLightSec
            | VehicleSettingKey::LeavingHomeLight
            | VehicleSettingKey::HeadlightOnWarningVol
            | VehicleSettingKey::InteriorLightTimeoutSec
            | VehicleSettingKey::InteriorLightDoorOpenMin => Some(Self::Lighting),
            VehicleSettingKey::ThreeBlinkTurnSignal
            | VehicleSettingKey::TurnSignalVolume
            | VehicleSettingKey::RainSensingWipers => Some(Self::TurnSignalsAndWipers),
            VehicleSettingKey::DistanceUnitMiles
            | VehicleSettingKey::TempUnitFahrenheit
            | VehicleSettingKey::FuelTripASync
            | VehicleSettingKey::Custom => None,
        }
    }
}

/// OEM regional/cluster settings placed cleanly at the top of `Settings -> System` (Wave 32B).
pub const SYSTEM_BCM_UI_ORDER: [VehicleSettingKey; 3] = [
    VehicleSettingKey::DistanceUnitMiles,
    VehicleSettingKey::TempUnitFahrenheit,
    VehicleSettingKey::FuelTripASync,
];

/// Stable semantic identity for every static and capability-gated Settings row (`#29`, `#31`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SettingRowId {
    // Audio (core v1.0)
    AudioNavDucking,
    AudioStartupVolCap,
    // Audio (capability-gated verified VBS_AM EQ)
    AudioEq(AudioEqParam),
    // Vehicle (OEM group entry row on grouped Vehicle root, Wave 32B)
    VehicleGroup(VehicleSettingsGroup),
    // Vehicle / System regional (capability-gated verified ADD HUD & BCM)
    VehicleSetting(VehicleSettingKey),
    VehicleHudBrightnessPercent,
    // Display (core v1.0)
    DisplayIllumination,
    DisplayNightTrim,
    DisplayAutoScreenOff,
    DisplayWakeForNav,
    DisplayAudioBreath,
    DisplayTimeFormat,
    DisplayTimezone,
    // Phones (core v1.0)
    CarPlayCommanderHome,
    CarPlayPairNew,
    CarPlayPairedDevice(usize),
    CarPlayStatus,
    CarPlayClearPairings,
    // System (core v1.0 + capability-gated USB Key & Amplifier rows, #31/#55)
    SystemUsbKey,
    SystemBootOptions,
    SystemRebootStock,
    SystemAmplifier,
    SystemStorage,
    SystemOsVersion,
    SystemVipLink,
}

impl SettingRowId {
    /// Map legacy v1.0 canonical `(cat_idx, row_idx)` coordinates onto a stable [`SettingRowId`].
    pub const fn from_canonical(cat_idx: usize, row_idx: usize) -> Option<Self> {
        match (cat_idx, row_idx) {
            (CAT_AUDIO, AUDIO_ROW_NAV_DUCKING) => Some(Self::AudioNavDucking),
            (CAT_AUDIO, AUDIO_ROW_STARTUP_VOL_CAP) => Some(Self::AudioStartupVolCap),
            (CAT_DISPLAY, DISPLAY_ROW_ILLUMINATION) => Some(Self::DisplayIllumination),
            (CAT_DISPLAY, DISPLAY_ROW_NIGHT_TRIM) => Some(Self::DisplayNightTrim),
            (CAT_DISPLAY, DISPLAY_ROW_AUTO_SCREEN_OFF) => Some(Self::DisplayAutoScreenOff),
            (CAT_DISPLAY, DISPLAY_ROW_WAKE_FOR_NAV) => Some(Self::DisplayWakeForNav),
            (CAT_DISPLAY, DISPLAY_ROW_AUDIO_BREATH) => Some(Self::DisplayAudioBreath),
            (CAT_DISPLAY, DISPLAY_ROW_TIME_FORMAT) => Some(Self::DisplayTimeFormat),
            (CAT_DISPLAY, DISPLAY_ROW_TIMEZONE) => Some(Self::DisplayTimezone),
            (CAT_CARPLAY, CARPLAY_ROW_PAIR_NEW) => Some(Self::CarPlayPairNew),
            (CAT_CARPLAY, CARPLAY_ROW_COMMANDER_HOME) => Some(Self::CarPlayCommanderHome),
            (CAT_CARPLAY, CARPLAY_ROW_CLEAR_PAIRINGS) => Some(Self::CarPlayClearPairings),
            (CAT_SYSTEM, SYSTEM_ROW_BOOT_OPTIONS) => Some(Self::SystemBootOptions),
            (CAT_SYSTEM, SYSTEM_ROW_STORAGE) => Some(Self::SystemStorage),
            (CAT_SYSTEM, SYSTEM_ROW_OS_VERSION) => Some(Self::SystemOsVersion),
            (CAT_SYSTEM, SYSTEM_ROW_VIP_LINK) => Some(Self::SystemVipLink),
            _ => None,
        }
    }

    /// Map a core v1.0 [`SettingRowId`] back to its canonical `(cat_idx, row_idx)` for
    /// backward-compatible `KodoAction::SettingChanged` emission even under 5-tab/EQ layouts.
    pub const fn to_canonical(self) -> Option<(usize, usize)> {
        match self {
            Self::AudioNavDucking => Some((CAT_AUDIO, AUDIO_ROW_NAV_DUCKING)),
            Self::AudioStartupVolCap => Some((CAT_AUDIO, AUDIO_ROW_STARTUP_VOL_CAP)),
            Self::DisplayIllumination => Some((CAT_DISPLAY, DISPLAY_ROW_ILLUMINATION)),
            Self::DisplayNightTrim => Some((CAT_DISPLAY, DISPLAY_ROW_NIGHT_TRIM)),
            Self::DisplayAutoScreenOff => Some((CAT_DISPLAY, DISPLAY_ROW_AUTO_SCREEN_OFF)),
            Self::DisplayWakeForNav => Some((CAT_DISPLAY, DISPLAY_ROW_WAKE_FOR_NAV)),
            Self::DisplayAudioBreath => Some((CAT_DISPLAY, DISPLAY_ROW_AUDIO_BREATH)),
            Self::DisplayTimeFormat => Some((CAT_DISPLAY, DISPLAY_ROW_TIME_FORMAT)),
            Self::DisplayTimezone => Some((CAT_DISPLAY, DISPLAY_ROW_TIMEZONE)),
            Self::CarPlayPairNew => Some((CAT_CARPLAY, CARPLAY_ROW_PAIR_NEW)),
            Self::CarPlayCommanderHome => Some((CAT_CARPLAY, CARPLAY_ROW_COMMANDER_HOME)),
            Self::CarPlayClearPairings => Some((CAT_CARPLAY, CARPLAY_ROW_CLEAR_PAIRINGS)),
            Self::SystemBootOptions | Self::SystemRebootStock => {
                Some((CAT_SYSTEM, SYSTEM_ROW_BOOT_OPTIONS))
            }
            Self::SystemStorage => Some((CAT_SYSTEM, SYSTEM_ROW_STORAGE)),
            Self::SystemOsVersion => Some((CAT_SYSTEM, SYSTEM_ROW_OS_VERSION)),
            Self::SystemVipLink => Some((CAT_SYSTEM, SYSTEM_ROW_VIP_LINK)),
            _ => None,
        }
    }
}

/// Glanceable Kodo Rule 05 display formatter for inline [`SettingKind::Slider`] values (`#31`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SliderFormat {
    /// Signed integer (`"-6"`, `"0"`, `"+6"`), with optional `unit`.
    Signed,
    /// Front/rear speaker fade (`"R8".."R1"`, `"Center"`, `"F1".."F8"`).
    Fade,
    /// Left/right speaker balance (`"L8".."L1"`, `"Center"`, `"R1".."R8"`).
    Balance,
    /// Unipolar level where `0` displays `"Off"` (`"Off"`, `"1".."7"`).
    ZeroOff,
    /// Unsigned value with optional `unit` (`"0%".."100%"`).
    Unsigned,
}

/// Driver-expected Audio tab order for verified `VBS_AM` EQ controls (`#31` Track 3).
pub const AUDIO_EQ_UI_ORDER: [AudioEqParam; 7] = [
    AudioEqParam::Bass,
    AudioEqParam::Treble,
    AudioEqParam::Fade,
    AudioEqParam::Balance,
    AudioEqParam::Centerpoint,
    AudioEqParam::Audiopilot,
    AudioEqParam::SpeedVolume,
];

/// Total number of typed Mazda Gen-1 BCM / ADD HUD / cluster `VehicleSettingKey` slots (`1..=31`).
pub const VEHICLE_BCM_COUNT: usize = 31;

/// Driver-expected Vehicle tab order across all 31 typed Mazda ADD HUD, Locks, Lighting,
/// Turn/Safety, and Cluster Unit settings (Wave 29 `mzd-kit @ cb94a6c` parity).
pub const VEHICLE_BCM_UI_ORDER: [VehicleSettingKey; VEHICLE_BCM_COUNT] = [
    // Active Driving Display (ADD HUD)
    VehicleSettingKey::HudActive,
    VehicleSettingKey::HudHeight,
    VehicleSettingKey::HudBrightness,
    VehicleSettingKey::HudAutoBrightness,
    VehicleSettingKey::HudCalibration,
    VehicleSettingKey::HudTilt,
    // Door Locks & Keyless Entry
    VehicleSettingKey::DoorLockMode,
    VehicleSettingKey::WalkAwayLock,
    VehicleSettingKey::AutoRelockTimeSec,
    VehicleSettingKey::KeylessUnlockMode,
    VehicleSettingKey::KeylessBeepVolume,
    // Exterior & Interior Lighting
    VehicleSettingKey::AutoHeadlightSensitivity,
    VehicleSettingKey::HeadlightOffTimerSec,
    VehicleSettingKey::HeadlightOnWarningVol,
    VehicleSettingKey::HighBeamControl,
    VehicleSettingKey::DrlEnabled,
    VehicleSettingKey::ComingHomeLightSec,
    VehicleSettingKey::LeavingHomeLight,
    VehicleSettingKey::AfsEnabled,
    VehicleSettingKey::InteriorLightTimeoutSec,
    VehicleSettingKey::InteriorLightDoorOpenMin,
    // Wipers, Turn Signals & Driver Assistance
    VehicleSettingKey::RainSensingWipers,
    VehicleSettingKey::ThreeBlinkTurnSignal,
    VehicleSettingKey::TurnSignalVolume,
    VehicleSettingKey::BsmEnabled,
    VehicleSettingKey::BsmVolume,
    VehicleSettingKey::LdwsAlertSound,
    VehicleSettingKey::LdwsVolume,
    // Fuel Economy & Cluster Units
    VehicleSettingKey::FuelTripASync,
    VehicleSettingKey::DistanceUnitMiles,
    VehicleSettingKey::TempUnitFahrenheit,
];

pub const BCM_HEADLIGHT_SENS_OPTIONS: &[&str] = &["Darkest", "Dark", "Medium", "Light", "Lightest"];
pub const BCM_DOOR_LOCK_OPTIONS: &[&str] = &[
    "Off",
    "Driving",
    "Driving / IGN Off",
    "Shift from P",
    "Shift P / Unlock P",
    "Driving / Unlock P",
];
pub const BCM_AUTO_RELOCK_OPTIONS: &[&str] = &["30s", "60s", "90s"];
pub const BCM_AUTO_RELOCK_VALUES: [i32; 3] = [30, 60, 90];
pub const BCM_INTERIOR_LIGHT_OPTIONS: &[&str] = &["7.5s", "15s", "30s", "60s"];
pub const BCM_INTERIOR_LIGHT_VALUES: [i32; 4] = [7, 15, 30, 60];
pub const BCM_INTERIOR_DOOR_OPEN_OPTIONS: &[&str] = &["10 min", "30 min", "60 min"];
pub const BCM_INTERIOR_DOOR_OPEN_VALUES: [i32; 3] = [10, 30, 60];
pub const BCM_HEADLIGHT_TIMER_OPTIONS: &[&str] = &["Off", "30s", "60s", "90s", "120s"];
pub const BCM_HEADLIGHT_TIMER_VALUES: [i32; 5] = [0, 30, 60, 90, 120];
pub const BCM_KEYLESS_UNLOCK_OPTIONS: &[&str] = &["All Doors", "Driver Once"];
pub const BCM_KEYLESS_BEEP_OPTIONS: &[&str] = &["Off", "Low", "Medium", "High"];
pub const BCM_TURN_VOL_OPTIONS: &[&str] = &["Low", "High"];
pub const BCM_VOL_OFF_LOW_HIGH_OPTIONS: &[&str] = &["Off", "Low", "High"];
pub const BCM_LDWS_SOUND_OPTIONS: &[&str] = &["Beep", "Rumble", "Vibrate"];
pub const BCM_LDWS_VOL_OPTIONS: &[&str] = &["Low", "Medium", "High"];
pub const BCM_DISTANCE_UNIT_OPTIONS: &[&str] = &["km", "miles"];
pub const BCM_TEMP_UNIT_OPTIONS: &[&str] = &["°C", "°F"];

pub const fn audio_eq_param_slot(param: AudioEqParam) -> usize {
    match param {
        AudioEqParam::Bass => 0,
        AudioEqParam::Treble => 1,
        AudioEqParam::Fade => 2,
        AudioEqParam::Balance => 3,
        AudioEqParam::SpeedVolume => 4,
        AudioEqParam::Centerpoint => 5,
        AudioEqParam::Audiopilot => 6,
    }
}

pub const fn audio_eq_bounds(param: AudioEqParam) -> (i8, i8) {
    match param {
        AudioEqParam::Bass | AudioEqParam::Treble => (-6, 6),
        AudioEqParam::Fade | AudioEqParam::Balance => (-8, 8),
        AudioEqParam::SpeedVolume => (0, 7),
        AudioEqParam::Centerpoint | AudioEqParam::Audiopilot => (0, 1),
    }
}

pub const fn audio_eq_clamp(param: AudioEqParam, value: i8) -> i8 {
    let (min, max) = audio_eq_bounds(param);
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

pub const fn audio_eq_ui_label(param: AudioEqParam) -> &'static str {
    match param {
        AudioEqParam::Bass => "Bass",
        AudioEqParam::Treble => "Treble",
        AudioEqParam::Fade => "Fade",
        AudioEqParam::Balance => "Balance",
        AudioEqParam::SpeedVolume => "Speed Volume",
        AudioEqParam::Centerpoint => "Centerpoint",
        AudioEqParam::Audiopilot => "AudioPilot",
    }
}

pub const fn vehicle_setting_key_slot(key: VehicleSettingKey) -> Option<usize> {
    match key {
        VehicleSettingKey::WalkAwayLock => Some(0),
        VehicleSettingKey::ThreeBlinkTurnSignal => Some(1),
        VehicleSettingKey::AutoHeadlightSensitivity => Some(2),
        VehicleSettingKey::HudHeight => Some(3),
        VehicleSettingKey::InteriorLightTimeoutSec => Some(4),
        VehicleSettingKey::AutoRelockTimeSec => Some(5),
        VehicleSettingKey::RainSensingWipers => Some(6),
        VehicleSettingKey::DoorLockMode => Some(7),
        VehicleSettingKey::HudBrightness => Some(8),
        VehicleSettingKey::HudTilt => Some(9),
        VehicleSettingKey::InteriorLightDoorOpenMin => Some(10),
        VehicleSettingKey::HeadlightOffTimerSec => Some(11),
        VehicleSettingKey::KeylessUnlockMode => Some(12),
        VehicleSettingKey::KeylessBeepVolume => Some(13),
        VehicleSettingKey::TurnSignalVolume => Some(14),
        VehicleSettingKey::HeadlightOnWarningVol => Some(15),
        VehicleSettingKey::BsmVolume => Some(16),
        VehicleSettingKey::BsmEnabled => Some(17),
        VehicleSettingKey::FuelTripASync => Some(18),
        VehicleSettingKey::HighBeamControl => Some(19),
        VehicleSettingKey::LdwsAlertSound => Some(20),
        VehicleSettingKey::LdwsVolume => Some(21),
        VehicleSettingKey::HudActive => Some(22),
        VehicleSettingKey::HudAutoBrightness => Some(23),
        VehicleSettingKey::HudCalibration => Some(24),
        VehicleSettingKey::DistanceUnitMiles => Some(25),
        VehicleSettingKey::TempUnitFahrenheit => Some(26),
        VehicleSettingKey::DrlEnabled => Some(27),
        VehicleSettingKey::ComingHomeLightSec => Some(28),
        VehicleSettingKey::LeavingHomeLight => Some(29),
        VehicleSettingKey::AfsEnabled => Some(30),
        VehicleSettingKey::Custom => None,
    }
}

pub const fn vehicle_setting_default_i32(key: VehicleSettingKey) -> i32 {
    match key {
        VehicleSettingKey::WalkAwayLock
        | VehicleSettingKey::KeylessUnlockMode
        | VehicleSettingKey::FuelTripASync
        | VehicleSettingKey::LdwsAlertSound
        | VehicleSettingKey::ComingHomeLightSec
        | VehicleSettingKey::LeavingHomeLight
        | VehicleSettingKey::HudHeight
        | VehicleSettingKey::HudBrightness
        | VehicleSettingKey::HudTilt
        | VehicleSettingKey::HudCalibration
        | VehicleSettingKey::Custom => 0,
        VehicleSettingKey::ThreeBlinkTurnSignal
        | VehicleSettingKey::RainSensingWipers
        | VehicleSettingKey::DoorLockMode
        | VehicleSettingKey::TurnSignalVolume
        | VehicleSettingKey::HeadlightOnWarningVol
        | VehicleSettingKey::BsmVolume
        | VehicleSettingKey::BsmEnabled
        | VehicleSettingKey::HighBeamControl
        | VehicleSettingKey::LdwsVolume
        | VehicleSettingKey::HudActive
        | VehicleSettingKey::HudAutoBrightness
        | VehicleSettingKey::DistanceUnitMiles
        | VehicleSettingKey::TempUnitFahrenheit
        | VehicleSettingKey::DrlEnabled
        | VehicleSettingKey::AfsEnabled => 1,
        VehicleSettingKey::KeylessBeepVolume => 2,
        VehicleSettingKey::AutoHeadlightSensitivity => 3,
        VehicleSettingKey::InteriorLightTimeoutSec => 15,
        VehicleSettingKey::InteriorLightDoorOpenMin => 30,
        VehicleSettingKey::HeadlightOffTimerSec => 30,
        VehicleSettingKey::AutoRelockTimeSec => 60,
    }
}

/// Concise Kodo Rule 05 display label for each OEM vehicle setting key.
pub const fn vehicle_setting_ui_label(key: VehicleSettingKey) -> &'static str {
    match key {
        VehicleSettingKey::HudActive => "HUD Display",
        VehicleSettingKey::HudHeight => "HUD Height",
        VehicleSettingKey::HudBrightness => "HUD Brightness",
        VehicleSettingKey::HudAutoBrightness => "HUD Auto Bright.",
        VehicleSettingKey::HudCalibration => "HUD Brightness Cal.",
        VehicleSettingKey::HudTilt => "HUD Tilt",
        VehicleSettingKey::WalkAwayLock => "Walk-Away Lock",
        VehicleSettingKey::DoorLockMode => "Door Lock Mode",
        VehicleSettingKey::AutoRelockTimeSec => "Auto Relock",
        VehicleSettingKey::KeylessUnlockMode => "Unlock Mode",
        VehicleSettingKey::KeylessBeepVolume => "Keyless Beep",
        VehicleSettingKey::ThreeBlinkTurnSignal => "3-Blink Signal",
        VehicleSettingKey::TurnSignalVolume => "Turn Signal Vol.",
        VehicleSettingKey::RainSensingWipers => "Rain Wipers",
        VehicleSettingKey::AutoHeadlightSensitivity => "Headlight Sens.",
        VehicleSettingKey::HeadlightOffTimerSec => "Headlight Off",
        VehicleSettingKey::HeadlightOnWarningVol => "Lights-On Warn.",
        VehicleSettingKey::HighBeamControl => "High Beam Control",
        VehicleSettingKey::DrlEnabled => "Daytime Lights",
        VehicleSettingKey::ComingHomeLightSec => "Coming Home",
        VehicleSettingKey::LeavingHomeLight => "Leaving Home Light",
        VehicleSettingKey::AfsEnabled => "Adaptive Headlights",
        VehicleSettingKey::InteriorLightTimeoutSec => "Interior Light",
        VehicleSettingKey::InteriorLightDoorOpenMin => "Door-Open Light",
        VehicleSettingKey::BsmEnabled => "Blind Spot Mon.",
        VehicleSettingKey::BsmVolume => "Blind Spot Vol.",
        VehicleSettingKey::LdwsAlertSound => "Lane Warn. Sound",
        VehicleSettingKey::LdwsVolume => "Lane Warn. Vol.",
        VehicleSettingKey::FuelTripASync => "Sync Avg Fuel & Trip A",
        VehicleSettingKey::DistanceUnitMiles => "Distance Units",
        VehicleSettingKey::TempUnitFahrenheit => "Temperature Units",
        VehicleSettingKey::Custom => "Custom",
    }
}

fn nearest_bucket_index(val: i32, table: &[i32]) -> usize {
    let mut best_i = 0usize;
    let mut best_d = i32::MAX;
    for (i, &entry) in table.iter().enumerate() {
        let d = (val - entry).abs();
        if d < best_d {
            best_d = d;
            best_i = i;
        }
    }
    best_i
}

/// Convert a Kodo Cycle option index back to its wire [`VehicleSettingValue`], using canonical
/// [`VehicleSettingKey::discrete_values`] from `mzd-protocol` for non-contiguous BCM timers.
pub fn vehicle_setting_cycle_to_value(
    key: VehicleSettingKey,
    idx: usize,
) -> Option<VehicleSettingValue> {
    if let Some(vals) = key.discrete_values() {
        return Some(VehicleSettingValue::Int(
            vals[idx.min(vals.len().saturating_sub(1))],
        ));
    }
    match key {
        VehicleSettingKey::AutoHeadlightSensitivity => {
            Some(VehicleSettingValue::Int((idx.min(4) as i32) + 1))
        }
        VehicleSettingKey::DoorLockMode => Some(VehicleSettingValue::Int(idx.min(5) as i32)),
        VehicleSettingKey::KeylessUnlockMode | VehicleSettingKey::TurnSignalVolume => {
            Some(VehicleSettingValue::Int(idx.min(1) as i32))
        }
        VehicleSettingKey::KeylessBeepVolume => Some(VehicleSettingValue::Int(idx.min(3) as i32)),
        VehicleSettingKey::HeadlightOnWarningVol
        | VehicleSettingKey::BsmVolume
        | VehicleSettingKey::LdwsAlertSound
        | VehicleSettingKey::LdwsVolume => Some(VehicleSettingValue::Int(idx.min(2) as i32)),
        VehicleSettingKey::DistanceUnitMiles | VehicleSettingKey::TempUnitFahrenheit => {
            Some(VehicleSettingValue::Bool(idx != 0))
        }
        _ => None,
    }
}

/// Fixed-size, zero-allocation Layer-2 snapshot of live-verified OEM vehicle capabilities & values
/// (`#31` Track 3, Wave 29 31-key parity). Strictly obeys Kodo Rule 05: ONLY controls reporting
/// `CapabilitySupport::Verified && live_tx_enabled` are ever exposed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KodoVehicleState {
    pub bose_amp_present: bool,
    pub eq_verified: [bool; 7],
    pub eq_values: [i8; 7],
    pub hud_verified: bool,
    pub hud_brightness_percent: u8,
    pub bcm_verified: [bool; VEHICLE_BCM_COUNT],
    pub bcm_values: [i32; VEHICLE_BCM_COUNT],
    pub bcm_max_values: [i32; VEHICLE_BCM_COUNT],
}

impl Default for KodoVehicleState {
    fn default() -> Self {
        let mut bcm_values = [0i32; VEHICLE_BCM_COUNT];
        let mut bcm_max_values = [0i32; VEHICLE_BCM_COUNT];
        for &key in &VEHICLE_BCM_UI_ORDER {
            if let Some(slot) = vehicle_setting_key_slot(key) {
                bcm_values[slot] = vehicle_setting_default_i32(key);
                bcm_max_values[slot] = key.default_bounds().1;
            }
        }
        Self {
            bose_amp_present: false,
            eq_verified: [false; 7],
            eq_values: [0; 7],
            hud_verified: false,
            hud_brightness_percent: 60,
            bcm_verified: [false; VEHICLE_BCM_COUNT],
            bcm_values,
            bcm_max_values,
        }
    }
}

impl KodoVehicleState {
    /// Build a strictly Rule-05-compliant [`KodoVehicleState`] from Layer-1 [`HalHello`]
    /// and current hardware values. Any control whose `support != Verified` or `!live_tx`
    /// is unconditionally hidden.
    pub fn from_hal_hello(
        hello: &HalHello,
        hud_brightness_percent: u8,
        eq_value: impl Fn(AudioEqParam) -> i8,
        bcm_value: impl Fn(VehicleSettingKey) -> VehicleSettingValue,
    ) -> Self {
        let mut st = Self {
            bose_amp_present: hello.bose_amp,
            hud_verified: hello.has_hud
                && hello.hud_support == CapabilitySupport::Verified
                && hello.hud_live_tx_enabled,
            hud_brightness_percent: hud_brightness_percent.min(100),
            ..Self::default()
        };
        for &param in &AUDIO_EQ_UI_ORDER {
            if hello.is_eq_live(param) {
                let slot = audio_eq_param_slot(param);
                st.eq_verified[slot] = true;
                st.eq_values[slot] = audio_eq_clamp(param, eq_value(param));
            }
        }
        for &key in &VEHICLE_BCM_UI_ORDER {
            if hello.is_setting_live(key)
                && let Some(slot) = vehicle_setting_key_slot(key)
            {
                st.bcm_verified[slot] = true;
                let v = bcm_value(key);
                st.bcm_values[slot] = match v {
                    VehicleSettingValue::Bool(b) => i32::from(b),
                    VehicleSettingValue::Int(n) => n,
                };
            }
        }
        for desc in &hello.vehicle_settings {
            if desc.key_id == VehicleSettingKey::Custom
                && desc.support == CapabilitySupport::Verified
                && desc.live_tx
            {
                let key = VehicleSettingKey::from_key_str(&desc.key);
                if let Some(slot) = vehicle_setting_key_slot(key) {
                    st.bcm_verified[slot] = true;
                    let v = bcm_value(key);
                    st.bcm_values[slot] = match v {
                        VehicleSettingValue::Bool(b) => i32::from(b),
                        VehicleSettingValue::Int(n) => n,
                    };
                }
            }
        }
        st
    }

    pub fn has_any_eq(&self) -> bool {
        self.eq_verified.iter().any(|&v| v)
    }

    /// True strictly when >= 1 verified item belongs to the 5 OEM `Settings -> Vehicle` groups
    /// (`Active Driving Display`, `Safety`, `Door Locks`, `Lighting`, `Turn Signals & Wipers`).
    /// Regional/cluster items (`DistanceUnitMiles`, `TempUnitFahrenheit`, `FuelTripASync`) live
    /// in `Settings -> System` and NEVER force an empty `Vehicle` tab to appear!
    pub fn has_any_vehicle(&self) -> bool {
        if self.hud_verified {
            return true;
        }
        for group in VehicleSettingsGroup::ALL {
            for &key in group.keys() {
                if vehicle_setting_key_slot(key).is_some_and(|slot| self.bcm_verified[slot]) {
                    return true;
                }
            }
        }
        false
    }

    /// True when >= 1 verified regional/cluster BCM item lives at the top of `Settings -> System`.
    pub fn has_any_system_vehicle_units(&self) -> bool {
        SYSTEM_BCM_UI_ORDER
            .iter()
            .any(|&key| vehicle_setting_key_slot(key).is_some_and(|slot| self.bcm_verified[slot]))
    }

    pub fn eq_value(&self, param: AudioEqParam) -> i8 {
        self.eq_values[audio_eq_param_slot(param)]
    }

    pub fn set_eq_value(&mut self, param: AudioEqParam, value: i8) {
        self.eq_values[audio_eq_param_slot(param)] = audio_eq_clamp(param, value);
    }

    pub fn bcm_value(&self, key: VehicleSettingKey) -> i32 {
        vehicle_setting_key_slot(key).map_or(0, |slot| self.bcm_values[slot])
    }

    pub fn set_bcm_value(&mut self, key: VehicleSettingKey, value: &VehicleSettingValue) {
        if let Some(slot) = vehicle_setting_key_slot(key) {
            self.bcm_values[slot] = match *value {
                VehicleSettingValue::Bool(b) => i32::from(b),
                VehicleSettingValue::Int(n) => n,
            };
        }
    }

    /// Build a Kodo [`SettingRow`] for one verified `AudioEqParam`.
    pub fn build_audio_eq_row(&self, param: AudioEqParam) -> SettingRow {
        let val = i32::from(self.eq_value(param));
        let (min_v, max_v) = audio_eq_bounds(param);
        let kind = match param {
            AudioEqParam::Bass | AudioEqParam::Treble => SettingKind::Slider {
                val,
                step: 1,
                min: i32::from(min_v),
                max: i32::from(max_v),
                unit: "",
                format: SliderFormat::Signed,
            },
            AudioEqParam::Fade => SettingKind::Slider {
                val,
                step: 1,
                min: i32::from(min_v),
                max: i32::from(max_v),
                unit: "",
                format: SliderFormat::Fade,
            },
            AudioEqParam::Balance => SettingKind::Slider {
                val,
                step: 1,
                min: i32::from(min_v),
                max: i32::from(max_v),
                unit: "",
                format: SliderFormat::Balance,
            },
            AudioEqParam::SpeedVolume => SettingKind::Slider {
                val,
                step: 1,
                min: i32::from(min_v),
                max: i32::from(max_v),
                unit: "",
                format: SliderFormat::ZeroOff,
            },
            AudioEqParam::Centerpoint | AudioEqParam::Audiopilot => {
                SettingKind::Toggle { on: val != 0 }
            }
        };
        SettingRow {
            id: SettingRowId::AudioEq(param),
            label: RowText::Static(audio_eq_ui_label(param)),
            kind,
        }
    }

    /// Build a Kodo [`SettingRow`] for one verified `VehicleSettingKey`.
    pub fn build_vehicle_setting_row(&self, key: VehicleSettingKey) -> SettingRow {
        let raw = self.bcm_value(key);
        let kind = match key {
            VehicleSettingKey::WalkAwayLock
            | VehicleSettingKey::ThreeBlinkTurnSignal
            | VehicleSettingKey::RainSensingWipers
            | VehicleSettingKey::BsmEnabled
            | VehicleSettingKey::FuelTripASync
            | VehicleSettingKey::HighBeamControl
            | VehicleSettingKey::HudActive
            | VehicleSettingKey::HudAutoBrightness
            | VehicleSettingKey::DrlEnabled
            | VehicleSettingKey::LeavingHomeLight
            | VehicleSettingKey::AfsEnabled => SettingKind::Toggle { on: raw != 0 },
            VehicleSettingKey::HudHeight => SettingKind::Slider {
                val: raw.clamp(-13, 13),
                step: 1,
                min: -13,
                max: 13,
                unit: "",
                format: SliderFormat::Signed,
            },
            VehicleSettingKey::HudBrightness => SettingKind::Slider {
                val: raw.clamp(-20, 20),
                step: 1,
                min: -20,
                max: 20,
                unit: "",
                format: SliderFormat::Signed,
            },
            VehicleSettingKey::HudTilt => SettingKind::Slider {
                val: raw.clamp(-3, 3),
                step: 1,
                min: -3,
                max: 3,
                unit: "",
                format: SliderFormat::Signed,
            },
            VehicleSettingKey::HudCalibration => SettingKind::Slider {
                val: raw.clamp(-2, 2),
                step: 1,
                min: -2,
                max: 2,
                unit: "",
                format: SliderFormat::Signed,
            },
            VehicleSettingKey::AutoHeadlightSensitivity => SettingKind::Cycle {
                options: BCM_HEADLIGHT_SENS_OPTIONS,
                idx: (raw.clamp(1, 5) - 1) as usize,
            },
            VehicleSettingKey::DoorLockMode => {
                let max_opt = vehicle_setting_key_slot(key)
                    .map_or(5, |slot| self.bcm_max_values[slot])
                    .clamp(0, (BCM_DOOR_LOCK_OPTIONS.len() - 1) as i32)
                    as usize;
                SettingKind::Cycle {
                    options: &BCM_DOOR_LOCK_OPTIONS[..=max_opt],
                    idx: raw.clamp(0, max_opt as i32) as usize,
                }
            }
            VehicleSettingKey::AutoRelockTimeSec => SettingKind::Cycle {
                options: BCM_AUTO_RELOCK_OPTIONS,
                idx: nearest_bucket_index(
                    raw,
                    key.discrete_values().unwrap_or(&BCM_AUTO_RELOCK_VALUES),
                ),
            },
            VehicleSettingKey::InteriorLightTimeoutSec => SettingKind::Cycle {
                options: BCM_INTERIOR_LIGHT_OPTIONS,
                idx: nearest_bucket_index(
                    raw,
                    key.discrete_values().unwrap_or(&BCM_INTERIOR_LIGHT_VALUES),
                ),
            },
            VehicleSettingKey::InteriorLightDoorOpenMin => SettingKind::Cycle {
                options: BCM_INTERIOR_DOOR_OPEN_OPTIONS,
                idx: nearest_bucket_index(
                    raw,
                    key.discrete_values()
                        .unwrap_or(&BCM_INTERIOR_DOOR_OPEN_VALUES),
                ),
            },
            VehicleSettingKey::HeadlightOffTimerSec | VehicleSettingKey::ComingHomeLightSec => {
                SettingKind::Cycle {
                    options: BCM_HEADLIGHT_TIMER_OPTIONS,
                    idx: nearest_bucket_index(
                        raw,
                        key.discrete_values().unwrap_or(&BCM_HEADLIGHT_TIMER_VALUES),
                    ),
                }
            }
            VehicleSettingKey::KeylessUnlockMode => SettingKind::Cycle {
                options: BCM_KEYLESS_UNLOCK_OPTIONS,
                idx: raw.clamp(0, 1) as usize,
            },
            VehicleSettingKey::KeylessBeepVolume => SettingKind::Cycle {
                options: BCM_KEYLESS_BEEP_OPTIONS,
                idx: raw.clamp(0, 3) as usize,
            },
            VehicleSettingKey::TurnSignalVolume => SettingKind::Cycle {
                options: BCM_TURN_VOL_OPTIONS,
                idx: raw.clamp(0, 1) as usize,
            },
            VehicleSettingKey::HeadlightOnWarningVol | VehicleSettingKey::BsmVolume => {
                SettingKind::Cycle {
                    options: BCM_VOL_OFF_LOW_HIGH_OPTIONS,
                    idx: raw.clamp(0, 2) as usize,
                }
            }
            VehicleSettingKey::LdwsAlertSound => SettingKind::Cycle {
                options: BCM_LDWS_SOUND_OPTIONS,
                idx: raw.clamp(0, 2) as usize,
            },
            VehicleSettingKey::LdwsVolume => SettingKind::Cycle {
                options: BCM_LDWS_VOL_OPTIONS,
                idx: raw.clamp(0, 2) as usize,
            },
            VehicleSettingKey::DistanceUnitMiles => SettingKind::Cycle {
                options: BCM_DISTANCE_UNIT_OPTIONS,
                idx: usize::from(raw != 0),
            },
            VehicleSettingKey::TempUnitFahrenheit => SettingKind::Cycle {
                options: BCM_TEMP_UNIT_OPTIONS,
                idx: usize::from(raw != 0),
            },
            VehicleSettingKey::Custom => SettingKind::Toggle { on: raw != 0 },
        };
        SettingRow {
            id: SettingRowId::VehicleSetting(key),
            label: RowText::Static(vehicle_setting_ui_label(key)),
            kind,
        }
    }

    /// Build the unipolar `0..=100%` `car.hud` brightness slider row when `hud_verified` is active
    /// without a separate BCM `HudBrightness` offset setting.
    pub fn build_hud_brightness_percent_row(&self) -> SettingRow {
        SettingRow {
            id: SettingRowId::VehicleHudBrightnessPercent,
            label: RowText::Static("HUD Brightness"),
            kind: SettingKind::Slider {
                val: i32::from(self.hud_brightness_percent.min(100)),
                step: 5,
                min: 0,
                max: 100,
                unit: "%",
                format: SliderFormat::Unsigned,
            },
        }
    }
}

/// Audio category row indices (`CAT_AUDIO = 0`).
pub const AUDIO_ROW_NAV_DUCKING: usize = 0;
pub const AUDIO_ROW_STARTUP_VOL_CAP: usize = 1;

/// Display category row indices (`CAT_DISPLAY = 1`).
pub const DISPLAY_ROW_ILLUMINATION: usize = 0;
pub const DISPLAY_ROW_NIGHT_TRIM: usize = 1;
pub const DISPLAY_ROW_AUTO_SCREEN_OFF: usize = 2;
pub const DISPLAY_ROW_WAKE_FOR_NAV: usize = 3;
pub const DISPLAY_ROW_AUDIO_BREATH: usize = 4;
pub const DISPLAY_ROW_TIME_FORMAT: usize = 5;
pub const DISPLAY_ROW_TIMEZONE: usize = 6;

/// Phones category row indices (`CAT_CARPLAY = 2`):
/// Row 0 is always `"Pair New Phone ›"`, rows `1..=N` are paired phones (expanding inline),
/// followed by `"Commander Home"`, `"Status"`, and `"Clear Pairings ›"` at the bottom.
pub const CARPLAY_ROW_PAIR_NEW: usize = 0;
/// Canonical index of `"Commander Home"` in static `CARPLAY_ROWS` (and `from_canonical`/`to_canonical`).
pub const CARPLAY_ROW_COMMANDER_HOME: usize = 1;
/// Canonical index of `"Clear Pairings"` in static `CARPLAY_ROWS` (always bottom row of `Phones`).
pub const CARPLAY_ROW_CLEAR_PAIRINGS: usize = 3;
/// First index where dynamic real paired phone rows are inserted in `Settings -> Phones`.
pub const CARPLAY_PAIRED_START: usize = 1;

/// System category row indices (`CAT_SYSTEM = 3`).
/// `Boot Options…` / `Return to Mazda Connect` sits cleanly at the bottom of System.
pub const SYSTEM_ROW_STORAGE: usize = 0;
pub const SYSTEM_ROW_OS_VERSION: usize = 1;
pub const SYSTEM_ROW_VIP_LINK: usize = 2;
pub const SYSTEM_ROW_BOOT_OPTIONS: usize = 3;
pub const SYSTEM_ROW_REBOOT_STOCK: usize = 3;

const AUDIO_ROWS: &[SettingRow] = &[
    SettingRow {
        id: SettingRowId::AudioNavDucking,
        label: RowText::Static("Nav Ducking"),
        kind: SettingKind::Cycle {
            options: &["Gentle", "Balanced", "Strong", "Off"],
            idx: 1,
        },
    },
    SettingRow {
        id: SettingRowId::AudioStartupVolCap,
        label: RowText::Static("Startup Vol Cap"),
        kind: SettingKind::Cycle {
            options: &["Last", "Quiet", "Medium"],
            idx: 0,
        },
    },
];

const DISPLAY_ROWS: &[SettingRow] = &[
    SettingRow {
        id: SettingRowId::DisplayIllumination,
        label: RowText::Static("Illumination"),
        kind: SettingKind::Cycle {
            options: &["Auto · Car Sync", "Night", "Day"],
            idx: 0,
        },
    },
    SettingRow {
        id: SettingRowId::DisplayNightTrim,
        label: RowText::Static("Night Trim"),
        kind: SettingKind::Slider {
            val: 0,
            step: 1,
            min: -2,
            max: 2,
            unit: "",
            format: SliderFormat::Signed,
        },
    },
    SettingRow {
        id: SettingRowId::DisplayAutoScreenOff,
        label: RowText::Static("Auto Screen-Off"),
        kind: SettingKind::Cycle {
            options: &["Off", "15 sec", "30 sec", "60 sec", "2 min"],
            idx: 0,
        },
    },
    SettingRow {
        id: SettingRowId::DisplayWakeForNav,
        label: RowText::Static("Wake for Nav"),
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        id: SettingRowId::DisplayAudioBreath,
        label: RowText::Static("Audio Breath"),
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        id: SettingRowId::DisplayTimeFormat,
        label: RowText::Static("Time Format"),
        kind: SettingKind::Cycle {
            options: &["12-Hour", "24-Hour"],
            idx: 0,
        },
    },
    SettingRow {
        id: SettingRowId::DisplayTimezone,
        label: RowText::Static("Timezone"),
        kind: SettingKind::Cycle {
            options: &["Eastern", "Central", "Mountain", "Pacific", "UTC"],
            idx: 1,
        },
    },
];

const CARPLAY_ROWS: &[SettingRow] = &[
    SettingRow {
        id: SettingRowId::CarPlayPairNew,
        label: RowText::Static("Pair New Phone"),
        kind: SettingKind::Action {
            hint: RowText::Static("›"),
            action: SettingsRowAction::PairNewIphone,
        },
    },
    SettingRow {
        id: SettingRowId::CarPlayCommanderHome,
        label: RowText::Static("Commander Home"),
        kind: SettingKind::Cycle {
            options: &["Stock + Fav", "Stock Mazda", "Short Home"],
            idx: 0,
        },
    },
    SettingRow {
        id: SettingRowId::CarPlayStatus,
        label: RowText::Static("Status"),
        kind: SettingKind::Info {
            val: RowText::Static("Standby · MFi Ready"),
        },
    },
    SettingRow {
        id: SettingRowId::CarPlayClearPairings,
        label: RowText::Static("Clear Pairings"),
        kind: SettingKind::Action {
            hint: RowText::Static("›"),
            action: SettingsRowAction::ClearPairings,
        },
    },
];

const SYSTEM_ROWS: &[SettingRow] = &[
    SettingRow {
        id: SettingRowId::SystemStorage,
        label: RowText::Static("Storage"),
        kind: SettingKind::Info {
            val: RowText::Static("Temporary · RAM Only"),
        },
    },
    SettingRow {
        id: SettingRowId::SystemOsVersion,
        label: RowText::Static("Greenlight"),
        kind: SettingKind::Info {
            val: RowText::Static("v1.0.0 · i.MX6Q"),
        },
    },
    SettingRow {
        id: SettingRowId::SystemVipLink,
        label: RowText::Static("MCU / VIP Link"),
        kind: SettingKind::Info {
            val: RowText::Static("Offline"),
        },
    },
    SettingRow {
        id: SettingRowId::SystemBootOptions,
        label: RowText::Static("Boot Options…"),
        kind: SettingKind::Action {
            hint: RowText::Static("›"),
            action: SettingsRowAction::BootOptions,
        },
    },
];

/// Static specification of the 4 honest v1.0 Settings categories (`Audio`, `Display`, `CarPlay`, `System`).
#[derive(Debug, Clone, Copy)]
pub struct SettingCategorySpec {
    pub id: SettingCategoryId,
    pub name: &'static str,
    pub rows: &'static [SettingRow],
}

pub const SETTINGS_CATS: [SettingCategorySpec; 4] = [
    SettingCategorySpec {
        id: SettingCategoryId::Audio,
        name: "Audio",
        rows: AUDIO_ROWS,
    },
    SettingCategorySpec {
        id: SettingCategoryId::Display,
        name: "Display",
        rows: DISPLAY_ROWS,
    },
    SettingCategorySpec {
        id: SettingCategoryId::CarPlay,
        name: "Phones",
        rows: CARPLAY_ROWS,
    },
    SettingCategorySpec {
        id: SettingCategoryId::System,
        name: "System",
        rows: SYSTEM_ROWS,
    },
];

/// Builds the mutable initial `Vec<SettingCategory>` once at `KodoEngine::new()`.
/// Pre-allocates capacity for the optional 5th `Vehicle` tab and dynamic Audio EQ / CarPlay rows
/// so capability updates and runtime navigation never reallocate on the 60 Hz render loop.
pub fn default_settings_cats() -> Vec<SettingCategory> {
    let mut out = Vec::with_capacity(5);
    for spec in &SETTINGS_CATS {
        let mut rows = Vec::with_capacity(spec.rows.len() + 10);
        rows.extend_from_slice(spec.rows);
        out.push(SettingCategory {
            id: spec.id,
            name: spec.name,
            rows,
        });
    }
    out
}

/// Horizontal spacing between N categories on the Settings Horizon Ridge (`y = 126`):
/// `180 px` for `N <= 4` (`130, 310, 490, 670`), `156 px` for `N >= 5` (seamless v1.1 expansion).
pub const fn settings_cat_span(count: usize) -> f32 {
    if count <= 4 { 180.0 } else { 156.0 }
}

/// Center X coordinate for category `idx` out of `count` on the curved Settings Horizon Ridge.
pub fn settings_cat_x(idx: usize, count: usize) -> f32 {
    if count == 0 {
        return 400.0;
    }
    let span = settings_cat_span(count);
    400.0 + (idx as f32 - (count as f32 - 1.0) * 0.5) * span
}

/// Curved baseline Y coordinate along the Settings Horizon Ridge for horizontal center `cx`.
pub fn settings_cat_y(cx: f32) -> f32 {
    let norm = (cx - 400.0) / 362.0;
    92.0 + norm * norm * 5.0
}

/// Hit-test an X tap coordinate on the Settings Horizon Ridge back to category index `0..count`.
pub fn settings_cat_index_at_x(x: f32, count: usize) -> Option<usize> {
    if count == 0 {
        return None;
    }
    let span = settings_cat_span(count);
    let left_center = settings_cat_x(0, count);
    let i = ((x - left_center) / span).round() as isize;
    if i >= 0 && (i as usize) < count {
        Some(i as usize)
    } else {
        None
    }
}

/// Maps an FM frequency in MHz (`87.5..=108.5`) to its X coordinate along the 800px silk wave.
pub fn freq_to_x(freq: f32) -> f32 {
    let pct = ((freq - crate::layout::FM_FREQ_MIN) / crate::layout::FM_FREQ_SPAN).clamp(0.02, 0.98);
    crate::layout::AUDIO_WAVE_X0 + pct * crate::layout::AUDIO_WAVE_W
}

/// Center X coordinate for FM preset slot `idx` (`0..6`).
pub fn preset_center_x(idx: usize) -> f32 {
    crate::layout::FM_PRESET_START_X + (idx as f32) * crate::layout::FM_PRESET_PITCH
}

/// Returns the matching preset slot within `±0.06 MHz`, or a neutral manual-tune station.
pub fn station_for_freq(freq: f32) -> FmPreset {
    for p in &FM_PRESETS {
        if (p.freq - freq).abs() < 0.06 {
            return *p;
        }
    }
    FmPreset {
        freq,
        ps: "",
        pty: "",
        rt: "",
        energy: 0.65,
        tempo: 1.2,
    }
}

/// RGB tint for the active bottom-edge Volume stream.
pub const fn get_vol_stream_colors(stream: AudioStream) -> [f32; 3] {
    match stream {
        AudioStream::Nav => [0.36, 0.72, 0.98],
        AudioStream::Phone => [0.34, 0.86, 0.58],
        AudioStream::Music => [0.96, 0.98, 1.00],
    }
}

/// Zero-allocation fixed-capacity UTF-8 string on the stack.
#[derive(Clone, Copy)]
pub struct StackStr<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackStr<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    pub fn from_str_trunc(s: &str) -> Self {
        let mut out = Self::new();
        out.set_trunc(s);
        out
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Replace contents with `s`, safely truncating on UTF-8 character boundaries if longer than `N`.
    pub fn set_trunc(&mut self, s: &str) {
        self.len = 0;
        let bytes = s.as_bytes();
        let mut take = bytes.len().min(N);
        while take > 0 && core::str::from_utf8(&bytes[..take]).is_err() {
            take -= 1;
        }
        self.buf[..take].copy_from_slice(&bytes[..take]);
        self.len = take;
    }

    pub fn as_str(&self) -> &str {
        // Safety: only valid UTF-8 is ever written via `core::fmt::Write` or `set_trunc`.
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> Default for StackStr<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Deref for StackStr<N> {
    type Target = str;

    fn deref(&self) -> &Self::Target {
        self.as_str()
    }
}

impl<const N: usize> AsRef<str> for StackStr<N> {
    fn as_ref(&self) -> &str {
        self.as_str()
    }
}

impl<const N: usize> fmt::Write for StackStr<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        let avail = N.saturating_sub(self.len);
        if bytes.len() > avail {
            return Err(fmt::Error);
        }
        self.buf[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
        Ok(())
    }
}

impl<const N: usize> fmt::Display for StackStr<N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl<const N: usize> fmt::Debug for StackStr<N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(self.as_str(), f)
    }
}

impl<const N: usize> PartialEq<&str> for StackStr<N> {
    fn eq(&self, other: &&str) -> bool {
        self.as_str() == *other
    }
}

impl<const N: usize> PartialEq<str> for StackStr<N> {
    fn eq(&self, other: &str) -> bool {
        self.as_str() == other
    }
}

impl<const N: usize> PartialEq<StackStr<N>> for StackStr<N> {
    fn eq(&self, other: &StackStr<N>) -> bool {
        self.as_str() == other.as_str()
    }
}

impl<const N: usize> Eq for StackStr<N> {}

/// Zero-allocation slider value formatter matching JS `formatSliderVal(row)`.
pub fn format_slider_val(val: i32, unit: &str, signed: bool) -> StackStr<32> {
    let mut s = StackStr::<32>::new();
    if signed && val > 0 {
        let _ = write!(s, "+{}{}", val, unit);
    } else {
        let _ = write!(s, "{}{}", val, unit);
    }
    s
}

/// Zero-allocation slider value formatter with full Kodo Rule 05 domain formatting (`#31`).
pub fn format_slider_value(val: i32, unit: &str, format: SliderFormat) -> StackStr<32> {
    let mut s = StackStr::<32>::new();
    match format {
        SliderFormat::Signed => {
            if val > 0 {
                let _ = write!(s, "+{}{}", val, unit);
            } else {
                let _ = write!(s, "{}{}", val, unit);
            }
        }
        SliderFormat::Fade => {
            if val < 0 {
                let _ = write!(s, "R{}", val.saturating_abs());
            } else if val > 0 {
                let _ = write!(s, "F{}", val);
            } else {
                let _ = write!(s, "Center");
            }
        }
        SliderFormat::Balance => {
            if val < 0 {
                let _ = write!(s, "L{}", val.saturating_abs());
            } else if val > 0 {
                let _ = write!(s, "R{}", val);
            } else {
                let _ = write!(s, "Center");
            }
        }
        SliderFormat::ZeroOff => {
            if val <= 0 {
                let _ = write!(s, "Off");
            } else {
                let _ = write!(s, "{}{}", val, unit);
            }
        }
        SliderFormat::Unsigned => {
            let _ = write!(s, "{}{}", val, unit);
        }
    }
    s
}

/// Convenience helper formatting a `SettingKind::Slider` row with zero allocation.
pub fn format_slider_row(row: &SettingRow) -> StackStr<32> {
    match row.kind {
        SettingKind::Slider {
            val, unit, format, ..
        } => format_slider_value(val, unit, format),
        _ => StackStr::new(),
    }
}

/// Zero-allocation `M:SS` duration formatter for USB audio elapsed/total time and BT countdown.
pub fn format_mm_ss(secs: f32) -> StackStr<16> {
    let total = secs.max(0.0).floor() as u32;
    let m = total / 60;
    let s = total % 60;
    let mut out = StackStr::<16>::new();
    let _ = write!(out, "{}:{:02}", m, s);
    out
}

/// Zero-allocation 6-digit SSP numeric passkey formatter grouped 3+3 (`"482  910"`).
pub fn format_ssp_passkey(passkey: u32) -> StackStr<16> {
    let code = passkey % 1_000_000;
    let hi = code / 1000;
    let lo = code % 1000;
    let mut out = StackStr::<16>::new();
    let _ = write!(out, "{hi:03}  {lo:03}");
    out
}

/// Zero-allocation US automotive imperial maneuver distance formatter (`"50 ft"`, `"500 ft"`, `"0.2 mi"`, `"12 mi"`).
pub fn format_map_distance_imperial(meters: u32) -> StackStr<16> {
    let mut out = StackStr::<16>::new();
    let feet = (meters as f32 * 3.280_84).round() as u32;
    if feet < 1000 {
        let rounded = ((feet + 25) / 50 * 50).max(50);
        let _ = write!(out, "{rounded} ft");
    } else {
        let tenths_mi = ((meters as f32 / 1609.344) * 10.0).round() as u32;
        if tenths_mi < 100 {
            let whole = tenths_mi / 10;
            let frac = tenths_mi % 10;
            let _ = write!(out, "{whole}.{frac} mi");
        } else {
            let miles = (tenths_mi + 5) / 10;
            let _ = write!(out, "{miles} mi");
        }
    }
    out
}

/// Zero-allocation geodesic ground scale bar calculator for 800×480 Web Mercator viewport (#24).
/// Returns `(width_px, label)` choosing the cleanest imperial step (`100 ft` .. `10 mi`) that
/// spans `~62..148 px` at `(lat_deg, zoom_f32)`.
pub fn compute_map_scale_bar(lat_deg: f64, zoom_f32: f32) -> (f32, StackStr<16>) {
    let lat_clamped = if lat_deg.is_finite() {
        lat_deg.clamp(-80.0, 80.0)
    } else {
        43.0
    };
    let z = if zoom_f32.is_finite() {
        zoom_f32.clamp(1.0, 18.0) as f64
    } else {
        14.0
    };
    let m_per_px = (156_543.033_928 * lat_clamped.to_radians().cos() / 2.0_f64.powf(z)).max(0.05);
    const CANDIDATES: &[(f64, &str)] = &[
        (30.48, "100 ft"),
        (60.96, "200 ft"),
        (152.4, "500 ft"),
        (321.8688, "0.2 mi"),
        (804.672, "0.5 mi"),
        (1609.344, "1 mi"),
        (3218.688, "2 mi"),
        (8046.72, "5 mi"),
        (16093.44, "10 mi"),
    ];
    let mut best_px = 88.0f32;
    let mut best_lbl = "0.2 mi";
    let mut best_err = f32::INFINITY;
    for &(meters, lbl) in CANDIDATES {
        let px = (meters / m_per_px) as f32;
        if (56.0..=152.0).contains(&px) {
            let err = (px - 96.0).abs();
            if err < best_err {
                best_err = err;
                best_px = px;
                best_lbl = lbl;
            }
        }
    }
    if best_err == f32::INFINITY {
        // Fallback outside typical zoom 11..17 range
        let (meters, lbl) = if (CANDIDATES[0].0 / m_per_px) as f32 > 152.0 {
            CANDIDATES[0]
        } else {
            CANDIDATES[CANDIDATES.len() - 1]
        };
        best_px = ((meters / m_per_px) as f32).clamp(48.0, 160.0);
        best_lbl = lbl;
    }
    (best_px, StackStr::from_str_trunc(best_lbl))
}
