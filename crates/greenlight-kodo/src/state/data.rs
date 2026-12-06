//! Static real-Mazda data, tone palettes, FM presets, USB tracks, Settings categories,
//! and zero-allocation formatting & coordinate helpers for Kodo Obsidian v1.3.

use core::fmt::{self, Write as _};
use core::ops::Deref;

use super::{
    AudioStream, FmPreset, HomeItemSpec, SettingCategory, SettingKind, SettingRow, TonePreset,
    UsbTrack,
};

/// 3 honest real-car native Home destinations (`CarPlay` is primary `Z=0`).
pub const HOME_ITEMS: [HomeItemSpec; 3] = [
    HomeItemSpec {
        id: "carplay",
        name: "CarPlay",
        default_main: "iPhone 17",
        default_sub: "Connected",
        col_a: [0.22, 0.56, 0.42],
        col_b: [0.12, 0.30, 0.28],
    },
    HomeItemSpec {
        id: "fm",
        name: "FM Radio",
        default_main: "91.5 · KUSC",
        default_sub: "Clair de Lune",
        col_a: [0.64, 0.46, 0.26],
        col_b: [0.34, 0.22, 0.16],
    },
    HomeItemSpec {
        id: "settings",
        name: "Settings",
        default_main: "Vehicle & Audio",
        default_sub: "Car-Synced Night",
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

/// 6 FM radio presets (exact frequencies, RDS callsigns, genres, radio text, and energy/tempo).
pub const FM_PRESETS: [FmPreset; 6] = [
    FmPreset {
        freq: 88.5,
        ps: "KCRW",
        pty: "ECLECTIC",
        rt: "Khruangbin — Time (You and I) · Morning Becomes Eclectic",
        energy: 0.85,
        tempo: 1.7,
    },
    FmPreset {
        freq: 89.9,
        ps: "KPCC",
        pty: "NEWS/TALK",
        rt: "LAist 89.9 — Pacific Coast Traffic & Evening Briefing",
        energy: 0.52,
        tempo: 1.1,
    },
    FmPreset {
        freq: 91.5,
        ps: "KUSC",
        pty: "CLASSICAL",
        rt: "Debussy — Clair de Lune · Los Angeles Philharmonic",
        energy: 0.74,
        tempo: 0.8,
    },
    FmPreset {
        freq: 93.1,
        ps: "KCBS",
        pty: "HITS",
        rt: "Fleetwood Mac — Dreams · Jack FM HD1 Stereo",
        energy: 0.94,
        tempo: 2.0,
    },
    FmPreset {
        freq: 95.5,
        ps: "KLOS",
        pty: "ROCK",
        rt: "Dire Straits — Sultans of Swing · SoCal Classic Rock",
        energy: 1.05,
        tempo: 2.3,
    },
    FmPreset {
        freq: 102.7,
        ps: "KIIS",
        pty: "TOP 40",
        rt: "Daft Punk — Instant Crush · Evening Drive Mix",
        energy: 0.98,
        tempo: 2.1,
    },
];

/// 4 default lossless USB audio tracks.
pub const USB_TRACKS: [UsbTrack; 4] = [
    UsbTrack {
        title: "Awake",
        artist: "Tycho",
        album: "Awake (2014)",
        fmt: "24-BIT · FLAC",
        dur_s: 283.0,
        pos_s: 134.0,
        energy: 0.88,
        tempo: 1.65,
    },
    UsbTrack {
        title: "Midnight City",
        artist: "M83",
        album: "Hurry Up, We're Dreaming",
        fmt: "24-BIT · FLAC",
        dur_s: 243.0,
        pos_s: 68.0,
        energy: 1.02,
        tempo: 2.10,
    },
    UsbTrack {
        title: "Time",
        artist: "Hans Zimmer",
        album: "Inception OST",
        fmt: "24-BIT · ALAC",
        dur_s: 275.0,
        pos_s: 112.0,
        energy: 0.72,
        tempo: 0.95,
    },
    UsbTrack {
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

const AUDIO_ROWS: &[SettingRow] = &[
    SettingRow {
        label: "Bass",
        kind: SettingKind::Slider {
            val: 2,
            step: 1,
            min: -6,
            max: 6,
            unit: " dB",
            signed: true,
        },
    },
    SettingRow {
        label: "Treble",
        kind: SettingKind::Slider {
            val: 1,
            step: 1,
            min: -6,
            max: 6,
            unit: " dB",
            signed: true,
        },
    },
    SettingRow {
        label: "Fade",
        kind: SettingKind::Slider {
            val: 0,
            step: 1,
            min: -7,
            max: 7,
            unit: "",
            signed: true,
        },
    },
    SettingRow {
        label: "Balance",
        kind: SettingKind::Slider {
            val: 0,
            step: 1,
            min: -7,
            max: 7,
            unit: "",
            signed: true,
        },
    },
    SettingRow {
        label: "Centerpoint",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "AudioPilot",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Speed Volume",
        kind: SettingKind::Cycle {
            options: &["Off", "Level 1", "Level 2", "Level 3"],
            idx: 2,
        },
    },
];

const VEHICLE_ROWS: &[SettingRow] = &[
    SettingRow {
        label: "HUD Height",
        kind: SettingKind::Slider {
            val: 1,
            step: 1,
            min: -5,
            max: 5,
            unit: "",
            signed: true,
        },
    },
    SettingRow {
        label: "HUD Brightness",
        kind: SettingKind::Slider {
            val: 0,
            step: 1,
            min: -3,
            max: 3,
            unit: "",
            signed: true,
        },
    },
    SettingRow {
        label: "Walk-Away Lock",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Auto Relock",
        kind: SettingKind::Cycle {
            options: &["30 sec", "60 sec", "90 sec"],
            idx: 1,
        },
    },
    SettingRow {
        label: "3-Blink Signal",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Rain Wipers",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Headlight Sens.",
        kind: SettingKind::Cycle {
            options: &["Low", "Normal", "High"],
            idx: 1,
        },
    },
    SettingRow {
        label: "Door Lock Mode",
        kind: SettingKind::Cycle {
            options: &["Shift from Park", "Driving Speed", "Off"],
            idx: 0,
        },
    },
    SettingRow {
        label: "Commander Home",
        kind: SettingKind::Cycle {
            options: &["Stock + Fav", "Stock Mazda", "Short Home"],
            idx: 0,
        },
    },
];

/// Named Settings row indices for `greenlight-daemon` wiring (#1, #2, #27).
pub const VEHICLE_ROW_COMMANDER_HOME: usize = 8;
pub const DISPLAY_ROW_ILLUMINATION: usize = 0;
pub const DISPLAY_ROW_NIGHT_TRIM: usize = 1;
pub const DISPLAY_ROW_TIME_FORMAT: usize = 3;
pub const DISPLAY_ROW_AUTO_SCREEN_OFF: usize = 6;
pub const DISPLAY_ROW_WAKE_FOR_NAV: usize = 7;
pub const SYSTEM_ROW_REVERSE_GUIDES: usize = 1;

const DISPLAY_ROWS: &[SettingRow] = &[
    SettingRow {
        label: "Illumination",
        kind: SettingKind::Cycle {
            options: &["Auto · Car Sync", "Night", "Day"],
            idx: 0,
        },
    },
    SettingRow {
        label: "Night Trim",
        kind: SettingKind::Slider {
            val: 0,
            step: 1,
            min: -2,
            max: 2,
            unit: "",
            signed: true,
        },
    },
    SettingRow {
        label: "Audio Breath",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Time Format",
        kind: SettingKind::Cycle {
            options: &["12-Hour", "24-Hour"],
            idx: 0,
        },
    },
    SettingRow {
        label: "GPS Clock Sync",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Day Contrast",
        kind: SettingKind::Cycle {
            options: &["Standard", "High Glare"],
            idx: 1,
        },
    },
    SettingRow {
        label: "Auto Screen-Off",
        kind: SettingKind::Cycle {
            options: &["Off", "15 sec", "30 sec", "60 sec", "2 min"],
            idx: 0,
        },
    },
    SettingRow {
        label: "Wake for Nav",
        kind: SettingKind::Toggle { on: true },
    },
];

const CARPLAY_ROWS: &[SettingRow] = &[
    SettingRow {
        label: "Auto-Launch",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "5 GHz Direct",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Home Wi-Fi Sync",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Paired Device",
        kind: SettingKind::Cycle {
            options: &["iPhone 17", "Pair New…"],
            idx: 0,
        },
    },
    SettingRow {
        label: "Right-Hand Drive",
        kind: SettingKind::Toggle { on: false },
    },
];

const SYSTEM_ROWS: &[SettingRow] = &[
    SettingRow {
        label: "Hardware VPU",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Reverse Guides",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Auto Updates",
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: "Greenlight OS",
        kind: SettingKind::Info {
            val: "v0.9.4 · i.MX6Q",
        },
    },
    SettingRow {
        label: "VIP / MCU Link",
        kind: SettingKind::Info {
            val: "Online · 0x00e0",
        },
    },
    SettingRow {
        label: "Audio Codec",
        kind: SettingKind::Info {
            val: "AIC310x · 48 kHz",
        },
    },
];

/// Static specification of all 5 Settings categories (`Audio`, `Vehicle`, `Display`, `CarPlay`, `System`).
#[derive(Debug, Clone, Copy)]
pub struct SettingCategorySpec {
    pub name: &'static str,
    pub rows: &'static [SettingRow],
}

pub const SETTINGS_CATS: [SettingCategorySpec; 5] = [
    SettingCategorySpec {
        name: "Audio",
        rows: AUDIO_ROWS,
    },
    SettingCategorySpec {
        name: "Vehicle",
        rows: VEHICLE_ROWS,
    },
    SettingCategorySpec {
        name: "Display",
        rows: DISPLAY_ROWS,
    },
    SettingCategorySpec {
        name: "CarPlay",
        rows: CARPLAY_ROWS,
    },
    SettingCategorySpec {
        name: "System",
        rows: SYSTEM_ROWS,
    },
];

/// Builds the mutable initial `Vec<SettingCategory>` once at `KodoEngine::new()`.
pub fn default_settings_cats() -> Vec<SettingCategory> {
    let mut out = Vec::with_capacity(SETTINGS_CATS.len());
    for spec in &SETTINGS_CATS {
        out.push(SettingCategory {
            name: spec.name,
            rows: spec.rows.to_vec(),
        });
    }
    out
}

/// Maps an FM frequency in MHz (`87.5..=108.5`) to its X coordinate along the 800px silk wave.
pub fn freq_to_x(freq: f32) -> f32 {
    let pct = ((freq - 87.5) / (108.5 - 87.5)).clamp(0.02, 0.98);
    36.0 + pct * 728.0
}

/// Center X coordinate for FM preset slot `idx` (`0..6`).
pub fn preset_center_x(idx: usize) -> f32 {
    68.0 + (idx as f32) * 132.8
}

/// Returns the matching preset station within `±0.06 MHz`, or a manual-tune fallback station.
pub fn station_for_freq(freq: f32) -> FmPreset {
    for p in &FM_PRESETS {
        if (p.freq - freq).abs() < 0.06 {
            return *p;
        }
    }
    FmPreset {
        freq,
        ps: "FM STEREO",
        pty: "MANUAL",
        rt: "Rotate ±0.2 MHz · Push for Presets",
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

    pub fn as_str(&self) -> &str {
        // Safety: only valid UTF-8 is ever written via `core::fmt::Write`.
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
///
/// Examples:
/// - `format_slider_val(2, " dB", true)` -> `"+2 dB"`
/// - `format_slider_val(0, "", true)` -> `"0"`
/// - `format_slider_val(-3, " dB", true)` -> `"-3 dB"`
/// - `format_slider_val(80, "%", false)` -> `"80%"`
pub fn format_slider_val(val: i32, unit: &str, signed: bool) -> StackStr<32> {
    let mut s = StackStr::<32>::new();
    if signed && val > 0 {
        let _ = write!(s, "+{}{}", val, unit);
    } else {
        let _ = write!(s, "{}{}", val, unit);
    }
    s
}

/// Convenience helper formatting a `SettingKind::Slider` row with zero allocation.
pub fn format_slider_row(row: &SettingRow) -> StackStr<32> {
    match row.kind {
        SettingKind::Slider {
            val, unit, signed, ..
        } => format_slider_val(val, unit, signed),
        _ => StackStr::new(),
    }
}

/// Zero-allocation `M:SS` duration formatter for USB audio elapsed/total time.
pub fn format_mm_ss(secs: f32) -> StackStr<16> {
    let total = secs.max(0.0).floor() as u32;
    let m = total / 60;
    let s = total % 60;
    let mut out = StackStr::<16>::new();
    let _ = write!(out, "{}:{:02}", m, s);
    out
}
