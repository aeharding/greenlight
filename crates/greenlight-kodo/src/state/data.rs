//! Static real-Mazda data, tone palettes, FM presets, USB track specs, Honest v1.0 Settings IA,
//! dynamic N-category Horizon Ridge math, and zero-allocation formatting helpers for Kodo Obsidian v1.3.

use core::fmt::{self, Write as _};
use core::ops::Deref;

use super::{
    AudioStream, FmPreset, HomeItemSpec, RowText, SettingCategory, SettingKind, SettingRow,
    SettingsRowAction, TonePreset, UsbTrack,
};

/// Named Home horizon stop indices (CarPlay -> FM/USB Audio -> Offline Maps -> Settings).
pub const HOME_STOP_CARPLAY: usize = 0;
pub const HOME_STOP_FM: usize = 1;
pub const HOME_STOP_MAPS: usize = 2;
pub const HOME_STOP_SETTINGS: usize = 3;

/// 4 honest real-car native Home destinations (`CarPlay` is primary `Z=0`).
pub const HOME_ITEMS: [HomeItemSpec; 4] = [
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
        id: "settings",
        name: "Settings",
        default_main: "Display & CarPlay",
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

/// Named Settings category indices for `greenlight-daemon` wiring (#1, #2, #28, #29).
pub const CAT_AUDIO: usize = 0;
pub const CAT_DISPLAY: usize = 1;
pub const CAT_CARPLAY: usize = 2;
pub const CAT_SYSTEM: usize = 3;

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

/// CarPlay category row indices (`CAT_CARPLAY = 2`).
pub const CARPLAY_ROW_AUTO_LAUNCH: usize = 0;
pub const CARPLAY_ROW_COMMANDER_HOME: usize = 1;
pub const CARPLAY_ROW_PAIR_NEW: usize = 2;
/// First index where dynamic real paired iPhone rows are inserted (trailing row is always `Status`).
pub const CARPLAY_PAIRED_START: usize = 3;

/// System category row indices (`CAT_SYSTEM = 3`).
pub const SYSTEM_ROW_REVERSE_GUIDES: usize = 0;
pub const SYSTEM_ROW_REBOOT_STOCK: usize = 1;
pub const SYSTEM_ROW_CLEAR_PAIRINGS: usize = 2;
pub const SYSTEM_ROW_STORAGE: usize = 3;
pub const SYSTEM_ROW_OS_VERSION: usize = 4;
pub const SYSTEM_ROW_VIP_LINK: usize = 5;

const AUDIO_ROWS: &[SettingRow] = &[
    SettingRow {
        label: RowText::Static("Nav Ducking"),
        kind: SettingKind::Cycle {
            options: &["Gentle", "Balanced", "Strong", "Off"],
            idx: 1,
        },
    },
    SettingRow {
        label: RowText::Static("Startup Vol Cap"),
        kind: SettingKind::Cycle {
            options: &["Last", "Quiet", "Medium"],
            idx: 0,
        },
    },
];

const DISPLAY_ROWS: &[SettingRow] = &[
    SettingRow {
        label: RowText::Static("Illumination"),
        kind: SettingKind::Cycle {
            options: &["Auto · Car Sync", "Night", "Day"],
            idx: 0,
        },
    },
    SettingRow {
        label: RowText::Static("Night Trim"),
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
        label: RowText::Static("Auto Screen-Off"),
        kind: SettingKind::Cycle {
            options: &["Off", "15 sec", "30 sec", "60 sec", "2 min"],
            idx: 0,
        },
    },
    SettingRow {
        label: RowText::Static("Wake for Nav"),
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: RowText::Static("Audio Breath"),
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: RowText::Static("Time Format"),
        kind: SettingKind::Cycle {
            options: &["12-Hour", "24-Hour"],
            idx: 0,
        },
    },
    SettingRow {
        label: RowText::Static("Timezone"),
        kind: SettingKind::Cycle {
            options: &["Eastern", "Central", "Mountain", "Pacific", "UTC"],
            idx: 1,
        },
    },
];

const CARPLAY_ROWS: &[SettingRow] = &[
    SettingRow {
        label: RowText::Static("Auto-Launch"),
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: RowText::Static("Commander Home"),
        kind: SettingKind::Cycle {
            options: &["Stock + Fav", "Stock Mazda", "Short Home"],
            idx: 0,
        },
    },
    SettingRow {
        label: RowText::Static("Pair New iPhone"),
        kind: SettingKind::Action {
            hint: RowText::Static("›"),
            action: SettingsRowAction::PairNewIphone,
        },
    },
    SettingRow {
        label: RowText::Static("Status"),
        kind: SettingKind::Info {
            val: RowText::Static("Standby · MFi Ready"),
        },
    },
];

const SYSTEM_ROWS: &[SettingRow] = &[
    SettingRow {
        label: RowText::Static("Reverse Guides"),
        kind: SettingKind::Toggle { on: true },
    },
    SettingRow {
        label: RowText::Static("Reboot to Stock Mazda"),
        kind: SettingKind::Action {
            hint: RowText::Static("›"),
            action: SettingsRowAction::RebootToStock,
        },
    },
    SettingRow {
        label: RowText::Static("Clear Pairings"),
        kind: SettingKind::Action {
            hint: RowText::Static("›"),
            action: SettingsRowAction::ClearPairings,
        },
    },
    SettingRow {
        label: RowText::Static("Storage"),
        kind: SettingKind::Info {
            val: RowText::Static("Temporary · RAM Only"),
        },
    },
    SettingRow {
        label: RowText::Static("Greenlight OS"),
        kind: SettingKind::Info {
            val: RowText::Static("v1.0.0 · i.MX6Q"),
        },
    },
    SettingRow {
        label: RowText::Static("MCU / VIP Link"),
        kind: SettingKind::Info {
            val: RowText::Static("Offline"),
        },
    },
];

/// Static specification of the 4 honest v1.0 Settings categories (`Audio`, `Display`, `CarPlay`, `System`).
#[derive(Debug, Clone, Copy)]
pub struct SettingCategorySpec {
    pub name: &'static str,
    pub rows: &'static [SettingRow],
}

pub const SETTINGS_CATS: [SettingCategorySpec; 4] = [
    SettingCategorySpec {
        name: "Audio",
        rows: AUDIO_ROWS,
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
        // Reserve modest extra capacity in CarPlay for up to 8 paired devices with zero reallocations.
        let mut rows = Vec::with_capacity(spec.rows.len() + 8);
        rows.extend_from_slice(spec.rows);
        out.push(SettingCategory {
            name: spec.name,
            rows,
        });
    }
    out
}

/// Horizontal spacing between N categories on the Settings Horizon Ridge (`y = 126`):
/// `180 px` for `N <= 4` (`130, 310, 490, 670`), `156 px` for `N >= 5` (seamless v1.1 expansion).
pub const fn settings_cat_span(count: usize) -> f32 {
    if count <= 4 {
        180.0
    } else {
        156.0
    }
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
    let pct = ((freq - 87.5) / (108.5 - 87.5)).clamp(0.02, 0.98);
    36.0 + pct * 728.0
}

/// Center X coordinate for FM preset slot `idx` (`0..6`).
pub fn preset_center_x(idx: usize) -> f32 {
    68.0 + (idx as f32) * 132.8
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

/// Convenience helper formatting a `SettingKind::Slider` row with zero allocation.
pub fn format_slider_row(row: &SettingRow) -> StackStr<32> {
    match row.kind {
        SettingKind::Slider {
            val, unit, signed, ..
        } => format_slider_val(val, unit, signed),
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
