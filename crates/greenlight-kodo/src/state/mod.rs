//! Pure-Rust, zero-alloc Kodo Obsidian v1.3 physics, state machine, 3D pose math,
//! 48-point morphing focal glyph, CarPlay Standby / SSP Pairing (#28), Honest v1.0 Settings IA (#29),
//! and 100% Commander + Touch direct-manipulation engine.

pub mod data;
pub mod glyph;
pub mod pose;
pub mod springs;
mod touch;

#[cfg(test)]
mod tests;

pub use data::{
    audio_eq_param_slot, compute_map_scale_bar, default_settings_cats, format_map_distance_imperial,
    format_mm_ss, format_slider_row, format_slider_val, format_slider_value, format_ssp_passkey,
    freq_to_x, get_vol_stream_colors, preset_center_x, settings_cat_index_at_x, settings_cat_span,
    settings_cat_x, settings_cat_y, station_for_freq, tone_palette,
    vehicle_setting_cycle_to_value, vehicle_setting_key_slot, vehicle_setting_ui_label,
    AUDIO_EQ_UI_ORDER, AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP, BCM_AUTO_RELOCK_OPTIONS,
    BCM_AUTO_RELOCK_VALUES, BCM_DOOR_LOCK_OPTIONS, BCM_HEADLIGHT_SENS_OPTIONS,
    BCM_INTERIOR_LIGHT_OPTIONS, BCM_INTERIOR_LIGHT_VALUES, CARPLAY_PAIRED_START,
    CARPLAY_ROW_AUTO_LAUNCH, CARPLAY_ROW_COMMANDER_HOME, CARPLAY_ROW_PAIR_NEW,
    CARPLAY_STANDBY_PALETTE, CAT_AUDIO, CAT_CARPLAY, CAT_DISPLAY, CAT_SYSTEM,
    DISPLAY_ROW_AUDIO_BREATH, DISPLAY_ROW_AUTO_SCREEN_OFF, DISPLAY_ROW_ILLUMINATION,
    DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIMEZONE, DISPLAY_ROW_TIME_FORMAT,
    DISPLAY_ROW_WAKE_FOR_NAV, FM_PRESETS, HOME_ITEMS, HOME_STOP_CARPLAY, HOME_STOP_FM,
    HOME_STOP_MAPS, HOME_STOP_SETTINGS, KodoVehicleState, SETTINGS_CATS, SYSTEM_ROW_CLEAR_PAIRINGS,
    SYSTEM_ROW_OS_VERSION, SYSTEM_ROW_REBOOT_STOCK, SYSTEM_ROW_REVERSE_GUIDES, SYSTEM_ROW_STORAGE,
    SYSTEM_ROW_VIP_LINK, SettingCategoryId, SettingCategorySpec, SettingRowId, SliderFormat,
    StackStr, TONES, TONE_OBSIDIAN, TONE_TAKUMI, TonePalette, USB_AUDIO_PALETTE, USB_TRACKS,
    UsbTrackSpec, VEHICLE_BCM_UI_ORDER,
};
pub use glyph::{morph_glyph_into, sample_all_glyphs, sample_glyph, GlyphShape};
pub use greenlight_hal::{
    AudioEqParam, CapabilitySupport, HalCapabilities, HudManeuver, VehicleSettingKey,
    VehicleSettingValue,
};
pub use greenlight_maps::{
    fractional_tile_to_geo, geo_to_fractional_tile, GeoCoord, ViewportCamera, PIXELS_PER_TILE,
};
pub use pose::{
    compute_3d_poses, hinge_pose_x, pose_to_mvp_800x480, proj_plane_3d,
    project_plane_point_800x480, ComputedPoses, PERSPECTIVE_PX, PIVOT_X, PIVOT_Y,
};
pub use springs::{rubber_band, smoothstep, step_spring, KodoSprings, Spring};

use touch::TouchDrag;

pub const MORPH_N: usize = 48;
pub const SET_ROW_TOP: f32 = 184.0;
pub const SET_ROW_PITCH: f32 = 68.0;
pub const SET_VISIBLE_ROWS: usize = 4;

pub const STANDBY_ROW_TOP: f32 = 224.0;
pub const STANDBY_ROW_PITCH: f32 = 68.0;
pub const PAIRING_WINDOW_SECS: f32 = 120.0;
pub const MAX_PAIRED_DEVICES_UI: usize = 8;
/// Seconds before disconnected Home Stop 0 transitions `"Connecting…"` -> `"Waiting for iPhone"`.
pub const STANDBY_RECONNECT_HINT_SECS: f32 = 15.0;

pub const MAP_ZOOM_MIN: f32 = 11.0;
pub const MAP_ZOOM_MAX: f32 = 17.0;
pub const MAP_ZOOM_DEFAULT_DRIVING: f32 = 15.0;
pub const MAP_ZOOM_DEFAULT_OVERVIEW: f32 = 12.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    CarPlay,
    Home,
    Fm,
    Maps,
    Settings,
    CarPlayStandby,
    Reverse,
}

/// Offline Vector Map camera orientation mode (#24).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapOrientation {
    HeadingUp,
    NorthUp,
}

/// Zero-allocation turn-by-turn guidance UI state mirrored from `greenlight_maps::GuidanceState`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapGuidanceUiState {
    Idle,
    Navigating,
    OffRoute,
    Arrived,
    YieldedToCarPlay,
}

/// Zero-allocation per-frame Offline Vector Maps snapshot exposed to `KodoRenderer` (#24).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MapFrameState {
    pub pack_loaded: bool,
    pub pack_region: StackStr<48>,
    pub gps_valid: bool,
    pub panned: bool,
    pub recenter_w: f32,
    pub orientation: MapOrientation,
    pub camera_lat: f64,
    pub camera_lon: f64,
    pub camera_zoom_f32: f32,
    pub camera_heading_deg: f32,
    pub anchor_y_frac: f32,
    pub show_vehicle_cursor: bool,
    pub vehicle_screen_x: f32,
    pub vehicle_screen_y: f32,
    pub vehicle_rel_heading_deg: f32,
    pub scale_bar_px: f32,
    pub scale_bar_label: StackStr<16>,
    pub guidance_state: MapGuidanceUiState,
    pub maneuver: HudManeuver,
    pub distance_to_maneuver_m: u32,
    pub remaining_distance_m: u32,
    pub eta_seconds: u32,
    pub road_name: StackStr<48>,
    pub destination_name: StackStr<48>,
}

impl Default for MapFrameState {
    fn default() -> Self {
        Self {
            pack_loaded: false,
            pack_region: StackStr::new(),
            gps_valid: false,
            panned: false,
            recenter_w: 0.0,
            orientation: MapOrientation::HeadingUp,
            camera_lat: 0.0,
            camera_lon: 0.0,
            camera_zoom_f32: MAP_ZOOM_DEFAULT_OVERVIEW,
            camera_heading_deg: 0.0,
            anchor_y_frac: 0.50,
            show_vehicle_cursor: false,
            vehicle_screen_x: 400.0,
            vehicle_screen_y: 326.4,
            vehicle_rel_heading_deg: 0.0,
            scale_bar_px: 88.0,
            scale_bar_label: StackStr::from_str_trunc("0.2 mi"),
            guidance_state: MapGuidanceUiState::Idle,
            maneuver: HudManeuver::Straight,
            distance_to_maneuver_m: 0,
            remaining_distance_m: 0,
            eta_seconds: 0,
            road_name: StackStr::new(),
            destination_name: StackStr::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsZone {
    Rail,
    Pane,
    Adjust,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AudioSource {
    Fm,
    Usb,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FmMode {
    Presets,
    FineTune,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AudioStream {
    Music,
    Nav,
    Phone,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TonePreset {
    Adaptive,
    Obsidian,
    Takumi,
}

/// Active mode of the Z=2 CarPlay Standby / First-Time Pairing screen (#28).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StandbyMode {
    /// Mode 1: 120 s timed Bluetooth discoverability & pairing instructions.
    Pairing,
    /// Mode 2: 1+ paired phones list + `"Pair New iPhone ›"` row.
    DeviceList,
    /// Mode 3: Calm amber hardware / Wi-Fi / MFi fault with `"Retry CarPlay"`.
    Fault,
}

/// Honest live status of CarPlay on Home Stop 0 and Top Bar (#28).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CarPlayLinkStatus {
    Connected,
    NoDevicesPaired,
    Connecting,
    WaitingForPhone,
    Fault,
}

/// Honest live state of the USB Audio drive (#29).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbDriveState {
    Unplugged,
    MountedEmpty,
    Ready,
}

/// Reusable Zero-Box Focus Confirmation Overlay mode (#28 & #29).
/// Always preempted unconditionally at 0 ms by FMVSS 111 Reverse!
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfirmKind {
    /// 6-digit Bluetooth SSP numeric comparison (`"482  910"`). Default focus: Right (`"Pair"`).
    SspPasskey {
        passkey: u32,
        device_name: StackStr<32>,
    },
    /// 2-step safety confirmation for `Reboot to Stock Mazda`. Default focus: Left (`"Cancel"`).
    RebootToStock,
    /// 2-step safety confirmation for `Clear All Pairings`. Default focus: Left (`"Cancel"`).
    ClearPairings,
}

impl ConfirmKind {
    /// Default action focus when the overlay opens (`true` = Right action, `false` = Left Cancel).
    pub const fn default_focus_right(self) -> bool {
        matches!(self, Self::SspPasskey { .. })
    }
}

/// Zero-allocation paired iPhone descriptor for Standby Mode 2 & Settings -> CarPlay (#28).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PairedDeviceUi {
    pub name: StackStr<32>,
    pub connected: bool,
    pub connecting: bool,
}

impl PairedDeviceUi {
    pub fn new(name: &str, connected: bool, connecting: bool) -> Self {
        Self {
            name: StackStr::from_str_trunc(name),
            connected,
            connecting,
        }
    }
}

/// Zero-allocation text slot for Settings rows (const static or stack-buffered dynamic).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RowText {
    Static(&'static str),
    Dynamic(StackStr<48>),
}

impl RowText {
    pub const fn from_static(s: &'static str) -> Self {
        Self::Static(s)
    }

    pub fn from_dynamic(s: &str) -> Self {
        Self::Dynamic(StackStr::from_str_trunc(s))
    }

    pub fn as_str(&self) -> &str {
        match self {
            Self::Static(s) => s,
            Self::Dynamic(s) => s.as_str(),
        }
    }
}

/// Action triggered when activating a `SettingKind::Action` row via Commander Push or 1-tap Touch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsRowAction {
    PairNewIphone,
    ConnectPairedDevice(usize),
    RebootToStock,
    ClearPairings,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HardKey {
    CommanderPush,
    Back,
    Home,
    Nav,
    Music,
    Mute,
    Up,
    Down,
    Left,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TouchEventKind {
    Down,
    Move,
    Up,
    Cancel,
}

/// All inputs entering the Kodo state machine (hardware Commander, Touch, and Car HAL events).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum KodoInput {
    CommanderRotate(i8),
    KeyPress(HardKey),
    VolumeDelta(i8),
    Touch {
        kind: TouchEventKind,
        x: f32,
        y: f32,
    },
    /// Car HAL / vehicle events
    ReverseChanged {
        engaged: bool,
    },
    IlluminationChanged {
        day_mode: bool,
    },
    SteeringAngleDeg(f32),
    /// Issue #29: Live ADV7180 backup camera video signal lock state (FMVSS 111 degraded UX).
    CameraSignalChanged(bool),
    CarPlayConnected(bool),
    /// Issue #28: Live connected or active CarPlay iPhone name (never hardcoded `"iPhone 17"`).
    CarPlayDeviceName(StackStr<32>),
    /// Issue #28: Calm hardware / Wi-Fi / MFi CarPlay fault (or `None` to clear).
    CarPlayFault(Option<StackStr<64>>),
    /// Issue #28: Incoming BlueZ SSP 6-digit numeric comparison passkey confirmation request.
    SspConfirmRequest {
        device_name: StackStr<32>,
        passkey: u32,
    },
    /// Issue #28: Cancel/clear an active SSP confirmation overlay (e.g. phone cancelled or timed out).
    SspConfirmCleared,
    WakeSleep {
        awake: bool,
    },
    ActiveAudioStreamChanged(AudioStream),
    /// Real hardware TLV320AIC310x low-pass RMS level (0.0..=1.0), or None for synthetic demo envelope.
    ExternalAudioRms(Option<f32>),
    /// Clock, real date string, validity (`time() >= 2020-01-01`), & ambient CAN telemetry.
    ClockSync {
        hour_24: u8,
        minute: u8,
        date_label: StackStr<24>,
        clock_valid: bool,
        outside_temp_f: Option<i16>,
    },
    SetTone(TonePreset),
    SetAudioSource(AudioSource),
    GoScreen(Screen),
    /// Issue #1 smooth night-driving compositor black-scrim alpha (`0.0` = awake, `1.0` = black).
    /// Unconditionally bypassed whenever hardware Reverse is active (FMVSS 111).
    SetNightScrim(f32),
    /// Issue #10 authoritative CarPlay active call duration in seconds (`None` = no active call),
    /// driving Kodo's centered `(400, 34)` top-bar mid-call timer.
    CallTimerSync(Option<u32>),
    /// Issue #9 authoritative `AudioDspRouter` volume/mute sync for Kodo's bottom volume overlay.
    AudioVolumeSync {
        stream: AudioStream,
        level: u8,
        muted: bool,
        show_overlay: bool,
    },
    /// Issue #24: Installed `.glmap` pack state & real geographic bounds center (honest: `loaded=false`
    /// renders pure obsidian empty state; never loads hardcoded Madison WI in production!).
    MapPackChanged {
        loaded: bool,
        region: StackStr<48>,
        center_lat: f64,
        center_lon: f64,
    },
    /// Issue #24: Validated live GNSS fix updating vehicle position, heading, and follow camera.
    MapGpsFix {
        lat_deg: f64,
        lon_deg: f64,
        heading_deg: f32,
        speed_mps: f32,
    },
    /// Issue #24: GNSS fix lost / unavailable (hides vehicle cursor & shows quiet `"Searching for GPS…"`).
    MapGpsLost,
    /// Issue #24: Live turn-by-turn guidance update from `greenlight_maps::GuidanceEngine`.
    MapGuidanceUpdated {
        state: MapGuidanceUiState,
        maneuver: HudManeuver,
        distance_to_maneuver_m: u32,
        remaining_distance_m: u32,
        eta_seconds: u32,
        road_name: StackStr<48>,
        destination_name: StackStr<48>,
    },
    /// Issue #24: Programmatic zoom / orientation / recenter controls (CLI / bench HIL / tests).
    MapSetZoom(f32),
    MapSetOrientation(MapOrientation),
    MapRecenter,
    /// Issue #31 Track 3: Capability-gated OEM vehicle settings & EQ snapshot (strictly Rule 05
    /// `CapabilitySupport::Verified && live_tx_enabled`, zero heap allocation).
    VehicleCapabilitiesUpdated(KodoVehicleState),
    /// Focus a Settings category by stable [`SettingCategoryId`] regardless of 4-tab vs 5-tab layout.
    FocusSettingsCategory(SettingCategoryId),
}

/// Zero-allocation `Copy` payload mirroring `greenlight_hal::VehicleSettingValue` for [`KodoAction`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KodoSettingValue {
    Bool(bool),
    Int(i32),
}

impl KodoSettingValue {
    pub const fn to_hal(self) -> VehicleSettingValue {
        match self {
            Self::Bool(b) => VehicleSettingValue::Bool(b),
            Self::Int(v) => VehicleSettingValue::Int(v),
        }
    }
}

/// Zero-allocation live broadcast RDS metadata overlay fed from UART5 RS-485 `jciTds` (#9).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LiveRdsOverlay {
    pub freq_khz: u32,
    pub ps: StackStr<16>,
    pub pty: StackStr<24>,
    pub rt: StackStr<80>,
    pub stereo: bool,
}

/// Semantic actions emitted to `greenlight-daemon` / `greenlight-hal` / CarPlay provider.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum KodoAction {
    FocusCarPlay { deep_link_maps: bool },
    ReturnFromCarPlay,
    SetFmFrequencyKhz(u32),
    SetAudioSource(AudioSource),
    UsbSetPlaying(bool),
    UsbSelectTrack(usize),
    SetVolume { stream: AudioStream, level: u8, muted: bool },
    SetDayMode(bool),
    SetNightTrim(i8),
    SettingChanged { cat_idx: usize, row_idx: usize, value: i32 },
    /// Issue #28: Begin bounded 120 s BlueZ Discoverable + Pairable window.
    StartBtPairing,
    /// Issue #28: Immediately turn BlueZ Discoverable + Pairable OFF (WL1285Q coex #11).
    /// `expired == true` indicates the 120 s timed window elapsed naturally.
    CancelBtPairing { expired: bool },
    /// Issue #28: Request connection to paired iPhone index `idx`.
    ConnectPairedDevice(usize),
    /// Issue #28: Driver accepted or rejected 6-digit Bluetooth SSP confirmation.
    RespondSspConfirm { accepted: bool },
    /// Issue #28: Driver tapped `"Retry CarPlay"` on Mode 3 fault screen.
    RetryCarPlay,
    /// Issue #29: Driver confirmed 2-step `"Reboot to Stock Mazda"` (`greenlight-boot skip-once` + reboot).
    RequestRebootToStock,
    /// Issue #29: Driver confirmed 2-step `"Clear All Pairings"` (wipe BlueZ + HomeKit vaults).
    RequestClearPairings,
    /// Issue #31 Track 3: Driver adjusted a verified `VBS_AM` amplifier / Bose EQ control.
    SetAudioEq { param: AudioEqParam, value: i8 },
    /// Issue #31 Track 3: Driver adjusted a verified OEM BCM or ADD HUD vehicle setting.
    SetVehicleSetting {
        key: VehicleSettingKey,
        value: KodoSettingValue,
    },
    /// Issue #31 Track 3: Driver adjusted verified ADD HUD brightness (`0..=100%`).
    SetHudBrightness { percent: u8 },
    RequestDeepSleep,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pose3D {
    pub pos: [f32; 3],
    pub rot: [f32; 3],
}

impl Pose3D {
    pub fn to_mvp_800x480(&self) -> [f32; 16] {
        pose_to_mvp_800x480(self)
    }

    pub fn project_point_800x480(&self, u: f32, v: f32) -> Option<[f32; 2]> {
        project_plane_point_800x480(self, u, v)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct HomeItemSpec {
    pub id: &'static str,
    pub name: &'static str,
    pub default_main: &'static str,
    pub default_sub: &'static str,
    pub col_a: [f32; 3],
    pub col_b: [f32; 3],
}

#[derive(Debug, Clone, Copy)]
pub struct FmPreset {
    pub freq: f32,
    pub ps: &'static str,
    pub pty: &'static str,
    pub rt: &'static str,
    pub energy: f32,
    pub tempo: f32,
}

/// Zero-allocation USB track metadata (populated from real mounted USB files in live mode).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UsbTrack {
    pub title: StackStr<48>,
    pub artist: StackStr<40>,
    pub album: StackStr<40>,
    pub fmt: StackStr<24>,
    pub dur_s: f32,
    pub pos_s: f32,
    pub energy: f32,
    pub tempo: f32,
}

impl UsbTrack {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        title: &str,
        artist: &str,
        album: &str,
        fmt: &str,
        dur_s: f32,
        pos_s: f32,
        energy: f32,
        tempo: f32,
    ) -> Self {
        Self {
            title: StackStr::from_str_trunc(title),
            artist: StackStr::from_str_trunc(artist),
            album: StackStr::from_str_trunc(album),
            fmt: StackStr::from_str_trunc(fmt),
            dur_s,
            pos_s,
            energy,
            tempo,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingKind {
    Toggle { on: bool },
    Slider {
        val: i32,
        step: i32,
        min: i32,
        max: i32,
        unit: &'static str,
        format: SliderFormat,
    },
    Cycle { options: &'static [&'static str], idx: usize },
    Action { hint: RowText, action: SettingsRowAction },
    Info { val: RowText },
}

#[derive(Debug, Clone, Copy)]
pub struct SettingRow {
    pub id: SettingRowId,
    pub label: RowText,
    pub kind: SettingKind,
}

impl SettingRow {
    pub fn label_str(&self) -> &str {
        self.label.as_str()
    }
}

#[derive(Debug, Clone)]
pub struct SettingCategory {
    pub id: SettingCategoryId,
    pub name: &'static str,
    pub rows: Vec<SettingRow>,
}

/// Complete, immutable per-frame visual snapshot produced by `KodoEngine::step()` with zero allocations.
#[derive(Debug, Clone)]
pub struct KodoFrameState {
    pub time_s: f32,
    pub awake: bool,
    pub wake: f32,
    pub wake_text: f32,
    /// Issue #1 smooth night-driving compositor black scrim (`0.0..=1.0`; forced `0.0` in Reverse).
    pub night_scrim_alpha: f32,
    pub screen: Screen,
    pub prev_screen: Screen,

    pub screen_w: [f32; 3], // [home, settings, fm]
    pub maps_w: f32,
    pub standby_w: f32,
    pub cp_w: f32,
    pub cp_bg_vis: f32,
    pub rev_w: f32, // Instant 0.0 or 1.0 (FMVSS 111 safety cut)
    pub day_w: f32,
    pub effective_day_mode: bool,
    pub steer_deg: f32,
    pub has_live_steering: bool,
    pub camera_signal_live: bool,
    pub reverse_guides_on: bool,

    pub cam_z: f32,
    pub cam_vel: f32,
    pub cam_pose: [f32; 4], // [roll, yaw, pitch, motion_energy]
    pub col_a: [f32; 3],
    pub col_b: [f32; 3],

    pub pose_cp: Pose3D,
    pub pose_home: Pose3D,
    pub pose_set_rail: Pose3D,
    pub pose_set_pane: Pose3D,
    pub pose_fm: Pose3D,
    pub pose_maps: Pose3D,
    pub pose_standby: Pose3D,

    pub focus_pos: [f32; 2],
    pub ripple: f32,
    pub cp_wave: f32,

    // Home & CarPlay Status (#28)
    pub home_idx: usize,
    pub home_scroll: f32,
    pub home_scroll_vel: f32,
    pub dot_pos: [f32; 2],    // [lead, trail]
    pub bg_weights: [f32; 4], // [carplay, fm_usb, maps, settings]
    pub carplay_live: bool,
    pub carplay_status: CarPlayLinkStatus,
    pub carplay_device_name: StackStr<32>,
    pub carplay_fault_reason: StackStr<64>,
    pub glyph_a: [[f32; 2]; MORPH_N + 1],
    pub glyph_b: [[f32; 2]; MORPH_N + 1],

    // CarPlay Standby / Pairing (Z=2, #28)
    pub standby_mode: StandbyMode,
    pub standby_row_idx: usize,
    pub standby_row_y: f32,
    pub pairing_active: bool,
    pub pairing_remaining_s: f32,
    pub pairing_expired: bool,
    pub bt_adapter_name: StackStr<32>,

    // Reusable Zero-Box Confirmation Overlay (#28 & #29; 0 ms Reverse preempted!)
    pub confirm_active: Option<ConfirmKind>,
    pub confirm_w: f32,
    pub confirm_focus_right: bool,
    pub confirm_focus_x: f32,
    /// Brief calm status notice (e.g. if `CMUBOOT` unavailable in bench/sim), zero box.
    pub status_notice: StackStr<64>,

    // Settings
    pub set_zone: SettingsZone,
    pub set_cat_idx: usize,
    pub set_row_idx: usize,
    pub set_scroll_y: f32,
    pub cat_x: f32,
    pub row_screen_y: f32,
    pub set_scroll_meta: [f32; 4], // [scroll_y, last_sep_max_y, thumb_top, thumb_bot]
    pub scroll_vis: f32,
    pub rail_act: f32,
    pub adjust_w: f32,
    pub takeover_w: f32,
    pub slider_norm: f32,

    // FM / USB
    pub audio_source: AudioSource,
    pub usb_drive_state: UsbDriveState,
    pub usb_w: f32,
    pub fm_mode: FmMode,
    pub preset_idx: usize,
    pub tuned_freq: f32,
    pub fm_needle_x: f32,
    pub fm_preset_x: f32,
    pub fm_fine_w: f32,
    pub fm_energy: f32,
    pub audio_rms: f32,
    pub usb_idx: usize,
    pub usb_playing: bool,
    pub usb_pos_s: f32,

    // Volume
    pub vol_alpha: f32,
    pub vol_norm: f32,
    pub vol_label_w: f32,
    pub vol_rgb: [f32; 3],
    pub vol_stream: AudioStream,
    pub vol_level: u8,
    pub vol_muted: bool,
    pub vol_impulse: f32,
    pub active_call_secs: Option<u32>,

    // Offline Vector Maps (#24)
    pub map: MapFrameState,

    // Top bar telemetry
    pub clock_hour_24: u8,
    pub clock_min: u8,
    pub clock_valid: bool,
    pub date_label: StackStr<24>,
    pub is_24h: bool,
    pub outside_temp_f: Option<i16>,
}

impl Default for KodoFrameState {
    fn default() -> Self {
        Self {
            time_s: 0.0,
            awake: true,
            wake: 1.0,
            wake_text: 1.0,
            night_scrim_alpha: 0.0,
            screen: Screen::Home,
            prev_screen: Screen::Home,
            screen_w: [1.0, 0.0, 0.0],
            maps_w: 0.0,
            standby_w: 0.0,
            cp_w: 0.0,
            cp_bg_vis: 1.0,
            rev_w: 0.0,
            day_w: 0.0,
            effective_day_mode: false,
            steer_deg: -14.0,
            has_live_steering: true,
            camera_signal_live: true,
            reverse_guides_on: true,
            cam_z: 1.0,
            cam_vel: 0.0,
            cam_pose: [0.0; 4],
            col_a: [0.22, 0.56, 0.42],
            col_b: [0.12, 0.30, 0.28],
            pose_cp: Pose3D::default(),
            pose_home: Pose3D::default(),
            pose_set_rail: Pose3D::default(),
            pose_set_pane: Pose3D::default(),
            pose_fm: Pose3D::default(),
            pose_maps: Pose3D::default(),
            pose_standby: Pose3D::default(),
            focus_pos: [400.0, 236.0],
            ripple: 0.0,
            cp_wave: 2.0,
            home_idx: 0,
            home_scroll: 0.0,
            home_scroll_vel: 0.0,
            dot_pos: [0.0, 0.0],
            bg_weights: [1.0, 0.0, 0.0, 0.0],
            carplay_live: true,
            carplay_status: CarPlayLinkStatus::Connected,
            carplay_device_name: StackStr::from_str_trunc("Wireless CarPlay"),
            carplay_fault_reason: StackStr::new(),
            glyph_a: [[0.0; 2]; MORPH_N + 1],
            glyph_b: [[0.0; 2]; MORPH_N + 1],
            standby_mode: StandbyMode::Pairing,
            standby_row_idx: 0,
            standby_row_y: STANDBY_ROW_TOP,
            pairing_active: false,
            pairing_remaining_s: PAIRING_WINDOW_SECS,
            pairing_expired: false,
            bt_adapter_name: StackStr::from_str_trunc("Mazda Greenlight"),
            confirm_active: None,
            confirm_w: 0.0,
            confirm_focus_right: false,
            confirm_focus_x: 260.0,
            status_notice: StackStr::new(),
            set_zone: SettingsZone::Rail,
            set_cat_idx: 0,
            set_row_idx: 0,
            set_scroll_y: 0.0,
            cat_x: settings_cat_x(0, SETTINGS_CATS.len()),
            row_screen_y: SET_ROW_TOP,
            set_scroll_meta: [0.0, 0.0, 166.0, 260.0],
            scroll_vis: 0.0,
            rail_act: 1.0,
            adjust_w: 0.0,
            takeover_w: 0.0,
            slider_norm: 0.50,
            audio_source: AudioSource::Fm,
            usb_drive_state: UsbDriveState::Ready,
            usb_w: 0.0,
            fm_mode: FmMode::Presets,
            preset_idx: 2,
            tuned_freq: 91.5,
            fm_needle_x: 174.7,
            fm_preset_x: 333.6,
            fm_fine_w: 0.0,
            fm_energy: 0.74,
            audio_rms: 0.0,
            usb_idx: 0,
            usb_playing: true,
            usb_pos_s: 134.0,
            vol_alpha: 0.0,
            vol_norm: 0.60,
            vol_label_w: 0.0,
            vol_rgb: [0.96, 0.98, 1.0],
            vol_stream: AudioStream::Music,
            vol_level: 24,
            vol_muted: false,
            vol_impulse: 0.0,
            active_call_secs: None,
            map: MapFrameState::default(),
            clock_hour_24: 9,
            clock_min: 41,
            clock_valid: true,
            date_label: StackStr::from_str_trunc("SAT · DEC 5"),
            is_24h: false,
            outside_temp_f: Some(71),
        }
    }
}

pub struct KodoEngine {
    frame: KodoFrameState,
    actions: Vec<KodoAction>,
    settings: Vec<SettingCategory>,
    usb_tracks: Vec<UsbTrack>,
    paired_devices: Vec<PairedDeviceUi>,
    glyph_shapes: [GlyphShape; 4],
    pub(crate) springs: KodoSprings,

    // Core UI state
    pub(crate) tone: TonePreset,
    pub(crate) day_mode: bool,
    pub(crate) carplay_live: bool,
    pub(crate) awake: bool,
    pub(crate) deep_sleep_requested: bool,
    pub(crate) pending_sleep_after_reverse: bool,
    pub(crate) screen: Screen,
    pub(crate) prev_screen: Screen,
    pub(crate) hw_reverse_engaged: bool,
    pub(crate) user_navigated_from_boot: bool,

    // Home & CarPlay Standby / Pairing (#28)
    pub(crate) home_idx: usize,
    pub(crate) home_dragging: bool,
    pub(crate) carplay_device_name: StackStr<32>,
    pub(crate) carplay_fault: Option<StackStr<64>>,
    pub(crate) standby_mode: StandbyMode,
    pub(crate) standby_row_idx: usize,
    pub(crate) standby_wait_elapsed_s: f32,
    pub(crate) pairing_active: bool,
    pub(crate) pairing_remaining_s: f32,
    pub(crate) pairing_expired: bool,
    pub(crate) bt_adapter_name: StackStr<32>,

    // Reusable Zero-Box Focus Confirmation Overlay (#28 & #29)
    pub(crate) confirm: Option<ConfirmKind>,
    pub(crate) confirm_focus_right: bool,
    pub(crate) status_notice: StackStr<64>,
    pub(crate) status_notice_timer: f32,

    // Settings
    pub(crate) set_zone: SettingsZone,
    pub(crate) set_cat_idx: usize,
    pub(crate) set_row_idx: usize,
    pub(crate) set_scroll_idx: usize,
    carplay_status_text: StackStr<48>,
    system_storage_text: StackStr<48>,
    system_os_text: StackStr<48>,
    system_vip_text: StackStr<48>,
    vehicle_state: KodoVehicleState,
    vehicle_rows_scratch: Vec<SettingRow>,

    // FM / USB Audio
    pub(crate) audio_source: AudioSource,
    pub(crate) usb_drive_state: UsbDriveState,
    pub(crate) fm_mode: FmMode,
    pub(crate) preset_idx: usize,
    pub(crate) tuned_freq: f32,
    pub(crate) usb_idx: usize,
    pub(crate) usb_playing: bool,
    pub(crate) external_audio_rms: Option<f32>,

    // Reverse steering, camera signal & impulses
    pub(crate) steer_deg: f32,
    pub(crate) has_live_steering: bool,
    pub(crate) camera_signal_live: bool,
    pub(crate) ripple_energy: f32,
    pub(crate) cp_wave: f32,

    // Multi-stream opportunistic volume latch
    pub(crate) active_audio_stream: AudioStream,
    pub(crate) latched_vol_stream: Option<AudioStream>,
    pub(crate) vol_music: u8,
    pub(crate) vol_nav: u8,
    pub(crate) vol_phone: u8,
    pub(crate) music_muted: bool,
    pub(crate) vol_timer: f32,
    pub(crate) vol_impulse: f32,
    pub(crate) call_elapsed_s: Option<f32>,
    pub(crate) external_call_secs: Option<u32>,
    pub(crate) live_mode: bool,
    pub(crate) night_scrim_alpha: f32,
    pub(crate) live_rds: Option<LiveRdsOverlay>,

    // Offline Vector Maps (#24) — 100% zero-alloc inline state, zero hardcoded demo cities!
    pub(crate) map_pack_loaded: bool,
    pub(crate) map_pack_region: StackStr<48>,
    pub(crate) map_pack_center_lat: f64,
    pub(crate) map_pack_center_lon: f64,
    pub(crate) map_gps_valid: bool,
    pub(crate) map_vehicle_lat: f64,
    pub(crate) map_vehicle_lon: f64,
    pub(crate) map_vehicle_heading_deg: f32,
    pub(crate) map_vehicle_speed_mps: f32,
    pub(crate) map_pan_lat: f64,
    pub(crate) map_pan_lon: f64,
    pub(crate) map_panned: bool,
    pub(crate) map_dragging: bool,
    pub(crate) map_pan_vx_px: f32,
    pub(crate) map_pan_vy_px: f32,
    pub(crate) map_orientation: MapOrientation,
    pub(crate) map_heading_smoothed_deg: f32,
    pub(crate) map_guidance_state: MapGuidanceUiState,
    pub(crate) map_maneuver: HudManeuver,
    pub(crate) map_distance_to_maneuver_m: u32,
    pub(crate) map_remaining_distance_m: u32,
    pub(crate) map_eta_seconds: u32,
    pub(crate) map_road_name: StackStr<48>,
    pub(crate) map_destination_name: StackStr<48>,

    // Active touch direct-manipulation state
    pub(crate) drag: Option<TouchDrag>,
}

impl Default for KodoEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl KodoEngine {
    /// Initializes the Kodo Obsidian v1.3 engine for desktop simulator/preview, pre-allocating
    /// all tables, action ring, and 48-point focal glyph geometry so `step()` and `handle_input()`
    /// perform zero heap allocations.
    pub fn new() -> Self {
        let glyph_shapes = sample_all_glyphs();
        let springs = KodoSprings::new();
        let settings = default_settings_cats();
        let usb_tracks: Vec<UsbTrack> = USB_TRACKS.iter().map(|s| s.to_track()).collect();
        let mut paired_devices = Vec::with_capacity(MAX_PAIRED_DEVICES_UI);
        paired_devices.push(PairedDeviceUi::new("Wireless CarPlay", true, false));

        let mut engine = Self {
            frame: KodoFrameState::default(),
            actions: Vec::with_capacity(64),
            settings,
            usb_tracks,
            paired_devices,
            glyph_shapes,
            springs,
            tone: TonePreset::Adaptive,
            day_mode: false,
            carplay_live: true,
            awake: true,
            deep_sleep_requested: false,
            pending_sleep_after_reverse: false,
            screen: Screen::Home,
            prev_screen: Screen::Home,
            hw_reverse_engaged: false,
            user_navigated_from_boot: false,
            home_idx: 0,
            home_dragging: false,
            carplay_device_name: StackStr::from_str_trunc("Wireless CarPlay"),
            carplay_fault: None,
            standby_mode: StandbyMode::DeviceList,
            standby_row_idx: 0,
            standby_wait_elapsed_s: 0.0,
            pairing_active: false,
            pairing_remaining_s: PAIRING_WINDOW_SECS,
            pairing_expired: false,
            bt_adapter_name: StackStr::from_str_trunc("Mazda Greenlight"),
            confirm: None,
            confirm_focus_right: false,
            status_notice: StackStr::new(),
            status_notice_timer: 0.0,
            set_zone: SettingsZone::Rail,
            set_cat_idx: 0,
            set_row_idx: 0,
            set_scroll_idx: 0,
            carplay_status_text: StackStr::from_str_trunc("Connected · 60 FPS"),
            system_storage_text: StackStr::from_str_trunc("Temporary · RAM Only"),
            system_os_text: StackStr::from_str_trunc("v1.0.0 · i.MX6Q"),
            system_vip_text: StackStr::from_str_trunc("Offline"),
            vehicle_state: KodoVehicleState::default(),
            vehicle_rows_scratch: Vec::with_capacity(12),
            audio_source: AudioSource::Fm,
            usb_drive_state: UsbDriveState::Ready,
            fm_mode: FmMode::Presets,
            preset_idx: 2,
            tuned_freq: 91.5,
            usb_idx: 0,
            usb_playing: true,
            external_audio_rms: None,
            steer_deg: -14.0,
            has_live_steering: true,
            camera_signal_live: true,
            ripple_energy: 0.0,
            cp_wave: 2.0,
            active_audio_stream: AudioStream::Music,
            latched_vol_stream: None,
            vol_music: 24,
            vol_nav: 28,
            vol_phone: 30,
            music_muted: false,
            vol_timer: 0.0,
            vol_impulse: 0.0,
            call_elapsed_s: None,
            external_call_secs: None,
            live_mode: false,
            night_scrim_alpha: 0.0,
            live_rds: None,
            map_pack_loaded: false,
            map_pack_region: StackStr::new(),
            map_pack_center_lat: 0.0,
            map_pack_center_lon: 0.0,
            map_gps_valid: false,
            map_vehicle_lat: 0.0,
            map_vehicle_lon: 0.0,
            map_vehicle_heading_deg: 0.0,
            map_vehicle_speed_mps: 0.0,
            map_pan_lat: 0.0,
            map_pan_lon: 0.0,
            map_panned: false,
            map_dragging: false,
            map_pan_vx_px: 0.0,
            map_pan_vy_px: 0.0,
            map_orientation: MapOrientation::HeadingUp,
            map_heading_smoothed_deg: 0.0,
            map_guidance_state: MapGuidanceUiState::Idle,
            map_maneuver: HudManeuver::Straight,
            map_distance_to_maneuver_m: 0,
            map_remaining_distance_m: 0,
            map_eta_seconds: 0,
            map_road_name: StackStr::new(),
            map_destination_name: StackStr::new(),
            drag: None,
        };

        engine.rebuild_carplay_settings_rows();
        let poses = compute_3d_poses(&engine.springs);
        engine.sync_frame_from_state(poses, 0.0);
        engine
    }

    /// Initializes the Kodo Obsidian v1.3 engine with 100% honest live automotive defaults (#28 & #29):
    /// - Zero hardcoded demo strings (`"iPhone 17"`, `"SAT · DEC 5"`, fake LA FM callsigns, fake USB tracks)
    /// - `carplay_live = false`, `paired_devices = []` (first boot shows `"No iPhone Paired"` / `"Push to Pair"`)
    /// - `usb_tracks = []`, `usb_drive_state = Unplugged`, `usb_playing = false`
    /// - `clock_valid = false`, `outside_temp_f = None` (omits clock/date/temp until live RTC/CAN syncs)
    /// - `has_live_steering = false`, `steer_deg = 0.0`, `camera_signal_live = false` (FMVSS 111 honest degraded states)
    pub fn new_live() -> Self {
        let mut engine = Self::new();
        engine.live_mode = true;
        engine.carplay_live = false;
        engine.springs.cp_bg_vis.snap(0.0);
        engine.paired_devices.clear();
        engine.carplay_device_name.clear();
        engine.carplay_status_text.set_trunc("Standby · MFi Ready");
        engine.standby_mode = StandbyMode::Pairing;
        engine.usb_tracks.clear();
        engine.usb_drive_state = UsbDriveState::Unplugged;
        engine.usb_playing = false;
        engine.steer_deg = 0.0;
        engine.has_live_steering = false;
        engine.camera_signal_live = false;
        engine.springs.steer.snap(0.0);
        engine.frame.carplay_live = false;
        engine.frame.cp_bg_vis = 0.0;
        engine.frame.steer_deg = 0.0;
        engine.frame.has_live_steering = false;
        engine.frame.camera_signal_live = false;
        engine.frame.usb_playing = false;
        engine.frame.usb_drive_state = UsbDriveState::Unplugged;
        engine.frame.outside_temp_f = None;
        engine.frame.clock_valid = false;
        engine.frame.date_label.clear();
        engine.rebuild_carplay_settings_rows();
        let poses = compute_3d_poses(&engine.springs);
        engine.sync_frame_from_state(poses, 0.0);
        engine.actions.clear();
        engine
    }

    pub fn is_live_mode(&self) -> bool {
        self.live_mode
    }

    pub fn paired_devices(&self) -> &[PairedDeviceUi] {
        &self.paired_devices
    }

    /// Update the real paired iPhone list from BlueZ / `greenlight-persist` (#28).
    /// Rebuilds the dynamic `Settings -> CarPlay` paired rows in place with zero render-loop allocations.
    pub fn set_paired_devices(&mut self, devices: &[PairedDeviceUi]) {
        self.paired_devices.clear();
        for d in devices.iter().take(MAX_PAIRED_DEVICES_UI) {
            self.paired_devices.push(*d);
        }
        if !self.carplay_live {
            if let Some(first) = self.paired_devices.first() {
                self.carplay_device_name = first.name;
            } else {
                self.carplay_device_name.clear();
            }
        }
        let max_standby_row = self.paired_devices.len();
        if self.standby_row_idx > max_standby_row {
            self.standby_row_idx = max_standby_row;
        }
        if self.screen == Screen::CarPlayStandby
            && self.standby_mode == StandbyMode::DeviceList
            && self.paired_devices.is_empty()
            && self.carplay_fault.is_none()
        {
            self.standby_mode = StandbyMode::Pairing;
        }
        self.rebuild_carplay_settings_rows();
        self.sync_frame_immediate();
    }

    /// Synchronize timed 120 s Bluetooth discoverability state & real advertised BT adapter name (#28).
    pub fn set_pairing_state(
        &mut self,
        active: bool,
        remaining_s: f32,
        expired: bool,
        bt_name: &str,
    ) {
        self.pairing_active = active;
        self.pairing_remaining_s = remaining_s.clamp(0.0, PAIRING_WINDOW_SECS);
        self.pairing_expired = expired;
        if active && self.screen == Screen::CarPlayStandby {
            self.standby_mode = StandbyMode::Pairing;
        }
        if !bt_name.is_empty() {
            self.bt_adapter_name.set_trunc(bt_name);
        }
        self.sync_frame_immediate();
    }

    /// Update live hardware & persistence telemetry rows in `CarPlay` and `System` (#29).
    pub fn set_system_telemetry(
        &mut self,
        storage: &str,
        os_version: &str,
        vip_link: &str,
        carplay_status: &str,
    ) {
        self.carplay_status_text.set_trunc(carplay_status);
        self.system_storage_text.set_trunc(storage);
        self.system_os_text.set_trunc(os_version);
        self.system_vip_text.set_trunc(vip_link);
        if let Some(r) = self.find_setting_row_mut(SettingRowId::CarPlayStatus) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(carplay_status),
            };
        }
        if let Some(r) = self.find_setting_row_mut(SettingRowId::SystemStorage) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(storage),
            };
        }
        if let Some(r) = self.find_setting_row_mut(SettingRowId::SystemOsVersion) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(os_version),
            };
        }
        if let Some(r) = self.find_setting_row_mut(SettingRowId::SystemVipLink) {
            r.kind = SettingKind::Info {
                val: RowText::from_dynamic(vip_link),
            };
        }
        self.sync_frame_immediate();
    }

    /// Look up the current live index of a Settings category (`Audio`, `Vehicle`, `Display`,
    /// `CarPlay`, `System`), invariant across 4-tab and 5-tab capability layouts.
    pub fn category_index(&self, id: SettingCategoryId) -> Option<usize> {
        self.settings.iter().position(|c| c.id == id)
    }

    /// Look up any Settings row by its stable [`SettingRowId`].
    pub fn find_setting_row(&self, id: SettingRowId) -> Option<&SettingRow> {
        self.settings
            .iter()
            .flat_map(|c| c.rows.iter())
            .find(|r| r.id == id)
    }

    fn find_setting_row_mut(&mut self, id: SettingRowId) -> Option<&mut SettingRow> {
        self.settings
            .iter_mut()
            .flat_map(|c| c.rows.iter_mut())
            .find(|r| r.id == id)
    }

    /// Read-only view of the currently applied capability-gated OEM vehicle state (`#31`).
    pub fn vehicle_state(&self) -> &KodoVehicleState {
        &self.vehicle_state
    }

    /// Dynamically synchronize Kodo Settings with live-verified OEM vehicle hardware capabilities
    /// (`#31` Track 3, Kodo Rule 05):
    /// - Rebuilds `Audio` with verified `VBS_AM` EQ controls at top (preserving `Nav Ducking` & `Startup Vol Cap`).
    /// - Dynamically inserts/updates/removes the 5th `Vehicle` tab (`Audio · Vehicle · Display · CarPlay · System`)
    ///   strictly when >=1 verified ADD HUD or BCM control is active.
    /// - Shows the read-only `Amplifier` row in `System` strictly when `VBS_AM` EQ is verified.
    /// - Preserves focused category/row identity and cleanly exits `Adjust` if a focused row disappears.
    pub fn apply_vehicle_capabilities(&mut self, next: KodoVehicleState) {
        self.vehicle_state = next;

        // Snapshot active category & row identity before structural rebuild
        let prev_cat_id = self
            .settings
            .get(self.set_cat_idx)
            .map(|c| c.id)
            .unwrap_or(SettingCategoryId::Audio);
        let prev_row_id = self
            .settings
            .get(self.set_cat_idx)
            .and_then(|c| c.rows.get(self.set_row_idx))
            .map(|r| r.id);

        // 1. Rebuild Audio tab: verified VBS_AM EQ rows first, then preserved Nav Ducking & Startup Vol Cap
        let nav_duck_row = self
            .find_setting_row(SettingRowId::AudioNavDucking)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_AUDIO].rows[AUDIO_ROW_NAV_DUCKING]);
        let startup_cap_row = self
            .find_setting_row(SettingRowId::AudioStartupVolCap)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_AUDIO].rows[AUDIO_ROW_STARTUP_VOL_CAP]);
        if let Some(audio_idx) = self.category_index(SettingCategoryId::Audio) {
            let rows = &mut self.settings[audio_idx].rows;
            rows.clear();
            for &param in &AUDIO_EQ_UI_ORDER {
                if next.eq_verified[audio_eq_param_slot(param)] {
                    rows.push(next.build_audio_eq_row(param));
                }
            }
            rows.push(nav_duck_row);
            rows.push(startup_cap_row);
        }

        // 2. Dynamically insert / update / remove the 5th "Vehicle" tab at index 1
        //    Order: Audio · Vehicle · Display · CarPlay · System (156px pitch).
        let wants_vehicle = next.has_any_vehicle();
        let existing_vehicle_idx = self.category_index(SettingCategoryId::Vehicle);
        if wants_vehicle {
            let mut vehicle_rows = core::mem::take(&mut self.vehicle_rows_scratch);
            vehicle_rows.clear();
            let bcm_has_hud_brightness =
                next.bcm_verified[vehicle_setting_key_slot(VehicleSettingKey::HudBrightness)];
            let mut inserted_hud_pct = false;
            for &key in &VEHICLE_BCM_UI_ORDER {
                if key == VehicleSettingKey::HudBrightness
                    && !bcm_has_hud_brightness
                    && next.hud_verified
                {
                    vehicle_rows.push(next.build_hud_brightness_percent_row());
                    inserted_hud_pct = true;
                }
                if next.bcm_verified[vehicle_setting_key_slot(key)] {
                    vehicle_rows.push(next.build_vehicle_setting_row(key));
                }
            }
            if next.hud_verified && !bcm_has_hud_brightness && !inserted_hud_pct {
                vehicle_rows.push(next.build_hud_brightness_percent_row());
            }

            if let Some(v_idx) = existing_vehicle_idx {
                self.settings[v_idx].rows.clear();
                self.settings[v_idx].rows.extend_from_slice(&vehicle_rows);
                self.vehicle_rows_scratch = vehicle_rows;
            } else {
                let mut rows = Vec::with_capacity(12);
                rows.extend_from_slice(&vehicle_rows);
                self.vehicle_rows_scratch = vehicle_rows;
                let insert_at = self
                    .category_index(SettingCategoryId::Audio)
                    .map(|i| i + 1)
                    .unwrap_or(0)
                    .min(self.settings.len());
                self.settings.insert(
                    insert_at,
                    SettingCategory {
                        id: SettingCategoryId::Vehicle,
                        name: SettingCategoryId::Vehicle.title(),
                        rows,
                    },
                );
            }
        } else if let Some(v_idx) = existing_vehicle_idx {
            let removed = self.settings.remove(v_idx);
            self.vehicle_rows_scratch = removed.rows;
            self.vehicle_rows_scratch.clear();
        }

        // 3. Rebuild System tab: optional read-only Amplifier row ONLY when VBS_AM EQ is verified
        let rev_guides_row = self
            .find_setting_row(SettingRowId::SystemReverseGuides)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_SYSTEM].rows[SYSTEM_ROW_REVERSE_GUIDES]);
        let reboot_row = SETTINGS_CATS[CAT_SYSTEM].rows[SYSTEM_ROW_REBOOT_STOCK];
        let clear_pairings_row = SETTINGS_CATS[CAT_SYSTEM].rows[SYSTEM_ROW_CLEAR_PAIRINGS];
        if let Some(sys_idx) = self.category_index(SettingCategoryId::System) {
            let rows = &mut self.settings[sys_idx].rows;
            rows.clear();
            rows.push(rev_guides_row);
            rows.push(reboot_row);
            rows.push(clear_pairings_row);
            if next.has_any_eq() {
                rows.push(SettingRow {
                    id: SettingRowId::SystemAmplifier,
                    label: RowText::Static("Amplifier"),
                    kind: SettingKind::Info {
                        val: RowText::Static(if next.bose_amp_present {
                            "Bose External"
                        } else {
                            "Standard"
                        }),
                    },
                });
            }
            rows.push(SettingRow {
                id: SettingRowId::SystemStorage,
                label: RowText::Static("Storage"),
                kind: SettingKind::Info {
                    val: RowText::Dynamic(self.system_storage_text),
                },
            });
            rows.push(SettingRow {
                id: SettingRowId::SystemOsVersion,
                label: RowText::Static("Greenlight OS"),
                kind: SettingKind::Info {
                    val: RowText::Dynamic(self.system_os_text),
                },
            });
            rows.push(SettingRow {
                id: SettingRowId::SystemVipLink,
                label: RowText::Static("MCU / VIP Link"),
                kind: SettingKind::Info {
                    val: RowText::Dynamic(self.system_vip_text),
                },
            });
        }

        // 4. Restore focused category & row identity safely
        if let Some(new_cat_idx) = self.category_index(prev_cat_id) {
            self.set_cat_idx = new_cat_idx;
            let row_count = self.settings[new_cat_idx].rows.len();
            if let Some(target_row_id) = prev_row_id {
                if let Some(new_row_idx) = self.settings[new_cat_idx]
                    .rows
                    .iter()
                    .position(|r| r.id == target_row_id)
                {
                    self.set_row_idx = new_row_idx;
                } else {
                    self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                }
            } else {
                self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
            }
        } else {
            self.set_cat_idx = 0;
            self.set_row_idx = 0;
            self.set_scroll_idx = 0;
            self.set_zone = SettingsZone::Rail;
        }

        let snap_scroll = self.screen != Screen::Settings;
        self.sync_settings_scroll(snap_scroll);
        if snap_scroll {
            self.springs
                .cat_x
                .snap(settings_cat_x(self.set_cat_idx, self.settings.len()));
        }
        if let Some(norm) = self.focused_slider_norm() {
            if self.set_zone == SettingsZone::Adjust {
                self.springs.slider_norm.target = norm;
            } else {
                self.springs.slider_norm.snap(norm);
            }
        }
        self.sync_frame_immediate();
    }

    /// Update the real USB drive state and scanned track list (#29).
    pub fn set_usb_tracks(&mut self, drive_state: UsbDriveState, tracks: &[UsbTrack]) {
        self.usb_drive_state = drive_state;
        self.usb_tracks.clear();
        self.usb_tracks.extend_from_slice(tracks);
        if self.usb_tracks.is_empty() {
            self.usb_idx = 0;
            self.usb_playing = false;
        } else if self.usb_idx >= self.usb_tracks.len() {
            self.usb_idx = 0;
        }
        self.sync_frame_immediate();
    }

    /// Display a brief, calm, zero-box status notice (e.g. if `CMUBOOT` is unavailable in bench/sim).
    pub fn set_status_notice(&mut self, msg: Option<&str>) {
        match msg {
            Some(s) if !s.is_empty() => {
                self.status_notice.set_trunc(s);
                self.status_notice_timer = 3.5;
            }
            _ => {
                self.status_notice.clear();
                self.status_notice_timer = 0.0;
            }
        }
        self.sync_frame_immediate();
    }

    /// Open the Reusable Zero-Box Focus Confirmation Overlay (0 ms preempted by hardware Reverse!).
    pub fn open_confirm(&mut self, kind: ConfirmKind) {
        if self.hw_reverse_engaged && !matches!(kind, ConfirmKind::SspPasskey { .. }) {
            return;
        }
        let default_right = kind.default_focus_right();
        self.confirm = Some(kind);
        self.confirm_focus_right = default_right;
        self.springs
            .confirm_focus_x
            .snap(if default_right { 540.0 } else { 260.0 });
        self.sync_frame_immediate();
    }

    /// Close any open confirmation overlay cleanly (emitting `RespondSspConfirm { accepted: false }` if SSP).
    pub fn cancel_confirm(&mut self) {
        if let Some(kind) = self.confirm.take()
            && matches!(kind, ConfirmKind::SspPasskey { .. })
        {
            self.push_action(KodoAction::RespondSspConfirm { accepted: false });
        }
        self.sync_frame_immediate();
    }

    fn confirm_focused_overlay(&mut self) {
        let Some(kind) = self.confirm.take() else {
            return;
        };
        let accepted = self.confirm_focus_right;
        match kind {
            ConfirmKind::SspPasskey { .. } => {
                self.push_action(KodoAction::RespondSspConfirm { accepted });
            }
            ConfirmKind::RebootToStock => {
                if accepted {
                    self.push_action(KodoAction::RequestRebootToStock);
                }
            }
            ConfirmKind::ClearPairings => {
                if accepted {
                    self.push_action(KodoAction::RequestClearPairings);
                }
            }
        }
        self.sync_frame_immediate();
    }

    fn rebuild_carplay_settings_rows(&mut self) {
        let Some(cp_cat_idx) = self.category_index(SettingCategoryId::CarPlay) else {
            return;
        };
        let cat = &mut self.settings[cp_cat_idx];
        // Preserve current Auto-Launch & Commander Home states
        let auto_launch_row = cat
            .rows
            .iter()
            .find(|r| r.id == SettingRowId::CarPlayAutoLaunch)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_CARPLAY].rows[CARPLAY_ROW_AUTO_LAUNCH]);
        let cmd_home_row = cat
            .rows
            .iter()
            .find(|r| r.id == SettingRowId::CarPlayCommanderHome)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_CARPLAY].rows[CARPLAY_ROW_COMMANDER_HOME]);
        let pair_new_row = SETTINGS_CATS[CAT_CARPLAY].rows[CARPLAY_ROW_PAIR_NEW];

        cat.rows.clear();
        cat.rows.push(auto_launch_row);
        cat.rows.push(cmd_home_row);
        cat.rows.push(pair_new_row);

        for (i, dev) in self.paired_devices.iter().enumerate() {
            let hint = if dev.connected {
                RowText::Static("Connected")
            } else if dev.connecting {
                RowText::Static("Connecting…")
            } else {
                RowText::Static("Connect  ›")
            };
            cat.rows.push(SettingRow {
                id: SettingRowId::CarPlayPairedDevice(i),
                label: RowText::Dynamic(StackStr::from_str_trunc(dev.name.as_str())),
                kind: SettingKind::Action {
                    hint,
                    action: SettingsRowAction::ConnectPairedDevice(i),
                },
            });
        }

        cat.rows.push(SettingRow {
            id: SettingRowId::CarPlayStatus,
            label: RowText::Static("Status"),
            kind: SettingKind::Info {
                val: RowText::Dynamic(self.carplay_status_text),
            },
        });

        if self.set_cat_idx == cp_cat_idx {
            let max_idx = cat.rows.len().saturating_sub(1);
            if self.set_row_idx > max_idx {
                self.set_row_idx = max_idx;
            }
            self.sync_settings_scroll(false);
        }
    }

    /// Processes a single hardware Commander, Touch, or Car HAL input with zero heap allocations.
    pub fn handle_input(&mut self, input: KodoInput, now_s: f64) {
        match input {
            KodoInput::CommanderRotate(delta) => self.cmd_rotate(delta as i32),
            KodoInput::KeyPress(key) => self.handle_key(key),
            KodoInput::VolumeDelta(delta) => self.adjust_volume(delta as i32),
            KodoInput::Touch { kind, x, y } => self.handle_touch(kind, x, y, now_s),
            KodoInput::ReverseChanged { engaged } => self.handle_reverse_changed(engaged),
            KodoInput::IlluminationChanged { day_mode } => {
                let prev_eff = self.effective_day_mode();
                self.day_mode = day_mode;
                let new_eff = self.effective_day_mode();
                if new_eff != prev_eff {
                    self.push_action(KodoAction::SetDayMode(new_eff));
                }
            }
            KodoInput::SteeringAngleDeg(deg) => {
                if deg.is_finite() {
                    self.steer_deg = deg.clamp(-32.0, 32.0);
                    self.has_live_steering = true;
                }
            }
            KodoInput::CameraSignalChanged(live) => {
                self.camera_signal_live = live;
            }
            KodoInput::CarPlayConnected(connected) => self.handle_carplay_connected(connected),
            KodoInput::CarPlayDeviceName(name) => {
                if !name.is_empty() {
                    self.carplay_device_name = name;
                }
            }
            KodoInput::CarPlayFault(fault) => {
                self.carplay_fault = fault.filter(|s| !s.is_empty());
                if self.carplay_fault.is_some()
                    && self.screen == Screen::CarPlayStandby
                    && !self.carplay_live
                {
                    self.standby_mode = StandbyMode::Fault;
                }
            }
            KodoInput::SspConfirmRequest {
                device_name,
                passkey,
            } => {
                self.open_confirm(ConfirmKind::SspPasskey {
                    passkey,
                    device_name,
                });
            }
            KodoInput::SspConfirmCleared => {
                if matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                    self.confirm = None;
                }
            }
            KodoInput::WakeSleep { awake } => self.set_awake(awake),
            KodoInput::ActiveAudioStreamChanged(stream) => {
                let prev = self.active_audio_stream;
                self.active_audio_stream = stream;
                if !self.live_mode {
                    if stream == AudioStream::Phone && prev != AudioStream::Phone {
                        self.call_elapsed_s = Some(0.0);
                    } else if stream != AudioStream::Phone {
                        self.call_elapsed_s = None;
                    }
                }
            }
            KodoInput::ExternalAudioRms(rms) => {
                self.external_audio_rms =
                    rms.map(|v| if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 });
            }
            KodoInput::ClockSync {
                hour_24,
                minute,
                date_label,
                clock_valid,
                outside_temp_f,
            } => {
                self.frame.clock_hour_24 = hour_24.min(23);
                self.frame.clock_min = minute.min(59);
                self.frame.date_label = date_label;
                self.frame.clock_valid = clock_valid;
                self.frame.outside_temp_f = outside_temp_f;
            }
            KodoInput::SetTone(tone) => {
                self.tone = tone;
            }
            KodoInput::SetAudioSource(src) => {
                self.set_audio_source(src);
            }
            KodoInput::GoScreen(scr) => {
                if scr == Screen::Reverse {
                    self.enter_reverse(false);
                } else if !(self.screen == Screen::Reverse && self.hw_reverse_engaged) {
                    if scr != Screen::Home {
                        self.user_navigated_from_boot = true;
                    }
                    // Host-driven programmatic screen sync (e.g. ModeArbitrator / glctl) MUST NOT
                    // push FocusCarPlay / ReturnFromCarPlay actions back into DaemonSubsystems (P0-4).
                    self.go_screen_silent(scr);
                }
            }
            KodoInput::SetNightScrim(alpha) => {
                if alpha.is_finite() {
                    self.night_scrim_alpha = alpha.clamp(0.0, 1.0);
                }
            }
            KodoInput::CallTimerSync(secs) => {
                self.external_call_secs = secs;
                if secs.is_none() {
                    self.call_elapsed_s = None;
                }
            }
            KodoInput::AudioVolumeSync {
                stream,
                level,
                muted,
                show_overlay,
            } => {
                let clamped = match stream {
                    AudioStream::Music => level.min(40),
                    AudioStream::Nav | AudioStream::Phone => level.clamp(4, 40),
                };
                match stream {
                    AudioStream::Music => {
                        self.vol_music = clamped;
                        self.music_muted = muted;
                    }
                    AudioStream::Nav => self.vol_nav = clamped,
                    AudioStream::Phone => self.vol_phone = clamped,
                }
                if show_overlay {
                    self.latched_vol_stream = Some(stream);
                    self.vol_timer = 2.4;
                    self.vol_impulse = 1.0;
                }
            }
            KodoInput::MapPackChanged {
                loaded,
                region,
                center_lat,
                center_lon,
            } => {
                let was_loaded = self.map_pack_loaded;
                self.map_pack_loaded = loaded;
                self.map_pack_region = if loaded { region } else { StackStr::new() };
                if loaded {
                    if let Some(c) = GeoCoord::new(center_lat, center_lon) {
                        self.map_pack_center_lat = c.lat_deg;
                        self.map_pack_center_lon = c.lon_deg;
                    }
                    if !was_loaded && !self.map_gps_valid {
                        // Honest No-GPS overview zoom (z=12) centered on real pack bounds
                        self.springs.map_zoom.snap(MAP_ZOOM_DEFAULT_OVERVIEW);
                        self.map_panned = false;
                        self.map_pan_vx_px = 0.0;
                        self.map_pan_vy_px = 0.0;
                    }
                } else {
                    self.map_panned = false;
                    self.map_pan_vx_px = 0.0;
                    self.map_pan_vy_px = 0.0;
                }
            }
            KodoInput::MapGpsFix {
                lat_deg,
                lon_deg,
                heading_deg,
                speed_mps,
            } => {
                if let Some(c) = GeoCoord::new(lat_deg, lon_deg) {
                    let was_valid = self.map_gps_valid;
                    self.map_gps_valid = true;
                    self.map_vehicle_lat = c.lat_deg;
                    self.map_vehicle_lon = c.lon_deg;
                    if heading_deg.is_finite() {
                        self.map_vehicle_heading_deg = heading_deg.rem_euclid(360.0);
                    }
                    if speed_mps.is_finite() {
                        self.map_vehicle_speed_mps = speed_mps.clamp(0.0, 120.0);
                    }
                    if !was_valid {
                        // First GPS lock: glide smoothly into driving zoom (z=15) & vehicle heading
                        self.springs.map_zoom.target = MAP_ZOOM_DEFAULT_DRIVING;
                        if self.map_orientation == MapOrientation::HeadingUp {
                            self.map_heading_smoothed_deg = self.map_vehicle_heading_deg;
                        }
                    }
                }
            }
            KodoInput::MapGpsLost => {
                self.map_gps_valid = false;
                self.map_vehicle_speed_mps = 0.0;
                if !self.map_panned {
                    self.springs.map_zoom.target = MAP_ZOOM_DEFAULT_OVERVIEW;
                }
            }
            KodoInput::MapGuidanceUpdated {
                state,
                maneuver,
                distance_to_maneuver_m,
                remaining_distance_m,
                eta_seconds,
                road_name,
                destination_name,
            } => {
                self.map_guidance_state = state;
                self.map_maneuver = maneuver;
                self.map_distance_to_maneuver_m = distance_to_maneuver_m;
                self.map_remaining_distance_m = remaining_distance_m;
                self.map_eta_seconds = eta_seconds;
                self.map_road_name = road_name;
                self.map_destination_name = destination_name;
            }
            KodoInput::MapSetZoom(z) => {
                if z.is_finite() {
                    self.springs.map_zoom.target = z.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
                }
            }
            KodoInput::MapSetOrientation(orient) => {
                self.map_orientation = orient;
            }
            KodoInput::MapRecenter => {
                self.recenter_map();
            }
            KodoInput::VehicleCapabilitiesUpdated(state) => {
                self.apply_vehicle_capabilities(state);
            }
            KodoInput::FocusSettingsCategory(cat_id) => {
                if !(self.screen == Screen::Reverse && self.hw_reverse_engaged)
                    && let Some(idx) = self.category_index(cat_id)
                {
                    self.set_cat_idx = idx;
                    self.set_row_idx = 0;
                    self.set_scroll_idx = 0;
                    self.set_zone = SettingsZone::Rail;
                    self.sync_settings_scroll(true);
                }
            }
        }

        // Keep discrete & immediate fields (especially 0ms Reverse rev_w and 1:1 touch drag) live right away.
        self.sync_frame_immediate();
    }

    /// Advances all critically-damped springs, 3D projective poses, 48-point focal glyph morph,
    /// audio breath, USB progress, BT 120 s countdown, and timers by `dt_s` with strictly zero heap allocations.
    pub fn step(&mut self, dt_s: f32, now_s: f64) -> &KodoFrameState {
        let dt = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.035)
        } else {
            0.0
        };
        let t_sec = now_s as f32;
        self.frame.time_s = t_sec;

        // Track standby reconnect wait time (`"Connecting…"` -> `"Waiting for iPhone"` after ~15 s)
        if !self.carplay_live && !self.paired_devices.is_empty() && self.carplay_fault.is_none() {
            self.standby_wait_elapsed_s = (self.standby_wait_elapsed_s + dt).min(60.0);
        } else {
            self.standby_wait_elapsed_s = 0.0;
        }

        // Local 120 s timed BT discoverability countdown (daemon enforces authoritative expiry too!)
        if self.pairing_active {
            self.pairing_remaining_s = (self.pairing_remaining_s - dt).max(0.0);
            if self.pairing_remaining_s <= 0.0 {
                self.pairing_active = false;
                self.pairing_expired = true;
                self.push_action(KodoAction::CancelBtPairing { expired: true });
            }
        }

        // Auto-expire calm status notice
        if self.status_notice_timer > 0.0 {
            self.status_notice_timer = (self.status_notice_timer - dt).max(0.0);
            if self.status_notice_timer == 0.0 {
                self.status_notice.clear();
            }
        }

        self.springs.wake.target = if self.awake { 1.0 } else { 0.0 };
        if !self.home_dragging {
            let target_stop = self.home_idx as f32;
            self.springs.home_scroll.target = target_stop;
            self.springs.dot_lead.target = target_stop;
            self.springs.dot_trail.target = target_stop;
        }

        let is_rev = self.screen == Screen::Reverse;
        let base_screen = if is_rev { self.prev_screen } else { self.screen };

        self.springs.home_w.target = if base_screen == Screen::Home { 1.0 } else { 0.0 };
        self.springs.set_w.target = if base_screen == Screen::Settings { 1.0 } else { 0.0 };
        self.springs.fm_w.target = if base_screen == Screen::Fm { 1.0 } else { 0.0 };
        self.springs.maps_w.target = if base_screen == Screen::Maps { 1.0 } else { 0.0 };
        self.springs.map_recenter_w.target =
            if base_screen == Screen::Maps && self.map_pack_loaded && self.map_panned {
                1.0
            } else {
                0.0
            };
        self.springs.standby_w.target = if base_screen == Screen::CarPlayStandby {
            1.0
        } else {
            0.0
        };

        // Smooth shortest-arc heading tracking & iOS inertial map pan deceleration (#24)
        let target_hdg = if self.map_gps_valid && self.map_orientation == MapOrientation::HeadingUp
        {
            self.map_vehicle_heading_deg
        } else {
            0.0
        };
        let mut hdg_diff = (target_hdg - self.map_heading_smoothed_deg).rem_euclid(360.0);
        if hdg_diff > 180.0 {
            hdg_diff -= 360.0;
        }
        let hdg_alpha = 1.0 - (-10.0 * dt).exp();
        self.map_heading_smoothed_deg =
            (self.map_heading_smoothed_deg + hdg_diff * hdg_alpha).rem_euclid(360.0);

        if self.screen == Screen::Maps
            && !self.map_dragging
            && self.map_pack_loaded
            && (self.map_pan_vx_px.abs() > 4.0 || self.map_pan_vy_px.abs() > 4.0)
        {
            let step_dx = self.map_pan_vx_px * dt;
            let step_dy = self.map_pan_vy_px * dt;
            self.apply_map_pan_screen_delta(step_dx, step_dy);
            let decay = (-5.5 * dt).exp();
            self.map_pan_vx_px *= decay;
            self.map_pan_vy_px *= decay;
        } else if !self.map_dragging || self.screen != Screen::Maps {
            self.map_dragging = false;
            self.map_pan_vx_px = 0.0;
            self.map_pan_vy_px = 0.0;
        }
        self.springs.standby_row_y.target =
            STANDBY_ROW_TOP + (self.standby_row_idx as f32) * STANDBY_ROW_PITCH;
        self.springs.cp_w.target = if base_screen == Screen::CarPlay { 1.0 } else { 0.0 };
        self.springs.day_w.target = if self.effective_day_mode() { 1.0 } else { 0.0 };
        self.springs.steer.target = if self.has_live_steering {
            self.steer_deg
        } else {
            0.0
        };

        // Confirmation overlay spring (strictly 0.0 during FMVSS 111 Reverse!)
        self.springs.confirm_w.target = if !is_rev && self.confirm.is_some() {
            1.0
        } else {
            0.0
        };
        self.springs.confirm_focus_x.target = if self.confirm_focus_right { 540.0 } else { 260.0 };

        // Safety Rule (FMVSS 111): Reverse Camera is an INSTANT 0ms direct hardware cut — ZERO spring delay!
        self.springs.rev_w.snap(if is_rev { 1.0 } else { 0.0 });
        if is_rev {
            self.springs.confirm_w.snap(0.0);
        }

        // Continuous live Home backdrop weights driven by home_scroll.v
        self.update_home_backdrop_targets(base_screen, is_rev);

        // CarPlay-Primary 3-Level Z-Depth Hierarchy: 0 = CarPlay, 1 = Home, 2 = FM/USB, Maps, Settings, or Standby
        self.springs.cam_z.target = match base_screen {
            Screen::CarPlay => 0.0,
            Screen::Home => 1.0,
            Screen::Fm
            | Screen::Maps
            | Screen::Settings
            | Screen::CarPlayStandby
            | Screen::Reverse => 2.0,
        };
        self.springs.cat_x.target = settings_cat_x(self.set_cat_idx, self.settings.len());

        self.springs.row_y.target = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH;
        let set_row_len = self.settings[self.set_cat_idx].rows.len();
        let is_scrollable = set_row_len > SET_VISIBLE_ROWS;
        let scroll_activity = (self.springs.set_scroll_y.vel.abs() / 260.0).min(1.0);
        self.springs.scroll_vis.target = if is_scrollable && self.set_zone != SettingsZone::Adjust {
            if self.set_zone == SettingsZone::Rail {
                0.30
            } else {
                0.48 + 0.44 * scroll_activity
            }
        } else {
            0.0
        };
        self.springs.rail_act.target = if self.set_zone == SettingsZone::Rail {
            1.0
        } else {
            0.0
        };
        self.springs.adjust_w.target = if self.set_zone == SettingsZone::Adjust {
            1.0
        } else {
            0.0
        };

        let active_slider = self.active_slider_norm();
        self.springs.takeover_w.target = if active_slider.is_some() { 1.0 } else { 0.0 };
        if let Some(norm) = active_slider {
            self.springs.slider_norm.target = norm;
        } else if let Some(norm) = self.focused_slider_norm()
            && self.springs.takeover_w.v < 0.04
        {
            self.springs.slider_norm.snap(norm);
        }

        // USB Lossless track playback progress tick
        let is_usb = self.audio_source == AudioSource::Usb;
        if is_usb
            && self.usb_playing
            && !self.music_muted
            && self.awake
            && !self.usb_tracks.is_empty()
        {
            let dur = self.usb_tracks[self.usb_idx].dur_s;
            let pos = self.usb_tracks[self.usb_idx].pos_s + dt;
            if pos >= dur {
                self.usb_tracks[self.usb_idx].pos_s = 0.0;
                self.usb_idx = (self.usb_idx + 1) % self.usb_tracks.len();
                self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
            } else {
                self.usb_tracks[self.usb_idx].pos_s = pos;
            }
        }

        let trk = self.usb_tracks.get(self.usb_idx).copied();
        let st = station_for_freq(self.tuned_freq);
        self.springs.usb_w.target = if is_usb { 1.0 } else { 0.0 };
        self.springs.fm_needle_x.target = if is_usb {
            let frac = trk
                .map(|t| (t.pos_s / t.dur_s.max(1.0)).clamp(0.0, 1.0))
                .unwrap_or(0.0);
            36.0 + frac * 728.0
        } else {
            freq_to_x(self.tuned_freq)
        };
        self.springs.fm_preset_x.target = preset_center_x(self.preset_idx);
        self.springs.fm_fine_w.target = if !is_usb && self.fm_mode == FmMode::FineTune {
            1.0
        } else {
            0.0
        };
        self.springs.fm_energy.target = if is_usb {
            if trk.is_none() {
                0.14
            } else if self.usb_playing {
                trk.map(|t| t.energy).unwrap_or(0.25)
            } else {
                0.25
            }
        } else {
            st.energy
        };

        // Smoothed musical low-pass RMS envelope (TLV320AIC310x external feed or synthetic fallback)
        let eff_music_vol = if self.music_muted { 0 } else { self.vol_music };
        let audio_running = !is_usb || (self.usb_playing && trk.is_some());
        let audio_rms = if self.audio_breath_enabled() && eff_music_vol > 0 && audio_running {
            if let Some(ext) = self.external_audio_rms {
                ext
            } else {
                let tempo = if is_usb {
                    trk.map(|t| t.tempo).unwrap_or(1.2)
                } else {
                    st.tempo
                };
                let phrase = 0.5 + 0.5 * (t_sec * tempo * 0.7 + (t_sec * 0.45).sin() * 1.4).sin();
                let pulse = (0.5 + 0.5 * (t_sec * tempo * 2.1).sin()).powi(2);
                (0.35 * phrase + 0.65 * pulse) * ((eff_music_vol as f32) / 24.0).min(1.0)
            }
        } else {
            0.0
        };

        // CarPlay wireless arrival shimmer sweep
        if self.cp_wave < 1.5 {
            self.cp_wave += dt * 1.15;
        }

        // Active phone call elapsed timer
        if let Some(elapsed) = self.call_elapsed_s.as_mut() {
            *elapsed += dt;
        }

        // Context-bound Volume latch: stays latched while overlay is visible; unbinds on dismiss
        if self.vol_timer > 0.0 {
            self.vol_timer = (self.vol_timer - dt).max(0.0);
            if self.vol_timer == 0.0 && self.springs.vol_alpha.v < 0.06 {
                self.latched_vol_stream = None;
            }
        } else if self.springs.vol_alpha.v < 0.05 {
            self.latched_vol_stream = None;
        }

        let cur_vol_stream = self.latched_vol_stream.unwrap_or(self.active_audio_stream);
        let is_cur_muted = cur_vol_stream == AudioStream::Music && self.music_muted;
        let cur_vol_level = if is_cur_muted {
            0
        } else {
            self.stream_volume(cur_vol_stream)
        };
        let v_cols = get_vol_stream_colors(cur_vol_stream);

        self.springs.vol_alpha.target = if self.vol_timer > 0.0 && self.awake {
            1.0
        } else {
            0.0
        };
        self.springs.vol_norm.target = (cur_vol_level as f32) / 40.0;
        self.springs.vol_label_w.target =
            if matches!(cur_vol_stream, AudioStream::Nav | AudioStream::Phone) {
                1.0
            } else {
                0.0
            };
        self.springs.vol_cr.target = v_cols[0];
        self.springs.vol_cg.target = v_cols[1];
        self.springs.vol_cb.target = v_cols[2];
        self.vol_impulse = (self.vol_impulse - dt * 2.4).max(0.0);

        // Ambient focus aura target
        let cur_row_screen_y = self.springs.row_y.v - self.springs.set_scroll_y.v;
        match base_screen {
            Screen::Home => {
                self.springs.focus_x.target = 400.0;
                self.springs.focus_y.target = 236.0;
            }
            Screen::Maps => {
                self.springs.focus_x.target = 400.0;
                self.springs.focus_y.target = if self.map_pack_loaded { 326.0 } else { 266.0 };
            }
            Screen::CarPlayStandby => {
                self.springs.focus_x.target = 400.0;
                self.springs.focus_y.target = match self.standby_mode {
                    StandbyMode::Pairing => 266.0,
                    StandbyMode::DeviceList => self.springs.standby_row_y.target,
                    StandbyMode::Fault => 266.0,
                };
            }
            Screen::Settings => {
                if active_slider.is_some() {
                    self.springs.focus_x.target = 296.0 + self.springs.slider_norm.target * 330.0;
                    self.springs.focus_y.target = cur_row_screen_y;
                } else {
                    self.springs.focus_x.target = if self.set_zone == SettingsZone::Rail {
                        self.springs.cat_x.target
                    } else {
                        400.0
                    };
                    self.springs.focus_y.target = if self.set_zone == SettingsZone::Rail {
                        102.0
                    } else {
                        cur_row_screen_y
                    };
                }
            }
            _ => {
                let on_wave = is_usb || self.fm_mode == FmMode::FineTune;
                self.springs.focus_x.target = if on_wave {
                    self.springs.fm_needle_x.target
                } else {
                    self.springs.fm_preset_x.target
                };
                self.springs.focus_y.target = if on_wave { 266.0 } else { 396.0 };
            }
        }

        // Atmospheric two-stop target palette
        let cols = self.target_colors();
        self.springs.c_ar.target = cols.col_a[0];
        self.springs.c_ag.target = cols.col_a[1];
        self.springs.c_ab.target = cols.col_a[2];
        self.springs.c_br.target = cols.col_b[0];
        self.springs.c_bg.target = cols.col_b[1];
        self.springs.c_bb.target = cols.col_b[2];

        // Integrate all springs
        self.springs.step_all(dt, self.home_dragging);

        // Guarantee 0ms Reverse & 1:1 Home finger-drag backdrops stay exact after spring step
        self.springs.rev_w.snap(if is_rev { 1.0 } else { 0.0 });
        if is_rev {
            self.springs.confirm_w.snap(0.0);
        }
        if self.home_dragging && base_screen == Screen::Home && !is_rev {
            self.sync_home_drag_backdrops();
        }

        // Compute 3D projective poses and feed camera targets back into camera springs
        let poses = compute_3d_poses(&self.springs);
        self.springs.cam_roll.target = poses.cam_target_roll;
        self.springs.cam_yaw.target = poses.cam_target_yaw;
        self.springs.cam_pitch.target = poses.cam_target_pitch;
        self.ripple_energy = (self.ripple_energy - dt * 2.8).max(0.0);

        // Emit RequestDeepSleep once ACC-Off sleep exhale completes (NEVER during hardware Reverse!)
        if !self.awake
            && !self.hw_reverse_engaged
            && self.springs.wake.v < 0.015
            && !self.deep_sleep_requested
        {
            self.deep_sleep_requested = true;
            self.push_action(KodoAction::RequestDeepSleep);
        }

        self.sync_frame_from_state(poses, audio_rms);
        &self.frame
    }

    pub fn frame(&self) -> &KodoFrameState {
        &self.frame
    }

    pub fn drain_actions(&mut self) -> impl Iterator<Item = KodoAction> + '_ {
        self.actions.drain(..)
    }

    pub fn settings_cats(&self) -> &[SettingCategory] {
        &self.settings
    }

    pub fn home_items(&self) -> &'static [HomeItemSpec] {
        &HOME_ITEMS
    }

    pub fn fm_presets(&self) -> &'static [FmPreset] {
        &FM_PRESETS
    }

    pub fn usb_tracks(&self) -> &[UsbTrack] {
        &self.usb_tracks
    }

    pub fn current_station(&self) -> FmPreset {
        station_for_freq(self.tuned_freq)
    }

    pub fn tone(&self) -> TonePreset {
        self.tone
    }

    pub fn active_audio_stream(&self) -> AudioStream {
        self.active_audio_stream
    }

    pub fn hw_reverse_engaged(&self) -> bool {
        self.hw_reverse_engaged
    }

    /// Zero-alloc action push (bounded by pre-allocated capacity).
    pub(crate) fn push_action(&mut self, action: KodoAction) {
        if self.actions.len() < self.actions.capacity() {
            self.actions.push(action);
        }
    }

    pub(crate) fn set_awake(&mut self, awake: bool) {
        if !awake && self.hw_reverse_engaged {
            // FMVSS 111 safety rule: NEVER sleep or emit RequestDeepSleep while hardware Reverse is engaged!
            self.pending_sleep_after_reverse = true;
            self.awake = true;
            self.springs.wake.target = 1.0;
            return;
        }
        self.awake = awake;
        self.springs.wake.target = if awake { 1.0 } else { 0.0 };
        if awake {
            self.pending_sleep_after_reverse = false;
            self.deep_sleep_requested = false;
        } else {
            self.drag = None;
            self.home_dragging = false;
            self.clear_map_drag_inertia();
        }
    }

    #[inline]
    fn clear_map_drag_inertia(&mut self) {
        self.map_dragging = false;
        self.map_pan_vx_px = 0.0;
        self.map_pan_vy_px = 0.0;
    }

    pub(crate) fn enter_carplay_standby(&mut self, force_pairing: bool) {
        self.user_navigated_from_boot = true;
        if !force_pairing && self.carplay_fault.is_some() {
            self.standby_mode = StandbyMode::Fault;
        } else if force_pairing || self.paired_devices.is_empty() {
            self.standby_mode = StandbyMode::Pairing;
            self.pairing_active = true;
            self.pairing_remaining_s = PAIRING_WINDOW_SECS;
            self.pairing_expired = false;
            self.push_action(KodoAction::StartBtPairing);
        } else {
            self.standby_mode = StandbyMode::DeviceList;
            self.standby_row_idx = 0;
            self.springs.standby_row_y.snap(STANDBY_ROW_TOP);
        }
        self.go_screen(Screen::CarPlayStandby);
    }

    pub(crate) fn stop_pairing_if_active(&mut self) {
        if self.pairing_active {
            self.pairing_active = false;
            self.pairing_expired = false;
            self.push_action(KodoAction::CancelBtPairing { expired: false });
        }
    }

    pub(crate) fn go_screen(&mut self, scr: Screen) {
        self.go_screen_inner(scr, true);
    }

    pub(crate) fn go_screen_silent(&mut self, scr: Screen) {
        self.go_screen_inner(scr, false);
    }

    fn go_screen_inner(&mut self, scr: Screen, emit_focus_actions: bool) {
        if !self.awake {
            self.set_awake(true);
        }
        let was_carplay = self.screen == Screen::CarPlay;
        let was_standby = self.screen == Screen::CarPlayStandby;
        let was_maps = self.screen == Screen::Maps;
        if was_standby && scr != Screen::CarPlayStandby && scr != Screen::Reverse {
            self.stop_pairing_if_active();
        }
        if was_maps && scr != Screen::Maps {
            self.clear_map_drag_inertia();
        }
        // Stepping back out of CarPlay or Standby into Home lands on Stop 0 (CarPlay) for seamless rack-focus.
        if (was_carplay || was_standby) && scr == Screen::Home {
            self.home_idx = HOME_STOP_CARPLAY;
        }
        if scr == Screen::Maps {
            self.home_idx = HOME_STOP_MAPS;
        }
        self.screen = scr;

        if emit_focus_actions {
            if scr == Screen::CarPlay && !was_carplay {
                self.push_action(KodoAction::FocusCarPlay {
                    deep_link_maps: false,
                });
            } else if was_carplay && scr != Screen::CarPlay && scr != Screen::Reverse {
                self.push_action(KodoAction::ReturnFromCarPlay);
            }
        }
    }

    fn handle_reverse_changed(&mut self, engaged: bool) {
        if engaged {
            self.enter_reverse(true);
        } else {
            self.hw_reverse_engaged = false;
            if self.screen == Screen::Reverse {
                let target = self.prev_screen;
                self.exit_reverse_to(target);
            }
            if self.pending_sleep_after_reverse {
                self.pending_sleep_after_reverse = false;
                self.set_awake(false);
            }
        }
    }

    fn enter_reverse(&mut self, hardware: bool) {
        if hardware {
            self.hw_reverse_engaged = true;
        }
        if !self.awake {
            self.set_awake(true);
        }
        // FMVSS 111: dismiss any non-SSP destructive action confirmation immediately!
        if matches!(
            self.confirm,
            Some(ConfirmKind::RebootToStock | ConfirmKind::ClearPairings)
        ) {
            self.confirm = None;
        }
        if self.screen != Screen::Reverse {
            self.prev_screen = self.screen;
        }
        self.screen = Screen::Reverse;
        self.drag = None;
        self.home_dragging = false;
        self.clear_map_drag_inertia();
        // FMVSS 111: 0 ms instant hardware cut!
        self.springs.rev_w.snap(1.0);
        self.springs.confirm_w.snap(0.0);
    }

    pub(crate) fn exit_reverse_to(&mut self, target: Screen) {
        self.screen = target;
        self.springs.rev_w.snap(0.0);
    }

    fn handle_carplay_connected(&mut self, connected: bool) {
        self.carplay_live = connected;
        if connected {
            self.carplay_fault = None;
            self.standby_wait_elapsed_s = 0.0;
            if matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.confirm = None;
            }
            // If user explicitly opened CarPlay Standby / Pairing to connect, enter CarPlay seamlessly!
            if self.awake && self.screen == Screen::CarPlayStandby {
                self.stop_pairing_if_active();
                self.go_screen(Screen::CarPlay);
            } else if self.awake
                && self.screen == Screen::Home
                && self.home_idx == 0
                && !self.user_navigated_from_boot
                && self.carplay_auto_launch_enabled()
            {
                // Non-Hijacking CarPlay Auto-Launch (v1.3):
                // Auto-enter CarPlay ONLY if on Screen::Home with home_idx == 0,
                // user has not navigated away since boot, Auto-Launch setting is enabled, and awake.
                self.go_screen(Screen::CarPlay);
            } else {
                // Whisper-quiet emerald arrival shimmer without hijacking the active screen!
                self.cp_wave = -0.18;
            }
        } else {
            self.standby_wait_elapsed_s = 0.0;
            if self.screen == Screen::CarPlay {
                self.go_screen_silent(Screen::Home);
            } else if self.screen == Screen::Reverse && self.prev_screen == Screen::CarPlay {
                self.prev_screen = Screen::Home;
                self.home_idx = 0;
            }
        }
    }

    pub(crate) fn set_audio_source(&mut self, src: AudioSource) {
        let changed = self.audio_source != src;
        self.audio_source = src;
        self.fm_mode = FmMode::Presets;
        if changed {
            self.push_action(KodoAction::SetAudioSource(src));
        }
    }

    pub(crate) fn set_tuned_freq(&mut self, freq: f32) {
        let changed = (self.tuned_freq - freq).abs() > 0.005;
        self.tuned_freq = freq;
        if changed {
            self.push_action(KodoAction::SetFmFrequencyKhz((freq * 1000.0).round() as u32));
        }
    }

    pub(crate) fn activate_settings_action(&mut self, action: SettingsRowAction) {
        match action {
            SettingsRowAction::PairNewIphone => {
                self.enter_carplay_standby(true);
            }
            SettingsRowAction::ConnectPairedDevice(idx) => {
                if let Some(dev) = self.paired_devices.get_mut(idx)
                    && !dev.connected
                {
                    for d in &mut self.paired_devices {
                        d.connecting = false;
                    }
                    self.paired_devices[idx].connecting = true;
                    self.carplay_device_name = self.paired_devices[idx].name;
                    self.standby_wait_elapsed_s = 0.0;
                    self.rebuild_carplay_settings_rows();
                    self.push_action(KodoAction::ConnectPairedDevice(idx));
                }
            }
            SettingsRowAction::RebootToStock => {
                self.open_confirm(ConfirmKind::RebootToStock);
            }
            SettingsRowAction::ClearPairings => {
                self.open_confirm(ConfirmKind::ClearPairings);
            }
        }
    }

    pub(crate) fn cmd_rotate(&mut self, delta: i32) {
        if !self.awake {
            self.set_awake(true);
            return;
        }
        if delta == 0 {
            return;
        }
        self.ripple_energy = 1.0;

        // FMVSS 111: Reverse ALWAYS handles input before any overlay!
        if self.screen == Screen::Reverse {
            if !self.hw_reverse_engaged {
                self.steer_deg = (self.steer_deg + (delta as f32) * 4.0).clamp(-32.0, 32.0);
                self.has_live_steering = true;
            }
            return;
        }

        // Reusable Zero-Box Confirmation Overlay captures Commander Rotate smoothly (Cancel <-> Action)
        if self.confirm.is_some() {
            self.confirm_focus_right = delta > 0;
            return;
        }

        match self.screen {
            Screen::Reverse | Screen::CarPlay => {}
            Screen::Home => {
                let next = (self.home_idx as i32) + delta;
                if next < 0 || next >= HOME_ITEMS.len() as i32 {
                    self.springs.home_scroll.vel += (delta as f32) * 2.4;
                    self.springs.dot_lead.vel += (delta as f32) * 3.2;
                } else {
                    self.home_idx = next as usize;
                    if self.home_idx != 0 {
                        self.user_navigated_from_boot = true;
                    }
                }
            }
            Screen::Maps => {
                if self.map_pack_loaded {
                    self.nudge_map_zoom(delta as f32);
                }
            }
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::DeviceList {
                    let row_len = (self.paired_devices.len() + 1) as i32; // paired phones + "Pair New iPhone"
                    let next = (self.standby_row_idx as i32) + delta;
                    if next < 0 || next >= row_len {
                        self.springs.standby_row_y.vel += (delta as f32) * 145.0;
                    } else {
                        self.standby_row_idx = next as usize;
                    }
                }
            }
            Screen::Settings => match self.set_zone {
                SettingsZone::Rail => {
                    let next_cat = (self.set_cat_idx as i32) + delta;
                    if next_cat < 0 || next_cat >= self.settings.len() as i32 {
                        self.springs.cat_x.vel += (delta as f32) * 320.0;
                    } else {
                        self.set_cat_idx = next_cat as usize;
                        self.set_row_idx = 0;
                        self.set_scroll_idx = 0;
                        self.sync_settings_scroll(true);
                    }
                }
                SettingsZone::Pane => {
                    let row_len = self.settings[self.set_cat_idx].rows.len() as i32;
                    let next_row = (self.set_row_idx as i32) + delta;
                    if next_row < 0 || next_row >= row_len {
                        self.springs.set_scroll_y.vel += (delta as f32) * 145.0;
                    } else {
                        self.set_row_idx = next_row as usize;
                        self.sync_settings_scroll(false);
                    }
                }
                SettingsZone::Adjust => {
                    let cat_i = self.set_cat_idx;
                    let row_i = self.set_row_idx;
                    let kind = self.settings[cat_i].rows[row_i].kind;
                    match kind {
                        SettingKind::Slider {
                            val,
                            step,
                            min,
                            max,
                            ..
                        } => {
                            let new_val = (val + delta * step).clamp(min, max);
                            self.set_setting_slider(cat_i, row_i, new_val);
                        }
                        SettingKind::Cycle { options, idx } => {
                            let len = options.len() as i32;
                            let new_idx = ((idx as i32) + delta).rem_euclid(len) as usize;
                            self.set_setting_cycle(cat_i, row_i, new_idx);
                        }
                        _ => {}
                    }
                }
            },
            Screen::Fm => {
                if self.audio_source == AudioSource::Usb {
                    if !self.usb_tracks.is_empty() {
                        let len = self.usb_tracks.len() as i32;
                        self.usb_idx = ((self.usb_idx as i32) + delta).rem_euclid(len) as usize;
                        self.push_action(KodoAction::UsbSelectTrack(self.usb_idx));
                    }
                } else if self.fm_mode == FmMode::Presets {
                    let len = FM_PRESETS.len() as i32;
                    self.preset_idx = ((self.preset_idx as i32) + delta).rem_euclid(len) as usize;
                    self.set_tuned_freq(FM_PRESETS[self.preset_idx].freq);
                } else {
                    let mut f = ((self.tuned_freq + (delta as f32) * 0.2) * 10.0).round() / 10.0;
                    if f > 107.9 {
                        f = 87.9;
                    }
                    if f < 87.9 {
                        f = 107.9;
                    }
                    if let Some(m_idx) = FM_PRESETS.iter().position(|p| (p.freq - f).abs() < 0.06) {
                        self.preset_idx = m_idx;
                    }
                    self.set_tuned_freq(f);
                }
            }
        }
    }

    pub(crate) fn cmd_push(&mut self) {
        if !self.awake {
            self.set_awake(true);
            return;
        }
        self.ripple_energy = 1.0;

        if self.screen == Screen::Reverse {
            return;
        }

        if self.confirm.is_some() {
            self.confirm_focused_overlay();
            return;
        }

        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlay => {
                self.user_navigated_from_boot = true;
                self.go_screen(Screen::Home);
            }
            Screen::Home => match self.home_idx {
                HOME_STOP_CARPLAY => {
                    if self.carplay_live {
                        self.go_screen(Screen::CarPlay);
                    } else {
                        // Issue #28: Pushing CarPlay when disconnected NEVER silently no-ops!
                        self.enter_carplay_standby(false);
                    }
                }
                HOME_STOP_FM => {
                    self.user_navigated_from_boot = true;
                    self.go_screen(Screen::Fm);
                }
                HOME_STOP_MAPS => {
                    self.user_navigated_from_boot = true;
                    self.go_screen(Screen::Maps);
                }
                HOME_STOP_SETTINGS => {
                    self.user_navigated_from_boot = true;
                    self.set_zone = SettingsZone::Rail;
                    self.go_screen(Screen::Settings);
                }
                _ => {}
            },
            Screen::Maps => {
                if self.map_pack_loaded {
                    if self.map_panned {
                        self.recenter_map();
                    } else {
                        self.toggle_map_orientation();
                    }
                }
            }
            Screen::CarPlayStandby => match self.standby_mode {
                StandbyMode::Pairing => {
                    if self.pairing_active {
                        self.stop_pairing_if_active();
                        if !self.paired_devices.is_empty() {
                            self.standby_mode = StandbyMode::DeviceList;
                            self.standby_row_idx = 0;
                        } else {
                            self.go_screen(Screen::Home);
                        }
                    } else {
                        // Expired / paused -> "Pair Again"
                        self.pairing_active = true;
                        self.pairing_remaining_s = PAIRING_WINDOW_SECS;
                        self.pairing_expired = false;
                        self.push_action(KodoAction::StartBtPairing);
                    }
                }
                StandbyMode::DeviceList => {
                    let row_i = self.standby_row_idx;
                    if row_i < self.paired_devices.len() {
                        self.activate_settings_action(SettingsRowAction::ConnectPairedDevice(
                            row_i,
                        ));
                    } else {
                        // Bottom row: "Pair New iPhone ›"
                        self.enter_carplay_standby(true);
                    }
                }
                StandbyMode::Fault => {
                    // Focused action: "Retry CarPlay"
                    self.carplay_fault = None;
                    self.push_action(KodoAction::RetryCarPlay);
                    if self.paired_devices.is_empty() {
                        self.enter_carplay_standby(true);
                    } else {
                        self.standby_mode = StandbyMode::DeviceList;
                        self.standby_row_idx = 0;
                    }
                }
            },
            Screen::Settings => match self.set_zone {
                SettingsZone::Rail => {
                    self.set_zone = SettingsZone::Pane;
                    self.set_row_idx = 0;
                    self.set_scroll_idx = 0;
                    self.sync_settings_scroll(false);
                }
                SettingsZone::Pane => {
                    let cat_i = self.set_cat_idx;
                    let row_i = self.set_row_idx;
                    match self.settings[cat_i].rows[row_i].kind {
                        SettingKind::Toggle { on } => {
                            self.set_setting_toggle(cat_i, row_i, !on);
                        }
                        SettingKind::Slider { .. } | SettingKind::Cycle { .. } => {
                            self.set_zone = SettingsZone::Adjust;
                        }
                        SettingKind::Action { action, .. } => {
                            self.activate_settings_action(action);
                        }
                        SettingKind::Info { .. } => {}
                    }
                }
                SettingsZone::Adjust => {
                    self.set_zone = SettingsZone::Pane;
                }
            },
            Screen::Fm => {
                if self.audio_source == AudioSource::Usb {
                    if !self.usb_tracks.is_empty() {
                        self.usb_playing = !self.usb_playing;
                        self.push_action(KodoAction::UsbSetPlaying(self.usb_playing));
                    }
                    return;
                }
                self.fm_mode = match self.fm_mode {
                    FmMode::Presets => FmMode::FineTune,
                    FmMode::FineTune => {
                        if let Some(m_idx) = FM_PRESETS
                            .iter()
                            .position(|p| (p.freq - self.tuned_freq).abs() < 0.06)
                        {
                            self.preset_idx = m_idx;
                        } else {
                            self.set_tuned_freq(FM_PRESETS[self.preset_idx].freq);
                        }
                        FmMode::Presets
                    }
                };
            }
        }
    }

    fn cmd_back(&mut self) {
        if !self.awake {
            return;
        }
        if self.screen == Screen::Reverse {
            if !self.hw_reverse_engaged {
                let target = self.prev_screen;
                self.exit_reverse_to(target);
            }
            return;
        }
        if self.confirm.is_some() {
            self.cancel_confirm();
            return;
        }
        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlayStandby => {
                self.stop_pairing_if_active();
                self.go_screen(Screen::Home);
            }
            Screen::Settings => match self.set_zone {
                SettingsZone::Adjust => self.set_zone = SettingsZone::Pane,
                SettingsZone::Pane => self.set_zone = SettingsZone::Rail,
                SettingsZone::Rail => self.go_screen(Screen::Home),
            },
            Screen::Maps => {
                if self.map_pack_loaded && self.map_panned {
                    self.recenter_map();
                } else {
                    self.home_idx = HOME_STOP_MAPS;
                    self.go_screen(Screen::Home);
                }
            }
            Screen::Fm => {
                if self.audio_source == AudioSource::Fm && self.fm_mode == FmMode::FineTune {
                    self.fm_mode = FmMode::Presets;
                } else {
                    self.go_screen(Screen::Home);
                }
            }
            Screen::Home => {
                // CarPlay-Primary Spatial Model: Backing out from Native Home returns directly to CarPlay.
                if self.carplay_live {
                    self.go_screen(Screen::CarPlay);
                } else {
                    self.springs.cam_z.vel -= 1.2;
                }
            }
            Screen::CarPlay => {}
        }
    }

    fn handle_key(&mut self, key: HardKey) {
        match key {
            HardKey::CommanderPush => self.cmd_push(),
            HardKey::Back => self.cmd_back(),
            HardKey::Home => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.screen == Screen::Reverse {
                    if !self.hw_reverse_engaged {
                        let target = self.prev_screen;
                        self.exit_reverse_to(target);
                    }
                    return;
                }
                if self.confirm.is_some() {
                    self.cancel_confirm();
                    return;
                }
                self.user_navigated_from_boot = true;
                match self.screen {
                    Screen::CarPlay | Screen::CarPlayStandby => {
                        self.home_idx = HOME_STOP_CARPLAY;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Home => {
                        if self.carplay_live {
                            self.go_screen(Screen::CarPlay);
                        }
                    }
                    Screen::Fm => {
                        self.home_idx = HOME_STOP_FM;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Maps => {
                        self.home_idx = HOME_STOP_MAPS;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Settings => {
                        self.home_idx = HOME_STOP_SETTINGS;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Reverse => {}
                }
            }
            HardKey::Nav => {
                if !self.awake {
                    self.set_awake(true);
                }
                if self.screen == Screen::Reverse && self.hw_reverse_engaged {
                    return;
                }
                if self.confirm.is_some() {
                    self.cancel_confirm();
                }
                self.user_navigated_from_boot = true;
                let native_tbt_active = matches!(
                    self.map_guidance_state,
                    MapGuidanceUiState::Navigating | MapGuidanceUiState::OffRoute
                );
                if self.carplay_live && !native_tbt_active {
                    if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::CarPlay);
                    } else {
                        self.screen = Screen::CarPlay;
                    }
                    self.push_action(KodoAction::FocusCarPlay {
                        deep_link_maps: true,
                    });
                } else {
                    self.home_idx = HOME_STOP_MAPS;
                    if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::Maps);
                    } else {
                        self.go_screen(Screen::Maps);
                    }
                }
            }
            HardKey::Music => {
                if !self.awake {
                    self.set_awake(true);
                }
                if self.screen == Screen::Reverse && self.hw_reverse_engaged {
                    return;
                }
                if self.confirm.is_some() {
                    self.cancel_confirm();
                }
                self.user_navigated_from_boot = true;
                if self.screen == Screen::Fm {
                    let next = match self.audio_source {
                        AudioSource::Fm => AudioSource::Usb,
                        AudioSource::Usb => AudioSource::Fm,
                    };
                    self.set_audio_source(next);
                } else {
                    self.go_screen(Screen::Fm);
                }
            }
            HardKey::Mute => {
                if !self.awake {
                    return;
                }
                // Real Mazda rule: Mute ALWAYS mutes/unmutes Music ONLY — never Nav or Phone!
                self.music_muted = !self.music_muted;
                self.latched_vol_stream = Some(AudioStream::Music);
                self.vol_timer = 2.0;
                self.vol_impulse = 0.6;
                self.push_action(KodoAction::SetVolume {
                    stream: AudioStream::Music,
                    level: self.vol_music,
                    muted: self.music_muted,
                });
            }
            HardKey::Down => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.confirm_focus_right = true;
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(0.0, -85.0);
                    }
                } else if self.screen == Screen::Settings && self.set_zone == SettingsZone::Rail {
                    self.set_zone = SettingsZone::Pane;
                    self.set_row_idx = 0;
                    self.set_scroll_idx = 0;
                    self.sync_settings_scroll(false);
                } else {
                    self.cmd_rotate(1);
                }
            }
            HardKey::Up => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.confirm_focus_right = false;
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(0.0, 85.0);
                    }
                } else if self.screen == Screen::Settings
                    && self.set_zone == SettingsZone::Pane
                    && self.set_row_idx == 0
                {
                    self.set_zone = SettingsZone::Rail;
                } else {
                    self.cmd_rotate(-1);
                }
            }
            HardKey::Left => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.confirm_focus_right = false;
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(85.0, 0.0);
                    }
                } else {
                    self.cmd_rotate(-1);
                }
            }
            HardKey::Right => {
                if !self.awake {
                    self.set_awake(true);
                    return;
                }
                if self.confirm.is_some() && self.screen != Screen::Reverse {
                    self.confirm_focus_right = true;
                    return;
                }
                if self.screen == Screen::Maps {
                    if self.map_pack_loaded {
                        self.apply_map_pan_screen_delta(-85.0, 0.0);
                    }
                } else {
                    self.cmd_rotate(1);
                }
            }
        }
    }

    fn adjust_volume(&mut self, delta: i32) {
        if !self.awake {
            return;
        }
        if self.latched_vol_stream.is_none() || self.vol_timer <= 0.0 {
            self.latched_vol_stream = Some(self.active_audio_stream);
        }
        let s = self.latched_vol_stream.unwrap_or(self.active_audio_stream);
        if s == AudioStream::Music && self.music_muted && delta > 0 {
            self.music_muted = false;
        }
        let min_vol: i32 = if s == AudioStream::Music { 0 } else { 4 };
        let cur = self.stream_volume(s) as i32;
        let next = (cur + delta).clamp(min_vol, 40) as u8;
        self.set_stream_volume(s, next);
        self.vol_timer = 2.0;
        self.vol_impulse = 1.0;
        self.push_action(KodoAction::SetVolume {
            stream: s,
            level: next,
            muted: s == AudioStream::Music && self.music_muted,
        });
    }

    pub(crate) fn stream_volume(&self, stream: AudioStream) -> u8 {
        match stream {
            AudioStream::Music => self.vol_music,
            AudioStream::Nav => self.vol_nav,
            AudioStream::Phone => self.vol_phone,
        }
    }

    pub(crate) fn set_stream_volume(&mut self, stream: AudioStream, level: u8) {
        match stream {
            AudioStream::Music => self.vol_music = level,
            AudioStream::Nav => self.vol_nav = level,
            AudioStream::Phone => self.vol_phone = level,
        }
    }

    /// 1-Row Lookahead Settings scroll window.
    pub(crate) fn sync_settings_scroll(&mut self, snap: bool) {
        let row_len = self.settings[self.set_cat_idx].rows.len();
        let max_top = row_len.saturating_sub(SET_VISIBLE_ROWS);
        let mut top = self.set_scroll_idx.min(max_top);

        if self.set_row_idx >= top + SET_VISIBLE_ROWS - 1 {
            top = self
                .set_row_idx
                .saturating_sub(SET_VISIBLE_ROWS - 2)
                .min(max_top);
        } else if self.set_row_idx <= top && top > 0 {
            top = self.set_row_idx.saturating_sub(1);
        }

        self.set_scroll_idx = top;
        let target_y = (top as f32) * SET_ROW_PITCH;
        self.springs.set_scroll_y.target = target_y;
        if snap {
            self.springs.set_scroll_y.snap(target_y);
            let row_y = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH;
            self.springs.row_y.snap(row_y);
        }
    }

    /// Update live UART5 RS-485 `jciTds` RDS metadata for the currently tuned FM station (zero-alloc).
    pub fn set_live_rds(
        &mut self,
        freq_khz: u32,
        ps: Option<&str>,
        pty: Option<&str>,
        rt: Option<&str>,
        stereo: bool,
    ) {
        let mut ps_buf = StackStr::<16>::new();
        if let Some(s) = ps {
            ps_buf.set_trunc(s.trim());
        }
        let mut pty_buf = StackStr::<24>::new();
        if let Some(s) = pty {
            pty_buf.set_trunc(s.trim());
        }
        let mut rt_buf = StackStr::<80>::new();
        if let Some(s) = rt {
            rt_buf.set_trunc(s.trim());
        }
        self.live_rds = Some(LiveRdsOverlay {
            freq_khz,
            ps: ps_buf,
            pty: pty_buf,
            rt: rt_buf,
            stereo,
        });
    }

    pub fn clear_live_rds(&mut self) {
        self.live_rds = None;
    }

    pub fn live_rds(&self) -> Option<&LiveRdsOverlay> {
        self.live_rds.as_ref()
    }

    pub fn set_setting_cycle_silent(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        let target_row = if let Some(id) = SettingRowId::from_canonical(cat_idx, row_idx) {
            self.find_setting_row_mut(id)
        } else {
            self.settings
                .get_mut(cat_idx)
                .and_then(|c| c.rows.get_mut(row_idx))
        };
        if let Some(SettingRow {
            kind: SettingKind::Cycle { options, idx },
            ..
        }) = target_row
            && new_idx < options.len()
        {
            *idx = new_idx;
            self.sync_frame_immediate();
        }
    }

    pub fn set_setting_toggle_silent(&mut self, cat_idx: usize, row_idx: usize, new_on: bool) {
        let target_row = if let Some(id) = SettingRowId::from_canonical(cat_idx, row_idx) {
            self.find_setting_row_mut(id)
        } else {
            self.settings
                .get_mut(cat_idx)
                .and_then(|c| c.rows.get_mut(row_idx))
        };
        if let Some(SettingRow {
            kind: SettingKind::Toggle { on },
            ..
        }) = target_row
        {
            *on = new_on;
            self.sync_frame_immediate();
        }
    }

    /// Silently synchronize a Slider setting row without emitting `KodoAction::SettingChanged`
    /// or `KodoAction::SetNightTrim` (used for boot hydration from `greenlight-persist`).
    pub fn set_setting_slider_silent(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        let target_row = if let Some(id) = SettingRowId::from_canonical(cat_idx, row_idx) {
            self.find_setting_row_mut(id)
        } else {
            self.settings
                .get_mut(cat_idx)
                .and_then(|c| c.rows.get_mut(row_idx))
        };
        if let Some(SettingRow {
            kind:
                SettingKind::Slider {
                    val, min, max, ..
                },
            ..
        }) = target_row
        {
            *val = new_val.clamp(*min, *max);
            self.sync_frame_immediate();
        }
    }

    /// Silently hydrate the last tuned FM frequency (kHz) and matching preset highlight
    /// without emitting `KodoAction::SetFmFrequencyKhz` (used for boot hydration).
    pub fn set_tuned_freq_silent(&mut self, freq_khz: u32) {
        let freq_mhz = (freq_khz.clamp(87_500, 108_000) as f32) / 1000.0;
        self.tuned_freq = freq_mhz;
        if let Some((idx, _)) = FM_PRESETS
            .iter()
            .enumerate()
            .find(|(_, p)| (p.freq - freq_mhz).abs() < 0.06)
        {
            self.preset_idx = idx;
            self.springs.fm_preset_x.snap(preset_center_x(idx));
        }
        if self.audio_source == AudioSource::Fm {
            self.springs.fm_needle_x.snap(freq_to_x(freq_mhz));
        }
        self.sync_frame_immediate();
    }

    /// Silently hydrate the active native audio source (`Fm` vs `Usb`) without emitting
    /// `KodoAction::SetAudioSource` (used for boot hydration).
    pub fn set_audio_source_silent(&mut self, src: AudioSource) {
        self.audio_source = src;
        self.springs
            .usb_w
            .snap(if src == AudioSource::Usb { 1.0 } else { 0.0 });
        self.sync_frame_immediate();
    }

    pub(crate) fn set_setting_toggle(&mut self, cat_idx: usize, row_idx: usize, new_on: bool) {
        let mut changed_id: Option<SettingRowId> = None;
        if let Some(SettingRow {
            id,
            kind: SettingKind::Toggle { on },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
            && *on != new_on
        {
            *on = new_on;
            changed_id = Some(*id);
        }
        if let Some(row_id) = changed_id {
            match row_id {
                SettingRowId::AudioEq(param) => {
                    let v = i8::from(new_on);
                    self.vehicle_state.set_eq_value(param, v);
                    self.push_action(KodoAction::SetAudioEq { param, value: v });
                }
                SettingRowId::VehicleSetting(key) => {
                    let v = KodoSettingValue::Bool(new_on);
                    self.vehicle_state.set_bcm_value(key, &v.to_hal());
                    self.push_action(KodoAction::SetVehicleSetting { key, value: v });
                }
                _ => {
                    let (canon_cat, canon_row) =
                        row_id.to_canonical().unwrap_or((cat_idx, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: i32::from(new_on),
                    });
                }
            }
        }
    }

    pub(crate) fn set_setting_slider(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        let mut changed_id: Option<SettingRowId> = None;
        let mut clamped = new_val;
        if let Some(SettingRow {
            id,
            kind:
                SettingKind::Slider {
                    val, min, max, ..
                },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
        {
            clamped = new_val.clamp(*min, *max);
            if *val != clamped {
                *val = clamped;
                changed_id = Some(*id);
            }
        }
        if let Some(row_id) = changed_id {
            match row_id {
                SettingRowId::AudioEq(param) => {
                    let v = param.clamp(clamped as i8);
                    self.vehicle_state.set_eq_value(param, v);
                    self.push_action(KodoAction::SetAudioEq { param, value: v });
                }
                SettingRowId::VehicleSetting(key) => {
                    let v = KodoSettingValue::Int(clamped);
                    self.vehicle_state.set_bcm_value(key, &v.to_hal());
                    self.push_action(KodoAction::SetVehicleSetting { key, value: v });
                }
                SettingRowId::VehicleHudBrightnessPercent => {
                    let pct = clamped.clamp(0, 100) as u8;
                    self.vehicle_state.hud_brightness_percent = pct;
                    self.push_action(KodoAction::SetHudBrightness { percent: pct });
                }
                _ => {
                    let (canon_cat, canon_row) =
                        row_id.to_canonical().unwrap_or((cat_idx, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: clamped,
                    });
                    if row_id == SettingRowId::DisplayNightTrim {
                        self.push_action(KodoAction::SetNightTrim(clamped as i8));
                    }
                }
            }
        }
    }

    pub(crate) fn set_setting_cycle(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        let prev_day = self.effective_day_mode();
        let mut changed_id: Option<SettingRowId> = None;
        if let Some(SettingRow {
            id,
            kind: SettingKind::Cycle { options, idx },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
            && new_idx < options.len()
            && *idx != new_idx
        {
            *idx = new_idx;
            changed_id = Some(*id);
        }
        if let Some(row_id) = changed_id {
            match row_id {
                SettingRowId::VehicleSetting(key) => {
                    if let Some(hal_val) = vehicle_setting_cycle_to_value(key, new_idx) {
                        self.vehicle_state.set_bcm_value(key, &hal_val);
                        let v = match hal_val {
                            VehicleSettingValue::Bool(b) => KodoSettingValue::Bool(b),
                            VehicleSettingValue::Int(n) => KodoSettingValue::Int(n),
                        };
                        self.push_action(KodoAction::SetVehicleSetting { key, value: v });
                    }
                }
                _ => {
                    let (canon_cat, canon_row) =
                        row_id.to_canonical().unwrap_or((cat_idx, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: new_idx as i32,
                    });
                    if row_id == SettingRowId::DisplayIllumination {
                        let new_day = self.effective_day_mode();
                        if new_day != prev_day {
                            self.push_action(KodoAction::SetDayMode(new_day));
                        }
                    }
                }
            }
        }
    }

    pub(crate) fn has_active_slider_row(&self) -> bool {
        self.active_slider_norm().is_some()
    }

    fn active_slider_norm(&self) -> Option<f32> {
        if self.screen != Screen::Settings || self.set_zone != SettingsZone::Adjust {
            return None;
        }
        self.focused_slider_norm()
    }

    fn focused_slider_norm(&self) -> Option<f32> {
        let row = self
            .settings
            .get(self.set_cat_idx)?
            .rows
            .get(self.set_row_idx)?;
        match row.kind {
            SettingKind::Slider { val, min, max, .. } => {
                let span = (max - min).max(1) as f32;
                Some(((val - min) as f32 / span).clamp(0.0, 1.0))
            }
            _ => None,
        }
    }

    fn effective_day_mode(&self) -> bool {
        if let Some(SettingRow {
            kind: SettingKind::Cycle { idx, .. },
            ..
        }) = self.find_setting_row(SettingRowId::DisplayIllumination)
        {
            match *idx {
                1 => return false,
                2 => return true,
                _ => {}
            }
        }
        self.day_mode
    }

    fn audio_breath_enabled(&self) -> bool {
        matches!(
            self.find_setting_row(SettingRowId::DisplayAudioBreath),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
    }

    fn is_24h_enabled(&self) -> bool {
        matches!(
            self.find_setting_row(SettingRowId::DisplayTimeFormat),
            Some(SettingRow {
                kind: SettingKind::Cycle { idx: 1, .. },
                ..
            })
        )
    }

    fn carplay_auto_launch_enabled(&self) -> bool {
        matches!(
            self.find_setting_row(SettingRowId::CarPlayAutoLaunch),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
    }

    fn reverse_guides_enabled(&self) -> bool {
        matches!(
            self.find_setting_row(SettingRowId::SystemReverseGuides),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
    }

    fn compute_carplay_link_status(&self) -> CarPlayLinkStatus {
        if self.carplay_live {
            CarPlayLinkStatus::Connected
        } else if self.carplay_fault.is_some() {
            CarPlayLinkStatus::Fault
        } else if self.paired_devices.is_empty() {
            CarPlayLinkStatus::NoDevicesPaired
        } else if self.standby_wait_elapsed_s < STANDBY_RECONNECT_HINT_SECS {
            CarPlayLinkStatus::Connecting
        } else {
            CarPlayLinkStatus::WaitingForPhone
        }
    }

    fn target_colors(&self) -> TonePalette {
        if let Some(fixed) = tone_palette(self.tone) {
            return fixed;
        }
        let base = if self.screen == Screen::Reverse {
            self.prev_screen
        } else {
            self.screen
        };
        match base {
            Screen::Home => {
                if self.home_idx == 0 && !self.carplay_live {
                    CARPLAY_STANDBY_PALETTE
                } else if self.home_idx == 1 && self.audio_source == AudioSource::Usb {
                    USB_AUDIO_PALETTE
                } else {
                    let item = &HOME_ITEMS[self.home_idx.min(HOME_ITEMS.len() - 1)];
                    TonePalette {
                        col_a: item.col_a,
                        col_b: item.col_b,
                    }
                }
            }
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::Pairing && self.pairing_active {
                    TonePalette {
                        col_a: HOME_ITEMS[0].col_a,
                        col_b: HOME_ITEMS[0].col_b,
                    }
                } else {
                    CARPLAY_STANDBY_PALETTE
                }
            }
            Screen::Fm => {
                if self.audio_source == AudioSource::Usb {
                    USB_AUDIO_PALETTE
                } else {
                    TonePalette {
                        col_a: HOME_ITEMS[HOME_STOP_FM].col_a,
                        col_b: HOME_ITEMS[HOME_STOP_FM].col_b,
                    }
                }
            }
            Screen::Maps => TonePalette {
                col_a: HOME_ITEMS[HOME_STOP_MAPS].col_a,
                col_b: HOME_ITEMS[HOME_STOP_MAPS].col_b,
            },
            Screen::Settings | Screen::CarPlay | Screen::Reverse => TonePalette {
                col_a: HOME_ITEMS[HOME_STOP_SETTINGS].col_a,
                col_b: HOME_ITEMS[HOME_STOP_SETTINGS].col_b,
            },
        }
    }

    /// Pan the Offline Vector Map by screen-space pixel offset `(dx_px, dy_px)` (positive `dx_px`
    /// shifts ground RIGHT under the finger; rotated into unrotated Web Mercator space by current
    /// `map_heading_smoothed_deg` so 1:1 drag & 4-way Commander nudge work at any heading!).
    pub(crate) fn apply_map_pan_screen_delta(&mut self, dx_px: f32, dy_px: f32) {
        if !self.map_pack_loaded || (!dx_px.is_finite() || !dy_px.is_finite()) {
            return;
        }
        let mut eff_dy_px = dy_px;
        if !self.map_panned {
            // P2-2: When transitioning from centered Heading-Up (anchor_y_frac = 0.68) to panned
            // free-explore (anchor_y_frac = 0.50), compensate the +86.4 px vertical anchor shift
            // so the ground stays pixel-locked under the finger instead of jumping upward.
            if self.map_gps_valid && self.map_orientation == MapOrientation::HeadingUp {
                eff_dy_px += (0.68 - 0.50) * (crate::SCREEN_H as f32);
            }
            let (base_lat, base_lon) = if self.map_gps_valid {
                (self.map_vehicle_lat, self.map_vehicle_lon)
            } else {
                (self.map_pack_center_lat, self.map_pack_center_lon)
            };
            self.map_pan_lat = base_lat;
            self.map_pan_lon = base_lon;
            self.map_panned = true;
        }
        let zoom_f32 = self.springs.map_zoom.v.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
        let zoom_u8 = zoom_f32.floor() as u8;
        let px_per_tile = PIXELS_PER_TILE * 2.0_f64.powf(f64::from(zoom_f32) - f64::from(zoom_u8));
        let center = GeoCoord::new(self.map_pan_lat, self.map_pan_lon).unwrap_or(GeoCoord {
            lat_deg: 0.0,
            lon_deg: 0.0,
        });
        let (fx, fy) = geo_to_fractional_tile(center, zoom_u8);
        let cam_hdg = if self.map_gps_valid {
            self.map_heading_smoothed_deg
        } else {
            0.0
        };
        let rad = f64::from(cam_hdg).to_radians();
        let (sin_h, cos_h) = rad.sin_cos();
        let sx = -f64::from(dx_px);
        let sy = -f64::from(eff_dy_px);
        let wx = sx * cos_h - sy * sin_h;
        let wy = sx * sin_h + sy * cos_h;
        let max_tile = f64::from(1u32 << zoom_u8);
        let next_fx = (fx + wx / px_per_tile).clamp(0.0, max_tile);
        let next_fy = (fy + wy / px_per_tile).clamp(0.0, max_tile);
        let next_coord = fractional_tile_to_geo(next_fx, next_fy, zoom_u8);
        self.map_pan_lat = next_coord.lat_deg;
        self.map_pan_lon = next_coord.lon_deg;
    }

    pub(crate) fn nudge_map_zoom(&mut self, delta: f32) {
        if !delta.is_finite() {
            return;
        }
        self.springs.map_zoom.target =
            (self.springs.map_zoom.target + delta).clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
    }

    pub(crate) fn toggle_map_orientation(&mut self) {
        self.map_orientation = match self.map_orientation {
            MapOrientation::HeadingUp => MapOrientation::NorthUp,
            MapOrientation::NorthUp => MapOrientation::HeadingUp,
        };
    }

    pub(crate) fn recenter_map(&mut self) {
        self.map_panned = false;
        self.map_pan_vx_px = 0.0;
        self.map_pan_vy_px = 0.0;
    }

    /// Returns the active 800×480 [`ViewportCamera`] + smooth fractional zoom for zero-alloc
    /// `greenlight_maps::cull_into_viewport`, or `None` when no `.glmap` pack is installed.
    pub fn map_viewport_camera(&self) -> Option<(ViewportCamera, f32)> {
        if !self.map_pack_loaded {
            return None;
        }
        let m = &self.frame.map;
        let center = GeoCoord::new(m.camera_lat, m.camera_lon)?;
        let zoom_f32 = m.camera_zoom_f32.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
        let cull_zoom = zoom_f32.floor() as u8;
        let mut cam = ViewportCamera::automotive_800x480(center, cull_zoom, m.camera_heading_deg);
        cam.vehicle_anchor_y_frac = m.anchor_y_frac;
        cam.night_mode = !self.frame.effective_day_mode;
        Some((cam, zoom_f32))
    }

    fn update_home_backdrop_targets(&mut self, base_screen: Screen, is_rev: bool) {
        let max_s = (HOME_ITEMS.len() - 1) as f32;
        let hs = self.springs.home_scroll.v.clamp(0.0, max_s);
        self.springs.bg_w0.target = (1.0 - hs).max(0.0);
        self.springs.bg_w1.target = (1.0 - (hs - 1.0).abs()).max(0.0);
        self.springs.bg_w2.target = (1.0 - (hs - 2.0).abs()).max(0.0);
        self.springs.bg_w3.target = (hs - 2.0).max(0.0);
        let cp_live_scroll = (1.0 - hs).max(0.0);
        self.springs.cp_bg_vis.target =
            if base_screen == Screen::Home && self.carplay_live && !is_rev {
                cp_live_scroll
            } else {
                0.0
            };
        if self.home_dragging && base_screen == Screen::Home && !is_rev {
            self.sync_home_drag_backdrops();
        }
    }

    pub(crate) fn sync_home_drag_backdrops(&mut self) {
        let max_s = (HOME_ITEMS.len() - 1) as f32;
        let hs = self.springs.home_scroll.v.clamp(0.0, max_s);
        let w0 = (1.0 - hs).max(0.0);
        let w1 = (1.0 - (hs - 1.0).abs()).max(0.0);
        let w2 = (1.0 - (hs - 2.0).abs()).max(0.0);
        let w3 = (hs - 2.0).max(0.0);
        let cp_vis = if self.screen == Screen::Home && self.carplay_live {
            w0
        } else {
            0.0
        };
        self.springs.bg_w0.snap(w0);
        self.springs.bg_w1.snap(w1);
        self.springs.bg_w2.snap(w2);
        self.springs.bg_w3.snap(w3);
        self.springs.cp_bg_vis.snap(cp_vis);
    }

    /// Mirrors discrete and immediate fields into `self.frame` right after `handle_input()`
    /// so safety cuts (`rev_w = 1.0`) and 1:1 touch drag positions are observable with 0ms latency.
    fn sync_frame_immediate(&mut self) {
        let is_rev = self.screen == Screen::Reverse || self.hw_reverse_engaged;
        self.frame.awake = self.awake;
        self.frame.screen = self.screen;
        self.frame.prev_screen = self.prev_screen;
        self.frame.rev_w = self.springs.rev_w.v;
        self.frame.effective_day_mode = self.effective_day_mode();
        self.frame.reverse_guides_on = self.reverse_guides_enabled();
        self.frame.has_live_steering = self.has_live_steering;
        self.frame.camera_signal_live = self.camera_signal_live;
        self.frame.is_24h = self.is_24h_enabled();
        self.frame.ripple = self.ripple_energy;
        self.frame.cp_wave = self.cp_wave;

        self.frame.home_idx = self.home_idx;
        self.frame.home_scroll = self.springs.home_scroll.v;
        self.frame.home_scroll_vel = self.springs.home_scroll.vel;
        self.frame.dot_pos = [self.springs.dot_lead.v, self.springs.dot_trail.v];
        self.frame.bg_weights = [
            self.springs.bg_w0.v,
            self.springs.bg_w1.v,
            self.springs.bg_w2.v,
            self.springs.bg_w3.v,
        ];
        self.frame.cp_bg_vis = self.springs.cp_bg_vis.v;
        self.frame.carplay_live = self.carplay_live;
        self.frame.carplay_status = self.compute_carplay_link_status();
        self.frame.carplay_device_name = self.carplay_device_name;
        self.frame.carplay_fault_reason = self.carplay_fault.unwrap_or_default();

        self.frame.standby_mode = self.standby_mode;
        self.frame.standby_row_idx = self.standby_row_idx;
        self.frame.standby_row_y = self.springs.standby_row_y.v;
        self.frame.pairing_active = self.pairing_active;
        self.frame.pairing_remaining_s = self.pairing_remaining_s;
        self.frame.pairing_expired = self.pairing_expired;
        self.frame.bt_adapter_name = self.bt_adapter_name;

        // FMVSS 111: Confirmation overlay is unconditionally suppressed during Reverse!
        self.frame.confirm_active = if is_rev { None } else { self.confirm };
        self.frame.confirm_w = if is_rev { 0.0 } else { self.springs.confirm_w.v };
        self.frame.confirm_focus_right = self.confirm_focus_right;
        self.frame.confirm_focus_x = self.springs.confirm_focus_x.v;
        self.frame.status_notice = self.status_notice;

        if self.home_dragging {
            morph_glyph_into(
                &self.glyph_shapes,
                self.springs.home_scroll.v,
                &mut self.frame.glyph_a,
                &mut self.frame.glyph_b,
            );
        }

        self.frame.set_zone = self.set_zone;
        self.frame.set_cat_idx = self.set_cat_idx;
        self.frame.set_row_idx = self.set_row_idx;
        self.frame.set_scroll_y = self.springs.set_scroll_y.v;
        self.frame.row_screen_y = self.springs.row_y.v - self.springs.set_scroll_y.v;

        self.frame.audio_source = self.audio_source;
        self.frame.usb_drive_state = self.usb_drive_state;
        self.frame.fm_mode = self.fm_mode;
        self.frame.preset_idx = self.preset_idx;
        self.frame.tuned_freq = self.tuned_freq;
        self.frame.usb_idx = self.usb_idx;
        self.frame.usb_playing = self.usb_playing;
        self.frame.usb_pos_s = self
            .usb_tracks
            .get(self.usb_idx)
            .map(|t| t.pos_s)
            .unwrap_or(0.0);

        let cur_vol_stream = self.latched_vol_stream.unwrap_or(self.active_audio_stream);
        let is_muted = cur_vol_stream == AudioStream::Music
            && (self.music_muted || self.vol_music == 0);
        self.frame.vol_stream = cur_vol_stream;
        self.frame.vol_muted = is_muted;
        self.frame.vol_level = if is_muted {
            0
        } else {
            self.stream_volume(cur_vol_stream)
        };
        self.frame.vol_impulse = self.vol_impulse;
        self.frame.active_call_secs = if self.live_mode {
            self.external_call_secs
        } else {
            self.external_call_secs
                .or_else(|| self.call_elapsed_s.map(|s| s as u32))
        };
        // FMVSS 111: night-driving black scrim is unconditionally 0.0 during Reverse!
        self.frame.night_scrim_alpha = if is_rev { 0.0 } else { self.night_scrim_alpha };

        // Offline Vector Maps frame snapshot (#24, strictly zero-alloc)
        let (cam_lat, cam_lon) = if self.map_panned {
            (self.map_pan_lat, self.map_pan_lon)
        } else if self.map_gps_valid {
            (self.map_vehicle_lat, self.map_vehicle_lon)
        } else {
            (self.map_pack_center_lat, self.map_pack_center_lon)
        };
        let zoom_f32 = self.springs.map_zoom.v.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
        let cam_hdg = if self.map_gps_valid {
            self.map_heading_smoothed_deg
        } else {
            0.0
        };
        let anchor_y_frac = if self.map_gps_valid
            && !self.map_panned
            && self.map_orientation == MapOrientation::HeadingUp
        {
            0.68
        } else {
            0.50
        };
        let (veh_sx, veh_sy) = if self.map_gps_valid {
            if !self.map_panned {
                (400.0f32, 480.0 * anchor_y_frac)
            } else {
                let z_u8 = zoom_f32.floor() as u8;
                let px_per_tile =
                    PIXELS_PER_TILE * 2.0_f64.powf(f64::from(zoom_f32) - f64::from(z_u8));
                let cam_c = GeoCoord::new(cam_lat, cam_lon).unwrap_or(GeoCoord {
                    lat_deg: 0.0,
                    lon_deg: 0.0,
                });
                let veh_c =
                    GeoCoord::new(self.map_vehicle_lat, self.map_vehicle_lon).unwrap_or(cam_c);
                let (cfx, cfy) = geo_to_fractional_tile(cam_c, z_u8);
                let (vfx, vfy) = geo_to_fractional_tile(veh_c, z_u8);
                let wx = (vfx - cfx) * px_per_tile;
                let wy = (vfy - cfy) * px_per_tile;
                let theta = -f64::from(cam_hdg).to_radians();
                let (st, ct) = theta.sin_cos();
                let rx = wx * ct - wy * st;
                let ry = wx * st + wy * ct;
                (
                    (400.0 + rx) as f32,
                    (480.0 * f64::from(anchor_y_frac) + ry) as f32,
                )
            }
        } else {
            (400.0, 326.4)
        };
        let (scale_px, scale_lbl) = compute_map_scale_bar(cam_lat, zoom_f32);
        self.frame.map = MapFrameState {
            pack_loaded: self.map_pack_loaded,
            pack_region: self.map_pack_region,
            gps_valid: self.map_gps_valid,
            panned: self.map_panned,
            recenter_w: self.springs.map_recenter_w.v,
            orientation: self.map_orientation,
            camera_lat: cam_lat,
            camera_lon: cam_lon,
            camera_zoom_f32: zoom_f32,
            camera_heading_deg: cam_hdg,
            anchor_y_frac,
            show_vehicle_cursor: self.map_pack_loaded && self.map_gps_valid,
            vehicle_screen_x: veh_sx,
            vehicle_screen_y: veh_sy,
            vehicle_rel_heading_deg: (self.map_vehicle_heading_deg - cam_hdg).rem_euclid(360.0),
            scale_bar_px: scale_px,
            scale_bar_label: scale_lbl,
            guidance_state: self.map_guidance_state,
            maneuver: self.map_maneuver,
            distance_to_maneuver_m: self.map_distance_to_maneuver_m,
            remaining_distance_m: self.map_remaining_distance_m,
            eta_seconds: self.map_eta_seconds,
            road_name: self.map_road_name,
            destination_name: self.map_destination_name,
        };
    }

    fn sync_frame_from_state(&mut self, poses: ComputedPoses, audio_rms: f32) {
        self.sync_frame_immediate();

        self.frame.wake = self.springs.wake.v;
        self.frame.wake_text = ((self.springs.wake.v - 0.42) / 0.52).clamp(0.0, 1.0);

        self.frame.screen_w = [
            self.springs.home_w.v,
            self.springs.set_w.v,
            self.springs.fm_w.v,
        ];
        self.frame.maps_w = self.springs.maps_w.v;
        self.frame.standby_w = self.springs.standby_w.v;
        self.frame.cp_w = self.springs.cp_w.v;
        self.frame.day_w = self.springs.day_w.v;
        self.frame.steer_deg = self.springs.steer.v;

        self.frame.cam_z = self.springs.cam_z.v;
        self.frame.cam_vel = self.springs.cam_z.vel;
        self.frame.cam_pose = [
            self.springs.cam_roll.v,
            self.springs.cam_yaw.v,
            self.springs.cam_pitch.v,
            poses.motion,
        ];
        self.frame.col_a = [
            self.springs.c_ar.v,
            self.springs.c_ag.v,
            self.springs.c_ab.v,
        ];
        self.frame.col_b = [
            self.springs.c_br.v,
            self.springs.c_bg.v,
            self.springs.c_bb.v,
        ];

        self.frame.pose_cp = poses.cp;
        self.frame.pose_home = poses.home;
        self.frame.pose_set_rail = poses.set_rail;
        self.frame.pose_set_pane = poses.set_pane;
        self.frame.pose_fm = poses.fm;
        self.frame.pose_maps = poses.maps;
        self.frame.pose_standby = poses.standby;

        self.frame.focus_pos = [self.springs.focus_x.v, self.springs.focus_y.v];

        // 48-point twin-contour morphing focal glyph (zero alloc)
        morph_glyph_into(
            &self.glyph_shapes,
            self.springs.home_scroll.v,
            &mut self.frame.glyph_a,
            &mut self.frame.glyph_b,
        );

        // Settings scroll metadata
        let row_count = self.settings[self.set_cat_idx].rows.len();
        let max_scroll_px = ((row_count.saturating_sub(SET_VISIBLE_ROWS) as f32) * SET_ROW_PITCH)
            .max(1.0);
        let scroll_frac = (self.springs.set_scroll_y.v / max_scroll_px).clamp(0.0, 1.0);
        let track_top = 166.0_f32;
        let track_span = 248.0_f32;
        let thumb_len = (track_span
            * ((SET_VISIBLE_ROWS as f32) / (row_count.max(1) as f32)).min(1.0))
            .max(40.0);
        let thumb_top = track_top + scroll_frac * (track_span - thumb_len);
        let last_sep_max_y = (((row_count as isize - 1) as f32) * SET_ROW_PITCH - 14.0).max(0.0);

        self.frame.cat_x = self.springs.cat_x.v;
        self.frame.set_scroll_meta = [
            self.springs.set_scroll_y.v,
            last_sep_max_y,
            thumb_top,
            thumb_top + thumb_len,
        ];
        self.frame.scroll_vis = self.springs.scroll_vis.v;
        self.frame.rail_act = self.springs.rail_act.v;
        self.frame.adjust_w = self.springs.adjust_w.v;
        self.frame.takeover_w = self.springs.takeover_w.v;
        self.frame.slider_norm = self.springs.slider_norm.v;

        // FM / USB
        self.frame.usb_w = self.springs.usb_w.v;
        self.frame.fm_needle_x = self.springs.fm_needle_x.v;
        self.frame.fm_preset_x = self.springs.fm_preset_x.v;
        self.frame.fm_fine_w = self.springs.fm_fine_w.v;
        self.frame.fm_energy = self.springs.fm_energy.v;
        self.frame.audio_rms = audio_rms;

        // Volume
        self.frame.vol_alpha = self.springs.vol_alpha.v;
        self.frame.vol_norm = self.springs.vol_norm.v;
        self.frame.vol_label_w = self.springs.vol_label_w.v;
        self.frame.vol_rgb = [
            self.springs.vol_cr.v,
            self.springs.vol_cg.v,
            self.springs.vol_cb.v,
        ];
    }
}
