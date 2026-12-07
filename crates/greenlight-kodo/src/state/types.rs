//! Public data types, inputs, actions, and frame snapshot structures for the Kodo state engine.

use greenlight_hal::{AudioEqParam, HudManeuver, VehicleSettingKey, VehicleSettingValue};

use super::data::{
    settings_cat_x, KodoVehicleState, SettingCategoryId, SettingRowId, SliderFormat, StackStr,
    SETTINGS_CATS,
};
use super::pose::{pose_to_mvp_800x480, project_plane_point_800x480};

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
/// Continuous Commander push-hold or touch-hold duration for 4-layer Uninstall confirmation (#55).
pub const UNINSTALL_HOLD_SECS: f32 = 2.0;
/// Smooth decay duration (~180 ms) when releasing Hold-to-Uninstall early (#55).
pub const UNINSTALL_HOLD_DECAY_SECS: f32 = 0.18;
/// Quiet first-boot removable-USB bottom notice copy (#55).
pub const FIRST_BOOT_USB_NOTICE: &str = "Greenlight ready — you can remove the USB drive";
/// Crisp cubic ease-out fade-in duration (`160 ms`) once backup camera signal locks (Drive #7).
pub const REVERSE_FADE_IN_SECS: f32 = 0.160;
/// Fast obsidian dimming veil duration (`140 ms`, `0.0 -> 0.82`) while ADV7182 locks CVBS (Drive #7).
pub const REVERSE_WARMUP_VEIL_SECS: f32 = 0.140;
/// Peak obsidian veil opacity (`0.82`) over underlying live scene during Reverse camera warm-up.
pub const REVERSE_WARMUP_VEIL_MAX: f32 = 0.82;
/// Smooth Reverse exit crossfade duration (`220 ms` cubic ease-out `1.0 -> 0.0`, Drive #7).
pub const REVERSE_EXIT_FADE_SECS: f32 = 0.220;
/// Maximum warm-up grace window (`1.5 s`) suppressing "Camera Signal Unavailable" while ADV7182 locks.
pub const REVERSE_WARMUP_TIMEOUT_SECS: f32 = 1.50;
/// Issue #58 ACC-OFF Horizon Exhale duration (`220 ms` cubic ease-in-out; fits `<= 250 ms` quiesce).
pub const ACC_OFF_EXHALE_SECS: f32 = 0.220;

/// Cubic ease-out (`1 - (1 - t)^3`) opacity curve over [`REVERSE_FADE_IN_SECS`] (160 ms).
#[inline]
pub fn reverse_fade_ease_out(elapsed_s: f32) -> f32 {
    let t = (elapsed_s / REVERSE_FADE_IN_SECS).clamp(0.0, 1.0);
    let inv = 1.0 - t;
    1.0 - inv * inv * inv
}

/// Fast obsidian dimming veil curve (`0.0 -> 0.82` over [`REVERSE_WARMUP_VEIL_SECS`], 140 ms).
#[inline]
pub fn reverse_warmup_veil_alpha(elapsed_s: f32) -> f32 {
    let t = (elapsed_s / REVERSE_WARMUP_VEIL_SECS).clamp(0.0, 1.0);
    let inv = 1.0 - t;
    REVERSE_WARMUP_VEIL_MAX * (1.0 - inv * inv * inv)
}

/// Smooth Reverse exit crossfade curve (`start_alpha -> 0.0` over [`REVERSE_EXIT_FADE_SECS`], 220 ms).
#[inline]
pub fn reverse_exit_fade_ease_out(elapsed_s: f32, start_alpha: f32) -> f32 {
    let t = (elapsed_s / REVERSE_EXIT_FADE_SECS).clamp(0.0, 1.0);
    let inv = 1.0 - t;
    start_alpha.clamp(0.0, 1.0) * (inv * inv)
}

/// Issue #58 ACC-OFF Horizon Exhale curve (`start_wake -> 0.0` cubic ease-in-out over 220 ms).
#[inline]
pub fn acc_off_exhale_wake(elapsed_s: f32, start_wake: f32) -> f32 {
    let t = (elapsed_s / ACC_OFF_EXHALE_SECS).clamp(0.0, 1.0);
    let ease = t * t * (3.0 - 2.0 * t);
    start_wake.clamp(0.0, 1.0) * (1.0 - ease)
}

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

/// Persistent storage backing reported in `Settings -> System -> Storage` (#54, #55).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StorageMode {
    /// Zero-SD atomic A/B persistence on internal `mmcblk0boot1`.
    InternalPersistent,
    /// Optional SD card `GL_DATA` mounted.
    SdCardGlData,
    /// Volatile RAM-only fallback (bench/sim/unmounted).
    RamOnly,
}

impl StorageMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::InternalPersistent => "Internal · Persistent",
            Self::SdCardGlData => "SD Card · GL_DATA",
            Self::RamOnly => "Temporary · RAM Only",
        }
    }
}

/// Classification of a verified Ed25519 Greenlight USB Key (#54, #55).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbKeyKind {
    /// Verified newer version available -> `"Update Greenlight"` / `"vX.Y · USB ›"`.
    Update,
    /// Verified same/reinstall package -> `"Reinstall from USB"`.
    Reinstall,
}

/// Zero-allocation verified Ed25519 USB Key descriptor (unsigned audio sticks remain `None`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VerifiedUsbKeyUi {
    pub kind: UsbKeyKind,
    pub version: StackStr<16>,
    /// True only when the USB Key was freshly inserted after boot (never auto-pops on Boot #1).
    pub inserted_after_boot: bool,
}

impl VerifiedUsbKeyUi {
    pub fn new(kind: UsbKeyKind, version: &str, inserted_after_boot: bool) -> Self {
        Self {
            kind,
            version: StackStr::from_str_trunc(version),
            inserted_after_boot,
        }
    }
}

/// Fail-closed vehicle safety interlock block reason shared with Track 3 (#54, #55).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterlockBlockReason {
    ReverseEngaged,
    VehicleMoving,
    NotParked,
    VipTelemetryStale,
    AccOff,
    LowBattery,
    BackupUnverified,
    Busy,
}

impl InterlockBlockReason {
    /// Short right-aligned disabled row badge in `Settings -> System` (`0.46` alpha, no chevron).
    pub const fn row_badge(self) -> &'static str {
        match self {
            Self::ReverseEngaged
            | Self::VehicleMoving
            | Self::NotParked
            | Self::VipTelemetryStale => "Park Required",
            Self::AccOff => "Ignition Required",
            Self::LowBattery => "Low Battery",
            Self::BackupUnverified => "Backup Missing",
            Self::Busy => "Busy",
        }
    }

    /// Concise 3.0 s bottom notice when driver taps a blocked row.
    pub const fn notice_text(self, op: LifecycleOpKind) -> &'static str {
        match self {
            Self::ReverseEngaged
            | Self::VehicleMoving
            | Self::NotParked
            | Self::VipTelemetryStale => match op {
                LifecycleOpKind::UsbUpdate => "Shift to Park to Update",
                LifecycleOpKind::RebootToStock => "Shift to Park to Reboot",
                LifecycleOpKind::Uninstall => "Shift to Park to Uninstall",
            },
            Self::AccOff => "Turn ignition ON to continue",
            Self::LowBattery => "Start engine to continue",
            Self::BackupUnverified => "Use USB Installer",
            Self::Busy => "Operation already in progress",
        }
    }

    /// Concise Step-3 fail-closed cancel screen subtitle.
    pub const fn failed_subtext(self) -> &'static str {
        match self {
            Self::ReverseEngaged | Self::VehicleMoving | Self::NotParked => {
                "Safety check tripped · Try again when parked"
            }
            Self::VipTelemetryStale => "Vehicle status unavailable · Try again when parked",
            Self::AccOff => "Ignition turned off · Try again with ignition on",
            Self::LowBattery => "Battery below 11.8 V · Start engine to continue",
            Self::BackupUnverified => "Factory backup missing · Use USB Installer",
            Self::Busy => "Another system operation is active · Try again shortly",
        }
    }
}

/// System lifecycle operation using the pure-obsidian Step-3 progress/complete/failed screen (#55).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LifecycleOpKind {
    RebootToStock,
    Uninstall,
    UsbUpdate,
}

/// Unified Step-3 pure-obsidian lifecycle operation state shared with Track 3 (#54, #55).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LifecycleOpState {
    #[default]
    Idle,
    InProgress {
        op: LifecycleOpKind,
        progress_pct: Option<u8>,
    },
    Complete {
        op: LifecycleOpKind,
    },
    Failed {
        op: LifecycleOpKind,
        reason: Option<InterlockBlockReason>,
        detail: StackStr<64>,
    },
}

/// Complete zero-allocation `Copy` Zero-SD dual-boot, uninstall & USB Key state snapshot (#54, #55).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SystemLifecycleUiState {
    pub storage_mode: StorageMode,
    /// True when an optional SD card is present in the Mazda CMU SD slot.
    pub sd_card_present: bool,
    /// True on internal Zero-SD Direct-IBC installs (hides `Uninstall Greenlight` on SD-only boots).
    pub direct_ibc_installed: bool,
    /// True on first boot after USB install while installer USB stick remains plugged in.
    pub first_boot_usb_notice: bool,
    /// True when vehicle is safely parked (fail-closed false when moving or VIP telemetry stale).
    pub vehicle_parked: bool,
    /// Vehicle speed in tenths of km/h (`0` = stationary).
    pub speed_kph_x10: u16,
    /// Highest-priority active vehicle safety interlock block, if any.
    pub interlock_block: Option<InterlockBlockReason>,
    /// Present strictly for verified Ed25519 Greenlight USB Keys (`None` for audio/unsigned USB).
    pub usb_key: Option<VerifiedUsbKeyUi>,
    /// Step-3 pure-obsidian progress, completion, or fail-closed cancel screen state.
    pub op_state: LifecycleOpState,
}

/// Bench/sim/test default (`vehicle_parked = true`, `RamOnly`, `sd_card_present = true`,
/// `direct_ibc_installed = false`). Production daemon startup (`#54`) MUST initialize from
/// [`SystemLifecycleUiState::fail_closed`] until live VIP telemetry confirms Park.
impl Default for SystemLifecycleUiState {
    fn default() -> Self {
        Self {
            storage_mode: StorageMode::RamOnly,
            sd_card_present: true,
            direct_ibc_installed: false,
            first_boot_usb_notice: false,
            vehicle_parked: true,
            speed_kph_x10: 0,
            interlock_block: None,
            usb_key: None,
            op_state: LifecycleOpState::Idle,
        }
    }
}

impl SystemLifecycleUiState {
    /// Fail-closed automotive startup state: treats vehicle as unparked with
    /// [`InterlockBlockReason::VipTelemetryStale`] until Track 3 (`#54`) confirms live VIP telemetry.
    pub const fn fail_closed() -> Self {
        Self {
            storage_mode: StorageMode::RamOnly,
            sd_card_present: false,
            direct_ibc_installed: false,
            first_boot_usb_notice: false,
            vehicle_parked: false,
            speed_kph_x10: 0,
            interlock_block: Some(InterlockBlockReason::VipTelemetryStale),
            usb_key: None,
            op_state: LifecycleOpState::Idle,
        }
    }

    /// True when vehicle is moving or not parked (silences passive USB Key prompts & gates actions).
    pub const fn is_moving_or_unparked(&self) -> bool {
        !self.vehicle_parked || self.speed_kph_x10 > 0
    }
}

/// Reusable Zero-Box Focus Confirmation Overlay mode (#28, #29, #55).
/// Always preempted unconditionally at 0 ms by FMVSS 111 Reverse!
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfirmKind {
    /// 6-digit Bluetooth SSP numeric comparison (`"482  910"`). Default focus: Right (`"Pair"`).
    SspPasskey {
        passkey: u32,
        device_name: StackStr<32>,
    },
    /// One-shot safety confirmation for `Reboot to Stock Mazda`. Default focus: Left (`"Cancel"`).
    RebootToStock,
    /// 2-step safety confirmation for `Clear All Pairings`. Default focus: Left (`"Cancel"`).
    ClearPairings,
    /// 2-step safety confirmation for forgetting a single paired iPhone. Default focus: Left (`"Cancel"`).
    ForgetPairedDevice {
        index: usize,
        name: StackStr<32>,
        connected: bool,
    },
    /// Uninstall Step 1 (`[Cancel] · Continue`, default Left `"Cancel"`).
    UninstallStep1,
    /// Uninstall Step 2 (`[Cancel] · Hold to Uninstall`, 2.0 s continuous hold, default Left `"Cancel"`).
    UninstallHold,
    /// Calm parked passive USB Key prompt (`[Not Now] · Update` or `[Dismiss] · System`, default Left).
    UsbKeyPrompt {
        kind: UsbKeyKind,
        version: StackStr<16>,
    },
    /// Explicit confirmation when activating `Update Greenlight` / `Reinstall from USB` in System.
    UsbUpdateConfirm {
        kind: UsbKeyKind,
        version: StackStr<16>,
    },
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
    UsbKey,
    RebootToStock,
    ClearPairings,
    UninstallGreenlight,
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
    /// Key release edge (used for true 2.0 s continuous Commander push-hold on Uninstall, #55).
    KeyRelease(HardKey),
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
    /// Drive #3: Hardware ADV7182 backup camera signal lock + warm-up state for crisp 150 ms fade-in
    /// and clean warm-up error suppression (`<= 1.5 s` while OEM camera powers up).
    ReverseCameraSignal { locked: bool, warming_up: bool },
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
    /// Issue #54/#55: Zero-SD storage, first-boot USB notice, vehicle safety interlocks, verified USB Key,
    /// and Step-3 lifecycle operation status snapshot.
    SystemLifecycleUpdated(SystemLifecycleUiState),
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
    /// Drive #5: Cancel an in-flight Bluetooth/CarPlay connection attempt from the paired list.
    CancelBtConnect,
    /// Drive #5: Driver confirmed 2-step removal of paired iPhone index `idx` (with target `name`
    /// guard so async / same-frame list reorders fail closed and never delete the wrong device).
    ForgetPairedDevice { index: usize, name: StackStr<32> },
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
    /// Issue #55: Driver completed 4-layer safety-gated 2.0 s Hold-to-Uninstall confirmation.
    RequestUninstall,
    /// Issue #55: Driver confirmed verified Ed25519 USB Key Update / Reinstall.
    RequestUsbUpdate,
    /// Issue #55: Driver dismissed first-boot removable-USB notice (also auto-clears on USB unplug).
    DismissFirstBootNotice,
    /// Issue #55: Driver dismissed Step-3 fail-closed `Failed` cancel screen (`[Done]`).
    DismissLifecycleFailure,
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
    /// True while on Reverse and awaiting ADV7182 signal lock within [`REVERSE_WARMUP_TIMEOUT_SECS`].
    pub camera_warming_up: bool,
    /// Crisp 160 ms cubic ease-out (`1 - (1 - t)^3`) opacity (`0.0..=1.0`) for locked Reverse video.
    pub reverse_video_alpha: f32,
    /// Fast 140 ms obsidian dimming veil (`0.0..=0.82`) over underlying live scene while locking CVBS.
    pub reverse_entry_veil_alpha: f32,
    /// True when Reverse should display the FMVSS 111 `"Camera Signal Unavailable"` notice.
    pub reverse_signal_unavailable: bool,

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
    /// True when HardKey::Right focused the secondary `"Forget"` action on a paired-device row.
    pub row_forget_focus: bool,
    pub pairing_active: bool,
    pub pairing_remaining_s: f32,
    pub pairing_expired: bool,
    pub bt_adapter_name: StackStr<32>,

    // Reusable Zero-Box Confirmation Overlay (#28, #29, #55; 0 ms Reverse preempted!)
    pub confirm_active: Option<ConfirmKind>,
    pub confirm_w: f32,
    pub confirm_focus_right: bool,
    pub confirm_focus_x: f32,
    /// Continuous 2.0 s Hold-to-Uninstall fill progress (`0.0..=1.0`; 0.0 in Reverse, #55).
    pub uninstall_hold_progress: f32,
    /// True while driver is actively holding Commander Push or Touch on `"Hold to Uninstall"`.
    pub uninstall_holding: bool,
    /// Brief calm status notice (e.g. `"Shift to Park to Uninstall"`), zero box.
    pub status_notice: StackStr<64>,
    /// True when sticky first-boot removable-USB notice should render (0 ms Reverse/unplug cleared).
    pub first_boot_notice_visible: bool,
    /// Zero-SD Dual-Boot, Uninstall & Passive USB Key snapshot (0 ms Reverse suppresses `op_state`).
    pub lifecycle: SystemLifecycleUiState,
    /// Active Step-3 pure-obsidian lifecycle overlay (`Idle` whenever Reverse is active!).
    pub lifecycle_op_visible: LifecycleOpState,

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
            camera_warming_up: false,
            reverse_video_alpha: 0.0,
            reverse_entry_veil_alpha: 0.0,
            reverse_signal_unavailable: false,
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
            row_forget_focus: false,
            pairing_active: false,
            pairing_remaining_s: PAIRING_WINDOW_SECS,
            pairing_expired: false,
            bt_adapter_name: StackStr::from_str_trunc("Mazda Greenlight"),
            confirm_active: None,
            confirm_w: 0.0,
            confirm_focus_right: false,
            confirm_focus_x: 260.0,
            uninstall_hold_progress: 0.0,
            uninstall_holding: false,
            status_notice: StackStr::new(),
            first_boot_notice_visible: false,
            lifecycle: SystemLifecycleUiState::default(),
            lifecycle_op_visible: LifecycleOpState::Idle,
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
