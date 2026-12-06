//! Pure-Rust, zero-alloc Kodo Obsidian v1.3 physics, state machine, 3D pose math,
//! 48-point morphing focal glyph, and 100% Commander + Touch direct-manipulation engine.
//!
//! Owned by the `Kodo Physics` specialist (`t6z`).

pub const MORPH_N: usize = 48;
pub const SET_ROW_TOP: f32 = 184.0;
pub const SET_ROW_PITCH: f32 = 68.0;
pub const SET_VISIBLE_ROWS: usize = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    CarPlay,
    Home,
    Fm,
    Settings,
    Reverse,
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
    CarPlayConnected(bool),
    WakeSleep {
        awake: bool,
    },
    ActiveAudioStreamChanged(AudioStream),
    /// Real hardware TLV320AIC310x low-pass RMS level (0.0..=1.0), or None for synthetic demo envelope.
    ExternalAudioRms(Option<f32>),
    /// Clock & ambient CAN telemetry (temp omitted when None — never flash 0 deg!).
    ClockSync {
        hour_24: u8,
        minute: u8,
        outside_temp_f: Option<i16>,
    },
    SetTone(TonePreset),
    SetAudioSource(AudioSource),
    GoScreen(Screen),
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
    RequestDeepSleep,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Pose3D {
    pub pos: [f32; 3],
    pub rot: [f32; 3],
}

impl Pose3D {
    /// Column-major OpenGL `mat4` mapping 2D UI pixels `(0..800, 0..480)` (top-left origin)
    /// into clip space with exact `perspective(900px)` around pivot `(400, 240, 0)`,
    /// matching CSS `perspective(900px) translate3d(pos) rotateZ rotateY rotateX` and
    /// GLSL `projPlane3D` identically.
    pub fn to_mvp_800x480(&self) -> [f32; 16] {
        // Implemented fully by `Kodo Physics` (`t6z`); identity orthographic fallback in stub.
        let _ = self;
        [
            2.0 / 800.0, 0.0, 0.0, 0.0,
            0.0, -2.0 / 480.0, 0.0, 0.0,
            0.0, 0.0, -1.0, 0.0,
            -1.0, 1.0, 0.0, 1.0,
        ]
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

#[derive(Debug, Clone, Copy)]
pub struct UsbTrack {
    pub title: &'static str,
    pub artist: &'static str,
    pub album: &'static str,
    pub fmt: &'static str,
    pub dur_s: f32,
    pub pos_s: f32,
    pub energy: f32,
    pub tempo: f32,
}

#[derive(Debug, Clone, Copy)]
pub enum SettingKind {
    Toggle { on: bool },
    Slider { val: i32, step: i32, min: i32, max: i32, unit: &'static str, signed: bool },
    Cycle { options: &'static [&'static str], idx: usize },
    Info { val: &'static str },
}

#[derive(Debug, Clone, Copy)]
pub struct SettingRow {
    pub label: &'static str,
    pub kind: SettingKind,
}

#[derive(Debug, Clone)]
pub struct SettingCategory {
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
    pub screen: Screen,
    pub prev_screen: Screen,

    pub screen_w: [f32; 3], // [home, settings, fm]
    pub cp_w: f32,
    pub cp_bg_vis: f32,
    pub rev_w: f32, // Instant 0.0 or 1.0 (FMVSS 111 safety cut)
    pub day_w: f32,
    pub effective_day_mode: bool,
    pub steer_deg: f32,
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

    pub focus_pos: [f32; 2],
    pub ripple: f32,
    pub cp_wave: f32,

    // Home
    pub home_idx: usize,
    pub home_scroll: f32,
    pub home_scroll_vel: f32,
    pub dot_pos: [f32; 2],    // [lead, trail]
    pub bg_weights: [f32; 3], // [carplay, fm_usb, settings]
    pub carplay_live: bool,
    pub glyph_a: [[f32; 2]; MORPH_N + 1],
    pub glyph_b: [[f32; 2]; MORPH_N + 1],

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

    // Top bar telemetry
    pub clock_hour_24: u8,
    pub clock_min: u8,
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
            screen: Screen::Home,
            prev_screen: Screen::Home,
            screen_w: [1.0, 0.0, 0.0],
            cp_w: 0.0,
            cp_bg_vis: 1.0,
            rev_w: 0.0,
            day_w: 0.0,
            effective_day_mode: false,
            steer_deg: -14.0,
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
            focus_pos: [400.0, 236.0],
            ripple: 0.0,
            cp_wave: 2.0,
            home_idx: 0,
            home_scroll: 0.0,
            home_scroll_vel: 0.0,
            dot_pos: [0.0, 0.0],
            bg_weights: [1.0, 0.0, 0.0],
            carplay_live: true,
            glyph_a: [[0.0; 2]; MORPH_N + 1],
            glyph_b: [[0.0; 2]; MORPH_N + 1],
            set_zone: SettingsZone::Rail,
            set_cat_idx: 0,
            set_row_idx: 0,
            set_scroll_y: 0.0,
            cat_x: 88.0,
            row_screen_y: SET_ROW_TOP,
            set_scroll_meta: [0.0, 0.0, 166.0, 260.0],
            scroll_vis: 0.0,
            rail_act: 1.0,
            adjust_w: 0.0,
            takeover_w: 0.0,
            slider_norm: 0.67,
            audio_source: AudioSource::Fm,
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
            clock_hour_24: 9,
            clock_min: 41,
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
}

impl Default for KodoEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl KodoEngine {
    pub fn new() -> Self {
        Self {
            frame: KodoFrameState::default(),
            actions: Vec::with_capacity(32),
            settings: Vec::new(),
            usb_tracks: Vec::new(),
        }
    }

    pub fn handle_input(&mut self, _input: KodoInput, _now_s: f64) {}

    pub fn step(&mut self, dt_s: f32, now_s: f64) -> &KodoFrameState {
        let _ = dt_s;
        self.frame.time_s = now_s as f32;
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
        &[]
    }

    pub fn fm_presets(&self) -> &'static [FmPreset] {
        &[]
    }

    pub fn usb_tracks(&self) -> &[UsbTrack] {
        &self.usb_tracks
    }
}
