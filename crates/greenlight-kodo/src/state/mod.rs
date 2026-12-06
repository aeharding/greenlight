//! Pure-Rust, zero-alloc Kodo Obsidian v1.3 physics, state machine, 3D pose math,
//! 48-point morphing focal glyph, and 100% Commander + Touch direct-manipulation engine.
//!
//! Owned by the `Kodo Physics` specialist (`t6z`).

pub mod data;
pub mod glyph;
pub mod pose;
pub mod springs;
mod touch;

#[cfg(test)]
mod tests;

pub use data::{
    default_settings_cats, format_mm_ss, format_slider_row, format_slider_val, freq_to_x,
    get_vol_stream_colors, preset_center_x, station_for_freq, tone_palette,
    CARPLAY_STANDBY_PALETTE, DISPLAY_ROW_AUTO_SCREEN_OFF, DISPLAY_ROW_ILLUMINATION,
    DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIME_FORMAT, DISPLAY_ROW_WAKE_FOR_NAV, FM_PRESETS,
    HOME_ITEMS, SETTINGS_CATS, SYSTEM_ROW_REVERSE_GUIDES, SettingCategorySpec, StackStr, TONES,
    TONE_OBSIDIAN, TONE_TAKUMI, TonePalette, USB_AUDIO_PALETTE, USB_TRACKS,
    VEHICLE_ROW_COMMANDER_HOME,
};
pub use glyph::{morph_glyph_into, sample_all_glyphs, sample_glyph, GlyphShape};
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
        pose_to_mvp_800x480(self)
    }

    /// Projects a plane-local 2D pixel `(u, v)` into 800x480 screen space via `to_mvp_800x480`.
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
    /// Issue #1 smooth night-driving compositor black scrim (`0.0..=1.0`; forced `0.0` in Reverse).
    pub night_scrim_alpha: f32,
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
            night_scrim_alpha: 0.0,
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
    glyph_shapes: [GlyphShape; 3],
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

    // Home
    pub(crate) home_idx: usize,
    pub(crate) home_dragging: bool,

    // Settings
    pub(crate) set_zone: SettingsZone,
    pub(crate) set_cat_idx: usize,
    pub(crate) set_row_idx: usize,
    pub(crate) set_scroll_idx: usize,

    // FM / USB Audio
    pub(crate) audio_source: AudioSource,
    pub(crate) fm_mode: FmMode,
    pub(crate) preset_idx: usize,
    pub(crate) tuned_freq: f32,
    pub(crate) usb_idx: usize,
    pub(crate) usb_playing: bool,
    pub(crate) external_audio_rms: Option<f32>,

    // Reverse steering & impulses
    pub(crate) steer_deg: f32,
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

    // Active touch direct-manipulation state
    pub(crate) drag: Option<TouchDrag>,
}

impl Default for KodoEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl KodoEngine {
    /// Initializes the Kodo Obsidian v1.3 engine, pre-allocating all tables, action ring,
    /// and 48-point focal glyph geometry so `step()` and `handle_input()` perform zero heap allocations.
    pub fn new() -> Self {
        let glyph_shapes = sample_all_glyphs();
        let springs = KodoSprings::new();
        let settings = default_settings_cats();
        let usb_tracks = USB_TRACKS.to_vec();

        let mut engine = Self {
            frame: KodoFrameState::default(),
            actions: Vec::with_capacity(64),
            settings,
            usb_tracks,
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
            set_zone: SettingsZone::Rail,
            set_cat_idx: 0,
            set_row_idx: 0,
            set_scroll_idx: 0,
            audio_source: AudioSource::Fm,
            fm_mode: FmMode::Presets,
            preset_idx: 2,
            tuned_freq: 91.5,
            usb_idx: 0,
            usb_playing: true,
            external_audio_rms: None,
            steer_deg: -14.0,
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
            drag: None,
        };

        // Populate initial frame snapshot from initial springs, poses, and Stop 0 focal glyph.
        let poses = compute_3d_poses(&engine.springs);
        engine.sync_frame_from_state(poses, 0.0);
        engine
    }

    /// Initializes the Kodo Obsidian v1.3 engine with clean live automotive defaults (P0-5):
    /// - `carplay_live = false` (no phantom CarPlay glass before an actual session connects)
    /// - `steer_deg = 0.0` (straight Reverse trajectory guides until real CAN steering arrives)
    /// - `usb_playing = false` (no phantom USB playback state at boot)
    /// - `outside_temp_f = None` (omit temperature readout until real CAN/HAL telemetry arrives)
    pub fn new_live() -> Self {
        let mut engine = Self::new();
        engine.live_mode = true;
        engine.carplay_live = false;
        engine.springs.cp_bg_vis.snap(0.0);
        engine.steer_deg = 0.0;
        engine.springs.steer.snap(0.0);
        engine.usb_playing = false;
        engine.frame.carplay_live = false;
        engine.frame.cp_bg_vis = 0.0;
        engine.frame.steer_deg = 0.0;
        engine.frame.usb_playing = false;
        engine.frame.outside_temp_f = None;
        let poses = compute_3d_poses(&engine.springs);
        engine.sync_frame_from_state(poses, 0.0);
        engine.actions.clear();
        engine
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
                }
            }
            KodoInput::CarPlayConnected(connected) => self.handle_carplay_connected(connected),
            KodoInput::WakeSleep { awake } => self.set_awake(awake),
            KodoInput::ActiveAudioStreamChanged(stream) => {
                let prev = self.active_audio_stream;
                self.active_audio_stream = stream;
                // In live automotive mode (`new_live()`), the green (400, 34) call timer is driven
                // exclusively by `CallTimerSync` (from CarPlay `CallState`) so Siri (`Voice`) never
                // spawns a phantom 0:00 phone-call timer (P1-2).
                if !self.live_mode {
                    if stream == AudioStream::Phone && prev != AudioStream::Phone {
                        self.call_elapsed_s = Some(0.0);
                    } else if stream != AudioStream::Phone {
                        self.call_elapsed_s = None;
                    }
                }
            }
            KodoInput::ExternalAudioRms(rms) => {
                self.external_audio_rms = rms.map(|v| if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 });
            }
            KodoInput::ClockSync {
                hour_24,
                minute,
                outside_temp_f,
            } => {
                self.frame.clock_hour_24 = hour_24.min(23);
                self.frame.clock_min = minute.min(59);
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
                    self.go_screen(scr);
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
        }

        // Keep discrete & immediate fields (especially 0ms Reverse rev_w and 1:1 touch drag) live right away.
        self.sync_frame_immediate();
    }

    /// Advances all critically-damped springs, 3D projective poses, 48-point focal glyph morph,
    /// audio breath, USB progress, and timers by `dt_s` with strictly zero heap allocations.
    pub fn step(&mut self, dt_s: f32, now_s: f64) -> &KodoFrameState {
        let dt = if dt_s.is_finite() {
            dt_s.clamp(0.0, 0.035)
        } else {
            0.0
        };
        let t_sec = now_s as f32;
        self.frame.time_s = t_sec;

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
        self.springs.cp_w.target = if base_screen == Screen::CarPlay { 1.0 } else { 0.0 };
        self.springs.day_w.target = if self.effective_day_mode() { 1.0 } else { 0.0 };
        self.springs.steer.target = self.steer_deg;

        // Safety Rule (FMVSS 111): Reverse Camera is an INSTANT 0ms direct hardware cut — ZERO spring delay!
        self.springs.rev_w.snap(if is_rev { 1.0 } else { 0.0 });

        // Continuous live Home backdrop weights driven by home_scroll.v
        self.update_home_backdrop_targets(base_screen, is_rev);

        // CarPlay-Primary 3-Level Z-Depth Hierarchy: 0 = CarPlay, 1 = Home, 2 = FM/USB or Settings
        self.springs.cam_z.target = match base_screen {
            Screen::CarPlay => 0.0,
            Screen::Home => 1.0,
            Screen::Fm | Screen::Settings | Screen::Reverse => 2.0,
        };
        self.springs.cat_x.target = 88.0 + (self.set_cat_idx as f32) * 156.0;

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
        if is_usb && self.usb_playing && !self.music_muted && self.awake && !self.usb_tracks.is_empty() {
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
            if self.usb_playing {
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

    /// Returns the currently tuned FM station metadata (matched preset or manual-tune fallback).
    pub fn current_station(&self) -> FmPreset {
        station_for_freq(self.tuned_freq)
    }

    /// Returns the active tone preset (`Adaptive`, `Obsidian`, or `Takumi`).
    pub fn tone(&self) -> TonePreset {
        self.tone
    }

    /// Returns the currently reported HAL audio stream.
    pub fn active_audio_stream(&self) -> AudioStream {
        self.active_audio_stream
    }

    /// Returns whether hardware reverse gear is currently engaged.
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
            // FMVSS 111 safety rule: NEVER sleep or emit RequestDeepSleep while hardware
            // Reverse is engaged; defer sleep until ReverseChanged { engaged: false }.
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
        }
    }

    pub(crate) fn go_screen(&mut self, scr: Screen) {
        if !self.awake {
            self.set_awake(true);
        }
        let was_carplay = self.screen == Screen::CarPlay;
        // Stepping back out of CarPlay into Home lands on Stop 0 (CarPlay) for seamless rack-focus.
        if was_carplay && scr == Screen::Home {
            self.home_idx = 0;
        }
        self.screen = scr;

        if scr == Screen::CarPlay && !was_carplay {
            self.push_action(KodoAction::FocusCarPlay {
                deep_link_maps: false,
            });
        } else if was_carplay && scr != Screen::CarPlay && scr != Screen::Reverse {
            self.push_action(KodoAction::ReturnFromCarPlay);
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
        if self.screen != Screen::Reverse {
            self.prev_screen = self.screen;
        }
        self.screen = Screen::Reverse;
        self.drag = None;
        self.home_dragging = false;
        // FMVSS 111: 0 ms instant hardware cut!
        self.springs.rev_w.snap(1.0);
    }

    pub(crate) fn exit_reverse_to(&mut self, target: Screen) {
        self.screen = target;
        self.springs.rev_w.snap(0.0);
    }

    fn handle_carplay_connected(&mut self, connected: bool) {
        self.carplay_live = connected;
        if connected {
            // Non-Hijacking CarPlay Auto-Launch (v1.3):
            // Auto-enter CarPlay ONLY if on Screen::Home with home_idx == 0,
            // user has not navigated away since boot, Auto-Launch setting is enabled, and awake.
            if self.awake
                && self.screen == Screen::Home
                && self.home_idx == 0
                && !self.user_navigated_from_boot
                && self.carplay_auto_launch_enabled()
            {
                self.go_screen(Screen::CarPlay);
            } else {
                // Whisper-quiet emerald arrival shimmer without hijacking the active screen!
                self.cp_wave = -0.18;
            }
        } else {
            if self.screen == Screen::CarPlay {
                self.go_screen(Screen::Home);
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

    pub(crate) fn cmd_rotate(&mut self, delta: i32) {
        if !self.awake {
            self.set_awake(true);
            return;
        }
        if delta == 0 {
            return;
        }
        self.ripple_energy = 1.0;

        match self.screen {
            Screen::Reverse => {
                // FMVSS 111 safety rule: during live hardware Reverse, trajectory guides MUST
                // come exclusively from vehicle CAN `SteeringAngleDeg` — never let accidental
                // Commander knob rotation falsify `steer_deg`.
                if !self.hw_reverse_engaged {
                    self.steer_deg = (self.steer_deg + (delta as f32) * 4.0).clamp(-32.0, 32.0);
                }
            }
            Screen::CarPlay => {}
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
                        // Crisp tactile elastic end-stop micro-nudge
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

        match self.screen {
            Screen::Reverse => {}
            Screen::CarPlay => {
                self.user_navigated_from_boot = true;
                self.go_screen(Screen::Home);
            }
            Screen::Home => match self.home_idx {
                0 => {
                    if self.carplay_live {
                        self.go_screen(Screen::CarPlay);
                    }
                }
                1 => {
                    self.user_navigated_from_boot = true;
                    self.go_screen(Screen::Fm);
                }
                2 => {
                    self.user_navigated_from_boot = true;
                    self.set_zone = SettingsZone::Rail;
                    self.go_screen(Screen::Settings);
                }
                _ => {}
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
                        SettingKind::Info { .. } => {}
                    }
                }
                SettingsZone::Adjust => {
                    self.set_zone = SettingsZone::Pane;
                }
            },
            Screen::Fm => {
                if self.audio_source == AudioSource::Usb {
                    self.usb_playing = !self.usb_playing;
                    self.push_action(KodoAction::UsbSetPlaying(self.usb_playing));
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
        match self.screen {
            Screen::Reverse => {
                if !self.hw_reverse_engaged {
                    let target = self.prev_screen;
                    self.exit_reverse_to(target);
                }
            }
            Screen::Settings => match self.set_zone {
                SettingsZone::Adjust => self.set_zone = SettingsZone::Pane,
                SettingsZone::Pane => self.set_zone = SettingsZone::Rail,
                SettingsZone::Rail => self.go_screen(Screen::Home),
            },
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
                self.user_navigated_from_boot = true;
                match self.screen {
                    Screen::CarPlay => {
                        self.home_idx = 0;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Home => {
                        if self.carplay_live {
                            self.go_screen(Screen::CarPlay);
                        }
                    }
                    Screen::Fm => {
                        self.home_idx = 1;
                        self.go_screen(Screen::Home);
                    }
                    Screen::Settings => {
                        self.home_idx = 2;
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
                self.user_navigated_from_boot = true;
                if self.carplay_live {
                    if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::CarPlay);
                    } else {
                        self.screen = Screen::CarPlay;
                    }
                    self.push_action(KodoAction::FocusCarPlay {
                        deep_link_maps: true,
                    });
                } else {
                    self.home_idx = 0;
                    if self.screen == Screen::Reverse {
                        self.exit_reverse_to(Screen::Home);
                    } else {
                        self.go_screen(Screen::Home);
                    }
                    self.springs.cam_z.vel -= 1.2;
                }
            }
            HardKey::Music => {
                if !self.awake {
                    self.set_awake(true);
                }
                if self.screen == Screen::Reverse && self.hw_reverse_engaged {
                    return;
                }
                self.user_navigated_from_boot = true;
                if self.screen == Screen::Fm {
                    if !self.usb_tracks.is_empty() {
                        let next = match self.audio_source {
                            AudioSource::Fm => AudioSource::Usb,
                            AudioSource::Usb => AudioSource::Fm,
                        };
                        self.set_audio_source(next);
                    }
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
                if self.screen == Screen::Settings && self.set_zone == SettingsZone::Rail {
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
                if self.screen == Screen::Settings
                    && self.set_zone == SettingsZone::Pane
                    && self.set_row_idx == 0
                {
                    self.set_zone = SettingsZone::Rail;
                } else {
                    self.cmd_rotate(-1);
                }
            }
        }
    }

    fn adjust_volume(&mut self, delta: i32) {
        if !self.awake {
            return;
        }
        // Opportunistically bind to whichever stream is active when overlay opens;
        // keep latched while open so a finishing Nav prompt never hijacks Music mid-turn!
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

    /// 1-Row Lookahead Settings scroll window (`index.html` lines 2713–2733).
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
        use core::fmt::Write as _;
        let mut ps_buf = StackStr::<16>::new();
        if let Some(s) = ps {
            let _ = ps_buf.write_str(s.trim());
        }
        let mut pty_buf = StackStr::<24>::new();
        if let Some(s) = pty {
            let _ = pty_buf.write_str(s.trim());
        }
        let mut rt_buf = StackStr::<80>::new();
        if let Some(s) = rt {
            let _ = rt_buf.write_str(s.trim());
        }
        self.live_rds = Some(LiveRdsOverlay {
            freq_khz,
            ps: ps_buf,
            pty: pty_buf,
            rt: rt_buf,
            stereo,
        });
    }

    /// Clear any live RDS overlay (e.g. when tuning away to a fresh frequency).
    pub fn clear_live_rds(&mut self) {
        self.live_rds = None;
    }

    /// Currently active live RDS overlay, if populated from UART5 RS-485.
    pub fn live_rds(&self) -> Option<&LiveRdsOverlay> {
        self.live_rds.as_ref()
    }

    /// Silently synchronize a Cycle setting row without emitting `KodoAction::SettingChanged`
    /// (used when external CLI/IPC updates preferences so Settings UI stays in sync).
    pub fn set_setting_cycle_silent(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        if let Some(SettingRow {
            kind: SettingKind::Cycle { options, idx },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
            && new_idx < options.len()
        {
            *idx = new_idx;
            self.sync_frame_immediate();
        }
    }

    /// Silently synchronize a Toggle setting row without emitting `KodoAction::SettingChanged`.
    pub fn set_setting_toggle_silent(&mut self, cat_idx: usize, row_idx: usize, new_on: bool) {
        if let Some(SettingRow {
            kind: SettingKind::Toggle { on },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
        {
            *on = new_on;
            self.sync_frame_immediate();
        }
    }

    /// Silently synchronize a Slider setting row without emitting `KodoAction::SettingChanged`
    /// or `KodoAction::SetNightTrim` (used for boot hydration from `greenlight-persist`).
    pub fn set_setting_slider_silent(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        if let Some(SettingRow {
            kind:
                SettingKind::Slider {
                    val, min, max, ..
                },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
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
        if let Some(SettingRow {
            kind: SettingKind::Toggle { on },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
            && *on != new_on
        {
            *on = new_on;
            self.push_action(KodoAction::SettingChanged {
                cat_idx,
                row_idx,
                value: i32::from(new_on),
            });
        }
    }

    pub(crate) fn set_setting_slider(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        let mut changed = false;
        let mut clamped = new_val;
        if let Some(SettingRow {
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
                changed = true;
            }
        }
        if changed {
            self.push_action(KodoAction::SettingChanged {
                cat_idx,
                row_idx,
                value: clamped,
            });
            // Display -> Night Trim (cat 2, row 1)
            if cat_idx == 2 && row_idx == 1 {
                self.push_action(KodoAction::SetNightTrim(clamped as i8));
            }
        }
    }

    pub(crate) fn set_setting_cycle(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        let prev_day = self.effective_day_mode();
        let mut changed = false;
        if let Some(SettingRow {
            kind: SettingKind::Cycle { options, idx },
            ..
        }) = self.settings.get_mut(cat_idx).and_then(|c| c.rows.get_mut(row_idx))
            && new_idx < options.len()
            && *idx != new_idx
        {
            *idx = new_idx;
            changed = true;
        }
        if changed {
            self.push_action(KodoAction::SettingChanged {
                cat_idx,
                row_idx,
                value: new_idx as i32,
            });
            // Display -> Illumination (cat 2, row 0)
            if cat_idx == 2 && row_idx == 0 {
                let new_day = self.effective_day_mode();
                if new_day != prev_day {
                    self.push_action(KodoAction::SetDayMode(new_day));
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
        }) = self.settings.get(2).and_then(|c| c.rows.first())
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
            self.settings.get(2).and_then(|c| c.rows.get(2)),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
    }

    fn is_24h_enabled(&self) -> bool {
        matches!(
            self.settings.get(2).and_then(|c| c.rows.get(3)),
            Some(SettingRow {
                kind: SettingKind::Cycle { idx: 1, .. },
                ..
            })
        )
    }

    fn carplay_auto_launch_enabled(&self) -> bool {
        matches!(
            self.settings.get(3).and_then(|c| c.rows.first()),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
    }

    fn reverse_guides_enabled(&self) -> bool {
        matches!(
            self.settings.get(4).and_then(|c| c.rows.get(1)),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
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
            Screen::Fm => {
                if self.audio_source == AudioSource::Usb {
                    USB_AUDIO_PALETTE
                } else {
                    TonePalette {
                        col_a: HOME_ITEMS[1].col_a,
                        col_b: HOME_ITEMS[1].col_b,
                    }
                }
            }
            Screen::Settings | Screen::CarPlay | Screen::Reverse => TonePalette {
                col_a: HOME_ITEMS[2].col_a,
                col_b: HOME_ITEMS[2].col_b,
            },
        }
    }

    fn update_home_backdrop_targets(&mut self, base_screen: Screen, is_rev: bool) {
        let hs = self.springs.home_scroll.v.clamp(0.0, 2.0);
        self.springs.bg_w0.target = (1.0 - hs).max(0.0);
        self.springs.bg_w1.target = (1.0 - (hs - 1.0).abs()).max(0.0);
        self.springs.bg_w2.target = (hs - 1.0).max(0.0);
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
        let hs = self.springs.home_scroll.v.clamp(0.0, 2.0);
        let w0 = (1.0 - hs).max(0.0);
        let w1 = (1.0 - (hs - 1.0).abs()).max(0.0);
        let w2 = (hs - 1.0).max(0.0);
        let cp_vis = if self.screen == Screen::Home && self.carplay_live {
            w0
        } else {
            0.0
        };
        self.springs.bg_w0.snap(w0);
        self.springs.bg_w1.snap(w1);
        self.springs.bg_w2.snap(w2);
        self.springs.cp_bg_vis.snap(cp_vis);
    }

    /// Mirrors discrete and immediate fields into `self.frame` right after `handle_input()`
    /// so safety cuts (`rev_w = 1.0`) and 1:1 touch drag positions are observable with 0ms latency.
    fn sync_frame_immediate(&mut self) {
        self.frame.awake = self.awake;
        self.frame.screen = self.screen;
        self.frame.prev_screen = self.prev_screen;
        self.frame.rev_w = self.springs.rev_w.v;
        self.frame.effective_day_mode = self.effective_day_mode();
        self.frame.reverse_guides_on = self.reverse_guides_enabled();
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
        ];
        self.frame.cp_bg_vis = self.springs.cp_bg_vis.v;
        self.frame.carplay_live = self.carplay_live;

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
        self.frame.night_scrim_alpha =
            if self.screen == Screen::Reverse || self.hw_reverse_engaged {
                0.0
            } else {
                self.night_scrim_alpha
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

        self.frame.focus_pos = [self.springs.focus_x.v, self.springs.focus_y.v];

        // 48-point twin-contour morphing focal glyph (zero alloc)
        morph_glyph_into(
            &self.glyph_shapes,
            self.springs.home_scroll.v,
            &mut self.frame.glyph_a,
            &mut self.frame.glyph_b,
        );

        // Settings scroll metadata (matches GLSL uSetScroll in index.html lines 2614–2621)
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
