//! Pure-Rust, zero-alloc Kodo Obsidian v1.3 physics, state machine, 3D pose math,
//! 48-point morphing focal glyph, CarPlay Standby / SSP Pairing (#28), Honest v1.0 Settings IA (#29),
//! and 100% Commander + Touch direct-manipulation engine.

mod controls;
pub mod data;
mod frame_sync;
pub mod glyph;
mod maps;
pub mod pose;
mod settings;
pub mod springs;
mod touch;
mod types;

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
    CARPLAY_ROW_COMMANDER_HOME, CARPLAY_ROW_PAIR_NEW, CARPLAY_STANDBY_PALETTE, CAT_AUDIO,
    CAT_CARPLAY, CAT_DISPLAY, CAT_SYSTEM, DISPLAY_ROW_AUDIO_BREATH, DISPLAY_ROW_AUTO_SCREEN_OFF, DISPLAY_ROW_ILLUMINATION,
    DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIMEZONE, DISPLAY_ROW_TIME_FORMAT,
    DISPLAY_ROW_WAKE_FOR_NAV, FM_PRESETS, HOME_ITEMS, HOME_STOP_CARPLAY, HOME_STOP_FM,
    HOME_STOP_MAPS, HOME_STOP_SETTINGS, KodoVehicleState, SETTINGS_CATS, SYSTEM_ROW_CLEAR_PAIRINGS,
    SYSTEM_ROW_OS_VERSION, SYSTEM_ROW_REBOOT_STOCK, SYSTEM_ROW_STORAGE, SYSTEM_ROW_VIP_LINK,
    SettingCategoryId, SettingCategorySpec, SettingRowId, SliderFormat,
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
    compute_3d_poses, compute_3d_poses_with_recede, hinge_pose_x, pose_to_mvp_800x480,
    proj_plane_3d, project_plane_point_800x480, ComputedPoses, PERSPECTIVE_PX, PIVOT_X, PIVOT_Y,
};
pub use settings::settings_row_screen_y;
pub use springs::{
    rubber_band, smoothstep, step_spring, KodoSprings, Spring, WAKE_REVEAL_D, WAKE_REVEAL_K,
    WAKE_SLEEP_D, WAKE_SLEEP_K,
};
pub use types::*;

use touch::TouchDrag;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum UninstallHoldSource {
    Commander,
    Touch,
}

/// Displayed Volume HUD level/mute snapshot while `vol_phase != VolHudPhase::Hidden`.
///
/// Updated ONLY by explicit user/overlay actions (`show_overlay == true`, `VolumeDelta`, touch drag,
/// or `HardKey::Mute` when not locked on Nav/Phone) so background silent syncs (`show_overlay == false`)
/// update ONLY the hidden per-stream cache and NEVER mutate or jump a visible/retracting slider!
#[derive(Debug, Clone, Copy)]
pub(crate) struct VolHudDisplaySnapshot {
    pub level: u8,
    pub remembered_norm: f32,
    pub muted: bool,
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
    pub(crate) cold_boot_reveal_armed: bool,
    pub(crate) deep_sleep_requested: bool,
    pub(crate) pending_sleep_after_reverse: bool,
    pub(crate) screen: Screen,
    pub(crate) prev_screen: Screen,
    pub(crate) hw_reverse_engaged: bool,
    /// Boot Auto-Launch Latch (Drive #8): armed `true` on boot while untouched on Home Stop 0;
    /// permanently disarms to `false` on ANY user navigation/input off Home Stop 0 so background
    /// auto-connect completes silently without ever hijacking the driver's screen!
    pub(crate) boot_auto_launch_armed: bool,
    /// Set `true` when the user explicitly requests connecting/switching to a phone so CarPlay
    /// opens seamlessly as soon as that connection becomes live.
    pub(crate) explicit_launch_pending: bool,

    // Home, Spatial Device Horizon & In-Place Pairing (Drive #8)
    pub(crate) home_idx: usize,
    pub(crate) home_dragging: bool,
    pub(crate) device_horizon_open: bool,
    pub(crate) dev_idx: usize,
    pub(crate) pairing_horizon_open: bool,
    pub(crate) pairing_origin_was_device_horizon: bool,
    pub(crate) carplay_device_name: StackStr<32>,
    pub(crate) carplay_fault: Option<StackStr<64>>,
    pub(crate) standby_mode: StandbyMode,
    pub(crate) standby_row_idx: usize,
    pub(crate) pairing_origin_screen: Screen,
    pub(crate) standby_wait_elapsed_s: f32,
    pub(crate) pairing_active: bool,
    pub(crate) pairing_remaining_s: f32,
    pub(crate) pairing_expired: bool,
    pub(crate) bt_adapter_name: StackStr<32>,

    // Settings -> Phones Inline Row Expansion (zero modals!)
    pub(crate) expanded_phone_idx: Option<usize>,
    pub(crate) expanded_phone_name: StackStr<32>,
    /// 0 = Connect / Disconnect / Cancel Connection (x=235), 1 = instant 1-push Forget (x=565).
    pub(crate) phone_inline_action: usize,

    // Reusable Zero-Box Focus Confirmation Overlay (#28, #29, #55)
    pub(crate) confirm: Option<ConfirmKind>,
    pub(crate) confirm_focus_right: bool,
    pub(crate) uninstall_hold_source: Option<UninstallHoldSource>,
    pub(crate) uninstall_hold_elapsed_s: f32,
    pub(crate) status_notice: StackStr<64>,
    pub(crate) status_notice_timer: f32,
    // Zero-SD Dual-Boot, Uninstall & Passive Ed25519 USB Key state (#54, #55)
    pub(crate) lifecycle: SystemLifecycleUiState,
    pub(crate) usb_prompt_dismissed: bool,
    pub(crate) last_usb_key_present: bool,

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

    // Reverse steering, camera signal & 60.0 FPS single-pass transitions (Drive #8)
    pub(crate) steer_deg: f32,
    pub(crate) has_live_steering: bool,
    pub(crate) camera_signal_live: bool,
    pub(crate) camera_warming_up: bool,
    pub(crate) reverse_warmup_elapsed_s: f32,
    pub(crate) reverse_fade_elapsed_s: f32,
    pub(crate) reverse_exit_phase: ReverseExitPhase,
    pub(crate) reverse_exit_elapsed_s: f32,
    pub(crate) carplay_video_ready: bool,
    pub(crate) home_carplay_exhale_active: bool,
    pub(crate) home_carplay_exhale_elapsed_s: f32,
    pub(crate) cp_unblur_elapsed_s: f32,
    pub(crate) acc_off_exhale_elapsed_s: f32,
    pub(crate) acc_off_exhale_start_wake: f32,
    pub(crate) ripple_energy: f32,
    pub(crate) cp_wave: f32,

    // Multi-stream volume & Drive #8 Concept #7 Sculpted Right Crescent state
    pub(crate) active_audio_stream: AudioStream,
    /// Stream targeted by volume knob / touch-drag while the HUD is latched (`Nav`/`Phone`/`Music`).
    /// Never overwritten by Music-only Mute toggles or silent background syncs until the slider
    /// dismisses to `VolHudPhase::Hidden`!
    pub(crate) latched_vol_stream: Option<AudioStream>,
    /// Stream currently rendered on the Concept #7 Volume HUD (matches `latched_vol_stream`
    /// continuously while latched, or shows `Music` when Mute is toggled from `Hidden`).
    pub(crate) vol_hud_stream: Option<AudioStream>,
    /// Frozen visible-slider snapshot while `vol_phase != VolHudPhase::Hidden` so silent
    /// `show_overlay == false` background syncs never mutate or jump the visible slider.
    pub(crate) vol_hud_display: Option<VolHudDisplaySnapshot>,
    pub(crate) vol_music: u8,
    pub(crate) vol_remembered_music: u8,
    pub(crate) vol_nav: u8,
    pub(crate) vol_phone: u8,
    pub(crate) music_muted: bool,
    pub(crate) vol_phase: VolHudPhase,
    pub(crate) vol_anim_t: f32,
    pub(crate) vol_timer: f32,
    pub(crate) vol_impulse: f32,
    pub(crate) right_edge_luma: Option<u8>,
    pub(crate) vol_pearl_active: bool,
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
            cold_boot_reveal_armed: false,
            deep_sleep_requested: false,
            pending_sleep_after_reverse: false,
            screen: Screen::Home,
            prev_screen: Screen::Home,
            hw_reverse_engaged: false,
            boot_auto_launch_armed: true,
            explicit_launch_pending: false,
            home_idx: 0,
            home_dragging: false,
            device_horizon_open: false,
            dev_idx: 0,
            pairing_horizon_open: false,
            pairing_origin_was_device_horizon: false,
            carplay_device_name: StackStr::from_str_trunc("Wireless CarPlay"),
            carplay_fault: None,
            standby_mode: StandbyMode::DeviceList,
            standby_row_idx: 0,
            pairing_origin_screen: Screen::Home,
            standby_wait_elapsed_s: 0.0,
            pairing_active: false,
            pairing_remaining_s: PAIRING_WINDOW_SECS,
            pairing_expired: false,
            bt_adapter_name: StackStr::from_str_trunc("Mazda Greenlight"),
            expanded_phone_idx: None,
            expanded_phone_name: StackStr::new(),
            phone_inline_action: 0,
            confirm: None,
            confirm_focus_right: false,
            uninstall_hold_source: None,
            uninstall_hold_elapsed_s: 0.0,
            status_notice: StackStr::new(),
            status_notice_timer: 0.0,
            lifecycle: SystemLifecycleUiState::default(),
            usb_prompt_dismissed: false,
            last_usb_key_present: false,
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
            camera_warming_up: false,
            reverse_warmup_elapsed_s: 0.0,
            reverse_fade_elapsed_s: 0.0,
            reverse_exit_phase: ReverseExitPhase::Idle,
            reverse_exit_elapsed_s: 0.0,
            carplay_video_ready: true,
            home_carplay_exhale_active: false,
            home_carplay_exhale_elapsed_s: 0.0,
            cp_unblur_elapsed_s: 0.0,
            acc_off_exhale_elapsed_s: 0.0,
            acc_off_exhale_start_wake: 0.0,
            ripple_energy: 0.0,
            cp_wave: 2.0,
            active_audio_stream: AudioStream::Music,
            latched_vol_stream: None,
            vol_hud_stream: None,
            vol_hud_display: None,
            vol_music: 24,
            vol_remembered_music: 24,
            vol_nav: 28,
            vol_phone: 30,
            music_muted: false,
            vol_phase: VolHudPhase::Hidden,
            vol_anim_t: 0.0,
            vol_timer: 0.0,
            vol_impulse: 0.0,
            right_edge_luma: None,
            vol_pearl_active: false,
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
        engine.carplay_video_ready = false;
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

    /// Arm the zero-flash cold-boot obsidian state (`wake = 0.0`, pure `#000000` Frame 0 scanout
    /// while the LVDS backlight is held off) for `#43` Milestone #2.
    ///
    /// Keeps `awake = true` so early Commander/touch input is never swallowed, and is an
    /// unconditional no-op whenever FMVSS 111 Reverse is active (0 ms delay!).
    pub fn arm_cold_boot_reveal(&mut self) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return;
        }
        self.cold_boot_reveal_armed = true;
        self.awake = true;
        self.springs.wake.snap(0.0);
        self.sync_frame_immediate();
    }

    /// Release the cold-boot hold right after Frame-0 VSYNC (synchronized with backlight lift)
    /// to run the fast ~280-320 ms critically-damped First Breath reveal (`wake: 0.0 -> 1.0`,
    /// zero overshoot). Safe to call idempotently or when already revealed.
    pub fn begin_cold_boot_reveal(&mut self) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            self.cold_boot_reveal_armed = false;
            self.springs.wake.snap(1.0);
            self.sync_frame_immediate();
            return;
        }
        self.cold_boot_reveal_armed = false;
        self.awake = true;
        self.springs.wake.k = WAKE_REVEAL_K;
        self.springs.wake.d = WAKE_REVEAL_D;
        self.springs.wake.target = 1.0;
        self.sync_frame_immediate();
    }

    pub fn is_cold_boot_reveal_armed(&self) -> bool {
        self.cold_boot_reveal_armed
    }

    /// Returns the currently latched Volume HUD stream while the slider is visible
    /// (`vol_phase != VolHudPhase::Hidden`), or `None` when hidden or opened purely by a
    /// Music-mute press from hidden. Used by daemon button/amp routing to maintain one continuous
    /// volume stream lock across prompt end and Music-only Mute toggles until slider dismissal.
    #[inline]
    pub fn latched_vol_stream(&self) -> Option<AudioStream> {
        if self.vol_phase == VolHudPhase::Hidden {
            None
        } else {
            self.latched_vol_stream
        }
    }

    pub fn paired_devices(&self) -> &[PairedDeviceUi] {
        &self.paired_devices
    }

    /// Update the real paired phone list from BlueZ / `greenlight-persist` (#28).
    /// Rebuilds the dynamic `Settings -> Phones` paired rows in place with zero render-loop allocations.
    pub fn set_paired_devices(&mut self, devices: &[PairedDeviceUi]) {
        self.paired_devices.clear();
        for d in devices.iter().take(MAX_PAIRED_DEVICES_UI) {
            self.paired_devices.push(*d);
        }
        if let Some(p_idx) = self.primary_display_device_index() {
            if !self.carplay_live || self.paired_devices[p_idx].connected {
                self.carplay_device_name = self.paired_devices[p_idx].name;
            }
        } else if !self.carplay_live {
            self.carplay_device_name.clear();
        }
        let max_dev_idx = self.paired_devices.len();
        if self.dev_idx > max_dev_idx {
            self.dev_idx = max_dev_idx;
            self.springs.dev_pos_s.target = self.dev_idx as f32;
        }
        if self.standby_row_idx > max_dev_idx {
            self.standby_row_idx = max_dev_idx;
        }
        let mut expanded_reordered_idx = None;
        if let Some(exp_idx) = self.expanded_phone_idx {
            let still_matches = self
                .paired_devices
                .get(exp_idx)
                .is_some_and(|d| d.name == self.expanded_phone_name);
            if !still_matches {
                if let Some(new_idx) = self
                    .paired_devices
                    .iter()
                    .position(|d| d.name == self.expanded_phone_name)
                {
                    self.expanded_phone_idx = Some(new_idx);
                    expanded_reordered_idx = Some(new_idx);
                } else {
                    self.collapse_expanded_phone(false);
                }
            }
        }
        self.rebuild_carplay_settings_rows();
        if let Some(new_idx) = expanded_reordered_idx
            && self
                .settings_cats()
                .get(self.set_cat_idx)
                .is_some_and(|c| c.id == SettingCategoryId::CarPlay)
        {
            self.set_row_idx = CARPLAY_PAIRED_START + new_idx;
            self.sync_settings_scroll(false);
        }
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

    /// Display a calm bottom status notice for an explicit duration in seconds (#55: 3.0 s Park guard).
    pub fn set_status_notice_for(&mut self, msg: &str, secs: f32) {
        if msg.is_empty() || secs <= 0.0 {
            self.status_notice.clear();
            self.status_notice_timer = 0.0;
        } else {
            self.status_notice.set_trunc(msg);
            self.status_notice_timer = secs;
        }
        self.sync_frame_immediate();
    }

    /// Read-only view of the active Zero-SD dual-boot, uninstall & USB Key lifecycle state (#55).
    pub fn system_lifecycle(&self) -> SystemLifecycleUiState {
        self.lifecycle
    }

    /// Active safety interlock block reason for `op`, or `None` if safely permitted (#54, #55).
    pub fn effective_interlock_block(&self, op: LifecycleOpKind) -> Option<InterlockBlockReason> {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return Some(InterlockBlockReason::ReverseEngaged);
        }
        if let Some(reason) = self.lifecycle.interlock_block {
            let applies = match reason {
                // BackupUnverified blocks Uninstall unconditionally and RebootToStock on Direct-IBC
                // (never blocks USB Update recovery!).
                InterlockBlockReason::BackupUnverified => {
                    op == LifecycleOpKind::Uninstall
                        || (op == LifecycleOpKind::RebootToStock
                            && self.lifecycle.direct_ibc_installed)
                }
                // LowBattery blocks flash-writing ops (Uninstall / USB Update); one-shot reboot allowed.
                InterlockBlockReason::LowBattery => op != LifecycleOpKind::RebootToStock,
                _ => true,
            };
            if applies {
                return Some(reason);
            }
        }
        if self.lifecycle.is_moving_or_unparked() {
            return Some(if self.lifecycle.speed_kph_x10 > 0 {
                InterlockBlockReason::VehicleMoving
            } else {
                InterlockBlockReason::NotParked
            });
        }
        None
    }

    /// Returns the right-aligned disabled badge (`"Park Required"`, `"Low Battery"`, `"Backup Missing"`,
    /// `"Ignition Required"`, `"Busy"`) for safety-gated `Settings -> System` action rows when blocked (#55).
    pub fn setting_row_disabled_badge(&self, id: SettingRowId) -> Option<&'static str> {
        match id {
            SettingRowId::SystemRebootStock => self
                .effective_interlock_block(LifecycleOpKind::RebootToStock)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::SystemUninstall => self
                .effective_interlock_block(LifecycleOpKind::Uninstall)
                .map(InterlockBlockReason::row_badge),
            SettingRowId::SystemUsbKey => self
                .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                .map(InterlockBlockReason::row_badge),
            _ => None,
        }
    }

    /// Dismiss the sticky first-boot removable-USB notice explicitly (also auto-clears at 0 ms on USB unplug, #55).
    pub fn dismiss_first_boot_notice(&mut self) {
        if self.lifecycle.first_boot_usb_notice {
            self.lifecycle.first_boot_usb_notice = false;
            self.push_action(KodoAction::DismissFirstBootNotice);
            self.sync_frame_immediate();
        }
    }

    /// Update Zero-SD storage mode, optional SD card presence, first-boot removable-USB notice,
    /// vehicle safety interlocks, verified Ed25519 USB Key, and Step-3 lifecycle op state (#54, #55).
    pub fn set_system_lifecycle(&mut self, next: SystemLifecycleUiState) {
        let prev = self.lifecycle;
        let usb_now_present = next.usb_key.is_some();
        let usb_freshly_inserted = usb_now_present && !self.last_usb_key_present;
        if !usb_now_present {
            self.usb_prompt_dismissed = false;
        }
        self.last_usb_key_present = usb_now_present;
        self.lifecycle = next;

        // Keep Settings -> System -> Storage row synced honestly with live storage mode.
        let storage_changed = self.system_storage_text.as_str() != next.storage_mode.label();
        self.system_storage_text.set_trunc(next.storage_mode.label());
        if prev.direct_ibc_installed != next.direct_ibc_installed
            || prev.usb_key != next.usb_key
            || prev.storage_mode != next.storage_mode
            || storage_changed
        {
            self.rebuild_system_settings_rows_preserving_focus();
        }

        // Auto-dismiss passive USB Key prompt / USB Update confirm at 0 ms on unplug or motion!
        if !usb_now_present
            && matches!(
                self.confirm,
                Some(ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbUpdateConfirm { .. })
            )
        {
            self.confirm = None;
        }

        // If vehicle starts moving or an interlock trips mid-confirm or mid-hold -> 0 ms abort!
        if next.is_moving_or_unparked() || next.interlock_block.is_some() {
            if let Some(ConfirmKind::UsbKeyPrompt { kind: usb_kind, .. }) = self.confirm
                && (next.is_moving_or_unparked()
                    || (usb_kind == UsbKeyKind::Update
                        && self
                            .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                            .is_some()))
            {
                self.confirm = None;
            }
            if matches!(
                self.confirm,
                Some(ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold)
            ) && let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall)
            {
                self.abort_uninstall_hold(true);
                self.confirm = None;
                if self.screen != Screen::Reverse {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::Uninstall), 3.0);
                }
            } else if matches!(self.confirm, Some(ConfirmKind::UsbUpdateConfirm { .. }))
                && let Some(reason) = self.effective_interlock_block(LifecycleOpKind::UsbUpdate)
            {
                self.confirm = None;
                if self.screen != Screen::Reverse {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::UsbUpdate), 3.0);
                }
            } else if self.confirm == Some(ConfirmKind::RebootToStock)
                && let Some(reason) = self.effective_interlock_block(LifecycleOpKind::RebootToStock)
            {
                self.confirm = None;
                if self.screen != Screen::Reverse {
                    self.set_status_notice_for(
                        reason.notice_text(LifecycleOpKind::RebootToStock),
                        3.0,
                    );
                }
            }
        }

        // Hide uninstall confirm if boot mode flips to SD-only.
        if !next.direct_ibc_installed
            && matches!(
                self.confirm,
                Some(ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold)
            )
        {
            self.abort_uninstall_hold(true);
            self.confirm = None;
        }

        // Step-3 pure-obsidian op screen takes priority over non-SSP confirm overlays.
        if !matches!(next.op_state, LifecycleOpState::Idle) {
            self.abort_uninstall_hold(true);
            if !matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.confirm = None;
            }
        }

        // Calm zero-driving-hijack passive USB Key auto-prompt (ONLY when freshly inserted after boot,
        // NOT during first-boot removable-USB notice, strictly parked, NOT in Reverse/CarPlay, on Home/Settings!).
        if usb_freshly_inserted
            && !self.usb_prompt_dismissed
            && !next.first_boot_usb_notice
            && !next.is_moving_or_unparked()
            && !self.hw_reverse_engaged
            && matches!(self.screen, Screen::Home | Screen::Settings)
            && self.awake
            && self.confirm.is_none()
            && matches!(next.op_state, LifecycleOpState::Idle)
            && let Some(usb) = next.usb_key
            && usb.inserted_after_boot
            && (usb.kind == UsbKeyKind::Reinstall
                || self
                    .effective_interlock_block(LifecycleOpKind::UsbUpdate)
                    .is_none())
        {
            self.open_confirm(ConfirmKind::UsbKeyPrompt {
                kind: usb.kind,
                version: usb.version,
            });
            return;
        }

        self.sync_frame_immediate();
    }

    pub(crate) fn abort_uninstall_hold(&mut self, snap_zero: bool) {
        self.uninstall_hold_source = None;
        if snap_zero {
            self.uninstall_hold_elapsed_s = 0.0;
        }
    }

    pub(crate) fn is_lifecycle_op_blocking_input(&self) -> bool {
        !matches!(self.lifecycle.op_state, LifecycleOpState::Idle)
    }

    pub(crate) fn try_dismiss_lifecycle_failure(&mut self) -> bool {
        if matches!(self.lifecycle.op_state, LifecycleOpState::Failed { .. }) {
            self.lifecycle.op_state = LifecycleOpState::Idle;
            self.push_action(KodoAction::DismissLifecycleFailure);
            self.sync_frame_immediate();
            true
        } else {
            false
        }
    }

    /// Open the Reusable Zero-Box Focus Confirmation Overlay (0 ms preempted by hardware Reverse!).
    pub fn open_confirm(&mut self, kind: ConfirmKind) {
        if self.hw_reverse_engaged && !matches!(kind, ConfirmKind::SspPasskey { .. }) {
            return;
        }
        self.abort_uninstall_hold(true);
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
        self.abort_uninstall_hold(true);
        if let Some(kind) = self.confirm.take() {
            match kind {
                ConfirmKind::SspPasskey { .. } => {
                    self.push_action(KodoAction::RespondSspConfirm { accepted: false });
                }
                ConfirmKind::UsbKeyPrompt { .. } => {
                    self.usb_prompt_dismissed = true;
                }
                _ => {}
            }
        }
        self.sync_frame_immediate();
    }

    pub(crate) fn start_uninstall_hold(&mut self, source: UninstallHoldSource) {
        if self.confirm != Some(ConfirmKind::UninstallHold) || self.screen == Screen::Reverse {
            return;
        }
        if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall) {
            self.abort_uninstall_hold(true);
            self.confirm = None;
            self.set_status_notice_for(reason.notice_text(LifecycleOpKind::Uninstall), 3.0);
            return;
        }
        self.confirm_focus_right = true;
        self.uninstall_hold_source = Some(source);
        self.sync_frame_immediate();
    }

    fn confirm_focused_overlay(&mut self) {
        let Some(kind) = self.confirm else {
            return;
        };
        // Step 2 Hold-to-Uninstall NEVER fires on a single push/tap; right focus begins Commander hold!
        if kind == ConfirmKind::UninstallHold {
            if !self.confirm_focus_right {
                self.cancel_confirm();
            } else {
                self.start_uninstall_hold(UninstallHoldSource::Commander);
            }
            return;
        }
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
                    if let Some(reason) =
                        self.effective_interlock_block(LifecycleOpKind::RebootToStock)
                    {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::RebootToStock),
                            3.0,
                        );
                    } else {
                        // Track 3 drives Step-3 `InProgress { RebootToStock }` authoritatively when
                        // executing `kexec-stock`, keeping bench/sim (no CMUBOOT) non-wedged.
                        self.push_action(KodoAction::RequestRebootToStock);
                    }
                }
            }
            ConfirmKind::ClearPairings => {
                if accepted {
                    self.push_action(KodoAction::RequestClearPairings);
                }
            }
            ConfirmKind::UninstallStep1 => {
                if accepted {
                    if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall)
                    {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::Uninstall),
                            3.0,
                        );
                    } else {
                        self.open_confirm(ConfirmKind::UninstallHold);
                        return;
                    }
                }
            }
            ConfirmKind::UninstallHold => {}
            ConfirmKind::UsbKeyPrompt { kind: usb_kind, .. } => {
                self.usb_prompt_dismissed = true;
                if accepted {
                    match usb_kind {
                        UsbKeyKind::Update => {
                            if let Some(reason) =
                                self.effective_interlock_block(LifecycleOpKind::UsbUpdate)
                            {
                                self.set_status_notice_for(
                                    reason.notice_text(LifecycleOpKind::UsbUpdate),
                                    3.0,
                                );
                            } else {
                                self.lifecycle.op_state = LifecycleOpState::InProgress {
                                    op: LifecycleOpKind::UsbUpdate,
                                    progress_pct: None,
                                };
                                self.push_action(KodoAction::RequestUsbUpdate);
                            }
                        }
                        UsbKeyKind::Reinstall => {
                            if let Some(sys_idx) = self.category_index(SettingCategoryId::System) {
                                self.set_cat_idx = sys_idx;
                                self.set_row_idx = 0;
                                self.set_scroll_idx = 0;
                                self.set_zone = SettingsZone::Pane;
                                self.disarm_boot_auto_launch();
                                self.go_screen(Screen::Settings);
                                self.sync_settings_scroll(true);
                            }
                        }
                    }
                }
            }
            ConfirmKind::UsbUpdateConfirm { .. } => {
                if accepted {
                    if let Some(reason) =
                        self.effective_interlock_block(LifecycleOpKind::UsbUpdate)
                    {
                        self.set_status_notice_for(
                            reason.notice_text(LifecycleOpKind::UsbUpdate),
                            3.0,
                        );
                    } else {
                        self.lifecycle.op_state = LifecycleOpState::InProgress {
                            op: LifecycleOpKind::UsbUpdate,
                            progress_pct: None,
                        };
                        self.push_action(KodoAction::RequestUsbUpdate);
                    }
                }
            }
        }
        self.sync_frame_immediate();
    }

    /// Processes a single hardware Commander, Touch, or Car HAL input with zero heap allocations.
    pub fn handle_input(&mut self, input: KodoInput, now_s: f64) {
        // Never swallow early driver interaction or First-IDR CarPlay attach while Frame-0 cold
        // reveal is armed: begin the ~300 ms First Breath reveal immediately (#43).
        if self.cold_boot_reveal_armed
            && matches!(
                input,
                KodoInput::CommanderRotate(_)
                    | KodoInput::KeyPress(_)
                    | KodoInput::VolumeDelta(_)
                    | KodoInput::Touch { .. }
                    | KodoInput::GoScreen(_)
                    | KodoInput::SspConfirmRequest { .. }
                    | KodoInput::CarPlayConnected(true)
            )
        {
            self.begin_cold_boot_reveal();
        }
        match input {
            KodoInput::CommanderRotate(delta) => self.cmd_rotate(delta as i32),
            KodoInput::KeyPress(key) => self.handle_key(key),
            KodoInput::KeyRelease(key) => {
                if key == HardKey::CommanderPush
                    && self.uninstall_hold_source == Some(UninstallHoldSource::Commander)
                {
                    self.abort_uninstall_hold(false);
                }
            }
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
                self.set_reverse_camera_signal(live, false);
            }
            KodoInput::ReverseCameraSignal { locked, warming_up } => {
                self.set_reverse_camera_signal(locked, warming_up);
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
                        self.disarm_boot_auto_launch();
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
                // Trust authoritative hardware/daemon volume sync (`0..=40`) without imposing a
                // synthetic min-4 floor: local `AudioDspRouter` already enforces floor 4 for
                // internal prompts, while external Bose/TAU amps genuinely report low steps `0..6`.
                let clamped = level.min(40);
                let prev_music_vol = self.vol_music;
                let prev_music_muted = self.music_muted;
                let prev_hud_stream = self.current_vol_hud_stream();
                let prev_level = if stream == AudioStream::Music
                    && self.music_muted
                    && self.vol_music == 0
                {
                    self.vol_remembered_music
                } else {
                    self.stream_volume(stream)
                };
                let prev_muted =
                    stream == AudioStream::Music && (self.music_muted || self.vol_music == 0);
                let was_hidden = self.vol_phase == VolHudPhase::Hidden;
                let is_music_mute_toggle =
                    stream == AudioStream::Music && muted != prev_music_muted;
                let is_music_mute_only = is_music_mute_toggle
                    && (muted
                        || clamped == prev_music_vol
                        || clamped == self.vol_remembered_music);
                match stream {
                    AudioStream::Music => {
                        self.vol_music = clamped;
                        self.music_muted = muted;
                        if clamped > 0 || !muted {
                            self.vol_remembered_music = clamped;
                        }
                    }
                    AudioStream::Nav => self.vol_nav = clamped,
                    AudioStream::Phone => self.vol_phone = clamped,
                }
                let target_norm = self.current_vol_remembered_norm(stream);
                let now_muted =
                    stream == AudioStream::Music && (self.music_muted || self.vol_music == 0);
                if show_overlay {
                    let locked_stream = if !was_hidden {
                        self.latched_vol_stream
                    } else {
                        None
                    };
                    if let Some(locked) = locked_stream
                        && locked != stream
                    {
                        // Drive #10 continuous slider latch: while the Volume HUD is open and
                        // latched on `Nav`/`Phone` (or any stream), NEVER switch `vol_hud_stream`
                        // or `latched_vol_stream` to a different stream! If this is a Music-only
                        // Mute toggle (`0x01aa` / `SwcMute`), we already updated `self.music_muted`
                        // above (rendered as a subtle muted-speaker badge under the Nav/Phone icon)
                        // and reset the hold timer so the continuous Nav/Phone lock holds cleanly!
                        if is_music_mute_toggle {
                            self.wake_vol_hud(0, false);
                        }
                    } else {
                        let stream_changed = !was_hidden && prev_hud_stream != stream;
                        self.vol_hud_stream = Some(stream);
                        if !is_music_mute_only {
                            self.latched_vol_stream = Some(stream);
                        }
                        self.vol_hud_display = Some(VolHudDisplaySnapshot {
                            level: if now_muted { 0 } else { clamped },
                            remembered_norm: target_norm,
                            muted: now_muted,
                        });
                        if was_hidden || stream_changed {
                            // Ignite right at the live angle (ZERO fake 0 -> N sweep!).
                            let start_norm = if stream_changed
                                || is_music_mute_only
                                || (clamped as i32 - prev_level as i32).abs() > 3
                            {
                                target_norm
                            } else {
                                (prev_level.min(40) as f32) / 40.0
                            };
                            self.springs.vol_norm.snap(start_norm);
                            self.springs.vol_mute_s.snap(if prev_muted { 1.0 } else { 0.0 });
                        }
                        let dir = if now_muted != prev_muted {
                            if now_muted { -1 } else { 1 }
                        } else if clamped >= prev_level {
                            1
                        } else {
                            -1
                        };
                        self.springs.vol_norm.target = target_norm;
                        self.springs.vol_mute_s.target = if now_muted { 1.0 } else { 0.0 };
                        self.wake_vol_hud(dir, now_muted);
                    }
                } else if was_hidden {
                    // Silent sync while Hidden (e.g. boot settle / idle stream switch): snap
                    // springs cleanly to the updated background cache with ZERO popup!
                    // When `!was_hidden`, the silent sync updated ONLY the hidden per-stream
                    // cache above and leaves the open/retracting slider 100% untouched.
                    let cur_stream = self.current_vol_hud_stream();
                    if cur_stream == stream {
                        self.springs.vol_norm.snap(target_norm);
                        self.springs.vol_mute_s.snap(if now_muted { 1.0 } else { 0.0 });
                    }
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
            KodoInput::SystemLifecycleUpdated(state) => {
                self.set_system_lifecycle(state);
            }
            KodoInput::CarPlayVideoReady(ready) => {
                let prev = self.carplay_video_ready;
                self.carplay_video_ready = ready;
                if ready && !prev {
                    if self.screen == Screen::CarPlay
                        && self.reverse_exit_phase == ReverseExitPhase::Idle
                    {
                        self.cp_unblur_elapsed_s = 0.0;
                    } else if self.reverse_exit_phase == ReverseExitPhase::HoldingCarPlay {
                        self.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
                        self.reverse_exit_elapsed_s = 0.0;
                    }
                } else if !ready && self.screen == Screen::CarPlay {
                    // Keep blur ready if video drops before unblur completes.
                    if self.cp_unblur_elapsed_s < CARPLAY_UNBLUR_SECS {
                        self.cp_unblur_elapsed_s = 0.0;
                    }
                }
            }
            KodoInput::RightEdgeLuma(luma) => {
                self.right_edge_luma = luma;
                self.update_vol_pearl_target();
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

        // Drive #8: Clean-slate 60.0 FPS single-pass Reverse & Home<->CarPlay transitions!
        // 1. Reverse Entry: stay 100% crisp during <=1.5 s ADV7182 warmup; on locked=true run
        //    200 ms easeOutCubic single-pass optical crossfade from blurred outgoing -> live Reverse.
        // 2. Reverse Exit: 160 ms easeOutCubic blur Reverse -> serene hold until CarPlay DMABUF
        //    binds -> 240 ms easeOutQuart un-blur to crisp CarPlay (or 220 ms dissolve to native).
        if self.screen == Screen::Reverse {
            self.reverse_exit_phase = ReverseExitPhase::Idle;
            self.reverse_exit_elapsed_s = 0.0;
            if self.camera_signal_live {
                self.reverse_fade_elapsed_s =
                    (self.reverse_fade_elapsed_s + dt).min(REVERSE_ENTRY_TRANSITION_SECS);
            } else if self.camera_warming_up {
                self.reverse_warmup_elapsed_s =
                    (self.reverse_warmup_elapsed_s + dt).min(REVERSE_WARMUP_TIMEOUT_SECS + 1.0);
            }
        } else {
            self.reverse_warmup_elapsed_s = 0.0;
            self.reverse_fade_elapsed_s = 0.0;
            match self.reverse_exit_phase {
                ReverseExitPhase::Idle => {
                    self.springs.rev_w.snap(0.0);
                }
                ReverseExitPhase::Blurring => {
                    self.reverse_exit_elapsed_s =
                        (self.reverse_exit_elapsed_s + dt).min(REVERSE_EXIT_BLUR_SECS);
                    self.springs.rev_w.snap(1.0);
                    if self.reverse_exit_elapsed_s >= REVERSE_EXIT_BLUR_SECS {
                        self.reverse_exit_elapsed_s = 0.0;
                        if self.screen == Screen::CarPlay {
                            if self.carplay_video_ready {
                                self.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
                                self.springs.rev_w.snap(0.0);
                            } else {
                                self.reverse_exit_phase = ReverseExitPhase::HoldingCarPlay;
                                self.springs.rev_w.snap(1.0);
                            }
                        } else {
                            self.reverse_exit_phase = ReverseExitPhase::DissolvingToNative;
                            self.springs.rev_w.snap(0.0);
                        }
                    }
                }
                ReverseExitPhase::HoldingCarPlay => {
                    self.reverse_exit_elapsed_s =
                        (self.reverse_exit_elapsed_s + dt).min(REVERSE_EXIT_HOLD_TIMEOUT_SECS + 1.0);
                    if self.screen != Screen::CarPlay {
                        self.reverse_exit_phase = ReverseExitPhase::DissolvingToNative;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    } else if self.carplay_video_ready {
                        self.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    } else if !self.carplay_live
                        || self.reverse_exit_elapsed_s >= REVERSE_EXIT_HOLD_TIMEOUT_SECS
                    {
                        self.screen = Screen::Home;
                        self.home_idx = HOME_STOP_CARPLAY;
                        self.reverse_exit_phase = ReverseExitPhase::DissolvingToNative;
                        self.reverse_exit_elapsed_s = 0.0;
                        self.springs.rev_w.snap(0.0);
                    } else {
                        self.springs.rev_w.snap(1.0);
                    }
                }
                ReverseExitPhase::UnblurringCarPlay => {
                    self.springs.rev_w.snap(0.0);
                    if self.screen != Screen::CarPlay {
                        self.reverse_exit_phase = ReverseExitPhase::Idle;
                        self.reverse_exit_elapsed_s = 0.0;
                    } else {
                        self.reverse_exit_elapsed_s = (self.reverse_exit_elapsed_s + dt)
                            .min(REVERSE_EXIT_CARPLAY_UNBLUR_SECS);
                        if self.reverse_exit_elapsed_s >= REVERSE_EXIT_CARPLAY_UNBLUR_SECS {
                            self.reverse_exit_phase = ReverseExitPhase::Idle;
                            self.reverse_exit_elapsed_s = 0.0;
                            self.cp_unblur_elapsed_s = CARPLAY_UNBLUR_SECS;
                            self.springs.cp_w.snap(1.0);
                        }
                    }
                }
                ReverseExitPhase::DissolvingToNative => {
                    self.springs.rev_w.snap(0.0);
                    self.reverse_exit_elapsed_s = (self.reverse_exit_elapsed_s + dt)
                        .min(REVERSE_EXIT_NATIVE_DISSOLVE_SECS);
                    if self.reverse_exit_elapsed_s >= REVERSE_EXIT_NATIVE_DISSOLVE_SECS {
                        self.reverse_exit_phase = ReverseExitPhase::Idle;
                        self.reverse_exit_elapsed_s = 0.0;
                    }
                }
            }
        }

        // Home -> CarPlay choreography: 180 ms easeOutCubic Home exhale (-2% Z-recede) +
        // serene 1.18x blurred hold until CarPlayVideoReady(true), then 240 ms easeOutQuart un-blur!
        if self.screen == Screen::CarPlay && self.reverse_exit_phase == ReverseExitPhase::Idle {
            if self.home_carplay_exhale_active {
                self.home_carplay_exhale_elapsed_s =
                    (self.home_carplay_exhale_elapsed_s + dt).min(HOME_TO_CARPLAY_EXHALE_SECS);
            }
            if self.carplay_video_ready {
                self.cp_unblur_elapsed_s = (self.cp_unblur_elapsed_s + dt).min(CARPLAY_UNBLUR_SECS);
            } else {
                self.cp_unblur_elapsed_s = 0.0;
            }
        } else if self.screen != Screen::Reverse {
            self.home_carplay_exhale_active = false;
            self.home_carplay_exhale_elapsed_s = 0.0;
            self.cp_unblur_elapsed_s = 0.0;
        }

        // 2.0 s continuous Hold-to-Uninstall timer & ~180 ms early-release decay (#55)
        if self.confirm == Some(ConfirmKind::UninstallHold) && self.uninstall_hold_source.is_some()
        {
            if self.screen == Screen::Reverse || self.hw_reverse_engaged {
                self.abort_uninstall_hold(true);
            } else if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::Uninstall)
            {
                self.abort_uninstall_hold(true);
                self.confirm = None;
                self.set_status_notice_for(reason.notice_text(LifecycleOpKind::Uninstall), 3.0);
            } else {
                self.uninstall_hold_elapsed_s =
                    (self.uninstall_hold_elapsed_s + dt).min(UNINSTALL_HOLD_SECS);
                if self.uninstall_hold_elapsed_s >= UNINSTALL_HOLD_SECS {
                    self.uninstall_hold_source = None;
                    self.uninstall_hold_elapsed_s = 0.0;
                    self.confirm = None;
                    self.lifecycle.op_state = LifecycleOpState::InProgress {
                        op: LifecycleOpKind::Uninstall,
                        progress_pct: None,
                    };
                    self.push_action(KodoAction::RequestUninstall);
                }
            }
        } else if self.uninstall_hold_elapsed_s > 0.0 {
            if self.confirm == Some(ConfirmKind::UninstallHold) && self.screen != Screen::Reverse {
                let decay_rate = UNINSTALL_HOLD_SECS / UNINSTALL_HOLD_DECAY_SECS;
                self.uninstall_hold_elapsed_s =
                    (self.uninstall_hold_elapsed_s - dt * decay_rate).max(0.0);
            } else {
                self.uninstall_hold_elapsed_s = 0.0;
            }
        }

        self.springs.wake.target = if self.cold_boot_reveal_armed {
            0.0
        } else if self.awake {
            1.0
        } else {
            0.0
        };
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

        // Spatial Device Horizon, In-Place Pairing, Settings inline expansion & Confirmation springs
        // (strictly 0.0 during FMVSS 111 Reverse!)
        self.springs.dive_s.target =
            if !is_rev && base_screen == Screen::Home && self.device_horizon_open {
                1.0
            } else {
                0.0
            };
        self.springs.dev_pos_s.target = self.dev_idx.min(self.paired_devices.len()) as f32;
        self.springs.pairing_morph_s.target =
            if !is_rev && base_screen == Screen::Home && self.pairing_horizon_open {
                1.0
            } else {
                0.0
            };
        self.springs.phone_expand_s.target =
            if !is_rev && base_screen == Screen::Settings && self.expanded_phone_idx.is_some() {
                1.0
            } else {
                0.0
            };
        self.springs.phone_inline_action_s.target = (self.phone_inline_action.min(1)) as f32;
        self.springs.confirm_w.target = if !is_rev && self.confirm.is_some() {
            1.0
        } else {
            0.0
        };
        self.springs.confirm_focus_x.target = if self.confirm_focus_right { 540.0 } else { 260.0 };

        // Safety Rule (FMVSS 111): Reverse suppresses all modals/inline actions at 0 ms; `rev_w` is driven
        // cleanly by Reverse entry/exit state (0.0 during crisp WarmingUpPassthrough, 1.0 when locked/blurring).
        if is_rev {
            self.springs.phone_expand_s.snap(0.0);
            self.springs.confirm_w.snap(0.0);
            let rev_active_visual = self.camera_signal_live
                || !(self.camera_warming_up
                    && self.reverse_warmup_elapsed_s <= REVERSE_WARMUP_TIMEOUT_SECS);
            self.springs.rev_w.snap(if rev_active_visual { 1.0 } else { 0.0 });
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

        // Drive #8 Concept #7 Sculpted Right Crescent Volume HUD choreography:
        // 280 ms Kodo Crescent Ignition -> 1.8 s / 2.0 s Hold -> 320 ms Kodo Eclipse Retract.
        let vol_dragging = self.drag.is_some_and(|d| d.mode == touch::DragMode::Vol);
        if !self.awake && self.vol_phase != VolHudPhase::Hidden {
            if self.vol_phase != VolHudPhase::Exiting {
                let cur_vis = self.effective_vol_alpha();
                self.vol_phase = VolHudPhase::Exiting;
                self.vol_anim_t = (1.0 - cur_vis).clamp(0.0, 1.0);
            }
            self.vol_timer = 0.0;
        }
        match self.vol_phase {
            VolHudPhase::Hidden => {
                self.vol_anim_t = 0.0;
                self.latched_vol_stream = None;
                self.vol_hud_stream = None;
                self.vol_hud_display = None;
            }
            VolHudPhase::Entering => {
                self.vol_anim_t = (self.vol_anim_t + dt / VOL_ENTER_SECS).min(1.0);
                if self.vol_anim_t >= 1.0 {
                    self.vol_phase = VolHudPhase::Shown;
                    self.vol_anim_t = 1.0;
                }
            }
            VolHudPhase::Shown => {
                self.vol_anim_t = 1.0;
                if !vol_dragging {
                    self.vol_timer = (self.vol_timer - dt).max(0.0);
                    if self.vol_timer <= 0.0 {
                        self.vol_phase = VolHudPhase::Exiting;
                        self.vol_anim_t = 0.0;
                    }
                }
            }
            VolHudPhase::Exiting => {
                self.vol_anim_t = (self.vol_anim_t + dt / VOL_EXIT_SECS).min(1.0);
                if self.vol_anim_t >= 1.0 {
                    self.vol_phase = VolHudPhase::Hidden;
                    self.vol_anim_t = 0.0;
                    self.latched_vol_stream = None;
                    self.vol_hud_stream = None;
                    self.vol_hud_display = None;
                    // Once fully hidden, snap springs cleanly to the live background cache.
                    let idle_stream = self.current_vol_hud_stream();
                    let idle_norm = self.current_vol_remembered_norm(idle_stream);
                    let idle_muted = idle_stream == AudioStream::Music
                        && (self.music_muted || self.vol_music == 0);
                    self.springs.vol_norm.snap(idle_norm);
                    self.springs.vol_mute_s.snap(if idle_muted { 1.0 } else { 0.0 });
                }
            }
        }

        let cur_vol_stream = self.current_vol_hud_stream();
        let is_cur_muted = self.current_vol_hud_muted(cur_vol_stream);
        let remembered_norm = self.current_vol_hud_remembered_norm(cur_vol_stream);
        let v_cols = get_vol_stream_colors(cur_vol_stream);
        let eff_vol_alpha = self.effective_vol_alpha();

        self.springs.vol_alpha.snap(eff_vol_alpha);
        self.springs.vol_norm.target = remembered_norm;
        self.springs.vol_mute_s.target = if is_cur_muted { 1.0 } else { 0.0 };
        self.springs.vol_energy.target = (self.springs.vol_energy.target - dt * 2.5).max(0.0);
        self.springs.vol_wave_pulse.target *= (-dt * 4.8).exp();
        self.springs.vol_label_w.target = 0.0;
        self.springs.vol_cr.target = v_cols[0];
        self.springs.vol_cg.target = v_cols[1];
        self.springs.vol_cb.target = v_cols[2];
        self.vol_impulse = (self.vol_impulse - dt * 3.0).max(0.0);
        self.update_vol_pearl_target();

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

        // Issue #58: Deterministic 220 ms cubic ease-in-out ACC-OFF Horizon Exhale (`1.0 -> 0.0`)
        // fitting cleanly inside Mazda's `<= 250 ms` storage quiesce window.
        if !self.awake && !self.cold_boot_reveal_armed {
            self.acc_off_exhale_elapsed_s =
                (self.acc_off_exhale_elapsed_s + dt).min(ACC_OFF_EXHALE_SECS);
            let w = acc_off_exhale_wake(
                self.acc_off_exhale_elapsed_s,
                self.acc_off_exhale_start_wake,
            );
            self.springs.wake.snap(w);
        }

        // Guarantee 0ms Reverse modal/inline suppression & 1:1 Home finger-drag backdrops stay exact
        if is_rev {
            self.springs.phone_expand_s.snap(0.0);
            self.springs.confirm_w.snap(0.0);
        }
        if self.home_dragging && base_screen == Screen::Home && !is_rev {
            self.sync_home_drag_backdrops();
        }

        // Compute 3D projective poses (subtle -3% Z-recede on ACC-OFF exhale; -2% on Home->CarPlay exhale)
        let exhale_recede = if !self.awake && !self.cold_boot_reveal_armed {
            let wt = ((self.springs.wake.v - 0.48) / 0.50).clamp(0.0, 1.0);
            1.0 - wt
        } else if self.screen == Screen::CarPlay && self.home_carplay_exhale_active {
            let e = ease_out_cubic(self.home_carplay_exhale_elapsed_s, HOME_TO_CARPLAY_EXHALE_SECS);
            e * (2.0 / 3.0)
        } else {
            0.0
        };
        let poses = compute_3d_poses_with_recede(&self.springs, exhale_recede);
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

    /// Unified Concept #7 visibility scalar (`0.0` hidden, `easeOutCubic(t)` entering, `1.0` shown, `1-t` exiting).
    #[inline]
    pub(crate) fn effective_vol_alpha(&self) -> f32 {
        match self.vol_phase {
            VolHudPhase::Hidden => 0.0,
            VolHudPhase::Entering => ease_out_cubic_01(self.vol_anim_t),
            VolHudPhase::Shown => 1.0,
            VolHudPhase::Exiting => (1.0 - self.vol_anim_t).clamp(0.0, 1.0),
        }
    }

    /// Remembered non-muted volume fraction (`0.0..=1.0`) for `stream` (preserves pre-mute Music level
    /// so Concept #7 renders the muted crimson ghost arc and anchors Ignition/Retract at live level).
    #[inline]
    pub(crate) fn current_vol_hud_stream(&self) -> AudioStream {
        self.vol_hud_stream
            .or(self.latched_vol_stream)
            .unwrap_or(self.active_audio_stream)
    }

    #[inline]
    pub(crate) fn current_vol_remembered_norm(&self, stream: AudioStream) -> f32 {
        let level = if stream == AudioStream::Music && self.music_muted && self.vol_music == 0 {
            self.vol_remembered_music
        } else {
            self.stream_volume(stream)
        };
        (level.min(40) as f32) / 40.0
    }

    #[inline]
    pub(crate) fn current_vol_hud_level(&self, stream: AudioStream) -> u8 {
        if self.vol_phase != VolHudPhase::Hidden
            && let Some(disp) = self.vol_hud_display
        {
            return disp.level;
        }
        self.stream_volume(stream)
    }

    #[inline]
    pub(crate) fn current_vol_hud_remembered_norm(&self, stream: AudioStream) -> f32 {
        if self.vol_phase != VolHudPhase::Hidden
            && let Some(disp) = self.vol_hud_display
        {
            return disp.remembered_norm;
        }
        self.current_vol_remembered_norm(stream)
    }

    #[inline]
    pub(crate) fn current_vol_hud_muted(&self, stream: AudioStream) -> bool {
        if self.vol_phase != VolHudPhase::Hidden
            && let Some(disp) = self.vol_hud_display
        {
            return disp.muted;
        }
        stream == AudioStream::Music && (self.music_muted || self.vol_music == 0)
    }

    /// Trigger Concept #7 Kodo Crescent Ignition (280 ms) or seamless mid-retract reversal.
    pub(crate) fn wake_vol_hud(&mut self, dir: i32, muted: bool) {
        self.vol_timer = if muted {
            VOL_HOLD_MUTED_SECS
        } else {
            VOL_HOLD_ACTIVE_SECS
        };
        self.vol_impulse = 1.0;
        self.springs.vol_energy.target = 1.0;
        if dir != 0 {
            self.springs.vol_wave_pulse.target = if dir > 0 { 1.0 } else { -1.0 };
        }
        match self.vol_phase {
            VolHudPhase::Hidden => {
                self.vol_phase = VolHudPhase::Entering;
                self.vol_anim_t = 0.0;
            }
            VolHudPhase::Exiting => {
                self.vol_phase = VolHudPhase::Entering;
                self.vol_anim_t = (1.0 - self.vol_anim_t).clamp(0.0, 1.0);
            }
            VolHudPhase::Entering | VolHudPhase::Shown => {}
        }
    }

    /// Hysteretic Auto Daylight Pearl (`>=168`) <-> Night Smoked (`<=132`) target on video views;
    /// native dark Kodo views remain serene Night Smoked (`pearl_w -> 0.0`).
    pub(crate) fn update_vol_pearl_target(&mut self) {
        let on_video_screen = matches!(self.screen, Screen::CarPlay | Screen::Reverse);
        if !on_video_screen {
            self.vol_pearl_active = false;
        } else if let Some(y) = self.right_edge_luma {
            if y >= VOL_PEARL_ON_LUMA {
                self.vol_pearl_active = true;
            } else if y <= VOL_PEARL_OFF_LUMA {
                self.vol_pearl_active = false;
            }
        } else {
            self.vol_pearl_active = false;
        }
        let target = if self.vol_pearl_active { 1.0 } else { 0.0 };
        self.springs.vol_pearl_w.target = target;
        if self.vol_phase == VolHudPhase::Hidden {
            self.springs.vol_pearl_w.snap(target);
        }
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
        self.cold_boot_reveal_armed = false;
        let was_awake = self.awake;
        self.awake = awake;
        if !awake {
            self.springs.wake.k = WAKE_SLEEP_K;
            self.springs.wake.d = WAKE_SLEEP_D;
            if was_awake || self.acc_off_exhale_start_wake <= 0.0 {
                self.acc_off_exhale_elapsed_s = 0.0;
                self.acc_off_exhale_start_wake = self.springs.wake.v.clamp(0.0, 1.0);
            }
        } else {
            self.springs.wake.k = WAKE_REVEAL_K;
            self.springs.wake.d = WAKE_REVEAL_D;
            self.acc_off_exhale_elapsed_s = 0.0;
            self.acc_off_exhale_start_wake = 0.0;
        }
        self.springs.wake.target = if awake { 1.0 } else { 0.0 };
        if awake {
            self.pending_sleep_after_reverse = false;
            self.deep_sleep_requested = false;
        } else {
            self.abort_uninstall_hold(true);
            if matches!(self.confirm, Some(ConfirmKind::UsbKeyPrompt { .. })) {
                self.confirm = None;
            }
            self.drag = None;
            self.home_dragging = false;
            self.clear_map_drag_inertia();
        }
    }

    /// Index of the primary displayed phone on Home Stop 0: Connected -> Connecting -> First paired.
    pub fn primary_display_device_index(&self) -> Option<usize> {
        self.paired_devices
            .iter()
            .position(|d| d.connected)
            .or_else(|| self.paired_devices.iter().position(|d| d.connecting))
            .or_else(|| (!self.paired_devices.is_empty()).then_some(0))
    }

    /// Projection kind (`CarPlay` or `AndroidAuto`) of the primary displayed phone (default `CarPlay`).
    pub fn primary_projection_kind(&self) -> PhoneProjectionKind {
        self.primary_display_device_index()
            .and_then(|i| self.paired_devices.get(i))
            .map(|d| d.projection)
            .unwrap_or(PhoneProjectionKind::CarPlay)
    }

    /// True ONLY when 2+ phones are paired — `< 2` phones collapses the Down-Bump cue completely!
    pub fn can_down_bump_devices(&self) -> bool {
        self.paired_devices.len() >= 2
    }

    /// Permanently disarm the boot auto-launch latch for this drive (called on ANY user navigation
    /// or input off untouched Home Stop 0 so background auto-connect never hijacks the driver).
    pub fn disarm_boot_auto_launch(&mut self) {
        self.boot_auto_launch_armed = false;
    }

    /// Drop smoothly below Home Stop 0's Curved Horizon into the Spatial Device Horizon (`dive_s -> 1.0`).
    pub(crate) fn open_device_horizon(&mut self) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return;
        }
        self.disarm_boot_auto_launch();
        self.home_idx = HOME_STOP_CARPLAY;
        self.device_horizon_open = true;
        self.pairing_horizon_open = false;
        let idx = self.primary_display_device_index().unwrap_or(0);
        self.dev_idx = idx;
        self.springs.dev_pos_s.snap(idx as f32);
        self.springs.dive_s.target = 1.0;
        self.springs.pairing_morph_s.target = 0.0;
    }

    /// Lift cleanly back out of Spatial Device Horizon / In-Place Pairing to Home Stop 0.
    pub(crate) fn close_device_horizon(&mut self, snap: bool) {
        self.device_horizon_open = false;
        self.pairing_horizon_open = false;
        if snap {
            self.springs.dive_s.snap(0.0);
            self.springs.pairing_morph_s.snap(0.0);
        } else {
            self.springs.dive_s.target = 0.0;
            self.springs.pairing_morph_s.target = 0.0;
        }
    }

    /// Bloom the full-screen Bluetooth Pairing view right on the shared Curved Horizon (`y = 266`).
    /// Returns cleanly to `origin` (`Settings -> Phones`, Spatial Device Horizon, or `Home`) on Stop/Back.
    pub(crate) fn start_pairing_horizon(&mut self, origin: Screen, from_device_horizon: bool) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return;
        }
        self.disarm_boot_auto_launch();
        self.collapse_expanded_phone(true);
        let from_other_screen = self.screen != Screen::Home;
        if from_other_screen {
            self.go_screen(Screen::Home);
        }
        self.home_idx = HOME_STOP_CARPLAY;
        self.pairing_origin_screen = origin;
        self.pairing_origin_was_device_horizon = from_device_horizon;
        self.dev_idx = self.paired_devices.len();
        self.device_horizon_open = true;
        self.pairing_horizon_open = true;
        self.pairing_active = true;
        self.pairing_remaining_s = PAIRING_WINDOW_SECS;
        self.pairing_expired = false;
        if from_other_screen {
            self.springs.home_scroll.snap(0.0);
            self.springs.dev_pos_s.snap(self.dev_idx as f32);
            self.springs.dive_s.snap(1.0);
            self.springs.pairing_morph_s.snap(1.0);
        } else {
            self.springs.dev_pos_s.target = self.dev_idx as f32;
            self.springs.dive_s.target = 1.0;
            self.springs.pairing_morph_s.target = 1.0;
        }
        self.push_action(KodoAction::StartBtPairing);
    }

    /// Exit the bloomed Pairing Horizon cleanly back to `Settings -> Phones`, Spatial Device Horizon,
    /// or Home Stop 0, stopping 120 s Bluetooth discoverability immediately (WL1285Q coex #11).
    pub(crate) fn exit_pairing_horizon(&mut self) {
        self.stop_pairing_if_active();
        self.pairing_horizon_open = false;
        self.springs.pairing_morph_s.target = 0.0;
        if self.pairing_origin_screen == Screen::Settings {
            self.device_horizon_open = false;
            self.springs.dive_s.snap(0.0);
            self.springs.pairing_morph_s.snap(0.0);
            if let Some(cp_idx) = self.category_index(SettingCategoryId::CarPlay) {
                self.set_cat_idx = cp_idx;
                self.set_zone = SettingsZone::Pane;
                self.sync_settings_scroll(true);
            }
            self.go_screen(Screen::Settings);
        } else if self.pairing_origin_was_device_horizon && !self.paired_devices.is_empty() {
            self.device_horizon_open = true;
            self.dev_idx = self.dev_idx.min(self.paired_devices.len());
            self.springs.dive_s.target = 1.0;
        } else {
            self.device_horizon_open = false;
            self.springs.dive_s.target = 0.0;
        }
    }

    /// Initiate 1-step connection/switch to paired phone `idx` (daemon tears down any active other phone).
    pub(crate) fn initiate_connect_device(&mut self, idx: usize, explicit_launch: bool) {
        if let Some(dev) = self.paired_devices.get(idx)
            && !dev.connected
        {
            for d in &mut self.paired_devices {
                d.connecting = false;
            }
            self.paired_devices[idx].connecting = true;
            self.carplay_device_name = self.paired_devices[idx].name;
            self.standby_wait_elapsed_s = 0.0;
            self.explicit_launch_pending = explicit_launch;
            self.rebuild_carplay_settings_rows();
            self.push_action(KodoAction::ConnectPairedDevice(idx));
        }
    }

    /// Disconnect active session for paired phone `idx` WITHOUT removing its pairing or shrinking vaults.
    pub(crate) fn disconnect_paired_device(&mut self, idx: usize) {
        let Some(&dev) = self.paired_devices.get(idx) else {
            return;
        };
        let name = dev.name;
        self.paired_devices[idx].connected = false;
        self.paired_devices[idx].connecting = false;
        self.explicit_launch_pending = false;
        if !self.paired_devices.iter().any(|d| d.connected) {
            self.carplay_live = false;
            self.carplay_video_ready = false;
        }
        // Settle Home status cleanly to "Paired" instead of immediately claiming "Connecting…".
        self.standby_wait_elapsed_s = STANDBY_RECONNECT_HINT_SECS;
        self.rebuild_carplay_settings_rows();
        self.push_action(KodoAction::DisconnectPairedDevice { index: idx, name });
    }

    /// Instant 1-push Forget from Settings -> Phones inline expanded row (zero modal, fail-closed name guard!).
    pub(crate) fn forget_paired_device_immediate(&mut self, idx: usize, expected_name: StackStr<32>) {
        if self
            .paired_devices
            .get(idx)
            .is_none_or(|d| d.name != expected_name)
        {
            self.collapse_expanded_phone(false);
            return;
        }
        let was_connected = self.paired_devices[idx].connected;
        self.paired_devices.remove(idx);
        if was_connected || self.paired_devices.is_empty() {
            self.carplay_live = false;
            self.carplay_video_ready = false;
            self.explicit_launch_pending = false;
        }
        if let Some(p_idx) = self.primary_display_device_index() {
            self.carplay_device_name = self.paired_devices[p_idx].name;
        } else {
            self.carplay_device_name.clear();
        }
        let max_dev_idx = self.paired_devices.len();
        if self.dev_idx > max_dev_idx {
            self.dev_idx = max_dev_idx;
            self.springs.dev_pos_s.target = self.dev_idx as f32;
        }
        if self.standby_row_idx > max_dev_idx {
            self.standby_row_idx = max_dev_idx;
        }
        self.collapse_expanded_phone(false);
        self.rebuild_carplay_settings_rows();
        self.push_action(KodoAction::ForgetPairedDevice {
            index: idx,
            name: expected_name,
        });
    }

    /// Expand a paired phone row inline inside `Settings -> Phones` (Connect/Disconnect | Forget).
    pub(crate) fn expand_settings_phone_row(&mut self, dev_idx: usize) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return;
        }
        if let Some(&dev) = self.paired_devices.get(dev_idx) {
            self.expanded_phone_idx = Some(dev_idx);
            self.expanded_phone_name = dev.name;
            self.phone_inline_action = 0;
            self.springs.phone_inline_action_s.snap(0.0);
            self.springs.phone_expand_s.target = 1.0;
            self.sync_settings_scroll(false);
            self.sync_frame_immediate();
        }
    }

    /// Fold any inline-expanded phone row in `Settings -> Phones` smoothly shut.
    pub(crate) fn collapse_expanded_phone(&mut self, snap: bool) {
        let had = self.expanded_phone_idx.is_some();
        self.expanded_phone_idx = None;
        self.expanded_phone_name.clear();
        self.phone_inline_action = 0;
        if snap {
            self.springs.phone_expand_s.snap(0.0);
            self.springs.phone_inline_action_s.snap(0.0);
        } else {
            self.springs.phone_expand_s.target = 0.0;
        }
        if had && self.screen == Screen::Settings {
            self.sync_settings_scroll(snap);
        }
    }

    /// Execute the focused inline action (`0` = Connect/Disconnect/Cancel Connection, `1` = instant 1-push Forget).
    pub(crate) fn execute_expanded_phone_action(&mut self) {
        let Some(dev_idx) = self.expanded_phone_idx else {
            return;
        };
        let Some(&dev) = self.paired_devices.get(dev_idx) else {
            self.collapse_expanded_phone(false);
            return;
        };
        if dev.name != self.expanded_phone_name {
            self.collapse_expanded_phone(false);
            return;
        }
        if self.phone_inline_action == 0 {
            if dev.connected {
                self.disconnect_paired_device(dev_idx);
            } else if dev.connecting {
                self.cancel_connecting_device();
            } else {
                self.initiate_connect_device(dev_idx, true);
            }
            self.collapse_expanded_phone(false);
        } else {
            self.forget_paired_device_immediate(dev_idx, dev.name);
        }
        self.sync_frame_immediate();
    }

    /// Cancel an in-flight connection attempt cleanly in place.
    /// Returns `true` if a connecting device was active and cancelled.
    pub(crate) fn cancel_connecting_device(&mut self) -> bool {
        let had_connecting = self.paired_devices.iter().any(|d| d.connecting);
        if !had_connecting {
            return false;
        }
        for d in &mut self.paired_devices {
            d.connecting = false;
        }
        self.explicit_launch_pending = false;
        self.standby_wait_elapsed_s = STANDBY_RECONNECT_HINT_SECS;
        self.rebuild_carplay_settings_rows();
        self.push_action(KodoAction::CancelBtConnect);
        true
    }

    pub(crate) fn enter_carplay_standby(&mut self, force_pairing: bool) {
        self.disarm_boot_auto_launch();
        self.collapse_expanded_phone(true);
        if !force_pairing && self.carplay_fault.is_some() {
            self.standby_mode = StandbyMode::Fault;
            self.go_screen(Screen::CarPlayStandby);
        } else {
            let origin = if self.screen == Screen::Settings {
                Screen::Settings
            } else {
                Screen::Home
            };
            self.start_pairing_horizon(origin, false);
        }
    }

    /// Exit the legacy `Screen::CarPlayStandby` Pairing view cleanly back to its origin screen.
    pub(crate) fn exit_pairing_screen(&mut self) {
        self.stop_pairing_if_active();
        if self.pairing_origin_screen == Screen::Settings {
            self.go_screen(Screen::Settings);
        } else {
            self.go_screen(Screen::Home);
        }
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
        if scr != self.screen {
            self.collapse_expanded_phone(true);
            if scr != Screen::Home && scr != Screen::Reverse {
                self.stop_pairing_if_active();
                self.close_device_horizon(true);
            }
            if matches!(scr, Screen::Fm | Screen::Maps) {
                self.explicit_launch_pending = false;
            }
        }
        if scr == Screen::CarPlay && !was_carplay {
            self.home_carplay_exhale_active = self.screen != Screen::Reverse;
            self.home_carplay_exhale_elapsed_s = 0.0;
            self.cp_unblur_elapsed_s = 0.0;
        } else if scr != Screen::CarPlay {
            self.home_carplay_exhale_active = false;
            self.home_carplay_exhale_elapsed_s = 0.0;
        }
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
        if scr == Screen::CarPlay && matches!(self.confirm, Some(ConfirmKind::UsbKeyPrompt { .. }))
        {
            self.confirm = None;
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

    fn set_reverse_camera_signal(&mut self, locked: bool, warming_up: bool) {
        let prev_live = self.camera_signal_live;
        self.camera_signal_live = locked;
        self.camera_warming_up = !locked && warming_up;
        if locked {
            self.reverse_warmup_elapsed_s = 0.0;
            if self.screen == Screen::Reverse {
                self.springs.rev_w.snap(1.0);
            }
            // Only start fade from 0.0 on fresh lock transition (never reset on repeated 60 Hz polls).
            if !prev_live {
                self.reverse_fade_elapsed_s = 0.0;
            }
        } else {
            // Signal lost or warming up: immediately zero fade so zero stale video can linger.
            self.reverse_fade_elapsed_s = 0.0;
            if self.screen == Screen::Reverse && !warming_up {
                self.springs.rev_w.snap(1.0);
            }
            // Only reset warm-up grace on fresh transition out of lock or when warming clears
            // (never reset on repeated 60 Hz warm-up polls so the 1.5 s fail-safe always fires!).
            if prev_live || !warming_up {
                self.reverse_warmup_elapsed_s = 0.0;
            }
        }
    }

    fn enter_reverse(&mut self, hardware: bool) {
        self.cold_boot_reveal_armed = false;
        if hardware {
            self.hw_reverse_engaged = true;
        }
        if !self.awake {
            self.set_awake(true);
        }
        // FMVSS 111: dismiss any non-SSP confirmation overlay, inline phone expansion & active hold at 0 ms!
        self.abort_uninstall_hold(true);
        self.collapse_expanded_phone(true);
        if matches!(
            self.confirm,
            Some(
                ConfirmKind::RebootToStock
                    | ConfirmKind::ClearPairings
                    | ConfirmKind::UninstallStep1
                    | ConfirmKind::UninstallHold
                    | ConfirmKind::UsbKeyPrompt { .. }
                    | ConfirmKind::UsbUpdateConfirm { .. }
            )
        ) {
            self.confirm = None;
        }
        if self.screen != Screen::Reverse {
            self.prev_screen = self.screen;
            self.reverse_warmup_elapsed_s = 0.0;
            self.reverse_fade_elapsed_s = 0.0;
        }
        self.reverse_exit_phase = ReverseExitPhase::Idle;
        self.reverse_exit_elapsed_s = 0.0;
        self.screen = Screen::Reverse;
        self.drag = None;
        self.home_dragging = false;
        self.clear_map_drag_inertia();
        // FMVSS 111: 0 ms instant wake + modal/inline clear (keep outgoing view crisp while warming up!)
        self.springs.wake.snap(1.0);
        self.springs.phone_expand_s.snap(0.0);
        self.springs.confirm_w.snap(0.0);
        let rev_active_visual = self.camera_signal_live || !self.camera_warming_up;
        self.springs.rev_w.snap(if rev_active_visual { 1.0 } else { 0.0 });
    }

    pub(crate) fn exit_reverse_to(&mut self, target: Screen) {
        let had_live_camera = self.camera_signal_live;
        self.screen = target;
        self.reverse_warmup_elapsed_s = 0.0;
        self.reverse_fade_elapsed_s = 0.0;
        if had_live_camera {
            // Phase 1 (160 ms easeOutCubic): blur crisp Reverse -> blurred Reverse glass (1.06x, 0.14 smoke)
            self.reverse_exit_phase = ReverseExitPhase::Blurring;
            self.reverse_exit_elapsed_s = 0.0;
            self.springs.rev_w.snap(1.0);
        } else {
            // Exited while still in crisp WarmingUpPassthrough (or SignalUnavailable) -> 0 ms clean return!
            self.reverse_exit_phase = ReverseExitPhase::Idle;
            self.reverse_exit_elapsed_s = 0.0;
            self.springs.rev_w.snap(0.0);
        }
    }

    fn handle_carplay_connected(&mut self, connected: bool) {
        let was_live = self.carplay_live;
        self.carplay_live = connected;
        if !self.live_mode {
            self.carplay_video_ready = connected;
        } else if !connected {
            self.carplay_video_ready = false;
        }
        if connected {
            self.carplay_fault = None;
            self.standby_wait_elapsed_s = 0.0;
            if matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.confirm = None;
            }
            // Simplified Zero-Hijack Boot Auto-Launch Latch (Drive #8):
            // Open live CarPlay automatically ONLY when:
            //   1. Driver explicitly requested connecting/pairing a phone (`explicit_launch_pending`), OR
            //   2. Driver is actively on the Pairing/Standby flow, OR
            //   3. Boot latch is still ARMED (`boot_auto_launch_armed == true`: untouched on Home Stop 0).
            // Once disarmed by ANY input/navigation, auto-connect completes silently in place!
            let can_launch = self.awake
                && self.screen != Screen::Reverse
                && self.confirm.is_none()
                && !self.is_lifecycle_op_blocking_input()
                && (self.explicit_launch_pending
                    || self.pairing_horizon_open
                    || self.screen == Screen::CarPlayStandby
                    || (self.screen == Screen::Home
                        && self.home_idx == HOME_STOP_CARPLAY
                        && !self.device_horizon_open
                        && self.boot_auto_launch_armed));
            if can_launch {
                self.explicit_launch_pending = false;
                self.boot_auto_launch_armed = false;
                self.stop_pairing_if_active();
                self.close_device_horizon(false);
                self.go_screen(Screen::CarPlay);
            } else {
                // Whisper-quiet emerald arrival shimmer without hijacking the active screen!
                self.cp_wave = -0.18;
            }
        } else {
            // Only reset standby reconnect hint timer on a real live -> disconnected drop;
            // explicit `disconnect_paired_device()` already set `carplay_live = false` and
            // settled `standby_wait_elapsed_s` so Home Stop 0 shows calm "Paired" without
            // flashing "Connecting…" when same-frame `CarPlayConnected(false)` arrives!
            if was_live {
                self.standby_wait_elapsed_s = 0.0;
            }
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
}
