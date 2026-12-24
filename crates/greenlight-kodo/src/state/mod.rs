//! Pure-Rust, zero-alloc Kodo Obsidian v1.3 physics, state machine, 3D pose math,
//! 48-point morphing focal glyph, CarPlay Standby / SSP Pairing (#28), Honest v1.0 Settings IA (#29),
//! and 100% Commander + Touch direct-manipulation engine.

mod controls;
pub mod data;
mod devices;
mod frame_sync;
pub mod glyph;
mod input;
mod lifecycle;
mod maps;
pub mod nav;
mod navigation;
pub mod pose;
mod settings;
pub mod springs;
mod step;
mod touch;
mod types;
pub mod vehicle;
pub mod warnings;

#[cfg(test)]
mod tests;

pub use data::{
    AUDIO_EQ_UI_ORDER, AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP, BCM_AUTO_RELOCK_OPTIONS,
    BCM_AUTO_RELOCK_VALUES, BCM_DISTANCE_UNIT_OPTIONS, BCM_DOOR_LOCK_OPTIONS,
    BCM_HEADLIGHT_SENS_OPTIONS, BCM_HEADLIGHT_TIMER_OPTIONS, BCM_HEADLIGHT_TIMER_VALUES,
    BCM_INTERIOR_DOOR_OPEN_OPTIONS, BCM_INTERIOR_DOOR_OPEN_VALUES, BCM_INTERIOR_LIGHT_OPTIONS,
    BCM_INTERIOR_LIGHT_VALUES, BCM_KEYLESS_BEEP_OPTIONS, BCM_KEYLESS_UNLOCK_OPTIONS,
    BCM_LDWS_SOUND_OPTIONS, BCM_LDWS_VOL_OPTIONS, BCM_TEMP_UNIT_OPTIONS, BCM_TURN_VOL_OPTIONS,
    BCM_VOL_OFF_LOW_HIGH_OPTIONS, CARPLAY_PAIRED_START, CARPLAY_ROW_CLEAR_PAIRINGS,
    CARPLAY_ROW_COMMANDER_HOME, CARPLAY_ROW_PAIR_NEW, CARPLAY_STANDBY_PALETTE, CAT_AUDIO,
    CAT_CARPLAY, CAT_DISPLAY, CAT_SYSTEM, DISPLAY_ROW_AUDIO_BREATH, DISPLAY_ROW_AUTO_SCREEN_OFF,
    DISPLAY_ROW_ILLUMINATION, DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIME_FORMAT,
    DISPLAY_ROW_TIMEZONE, DISPLAY_ROW_WAKE_FOR_NAV, FM_PRESETS, HOME_ITEMS, HOME_STOP_CARPLAY,
    HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS, HOME_STOP_VEHICLE, KodoVehicleState,
    SETTINGS_CATS, SYSTEM_BCM_UI_ORDER, SYSTEM_ROW_BOOT_OPTIONS, SYSTEM_ROW_OS_VERSION,
    SYSTEM_ROW_REBOOT_STOCK, SYSTEM_ROW_STORAGE, SYSTEM_ROW_VIP_LINK, SettingCategoryId,
    SettingCategorySpec, SettingRowId, SliderFormat, StackStr, TONE_OBSIDIAN, TONE_TAKUMI, TONES,
    TonePalette, USB_AUDIO_PALETTE, USB_TRACKS, UsbTrackSpec, VEHICLE_BCM_COUNT,
    VEHICLE_BCM_UI_ORDER, VehicleSettingsGroup, audio_eq_bounds, audio_eq_param_slot,
    audio_eq_ui_label, compute_map_scale_bar, default_settings_cats, format_map_distance_imperial,
    format_mm_ss, format_slider_row, format_slider_val, format_slider_value, format_ssp_passkey,
    freq_to_x, get_vol_stream_colors, preset_center_x, settings_cat_index_at_x, settings_cat_span,
    settings_cat_x, settings_cat_y, station_for_freq, tone_palette, vehicle_setting_cycle_to_value,
    vehicle_setting_default_i32, vehicle_setting_key_slot, vehicle_setting_ui_label,
};
pub use glyph::{GlyphShape, morph_glyph_into, sample_all_glyphs, sample_glyph};
pub use greenlight_compositor::HudManeuver;
pub use greenlight_maps::{
    GeoCoord, PIXELS_PER_TILE, ViewportCamera, fractional_tile_to_geo, geo_to_fractional_tile,
};
pub use mzd_protocol::{
    AudioEqDescriptor, AudioEqParam, BodyLightingWipersEvent, CapabilitySupport,
    EnergyEconomyEvent, HalHello, IgnitionState, MaintenanceAction, MaintenanceEvent,
    PowertrainTelemetry, SafetyAdasEvent, UsbUpdateMode, VehicleGear, VehicleSettingDescriptor,
    VehicleSettingKey, VehicleSettingValue, VehicleWarningsEvent,
};
pub use nav::{NAV_STACK_CAP, NavRoute, NavStack};
pub use pose::{
    ComputedPoses, PERSPECTIVE_PX, PIVOT_X, PIVOT_Y, compute_3d_poses, compute_3d_poses_with_entry,
    compute_3d_poses_with_recede, compute_3d_poses_with_transitions, hinge_pose_x,
    pose_to_mvp_800x480, proj_plane_3d, project_plane_point_800x480,
};
pub use settings::{settings_row_screen_y, settings_row_screen_y_with_layout};
pub use springs::{
    KodoSprings, Spring, WAKE_REVEAL_D, WAKE_REVEAL_K, WAKE_SLEEP_D, WAKE_SLEEP_K, rubber_band,
    smoothstep, step_spring,
};
pub use types::*;
pub use vehicle::*;
pub use warnings::*;

use touch::TouchDrag;

/// Displayed Volume HUD level/mute snapshot while `vol_phase != VolHudPhase::Hidden`.
///
/// Updated ONLY by explicit user/overlay actions (`VolumeUiSync` with `show_overlay == true`,
/// or touch drag on the right crescent) so background silent syncs (`show_overlay == false`)
/// update ONLY the hidden per-stream cache and NEVER mutate or jump a visible/retracting slider!
#[derive(Debug, Clone, Copy)]
pub(crate) struct VolHudDisplaySnapshot {
    pub level: u8,
    pub remembered_norm: f32,
    pub muted: bool,
}

#[derive(Clone)]
pub struct KodoEngine {
    frame: KodoFrameState,
    actions: Vec<KodoAction>,
    settings: Vec<SettingCategory>,
    usb_tracks: Vec<UsbTrack>,
    paired_devices: Vec<PairedDeviceUi>,
    glyph_shapes: [GlyphShape; 5],
    pub(crate) springs: KodoSprings,

    // Core UI state
    pub(crate) tone: TonePreset,
    pub(crate) day_mode: bool,
    pub(crate) carplay_live: bool,
    pub(crate) awake: bool,
    pub(crate) cold_boot_reveal_armed: bool,
    /// Anchors every step across the `520 ms` 4-stage First Breath reveal (`wake < 0.995`)
    /// to `<= 1/60 s` so early kernel scheduling jitter never teleports or skips multiple reveal frames.
    pub(crate) cold_boot_reveal_step_clamps: u8,
    /// Elapsed seconds along the deterministic `520 ms` 4-stage First Breath reveal (`0..=0.520`).
    pub(crate) wake_reveal_elapsed_s: f32,
    pub(crate) deep_sleep_requested: bool,
    pub(crate) pending_sleep_after_reverse: bool,
    pub(crate) screen: Screen,
    pub(crate) prev_screen: Screen,
    pub(crate) nav_stack: NavStack,
    pub(crate) hw_reverse_engaged: bool,
    /// True when the daemon cold-booted or watchdog-respawned directly into hardware Reverse
    /// (FMVSS 111): bypasses Home/mist/Kawase crossfade compilation so Frame 1 swaps live camera
    /// on the single-pass Reverse shader in `< 20 ms`. Cleared cleanly on Reverse exit.
    pub(crate) cold_reverse_boot: bool,
    /// True once the current Reverse session has received at least one locked camera frame.
    /// Ensures a mid-Reverse camera signal dropout holds calm `#000000` obsidian during the
    /// `1.5 s` re-lock grace instead of flashing outgoing CarPlay/Home while backing up.
    pub(crate) reverse_had_lock_this_session: bool,
    /// Boot Auto-Launch Latch (Drive #8): armed `true` on boot while untouched on Home Stop 0;
    /// permanently disarms to `false` on ANY user navigation/input off Home Stop 0 so background
    /// auto-connect completes silently without ever hijacking the driver's screen!
    pub(crate) boot_auto_launch_armed: bool,
    /// Set `true` when the user explicitly requests connecting/switching to a phone so CarPlay
    /// opens seamlessly as soon as that connection becomes live.
    pub(crate) explicit_launch_pending: bool,
    /// Set `true` when live CarPlay should foreground cleanly upon first bound video IDR frame
    /// (`CarPlayVideoReady(true)`), keeping Settings/Home crisp at `1.0` alpha with zero blank/dim pause.
    pub(crate) pending_carplay_foreground: bool,
    /// True while lazy `Take Screen` has yielded `Take(Accessory)` (or is awaiting a fresh
    /// post-IDR frame), instructing user-initiated CarPlay re-entries to hold the active native
    /// screen crisp and emit `KodoAction::FocusCarPlay` rather than switching onto the stale frame.
    pub(crate) carplay_post_idr_gate: bool,
    /// Wave 22B: Sculpted Low-Profile Mazda Crest Boot Veil phase.
    pub(crate) boot_veil_phase: BootVeilPhase,
    /// Strict one-shot latch: once Boot Veil has activated/exited, OR normal cold-boot Home/Reverse/
    /// CarPlay/ACC-ON wake has occurred, Boot Veil can NEVER activate or replay a second time!
    pub(crate) boot_veil_consumed: bool,
    /// Door-Open Pre-Wake arming: activates Boot Veil with `elapsed = 0.0` at the exact instant
    /// stealth-dark sleep transitions to `awake = true` (if still eligible).
    pub(crate) boot_veil_armed_for_wake: bool,
    /// Elapsed visible seconds on Boot Veil (paused during sleep/Reverse; drives `7.2 s` sweep,
    /// `250 ms` reveal fade-in, `1.25 s/rev` spinner, and `8.0 s` phone-absent fallback).
    pub(crate) boot_veil_elapsed_s: f32,
    /// Elapsed seconds within the `140 ms` Boot Veil dissolve (`ExitingToCarPlay` / `ExitingToHome`).
    pub(crate) boot_veil_exit_elapsed_s: f32,
    /// True across the full `320 ms` `Veil -> CarPlay` unblur (`1.12 -> 1.00`, `fade_from_dark = 1.0`).
    pub(crate) cp_enter_from_boot_veil: bool,
    /// Swallows `Move`/`Up` of a `TouchEventKind::Down` that dismissed the Boot Veil so a dismiss
    /// tap never accidentally clicks an unseen Home tile.
    pub(crate) boot_veil_swallow_touch: bool,

    // Home, Spatial Device Horizon & In-Place Pairing (Drive #8)
    pub(crate) home_idx: usize,
    pub(crate) home_dragging: bool,
    pub(crate) dive_dragging: bool,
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
    /// Calm 10 s UI handoff hold `(phone_name, remaining_s)` keeping `"Starting CarPlay…"` /
    /// `"Connecting…"` steady across BT ACL drop -> Wi-Fi CarPlay attach and explicit `Connect`.
    pub(crate) connecting_hold: Option<(StackStr<32>, f32)>,
    /// One-shot hint (`"You can lock your iPhone now"`) armed strictly after a brand-new BT pairing
    /// completes; cleared immediately once CarPlay connects or `connecting_hold` expires/cancels.
    pub(crate) just_paired_hint: bool,

    // Settings -> Phones Inline Row Expansion (zero modals!)
    pub(crate) expanded_phone_idx: Option<usize>,
    pub(crate) expanded_phone_name: StackStr<32>,
    /// 0 = Connect / Disconnect / Cancel Connection (x=235), 1 = instant 1-push Forget (x=565).
    pub(crate) phone_inline_action: usize,

    // Reusable Zero-Box Focus Confirmation Overlay (#28, #29, #55)
    pub(crate) confirm: Option<ConfirmKind>,
    pub(crate) confirm_visual: Option<ConfirmKind>,
    pub(crate) paused_confirm: Option<ConfirmKind>,
    pub(crate) confirm_focus_right: bool,
    pub(crate) confirm_focus_idx: u8,
    pub(crate) status_notice: StackStr<64>,
    pub(crate) status_notice_timer: f32,
    // Zero-SD Dual-Boot, Uninstall & Passive Ed25519 USB Key state (#54, #55)
    pub(crate) lifecycle: SystemLifecycleUiState,
    pub(crate) usb_prompt_dismissed: bool,
    pub(crate) last_usb_key_present: bool,
    // Native Kodo USB OS Bundle modal (`GUEST_CAP_BOOT_UI` + `EvtUsbBundleReady`)
    pub(crate) usb_os_bundle: Option<UsbOsBundleUi>,
    pub(crate) usb_os_bundle_dismissed_fp: Option<StackStr<64>>,

    // Settings
    pub(crate) set_zone: SettingsZone,
    pub(crate) set_cat_idx: usize,
    pub(crate) set_row_idx: usize,
    pub(crate) set_scroll_idx: usize,
    /// True iOS exponential touch-scroll coast velocity in `px/s` (decays as `exp(-6.5 * dt)`
    /// cleanly to rest without snapping `set_row_idx` or jumping to a discrete row boundary).
    pub(crate) set_scroll_inertia_vy: f32,
    carplay_status_text: StackStr<48>,
    system_storage_text: StackStr<48>,
    system_os_text: StackStr<48>,
    system_vip_text: StackStr<48>,
    vehicle_state: KodoVehicleState,
    vehicle_rows_scratch: Vec<SettingRow>,
    /// Pre-allocated per-group rows for OEM-aligned `Settings -> Vehicle` sub-pages (Wave 32B).
    /// Strict invariant: rows live here ONLY when `vehicle_group_mode == true` (`>= 2` non-empty
    /// groups); in single-group bypass (`vehicle_group_mode == false`), rows live directly in
    /// `self.settings[Vehicle].rows` and all 5 arrays here stay empty so zero duplicates exist.
    pub(crate) vehicle_group_rows: [Vec<SettingRow>; VehicleSettingsGroup::COUNT],
    /// True when `>= 2` OEM `Vehicle` groups are non-empty (`Vehicle` root shows group rows).
    pub(crate) vehicle_group_mode: bool,

    // Native Kodo Obsidian Vehicle App v3.0 (i-ELOOP / Economy / Maintenance)
    pub(crate) vehicle_tab: VehicleTab,
    pub(crate) vehicle_zone: VehicleZone,
    pub(crate) vehicle_action_idx: usize,
    pub(crate) vehicle_eco_chart_view: EconomyChartView,
    pub(crate) vehicle_maint_focus_row: usize,
    pub(crate) vehicle_maint_editing: bool,
    pub(crate) vehicle_maint_edit_row: usize,
    pub(crate) vehicle_maint_adjusting: bool,
    pub(crate) vehicle_maint_reset_wave: f32,
    pub(crate) vehicle_tel: KodoVehicleTelemetry,

    // Read-only Vehicle Warnings (`0x0022`, `0x001B`, `0x001A`) & Critical modal dedup state
    pub(crate) raw_vehicle_warnings: VehicleWarningsEvent,
    pub(crate) raw_safety_adas: SafetyAdasEvent,
    pub(crate) raw_body_lighting: BodyLightingWipersEvent,
    pub(crate) warnings_active_mask: u64,
    pub(crate) critical_acked_mask: u64,
    pub(crate) ignition_run_observed: bool,
    pub(crate) critical_ack_reset_on_next_run: bool,
    pub(crate) warnings_list_idx: usize,
    pub(crate) warnings_list_scroll_top: usize,
    pub(crate) warnings_detail_id: Option<WarningId>,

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
    pub(crate) cp_enter_from: Option<Screen>,
    pub(crate) cp_exit_to: Option<Screen>,
    pub(crate) cp_exit_elapsed_s: f32,
    pub(crate) cp_enter_start_bg_vis: f32,
    pub(crate) cp_enter_wait_s: f32,
    pub(crate) cp_unblur_elapsed_s: f32,
    /// Exact native screen & Home stop saved on entering CarPlay for stateful Long-Press Home return.
    pub(crate) carplay_return_target: CarPlayReturnTarget,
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
            cold_boot_reveal_step_clamps: 0,
            wake_reveal_elapsed_s: 0.0,
            deep_sleep_requested: false,
            pending_sleep_after_reverse: false,
            screen: Screen::Home,
            prev_screen: Screen::Home,
            nav_stack: NavStack::new(),
            hw_reverse_engaged: false,
            cold_reverse_boot: false,
            reverse_had_lock_this_session: false,
            boot_auto_launch_armed: true,
            explicit_launch_pending: false,
            pending_carplay_foreground: false,
            carplay_post_idr_gate: false,
            boot_veil_phase: BootVeilPhase::Inactive,
            boot_veil_consumed: false,
            boot_veil_armed_for_wake: false,
            boot_veil_elapsed_s: 0.0,
            boot_veil_exit_elapsed_s: 0.0,
            cp_enter_from_boot_veil: false,
            boot_veil_swallow_touch: false,
            home_idx: 0,
            home_dragging: false,
            dive_dragging: false,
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
            connecting_hold: None,
            just_paired_hint: false,
            expanded_phone_idx: None,
            expanded_phone_name: StackStr::new(),
            phone_inline_action: 0,
            confirm: None,
            confirm_visual: None,
            paused_confirm: None,
            confirm_focus_right: false,
            confirm_focus_idx: 0,
            status_notice: StackStr::new(),
            status_notice_timer: 0.0,
            lifecycle: SystemLifecycleUiState::default(),
            usb_prompt_dismissed: false,
            last_usb_key_present: false,
            usb_os_bundle: None,
            usb_os_bundle_dismissed_fp: None,
            set_zone: SettingsZone::Rail,
            set_cat_idx: 0,
            set_row_idx: 0,
            set_scroll_idx: 0,
            set_scroll_inertia_vy: 0.0,
            carplay_status_text: StackStr::from_str_trunc("Connected · 60 FPS"),
            system_storage_text: StackStr::from_str_trunc("Temporary · RAM Only"),
            system_os_text: StackStr::from_str_trunc("v1.0.0 · i.MX6Q"),
            system_vip_text: StackStr::from_str_trunc("Offline"),
            vehicle_state: KodoVehicleState::default(),
            vehicle_rows_scratch: Vec::with_capacity(32),
            vehicle_group_rows: [
                Vec::with_capacity(12),
                Vec::with_capacity(12),
                Vec::with_capacity(12),
                Vec::with_capacity(12),
                Vec::with_capacity(12),
            ],
            vehicle_group_mode: false,
            vehicle_tab: VehicleTab::Economy,
            vehicle_zone: VehicleZone::Tabs,
            vehicle_action_idx: 0,
            vehicle_eco_chart_view: EconomyChartView::Skyline15Min,
            vehicle_maint_focus_row: 0,
            vehicle_maint_editing: false,
            vehicle_maint_edit_row: 0,
            vehicle_maint_adjusting: false,
            vehicle_maint_reset_wave: 0.0,
            vehicle_tel: KodoVehicleTelemetry::default(),
            raw_vehicle_warnings: VehicleWarningsEvent::default(),
            raw_safety_adas: SafetyAdasEvent::default(),
            raw_body_lighting: BodyLightingWipersEvent::default(),
            warnings_active_mask: 0,
            critical_acked_mask: 0,
            ignition_run_observed: false,
            critical_ack_reset_on_next_run: false,
            warnings_list_idx: 0,
            warnings_list_scroll_top: 0,
            warnings_detail_id: None,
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
            cp_enter_from: None,
            cp_exit_to: None,
            cp_exit_elapsed_s: 0.0,
            cp_enter_start_bg_vis: 0.0,
            cp_enter_wait_s: 0.0,
            cp_unblur_elapsed_s: 0.0,
            carplay_return_target: CarPlayReturnTarget::default(),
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
        self.cold_boot_reveal_step_clamps = 0;
        self.wake_reveal_elapsed_s = 0.0;
        self.awake = true;
        self.springs.wake.snap(0.0);
        self.sync_frame_immediate();
    }

    /// Release the cold-boot hold right after Frame-0 VSYNC (synchronized with backlight lift)
    /// to run the cohesive `520 ms` 4-stage First Breath reveal (`wake: 0.0 -> 1.0`,
    /// zero overshoot). Safe to call idempotently or when already revealed.
    pub fn begin_cold_boot_reveal(&mut self) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            self.cold_boot_reveal_armed = false;
            self.cold_boot_reveal_step_clamps = 0;
            self.wake_reveal_elapsed_s = WAKE_REVEAL_SECS;
            self.springs.wake.snap(1.0);
            self.sync_frame_immediate();
            return;
        }
        if self.cold_boot_reveal_armed || self.springs.wake.v < 0.05 {
            self.cold_boot_reveal_step_clamps = 48;
            self.wake_reveal_elapsed_s = 0.0;
        }
        self.cold_boot_reveal_armed = false;
        self.boot_veil_consumed = true;
        self.boot_veil_armed_for_wake = false;
        self.awake = true;
        self.springs.wake.k = WAKE_REVEAL_K;
        self.springs.wake.d = WAKE_REVEAL_D;
        self.springs.wake.target = 1.0;
        self.sync_frame_immediate();
    }

    pub fn is_cold_boot_reveal_armed(&self) -> bool {
        self.cold_boot_reveal_armed
    }

    /// Internal: enter `BootVeilPhase::Active` immediately (`wake = 1.0`, `t_veil = 0.0`, zero Home
    /// flash), strictly guarded by one-shot `boot_veil_consumed` so Boot Veil can NEVER replay
    /// after initial cold boot, CarPlay connect, Reverse, or ACC crank bounce.
    pub(crate) fn activate_boot_veil_now(&mut self) {
        if self.boot_veil_consumed {
            return;
        }
        self.boot_veil_consumed = true;
        self.boot_veil_armed_for_wake = false;
        self.boot_veil_phase = BootVeilPhase::Active;
        self.boot_veil_elapsed_s = 0.0;
        self.boot_veil_exit_elapsed_s = 0.0;
        self.cp_enter_from_boot_veil = false;
        self.cold_boot_reveal_armed = false;
        self.cold_boot_reveal_step_clamps = 0;
        self.awake = true;
        self.wake_reveal_elapsed_s = WAKE_REVEAL_SECS;
        self.springs.wake.snap(1.0);
        self.springs.home_w.snap(1.0);
        self.sync_frame_immediate();
    }

    /// Arm the Wave 22B Sculpted Mazda Crest Boot Veil strictly ONCE on cold boot when at least one
    /// paired phone is known, `boot_auto_launch_armed == true`, and no higher-priority Reverse,
    /// pairing, or blocking confirmation/lifecycle overlay is active.
    ///
    /// Returns `true` if the Boot Veil is now `Active` (Frame 1 renders the Veil with zero Home
    /// flash!), or `false` if normal Kodo Home First Breath reveal should run instead.
    pub fn try_arm_boot_veil(&mut self) -> bool {
        if self.boot_veil_consumed
            || self.hw_reverse_engaged
            || self.screen != Screen::Home
            || !self.boot_auto_launch_armed
            || self.paired_devices.is_empty()
            || self.carplay_live
            || self.pairing_active
            || self.confirm.is_some()
            || self.is_lifecycle_op_blocking_input()
        {
            return false;
        }
        self.activate_boot_veil_now();
        true
    }

    /// Dismiss an active Sculpted Mazda Crest Boot Veil smoothly into Home (e.g., if a pending
    /// first-IDR timeout expires after ACC ON so the driver is never stranded on the Veil).
    pub fn dismiss_boot_veil_if_active(&mut self, disarm_auto_launch: bool) {
        if self.boot_veil_phase == BootVeilPhase::Active {
            self.dismiss_boot_veil_to_home(disarm_auto_launch);
            self.sync_frame_immediate();
        }
    }

    /// Arm Door-Open Stealth Pre-Wake so transitioning `awake: false -> true` opens directly onto
    /// the Sculpted Mazda Crest Boot Veil with `t_veil = 0.0` (if still eligible at ACC ON).
    pub fn arm_boot_veil_for_wake(&mut self) {
        if !self.boot_veil_consumed
            && !self.paired_devices.is_empty()
            && self.boot_auto_launch_armed
            && !self.carplay_live
        {
            self.boot_veil_armed_for_wake = true;
        }
    }

    pub fn is_boot_veil_active(&self) -> bool {
        self.boot_veil_phase == BootVeilPhase::Active
    }

    pub fn boot_veil_phase(&self) -> BootVeilPhase {
        self.boot_veil_phase
    }

    /// Bottom-right Boot Veil paired target device name (falls back to `"Connecting…"` strictly
    /// when no paired device name is known).
    pub fn boot_veil_device_label(&self) -> &str {
        let cp_name = self.carplay_device_name.as_str().trim();
        if !cp_name.is_empty() {
            return cp_name;
        }
        if let Some(idx) = self.primary_display_device_index()
            && let Some(dev) = self.paired_devices.get(idx)
        {
            let name = dev.name.as_str().trim();
            if !name.is_empty() {
                return name;
            }
        }
        "Connecting…"
    }

    /// Begin the smooth `140 ms` (`scale 1.00 -> 0.96`, `alpha 1.0 -> 0.0`) Boot Veil dissolve
    /// straight into Greenlight Kodo Home (or FM/Maps if invoked ahead of a Music/Nav jump).
    pub(crate) fn dismiss_boot_veil_to_home(&mut self, disarm_auto_launch: bool) {
        self.boot_veil_consumed = true;
        self.boot_veil_armed_for_wake = false;
        if disarm_auto_launch {
            self.boot_auto_launch_armed = false;
            self.pending_carplay_foreground = false;
        }
        if self.boot_veil_phase == BootVeilPhase::Active {
            self.boot_veil_phase = BootVeilPhase::ExitingToHome;
            self.boot_veil_exit_elapsed_s = 0.0;
            self.cp_enter_from_boot_veil = false;
            self.wake_reveal_elapsed_s = WAKE_REVEAL_SECS;
            self.springs.wake.snap(1.0);
        }
    }

    /// Immediately clear the Boot Veil (`Inactive`, `alpha = 0.0`) for blocking modals,
    /// Step-3 lifecycle overlays, sleep, or Reverse -> CarPlay handoff.
    pub(crate) fn cancel_boot_veil_immediate(&mut self) {
        self.boot_veil_consumed = true;
        self.boot_veil_armed_for_wake = false;
        self.boot_veil_phase = BootVeilPhase::Inactive;
        self.boot_veil_exit_elapsed_s = 0.0;
        self.cp_enter_from_boot_veil = false;
        self.boot_veil_swallow_touch = false;
    }

    /// Queue seamless foreground CarPlay entry strictly once the first real video IDR binds
    /// (`CarPlayVideoReady(true)`), holding the current native screen crisp at `1.0` alpha.
    pub fn arm_pending_carplay_foreground(&mut self) {
        self.pending_carplay_foreground = true;
        self.sync_frame_immediate();
    }

    /// Cancel any queued video-ready CarPlay foreground launch.
    pub fn clear_pending_carplay_foreground(&mut self) {
        if self.pending_carplay_foreground {
            self.pending_carplay_foreground = false;
            self.sync_frame_immediate();
        }
    }

    pub fn is_pending_carplay_foreground(&self) -> bool {
        self.pending_carplay_foreground
    }

    /// Synchronize lazy `Take Screen` post-IDR reveal gate state from `greenlight-daemon`.
    pub fn set_carplay_post_idr_gate(&mut self, active: bool) {
        self.carplay_post_idr_gate = active;
    }

    pub fn carplay_post_idr_gate(&self) -> bool {
        self.carplay_post_idr_gate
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

    pub fn frame(&self) -> &KodoFrameState {
        &self.frame
    }

    /// Zero-allocation typed navigation stack (Wave 32 hierarchical SSOT).
    #[inline]
    pub fn nav_stack(&self) -> &NavStack {
        &self.nav_stack
    }

    /// Active hierarchical route at the top of [`NavStack`].
    #[inline]
    pub fn nav_route(&self) -> NavRoute {
        self.nav_stack.top()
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

    pub fn tone(&self) -> TonePreset {
        self.tone
    }

    pub fn active_audio_stream(&self) -> AudioStream {
        self.active_audio_stream
    }

    pub fn hw_reverse_engaged(&self) -> bool {
        self.hw_reverse_engaged
    }

    pub fn is_in_reverse(&self) -> bool {
        self.screen == Screen::Reverse || self.hw_reverse_engaged
    }

    pub fn live_rds(&self) -> Option<&LiveRdsOverlay> {
        self.live_rds.as_ref()
    }

    pub fn vehicle_telemetry(&self) -> &KodoVehicleTelemetry {
        &self.vehicle_tel
    }

    pub fn vehicle_telemetry_mut(&mut self) -> &mut KodoVehicleTelemetry {
        &mut self.vehicle_tel
    }

    /// True when the active vehicle is equipped with i-ELOOP (`0x0148 REGEN_Types == 2`).
    #[inline]
    pub fn vehicle_has_ieloop(&self) -> bool {
        self.vehicle_tel.ieloop_equipped()
    }

    /// Ensure `vehicle_tab` is valid for the vehicle's equipment (never sits on hidden `i-ELOOP`!).
    pub(crate) fn ensure_valid_vehicle_tab(&mut self, snap_spring: bool) {
        let has_ieloop = self.vehicle_has_ieloop();
        if !has_ieloop && self.vehicle_tab == VehicleTab::IEloop {
            self.vehicle_tab = VehicleTab::Economy;
            self.vehicle_action_idx = 0;
            self.vehicle_maint_editing = false;
            self.vehicle_maint_adjusting = false;
            if self.screen == Screen::Vehicle
                || matches!(
                    self.nav_stack.top(),
                    NavRoute::Vehicle(_) | NavRoute::VehicleMaintDetail(_)
                )
            {
                self.nav_stack.reset_to(NavRoute::Vehicle(self.vehicle_tab));
            }
        }
        let target_x = crate::layout::vehicle_tab_x_for(self.vehicle_tab.index(), has_ieloop);
        if snap_spring {
            self.springs.vehicle_tab_x.snap(target_x);
        } else {
            self.springs.vehicle_tab_x.target = target_x;
        }
    }

    /// Zero-alloc action push (bounded by pre-allocated capacity).
    pub(crate) fn push_action(&mut self, action: KodoAction) {
        if self.actions.len() < self.actions.capacity() {
            self.actions.push(action);
        }
    }
}
