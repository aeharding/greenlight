//! Public data types, inputs, actions, and frame snapshot structures for the Kodo state engine.

use greenlight_compositor::HudManeuver;
use mzd_protocol::{
    AudioEqParam, EEM_VALID_CLUSTER_AVG, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW,
    EEM_VALID_IELOOP_TOTALS, EEM_VALID_IELOOP_WARN, EEM_VALID_ISTOP_READINESS,
    EEM_VALID_ISTOP_STATE, EEM_VALID_PULSES, EEM_VALID_UNITS, EnergyEconomyEvent,
    ISTOP_FLAG_DENY_AC, ISTOP_FLAG_DENY_BATT, ISTOP_FLAG_LAMP_AMBER, ISTOP_FLAG_LAMP_GREEN,
    ISTOP_FLAG_PT_READY, ISTOP_FLAG_READY, IgnitionState, MAINT_VALID_MAINT_WRENCH,
    MAINT_VALID_OIL_DTR_ACTIVE, MAINT_VALID_OIL_DTR_PCT, MAINT_VALID_OIL_DTR_WARN,
    MAINT_VALID_OIL_LEVEL_MONITOR, MAINT_VALID_OIL_LEVEL_SENS_WARN, MaintenanceAction,
    MaintenanceEvent, UsbUpdateMode, VehicleGear, VehicleSettingKey, VehicleSettingValue,
};

use super::data::{
    KodoVehicleState, SETTINGS_CATS, SettingCategoryId, SettingRowId, SliderFormat, StackStr,
    settings_cat_x,
};
use super::pose::{pose_to_mvp_800x480, project_plane_point_800x480};

pub const MORPH_N: usize = 48;
pub use crate::layout::{
    SET_ROW_PITCH, SET_ROW_TOP, SET_VISIBLE_ROWS, STANDBY_ROW_PITCH, STANDBY_ROW_TOP,
    VOL_TOUCH_Y_BOT, VOL_TOUCH_Y_TOP,
};
pub const PAIRING_WINDOW_SECS: f32 = 120.0;
pub const MAX_PAIRED_DEVICES_UI: usize = 8;
/// Seconds before disconnected Home Stop 0 transitions `"Starting CarPlay…"` -> `"Waiting for iPhone"`.
pub const STANDBY_RECONNECT_HINT_SECS: f32 = 15.0;
/// Calm UI handoff hold (`10 s`) across BT ACL drop -> Wi-Fi CarPlay attach (or explicit user
/// `Connect`) so the paired phone row never strobes `Starting CarPlay… <-> Paired`.
pub const CONNECT_HANDOFF_HOLD_SECS: f32 = 10.0;
/// Quiet first-boot removable-USB bottom notice copy (#55).
pub const FIRST_BOOT_USB_NOTICE: &str = "Greenlight ready — you can remove the USB drive";
/// Smooth single-pass Reverse entry optical crossfade (`200 ms easeOutCubic`) once CVBS locks (Drive #8).
pub const REVERSE_ENTRY_TRANSITION_SECS: f32 = 0.200;
/// Single seamless Reverse -> CarPlay exit cross-dissolve (`240 ms easeOutCubic`, zero zoom-out).
pub const REVERSE_EXIT_CARPLAY_UNBLUR_SECS: f32 = 0.240;
/// Single seamless Reverse -> native (Home/Settings/FM/Maps) exit cross-dissolve (`240 ms easeOutCubic`, zero zoom-out).
pub const REVERSE_EXIT_NATIVE_DISSOLVE_SECS: f32 = 0.240;
/// Safety ceiling (`4.0 s`) for holding blurred Reverse while waiting for fresh CarPlay DMABUF.
pub const REVERSE_EXIT_HOLD_TIMEOUT_SECS: f32 = 4.0;
/// Unified Greenlight -> CarPlay rack-focus entry duration (`320 ms easeOutCubic`, `1.18x -> 1.00x`).
pub const CARPLAY_UNBLUR_SECS: f32 = 0.320;
/// Symmetric CarPlay -> Greenlight rack-focus exit duration (`320 ms easeOutCubic`, exact mirror of entry).
pub const CARPLAY_EXIT_SECS: f32 = 0.320;
/// Normalized unified entry progress at which the outgoing Greenlight plane finishes dissolving (`0.0 -> 0.55`).
pub const CARPLAY_ENTER_DISSOLVE_END: f32 = 0.55;
/// Safety fallback timeout (`4.0 s`) holding outgoing Greenlight screen crisp at `1.0` alpha while
/// waiting for explicit `FocusCarPlay` first IDR before cleanly aborting back to outgoing screen.
pub const CARPLAY_ENTER_HOLD_TIMEOUT_SECS: f32 = 4.0;
/// Cohesive 4-stage First Breath cold-boot & ACC-ON reveal duration (`520 ms`, per-stage `easeOutCubic`).
pub const WAKE_REVEAL_SECS: f32 = 0.520;
/// Sculpted Mazda Crest Boot Veil phone-absent fallback timeout (`8.0 s` after reveal).
pub const BOOT_VEIL_TIMEOUT_SECS: f32 = 8.0;
/// Sculpted Mazda Crest Boot Veil exit dissolve duration (`140 ms` scale `1.00 -> 0.96`, alpha `1 -> 0`).
pub const BOOT_VEIL_EXIT_SECS: f32 = 0.140;
/// Sculpted Mazda Crest Boot Veil final recede scale on exit (`1.00 -> 0.96`).
pub const BOOT_VEIL_EXIT_SCALE_END: f32 = 0.96;
/// Sculpted Mazda Crest Boot Veil traveling point-light architectural sweep period (`7.2 s`).
pub const BOOT_VEIL_SWEEP_PERIOD_SECS: f32 = 7.2;
/// Sculpted Mazda Crest Boot Veil initial sweep phase (`u = 0.16`, grazing left rim on LCD reveal).
pub const BOOT_VEIL_SWEEP_START_U: f32 = 0.16;
/// Sculpted Mazda Crest Boot Veil gentle cold-boot point-light fade-in (`250 ms`).
pub const BOOT_VEIL_REVEAL_FADE_SECS: f32 = 0.250;
/// Maximum warm-up grace window (`1.5 s`) suppressing "Camera Signal Unavailable" while ADV7182 locks.
pub const REVERSE_WARMUP_TIMEOUT_SECS: f32 = 1.50;
/// Issue #58 ACC-OFF Horizon Exhale duration (`220 ms` cubic ease-in-out; fits `<= 250 ms` quiesce).
pub const ACC_OFF_EXHALE_SECS: f32 = 0.220;
/// Concept #7 Sculpted Right Crescent Volume HUD: Kodo Crescent Ignition duration (`280 ms`).
pub const VOL_ENTER_SECS: f32 = 0.280;
/// Concept #7 Sculpted Right Crescent Volume HUD: Kodo Eclipse Retract duration (`320 ms`).
pub const VOL_EXIT_SECS: f32 = 0.320;
/// Concept #7 Volume HUD hold duration while active/unmuted (`1.8 s`).
pub const VOL_HOLD_ACTIVE_SECS: f32 = 1.80;
/// Concept #7 Volume HUD hold duration while muted (`2.0 s`).
pub const VOL_HOLD_MUTED_SECS: f32 = 2.00;
/// Auto Pearl <-> Night hysteresis upper threshold (`Y >= 168` -> Daylight Pearl).
pub const VOL_PEARL_ON_LUMA: u8 = 168;
/// Auto Pearl <-> Night hysteresis lower threshold (`Y <= 132` -> Night Smoked).
pub const VOL_PEARL_OFF_LUMA: u8 = 132;
/// Volume HUD v2 Macro Right Crescent geometry (2.5x thicker & taller for 7" 133-PPI dash).
pub const VOL_ARC_CX: f32 = 1142.0;
pub const VOL_ARC_CY: f32 = 240.0;
pub const VOL_ARC_RADIUS: f32 = 404.0;
pub const VOL_ARC_HALF_ANGLE: f32 = 0.505;
pub const VOL_ARC_STROKE_W: f32 = crate::tokens::VOL_ARC_THICK;
pub const VOL_ICON_X: f32 = 674.0;
pub const VOL_ICON_Y: f32 = 240.0;
pub const VOL_ICON_SIZE: f32 = crate::tokens::VOL_ICON_SIZE;
/// Perceptual audio taper exponent (`v^0.68`, strictly monotonic `0 -> 0`, `1 -> 1`).
pub const VOL_PERCEPTUAL_TAPER_EXP: f32 = crate::tokens::VOL_TAPER_EXP;

/// Strictly monotonic perceptual audio taper (`0 -> 0`, `1 -> 1`, cruising `0.22 -> ~0.36`).
#[inline]
pub fn perceptual_volume_taper(linear_norm: f32) -> f32 {
    let u = linear_norm.clamp(0.0, 1.0);
    if u <= 0.0 {
        0.0
    } else {
        u.powf(VOL_PERCEPTUAL_TAPER_EXP)
    }
}

/// Exact inverse of [`perceptual_volume_taper`] for 1:1 direct touch drag along the macro crescent.
#[inline]
pub fn inverse_perceptual_volume_taper(vis_norm: f32) -> f32 {
    let u = vis_norm.clamp(0.0, 1.0);
    if u <= 0.0 {
        0.0
    } else {
        u.powf(1.0 / VOL_PERCEPTUAL_TAPER_EXP)
    }
}

/// Unit-range cubic ease-in (`t^3`) clamped to `0.0..=1.0`.
#[inline]
pub fn ease_in_cubic_01(t: f32) -> f32 {
    let u = t.clamp(0.0, 1.0);
    u * u * u
}

/// Unit-range cubic ease-out (`1 - (1 - t)^3`) clamped to `0.0..=1.0`.
#[inline]
pub fn ease_out_cubic_01(t: f32) -> f32 {
    let inv = 1.0 - t.clamp(0.0, 1.0);
    1.0 - inv * inv * inv
}

/// Unit-range quartic ease-out (`1 - (1 - t)^4`) clamped to `0.0..=1.0`.
#[inline]
pub fn ease_out_quart_01(t: f32) -> f32 {
    let inv = 1.0 - t.clamp(0.0, 1.0);
    1.0 - inv * inv * inv * inv
}

/// Unit-range cubic ease-in-out clamped to `0.0..=1.0`.
#[inline]
pub fn ease_in_out_cubic_01(t: f32) -> f32 {
    let u = t.clamp(0.0, 1.0);
    if u < 0.5 {
        4.0 * u * u * u
    } else {
        let f = -2.0 * u + 2.0;
        1.0 - 0.5 * f * f * f
    }
}

/// Concept #7 Sculpted Right Crescent Volume HUD choreography phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VolHudPhase {
    #[default]
    Hidden,
    /// `280 ms` Kodo Crescent Ignition unfurling symmetrically from the live-volume anchor ember.
    Entering,
    /// Settled hold (`1.8 s` active / `2.0 s` muted / infinite while touch-dragging).
    Shown,
    /// `320 ms` Kodo Eclipse Retract folding symmetrically back into the live-volume anchor ember.
    Exiting,
}

/// Wave 22B: Sculpted Low-Profile Mazda Crest Boot Veil lifecycle phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BootVeilPhase {
    /// Normal Greenlight Kodo UI / live CarPlay (Boot Veil inactive).
    #[default]
    Inactive,
    /// Pure `#000000` obsidian + traveling point-light Mazda Crest + bottom-right paired device
    /// whisper & spinner while cold-boot auto-connecting CarPlay (zero Home flash!).
    Active,
    /// `140 ms` pure-obsidian fade-out (`scale 1.00 -> 0.96`, `alpha 1.0 -> 0.0`, `opaque_mask = 1.0`,
    /// `0` CarPlay pixels drawn) cleanly masking any blank all-black first IDR before Stage B lifts
    /// live painted CarPlay out of `#000000` over `320 ms easeOutCubic`.
    ExitingToCarPlay,
    /// `140 ms` gentle dissolve (`scale 1.00 -> 0.96`, `alpha 1.0 -> 0.0`) straight into
    /// Greenlight Kodo Home (or FM/Maps on Music/Nav hard key).
    ExitingToHome,
}

/// Cubic ease-out (`1 - (1 - t)^3`) for `elapsed_s / duration_s`.
#[inline]
pub fn ease_out_cubic(elapsed_s: f32, duration_s: f32) -> f32 {
    if duration_s <= 0.0 {
        return 1.0;
    }
    let t = (elapsed_s / duration_s).clamp(0.0, 1.0);
    let inv = 1.0 - t;
    1.0 - inv * inv * inv
}

/// Quartic ease-out (`1 - (1 - t)^4`) for silky rack-focus CarPlay un-blur.
#[inline]
pub fn ease_out_quart(elapsed_s: f32, duration_s: f32) -> f32 {
    if duration_s <= 0.0 {
        return 1.0;
    }
    let t = (elapsed_s / duration_s).clamp(0.0, 1.0);
    let inv = 1.0 - t;
    1.0 - inv * inv * inv * inv
}

/// Cubic ease-out (`1 - (1 - t)^3`) curve over [`REVERSE_ENTRY_TRANSITION_SECS`] (200 ms).
#[inline]
pub fn reverse_fade_ease_out(elapsed_s: f32) -> f32 {
    ease_out_cubic(elapsed_s, REVERSE_ENTRY_TRANSITION_SECS)
}

/// Issue #58 ACC-OFF Horizon Exhale curve (`start_wake -> 0.0` cubic ease-in-out over 220 ms).
#[inline]
pub fn acc_off_exhale_wake(elapsed_s: f32, start_wake: f32) -> f32 {
    let t = (elapsed_s / ACC_OFF_EXHALE_SECS).clamp(0.0, 1.0);
    let ease = t * t * (3.0 - 2.0 * t);
    start_wake.clamp(0.0, 1.0) * (1.0 - ease)
}

/// Single-phase seamless Reverse exit choreography (0 stacked GL_BLEND passes, 0 scale zoom-out).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ReverseExitPhase {
    #[default]
    Idle,
    /// Brief calm hold on 1.00x Reverse snapshot only if CarPlay video needs a fresh IDR to bind.
    HoldingCarPlay,
    /// Single seamless `240 ms easeOutCubic` cross-dissolve: Reverse (1.00x) -> crisp CarPlay (1.00x).
    UnblurringCarPlay,
    /// Single seamless `240 ms easeOutCubic` cross-dissolve: Reverse (1.00x) -> native destination.
    DissolvingToNative,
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
    Vehicle,
    Settings,
    CarPlayStandby,
    Reverse,
}

/// Active tab inside the native 3-tab Kodo Obsidian Vehicle app (`Screen::Vehicle`, Wave 29).
#[repr(u8)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum VehicleTab {
    #[default]
    IEloop = 0,
    Economy = 1,
    Maintenance = 2,
}

impl VehicleTab {
    pub const ALL: [Self; 3] = [Self::IEloop, Self::Economy, Self::Maintenance];

    #[inline]
    pub const fn index(self) -> usize {
        self as usize
    }

    #[inline]
    pub const fn from_index(idx: usize) -> Self {
        match idx {
            0 => Self::IEloop,
            1 => Self::Economy,
            _ => Self::Maintenance,
        }
    }

    #[inline]
    pub const fn title(self) -> &'static str {
        match self {
            Self::IEloop => "i-ELOOP",
            Self::Economy => "Economy",
            Self::Maintenance => "Maintenance",
        }
    }

    /// Number of interactive confirm-gated reset buttons on this tab (`0`, `1`, or `4`).
    #[inline]
    pub const fn action_count(self) -> usize {
        match self {
            Self::IEloop => 0,
            Self::Economy => 1,
            Self::Maintenance => 4,
        }
    }
}

/// Commander focus zone inside `Screen::Vehicle` (exact mirror of `SettingsZone`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum VehicleZone {
    #[default]
    Tabs,
    Actions,
}

/// Semantic visual tone for decoded Maintenance status readouts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OilLevelTone {
    Muted,
    Good,
    Warn,
    Fault,
}

/// Zero-allocation live Vehicle telemetry snapshot (i-ELOOP, Economy, i-stop, Maintenance,
/// drive-session trip integration, and wheel/flow animation accumulators; Wave 29).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KodoVehicleTelemetry {
    pub eco: EnergyEconomyEvent,
    pub maint: MaintenanceEvent,
    pub speed_kph_x10: u16,
    pub gear: VehicleGear,
    pub parking_brake: bool,
    pub ignition: IgnitionState,
    pub trip_start_odo_pulse: Option<u32>,
    pub trip_start_fuel_pulse: Option<u32>,
    pub regen_wh_accum: f32,
    pub wheel_angle_rad: f32,
    pub road_scroll_px: f32,
    pub regen_flow_px: f32,
    pub supply_flow_px: f32,
}

impl Default for KodoVehicleTelemetry {
    fn default() -> Self {
        let maint = MaintenanceEvent {
            oil_deterioration_pct: 0xFF,
            ..MaintenanceEvent::default()
        };
        Self {
            eco: EnergyEconomyEvent::default(),
            maint,
            speed_kph_x10: 0,
            gear: VehicleGear::Unknown,
            parking_brake: false,
            ignition: IgnitionState::Run,
            trip_start_odo_pulse: None,
            trip_start_fuel_pulse: None,
            regen_wh_accum: 0.0,
            wheel_angle_rad: 0.0,
            road_scroll_px: 0.0,
            regen_flow_px: 0.0,
            supply_flow_px: 0.0,
        }
    }
}

impl KodoVehicleTelemetry {
    /// True when the Vehicle app should display imperial units (`mi`, `mph`, `MPG`),
    /// honoring live BCM `DistanceUnitMiles` first, then `0x0124` `dist_unit_cfg`, defaulting US imperial.
    pub fn is_imperial_units(&self, vehicle_state: &KodoVehicleState) -> bool {
        if let Some(slot) =
            super::data::vehicle_setting_key_slot(VehicleSettingKey::DistanceUnitMiles)
            && vehicle_state.bcm_verified[slot]
        {
            return vehicle_state.bcm_values[slot] != 0;
        }
        if (self.eco.valid_mask & EEM_VALID_UNITS) != 0 && self.eco.dist_unit_cfg != 0 {
            return self.eco.dist_unit_cfg == 2;
        }
        true
    }

    /// Cluster average fuel economy (`MPG` when `imperial`, else `L/100km`), or `None` when
    /// unobserved or SNA (`0`, `0xFFFD..=0xFFFF`).
    pub fn cluster_avg_display(&self, imperial: bool) -> Option<f32> {
        if (self.eco.valid_mask & EEM_VALID_CLUSTER_AVG) == 0 {
            return None;
        }
        let raw = self.eco.cluster_avg_fuel_raw;
        if raw == 0 || raw >= 0xFFFD {
            return None;
        }
        let l_per_100km = f32::from(raw) * 0.01;
        if l_per_100km <= 0.01 {
            return None;
        }
        if imperial {
            Some(235.214_58 / l_per_100km)
        } else {
            Some(l_per_100km)
        }
    }

    /// Current-drive accumulated distance in kilometers (`0.20 m` per unwrapped `0x0107` pulse).
    pub fn trip_distance_km(&self) -> Option<f32> {
        if (self.eco.valid_mask & EEM_VALID_PULSES) == 0 {
            return None;
        }
        let start = self.trip_start_odo_pulse?;
        let delta = self.eco.odo_pulse_total.saturating_sub(start);
        Some(delta as f32 * 0.0002)
    }

    /// Current-drive accumulated fuel consumed in liters (`0.0002 L` per unwrapped `0x0107` pulse).
    pub fn trip_fuel_l(&self) -> Option<f32> {
        if (self.eco.valid_mask & EEM_VALID_PULSES) == 0 {
            return None;
        }
        let start = self.trip_start_fuel_pulse?;
        let delta = self.eco.fuel_pulse_total.saturating_sub(start);
        Some(delta as f32 * 0.0002)
    }

    /// Honest current-drive fuel economy (`MPG` or `L/100km`); returns `None` until `>= 0.2 km`
    /// driven and `> 0.001 L` consumed so short drives never explode to infinity.
    pub fn trip_avg_display(&self, imperial: bool) -> Option<f32> {
        let km = self.trip_distance_km()?;
        let fuel_l = self.trip_fuel_l()?;
        if km < 0.2 || fuel_l <= 0.001 {
            return None;
        }
        let l_per_100km = (fuel_l / km) * 100.0;
        if l_per_100km <= 0.01 {
            return None;
        }
        if imperial {
            Some(235.214_58 / l_per_100km)
        } else {
            Some(l_per_100km)
        }
    }

    /// Capacitor charge percentage (`0..=100`) when directly reported via `0x0112`.
    pub const fn cap_soc_pct(&self) -> Option<u8> {
        if (self.eco.valid_mask & EEM_VALID_IELOOP_WARN) != 0 && self.eco.cap_soc_pct_warn <= 100 {
            Some(self.eco.cap_soc_pct_warn)
        } else {
            None
        }
    }

    /// Capacitor charge bar count (`0..=6`) from `0x0179` (`cap_soc_level`) or `0x0147` (`cap_charge_bar_lvl`).
    pub const fn cap_charge_bars(&self) -> Option<u8> {
        if (self.eco.valid_mask & EEM_VALID_IELOOP_FLOW) != 0 && self.eco.cap_soc_level <= 6 {
            Some(self.eco.cap_soc_level)
        } else if (self.eco.valid_mask & EEM_VALID_IELOOP_BARS) != 0
            && self.eco.cap_charge_bar_lvl <= 6
        {
            Some(self.eco.cap_charge_bar_lvl)
        } else {
            None
        }
    }

    /// Normalized capacitor charge fraction (`0.0..=1.0`), or `None` if unobserved.
    pub fn cap_charge_frac(&self) -> Option<f32> {
        if let Some(pct) = self.cap_soc_pct() {
            Some(f32::from(pct) / 100.0)
        } else {
            self.cap_charge_bars()
                .map(|bars| (f32::from(bars) / 6.0).clamp(0.0, 1.0))
        }
    }

    /// True while i-ELOOP regenerative charging is actively flowing from wheels/alternator.
    pub const fn is_regen_active(&self) -> bool {
        ((self.eco.valid_mask & EEM_VALID_IELOOP_TOTALS) != 0
            && self.eco.regen_power_iel_raw > 0
            && self.eco.regen_power_iel_raw != 0xFFFF)
            || ((self.eco.valid_mask & EEM_VALID_IELOOP_BARS) != 0
                && self.eco.regen_bar_lvl >= 1
                && self.eco.regen_bar_lvl <= 10)
            || ((self.eco.valid_mask & EEM_VALID_IELOOP_FLOW) != 0
                && (self.eco.energy_flow_state == 1 || self.eco.energy_flow_state == 3))
    }

    /// True while the EDLC capacitor is actively powering cabin 12 V loads via the DC-DC converter.
    pub const fn is_supply_active(&self) -> bool {
        ((self.eco.valid_mask & EEM_VALID_IELOOP_BARS) != 0 && self.eco.cap_to_elec_active != 0)
            || ((self.eco.valid_mask & EEM_VALID_IELOOP_FLOW) != 0
                && (self.eco.energy_flow_state == 2 || self.eco.energy_flow_state == 3))
    }

    pub const fn regen_watts(&self) -> Option<u16> {
        if (self.eco.valid_mask & EEM_VALID_IELOOP_TOTALS) != 0
            && self.eco.regen_power_iel_raw != 0xFFFF
        {
            Some(self.eco.regen_power_iel_raw)
        } else {
            None
        }
    }

    pub const fn elec_load_watts(&self) -> Option<u16> {
        if (self.eco.valid_mask & EEM_VALID_IELOOP_TOTALS) != 0
            && self.eco.elec_load_iel_raw != 0xFFFF
        {
            Some(self.eco.elec_load_iel_raw)
        } else {
            None
        }
    }

    /// i-stop Engine readiness (`Some(true)` = ready, `Some(false)` = not ready, `None` = unobserved).
    pub const fn istop_engine_ready(&self) -> Option<bool> {
        if (self.eco.valid_mask & EEM_VALID_ISTOP_READINESS) != 0 {
            Some((self.eco.istop_flags & ISTOP_FLAG_PT_READY) != 0)
        } else {
            None
        }
    }

    /// i-stop Battery readiness (`Some(true)` when not denied by battery).
    pub const fn istop_battery_ready(&self) -> Option<bool> {
        if (self.eco.valid_mask & EEM_VALID_ISTOP_READINESS) != 0 {
            Some((self.eco.istop_flags & ISTOP_FLAG_DENY_BATT) == 0)
        } else {
            None
        }
    }

    /// i-stop A/C readiness (`Some(true)` when not denied by climate control).
    pub const fn istop_ac_ready(&self) -> Option<bool> {
        if (self.eco.valid_mask & EEM_VALID_ISTOP_READINESS) != 0 {
            Some((self.eco.istop_flags & ISTOP_FLAG_DENY_AC) == 0)
        } else {
            None
        }
    }

    /// Master i-stop status label and semantic tone.
    pub const fn istop_master_status(&self) -> (&'static str, OilLevelTone) {
        let has_state = (self.eco.valid_mask & EEM_VALID_ISTOP_STATE) != 0;
        let has_ready = (self.eco.valid_mask & EEM_VALID_ISTOP_READINESS) != 0;
        if !has_state && !has_ready {
            return ("i-stop  --", OilLevelTone::Muted);
        }
        if has_state && (self.eco.istop_flags & ISTOP_FLAG_LAMP_AMBER) != 0 {
            return ("i-stop  OFF", OilLevelTone::Warn);
        }
        if has_state
            && (self.eco.siss_status == 2 || (self.eco.istop_flags & ISTOP_FLAG_LAMP_GREEN) != 0)
        {
            return ("i-stop  ACTIVE", OilLevelTone::Good);
        }
        if has_ready && (self.eco.istop_flags & ISTOP_FLAG_READY) != 0 {
            return ("i-stop  READY", OilLevelTone::Good);
        }
        ("i-stop  STANDBY", OilLevelTone::Muted)
    }

    /// Flexible oil life remaining percentage (`0..=100`), or `None` if fixed-interval / unobserved.
    pub const fn oil_life_pct(&self) -> Option<u8> {
        if (self.maint.valid_mask & MAINT_VALID_OIL_DTR_PCT) != 0
            && self.maint.oil_deterioration_pct <= 100
        {
            Some(self.maint.oil_deterioration_pct)
        } else {
            None
        }
    }

    pub const fn is_oil_life_fixed_mode(&self) -> bool {
        (self.maint.valid_mask & MAINT_VALID_OIL_DTR_ACTIVE) != 0
            && self.maint.oil_deterioration_active == 0
    }

    pub const fn is_oil_life_warn(&self) -> bool {
        ((self.maint.valid_mask & MAINT_VALID_OIL_DTR_WARN) != 0
            && self.maint.oil_deterioration_warn != 0)
            || ((self.maint.valid_mask & MAINT_VALID_OIL_DTR_PCT) != 0
                && self.maint.oil_deterioration_pct < 20)
    }

    /// Decoded Mazda engine oil level monitor status & semantic tone (`0x011E`).
    pub const fn oil_level_status(&self) -> (&'static str, OilLevelTone) {
        if (self.maint.valid_mask & MAINT_VALID_OIL_LEVEL_SENS_WARN) != 0
            && self.maint.oil_level_sens_warn != 0
        {
            return ("Sensor Fault", OilLevelTone::Fault);
        }
        if (self.maint.valid_mask & MAINT_VALID_OIL_LEVEL_MONITOR) == 0 {
            return ("--", OilLevelTone::Muted);
        }
        match self.maint.oil_level_monitor {
            0 => ("Preparing", OilLevelTone::Muted),
            1 => ("Measuring", OilLevelTone::Muted),
            2 => ("Low — Add Oil", OilLevelTone::Warn),
            3..=6 => ("Level OK", OilLevelTone::Good),
            7..=10 => ("High", OilLevelTone::Warn),
            11 => ("Not Equipped", OilLevelTone::Muted),
            12 => ("Sensor Fault", OilLevelTone::Fault),
            _ => ("--", OilLevelTone::Muted),
        }
    }

    /// Decoded cluster service wrench status & semantic tone (`0x0143`).
    pub const fn maint_wrench_status(&self) -> (&'static str, OilLevelTone) {
        if (self.maint.valid_mask & MAINT_VALID_MAINT_WRENCH) == 0 {
            return ("--", OilLevelTone::Muted);
        }
        if self.maint.maint_wrench_active != 0 {
            ("Service Due", OilLevelTone::Warn)
        } else {
            ("All Clear", OilLevelTone::Good)
        }
    }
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
    /// On-demand FAT32 Live-USB persistence (unmounted between atomic write bursts).
    LiveUsbPersistent,
    /// Volatile RAM-only fallback (bench/sim/unmounted).
    RamOnly,
}

impl StorageMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::InternalPersistent => "Internal · Persistent",
            Self::SdCardGlData => "SD Card · GL_DATA",
            Self::LiveUsbPersistent => "Live USB · Persistent",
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
                LifecycleOpKind::BootOptions => "Shift to Park for Boot Options",
                LifecycleOpKind::Uninstall => "Shift to Park to Restore Factory",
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
    BootOptions,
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
    /// True on internal Zero-SD Direct-IBC installs.
    pub direct_ibc_installed: bool,
    /// True when booted from a live USB stick in RAM-only Try mode (`MzdFlags::LIVE_USB`, bit 21).
    pub live_usb_try: bool,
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
            live_usb_try: false,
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
            live_usb_try: false,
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

/// Split `(raw_name, raw_version)` into clean `(display_name, inline_version)` parts:
/// - Empty name falls back to `"<unnamed>"`.
/// - When `raw_version` is non-empty and `raw_name` already ends with `" <raw_version>"` (or equals
///   `raw_version`), avoids duplicating the version string.
/// - When `raw_version` is empty and `raw_name` ends with a trailing version token (`" <digit...>"`
///   or `" v<digit...>"`, matching `mzd-boot`), splits it into `inline_version` for subtle styling.
pub fn split_os_name_version<'a>(raw_name: &'a str, raw_version: &'a str) -> (&'a str, &'a str) {
    let name = raw_name.trim();
    let ver = raw_version.trim();
    if name.is_empty() {
        return ("<unnamed>", ver);
    }
    if !ver.is_empty() {
        if name == ver {
            return (name, "");
        }
        if let Some(stripped) = name.strip_suffix(ver) {
            let trimmed = stripped.trim_end();
            if !trimmed.is_empty() && stripped.len() > trimmed.len() {
                return (trimmed, ver);
            }
        }
        return (name, ver);
    }
    if let Some((head, tail)) = name.rsplit_once(' ') {
        let head = head.trim_end();
        let bytes = tail.as_bytes();
        let looks_like_ver = !bytes.is_empty()
            && (bytes[0].is_ascii_digit()
                || (bytes.len() >= 2 && bytes[0] == b'v' && bytes[1].is_ascii_digit()));
        if !head.is_empty() && looks_like_ver {
            return (head, tail);
        }
    }
    (name, "")
}

/// Zero-allocation verified USB OS bundle descriptor from `EvtUsbBundleReady` (`0x0015`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UsbOsBundleUi {
    /// Human-readable combined label (`"<Name> <Version>"`, `"<Name>"`, or `"<unnamed>"`).
    pub label: StackStr<48>,
    /// Short OS display name (`"<Name>"` or `"<unnamed>"`).
    pub name: StackStr<32>,
    /// Optional subtle inline version (`""` when omitted).
    pub version: StackStr<24>,
    /// Stable bundle identity (SHA-256 or path+label fallback) so dismissing one stick stays
    /// dismissed until unplugged (`present == false`) or swapped for a distinct bundle.
    pub fingerprint: StackStr<64>,
    /// True when permanent eMMC installation (`Install` action) is supported by this bundle.
    pub can_install: bool,
}

impl UsbOsBundleUi {
    pub fn new(raw_name: &str, raw_version: &str, fingerprint: &str, can_install: bool) -> Self {
        let (safe_name, safe_ver) = split_os_name_version(raw_name, raw_version);
        let mut label = StackStr::<48>::from_str_trunc(safe_name);
        if !safe_ver.is_empty() {
            use core::fmt::Write as _;
            let _ = write!(label, " ");
            for ch in safe_ver.chars() {
                let mut tmp = [0u8; 4];
                if label.write_str(ch.encode_utf8(&mut tmp)).is_err() {
                    break;
                }
            }
        }
        let fp_trim = fingerprint.trim();
        let safe_fp = if fp_trim.is_empty() {
            label.as_str()
        } else {
            fp_trim
        };
        Self {
            label,
            name: StackStr::from_str_trunc(safe_name),
            version: StackStr::from_str_trunc(safe_ver),
            fingerprint: StackStr::from_str_trunc(safe_fp),
            can_install,
        }
    }
}

/// Reusable Zero-Box Focus Confirmation Overlay (`#28`, `#29`).
/// Always preempted unconditionally at 0 ms by FMVSS 111 Reverse!
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfirmKind {
    /// 6-digit Bluetooth SSP numeric comparison (`"482  910"`). Default focus: Right (`"Pair"`).
    SspPasskey {
        passkey: u32,
        device_name: StackStr<32>,
    },
    /// One-shot safety confirmation for `Return to Mazda Connect` (Live-USB) / `Reboot to Stock Mazda`. Default focus: Left (`"Cancel"`).
    RebootToStock,
    /// 2-step safety confirmation for `Clear All Pairings`. Default focus: Left (`"Cancel"`).
    ClearPairings,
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
    /// Native single-screen Kodo USB modal (`GUEST_CAP_BOOT_UI` + `EvtUsbBundleReady`, `0x0015`).
    /// Title: `"<Name> <Version> on USB"` / `"<unnamed> on USB"`.
    /// Actions: `Cancel` (focused default, idx 0) · `Try` (idx 1) [· `Install` (idx 2, if `can_install`)].
    /// Selecting `Install` hands off directly to standalone `mzd-boot`'s confirmation screen.
    UsbOsBundlePrompt { bundle: UsbOsBundleUi },
    /// Parked-only confirmation for Vehicle Economy / Maintenance resets (`CmdMaintenanceAction`, Wave 29).
    /// Actions: `Cancel` (focused default, idx 0) · `Reset` (idx 1).
    MaintenanceReset {
        action: MaintenanceAction,
        title: &'static str,
        detail: &'static str,
    },
}

impl ConfirmKind {
    /// Number of vertical action stops rendered by this confirmation overlay (`2` or `3`).
    pub const fn action_count(self) -> u8 {
        match self {
            Self::UsbOsBundlePrompt { bundle } if bundle.can_install => 3,
            _ => 2,
        }
    }

    /// Default focused action index when the overlay opens (`0` = leftmost `Cancel`, `1` = `Pair`).
    pub const fn default_focus_idx(self) -> u8 {
        match self {
            Self::SspPasskey { .. } => 1,
            _ => 0,
        }
    }

    /// Default action focus when the overlay opens (`true` = Right/second action, `false` = Cancel).
    pub const fn default_focus_right(self) -> bool {
        self.default_focus_idx() > 0
    }

    /// True ONLY when action `idx` is destructive (shifts the unclipped Kodo Luminous Beam to crimson).
    pub const fn is_destructive_action(self, idx: u8) -> bool {
        matches!(self, Self::ClearPairings) && idx == 1
    }
}

/// Zero-allocation paired phone descriptor for Spatial Device Horizon & Settings -> Phones (#28).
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
    BootOptions,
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

/// Saved native Greenlight screen & Home carousel stop restored by stateful Home-Hold / Favorites
/// toggle when returning from CarPlay without clobbering Settings subpage/row or Home stop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CarPlayReturnTarget {
    pub screen: Screen,
    pub home_idx: usize,
}

impl Default for CarPlayReturnTarget {
    fn default() -> Self {
        Self {
            screen: Screen::Home,
            home_idx: 0,
        }
    }
}

/// All inputs entering the Kodo state machine (hardware Commander, Touch, and Car HAL events).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum KodoInput {
    CommanderRotate(i8),
    KeyPress(HardKey),
    /// Key release edge (dispatched by Commander/button router).
    KeyRelease(HardKey),
    /// Stateful OS-switcher return from CarPlay (Long-Press Home / Favorites toggle):
    /// restores the exact saved native screen, Home stop, and Settings subpage/scroll.
    ToggleReturnFromCarPlay,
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
    ReverseCameraSignal {
        locked: bool,
        warming_up: bool,
    },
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
    /// Fork C semantic deglitched volume UI sync from `mzdd` (`EvtVolumeUi`):
    /// carries BOTH `display_stream` AND `latched_stream` plus `music_muted`, `show_overlay`,
    /// and `is_user_mute` so Nav-latched + Music-mute never jumps the slider or unmutes Music.
    VolumeUiSync {
        display_stream: AudioStream,
        latched_stream: AudioStream,
        level: u8,
        music_muted: bool,
        show_overlay: bool,
        is_user_mute: bool,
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
    /// Layer-1 `EvtUsbBundleReady` (`0x0015`) verified removable USB OS bundle presence/removal.
    UsbOsBundleChanged(Option<UsbOsBundleUi>),
    /// Live vehicle speed (`0.1 km/h`) from `/run/mzd/state.shm` / `EvtVehicle` for 0 ms motion hide.
    VehicleSpeedChanged(u16),
    /// Drive #8: Authoritative sharp CarPlay DMABUF/SHM video frame readiness (`true` ONLY once a
    /// live sharp frame is bound on GPU; drives serene blur-hold until crisp frame arrives!).
    CarPlayVideoReady(bool),
    /// Drive #8 Concept #7: Average luminance (`0..=255`) sampled from the right edge
    /// (`x=680..780, y=140..340`) of live CarPlay/Reverse video (`None` on native screens / no video)
    /// for Auto Daylight Pearl <-> Night Smoked Volume HUD adaptation (`>=168` Pearl, `<=132` Night).
    RightEdgeLuma(Option<u8>),
    /// Wave 29: Normalized i-ELOOP / fuel economy / i-stop snapshot (`EvtEnergyEconomy`, `0x001E`).
    EnergyEconomyUpdated(EnergyEconomyEvent),
    /// Wave 29: Normalized oil life / oil level / wrench snapshot (`EvtMaintenance`, `0x0021`).
    MaintenanceUpdated(MaintenanceEvent),
    /// Wave 29: Live vehicle motion & gear snapshot (`HalEvent::Vehicle`) driving wheel rotation
    /// and parked-only safety interlocks on Vehicle resets and Settings -> Vehicle rows.
    VehicleMotionUpdated {
        speed_kph_x10: u16,
        gear: VehicleGear,
        parking_brake: bool,
    },
    /// Wave 29: Live ignition state (`HalEvent::Power`) driving `"Ignition Required"` interlocks.
    IgnitionStateChanged(IgnitionState),
}

/// Zero-allocation `Copy` payload mirroring `mzd_protocol::VehicleSettingValue` for [`KodoAction`].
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
    FocusCarPlay {
        deep_link_maps: bool,
    },
    ReturnFromCarPlay,
    SetFmFrequencyKhz(u32),
    SetAudioSource(AudioSource),
    UsbSetPlaying(bool),
    UsbSelectTrack(usize),
    SetVolume {
        stream: AudioStream,
        level: u8,
        muted: bool,
    },
    SetDayMode(bool),
    SetNightTrim(i8),
    SettingChanged {
        cat_idx: usize,
        row_idx: usize,
        value: i32,
    },
    /// Issue #28: Begin bounded 120 s BlueZ Discoverable + Pairable window.
    StartBtPairing,
    /// Issue #28: Immediately turn BlueZ Discoverable + Pairable OFF (WL1285Q coex #11).
    /// `expired == true` indicates the 120 s timed window elapsed naturally.
    CancelBtPairing {
        expired: bool,
    },
    /// Issue #28: Request connection to paired phone index `idx` (auto-disconnecting any active other phone).
    ConnectPairedDevice(usize),
    /// Drive #8: Disconnect active session for paired phone `index` (verified by `name`) without
    /// removing its Bluetooth bond or shrinking persistent vaults (`clear_bt_last: false`).
    DisconnectPairedDevice {
        index: usize,
        name: StackStr<32>,
    },
    /// Drive #5: Cancel an in-flight Bluetooth/CarPlay connection attempt from the paired list.
    CancelBtConnect,
    /// Drive #8: Instant 1-push removal of paired phone `index` (with target `name` guard so async
    /// same-frame list reorders fail closed and never delete the wrong phone).
    ForgetPairedDevice {
        index: usize,
        name: StackStr<32>,
    },
    /// Issue #28: Driver accepted or rejected 6-digit Bluetooth SSP confirmation.
    RespondSspConfirm {
        accepted: bool,
    },
    /// Issue #28: Driver tapped `"Retry CarPlay"` on Mode 3 fault screen.
    RetryCarPlay,
    /// Issue #29: Driver confirmed 2-step `"Reboot to Stock Mazda"` (`greenlight-boot skip-once` + reboot).
    RequestRebootToStock,
    /// Issue #29: Driver confirmed 2-step `"Clear All Pairings"` (wipe BlueZ + HomeKit vaults).
    RequestClearPairings,
    /// Issue #31 Track 3: Driver adjusted a verified `VBS_AM` amplifier / Bose EQ control.
    SetAudioEq {
        param: AudioEqParam,
        value: i8,
    },
    /// Issue #31 Track 3: Driver adjusted a verified OEM BCM or ADD HUD vehicle setting.
    SetVehicleSetting {
        key: VehicleSettingKey,
        value: KodoSettingValue,
    },
    /// Issue #31 Track 3: Driver adjusted verified ADD HUD brightness (`0..=100%`).
    SetHudBrightness {
        percent: u8,
    },
    /// Driver selected `Boot Options…` in Settings -> System (hands off directly to standalone `mzd-boot`).
    RequestEnterBootMenu,
    /// Issue #55: Driver confirmed verified Ed25519 USB Key Update / Reinstall.
    RequestUsbUpdate,
    /// Native Kodo USB modal (`GUEST_CAP_BOOT_UI`): driver selected `Try` or `Install` (hands off directly to `mzd-boot`).
    RequestUsbOsUpdate {
        mode: UsbUpdateMode,
    },
    /// Issue #55: Driver dismissed first-boot removable-USB notice (also auto-clears on USB unplug).
    DismissFirstBootNotice,
    /// Issue #55: Driver dismissed Step-3 fail-closed `Failed` cancel screen (`[Done]`).
    DismissLifecycleFailure,
    /// Wave 29: Driver confirmed a parked-only Maintenance or Average Fuel reset (`CmdMaintenanceAction`).
    MaintenanceAction(MaintenanceAction),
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
    Toggle {
        on: bool,
    },
    Slider {
        val: i32,
        step: i32,
        min: i32,
        max: i32,
        unit: &'static str,
        format: SliderFormat,
    },
    Cycle {
        options: &'static [&'static str],
        idx: usize,
    },
    Action {
        hint: RowText,
        action: SettingsRowAction,
    },
    Info {
        val: RowText,
    },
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
    /// Linear `0.0..=1.0` progress across the cohesive `520 ms` 4-stage First Breath reveal
    /// (`1.0` once settled; matches `wake` during ACC-OFF exhale).
    pub wake_reveal_u: f32,
    pub wake_text: f32,
    /// Issue #1 smooth night-driving compositor black scrim (`0.0..=1.0`; forced `0.0` in Reverse).
    pub night_scrim_alpha: f32,
    pub screen: Screen,
    pub prev_screen: Screen,

    pub screen_w: [f32; 3], // [home, settings, fm]
    pub maps_w: f32,
    pub vehicle_w: f32,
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
    /// During warmup the outgoing view stays 100% crisp & unblurred (0 veil, 60.0 fps!).
    pub camera_warming_up: bool,
    /// Smooth 200 ms `easeOutCubic` Reverse entry crossfade progress (`0.0 -> 1.0`) once CVBS locks.
    pub reverse_video_alpha: f32,
    /// Clean-slate Reverse exit transition phase (`Blurring` -> `HoldingCarPlay` -> `UnblurringCarPlay`/`DissolvingToNative`).
    pub reverse_exit_phase: ReverseExitPhase,
    /// Eased progress (`0.0..=1.0`) within the active [`ReverseExitPhase`].
    pub reverse_exit_progress: f32,
    /// True when Reverse should display the FMVSS 111 `"Camera Signal Unavailable"` notice.
    pub reverse_signal_unavailable: bool,
    /// True during a cold boot or watchdog respawn directly into hardware Reverse so the renderer
    /// skips Home/mist/Kawase shader compilation until Reverse exits.
    pub cold_reverse_boot: bool,
    /// True while on Reverse during warmup when the renderer must hold pure `#000000` obsidian
    /// (cold-boot Reverse OR mid-Reverse camera signal re-lock after already having live video)
    /// instead of flashing an unseen or outgoing CarPlay/Home frame.
    pub reverse_hold_black_during_warmup: bool,
    /// True once a sharp live CarPlay video frame (DMABUF/SHM) is currently bound on GPU.
    pub carplay_video_ready: bool,
    /// Outgoing native screen simultaneously receding & dissolving during unified `Greenlight -> CarPlay` entry.
    pub cp_enter_from: Option<Screen>,
    /// Destination native screen simultaneously gliding forward during symmetric `CarPlay -> Greenlight` exit.
    pub cp_exit_to: Option<Screen>,
    /// CarPlay bokeh visibility (`0.0..=1.0`) captured at the moment `Greenlight -> CarPlay` began
    /// (`1.0` from Home Stop 0, `0.0` from Settings / FM / Maps / Standby / Home Stops 1..3).
    pub cp_enter_start_bg_vis: f32,
    /// Outgoing native plane opacity during unified `Greenlight -> CarPlay` entry (`1.0 -> 0.0` over `p: 0..0.55`;
    /// holds completely crisp at `1.0` while waiting for first DMABUF IDR — zero mid-animation dim-and-pause!).
    pub cp_enter_plane_alpha: f32,
    /// CarPlay rack-focus un-blur (`0.0` = blurred 1.18x hold, `1.0` = crisp 1.00x CarPlay over `320 ms easeOutCubic`).
    pub cp_unblur: f32,
    /// True when CarPlay session is live and queued to foreground as soon as first real video IDR binds.
    pub pending_carplay_foreground: bool,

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
    pub pose_vehicle: Pose3D,
    pub pose_standby: Pose3D,

    pub focus_pos: [f32; 2],
    pub ripple: f32,
    pub cp_wave: f32,

    // Home & CarPlay Status (#28)
    pub home_idx: usize,
    pub home_scroll: f32,
    pub home_scroll_vel: f32,
    pub dot_pos: [f32; 2],    // [lead, trail]
    pub bg_weights: [f32; 5], // [carplay, fm_usb, maps, vehicle, settings]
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

    // Zero-CRUD Spatial Device Horizon, Boot Auto-Launch Latch & Inline Settings Expansion (Drive #8)
    pub boot_auto_launch_armed: bool,
    /// Wave 22B Sculpted Mazda Crest Boot Veil phase (`Inactive` once dismissed/completed).
    pub boot_veil_phase: BootVeilPhase,
    /// Elapsed reveal seconds driving the `7.2 s` traveling point-light sweep & `1.25 s/rev` spinner.
    pub boot_veil_elapsed_s: f32,
    /// Instantaneous Boot Veil opacity (`1.0` when Active, `1.0 -> 0.0` over `140 ms` exit, `0.0` Inactive).
    pub boot_veil_alpha: f32,
    /// Instantaneous Boot Veil crest scale (`1.00` when Active, `1.00 -> 0.96` over `140 ms` exit).
    pub boot_veil_scale: f32,
    /// True throughout the `320 ms` `Veil -> CarPlay` unblur (`1.12 -> 1.00`, `fade_from_dark = 1.0`)
    /// so Greenlight Home never peeks behind CarPlay after the `140 ms` crest dissolve finishes.
    pub cp_enter_from_boot_veil: bool,
    pub device_horizon_open: bool,
    pub pairing_horizon_open: bool,
    pub dive_s: f32,
    pub dev_idx: usize,
    pub dev_pos_s: f32,
    pub pairing_morph_s: f32,
    pub expanded_phone_idx: Option<usize>,
    pub phone_expand_s: f32,
    pub phone_inline_action: usize,
    pub phone_inline_action_s: f32,
    pub can_down_bump_devices: bool,
    /// Strictly one-shot hint (`"You can lock your iPhone now"`) set ONLY after a brand-new BT
    /// pairing completes and cleared immediately once CarPlay connects or the handoff hold expires.
    pub just_paired_hint: bool,

    // Reusable Zero-Box Confirmation Overlay (#28, #29, #55; 0 ms Reverse preempted!)
    pub confirm_active: Option<ConfirmKind>,
    /// Visual confirmation kind retained strictly during smooth Z-depth exhale (`confirm_w > 0.005`),
    /// always `None` at 0 ms during FMVSS 111 Reverse.
    pub confirm_visual: Option<ConfirmKind>,
    pub confirm_w: f32,
    pub confirm_focus_right: bool,
    pub confirm_focus_idx: u8,
    pub confirm_focus_y: f32,
    pub confirm_focus_vel: f32,
    pub confirm_danger: f32,
    /// Brief calm status notice (e.g. `"Shift to Park to Restore Factory"`), zero box.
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

    // Volume (Drive #8 Concept #7 Sculpted Right Crescent)
    pub vol_phase: VolHudPhase,
    pub vol_anim_t: f32,
    pub vol_alpha: f32,
    pub vol_norm: f32,
    pub vol_remembered_norm: f32,
    pub vol_energy: f32,
    pub vol_wave_pulse: f32,
    pub vol_mute_s: f32,
    pub vol_pearl_w: f32,
    pub vol_label_w: f32,
    pub vol_rgb: [f32; 3],
    pub vol_stream: AudioStream,
    pub vol_level: u8,
    pub vol_muted: bool,
    /// Authoritative Music-stream mute state (always honest even while the Volume HUD is latched
    /// on `Nav` or `Phone`, allowing Kodo to display a subtle Music-muted badge under the Nav/Phone
    /// icon without ever switching the slider away from the latched stream!).
    pub music_muted: bool,
    pub vol_impulse: f32,
    pub active_call_secs: Option<u32>,

    // Offline Vector Maps (#24)
    pub map: MapFrameState,

    // Native 3-Tab Kodo Vehicle App (Wave 29: i-ELOOP / Economy / Maintenance)
    pub vehicle_tab: VehicleTab,
    pub vehicle_zone: VehicleZone,
    pub vehicle_action_idx: usize,
    pub vehicle_tab_x: f32,
    pub vehicle_cap_s: f32,
    pub vehicle_regen_glow: f32,
    pub vehicle_supply_glow: f32,
    pub vehicle_tel: KodoVehicleTelemetry,
    pub vehicle_imperial: bool,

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
            wake_reveal_u: 1.0,
            wake_text: 1.0,
            night_scrim_alpha: 0.0,
            screen: Screen::Home,
            prev_screen: Screen::Home,
            screen_w: [1.0, 0.0, 0.0],
            maps_w: 0.0,
            vehicle_w: 0.0,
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
            reverse_exit_phase: ReverseExitPhase::Idle,
            reverse_exit_progress: 0.0,
            reverse_signal_unavailable: false,
            cold_reverse_boot: false,
            reverse_hold_black_during_warmup: false,
            carplay_video_ready: true,
            cp_enter_from: None,
            cp_exit_to: None,
            cp_enter_start_bg_vis: 0.0,
            cp_enter_plane_alpha: 0.0,
            cp_unblur: 0.0,
            pending_carplay_foreground: false,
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
            pose_vehicle: Pose3D::default(),
            pose_standby: Pose3D::default(),
            focus_pos: [400.0, 236.0],
            ripple: 0.0,
            cp_wave: 2.0,
            home_idx: 0,
            home_scroll: 0.0,
            home_scroll_vel: 0.0,
            dot_pos: [0.0, 0.0],
            bg_weights: [1.0, 0.0, 0.0, 0.0, 0.0],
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
            boot_auto_launch_armed: true,
            boot_veil_phase: BootVeilPhase::Inactive,
            boot_veil_elapsed_s: 0.0,
            boot_veil_alpha: 0.0,
            boot_veil_scale: 1.0,
            cp_enter_from_boot_veil: false,
            device_horizon_open: false,
            pairing_horizon_open: false,
            dive_s: 0.0,
            dev_idx: 0,
            dev_pos_s: 0.0,
            pairing_morph_s: 0.0,
            expanded_phone_idx: None,
            phone_expand_s: 0.0,
            phone_inline_action: 0,
            phone_inline_action_s: 0.0,
            can_down_bump_devices: false,
            just_paired_hint: false,
            confirm_active: None,
            confirm_visual: None,
            confirm_w: 0.0,
            confirm_focus_right: false,
            confirm_focus_idx: 0,
            confirm_focus_y: 201.0,
            confirm_focus_vel: 0.0,
            confirm_danger: 0.0,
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
            vol_phase: VolHudPhase::Hidden,
            vol_anim_t: 0.0,
            vol_alpha: 0.0,
            vol_norm: 0.60,
            vol_remembered_norm: 0.60,
            vol_energy: 0.0,
            vol_wave_pulse: 0.0,
            vol_mute_s: 0.0,
            vol_pearl_w: 0.0,
            vol_label_w: 0.0,
            vol_rgb: [0.96, 0.98, 1.0],
            vol_stream: AudioStream::Music,
            vol_level: 24,
            vol_muted: false,
            music_muted: false,
            vol_impulse: 0.0,
            active_call_secs: None,
            map: MapFrameState::default(),
            vehicle_tab: VehicleTab::IEloop,
            vehicle_zone: VehicleZone::Tabs,
            vehicle_action_idx: 0,
            vehicle_tab_x: 208.0,
            vehicle_cap_s: 0.0,
            vehicle_regen_glow: 0.0,
            vehicle_supply_glow: 0.0,
            vehicle_tel: KodoVehicleTelemetry::default(),
            vehicle_imperial: true,
            clock_hour_24: 9,
            clock_min: 41,
            clock_valid: true,
            date_label: StackStr::from_str_trunc("SAT · DEC 5"),
            is_24h: false,
            outside_temp_f: Some(71),
        }
    }
}

impl KodoFrameState {
    /// True whenever the Sculpted Mazda Crest Boot Veil is visible (`Active` or `140 ms` dissolve).
    #[inline]
    pub const fn boot_veil_visible(&self) -> bool {
        !matches!(self.boot_veil_phase, BootVeilPhase::Inactive) && self.boot_veil_alpha > 0.002
    }
}
