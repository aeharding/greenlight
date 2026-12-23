//! Wave 30 Vehicle App v3.0 zero-allocation telemetry models, `0x0153` electrical state classifier,
//! zero-rounding Schmitt-deadband stability filter, 15-minute Economy Skyline ring, Recent Drives
//! history ring, and Mazda3 Maintenance schedules + cluster sync planner.

use core::fmt::Write as _;

use mzd_protocol::{
    ADAS_FAULT_ACC_FAIL, ADAS_FAULT_CAM_OVERTEMP, ADAS_FAULT_DRSS_FAIL, ADAS_FAULT_PCS_FAIL,
    ADAS_FAULT_RADAR_BLOCKED, ADAS_FAULT_SCBS_BLOCKED, ADAS_FAULT_SCBS_UNAVAIL, BODY_VALID_DOORS,
    BODY_VALID_FBCM, BODY_VALID_LIGHTS_WIPERS, BSM_RCTA_BSM_OFF, BSM_RCTA_BUZZER, BSM_RCTA_LEFT,
    BSM_RCTA_RIGHT, BodyLightingWipersEvent, DOOR_AJAR_DRIVER, DOOR_AJAR_PASSENGER,
    DOOR_AJAR_REAR_LEFT, DOOR_AJAR_REAR_RIGHT, EEM_VALID_IELOOP_BARS, EEM_VALID_IELOOP_FLOW,
    EEM_VALID_IELOOP_TOTALS, EEM_VALID_ISTOP_READINESS, EEM_VALID_ISTOP_STATE, EEM_VALID_PULSES,
    EEM_VALID_UNITS, EXT_LAMP_HEADLIGHT_FAULT, EXT_LAMP_PARK, EnergyEconomyEvent,
    ISTOP_FLAG_DENY_AC, ISTOP_FLAG_DENY_BATT, ISTOP_FLAG_LAMP_AMBER, ISTOP_FLAG_LAMP_GREEN,
    ISTOP_FLAG_PT_READY, ISTOP_FLAG_READY, IgnitionState, KEYLESS_VALID_STATUS, KeylessDriverEvent,
    MAINT_SCHED_DIST_MAX, MAINT_VALID_MAINT_WRENCH, MAINT_VALID_OIL_DTR_ACTIVE,
    MAINT_VALID_OIL_LEVEL_MONITOR, MAINT_VALID_OIL_LEVEL_SENS_WARN, MAINT_VALID_OLS_VARIANT,
    MaintenanceAction, MaintenanceEvent, OCCUPANT_CRASH_FUEL_CUTOFF, PowertrainTelemetry,
    SAFETY_VALID_BSM, SAFETY_VALID_CCM, SAFETY_VALID_DSC, SAFETY_VALID_RCM, SAFETY_VALID_SCBS,
    SAFETY_VALID_SMARTBRAKE, SAFETY_VALID_TPMS, SafetyAdasEvent, TURN_HAZARD_LEFT,
    TURN_HAZARD_RIGHT, VehicleGear, VehicleSettingKey,
};

use super::data::{KodoVehicleState, StackStr};
use super::types::OilLevelTone;

/// Conversion factor: `1 statute mile = 1.609344 km`.
pub const KM_PER_MILE: f32 = 1.609_344;
/// Exact conversion constant between US MPG and L/100km (`235.214583`).
pub const US_MPG_L100_FACTOR: f32 = 235.214_58;
/// Exact conversion constant between UK (Imperial) MPG and L/100km (`282.480936`).
pub const UK_MPG_L100_FACTOR: f32 = 282.480_93;

/// Fixed-capacity 15-minute Economy Skyline ring length.
pub const SKYLINE_BUCKET_COUNT: usize = 15;
/// Fixed-capacity Recent Drives history ring length.
pub const RECENT_DRIVES_MAX: usize = 6;
/// Number of Mazda3 Maintenance services tracked in Concept C (`Oil`, `Tires`, `Scheduled`).
pub const MAINT_SERVICE_COUNT: usize = 3;

/// Sub-state when the Mazda i-ELOOP Direct-Connect Bypass Relay (`0x0153`) routes alternator
/// power directly to the 12 V cabin bus around the EDLC capacitor.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Direct12vSub {
    /// Normal warm direct-12 V operation (capacitor empty/resting, bypass relay closed).
    #[default]
    Normal,
    /// DC-DC converter offline / cold-soak standby (`DcdcCtlStrt == 0` or forced termination).
    DcDcStandby,
    /// Alternator/DC-DC holding 12 V battery recovery voltage cap (`DcdcSocChrgOver_U_Rq == 17`).
    Charging12V,
}

/// Authoritative 4-state i-ELOOP electrical topology derived from `0x0153` (`CAN 0x20A`) +
/// `0x0147`/`0x0149`/`0x0112`/`0x015B`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum IeloopElectricalState {
    /// Active deceleration regeneration (`ALT -> Cap` charging at up to 25 V).
    Regenerating,
    /// EDLC capacitor actively powering cabin 12 V loads via DC-DC (`Cap -> Cabin`, bypass open).
    CapacitorSupply,
    /// Alternator powering cabin 12 V bus directly via closed bypass relay (`ALT -> Cabin` arc).
    Direct12V(Direct12vSub),
    /// Ignition OFF/ACC or engine stopped (`0 RPM` / unobserved telemetry).
    #[default]
    EngineOff,
}

/// Fuel economy display unit honoring BCM `DistanceUnitMiles` + `0x0124` `fuel_unit_cfg`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FuelEconomyUnit {
    #[default]
    MpgUs,
    LPer100Km,
    KmPerL,
    MpgUk,
}

impl FuelEconomyUnit {
    #[inline]
    pub const fn label(self) -> &'static str {
        match self {
            Self::MpgUs | Self::MpgUk => "MPG",
            Self::LPer100Km => "L/100km",
            Self::KmPerL => "km/L",
        }
    }

    #[inline]
    pub const fn ribbon_max(self) -> f32 {
        match self {
            Self::MpgUs | Self::MpgUk => 60.0,
            Self::LPer100Km => 20.0,
            Self::KmPerL => 25.0,
        }
    }

    #[inline]
    pub const fn ticks(self) -> [&'static str; 3] {
        match self {
            Self::MpgUs | Self::MpgUk => ["0", "30", "60+"],
            Self::LPer100Km => ["0", "10", "20+"],
            Self::KmPerL => ["0", "12", "25+"],
        }
    }

    /// True when larger numbers mean better efficiency (`MPG` / `km/L`), false for `L/100km`.
    #[inline]
    pub const fn higher_is_better(self) -> bool {
        !matches!(self, Self::LPer100Km)
    }

    /// Convert canonical `L/100km` to this display unit (returns `None` for invalid/zero rates).
    #[inline]
    pub fn from_l_per_100km(self, l_per_100km: f32) -> Option<f32> {
        if !l_per_100km.is_finite() || l_per_100km <= 0.01 {
            return None;
        }
        Some(match self {
            Self::MpgUs => US_MPG_L100_FACTOR / l_per_100km,
            Self::MpgUk => UK_MPG_L100_FACTOR / l_per_100km,
            Self::KmPerL => 100.0 / l_per_100km,
            Self::LPer100Km => l_per_100km,
        })
    }
}

/// Active lower-stage view inside the Wave 30 `Economy` tab (`15-Min Skyline` vs `Recent Drives`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum EconomyChartView {
    #[default]
    Skyline15Min,
    RecentDrives,
}

/// Single channel of the zero-rounding Schmitt-deadband + 60 fps glide stability filter.
///
/// Never rounds values to coarse 5 W / 10 W / 5% steps: suppresses 1–2 LSB sensor jitter via
/// deadband hysteresis while converging to the exact sustained raw reading after `dwell_s` so
/// there is zero permanent quantization bias.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StabilizedChannel {
    initialized: bool,
    committed: f32,
    display: f32,
    pending_s: f32,
    pending_sign: i8,
}

impl StabilizedChannel {
    #[inline]
    pub const fn new() -> Self {
        Self {
            initialized: false,
            committed: 0.0,
            display: 0.0,
            pending_s: 0.0,
            pending_sign: 0,
        }
    }

    #[inline]
    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    #[inline]
    pub fn display(&self) -> Option<f32> {
        self.initialized.then_some(self.display)
    }

    #[inline]
    pub fn committed(&self) -> Option<f32> {
        self.initialized.then_some(self.committed)
    }

    #[inline]
    pub fn snap(&mut self, val: f32) {
        if !val.is_finite() {
            return;
        }
        self.initialized = true;
        self.committed = val;
        self.display = val;
        self.pending_s = 0.0;
        self.pending_sign = 0;
    }

    #[inline]
    pub fn clear(&mut self) {
        *self = Self::new();
    }

    /// Update channel with raw reading using Schmitt deadband `deadband`, sustained-offset
    /// convergence `(min_drift, dwell_s)`, and exponential 60 fps glide rate `glide_hz`.
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        raw: f32,
        dt: f32,
        deadband: f32,
        min_drift: f32,
        dwell_s: f32,
        glide_hz: f32,
        endpoint_latch: Option<(f32, f32, f32)>, // (lo, hi, latch_margin)
        snap_zero_immediately: bool,
    ) {
        if !raw.is_finite() {
            return;
        }
        if !self.initialized {
            self.snap(raw);
            return;
        }
        if snap_zero_immediately && raw <= 0.0 {
            self.committed = 0.0;
            self.display = 0.0;
            self.pending_s = 0.0;
            self.pending_sign = 0;
            return;
        }

        let delta = raw - self.committed;
        let abs_d = delta.abs();

        // Optional endpoint latch (e.g., 0% and 100% cap SOC require >= 2.0% departure to unlatch).
        let locked_at_endpoint = if let Some((lo, hi, margin)) = endpoint_latch {
            ((self.committed <= lo + 0.05) && (raw - lo) < margin)
                || ((self.committed >= hi - 0.05) && (hi - raw) < margin)
        } else {
            false
        };

        if locked_at_endpoint {
            self.pending_s = 0.0;
            self.pending_sign = 0;
        } else if abs_d > deadband {
            self.committed = raw;
            self.pending_s = 0.0;
            self.pending_sign = 0;
        } else if abs_d >= min_drift {
            let sign = if delta > 0.0 { 1 } else { -1 };
            if sign == self.pending_sign {
                self.pending_s += dt;
                if self.pending_s >= dwell_s {
                    self.committed = raw;
                    self.pending_s = 0.0;
                    self.pending_sign = 0;
                }
            } else {
                self.pending_sign = sign;
                self.pending_s = dt;
            }
        } else {
            self.pending_s = 0.0;
            self.pending_sign = 0;
        }

        let alpha = 1.0 - (-glide_hz * dt).exp();
        self.display += (self.committed - self.display) * alpha;
        if (self.committed - self.display).abs() < 0.015 {
            self.display = self.committed;
        }
    }
}

/// Complete Wave 30 zero-rounding numeric stability filter for i-ELOOP readouts.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DisplayStabilityFilter {
    pub load_w: StabilizedChannel,
    pub cap_pct: StabilizedChannel,
    pub bus_v: StabilizedChannel,
    pub cap_v: StabilizedChannel,
    pub regen_w: StabilizedChannel,
}

impl DisplayStabilityFilter {
    /// Step all 5 i-ELOOP numeric stability channels at 60 fps (`dt` seconds).
    pub fn step(
        &mut self,
        dt: f32,
        load_w: Option<u16>,
        cap_pct: Option<f32>,
        bus_v: Option<f32>,
        cap_v: Option<f32>,
        regen_w: Option<u16>,
    ) {
        let dt = dt.clamp(0.0, 0.1);
        match load_w {
            Some(w) => self
                .load_w
                .update(f32::from(w), dt, 3.0, 0.8, 0.45, 8.0, None, false),
            None => self.load_w.clear(),
        }
        match cap_pct {
            Some(p) => self.cap_pct.update(
                p.clamp(0.0, 100.0),
                dt,
                1.5,
                0.5,
                0.45,
                6.0,
                Some((0.0, 100.0, 2.0)),
                false,
            ),
            None => self.cap_pct.clear(),
        }
        match bus_v {
            Some(v) => self.bus_v.update(v, dt, 0.06, 0.02, 0.45, 7.0, None, false),
            None => self.bus_v.clear(),
        }
        match cap_v {
            Some(v) => self.cap_v.update(v, dt, 0.06, 0.02, 0.45, 7.0, None, false),
            None => self.cap_v.clear(),
        }
        match regen_w {
            Some(w) => self
                .regen_w
                .update(f32::from(w), dt, 15.0, 4.0, 0.35, 12.0, None, true),
            None => self.regen_w.clear(),
        }
    }

    /// Snap all channels cleanly to immediate raw telemetry (used for deterministic previews & tests).
    pub fn snap_all(
        &mut self,
        load_w: Option<u16>,
        cap_pct: Option<f32>,
        bus_v: Option<f32>,
        cap_v: Option<f32>,
        regen_w: Option<u16>,
    ) {
        match load_w {
            Some(w) => self.load_w.snap(f32::from(w)),
            None => self.load_w.clear(),
        }
        match cap_pct {
            Some(p) => self.cap_pct.snap(p.clamp(0.0, 100.0)),
            None => self.cap_pct.clear(),
        }
        match bus_v {
            Some(v) => self.bus_v.snap(v),
            None => self.bus_v.clear(),
        }
        match cap_v {
            Some(v) => self.cap_v.snap(v),
            None => self.cap_v.clear(),
        }
        match regen_w {
            Some(w) => self.regen_w.snap(f32::from(w)),
            None => self.regen_w.clear(),
        }
    }

    #[inline]
    pub fn display_load_w(&self) -> Option<u16> {
        self.load_w.display().map(|v| v.round().max(0.0) as u16)
    }

    #[inline]
    pub fn display_cap_pct(&self) -> Option<u8> {
        self.cap_pct
            .display()
            .map(|v| v.round().clamp(0.0, 100.0) as u8)
    }

    #[inline]
    pub fn display_cap_frac(&self) -> Option<f32> {
        self.cap_pct.display().map(|v| (v / 100.0).clamp(0.0, 1.0))
    }

    #[inline]
    pub fn display_bus_v(&self) -> Option<f32> {
        self.bus_v.display()
    }

    #[inline]
    pub fn display_cap_v(&self) -> Option<f32> {
        self.cap_v.display()
    }

    #[inline]
    pub fn display_regen_w(&self) -> Option<u16> {
        self.regen_w.display().map(|v| v.round().max(0.0) as u16)
    }
}

/// One 1-minute bucket inside the Economy 15-Minute Skyline (`v3.0`, zero heap allocations).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SkylineBucket {
    pub valid: bool,
    /// Canonical fuel consumption for this minute in `L/100km`.
    pub l_per_100km: f32,
    /// True when i-ELOOP regenerated meaningful energy during this minute (renders cyan crest jewel).
    pub had_ieloop_harvest: bool,
}

/// Zero-allocation 15-minute live Economy Skyline ring + instant fuel economy & DFCO fuel-cut tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EconomySkylineRing {
    pub buckets: [SkylineBucket; SKYLINE_BUCKET_COUNT],
    pub len: usize,
    /// Current minute-in-progress elapsed seconds (`0.0..60.0`).
    pub bucket_elapsed_s: f32,
    pub bucket_dist_km: f32,
    pub bucket_fuel_l: f32,
    pub bucket_regen_wh: f32,
    /// Sliding ~1 s window accumulators for smooth instant fuel economy & DFCO coast detection.
    pub inst_elapsed_s: f32,
    pub inst_dist_km: f32,
    pub inst_fuel_l: f32,
    pub instant_l_per_100km: Option<f32>,
    pub instant_is_dfco: bool,
    pub dfco_hold_s: f32,
    last_odo_pulse: Option<u32>,
    last_fuel_pulse: Option<u32>,
}

impl Default for EconomySkylineRing {
    fn default() -> Self {
        Self {
            buckets: [SkylineBucket::default(); SKYLINE_BUCKET_COUNT],
            len: 0,
            bucket_elapsed_s: 0.0,
            bucket_dist_km: 0.0,
            bucket_fuel_l: 0.0,
            bucket_regen_wh: 0.0,
            inst_elapsed_s: 0.0,
            inst_dist_km: 0.0,
            inst_fuel_l: 0.0,
            instant_l_per_100km: None,
            instant_is_dfco: false,
            dfco_hold_s: 0.0,
            last_odo_pulse: None,
            last_fuel_pulse: None,
        }
    }
}

impl EconomySkylineRing {
    /// Push a completed 1-minute bucket, shifting older samples left when full (zero alloc).
    pub fn push_bucket(&mut self, bucket: SkylineBucket) {
        if self.len < SKYLINE_BUCKET_COUNT {
            self.buckets[self.len] = bucket;
            self.len += 1;
        } else {
            self.buckets.copy_within(1..SKYLINE_BUCKET_COUNT, 0);
            self.buckets[SKYLINE_BUCKET_COUNT - 1] = bucket;
        }
    }

    /// Integrate unwrapped `0x0107` odometer & fuel pulses into the instant and 1-minute buckets.
    pub fn ingest_pulses(&mut self, eco: &EnergyEconomyEvent) {
        if (eco.valid_mask & EEM_VALID_PULSES) == 0 {
            return;
        }
        let d_odo = match self.last_odo_pulse {
            Some(prev) if eco.odo_pulse_total >= prev => eco.odo_pulse_total - prev,
            _ => 0,
        };
        let d_fuel = match self.last_fuel_pulse {
            Some(prev) if eco.fuel_pulse_total >= prev => eco.fuel_pulse_total - prev,
            _ => 0,
        };
        self.last_odo_pulse = Some(eco.odo_pulse_total);
        self.last_fuel_pulse = Some(eco.fuel_pulse_total);

        // Reject single-step glitch spikes (> 50 m or > 0.2 L in one pulse packet).
        if d_odo <= 250 {
            let km = (d_odo as f32) * 0.0002;
            self.bucket_dist_km += km;
            self.inst_dist_km += km;
        }
        if d_fuel <= 1_000 {
            let l = (d_fuel as f32) * 0.0002;
            self.bucket_fuel_l += l;
            self.inst_fuel_l += l;
        }
    }

    /// Advance 1-second instant economy / DFCO coast detection and 60-second skyline bucketing.
    pub fn step(
        &mut self,
        dt: f32,
        speed_kph_x10: u16,
        regen_w: Option<u16>,
        pt: &PowertrainTelemetry,
        eco: &EnergyEconomyEvent,
    ) {
        let dt = dt.clamp(0.0, 0.1);
        if let Some(rw) = regen_w
            && rw > 0
        {
            self.bucket_regen_wh += (f32::from(rw) * dt) / 3600.0;
        }

        // Instantaneous DFCO (deceleration fuel-cut coast) detection:
        // Moving >= 10 km/h with engine spinning (> 500 RPM or unknown) and real `0x0107`
        // zero-fuel-pulse distance (`dist >= 0.002 km` and `fuel <= 0.000_05 L`).
        // NOTE: Do NOT use `0x0149 svd_fuel_rate_raw` — that field is `SvdFuelRate_D_Actl`
        // (fuel saved by i-stop/i-ELOOP in 8 nL/s), NOT fuel injection rate!
        let moving_fast = speed_kph_x10 >= 100 || pt.pcm_speed_kph_x100.is_some_and(|s| s >= 1_000);
        let engine_running = pt.engine_rpm.is_none_or(|r| r >= 500);
        let zero_pedal = pt.accel_pedal_raw == Some(0);

        self.inst_elapsed_s += dt;
        if self.inst_elapsed_s >= 1.0 {
            let dist = self.inst_dist_km;
            let fuel = self.inst_fuel_l;
            if !moving_fast {
                self.instant_is_dfco = false;
                self.dfco_hold_s = 0.0;
                self.instant_l_per_100km = None;
            } else if engine_running && dist >= 0.002 && fuel <= 0.000_05 {
                self.dfco_hold_s = (self.dfco_hold_s + self.inst_elapsed_s).min(10.0);
                self.instant_is_dfco = true;
                self.instant_l_per_100km = Some(0.0);
            } else if dist >= 0.002 && fuel > 0.000_05 {
                let raw_l100 = ((fuel / dist) * 100.0).clamp(0.5, 60.0);
                self.instant_is_dfco = false;
                self.dfco_hold_s = 0.0;
                self.instant_l_per_100km = Some(match self.instant_l_per_100km {
                    Some(prev) if prev > 0.1 => prev * 0.45 + raw_l100 * 0.55,
                    _ => raw_l100,
                });
            }
            self.inst_elapsed_s = 0.0;
            self.inst_dist_km = 0.0;
            self.inst_fuel_l = 0.0;
        } else if moving_fast
            && engine_running
            && zero_pedal
            && self.inst_dist_km >= 0.002
            && self.inst_fuel_l <= 0.000_05
        {
            self.dfco_hold_s = (self.dfco_hold_s + dt).min(10.0);
            if self.dfco_hold_s >= 0.45 {
                self.instant_is_dfco = true;
                self.instant_l_per_100km = Some(0.0);
            }
        } else if !moving_fast || self.inst_fuel_l > 0.000_05 {
            self.dfco_hold_s = 0.0;
            if !moving_fast {
                self.instant_is_dfco = false;
            }
        }

        // Advance 1-minute Skyline bucket whenever vehicle has valid pulse telemetry.
        if (eco.valid_mask & EEM_VALID_PULSES) != 0 {
            self.bucket_elapsed_s += dt;
            if self.bucket_elapsed_s >= 60.0 {
                let bucket = if self.bucket_dist_km >= 0.05 && self.bucket_fuel_l > 0.0005 {
                    SkylineBucket {
                        valid: true,
                        l_per_100km: ((self.bucket_fuel_l / self.bucket_dist_km) * 100.0)
                            .clamp(1.0, 50.0),
                        had_ieloop_harvest: self.bucket_regen_wh >= 0.15,
                    }
                } else if self.bucket_dist_km >= 0.05 && self.bucket_fuel_l <= 0.0005 {
                    // Sustained downhill DFCO coast minute -> clamp to high efficiency floor
                    SkylineBucket {
                        valid: true,
                        l_per_100km: 3.9, // ~60 MPG
                        had_ieloop_harvest: self.bucket_regen_wh >= 0.10,
                    }
                } else {
                    SkylineBucket {
                        valid: false,
                        l_per_100km: 0.0,
                        had_ieloop_harvest: false,
                    }
                };
                if bucket.valid {
                    self.push_bucket(bucket);
                }
                self.bucket_elapsed_s = 0.0;
                self.bucket_dist_km = 0.0;
                self.bucket_fuel_l = 0.0;
                self.bucket_regen_wh = 0.0;
            }
        }
    }

    /// Clear live skyline history (e.g., on confirmed `Reset Average Fuel`).
    pub fn reset(&mut self) {
        let last_odo = self.last_odo_pulse;
        let last_fuel = self.last_fuel_pulse;
        *self = Self::default();
        self.last_odo_pulse = last_odo;
        self.last_fuel_pulse = last_fuel;
    }

    /// Current live in-progress minute reading (if >= 0.03 km driven so far in this minute).
    pub fn live_bucket(&self) -> Option<SkylineBucket> {
        if self.bucket_dist_km >= 0.03 && self.bucket_fuel_l > 0.0003 {
            Some(SkylineBucket {
                valid: true,
                l_per_100km: ((self.bucket_fuel_l / self.bucket_dist_km) * 100.0).clamp(1.0, 50.0),
                had_ieloop_harvest: self.bucket_regen_wh >= 0.15,
            })
        } else {
            None
        }
    }

    /// Seed synthetic buckets cleanly for offline GPU preview captures & unit tests.
    pub fn seed_mpg_samples(&mut self, mpg_values: &[f32], harvest_flags: &[bool]) {
        self.len = 0;
        for (i, &mpg) in mpg_values.iter().take(SKYLINE_BUCKET_COUNT).enumerate() {
            if mpg > 0.5 {
                let harvest = harvest_flags.get(i).copied().unwrap_or(false);
                self.push_bucket(SkylineBucket {
                    valid: true,
                    l_per_100km: US_MPG_L100_FACTOR / mpg,
                    had_ieloop_harvest: harvest,
                });
            }
        }
    }
}

/// One persisted prior-drive economy record inside [`RecentDrivesRing`] (zero heap allocations).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RecentDriveEntry {
    /// Canonical drive average fuel consumption in `L/100km`.
    pub l_per_100km: f32,
    /// Completed drive distance in km (`>= 1.0 km` to record).
    pub dist_km: f32,
    /// UTC epoch day (`unix_s / 86400`), or `0` if wall clock was unsynced.
    pub utc_day: u32,
}

/// Zero-allocation ring of up to 6 persisted recent drive averages (`v3.0` Recent Drives pillars).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RecentDrivesRing {
    pub entries: [RecentDriveEntry; RECENT_DRIVES_MAX],
    pub len: usize,
}

impl RecentDrivesRing {
    pub fn push(&mut self, entry: RecentDriveEntry) {
        if !entry.l_per_100km.is_finite()
            || entry.l_per_100km <= 0.1
            || !entry.dist_km.is_finite()
            || entry.dist_km < 1.0
        {
            return;
        }
        if self.len < RECENT_DRIVES_MAX {
            self.entries[self.len] = entry;
            self.len += 1;
        } else {
            self.entries.copy_within(1..RECENT_DRIVES_MAX, 0);
            self.entries[RECENT_DRIVES_MAX - 1] = entry;
        }
    }

    pub fn set_from_slice(&mut self, src: &[RecentDriveEntry]) {
        self.len = 0;
        for &e in src.iter().rev().take(RECENT_DRIVES_MAX).rev() {
            self.push(e);
        }
    }

    pub fn as_slice(&self) -> &[RecentDriveEntry] {
        &self.entries[..self.len]
    }
}

/// One of the 3 canonical Mazda3 Maintenance services rendered in Concept C.
#[repr(u8)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum MaintenanceServiceId {
    #[default]
    Oil = 0,
    Tires = 1,
    Scheduled = 2,
}

impl MaintenanceServiceId {
    pub const ALL: [Self; MAINT_SERVICE_COUNT] = [Self::Oil, Self::Tires, Self::Scheduled];

    #[inline]
    pub const fn index(self) -> usize {
        self as usize
    }

    #[inline]
    pub const fn from_index(idx: usize) -> Self {
        match idx {
            0 => Self::Oil,
            1 => Self::Tires,
            _ => Self::Scheduled,
        }
    }

    #[inline]
    pub const fn title(self) -> &'static str {
        match self {
            Self::Oil => "Oil Change",
            Self::Tires => "Tire Rotation",
            Self::Scheduled => "Scheduled",
        }
    }

    #[inline]
    pub const fn reset_label(self) -> &'static str {
        match self {
            Self::Oil => "Reset Oil Change",
            Self::Tires => "Reset Tire Rotation",
            Self::Scheduled => "Reset Scheduled",
        }
    }
}

/// Semantic health status for a Mazda3 Maintenance service row & top-down chassis highlight.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum MaintenanceHealth {
    #[default]
    Off,
    Ok,
    DueSoon,
    Overdue,
}

/// Interactive row inside Concept C's inline Maintenance drill-down editor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaintenanceEditRowKind {
    ToggleEnabled,
    CycleOilMode,
    DistanceSlider,
    TimeSlider,
    ResetAction,
}

/// Single persisted maintenance interval & baseline record (zero heap allocations, `Copy`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MaintenanceScheduleSlot {
    pub enabled: bool,
    /// Interval distance in kilometers (`1_000..=30_000`; default `8_047` ≈ `5,000 mi`).
    pub interval_km: u32,
    /// Interval duration in months (`0` = distance-only, e.g. Tire Rotation; `1..=36` otherwise).
    pub interval_months: u8,
    /// Odometer reading (km) when this service was last reset or auto-seeded.
    pub last_reset_odo_km: Option<u32>,
    /// UTC epoch day (`unix_s / 86400`) when this service was last reset or auto-seeded.
    pub last_reset_utc_day: Option<u32>,
}

impl MaintenanceScheduleSlot {
    pub const MIN_KM: u32 = 1_000;
    pub const MAX_KM: u32 = 30_000;
    pub const MIN_MONTHS: u8 = 1;
    pub const MAX_MONTHS: u8 = 36;

    pub fn sanitize(&mut self, allow_time: bool) {
        self.interval_km = self.interval_km.clamp(Self::MIN_KM, Self::MAX_KM);
        if allow_time {
            self.interval_months = self
                .interval_months
                .clamp(Self::MIN_MONTHS, Self::MAX_MONTHS);
        } else {
            self.interval_months = 0;
        }
    }

    /// Remaining distance in km (negative when overdue), or `None` if odometer/baseline unobserved.
    #[inline]
    pub fn remaining_km(&self, cur_odo_km: Option<u32>) -> Option<i32> {
        let cur = cur_odo_km?;
        let base = self.last_reset_odo_km?;
        let target = i64::from(base) + i64::from(self.interval_km);
        let diff = target - i64::from(cur);
        Some(diff.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32)
    }

    /// Remaining days until due (negative when overdue), or `None` if distance-only or clock unobserved.
    #[inline]
    pub fn remaining_days(&self, cur_utc_day: Option<u32>) -> Option<i32> {
        if self.interval_months == 0 {
            return None;
        }
        let cur = cur_utc_day?;
        let base = self.last_reset_utc_day?;
        let target = i64::from(base) + i64::from(self.interval_months) * 30;
        let diff = target - i64::from(cur);
        Some(diff.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32)
    }
}

/// Complete persisted maintenance schedule set for all 3 Mazda3 services (`Oil`, `Tires`, `Scheduled`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KodoMaintenanceSchedules {
    /// True when Mazda Skyactiv-G Flexible Oil Monitor is active (`0x0131 [DD 4A 02]`).
    pub oil_flexible: bool,
    pub oil: MaintenanceScheduleSlot,
    pub tires: MaintenanceScheduleSlot,
    pub scheduled: MaintenanceScheduleSlot,
}

impl Default for KodoMaintenanceSchedules {
    fn default() -> Self {
        Self {
            oil_flexible: true,
            oil: MaintenanceScheduleSlot {
                enabled: true,
                interval_km: 8_047, // 5,000 mi
                interval_months: 6,
                last_reset_odo_km: None,
                last_reset_utc_day: None,
            },
            tires: MaintenanceScheduleSlot {
                enabled: true,
                interval_km: 8_047, // 5,000 mi
                interval_months: 0,
                last_reset_odo_km: None,
                last_reset_utc_day: None,
            },
            scheduled: MaintenanceScheduleSlot {
                enabled: false,
                interval_km: 12_070, // 7,500 mi
                interval_months: 12,
                last_reset_odo_km: None,
                last_reset_utc_day: None,
            },
        }
    }
}

/// Computed evaluation of one Mazda3 Maintenance service for both UI rendering and cluster sync.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MaintenanceServiceEval {
    pub id: MaintenanceServiceId,
    pub enabled: bool,
    pub flexible_oil: bool,
    pub health: MaintenanceHealth,
    /// Normalized remaining life fraction (`0.0..=1.0`) for silk progress bar.
    pub life_frac: f32,
    pub oil_life_pct: Option<u8>,
    pub remaining_km: Option<i32>,
    pub remaining_days: Option<i32>,
    pub interval_km: u32,
    pub interval_months: u8,
}

/// Exact Stock Mazda cluster maintenance sync payloads (`0x0145 [D9 30/31]` + `0x0131 [DD 52/53/54]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MaintenanceClusterSyncPlan {
    /// Shortest remaining distance in km (`0..=0x1FFFE`), or `MAINT_SCHED_DIST_MAX` (`0x1FFFF`) inactive.
    pub sched_dist_km: u32,
    /// Wire-encoded shortest remaining period (`0..=30` days, `32..=66` months+30, `67` inactive; NEVER `31`).
    pub sched_period_u8: u8,
    /// `0x0131 [DD 52 val]`: `1` = Scheduled due wrench ON, `0` = clear.
    pub sched_due: u8,
    /// `0x0131 [DD 53 val]`: `1` = Tire Rotation due wrench ON, `0` = clear.
    pub tire_due: u8,
    /// `0x0131 [DD 54 val]`: `1` = Fixed Oil Change due wrench ON, `0` = clear.
    pub oil_due: u8,
}

impl MaintenanceClusterSyncPlan {
    /// Convert into the exact sequence of validated `MaintenanceAction` frames for `mzdd`.
    pub const fn to_actions(self) -> [MaintenanceAction; 5] {
        [
            MaintenanceAction::set_scheduled_dist(self.sched_dist_km),
            MaintenanceAction::set_scheduled_period(self.sched_period_u8),
            if self.sched_due != 0 {
                MaintenanceAction::set_scheduled_maint_due()
            } else {
                MaintenanceAction::clear_scheduled_maint()
            },
            if self.tire_due != 0 {
                MaintenanceAction::set_tire_rotation_due()
            } else {
                MaintenanceAction::clear_tire_rotation()
            },
            if self.oil_due != 0 {
                MaintenanceAction::set_oil_change_due()
            } else {
                MaintenanceAction::clear_oil_change()
            },
        ]
    }
}

/// Encode shortest remaining maintenance days into Mazda `0x0145 [D9 31 period_u8]` wire byte
/// via the canonical `mzd_protocol::MaintenanceAction::encode_scheduled_period_days` helper.
#[inline]
pub const fn encode_mazda_maint_period_days(rem_days: Option<i32>) -> u8 {
    MaintenanceAction::encode_scheduled_period_days(rem_days)
}

impl KodoMaintenanceSchedules {
    pub fn sanitize(&mut self) {
        self.oil.sanitize(true);
        self.tires.sanitize(false);
        self.scheduled.sanitize(true);
    }

    #[inline]
    pub const fn slot(&self, id: MaintenanceServiceId) -> &MaintenanceScheduleSlot {
        match id {
            MaintenanceServiceId::Oil => &self.oil,
            MaintenanceServiceId::Tires => &self.tires,
            MaintenanceServiceId::Scheduled => &self.scheduled,
        }
    }

    #[inline]
    pub fn slot_mut(&mut self, id: MaintenanceServiceId) -> &mut MaintenanceScheduleSlot {
        match id {
            MaintenanceServiceId::Oil => &mut self.oil,
            MaintenanceServiceId::Tires => &mut self.tires,
            MaintenanceServiceId::Scheduled => &mut self.scheduled,
        }
    }

    /// Auto-seed missing odometer/day baselines on enabled services once live CAN/clock arrives.
    /// Returns `true` if any baseline changed and should be persisted.
    pub fn auto_seed_baselines(
        &mut self,
        cur_odo_km: Option<u32>,
        cur_utc_day: Option<u32>,
    ) -> bool {
        let mut changed = false;
        for id in MaintenanceServiceId::ALL {
            let slot = self.slot_mut(id);
            if !slot.enabled {
                continue;
            }
            if slot.last_reset_odo_km.is_none()
                && let Some(odo) = cur_odo_km
            {
                slot.last_reset_odo_km = Some(odo);
                changed = true;
            }
            if slot.interval_months > 0
                && slot.last_reset_utc_day.is_none()
                && let Some(day) = cur_utc_day
            {
                slot.last_reset_utc_day = Some(day);
                changed = true;
            }
        }
        changed
    }

    /// Reset the local odometer & calendar-day baseline for `id` to current live readings.
    pub fn reset_baseline(
        &mut self,
        id: MaintenanceServiceId,
        cur_odo_km: Option<u32>,
        cur_utc_day: Option<u32>,
    ) {
        let slot = self.slot_mut(id);
        if let Some(odo) = cur_odo_km {
            slot.last_reset_odo_km = Some(odo);
        }
        if slot.interval_months > 0
            && let Some(day) = cur_utc_day
        {
            slot.last_reset_utc_day = Some(day);
        }
    }

    /// Return the fixed list of interactive Concept C drill-down rows for `id` (zero alloc,
    /// 1:1 match with `maintEditRowsFor` in `v3.0`).
    pub fn edit_rows(&self, id: MaintenanceServiceId) -> ([MaintenanceEditRowKind; 5], usize) {
        let mut out = [MaintenanceEditRowKind::ResetAction; 5];
        let mut n = 0usize;
        out[n] = MaintenanceEditRowKind::ToggleEnabled;
        n += 1;
        if id == MaintenanceServiceId::Oil {
            out[n] = MaintenanceEditRowKind::CycleOilMode;
            n += 1;
        }
        let slot = self.slot(id);
        if slot.enabled && !(id == MaintenanceServiceId::Oil && self.oil_flexible) {
            out[n] = MaintenanceEditRowKind::DistanceSlider;
            n += 1;
            if id != MaintenanceServiceId::Tires {
                out[n] = MaintenanceEditRowKind::TimeSlider;
                n += 1;
            }
        }
        out[n] = MaintenanceEditRowKind::ResetAction;
        n += 1;
        (out, n)
    }

    /// Distance slider `(min_display, max_display, step_display)` in `mi` (`imperial`) or `km`.
    #[inline]
    pub const fn distance_slider_bounds(
        id: MaintenanceServiceId,
        imperial: bool,
    ) -> (u32, u32, u32) {
        if imperial {
            match id {
                MaintenanceServiceId::Scheduled => (1_000, 15_000, 500),
                MaintenanceServiceId::Oil | MaintenanceServiceId::Tires => (1_000, 10_000, 500),
            }
        } else {
            match id {
                MaintenanceServiceId::Scheduled => (1_000, 25_000, 1_000),
                MaintenanceServiceId::Oil | MaintenanceServiceId::Tires => (1_000, 15_000, 1_000),
            }
        }
    }

    /// Time slider `(min_mo, max_mo, step_mo)` (`1..=12 mo`, step `1 mo`, exact `v3.0` match).
    #[inline]
    pub const fn time_slider_bounds() -> (u8, u8, u8) {
        (1, 12, 1)
    }

    /// Evaluate live status, remaining life fraction, and overdue state for service `id`.
    pub fn evaluate_service(
        &self,
        id: MaintenanceServiceId,
        cur_odo_km: Option<u32>,
        cur_utc_day: Option<u32>,
        maint: &MaintenanceEvent,
    ) -> MaintenanceServiceEval {
        let slot = self.slot(id);
        let flex = id == MaintenanceServiceId::Oil && self.oil_flexible;
        if !slot.enabled {
            return MaintenanceServiceEval {
                id,
                enabled: false,
                flexible_oil: flex,
                health: MaintenanceHealth::Off,
                life_frac: 0.0,
                oil_life_pct: None,
                remaining_km: None,
                remaining_days: None,
                interval_km: slot.interval_km,
                interval_months: slot.interval_months,
            };
        }

        if flex {
            let pct = maint.oil_life_pct();
            let warn_flag = maint.is_oil_warning_active();
            let health = match pct {
                Some(0) => MaintenanceHealth::Overdue,
                Some(p) if p <= 5 && warn_flag => MaintenanceHealth::Overdue,
                Some(p) if p <= 15 || warn_flag => MaintenanceHealth::DueSoon,
                Some(_) => MaintenanceHealth::Ok,
                None if warn_flag => MaintenanceHealth::DueSoon,
                None => MaintenanceHealth::Ok,
            };
            let life_frac = pct.map_or(0.0, |p| (f32::from(p) / 100.0).clamp(0.0, 1.0));
            return MaintenanceServiceEval {
                id,
                enabled: true,
                flexible_oil: true,
                health,
                life_frac,
                oil_life_pct: pct,
                remaining_km: None,
                remaining_days: None,
                interval_km: slot.interval_km,
                interval_months: slot.interval_months,
            };
        }

        let rem_km = slot.remaining_km(cur_odo_km);
        let rem_days = slot.remaining_days(cur_utc_day);
        let frac_km = rem_km.map(|r| (r as f32 / (slot.interval_km.max(1) as f32)).clamp(0.0, 1.0));
        let frac_days = if slot.interval_months > 0 {
            rem_days.map(|d| (d as f32 / (f32::from(slot.interval_months) * 30.0)).clamp(0.0, 1.0))
        } else {
            None
        };
        let life_frac = match (frac_km, frac_days) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => 1.0,
        };
        let overdue = rem_km.is_some_and(|r| r <= 0) || rem_days.is_some_and(|d| d <= 0);
        // Stock `vwm.xml` due-soon threshold: <= 500 km (~310 mi) or <= 15 days or <= 15% life.
        let due_soon = rem_km.is_some_and(|r| r <= 500)
            || rem_days.is_some_and(|d| d <= 15)
            || ((rem_km.is_some() || rem_days.is_some()) && life_frac <= 0.15);
        let health = if overdue {
            MaintenanceHealth::Overdue
        } else if due_soon {
            MaintenanceHealth::DueSoon
        } else {
            MaintenanceHealth::Ok
        };
        MaintenanceServiceEval {
            id,
            enabled: true,
            flexible_oil: false,
            health,
            life_frac,
            oil_life_pct: None,
            remaining_km: rem_km,
            remaining_days: rem_days,
            interval_km: slot.interval_km,
            interval_months: slot.interval_months,
        }
    }

    /// Compute exact Stock Mazda cluster maintenance sync values (`SetScheduledDist`,
    /// `SetScheduledPeriod`, and per-service `0xDD 52/53/54` due flags).
    pub fn compute_cluster_sync_plan(
        &self,
        cur_odo_km: Option<u32>,
        cur_utc_day: Option<u32>,
        maint: &MaintenanceEvent,
    ) -> MaintenanceClusterSyncPlan {
        let eval_oil =
            self.evaluate_service(MaintenanceServiceId::Oil, cur_odo_km, cur_utc_day, maint);
        let eval_tires =
            self.evaluate_service(MaintenanceServiceId::Tires, cur_odo_km, cur_utc_day, maint);
        let eval_sched = self.evaluate_service(
            MaintenanceServiceId::Scheduled,
            cur_odo_km,
            cur_utc_day,
            maint,
        );

        let mut min_dist_km: Option<i32> = None;
        let mut min_days: Option<i32> = None;

        for ev in [eval_oil, eval_tires, eval_sched] {
            if !ev.enabled || ev.flexible_oil {
                continue;
            }
            if let Some(dk) = ev.remaining_km {
                min_dist_km = Some(match min_dist_km {
                    Some(prev) => prev.min(dk),
                    None => dk,
                });
            }
            if let Some(dd) = ev.remaining_days {
                min_days = Some(match min_days {
                    Some(prev) => prev.min(dd),
                    None => dd,
                });
            }
        }

        let sched_dist_km = match min_dist_km {
            None => MAINT_SCHED_DIST_MAX,
            Some(dk) => dk.clamp(0, 0x0001_FFFE) as u32,
        };
        let sched_period_u8 = encode_mazda_maint_period_days(min_days);

        MaintenanceClusterSyncPlan {
            sched_dist_km,
            sched_period_u8,
            sched_due: u8::from(
                eval_sched.enabled && eval_sched.health == MaintenanceHealth::Overdue,
            ),
            tire_due: u8::from(
                eval_tires.enabled && eval_tires.health == MaintenanceHealth::Overdue,
            ),
            oil_due: u8::from(
                eval_oil.enabled
                    && !eval_oil.flexible_oil
                    && eval_oil.health == MaintenanceHealth::Overdue,
            ),
        }
    }
}

/// Fixed-capacity maximum active vehicle status warnings (zero heap allocations).
pub const MAX_VEHICLE_WARNINGS: usize = 16;
/// Speed threshold (`5.0 km/h`, in `0.1 km/h` units) promoting Doors Ajar to Tier 1 Critical.
pub const DOOR_AJAR_MOVING_KPH_X10: u16 = 50;

/// Two-tier Kodo Obsidian automotive warning severity (`Critical` sorts ahead of `Amber`).
#[repr(u8)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum VehicleWarningSeverity {
    /// Tier 1 Critical Crimson (`#F87171`).
    Critical = 0,
    /// Tier 2 Amber Warning (`#F59E0B` / `#FDE68A`).
    #[default]
    Amber = 1,
}

/// Deterministic warning identifier for `Vehicle -> Status` and restrained Home alert filtering.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum VehicleWarningKind {
    #[default]
    OilPressureLow,
    CrashFuelCutoff,
    AirbagRestraint,
    BrakeFluidLow,
    DoorsAjar,
    TirePressureCheck,
    KeyNotFound,
    KeyFobBatteryLow,
    RctaRearTraffic,
    BsmAlert,
    ScbsRadarBlocked,
    SafetyAssistFault,
    AbsDscWarning,
    HeadlightFault,
    WasherFluidLow,
}

impl VehicleWarningKind {
    /// True strictly for actionable high-priority warnings surfaced on the restrained Home
    /// indicator (excludes transient BSM/RCTA flicker, ADAS/DSC lamps, headlight fault, and
    /// washer fluid).
    #[inline]
    pub const fn is_home_high_priority(self) -> bool {
        matches!(
            self,
            Self::OilPressureLow
                | Self::CrashFuelCutoff
                | Self::AirbagRestraint
                | Self::BrakeFluidLow
                | Self::DoorsAjar
                | Self::TirePressureCheck
                | Self::KeyNotFound
                | Self::KeyFobBatteryLow
        )
    }
}

/// One zero-allocation warning entry computed from live `valid_mask`-gated extended telemetry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VehicleWarningItem {
    pub kind: VehicleWarningKind,
    pub severity: VehicleWarningSeverity,
    pub title: StackStr<36>,
    pub subtitle: StackStr<48>,
}

impl VehicleWarningItem {
    fn new(
        kind: VehicleWarningKind,
        severity: VehicleWarningSeverity,
        title: &str,
        subtitle: &str,
    ) -> Self {
        Self {
            kind,
            severity,
            title: StackStr::from_str_trunc(title),
            subtitle: StackStr::from_str_trunc(subtitle),
        }
    }
}

/// Zero-allocation extended vehicle telemetry model (`0x0019`..=`0x001B`) driving the
/// `Vehicle -> Status` tab and restrained Home alert indicator.
///
/// Every signal is strictly gated on its owning `valid_mask` bit so unobserved signals never
/// fabricate warnings or fake healthy states.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct VehicleStatusModel {
    pub keyless: KeylessDriverEvent,
    pub body: BodyLightingWipersEvent,
    pub safety: SafetyAdasEvent,
}

impl VehicleStatusModel {
    /// Merge an incoming `KeylessDriverEvent` (`0x0019`), resetting cleanly when `valid_mask == 0`.
    pub fn ingest_keyless(&mut self, ev: KeylessDriverEvent) {
        if ev.is_empty() {
            self.keyless = KeylessDriverEvent::default();
        } else {
            self.keyless.merge_from(&ev);
        }
    }

    /// Merge an incoming `BodyLightingWipersEvent` (`0x001A`), resetting cleanly when `valid_mask == 0`.
    pub fn ingest_body(&mut self, ev: BodyLightingWipersEvent) {
        if ev.is_empty() {
            self.body = BodyLightingWipersEvent::default();
        } else {
            self.body.merge_from(&ev);
        }
    }

    /// Merge an incoming `SafetyAdasEvent` (`0x001B`), resetting cleanly when `valid_mask == 0`.
    pub fn ingest_safety(&mut self, ev: SafetyAdasEvent) {
        if ev.is_empty() {
            self.safety = SafetyAdasEvent::default();
        } else {
            self.safety.merge_from(&ev);
        }
    }

    /// Reset all extended telemetry state cleanly (e.g., on HAL reconnect / fresh `HalHello`).
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// True once at least one extended telemetry group (`0x0019`..=`0x001B`) has been observed.
    #[inline]
    pub const fn has_any_telemetry(&self) -> bool {
        self.keyless.valid_mask != 0 || self.body.valid_mask != 0 || self.safety.valid_mask != 0
    }

    /// True when at least one of the 4 Calm Mode summary rows (`Doors`, `Tires (ABS)`,
    /// `Safety / ADAS`, `Key & Lights`) has observed telemetry. Strictly excludes non-summary
    /// metadata-only groups (`KEYLESS_VALID_START_KEY`, `KEYLESS_VALID_DSM_MEMORY`,
    /// `BODY_VALID_STOP_HAZARD`, idle `BODY_VALID_FBCM`) so Calm Mode never displays an emerald
    /// `"All Systems Normal"` checkmark directly above four `"—"` rows.
    #[inline]
    pub const fn has_calm_summary_telemetry(&self) -> bool {
        (self.body.valid_mask & BODY_VALID_DOORS) != 0
            || (self.safety.valid_mask & SAFETY_VALID_TPMS) != 0
            || self.safety_adas_observed()
            || self.key_or_lights_observed()
    }

    /// True when low-beam headlamps are actively illuminated (`0x0101`).
    #[inline]
    pub const fn low_beams_on(&self) -> bool {
        (self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
            && (self.body.headlight_mode >= 2 || self.body.is_high_beam())
    }

    /// True when high beams are actively illuminated (`0x0101`).
    #[inline]
    pub const fn high_beams_on(&self) -> bool {
        self.body.is_high_beam()
    }

    /// True when parking/position (TNS) lamps are active (`0x0101`).
    #[inline]
    pub const fn park_lamps_on(&self) -> bool {
        (self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
            && ((self.body.exterior_lamp_mask & EXT_LAMP_PARK) != 0
                || self.body.headlight_mode == 1)
    }

    /// True when exterior headlamp / AFS fault (`0x0162`) is valid and active.
    #[inline]
    pub const fn headlight_fault_active(&self) -> bool {
        (self.body.valid_mask & BODY_VALID_FBCM) != 0
            && (self.body.exterior_lamp_mask & EXT_LAMP_HEADLIGHT_FAULT) != 0
    }

    /// True when rear brake lamps / CHMSL are illuminated (`0x0120`).
    #[inline]
    pub const fn brake_lamp_on(&self) -> bool {
        self.body.is_brake_lamp_on()
    }

    /// True when left turn indicator or hazard flashers are active (`0x0101` / `0x0120`).
    #[inline]
    pub const fn turn_left_active(&self) -> bool {
        self.body.is_hazard_active()
            || ((self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
                && (self.body.turn_hazard_mask & TURN_HAZARD_LEFT) != 0)
    }

    /// True when right turn indicator or hazard flashers are active (`0x0101` / `0x0120`).
    #[inline]
    pub const fn turn_right_active(&self) -> bool {
        self.body.is_hazard_active()
            || ((self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
                && (self.body.turn_hazard_mask & TURN_HAZARD_RIGHT) != 0)
    }

    /// True when left rear-quarter BSM or RCTA radar alert is active (`0x0110`).
    #[inline]
    pub const fn bsm_rcta_left_active(&self) -> bool {
        self.safety.is_bsm_left_alert()
            || ((self.safety.valid_mask & SAFETY_VALID_BSM) != 0
                && (self.safety.bsm_rcta_flags & BSM_RCTA_LEFT) != 0)
    }

    /// True when right rear-quarter BSM or RCTA radar alert is active (`0x0110`).
    #[inline]
    pub const fn bsm_rcta_right_active(&self) -> bool {
        self.safety.is_bsm_right_alert()
            || ((self.safety.valid_mask & SAFETY_VALID_BSM) != 0
                && (self.safety.bsm_rcta_flags & BSM_RCTA_RIGHT) != 0)
    }

    /// True when indirect ABS TPMS warning (`0x0120`) is valid and active (all 4 wheels).
    #[inline]
    pub const fn tpms_warning_active(&self) -> bool {
        self.safety.is_tpms_warning()
    }

    /// True when any cabin-safety or ADAS group has been observed.
    #[inline]
    pub const fn safety_adas_observed(&self) -> bool {
        (self.safety.valid_mask
            & (SAFETY_VALID_RCM
                | SAFETY_VALID_BSM
                | SAFETY_VALID_DSC
                | SAFETY_VALID_SCBS
                | SAFETY_VALID_SMARTBRAKE
                | SAFETY_VALID_CCM))
            != 0
    }

    /// True when BSM has been explicitly disabled by the driver (`0x0110`).
    #[inline]
    pub const fn bsm_system_off(&self) -> bool {
        (self.safety.valid_mask & SAFETY_VALID_BSM) != 0
            && (self.safety.bsm_rcta_flags & BSM_RCTA_BSM_OFF) != 0
    }

    /// True when keyless status (`0x0105`) or exterior lighting (`0x0101`) has been observed.
    #[inline]
    pub const fn key_or_lights_observed(&self) -> bool {
        (self.keyless.valid_mask & KEYLESS_VALID_STATUS) != 0
            || (self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
    }

    /// Format the calm-mode `Key & Lights` summary strictly from observed `KEYLESS_VALID_STATUS`
    /// (`0x0105`) and `BODY_VALID_LIGHTS_WIPERS` (`0x0101`) bits. Returns `None` when neither
    /// group has been observed (never fabricating `"Active"` from unrelated `0x0120` stop/hazard
    /// frames, and keeping concise `"Key OK"` semantics in Calm Mode without inverting
    /// `Key_Green_Cntrl`).
    pub fn calm_key_lights_label(&self) -> Option<StackStr<32>> {
        let has_key = (self.keyless.valid_mask & KEYLESS_VALID_STATUS) != 0;
        let has_lights = (self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0;
        let key_str = has_key.then_some("Key OK");
        let light_str = if has_lights {
            Some(if self.high_beams_on() {
                "High Beams"
            } else if self.low_beams_on() {
                "Low Beams"
            } else if self.park_lamps_on() {
                "Park Lamps"
            } else {
                "Lights Off"
            })
        } else {
            None
        };
        let mut out = StackStr::<32>::new();
        match (key_str, light_str) {
            (Some(k), Some(l)) => {
                let _ = write!(out, "{k} · {l}");
                Some(out)
            }
            (Some(k), None) => {
                let _ = write!(out, "{k}");
                Some(out)
            }
            (None, Some(l)) => {
                let _ = write!(out, "{l}");
                Some(out)
            }
            (None, None) => None,
        }
    }

    /// Build the exact single- or multi-door cabin-door ajar warning item (strictly 4 cabin doors,
    /// NEVER trunk/hood!).
    fn build_doors_ajar_warning(&self, moving: bool) -> VehicleWarningItem {
        let mask = self.body.doors_ajar_mask & 0x0F;
        let drv = (mask & DOOR_AJAR_DRIVER) != 0;
        let psngr = (mask & DOOR_AJAR_PASSENGER) != 0;
        let rl = (mask & DOOR_AJAR_REAR_LEFT) != 0;
        let rr = (mask & DOOR_AJAR_REAR_RIGHT) != 0;
        let count = mask.count_ones();
        let severity = if moving {
            VehicleWarningSeverity::Critical
        } else {
            VehicleWarningSeverity::Amber
        };

        if count == 1 {
            let title = if drv {
                "Driver Door Ajar"
            } else if psngr {
                "Passenger Door Ajar"
            } else if rl {
                "Rear Left Door Ajar"
            } else {
                "Rear Right Door Ajar"
            };
            let sub = if moving {
                "Close door · Vehicle moving"
            } else {
                "Cabin door open"
            };
            return VehicleWarningItem::new(VehicleWarningKind::DoorsAjar, severity, title, sub);
        }

        let title = if count == 4 {
            "All 4 Doors Ajar"
        } else {
            "Doors Ajar"
        };
        let mut sub = StackStr::<48>::new();
        let names: [(bool, &str); 4] = if count == 2 {
            [
                (drv, "Driver"),
                (psngr, "Passenger"),
                (rl, "Rear Left"),
                (rr, "Rear Right"),
            ]
        } else {
            [(drv, "Driver"), (psngr, "Pass"), (rl, "RL"), (rr, "RR")]
        };
        let mut first = true;
        for (open, lbl) in names {
            if !open {
                continue;
            }
            if !first {
                let _ = write!(sub, " · ");
            }
            let _ = write!(sub, "{lbl}");
            first = false;
        }
        if moving {
            let _ = write!(sub, " · Moving");
        }
        VehicleWarningItem {
            kind: VehicleWarningKind::DoorsAjar,
            severity,
            title: StackStr::from_str_trunc(title),
            subtitle: sub,
        }
    }

    /// Collect all active warnings in deterministic Tier 1 (Critical) -> Tier 2 (Amber) priority
    /// order into a fixed-capacity stack array (strictly zero heap allocations).
    pub fn collect_warnings(
        &self,
        speed_kph_x10: u16,
    ) -> ([VehicleWarningItem; MAX_VEHICLE_WARNINGS], usize) {
        let mut out = [VehicleWarningItem::default(); MAX_VEHICLE_WARNINGS];
        let mut len = 0usize;
        let mut push = |item: VehicleWarningItem| {
            if len < MAX_VEHICLE_WARNINGS {
                out[len] = item;
                len += 1;
            }
        };

        let moving = speed_kph_x10 >= DOOR_AJAR_MOVING_KPH_X10;

        // ── Tier 1: Critical Crimson ─────────────────────────────────────────
        if (self.body.valid_mask & BODY_VALID_FBCM) != 0 && self.body.oil_pressure_warn != 0 {
            push(VehicleWarningItem::new(
                VehicleWarningKind::OilPressureLow,
                VehicleWarningSeverity::Critical,
                "Oil Pressure Low",
                "Stop engine safely",
            ));
        }
        if (self.safety.valid_mask & SAFETY_VALID_RCM) != 0
            && (self.safety.occupant_flags & OCCUPANT_CRASH_FUEL_CUTOFF) != 0
        {
            push(VehicleWarningItem::new(
                VehicleWarningKind::CrashFuelCutoff,
                VehicleWarningSeverity::Critical,
                "Crash Fuel Cutoff",
                "Fuel pump cut off · Inspect vehicle",
            ));
        }
        if self.safety.is_airbag_warning() {
            push(VehicleWarningItem::new(
                VehicleWarningKind::AirbagRestraint,
                VehicleWarningSeverity::Critical,
                "Airbag / Restraint",
                "SRS warning · Service required",
            ));
        }
        if (self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
            && self.body.brake_fluid_level != 0
        {
            push(VehicleWarningItem::new(
                VehicleWarningKind::BrakeFluidLow,
                VehicleWarningSeverity::Critical,
                "Brake Fluid Low",
                "Check fluid level before driving",
            ));
        }
        if moving && self.body.any_door_ajar() {
            push(self.build_doors_ajar_warning(true));
        }

        // ── Tier 2: Amber Warning ────────────────────────────────────────────
        if !moving && self.body.any_door_ajar() {
            push(self.build_doors_ajar_warning(false));
        }
        if self.safety.is_tpms_warning() {
            push(VehicleWarningItem::new(
                VehicleWarningKind::TirePressureCheck,
                VehicleWarningSeverity::Amber,
                "Tire Pressure Check",
                "Indirect ABS — inspect all 4",
            ));
        }
        if self.keyless.is_key_not_found() {
            push(VehicleWarningItem::new(
                VehicleWarningKind::KeyNotFound,
                VehicleWarningSeverity::Amber,
                "Key Not Found",
                "SmartKey absent from cabin",
            ));
        }
        if self.keyless.is_key_battery_low() {
            push(VehicleWarningItem::new(
                VehicleWarningKind::KeyFobBatteryLow,
                VehicleWarningSeverity::Amber,
                "Key Fob Battery Low",
                "Replace SmartKey battery soon",
            ));
        }
        if (self.safety.valid_mask & SAFETY_VALID_BSM) != 0 {
            let rcta_l = (self.safety.bsm_rcta_flags & BSM_RCTA_LEFT) != 0;
            let rcta_r = (self.safety.bsm_rcta_flags & BSM_RCTA_RIGHT) != 0;
            let rcta_buzz = (self.safety.bsm_rcta_flags & BSM_RCTA_BUZZER) != 0;
            if rcta_l || rcta_r || rcta_buzz {
                let sub = match (rcta_l, rcta_r) {
                    (true, true) => "Approaching from both sides",
                    (true, false) => "Approaching from left",
                    (false, true) => "Approaching from right",
                    (false, false) => "Rear cross-traffic alert",
                };
                push(VehicleWarningItem::new(
                    VehicleWarningKind::RctaRearTraffic,
                    VehicleWarningSeverity::Amber,
                    "RCTA · Rear Traffic",
                    sub,
                ));
            }

            let bsm_l = self.safety.is_bsm_left_alert();
            let bsm_r = self.safety.is_bsm_right_alert();
            if bsm_l || bsm_r {
                let title = match (bsm_l, bsm_r) {
                    (true, true) => "BSM Alert · Both",
                    (true, false) => "BSM Alert · Left",
                    (false, true) => "BSM Alert · Right",
                    (false, false) => unreachable!(),
                };
                push(VehicleWarningItem::new(
                    VehicleWarningKind::BsmAlert,
                    VehicleWarningSeverity::Amber,
                    title,
                    "Vehicle in blind spot",
                ));
            }
        }

        // Strict per-group `valid_mask` gating matching `SafetyAdasEvent::merge_from` ownership:
        let scbs_faults = if (self.safety.valid_mask & SAFETY_VALID_SCBS) != 0 {
            self.safety.adas_fault_flags
                & (ADAS_FAULT_SCBS_UNAVAIL | ADAS_FAULT_SCBS_BLOCKED | ADAS_FAULT_CAM_OVERTEMP)
        } else {
            0
        };
        let sb_faults = if (self.safety.valid_mask & SAFETY_VALID_SMARTBRAKE) != 0 {
            self.safety.adas_fault_flags & (ADAS_FAULT_ACC_FAIL | ADAS_FAULT_PCS_FAIL)
        } else {
            0
        };
        let ccm_faults = if (self.safety.valid_mask & SAFETY_VALID_CCM) != 0 {
            self.safety.adas_fault_flags & (ADAS_FAULT_RADAR_BLOCKED | ADAS_FAULT_DRSS_FAIL)
        } else {
            0
        };

        // `ADAS_FAULT_CAM_OVERTEMP` requires corroboration from an active ADAS amber/unavailable
        // condition (`LDW`/`HBC` status lamp `== 3` under `SAFETY_VALID_SMARTBRAKE`, or `SCBS`
        // unavailable/blocked) so raw healthy-module heartbeat toggles never emit false warnings.
        let adas_overtemp_corroborated = (scbs_faults & ADAS_FAULT_CAM_OVERTEMP) != 0
            && (((self.safety.valid_mask & SAFETY_VALID_SMARTBRAKE) != 0
                && (self.safety.adas_lamps_acc_ldw_hbc[1] == 3
                    || self.safety.adas_lamps_acc_ldw_hbc[2] == 3))
                || (scbs_faults & (ADAS_FAULT_SCBS_UNAVAIL | ADAS_FAULT_SCBS_BLOCKED)) != 0);

        let blocked_bits =
            (scbs_faults & ADAS_FAULT_SCBS_BLOCKED) | (ccm_faults & ADAS_FAULT_RADAR_BLOCKED);
        if blocked_bits != 0 || adas_overtemp_corroborated {
            let sub = if adas_overtemp_corroborated && blocked_bits == 0 {
                "Front camera overheated"
            } else {
                "Clean windshield or front emblem"
            };
            push(VehicleWarningItem::new(
                VehicleWarningKind::ScbsRadarBlocked,
                VehicleWarningSeverity::Amber,
                "SCBS / Radar Blocked",
                sub,
            ));
        }

        let assist_fault_bits = (scbs_faults & ADAS_FAULT_SCBS_UNAVAIL)
            | sb_faults
            | (ccm_faults & ADAS_FAULT_DRSS_FAIL);
        if assist_fault_bits != 0 {
            push(VehicleWarningItem::new(
                VehicleWarningKind::SafetyAssistFault,
                VehicleWarningSeverity::Amber,
                "Safety Assist Fault",
                "Smart Brake / Cruise assist fault",
            ));
        }

        if (self.safety.valid_mask & SAFETY_VALID_DSC) != 0
            && (self.safety.abs_lamp != 0 || self.safety.slip_lamp != 0)
        {
            let sub = match (self.safety.abs_lamp != 0, self.safety.slip_lamp != 0) {
                (true, true) => "ABS & Stability Control warning",
                (true, false) => "Anti-lock brake warning",
                (false, true) => "Stability / traction warning",
                (false, false) => unreachable!(),
            };
            push(VehicleWarningItem::new(
                VehicleWarningKind::AbsDscWarning,
                VehicleWarningSeverity::Amber,
                "ABS / DSC Warning",
                sub,
            ));
        }

        if self.headlight_fault_active() {
            push(VehicleWarningItem::new(
                VehicleWarningKind::HeadlightFault,
                VehicleWarningSeverity::Amber,
                "Headlight Fault",
                "Check exterior headlamp system",
            ));
        }

        if (self.body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0
            && self.body.washer_fluid_level != 0
        {
            push(VehicleWarningItem::new(
                VehicleWarningKind::WasherFluidLow,
                VehicleWarningSeverity::Amber,
                "Washer Fluid Low",
                "Refill windshield washer tank",
            ));
        }

        (out, len)
    }

    /// Total number of active warnings across Tier 1 and Tier 2.
    #[inline]
    pub fn active_warning_count(&self, speed_kph_x10: u16) -> usize {
        self.collect_warnings(speed_kph_x10).1
    }

    /// Highest active warning severity (`Critical` beats `Amber`), or `None` when clear.
    #[inline]
    pub fn highest_severity(&self, speed_kph_x10: u16) -> Option<VehicleWarningSeverity> {
        let (list, len) = self.collect_warnings(speed_kph_x10);
        (len > 0).then_some(list[0].severity)
    }

    /// Highest-priority actionable warning for the restrained Home alert indicator (excludes
    /// transient BSM/RCTA flicker, ADAS/DSC lamps, headlight fault, and washer fluid).
    pub fn home_high_priority_alert(&self, speed_kph_x10: u16) -> Option<VehicleWarningItem> {
        let (list, len) = self.collect_warnings(speed_kph_x10);
        list[..len]
            .iter()
            .copied()
            .find(|w| w.kind.is_home_high_priority())
    }
}

/// Zero-allocation live Vehicle telemetry snapshot (i-ELOOP `0x0153`, Economy Skyline,
/// Recent Drives, i-stop, Maintenance schedules, powertrain telemetry, extended status
/// telemetry `0x0019..=0x001B`, and animation kinematics).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KodoVehicleTelemetry {
    pub eco: EnergyEconomyEvent,
    pub maint: MaintenanceEvent,
    pub powertrain: PowertrainTelemetry,
    pub status: VehicleStatusModel,
    /// Calibrated ATOD ADC 12 V rail in millivolts (`StateSnapshot::battery_mv_opt` / `HalEvent::Power`).
    pub battery_mv: Option<u16>,
    /// Live UTC epoch day (`unix_s / 86400`) when wall clock is valid (`>= 2020-01-01`).
    pub utc_day: Option<u32>,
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
    pub stability: DisplayStabilityFilter,
    pub skyline: EconomySkylineRing,
    pub recent_drives: RecentDrivesRing,
    pub maint_schedules: KodoMaintenanceSchedules,
    /// Slosh-damped `0x011B` fuel gauge level (0.25 L/unit) preventing 1 Hz driving range bounce.
    pub fuel_level_smoothed: Option<f32>,
    fuel_refuel_streak: i8,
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
            powertrain: PowertrainTelemetry::default(),
            status: VehicleStatusModel::default(),
            battery_mv: None,
            utc_day: None,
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
            stability: DisplayStabilityFilter::default(),
            skyline: EconomySkylineRing::default(),
            recent_drives: RecentDrivesRing::default(),
            maint_schedules: KodoMaintenanceSchedules::default(),
            fuel_level_smoothed: None,
            fuel_refuel_streak: 0,
        }
    }
}

impl KodoVehicleTelemetry {
    /// Collect all active extended-telemetry warnings using current live vehicle speed.
    #[inline]
    pub fn status_warnings(&self) -> ([VehicleWarningItem; MAX_VEHICLE_WARNINGS], usize) {
        self.status.collect_warnings(self.speed_kph_x10)
    }

    /// Count of active extended-telemetry warnings using current live vehicle speed.
    #[inline]
    pub fn status_warning_count(&self) -> usize {
        self.status.active_warning_count(self.speed_kph_x10)
    }

    /// Highest active warning severity (`Critical` or `Amber`), or `None` when clear.
    #[inline]
    pub fn status_highest_severity(&self) -> Option<VehicleWarningSeverity> {
        self.status.highest_severity(self.speed_kph_x10)
    }

    /// Highest-priority actionable warning surfaced on the restrained Home indicator.
    #[inline]
    pub fn home_high_priority_alert(&self) -> Option<VehicleWarningItem> {
        self.status.home_high_priority_alert(self.speed_kph_x10)
    }

    /// True strictly when `0x0148` (`EEM_VALID_REGEN_EQUIP`) proves `REGEN_Types == 2` (i-ELOOP).
    #[inline]
    pub const fn ieloop_equipped(&self) -> bool {
        matches!(self.eco.ieloop_equipped(), Some(true))
    }

    /// True strictly when `0x0109`/`0x0148` (`EEM_VALID_FUEL_EQUIP`) proves `FuelType ∈ {10, 11}`.
    #[inline]
    pub const fn istop_equipped(&self) -> bool {
        matches!(self.eco.istop_equipped(), Some(true))
    }

    /// True strictly when `0x0121` (`MAINT_VALID_OLS_VARIANT`) proves an electronic oil-level
    /// sensor is fitted (`ols_variant > 0`; dipstick-only US Skyactiv-G stays hidden).
    #[inline]
    pub const fn oil_level_sensor_equipped(&self) -> bool {
        (self.maint.valid_mask & MAINT_VALID_OLS_VARIANT) != 0 && self.maint.ols_variant > 0
    }

    /// True when the Vehicle app should display imperial distance units (`mi`, `mph`),
    /// honoring live BCM `DistanceUnitMiles` first, then `0x0134` `dist_unit_cfg`, defaulting US imperial.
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

    /// Canonical fuel economy unit matching Stock `svcjcieem.so :: EEM_GET_FuelEconomyUnit`
    /// via `mzd_protocol::EnergyEconomyEvent::fuel_unit`.
    pub fn fuel_unit(&self, vehicle_state: &KodoVehicleState) -> FuelEconomyUnit {
        match self
            .eco
            .fuel_unit(Some(self.is_imperial_units(vehicle_state)))
        {
            mzd_protocol::FuelEconomyUnit::MpgUs => FuelEconomyUnit::MpgUs,
            mzd_protocol::FuelEconomyUnit::LPer100Km => FuelEconomyUnit::LPer100Km,
            mzd_protocol::FuelEconomyUnit::KmPerL => FuelEconomyUnit::KmPerL,
        }
    }

    /// Ingest a live `0x011B (mask=0x04)` fuel tank gauge byte (`1..=254`, 0.25 L/step) with heavy
    /// driving slosh rejection (real Mazda3 corpus sloshes `17..74` at 1 Hz while driving) while
    /// still snapping cleanly on sustained stationary refuels.
    pub fn ingest_fuel_level_raw(&mut self, raw: u8) {
        if raw == 0 || raw == 0xFF {
            return;
        }
        let raw_f = f32::from(raw);
        let Some(cur) = self.fuel_level_smoothed else {
            self.fuel_level_smoothed = Some(raw_f);
            self.fuel_refuel_streak = 0;
            return;
        };
        let parked =
            self.speed_kph_x10 < 20 && self.powertrain.pcm_speed_kph_x100.is_none_or(|s| s < 200);
        if parked {
            let delta = raw_f - cur;
            if delta >= 8.0 {
                self.fuel_refuel_streak = if self.fuel_refuel_streak > 0 {
                    self.fuel_refuel_streak.saturating_add(1)
                } else {
                    1
                };
                if self.fuel_refuel_streak >= 4 {
                    self.fuel_level_smoothed = Some(raw_f);
                    self.fuel_refuel_streak = 0;
                }
            } else if delta <= -8.0 {
                self.fuel_refuel_streak = if self.fuel_refuel_streak < 0 {
                    self.fuel_refuel_streak.saturating_sub(1)
                } else {
                    -1
                };
                if self.fuel_refuel_streak <= -4 {
                    self.fuel_level_smoothed = Some(raw_f);
                    self.fuel_refuel_streak = 0;
                }
            } else {
                self.fuel_refuel_streak = 0;
                self.fuel_level_smoothed = Some(cur + delta * 0.12);
            }
        } else {
            self.fuel_refuel_streak = 0;
            // Slew-clamped slosh damper: <= 0.10 units/sample (~0.025 L/s) eliminates ±60 mi bounce.
            let clamped_delta = (raw_f - cur).clamp(-2.0, 2.0);
            self.fuel_level_smoothed = Some(cur + clamped_delta * 0.05);
        }
    }

    /// Cluster average fuel consumption in canonical `L/100km`, or `None` when unobserved / SNA.
    pub fn cluster_avg_l_per_100km(&self) -> Option<f32> {
        let raw = self.eco.cluster_avg_fuel_l_per_100km_x100()?;
        let l100 = f32::from(raw) * 0.01;
        (l100 > 0.01).then_some(l100)
    }

    /// Cluster average fuel economy (`MPG` when `imperial`, else `L/100km`), or `None` when
    /// unobserved or SNA (`0`, `0xFFFD..=0xFFFF`).
    pub fn cluster_avg_display(&self, imperial: bool) -> Option<f32> {
        let unit = if imperial {
            FuelEconomyUnit::MpgUs
        } else {
            FuelEconomyUnit::LPer100Km
        };
        self.cluster_avg_in_unit(unit)
    }

    /// Cluster average fuel economy formatted into `unit` using canonical `mzd_protocol` integer
    /// formulas for `US MPG` and `km/L`.
    pub fn cluster_avg_in_unit(&self, unit: FuelEconomyUnit) -> Option<f32> {
        let l100 = self.cluster_avg_l_per_100km()?;
        match unit {
            FuelEconomyUnit::MpgUs => self
                .eco
                .cluster_avg_fuel_us_mpg_x10()
                .map(|x10| f32::from(x10) * 0.1),
            FuelEconomyUnit::KmPerL => self
                .eco
                .cluster_avg_fuel_km_per_l_x10()
                .map(|x10| f32::from(x10) * 0.1),
            FuelEconomyUnit::LPer100Km => Some(l100),
            FuelEconomyUnit::MpgUk => unit.from_l_per_100km(l100),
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

    /// Current-drive average fuel consumption in canonical `L/100km` (requires `>= 0.2 km` and `> 0.001 L`).
    pub fn trip_avg_l_per_100km(&self) -> Option<f32> {
        let km = self.trip_distance_km()?;
        let fuel_l = self.trip_fuel_l()?;
        if km < 0.2 || fuel_l <= 0.001 {
            return None;
        }
        let l_per_100km = (fuel_l / km) * 100.0;
        (l_per_100km > 0.01).then_some(l_per_100km)
    }

    /// Honest current-drive fuel economy (`MPG` or `L/100km`); returns `None` until `>= 0.2 km`
    /// driven and `> 0.001 L` consumed so short drives never explode to infinity.
    pub fn trip_avg_display(&self, imperial: bool) -> Option<f32> {
        let unit = if imperial {
            FuelEconomyUnit::MpgUs
        } else {
            FuelEconomyUnit::LPer100Km
        };
        self.trip_avg_l_per_100km()
            .and_then(|l100| unit.from_l_per_100km(l100))
    }

    /// Honest current-drive fuel economy formatted into `unit`.
    pub fn trip_avg_in_unit(&self, unit: FuelEconomyUnit) -> Option<f32> {
        self.trip_avg_l_per_100km()
            .and_then(|l100| unit.from_l_per_100km(l100))
    }

    /// Estimated remaining driving range in km from slosh-damped `0x011B` fuel gauge
    /// (~50 L Skyactiv-G BM Mazda3 tank) and live fuel economy, or `None` when unobserved.
    pub fn estimated_range_km(&self) -> Option<f32> {
        let fuel_units = self.fuel_level_smoothed.or_else(|| {
            self.powertrain
                .fuel_level_raw
                .filter(|&r| r > 0 && r != 0xFF)
                .map(f32::from)
        })?;
        if fuel_units <= 0.0 {
            return None;
        }
        let l100 = self
            .cluster_avg_l_per_100km()
            .or_else(|| self.trip_avg_l_per_100km())?;
        // Mazda BM tank level byte: 0..=200 (0.25 L/step up to ~50 L; clamp to 50 L max).
        let liters = (fuel_units * 0.25).clamp(0.0, 50.0);
        Some(((liters / l100) * 100.0).clamp(0.0, 1_500.0))
    }

    /// Raw validated `0x0112` `cap_soc_pct_warn` (`0..=100`, where Mazda3 real-car span is `[36..=94]`).
    #[inline]
    pub const fn cap_soc_raw_valid(&self) -> Option<u8> {
        self.eco.cap_soc_pct()
    }

    /// Capacitor charge bar count (`0..=6`), delegating to `EnergyEconomyEvent::cap_charge_bars`.
    #[inline]
    pub const fn cap_charge_bars(&self) -> Option<u8> {
        self.eco.cap_charge_bars()
    }

    /// Normalized usable EDLC capacitor charge fraction (`0.0..=1.0`), rescaling Mazda3 `0x0112`
    /// `[36..=94]` (`12.0 V..=25.0 V`) to `[0.0..=1.0]`, falling back to `0x0147` 6-bar count.
    pub fn usable_cap_frac(&self) -> Option<f32> {
        if let Some(raw) = self.cap_soc_raw_valid() {
            Some(((f32::from(raw) - 36.0) / 58.0).clamp(0.0, 1.0))
        } else {
            self.cap_charge_bars()
                .map(|bars| (f32::from(bars) / 6.0).clamp(0.0, 1.0))
        }
    }

    /// Usable capacitor charge percentage (`0..=100`), rescaled from `[36..=94]` or 6-bar fallback.
    pub fn cap_soc_pct(&self) -> Option<u8> {
        self.usable_cap_frac()
            .map(|f| (f * 100.0).round().clamp(0.0, 100.0) as u8)
    }

    /// Normalized capacitor charge fraction (`0.0..=1.0`), alias of [`Self::usable_cap_frac`].
    #[inline]
    pub fn cap_charge_frac(&self) -> Option<f32> {
        self.usable_cap_frac()
    }

    /// Linear EDLC capacitor voltage (`12.0..=25.0 V`) mapped from usable charge fraction.
    /// Rendered cleanly as `{v:.1} V` (never prefixed with `~`).
    #[inline]
    pub fn cap_volts(&self) -> Option<f32> {
        self.usable_cap_frac().map(|u| 12.0 + u * 13.0)
    }

    /// Live 12 V cabin bus voltage in Volts:
    /// 1. Calibrated ATOD ADC rail (`battery_mv` from `state.shm` / `HalEvent::Power`)
    /// 2. Coarse CAN GCC rail (`powertrain.can_battery_mv`, `250 mV` steps)
    /// 3. `0x0153` DC-DC output target (`0.0368 * dcdc_out_u_rq + 8.11`, when not `0xFF` SNA)
    pub fn bus_volts(&self) -> Option<f32> {
        if let Some(mv) = self.battery_mv
            && mv > 0
        {
            return Some(f32::from(mv) * 0.001);
        }
        if let Some(mv) = self.powertrain.can_battery_mv
            && mv > 0
        {
            return Some(f32::from(mv) * 0.001);
        }
        if self.eco.dcdc_valid() && self.eco.dcdc_out_u_rq != 0xFF && self.eco.dcdc_out_u_rq > 0 {
            return Some(0.0368 * f32::from(self.eco.dcdc_out_u_rq) + 8.11);
        }
        None
    }

    /// Authoritative 4-state i-ELOOP electrical topology (`Regenerating`, `CapacitorSupply`,
    /// `Direct12V(Normal | DcDcStandby | Charging12V)`, or `EngineOff`).
    pub fn electrical_state(&self) -> IeloopElectricalState {
        if matches!(self.ignition, IgnitionState::Off | IgnitionState::Acc) {
            return IeloopElectricalState::EngineOff;
        }
        if self.powertrain.engine_rpm == Some(0) {
            return IeloopElectricalState::EngineOff;
        }
        if self.eco.valid_mask == 0 && self.powertrain.engine_rpm.is_none() {
            return IeloopElectricalState::EngineOff;
        }

        // 1. Active deceleration regeneration via canonical `EnergyEconomyEvent::is_regen_active()`
        //    (strictly prioritizes live `0x0149` Watts over stale `0x0147` bars), with legacy
        //    `0x0179` fallback only when `0x0153`, `0x0147`, and `0x0149` are ALL absent so
        //    boot-time `0x0179 = [01, 00, 00]` never fakes active regen!
        let totals_live = self.eco.regen_watts().is_some();
        let is_regen_live = if totals_live {
            self.eco.is_regen_active()
        } else {
            let legacy_flow_only = !self.eco.dcdc_valid()
                && (self.eco.valid_mask & (EEM_VALID_IELOOP_BARS | EEM_VALID_IELOOP_TOTALS)) == 0;
            let has_legacy_regen = legacy_flow_only
                && (self.eco.valid_mask & EEM_VALID_IELOOP_FLOW) != 0
                && (self.eco.energy_flow_state == 1 || self.eco.energy_flow_state == 3);
            self.eco.is_regen_active() || has_legacy_regen
        };
        if is_regen_live {
            return IeloopElectricalState::Regenerating;
        }

        // 2. Authoritative `0x0153` (`CAN 0x20A`) DC-DC & Direct-Connect Bypass Relay truth:
        if self.eco.dcdc_valid() {
            let ctl_start = self.eco.dcdc_ctl_start().unwrap_or(false);
            let dir_rly = self.eco.dcdc_direct_connect_relay().unwrap_or(false);
            let forced_term = self.eco.dcdc_forced_termination().unwrap_or(false);
            if !ctl_start || forced_term {
                return IeloopElectricalState::Direct12V(Direct12vSub::DcDcStandby);
            }
            if dir_rly {
                if self.eco.dcdc_charging_12v_recovery() {
                    return IeloopElectricalState::Direct12V(Direct12vSub::Charging12V);
                }
                return IeloopElectricalState::Direct12V(Direct12vSub::Normal);
            }
            return IeloopElectricalState::CapacitorSupply;
        }

        // 3. Fallback when `0x0153` has not arrived yet:
        if ((self.eco.valid_mask & EEM_VALID_IELOOP_BARS) != 0 && self.eco.cap_to_elec_active != 0)
            || ((self.eco.valid_mask & EEM_VALID_IELOOP_BARS) == 0
                && (self.eco.valid_mask & EEM_VALID_IELOOP_FLOW) != 0
                && (self.eco.energy_flow_state == 2 || self.eco.energy_flow_state == 3))
        {
            return IeloopElectricalState::CapacitorSupply;
        }

        IeloopElectricalState::Direct12V(Direct12vSub::Normal)
    }

    /// True when `DcDcStandby` should show the subtle frosted Kodo snowflake (`❄`) inside the
    /// capacitor ring (coolant `< 12 °C` or coolant unobserved during cold-soak DC-DC standby).
    #[inline]
    pub fn is_cold_soak_snowflake(&self) -> bool {
        self.electrical_state() == IeloopElectricalState::Direct12V(Direct12vSub::DcDcStandby)
            && self.powertrain.coolant_temp_c.is_none_or(|c| c < 12)
    }

    /// True while i-ELOOP regenerative charging is actively flowing from wheels/alternator.
    #[inline]
    pub fn is_regen_active(&self) -> bool {
        self.electrical_state() == IeloopElectricalState::Regenerating
    }

    /// True while the EDLC capacitor is actively powering cabin 12 V loads via the DC-DC converter.
    #[inline]
    pub fn is_supply_active(&self) -> bool {
        self.electrical_state() == IeloopElectricalState::CapacitorSupply
    }

    #[inline]
    pub const fn regen_watts(&self) -> Option<u16> {
        self.eco.regen_watts()
    }

    #[inline]
    pub const fn elec_load_watts(&self) -> Option<u16> {
        self.eco.elec_load_watts()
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
    #[inline]
    pub const fn oil_life_pct(&self) -> Option<u8> {
        self.maint.oil_life_pct()
    }

    pub const fn is_oil_life_fixed_mode(&self) -> bool {
        (self.maint.valid_mask & MAINT_VALID_OIL_DTR_ACTIVE) != 0
            && self.maint.oil_deterioration_active == 0
    }

    pub const fn is_oil_life_warn(&self) -> bool {
        self.maint.is_oil_warning_active() || matches!(self.maint.oil_life_pct(), Some(p) if p < 20)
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
        if self.maint.is_wrench_active() {
            ("Service Due", OilLevelTone::Warn)
        } else {
            ("All Clear", OilLevelTone::Good)
        }
    }

    /// Evaluate live status of one Concept C Maintenance service (`Oil`, `Tires`, `Scheduled`).
    pub fn evaluate_maint_service(&self, id: MaintenanceServiceId) -> MaintenanceServiceEval {
        self.maint_schedules.evaluate_service(
            id,
            self.powertrain.odometer_km,
            self.utc_day,
            &self.maint,
        )
    }
}
