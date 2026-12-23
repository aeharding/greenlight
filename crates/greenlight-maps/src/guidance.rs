//! Deterministic Turn-by-Turn Route Guidance State Machine, `HudCommand` Emitter,
//! Wake-for-Nav Triggers (`#1`), and CarPlay `turnByTurn` Mutual-Exclusion Arbitration (`#2`).
//!
//! Safety & Integration Invariants:
//! - Emits `greenlight_compositor::HudCommand::SetNavGuidance { ... }` directly for
//!   Mazda Gen-1's Active Driving Display / HUD and Kodo turn-by-turn banners.
//! - Emits one-shot-per-step `WakeForNavTrigger` carrying `WakeReason::NavigationManeuver` at
//!   configurable approach thresholds (default 500 m, 150 m, 40 m), step advances, off-route
//!   alerts, and arrival — with hysteresis so GPS jitter never spam-wakes a night-dimmed screen.
//! - Enforces strict mutual exclusion on `turnByTurn` ownership (`ResourceOwner::{Native, CarPlay}`):
//!   yielding to CarPlay immediately stops native emissions WITHOUT emitting `HudCommand::ClearHud`
//!   so CarPlay's active HUD arrow is never erased.
//! - Respects FMVSS 111 Reverse (`set_reverse_engaged(true)`): suppresses display wake triggers
//!   while hardware Reverse owns the screen without losing route tracking continuity.

use crate::format::{MapError, sanitize_label};
use crate::geo::{GeoCoord, haversine_distance_m, project_point_to_segment_m};
use greenlight_compositor::{HudCommand, HudManeuver, ResourceOwner, WakeReason};
use serde::{Deserialize, Serialize};

/// Hard ceiling on polyline vertices in a single active guidance route.
pub const MAX_ROUTE_POINTS: usize = 4_096;
/// Hard ceiling on maneuver steps in a single active guidance route.
pub const MAX_ROUTE_STEPS: usize = 256;
/// Default night-screen Wake-for-Nav distance thresholds in meters (descending).
pub const DEFAULT_WAKE_THRESHOLDS_M: [u32; 3] = [500, 150, 40];
/// Fallback urban average speed (m/s, ~40 kph) used for ETA when vehicle is stationary at a light.
const FALLBACK_ETA_SPEED_MPS: f64 = 11.1;

/// One maneuver along a [`RoutePlan`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteStep {
    pub maneuver: HudManeuver,
    pub road_name: String,
    pub target_coord: GeoCoord,
    /// Inclusive vertex index in `RoutePlan::polyline` where this maneuver executes.
    pub polyline_end_idx: usize,
    pub speed_limit_kph: Option<u16>,
}

/// Validated multi-step route with precomputed cumulative polyline distances.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RoutePlan {
    pub id: String,
    pub destination_name: String,
    pub polyline: Vec<GeoCoord>,
    pub steps: Vec<RouteStep>,
    cumulative_dist_m: Vec<f64>,
}

impl RoutePlan {
    /// Construct and strictly validate a route plan.
    pub fn new(
        id: impl AsRef<str>,
        destination_name: impl AsRef<str>,
        polyline: Vec<GeoCoord>,
        mut steps: Vec<RouteStep>,
    ) -> Result<Self, MapError> {
        if polyline.len() < 2 {
            return Err(MapError::InvalidRoute(
                "route polyline needs at least 2 points",
            ));
        }
        if polyline.len() > MAX_ROUTE_POINTS {
            return Err(MapError::LimitExceeded("MAX_ROUTE_POINTS"));
        }
        if steps.is_empty() {
            return Err(MapError::InvalidRoute(
                "route needs at least 1 maneuver step",
            ));
        }
        if steps.len() > MAX_ROUTE_STEPS {
            return Err(MapError::LimitExceeded("MAX_ROUTE_STEPS"));
        }

        for pt in &polyline {
            if GeoCoord::new(pt.lat_deg, pt.lon_deg).is_none() {
                return Err(MapError::InvalidRoute("route contains invalid coordinate"));
            }
        }

        let last_idx = polyline.len() - 1;
        let mut prev_end = 0usize;
        for step in &mut steps {
            if GeoCoord::new(step.target_coord.lat_deg, step.target_coord.lon_deg).is_none() {
                return Err(MapError::InvalidRoute("step contains invalid target_coord"));
            }
            if step.polyline_end_idx == 0 || step.polyline_end_idx > last_idx {
                return Err(MapError::InvalidRoute("step polyline_end_idx out of range"));
            }
            if step.polyline_end_idx < prev_end {
                return Err(MapError::InvalidRoute(
                    "step polyline_end_idx must be non-decreasing",
                ));
            }
            prev_end = step.polyline_end_idx;
            step.road_name = sanitize_label(&step.road_name).unwrap_or_else(|| "Road".into());
        }
        if steps.last().is_some_and(|s| s.polyline_end_idx != last_idx) {
            return Err(MapError::InvalidRoute(
                "final route step must terminate at the last polyline vertex",
            ));
        }

        let mut cumulative_dist_m = Vec::with_capacity(polyline.len());
        cumulative_dist_m.push(0.0);
        let mut acc = 0.0;
        for pair in polyline.windows(2) {
            acc += haversine_distance_m(pair[0], pair[1]);
            cumulative_dist_m.push(acc);
        }

        Ok(Self {
            id: sanitize_label(id.as_ref()).unwrap_or_else(|| "route".into()),
            destination_name: sanitize_label(destination_name.as_ref())
                .unwrap_or_else(|| "Destination".into()),
            polyline,
            steps,
            cumulative_dist_m,
        })
    }

    pub fn total_distance_m(&self) -> f64 {
        self.cumulative_dist_m.last().copied().unwrap_or(0.0)
    }

    pub fn step_end_distance_m(&self, step_idx: usize) -> f64 {
        self.steps
            .get(step_idx)
            .and_then(|s| self.cumulative_dist_m.get(s.polyline_end_idx))
            .copied()
            .unwrap_or(0.0)
    }
}

/// Vehicle GNSS/dead-reckoning fix fed into [`GuidanceEngine::on_gps_fix`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GpsFix {
    pub coord: GeoCoord,
    pub speed_mps: f32,
    pub heading_deg: f32,
    pub horizontal_accuracy_m: f32,
    pub timestamp_ms: u64,
}

impl GpsFix {
    pub fn new(
        coord: GeoCoord,
        speed_mps: f32,
        heading_deg: f32,
        horizontal_accuracy_m: f32,
        timestamp_ms: u64,
    ) -> Result<Self, MapError> {
        let valid_coord = GeoCoord::new(coord.lat_deg, coord.lon_deg)
            .ok_or(MapError::InvalidRoute("invalid GPS coordinate"))?;
        if !speed_mps.is_finite() || !(0.0..=120.0).contains(&speed_mps) {
            return Err(MapError::InvalidRoute("invalid GPS speed_mps"));
        }
        if !heading_deg.is_finite() {
            return Err(MapError::InvalidRoute("non-finite GPS heading_deg"));
        }
        if !horizontal_accuracy_m.is_finite() || horizontal_accuracy_m < 0.0 {
            return Err(MapError::InvalidRoute("invalid GPS horizontal_accuracy_m"));
        }
        Ok(Self {
            coord: valid_coord,
            speed_mps,
            heading_deg: heading_deg.rem_euclid(360.0),
            horizontal_accuracy_m,
            timestamp_ms,
        })
    }
}

/// Tuning parameters for deterministic route tracking and Wake-for-Nav hysteresis.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GuidanceConfig {
    /// Descending approach distance thresholds (meters) that trigger Wake-for-Nav once per step.
    pub wake_thresholds_m: [u32; 3],
    /// Distance within which the engine advances from a maneuver step to the next step.
    pub step_advance_radius_m: f64,
    /// Distance within which the final destination is marked [`GuidanceState::Arrived`].
    pub arrival_radius_m: f64,
    /// Cross-track distance (meters) considered off-route.
    pub off_route_threshold_m: f64,
    /// Consecutive off-route GPS fixes required before alerting (debounces urban multipath).
    pub off_route_debounce_fixes: u8,
    /// Minimum distance change (meters) required to emit an incremental HUD distance update.
    pub min_hud_update_distance_delta_m: u32,
}

impl Default for GuidanceConfig {
    fn default() -> Self {
        Self {
            wake_thresholds_m: DEFAULT_WAKE_THRESHOLDS_M,
            step_advance_radius_m: 25.0,
            arrival_radius_m: 30.0,
            off_route_threshold_m: 45.0,
            off_route_debounce_fixes: 3,
            min_hud_update_distance_delta_m: 5,
        }
    }
}

impl GuidanceConfig {
    fn sanitized(self) -> Self {
        let def = Self::default();
        let mut thresholds = self.wake_thresholds_m;
        // Sort descending so bit 0 = farthest alert, bit 2 = closest imminent turn.
        thresholds.sort_by(|a, b| b.cmp(a));
        let step_r = if self.step_advance_radius_m.is_finite() {
            self.step_advance_radius_m.clamp(5.0, 200.0)
        } else {
            def.step_advance_radius_m
        };
        let arr_r = if self.arrival_radius_m.is_finite() {
            self.arrival_radius_m.clamp(5.0, 250.0)
        } else {
            def.arrival_radius_m
        };
        let off_r = if self.off_route_threshold_m.is_finite() {
            self.off_route_threshold_m.clamp(15.0, 500.0)
        } else {
            def.off_route_threshold_m
        };
        Self {
            wake_thresholds_m: thresholds,
            step_advance_radius_m: step_r,
            arrival_radius_m: arr_r,
            off_route_threshold_m: off_r,
            off_route_debounce_fixes: self.off_route_debounce_fixes.clamp(1, 20),
            min_hud_update_distance_delta_m: self.min_hud_update_distance_delta_m.max(1),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GuidanceState {
    Idle,
    Navigating,
    OffRoute,
    Arrived,
    YieldedToCarPlay,
}

/// Specific reason a Wake-for-Nav screen illumination pulse was requested (`#1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum NavWakeKind {
    ApproachThreshold { threshold_m: u32 },
    StepAdvanced,
    OffRouteAlert,
    Arrived,
}

/// Display wake trigger handed to `greenlight-daemon` / night auto-dim controller (`#1`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WakeForNavTrigger {
    pub reason: WakeReason,
    pub kind: NavWakeKind,
    pub maneuver: HudManeuver,
    pub distance_m: u32,
    pub road_name: Option<String>,
}

/// Deterministic output produced on route start or each GPS fix update.
#[derive(Debug, Clone, PartialEq)]
pub struct GuidanceUpdate {
    pub state: GuidanceState,
    pub tbt_owner: ResourceOwner,
    pub current_step_index: usize,
    pub maneuver: Option<HudManeuver>,
    pub road_name: Option<String>,
    pub distance_to_maneuver_m: u32,
    pub remaining_distance_m: u32,
    pub eta_seconds: u32,
    pub cross_track_error_m: f32,
    pub hud_command: Option<HudCommand>,
    pub wake_trigger: Option<WakeForNavTrigger>,
}

/// Deterministic turn-by-turn guidance engine with `#1` Wake-for-Nav & `#2` CarPlay arbitration.
#[derive(Debug, Clone)]
pub struct GuidanceEngine {
    config: GuidanceConfig,
    state: GuidanceState,
    tbt_owner: ResourceOwner,
    reverse_engaged: bool,
    hud_owned_by_native: bool,
    route: Option<RoutePlan>,
    current_step_index: usize,
    last_seg_index: usize,
    step_wake_mask: u8,
    off_route_consecutive: u8,
    off_route_woke: bool,
    last_hud_maneuver: Option<HudManeuver>,
    last_hud_distance_m: Option<u32>,
    last_hud_step_index: Option<usize>,
    last_fix_ts_ms: Option<u64>,
}

impl Default for GuidanceEngine {
    fn default() -> Self {
        Self::new(GuidanceConfig::default())
    }
}

impl GuidanceEngine {
    pub fn new(config: GuidanceConfig) -> Self {
        Self {
            config: config.sanitized(),
            state: GuidanceState::Idle,
            tbt_owner: ResourceOwner::Native,
            reverse_engaged: false,
            hud_owned_by_native: false,
            route: None,
            current_step_index: 0,
            last_seg_index: 0,
            step_wake_mask: 0,
            off_route_consecutive: 0,
            off_route_woke: false,
            last_hud_maneuver: None,
            last_hud_distance_m: None,
            last_hud_step_index: None,
            last_fix_ts_ms: None,
        }
    }

    pub fn state(&self) -> GuidanceState {
        self.state
    }

    pub fn turn_by_turn_owner(&self) -> ResourceOwner {
        self.tbt_owner
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn active_route(&self) -> Option<&RoutePlan> {
        self.route.as_ref()
    }

    pub fn active_route_polyline(&self) -> Option<&[GeoCoord]> {
        self.route.as_ref().map(|r| r.polyline.as_slice())
    }

    /// Update hardware FMVSS 111 Reverse state. While Reverse is engaged, display wake triggers
    /// are suppressed because the backup camera already owns the screen.
    pub fn set_reverse_engaged(&mut self, engaged: bool) {
        self.reverse_engaged = engaged;
    }

    /// Yield `turnByTurn` ownership cleanly to CarPlay (`#2` mutual exclusion).
    ///
    /// Stops native route guidance and suppresses native HUD / wake emissions WITHOUT emitting
    /// `HudCommand::ClearHud` so CarPlay's active HUD arrow is never erased.
    pub fn yield_turn_by_turn_to_carplay(&mut self) {
        self.tbt_owner = ResourceOwner::CarPlay;
        self.hud_owned_by_native = false;
        self.route = None;
        self.reset_tracking_state();
        self.state = GuidanceState::YieldedToCarPlay;
    }

    /// Return `turnByTurn` ownership to Native after CarPlay finishes or relinquishes navigation.
    /// Does NOT auto-hijack the HUD; leaves native guidance [`GuidanceState::Idle`].
    pub fn reclaim_turn_by_turn_for_native(&mut self) {
        self.tbt_owner = ResourceOwner::Native;
        if self.state == GuidanceState::YieldedToCarPlay {
            self.state = GuidanceState::Idle;
        }
    }

    /// Start native turn-by-turn guidance for `plan`.
    ///
    /// Fails with [`MapError::TurnByTurnOwnedByCarPlay`] if CarPlay currently holds `turnByTurn`
    /// ownership — callers must explicitly coordinate CarPlay borrow/takeover via
    /// [`Self::reclaim_turn_by_turn_for_native`] first.
    pub fn start_route(&mut self, plan: RoutePlan) -> Result<GuidanceUpdate, MapError> {
        if self.tbt_owner == ResourceOwner::CarPlay {
            return Err(MapError::TurnByTurnOwnedByCarPlay);
        }
        // Re-validate plan (protects against untrusted deserialized JSON RoutePlans).
        let plan = RoutePlan::new(plan.id, plan.destination_name, plan.polyline, plan.steps)?;

        let first = plan.steps[0].clone();
        let first_dist_m = plan
            .step_end_distance_m(0)
            .round()
            .clamp(0.0, f64::from(u32::MAX)) as u32;
        let total_m = plan
            .total_distance_m()
            .round()
            .clamp(0.0, f64::from(u32::MAX)) as u32;
        let eta_s = (f64::from(total_m) / FALLBACK_ETA_SPEED_MPS)
            .round()
            .clamp(0.0, f64::from(u32::MAX)) as u32;

        self.route = Some(plan);
        self.reset_tracking_state();
        self.state = GuidanceState::Navigating;
        self.hud_owned_by_native = true;
        self.last_hud_maneuver = Some(first.maneuver);
        self.last_hud_distance_m = Some(first_dist_m);
        self.last_hud_step_index = Some(0);

        let hud_command = Some(HudCommand::SetNavGuidance {
            active: true,
            maneuver: first.maneuver,
            distance_m: first_dist_m,
            road_name: Some(first.road_name.clone()),
            speed_limit_kph: first.speed_limit_kph,
        });

        Ok(GuidanceUpdate {
            state: self.state,
            tbt_owner: self.tbt_owner,
            current_step_index: 0,
            maneuver: Some(first.maneuver),
            road_name: Some(first.road_name),
            distance_to_maneuver_m: first_dist_m,
            remaining_distance_m: total_m,
            eta_seconds: eta_s,
            cross_track_error_m: 0.0,
            hud_command,
            wake_trigger: None,
        })
    }

    /// Cancel active native guidance. Emits `Some(HudCommand::ClearHud)` ONLY
    /// if Native currently owned the HUD (never clobbering CarPlay).
    pub fn cancel_route(&mut self) -> Option<HudCommand> {
        self.route = None;
        self.reset_tracking_state();
        if self.tbt_owner == ResourceOwner::Native {
            self.state = GuidanceState::Idle;
        }
        if self.hud_owned_by_native && self.tbt_owner == ResourceOwner::Native {
            self.hud_owned_by_native = false;
            Some(HudCommand::ClearHud)
        } else {
            self.hud_owned_by_native = false;
            None
        }
    }

    /// Process a validated GNSS fix, advancing maneuvers and emitting coalesced `HudCommand`s
    /// and Wake-for-Nav triggers (`#1`).
    pub fn on_gps_fix(&mut self, raw_fix: GpsFix) -> Result<GuidanceUpdate, MapError> {
        let fix = GpsFix::new(
            raw_fix.coord,
            raw_fix.speed_mps,
            raw_fix.heading_deg,
            raw_fix.horizontal_accuracy_m,
            raw_fix.timestamp_ms,
        )?;

        // Reject out-of-order / regressive timestamps while keeping active state intact.
        if let Some(prev_ts) = self.last_fix_ts_ms
            && fix.timestamp_ms < prev_ts
        {
            return Ok(self.idle_or_current_noop());
        }
        self.last_fix_ts_ms = Some(fix.timestamp_ms);

        if self.tbt_owner == ResourceOwner::CarPlay
            || !matches!(
                self.state,
                GuidanceState::Navigating | GuidanceState::OffRoute
            )
        {
            return Ok(self.idle_or_current_noop());
        }

        let Some(ref route) = self.route else {
            self.state = GuidanceState::Idle;
            return Ok(self.idle_or_current_noop());
        };

        // 1. Project fix onto local forward route window first (prevents loop-back snapping).
        let max_seg = route.polyline.len() - 2;
        let win_start = self.last_seg_index.min(max_seg);
        let win_end = (win_start + 12).min(max_seg);
        let (mut best_seg, mut best_proj) =
            find_closest_segment(&route.polyline, fix.coord, win_start, win_end);

        // If outside off-route threshold in local window, check full route for recovery.
        if best_proj.distance_m > self.config.off_route_threshold_m {
            let (full_seg, full_proj) =
                find_closest_segment(&route.polyline, fix.coord, 0, max_seg);
            if full_proj.distance_m < best_proj.distance_m {
                best_seg = full_seg;
                best_proj = full_proj;
            }
        }

        let seg_len = route.cumulative_dist_m[best_seg + 1] - route.cumulative_dist_m[best_seg];
        let along_m = route.cumulative_dist_m[best_seg] + seg_len * best_proj.along_fraction;
        let total_m = route.total_distance_m();
        let remaining_m = (total_m - along_m).max(0.0);
        let cross_track_m = best_proj.distance_m;

        // 2. Off-route detection with debounce & hysteresis recovery.
        let recovery_threshold = self.config.off_route_threshold_m * 0.75;
        if cross_track_m > self.config.off_route_threshold_m {
            self.off_route_consecutive = self.off_route_consecutive.saturating_add(1);
            if self.off_route_consecutive >= self.config.off_route_debounce_fixes {
                self.state = GuidanceState::OffRoute;
                let ct_u32 = cross_track_m.round().clamp(0.0, f64::from(u32::MAX)) as u32;
                let hud_cmd = self.maybe_emit_hud(
                    HudManeuver::OffRoute,
                    ct_u32,
                    None,
                    None,
                    self.current_step_index,
                    true,
                );
                let wake = if !self.off_route_woke && !self.reverse_engaged {
                    self.off_route_woke = true;
                    Some(WakeForNavTrigger {
                        reason: WakeReason::NavigationManeuver,
                        kind: NavWakeKind::OffRouteAlert,
                        maneuver: HudManeuver::OffRoute,
                        distance_m: ct_u32,
                        road_name: None,
                    })
                } else {
                    None
                };

                return Ok(GuidanceUpdate {
                    state: self.state,
                    tbt_owner: self.tbt_owner,
                    current_step_index: self.current_step_index,
                    maneuver: Some(HudManeuver::OffRoute),
                    road_name: None,
                    distance_to_maneuver_m: ct_u32,
                    remaining_distance_m: remaining_m.round().clamp(0.0, f64::from(u32::MAX))
                        as u32,
                    eta_seconds: compute_eta_seconds(remaining_m, fix.speed_mps),
                    cross_track_error_m: cross_track_m as f32,
                    hud_command: hud_cmd,
                    wake_trigger: wake,
                });
            }
        } else if cross_track_m <= recovery_threshold {
            self.off_route_consecutive = 0;
            self.off_route_woke = false;
            if self.state == GuidanceState::OffRoute {
                self.state = GuidanceState::Navigating;
            }
            self.last_seg_index = best_seg;
        } else {
            self.last_seg_index = best_seg;
        }

        // 3. Advance completed steps cleanly (skip advancement during transient off-route bounce).
        let mut step_advanced = false;
        while cross_track_m <= self.config.off_route_threshold_m
            && self.current_step_index + 1 < route.steps.len()
        {
            let step = &route.steps[self.current_step_index];
            let step_end_m = route.step_end_distance_m(self.current_step_index);
            let direct_to_target = haversine_distance_m(fix.coord, step.target_coord);
            let passed_along = along_m >= step_end_m - self.config.step_advance_radius_m;
            let near_target = direct_to_target <= self.config.step_advance_radius_m
                && best_seg + 1 >= step.polyline_end_idx;

            if passed_along || near_target {
                self.current_step_index += 1;
                self.step_wake_mask = 0;
                step_advanced = true;
            } else {
                break;
            }
        }

        let step = route.steps[self.current_step_index].clone();
        let step_end_m = route.step_end_distance_m(self.current_step_index);
        let dist_to_maneuver_f64 = (step_end_m - along_m).max(0.0);
        let dist_to_maneuver_m =
            dist_to_maneuver_f64.round().clamp(0.0, f64::from(u32::MAX)) as u32;
        let remaining_u32 = remaining_m.round().clamp(0.0, f64::from(u32::MAX)) as u32;
        let eta_seconds = compute_eta_seconds(remaining_m, fix.speed_mps);

        // 4. Arrival check on final step.
        let is_final_step = self.current_step_index + 1 == route.steps.len();
        let direct_to_dest = haversine_distance_m(fix.coord, step.target_coord);
        if is_final_step
            && (remaining_m <= self.config.arrival_radius_m
                || direct_to_dest <= self.config.arrival_radius_m)
        {
            self.state = GuidanceState::Arrived;
            let dest = route.destination_name.clone();
            let hud_cmd = self.maybe_emit_hud(
                HudManeuver::Arrive,
                0,
                Some(dest.clone()),
                None,
                self.current_step_index,
                true,
            );
            let wake = if !self.reverse_engaged {
                Some(WakeForNavTrigger {
                    reason: WakeReason::NavigationManeuver,
                    kind: NavWakeKind::Arrived,
                    maneuver: HudManeuver::Arrive,
                    distance_m: 0,
                    road_name: Some(dest.clone()),
                })
            } else {
                None
            };
            return Ok(GuidanceUpdate {
                state: self.state,
                tbt_owner: self.tbt_owner,
                current_step_index: self.current_step_index,
                maneuver: Some(HudManeuver::Arrive),
                road_name: Some(dest),
                distance_to_maneuver_m: 0,
                remaining_distance_m: 0,
                eta_seconds: 0,
                cross_track_error_m: cross_track_m as f32,
                hud_command: hud_cmd,
                wake_trigger: wake,
            });
        }

        // 5. Evaluate one-shot-per-step Wake-for-Nav threshold hysteresis (#1).
        // Only latch threshold bits when `!reverse_engaged` (when a wake trigger is actually
        // emitted) so shifting out of Reverse while inside a threshold still wakes the screen!
        let mut crossed_threshold: Option<u32> = None;
        if !self.reverse_engaged {
            for (bit_idx, &threshold_m) in self.config.wake_thresholds_m.iter().enumerate() {
                let bit = 1u8 << bit_idx;
                if dist_to_maneuver_m <= threshold_m && (self.step_wake_mask & bit) == 0 {
                    self.step_wake_mask |= bit;
                    // Pick the most urgent (smallest) newly crossed threshold in this fix.
                    crossed_threshold = Some(threshold_m);
                }
            }
        }

        let wake_kind = if let Some(threshold_m) = crossed_threshold {
            Some(NavWakeKind::ApproachThreshold { threshold_m })
        } else if step_advanced {
            Some(NavWakeKind::StepAdvanced)
        } else {
            None
        };

        let wake_trigger = if !self.reverse_engaged {
            wake_kind.map(|kind| WakeForNavTrigger {
                reason: WakeReason::NavigationManeuver,
                kind,
                maneuver: step.maneuver,
                distance_m: dist_to_maneuver_m,
                road_name: Some(step.road_name.clone()),
            })
        } else {
            None
        };

        let hud_command = self.maybe_emit_hud(
            step.maneuver,
            dist_to_maneuver_m,
            Some(step.road_name.clone()),
            step.speed_limit_kph,
            self.current_step_index,
            step_advanced,
        );

        Ok(GuidanceUpdate {
            state: self.state,
            tbt_owner: self.tbt_owner,
            current_step_index: self.current_step_index,
            maneuver: Some(step.maneuver),
            road_name: Some(step.road_name),
            distance_to_maneuver_m: dist_to_maneuver_m,
            remaining_distance_m: remaining_u32,
            eta_seconds,
            cross_track_error_m: cross_track_m as f32,
            hud_command,
            wake_trigger,
        })
    }

    fn maybe_emit_hud(
        &mut self,
        maneuver: HudManeuver,
        distance_m: u32,
        road_name: Option<String>,
        speed_limit_kph: Option<u16>,
        step_index: usize,
        force: bool,
    ) -> Option<HudCommand> {
        let changed = force
            || self.last_hud_maneuver != Some(maneuver)
            || self.last_hud_step_index != Some(step_index)
            || self.last_hud_distance_m.is_none_or(|prev| {
                prev.abs_diff(distance_m) >= self.config.min_hud_update_distance_delta_m
            });
        if !changed {
            return None;
        }
        self.last_hud_maneuver = Some(maneuver);
        self.last_hud_distance_m = Some(distance_m);
        self.last_hud_step_index = Some(step_index);
        self.hud_owned_by_native = true;

        Some(HudCommand::SetNavGuidance {
            active: true,
            maneuver,
            distance_m,
            road_name,
            speed_limit_kph,
        })
    }

    fn reset_tracking_state(&mut self) {
        self.current_step_index = 0;
        self.last_seg_index = 0;
        self.step_wake_mask = 0;
        self.off_route_consecutive = 0;
        self.off_route_woke = false;
        self.last_hud_maneuver = None;
        self.last_hud_distance_m = None;
        self.last_hud_step_index = None;
        self.last_fix_ts_ms = None;
    }

    fn idle_or_current_noop(&self) -> GuidanceUpdate {
        GuidanceUpdate {
            state: self.state,
            tbt_owner: self.tbt_owner,
            current_step_index: self.current_step_index,
            maneuver: None,
            road_name: None,
            distance_to_maneuver_m: 0,
            remaining_distance_m: 0,
            eta_seconds: 0,
            cross_track_error_m: 0.0,
            hud_command: None,
            wake_trigger: None,
        }
    }
}

fn find_closest_segment(
    polyline: &[GeoCoord],
    coord: GeoCoord,
    start_seg: usize,
    end_seg: usize,
) -> (usize, crate::geo::SegmentProjection) {
    let mut best_seg = start_seg;
    let mut best_proj =
        project_point_to_segment_m(coord, polyline[start_seg], polyline[start_seg + 1]);
    for seg in (start_seg + 1)..=end_seg {
        let proj = project_point_to_segment_m(coord, polyline[seg], polyline[seg + 1]);
        if proj.distance_m < best_proj.distance_m {
            best_seg = seg;
            best_proj = proj;
        }
    }
    (best_seg, best_proj)
}

fn compute_eta_seconds(remaining_m: f64, speed_mps: f32) -> u32 {
    let eff_speed = if speed_mps.is_finite() && f64::from(speed_mps) >= 2.0 {
        f64::from(speed_mps)
    } else {
        FALLBACK_ETA_SPEED_MPS
    };
    (remaining_m / eff_speed)
        .round()
        .clamp(0.0, f64::from(u32::MAX)) as u32
}
