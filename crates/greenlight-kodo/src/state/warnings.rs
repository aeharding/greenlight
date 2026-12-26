//! Zero-allocation Vehicle Warnings catalog, state aggregation, and Critical modal deduplication.
//!
//! Aggregates read-only vehicle telltales strictly gated by source `valid_mask` across:
//! - `HalEvent::VehicleWarnings` (`0x0022`): all 29 verified `mzd_protocol::WARN_*` bits across
//!   the 5 disjoint source frames (`WARN_SRC_0157 | 0106 | 0143 | 0102 | 0158`), with HEV
//!   `WARN_TPMS` distinguishing low tire pressure (`tpms_state_raw == 0 | 1`) from TPMS system
//!   malfunction (`tpms_state_raw in 2..=5`).
//! - `HalEvent::SafetyAndAdas` (`0x001B`): all 7 `ADAS_FAULT_*` bits strictly gated by their
//!   owning source group (`SAFETY_VALID_SCBS`, `SAFETY_VALID_SMARTBRAKE`, `SAFETY_VALID_CCM`)
//!   plus non-HEV `0x0120` indirect TPMS (`SAFETY_VALID_TPMS`: `tpms_display`, `tpms_lamp`,
//!   `tpms_buzzer`).
//! - `HalEvent::BodyLightingWipers` (`0x001A`): 3 strictly non-overlapping fault indicators
//!   (`brake_fluid_level`, `washer_fluid_level`, `EXT_LAMP_HEADLIGHT_FAULT`) — zero duplication
//!   with `0x0022` oil pressure, TPMS, or MIL telltales.
//!
//! All copy is 100% original clean-room wording sized to render crisply on 800×480 automotive glass.

use mzd_protocol::{
    ADAS_FAULT_ACC_FAIL, ADAS_FAULT_CAM_OVERTEMP, ADAS_FAULT_DRSS_FAIL, ADAS_FAULT_PCS_FAIL,
    ADAS_FAULT_RADAR_BLOCKED, ADAS_FAULT_SCBS_BLOCKED, ADAS_FAULT_SCBS_UNAVAIL, BODY_VALID_FBCM,
    BODY_VALID_LIGHTS_WIPERS, BodyLightingWipersEvent, EXT_LAMP_HEADLIGHT_FAULT, SAFETY_VALID_CCM,
    SAFETY_VALID_SCBS, SAFETY_VALID_SMARTBRAKE, SAFETY_VALID_TPMS, SafetyAdasEvent,
    VehicleWarningsEvent, WARN_ACTIVE_BONNET, WARN_AFTER_RUN_COOL, WARN_AWD_4X4,
    WARN_BATTERY_CHARGING, WARN_BMS, WARN_BRAKE_SW_FAIL, WARN_COOLANT_TEMP_HIGH, WARN_DPF,
    WARN_EPB_MALFUNCTION, WARN_EPB_RED, WARN_ETC, WARN_EVP_MALFUNCTION, WARN_FREEZE_ICE,
    WARN_FUEL_CAP_OFF, WARN_FUEL_FILTER, WARN_GLOBAL_CONFIG, WARN_GLOWPLUG, WARN_LOW_FUEL,
    WARN_MIL, WARN_OIL_DETERIORATE, WARN_OIL_LEVEL, WARN_OIL_LEVEL_PT, WARN_OIL_PRESSURE,
    WARN_OIL_PSOL, WARN_OVER_REV, WARN_REGEN_BRK_FAIL, WARN_RUNFLAT, WARN_SEDIMENT, WARN_TPMS,
};

/// Maximum capacity of the zero-allocation active warnings snapshot (`>= 40` catalog entries).
pub const MAX_ACTIVE_WARNINGS: usize = 40;

/// Total number of distinct warnings in [`WARNING_CATALOG`].
pub const WARNING_CATALOG_LEN: usize = 40;

/// Deterministic severity tier for a vehicle warning (`Critical < Caution < Info`).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum WarningSeverity {
    /// Immediate safety or engine-damage threat (crimson `#F87171`; triggers Pass-3 modal on rising edge).
    Critical = 0,
    /// Service or system-fault caution (amber `#F59E0B`; quiet Maintenance badge only, zero modal/toast).
    Caution = 1,
    /// Informational notice (sky/ice `#7DD3FC`; quiet Maintenance badge only, zero modal/toast).
    Info = 2,
}

impl WarningSeverity {
    /// Short uppercase right-column severity label in the Warnings List.
    #[inline]
    pub const fn tag(self) -> &'static str {
        match self {
            Self::Critical => "CRITICAL",
            Self::Caution => "CAUTION",
            Self::Info => "INFO",
        }
    }
}

/// Procedural vector telltale icon category rendered without raster assets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WarningIconKind {
    Oil,
    GlowPlug,
    Coolant,
    Battery,
    Brake,
    Engine,
    Tpms,
    Fuel,
    Adas,
    Snowflake,
    Washer,
    WarningTriangle,
}

/// Stable identifier for every mapped vehicle warning across `0x0022`, `0x001B`, and `0x001A`.
///
/// Discriminants (`0..40`) match exact priority index in [`WARNING_CATALOG`] and bit position in
/// `u64` active/acknowledgment bitsets.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WarningId {
    // ── Critical (0..9) ─────────────────────────────────────────────────────
    OilPressure = 0,
    BrakeFluidLow = 1,
    EpbRed = 2,
    CoolantTempHigh = 3,
    BrakeSwitchFail = 4,
    RegenBrakeFail = 5,
    BatteryCharging = 6,
    ActiveBonnet = 7,
    EngineOverRev = 8,

    // ── Caution (9..36) ─────────────────────────────────────────────────────
    Tpms = 9,
    TpmsMalfunction = 10,
    CheckEngine = 11,
    ElectronicThrottle = 12,
    EpbMalfunction = 13,
    BrakeBoosterVacuum = 14,
    OilLevel = 15,
    OilLevelPowertrain = 16,
    OilPressureSolenoid = 17,
    OilDeteriorate = 18,
    LowFuel = 19,
    BatteryManagement = 20,
    AwdSystem = 21,
    RunFlatTire = 22,
    ParticulateFilter = 23,
    FuelFilter = 24,
    FuelSediment = 25,
    FuelCapOff = 26,
    AdasPreCollisionFault = 27,
    AdasScbsUnavailable = 28,
    AdasScbsBlocked = 29,
    AdasRadarBlocked = 30,
    AdasCameraOvertemp = 31,
    AdasCruiseFault = 32,
    AdasDistanceFault = 33,
    HeadlightFault = 34,
    GlobalConfig = 35,

    // ── Info (36..40) ───────────────────────────────────────────────────────
    FreezeIce = 36,
    WasherFluidLow = 37,
    GlowPlug = 38,
    AfterRunCooling = 39,
}

impl WarningId {
    /// Stable priority index (`0..40`) into [`WARNING_CATALOG`].
    #[inline]
    pub const fn index(self) -> usize {
        self as usize
    }

    /// Single-bit mask for `u64` active & acknowledgment bitsets.
    #[inline]
    pub const fn bit(self) -> u64 {
        1u64 << (self as u8)
    }

    /// Static clean-room catalog entry for this warning.
    #[inline]
    pub const fn spec(self) -> &'static WarningSpec {
        &WARNING_CATALOG[self.index()]
    }

    /// Severity tier of this warning.
    #[inline]
    pub const fn severity(self) -> WarningSeverity {
        self.spec().severity
    }

    /// True iff this warning is `WarningSeverity::Critical`.
    #[inline]
    pub const fn is_critical(self) -> bool {
        matches!(self.severity(), WarningSeverity::Critical)
    }
}

/// Static metadata and clean-room driver guidance for one [`WarningId`].
#[derive(Debug, Clone, Copy)]
pub struct WarningSpec {
    pub id: WarningId,
    pub severity: WarningSeverity,
    pub icon: WarningIconKind,
    pub title: &'static str,
    pub action: &'static str,
    pub guidance: &'static str,
    pub subsystem: &'static str,
    pub eyebrow: &'static str,
}

/// Complete priority-sorted catalog of all 40 mapped vehicle warnings (`Critical` -> `Caution` -> `Info`).
pub const WARNING_CATALOG: [WarningSpec; WARNING_CATALOG_LEN] = [
    // ── Critical (0..9) ─────────────────────────────────────────────────────
    WarningSpec {
        id: WarningId::OilPressure,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Oil,
        title: "Low Engine Oil Pressure",
        action: "Pull over safely and stop the engine immediately.",
        guidance: "Oil pressure has dropped below safe operating limits. Continuing to drive can cause severe internal engine damage. Check the oil level once parked and arrange service if pressure stays low.",
        subsystem: "Engine Lubrication",
        eyebrow: "CRITICAL · STOP SAFELY",
    },
    WarningSpec {
        id: WarningId::BrakeFluidLow,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Brake,
        title: "Low Brake Fluid",
        action: "Slow down smoothly and pull over as soon as safe.",
        guidance: "Brake hydraulic fluid is below the minimum reserve mark. Stopping distances may increase or pedal feel may soften. Inspect the reservoir and have the braking system checked before driving.",
        subsystem: "Hydraulic Brakes",
        eyebrow: "CRITICAL · BRAKES",
    },
    WarningSpec {
        id: WarningId::EpbRed,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Brake,
        title: "Brake System Warning",
        action: "Stop safely and inspect the parking and service brakes.",
        guidance: "The braking or electronic parking brake system reports a critical alert. Confirm the parking brake is fully released before driving, and arrange immediate brake inspection if the warning remains.",
        subsystem: "Brake System",
        eyebrow: "CRITICAL · BRAKES",
    },
    WarningSpec {
        id: WarningId::CoolantTempHigh,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Coolant,
        title: "Engine Coolant Overheating",
        action: "Pull over safely and let the engine cool down.",
        guidance: "Engine temperature has exceeded normal operating limits. Turn off air conditioning, stop in a safe area, and let the engine cool completely before opening the hood or checking coolant.",
        subsystem: "Engine Cooling",
        eyebrow: "CRITICAL · ENGINE TEMP",
    },
    WarningSpec {
        id: WarningId::BrakeSwitchFail,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Brake,
        title: "Brake Pedal Switch Fault",
        action: "Drive cautiously and have the brake switch serviced.",
        guidance: "The brake pedal sensor signal is inconsistent. Brake lamps, cruise control, or shift interlocks may behave unexpectedly. Verify rear brake lamps and schedule prompt inspection.",
        subsystem: "Brake Controls",
        eyebrow: "CRITICAL · BRAKES",
    },
    WarningSpec {
        id: WarningId::RegenBrakeFail,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Brake,
        title: "Regenerative Braking Fault",
        action: "Allow extra stopping distance and stop safely.",
        guidance: "Regenerative energy recovery braking is unavailable. Hydraulic friction brakes remain active, but pedal feel and deceleration effort may change. Have the system inspected promptly.",
        subsystem: "Regenerative Braking",
        eyebrow: "CRITICAL · BRAKES",
    },
    WarningSpec {
        id: WarningId::BatteryCharging,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Battery,
        title: "Charging System Malfunction",
        action: "Stop safely soon — battery is no longer charging.",
        guidance: "The vehicle charging circuit is not replenishing the 12 V battery. Turn off non-essential electrical accessories and drive directly to a safe stop before power reserves run low.",
        subsystem: "Electrical Charging",
        eyebrow: "CRITICAL · CHARGING",
    },
    WarningSpec {
        id: WarningId::ActiveBonnet,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::WarningTriangle,
        title: "Active Hood System Fault",
        action: "Have pedestrian protection hardware inspected soon.",
        guidance: "The active hood deployment system has recorded a fault or activation. Avoid high speeds if the hood has lifted and have the mechanism checked by a technician before continuing.",
        subsystem: "Pedestrian Protection",
        eyebrow: "CRITICAL · SAFETY",
    },
    WarningSpec {
        id: WarningId::EngineOverRev,
        severity: WarningSeverity::Critical,
        icon: WarningIconKind::Engine,
        title: "Engine Over-Speed Warning",
        action: "Ease off the accelerator and select a higher gear.",
        guidance: "Engine speed has reached its upper protective limit. Reduce throttle immediately or upshift to bring RPM back into the normal operating band and protect powertrain components.",
        subsystem: "Powertrain",
        eyebrow: "CRITICAL · ENGINE",
    },
    // ── Caution (9..36) ─────────────────────────────────────────────────────
    WarningSpec {
        id: WarningId::Tpms,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Tpms,
        title: "Low Tire Pressure",
        action: "Check and inflate all four tires when cool.",
        guidance: "The wheel-speed tire monitor detected a pressure drop or rolling mismatch. Inspect all four tires for damage, set cold pressures to the door-jamb label, then re-initialize the monitor.",
        subsystem: "Tire Pressure Monitor",
        eyebrow: "CAUTION · TIRES",
    },
    WarningSpec {
        id: WarningId::TpmsMalfunction,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Tpms,
        title: "TPMS System Malfunction",
        action: "Check tire pressures manually and schedule service.",
        guidance: "Tire pressure monitoring is unavailable due to a sensor or system fault. Check all four tire pressures manually with a gauge and have the monitor inspected soon.",
        subsystem: "Tire Pressure Monitor",
        eyebrow: "CAUTION · TIRES",
    },
    WarningSpec {
        id: WarningId::CheckEngine,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Engine,
        title: "Check Engine",
        action: "Avoid hard acceleration and schedule diagnostics.",
        guidance: "An emissions or powertrain control fault has been detected. Confirm the fuel cap is tight and avoid heavy throttle loads. If the indicator flashes or power drops, stop safely.",
        subsystem: "Engine Control",
        eyebrow: "CAUTION · POWERTRAIN",
    },
    WarningSpec {
        id: WarningId::ElectronicThrottle,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Engine,
        title: "Throttle Control Fault",
        action: "Drive gently — engine power may be reduced.",
        guidance: "Electronic throttle control has detected an abnormal sensor or actuator reading and may limit acceleration. Avoid highway merges and have the throttle assembly inspected soon.",
        subsystem: "Engine Control",
        eyebrow: "CAUTION · POWERTRAIN",
    },
    WarningSpec {
        id: WarningId::EpbMalfunction,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Brake,
        title: "Parking Brake Malfunction",
        action: "Park on level ground and schedule brake service.",
        guidance: "The electronic parking brake controller reported a fault and may not engage or release normally. Place the transmission firmly in Park and arrange service soon.",
        subsystem: "Parking Brake",
        eyebrow: "CAUTION · BRAKES",
    },
    WarningSpec {
        id: WarningId::BrakeBoosterVacuum,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Brake,
        title: "Brake Assist Vacuum Fault",
        action: "Expect firmer pedal effort and schedule service.",
        guidance: "The electric brake vacuum pump reported a malfunction. Power assist may feel reduced during repeated stops. Allow extra braking margin and have the booster checked.",
        subsystem: "Brake Assist",
        eyebrow: "CAUTION · BRAKES",
    },
    WarningSpec {
        id: WarningId::OilLevel,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Oil,
        title: "Engine Oil Level Warning",
        action: "Check engine oil level on level ground soon.",
        guidance: "The oil level monitor indicates oil is outside its normal range. Park on a flat surface, shut off the engine for several minutes, verify with the dipstick, and adjust as needed.",
        subsystem: "Engine Lubrication",
        eyebrow: "CAUTION · ENGINE OIL",
    },
    WarningSpec {
        id: WarningId::OilLevelPowertrain,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Oil,
        title: "Powertrain Oil Level Alert",
        action: "Inspect engine oil level at your next stop.",
        guidance: "The powertrain controller flagged an abnormal oil level reading. Confirm oil level on flat ground once the engine rests, and have any persistent sensor or level issue checked.",
        subsystem: "Engine Lubrication",
        eyebrow: "CAUTION · ENGINE OIL",
    },
    WarningSpec {
        id: WarningId::OilPressureSolenoid,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Oil,
        title: "Oil Pressure Control Fault",
        action: "Avoid high RPM and have engine oil control checked.",
        guidance: "The variable oil pressure control solenoid reported a fault. The engine remains lubricated in fallback mode, but high-load driving should be avoided until serviced.",
        subsystem: "Engine Lubrication",
        eyebrow: "CAUTION · ENGINE OIL",
    },
    WarningSpec {
        id: WarningId::OilDeteriorate,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Oil,
        title: "Engine Oil Maintenance Due",
        action: "Schedule an engine oil and filter change soon.",
        guidance: "Calculated oil life has reached its service threshold based on mileage, driving cycles, and operating conditions. Replace the oil and reset the flexible oil monitor.",
        subsystem: "Maintenance Monitor",
        eyebrow: "CAUTION · SERVICE",
    },
    WarningSpec {
        id: WarningId::LowFuel,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Fuel,
        title: "Low Fuel Level",
        action: "Refuel at the next convenient station.",
        guidance: "Remaining fuel reserve is low. Refuel promptly to avoid running dry, which can interrupt fuel delivery and damage fuel-injection components.",
        subsystem: "Fuel System",
        eyebrow: "CAUTION · FUEL",
    },
    WarningSpec {
        id: WarningId::BatteryManagement,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Battery,
        title: "Battery Management Fault",
        action: "Have the 12 V battery and charging sensor checked.",
        guidance: "The battery monitoring system detected a degraded battery or sensor fault. Idle-stop and energy recovery features may be disabled until the battery system is serviced.",
        subsystem: "Electrical System",
        eyebrow: "CAUTION · BATTERY",
    },
    WarningSpec {
        id: WarningId::AwdSystem,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::WarningTriangle,
        title: "All-Wheel Drive Fault",
        action: "Drive cautiously — traction may be front-wheel only.",
        guidance: "The all-wheel drive coupling reported overheating or a system fault. If it overheated during wheelspin, allow it to cool; otherwise schedule drivetrain inspection.",
        subsystem: "Drivetrain",
        eyebrow: "CAUTION · DRIVETRAIN",
    },
    WarningSpec {
        id: WarningId::RunFlatTire,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Tpms,
        title: "Run-Flat Tire Alert",
        action: "Reduce speed and inspect tires promptly.",
        guidance: "A significant tire pressure loss has been detected. Keep speed moderate, avoid sharp maneuvers, and inspect or replace the affected tire before extended highway driving.",
        subsystem: "Tire Pressure Monitor",
        eyebrow: "CAUTION · TIRES",
    },
    WarningSpec {
        id: WarningId::ParticulateFilter,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Engine,
        title: "Particulate Filter Service",
        action: "Drive steadily at highway speed or schedule service.",
        guidance: "The exhaust particulate filter has accumulated soot and needs regeneration. Steady moderate-speed driving can complete automatic cleaning; service is needed if the alert persists.",
        subsystem: "Exhaust Aftertreatment",
        eyebrow: "CAUTION · EMISSIONS",
    },
    WarningSpec {
        id: WarningId::FuelFilter,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Fuel,
        title: "Fuel Filter Maintenance",
        action: "Schedule fuel filter inspection or replacement.",
        guidance: "The fuel filter indicates restriction or scheduled service due. Replacing the filter promptly protects injectors and keeps engine response smooth.",
        subsystem: "Fuel System",
        eyebrow: "CAUTION · FUEL",
    },
    WarningSpec {
        id: WarningId::FuelSediment,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Fuel,
        title: "Water in Fuel Separator",
        action: "Drain the fuel water separator promptly.",
        guidance: "Accumulated water has been detected in the fuel separator bowl. Avoid prolonged driving and have the separator drained soon to prevent fuel-system corrosion.",
        subsystem: "Fuel System",
        eyebrow: "CAUTION · FUEL",
    },
    WarningSpec {
        id: WarningId::FuelCapOff,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Fuel,
        title: "Fuel Cap Loose or Open",
        action: "Tighten the fuel filler cap until it clicks.",
        guidance: "An evaporative seal leak suggests the fuel filler cap is loose or missing. Stop safely, tighten the cap firmly until it clicks, and allow a few drive cycles to clear.",
        subsystem: "Fuel System",
        eyebrow: "CAUTION · FUEL",
    },
    WarningSpec {
        id: WarningId::AdasPreCollisionFault,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "Pre-Collision Brake Fault",
        action: "Remain alert — automatic brake assist is inactive.",
        guidance: "The forward pre-collision braking controller reported a fault. Standard manual braking works normally, but automatic collision mitigation is unavailable until serviced.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · DRIVER ASSIST",
    },
    WarningSpec {
        id: WarningId::AdasScbsUnavailable,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "City Brake Support Unavailable",
        action: "Maintain safe following distance manually.",
        guidance: "Low-speed forward collision braking is temporarily unavailable due to a sensor fault or operating condition. Manual brakes operate normally; inspect if the notice stays active.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · DRIVER ASSIST",
    },
    WarningSpec {
        id: WarningId::AdasScbsBlocked,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "Forward Brake Sensor Blocked",
        action: "Clean the upper windshield sensor area when parked.",
        guidance: "Dirt, rain, frost, or glare is obstructing the windshield optical sensor. Automatic low-speed braking will resume automatically once the glass clears.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · SENSOR",
    },
    WarningSpec {
        id: WarningId::AdasRadarBlocked,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "Front Radar Sensor Blocked",
        action: "Clear snow or debris from the front grille emblem.",
        guidance: "The front millimeter-wave radar is obstructed by weather or road grime. Adaptive cruise and forward distance alerts will return once the emblem surface is clean.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · SENSOR",
    },
    WarningSpec {
        id: WarningId::AdasCameraOvertemp,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "Forward Camera Overheated",
        action: "Assist resumes once the cabin and glass cool down.",
        guidance: "The upper-windshield sensing camera exceeded its operating temperature in direct sunlight. Lane and forward sensing features will re-enable automatically as it cools.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · SENSOR",
    },
    WarningSpec {
        id: WarningId::AdasCruiseFault,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "Adaptive Cruise Control Fault",
        action: "Control vehicle speed manually until serviced.",
        guidance: "Radar cruise control is temporarily disabled due to a system fault. Standard manual driving and braking remain unaffected; schedule diagnostics if the alert persists.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · DRIVER ASSIST",
    },
    WarningSpec {
        id: WarningId::AdasDistanceFault,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::Adas,
        title: "Distance Recognition Fault",
        action: "Monitor following distance manually.",
        guidance: "The forward headway recognition module reported an error. Distance guidance is unavailable while the fault is present; have the front sensor inspected if persistent.",
        subsystem: "Driver Assistance",
        eyebrow: "CAUTION · DRIVER ASSIST",
    },
    WarningSpec {
        id: WarningId::HeadlightFault,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::WarningTriangle,
        title: "Headlight System Fault",
        action: "Check exterior headlamps and leveling soon.",
        guidance: "The exterior lighting controller detected a lamp or adaptive leveling fault. Verify low and high beams before night driving and schedule repair as needed.",
        subsystem: "Exterior Lighting",
        eyebrow: "CAUTION · LIGHTING",
    },
    WarningSpec {
        id: WarningId::GlobalConfig,
        severity: WarningSeverity::Caution,
        icon: WarningIconKind::WarningTriangle,
        title: "Vehicle Configuration Fault",
        action: "Have vehicle control modules inspected.",
        guidance: "A vehicle module reported a configuration mismatch on the network. Some convenience or driver-assist functions may be limited until a technician verifies module coding.",
        subsystem: "Vehicle Network",
        eyebrow: "CAUTION · SYSTEM",
    },
    // ── Info (36..40) ───────────────────────────────────────────────────────
    WarningSpec {
        id: WarningId::FreezeIce,
        severity: WarningSeverity::Info,
        icon: WarningIconKind::Snowflake,
        title: "Possible Icy Road Conditions",
        action: "Drive smoothly — bridges and roads may be icy.",
        guidance: "Outside air temperature is near or below freezing. Road surfaces, overpasses, and shaded lanes may be slippery even when pavement appears clear.",
        subsystem: "Ambient Conditions",
        eyebrow: "NOTICE · ROAD SURFACE",
    },
    WarningSpec {
        id: WarningId::WasherFluidLow,
        severity: WarningSeverity::Info,
        icon: WarningIconKind::Washer,
        title: "Low Washer Fluid",
        action: "Refill windshield washer reservoir at your next stop.",
        guidance: "The windshield washer tank is running low. Top up with season-appropriate washer fluid to keep forward visibility clear in rain or road spray.",
        subsystem: "Washer & Wipers",
        eyebrow: "NOTICE · VISIBILITY",
    },
    WarningSpec {
        id: WarningId::GlowPlug,
        severity: WarningSeverity::Info,
        icon: WarningIconKind::GlowPlug,
        title: "Glow Plug Preheating",
        action: "Wait briefly for preheating to complete before start.",
        guidance: "Engine glow plugs are warming the combustion chambers for cold starting. Start the engine once the preheat indicator turns off.",
        subsystem: "Engine Starting",
        eyebrow: "NOTICE · POWERTRAIN",
    },
    WarningSpec {
        id: WarningId::AfterRunCooling,
        severity: WarningSeverity::Info,
        icon: WarningIconKind::Coolant,
        title: "Cooling Fan After-Run Active",
        action: "Normal post-drive cooling — no action needed.",
        guidance: "The cooling system is circulating air or coolant briefly to dissipate residual heat after driving. Keep hands clear of the engine bay while fans are active.",
        subsystem: "Engine Cooling",
        eyebrow: "NOTICE · COOLING",
    },
];

/// Fixed-capacity, zero-allocation frame snapshot of active vehicle warnings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActiveWarningsSnapshot {
    pub ids: [WarningId; MAX_ACTIVE_WARNINGS],
    pub len: u8,
    pub active_mask: u64,
    pub highest_severity: Option<WarningSeverity>,
    pub list_idx: usize,
    pub list_scroll_top: usize,
    pub detail_id: Option<WarningId>,
}

impl Default for ActiveWarningsSnapshot {
    fn default() -> Self {
        Self {
            ids: [WarningId::OilPressure; MAX_ACTIVE_WARNINGS],
            len: 0,
            active_mask: 0,
            highest_severity: None,
            list_idx: 0,
            list_scroll_top: 0,
            detail_id: None,
        }
    }
}

impl ActiveWarningsSnapshot {
    /// Active warning IDs sorted deterministically (`Critical` -> `Caution` -> `Info`).
    #[inline]
    pub fn as_slice(&self) -> &[WarningId] {
        &self.ids[..(self.len as usize).min(MAX_ACTIVE_WARNINGS)]
    }

    #[inline]
    pub const fn count(&self) -> usize {
        self.len as usize
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn contains(&self, id: WarningId) -> bool {
        (self.active_mask & id.bit()) != 0
    }

    #[inline]
    pub fn position(&self, id: WarningId) -> Option<usize> {
        self.as_slice().iter().position(|&w| w == id)
    }

    #[inline]
    pub fn top_warning(&self) -> Option<WarningId> {
        self.as_slice().first().copied()
    }
}

/// Evaluate all active warnings across `0x0022`, `0x001B`, and `0x001A` into a deterministic,
/// priority-sorted `u64` bitmask (strictly gated on each source's `valid_mask`).
pub fn compute_active_warning_mask(
    veh: &VehicleWarningsEvent,
    safety: &SafetyAdasEvent,
    body: &BodyLightingWipersEvent,
) -> u64 {
    let mut mask = 0u64;

    // 1. All 29 verified `EvtVehicleWarnings` (`0x0022`) telltales (already `valid_mask`-gated).
    let wbits = veh.active_warning_bits();
    if wbits != 0 {
        const WARN_MAP: [(u64, WarningId); 28] = [
            (WARN_OIL_PRESSURE, WarningId::OilPressure),
            (WARN_COOLANT_TEMP_HIGH, WarningId::CoolantTempHigh),
            (WARN_BATTERY_CHARGING, WarningId::BatteryCharging),
            (WARN_EPB_RED, WarningId::EpbRed),
            (WARN_BRAKE_SW_FAIL, WarningId::BrakeSwitchFail),
            (WARN_REGEN_BRK_FAIL, WarningId::RegenBrakeFail),
            (WARN_ACTIVE_BONNET, WarningId::ActiveBonnet),
            (WARN_OVER_REV, WarningId::EngineOverRev),
            (WARN_MIL, WarningId::CheckEngine),
            (WARN_LOW_FUEL, WarningId::LowFuel),
            (WARN_OIL_LEVEL, WarningId::OilLevel),
            (WARN_OIL_LEVEL_PT, WarningId::OilLevelPowertrain),
            (WARN_OIL_DETERIORATE, WarningId::OilDeteriorate),
            (WARN_OIL_PSOL, WarningId::OilPressureSolenoid),
            (WARN_ETC, WarningId::ElectronicThrottle),
            (WARN_DPF, WarningId::ParticulateFilter),
            (WARN_FUEL_FILTER, WarningId::FuelFilter),
            (WARN_SEDIMENT, WarningId::FuelSediment),
            (WARN_BMS, WarningId::BatteryManagement),
            (WARN_AWD_4X4, WarningId::AwdSystem),
            (WARN_EPB_MALFUNCTION, WarningId::EpbMalfunction),
            (WARN_EVP_MALFUNCTION, WarningId::BrakeBoosterVacuum),
            (WARN_RUNFLAT, WarningId::RunFlatTire),
            (WARN_FUEL_CAP_OFF, WarningId::FuelCapOff),
            (WARN_GLOBAL_CONFIG, WarningId::GlobalConfig),
            (WARN_GLOWPLUG, WarningId::GlowPlug),
            (WARN_AFTER_RUN_COOL, WarningId::AfterRunCooling),
            (WARN_FREEZE_ICE, WarningId::FreezeIce),
        ];
        for &(proto_bit, id) in &WARN_MAP {
            if (wbits & proto_bit) != 0 {
                mask |= id.bit();
            }
        }
        // HEV `0x0143` TPMS (`WARN_TPMS`): `tpms_state_raw in 2..=5` indicates TPMS system
        // malfunction; `1` (or `0` when injected without a raw sub-state) indicates low pressure.
        if (wbits & WARN_TPMS) != 0 {
            if matches!(veh.tpms_state_raw, 2..=5) {
                mask |= WarningId::TpmsMalfunction.bit();
            } else {
                mask |= WarningId::Tpms.bit();
            }
        }
    }

    // 2. `EvtSafetyAndAdas` (`0x001B`): non-HEV `0x0120` indirect TPMS + all 7 `ADAS_FAULT_*`
    //    bits (strictly per-group `valid_mask` gated; fail-closed on `0` and `3+` SNA).
    if (safety.valid_mask & SAFETY_VALID_TPMS) != 0 {
        match safety.tpms_display {
            1 => mask |= WarningId::Tpms.bit(),
            2 => mask |= WarningId::TpmsMalfunction.bit(),
            0 => match safety.tpms_lamp {
                2 => mask |= WarningId::TpmsMalfunction.bit(),
                1 => mask |= WarningId::Tpms.bit(),
                0 if safety.tpms_buzzer == 1 => mask |= WarningId::Tpms.bit(),
                _ => {}
            },
            _ => {}
        }
    }
    if (safety.valid_mask & SAFETY_VALID_SCBS) != 0 {
        if (safety.adas_fault_flags & ADAS_FAULT_SCBS_UNAVAIL) != 0 {
            mask |= WarningId::AdasScbsUnavailable.bit();
        }
        if (safety.adas_fault_flags & ADAS_FAULT_SCBS_BLOCKED) != 0 {
            mask |= WarningId::AdasScbsBlocked.bit();
        }
        if (safety.adas_fault_flags & ADAS_FAULT_CAM_OVERTEMP) != 0 {
            mask |= WarningId::AdasCameraOvertemp.bit();
        }
    }
    if (safety.valid_mask & SAFETY_VALID_SMARTBRAKE) != 0 {
        if (safety.adas_fault_flags & ADAS_FAULT_ACC_FAIL) != 0 {
            mask |= WarningId::AdasCruiseFault.bit();
        }
        if (safety.adas_fault_flags & ADAS_FAULT_PCS_FAIL) != 0 {
            mask |= WarningId::AdasPreCollisionFault.bit();
        }
    }
    if (safety.valid_mask & SAFETY_VALID_CCM) != 0 {
        if (safety.adas_fault_flags & ADAS_FAULT_RADAR_BLOCKED) != 0 {
            mask |= WarningId::AdasRadarBlocked.bit();
        }
        if (safety.adas_fault_flags & ADAS_FAULT_DRSS_FAIL) != 0 {
            mask |= WarningId::AdasDistanceFault.bit();
        }
    }

    // 3. Strictly non-overlapping `EvtBodyLightingWipers` (`0x001A`) fault indicators
    //    (strictly `== 1` active/low; fail-closed on `0` normal, `2` unused/unequipped, and `3+` SNA;
    //    never duplicates `0x0022` oil pressure).
    if (body.valid_mask & BODY_VALID_LIGHTS_WIPERS) != 0 {
        if body.brake_fluid_level == 1 {
            mask |= WarningId::BrakeFluidLow.bit();
        }
        if body.washer_fluid_level == 1 {
            mask |= WarningId::WasherFluidLow.bit();
        }
    }
    if (body.valid_mask & BODY_VALID_FBCM) != 0
        && (body.exterior_lamp_mask & EXT_LAMP_HEADLIGHT_FAULT) != 0
    {
        mask |= WarningId::HeadlightFault.bit();
    }

    mask
}

/// Populate a deterministic priority-sorted [`ActiveWarningsSnapshot`] from `active_mask`.
pub fn build_active_warnings_snapshot(
    active_mask: u64,
    list_idx: usize,
    list_scroll_top: usize,
    detail_id: Option<WarningId>,
) -> ActiveWarningsSnapshot {
    let mut ids = [WarningId::OilPressure; MAX_ACTIVE_WARNINGS];
    let mut len = 0usize;
    let mut highest: Option<WarningSeverity> = None;

    for spec in &WARNING_CATALOG {
        if (active_mask & spec.id.bit()) != 0 && len < MAX_ACTIVE_WARNINGS {
            ids[len] = spec.id;
            if highest.is_none() {
                highest = Some(spec.severity);
            }
            len += 1;
        }
    }

    let clamped_idx = if len == 0 { 0 } else { list_idx.min(len - 1) };
    let clamped_scroll = if len <= 4 {
        0
    } else {
        list_scroll_top.min(len - 4)
    };
    let active_detail = detail_id.filter(|id| (active_mask & id.bit()) != 0);

    ActiveWarningsSnapshot {
        ids,
        len: len as u8,
        active_mask,
        highest_severity: highest,
        list_idx: clamped_idx,
        list_scroll_top: clamped_scroll,
        detail_id: active_detail,
    }
}

/// Return the bitmask of all active `Critical`-severity warnings in `active_mask`.
#[inline]
pub fn active_critical_mask(active_mask: u64) -> u64 {
    if active_mask == 0 {
        return 0;
    }
    let mut crit = 0u64;
    for spec in &WARNING_CATALOG {
        if spec.severity != WarningSeverity::Critical {
            break;
        }
        let bit = spec.id.bit();
        if (active_mask & bit) != 0 {
            crit |= bit;
        }
    }
    crit
}

/// Return the highest-priority active `Critical` warning not yet acknowledged in `acked_mask`.
#[inline]
pub fn first_unacked_critical(active_mask: u64, acked_mask: u64) -> Option<WarningId> {
    let unacked = active_mask & !acked_mask;
    if unacked == 0 {
        return None;
    }
    for spec in &WARNING_CATALOG {
        if spec.severity != WarningSeverity::Critical {
            break;
        }
        if (unacked & spec.id.bit()) != 0 {
            return Some(spec.id);
        }
    }
    None
}

/// Compute a safe, scroll-windowed `(list_idx, list_scroll_top)` pair for `Warnings List`.
#[inline]
pub fn clamp_warnings_list_window(
    idx: usize,
    scroll_top: usize,
    total_len: usize,
    visible_rows: usize,
) -> (usize, usize) {
    if total_len == 0 {
        return (0, 0);
    }
    let clamped_idx = idx.min(total_len - 1);
    let vis = visible_rows.max(1);
    if total_len <= vis {
        return (clamped_idx, 0);
    }
    let max_top = total_len - vis;
    let mut top = scroll_top.min(max_top);
    if clamped_idx < top {
        top = clamped_idx;
    } else if clamped_idx >= top + vis {
        top = clamped_idx + 1 - vis;
    }
    (clamped_idx, top.min(max_top))
}
