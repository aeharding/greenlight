// SPDX-License-Identifier: GPL-3.0-or-later
//! Pure Layer-2 Guest UI, HUD, App Registry, and Resource-Ownership types.
//!
//! Hardware/wire types (`CarKey`, `AudioStream`, `AudioEqParam`, `VehicleSettingKey`,
//! `HalCommand`, `HalEvent`, `HalHello`, etc.) live canonically in `mzd-protocol`.
//! This module retains strictly the 6 Guest-only types used across Greenlight crates:
//! - [`HudManeuver`] (plus [`HudCommand`] for native Maps / CarPlay TBT -> daemon routing)
//! - [`ProjectionKind`]
//! - [`ResourceOwner`]
//! - [`WakeReason`]
//! - [`AppCategory`], [`AppDescriptor`], [`AppRegistry`]
//! - [`AutoScreenOffTimeout`]

use serde::{Deserialize, Serialize};

/// Turn-by-turn navigation maneuver icon / instruction for Kodo Maps & ADD HUD.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HudManeuver {
    Straight,
    SlightLeft,
    Left,
    SharpLeft,
    SlightRight,
    Right,
    SharpRight,
    UTurnLeft,
    UTurnRight,
    RoundaboutExit(u8),
    MergeLeft,
    MergeRight,
    KeepLeft,
    KeepRight,
    Arrive,
    OffRoute,
}

/// Guest-internal HUD guidance command emitted by offline Maps / CarPlay TBT mappers.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum HudCommand {
    SetNavGuidance {
        active: bool,
        maneuver: HudManeuver,
        distance_m: u32,
        road_name: Option<String>,
        speed_limit_kph: Option<u16>,
    },
    SetHudBrightness {
        percent: u8,
    },
    ClearHud,
}

/// Pluggable projection provider kind (Wireless CarPlay / Wireless Android Auto).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ProjectionKind {
    CarPlay,
    AndroidAuto,
}

/// Active owner of a CarPlay / Native shared automotive resource (Apple CarPlay Modes spec).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ResourceOwner {
    #[default]
    Native,
    CarPlay,
}

/// Reason a dimmed/sleeping display woke back up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WakeReason {
    CommanderInput,
    TouchTap,
    ReverseGear,
    NavigationManeuver,
    TelephonyOrVoice,
    AudioControl,
    DaylightTransition,
    Manual,
}

/// Auto screen-off inactivity delay for night-driving mode (GitHub Issue #1).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum AutoScreenOffTimeout {
    #[default]
    Off,
    Sec15,
    Sec30,
    Sec60,
    Sec120,
}

impl AutoScreenOffTimeout {
    pub const fn as_ms(self) -> Option<u64> {
        match self {
            Self::Off => None,
            Self::Sec15 => Some(15_000),
            Self::Sec30 => Some(30_000),
            Self::Sec60 => Some(60_000),
            Self::Sec120 => Some(120_000),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AppCategory {
    Projection,
    Safety,
    Media,
    Navigation,
    Vehicle,
    Plugin,
}

/// Metadata descriptor for built-in and third-party Greenlight OS applications.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AppDescriptor {
    pub id: String,
    pub title: String,
    pub category: AppCategory,
    pub priority: u8,
    pub supports_commander_knob: bool,
    pub supports_touch: bool,
}

/// Deterministic, priority-sorted registry for built-in and extensible apps.
#[derive(Debug, Default, Clone)]
pub struct AppRegistry {
    apps: Vec<AppDescriptor>,
}

impl AppRegistry {
    pub fn new() -> Self {
        Self { apps: Vec::new() }
    }

    pub fn with_builtin_defaults() -> Self {
        let mut reg = Self::new();
        for app in [
            AppDescriptor {
                id: "greenlight.carplay".into(),
                title: "CarPlay".into(),
                category: AppCategory::Projection,
                priority: 10,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.entertainment".into(),
                title: "Entertainment".into(),
                category: AppCategory::Media,
                priority: 20,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.camera".into(),
                title: "Camera".into(),
                category: AppCategory::Safety,
                priority: 30,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.navigation".into(),
                title: "Navigation".into(),
                category: AppCategory::Navigation,
                priority: 40,
                supports_commander_knob: true,
                supports_touch: true,
            },
            AppDescriptor {
                id: "greenlight.settings".into(),
                title: "Settings".into(),
                category: AppCategory::Vehicle,
                priority: 50,
                supports_commander_knob: true,
                supports_touch: true,
            },
        ] {
            reg.register(app);
        }
        reg
    }

    /// Register or replace an app by `id`, maintaining stable ascending priority order.
    pub fn register(&mut self, app: AppDescriptor) {
        if let Some(existing) = self.apps.iter_mut().find(|a| a.id == app.id) {
            *existing = app;
        } else {
            self.apps.push(app);
        }
        self.apps.sort_by_key(|a| a.priority);
    }

    pub fn unregister(&mut self, id: &str) -> bool {
        let before = self.apps.len();
        self.apps.retain(|a| a.id != id);
        self.apps.len() != before
    }

    pub fn get(&self, id: &str) -> Option<&AppDescriptor> {
        self.apps.iter().find(|a| a.id == id)
    }

    pub fn list(&self) -> &[AppDescriptor] {
        &self.apps
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn app_registry_supports_priority_ordering_and_plugins() {
        let mut reg = AppRegistry::with_builtin_defaults();
        assert_eq!(reg.list().len(), 5);
        assert_eq!(reg.list()[0].id, "greenlight.carplay");

        reg.register(AppDescriptor {
            id: "community.obd2".into(),
            title: "Gauges".into(),
            category: AppCategory::Plugin,
            priority: 25,
            supports_commander_knob: true,
            supports_touch: true,
        });
        assert_eq!(reg.list().len(), 6);
        assert_eq!(reg.list()[2].id, "community.obd2");

        reg.register(AppDescriptor {
            id: "community.obd2".into(),
            title: "OBD-II Live".into(),
            category: AppCategory::Plugin,
            priority: 15,
            supports_commander_knob: true,
            supports_touch: true,
        });
        assert_eq!(reg.list().len(), 6);
        assert_eq!(reg.list()[1].title, "OBD-II Live");
        assert!(reg.unregister("community.obd2"));
        assert!(reg.get("community.obd2").is_none());
    }

    #[test]
    fn auto_screen_off_timeout_ms_mapping() {
        assert_eq!(AutoScreenOffTimeout::Off.as_ms(), None);
        assert_eq!(AutoScreenOffTimeout::Sec15.as_ms(), Some(15_000));
        assert_eq!(AutoScreenOffTimeout::Sec30.as_ms(), Some(30_000));
        assert_eq!(AutoScreenOffTimeout::Sec60.as_ms(), Some(60_000));
        assert_eq!(AutoScreenOffTimeout::Sec120.as_ms(), Some(120_000));
    }
}
