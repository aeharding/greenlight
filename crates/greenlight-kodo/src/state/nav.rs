//! Fixed-capacity, zero-allocation typed navigation stack (`NavStack`) for Kodo Obsidian (Wave 32).
//!
//! Hierarchical screens (`Home`, `CarPlay`, `Fm`, `Maps`, `Vehicle`, `VehicleMaintDetail`,
//! `Settings`, `SettingsGroup`, `CarPlayStandby`) live strictly on `NavStack`.
//! Priority overlays (`Reverse`, `ConfirmDialog`, `HomeDeviceHorizon`, `BootVeil`) layer above
//! the route stack without mutating or losing underlying route history.

use super::data::SettingCategoryId;
use super::types::{Screen, VehicleTab};
use super::vehicle::MaintenanceServiceId;
use super::warnings::WarningId;

/// Maximum hierarchical navigation depth (`Home -> App -> SubPage -> SubModal`, strictly zero-alloc).
pub const NAV_STACK_CAP: usize = 4;

/// Typed hierarchical route in the Kodo navigation stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NavRoute {
    Home,
    CarPlay,
    Fm,
    Maps,
    Vehicle(VehicleTab),
    VehicleMaintDetail(MaintenanceServiceId),
    VehicleWarningsList,
    VehicleWarningDetail(WarningId),
    Settings(SettingCategoryId),
    /// Extensible sub-page route for Settings sub-groups / detail views (ready for Wave 32B).
    SettingsGroup(u8),
    CarPlayStandby,
}

impl NavRoute {
    /// Underlying [`Screen`] plane rendered for this route.
    #[inline]
    pub const fn screen(self) -> Screen {
        match self {
            Self::Home => Screen::Home,
            Self::CarPlay => Screen::CarPlay,
            Self::Fm => Screen::Fm,
            Self::Maps => Screen::Maps,
            Self::Vehicle(_)
            | Self::VehicleMaintDetail(_)
            | Self::VehicleWarningsList
            | Self::VehicleWarningDetail(_) => Screen::Vehicle,
            Self::Settings(_) | Self::SettingsGroup(_) => Screen::Settings,
            Self::CarPlayStandby => Screen::CarPlayStandby,
        }
    }
}

/// Fixed-capacity zero-allocation navigation stack (`len` is always `1..=NAV_STACK_CAP`).
///
/// Invariant: index `0` is always a valid root route ([`NavRoute::Home`]), and `len` is
/// strictly within `1..=NAV_STACK_CAP`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavStack {
    entries: [NavRoute; NAV_STACK_CAP],
    len: u8,
}

impl Default for NavStack {
    fn default() -> Self {
        Self::new()
    }
}

impl NavStack {
    /// Create a fresh stack rooted at [`NavRoute::Home`] (`len == 1`).
    #[inline]
    pub const fn new() -> Self {
        Self {
            entries: [NavRoute::Home; NAV_STACK_CAP],
            len: 1,
        }
    }

    /// Number of active routes on the stack (`1..=NAV_STACK_CAP`).
    #[inline]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Always `false` (root route is always present).
    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Current stack depth (`1..=NAV_STACK_CAP`).
    #[inline]
    pub const fn depth(&self) -> u8 {
        self.len
    }

    /// Active route at the top of the stack.
    #[inline]
    pub const fn top(&self) -> NavRoute {
        let idx = if self.len == 0 {
            0
        } else {
            (self.len - 1) as usize
        };
        self.entries[idx]
    }

    /// Immediate parent route beneath `top()`, if `len >= 2`.
    #[inline]
    pub const fn parent(&self) -> Option<NavRoute> {
        if self.len >= 2 {
            Some(self.entries[(self.len - 2) as usize])
        } else {
            None
        }
    }

    /// Active routes slice from root (`[0]`) to top (`[len - 1]`).
    #[inline]
    pub fn as_slice(&self) -> &[NavRoute] {
        &self.entries[..(self.len as usize).min(NAV_STACK_CAP)]
    }

    /// Push `route` onto the stack (idempotent if already on top; bounded to `NAV_STACK_CAP`).
    pub fn push(&mut self, route: NavRoute) -> bool {
        if self.top() == route {
            return false;
        }
        let n = (self.len as usize).min(NAV_STACK_CAP);
        if n < NAV_STACK_CAP {
            self.entries[n] = route;
            self.len = (n + 1) as u8;
            true
        } else {
            self.entries[NAV_STACK_CAP - 1] = route;
            true
        }
    }

    /// Pop the top route if `len > 1`, returning the popped route (root `Home` is never popped).
    pub fn pop(&mut self) -> Option<NavRoute> {
        if self.len <= 1 {
            return None;
        }
        let popped = self.top();
        self.len -= 1;
        Some(popped)
    }

    /// Replace the top route in-place while strictly preserving the root `entries[0] == Home` invariant.
    #[inline]
    pub fn replace_top(&mut self, route: NavRoute) {
        if self.len <= 1 {
            self.reset_to(route);
        } else {
            let idx = ((self.len - 1) as usize).min(NAV_STACK_CAP - 1);
            self.entries[idx] = route;
        }
    }

    /// Reset to `[Home]` if `route == NavRoute::Home`, else `[Home, route]`.
    #[inline]
    pub fn reset_to(&mut self, route: NavRoute) {
        self.entries[0] = NavRoute::Home;
        if route == NavRoute::Home {
            self.len = 1;
        } else {
            self.entries[1] = route;
            self.len = 2;
        }
    }

    /// Set the stack cleanly to `[Home, parent, child]` (3-level route hierarchy).
    #[inline]
    pub fn reset_two_under_home(&mut self, parent: NavRoute, child: NavRoute) {
        self.entries[0] = NavRoute::Home;
        self.entries[1] = parent;
        self.entries[2] = child;
        self.len = 3;
    }

    /// Set the stack cleanly to `[Home, a, b, c]` (4-level route hierarchy).
    #[inline]
    pub fn reset_three_under_home(&mut self, a: NavRoute, b: NavRoute, c: NavRoute) {
        self.entries[0] = NavRoute::Home;
        self.entries[1] = a;
        self.entries[2] = b;
        self.entries[3] = c;
        self.len = 4;
    }
}
