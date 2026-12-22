//! Capability-gated Settings layout, OEM EQ/HUD/BCM hydration, row mutators, and theme policy.

use mzd_protocol::{VehicleSettingKey, VehicleSettingValue};

use super::data::{
    AUDIO_EQ_UI_ORDER, AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP,
    CARPLAY_ROW_CLEAR_PAIRINGS, CARPLAY_ROW_COMMANDER_HOME, CARPLAY_ROW_PAIR_NEW,
    CARPLAY_STANDBY_PALETTE, CAT_AUDIO, CAT_CARPLAY, CAT_SYSTEM, HOME_ITEMS, KodoVehicleState,
    SETTINGS_CATS, SYSTEM_BCM_UI_ORDER, SYSTEM_ROW_BOOT_OPTIONS, SettingCategoryId, SettingRowId,
    StackStr, TonePalette, USB_AUDIO_PALETTE, VehicleSettingsGroup, audio_eq_param_slot,
    settings_cat_x, tone_palette, vehicle_setting_cycle_to_value, vehicle_setting_key_slot,
};
use super::nav::NavRoute;
use super::{
    AudioSource, CarPlayLinkStatus, ConfirmKind, HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS,
    HOME_STOP_VEHICLE, KodoAction, KodoEngine, KodoSettingValue, LifecycleOpKind, RowText,
    STANDBY_RECONNECT_HINT_SECS, Screen, SettingCategory, SettingKind, SettingRow,
    SettingsRowAction, SettingsZone, StandbyMode, UsbKeyKind,
};
use crate::layout::{
    SETTINGS_LIST_GROUP_SUBPAGE, SETTINGS_LIST_STANDARD, SETTINGS_LIST_VEHICLE_GROUPS,
    SettingsListLayout,
};

/// Internal target selector for mutating a Settings row either on a top-level category tab
/// or inside an open OEM `VehicleSettingsGroup` sub-page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SettingsRowTarget {
    Category(usize),
    VehicleGroup(VehicleSettingsGroup),
}

/// Computes the visual screen Y coordinate for `row_idx` inside the active Settings pane,
/// accounting for smooth inline phone row expansion (`+8 * expand_e` above, `+66 * expand_e` below)
/// and the active [`SettingsListLayout`] (standard tab, grouped Vehicle root, or group sub-page).
/// Shared identically by `renderer/settings.rs`, `state/settings.rs`, and `state/touch.rs`.
pub fn settings_row_screen_y_with_layout(
    rows: &[SettingRow],
    row_idx: usize,
    expanded_phone_idx: Option<usize>,
    expand_e: f32,
    scroll_y: f32,
    layout: SettingsListLayout,
) -> f32 {
    let mut cur_y = layout.row_top;
    for (i, r) in rows.iter().enumerate() {
        let is_exp = expanded_phone_idx.is_some()
            && matches!(r.id, SettingRowId::CarPlayPairedDevice(di) if Some(di) == expanded_phone_idx);
        if is_exp {
            cur_y += expand_e * 8.0;
        }
        if i == row_idx {
            return cur_y - scroll_y;
        }
        cur_y += layout.row_pitch
            + if is_exp {
                expand_e * crate::layout::PHONE_INLINE_EXPAND_EXTRA_H
            } else {
                0.0
            };
    }
    layout.row_top + (row_idx as f32) * layout.row_pitch - scroll_y
}

/// Computes the visual screen Y coordinate for `row_idx` using [`SETTINGS_LIST_STANDARD`].
pub fn settings_row_screen_y(
    rows: &[SettingRow],
    row_idx: usize,
    expanded_phone_idx: Option<usize>,
    expand_e: f32,
    scroll_y: f32,
) -> f32 {
    settings_row_screen_y_with_layout(
        rows,
        row_idx,
        expanded_phone_idx,
        expand_e,
        scroll_y,
        SETTINGS_LIST_STANDARD,
    )
}

fn format_group_count_hint(count: usize) -> RowText {
    use core::fmt::Write as _;
    let mut s = StackStr::<48>::new();
    let _ = write!(s, "{count}  ›");
    RowText::Dynamic(s)
}

impl KodoEngine {
    /// Look up the current live index of a Settings category (`Audio`, `Vehicle`, `Display`,
    /// `CarPlay`, `System`), invariant across 4-tab and 5-tab capability layouts.
    pub fn category_index(&self, id: SettingCategoryId) -> Option<usize> {
        self.settings.iter().position(|c| c.id == id)
    }

    /// Semantic [`SettingCategoryId`] of the currently selected Settings tab.
    #[inline]
    pub(crate) fn current_settings_cat_id(&self) -> SettingCategoryId {
        self.settings
            .get(self.set_cat_idx)
            .map(|c| c.id)
            .unwrap_or(SettingCategoryId::Audio)
    }

    /// Active OEM `VehicleSettingsGroup` when `NavStack` top is `NavRoute::SettingsGroup(g)`.
    #[inline]
    pub fn active_settings_group(&self) -> Option<VehicleSettingsGroup> {
        match self.nav_stack.top() {
            NavRoute::SettingsGroup(raw) => VehicleSettingsGroup::from_u8(raw),
            _ => None,
        }
    }

    /// True when `Settings -> Vehicle` shows the grouped OEM sub-group list (`>= 2` non-empty
    /// groups) rather than single-group flat bypass (`<= 1` non-empty group).
    #[inline]
    pub fn is_vehicle_group_mode(&self) -> bool {
        self.vehicle_group_mode
    }

    /// Read-only slice of rows belonging to OEM `VehicleSettingsGroup` `group` (populated when
    /// `is_vehicle_group_mode()` is true; empty in single-group bypass mode).
    #[inline]
    pub fn vehicle_group_rows(&self, group: VehicleSettingsGroup) -> &[SettingRow] {
        &self.vehicle_group_rows[group.index()]
    }

    /// Currently visible Settings row slice: the drilled-in `VehicleSettingsGroup`'s rows when
    /// inside `NavRoute::SettingsGroup(g)`, otherwise the selected top-level category's rows.
    #[inline]
    pub fn active_settings_rows(&self) -> &[SettingRow] {
        if let Some(group) = self.active_settings_group() {
            &self.vehicle_group_rows[group.index()]
        } else {
            self.settings
                .get(self.set_cat_idx)
                .map(|c| c.rows.as_slice())
                .unwrap_or(&[])
        }
    }

    #[inline]
    pub(crate) fn active_settings_target(&self) -> SettingsRowTarget {
        if let Some(group) = self.active_settings_group() {
            SettingsRowTarget::VehicleGroup(group)
        } else {
            SettingsRowTarget::Category(self.set_cat_idx)
        }
    }

    #[inline]
    fn rows_for_target(&self, target: SettingsRowTarget) -> &[SettingRow] {
        match target {
            SettingsRowTarget::Category(cat_idx) => self
                .settings
                .get(cat_idx)
                .map(|c| c.rows.as_slice())
                .unwrap_or(&[]),
            SettingsRowTarget::VehicleGroup(group) => &self.vehicle_group_rows[group.index()],
        }
    }

    #[inline]
    fn rows_for_target_mut(&mut self, target: SettingsRowTarget) -> &mut [SettingRow] {
        match target {
            SettingsRowTarget::Category(cat_idx) => self
                .settings
                .get_mut(cat_idx)
                .map(|c| c.rows.as_mut_slice())
                .unwrap_or(&mut []),
            SettingsRowTarget::VehicleGroup(group) => &mut self.vehicle_group_rows[group.index()],
        }
    }

    /// Active vertical layout metrics for the currently displayed Settings list.
    #[inline]
    pub fn settings_list_layout(&self) -> SettingsListLayout {
        if self.active_settings_group().is_some() {
            SETTINGS_LIST_GROUP_SUBPAGE
        } else if self.vehicle_group_mode
            && self.current_settings_cat_id() == SettingCategoryId::Vehicle
        {
            SETTINGS_LIST_VEHICLE_GROUPS
        } else {
            SETTINGS_LIST_STANDARD
        }
    }

    /// Push `NavRoute::SettingsGroup(group.as_u8())` onto `NavStack` and focus row 0 of `group`.
    pub(crate) fn open_vehicle_settings_group(&mut self, group: VehicleSettingsGroup) {
        if !self.vehicle_group_mode || self.vehicle_group_rows[group.index()].is_empty() {
            return;
        }
        let Some(v_idx) = self.category_index(SettingCategoryId::Vehicle) else {
            return;
        };
        self.collapse_expanded_phone(true);
        self.set_cat_idx = v_idx;
        self.set_zone = SettingsZone::Pane;
        self.set_row_idx = 0;
        self.set_scroll_idx = 0;
        self.nav_stack.reset_two_under_home(
            NavRoute::Settings(SettingCategoryId::Vehicle),
            NavRoute::SettingsGroup(group.as_u8()),
        );
        self.sync_settings_scroll(true);
        if let Some(norm) = self.focused_slider_norm() {
            self.springs.slider_norm.snap(norm);
        }
    }

    /// Pop `NavRoute::SettingsGroup(g)` back to `NavRoute::Settings(SettingCategoryId::Vehicle)`
    /// while restoring focus onto the exited group's row in `Vehicle` root.
    pub(crate) fn close_vehicle_settings_group(&mut self) {
        let popped_group = self.active_settings_group();
        if matches!(self.nav_stack.top(), NavRoute::SettingsGroup(_)) {
            let _ = self.nav_stack.pop();
        }
        if !matches!(self.nav_stack.top(), NavRoute::Settings(_)) {
            self.nav_stack
                .reset_to(NavRoute::Settings(self.current_settings_cat_id()));
        }
        self.set_zone = SettingsZone::Pane;
        if let Some(v_idx) = self.category_index(SettingCategoryId::Vehicle) {
            self.set_cat_idx = v_idx;
            if let Some(group) = popped_group
                && let Some(row_i) = self.settings[v_idx]
                    .rows
                    .iter()
                    .position(|r| r.id == SettingRowId::VehicleGroup(group))
            {
                self.set_row_idx = row_i;
            } else {
                self.set_row_idx = 0;
            }
        } else {
            self.set_row_idx = 0;
        }
        self.set_scroll_idx = 0;
        self.sync_settings_scroll(true);
    }

    /// Look up any Settings row by its stable [`SettingRowId`] across top-level tabs AND
    /// grouped `Settings -> Vehicle` sub-pages.
    pub fn find_setting_row(&self, id: SettingRowId) -> Option<&SettingRow> {
        self.settings
            .iter()
            .flat_map(|c| c.rows.iter())
            .chain(self.vehicle_group_rows.iter().flat_map(|g| g.iter()))
            .find(|r| r.id == id)
    }

    pub(super) fn find_setting_row_mut(&mut self, id: SettingRowId) -> Option<&mut SettingRow> {
        self.settings
            .iter_mut()
            .flat_map(|c| c.rows.iter_mut())
            .chain(
                self.vehicle_group_rows
                    .iter_mut()
                    .flat_map(|g| g.iter_mut()),
            )
            .find(|r| r.id == id)
    }

    /// Read-only view of the currently applied capability-gated OEM vehicle state (`#31`).
    pub fn vehicle_state(&self) -> &KodoVehicleState {
        &self.vehicle_state
    }

    /// Dynamically synchronize Kodo Settings with live-verified OEM vehicle hardware capabilities
    /// (`#31` Track 3, Kodo Rule 05):
    /// - Rebuilds `Audio` with verified `VBS_AM` EQ controls at top (preserving `Nav Ducking` & `Startup Vol Cap`).
    /// - Dynamically inserts/updates/removes the 5th `Vehicle` tab (`Audio · Vehicle · Display · CarPlay · System`)
    ///   strictly when >=1 verified ADD HUD or BCM control is active.
    /// - Shows the read-only `Amplifier` row in `System` strictly when `VBS_AM` EQ is verified.
    /// - Preserves focused category/row identity and cleanly exits `Adjust` if a focused row disappears.
    pub fn apply_vehicle_capabilities(&mut self, next: KodoVehicleState) {
        self.vehicle_state = next;

        // Snapshot active group, category & row identity before structural rebuild
        let prev_group = self.active_settings_group();
        let prev_cat_id = self
            .settings
            .get(self.set_cat_idx)
            .map(|c| c.id)
            .unwrap_or(SettingCategoryId::Audio);
        let prev_row_id = self
            .active_settings_rows()
            .get(self.set_row_idx)
            .map(|r| r.id);

        // 1. Rebuild Audio tab: verified VBS_AM EQ rows first, then preserved Nav Ducking & Startup Vol Cap
        let nav_duck_row = self
            .find_setting_row(SettingRowId::AudioNavDucking)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_AUDIO].rows[AUDIO_ROW_NAV_DUCKING]);
        let startup_cap_row = self
            .find_setting_row(SettingRowId::AudioStartupVolCap)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_AUDIO].rows[AUDIO_ROW_STARTUP_VOL_CAP]);
        if let Some(audio_idx) = self.category_index(SettingCategoryId::Audio) {
            let rows = &mut self.settings[audio_idx].rows;
            rows.clear();
            for &param in &AUDIO_EQ_UI_ORDER {
                if next.eq_verified[audio_eq_param_slot(param)] {
                    rows.push(next.build_audio_eq_row(param));
                }
            }
            rows.push(nav_duck_row);
            rows.push(startup_cap_row);
        }

        // 2. Rebuild all 5 OEM-aligned Vehicle sub-groups (strictly zero-alloc into pre-allocated Vecs),
        //    auto-hiding empty groups and applying smart single-group bypass when only 1 group is live!
        //    Order: Audio · Vehicle · Display · Phones · System (156px pitch).
        let bcm_has_hud_brightness = vehicle_setting_key_slot(VehicleSettingKey::HudBrightness)
            .is_some_and(|s| next.bcm_verified[s]);
        let mut non_empty_groups = 0usize;
        let mut sole_group: Option<VehicleSettingsGroup> = None;
        for group in VehicleSettingsGroup::ALL {
            let g_rows = &mut self.vehicle_group_rows[group.index()];
            g_rows.clear();
            let mut inserted_hud_pct = false;
            for &key in group.keys() {
                if group == VehicleSettingsGroup::ActiveDrivingDisplay
                    && key == VehicleSettingKey::HudBrightness
                    && !bcm_has_hud_brightness
                    && next.hud_verified
                {
                    g_rows.push(next.build_hud_brightness_percent_row());
                    inserted_hud_pct = true;
                }
                if vehicle_setting_key_slot(key).is_some_and(|s| next.bcm_verified[s]) {
                    g_rows.push(next.build_vehicle_setting_row(key));
                }
            }
            if group == VehicleSettingsGroup::ActiveDrivingDisplay
                && next.hud_verified
                && !bcm_has_hud_brightness
                && !inserted_hud_pct
            {
                g_rows.push(next.build_hud_brightness_percent_row());
            }
            if !g_rows.is_empty() {
                non_empty_groups += 1;
                sole_group = Some(group);
            }
        }

        self.vehicle_group_mode = non_empty_groups >= 2;
        let existing_vehicle_idx = self.category_index(SettingCategoryId::Vehicle);
        if non_empty_groups > 0 {
            let mut vehicle_rows = core::mem::take(&mut self.vehicle_rows_scratch);
            vehicle_rows.clear();
            if self.vehicle_group_mode {
                for group in VehicleSettingsGroup::ALL {
                    let count = self.vehicle_group_rows[group.index()].len();
                    if count > 0 {
                        vehicle_rows.push(SettingRow {
                            id: SettingRowId::VehicleGroup(group),
                            label: RowText::Static(group.title()),
                            kind: SettingKind::Action {
                                hint: format_group_count_hint(count),
                                action: SettingsRowAction::OpenVehicleGroup(group),
                            },
                        });
                    }
                }
            } else if let Some(only_g) = sole_group {
                // Smart single-group bypass: move rows directly into Vehicle root and keep
                // `vehicle_group_rows` empty so zero duplicate rows exist in `find_setting_row`.
                vehicle_rows.extend_from_slice(&self.vehicle_group_rows[only_g.index()]);
                self.vehicle_group_rows[only_g.index()].clear();
            }

            if let Some(v_idx) = existing_vehicle_idx {
                self.settings[v_idx].rows.clear();
                self.settings[v_idx].rows.extend_from_slice(&vehicle_rows);
                self.vehicle_rows_scratch = vehicle_rows;
            } else {
                let mut rows = Vec::with_capacity(32);
                rows.extend_from_slice(&vehicle_rows);
                self.vehicle_rows_scratch = vehicle_rows;
                let insert_at = self
                    .category_index(SettingCategoryId::Audio)
                    .map(|i| i + 1)
                    .unwrap_or(0)
                    .min(self.settings.len());
                self.settings.insert(
                    insert_at,
                    SettingCategory {
                        id: SettingCategoryId::Vehicle,
                        name: SettingCategoryId::Vehicle.title(),
                        rows,
                    },
                );
            }
        } else if let Some(v_idx) = existing_vehicle_idx {
            let removed = self.settings.remove(v_idx);
            self.vehicle_rows_scratch = removed.rows;
            self.vehicle_rows_scratch.clear();
        }

        // 3. Rebuild System tab (capability-gated regional units at top, then USB Key, Amplifier,
        //    Storage, Greenlight, VIP Link & bottom Boot Options / Return to Mazda Connect)
        self.rebuild_system_settings_rows_inner();

        // 4. Restore focused group / category / row identity safely (zero orphaned SettingsGroup routes!)
        if let Some(open_group) = prev_group {
            if self.vehicle_group_mode
                && !self.vehicle_group_rows[open_group.index()].is_empty()
                && let Some(v_idx) = self.category_index(SettingCategoryId::Vehicle)
            {
                self.set_cat_idx = v_idx;
                let g_rows = &self.vehicle_group_rows[open_group.index()];
                if let Some(target_row_id) = prev_row_id
                    && let Some(new_row_idx) = g_rows.iter().position(|r| r.id == target_row_id)
                {
                    self.set_row_idx = new_row_idx;
                } else {
                    self.set_row_idx = self.set_row_idx.min(g_rows.len().saturating_sub(1));
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                }
            } else if let Some(v_idx) = self.category_index(SettingCategoryId::Vehicle) {
                // Open group became empty OR Vehicle collapsed to single-group bypass:
                // cleanly pop NavStack back to Settings(Vehicle) and exit Adjust!
                if matches!(self.nav_stack.top(), NavRoute::SettingsGroup(_)) {
                    let _ = self.nav_stack.pop();
                }
                if self.nav_stack.top() != NavRoute::Settings(SettingCategoryId::Vehicle) {
                    self.nav_stack
                        .reset_to(NavRoute::Settings(SettingCategoryId::Vehicle));
                }
                self.set_cat_idx = v_idx;
                self.set_zone = SettingsZone::Pane;
                let row_count = self.settings[v_idx].rows.len();
                if let Some(target_row_id) = prev_row_id
                    && let Some(new_row_idx) = self.settings[v_idx]
                        .rows
                        .iter()
                        .position(|r| r.id == target_row_id)
                {
                    self.set_row_idx = new_row_idx;
                } else {
                    self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
                }
                self.set_scroll_idx = 0;
            } else {
                // Vehicle tab disappeared completely
                self.set_cat_idx = 0;
                self.set_row_idx = 0;
                self.set_scroll_idx = 0;
                self.set_zone = SettingsZone::Rail;
                self.nav_stack
                    .reset_to(NavRoute::Settings(self.current_settings_cat_id()));
            }
        } else if let Some(new_cat_idx) = self.category_index(prev_cat_id) {
            self.set_cat_idx = new_cat_idx;
            let row_count = self.settings[new_cat_idx].rows.len();
            if let Some(target_row_id) = prev_row_id {
                if let Some(new_row_idx) = self.settings[new_cat_idx]
                    .rows
                    .iter()
                    .position(|r| r.id == target_row_id)
                {
                    self.set_row_idx = new_row_idx;
                } else {
                    self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
                    if self.set_zone == SettingsZone::Adjust {
                        self.set_zone = SettingsZone::Pane;
                    }
                }
            } else {
                self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
            }
        } else {
            self.set_cat_idx = 0;
            self.set_row_idx = 0;
            self.set_scroll_idx = 0;
            self.set_zone = SettingsZone::Rail;
            if matches!(
                self.nav_stack.top(),
                NavRoute::Settings(SettingCategoryId::Vehicle) | NavRoute::SettingsGroup(_)
            ) {
                self.nav_stack
                    .reset_to(NavRoute::Settings(self.current_settings_cat_id()));
            }
        }

        let snap_scroll = self.screen != Screen::Settings;
        self.sync_settings_scroll(snap_scroll);
        if snap_scroll {
            self.springs
                .cat_x
                .snap(settings_cat_x(self.set_cat_idx, self.settings.len()));
        }
        if let Some(norm) = self.focused_slider_norm() {
            if self.set_zone == SettingsZone::Adjust {
                self.springs.slider_norm.target = norm;
            } else {
                self.springs.slider_norm.snap(norm);
            }
        }
        self.sync_frame_immediate();
    }

    pub(super) fn rebuild_carplay_settings_rows(&mut self) {
        let mut cp_statuses = [(false, false); super::MAX_PAIRED_DEVICES_UI];
        for (i, slot) in cp_statuses
            .iter_mut()
            .enumerate()
            .take(self.paired_devices.len())
        {
            *slot = (
                self.is_device_carplay_connected(i),
                self.is_device_carplay_connecting(i),
            );
        }

        let Some(cp_cat_idx) = self.category_index(SettingCategoryId::CarPlay) else {
            return;
        };
        let cat = &mut self.settings[cp_cat_idx];
        // Preserve current Commander Home cycle preference across paired phone updates.
        let cmd_home_row = cat
            .rows
            .iter()
            .find(|r| r.id == SettingRowId::CarPlayCommanderHome)
            .copied()
            .unwrap_or(SETTINGS_CATS[CAT_CARPLAY].rows[CARPLAY_ROW_COMMANDER_HOME]);
        let pair_new_row = SETTINGS_CATS[CAT_CARPLAY].rows[CARPLAY_ROW_PAIR_NEW];
        let clear_pairings_row = SETTINGS_CATS[CAT_CARPLAY].rows[CARPLAY_ROW_CLEAR_PAIRINGS];

        cat.rows.clear();
        cat.rows.push(pair_new_row);

        for (i, dev) in self.paired_devices.iter().enumerate() {
            let (is_cp_conn, is_cp_connecting) = cp_statuses[i];
            let hint = if is_cp_conn {
                RowText::Static("Connected  ›")
            } else if is_cp_connecting {
                RowText::Static("Connecting…")
            } else {
                RowText::Static("CarPlay  ›")
            };
            cat.rows.push(SettingRow {
                id: SettingRowId::CarPlayPairedDevice(i),
                label: RowText::Dynamic(StackStr::from_str_trunc(dev.name.as_str())),
                kind: SettingKind::Action {
                    hint,
                    action: SettingsRowAction::ConnectPairedDevice(i),
                },
            });
        }

        cat.rows.push(cmd_home_row);
        cat.rows.push(SettingRow {
            id: SettingRowId::CarPlayStatus,
            label: RowText::Static("Status"),
            kind: SettingKind::Info {
                val: RowText::Dynamic(self.carplay_status_text),
            },
        });
        cat.rows.push(clear_pairings_row);

        if self.set_cat_idx == cp_cat_idx {
            let max_idx = cat.rows.len().saturating_sub(1);
            if self.set_row_idx > max_idx {
                self.set_row_idx = max_idx;
            }
            self.sync_settings_scroll(false);
        }
    }

    /// Rebuild `Settings -> System` in exact capability-gated order (#31, #55) with zero heap alloc:
    /// 1. [if verified Ed25519 USB Key] Update Greenlight (`vX.Y · USB ›`) / Reinstall from USB (`›`)
    /// 2. [if VBS_AM verified] Amplifier (Info)
    /// 3. Storage (Info)
    /// 4. Greenlight (Info)
    /// 5. MCU / VIP Link (Info)
    /// 6. Boot Options… (`›`, installed mode -> `mzd-boot` menu) OR Return to Mazda Connect (`›`, Live-USB Try)
    pub(super) fn rebuild_system_settings_rows_inner(&mut self) {
        let boot_row = if self.lifecycle.live_usb_try {
            SettingRow {
                id: SettingRowId::SystemRebootStock,
                label: RowText::Static("Return to Mazda Connect"),
                kind: SettingKind::Action {
                    hint: RowText::Static("›"),
                    action: SettingsRowAction::RebootToStock,
                },
            }
        } else {
            SETTINGS_CATS[CAT_SYSTEM].rows[SYSTEM_ROW_BOOT_OPTIONS]
        };
        let Some(sys_idx) = self.category_index(SettingCategoryId::System) else {
            return;
        };
        let rows = &mut self.settings[sys_idx].rows;
        rows.clear();

        // Wave 32B: OEM regional/cluster unit items placed cleanly at top of System (capability-gated).
        for &key in &SYSTEM_BCM_UI_ORDER {
            if vehicle_setting_key_slot(key).is_some_and(|s| self.vehicle_state.bcm_verified[s]) {
                rows.push(self.vehicle_state.build_vehicle_setting_row(key));
            }
        }

        if let Some(usb) = self.lifecycle.usb_key {
            let (label, hint) = match usb.kind {
                UsbKeyKind::Update => {
                    let mut h = StackStr::<48>::new();
                    if usb.version.is_empty() {
                        h.set_trunc("USB  ›");
                    } else {
                        use core::fmt::Write as _;
                        let _ = write!(h, "{} · USB  ›", usb.version.as_str());
                    }
                    (RowText::Static("Update Greenlight"), RowText::Dynamic(h))
                }
                UsbKeyKind::Reinstall => {
                    (RowText::Static("Reinstall from USB"), RowText::Static("›"))
                }
            };
            rows.push(SettingRow {
                id: SettingRowId::SystemUsbKey,
                label,
                kind: SettingKind::Action {
                    hint,
                    action: SettingsRowAction::UsbKey,
                },
            });
        }

        if self.vehicle_state.has_any_eq() {
            rows.push(SettingRow {
                id: SettingRowId::SystemAmplifier,
                label: RowText::Static("Amplifier"),
                kind: SettingKind::Info {
                    val: RowText::Static(if self.vehicle_state.bose_amp_present {
                        "Bose External"
                    } else {
                        "Standard"
                    }),
                },
            });
        }

        rows.push(SettingRow {
            id: SettingRowId::SystemStorage,
            label: RowText::Static("Storage"),
            kind: SettingKind::Info {
                val: RowText::Dynamic(self.system_storage_text),
            },
        });
        rows.push(SettingRow {
            id: SettingRowId::SystemOsVersion,
            label: RowText::Static("Greenlight"),
            kind: SettingKind::Info {
                val: RowText::Dynamic(self.system_os_text),
            },
        });
        rows.push(SettingRow {
            id: SettingRowId::SystemVipLink,
            label: RowText::Static("MCU / VIP Link"),
            kind: SettingKind::Info {
                val: RowText::Dynamic(self.system_vip_text),
            },
        });
        rows.push(boot_row);
    }

    pub(super) fn rebuild_system_settings_rows_preserving_focus(&mut self) {
        let Some(sys_idx) = self.category_index(SettingCategoryId::System) else {
            return;
        };
        let on_sys = self.active_settings_group().is_none() && self.set_cat_idx == sys_idx;
        let prev_row_id = if on_sys {
            self.settings[sys_idx]
                .rows
                .get(self.set_row_idx)
                .map(|r| r.id)
        } else {
            None
        };
        self.rebuild_system_settings_rows_inner();
        if on_sys {
            let row_count = self.settings[sys_idx].rows.len();
            if let Some(target_id) = prev_row_id {
                if let Some(new_idx) = self.settings[sys_idx]
                    .rows
                    .iter()
                    .position(|r| r.id == target_id)
                {
                    self.set_row_idx = new_idx;
                } else {
                    self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
                }
            } else {
                self.set_row_idx = self.set_row_idx.min(row_count.saturating_sub(1));
            }
            self.sync_settings_scroll(self.screen != Screen::Settings);
        }
    }

    pub(crate) fn activate_settings_action(&mut self, action: SettingsRowAction) {
        match action {
            SettingsRowAction::OpenVehicleGroup(group) => {
                self.open_vehicle_settings_group(group);
            }
            SettingsRowAction::PairNewIphone => {
                // Unified full-screen Pairing Horizon (blooms in-place on the exact same Curved Horizon,
                // returning cleanly to Settings -> Phones on Stop/Back!)
                self.start_pairing_horizon(Screen::Settings, false);
            }
            SettingsRowAction::ConnectPairedDevice(idx) => {
                if self.is_device_carplay_connecting(idx) {
                    self.cancel_connecting_device();
                } else {
                    self.initiate_connect_device(idx, true);
                }
            }
            SettingsRowAction::UsbKey => {
                let Some(usb) = self.lifecycle.usb_key else {
                    return;
                };
                if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::UsbUpdate) {
                    self.set_status_notice_for(reason.notice_text(LifecycleOpKind::UsbUpdate), 3.0);
                    return;
                }
                self.open_confirm(ConfirmKind::UsbUpdateConfirm {
                    kind: usb.kind,
                    version: usb.version,
                });
            }
            SettingsRowAction::BootOptions => {
                if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::BootOptions) {
                    self.set_status_notice_for(
                        reason.notice_text(LifecycleOpKind::BootOptions),
                        3.0,
                    );
                    return;
                }
                // Hand off directly to standalone `mzd-boot`'s interactive menu (Stock Mazda
                // Connect, Restore Factory, USB boot — zero double-confirm inside Greenlight and
                // zero transient ~200-500 ms "Opening Boot Options…" flash before LVDS blanks).
                self.push_action(KodoAction::RequestEnterBootMenu);
            }
            SettingsRowAction::RebootToStock => {
                if let Some(reason) = self.effective_interlock_block(LifecycleOpKind::RebootToStock)
                {
                    self.set_status_notice_for(
                        reason.notice_text(LifecycleOpKind::RebootToStock),
                        3.0,
                    );
                    return;
                }
                self.open_confirm(ConfirmKind::RebootToStock);
            }
            SettingsRowAction::ClearPairings => {
                self.open_confirm(ConfirmKind::ClearPairings);
            }
        }
    }

    /// 1-Row Lookahead Settings scroll window (keeping any inline-expanded phone action bar visible).
    pub(crate) fn sync_settings_scroll(&mut self, snap: bool) {
        self.set_scroll_inertia_vy = 0.0;
        let layout = self.settings_list_layout();
        let row_len = self.active_settings_rows().len();
        let max_top = row_len.saturating_sub(layout.visible_rows);
        let mut top = self.set_scroll_idx.min(max_top);

        if self.set_row_idx >= top + layout.visible_rows - 1 {
            top = self
                .set_row_idx
                .saturating_sub(layout.visible_rows - 2)
                .min(max_top);
        } else if self.set_row_idx <= top && top > 0 {
            top = self.set_row_idx.saturating_sub(1);
        }

        self.set_scroll_idx = top;
        let mut target_y = (top as f32) * layout.row_pitch;
        if self.active_settings_group().is_none()
            && let Some(exp_dev) = self.expanded_phone_idx
        {
            let rows = self.active_settings_rows();
            if let Some(exp_row_i) = rows
                .iter()
                .position(|r| r.id == SettingRowId::CarPlayPairedDevice(exp_dev))
            {
                let exp_y_unscrolled = settings_row_screen_y_with_layout(
                    rows,
                    exp_row_i,
                    Some(exp_dev),
                    1.0,
                    0.0,
                    layout,
                );
                let bottom_y = exp_y_unscrolled + 84.0 - target_y;
                if bottom_y > 446.0 {
                    target_y += bottom_y - 446.0;
                } else if exp_y_unscrolled - target_y < layout.row_top {
                    target_y = (exp_y_unscrolled - layout.row_top).max(0.0);
                }
            }
        }
        self.springs.set_scroll_y.target = target_y;
        if snap {
            self.springs.set_scroll_y.snap(target_y);
            let row_y = layout.row_top + (self.set_row_idx as f32) * layout.row_pitch;
            self.springs.row_y.snap(row_y);
        }
    }

    pub fn set_setting_cycle_silent(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        let target_row = if let Some(id) = SettingRowId::from_canonical(cat_idx, row_idx) {
            self.find_setting_row_mut(id)
        } else {
            self.settings
                .get_mut(cat_idx)
                .and_then(|c| c.rows.get_mut(row_idx))
        };
        if let Some(SettingRow {
            kind: SettingKind::Cycle { options, idx },
            ..
        }) = target_row
            && new_idx < options.len()
        {
            *idx = new_idx;
            self.sync_frame_immediate();
        }
    }

    pub fn set_setting_toggle_silent(&mut self, cat_idx: usize, row_idx: usize, new_on: bool) {
        let target_row = if let Some(id) = SettingRowId::from_canonical(cat_idx, row_idx) {
            self.find_setting_row_mut(id)
        } else {
            self.settings
                .get_mut(cat_idx)
                .and_then(|c| c.rows.get_mut(row_idx))
        };
        if let Some(SettingRow {
            kind: SettingKind::Toggle { on },
            ..
        }) = target_row
        {
            *on = new_on;
            self.sync_frame_immediate();
        }
    }

    /// Silently synchronize a Slider setting row without emitting `KodoAction::SettingChanged`
    /// or `KodoAction::SetNightTrim` (used for boot hydration from `greenlight-persist`).
    pub fn set_setting_slider_silent(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        let target_row = if let Some(id) = SettingRowId::from_canonical(cat_idx, row_idx) {
            self.find_setting_row_mut(id)
        } else {
            self.settings
                .get_mut(cat_idx)
                .and_then(|c| c.rows.get_mut(row_idx))
        };
        if let Some(SettingRow {
            kind: SettingKind::Slider { val, min, max, .. },
            ..
        }) = target_row
        {
            *val = new_val.clamp(*min, *max);
            self.sync_frame_immediate();
        }
    }

    pub(crate) fn vehicle_setting_block_notice(badge: &'static str) -> &'static str {
        match badge {
            "Ignition Required" => "Switch Ignition to ON to change vehicle settings",
            "Park Required" => "Shift to Park to change vehicle settings",
            other => other,
        }
    }

    pub(crate) fn set_row_toggle_in(
        &mut self,
        target: SettingsRowTarget,
        row_idx: usize,
        new_on: bool,
    ) {
        if let Some(row) = self.rows_for_target(target).get(row_idx)
            && let Some(badge) = self.setting_row_disabled_badge(row.id)
        {
            self.set_status_notice_for(Self::vehicle_setting_block_notice(badge), 3.0);
            return;
        }
        let mut changed_id: Option<SettingRowId> = None;
        if let Some(SettingRow {
            id,
            kind: SettingKind::Toggle { on },
            ..
        }) = self.rows_for_target_mut(target).get_mut(row_idx)
            && *on != new_on
        {
            *on = new_on;
            changed_id = Some(*id);
        }
        if let Some(row_id) = changed_id {
            let fallback_cat = match target {
                SettingsRowTarget::Category(c) => c,
                SettingsRowTarget::VehicleGroup(_) => self.set_cat_idx,
            };
            match row_id {
                SettingRowId::AudioEq(param) => {
                    let v = i8::from(new_on);
                    self.vehicle_state.set_eq_value(param, v);
                    self.push_action(KodoAction::SetAudioEq { param, value: v });
                }
                SettingRowId::VehicleSetting(key) => {
                    let v = KodoSettingValue::Bool(new_on);
                    self.vehicle_state.set_bcm_value(key, &v.to_hal());
                    self.push_action(KodoAction::SetVehicleSetting { key, value: v });
                }
                _ => {
                    let (canon_cat, canon_row) =
                        row_id.to_canonical().unwrap_or((fallback_cat, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: i32::from(new_on),
                    });
                }
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn set_setting_slider(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        self.set_row_slider_in(SettingsRowTarget::Category(cat_idx), row_idx, new_val);
    }

    pub(crate) fn set_row_slider_in(
        &mut self,
        target: SettingsRowTarget,
        row_idx: usize,
        new_val: i32,
    ) {
        if let Some(row) = self.rows_for_target(target).get(row_idx)
            && let Some(badge) = self.setting_row_disabled_badge(row.id)
        {
            self.set_status_notice_for(Self::vehicle_setting_block_notice(badge), 3.0);
            return;
        }
        let mut changed_id: Option<SettingRowId> = None;
        let mut clamped = new_val;
        if let Some(SettingRow {
            id,
            kind: SettingKind::Slider { val, min, max, .. },
            ..
        }) = self.rows_for_target_mut(target).get_mut(row_idx)
        {
            clamped = new_val.clamp(*min, *max);
            if *val != clamped {
                *val = clamped;
                changed_id = Some(*id);
            }
        }
        if let Some(row_id) = changed_id {
            let fallback_cat = match target {
                SettingsRowTarget::Category(c) => c,
                SettingsRowTarget::VehicleGroup(_) => self.set_cat_idx,
            };
            match row_id {
                SettingRowId::AudioEq(param) => {
                    let v = param.clamp(clamped as i8);
                    self.vehicle_state.set_eq_value(param, v);
                    self.push_action(KodoAction::SetAudioEq { param, value: v });
                }
                SettingRowId::VehicleSetting(key) => {
                    let v = KodoSettingValue::Int(clamped);
                    self.vehicle_state.set_bcm_value(key, &v.to_hal());
                    self.push_action(KodoAction::SetVehicleSetting { key, value: v });
                }
                SettingRowId::VehicleHudBrightnessPercent => {
                    let pct = clamped.clamp(0, 100) as u8;
                    self.vehicle_state.hud_brightness_percent = pct;
                    self.push_action(KodoAction::SetHudBrightness { percent: pct });
                }
                _ => {
                    let (canon_cat, canon_row) =
                        row_id.to_canonical().unwrap_or((fallback_cat, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: clamped,
                    });
                    if row_id == SettingRowId::DisplayNightTrim {
                        self.push_action(KodoAction::SetNightTrim(clamped as i8));
                    }
                }
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn set_setting_cycle(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        self.set_row_cycle_in(SettingsRowTarget::Category(cat_idx), row_idx, new_idx);
    }

    pub(crate) fn set_row_cycle_in(
        &mut self,
        target: SettingsRowTarget,
        row_idx: usize,
        new_idx: usize,
    ) {
        if let Some(row) = self.rows_for_target(target).get(row_idx)
            && let Some(badge) = self.setting_row_disabled_badge(row.id)
        {
            self.set_status_notice_for(Self::vehicle_setting_block_notice(badge), 3.0);
            return;
        }
        let prev_day = self.effective_day_mode();
        let mut changed_id: Option<SettingRowId> = None;
        if let Some(SettingRow {
            id,
            kind: SettingKind::Cycle { options, idx },
            ..
        }) = self.rows_for_target_mut(target).get_mut(row_idx)
            && new_idx < options.len()
            && *idx != new_idx
        {
            *idx = new_idx;
            changed_id = Some(*id);
        }
        if let Some(row_id) = changed_id {
            let fallback_cat = match target {
                SettingsRowTarget::Category(c) => c,
                SettingsRowTarget::VehicleGroup(_) => self.set_cat_idx,
            };
            match row_id {
                SettingRowId::VehicleSetting(key) => {
                    if let Some(hal_val) = vehicle_setting_cycle_to_value(key, new_idx) {
                        self.vehicle_state.set_bcm_value(key, &hal_val);
                        let v = match hal_val {
                            VehicleSettingValue::Bool(b) => KodoSettingValue::Bool(b),
                            VehicleSettingValue::Int(n) => KodoSettingValue::Int(n),
                        };
                        self.push_action(KodoAction::SetVehicleSetting { key, value: v });
                    }
                }
                _ => {
                    let (canon_cat, canon_row) =
                        row_id.to_canonical().unwrap_or((fallback_cat, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: new_idx as i32,
                    });
                    if row_id == SettingRowId::DisplayIllumination {
                        let new_day = self.effective_day_mode();
                        if new_day != prev_day {
                            self.push_action(KodoAction::SetDayMode(new_day));
                        }
                    }
                }
            }
        }
    }

    pub(crate) fn has_active_slider_row(&self) -> bool {
        self.active_slider_norm().is_some()
    }

    pub(super) fn active_slider_norm(&self) -> Option<f32> {
        if self.screen != Screen::Settings || self.set_zone != SettingsZone::Adjust {
            return None;
        }
        self.focused_slider_norm()
    }

    pub(super) fn focused_slider_norm(&self) -> Option<f32> {
        let row = self.active_settings_rows().get(self.set_row_idx)?;
        match row.kind {
            SettingKind::Slider { val, min, max, .. } => {
                let span = (max - min).max(1) as f32;
                Some(((val - min) as f32 / span).clamp(0.0, 1.0))
            }
            _ => None,
        }
    }

    pub(super) fn effective_day_mode(&self) -> bool {
        if let Some(SettingRow {
            kind: SettingKind::Cycle { idx, .. },
            ..
        }) = self.find_setting_row(SettingRowId::DisplayIllumination)
        {
            match *idx {
                1 => return false,
                2 => return true,
                _ => {}
            }
        }
        self.day_mode
    }

    pub(super) fn audio_breath_enabled(&self) -> bool {
        matches!(
            self.find_setting_row(SettingRowId::DisplayAudioBreath),
            Some(SettingRow {
                kind: SettingKind::Toggle { on: true },
                ..
            })
        )
    }

    pub(super) fn is_24h_enabled(&self) -> bool {
        matches!(
            self.find_setting_row(SettingRowId::DisplayTimeFormat),
            Some(SettingRow {
                kind: SettingKind::Cycle { idx: 1, .. },
                ..
            })
        )
    }

    pub(super) fn compute_carplay_link_status(&self) -> CarPlayLinkStatus {
        if self.carplay_live {
            CarPlayLinkStatus::Connected
        } else if self.carplay_fault.is_some() {
            CarPlayLinkStatus::Fault
        } else if self.paired_devices.is_empty() {
            CarPlayLinkStatus::NoDevicesPaired
        } else if (0..self.paired_devices.len()).any(|i| self.is_device_carplay_connecting(i))
            || self.standby_wait_elapsed_s < STANDBY_RECONNECT_HINT_SECS
        {
            CarPlayLinkStatus::Connecting
        } else {
            CarPlayLinkStatus::WaitingForPhone
        }
    }

    pub(super) fn target_colors(&self) -> TonePalette {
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
                if self.pairing_horizon_open {
                    TonePalette {
                        col_a: [0.22, 0.52, 0.76],
                        col_b: [0.10, 0.24, 0.42],
                    }
                } else if self.home_idx == 0 && !self.carplay_live {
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
            Screen::CarPlayStandby => {
                if self.standby_mode == StandbyMode::Pairing && self.pairing_active {
                    TonePalette {
                        col_a: HOME_ITEMS[0].col_a,
                        col_b: HOME_ITEMS[0].col_b,
                    }
                } else {
                    CARPLAY_STANDBY_PALETTE
                }
            }
            Screen::Fm => {
                if self.audio_source == AudioSource::Usb {
                    USB_AUDIO_PALETTE
                } else {
                    TonePalette {
                        col_a: HOME_ITEMS[HOME_STOP_FM].col_a,
                        col_b: HOME_ITEMS[HOME_STOP_FM].col_b,
                    }
                }
            }
            Screen::Maps => TonePalette {
                col_a: HOME_ITEMS[HOME_STOP_MAPS].col_a,
                col_b: HOME_ITEMS[HOME_STOP_MAPS].col_b,
            },
            Screen::Vehicle => TonePalette {
                col_a: HOME_ITEMS[HOME_STOP_VEHICLE].col_a,
                col_b: HOME_ITEMS[HOME_STOP_VEHICLE].col_b,
            },
            Screen::Settings | Screen::CarPlay | Screen::Reverse => TonePalette {
                col_a: HOME_ITEMS[HOME_STOP_SETTINGS].col_a,
                col_b: HOME_ITEMS[HOME_STOP_SETTINGS].col_b,
            },
        }
    }
}
