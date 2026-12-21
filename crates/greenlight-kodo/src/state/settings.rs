//! Capability-gated Settings layout, OEM EQ/HUD/BCM hydration, row mutators, and theme policy.

use mzd_protocol::{VehicleSettingKey, VehicleSettingValue};

use super::data::{
    AUDIO_EQ_UI_ORDER, AUDIO_ROW_NAV_DUCKING, AUDIO_ROW_STARTUP_VOL_CAP,
    CARPLAY_ROW_CLEAR_PAIRINGS, CARPLAY_ROW_COMMANDER_HOME, CARPLAY_ROW_PAIR_NEW,
    CARPLAY_STANDBY_PALETTE, CAT_AUDIO, CAT_CARPLAY, CAT_SYSTEM, HOME_ITEMS, KodoVehicleState,
    SETTINGS_CATS, SYSTEM_ROW_BOOT_OPTIONS, SettingCategoryId, SettingRowId, StackStr, TonePalette,
    USB_AUDIO_PALETTE, VEHICLE_BCM_UI_ORDER, audio_eq_param_slot, settings_cat_x, tone_palette,
    vehicle_setting_cycle_to_value, vehicle_setting_key_slot,
};
use super::{
    AudioSource, CarPlayLinkStatus, ConfirmKind, HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS,
    HOME_STOP_VEHICLE, KodoAction, KodoEngine, KodoSettingValue, LifecycleOpKind, RowText,
    SET_ROW_PITCH, SET_ROW_TOP, SET_VISIBLE_ROWS, STANDBY_RECONNECT_HINT_SECS, Screen,
    SettingCategory, SettingKind, SettingRow, SettingsRowAction, SettingsZone, StandbyMode,
    UsbKeyKind,
};

/// Computes the visual screen Y coordinate for `row_idx` inside the active Settings pane,
/// accounting for smooth inline phone row expansion (`+8 * expand_e` above, `+66 * expand_e` below).
/// Shared identically by `renderer/settings.rs` and `state/touch.rs` for sub-pixel touch parity.
pub fn settings_row_screen_y(
    rows: &[SettingRow],
    row_idx: usize,
    expanded_phone_idx: Option<usize>,
    expand_e: f32,
    scroll_y: f32,
) -> f32 {
    let mut cur_y = SET_ROW_TOP;
    for (i, r) in rows.iter().enumerate() {
        let is_exp = expanded_phone_idx.is_some()
            && matches!(r.id, SettingRowId::CarPlayPairedDevice(di) if Some(di) == expanded_phone_idx);
        if is_exp {
            cur_y += expand_e * 8.0;
        }
        if i == row_idx {
            return cur_y - scroll_y;
        }
        cur_y += SET_ROW_PITCH
            + if is_exp {
                expand_e * crate::layout::PHONE_INLINE_EXPAND_EXTRA_H
            } else {
                0.0
            };
    }
    SET_ROW_TOP + (row_idx as f32) * SET_ROW_PITCH - scroll_y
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

    /// Look up any Settings row by its stable [`SettingRowId`].
    pub fn find_setting_row(&self, id: SettingRowId) -> Option<&SettingRow> {
        self.settings
            .iter()
            .flat_map(|c| c.rows.iter())
            .find(|r| r.id == id)
    }

    pub(super) fn find_setting_row_mut(&mut self, id: SettingRowId) -> Option<&mut SettingRow> {
        self.settings
            .iter_mut()
            .flat_map(|c| c.rows.iter_mut())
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

        // Snapshot active category & row identity before structural rebuild
        let prev_cat_id = self
            .settings
            .get(self.set_cat_idx)
            .map(|c| c.id)
            .unwrap_or(SettingCategoryId::Audio);
        let prev_row_id = self
            .settings
            .get(self.set_cat_idx)
            .and_then(|c| c.rows.get(self.set_row_idx))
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

        // 2. Dynamically insert / update / remove the 5th "Vehicle" tab at index 1
        //    Order: Audio · Vehicle · Display · CarPlay · System (156px pitch).
        let wants_vehicle = next.has_any_vehicle();
        let existing_vehicle_idx = self.category_index(SettingCategoryId::Vehicle);
        if wants_vehicle {
            let mut vehicle_rows = core::mem::take(&mut self.vehicle_rows_scratch);
            vehicle_rows.clear();
            let bcm_has_hud_brightness = vehicle_setting_key_slot(VehicleSettingKey::HudBrightness)
                .is_some_and(|s| next.bcm_verified[s]);
            let mut inserted_hud_pct = false;
            for &key in &VEHICLE_BCM_UI_ORDER {
                if key == VehicleSettingKey::HudBrightness
                    && !bcm_has_hud_brightness
                    && next.hud_verified
                {
                    vehicle_rows.push(next.build_hud_brightness_percent_row());
                    inserted_hud_pct = true;
                }
                if vehicle_setting_key_slot(key).is_some_and(|s| next.bcm_verified[s]) {
                    vehicle_rows.push(next.build_vehicle_setting_row(key));
                }
            }
            if next.hud_verified && !bcm_has_hud_brightness && !inserted_hud_pct {
                vehicle_rows.push(next.build_hud_brightness_percent_row());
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

        // 3. Rebuild System tab (capability-gated USB Key, Amplifier & bottom Boot Options / Return to Mazda Connect)
        self.rebuild_system_settings_rows_inner();

        // 4. Restore focused category & row identity safely
        if let Some(new_cat_idx) = self.category_index(prev_cat_id) {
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
                super::NavRoute::Settings(SettingCategoryId::Vehicle)
                    | super::NavRoute::SettingsGroup(_)
            ) {
                self.nav_stack
                    .reset_to(super::NavRoute::Settings(self.current_settings_cat_id()));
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
        let on_sys = self.set_cat_idx == sys_idx;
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
        let rows = &self.settings[self.set_cat_idx].rows;
        let row_len = rows.len();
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
        let mut target_y = (top as f32) * SET_ROW_PITCH;
        if let Some(exp_dev) = self.expanded_phone_idx
            && let Some(exp_row_i) = rows
                .iter()
                .position(|r| r.id == SettingRowId::CarPlayPairedDevice(exp_dev))
        {
            let exp_y_unscrolled = settings_row_screen_y(rows, exp_row_i, Some(exp_dev), 1.0, 0.0);
            let bottom_y = exp_y_unscrolled + 84.0 - target_y;
            if bottom_y > 446.0 {
                target_y += bottom_y - 446.0;
            } else if exp_y_unscrolled - target_y < SET_ROW_TOP {
                target_y = (exp_y_unscrolled - SET_ROW_TOP).max(0.0);
            }
        }
        self.springs.set_scroll_y.target = target_y;
        if snap {
            self.springs.set_scroll_y.snap(target_y);
            let row_y = SET_ROW_TOP + (self.set_row_idx as f32) * SET_ROW_PITCH;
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

    pub(crate) fn set_setting_toggle(&mut self, cat_idx: usize, row_idx: usize, new_on: bool) {
        if let Some(row) = self.settings.get(cat_idx).and_then(|c| c.rows.get(row_idx))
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
        }) = self
            .settings
            .get_mut(cat_idx)
            .and_then(|c| c.rows.get_mut(row_idx))
            && *on != new_on
        {
            *on = new_on;
            changed_id = Some(*id);
        }
        if let Some(row_id) = changed_id {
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
                        row_id.to_canonical().unwrap_or((cat_idx, row_idx));
                    self.push_action(KodoAction::SettingChanged {
                        cat_idx: canon_cat,
                        row_idx: canon_row,
                        value: i32::from(new_on),
                    });
                }
            }
        }
    }

    pub(crate) fn set_setting_slider(&mut self, cat_idx: usize, row_idx: usize, new_val: i32) {
        if let Some(row) = self.settings.get(cat_idx).and_then(|c| c.rows.get(row_idx))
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
        }) = self
            .settings
            .get_mut(cat_idx)
            .and_then(|c| c.rows.get_mut(row_idx))
        {
            clamped = new_val.clamp(*min, *max);
            if *val != clamped {
                *val = clamped;
                changed_id = Some(*id);
            }
        }
        if let Some(row_id) = changed_id {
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
                        row_id.to_canonical().unwrap_or((cat_idx, row_idx));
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

    pub(crate) fn set_setting_cycle(&mut self, cat_idx: usize, row_idx: usize, new_idx: usize) {
        if let Some(row) = self.settings.get(cat_idx).and_then(|c| c.rows.get(row_idx))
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
        }) = self
            .settings
            .get_mut(cat_idx)
            .and_then(|c| c.rows.get_mut(row_idx))
            && new_idx < options.len()
            && *idx != new_idx
        {
            *idx = new_idx;
            changed_id = Some(*id);
        }
        if let Some(row_id) = changed_id {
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
                        row_id.to_canonical().unwrap_or((cat_idx, row_idx));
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
