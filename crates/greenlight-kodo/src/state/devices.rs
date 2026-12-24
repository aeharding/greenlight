//! Paired phones, Spatial Device Horizon, In-Place Bluetooth Pairing, and CarPlay auto-launch latch (#28, Drive #8).

use super::{
    BootVeilPhase, CARPLAY_PAIRED_START, CONNECT_HANDOFF_HOLD_SECS, ConfirmKind, HOME_STOP_CARPLAY,
    KodoAction, KodoEngine, MAX_PAIRED_DEVICES_UI, PAIRING_WINDOW_SECS, PairedDeviceUi,
    STANDBY_RECONNECT_HINT_SECS, Screen, SettingCategoryId, SettingsZone, StackStr, StandbyMode,
};

impl KodoEngine {
    /// Update the real paired phone list from BlueZ / `greenlight-persist` (#28).
    /// Rebuilds the dynamic `Settings -> Phones` paired rows in place with zero render-loop allocations.
    pub fn set_paired_devices(&mut self, devices: &[PairedDeviceUi]) {
        // Detect BT ACL `connected: true -> false` handoff drop while `!carplay_live` (Apple iOS
        // drops BT ACL once Wi-Fi credentials are sent and spins up Wireless CarPlay over Wi-Fi)
        // and arm the calm 10 s UI handoff hold so status never strobes `Starting CarPlay… <-> Paired`.
        if !self.carplay_live && self.carplay_fault.is_none() {
            for prev in &self.paired_devices {
                if prev.connected
                    && let Some(next) = devices.iter().find(|d| d.name == prev.name)
                    && !next.connected
                {
                    self.connecting_hold = Some((prev.name, CONNECT_HANDOFF_HOLD_SECS));
                    break;
                }
            }
        }
        self.paired_devices.clear();
        for d in devices.iter().take(MAX_PAIRED_DEVICES_UI) {
            self.paired_devices.push(*d);
        }
        if let Some((hold_name, _)) = self.connecting_hold
            && !self.paired_devices.iter().any(|d| d.name == hold_name)
        {
            self.connecting_hold = None;
        }
        if let Some(p_idx) = self.primary_display_device_index() {
            if !self.carplay_live
                || self.paired_devices[p_idx].connected
                || self.is_device_in_connect_hold(p_idx)
            {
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
        if self.paired_devices.is_empty() {
            self.boot_veil_armed_for_wake = false;
            if !self.carplay_live
                && !self.pending_carplay_foreground
                && self.boot_veil_phase == BootVeilPhase::Active
            {
                self.dismiss_boot_veil_to_home(false);
            }
        }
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
        self.pairing_expired = !active && expired;
        if active && self.screen == Screen::CarPlayStandby {
            self.standby_mode = StandbyMode::Pairing;
        }
        let trimmed = bt_name.trim();
        if !trimmed.is_empty() {
            self.bt_adapter_name.set_trunc(trimmed);
        }
        self.sync_frame_immediate();
    }

    /// Exit active Bluetooth pairing UI cleanly after a brand-new or re-paired phone completes
    /// pairing, without emitting a duplicate `CancelBtPairing` action or interrupting active Reverse.
    /// Arms `explicit_launch_pending` and a calm 10 s handoff hold so Home Stop 0 shows steady
    /// `"Starting CarPlay…"` until Wireless CarPlay attaches over Wi-Fi.
    pub fn on_new_bt_device_paired(&mut self) {
        self.on_new_bt_device_paired_named(None);
    }

    /// Exit active Bluetooth pairing UI cleanly after a brand-new or re-paired phone completes
    /// pairing, locking the calm 10 s `"Starting CarPlay…"` handoff hold onto `paired_name` when
    /// known so multi-phone pairing never displays a previously-paired phone's name.
    pub fn on_new_bt_device_paired_named(&mut self, paired_name: Option<&str>) {
        self.pairing_active = false;
        self.pairing_remaining_s = 0.0;
        self.pairing_expired = false;
        self.standby_wait_elapsed_s = 0.0;
        self.explicit_launch_pending = true;
        self.just_paired_hint = true;
        if let Some(name) = paired_name.map(str::trim).filter(|s| !s.is_empty()) {
            let stack_name = StackStr::from_str_trunc(name);
            self.connecting_hold = Some((stack_name, CONNECT_HANDOFF_HOLD_SECS));
            self.carplay_device_name = stack_name;
        } else if let Some(p_idx) = self.primary_display_device_index()
            && let Some(dev) = self.paired_devices.get(p_idx)
        {
            self.connecting_hold = Some((dev.name, CONNECT_HANDOFF_HOLD_SECS));
            self.carplay_device_name = dev.name;
        }
        if matches!(self.paused_confirm, Some(ConfirmKind::SspPasskey { .. })) {
            self.paused_confirm = None;
        }
        if matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
            self.confirm = None;
            self.sync_critical_warning_modal();
        }
        if self.pairing_horizon_open {
            self.home_idx = HOME_STOP_CARPLAY;
            self.close_device_horizon(false);
        }
        if self.standby_mode == StandbyMode::Pairing && !self.paired_devices.is_empty() {
            self.standby_mode = StandbyMode::DeviceList;
        }
        self.rebuild_carplay_settings_rows();
        self.sync_frame_immediate();
    }

    #[inline]
    fn is_device_in_connect_hold(&self, idx: usize) -> bool {
        let Some((hold_name, rem)) = self.connecting_hold else {
            return false;
        };
        if rem <= 0.0 {
            return false;
        }
        self.paired_devices
            .get(idx)
            .is_some_and(|d| d.name == hold_name)
    }

    /// Returns `true` iff paired phone `idx` is the active **live CarPlay** phone.
    ///
    /// Apple iOS sends `DISABLE_BLUETOOTH` once Wireless CarPlay brings up Wi-Fi RTSP, dropping
    /// BlueZ ACL (`dev.connected == false`) while `carplay_live == true`. Conversely, raw BlueZ ACL
    /// (`dev.connected == true`) while `!carplay_live` is only the pre-CarPlay BT handoff phase
    /// and MUST NEVER be labelled `"Connected"`!
    pub fn is_device_carplay_connected(&self, idx: usize) -> bool {
        if !self.carplay_live {
            return false;
        }
        let Some(dev) = self.paired_devices.get(idx) else {
            return false;
        };
        let cp_name = self.carplay_device_name.as_str().trim();
        if !cp_name.is_empty()
            && self
                .paired_devices
                .iter()
                .any(|d| d.name.as_str().trim().eq_ignore_ascii_case(cp_name))
        {
            return dev.name.as_str().trim().eq_ignore_ascii_case(cp_name);
        }
        if self.paired_devices.len() == 1 {
            return true;
        }
        if let Some(bt_idx) = self.paired_devices.iter().position(|d| d.connected) {
            return idx == bt_idx;
        }
        idx == 0
    }

    /// Returns `true` iff paired phone `idx` is actively negotiating BT -> Wi-Fi CarPlay handoff:
    /// - Explicit `dev.connecting` or active 10 s `connecting_hold` stays visible even across
    ///   BT ACL drops (`DISABLE_BLUETOOTH`) or 2-phone hot-swaps.
    /// - Raw BlueZ ACL `dev.connected` counts as `"Connecting…"` strictly while `!carplay_live`
    ///   and no OTHER phone is explicitly targeted via `connecting_hold`/`d.connecting`
    ///   (prevents a previous phone's lingering BT ACL from overshadowing the hot-swap target).
    pub fn is_device_carplay_connecting(&self, idx: usize) -> bool {
        if self.is_device_carplay_connected(idx) {
            return false;
        }
        if self.is_device_in_connect_hold(idx)
            || self.paired_devices.get(idx).is_some_and(|d| d.connecting)
        {
            return true;
        }
        let other_explicit = (0..self.paired_devices.len()).any(|j| {
            j != idx && (self.is_device_in_connect_hold(j) || self.paired_devices[j].connecting)
        });
        !self.carplay_live
            && !other_explicit
            && self.paired_devices.get(idx).is_some_and(|d| d.connected)
    }

    /// Index of the primary displayed phone on Home Stop 0:
    /// Live CarPlay Connected -> Explicit connecting target -> Raw BT ACL handoff -> First paired.
    pub fn primary_display_device_index(&self) -> Option<usize> {
        (0..self.paired_devices.len())
            .find(|&i| self.is_device_carplay_connected(i))
            .or_else(|| {
                (0..self.paired_devices.len()).find(|&i| {
                    self.is_device_in_connect_hold(i) || self.paired_devices[i].connecting
                })
            })
            .or_else(|| {
                (0..self.paired_devices.len()).find(|&i| self.is_device_carplay_connecting(i))
            })
            .or_else(|| (!self.paired_devices.is_empty()).then_some(0))
    }

    /// True ONLY when 2+ phones are paired — `< 2` phones collapses the Down-Bump cue completely!
    pub fn can_down_bump_devices(&self) -> bool {
        self.paired_devices.len() >= 2
    }

    /// Permanently disarm the boot auto-launch latch for this drive (called on ANY user navigation
    /// or input off untouched Home Stop 0 so background auto-connect never hijacks the driver).
    pub fn disarm_boot_auto_launch(&mut self) {
        self.boot_auto_launch_armed = false;
        self.boot_veil_armed_for_wake = false;
        if self.boot_veil_phase == BootVeilPhase::Active && !self.pending_carplay_foreground {
            self.dismiss_boot_veil_to_home(false);
        }
    }

    /// Disarm pending explicit CarPlay auto-launch (e.g. when a previously-disconnected phone
    /// reconnects over mDNS while waiting for a different newly paired or user-selected phone).
    pub fn disarm_explicit_launch(&mut self) {
        self.explicit_launch_pending = false;
    }

    /// Drop smoothly below Home Stop 0's Curved Horizon into the Spatial Device Horizon (`dive_s -> 1.0`).
    pub(crate) fn open_device_horizon(&mut self) {
        if self.hw_reverse_engaged || self.screen == Screen::Reverse {
            return;
        }
        self.disarm_boot_auto_launch();
        self.pending_carplay_foreground = false;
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
        self.pending_carplay_foreground = false;
        self.collapse_expanded_phone(true);
        self.connecting_hold = None;
        self.just_paired_hint = false;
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
        self.sync_frame_immediate();
    }

    /// Exit the bloomed Pairing Horizon cleanly back to `Settings -> Phones`, Spatial Device Horizon,
    /// or Home Stop 0, stopping 120 s Bluetooth discoverability immediately (WL1285Q coex #11).
    pub(crate) fn exit_pairing_horizon(&mut self) {
        self.stop_pairing_if_active();
        self.pairing_expired = false;
        self.pairing_horizon_open = false;
        self.springs.pairing_morph_s.target = 0.0;
        let origin = self.pairing_origin_screen;
        self.pairing_origin_screen = Screen::Home;
        if origin == Screen::Settings {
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

    /// Initiate 1-step connection/switch to paired phone `idx` (sends `ConnectSession` to `cprxd`
    /// and arms a calm 10 s UI handoff hold so BT ACL transitions never strobe `Paired`).
    pub(crate) fn initiate_connect_device(&mut self, idx: usize, explicit_launch: bool) {
        if idx < self.paired_devices.len() && !self.is_device_carplay_connected(idx) {
            for d in &mut self.paired_devices {
                d.connecting = false;
            }
            self.paired_devices[idx].connecting = true;
            let name = self.paired_devices[idx].name;
            self.connecting_hold = Some((name, CONNECT_HANDOFF_HOLD_SECS));
            if !self.carplay_live {
                self.carplay_device_name = name;
            }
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
        self.connecting_hold = None;
        self.just_paired_hint = false;
        self.pending_carplay_foreground = false;
        self.paired_devices[idx].connected = false;
        self.paired_devices[idx].connecting = false;
        self.explicit_launch_pending = false;
        if !self.paired_devices.iter().any(|d| d.connected) {
            self.carplay_live = false;
            self.carplay_video_ready = false;
        }
        // Settle Home status cleanly to "Paired" instead of immediately claiming "Starting CarPlay…".
        self.standby_wait_elapsed_s = STANDBY_RECONNECT_HINT_SECS;
        self.rebuild_carplay_settings_rows();
        self.push_action(KodoAction::DisconnectPairedDevice { index: idx, name });
    }

    /// Instant 1-push Forget from Settings -> Phones inline expanded row (zero modal, fail-closed name guard!).
    pub(crate) fn forget_paired_device_immediate(
        &mut self,
        idx: usize,
        expected_name: StackStr<32>,
    ) {
        if self
            .paired_devices
            .get(idx)
            .is_none_or(|d| d.name != expected_name)
        {
            self.collapse_expanded_phone(false);
            return;
        }
        let was_connected =
            self.is_device_carplay_connected(idx) || self.paired_devices[idx].connected;
        if self
            .connecting_hold
            .is_some_and(|(hold_name, _)| hold_name == expected_name)
        {
            self.connecting_hold = None;
            self.just_paired_hint = false;
        }
        self.pending_carplay_foreground = false;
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
            if self.is_device_carplay_connected(dev_idx) {
                self.disconnect_paired_device(dev_idx);
            } else if self.is_device_carplay_connecting(dev_idx) {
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
    /// Returns `true` if a connecting device (or active BT -> Wi-Fi handoff hold) was cancelled.
    pub(crate) fn cancel_connecting_device(&mut self) -> bool {
        let had_connecting = (0..self.paired_devices.len())
            .any(|i| self.is_device_carplay_connecting(i))
            || self.connecting_hold.is_some();
        if !had_connecting {
            return false;
        }
        self.connecting_hold = None;
        for i in 0..self.paired_devices.len() {
            self.paired_devices[i].connecting = false;
            if !self.is_device_carplay_connected(i) {
                self.paired_devices[i].connected = false;
            }
        }
        self.explicit_launch_pending = false;
        self.just_paired_hint = false;
        self.pending_carplay_foreground = false;
        self.standby_wait_elapsed_s = STANDBY_RECONNECT_HINT_SECS;
        self.rebuild_carplay_settings_rows();
        self.push_action(KodoAction::CancelBtConnect);
        true
    }

    pub(crate) fn enter_carplay_standby(&mut self, force_pairing: bool) {
        self.disarm_boot_auto_launch();
        self.pending_carplay_foreground = false;
        self.collapse_expanded_phone(true);
        self.connecting_hold = None;
        self.just_paired_hint = false;
        if !force_pairing && self.carplay_fault.is_some() {
            self.standby_mode = StandbyMode::Fault;
            self.pairing_origin_screen = Screen::Home;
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

    /// Exit the `Screen::CarPlayStandby` Pairing view cleanly back to its origin screen.
    pub(crate) fn exit_pairing_screen(&mut self) {
        self.stop_pairing_if_active();
        self.pairing_expired = false;
        let origin = self.pairing_origin_screen;
        self.pairing_origin_screen = Screen::Home;
        if origin == Screen::Settings {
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

    pub(crate) fn handle_carplay_connected(&mut self, connected: bool) {
        let was_live = self.carplay_live;
        self.carplay_live = connected;
        if !self.live_mode {
            self.carplay_video_ready = connected;
        } else if !connected {
            self.carplay_video_ready = false;
        }
        if connected {
            self.boot_veil_consumed = true;
            self.boot_veil_armed_for_wake = false;
            self.carplay_fault = None;
            self.connecting_hold = None;
            self.just_paired_hint = false;
            for d in &mut self.paired_devices {
                d.connecting = false;
            }
            self.standby_wait_elapsed_s = 0.0;
            if matches!(self.paused_confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.paused_confirm = None;
            }
            if matches!(self.confirm, Some(ConfirmKind::SspPasskey { .. })) {
                self.confirm = None;
                self.sync_critical_warning_modal();
            }
            // Simplified Zero-Hijack Boot Auto-Launch Latch (Drive #8):
            // Open live CarPlay automatically ONLY when:
            //   1. Driver explicitly requested connecting/pairing a phone (`explicit_launch_pending`), OR
            //   2. Driver is actively on the Pairing/Standby flow, OR
            //   3. Boot latch is still ARMED (`boot_auto_launch_armed == true`: untouched on Home Stop 0).
            // Once disarmed by ANY input/navigation, auto-connect completes silently in place!
            let can_launch = self.awake
                && self.screen != Screen::Reverse
                && !self.pairing_active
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
                if self.live_mode && !self.carplay_video_ready {
                    // Hold Settings/Home completely crisp at 1.0 alpha until the first real
                    // CODA960 DMABUF IDR binds (`CarPlayVideoReady(true)`), eliminating the
                    // ~0.5-1.7 s blank/dim mid-animation pause!
                    self.pending_carplay_foreground = true;
                } else {
                    self.pending_carplay_foreground = false;
                    self.stop_pairing_if_active();
                    self.close_device_horizon(false);
                    self.go_screen(Screen::CarPlay);
                }
            } else {
                self.pending_carplay_foreground = false;
                // Whisper-quiet emerald arrival shimmer without hijacking the active screen!
                self.cp_wave = -0.18;
            }
        } else {
            self.pending_carplay_foreground = false;
            // Only reset standby reconnect hint timer on a real live -> disconnected drop;
            // explicit `disconnect_paired_device()` already set `carplay_live = false` and
            // settled `standby_wait_elapsed_s` so Home Stop 0 shows calm "Paired" without
            // flashing "Connecting…" when same-frame `CarPlayConnected(false)` arrives!
            if was_live {
                self.standby_wait_elapsed_s = 0.0;
            }
            // During a 2-phone hot-swap teardown (`Phone A -> Phone B`), keep Home Stop 0
            // displaying the incoming connecting target (Phone B) with its 10 s handoff hold!
            if let Some(p_idx) = self.primary_display_device_index()
                && self.is_device_carplay_connecting(p_idx)
            {
                self.carplay_device_name = self.paired_devices[p_idx].name;
            }
            if self.screen == Screen::CarPlay {
                self.go_screen_silent(Screen::Home);
            } else if self.screen == Screen::Reverse && self.prev_screen == Screen::CarPlay {
                self.prev_screen = Screen::Home;
                self.home_idx = 0;
                self.nav_stack.reset_to(super::NavRoute::Home);
            }
        }
        self.rebuild_carplay_settings_rows();
    }
}
