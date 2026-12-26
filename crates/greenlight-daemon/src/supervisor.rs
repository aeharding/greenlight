// SPDX-License-Identifier: GPL-3.0-or-later
//! Greenlight OS Pure Layer-2 Guest 60 FPS Compositor & Event Loop (`PROTOCOL_V1.md`).
//!
//! Consumes `mzd-kit` Layer-1 services exclusively over `/run/mzd/*` (Forks A/B/C):
//! - `/run/mzd/state.shm`: `< 50 ns` zero-syscall 60 Hz hardware state seqlock.
//! - `/run/mzd/input.sock`: 16-byte binary 100 Hz touch, rotary & 18-key stream (zero JSON).
//! - `/run/mzd/hal.sock`: binary C-ABI + TLV control, semantic `EvtVolumeUi`, BT, RDS, HUD & power.
//! - `/run/mzd/camera.sock` & `/run/mzd/video.sock`: L1-bound `SOCK_SEQPACKET` DMABUF clients
//!   (`greenlightd` connects strictly as a client; `/run/mzd/camera.shm` opened strictly read-only).
//! - `$MZD_DRM_DEVICE`: Vivante GC2000 `etnaviv` GLES2 (`KodoGlesHost`) or `CpuDrmDisplay`.
//! - `$MZD_GUEST_DIR`: atomic crash-safe Guest settings store (`GuestStorage`).
//! - `/run/cprxd/{control,hid}.sock`: `cprxd`-bound CarPlay sidecar client (`IPC_V1.md`).

use crate::carplay_hid::{
    CarPlayHidReport, CarPlayHidSender, CarPlayHidState, CarPlayKeyResult, emit_carplay_hid_report,
};
use crate::clock_sync::{ClockSyncController, PhoneTimeUpdate};
use crate::display::{CpuDrmDisplay, CpuPresentArgs};
use crate::guest_storage::{
    AsyncGuestStorageFlusher, CachedPairedDevice, GuestSettings, GuestStorage,
    MAX_CACHED_PAIRED_DEVICES,
};
use crate::input::{self, UiEvent};
use crate::kodo_host::linux_gles::{
    KodoFlipSubmit, KodoGlesHost, KodoSwapMetrics, PendingKodoFlip,
};
use crate::kodo_host::{PacedDmabufClient, apply_daemon_view_to_kodo, apply_radio_mode_to_kodo};
use crate::log_ts::{CarPlayVideoFpsTracker, UiFpsLogTracker, mono_now_ms, mono_now_us};
use crate::maps::MapRuntime;
use crate::media::{self, UsbAudioPlayer};
use crate::mzd_adapter::{
    MzdGuestClient, hal_command_label, kodo_stream_to_mzd_with_latch, kodo_vol_to_mzd,
    mzd_hello_to_kodo_vehicle_state, mzd_lifecycle_to_kodo_ui, mzd_stream_to_kodo,
    mzd_usb_bundle_to_kodo_ui, mzd_vol_to_kodo, mzd_volume_ui_to_kodo_input,
};
use crate::pairing::{
    TimezoneChoice, apply_bt_event_to_kodo, apply_bt_ssp_to_kodo, clear_bt_ssp_in_kodo,
    format_local_clock_and_date,
};
use crate::subsystems::unix_ipc::ContinuityIpcBridge;
use crate::subsystems::{
    DaemonDirective, GnssMapsAction, GuestSubsystems, button_router_config_from_env,
    lazy_take_screen_config_from_env, normalize_device_name, try_load_oem_icons_in,
};
use greenlight_carplay::{ContinuityCommand, ContinuityEvent, NightModeOverride};
use greenlight_compositor::projection_shm::{self, ShmPixelFormat};
use greenlight_compositor::ui::{HardwareStatus, SCREEN_H, SCREEN_W};
use greenlight_daemon::multitouch::{
    MultiTouchRouter, TouchTimestampClock, same_ts_touch_batch_len,
};
use greenlight_daemon::profiler::{BootProfiler, BootStage};
use greenlight_daemon::realtime_input::RealtimeInputBridge;
use greenlight_kodo::state::KodoFrameState;
use greenlight_kodo::state::{
    AudioSource, AudioStream as KodoAudioStream, CARPLAY_ROW_COMMANDER_HOME, CAT_CARPLAY,
    CAT_DISPLAY, ConfirmKind, DISPLAY_ROW_AUDIO_BREATH, DISPLAY_ROW_AUTO_SCREEN_OFF,
    DISPLAY_ROW_ILLUMINATION, DISPLAY_ROW_NIGHT_TRIM, DISPLAY_ROW_TIME_FORMAT,
    DISPLAY_ROW_TIMEZONE, DISPLAY_ROW_WAKE_FOR_NAV, KodoAction, KodoEngine, KodoInput,
    KodoSettingValue, KodoVehicleState, LifecycleOpState, MaintenanceClusterSyncPlan,
    MapOrientation, PairedDeviceUi, RECENT_DRIVES_MAX, RecentDriveEntry, ReverseExitPhase, Screen,
    SettingRowId, TouchEventKind, VolHudPhase,
};
use greenlight_maps::{GeoCoord, GpsFix};
use greenlight_recorder::{FlightEmitter, FlightEvent};
use mzd_dmabuf_egl::{DmabufIpcEvent, resolve_camera_sock_path, resolve_video_sock_path};
use mzd_protocol::{
    AckStatus, AudioEqParam, AudioStream as MzdAudioStream, BluetoothDevice, CarKey as MzdCarKey,
    DrmYieldReason, GUEST_CAP_BOOT_UI, GUEST_CAP_EXTENDED_TELEMETRY, GUEST_CAP_REVERSE_RENDER,
    HalCommand, HalEvent, HalFrame, INPUT_FLAG_STEALTH_DARK, INPUT_FLAG_WAKE_CONSUMED,
    IgnitionState, InputKind, InputPhase, MAINT_ACTION_RESET_OIL_CHANGE,
    MAINT_ACTION_RESET_OIL_DETERIORATION, MAINT_ACTION_RESET_SCHEDULED_MAINT,
    MAINT_ACTION_RESET_TIRE_ROTATION, MAINT_ACTION_SET_OIL_MONITOR_MODE, MaintenanceAction,
    MzdFlags, MzdInputEvent, NightModePolicy, RadioBand, RotaryId, StateSnapshot, UsbUpdateMode,
    VehicleGear, VehicleSettingKey as MzdVehicleSettingKey, VehicleSettingValue,
};
use std::collections::{HashMap, HashSet, VecDeque};
use std::os::unix::io::RawFd;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

mod fm;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

extern "C" fn on_term_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

fn install_term_signals() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
    unsafe {
        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = on_term_signal as *const () as usize;
        libc::sigemptyset(&mut sa.sa_mask);
        sa.sa_flags = 0;
        let _ = libc::sigaction(libc::SIGINT, &sa, std::ptr::null_mut());
        let _ = libc::sigaction(libc::SIGTERM, &sa, std::ptr::null_mut());
    }
}

const CAM_SHM_RETRY_INTERVAL: Duration = Duration::from_millis(500);
const DRM_YIELD_ACK_FALLBACK_TIMEOUT: Duration = Duration::from_millis(500);
const DRM_RECOVERY_SETTLE_GRACE: Duration = Duration::from_millis(250);
/// Bounded grace while `mzdd` enables BlueZ `Powered -> Pairable -> Discoverable` (up to <= 3 s
/// retries before `mzdd` emits `discoverable=true` or `fault=Some(...)`), plus post-cancel grace.
const PAIRING_ACK_GRACE: Duration = Duration::from_secs(4);
/// Legacy cold-boot grace fallback for older `mzdd` builds that do not signal `bt_ready=true`
/// (`MZD_BT_FLAG_READY`), preventing pre-`bluetoothd` empty `HalEvent::Bluetooth` replays
/// (`t ~ 1.8 s`) from flashing `"Pair Phone"` before BlueZ finishes loading. On Wave 21A+ `mzdd`,
/// `bt_ready=true && fault=None` reconciles deterministically at `T+0 ms` with zero wait.
const BOOT_BT_CACHE_GRACE: Duration = Duration::from_secs(8);

#[derive(Debug, Default, Clone, Copy)]
struct BootBtCacheState {
    /// `true` while cold-boot UI is displaying persisted `cached_paired_devices` awaiting
    /// authoritative BlueZ startup (or user forget/clear/pairing action).
    active: bool,
    /// `true` once Layer-1 `mzdd` has ever signaled `bt_ready=true` (`MZD_BT_FLAG_READY`,
    /// `fault=None`), distinguishing deterministic Wave 21A+ `mzdd` from legacy daemons.
    saw_bt_ready: bool,
    /// `true` if a non-ready empty `HalEvent::Bluetooth` (`bt_ready=false, fault=None`) arrived
    /// while `active`, arming the bounded 8 s legacy fallback for pre-Wave-21A `mzdd`.
    observed_empty_hal_bt: bool,
    /// `true` if an authoritative empty `HalEvent::Bluetooth` (`bt_ready=true, fault=None`)
    /// arrived while CarPlay was already live, deferring empty-list reconciliation until CarPlay
    /// disconnects (no 8 s delay).
    observed_ready_empty_hal_bt: bool,
}

impl BootBtCacheState {
    const fn new(has_cached_devices: bool) -> Self {
        Self {
            active: has_cached_devices,
            saw_bt_ready: false,
            observed_empty_hal_bt: false,
            observed_ready_empty_hal_bt: false,
        }
    }

    fn arm_cached_devices(&mut self) {
        self.active = true;
        self.observed_empty_hal_bt = false;
        self.observed_ready_empty_hal_bt = false;
    }

    fn on_user_mutation(&mut self) {
        self.active = false;
        self.observed_empty_hal_bt = false;
        self.observed_ready_empty_hal_bt = false;
    }

    /// Returns `true` when an early/non-ready/faulted empty `HalEvent::Bluetooth` should preserve
    /// the hydrated paired-phone cache instead of flashing `"Pair Phone"` before BlueZ is ready.
    ///
    /// - When `bt_ready == true && fault.is_none()`: reconciles deterministically at `T+0 ms`
    ///   (immediately promotes live devices or clears an offline-wiped empty DB when `!carplay_live`).
    /// - When `!bt_ready || fault.is_some()`: preserves cached paired phones cleanly; retains the
    ///   bounded 8 s fallback strictly for legacy `mzdd` (`!bt_ready && fault.is_none()`).
    fn should_preserve_cached_on_bt_event(
        &mut self,
        devices: &[BluetoothDevice],
        discoverable: bool,
        bt_ready: bool,
        fault: Option<&str>,
        boot_elapsed: Duration,
        carplay_live: bool,
    ) -> bool {
        if bt_ready && fault.is_none() {
            self.saw_bt_ready = true;
        }
        if !self.active {
            return false;
        }
        if !devices.is_empty() || discoverable {
            self.active = false;
            self.observed_empty_hal_bt = false;
            self.observed_ready_empty_hal_bt = false;
            return false;
        }
        if fault.is_some() {
            self.observed_empty_hal_bt = false;
            self.observed_ready_empty_hal_bt = false;
            return true;
        }
        if bt_ready {
            if carplay_live {
                self.observed_empty_hal_bt = false;
                self.observed_ready_empty_hal_bt = true;
                return true;
            }
            self.active = false;
            self.observed_empty_hal_bt = false;
            self.observed_ready_empty_hal_bt = false;
            return false;
        }
        self.observed_ready_empty_hal_bt = false;
        self.observed_empty_hal_bt = true;
        if boot_elapsed < BOOT_BT_CACHE_GRACE || carplay_live {
            true
        } else {
            self.active = false;
            self.observed_empty_hal_bt = false;
            false
        }
    }

    /// Reconcile back to empty `[]` on the 1 Hz tick when `!carplay_live` and EITHER:
    /// - `mzdd` already sent an authoritative `bt_ready=true, fault=None, devices=[]` snapshot
    ///   while CarPlay was live (`T+0 ms` reconciliation upon disconnect), OR
    /// - a legacy pre-Wave-21A `mzdd` sent `bt_ready=false, fault=None, devices=[]` and the
    ///   bounded `BOOT_BT_CACHE_GRACE` (8 s) fallback elapsed.
    ///
    /// Never wipes persisted cache during Bluetooth faults or delayed `adopt_hello_storage`.
    fn should_expire_grace(&mut self, boot_elapsed: Duration, carplay_live: bool) -> bool {
        if !self.active || carplay_live {
            return false;
        }
        if self.observed_ready_empty_hal_bt
            || (self.observed_empty_hal_bt && boot_elapsed >= BOOT_BT_CACHE_GRACE)
        {
            self.active = false;
            self.observed_empty_hal_bt = false;
            self.observed_ready_empty_hal_bt = false;
            true
        } else {
            false
        }
    }

    /// Returns `true` when an accepted `HalEvent::Bluetooth` snapshot is authoritative enough to
    /// update persisted `cached_paired_devices` in `$MZD_GUEST_DIR/settings.json`.
    ///
    /// Never overwrites disk cache during a BT fault, or when a `bt_ready`-capable `mzdd` drops
    /// `bt_ready=false` with an empty list (e.g., BlueZ daemon restart / D-Bus disconnect).
    const fn should_sync_disk_cache(
        &self,
        bt_ready: bool,
        fault: Option<&str>,
        devices: &[BluetoothDevice],
    ) -> bool {
        fault.is_none() && (bt_ready || !devices.is_empty() || !self.saw_bt_ready)
    }
}

fn cached_paired_devices_to_ui(cached: &[CachedPairedDevice]) -> Vec<PairedDeviceUi> {
    cached
        .iter()
        .take(MAX_CACHED_PAIRED_DEVICES)
        .map(|d| PairedDeviceUi::new(&d.name, false, false))
        .collect()
}

fn cached_paired_devices_to_bt(cached: &[CachedPairedDevice]) -> Vec<BluetoothDevice> {
    cached
        .iter()
        .take(MAX_CACHED_PAIRED_DEVICES)
        .filter(|d| !d.address.is_empty())
        .map(|d| BluetoothDevice {
            address: d.address.clone(),
            name: d.name.clone(),
            connected: false,
            connecting: false,
        })
        .collect()
}

/// Convert live BlueZ `BluetoothDevice` list into compact `CachedPairedDevice` entries, placing the
/// active/most-recently-connected phone first so next boot shows the primary phone from Frame 0.
fn bt_devices_to_cached(
    devices: &[BluetoothDevice],
    preferred_name: Option<&str>,
    prev_primary_name: Option<&str>,
) -> Vec<CachedPairedDevice> {
    let mut out: Vec<CachedPairedDevice> = devices
        .iter()
        .take(MAX_CACHED_PAIRED_DEVICES)
        .filter(|d| !d.name.trim().is_empty())
        .map(|d| CachedPairedDevice {
            name: d.name.trim().to_string(),
            address: d.address.trim().to_ascii_uppercase(),
        })
        .collect();
    let priority_name = preferred_name
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            devices
                .iter()
                .find(|d| d.connected || d.connecting)
                .map(|d| d.name.trim())
                .filter(|s| !s.is_empty())
        })
        .or_else(|| prev_primary_name.map(str::trim).filter(|s| !s.is_empty()));
    if let Some(target) = priority_name
        && let Some(pos) = out.iter().position(|d| d.name.eq_ignore_ascii_case(target))
        && pos > 0
    {
        let primary = out.remove(pos);
        out.insert(0, primary);
    }
    out
}

fn snapshot_bt_devices(devices: &[BluetoothDevice]) -> HashMap<String, bool> {
    devices
        .iter()
        .map(|d| (d.address.to_ascii_uppercase(), d.connected))
        .collect()
}

fn pairing_has_new_device(baseline: &HashMap<String, bool>, devices: &[BluetoothDevice]) -> bool {
    devices
        .iter()
        .any(|d| !baseline.contains_key(&d.address.to_ascii_uppercase()))
}

fn connected_bt_mac(devices: &[BluetoothDevice]) -> Option<String> {
    devices
        .iter()
        .find(|d| d.connected)
        .map(|d| d.address.clone())
}

/// Resolve the active CarPlay phone's Bluetooth MAC even when iOS has turned off its Bluetooth
/// ACL during live wireless CarPlay (`disableBluetooth`), strictly excluding `exclude_mac`.
///
/// Priority:
/// 1. Normalized device-name match against `live_device_name` (from `ContinuityEvent::SessionState`),
///    folding curly/straight apostrophes (`’` vs `'`).
/// 2. Tracked `tracked_mac` captured when the current CarPlay session went live.
/// 3. Any currently BT-connected device other than `exclude_mac`.
/// 4. If `exclude_mac` is set and exactly one other paired device exists, that sole other device.
fn resolve_active_carplay_bt_mac(
    devices: &[BluetoothDevice],
    tracked_mac: Option<&str>,
    live_device_name: Option<&str>,
    exclude_mac: Option<&str>,
) -> Option<String> {
    let not_excluded = |mac: &str| exclude_mac.is_none_or(|ex| !mac.eq_ignore_ascii_case(ex));

    if let Some(live_norm) = live_device_name.and_then(normalize_device_name)
        && let Some(dev) = devices.iter().find(|d| {
            not_excluded(&d.address)
                && normalize_device_name(&d.name).as_deref() == Some(live_norm.as_str())
        })
    {
        return Some(dev.address.clone());
    }

    if let Some(mac) = tracked_mac.filter(|m| !m.is_empty() && not_excluded(m))
        && (devices.is_empty() || devices.iter().any(|d| d.address.eq_ignore_ascii_case(mac)))
    {
        return Some(mac.to_string());
    }

    if let Some(dev) = devices
        .iter()
        .find(|d| d.connected && not_excluded(&d.address))
    {
        return Some(dev.address.clone());
    }

    if exclude_mac.is_some() {
        let mut others = devices.iter().filter(|d| not_excluded(&d.address));
        if let (Some(sole), None) = (others.next(), others.next()) {
            return Some(sole.address.clone());
        }
    }

    None
}

/// Identify the exact newly bonded / re-paired device from `HalEvent::Bluetooth` so post-bond
/// `ConnectSession { bt_mac }` and `explicit_connect_target` bind strictly to the new phone.
fn find_newly_paired_device<'a>(
    baseline: Option<&HashMap<String, bool>>,
    ssp_accepted_addr: Option<&str>,
    devices: &'a [BluetoothDevice],
    brand_new_phone: bool,
    ssp_repair_done: bool,
    same_phone_reconnected: bool,
    mzdd_closed_early_on_bond: bool,
) -> Option<&'a BluetoothDevice> {
    if brand_new_phone
        && let Some(base) = baseline
        && let Some(dev) = devices
            .iter()
            .find(|d| !base.contains_key(&d.address.to_ascii_uppercase()))
    {
        return Some(dev);
    }
    if ssp_repair_done
        && let Some(mac) = ssp_accepted_addr
        && let Some(dev) = devices.iter().find(|d| d.address.eq_ignore_ascii_case(mac))
    {
        return Some(dev);
    }
    if same_phone_reconnected
        && let Some(base) = baseline
        && let Some(dev) = devices
            .iter()
            .find(|d| d.connected && base.get(&d.address.to_ascii_uppercase()) == Some(&false))
    {
        return Some(dev);
    }
    if mzdd_closed_early_on_bond {
        return devices
            .iter()
            .find(|d| d.connected)
            .or_else(|| (devices.len() == 1).then_some(&devices[0]));
    }
    None
}

/// Returns `true` when forgetting `addr` removes the last remaining paired Bluetooth phone.
/// Used as belt-and-suspenders alongside `cprxd`'s per-MAC HAP teardown so forgetting the sole
/// paired phone always issues `ClearPairings` (zero orphaned controllers in `homekit.bin` and
/// never leaving `user_disconnected=true` armed with 0 paired phones).
fn is_forgetting_last_bt_device(devices: &[BluetoothDevice], addr: &str) -> bool {
    !devices
        .iter()
        .any(|d| !d.address.eq_ignore_ascii_case(addr))
}

fn resolve_camera_shm_path() -> PathBuf {
    if let Some(p) = std::env::var_os("MZD_CAM_SHM").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    mzd_protocol::default_camera_shm_path()
}

fn should_skip_l1_input(flags: u8) -> bool {
    (flags & (INPUT_FLAG_WAKE_CONSUMED | INPUT_FLAG_STEALTH_DARK)) != 0
}

const fn guest_ready_caps_for_display(has_display: bool) -> u32 {
    if has_display {
        GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI | GUEST_CAP_EXTENDED_TELEMETRY
    } else {
        0
    }
}

const DEMAND_CARPLAY_POLL_TIMEOUT_MS: i32 = 16;
const DEMAND_FLIP_WATCHDOG_TIMEOUT: Duration = Duration::from_millis(100);
/// Upper bound on single-flip `gpu_wait_us` after an intentional VFR idle park before flagging
/// a genuine stall/missed VSync (> 2 VBlanks at 60 Hz).
const DEMAND_IDLE_GPU_WAIT_MISS_US: u64 = 35_000;
/// Single 60 Hz VSync period budget for CPU render submission on a demand-driven flip.
const DEMAND_RENDER_MISS_US: u64 = 16_667;

fn emit_knob_hid_event(ui_rec: &FlightEmitter, report: CarPlayHidReport) {
    ui_rec.emit(FlightEvent::KnobHid {
        sel: report.sel,
        back: report.back,
        home: report.home,
        dx: report.dx,
        dy: report.dy,
        wheel: report.wheel,
    });
}

fn sync_carplay_hid_live(
    live: bool,
    carplay_hid: &mut CarPlayHidState,
    multitouch: &mut MultiTouchRouter,
    input_bridge: Option<&RealtimeInputBridge>,
    hid_sender: &CarPlayHidSender,
    ui_rec: &FlightEmitter,
) {
    if let Some(bridge) = input_bridge {
        if let Some(rel) = bridge.set_live_carplay(live) {
            emit_knob_hid_event(ui_rec, rel);
        }
        // Keep fallback state quiescent while `RealtimeInputBridge` is authoritative.
        let _ = carplay_hid.set_live(false);
        return;
    }
    if !live
        && multitouch.any_down()
        && let Some(lift_pkt) = multitouch.release_all_for_carplay()
    {
        hid_sender.send(&lift_pkt);
    }
    if let Some(rel) = carplay_hid.set_live(live) {
        emit_carplay_hid_report(hid_sender, ui_rec, rel);
    }
}

/// Batch-aware dispatcher for 16-byte Layer-1 `/run/mzd/input.sock` slices.
///
/// Groups simultaneous multi-touch contacts sharing a non-zero `ts_ms` via
/// `same_ts_touch_batch_len` so 2-finger pinch gestures emit atomic `"MT"` frames without
/// dropping slot 1, while preserving strict chronological order across Buttons/Rotary/Touch.
#[allow(clippy::too_many_arguments)]
fn dispatch_mzd_input_batch<F>(
    events: &[MzdInputEvent],
    now: Instant,
    now_ms: u64,
    elapsed_s: f64,
    in_live_carplay: &mut bool,
    touch_clock: &mut TouchTimestampClock,
    multitouch: &mut MultiTouchRouter,
    input_bridge: Option<&RealtimeInputBridge>,
    native_touch_down: &mut bool,
    carplay_hid: &mut CarPlayHidState,
    hid_sender: &CarPlayHidSender,
    ui_rec: &FlightEmitter,
    subsys: &mut GuestSubsystems,
    mut audio_player: Option<&mut UsbAudioPlayer>,
    engine: &mut KodoEngine,
    compute_in_live_carplay: &F,
) where
    F: Fn(&KodoEngine) -> bool,
{
    let mut idx = 0;
    while idx < events.len() {
        let n = same_ts_touch_batch_len(&events[idx..]);
        let slice = &events[idx..idx + n];
        idx += n;

        if should_skip_l1_input(slice[0].flags) {
            continue;
        }
        if slice[0].kind == InputKind::Touch as u8 && *in_live_carplay {
            *native_touch_down = false;
            if let Some(bridge) = input_bridge {
                bridge.forward_carplay_touch_batch(slice, now_ms);
            } else {
                let ev_us = touch_clock.resolve_us(slice[0].ts_ms, now_ms);
                let mt = multitouch.process_touch_batch(slice, ev_us, true, false);
                if let Some(ref pre) = mt.pre_up_hid {
                    hid_sender.send(pre);
                }
                if let Some(ref pkt) = mt.primary_hid {
                    hid_sender.send(pkt);
                }
            }
            continue;
        }
        for &inp in slice {
            dispatch_mzd_input_event(
                inp,
                now,
                now_ms,
                elapsed_s,
                in_live_carplay,
                touch_clock,
                multitouch,
                input_bridge,
                native_touch_down,
                carplay_hid,
                hid_sender,
                ui_rec,
                subsys,
                audio_player.as_deref_mut(),
                engine,
                compute_in_live_carplay,
            );
        }
    }
}

/// Dispatch one 16-byte Layer-1 `/run/mzd/input.sock` event into live CarPlay HID or Kodo.
///
/// Uses hardware event timestamps (`inp.ts_ms`) via `TouchTimestampClock` for CarPlay touch
/// samples so multiple 100 Hz LVDS moves drained in one 60 Hz frame preserve true 10 ms spacing
/// and never collapse under `TOUCH_MOVE_PACE_US`.
#[allow(clippy::too_many_arguments)]
fn dispatch_mzd_input_event<F>(
    inp: MzdInputEvent,
    now: Instant,
    now_ms: u64,
    elapsed_s: f64,
    in_live_carplay: &mut bool,
    touch_clock: &mut TouchTimestampClock,
    multitouch: &mut MultiTouchRouter,
    input_bridge: Option<&RealtimeInputBridge>,
    native_touch_down: &mut bool,
    carplay_hid: &mut CarPlayHidState,
    hid_sender: &CarPlayHidSender,
    ui_rec: &FlightEmitter,
    subsys: &mut GuestSubsystems,
    audio_player: Option<&mut UsbAudioPlayer>,
    engine: &mut KodoEngine,
    compute_in_live_carplay: &F,
) where
    F: Fn(&KodoEngine) -> bool,
{
    // Skip wake-consumed / stealth-dark inputs; volume/mute arrive purely via `EvtVolumeUi`.
    if should_skip_l1_input(inp.flags) {
        return;
    }
    match InputKind::try_from(inp.kind) {
        Ok(InputKind::Rotary) => match RotaryId::try_from(inp.code) {
            Ok(RotaryId::Commander) => {
                let d = inp.x.clamp(-127, 127) as i8;
                if *in_live_carplay {
                    if let Some(bridge) = input_bridge {
                        if let Some((rep, cnt)) = bridge.forward_carplay_rotary(i32::from(d)) {
                            for _ in 0..cnt {
                                emit_knob_hid_event(ui_rec, rep);
                            }
                        }
                    } else if let Some((rep, cnt)) = carplay_hid.handle_rotary(i32::from(d)) {
                        for _ in 0..cnt {
                            emit_carplay_hid_report(hid_sender, ui_rec, rep);
                        }
                    }
                } else {
                    engine.handle_input(KodoInput::CommanderRotate(d), elapsed_s);
                }
            }
            Ok(RotaryId::Volume) | Err(_) => {}
        },
        Ok(InputKind::Button) => {
            if let Ok(key) = MzdCarKey::try_from(inp.code) {
                let pressed = inp.phase == InputPhase::Down as u8;
                if *in_live_carplay && CarPlayHidState::is_carplay_key(key) {
                    if let Some(bridge) = input_bridge {
                        if let Some(rep) = bridge.forward_carplay_key(key, pressed, now) {
                            emit_knob_hid_event(ui_rec, rep);
                        }
                    } else if let CarPlayKeyResult::Send(rep) =
                        carplay_hid.handle_key(key, pressed, now)
                    {
                        emit_carplay_hid_report(hid_sender, ui_rec, rep);
                    }
                } else {
                    subsys.handle_button(key, pressed, now_ms, engine, elapsed_s);
                    drain_subsys_directives(
                        subsys,
                        carplay_hid,
                        input_bridge,
                        hid_sender,
                        ui_rec,
                        audio_player,
                        engine,
                        elapsed_s,
                    );
                    *in_live_carplay = compute_in_live_carplay(engine);
                    sync_carplay_hid_live(
                        *in_live_carplay,
                        carplay_hid,
                        multitouch,
                        input_bridge,
                        hid_sender,
                        ui_rec,
                    );
                }
            }
        }
        Ok(InputKind::Touch) => {
            let slot = inp.code;
            let down = matches!(
                InputPhase::try_from(inp.phase),
                Ok(InputPhase::Down | InputPhase::Move)
            );
            let x = inp.x.clamp(0, 800) as u16;
            let y = inp.y.clamp(0, 480) as u16;
            let ev_us = touch_clock.resolve_us(inp.ts_ms, now_ms);
            if *in_live_carplay {
                *native_touch_down = false;
                if let Some(bridge) = input_bridge {
                    bridge.forward_carplay_touch_batch(&[inp], now_ms);
                } else {
                    let mt = multitouch.process_single_slot(slot, down, x, y, ev_us, true, false);
                    if let Some(ref pre) = mt.pre_up_hid {
                        hid_sender.send(pre);
                    }
                    if let Some(ref pkt) = mt.primary_hid {
                        hid_sender.send(pkt);
                    }
                }
            } else {
                if multitouch.any_down()
                    && let Some(lift_pkt) = multitouch.release_all_for_carplay()
                {
                    hid_sender.send(&lift_pkt);
                } else {
                    multitouch.reset();
                }
                if slot == 0 {
                    let kind = match InputPhase::try_from(inp.phase) {
                        Ok(InputPhase::Down) => {
                            *native_touch_down = true;
                            Some(TouchEventKind::Down)
                        }
                        Ok(InputPhase::Move) => {
                            if *native_touch_down {
                                Some(TouchEventKind::Move)
                            } else {
                                // Drop orphan Move from a pre-modal CarPlay or wake-consumed touch
                                // until a fresh finger Down arrives so an active finger cannot
                                // fabricate a false tap on a newly surfaced CriticalWarning modal.
                                None
                            }
                        }
                        Ok(InputPhase::Up) => {
                            if *native_touch_down {
                                *native_touch_down = false;
                                Some(TouchEventKind::Up)
                            } else {
                                None
                            }
                        }
                        Ok(InputPhase::Cancel) => {
                            if *native_touch_down {
                                *native_touch_down = false;
                                Some(TouchEventKind::Cancel)
                            } else {
                                None
                            }
                        }
                        Err(_) => None,
                    };
                    if let Some(kind) = kind {
                        // Pass true monotonic hardware evdev timestamp (`ev_us`, 100 Hz LVDS)
                        // instead of 60 Hz frame-quantized `elapsed_s` so multiple touch moves
                        // drained in one compositor frame preserve exact `~10 ms` spacing for
                        // Settings / Home / Map momentum estimation!
                        let touch_ts_s = (ev_us as f64) * 1e-6;
                        engine.handle_input(
                            KodoInput::Touch {
                                kind,
                                x: f32::from(x),
                                y: f32::from(y),
                            },
                            touch_ts_s,
                        );
                        *in_live_carplay = compute_in_live_carplay(engine);
                        sync_carplay_hid_live(
                            *in_live_carplay,
                            carplay_hid,
                            multitouch,
                            input_bridge,
                            hid_sender,
                            ui_rec,
                        );
                    }
                }
            }
        }
        Err(_) => {}
    }
}

/// Synchronizes Layer-1 `HalEvent::Bluetooth` discoverability & brand-new / same-phone re-paired
/// detection with `GuestSubsystems` (`PAIR_COEX_1` + deferred `SetRadioCoex` flush) and `KodoEngine`.
#[derive(Debug, Default)]
struct BtPairingSync {
    baseline_devices: Option<HashMap<String, bool>>,
    ssp_accepted_addr: Option<String>,
    requested_at: Option<Instant>,
    cancel_grace_until: Option<Instant>,
    last_discoverable: bool,
    explicit_cancel: bool,
}

#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct BtPairEventOutcome {
    new_phone_paired: bool,
    paired_mac: Option<String>,
    paired_name: Option<String>,
}

impl BtPairingSync {
    fn on_start_pairing(&mut self, devices: &[BluetoothDevice], now: Instant) {
        self.baseline_devices = Some(snapshot_bt_devices(devices));
        self.ssp_accepted_addr = None;
        self.requested_at = Some(now);
        self.cancel_grace_until = None;
        self.explicit_cancel = false;
    }

    fn on_ssp_accepted(&mut self, addr: &str) {
        if self.baseline_devices.is_some() {
            self.ssp_accepted_addr = Some(addr.to_ascii_uppercase());
        }
    }

    fn on_cancel_pairing(&mut self, expired: bool, now: Instant) {
        self.baseline_devices = None;
        self.ssp_accepted_addr = None;
        self.requested_at = None;
        self.cancel_grace_until = Some(now + PAIRING_ACK_GRACE);
        self.explicit_cancel = !expired;
    }

    #[allow(clippy::too_many_arguments)]
    fn on_bt_event(
        &mut self,
        adapter_name: &str,
        discoverable: bool,
        remaining_s: u16,
        devices: &[BluetoothDevice],
        fault: Option<&str>,
        now: Instant,
        now_ms: u64,
        elapsed_s: f64,
        subsys: &mut GuestSubsystems,
        engine: &mut KodoEngine,
    ) -> BtPairEventOutcome {
        if discoverable {
            self.requested_at = None;
        } else {
            self.cancel_grace_until = None;
        }
        // Keep baseline connection flags current when an already-known phone drops BT ACL upon
        // entering pairing mode, so re-pairing the exact same phone later triggers a clean edge.
        if let Some(ref mut base) = self.baseline_devices {
            for (mac, was_conn) in base.iter_mut() {
                if *was_conn
                    && !devices
                        .iter()
                        .any(|d| d.address.eq_ignore_ascii_case(mac) && d.connected)
                {
                    *was_conn = false;
                }
            }
        }
        let brand_new_phone = self
            .baseline_devices
            .as_ref()
            .is_some_and(|base| pairing_has_new_device(base, devices));
        let ssp_repair_done = self.baseline_devices.is_some()
            && self.ssp_accepted_addr.as_deref().is_some_and(|mac| {
                devices
                    .iter()
                    .any(|d| d.address.eq_ignore_ascii_case(mac) && d.connected)
                    || (self.last_discoverable && !discoverable && fault.is_none())
            });
        let same_phone_reconnected = (self.last_discoverable || discoverable)
            && self.baseline_devices.as_ref().is_some_and(|base| {
                devices.iter().any(|d| {
                    d.connected && base.get(&d.address.to_ascii_uppercase()) == Some(&false)
                })
            });
        let mzdd_closed_early_on_bond = self.baseline_devices.is_some()
            && self.last_discoverable
            && !discoverable
            && !self.explicit_cancel
            && fault.is_none()
            && remaining_s > 0
            && !devices.is_empty();
        let new_phone_paired = brand_new_phone
            || ssp_repair_done
            || same_phone_reconnected
            || mzdd_closed_early_on_bond;
        let paired_device = if new_phone_paired {
            find_newly_paired_device(
                self.baseline_devices.as_ref(),
                self.ssp_accepted_addr.as_deref(),
                devices,
                brand_new_phone,
                ssp_repair_done,
                same_phone_reconnected,
                mzdd_closed_early_on_bond,
            )
        } else {
            None
        };
        let paired_mac = paired_device.map(|d| d.address.clone());
        let paired_name = paired_device
            .map(|d| d.name.trim().to_string())
            .filter(|s| !s.is_empty());
        let paired_connected = paired_device.is_some_and(|d| d.connected);
        let pre_ack_grace = !discoverable
            && fault.is_none()
            && !new_phone_paired
            && subsys.is_bt_pairing_active()
            && !self.last_discoverable
            && self
                .requested_at
                .is_some_and(|t| now.saturating_duration_since(t) < PAIRING_ACK_GRACE);
        if new_phone_paired {
            self.baseline_devices = None;
            self.ssp_accepted_addr = None;
            self.requested_at = None;
            if discoverable {
                self.cancel_grace_until = Some(now + PAIRING_ACK_GRACE);
                subsys.push_hal(HalCommand::BtCancelPairing);
            }
            // Do NOT send `SetPairingMode(false)` or flush `SetRadioCoex(true)` on bare
            // `Bonded=true`: keep WL1285Q BT airtime open (`bt_coex_state=1`) through post-SSP
            // SDP + iAP2 and target `ConnectSession` strictly at the newly bonded phone!
            subsys.on_new_phone_paired(
                paired_mac.clone(),
                paired_name.clone(),
                paired_connected,
                now_ms,
            );
        } else {
            if (self.last_discoverable && !discoverable)
                || (!discoverable && !pre_ack_grace && subsys.is_bt_pairing_active())
            {
                self.baseline_devices = None;
                self.ssp_accepted_addr = None;
                self.requested_at = None;
                if subsys.is_bt_pairing_active() {
                    subsys.on_set_pairing_mode(false);
                }
            }
            subsys.on_bt_devices_observed(devices, now_ms);
        }
        let timed_out_now = self.last_discoverable
            && !discoverable
            && !new_phone_paired
            && !self.explicit_cancel
            && fault.is_none()
            && remaining_s == 0;
        self.last_discoverable = discoverable;
        let post_cancel_grace = discoverable
            && !subsys.is_bt_pairing_active()
            && self.cancel_grace_until.is_some_and(|until| now < until);
        let eff_discoverable =
            (discoverable && !new_phone_paired && !post_cancel_grace) || pre_ack_grace;
        let eff_remaining = if pre_ack_grace && remaining_s == 0 {
            120
        } else if eff_discoverable {
            remaining_s
        } else {
            0
        };
        let eff_expired = !eff_discoverable
            && !new_phone_paired
            && !self.explicit_cancel
            && (timed_out_now || engine.frame().pairing_expired);
        apply_bt_event_to_kodo(
            engine,
            adapter_name,
            eff_discoverable,
            eff_remaining,
            eff_expired,
            devices,
            fault,
            elapsed_s,
        );
        if new_phone_paired {
            engine.on_new_bt_device_paired_named(paired_name.as_deref());
        }
        BtPairEventOutcome {
            new_phone_paired,
            paired_mac,
            paired_name,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn drain_subsys_directives(
    subsys: &mut GuestSubsystems,
    carplay_hid: &mut CarPlayHidState,
    input_bridge: Option<&RealtimeInputBridge>,
    hid_sender: &CarPlayHidSender,
    ui_rec: &FlightEmitter,
    mut audio_player: Option<&mut UsbAudioPlayer>,
    engine: &mut KodoEngine,
    elapsed_s: f64,
) {
    while let Some(dir) = subsys.outbox_directives.pop_front() {
        match dir {
            DaemonDirective::CarPlayHidHome { pressed } => {
                if let Some(bridge) = input_bridge {
                    if let Some(rep) = bridge.set_carplay_home(pressed) {
                        emit_knob_hid_event(ui_rec, rep);
                    }
                } else if let Some(rep) = carplay_hid.set_home(pressed) {
                    emit_carplay_hid_report(hid_sender, ui_rec, rep);
                }
            }
            DaemonDirective::CarPlayHidBack { pressed } => {
                if let Some(bridge) = input_bridge {
                    if let Some(rep) = bridge.set_carplay_back(pressed) {
                        emit_knob_hid_event(ui_rec, rep);
                    }
                } else if let Some(rep) = carplay_hid.set_back(pressed) {
                    emit_carplay_hid_report(hid_sender, ui_rec, rep);
                }
            }
            DaemonDirective::StopNativeUsbAudio => {
                if let Some(ap) = audio_player.as_deref_mut() {
                    ap.yield_to_projection();
                }
            }
            DaemonDirective::PauseNativeUsbAudio => {
                if let Some(ap) = audio_player.as_deref_mut() {
                    ap.on_transient_focus_lost();
                }
            }
            DaemonDirective::ResumeNativeUsbAudio => {
                if engine.frame().audio_source == AudioSource::Usb
                    && let Some(ap) = audio_player.as_deref_mut()
                {
                    ap.on_transient_focus_regained();
                }
            }
            DaemonDirective::ForwardToKodo(hk) => {
                engine.handle_input(KodoInput::KeyPress(hk), elapsed_s);
            }
            DaemonDirective::ForwardKeyReleaseToKodo(hk) => {
                engine.handle_input(KodoInput::KeyRelease(hk), elapsed_s);
            }
        }
    }
}

/// Returns `true` when post-Frame-1 background subsystems (`gl-oem-icons`, `MapRuntime`,
/// `UsbAudioPlayer`, `gl-usb-scan`, DMABUF/Continuity/UDP sockets) may initialize without stealing
/// CPU or eMMC bandwidth from the 520 ms 4-stage First Breath cold-boot reveal animation.
/// Wave 22B + 22C + Wave 25 hardware TN-LVDS PWM backlight choreography (`CmdSetBacklightScale = 0x0119`).
///
/// Tracks the last transient multiplier sent to `mzdd` so we emit strictly on state edges (zero
/// 60 Hz socket spam) while guaranteeing:
/// - Cold Boot Veil (`!init_rev && !stealth_prewake`): unified `50%` Day & Night over `380 ms`
///   strictly BEFORE `CmdGuestReady` (starts LEDs smoothly from `0` with zero full-Day flash AND
///   zero `boot-002` CAN `night -> day` PWM rollercoaster, keeping the crest visible at low dim!).
/// - Cold Boot 0-Phone Home: `100%` over `280 ms` strictly BEFORE `CmdGuestReady`.
/// - Door-Open Stealth Pre-Wake (`!init_rev && stealth_prewake`): pins `0%` (`ramp_ms: 0`)
///   strictly BEFORE `CmdGuestReady` so `set_stealth_dark(false)` on ACC ON never flashes full-Day
///   PWM, holds `0%` across dark pre-IDR CarPlay wait, and ramps smoothly UP (`0 -> 50%` over
///   `380 ms` for Veil, `0 -> 100%` over `320 ms` when waking straight into live painted CarPlay,
///   or `0 -> 100%` over `280 ms` for 0-phone Home / modal).
/// - Veil -> CarPlay 2-stage choreography: holds unified `50%` through Stage A (`ExitingToCarPlay`,
///   `140 ms` crest fade to pure `#000000`), then ramps `50% -> 100%` over `320 ms` phase-locked
///   1:1 with Stage B lifting live painted CarPlay out of obsidian!
/// - Veil -> Home / modal / timeout / `bt_ready` empty: `100%` over `320 ms` phase-locked with
///   Home bloom.
/// - FMVSS 111 Reverse preempt: instant `100%` (`0 ms`), cleanly re-dimming over `240 ms` if
///   Reverse exits back into an active Boot Veil.
#[derive(Debug, Default)]
struct BacklightScaleSync {
    last_sent_scale_pct: Option<u8>,
}

impl BacklightScaleSync {
    const VEIL_SCALE_PCT: u8 = 50;
    const FULL_SCALE_PCT: u8 = 100;

    const VEIL_REVEAL_RAMP_MS: u16 = 380;
    const HOME_REVEAL_RAMP_MS: u16 = 280;
    const VEIL_EXIT_RAMP_MS: u16 = 320;
    const REVERSE_TO_VEIL_RAMP_MS: u16 = 240;

    const fn new() -> Self {
        Self {
            last_sent_scale_pct: None,
        }
    }

    const fn veil_scale_pct(_night_mode: bool) -> u8 {
        Self::VEIL_SCALE_PCT
    }

    const fn is_in_veil_dim(ef: &KodoFrameState, in_rev: bool) -> bool {
        !in_rev
            && ef.awake
            && matches!(
                ef.boot_veil_phase,
                greenlight_kodo::state::BootVeilPhase::Active
                    | greenlight_kodo::state::BootVeilPhase::ExitingToCarPlay
            )
            && ef.confirm_active.is_none()
            && matches!(ef.lifecycle_op_visible, LifecycleOpState::Idle)
    }

    const fn is_holding_dark_cp_idr(ef: &KodoFrameState, in_rev: bool) -> bool {
        !in_rev
            && ef.awake
            && matches!(ef.screen, Screen::CarPlay)
            && ef.cp_enter_from_boot_veil
            && !ef.carplay_video_ready
            && ef.confirm_active.is_none()
            && matches!(ef.lifecycle_op_visible, LifecycleOpState::Idle)
    }

    /// Compute the initial pre-`CmdGuestReady` backlight ramp command (strictly before Layer 1
    /// lifts the LVDS backlight so physical LEDs start smoothly from `0` with zero flash!).
    fn initial_cold_boot_cmd(
        &mut self,
        boot_veil_active: bool,
        init_rev: bool,
        stealth_prewake_boot: bool,
        night_mode: bool,
    ) -> Option<HalCommand> {
        if init_rev {
            self.last_sent_scale_pct = Some(Self::FULL_SCALE_PCT);
            return None;
        }
        if stealth_prewake_boot {
            // Pin `mzdd`'s transient scale to `0%` strictly BEFORE `CmdGuestReady` so when ACC
            // turns ON (`set_stealth_dark(false)` -> `snap_awake()`), physical PWM remains 0
            // (zero full-Day flash!) until `sync_for_frame` ramps smoothly UP (`0 -> 50%`
            // over `380 ms` for Boot Veil, `0 -> 100%` over `320 ms` for pre-connected CarPlay
            // once IDR is ready, or `0 -> 100%` over `280 ms` for 0-phone Home). FMVSS 111
            // Reverse bypasses `scale_pct == 0` in 0 ms inside `mzdd`, and `on_shutdown_reset()`
            // resets `Some(0) -> 100%` on pre-wake timeout.
            self.last_sent_scale_pct = Some(0);
            return Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            });
        }
        if boot_veil_active {
            let scale_pct = Self::veil_scale_pct(night_mode);
            self.last_sent_scale_pct = Some(scale_pct);
            Some(HalCommand::SetBacklightScale {
                scale_pct,
                ramp_ms: Self::VEIL_REVEAL_RAMP_MS,
            })
        } else {
            self.last_sent_scale_pct = Some(Self::FULL_SCALE_PCT);
            Some(HalCommand::SetBacklightScale {
                scale_pct: Self::FULL_SCALE_PCT,
                ramp_ms: Self::HOME_REVEAL_RAMP_MS,
            })
        }
    }

    /// Edge-triggered 60 Hz sync emitting `SetBacklightScale` strictly when desired scale changes.
    fn sync_for_frame(
        &mut self,
        ef: &KodoFrameState,
        rev_hw: bool,
        night_mode: bool,
    ) -> Option<HalCommand> {
        let in_rev = rev_hw || ef.screen == Screen::Reverse;
        if !in_rev && !ef.awake && matches!(self.last_sent_scale_pct, None | Some(0)) {
            // Still asleep in Door-Open Stealth Pre-Wake before ACC ON (pinned at 0% PWM).
            return None;
        }
        if self.last_sent_scale_pct == Some(0) && Self::is_holding_dark_cp_idr(ef, in_rev) {
            // Door-Open Pre-Wake woke straight into CarPlay while first IDR is still arriving:
            // keep physical PWM cleanly at 0% until `carplay_video_ready` lifts live CarPlay!
            return None;
        }
        let desired = if Self::is_in_veil_dim(ef, in_rev) {
            Self::veil_scale_pct(night_mode)
        } else {
            Self::FULL_SCALE_PCT
        };
        if self.last_sent_scale_pct == Some(desired) {
            return None;
        }
        let ramp_ms = if in_rev {
            0
        } else {
            match self.last_sent_scale_pct {
                None | Some(0) => {
                    if desired < Self::FULL_SCALE_PCT {
                        Self::VEIL_REVEAL_RAMP_MS
                    } else if ef.screen == Screen::CarPlay {
                        Self::VEIL_EXIT_RAMP_MS
                    } else {
                        Self::HOME_REVEAL_RAMP_MS
                    }
                }
                Some(prev) if prev < Self::FULL_SCALE_PCT && desired == Self::FULL_SCALE_PCT => {
                    Self::VEIL_EXIT_RAMP_MS
                }
                Some(_) => Self::REVERSE_TO_VEIL_RAMP_MS,
            }
        };
        self.last_sent_scale_pct = Some(desired);
        Some(HalCommand::SetBacklightScale {
            scale_pct: desired,
            ramp_ms,
        })
    }

    /// Re-sync backlight scale after an `mzdd` reconnect or late initial connect (`HalFrame::Hello`)
    /// before signaling `CmdGuestReady` (uses `ramp_ms: 0` so a mid-drive `mzdd` watchdog restart
    /// never dips brightness, while preserving a `0%` Door-Open Stealth Pre-Wake pin).
    fn on_hal_reconnect(
        &mut self,
        ef: &KodoFrameState,
        rev_hw: bool,
        night_mode: bool,
    ) -> Option<HalCommand> {
        let in_rev = rev_hw || ef.screen == Screen::Reverse;
        if !in_rev && !ef.awake {
            if self.last_sent_scale_pct == Some(0) {
                return Some(HalCommand::SetBacklightScale {
                    scale_pct: 0,
                    ramp_ms: 0,
                });
            }
            self.last_sent_scale_pct = None;
            return None;
        }
        if self.last_sent_scale_pct == Some(0) && Self::is_holding_dark_cp_idr(ef, in_rev) {
            return Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            });
        }
        let desired = if Self::is_in_veil_dim(ef, in_rev) {
            Self::veil_scale_pct(night_mode)
        } else {
            Self::FULL_SCALE_PCT
        };
        self.last_sent_scale_pct = Some(desired);
        Some(HalCommand::SetBacklightScale {
            scale_pct: desired,
            ramp_ms: 0,
        })
    }

    /// Reset transient scale cleanly on shutdown if currently dimmed (including stealth `0%` pin).
    fn on_shutdown_reset(&mut self) -> Option<HalCommand> {
        if self
            .last_sent_scale_pct
            .is_some_and(|p| p < Self::FULL_SCALE_PCT)
        {
            self.last_sent_scale_pct = Some(Self::FULL_SCALE_PCT);
            Some(HalCommand::SetBacklightScale {
                scale_pct: Self::FULL_SCALE_PCT,
                ramp_ms: 0,
            })
        } else {
            None
        }
    }
}

/// Re-sync transient backlight scale and signal `CmdGuestReady` on `HalFrame::Hello` strictly when
/// this `hal.sock` connection has NOT already sent `CmdGuestReady` (genuine `mzdd` reconnect or
/// late initial connect).
///
/// On normal cold boot, `MzdGuestClient::connect_with_wait()` connects `hal.sock` without draining
/// the initial `HalFrame::Hello` that `mzdd` queues on accept, then cold boot sends
/// `initial_cold_boot_cmd()` (`380 ms` / `280 ms` ramp, or `0%` stealth pin) +
/// `signal_guest_ready()` (`is_guest_ready_sent() == true`). Skipping `on_hal_reconnect()` when
/// `is_guest_ready_sent()` is already `true` ensures Loop Iteration #1's drained initial `Hello`
/// never stomps the active cold-boot PWM ramp with `ramp_ms: 0`!
/// Bounded tracker mapping in-flight HAL command IDs to static command names so every non-OK
/// `HalFrame::Ack` is surfaced loudly with exact `(id, cmd, status, detail)` diagnostics (`#33`).
const MAX_PENDING_HAL_ACKS: usize = 128;

#[derive(Debug, Default)]
struct PendingHalAckTracker {
    entries: VecDeque<(u32, &'static str)>,
}

impl PendingHalAckTracker {
    fn track(&mut self, id: u32, label: &'static str) {
        if self.entries.len() >= MAX_PENDING_HAL_ACKS {
            let _ = self.entries.pop_front();
        }
        self.entries.push_back((id, label));
    }

    fn take(&mut self, id: u32) -> Option<&'static str> {
        let pos = self.entries.iter().position(|(k, _)| *k == id)?;
        self.entries.remove(pos).map(|(_, label)| label)
    }

    fn clear(&mut self) {
        self.entries.clear();
    }
}

/// Dispatch a state-changing or user-triggered `HalCommand` with `want_ack: true` and register its
/// command ID in `tracker` so any non-OK `HalAck` from `mzdd` / `mzd-vm` fails loudly in logs.
fn send_hal_cmd_tracked(
    mzd: &mut MzdGuestClient,
    tracker: &mut PendingHalAckTracker,
    cmd: HalCommand,
) -> Option<u32> {
    let label = hal_command_label(&cmd);
    let id = mzd.send_cmd_ack(cmd)?;
    tracker.track(id, label);
    Some(id)
}

fn signal_guest_ready_tracked(
    mzd: &mut MzdGuestClient,
    tracker: &mut PendingHalAckTracker,
    caps: u32,
) -> bool {
    if let Some(id) = mzd.signal_guest_ready_id(caps) {
        tracker.track(id, "GuestReady");
        true
    } else {
        false
    }
}

fn handle_hal_hello_guest_ready(
    mzd: &mut MzdGuestClient,
    tracker: &mut PendingHalAckTracker,
    backlight_scale: &mut BacklightScaleSync,
    ef: &KodoFrameState,
    rev_hw: bool,
    night_mode: bool,
    caps: u32,
) {
    if !mzd.is_guest_ready_sent() {
        if let Some(cmd) = backlight_scale.on_hal_reconnect(ef, rev_hw, night_mode)
            && send_hal_cmd_tracked(mzd, tracker, cmd).is_none()
        {
            gl_warn!("MZD_BACKLIGHT_SCALE_RECONNECT_SEND_ERR: hal disconnected");
        }
        if !signal_guest_ready_tracked(mzd, tracker, caps) {
            gl_warn!("MZD_GUEST_READY_RECONNECT_SEND_ERR: caps=0x{caps:x}");
        }
    }
}

/// Apply a `UiEvent::SetView` request while preserving lazy `Take Screen` post-IDR reveal gating
/// when switching onto CarPlay after `Take(Accessory)` (and respecting FMVSS 111 hardware Reverse).
fn apply_ui_set_view(
    view: greenlight_compositor::ui::ActiveView,
    rev_hw: bool,
    now_ms: u64,
    elapsed_s: f64,
    engine: &mut KodoEngine,
    subsys: &mut GuestSubsystems,
) {
    if matches!(view, greenlight_compositor::ui::ActiveView::CarPlay)
        && !rev_hw
        && engine.frame().screen != Screen::CarPlay
        && engine.frame().screen != Screen::Reverse
        && (subsys.is_screen_taken_by_accessory() || subsys.is_awaiting_post_idr_reveal())
    {
        subsys.focus_carplay(false, now_ms, engine, elapsed_s);
    } else {
        apply_daemon_view_to_kodo(engine, view, elapsed_s);
        subsys.sync_local_screen_owner(engine.frame().screen, now_ms, engine, elapsed_s);
    }
}

/// Grace window suppressing stale in-flight `HalEvent::Audio` / `HalEvent::VehicleSetting`
/// hardware echoes after a local user EQ, BCM setting, or HUD brightness mutation (Wave 27).
const VEHICLE_ECHO_GRACE: Duration = Duration::from_millis(600);

/// Optimistic local mirror + per-key echo-suppression guard for `KodoVehicleState` mutations.
///
/// Prevents delayed TAU/BCM hardware readback echoes (e.g., `0x019C` carrying step `N-1` while
/// the user is already at step `N+1`) from snapping EQ/Vehicle/HUD sliders backwards under the
/// driver's knob or finger, while immediately confirming matching echoes and accepting hardware's
/// authoritative value once [`VEHICLE_ECHO_GRACE`] elapses or `mzdd` reconnects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct InFlightBcmWrite {
    key: MzdVehicleSettingKey,
    prev_value: VehicleSettingValue,
    prev_hud_pct: u8,
    attempted_value: VehicleSettingValue,
}

#[derive(Debug, Default)]
struct VehicleStateEchoGuard {
    pending_eq: HashMap<AudioEqParam, (i8, Instant)>,
    pending_bcm: HashMap<MzdVehicleSettingKey, (VehicleSettingValue, Instant)>,
    pending_hud_brightness: Option<(u8, Instant)>,
    in_flight_bcm_cmds: HashMap<u32, InFlightBcmWrite>,
}

/// Convert `0..=100%` ADD HUD brightness onto Mazda's signed `-20..=+20` step range
/// (exact 1:1 mirror of `mzdd-core::settings::hud_brightness_pct_to_step`).
#[inline]
const fn hud_percent_to_step(percent: u8) -> i32 {
    let pct = if percent > 100 { 100 } else { percent };
    (((pct as u16 * 40 + 50) / 100) as i32) - 20
}

/// Convert Mazda's signed `-20..=+20` ADD HUD brightness step onto `0..=100%`.
#[inline]
const fn hud_step_to_percent(step: i32) -> u8 {
    let s = if step < -20 {
        -20
    } else if step > 20 {
        20
    } else {
        step
    };
    (((s + 20) * 100 + 20) / 40) as u8
}

impl VehicleStateEchoGuard {
    fn on_local_eq(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        param: AudioEqParam,
        value: i8,
        now: Instant,
    ) {
        vehicle_state.set_eq_value(param, value);
        let target = vehicle_state.eq_value(param);
        self.pending_eq
            .insert(param, (target, now + VEHICLE_ECHO_GRACE));
    }

    fn on_local_bcm(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        key: MzdVehicleSettingKey,
        value: VehicleSettingValue,
        now: Instant,
    ) {
        if key == MzdVehicleSettingKey::Custom {
            return;
        }
        vehicle_state.set_bcm_value(key, &value);
        if key == MzdVehicleSettingKey::HudBrightness {
            if let VehicleSettingValue::Int(step) = value {
                vehicle_state.hud_brightness_percent = if (-20..=20).contains(&step) {
                    hud_step_to_percent(step)
                } else {
                    step.clamp(0, 100) as u8
                };
            }
            // Reconcile `HudBrightness` echoes strictly against the exact BCM value target.
            self.pending_hud_brightness = None;
        }
        self.pending_bcm
            .insert(key, (value, now + VEHICLE_ECHO_GRACE));
    }

    fn on_local_hud_brightness(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        percent: u8,
        now: Instant,
    ) {
        let clamped = percent.min(100);
        let expected_step = hud_percent_to_step(clamped);
        vehicle_state.hud_brightness_percent = clamped;
        vehicle_state.set_bcm_value(
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(expected_step),
        );
        self.pending_hud_brightness = Some((clamped, now + VEHICLE_ECHO_GRACE));
        self.pending_bcm
            .remove(&MzdVehicleSettingKey::HudBrightness);
    }

    fn apply_hal_audio(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        bose_amp: bool,
        eq: impl IntoIterator<Item = (AudioEqParam, i8)>,
        now: Instant,
    ) -> bool {
        let prev = *vehicle_state;
        vehicle_state.bose_amp_present = bose_amp;
        for (param, val) in eq {
            let clamped = param.clamp(val);
            if let Some(&(expected, deadline)) = self.pending_eq.get(&param) {
                if clamped == expected {
                    self.pending_eq.remove(&param);
                    vehicle_state.set_eq_value(param, clamped);
                } else if now < deadline {
                    continue;
                } else {
                    self.pending_eq.remove(&param);
                    vehicle_state.set_eq_value(param, clamped);
                }
            } else {
                vehicle_state.set_eq_value(param, clamped);
            }
        }
        *vehicle_state != prev
    }

    fn apply_hal_vehicle_setting(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        resolved: MzdVehicleSettingKey,
        value: &VehicleSettingValue,
        now: Instant,
    ) -> bool {
        if resolved == MzdVehicleSettingKey::Custom {
            return false;
        }
        let prev = *vehicle_state;
        if let Some(&(expected, deadline)) = self.pending_bcm.get(&resolved) {
            if *value == expected {
                self.pending_bcm.remove(&resolved);
            } else if now < deadline {
                return false;
            } else {
                self.pending_bcm.remove(&resolved);
            }
        }
        if resolved == MzdVehicleSettingKey::HudBrightness
            && let Some((expected_pct, deadline)) = self.pending_hud_brightness
        {
            let expected_step = hud_percent_to_step(expected_pct);
            let matches = match *value {
                VehicleSettingValue::Int(v) if (-20..=20).contains(&v) => v == expected_step,
                VehicleSettingValue::Int(v) => v.clamp(0, 100) as u8 == expected_pct,
                _ => false,
            };
            if matches {
                self.pending_hud_brightness = None;
            } else if now < deadline {
                return false;
            } else {
                self.pending_hud_brightness = None;
            }
        }
        if resolved == MzdVehicleSettingKey::HudBrightness
            && let VehicleSettingValue::Int(v) = *value
        {
            if (-20..=20).contains(&v) {
                vehicle_state.set_bcm_value(resolved, value);
                vehicle_state.hud_brightness_percent = hud_step_to_percent(v);
            } else {
                let pct = v.clamp(0, 100) as u8;
                vehicle_state.hud_brightness_percent = pct;
                vehicle_state.set_bcm_value(
                    resolved,
                    &VehicleSettingValue::Int(hud_percent_to_step(pct)),
                );
            }
        } else {
            vehicle_state.set_bcm_value(resolved, value);
        }
        *vehicle_state != prev
    }

    /// Snapshot the current canonical value for `key` from `vehicle_state` before mutating it.
    fn current_bcm_value(
        vehicle_state: &KodoVehicleState,
        key: MzdVehicleSettingKey,
    ) -> VehicleSettingValue {
        let raw = vehicle_state.bcm_value(key);
        if key.is_bool() {
            VehicleSettingValue::Bool(raw != 0)
        } else {
            VehicleSettingValue::Int(raw)
        }
    }

    /// Record an ACK-tracked `SetVehicleSetting` write so non-`Ok` ACKs roll back `vehicle_state`
    /// cleanly (since `mzdd` emits no corrective `HalEvent::VehicleSetting` on `Err` or unchanged
    /// CAN RX frames) and tighten `DoorLockMode` `bcm_max_values` on AT5/MT `InvalidValue`.
    fn on_local_bcm_tracked(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        cmd_id: u32,
        key: MzdVehicleSettingKey,
        value: VehicleSettingValue,
        now: Instant,
    ) {
        if key == MzdVehicleSettingKey::Custom {
            return;
        }
        // If another write for the same key is still in flight, inherit its pre-mutation baseline
        // so chained rejections roll all the way back to the last hardware-confirmed value.
        let (prev_value, prev_hud_pct) = self
            .in_flight_bcm_cmds
            .values()
            .find(|e| e.key == key)
            .map(|e| (e.prev_value, e.prev_hud_pct))
            .unwrap_or_else(|| {
                (
                    Self::current_bcm_value(vehicle_state, key),
                    vehicle_state.hud_brightness_percent,
                )
            });
        self.on_local_bcm(vehicle_state, key, value, now);
        self.in_flight_bcm_cmds.insert(
            cmd_id,
            InFlightBcmWrite {
                key,
                prev_value,
                prev_hud_pct,
                attempted_value: value,
            },
        );
    }

    /// Reconcile a `HalFrame::Ack` against tracked in-flight `SetVehicleSetting` writes.
    ///
    /// Returns `Some((key, status, rolled_back_or_pruned))` when `cmd_id` matched a tracked write.
    fn on_bcm_ack(
        &mut self,
        vehicle_state: &mut KodoVehicleState,
        cmd_id: u32,
        status: AckStatus,
    ) -> Option<(MzdVehicleSettingKey, AckStatus, bool)> {
        let entry = self.in_flight_bcm_cmds.remove(&cmd_id)?;
        if status == AckStatus::Ok {
            // Advance baseline of any newer pipelined writes for the same key to this accepted value.
            let accepted_hud_pct = if entry.key == MzdVehicleSettingKey::HudBrightness {
                match entry.attempted_value {
                    VehicleSettingValue::Int(step) if (-20..=20).contains(&step) => {
                        hud_step_to_percent(step)
                    }
                    VehicleSettingValue::Int(v) => v.clamp(0, 100) as u8,
                    _ => vehicle_state.hud_brightness_percent,
                }
            } else {
                entry.prev_hud_pct
            };
            for pending in self.in_flight_bcm_cmds.values_mut() {
                if pending.key == entry.key {
                    pending.prev_value = entry.attempted_value;
                    pending.prev_hud_pct = accepted_hud_pct;
                }
            }
            return Some((entry.key, status, false));
        }

        let mut state_changed = false;
        // Dynamically prune unsupported upper DoorLockMode choices (e.g. AT5 `0..=4` or MT `0..=2`).
        if entry.key == MzdVehicleSettingKey::DoorLockMode
            && status == AckStatus::InvalidValue
            && let VehicleSettingValue::Int(attempted_int) = entry.attempted_value
            && let Some(slot) =
                greenlight_kodo::state::vehicle_setting_key_slot(MzdVehicleSettingKey::DoorLockMode)
        {
            let cur_max = vehicle_state.bcm_max_values[slot];
            let tightened = (attempted_int - 1).clamp(0, cur_max);
            if tightened < cur_max {
                vehicle_state.bcm_max_values[slot] = tightened;
                state_changed = true;
            }
        }

        // Only revert the displayed value once no newer write for the same key is still in flight.
        let has_newer_for_key = self
            .in_flight_bcm_cmds
            .values()
            .any(|other| other.key == entry.key);
        if !has_newer_for_key {
            self.pending_bcm.remove(&entry.key);
            if entry.key == MzdVehicleSettingKey::HudBrightness {
                self.pending_hud_brightness = None;
                vehicle_state.hud_brightness_percent = entry.prev_hud_pct;
            }
            vehicle_state.set_bcm_value(entry.key, &entry.prev_value);
            state_changed = true;
        }
        Some((entry.key, status, state_changed))
    }

    /// Clear in-flight optimistic guards on an authoritative `mzdd` reconnect resync so post-restart
    /// hardware snapshots hydrate cleanly.
    fn clear_pending(&mut self) {
        self.pending_eq.clear();
        self.pending_bcm.clear();
        self.pending_hud_brightness = None;
        self.in_flight_bcm_cmds.clear();
    }
}

/// Concise Kodo Rule 05 status notice for rejected `HalCommand::SetVehicleSetting` ACKs.
fn vehicle_setting_ack_error_notice(status: AckStatus, detail: &str) -> &'static str {
    match status {
        AckStatus::BlockedByInterlock => {
            if detail.to_ascii_lowercase().contains("ignition") {
                "Ignition required"
            } else {
                "Shift to Park to change"
            }
        }
        AckStatus::InhibitedByReverse => "Unavailable in Reverse",
        AckStatus::InvalidValue => "Option not supported on this trim",
        AckStatus::Unsupported | AckStatus::DisabledByPolicy => "Setting not available",
        _ => "Setting update failed",
    }
}

/// Wave 23B: One-line reveal path classifier for `GREENLIGHT_BOOT_REVEAL` drive diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootRevealMode {
    BootVeil,
    PrewakeDirectCarPlay,
    HomeZeroPhone,
    Reverse,
    Modal,
}

impl BootRevealMode {
    const fn as_str(self) -> &'static str {
        match self {
            Self::BootVeil => "boot_veil",
            Self::PrewakeDirectCarPlay => "prewake_direct_carplay",
            Self::HomeZeroPhone => "home_0phone",
            Self::Reverse => "reverse",
            Self::Modal => "modal",
        }
    }
}

fn classify_boot_reveal_mode(ef: &KodoFrameState, rev_hw: bool) -> BootRevealMode {
    if rev_hw || ef.screen == Screen::Reverse {
        BootRevealMode::Reverse
    } else if ef.confirm_active.is_some()
        || !matches!(ef.lifecycle_op_visible, LifecycleOpState::Idle)
        || ef.pairing_active
    {
        BootRevealMode::Modal
    } else if ef.screen == Screen::CarPlay {
        BootRevealMode::PrewakeDirectCarPlay
    } else if ef.boot_veil_phase == greenlight_kodo::state::BootVeilPhase::Active {
        BootRevealMode::BootVeil
    } else {
        BootRevealMode::HomeZeroPhone
    }
}

/// Apply an ignition/display `WakeSleep` edge across `KodoEngine`, `GuestSubsystems` (Wave 23B
/// Door-Open Stealth Pre-Wake -> direct CarPlay / Boot Veil focus sync), and one-shot reveal
/// diagnostics (`acc_on_reveal` + `GREENLIGHT_BOOT_REVEAL`).
#[allow(clippy::too_many_arguments)]
fn apply_power_wake_sleep(
    awake: bool,
    rev_hw: bool,
    dmabuf_live: bool,
    now_ms: u64,
    elapsed_s: f64,
    snap: &StateSnapshot,
    day_brightness_pct: u8,
    acc_on_reveal_emitted: &mut bool,
    waterfall: &BootWaterfall,
    engine: &mut KodoEngine,
    subsys: &mut GuestSubsystems,
) {
    let was_awake = engine.frame().awake;
    engine.handle_input(KodoInput::WakeSleep { awake }, elapsed_s);
    if awake {
        subsys.set_audio_output_ready(true);
    } else {
        subsys.on_sleep_or_dark();
        subsys.sync_post_idr_gate_to_engine(engine);
    }
    if awake && !was_awake {
        subsys.on_wake_from_sleep(now_ms, engine, elapsed_s);
        if !*acc_on_reveal_emitted {
            *acc_on_reveal_emitted = true;
            let wake_bl = snap.backlight_pct.max(day_brightness_pct);
            waterfall.emit_custom("acc_on_reveal", Some(&format!("brightness_pct={wake_bl}")));
            let mode = classify_boot_reveal_mode(engine.frame(), rev_hw);
            gl_log!(
                "GREENLIGHT_BOOT_REVEAL: mode={} paired={} cp_live={} dmabuf={}",
                mode.as_str(),
                engine.paired_devices().len(),
                engine.frame().carplay_live,
                dmabuf_live,
            );
        }
    }
}

fn should_start_deferred_boot_subsystems(
    wake: f32,
    awake: bool,
    rev_hw: bool,
    reveal_elapsed: Duration,
) -> bool {
    rev_hw || !awake || wake >= 0.995 || reveal_elapsed >= Duration::from_millis(650)
}

fn should_start_deferred_boot_subsystems_for_frame(
    ef: &KodoFrameState,
    rev_hw: bool,
    reveal_elapsed: Duration,
) -> bool {
    if ef.boot_veil_phase == greenlight_kodo::state::BootVeilPhase::Active && ef.awake && !rev_hw {
        return ef.boot_veil_elapsed_s >= greenlight_kodo::state::BOOT_VEIL_REVEAL_FADE_SECS
            || reveal_elapsed >= Duration::from_millis(280);
    }
    should_start_deferred_boot_subsystems(ef.wake, ef.awake, rev_hw, reveal_elapsed)
}

fn enter_boot_menu_ack_error_notice(status: AckStatus, detail: &str) -> Option<&str> {
    if status == AckStatus::Ok {
        return None;
    }
    if status == AckStatus::BlockedByInterlock {
        return Some("Shift to Park for Boot Options");
    }
    let trimmed = detail.trim();
    if !trimmed.is_empty() {
        Some(trimmed)
    } else {
        Some("Boot Options unavailable")
    }
}

fn reboot_stock_ack_error_notice(
    status: AckStatus,
    detail: &str,
    live_usb_try: bool,
) -> Option<&str> {
    if status == AckStatus::Ok {
        return None;
    }
    if status == AckStatus::BlockedByInterlock {
        return Some(if live_usb_try {
            "Shift to Park to return to Mazda Connect"
        } else {
            "Shift to Park to Reboot"
        });
    }
    let trimmed = detail.trim();
    if !trimmed.is_empty() {
        Some(trimmed)
    } else if live_usb_try {
        Some("Return to Mazda Connect unavailable")
    } else {
        Some("Reboot to Stock unavailable")
    }
}

/// Edge-tracked Display `SCREEN_OFF` and Power (`acc_on && !stealth_dark`) wake synchronizer.
///
/// Prevents unrelated `HalEvent::Power` / `HalEvent::Display` updates from aborting a manual
/// Screen Off exhale or waking a manually blanked display, while guaranteeing zero-touch wake on:
/// - `acc_on && !stealth_dark` transitions `false -> true` (ACC Off -> On or Stealth-Dark exit)
/// - Layer-1 `SCREEN_OFF` transitions `true -> false` (wake-on-touch/knob or ACC-On clear).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DisplayPowerSync {
    last_power_awake: bool,
    last_screen_off: bool,
}

impl DisplayPowerSync {
    fn from_initial_snapshot(init_snap: &StateSnapshot) -> Self {
        let last_power_awake = if init_snap.seq == 0 {
            true
        } else {
            init_snap.is_acc_on() && (init_snap.flags & MzdFlags::STEALTH_DARK) == 0
        };
        let last_screen_off = (init_snap.flags & MzdFlags::SCREEN_OFF) != 0;
        Self {
            last_power_awake,
            last_screen_off,
        }
    }

    fn initial_should_sleep(&self) -> bool {
        !self.last_power_awake || self.last_screen_off
    }

    fn is_power_awake(&self) -> bool {
        self.last_power_awake
    }

    fn on_screen_off_observed(&mut self, screen_off: bool, snap: &StateSnapshot) -> bool {
        let woke = self.last_screen_off && !screen_off;
        self.last_screen_off = screen_off;
        let power_awake = if snap.seq == 0 {
            self.last_power_awake
        } else {
            snap.is_acc_on() && (snap.flags & MzdFlags::STEALTH_DARK) == 0
        };
        if woke && power_awake {
            self.last_power_awake = true;
            return true;
        }
        false
    }

    fn on_power_event(
        &mut self,
        acc_on: bool,
        stealth_dark: bool,
        snap: &StateSnapshot,
    ) -> (Option<bool>, bool) {
        let awake = acc_on && !stealth_dark;
        let prev = self.last_power_awake;
        self.last_power_awake = awake;
        if !awake {
            if prev {
                (Some(false), false)
            } else {
                (None, false)
            }
        } else if !prev {
            let clear_screen_off = (snap.flags & MzdFlags::SCREEN_OFF) != 0 || self.last_screen_off;
            (Some(true), clear_screen_off)
        } else {
            (None, false)
        }
    }
}

/// Explicit cooperative DRM-master yield/reclaim state machine (`EvtYieldDrmMaster` ->
/// `CmdDrmYielded` -> wait for `Ack`/failover lifecycle -> `CmdClaimDrmMaster` -> `CmdGuestReady`).
///
/// Prevents the 16 ms immediate-reclaim race where `state.shm` still has `DRM_FAILOVER == 0`
/// right after the Guest drops DRM master and before `mzdd` processes `CmdDrmYielded`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum DrmYieldTracker {
    #[default]
    Owned,
    AwaitingYieldAck {
        reason: DrmYieldReason,
        cmd_id: Option<u32>,
        yielded_at: Instant,
    },
    YieldedToLayer1 {
        reason: DrmYieldReason,
        saw_failover: bool,
        acked_at: Instant,
    },
}

impl DrmYieldTracker {
    fn begin_yield(&mut self, reason: DrmYieldReason, cmd_id: Option<u32>, now: Instant) {
        *self = Self::AwaitingYieldAck {
            reason,
            cmd_id,
            yielded_at: now,
        };
    }

    fn on_hal_ack(&mut self, id: u32, snap: &StateSnapshot, now: Instant) {
        if let Self::AwaitingYieldAck {
            reason,
            cmd_id: Some(expected),
            ..
        } = *self
            && id == expected
        {
            *self = Self::YieldedToLayer1 {
                reason,
                saw_failover: snap.is_drm_failover(),
                acked_at: now,
            };
        }
    }

    fn poll_ready_to_reclaim(&mut self, snap: &StateSnapshot, now: Instant) -> bool {
        match *self {
            Self::Owned => false,
            Self::AwaitingYieldAck {
                reason,
                cmd_id,
                yielded_at,
            } => {
                if snap.is_drm_failover() {
                    *self = Self::YieldedToLayer1 {
                        reason,
                        saw_failover: true,
                        acked_at: now,
                    };
                    return false;
                }
                if cmd_id.is_none()
                    || now.saturating_duration_since(yielded_at) >= DRM_YIELD_ACK_FALLBACK_TIMEOUT
                {
                    *self = Self::YieldedToLayer1 {
                        reason,
                        saw_failover: false,
                        acked_at: now,
                    };
                    return self.poll_ready_to_reclaim(snap, now);
                }
                false
            }
            Self::YieldedToLayer1 {
                reason,
                ref mut saw_failover,
                acked_at,
            } => {
                if snap.is_drm_failover() {
                    *saw_failover = true;
                    return false;
                }
                if reason == DrmYieldReason::Reverse && snap.is_reverse() {
                    return false;
                }
                if reason == DrmYieldReason::Recovery
                    && !*saw_failover
                    && now.saturating_duration_since(acked_at) < DRM_RECOVERY_SETTLE_GRACE
                {
                    return false;
                }
                true
            }
        }
    }

    fn mark_reclaimed(&mut self) {
        *self = Self::Owned;
    }
}

struct BootWaterfall {
    seen: Mutex<HashSet<&'static str>>,
    emitter: FlightEmitter,
}

impl BootWaterfall {
    fn new(emitter: FlightEmitter) -> Self {
        Self {
            seen: Mutex::new(HashSet::new()),
            emitter,
        }
    }

    fn claim(&self, stage_name: &'static str) -> bool {
        self.seen
            .lock()
            .map(|mut s| s.insert(stage_name))
            .unwrap_or(false)
    }

    fn emit_stage(&self, stage: BootStage, detail: Option<&str>) {
        if !self.claim(stage.as_str()) {
            return;
        }
        let ts_us = greenlight_recorder::mono_us();
        println!("{}", BootProfiler::format_log_line(stage, ts_us, detail));
        self.emitter.emit(FlightEvent::BootStage {
            stage: stage.as_str().into(),
            detail: detail.map(str::to_string),
        });
    }

    fn emit_custom(&self, stage: &'static str, detail: Option<&str>) {
        if !self.claim(stage) {
            return;
        }
        let ts_us = greenlight_recorder::mono_us();
        match detail {
            Some(d) => println!("BOOT_STAGE stage={stage} ts_us={ts_us} detail={d}"),
            None => println!("BOOT_STAGE stage={stage} ts_us={ts_us}"),
        }
        self.emitter.emit(FlightEvent::BootStage {
            stage: stage.into(),
            detail: detail.map(str::to_string),
        });
    }
}

/// Atomically create `<run_dir>/guest-warmed` once all deferred Kodo shaders/FBOs/VBOs have
/// warmed and rendered at least 1 post-warm frame (faulting hot `.text`/`.rodata` pages cleanly
/// into RAM) so `/init` can release `mmcblk0p4 remount,rw` and `mzd-vpu` prewarm without
/// stalling `greenlightd`!
///
/// Best-effort no-op (`Ok(false)`) when `run_dir` does not exist (desktop/headless tests);
/// uses `create_new(true)` + atomic `rename(2)` so symlinks can never be followed or clobbered.
fn stamp_guest_warmed_marker(run_dir: &std::path::Path) -> std::io::Result<bool> {
    if !run_dir.is_dir() {
        return Ok(false);
    }
    let pid = std::process::id();
    let final_path = run_dir.join("guest-warmed");
    let tmp_path = run_dir.join(format!(".guest-warmed.{pid}.tmp"));
    let _ = std::fs::remove_file(&tmp_path);
    let mut f = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&tmp_path)?;
    if let Err(e) = std::io::Write::write_all(&mut f, format!("pid={pid}\n").as_bytes()) {
        drop(f);
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e);
    }
    drop(f);
    if let Err(e) = std::fs::rename(&tmp_path, &final_path) {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e);
    }
    Ok(true)
}

/// Emit `BOOT_STAGE stage=kodo_warmed` and `GREENLIGHT_KODO_WARMED` **strictly BEFORE** atomically
/// stamping `<run_dir>/guest-warmed`!
///
/// Ordering invariant (`Wave 10B`): stamping `<run_dir>/guest-warmed` immediately wakes `/init` to
/// run `mount -o remount,rw /` (`mmcblk0p4` cold first-write block ~450-690 ms). Running
/// `waterfall.emit_custom("kodo_warmed", ...)` and `gl_log!("GREENLIGHT_KODO_WARMED: ...")` FIRST
/// guarantees their `.text`/`.rodata` pages are already faulted and emitted BEFORE `/init` touches
/// `mmcblk0p4`, eliminating Boot A's `693 ms` post-stamp demand-page stall!
fn emit_guest_warmed_once_with(
    waterfall: &BootWaterfall,
    run_dir: &std::path::Path,
    backend_tag: &str,
    elapsed_ms: u128,
    mut stamp_fn: impl FnMut(&std::path::Path) -> std::io::Result<bool>,
) {
    let marker_path = run_dir.join("guest-warmed");
    let will_stamp = run_dir.is_dir();
    waterfall.emit_custom(
        "kodo_warmed",
        Some(&format!("backend={backend_tag},exec_ms={elapsed_ms}")),
    );
    gl_log!(
        "GREENLIGHT_KODO_WARMED: elapsed_ms={elapsed_ms} backend={backend_tag} stamping={will_stamp} marker={}",
        marker_path.display()
    );
    if let Err(e) = stamp_fn(run_dir) {
        gl_warn!(
            "GREENLIGHT_KODO_WARMED_MARKER_ERR: elapsed_ms={elapsed_ms} marker={} err={e}",
            marker_path.display()
        );
    }
}

fn emit_guest_warmed_once(
    waterfall: &BootWaterfall,
    run_dir: &std::path::Path,
    backend_tag: &str,
    elapsed_ms: u128,
) {
    emit_guest_warmed_once_with(
        waterfall,
        run_dir,
        backend_tag,
        elapsed_ms,
        stamp_guest_warmed_marker,
    );
}

/// Single crash-safe storage flush barrier shared across `ShutdownRequested`, `RebootStock`,
/// `EnterBootMenu`, `UsbUpdate`, `UsbOsUpdate`, and clean exit: waits for any in-flight async
/// write AND actively retries any prior transient async failure (e.g. early-boot `EROFS`).
fn flush_guest_storage_barrier(
    async_storage: &mut Option<AsyncGuestStorageFlusher>,
    storage: &mut GuestStorage,
) -> std::io::Result<bool> {
    match async_storage.as_mut() {
        Some(flusher) => flusher.flush_sync(storage),
        None => storage.flush(),
    }
}

/// Route a [`GnssMapsAction`] from Layer-1 `HalEvent::GnssFix` into `MapRuntime` (when spawned)
/// or directly into `KodoEngine` during early boot so native Maps stays live from Frame 1.
fn apply_gnss_maps_action(
    action: GnssMapsAction,
    map_rt: &mut Option<MapRuntime>,
    engine: &mut KodoEngine,
    elapsed_s: f64,
) {
    match action {
        GnssMapsAction::Fix {
            lat_deg,
            lon_deg,
            heading_deg,
            speed_mps,
            horizontal_accuracy_m,
            timestamp_ms,
        } => {
            if let Some(ref mut rt) = *map_rt
                && let Some(coord) = GeoCoord::new(lat_deg, lon_deg)
                && let Ok(fix) = GpsFix::new(
                    coord,
                    speed_mps,
                    heading_deg,
                    horizontal_accuracy_m,
                    timestamp_ms,
                )
            {
                let _ = rt.on_gps_fix(fix, engine, elapsed_s);
            } else {
                engine.handle_input(
                    KodoInput::MapGpsFix {
                        lat_deg,
                        lon_deg,
                        heading_deg,
                        speed_mps,
                    },
                    elapsed_s,
                );
            }
        }
        GnssMapsAction::Lost => {
            if let Some(ref mut rt) = *map_rt {
                rt.on_gps_lost(engine, elapsed_s);
            } else {
                engine.handle_input(KodoInput::MapGpsLost, elapsed_s);
            }
        }
        GnssMapsAction::None => {}
    }
}

/// Configure `KodoEngine` initial boot state strictly before `DisplayBackend::open()`:
/// - `init_rev`: FMVSS 111 `< 20 ms` cold Reverse fast path (`paint_frame1 = false`).
/// - `initial_should_sleep`: snap `awake = false, wake = 0.0` immediately (`enter_cold_stealth_sleep`)
///   so Door-Open Stealth Pre-Wake paints pure `#000000` Frame 0 with 0 shaders / 0 draw calls,
///   and arm Boot Veil for ACC-ON wake when paired phones exist.
/// - Cold boot with paired phone(s): arm the Wave 22B Sculpted Mazda Crest Boot Veil (`try_arm_boot_veil`)
///   so Frame 1 swaps the Veil strictly before `backlight_revealed` (zero Home flash!).
/// - Cold boot with 0 paired phones: call `arm_cold_boot_reveal()` so `DisplayBackend::open()` paints
///   Frame 0 black modeset -> Frame 1 pre-warmed mist/horizon with the 520 ms First Breath reveal!
fn prepare_cold_boot_engine(
    engine: &mut KodoEngine,
    init_rev: bool,
    init_cam_locked: bool,
    init_cam_warming: bool,
    initial_should_sleep: bool,
) -> bool {
    if init_rev {
        engine.enter_cold_reverse_boot(init_cam_locked, init_cam_warming);
        false
    } else if initial_should_sleep {
        engine.enter_cold_stealth_sleep();
        engine.arm_boot_veil_for_wake();
        false
    } else if engine.try_arm_boot_veil() {
        true
    } else {
        engine.arm_cold_boot_reveal();
        true
    }
}

const fn screen_label(screen: Screen) -> &'static str {
    match screen {
        Screen::Home => "Home",
        Screen::Settings => "Settings",
        Screen::Fm => "Fm",
        Screen::Maps => "Maps",
        Screen::Vehicle => "Vehicle",
        Screen::CarPlayStandby => "CarPlayStandby",
        Screen::CarPlay => "CarPlay",
        Screen::Reverse => "Reverse",
    }
}

enum DisplayBackend {
    KodoGles(Box<KodoGlesHost>),
    CpuDrm(Box<CpuDrmDisplay>),
}

impl DisplayBackend {
    fn open(engine: &mut KodoEngine, init_rev: bool, paint_home_frame1: bool) -> Self {
        match KodoGlesHost::try_open() {
            Ok(mut host) => {
                if init_rev {
                    host.warm_reverse_path();
                    if let Err(e) = host.render_and_swap_with_camera(engine, true, None, None, None)
                    {
                        gl_warn!("GREENLIGHT_INIT_SWAP_ERR: phase=init_rev err={e}");
                    }
                } else if paint_home_frame1 && engine.is_boot_veil_active() {
                    // Wave 22B: Pre-warm ONLY the 3 Boot Veil shaders (`crest_veil`, `ribbon`,
                    // `msdf`) + `384x308` normal map + MSDF atlas and present Frame 1 = Sculpted
                    // Mazda Crest Boot Veil + paired device whisper directly on `drmModeSetCrtc`
                    // BEFORE `backlight_revealed` (zero Home flash, 0 wasted VSyncs!).
                    host.warm_boot_veil_fast_path();
                    engine.step(1.0 / 60.0, 0.016);
                    if let Err(e) =
                        host.render_and_swap_with_camera(engine, false, None, None, None)
                    {
                        gl_warn!("GREENLIGHT_INIT_SWAP_ERR: phase=boot_veil_frame1 err={e}");
                    }
                } else if paint_home_frame1 {
                    // Frame 0: clean 0-shader black `drmModeSetCrtc` LVDS modeset.
                    if let Err(e) =
                        host.render_and_swap_with_camera(engine, false, None, None, None)
                    {
                        gl_warn!("GREENLIGHT_INIT_SWAP_ERR: phase=home_frame0 err={e}");
                    }
                    // Pre-warm core Home shaders + `fbo_mist`/`fbo_backdrop` + `RGBA8 tex_msdf`
                    // (~7-11 ms warm Mesa 24.0.9 cache), begin 520 ms 4-stage First Breath reveal,
                    // and swap real Frame 1 with atmospheric halo BEFORE backlight reveal!
                    host.warm_home_fast_path();
                    if engine.is_cold_boot_reveal_armed() {
                        engine.begin_cold_boot_reveal();
                    }
                    engine.step(1.0 / 60.0, 0.016);
                    if let Err(e) =
                        host.render_and_swap_with_camera(engine, false, None, None, None)
                    {
                        gl_warn!("GREENLIGHT_INIT_SWAP_ERR: phase=home_frame1 err={e}");
                    }
                } else if let Err(e) =
                    host.render_and_swap_with_camera(engine, false, None, None, None)
                {
                    gl_warn!("GREENLIGHT_INIT_SWAP_ERR: phase=dark_frame0 err={e}");
                }
                gl_log!("GREENLIGHT_DISPLAY_BACKEND: kodo_gles2");
                Self::KodoGles(Box::new(host))
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_KODO_GLES_FALLBACK: {e} (using CPU DRM)");
                let mut cpu = CpuDrmDisplay::open();
                let _ = cpu.present_frame(CpuPresentArgs {
                    engine,
                    rev_hw: init_rev,
                    now_live_cp: false,
                    shm_carplay_live: false,
                    proj_frame_updated: false,
                    proj_buf: &[],
                    cam_live: false,
                    cam_buf: &[],
                    frame_start: Instant::now(),
                });
                Self::CpuDrm(Box::new(cpu))
            }
        }
    }

    fn is_kodo_gles(&self) -> bool {
        matches!(self, Self::KodoGles(_))
    }

    fn has_display(&self) -> bool {
        match self {
            Self::KodoGles(_) => true,
            Self::CpuDrm(c) => c.has_display(),
        }
    }

    fn drop_master(&mut self) -> Result<(), String> {
        match self {
            Self::KodoGles(h) => h.drop_master(),
            Self::CpuDrm(c) => c.drop_master(),
        }
    }

    fn reclaim_master(&mut self) -> Result<(), String> {
        match self {
            Self::KodoGles(h) => h.reclaim_master(),
            Self::CpuDrm(c) => c.reclaim_master(),
        }
    }

    fn guest_ready_caps(&self) -> u32 {
        guest_ready_caps_for_display(self.has_display())
    }

    fn dmabuf_stream_live(&self) -> bool {
        match self {
            Self::KodoGles(h) => h.dmabuf_stream_live(),
            Self::CpuDrm(_) => false,
        }
    }

    fn camera_dmabuf_stream_live(&self) -> bool {
        match self {
            Self::KodoGles(h) => h.camera_dmabuf_stream_live(),
            Self::CpuDrm(_) => false,
        }
    }

    fn reset_carplay_to_black(&mut self) {
        if let Self::KodoGles(h) = self {
            h.reset_carplay_to_black();
        }
    }

    fn clear_carplay_video(&mut self, video_ipc: Option<&PacedDmabufClient>) {
        if let Self::KodoGles(h) = self {
            let _ = h.clear_dmabufs(video_ipc);
        }
    }
}

/// Translate `KodoAction::SetVolume` into `mzd-protocol` commands (`P1-1a`).
///
/// Only `AudioStream::Music` emits `HalCommand::SetMute` — adjusting Nav, Voice, or Phone prompt
/// volume MUST NEVER send `SetMute { muted: false }` and accidentally unmute muted Music!
/// Preserves the exact Layer-1 latched sub-stream (`Voice` vs `Call`, `Chime` vs `Nav`) so
/// touch-dragging the slider while Siri (`Voice`) is latched never writes `Call` instead.
fn volume_action_to_hal_cmds(
    stream: KodoAudioStream,
    level: u8,
    muted: bool,
    max_vol: u8,
    last_latched_mzd: Option<MzdAudioStream>,
) -> (HalCommand, Option<HalCommand>) {
    let vol_cmd = HalCommand::SetVolume {
        level: kodo_vol_to_mzd(level, max_vol),
        stream: Some(kodo_stream_to_mzd_with_latch(stream, last_latched_mzd)),
    };
    let mute_cmd =
        matches!(stream, KodoAudioStream::Music).then_some(HalCommand::SetMute { muted });
    (vol_cmd, mute_cmd)
}

/// Resolve Reverse camera `(locked, warming_up)` signal state for `KodoEngine`.
///
/// Wire protocol (`mzd-protocol` `camera_sig_state` / `mzd-cam` `CameraSignalState`):
/// - `0 = CAM_SIGNAL_LEGACY` (unknown / legacy daemon)
/// - `1 = CAM_SIGNAL_WARMING` (`ADV7182 IN_LOCK == 0`: unlocked and warming up — NEVER an instant
///   fault! `KodoEngine` strictly owns the single `REVERSE_WARMUP_TIMEOUT_SECS = 1.5 s` fail-safe
///   timer before showing `"Camera Signal Unavailable"`!)
/// - `2 = CAM_SIGNAL_LOCKED` (`ADV7182 IN_LOCK == 1`: real locked video)
///
/// When zero-copy DMABUF camera IPC (`/run/mzd/camera.sock`) is active (`cam_ipc_connected`),
/// require an actually bound `RG16` camera frame (`cam_dmabuf_live == true`) before reporting
/// `locked = true` so Reverse entry NEVER blends a 1-frame solid-black `tex_reverse` while
/// waiting <= 16.67 ms for the first camera DMABUF to bind.
const fn resolve_reverse_camera_signal(
    last_cam_ipc_sig: Option<u8>,
    snap_camera_sig_state: u8,
    cam_ipc_connected: bool,
    cam_dmabuf_live: bool,
    cam_shm_active_locked: bool,
) -> (bool, bool) {
    let explicit_sig = match last_cam_ipc_sig {
        Some(s) => Some(s),
        None if snap_camera_sig_state > 0 => Some(snap_camera_sig_state),
        None => None,
    };
    if matches!(explicit_sig, Some(1)) {
        return (false, true);
    }
    let locked = if cam_ipc_connected {
        cam_dmabuf_live && matches!(explicit_sig, Some(2) | None)
    } else {
        match explicit_sig {
            Some(2) => true,
            _ => cam_dmabuf_live || cam_shm_active_locked,
        }
    };
    let warming = !locked;
    (locked, warming)
}

/// Silently hydrate all persisted Display & CarPlay settings into `KodoEngine` and `GuestSubsystems`
/// using canonical `(CAT_*, *_ROW_*)` coordinates (invariant across 4-tab and 5-tab layouts).
fn hydrate_kodo_and_subsys_from_settings(
    settings: &GuestSettings,
    engine: &mut KodoEngine,
    subsys: &mut GuestSubsystems,
) {
    engine.set_setting_cycle_silent(
        CAT_DISPLAY,
        DISPLAY_ROW_ILLUMINATION,
        settings.illumination_cycle_idx(),
    );
    engine.set_setting_slider_silent(
        CAT_DISPLAY,
        DISPLAY_ROW_NIGHT_TRIM,
        i32::from(settings.night_trim_step),
    );
    engine.set_setting_cycle_silent(
        CAT_DISPLAY,
        DISPLAY_ROW_AUTO_SCREEN_OFF,
        settings.screen_off_cycle_idx(),
    );
    engine.set_setting_toggle_silent(CAT_DISPLAY, DISPLAY_ROW_WAKE_FOR_NAV, settings.wake_for_nav);
    engine.set_setting_toggle_silent(CAT_DISPLAY, DISPLAY_ROW_AUDIO_BREATH, settings.audio_breath);
    engine.set_setting_cycle_silent(
        CAT_DISPLAY,
        DISPLAY_ROW_TIME_FORMAT,
        usize::from(settings.time_format_24h),
    );
    engine.set_setting_cycle_silent(
        CAT_DISPLAY,
        DISPLAY_ROW_TIMEZONE,
        TimezoneChoice::from_iana(&settings.timezone) as usize,
    );
    engine.set_setting_cycle_silent(
        CAT_CARPLAY,
        CARPLAY_ROW_COMMANDER_HOME,
        settings.commander_home_cycle_idx(),
    );

    subsys.set_night_override(settings.night_override());

    // Respect explicit GREENLIGHT_HOME_MODE env override when set; otherwise apply persisted mapping.
    let env_home_override = std::env::var("GREENLIGHT_HOME_MODE")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .is_some();
    if !env_home_override {
        let (home, fav) = settings.commander_mappings();
        let mut cfg = subsys.buttons.config();
        cfg.home_mapping = home;
        cfg.favorites_mapping = fav;
        subsys.buttons.set_config(cfg);
    }

    // Hydrate cached paired phones strictly before Frame 1 (never overwriting live BlueZ state on
    // a later `adopt_hello_storage` reload) so Home Stop 0 & Standby immediately show the known
    // phone (`"Starting CarPlay…"` / `"Connecting to …"`) instead of flashing `"Pair Phone"`.
    if engine.paired_devices().is_empty() && !settings.cached_paired_devices.is_empty() {
        let ui_devs = cached_paired_devices_to_ui(&settings.cached_paired_devices);
        engine.set_paired_devices(&ui_devs);
    }

    // Wave 30: Hydrate persisted recent prior drives & Concept C Maintenance schedules.
    if !settings.recent_drives.is_empty() {
        let mut entries = [RecentDriveEntry::default(); RECENT_DRIVES_MAX];
        let mut len = 0usize;
        for d in settings.recent_drives.iter().take(RECENT_DRIVES_MAX) {
            entries[len] = d.to_kodo();
            len += 1;
        }
        engine.handle_input(KodoInput::RecentDrivesLoaded { entries, len }, 0.0);
    }
    engine.handle_input(
        KodoInput::MaintenanceSchedulesLoaded(settings.maintenance_schedules.to_kodo()),
        0.0,
    );
}

/// Push debounced Stock Mazda cluster maintenance sync frames (`0x0145`/`0x0131`) strictly when
/// parked + IG-ON + non-Reverse, tracking command IDs silently (`is_user = false`).
#[allow(clippy::too_many_arguments)]
fn maybe_sync_maint_cluster_plan(
    mzd: &mut MzdGuestClient,
    hal_ack_tracker: &mut PendingHalAckTracker,
    engine: &KodoEngine,
    rev_hw: bool,
    ignition: IgnitionState,
    speed_kph_x10: u16,
    gear: VehicleGear,
    pending_maint_cmds: &mut HashMap<u32, (MaintenanceAction, bool)>,
    last_synced_maint_plan: &mut Option<MaintenanceClusterSyncPlan>,
) {
    let parked_ig_on = !rev_hw
        && ignition == IgnitionState::Run
        && speed_kph_x10 == 0
        && !matches!(
            gear,
            VehicleGear::Drive | VehicleGear::Low | VehicleGear::Reverse
        );
    if !parked_ig_on || !mzd.is_connected() {
        return;
    }
    let tel = engine.vehicle_telemetry();
    let plan = tel.maint_schedules.compute_cluster_sync_plan(
        tel.powertrain.odometer_km,
        tel.utc_day,
        &tel.maint,
    );
    if *last_synced_maint_plan == Some(plan) {
        return;
    }
    let mut all_sent = true;
    for action in plan.to_actions() {
        if let Some(id) =
            send_hal_cmd_tracked(mzd, hal_ack_tracker, HalCommand::MaintenanceAction(action))
        {
            if pending_maint_cmds.len() >= 32 {
                pending_maint_cmds.clear();
            }
            pending_maint_cmds.insert(id, (action, false));
        } else {
            all_sent = false;
            break;
        }
    }
    if all_sent {
        *last_synced_maint_plan = Some(plan);
        gl_log!(
            "MZD_MAINT_CLUSTER_SYNC: dist_km={} period={} due=[sched={},tire={},oil={}]",
            plan.sched_dist_km,
            plan.sched_period_u8,
            plan.sched_due,
            plan.tire_due,
            plan.oil_due
        );
    }
}

/// Concise driver-facing notice for a rejected user-initiated Maintenance HAL command.
fn maint_action_ack_error_notice(action: u8, status: AckStatus, detail: &str) -> &str {
    if status == AckStatus::BlockedByInterlock {
        if action == MAINT_ACTION_SET_OIL_MONITOR_MODE {
            "Shift to Park (IG-ON) to change oil mode"
        } else {
            "Shift to Park (IG-ON) to reset"
        }
    } else if !detail.is_empty() {
        detail
    } else if action == MAINT_ACTION_SET_OIL_MONITOR_MODE {
        "Oil mode change unavailable"
    } else {
        "Vehicle action unavailable"
    }
}

/// Reconcile a user-initiated Maintenance HAL ACK against `KodoEngine` and `GuestStorage`.
/// Returns `true` when cluster maintenance sync should be refreshed (e.g., confirmed or rolled-back
/// oil monitor mode switch).
fn apply_user_maint_action_ack(
    act: MaintenanceAction,
    ack: &mzd_protocol::HalAck,
    rev_hw: bool,
    elapsed_s: f64,
    engine: &mut KodoEngine,
    storage: &mut GuestStorage,
) -> bool {
    if act.action == MAINT_ACTION_SET_OIL_MONITOR_MODE {
        if ack.status == AckStatus::Ok {
            let _ = storage.set_maintenance_schedules(engine.vehicle_telemetry().maint_schedules);
        } else {
            // Roll back optimistic toggle in both KodoEngine and GuestStorage so UI & settings.json
            // never desync from the real PCM mode when mzdd rejects the write.
            let prev_flexible = act.value_u8 != 2;
            engine.handle_input(KodoInput::OilMonitorModeReverted(prev_flexible), elapsed_s);
            let _ = storage.set_maintenance_schedules(engine.vehicle_telemetry().maint_schedules);
            if !rev_hw {
                engine.set_status_notice_for(
                    maint_action_ack_error_notice(act.action, ack.status, &ack.detail),
                    3.0,
                );
            }
        }
        return true;
    }

    if ack.status == AckStatus::Ok
        && matches!(
            act.action,
            MAINT_ACTION_RESET_OIL_DETERIORATION
                | MAINT_ACTION_RESET_OIL_CHANGE
                | MAINT_ACTION_RESET_TIRE_ROTATION
                | MAINT_ACTION_RESET_SCHEDULED_MAINT
        )
    {
        engine.handle_input(KodoInput::MaintenanceResetConfirmed, elapsed_s);
    } else if ack.status != AckStatus::Ok && !rev_hw {
        engine.set_status_notice_for(
            maint_action_ack_error_notice(act.action, ack.status, &ack.detail),
            3.0,
        );
    }
    false
}

/// Push persisted Guest display preferences to `mzdd` (called on boot and on `mzdd` reconnect).
fn push_display_prefs_to_mzdd(
    settings: &GuestSettings,
    mzd: &mut MzdGuestClient,
    hal_ack_tracker: &mut PendingHalAckTracker,
) {
    let _ = send_hal_cmd_tracked(
        mzd,
        hal_ack_tracker,
        HalCommand::SetNightMode {
            mode: settings.night_mode_policy(),
        },
    );
    let _ = send_hal_cmd_tracked(
        mzd,
        hal_ack_tracker,
        HalCommand::SetNightTrimStep {
            step: settings.night_trim_step.clamp(-5, 5),
        },
    );
    let _ = send_hal_cmd_tracked(
        mzd,
        hal_ack_tracker,
        HalCommand::SetScreenOffTimeout {
            seconds: settings.screen_off_timeout_secs,
            wake_for_nav: Some(settings.wake_for_nav),
        },
    );
}

/// Apply one canonical `KodoAction::SettingChanged` onto `GuestStorage` + `GuestSubsystems` (`P1-2`).
///
/// Returns `(optional HalCommand to dispatch to mzdd, force_clock_refresh)`.
fn apply_canonical_setting_change(
    cat_idx: usize,
    row_idx: usize,
    value: i32,
    storage: &mut GuestStorage,
    subsys: &mut GuestSubsystems,
) -> (Option<HalCommand>, bool) {
    match SettingRowId::from_canonical(cat_idx, row_idx) {
        Some(SettingRowId::DisplayIllumination) => {
            let (ov, policy) = match value {
                1 => (NightModeOverride::ForceNight, NightModePolicy::Night),
                2 => (NightModeOverride::ForceDay, NightModePolicy::Day),
                _ => (NightModeOverride::AutoCarSync, NightModePolicy::Auto),
            };
            storage.settings_mut().set_night_override(ov);
            subsys.set_night_override(ov);
            (Some(HalCommand::SetNightMode { mode: policy }), false)
        }
        Some(SettingRowId::DisplayAutoScreenOff) => {
            let secs = GuestSettings::screen_off_secs_from_cycle(value.max(0) as usize);
            storage.settings_mut().screen_off_timeout_secs = secs;
            let wake = storage.settings().wake_for_nav;
            (
                Some(HalCommand::SetScreenOffTimeout {
                    seconds: secs,
                    wake_for_nav: Some(wake),
                }),
                false,
            )
        }
        Some(SettingRowId::DisplayWakeForNav) => {
            let wake = value != 0;
            storage.settings_mut().wake_for_nav = wake;
            let secs = storage.settings().screen_off_timeout_secs;
            (
                Some(HalCommand::SetScreenOffTimeout {
                    seconds: secs,
                    wake_for_nav: Some(wake),
                }),
                false,
            )
        }
        Some(SettingRowId::DisplayAudioBreath) => {
            storage.settings_mut().audio_breath = value != 0;
            (None, false)
        }
        Some(SettingRowId::DisplayTimeFormat) => {
            storage.settings_mut().time_format_24h = value != 0;
            (None, true)
        }
        Some(SettingRowId::DisplayTimezone) => {
            storage.settings_mut().timezone = TimezoneChoice::from_index(value).to_iana().into();
            (None, true)
        }
        Some(SettingRowId::CarPlayCommanderHome) => {
            let (home, fav) = GuestSettings::commander_home_from_cycle(value.max(0) as usize);
            storage.settings_mut().set_commander_mapping(home, fav);
            let mut cfg = subsys.buttons.config();
            cfg.home_mapping = home;
            cfg.favorites_mapping = fav;
            subsys.buttons.set_config(cfg);
            (None, false)
        }
        _ => (None, false),
    }
}

/// Immediately transmit `ContinuityCommand::DisconnectSession { clear_bt_last: false, bt_mac: None }`
/// to `cprxd` during `HalEvent::ShutdownRequested` (ACC OFF / quiesce) so CarPlay sends RTSP
/// `TEARDOWN` and suppresses BT paging before `CmdPowerdownReady` tears down `hostapd` & `wlan0`,
/// while preserving `bt-last.txt` for the next ACC ON.
///
/// Returns `true` if the Continuity Unix connection dropped on write error.
fn send_shutdown_carplay_disconnect(
    continuity_bridge: Option<&mut ContinuityIpcBridge>,
    now_ms: u64,
) -> bool {
    let Some(cb) = continuity_bridge else {
        return false;
    };
    let dropped_disc = cb.send_command(
        now_ms,
        ContinuityCommand::DisconnectSession {
            clear_bt_last: false,
            bt_mac: None,
        },
    );
    let dropped_ready = cb.send_command(
        now_ms,
        ContinuityCommand::SetAudioOutputReady { ready: false },
    );
    dropped_disc || dropped_ready
}

/// Immediately tear down local CarPlay DMABUF/SHM video surfaces when the user disconnects,
/// forgets, or starts pairing a new phone so no frozen frame lingers before `cprxd` emits `STOP`.
///
/// Always settles any in-flight non-blocking demand-driven DRM flip and clears queued `PRESENT`
/// timestamps first so GPU scanout and flip telemetry stay consistent across all teardown paths.
#[allow(clippy::too_many_arguments)]
fn teardown_local_carplay_video(
    telemetry: &mut FrameTelemetryState<'_>,
    demand_flip: &mut DemandFlipState,
    backend: &mut Option<DisplayBackend>,
    rev_hw: bool,
    video_ipc: Option<&PacedDmabufClient>,
    camera_ipc: Option<&PacedDmabufClient>,
    run_dir: &std::path::Path,
    shm_has_frame: &mut bool,
    last_proj_seq: &mut u32,
    last_carplay_edge_luma: &mut Option<u8>,
    last_cp_video_ready: &mut bool,
    engine: &mut KodoEngine,
    elapsed_s: f64,
) {
    telemetry.settle_for_video_reset(
        demand_flip,
        backend,
        engine,
        rev_hw,
        video_ipc,
        camera_ipc,
        run_dir,
    );
    if let Some(b) = backend.as_mut() {
        b.clear_carplay_video(video_ipc);
    }
    *shm_has_frame = false;
    *last_proj_seq = 0;
    *last_carplay_edge_luma = None;
    if *last_cp_video_ready {
        *last_cp_video_ready = false;
        engine.handle_input(KodoInput::CarPlayVideoReady(false), elapsed_s);
    }
}

fn sample_bgra_right_edge_luma(buf: &[u32], width: usize, height: usize) -> Option<u8> {
    if buf.len() < width.saturating_mul(height) || width < 780 || height < 340 {
        return None;
    }
    let mut sum: u64 = 0;
    let mut cnt: u64 = 0;
    for y in (140..340).step_by(4) {
        let row = y * width;
        for x in (680..780).step_by(4) {
            let px = buf[row + x];
            let r = (px >> 16) & 0xff;
            let g = (px >> 8) & 0xff;
            let b = px & 0xff;
            sum += u64::from((r * 77 + g * 150 + b * 29) >> 8);
            cnt += 1;
        }
    }
    (cnt > 0).then(|| (sum / cnt).min(255) as u8)
}

fn sample_rgb565_right_edge_luma(src_w: u32, src_h: u32, rgb565_bytes: &[u8]) -> Option<u8> {
    let w = src_w as usize;
    let h = src_h as usize;
    if w < 16 || h < 16 || rgb565_bytes.len() < w * h * 2 {
        return None;
    }
    let x0 = (w * 680) / 800;
    let x1 = ((w * 780) / 800).min(w);
    let y0 = (h * 140) / 480;
    let y1 = ((h * 340) / 480).min(h);
    let mut sum: u64 = 0;
    let mut cnt: u64 = 0;
    for y in (y0..y1).step_by(4) {
        let row = y * w * 2;
        for x in (x0..x1).step_by(4) {
            let off = row + x * 2;
            let p565 = u16::from_le_bytes([rgb565_bytes[off], rgb565_bytes[off + 1]]);
            let r = u32::from((p565 >> 11) & 0x1f) * 255 / 31;
            let g = u32::from((p565 >> 5) & 0x3f) * 255 / 63;
            let b = u32::from(p565 & 0x1f) * 255 / 31;
            sum += u64::from((r * 77 + g * 150 + b * 29) >> 8);
            cnt += 1;
        }
    }
    (cnt > 0).then(|| (sum / cnt).min(255) as u8)
}

fn rgb565_to_bgra8888_nearest(src_w: u32, src_h: u32, rgb565_bytes: &[u8], dst: &mut [u32]) {
    let sw = src_w as usize;
    let sh = src_h as usize;
    if sw == 0 || sh == 0 || rgb565_bytes.len() < sw * sh * 2 || dst.len() < SCREEN_W * SCREEN_H {
        return;
    }
    for y in 0..SCREEN_H {
        let sy = (y * sh) / SCREEN_H;
        let srow = sy * sw * 2;
        let drow = y * SCREEN_W;
        for x in 0..SCREEN_W {
            let sx = (x * sw) / SCREEN_W;
            let off = srow + sx * 2;
            let p565 = u16::from_le_bytes([rgb565_bytes[off], rgb565_bytes[off + 1]]);
            let r = u32::from((p565 >> 11) & 0x1f) * 255 / 31;
            let g = u32::from((p565 >> 5) & 0x3f) * 255 / 63;
            let b = u32::from(p565 & 0x1f) * 255 / 31;
            dst[drow + x] = 0xff00_0000 | (r << 16) | (g << 8) | b;
        }
    }
}

fn env_flag_enabled(name: &str) -> bool {
    std::env::var_os(name).is_some_and(|v| !v.is_empty() && v != "0")
}

/// Best-effort priority elevation for the 60 Hz compositor thread on Linux (`nice = -5`:
/// strictly above `nice 0 / +10` background tasks like `bluetoothd`/`hostapd`/`drive-diag.sh`,
/// cleanly below real-time audio/VPU/LVDS workers `mzd-vpu -15`, `cprx-alsa-mix -15`,
/// `cprx-screen -10`, `mzd-lvds -21`).
fn elevate_compositor_thread_nice() {
    #[cfg(target_os = "linux")]
    unsafe {
        if libc::setpriority(libc::PRIO_PROCESS, 0, -5) == 0 {
            gl_log!("GREENLIGHT_THREAD_NICE: nice=-5");
        }
    }
}

/// True when `ef` is actively animating ANY screen transition (`CarPlay <-> Native`,
/// `Home <-> Settings / FM / Maps / Standby`, Reverse exit) or Home/Settings scroll.
fn frame_in_transition(ef: &KodoFrameState, prev_set_scroll: (f32, f32, f32)) -> bool {
    let cp_or_rev = (ef.cp_w > 0.001 && ef.cp_w < 0.999)
        || (ef.cp_unblur > 0.001 && ef.cp_unblur < 0.999)
        || ef.cp_enter_from.is_some()
        || ef.reverse_exit_phase != ReverseExitPhase::Idle
        || matches!(
            ef.boot_veil_phase,
            greenlight_kodo::state::BootVeilPhase::ExitingToCarPlay
                | greenlight_kodo::state::BootVeilPhase::ExitingToHome
        );
    let native_screen = ef.cam_vel.abs() > 0.01
        || ef.screen_w.iter().any(|&w| w > 0.005 && w < 0.995)
        || (ef.maps_w > 0.005 && ef.maps_w < 0.995)
        || (ef.standby_w > 0.005 && ef.standby_w < 0.995);
    let home_scroll = ef.screen == Screen::Home
        && ((ef.home_scroll - ef.home_scroll.round()).abs() > 0.005
            || ef.home_scroll_vel.abs() > 0.05);
    let settings_scroll = ef.screen == Screen::Settings
        && ((ef.set_scroll_y - prev_set_scroll.0).abs() > 0.05
            || (ef.cat_x - prev_set_scroll.1).abs() > 0.05
            || (ef.row_screen_y - prev_set_scroll.2).abs() > 0.05);
    cp_or_rev || native_screen || home_scroll || settings_scroll
}

/// Pure eligibility check for Tier-1 demand-driven non-blocking CarPlay presentation.
///
/// Returns `true` strictly when settled on crisp fullscreen DMABUF CarPlay (`direct_crisp_cp`)
/// with zero active transitions, zero overlays (Volume HUD / Confirm / LifecycleOp), zero Reverse
/// hardware or exit animation, and a fully warmed DRM/KMS host. Whenever `true`, `greenlightd`
/// parks with no pending CRTC page flip between incoming `video.sock` `PRESENT` frames so every
/// fresh CarPlay frame submits immediately and lands on `V_{N+1}` instead of `V_{N+2}`!
#[allow(clippy::too_many_arguments)]
fn is_demand_carplay_eligible(
    host_ready: bool,
    rev_hw: bool,
    in_live_carplay: bool,
    video_ipc_connected: bool,
    guest_warmed_emitted: bool,
    in_transition: bool,
    ef: &KodoFrameState,
) -> bool {
    if !host_ready
        || rev_hw
        || !in_live_carplay
        || !video_ipc_connected
        || !guest_warmed_emitted
        || in_transition
    {
        return false;
    }
    let vol_visible = ef.vol_phase != VolHudPhase::Hidden || ef.vol_alpha > 0.015;
    let modal_active = ef.confirm_active.is_some()
        || ef.confirm_visual.is_some()
        || ef.confirm_w > 0.005
        || !matches!(ef.lifecycle_op_visible, LifecycleOpState::Idle);
    ef.screen == Screen::CarPlay
        && ef.awake
        && ef.wake >= 0.999
        && ef.cp_w >= 0.999
        && ef.cp_unblur >= 0.999
        && ef.cp_enter_from.is_none()
        && !ef.boot_veil_visible()
        && ef.reverse_exit_phase == ReverseExitPhase::Idle
        && ef.rev_w <= 0.001
        && !vol_visible
        && !modal_active
}

/// Pure eligibility check for zero-GPU hardware `DP-FG` atomic `NV12` overlay scanout on settled
/// fullscreen CarPlay.
///
/// Requires full demand-driven CarPlay eligibility, a registered `NV12` overlay pool, and zero
/// software night scrim (`night_scrim_alpha <= 0.001`, since `DP-FG` scans raw `NV12` directly).
/// Whenever any overlay (Volume HUD / Confirm / LifecycleOp), Reverse, night scrim, or transition
/// activates, `false` immediately triggers an atomic 0-seam GLES exit commit (`Primary` + `DP-FG=0`).
#[inline]
fn is_direct_overlay_carplay_eligible(
    demand_eligible: bool,
    host_direct_overlay_ready: bool,
    ef: &KodoFrameState,
) -> bool {
    demand_eligible && host_direct_overlay_ready && ef.night_scrim_alpha <= 0.001
}

/// Evaluate whether a completed demand-driven CarPlay flip represents a genuine VSync miss / GPU
/// stall (as opposed to an intentional VFR idle gap between incoming CarPlay frames).
const fn is_demand_flip_missed_vsync(
    render_us: u64,
    gpu_wait_us: u64,
    telem_missed_vsync: bool,
    was_idle_parked: bool,
) -> bool {
    if was_idle_parked {
        render_us > DEMAND_RENDER_MISS_US || gpu_wait_us > DEMAND_IDLE_GPU_WAIT_MISS_US
    } else {
        telem_missed_vsync
    }
}

/// Classify whether a completed GLES frame genuinely missed VSync.
///
/// Covers both demand-driven CarPlay flips AND the very first synchronous swap exiting an
/// intentional demand-CarPlay idle park (`demand_driven == false && was_idle_parked == true`),
/// where `GlDisplay::swap_buffers()` computes `frame_delta_us > 17.5 ms` against the pre-park
/// `last_vsync_us` even on a clean 1.4 ms exit frame.
fn classify_gles_missed_vsync(
    is_drm_kms: bool,
    render_us: u64,
    gpu_wait_us: u64,
    raw_missed_vsync: bool,
    demand_driven: bool,
    was_idle_parked: bool,
) -> bool {
    if !is_drm_kms {
        false
    } else if demand_driven || was_idle_parked {
        is_demand_flip_missed_vsync(render_us, gpu_wait_us, raw_missed_vsync, was_idle_parked)
    } else {
        raw_missed_vsync
    }
}

/// Zero-allocation unified `poll()` across DRM VSync, `video.sock`, `camera.sock`, `hal.sock`,
/// `input.sock` / `gl-input-rt` wake pipe, and `cprxd` `control.sock`.
///
/// Ignores invalid (`< 0`) FDs, retries cleanly on `EINTR`, and sleeps `timeout_ms` only when no
/// valid FDs are active.
fn wait_for_demand_events(fds: &[RawFd], timeout_ms: i32) {
    let mut pfds = [libc::pollfd {
        fd: -1,
        events: libc::POLLIN,
        revents: 0,
    }; 8];
    let mut count = 0usize;
    for &fd in fds {
        if fd >= 0 && count < pfds.len() {
            pfds[count].fd = fd;
            count += 1;
        }
    }
    if count == 0 {
        if timeout_ms > 0 {
            thread::sleep(Duration::from_millis(timeout_ms as u64));
        }
        return;
    }
    let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(0) as u64);
    loop {
        let rem_ms = deadline
            .saturating_duration_since(Instant::now())
            .as_millis()
            .min(timeout_ms.max(0) as u128) as i32;
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), count as libc::nfds_t, rem_ms) };
        if rc >= 0 {
            return;
        }
        let err = std::io::Error::last_os_error();
        if err.raw_os_error() != Some(libc::EINTR) {
            return;
        }
        if Instant::now() >= deadline {
            return;
        }
    }
}

/// Metadata retained while a demand-driven non-blocking DRM page flip is awaiting kernel VSync.
#[derive(Debug, Clone, Copy)]
struct InFlightDemandFlip {
    pending: PendingKodoFlip,
    bound_dmabuf_idx: Option<u32>,
    present_rx_us: Option<u64>,
    submit_done_us: u64,
    direct_overlay: bool,
    was_idle_parked: bool,
    in_transition: bool,
    screen_at_submit: Screen,
    in_live_carplay_at_submit: bool,
    rev_hw_at_submit: bool,
    timeout_logged: bool,
}

/// Encapsulates all demand-driven non-blocking CarPlay flip state inside `run_cmu_supervisor` so
/// reset & exit invariants (preserving `parked_since_last_flip` across the first synchronous exit
/// swap, settling any in-flight DRM flip before DMABUF teardown/yield, and clearing stale present
/// RX timestamps) cannot drift across call sites.
#[derive(Debug)]
struct DemandFlipState {
    in_flight: Option<InFlightDemandFlip>,
    settled_rendered: bool,
    parked_since_last_flip: bool,
    last_rendered_night_scrim_alpha: f32,
    /// Zero-alloc bounded 2-slot FIFO of `video.sock` `PRESENT` RX timestamps (`us`), matching
    /// CarPlay's `DmabufSlotRing::with_max_pending(2)` 1:1 so 2-frame decode bursts keep accurate
    /// per-frame `cp_present_to_flip_us` / `cp_present_to_vsync_ms` telemetry across both VSyncs.
    pending_present_rx_us: [u64; mzd_dmabuf_egl::MAX_PENDING_DMABUFS],
    pending_present_rx_len: usize,
}

impl DemandFlipState {
    fn new(initial_night_scrim_alpha: f32) -> Self {
        Self {
            in_flight: None,
            settled_rendered: false,
            parked_since_last_flip: false,
            last_rendered_night_scrim_alpha: initial_night_scrim_alpha,
            pending_present_rx_us: [0; mzd_dmabuf_egl::MAX_PENDING_DMABUFS],
            pending_present_rx_len: 0,
        }
    }

    #[inline]
    fn is_in_flight(&self) -> bool {
        self.in_flight.is_some()
    }

    #[inline]
    fn is_settled_rendered(&self) -> bool {
        self.settled_rendered
    }

    #[inline]
    fn scrim_dirty(&self, night_scrim_alpha: f32) -> bool {
        (night_scrim_alpha - self.last_rendered_night_scrim_alpha).abs() > 0.001
    }

    #[inline]
    fn note_present_rx(&mut self, rx_us: u64) {
        let cap = self.pending_present_rx_us.len();
        if self.pending_present_rx_len < cap {
            self.pending_present_rx_us[self.pending_present_rx_len] = rx_us;
            self.pending_present_rx_len += 1;
        } else {
            // Overflow (3rd arrival before oldest consumed): drop oldest timestamp to match
            // `DmabufSlotRing::with_max_pending(2)` dropping `pending[0]`!
            for i in 0..cap - 1 {
                self.pending_present_rx_us[i] = self.pending_present_rx_us[i + 1];
            }
            self.pending_present_rx_us[cap - 1] = rx_us;
        }
    }

    #[inline]
    fn take_present_rx(&mut self) -> Option<u64> {
        if self.pending_present_rx_len == 0 {
            return None;
        }
        let rx = self.pending_present_rx_us[0];
        let last = self.pending_present_rx_len - 1;
        for i in 0..last {
            self.pending_present_rx_us[i] = self.pending_present_rx_us[i + 1];
        }
        self.pending_present_rx_us[last] = 0;
        self.pending_present_rx_len = last;
        Some(rx)
    }

    #[inline]
    fn clear_pending_present_rx(&mut self) {
        self.pending_present_rx_us = [0; mzd_dmabuf_egl::MAX_PENDING_DMABUFS];
        self.pending_present_rx_len = 0;
    }

    #[inline]
    fn mark_parked_idle(&mut self) {
        self.parked_since_last_flip = true;
    }

    #[inline]
    fn on_in_flight_completed(&mut self) {
        // A real DRM flip just completed on VSync, refreshing `GlDisplay::last_vsync_us`.
        self.parked_since_last_flip = false;
    }

    #[inline]
    fn on_demand_flip_completed(&mut self, rendered_scrim: f32) -> bool {
        let was_idle_parked = self.parked_since_last_flip;
        self.last_rendered_night_scrim_alpha = rendered_scrim;
        self.settled_rendered = true;
        self.parked_since_last_flip = false;
        was_idle_parked
    }

    #[inline]
    fn on_demand_flip_pending(
        &mut self,
        rendered_scrim: f32,
        build: impl FnOnce(bool) -> InFlightDemandFlip,
    ) {
        let was_idle_parked = self.parked_since_last_flip;
        self.last_rendered_night_scrim_alpha = rendered_scrim;
        self.settled_rendered = true;
        self.parked_since_last_flip = false;
        self.in_flight = Some(build(was_idle_parked));
    }

    /// Record completion of a synchronous `render_and_swap_with_camera()` call.
    ///
    /// Returns `was_idle_parked` (`true` on the first synchronous exit frame after an intentional
    /// demand-CarPlay idle park) so `record_completed_gles()` does not treat `GlDisplay`'s stale
    /// pre-park `last_vsync_us` delta as a missed VSync, then clears `parked_since_last_flip`.
    #[inline]
    fn on_sync_swap_completed(&mut self, rendered_scrim: f32) -> bool {
        let was_idle_parked = self.parked_since_last_flip;
        self.settled_rendered = false;
        self.parked_since_last_flip = false;
        self.last_rendered_night_scrim_alpha = rendered_scrim;
        was_idle_parked
    }

    /// Leaving demand mode without having completed a synchronous swap yet (e.g. swap failed or
    /// switching out after settling): clears `settled_rendered` while preserving
    /// `parked_since_last_flip` if no DRM flip actually ran to refresh `last_vsync_us`.
    #[inline]
    fn on_leave_demand_mode(&mut self) {
        self.settled_rendered = false;
    }

    /// Reset demand-flip tracking after a video stream reset (`Registered`, `Stopped`, or local
    /// CarPlay video teardown). Clears `settled_rendered` and any queued `pending_present_rx_us`,
    /// preserving `parked_since_last_flip` whenever no flip settled so the first post-teardown
    /// synchronous swap still knows `GlDisplay::last_vsync_us` predates the idle park.
    #[inline]
    fn on_video_reset(&mut self) {
        self.settled_rendered = false;
        self.pending_present_rx_us = [0; mzd_dmabuf_egl::MAX_PENDING_DMABUFS];
        self.pending_present_rx_len = 0;
    }

    /// DRM master yielded to `mzdd` / `mzd-vm`; reset settled/parked tracking.
    #[inline]
    fn on_drm_yield(&mut self) {
        self.settled_rendered = false;
        self.parked_since_last_flip = false;
    }
}

struct CompletedGlesFrameMeta {
    flip_t0: Instant,
    frame_us: u64,
    screen_now: Screen,
    in_live_carplay: bool,
    rev_hw: bool,
    in_transition: bool,
    bound_dmabuf_idx: Option<u32>,
    proj_frame_updated: bool,
    demand_driven: bool,
    direct_overlay: bool,
    was_idle_parked: bool,
    present_rx_us: Option<u64>,
    submit_done_us: Option<u64>,
}

/// Shared per-frame telemetry, boot-waterfall, and DMABUF presentation state owned by
/// `run_cmu_supervisor` across synchronous 60 Hz swaps and non-blocking demand-driven CarPlay flips.
struct FrameTelemetryState<'a> {
    profile_stutters: bool,
    fps_tracker: UiFpsLogTracker,
    cp_vid_tracker: CarPlayVideoFpsTracker,
    dmabuf_frames_presented: u64,
    last_overlay_flip: Instant,
    guest_warmed_emitted: bool,
    waterfall: &'a BootWaterfall,
    backend_tag: &'a str,
    boot_t: Instant,
    ui_rec: &'a FlightEmitter,
}

impl<'a> FrameTelemetryState<'a> {
    fn record_completed_gles(
        &mut self,
        host: &KodoGlesHost,
        metrics: KodoSwapMetrics,
        meta: CompletedGlesFrameMeta,
        run_dir: &std::path::Path,
    ) {
        let telem = metrics.telem;
        let actual_missed_vsync = classify_gles_missed_vsync(
            host.is_drm_kms(),
            metrics.render_us,
            telem.gpu_wait_us,
            telem.missed_vsync,
            meta.demand_driven,
            meta.was_idle_parked,
        );
        if self.profile_stutters
            && meta.frame_us > 20_000
            && (!(meta.demand_driven || meta.was_idle_parked) || actual_missed_vsync)
        {
            gl_log!(
                "STUTTER_FRAME: view={:?} frame_us={} render_us={} swap_us={} draws={} rib_v={} txt_v={} mist={} comp={} kawase={} vbo_grow={} demand={}",
                meta.screen_now,
                meta.frame_us,
                metrics.render_us,
                metrics.swap_us,
                metrics.stats.draw_calls,
                metrics.stats.ribbon_verts,
                metrics.stats.text_verts,
                u8::from(metrics.stats.mist_ran),
                u8::from(metrics.stats.backdrop_composited),
                metrics.stats.kawase_passes,
                metrics.stats.vbo_grow_count,
                u8::from(meta.demand_driven),
            );
        }
        self.fps_tracker.record_frame_with_mode(
            metrics.render_us,
            telem.gpu_wait_us,
            meta.frame_us,
            metrics.kawase_ran,
            actual_missed_vsync,
            meta.in_transition,
            meta.demand_driven,
        );
        if !self.guest_warmed_emitted && host.is_post_warm_ready() {
            self.guest_warmed_emitted = true;
            emit_guest_warmed_once(
                self.waterfall,
                run_dir,
                self.backend_tag,
                self.boot_t.elapsed().as_millis(),
            );
        }
        if let Some(buf_idx) = meta.bound_dmabuf_idx {
            self.dmabuf_frames_presented += 1;
            if meta.in_live_carplay {
                let now_us = mono_now_us();
                if meta.demand_driven {
                    let rx_to_flip_us = meta
                        .present_rx_us
                        .zip(meta.submit_done_us)
                        .map(|(rx, sub)| sub.saturating_sub(rx));
                    let rx_to_vsync_us = meta.present_rx_us.map(|rx| now_us.saturating_sub(rx));
                    self.cp_vid_tracker.record_demand_present(
                        now_us,
                        rx_to_flip_us,
                        rx_to_vsync_us,
                        meta.direct_overlay,
                    );
                } else {
                    self.cp_vid_tracker.record_present(now_us);
                }
            }
            if !meta.rev_hw {
                self.waterfall
                    .emit_stage(BootStage::FirstIdrOnGlass, Some("dmabuf"));
            }
            let gap_us = meta
                .flip_t0
                .duration_since(self.last_overlay_flip)
                .as_micros() as u32;
            self.last_overlay_flip = Instant::now();
            self.ui_rec.emit(FlightEvent::DrmFlip {
                seq: self.dmabuf_frames_presented as u32,
                plane: u32::from(meta.direct_overlay),
                fb: buf_idx,
                flip_us: telem.gpu_wait_us as u32,
                gap_us,
                view: screen_label(meta.screen_now).into(),
                live: meta.in_live_carplay,
                dmabuf: true,
            });
        } else if meta.proj_frame_updated && !meta.rev_hw && meta.in_live_carplay {
            self.cp_vid_tracker.record_present(mono_now_us());
            self.waterfall
                .emit_stage(BootStage::FirstIdrOnGlass, Some("shm"));
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn poll_in_flight(
        &mut self,
        demand: &mut DemandFlipState,
        backend: &mut Option<DisplayBackend>,
        engine: &KodoEngine,
        rev_hw: bool,
        video_ipc: Option<&PacedDmabufClient>,
        camera_ipc: Option<&PacedDmabufClient>,
        run_dir: &std::path::Path,
    ) -> bool {
        let Some(mut inflight) = demand.in_flight.take() else {
            return false;
        };
        let Some(DisplayBackend::KodoGles(ref mut host)) = *backend else {
            return false;
        };
        match host.poll_pending_flip(inflight.pending, engine, rev_hw, video_ipc, camera_ipc) {
            Ok(Some(metrics)) => {
                demand.on_in_flight_completed();
                self.record_completed_gles(
                    host,
                    metrics,
                    inflight.into_completed_meta(metrics),
                    run_dir,
                );
                true
            }
            Ok(None) => {
                if !host.is_flip_pending() {
                    return false;
                }
                if inflight.pending.submit_t0.elapsed() >= DEMAND_FLIP_WATCHDOG_TIMEOUT {
                    match host.wait_pending_flip(
                        inflight.pending,
                        Duration::from_millis(5),
                        engine,
                        rev_hw,
                        video_ipc,
                        camera_ipc,
                    ) {
                        Ok(Some(metrics)) => {
                            demand.on_in_flight_completed();
                            self.record_completed_gles(
                                host,
                                metrics,
                                inflight.into_completed_meta(metrics),
                                run_dir,
                            );
                            return true;
                        }
                        Ok(None) => {
                            if !inflight.timeout_logged {
                                inflight.timeout_logged = true;
                                gl_warn!(
                                    "GREENLIGHT_KODO_DEMAND_FLIP_TIMEOUT: elapsed_ms={}",
                                    inflight.pending.submit_t0.elapsed().as_millis()
                                );
                            }
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                            if !host.is_flip_pending() {
                                return false;
                            }
                        }
                    }
                }
                demand.in_flight = Some(inflight);
                false
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                if host.is_flip_pending() {
                    demand.in_flight = Some(inflight);
                }
                false
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn settle_in_flight_blocking(
        &mut self,
        demand: &mut DemandFlipState,
        backend: &mut Option<DisplayBackend>,
        engine: &KodoEngine,
        rev_hw: bool,
        video_ipc: Option<&PacedDmabufClient>,
        camera_ipc: Option<&PacedDmabufClient>,
        run_dir: &std::path::Path,
    ) {
        let Some(inflight) = demand.in_flight.take() else {
            return;
        };
        let Some(DisplayBackend::KodoGles(ref mut host)) = *backend else {
            return;
        };
        match host.wait_pending_flip(
            inflight.pending,
            DEMAND_FLIP_WATCHDOG_TIMEOUT,
            engine,
            rev_hw,
            video_ipc,
            camera_ipc,
        ) {
            Ok(Some(metrics)) => {
                demand.on_in_flight_completed();
                self.record_completed_gles(
                    host,
                    metrics,
                    inflight.into_completed_meta(metrics),
                    run_dir,
                );
            }
            Ok(None) => {
                if host.is_flip_pending() {
                    gl_warn!(
                        "GREENLIGHT_KODO_DEMAND_FLIP_SETTLE_TIMEOUT: elapsed_ms={}",
                        inflight.pending.submit_t0.elapsed().as_millis()
                    );
                    demand.in_flight = Some(inflight);
                }
            }
            Err(e) => {
                gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                if host.is_flip_pending() {
                    demand.in_flight = Some(inflight);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn settle_for_video_reset(
        &mut self,
        demand: &mut DemandFlipState,
        backend: &mut Option<DisplayBackend>,
        engine: &KodoEngine,
        rev_hw: bool,
        video_ipc: Option<&PacedDmabufClient>,
        camera_ipc: Option<&PacedDmabufClient>,
        run_dir: &std::path::Path,
    ) {
        self.settle_in_flight_blocking(
            demand, backend, engine, rev_hw, video_ipc, camera_ipc, run_dir,
        );
        demand.on_video_reset();
    }

    #[allow(clippy::too_many_arguments)]
    fn settle_for_drm_yield(
        &mut self,
        demand: &mut DemandFlipState,
        backend: &mut Option<DisplayBackend>,
        engine: &KodoEngine,
        rev_hw: bool,
        video_ipc: Option<&PacedDmabufClient>,
        camera_ipc: Option<&PacedDmabufClient>,
        run_dir: &std::path::Path,
    ) {
        self.settle_in_flight_blocking(
            demand, backend, engine, rev_hw, video_ipc, camera_ipc, run_dir,
        );
        demand.on_drm_yield();
    }
}

impl InFlightDemandFlip {
    fn into_completed_meta(self, metrics: KodoSwapMetrics) -> CompletedGlesFrameMeta {
        CompletedGlesFrameMeta {
            flip_t0: self.pending.submit_t0,
            frame_us: metrics.render_us.saturating_add(metrics.swap_us),
            screen_now: self.screen_at_submit,
            in_live_carplay: self.in_live_carplay_at_submit,
            rev_hw: self.rev_hw_at_submit,
            in_transition: self.in_transition,
            bound_dmabuf_idx: self.bound_dmabuf_idx,
            proj_frame_updated: false,
            demand_driven: true,
            direct_overlay: self.direct_overlay,
            was_idle_parked: self.was_idle_parked,
            present_rx_us: self.present_rx_us,
            submit_done_us: Some(self.submit_done_us),
        }
    }
}

/// Entrypoint for `greenlightd --cmu`: pure Layer-2 60 FPS Guest loop over `/run/mzd/*`
/// (runs identically on Mazda Connect Gen-1 hardware and inside `mzd-vm` on macOS/Linux).
pub fn run_cmu_supervisor(exit_on_shutdown: bool) {
    install_term_signals();
    elevate_compositor_thread_nice();
    let profile_stutters = env_flag_enabled("GREENLIGHT_PROFILE_STUTTERS");
    let boot_t = Instant::now();
    let ui_rec = FlightEmitter::new("daemon");
    let waterfall = BootWaterfall::new(FlightEmitter::new("daemon"));
    waterfall.emit_stage(BootStage::GreenlightdReady, Some("exec_mzd_guest"));

    // 1. Connect to Layer-1 `mzdd` (`/run/mzd/{state.shm,input.sock,hal.sock}`, <20 ms ready).
    let mut mzd = MzdGuestClient::new_default();
    if !mzd.connect_with_wait(Duration::from_millis(1_500)) {
        gl_warn!(
            "MZD_INITIAL_CONNECT_TIMEOUT: run_dir={} — continuing with 150 ms reconnect",
            mzd.run_dir().display()
        );
    }

    // If `mzdd` currently holds FMVSS 111 DRM Reverse Failover, atomically claim DRM master
    // strictly BEFORE opening KMS (`DRM_IOCTL_DROP_MASTER` completes before `Ack::Ok`).
    if mzd.claim_drm_master_if_failover(Duration::from_millis(250)) {
        gl_log!("MZD_DRM_FAILOVER_CLAIMED_BY_GUEST");
    }

    let init_snap = mzd.read_state();
    let init_rev = init_snap.is_reverse();

    // 2. Load crash-safe Guest settings under `$MZD_GUEST_DIR` (< 1 ms).
    let mut storage = GuestStorage::open_from_env();
    gl_log!(
        "GREENLIGHT_GUEST_INIT: run_dir={} storage_dir={} mzd_connected={}",
        mzd.run_dir().display(),
        storage.dir().display(),
        mzd.is_connected()
    );
    let mut engine = KodoEngine::new_live();
    // Defer 67 ms OEM icon disk/fallback load off the critical boot-to-paint path (spawned on
    // `gl-oem-icons` right after Frame 1 swaps + backlight reveals!).
    let mut subsys = GuestSubsystems::new_with_lazy_take(
        button_router_config_from_env(),
        None,
        lazy_take_screen_config_from_env(),
    );
    hydrate_kodo_and_subsys_from_settings(storage.settings(), &mut engine, &mut subsys);
    let mut vehicle_state = KodoVehicleState::default();
    let mut last_max_vol: u8 = init_snap.max_volume.max(1);
    let mut last_latched_mzd_stream: Option<MzdAudioStream> = None;
    if init_snap.seq != 0 {
        let mzd_stream =
            MzdAudioStream::try_from(init_snap.active_stream).unwrap_or(MzdAudioStream::Media);
        last_latched_mzd_stream = Some(mzd_stream);
        let kodo_stream = mzd_stream_to_kodo(mzd_stream);
        engine.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: kodo_stream,
                latched_stream: kodo_stream,
                level: mzd_vol_to_kodo(init_snap.volume, last_max_vol),
                music_muted: (init_snap.flags & MzdFlags::MUTED) != 0,
                show_overlay: false,
                is_user_mute: false,
            },
            0.0,
        );
    }
    let init_cam_locked = init_snap.camera_sig_state == 2;
    let init_cam_warming = !init_cam_locked;
    let mut power_sync = DisplayPowerSync::from_initial_snapshot(&init_snap);
    subsys.set_audio_output_ready(power_sync.is_power_awake());
    let paint_home_frame1 = prepare_cold_boot_engine(
        &mut engine,
        init_rev,
        init_cam_locked,
        init_cam_warming,
        power_sync.initial_should_sleep(),
    );
    // Wave 25: Keep `subsys` & `ModeArbitrator` strictly level-synchronized with `init_rev` from
    // Tick 0 (kills the `boot-004`/`boot-005` 17-18 s cold-boot Reverse latch & backgrounded CarPlay!).
    subsys.sync_reverse_state(init_rev, mono_now_ms(), &mut engine, 0.0);
    if init_snap.scrim_alpha != 0 {
        engine.handle_input(
            KodoInput::SetNightScrim(f32::from(init_snap.scrim_alpha) / 255.0),
            0.0,
        );
    }
    let mut last_live_usb_try = init_snap.is_live_usb();
    if last_live_usb_try {
        engine.set_live_usb_try(true);
    }
    if init_snap.seq != 0 && init_snap.speed_kph_x10 != 0 {
        engine.handle_input(KodoInput::VehicleSpeedChanged(init_snap.speed_kph_x10), 0.0);
    }
    let mut last_battery_mv: Option<u16> = if init_snap.seq != 0 {
        init_snap.battery_mv_opt()
    } else {
        None
    };
    if last_battery_mv.is_some() {
        engine.handle_input(KodoInput::BatteryVoltageUpdated(last_battery_mv), 0.0);
    }

    // 3. Open Vivante GC2000 GLES2 (`$MZD_DRM_DEVICE`) or CPU DRM fallback and paint real Frame 1.
    //    - `init_rev == true`: warms ONLY the single-pass Reverse shader (< 20 ms FMVSS 111!).
    //    - Normal Home boot (`!init_rev && !initial_should_sleep`): swaps clean black Frame 0,
    //      compiles ONLY `ribbon` + `RGBA8 tex_msdf` + `msdf` (2 shaders!), and swaps real Home
    //      Frame 1 BEFORE `kodo_first_frame`, `CmdGuestReady`, and `backlight_revealed`!
    //    - All non-critical subsystems (OEM icons, Maps, USB audio/scan, `cprxd`, `video.sock`)
    //      initialize strictly AFTER Frame 1 swaps + backlight reveals!
    let hw_status = Arc::new(Mutex::new(HardwareStatus::default()));
    let mut backend: Option<DisplayBackend> = Some(DisplayBackend::open(
        &mut engine,
        init_rev,
        paint_home_frame1,
    ));
    let backend_is_gles = backend.as_ref().is_some_and(DisplayBackend::is_kodo_gles);
    let backend_tag = if backend_is_gles {
        "kodo_gles2"
    } else {
        "cpu_drm"
    };
    let exec_ms = boot_t.elapsed().as_millis();
    let frame_detail = format!("backend={backend_tag},exec_ms={exec_ms}");
    waterfall.emit_stage(BootStage::DrmReady, Some(&frame_detail));
    waterfall.emit_custom("kodo_first_frame", Some(&frame_detail));

    // When cold-booting directly into Reverse, attach read-only camera channels before signaling
    // `CmdGuestReady` so Frame 1 of the loop has live camera ready immediately.
    let camera_shm_path = resolve_camera_shm_path();
    let mut camera_ipc = if init_rev && backend_is_gles {
        Some(PacedDmabufClient::new(resolve_camera_sock_path()))
    } else {
        None
    };
    let mut cam_reader = if init_rev {
        projection_shm::linux::ProjectionShmReader::open_readonly(&camera_shm_path).ok()
    } else {
        None
    };

    // Wave 22C: Arm hardware 100 Hz LVDS PWM backlight choreography strictly BEFORE
    // `CmdGuestReady` lifts the backlight so physical LEDs start smoothly from 0 (28% Day /
    // 65% Night over 380 ms on Boot Veil; 100% over 280 ms on 0-phone Home; 100% instant on Reverse).
    let mut hal_ack_tracker = PendingHalAckTracker::default();
    let fm_opt_in = std::env::var("GREENLIGHT_NATIVE_FM").as_deref() == Ok("1");
    let mut native_fm = fm::NativeFm::default();
    let stealth_prewake_boot = power_sync.initial_should_sleep() && !init_rev;
    let mut backlight_scale = BacklightScaleSync::new();
    if let Some(cmd) = backlight_scale.initial_cold_boot_cmd(
        engine.is_boot_veil_active(),
        init_rev,
        stealth_prewake_boot,
        init_snap.is_night_mode(),
    ) {
        let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, cmd);
    }

    // Signal Layer 1 (`CmdGuestReady { caps }`) immediately once real Frame 1 is on glass!
    // Declare `GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI` (explicit zero-interference opt-out
    // from `mzdd` Reverse DRM takeover AND hosted `mzd-boot usb-prompt` overlays) whenever we own
    // a live display surface (`DrmKms` on Mazda Linux OR `SimShm` under `mzd-vm`); truly headless
    // runs without a display surface send `caps = 0` so safe-by-default failover stays active.
    let init_caps = backend.as_ref().map_or(0, DisplayBackend::guest_ready_caps);
    if !signal_guest_ready_tracked(&mut mzd, &mut hal_ack_tracker, init_caps) {
        gl_warn!("MZD_GUEST_READY_INIT_SEND_ERR: caps=0x{init_caps:x}");
    }
    let reveal_bl = mzd
        .read_state()
        .backlight_pct
        .max(storage.settings().day_brightness_pct);
    let mut acc_on_reveal_emitted = !stealth_prewake_boot;
    if stealth_prewake_boot {
        waterfall.emit_custom("stealth_prewake_ready", Some(&frame_detail));
    } else {
        waterfall.emit_custom(
            "backlight_revealed",
            Some(&format!("brightness_pct={reveal_bl}")),
        );
        let reveal_mode = classify_boot_reveal_mode(engine.frame(), init_rev);
        gl_log!(
            "GREENLIGHT_BOOT_REVEAL: mode={} paired={} cp_live={} dmabuf=false",
            reveal_mode.as_str(),
            engine.paired_devices().len(),
            engine.frame().carplay_live,
        );
    }
    if engine.is_cold_boot_reveal_armed() && !power_sync.initial_should_sleep() {
        engine.begin_cold_boot_reveal();
    }

    // 4. Defer non-critical background startup (`gl-oem-icons`, `MapRuntime`, `UsbAudioPlayer`,
    //    `gl-usb-scan`, `gl-storage`, `video.sock`, `camera.sock`, `cprxd`, UDP `glctl`,
    //    `push_display_prefs`) strictly until AFTER the 520 ms 4-stage First Breath reveal settles
    //    (`wake >= 0.995` or `>= 650 ms` / Reverse / sleep) so the full reveal owns the
    //    compositor thread with `< 0.5 ms` overhead and zero competing spawns!
    let reveal_started_at = Instant::now();
    let mut deferred_boot_started = false;
    let mut async_storage: Option<AsyncGuestStorageFlusher> = None;
    let mut oem_icons_rx: Option<mpsc::Receiver<Option<greenlight_carplay::OemIconSet>>> = None;
    let mut video_ipc: Option<PacedDmabufClient> = None;
    let mut proj_reader: Option<projection_shm::linux::ProjectionShmReader> = None;
    let mut last_cam_shm_retry: Option<Instant> = None;
    let mut continuity_bridge: Option<ContinuityIpcBridge> = None;
    let hid_sender = Arc::new(CarPlayHidSender::open());
    let mut carplay_hid = CarPlayHidState::default();
    let mut multitouch = MultiTouchRouter::new();
    let mut touch_clock = TouchTimestampClock::new();
    let mut input_bridge: Option<RealtimeInputBridge> = None;
    let mut map_rt: Option<MapRuntime> = None;
    let mut audio_player: Option<UsbAudioPlayer> = None;
    let udp_events: Arc<Mutex<VecDeque<UiEvent>>> = Arc::new(Mutex::new(VecDeque::new()));

    gl_log!("=== GREENLIGHT_CMU_SUPERVISOR_RUNNING ===");

    // 5. Zero-allocation steady-state 60 Hz Guest render & event loop.
    //    `proj_buf` and `cam_buf` stay 0-byte until a legacy BGRA SHM fallback actually copies.
    let mut telemetry = FrameTelemetryState {
        profile_stutters,
        fps_tracker: UiFpsLogTracker::new(mono_now_ms()),
        cp_vid_tracker: CarPlayVideoFpsTracker::new(mono_now_us()),
        dmabuf_frames_presented: 0,
        last_overlay_flip: Instant::now(),
        guest_warmed_emitted: false,
        waterfall: &waterfall,
        backend_tag,
        boot_t,
        ui_rec: &ui_rec,
    };
    let mut last_frame = Instant::now();
    let mut proj_buf: Vec<u32> = Vec::new();
    let mut cam_buf: Vec<u32> = Vec::new();
    let mut input_batch: Vec<MzdInputEvent> = Vec::with_capacity(64);
    let mut hal_batch: Vec<HalFrame> = Vec::with_capacity(32);
    let mut cont_batch: Vec<ContinuityEvent> = Vec::with_capacity(16);
    let mut udp_batch: Vec<UiEvent> = Vec::with_capacity(16);
    let mut kodo_actions: Vec<KodoAction> = Vec::with_capacity(16);
    let mut prev_set_scroll_sample = (0.0f32, 0.0f32, 0.0f32);
    let mut bt_devices: Vec<BluetoothDevice> =
        cached_paired_devices_to_bt(&storage.settings().cached_paired_devices);
    let mut boot_bt_cache =
        BootBtCacheState::new(!storage.settings().cached_paired_devices.is_empty());
    let mut bt_pairing = BtPairingSync::default();
    let mut pending_ssp_addr: Option<String> = None;
    let mut active_connect_bt_mac: Option<String> = None;
    let mut last_active_carplay_bt_mac: Option<String> = None;
    let mut drm_yield = DrmYieldTracker::default();

    let mut rev_hw = init_rev;
    let mut rev_override = false;
    let mut last_night = init_snap.is_night_mode();
    let mut last_scrim: u8 = init_snap.scrim_alpha;
    let mut last_steer_x10: i16 = init_snap.steering_deg_x10;
    let mut last_speed_kph_x10: u16 = init_snap.speed_kph_x10;
    let mut last_vehicle_gear = VehicleGear::Unknown;
    let mut last_parking_brake = false;
    let mut last_ignition = IgnitionState::Run;
    let mut ignition_observed = false;
    let mut pending_usb_update_cmd_id: Option<u32> = None;
    let mut pending_boot_menu_cmd_id: Option<u32> = None;
    let mut pending_reboot_stock_cmd_id: Option<u32> = None;
    let mut pending_maint_cmds: HashMap<u32, (MaintenanceAction, bool)> = HashMap::new();
    let mut last_synced_maint_plan: Option<MaintenanceClusterSyncPlan> = None;
    let mut last_utc_day: Option<u32> = None;
    let mut drive_recorded_this_boot = false;
    let mut last_hud_hold = false;
    let mut native_touch_down = false;
    let mut last_proj_seq: u32 = 0;
    let mut carplay_video_frame_gen: u64 = 0;
    let mut shm_has_frame = false;
    let mut last_cam_seq: u32 = 0;
    let mut cam_has_frame = false;
    let mut last_cam_ipc_sig: Option<u8> = None;
    let mut last_cam_signal: Option<(bool, bool)> =
        init_rev.then_some((init_cam_locked, init_cam_warming));
    let mut last_carplay_live = false;
    let mut last_cp_video_ready = false;
    let mut last_carplay_edge_luma: Option<u8> = None;
    let mut last_reverse_edge_luma: Option<u8> = None;
    let mut last_pushed_edge_luma: Option<u8> = None;
    let mut pushed_edge_luma_init = false;
    let mut last_presented_screen: Option<Screen> = None;
    let mut last_usb_lib_gen: u64 = 0;
    let mut last_usb_gen: u64 = 0;
    let mut last_usb_rms_bits: Option<u32> = None;
    let mut last_1hz_sec: u64 = 0;
    let mut demand_flip = DemandFlipState::new(engine.frame().night_scrim_alpha);
    let mut vehicle_echo_guard = VehicleStateEchoGuard::default();
    let mut clock_sync = ClockSyncController::for_runtime(mzd.run_dir());
    let mut was_mzd_connected = mzd.is_connected();
    let mut last_warnings_log_sig: (u64, bool) = (0, false);

    while !STOP_REQUESTED.load(Ordering::SeqCst) {
        let now = Instant::now();
        let dt = now
            .duration_since(last_frame)
            .as_secs_f32()
            .clamp(0.001, 0.05);
        last_frame = now;
        let now_ms = mono_now_ms();
        let elapsed_s = boot_t.elapsed().as_secs_f64();

        // 5a-pre. Complete any in-flight non-blocking demand-driven CarPlay VSync flip immediately
        //         before draining/binding fresh DMABUFs so superseded CMA slots return to `mzd-vpu`
        //         within `< 0.1 ms` of VSync and fresh frames can bind right away!
        if demand_flip.is_in_flight() {
            telemetry.poll_in_flight(
                &mut demand_flip,
                &mut backend,
                &engine,
                rev_hw,
                video_ipc.as_ref(),
                camera_ipc.as_ref(),
                mzd.run_dir(),
            );
        }

        // 5a-0. One-shot post-reveal subsystem startup: runs strictly AFTER First Breath reveal
        //       settles (`wake >= 0.995` or `>= 450 ms` / Reverse / sleep) so Frame 1 -> Frame 18
        //       run with zero competing thread/socket spawns inside `greenlightd`.
        if !deferred_boot_started
            && should_start_deferred_boot_subsystems_for_frame(
                engine.frame(),
                rev_hw,
                reveal_started_at.elapsed(),
            )
        {
            deferred_boot_started = true;
            push_display_prefs_to_mzdd(storage.settings(), &mut mzd, &mut hal_ack_tracker);

            let (oem_tx, oem_rx) = mpsc::sync_channel(1);
            let oem_run_dir = mzd.run_dir().to_path_buf();
            oem_icons_rx =
                match thread::Builder::new()
                    .name("gl-oem-icons".into())
                    .spawn(move || {
                        #[cfg(target_os = "linux")]
                        unsafe {
                            let _ = libc::setpriority(libc::PRIO_PROCESS, 0, 5);
                        }
                        let _ = oem_tx.send(try_load_oem_icons_in(&oem_run_dir));
                    }) {
                    Ok(_) => Some(oem_rx),
                    Err(e) => {
                        gl_warn!("CARPLAY_OEM_ICONS_THREAD_ERR: {e} (loading inline)");
                        subsys.set_oem_icons(try_load_oem_icons_in(mzd.run_dir()));
                        None
                    }
                };
            async_storage = Some(AsyncGuestStorageFlusher::spawn());

            video_ipc = Some(PacedDmabufClient::new(resolve_video_sock_path()));
            if camera_ipc.is_none() && backend_is_gles {
                camera_ipc = Some(PacedDmabufClient::new(resolve_camera_sock_path()));
            }
            proj_reader = std::env::var_os("MZD_PROJECTION_SHM")
                .filter(|v| !v.is_empty())
                .and_then(|p| {
                    projection_shm::linux::ProjectionShmReader::open_readonly(p.as_ref()).ok()
                });
            if cam_reader.is_none() {
                cam_reader =
                    projection_shm::linux::ProjectionShmReader::open_readonly(&camera_shm_path)
                        .ok();
            }

            let cb = ContinuityIpcBridge::connect_default();
            if cb.is_connected() {
                subsys.on_continuity_connected();
            }
            continuity_bridge = Some(cb);

            let mut rt = MapRuntime::spawn_native();
            rt.set_reverse_engaged(rev_hw);
            map_rt = Some(rt);
            audio_player = Some(UsbAudioPlayer::new());
            input::spawn_control_udp_thread(Arc::clone(&udp_events));

            // Hand `/run/mzd/input.sock` to the real-time `gl-input-rt` thread so 100 Hz CarPlay
            // touch flings & 2-finger pinch gestures forward in `< 1 ms` off VSync!
            let taken_input = mzd.take_input_client();
            match RealtimeInputBridge::spawn(
                mzd.run_dir().to_path_buf(),
                taken_input,
                Arc::clone(&hid_sender),
                false,
            ) {
                Ok(bridge) => {
                    input_bridge = Some(bridge);
                }
                Err((e, returned_input)) => {
                    gl_warn!(
                        "GREENLIGHT_RT_INPUT_SPAWN_ERR: {e} (falling back to 60Hz input drain)"
                    );
                    mzd.restore_input_client(returned_input);
                }
            }

            // Background removable-USB audio scanner (strictly off the 60 Hz compositor thread,
            // fail-closed against internal CMU flash `/dev/mmcblk*` / `/dev/mtd*`).
            #[cfg(target_os = "linux")]
            if let Err(e) = thread::Builder::new().name("gl-usb-scan".into()).spawn(|| {
                unsafe {
                    let _ = libc::setpriority(libc::PRIO_PROCESS, 0, 5);
                }
                loop {
                    let _ = media::refresh_usb_music_cache();
                    thread::sleep(Duration::from_secs(2));
                }
            }) {
                gl_warn!("GREENLIGHT_USB_SCAN_THREAD_ERR: {e}");
            }

            gl_log!(
                "GREENLIGHT_POST_REVEAL_SUBSYSTEMS_READY: wake={:.3} rev_hw={rev_hw} elapsed_ms={}",
                engine.frame().wake,
                reveal_started_at.elapsed().as_millis()
            );
        }

        // 5a. 150 ms-paced auto-reconnect for `mzdd` & L1-bound DMABUF producers.
        mzd.maybe_reconnect();
        mzd.tick_heartbeat();
        if let Some(ref mut vipc) = video_ipc {
            vipc.maybe_reconnect();
        }
        if let Some(ref mut cipc) = camera_ipc {
            cipc.maybe_reconnect();
        }

        // 5b. `< 50 ns` zero-syscall `state.shm` seqlock read (authoritative FMVSS 111 Reverse!).
        let snap: StateSnapshot = mzd.read_state();
        if snap.max_volume > 0 {
            last_max_vol = snap.max_volume;
        }
        // If we previously yielded DRM Master on `EvtYieldDrmMaster`, wait for `DrmYielded` Ack
        // and Layer-1 failover completion, then explicitly send `CmdClaimDrmMaster` BEFORE
        // reclaiming master (clears `guest_drm_yielded` in `mzdd` and arms the post-claim grace).
        if drm_yield.poll_ready_to_reclaim(&snap, now)
            && (mzd.claim_drm_master(Duration::from_millis(250))
                || !mzd.read_state().is_drm_failover())
        {
            let post_snap = mzd.read_state();
            let rev_after = post_snap.is_reverse() || rev_override;
            if rev_after {
                let locked_now = post_snap.camera_sig_state == 2
                    || last_cam_ipc_sig == Some(2)
                    || last_cam_signal.is_some_and(|(l, _)| l);
                let warming_now = !locked_now;
                engine.enter_cold_reverse_boot(locked_now, warming_now);
                last_cam_signal = Some((locked_now, warming_now));
            }
            subsys.sync_reverse_state(rev_after, now_ms, &mut engine, elapsed_s);
            rev_hw = rev_after;
            let reclaimed_in_place = backend.as_mut().is_some_and(|b| b.reclaim_master().is_ok());
            if !reclaimed_in_place {
                let reopened = DisplayBackend::open(&mut engine, rev_after, false);
                if reopened.is_kodo_gles() && camera_ipc.is_none() {
                    camera_ipc = Some(PacedDmabufClient::new(resolve_camera_sock_path()));
                }
                backend = Some(reopened);
            }
            let caps = backend.as_ref().map_or(0, DisplayBackend::guest_ready_caps);
            drm_yield.mark_reclaimed();
            let _ = send_hal_cmd_tracked(
                &mut mzd,
                &mut hal_ack_tracker,
                HalCommand::GuestReady { caps },
            );
            gl_log!(
                "MZD_DRM_MASTER_RECLAIMED_AFTER_YIELD: caps=0x{caps:x} in_place={reclaimed_in_place}"
            );
        }
        let eff_rev = snap.is_reverse() || rev_override;
        let rev_edge = eff_rev != rev_hw;
        let rev_desync = if eff_rev {
            !subsys.is_reverse_active()
                || !engine.hw_reverse_engaged()
                || engine.frame().screen != Screen::Reverse
        } else {
            subsys.is_reverse_active() || engine.hw_reverse_engaged()
        };
        if rev_edge || rev_desync {
            if rev_desync && !rev_edge {
                gl_warn!(
                    "REVERSE_STATE_RESYNC: hw={eff_rev} subsys={} eng_hw={} screen={}",
                    subsys.is_reverse_active(),
                    engine.hw_reverse_engaged(),
                    screen_label(engine.frame().screen),
                );
            }
            rev_hw = eff_rev;
            if let Some(ref mut rt) = map_rt {
                rt.set_reverse_engaged(rev_hw);
            }
            subsys.sync_reverse_state(rev_hw, now_ms, &mut engine, elapsed_s);
            if rev_hw {
                sync_carplay_hid_live(
                    false,
                    &mut carplay_hid,
                    &mut multitouch,
                    input_bridge.as_ref(),
                    &hid_sender,
                    &ui_rec,
                );
            }
        }
        if snap.is_night_mode() != last_night {
            last_night = snap.is_night_mode();
            engine.handle_input(
                KodoInput::IlluminationChanged {
                    day_mode: !last_night,
                },
                elapsed_s,
            );
            subsys.on_night_mode_changed(last_night);
        }
        if snap.scrim_alpha != last_scrim {
            last_scrim = snap.scrim_alpha;
            engine.handle_input(
                KodoInput::SetNightScrim(f32::from(last_scrim) / 255.0),
                elapsed_s,
            );
        }
        if power_sync.on_screen_off_observed((snap.flags & MzdFlags::SCREEN_OFF) != 0, &snap) {
            subsys.set_audio_output_ready(power_sync.is_power_awake());
            if !engine.frame().awake {
                let dmabuf_now = backend
                    .as_ref()
                    .is_some_and(DisplayBackend::dmabuf_stream_live);
                apply_power_wake_sleep(
                    true,
                    rev_hw,
                    dmabuf_now,
                    now_ms,
                    elapsed_s,
                    &snap,
                    storage.settings().day_brightness_pct,
                    &mut acc_on_reveal_emitted,
                    &waterfall,
                    &mut engine,
                    &mut subsys,
                );
            }
        }
        if snap.steering_deg_x10 != last_steer_x10 {
            last_steer_x10 = snap.steering_deg_x10;
            engine.handle_input(KodoInput::SteeringAngleDeg(snap.steering_deg()), elapsed_s);
        }
        if snap.speed_kph_x10 != last_speed_kph_x10 {
            last_speed_kph_x10 = snap.speed_kph_x10;
            engine.handle_input(
                KodoInput::VehicleSpeedChanged(last_speed_kph_x10),
                elapsed_s,
            );
        }
        let live_usb_try_now = snap.is_live_usb();
        let live_fm = fm_opt_in && live_usb_try_now;
        if live_usb_try_now != last_live_usb_try {
            last_live_usb_try = live_usb_try_now;
            engine.set_live_usb_try(last_live_usb_try);
        }
        if snap.seq != 0 {
            let snap_batt_mv = snap.battery_mv_opt();
            if snap_batt_mv.is_some() && snap_batt_mv != last_battery_mv {
                last_battery_mv = snap_batt_mv;
                engine.handle_input(KodoInput::BatteryVoltageUpdated(last_battery_mv), elapsed_s);
            }
        }

        // 5c. Drain binary `/run/mzd/hal.sock` events (semantic VolumeUi, capabilities, BT, RDS, shutdown).
        mzd.drain_hal(&mut hal_batch);
        let mzd_connected_now = mzd.is_connected();
        if was_mzd_connected && !mzd_connected_now {
            native_fm.reset_hal();
            // HAL disconnected: clear cached read-only vehicle warnings & ack latches cleanly so
            // stale faults never persist across a `mzdd` restart or transport drop.
            ignition_observed = false;
            engine.handle_input(KodoInput::ClearVehicleWarnings, elapsed_s);
        }
        was_mzd_connected = mzd_connected_now;
        for frame in hal_batch.drain(..) {
            match frame {
                HalFrame::Hello(hello) => {
                    if let Some(ref mut flusher) = async_storage {
                        flusher.wait_idle();
                    }
                    let adopted_storage = storage.adopt_hello_storage(
                        &hello.guest_storage.path,
                        hello.guest_storage.quota_bytes,
                    );
                    if adopted_storage {
                        hydrate_kodo_and_subsys_from_settings(
                            storage.settings(),
                            &mut engine,
                            &mut subsys,
                        );
                        if bt_devices.is_empty()
                            && !storage.settings().cached_paired_devices.is_empty()
                        {
                            bt_devices = cached_paired_devices_to_bt(
                                &storage.settings().cached_paired_devices,
                            );
                            boot_bt_cache.arm_cached_devices();
                            if !acc_on_reveal_emitted && !engine.frame().awake {
                                engine.arm_boot_veil_for_wake();
                            }
                        }
                        last_1hz_sec = u64::MAX;
                    }
                    last_max_vol = hello.max_volume.max(1);
                    let was_not_guest_ready = !mzd.is_guest_ready_sent();
                    if was_not_guest_ready {
                        native_fm.reset_hal();
                        // Authoritative full reconnect resync after `mzdd` restart (or late
                        // initial connect): drop pre-reconnect optimistic guards & cached warnings
                        // so subsequent hardware snapshots hydrate cleanly.
                        vehicle_echo_guard.clear_pending();
                        hal_ack_tracker.clear();
                        pending_maint_cmds.clear();
                        last_synced_maint_plan = None;
                        ignition_observed = false;
                        engine.handle_input(KodoInput::ClearVehicleWarnings, elapsed_s);
                    }
                    let next_veh = mzd_hello_to_kodo_vehicle_state(&hello, &vehicle_state);
                    subsys.on_bose_amp_changed(next_veh.bose_amp_present, now_ms);
                    if next_veh != vehicle_state {
                        vehicle_state = next_veh;
                        engine.handle_input(
                            KodoInput::VehicleCapabilitiesUpdated(vehicle_state),
                            elapsed_s,
                        );
                    }
                    // Re-sync backlight scale + signal CmdGuestReady strictly on reconnect or late
                    // initial connect (`!mzd.is_guest_ready_sent()`), so Loop Iteration #1's
                    // drained initial `HalFrame::Hello` AND Wave 29 dynamic capability-refresh
                    // `Hello` frames never override cold-boot PWM ramps or spam display prefs.
                    let caps = backend.as_ref().map_or(0, DisplayBackend::guest_ready_caps);
                    handle_hal_hello_guest_ready(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        &mut backlight_scale,
                        engine.frame(),
                        rev_hw,
                        last_night,
                        caps,
                    );
                    if was_not_guest_ready || (adopted_storage && deferred_boot_started) {
                        push_display_prefs_to_mzdd(
                            storage.settings(),
                            &mut mzd,
                            &mut hal_ack_tracker,
                        );
                    }
                }
                HalFrame::Event(ev) => match ev {
                    HalEvent::VolumeUi(ui) => {
                        if ui.max_level > 0 {
                            last_max_vol = ui.max_level;
                        }
                        last_latched_mzd_stream = Some(ui.latched_stream);
                        engine.handle_input(mzd_volume_ui_to_kodo_input(ui), elapsed_s);
                        if matches!(ui.display_stream, MzdAudioStream::Nav) {
                            subsys.on_nav_volume_ui(ui.level, ui.max_level);
                        }
                    }
                    HalEvent::Audio {
                        bose_amp,
                        max_volume,
                        eq,
                        ..
                    } => {
                        if max_volume > 0 {
                            last_max_vol = max_volume;
                        }
                        subsys.on_bose_amp_changed(bose_amp, now_ms);
                        if vehicle_echo_guard.apply_hal_audio(
                            &mut vehicle_state,
                            bose_amp,
                            eq,
                            Instant::now(),
                        ) {
                            engine.handle_input(
                                KodoInput::VehicleCapabilitiesUpdated(vehicle_state),
                                elapsed_s,
                            );
                        }
                    }
                    HalEvent::VehicleSetting { key_id, key, value } => {
                        let resolved = if key_id != MzdVehicleSettingKey::Custom {
                            key_id
                        } else {
                            MzdVehicleSettingKey::from_key_str(&key)
                        };
                        if vehicle_echo_guard.apply_hal_vehicle_setting(
                            &mut vehicle_state,
                            resolved,
                            &value,
                            Instant::now(),
                        ) {
                            engine.handle_input(
                                KodoInput::VehicleCapabilitiesUpdated(vehicle_state),
                                elapsed_s,
                            );
                        }
                    }
                    HalEvent::YieldDrmMaster {
                        reason,
                        deadline_ms,
                    } => {
                        gl_warn!(
                            "MZD_YIELD_DRM_MASTER: reason={reason:?} deadline_ms={deadline_ms} -> dropping DRM master"
                        );
                        telemetry.settle_for_drm_yield(
                            &mut demand_flip,
                            &mut backend,
                            &engine,
                            rev_hw,
                            video_ipc.as_ref(),
                            camera_ipc.as_ref(),
                            mzd.run_dir(),
                        );
                        if let Some(ref mut b) = backend
                            && let Err(e) = b.drop_master()
                        {
                            gl_warn!("MZD_DROP_MASTER_FALLBACK_CLOSE: {e}");
                            backend = None;
                        }
                        let yield_cmd_id = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::DrmYielded,
                        );
                        drm_yield.begin_yield(reason, yield_cmd_id, now);
                    }
                    HalEvent::ShutdownRequested {
                        reason,
                        deadline_ms,
                    } => {
                        gl_log!(
                            "MZD_SHUTDOWN_REQUESTED: reason={reason:?} deadline_ms={deadline_ms} -> disconnecting CarPlay & flushing $MZD_GUEST_DIR"
                        );
                        subsys.set_audio_output_ready(false);
                        subsys.on_sleep_or_dark();
                        subsys.sync_post_idr_gate_to_engine(&mut engine);
                        engine.handle_input(KodoInput::WakeSleep { awake: false }, elapsed_s);
                        if let Some(cmd) = backlight_scale.on_shutdown_reset() {
                            let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, cmd);
                        }
                        if send_shutdown_carplay_disconnect(continuity_bridge.as_mut(), now_ms) {
                            subsys.on_continuity_disconnected(now_ms, &mut engine, elapsed_s);
                        }
                        if !drive_recorded_this_boot {
                            let tel = engine.vehicle_telemetry();
                            if let (Some(km), Some(l100)) =
                                (tel.trip_distance_km(), tel.trip_avg_l_per_100km())
                                && km >= 1.0
                            {
                                if storage.record_recent_drive(l100, km, tel.utc_day.unwrap_or(0)) {
                                    gl_log!(
                                        "MZD_RECENT_DRIVE_RECORDED: dist_km={km:.2} l_per_100km={l100:.2}"
                                    );
                                }
                                drive_recorded_this_boot = true;
                            }
                        }
                        if let Err(e) =
                            flush_guest_storage_barrier(&mut async_storage, &mut storage)
                        {
                            gl_warn!("MZD_GUEST_STORAGE_QUIESCE_ERR: {e}");
                        }
                        mzd.handle_shutdown_quiesce(&mut storage);
                        if exit_on_shutdown {
                            STOP_REQUESTED.store(true, Ordering::SeqCst);
                        }
                    }
                    HalEvent::Display {
                        scrim_alpha,
                        screen_off,
                        ..
                    } => {
                        if scrim_alpha != last_scrim {
                            last_scrim = scrim_alpha;
                            engine.handle_input(
                                KodoInput::SetNightScrim(f32::from(last_scrim) / 255.0),
                                elapsed_s,
                            );
                        }
                        if power_sync.on_screen_off_observed(screen_off, &snap) {
                            subsys.set_audio_output_ready(power_sync.is_power_awake());
                            if !engine.frame().awake {
                                let dmabuf_now = backend
                                    .as_ref()
                                    .is_some_and(DisplayBackend::dmabuf_stream_live);
                                apply_power_wake_sleep(
                                    true,
                                    rev_hw,
                                    dmabuf_now,
                                    now_ms,
                                    elapsed_s,
                                    &snap,
                                    storage.settings().day_brightness_pct,
                                    &mut acc_on_reveal_emitted,
                                    &waterfall,
                                    &mut engine,
                                    &mut subsys,
                                );
                            }
                        }
                    }
                    HalEvent::Power {
                        acc_on,
                        stealth_dark,
                        ignition,
                        battery_mv,
                        ..
                    } => {
                        if battery_mv.is_some() && battery_mv != last_battery_mv {
                            last_battery_mv = battery_mv;
                            engine.handle_input(
                                KodoInput::BatteryVoltageUpdated(last_battery_mv),
                                elapsed_s,
                            );
                        }
                        if !ignition_observed || ignition != last_ignition {
                            ignition_observed = true;
                            last_ignition = ignition;
                            engine
                                .handle_input(KodoInput::IgnitionStateChanged(ignition), elapsed_s);
                            maybe_sync_maint_cluster_plan(
                                &mut mzd,
                                &mut hal_ack_tracker,
                                &engine,
                                rev_hw,
                                last_ignition,
                                last_speed_kph_x10,
                                last_vehicle_gear,
                                &mut pending_maint_cmds,
                                &mut last_synced_maint_plan,
                            );
                        }
                        let (wake_opt, clear_screen_off) =
                            power_sync.on_power_event(acc_on, stealth_dark, &snap);
                        subsys.set_audio_output_ready(power_sync.is_power_awake());
                        if let Some(awake) = wake_opt {
                            let dmabuf_now = backend
                                .as_ref()
                                .is_some_and(DisplayBackend::dmabuf_stream_live);
                            apply_power_wake_sleep(
                                awake,
                                rev_hw,
                                dmabuf_now,
                                now_ms,
                                elapsed_s,
                                &snap,
                                storage.settings().day_brightness_pct,
                                &mut acc_on_reveal_emitted,
                                &waterfall,
                                &mut engine,
                                &mut subsys,
                            );
                        }
                        if clear_screen_off {
                            let _ = send_hal_cmd_tracked(
                                &mut mzd,
                                &mut hal_ack_tracker,
                                HalCommand::SetScreenOff { off: false },
                            );
                        }
                    }
                    HalEvent::Tuner {
                        band: RadioBand::Fm,
                        freq_khz,
                        station,
                        radio_text,
                        pty,
                        stereo,
                        ..
                    } => {
                        // Zero means the live radio has not reported a station yet.
                        // Never clamp that sentinel to the bottom of the FM dial.
                        if live_fm && !native_fm.on_station(freq_khz, &mut engine) {
                            continue;
                        }
                        if freq_khz == 0 {
                            continue;
                        }
                        let prev_freq = (engine.frame().tuned_freq * 1000.0).round() as u32;
                        if prev_freq != freq_khz {
                            engine.set_tuned_freq_silent(freq_khz);
                            engine.clear_live_rds();
                        }
                        if station.is_some() || radio_text.is_some() || pty.is_some() {
                            engine.set_live_rds(
                                freq_khz,
                                station.as_deref(),
                                pty.as_deref(),
                                radio_text.as_deref(),
                                stereo,
                            );
                        }
                    }
                    HalEvent::Bluetooth {
                        adapter_name,
                        discoverable,
                        remaining_s,
                        bt_ready,
                        devices,
                        fault,
                        ..
                    } => {
                        if boot_bt_cache.should_preserve_cached_on_bt_event(
                            &devices,
                            discoverable,
                            bt_ready,
                            fault.as_deref(),
                            boot_t.elapsed(),
                            subsys.modes.carplay_connected(),
                        ) {
                            engine.set_pairing_state(
                                discoverable,
                                f32::from(remaining_s),
                                false,
                                adapter_name.trim(),
                            );
                            let fault_val = fault
                                .as_deref()
                                .map(greenlight_kodo::state::StackStr::from_str_trunc);
                            engine.handle_input(KodoInput::CarPlayFault(fault_val), elapsed_s);
                        } else {
                            let outcome = bt_pairing.on_bt_event(
                                &adapter_name,
                                discoverable,
                                remaining_s,
                                &devices,
                                fault.as_deref(),
                                now,
                                now_ms,
                                elapsed_s,
                                &mut subsys,
                                &mut engine,
                            );
                            if outcome.new_phone_paired {
                                if let Some(ref mac) = outcome.paired_mac {
                                    active_connect_bt_mac = Some(mac.clone());
                                }
                                gl_log!(
                                    "BT_NEW_PHONE_PAIRED: devices={} discoverable={discoverable} mac={} name='{}'",
                                    devices.len(),
                                    outcome.paired_mac.as_deref().unwrap_or("<unknown>"),
                                    outcome.paired_name.as_deref().unwrap_or("<unnamed>")
                                );
                            }
                            bt_devices = devices;
                            if !acc_on_reveal_emitted
                                && !engine.frame().awake
                                && !bt_devices.is_empty()
                            {
                                engine.arm_boot_veil_for_wake();
                            }
                            if boot_bt_cache.should_sync_disk_cache(
                                bt_ready,
                                fault.as_deref(),
                                &bt_devices,
                            ) {
                                let prev_primary = storage
                                    .settings()
                                    .cached_paired_devices
                                    .first()
                                    .map(|d| d.name.clone());
                                let next_cached = bt_devices_to_cached(
                                    &bt_devices,
                                    subsys.last_carplay_device(),
                                    prev_primary.as_deref(),
                                );
                                let _ = storage.sync_cached_paired_devices(&next_cached);
                            }
                        }
                    }
                    HalEvent::BtSspRequest {
                        address,
                        name,
                        passkey,
                    } => {
                        pending_ssp_addr = Some(address);
                        apply_bt_ssp_to_kodo(&mut engine, &name, passkey, elapsed_s);
                    }
                    HalEvent::BtSspCleared => {
                        pending_ssp_addr = None;
                        clear_bt_ssp_in_kodo(&mut engine, elapsed_s);
                    }
                    HalEvent::Vehicle {
                        speed_kph_x10,
                        gear,
                        parking_brake,
                        ..
                    } => {
                        if speed_kph_x10 != last_speed_kph_x10
                            || gear != last_vehicle_gear
                            || parking_brake != last_parking_brake
                        {
                            last_speed_kph_x10 = speed_kph_x10;
                            last_vehicle_gear = gear;
                            last_parking_brake = parking_brake;
                            engine.handle_input(
                                KodoInput::VehicleMotionUpdated {
                                    speed_kph_x10,
                                    gear,
                                    parking_brake,
                                },
                                elapsed_s,
                            );
                            maybe_sync_maint_cluster_plan(
                                &mut mzd,
                                &mut hal_ack_tracker,
                                &engine,
                                rev_hw,
                                last_ignition,
                                last_speed_kph_x10,
                                last_vehicle_gear,
                                &mut pending_maint_cmds,
                                &mut last_synced_maint_plan,
                            );
                        }
                    }
                    HalEvent::EnergyEconomy(ev) => {
                        engine.handle_input(KodoInput::EnergyEconomyUpdated(ev), elapsed_s);
                    }
                    HalEvent::Maintenance(ev) => {
                        engine.handle_input(KodoInput::MaintenanceUpdated(ev), elapsed_s);
                        maybe_sync_maint_cluster_plan(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            &engine,
                            rev_hw,
                            last_ignition,
                            last_speed_kph_x10,
                            last_vehicle_gear,
                            &mut pending_maint_cmds,
                            &mut last_synced_maint_plan,
                        );
                    }
                    HalEvent::Powertrain(pt) => {
                        let has_odo = pt.odometer_km.is_some();
                        engine.handle_input(KodoInput::PowertrainUpdated(pt), elapsed_s);
                        if has_odo {
                            maybe_sync_maint_cluster_plan(
                                &mut mzd,
                                &mut hal_ack_tracker,
                                &engine,
                                rev_hw,
                                last_ignition,
                                last_speed_kph_x10,
                                last_vehicle_gear,
                                &mut pending_maint_cmds,
                                &mut last_synced_maint_plan,
                            );
                        }
                    }
                    HalEvent::Lifecycle {
                        storage: backing,
                        can_uninstall,
                        first_boot_notice,
                        interlock_block,
                        ..
                    } => {
                        let mut ui = mzd_lifecycle_to_kodo_ui(
                            &snap,
                            backing,
                            can_uninstall,
                            first_boot_notice,
                            interlock_block,
                        );
                        if last_speed_kph_x10 > ui.speed_kph_x10 {
                            ui.speed_kph_x10 = last_speed_kph_x10;
                            ui.vehicle_parked = false;
                        }
                        engine.handle_input(KodoInput::SystemLifecycleUpdated(ui), elapsed_s);
                    }
                    HalEvent::UsbBundleReady(info) => {
                        let ui = mzd_usb_bundle_to_kodo_ui(&info);
                        gl_log!(
                            "MZD_USB_BUNDLE: present={} label='{}' can_install={}",
                            info.present,
                            info.display_label(),
                            info.can_install
                        );
                        engine.handle_input(KodoInput::UsbOsBundleChanged(ui), elapsed_s);
                    }
                    HalEvent::GnssFix(obs) => {
                        let action = subsys.on_gnss_fix(&obs, now_ms);
                        apply_gnss_maps_action(action, &mut map_rt, &mut engine, elapsed_s);
                    }
                    HalEvent::TimeObservation(obs) => {
                        let fresh_snap = mzd.read_state();
                        let hal_mono_ms =
                            fresh_snap.is_valid_header().then_some(fresh_snap.mono_ms);
                        if clock_sync.on_hal_time_observation(obs, now_ms, hal_mono_ms) {
                            clock_sync.sync_if_needed(now_ms);
                        }
                    }
                    HalEvent::VehicleWarnings(ev) => {
                        engine.handle_input(KodoInput::VehicleWarningsUpdated(ev), elapsed_s);
                    }
                    HalEvent::SafetyAndAdas(ev) => {
                        engine.handle_input(KodoInput::SafetyAdasUpdated(ev), elapsed_s);
                    }
                    HalEvent::BodyLightingWipers(ev) => {
                        engine.handle_input(KodoInput::BodyLightingWipersUpdated(ev), elapsed_s);
                    }
                    _ => {}
                },
                HalFrame::Ack { id, ack } => {
                    let ack_cmd_label = hal_ack_tracker.take(id);
                    if live_fm {
                        native_fm.on_ack(id, &ack, now_ms, &mut engine);
                    }
                    if ack.status != AckStatus::Ok {
                        gl_warn!(
                            "MZD_HAL_CMD_NACK: id={id} cmd={} status={:?} detail={}",
                            ack_cmd_label.unwrap_or("untracked"),
                            ack.status,
                            ack.detail
                        );
                    }
                    drm_yield.on_hal_ack(id, &snap, now);
                    if let Some((key, status, state_changed)) =
                        vehicle_echo_guard.on_bcm_ack(&mut vehicle_state, id, ack.status)
                    {
                        gl_log!(
                            "MZD_VEH_SETTING_ACK: id={id} key={} status={:?} detail={}",
                            key.as_str(),
                            status,
                            ack.detail
                        );
                        if state_changed {
                            engine.handle_input(
                                KodoInput::VehicleCapabilitiesUpdated(vehicle_state),
                                elapsed_s,
                            );
                        }
                        if status != AckStatus::Ok && !rev_hw {
                            engine.set_status_notice_for(
                                vehicle_setting_ack_error_notice(status, &ack.detail),
                                3.0,
                            );
                        }
                    }
                    if let Some((act, is_user)) = pending_maint_cmds.remove(&id) {
                        gl_log!(
                            "MZD_MAINT_ACTION_ACK: id={id} action={} user={is_user} status={:?} detail={}",
                            act.action,
                            ack.status,
                            ack.detail
                        );
                        if is_user
                            && apply_user_maint_action_ack(
                                act,
                                &ack,
                                rev_hw,
                                elapsed_s,
                                &mut engine,
                                &mut storage,
                            )
                        {
                            maybe_sync_maint_cluster_plan(
                                &mut mzd,
                                &mut hal_ack_tracker,
                                &engine,
                                rev_hw,
                                last_ignition,
                                last_speed_kph_x10,
                                last_vehicle_gear,
                                &mut pending_maint_cmds,
                                &mut last_synced_maint_plan,
                            );
                        }
                    }
                    if pending_usb_update_cmd_id == Some(id) {
                        pending_usb_update_cmd_id = None;
                        gl_log!(
                            "MZD_USB_UPDATE_ACK: id={id} status={:?} detail={}",
                            ack.status,
                            ack.detail
                        );
                        if ack.status != AckStatus::Ok && !rev_hw {
                            let msg = if ack.status == AckStatus::BlockedByInterlock {
                                "Shift to Park to Update"
                            } else if !ack.detail.is_empty() {
                                ack.detail.as_str()
                            } else {
                                "USB action unavailable"
                            };
                            engine.set_status_notice_for(msg, 3.0);
                        }
                    }
                    if pending_boot_menu_cmd_id == Some(id) {
                        pending_boot_menu_cmd_id = None;
                        gl_log!(
                            "MZD_ENTER_BOOT_MENU_ACK: id={id} status={:?} detail={}",
                            ack.status,
                            ack.detail
                        );
                        if let Some(msg) = enter_boot_menu_ack_error_notice(ack.status, &ack.detail)
                            && !rev_hw
                        {
                            engine.set_status_notice_for(msg, 3.0);
                        }
                    }
                    if pending_reboot_stock_cmd_id == Some(id) {
                        pending_reboot_stock_cmd_id = None;
                        gl_log!(
                            "MZD_REBOOT_STOCK_ACK: id={id} status={:?} detail={}",
                            ack.status,
                            ack.detail
                        );
                        if let Some(msg) = reboot_stock_ack_error_notice(
                            ack.status,
                            &ack.detail,
                            engine.system_lifecycle().live_usb_try,
                        ) && !rev_hw
                        {
                            engine.set_status_notice_for(msg, 3.0);
                        }
                    }
                }
                HalFrame::Command { .. } => {}
            }
        }

        // 5d. Poll deferred OEM icon loader & CarPlay Continuity Unix client IPC (`/run/cprxd/control.sock`).
        if let Some(ref rx) = oem_icons_rx {
            match rx.try_recv() {
                Ok(icons) => {
                    subsys.set_oem_icons(icons);
                    oem_icons_rx = None;
                }
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => {
                    subsys.set_oem_icons(None);
                    oem_icons_rx = None;
                }
            }
        }
        cont_batch.clear();
        if let Some(ref mut cb) = continuity_bridge {
            let cont_poll = cb.poll_events(&mut cont_batch, 32);
            if cont_poll.connected {
                subsys.on_continuity_connected();
            }
            if cont_poll.unix_disconnected {
                if last_carplay_live {
                    teardown_local_carplay_video(
                        &mut telemetry,
                        &mut demand_flip,
                        &mut backend,
                        rev_hw,
                        video_ipc.as_ref(),
                        camera_ipc.as_ref(),
                        mzd.run_dir(),
                        &mut shm_has_frame,
                        &mut last_proj_seq,
                        &mut last_carplay_edge_luma,
                        &mut last_cp_video_ready,
                        &mut engine,
                        elapsed_s,
                    );
                }
                subsys.on_continuity_disconnected(now_ms, &mut engine, elapsed_s);
            }
        }
        for cev in cont_batch.drain(..) {
            subsys.on_continuity_event(cev, now_ms, &mut engine, elapsed_s);
        }
        let mut phone_time_changed = false;
        for pt in subsys.drain_phone_time_updates() {
            phone_time_changed = true;
            match pt {
                PhoneTimeUpdate::Observation(obs) => {
                    clock_sync.on_phone_time_observation(obs, now_ms);
                }
                PhoneTimeUpdate::Disconnected => {
                    clock_sync.on_phone_disconnected(now_ms);
                }
            }
        }
        if phone_time_changed {
            clock_sync.sync_if_needed(now_ms);
        }

        // 5e. Drain zero-copy CODA960 `video.sock` & IPU2 IC `camera.sock` DMABUF rings (`mzd-dmabuf-egl`).
        let mut bound_dmabuf_idx: Option<u32> = None;
        let mut bound_present_rx_us: Option<u64> = None;
        let mut dmabuf_dropped_this_tick: u32 = 0;
        if let Some(ref mut vipc) = video_ipc {
            while let Some(vev) = vipc.try_recv() {
                match vev {
                    DmabufIpcEvent::Registered { info, fds } => {
                        telemetry.cp_vid_tracker.reset_stream_gap();
                        telemetry.settle_for_video_reset(
                            &mut demand_flip,
                            &mut backend,
                            &engine,
                            rev_hw,
                            Some(&*vipc),
                            camera_ipc.as_ref(),
                            mzd.run_dir(),
                        );
                        if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                            host.register_dmabufs(info, fds, Some(vipc));
                        }
                        // Non-GLES backends drop `Vec<OwnedFd>` automatically (zero FD leaks).
                    }
                    DmabufIpcEvent::Present(present) => {
                        if let Some(y) = present.right_edge_luma() {
                            last_carplay_edge_luma = Some(y);
                        }
                        let dropped = if let Some(DisplayBackend::KodoGles(ref mut host)) = backend
                        {
                            let rx_us = mono_now_us();
                            let d = host.enqueue_dmabuf_present(present, Some(vipc));
                            if host.has_pending_dmabuf() {
                                demand_flip.note_present_rx(rx_us);
                            }
                            d
                        } else {
                            vipc.send_release(present.buf_idx);
                            false
                        };
                        if dropped {
                            dmabuf_dropped_this_tick = dmabuf_dropped_this_tick.saturating_add(1);
                        }
                    }
                    DmabufIpcEvent::Stopped => {
                        telemetry.cp_vid_tracker.reset_stream_gap();
                        telemetry.settle_for_video_reset(
                            &mut demand_flip,
                            &mut backend,
                            &engine,
                            rev_hw,
                            Some(&*vipc),
                            camera_ipc.as_ref(),
                            mzd.run_dir(),
                        );
                        if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                            let day_w = if last_night { 0.0 } else { 1.0 };
                            let ef = engine.frame();
                            let defer_egl_destroy = ef.screen == Screen::CarPlay
                                || ef.cp_w > 0.001
                                || ef.cp_unblur > 0.001
                                || ef.cp_enter_from.is_some();
                            let _ = host.clear_dmabufs_preserving_blur(
                                Some(vipc),
                                day_w,
                                defer_egl_destroy,
                            );
                        }
                    }
                }
            }
        }
        if let Some(ref mut cipc) = camera_ipc {
            while let Some(cev) = cipc.try_recv() {
                match cev {
                    DmabufIpcEvent::Registered { info, fds } => {
                        if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                            host.register_camera_dmabufs(info, fds, Some(cipc));
                        }
                    }
                    DmabufIpcEvent::Present(present) => {
                        let cam_sig = present.camera_signal_state().map(|st| st as u8);
                        if let Some(st) = cam_sig {
                            last_cam_ipc_sig = Some(st);
                        }
                        if cam_sig == Some(1) {
                            // `CAM_SIGNAL_WARMING` (`ADV7182 IN_LOCK == 0`): return unlocked
                            // free-run buffer immediately without binding into EGL while
                            // `KodoEngine`'s 1.5 s warmup grace runs cleanly!
                            cipc.send_release(present.buf_idx);
                            if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                                host.release_active_camera_dmabufs(Some(cipc));
                            }
                        } else if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                            host.enqueue_camera_dmabuf_present(present, Some(cipc));
                        } else {
                            cipc.send_release(present.buf_idx);
                        }
                    }
                    DmabufIpcEvent::Stopped => {
                        last_cam_ipc_sig = None;
                        if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                            let _ = host.clear_camera_dmabufs(Some(cipc));
                        }
                    }
                }
            }
        }

        // Only bind a fresh CarPlay DMABUF slot into GLES when no non-blocking DRM flip is in
        // flight (`on_post_vsync_swap()` must retire the previous slot strictly AFTER VSync!) AND
        // we are not deferring the slot for zero-GPU `DP-FG` atomic overlay scanout!
        if !demand_flip.is_in_flight()
            && let Some(DisplayBackend::KodoGles(ref mut host)) = backend
            && !host.is_flip_pending()
        {
            let ef_pre = engine.frame();
            let demand_pre = is_demand_carplay_eligible(
                host.is_demand_carplay_host_ready(),
                rev_hw,
                last_carplay_live,
                video_ipc
                    .as_ref()
                    .and_then(PacedDmabufClient::raw_fd)
                    .is_some(),
                telemetry.guest_warmed_emitted,
                frame_in_transition(ef_pre, prev_set_scroll_sample),
                ef_pre,
            );
            let defer_bind_for_direct_overlay = is_direct_overlay_carplay_eligible(
                demand_pre,
                host.is_direct_overlay_carplay_ready(),
                ef_pre,
            );
            if !defer_bind_for_direct_overlay {
                let force_cp_dmabuf_bind =
                    subsys.is_awaiting_post_idr_reveal() || ef_pre.screen == Screen::CarPlay;
                bound_dmabuf_idx =
                    host.bind_pending_dmabuf(video_ipc.as_ref(), force_cp_dmabuf_bind);
                if bound_dmabuf_idx.is_some() {
                    bound_present_rx_us = demand_flip.take_present_rx();
                }
            }
        }
        let dmabuf_live = backend
            .as_ref()
            .is_some_and(DisplayBackend::dmabuf_stream_live);

        // Optional SHM CarPlay fallback when DMABUF stream is inactive.
        let proj_hdr = proj_reader.as_ref().map(|r| r.header());
        let shm_carplay_live = proj_hdr
            .map(|h| h.active != 0 && h.width == SCREEN_W as u32 && h.height == SCREEN_H as u32)
            .unwrap_or(false);
        let mut proj_frame_updated = false;
        if !shm_carplay_live {
            shm_has_frame = false;
            last_proj_seq = 0;
        } else if !dmabuf_live {
            let seq = proj_hdr.map(|h| h.frame_seq).unwrap_or(0);
            if seq != last_proj_seq
                && let Some(r) = proj_reader.as_ref()
            {
                if proj_buf.len() < SCREEN_W * SCREEN_H {
                    proj_buf.resize(SCREEN_W * SCREEN_H, 0);
                }
                if let Some(copied_seq) = r.copy_frame_if_active(&mut proj_buf) {
                    last_proj_seq = copied_seq;
                    shm_has_frame = true;
                    proj_frame_updated = true;
                    last_carplay_edge_luma =
                        sample_bgra_right_edge_luma(&proj_buf, SCREEN_W, SCREEN_H);
                    if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                        host.upload_projection_bgra(&proj_buf);
                    }
                }
            }
        }
        let fresh_cp_frame = bound_dmabuf_idx.is_some() || proj_frame_updated;
        if fresh_cp_frame {
            carplay_video_frame_gen = carplay_video_frame_gen.wrapping_add(1);
            let _ = subsys.on_carplay_video_frame(
                carplay_video_frame_gen,
                now_ms,
                &mut engine,
                elapsed_s,
            );
        }
        let was_awaiting_post_idr_pre_input = subsys.is_awaiting_post_idr_reveal();
        let cp_video_ready = dmabuf_live || shm_has_frame;
        if cp_video_ready != last_cp_video_ready {
            last_cp_video_ready = cp_video_ready;
            engine.handle_input(KodoInput::CarPlayVideoReady(cp_video_ready), elapsed_s);
        }
        // Suppress raw-video auto-focus while Door-Open Stealth Pre-Wake is dark (`!is_power_awake`),
        // while still delivering `CarPlayVideoReady(true)` above so `carplay_video_ready` is already
        // hot when ACC ON wakes straight into live CarPlay (`Wave 23B`).
        if (!cp_video_ready || power_sync.is_power_awake())
            && subsys.on_video_stream_live(cp_video_ready, now_ms, &mut engine, elapsed_s)
        {
            gl_log!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY! (dmabuf={dmabuf_live})");
        }
        let carplay_live = subsys.modes.carplay_connected();
        if carplay_live != last_carplay_live {
            last_carplay_live = carplay_live;
            hid_sender.reset_session_log();
            if carplay_live {
                if let Some(cp_name) = subsys.last_carplay_device() {
                    let _ = storage.promote_cached_paired_device_name(cp_name);
                }
                last_active_carplay_bt_mac = resolve_active_carplay_bt_mac(
                    &bt_devices,
                    active_connect_bt_mac.as_deref(),
                    subsys.last_carplay_device(),
                    None,
                );
                active_connect_bt_mac = None;
            } else {
                last_active_carplay_bt_mac = None;
                last_carplay_edge_luma = None;
                if let Some(b) = backend.as_mut() {
                    b.reset_carplay_to_black();
                }
            }
            gl_log!("CARPLAY_SESSION: live={carplay_live} dmabuf={dmabuf_live}");
        }

        // Camera DMABUF binding, lazy read-only `/run/mzd/camera.shm` open & signal state.
        let cam_visible_pre = rev_hw || engine.frame().screen == Screen::Reverse;
        // When shifting straight from demand-driven CarPlay into Reverse while a non-blocking
        // flip is in flight, settle it immediately before binding so Tick 0 already binds the
        // live `RG16` camera frame with zero extra frame latency and zero black flash!
        if cam_visible_pre && demand_flip.is_in_flight() {
            telemetry.settle_in_flight_blocking(
                &mut demand_flip,
                &mut backend,
                &engine,
                rev_hw,
                video_ipc.as_ref(),
                camera_ipc.as_ref(),
                mzd.run_dir(),
            );
            demand_flip.on_leave_demand_mode();
        }
        let cam_ipc_connected = camera_ipc
            .as_ref()
            .is_some_and(PacedDmabufClient::is_connected);
        if cam_reader.is_none()
            && !cam_ipc_connected
            && last_cam_shm_retry.is_none_or(|t| t.elapsed() >= CAM_SHM_RETRY_INTERVAL)
        {
            last_cam_shm_retry = Some(Instant::now());
            cam_reader =
                projection_shm::linux::ProjectionShmReader::open_readonly(&camera_shm_path).ok();
        }
        if cam_visible_pre
            && !demand_flip.is_in_flight()
            && let Some(DisplayBackend::KodoGles(ref mut host)) = backend
            && !host.is_flip_pending()
        {
            let _ = host.bind_pending_camera_dmabuf(camera_ipc.as_ref());
            if host.camera_dmabuf_permanently_failed() && camera_ipc.is_some() {
                let _ = host.clear_camera_dmabufs(camera_ipc.as_ref());
                camera_ipc = None;
                last_cam_ipc_sig = None;
            }
        }
        let cam_ipc_connected = camera_ipc
            .as_ref()
            .is_some_and(PacedDmabufClient::is_connected);
        let cam_dmabuf_live = backend
            .as_ref()
            .is_some_and(DisplayBackend::camera_dmabuf_stream_live);
        let cam_hdr = cam_reader.as_ref().map(|r| r.header());
        let cam_shm_active_locked = cam_hdr
            .map(|h| h.active != 0 && h.reserved[2] != 1)
            .unwrap_or(false);
        let (cam_locked, cam_warming) = resolve_reverse_camera_signal(
            last_cam_ipc_sig,
            snap.camera_sig_state,
            cam_ipc_connected,
            cam_dmabuf_live,
            cam_shm_active_locked,
        );
        let cam_signal = (cam_locked, cam_warming);
        if Some(cam_signal) != last_cam_signal {
            last_cam_signal = Some(cam_signal);
            gl_log!(
                "CAMERA_SIGNAL: locked={} warming_up={} dmabuf={} rev_hw={rev_hw}",
                cam_signal.0,
                cam_signal.1,
                cam_dmabuf_live
            );
            engine.handle_input(
                KodoInput::ReverseCameraSignal {
                    locked: cam_signal.0,
                    warming_up: cam_signal.1,
                },
                elapsed_s,
            );
        }

        // 5f. Poll native USB audio & advance 60 Hz Guest subsystem timers.
        if let Some(ref mut ap) = audio_player {
            if let Some((lib_gen, tracks)) = media::cached_usb_library_if_newer(last_usb_lib_gen) {
                last_usb_lib_gen = lib_gen;
                ap.load_tracks(tracks);
            }
            let (_audio_playing, _audio_progress) = ap.poll();
            let usb_rms = ap.live_rms();
            let usb_rms_bits = usb_rms.map(f32::to_bits);
            if usb_rms_bits != last_usb_rms_bits {
                last_usb_rms_bits = usb_rms_bits;
                engine.handle_input(KodoInput::ExternalAudioRms(usb_rms), elapsed_s);
            }
        }
        subsys.tick(now_ms, &mut engine, elapsed_s);

        let screen_off =
            (snap.flags & MzdFlags::SCREEN_OFF) != 0 || (snap.flags & MzdFlags::STEALTH_DARK) != 0;
        let compute_in_live_carplay = |eng: &KodoEngine| -> bool {
            let modal_overlay_active = !rev_hw
                && (eng.frame().confirm_active.is_some()
                    || !matches!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle));
            !rev_hw
                && !modal_overlay_active
                && eng.frame().screen == Screen::CarPlay
                && carplay_live
                && !screen_off
        };
        let mut in_live_carplay = compute_in_live_carplay(&engine);
        sync_carplay_hid_live(
            in_live_carplay,
            &mut carplay_hid,
            &mut multitouch,
            input_bridge.as_ref(),
            &hid_sender,
            &ui_rec,
        );

        // 5g. Drain 16-byte binary `/run/mzd/input.sock` events (zero JSON, zero allocs!).
        // When `RealtimeInputBridge` is active, live CarPlay touches have already been forwarded
        // in `< 1 ms` off VSync; here we drain Buttons, Rotary, and native Kodo UI touches.
        // Flush button directives inline after each button event so a button press (e.g. Dismiss
        // Cancel / Back on a modal) and a rotary spin arriving in the same 16 ms frame execute in
        // strict chronological arrival order!
        // Keep KodoEngine's post-IDR reveal gate synchronized before handling native UI inputs.
        subsys.sync_post_idr_gate_to_engine(&mut engine);

        if let Some(ref bridge) = input_bridge {
            bridge.drain_for_ui(&mut input_batch);
        } else {
            mzd.drain_input(&mut input_batch);
        }
        dispatch_mzd_input_batch(
            &input_batch,
            now,
            now_ms,
            elapsed_s,
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            input_bridge.as_ref(),
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            audio_player.as_mut(),
            &mut engine,
            &compute_in_live_carplay,
        );
        input_batch.clear();

        // Keep KodoEngine's post-IDR reveal gate synchronized before handling native UI inputs.
        subsys.sync_post_idr_gate_to_engine(&mut engine);

        // 5h. Drain local UDP bench/HIL `glctl` events (`127.0.0.1:49875`).
        udp_batch.clear();
        if let Ok(mut q) = udp_events.lock() {
            while let Some(ev) = q.pop_front() {
                udp_batch.push(ev);
            }
        }
        for uev in udp_batch.drain(..) {
            match uev {
                UiEvent::Knob(d) => {
                    if in_live_carplay {
                        if let Some(ref bridge) = input_bridge {
                            if let Some((rep, cnt)) = bridge.forward_carplay_rotary(i32::from(d)) {
                                for _ in 0..cnt {
                                    emit_knob_hid_event(&ui_rec, rep);
                                }
                            }
                        } else if let Some((rep, cnt)) = carplay_hid.handle_rotary(i32::from(d)) {
                            for _ in 0..cnt {
                                emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                            }
                        }
                    } else {
                        engine.handle_input(KodoInput::CommanderRotate(d), elapsed_s);
                    }
                }
                UiEvent::Volume(d) => {
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::AdjustVolume {
                            delta: i32::from(d),
                        },
                    );
                }
                UiEvent::Key { key, pressed } => {
                    if in_live_carplay && CarPlayHidState::is_carplay_key(key) {
                        if let Some(ref bridge) = input_bridge {
                            if let Some(rep) = bridge.forward_carplay_key(key, pressed, now) {
                                emit_knob_hid_event(&ui_rec, rep);
                            }
                        } else if let CarPlayKeyResult::Send(rep) =
                            carplay_hid.handle_key(key, pressed, now)
                        {
                            emit_carplay_hid_report(&hid_sender, &ui_rec, rep);
                        }
                    } else {
                        subsys.handle_button(key, pressed, now_ms, &mut engine, elapsed_s);
                        drain_subsys_directives(
                            &mut subsys,
                            &mut carplay_hid,
                            input_bridge.as_ref(),
                            &hid_sender,
                            &ui_rec,
                            audio_player.as_mut(),
                            &mut engine,
                            elapsed_s,
                        );
                        in_live_carplay = compute_in_live_carplay(&engine);
                        sync_carplay_hid_live(
                            in_live_carplay,
                            &mut carplay_hid,
                            &mut multitouch,
                            input_bridge.as_ref(),
                            &hid_sender,
                            &ui_rec,
                        );
                    }
                }
                UiEvent::Touch { slot, down, x, y } => {
                    if in_live_carplay {
                        if let Some(ref bridge) = input_bridge {
                            bridge.forward_carplay_single_slot(slot, down, x, y, now_ms);
                        } else {
                            let ev_us = touch_clock.resolve_us(0, now_ms);
                            let mt = multitouch
                                .process_single_slot(slot, down, x, y, ev_us, true, false);
                            if let Some(ref pre) = mt.pre_up_hid {
                                hid_sender.send(pre);
                            }
                            if let Some(ref pkt) = mt.primary_hid {
                                hid_sender.send(pkt);
                            }
                        }
                    } else if slot == 0 {
                        let kind = if down {
                            if native_touch_down {
                                TouchEventKind::Move
                            } else {
                                TouchEventKind::Down
                            }
                        } else {
                            TouchEventKind::Up
                        };
                        native_touch_down = down;
                        engine.handle_input(
                            KodoInput::Touch {
                                kind,
                                x: f32::from(x),
                                y: f32::from(y),
                            },
                            elapsed_s,
                        );
                        in_live_carplay = compute_in_live_carplay(&engine);
                        sync_carplay_hid_live(
                            in_live_carplay,
                            &mut carplay_hid,
                            &mut multitouch,
                            input_bridge.as_ref(),
                            &hid_sender,
                            &ui_rec,
                        );
                    }
                }
                UiEvent::SetView(v) => {
                    apply_ui_set_view(v, rev_hw, now_ms, elapsed_s, &mut engine, &mut subsys);
                    in_live_carplay = compute_in_live_carplay(&engine);
                    sync_carplay_hid_live(
                        in_live_carplay,
                        &mut carplay_hid,
                        &mut multitouch,
                        input_bridge.as_ref(),
                        &hid_sender,
                        &ui_rec,
                    );
                }
                UiEvent::SetBrightnessPct(pct) => {
                    storage.settings_mut().day_brightness_pct = pct.clamp(5, 100);
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetBrightness { percent: pct },
                    );
                }
                UiEvent::SetReverseOverride(on) => {
                    rev_override = on;
                }
                UiEvent::SetRadioMode(on) => {
                    if on
                        && let Some(ref mut ap) = audio_player
                        && (live_fm || ap.is_playing())
                    {
                        ap.stop();
                    }
                    apply_radio_mode_to_kodo(&mut engine, on, elapsed_s);
                    subsys.sync_local_screen_owner(
                        engine.frame().screen,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                    in_live_carplay = compute_in_live_carplay(&engine);
                    sync_carplay_hid_live(
                        in_live_carplay,
                        &mut carplay_hid,
                        &mut multitouch,
                        input_bridge.as_ref(),
                        &hid_sender,
                        &ui_rec,
                    );
                }
                UiEvent::SetNightOverride(ov) => {
                    storage.settings_mut().set_night_override(ov);
                    subsys.set_night_override(ov);
                    engine.set_setting_cycle_silent(
                        CAT_DISPLAY,
                        DISPLAY_ROW_ILLUMINATION,
                        storage.settings().illumination_cycle_idx(),
                    );
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetNightMode {
                            mode: storage.settings().night_mode_policy(),
                        },
                    );
                }
                UiEvent::SetAutoScreenOff(t) => {
                    let secs = (t.as_ms().unwrap_or(0) / 1_000) as u16;
                    storage.settings_mut().screen_off_timeout_secs = secs;
                    engine.set_setting_cycle_silent(
                        CAT_DISPLAY,
                        DISPLAY_ROW_AUTO_SCREEN_OFF,
                        storage.settings().screen_off_cycle_idx(),
                    );
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetScreenOffTimeout {
                            seconds: secs,
                            wake_for_nav: Some(storage.settings().wake_for_nav),
                        },
                    );
                }
                UiEvent::SetWakeForNav(w) => {
                    storage.settings_mut().wake_for_nav = w;
                    engine.set_setting_toggle_silent(CAT_DISPLAY, DISPLAY_ROW_WAKE_FOR_NAV, w);
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetScreenOffTimeout {
                            seconds: storage.settings().screen_off_timeout_secs,
                            wake_for_nav: Some(w),
                        },
                    );
                }
                UiEvent::SetCommanderMapping { home, favorites } => {
                    storage
                        .settings_mut()
                        .set_commander_mapping(home, favorites);
                    engine.set_setting_cycle_silent(
                        CAT_CARPLAY,
                        CARPLAY_ROW_COMMANDER_HOME,
                        storage.settings().commander_home_cycle_idx(),
                    );
                    let mut cfg = subsys.buttons.config();
                    cfg.home_mapping = home;
                    cfg.favorites_mapping = favorites;
                    subsys.buttons.set_config(cfg);
                }
                UiEvent::SetTimezone(tz) => {
                    let idx = TimezoneChoice::from_iana(&tz) as usize;
                    storage.settings_mut().timezone = tz;
                    engine.set_setting_cycle_silent(CAT_DISPLAY, DISPLAY_ROW_TIMEZONE, idx);
                    last_1hz_sec = u64::MAX;
                }
                UiEvent::SaveFmPreset {
                    slot,
                    freq_khz,
                    label,
                } => {
                    let _ = storage.settings_mut().save_fm_preset(slot, freq_khz, label);
                }
                UiEvent::RemoveFmPreset { slot } => {
                    let _ = storage.settings_mut().remove_fm_preset(slot);
                }
                UiEvent::SetBtPairing(on) => {
                    if on {
                        bt_pairing.on_start_pairing(&bt_devices, now);
                        let active_mac = connected_bt_mac(&bt_devices);
                        if carplay_live {
                            teardown_local_carplay_video(
                                &mut telemetry,
                                &mut demand_flip,
                                &mut backend,
                                rev_hw,
                                video_ipc.as_ref(),
                                camera_ipc.as_ref(),
                                mzd.run_dir(),
                                &mut shm_has_frame,
                                &mut last_proj_seq,
                                &mut last_carplay_edge_luma,
                                &mut last_cp_video_ready,
                                &mut engine,
                                elapsed_s,
                            );
                        }
                        // P1: SetPairingMode(true) strictly BEFORE DisconnectSession & BtStartPairing
                        // so `cprxd` arms RTSP refusal before dropping the active phone.
                        subsys.on_set_pairing_mode(true);
                        subsys.on_disconnect_carplay_session(
                            active_mac,
                            false,
                            carplay_live,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                        engine.disarm_boot_auto_launch();
                        engine.set_pairing_state(true, 120.0, false, "");
                        subsys.push_hal(HalCommand::BtStartPairing);
                    } else {
                        bt_pairing.on_cancel_pairing(false, now);
                        subsys.on_set_pairing_mode(false);
                        engine.set_pairing_state(false, 0.0, false, "");
                        subsys.push_hal(HalCommand::BtCancelPairing);
                    }
                }
                UiEvent::ClearPairings => {
                    if carplay_live {
                        teardown_local_carplay_video(
                            &mut telemetry,
                            &mut demand_flip,
                            &mut backend,
                            rev_hw,
                            video_ipc.as_ref(),
                            camera_ipc.as_ref(),
                            mzd.run_dir(),
                            &mut shm_has_frame,
                            &mut last_proj_seq,
                            &mut last_carplay_edge_luma,
                            &mut last_cp_video_ready,
                            &mut engine,
                            elapsed_s,
                        );
                    }
                    subsys.on_clear_carplay_pairings(carplay_live, now_ms, &mut engine, elapsed_s);
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::BtClearAll,
                    );
                }
                UiEvent::MapZoom(z) => engine.handle_input(KodoInput::MapSetZoom(z), elapsed_s),
                UiEvent::MapOrientationNorthUp(nu) => engine.handle_input(
                    KodoInput::MapSetOrientation(if nu {
                        MapOrientation::NorthUp
                    } else {
                        MapOrientation::HeadingUp
                    }),
                    elapsed_s,
                ),
                UiEvent::MapRecenter => engine.handle_input(KodoInput::MapRecenter, elapsed_s),
                UiEvent::MapGps {
                    lat_deg,
                    lon_deg,
                    heading_deg,
                    speed_mps,
                } => {
                    if let Some(coord) = GeoCoord::new(lat_deg, lon_deg) {
                        let fix = GpsFix {
                            coord,
                            speed_mps,
                            heading_deg,
                            horizontal_accuracy_m: 5.0,
                            timestamp_ms: now_ms,
                        };
                        if let Some(ref mut rt) = map_rt {
                            rt.on_gps_fix(fix, &mut engine, elapsed_s);
                        }
                    }
                }
                UiEvent::MapGpsClear => {
                    if let Some(ref mut rt) = map_rt {
                        rt.on_gps_lost(&mut engine, elapsed_s);
                    }
                }
                UiEvent::MapLoadPack(p) => {
                    if let Some(ref mut rt) = map_rt {
                        rt.request_load_pack_path(p.into());
                    }
                }
                UiEvent::MapDemo(cmd) => {
                    if let Some(ref mut rt) = map_rt {
                        match cmd.as_str() {
                            "madison" => rt.request_bench_madison_fixture(),
                            "route" => {
                                let _ = rt.start_bench_madison_sample_route(&mut engine, elapsed_s);
                            }
                            "clear" | "off" => {
                                let c = rt.clear_pack_and_route(&mut engine, elapsed_s);
                                subsys.on_native_nav_cancelled(c.is_some());
                            }
                            "rescan" => rt.request_rescan(),
                            _ => {}
                        }
                    }
                }
            }
        }

        // 5i. Drain any remaining subsystem directives, Continuity outbound commands, and HAL commands.
        drain_subsys_directives(
            &mut subsys,
            &mut carplay_hid,
            input_bridge.as_ref(),
            &hid_sender,
            &ui_rec,
            audio_player.as_mut(),
            &mut engine,
            elapsed_s,
        );

        // 5j. Step 60 Hz Kodo spring physics & dispatch semantic KodoActions to `mzdd`.
        engine.step(dt, elapsed_s);
        kodo_actions.clear();
        kodo_actions.extend(engine.drain_actions());
        let mut audio_selection = None;
        let mut fm_frequency = None;
        for act in kodo_actions.drain(..) {
            match act {
                KodoAction::FocusCarPlay { deep_link_maps } => {
                    subsys.focus_carplay(deep_link_maps, now_ms, &mut engine, elapsed_s);
                }
                KodoAction::ReturnFromCarPlay => {
                    subsys.return_from_carplay(now_ms, &mut engine, elapsed_s);
                }
                KodoAction::SetFmFrequencyKhz(freq_khz) => {
                    if live_fm {
                        fm_frequency = Some(freq_khz);
                        continue;
                    }
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::TuneRadio {
                            band: RadioBand::Fm,
                            freq_khz,
                        },
                    );
                }
                KodoAction::SetAudioSource(src) => {
                    audio_selection = Some(src);
                    if src != AudioSource::Usb
                        && let Some(ref mut ap) = audio_player
                        && (live_fm || ap.is_playing())
                    {
                        ap.stop();
                    }
                }
                KodoAction::UsbSetPlaying(play) => {
                    if let Some(ref mut ap) = audio_player {
                        if play {
                            ap.play_index(engine.frame().usb_idx);
                        } else {
                            ap.pause();
                        }
                    }
                }
                KodoAction::UsbSelectTrack(idx) => {
                    if let Some(ref mut ap) = audio_player {
                        ap.play_index(idx);
                    }
                }
                KodoAction::SetVolume {
                    stream,
                    level,
                    muted,
                } => {
                    let (vol_cmd, mute_cmd) = volume_action_to_hal_cmds(
                        stream,
                        level,
                        muted,
                        last_max_vol,
                        last_latched_mzd_stream,
                    );
                    let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, vol_cmd);
                    if let Some(mc) = mute_cmd {
                        let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, mc);
                    }
                }
                KodoAction::SetDayMode(_) => {
                    // Authoritative policy persistence & `HalCommand::SetNightMode` are owned by
                    // `SettingChanged(DisplayIllumination)`; never clobber `"auto"` on effective
                    // day/night transitions (headlights or `Night -> Auto` during daytime).
                }
                KodoAction::SetNightTrim(step) => {
                    let clamped = step.clamp(-5, 5);
                    storage.settings_mut().night_trim_step = clamped;
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetNightTrimStep { step: clamped },
                    );
                }
                KodoAction::SettingChanged {
                    cat_idx,
                    row_idx,
                    value,
                } => {
                    let (hal_cmd, force_clock) = apply_canonical_setting_change(
                        cat_idx,
                        row_idx,
                        value,
                        &mut storage,
                        &mut subsys,
                    );
                    if let Some(cmd) = hal_cmd {
                        let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, cmd);
                    }
                    if force_clock {
                        last_1hz_sec = u64::MAX;
                    }
                }
                KodoAction::StartBtPairing => {
                    boot_bt_cache.on_user_mutation();
                    active_connect_bt_mac = None;
                    bt_pairing.on_start_pairing(&bt_devices, now);
                    let active_mac = resolve_active_carplay_bt_mac(
                        &bt_devices,
                        last_active_carplay_bt_mac.as_deref(),
                        subsys.last_carplay_device(),
                        None,
                    );
                    if carplay_live {
                        last_active_carplay_bt_mac = None;
                        teardown_local_carplay_video(
                            &mut telemetry,
                            &mut demand_flip,
                            &mut backend,
                            rev_hw,
                            video_ipc.as_ref(),
                            camera_ipc.as_ref(),
                            mzd.run_dir(),
                            &mut shm_has_frame,
                            &mut last_proj_seq,
                            &mut last_carplay_edge_luma,
                            &mut last_cp_video_ready,
                            &mut engine,
                            elapsed_s,
                        );
                    }
                    // P1: SetPairingMode(true) strictly BEFORE DisconnectSession & BtStartPairing.
                    subsys.on_set_pairing_mode(true);
                    subsys.on_disconnect_carplay_session(
                        active_mac,
                        false,
                        carplay_live,
                        now_ms,
                        &mut engine,
                        elapsed_s,
                    );
                    subsys.push_hal(HalCommand::BtStartPairing);
                }
                KodoAction::CancelBtPairing { expired } => {
                    bt_pairing.on_cancel_pairing(expired, now);
                    subsys.on_set_pairing_mode(false);
                    subsys.push_hal(HalCommand::BtCancelPairing);
                }
                KodoAction::ConnectPairedDevice(idx) => {
                    if let Some(dev) = bt_devices.get(idx) {
                        let mac = dev.address.clone();
                        let target_name = dev.name.clone();
                        active_connect_bt_mac = Some(mac.clone());
                        let active_other_mac = if carplay_live {
                            teardown_local_carplay_video(
                                &mut telemetry,
                                &mut demand_flip,
                                &mut backend,
                                rev_hw,
                                video_ipc.as_ref(),
                                camera_ipc.as_ref(),
                                mzd.run_dir(),
                                &mut shm_has_frame,
                                &mut last_proj_seq,
                                &mut last_carplay_edge_luma,
                                &mut last_cp_video_ready,
                                &mut engine,
                                elapsed_s,
                            );
                            let prev = resolve_active_carplay_bt_mac(
                                &bt_devices,
                                last_active_carplay_bt_mac.as_deref(),
                                subsys.last_carplay_device(),
                                Some(&mac),
                            );
                            last_active_carplay_bt_mac = None;
                            prev
                        } else {
                            None
                        };
                        // Route through `cprxd` (`DisconnectSession` first if hot-swapping off a
                        // live phone, then `ConnectSession { bt_mac }` in FIFO order — zero
                        // `HalCommand::BtConnect` race with `cprxd` iAP2 RFCOMM!).
                        subsys.on_connect_carplay_session(
                            Some(mac),
                            Some(target_name),
                            active_other_mac.clone(),
                            carplay_live,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                        if let Some(old_mac) = active_other_mac
                            && bt_devices
                                .iter()
                                .any(|d| d.address.eq_ignore_ascii_case(&old_mac) && d.connected)
                        {
                            let _ = send_hal_cmd_tracked(
                                &mut mzd,
                                &mut hal_ack_tracker,
                                HalCommand::BtDisconnect { address: old_mac },
                            );
                        }
                    }
                }
                KodoAction::DisconnectPairedDevice { index, name } => {
                    if let Some(dev) = bt_devices.get(index).filter(|d| d.name == name.as_str()) {
                        let addr = dev.address.clone();
                        active_connect_bt_mac = None;
                        if carplay_live {
                            teardown_local_carplay_video(
                                &mut telemetry,
                                &mut demand_flip,
                                &mut backend,
                                rev_hw,
                                video_ipc.as_ref(),
                                camera_ipc.as_ref(),
                                mzd.run_dir(),
                                &mut shm_has_frame,
                                &mut last_proj_seq,
                                &mut last_carplay_edge_luma,
                                &mut last_cp_video_ready,
                                &mut engine,
                                elapsed_s,
                            );
                        }
                        subsys.on_disconnect_carplay_session(
                            Some(addr.clone()),
                            false,
                            carplay_live,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                        let _ = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::BtDisconnect { address: addr },
                        );
                    }
                }
                KodoAction::CancelBtConnect => {
                    // Cancel an in-flight CarPlay connect/paging attempt without sending
                    // `BtCancelPairing`. When another CarPlay session is live (`carplay_live`),
                    // NEVER emit `DisconnectSession` or touch the live phone's BT ACL!
                    let pending_mac = active_connect_bt_mac.take();
                    let cancel_mac = if carplay_live {
                        pending_mac
                    } else {
                        pending_mac.or_else(|| connected_bt_mac(&bt_devices))
                    };
                    subsys.on_cancel_carplay_connect_session(cancel_mac.clone(), carplay_live);
                    if let Some(addr) = cancel_mac {
                        let _ = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::BtDisconnect { address: addr },
                        );
                    }
                }
                KodoAction::ForgetPairedDevice { index, name } => {
                    boot_bt_cache.on_user_mutation();
                    if let Some(dev) = bt_devices.get(index).filter(|d| d.name == name.as_str()) {
                        let addr = dev.address.clone();
                        let forgetting_last_device =
                            is_forgetting_last_bt_device(&bt_devices, &addr);
                        let _ =
                            storage.remove_cached_paired_device(Some(&addr), Some(name.as_str()));
                        active_connect_bt_mac = None;
                        if carplay_live {
                            teardown_local_carplay_video(
                                &mut telemetry,
                                &mut demand_flip,
                                &mut backend,
                                rev_hw,
                                video_ipc.as_ref(),
                                camera_ipc.as_ref(),
                                mzd.run_dir(),
                                &mut shm_has_frame,
                                &mut last_proj_seq,
                                &mut last_carplay_edge_luma,
                                &mut last_cp_video_ready,
                                &mut engine,
                                elapsed_s,
                            );
                        }
                        if forgetting_last_device {
                            subsys.on_clear_carplay_pairings(
                                carplay_live,
                                now_ms,
                                &mut engine,
                                elapsed_s,
                            );
                        } else {
                            subsys.on_forget_carplay_device(
                                Some(addr.clone()),
                                None,
                                carplay_live,
                                now_ms,
                                &mut engine,
                                elapsed_s,
                            );
                        }
                        let _ = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::BtForget { address: addr },
                        );
                    } else {
                        let _ = storage.remove_cached_paired_device(None, Some(name.as_str()));
                    }
                }
                KodoAction::RespondSspConfirm { accepted } => {
                    if let Some(addr) = pending_ssp_addr.take() {
                        if accepted {
                            bt_pairing.on_ssp_accepted(&addr);
                        }
                        let _ = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::BtRespondSsp {
                                address: addr,
                                accepted,
                            },
                        );
                    }
                }
                KodoAction::RetryCarPlay => {
                    subsys.push_continuity(ContinuityCommand::RequestKeyframe);
                }
                KodoAction::RequestRebootToStock => {
                    if let Err(e) = flush_guest_storage_barrier(&mut async_storage, &mut storage) {
                        gl_warn!("MZD_REBOOT_STOCK_STORAGE_FLUSH_ERR: {e}");
                    }
                    pending_reboot_stock_cmd_id = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::RebootStock,
                    );
                    gl_log!(
                        "MZD_REBOOT_STOCK_REQ: id={:?} live_usb_try={}",
                        pending_reboot_stock_cmd_id,
                        engine.system_lifecycle().live_usb_try
                    );
                    if pending_reboot_stock_cmd_id.is_none() && !rev_hw {
                        engine.set_status_notice_for("Mazda HAL unavailable", 3.0);
                    }
                }
                KodoAction::RequestClearPairings => {
                    boot_bt_cache.on_user_mutation();
                    let _ = storage.clear_cached_paired_devices();
                    active_connect_bt_mac = None;
                    if carplay_live {
                        teardown_local_carplay_video(
                            &mut telemetry,
                            &mut demand_flip,
                            &mut backend,
                            rev_hw,
                            video_ipc.as_ref(),
                            camera_ipc.as_ref(),
                            mzd.run_dir(),
                            &mut shm_has_frame,
                            &mut last_proj_seq,
                            &mut last_carplay_edge_luma,
                            &mut last_cp_video_ready,
                            &mut engine,
                            elapsed_s,
                        );
                    }
                    subsys.on_clear_carplay_pairings(carplay_live, now_ms, &mut engine, elapsed_s);
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::BtClearAll,
                    );
                }
                KodoAction::SetAudioEq { param, value } => {
                    vehicle_echo_guard.on_local_eq(
                        &mut vehicle_state,
                        param,
                        value,
                        Instant::now(),
                    );
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetEq { param, value },
                    );
                }
                KodoAction::SetVehicleSetting { key, value } => {
                    let v = match value {
                        KodoSettingValue::Bool(b) => VehicleSettingValue::Bool(b),
                        KodoSettingValue::Int(i) => VehicleSettingValue::Int(i),
                    };
                    if let Some(cmd_id) = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetVehicleSetting {
                            key_id: key,
                            key: key.as_str().to_string(),
                            value: v,
                        },
                    ) {
                        vehicle_echo_guard.on_local_bcm_tracked(
                            &mut vehicle_state,
                            cmd_id,
                            key,
                            v,
                            Instant::now(),
                        );
                    } else {
                        // HAL disconnected: roll back Kodo's optimistic row immediately.
                        engine.handle_input(
                            KodoInput::VehicleCapabilitiesUpdated(vehicle_state),
                            elapsed_s,
                        );
                        if !rev_hw {
                            engine.set_status_notice_for("Mazda HAL unavailable", 3.0);
                        }
                    }
                }
                KodoAction::SetHudBrightness { percent } => {
                    vehicle_echo_guard.on_local_hud_brightness(
                        &mut vehicle_state,
                        percent,
                        Instant::now(),
                    );
                    let _ = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::SetHudBrightness { percent },
                    );
                }
                KodoAction::RequestEnterBootMenu => {
                    if let Err(e) = flush_guest_storage_barrier(&mut async_storage, &mut storage) {
                        gl_warn!("MZD_ENTER_BOOT_MENU_STORAGE_FLUSH_ERR: {e}");
                    }
                    pending_boot_menu_cmd_id = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::EnterBootMenu,
                    );
                    gl_log!("MZD_ENTER_BOOT_MENU_REQ: id={:?}", pending_boot_menu_cmd_id);
                    if pending_boot_menu_cmd_id.is_none() && !rev_hw {
                        engine.set_status_notice_for("Mazda HAL unavailable", 3.0);
                    }
                }
                KodoAction::RequestUsbUpdate => {
                    if let Err(e) = flush_guest_storage_barrier(&mut async_storage, &mut storage) {
                        gl_warn!("MZD_USB_UPDATE_STORAGE_FLUSH_ERR: {e}");
                    }
                    pending_usb_update_cmd_id = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::UsbUpdate {
                            mode: UsbUpdateMode::Install,
                        },
                    );
                }
                KodoAction::RequestUsbOsUpdate { mode } => {
                    if let Err(e) = flush_guest_storage_barrier(&mut async_storage, &mut storage) {
                        gl_warn!("MZD_USB_OS_UPDATE_STORAGE_FLUSH_ERR: {e}");
                    }
                    pending_usb_update_cmd_id = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::UsbUpdate { mode },
                    );
                    if pending_usb_update_cmd_id.is_none() && !rev_hw {
                        engine.set_status_notice_for("Mazda HAL unavailable", 3.0);
                    }
                }
                KodoAction::MaintenanceAction(action) => {
                    let cmd_id = send_hal_cmd_tracked(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        HalCommand::MaintenanceAction(action),
                    );
                    gl_log!(
                        "MZD_MAINT_ACTION_REQ: id={:?} action={} val={} dist={}",
                        cmd_id,
                        action.action,
                        action.value_u8,
                        action.distance_u32
                    );
                    if let Some(id) = cmd_id {
                        if pending_maint_cmds.len() >= 32 {
                            pending_maint_cmds.clear();
                        }
                        pending_maint_cmds.insert(id, (action, true));
                    } else {
                        if action.action == MAINT_ACTION_SET_OIL_MONITOR_MODE {
                            let prev_flexible = action.value_u8 != 2;
                            engine.handle_input(
                                KodoInput::OilMonitorModeReverted(prev_flexible),
                                elapsed_s,
                            );
                            let _ = storage.set_maintenance_schedules(
                                engine.vehicle_telemetry().maint_schedules,
                            );
                        }
                        if !rev_hw {
                            engine.set_status_notice_for("Mazda HAL unavailable", 3.0);
                        }
                    }
                }
                KodoAction::MaintenanceSchedulesUpdated(sched) => {
                    let _ = storage.set_maintenance_schedules(sched);
                    maybe_sync_maint_cluster_plan(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        &engine,
                        rev_hw,
                        last_ignition,
                        last_speed_kph_x10,
                        last_vehicle_gear,
                        &mut pending_maint_cmds,
                        &mut last_synced_maint_plan,
                    );
                }
                KodoAction::RequestDeepSleep => {
                    if !engine.frame().awake && !rev_hw {
                        let _ = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::SetScreenOff { off: true },
                        );
                    }
                }
                KodoAction::DismissFirstBootNotice | KodoAction::DismissLifecycleFailure => {}
            }
        }

        if live_fm
            && let Some(request) = native_fm.update(
                &mut engine,
                &mut subsys,
                audio_selection,
                fm_frequency,
                now_ms,
            )
        {
            match mzd.hello() {
                Some(hello) if hello.has_tuner => {
                    let id =
                        send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, request.command());
                    native_fm.dispatched(id, now_ms, &mut engine);
                }
                Some(_) if matches!(request, fm::Request::Media { .. }) => {
                    native_fm.complete_without_tuner();
                }
                _ => {
                    gl_warn!("FM_UNAVAILABLE request={request:?}");
                    native_fm.dispatched(None, now_ms, &mut engine);
                }
            }
        }

        // Sync Volume HUD hold state with `mzdd` (keeps Nav/Voice/Call latched during ~3 s HUD)
        // and sync Bose Ch-0 LEFT hold with `cprxd` (80 ms release tail after `SetVolumeHudHold(false)`
        // so Bose drops `0x0187` BEFORE `cprxd` crossfades Music back onto Ch 0 LEFT!).
        let ef_vol = engine.frame();
        let hud_hold = ef_vol.vol_phase != VolHudPhase::Hidden;
        let nav_hud_hold = hud_hold
            && (ef_vol.vol_stream == KodoAudioStream::Nav
                || engine.latched_vol_stream() == Some(KodoAudioStream::Nav));
        if hud_hold != last_hud_hold {
            last_hud_hold = hud_hold;
            let _ = send_hal_cmd_tracked(
                &mut mzd,
                &mut hal_ack_tracker,
                HalCommand::SetVolumeHudHold { active: hud_hold },
            );
        }
        subsys.sync_nav_hud_hold(nav_hud_hold, now_ms);

        // Wave 22C: Edge-triggered hardware LVDS PWM scale sync (`28%/65%` Boot Veil -> `100%`
        // over `320 ms` on CarPlay/Home/modal exit; `28<->65%` over `250 ms` on live night flip;
        // `100%` instant `0 ms` on Reverse; `0` messages emitted in steady state).
        if let Some(cmd) = backlight_scale.sync_for_frame(engine.frame(), rev_hw, last_night) {
            let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, cmd);
        }

        if let Some(ref mut cb) = continuity_bridge {
            while let Some(cmd) = subsys.outbox_continuity.pop_front() {
                if cb.send_command(now_ms, cmd) {
                    subsys.on_continuity_disconnected(now_ms, &mut engine, elapsed_s);
                }
            }
        }
        if let Some(ref mut ap) = audio_player {
            for acmd in ap.drain_hal_commands() {
                // A background USB worker can finish resuming after the FM tab was
                // selected. Its stale focus request must not cancel the new tune.
                if live_fm
                    && engine.frame().audio_source == AudioSource::Fm
                    && matches!(
                        acmd,
                        HalCommand::SetAudioFocus {
                            stream: MzdAudioStream::Media,
                            active: true
                        }
                    )
                {
                    continue;
                }
                let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, acmd);
            }
        }
        while let Some(cmd) = subsys.outbox_hal.pop_front() {
            if let HalCommand::SeekRadio { up } = cmd
                && live_fm
            {
                native_fm.seek(up, &mut engine);
                continue;
            }
            let _ = send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, cmd);
        }

        let warn_sig = (
            engine.frame().warnings.active_mask,
            matches!(
                engine.frame().confirm_active,
                Some(ConfirmKind::CriticalWarning { .. })
            ),
        );
        if warn_sig != last_warnings_log_sig {
            last_warnings_log_sig = warn_sig;
            gl_log!(
                "MZD_VEHICLE_WARNINGS: active={} mask=0x{:x} critical_modal={}",
                engine.frame().warnings.count(),
                warn_sig.0,
                warn_sig.1,
            );
        }

        // Re-sync live CarPlay HID/RT-touch focus right after `engine.step()` + `KodoAction`
        // dispatch (before `drmModePageFlip` blocks) so CarPlay entry/exit arms or disarms
        // `gl-input-rt` immediately with zero 16.6 ms stale-mode window.
        let carplay_live_post = subsys.modes.carplay_connected();
        let modal_overlay_post = !rev_hw
            && (engine.frame().confirm_active.is_some()
                || !matches!(engine.frame().lifecycle_op_visible, LifecycleOpState::Idle));
        in_live_carplay = !rev_hw
            && !modal_overlay_post
            && engine.frame().screen == Screen::CarPlay
            && carplay_live_post
            && !screen_off;
        sync_carplay_hid_live(
            in_live_carplay,
            &mut carplay_hid,
            &mut multitouch,
            input_bridge.as_ref(),
            &hid_sender,
            &ui_rec,
        );

        // 5k. Update SHM fallback camera texture if DMABUF inactive, Auto Pearl/Night right-edge luma,
        //     Offline Maps viewport, and present at locked 60 Hz VSYNC.
        let screen_now = engine.frame().screen;
        let cam_visible = rev_hw || screen_now == Screen::Reverse;
        // Retain active camera DMABUF strictly until Frame 0 of Reverse exit captures its 1-shot
        // Kawase snapshot into `fbo_blur_b` (releasing on Frame 1 so `mzd-cam` stays warm even
        // across rare > 3 s `HoldingCarPlay` IDR waits!).
        let exit_blur_captured = match backend {
            Some(DisplayBackend::KodoGles(ref host)) => host.has_captured_reverse_exit_blur(),
            _ => false,
        };
        let keep_cam_for_exit_blur = !cam_visible
            && engine.frame().reverse_exit_phase != ReverseExitPhase::Idle
            && !exit_blur_captured;
        if !cam_visible && !keep_cam_for_exit_blur {
            if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                host.release_active_camera_dmabufs(camera_ipc.as_ref());
            }
            last_cam_ipc_sig = None;
        }
        if cam_dmabuf_live {
            if !cam_visible && !keep_cam_for_exit_blur {
                cam_has_frame = false;
                last_reverse_edge_luma = None;
            } else if cam_visible && !cam_locked {
                if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                    host.release_active_camera_dmabufs(camera_ipc.as_ref());
                }
                cam_has_frame = false;
                last_reverse_edge_luma = None;
            } else if cam_visible {
                cam_has_frame = true;
            }
        } else if !cam_locked {
            if cam_has_frame && !keep_cam_for_exit_blur {
                if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                    host.clear_camera_to_black();
                }
                cam_has_frame = false;
            }
            last_cam_seq = 0;
            last_reverse_edge_luma = None;
        } else if cam_visible
            && let Some(r) = cam_reader.as_ref()
            && let Some(hdr) = cam_hdr
            && hdr.frame_seq != last_cam_seq
        {
            if hdr.pixel_format() == Some(ShmPixelFormat::PingPongRgb565) {
                let uploaded = match backend {
                    Some(DisplayBackend::KodoGles(ref mut host)) => {
                        r.with_rgb565_slot_if_active(|w, h, bytes| {
                            last_reverse_edge_luma = sample_rgb565_right_edge_luma(w, h, bytes);
                            host.upload_camera_rgb565(w, h, bytes);
                        })
                    }
                    Some(DisplayBackend::CpuDrm(_)) => {
                        if cam_buf.len() < SCREEN_W * SCREEN_H {
                            cam_buf.resize(SCREEN_W * SCREEN_H, 0);
                        }
                        r.with_rgb565_slot_if_active(|w, h, bytes| {
                            last_reverse_edge_luma = sample_rgb565_right_edge_luma(w, h, bytes);
                            rgb565_to_bgra8888_nearest(w, h, bytes, &mut cam_buf);
                        })
                    }
                    None => None,
                };
                if let Some(seq) = uploaded {
                    last_cam_seq = seq;
                    cam_has_frame = true;
                }
            } else {
                if cam_buf.len() < SCREEN_W * SCREEN_H {
                    cam_buf.resize(SCREEN_W * SCREEN_H, 0);
                }
                if let Some(seq) = r.copy_frame_if_active(&mut cam_buf) {
                    last_cam_seq = seq;
                    last_reverse_edge_luma =
                        sample_bgra_right_edge_luma(&cam_buf, SCREEN_W, SCREEN_H);
                    if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                        host.upload_camera_bgra(&cam_buf);
                    }
                    cam_has_frame = true;
                }
            }
        }

        let desired_edge_luma = if screen_now == Screen::Reverse && cam_locked {
            last_reverse_edge_luma
        } else if screen_now == Screen::CarPlay {
            last_carplay_edge_luma
        } else {
            None
        };
        let edge_changed = !pushed_edge_luma_init
            || match (last_pushed_edge_luma, desired_edge_luma) {
                (Some(a), Some(b)) => a.abs_diff(b) >= 2,
                (a, b) => a != b,
            };
        if edge_changed {
            pushed_edge_luma_init = true;
            last_pushed_edge_luma = desired_edge_luma;
            engine.handle_input(KodoInput::RightEdgeLuma(desired_edge_luma), elapsed_s);
        }

        if last_presented_screen != Some(screen_now) {
            gl_log!(
                "UI_SCREEN: {:?} -> {:?} (carplay_live={carplay_live} rev_hw={rev_hw})",
                last_presented_screen,
                screen_now
            );
            ui_rec.emit(FlightEvent::UiState {
                view: screen_label(screen_now).into(),
                reason: if rev_hw {
                    "reverse"
                } else if in_live_carplay {
                    "carplay"
                } else {
                    "nav"
                }
                .into(),
            });
            last_presented_screen = Some(screen_now);
        }

        // 1 Hz clock, USB library sync, and debounced `$MZD_GUEST_DIR` flush.
        let sec = elapsed_s as u64;
        if sec != last_1hz_sec {
            last_1hz_sec = sec;
            if boot_bt_cache.should_expire_grace(boot_t.elapsed(), carplay_live) {
                bt_devices.clear();
                engine.set_paired_devices(&[]);
                let _ = storage.clear_cached_paired_devices();
            }
            clock_sync.sync_if_needed(now_ms);
            let unix_s = clock_sync.display_unix_secs(now_ms).unwrap_or_else(|| {
                SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_secs() as i64)
                    .unwrap_or(0)
            });
            let tz = TimezoneChoice::from_iana(&storage.settings().timezone);
            let clk = format_local_clock_and_date(unix_s, tz);
            engine.handle_input(
                KodoInput::ClockSync {
                    hour_24: clk.hour_24,
                    minute: clk.minute,
                    date_label: clk.date_label,
                    clock_valid: clk.valid,
                    outside_temp_f: None,
                },
                elapsed_s,
            );
            let utc_day_now = (clk.valid && unix_s > 0).then_some((unix_s / 86_400) as u32);
            if utc_day_now != last_utc_day {
                last_utc_day = utc_day_now;
                engine.handle_input(KodoInput::UtcDayUpdated(last_utc_day), elapsed_s);
                if last_utc_day.is_some() {
                    maybe_sync_maint_cluster_plan(
                        &mut mzd,
                        &mut hal_ack_tracker,
                        &engine,
                        rev_hw,
                        last_ignition,
                        last_speed_kph_x10,
                        last_vehicle_gear,
                        &mut pending_maint_cmds,
                        &mut last_synced_maint_plan,
                    );
                }
            }
            if let Some((usb_st, tracks)) = media::cached_usb_kodo_snapshot(&mut last_usb_gen) {
                engine.set_usb_tracks(usb_st, &tracks);
            }
            if let Some(ref mut flusher) = async_storage {
                // Lock-free O(1) fast check; handles both fresh dirty writes AND automatic retry
                // after a transient early-boot failure (e.g. EROFS before `p4 remount,rw`).
                let _ = flusher.enqueue_dirty(&mut storage);
            } else if storage.is_dirty() {
                match storage.flush() {
                    Ok(true) => {
                        let _ = send_hal_cmd_tracked(
                            &mut mzd,
                            &mut hal_ack_tracker,
                            HalCommand::SyncGuestStorage,
                        );
                    }
                    Ok(false) => {}
                    Err(e) => {
                        gl_warn!("GREENLIGHT_GUEST_STORAGE_FLUSH_ERR: {e}");
                    }
                }
            }
            if let Ok(mut st) = hw_status.try_lock() {
                st.vpu_coda_ok = video_ipc
                    .as_ref()
                    .is_some_and(PacedDmabufClient::is_connected);
                if mzd.is_connected() {
                    st.vip_acks = st.vip_acks.saturating_add(1);
                }
            }
        }

        if async_storage
            .as_mut()
            .is_some_and(AsyncGuestStorageFlusher::take_sync_ready)
        {
            let _ =
                send_hal_cmd_tracked(&mut mzd, &mut hal_ack_tracker, HalCommand::SyncGuestStorage);
        }

        let map_frame = if let Some(ref mut rt) = map_rt {
            rt.poll_loader(&mut engine, elapsed_s);
            rt.sync_carplay_tbt_owner(subsys.is_carplay_tbt_active(), &mut engine, elapsed_s);
            rt.prepare_viewport_frame(&engine)
        } else {
            None
        };

        let ui_wake_fd = input_bridge.as_ref().map(RealtimeInputBridge::wake_raw_fd);
        let video_ipc_fd = video_ipc.as_ref().and_then(PacedDmabufClient::raw_fd);
        let camera_ipc_fd = camera_ipc.as_ref().and_then(PacedDmabufClient::raw_fd);
        let continuity_fd = continuity_bridge
            .as_ref()
            .and_then(ContinuityIpcBridge::raw_fd);

        // Account for dropped pending DMABUF arrivals unconditionally (including ticks where a
        // non-blocking CarPlay flip is in flight or parked idle).
        if !in_live_carplay || !(dmabuf_live || shm_carplay_live) {
            telemetry.cp_vid_tracker.reset_stream_gap();
        } else {
            for _ in 0..dmabuf_dropped_this_tick {
                telemetry.cp_vid_tracker.record_arrival(true);
            }
        }

        if drm_yield != DrmYieldTracker::Owned {
            // DRM master cooperatively yielded to `mzdd` / `mzd-vm`; poll gently until failover clears.
            demand_flip.on_drm_yield();
            mzd.wait_readable_with_extra(16, ui_wake_fd);
        } else {
            let mut enter_demand_poll: Option<Option<RawFd>> = None;
            let mut needs_settle_before_sync_swap = false;
            // Flush any stale pre-take DMABUF frames buffered while `should_skip_bg_carplay_bind()`
            // was active on the rising edge of `AwaitingPostIdrReveal`, so neither Step 6 nor the
            // next tick's Step 5e can pop a pre-take frame at `waited_ms = 0`.
            if !was_awaiting_post_idr_pre_input && subsys.is_awaiting_post_idr_reveal() {
                if let Some(DisplayBackend::KodoGles(ref mut host)) = backend {
                    let flushed = host.discard_pending_dmabufs(video_ipc.as_ref());
                    if flushed > 0 {
                        gl_log!("CARPLAY_POST_IDR_REVEAL: flushed_stale_dmabufs={flushed}");
                    }
                }
                demand_flip.clear_pending_present_rx();
            }

            if let Some(DisplayBackend::KodoGles(ref host)) = backend {
                let ef = engine.frame();
                let in_transition = frame_in_transition(ef, prev_set_scroll_sample);
                let demand_eligible = is_demand_carplay_eligible(
                    host.is_demand_carplay_host_ready(),
                    rev_hw,
                    in_live_carplay,
                    video_ipc_fd.is_some(),
                    telemetry.guest_warmed_emitted,
                    in_transition,
                    ef,
                );
                if !demand_eligible && demand_flip.is_in_flight() {
                    needs_settle_before_sync_swap = true;
                }
            }
            if needs_settle_before_sync_swap {
                telemetry.settle_in_flight_blocking(
                    &mut demand_flip,
                    &mut backend,
                    &engine,
                    rev_hw,
                    video_ipc.as_ref(),
                    camera_ipc.as_ref(),
                    mzd.run_dir(),
                );
                demand_flip.on_leave_demand_mode();
                // Bind any Reverse camera or CarPlay DMABUF that waited while the flip settled.
                if !demand_flip.is_in_flight()
                    && let Some(DisplayBackend::KodoGles(ref mut host)) = backend
                    && !host.is_flip_pending()
                {
                    if (rev_hw || engine.frame().screen == Screen::Reverse) && camera_ipc.is_some()
                    {
                        let _ = host.bind_pending_camera_dmabuf(camera_ipc.as_ref());
                    }
                    if bound_dmabuf_idx.is_none()
                        && let Some(idx) = host.bind_pending_dmabuf(
                            video_ipc.as_ref(),
                            subsys.is_awaiting_post_idr_reveal()
                                || engine.frame().screen == Screen::CarPlay,
                        )
                    {
                        bound_dmabuf_idx = Some(idx);
                        bound_present_rx_us = demand_flip.take_present_rx();
                        carplay_video_frame_gen = carplay_video_frame_gen.wrapping_add(1);
                        let _ = subsys.on_carplay_video_frame(
                            carplay_video_frame_gen,
                            now_ms,
                            &mut engine,
                            elapsed_s,
                        );
                    }
                }
            }

            match &mut backend {
                Some(DisplayBackend::KodoGles(host)) => {
                    let ef = engine.frame();
                    let in_transition = frame_in_transition(ef, prev_set_scroll_sample);
                    prev_set_scroll_sample = (ef.set_scroll_y, ef.cat_x, ef.row_screen_y);
                    let demand_eligible = is_demand_carplay_eligible(
                        host.is_demand_carplay_host_ready(),
                        rev_hw,
                        in_live_carplay,
                        video_ipc_fd.is_some(),
                        telemetry.guest_warmed_emitted,
                        in_transition,
                        ef,
                    );
                    let direct_overlay_eligible = is_direct_overlay_carplay_eligible(
                        demand_eligible,
                        host.is_direct_overlay_carplay_ready(),
                        ef,
                    );
                    let scrim_dirty = demand_flip.scrim_dirty(ef.night_scrim_alpha);

                    if demand_eligible {
                        if demand_flip.is_in_flight() || host.is_flip_pending() {
                            // Asynchronous CarPlay flip in flight: wait on `drm_fd` + IPC/input
                            // without blocking or submitting a duplicate flip.
                            enter_demand_poll = Some(host.drm_fd());
                        } else {
                            let mut submitted_direct = false;
                            if direct_overlay_eligible && host.has_pending_dmabuf() {
                                // Zero-GPU `DP-FG` atomic `NV12` scanout: bypass GC2000 & EGL
                                // completely (`0` draw calls, `0` fence wait -> ~8.5 ms VSync floor!).
                                let flip_t0 = Instant::now();
                                let rendered_scrim = ef.night_scrim_alpha;
                                let direct_rx_us = bound_present_rx_us
                                    .take()
                                    .or_else(|| demand_flip.take_present_rx());
                                match host.begin_direct_overlay_carplay_flip(
                                    &engine,
                                    rev_hw,
                                    video_ipc.as_ref(),
                                    camera_ipc.as_ref(),
                                ) {
                                    Ok(Some((slot_idx, KodoFlipSubmit::Completed(metrics)))) => {
                                        submitted_direct = true;
                                        let was_idle_parked =
                                            demand_flip.on_demand_flip_completed(rendered_scrim);
                                        let done_us = mono_now_us();
                                        let frame_us = flip_t0.elapsed().as_micros() as u64;
                                        telemetry.record_completed_gles(
                                            host,
                                            metrics,
                                            CompletedGlesFrameMeta {
                                                flip_t0,
                                                frame_us,
                                                screen_now,
                                                in_live_carplay,
                                                rev_hw,
                                                in_transition,
                                                bound_dmabuf_idx: Some(slot_idx),
                                                proj_frame_updated,
                                                demand_driven: true,
                                                direct_overlay: true,
                                                was_idle_parked,
                                                present_rx_us: direct_rx_us,
                                                submit_done_us: Some(done_us),
                                            },
                                            mzd.run_dir(),
                                        );
                                    }
                                    Ok(Some((slot_idx, KodoFlipSubmit::Pending(pending)))) => {
                                        submitted_direct = true;
                                        demand_flip.on_demand_flip_pending(
                                            rendered_scrim,
                                            |was_idle_parked| InFlightDemandFlip {
                                                pending,
                                                bound_dmabuf_idx: Some(slot_idx),
                                                present_rx_us: direct_rx_us,
                                                submit_done_us: mono_now_us(),
                                                direct_overlay: true,
                                                was_idle_parked,
                                                in_transition,
                                                screen_at_submit: screen_now,
                                                in_live_carplay_at_submit: in_live_carplay,
                                                rev_hw_at_submit: rev_hw,
                                                timeout_logged: false,
                                            },
                                        );
                                        enter_demand_poll = Some(host.drm_fd());
                                    }
                                    Ok(None) | Err(_) => {
                                        // Seamless fail-safe fallback to GLES2 on this exact frame!
                                        bound_present_rx_us = direct_rx_us;
                                    }
                                }
                            }
                            if !submitted_direct {
                                if bound_dmabuf_idx.is_none()
                                    && let Some(idx) = host.bind_pending_dmabuf(
                                        video_ipc.as_ref(),
                                        subsys.is_awaiting_post_idr_reveal()
                                            || engine.frame().screen == Screen::CarPlay,
                                    )
                                {
                                    bound_dmabuf_idx = Some(idx);
                                    if bound_present_rx_us.is_none() {
                                        bound_present_rx_us = demand_flip.take_present_rx();
                                    }
                                }
                                let needs_present = !demand_flip.is_settled_rendered()
                                    || bound_dmabuf_idx.is_some()
                                    || scrim_dirty
                                    || (!direct_overlay_eligible
                                        && host.is_direct_overlay_active());
                                if needs_present {
                                    let flip_t0 = Instant::now();
                                    let rendered_scrim = ef.night_scrim_alpha;
                                    match host.render_and_begin_flip_with_camera(
                                        &engine,
                                        rev_hw,
                                        video_ipc.as_ref(),
                                        camera_ipc.as_ref(),
                                        map_frame,
                                    ) {
                                        Ok(KodoFlipSubmit::Completed(metrics)) => {
                                            let was_idle_parked = demand_flip
                                                .on_demand_flip_completed(rendered_scrim);
                                            let done_us = mono_now_us();
                                            let frame_us = flip_t0.elapsed().as_micros() as u64;
                                            telemetry.record_completed_gles(
                                                host,
                                                metrics,
                                                CompletedGlesFrameMeta {
                                                    flip_t0,
                                                    frame_us,
                                                    screen_now,
                                                    in_live_carplay,
                                                    rev_hw,
                                                    in_transition,
                                                    bound_dmabuf_idx,
                                                    proj_frame_updated,
                                                    demand_driven: true,
                                                    direct_overlay: false,
                                                    was_idle_parked,
                                                    present_rx_us: bound_present_rx_us,
                                                    submit_done_us: Some(done_us),
                                                },
                                                mzd.run_dir(),
                                            );
                                        }
                                        Ok(KodoFlipSubmit::Pending(pending)) => {
                                            demand_flip.on_demand_flip_pending(
                                                rendered_scrim,
                                                |was_idle_parked| InFlightDemandFlip {
                                                    pending,
                                                    bound_dmabuf_idx,
                                                    present_rx_us: bound_present_rx_us,
                                                    submit_done_us: mono_now_us(),
                                                    direct_overlay: false,
                                                    was_idle_parked,
                                                    in_transition,
                                                    screen_at_submit: screen_now,
                                                    in_live_carplay_at_submit: in_live_carplay,
                                                    rev_hw_at_submit: rev_hw,
                                                    timeout_logged: false,
                                                },
                                            );
                                            enter_demand_poll = Some(host.drm_fd());
                                        }
                                        Err(e) => {
                                            gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                                            thread::sleep(Duration::from_millis(2));
                                        }
                                    }
                                } else if !host.has_pending_dmabuf() {
                                    // Settled crisp CarPlay frame already on glass with CRTC flip
                                    // slot OPEN: park in unified `poll()` so the next `video.sock`
                                    // `PRESENT` wakes in `< 0.1 ms` and lands on `V_{N+1}`!
                                    demand_flip.mark_parked_idle();
                                    telemetry.fps_tracker.note_demand_idle();
                                    enter_demand_poll = Some(None);
                                }
                            }
                        }
                    } else {
                        // Exiting demand/direct-overlay CarPlay into GLES2 (Volume HUD, Reverse,
                        // Home, modal, or transition): bind any deferred pending CarPlay DMABUF
                        // first so Frame 0 composites against the freshest frame, then atomically
                        // flip Primary + disable DP-FG in one tear-free commit!
                        let rendered_scrim = ef.night_scrim_alpha;
                        if bound_dmabuf_idx.is_none()
                            && let Some(idx) = host.bind_pending_dmabuf(
                                video_ipc.as_ref(),
                                subsys.is_awaiting_post_idr_reveal()
                                    || engine.frame().screen == Screen::CarPlay,
                            )
                        {
                            bound_dmabuf_idx = Some(idx);
                            let _ = demand_flip.take_present_rx();
                            carplay_video_frame_gen = carplay_video_frame_gen.wrapping_add(1);
                            let _ = subsys.on_carplay_video_frame(
                                carplay_video_frame_gen,
                                now_ms,
                                &mut engine,
                                elapsed_s,
                            );
                        }
                        let flip_t0 = Instant::now();
                        match host.render_and_swap_with_camera(
                            &engine,
                            rev_hw,
                            video_ipc.as_ref(),
                            camera_ipc.as_ref(),
                            map_frame,
                        ) {
                            Ok(metrics) => {
                                let was_idle_parked =
                                    demand_flip.on_sync_swap_completed(rendered_scrim);
                                let frame_us = flip_t0.elapsed().as_micros() as u64;
                                telemetry.record_completed_gles(
                                    host,
                                    metrics,
                                    CompletedGlesFrameMeta {
                                        flip_t0,
                                        frame_us,
                                        screen_now,
                                        in_live_carplay,
                                        rev_hw,
                                        in_transition,
                                        bound_dmabuf_idx,
                                        proj_frame_updated,
                                        demand_driven: false,
                                        direct_overlay: false,
                                        was_idle_parked,
                                        present_rx_us: None,
                                        submit_done_us: None,
                                    },
                                    mzd.run_dir(),
                                );
                                // Under `mzd-vm` (`SimShm`), `swap_buffers()` does not block on LVDS VSync:
                                // pace cleanly to ~60 Hz via `mzd.wait_readable()` so input wakes in < 1 ms.
                                if !host.is_drm_kms() {
                                    let target = Duration::from_micros(15_500);
                                    let elapsed = now.elapsed();
                                    if elapsed < target {
                                        let rem_ms = (target - elapsed).as_millis().min(15) as i32;
                                        if rem_ms > 0 {
                                            mzd.wait_readable_with_extra(rem_ms, ui_wake_fd);
                                        }
                                    }
                                }
                            }
                            Err(e) => {
                                demand_flip.on_leave_demand_mode();
                                gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                                thread::sleep(Duration::from_millis(2));
                            }
                        }
                    }
                }
                Some(DisplayBackend::CpuDrm(cpu)) => {
                    let presented = cpu.present_frame(CpuPresentArgs {
                        engine: &engine,
                        rev_hw,
                        now_live_cp: in_live_carplay,
                        shm_carplay_live,
                        proj_frame_updated,
                        proj_buf: &proj_buf,
                        cam_live: cam_locked,
                        cam_buf: &cam_buf,
                        frame_start: now,
                    });
                    if presented {
                        if !telemetry.guest_warmed_emitted {
                            telemetry.guest_warmed_emitted = true;
                            emit_guest_warmed_once(
                                &waterfall,
                                mzd.run_dir(),
                                backend_tag,
                                boot_t.elapsed().as_millis(),
                            );
                        }
                        telemetry
                            .fps_tracker
                            .record_frame(0, 0, 0, false, false, false);
                        if !in_live_carplay || !shm_carplay_live {
                            telemetry.cp_vid_tracker.reset_stream_gap();
                        } else if proj_frame_updated && !rev_hw {
                            telemetry.cp_vid_tracker.record_present(mono_now_us());
                            waterfall.emit_stage(BootStage::FirstIdrOnGlass, Some("cpu_shm"));
                        }
                    }
                }
                None => {
                    mzd.wait_readable_with_extra(16, ui_wake_fd);
                }
            }

            if let Some(poll_drm_fd) = enter_demand_poll {
                let fds = [
                    poll_drm_fd.unwrap_or(-1),
                    video_ipc_fd.unwrap_or(-1),
                    camera_ipc_fd.unwrap_or(-1),
                    mzd.hal_raw_fd().unwrap_or(-1),
                    mzd.input_raw_fd().unwrap_or(-1),
                    ui_wake_fd.unwrap_or(-1),
                    continuity_fd.unwrap_or(-1),
                ];
                wait_for_demand_events(&fds, DEMAND_CARPLAY_POLL_TIMEOUT_MS);
            }
        }

        if let Some(rep) = telemetry.fps_tracker.evaluate(mono_now_ms()) {
            let cp_vid_suffix = telemetry
                .cp_vid_tracker
                .take_report(
                    mono_now_us(),
                    in_live_carplay && (dmabuf_live || shm_carplay_live),
                )
                .map(|v| v.format_log_suffix())
                .unwrap_or_default();
            match &backend {
                Some(DisplayBackend::KodoGles(_)) => {
                    if rep.missed_vsync > 0 || rep.anomaly {
                        gl_log!(
                            "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf={} overlay_frames={} kodo_gles2=true render_avg_us={} gpu_avg_us={} kawase_runs={} missed_vsync={} max_frame_ms={:.1} trans_max_ms={:.1}{}{})",
                            rep.fps,
                            screen_now,
                            carplay_live,
                            dmabuf_live,
                            telemetry.dmabuf_frames_presented,
                            rep.avg_render_us,
                            rep.avg_gpu_us,
                            rep.kawase_runs,
                            rep.missed_vsync,
                            rep.max_frame_us as f64 / 1000.0,
                            rep.transition_max_us as f64 / 1000.0,
                            if rep.anomaly { " anomaly=1" } else { "" },
                            cp_vid_suffix
                        );
                    } else {
                        gl_log!(
                            "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf={} overlay_frames={} kodo_gles2=true render_avg_us={} gpu_avg_us={} kawase_runs={} missed_vsync={}{})",
                            rep.fps,
                            screen_now,
                            carplay_live,
                            dmabuf_live,
                            telemetry.dmabuf_frames_presented,
                            rep.avg_render_us,
                            rep.avg_gpu_us,
                            rep.kawase_runs,
                            rep.missed_vsync,
                            cp_vid_suffix
                        );
                    }
                }
                Some(DisplayBackend::CpuDrm(_)) => {
                    gl_log!(
                        "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf=false overlay_frames=0 kodo_gles2=false{})",
                        rep.fps,
                        screen_now,
                        carplay_live,
                        cp_vid_suffix
                    );
                }
                None => {}
            }
        }
    }

    telemetry.settle_in_flight_blocking(
        &mut demand_flip,
        &mut backend,
        &engine,
        rev_hw,
        video_ipc.as_ref(),
        camera_ipc.as_ref(),
        mzd.run_dir(),
    );
    if let Err(e) = flush_guest_storage_barrier(&mut async_storage, &mut storage) {
        gl_warn!("MZD_GUEST_STORAGE_EXIT_FLUSH_ERR: {e}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_carplay::{ButtonRouterConfig, CommanderHomeMapping, FavoritesMapping};
    use std::path::PathBuf;

    fn tmp_storage(tag: &str) -> GuestStorage {
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = PathBuf::from(format!("/tmp/gl-sup-{tag}-{}-{ns}", std::process::id()));
        GuestStorage::open(dir, 1024 * 1024)
    }

    #[test]
    fn p1_1_volume_set_only_mutes_music_and_l1_consumed_inputs_are_skipped() {
        // (a) Adjusting Nav/Phone prompt volume must NOT emit HalCommand::SetMute!
        let (v_nav, m_nav) = volume_action_to_hal_cmds(KodoAudioStream::Nav, 50, false, 63, None);
        assert!(matches!(
            v_nav,
            HalCommand::SetVolume {
                stream: Some(MzdAudioStream::Nav),
                ..
            }
        ));
        assert!(m_nav.is_none(), "Nav volume must never emit SetMute");

        let (v_phone, m_phone) =
            volume_action_to_hal_cmds(KodoAudioStream::Phone, 40, false, 63, None);
        assert!(matches!(
            v_phone,
            HalCommand::SetVolume {
                stream: Some(MzdAudioStream::Call),
                ..
            }
        ));
        assert!(m_phone.is_none(), "Phone volume must never emit SetMute");

        // Touch-drag while Siri (`MzdAudioStream::Voice`) is latched preserves `Voice`!
        let (v_voice, m_voice) = volume_action_to_hal_cmds(
            KodoAudioStream::Phone,
            40,
            false,
            63,
            Some(MzdAudioStream::Voice),
        );
        assert!(matches!(
            v_voice,
            HalCommand::SetVolume {
                stream: Some(MzdAudioStream::Voice),
                ..
            }
        ));
        assert!(m_voice.is_none(), "Voice volume must never emit SetMute");

        let (_, m_music) = volume_action_to_hal_cmds(KodoAudioStream::Music, 40, true, 63, None);
        assert_eq!(m_music, Some(HalCommand::SetMute { muted: true }));

        // (b) Wake-consumed and stealth-dark inputs MUST be skipped by Guest
        assert!(should_skip_l1_input(INPUT_FLAG_WAKE_CONSUMED));
        assert!(should_skip_l1_input(INPUT_FLAG_STEALTH_DARK));
        assert!(!should_skip_l1_input(0));
    }

    #[test]
    fn p1_2_canonical_settings_dispatch_persist_and_never_clobber_auto_illumination() {
        let mut storage = tmp_storage("p12");
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut engine = KodoEngine::new_live();

        // Illumination: Night (1) -> Auto (0) persists "auto" and emits NightModePolicy::Auto.
        let (cmd_n, _) = apply_canonical_setting_change(
            CAT_DISPLAY,
            DISPLAY_ROW_ILLUMINATION,
            1,
            &mut storage,
            &mut subsys,
        );
        assert_eq!(
            cmd_n,
            Some(HalCommand::SetNightMode {
                mode: NightModePolicy::Night
            })
        );
        assert_eq!(storage.settings().night_mode, "night");

        let (cmd_a, _) = apply_canonical_setting_change(
            CAT_DISPLAY,
            DISPLAY_ROW_ILLUMINATION,
            0,
            &mut storage,
            &mut subsys,
        );
        assert_eq!(
            cmd_a,
            Some(HalCommand::SetNightMode {
                mode: NightModePolicy::Auto
            })
        );
        assert_eq!(storage.settings().night_mode, "auto");

        // Auto Screen-Off (index 3 -> 60s) & Wake For Nav (0 -> false)
        let (cmd_so, _) = apply_canonical_setting_change(
            CAT_DISPLAY,
            DISPLAY_ROW_AUTO_SCREEN_OFF,
            3,
            &mut storage,
            &mut subsys,
        );
        assert_eq!(
            cmd_so,
            Some(HalCommand::SetScreenOffTimeout {
                seconds: 60,
                wake_for_nav: Some(true),
            })
        );
        assert_eq!(storage.settings().screen_off_timeout_secs, 60);

        let (cmd_wn, _) = apply_canonical_setting_change(
            CAT_DISPLAY,
            DISPLAY_ROW_WAKE_FOR_NAV,
            0,
            &mut storage,
            &mut subsys,
        );
        assert_eq!(
            cmd_wn,
            Some(HalCommand::SetScreenOffTimeout {
                seconds: 60,
                wake_for_nav: Some(false),
            })
        );
        assert!(!storage.settings().wake_for_nav);

        // Audio Breath toggle persisted
        let (cmd_ab, _) = apply_canonical_setting_change(
            CAT_DISPLAY,
            DISPLAY_ROW_AUDIO_BREATH,
            0,
            &mut storage,
            &mut subsys,
        );
        assert!(cmd_ab.is_none());
        assert!(!storage.settings().audio_breath);

        // Timezone forces immediate clock refresh
        let (cmd_tz, force_clk) = apply_canonical_setting_change(
            CAT_DISPLAY,
            DISPLAY_ROW_TIMEZONE,
            3,
            &mut storage,
            &mut subsys,
        );
        assert!(cmd_tz.is_none());
        assert!(force_clk);
        assert_eq!(storage.settings().timezone, "America/Los_Angeles");

        // Commander Home cycle (2 = Short Home) updates ButtonRouter live & persists
        let (cmd_ch, _) = apply_canonical_setting_change(
            CAT_CARPLAY,
            CARPLAY_ROW_COMMANDER_HOME,
            2,
            &mut storage,
            &mut subsys,
        );
        assert!(cmd_ch.is_none());
        assert_eq!(
            subsys.buttons.config().home_mapping,
            CommanderHomeMapping::ShortExitsToGreenlight
        );
        assert_eq!(
            subsys.buttons.config().favorites_mapping,
            FavoritesMapping::NativeFavorites
        );
        assert_eq!(storage.settings().commander_home, "short");

        // Startup hydration cleanly restores all canonical rows back into KodoEngine & ButtonRouter
        let mut fresh_subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        hydrate_kodo_and_subsys_from_settings(storage.settings(), &mut engine, &mut fresh_subsys);
        assert_eq!(
            fresh_subsys.buttons.config().home_mapping,
            CommanderHomeMapping::ShortExitsToGreenlight
        );

        let _ = std::fs::remove_dir_all(storage.dir());
    }

    #[test]
    fn p1_1_yield_drm_master_waits_for_ack_and_failover_then_claims_drm_master() {
        use mzd_protocol::{
            AckStatus, HAL_SOCK_FILE, HalAck, HalServer, STATE_SHM_FILE, StateShmWriter,
        };

        let t0 = Instant::now();
        let mut tracker = DrmYieldTracker::default();
        let snap_rev_no_fo = StateSnapshot {
            flags: MzdFlags::REVERSE_ACTIVE,
            ..Default::default()
        };
        let snap_rev_fo = StateSnapshot {
            flags: MzdFlags::REVERSE_ACTIVE | MzdFlags::DRM_FAILOVER,
            ..Default::default()
        };
        let snap_clear = StateSnapshot::default();

        // 1. Right after EvtYieldDrmMaster(Reverse) + sending CmdDrmYielded(id=7), state.shm still
        //    has DRM_FAILOVER == 0 for 16 ms: tracker MUST NOT reclaim prematurely!
        tracker.begin_yield(DrmYieldReason::Reverse, Some(7), t0);
        assert!(
            !tracker.poll_ready_to_reclaim(&snap_rev_no_fo, t0 + Duration::from_millis(16)),
            "must wait for DrmYielded Ack / DRM_FAILOVER transition instead of racing at +16 ms"
        );
        assert!(
            !tracker.poll_ready_to_reclaim(&snap_clear, t0 + Duration::from_millis(16)),
            "must wait for DrmYielded Ack even if Reverse dropped before Ack arrived"
        );

        // 2. mzdd Acks CmdDrmYielded(7) and enters DRM_FAILOVER = 1: must stay yielded!
        tracker.on_hal_ack(7, &snap_rev_fo, t0 + Duration::from_millis(20));
        assert!(!tracker.poll_ready_to_reclaim(&snap_rev_fo, t0 + Duration::from_millis(100)));
        assert!(!tracker.poll_ready_to_reclaim(&snap_rev_no_fo, t0 + Duration::from_millis(120)));

        // 3. Reverse clears & DRM_FAILOVER returns to 0 -> ready to reclaim!
        assert!(tracker.poll_ready_to_reclaim(&snap_clear, t0 + Duration::from_millis(150)));
        tracker.mark_reclaimed();
        assert!(!tracker.poll_ready_to_reclaim(&snap_clear, t0 + Duration::from_millis(160)));

        // 4. Recovery yield waits settle grace even if DRM_FAILOVER == 0 right when Ack arrives,
        //    then latches saw_failover once DRM_FAILOVER flips to 1 and reclaims when 0 again.
        tracker.begin_yield(DrmYieldReason::Recovery, Some(9), t0);
        tracker.on_hal_ack(9, &snap_clear, t0 + Duration::from_millis(10));
        assert!(!tracker.poll_ready_to_reclaim(&snap_clear, t0 + Duration::from_millis(50)));
        assert!(!tracker.poll_ready_to_reclaim(&snap_rev_fo, t0 + Duration::from_millis(80)));
        assert!(tracker.poll_ready_to_reclaim(&snap_clear, t0 + Duration::from_millis(120)));

        // 5. End-to-end HalServer wire sequence: DrmYielded -> ClaimDrmMaster -> GuestReady
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = PathBuf::from(format!("/tmp/gl-yield-seq-{}-{ns}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut shm_w = StateShmWriter::create(&dir.join(STATE_SHM_FILE), &snap_rev_no_fo).unwrap();
        let hal_srv = HalServer::bind(&dir.join(HAL_SOCK_FILE)).unwrap();

        let srv = thread::spawn(move || {
            let mut order = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(2);
            let mut conn = None;
            while Instant::now() < deadline && order.len() < 3 {
                if conn.is_none()
                    && let Ok(Some(c)) = hal_srv.accept_nonblocking()
                {
                    conn = Some(c);
                }
                if let Some(ref mut c) = conn
                    && let Ok(Some(HalFrame::Command { id, cmd, .. })) = c.try_recv()
                {
                    match cmd {
                        HalCommand::DrmYielded => {
                            order.push("drm_yielded");
                            shm_w.publish(&snap_rev_fo);
                            let _ = c.send_ack(
                                id,
                                HalAck {
                                    status: AckStatus::Ok,
                                    detail: "yielded".into(),
                                    persisted: false,
                                },
                            );
                        }
                        HalCommand::ClaimDrmMaster => {
                            order.push("claim_drm_master");
                            shm_w.publish(&snap_clear);
                            let _ = c.send_ack(
                                id,
                                HalAck {
                                    status: AckStatus::Ok,
                                    detail: "claimed".into(),
                                    persisted: false,
                                },
                            );
                        }
                        HalCommand::GuestReady { caps } => {
                            assert_eq!(
                                caps,
                                GUEST_CAP_REVERSE_RENDER
                                    | GUEST_CAP_BOOT_UI
                                    | GUEST_CAP_EXTENDED_TELEMETRY
                            );
                            order.push("guest_ready");
                            let _ = c.send_ack(
                                id,
                                HalAck {
                                    status: AckStatus::Ok,
                                    detail: "ready".into(),
                                    persisted: false,
                                },
                            );
                        }
                        _ => {}
                    }
                }
                thread::sleep(Duration::from_millis(2));
            }
            order
        });

        let mut client = MzdGuestClient::new(&dir);
        assert!(client.connect_with_wait(Duration::from_secs(1)));
        let yid = client.send_cmd_ack(HalCommand::DrmYielded).unwrap();
        let mut ytrack = DrmYieldTracker::default();
        ytrack.begin_yield(DrmYieldReason::Reverse, Some(yid), Instant::now());

        let mut frames = Vec::new();
        let deadline = Instant::now() + Duration::from_millis(500);
        while Instant::now() < deadline {
            client.drain_hal(&mut frames);
            let s = client.read_state();
            for f in frames.drain(..) {
                if let HalFrame::Ack { id, .. } = f {
                    ytrack.on_hal_ack(id, &s, Instant::now());
                }
            }
            if matches!(
                ytrack,
                DrmYieldTracker::YieldedToLayer1 {
                    saw_failover: true,
                    ..
                }
            ) {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert!(!ytrack.poll_ready_to_reclaim(&client.read_state(), Instant::now()));
        assert!(ytrack.poll_ready_to_reclaim(&snap_clear, Instant::now()));
        assert!(client.claim_drm_master(Duration::from_millis(500)));
        assert!(!client.read_state().is_drm_failover());
        assert!(
            client
                .send_cmd_ack(HalCommand::GuestReady {
                    caps: guest_ready_caps_for_display(true),
                })
                .is_some()
        );

        let order = srv.join().unwrap();
        assert_eq!(
            order,
            vec!["drm_yielded", "claim_drm_master", "guest_ready"]
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn p1_3_guest_ready_caps_fails_safe_without_display() {
        assert_eq!(
            guest_ready_caps_for_display(true),
            GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI | GUEST_CAP_EXTENDED_TELEMETRY
        );
        assert_eq!(guest_ready_caps_for_display(false), 0);
    }

    #[test]
    fn display_power_sync_wakes_on_acc_on_without_aborting_manual_sleep() {
        let mut snap = StateSnapshot {
            seq: 1,
            flags: MzdFlags::ACC_ON,
            ..Default::default()
        };
        let mut sync = DisplayPowerSync::from_initial_snapshot(&snap);
        assert!(!sync.initial_should_sleep());

        // 1. Manual Screen Off exhale while ACC stays ON: unrelated Display/Power updates MUST NOT
        //    abort sleep exhale or spuriously wake a manually blanked screen.
        assert!(!sync.on_screen_off_observed(false, &snap));
        assert_eq!(sync.on_power_event(true, false, &snap), (None, false));

        // Once Layer 1 latches SCREEN_OFF=1, unrelated Power ticks still MUST NOT wake.
        snap.flags |= MzdFlags::SCREEN_OFF;
        assert!(!sync.on_screen_off_observed(true, &snap));
        assert_eq!(sync.on_power_event(true, false, &snap), (None, false));

        // Wake-on-touch clears SCREEN_OFF (true -> false) -> wakes Kodo cleanly.
        snap.flags &= !MzdFlags::SCREEN_OFF;
        assert!(sync.on_screen_off_observed(false, &snap));

        // 2. ACC Off -> Sleep -> SCREEN_OFF=1 -> ACC On wakes immediately with zero touch!
        snap.flags &= !MzdFlags::ACC_ON;
        assert_eq!(
            sync.on_power_event(false, false, &snap),
            (Some(false), false)
        );
        snap.flags |= MzdFlags::SCREEN_OFF;
        assert!(!sync.on_screen_off_observed(true, &snap));

        // Case A: Layer 1 already cleared SCREEN_OFF in state.shm on ACC On ->
        // on_screen_off_observed wakes immediately and synchronizes last_power_awake=true
        // so the subsequent HalEvent::Power(acc_on=true) is a clean no-op.
        snap.flags = MzdFlags::ACC_ON;
        assert!(sync.on_screen_off_observed(false, &snap));
        assert!(sync.is_power_awake());
        assert_eq!(sync.on_power_event(true, false, &snap), (None, false));

        // Case B: Layer 1 still had SCREEN_OFF=1 when HalEvent::Power(acc_on=true) arrived ->
        // wakes Kodo AND emits defense-in-depth SetScreenOff(false).
        snap.flags = MzdFlags::SCREEN_OFF;
        assert_eq!(
            sync.on_power_event(false, false, &snap),
            (Some(false), false)
        );
        assert!(!sync.on_screen_off_observed(true, &snap));
        assert_eq!(sync.on_power_event(true, false, &snap), (Some(true), true));
        // Next tick observes Layer 1 clearing SCREEN_OFF after SetScreenOff(false).
        snap.flags = MzdFlags::ACC_ON;
        assert!(sync.on_screen_off_observed(false, &snap));

        // Case C: ACC Off -> ACC On mid-exhale (before SCREEN_OFF ever latches) still wakes!
        snap.flags = 0;
        assert_eq!(
            sync.on_power_event(false, false, &snap),
            (Some(false), false)
        );
        snap.flags = MzdFlags::ACC_ON;
        assert_eq!(sync.on_power_event(true, false, &snap), (Some(true), false));

        // 3. Startup while SCREEN_OFF or ACC Off starts asleep.
        let sleeping_snap = StateSnapshot {
            seq: 2,
            flags: MzdFlags::ACC_ON | MzdFlags::SCREEN_OFF,
            ..Default::default()
        };
        assert!(DisplayPowerSync::from_initial_snapshot(&sleeping_snap).initial_should_sleep());
    }

    #[test]
    fn v1_silicon_p1_pairing_baseline_detects_only_new_bt_device() {
        let existing = vec![BluetoothDevice {
            address: "aa:bb:cc:dd:ee:01".into(),
            name: "Bench iPhone".into(),
            connected: true,
            connecting: false,
        }];
        let baseline = snapshot_bt_devices(&existing);
        assert_eq!(
            connected_bt_mac(&existing),
            Some("aa:bb:cc:dd:ee:01".into())
        );

        // Same already-paired phone (even uppercase) MUST NOT trigger new-phone detection!
        let bouncing = vec![BluetoothDevice {
            address: "AA:BB:CC:DD:EE:01".into(),
            name: "Bench iPhone".into(),
            connected: true,
            connecting: false,
        }];
        assert!(!pairing_has_new_device(&baseline, &bouncing));

        // Brand-new paired phone triggers detection cleanly!
        let with_new = vec![
            bouncing[0].clone(),
            BluetoothDevice {
                address: "11:22:33:44:55:66".into(),
                name: "Passenger iPhone".into(),
                connected: false,
                connecting: false,
            },
        ];
        assert!(pairing_has_new_device(&baseline, &with_new));
    }

    #[test]
    fn reboot_stock_ack_error_notice_maps_ok_interlock_detail_and_try_mode() {
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::Ok, "", false),
            None
        );
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::Ok, "rebooting", true),
            None
        );
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::BlockedByInterlock, "", false),
            Some("Shift to Park to Reboot")
        );
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::BlockedByInterlock, "", true),
            Some("Shift to Park to return to Mazda Connect")
        );
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::BadRequest, "kexec helper missing", true),
            Some("kexec helper missing")
        );
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::Unsupported, "   ", false),
            Some("Reboot to Stock unavailable")
        );
        assert_eq!(
            reboot_stock_ack_error_notice(AckStatus::Unsupported, "", true),
            Some("Return to Mazda Connect unavailable")
        );
    }

    #[test]
    fn enter_boot_menu_ack_error_notice_maps_ok_interlock_and_detail() {
        assert_eq!(enter_boot_menu_ack_error_notice(AckStatus::Ok, ""), None);
        assert_eq!(
            enter_boot_menu_ack_error_notice(AckStatus::Ok, "entering boot menu"),
            None
        );
        assert_eq!(
            enter_boot_menu_ack_error_notice(AckStatus::BlockedByInterlock, ""),
            Some("Shift to Park for Boot Options")
        );
        assert_eq!(
            enter_boot_menu_ack_error_notice(AckStatus::BadRequest, "mzd-boot missing"),
            Some("mzd-boot missing")
        );
        assert_eq!(
            enter_boot_menu_ack_error_notice(AckStatus::Unsupported, "   "),
            Some("Boot Options unavailable")
        );
    }

    #[test]
    fn carplay_hid_single_frame_fling_commander_knobs_and_mid_touch_exit_over_unix_sock() {
        use std::os::unix::net::UnixDatagram;

        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = PathBuf::from(format!("/tmp/gl-cp-hid-e2e-{}-{ns}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("hid.sock");
        let rx = UnixDatagram::bind(&sock_path).unwrap();
        rx.set_read_timeout(Some(Duration::from_millis(50)))
            .unwrap();

        let drain_rx = |rx: &UnixDatagram| -> Vec<String> {
            let mut out = Vec::new();
            let mut buf = [0u8; 128];
            while let Ok(n) = rx.recv(&mut buf) {
                out.push(String::from_utf8_lossy(&buf[..n]).into_owned());
            }
            out
        };

        let hid_sender = CarPlayHidSender::open_at(sock_path);
        let ui_rec = FlightEmitter::new("test-cp-hid");
        let mut carplay_hid = CarPlayHidState::default();
        let mut multitouch = MultiTouchRouter::new();
        let mut touch_clock = TouchTimestampClock::new();
        let mut native_touch_down = false;
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut audio_player = UsbAudioPlayer::new();
        let mut engine = KodoEngine::new_live();

        // Enter live CarPlay foreground (SessionState + first real H.264 IDR frame)
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Test iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        let compute_live = |eng: &KodoEngine| eng.frame().screen == Screen::CarPlay;
        let mut in_live_carplay = compute_live(&engine);
        assert!(in_live_carplay);
        sync_carplay_hid_live(
            in_live_carplay,
            &mut carplay_hid,
            &mut multitouch,
            None,
            &hid_sender,
            &ui_rec,
        );

        let now = Instant::now();
        let frame_now_ms = 5_000u64;
        let elapsed_s = 5.0;

        // 1. Single-frame drain of 100 Hz LVDS fling (Down -> Move +10ms -> Move +20ms -> Up +30ms)
        //    with CONSTANT `frame_now_ms`: hardware `inp.ts_ms` MUST forward EVERY move + T 0!
        let fling_events = [
            MzdInputEvent::touch(1_000, 0, InputPhase::Down, 200, 240, 1),
            MzdInputEvent::touch(1_010, 0, InputPhase::Move, 260, 240, 2),
            MzdInputEvent::touch(1_020, 0, InputPhase::Move, 340, 240, 3),
            MzdInputEvent::touch(1_030, 0, InputPhase::Up, 420, 240, 4),
        ];
        for ev in fling_events {
            dispatch_mzd_input_event(
                ev,
                now,
                frame_now_ms,
                elapsed_s,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                Some(&mut audio_player),
                &mut engine,
                &compute_live,
            );
        }
        assert_eq!(
            drain_rx(&rx),
            vec![
                "T 1 200 240",
                "T 1 260 240",
                "T 1 340 240",
                "T 1 420 240",
                "T 0 420 240",
            ],
            "same-frame 100 Hz LVDS fling MUST NOT drop 2nd move"
        );
        assert!(hid_sender.logged_first_touch());

        // 2. Commander Rotary (+1, -2) + CommanderPush + Back + D-pad emit exact `K ...` datagrams!
        let commander_events = [
            MzdInputEvent::rotary(1_040, RotaryId::Commander, 1, 5),
            MzdInputEvent::rotary(1_050, RotaryId::Commander, -2, 6),
            MzdInputEvent::button(1_060, MzdCarKey::CommanderPush, true, 7),
            MzdInputEvent::button(1_070, MzdCarKey::CommanderPush, false, 8),
            MzdInputEvent::button(1_080, MzdCarKey::Back, true, 9),
            MzdInputEvent::button(1_090, MzdCarKey::Back, false, 10),
            MzdInputEvent::button(1_100, MzdCarKey::CommanderLeft, true, 11),
            MzdInputEvent::button(1_110, MzdCarKey::CommanderLeft, false, 12),
            MzdInputEvent::button(1_120, MzdCarKey::CommanderRight, true, 13),
            MzdInputEvent::button(1_130, MzdCarKey::CommanderRight, false, 14),
            MzdInputEvent::button(1_140, MzdCarKey::CommanderUp, true, 15),
            MzdInputEvent::button(1_150, MzdCarKey::CommanderUp, false, 16),
            MzdInputEvent::button(1_160, MzdCarKey::CommanderDown, true, 17),
            MzdInputEvent::button(1_170, MzdCarKey::CommanderDown, false, 18),
        ];
        let mut commander_rx = Vec::new();
        for ev in commander_events {
            dispatch_mzd_input_event(
                ev,
                now,
                frame_now_ms,
                elapsed_s,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                Some(&mut audio_player),
                &mut engine,
                &compute_live,
            );
            // Drain inline so Linux's default `net.unix.max_dgram_qlen = 10` never drops queued test datagrams.
            commander_rx.extend(drain_rx(&rx));
        }
        assert_eq!(
            commander_rx,
            vec![
                "K 0 0 0 0 0 1",
                "K 0 0 0 0 0 -1",
                "K 0 0 0 0 0 -1",
                "K 1 0 0 0 0 0",
                "K 0 0 0 0 0 0",
                "K 0 1 0 0 0 0",
                "K 0 0 0 0 0 0",
                "K 0 0 0 -127 0 0",
                "K 0 0 0 0 0 0",
                "K 0 0 0 127 0 0",
                "K 0 0 0 0 0 0",
                "K 0 0 0 0 -127 0",
                "K 0 0 0 0 0 0",
                "K 0 0 0 0 127 0",
                "K 0 0 0 0 0 0",
            ]
        );
        assert!(hid_sender.logged_first_key());

        // 3. Leaving live CarPlay mid-touch (e.g. pressing Music while finger is down!) MUST emit
        //    clean `T 0 x y` lift before resetting `multitouch` so cprxd never sees a stuck touch!
        dispatch_mzd_input_event(
            MzdInputEvent::touch(1_200, 0, InputPhase::Down, 310, 220, 19),
            now,
            frame_now_ms,
            elapsed_s,
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            None,
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            Some(&mut audio_player),
            &mut engine,
            &compute_live,
        );
        assert!(multitouch.any_down());
        assert_eq!(drain_rx(&rx), vec!["T 1 310 220"]);

        // Press Music hard key -> exits live CarPlay -> MUST send `T 0 310 220` cleanly!
        dispatch_mzd_input_event(
            MzdInputEvent::button(1_210, MzdCarKey::Music, true, 20),
            now,
            frame_now_ms + 50,
            elapsed_s + 0.05,
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            None,
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            Some(&mut audio_player),
            &mut engine,
            &compute_live,
        );
        assert!(!in_live_carplay);
        assert!(!multitouch.any_down());
        assert_eq!(drain_rx(&rx), vec!["T 0 310 220"]);

        // 4. Multi-touch pinch active when focus drops (e.g. Reverse engaged) -> emits clean `MT 2` lift!
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), elapsed_s + 0.1);
        in_live_carplay = compute_live(&engine);
        sync_carplay_hid_live(
            in_live_carplay,
            &mut carplay_hid,
            &mut multitouch,
            None,
            &hid_sender,
            &ui_rec,
        );
        for ev in [
            MzdInputEvent::touch(1_300, 0, InputPhase::Down, 240, 240, 21),
            MzdInputEvent::touch(1_310, 1, InputPhase::Down, 560, 240, 22),
        ] {
            dispatch_mzd_input_event(
                ev,
                now,
                frame_now_ms + 100,
                elapsed_s + 0.1,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                Some(&mut audio_player),
                &mut engine,
                &compute_live,
            );
        }
        assert!(multitouch.any_down());
        let _ = drain_rx(&rx);
        sync_carplay_hid_live(
            false,
            &mut carplay_hid,
            &mut multitouch,
            None,
            &hid_sender,
            &ui_rec,
        );
        assert!(!multitouch.any_down());
        assert_eq!(drain_rx(&rx), vec!["MT 2 0 0 240 240 1 0 560 240"]);
        assert_eq!(hid_sender.send_err_count(), 0);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn post_pair_handoff_cancels_bt_flushes_deferred_coex_exits_kodo_and_preserves_pair_coex_1() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut bt_pairing = BtPairingSync::default();
        let t0 = Instant::now();

        let phone_a = BluetoothDevice {
            address: "AA:BB:CC:DD:EE:01".into(),
            name: "Driver iPhone".into(),
            connected: true,
            connecting: false,
        };
        let phone_prev = BluetoothDevice {
            address: "AA:BB:CC:DD:EE:02".into(),
            name: "Work iPhone".into(),
            connected: false,
            connecting: false,
        };
        let phone_b = BluetoothDevice {
            address: "11:22:33:44:55:66".into(),
            name: "Passenger iPhone".into(),
            connected: false,
            connecting: true,
        };
        let initial_phones = vec![phone_a.clone(), phone_prev.clone()];

        // 1. Phone A is initially paired & live on CarPlay; driver opens Pair Phone from Home.
        apply_bt_event_to_kodo(
            &mut engine,
            "Mazda Greenlight",
            false,
            0,
            false,
            &initial_phones,
            None,
            0.5,
        );
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.45);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            500,
            &mut engine,
            0.5,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // Open Kodo Pairing Horizon via Device Horizon ("Pair Phone") & run StartBtPairing wiring
        engine.handle_input(KodoInput::GoScreen(Screen::Home), 1.0);
        engine.handle_input(
            KodoInput::KeyPress(greenlight_kodo::state::HardKey::Down),
            1.1,
        );
        engine.handle_input(
            KodoInput::KeyPress(greenlight_kodo::state::HardKey::Right),
            1.15,
        );
        engine.handle_input(
            KodoInput::KeyPress(greenlight_kodo::state::HardKey::Right),
            1.2,
        );
        engine.handle_input(
            KodoInput::KeyPress(greenlight_kodo::state::HardKey::CommanderPush),
            1.3,
        );
        assert!(engine.frame().pairing_horizon_open);
        assert!(engine.frame().pairing_active);
        let _ = engine.drain_actions().count();

        bt_pairing.on_start_pairing(&initial_phones, t0);
        subsys.on_set_pairing_mode(true);
        subsys.on_disconnect_carplay_session(
            Some(phone_a.address.clone()),
            false,
            true,
            1_300,
            &mut engine,
            1.3,
        );
        subsys.push_hal(HalCommand::BtStartPairing);
        subsys.outbox_hal.clear();
        subsys.outbox_continuity.clear();

        // mzdd confirms discoverable=true with existing phones only (not a new phone!).
        assert!(
            !bt_pairing
                .on_bt_event(
                    "Mazda Greenlight",
                    true,
                    118,
                    &initial_phones,
                    None,
                    t0 + Duration::from_millis(200),
                    1_500,
                    1.5,
                    &mut subsys,
                    &mut engine,
                )
                .new_phone_paired
        );
        assert!(subsys.is_bt_pairing_active());
        assert!(engine.frame().pairing_active);
        assert!(engine.frame().pairing_horizon_open);

        // 2. PAIR_COEX_1: Already-paired Phone A tries to bounce back during pairing AND cprxd
        //    emits RadioPriority(true) — MUST remain blocked while pairing is active!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            2_000,
            &mut engine,
            2.0,
        );
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            2_010,
            &mut engine,
            2.01,
        );
        assert!(subsys.is_bt_pairing_active());
        assert!(
            subsys.outbox_hal.is_empty(),
            "PAIR_COEX_1: bouncing phone must NEVER emit SetRadioCoex(true) or BtCancelPairing during active pairing"
        );
        assert!(engine.frame().pairing_active);
        assert!(engine.frame().pairing_horizon_open);
        subsys.outbox_continuity.clear();

        // 3. Brand-new Phone B completes bare BlueZ SSP bond (`Bonded=true`, `discoverable=true`)!
        //    Wave 10 invariant: stop BT discoverability (`BtCancelPairing`), keep WL1285Q BT
        //    airtime open (`SetRadioCoex(false)`, ZERO premature `SetRadioCoex(true)` or
        //    `SetPairingMode(false)`!), and emit targeted `ConnectSession { bt_mac: Some(MAC_B) }`!
        let all_phones = vec![phone_a.clone(), phone_prev.clone(), phone_b.clone()];
        let paired_out = bt_pairing.on_bt_event(
            "Mazda Greenlight",
            true,
            95,
            &all_phones,
            None,
            t0 + Duration::from_millis(3_050),
            3_050,
            3.05,
            &mut subsys,
            &mut engine,
        );
        assert!(paired_out.new_phone_paired);
        assert_eq!(
            paired_out.paired_mac.as_deref(),
            Some(phone_b.address.as_str())
        );

        assert!(!subsys.is_bt_pairing_active());
        assert!(subsys.is_pairing_handoff_active());
        assert_eq!(
            subsys.outbox_hal.drain(..).collect::<Vec<_>>(),
            vec![
                HalCommand::BtCancelPairing,
                HalCommand::SetRadioCoex {
                    wifi_priority: false,
                },
            ],
            "new phone paired must cancel BT discoverability and keep BT coex=1 open through SDP/iAP2"
        );
        assert_eq!(
            subsys.outbox_continuity.drain(..).collect::<Vec<_>>(),
            vec![ContinuityCommand::ConnectSession {
                bt_mac: Some(phone_b.address.clone()),
            }]
        );
        assert!(!engine.frame().pairing_active);
        assert!(!engine.frame().pairing_horizon_open);
        assert!(!engine.frame().device_horizon_open);
        assert_eq!(engine.frame().screen, Screen::Home);

        // 4. Stale in-flight HalEvent::Bluetooth(discoverable=true) 50 ms later MUST NOT re-enable
        //    Kodo pairing_active before mzdd finishes processing BtCancelPairing!
        assert!(
            !bt_pairing
                .on_bt_event(
                    "Mazda Greenlight",
                    true,
                    94,
                    &all_phones,
                    None,
                    t0 + Duration::from_millis(3_100),
                    3_100,
                    3.10,
                    &mut subsys,
                    &mut engine,
                )
                .new_phone_paired
        );
        assert!(!engine.frame().pairing_active);
        assert!(!engine.frame().pairing_horizon_open);

        // 5. Post-bond premature RadioPriority(true) at +220 ms is HELD by the 2.5 s SDP/iAP2
        //    guard, then flushes cleanly when target Phone B connects CarPlay & launches Screen::CarPlay!
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            3_270,
            &mut engine,
            3.27,
        );
        assert!(
            subsys.outbox_hal.is_empty(),
            "post-bond +220 ms RadioPriority(true) must stay deferred during SDP/iAP2 shield"
        );
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Passenger iPhone".into()),
                wireless: true,
            },
            3_500,
            &mut engine,
            3.5,
        );
        assert!(subsys.modes.carplay_connected());
        assert!(subsys.is_pending_carplay_foreground());
        assert_eq!(engine.frame().screen, Screen::Home);
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 3.6);
        assert!(subsys.on_video_stream_live(true, 3_600, &mut engine, 3.6));
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_pairing_handoff_active());
        assert!(
            subsys.outbox_hal.iter().any(|c| matches!(
                c,
                HalCommand::SetRadioCoex {
                    wifi_priority: true
                }
            )),
            "deferred SetRadioCoex(true) must flush cleanly once target Phone B connects"
        );
    }

    #[test]
    fn bt_pairing_sync_preserves_timeout_expiry_and_never_expires_on_manual_stop() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut bt_pairing = BtPairingSync::default();
        let t0 = Instant::now();

        // 1. Start pairing -> active discoverable from mzdd -> user presses Stop (expired=false).
        bt_pairing.on_start_pairing(&[], t0);
        subsys.on_set_pairing_mode(true);
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            true,
            120,
            &[],
            None,
            t0 + Duration::from_millis(100),
            100,
            0.1,
            &mut subsys,
            &mut engine,
        );
        assert!(engine.frame().pairing_active);
        assert!(!engine.frame().pairing_expired);

        bt_pairing.on_cancel_pairing(false, t0 + Duration::from_millis(500));
        subsys.on_set_pairing_mode(false);
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            false,
            0,
            &[],
            None,
            t0 + Duration::from_millis(600),
            600,
            0.6,
            &mut subsys,
            &mut engine,
        );
        assert!(!engine.frame().pairing_active);
        assert!(
            !engine.frame().pairing_expired,
            "manual Stop must NEVER set pairing_expired=true"
        );

        // 2. Restart pairing -> Layer-1 mzdd times out first (discoverable: true -> false, rem=0)
        //    -> MUST set pairing_expired = true and keep it across subsequent polls!
        bt_pairing.on_start_pairing(&[], t0 + Duration::from_secs(2));
        subsys.on_set_pairing_mode(true);
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            true,
            120,
            &[],
            None,
            t0 + Duration::from_millis(2_100),
            2_100,
            2.1,
            &mut subsys,
            &mut engine,
        );
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            false,
            0,
            &[],
            None,
            t0 + Duration::from_secs(122),
            122_000,
            122.0,
            &mut subsys,
            &mut engine,
        );
        assert!(!engine.frame().pairing_active);
        assert!(
            engine.frame().pairing_expired,
            "real 120 s timeout from mzdd must set pairing_expired=true"
        );

        // Subsequent idle HalEvent::Bluetooth(false, 0) poll MUST preserve pairing_expired=true!
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            false,
            0,
            &[],
            None,
            t0 + Duration::from_secs(123),
            123_000,
            123.0,
            &mut subsys,
            &mut engine,
        );
        assert!(
            engine.frame().pairing_expired,
            "subsequent BT polls must NOT wipe pairing_expired after real timeout"
        );

        // 3. Kodo times out first (expired=true) -> CancelBtPairing { expired: true } -> mzdd poll
        //    MUST ALSO preserve pairing_expired=true!
        bt_pairing.on_start_pairing(&[], t0 + Duration::from_secs(130));
        subsys.on_set_pairing_mode(true);
        engine.set_pairing_state(false, 0.0, true, "Mazda Greenlight");
        bt_pairing.on_cancel_pairing(true, t0 + Duration::from_secs(250));
        subsys.on_set_pairing_mode(false);
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            false,
            0,
            &[],
            None,
            t0 + Duration::from_secs(251),
            251_000,
            251.0,
            &mut subsys,
            &mut engine,
        );
        assert!(!engine.frame().pairing_active);
        assert!(
            engine.frame().pairing_expired,
            "Kodo-first timeout must stay pairing_expired=true after mzdd poll"
        );
    }

    #[test]
    fn walkup4_same_phone_repair_exits_pairing_cancels_bt_flushes_coex_and_arms_hold() {
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut bt_pairing = BtPairingSync::default();
        let t0 = Instant::now();

        let existing = vec![BluetoothDevice {
            address: "02:00:00:00:00:aa".into(),
            name: "Alex's iPhone".into(),
            connected: true,
            connecting: false,
        }];
        engine.set_paired_devices(&[greenlight_kodo::state::PairedDeviceUi::new(
            "Alex's iPhone",
            true,
            false,
        )]);

        // 1. User opens Pair New Phone while their same iPhone is already in `bt_devices`!
        bt_pairing.on_start_pairing(&existing, t0);
        subsys.on_set_pairing_mode(true);
        // Pre-ack grace holds through `mzdd`'s <= 3 s BlueZ startup retry window (`discoverable=false`,
        // `fault=None`), while `fault=Some(...)` drops out immediately!
        assert!(
            !bt_pairing
                .on_bt_event(
                    "Mazda Greenlight",
                    false,
                    0,
                    &existing,
                    None,
                    t0 + Duration::from_millis(3_000),
                    3_000,
                    3.0,
                    &mut subsys,
                    &mut engine,
                )
                .new_phone_paired
        );
        assert!(
            engine.frame().pairing_active,
            "pre-ack grace must cover mzdd's <= 3 s BlueZ startup retry window"
        );
        // `mzdd` enables discoverability and drops the old phone's BT ACL -> baseline updates to false!
        let dropped = vec![BluetoothDevice {
            address: "02:00:00:00:00:AA".into(),
            name: "Alex's iPhone".into(),
            connected: false,
            connecting: false,
        }];
        assert!(
            !bt_pairing
                .on_bt_event(
                    "Mazda Greenlight",
                    true,
                    120,
                    &dropped,
                    None,
                    t0 + Duration::from_millis(3_200),
                    3_200,
                    3.2,
                    &mut subsys,
                    &mut engine,
                )
                .new_phone_paired
        );
        assert!(engine.frame().pairing_active);

        // Stale pre-bond `RadioPriority(true)` during pairing -> held by PAIR_COEX_1!
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            3_300,
            &mut engine,
            3.3,
        );
        subsys.outbox_hal.clear();
        subsys.outbox_continuity.clear();

        // 2. User accepts SSP and re-pairs the EXACT SAME MAC -> BT reconnects!
        bt_pairing.on_ssp_accepted("02:00:00:00:00:aa");
        let repaired = vec![BluetoothDevice {
            address: "02:00:00:00:00:AA".into(),
            name: "Alex's iPhone".into(),
            connected: true,
            connecting: false,
        }];
        let outcome = bt_pairing.on_bt_event(
            "Mazda Greenlight",
            true,
            95,
            &repaired,
            None,
            t0 + Duration::from_secs(5),
            5_000,
            5.0,
            &mut subsys,
            &mut engine,
        );
        assert!(
            outcome.new_phone_paired,
            "same-phone re-pairing must be detected even though MAC was already in baseline"
        );
        assert!(!engine.frame().pairing_active);
        assert!(!subsys.is_bt_pairing_active());
        assert!(
            subsys
                .outbox_hal
                .iter()
                .any(|c| matches!(c, HalCommand::BtCancelPairing)),
            "must cancel discoverability when same-phone re-pair finishes"
        );
        assert!(
            !subsys.outbox_hal.iter().any(|c| matches!(
                c,
                HalCommand::SetRadioCoex {
                    wifi_priority: true
                }
            )),
            "must NOT prematurely flush SetRadioCoex(true) on bare Bonded=true during SDP/iAP2"
        );
        assert_eq!(
            subsys.outbox_continuity.drain(..).collect::<Vec<_>>(),
            vec![ContinuityCommand::ConnectSession {
                bt_mac: Some("02:00:00:00:00:AA".into()),
            }],
            "must send ConnectSession targeted at re-paired phone without premature SetPairingMode(false)"
        );
        subsys.outbox_hal.clear();
        // Post-bond `RadioPriority(true)` during SDP/iAP2 -> held until BT ACL detaches after >= 500 ms!
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            5_400,
            &mut engine,
            5.4,
        );
        assert!(subsys.outbox_hal.is_empty());
        // Dropping BT ACL next (1.0 s post-bond: iAP2 WifiCredentialsSent + LMP_DETACH) flushes
        // deferred SetRadioCoex(true) cleanly AND stays calmly in Connecting via 10 s hold!
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            false,
            0,
            &dropped,
            None,
            t0 + Duration::from_secs(6),
            6_000,
            6.0,
            &mut subsys,
            &mut engine,
        );
        assert!(
            subsys.outbox_hal.iter().any(|c| matches!(
                c,
                HalCommand::SetRadioCoex {
                    wifi_priority: true
                }
            )),
            "clean post-iAP2 BT ACL drop must flush deferred SetRadioCoex(true)"
        );
        assert!(
            engine.is_device_carplay_connecting(0),
            "post-pair BT ACL drop must stay calmly in Connecting via 10 s handoff hold"
        );

        // 3. Starting pairing when hci0 fails (`fault = Some(...)`) fails loud immediately
        //    (NEVER masked by 4 s pre-ack grace!).
        bt_pairing.on_start_pairing(&dropped, t0 + Duration::from_secs(10));
        subsys.on_set_pairing_mode(true);
        bt_pairing.on_bt_event(
            "Mazda Greenlight",
            false,
            0,
            &dropped,
            Some("Bluetooth adapter unavailable"),
            t0 + Duration::from_millis(10_200),
            10_200,
            10.2,
            &mut subsys,
            &mut engine,
        );
        assert!(
            !engine.frame().pairing_active,
            "Bluetooth fault must exit pre-ack grace immediately"
        );
        assert!(!subsys.is_bt_pairing_active());
    }

    #[test]
    fn walkup4_p1_3_prepare_cold_boot_engine_arms_fast_280ms_reveal_and_guards_rev_and_sleep() {
        // 1. Normal Home cold boot: arms cold_boot_reveal so begin_cold_boot_reveal() executes
        //    the cohesive 520 ms 4-stage First Breath choreography cleanly without overshoot!
        let mut eng = KodoEngine::new_live();
        assert!(prepare_cold_boot_engine(
            &mut eng, false, false, false, false
        ));
        assert!(eng.is_cold_boot_reveal_armed());
        assert_eq!(eng.frame().wake, 0.0);

        eng.begin_cold_boot_reveal();
        eng.step(1.0 / 60.0, 0.016);
        assert!(
            eng.frame().wake > 0.025 && eng.frame().wake_reveal_u > 0.025,
            "cohesive 520 ms First Breath reveal must advance cleanly on Frame 1 (got wake={:.4}, u={:.4})",
            eng.frame().wake,
            eng.frame().wake_reveal_u
        );
        for i in 2..=32 {
            eng.step(1.0 / 60.0, i as f64 / 60.0);
        }
        assert!(
            eng.frame().wake >= 0.999,
            "cohesive 520 ms First Breath reveal must settle by 533 ms (got {:.4})",
            eng.frame().wake
        );

        // 2. Cold Reverse boot: returns paint_home_frame1=false and snaps straight to Screen::Reverse!
        let mut rev_eng = KodoEngine::new_live();
        assert!(!prepare_cold_boot_engine(
            &mut rev_eng,
            true,
            true,
            false,
            false
        ));
        assert!(!rev_eng.is_cold_boot_reveal_armed());
        assert_eq!(rev_eng.frame().screen, Screen::Reverse);

        // 3. Initial sleep (ACC Off / SCREEN_OFF): stays dark asleep with paint_home_frame1=false!
        let mut sleep_eng = KodoEngine::new_live();
        assert!(!prepare_cold_boot_engine(
            &mut sleep_eng,
            false,
            false,
            false,
            true
        ));
        assert!(!sleep_eng.is_cold_boot_reveal_armed());
        assert!(!sleep_eng.frame().awake);
    }

    #[test]
    fn wave8_cold_boot_deferred_subsystems_waits_for_first_breath_settle() {
        // Active normal First Breath reveal (wake < 0.995, elapsed < 650 ms): keep main thread
        // uncontested so the entire 520 ms 4-stage reveal runs at locked 60.0 fps!
        assert!(!should_start_deferred_boot_subsystems(
            0.0,
            true,
            false,
            Duration::from_millis(0),
        ));
        assert!(!should_start_deferred_boot_subsystems(
            0.75,
            true,
            false,
            Duration::from_millis(450),
        ));
        assert!(!should_start_deferred_boot_subsystems(
            0.994,
            true,
            false,
            Duration::from_millis(649),
        ));

        // Fires immediately once wake settles >= 0.995:
        assert!(should_start_deferred_boot_subsystems(
            0.995,
            true,
            false,
            Duration::from_millis(520),
        ));
        // Bounded 650 ms fallback cap (clears Stage 4 at 520 ms with 130 ms headroom):
        assert!(should_start_deferred_boot_subsystems(
            0.50,
            true,
            false,
            Duration::from_millis(650),
        ));
        // Reverse engaged or display asleep fires immediately (no reveal running):
        assert!(should_start_deferred_boot_subsystems(
            0.0,
            true,
            true,
            Duration::from_millis(0),
        ));
        assert!(should_start_deferred_boot_subsystems(
            0.0,
            false,
            false,
            Duration::from_millis(0),
        ));
    }

    #[test]
    fn wave8_forget_last_bt_device_detects_sole_vs_multi_phone_case_insensitively() {
        let phone_a = BluetoothDevice {
            address: "02:00:00:00:00:AA".into(),
            name: "Phone A".into(),
            connected: false,
            connecting: false,
        };
        let phone_b = BluetoothDevice {
            address: "02:00:00:00:00:BB".into(),
            name: "Phone B".into(),
            connected: false,
            connecting: false,
        };
        assert!(is_forgetting_last_bt_device(
            std::slice::from_ref(&phone_a),
            "02:00:00:00:00:aa",
        ));
        assert!(!is_forgetting_last_bt_device(
            &[phone_a, phone_b],
            "02:00:00:00:00:aa",
        ));
    }

    #[test]
    fn wave10_stamp_guest_warmed_marker_atomic_and_nonexistent_dir_noop() {
        let base =
            std::env::temp_dir().join(format!("greenlight-w10-warmed-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);

        // 1. Missing directory: clean best-effort no-op (`Ok(false)`), zero error/creation!
        let missing = base.join("does-not-exist");
        assert!(!stamp_guest_warmed_marker(&missing).unwrap());
        assert!(!missing.exists());

        // 2. Existing run_dir: atomically creates regular non-symlink `guest-warmed` with zero leftover .tmp!
        std::fs::create_dir_all(&base).unwrap();
        assert!(stamp_guest_warmed_marker(&base).unwrap());
        let marker = base.join("guest-warmed");
        let meta = std::fs::symlink_metadata(&marker).unwrap();
        assert!(meta.file_type().is_file() && !meta.file_type().is_symlink());
        let body = std::fs::read_to_string(&marker).unwrap();
        assert_eq!(body, format!("pid={}\n", std::process::id()));
        let entries: Vec<_> = std::fs::read_dir(&base)
            .unwrap()
            .filter_map(|e| e.ok())
            .collect();
        assert_eq!(
            entries.len(),
            1,
            "atomic rename must leave zero .tmp files behind"
        );

        // 3. Pre-existing symlink at `guest-warmed`: atomic rename replaces the symlink itself
        //    without following or clobbering the symlink target!
        #[cfg(unix)]
        {
            let target = base.join("untouched-target");
            std::fs::write(&target, "SAFE\n").unwrap();
            std::fs::remove_file(&marker).unwrap();
            std::os::unix::fs::symlink(&target, &marker).unwrap();
            assert!(stamp_guest_warmed_marker(&base).unwrap());
            let meta2 = std::fs::symlink_metadata(&marker).unwrap();
            assert!(meta2.file_type().is_file() && !meta2.file_type().is_symlink());
            assert_eq!(std::fs::read_to_string(&target).unwrap(), "SAFE\n");
        }

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn wave10b_emit_guest_warmed_runs_waterfall_strictly_before_stamping_marker() {
        let base = std::env::temp_dir().join(format!(
            "greenlight-w10b-warmed-order-test-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&base);
        std::fs::create_dir_all(&base).unwrap();

        let waterfall = BootWaterfall::new(FlightEmitter::new("test"));
        let marker = base.join("guest-warmed");
        let mut stamp_called = false;
        let mut saw_stage_before_stamp = false;

        emit_guest_warmed_once_with(&waterfall, &base, "kodo_gles2", 3_349, |dir| {
            stamp_called = true;
            assert!(
                !marker.exists(),
                "guest-warmed marker must NOT exist before stamp_fn executes"
            );
            saw_stage_before_stamp = waterfall
                .seen
                .lock()
                .map(|s| s.contains("kodo_warmed"))
                .unwrap_or(false);
            stamp_guest_warmed_marker(dir)
        });

        assert!(stamp_called, "stamp_fn must be invoked");
        assert!(
            saw_stage_before_stamp,
            "BOOT_STAGE stage=kodo_warmed must emit strictly BEFORE stamping guest-warmed"
        );
        assert!(
            marker.is_file(),
            "guest-warmed marker must exist atomically after emit_guest_warmed_once_with"
        );
        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn wave10_pair_new_phone_while_phone_a_live_protects_bt_coex_and_blocks_hijack() {
        let mut engine = KodoEngine::new_live();
        engine.begin_cold_boot_reveal();
        for i in 1..=60 {
            engine.step(1.0 / 60.0, i as f64 / 60.0);
        }
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut bt_pairing = BtPairingSync::default();
        let t0 = Instant::now();

        // Phone A ("Alexander’s iPhone") is live on CarPlay Wi-Fi with BT ACL already OFF!
        let phone_a = BluetoothDevice {
            address: "02:00:00:00:00:17".into(),
            name: "Alexander's iPhone".into(),
            connected: false,
            connecting: false,
        };
        let phone_b_se = BluetoothDevice {
            address: "02:00:00:00:00:5E".into(),
            name: "iPhone".into(),
            connected: true,
            connecting: false,
        };
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 9.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander\u{2019}s iPhone".into()),
                wireless: true,
            },
            10_000,
            &mut engine,
            10.0,
        );
        assert_eq!(engine.frame().screen, Screen::CarPlay);

        // 1. User taps "Pair New Phone" while Phone A is live with BT ACL OFF:
        //    `resolve_active_carplay_bt_mac` MUST still resolve Phone A's MAC (matching curly vs
        //    straight apostrophe) instead of passing `bt_mac: None`!
        let active_mac = resolve_active_carplay_bt_mac(
            std::slice::from_ref(&phone_a),
            None,
            subsys.last_carplay_device(),
            None,
        );
        assert_eq!(active_mac.as_deref(), Some("02:00:00:00:00:17"));

        bt_pairing.on_start_pairing(std::slice::from_ref(&phone_a), t0);
        subsys.on_set_pairing_mode(true);
        subsys.on_disconnect_carplay_session(active_mac, false, true, 40_470, &mut engine, 40.47);
        subsys.push_hal(HalCommand::BtStartPairing);
        subsys.outbox_hal.clear();
        subsys.outbox_continuity.clear();

        // mzdd confirms discoverable=true.
        assert!(
            !bt_pairing
                .on_bt_event(
                    "Mazda Greenlight",
                    true,
                    120,
                    std::slice::from_ref(&phone_a),
                    None,
                    t0 + Duration::from_millis(200),
                    40_670,
                    40.67,
                    &mut subsys,
                    &mut engine,
                )
                .new_phone_paired
        );

        // 2. t=48.868 s: Phone B (iPhone SE) completes bare BlueZ SSP bond (`Bonded=true`,
        //    `discoverable=true`) BEFORE post-SSP SDP / iAP2 RFCOMM ch 19!
        let both_phones = vec![phone_a.clone(), phone_b_se.clone()];
        let out = bt_pairing.on_bt_event(
            "Mazda Greenlight",
            true,
            111,
            &both_phones,
            None,
            t0 + Duration::from_millis(8_398),
            48_868,
            48.868,
            &mut subsys,
            &mut engine,
        );
        assert!(out.new_phone_paired);
        assert_eq!(out.paired_mac.as_deref(), Some("02:00:00:00:00:5E"));
        assert_eq!(out.paired_name.as_deref(), Some("iPhone"));

        // MUST emit BtCancelPairing + SetRadioCoex(false) + ConnectSession(Phone B) with
        // ZERO SetPairingMode(false) and ZERO SetRadioCoex(true)!
        let hal_cmds: Vec<_> = subsys.outbox_hal.drain(..).collect();
        assert_eq!(
            hal_cmds,
            vec![
                HalCommand::BtCancelPairing,
                HalCommand::SetRadioCoex {
                    wifi_priority: false,
                },
            ]
        );
        let cont_cmds: Vec<_> = subsys.outbox_continuity.drain(..).collect();
        assert_eq!(
            cont_cmds,
            vec![ContinuityCommand::ConnectSession {
                bt_mac: Some("02:00:00:00:00:5E".into()),
            }]
        );
        assert_eq!(engine.frame().carplay_device_name.as_str(), "iPhone");

        // 3. t=49.088 s (+220 ms): premature RadioPriority(true) MUST NOT slam bt_coex_state=0!
        subsys.on_continuity_event(
            ContinuityEvent::RadioPriority {
                wifi_priority: true,
            },
            49_088,
            &mut engine,
            49.088,
        );
        assert!(
            subsys.outbox_hal.is_empty(),
            "WL1285Q BT airtime must remain protected at +220 ms so SE SDP never hits ETIMEDOUT 110"
        );

        // 4. t=49.587 s: Even if old Phone A reconnects over mDNS, greenlightd MUST refuse to
        //    foreground Phone A and MUST keep pairing handoff + explicit connect bound to Phone B!
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander\u{2019}s iPhone".into()),
                wireless: true,
            },
            49_587,
            &mut engine,
            49.587,
        );
        assert_ne!(
            engine.frame().screen,
            Screen::CarPlay,
            "previously disconnected Phone A must NEVER hijack foreground while waiting for newly paired Phone B"
        );
        assert!(subsys.is_carplay_backgrounded());
        assert!(subsys.is_pairing_handoff_active());
        assert!(
            subsys.outbox_hal.is_empty(),
            "wrong phone connecting must NOT flush deferred SetRadioCoex(true) early"
        );

        // 5. t=51.400 s (after 2.5 s SDP/iAP2 shield): deferred SetRadioCoex(true) flushes on tick!
        subsys.tick(51_400, &mut engine, 51.4);
        assert_eq!(
            subsys.outbox_hal.drain(..).collect::<Vec<_>>(),
            vec![HalCommand::SetRadioCoex {
                wifi_priority: true,
            }]
        );

        // 6. t=52.000 s: Real target Phone B ("iPhone") connects -> arms pending foreground
        //    (keeping native crisp until first IDR), then sweeps unbroken into CarPlay on IDR!
        engine.handle_input(KodoInput::CarPlayVideoReady(false), 51.9);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("iPhone".into()),
                wireless: true,
            },
            52_000,
            &mut engine,
            52.0,
        );
        assert!(subsys.is_pending_carplay_foreground());
        assert_eq!(engine.frame().screen, Screen::Home);
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 52.45);
        assert!(subsys.on_video_stream_live(true, 52_450, &mut engine, 52.45));
        assert_eq!(
            engine.frame().screen,
            Screen::CarPlay,
            "newly paired Phone B must sweep unbroken into foreground CarPlay once first IDR arrives"
        );
        assert!(!subsys.is_pending_carplay_foreground());
        assert!(!subsys.is_pairing_handoff_active());
    }

    #[test]
    fn wave10_hotswap_resolves_live_phone_mac_when_bt_acl_off_and_target_bt_on() {
        // Exact t=103.042 s scenario: Phone A is live on Wi-Fi CarPlay with BT ACL OFF, while
        // Phone B's BT ACL is ON! Hot-swapping onto Phone B MUST resolve Phone A's MAC (never
        // `None`, which previously caused cprxd to drop Phone B's BT ACL!).
        let phone_a = BluetoothDevice {
            address: "02:00:00:00:00:17".into(),
            name: "Alexander's iPhone".into(),
            connected: false,
            connecting: false,
        };
        let phone_b = BluetoothDevice {
            address: "02:00:00:00:00:5E".into(),
            name: "iPhone".into(),
            connected: true,
            connecting: false,
        };
        let devices = vec![phone_a.clone(), phone_b.clone()];

        // Resolves Phone A via normalized name match (curly vs straight apostrophe) excluding Phone B.
        assert_eq!(
            resolve_active_carplay_bt_mac(
                &devices,
                None,
                Some("Alexander\u{2019}s iPhone"),
                Some("02:00:00:00:00:5e"),
            )
            .as_deref(),
            Some("02:00:00:00:00:17")
        );

        // Even with NO live device name and NO tracked MAC, sole other paired device != target resolves Phone A!
        assert_eq!(
            resolve_active_carplay_bt_mac(&devices, None, None, Some("02:00:00:00:00:5E"))
                .as_deref(),
            Some("02:00:00:00:00:17")
        );

        // With 3 phones and anonymous name, tracked `last_active_carplay_bt_mac` still resolves Phone A!
        let phone_c = BluetoothDevice {
            address: "02:00:00:00:00:CC".into(),
            name: "Guest Phone".into(),
            connected: false,
            connecting: false,
        };
        let three = vec![phone_a, phone_b, phone_c];
        assert_eq!(
            resolve_active_carplay_bt_mac(
                &three,
                Some("02:00:00:00:00:17"),
                None,
                Some("02:00:00:00:00:5E"),
            )
            .as_deref(),
            Some("02:00:00:00:00:17")
        );
    }

    #[test]
    fn wave11_frame_in_transition_covers_native_transitions_and_scroll() {
        let mut f = KodoFrameState {
            screen: Screen::Home,
            awake: true,
            wake: 1.0,
            screen_w: [1.0, 0.0, 0.0],
            ..KodoFrameState::default()
        };
        let idle_scroll = (f.set_scroll_y, f.cat_x, f.row_screen_y);
        assert!(
            !frame_in_transition(&f, idle_scroll),
            "settled Home must not report in_transition"
        );

        // Native Home -> Settings blend
        f.screen_w = [0.6, 0.0, 0.4];
        assert!(frame_in_transition(&f, idle_scroll));
        f.screen_w = [1.0, 0.0, 0.0];

        // Home carousel scroll velocity
        f.cam_vel = 120.0;
        assert!(frame_in_transition(&f, idle_scroll));
        f.cam_vel = 0.0;

        // Settings vertical scroll delta
        f.screen = Screen::Settings;
        f.set_scroll_y = idle_scroll.0 + 14.0;
        assert!(frame_in_transition(&f, idle_scroll));
        assert!(!frame_in_transition(
            &f,
            (f.set_scroll_y, f.cat_x, f.row_screen_y)
        ));
    }

    #[test]
    fn wave11_display_power_sync_stealth_prewake_to_acc_on_awake() {
        let mut snap = mzd_protocol::StateSnapshot {
            seq: 1,
            flags: MzdFlags::STEALTH_DARK,
            ..Default::default()
        };
        let mut sync = DisplayPowerSync::from_initial_snapshot(&snap);
        assert!(sync.initial_should_sleep());
        assert!(!sync.is_power_awake());

        // Door-open Pre-Wake receives ACC ON + stealth_dark=false -> wakes cleanly!
        snap.flags = MzdFlags::ACC_ON;
        let (wake_opt, _) = sync.on_power_event(true, false, &snap);
        assert_eq!(wake_opt, Some(true));
        assert!(sync.is_power_awake());

        // ACC OFF -> returns cleanly to not-awake
        snap.flags = 0;
        let (sleep_opt, _) = sync.on_power_event(false, false, &snap);
        assert_eq!(sleep_opt, Some(false));
        assert!(!sync.is_power_awake());
    }

    #[test]
    fn wave11_p1_3_prepare_cold_boot_engine_stealth_sleep_snaps_wake_zero_immediately() {
        // 1. Fresh `new_live()` cold-booting directly into stealth Pre-Wake must stay at wake == 0.0
        //    on Frame 0 AND across stepping (no accidental 0->1 reveal or 220 ms exhale).
        let mut eng = KodoEngine::new_live();
        let paint_frame1 = prepare_cold_boot_engine(&mut eng, false, false, false, true);
        assert!(!paint_frame1);
        assert!(!eng.frame().awake);
        assert_eq!(eng.frame().wake, 0.0);
        eng.step(1.0 / 60.0, 0.016);
        assert_eq!(
            eng.frame().wake,
            0.0,
            "stealth Pre-Wake must remain pinned at wake == 0.0 across Frame 0/1"
        );
        assert_eq!(
            eng.drain_actions().count(),
            0,
            "cold stealth sleep must not emit spurious RequestDeepSleep / SetScreenOff"
        );

        // 2. Even if an engine had already reached `wake == 1.0`, `enter_cold_stealth_sleep()`
        //    snaps `wake == 0.0` immediately with 0 steps (no 220 ms 1.0 -> 0.0 exhale!).
        let mut awake_eng = KodoEngine::new_live();
        for i in 0..90 {
            awake_eng.step(1.0 / 60.0, (i as f64) / 60.0);
        }
        assert!(awake_eng.frame().wake > 0.99);
        assert!(!prepare_cold_boot_engine(
            &mut awake_eng,
            false,
            false,
            false,
            true
        ));
        assert!(!awake_eng.frame().awake);
        assert_eq!(awake_eng.frame().wake, 0.0);
    }

    #[test]
    fn wave11b_apply_gnss_maps_action_updates_kodo_gps_lock_and_loss() {
        let mut eng = KodoEngine::new_live();
        let mut map_rt: Option<MapRuntime> = None;
        assert!(!eng.frame().map.gps_valid);

        apply_gnss_maps_action(
            GnssMapsAction::Fix {
                lat_deg: 43.073_051,
                lon_deg: -89.401_230,
                heading_deg: 180.25,
                speed_mps: 12.5,
                horizontal_accuracy_m: 4.75,
                timestamp_ms: 42_500,
            },
            &mut map_rt,
            &mut eng,
            1.0,
        );
        eng.step(1.0 / 60.0, 1.016);
        assert!(eng.frame().map.gps_valid);
        assert!((eng.frame().map.camera_lat - 43.073_051).abs() < 1e-6);
        assert!((eng.frame().map.camera_lon + 89.401_230).abs() < 1e-6);

        apply_gnss_maps_action(GnssMapsAction::Lost, &mut map_rt, &mut eng, 2.0);
        eng.step(1.0 / 60.0, 2.016);
        assert!(!eng.frame().map.gps_valid);
    }

    #[test]
    fn wave14_native_touch_preserves_100hz_hardware_evdev_timestamps_within_single_frame() {
        let dir = std::env::temp_dir().join(format!(
            "gl-w14-native-touch-ts-test-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let hid_sender = CarPlayHidSender::open_at(dir.join("hid.sock"));
        let ui_rec = FlightEmitter::new("w14-test");
        let mut engine = KodoEngine::new_live();
        engine.step(0.6, 1.0); // fully awake
        engine.handle_input(KodoInput::GoScreen(Screen::Settings), 1.0);
        engine.handle_input(KodoInput::CommanderRotate(1), 1.02); // Display (7 rows)
        engine.step(0.016, 1.04);

        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let mut carplay_hid = CarPlayHidState::default();
        let mut multitouch = MultiTouchRouter::new();
        let mut touch_clock = TouchTimestampClock::new();
        let mut in_live_carplay = false;
        let mut native_touch_down = false;
        let compute_live = |e: &KodoEngine| e.frame().screen == Screen::CarPlay;

        // Drain 5 hardware 100 Hz LVDS Settings fling events (`ts_ms = 5000..5040`) all within
        // ONE 60 Hz compositor frame (`elapsed_s = 5.0` held strictly constant!).
        // Previously `elapsed_s` made `dt = 0 -> clamped 4 ms` (2.5x inflated!), whereas hardware
        // `ev_us` preserves exact 10 ms spacing and produces smooth inertial coast on release!
        let events = [
            MzdInputEvent::touch(5_000, 0, InputPhase::Down, 320, 380, 1),
            MzdInputEvent::touch(5_010, 0, InputPhase::Move, 320, 368, 2),
            MzdInputEvent::touch(5_020, 0, InputPhase::Move, 320, 356, 3),
            MzdInputEvent::touch(5_030, 0, InputPhase::Move, 320, 344, 4),
            MzdInputEvent::touch(5_040, 0, InputPhase::Up, 320, 344, 5),
        ];
        dispatch_mzd_input_batch(
            &events,
            Instant::now(),
            5_040,
            5.0, // CONSTANT 60 Hz frame clock!
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            None,
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            None,
            &mut engine,
            &compute_live,
        );
        let y_at_release = engine.frame().set_scroll_y;
        assert!(y_at_release > 25.0);
        // Stepping 60 Hz frames must glide smoothly further via exponential momentum (exact ~1200 px/s)!
        for i in 1..=30 {
            engine.step(1.0 / 60.0, 5.0 + (i as f64) / 60.0);
        }
        assert!(
            engine.frame().set_scroll_y > y_at_release + 100.0,
            "100 Hz same-frame Settings fling must launch smooth inertial coast (release={y_at_release:.1}, after={:.1})",
            engine.frame().set_scroll_y
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave16b_demand_carplay_eligibility_exits_on_every_overlay_transition_reverse_and_unbound() {
        let mut eng = KodoEngine::new_live();
        eng.step(0.8, 1.0); // awake = true, wake = 1.0
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        eng.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        for i in 1..=60 {
            eng.step(1.0 / 60.0, 1.0 + (i as f64) / 60.0);
        }
        let base = eng.frame().clone();
        assert_eq!(base.screen, Screen::CarPlay);
        assert!(base.cp_unblur >= 0.999);
        assert!(base.cp_w >= 0.999);

        // Baseline settled crisp CarPlay -> eligible!
        assert!(is_demand_carplay_eligible(
            true, false, true, true, true, false, &base
        ));

        // 1. Host not ready (e.g. !is_drm_kms, !has_bound_frame, warmups/evicts pending)
        assert!(!is_demand_carplay_eligible(
            false, false, true, true, true, false, &base
        ));
        // 2. Hardware Reverse active
        assert!(!is_demand_carplay_eligible(
            true, true, true, true, true, false, &base
        ));
        // 3. Not live CarPlay
        assert!(!is_demand_carplay_eligible(
            true, false, false, true, true, false, &base
        ));
        // 4. video.sock disconnected
        assert!(!is_demand_carplay_eligible(
            true, false, true, false, true, false, &base
        ));
        // 5. Cold-boot warmup marker not yet emitted
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, false, false, &base
        ));
        // 6. Active transition
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, true, &base
        ));

        // 7. Non-CarPlay screens
        for scr in [
            Screen::Home,
            Screen::Settings,
            Screen::Fm,
            Screen::Maps,
            Screen::Reverse,
        ] {
            let mut f = base.clone();
            f.screen = scr;
            assert!(
                !is_demand_carplay_eligible(true, false, true, true, true, false, &f),
                "screen {scr:?} must not use demand CarPlay mode"
            );
        }

        // 8. Unblur / enter-from / wake / sleep
        let mut f = base.clone();
        f.cp_unblur = 0.75;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.cp_w = 0.80;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.cp_enter_from = Some(Screen::Settings);
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.awake = false;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.wake = 0.5;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        // 9. Reverse exit animation or residual rev_w
        let mut f = base.clone();
        f.reverse_exit_phase = ReverseExitPhase::UnblurringCarPlay;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.rev_w = 0.05;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        // 10. Volume HUD visible (phase or alpha)
        let mut f = base.clone();
        f.vol_phase = VolHudPhase::Shown;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.vol_alpha = 0.1;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        // 11. Modal / Confirm overlay / Lifecycle operation
        let mut f = base.clone();
        f.confirm_w = 0.2;
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));

        let mut f = base.clone();
        f.lifecycle_op_visible = LifecycleOpState::InProgress {
            op: greenlight_kodo::state::LifecycleOpKind::RebootToStock,
            progress_pct: None,
        };
        assert!(!is_demand_carplay_eligible(
            true, false, true, true, true, false, &f
        ));
    }

    #[test]
    fn wave16b_demand_flip_missed_vsync_distinguishes_vfr_idle_from_real_stalls() {
        // Continuous 60 fps (no idle park): preserves strict kernel VSync miss detection.
        assert!(!is_demand_flip_missed_vsync(1_300, 8_000, false, false));
        assert!(is_demand_flip_missed_vsync(1_300, 19_000, true, false));

        // Legitimate VFR idle park (frame_delta > 17.5 ms -> telem_missed_vsync = true):
        // normal flip & phase-slip <= 2 VBlanks MUST NOT false-flag missed_vsync!
        assert!(!is_demand_flip_missed_vsync(1_300, 9_500, true, true));
        assert!(!is_demand_flip_missed_vsync(1_500, 21_000, true, true));

        // Genuine CPU render overrun (> 16.67 ms) or GPU/VSync hang (> 35 ms) STILL flags!
        assert!(is_demand_flip_missed_vsync(18_000, 20_000, true, true));
        assert!(is_demand_flip_missed_vsync(1_400, 40_000, true, true));
    }

    #[test]
    fn wave16b_idle_park_to_sync_exit_suppresses_stale_vsync_false_alarm_and_catches_real_stalls() {
        // 1. P1-1 core invariant: exiting idle-parked demand CarPlay into a synchronous 60 Hz swap
        //    (`demand_driven=false, was_idle_parked=true`) sees `GlDisplay`'s stale pre-park
        //    `frame_delta_us > 17.5 ms` (`raw_missed_vsync=true`). A clean exit frame must NOT
        //    fire a false-positive `missed_vsync=1`, while genuine render/GPU stalls still flag.
        assert!(!classify_gles_missed_vsync(
            true, 1_400, 12_500, true, false, true
        ));
        assert!(classify_gles_missed_vsync(
            true, 18_500, 12_500, true, false, true
        ));
        assert!(classify_gles_missed_vsync(
            true, 1_400, 38_000, true, false, true
        ));

        // 2. Subsequent steady-state synchronous 60 Hz frames (`was_idle_parked=false`) preserve
        //    strict kernel VSync miss reporting; non-DRM SimShm never reports DRM missed VSyncs.
        assert!(classify_gles_missed_vsync(
            true, 1_400, 12_500, true, false, false
        ));
        assert!(!classify_gles_missed_vsync(
            true, 1_400, 12_500, false, false, false
        ));
        assert!(!classify_gles_missed_vsync(
            false, 25_000, 50_000, true, false, false
        ));

        // 3. `DemandFlipState` transition invariants:
        //    (a) Park idle -> sync exit hands off `was_idle_parked=true` ONCE, then resets to false.
        let mut st = DemandFlipState::new(0.0);
        assert!(!st.on_demand_flip_completed(0.0));
        assert!(st.is_settled_rendered());
        st.mark_parked_idle();
        assert!(st.on_sync_swap_completed(0.25));
        assert!(!st.is_settled_rendered());
        assert!(
            !st.on_sync_swap_completed(0.25),
            "second sync swap must not inherit stale idle-park exemption"
        );
        assert!(!st.scrim_dirty(0.25));
        assert!(st.scrim_dirty(0.5));

        //    (b) Park idle -> video teardown (`on_video_reset`, e.g. SetBtPairing/ClearPairings/
        //        Stopped) clears `settled_rendered` & queued `pending_present_rx_us`, while
        //        PRESERVING `was_idle_parked=true` for the first post-teardown sync swap.
        assert!(!st.on_demand_flip_completed(0.25));
        st.note_present_rx(123_456);
        st.mark_parked_idle();
        st.on_video_reset();
        assert!(!st.is_settled_rendered());
        assert_eq!(st.take_present_rx(), None);
        assert!(
            st.on_sync_swap_completed(0.25),
            "first post-teardown sync swap after idle park must suppress stale pre-park delta"
        );
        assert!(!st.on_sync_swap_completed(0.25));

        //    (c) Park idle -> failed exit swap (`on_leave_demand_mode`) keeps `was_idle_parked`
        //        armed until a swap actually completes and refreshes `last_vsync_us`.
        assert!(!st.on_demand_flip_completed(0.25));
        st.mark_parked_idle();
        st.on_leave_demand_mode();
        assert!(!st.is_settled_rendered());
        assert!(st.on_sync_swap_completed(0.25));
        assert!(!st.on_sync_swap_completed(0.25));
    }

    #[test]
    fn wave16b_wait_for_demand_events_wakes_in_sub_ms_on_pipe_activity() {
        let mut pipe_fds = [-1 as libc::c_int; 2];
        assert_eq!(unsafe { libc::pipe(pipe_fds.as_mut_ptr()) }, 0);
        let rd = pipe_fds[0];
        let wr = pipe_fds[1];

        let writer = thread::spawn(move || {
            thread::sleep(Duration::from_millis(12));
            let b = [1u8; 1];
            unsafe {
                let _ = libc::write(wr, b.as_ptr() as *const libc::c_void, 1);
            }
            wr
        });

        let t0 = Instant::now();
        wait_for_demand_events(&[-1, rd, -1], 250);
        let elapsed = t0.elapsed();
        let wr_back = writer.join().unwrap();
        unsafe {
            libc::close(rd);
            libc::close(wr_back);
        }
        assert!(
            elapsed < Duration::from_millis(120),
            "wait_for_demand_events must wake promptly on FD POLLIN (took {elapsed:?})"
        );
    }

    #[test]
    fn wave16b_sync_carplay_hid_live_bridge_handoff_zero_double_release_on_reverse() {
        use mzd_protocol::{INPUT_SOCK_FILE, InputClient, InputServer};
        use std::os::unix::net::UnixDatagram;

        let dir =
            std::env::temp_dir().join(format!("gl-w16b-bridge-handoff-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let input_sock = dir.join(INPUT_SOCK_FILE);
        let hid_sock = dir.join("hid.sock");

        let mut server = InputServer::bind(&input_sock).unwrap();
        let hid_rx = UnixDatagram::bind(&hid_sock).unwrap();
        hid_rx.set_nonblocking(true).unwrap();

        let hid_sender = Arc::new(CarPlayHidSender::open_at(hid_sock.clone()));
        let client = InputClient::connect(&input_sock).unwrap();
        let bridge =
            RealtimeInputBridge::spawn(dir.clone(), Some(client), Arc::clone(&hid_sender), false)
                .unwrap_or_else(|(e, _)| panic!("spawn failed: {e}"));
        let wait_dl = Instant::now() + Duration::from_secs(1);
        while server.client_count() == 0 && Instant::now() < wait_dl {
            server.accept_ready();
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(server.client_count(), 1);

        let mut carplay_hid = CarPlayHidState::default();
        let mut multitouch = MultiTouchRouter::new();
        let ui_rec = FlightEmitter::new("w16b-test");

        // Enter live CarPlay via sync_carplay_hid_live -> arms shared CarPlayHidState inside bridge.
        sync_carplay_hid_live(
            true,
            &mut carplay_hid,
            &mut multitouch,
            Some(&bridge),
            &hid_sender,
            &ui_rec,
        );

        // Press CommanderPush over input.sock (handled off-VSync by gl-input-rt) + AC Home pulse
        // via main-thread directive -> both share one CarPlayHidState!
        server.broadcast(&MzdInputEvent::button(
            1_000,
            MzdCarKey::CommanderPush,
            true,
            1,
        ));
        let mut pkts = Vec::new();
        let mut buf = [0u8; 64];
        let dl = Instant::now() + Duration::from_millis(250);
        while pkts.is_empty() && Instant::now() < dl {
            match hid_rx.recv(&mut buf) {
                Ok(n) => pkts.push(String::from_utf8_lossy(&buf[..n]).into_owned()),
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(_) => break,
            }
        }
        assert_eq!(pkts, vec!["K 1 0 0 0 0 0"]);

        // Reverse engages -> sync_carplay_hid_live(false) must emit EXACTLY ONE `K 0 0 0 0 0 0`!
        sync_carplay_hid_live(
            false,
            &mut carplay_hid,
            &mut multitouch,
            Some(&bridge),
            &hid_sender,
            &ui_rec,
        );
        pkts.clear();
        let dl = Instant::now() + Duration::from_millis(40);
        while Instant::now() < dl {
            match hid_rx.recv(&mut buf) {
                Ok(n) => pkts.push(String::from_utf8_lossy(&buf[..n]).into_owned()),
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(1));
                }
                Err(_) => break,
            }
        }
        assert_eq!(
            pkts,
            vec!["K 0 0 0 0 0 0"],
            "Reverse exit must emit exactly one K 0 0 0 0 0 0 with zero double-delivery"
        );

        drop(bridge);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave17a_shutdown_requested_sends_disconnect_session_preserving_bt_last() {
        use greenlight_carplay::{ContinuityMessage, ContinuityUnixConn};
        use std::os::unix::net::UnixListener;

        let dir = std::env::temp_dir().join(format!(
            "gl-w17a-shutdown-disconnect-{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("control.sock");

        let listener = UnixListener::bind(&sock_path).unwrap();
        listener.set_nonblocking(true).unwrap();

        let mut bridge = ContinuityIpcBridge::connect_at(&sock_path);
        assert!(bridge.is_connected());
        let (peer_stream, _) = listener.accept().unwrap();
        peer_stream
            .set_read_timeout(Some(Duration::from_millis(250)))
            .unwrap();
        let mut server = ContinuityUnixConn::new(peer_stream);

        assert!(!send_shutdown_carplay_disconnect(Some(&mut bridge), 42_000));
        let env = server.recv().unwrap().expect("expected DisconnectSession");
        assert_eq!(env.ts_ms, 42_000);
        assert_eq!(
            env.body,
            ContinuityMessage::Command(ContinuityCommand::DisconnectSession {
                clear_bt_last: false,
                bt_mac: None,
            })
        );
        let env2 = server
            .recv()
            .unwrap()
            .expect("expected SetAudioOutputReady(false)");
        assert_eq!(env2.ts_ms, 42_000);
        assert_eq!(
            env2.body,
            ContinuityMessage::Command(ContinuityCommand::SetAudioOutputReady { ready: false })
        );

        // Absent bridge is cleanly ignored without error.
        assert!(!send_shutdown_carplay_disconnect(None, 42_100));

        drop(bridge);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave19c_resolve_reverse_camera_signal_gates_lock_on_bound_dmabuf_and_preserves_fmvss_fault()
    {
        // When camera.sock DMABUF IPC is active, `sig=2` WITHOUT a bound DMABUF stays warming
        // (<= 1 frame, zero solid-black Frame-0 blend!).
        assert_eq!(
            resolve_reverse_camera_signal(None, 2, true, false, false),
            (false, true)
        );
        assert_eq!(
            resolve_reverse_camera_signal(Some(2), 2, true, false, false),
            (false, true)
        );

        // Once `bind_pending_camera_dmabuf()` binds a real `RG16` frame -> locked immediately!
        assert_eq!(
            resolve_reverse_camera_signal(Some(2), 2, true, true, false),
            (true, false)
        );
        assert_eq!(
            resolve_reverse_camera_signal(None, 0, true, true, false),
            (true, false)
        );

        // Wave 25: `sig == 1` is `CAM_SIGNAL_WARMING` (`ADV7182 IN_LOCK == 0`) — MUST report
        // `(false, true)` so `KodoEngine`'s single `1.5 s` monotonic warmup grace prevents instant
        // `"Camera Signal Unavailable"` flashes (`boot-005 @ 1890.164 s`)!
        assert_eq!(
            resolve_reverse_camera_signal(Some(1), 2, true, true, true),
            (false, true)
        );
        assert_eq!(
            resolve_reverse_camera_signal(None, 1, true, true, true),
            (false, true)
        );

        // Legacy SHM / `mzd-vm` (`cam_ipc_connected == false`) preserves existing lock detection.
        assert_eq!(
            resolve_reverse_camera_signal(None, 2, false, false, false),
            (true, false)
        );
        assert_eq!(
            resolve_reverse_camera_signal(None, 0, false, false, true),
            (true, false)
        );
        assert_eq!(
            resolve_reverse_camera_signal(None, 0, false, false, false),
            (false, true)
        );
    }

    #[test]
    fn wave19c_direct_overlay_eligibility_gates_scrim_overlays_reverse_and_host_ready() {
        let mut ef = KodoFrameState {
            screen: Screen::CarPlay,
            awake: true,
            wake: 1.0,
            cp_w: 1.0,
            cp_unblur: 1.0,
            night_scrim_alpha: 0.0,
            ..Default::default()
        };

        let demand_ok = is_demand_carplay_eligible(true, false, true, true, true, false, &ef);
        assert!(demand_ok);
        assert!(is_direct_overlay_carplay_eligible(demand_ok, true, &ef));
        assert!(!is_direct_overlay_carplay_eligible(demand_ok, false, &ef));
        assert!(!is_direct_overlay_carplay_eligible(false, true, &ef));

        // Night scrim > 0.001 drops back to GLES2 so dimming renders over CarPlay!
        ef.night_scrim_alpha = 0.25;
        assert!(!is_direct_overlay_carplay_eligible(demand_ok, true, &ef));

        // Volume HUD / Reverse / transitions drop `demand_eligible` -> atomic 0-seam GLES exit!
        ef.night_scrim_alpha = 0.0;
        ef.vol_phase = VolHudPhase::Shown;
        let demand_vol = is_demand_carplay_eligible(true, false, true, true, true, false, &ef);
        assert!(!demand_vol);
        assert!(!is_direct_overlay_carplay_eligible(demand_vol, true, &ef));
    }

    #[test]
    fn wave20c_boot_cached_paired_phone_hydrates_frame0_and_reconciles_bluez() {
        use greenlight_kodo::state::CarPlayLinkStatus;

        let settings = GuestSettings {
            cached_paired_devices: vec![CachedPairedDevice {
                name: "Alexander's iPhone".into(),
                address: "02:00:00:00:00:AA".into(),
            }],
            ..Default::default()
        };

        // 1. Pre-Frame-1 hydration populates `paired_devices` & `CarPlayLinkStatus::Connecting`
        //    immediately so Home Stop 0 & Standby NEVER flash `"Pair Phone"` on boot!
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        hydrate_kodo_and_subsys_from_settings(&settings, &mut engine, &mut subsys);
        assert_eq!(engine.paired_devices().len(), 1);
        assert_eq!(
            engine.paired_devices()[0].name.as_str(),
            "Alexander's iPhone"
        );
        assert_eq!(
            engine.frame().carplay_device_name.as_str(),
            "Alexander's iPhone"
        );
        assert_eq!(engine.frame().carplay_status, CarPlayLinkStatus::Connecting);

        // 2. Early pre-BlueZ empty `HalEvent::Bluetooth` (`bt_ready=false`) preserves cache!
        let mut cache_state = BootBtCacheState::new(true);
        assert!(cache_state.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            None,
            Duration::from_millis(1_850),
            false,
        ));
        assert!(cache_state.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            Some("Bluetooth initializing"),
            Duration::from_secs(10),
            false,
        ));
        // Defensive: even a malformed `bt_ready=true` + `fault=Some(...)` preserves cache!
        assert!(cache_state.should_preserve_cached_on_bt_event(
            &[],
            false,
            true,
            Some("BlueZ adapter fault"),
            Duration::from_secs(10),
            false,
        ));
        assert!(!cache_state.should_expire_grace(Duration::from_secs(4), false));

        // 3. Authoritative live BlueZ snapshot (`bt_ready=true`, `t = 4.4 s`) promotes immediately
        //    & prioritizes last connected CarPlay phone at index 0.
        let live_devs = vec![
            BluetoothDevice {
                address: "02:00:00:00:00:BB".into(),
                name: "Passenger iPhone".into(),
                connected: false,
                connecting: false,
            },
            BluetoothDevice {
                address: "02:00:00:00:00:aa".into(),
                name: "Alexander's iPhone".into(),
                connected: true,
                connecting: false,
            },
        ];
        assert!(!cache_state.should_preserve_cached_on_bt_event(
            &live_devs,
            false,
            true,
            None,
            Duration::from_millis(4_420),
            false,
        ));
        assert!(cache_state.should_sync_disk_cache(true, None, &live_devs));
        let cached_out = bt_devices_to_cached(&live_devs, None, None);
        assert_eq!(cached_out.len(), 2);
        assert_eq!(cached_out[0].name, "Alexander's iPhone");
        assert_eq!(cached_out[0].address, "02:00:00:00:00:AA");

        // 4. Post-boot BlueZ owner-loss (`bt_ready=false, devices=[]`) on Wave 21A `mzdd` NEVER
        //    wipes persisted disk cache, whereas authoritative `bt_ready=true, devices=[]` does!
        assert!(!cache_state.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            None,
            Duration::from_secs(5),
            false,
        ));
        assert!(!cache_state.should_sync_disk_cache(false, None, &[]));
        assert!(cache_state.should_sync_disk_cache(true, None, &[]));
        assert!(!cache_state.should_sync_disk_cache(true, Some("fault"), &[]));

        // 5. Wave 21C deterministic `bt_ready=true` offline DB wipe reconciliation at `T+0 ms`!
        //    (a) `!carplay_live`: reconciles immediately at `T+0 ms` (zero 8 s wait!).
        let mut instant_wipe = BootBtCacheState::new(true);
        assert!(!instant_wipe.should_preserve_cached_on_bt_event(
            &[],
            false,
            true,
            None,
            Duration::ZERO,
            false,
        ));
        assert!(instant_wipe.should_sync_disk_cache(true, None, &[]));

        //    (b) `carplay_live`: preserves cache while CarPlay is live, then reconciles on the
        //        next 1 Hz tick once CarPlay disconnects (even at `t < 8 s`, zero 8 s wait!).
        let mut deferred_wipe = BootBtCacheState::new(true);
        assert!(deferred_wipe.should_preserve_cached_on_bt_event(
            &[],
            false,
            true,
            None,
            Duration::from_millis(500),
            true,
        ));
        assert!(!deferred_wipe.should_expire_grace(Duration::from_secs(2), true));
        assert!(deferred_wipe.should_expire_grace(Duration::from_secs(2), false));
        assert!(!deferred_wipe.should_expire_grace(Duration::from_secs(3), false));

        // 6. Legacy pre-Wave-21A `mzdd` (`bt_ready=false`) fallback & fault/uninit protection:
        //    (a) Before any healthy empty `HalEvent::Bluetooth` arrives (e.g. delayed
        //        `adopt_hello_storage`), grace MUST NEVER expire or wipe disk cache at >= 8 s!
        let mut uninit = BootBtCacheState::new(true);
        assert!(!uninit.should_expire_grace(Duration::from_secs(12), false));

        //    (b) Faulted BT (`fault: Some(...)`) clears `observed_empty_hal_bt` so a transient
        //        BT init fault NEVER wipes persisted `cached_paired_devices` at >= 8 s!
        let mut faulted = BootBtCacheState::new(true);
        assert!(faulted.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            None,
            Duration::from_secs(2),
            false,
        ));
        assert!(faulted.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            Some("Bluetooth initializing"),
            Duration::from_secs(3),
            false,
        ));
        assert!(!faulted.should_expire_grace(Duration::from_secs(10), false));

        //    (c) Legacy `bt_ready=false, fault=None, devices=[]` preserves during `t < 8 s`,
        //        protects active CarPlay, and expires cleanly at `>= 8 s` when `!carplay_live`.
        let mut wiped = BootBtCacheState::new(true);
        assert!(wiped.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            None,
            Duration::from_secs(2),
            false,
        ));
        assert!(!wiped.should_expire_grace(Duration::from_secs(9), true));
        assert!(wiped.should_expire_grace(Duration::from_secs(8), false));
        assert!(!wiped.should_expire_grace(Duration::from_secs(9), false));
        assert!(wiped.should_sync_disk_cache(false, None, &[]));

        // 7. User forget/clear/pair immediately disables cache grace.
        let mut mutated = BootBtCacheState::new(true);
        mutated.on_user_mutation();
        assert!(!mutated.should_preserve_cached_on_bt_event(
            &[],
            false,
            false,
            None,
            Duration::from_secs(1),
            false,
        ));
    }

    #[test]
    fn wave22b_prepare_cold_boot_engine_deferred_timing_and_demand_cp_gate() {
        // 1. Cold boot with 0 paired phones skips Boot Veil and arms normal Home First Breath reveal.
        let mut eng_empty = KodoEngine::new_live();
        assert!(prepare_cold_boot_engine(
            &mut eng_empty,
            false,
            false,
            false,
            false
        ));
        assert!(!eng_empty.is_boot_veil_active());
        assert!(eng_empty.is_cold_boot_reveal_armed());

        // 2. Cold boot with cached paired phone arms Boot Veil directly on Frame 1!
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(prepare_cold_boot_engine(
            &mut eng, false, false, false, false
        ));
        assert!(eng.is_boot_veil_active());
        assert!(!eng.is_cold_boot_reveal_armed());

        // Deferred boot subsystems hold strictly during 250 ms revealFade, then start promptly!
        eng.step(0.016, 0.016);
        assert!(!should_start_deferred_boot_subsystems_for_frame(
            eng.frame(),
            false,
            Duration::from_millis(16),
        ));
        for i in 0..16 {
            eng.step(1.0 / 60.0, 0.032 + f64::from(i) / 60.0);
        }
        assert!(should_start_deferred_boot_subsystems_for_frame(
            eng.frame(),
            false,
            Duration::from_millis(260),
        ));

        // 3. Door-Open Stealth Pre-Wake with cached phone stays pure dark then wakes into Boot Veil.
        let mut eng_pw = KodoEngine::new_live();
        eng_pw.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng_pw,
            false,
            false,
            false,
            true
        ));
        assert!(!eng_pw.frame().awake);
        assert!(!eng_pw.is_boot_veil_active());
        eng_pw.handle_input(KodoInput::WakeSleep { awake: true }, 1.5);
        assert!(eng_pw.is_boot_veil_active());

        // 4. `is_demand_carplay_eligible` MUST stay false while Boot Veil is dissolving over CarPlay,
        //    then flip true immediately once Veil + unblur settle (preserving 100% DP-FG NV12!).
        eng.handle_input(KodoInput::CarPlayConnected(true), 2.0);
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 2.1);
        eng.step(0.05, 2.15);
        assert!(eng.frame().boot_veil_visible());
        assert!(!is_demand_carplay_eligible(
            true,
            false,
            true,
            true,
            true,
            false,
            eng.frame(),
        ));
        for i in 0..32 {
            eng.step(1.0 / 60.0, 2.20 + f64::from(i) / 60.0);
        }
        assert!(!eng.frame().boot_veil_visible());
        assert!(is_demand_carplay_eligible(
            true,
            false,
            true,
            true,
            true,
            false,
            eng.frame(),
        ));
    }

    #[test]
    fn wave22c_backlight_scale_choreography_cold_boot_veil_exit_night_reverse_and_prewake() {
        // 1. Wave 25: Cold boot with Sculpted Crest Boot Veil uses unified 50% Day & Night over 380 ms.
        let mut bl_day = BacklightScaleSync::new();
        assert_eq!(
            bl_day.initial_cold_boot_cmd(true, false, false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 50,
                ramp_ms: 380,
            })
        );
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(eng.try_arm_boot_veil());
        // Steady Veil frame emits zero duplicate commands.
        assert_eq!(bl_day.sync_for_frame(eng.frame(), false, false), None);

        // 2. Volume HUD over Veil MUST keep 50% untouched (zero brightness jump!).
        eng.handle_input(
            KodoInput::VolumeUiSync {
                display_stream: KodoAudioStream::Music,
                latched_stream: KodoAudioStream::Music,
                level: 28,
                music_muted: false,
                show_overlay: true,
                is_user_mute: false,
            },
            0.5,
        );
        assert_eq!(bl_day.sync_for_frame(eng.frame(), false, false), None);

        // 3. Wave 25: Live Day <-> Night flip while in Veil stays unified 50% (kills `boot-002`
        //    `33 -> 3250 -> 1400 -> 5000` CAN `night -> day` PWM rollercoaster!).
        assert_eq!(bl_day.sync_for_frame(eng.frame(), false, true), None);
        assert_eq!(bl_day.sync_for_frame(eng.frame(), false, false), None);
        assert_eq!(bl_day.sync_for_frame(eng.frame(), false, true), None);

        // 4. Reverse preempt snaps to 100% in 0 ms, then resumes 50% over 240 ms on exit!
        eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 1.0);
        assert_eq!(
            bl_day.sync_for_frame(eng.frame(), true, true),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 0,
            })
        );
        eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 2.0);
        assert_eq!(
            bl_day.sync_for_frame(eng.frame(), false, true),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 50,
                ramp_ms: 240,
            })
        );

        // 5. Wave 25 2-stage Veil -> CarPlay: Stage A (`ExitingToCarPlay`, 140 ms crest fade on
        //    pure black) holds 50% steady (zero premature bright flash!), then Stage B (`Inactive`)
        //    ramps 50% -> 100% over 320 ms phase-locked with CarPlay lifting out of obsidian!
        eng.handle_input(KodoInput::CarPlayConnected(true), 2.5);
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 2.6);
        assert_eq!(
            eng.boot_veil_phase(),
            greenlight_kodo::state::BootVeilPhase::ExitingToCarPlay
        );
        assert_eq!(
            bl_day.sync_for_frame(eng.frame(), false, true),
            None,
            "Stage A ExitingToCarPlay must hold 50% steady until crest finishes fading to black"
        );
        for i in 0..10 {
            eng.step(1.0 / 60.0, 2.6 + f64::from(i + 1) / 60.0);
        }
        assert_eq!(
            eng.boot_veil_phase(),
            greenlight_kodo::state::BootVeilPhase::Inactive
        );
        assert_eq!(
            bl_day.sync_for_frame(eng.frame(), false, true),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 320,
            })
        );
        assert_eq!(bl_day.sync_for_frame(eng.frame(), false, true), None);

        // 6. 0-Phone Cold Boot ramps 0 -> 100% over 280 ms strictly before CmdGuestReady.
        let mut bl_home = BacklightScaleSync::new();
        assert_eq!(
            bl_home.initial_cold_boot_cmd(false, false, false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 280,
            })
        );

        // 7. Cold Reverse skips dim completely (FMVSS 111 instant 100%).
        let mut bl_rev = BacklightScaleSync::new();
        assert_eq!(
            bl_rev.initial_cold_boot_cmd(false, true, false, false),
            None
        );

        // 8. Door-Open Stealth Pre-Wake pins `0%` before `CmdGuestReady` (zero full-Day flash on
        //    ACC ON!), stays silent while dark, preserves `0%` across a late/reconnect Hello, and
        //    ramps smoothly UP `0 -> 50% / 380 ms` on ACC ON!
        let mut bl_pw = BacklightScaleSync::new();
        let mut eng_pw = KodoEngine::new_live();
        eng_pw.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng_pw,
            false,
            false,
            false,
            true
        ));
        assert_eq!(
            bl_pw.initial_cold_boot_cmd(false, false, true, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        assert_eq!(bl_pw.sync_for_frame(eng_pw.frame(), false, false), None);
        assert_eq!(
            bl_pw.on_hal_reconnect(eng_pw.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        eng_pw.handle_input(KodoInput::WakeSleep { awake: true }, 2.0);
        assert_eq!(
            bl_pw.sync_for_frame(eng_pw.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 50,
                ramp_ms: 380,
            })
        );

        // 8b. 0-Phone Door-Open Stealth Pre-Wake pins `0%`, then ramps UP `0 -> 100% / 280 ms` on ACC ON,
        //     and resets `0% -> 100%` cleanly if pre-wake times out into shutdown before ACC ON.
        let mut bl_pw_home = BacklightScaleSync::new();
        let mut eng_pw_home = KodoEngine::new_live();
        assert!(!prepare_cold_boot_engine(
            &mut eng_pw_home,
            false,
            false,
            false,
            true
        ));
        assert_eq!(
            bl_pw_home.initial_cold_boot_cmd(false, false, true, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        assert_eq!(
            bl_pw_home.sync_for_frame(eng_pw_home.frame(), false, false),
            None
        );
        let mut bl_pw_timeout = BacklightScaleSync::new();
        assert_eq!(
            bl_pw_timeout.initial_cold_boot_cmd(false, false, true, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        assert_eq!(
            bl_pw_timeout.on_shutdown_reset(),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 0,
            })
        );
        eng_pw_home.handle_input(KodoInput::WakeSleep { awake: true }, 2.0);
        assert_eq!(
            bl_pw_home.sync_for_frame(eng_pw_home.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 280,
            })
        );

        // 9. Shutdown while dimmed resets cleanly to 100% (0 ms).
        assert_eq!(
            bl_pw.on_shutdown_reset(),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 0,
            })
        );
        assert_eq!(bl_pw.on_shutdown_reset(), None);
    }

    #[test]
    fn wave22c_p1_1_and_p1_2_hal_wire_handshake_preserves_cold_ramp_and_stealth_prewake_zero() {
        use mzd_protocol::{
            CapabilitySupport, GUEST_CAP_REVERSE_RENDER, GuestStorageBacking, GuestStorageInfo,
            HAL_SOCK_FILE, HalHello, HalServer, INPUT_SOCK_FILE, InputServer, MzdFlags,
            STATE_SHM_FILE, StateShmWriter, StateSnapshot, VehicleRegion,
        };
        use std::sync::atomic::{AtomicU64, Ordering};

        static WIRE_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

        struct CleanupDir(std::path::PathBuf);
        impl Drop for CleanupDir {
            fn drop(&mut self) {
                let _ = std::fs::remove_dir_all(&self.0);
            }
        }

        fn make_hello(guest_dir: &std::path::Path) -> HalHello {
            HalHello {
                board_id: "mazda-gen1-w22c-test".into(),
                display: [800, 480],
                has_backup_camera: true,
                has_carplay: true,
                has_tuner: true,
                has_hud: false,
                hud_support: CapabilitySupport::Verified,
                hud_live_tx_enabled: false,
                bose_amp: true,
                max_volume: 63,
                region: VehicleRegion::NorthAmerica,
                boot1_bytes: 0,
                verified_eq_mask: 0,
                verified_bcm_mask: 0,
                audio_eq: Vec::new(),
                vehicle_settings: Vec::new(),
                guest_storage: GuestStorageInfo {
                    path: guest_dir.to_string_lossy().into_owned(),
                    backing: GuestStorageBacking::Memory,
                    quota_bytes: 16 * 1024 * 1024,
                },
            }
        }

        fn drain_server_cmds(conn: &mut mzd_protocol::HalConn) -> Vec<HalCommand> {
            let mut cmds = Vec::new();
            let deadline = Instant::now() + Duration::from_millis(50);
            loop {
                match conn.try_recv() {
                    Ok(Some(HalFrame::Command { cmd, .. })) => cmds.push(cmd),
                    Ok(Some(_)) => {}
                    Ok(None) => {
                        if !cmds.is_empty() || Instant::now() >= deadline {
                            break;
                        }
                        thread::sleep(Duration::from_millis(1));
                    }
                    Err(_) => break,
                }
            }
            cmds
        }

        let seq = WIRE_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("gl-w22c-hal-wire-{}-{seq}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp run dir");
        let _guard = CleanupDir(dir.clone());

        let init_snap = StateSnapshot {
            flags: MzdFlags::HAL_READY,
            backlight_pct: 80,
            volume: 20,
            max_volume: 63,
            ..Default::default()
        };
        let _shm_w = StateShmWriter::create(&dir.join(STATE_SHM_FILE), &init_snap).unwrap();
        let mut inp_srv = InputServer::bind(&dir.join(INPUT_SOCK_FILE)).unwrap();
        let hal_srv = HalServer::bind(&dir.join(HAL_SOCK_FILE)).unwrap();
        let guest_dir = dir.join("guest");

        // --- Subtest A (P1-1): Normal Cold Boot Veil -> Initial Hello MUST NOT stomp 380 ms ramp;
        //     genuine `mzdd` drop + reconnect MUST re-sync with `ramp_ms: 0` + `GuestReady`! ---
        let mut mzd = MzdGuestClient::new(&dir);
        assert!(mzd.connect_with_wait(Duration::from_millis(50)));
        let _ = inp_srv.accept_ready();
        let mut srv_conn = hal_srv
            .accept_nonblocking()
            .unwrap()
            .expect("server accepts cold-boot hal.sock");
        srv_conn.send_hello(make_hello(&guest_dir)).unwrap();

        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(prepare_cold_boot_engine(
            &mut eng, false, false, false, false
        ));

        let mut bl = BacklightScaleSync::new();
        let mut tracker = PendingHalAckTracker::default();
        let init_cmd = bl
            .initial_cold_boot_cmd(eng.is_boot_veil_active(), false, false, false)
            .expect("cold-boot Veil ramp cmd");
        let init_bl_id = send_hal_cmd_tracked(&mut mzd, &mut tracker, init_cmd)
            .expect("tracked cold-boot SetBacklightScale");
        assert_eq!(tracker.take(init_bl_id), Some("SetBacklightScale"));
        assert!(signal_guest_ready_tracked(
            &mut mzd,
            &mut tracker,
            GUEST_CAP_REVERSE_RENDER
        ));
        assert!(mzd.is_guest_ready_sent());
        assert_eq!(tracker.take(init_bl_id + 1), Some("GuestReady"));

        let cold_cmds = drain_server_cmds(&mut srv_conn);
        assert_eq!(
            cold_cmds,
            vec![
                HalCommand::SetBacklightScale {
                    scale_pct: 50,
                    ramp_ms: 380,
                },
                HalCommand::GuestReady {
                    caps: GUEST_CAP_REVERSE_RENDER,
                },
            ]
        );

        // Loop Iteration #1 drains the initial `HalFrame::Hello` that `mzdd` queued on accept:
        // `handle_hal_hello_guest_ready` MUST NOT emit a `ramp_ms: 0` override or duplicate `GuestReady`!
        let mut frames = Vec::new();
        mzd.drain_hal(&mut frames);
        assert!(matches!(frames.as_slice(), [HalFrame::Hello(_)]));
        handle_hal_hello_guest_ready(
            &mut mzd,
            &mut tracker,
            &mut bl,
            eng.frame(),
            false,
            false,
            GUEST_CAP_REVERSE_RENDER,
        );
        assert!(
            matches!(srv_conn.try_recv(), Ok(None)),
            "initial HalFrame::Hello MUST NOT stomp active 380 ms cold-boot ramp"
        );

        // Genuine `mzdd` disconnect + reconnect resets `guest_ready_sent = false`, so the new
        // `HalFrame::Hello` MUST re-sync `SetBacklightScale(50, 0)` strictly before `GuestReady`
        // AND track both command IDs in `PendingHalAckTracker`!
        drop(srv_conn);
        mzd.drain_hal(&mut frames);
        assert!(!mzd.is_connected());
        mzd.maybe_reconnect();
        assert!(mzd.is_connected());
        assert!(!mzd.is_guest_ready_sent());

        let mut srv_conn2 = hal_srv
            .accept_nonblocking()
            .unwrap()
            .expect("server accepts reconnected hal.sock");
        srv_conn2.send_hello(make_hello(&guest_dir)).unwrap();
        mzd.drain_hal(&mut frames);
        assert!(matches!(frames.as_slice(), [HalFrame::Hello(_)]));
        tracker.clear();
        handle_hal_hello_guest_ready(
            &mut mzd,
            &mut tracker,
            &mut bl,
            eng.frame(),
            false,
            false,
            GUEST_CAP_REVERSE_RENDER,
        );
        assert!(mzd.is_guest_ready_sent());
        assert_eq!(tracker.entries.len(), 2);
        assert_eq!(tracker.entries[0].1, "SetBacklightScale");
        assert_eq!(tracker.entries[1].1, "GuestReady");
        let reconnect_cmds = drain_server_cmds(&mut srv_conn2);
        assert_eq!(
            reconnect_cmds,
            vec![
                HalCommand::SetBacklightScale {
                    scale_pct: 50,
                    ramp_ms: 0,
                },
                HalCommand::GuestReady {
                    caps: GUEST_CAP_REVERSE_RENDER,
                },
            ]
        );
        drop(srv_conn2);

        // --- Subtest B (P1-2): Door-Open Stealth Pre-Wake wire sequence ---
        //     `[SetBacklightScale(0, 0), GuestReady]` -> initial Hello (0 extra cmds) ->
        //     ACC ON `SetBacklightScale(28, 380)` -> CarPlay IDR `SetBacklightScale(100, 320)`.
        let mut mzd_pw = MzdGuestClient::new(&dir);
        assert!(mzd_pw.connect_with_wait(Duration::from_millis(50)));
        let _ = inp_srv.accept_ready();
        let mut srv_pw = hal_srv
            .accept_nonblocking()
            .unwrap()
            .expect("server accepts stealth pre-wake hal.sock");
        srv_pw.send_hello(make_hello(&guest_dir)).unwrap();

        let mut eng_pw = KodoEngine::new_live();
        eng_pw.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng_pw,
            false,
            false,
            false,
            true
        ));

        let mut bl_pw = BacklightScaleSync::new();
        let pw_init = bl_pw
            .initial_cold_boot_cmd(eng_pw.is_boot_veil_active(), false, true, false)
            .expect("stealth pre-wake must pin 0% before GuestReady");
        assert!(mzd_pw.send_cmd(pw_init).is_some());
        assert!(mzd_pw.signal_guest_ready(GUEST_CAP_REVERSE_RENDER));

        let pw_cold_cmds = drain_server_cmds(&mut srv_pw);
        assert_eq!(
            pw_cold_cmds,
            vec![
                HalCommand::SetBacklightScale {
                    scale_pct: 0,
                    ramp_ms: 0,
                },
                HalCommand::GuestReady {
                    caps: GUEST_CAP_REVERSE_RENDER,
                },
            ]
        );

        mzd_pw.drain_hal(&mut frames);
        assert!(matches!(frames.as_slice(), [HalFrame::Hello(_)]));
        let mut tracker_pw = PendingHalAckTracker::default();
        handle_hal_hello_guest_ready(
            &mut mzd_pw,
            &mut tracker_pw,
            &mut bl_pw,
            eng_pw.frame(),
            false,
            false,
            GUEST_CAP_REVERSE_RENDER,
        );
        assert!(matches!(srv_pw.try_recv(), Ok(None)));
        assert_eq!(bl_pw.sync_for_frame(eng_pw.frame(), false, false), None);

        // ACC ON wakes into Sculpted Crest Boot Veil -> ramps smoothly UP `0 -> 50% / 380 ms`!
        eng_pw.handle_input(KodoInput::WakeSleep { awake: true }, 2.0);
        let wake_cmd = bl_pw
            .sync_for_frame(eng_pw.frame(), false, false)
            .expect("ACC ON from stealth pre-wake ramps UP to 50%");
        assert!(mzd_pw.send_cmd(wake_cmd).is_some());
        assert_eq!(
            drain_server_cmds(&mut srv_pw),
            vec![HalCommand::SetBacklightScale {
                scale_pct: 50,
                ramp_ms: 380,
            }]
        );

        // CarPlay IDR arrives -> Stage A (`140 ms` ExitingToCarPlay) holds 50%, then Stage B
        // (`Inactive`) ramps `50% -> 100% / 320 ms` phase-locked with CarPlay lifting!
        eng_pw.handle_input(KodoInput::CarPlayConnected(true), 4.0);
        eng_pw.handle_input(KodoInput::CarPlayVideoReady(true), 4.1);
        assert_eq!(bl_pw.sync_for_frame(eng_pw.frame(), false, false), None);
        for i in 0..10 {
            eng_pw.step(1.0 / 60.0, 4.1 + f64::from(i + 1) / 60.0);
        }
        let exit_cmd = bl_pw
            .sync_for_frame(eng_pw.frame(), false, false)
            .expect("Stage B CarPlay lift ramps Veil exit to 100%");
        assert!(mzd_pw.send_cmd(exit_cmd).is_some());
        assert_eq!(
            drain_server_cmds(&mut srv_pw),
            vec![HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 320,
            }]
        );
    }

    #[test]
    fn wave23b_prewake_direct_carplay_pwm_320ms_and_boot_reveal_classifier() {
        use greenlight_carplay::{ButtonRouterConfig, ContinuityEvent};

        let snap = StateSnapshot {
            backlight_pct: 80,
            ..Default::default()
        };
        let waterfall = BootWaterfall::new(FlightEmitter::new("w23b-test"));

        // 1. Pre-wake + CarPlay live + IDR ready -> ACC ON wakes straight into `Screen::CarPlay`
        //    with `mode=prewake_direct_carplay` and hardware PWM `0 -> 100% / 320 ms`!
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng, false, false, false, true
        ));
        let mut bl = BacklightScaleSync::new();
        assert_eq!(
            bl.initial_cold_boot_cmd(false, false, true, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_800,
            &mut eng,
            5.8,
        );
        eng.handle_input(KodoInput::CarPlayVideoReady(true), 6.0);
        assert_eq!(bl.sync_for_frame(eng.frame(), false, false), None);

        let mut acc_emitted = false;
        apply_power_wake_sleep(
            true,
            false,
            true,
            24_500,
            24.5,
            &snap,
            80,
            &mut acc_emitted,
            &waterfall,
            &mut eng,
            &mut subsys,
        );
        assert!(acc_emitted);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(
            classify_boot_reveal_mode(eng.frame(), false),
            BootRevealMode::PrewakeDirectCarPlay
        );
        assert_eq!(
            bl.sync_for_frame(eng.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 320,
            })
        );
        // After 320 ms unblur completes, DP-FG NV12 demand CarPlay flips become immediately eligible!
        for i in 0..24 {
            eng.step(1.0 / 60.0, 24.5 + f64::from(i + 1) / 60.0);
        }
        assert!(is_demand_carplay_eligible(
            true,
            false,
            true,
            true,
            true,
            false,
            eng.frame(),
        ));

        // 2. Wave 25: Pre-wake + CarPlay live WITHOUT IDR yet -> `mode=prewake_direct_carplay`
        //    (NEVER replays Boot Veil!), holds `0%` PWM until first IDR binds, then ramps cleanly
        //    `0% -> 100% / 320 ms` phase-locked with live CarPlay lift!
        let mut eng_wait = KodoEngine::new_live();
        eng_wait.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng_wait,
            false,
            false,
            false,
            true
        ));
        let mut bl_wait = BacklightScaleSync::new();
        let _ = bl_wait.initial_cold_boot_cmd(false, false, true, false);
        let mut subsys_wait = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys_wait.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Alexander’s iPhone".into()),
                wireless: true,
            },
            5_950,
            &mut eng_wait,
            5.95,
        );
        let mut acc_wait = false;
        apply_power_wake_sleep(
            true,
            false,
            false,
            6_000,
            6.0,
            &snap,
            80,
            &mut acc_wait,
            &waterfall,
            &mut eng_wait,
            &mut subsys_wait,
        );
        assert_eq!(
            classify_boot_reveal_mode(eng_wait.frame(), false),
            BootRevealMode::PrewakeDirectCarPlay
        );
        assert_eq!(
            bl_wait.sync_for_frame(eng_wait.frame(), false, false),
            None,
            "Pre-wake direct CarPlay must hold 0% PWM while first IDR is still arriving"
        );
        assert_eq!(
            bl_wait.on_hal_reconnect(eng_wait.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        eng_wait.handle_input(KodoInput::CarPlayVideoReady(true), 6.1);
        assert_eq!(eng_wait.frame().screen, Screen::CarPlay);
        assert_eq!(
            bl_wait.sync_for_frame(eng_wait.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 320,
            })
        );

        // 3. Classifier covers remaining modes (`home_0phone`, `reverse`, `modal`).
        let eng_home = KodoEngine::new_live();
        assert_eq!(
            classify_boot_reveal_mode(eng_home.frame(), false),
            BootRevealMode::HomeZeroPhone
        );
        assert_eq!(
            classify_boot_reveal_mode(eng_home.frame(), true),
            BootRevealMode::Reverse
        );
        let mut eng_modal = KodoEngine::new_live();
        eng_modal.handle_input(
            KodoInput::SspConfirmRequest {
                device_name: greenlight_kodo::state::StackStr::from_str_trunc("iPhone"),
                passkey: 123456,
            },
            1.0,
        );
        assert_eq!(
            classify_boot_reveal_mode(eng_modal.frame(), false),
            BootRevealMode::Modal
        );
    }

    #[test]
    fn wave23e_demand_flip_state_2slot_present_rx_fifo_and_overflow() {
        let mut df = DemandFlipState::new(0.0);
        assert_eq!(df.take_present_rx(), None);

        // 2-frame burst: both RX timestamps preserved in FIFO order!
        df.note_present_rx(10_000);
        df.note_present_rx(12_500);
        assert_eq!(df.take_present_rx(), Some(10_000));
        assert_eq!(df.take_present_rx(), Some(12_500));
        assert_eq!(df.take_present_rx(), None);

        // 3rd arrival before oldest consumed drops oldest (`20_000`) and preserves `[22_000, 24_000]`.
        df.note_present_rx(20_000);
        df.note_present_rx(22_000);
        df.note_present_rx(24_000);
        assert_eq!(df.take_present_rx(), Some(22_000));
        assert_eq!(df.take_present_rx(), Some(24_000));
        assert_eq!(df.take_present_rx(), None);

        // Video reset clears queued timestamps cleanly.
        df.note_present_rx(30_000);
        df.note_present_rx(31_000);
        df.on_video_reset();
        assert_eq!(df.take_present_rx(), None);
    }

    #[test]
    fn wave25_cam_sig1_warmup_and_prewake_dark_idr_timeout_ramps_to_100pct() {
        // 1. `CAM_SIGNAL_WARMING` (`1`) across IPC and SHM NEVER flashes instant fault `(false, false)`.
        assert_eq!(
            resolve_reverse_camera_signal(Some(1), 1, true, false, false),
            (false, true)
        );
        assert_eq!(
            resolve_reverse_camera_signal(Some(1), 1, false, false, false),
            (false, true)
        );
        assert_eq!(
            resolve_reverse_camera_signal(Some(2), 2, true, true, false),
            (true, false)
        );

        // 2. Pre-wake dark IDR stall fallback: if `4.0 s` elapses without IDR, `engine` exits
        //    dark `Screen::CarPlay` -> `Screen::Home` and `BacklightScaleSync` ramps `0% -> 100% / 280 ms`
        //    so the driver is NEVER left on a dark screen!
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng, false, false, false, true
        ));
        let mut bl = BacklightScaleSync::new();
        assert_eq!(
            bl.initial_cold_boot_cmd(false, false, true, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 0,
                ramp_ms: 0,
            })
        );
        eng.handle_input(KodoInput::CarPlayConnected(true), 5.0);
        eng.handle_input(KodoInput::WakeSleep { awake: true }, 6.0);
        assert_eq!(eng.frame().screen, Screen::CarPlay);
        assert_eq!(bl.sync_for_frame(eng.frame(), false, false), None);

        // Step past 4.0 s fallback timeout -> falls back to Home -> ramps 0 -> 100% / 280 ms!
        let mut t = 6.0;
        for _ in 0..250 {
            t += 1.0 / 60.0;
            eng.step(1.0 / 60.0, t);
        }
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(
            bl.sync_for_frame(eng.frame(), false, false),
            Some(HalCommand::SetBacklightScale {
                scale_pct: 100,
                ramp_ms: 280,
            })
        );
    }

    #[test]
    fn wave25b_display_power_sync_ignores_redundant_prewake_dark_and_preserves_boot_veil() {
        use greenlight_carplay::ButtonRouterConfig;

        // 1. Exact `W25/boot-002` Pre-Wake sequence: starts in `STEALTH_DARK` (`!acc_on`),
        //    receives redundant `HalEvent::Power(acc_on=false)` updates while still dark ->
        //    `on_power_event` MUST return `(None, false)` (NOT `(Some(false), false)`!),
        //    then ACC ON (`false -> true`) wakes directly into Sculpted Mazda Crest Boot Veil
        //    (`mode=boot_veil`, NEVER `mode=home_0phone`!).
        let mut snap = StateSnapshot {
            seq: 1,
            flags: MzdFlags::STEALTH_DARK,
            backlight_pct: 80,
            ..Default::default()
        };
        let mut sync = DisplayPowerSync::from_initial_snapshot(&snap);
        assert!(sync.initial_should_sleep());
        assert!(!sync.is_power_awake());

        // Redundant `false -> false` power events during Pre-Wake MUST return `(None, false)`.
        assert_eq!(sync.on_power_event(false, true, &snap), (None, false));
        assert_eq!(sync.on_power_event(false, false, &snap), (None, false));
        assert_eq!(sync.on_power_event(true, true, &snap), (None, false));
        assert!(!sync.is_power_awake());

        // Full supervisor Boot Veil wiring mirrors `run_cmu_supervisor`:
        let mut eng = KodoEngine::new_live();
        eng.set_paired_devices(&[PairedDeviceUi::new("Alexander’s iPhone", false, true)]);
        assert!(!prepare_cold_boot_engine(
            &mut eng,
            false,
            false,
            false,
            sync.initial_should_sleep(),
        ));
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        let waterfall = BootWaterfall::new(FlightEmitter::new("w25b-test"));
        let mut acc_emitted = false;

        // Redundant Pre-Wake power events produce `None`, leaving Boot Veil armed for wake.
        for (acc_on, stealth) in [(false, true), (false, false), (true, true)] {
            let (wake_opt, clear_off) = sync.on_power_event(acc_on, stealth, &snap);
            assert_eq!((wake_opt, clear_off), (None, false));
        }

        // Real `false -> true` ACC ON wakes straight into `BootRevealMode::BootVeil`!
        snap.flags = MzdFlags::ACC_ON;
        let (wake_opt, clear_off) = sync.on_power_event(true, false, &snap);
        assert_eq!((wake_opt, clear_off), (Some(true), false));
        apply_power_wake_sleep(
            true,
            false,
            false,
            5_420,
            5.42,
            &snap,
            80,
            &mut acc_emitted,
            &waterfall,
            &mut eng,
            &mut subsys,
        );
        assert!(acc_emitted);
        assert!(eng.is_boot_veil_active());
        assert_eq!(
            classify_boot_reveal_mode(eng.frame(), false),
            BootRevealMode::BootVeil
        );

        // 2. Real `true -> false` transition emits `(Some(false), false)` ONCE; a subsequent
        //    redundant `false -> false` emits `(None, false)`; then `false -> true` with
        //    `SCREEN_OFF=1` emits `(Some(true), true)`.
        snap.flags = MzdFlags::SCREEN_OFF;
        assert_eq!(
            sync.on_power_event(false, false, &snap),
            (Some(false), false)
        );
        assert_eq!(sync.on_power_event(false, false, &snap), (None, false));
        assert_eq!(sync.on_power_event(true, false, &snap), (Some(true), true));
        assert_eq!(sync.on_power_event(true, false, &snap), (None, false));
    }

    #[test]
    fn wave27_vehicle_echo_guard_eq_suppresses_stale_confirms_and_expires() {
        let mut guard = VehicleStateEchoGuard::default();
        let mut veh = KodoVehicleState::default();
        let t0 = Instant::now();

        // 1. Rapid Bass adjustments `0 -> +1 -> +2 -> +3` with interleaved stale `0` & `+1` echoes
        //    must produce ZERO snap-backs and keep `eq_bass == 3`.
        guard.on_local_eq(&mut veh, AudioEqParam::Bass, 1, t0);
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 1);
        assert!(
            !guard.apply_hal_audio(
                &mut veh,
                false,
                [(AudioEqParam::Bass, 0)],
                t0 + Duration::from_millis(20),
            ),
            "stale pre-TX Bass=0 echo must be suppressed"
        );
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 1);

        guard.on_local_eq(
            &mut veh,
            AudioEqParam::Bass,
            2,
            t0 + Duration::from_millis(40),
        );
        guard.on_local_eq(
            &mut veh,
            AudioEqParam::Bass,
            3,
            t0 + Duration::from_millis(80),
        );
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 3);

        // Stale `+1` echo arrives 120 ms later -> suppressed, zero VehicleCapabilitiesUpdated!
        assert!(!guard.apply_hal_audio(
            &mut veh,
            false,
            [(AudioEqParam::Bass, 1)],
            t0 + Duration::from_millis(160),
        ));
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 3);

        // Unrelated EQ param & `bose_amp` in the same frame still apply while keeping Bass=3!
        assert!(guard.apply_hal_audio(
            &mut veh,
            true,
            [(AudioEqParam::Bass, 0), (AudioEqParam::Treble, 2)],
            t0 + Duration::from_millis(200),
        ));
        assert!(veh.bose_amp_present);
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 3);
        assert_eq!(veh.eq_value(AudioEqParam::Treble), 2);

        // 2. Matching echo `+3` clears pending guard immediately so a subsequent external `+2`
        //    applies right away without waiting for the 600 ms grace window!
        assert!(!guard.apply_hal_audio(
            &mut veh,
            true,
            [(AudioEqParam::Bass, 3)],
            t0 + Duration::from_millis(220),
        ));
        assert!(guard.apply_hal_audio(
            &mut veh,
            true,
            [(AudioEqParam::Bass, 2)],
            t0 + Duration::from_millis(250),
        ));
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 2);

        // 3. After 600 ms expiry without matching echo, hardware's authoritative value is accepted
        //    cleanly (no permanent desync if TAU rejected/clamped a value).
        let t_edit = t0 + Duration::from_millis(300);
        guard.on_local_eq(&mut veh, AudioEqParam::Bass, 5, t_edit);
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 5);
        assert!(!guard.apply_hal_audio(
            &mut veh,
            true,
            [(AudioEqParam::Bass, 4)],
            t_edit + Duration::from_millis(599),
        ));
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 5);
        assert!(guard.apply_hal_audio(
            &mut veh,
            true,
            [(AudioEqParam::Bass, 4)],
            t_edit + VEHICLE_ECHO_GRACE,
        ));
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 4);

        // 4. Reconnect `clear_pending()` immediately allows authoritative hardware snapshot.
        let t_reconn = t_edit + Duration::from_secs(1);
        guard.on_local_eq(&mut veh, AudioEqParam::Bass, 6, t_reconn);
        guard.clear_pending();
        assert!(guard.apply_hal_audio(
            &mut veh,
            true,
            [(AudioEqParam::Bass, 1)],
            t_reconn + Duration::from_millis(10),
        ));
        assert_eq!(veh.eq_value(AudioEqParam::Bass), 1);
    }

    #[test]
    fn wave27_vehicle_echo_guard_bcm_and_hud_brightness() {
        let mut guard = VehicleStateEchoGuard::default();
        let mut veh = KodoVehicleState::default();
        let t0 = Instant::now();

        // 1. BCM toggle & int slider: stale echoes suppressed, matching confirms, expiry accepts.
        guard.on_local_bcm(
            &mut veh,
            MzdVehicleSettingKey::WalkAwayLock,
            VehicleSettingValue::Bool(true),
            t0,
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::WalkAwayLock), 1);
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::WalkAwayLock,
            &VehicleSettingValue::Bool(false),
            t0 + Duration::from_millis(100),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::WalkAwayLock), 1);
        // Confirm match -> immediate subsequent external flip applies cleanly.
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::WalkAwayLock,
            &VehicleSettingValue::Bool(true),
            t0 + Duration::from_millis(140),
        ));
        assert!(guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::WalkAwayLock,
            &VehicleSettingValue::Bool(false),
            t0 + Duration::from_millis(160),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::WalkAwayLock), 0);

        // BCM Int expiry accepts hardware's clamped/authoritative value after 600 ms.
        guard.on_local_bcm(
            &mut veh,
            MzdVehicleSettingKey::HudHeight,
            VehicleSettingValue::Int(7),
            t0 + Duration::from_millis(200),
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudHeight), 7);
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudHeight,
            &VehicleSettingValue::Int(4),
            t0 + Duration::from_millis(799),
        ));
        assert!(guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudHeight,
            &VehicleSettingValue::Int(4),
            t0 + Duration::from_millis(800),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudHeight), 4);

        // 2. HUD brightness (`0..=100%` slider): rapid steps + stale echoes + confirm + expiry.
        let t_hud = t0 + Duration::from_secs(2);
        guard.on_local_hud_brightness(&mut veh, 80, t_hud);
        guard.on_local_hud_brightness(&mut veh, 90, t_hud + Duration::from_millis(30));
        assert_eq!(veh.hud_brightness_percent, 90);
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(60),
            t_hud + Duration::from_millis(80),
        ));
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(80),
            t_hud + Duration::from_millis(120),
        ));
        assert_eq!(veh.hud_brightness_percent, 90);
        // Matching `90` clears guard so immediate external `75` applies.
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(90),
            t_hud + Duration::from_millis(150),
        ));
        assert!(guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(75),
            t_hud + Duration::from_millis(180),
        ));
        assert_eq!(veh.hud_brightness_percent, 75);
        // Expiry after 600 ms accepts hardware value.
        guard.on_local_hud_brightness(&mut veh, 100, t_hud + Duration::from_millis(200));
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(70),
            t_hud + Duration::from_millis(799),
        ));
        assert!(guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(70),
            t_hud + Duration::from_millis(800),
        ));
        assert_eq!(veh.hud_brightness_percent, 70);

        // 3. Negative signed BCM `HudBrightness` offset (-5) must not falsely confirm on stale `0`.
        let t_neg = t0 + Duration::from_secs(4);
        guard.on_local_bcm(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            VehicleSettingValue::Int(-5),
            t_neg,
        );
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(0),
            t_neg + Duration::from_millis(50),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudBrightness), -5);
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(-5),
            t_neg + Duration::from_millis(100),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudBrightness), -5);
    }

    #[test]
    fn wave29_extended_telemetry_caps_and_signed_hud_brightness_step_echoes() {
        use mzd_protocol::{
            GUEST_CAP_BOOT_UI, GUEST_CAP_EXTENDED_TELEMETRY, GUEST_CAP_REVERSE_RENDER,
            VehicleSettingKey as MzdVehicleSettingKey, VehicleSettingValue,
        };

        // 1. Live display clients opt into GUEST_CAP_EXTENDED_TELEMETRY alongside Reverse & Boot UI.
        assert_eq!(
            guest_ready_caps_for_display(true),
            GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI | GUEST_CAP_EXTENDED_TELEMETRY
        );
        assert_eq!(guest_ready_caps_for_display(false), 0);

        // 2. Wave 29 signed -20..=+20 HudBrightness echo guard parity with mzdd-core.
        let mut veh = KodoVehicleState::default();
        let hud_slot =
            greenlight_kodo::state::vehicle_setting_key_slot(MzdVehicleSettingKey::HudBrightness)
                .unwrap();
        veh.bcm_verified[hud_slot] = true;
        veh.hud_brightness_percent = 50;

        let mut guard = VehicleStateEchoGuard::default();
        let t0 = Instant::now();

        // Setting 90% maps to signed wire step +16 (`(90*40+50)/100 - 20 = 16`).
        guard.on_local_hud_brightness(&mut veh, 90, t0);
        assert_eq!(veh.hud_brightness_percent, 90);
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudBrightness), 16);

        // Stale signed echo `+10` (75%) suppressed within 600 ms grace.
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(10),
            t0 + Duration::from_millis(80),
        ));
        assert_eq!(veh.hud_brightness_percent, 90);
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudBrightness), 16);

        // Exact Wave 29 signed confirm `+16` clears guard so immediate external `-20` (0%) applies!
        assert!(!guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(16),
            t0 + Duration::from_millis(120),
        ));
        assert!(guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            &VehicleSettingValue::Int(-20),
            t0 + Duration::from_millis(160),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudBrightness), -20);
        assert_eq!(veh.hud_brightness_percent, 0);

        // Direct signed BCM write (-12 => 20%) mirrors hud_brightness_percent cleanly.
        guard.on_local_bcm(
            &mut veh,
            MzdVehicleSettingKey::HudBrightness,
            VehicleSettingValue::Int(-12),
            t0 + Duration::from_secs(1),
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::HudBrightness), -12);
        assert_eq!(veh.hud_brightness_percent, 20);
    }

    #[test]
    fn wave29_bcm_ack_rollback_and_door_lock_mode_at5_tightening() {
        use greenlight_kodo::state::vehicle_setting_key_slot;
        use mzd_protocol::{
            AckStatus, VehicleSettingKey as MzdVehicleSettingKey, VehicleSettingValue,
        };

        let mut veh = KodoVehicleState::default();
        let dlm_slot = vehicle_setting_key_slot(MzdVehicleSettingKey::DoorLockMode).unwrap();
        let wal_slot = vehicle_setting_key_slot(MzdVehicleSettingKey::WalkAwayLock).unwrap();
        veh.bcm_verified[dlm_slot] = true;
        veh.bcm_verified[wal_slot] = true;
        veh.set_bcm_value(
            MzdVehicleSettingKey::DoorLockMode,
            &VehicleSettingValue::Int(4),
        );
        veh.set_bcm_value(
            MzdVehicleSettingKey::WalkAwayLock,
            &VehicleSettingValue::Bool(true),
        );
        assert_eq!(veh.bcm_max_values[dlm_slot], 5);

        let mut guard = VehicleStateEchoGuard::default();
        let t0 = Instant::now();

        // 1. AT5 trim rejects DoorLockMode=5 with InvalidValue -> rolls back to 4 AND tightens
        //    bcm_max_values[DoorLockMode] from 5 -> 4 so option 5 disappears cleanly!
        guard.on_local_bcm_tracked(
            &mut veh,
            42,
            MzdVehicleSettingKey::DoorLockMode,
            VehicleSettingValue::Int(5),
            t0,
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::DoorLockMode), 5);
        let res = guard.on_bcm_ack(&mut veh, 42, AckStatus::InvalidValue);
        assert_eq!(
            res,
            Some((
                MzdVehicleSettingKey::DoorLockMode,
                AckStatus::InvalidValue,
                true
            ))
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::DoorLockMode), 4);
        assert_eq!(veh.bcm_max_values[dlm_slot], 4);
        // Echo guard was cleared on rejection so immediate hardware echo (e.g. 2) applies right away.
        assert!(guard.apply_hal_vehicle_setting(
            &mut veh,
            MzdVehicleSettingKey::DoorLockMode,
            &VehicleSettingValue::Int(2),
            t0 + Duration::from_millis(20),
        ));
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::DoorLockMode), 2);

        // 2. BlockedByInterlock rollback on WalkAwayLock restores `true` immediately.
        guard.on_local_bcm_tracked(
            &mut veh,
            43,
            MzdVehicleSettingKey::WalkAwayLock,
            VehicleSettingValue::Bool(false),
            t0 + Duration::from_millis(50),
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::WalkAwayLock), 0);
        let res2 = guard.on_bcm_ack(&mut veh, 43, AckStatus::BlockedByInterlock);
        assert_eq!(
            res2,
            Some((
                MzdVehicleSettingKey::WalkAwayLock,
                AckStatus::BlockedByInterlock,
                true
            ))
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::WalkAwayLock), 1);

        // 3. Pipelined writes: cmd 50 (`2 -> 3` Ok) advances cmd 51 (`3 -> 4`) baseline to `3`,
        //    so rejecting cmd 51 rolls back to `3` (NOT stale `2`!).
        guard.on_local_bcm_tracked(
            &mut veh,
            50,
            MzdVehicleSettingKey::DoorLockMode,
            VehicleSettingValue::Int(3),
            t0 + Duration::from_millis(100),
        );
        guard.on_local_bcm_tracked(
            &mut veh,
            51,
            MzdVehicleSettingKey::DoorLockMode,
            VehicleSettingValue::Int(4),
            t0 + Duration::from_millis(110),
        );
        assert_eq!(
            guard.on_bcm_ack(&mut veh, 50, AckStatus::Ok),
            Some((MzdVehicleSettingKey::DoorLockMode, AckStatus::Ok, false))
        );
        assert_eq!(
            guard.on_bcm_ack(&mut veh, 51, AckStatus::InhibitedByReverse),
            Some((
                MzdVehicleSettingKey::DoorLockMode,
                AckStatus::InhibitedByReverse,
                true
            ))
        );
        assert_eq!(veh.bcm_value(MzdVehicleSettingKey::DoorLockMode), 3);

        // 4. Reconnect `clear_pending()` drops stale in-flight command IDs cleanly.
        guard.on_local_bcm_tracked(
            &mut veh,
            60,
            MzdVehicleSettingKey::WalkAwayLock,
            VehicleSettingValue::Bool(false),
            t0 + Duration::from_millis(200),
        );
        guard.clear_pending();
        assert_eq!(
            guard.on_bcm_ack(&mut veh, 60, AckStatus::InvalidValue),
            None
        );
        assert_eq!(
            vehicle_setting_ack_error_notice(AckStatus::BlockedByInterlock, "ignition required"),
            "Ignition required"
        );
        assert_eq!(
            vehicle_setting_ack_error_notice(AckStatus::BlockedByInterlock, "not parked"),
            "Shift to Park to change"
        );
        assert_eq!(
            vehicle_setting_ack_error_notice(AckStatus::InvalidValue, ""),
            "Option not supported on this trim"
        );
    }

    #[test]
    fn wave30_oil_mode_ack_commit_rollback_and_notice_text() {
        let dir = PathBuf::from(format!(
            "/tmp/gl-sup-w30-oilmode-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let mut storage = GuestStorage::open(dir.clone(), 4 * 1024 * 1024);
        let mut engine = KodoEngine::new_live();
        assert!(engine.vehicle_telemetry().maint_schedules.oil_flexible);
        assert!(storage.settings().maintenance_schedules.oil_flexible);

        // 1. User toggles Flexible -> Fixed (value_u8 = 1), mzdd rejects with BlockedByInterlock:
        //    both KodoEngine AND GuestStorage stay Flexible + show oil-mode-specific notice!
        engine.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
        let act_to_fixed = MaintenanceAction::set_oil_monitor_fixed();
        let ack_blocked = mzd_protocol::HalAck {
            status: AckStatus::BlockedByInterlock,
            detail: String::new(),
            persisted: false,
        };
        assert!(apply_user_maint_action_ack(
            act_to_fixed,
            &ack_blocked,
            false,
            1.0,
            &mut engine,
            &mut storage,
        ));
        assert!(engine.vehicle_telemetry().maint_schedules.oil_flexible);
        assert!(storage.settings().maintenance_schedules.oil_flexible);
        assert_eq!(
            engine.frame().status_notice.as_str(),
            "Shift to Park (IG-ON) to change oil mode"
        );

        // 2. Even if storage had been dirtied concurrently before a DisabledByPolicy rejection,
        //    rollback restores both KodoEngine and GuestStorage cleanly!
        engine.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
        let _ = storage.set_maintenance_schedules(engine.vehicle_telemetry().maint_schedules);
        assert!(!storage.settings().maintenance_schedules.oil_flexible);
        let ack_disabled = mzd_protocol::HalAck {
            status: AckStatus::DisabledByPolicy,
            detail: "live TX disabled".into(),
            persisted: false,
        };
        assert!(apply_user_maint_action_ack(
            act_to_fixed,
            &ack_disabled,
            false,
            2.0,
            &mut engine,
            &mut storage,
        ));
        assert!(engine.vehicle_telemetry().maint_schedules.oil_flexible);
        assert!(storage.settings().maintenance_schedules.oil_flexible);
        assert_eq!(engine.frame().status_notice.as_str(), "live TX disabled");

        // 3. On AckStatus::Ok, Fixed mode commits cleanly to GuestStorage!
        engine.vehicle_telemetry_mut().maint_schedules.oil_flexible = false;
        let ack_ok = mzd_protocol::HalAck {
            status: AckStatus::Ok,
            detail: String::new(),
            persisted: true,
        };
        assert!(apply_user_maint_action_ack(
            act_to_fixed,
            &ack_ok,
            false,
            3.0,
            &mut engine,
            &mut storage,
        ));
        assert!(!engine.vehicle_telemetry().maint_schedules.oil_flexible);
        assert!(!storage.settings().maintenance_schedules.oil_flexible);

        // 4. Reset action interlock keeps "Shift to Park (IG-ON) to reset" copy intact.
        assert_eq!(
            maint_action_ack_error_notice(
                MAINT_ACTION_RESET_OIL_CHANGE,
                AckStatus::BlockedByInterlock,
                "",
            ),
            "Shift to Park (IG-ON) to reset"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn pending_hal_ack_tracker_bounds_lookup_and_clear() {
        let mut tracker = PendingHalAckTracker::default();
        tracker.track(
            10,
            hal_command_label(&HalCommand::SetEq {
                param: AudioEqParam::Bass,
                value: 2,
            }),
        );
        tracker.track(
            11,
            hal_command_label(&HalCommand::SetHudBrightness { percent: 80 }),
        );
        assert_eq!(tracker.take(10), Some("SetEq"));
        assert_eq!(tracker.take(10), None);
        assert_eq!(tracker.take(11), Some("SetHudBrightness"));

        // Bounded eviction prevents unbounded growth if ACKs drop across reconnects.
        for id in 1..=(MAX_PENDING_HAL_ACKS as u32 + 5) {
            tracker.track(id, "TuneRadio");
        }
        assert_eq!(tracker.entries.len(), MAX_PENDING_HAL_ACKS);
        assert_eq!(tracker.take(1), None);
        assert_eq!(
            tracker.take(MAX_PENDING_HAL_ACKS as u32 + 5),
            Some("TuneRadio")
        );

        tracker.clear();
        assert!(tracker.entries.is_empty());
    }

    #[test]
    fn ui_set_view_carplay_preserves_post_idr_reveal_gate_and_reverse_priority() {
        use greenlight_carplay::{
            ButtonRouterConfig, ContinuityCommand, ContinuityEvent, Entity, LazyTakeScreenConfig,
            ModeTransferType,
        };
        use greenlight_compositor::ui::ActiveView;

        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new_with_lazy_take(
            ButtonRouterConfig::default(),
            None,
            LazyTakeScreenConfig {
                idle_timeout_secs: 2,
                post_idr_reveal_timeout_ms: 1_500,
            },
        );
        subsys.on_continuity_connected();
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 0.1);
        let _ = subsys.on_carplay_video_frame(1, 100, &mut engine, 0.1);
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Driver iPhone".into()),
                wireless: true,
            },
            100,
            &mut engine,
            0.1,
        );

        // Settle away on FM >= 2 s -> ScreenTakenByAccessory.
        apply_ui_set_view(
            ActiveView::Entertainment,
            false,
            1_000,
            1.0,
            &mut engine,
            &mut subsys,
        );
        assert_eq!(engine.frame().screen, Screen::Fm);
        subsys.tick(3_000, &mut engine, 3.0);
        assert!(subsys.is_screen_taken_by_accessory());

        // 1. UiEvent::SetView(CarPlay) must arm post-IDR reveal gating while holding FM crisp
        //    (never prematurely moving engine to Screen::CarPlay before fresh IDR!).
        subsys.outbox_continuity.clear();
        apply_ui_set_view(
            ActiveView::CarPlay,
            false,
            3_500,
            3.5,
            &mut engine,
            &mut subsys,
        );
        assert_eq!(
            engine.frame().screen,
            Screen::Fm,
            "SetView(CarPlay) must hold outgoing FM screen crisp until fresh IDR lands"
        );
        assert!(subsys.is_awaiting_post_idr_reveal());
        assert!(engine.is_pending_carplay_foreground());
        assert!(subsys.outbox_continuity.iter().any(|c| matches!(
            c,
            ContinuityCommand::ChangeModes { request }
                if request.screen.is_some_and(|s| s.transfer == ModeTransferType::Take && s.entity == Entity::Controller)
        )));

        // Fresh IDR frame_gen=2 reveals CarPlay cleanly!
        assert!(subsys.on_carplay_video_frame(2, 3_650, &mut engine, 3.65));
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(!subsys.is_awaiting_post_idr_reveal());
        assert!(!engine.is_pending_carplay_foreground());

        // 2. Hardware Reverse priority: SetView(CarPlay) while rev_hw == true on Screen::Reverse
        //    MUST NEVER disturb Reverse even when ScreenTakenByAccessory!
        apply_ui_set_view(
            ActiveView::Entertainment,
            false,
            10_000,
            10.0,
            &mut engine,
            &mut subsys,
        );
        subsys.tick(12_000, &mut engine, 12.0);
        assert!(subsys.is_screen_taken_by_accessory());
        subsys.sync_reverse_state(true, 12_500, &mut engine, 12.5);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        apply_ui_set_view(
            ActiveView::CarPlay,
            true,
            12_600,
            12.6,
            &mut engine,
            &mut subsys,
        );
        assert_eq!(engine.frame().screen, Screen::Reverse);
        assert!(!subsys.is_awaiting_post_idr_reveal());
    }

    #[test]
    fn display_power_sync_screen_off_wake_recovers_audio_output_ready() {
        use greenlight_carplay::{ButtonRouterConfig, ContinuityCommand};

        // Start in Door-Open Stealth Pre-Wake (`ACC_ON = 0`, `STEALTH_DARK = 1`, `SCREEN_OFF = 1`).
        let mut snap = StateSnapshot {
            seq: 1,
            flags: MzdFlags::STEALTH_DARK | MzdFlags::SCREEN_OFF,
            ..Default::default()
        };
        let mut sync = DisplayPowerSync::from_initial_snapshot(&snap);
        assert!(!sync.is_power_awake());
        assert!(sync.initial_should_sleep());

        let mut engine = KodoEngine::new_live();
        engine.handle_input(KodoInput::WakeSleep { awake: false }, 0.0);
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys.set_audio_output_ready(sync.is_power_awake());
        subsys.on_continuity_connected();
        subsys.outbox_continuity.clear();

        // Simulate missed `HalEvent::Power` across HAL reconnect: `state.shm` observes ACC ON +
        // `STEALTH_DARK=0` + `SCREEN_OFF=0` clearing -> `on_screen_off_observed` must wake, update
        // `sync.is_power_awake() == true`, and `apply_power_wake_sleep` must emit
        // `SetAudioOutputReady { ready: true }`!
        snap.seq = 2;
        snap.flags = MzdFlags::ACC_ON;
        assert!(sync.on_screen_off_observed(false, &snap));
        assert!(sync.is_power_awake());

        let wf = BootWaterfall::new(FlightEmitter::new("screen-off-wake-test"));
        let mut acc_emitted = false;
        apply_power_wake_sleep(
            true,
            false,
            false,
            2_500,
            2.5,
            &snap,
            70,
            &mut acc_emitted,
            &wf,
            &mut engine,
            &mut subsys,
        );
        assert!(subsys.is_audio_output_ready());
        assert!(
            subsys
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::SetAudioOutputReady { ready: true }))
        );

        // Also verify already-awake Kodo case: if `engine.frame().awake` is already `true`
        // (e.g., Reverse/button woke Kodo during Stealth Pre-Wake), `on_screen_off_observed`
        // clearing with `ACC_ON=1` still synchronizes `set_audio_output_ready(true)`!
        let mut snap2 = StateSnapshot {
            seq: 1,
            flags: MzdFlags::STEALTH_DARK | MzdFlags::SCREEN_OFF,
            ..Default::default()
        };
        let mut sync2 = DisplayPowerSync::from_initial_snapshot(&snap2);
        let mut subsys2 = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys2.set_audio_output_ready(sync2.is_power_awake());
        subsys2.on_continuity_connected();
        subsys2.outbox_continuity.clear();
        snap2.seq = 2;
        snap2.flags = MzdFlags::ACC_ON;
        assert!(sync2.on_screen_off_observed(false, &snap2));
        assert!(sync2.is_power_awake());
        subsys2.set_audio_output_ready(sync2.is_power_awake());
        assert!(subsys2.is_audio_output_ready());
        assert!(
            subsys2
                .outbox_continuity
                .iter()
                .any(|c| matches!(c, ContinuityCommand::SetAudioOutputReady { ready: true }))
        );
    }

    #[test]
    fn demand_flip_clear_pending_present_rx_drains_both_depth2_slots() {
        let mut df = DemandFlipState::new(0.0);
        df.note_present_rx(100_000);
        df.note_present_rx(116_667);
        df.clear_pending_present_rx();
        assert_eq!(df.take_present_rx(), None);

        // Fresh post-IDR arrival queues cleanly at slot 0 with zero stale offset.
        df.note_present_rx(500_000);
        assert_eq!(df.take_present_rx(), Some(500_000));
        assert_eq!(df.take_present_rx(), None);
    }

    #[test]
    fn critical_warning_modal_over_live_carplay_intercepts_input_ok_and_details_cleanly() {
        use greenlight_kodo::state::{NavRoute, WarningId};
        use mzd_protocol::{VehicleWarningsEvent, WARN_OIL_PRESSURE, WARN_SRC_0157};

        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys.on_continuity_connected();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Test iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        engine.step(1.0 / 60.0, 1.016);
        let _ = engine.drain_actions().count();

        let compute_live = |eng: &KodoEngine| -> bool {
            let modal = eng.frame().confirm_active.is_some()
                || !matches!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
            !modal && eng.frame().screen == Screen::CarPlay && eng.frame().carplay_live
        };

        let mut touch_clock = TouchTimestampClock::new();
        let mut multitouch = MultiTouchRouter::new();
        let mut native_touch_down = false;
        let mut carplay_hid = CarPlayHidState::default();
        let hid_sender = CarPlayHidSender::open_at(PathBuf::from("/tmp/gl-crit-warn-unused.sock"));
        let ui_rec = FlightEmitter::new("crit-warn-test");
        let now = Instant::now();

        let mut in_live_carplay = compute_live(&engine);
        assert!(in_live_carplay);

        // 1. Critical warning arrives over live CarPlay -> modal opens, in_live_carplay becomes false!
        engine.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157,
                warning_bits_lo: WARN_OIL_PRESSURE,
                ..Default::default()
            }),
            1.1,
        );
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        in_live_carplay = compute_live(&engine);
        assert!(
            !in_live_carplay,
            "Critical warning modal must disarm live CarPlay HID immediately"
        );

        // 2. CommanderPush hits OK (idx 0) -> dismisses modal & restores in_live_carplay with 0 CarPlay drop!
        dispatch_mzd_input_event(
            MzdInputEvent::button(1_200, MzdCarKey::CommanderPush, true, 1),
            now,
            1_200,
            1.2,
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            None,
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            None,
            &mut engine,
            &compute_live,
        );
        assert_eq!(engine.frame().confirm_active, None);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(
            in_live_carplay,
            "OK must restore live CarPlay immediately with 0 screen drop"
        );

        // 3. Clear + re-trigger -> Rotate CW (`Details`) + Push -> jumps to Warning Detail & calls ReturnFromCarPlay!
        engine.handle_input(KodoInput::ClearVehicleWarnings, 1.3);
        engine.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157,
                warning_bits_lo: WARN_OIL_PRESSURE,
                ..Default::default()
            }),
            1.4,
        );
        in_live_carplay = compute_live(&engine);
        assert!(!in_live_carplay);

        dispatch_mzd_input_event(
            MzdInputEvent::rotary(1_500, RotaryId::Commander, 1, 2),
            now,
            1_500,
            1.5,
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            None,
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            None,
            &mut engine,
            &compute_live,
        );
        assert_eq!(engine.frame().confirm_focus_idx, 1);

        dispatch_mzd_input_event(
            MzdInputEvent::button(1_600, MzdCarKey::CommanderPush, true, 3),
            now,
            1_600,
            1.6,
            &mut in_live_carplay,
            &mut touch_clock,
            &mut multitouch,
            None,
            &mut native_touch_down,
            &mut carplay_hid,
            &hid_sender,
            &ui_rec,
            &mut subsys,
            None,
            &mut engine,
            &compute_live,
        );
        assert_eq!(engine.frame().confirm_active, None);
        assert_eq!(engine.frame().screen, Screen::Vehicle);
        assert_eq!(
            engine.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::OilPressure)
        );
        let acts: Vec<_> = engine.drain_actions().collect();
        assert!(
            acts.iter()
                .any(|a| matches!(a, KodoAction::ReturnFromCarPlay))
        );
        subsys.return_from_carplay(1_600, &mut engine, 1.6);
        assert_eq!(
            engine.nav_route(),
            NavRoute::VehicleWarningDetail(WarningId::OilPressure),
            "subsys.return_from_carplay must preserve VehicleWarningDetail route"
        );
        assert!(
            subsys.modes.carplay_connected(),
            "CarPlay background session/audio must remain connected after opening Warning Details"
        );
    }

    #[test]
    fn critical_warning_modal_intercepts_favorites_and_cancels_inflight_home_hold() {
        use greenlight_carplay::{Entity, FavoritesMapping};
        use greenlight_kodo::state::WarningId;
        use mzd_protocol::{
            BODY_VALID_LIGHTS_WIPERS, BodyLightingWipersEvent, VehicleWarningsEvent,
            WARN_OIL_PRESSURE, WARN_SRC_0157,
        };

        let crit_oil = VehicleWarningsEvent {
            valid_mask: WARN_SRC_0157,
            warning_bits_lo: WARN_OIL_PRESSURE,
            ..Default::default()
        };

        // 1. `CarKey::Favorites` under BOTH `ToggleCarPlayGreenlight` AND `NativeFavorites` over
        //    live CarPlay must dismiss/advance the CriticalWarning modal cleanly without leaving
        //    CarPlay or switching to FM Radio underneath the modal!
        for fav_map in [
            FavoritesMapping::ToggleCarPlayGreenlight,
            FavoritesMapping::NativeFavorites,
        ] {
            let mut engine = KodoEngine::new_live();
            let cfg = ButtonRouterConfig {
                favorites_mapping: fav_map,
                ..ButtonRouterConfig::default()
            };
            let mut subsys = GuestSubsystems::new(cfg, None);
            subsys.on_continuity_connected();
            subsys.on_continuity_event(
                ContinuityEvent::SessionState {
                    connected: true,
                    device_name: Some("Test iPhone".into()),
                    wireless: true,
                },
                1_000,
                &mut engine,
                1.0,
            );
            engine.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
            engine.step(1.0 / 60.0, 1.016);
            let _ = engine.drain_actions().count();

            let compute_live = |eng: &KodoEngine| -> bool {
                let modal = eng.frame().confirm_active.is_some()
                    || !matches!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
                !modal && eng.frame().screen == Screen::CarPlay && eng.frame().carplay_live
            };
            let mut touch_clock = TouchTimestampClock::new();
            let mut multitouch = MultiTouchRouter::new();
            let mut native_touch_down = false;
            let mut carplay_hid = CarPlayHidState::default();
            let hid_sender =
                CarPlayHidSender::open_at(PathBuf::from("/tmp/gl-crit-warn-fav-unused.sock"));
            let ui_rec = FlightEmitter::new("crit-warn-fav");
            let now = Instant::now();

            // Queue 2 critical warnings over live CarPlay
            engine.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.1);
            engine.handle_input(
                KodoInput::BodyLightingWipersUpdated(BodyLightingWipersEvent {
                    valid_mask: BODY_VALID_LIGHTS_WIPERS,
                    brake_fluid_level: 1,
                    ..Default::default()
                }),
                1.12,
            );
            let mut in_live_carplay = compute_live(&engine);
            assert!(!in_live_carplay);

            // Press #1 Favorites -> advances OilPressure -> BrakeFluidLow, stays on CarPlay!
            dispatch_mzd_input_event(
                MzdInputEvent::button(1_200, MzdCarKey::Favorites, true, 1),
                now,
                1_200,
                1.2,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                None,
                &mut engine,
                &compute_live,
            );
            assert_eq!(
                engine.frame().confirm_active,
                Some(ConfirmKind::CriticalWarning {
                    id: WarningId::BrakeFluidLow
                }),
                "Favorites ({fav_map:?}) must advance to 2nd Critical warning"
            );
            assert_eq!(engine.frame().screen, Screen::CarPlay);
            assert_eq!(subsys.modes.screen_owner(), Entity::Controller);

            // Press #2 Favorites -> dismisses BrakeFluidLow cleanly and restores live CarPlay!
            dispatch_mzd_input_event(
                MzdInputEvent::button(1_400, MzdCarKey::Favorites, true, 2),
                now,
                1_400,
                1.4,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                None,
                &mut engine,
                &compute_live,
            );
            assert_eq!(engine.frame().confirm_active, None);
            assert_eq!(engine.frame().screen, Screen::CarPlay);
            assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
            assert!(
                in_live_carplay,
                "Favorites ({fav_map:?}) must restore live CarPlay with 0 screen drop"
            );
        }

        // 2. In-flight `CarKey::Home` pressed BEFORE CriticalWarning arrives: neither 600 ms
        //    long-press timer (`subsys.tick`) nor Home key-up (`pressed = false`) may leak
        //    navigation or `AcHomePulse` behind the modal!
        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys.on_continuity_connected();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Test iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        engine.step(1.0 / 60.0, 1.016);
        let _ = engine.drain_actions().count();

        // Driver starts holding CarKey::Home while on live CarPlay (t = 1_500 ms).
        subsys.handle_button(MzdCarKey::Home, true, 1_500, &mut engine, 1.5);

        // CriticalWarning arrives 100 ms later while Home is still held down!
        engine.handle_input(KodoInput::VehicleWarningsUpdated(crit_oil), 1.6);
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        subsys.outbox_continuity.clear();
        subsys.outbox_directives.clear();

        // Advance past 600 ms long-press threshold (`t = 2_300 ms`): tick MUST cancel pending Home!
        subsys.tick(2_300, &mut engine, 2.3);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        assert!(
            subsys.outbox_directives.is_empty(),
            "in-flight Home hold tick must not emit directives behind CriticalWarning: {:?}",
            subsys.outbox_directives
        );

        // Release Home (`pressed = false`) while modal is still open -> zero Screen::Home switch!
        subsys.handle_button(MzdCarKey::Home, false, 2_350, &mut engine, 2.35);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.modes.screen_owner(), Entity::Controller);
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
    }

    #[test]
    fn carplay_active_finger_drag_never_fabricates_touch_down_on_critical_warning_modal() {
        use greenlight_kodo::layout::confirm_action_hit_rect;
        use greenlight_kodo::state::WarningId;
        use mzd_protocol::{VehicleWarningsEvent, WARN_OIL_PRESSURE, WARN_SRC_0157};

        let mut engine = KodoEngine::new_live();
        let mut subsys = GuestSubsystems::new(ButtonRouterConfig::default(), None);
        subsys.on_continuity_connected();
        subsys.on_continuity_event(
            ContinuityEvent::SessionState {
                connected: true,
                device_name: Some("Test iPhone".into()),
                wireless: true,
            },
            1_000,
            &mut engine,
            1.0,
        );
        engine.handle_input(KodoInput::CarPlayVideoReady(true), 1.0);
        engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), 1.0);
        engine.step(1.0 / 60.0, 1.016);
        let _ = engine.drain_actions().count();

        let compute_live = |eng: &KodoEngine| -> bool {
            let modal = eng.frame().confirm_active.is_some()
                || !matches!(eng.frame().lifecycle_op_visible, LifecycleOpState::Idle);
            !modal && eng.frame().screen == Screen::CarPlay && eng.frame().carplay_live
        };
        let mut touch_clock = TouchTimestampClock::new();
        let mut multitouch = MultiTouchRouter::new();
        let mut native_touch_down = false;
        let mut carplay_hid = CarPlayHidState::default();
        let hid_sender =
            CarPlayHidSender::open_at(PathBuf::from("/tmp/gl-crit-warn-touch-unused.sock"));
        let ui_rec = FlightEmitter::new("crit-warn-touch");
        let now = Instant::now();
        let mut in_live_carplay = compute_live(&engine);
        assert!(in_live_carplay);

        let (ok_x, ok_y) = confirm_action_hit_rect(2, 0).center();
        let (ok_ix, ok_iy) = (ok_x as i16, ok_y as i16);

        // 1. Driver is actively panning live CarPlay directly over the future `OK` button area.
        for (ts_ms, phase, seq) in [
            (1_100u32, InputPhase::Down, 1u32),
            (1_110, InputPhase::Move, 2),
        ] {
            dispatch_mzd_input_event(
                MzdInputEvent::touch(ts_ms, 0, phase, ok_ix, ok_iy, seq),
                now,
                u64::from(ts_ms),
                f64::from(ts_ms) * 1e-3,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                None,
                &mut engine,
                &compute_live,
            );
        }
        assert!(!native_touch_down);

        // 2. Unsolicited CriticalWarning arrives over live CarPlay while finger is STILL on glass!
        engine.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157,
                warning_bits_lo: WARN_OIL_PRESSURE,
                ..Default::default()
            }),
            1.115,
        );
        in_live_carplay = compute_live(&engine);
        assert!(!in_live_carplay);
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );

        // 3. Subsequent 100 Hz LVDS orphan Move + Up from the pre-modal CarPlay finger MUST NOT
        //    fabricate a synthetic Down or silently dismiss `OK`!
        for (ts_ms, phase, seq) in [
            (1_120u32, InputPhase::Move, 3u32),
            (1_130, InputPhase::Move, 4),
            (1_150, InputPhase::Up, 5),
        ] {
            dispatch_mzd_input_event(
                MzdInputEvent::touch(ts_ms, 0, phase, ok_ix, ok_iy, seq),
                now,
                u64::from(ts_ms),
                f64::from(ts_ms) * 1e-3,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                None,
                &mut engine,
                &compute_live,
            );
        }
        assert!(
            !native_touch_down,
            "orphan pre-modal Move/Up must never arm native_touch_down"
        );
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            }),
            "pre-modal CarPlay drag + lift over OK must NOT silently dismiss CriticalWarning"
        );

        // 4. Genuine fresh Down + Cancel does NOT dismiss; fresh Down + Up on OK dismisses cleanly!
        for (ts_ms, phase, seq) in [
            (1_200u32, InputPhase::Down, 6u32),
            (1_220, InputPhase::Cancel, 7),
        ] {
            dispatch_mzd_input_event(
                MzdInputEvent::touch(ts_ms, 0, phase, ok_ix, ok_iy, seq),
                now,
                u64::from(ts_ms),
                f64::from(ts_ms) * 1e-3,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                None,
                &mut engine,
                &compute_live,
            );
        }
        assert!(!native_touch_down);
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            }),
            "InputPhase::Cancel must map to TouchEventKind::Cancel, not Up"
        );

        for (ts_ms, phase, seq) in [
            (1_300u32, InputPhase::Down, 8u32),
            (1_330, InputPhase::Up, 9),
        ] {
            dispatch_mzd_input_event(
                MzdInputEvent::touch(ts_ms, 0, phase, ok_ix, ok_iy, seq),
                now,
                u64::from(ts_ms),
                f64::from(ts_ms) * 1e-3,
                &mut in_live_carplay,
                &mut touch_clock,
                &mut multitouch,
                None,
                &mut native_touch_down,
                &mut carplay_hid,
                &hid_sender,
                &ui_rec,
                &mut subsys,
                None,
                &mut engine,
                &compute_live,
            );
        }
        assert_eq!(engine.frame().confirm_active, None);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert!(in_live_carplay);
    }

    #[test]
    fn ssp_request_b_during_reverse_does_not_reject_brand_new_pending_ssp_addr() {
        use greenlight_kodo::state::WarningId;
        use mzd_protocol::{VehicleWarningsEvent, WARN_OIL_PRESSURE, WARN_SRC_0157};

        let mut engine = KodoEngine::new_live();
        // 1. Phone A SSP arrives -> pending_ssp_addr = "AA:AA"
        let mut pending_ssp_addr = Some("AA:AA".to_string());
        assert_eq!(pending_ssp_addr.as_deref(), Some("AA:AA"));
        apply_bt_ssp_to_kodo(&mut engine, "Phone A", 111_111, 1.0);
        let _ = engine.drain_actions().count();

        // 2. CriticalWarning arrives (stashes Phone A in paused_confirm), then Reverse engages!
        engine.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157,
                warning_bits_lo: WARN_OIL_PRESSURE,
                ..Default::default()
            }),
            1.1,
        );
        assert_eq!(
            engine.frame().confirm_active,
            Some(ConfirmKind::CriticalWarning {
                id: WarningId::OilPressure
            })
        );
        engine.handle_input(KodoInput::ReverseChanged { engaged: true }, 1.2);
        engine.handle_input(
            KodoInput::VehicleWarningsUpdated(VehicleWarningsEvent {
                valid_mask: WARN_SRC_0157,
                warning_bits_lo: 0,
                ..Default::default()
            }),
            1.25,
        );
        let _ = engine.drain_actions().count();

        // 3. Brand-new Phone B SSP arrives during Reverse: supervisor overwrites pending_ssp_addr
        //    to "BB:BB" BEFORE calling apply_bt_ssp_to_kodo!
        pending_ssp_addr = Some("BB:BB".to_string());
        apply_bt_ssp_to_kodo(&mut engine, "Phone B", 222_222, 1.3);

        // Drain actions exactly as supervisor.rs:5856 does: MUST NOT pop/reject "BB:BB"!
        for act in engine.drain_actions() {
            if let KodoAction::RespondSspConfirm { accepted } = act {
                let addr = pending_ssp_addr.take();
                panic!(
                    "brand-new BtSspRequest(B) must NEVER emit RespondSspConfirm(accepted={accepted}) for addr={addr:?}"
                );
            }
        }
        assert_eq!(
            pending_ssp_addr.as_deref(),
            Some("BB:BB"),
            "pending_ssp_addr for Phone B must stay intact for user confirmation after Reverse exits"
        );

        // 4. Reverse exits -> Phone B passkey appears cleanly; user accepts -> sends accepted=true for "BB:BB"!
        engine.handle_input(KodoInput::ReverseChanged { engaged: false }, 1.4);
        assert!(
            matches!(
                engine.frame().confirm_active,
                Some(ConfirmKind::SspPasskey {
                    passkey: 222_222,
                    device_name,
                }) if device_name.as_str() == "Phone B"
            ),
            "expected Phone B SspPasskey after Reverse exit, got {:?}",
            engine.frame().confirm_active
        );
        engine.handle_input(KodoInput::CommanderRotate(1), 1.5); // focus Pair
        engine.handle_input(
            KodoInput::KeyPress(greenlight_kodo::state::HardKey::CommanderPush),
            1.55,
        );
        let mut responded = None;
        for act in engine.drain_actions() {
            if let KodoAction::RespondSspConfirm { accepted } = act {
                responded = Some((pending_ssp_addr.take(), accepted));
            }
        }
        assert_eq!(responded, Some((Some("BB:BB".to_string()), true)));
    }
}
