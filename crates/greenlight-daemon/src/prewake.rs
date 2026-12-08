//! Door-Unlock Headless Pre-Wake Runtime Coordinator (Issue #3 / #31 Track 2).
//!
//! Strictly opt-in (`--enable-prewake` or `GREENLIGHT_ENABLE_PREWAKE=1`, defaulting OFF)
//! so v1.0 daily-driver behavior stays 100% untouched until live in-car BCM door-unlock
//! CAN capture and DPS-150 ATOD calibration are verified.
//!
//! ## Safety & Automotive Invariants
//! 1. **Fail-Closed Opt-In & Calibration:** Defaults OFF. Even when enabled, ATOD
//!    `BatteryVoltageMv` readings are ignored unless a validated Layer-1 [`AtodCalibration`]
//!    is loaded (auto-defaulting to RAM-staged `/etc/greenlight/atod-calibration.json` or explicit
//!    `--atod-calibration` / `GREENLIGHT_ATOD_CALIBRATION`), and pre-wake refuses entry whenever
//!    battery telemetry is missing, stale (`> 10 s`), implausible (`0xFFFF`), or `< 11_800 mV`
//!    (floored `>= 11_500 mV`, `1.5 s` solenoid-dip debounce, `+400 mV` re-entry hysteresis,
//!    hard `<= 50 s` Mazda Gen-1 empirical ceiling per ignition-off cycle).
//! 2. **Stealth Pre-Wake:** Locks LVDS hardware backlight to `0`, Kodo scrim to `255`, and
//!    system-wide audio mute (`AudioDspRouter::set_stealth_mute(true)`) across ALL streams
//!    (Media, Navigation, Chime, Voice, Telephony) throughout `HeadlessPreWake`.
//! 3. **FMVSS 111 `0 ms` Reverse Override:** Engaging Reverse from ANY state (`ColdSleep`,
//!    `HeadlessPreWake`, `PreWakeTimedOut`, `PoweringDown`) unconditionally wakes backlight
//!    `>= 2500` in `0 ms`, switches Kodo to `Screen::Reverse`, asserts VIP `PowerHold`, and
//!    inhibits sleep/powerdown until Reverse disengages — while preserving any pending
//!    `LowVoltage` or `Thermal` shutdown to resume immediately on Reverse exit.
//! 4. **VIP Defense-in-Depth Ceiling:** Even if the UI thread ever stalls while holding
//!    `prewake_hold_power`, the VIP loop enforces an independent `53 s` ceiling
//!    (`MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS + 3 s`) while ACC is OFF and Reverse is disengaged —
//!    finishing cleanly inside Mazda Gen-1's empirical `60.0 s` post-`0x0041` (`63.82 s` post-ACC-OFF)
//!    Renesas VIP hard-cut so the 12V battery can never drain and clean powerdown completes first.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use crate::persistence::{MAX_CONFIG_FILE_BYTES, read_bounded_regular_file};
#[cfg(any(target_os = "linux", test))]
pub use crate::persistence::load_atod_calibration_file;
use crate::postdrive::DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH;
use crate::subsystems::DaemonSubsystems;
use greenlight_fastconnect::prewake::{
    BacklightReason, MIN_PREWAKE_TIMEOUT_MS, MIN_REVERSE_BRIGHTNESS, PreWakeAction, PreWakeConfig,
    PreWakeController, PreWakeEvent, PreWakeState,
};
use greenlight_hal::{
    CameraEvent, CarEvent, IgnitionState, PowerCommand, PowerEvent, ReverseSource, ShutdownReason,
};
use greenlight_hal_mazda_gen1::audio::AudioHardware;
use greenlight_hal_mazda_gen1::backlight::BacklightSink;
use greenlight_hal_mazda_gen1::vip::{
    DoorUnlockRule, MSG_MAP_NORMAL_MODE, MSG_MAP_POWERDOWN_READY, MSG_POWER_HOLD, VipMessage,
};
use greenlight_kodo::state::{KodoEngine, KodoInput};
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// Hard queue cap on VIP -> PreWake HAL events so VIP `DO_WDI` never blocks or allocates unboundedly.
const MAX_VIP_PREWAKE_QUEUE: usize = 128;
/// Normal v1.0 ACC-OFF debounce duration before VIP deep-sleep powerdown (6 s).
pub const NORMAL_ACC_OFF_DEBOUNCE: Duration = Duration::from_secs(6);
/// Default single pre-wake attempt timeout on Mazda Gen-1 (30 s): ample window for door-open
/// wireless CarPlay BT/Wi-Fi handoff while guaranteeing clean `0.002 A` deep sleep with zero
/// battery drain if the driver grabbed something from the car without turning ACC ON.
pub const DEFAULT_MAZDA_GEN1_PREWAKE_TIMEOUT_MS: u64 = 30_000;
/// Empirical Mazda Gen-1 pre-wake hard timeout ceiling (50 s), finishing with `>= 10 s` margin
/// before the Renesas VIP hard-cut at `60.0 s` post-`0x0041` (`63.82 s` post-ACC-OFF).
pub const MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS: u64 = 50_000;
/// Independent VIP-thread hardware ceiling (53 s) on pre-wake `PowerHold` while ACC is OFF,
/// sitting strictly inside the empirical `53.8 s` safe hold max / `60.0 s` VIP hard-cut.
pub const VIP_PREWAKE_HARD_CEILING: Duration =
    Duration::from_millis(MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS + 3_000);

/// Runtime configuration parsed from CLI flags and environment variables.
///
/// `enabled` defaults strictly to `false` (v1.0 zero-impact opt-in).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreWakeRuntimeConfig {
    /// Master opt-in switch (`--enable-prewake` or `GREENLIGHT_ENABLE_PREWAKE=1`). Default: `false`.
    pub enabled: bool,
    /// Optional path to bench-verified DPS-150 `AtodCalibration` JSON (`--atod-calibration`).
    pub atod_calibration_path: Option<PathBuf>,
    /// Optional path to in-car verified `DoorUnlockRule` JSON (`--prewake-door-rule`).
    pub door_unlock_rule_path: Option<PathBuf>,
    /// Single pre-wake attempt timeout in ms (`--prewake-timeout-ms`, clamped `5_000..=50_000`).
    pub prewake_timeout_ms: u64,
    /// Minimum 12V battery threshold in mV (`--prewake-min-battery-mv`, floored `>= 11_500`).
    pub min_battery_mv: u16,
    /// Smooth ACC-ON backlight reveal ramp in ms (`--prewake-reveal-ramp-ms`, capped `<= 2_000`).
    pub reveal_ramp_ms: u32,
    /// FMVSS 111 reverse wake brightness (clamped `2500..=5000`).
    pub reverse_brightness: u16,
    /// Start in stealth dark `ColdSleep` standby when ACC is OFF at boot (`--prewake-start-standby`
    /// or hardware `DI_ACC_SENSE` GPIO106 HIGH).
    pub start_in_standby: bool,
    /// Opt-in bench/HIL UDP control commands (`--prewake-bench-ctl` or `GREENLIGHT_PREWAKE_BENCH_CTL=1`).
    /// Must remain `false` in production so localhost UDP can never inject synthetic voltage/wake frames!
    pub allow_bench_control: bool,
}

impl Default for PreWakeRuntimeConfig {
    fn default() -> Self {
        let base = PreWakeConfig::default();
        Self {
            enabled: false,
            atod_calibration_path: None,
            door_unlock_rule_path: None,
            prewake_timeout_ms: DEFAULT_MAZDA_GEN1_PREWAKE_TIMEOUT_MS,
            min_battery_mv: base.min_battery_mv,
            reveal_ramp_ms: base.reveal_ramp_ms,
            reverse_brightness: base.reverse_brightness,
            start_in_standby: false,
            allow_bench_control: false,
        }
    }
}

impl PreWakeRuntimeConfig {
    /// Parse configuration from process environment variables and CLI arguments.
    pub fn from_env_and_args(args: &[String]) -> Self {
        let env_map: Vec<(String, String)> = std::env::vars().collect();
        Self::from_env_slice_and_args(&env_map, args)
    }

    /// Deterministic parser accepting explicit env pairs and CLI args (for unit tests).
    pub fn from_env_slice_and_args(env: &[(String, String)], args: &[String]) -> Self {
        let get_env = |key: &str| -> Option<&str> {
            env.iter()
                .find(|(k, _)| k == key)
                .map(|(_, v)| v.as_str())
        };
        let is_truthy = |s: &str| matches!(s, "1" | "true" | "TRUE" | "yes" | "YES");

        let mut cfg = Self::default();
        if get_env("GREENLIGHT_ENABLE_PREWAKE").is_some_and(is_truthy) {
            cfg.enabled = true;
        }
        if let Some(p) = get_env("GREENLIGHT_ATOD_CALIBRATION")
            && !p.trim().is_empty()
        {
            cfg.atod_calibration_path = Some(PathBuf::from(p.trim()));
        }
        if let Some(p) = get_env("GREENLIGHT_PREWAKE_DOOR_RULE")
            && !p.trim().is_empty()
        {
            cfg.door_unlock_rule_path = Some(PathBuf::from(p.trim()));
        }
        if let Some(v) = get_env("GREENLIGHT_PREWAKE_TIMEOUT_MS")
            && let Ok(ms) = v.trim().parse::<u64>()
        {
            cfg.prewake_timeout_ms = ms;
        }
        if let Some(v) = get_env("GREENLIGHT_PREWAKE_MIN_BATTERY_MV")
            && let Ok(mv) = v.trim().parse::<u16>()
        {
            cfg.min_battery_mv = mv;
        }
        if let Some(v) = get_env("GREENLIGHT_PREWAKE_REVEAL_RAMP_MS")
            && let Ok(ms) = v.trim().parse::<u32>()
        {
            cfg.reveal_ramp_ms = ms.min(2_000);
        }
        if get_env("GREENLIGHT_PREWAKE_START_STANDBY").is_some_and(is_truthy) {
            cfg.start_in_standby = true;
        }
        if get_env("GREENLIGHT_PREWAKE_BENCH_CTL").is_some_and(is_truthy) {
            cfg.allow_bench_control = true;
        }

        let mut i = 0;
        while i < args.len() {
            match args[i].as_str() {
                "--enable-prewake" => {
                    cfg.enabled = true;
                }
                "--disable-prewake" => {
                    cfg.enabled = false;
                }
                "--atod-calibration" => {
                    if let Some(val) = args.get(i + 1)
                        && !val.trim().is_empty()
                    {
                        cfg.atod_calibration_path = Some(PathBuf::from(val.trim()));
                        i += 1;
                    }
                }
                "--prewake-door-rule" => {
                    if let Some(val) = args.get(i + 1)
                        && !val.trim().is_empty()
                    {
                        cfg.door_unlock_rule_path = Some(PathBuf::from(val.trim()));
                        i += 1;
                    }
                }
                "--prewake-timeout-ms" => {
                    if let Some(val) = args.get(i + 1)
                        && let Ok(ms) = val.trim().parse::<u64>()
                    {
                        cfg.prewake_timeout_ms = ms;
                        i += 1;
                    }
                }
                "--prewake-min-battery-mv" => {
                    if let Some(val) = args.get(i + 1)
                        && let Ok(mv) = val.trim().parse::<u16>()
                    {
                        cfg.min_battery_mv = mv;
                        i += 1;
                    }
                }
                "--prewake-reveal-ramp-ms" => {
                    if let Some(val) = args.get(i + 1)
                        && let Ok(ms) = val.trim().parse::<u32>()
                    {
                        cfg.reveal_ramp_ms = ms.min(2_000);
                        i += 1;
                    }
                }
                "--prewake-start-standby" => {
                    cfg.start_in_standby = true;
                }
                "--prewake-bench-ctl" => {
                    cfg.allow_bench_control = true;
                }
                _ => {}
            }
            i += 1;
        }

        cfg.prewake_timeout_ms = cfg
            .prewake_timeout_ms
            .clamp(MIN_PREWAKE_TIMEOUT_MS, MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS);

        // Auto-default RAM-staged Mazda Gen-1 ATOD calibration strictly when pre-wake is opted in.
        if cfg.enabled && cfg.atod_calibration_path.is_none() {
            cfg.atod_calibration_path = Some(PathBuf::from(DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH));
        }

        // Fail-closed: bench control is never active if pre-wake itself is disabled.
        if !cfg.enabled {
            cfg.allow_bench_control = false;
        }
        cfg
    }

    /// Build the pure [`PreWakeConfig`] passed into [`PreWakeController`], clamped to Mazda Gen-1's
    /// empirical `<= 50 s` VIP hard-cut margin (`prewake_timeout_ms` & `cumulative_prewake_budget_ms`).
    pub fn to_controller_config(&self) -> PreWakeConfig {
        let clamped_timeout_ms = self
            .prewake_timeout_ms
            .clamp(MIN_PREWAKE_TIMEOUT_MS, MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS);
        PreWakeConfig {
            enabled: self.enabled,
            prewake_timeout_ms: clamped_timeout_ms,
            cumulative_prewake_budget_ms: MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS,
            min_battery_mv: self.min_battery_mv,
            reveal_ramp_ms: self.reveal_ramp_ms.min(2_000),
            reverse_brightness: self.reverse_brightness.max(MIN_REVERSE_BRIGHTNESS),
            ..PreWakeConfig::default()
        }
    }
}

/// Safely load and validate an in-car verified Layer-1 [`DoorUnlockRule`] JSON file.
/// Rejects symlinks, oversized files (`> 64 KiB`), parse errors, and reserved VIP MsgIDs.
pub fn load_door_unlock_rule_file(path: &Path) -> Result<DoorUnlockRule, String> {
    let bytes = read_bounded_regular_file(path, MAX_CONFIG_FILE_BYTES, false)?;
    let rule: DoorUnlockRule = serde_json::from_slice(&bytes)
        .map_err(|e| format!("invalid DoorUnlockRule JSON '{}': {e}", path.display()))?;
    if !rule.is_valid() {
        return Err(format!(
            "DoorUnlockRule '{}' failed validation (msg_id=0x{:04x}, offset={}, mask=0x{:02x})",
            path.display(),
            rule.msg_id,
            rule.byte_offset,
            rule.mask
        ));
    }
    Ok(rule)
}

/// Read Mazda Gen-1 hardware `DI_ACC_SENSE` (`gpio106`, active-LOW: `0` = ACC ON, `1` = ACC OFF)
/// from sysfs, explicitly exporting the pin and enforcing `direction = "in"` and `active_low = "0"`
/// so a cold Direct-IBC boot (where IBC leaves `GPIO4_GDIR[10] = 1, DR = 0` driving the line LOW)
/// releases the output driver before sampling and never reports a stuck false ACC-ON.
///
/// Fails closed (`None`) if the pin cannot be verified as an uninverted input.
#[cfg(any(target_os = "linux", test))]
fn probe_sysfs_acc_on(gpio_root: &Path, gpio: u32) -> Option<bool> {
    use std::io::ErrorKind;

    let gpio_dir = gpio_root.join(format!("gpio{gpio}"));
    let val_path = gpio_dir.join("value");
    if !val_path.exists() {
        let export_path = gpio_root.join("export");
        if let Err(e) = std::fs::write(&export_path, format!("{gpio}\n"))
            && e.kind() != ErrorKind::ResourceBusy
            && !val_path.exists()
        {
            return None;
        }
        if !val_path.exists() {
            return None;
        }
    }

    let dir_path = gpio_dir.join("direction");
    let was_in = std::fs::read_to_string(&dir_path)
        .ok()
        .is_some_and(|s| s.trim() == "in");
    if std::fs::write(&dir_path, "in\n").is_ok() {
        if !was_in {
            // Release IBC's OUT-LOW driver and let external pull-up / comparator settle before sampling.
            std::thread::sleep(Duration::from_micros(200));
        }
    } else if !was_in {
        // Never trust `value` from an output or unverifiable direction!
        return None;
    }

    let active_low_path = gpio_dir.join("active_low");
    if active_low_path.exists() {
        let was_raw_polarity = std::fs::read_to_string(&active_low_path)
            .ok()
            .is_some_and(|s| s.trim() == "0");
        if std::fs::write(&active_low_path, "0\n").is_err() && !was_raw_polarity {
            return None;
        }
    }

    let raw = std::fs::read_to_string(&val_path).ok()?;
    match raw.trim() {
        "0" => Some(true),  // active-LOW: 0 = ACC ON
        "1" => Some(false), // active-LOW: 1 = ACC OFF
        _ => None,
    }
}

/// Read Mazda Gen-1 hardware `DI_ACC_SENSE` (`gpio106`, active-LOW: `0` = ACC ON, `1` = ACC OFF)
/// via `/sys/class/gpio`, exporting and forcing `direction = "in"` + `active_low = "0"` first.
/// Returns `None` if unreadable/unexported or if input direction cannot be ensured.
#[cfg(target_os = "linux")]
pub fn probe_hw_acc_on() -> Option<bool> {
    probe_sysfs_acc_on(
        Path::new("/sys/class/gpio"),
        greenlight_hal_mazda_gen1::vip::HW_ACC_SENSE_GPIO,
    )
}

/// Resolve whether the daemon should initialize in dark stealth standby (`acc_on == false`).
pub fn resolve_initial_acc_on(cfg: &PreWakeRuntimeConfig, hw_acc_probe: Option<bool>) -> bool {
    if !cfg.enabled {
        return true;
    }
    if cfg.start_in_standby {
        return false;
    }
    // If hardware DI_ACC_SENSE is exported, trust it (1 => ACC OFF => stealth standby).
    // Otherwise default to ACC ON on bench setups unless --prewake-start-standby was requested.
    hw_acc_probe.unwrap_or(true)
}

/// Resolve whether `run_daemon_vip_loop()` must seed `state.acc_off_seen = true` and
/// `acc_off_since = Some(Instant::now())` at startup (Issue #3 P1-2).
///
/// When booted with hardware ACC OFF (`DI_ACC_SENSE == 1`) — or in non-bench standby boot —
/// the VIP MCU may not re-emit `0x0041`/`0x0044 [02, 00]` after startup. Seeding `acc_off_seen`
/// guarantees the 95 s VIP defense-in-depth ceiling, 6 s stray-wake timeout, and ColdSleep ->
/// Reverse -> AccOff sleep all arm immediately (and clear immediately on VIP ACC ON / IGN RUN).
pub fn should_seed_vip_boot_acc_off(
    cfg: &PreWakeRuntimeConfig,
    hw_acc_probe: Option<bool>,
    init_acc_on: bool,
) -> bool {
    cfg.enabled && (hw_acc_probe == Some(false) || (!init_acc_on && !cfg.allow_bench_control))
}

/// Powerdown decision evaluated on every iteration of `run_daemon_vip_loop()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VipPowerdownDecision {
    /// Continue normal VIP operation.
    Continue,
    /// FMVSS 111: Reverse is engaged — unconditionally inhibit all sleep/powerdown!
    InhibitedByReverse,
    /// Active bounded pre-wake window is holding VIP power (deferring the 6 s ACC-OFF debounce).
    DeferredByPreWake,
    /// Execute verified `GL_DATA` quiesce + `enqueue_powerdown()` + `sync()` for `0.002 A` sleep.
    Execute,
}

/// Thread-safe bridge shared between the VIP SPI thread and the 60 Hz Kodo/Supervisor UI loop.
pub struct PreWakeVipBridge {
    enabled: bool,
    atod_calibrated: AtomicBool,
    hold_power: AtomicBool,
    powerdown_requested: AtomicBool,
    stealth_dark: AtomicBool,
    audio_muted: AtomicBool,
    events: Mutex<VecDeque<CarEvent>>,
}

impl PreWakeVipBridge {
    pub fn new(enabled: bool) -> Self {
        Self {
            enabled,
            atod_calibrated: AtomicBool::new(false),
            hold_power: AtomicBool::new(false),
            powerdown_requested: AtomicBool::new(false),
            stealth_dark: AtomicBool::new(false),
            audio_muted: AtomicBool::new(false),
            events: Mutex::new(VecDeque::with_capacity(32)),
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn set_atod_calibrated(&self, calibrated: bool) {
        self.atod_calibrated.store(calibrated, Ordering::Release);
    }

    pub fn is_atod_calibrated(&self) -> bool {
        self.atod_calibrated.load(Ordering::Acquire)
    }

    pub fn set_hold_power(&self, hold: bool) {
        self.hold_power.store(hold, Ordering::Release);
    }

    pub fn is_holding_power(&self) -> bool {
        self.hold_power.load(Ordering::Acquire)
    }

    pub fn request_powerdown(&self) {
        self.powerdown_requested.store(true, Ordering::Release);
    }

    pub fn clear_powerdown_requested(&self) {
        self.powerdown_requested.store(false, Ordering::Release);
    }

    pub fn is_powerdown_requested(&self) -> bool {
        self.powerdown_requested.load(Ordering::Acquire)
    }

    pub fn set_stealth_dark(&self, dark: bool) {
        self.stealth_dark.store(dark, Ordering::Release);
    }

    #[cfg(test)]
    pub fn is_stealth_dark(&self) -> bool {
        self.stealth_dark.load(Ordering::Acquire)
    }

    /// Gate Bose/TAU VIP audio routing & stream switching while Stealth Pre-Wake audio mute holds.
    pub fn set_audio_muted(&self, muted: bool) {
        self.audio_muted.store(muted, Ordering::Release);
    }

    /// True whenever Stealth Pre-Wake is active and Bose/TAU must stay strictly silent/unrouted.
    pub fn is_audio_muted(&self) -> bool {
        self.enabled && self.audio_muted.load(Ordering::Acquire)
    }

    /// Push a HAL power/wake event from the VIP SPI thread into the bounded UI queue.
    ///
    /// Never blocks; if full (`128`), drops an old `BatteryVoltageMv` sample so safety-critical
    /// `ShutdownRequested`, `AccChanged`, `IgnitionChanged`, and `DoorUnlockWake` edges are never lost.
    pub fn push_event(&self, ev: CarEvent) {
        if !self.enabled {
            return;
        }
        let Ok(mut q) = self.events.lock() else {
            return;
        };
        if q.len() >= MAX_VIP_PREWAKE_QUEUE {
            if matches!(ev, CarEvent::Power(PowerEvent::BatteryVoltageMv { .. })) {
                return;
            }
            if let Some(idx) = q
                .iter()
                .position(|e| matches!(e, CarEvent::Power(PowerEvent::BatteryVoltageMv { .. })))
            {
                q.remove(idx);
            } else {
                q.pop_front();
            }
        }
        q.push_back(ev);
    }

    /// Drain all pending VIP events into `out` (zero allocations when `out` is reused).
    pub fn drain_events(&self, out: &mut Vec<CarEvent>) {
        if let Ok(mut q) = self.events.lock() {
            out.extend(q.drain(..));
        }
    }

    /// Authoritative VIP-loop powerdown gate combining FMVSS 111 Reverse inhibit, VIP hardware
    /// `Safe_Shutdown`, pre-wake power hold / timeout / low-voltage abort, and an independent
    /// `95 s` VIP-side hardware ceiling protecting the 12V battery even if the UI thread stalls.
    pub fn vip_powerdown_decision(
        &self,
        rev_now: bool,
        safe_shutdown_seen: bool,
        acc_off_elapsed: Option<Duration>,
        prewake_hold_elapsed: Option<Duration>,
    ) -> VipPowerdownDecision {
        if rev_now {
            return VipPowerdownDecision::InhibitedByReverse;
        }
        if safe_shutdown_seen {
            return VipPowerdownDecision::Execute;
        }
        if !self.enabled {
            return if acc_off_elapsed.is_some_and(|d| d >= NORMAL_ACC_OFF_DEBOUNCE) {
                VipPowerdownDecision::Execute
            } else {
                VipPowerdownDecision::Continue
            };
        }
        if self.powerdown_requested.load(Ordering::Acquire) {
            return VipPowerdownDecision::Execute;
        }
        if self.hold_power.load(Ordering::Acquire) {
            // Independent defense-in-depth VIP ceiling: never hold >95 s while ACC is OFF!
            if acc_off_elapsed.is_some()
                && prewake_hold_elapsed.is_some_and(|d| d >= VIP_PREWAKE_HARD_CEILING)
            {
                return VipPowerdownDecision::Execute;
            }
            return VipPowerdownDecision::DeferredByPreWake;
        }
        if acc_off_elapsed.is_some_and(|d| d >= NORMAL_ACC_OFF_DEBOUNCE) {
            VipPowerdownDecision::Execute
        } else {
            VipPowerdownDecision::Continue
        }
    }
}

/// Side-effect hooks invoked when `PreWakeController` brings up or tears down pre-warm services.
pub trait PreWakeServiceHooks {
    fn start_vpu_prewarm(&mut self);
    fn start_radio_stack(&mut self);
    fn enable_bt_auto_page(&mut self);
    fn stop_prewake_services(&mut self);
}

/// Non-blocking Linux CMU service hooks (never stalls the 60 Hz Kodo render loop).
///
/// `greenlight-carplay-rx` owns native `hci0` Bluetooth auto-paging + Wi-Fi AP/CarPlay transport
/// directly (retired shell `bt-fast-connect.sh` spawner removed in #50/#63), so pre-wake hooks
/// stay strictly non-blocking telemetry markers with zero child processes.
#[cfg(target_os = "linux")]
#[derive(Debug, Default)]
pub struct LinuxPreWakeServiceHooks {
    services_active: bool,
}

#[cfg(target_os = "linux")]
impl LinuxPreWakeServiceHooks {
    pub fn new() -> Self {
        Self::default()
    }
}

#[cfg(target_os = "linux")]
impl PreWakeServiceHooks for LinuxPreWakeServiceHooks {
    fn start_vpu_prewarm(&mut self) {
        self.services_active = true;
        let sock_ready = Path::new("/run/greenlight/vpu-stream.sock").exists();
        gl_log!("GREENLIGHT_PREWAKE_HOOK: start_vpu_prewarm (vpu_sock_present={sock_ready})");
    }

    fn start_radio_stack(&mut self) {
        self.services_active = true;
        gl_log!("GREENLIGHT_PREWAKE_HOOK: start_radio_stack");
    }

    fn enable_bt_auto_page(&mut self) {
        self.services_active = true;
        gl_log!("GREENLIGHT_PREWAKE_HOOK: enable_bt_auto_page (native carplay-rx hci0)");
    }

    fn stop_prewake_services(&mut self) {
        if self.services_active {
            self.services_active = false;
            gl_log!("GREENLIGHT_PREWAKE_HOOK: stop_prewake_services");
        }
    }
}

/// Side-effects returned by a [`PreWakeCoordinator`] step for the supervisor to execute.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct PreWakeStepOutcome {
    pub vip_messages: Vec<VipMessage>,
    pub trigger_persist_quiesce: bool,
    pub trigger_persist_resume: bool,
    pub suppress_usb_audio: bool,
    pub enter_reverse_camera: bool,
    pub exit_reverse_camera: bool,
    pub entered_headless_prewake: bool,
    pub revealed_on_acc: bool,
    pub powerdown_reason: Option<ShutdownReason>,
    pub timed_out: bool,
}

impl PreWakeStepOutcome {
    fn merge(&mut self, other: Self) {
        self.vip_messages.extend(other.vip_messages);
        self.trigger_persist_quiesce |= other.trigger_persist_quiesce;
        self.trigger_persist_resume |= other.trigger_persist_resume;
        self.suppress_usb_audio |= other.suppress_usb_audio;
        self.enter_reverse_camera |= other.enter_reverse_camera;
        self.exit_reverse_camera |= other.exit_reverse_camera;
        self.entered_headless_prewake |= other.entered_headless_prewake;
        self.revealed_on_acc |= other.revealed_on_acc;
        if other.powerdown_reason.is_some() {
            self.powerdown_reason = other.powerdown_reason;
        }
        self.timed_out |= other.timed_out;
    }
}

/// Daemon-side coordinator wrapping [`PreWakeController`] + [`PreWakeVipBridge`] +
/// [`PreWakeServiceHooks`] and enforcing stealth backlight (`0`), stealth audio mute,
/// calibrated-ATOD fail-closed gating, and FMVSS 111 `0 ms` Reverse (`>= 2500`) across
/// [`DaemonSubsystems`] and [`KodoEngine`].
pub struct PreWakeCoordinator<H: PreWakeServiceHooks> {
    cfg: PreWakeRuntimeConfig,
    ctrl: PreWakeController,
    hooks: H,
    bridge: Arc<PreWakeVipBridge>,
    scratch_events: Vec<CarEvent>,
    /// Tracks whether this session has ever reached `Revealing`/`Awake` (ACC/IGN ON).
    /// Distinguishes an ACC-ON → ACC-OFF crank dip (uses 6 s VIP debounce) from a cold-boot
    /// `ColdSleep` → `ReverseOverride` → `PoweringDown { AccOff }` exit (immediate deep sleep).
    ever_awake: bool,
}

impl<H: PreWakeServiceHooks> PreWakeCoordinator<H> {
    pub fn new(cfg: PreWakeRuntimeConfig, bridge: Arc<PreWakeVipBridge>, hooks: H) -> Self {
        let ctrl = PreWakeController::new(cfg.to_controller_config());
        Self {
            cfg,
            ctrl,
            hooks,
            bridge,
            scratch_events: Vec::with_capacity(16),
            ever_awake: false,
        }
    }

    /// Arm stealth backlight (`0`) and system-wide audio mute BEFORE `subsys.init(0)` and
    /// `subsys.hydrate_from_settings()` execute (Issue #3 P1-1).
    ///
    /// Prevents any transient boot backlight `5000` write or ALSA unmute→mute audio pop when
    /// booting in stealth pre-wake standby (`!init_acc_on`). When `init_rev == true` (FMVSS 111
    /// boot-in-Reverse), arms audio stealth mute while leaving backlight ready for `>= 2500` cut.
    pub fn arm_boot_stealth_before_init<A: AudioHardware, B: BacklightSink>(
        &mut self,
        init_rev: bool,
        init_acc_on: bool,
        now_ms: u64,
        subsys: &mut DaemonSubsystems<A, B>,
    ) {
        if !self.cfg.enabled || init_acc_on {
            return;
        }
        subsys.audio.set_initial_stealth_mute(true);
        self.bridge.set_audio_muted(true);
        if !init_rev {
            let _ = subsys.backlight.set_stealth_dark(true, 0, now_ms);
            self.bridge.set_stealth_dark(true);
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.cfg.enabled
    }

    pub fn config(&self) -> &PreWakeRuntimeConfig {
        &self.cfg
    }

    #[cfg(test)]
    pub fn state(&self) -> PreWakeState {
        self.ctrl.state()
    }

    #[cfg(test)]
    pub fn controller(&self) -> &PreWakeController {
        &self.ctrl
    }

    #[cfg(test)]
    pub fn hooks(&self) -> &H {
        &self.hooks
    }

    #[cfg(test)]
    pub fn bridge(&self) -> &Arc<PreWakeVipBridge> {
        &self.bridge
    }

    /// True whenever the display must remain strictly dark & non-interactive (stealth pre-wake,
    /// cold sleep, timeout, or powerdown — NEVER true during FMVSS 111 Reverse!).
    pub fn is_stealth_dark(&self) -> bool {
        self.cfg.enabled
            && !self.ctrl.is_reverse_engaged()
            && matches!(
                self.ctrl.state(),
                PreWakeState::ColdSleep
                    | PreWakeState::HeadlessPreWake { .. }
                    | PreWakeState::PreWakeTimedOut { .. }
                    | PreWakeState::PoweringDown { .. }
            )
    }

    /// True whenever stealth audio mute is active (backlight dark or ACC still OFF).
    pub fn is_audio_muted(&self) -> bool {
        self.cfg.enabled && self.ctrl.is_audio_muted()
    }

    /// Initialize pre-wake coordinator after `DaemonSubsystems` hydration.
    ///
    /// - When disabled (`!cfg.enabled`): no-op (zero v1.0 impact).
    /// - When enabled with `init_acc_on == true`: advances immediately to `Awake` (unmuted, bright).
    /// - When enabled with `init_acc_on == false` (CMU booted with ACC OFF): locks backlight `0`
    ///   and stealth audio mute immediately; if `init_rev == true` (FMVSS 111), unconditionally
    ///   snaps Reverse camera + backlight `>= 2500` in `0 ms`!
    pub fn initialize<A: AudioHardware, B: BacklightSink>(
        &mut self,
        init_rev: bool,
        init_acc_on: bool,
        now_ms: u64,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> PreWakeStepOutcome {
        let mut outcome = PreWakeStepOutcome::default();
        if !self.cfg.enabled {
            return outcome;
        }
        if init_acc_on {
            self.ever_awake = true;
            let acts = self.ctrl.handle_event(
                now_ms,
                PreWakeEvent::Hal(CarEvent::Power(PowerEvent::AccChanged { on: true })),
            );
            self.apply_actions(acts, now_ms, subsys, engine, now_s, &mut outcome);
            let _ = self.ctrl.handle_event(now_ms, PreWakeEvent::RevealCompleted);
            if init_rev {
                let rev_acts = self.ctrl.handle_event(
                    now_ms,
                    PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                        engaged: true,
                        source: ReverseSource::Gpio,
                    })),
                );
                self.apply_actions(rev_acts, now_ms, subsys, engine, now_s, &mut outcome);
            }
        } else {
            // Booted with ACC OFF: force stealth dark (0) + full black scrim + system audio mute!
            let _ = subsys.backlight.set_stealth_dark(true, 0, now_ms);
            let _ = subsys.audio.set_stealth_mute(true, now_ms);
            let _ = subsys.audio.hardware_mut().set_output_mute(true);
            outcome.suppress_usb_audio = true;
            if init_rev {
                // FMVSS 111: Reverse already engaged at T=0 -> instant >= 2500 wake!
                let rev_acts = self.ctrl.handle_event(
                    now_ms,
                    PreWakeEvent::Hal(CarEvent::Camera(CameraEvent::ReverseChanged {
                        engaged: true,
                        source: ReverseSource::Gpio,
                    })),
                );
                self.apply_actions(rev_acts, now_ms, subsys, engine, now_s, &mut outcome);
            } else {
                engine.handle_input(KodoInput::SetNightScrim(1.0), now_s);
            }
        }
        self.sync_bridge_atomics();
        outcome
    }

    /// Process a single Open Car HAL event (`BatteryVoltageMv`, `DoorUnlockWake`, `AccChanged`,
    /// `IgnitionChanged`, `ShutdownRequested`, `ReverseChanged`).
    pub fn on_hal_event<A: AudioHardware, B: BacklightSink>(
        &mut self,
        now_ms: u64,
        event: CarEvent,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> PreWakeStepOutcome {
        let mut outcome = PreWakeStepOutcome::default();
        if !self.cfg.enabled {
            return outcome;
        }

        // Fail-closed calibration guard: NEVER trust uncalibrated battery telemetry!
        if matches!(event, CarEvent::Power(PowerEvent::BatteryVoltageMv { .. }))
            && !self.bridge.is_atod_calibrated()
        {
            gl_warn!("GREENLIGHT_PREWAKE_BLOCKED: ignoring uncalibrated BatteryVoltageMv");
            return outcome;
        }
        if matches!(event, CarEvent::Power(PowerEvent::DoorUnlockWake))
            && !self.bridge.is_atod_calibrated()
        {
            gl_warn!("GREENLIGHT_PREWAKE_BLOCKED: uncalibrated_atod on DoorUnlockWake -> failing closed");
            // Feed CanDoorUnlockWake with battery_mv: None so state machine fails closed
            // without ever starting pre-wake services (while still respecting Reverse/ACC ON).
            let acts = self
                .ctrl
                .handle_event(now_ms, PreWakeEvent::CanDoorUnlockWake { battery_mv: None });
            self.apply_actions(acts, now_ms, subsys, engine, now_s, &mut outcome);
            self.sync_bridge_atomics();
            return outcome;
        }

        let prev_state = self.ctrl.state();
        let acts = self.ctrl.handle_event(now_ms, PreWakeEvent::Hal(event));
        self.apply_actions(acts, now_ms, subsys, engine, now_s, &mut outcome);
        self.sync_awake_scrim_clear(prev_state, now_ms, subsys, engine, now_s);
        self.record_transition_flags(prev_state, &mut outcome);
        self.sync_bridge_atomics();
        outcome
    }

    /// Notify coordinator that CarPlay stream readiness changed (e.g. first DMABUF/SHM frame).
    pub fn on_carplay_stream_ready<A: AudioHardware, B: BacklightSink>(
        &mut self,
        now_ms: u64,
        ready: bool,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> PreWakeStepOutcome {
        let mut outcome = PreWakeStepOutcome::default();
        if !self.cfg.enabled {
            return outcome;
        }
        let acts = self.ctrl.handle_event(
            now_ms,
            PreWakeEvent::CarPlayStreamReady {
                first_frame_ready: ready,
            },
        );
        self.apply_actions(acts, now_ms, subsys, engine, now_s, &mut outcome);
        // Defense-in-depth against `/init` background `amixer sset Line 4 unmute` racing
        // `subsys.init(0)`: re-assert hardware codec mute right as CarPlay audio comes live!
        if ready && self.is_audio_muted() {
            let _ = subsys.audio.hardware_mut().set_output_mute(true);
            outcome.suppress_usb_audio = true;
        }
        self.sync_bridge_atomics();
        outcome
    }

    /// Notify coordinator of an FMVSS 111 Reverse gear transition (GPIO43 or VehicleBus).
    pub fn on_reverse_changed<A: AudioHardware, B: BacklightSink>(
        &mut self,
        now_ms: u64,
        engaged: bool,
        source: ReverseSource,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> PreWakeStepOutcome {
        self.on_hal_event(
            now_ms,
            CarEvent::Camera(CameraEvent::ReverseChanged { engaged, source }),
            subsys,
            engine,
            now_s,
        )
    }

    /// Drain all queued VIP HAL events from [`PreWakeVipBridge`] and advance monotonic timers
    /// (pre-wake bounded deadline, solenoid-dip voltage debounce, ATOD staleness, reveal ramp).
    pub fn tick<A: AudioHardware, B: BacklightSink>(
        &mut self,
        now_ms: u64,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> PreWakeStepOutcome {
        let mut outcome = PreWakeStepOutcome::default();
        if !self.cfg.enabled {
            return outcome;
        }
        self.scratch_events.clear();
        self.bridge.drain_events(&mut self.scratch_events);
        let drained = std::mem::take(&mut self.scratch_events);
        for ev in drained {
            let step = self.on_hal_event(now_ms, ev, subsys, engine, now_s);
            outcome.merge(step);
        }

        let prev_state = self.ctrl.state();
        let acts = self.ctrl.handle_event(now_ms, PreWakeEvent::Tick);
        self.apply_actions(acts, now_ms, subsys, engine, now_s, &mut outcome);
        self.sync_awake_scrim_clear(prev_state, now_ms, subsys, engine, now_s);
        self.record_transition_flags(prev_state, &mut outcome);
        self.sync_bridge_atomics();
        outcome
    }

    /// Guarantee Kodo's `night_scrim_alpha` cannot stay stuck at `1.0` after `Revealing -> Awake`
    /// even when `subsys.tick()` did not run mid-ramp (or `reveal_ramp_ms == 0`) while
    /// `subsys.last_kodo_scrim_u8` was still `0`.
    fn sync_awake_scrim_clear<A: AudioHardware, B: BacklightSink>(
        &self,
        prev_state: PreWakeState,
        now_ms: u64,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if prev_state != PreWakeState::Awake
            && self.ctrl.state() == PreWakeState::Awake
            && !subsys.backlight.is_stealth_dark()
        {
            let bl = subsys
                .backlight
                .tick(now_ms)
                .unwrap_or_else(|_| subsys.backlight.state());
            engine.handle_input(KodoInput::SetNightScrim(bl.scrim_alpha as f32 / 255.0), now_s);
        }
    }

    fn record_transition_flags(&mut self, prev: PreWakeState, outcome: &mut PreWakeStepOutcome) {
        let cur = self.ctrl.state();
        if matches!(cur, PreWakeState::Revealing { .. } | PreWakeState::Awake) {
            self.ever_awake = true;
        }
        if !matches!(prev, PreWakeState::HeadlessPreWake { .. })
            && matches!(cur, PreWakeState::HeadlessPreWake { .. })
        {
            outcome.entered_headless_prewake = true;
            gl_log!("GREENLIGHT_PREWAKE_ENTERED: stealth_dark=true audio_muted=true");
        }
        if !matches!(prev, PreWakeState::Revealing { .. } | PreWakeState::Awake)
            && matches!(cur, PreWakeState::Revealing { .. } | PreWakeState::Awake)
        {
            outcome.revealed_on_acc = true;
            gl_log!(
                "GREENLIGHT_PREWAKE_ACC_REVEAL: carplay_ready={} ramp_ms={}",
                self.ctrl.is_carplay_ready(),
                self.cfg.reveal_ramp_ms
            );
        }
        if !matches!(prev, PreWakeState::PreWakeTimedOut { .. })
            && matches!(cur, PreWakeState::PreWakeTimedOut { .. })
        {
            outcome.timed_out = true;
            gl_log!("GREENLIGHT_PREWAKE_TIMED_OUT -> releasing power for 0.002A deep sleep");
        }
        if let PreWakeState::PoweringDown { reason } = cur
            && prev != cur
        {
            outcome.powerdown_reason = Some(reason);
            gl_log!("GREENLIGHT_PREWAKE_POWERDOWN: reason={reason:?}");
        }
    }

    fn apply_actions<A: AudioHardware, B: BacklightSink>(
        &mut self,
        actions: Vec<PreWakeAction>,
        now_ms: u64,
        subsys: &mut DaemonSubsystems<A, B>,
        engine: &mut KodoEngine,
        now_s: f64,
        outcome: &mut PreWakeStepOutcome,
    ) {
        // Avoid a 1-frame dark flicker when exiting Reverse directly into ACC-ON Awake/Revealing.
        let reveals_after_exit = actions.iter().any(|a| {
            matches!(
                a,
                PreWakeAction::SetBacklight {
                    reason: BacklightReason::AccReveal,
                    ..
                }
            )
        });

        for action in actions {
            match action {
                PreWakeAction::SetBacklight {
                    brightness,
                    ramp_ms,
                    reason,
                } => match reason {
                    BacklightReason::HeadlessPreWakeDark | BacklightReason::PowerdownDark => {
                        let _ = subsys.backlight.set_stealth_dark(true, 0, now_ms);
                        engine.handle_input(KodoInput::SetNightScrim(1.0), now_s);
                    }
                    BacklightReason::AccReveal => {
                        let _ = subsys
                            .backlight
                            .set_stealth_dark(false, u64::from(ramp_ms), now_ms);
                        if ramp_ms == 0 {
                            let scrim = subsys.backlight.state().scrim_alpha as f32 / 255.0;
                            engine.handle_input(KodoInput::SetNightScrim(scrim), now_s);
                        }
                    }
                    BacklightReason::ReverseImmediateFmvss111 => {
                        // Ensure FMVSS 111 >= 2500 floor immediately in 0 ms WITHOUT clobbering
                        // the user's persisted day/night brightness preference!
                        let floor = brightness.max(MIN_REVERSE_BRIGHTNESS);
                        if !subsys.backlight.is_reverse_engaged() {
                            let _ = subsys.backlight.set_reverse_engaged(true, now_ms);
                        }
                        let _ = subsys.backlight.enforce_reverse_floor(floor, now_ms);
                        engine.handle_input(KodoInput::SetNightScrim(0.0), now_s);
                    }
                },
                PreWakeAction::SetStealthAudioMute { muted } => {
                    let _ = subsys.audio.set_stealth_mute(muted, now_ms);
                    if muted {
                        // Re-assert hardware codec mute unconditionally so background `/init`
                        // ALSA unmute can never race ahead of stealth pre-wake silence!
                        let _ = subsys.audio.hardware_mut().set_output_mute(true);
                        outcome.suppress_usb_audio = true;
                    } else {
                        // Guarantee hardware unmute when lifting stealth mute (while strictly
                        // honoring explicit user Music mute) so an earlier direct hardware mute
                        // re-assertion can never leave ALSA stuck muted.
                        let st = subsys.audio.state(now_ms);
                        if !st.music_muted || st.active_stream.is_prompt_or_call() {
                            let _ = subsys.audio.hardware_mut().set_output_mute(false);
                        }
                    }
                }
                PreWakeAction::HalPower(cmd) => match cmd {
                    PowerCommand::SetPowerHold { hold } => {
                        self.bridge.set_hold_power(hold);
                        if hold {
                            self.bridge.clear_powerdown_requested();
                            outcome
                                .vip_messages
                                .push(VipMessage::ascii_bool(MSG_POWER_HOLD, true));
                        }
                        // Issue #3 P1-3: Never push `MSG_POWER_HOLD='0'` directly onto `vip_tx_queue`!
                        // `state.enqueue_powerdown()` in `run_daemon_vip_loop()` is the SOLE
                        // authoritative transmitter of `MSG_POWER_HOLD='0'`, strictly AFTER
                        // GL_DATA quiesce, FMVSS 111 Reverse check, and 6 s ACC-OFF debounce.
                    }
                    PowerCommand::SignalNormalMode => {
                        self.bridge.clear_powerdown_requested();
                        outcome.trigger_persist_resume = true;
                        outcome
                            .vip_messages
                            .push(VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, false));
                        outcome
                            .vip_messages
                            .push(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true));
                    }
                    PowerCommand::SignalPowerdownReady => {
                        // Never cut VIP power directly ahead of GL_DATA quiesce or Reverse guard:
                        // always release power hold and trigger GL_DATA quiesce.
                        // - PreWakeTimedOut / LowVoltage / Thermal / UserRequested -> immediate VIP sleep.
                        // - Cold-boot ColdSleep -> Reverse -> PoweringDown{AccOff} (never reached Awake)
                        //   -> immediate VIP sleep (zero stuck-awake window!).
                        // - Awake -> PoweringDown{AccOff} -> defer to VIP's 6 s NORMAL_ACC_OFF_DEBOUNCE
                        //   so transient engine-crank ACC dips recover seamlessly without reboot!
                        self.bridge.set_hold_power(false);
                        let is_post_awake_acc_off = self.ever_awake
                            && matches!(
                                self.ctrl.state(),
                                PreWakeState::PoweringDown {
                                    reason: ShutdownReason::AccOff
                                }
                            );
                        if !is_post_awake_acc_off {
                            self.bridge.request_powerdown();
                        }
                        outcome.trigger_persist_quiesce = true;
                    }
                },
                PreWakeAction::StartVpuPrewarm => {
                    self.hooks.start_vpu_prewarm();
                }
                PreWakeAction::StartRadioStack => {
                    self.hooks.start_radio_stack();
                }
                PreWakeAction::EnableBtAutoPage => {
                    self.hooks.enable_bt_auto_page();
                }
                PreWakeAction::StopPreWakeServices => {
                    self.hooks.stop_prewake_services();
                    if subsys.modes.carplay_connected() || self.ctrl.is_carplay_ready() {
                        // Cleanly disconnect any pre-connected CarPlay session before VIP deep
                        // sleep while preserving `bt-last.txt` (`clear_bt_last = false`) so the
                        // paired iPhone still auto-reconnects seamlessly on the next drive.
                        subsys.on_disconnect_carplay_session_with_opts(
                            None, false, false, now_ms, engine, now_s,
                        );
                    }
                }
                PreWakeAction::EnterReverseCameraImmediate => {
                    outcome.enter_reverse_camera = true;
                    subsys.on_reverse_changed(true, now_ms, engine, now_s);
                }
                PreWakeAction::ExitReverseCamera => {
                    outcome.exit_reverse_camera = true;
                    if reveals_after_exit && subsys.backlight.is_stealth_dark() {
                        let _ = subsys.backlight.set_stealth_dark(false, 0, now_ms);
                    }
                    subsys.on_reverse_changed(false, now_ms, engine, now_s);
                }
            }
        }
    }

    fn sync_bridge_atomics(&self) {
        self.bridge.set_stealth_dark(self.is_stealth_dark());
        self.bridge.set_audio_muted(self.is_audio_muted());
        let holding = matches!(
            self.ctrl.state(),
            PreWakeState::HeadlessPreWake { .. }
                | PreWakeState::Revealing { .. }
                | PreWakeState::Awake
                | PreWakeState::ReverseOverride
        );
        self.bridge.set_hold_power(holding);
        if matches!(
            self.ctrl.state(),
            PreWakeState::Revealing { .. }
                | PreWakeState::Awake
                | PreWakeState::ReverseOverride
                | PreWakeState::HeadlessPreWake { .. }
        ) {
            self.bridge.clear_powerdown_requested();
        }
    }
}

/// Helper for bench/HIL opt-in control commands (`--enable-prewake --prewake-bench-ctl`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PreWakeBenchCommand {
    DoorUnlockWake,
    BatteryVoltageMv(u32),
    AccChanged(bool),
    IgnitionChanged(IgnitionState),
    ThermalShutdown,
}

/// Parse an optional bench/HIL control line (`prewake-*`) when `--prewake-bench-ctl` is active.
pub fn parse_bench_control_line(line: &str) -> Option<PreWakeBenchCommand> {
    let p: Vec<&str> = line.split_whitespace().collect();
    match p.as_slice() {
        ["prewake-door-unlock"] | ["prewake-unlock"] => Some(PreWakeBenchCommand::DoorUnlockWake),
        ["prewake-batt", mv] => mv
            .parse::<u32>()
            .ok()
            .map(PreWakeBenchCommand::BatteryVoltageMv),
        ["prewake-acc", "on" | "1"] => Some(PreWakeBenchCommand::AccChanged(true)),
        ["prewake-acc", "off" | "0"] => Some(PreWakeBenchCommand::AccChanged(false)),
        ["prewake-ign", "run" | "1"] => {
            Some(PreWakeBenchCommand::IgnitionChanged(IgnitionState::Run))
        }
        ["prewake-ign", "off" | "0"] => {
            Some(PreWakeBenchCommand::IgnitionChanged(IgnitionState::Off))
        }
        ["prewake-thermal"] => Some(PreWakeBenchCommand::ThermalShutdown),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::AudioStream;
    use greenlight_hal_mazda_gen1::vip::AtodCalibration;
    use greenlight_hal_mazda_gen1::audio::MockAudioHardware;
    use greenlight_hal_mazda_gen1::backlight::{
        DEFAULT_NIGHT_BRIGHTNESS, MockBacklightSink, PREWAKE_REVERSE_MIN_BRIGHTNESS,
    };
    use greenlight_carplay::ButtonRouterConfig;
    use greenlight_hal_mazda_gen1::vip::{
        AtodByteOrder, AtodSampleWidth, MSG_ATOD_RESPONSE_1, VipLinkState,
    };
    use greenlight_kodo::state::Screen;

    #[derive(Debug, Clone, PartialEq, Eq)]
    enum HookCall {
        StartVpu,
        StartRadio,
        EnableBtPage,
        StopServices,
    }

    #[derive(Debug, Default)]
    struct MockHooks {
        calls: Vec<HookCall>,
    }

    impl PreWakeServiceHooks for MockHooks {
        fn start_vpu_prewarm(&mut self) {
            self.calls.push(HookCall::StartVpu);
        }
        fn start_radio_stack(&mut self) {
            self.calls.push(HookCall::StartRadio);
        }
        fn enable_bt_auto_page(&mut self) {
            self.calls.push(HookCall::EnableBtPage);
        }
        fn stop_prewake_services(&mut self) {
            self.calls.push(HookCall::StopServices);
        }
    }

    fn make_test_harness(
        enabled: bool,
        calibrated: bool,
    ) -> (
        PreWakeCoordinator<MockHooks>,
        DaemonSubsystems<MockAudioHardware, MockBacklightSink>,
        KodoEngine,
    ) {
        let cfg = PreWakeRuntimeConfig {
            enabled,
            start_in_standby: true,
            ..Default::default()
        };
        let bridge = Arc::new(PreWakeVipBridge::new(enabled));
        bridge.set_atod_calibrated(calibrated);
        let coord = PreWakeCoordinator::new(cfg, bridge, MockHooks::default());
        let mut subsys = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            None,
        );
        subsys.init(0);
        let engine = KodoEngine::new_live();
        (coord, subsys, engine)
    }

    #[test]
    fn default_config_is_strictly_disabled_and_ignores_door_unlock() {
        let cfg = PreWakeRuntimeConfig::from_env_slice_and_args(&[], &[]);
        assert!(!cfg.enabled);
        assert!(!cfg.allow_bench_control);
        assert!(resolve_initial_acc_on(&cfg, Some(false)));

        // Even with --prewake-bench-ctl, bench control stays OFF unless --enable-prewake is set!
        let cfg_bench_only = PreWakeRuntimeConfig::from_env_slice_and_args(
            &[],
            &["--prewake-bench-ctl".into()],
        );
        assert!(!cfg_bench_only.enabled);
        assert!(!cfg_bench_only.allow_bench_control);

        let (mut coord, mut subsys, mut engine) = make_test_harness(false, true);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);
        let out = coord.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            1.0,
        );
        assert_eq!(out, PreWakeStepOutcome::default());
        assert!(coord.hooks().calls.is_empty());
        assert!(!subsys.backlight.is_stealth_dark());
        assert!(!subsys.audio.is_stealth_muted());
    }

    #[test]
    fn uncalibrated_atod_fails_closed_even_when_prewake_is_enabled() {
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, false);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert!(subsys.audio.hardware().last_muted);

        // Uncalibrated BatteryVoltageMv MUST be ignored!
        coord.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_600 }),
            &mut subsys,
            &mut engine,
            1.0,
        );
        // Door unlock without calibrated ATOD -> fails closed immediately to LowVoltage powerdown!
        let out = coord.on_hal_event(
            1_100,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            1.1,
        );
        assert_eq!(
            coord.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );
        assert!(coord.hooks().calls.is_empty());
        assert!(out.trigger_persist_quiesce);
        assert!(coord.bridge().is_powerdown_requested());
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert!(subsys.audio.hardware().last_muted);
    }

    #[test]
    fn e2e_stealth_wake_carplay_warm_to_acc_on_smooth_reveal_over_real_vip_frames() {
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, true);
        // Verify hardware VIP Layer-1 AtodCalibration + DoorUnlockRule end-to-end!
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            0,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            1150,
            11_500,
            1420,
            14_200,
        )
        .unwrap();
        let rule = DoorUnlockRule {
            msg_id: 0x02a0,
            byte_offset: 1,
            mask: 0x08,
            expected: 0x08,
        };
        let mut vip = VipLinkState::new();
        vip.set_atod_calibration(Some(cal));
        vip.set_door_unlock_rule(Some(rule));

        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert_eq!(subsys.backlight.state().scrim_alpha, 255);
        assert!(subsys.audio.hardware().last_muted);
        assert!(coord.bridge().is_stealth_dark());

        // 1. Calibrated VIP ATOD frame (12.40 V) + BCM door-unlock frame arrive on VIP bus
        let atod_raw = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_1,
            payload: 1240u16.to_le_bytes().to_vec(),
        }
        .encode();
        for ev in vip.on_rx_frame(&atod_raw, false).1 {
            coord.bridge().push_event(ev);
        }
        let door_raw = VipMessage {
            msg_id: 0x02a0,
            payload: vec![0x00, 0x08],
        }
        .encode();
        for ev in vip.on_rx_frame(&door_raw, false).1 {
            coord.bridge().push_event(ev);
        }

        let wake_out = coord.tick(1_000, &mut subsys, &mut engine, 1.0);
        assert!(wake_out.entered_headless_prewake);
        assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));
        assert_eq!(
            coord.hooks().calls,
            vec![
                HookCall::StartVpu,
                HookCall::StartRadio,
                HookCall::EnableBtPage
            ]
        );
        assert!(coord.bridge().is_holding_power());
        assert!(coord.bridge().is_stealth_dark());
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert_eq!(subsys.backlight.state().scrim_alpha, 255);

        // 2. CarPlay finishes negotiating AND requests Navigation/Telephony audio during stealth
        // pre-wake -> screen MUST remain strictly 0 and audio MUST remain hardware-muted!
        let _ = subsys.audio.request_focus(AudioStream::Navigation, 4_000);
        let _ = subsys.audio.request_focus(AudioStream::Telephony, 4_100);
        assert!(subsys.audio.hardware().last_muted);
        coord.on_carplay_stream_ready(4_500, true, &mut subsys, &mut engine, 4.5);
        subsys.tick(4_500, &mut engine, 4.5);
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert_eq!(subsys.backlight.state().scrim_alpha, 255);
        assert!(subsys.audio.hardware().last_muted);
        assert!(coord.controller().is_carplay_ready());

        // VIP loop defers 6 s ACC-OFF debounce while pre-wake holds power!
        assert_eq!(
            coord.bridge().vip_powerdown_decision(
                false,
                false,
                Some(Duration::from_secs(12)),
                Some(Duration::from_secs(7)),
            ),
            VipPowerdownDecision::DeferredByPreWake
        );

        // 3. Driver presses Start (ACC ON) at t=8_000 ms -> smooth backlight reveal + audio unmuted!
        let _ = subsys.audio.release_focus(AudioStream::Telephony, 7_900);
        let _ = subsys.audio.release_focus(AudioStream::Navigation, 7_950);
        coord
            .bridge()
            .push_event(CarEvent::Power(PowerEvent::AccChanged { on: true }));
        let rev_out = coord.tick(8_000, &mut subsys, &mut engine, 8.0);
        assert!(rev_out.revealed_on_acc);
        assert!(rev_out.trigger_persist_resume);
        assert!(matches!(
            coord.state(),
            PreWakeState::Revealing {
                carplay_ready: true,
                ..
            }
        ));
        assert!(!coord.bridge().is_stealth_dark());
        assert!(!subsys.backlight.is_stealth_dark());
        assert!(!subsys.audio.hardware().last_muted);

        // Complete 250 ms reveal ramp -> fully Awake at daytime brightness!
        subsys.tick(8_250, &mut engine, 8.25);
        coord.tick(8_250, &mut subsys, &mut engine, 8.25);
        assert_eq!(coord.state(), PreWakeState::Awake);
        assert_eq!(subsys.backlight.state().scrim_alpha, 0);
        assert!(subsys.backlight.state().hardware_level >= 3_800);
    }

    #[test]
    fn e2e_timeout_and_repeated_unlock_spam_enter_deep_sleep_cleanly() {
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, true);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);

        coord.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_500 }),
            &mut subsys,
            &mut engine,
            1.0,
        );
        coord.on_hal_event(
            1_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            1.05,
        );
        assert_eq!(
            coord.controller().remaining_prewake_ms(1_050),
            Some(DEFAULT_MAZDA_GEN1_PREWAKE_TIMEOUT_MS)
        );

        // Keep ATOD fresh while spamming door-unlock frames -> deadline NEVER extends!
        for t in [8_000u64, 16_000, 24_000, 30_000] {
            coord.on_hal_event(
                t,
                CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_450 }),
                &mut subsys,
                &mut engine,
                t as f64 / 1000.0,
            );
            coord.on_hal_event(
                t + 50,
                CarEvent::Power(PowerEvent::DoorUnlockWake),
                &mut subsys,
                &mut engine,
                (t + 50) as f64 / 1000.0,
            );
            assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));
        }
        assert_eq!(
            coord.controller().remaining_prewake_ms(30_050),
            Some(1_000)
        );

        // At 31_050 ms (exact 30 s deadline): stops services, quiesces persist, triggers 0.002A sleep!
        let tout = coord.tick(31_050, &mut subsys, &mut engine, 31.05);
        assert!(tout.timed_out);
        assert!(tout.trigger_persist_quiesce);
        assert!(coord.bridge().is_powerdown_requested());
        assert!(!coord.bridge().is_holding_power());
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert!(subsys.audio.hardware().last_muted);
        assert_eq!(coord.hooks().calls.last(), Some(&HookCall::StopServices));
        assert_eq!(
            coord
                .bridge()
                .vip_powerdown_decision(false, false, Some(Duration::from_secs(31)), None),
            VipPowerdownDecision::Execute
        );
    }

    #[test]
    fn e2e_low_voltage_debounce_hysteresis_and_stale_abort() {
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, true);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);

        coord.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_300 }),
            &mut subsys,
            &mut engine,
            1.0,
        );
        coord.on_hal_event(
            1_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            1.05,
        );
        assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));

        // Brief 700 ms solenoid dip to 11_400 mV (< 1_500 ms debounce) -> survives!
        coord.on_hal_event(
            2_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 11_400 }),
            &mut subsys,
            &mut engine,
            2.0,
        );
        coord.tick(2_700, &mut subsys, &mut engine, 2.7);
        assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));

        // Recovers to 12_100 mV -> cancels transient timer cleanly
        coord.on_hal_event(
            2_800,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_100 }),
            &mut subsys,
            &mut engine,
            2.8,
        );
        coord.tick(4_500, &mut subsys, &mut engine, 4.5);
        assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));

        // Sustained sag (< 11_800 mV for >= 1_500 ms) -> aborts cleanly to deep sleep!
        coord.on_hal_event(
            5_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 11_700 }),
            &mut subsys,
            &mut engine,
            5.0,
        );
        let abort = coord.tick(6_500, &mut subsys, &mut engine, 6.5);
        assert_eq!(abort.powerdown_reason, Some(ShutdownReason::LowVoltage));
        assert!(abort.trigger_persist_quiesce);
        assert!(coord.bridge().is_powerdown_requested());
        assert_eq!(coord.hooks().calls.last(), Some(&HookCall::StopServices));

        // After 30 s cooldown, 12_100 mV (< 11_800 + 400 = 12_200 mV hysteresis!) STILL rejected!
        coord.on_hal_event(
            40_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_100 }),
            &mut subsys,
            &mut engine,
            40.0,
        );
        coord.on_hal_event(
            40_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            40.05,
        );
        assert_eq!(
            coord.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::LowVoltage
            }
        );

        // At 12_250 mV (>= 12_200 mV hysteresis), attempt 2 succeeds — then ATOD goes stale > 10 s!
        coord.on_hal_event(
            42_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_250 }),
            &mut subsys,
            &mut engine,
            42.0,
        );
        coord.on_hal_event(
            42_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            42.05,
        );
        assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));

        // 10_001 ms after last ATOD sample (t=52_001) -> fails closed on stale telemetry!
        let stale_out = coord.tick(52_001, &mut subsys, &mut engine, 52.001);
        assert_eq!(stale_out.powerdown_reason, Some(ShutdownReason::LowVoltage));
        assert!(coord.bridge().is_powerdown_requested());
    }

    #[test]
    fn e2e_fmvss111_reverse_overrides_cold_sleep_prewake_and_powerdown_and_preserves_shutdown() {
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, true);
        // Set night brightness to 1200 to prove Reverse from stealth ALWAYS wakes >= 2500!
        subsys.on_illumination_changed(true, 30, 0, &mut engine, 0.0);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);
        assert_eq!(coord.state(), PreWakeState::ColdSleep);
        assert_eq!(subsys.backlight.state().hardware_level, 0);

        // 1. Reverse directly from ColdSleep -> 0 ms wake >= 2500 + Screen::Reverse!
        let rev_cold = coord.on_reverse_changed(
            500,
            true,
            ReverseSource::Gpio,
            &mut subsys,
            &mut engine,
            0.5,
        );
        assert!(rev_cold.enter_reverse_camera);
        assert_eq!(coord.state(), PreWakeState::ReverseOverride);
        assert_eq!(engine.frame().screen, Screen::Reverse);
        assert!(subsys.backlight.state().hardware_level >= PREWAKE_REVERSE_MIN_BRIGHTNESS);
        assert_eq!(subsys.backlight.state().scrim_alpha, 0);
        assert_eq!(
            coord
                .bridge()
                .vip_powerdown_decision(true, true, Some(Duration::from_secs(999)), Some(Duration::from_secs(999))),
            VipPowerdownDecision::InhibitedByReverse
        );
        // Release Reverse with ACC still OFF (cold boot, never reached Awake) -> returns dark
        // and immediately requests VIP deep sleep (zero stuck-awake window even without 0x0041)!
        coord.on_reverse_changed(800, false, ReverseSource::Gpio, &mut subsys, &mut engine, 0.8);
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert!(!coord.bridge().is_holding_power());
        assert!(coord.bridge().is_powerdown_requested());
        assert_eq!(
            coord
                .bridge()
                .vip_powerdown_decision(false, false, None, None),
            VipPowerdownDecision::Execute
        );

        // 2. Enter HeadlessPreWake, trigger Thermal shutdown -> PoweringDown{Thermal},
        //    then engage Reverse mid-PoweringDown -> instant >= 2500 wake, then release Reverse
        //    -> MUST resume PoweringDown{Thermal} immediately!
        let (mut c2, mut s2, mut e2) = make_test_harness(true, true);
        s2.on_illumination_changed(true, 30, 0, &mut e2, 0.0);
        c2.initialize(false, false, 0, &mut s2, &mut e2, 0.0);
        c2.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_400 }),
            &mut s2,
            &mut e2,
            1.0,
        );
        c2.on_hal_event(
            1_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut s2,
            &mut e2,
            1.05,
        );
        assert!(matches!(c2.state(), PreWakeState::HeadlessPreWake { .. }));

        // Thermal shutdown mid-prewake
        c2.on_hal_event(
            2_000,
            CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::Thermal,
                deadline_ms: 500,
            }),
            &mut s2,
            &mut e2,
            2.0,
        );
        assert_eq!(
            c2.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::Thermal
            }
        );

        // Reverse engages mid-PoweringDown{Thermal} -> FMVSS 111 0 ms override >= 2500!
        c2.on_reverse_changed(2_100, true, ReverseSource::Gpio, &mut s2, &mut e2, 2.1);
        assert_eq!(c2.state(), PreWakeState::ReverseOverride);
        assert!(s2.backlight.state().hardware_level >= PREWAKE_REVERSE_MIN_BRIGHTNESS);
        assert!(!c2.bridge().is_powerdown_requested());
        assert!(c2.bridge().is_holding_power());

        // Reverse disengages -> Thermal shutdown resumes immediately!
        let exit_out =
            c2.on_reverse_changed(3_000, false, ReverseSource::Gpio, &mut s2, &mut e2, 3.0);
        assert_eq!(
            c2.state(),
            PreWakeState::PoweringDown {
                reason: ShutdownReason::Thermal
            }
        );
        assert_eq!(exit_out.powerdown_reason, Some(ShutdownReason::Thermal));
        assert!(c2.bridge().is_powerdown_requested());
        assert_eq!(s2.backlight.state().hardware_level, 0);
        assert!(s2.audio.hardware().last_muted);
    }

    #[test]
    fn vip_defense_in_depth_ceiling_forces_powerdown_if_ui_stalls_unless_in_reverse() {
        let bridge = PreWakeVipBridge::new(true);
        bridge.set_hold_power(true);

        // At 45 s hold: deferred cleanly
        assert_eq!(
            bridge.vip_powerdown_decision(
                false,
                false,
                Some(Duration::from_secs(45)),
                Some(Duration::from_secs(45)),
            ),
            VipPowerdownDecision::DeferredByPreWake
        );
        // At 53 s hold (UI thread stalled!): VIP defense-in-depth ceiling forces Execute inside
        // Mazda Gen-1's empirical 60.0 s post-0x0041 (63.82 s post-ACC-OFF) VIP hard-cut!
        assert_eq!(VIP_PREWAKE_HARD_CEILING, Duration::from_secs(53));
        assert_eq!(
            bridge.vip_powerdown_decision(
                false,
                false,
                Some(VIP_PREWAKE_HARD_CEILING),
                Some(VIP_PREWAKE_HARD_CEILING),
            ),
            VipPowerdownDecision::Execute
        );
        // Even past ceiling, FMVSS 111 Reverse STILL wins unconditionally!
        assert_eq!(
            bridge.vip_powerdown_decision(
                true,
                true,
                Some(Duration::from_secs(300)),
                Some(Duration::from_secs(300)),
            ),
            VipPowerdownDecision::InhibitedByReverse
        );
    }

    #[test]
    fn config_loaders_reject_symlinks_oversized_and_invalid_json_fail_closed() {
        let dir = std::env::temp_dir().join(format!("gl-prewake-cfg-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();

        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            0,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            1150,
            11_500,
            1420,
            14_200,
        )
        .unwrap();
        let cal_path = dir.join("atod.json");
        std::fs::write(&cal_path, serde_json::to_vec(&cal).unwrap()).unwrap();
        assert_eq!(load_atod_calibration_file(&cal_path).unwrap(), cal);

        let rule = DoorUnlockRule {
            msg_id: 0x02a0,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        };
        let rule_path = dir.join("door.json");
        std::fs::write(&rule_path, serde_json::to_vec(&rule).unwrap()).unwrap();
        assert_eq!(load_door_unlock_rule_file(&rule_path).unwrap(), rule);

        // Symlink MUST be rejected fail-closed!
        #[cfg(unix)]
        {
            let sym_cal = dir.join("atod-sym.json");
            std::os::unix::fs::symlink(&cal_path, &sym_cal).unwrap();
            assert!(load_atod_calibration_file(&sym_cal).is_err());

            let sym_rule = dir.join("door-sym.json");
            std::os::unix::fs::symlink(&rule_path, &sym_rule).unwrap();
            assert!(load_door_unlock_rule_file(&sym_rule).is_err());
        }

        // Reserved MsgID in door rule JSON MUST be rejected!
        let bad_rule = DoorUnlockRule {
            msg_id: MSG_ATOD_RESPONSE_1,
            byte_offset: 0,
            mask: 0x01,
            expected: 0x01,
        };
        let bad_rule_path = dir.join("bad-door.json");
        std::fs::write(&bad_rule_path, serde_json::to_vec(&bad_rule).unwrap()).unwrap();
        assert!(load_door_unlock_rule_file(&bad_rule_path).is_err());

        // Oversized (>64 KiB) file MUST be rejected!
        let big_path = dir.join("big.json");
        std::fs::write(&big_path, vec![b' '; (MAX_CONFIG_FILE_BYTES + 16) as usize]).unwrap();
        assert!(load_atod_calibration_file(&big_path).is_err());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn night_reverse_preserves_user_night_brightness_and_acc_off_crank_dip_recovers() {
        // 1. ColdSleep at night (DEFAULT_NIGHT_BRIGHTNESS = 150) -> Reverse ON wakes >= 2500 (4200) ->
        //    ACC ON -> Reverse OFF MUST restore persisted night brightness with ZERO dark-frame flicker!
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, true);
        subsys.on_illumination_changed(true, 30, 0, &mut engine, 0.0);
        assert_eq!(
            subsys.backlight.active_target_brightness(),
            DEFAULT_NIGHT_BRIGHTNESS
        );
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);
        assert_eq!(subsys.backlight.state().hardware_level, 0);

        coord.on_reverse_changed(500, true, ReverseSource::Gpio, &mut subsys, &mut engine, 0.5);
        assert!(subsys.backlight.state().hardware_level >= 4200);
        // ACC turns ON during Reverse -> lifts stealth audio mute cleanly
        coord.on_hal_event(
            900,
            CarEvent::Power(PowerEvent::AccChanged { on: true }),
            &mut subsys,
            &mut engine,
            0.9,
        );
        assert!(!subsys.audio.hardware().last_muted);

        subsys.backlight.sink_mut().writes.clear();
        coord.on_reverse_changed(1_200, false, ReverseSource::Gpio, &mut subsys, &mut engine, 1.2);
        assert_eq!(coord.state(), PreWakeState::Awake);
        assert_eq!(
            subsys.backlight.active_target_brightness(),
            DEFAULT_NIGHT_BRIGHTNESS
        );
        assert_eq!(
            subsys.backlight.state().hardware_level,
            DEFAULT_NIGHT_BRIGHTNESS
        );
        assert!(
            !subsys.backlight.sink().writes.contains(&0),
            "exiting Reverse into ACC-ON Awake must never flash 0 backlight: {:?}",
            subsys.backlight.sink().writes
        );

        // 2. Brief ACC-OFF crank dip while Awake must NOT trigger immediate VIP powerdown!
        coord.on_hal_event(
            2_000,
            CarEvent::Power(PowerEvent::AccChanged { on: false }),
            &mut subsys,
            &mut engine,
            2.0,
        );
        assert!(!coord.bridge().is_powerdown_requested());
        assert_eq!(
            coord
                .bridge()
                .vip_powerdown_decision(false, false, Some(Duration::from_secs(2)), None),
            VipPowerdownDecision::Continue
        );
        // ACC returns ON at +2 s -> recovers cleanly without reboot!
        coord.on_hal_event(
            4_000,
            CarEvent::Power(PowerEvent::AccChanged { on: true }),
            &mut subsys,
            &mut engine,
            4.0,
        );
        assert!(matches!(coord.state(), PreWakeState::Revealing { .. }));
        assert!(coord.bridge().is_holding_power());

        // 3. Battery dropping < 11_800 mV DURING Reverse mid-pre-wake latches LowVoltage on exit!
        let (mut c3, mut s3, mut e3) = make_test_harness(true, true);
        c3.initialize(false, false, 0, &mut s3, &mut e3, 0.0);
        c3.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_400 }),
            &mut s3,
            &mut e3,
            1.0,
        );
        c3.on_hal_event(
            1_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut s3,
            &mut e3,
            1.05,
        );
        c3.on_reverse_changed(2_000, true, ReverseSource::Gpio, &mut s3, &mut e3, 2.0);
        c3.on_hal_event(
            2_500,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 11_400 }),
            &mut s3,
            &mut e3,
            2.5,
        );
        // Reverse stays ON despite low voltage (FMVSS 111!)
        assert_eq!(c3.state(), PreWakeState::ReverseOverride);
        // Reverse exits -> immediately enters PoweringDown { LowVoltage } + immediate sleep!
        let exit_lv = c3.on_reverse_changed(3_000, false, ReverseSource::Gpio, &mut s3, &mut e3, 3.0);
        assert_eq!(exit_lv.powerdown_reason, Some(ShutdownReason::LowVoltage));
        assert!(c3.bridge().is_powerdown_requested());
    }

    #[test]
    fn p1_1_boot_stealth_before_init_emits_zero_nonzero_backlight_and_zero_audio_unmutes() {
        let cfg = PreWakeRuntimeConfig {
            enabled: true,
            start_in_standby: true,
            ..Default::default()
        };
        let bridge = Arc::new(PreWakeVipBridge::new(true));
        bridge.set_atod_calibrated(true);
        let mut coord = PreWakeCoordinator::new(cfg, bridge, MockHooks::default());
        let mut subsys = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            None,
        );
        let mut engine = KodoEngine::new_live();
        let settings = greenlight_persist::UserSettings::default();
        assert!(!settings.audio.muted);

        // Exact boot sequence from supervisor.rs: arm stealth BEFORE init() and hydrate_from_settings()!
        coord.arm_boot_stealth_before_init(false, false, 0, &mut subsys);
        subsys.init(0);
        subsys.hydrate_from_settings(&settings, 0, &mut engine, 0.0);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);

        // ZERO non-zero backlight writes and ZERO hardware audio unmute calls across entire boot!
        assert!(
            subsys.backlight.sink().writes.iter().all(|&lvl| lvl == 0),
            "stealth boot emitted non-zero backlight write: {:?}",
            subsys.backlight.sink().writes
        );
        assert_eq!(subsys.backlight.sink().last_level, Some(0));
        assert!(
            subsys.audio.hardware().mute_history.iter().all(|&m| m),
            "stealth boot emitted transient audio unmute: {:?}",
            subsys.audio.hardware().mute_history
        );
        assert!(subsys.audio.hardware().last_muted);
    }

    #[test]
    fn p1_2_vip_boot_acc_off_seeding_and_clear_on_acc_on() {
        let prod_cfg = PreWakeRuntimeConfig {
            enabled: true,
            start_in_standby: true,
            allow_bench_control: false,
            ..Default::default()
        };
        let bench_cfg = PreWakeRuntimeConfig {
            enabled: true,
            start_in_standby: true,
            allow_bench_control: true,
            ..Default::default()
        };
        let off_cfg = PreWakeRuntimeConfig::default();

        assert!(!should_seed_vip_boot_acc_off(&off_cfg, Some(false), false));
        assert!(should_seed_vip_boot_acc_off(&prod_cfg, Some(false), false));
        assert!(should_seed_vip_boot_acc_off(&prod_cfg, None, false));
        assert!(!should_seed_vip_boot_acc_off(&prod_cfg, Some(true), true));
        // Hardware DI_ACC_SENSE == ACC OFF seeds even when bench_ctl is enabled;
        // synthetic --prewake-start-standby + --prewake-bench-ctl without hw ACC OFF does not!
        assert!(should_seed_vip_boot_acc_off(&bench_cfg, Some(false), false));
        assert!(!should_seed_vip_boot_acc_off(&bench_cfg, None, false));

        // Seeded VipLinkState clears acc_off_seen immediately when VIP emits ACC ON (0x0041 [01]).
        let mut vip = VipLinkState::new();
        vip.acc_off_seen = true;
        let acc_on_frame = VipMessage {
            msg_id: greenlight_hal_mazda_gen1::vip::MSG_SYS_POWER_STATE,
            payload: vec![0x01, 0x00],
        }
        .encode();
        let (_, evs) = vip.on_rx_frame(&acc_on_frame, false);
        assert!(!vip.acc_off_seen);
        assert_eq!(evs, vec![CarEvent::Power(PowerEvent::AccChanged { on: true })]);
    }

    #[test]
    fn p1_3_never_emits_premature_msg_power_hold_zero_before_vip_quiesce() {
        let power_hold_zero = VipMessage::ascii_bool(MSG_POWER_HOLD, false);
        let power_hold_one = VipMessage::ascii_bool(MSG_POWER_HOLD, true);

        // 1. PreWakeTimedOut must NOT emit MSG_POWER_HOLD='0' directly
        let (mut c1, mut s1, mut e1) = make_test_harness(true, true);
        c1.initialize(false, false, 0, &mut s1, &mut e1, 0.0);
        c1.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_500 }),
            &mut s1,
            &mut e1,
            1.0,
        );
        let wake = c1.on_hal_event(
            1_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut s1,
            &mut e1,
            1.05,
        );
        assert!(wake.vip_messages.contains(&power_hold_one));
        let tout = c1.tick(31_050, &mut s1, &mut e1, 31.05);
        assert!(tout.timed_out);
        assert!(
            !tout.vip_messages.contains(&power_hold_zero),
            "PreWakeTimedOut must never emit premature MSG_POWER_HOLD='0': {:?}",
            tout.vip_messages
        );

        // 2. LowVoltage abort must NOT emit MSG_POWER_HOLD='0' directly
        let (mut c2, mut s2, mut e2) = make_test_harness(true, true);
        c2.initialize(false, false, 0, &mut s2, &mut e2, 0.0);
        let lv = c2.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut s2,
            &mut e2,
            1.0,
        );
        assert_eq!(lv.powerdown_reason, Some(ShutdownReason::LowVoltage));
        assert!(!lv.vip_messages.contains(&power_hold_zero));

        // 3. Thermal shutdown & post-Awake AccOff must NOT emit MSG_POWER_HOLD='0' directly
        let (mut c3, mut s3, mut e3) = make_test_harness(true, true);
        c3.initialize(false, true, 0, &mut s3, &mut e3, 0.0);
        let acc_off = c3.on_hal_event(
            5_000,
            CarEvent::Power(PowerEvent::AccChanged { on: false }),
            &mut s3,
            &mut e3,
            5.0,
        );
        assert_eq!(acc_off.powerdown_reason, Some(ShutdownReason::AccOff));
        assert!(!acc_off.vip_messages.contains(&power_hold_zero));
        let thermal = c3.on_hal_event(
            6_000,
            CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::Thermal,
                deadline_ms: 500,
            }),
            &mut s3,
            &mut e3,
            6.0,
        );
        assert!(!thermal.vip_messages.contains(&power_hold_zero));
    }

    #[test]
    fn e2e_door_open_silent_carplay_preconnect_then_acc_on_reveals_carplay_with_tau_silent() {
        let cfg = PreWakeRuntimeConfig {
            enabled: true,
            start_in_standby: true,
            ..Default::default()
        };
        let bridge = Arc::new(PreWakeVipBridge::new(true));
        bridge.set_atod_calibrated(true);
        let mut coord = PreWakeCoordinator::new(cfg, bridge, MockHooks::default());
        let mut subsys = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            None,
        );
        let mut engine = KodoEngine::new_live();

        // Exact supervisor.rs boot sequence: arm stealth BEFORE subsys.init(0)!
        coord.arm_boot_stealth_before_init(false, false, 0, &mut subsys);
        assert!(coord.bridge().is_audio_muted());
        assert!(coord.bridge().is_stealth_dark());
        subsys.init(0);

        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert_eq!(engine.frame().night_scrim_alpha, 1.0);
        assert!(coord.bridge().is_audio_muted());
        assert!(subsys.audio.hardware().last_muted);

        // 1. Door-open wake with healthy calibrated 12.5 V battery -> enters HeadlessPreWake.
        coord.on_hal_event(
            500,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_500 }),
            &mut subsys,
            &mut engine,
            0.5,
        );
        let wake = coord.on_hal_event(
            550,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            0.55,
        );
        assert!(wake.entered_headless_prewake);
        assert!(coord.bridge().is_audio_muted());
        assert!(coord.bridge().is_stealth_dark());
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert_eq!(engine.frame().night_scrim_alpha, 1.0);

        // 2. Simulate `/init` background ALSA `amixer sset Line 4 unmute` race right before CarPlay
        //    connects in the background!
        let _ = subsys.audio.hardware_mut().set_output_mute(false);
        assert!(!subsys.audio.hardware().last_muted);

        // 3. Wireless CarPlay connects + decodes first frame silently behind bl=0 & scrim=1.0!
        //    Kodo auto-switches to Screen::CarPlay while screen stays pitch-black and ALSA+TAU stay muted.
        subsys.on_carplay_connected(true, 3_000, &mut engine, 3.0);
        let cp_out = coord.on_carplay_stream_ready(3_000, true, &mut subsys, &mut engine, 3.0);
        assert!(cp_out.suppress_usb_audio);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert_eq!(engine.frame().night_scrim_alpha, 1.0);
        assert!(
            subsys.audio.hardware().last_muted,
            "on_carplay_stream_ready MUST re-assert hardware codec mute across /init unmute race"
        );
        assert!(coord.bridge().is_audio_muted());
        assert!(coord.bridge().is_stealth_dark());

        // 4. Driver turns ACC ON at t=5_000 ms (note: subsys.tick() NEVER ran while dark, so
        //    last_kodo_scrim_u8 is still 0!). Skip straight to reveal completion at t=5_250 ms
        //    to verify night_scrim_alpha CANNOT stay stuck at 1.0!
        let rev_out = coord.on_hal_event(
            5_000,
            CarEvent::Power(PowerEvent::AccChanged { on: true }),
            &mut subsys,
            &mut engine,
            5.0,
        );
        assert!(rev_out.revealed_on_acc);
        assert!(!coord.bridge().is_audio_muted());
        assert!(!coord.bridge().is_stealth_dark());
        assert!(!subsys.audio.hardware().last_muted);

        coord.tick(5_250, &mut subsys, &mut engine, 5.25);
        assert_eq!(coord.state(), PreWakeState::Awake);
        assert_eq!(engine.frame().screen, Screen::CarPlay);
        assert_eq!(
            engine.frame().night_scrim_alpha,
            0.0,
            "stale night_scrim_alpha=1.0 bug must never leave CarPlay pitch-black on ACC reveal"
        );
        assert!(subsys.backlight.state().hardware_level >= 3_800);

        // 5. Verify zero-ramp reveal (reveal_ramp_ms == 0) ALSO clears night_scrim_alpha immediately!
        let cfg0 = PreWakeRuntimeConfig {
            enabled: true,
            start_in_standby: true,
            reveal_ramp_ms: 0,
            ..Default::default()
        };
        let bridge0 = Arc::new(PreWakeVipBridge::new(true));
        bridge0.set_atod_calibrated(true);
        let mut c0 = PreWakeCoordinator::new(cfg0, bridge0, MockHooks::default());
        let mut s0 = DaemonSubsystems::new(
            MockAudioHardware::new(),
            MockBacklightSink::new(),
            ButtonRouterConfig::default(),
            None,
        );
        s0.init(0);
        let mut e0 = KodoEngine::new_live();
        c0.initialize(false, false, 0, &mut s0, &mut e0, 0.0);
        assert_eq!(e0.frame().night_scrim_alpha, 1.0);
        c0.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::AccChanged { on: true }),
            &mut s0,
            &mut e0,
            1.0,
        );
        assert_eq!(e0.frame().night_scrim_alpha, 0.0);
        assert!(!c0.bridge().is_audio_muted());
    }

    #[test]
    fn e2e_door_open_30s_no_acc_disconnects_preconnected_carplay_and_sleeps() {
        let (mut coord, mut subsys, mut engine) = make_test_harness(true, true);
        coord.initialize(false, false, 0, &mut subsys, &mut engine, 0.0);

        // 1. Door-open enters 30 s HeadlessPreWake with healthy 12.5 V battery.
        coord.on_hal_event(
            1_000,
            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_500 }),
            &mut subsys,
            &mut engine,
            1.0,
        );
        coord.on_hal_event(
            1_050,
            CarEvent::Power(PowerEvent::DoorUnlockWake),
            &mut subsys,
            &mut engine,
            1.05,
        );
        assert_eq!(
            coord.controller().remaining_prewake_ms(1_050),
            Some(30_000)
        );

        // 2. Wireless CarPlay pre-connects silently in the background at t=4_000 ms.
        subsys.on_carplay_connected(true, 4_000, &mut engine, 4.0);
        coord.on_carplay_stream_ready(4_000, true, &mut subsys, &mut engine, 4.0);
        while subsys.pop_continuity_cmd().is_some() {}
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert!(coord.bridge().is_audio_muted());

        // Keep ATOD fresh through 29 s -> still stealth, still holding power.
        for t in [10_000u64, 19_000, 28_000] {
            coord.on_hal_event(
                t,
                CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv: 12_450 }),
                &mut subsys,
                &mut engine,
                t as f64 / 1000.0,
            );
        }
        coord.tick(30_050, &mut subsys, &mut engine, 30.05);
        assert!(matches!(coord.state(), PreWakeState::HeadlessPreWake { .. }));

        // 3. Exact 30 s deadline without ACC ON (t=31_050 ms):
        //    - Sends non-destructive DisconnectSession { clear_bt_last: false } so paired iPhone
        //      is preserved and exits CarPlay cleanly instead of stalling on a half-open socket!
        //    - Triggers persistence quiesce, drops hold_power, requests VIP 0.002 A deep sleep,
        //      and keeps backlight=0 + audio_muted=true throughout.
        let tout = coord.tick(31_050, &mut subsys, &mut engine, 31.05);
        assert!(tout.timed_out);
        assert!(tout.trigger_persist_quiesce);
        assert!(!coord.bridge().is_holding_power());
        assert!(coord.bridge().is_powerdown_requested());
        assert_eq!(subsys.backlight.state().hardware_level, 0);
        assert!(subsys.audio.hardware().last_muted);
        assert!(coord.bridge().is_audio_muted());
        assert_eq!(
            coord
                .bridge()
                .vip_powerdown_decision(false, false, Some(Duration::from_secs(31)), None),
            VipPowerdownDecision::Execute
        );

        let mut continuity_cmds = Vec::new();
        while let Some(cmd) = subsys.pop_continuity_cmd() {
            continuity_cmds.push(cmd);
        }
        assert!(
            continuity_cmds.contains(
                &greenlight_carplay::ipc::ContinuityCommand::DisconnectSession {
                    clear_bt_last: false,
                    bt_mac: None,
                }
            ),
            "30 s stealth pre-wake timeout MUST send non-destructive DisconnectSession(clear_bt_last=false): {continuity_cmds:?}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn p2_1_config_loader_rejects_fifo_nonblocking_without_stalling_vip_wdi() {
        use std::ffi::CString;

        let dir = std::env::temp_dir().join(format!("gl-prewake-fifo-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let fifo_path = dir.join("trap.fifo");
        let c_fifo = CString::new(fifo_path.to_str().unwrap()).unwrap();
        let rc = unsafe { libc::mkfifo(c_fifo.as_ptr(), 0o600) };
        assert_eq!(rc, 0, "mkfifo failed");

        let t0 = std::time::Instant::now();
        let res = load_atod_calibration_file(&fifo_path);
        assert!(res.is_err(), "FIFO must be rejected fail-closed");
        assert!(
            t0.elapsed() < Duration::from_millis(250),
            "O_NONBLOCK FIFO rejection must not stall VIP DO_WDI thread (took {:?})",
            t0.elapsed()
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mazda_gen1_prewake_clamps_timeout_to_50s_and_defaults_ram_atod_path_when_enabled() {
        // Default OFF keeps atod_calibration_path = None (zero v1.0 disk I/O).
        let off = PreWakeRuntimeConfig::from_env_slice_and_args(&[], &[]);
        assert!(!off.enabled);
        assert!(off.atod_calibration_path.is_none());

        // Opt-in clamps 90 s requests down to Mazda Gen-1 empirical 50 s ceiling & defaults RAM ATOD path.
        let on = PreWakeRuntimeConfig::from_env_slice_and_args(
            &[],
            &[
                "--enable-prewake".into(),
                "--prewake-timeout-ms".into(),
                "90000".into(),
            ],
        );
        assert!(on.enabled);
        assert_eq!(on.prewake_timeout_ms, MAZDA_GEN1_MAX_PREWAKE_TIMEOUT_MS);
        assert_eq!(
            on.atod_calibration_path,
            Some(PathBuf::from(DEFAULT_MAZDA_GEN1_ATOD_CALIBRATION_PATH))
        );
        let ctrl_cfg = on.to_controller_config();
        assert_eq!(ctrl_cfg.prewake_timeout_ms, 50_000);
        assert_eq!(ctrl_cfg.cumulative_prewake_budget_ms, 50_000);

        // Explicit --atod-calibration overrides the RAM default path.
        let explicit = PreWakeRuntimeConfig::from_env_slice_and_args(
            &[],
            &[
                "--enable-prewake".into(),
                "--atod-calibration".into(),
                "/mnt/data/custom-atod.json".into(),
            ],
        );
        assert_eq!(
            explicit.atod_calibration_path,
            Some(PathBuf::from("/mnt/data/custom-atod.json"))
        );
    }

    #[test]
    fn cold_ibc_probe_hw_acc_forces_direction_in_and_raw_polarity() {
        let root = std::env::temp_dir().join(format!("gl-prewake-gpio106-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();

        // 1. Unexported pin triggers sysfs export of gpio106 and fails closed if node doesn't materialize.
        std::fs::write(root.join("export"), "").unwrap();
        assert_eq!(probe_sysfs_acc_on(&root, 106), None);
        assert_eq!(std::fs::read_to_string(root.join("export")).unwrap(), "106\n");

        // 2. Cold IBC state (direction=out, active_low=1, value=1 -> ACC OFF): forces in + active_low=0.
        let g106 = root.join("gpio106");
        std::fs::create_dir_all(&g106).unwrap();
        std::fs::write(g106.join("direction"), "out\n").unwrap();
        std::fs::write(g106.join("active_low"), "1\n").unwrap();
        std::fs::write(g106.join("value"), "1\n").unwrap();

        assert_eq!(probe_sysfs_acc_on(&root, 106), Some(false));
        assert_eq!(std::fs::read_to_string(g106.join("direction")).unwrap(), "in\n");
        assert_eq!(std::fs::read_to_string(g106.join("active_low")).unwrap(), "0\n");

        // 3. Active-LOW 0 = ACC ON; malformed value fails closed.
        std::fs::write(g106.join("value"), "0\n").unwrap();
        assert_eq!(probe_sysfs_acc_on(&root, 106), Some(true));
        std::fs::write(g106.join("value"), "garbage\n").unwrap();
        assert_eq!(probe_sysfs_acc_on(&root, 106), None);

        // 4. Missing direction file (cannot verify input) fails closed even if value == "0"!
        std::fs::write(g106.join("value"), "0\n").unwrap();
        std::fs::remove_file(g106.join("direction")).unwrap();
        // Create directory at `direction` so write() fails cleanly without root/chmod fragility.
        std::fs::create_dir(g106.join("direction")).unwrap();
        assert_eq!(probe_sysfs_acc_on(&root, 106), None);

        // 5. Unwritable active_low with non-zero polarity fails closed (never flips ACC polarity).
        std::fs::remove_dir(g106.join("direction")).unwrap();
        std::fs::write(g106.join("direction"), "in\n").unwrap();
        std::fs::remove_file(g106.join("active_low")).unwrap();
        std::fs::create_dir(g106.join("active_low")).unwrap();
        assert_eq!(probe_sysfs_acc_on(&root, 106), None);

        let _ = std::fs::remove_dir_all(&root);
    }
}
