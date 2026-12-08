//! Greenlight OS 60 FPS System Supervisor & Unified DRM/KMS Compositor Loop (#39 Phase 1).
//!
//! Coordinates:
//! - Renesas VIP SPI + `DO_WDI` hardware watchdog thread (`vip_loop.rs`)
//! - Dual-source FMVSS 111 Backup Camera preemption (GPIO43 + VIP SPI, unconditional `0 ms`)
//! - Single unified 60 Hz event/input/subsystem/telemetry/render loop backing both:
//!   - Primary: Hardware Vivante GC2000 `etnaviv` GLES2 Kodo Obsidian v1.3 (`KodoGlesHost`)
//!   - Fallback: CPU DRM/KMS + zero-copy YUV420 overlay (`CpuDrmDisplay`, `GREENLIGHT_UI=legacy`)
//! - Zero-flood LVDS UART1 Multi-Touch, CarPlay Continuity IPC,
//!   Offline Vector Maps (`MapRuntime`), and OEM Vehicle HAL IPC (`VehicleHalCoordinator`).

use crate::display::{CpuDrmDisplay, CpuPresentArgs};
use crate::health::DaemonHealthGate;
use crate::input::{self, UiEvent};
use crate::kodo_host::linux_gles::KodoGlesHost;
use crate::kodo_host::{
    apply_daemon_view_to_kodo, apply_radio_mode_to_kodo, apply_vip_tuner_event,
    lifecycle_snapshot_to_kodo_ui, subsys_hud_source_for_tbt_owner,
};
use crate::log_ts::{mono_now_ms, UiFpsLogTracker};
use crate::maps::MapRuntime;
use crate::media::{self, UsbAudioPlayer};
use crate::multitouch::MultiTouchRouter;
use crate::pairing::linux_bluez::LinuxBluezBackend;
use crate::pairing::{format_local_clock_and_date, PairingController, TimezoneChoice};
use crate::persistence::{local_hm_for_timezone, PersistRuntime, PersistRuntimeConfig};
use crate::postdrive::{PostDriveDaemonConfig, POSTDRIVE_MIN_RESTORE_BRIGHTNESS};
use crate::prewake::{
    probe_hw_acc_on, resolve_initial_acc_on, should_seed_vip_boot_acc_off,
    LinuxPreWakeServiceHooks, PreWakeBenchCommand, PreWakeCoordinator, PreWakeRuntimeConfig,
    PreWakeStepOutcome, PreWakeVipBridge,
};
use crate::probe;
use crate::reverse_gpio::{self, DualSourceReverse};
use crate::subsystems::linux_adapters::{
    spawn_uart5_rds_reader, AsyncAlsaAudioHardware, ContinuityIpcBridge,
};
use crate::subsystems::{
    button_router_config_from_env, try_load_oem_icons, AtomicBacklightSink, DaemonDirective,
    DaemonSubsystems, InputWakeDisposition,
};
use crate::vehicle_hal::{VehicleHalConfig, VehicleHalCoordinator};
use crate::video_ipc::{
    CAMERA_SOCK_PATH, VIDEO_SOCK_PATH, VideoEvent, VideoIpcEvent, VideoIpcServer,
};
use crate::vip_loop::{
    emit_carplay_hid_report, spawn_vip_thread, sync_carplay_hid_live, CarPlayAudioDemand,
    CarPlayHidState, CarPlayKeyResult, ExternalAmpVolumeEvent, VipThreadArgs,
};
use greenlight_carplay::ContinuityEvent;
use greenlight_compositor::projection_shm::{self, PROJECTION_SHM_PATH};
use greenlight_compositor::ui::{HardwareStatus, SCREEN_H, SCREEN_W};
use greenlight_daemon::system_lifecycle::{
    InstallMode, SafetyInterlockBlock, SystemLifecycleController, SystemTransitionKind,
    UsbKeyVerifier, export_diagnostic_snapshot, has_valid_dump_logs_marker,
    is_safe_ro_noexec_usb_mount, monotonic_now_ms, reverify_live_usb_key_mount,
    scan_mounted_usb_state,
};
use greenlight_daemon::vehicle_hal_ipc::{VehicleHalIpcServer, VehicleHalRequest};
use greenlight_fastconnect::profiler::{BootProfiler, BootStage};
use greenlight_hal::{
    AudioStream as HalAudioStream, CarCommand, CarEvent, DisplayCommand, HalEnvelope, InputEvent,
    PowerEvent, ReverseSource, RotaryId, ShutdownReason, TouchPhase, TunerBand,
};
use greenlight_hal_mazda_gen1::audio::ALSA_CARD_INDEX;
use greenlight_hal_mazda_gen1::backlight::{
    LVDS_BRIGHTNESS_MAX, WakeTrigger, DEFAULT_ACC_OFF_EXHALE_MS, PREWAKE_REVERSE_MIN_BRIGHTNESS,
};
use greenlight_hal_mazda_gen1::vip;
use greenlight_kodo::hal_bridge::kodo_action_to_hal_commands;
use greenlight_kodo::state::{
    AudioSource, KodoAction, KodoEngine, KodoInput, MapOrientation, ReverseExitPhase, Screen,
    SettingCategoryId, SystemLifecycleUiState, TouchEventKind, VolHudPhase, CAT_DISPLAY,
    DISPLAY_ROW_TIME_FORMAT, DISPLAY_ROW_TIMEZONE,
};
use greenlight_persist::{
    Boot1Policy, Boot1Store, DEFAULT_BOOT1_DEVICE, IlluminationMode, UserSettings,
    native_storage_platform, parse_proc_mounts,
};
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::{BTreeSet, HashSet, VecDeque};
use std::net::UdpSocket;
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

const CAMERA_SHM_PATH: &str = "/dev/shm/greenlight-camera.bgra";

/// Thread-safe, idempotent monotonic `BOOT_STAGE` waterfall emitter (#44).
///
/// Emits each milestone at most once to both stdout (canonical `BOOT_STAGE stage=... ts_us=...`
/// format parsed by `greenlight-boot-prof` / `scripts/bench-e2e.sh`) and the Flight Recorder
/// (`FlightEvent::BootStage`).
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

    fn emit_stage(&self, stage: BootStage, detail: Option<&str>) -> bool {
        if !self.claim(stage.as_str()) {
            return false;
        }
        let ts_us = greenlight_recorder::mono_us();
        println!("{}", BootProfiler::format_log_line(stage, ts_us, detail));
        self.emitter.emit(FlightEvent::BootStage {
            stage: stage.as_str().into(),
            detail: detail.map(str::to_string),
        });
        true
    }

    fn emit_custom(&self, stage: &'static str, detail: Option<&str>) -> bool {
        if !self.claim(stage) {
            return false;
        }
        let ts_us = greenlight_recorder::mono_us();
        let line = format_custom_boot_stage_line(stage, ts_us, detail);
        println!("{line}");
        self.emitter.emit(FlightEvent::BootStage {
            stage: stage.into(),
            detail: detail.map(str::to_string),
        });
        true
    }
}

fn format_custom_boot_stage_line(stage: &str, ts_us: u64, detail: Option<&str>) -> String {
    match detail {
        Some(d) => {
            let clean: String = d
                .chars()
                .map(|c| if c.is_ascii_graphic() { c } else { '_' })
                .collect();
            let trimmed = clean.trim_matches('_');
            if trimmed.is_empty() {
                format!("BOOT_STAGE stage={stage} ts_us={ts_us}")
            } else {
                format!("BOOT_STAGE stage={stage} ts_us={ts_us} detail={trimmed}")
            }
        }
        None => format!("BOOT_STAGE stage={stage} ts_us={ts_us}"),
    }
}

/// Cold-boot T=0 backlight & display-sleep policy (#43, #44).
///
/// - FMVSS 111 Reverse at boot: unconditional `0 ms` bright bypass (`>= PREWAKE_REVERSE_MIN_BRIGHTNESS`).
/// - Door-unlock pre-wake (`ACC=OFF`): stealth-dark (`brightness=0`, `display_sleeping=true`).
/// - Normal cold boot: gate backlight dark (`0`) until Frame 0 DRM swap completes (zero white flash).
fn initial_cold_boot_brightness(
    init_rev: bool,
    prewake_cfg: &PreWakeRuntimeConfig,
    prewake_init_acc_on: bool,
) -> (u16, bool) {
    let rev_min = POSTDRIVE_MIN_RESTORE_BRIGHTNESS.max(PREWAKE_REVERSE_MIN_BRIGHTNESS);
    if init_rev {
        let br = if prewake_cfg.enabled {
            prewake_cfg.reverse_brightness.max(rev_min)
        } else {
            5000
        };
        return (br.min(LVDS_BRIGHTNESS_MAX), false);
    }
    if prewake_cfg.enabled && !prewake_init_acc_on {
        return (0, true);
    }
    (0, false)
}

/// Target brightness and smooth-reveal flag once Frame 0 has swapped to DRM (#43, #44).
fn post_first_frame_reveal_brightness(
    preview: &UserSettings,
    rev_now: bool,
    prewake_cfg: &PreWakeRuntimeConfig,
    prewake_init_acc_on: bool,
    current_desired: u16,
) -> (u16, bool) {
    let rev_min = POSTDRIVE_MIN_RESTORE_BRIGHTNESS.max(PREWAKE_REVERSE_MIN_BRIGHTNESS);
    if rev_now {
        let br = if prewake_cfg.enabled {
            prewake_cfg.reverse_brightness.max(rev_min)
        } else {
            5000
        };
        return (current_desired.max(br).min(LVDS_BRIGHTNESS_MAX), false);
    }
    if prewake_cfg.enabled && !prewake_init_acc_on {
        return (0, false);
    }
    let hydrated = match preview.display.illumination_mode {
        IlluminationMode::Night => {
            (preview.display.night_brightness as i32 + preview.display.night_trim_offset as i32)
                .clamp(1, i32::from(LVDS_BRIGHTNESS_MAX)) as u16
        }
        _ => preview.display.day_brightness.clamp(1, LVDS_BRIGHTNESS_MAX),
    };
    (current_desired.max(hydrated).min(LVDS_BRIGHTNESS_MAX), true)
}

fn emit_hal_command(ts_ms: u64, cmd: CarCommand) {
    if let Ok(line) = HalEnvelope::command(ts_ms, cmd).to_ndjson_line() {
        print!("{line}");
    }
}

const fn screen_label(screen: Screen) -> &'static str {
    match screen {
        Screen::Home => "Home",
        Screen::Settings => "Settings",
        Screen::Fm => "Fm",
        Screen::Maps => "Maps",
        Screen::CarPlayStandby => "CarPlayStandby",
        Screen::CarPlay => "CarPlay",
        Screen::Reverse => "Reverse",
    }
}

fn prepare_boot_engine(
    preview: &UserSettings,
    init_rev: bool,
    prewake_cfg: &PreWakeRuntimeConfig,
    prewake_init_acc_on: bool,
) -> KodoEngine {
    let mut engine = KodoEngine::new_live();
    if let Some(disp_cat) = engine.category_index(SettingCategoryId::Display) {
        engine.set_setting_cycle_silent(
            disp_cat,
            DISPLAY_ROW_TIME_FORMAT,
            usize::from(preview.display.time_format_24h),
        );
    }
    if init_rev {
        engine.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.0);
    } else if prewake_cfg.enabled && !prewake_init_acc_on {
        engine.handle_input(KodoInput::SetNightScrim(1.0), 0.0);
    } else {
        // Hold Frame 0 at pure #000000 (`wake = 0.0`) while cold-boot backlight is dark ->
        // unlocks 0-draw-call / 0-shader ~85 ms Frame 0 on Vivante GC2000 (#43, #44).
        engine.arm_cold_boot_reveal();
    }
    engine.step(1.0 / 60.0, 0.0);
    engine
}

/// Thin display backend unifying Vivante GC2000 GLES2 (`KodoGlesHost`) and CPU DRM/KMS
/// fallback (`CpuDrmDisplay`) behind one shared supervisor loop (zero vtable / hot-loop allocs).
enum DisplayBackend {
    KodoGles(Box<KodoGlesHost>),
    CpuDrm(Box<CpuDrmDisplay>),
}

impl DisplayBackend {
    fn open(
        preview: &UserSettings,
        dual_rev: &DualSourceReverse,
        prewake_cfg: &PreWakeRuntimeConfig,
        prewake_init_acc_on: bool,
        hw_status: &Mutex<HardwareStatus>,
        health_gate: &mut DaemonHealthGate,
    ) -> (Self, KodoEngine, bool) {
        // Validate initial GLES2 modeset `render_and_swap()` BEFORE committing to Kodo GLES2 so
        // any GBM/AddFB2/SetCrtc error drops `KodoGlesHost` (releasing DRM master) cleanly.
        let kodo_ready = KodoGlesHost::try_open().and_then(|mut host| {
            let init_rev = dual_rev.is_effective_reverse();
            let engine = prepare_boot_engine(preview, init_rev, prewake_cfg, prewake_init_acc_on);
            host.render_and_swap(&engine, init_rev, None, None)
                .map_err(|e| format!("initial modeset swap failed: {e}"))?;
            gl_log!("GREENLIGHT_UI_PAINTED_800x480_DRM");
            Ok((host, engine, init_rev))
        });

        match kodo_ready {
            Ok((host, engine, init_rev)) => {
                health_gate.mark_drm_painted("kodo_gles2");
                (Self::KodoGles(Box::new(host)), engine, init_rev)
            }
            Err(err) => {
                gl_warn!("GREENLIGHT_KODO_FALLBACK_CPU: {err}");
                let init_rev = dual_rev.is_effective_reverse();
                let engine =
                    prepare_boot_engine(preview, init_rev, prewake_cfg, prewake_init_acc_on);
                let cpu = CpuDrmDisplay::open(&engine, init_rev, hw_status, health_gate);
                (Self::CpuDrm(Box::new(cpu)), engine, init_rev)
            }
        }
    }

    fn is_kodo_gles(&self) -> bool {
        matches!(self, Self::KodoGles(_))
    }

    fn supports_video_ipc(&self) -> bool {
        matches!(self, Self::KodoGles(h) if h.has_dmabuf_importer())
    }

    fn dmabuf_stream_live(&self) -> bool {
        matches!(self, Self::KodoGles(h) if h.dmabuf_stream_live())
    }

    fn camera_dmabuf_stream_live(&self) -> bool {
        matches!(self, Self::KodoGles(h) if h.camera_dmabuf_stream_live())
    }

    fn reset_carplay_to_black(&mut self) {
        if let Self::KodoGles(host) = self {
            host.reset_carplay_to_black();
        }
    }

    /// Clear BOTH the CarPlay renderer texture AND the active CODA960 DMABUF video ring so
    /// `dmabuf_stream_live()` immediately returns `false` on forced `DisconnectSession` teardown
    /// (Gate 5 Bug B — prevents stale DMABUF liveness from re-flipping `carplay_live=true`!).
    fn clear_carplay_video(&mut self, ipc: Option<&VideoIpcServer>) {
        if let Self::KodoGles(host) = self {
            let _ = host.clear_dmabufs(ipc);
        }
    }

    fn drain_video_ipc(
        &mut self,
        video_ipc: &mut Option<VideoIpcServer>,
        preserve_blur: bool,
        day_w: f32,
        carplay_edge_luma: &mut Option<u8>,
    ) -> bool {
        let (Self::KodoGles(host), Some(ipc)) = (self, video_ipc) else {
            return false;
        };
        let mut saw_registered = false;
        if ipc.accept_if_ready() {
            if preserve_blur {
                let _ = host.clear_dmabufs_preserving_blur(None, day_w);
            } else {
                let _ = host.clear_dmabufs(None);
                *carplay_edge_luma = None;
            }
        }
        while let Some(ev) = ipc.try_recv() {
            match ev {
                VideoEvent::Registered { info, fds } => {
                    host.register_dmabufs(info, fds, Some(ipc));
                    saw_registered = true;
                }
                VideoEvent::Present {
                    buf_idx,
                    right_edge_luma,
                } => {
                    if let Some(y) = right_edge_luma {
                        *carplay_edge_luma = Some(y);
                    }
                    host.enqueue_dmabuf_present(buf_idx, Some(ipc));
                }
                VideoEvent::Stopped => {
                    let cleared = if preserve_blur {
                        host.clear_dmabufs_preserving_blur(Some(ipc), day_w)
                    } else {
                        *carplay_edge_luma = None;
                        host.clear_dmabufs(Some(ipc))
                    };
                    if cleared {
                        gl_log!("GREENLIGHT_VIDEO_IPC_STOPPED (retained_blur={preserve_blur})");
                    }
                }
            }
        }
        saw_registered
    }

    fn drain_camera_ipc(
        &mut self,
        camera_ipc: &mut Option<VideoIpcServer>,
        cam_ipc_sig_state: &mut Option<u8>,
    ) {
        let (Self::KodoGles(host), Some(ipc)) = (self, camera_ipc) else {
            return;
        };
        if ipc.accept_if_ready() {
            *cam_ipc_sig_state = None;
            let _ = host.clear_camera_dmabufs(None);
        }
        while let Some(ev) = ipc.try_recv_v2() {
            match ev {
                VideoIpcEvent::Registered { info, fds } => {
                    host.register_camera_dmabufs(info, fds, Some(ipc));
                }
                VideoIpcEvent::Present {
                    buf_idx,
                    camera_signal_state,
                    ..
                } => {
                    if let Some(sig) = camera_signal_state {
                        *cam_ipc_sig_state = Some(sig);
                    }
                    host.enqueue_camera_dmabuf_present(buf_idx, Some(ipc));
                }
                VideoIpcEvent::Stopped => {
                    *cam_ipc_sig_state = None;
                    if host.clear_camera_dmabufs(Some(ipc)) {
                        gl_log!("GREENLIGHT_CAMERA_IPC_STOPPED");
                    }
                }
            }
        }
    }
}

/// Shared handles bridging GPIO43, VIP SPI thread, LVDS touch, UDP control, and compositor thread.
struct SupervisorShared {
    hw_status: Arc<Mutex<HardwareStatus>>,
    vip_telem: Arc<vip::linux::VipLiveTelemetry>,
    persist_rt: Arc<PersistRuntime>,
    lifecycle: Arc<Mutex<SystemLifecycleController>>,
    lifecycle_tx: mpsc::SyncSender<SystemTransitionKind>,
    prewake_bridge: Arc<PreWakeVipBridge>,
    in_live_carplay_flag: Arc<AtomicBool>,
    carplay_audio_demand: Arc<AtomicU8>,
    display_sleeping: Arc<AtomicBool>,
    desired_brightness: Arc<AtomicU16>,
    postdrive_darkened: Arc<AtomicBool>,
    carplay_hid: Arc<Mutex<CarPlayHidState>>,
    dual_rev: Arc<DualSourceReverse>,
    camera_detected: Arc<AtomicBool>,
    ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    amp_volume_events: Arc<Mutex<VecDeque<ExternalAmpVolumeEvent>>>,
    vip_tx_queue: Arc<Mutex<VecDeque<vip::VipMessage>>>,
}

fn dir_has_glmap(dir: &Path) -> bool {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return false;
    };
    for entry in entries.flatten() {
        if entry
            .path()
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|ext| ext.eq_ignore_ascii_case("glmap"))
        {
            return true;
        }
    }
    false
}

fn read_kernel_dmesg_bounded() -> Option<Vec<u8>> {
    // Non-destructive Linux SYSLOG_ACTION_READ_ALL (3) capped at 256 KiB (zero subprocess!).
    const SYSLOG_ACTION_READ_ALL: libc::c_int = 3;
    let mut buf = vec![0u8; 256 * 1024];
    let n = unsafe {
        libc::syscall(
            libc::SYS_syslog,
            SYSLOG_ACTION_READ_ALL,
            buf.as_mut_ptr() as *mut libc::c_char,
            buf.len() as libc::c_int,
        )
    };
    if n > 0 {
        let len = (n as usize).min(buf.len());
        buf.truncate(len);
        Some(buf)
    } else {
        None
    }
}

struct UsbRemountRoGuard {
    mount_cstr: std::ffi::CString,
}

impl Drop for UsbRemountRoGuard {
    fn drop(&mut self) {
        unsafe {
            libc::sync();
            let _ = libc::mount(
                std::ptr::null(),
                self.mount_cstr.as_ptr(),
                std::ptr::null(),
                libc::MS_REMOUNT
                    | libc::MS_RDONLY
                    | libc::MS_NOSUID
                    | libc::MS_NODEV
                    | libc::MS_NOEXEC
                    | libc::MS_NOATIME,
                std::ptr::null(),
            );
        }
    }
}

fn remount_usb_rw_noexec(mount_dir: &Path) -> Result<UsbRemountRoGuard, String> {
    let mp_str = mount_dir
        .to_str()
        .ok_or_else(|| format!("non-UTF8 mount path {}", mount_dir.display()))?;
    let cstr = std::ffi::CString::new(mp_str).map_err(|e| format!("mount cstr: {e}"))?;
    let rc = unsafe {
        libc::mount(
            std::ptr::null(),
            cstr.as_ptr(),
            std::ptr::null(),
            libc::MS_REMOUNT | libc::MS_NOSUID | libc::MS_NODEV | libc::MS_NOEXEC | libc::MS_NOATIME,
            std::ptr::null(),
        )
    };
    if rc != 0 {
        return Err(format!(
            "remount rw,noexec {} failed: {}",
            mount_dir.display(),
            std::io::Error::last_os_error()
        ));
    }
    Ok(UsbRemountRoGuard { mount_cstr: cstr })
}

fn read_proc_uptime_secs() -> u64 {
    std::fs::read_to_string("/proc/uptime")
        .ok()
        .and_then(|s| s.split_whitespace().next().map(str::to_string))
        .and_then(|s| s.split('.').next().and_then(|v| v.parse::<u64>().ok()))
        .unwrap_or_else(|| monotonic_now_ms() / 1000)
}

fn find_system_binary(candidates: &[&str]) -> Option<&'static str> {
    candidates.iter().copied().find(|p| Path::new(p).exists()).and_then(|found| {
        match found {
            "/bin/greenlight-boot" => Some("/bin/greenlight-boot"),
            "/usr/bin/greenlight-boot" => Some("/usr/bin/greenlight-boot"),
            "/sbin/greenlight-boot" => Some("/sbin/greenlight-boot"),
            "/sbin/reboot" => Some("/sbin/reboot"),
            "/bin/reboot" => Some("/bin/reboot"),
            "/usr/sbin/reboot" => Some("/usr/sbin/reboot"),
            _ => None,
        }
    })
}

fn run_bounded_lifecycle_cmd(bin: &str, args: &[String], timeout: Duration) -> Result<(), String> {
    let mut child = Command::new(bin)
        .args(args)
        .stdin(Stdio::null())
        .spawn()
        .map_err(|e| format!("spawn {bin}: {e}"))?;
    let deadline = Instant::now() + timeout;
    loop {
        match child.try_wait() {
            Ok(Some(status)) => {
                if status.success() {
                    return Ok(());
                }
                return Err(format!("{bin} exited with {status}"));
            }
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(format!("{bin} timed out after {:?}", timeout));
                }
                thread::sleep(Duration::from_millis(25));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("wait {bin}: {e}"));
            }
        }
    }
}

fn spawn_lifecycle_background_workers(
    lifecycle: Arc<Mutex<SystemLifecycleController>>,
    lifecycle_rx: mpsc::Receiver<SystemTransitionKind>,
    persist_rt: Arc<PersistRuntime>,
    dual_rev: Arc<DualSourceReverse>,
) {
    // Worker 1: Passive Ed25519 USB Key Watcher (`ro,noexec`, ZERO auto-exec) + boot1 attach
    // + one-shot warm Mesa shader cache persistence (`T ~ 25 s`). Strictly off 60 Hz thread!
    {
        let lc_watch = Arc::clone(&lifecycle);
        let persist_watch = Arc::clone(&persist_rt);
        let _ = thread::Builder::new()
            .name("gl-lifecycle-usb-watch".to_string())
            .spawn(move || {
                // Read boot1 GLC1 control block OFF-LOCK before touching lifecycle mutex (P1-2)!
                if let Ok(store) = Boot1Store::open(DEFAULT_BOOT1_DEVICE, Boot1Policy::HardwareBoot1Only) {
                    let first_boot_notice = store
                        .load_control()
                        .ok()
                        .is_some_and(|c| c.block.first_boot_usb_notice_pending());
                    if let Ok(mut lc) = lc_watch.lock() {
                        lc.attach_boot1_status(true, first_boot_notice);
                    }
                }
                let platform = native_storage_platform();
                let verifier = UsbKeyVerifier::production_default();
                let mut initial_mounts: Option<BTreeSet<String>> = None;
                let mut dumped_log_mounts: BTreeSet<String> = BTreeSet::new();
                let mut last_usb_manifest: Option<String> = None;
                let mut shader_flushed = false;
                let started = Instant::now();

                loop {
                    if !shader_flushed && started.elapsed() >= Duration::from_secs(25) {
                        shader_flushed = true;
                        persist_watch.request_shader_cache_sync();
                    }

                    let proc_mounts = std::fs::read_to_string("/proc/mounts").unwrap_or_default();
                    let init_set = initial_mounts.get_or_insert_with(|| {
                        let first = scan_mounted_usb_state(
                            &proc_mounts,
                            platform.as_ref(),
                            &verifier,
                            &BTreeSet::new(),
                        );
                        first.safe_mount_paths
                    });
                    let scan = scan_mounted_usb_state(
                        &proc_mounts,
                        platform.as_ref(),
                        &verifier,
                        init_set,
                    );

                    let cur_manifest = scan.verified_key.as_ref().map(|k| k.manifest_sha256.clone());
                    if cur_manifest != last_usb_manifest {
                        match scan.verified_key {
                            Some(ref key) => gl_log!(
                                "GREENLIGHT_USB_KEY_VERIFIED: kind={:?} version={} layout={} mount={} after_boot={}",
                                key.kind, key.version, key.layout, key.mount_path, key.inserted_after_boot
                            ),
                            None => gl_log!("GREENLIGHT_USB_KEY_CLEARED"),
                        }
                        last_usb_manifest = cur_manifest;
                    }

                    let sd_gl_data = persist_watch.is_sd_data_persistent();
                    let boot1_active = persist_watch.is_boot1_active();
                    let live_usb_active = persist_watch.is_live_usb_active();
                    let sd_inserted = sd_gl_data
                        || parse_proc_mounts(&proc_mounts).iter().any(|m| {
                            matches!(m.mount_point.to_str(), Some("/mnt/sd" | "/mnt/maps"))
                        });
                    let sd_maps = dir_has_glmap(Path::new("/mnt/maps"))
                        || dir_has_glmap(Path::new("/mnt/sd/maps"));

                    let clear_first_boot_flag = if let Ok(mut lc) = lc_watch.lock() {
                        lc.set_storage_state_with_backends(
                            sd_gl_data,
                            boot1_active,
                            live_usb_active,
                            sd_inserted,
                            sd_maps,
                        );
                        lc.set_usb_key(scan.verified_key, scan.any_removable_usb_mounted);
                        lc.take_pending_clear_first_boot_flag()
                    } else {
                        false
                    };
                    if clear_first_boot_flag {
                        persist_watch.request_clear_first_boot_usb_notice();
                    }

                    // Passive one-shot diagnostic export (`greenlight-dump-logs` marker on safe
                    // removable FAT32 USB): briefly remounts rw,nosuid,nodev,noexec, writes bounded
                    // zero-secret snapshot, syncs, and ALWAYS remounts ro via RAII Drop guard.
                    dumped_log_mounts.retain(|p| scan.safe_mount_paths.contains(p));
                    for dump_mp in &scan.dump_log_mounts {
                        let mp_str = dump_mp.display().to_string();
                        if !dumped_log_mounts.insert(mp_str) {
                            continue;
                        }
                        let fresh_mounts =
                            std::fs::read_to_string("/proc/mounts").unwrap_or_default();
                        let still_safe = parse_proc_mounts(&fresh_mounts).into_iter().any(|e| {
                            e.mount_point == *dump_mp
                                && is_safe_ro_noexec_usb_mount(&e, platform.as_ref()).is_ok()
                        });
                        if !still_safe || !has_valid_dump_logs_marker(dump_mp) {
                            continue;
                        }
                        let snap = lc_watch
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .snapshot(monotonic_now_ms());
                        let dmesg = read_kernel_dmesg_bounded();
                        let uptime_s = read_proc_uptime_secs();
                        match remount_usb_rw_noexec(dump_mp) {
                            Ok(_ro_guard) => {
                                let log_dirs = [
                                    Path::new("/tmp"),
                                    Path::new("/run/greenlight"),
                                    Path::new("/tmp/greenlight-recorder"),
                                ];
                                let proc_files = [
                                    ("cmdline", Path::new("/proc/cmdline")),
                                    ("uptime", Path::new("/proc/uptime")),
                                    ("meminfo", Path::new("/proc/meminfo")),
                                    ("mounts", Path::new("/proc/mounts")),
                                    ("healthy", Path::new("/tmp/greenlight-healthy")),
                                ];
                                match export_diagnostic_snapshot(
                                    dump_mp,
                                    uptime_s,
                                    &snap,
                                    dmesg.as_deref(),
                                    &log_dirs,
                                    &proc_files,
                                ) {
                                    Ok(rep) => gl_log!(
                                        "GREENLIGHT_USB_LOG_DUMP_OK: dir={} files={} bytes={} warnings={}",
                                        rep.output_dir.display(),
                                        rep.files_written,
                                        rep.bytes_written,
                                        rep.warnings.len()
                                    ),
                                    Err(e) => gl_warn!("GREENLIGHT_USB_LOG_DUMP_WARN: {e}"),
                                }
                            }
                            Err(e) => gl_warn!("GREENLIGHT_USB_LOG_DUMP_REMOUNT_WARN: {e}"),
                        }
                    }

                    thread::sleep(Duration::from_secs(2));
                }
            });
    }

    // Worker 2: Single-flight double-checked lifecycle transition executor (Check #2 pre-kexec).
    {
        let lc_exec = Arc::clone(&lifecycle);
        let persist_exec = Arc::clone(&persist_rt);
        let rev_exec = Arc::clone(&dual_rev);
        let _ = thread::Builder::new()
            .name("gl-lifecycle-exec".to_string())
            .spawn(move || {
                let platform = native_storage_platform();
                while let Ok(kind) = lifecycle_rx.recv() {
                    if let Ok(mut lc) = lc_exec.lock() {
                        lc.set_transition_progress(kind, 25);
                    }

                    // 1. Durable pre-transition quiesce (settings, pairings, vaults, warm shaders).
                    let _ = persist_exec.flush_for_lifecycle_transition(Duration::from_millis(1_500));

                    let (install_mode, expected_key, verifier) = {
                        let Ok(mut lc) = lc_exec.lock() else {
                            continue;
                        };
                        lc.set_transition_progress(kind, 55);
                        (
                            lc.install_mode(),
                            lc.current_usb_key(),
                            lc.usb_verifier().clone(),
                        )
                    };

                    // 2. For USB Update: re-verify live /proc/mounts ro,noexec + Ed25519 + SHA-256
                    //    OUTSIDE the mutex immediately prior to Check #2 (closes TOCTOU!).
                    let reverified_key = if kind == SystemTransitionKind::Update {
                        let proc_mounts = std::fs::read_to_string("/proc/mounts").unwrap_or_default();
                        match expected_key.as_ref().and_then(|exp| {
                            reverify_live_usb_key_mount(
                                &proc_mounts,
                                platform.as_ref(),
                                &verifier,
                                exp,
                            )
                            .ok()
                        }) {
                            Some(fresh) => Some(fresh),
                            None => {
                                gl_warn!(
                                    "GREENLIGHT_LIFECYCLE_CHECK2_BLOCKED: kind={kind:?} reason=UsbKeyReverifyFailed"
                                );
                                if let Ok(mut lc) = lc_exec.lock() {
                                    lc.finish_transition(
                                        kind,
                                        Err(SafetyInterlockBlock::BackupUnverified),
                                    );
                                }
                                continue;
                            }
                        }
                    } else {
                        None
                    };

                    // 3. Check #2 immediately prior to kexec-stock / skip-once!
                    let check2_args = {
                        let Ok(mut lc) = lc_exec.lock() else {
                            continue;
                        };
                        lc.telemetry_mut().reverse_active = rev_exec.is_effective_reverse();
                        let now_ms = monotonic_now_ms();
                        if install_mode == InstallMode::SdOnly
                            && kind == SystemTransitionKind::RebootToStock
                        {
                            // SD-only reboot-to-stock enforces Check #2 hardware interlocks
                            // (require_battery=false: writes 0 flash bytes, aligned 1:1 with #55!).
                            if let Some(block) = lc
                                .telemetry()
                                .evaluate_blocks(now_ms, false, false, true, false)
                                .into_iter()
                                .next()
                            {
                                lc.finish_transition(kind, Err(block));
                                Err(block)
                            } else {
                                lc.set_transition_progress(kind, 90);
                                Ok(vec!["skip-once".to_string()])
                            }
                        } else {
                            lc.check2_and_build_kexec_args(kind, now_ms, reverified_key.as_ref())
                        }
                    };

                    let args = match check2_args {
                        Ok(a) => a,
                        Err(block) => {
                            gl_warn!(
                                "GREENLIGHT_LIFECYCLE_CHECK2_BLOCKED: kind={kind:?} reason={block:?}"
                            );
                            continue;
                        }
                    };

                    let Some(boot_bin) = find_system_binary(&[
                        "/bin/greenlight-boot",
                        "/usr/bin/greenlight-boot",
                        "/sbin/greenlight-boot",
                    ]) else {
                        gl_warn!("GREENLIGHT_LIFECYCLE_EXEC_ERR: greenlight-boot not found");
                        if let Ok(mut lc) = lc_exec.lock() {
                            lc.finish_transition(kind, Err(SafetyInterlockBlock::BackupUnverified));
                        }
                        continue;
                    };

                    gl_log!("GREENLIGHT_LIFECYCLE_EXEC: bin={boot_bin} kind={kind:?} args={args:?}");
                    unsafe {
                        libc::sync();
                    }
                    let exec_res =
                        run_bounded_lifecycle_cmd(boot_bin, &args, Duration::from_secs(30));
                    match exec_res {
                        Ok(()) => {
                            if install_mode == InstallMode::SdOnly
                                && kind == SystemTransitionKind::RebootToStock
                            {
                                unsafe {
                                    libc::sync();
                                }
                                if let Some(reboot_bin) =
                                    find_system_binary(&["/sbin/reboot", "/bin/reboot", "/usr/sbin/reboot"])
                                {
                                    let _ = run_bounded_lifecycle_cmd(
                                        reboot_bin,
                                        &["-f".to_string()],
                                        Duration::from_secs(5),
                                    );
                                }
                            }
                            if let Ok(mut lc) = lc_exec.lock() {
                                lc.finish_transition(kind, Ok(()));
                            }
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_LIFECYCLE_EXEC_ERR: {e}");
                            if let Ok(mut lc) = lc_exec.lock() {
                                lc.finish_transition(
                                    kind,
                                    Err(SafetyInterlockBlock::BackupUnverified),
                                );
                            }
                        }
                    }
                }
            });
    }
}

pub fn run_cmu_supervisor() {
    let boot_t = Instant::now();
    let waterfall = Arc::new(BootWaterfall::new(FlightEmitter::new("daemon")));
    waterfall.emit_stage(BootStage::GreenlightdReady, Some("exec"));

    let mut health_gate = DaemonHealthGate::default();
    health_gate.clear_stale();

    // Start strictly O(1) non-blocking persistence runtime so DO_WDI & GPIO43 spawn at T=0.
    let persist_rt = PersistRuntime::start_native(PersistRuntimeConfig::for_cmu_from_env());

    let cli_args: Vec<String> = std::env::args().collect();
    let prewake_cfg = PreWakeRuntimeConfig::from_env_and_args(&cli_args);
    let prewake_hw_acc_probe = probe_hw_acc_on();
    let prewake_init_acc_on = resolve_initial_acc_on(&prewake_cfg, prewake_hw_acc_probe);
    let prewake_seed_vip_acc_off =
        should_seed_vip_boot_acc_off(&prewake_cfg, prewake_hw_acc_probe, prewake_init_acc_on);
    if prewake_cfg.enabled {
        gl_log!(
            "GREENLIGHT_PREWAKE_ENABLED: init_acc_on={} hw_acc={:?} seed_vip_acc_off={} timeout_ms={} min_batt_mv={} bench_ctl={}",
            prewake_init_acc_on,
            prewake_hw_acc_probe,
            prewake_seed_vip_acc_off,
            prewake_cfg.prewake_timeout_ms,
            prewake_cfg.min_battery_mv,
            prewake_cfg.allow_bench_control
        );
    }

    // Zero disk I/O at T=0 before DO_WDI/GPIO43 spawn; post-drive & boot1 hydrate on background threads.
    let postdrive_cfg = PostDriveDaemonConfig::parse_flags(&cli_args);
    let lifecycle = Arc::new(Mutex::new(SystemLifecycleController::from_cmdline_only()));
    let (lifecycle_tx, lifecycle_rx) = mpsc::sync_channel::<SystemTransitionKind>(1);

    let shared = SupervisorShared {
        hw_status: Arc::new(Mutex::new(HardwareStatus::default())),
        vip_telem: Arc::new(vip::linux::VipLiveTelemetry::default()),
        persist_rt,
        lifecycle,
        lifecycle_tx,
        prewake_bridge: Arc::new(PreWakeVipBridge::new(prewake_cfg.enabled)),
        in_live_carplay_flag: Arc::new(AtomicBool::new(false)),
        carplay_audio_demand: Arc::new(AtomicU8::new(0)),
        display_sleeping: Arc::new(AtomicBool::new(false)),
        // Hold cold-boot backlight dark (0) until Frame 0 DRM swap completes (#43, #44).
        desired_brightness: Arc::new(AtomicU16::new(0)),
        postdrive_darkened: Arc::new(AtomicBool::new(false)),
        carplay_hid: Arc::new(Mutex::new(CarPlayHidState::default())),
        dual_rev: Arc::new(DualSourceReverse::new()),
        camera_detected: Arc::new(AtomicBool::new(false)),
        ui_events: Arc::new(Mutex::new(VecDeque::new())),
        amp_volume_events: Arc::new(Mutex::new(VecDeque::new())),
        vip_tx_queue: Arc::new(Mutex::new(VecDeque::new())),
    };

    let rev_min_bl = POSTDRIVE_MIN_RESTORE_BRIGHTNESS.max(PREWAKE_REVERSE_MIN_BRIGHTNESS);

    // 1. Direct SoC GPIO43 (DI_VIP_SHIFTR) synchronous T=0 sample + 5 ms poller (FMVSS 111).
    let _rev_gpio_handle = {
        let rev_bg = Arc::clone(&shared.dual_rev);
        let rev_edge = Arc::clone(&shared.dual_rev);
        let cp_live_bg = Arc::clone(&shared.in_live_carplay_flag);
        let cp_hid_bg = Arc::clone(&shared.carplay_hid);
        let rev_bl_bg = Arc::clone(&shared.desired_brightness);
        let rev_sleep_bg = Arc::clone(&shared.display_sleeping);
        let rev_pd_dark_bg = Arc::clone(&shared.postdrive_darkened);
        let gpio_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let gpio_rec = FlightEmitter::new("daemon");
        reverse_gpio::linux::init_and_spawn_reverse_gpio(rev_bg, move |engaged| {
            if engaged || rev_edge.is_hardware_reverse() {
                rev_pd_dark_bg.store(false, Ordering::Release);
                rev_sleep_bg.store(false, Ordering::Release);
                if rev_bl_bg.load(Ordering::Acquire) < rev_min_bl {
                    rev_bl_bg.store(5000, Ordering::Release);
                }
                sync_carplay_hid_live(
                    false,
                    &rev_edge,
                    &cp_live_bg,
                    &cp_hid_bg,
                    gpio_hid_sock.as_ref(),
                    &gpio_rec,
                );
            }
        })
    };

    // Sample `dual_rev` AFTER synchronous T=0 GPIO43 init: Reverse bypasses cold-boot dark gate in 0 ms!
    let init_rev_t0 = shared.dual_rev.is_effective_reverse();
    let (init_br, init_sleeping) =
        initial_cold_boot_brightness(init_rev_t0, &prewake_cfg, prewake_init_acc_on);
    shared.desired_brightness.store(init_br, Ordering::Release);
    shared
        .display_sleeping
        .store(init_sleeping, Ordering::Release);
    // Pre-arm Stealth Pre-Wake audio/display bridge atomics BEFORE spawning the VIP SPI thread
    // so Bose/TAU stays 100% silent from T=0 ns on ACC-OFF door-open boots (zero startup race).
    if prewake_cfg.enabled && !prewake_init_acc_on {
        shared.prewake_bridge.set_audio_muted(true);
        if !init_rev_t0 {
            shared.prewake_bridge.set_stealth_dark(true);
        }
    }

    // 2. Start Renesas VIP SPI + 400 ms DO_WDI watchdog + Power/Sleep thread IMMEDIATELY (T=0).
    let vip_handle = spawn_vip_thread(VipThreadArgs {
        telemetry: Arc::clone(&shared.vip_telem),
        dual_rev: Arc::clone(&shared.dual_rev),
        camera_detected: Arc::clone(&shared.camera_detected),
        carplay_flag: Arc::clone(&shared.in_live_carplay_flag),
        carplay_audio_demand: Arc::clone(&shared.carplay_audio_demand),
        display_sleeping: Arc::clone(&shared.display_sleeping),
        desired_brightness: Arc::clone(&shared.desired_brightness),
        postdrive_darkened: Arc::clone(&shared.postdrive_darkened),
        postdrive_cfg,
        carplay_hid: Arc::clone(&shared.carplay_hid),
        ui_events: Arc::clone(&shared.ui_events),
        amp_volume_events: Arc::clone(&shared.amp_volume_events),
        vip_tx_queue: Arc::clone(&shared.vip_tx_queue),
        persist_rt: Arc::clone(&shared.persist_rt),
        prewake_cfg: prewake_cfg.clone(),
        prewake_init_acc_on,
        seed_vip_acc_off: prewake_seed_vip_acc_off,
        prewake_bridge: Arc::clone(&shared.prewake_bridge),
        lifecycle: Arc::clone(&shared.lifecycle),
    });

    // 2b. Start passive Ed25519 USB Key watcher + double-checked kexec-stock lifecycle runner
    //     STRICTLY after GPIO43 & VIP DO_WDI are live!
    spawn_lifecycle_background_workers(
        Arc::clone(&shared.lifecycle),
        lifecycle_rx,
        Arc::clone(&shared.persist_rt),
        Arc::clone(&shared.dual_rev),
    );

    // Gate signaling `Option<bool>` (Some(smooth_reveal)) once Frame 0 DRM swap completes.
    let first_frame_gate: Arc<(Mutex<Option<bool>>, Condvar)> =
        Arc::new((Mutex::new(None), Condvar::new()));

    // 3. Background LVDS reveal, touch handoff, deferred I2C probes & early-boot radio telemetry.
    //    Runs strictly OFF the Frame-0 critical path (except 0 ms FMVSS 111 Reverse backlight wake).
    {
        let probe_status = Arc::clone(&shared.hw_status);
        let probe_brightness = Arc::clone(&shared.desired_brightness);
        let probe_rev = Arc::clone(&shared.dual_rev);
        let probe_ui_events = Arc::clone(&shared.ui_events);
        let probe_cp_live = Arc::clone(&shared.in_live_carplay_flag);
        let probe_sleeping = Arc::clone(&shared.display_sleeping);
        let probe_gate = Arc::clone(&first_frame_gate);
        let probe_wf = Arc::clone(&waterfall);
        thread::spawn(move || {
            let mut smooth_reveal = false;
            if !init_rev_t0 {
                // Wait for Frame 0 DRM swap while polling Reverse every 10 ms (0 ms FMVSS 111 bypass).
                let (lock, cvar) = &*probe_gate;
                let mut ready = lock.lock().unwrap_or_else(|e| e.into_inner());
                loop {
                    if let Some(smooth) = *ready {
                        smooth_reveal = smooth;
                        break;
                    }
                    if probe_rev.is_effective_reverse() {
                        smooth_reveal = false;
                        break;
                    }
                    let (guard, _) = cvar
                        .wait_timeout(ready, Duration::from_millis(10))
                        .unwrap_or_else(|e| e.into_inner());
                    ready = guard;
                }
            }

            let (_, applied_br) = probe::apply_initial_lvds_brightness(
                Some(&probe_status),
                &probe_brightness,
                &probe_rev,
                smooth_reveal && !probe_rev.is_effective_reverse(),
            );
            if applied_br > 0 {
                probe_wf.emit_custom(
                    "backlight_revealed",
                    Some(&format!("brightness={applied_br}")),
                );
            }

            // Spawn LVDS UART1 touch thread AFTER initial reveal closes `/dev/ttymxc0` (zero contention).
            let lvds_spawn_t = Instant::now();
            input::spawn_lvds_touch_thread(
                probe_ui_events,
                Arc::clone(&probe_brightness),
                probe_cp_live,
                probe_sleeping,
            );

            // If we started stealth-dark (applied_br < rev_min_bl), watch for Reverse edges during
            // `input.rs`'s 600 ms open delay (stop at 450 ms -> >=135 ms UART1 safety margin!).
            if applied_br < rev_min_bl {
                while lvds_spawn_t.elapsed() < Duration::from_millis(450) {
                    if probe_rev.is_effective_reverse() {
                        let (_, rev_br) = probe::apply_initial_lvds_brightness(
                            Some(&probe_status),
                            &probe_brightness,
                            &probe_rev,
                            false,
                        );
                        probe_wf.emit_custom(
                            "backlight_revealed",
                            Some(&format!("brightness={rev_br},reason=reverse")),
                        );
                        break;
                    }
                    thread::sleep(Duration::from_millis(10));
                }
            }

            // Ensure Frame 0 DRM/EGL init finished before running slow I2C probes (MFi GPIO16 + ADV7180).
            {
                let (lock, cvar) = &*probe_gate;
                let mut ready = lock.lock().unwrap_or_else(|e| e.into_inner());
                while ready.is_none() {
                    ready = cvar.wait(ready).unwrap_or_else(|e| e.into_inner());
                }
            }

            // Live `--cmu`: read-only ADV7180 probe (NEVER force synthetic color bars in live mode!).
            probe::run_deferred_i2c_probes(Some(&probe_status), false);
            probe::refresh_subsystems(Some(&probe_status), None);
            gl_log!("=== GREENLIGHT_CMU_SUPERVISOR_RUNNING ===");

            let mut hostapd_seen = false;
            let mut fe80_seen = false;
            let mut last_full_refresh = Instant::now();
            let early_poll_deadline = Instant::now() + Duration::from_secs(15);
            loop {
                if !hostapd_seen
                    && (Path::new("/var/run/hostapd/wlan0").exists()
                        || Path::new("/tmp/greenlight-ap-up").exists())
                {
                    hostapd_seen = true;
                    probe_wf.emit_stage(BootStage::HostapdReady, Some("ap_up"));
                }
                if !fe80_seen && probe::has_ipv6_link_local("wlan0") {
                    fe80_seen = true;
                    probe_wf.emit_stage(BootStage::Wlan0Fe80Ready, Some("if_inet6"));
                }

                let fast_poll = (!hostapd_seen || !fe80_seen) && Instant::now() < early_poll_deadline;
                if fast_poll {
                    thread::sleep(Duration::from_millis(100));
                    if last_full_refresh.elapsed() >= Duration::from_secs(2) {
                        probe::refresh_subsystems(Some(&probe_status), None);
                        last_full_refresh = Instant::now();
                    }
                } else {
                    thread::sleep(Duration::from_secs(2));
                    probe::refresh_subsystems(Some(&probe_status), None);
                    last_full_refresh = Instant::now();
                }
            }
        });
    }

    // 4. Single unified 60 FPS compositor thread (spawned IMMEDIATELY before SHM/IPC/UART5!).
    //    EGL context stays strictly single-thread local; DRM Frame 0 paints FIRST so exec -> glass
    //    stays <= 300 ms, then cold-boot backlight gate releases and non-critical IPC binds next.
    let ui_gate = Arc::clone(&first_frame_gate);
    let ui_wf = Arc::clone(&waterfall);
    let _ui_thread = thread::spawn(move || {
        let preview = shared.persist_rt.settings_snapshot();
        let (backend, mut engine, init_rev) = DisplayBackend::open(
            &preview,
            &shared.dual_rev,
            &prewake_cfg,
            prewake_init_acc_on,
            &shared.hw_status,
            &mut health_gate,
        );
        let backend_tag = if backend.is_kodo_gles() {
            "kodo_gles2"
        } else {
            "cpu_drm"
        };
        let exec_ms = boot_t.elapsed().as_millis();
        let frame_detail = format!("backend={backend_tag},exec_ms={exec_ms}");
        ui_wf.emit_stage(BootStage::DrmReady, Some(&frame_detail));
        ui_wf.emit_custom("kodo_first_frame", Some(&frame_detail));

        // Release cold-boot backlight gate & start Kodo First Breath reveal ONLY after Frame 0
        // has swapped to DRM (#43, #44).
        let (reveal_br, smooth_reveal) = post_first_frame_reveal_brightness(
            &preview,
            shared.dual_rev.is_effective_reverse(),
            &prewake_cfg,
            prewake_init_acc_on,
            shared.desired_brightness.load(Ordering::Acquire),
        );
        shared.desired_brightness.store(reveal_br, Ordering::Release);
        {
            let (lock, cvar) = &*ui_gate;
            let mut ready = lock.lock().unwrap_or_else(|e| e.into_inner());
            *ready = Some(smooth_reveal);
            cvar.notify_all();
        }
        if engine.is_cold_boot_reveal_armed() {
            engine.begin_cold_boot_reveal();
        }

        // Now bind CODA960 + IPU2 IC camera DMABUF IPC, SHM buffers, UART5 RDS & UDP control off Frame-0 path.
        let video_ipc = VideoIpcServer::bind(VIDEO_SOCK_PATH);
        let camera_ipc = if backend.supports_video_ipc() {
            VideoIpcServer::bind(CAMERA_SOCK_PATH)
        } else {
            None
        };
        let proj_reader =
            projection_shm::linux::ProjectionShmReader::open_or_create(PROJECTION_SHM_PATH).ok();
        let cam_reader =
            projection_shm::linux::ProjectionShmReader::open_or_create(CAMERA_SHM_PATH).ok();
        let uart5_rds_rx = spawn_uart5_rds_reader();
        input::spawn_control_udp_thread(Arc::clone(&shared.ui_events));
        let hid_sock = UdpSocket::bind("127.0.0.1:0").ok();

        CompositorRuntime::new(CompositorBoot {
            backend,
            engine,
            init_rev,
            health_gate,
            video_ipc,
            camera_ipc,
            proj_reader,
            cam_reader,
            uart5_rds_rx,
            shared,
            prewake_cfg,
            prewake_init_acc_on,
            hid_sock,
            cli_args,
            boot_t,
            waterfall: ui_wf,
        })
        .run();
    });

    let _ = vip_handle.join();
}

struct CompositorBoot {
    backend: DisplayBackend,
    engine: KodoEngine,
    init_rev: bool,
    health_gate: DaemonHealthGate,
    video_ipc: Option<VideoIpcServer>,
    camera_ipc: Option<VideoIpcServer>,
    proj_reader: Option<projection_shm::linux::ProjectionShmReader>,
    cam_reader: Option<projection_shm::linux::ProjectionShmReader>,
    uart5_rds_rx: std::sync::mpsc::Receiver<Vec<u8>>,
    shared: SupervisorShared,
    prewake_cfg: PreWakeRuntimeConfig,
    prewake_init_acc_on: bool,
    hid_sock: Option<UdpSocket>,
    cli_args: Vec<String>,
    boot_t: Instant,
    waterfall: Arc<BootWaterfall>,
}

#[derive(Default)]
struct LoopCounters {
    last_vhal_rev: u64,
    last_carplay_live: bool,
    last_carplay_video_ready: bool,
    last_prewake_carplay_live: bool,
    last_usb_lib_gen: u64,
    last_usb_duck_db: u8,
    last_usb_rms_bits: Option<u32>,
    native_touch_down: bool,
    dmabuf_frames_presented: u64,
    last_status_sec: u32,
    last_usb_gen: u64,
    last_cam_signal: Option<(bool, bool)>,
    last_cam_ipc_signal_state: Option<u8>,
    camera_hw_detected_logged: bool,
    last_ui_brightness: u16,
    last_proj_seq: u32,
    shm_has_frame: bool,
    last_cam_seq: u32,
    cam_has_frame: bool,
    last_carplay_edge_luma: Option<u8>,
    last_reverse_edge_luma: Option<u8>,
    last_pushed_edge_luma: Option<u8>,
    pushed_edge_luma_init: bool,
    last_presented_screen: Option<Screen>,
    last_lifecycle_sync_ms: u64,
}

/// Map backup camera SHM header (`ProjectionHeader::reserved[2]`) onto Kodo's
/// `(locked, warming_up)` signal tuple for the 150 ms hardware-lock fade-in & 1.5 s warm-up grace.
fn decode_reverse_camera_signal(hdr: Option<projection_shm::ProjectionHeader>) -> (bool, bool) {
    let Some(h) = hdr else {
        return (false, false);
    };
    if h.magic != projection_shm::PROJECTION_MAGIC || h.active != 1 || h.frame_seq == 0 {
        return (false, false);
    }
    match h.camera_signal_state() {
        projection_shm::CameraSignalState::WarmingUp => (false, true),
        projection_shm::CameraSignalState::Locked | projection_shm::CameraSignalState::Legacy => {
            (true, false)
        }
    }
}

/// Returns `true` when ADV7182 has proven a real OEM rear camera is installed (`Locked == 2` via
/// zero-copy `camera.sock` OR background SHM `reserved[2] == 2` — even while `!demand` during the
/// 30 s boot detection window!). Bench CMUs without a camera stay `WarmingUp (1)` -> `false`.
fn is_camera_hardware_detected(
    hdr: Option<projection_shm::ProjectionHeader>,
    cam_ipc_sig_state: Option<u8>,
) -> bool {
    if cam_ipc_sig_state == Some(2) {
        return true;
    }
    hdr.is_some_and(|h| {
        h.magic == projection_shm::PROJECTION_MAGIC
            && h.camera_signal_state() == projection_shm::CameraSignalState::Locked
    })
}

/// Resolve effective Kodo `(locked, warming_up)` signal across zero-copy RG16 DMABUF (`camera.sock`)
/// and legacy/fallback SHM (`/dev/shm/greenlight-camera.bgra`).
fn resolve_reverse_camera_signal(
    hdr: Option<projection_shm::ProjectionHeader>,
    cam_ipc_connected: bool,
    cam_dmabuf_live: bool,
    cam_ipc_sig_state: Option<u8>,
) -> (bool, bool) {
    if cam_dmabuf_live {
        return match cam_ipc_sig_state {
            Some(1) => (false, true),
            Some(0) | Some(2) => (true, false),
            _ => decode_reverse_camera_signal(hdr),
        };
    }
    if cam_ipc_connected {
        if cam_ipc_sig_state == Some(1) {
            return (false, true);
        }
        if hdr.is_some_and(|h| {
            h.magic == projection_shm::PROJECTION_MAGIC
                && matches!(
                    h.camera_signal_state(),
                    projection_shm::CameraSignalState::WarmingUp
                        | projection_shm::CameraSignalState::Locked
                )
        }) {
            // Brief 1-frame (<16 ms) wait for first fresh RG16 DMABUF PRESENT after demand rises.
            return (false, true);
        }
    }
    decode_reverse_camera_signal(hdr)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CameraUploadMode {
    Skip,
    LegacyBgra,
    PingPongRgb565,
}

fn choose_camera_upload_mode(
    hdr: Option<projection_shm::ProjectionHeader>,
    last_cam_seq: u32,
) -> CameraUploadMode {
    let Some(h) = hdr else {
        return CameraUploadMode::Skip;
    };
    if h.magic != projection_shm::PROJECTION_MAGIC
        || h.active != 1
        || h.frame_seq == 0
        || h.frame_seq == last_cam_seq
    {
        return CameraUploadMode::Skip;
    }
    match h.pixel_format() {
        Some(projection_shm::ShmPixelFormat::PingPongRgb565) => CameraUploadMode::PingPongRgb565,
        Some(projection_shm::ShmPixelFormat::LegacyBgra8888) => CameraUploadMode::LegacyBgra,
        None => CameraUploadMode::Skip,
    }
}

/// Unpack a little-endian `RGB565` camera slot (`src_w x src_h`) into an `800x480` `0xAARRGGBB`
/// framebuffer for the rare non-GLES2 `DisplayBackend::Cpu` fallback (zero heap allocations).
fn rgb565_to_bgra8888_nearest(src_w: u32, src_h: u32, rgb565_bytes: &[u8], dst: &mut [u32]) {
    let sw = src_w as usize;
    let sh = src_h as usize;
    if sw == 0 || sh == 0 || dst.len() < SCREEN_W * SCREEN_H {
        return;
    }
    let Some(needed) = sw.checked_mul(sh).and_then(|px| px.checked_mul(2)) else {
        return;
    };
    if rgb565_bytes.len() < needed {
        return;
    }
    for dy in 0..SCREEN_H {
        let sy = (dy * sh) / SCREEN_H;
        let src_row = sy * sw * 2;
        let dst_row = dy * SCREEN_W;
        for dx in 0..SCREEN_W {
            let sx = (dx * sw) / SCREEN_W;
            let off = src_row + sx * 2;
            let px = u16::from_le_bytes([rgb565_bytes[off], rgb565_bytes[off + 1]]);
            let r5 = ((px >> 11) & 0x1f) as u32;
            let g6 = ((px >> 5) & 0x3f) as u32;
            let b5 = (px & 0x1f) as u32;
            let r = (r5 << 3) | (r5 >> 2);
            let g = (g6 << 2) | (g6 >> 4);
            let b = (b5 << 3) | (b5 >> 2);
            dst[dst_row + dx] = 0xFF00_0000 | (r << 16) | (g << 8) | b;
        }
    }
}

/// 16-pixel (<1 us CPU) BT.601 average luma sampler along the Concept #7 Volume HUD right wing
/// (`x = 680..780, y = 140..340` scaled to `(width, height)`) for `0xAARRGGBB` / BGRA frames.
fn sample_bgra_right_edge_luma(buf: &[u32], width: usize, height: usize) -> Option<u8> {
    if width == 0 || height == 0 {
        return None;
    }
    let needed = width.checked_mul(height)?;
    if buf.len() < needed {
        return None;
    }
    const XS_800: [usize; 4] = [688, 718, 748, 778];
    const YS_480: [usize; 4] = [150, 210, 270, 330];
    let mut sum: u32 = 0;
    for &y800 in &YS_480 {
        let sy = ((y800 * height) / 480).min(height - 1);
        let row_off = sy * width;
        for &x800 in &XS_800 {
            let sx = ((x800 * width) / 800).min(width - 1);
            let px = buf[row_off + sx];
            let r = (px >> 16) & 0xFF;
            let g = (px >> 8) & 0xFF;
            let b = px & 0xFF;
            sum += (77 * r + 150 * g + 29 * b) >> 8;
        }
    }
    Some((sum / 16) as u8)
}

/// 16-pixel (<1 us CPU) BT.601 average luma sampler along the Concept #7 Volume HUD right wing
/// for little-endian `RGB565` Reverse camera SHM slots.
fn sample_rgb565_right_edge_luma(src_w: u32, src_h: u32, rgb565_bytes: &[u8]) -> Option<u8> {
    let sw = src_w as usize;
    let sh = src_h as usize;
    if sw == 0 || sh == 0 {
        return None;
    }
    let needed = sw.checked_mul(sh)?.checked_mul(2)?;
    if rgb565_bytes.len() < needed {
        return None;
    }
    const XS_800: [usize; 4] = [688, 718, 748, 778];
    const YS_480: [usize; 4] = [150, 210, 270, 330];
    let mut sum: u32 = 0;
    for &y800 in &YS_480 {
        let sy = ((y800 * sh) / 480).min(sh - 1);
        let row_off = sy * sw * 2;
        for &x800 in &XS_800 {
            let sx = ((x800 * sw) / 800).min(sw - 1);
            let off = row_off + sx * 2;
            let px = u16::from_le_bytes([rgb565_bytes[off], rgb565_bytes[off + 1]]);
            let r5 = ((px >> 11) & 0x1f) as u32;
            let g6 = ((px >> 5) & 0x3f) as u32;
            let b5 = (px & 0x1f) as u32;
            let r = (r5 << 3) | (r5 >> 2);
            let g = (g6 << 2) | (g6 >> 4);
            let b = (b5 << 3) | (b5 >> 2);
            sum += (77 * r + 150 * g + 29 * b) >> 8;
        }
    }
    Some((sum / 16) as u8)
}

fn apply_prewake_outcome(
    outcome: PreWakeStepOutcome,
    vip_tx_queue: &Mutex<VecDeque<vip::VipMessage>>,
    persist_rt: &PersistRuntime,
    audio_player: &mut UsbAudioPlayer,
) {
    if !outcome.vip_messages.is_empty()
        && let Ok(mut txq) = vip_tx_queue.lock()
    {
        for msg in outcome.vip_messages {
            if txq.len() < 32 {
                txq.push_back(msg);
            }
        }
    }
    if outcome.trigger_persist_quiesce {
        let _ = persist_rt.trigger_acc_off_quiesce();
    }
    if outcome.trigger_persist_resume {
        let _ = persist_rt.trigger_acc_on_resume();
    }
    if outcome.suppress_usb_audio && audio_player.is_playing() {
        audio_player.pause();
    }
}

/// Unified 60.0 FPS DRM/KMS compositor runtime driving both `KodoGles` (primary Vivante GC2000)
/// and `CpuDrm` (fallback) through one single event/input/subsystem/power/render loop.
struct CompositorRuntime {
    backend: DisplayBackend,
    engine: KodoEngine,
    health_gate: DaemonHealthGate,
    video_ipc: Option<VideoIpcServer>,
    camera_ipc: Option<VideoIpcServer>,
    proj_reader: Option<projection_shm::linux::ProjectionShmReader>,
    cam_reader: Option<projection_shm::linux::ProjectionShmReader>,
    uart5_rds_rx: std::sync::mpsc::Receiver<Vec<u8>>,
    proj_buf: Vec<u32>,
    cam_buf: Vec<u32>,
    shared: SupervisorShared,
    subsys: DaemonSubsystems<AsyncAlsaAudioHardware, AtomicBacklightSink>,
    prewake: PreWakeCoordinator<LinuxPreWakeServiceHooks>,
    continuity_ipc: ContinuityIpcBridge,
    pairing: PairingController<LinuxBluezBackend>,
    map_rt: MapRuntime,
    audio_player: UsbAudioPlayer,
    vehicle_hal: VehicleHalCoordinator,
    vehicle_hal_ipc: Option<VehicleHalIpcServer>,
    hid_sock: Option<UdpSocket>,
    ui_rec: FlightEmitter,
    waterfall: Arc<BootWaterfall>,
    boot_t: Instant,

    // Hot-loop state & zero-alloc scratch buffers
    vhal_late_hydrated: bool,
    vhal_late_eq_hydrated: bool,
    last_kodo_lifecycle: SystemLifecycleUiState,
    last_rev_hw: bool,
    last_frame: Instant,
    fps_tracker: UiFpsLogTracker,
    ui_multitouch: MultiTouchRouter,
    last_overlay_flip: Instant,
    counters: LoopCounters,
    pending_events: Vec<UiEvent>,
    drained_actions: Vec<KodoAction>,
    continuity_events: Vec<ContinuityEvent>,
}

impl CompositorRuntime {
    fn new(boot: CompositorBoot) -> Self {
        let CompositorBoot {
            backend,
            mut engine,
            init_rev,
            health_gate,
            mut video_ipc,
            mut camera_ipc,
            proj_reader,
            cam_reader,
            uart5_rds_rx,
            shared,
            prewake_cfg,
            prewake_init_acc_on,
            hid_sock,
            cli_args,
            boot_t,
            waterfall,
        } = boot;

        if !backend.supports_video_ipc() {
            if video_ipc.is_some() {
                gl_warn!(
                    "GREENLIGHT_KODO_VIDEO_IPC_DISABLED: dmabuf_importer unavailable -> using SHM CarPlay"
                );
                video_ipc = None;
            }
            camera_ipc = None;
        }

        let vhal_cfg = VehicleHalConfig::from_env_and_args(&cli_args);
        let amp_profile = vhal_cfg.amp_profile;
        let mut subsys = DaemonSubsystems::new(
            AsyncAlsaAudioHardware::spawn(ALSA_CARD_INDEX, amp_profile),
            AtomicBacklightSink::new(Arc::clone(&shared.desired_brightness))
                .with_dark_override(Arc::clone(&shared.postdrive_darkened)),
            button_router_config_from_env(),
            try_load_oem_icons(),
        )
        .with_persistence(Arc::clone(&shared.persist_rt));

        let mut prewake = PreWakeCoordinator::new(
            prewake_cfg,
            Arc::clone(&shared.prewake_bridge),
            LinuxPreWakeServiceHooks::new(),
        );
        // Mazda Gen-1 CMU drives an external TAU/Bose amplifier that owns speaker volume:
        // keep TLV320AIC310x `'PCM'` at unity 127/127 (0.00 dB) across stealth-mute & focus shifts!
        subsys.audio.set_unity_line_out(true);
        // Arm stealth backlight (0) & audio mute BEFORE `subsys.init(0)` & hydration (zero pops!).
        prewake.arm_boot_stealth_before_init(init_rev, prewake_init_acc_on, 0, &mut subsys);
        subsys.init(0);
        let initial_settings = shared.persist_rt.settings_snapshot();
        subsys.hydrate_from_settings(&initial_settings, 0, &mut engine, 0.0);

        let continuity_ipc = ContinuityIpcBridge::bind_default();
        let pairing = PairingController::new(LinuxBluezBackend::spawn(
            Arc::clone(&shared.dual_rev),
            Arc::clone(&shared.persist_rt),
        ));
        let mut map_rt = MapRuntime::spawn_native();
        map_rt.set_reverse_engaged(init_rev);
        let mut audio_player = UsbAudioPlayer::new();

        if prewake.is_enabled() {
            let init_out = prewake.initialize(
                init_rev,
                prewake_init_acc_on,
                0,
                &mut subsys,
                &mut engine,
                0.0,
            );
            apply_prewake_outcome(
                init_out,
                &shared.vip_tx_queue,
                &shared.persist_rt,
                &mut audio_player,
            );
            shared.display_sleeping.store(
                subsys.is_display_sleeping_or_fading()
                    || shared.postdrive_darkened.load(Ordering::Acquire),
                Ordering::Release,
            );
        } else if init_rev {
            subsys.on_reverse_changed(true, 0, &mut engine, 0.0);
        }
        shared.hw_status.lock().unwrap().brightness = subsys.backlight_state().hardware_level;

        // Isolated OEM Vehicle HAL coordinator & non-blocking Unix IPC server (#31 Track 3 + #54).
        let mut vehicle_hal =
            VehicleHalCoordinator::new(vhal_cfg.clone(), Some(Arc::clone(&shared.persist_rt)));
        vehicle_hal.attach_system_lifecycle(
            Arc::clone(&shared.lifecycle),
            Some(shared.lifecycle_tx.clone()),
        );
        if init_rev {
            vehicle_hal.set_reverse_active(true);
        }
        let initial_vhal_hydrated = vehicle_hal.hydrate_from_settings(&initial_settings);
        engine.handle_input(
            KodoInput::VehicleCapabilitiesUpdated(vehicle_hal.kodo_vehicle_state()),
            0.0,
        );
        let init_kodo_lifecycle = SystemLifecycleUiState::fail_closed();
        engine.set_system_lifecycle(init_kodo_lifecycle);
        let initial_vhal_rev = vehicle_hal.state_revision();
        let is_persistent = shared.persist_rt.storage_mode().is_persistent()
            || shared.persist_rt.is_boot1_active()
            || shared.persist_rt.is_live_usb_active();
        let restrict_vhal_dir =
            vhal_cfg.ipc_socket_path.parent() == Some(Path::new("/run/greenlight"));
        let vehicle_hal_ipc =
            match VehicleHalIpcServer::bind(&vhal_cfg.ipc_socket_path, restrict_vhal_dir) {
                Ok(srv) => {
                    gl_log!("GREENLIGHT_VEHICLE_HAL_IPC_READY: {}", srv.path().display());
                    Some(srv)
                }
                Err(e) => {
                    gl_warn!("GREENLIGHT_VEHICLE_HAL_IPC_WARN: {e}");
                    None
                }
            };

        gl_log!(
            "GREENLIGHT_KODO_LOOP_START: home_mode={:?} amp={:?} backend={}",
            subsys.buttons.config().home_mapping,
            amp_profile,
            if backend.is_kodo_gles() {
                "kodo_gles2"
            } else {
                "cpu_drm"
            }
        );

        let now = Instant::now();
        Self {
            backend,
            engine,
            health_gate,
            video_ipc,
            camera_ipc,
            proj_reader,
            cam_reader,
            uart5_rds_rx,
            proj_buf: vec![0u32; SCREEN_W * SCREEN_H],
            cam_buf: vec![0u32; SCREEN_W * SCREEN_H],
            shared,
            subsys,
            prewake,
            continuity_ipc,
            pairing,
            map_rt,
            audio_player,
            vehicle_hal,
            vehicle_hal_ipc,
            hid_sock,
            ui_rec: FlightEmitter::new("daemon"),
            waterfall,
            boot_t,
            vhal_late_hydrated: is_persistent && initial_vhal_hydrated,
            vhal_late_eq_hydrated: is_persistent,
            last_kodo_lifecycle: init_kodo_lifecycle,
            last_rev_hw: init_rev,
            last_frame: now,
            fps_tracker: UiFpsLogTracker::new(mono_now_ms()),
            ui_multitouch: MultiTouchRouter::new(),
            last_overlay_flip: now,
            counters: LoopCounters {
                last_vhal_rev: initial_vhal_rev,
                last_usb_duck_db: u8::MAX,
                last_status_sec: u32::MAX,
                last_ui_brightness: u16::MAX,
                ..LoopCounters::default()
            },
            pending_events: Vec::with_capacity(64),
            drained_actions: Vec::with_capacity(64),
            continuity_events: Vec::with_capacity(16),
        }
    }

    fn eff_display_sleeping(&self) -> bool {
        self.subsys.is_display_sleeping_or_fading()
            || self.prewake.is_stealth_dark()
            || self.shared.postdrive_darkened.load(Ordering::Acquire)
    }

    fn sync_carplay_hid(&self, now_live: bool) {
        sync_carplay_hid_live(
            now_live,
            &self.shared.dual_rev,
            &self.shared.in_live_carplay_flag,
            &self.shared.carplay_hid,
            self.hid_sock.as_ref(),
            &self.ui_rec,
        );
    }

    fn publish_tau_audio_demand(&self) {
        let tau_demand = if self.prewake.is_audio_muted() {
            CarPlayAudioDemand::default()
        } else {
            CarPlayAudioDemand {
                connected: self.subsys.modes.carplay_connected(),
                call_active: self.subsys.audio.has_focus(HalAudioStream::Telephony),
                speech_active: self.subsys.audio.has_focus(HalAudioStream::Voice),
                nav_active: self.subsys.audio.has_focus(HalAudioStream::Navigation),
                hud_hold_active: self.engine.frame().vol_phase != VolHudPhase::Hidden,
            }
        };
        self.shared
            .carplay_audio_demand
            .store(tau_demand.encode_u8(), Ordering::Release);
    }

    /// Single authoritative FMVSS 111 Reverse transition handler shared by BOTH hardware GPIO/VIP
    /// edges and `UiEvent::SetReverseOverride` (eliminates Reverse state desync permanently).
    fn handle_reverse_transition(
        &mut self,
        rev_hw: bool,
        source: ReverseSource,
        now_ms: u64,
        now_s: f64,
    ) {
        self.last_rev_hw = rev_hw;
        if rev_hw {
            self.shared.postdrive_darkened.store(false, Ordering::Release);
        }
        self.vehicle_hal.set_reverse_active(rev_hw);
        self.map_rt.set_reverse_engaged(rev_hw);
        if self.prewake.is_enabled() {
            let pw_rev = self.prewake.on_reverse_changed(
                now_ms,
                rev_hw,
                source,
                &mut self.subsys,
                &mut self.engine,
                now_s,
            );
            apply_prewake_outcome(
                pw_rev,
                &self.shared.vip_tx_queue,
                &self.shared.persist_rt,
                &mut self.audio_player,
            );
        } else {
            self.subsys
                .on_reverse_changed(rev_hw, now_ms, &mut self.engine, now_s);
        }
        let eff_bl = self.subsys.backlight_state().hardware_level;
        self.counters.last_ui_brightness = eff_bl;
        self.shared.hw_status.lock().unwrap().brightness = eff_bl;
        self.shared
            .display_sleeping
            .store(self.eff_display_sleeping(), Ordering::Release);
        if rev_hw {
            self.sync_carplay_hid(false);
        }
        gl_log!(
            "REVERSE_STATE: engaged={rev_hw} source={source:?} screen={:?} bl={eff_bl}",
            self.engine.frame().screen
        );
    }

    /// Drain VIP SPI input queue directly into `pending_events`, followed by LVDS touch & UDP ctl.
    fn collect_pending_events(&mut self) {
        self.pending_events.clear();
        if let Ok(mut vip_q) = self.shared.vip_telem.input_queue.lock() {
            while let Some(inp) = vip_q.pop_front() {
                match inp {
                    InputEvent::Rotary { id, delta } => match id {
                        RotaryId::Commander => self
                            .pending_events
                            .push(UiEvent::Knob(delta.clamp(-127, 127) as i8)),
                        RotaryId::Volume => self
                            .pending_events
                            .push(UiEvent::Volume(delta.clamp(-127, 127) as i8)),
                    },
                    InputEvent::Button { key, pressed } => {
                        self.pending_events.push(UiEvent::Key { key, pressed });
                    }
                    InputEvent::Touch { slot, x, y, phase } => {
                        self.pending_events.push(UiEvent::Touch {
                            slot,
                            down: matches!(phase, TouchPhase::Down | TouchPhase::Move),
                            x,
                            y,
                        });
                    }
                }
            }
        }
        if let Ok(mut uq) = self.shared.ui_events.lock() {
            self.pending_events.extend(uq.drain(..));
        }
    }

    fn handle_ui_event(
        &mut self,
        ev: UiEvent,
        rev_hw: &mut bool,
        carplay_live: bool,
        now: Instant,
        now_ms: u64,
        now_s: f64,
    ) {
        let eff_rev = self.shared.dual_rev.is_effective_reverse();
        let on_carplay_screen = self.engine.frame().screen == Screen::CarPlay;
        let in_live_carplay = !eff_rev && on_carplay_screen && carplay_live;

        match ev {
            UiEvent::CanIllumination {
                night_mode,
                dimmer_level,
            } => {
                self.subsys.on_illumination_changed(
                    night_mode,
                    dimmer_level,
                    now_ms,
                    &mut self.engine,
                    now_s,
                );
            }
            UiEvent::SetNightOverride(mode) => {
                self.subsys
                    .set_night_override_pref(mode, now_ms, &mut self.engine, now_s);
            }
            UiEvent::SetAutoScreenOff(timeout) => {
                self.subsys
                    .set_auto_screen_off_pref(timeout, now_ms, &mut self.engine);
            }
            UiEvent::SetWakeForNav(on) => {
                self.subsys
                    .set_wake_for_nav_pref(on, now_ms, &mut self.engine);
            }
            UiEvent::SetCommanderMapping { home, favorites } => {
                self.subsys
                    .set_commander_mapping_pref(home, favorites, &mut self.engine);
            }
            UiEvent::SetTimezone(tz) => {
                self.subsys.set_timezone_pref(&tz);
                self.engine.set_setting_cycle_silent(
                    CAT_DISPLAY,
                    DISPLAY_ROW_TIMEZONE,
                    TimezoneChoice::from_iana(self.subsys.timezone()) as usize,
                );
                self.counters.last_status_sec = u32::MAX;
                gl_log!("GREENLIGHT_TIMEZONE: {}", self.subsys.timezone());
            }
            UiEvent::SaveFmPreset {
                slot,
                freq_khz,
                label,
            } => {
                if self
                    .subsys
                    .save_tuner_preset(slot, TunerBand::Fm, freq_khz, label)
                {
                    gl_log!("GREENLIGHT_FM_PRESET_SAVED: slot={slot} freq_khz={freq_khz}");
                }
            }
            UiEvent::RemoveFmPreset { slot } => {
                self.subsys.remove_tuner_preset(slot);
                gl_log!("GREENLIGHT_FM_PRESET_REMOVED: slot={slot}");
            }
            UiEvent::SyncPersistVaults => self.subsys.sync_vaults_now(),
            UiEvent::PairCarPlay {
                controller_id,
                ltpk_hex,
                device_name,
            } => {
                let epoch_s = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map(|d| d.as_secs())
                    .unwrap_or(0);
                match self
                    .subsys
                    .record_carplay_pairing(greenlight_persist::PairedController {
                        controller_id: controller_id.clone(),
                        ltpk_hex,
                        device_name,
                        bt_mac: None,
                        is_admin: true,
                        paired_epoch_s: epoch_s,
                        last_seen_epoch_s: epoch_s,
                    }) {
                    Ok(()) => gl_log!("GREENLIGHT_PAIR_CARPLAY_OK: id={controller_id}"),
                    Err(e) => gl_warn!("GREENLIGHT_PAIR_CARPLAY_ERR: {e}"),
                }
            }
            UiEvent::UnpairCarPlay { controller_id } => match controller_id {
                Some(id) => {
                    let removed = self.subsys.remove_carplay_pairing(&id);
                    gl_log!("GREENLIGHT_UNPAIR_CARPLAY: id={id} removed={removed}");
                }
                None => {
                    self.subsys.clear_all_carplay_pairings();
                    gl_log!("GREENLIGHT_UNPAIR_CARPLAY: cleared_all=true");
                }
            },
            UiEvent::BluetoothBondCount(remaining) => {
                self.subsys.on_bluetooth_bond_change(remaining);
                gl_log!("GREENLIGHT_BT_BONDS: remaining={remaining}");
            }
            UiEvent::SetBtPairing(active) => {
                if active {
                    start_bt_pairing_handoff(
                        &mut self.pairing,
                        &mut self.subsys,
                        &mut self.backend,
                        self.video_ipc.as_ref(),
                        &mut self.counters,
                        &mut self.engine,
                        true,
                        now_ms,
                        now_s,
                    );
                } else {
                    self.pairing.cancel_pairing(false, &mut self.engine);
                }
            }
            UiEvent::SimulateSspConfirm {
                passkey,
                device_name,
            } => {
                self.pairing.inject_ssp_request(
                    "00:00:00:00:00:00".to_string(),
                    device_name,
                    passkey,
                    now_ms,
                    &mut self.engine,
                    now_s,
                );
            }
            UiEvent::SetCarPlayFault(reason) => {
                self.pairing.set_fault(reason, &mut self.engine, now_s);
            }
            UiEvent::ClearPairings => {
                self.pairing.clear_all_pairings(&mut self.engine, now_s);
                self.subsys.clear_all_carplay_pairings();
                self.subsys.on_bluetooth_bond_change(0);
                self.subsys
                    .on_disconnect_carplay_session(None, true, now_ms, &mut self.engine, now_s);
                teardown_local_carplay_video(
                    &mut self.backend,
                    self.video_ipc.as_ref(),
                    &mut self.counters,
                    &mut self.engine,
                    now_s,
                );
            }
            UiEvent::MapZoom(z) => {
                self.engine.handle_input(KodoInput::MapSetZoom(z), now_s);
            }
            UiEvent::MapOrientationNorthUp(north_up) => {
                self.engine.handle_input(
                    KodoInput::MapSetOrientation(if north_up {
                        MapOrientation::NorthUp
                    } else {
                        MapOrientation::HeadingUp
                    }),
                    now_s,
                );
            }
            UiEvent::MapRecenter => {
                self.engine.handle_input(KodoInput::MapRecenter, now_s);
            }
            UiEvent::MapGps {
                lat_deg,
                lon_deg,
                heading_deg,
                speed_mps,
            } => {
                if let Some(coord) = greenlight_maps::GeoCoord::new(lat_deg, lon_deg)
                    && let Ok(fix) =
                        greenlight_maps::GpsFix::new(coord, speed_mps, heading_deg, 5.0, now_ms)
                    && let Some(upd) = self.map_rt.on_gps_fix(fix, &mut self.engine, now_s)
                {
                    self.subsys.on_native_nav_guidance(&upd, now_ms);
                }
            }
            UiEvent::MapGpsClear => {
                self.map_rt.on_gps_lost(&mut self.engine, now_s);
            }
            UiEvent::MapLoadPack(path_str) => {
                self.map_rt
                    .request_load_pack_path(std::path::PathBuf::from(path_str));
            }
            UiEvent::MapDemo(cmd) => match cmd.as_str() {
                "madison" => self.map_rt.request_bench_madison_fixture(),
                "route" => match self
                    .map_rt
                    .start_bench_madison_sample_route(&mut self.engine, now_s)
                {
                    Ok(upd) => self.subsys.on_native_nav_guidance(&upd, now_ms),
                    Err(e) => gl_warn!("GREENLIGHT_MAPS_DEMO_ROUTE_ERR: {e}"),
                },
                "clear" | "off" => {
                    let hud_clear = self.map_rt.clear_pack_and_route(&mut self.engine, now_s);
                    self.subsys.on_native_nav_cancelled(hud_clear);
                }
                "rescan" => self.map_rt.request_rescan(),
                _ => {}
            },
            UiEvent::SetBrightness(val) => {
                if let Ok(eff) = self.subsys.set_manual_brightness(val, now_ms) {
                    if eff != self.counters.last_ui_brightness {
                        self.counters.last_ui_brightness = eff;
                        self.shared.hw_status.lock().unwrap().brightness = eff;
                    }
                    gl_log!("GREENLIGHT_BRIGHTNESS: {eff}");
                }
            }
            UiEvent::SetReverseOverride(on) => {
                let next_rev = self.shared.dual_rev.set_override(on);
                if next_rev != *rev_hw {
                    *rev_hw = next_rev;
                    self.handle_reverse_transition(
                        next_rev,
                        ReverseSource::Simulated,
                        now_ms,
                        now_s,
                    );
                }
                self.sync_carplay_hid(
                    self.engine.frame().screen == Screen::CarPlay
                        && carplay_live
                        && !self.eff_display_sleeping(),
                );
            }
            UiEvent::SetRadioMode(on) => {
                if on && self.audio_player.is_playing() {
                    self.audio_player.stop();
                }
                apply_radio_mode_to_kodo(&mut self.engine, on, now_s);
                self.subsys.sync_local_screen_owner(
                    self.engine.frame().screen,
                    now_ms,
                    &mut self.engine,
                    now_s,
                );
                self.sync_carplay_hid(false);
            }
            UiEvent::SetView(v) => {
                apply_daemon_view_to_kodo(&mut self.engine, v, now_s);
                self.subsys.sync_local_screen_owner(
                    self.engine.frame().screen,
                    now_ms,
                    &mut self.engine,
                    now_s,
                );
                let now_cp = !self.shared.dual_rev.is_effective_reverse()
                    && self.engine.frame().screen == Screen::CarPlay
                    && carplay_live;
                self.sync_carplay_hid(now_cp && !self.eff_display_sleeping());
                if now_cp {
                    if self.audio_player.is_playing() {
                        self.audio_player.yield_to_projection();
                    }
                    input::send_carplay_hid(self.hid_sock.as_ref(), "M keyframe");
                }
            }
            UiEvent::Volume(delta) => {
                if self.prewake.is_stealth_dark() {
                    return;
                }
                self.subsys
                    .on_volume_delta(delta, now_ms, &mut self.engine, now_s);
            }
            UiEvent::Knob(delta) => {
                if self.prewake.is_stealth_dark() {
                    return;
                }
                if !*rev_hw
                    && self.subsys.on_wake_trigger(WakeTrigger::Commander, now_ms)
                        == InputWakeDisposition::ConsumedForWake
                {
                    self.shared
                        .display_sleeping
                        .store(self.eff_display_sleeping(), Ordering::Release);
                    return;
                }
                if in_live_carplay {
                    if let Ok(st) = self.shared.carplay_hid.lock()
                        && let Some((report, count)) = st.handle_rotary(delta as i32)
                    {
                        for _ in 0..count {
                            emit_carplay_hid_report(self.hid_sock.as_ref(), &self.ui_rec, report);
                        }
                    }
                } else {
                    self.engine
                        .handle_input(KodoInput::CommanderRotate(delta), now_s);
                }
            }
            UiEvent::Key { key, pressed } => {
                if self.prewake.is_stealth_dark() {
                    return;
                }
                if in_live_carplay
                    && !self.eff_display_sleeping()
                    && CarPlayHidState::is_carplay_key(key)
                {
                    let _ = self.subsys.on_wake_trigger(WakeTrigger::Commander, now_ms);
                    if let Ok(mut st) = self.shared.carplay_hid.lock()
                        && let CarPlayKeyResult::Send(report) = st.handle_key(key, pressed, now)
                    {
                        emit_carplay_hid_report(self.hid_sock.as_ref(), &self.ui_rec, report);
                    }
                } else {
                    let _ = self
                        .subsys
                        .handle_button(key, pressed, now_ms, &mut self.engine, now_s);
                }
            }
            UiEvent::Touch { slot, down, x, y } => {
                if self.prewake.is_stealth_dark() {
                    self.counters.native_touch_down = false;
                    self.ui_multitouch.reset();
                    return;
                }
                if self.subsys.on_touch_wake(down, now_ms) == InputWakeDisposition::ConsumedForWake
                {
                    self.shared
                        .display_sleeping
                        .store(self.eff_display_sleeping(), Ordering::Release);
                    self.counters.native_touch_down = false;
                    self.ui_multitouch.reset();
                    return;
                }
                if in_live_carplay {
                    self.counters.native_touch_down = false;
                    let mt_out = self.ui_multitouch.process_single_slot(
                        slot,
                        down,
                        x,
                        y,
                        now_ms.saturating_mul(1_000),
                        true,
                        false,
                    );
                    if let Some(ref pre) = mt_out.pre_up_hid {
                        input::send_carplay_hid(self.hid_sock.as_ref(), pre);
                    }
                    if let Some(ref pkt) = mt_out.primary_hid {
                        input::send_carplay_hid(self.hid_sock.as_ref(), pkt);
                    }
                } else {
                    self.ui_multitouch.reset();
                    if slot == 0 {
                        let kind = match (down, self.counters.native_touch_down) {
                            (true, false) => Some(TouchEventKind::Down),
                            (true, true) => Some(TouchEventKind::Move),
                            (false, true) => Some(TouchEventKind::Up),
                            (false, false) => None,
                        };
                        self.counters.native_touch_down = down;
                        if let Some(kind) = kind {
                            self.engine.handle_input(
                                KodoInput::Touch {
                                    kind,
                                    x: x as f32,
                                    y: y as f32,
                                },
                                now_s,
                            );
                        }
                    }
                }
            }
            UiEvent::PowerAccChanged(on) => {
                if !self.prewake.is_enabled() {
                    if on {
                        self.engine
                            .handle_input(KodoInput::WakeSleep { awake: true }, now_s);
                        if let Ok(st) = self.subsys.backlight.cancel_acc_off_exhale(now_ms) {
                            self.counters.last_ui_brightness = st.hardware_level;
                            self.shared.hw_status.lock().unwrap().brightness = st.hardware_level;
                        }
                        gl_log!("ACC_OFF_EXHALE: cancelled (ACC ON)");
                    } else {
                        self.engine
                            .handle_input(KodoInput::WakeSleep { awake: false }, now_s);
                        if !eff_rev {
                            let _ = self
                                .subsys
                                .backlight
                                .start_acc_off_exhale(DEFAULT_ACC_OFF_EXHALE_MS, now_ms);
                            gl_log!(
                                "ACC_OFF_EXHALE: started (kodo=220ms lvds={}ms rev=false)",
                                DEFAULT_ACC_OFF_EXHALE_MS
                            );
                        } else {
                            gl_log!("ACC_OFF_EXHALE: deferred (FMVSS 111 Reverse active)");
                        }
                    }
                }
            }
            UiEvent::PowerShutdownRequested => {
                if !self.prewake.is_enabled() {
                    if self.engine.frame().awake {
                        self.engine
                            .handle_input(KodoInput::WakeSleep { awake: false }, now_s);
                    }
                    if !eff_rev && !self.subsys.backlight.is_acc_off_exhaling() {
                        let _ = self
                            .subsys
                            .backlight
                            .start_acc_off_exhale(DEFAULT_ACC_OFF_EXHALE_MS, now_ms);
                        gl_log!(
                            "ACC_OFF_EXHALE: started on Safe_Shutdown (kodo=220ms lvds={}ms)",
                            DEFAULT_ACC_OFF_EXHALE_MS
                        );
                    }
                }
            }
            UiEvent::PreWakeBench(cmd) => {
                if self.prewake.is_enabled() && self.prewake.config().allow_bench_control {
                    let hal_ev = match cmd {
                        PreWakeBenchCommand::DoorUnlockWake => {
                            CarEvent::Power(PowerEvent::DoorUnlockWake)
                        }
                        PreWakeBenchCommand::BatteryVoltageMv(voltage_mv) => {
                            CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv })
                        }
                        PreWakeBenchCommand::AccChanged(on) => {
                            CarEvent::Power(PowerEvent::AccChanged { on })
                        }
                        PreWakeBenchCommand::IgnitionChanged(state) => {
                            CarEvent::Power(PowerEvent::IgnitionChanged { state })
                        }
                        PreWakeBenchCommand::ThermalShutdown => {
                            CarEvent::Power(PowerEvent::ShutdownRequested {
                                reason: ShutdownReason::Thermal,
                                deadline_ms: 500,
                            })
                        }
                    };
                    let pw_out = self.prewake.on_hal_event(
                        now_ms,
                        hal_ev,
                        &mut self.subsys,
                        &mut self.engine,
                        now_s,
                    );
                    apply_prewake_outcome(
                        pw_out,
                        &self.shared.vip_tx_queue,
                        &self.shared.persist_rt,
                        &mut self.audio_player,
                    );
                }
            }
        }
    }

    fn flush_actions_and_outputs(
        &mut self,
        rev_hw: bool,
        now_ms: u64,
        now_s: f64,
    ) {
        let ts_ms = self.boot_t.elapsed().as_millis() as u64;
        self.drained_actions.clear();
        self.drained_actions.extend(self.engine.drain_actions());
        for action in self.drained_actions.drain(..) {
            self.subsys
                .on_kodo_action(action, now_ms, &mut self.engine, now_s);
            let mut oem_hal_rejected = false;
            match action {
                KodoAction::UsbSetPlaying(play) => {
                    if play && !self.prewake.is_audio_muted() {
                        self.audio_player.play_index(self.engine.frame().usb_idx);
                    } else if self.audio_player.is_playing() {
                        self.audio_player.pause();
                        gl_log!("GREENLIGHT_AUDIO_PAUSE");
                    }
                }
                KodoAction::UsbSelectTrack(idx) if self.audio_player.is_playing() => {
                    self.audio_player.play_index(idx);
                }
                KodoAction::StartBtPairing => {
                    start_bt_pairing_handoff(
                        &mut self.pairing,
                        &mut self.subsys,
                        &mut self.backend,
                        self.video_ipc.as_ref(),
                        &mut self.counters,
                        &mut self.engine,
                        false,
                        now_ms,
                        now_s,
                    );
                }
                KodoAction::CancelBtPairing { expired } => {
                    self.pairing.cancel_pairing(expired, &mut self.engine);
                }
                KodoAction::ConnectPairedDevice(idx) => {
                    if let Some(prev) = self.pairing.connect_device(idx, &mut self.engine) {
                        self.subsys.on_disconnect_carplay_session_with_opts(
                            prev.bt_mac,
                            false,
                            prev.was_active,
                            now_ms,
                            &mut self.engine,
                            now_s,
                        );
                        if prev.was_active {
                            teardown_local_carplay_video(
                                &mut self.backend,
                                self.video_ipc.as_ref(),
                                &mut self.counters,
                                &mut self.engine,
                                now_s,
                            );
                        }
                    }
                }
                KodoAction::DisconnectPairedDevice { index, name } => {
                    if let Some(outcome) =
                        self.pairing
                            .disconnect_device(index, name.as_str(), &mut self.engine)
                    {
                        self.subsys.on_disconnect_carplay_session_with_opts(
                            outcome.bt_mac,
                            false,
                            outcome.was_active,
                            now_ms,
                            &mut self.engine,
                            now_s,
                        );
                        if outcome.was_active {
                            teardown_local_carplay_video(
                                &mut self.backend,
                                self.video_ipc.as_ref(),
                                &mut self.counters,
                                &mut self.engine,
                                now_s,
                            );
                        }
                    }
                }
                KodoAction::CancelBtConnect => {
                    self.pairing.cancel_connect(&mut self.engine);
                }
                KodoAction::ForgetPairedDevice { index, name } => {
                    if let Some(outcome) = self.pairing.forget_device(
                        index,
                        name.as_str(),
                        &mut self.engine,
                        now_s,
                    ) {
                        self.subsys.on_disconnect_carplay_session(
                            outcome.bt_mac,
                            outcome.was_active_or_last,
                            now_ms,
                            &mut self.engine,
                            now_s,
                        );
                        if outcome.was_active_or_last {
                            teardown_local_carplay_video(
                                &mut self.backend,
                                self.video_ipc.as_ref(),
                                &mut self.counters,
                                &mut self.engine,
                                now_s,
                            );
                        }
                    }
                }
                KodoAction::RespondSspConfirm { accepted } => {
                    self.pairing
                        .respond_ssp(accepted, now_ms, &mut self.engine);
                }
                KodoAction::RetryCarPlay => {
                    self.pairing.retry_carplay(&mut self.engine, now_s);
                }
                KodoAction::RequestRebootToStock => {
                    if rev_hw || self.shared.dual_rev.is_effective_reverse() {
                        gl_warn!("GREENLIGHT_REBOOT_STOCK_BLOCKED: FMVSS 111 Reverse active");
                        self.engine
                            .set_status_notice(Some("Cannot Reboot While in Reverse"));
                    } else {
                        let direct_ibc = self
                            .shared
                            .lifecycle
                            .lock()
                            .map(|lc| lc.install_mode() == InstallMode::DirectIbc)
                            .unwrap_or(false);
                        if direct_ibc {
                            let resp = self
                                .vehicle_hal
                                .handle_request(VehicleHalRequest::RebootToStock);
                            if let Some(ref snap) = resp.system_lifecycle {
                                let ui = lifecycle_snapshot_to_kodo_ui(snap);
                                self.last_kodo_lifecycle = ui;
                                self.engine
                                    .handle_input(KodoInput::SystemLifecycleUpdated(ui), now_s);
                            }
                            if !resp.status.is_ok() {
                                gl_warn!(
                                    "GREENLIGHT_REBOOT_STOCK_BLOCKED: status={} detail={}",
                                    resp.status.as_code(),
                                    resp.detail
                                );
                                self.engine.set_status_notice(Some(&resp.detail));
                            }
                        } else {
                            self.pairing.request_reboot_to_stock();
                        }
                    }
                }
                KodoAction::RequestUninstall => {
                    let resp = self
                        .vehicle_hal
                        .handle_request(VehicleHalRequest::UninstallGreenlight);
                    if let Some(ref snap) = resp.system_lifecycle {
                        let ui = lifecycle_snapshot_to_kodo_ui(snap);
                        self.last_kodo_lifecycle = ui;
                        self.engine
                            .handle_input(KodoInput::SystemLifecycleUpdated(ui), now_s);
                    }
                    if !resp.status.is_ok() {
                        gl_warn!(
                            "GREENLIGHT_UNINSTALL_BLOCKED: status={} detail={}",
                            resp.status.as_code(),
                            resp.detail
                        );
                    }
                }
                KodoAction::RequestUsbUpdate => {
                    let resp = self
                        .vehicle_hal
                        .handle_request(VehicleHalRequest::UsbUpdate);
                    if let Some(ref snap) = resp.system_lifecycle {
                        let ui = lifecycle_snapshot_to_kodo_ui(snap);
                        self.last_kodo_lifecycle = ui;
                        self.engine
                            .handle_input(KodoInput::SystemLifecycleUpdated(ui), now_s);
                    }
                    if !resp.status.is_ok() {
                        gl_warn!(
                            "GREENLIGHT_USB_UPDATE_BLOCKED: status={} detail={}",
                            resp.status.as_code(),
                            resp.detail
                        );
                    }
                }
                KodoAction::DismissFirstBootNotice => {
                    let resp = self
                        .vehicle_hal
                        .handle_request(VehicleHalRequest::DismissFirstBootNotice);
                    if let Some(ref snap) = resp.system_lifecycle {
                        let ui = lifecycle_snapshot_to_kodo_ui(snap);
                        self.last_kodo_lifecycle = ui;
                        self.engine
                            .handle_input(KodoInput::SystemLifecycleUpdated(ui), now_s);
                    }
                }
                KodoAction::DismissLifecycleFailure => {
                    let resp = self
                        .vehicle_hal
                        .handle_request(VehicleHalRequest::DismissTransitionBlocked);
                    if let Some(ref snap) = resp.system_lifecycle {
                        let ui = lifecycle_snapshot_to_kodo_ui(snap);
                        self.last_kodo_lifecycle = ui;
                        self.engine
                            .handle_input(KodoInput::SystemLifecycleUpdated(ui), now_s);
                    }
                }
                KodoAction::RequestClearPairings => {
                    self.pairing.clear_all_pairings(&mut self.engine, now_s);
                    self.subsys.clear_all_carplay_pairings();
                    self.subsys.on_bluetooth_bond_change(0);
                    self.subsys.on_disconnect_carplay_session(
                        None,
                        true,
                        now_ms,
                        &mut self.engine,
                        now_s,
                    );
                    teardown_local_carplay_video(
                        &mut self.backend,
                        self.video_ipc.as_ref(),
                        &mut self.counters,
                        &mut self.engine,
                        now_s,
                    );
                }
                KodoAction::SetAudioEq { .. }
                | KodoAction::SetVehicleSetting { .. }
                | KodoAction::SetHudBrightness { .. } => {
                    if let Some(resp) = self.vehicle_hal.apply_kodo_action(action) {
                        if resp.status.is_ok() {
                            self.counters.last_vhal_rev = self.vehicle_hal.state_revision();
                        } else {
                            oem_hal_rejected = true;
                            gl_warn!(
                                "GREENLIGHT_KODO_VHAL_REJECT: status={} detail={}",
                                resp.status.as_code(),
                                resp.detail
                            );
                            self.engine.handle_input(
                                KodoInput::VehicleCapabilitiesUpdated(
                                    self.vehicle_hal.kodo_vehicle_state(),
                                ),
                                now_s,
                            );
                            self.counters.last_vhal_rev = self.vehicle_hal.state_revision();
                        }
                    }
                }
                KodoAction::SettingChanged {
                    cat_idx: CAT_DISPLAY,
                    row_idx: DISPLAY_ROW_TIMEZONE,
                    ..
                } => self.counters.last_status_sec = u32::MAX,
                _ => {}
            }
            if !oem_hal_rejected {
                for cmd in kodo_action_to_hal_commands(action) {
                    if matches!(cmd, CarCommand::Display(DisplayCommand::SetBrightness { .. })) {
                        emit_hal_command(ts_ms, self.subsys.current_hal_brightness_cmd());
                    } else {
                        emit_hal_command(ts_ms, cmd);
                    }
                }
            }
        }

        while let Some(dir) = self.subsys.pop_directive() {
            match dir {
                DaemonDirective::CarPlayHidHome { pressed } => {
                    if let Ok(mut st) = self.shared.carplay_hid.lock()
                        && let Some(report) = st.set_home(pressed)
                    {
                        emit_carplay_hid_report(self.hid_sock.as_ref(), &self.ui_rec, report);
                    }
                }
                DaemonDirective::CarPlayHidBack { pressed } => {
                    if let Ok(mut st) = self.shared.carplay_hid.lock()
                        && let Some(report) = st.set_back(pressed)
                    {
                        emit_carplay_hid_report(self.hid_sock.as_ref(), &self.ui_rec, report);
                    }
                }
                DaemonDirective::SendLegacyKeyframe => {
                    input::send_carplay_hid(self.hid_sock.as_ref(), "M keyframe");
                }
                DaemonDirective::StopNativeUsbAudio => self.audio_player.yield_to_projection(),
                DaemonDirective::PauseNativeUsbAudio => self.audio_player.on_transient_focus_lost(),
                DaemonDirective::ResumeNativeUsbAudio => {
                    self.audio_player.on_transient_focus_regained();
                }
                DaemonDirective::ForwardToKodo(hk) => {
                    self.engine.handle_input(KodoInput::KeyPress(hk), now_s);
                }
                DaemonDirective::ForwardKeyReleaseToKodo(hk) => {
                    self.engine.handle_input(KodoInput::KeyRelease(hk), now_s);
                }
                DaemonDirective::CarPlaySessionUpdated {
                    connected,
                    device_name,
                } => {
                    self.pairing.on_carplay_session_state(
                        connected,
                        device_name.as_deref(),
                        now_ms,
                        &mut self.engine,
                        now_s,
                    );
                }
            }
        }

        while let Some(cmd) = self.subsys.pop_continuity_cmd() {
            if self.continuity_ipc.send_command(ts_ms, cmd) {
                self.subsys
                    .on_continuity_client_disconnected(now_ms, &mut self.engine, now_s);
            }
        }

        if !self.vhal_late_hydrated
            && (self.shared.persist_rt.storage_mode().is_persistent()
                || self.shared.persist_rt.is_boot1_active()
                || self.shared.persist_rt.is_live_usb_active())
            && (!self.vhal_late_eq_hydrated || !rev_hw)
        {
            self.vhal_late_hydrated = self
                .vehicle_hal
                .hydrate_from_settings(&self.shared.persist_rt.settings_snapshot());
            self.vhal_late_eq_hydrated = true;
        }
        let tbt_owner = self.subsys.modes.turn_by_turn_owner();
        self.vehicle_hal.sync_tbt_owner_from_modes(tbt_owner);
        let mut ipc_served = 0usize;
        if let Some(ref mut vhal_srv) = self.vehicle_hal_ipc {
            ipc_served = vhal_srv.poll_and_serve(4, |req| self.vehicle_hal.handle_request(req));
        }
        // Non-blocking 4 Hz (or immediate post-IPC) sync of Track 3 SystemLifecycleSnapshot ->
        // Track 4 KodoEngine::SystemLifecycleUpdated (strictly try_lock, zero 60 Hz stalls!).
        if (ipc_served > 0 || now_ms.saturating_sub(self.counters.last_lifecycle_sync_ms) >= 250)
            && let Ok(lc) = self.shared.lifecycle.try_lock()
        {
            self.counters.last_lifecycle_sync_ms = now_ms;
            let next_ui = lifecycle_snapshot_to_kodo_ui(&lc.snapshot(monotonic_now_ms()));
            if next_ui != self.last_kodo_lifecycle {
                self.last_kodo_lifecycle = next_ui;
                self.engine
                    .handle_input(KodoInput::SystemLifecycleUpdated(next_ui), now_s);
            }
        }
        let vhal_rev_now = self.vehicle_hal.state_revision();
        if vhal_rev_now != self.counters.last_vhal_rev {
            self.counters.last_vhal_rev = vhal_rev_now;
            self.engine.handle_input(
                KodoInput::VehicleCapabilitiesUpdated(self.vehicle_hal.kodo_vehicle_state()),
                now_s,
            );
        }

        let subsys_hud_source = subsys_hud_source_for_tbt_owner(tbt_owner);
        while let Some(cmd) = self.subsys.pop_hal_cmd() {
            if let CarCommand::Hud(ref hud_cmd) = cmd {
                let _ = self
                    .vehicle_hal
                    .apply_hud_command(subsys_hud_source, hud_cmd.clone());
            }
            emit_hal_command(ts_ms, cmd);
        }
        for cmd in self.audio_player.drain_hal_commands() {
            emit_hal_command(ts_ms, cmd);
        }

        if let Ok(mut txq) = self.shared.vip_tx_queue.lock() {
            while let Some(msg) = self.subsys.pop_vip_tx() {
                if txq.len() < 32 {
                    txq.push_back(msg);
                }
            }
            while let Some(msg) = self.vehicle_hal.pop_vip_tx() {
                if txq.len() < 32 {
                    txq.push_back(msg);
                }
            }
        }
    }

    fn sync_1hz_telemetry(
        &mut self,
        elapsed: u32,
        now_s: f64,
        carplay_live: bool,
        cam_live: bool,
        audio_playing: bool,
        audio_progress: f32,
    ) {
        if elapsed == self.counters.last_status_sec {
            return;
        }
        self.counters.last_status_sec = elapsed;
        let unix_secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        let mut clk = format_local_clock_and_date(unix_secs, self.subsys.timezone_choice());
        if clk.valid
            && let Some((h, m)) = local_hm_for_timezone(unix_secs, self.subsys.timezone())
        {
            clk.hour_24 = h;
            clk.minute = m;
        }
        self.engine.handle_input(
            KodoInput::ClockSync {
                hour_24: clk.hour_24,
                minute: clk.minute,
                date_label: clk.date_label,
                clock_valid: clk.valid,
                outside_temp_f: None,
            },
            now_s,
        );

        let vip_acks = self.shared.vip_telem.rx_acks.load(Ordering::Relaxed);
        let wdi_kicks = self.shared.vip_telem.wdi_kicks.load(Ordering::Relaxed);
        if !self.health_gate.is_published() {
            match self.health_gate.evaluate_and_publish(vip_acks, wdi_kicks) {
                Ok(true) => gl_log!(
                    "GREENLIGHT_DAEMON_HEALTHY: mode={} vip_acks={vip_acks} wdi_kicks={wdi_kicks}",
                    self.health_gate.mode()
                ),
                Ok(false) => {}
                Err(e) => gl_warn!("GREENLIGHT_DAEMON_HEALTHY_ERR: {e}"),
            }
        }

        if let Some((usb_state, usb_tracks)) =
            media::cached_usb_kodo_snapshot(&mut self.counters.last_usb_gen)
        {
            self.engine.set_usb_tracks(usb_state, &usb_tracks);
        }

        let (mfi_ok, vip_online) = {
            let mut g = self.shared.hw_status.lock().unwrap();
            let rx_valid = self.shared.vip_telem.rx_valid.load(Ordering::Relaxed);
            let frame = self.engine.frame();
            g.vip_uptime_s = elapsed;
            g.vip_acks = vip_acks;
            g.wdi_kicks = wdi_kicks;
            g.carplay_connected = carplay_live;
            g.camera_streaming = cam_live;
            g.playing_track_idx = frame.usb_idx;
            g.audio_playing = audio_playing;
            g.audio_progress = audio_progress;
            g.radio_mode = frame.audio_source == AudioSource::Fm;
            g.fm_freq_khz = (frame.tuned_freq * 1000.0).round() as u32;
            if !self.backend.is_kodo_gles() {
                g.fm_station = self
                    .engine
                    .live_rds()
                    .filter(|r| !r.ps.as_str().is_empty())
                    .map(|r| r.ps.as_str().to_string())
                    .unwrap_or_else(|| media::lookup_fm_station(g.fm_freq_khz).to_string());
            }
            g.clock_hour = clk.hour_24 as u32;
            g.clock_min = clk.minute as u32;
            (g.mfi_ok, rx_valid > 0)
        };

        let storage_str = self.shared.persist_rt.storage_display_label();
        let vip_str = if vip_online {
            "Online · 0x00e0"
        } else {
            "Offline"
        };
        let cp_status_str = if carplay_live {
            "Connected · 60 FPS"
        } else if self.pairing.fault_reason().is_some() {
            "Wi-Fi / MFi Fault"
        } else if mfi_ok {
            "Standby · MFi Ready"
        } else {
            "Standby"
        };
        self.engine.set_system_telemetry(
            storage_str,
            concat!("v", env!("CARGO_PKG_VERSION"), " · i.MX6Q"),
            vip_str,
            cp_status_str,
        );
    }

    fn run(&mut self) {
        loop {
            let now = Instant::now();
            let dt = now
                .duration_since(self.last_frame)
                .as_secs_f32()
                .clamp(0.001, 0.05);
            self.last_frame = now;
            let now_dur = self.boot_t.elapsed();
            let now_s = now_dur.as_secs_f64();
            let now_ms = now_dur.as_millis() as u64;
            let elapsed = now_s as u32;

            // 1. FMVSS 111 Hardware Reverse preemption (checked first on every tick!)
            let mut rev_hw = self.shared.dual_rev.is_effective_reverse();
            if rev_hw != self.last_rev_hw {
                self.handle_reverse_transition(rev_hw, ReverseSource::Gpio, now_ms, now_s);
            }

            // 2. Drain CODA960 DMABUF video IPC, CarPlay Continuity IPC, UART5 RDS & VIP Tuner RX
            if self.backend.drain_video_ipc(
                &mut self.video_ipc,
                self.subsys.modes.carplay_connected()
                    && !self.subsys.is_suppressing_stale_carplay_video(),
                self.engine.frame().day_w,
                &mut self.counters.last_carplay_edge_luma,
            ) {
                self.waterfall
                    .emit_stage(BootStage::VpuClientAttach, Some("dmabuf_registered"));
            }
            self.backend.drain_camera_ipc(
                &mut self.camera_ipc,
                &mut self.counters.last_cam_ipc_signal_state,
            );

            self.continuity_events.clear();
            let poll_res = self
                .continuity_ipc
                .poll_events(&mut self.continuity_events, 16);
            if poll_res.accepted {
                self.subsys.on_continuity_client_accepted();
            }
            for cev in self.continuity_events.drain(..) {
                match &cev {
                    ContinuityEvent::Hello { .. } => {
                        self.waterfall
                            .emit_stage(BootStage::MdnsAnnounced, Some("continuity_hello"));
                    }
                    ContinuityEvent::SessionState {
                        connected: true, ..
                    } => {
                        self.waterfall
                            .emit_stage(BootStage::RtspSetup, Some("session_connected"));
                    }
                    _ => {}
                }
                self.subsys
                    .on_continuity_event(cev, now_ms, &mut self.engine, now_s);
            }
            if poll_res.unix_disconnected {
                self.subsys
                    .on_continuity_client_disconnected(now_ms, &mut self.engine, now_s);
            }

            while let Ok(rds_chunk) = self.uart5_rds_rx.try_recv() {
                self.subsys.on_rs485_rds_bytes(&rds_chunk, &mut self.engine);
            }
            if let Ok(mut tq) = self.shared.vip_telem.tuner_queue.lock() {
                while let Some(tev) = tq.pop_front() {
                    apply_vip_tuner_event(&tev, &mut self.engine);
                }
            }

            // 2b. Bind pending CODA960 DMABUF & upload fallback SHM frame BEFORE CarPlay liveness
            //     so `Screen::CarPlay` NEVER presents a black/unpopulated texture on attach (#43, #44).
            //     Drive #8: Also allow DMABUF binding during Reverse `camera_warming_up` (~1.2 s) so
            //     CarPlay stays smoothly live & crisp until CVBS actually locks!
            //     Gate 5 Bug B: Never bind stale trailing frames while a forced DisconnectSession
            //     teardown is awaiting a genuinely new CarPlay SessionState(connected=true).
            let allow_cp_bind = (!rev_hw || self.engine.frame().camera_warming_up)
                && !self.subsys.is_suppressing_stale_carplay_video();
            let bound_dmabuf_idx = if allow_cp_bind {
                if let DisplayBackend::KodoGles(ref mut host) = self.backend {
                    host.bind_pending_dmabuf(self.video_ipc.as_ref())
                } else {
                    None
                }
            } else {
                None
            };
            let dmabuf_live = self.backend.dmabuf_stream_live();
            let proj_hdr = self.proj_reader.as_ref().map(|r| r.header());
            let shm_carplay_live = proj_hdr
                .map(|h| {
                    h.magic == projection_shm::PROJECTION_MAGIC && h.active == 1 && h.frame_seq > 0
                })
                .unwrap_or(false);
            let mut proj_frame_updated = false;
            if !shm_carplay_live {
                self.counters.shm_has_frame = false;
                self.counters.last_proj_seq = 0;
            } else if allow_cp_bind && !dmabuf_live {
                let seq = proj_hdr.map(|h| h.frame_seq).unwrap_or(0);
                if seq != self.counters.last_proj_seq
                    && let Some(r) = self.proj_reader.as_ref()
                    && let Some(copied_seq) = r.copy_frame_if_active(&mut self.proj_buf)
                {
                    self.counters.last_proj_seq = copied_seq;
                    self.counters.shm_has_frame = true;
                    proj_frame_updated = true;
                    self.counters.last_carplay_edge_luma =
                        sample_bgra_right_edge_luma(&self.proj_buf, SCREEN_W, SCREEN_H);
                    if let DisplayBackend::KodoGles(ref mut host) = self.backend {
                        host.upload_projection_bgra(&self.proj_buf);
                    }
                }
            }
            let cp_video_ready = dmabuf_live || self.counters.shm_has_frame;
            if cp_video_ready != self.counters.last_carplay_video_ready {
                self.counters.last_carplay_video_ready = cp_video_ready;
                self.engine
                    .handle_input(KodoInput::CarPlayVideoReady(cp_video_ready), now_s);
            }

            // 3. Projection (Wireless CarPlay), Backup Camera & USB Audio liveness
            if self.subsys.on_video_stream_live(
                dmabuf_live || self.counters.shm_has_frame,
                now_ms,
                &mut self.engine,
                now_s,
            ) {
                gl_log!("GREENLIGHT_UI_AUTO_FOCUS_CARPLAY! (dmabuf={dmabuf_live})");
            }
            let carplay_live = self.subsys.modes.carplay_connected();
            if carplay_live != self.counters.last_carplay_live {
                self.counters.last_carplay_live = carplay_live;
                if !carplay_live {
                    self.counters.last_carplay_edge_luma = None;
                    self.backend.reset_carplay_to_black();
                }
                gl_log!("CARPLAY_SESSION: live={carplay_live} dmabuf={dmabuf_live}");
            }
            if self.prewake.is_enabled() && carplay_live != self.counters.last_prewake_carplay_live
            {
                self.counters.last_prewake_carplay_live = carplay_live;
                let pw_cp = self.prewake.on_carplay_stream_ready(
                    now_ms,
                    carplay_live,
                    &mut self.subsys,
                    &mut self.engine,
                    now_s,
                );
                apply_prewake_outcome(
                    pw_cp,
                    &self.shared.vip_tx_queue,
                    &self.shared.persist_rt,
                    &mut self.audio_player,
                );
            }

            let cam_visible_pre = rev_hw || self.engine.frame().screen == Screen::Reverse;
            if cam_visible_pre
                && let DisplayBackend::KodoGles(ref mut host) = self.backend
            {
                let _ = host.bind_pending_camera_dmabuf(self.camera_ipc.as_ref());
                if host.camera_dmabuf_permanently_failed() && self.camera_ipc.is_some() {
                    gl_warn!(
                        "GREENLIGHT_KODO_CAM_DMABUF_FALLBACK_SHM: repeated EGL bind errors -> disabling camera.sock for SHM fallback"
                    );
                    let _ = host.clear_camera_dmabufs(self.camera_ipc.as_ref());
                    self.camera_ipc = None;
                    self.counters.last_cam_ipc_signal_state = None;
                }
            }
            let cam_dmabuf_live = self.backend.camera_dmabuf_stream_live();
            let cam_ipc_connected = self.camera_ipc.as_ref().is_some_and(|c| c.is_connected());

            let cam_hdr = self.cam_reader.as_ref().map(|r| r.header());
            if !self.counters.camera_hw_detected_logged
                && is_camera_hardware_detected(cam_hdr, self.counters.last_cam_ipc_signal_state)
            {
                self.counters.camera_hw_detected_logged = true;
                self.shared.camera_detected.store(true, Ordering::Release);
                gl_log!(
                    "CAMERA_HW_DETECTED: ADV7182 hardware lock verified -> 0x004b smart keep-warm armed"
                );
            }
            let cam_signal = resolve_reverse_camera_signal(
                cam_hdr,
                cam_ipc_connected,
                cam_dmabuf_live,
                self.counters.last_cam_ipc_signal_state,
            );
            let cam_live = cam_signal.0;
            if Some(cam_signal) != self.counters.last_cam_signal {
                self.counters.last_cam_signal = Some(cam_signal);
                gl_log!(
                    "CAMERA_SIGNAL: locked={} warming_up={} dmabuf={} rev_hw={rev_hw}",
                    cam_signal.0,
                    cam_signal.1,
                    cam_dmabuf_live
                );
                self.engine.handle_input(
                    KodoInput::ReverseCameraSignal {
                        locked: cam_signal.0,
                        warming_up: cam_signal.1,
                    },
                    now_s,
                );
            }
            if rev_hw && !self.subsys.is_reverse_screen_borrowed() {
                self.subsys.on_reverse_camera_signal(
                    cam_signal.0,
                    self.engine.frame().reverse_signal_unavailable,
                );
            }

            if let Some((lib_gen, tracks)) =
                media::cached_usb_library_if_newer(self.counters.last_usb_lib_gen)
            {
                self.counters.last_usb_lib_gen = lib_gen;
                self.audio_player.load_tracks(tracks);
            }
            let (audio_playing, audio_progress) = self.audio_player.poll();
            let usb_rms = self.audio_player.live_rms();
            let usb_rms_bits = usb_rms.map(f32::to_bits);
            if usb_rms_bits != self.counters.last_usb_rms_bits {
                self.counters.last_usb_rms_bits = usb_rms_bits;
                self.engine
                    .handle_input(KodoInput::ExternalAudioRms(usb_rms), now_s);
            }

            // 4. Advance 60 Hz pre-wake, subsystem & pairing timers (zero blocking!)
            if self.prewake.is_enabled() {
                let pw_tick = self
                    .prewake
                    .tick(now_ms, &mut self.subsys, &mut self.engine, now_s);
                apply_prewake_outcome(
                    pw_tick,
                    &self.shared.vip_tx_queue,
                    &self.shared.persist_rt,
                    &mut self.audio_player,
                );
            }
            self.pairing.tick(now_ms, &mut self.engine, now_s);
            let bl_state = self.subsys.tick(now_ms, &mut self.engine, now_s);
            let duck_db = self.subsys.audio.duck_attenuation_db();
            if duck_db != self.counters.last_usb_duck_db {
                self.counters.last_usb_duck_db = duck_db;
                self.audio_player.set_polite_duck_db(duck_db);
            }
            self.publish_tau_audio_demand();
            let eff_sleeping = self.eff_display_sleeping();
            self.shared
                .display_sleeping
                .store(eff_sleeping, Ordering::Release);
            if bl_state.hardware_level != self.counters.last_ui_brightness {
                self.counters.last_ui_brightness = bl_state.hardware_level;
                self.shared.hw_status.lock().unwrap().brightness = bl_state.hardware_level;
            }

            // 5. Sync CarPlay HID live gate BEFORE draining interactive events
            let pre_live_cp = !self.shared.dual_rev.is_effective_reverse()
                && self.engine.frame().screen == Screen::CarPlay
                && carplay_live;
            self.sync_carplay_hid(pre_live_cp && !eff_sleeping);

            // 6. Drain VIP + Touch + UDP events (plus autonomous external TAU/Bose amp volume
            //    feedback from VIP 0x019b/0x01aa) and process into Kodo + Subsystems.
            self.collect_pending_events();
            let mut events = std::mem::take(&mut self.pending_events);
            for ev in events.drain(..) {
                self.handle_ui_event(ev, &mut rev_hw, carplay_live, now, now_ms, now_s);
            }
            self.pending_events = events;
            let amp_updates: Vec<ExternalAmpVolumeEvent> = self
                .shared
                .amp_volume_events
                .lock()
                .map(|mut q| q.drain(..).collect())
                .unwrap_or_default();
            for ExternalAmpVolumeEvent {
                level,
                max,
                muted,
                stream,
            } in amp_updates
            {
                self.subsys.on_external_amp_volume_for_stream(
                    stream,
                    level,
                    max,
                    muted,
                    now_ms,
                    &mut self.engine,
                    now_s,
                );
            }

            // 7. Advance 60 Hz Kodo spring physics & flush actions / IPC / Vehicle HAL / VIP TX
            self.engine.step(dt, now_s);
            self.flush_actions_and_outputs(rev_hw, now_ms, now_s);
            // Re-publish Bose/TAU audio demand post-step so any Volume HUD open/dismiss edge
            // in this frame updates `hud_hold_active` with zero 1-frame race!
            self.publish_tau_audio_demand();

            // 8. Sync post-step HID gate, camera demand, 1 Hz telemetry & UiState recording
            let screen_now = self.engine.frame().screen;
            let cam_visible =
                self.shared.dual_rev.is_effective_reverse() || screen_now == Screen::Reverse;
            if let Some(r) = self.cam_reader.as_ref() {
                r.set_demand(cam_visible);
            }
            if let Some(r) = self.proj_reader.as_ref() {
                r.set_direct_fb(false);
            }
            let now_live_cp = !self.shared.dual_rev.is_effective_reverse()
                && screen_now == Screen::CarPlay
                && carplay_live;
            let eff_sleeping_end = self.eff_display_sleeping();
            self.shared
                .display_sleeping
                .store(eff_sleeping_end, Ordering::Release);
            self.sync_carplay_hid(now_live_cp && !eff_sleeping_end);

            self.sync_1hz_telemetry(
                elapsed,
                now_s,
                carplay_live,
                cam_live,
                audio_playing,
                audio_progress,
            );

            if self.counters.last_presented_screen != Some(screen_now) {
                gl_log!(
                    "UI_SCREEN: {:?} -> {:?} (carplay_live={carplay_live} rev_hw={rev_hw})",
                    self.counters.last_presented_screen,
                    screen_now
                );
                self.ui_rec.emit(FlightEvent::UiState {
                    view: screen_label(screen_now).into(),
                    reason: if rev_hw {
                        "reverse"
                    } else if now_live_cp {
                        "carplay"
                    } else {
                        "nav"
                    }
                    .into(),
                });
                self.counters.last_presented_screen = Some(screen_now);
            }

            // 9. Update camera texture (0% CPU zero-copy RG16 DMABUF primary; SHM fallback),
            //    poll Offline Maps, and present via backend.
            //    FMVSS 111 P0-5: clear tex_reverse IMMEDIATELY if !cam_live while cam_visible;
            //    outside Reverse, preserve tex_reverse ONLY during the 160 ms Phase-1 blur capture!
            let keep_cam_for_exit_blur = !cam_visible
                && self.engine.frame().reverse_exit_phase == ReverseExitPhase::Blurring;
            if !cam_visible && !keep_cam_for_exit_blur {
                if let DisplayBackend::KodoGles(ref mut host) = self.backend {
                    host.release_active_camera_dmabufs(self.camera_ipc.as_ref());
                }
                self.counters.last_cam_ipc_signal_state = None;
            }
            if cam_dmabuf_live {
                if !cam_visible && !keep_cam_for_exit_blur {
                    self.counters.cam_has_frame = false;
                    self.counters.last_reverse_edge_luma = None;
                } else if cam_visible && !cam_live {
                    // FMVSS 111 P0-5: signal lost mid-Reverse -> clear immediately & release buffers.
                    if let DisplayBackend::KodoGles(ref mut host) = self.backend {
                        host.release_active_camera_dmabufs(self.camera_ipc.as_ref());
                    }
                    self.counters.cam_has_frame = false;
                    self.counters.last_reverse_edge_luma = None;
                } else if cam_visible {
                    // Zero-copy RG16 DMABUF already bound on GL_TEXTURE_2D: 0% CPU SHM copy!
                    self.counters.cam_has_frame = true;
                }
            } else if !cam_live {
                if self.counters.cam_has_frame && !keep_cam_for_exit_blur {
                    if let DisplayBackend::KodoGles(ref mut host) = self.backend {
                        host.clear_camera_to_black();
                    }
                    self.counters.cam_has_frame = false;
                }
                self.counters.last_cam_seq = 0;
                self.counters.last_reverse_edge_luma = None;
            } else if cam_visible
                && let Some(r) = self.cam_reader.as_ref()
            {
                match choose_camera_upload_mode(cam_hdr, self.counters.last_cam_seq) {
                    CameraUploadMode::PingPongRgb565 => {
                        let rev_luma_slot = &mut self.counters.last_reverse_edge_luma;
                        let uploaded_seq = match self.backend {
                            DisplayBackend::KodoGles(ref mut host) => r
                                .with_rgb565_slot_if_active(|w, h, slot_bytes| {
                                    *rev_luma_slot =
                                        sample_rgb565_right_edge_luma(w, h, slot_bytes);
                                    host.upload_camera_rgb565(w, h, slot_bytes);
                                }),
                            DisplayBackend::CpuDrm(_) => {
                                let dst = &mut self.cam_buf;
                                r.with_rgb565_slot_if_active(|w, h, slot_bytes| {
                                    *rev_luma_slot =
                                        sample_rgb565_right_edge_luma(w, h, slot_bytes);
                                    rgb565_to_bgra8888_nearest(w, h, slot_bytes, dst);
                                })
                            }
                        };
                        if let Some(seq) = uploaded_seq {
                            self.counters.last_cam_seq = seq;
                            self.counters.cam_has_frame = true;
                        }
                    }
                    CameraUploadMode::LegacyBgra => {
                        if let Some(copied_seq) = r.copy_frame_if_active(&mut self.cam_buf) {
                            self.counters.last_cam_seq = copied_seq;
                            self.counters.last_reverse_edge_luma =
                                sample_bgra_right_edge_luma(&self.cam_buf, SCREEN_W, SCREEN_H);
                            if let DisplayBackend::KodoGles(ref mut host) = self.backend {
                                host.upload_camera_bgra(&self.cam_buf);
                            }
                            self.counters.cam_has_frame = true;
                        }
                    }
                    CameraUploadMode::Skip => {}
                }
            }

            // Concept #7 Auto Daylight Pearl <-> Night Smoked right-edge luma sync (<1 us CPU)
            let desired_edge_luma = if screen_now == Screen::Reverse && cam_live {
                self.counters.last_reverse_edge_luma
            } else if screen_now == Screen::CarPlay
                || (screen_now == Screen::Reverse
                    && self.engine.frame().camera_warming_up
                    && self.engine.frame().prev_screen == Screen::CarPlay)
            {
                self.counters.last_carplay_edge_luma
            } else {
                None
            };
            let edge_luma_changed = !self.counters.pushed_edge_luma_init
                || match (self.counters.last_pushed_edge_luma, desired_edge_luma) {
                    (Some(a), Some(b)) => a.abs_diff(b) >= 2,
                    (a, b) => a != b,
                };
            if edge_luma_changed {
                self.counters.pushed_edge_luma_init = true;
                self.counters.last_pushed_edge_luma = desired_edge_luma;
                self.engine
                    .handle_input(KodoInput::RightEdgeLuma(desired_edge_luma), now_s);
            }

            self.map_rt.poll_loader(&mut self.engine, now_s);
            self.map_rt.sync_carplay_tbt_owner(
                self.subsys.is_carplay_tbt_active(),
                &mut self.engine,
                now_s,
            );
            let map_frame = self.map_rt.prepare_viewport_frame(&self.engine);

            match &mut self.backend {
                DisplayBackend::KodoGles(host) => {
                    let flip_t0 = Instant::now();
                    match host.render_and_swap_with_camera(
                        &self.engine,
                        rev_hw,
                        self.video_ipc.as_ref(),
                        self.camera_ipc.as_ref(),
                        map_frame,
                    ) {
                        Ok(telem) => {
                            self.fps_tracker
                                .record_frame(telem.gpu_wait_us, telem.missed_vsync);
                            if let Some(buf_idx) = bound_dmabuf_idx {
                                self.counters.dmabuf_frames_presented += 1;
                                if !rev_hw {
                                    self.waterfall
                                        .emit_stage(BootStage::FirstIdrOnGlass, Some("dmabuf"));
                                }
                                let gap_us =
                                    flip_t0.duration_since(self.last_overlay_flip).as_micros()
                                        as u32;
                                self.last_overlay_flip = Instant::now();
                                self.ui_rec.emit(FlightEvent::DrmFlip {
                                    seq: self.counters.dmabuf_frames_presented as u32,
                                    plane: 0,
                                    fb: buf_idx,
                                    flip_us: telem.gpu_wait_us as u32,
                                    gap_us,
                                    view: screen_label(screen_now).into(),
                                    live: now_live_cp,
                                    dmabuf: true,
                                });
                            } else if proj_frame_updated && !rev_hw && now_live_cp {
                                self.waterfall
                                    .emit_stage(BootStage::FirstIdrOnGlass, Some("shm"));
                            }
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_KODO_SWAP_ERR: {e}");
                            thread::sleep(Duration::from_millis(2));
                        }
                    }
                }
                DisplayBackend::CpuDrm(cpu) => {
                    if cpu.present_frame(CpuPresentArgs {
                        engine: &self.engine,
                        rev_hw,
                        now_live_cp,
                        carplay_live,
                        shm_carplay_live,
                        proj_frame_updated,
                        proj_buf: &self.proj_buf,
                        cam_live,
                        cam_buf: &self.cam_buf,
                        ui_status: &self.shared.hw_status,
                        dt,
                        frame_start: now,
                    }) {
                        self.fps_tracker.record_frame(0, false);
                        if proj_frame_updated && !rev_hw && now_live_cp {
                            self.waterfall
                                .emit_stage(BootStage::FirstIdrOnGlass, Some("cpu_shm"));
                        }
                    }
                }
            }

            if let Some(rep) = self.fps_tracker.evaluate(mono_now_ms()) {
                match &mut self.backend {
                    DisplayBackend::KodoGles(_) => {
                        gl_log!(
                            "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf={} overlay_frames={} kodo_gles2=true gpu_avg_us={} missed_vsync={}{})",
                            rep.fps,
                            screen_now,
                            carplay_live,
                            dmabuf_live,
                            self.counters.dmabuf_frames_presented,
                            rep.avg_gpu_us,
                            rep.missed_vsync,
                            if rep.anomaly { " anomaly=1" } else { "" }
                        );
                    }
                    DisplayBackend::CpuDrm(cpu) => {
                        cpu.set_measured_fps(rep.fps);
                        gl_log!(
                            "UI_FPS: {:.1} fps (view={:?} carplay_live={} dmabuf=false overlay_frames=0 kodo_gles2=false)",
                            rep.fps, screen_now, carplay_live
                        );
                    }
                }
            }
        }
    }
}

/// Unified Linux supervisor entry point for `KodoAction::StartBtPairing` and
/// `UiEvent::SetBtPairing(true)`: delegates to [`DaemonSubsystems::begin_bt_pairing_with_handoff`]
/// (which always emits `DisconnectSession { clear_bt_last: false, bt_mac }` so `cprxd` restores
/// `bt_coex_state=1` and pauses mDNS re-invites even when `carplay_live == false`) and clears
/// local CarPlay DMABUF/SHM video immediately when an active session was torn down.
#[allow(clippy::too_many_arguments)]
fn start_bt_pairing_handoff(
    pairing: &mut PairingController<LinuxBluezBackend>,
    subsys: &mut DaemonSubsystems<AsyncAlsaAudioHardware, AtomicBacklightSink>,
    backend: &mut DisplayBackend,
    video_ipc: Option<&VideoIpcServer>,
    counters: &mut LoopCounters,
    engine: &mut KodoEngine,
    go_carplay_standby: bool,
    now_ms: u64,
    now_s: f64,
) {
    if subsys.begin_bt_pairing_with_handoff(pairing, go_carplay_standby, now_ms, engine, now_s) {
        teardown_local_carplay_video(backend, video_ipc, counters, engine, now_s);
    }
}

/// Tear down local CarPlay DMABUF/SHM video liveness immediately on a forced
/// `DisconnectSession` so stale trailing frames cannot re-flip `carplay_live=true` (Gate 5 Bug B).
/// Free function taking disjoint fields so it can run inside `for action in self.drained_actions.drain(..)`.
fn teardown_local_carplay_video(
    backend: &mut DisplayBackend,
    video_ipc: Option<&VideoIpcServer>,
    counters: &mut LoopCounters,
    engine: &mut KodoEngine,
    now_s: f64,
) {
    backend.clear_carplay_video(video_ipc);
    counters.shm_has_frame = false;
    counters.last_proj_seq = 0;
    counters.last_carplay_edge_luma = None;
    if counters.last_carplay_video_ready {
        counters.last_carplay_video_ready = false;
        engine.handle_input(KodoInput::CarPlayVideoReady(false), now_s);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cold_boot_backlight_gate_holds_dark_normally_and_bypasses_on_reverse() {
        let normal_pw = PreWakeRuntimeConfig::default();
        assert_eq!(initial_cold_boot_brightness(false, &normal_pw, true), (0, false));
        let (rev_br, rev_sleep) = initial_cold_boot_brightness(true, &normal_pw, true);
        assert_eq!(rev_br, 5000);
        assert!(!rev_sleep);

        let enabled_pw = PreWakeRuntimeConfig {
            enabled: true,
            ..PreWakeRuntimeConfig::default()
        };
        assert_eq!(initial_cold_boot_brightness(false, &enabled_pw, false), (0, true));
        let (pw_rev_br, pw_rev_sleep) = initial_cold_boot_brightness(true, &enabled_pw, false);
        assert!(pw_rev_br >= PREWAKE_REVERSE_MIN_BRIGHTNESS);
        assert!(!pw_rev_sleep);
    }

    #[test]
    fn post_first_frame_reveal_respects_day_night_prewake_and_reverse() {
        let mut settings = UserSettings::default();
        settings.display.day_brightness = 4200;
        settings.display.night_brightness = 1800;
        let normal_pw = PreWakeRuntimeConfig::default();

        assert_eq!(
            post_first_frame_reveal_brightness(&settings, false, &normal_pw, true, 0),
            (4200, true)
        );
        settings.display.illumination_mode = IlluminationMode::Night;
        assert_eq!(
            post_first_frame_reveal_brightness(&settings, false, &normal_pw, true, 0),
            (1800, true)
        );

        let enabled_pw = PreWakeRuntimeConfig {
            enabled: true,
            ..PreWakeRuntimeConfig::default()
        };
        assert_eq!(
            post_first_frame_reveal_brightness(&settings, false, &enabled_pw, false, 0),
            (0, false)
        );
        let (rev_br, rev_smooth) =
            post_first_frame_reveal_brightness(&settings, true, &enabled_pw, false, 0);
        assert!(rev_br >= PREWAKE_REVERSE_MIN_BRIGHTNESS);
        assert!(!rev_smooth);
    }

    #[test]
    fn boot_waterfall_emits_each_stage_once_and_sanitizes_custom_lines() {
        let wf = BootWaterfall::new(FlightEmitter::new("test"));
        assert!(wf.emit_stage(BootStage::GreenlightdReady, Some("exec")));
        assert!(!wf.emit_stage(BootStage::GreenlightdReady, Some("duplicate")));
        assert!(wf.emit_custom("kodo_first_frame", Some("backend=kodo_gles2,exec_ms=112")));
        assert!(!wf.emit_custom("kodo_first_frame", Some("dup")));

        let line = format_custom_boot_stage_line("kodo_first_frame", 123_456, Some("a b\nc"));
        assert_eq!(line, "BOOT_STAGE stage=kodo_first_frame ts_us=123456 detail=a_b_c");
    }

    #[test]
    fn prepare_boot_engine_arms_cold_boot_reveal_normally_and_bypasses_on_reverse() {
        let settings = UserSettings::default();
        let normal_pw = PreWakeRuntimeConfig::default();

        let mut normal = prepare_boot_engine(&settings, false, &normal_pw, true);
        assert!(normal.is_cold_boot_reveal_armed());
        assert_eq!(normal.frame().wake, 0.0);
        normal.begin_cold_boot_reveal();
        assert!(!normal.is_cold_boot_reveal_armed());
        normal.step(1.0 / 60.0, 0.016);
        assert!(normal.frame().wake > 0.0);

        let rev = prepare_boot_engine(&settings, true, &normal_pw, true);
        assert!(!rev.is_cold_boot_reveal_armed());
        assert_eq!(rev.frame().screen, Screen::Reverse);
        assert_eq!(rev.frame().wake, 1.0);
    }

    #[test]
    fn decode_reverse_camera_signal_maps_shm_states_for_kodo_fade() {
        let mk = |active: u32, seq: u32, state: u32| {
            let mut reserved = [0u32; 9];
            reserved[2] = state;
            projection_shm::ProjectionHeader {
                magic: projection_shm::PROJECTION_MAGIC,
                active,
                frame_seq: seq,
                width: 800,
                height: 480,
                fps_x10: 300,
                provider_kind: 3,
                reserved,
            }
        };

        assert_eq!(decode_reverse_camera_signal(None), (false, false));
        assert_eq!(decode_reverse_camera_signal(Some(mk(0, 1, 2))), (false, false));
        assert_eq!(decode_reverse_camera_signal(Some(mk(1, 0, 2))), (false, false));
        assert_eq!(decode_reverse_camera_signal(Some(mk(1, 5, 0))), (true, false));
        assert_eq!(decode_reverse_camera_signal(Some(mk(1, 5, 1))), (false, true));
        assert_eq!(decode_reverse_camera_signal(Some(mk(1, 5, 2))), (true, false));

        // Drive #9: hardware camera detection & zero-copy RG16 DMABUF signal resolution
        // Bench CMU (WarmingUp=1, never locks) MUST NOT latch camera_detected!
        assert!(!is_camera_hardware_detected(Some(mk(0, 0, 1)), None));
        assert!(!is_camera_hardware_detected(Some(mk(0, 0, 0)), None));
        // Real car background pre-lock (active=0, seq=0, reserved[2]=2) latches detected immediately!
        assert!(is_camera_hardware_detected(Some(mk(0, 0, 2)), None));
        assert!(is_camera_hardware_detected(None, Some(2)));

        // Zero-copy DMABUF live uses PRESENT 0x200 | sig_state directly
        assert_eq!(
            resolve_reverse_camera_signal(Some(mk(0, 0, 2)), true, true, Some(2)),
            (true, false)
        );
        assert_eq!(
            resolve_reverse_camera_signal(Some(mk(0, 0, 1)), true, true, Some(1)),
            (false, true)
        );
        // Connected camera.sock waiting 1 frame (<16ms) for first RG16 PRESENT shows warming_up (zero flash!)
        assert_eq!(
            resolve_reverse_camera_signal(Some(mk(0, 0, 2)), true, false, None),
            (false, true)
        );
        // Disconnected camera.sock falls back cleanly to SHM signal state
        assert_eq!(
            resolve_reverse_camera_signal(Some(mk(1, 5, 2)), false, false, None),
            (true, false)
        );
    }

    #[test]
    fn drive5_camera_upload_mode_dispatch_and_cpu_rgb565_fallback() {
        let mk = |seq: u32, fmt: u32| {
            let mut reserved = [0u32; 9];
            reserved[2] = 2;
            reserved[4] = fmt;
            projection_shm::ProjectionHeader {
                magic: projection_shm::PROJECTION_MAGIC,
                active: 1,
                frame_seq: seq,
                width: 720,
                height: 480,
                fps_x10: 300,
                provider_kind: 3,
                reserved,
            }
        };

        assert_eq!(choose_camera_upload_mode(None, 0), CameraUploadMode::Skip);
        assert_eq!(choose_camera_upload_mode(Some(mk(5, 1)), 5), CameraUploadMode::Skip);
        assert_eq!(choose_camera_upload_mode(Some(mk(0, 1)), 0), CameraUploadMode::Skip);
        assert_eq!(
            choose_camera_upload_mode(Some(mk(6, 1)), 5),
            CameraUploadMode::PingPongRgb565
        );
        assert_eq!(
            choose_camera_upload_mode(Some(mk(6, 0)), 5),
            CameraUploadMode::LegacyBgra
        );
        // Unknown pixel format fails closed -> Skip
        assert_eq!(choose_camera_upload_mode(Some(mk(6, 99)), 5), CameraUploadMode::Skip);

        // Verify RGB565 LE -> 0xAARRGGBB nearest-neighbor unpack for rare CPU fallback
        let mut src = vec![0u8; 2 * 2 * 2];
        let pixels_565: [u16; 4] = [0xF800, 0x07E0, 0x001F, 0xFFFF]; // R, G, B, White
        for (i, &px) in pixels_565.iter().enumerate() {
            src[i * 2..i * 2 + 2].copy_from_slice(&px.to_le_bytes());
        }
        let mut dst = vec![0u32; SCREEN_W * SCREEN_H];
        rgb565_to_bgra8888_nearest(2, 2, &src, &mut dst);
        assert_eq!(dst[0], 0xFFFF_0000); // top-left = pure red
        assert_eq!(dst[SCREEN_W - 1], 0xFF00_FF00); // top-right = pure green
        assert_eq!(dst[(SCREEN_H - 1) * SCREEN_W], 0xFF00_00FF); // bottom-left = pure blue
        assert_eq!(dst[SCREEN_H * SCREEN_W - 1], 0xFFFF_FFFF); // bottom-right = pure white
    }

    #[test]
    fn drive8_concept7_right_edge_luma_samplers_are_accurate_and_bounds_safe() {
        // Empty / undersized buffers fail closed cleanly
        assert_eq!(sample_bgra_right_edge_luma(&[], 800, 480), None);
        assert_eq!(sample_bgra_right_edge_luma(&[0u32; 10], 800, 480), None);
        assert_eq!(sample_rgb565_right_edge_luma(720, 480, &[]), None);
        assert_eq!(sample_rgb565_right_edge_luma(0, 480, &[0u8; 64]), None);

        // Bright daylight Maps right edge (x>=680 white, left side dark) -> Y >= 240 (triggers Pearl >=168)
        let mut bgra = vec![0xFF05_0A14_u32; SCREEN_W * SCREEN_H];
        for y in 140..360 {
            for x in 680..SCREEN_W {
                bgra[y * SCREEN_W + x] = 0xFFF4_F6FA;
            }
        }
        let day_y = sample_bgra_right_edge_luma(&bgra, SCREEN_W, SCREEN_H).unwrap();
        assert!(day_y >= 240, "expected bright daylight right-edge luma >= 240, got {day_y}");

        // Dark night Maps right edge -> Y <= 20 (stays Night Smoked <=132)
        let dark = vec![0xFF08_0C14_u32; SCREEN_W * SCREEN_H];
        let night_y = sample_bgra_right_edge_luma(&dark, SCREEN_W, SCREEN_H).unwrap();
        assert!(night_y <= 20, "expected dark night right-edge luma <= 20, got {night_y}");

        // RGB565 daylight white & night black
        let white_565 = vec![0xFFu8; 720 * 480 * 2];
        assert_eq!(sample_rgb565_right_edge_luma(720, 480, &white_565), Some(255));
        let black_565 = vec![0x00u8; 720 * 480 * 2];
        assert_eq!(sample_rgb565_right_edge_luma(720, 480, &black_565), Some(0));
    }
}
