// SPDX-License-Identifier: GPL-3.0-or-later
//! Greenlight OS Kodo Obsidian v1.3 GLES2 Host (`greenlightd`).
//!
//! Bridges `greenlight-daemon` (`/run/mzd/*` binary protocol + zero-copy DMABUF via
//! `mzd-dmabuf-egl` + display surface via `mzd-display::GlDisplay`) with `greenlight-kodo`
//! (`KodoRenderer`, `KodoEngine`).

use greenlight_compositor::ui::{ActiveView, HomeTile, SettingsTab};
use greenlight_kodo::state::{
    AudioSource, CAT_CARPLAY, CAT_DISPLAY, CAT_SYSTEM, HOME_STOP_CARPLAY, HOME_STOP_FM,
    HOME_STOP_MAPS, HOME_STOP_SETTINGS, HOME_STOP_VEHICLE, KodoEngine, KodoInput, ReverseExitPhase,
    Screen, SettingCategoryId, SettingsZone,
};
use mzd_dmabuf_egl::{DmabufIpcClient, DmabufIpcEvent};
use std::os::unix::io::RawFd;
use std::path::PathBuf;
use std::time::{Duration, Instant};

const DMABUF_RECONNECT_INTERVAL: Duration = Duration::from_millis(150);
const DMABUF_ERR_LOG_INTERVAL: Duration = Duration::from_secs(5);

/// 150 ms-paced auto-reconnecting Fork A client around [`mzd_dmabuf_egl::DmabufIpcClient`].
pub struct PacedDmabufClient {
    path: PathBuf,
    client: Option<DmabufIpcClient>,
    last_attempt: Option<Instant>,
    last_err_log: std::sync::Mutex<Option<Instant>>,
    suppressed_errs: std::sync::atomic::AtomicU32,
}

impl PacedDmabufClient {
    pub fn new(path: PathBuf) -> Self {
        let mut this = Self {
            path,
            client: None,
            last_attempt: None,
            last_err_log: std::sync::Mutex::new(None),
            suppressed_errs: std::sync::atomic::AtomicU32::new(0),
        };
        this.try_connect();
        this
    }

    fn log_err_rate_limited(&self, tag: &str, detail: &str) {
        let now = Instant::now();
        let mut guard = self.last_err_log.lock().unwrap_or_else(|e| e.into_inner());
        if guard.is_none_or(|prev| now.saturating_duration_since(prev) >= DMABUF_ERR_LOG_INTERVAL) {
            let suppressed = self
                .suppressed_errs
                .swap(0, std::sync::atomic::Ordering::Relaxed);
            *guard = Some(now);
            drop(guard);
            gl_warn!(
                "{tag}: path={} err={detail} (suppressed={suppressed})",
                self.path.display()
            );
        } else {
            self.suppressed_errs
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
    }

    pub fn is_connected(&self) -> bool {
        self.client
            .as_ref()
            .is_some_and(DmabufIpcClient::is_connected)
    }

    /// Underlying non-blocking DMABUF socket FD for unified `poll()` waking on `PRESENT` frames.
    pub fn raw_fd(&self) -> Option<RawFd> {
        self.client.as_ref().and_then(DmabufIpcClient::raw_fd)
    }

    pub fn maybe_reconnect(&mut self) {
        if self.is_connected() {
            return;
        }
        if self
            .last_attempt
            .is_some_and(|t| t.elapsed() < DMABUF_RECONNECT_INTERVAL)
        {
            return;
        }
        self.try_connect();
    }

    fn try_connect(&mut self) {
        self.last_attempt = Some(Instant::now());
        match DmabufIpcClient::connect(&self.path) {
            Ok(client) => {
                #[cfg(target_os = "linux")]
                gl_log!("GREENLIGHT_DMABUF_IPC_CONNECTED: {}", self.path.display());
                self.client = Some(client);
            }
            Err(_) => {
                self.client = None;
            }
        }
    }

    /// Drain one queued [`DmabufIpcEvent`]; synthesizes [`DmabufIpcEvent::Stopped`] on peer
    /// EOF/error and marks disconnected so `maybe_reconnect()` retries cleanly in 150 ms.
    pub fn try_recv(&mut self) -> Option<DmabufIpcEvent> {
        let client = self.client.as_mut()?;
        match client.try_recv() {
            Ok(Some(ev)) => Some(ev),
            Ok(None) => None,
            Err(e) => {
                self.client = None;
                self.log_err_rate_limited("GREENLIGHT_DMABUF_RECV_ERR", &e.to_string());
                Some(DmabufIpcEvent::Stopped)
            }
        }
    }

    pub fn send_release(&self, buf_idx: u32) {
        if let Some(ref c) = self.client
            && let Err(e) = c.send_release(buf_idx)
        {
            self.log_err_rate_limited(
                "GREENLIGHT_DMABUF_RELEASE_ERR",
                &format!("buf_idx={buf_idx} err={e}"),
            );
        }
    }
}

/// Returns `true` when GL DMABUF rebinding can safely be skipped on a settled native screen
/// (`has_bound_frame && renderer_skip_bg_bind`), EXCEPT when `force_bind` is requested (e.g.,
/// while awaiting a fresh post-IDR CarPlay frame or once `engine.frame().screen == Screen::CarPlay`,
/// where `renderer.should_skip_bg_carplay_bind()` still reflects the previous native frame).
#[inline]
pub const fn should_skip_dmabuf_rebind(
    has_bound_frame: bool,
    renderer_skip_bg_bind: bool,
    force_bind: bool,
) -> bool {
    has_bound_frame && renderer_skip_bg_bind && !force_bind
}

/// Discard and release all queued unpresented DMABUF slots from `ring` while leaving the pinned
/// displayed slot untouched. Used on the rising edge of `AwaitingPostIdrReveal` so stale pre-take
/// frames buffered while `should_skip_bg_carplay_bind()` was active can never satisfy post-IDR
/// reveal gating at `waited_ms = 0`.
pub fn discard_pending_dmabufs_ring(
    ring: &mut mzd_dmabuf_egl::DmabufSlotRing,
    mut on_release: impl FnMut(u32),
) -> usize {
    let mut discarded = 0usize;
    while let Some(pending) = ring.peek_pending() {
        let slot_idx = pending.slot_index;
        if let Some(release_idx) = ring.reject_pending(slot_idx) {
            on_release(release_idx);
        }
        discarded += 1;
    }
    discarded
}

/// Apply a `glctl` / UDP `UiEvent::SetView(ActiveView)` command directly onto `KodoEngine`.
///
/// Strictly bounded and guarded against FMVSS 111 hardware Reverse preemption:
/// if `KodoEngine` refuses to leave `Screen::Reverse`, no stepping loop executes.
pub fn apply_daemon_view_to_kodo(engine: &mut KodoEngine, view: ActiveView, now_s: f64) {
    match view {
        ActiveView::Home(tile) => {
            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
            if engine.frame().screen != Screen::Home {
                return;
            }
            let target_idx = match tile {
                HomeTile::CarPlay | HomeTile::Camera => HOME_STOP_CARPLAY,
                HomeTile::Entertainment => HOME_STOP_FM,
                HomeTile::Navigation => HOME_STOP_MAPS,
                HomeTile::Settings => HOME_STOP_SETTINGS,
            };
            let cur_idx = engine.frame().home_idx;
            let step = if target_idx > cur_idx { 1 } else { -1 };
            for _ in 0..cur_idx.abs_diff(target_idx).min(4) {
                if engine.frame().screen != Screen::Home {
                    break;
                }
                engine.handle_input(KodoInput::CommanderRotate(step), now_s);
            }
        }
        ActiveView::CarPlay => {
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
        }
        ActiveView::Navigation => {
            engine.handle_input(KodoInput::GoScreen(Screen::Maps), now_s);
        }
        ActiveView::Entertainment => {
            engine.handle_input(KodoInput::GoScreen(Screen::Fm), now_s);
        }
        ActiveView::Settings(tab) => {
            engine.handle_input(KodoInput::GoScreen(Screen::Settings), now_s);
            if engine.frame().screen != Screen::Settings
                || engine.frame().set_zone != SettingsZone::Rail
            {
                return;
            }
            let target_cat = match tab {
                SettingsTab::Display => engine
                    .category_index(SettingCategoryId::Display)
                    .unwrap_or(CAT_DISPLAY),
                SettingsTab::Connectivity => engine
                    .category_index(SettingCategoryId::CarPlay)
                    .unwrap_or(CAT_CARPLAY),
                SettingsTab::MazdaVehicle => engine
                    .category_index(SettingCategoryId::Vehicle)
                    .or_else(|| engine.category_index(SettingCategoryId::CarPlay))
                    .unwrap_or(CAT_CARPLAY),
                SettingsTab::System => engine
                    .category_index(SettingCategoryId::System)
                    .unwrap_or(CAT_SYSTEM),
            };
            let cur_cat = engine.frame().set_cat_idx;
            let step = if target_cat > cur_cat { 1 } else { -1 };
            for _ in 0..cur_cat.abs_diff(target_cat).min(6) {
                if engine.frame().screen != Screen::Settings
                    || engine.frame().set_zone != SettingsZone::Rail
                {
                    break;
                }
                engine.handle_input(KodoInput::CommanderRotate(step), now_s);
            }
        }
        ActiveView::BackupCamera => {
            engine.handle_input(KodoInput::GoScreen(Screen::Reverse), now_s);
        }
    }
}

/// Apply `glctl radio on/off` onto `KodoEngine`.
pub fn apply_radio_mode_to_kodo(engine: &mut KodoEngine, radio_on: bool, now_s: f64) {
    engine.handle_input(KodoInput::GoScreen(Screen::Fm), now_s);
    engine.handle_input(
        KodoInput::SetAudioSource(if radio_on {
            AudioSource::Fm
        } else {
            AudioSource::Usb
        }),
        now_s,
    );
}

/// Map live `KodoEngine` state onto the shared `ActiveView` enum so both GLES2 and CPU
/// DRM backends share one unified supervisor/event loop with zero duplicated view state.
pub fn kodo_frame_to_active_view(engine: &KodoEngine, rev_hw: bool) -> ActiveView {
    let frame = engine.frame();
    if rev_hw || frame.screen == Screen::Reverse {
        return ActiveView::BackupCamera;
    }
    match frame.screen {
        Screen::Home => ActiveView::Home(match frame.home_idx {
            HOME_STOP_CARPLAY => HomeTile::CarPlay,
            HOME_STOP_FM => HomeTile::Entertainment,
            HOME_STOP_MAPS => HomeTile::Navigation,
            HOME_STOP_VEHICLE | HOME_STOP_SETTINGS => HomeTile::Settings,
            _ => HomeTile::CarPlay,
        }),
        Screen::CarPlay | Screen::CarPlayStandby => ActiveView::CarPlay,
        Screen::Fm => ActiveView::Entertainment,
        Screen::Maps => ActiveView::Navigation,
        Screen::Vehicle => ActiveView::Settings(SettingsTab::MazdaVehicle),
        Screen::Settings => {
            let tab = match engine.settings_cats().get(frame.set_cat_idx).map(|c| c.id) {
                Some(SettingCategoryId::Display) => SettingsTab::Display,
                Some(SettingCategoryId::CarPlay) => SettingsTab::Connectivity,
                Some(SettingCategoryId::System) => SettingsTab::System,
                Some(SettingCategoryId::Vehicle | SettingCategoryId::Audio) | None => {
                    SettingsTab::MazdaVehicle
                }
            };
            ActiveView::Settings(tab)
        }
        Screen::Reverse => ActiveView::BackupCamera,
    }
}

// ============================================================================
// Cross-Platform Kodo GLES2 / GL Host (`mzd_display::GlDisplay` + `mzd-dmabuf-egl` + `KodoRenderer`)
// ============================================================================

pub mod linux_gles {
    use super::*;
    use greenlight_kodo::msdf::MsdfAtlas;
    use greenlight_kodo::renderer::gl::{GLuint, Gl};
    use greenlight_kodo::renderer::{FrameDrawStats, KodoRenderer};
    use mzd_display::{
        DRM_FORMAT_NV12, DirectOverlaySlotDesc, DisplayBackendKind, FlipSubmission, GlDisplay,
        SwapTelemetry,
    };
    use mzd_dmabuf_egl::{
        DmabufFrameDesc, DmabufGeometry, DmabufSlotRing, EglDmabufImporter, MAX_PENDING_DMABUFS,
        TextureTarget,
    };
    use mzd_protocol::{DmabufPresent, DmabufRegV2};
    use std::os::fd::{AsRawFd, OwnedFd, RawFd};
    #[cfg(target_os = "linux")]
    use std::path::Path;
    #[cfg(target_os = "linux")]
    use std::thread;

    #[cfg(target_os = "linux")]
    const ETNAVIV_RENDER_NODE: &str = "/dev/dri/renderD128";
    /// Calm-frame spacing between NV12 EGLImage bind and individual external-OES shader pre-warms
    /// while awake on Home/CarPlay so Home's animated radio waves never see back-to-back GPU bursts
    /// (zero cooldown during Door-Open Stealth Pre-Wake while LVDS is dark!).
    const NV12_WARM_AWAKE_COOLDOWN_FRAMES: u8 = 4;
    /// Bounded elastic FIFO depth for CarPlay CODA960 DMABUF frames (Wave 23E): absorbs 2-frame
    /// `< 4 ms` Wi-Fi decode bursts with 0 drops while capping added buffering to <= 1 VSync
    /// (`16.7 ms`) and holding at most 4 of CODA960's 8 CMA slots.
    pub(crate) const CARPLAY_DMABUF_MAX_PENDING: usize = MAX_PENDING_DMABUFS;

    /// Construct CarPlay's CODA960 DMABUF slot ring (bounded depth-2 elastic FIFO).
    pub(crate) fn new_carplay_dmabuf_ring() -> DmabufSlotRing {
        DmabufSlotRing::with_max_pending(CARPLAY_DMABUF_MAX_PENDING)
    }

    /// Construct the FMVSS 111 Reverse camera IPU2 IC DMABUF slot ring (strict depth-1
    /// latest-frame-wins, minimum latency).
    pub(crate) fn new_camera_dmabuf_ring() -> DmabufSlotRing {
        DmabufSlotRing::new()
    }

    /// Pure geometry gate for zero-GPU `DP-FG` atomic `NV12` direct scanout:
    /// requires exact `800x480` (matching display surface) linear `DRM_FORMAT_NV12` with full-frame
    /// crop so non-native resolutions or cropped streams transparently fall back to GLES2 scaling.
    #[inline]
    pub(crate) const fn is_direct_overlay_geometry_supported(
        geom: DmabufGeometry,
        display_w: u32,
        display_h: u32,
    ) -> bool {
        let full_crop = geom.crop.x == 0
            && geom.crop.y == 0
            && (geom.crop.width == 0 || geom.crop.width == geom.width)
            && (geom.crop.height == 0 || geom.crop.height == geom.height);
        geom.resolved_fourcc() == DRM_FORMAT_NV12
            && geom.width > 0
            && geom.height > 0
            && geom.width == display_w
            && geom.height == display_h
            && full_crop
    }

    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
    pub(crate) enum Nv12PrewarmAction {
        #[default]
        Idle,
        BindSlot0Only,
        WarmNextVariant,
    }

    #[derive(Debug, Default, Clone, Copy)]
    pub(crate) struct Nv12PrewarmPacer {
        bound_gen: Option<u64>,
        cooldown_frames: u8,
    }

    impl Nv12PrewarmPacer {
        pub(crate) fn reset(&mut self) {
            self.bound_gen = None;
            self.cooldown_frames = 0;
        }

        pub(crate) fn next_action(
            &mut self,
            pool_gen: Option<u64>,
            stealth_dark: bool,
        ) -> Nv12PrewarmAction {
            if !stealth_dark && self.cooldown_frames > 0 {
                self.cooldown_frames -= 1;
                return Nv12PrewarmAction::Idle;
            }
            let action = match pool_gen {
                Some(g) if self.bound_gen != Some(g) => {
                    self.bound_gen = Some(g);
                    Nv12PrewarmAction::BindSlot0Only
                }
                _ => Nv12PrewarmAction::WarmNextVariant,
            };
            self.cooldown_frames = if stealth_dark {
                0
            } else {
                NV12_WARM_AWAKE_COOLDOWN_FRAMES
            };
            action
        }
    }

    /// Per-frame render + swap telemetry returned by [`KodoGlesHost::render_and_swap_with_camera`]
    /// and non-blocking demand-driven CarPlay flip completion helpers.
    #[derive(Debug, Clone, Copy)]
    pub struct KodoSwapMetrics {
        pub telem: SwapTelemetry,
        pub render_us: u64,
        pub swap_us: u64,
        pub kawase_ran: bool,
        pub stats: FrameDrawStats,
    }

    /// Metadata carried while an asynchronous DRM `begin_flip()` is awaiting VSync completion on
    /// `drm_fd()`.
    #[derive(Debug, Clone, Copy)]
    pub struct PendingKodoFlip {
        pub render_us: u64,
        pub submit_t0: Instant,
        pub kawase_ran: bool,
        pub stats: FrameDrawStats,
    }

    /// Result of [`KodoGlesHost::render_and_begin_flip_with_camera`].
    #[derive(Debug, Clone, Copy)]
    pub enum KodoFlipSubmit {
        Completed(KodoSwapMetrics),
        Pending(PendingKodoFlip),
    }

    /// Self-contained Kodo Obsidian v1.3 GLES2/GL compositor host backed by `mzd-display::GlDisplay`.
    ///
    /// Runs identically on:
    /// - Mazda Connect Gen-1 hardware (`imx-drm` + GBM + Vivante GC2000 `etnaviv` GLES 2.0)
    /// - `mzd-vm` on macOS (offscreen CGL `800×480` FBO -> `$MZD_SIM_DISPLAY_SHM`)
    /// - `mzd-vm` on Linux (surfaceless EGL, zero X11 -> `$MZD_SIM_DISPLAY_SHM`)
    ///
    /// Drop order (enforced by field order + explicit `Drop`):
    /// 1. `renderer` deletes GL programs/FBOs/VBOs/textures while context is current.
    /// 2. `dmabuf_importer` & `camera_dmabuf_importer` destroy cached `EGLImageKHR` handles
    ///    strictly BEFORE `display` calls `eglTerminate` AND BEFORE `dmabuf_ring` /
    ///    `camera_dmabuf_ring` close their `OwnedFd`s.
    /// 3. `display` (`mzd_display::GlDisplay`) tears down EGL/GBM/DRM or CGL/FBO cleanly.
    pub struct KodoGlesHost {
        renderer: KodoRenderer,
        dmabuf_importer: Option<EglDmabufImporter>,
        camera_dmabuf_importer: Option<EglDmabufImporter>,
        display: GlDisplay,
        tex_carplay_ext: GLuint,
        tex_reverse_ext: GLuint,
        dmabuf_ring: DmabufSlotRing,
        camera_dmabuf_ring: DmabufSlotRing,
        /// Mirrored raw FDs for the live `dmabuf_ring` pool (strictly cleared before dropping
        /// `dmabuf_ring` `OwnedFd`s) used for zero-GPU `DP-FG` atomic `NV12` overlay registration
        /// and on-exit GLES2 resynchronization.
        carplay_slot_raw_fds: Vec<RawFd>,
        /// True when the current `dmabuf_ring` `NV12` pool is registered on `GlDisplay`'s
        /// hardware `DP-FG` atomic overlay plane and ready for zero-GPU direct scanout.
        direct_overlay_pool_ready: bool,
        /// True whenever `DP-FG` direct scanout has advanced `dmabuf_ring.displayed()` past the
        /// slot last bound to `tex_carplay_ext`; cleared by [`Self::ensure_gles_carplay_synced`]
        /// or [`Self::bind_pending_dmabuf`] before any GLES2 render or blur snapshot.
        direct_overlay_needs_gles_resync: bool,
        /// Latched `true` for the current DMABUF pool if `begin_direct_overlay_flip()` returns an
        /// error, falling back seamlessly to GLES2 until the next `register_dmabufs()` pool.
        direct_overlay_failed_this_pool: bool,
        /// Deferred CarPlay DMABUF generation evictions (`(old_generation, old_fds)`) held across
        /// active `CarPlay <-> Home` transitions so Vivante `eglDestroyImageKHR` + `close(fd)`
        /// never stalls a transition frame; flushed strictly after swap once settled (`cp_w <= 0.001`),
        /// on next `register_dmabufs()`, on `clear_dmabufs()`, and in `Drop::drop()` strictly BEFORE
        /// `dmabuf_importer` / `display` teardown.
        deferred_dmabuf_evicts: Vec<(u64, Vec<OwnedFd>)>,
        /// Registered prewarmed NV12 slot-0 descriptor (`(generation, frame)`) used to 1x1-pixel
        /// pre-warm `UNBLUR_EXT_FRAG` / `REVERSE_EXT_FRAG` / `KAWASE_EXT_FRAG` + cache slot-0's
        /// `EGLImageKHR` on settled Home / stealth Pre-Wake strictly BEFORE the first CarPlay IDR
        /// arrives. Always cleared on pool replace/clear/bind/drop so stale FDs are never touched.
        prewarm_nv12_slot0: Option<(u64, DmabufFrameDesc)>,
        nv12_pacer: Nv12PrewarmPacer,
        camera_dmabuf_consec_bind_errs: u8,
        profile_init: bool,
        profile_frames_logged: u8,
        frames_swapped: u32,
        post_warm_frames: u8,
    }

    impl KodoGlesHost {
        /// Open the active GLES2/GL display surface via `mzd_display::GlDisplay::open()`.
        ///
        /// Returns `Err(...)` if `GREENLIGHT_UI=cpu`, if real Mazda Linux has no `renderD128`
        /// within 500 ms (outside `mzd-vm`), or if `GlDisplay::open()` fails (triggering CPU fallback).
        pub fn try_open() -> Result<Self, String> {
            let profile = std::env::var_os("GREENLIGHT_KODO_PROFILE_INIT").is_some();
            let t_open = Instant::now();
            if std::env::var("GREENLIGHT_UI")
                .map(|v| v.eq_ignore_ascii_case("cpu"))
                .unwrap_or(false)
            {
                return Err("GREENLIGHT_UI=cpu requested".to_string());
            }

            let wait_ms: f64 = {
                #[cfg(target_os = "linux")]
                {
                    let in_sim_shm = std::env::var_os(mzd_protocol::ENV_SIM_DISPLAY_SHM)
                        .is_some_and(|v| !v.is_empty());
                    if !in_sim_shm {
                        // On real i.MX6Q hardware, wait up to 500 ms if `etnaviv` defers behind `&pd_pu`.
                        let wait_t0 = Instant::now();
                        while !Path::new(ETNAVIV_RENDER_NODE).exists()
                            && wait_t0.elapsed() < Duration::from_millis(500)
                        {
                            thread::sleep(Duration::from_millis(5));
                        }
                        if !Path::new(ETNAVIV_RENDER_NODE).exists() {
                            return Err(format!(
                                "{ETNAVIV_RENDER_NODE} not present after {} ms (etnaviv unavailable)",
                                wait_t0.elapsed().as_millis()
                            ));
                        }
                        wait_t0.elapsed().as_secs_f64() * 1000.0
                    } else {
                        0.0
                    }
                }
                #[cfg(not(target_os = "linux"))]
                {
                    0.0
                }
            };

            let t_surf = Instant::now();
            let display = GlDisplay::open().map_err(|e| e.to_string())?;
            let surf_ms = t_surf.elapsed().as_secs_f64() * 1000.0;

            let t_gl = Instant::now();
            let gl = Gl::load_with(|name| display.get_proc_address(name))?;
            let gl_ms = t_gl.elapsed().as_secs_f64() * 1000.0;

            let t_ren = Instant::now();
            let renderer = KodoRenderer::new(gl, MsdfAtlas::builtin())?;
            let ren_ms = t_ren.elapsed().as_secs_f64() * 1000.0;

            let mut tex_carplay_ext: GLuint = 0;
            let mut tex_reverse_ext: GLuint = 0;
            unsafe {
                (renderer.gl().gen_textures)(1, &mut tex_carplay_ext);
                (renderer.gl().gen_textures)(1, &mut tex_reverse_ext);
            }

            let t_imp = Instant::now();
            let (dmabuf_importer, camera_dmabuf_importer) = {
                #[cfg(target_os = "linux")]
                {
                    if display.backend() == DisplayBackendKind::DrmKms
                        && let Some(egl_dpy) = display.egl_display()
                    {
                        let main_imp = match unsafe { EglDmabufImporter::for_display(egl_dpy) } {
                            Ok(imp) => Some(imp),
                            Err(e) => {
                                gl_warn!(
                                    "GREENLIGHT_KODO_DMABUF_INIT_WARN: {e} (falling back to SHM CarPlay)"
                                );
                                None
                            }
                        };
                        // Separate importer for Reverse Camera RG16 DMABUFs so CarPlay disconnect/reconfig
                        // imp.clear() NEVER evicts live FMVSS 111 Reverse Camera EGLImages (and vice versa).
                        let cam_imp = if main_imp.is_some() {
                            match unsafe { EglDmabufImporter::for_display(egl_dpy) } {
                                Ok(imp) => Some(imp),
                                Err(e) => {
                                    gl_warn!(
                                        "GREENLIGHT_KODO_CAM_DMABUF_INIT_WARN: {e} (falling back to SHM Camera)"
                                    );
                                    None
                                }
                            }
                        } else {
                            None
                        };
                        (main_imp, cam_imp)
                    } else {
                        (None, None)
                    }
                }
                #[cfg(not(target_os = "linux"))]
                {
                    (None, None)
                }
            };
            let imp_ms = t_imp.elapsed().as_secs_f64() * 1000.0;

            if profile {
                gl_log!(
                    "KODO_PROFILE_HOST: renderd_wait={wait_ms:.2}ms surface_open={surf_ms:.2}ms gl_load={gl_ms:.2}ms renderer_new={ren_ms:.2}ms dmabuf_imp={imp_ms:.2}ms scratch=0.00ms try_open_total={:.2}ms",
                    t_open.elapsed().as_secs_f64() * 1000.0
                );
            }

            gl_log!(
                "GREENLIGHT_DRM_READY: {} {}x{}@60Hz (kodo-gles2/{:?}: {})",
                display.device_path().display(),
                display.width(),
                display.height(),
                display.backend(),
                display.renderer_info()
            );
            gl_log!(
                "GREENLIGHT_KODO_GLES2_READY: {} | oes_ext={} | bgra_ext={} | dmabuf_importer={} | cam_dmabuf={} | direct_overlay={}",
                display.renderer_info(),
                renderer.gl().has_external_oes,
                renderer.gl().has_bgra_ext,
                dmabuf_importer.is_some(),
                camera_dmabuf_importer.is_some(),
                display.supports_direct_overlay()
            );

            Ok(Self {
                renderer,
                dmabuf_importer,
                camera_dmabuf_importer,
                display,
                tex_carplay_ext,
                tex_reverse_ext,
                dmabuf_ring: new_carplay_dmabuf_ring(),
                camera_dmabuf_ring: new_camera_dmabuf_ring(),
                carplay_slot_raw_fds: Vec::new(),
                direct_overlay_pool_ready: false,
                direct_overlay_needs_gles_resync: false,
                direct_overlay_failed_this_pool: false,
                deferred_dmabuf_evicts: Vec::new(),
                prewarm_nv12_slot0: None,
                nv12_pacer: Nv12PrewarmPacer::default(),
                camera_dmabuf_consec_bind_errs: 0,
                profile_init: profile,
                profile_frames_logged: 0,
                frames_swapped: 0,
                post_warm_frames: 0,
            })
        }

        /// True once all deferred Kodo GLES2 shaders/FBOs/VBOs have warmed AND at least one full
        /// post-warm frame has rendered + swapped (faulting hot `.text`/`.rodata` pages into RAM).
        pub fn is_post_warm_ready(&self) -> bool {
            self.renderer.is_all_warmed() && self.post_warm_frames >= 1
        }

        /// True when backed by real Linux DRM/KMS hardware (`imx-drm` LVDS); false in `mzd-vm`.
        pub fn is_drm_kms(&self) -> bool {
            self.display.backend() == DisplayBackendKind::DrmKms
        }

        /// Raw DRM master FD for unified `poll()` alongside `video.sock`, `hal.sock`, and input.
        pub fn drm_fd(&self) -> Option<RawFd> {
            self.display.drm_fd()
        }

        /// True while an asynchronous kernel `drmModePageFlip` submitted via
        /// [`Self::render_and_begin_flip_with_camera`] has not yet completed VSync.
        pub fn is_flip_pending(&self) -> bool {
            self.display.is_flip_pending()
        }

        /// True when `video.sock` has delivered a newer CarPlay DMABUF frame waiting to be bound.
        pub fn has_pending_dmabuf(&self) -> bool {
            self.dmabuf_ring.peek_pending().is_some()
        }

        /// True when the host GL/DRM/DMABUF layer is fully warmed, live, and clean for
        /// demand-driven non-blocking CarPlay presentation (no pending warmups, deferred evicts,
        /// or uncleared `fbo_blur_b` Reverse-exit VRAM).
        pub fn is_demand_carplay_host_ready(&self) -> bool {
            self.is_drm_kms()
                && self.is_post_warm_ready()
                && self.renderer.are_external_nv12_variants_warmed()
                && !self.renderer.has_stale_reverse_blur()
                && self.deferred_dmabuf_evicts.is_empty()
                && self.frames_swapped >= 4
                && self.dmabuf_stream_live()
        }

        /// True when the hardware `DP-FG` atomic `NV12` overlay plane is registered and healthy
        /// for zero-GPU direct CarPlay scanout (bypassing GC2000 & EGL completely).
        pub fn is_direct_overlay_carplay_ready(&self) -> bool {
            self.direct_overlay_pool_ready
                && !self.direct_overlay_failed_this_pool
                && self.is_demand_carplay_host_ready()
        }

        /// True while the hardware `DP-FG` overlay plane is actively scanning out (or pending).
        pub fn is_direct_overlay_active(&self) -> bool {
            self.display.is_direct_overlay_active()
        }

        /// True once Frame 0 of the active Reverse exit has captured its 1-shot Kawase snapshot
        /// into `fbo_blur_b`, allowing `supervisor` to release camera DMABUFs immediately.
        pub fn has_captured_reverse_exit_blur(&self) -> bool {
            self.renderer.has_captured_reverse_exit_blur()
        }

        /// Relinquish DRM master cleanly on `EvtYieldDrmMaster` while preserving EGL/GL context & shaders.
        pub fn drop_master(&mut self) -> Result<(), String> {
            // `GlDisplay::drop_master()` synchronously clears the DRM overlay pool; mirror that
            // state locally while retaining `carplay_slot_raw_fds` for `reclaim_master()`.
            self.direct_overlay_pool_ready = false;
            self.direct_overlay_failed_this_pool = false;
            self.display.drop_master().map_err(|e| e.to_string())
        }

        /// Reclaim DRM master cleanly after `CmdClaimDrmMaster` succeeds.
        pub fn reclaim_master(&mut self) -> Result<(), String> {
            self.display.reclaim_master().map_err(|e| e.to_string())?;
            if self.dmabuf_ring.is_live() && !self.carplay_slot_raw_fds.is_empty() {
                self.register_direct_overlay_from_ring();
            }
            Ok(())
        }

        /// Synchronously disable `DP-FG` and release all cached KMS overlay FBs/GEM handles
        /// strictly BEFORE releasing or closing any `dmabuf_ring` slot or FD!
        fn clear_direct_overlay_state(&mut self) {
            self.display.clear_direct_overlay_pool();
            self.direct_overlay_pool_ready = false;
            self.direct_overlay_needs_gles_resync = false;
        }

        /// Register the active `800x480` linear `NV12` `dmabuf_ring` pool on `GlDisplay`'s
        /// hardware `DP-FG` atomic overlay plane (no-op when unsupported or non-native geometry).
        fn register_direct_overlay_from_ring(&mut self) {
            self.direct_overlay_pool_ready = false;
            self.direct_overlay_failed_this_pool = false;
            if !self.display.supports_direct_overlay() || self.carplay_slot_raw_fds.is_empty() {
                return;
            }
            let Some(geom) = self.dmabuf_ring.geometry() else {
                return;
            };
            if !is_direct_overlay_geometry_supported(
                geom,
                self.display.width(),
                self.display.height(),
            ) {
                return;
            }
            let slots: Vec<DirectOverlaySlotDesc> = self
                .carplay_slot_raw_fds
                .iter()
                .map(|&dmabuf_fd| DirectOverlaySlotDesc {
                    dmabuf_fd,
                    width: geom.width,
                    height: geom.height,
                    fourcc: DRM_FORMAT_NV12,
                    y_stride: geom.y_stride,
                    u_offset: geom.u_offset,
                    uv_stride: geom.uv_stride,
                })
                .collect();
            match self.display.register_direct_overlay_pool(&slots) {
                Ok(true) => {
                    self.direct_overlay_pool_ready = true;
                    gl_log!(
                        "GREENLIGHT_KODO_DIRECT_OVERLAY_READY: slots={} {}x{} NV12",
                        slots.len(),
                        geom.width,
                        geom.height
                    );
                }
                Ok(false) => {}
                Err(e) => {
                    gl_warn!("GREENLIGHT_KODO_DIRECT_OVERLAY_REG_ERR: {e} (using GLES2 CarPlay)");
                }
            }
        }

        /// Ensure GLES2 `tex_carplay_ext` is bound to the exact slot last displayed by zero-GPU
        /// `DP-FG` direct scanout before any GLES2 render or Kawase blur snapshot.
        fn ensure_gles_carplay_synced(&mut self) {
            if !self.direct_overlay_needs_gles_resync {
                return;
            }
            self.direct_overlay_needs_gles_resync = false;
            let Some((slot_idx, _)) = self.dmabuf_ring.displayed() else {
                return;
            };
            let Some(geometry) = self.dmabuf_ring.geometry() else {
                return;
            };
            let Some(&dmabuf_fd) = self.carplay_slot_raw_fds.get(slot_idx as usize) else {
                return;
            };
            let Some(ref mut importer) = self.dmabuf_importer else {
                return;
            };
            let frame = DmabufFrameDesc {
                dmabuf_fd,
                geometry,
            };
            match importer.bind_frame(self.dmabuf_ring.generation(), &frame, self.tex_carplay_ext) {
                Ok(target) => {
                    self.renderer.set_external_carplay_texture(Some((
                        self.tex_carplay_ext,
                        target.is_external_oes(),
                    )));
                }
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_KODO_DIRECT_OVERLAY_GLES_RESYNC_ERR(slot={slot_idx}): {e}"
                    );
                }
            }
        }

        /// Pre-compile ONLY the single-pass Reverse blit shader when cold-booting or respawning
        /// directly into hardware Reverse (zero Home/mist/Kawase/MSDF compilation stall).
        pub fn warm_reverse_path(&mut self) {
            self.renderer.warm_reverse_path();
        }

        /// Pre-compile ONLY the two tiny Home Frame-1 shaders (`ribbon` + `RGBA8 tex_msdf` + `msdf`)
        /// so cold-boot Frame 1 paints real Kodo Home without compiling heavy `mist`/`composite`/`mercury`.
        pub fn warm_home_fast_path(&mut self) {
            self.renderer.warm_home_fast_path();
        }

        /// Pre-compile ONLY the Wave 22B Sculpted Mazda Crest Boot Veil shaders (`crest_veil`,
        /// `ribbon`, `msdf`) + `384x308` normal map + `RGBA8` MSDF atlas so cold-boot Frame 1
        /// paints pure `#000000` obsidian + traveling point-light Mazda crest + bottom-right
        /// paired device whisper strictly BEFORE `backlight_revealed`!
        pub fn warm_boot_veil_fast_path(&mut self) {
            self.renderer.warm_boot_veil_fast_path();
        }

        /// Destroy any deferred CarPlay DMABUF `EGLImageKHR` handles strictly BEFORE closing their
        /// `OwnedFd`s. Safe to call repeatedly; no-op when empty.
        fn flush_deferred_dmabuf_evicts(&mut self) {
            if self.deferred_dmabuf_evicts.is_empty() {
                return;
            }
            for (old_gen, old_fds) in self.deferred_dmabuf_evicts.drain(..) {
                if let Some(ref mut imp) = self.dmabuf_importer {
                    imp.evict_generation(old_gen);
                }
                drop(old_fds);
            }
        }

        /// Returns `true` strictly once the first decoded CODA960 DMABUF IDR frame has been
        /// successfully bound to `GL_TEXTURE_EXTERNAL_OES`, guaranteeing zero-blink CarPlay
        /// rack-focus attach (`#43`).
        pub fn dmabuf_stream_live(&self) -> bool {
            self.dmabuf_ring.has_bound_frame() && self.dmabuf_importer.is_some()
        }

        pub fn register_dmabufs(
            &mut self,
            info: DmabufRegV2,
            fds: Vec<OwnedFd>,
            ipc: Option<&PacedDmabufClient>,
        ) {
            if self.display.is_flip_pending()
                && let Err(e) = self.display.wait_flip(Duration::from_millis(100))
            {
                gl_warn!("GREENLIGHT_WAIT_FLIP_ERR: phase=register_dmabufs err={e}");
            }
            // CRITICAL ORDER: disable DP-FG & release prior KMS overlay FBs BEFORE releasing
            // prior VPU buffer indices or closing `old_fds`!
            self.clear_direct_overlay_state();
            self.prewarm_nv12_slot0 = None;
            self.nv12_pacer.reset();
            // Reclaim any prior deferred generation before importing a fresh CMA DMABUF pool.
            self.flush_deferred_dmabuf_evicts();
            // Detach external OES binding without wiping any retained Home blur so re-attaching
            // CarPlay after Home/Reverse never flashes black before the first fresh IDR binds!
            self.renderer.set_external_carplay_texture(None);
            let geom = DmabufGeometry::from(info);
            self.carplay_slot_raw_fds = fds.iter().map(AsRawFd::as_raw_fd).collect();
            let slot0_fd = self.carplay_slot_raw_fds.first().copied();
            let tr = self.dmabuf_ring.register(geom, fds);
            if geom.texture_target() == TextureTarget::ExternalOes
                && let Some(dmabuf_fd) = slot0_fd
            {
                self.prewarm_nv12_slot0 = Some((
                    tr.new_generation,
                    DmabufFrameDesc {
                        dmabuf_fd,
                        geometry: geom,
                    },
                ));
            }
            // CRITICAL ORDER: destroy old EGLImages BEFORE dropping `tr.old_fds`!
            if let Some(ref mut imp) = self.dmabuf_importer {
                imp.evict_generation(tr.old_generation);
            }
            if let Some(ipc) = ipc {
                for idx in tr.release_indices {
                    ipc.send_release(idx);
                }
            }
            drop(tr.old_fds);
            self.register_direct_overlay_from_ring();
            gl_log!(
                "GREENLIGHT_KODO_DMABUF_REGISTERED: count={} {}x{} stride={} format={} direct_overlay={}",
                self.dmabuf_ring.slot_count(),
                info.width,
                info.height,
                info.y_stride,
                geom.format_name(),
                self.direct_overlay_pool_ready
            );
        }

        pub fn clear_dmabufs(&mut self, ipc: Option<&PacedDmabufClient>) -> bool {
            if self.display.is_flip_pending()
                && let Err(e) = self.display.wait_flip(Duration::from_millis(100))
            {
                gl_warn!("GREENLIGHT_WAIT_FLIP_ERR: phase=clear_dmabufs err={e}");
            }
            self.clear_direct_overlay_state();
            self.prewarm_nv12_slot0 = None;
            self.nv12_pacer.reset();
            let was_live = self.dmabuf_ring.is_live();
            self.renderer.reset_carplay_to_black();
            self.flush_deferred_dmabuf_evicts();
            self.detach_dmabuf_ring(ipc);
            was_live
        }

        /// Snapshot the active CarPlay frame into the renderer-owned `80x48` Kawase blur FBO
        /// BEFORE closing DMABUF FDs on a transient stream stop (CarPlay -> Home / Reverse while
        /// the session stays connected).
        ///
        /// When `defer_egl_destroy` is `true` (mid-`CarPlay <-> Home` transition), `EGLImageKHR`
        /// destruction and FD closes are deferred off the active transition frames and flushed
        /// cleanly after swap once settled (`cp_w <= 0.001`).
        pub fn clear_dmabufs_preserving_blur(
            &mut self,
            ipc: Option<&PacedDmabufClient>,
            day_w: f32,
            defer_egl_destroy: bool,
        ) -> bool {
            if !self.dmabuf_ring.is_live() {
                return false;
            }
            if self.display.is_flip_pending()
                && let Err(e) = self.display.wait_flip(Duration::from_millis(100))
            {
                gl_warn!("GREENLIGHT_WAIT_FLIP_ERR: phase=clear_dmabufs_preserving_blur err={e}");
            }
            // If DP-FG direct scanout was displaying a newer slot than GLES2, sync `tex_carplay_ext`
            // first so the Home bokeh snapshot captures the exact latest frame!
            self.ensure_gles_carplay_synced();
            self.prewarm_nv12_slot0 = None;
            self.nv12_pacer.reset();
            self.renderer.snapshot_carplay_blur_before_detach(day_w);
            // CRITICAL ORDER: synchronously disable DP-FG & destroy KMS FBs BEFORE releasing
            // buffer slots back to `mzd-vpu` or deferring/closing `OwnedFd`s!
            self.clear_direct_overlay_state();
            self.renderer.set_external_carplay_texture(None);
            if defer_egl_destroy && self.dmabuf_importer.is_some() {
                // Keep pending evicts strictly bounded (<= 1 held generation).
                self.flush_deferred_dmabuf_evicts();
                self.carplay_slot_raw_fds.clear();
                let tr = self.dmabuf_ring.clear();
                if let Some(ipc) = ipc {
                    for idx in tr.release_indices {
                        ipc.send_release(idx);
                    }
                }
                self.deferred_dmabuf_evicts
                    .push((tr.old_generation, tr.old_fds));
            } else {
                self.flush_deferred_dmabuf_evicts();
                self.detach_dmabuf_ring(ipc);
            }
            true
        }

        /// Explicitly wipe CarPlay underlay & retained Home blur back to black on true disconnect.
        pub fn reset_carplay_to_black(&mut self) {
            self.renderer.reset_carplay_to_black();
        }

        fn detach_dmabuf_ring(&mut self, ipc: Option<&PacedDmabufClient>) {
            self.clear_direct_overlay_state();
            self.prewarm_nv12_slot0 = None;
            self.nv12_pacer.reset();
            self.carplay_slot_raw_fds.clear();
            let tr = self.dmabuf_ring.clear();
            // CRITICAL ORDER: destroy EGLImages BEFORE dropping `tr.old_fds`!
            if let Some(ref mut imp) = self.dmabuf_importer {
                imp.clear();
            }
            if let Some(ipc) = ipc {
                for idx in tr.release_indices {
                    ipc.send_release(idx);
                }
            }
            drop(tr.old_fds);
        }

        /// Enqueue a decoded CarPlay DMABUF frame into the bounded depth-2 elastic FIFO, returning
        /// `true` strictly when a 3rd arrival before presentation supersedes and releases the
        /// oldest unpresented frame back to `mzd-vpu`.
        pub fn enqueue_dmabuf_present(
            &mut self,
            present: DmabufPresent,
            ipc: Option<&PacedDmabufClient>,
        ) -> bool {
            if let Some(dropped) = self.dmabuf_ring.enqueue_present(present) {
                if let Some(ipc) = ipc {
                    ipc.send_release(dropped);
                }
                true
            } else {
                false
            }
        }

        /// Flush any stale pre-take DMABUF frames queued in `dmabuf_ring.pending` back to
        /// `mzd-vpu`, keeping the pinned displayed slot untouched so post-IDR reveal gating waits
        /// strictly for a genuinely new post-reclaim `Present`.
        pub fn discard_pending_dmabufs(&mut self, ipc: Option<&PacedDmabufClient>) -> usize {
            super::discard_pending_dmabufs_ring(&mut self.dmabuf_ring, |slot_idx| {
                if let Some(ipc) = ipc {
                    ipc.send_release(slot_idx);
                }
            })
        }

        /// Bind the latest pending CODA960 DMABUF frame to `GL_TEXTURE_EXTERNAL_OES` before rendering.
        /// Two-phase commit: mutates ring ownership ONLY after `bind_frame()` returns `Ok(_)`;
        /// on `Err`, preserves the displayed frame and releases the bad slot immediately.
        ///
        /// Pass `force_bind = true` whenever post-IDR reveal gating is waiting for a fresh CarPlay
        /// frame or `engine.frame().screen == Screen::CarPlay` so a settled native screen's cached
        /// `should_skip_bg_carplay_bind()` never starves the reveal gate or renders a stale slot.
        pub fn bind_pending_dmabuf(
            &mut self,
            ipc: Option<&PacedDmabufClient>,
            force_bind: bool,
        ) -> Option<u32> {
            // Settled Home with a valid frozen bokeh snapshot never samples `tex_carplay_ext`:
            // skip redundant GL DMABUF rebinds while keeping the newest frame queued in `ring`,
            // unless `force_bind` requires the fresh post-IDR slot immediately.
            if super::should_skip_dmabuf_rebind(
                self.dmabuf_ring.has_bound_frame(),
                self.renderer.should_skip_bg_carplay_bind(),
                force_bind,
            ) {
                return None;
            }
            let importer = self.dmabuf_importer.as_mut()?;
            let pending = self.dmabuf_ring.peek_pending()?;
            match importer.bind_frame(pending.generation, &pending.frame, self.tex_carplay_ext) {
                Ok(target) => {
                    self.prewarm_nv12_slot0 = None;
                    self.direct_overlay_needs_gles_resync = false;
                    self.dmabuf_ring.commit_bound(pending.slot_index);
                    self.renderer.set_external_carplay_texture(Some((
                        self.tex_carplay_ext,
                        target.is_external_oes(),
                    )));
                    Some(pending.slot_index)
                }
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_KODO_DMABUF_BIND_ERR(idx={}): {e}",
                        pending.slot_index
                    );
                    if let Some(bad_idx) = self.dmabuf_ring.reject_pending(pending.slot_index)
                        && let Some(ipc) = ipc
                    {
                        ipc.send_release(bad_idx);
                    }
                    None
                }
            }
        }

        /// Returns `true` strictly once the first IPU2 IC `RG16` camera DMABUF frame has been
        /// bound to `GL_TEXTURE_2D` (zero black/garbage frames before first capture arrives).
        pub fn camera_dmabuf_stream_live(&self) -> bool {
            self.camera_dmabuf_ring.has_bound_frame() && self.camera_dmabuf_importer.is_some()
        }

        /// Register an IPU2 IC `RG16` (`DRM_FORMAT_RGB565` 800x480) zero-copy camera DMABUF pool
        /// from L1-bound `/run/mzd/camera.sock`, completely isolated from CarPlay's DMABUF pool.
        pub fn register_camera_dmabufs(
            &mut self,
            info: DmabufRegV2,
            fds: Vec<OwnedFd>,
            cam_ipc: Option<&PacedDmabufClient>,
        ) {
            self.renderer.set_external_reverse_texture(None);
            self.camera_dmabuf_consec_bind_errs = 0;
            let geom = DmabufGeometry::from(info);
            let tr = self.camera_dmabuf_ring.register(geom, fds);
            // CRITICAL ORDER: destroy old EGLImages BEFORE dropping `tr.old_fds`!
            if let Some(ref mut imp) = self.camera_dmabuf_importer {
                imp.evict_generation(tr.old_generation);
            }
            if let Some(ipc) = cam_ipc {
                for idx in tr.release_indices {
                    ipc.send_release(idx);
                }
            }
            drop(tr.old_fds);
            gl_log!(
                "GREENLIGHT_KODO_CAM_DMABUF_REGISTERED: count={} {}x{} stride={} format={}",
                self.camera_dmabuf_ring.slot_count(),
                info.width,
                info.height,
                info.y_stride,
                geom.format_name()
            );
        }

        /// Detach and release all zero-copy camera DMABUF resources and reset Reverse texture
        /// to 1x1 black (FMVSS 111: never leave a stale frame or leaked FD on stop/reconnect).
        pub fn clear_camera_dmabufs(&mut self, cam_ipc: Option<&PacedDmabufClient>) -> bool {
            let was_live = self.camera_dmabuf_ring.is_live();
            self.renderer.reset_reverse_to_black();
            self.camera_dmabuf_consec_bind_errs = 0;
            let tr = self.camera_dmabuf_ring.clear();
            // CRITICAL ORDER: destroy EGLImages BEFORE dropping `tr.old_fds`!
            if let Some(ref mut imp) = self.camera_dmabuf_importer {
                imp.clear();
            }
            if let Some(ipc) = cam_ipc {
                for idx in tr.release_indices {
                    ipc.send_release(idx);
                }
            }
            drop(tr.old_fds);
            was_live
        }

        /// Detach the external Reverse texture back to black and release active camera DMABUF
        /// indices back to `mzd-cam` when Reverse exits or loses lock (keeps DMABUF FDs and
        /// cached `EGLImageKHR` handles warm so re-entry binds in `< 0.05 ms`).
        pub fn release_active_camera_dmabufs(&mut self, cam_ipc: Option<&PacedDmabufClient>) {
            if !self.camera_dmabuf_ring.has_any_tracked() {
                return;
            }
            self.renderer.reset_reverse_to_black();
            let released = self.camera_dmabuf_ring.release_active_buffers();
            if let Some(ipc) = cam_ipc {
                for idx in released {
                    ipc.send_release(idx);
                }
            }
        }

        /// Enqueue a newly captured zero-copy camera DMABUF index (latest-frame-wins).
        pub fn enqueue_camera_dmabuf_present(
            &mut self,
            present: DmabufPresent,
            cam_ipc: Option<&PacedDmabufClient>,
        ) {
            if let Some(dropped) = self.camera_dmabuf_ring.enqueue_present(present)
                && let Some(ipc) = cam_ipc
            {
                ipc.send_release(dropped);
            }
        }

        /// Returns `true` after repeated consecutive EGLImage bind failures so the supervisor can
        /// disconnect `camera.sock` and fall back to read-only `/run/mzd/camera.shm`.
        pub fn camera_dmabuf_permanently_failed(&self) -> bool {
            self.camera_dmabuf_consec_bind_errs >= 4
        }

        /// Bind the latest pending camera DMABUF frame to `GL_TEXTURE_2D` (`RG16`) before rendering.
        pub fn bind_pending_camera_dmabuf(
            &mut self,
            cam_ipc: Option<&PacedDmabufClient>,
        ) -> Option<u32> {
            let importer = self.camera_dmabuf_importer.as_mut()?;
            let pending = self.camera_dmabuf_ring.peek_pending()?;
            match importer.bind_frame(pending.generation, &pending.frame, self.tex_reverse_ext) {
                Ok(target) => {
                    self.camera_dmabuf_consec_bind_errs = 0;
                    self.camera_dmabuf_ring.commit_bound(pending.slot_index);
                    self.renderer.set_external_reverse_texture(Some((
                        self.tex_reverse_ext,
                        target.is_external_oes(),
                    )));
                    Some(pending.slot_index)
                }
                Err(e) => {
                    self.camera_dmabuf_consec_bind_errs =
                        self.camera_dmabuf_consec_bind_errs.saturating_add(1);
                    gl_warn!(
                        "GREENLIGHT_KODO_CAM_DMABUF_BIND_ERR(idx={}): {e}",
                        pending.slot_index
                    );
                    if let Some(bad_idx) =
                        self.camera_dmabuf_ring.reject_pending(pending.slot_index)
                        && let Some(ipc) = cam_ipc
                    {
                        ipc.send_release(bad_idx);
                    }
                    None
                }
            }
        }

        /// Upload a fallback SW-decoded CarPlay BGRA frame when CODA960 DMABUF is inactive.
        pub fn upload_projection_bgra(&mut self, words: &[u32]) {
            self.renderer.set_external_carplay_texture(None);
            self.renderer.upload_carplay_bgra_words(words);
        }

        /// Upload a fallback backup camera BGRA frame via `GL_EXT_texture_format_BGRA8888`.
        pub fn upload_camera_bgra(&mut self, words: &[u32]) {
            self.renderer.set_external_reverse_texture(None);
            self.renderer.upload_reverse_bgra_words(words);
        }

        /// Upload a native 16-bit `RGB565` backup camera frame directly from `/run/mzd/camera.shm`.
        pub fn upload_camera_rgb565(&mut self, width: u32, height: u32, rgb565_bytes: &[u8]) {
            self.renderer.set_external_reverse_texture(None);
            self.renderer
                .upload_reverse_rgb565(width, height, rgb565_bytes);
        }

        /// Clear the Reverse camera texture back to 1x1 pure opaque black in `< 0.05 ms`.
        pub fn clear_camera_to_black(&mut self) {
            self.renderer.reset_reverse_to_black();
        }

        /// Render one Kodo Obsidian v1.3 frame and swap on VSync (or readback into `display.shm`
        /// under `mzd-vm`), releasing BOTH CarPlay (`ipc`) and Reverse Camera (`cam_ipc`)
        /// superseded DMABUFs strictly AFTER swap!
        pub fn render_and_swap_with_camera(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&PacedDmabufClient>,
            cam_ipc: Option<&PacedDmabufClient>,
            map_frame: Option<&greenlight_maps::ViewportFrame>,
        ) -> Result<KodoSwapMetrics, String> {
            self.ensure_gles_carplay_synced();
            let t_ren = Instant::now();
            self.renderer.render_frame_with_map(
                engine,
                self.display.default_framebuffer(),
                map_frame,
            );
            let t_swap = Instant::now();
            let render_us = t_swap.duration_since(t_ren).as_micros() as u64;
            let st = self.renderer.last_stats();
            let telem = self.display.swap_buffers().map_err(|e| e.to_string())?;
            let swap_us = t_swap.elapsed().as_micros() as u64;
            self.finish_swapped_frame(engine, rev_hw, ipc, cam_ipc, render_us, swap_us, st);
            Ok(KodoSwapMetrics {
                telem,
                render_us,
                swap_us,
                kawase_ran: st.kawase_ran,
                stats: st,
            })
        }

        /// Render one Kodo frame and submit a non-blocking `drmModePageFlip` (`begin_flip()`)
        /// without sleeping on VSync. Callers must poll [`Self::drm_fd`] and complete the flip via
        /// [`Self::poll_pending_flip`] or [`Self::wait_pending_flip`] so superseded DMABUFs are
        /// released strictly AFTER kernel VSync latch.
        pub fn render_and_begin_flip_with_camera(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&PacedDmabufClient>,
            cam_ipc: Option<&PacedDmabufClient>,
            map_frame: Option<&greenlight_maps::ViewportFrame>,
        ) -> Result<KodoFlipSubmit, String> {
            self.ensure_gles_carplay_synced();
            let t_ren = Instant::now();
            self.renderer.render_frame_with_map(
                engine,
                self.display.default_framebuffer(),
                map_frame,
            );
            let t_swap = Instant::now();
            let render_us = t_swap.duration_since(t_ren).as_micros() as u64;
            let st = self.renderer.last_stats();
            match self.display.begin_flip().map_err(|e| e.to_string())? {
                FlipSubmission::Completed(telem) => {
                    let swap_us = t_swap.elapsed().as_micros() as u64;
                    self.finish_swapped_frame(engine, rev_hw, ipc, cam_ipc, render_us, swap_us, st);
                    Ok(KodoFlipSubmit::Completed(KodoSwapMetrics {
                        telem,
                        render_us,
                        swap_us,
                        kawase_ran: st.kawase_ran,
                        stats: st,
                    }))
                }
                FlipSubmission::Pending => Ok(KodoFlipSubmit::Pending(PendingKodoFlip {
                    render_us,
                    submit_t0: t_swap,
                    kawase_ran: st.kawase_ran,
                    stats: st,
                })),
            }
        }

        /// Submit a zero-GPU asynchronous atomic `DP-FG` overlay flip for the latest pending
        /// CODA960 `NV12` CarPlay DMABUF slot, bypassing Vivante GC2000 & EGL completely.
        ///
        /// Two-phase commit:
        /// - Commits `dmabuf_ring` ownership ONLY after `begin_direct_overlay_flip()` returns `Ok`;
        ///   prior displayed slot stays pinned until `poll_pending_flip()` / `wait_pending_flip()`
        ///   confirms VSync completion (CODA960 never overwrites a live `DP-FG` scanout buffer!).
        /// - On `Err`, leaves `dmabuf_ring` untouched, disables `DP-FG` cleanly, latches
        ///   `direct_overlay_failed_this_pool = true`, and returns `Err` so the caller falls back
        ///   to GLES2 on this exact same frame.
        pub fn begin_direct_overlay_carplay_flip(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&PacedDmabufClient>,
            cam_ipc: Option<&PacedDmabufClient>,
        ) -> Result<Option<(u32, KodoFlipSubmit)>, String> {
            if !self.is_direct_overlay_carplay_ready() {
                return Ok(None);
            }
            let Some(pending) = self.dmabuf_ring.peek_pending() else {
                return Ok(None);
            };
            let slot_idx = pending.slot_index as usize;
            if slot_idx >= self.carplay_slot_raw_fds.len() {
                return Ok(None);
            }
            let t_swap = Instant::now();
            match self.display.begin_direct_overlay_flip(slot_idx) {
                Ok(FlipSubmission::Completed(telem)) => {
                    self.prewarm_nv12_slot0 = None;
                    self.dmabuf_ring.commit_bound(pending.slot_index);
                    self.direct_overlay_needs_gles_resync = true;
                    let swap_us = t_swap.elapsed().as_micros() as u64;
                    let st = FrameDrawStats::default();
                    self.finish_swapped_frame(engine, rev_hw, ipc, cam_ipc, 0, swap_us, st);
                    Ok(Some((
                        pending.slot_index,
                        KodoFlipSubmit::Completed(KodoSwapMetrics {
                            telem,
                            render_us: 0,
                            swap_us,
                            kawase_ran: false,
                            stats: st,
                        }),
                    )))
                }
                Ok(FlipSubmission::Pending) => {
                    self.prewarm_nv12_slot0 = None;
                    self.dmabuf_ring.commit_bound(pending.slot_index);
                    self.direct_overlay_needs_gles_resync = true;
                    Ok(Some((
                        pending.slot_index,
                        KodoFlipSubmit::Pending(PendingKodoFlip {
                            render_us: 0,
                            submit_t0: t_swap,
                            kawase_ran: false,
                            stats: FrameDrawStats::default(),
                        }),
                    )))
                }
                Err(e) => {
                    gl_warn!(
                        "GREENLIGHT_KODO_DIRECT_OVERLAY_FLIP_ERR(slot={slot_idx}): {e} (falling back to GLES2)"
                    );
                    self.clear_direct_overlay_state();
                    self.direct_overlay_failed_this_pool = true;
                    Err(e.to_string())
                }
            }
        }

        /// Non-blocking completion check for an in-flight [`PendingKodoFlip`].
        /// Releases superseded CarPlay & Camera DMABUFs strictly once kernel VSync completes.
        pub fn poll_pending_flip(
            &mut self,
            pending: PendingKodoFlip,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&PacedDmabufClient>,
            cam_ipc: Option<&PacedDmabufClient>,
        ) -> Result<Option<KodoSwapMetrics>, String> {
            let Some(telem) = self.display.poll_flip().map_err(|e| e.to_string())? else {
                return Ok(None);
            };
            let swap_us = pending.submit_t0.elapsed().as_micros() as u64;
            self.finish_swapped_frame(
                engine,
                rev_hw,
                ipc,
                cam_ipc,
                pending.render_us,
                swap_us,
                pending.stats,
            );
            Ok(Some(KodoSwapMetrics {
                telem,
                render_us: pending.render_us,
                swap_us,
                kawase_ran: pending.kawase_ran,
                stats: pending.stats,
            }))
        }

        /// Bounded blocking completion wait for an in-flight [`PendingKodoFlip`] (used before DRM
        /// master yield, DMABUF pool teardown/re-registration, mode switch out of demand-driven
        /// CarPlay, or clean exit).
        pub fn wait_pending_flip(
            &mut self,
            pending: PendingKodoFlip,
            timeout: Duration,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&PacedDmabufClient>,
            cam_ipc: Option<&PacedDmabufClient>,
        ) -> Result<Option<KodoSwapMetrics>, String> {
            let Some(telem) = self.display.wait_flip(timeout).map_err(|e| e.to_string())? else {
                return Ok(None);
            };
            let swap_us = pending.submit_t0.elapsed().as_micros() as u64;
            self.finish_swapped_frame(
                engine,
                rev_hw,
                ipc,
                cam_ipc,
                pending.render_us,
                swap_us,
                pending.stats,
            );
            Ok(Some(KodoSwapMetrics {
                telem,
                render_us: pending.render_us,
                swap_us,
                kawase_ran: pending.kawase_ran,
                stats: pending.stats,
            }))
        }

        #[allow(clippy::too_many_arguments)]
        fn finish_swapped_frame(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&PacedDmabufClient>,
            cam_ipc: Option<&PacedDmabufClient>,
            render_us: u64,
            swap_us: u64,
            st: FrameDrawStats,
        ) {
            if self.profile_init && self.profile_frames_logged < 3 {
                let ren_ms = render_us as f64 / 1000.0;
                let swap_ms = swap_us as f64 / 1000.0;
                gl_log!(
                    "KODO_PROFILE_FRAME[{}]: render={ren_ms:.2}ms swap={swap_ms:.2}ms draws={} rib_v={} txt_v={} kawase={} rev={rev_hw}",
                    self.profile_frames_logged,
                    st.draw_calls,
                    st.ribbon_verts,
                    st.text_verts,
                    st.kawase_ran
                );
                self.profile_frames_logged += 1;
            }

            let (retired, count) = self.dmabuf_ring.on_post_vsync_swap();
            if let Some(ipc) = ipc {
                for &released_idx in &retired[..count] {
                    ipc.send_release(released_idx);
                }
            }
            let (cam_retired, cam_count) = self.camera_dmabuf_ring.on_post_vsync_swap();
            if let Some(cam_ipc) = cam_ipc {
                for &released_idx in &cam_retired[..cam_count] {
                    cam_ipc.send_release(released_idx);
                }
            }
            self.frames_swapped = self.frames_swapped.saturating_add(1);
            if self.renderer.is_all_warmed() {
                self.post_warm_frames = self.post_warm_frames.saturating_add(1);
            }
            let frame = engine.frame();
            // Flush any deferred CarPlay DMABUF `eglDestroyImageKHR` + FD closes strictly once
            // `CarPlay <-> Home` transition has settled (never stalls a transition frame!).
            if !self.deferred_dmabuf_evicts.is_empty()
                && frame.cp_w <= 0.001
                && frame.cp_unblur <= 0.001
                && frame.cp_enter_from.is_none()
            {
                self.flush_deferred_dmabuf_evicts();
            }
            // Incrementally warm 1 deferred shader/FBO/VBO-slot/1x1-predraw per settled idle Home
            // frame, Door-Open Pre-Wake stealth-dark frame (`!awake && wake <= 0.001`), or settled
            // direct-blit CarPlay frame, then warm Mesa `etnaviv` NV12 shader variants as soon as
            // CODA960 registers its prewarmed NV12 pool (or once live CarPlay binds).
            let settled_home_idle = frame.wake >= 0.999 && frame.cp_w <= 0.001;
            let settled_stealth_dark = !frame.awake && frame.wake <= 0.001 && frame.cp_w <= 0.001;
            let settled_direct_cp = frame.screen == Screen::CarPlay
                && frame.cp_unblur >= 0.999
                && self.dmabuf_ring.has_bound_frame()
                && self.frames_swapped >= 4;
            // Wave 25: Unblock `GREENLIGHT_KODO_WARMED` during steady cold-boot Reverse once
            // live camera (or SignalUnavailable) has been steady on screen for >= 0.5 s (`30`
            // swaps), paced to every 2nd frame (`% 2 == 0`) so FMVSS 111 Frame-1 (< 20 ms) and
            // 60 Hz Reverse camera smoothness stay completely untouched!
            let settled_reverse_idle = rev_hw
                && frame.screen == Screen::Reverse
                && frame.awake
                && frame.wake >= 0.999
                && frame.reverse_exit_phase == ReverseExitPhase::Idle
                && ((frame.camera_signal_live && frame.reverse_video_alpha >= 0.999)
                    || frame.reverse_signal_unavailable)
                && self.frames_swapped >= 30
                && self.frames_swapped.is_multiple_of(2);
            if (!rev_hw && self.frames_swapped >= 2) || settled_reverse_idle {
                if !self.renderer.is_all_warmed()
                    && (settled_home_idle
                        || settled_direct_cp
                        || settled_stealth_dark
                        || settled_reverse_idle)
                {
                    self.renderer.warm_next_deferred();
                } else if !self.renderer.are_external_nv12_variants_warmed()
                    && self.renderer.is_deferred_warm_allowed()
                {
                    if settled_direct_cp {
                        if self.nv12_pacer.next_action(None, false)
                            == Nv12PrewarmAction::WarmNextVariant
                        {
                            self.renderer.warm_next_external_nv12_variant();
                        }
                    } else if (settled_home_idle || settled_stealth_dark || settled_reverse_idle)
                        && !self.dmabuf_ring.has_bound_frame()
                        && let Some((pool_gen, frame_desc)) = self.prewarm_nv12_slot0
                        && self.dmabuf_ring.is_live()
                        && self.dmabuf_ring.generation() == pool_gen
                    {
                        self.warm_next_registered_nv12_slot0(
                            pool_gen,
                            &frame_desc,
                            settled_stealth_dark,
                        );
                    }
                }
            }
        }

        /// Stagger prewarmed CODA960 NV12 slot-0 `EGLImageKHR` import and individual 1x1-pixel
        /// external-OES ISA pre-warm steps strictly across separate calm frames (`BindSlot0Only`
        /// -> `UNBLUR_EXT` -> `REVERSE_EXT` -> `KAWASE_EXT`, paced by `nv12_pacer` while awake so
        /// Home's animated radio waves stay smooth, and 0 cooldown during stealth dark Pre-Wake!).
        fn warm_next_registered_nv12_slot0(
            &mut self,
            pool_gen: u64,
            frame_desc: &DmabufFrameDesc,
            stealth_dark: bool,
        ) {
            let Some(ref mut importer) = self.dmabuf_importer else {
                self.prewarm_nv12_slot0 = None;
                self.nv12_pacer.reset();
                return;
            };
            match self.nv12_pacer.next_action(Some(pool_gen), stealth_dark) {
                Nv12PrewarmAction::Idle => {}
                Nv12PrewarmAction::BindSlot0Only => {
                    match importer.bind_frame(pool_gen, frame_desc, self.tex_carplay_ext) {
                        Ok(target) if target.is_external_oes() => {}
                        Ok(_) => {
                            self.prewarm_nv12_slot0 = None;
                            self.nv12_pacer.reset();
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_KODO_NV12_PREWARM_ERR: {e}");
                            self.prewarm_nv12_slot0 = None;
                            self.nv12_pacer.reset();
                        }
                    }
                }
                Nv12PrewarmAction::WarmNextVariant => {
                    match importer.bind_frame(pool_gen, frame_desc, self.tex_carplay_ext) {
                        Ok(target) if target.is_external_oes() => {
                            let _ = self
                                .renderer
                                .warm_next_external_nv12_variant_with_tex(self.tex_carplay_ext);
                            if self.renderer.are_external_nv12_variants_warmed() {
                                self.prewarm_nv12_slot0 = None;
                            }
                        }
                        Ok(_) => {
                            self.prewarm_nv12_slot0 = None;
                            self.nv12_pacer.reset();
                        }
                        Err(e) => {
                            gl_warn!("GREENLIGHT_KODO_NV12_PREWARM_ERR: {e}");
                            self.prewarm_nv12_slot0 = None;
                            self.nv12_pacer.reset();
                        }
                    }
                }
            }
        }
    }

    impl Drop for KodoGlesHost {
        fn drop(&mut self) {
            if self.display.is_flip_pending()
                && let Err(e) = self.display.wait_flip(Duration::from_millis(100))
            {
                gl_warn!("GREENLIGHT_WAIT_FLIP_ERR: phase=drop err={e}");
            }
            // Synchronously disable DP-FG & destroy KMS overlay FBs strictly BEFORE dropping
            // `dmabuf_ring` `OwnedFd`s or tearing down `display`!
            self.clear_direct_overlay_state();
            self.carplay_slot_raw_fds.clear();
            self.prewarm_nv12_slot0 = None;
            self.nv12_pacer.reset();
            self.renderer.set_external_carplay_texture(None);
            self.renderer.set_external_reverse_texture(None);
            // Destroy deferred EGLImages strictly BEFORE dropping their OwnedFds and BEFORE eglTerminate!
            self.flush_deferred_dmabuf_evicts();
            if let Some(ref mut imp) = self.dmabuf_importer {
                imp.clear();
            }
            if let Some(ref mut imp) = self.camera_dmabuf_importer {
                imp.clear();
            }
            self.camera_dmabuf_consec_bind_errs = 0;
            if self.tex_carplay_ext != 0 {
                unsafe {
                    (self.renderer.gl().delete_textures)(1, &self.tex_carplay_ext);
                }
                self.tex_carplay_ext = 0;
            }
            if self.tex_reverse_ext != 0 {
                unsafe {
                    (self.renderer.gl().delete_textures)(1, &self.tex_reverse_ext);
                }
                self.tex_reverse_ext = 0;
            }
            // Destroy EGLImages above strictly BEFORE clearing `OwnedFd`-backed rings!
            let _ = self.dmabuf_ring.clear();
            let _ = self.camera_dmabuf_ring.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn apply_daemon_view_maps_bench_e2e_views_onto_kodo() {
        let mut eng = KodoEngine::new_live();
        eng.step(1.0 / 60.0, 0.1);
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::Display), 0.2);
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert_eq!(eng.frame().set_cat_idx, CAT_DISPLAY);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::CarPlay, 0.3);
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Navigation, 0.35);
        assert_eq!(eng.frame().screen, Screen::Maps);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Home(HomeTile::Entertainment), 0.4);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, HOME_STOP_FM);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Home(HomeTile::Navigation), 0.45);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, HOME_STOP_MAPS);

        apply_radio_mode_to_kodo(&mut eng, true, 0.5);
        assert_eq!(eng.frame().screen, Screen::Fm);
        assert_eq!(eng.frame().audio_source, AudioSource::Fm);
    }

    #[test]
    fn apply_daemon_view_never_hangs_during_hw_reverse_and_guards_settings_zone() {
        let mut eng = KodoEngine::new_live();
        eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.1);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        assert_eq!(eng.frame().home_idx, 0);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Home(HomeTile::Settings), 0.2);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        assert_eq!(eng.frame().home_idx, 0);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::System), 0.3);
        assert_eq!(eng.frame().screen, Screen::Reverse);

        eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 0.4);
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::System), 0.5);
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert_eq!(eng.frame().set_cat_idx, CAT_SYSTEM);
    }

    #[test]
    fn kodo_frame_maps_cleanly_to_cpu_fallback_views_and_reverse_wins() {
        let mut eng = KodoEngine::new_live();
        eng.step(1.0 / 60.0, 0.1);
        assert_eq!(
            kodo_frame_to_active_view(&eng, false),
            ActiveView::Home(HomeTile::CarPlay)
        );
        assert_eq!(
            kodo_frame_to_active_view(&eng, true),
            ActiveView::BackupCamera
        );

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Entertainment, 0.2);
        assert_eq!(
            kodo_frame_to_active_view(&eng, false),
            ActiveView::Entertainment
        );
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Navigation, 0.3);
        assert_eq!(
            kodo_frame_to_active_view(&eng, false),
            ActiveView::Navigation
        );
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::Display), 0.4);
        assert_eq!(
            kodo_frame_to_active_view(&eng, false),
            ActiveView::Settings(SettingsTab::Display)
        );
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::System), 0.5);
        assert_eq!(
            kodo_frame_to_active_view(&eng, false),
            ActiveView::Settings(SettingsTab::System)
        );
    }

    #[test]
    fn kodo_engine_new_live_clears_all_demo_defaults() {
        let eng = KodoEngine::new_live();
        assert!(!eng.frame().carplay_live);
        assert_eq!(eng.frame().cp_bg_vis, 0.0);
        assert_eq!(eng.frame().steer_deg, 0.0);
        assert!(!eng.frame().usb_playing);
        assert_eq!(eng.frame().outside_temp_f, None);
    }

    #[test]
    fn mzd_dmabuf_egl_slot_ring_integrates_skip_bg_bind_without_starvation() {
        use mzd_dmabuf_egl::{DmabufGeometry, DmabufSlotRing};
        use mzd_protocol::DmabufPresent;
        use mzd_protocol::dmabuf::DMABUF_CMD_PRESENT;
        use std::fs::File;
        use std::os::fd::OwnedFd;

        let mut ring = DmabufSlotRing::new();
        let fds: Vec<OwnedFd> = (0..8)
            .map(|_| File::open("/dev/null").unwrap().into())
            .collect();
        let geom = DmabufGeometry::nv12(800, 480, 800, 800 * 480, 800);
        let tr = ring.register(geom, fds);
        assert!(tr.old_fds.is_empty());
        assert!(!ring.has_bound_frame());

        // Bind first IDR (slot 0)
        assert_eq!(
            ring.enqueue_present(DmabufPresent {
                cmd: DMABUF_CMD_PRESENT,
                buf_idx: 0,
                seq: 1,
                fps_x10: 600,
                meta_word: 0,
            }),
            None
        );
        let p0 = ring.peek_pending().unwrap();
        assert_eq!(p0.slot_index, 0);
        ring.commit_bound(0);
        assert!(ring.has_bound_frame());

        // Settled Home with frozen bokeh skips redundant rebinds when `force_bind == false`,
        // but MUST bind immediately when `force_bind == true` (e.g., `AwaitingPostIdrReveal` or
        // Frame 0 of `Screen::CarPlay` before `renderer.render()` clears `skip_bg_cp_bind`).
        assert!(should_skip_dmabuf_rebind(
            ring.has_bound_frame(),
            true,
            false
        ));
        assert!(!should_skip_dmabuf_rebind(
            ring.has_bound_frame(),
            true,
            true
        ));
        assert!(!should_skip_dmabuf_rebind(false, true, false));
        assert!(!should_skip_dmabuf_rebind(
            ring.has_bound_frame(),
            false,
            false
        ));

        // Settled Home skips bind while draining 20 incoming background CarPlay frames:
        // every superseded pending frame must release immediately (zero CODA960 starvation).
        let mut released_count = 0usize;
        for step in 1u32..=20 {
            let buf_idx = 1 + (step % 7);
            if let Some(dropped) = ring.enqueue_present(DmabufPresent {
                cmd: DMABUF_CMD_PRESENT,
                buf_idx,
                seq: step + 1,
                fps_x10: 600,
                meta_word: 0,
            }) {
                assert_ne!(dropped, 0, "pinned displayed slot 0 must never be dropped");
                released_count += 1;
            }
        }
        assert_eq!(released_count, 19);

        // Resuming CarPlay binds the latest frame (slot 7) and retires slot 0 on post-VSYNC swap.
        let latest = ring.peek_pending().unwrap();
        assert_eq!(latest.slot_index, 7);
        ring.commit_bound(latest.slot_index);
        let (retired, n) = ring.on_post_vsync_swap();
        assert_eq!(&retired[..n], &[0]);
    }

    #[test]
    fn discard_pending_dmabufs_flushes_pre_take_queue_without_disturbing_displayed_slot() {
        use mzd_dmabuf_egl::{DmabufGeometry, DmabufSlotRing};
        use mzd_protocol::DmabufPresent;
        use mzd_protocol::dmabuf::DMABUF_CMD_PRESENT;
        use std::fs::File;
        use std::os::fd::OwnedFd;

        // Exercise the exact CarPlay depth-2 elastic FIFO configuration used on real silicon.
        let mut ring = DmabufSlotRing::with_max_pending(2);
        let fds: Vec<OwnedFd> = (0..8)
            .map(|_| File::open("/dev/null").unwrap().into())
            .collect();
        let geom = DmabufGeometry::nv12(800, 480, 800, 800 * 480, 800);
        assert!(ring.register(geom, fds).old_fds.is_empty());

        // Bind displayed pre-take slot 0.
        assert_eq!(
            ring.enqueue_present(DmabufPresent {
                cmd: DMABUF_CMD_PRESENT,
                buf_idx: 0,
                seq: 1,
                fps_x10: 600,
                meta_word: 0,
            }),
            None
        );
        ring.commit_bound(0);
        assert!(ring.has_bound_frame());

        // Simulate 20 skipped background frames arriving during `AwayCounting` while settled on
        // native Home (`should_skip_bg_carplay_bind() == true`), leaving 2 stale pre-take slots
        // queued in `ring.pending`.
        for step in 1u32..=20 {
            let buf_idx = 1 + (step % 7);
            let _ = ring.enqueue_present(DmabufPresent {
                cmd: DMABUF_CMD_PRESENT,
                buf_idx,
                seq: step + 1,
                fps_x10: 600,
                meta_word: 0,
            });
        }
        assert!(ring.peek_pending().is_some());

        // Arming `AwaitingPostIdrReveal` flushes every stale pre-take slot cleanly back to
        // `mzd-vpu` while preserving the pinned displayed slot (slot 0) untouched.
        let mut released = Vec::new();
        let discarded = discard_pending_dmabufs_ring(&mut ring, |idx| released.push(idx));
        assert_eq!(discarded, 2);
        assert_eq!(released.len(), 2);
        assert!(
            !released.contains(&0),
            "pinned displayed slot 0 must never be released"
        );
        assert!(ring.has_bound_frame());
        assert!(ring.peek_pending().is_none());

        // Only a genuinely new post-reclaim `Present` (slot 3) is queued and bound afterwards.
        assert_eq!(
            ring.enqueue_present(DmabufPresent {
                cmd: DMABUF_CMD_PRESENT,
                buf_idx: 3,
                seq: 22,
                fps_x10: 600,
                meta_word: 0,
            }),
            None
        );
        let fresh = ring.peek_pending().expect("fresh post-IDR frame pending");
        assert_eq!(fresh.slot_index, 3);
        ring.commit_bound(3);
        let (retired, n) = ring.on_post_vsync_swap();
        assert_eq!(&retired[..n], &[0]);
    }

    #[test]
    fn wave14_nv12_prewarm_pacer_staggers_bind_and_variants_awake_and_zero_cooldown_stealth_dark() {
        use linux_gles::{Nv12PrewarmAction, Nv12PrewarmPacer};

        let mut pacer = Nv12PrewarmPacer::default();
        // Awake mode: Step 0 is strictly `BindSlot0Only` on its own frame, followed by 4 `Idle`
        // frames before each of the 3 NV12 ISA variants (never stacking bind + compile!).
        assert_eq!(
            pacer.next_action(Some(7), false),
            Nv12PrewarmAction::BindSlot0Only
        );
        for _ in 0..4 {
            assert_eq!(pacer.next_action(Some(7), false), Nv12PrewarmAction::Idle);
        }
        assert_eq!(
            pacer.next_action(Some(7), false),
            Nv12PrewarmAction::WarmNextVariant
        );
        for _ in 0..4 {
            assert_eq!(pacer.next_action(Some(7), false), Nv12PrewarmAction::Idle);
        }
        assert_eq!(
            pacer.next_action(Some(7), false),
            Nv12PrewarmAction::WarmNextVariant
        );

        // Stealth dark Pre-Wake (`stealth_dark == true`): zero cooldown so all 4 dark frames warm immediately.
        pacer.reset();
        assert_eq!(
            pacer.next_action(Some(9), true),
            Nv12PrewarmAction::BindSlot0Only
        );
        assert_eq!(
            pacer.next_action(Some(9), true),
            Nv12PrewarmAction::WarmNextVariant
        );
        assert_eq!(
            pacer.next_action(Some(9), true),
            Nv12PrewarmAction::WarmNextVariant
        );
        assert_eq!(
            pacer.next_action(Some(9), true),
            Nv12PrewarmAction::WarmNextVariant
        );
    }

    #[test]
    fn wave16b_paced_dmabuf_client_exposes_raw_fd_and_clears_on_eof() {
        let dir = std::env::temp_dir().join(format!("gl-w16b-dmabuf-fd-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let sock_path = dir.join("video.sock");

        let mut client = PacedDmabufClient::new(sock_path.clone());
        assert!(!client.is_connected());
        assert!(client.raw_fd().is_none());

        #[cfg(target_os = "linux")]
        let (lfd, cfd) = {
            use std::mem::{size_of, zeroed};
            let s = unsafe {
                libc::socket(
                    libc::AF_UNIX,
                    libc::SOCK_SEQPACKET | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                    0,
                )
            };
            assert!(s >= 0);
            let mut addr: libc::sockaddr_un = unsafe { zeroed() };
            addr.sun_family = libc::AF_UNIX as libc::sa_family_t;
            let bytes = sock_path.as_os_str().as_encoded_bytes();
            for (i, &b) in bytes.iter().enumerate() {
                addr.sun_path[i] = b as libc::c_char;
            }
            assert_eq!(
                unsafe {
                    libc::bind(
                        s,
                        &addr as *const libc::sockaddr_un as *const libc::sockaddr,
                        size_of::<libc::sockaddr_un>() as libc::socklen_t,
                    )
                },
                0
            );
            assert_eq!(unsafe { libc::listen(s, 2) }, 0);
            client = PacedDmabufClient::new(sock_path.clone());
            let accepted = unsafe { libc::accept(s, std::ptr::null_mut(), std::ptr::null_mut()) };
            (s, accepted)
        };
        #[cfg(not(target_os = "linux"))]
        let (_listener, _peer) = {
            let l = std::os::unix::net::UnixListener::bind(&sock_path).unwrap();
            client = PacedDmabufClient::new(sock_path.clone());
            let p = l.accept().unwrap().0;
            (l, p)
        };

        assert!(client.is_connected());
        assert!(client.raw_fd().is_some_and(|fd| fd >= 0));

        #[cfg(target_os = "linux")]
        unsafe {
            if cfd >= 0 {
                libc::close(cfd);
            }
            libc::close(lfd);
        }
        #[cfg(not(target_os = "linux"))]
        {
            drop(_peer);
            drop(_listener);
        }

        let ev = client.try_recv();
        assert!(matches!(ev, Some(DmabufIpcEvent::Stopped)));
        assert!(!client.is_connected());
        assert!(client.raw_fd().is_none());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave16b_nonblocking_flip_dmabuf_ring_defers_bind_while_flip_pending_and_releases_post_vsync()
    {
        use mzd_dmabuf_egl::{DmabufGeometry, DmabufSlotRing};
        use mzd_protocol::DmabufPresent;
        use mzd_protocol::dmabuf::DMABUF_CMD_PRESENT;
        use std::fs::File;
        use std::os::fd::OwnedFd;

        let mut ring = DmabufSlotRing::new();
        let fds: Vec<OwnedFd> = (0..4)
            .map(|_| File::open("/dev/null").unwrap().into())
            .collect();
        let geom = DmabufGeometry::nv12(800, 480, 800, 800 * 480, 800);
        let _ = ring.register(geom, fds);

        // 1. Frame 0 arrives, binds, and completes initial flip on VSync.
        let mk = |idx: u32, seq: u32| DmabufPresent {
            cmd: DMABUF_CMD_PRESENT,
            buf_idx: idx,
            seq,
            fps_x10: 600,
            meta_word: 0,
        };
        assert_eq!(ring.enqueue_present(mk(0, 1)), None);
        ring.commit_bound(0);
        let (_, n0) = ring.on_post_vsync_swap();
        assert_eq!(n0, 0);

        // 2. Frame 1 arrives -> binds -> non-blocking begin_flip() submitted (flip_pending = true).
        //    While flip_pending is true, Frame 2 & Frame 3 arrive on video.sock:
        //    - Frame 2 is queued in `pending`, then superseded & immediately released when Frame 3 arrives.
        //    - Slot 0 & Slot 1 stay pinned until `poll_flip()` confirms VSync!
        assert_eq!(ring.enqueue_present(mk(1, 2)), None);
        ring.commit_bound(1);
        assert_eq!(ring.enqueue_present(mk(2, 3)), None);
        assert_eq!(ring.enqueue_present(mk(3, 4)), Some(2));
        assert_eq!(ring.peek_pending().map(|p| p.slot_index), Some(3));

        // 3. `poll_flip()` completes Frame 1's VSync -> releases superseded Slot 0 cleanly!
        let (retired1, n1) = ring.on_post_vsync_swap();
        assert_eq!(&retired1[..n1], &[0]);

        // 4. Now `!is_flip_pending()` -> Frame 3 binds immediately and retires Slot 1 on next VSync!
        assert_eq!(ring.peek_pending().map(|p| p.slot_index), Some(3));
        ring.commit_bound(3);
        let (retired2, n2) = ring.on_post_vsync_swap();
        assert_eq!(&retired2[..n2], &[1]);
    }

    #[test]
    fn wave19c_direct_overlay_geometry_requires_native_nv12_full_crop() {
        use linux_gles::is_direct_overlay_geometry_supported;
        use mzd_dmabuf_egl::{CropRect, DmabufGeometry};

        let nv12_native = DmabufGeometry::nv12(800, 480, 800, 800 * 480, 800);
        assert!(is_direct_overlay_geometry_supported(nv12_native, 800, 480));

        // Zeroed crop (legacy V1/unset crop) is accepted as full frame.
        let mut zero_crop = nv12_native;
        zero_crop.crop = CropRect::default();
        assert!(is_direct_overlay_geometry_supported(zero_crop, 800, 480));

        // Sub-cropped stream falls back to GLES2 scaling.
        let mut sub_crop = nv12_native;
        sub_crop.crop = CropRect {
            x: 8,
            y: 0,
            width: 784,
            height: 480,
        };
        assert!(!is_direct_overlay_geometry_supported(sub_crop, 800, 480));

        // Non-native resolution or non-NV12 pixel format (e.g. RG16 camera) falls back to GLES2.
        let nv12_scaled = DmabufGeometry::nv12(1280, 720, 1280, 1280 * 720, 1280);
        assert!(!is_direct_overlay_geometry_supported(nv12_scaled, 800, 480));
        let rg16 = DmabufGeometry::rgb565(800, 480, 1600);
        assert!(!is_direct_overlay_geometry_supported(rg16, 800, 480));
    }

    #[test]
    fn wave23e_carplay_ring_uses_depth2_fifo_while_camera_stays_depth1() {
        use linux_gles::{
            CARPLAY_DMABUF_MAX_PENDING, new_camera_dmabuf_ring, new_carplay_dmabuf_ring,
        };
        use mzd_dmabuf_egl::{DmabufGeometry, MAX_PENDING_DMABUFS};
        use mzd_protocol::DmabufPresent;
        use mzd_protocol::dmabuf::DMABUF_CMD_PRESENT;
        use std::fs::File;
        use std::os::fd::OwnedFd;

        let mk = |idx: u32, seq: u32| DmabufPresent {
            cmd: DMABUF_CMD_PRESENT,
            buf_idx: idx,
            seq,
            fps_x10: 600,
            meta_word: 0,
        };

        // 1. CarPlay ring: bounded depth-2 elastic FIFO (`max_pending() == 2`).
        let mut cp_ring = new_carplay_dmabuf_ring();
        assert_eq!(CARPLAY_DMABUF_MAX_PENDING, 2);
        assert_eq!(CARPLAY_DMABUF_MAX_PENDING, MAX_PENDING_DMABUFS);
        assert_eq!(cp_ring.max_pending(), 2);

        let cp_fds: Vec<OwnedFd> = (0..8)
            .map(|_| File::open("/dev/null").unwrap().into())
            .collect();
        let nv12 = DmabufGeometry::nv12(800, 480, 800, 800 * 480, 800);
        let _ = cp_ring.register(nv12, cp_fds);
        assert_eq!(cp_ring.max_pending(), 2);

        // Initial IDR (slot 0) binds and displays.
        assert_eq!(cp_ring.enqueue_present(mk(0, 1)), None);
        cp_ring.commit_bound(0);
        let (_, n0) = cp_ring.on_post_vsync_swap();
        assert_eq!(n0, 0);

        // 2-frame `< 4 ms` Wi-Fi burst (slot 1, slot 2) arrives during one VSync window:
        // ZERO drops! Both queue in FIFO order `[1, 2]`.
        assert_eq!(cp_ring.enqueue_present(mk(1, 2)), None);
        assert_eq!(cp_ring.enqueue_present(mk(2, 3)), None);
        assert_eq!(cp_ring.pending_len(), 2);
        assert_eq!(cp_ring.peek_pending().map(|p| p.slot_index), Some(1));

        // 3rd arrival (slot 3) before presentation drops strictly the oldest pending slot (1)
        // and preserves FIFO `[2, 3]` (never dropping displayed slot 0!).
        assert_eq!(cp_ring.enqueue_present(mk(3, 4)), Some(1));
        assert_eq!(cp_ring.pending_len(), 2);
        assert_eq!(cp_ring.peek_pending().map(|p| p.slot_index), Some(2));

        // Consecutive VSync presentations drain FIFO `[2 -> 3]` with clean post-VSync retirement:
        cp_ring.commit_bound(2);
        assert_eq!(cp_ring.pending_len(), 1);
        assert_eq!(cp_ring.peek_pending().map(|p| p.slot_index), Some(3));
        let (ret1, n1) = cp_ring.on_post_vsync_swap();
        assert_eq!(&ret1[..n1], &[0]);

        cp_ring.commit_bound(3);
        assert_eq!(cp_ring.pending_len(), 0);
        assert!(cp_ring.peek_pending().is_none());
        let (ret2, n2) = cp_ring.on_post_vsync_swap();
        assert_eq!(&ret2[..n2], &[2]);

        // 2. FMVSS 111 Reverse camera ring: strictly depth-1 latest-frame-wins (`max_pending() == 1`).
        let mut cam_ring = new_camera_dmabuf_ring();
        assert_eq!(cam_ring.max_pending(), 1);
        let cam_fds: Vec<OwnedFd> = (0..4)
            .map(|_| File::open("/dev/null").unwrap().into())
            .collect();
        let rg16 = DmabufGeometry::rgb565(800, 480, 1600);
        let _ = cam_ring.register(rg16, cam_fds);
        assert_eq!(cam_ring.max_pending(), 1);

        assert_eq!(cam_ring.enqueue_present(mk(0, 1)), None);
        cam_ring.commit_bound(0);
        let _ = cam_ring.on_post_vsync_swap();

        // 2nd frame immediately supersedes and releases 1st pending frame (minimum latency!).
        assert_eq!(cam_ring.enqueue_present(mk(1, 2)), None);
        assert_eq!(cam_ring.enqueue_present(mk(2, 3)), Some(1));
        assert_eq!(cam_ring.pending_len(), 1);
        assert_eq!(cam_ring.peek_pending().map(|p| p.slot_index), Some(2));
    }
}
