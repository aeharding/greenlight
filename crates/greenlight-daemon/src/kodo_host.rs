//! Greenlight OS Kodo Obsidian v1.3 GLES2 Host & Issue #2 Hard-Key Reconciliation (`greenlightd`).
//!
//! Bridges `greenlight-daemon` (sole DRM master, VIP SPI, LVDS UART1 touch, CODA960 `video_ipc`,
//! ADV7180 backup camera SHM) with `greenlight-kodo` (`DrmEglSurface`, `EglDmabufImporter`,
//! `KodoRenderer`, `KodoEngine`, `hal_bridge`).
//!
//! Pure-Rust state machines (`HomeKeyStateMachine`, `DmabufVideoRing`, `bgra_words_to_rgba_bytes`,
//! `apply_daemon_view_to_kodo`) compile and unit-test on both macOS host and ARMv7 Linux;
//! `KodoGlesHost` is compiled on Linux (`drm-egl` runtime `dlopen` backend) with graceful
//! fallback to the legacy CPU `DrmDisplay` if `/dev/dri/renderD128` or Mesa `.so` is absent.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_compositor::ui::{ActiveView, HomeTile, SettingsTab};
use greenlight_kodo::platform::{ExternalVideoFrame, DRM_FORMAT_NV12, DRM_FORMAT_YUV420};
use greenlight_kodo::state::{AudioSource, KodoEngine, KodoInput, Screen, SettingsZone};
use std::time::{Duration, Instant};

/// Threshold distinguishing short-press CarPlay `AC Home` vs. long-press Greenlight Home (#2).
pub const HOME_LONG_PRESS_DURATION: Duration = Duration::from_millis(600);

/// Non-blocking hold window for CarPlay HID `AC Home` pulse (`K 0 0 1 0 0 0` -> `K 0 0 0 0 0 0`).
pub const CARPLAY_AC_HOME_PULSE: Duration = Duration::from_millis(45);

/// Mechanical switch debounce window for Commander keys (matches `CARPLAY_KEY_DEBOUNCE`).
pub const KODO_KEY_DEBOUNCE: Duration = Duration::from_millis(40);

/// FMVSS 111 minimum LVDS backlight floor while hardware Reverse is engaged (`30%` of `5000`).
/// Prevents `SetBrightness(0)` or night-mode screen-off from blanking the backup camera.
pub const MIN_REVERSE_BRIGHTNESS: u16 = 1500;

/// Fixed capacity of the zero-alloc post-VSYNC DMABUF retirement queue (CODA960 uses 8 buffers).
pub const MAX_RETIRING_DMABUFS: usize = 16;

/// User-configurable Mazda Commander `Home` button mode (Issue #2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CommanderHomeMode {
    /// Default (matches stock Mazda muscle memory):
    /// - Short press `Home` inside CarPlay -> Apple CarPlay `AC Home` (Dashboard <-> App Grid)
    /// - Long press `Home` (>= 600 ms) inside CarPlay -> exit CarPlay -> Greenlight Home
    /// - `Favorites ★` short press -> 1-press toggle CarPlay <-> Greenlight Home
    #[default]
    StockMazda,
    /// Alternate mode: short press `Home` inside CarPlay immediately exits to Greenlight Home.
    ShortExitsCarPlay,
}

impl CommanderHomeMode {
    pub fn from_env() -> Self {
        match std::env::var("GREENLIGHT_HOME_MODE")
            .unwrap_or_default()
            .to_ascii_lowercase()
            .as_str()
        {
            "short" | "legacy" | "greenlight" => Self::ShortExitsCarPlay,
            _ => Self::StockMazda,
        }
    }
}

/// Semantic outcome from the Issue #2 Commander `Home` / `Favorites` ergonomic state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomeKeyAction {
    None,
    /// Send Apple CarPlay HID `AC Home` (`K 0 0 1 0 0 0`, released after `CARPLAY_AC_HOME_PULSE`).
    CarPlayAcHome,
    /// Smoothly exit CarPlay to Greenlight Home Stop 0 (blurred rack-focus glass).
    ExitCarPlayToHome,
    /// Toggle CarPlay <-> Greenlight Home via `Favorites ★`.
    ToggleCarPlayHome,
    /// Standard Greenlight OS `HardKey::Home` behavior outside live CarPlay.
    NativeHome,
}

/// FMVSS 111 backlight floor guard (P0-5): ensures hardware Reverse can never show on a blanked
/// (`0`) LVDS panel, while remembering and restoring the user's desired brightness on Reverse exit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReverseBacklightGuard {
    user_brightness: u16,
    reverse_active: bool,
}

impl ReverseBacklightGuard {
    pub fn new(initial: u16) -> Self {
        Self {
            user_brightness: initial.min(5000),
            reverse_active: false,
        }
    }

    pub fn effective_brightness(&self) -> u16 {
        if self.reverse_active {
            self.user_brightness.max(MIN_REVERSE_BRIGHTNESS)
        } else {
            self.user_brightness
        }
    }

    /// Record a requested user/UI brightness and return the safe effective hardware level.
    pub fn on_set_brightness(&mut self, level: u16) -> u16 {
        self.user_brightness = level.min(5000);
        self.effective_brightness()
    }

    /// Update hardware Reverse state. Returns `Some(new_effective)` whenever the safe hardware
    /// backlight level changes (e.g. raising from `0` -> `MIN_REVERSE_BRIGHTNESS` on entry, or
    /// restoring the user's dim/off setting on exit).
    pub fn on_reverse_changed(&mut self, engaged: bool) -> Option<u16> {
        let before = self.effective_brightness();
        self.reverse_active = engaged;
        let after = self.effective_brightness();
        if after != before {
            Some(after)
        } else {
            None
        }
    }
}

/// Deterministic press/release state machine for Commander `Home` (600 ms long press) and
/// `Favorites ★` (1-press toggle), plus non-blocking `AC Home` release pulse scheduling.
#[derive(Debug, Default)]
pub struct HomeKeyStateMachine {
    mode: CommanderHomeMode,
    home_down_at: Option<Instant>,
    home_long_fired: bool,
    ac_home_release_at: Option<Instant>,
    last_home_press: Option<Instant>,
    last_fav_press: Option<Instant>,
    fav_down: bool,
}

impl HomeKeyStateMachine {
    pub fn new(mode: CommanderHomeMode) -> Self {
        Self {
            mode,
            home_down_at: None,
            home_long_fired: false,
            ac_home_release_at: None,
            last_home_press: None,
            last_fav_press: None,
            fav_down: false,
        }
    }

    pub fn mode(&self) -> CommanderHomeMode {
        self.mode
    }

    #[allow(dead_code)]
    pub fn set_mode(&mut self, mode: CommanderHomeMode) {
        self.mode = mode;
    }

    /// Clear any held `Home` / `Favorites` press state (e.g. when FMVSS 111 Reverse preempts).
    pub fn cancel_hold(&mut self) {
        self.home_down_at = None;
        self.home_long_fired = false;
        self.fav_down = false;
    }

    /// Process a `CarKey::Home` press/release edge with 40 ms mechanical switch debounce.
    pub fn on_home_key(
        &mut self,
        pressed: bool,
        in_live_carplay: bool,
        now: Instant,
    ) -> HomeKeyAction {
        if pressed {
            if let Some(prev) = self.last_home_press
                && now.saturating_duration_since(prev) < KODO_KEY_DEBOUNCE
            {
                return HomeKeyAction::None;
            }
            self.last_home_press = Some(now);
        }

        if !in_live_carplay {
            self.home_down_at = None;
            self.home_long_fired = false;
            return if pressed {
                HomeKeyAction::NativeHome
            } else {
                HomeKeyAction::None
            };
        }

        match self.mode {
            CommanderHomeMode::ShortExitsCarPlay => {
                self.home_down_at = None;
                self.home_long_fired = false;
                if pressed {
                    HomeKeyAction::ExitCarPlayToHome
                } else {
                    HomeKeyAction::None
                }
            }
            CommanderHomeMode::StockMazda => {
                if pressed {
                    if self.home_down_at.is_none() {
                        self.home_down_at = Some(now);
                        self.home_long_fired = false;
                    }
                    HomeKeyAction::None
                } else {
                    let was_down = self.home_down_at.take().is_some();
                    let fired = self.home_long_fired;
                    self.home_long_fired = false;
                    if was_down && !fired {
                        self.ac_home_release_at = Some(now + CARPLAY_AC_HOME_PULSE);
                        HomeKeyAction::CarPlayAcHome
                    } else {
                        HomeKeyAction::None
                    }
                }
            }
        }
    }

    /// Process a `CarKey::Favorites` press/release edge (holds >= 1500 ms are consumed by the VIP
    /// incident bookmark hook before reaching the UI queue, so reaching here means short press).
    /// Tracks `fav_down` + 40 ms debounce so stray release edges never spuriously toggle CarPlay.
    pub fn on_favorites_key(&mut self, pressed: bool, now: Instant) -> HomeKeyAction {
        if pressed {
            if let Some(prev) = self.last_fav_press
                && now.saturating_duration_since(prev) < KODO_KEY_DEBOUNCE
            {
                return HomeKeyAction::None;
            }
            self.last_fav_press = Some(now);
            self.fav_down = true;
            HomeKeyAction::None
        } else if self.fav_down {
            self.fav_down = false;
            HomeKeyAction::ToggleCarPlayHome
        } else {
            HomeKeyAction::None
        }
    }

    /// Poll once per UI frame (`~60 Hz`) for:
    /// - `Home` long-press threshold crossing (`>= 600 ms` inside live CarPlay -> immediate exit!)
    /// - Due `AC Home` release pulse (`true` when `CarPlayHidState::set_home(false)` should emit).
    pub fn poll_tick(&mut self, in_live_carplay: bool, now: Instant) -> (HomeKeyAction, bool) {
        let mut action = HomeKeyAction::None;
        if in_live_carplay {
            if let Some(t0) = self.home_down_at
                && !self.home_long_fired
                && now.saturating_duration_since(t0) >= HOME_LONG_PRESS_DURATION
            {
                self.home_long_fired = true;
                action = HomeKeyAction::ExitCarPlayToHome;
            }
        } else if self.home_down_at.is_some() {
            self.home_down_at = None;
            self.home_long_fired = false;
        }

        let release_ac_home = if let Some(deadline) = self.ac_home_release_at
            && now >= deadline
        {
            self.ac_home_release_at = None;
            true
        } else {
            false
        };

        (action, release_ac_home)
    }
}

/// Geometry descriptor for registered CODA960 `video_ipc` DMABUF capture ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmabufGeometry {
    pub width: u32,
    pub height: u32,
    pub y_stride: u32,
    pub u_offset: u32,
    /// `0` signals `DRM_FORMAT_NV12`; non-zero signals 3-plane `DRM_FORMAT_YUV420` (`YU12`).
    pub v_offset: u32,
    pub uv_stride: u32,
}

impl DmabufGeometry {
    pub fn to_external_frame(self, dmabuf_fd: i32) -> (ExternalVideoFrame, Option<u32>) {
        if self.v_offset == 0 {
            (
                ExternalVideoFrame {
                    dmabuf_fd,
                    width: self.width,
                    height: self.height,
                    fourcc: DRM_FORMAT_NV12,
                    y_stride: self.y_stride,
                    uv_offset: self.u_offset,
                    uv_stride: self.uv_stride,
                },
                None,
            )
        } else {
            (
                ExternalVideoFrame {
                    dmabuf_fd,
                    width: self.width,
                    height: self.height,
                    fourcc: DRM_FORMAT_YUV420,
                    y_stride: self.y_stride,
                    uv_offset: self.u_offset,
                    uv_stride: self.uv_stride,
                },
                Some(self.v_offset),
            )
        }
    }
}

/// Pure-Rust VSYNC-paced DMABUF ring tracker for `CODA960` -> `EglDmabufImporter`.
///
/// Guarantees:
/// - Latest-frame-wins (depth 1) queue: if a newer decoded frame arrives before the previous
///   unpresented frame was rendered, the stale unpresented index is immediately returned for
///   `send_release()`.
/// - `displayed_idx` stays pinned across the entire GPU render + `drmModePageFlip` VSYNC wait
///   so CODA960 NEVER overwrites a buffer while GC320/GC2000 is sampling it!
/// - Two-phase bind (`peek_pending()` -> `commit_bound()` / `reject_pending()`) ensures a failed
///   `EGLImage` bind never mutates `displayed_idx` and immediately returns the bad index to CODA960.
/// - Fixed zero-alloc retiring queue holds superseded buffers across transient `swap_buffers()`
///   errors and flushes ALL of them on the next successful VSYNC swap (zero panics, zero leaks).
#[derive(Debug, Default)]
pub struct DmabufVideoRing {
    geometry: Option<DmabufGeometry>,
    fds: Vec<i32>,
    displayed_idx: Option<u32>,
    pending_idx: Option<u32>,
    /// Superseded indices waiting for `on_post_vsync_swap()` to confirm GPU/VSYNC completion.
    retiring: [u32; MAX_RETIRING_DMABUFS],
    retiring_len: usize,
}

impl DmabufVideoRing {
    pub fn is_live(&self) -> bool {
        self.geometry.is_some() && !self.fds.is_empty()
    }

    pub fn registered_fds(&self) -> &[i32] {
        &self.fds
    }

    fn push_retiring(&mut self, idx: u32) {
        if self.retiring[..self.retiring_len].contains(&idx) {
            return;
        }
        if self.retiring_len < MAX_RETIRING_DMABUFS {
            self.retiring[self.retiring_len] = idx;
            self.retiring_len += 1;
        }
    }

    fn drain_all_tracked(&mut self) -> Vec<u32> {
        let mut released = Vec::with_capacity(self.retiring_len + 2);
        if let Some(idx) = self.pending_idx.take() {
            released.push(idx);
        }
        if let Some(idx) = self.displayed_idx.take()
            && !released.contains(&idx)
        {
            released.push(idx);
        }
        for &idx in &self.retiring[..self.retiring_len] {
            if !released.contains(&idx) {
                released.push(idx);
            }
        }
        self.retiring_len = 0;
        released
    }

    /// Replace the registered DMABUF pool. Returns `(old_fds_to_close, indices_to_release)`.
    pub fn register(&mut self, geometry: DmabufGeometry, fds: Vec<i32>) -> (Vec<i32>, Vec<u32>) {
        let released = self.drain_all_tracked();
        let old_fds = std::mem::replace(&mut self.fds, fds);
        self.geometry = if self.fds.is_empty() {
            None
        } else {
            Some(geometry)
        };
        (old_fds, released)
    }

    /// Clear session on `VideoEvent::Stopped` or reconnect. Returns `(old_fds, indices_to_release)`.
    pub fn clear(&mut self) -> (Vec<i32>, Vec<u32>) {
        let released = self.drain_all_tracked();
        self.geometry = None;
        let old_fds = std::mem::take(&mut self.fds);
        (old_fds, released)
    }

    /// Enqueue a newly decoded buffer index (latest-frame-wins).
    /// Returns `Some(dropped_idx)` if an unpresented frame was superseded and should be released now.
    pub fn enqueue_present(&mut self, buf_idx: u32) -> Option<u32> {
        if (buf_idx as usize) >= self.fds.len() {
            return Some(buf_idx);
        }
        if self.pending_idx == Some(buf_idx) {
            return None;
        }
        self.pending_idx.replace(buf_idx)
    }

    /// Inspect the latest pending DMABUF WITHOUT mutating ring ownership state.
    /// Follow with `commit_bound(idx)` on `Ok(())` or `reject_pending(idx)` on `Err(_)`.
    pub fn peek_pending(&self) -> Option<(u32, ExternalVideoFrame, Option<u32>)> {
        let geom = self.geometry?;
        let idx = self.pending_idx?;
        let &fd = self.fds.get(idx as usize)?;
        let (frame, exp_v) = geom.to_external_frame(fd);
        Some((idx, frame, exp_v))
    }

    /// Commit a successfully bound DMABUF index, queueing the previous `displayed_idx` for
    /// post-VSYNC release (never releasing while GPU may still sample it).
    pub fn commit_bound(&mut self, idx: u32) {
        if self.pending_idx == Some(idx) {
            self.pending_idx = None;
        }
        if let Some(prev) = self.displayed_idx.replace(idx)
            && prev != idx
        {
            self.push_retiring(prev);
        }
    }

    /// Reject a pending DMABUF whose EGLImage bind failed: leaves `displayed_idx` untouched
    /// so the GPU keeps sampling the last valid frame, and returns `Some(idx)` for immediate
    /// CODA960 `QBUF` release (unless `idx` is currently `displayed_idx`).
    pub fn reject_pending(&mut self, idx: u32) -> Option<u32> {
        if self.pending_idx == Some(idx) {
            self.pending_idx = None;
        }
        if self.displayed_idx == Some(idx) {
            None
        } else {
            Some(idx)
        }
    }

    /// Call IMMEDIATELY AFTER `DrmEglSurface::swap_buffers()` succeeds on VSYNC.
    /// Drains all superseded buffer indices that are now 100% safe for CODA960 `QBUF`
    /// (zero heap allocations).
    pub fn on_post_vsync_swap(&mut self) -> ([u32; MAX_RETIRING_DMABUFS], usize) {
        let count = self.retiring_len;
        let mut out = [0u32; MAX_RETIRING_DMABUFS];
        out[..count].copy_from_slice(&self.retiring[..count]);
        self.retiring_len = 0;
        (out, count)
    }
}

/// Zero-allocation BGRA/XRGB `u32` (`0xAARRGGBB` little-endian `[B, G, R, A]`) -> opaque RGBA8
/// byte conversion for ADV7180 `CAMERA_SHM_PATH` and SW `PROJECTION_SHM_PATH`.
#[allow(clippy::chunks_exact_to_as_chunks)]
pub fn bgra_words_to_rgba_bytes(src: &[u32], dst: &mut [u8]) {
    let n = src.len().min(dst.len() / 4);
    for (&px, out) in src.iter().take(n).zip(dst.chunks_exact_mut(4)) {
        out[0] = ((px >> 16) & 0xff) as u8;
        out[1] = ((px >> 8) & 0xff) as u8;
        out[2] = (px & 0xff) as u8;
        out[3] = 0xff;
    }
}

/// Apply a legacy `glctl` / UDP `UiEvent::SetView(ActiveView)` command directly onto `KodoEngine`,
/// preserving 100% compatibility with `scripts/bench-e2e.sh` and `glctl`.
///
/// Strictly bounded and guarded against FMVSS 111 hardware Reverse preemption (P0-1):
/// if `KodoEngine` refuses to leave `Screen::Reverse`, no stepping loop executes.
pub fn apply_daemon_view_to_kodo(engine: &mut KodoEngine, view: ActiveView, now_s: f64) {
    match view {
        ActiveView::Home(tile) => {
            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
            if engine.frame().screen != Screen::Home {
                return;
            }
            let target_idx = match tile {
                HomeTile::CarPlay | HomeTile::Navigation | HomeTile::Camera => 0,
                HomeTile::Entertainment => 1,
                HomeTile::Settings => 2,
            };
            let cur_idx = engine.frame().home_idx;
            let step = if target_idx > cur_idx { 1 } else { -1 };
            for _ in 0..cur_idx.abs_diff(target_idx).min(3) {
                if engine.frame().screen != Screen::Home {
                    break;
                }
                engine.handle_input(KodoInput::CommanderRotate(step), now_s);
            }
        }
        ActiveView::CarPlay | ActiveView::Navigation => {
            engine.handle_input(KodoInput::GoScreen(Screen::CarPlay), now_s);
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
                SettingsTab::Display => 2,
                SettingsTab::Connectivity => 3,
                SettingsTab::MazdaVehicle => 1,
                SettingsTab::System => 4,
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

// ============================================================================
// Linux ARMv7 Hardware GLES2 Host (`DrmEglSurface` + `EglDmabufImporter` + `KodoRenderer`)
// ============================================================================

#[cfg(target_os = "linux")]
pub mod linux_gles {
    use super::*;
    use crate::video_ipc::{RegisterBuffersMsg, VideoIpcServer};
    use greenlight_kodo::msdf::MsdfAtlas;
    use greenlight_kodo::platform::drm_egl::{DrmEglSurface, EglDmabufImporter};
    use greenlight_kodo::platform::{GlSurface, SwapTelemetry};
    use greenlight_kodo::renderer::gl::{GLuint, Gl};
    use greenlight_kodo::renderer::KodoRenderer;
    use greenlight_kodo::{SCREEN_H, SCREEN_W};
    use std::os::unix::io::RawFd;
    use std::path::Path;
    use std::thread;

    const ETNAVIV_RENDER_NODE: &str = "/dev/dri/renderD128";

    /// Self-contained Linux ARMv7 Kodo Obsidian v1.3 GLES2 + DRM/GBM/EGL compositor host.
    ///
    /// Threading contract: create, render, swap, and drop on the single UI compositor thread
    /// so Mesa `etnaviv` EGL context thread-locality is never violated.
    ///
    /// Drop order (enforced by field order + explicit `Drop`):
    /// 1. `renderer` deletes GL programs/FBOs/VBOs/textures while EGL context is current.
    /// 2. `dmabuf_importer` destroys cached `EGLImageKHR` handles BEFORE `dmabuf_ring` fds close.
    /// 3. `surface` restores CRTC, destroys EGL surface/context, and releases `Arc<EglDisplayOwner>`.
    pub struct KodoGlesHost {
        renderer: KodoRenderer,
        dmabuf_importer: Option<EglDmabufImporter>,
        surface: DrmEglSurface,
        tex_carplay_ext: GLuint,
        dmabuf_ring: DmabufVideoRing,
        rgba_scratch: Vec<u8>,
        reverse_preempted: bool,
    }

    impl KodoGlesHost {
        /// Attempt to open Vivante GC2000 `etnaviv` + `imx-drm` kmsro GLES2 display and compile
        /// all Kodo Obsidian v1.3 shaders once at boot.
        ///
        /// Returns `Err(...)` if `GREENLIGHT_UI=legacy`, `/dev/dri/renderD128` never appears
        /// within 500 ms, or Mesa EGL/GLES2 libraries are not present (triggering clean CPU fallback).
        pub fn try_open() -> Result<Self, String> {
            if std::env::var("GREENLIGHT_UI")
                .map(|v| v.eq_ignore_ascii_case("legacy") || v.eq_ignore_ascii_case("cpu"))
                .unwrap_or(false)
            {
                return Err("GREENLIGHT_UI=legacy requested".to_string());
            }

            // If etnaviv probe defers briefly behind `&pd_pu`, wait up to 500 ms for renderD128.
            let wait_t0 = Instant::now();
            while !Path::new(ETNAVIV_RENDER_NODE).exists()
                && wait_t0.elapsed() < Duration::from_millis(500)
            {
                thread::sleep(Duration::from_millis(25));
            }
            if !Path::new(ETNAVIV_RENDER_NODE).exists() {
                return Err(format!(
                    "{ETNAVIV_RENDER_NODE} not present after {} ms (etnaviv unavailable)",
                    wait_t0.elapsed().as_millis()
                ));
            }

            let surface = DrmEglSurface::open()?;
            let gl = Gl::load_with(|name| surface.get_proc_address(name))?;
            let renderer = KodoRenderer::new(gl, MsdfAtlas::builtin())?;

            let mut tex_carplay_ext: GLuint = 0;
            unsafe {
                (renderer.gl().gen_textures)(1, &mut tex_carplay_ext);
            }

            let dmabuf_importer = match surface.create_dmabuf_importer() {
                Ok(imp) => Some(imp),
                Err(e) => {
                    eprintln!("GREENLIGHT_KODO_DMABUF_INIT_WARN: {e} (falling back to SHM CarPlay)");
                    None
                }
            };

            println!(
                "GREENLIGHT_DRM_READY: {} {}x{}@60Hz (kodo-gles2: {})",
                surface.card_path(),
                surface.width(),
                surface.height(),
                surface.renderer_info()
            );
            println!(
                "GREENLIGHT_KODO_GLES2_READY: {} | oes_ext={} | dmabuf_importer={}",
                surface.renderer_info(),
                renderer.gl().has_external_oes,
                dmabuf_importer.is_some()
            );

            Ok(Self {
                renderer,
                dmabuf_importer,
                surface,
                tex_carplay_ext,
                dmabuf_ring: DmabufVideoRing::default(),
                rgba_scratch: vec![0u8; (SCREEN_W * SCREEN_H * 4) as usize],
                reverse_preempted: false,
            })
        }

        pub fn has_dmabuf_importer(&self) -> bool {
            self.dmabuf_importer.is_some()
        }

        pub fn dmabuf_stream_live(&self) -> bool {
            self.dmabuf_ring.is_live() && self.dmabuf_importer.is_some()
        }

        pub fn register_dmabufs(
            &mut self,
            info: RegisterBuffersMsg,
            fds: Vec<RawFd>,
            ipc: Option<&VideoIpcServer>,
        ) {
            self.renderer.set_external_carplay_texture(None);
            if let Some(ref mut imp) = self.dmabuf_importer {
                imp.clear();
            }
            let geom = DmabufGeometry {
                width: info.width,
                height: info.height,
                y_stride: info.y_stride,
                u_offset: info.u_offset,
                v_offset: info.v_offset,
                uv_stride: info.uv_stride,
            };
            let (old_fds, released) = self.dmabuf_ring.register(geom, fds);
            if let Some(ipc) = ipc {
                for idx in released {
                    ipc.send_release(idx);
                }
            }
            for fd in old_fds {
                unsafe {
                    libc::close(fd);
                }
            }
            println!(
                "GREENLIGHT_KODO_DMABUF_REGISTERED: count={} {}x{} stride={} format={}",
                self.dmabuf_ring.registered_fds().len(),
                info.width,
                info.height,
                info.y_stride,
                if info.v_offset == 0 { "NV12" } else { "YU12" }
            );
        }

        pub fn clear_dmabufs(&mut self, ipc: Option<&VideoIpcServer>) {
            self.renderer.set_external_carplay_texture(None);
            if let Some(ref mut imp) = self.dmabuf_importer {
                imp.clear();
            }
            let (old_fds, released) = self.dmabuf_ring.clear();
            if let Some(ipc) = ipc {
                for idx in released {
                    ipc.send_release(idx);
                }
            }
            for fd in old_fds {
                unsafe {
                    libc::close(fd);
                }
            }
        }

        pub fn enqueue_dmabuf_present(&mut self, buf_idx: u32, ipc: Option<&VideoIpcServer>) {
            if let Some(dropped) = self.dmabuf_ring.enqueue_present(buf_idx)
                && let Some(ipc) = ipc
            {
                ipc.send_release(dropped);
            }
        }

        /// Bind the latest pending CODA960 DMABUF frame to `GL_TEXTURE_EXTERNAL_OES` before rendering.
        /// Two-phase commit: mutates ring ownership ONLY after `bind_frame_with_v_offset()` returns
        /// `Ok(())`; on `Err`, leaves the currently displayed frame intact and releases the failed
        /// buffer back to CODA960 immediately (zero buffer leaks!).
        pub fn bind_pending_dmabuf(&mut self, ipc: Option<&VideoIpcServer>) -> Option<u32> {
            let importer = self.dmabuf_importer.as_mut()?;
            let (idx, frame, exp_v) = self.dmabuf_ring.peek_pending()?;
            match importer.bind_frame_with_v_offset(&frame, exp_v, self.tex_carplay_ext) {
                Ok(()) => {
                    self.dmabuf_ring.commit_bound(idx);
                    self.renderer
                        .set_external_carplay_texture(Some((self.tex_carplay_ext, true)));
                    Some(idx)
                }
                Err(e) => {
                    eprintln!("GREENLIGHT_KODO_DMABUF_BIND_ERR(idx={idx}): {e}");
                    if let Some(bad_idx) = self.dmabuf_ring.reject_pending(idx)
                        && let Some(ipc) = ipc
                    {
                        ipc.send_release(bad_idx);
                    }
                    None
                }
            }
        }

        /// Upload a fallback SW-decoded CarPlay BGRA frame (when CODA960 DMABUF is not active).
        pub fn upload_projection_bgra(&mut self, words: &[u32]) {
            bgra_words_to_rgba_bytes(words, &mut self.rgba_scratch);
            self.renderer.set_external_carplay_texture(None);
            self.renderer.upload_carplay_rgba(&self.rgba_scratch);
        }

        /// Upload a live ADV7180 backup camera BGRA frame (zero heap allocation).
        pub fn upload_camera_bgra(&mut self, words: &[u32]) {
            bgra_words_to_rgba_bytes(words, &mut self.rgba_scratch);
            self.renderer.upload_reverse_rgba(&self.rgba_scratch);
        }

        /// Clear the Reverse camera texture back to pure opaque black (FMVSS 111 P0-5: never show
        /// a stale frozen frame from a previous Reverse session when `!cam_live`). Zero heap allocs.
        #[allow(clippy::chunks_exact_to_as_chunks)]
        pub fn clear_camera_to_black(&mut self) {
            for px in self.rgba_scratch.chunks_exact_mut(4) {
                px[0] = 0;
                px[1] = 0;
                px[2] = 0;
                px[3] = 0xff;
            }
            self.renderer.upload_reverse_rgba(&self.rgba_scratch);
        }

        /// Render one Kodo Obsidian v1.3 frame on Vivante GC2000 and swap on hardware LVDS VSYNC.
        /// Releases all superseded CODA960 DMABUF indices back to `greenlight-vpu` ONLY AFTER VSYNC!
        pub fn render_and_swap(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&VideoIpcServer>,
        ) -> Result<SwapTelemetry, String> {
            if rev_hw {
                if !self.reverse_preempted {
                    // FMVSS 111: 1-ioctl safety disable of any lingering IPU1 hardware overlay plane.
                    let _ = self.surface.preempt_for_reverse();
                    self.reverse_preempted = true;
                }
            } else {
                self.reverse_preempted = false;
            }

            self.renderer.render_frame(engine, 0);
            let telem = self.surface.swap_buffers()?;

            let (retired, count) = self.dmabuf_ring.on_post_vsync_swap();
            if let Some(ipc) = ipc {
                for &released_idx in &retired[..count] {
                    ipc.send_release(released_idx);
                }
            }
            Ok(telem)
        }
    }

    impl Drop for KodoGlesHost {
        fn drop(&mut self) {
            self.renderer.set_external_carplay_texture(None);
            if let Some(ref mut imp) = self.dmabuf_importer {
                imp.clear();
            }
            if self.tex_carplay_ext != 0 {
                unsafe {
                    (self.renderer.gl().delete_textures)(1, &self.tex_carplay_ext);
                }
                self.tex_carplay_ext = 0;
            }
            let (old_fds, _) = self.dmabuf_ring.clear();
            for fd in old_fds {
                unsafe {
                    libc::close(fd);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stock_mazda_home_short_sends_ac_home_and_long_exits_carplay() {
        let mut sm = HomeKeyStateMachine::new(CommanderHomeMode::StockMazda);
        let t0 = Instant::now();

        // Short press inside live CarPlay (120 ms) -> CarPlay AC Home + scheduled release pulse
        assert_eq!(sm.on_home_key(true, true, t0), HomeKeyAction::None);
        assert_eq!(
            sm.poll_tick(true, t0 + Duration::from_millis(120)),
            (HomeKeyAction::None, false)
        );
        assert_eq!(
            sm.on_home_key(false, true, t0 + Duration::from_millis(120)),
            HomeKeyAction::CarPlayAcHome
        );
        // Release pulse fires after CARPLAY_AC_HOME_PULSE (45 ms)
        assert_eq!(
            sm.poll_tick(true, t0 + Duration::from_millis(160)),
            (HomeKeyAction::None, false)
        );
        assert_eq!(
            sm.poll_tick(true, t0 + Duration::from_millis(166)),
            (HomeKeyAction::None, true)
        );

        // Long press inside live CarPlay (>= 600 ms) fires immediately on tick & suppresses release
        let t1 = t0 + Duration::from_secs(1);
        assert_eq!(sm.on_home_key(true, true, t1), HomeKeyAction::None);
        assert_eq!(
            sm.poll_tick(true, t1 + Duration::from_millis(599)),
            (HomeKeyAction::None, false)
        );
        assert_eq!(
            sm.poll_tick(true, t1 + Duration::from_millis(600)),
            (HomeKeyAction::ExitCarPlayToHome, false)
        );
        assert_eq!(
            sm.on_home_key(false, true, t1 + Duration::from_millis(700)),
            HomeKeyAction::None
        );

        // Favorites short release toggles CarPlay <-> Home immediately
        let t2 = t1 + Duration::from_secs(1);
        assert_eq!(sm.on_favorites_key(true, t2), HomeKeyAction::None);
        assert_eq!(
            sm.on_favorites_key(false, t2 + Duration::from_millis(80)),
            HomeKeyAction::ToggleCarPlayHome
        );
    }

    #[test]
    fn home_and_favorites_debounce_and_stray_release_guard() {
        let mut sm = HomeKeyStateMachine::new(CommanderHomeMode::StockMazda);
        let t0 = Instant::now();

        // Stray Favorites release without prior press MUST NOT toggle CarPlay/Home (P1-1)
        assert_eq!(sm.on_favorites_key(false, t0), HomeKeyAction::None);

        // Mechanical bounce on Favorites within 40 ms is ignored
        assert_eq!(sm.on_favorites_key(true, t0), HomeKeyAction::None);
        assert_eq!(
            sm.on_favorites_key(false, t0 + Duration::from_millis(10)),
            HomeKeyAction::ToggleCarPlayHome
        );
        assert_eq!(
            sm.on_favorites_key(true, t0 + Duration::from_millis(20)),
            HomeKeyAction::None
        );
        // Because the bounced press at +20ms was debounced, releasing at +25ms does not double-fire
        assert_eq!(
            sm.on_favorites_key(false, t0 + Duration::from_millis(25)),
            HomeKeyAction::None
        );

        // Home mechanical bounce outside CarPlay within 40 ms does not double-fire NativeHome
        let t1 = t0 + Duration::from_secs(1);
        assert_eq!(sm.on_home_key(true, false, t1), HomeKeyAction::NativeHome);
        assert_eq!(
            sm.on_home_key(true, false, t1 + Duration::from_millis(15)),
            HomeKeyAction::None
        );
        assert_eq!(
            sm.on_home_key(true, false, t1 + Duration::from_millis(45)),
            HomeKeyAction::NativeHome
        );
    }

    #[test]
    fn short_exits_mode_and_native_home_outside_carplay() {
        let mut sm = HomeKeyStateMachine::new(CommanderHomeMode::ShortExitsCarPlay);
        let t0 = Instant::now();
        assert_eq!(
            sm.on_home_key(true, true, t0),
            HomeKeyAction::ExitCarPlayToHome
        );
        assert_eq!(sm.on_home_key(false, true, t0), HomeKeyAction::None);

        let mut stock = HomeKeyStateMachine::new(CommanderHomeMode::StockMazda);
        assert_eq!(stock.on_home_key(true, false, t0), HomeKeyAction::NativeHome);
        assert_eq!(stock.on_home_key(false, false, t0), HomeKeyAction::None);
    }

    #[test]
    fn dmabuf_ring_decodes_nv12_vs_yu12_and_releases_only_post_vsync() {
        let mut ring = DmabufVideoRing::default();
        assert!(!ring.is_live());

        // NV12: v_offset == 0
        let nv12 = DmabufGeometry {
            width: 800,
            height: 480,
            y_stride: 800,
            u_offset: 384_000,
            v_offset: 0,
            uv_stride: 800,
        };
        let (old, rel) = ring.register(nv12, vec![10, 11, 12]);
        assert!(old.is_empty());
        assert!(rel.is_empty());
        assert!(ring.is_live());

        // Present 0 -> peek + commit -> displayed=0, nothing retiring yet
        assert_eq!(ring.enqueue_present(0), None);
        let (idx, frame, exp_v) = ring.peek_pending().expect("frame 0");
        assert_eq!(idx, 0);
        assert_eq!(frame.fourcc, DRM_FORMAT_NV12);
        assert_eq!(exp_v, None);
        ring.commit_bound(idx);
        let (_, cnt) = ring.on_post_vsync_swap();
        assert_eq!(cnt, 0);

        // Two frames arrive before next tick: 1 is dropped immediately (latest-frame-wins), 2 kept
        assert_eq!(ring.enqueue_present(1), None);
        assert_eq!(ring.enqueue_present(2), Some(1));

        // Bind 2 -> old displayed (0) is queued for post-VSYNC release (NOT released yet!)
        let (idx2, frame2, _) = ring.peek_pending().expect("frame 2");
        assert_eq!(idx2, 2);
        assert_eq!(frame2.dmabuf_fd, 12);
        ring.commit_bound(idx2);
        let (retired, cnt2) = ring.on_post_vsync_swap();
        assert_eq!(&retired[..cnt2], &[0]);
        assert_eq!(ring.on_post_vsync_swap().1, 0);

        // YU12: v_offset != 0
        let yu12 = DmabufGeometry {
            width: 800,
            height: 480,
            y_stride: 800,
            u_offset: 384_000,
            v_offset: 480_000,
            uv_stride: 400,
        };
        let (old_fds, rel2) = ring.register(yu12, vec![20, 21]);
        assert_eq!(old_fds, vec![10, 11, 12]);
        assert_eq!(rel2, vec![2]);
        assert_eq!(ring.enqueue_present(0), None);
        let (_, yframe, yv) = ring.peek_pending().expect("yu12 frame");
        assert_eq!(yframe.fourcc, DRM_FORMAT_YUV420);
        assert_eq!(yv, Some(480_000));
    }

    #[test]
    fn dmabuf_ring_recovers_cleanly_from_bind_error_and_multiple_swap_errors() {
        let mut ring = DmabufVideoRing::default();
        let nv12 = DmabufGeometry {
            width: 800,
            height: 480,
            y_stride: 800,
            u_offset: 384_000,
            v_offset: 0,
            uv_stride: 800,
        };
        let _ = ring.register(nv12, vec![10, 11, 12, 13, 14]);

        // Frame 0 binds and displays
        assert_eq!(ring.enqueue_present(0), None);
        let (i0, _, _) = ring.peek_pending().unwrap();
        ring.commit_bound(i0);

        // Frame 1 fails EGLImage bind -> reject_pending returns 1 immediately and keeps 0 displayed!
        assert_eq!(ring.enqueue_present(1), None);
        let (i1, _, _) = ring.peek_pending().unwrap();
        assert_eq!(i1, 1);
        assert_eq!(ring.reject_pending(i1), Some(1));
        assert!(ring.peek_pending().is_none());
        assert_eq!(ring.on_post_vsync_swap().1, 0);

        // Consecutive swap errors: frames 2, 3, 4 commit while swap_buffers() fails -> zero panic/leak!
        for next in [2u32, 3, 4] {
            assert_eq!(ring.enqueue_present(next), None);
            let (idx, _, _) = ring.peek_pending().unwrap();
            ring.commit_bound(idx);
            // Simulate swap_buffers() Err: do NOT call on_post_vsync_swap()
        }

        // Next successful VSYNC swap flushes ALL three superseded buffers (0, 2, 3) back to CODA960!
        let (retired, count) = ring.on_post_vsync_swap();
        assert_eq!(&retired[..count], &[0, 2, 3]);
        assert_eq!(ring.on_post_vsync_swap().1, 0);
    }

    #[test]
    fn bgra_words_convert_to_opaque_rgba_bytes() {
        let src = [0x00_12_34_56u32, 0xFF_AA_BB_CCu32];
        let mut dst = [0u8; 8];
        bgra_words_to_rgba_bytes(&src, &mut dst);
        assert_eq!(dst, [0x12, 0x34, 0x56, 0xFF, 0xAA, 0xBB, 0xCC, 0xFF]);
    }

    #[test]
    fn apply_daemon_view_maps_bench_e2e_views_onto_kodo() {
        let mut eng = KodoEngine::new_live();
        eng.step(1.0 / 60.0, 0.1);
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::Display), 0.2);
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert_eq!(eng.frame().set_cat_idx, 2);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::CarPlay, 0.3);
        assert_eq!(eng.frame().screen, Screen::CarPlay);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Home(HomeTile::Entertainment), 0.4);
        assert_eq!(eng.frame().screen, Screen::Home);
        assert_eq!(eng.frame().home_idx, 1);

        apply_radio_mode_to_kodo(&mut eng, true, 0.5);
        assert_eq!(eng.frame().screen, Screen::Fm);
        assert_eq!(eng.frame().audio_source, AudioSource::Fm);
    }

    #[test]
    fn apply_daemon_view_never_hangs_during_hw_reverse_and_guards_settings_zone() {
        // P0-1: hardware Reverse engaged while on Home stop 0; requesting Home(Settings) (target_idx=2)
        // MUST NOT hang in an infinite loop and MUST preserve Screen::Reverse!
        let mut eng = KodoEngine::new_live();
        eng.handle_input(KodoInput::ReverseChanged { engaged: true }, 0.1);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        assert_eq!(eng.frame().home_idx, 0);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Home(HomeTile::Settings), 0.2);
        assert_eq!(eng.frame().screen, Screen::Reverse);
        assert_eq!(eng.frame().home_idx, 0);

        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::System), 0.3);
        assert_eq!(eng.frame().screen, Screen::Reverse);

        // Exiting hardware Reverse restores normal bounded Settings navigation
        eng.handle_input(KodoInput::ReverseChanged { engaged: false }, 0.4);
        apply_daemon_view_to_kodo(&mut eng, ActiveView::Settings(SettingsTab::System), 0.5);
        assert_eq!(eng.frame().screen, Screen::Settings);
        assert_eq!(eng.frame().set_cat_idx, 4);
    }

    #[test]
    fn reverse_backlight_guard_prevents_blanking_and_restores_user_level() {
        // P0-5: dimmed/off screen before Reverse raises to MIN_REVERSE_BRIGHTNESS, then restores 0
        let mut guard = ReverseBacklightGuard::new(0);
        assert_eq!(guard.effective_brightness(), 0);
        assert_eq!(guard.on_reverse_changed(true), Some(MIN_REVERSE_BRIGHTNESS));
        assert_eq!(guard.effective_brightness(), MIN_REVERSE_BRIGHTNESS);

        // Requesting 0 during Reverse stays clamped at MIN_REVERSE_BRIGHTNESS
        assert_eq!(guard.on_set_brightness(0), MIN_REVERSE_BRIGHTNESS);
        assert_eq!(guard.on_set_brightness(4200), 4200);
        assert_eq!(guard.on_set_brightness(0), MIN_REVERSE_BRIGHTNESS);

        // Exiting Reverse restores user's requested 0
        assert_eq!(guard.on_reverse_changed(false), Some(0));
        assert_eq!(guard.effective_brightness(), 0);

        // Bright daylight panel stays unchanged across Reverse entry/exit
        assert_eq!(guard.on_set_brightness(4800), 4800);
        assert_eq!(guard.on_reverse_changed(true), None);
        assert_eq!(guard.on_reverse_changed(false), None);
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
}
