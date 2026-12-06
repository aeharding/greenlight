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
use greenlight_kodo::state::{AudioSource, KodoEngine, KodoInput, Screen};
use std::time::{Duration, Instant};

/// Threshold distinguishing short-press CarPlay `AC Home` vs. long-press Greenlight Home (#2).
pub const HOME_LONG_PRESS_DURATION: Duration = Duration::from_millis(600);

/// Non-blocking hold window for CarPlay HID `AC Home` pulse (`K 0 0 1 0 0 0` -> `K 0 0 0 0 0 0`).
pub const CARPLAY_AC_HOME_PULSE: Duration = Duration::from_millis(45);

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

/// Deterministic press/release state machine for Commander `Home` (600 ms long press) and
/// `Favorites ★` (1-press toggle), plus non-blocking `AC Home` release pulse scheduling.
#[derive(Debug, Default)]
pub struct HomeKeyStateMachine {
    mode: CommanderHomeMode,
    home_down_at: Option<Instant>,
    home_long_fired: bool,
    ac_home_release_at: Option<Instant>,
}

impl HomeKeyStateMachine {
    pub fn new(mode: CommanderHomeMode) -> Self {
        Self {
            mode,
            home_down_at: None,
            home_long_fired: false,
            ac_home_release_at: None,
        }
    }

    pub fn mode(&self) -> CommanderHomeMode {
        self.mode
    }

    #[allow(dead_code)]
    pub fn set_mode(&mut self, mode: CommanderHomeMode) {
        self.mode = mode;
    }

    /// Clear any held `Home` press timer (e.g. when FMVSS 111 Reverse preempts or CarPlay drops).
    pub fn cancel_hold(&mut self) {
        self.home_down_at = None;
        self.home_long_fired = false;
    }

    /// Process a `CarKey::Home` press/release edge.
    pub fn on_home_key(
        &mut self,
        pressed: bool,
        in_live_carplay: bool,
        now: Instant,
    ) -> HomeKeyAction {
        if !in_live_carplay {
            self.cancel_hold();
            return if pressed {
                HomeKeyAction::NativeHome
            } else {
                HomeKeyAction::None
            };
        }

        match self.mode {
            CommanderHomeMode::ShortExitsCarPlay => {
                self.cancel_hold();
                if pressed {
                    HomeKeyAction::ExitCarPlayToHome
                } else {
                    HomeKeyAction::None
                }
            }
            CommanderHomeMode::StockMazda => {
                if pressed {
                    self.home_down_at = Some(now);
                    self.home_long_fired = false;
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

    /// Process a `CarKey::Favorites` release edge (holds >= 1500 ms are consumed by the VIP
    /// incident bookmark hook before reaching the UI queue, so reaching here means short press).
    pub fn on_favorites_key(&mut self, pressed: bool) -> HomeKeyAction {
        if !pressed {
            HomeKeyAction::ToggleCarPlayHome
        } else {
            HomeKeyAction::None
        }
    }

    /// Poll once per UI frame (`~60 Hz`) for:
    /// - `Home` long-press threshold crossing (`>= 600 ms` inside live CarPlay -> immediate exit!)
    /// - Due `AC Home` release pulse (`true` when `"K 0 0 0 0 0 0"` should be sent).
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
            self.cancel_hold();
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
/// - Only after `swap_buffers()` returns is the superseded `prev_displayed_idx` released back.
#[derive(Debug, Default)]
pub struct DmabufVideoRing {
    geometry: Option<DmabufGeometry>,
    fds: Vec<i32>,
    displayed_idx: Option<u32>,
    pending_idx: Option<u32>,
    /// Superseded index waiting for `on_post_vsync_swap()` to confirm GPU/VSYNC completion.
    retiring_idx: Option<u32>,
}

impl DmabufVideoRing {
    pub fn is_live(&self) -> bool {
        self.geometry.is_some() && !self.fds.is_empty()
    }

    pub fn registered_fds(&self) -> &[i32] {
        &self.fds
    }

    /// Replace the registered DMABUF pool. Returns `(old_fds_to_close, indices_to_release)`.
    pub fn register(
        &mut self,
        geometry: DmabufGeometry,
        fds: Vec<i32>,
    ) -> (Vec<i32>, [Option<u32>; 3]) {
        let released = [
            self.pending_idx.take(),
            self.displayed_idx.take(),
            self.retiring_idx.take(),
        ];
        let old_fds = std::mem::replace(&mut self.fds, fds);
        self.geometry = if self.fds.is_empty() {
            None
        } else {
            Some(geometry)
        };
        (old_fds, released)
    }

    /// Clear session on `VideoEvent::Stopped` or reconnect. Returns `(old_fds, indices_to_release)`.
    pub fn clear(&mut self) -> (Vec<i32>, [Option<u32>; 3]) {
        let released = [
            self.pending_idx.take(),
            self.displayed_idx.take(),
            self.retiring_idx.take(),
        ];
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
        // If the same index is somehow already pending, don't drop it.
        if self.pending_idx == Some(buf_idx) {
            return None;
        }
        self.pending_idx.replace(buf_idx)
    }

    /// Promote the latest pending DMABUF for binding in the current frame.
    /// Returns `(buf_idx, ExternalVideoFrame, explicit_v_offset)` if a new frame is ready.
    pub fn take_for_bind(&mut self) -> Option<(u32, ExternalVideoFrame, Option<u32>)> {
        let geom = self.geometry?;
        let idx = self.pending_idx.take()?;
        let &fd = self.fds.get(idx as usize)?;
        let (frame, exp_v) = geom.to_external_frame(fd);
        if let Some(prev) = self.displayed_idx.replace(idx)
            && prev != idx
        {
            debug_assert!(self.retiring_idx.is_none());
            self.retiring_idx = Some(prev);
        }
        Some((idx, frame, exp_v))
    }

    /// Call IMMEDIATELY AFTER `DrmEglSurface::swap_buffers()` finishes VSYNC.
    /// Returns any superseded buffer index that is now 100% safe for CODA960 `QBUF`.
    pub fn on_post_vsync_swap(&mut self) -> Option<u32> {
        self.retiring_idx.take()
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
pub fn apply_daemon_view_to_kodo(engine: &mut KodoEngine, view: ActiveView, now_s: f64) {
    match view {
        ActiveView::Home(tile) => {
            engine.handle_input(KodoInput::GoScreen(Screen::Home), now_s);
            let target_idx = match tile {
                HomeTile::CarPlay | HomeTile::Navigation | HomeTile::Camera => 0,
                HomeTile::Entertainment => 1,
                HomeTile::Settings => 2,
            };
            while engine.frame().home_idx < target_idx {
                engine.handle_input(KodoInput::CommanderRotate(1), now_s);
            }
            while engine.frame().home_idx > target_idx {
                engine.handle_input(KodoInput::CommanderRotate(-1), now_s);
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
            let target_cat = match tab {
                SettingsTab::Display => 2,
                SettingsTab::Connectivity => 3,
                SettingsTab::MazdaVehicle => 1,
                SettingsTab::System => 4,
            };
            let cur_cat = engine.frame().set_cat_idx;
            if target_cat > cur_cat {
                for _ in 0..(target_cat - cur_cat) {
                    engine.handle_input(KodoInput::CommanderRotate(1), now_s);
                }
            } else if cur_cat > target_cat {
                for _ in 0..(cur_cat - target_cat) {
                    engine.handle_input(KodoInput::CommanderRotate(-1), now_s);
                }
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
                for idx in released.into_iter().flatten() {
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
                for idx in released.into_iter().flatten() {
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
        /// Returns `Some(buf_idx)` if a fresh frame was bound on this tick.
        pub fn bind_pending_dmabuf(&mut self) -> Option<u32> {
            let importer = self.dmabuf_importer.as_mut()?;
            let (idx, frame, exp_v) = self.dmabuf_ring.take_for_bind()?;
            match importer.bind_frame_with_v_offset(&frame, exp_v, self.tex_carplay_ext) {
                Ok(()) => {
                    self.renderer
                        .set_external_carplay_texture(Some((self.tex_carplay_ext, true)));
                    Some(idx)
                }
                Err(e) => {
                    eprintln!("GREENLIGHT_KODO_DMABUF_BIND_ERR(idx={idx}): {e}");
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

        /// Render one Kodo Obsidian v1.3 frame on Vivante GC2000 and swap on hardware LVDS VSYNC.
        /// Releases any superseded CODA960 DMABUF index back to `greenlight-vpu` ONLY AFTER VSYNC!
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

            if let Some(released_idx) = self.dmabuf_ring.on_post_vsync_swap()
                && let Some(ipc) = ipc
            {
                ipc.send_release(released_idx);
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
        assert_eq!(sm.on_favorites_key(true), HomeKeyAction::None);
        assert_eq!(sm.on_favorites_key(false), HomeKeyAction::ToggleCarPlayHome);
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
        assert_eq!(rel, [None, None, None]);
        assert!(ring.is_live());

        // Present 0 -> bind -> displayed=0, nothing retiring yet
        assert_eq!(ring.enqueue_present(0), None);
        let (idx, frame, exp_v) = ring.take_for_bind().expect("frame 0");
        assert_eq!(idx, 0);
        assert_eq!(frame.fourcc, DRM_FORMAT_NV12);
        assert_eq!(exp_v, None);
        assert_eq!(ring.on_post_vsync_swap(), None);

        // Two frames arrive before next tick: 1 is dropped immediately (latest-frame-wins), 2 kept
        assert_eq!(ring.enqueue_present(1), None);
        assert_eq!(ring.enqueue_present(2), Some(1));

        // Bind 2 -> old displayed (0) is queued for post-VSYNC release (NOT released yet!)
        let (idx2, frame2, _) = ring.take_for_bind().expect("frame 2");
        assert_eq!(idx2, 2);
        assert_eq!(frame2.dmabuf_fd, 12);
        assert_eq!(ring.on_post_vsync_swap(), Some(0));
        assert_eq!(ring.on_post_vsync_swap(), None);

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
        assert_eq!(rel2, [None, Some(2), None]);
        assert_eq!(ring.enqueue_present(0), None);
        let (_, yframe, yv) = ring.take_for_bind().expect("yu12 frame");
        assert_eq!(yframe.fourcc, DRM_FORMAT_YUV420);
        assert_eq!(yv, Some(480_000));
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
        let mut eng = KodoEngine::new();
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
}
