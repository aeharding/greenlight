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

use greenlight_carplay::Entity;
use greenlight_compositor::ui::{ActiveView, HomeTile, SettingsTab};
use greenlight_daemon::system_lifecycle::{
    InstallMode, SafetyInterlockBlock, SystemLifecycleSnapshot, SystemStorageMode,
    SystemTransitionKind, SystemTransitionState, UsbKeyKind as DaemonUsbKeyKind,
};
use greenlight_daemon::vehicle_hal_ipc::HudGuidanceSource;
use greenlight_hal::{TunerBand, TunerEvent};
use greenlight_kodo::platform::{
    ExternalVideoFrame, DRM_FORMAT_NV12, DRM_FORMAT_RGB565, DRM_FORMAT_YUV420,
};
use greenlight_kodo::state::{
    AudioSource, InterlockBlockReason, KodoEngine, KodoInput, LifecycleOpKind, LifecycleOpState,
    Screen, SettingCategoryId, SettingsZone, StackStr, StorageMode as KodoStorageMode,
    SystemLifecycleUiState, UsbKeyKind as KodoUsbKeyKind, VerifiedUsbKeyUi, CAT_CARPLAY,
    CAT_DISPLAY, CAT_SYSTEM, HOME_STOP_CARPLAY, HOME_STOP_FM, HOME_STOP_MAPS, HOME_STOP_SETTINGS,
};

/// Fixed capacity of the zero-alloc post-VSYNC DMABUF retirement queue (CODA960 uses 8 buffers).
pub const MAX_RETIRING_DMABUFS: usize = 16;

/// Geometry descriptor for a registered zero-copy DMABUF capture ring (`video.sock` or `camera.sock`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmabufGeometry {
    pub width: u32,
    pub height: u32,
    pub y_stride: u32,
    pub u_offset: u32,
    /// `0` signals `DRM_FORMAT_NV12` when `fourcc == 0`; non-zero signals 3-plane `YU12`.
    pub v_offset: u32,
    pub uv_stride: u32,
    /// Explicit DRM fourcc (`0` = legacy inference from `v_offset`; e.g. `DRM_FORMAT_RGB565`).
    pub fourcc: u32,
}

impl DmabufGeometry {
    /// Resolve explicit or legacy-inferred DRM fourcc.
    pub fn resolved_fourcc(self) -> u32 {
        if self.fourcc != 0 {
            self.fourcc
        } else if self.v_offset == 0 {
            DRM_FORMAT_NV12
        } else {
            DRM_FORMAT_YUV420
        }
    }

    /// Construct a 1-plane packed `DRM_FORMAT_RGB565` (`'RG16'`) geometry (IPU2 IC rear camera).
    #[allow(dead_code)] // Used by unit tests and camera IPC wiring
    pub fn rgb565(width: u32, height: u32, stride: u32) -> Self {
        Self {
            width,
            height,
            y_stride: stride,
            u_offset: 0,
            v_offset: 0,
            uv_stride: 0,
            fourcc: DRM_FORMAT_RGB565,
        }
    }

    /// Returns `true` when the EGLImage must bind to `GL_TEXTURE_EXTERNAL_OES` (`NV12`/`YU12`),
    /// or `false` when it binds to `GL_TEXTURE_2D` (`DRM_FORMAT_RGB565`).
    #[allow(dead_code)]
    pub fn is_external_oes(self) -> bool {
        self.resolved_fourcc() != DRM_FORMAT_RGB565
    }

    #[allow(dead_code)]
    pub fn format_name(self) -> &'static str {
        match self.resolved_fourcc() {
            DRM_FORMAT_RGB565 => "RG16",
            DRM_FORMAT_NV12 => "NV12",
            DRM_FORMAT_YUV420 => "YU12",
            _ => "UNKNOWN",
        }
    }

    pub fn to_external_frame(self, dmabuf_fd: i32) -> (ExternalVideoFrame, Option<u32>) {
        let fourcc = self.resolved_fourcc();
        match fourcc {
            DRM_FORMAT_RGB565 => (
                ExternalVideoFrame {
                    dmabuf_fd,
                    width: self.width,
                    height: self.height,
                    fourcc: DRM_FORMAT_RGB565,
                    y_stride: self.y_stride,
                    uv_offset: 0,
                    uv_stride: 0,
                },
                None,
            ),
            DRM_FORMAT_NV12 => (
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
            ),
            DRM_FORMAT_YUV420 => (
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
            ),
            other => (
                ExternalVideoFrame {
                    dmabuf_fd,
                    width: self.width,
                    height: self.height,
                    fourcc: other,
                    y_stride: self.y_stride,
                    uv_offset: self.u_offset,
                    uv_stride: self.uv_stride,
                },
                None,
            ),
        }
    }
}

/// Map a daemon [`SafetyInterlockBlock`] + live motion state 1:1 onto Kodo's zero-alloc
/// [`InterlockBlockReason`] (`#54` <-> `#55`).
fn map_interlock_block(block: SafetyInterlockBlock, vehicle_moving: bool) -> InterlockBlockReason {
    match block {
        SafetyInterlockBlock::InReverse => InterlockBlockReason::ReverseEngaged,
        SafetyInterlockBlock::NotParked => {
            if vehicle_moving {
                InterlockBlockReason::VehicleMoving
            } else {
                InterlockBlockReason::NotParked
            }
        }
        SafetyInterlockBlock::TelemetryUnavailable => InterlockBlockReason::VipTelemetryStale,
        SafetyInterlockBlock::AccOff => InterlockBlockReason::AccOff,
        SafetyInterlockBlock::LowBattery => InterlockBlockReason::LowBattery,
        SafetyInterlockBlock::BackupUnverified => InterlockBlockReason::BackupUnverified,
        SafetyInterlockBlock::Busy => InterlockBlockReason::Busy,
    }
}

fn map_transition_kind(kind: SystemTransitionKind) -> LifecycleOpKind {
    match kind {
        SystemTransitionKind::RebootToStock => LifecycleOpKind::RebootToStock,
        SystemTransitionKind::Uninstall => LifecycleOpKind::Uninstall,
        SystemTransitionKind::Update => LifecycleOpKind::UsbUpdate,
    }
}

/// Convert Track 3's authoritative [`SystemLifecycleSnapshot`] into Track 4's zero-allocation
/// `Copy` [`SystemLifecycleUiState`] with strict fail-closed semantics (`#54` <-> `#55`).
pub fn lifecycle_snapshot_to_kodo_ui(snap: &SystemLifecycleSnapshot) -> SystemLifecycleUiState {
    let storage_mode = match snap.storage_mode {
        SystemStorageMode::InternalPersistent => KodoStorageMode::InternalPersistent,
        SystemStorageMode::SdCardData => KodoStorageMode::SdCardGlData,
        SystemStorageMode::LiveUsbPersistent => KodoStorageMode::LiveUsbPersistent,
        SystemStorageMode::TemporaryRam => KodoStorageMode::RamOnly,
    };

    // 1:1 parity with VehicleSafetyTelemetry::evaluate_blocks() (#54 <-> #55):
    // True whenever no live Reverse, vehicle motion, explicit unparked gear/brake, or
    // missing/stale VIP telemetry block is active — so stationary ACC-ON driveways (engine off),
    // 6MT cars without PRNDL Park, and live-VIP bench CMUs render unlocked System rows while
    // moving, unparked, Reverse, or dead/stale-VIP states remain strictly fail-closed.
    let vehicle_parked = !snap.interlocks.reverse_active
        && !snap.vehicle_moving
        && snap.interlocks.parked != Some(false)
        && !snap
            .interlocks
            .block_reasons
            .contains(&SafetyInterlockBlock::NotParked)
        && !snap
            .interlocks
            .block_reasons
            .contains(&SafetyInterlockBlock::TelemetryUnavailable);

    let interlock_block = snap
        .interlocks
        .block_reasons
        .first()
        .copied()
        .map(|b| map_interlock_block(b, snap.vehicle_moving));

    let usb_key = snap.usb_key.as_ref().map(|k| {
        let kind = match k.kind {
            DaemonUsbKeyKind::Update => KodoUsbKeyKind::Update,
            DaemonUsbKeyKind::Reinstall => KodoUsbKeyKind::Reinstall,
        };
        VerifiedUsbKeyUi::new(kind, &k.version, k.inserted_after_boot)
    });

    let op_state = match snap.transition {
        SystemTransitionState::Idle => LifecycleOpState::Idle,
        SystemTransitionState::InProgress { kind, progress_pct } => LifecycleOpState::InProgress {
            op: map_transition_kind(kind),
            progress_pct,
        },
        SystemTransitionState::Complete { kind } => LifecycleOpState::Complete {
            op: map_transition_kind(kind),
        },
        SystemTransitionState::Blocked { kind, reason } => LifecycleOpState::Failed {
            op: map_transition_kind(kind),
            reason: Some(map_interlock_block(reason, snap.vehicle_moving)),
            detail: StackStr::from_str_trunc(reason.user_message()),
        },
    };

    SystemLifecycleUiState {
        storage_mode,
        sd_card_present: snap.sd_card_inserted,
        direct_ibc_installed: snap.install_mode == InstallMode::DirectIbc,
        first_boot_usb_notice: snap.first_boot_usb_present,
        vehicle_parked,
        speed_kph_x10: snap.interlocks.speed_kph_x10.unwrap_or(0),
        interlock_block,
        usb_key,
        op_state,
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

    /// Returns `true` strictly once the first decoded DMABUF IDR frame has been successfully
    /// bound to an `EGLImage` (`displayed_idx.is_some()`), preventing zero-frame black blinks
    /// between `VideoEvent::Registered` and the first decoded H.264 IDR frame (`#43`).
    pub fn has_bound_frame(&self) -> bool {
        self.is_live() && self.displayed_idx.is_some()
    }

    /// Returns `true` when the GL host may safely skip binding incoming background CarPlay
    /// DMABUF frames (settled Home with a valid frozen bokeh snapshot and at least one frame
    /// already bound, keeping the newest decoded frame queued in `pending_idx` while
    /// `enqueue_present` immediately releases superseded frames back to CODA960).
    pub fn can_skip_bg_bind(&self, renderer_skip_bg_bind: bool) -> bool {
        self.has_bound_frame() && renderer_skip_bg_bind
    }

    pub fn has_any_tracked(&self) -> bool {
        self.pending_idx.is_some() || self.displayed_idx.is_some() || self.retiring_len > 0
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

    /// Release all currently tracked (`pending`/`displayed`/`retiring`) buffer indices back to the
    /// producer while keeping the registered DMABUF FDs and geometry warm across idle periods.
    pub fn release_active_buffers(&mut self) -> Vec<u32> {
        self.drain_all_tracked()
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
/// byte conversion helper (retained for unit tests; production ARMv7 GLES2 uploads BGRA directly
/// via `KodoRenderer::upload_*_bgra_words` / `GL_EXT_texture_format_BGRA8888`).
#[cfg(test)]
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

/// Map live `KodoEngine` state onto the CPU fallback `UiRenderer` view so both GLES2 and CPU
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
            HOME_STOP_SETTINGS => HomeTile::Settings,
            _ => HomeTile::CarPlay,
        }),
        Screen::CarPlay | Screen::CarPlayStandby => ActiveView::CarPlay,
        Screen::Fm => ActiveView::Entertainment,
        Screen::Maps => ActiveView::Navigation,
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

/// Select the authoritative [`HudGuidanceSource`] for a `CarCommand::Hud` drained from
/// `DaemonSubsystems` based on `ModeArbitrator::turn_by_turn_owner()` (ensures Native Offline Maps
/// HUD updates are never misattributed to CarPlay when `Entity::Accessory` owns TBT).
pub fn subsys_hud_source_for_tbt_owner(owner: Option<Entity>) -> HudGuidanceSource {
    match owner {
        Some(Entity::Accessory) => HudGuidanceSource::NativeMaps,
        _ => HudGuidanceSource::CarPlay,
    }
}

/// Apply a live VIP SPI `VBS_RADIO` [`TunerEvent`] onto `KodoEngine`, preserving any existing
/// UART5 RS-485 `pty`/`rt` fields on the same frequency and clearing stale RDS on station change.
pub fn apply_vip_tuner_event(ev: &TunerEvent, engine: &mut KodoEngine) {
    let TunerEvent::Tuned {
        band: TunerBand::Fm,
        freq_khz,
        stereo,
        station_name,
        ..
    } = ev
    else {
        return;
    };
    let prev_freq = (engine.frame().tuned_freq * 1000.0).round() as u32;
    if prev_freq != *freq_khz {
        engine.set_tuned_freq_silent(*freq_khz);
        engine.clear_live_rds();
    }
    if station_name.is_some() || engine.live_rds().is_some_and(|r| r.freq_khz == *freq_khz) {
        let (prev_ps, prev_pty, prev_rt) = engine
            .live_rds()
            .filter(|r| r.freq_khz == *freq_khz)
            .map(|r| {
                (
                    (!r.ps.as_str().is_empty()).then(|| r.ps.as_str().to_string()),
                    (!r.pty.as_str().is_empty()).then(|| r.pty.as_str().to_string()),
                    (!r.rt.as_str().is_empty()).then(|| r.rt.as_str().to_string()),
                )
            })
            .unwrap_or((None, None, None));
        engine.set_live_rds(
            *freq_khz,
            station_name.as_deref().or(prev_ps.as_deref()),
            prev_pty.as_deref(),
            prev_rt.as_deref(),
            *stereo,
        );
    }
}

// ============================================================================
// Linux ARMv7 Hardware GLES2 Host (`DrmEglSurface` + `EglDmabufImporter` + `KodoRenderer`)
// ============================================================================

#[cfg(target_os = "linux")]
pub mod linux_gles {
    use super::*;
    use crate::video_ipc::{RegisterBuffersMsg, RegisterBuffersV2Msg, VideoIpcServer};
    use greenlight_kodo::msdf::MsdfAtlas;
    use greenlight_kodo::platform::drm_egl::{DrmEglSurface, EglDmabufImporter};
    use greenlight_kodo::platform::{GlSurface, SwapTelemetry};
    use greenlight_kodo::renderer::gl::{GLuint, Gl};
    use greenlight_kodo::renderer::KodoRenderer;
    use std::os::unix::io::RawFd;
    use std::path::Path;
    use std::thread;
    use std::time::{Duration, Instant};

    const ETNAVIV_RENDER_NODE: &str = "/dev/dri/renderD128";

    /// Self-contained Linux ARMv7 Kodo Obsidian v1.3 GLES2 + DRM/GBM/EGL compositor host.
    ///
    /// Threading contract: create, render, swap, and drop on the single UI compositor thread
    /// so Mesa `etnaviv` EGL context thread-locality is never violated.
    ///
    /// Drop order (enforced by field order + explicit `Drop`):
    /// 1. `renderer` deletes GL programs/FBOs/VBOs/textures while EGL context is current.
    /// 2. `dmabuf_importer` & `camera_dmabuf_importer` destroy cached `EGLImageKHR` handles
    ///    BEFORE `dmabuf_ring` / `camera_dmabuf_ring` fds close.
    /// 3. `surface` restores CRTC, destroys EGL surface/context, and releases `Arc<EglDisplayOwner>`.
    pub struct KodoGlesHost {
        renderer: KodoRenderer,
        dmabuf_importer: Option<EglDmabufImporter>,
        camera_dmabuf_importer: Option<EglDmabufImporter>,
        surface: DrmEglSurface,
        tex_carplay_ext: GLuint,
        tex_reverse_ext: GLuint,
        dmabuf_ring: DmabufVideoRing,
        camera_dmabuf_ring: DmabufVideoRing,
        camera_dmabuf_consec_bind_errs: u8,
        reverse_preempted: bool,
        profile_init: bool,
        profile_frames_logged: u8,
        frames_swapped: u32,
    }

    impl KodoGlesHost {
        /// Attempt to open Vivante GC2000 `etnaviv` + `imx-drm` kmsro GLES2 display and compile
        /// all Kodo Obsidian v1.3 shaders once at boot.
        ///
        /// Returns `Err(...)` if `GREENLIGHT_UI=legacy`, `/dev/dri/renderD128` never appears
        /// within 500 ms, or Mesa EGL/GLES2 libraries are not present (triggering clean CPU fallback).
        pub fn try_open() -> Result<Self, String> {
            let profile = std::env::var_os("GREENLIGHT_KODO_PROFILE_INIT").is_some();
            let t_open = Instant::now();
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
                thread::sleep(Duration::from_millis(5));
            }
            if !Path::new(ETNAVIV_RENDER_NODE).exists() {
                return Err(format!(
                    "{ETNAVIV_RENDER_NODE} not present after {} ms (etnaviv unavailable)",
                    wait_t0.elapsed().as_millis()
                ));
            }
            let wait_ms = wait_t0.elapsed().as_secs_f64() * 1000.0;

            let t_surf = Instant::now();
            let surface = DrmEglSurface::open()?;
            let surf_ms = t_surf.elapsed().as_secs_f64() * 1000.0;

            let t_gl = Instant::now();
            let gl = Gl::load_with(|name| surface.get_proc_address(name))?;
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
            let dmabuf_importer = match surface.create_dmabuf_importer() {
                Ok(imp) => Some(imp),
                Err(e) => {
                    gl_warn!("GREENLIGHT_KODO_DMABUF_INIT_WARN: {e} (falling back to SHM CarPlay)");
                    None
                }
            };
            // Separate importer for Reverse Camera RG16 DMABUFs so CarPlay disconnect/reconfig
            // imp.clear() NEVER evicts live FMVSS 111 Reverse Camera EGLImages (and vice versa).
            let camera_dmabuf_importer = if dmabuf_importer.is_some() {
                match surface.create_dmabuf_importer() {
                    Ok(imp) => Some(imp),
                    Err(e) => {
                        gl_warn!("GREENLIGHT_KODO_CAM_DMABUF_INIT_WARN: {e} (falling back to SHM Camera)");
                        None
                    }
                }
            } else {
                None
            };
            let imp_ms = t_imp.elapsed().as_secs_f64() * 1000.0;

            if profile {
                gl_log!(
                    "KODO_PROFILE_HOST: renderd_wait={wait_ms:.2}ms surface_open={surf_ms:.2}ms gl_load={gl_ms:.2}ms renderer_new={ren_ms:.2}ms dmabuf_imp={imp_ms:.2}ms scratch=0.00ms try_open_total={:.2}ms",
                    t_open.elapsed().as_secs_f64() * 1000.0
                );
            }

            gl_log!(
                "GREENLIGHT_DRM_READY: {} {}x{}@60Hz (kodo-gles2: {})",
                surface.card_path(),
                surface.width(),
                surface.height(),
                surface.renderer_info()
            );
            gl_log!(
                "GREENLIGHT_KODO_GLES2_READY: {} | oes_ext={} | bgra_ext={} | dmabuf_importer={} | cam_dmabuf={}",
                surface.renderer_info(),
                renderer.gl().has_external_oes,
                renderer.gl().has_bgra_ext,
                dmabuf_importer.is_some(),
                camera_dmabuf_importer.is_some()
            );

            Ok(Self {
                renderer,
                dmabuf_importer,
                camera_dmabuf_importer,
                surface,
                tex_carplay_ext,
                tex_reverse_ext,
                dmabuf_ring: DmabufVideoRing::default(),
                camera_dmabuf_ring: DmabufVideoRing::default(),
                camera_dmabuf_consec_bind_errs: 0,
                reverse_preempted: false,
                profile_init: profile,
                profile_frames_logged: 0,
                frames_swapped: 0,
            })
        }

        pub fn has_dmabuf_importer(&self) -> bool {
            self.dmabuf_importer.is_some()
        }

        /// Returns `true` strictly once the first decoded CODA960 DMABUF IDR frame has been
        /// successfully bound to `GL_TEXTURE_EXTERNAL_OES`, guaranteeing zero-blink CarPlay
        /// rack-focus attach (`#43`).
        pub fn dmabuf_stream_live(&self) -> bool {
            self.dmabuf_ring.has_bound_frame() && self.dmabuf_importer.is_some()
        }

        pub fn register_dmabufs(
            &mut self,
            info: RegisterBuffersMsg,
            fds: Vec<RawFd>,
            ipc: Option<&VideoIpcServer>,
        ) {
            // Detach external OES binding without wiping any retained Home blur so re-attaching
            // CarPlay after Home/Reverse never flashes black before the first fresh IDR binds!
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
                fourcc: 0,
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
            gl_log!(
                "GREENLIGHT_KODO_DMABUF_REGISTERED: count={} {}x{} stride={} format={}",
                self.dmabuf_ring.registered_fds().len(),
                info.width,
                info.height,
                info.y_stride,
                if info.v_offset == 0 { "NV12" } else { "YU12" }
            );
        }

        pub fn clear_dmabufs(&mut self, ipc: Option<&VideoIpcServer>) -> bool {
            let was_live = self.dmabuf_ring.is_live();
            self.renderer.reset_carplay_to_black();
            self.detach_dmabuf_ring(ipc);
            was_live
        }

        /// Snapshot the active CarPlay frame into the renderer-owned 100x60 Kawase blur FBO
        /// BEFORE closing DMABUF FDs on a transient stream stop (CarPlay -> Home / Reverse while
        /// the session stays connected). Keeps Home's frosted-glass CarPlay backdrop lush and
        /// vibrant with ZERO black cut, ZERO redundant detach snapshots, and ZERO leaked DMABUF FDs!
        pub fn clear_dmabufs_preserving_blur(
            &mut self,
            ipc: Option<&VideoIpcServer>,
            day_w: f32,
        ) -> bool {
            if !self.dmabuf_ring.is_live() {
                return false;
            }
            self.renderer.snapshot_carplay_blur_before_detach(day_w);
            self.renderer.set_external_carplay_texture(None);
            self.detach_dmabuf_ring(ipc);
            true
        }

        /// Explicitly wipe CarPlay underlay & retained Home blur back to black on true disconnect.
        pub fn reset_carplay_to_black(&mut self) {
            self.renderer.reset_carplay_to_black();
        }

        fn detach_dmabuf_ring(&mut self, ipc: Option<&VideoIpcServer>) {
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
            // Settled Home with a valid frozen bokeh snapshot never samples `tex_carplay_ext`:
            // skip redundant GL DMABUF rebinds to eliminate hidden-stream DDR/AXI contention while
            // keeping the latest CODA960 frame queued in `dmabuf_ring` for <16 ms CarPlay resume.
            if self
                .dmabuf_ring
                .can_skip_bg_bind(self.renderer.should_skip_bg_carplay_bind())
            {
                return None;
            }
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
                    gl_warn!("GREENLIGHT_KODO_DMABUF_BIND_ERR(idx={idx}): {e}");
                    if let Some(bad_idx) = self.dmabuf_ring.reject_pending(idx)
                        && let Some(ipc) = ipc
                    {
                        ipc.send_release(bad_idx);
                    }
                    None
                }
            }
        }

        /// Returns `true` when the isolated Reverse Camera DMABUF EGL importer is available.
        #[allow(dead_code)] // Wired into supervisor.rs camera IPC once Drive #8 renderer merges
        pub fn has_camera_dmabuf_importer(&self) -> bool {
            self.camera_dmabuf_importer.is_some()
        }

        /// Returns `true` strictly once the first IPU2 IC `RG16` camera DMABUF frame has been
        /// bound to `GL_TEXTURE_2D` (zero black/garbage frames before first capture arrives).
        pub fn camera_dmabuf_stream_live(&self) -> bool {
            self.camera_dmabuf_ring.has_bound_frame() && self.camera_dmabuf_importer.is_some()
        }

        /// Register an IPU2 IC `RG16` (`DRM_FORMAT_RGB565` 800x480) zero-copy camera DMABUF pool
        /// from `/run/greenlight/camera.sock`, completely isolated from CarPlay's DMABUF pool.
        pub fn register_camera_dmabufs(
            &mut self,
            info: RegisterBuffersV2Msg,
            fds: Vec<RawFd>,
            cam_ipc: Option<&VideoIpcServer>,
        ) {
            self.renderer.set_external_reverse_texture(None);
            if let Some(ref mut imp) = self.camera_dmabuf_importer {
                imp.clear();
            }
            self.camera_dmabuf_consec_bind_errs = 0;
            let geom = DmabufGeometry {
                width: info.width,
                height: info.height,
                y_stride: info.y_stride,
                u_offset: info.u_offset,
                v_offset: info.v_offset,
                uv_stride: info.uv_stride,
                fourcc: info.fourcc,
            };
            let (old_fds, released) = self.camera_dmabuf_ring.register(geom, fds);
            if let Some(ipc) = cam_ipc {
                for idx in released {
                    ipc.send_release(idx);
                }
            }
            for fd in old_fds {
                unsafe {
                    libc::close(fd);
                }
            }
            gl_log!(
                "GREENLIGHT_KODO_CAM_DMABUF_REGISTERED: count={} {}x{} stride={} format={}",
                self.camera_dmabuf_ring.registered_fds().len(),
                info.width,
                info.height,
                info.y_stride,
                geom.format_name()
            );
        }

        /// Detach and release all zero-copy camera DMABUF resources and reset Reverse texture
        /// to 1x1 black (FMVSS 111: never leave a stale frame or leaked FD on stop/reconnect).
        pub fn clear_camera_dmabufs(&mut self, cam_ipc: Option<&VideoIpcServer>) -> bool {
            let was_live = self.camera_dmabuf_ring.is_live();
            self.renderer.reset_reverse_to_black();
            if let Some(ref mut imp) = self.camera_dmabuf_importer {
                imp.clear();
            }
            self.camera_dmabuf_consec_bind_errs = 0;
            let (old_fds, released) = self.camera_dmabuf_ring.clear();
            if let Some(ipc) = cam_ipc {
                for idx in released {
                    ipc.send_release(idx);
                }
            }
            for fd in old_fds {
                unsafe {
                    libc::close(fd);
                }
            }
            was_live
        }

        /// Detach the external Reverse texture back to black and release any active camera DMABUF
        /// indices back to `greenlight-v4l2-cam` when Reverse exits or loses lock (keeps the 4
        /// DMABUF FDs and cached `EGLImageKHR` handles warm so re-entry binds in `<0.05 ms`!).
        pub fn release_active_camera_dmabufs(&mut self, cam_ipc: Option<&VideoIpcServer>) {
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
            buf_idx: u32,
            cam_ipc: Option<&VideoIpcServer>,
        ) {
            if let Some(dropped) = self.camera_dmabuf_ring.enqueue_present(buf_idx)
                && let Some(ipc) = cam_ipc
            {
                ipc.send_release(dropped);
            }
        }

        /// Returns `true` after repeated consecutive EGLImage bind failures so the supervisor can
        /// close `camera.sock` and let `greenlight-v4l2-cam` self-heal to 2-slot RGB565 SHM.
        pub fn camera_dmabuf_permanently_failed(&self) -> bool {
            self.camera_dmabuf_consec_bind_errs >= 4
        }

        /// Bind the latest pending camera DMABUF frame to `GL_TEXTURE_2D` (`RG16`) before rendering.
        /// Two-phase commit: mutates ring ownership ONLY after `bind_frame_with_v_offset()` returns
        /// `Ok(())`; on `Err`, preserves the prior frame and immediately releases `idx` back to V4L2.
        pub fn bind_pending_camera_dmabuf(
            &mut self,
            cam_ipc: Option<&VideoIpcServer>,
        ) -> Option<u32> {
            let importer = self.camera_dmabuf_importer.as_mut()?;
            let (idx, frame, exp_v) = self.camera_dmabuf_ring.peek_pending()?;
            let is_oes = frame.fourcc != DRM_FORMAT_RGB565;
            match importer.bind_frame_with_v_offset(&frame, exp_v, self.tex_reverse_ext) {
                Ok(()) => {
                    self.camera_dmabuf_consec_bind_errs = 0;
                    self.camera_dmabuf_ring.commit_bound(idx);
                    self.renderer
                        .set_external_reverse_texture(Some((self.tex_reverse_ext, is_oes)));
                    Some(idx)
                }
                Err(e) => {
                    self.camera_dmabuf_consec_bind_errs =
                        self.camera_dmabuf_consec_bind_errs.saturating_add(1);
                    gl_warn!("GREENLIGHT_KODO_CAM_DMABUF_BIND_ERR(idx={idx}): {e}");
                    if let Some(bad_idx) = self.camera_dmabuf_ring.reject_pending(idx)
                        && let Some(ipc) = cam_ipc
                    {
                        ipc.send_release(bad_idx);
                    }
                    None
                }
            }
        }

        /// Upload a fallback SW-decoded CarPlay BGRA frame (when CODA960 DMABUF is not active)
        /// directly via `GL_EXT_texture_format_BGRA8888` (zero CPU swizzle on Vivante GC2000;
        /// automatic safe `GL_RGBA` fallback if the extension is absent).
        pub fn upload_projection_bgra(&mut self, words: &[u32]) {
            self.renderer.set_external_carplay_texture(None);
            self.renderer.upload_carplay_bgra_words(words);
        }

        /// Upload a live ADV7180/ADV7182 backup camera BGRA frame directly via
        /// `GL_EXT_texture_format_BGRA8888`, eliminating the 1.54 MiB scalar BGRA->RGBA CPU swizzle.
        pub fn upload_camera_bgra(&mut self, words: &[u32]) {
            self.renderer.set_external_reverse_texture(None);
            self.renderer.upload_reverse_bgra_words(words);
        }

        /// Upload a live native `width x height` 16-bit `RGB565` (`GL_RGB` / `GL_UNSIGNED_SHORT_5_6_5`)
        /// backup camera frame directly from a lock-free 2-slot ping-pong SHM slice (zero `cam_buf`
        /// memcpy, `-55%` upload/tiling traffic vs 800x480 BGRA8888, ping-pong `tex_reverse [2]`).
        pub fn upload_camera_rgb565(&mut self, width: u32, height: u32, rgb565_bytes: &[u8]) {
            self.renderer.set_external_reverse_texture(None);
            self.renderer
                .upload_reverse_rgb565(width, height, rgb565_bytes);
        }

        /// Clear the Reverse camera texture back to 1x1 pure opaque black in `< 0.05 ms`
        /// (FMVSS 111 P0-5: never show a stale frozen frame when `!cam_live`, zero heap allocs).
        pub fn clear_camera_to_black(&mut self) {
            self.renderer.reset_reverse_to_black();
        }

        /// Render one Kodo Obsidian v1.3 frame on Vivante GC2000 and swap on hardware LVDS VSYNC.
        /// Releases all superseded CODA960 DMABUF indices back to `greenlight-vpu` ONLY AFTER VSYNC!
        pub fn render_and_swap(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&VideoIpcServer>,
            map_frame: Option<&greenlight_maps::ViewportFrame>,
        ) -> Result<SwapTelemetry, String> {
            self.render_and_swap_with_camera(engine, rev_hw, ipc, None, map_frame)
        }

        /// Render one Kodo Obsidian v1.3 frame and swap on hardware LVDS VSYNC, releasing BOTH
        /// CarPlay (`ipc`) and Reverse Camera (`cam_ipc`) superseded DMABUFs strictly AFTER VSYNC!
        pub fn render_and_swap_with_camera(
            &mut self,
            engine: &KodoEngine,
            rev_hw: bool,
            ipc: Option<&VideoIpcServer>,
            cam_ipc: Option<&VideoIpcServer>,
            map_frame: Option<&greenlight_maps::ViewportFrame>,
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

            let t_ren = Instant::now();
            self.renderer.render_frame_with_map(engine, 0, map_frame);
            let t_swap = Instant::now();
            let telem = self.surface.swap_buffers()?;
            if self.profile_init && self.profile_frames_logged < 3 {
                let ren_ms = t_swap.duration_since(t_ren).as_secs_f64() * 1000.0;
                let swap_ms = t_swap.elapsed().as_secs_f64() * 1000.0;
                let st = self.renderer.last_stats();
                gl_log!(
                    "KODO_PROFILE_FRAME[{}]: render={ren_ms:.2}ms swap={swap_ms:.2}ms draws={} rib_v={} txt_v={} kawase={} rev={rev_hw}",
                    self.profile_frames_logged, st.draw_calls, st.ribbon_verts, st.text_verts, st.kawase_ran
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
            // Incrementally warm 1 deferred shader/FBO/VBO-slot per settled idle Home frame OR
            // settled direct-blit CarPlay frame (5 ms GPU -> 11 ms idle headroom!), then warm
            // Mesa `etnaviv` NV12 shader variants (`kawase_ext` + `composite_ext`, 1x1 px into
            // scratch `fbo_blur_c`) so Reverse->CarPlay Cycle 1 & CarPlay->Home have 0 JIT stalls!
            let frame = engine.frame();
            let settled_home_idle = frame.wake >= 0.96 && frame.cp_w <= 0.001;
            let settled_direct_cp = frame.screen == Screen::CarPlay
                && frame.cp_unblur >= 0.999
                && self.dmabuf_ring.has_bound_frame()
                && self.frames_swapped >= 4;
            if !rev_hw && self.frames_swapped >= 2 {
                if !self.renderer.is_all_warmed() && (settled_home_idle || settled_direct_cp) {
                    self.renderer.warm_next_deferred();
                } else if settled_direct_cp && !self.renderer.are_external_nv12_variants_warmed() {
                    self.renderer.warm_next_external_nv12_variant();
                }
            }
            Ok(telem)
        }
    }

    impl Drop for KodoGlesHost {
        fn drop(&mut self) {
            self.renderer.set_external_carplay_texture(None);
            self.renderer.set_external_reverse_texture(None);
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
            let (old_fds, _) = self.dmabuf_ring.clear();
            for fd in old_fds {
                unsafe {
                    libc::close(fd);
                }
            }
            let (old_cam_fds, _) = self.camera_dmabuf_ring.clear();
            for fd in old_cam_fds {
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
            fourcc: 0,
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
            fourcc: 0,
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
            fourcc: 0,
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
    fn vip_tuner_event_updates_kodo_and_preserves_same_freq_uart5_rds() {
        let mut eng = KodoEngine::new_live();
        eng.set_tuned_freq_silent(89_900);
        eng.set_live_rds(89_900, None, Some("Public"), Some("Jazz Night"), true);

        // Same-frequency VIP VBS_RADIO PSN preserves UART5 PTY + RadioText
        apply_vip_tuner_event(
            &TunerEvent::Tuned {
                band: TunerBand::Fm,
                freq_khz: 89_900,
                signal_strength: 80,
                stereo: true,
                station_name: Some("WORT".into()),
            },
            &mut eng,
        );
        let rds = eng.live_rds().expect("live rds retained");
        assert_eq!(rds.freq_khz, 89_900);
        assert_eq!(rds.ps.as_str(), "WORT");
        assert_eq!(rds.pty.as_str(), "Public");
        assert_eq!(rds.rt.as_str(), "Jazz Night");

        // Tuning to a new frequency clears stale RDS before applying the new station's PSN
        apply_vip_tuner_event(
            &TunerEvent::Tuned {
                band: TunerBand::Fm,
                freq_khz: 93_100,
                signal_strength: 70,
                stereo: false,
                station_name: Some("WZEE".into()),
            },
            &mut eng,
        );
        assert_eq!((eng.frame().tuned_freq * 1000.0).round() as u32, 93_100);
        let rds2 = eng.live_rds().expect("new station psn");
        assert_eq!(rds2.ps.as_str(), "WZEE");
        assert!(rds2.rt.as_str().is_empty());
        assert!(!rds2.stereo);
    }

    #[test]
    fn subsys_hud_source_matches_tbt_owner_for_native_maps_vs_carplay() {
        assert_eq!(
            subsys_hud_source_for_tbt_owner(Some(Entity::Accessory)),
            HudGuidanceSource::NativeMaps
        );
        assert_eq!(
            subsys_hud_source_for_tbt_owner(Some(Entity::Controller)),
            HudGuidanceSource::CarPlay
        );
        assert_eq!(
            subsys_hud_source_for_tbt_owner(None),
            HudGuidanceSource::CarPlay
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
    fn dmabuf_ring_gates_stream_live_strictly_on_first_bound_idr_and_clears_on_disconnect() {
        let mut ring = DmabufVideoRing::default();
        assert!(!ring.is_live());
        assert!(!ring.has_bound_frame());

        let nv12 = DmabufGeometry {
            width: 800,
            height: 480,
            y_stride: 800,
            u_offset: 384_000,
            v_offset: 0,
            uv_stride: 800,
            fourcc: 0,
        };
        // Registering an empty DMABUF pool MUST NOT mark stream live for CarPlay attach (#43)!
        let _ = ring.register(nv12, vec![30, 31, 32]);
        assert!(ring.is_live());
        assert!(
            !ring.has_bound_frame(),
            "empty registered DMABUF pool must stay false until first decoded IDR binds"
        );

        // Enqueuing a frame that fails EGLImage bind still keeps has_bound_frame() == false!
        assert_eq!(ring.enqueue_present(0), None);
        assert!(!ring.has_bound_frame());
        assert_eq!(ring.reject_pending(0), Some(0));
        assert!(!ring.has_bound_frame());

        // First successfully bound IDR flips has_bound_frame() -> true (0 black frames!)
        assert_eq!(ring.enqueue_present(1), None);
        let (idx, _, _) = ring.peek_pending().unwrap();
        assert_eq!(idx, 1);
        ring.commit_bound(idx);
        assert!(ring.has_bound_frame());

        // Disconnect / VideoEvent::Stopped clears has_bound_frame() immediately (zero stale frame)
        let (old_fds, released) = ring.clear();
        assert_eq!(old_fds, vec![30, 31, 32]);
        assert_eq!(released, vec![1]);
        assert!(!ring.is_live());
        assert!(!ring.has_bound_frame());
    }

    #[test]
    fn dmabuf_ring_supports_4_buffer_rg16_rear_camera_lifecycle() {
        let mut ring = DmabufVideoRing::default();
        let rg16 = DmabufGeometry::rgb565(800, 480, 1600);
        assert_eq!(rg16.resolved_fourcc(), DRM_FORMAT_RGB565);
        assert!(!rg16.is_external_oes());
        assert_eq!(rg16.format_name(), "RG16");

        let (old, rel) = ring.register(rg16, vec![40, 41, 42, 43]);
        assert!(old.is_empty());
        assert!(rel.is_empty());
        assert!(ring.is_live());
        assert!(!ring.has_bound_frame());

        // Frame 0 arrives -> binds as single-plane RG16 (uv_offset=0, uv_stride=0, explicit_v=None)
        assert_eq!(ring.enqueue_present(0), None);
        let (idx0, frame0, exp_v0) = ring.peek_pending().expect("RG16 frame 0");
        assert_eq!(idx0, 0);
        assert_eq!(frame0.dmabuf_fd, 40);
        assert_eq!(frame0.width, 800);
        assert_eq!(frame0.height, 480);
        assert_eq!(frame0.fourcc, DRM_FORMAT_RGB565);
        assert_eq!(frame0.y_stride, 1600);
        assert_eq!(frame0.uv_offset, 0);
        assert_eq!(frame0.uv_stride, 0);
        assert_eq!(exp_v0, None);
        ring.commit_bound(idx0);
        assert!(ring.has_bound_frame());
        assert_eq!(ring.on_post_vsync_swap().1, 0);

        // Frame 1 then 2 arrive before next VSYNC -> frame 1 immediately returned for QBUF!
        assert_eq!(ring.enqueue_present(1), None);
        assert_eq!(ring.enqueue_present(2), Some(1));
        let (idx2, frame2, _) = ring.peek_pending().expect("RG16 frame 2");
        assert_eq!(idx2, 2);
        assert_eq!(frame2.dmabuf_fd, 42);
        ring.commit_bound(idx2);

        // Post-VSYNC swap releases old displayed buffer 0 back to V4L2!
        let (retired, cnt) = ring.on_post_vsync_swap();
        assert_eq!(&retired[..cnt], &[0]);

        // Reverse exit releases active buffer 2 while keeping all 4 FDs warm for instant re-entry!
        assert_eq!(ring.release_active_buffers(), vec![2]);
        assert!(ring.is_live());
        assert!(!ring.has_bound_frame());
        assert_eq!(ring.registered_fds(), &[40, 41, 42, 43]);

        // Re-entering Reverse binds fresh frame 3 immediately
        assert_eq!(ring.enqueue_present(3), None);
        let (idx3, _, _) = ring.peek_pending().unwrap();
        ring.commit_bound(idx3);
        assert!(ring.has_bound_frame());

        // Clear on camera stop/disconnect releases active buffer 3 and returns all 4 FDs to close
        let (old_fds, rel_all) = ring.clear();
        assert_eq!(old_fds, vec![40, 41, 42, 43]);
        assert_eq!(rel_all, vec![3]);
        assert!(!ring.is_live());
        assert!(!ring.has_bound_frame());
    }

    #[test]
    fn phase2b_lifecycle_snapshot_maps_all_interlocks_usb_keys_and_transitions_1_to_1() {
        use greenlight_daemon::system_lifecycle::{
            VehicleSafetyInterlockSnapshot, VerifiedUsbKeyInfo,
        };
        use greenlight_kodo::state::HardKey;

        let base_interlocks = VehicleSafetyInterlockSnapshot {
            ready_for_flash: false,
            reverse_active: false,
            acc_on: true,
            speed_kph_x10: None,
            parked: None,
            vip_telemetry_fresh: false,
            battery_mv: None,
            bench_override: false,
            stock_backup_verified: false,
            block_reasons: vec![SafetyInterlockBlock::TelemetryUnavailable],
        };
        let mut snap = SystemLifecycleSnapshot {
            install_mode: InstallMode::DirectIbc,
            storage_mode: SystemStorageMode::InternalPersistent,
            storage_label: "Internal · Persistent".to_string(),
            sd_card_inserted: false,
            optional_sd_maps_present: false,
            first_boot_usb_present: true,
            vehicle_moving: false,
            uninstall_block: Some(SafetyInterlockBlock::TelemetryUnavailable),
            update_block: Some(SafetyInterlockBlock::TelemetryUnavailable),
            reboot_stock_block: Some(SafetyInterlockBlock::TelemetryUnavailable),
            usb_key: None,
            transition: SystemTransitionState::Idle,
            interlocks: base_interlocks,
        };

        // 1. Fail-closed startup with absent VIP telemetry -> vehicle_parked=false & VipTelemetryStale.
        let ui0 = lifecycle_snapshot_to_kodo_ui(&snap);
        assert_eq!(ui0.storage_mode, KodoStorageMode::InternalPersistent);
        assert!(ui0.direct_ibc_installed);
        assert!(ui0.first_boot_usb_notice);
        assert!(!ui0.vehicle_parked);
        assert_eq!(
            ui0.interlock_block,
            Some(InterlockBlockReason::VipTelemetryStale)
        );

        // 2. Parked @ 11.5 V with ACC ON & valid backup + verified USB key ->
        //    Kodo allows RebootToStock while showing LowBattery for Uninstall/Update!
        snap.interlocks.speed_kph_x10 = Some(0);
        snap.interlocks.parked = Some(true);
        snap.interlocks.battery_mv = Some(11_500);
        snap.interlocks.vip_telemetry_fresh = true;
        snap.interlocks.stock_backup_verified = true;
        snap.interlocks.block_reasons = vec![SafetyInterlockBlock::LowBattery];
        snap.usb_key = Some(VerifiedUsbKeyInfo {
            kind: DaemonUsbKeyKind::Update,
            version: "2.1.0".to_string(),
            is_newer: true,
            inserted_after_boot: true,
            board: "mazda-gen1-imx6q".to_string(),
            layout: "split-toob".to_string(),
            mount_path: "/mnt/usb".to_string(),
            manifest_sha256: "aa".repeat(32),
            kernel_rel_path: "greenlight/zImage".to_string(),
            kernel_sha256: "bb".repeat(32),
            initramfs_rel_path: None,
            initramfs_sha256: None,
            cmdline: None,
        });
        let ui_low_batt = lifecycle_snapshot_to_kodo_ui(&snap);
        assert!(ui_low_batt.vehicle_parked);
        assert_eq!(
            ui_low_batt.interlock_block,
            Some(InterlockBlockReason::LowBattery)
        );
        let usb = ui_low_batt.usb_key.expect("verified USB key");
        assert_eq!(usb.kind, KodoUsbKeyKind::Update);
        assert_eq!(usb.version.as_str(), "2.1.0");
        assert!(usb.inserted_after_boot);

        let mut eng = KodoEngine::new_live();
        eng.handle_input(KodoInput::SystemLifecycleUpdated(ui_low_batt), 1.0);
        assert_eq!(
            eng.effective_interlock_block(LifecycleOpKind::RebootToStock),
            None
        );
        assert_eq!(
            eng.effective_interlock_block(LifecycleOpKind::Uninstall),
            Some(InterlockBlockReason::LowBattery)
        );
        assert_eq!(
            eng.effective_interlock_block(LifecycleOpKind::UsbUpdate),
            Some(InterlockBlockReason::LowBattery)
        );

        // 3. Moving vehicle maps NotParked -> VehicleMoving, Busy -> Busy, Blocked -> Failed.
        snap.vehicle_moving = true;
        snap.interlocks.speed_kph_x10 = Some(250);
        snap.interlocks.parked = Some(false);
        snap.interlocks.block_reasons = vec![SafetyInterlockBlock::NotParked];
        snap.transition = SystemTransitionState::Blocked {
            kind: SystemTransitionKind::Uninstall,
            reason: SafetyInterlockBlock::Busy,
        };
        let ui_moving = lifecycle_snapshot_to_kodo_ui(&snap);
        assert!(!ui_moving.vehicle_parked);
        assert_eq!(
            ui_moving.interlock_block,
            Some(InterlockBlockReason::VehicleMoving)
        );
        assert!(matches!(
            ui_moving.op_state,
            LifecycleOpState::Failed {
                op: LifecycleOpKind::Uninstall,
                reason: Some(InterlockBlockReason::Busy),
                ..
            }
        ));

        // 4. KeyRelease(CommanderPush) cleanly feeds into KodoEngine without panicking.
        eng.handle_input(KodoInput::KeyRelease(HardKey::CommanderPush), 1.1);
    }

    #[test]
    fn phase2b_kodo_bridge_allows_acc_on_driveway_and_gates_moving_or_stale_vip() {
        use greenlight_daemon::system_lifecycle::{
            STOCK_FFX00_BACKUP_BYTES, SystemLifecycleController, UsbKeyVerifier,
        };
        use greenlight_kodo::state::SettingRowId;

        let dir = std::env::temp_dir().join(format!("gl-kodo-bridge-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let backup = dir.join("ffx00-stock.bin");
        let mut raw = vec![0u8; STOCK_FFX00_BACKUP_BYTES as usize];
        raw[0..4].copy_from_slice(b"TOOB");
        raw[4..8].copy_from_slice(&1u32.to_le_bytes());
        let off = 0x40;
        raw[off..off + 4].copy_from_slice(&0u32.to_le_bytes());
        raw[off + 4..off + 8].copy_from_slice(&20u32.to_le_bytes());
        raw[off + 8..off + 12].copy_from_slice(&4096u32.to_le_bytes());
        raw[off + 12..off + 16].copy_from_slice(&1u32.to_le_bytes());
        raw[off + 16..off + 20].copy_from_slice(&8u32.to_le_bytes());
        raw[512 + 0x24..512 + 0x28].copy_from_slice(&0x016f_2818u32.to_le_bytes());
        std::fs::write(&backup, raw).unwrap();

        let mut ctrl = SystemLifecycleController::new(
            InstallMode::DirectIbc,
            false,
            backup,
            None,
            UsbKeyVerifier::production_default(),
        );
        ctrl.telemetry_mut().atod_calibrated = true;
        let mut eng = KodoEngine::new_live();

        // 1. Before VIP hello -> fail-closed ("Park Required" / VipTelemetryStale).
        let ui_cold = lifecycle_snapshot_to_kodo_ui(&ctrl.snapshot(1_000));
        assert!(!ui_cold.vehicle_parked);
        assert_eq!(
            ui_cold.interlock_block,
            Some(InterlockBlockReason::VipTelemetryStale)
        );
        eng.handle_input(KodoInput::SystemLifecycleUpdated(ui_cold), 1.0);
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
            Some("Park Required")
        );
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemUninstall),
            Some("Park Required")
        );

        // 2. Stationary ACC-ON driveway (or live-VIP bench) @ 12.3 V with NO 0x0100 & NO PRNDL Park:
        //    BOTH Reboot to Stock Mazda and Uninstall Greenlight are UNLOCKED (zero badges)!
        ctrl.telemetry_mut().record_vip_alive(1_500);
        ctrl.telemetry_mut().update_battery_mv(12_300, 1_500);
        let ui_driveway = lifecycle_snapshot_to_kodo_ui(&ctrl.snapshot(1_600));
        assert!(ui_driveway.vehicle_parked);
        assert_eq!(ui_driveway.interlock_block, None);
        eng.handle_input(KodoInput::SystemLifecycleUpdated(ui_driveway), 1.6);
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
            None
        );
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemUninstall),
            None
        );

        // 3. ACC-ON driveway @ 11.5 V low battery -> Reboot to Stock UNLOCKED, Uninstall shows "Low Battery"!
        ctrl.telemetry_mut().update_battery_mv(11_500, 2_000);
        let ui_low = lifecycle_snapshot_to_kodo_ui(&ctrl.snapshot(2_100));
        assert!(ui_low.vehicle_parked);
        assert_eq!(ui_low.interlock_block, Some(InterlockBlockReason::LowBattery));
        eng.handle_input(KodoInput::SystemLifecycleUpdated(ui_low), 2.1);
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
            None
        );
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemUninstall),
            Some("Low Battery")
        );

        // 4. Driving @ 35 km/h -> vehicle_parked=false & VehicleMoving ("Park Required")!
        ctrl.telemetry_mut().update_battery_mv(14_100, 2_500);
        ctrl.telemetry_mut().update_ignition(true);
        ctrl.telemetry_mut().update_speed(350, 2_500);
        let ui_moving = lifecycle_snapshot_to_kodo_ui(&ctrl.snapshot(2_600));
        assert!(!ui_moving.vehicle_parked);
        assert_eq!(
            ui_moving.interlock_block,
            Some(InterlockBlockReason::VehicleMoving)
        );
        eng.handle_input(KodoInput::SystemLifecycleUpdated(ui_moving), 2.6);
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
            Some("Park Required")
        );
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemUninstall),
            Some("Park Required")
        );

        // 5. ACC OFF -> "Ignition Required" (NOT overwritten by "Park Required"!).
        ctrl.telemetry_mut().update_speed(0, 3_000);
        ctrl.telemetry_mut().update_ignition(false);
        ctrl.telemetry_mut().acc_on = false;
        let ui_acc_off = lifecycle_snapshot_to_kodo_ui(&ctrl.snapshot(3_100));
        assert_eq!(ui_acc_off.interlock_block, Some(InterlockBlockReason::AccOff));
        eng.handle_input(KodoInput::SystemLifecycleUpdated(ui_acc_off), 3.1);
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemRebootStock),
            Some("Ignition Required")
        );
        assert_eq!(
            eng.setting_row_disabled_badge(SettingRowId::SystemUninstall),
            Some("Ignition Required")
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn dmabuf_ring_skip_bg_bind_releases_superseded_frames_and_resumes_on_latest_idr() {
        let mut ring = DmabufVideoRing::default();
        let geom = DmabufGeometry {
            width: 800,
            height: 480,
            y_stride: 800,
            u_offset: 800 * 480,
            v_offset: 0,
            uv_stride: 800,
            fourcc: 0,
        };
        let _ = ring.register(geom, vec![10, 11, 12, 13, 14, 15, 16, 17]);

        // Before first bound IDR: NEVER skip binding!
        assert!(!ring.can_skip_bg_bind(true));
        assert_eq!(ring.enqueue_present(0), None);
        let (idx, _, _) = ring.peek_pending().unwrap();
        assert_eq!(idx, 0);
        ring.commit_bound(0);
        assert!(ring.can_skip_bg_bind(true));
        assert!(!ring.can_skip_bg_bind(false));

        // While settled on Home (`renderer_skip = true`), 20 incoming background CarPlay frames
        // MUST immediately release every superseded pending frame back to CODA960 (0 starvation!)
        // while keeping the single newest frame ready in `pending_idx`!
        let mut released_count = 0usize;
        for step in 1u32..=20 {
            let buf_idx = 1 + (step % 7); // cycle 1..=7 (0 stays displayed_idx)
            if let Some(dropped) = ring.enqueue_present(buf_idx) {
                assert_ne!(dropped, 0, "pinned displayed_idx=0 must never be dropped");
                released_count += 1;
            }
            assert!(ring.can_skip_bg_bind(true));
        }
        assert_eq!(released_count, 19, "every superseded pending buffer must release immediately");

        // The instant Home -> CarPlay flips `renderer_skip = false`, peek_pending returns the
        // very latest frame (`1 + (20 % 7) == 7`) for <16 ms instant bind & post-VSYNC retire of 0!
        assert!(!ring.can_skip_bg_bind(false));
        let (latest_idx, _, _) = ring.peek_pending().unwrap();
        assert_eq!(latest_idx, 7);
        ring.commit_bound(latest_idx);
        let (retired, n) = ring.on_post_vsync_swap();
        assert_eq!(&retired[..n], &[0]);
    }
}
