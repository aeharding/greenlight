//! Non-Blocking Offline Vector Map Pack Loader, 60 FPS Viewport Culler & Turn-by-Turn Bridge (`#24`).
//!
//! Safety & Real-Silicon CMU Invariants:
//! - **Zero disk I/O on the 60 Hz compositor thread**: `.glmap` scanning, root-anchored `openat`
//!   verification (`read_pack_file_secure`), dual-CRC32 checks, and `preload_zoom` run strictly on
//!   the background `gl-maps-loader` worker thread.
//! - **100% Honest Production Behavior**: NEVER auto-loads hardcoded Madison, WI fixture data on
//!   boot! When no `.glmap` pack exists under allowed directories (`/mnt/data/greenlight-data/maps`,
//!   `/data/maps`, `/var/lib/greenlight/maps`, `/mnt/usb/maps`, `/run/mzd/maps`), `KodoEngine`
//!   remains in its honest `"No Offline Map Installed"` empty state.
//! - **Zero-Alloc 60 FPS Culling**: reuses one pre-allocated [`ViewportFrame`] and skips redundant
//!   re-culling when camera/route/pack state is unchanged.
//! - **CarPlay `#2` & FMVSS 111 Safety**: enforces strict `turnByTurn` mutual exclusion with CarPlay
//!   (never erasing CarPlay's active HUD arrow) and suppresses display wake triggers while hardware
//!   Reverse is engaged.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_compositor::{HudCommand, HudManeuver};
use greenlight_kodo::state::{KodoEngine, KodoInput, MapGuidanceUiState, StackStr};
use greenlight_maps::{
    DEFAULT_ALLOWED_MAP_ROOTS, GeoCoord, GpsFix, GuidanceConfig, GuidanceEngine, GuidanceState,
    GuidanceUpdate, MADISON_CAPITOL_COORD, MapError, RoutePlan, TileStore, TileStoreConfig,
    ViewportFrame, build_madison_isthmus_store, cull_into_viewport, madison_isthmus_sample_route,
};
use std::path::{Component, Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender};
use std::thread;
use std::time::{Duration, Instant};

const MAP_RESCAN_INTERVAL: Duration = Duration::from_secs(3);

enum MapLoaderCmd {
    Rescan(u64),
    LoadExplicitPath(PathBuf, u64),
    LoadBenchMadisonFixture(u64),
    UnloadPack(u64),
}

struct LoadedPackPayload {
    epoch: u64,
    store: Option<TileStore>,
    region: String,
    center: Option<GeoCoord>,
}

/// Build the hardened [`TileStoreConfig`] anchored to allowed map roots (plus an optional validated
/// `GREENLIGHT_MAPS_DIR` override for dev/test harnesses). Never accepts relative paths, `..`,
/// symlinks, or internal flash (`/dev/mmcblk*`/`/dev/mtd*`) roots.
pub fn build_map_store_config() -> TileStoreConfig {
    let mut roots: Vec<PathBuf> = DEFAULT_ALLOWED_MAP_ROOTS
        .iter()
        .map(PathBuf::from)
        .collect();
    if let Ok(extra) = std::env::var("GREENLIGHT_MAPS_DIR") {
        let p = PathBuf::from(extra.trim());
        if is_safe_extra_map_root(&p) && !roots.contains(&p) {
            roots.insert(0, p);
        }
    }
    TileStoreConfig {
        allowed_pack_roots: roots,
        enforce_allowed_roots: true,
        ..TileStoreConfig::mazda_default()
    }
}

fn is_safe_extra_map_root(path: &Path) -> bool {
    if !path.is_absolute() {
        return false;
    }
    if path
        .components()
        .any(|c| matches!(c, Component::ParentDir | Component::CurDir))
    {
        return false;
    }
    let s = path.to_string_lossy();
    !(s.starts_with("/dev/") || s.starts_with("/proc/") || s.starts_with("/sys/"))
}

/// Discover the newest highest-version valid `.glmap` pack inside `cfg.allowed_pack_roots`
/// without following symlinks and strictly bounded by `TileStore::from_file` (dual-CRC32 + `16 MiB`
/// ceiling + `openat(O_DIRECTORY|O_NOFOLLOW)` root containment).
pub fn discover_best_glmap_pack(cfg: &TileStoreConfig) -> Option<(PathBuf, TileStore)> {
    let mut best: Option<(u64, PathBuf, TileStore)> = None;
    for root in &cfg.allowed_pack_roots {
        let Ok(meta) = std::fs::symlink_metadata(root) else {
            continue;
        };
        if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
            continue;
        }
        let Ok(entries) = std::fs::read_dir(root) else {
            continue;
        };
        let mut candidates: Vec<PathBuf> = Vec::new();
        for entry in entries.flatten().take(64) {
            let p = entry.path();
            if p.extension().and_then(|e| e.to_str()) != Some("glmap") {
                continue;
            }
            if let Ok(m) = std::fs::symlink_metadata(&p)
                && m.file_type().is_file()
            {
                candidates.push(p);
            }
        }
        candidates.sort();
        for path in candidates {
            match TileStore::from_file(&path, cfg) {
                Ok(mut store) => {
                    let ver = store.pack_version();
                    let replace = best
                        .as_ref()
                        .map(|(best_v, _, _)| ver > *best_v)
                        .unwrap_or(true);
                    if replace {
                        // Pre-decode primary zoom tiles off the 60 Hz render thread so frame 0 has 0 allocs!
                        if let Some(&hi_z) = store.available_zooms().last() {
                            let _ = store.preload_zoom(hi_z);
                        }
                        best = Some((ver, path, store));
                    }
                }
                Err(e) => {
                    gl_warn!("GREENLIGHT_MAPS_SKIP: {} ({e})", path.display());
                }
            }
        }
    }
    best.map(|(_, path, store)| (path, store))
}

fn map_guidance_state_to_ui(st: GuidanceState) -> MapGuidanceUiState {
    match st {
        GuidanceState::Idle => MapGuidanceUiState::Idle,
        GuidanceState::Navigating => MapGuidanceUiState::Navigating,
        GuidanceState::OffRoute => MapGuidanceUiState::OffRoute,
        GuidanceState::Arrived => MapGuidanceUiState::Arrived,
        GuidanceState::YieldedToCarPlay => MapGuidanceUiState::YieldedToCarPlay,
    }
}

/// Non-blocking 60 Hz Offline Vector Maps runtime owned by the daemon supervisor loop (`#24`).
pub struct MapRuntime {
    cmd_tx: Option<SyncSender<MapLoaderCmd>>,
    ev_rx: Option<Receiver<LoadedPackPayload>>,
    loader_epoch: Arc<AtomicU64>,
    store: Option<TileStore>,
    viewport_frame: ViewportFrame,
    guidance: GuidanceEngine,
    active_route: Option<RoutePlan>,
    carplay_owns_tbt: bool,
    pack_gen: u64,
    route_gen: u64,
    last_cull_key: Option<(i32, i32, u8, i32, u16, u64, u64)>,
    has_valid_frame: bool,
}

impl MapRuntime {
    /// Create a headless/unit-test `MapRuntime` without spawning background threads.
    #[cfg(test)]
    pub fn new_headless() -> Self {
        Self {
            cmd_tx: None,
            ev_rx: None,
            loader_epoch: Arc::new(AtomicU64::new(0)),
            store: None,
            viewport_frame: ViewportFrame::with_default_capacities(),
            guidance: GuidanceEngine::new(GuidanceConfig::default()),
            active_route: None,
            carplay_owns_tbt: false,
            pack_gen: 0,
            route_gen: 0,
            last_cull_key: None,
            has_valid_frame: false,
        }
    }

    /// Spawn the non-blocking background `gl-maps-loader` thread that scans allowed directories
    /// for `.glmap` packs and pre-warms tiles completely off the 60 Hz render loop.
    pub fn spawn_native() -> Self {
        let cfg = build_map_store_config();
        let (cmd_tx, cmd_rx) = mpsc::sync_channel::<MapLoaderCmd>(8);
        let (ev_tx, ev_rx) = mpsc::sync_channel::<LoadedPackPayload>(4);
        let loader_epoch = Arc::new(AtomicU64::new(0));
        let worker_epoch = Arc::clone(&loader_epoch);

        if let Err(e) = thread::Builder::new()
            .name("gl-maps-loader".to_string())
            .spawn(move || {
                #[cfg(target_os = "linux")]
                unsafe {
                    let _ = libc::setpriority(libc::PRIO_PROCESS, 0, 5);
                }
                run_loader_worker(cfg, worker_epoch, cmd_rx, ev_tx);
            })
        {
            gl_warn!("GREENLIGHT_MAPS_LOADER_SPAWN_ERR: {e}");
        }

        Self {
            cmd_tx: Some(cmd_tx),
            ev_rx: Some(ev_rx),
            loader_epoch,
            store: None,
            viewport_frame: ViewportFrame::with_default_capacities(),
            guidance: GuidanceEngine::new(GuidanceConfig::default()),
            active_route: None,
            carplay_owns_tbt: false,
            pack_gen: 0,
            route_gen: 0,
            last_cull_key: None,
            has_valid_frame: false,
        }
    }

    /// Non-blocking poll on the 60 Hz compositor loop for newly loaded/unloaded `.glmap` packs.
    pub fn poll_loader(&mut self, engine: &mut KodoEngine, now_s: f64) {
        let min_epoch = self.loader_epoch.load(Ordering::Acquire);
        let mut latest: Option<LoadedPackPayload> = None;
        if let Some(ref rx) = self.ev_rx {
            while let Ok(payload) = rx.try_recv() {
                if payload.epoch >= min_epoch {
                    latest = Some(payload);
                }
            }
        }
        if let Some(payload) = latest {
            self.apply_loaded_pack(payload, engine, now_s);
        }
    }

    fn apply_loaded_pack(
        &mut self,
        payload: LoadedPackPayload,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        self.pack_gen = self.pack_gen.wrapping_add(1);
        self.last_cull_key = None;
        self.has_valid_frame = false;
        match payload.store {
            Some(store) => {
                let center = payload
                    .center
                    .or_else(|| store.pack_center())
                    .unwrap_or(GeoCoord {
                        lat_deg: 0.0,
                        lon_deg: 0.0,
                    });
                gl_log!(
                    "GREENLIGHT_MAPS_PACK_ACTIVE: region={:?} version={} tiles={} center=({:.4},{:.4})",
                    payload.region,
                    store.pack_version(),
                    store.tile_count(),
                    center.lat_deg,
                    center.lon_deg
                );
                self.store = Some(store);
                engine.handle_input(
                    KodoInput::MapPackChanged {
                        loaded: true,
                        region: StackStr::from_str_trunc(&payload.region),
                        center_lat: center.lat_deg,
                        center_lon: center.lon_deg,
                    },
                    now_s,
                );
            }
            None => {
                self.store = None;
                self.viewport_frame.clear();
                engine.handle_input(
                    KodoInput::MapPackChanged {
                        loaded: false,
                        region: StackStr::new(),
                        center_lat: 0.0,
                        center_lon: 0.0,
                    },
                    now_s,
                );
            }
        }
    }

    /// Explicitly install an in-memory `TileStore` (used by unit tests & explicit CLI opt-in).
    pub fn install_store(&mut self, mut store: TileStore, engine: &mut KodoEngine, now_s: f64) {
        if let Some(&hi_z) = store.available_zooms().last() {
            let _ = store.preload_zoom(hi_z);
        }
        let region = store.region_name().to_string();
        let center = store.pack_center();
        let epoch = self.loader_epoch.fetch_add(1, Ordering::AcqRel) + 1;
        if let Some(ref rx) = self.ev_rx {
            while rx.try_recv().is_ok() {}
        }
        self.apply_loaded_pack(
            LoadedPackPayload {
                epoch,
                store: Some(store),
                region,
                center,
            },
            engine,
            now_s,
        );
    }

    pub fn request_rescan(&self) {
        let epoch = self.loader_epoch.load(Ordering::Acquire);
        if let Some(ref tx) = self.cmd_tx {
            let _ = tx.try_send(MapLoaderCmd::Rescan(epoch));
        }
    }

    pub fn request_load_pack_path(&self, path: PathBuf) {
        let epoch = self.loader_epoch.load(Ordering::Acquire);
        if let Some(ref tx) = self.cmd_tx {
            let _ = tx.try_send(MapLoaderCmd::LoadExplicitPath(path, epoch));
        }
    }

    /// Strictly opt-in HIL bench helper (`map-demo madison`); NEVER invoked automatically on boot!
    pub fn request_bench_madison_fixture(&self) {
        let epoch = self.loader_epoch.load(Ordering::Acquire);
        if let Some(ref tx) = self.cmd_tx {
            let _ = tx.try_send(MapLoaderCmd::LoadBenchMadisonFixture(epoch));
        }
    }

    /// Clear active pack & active route -> honest `"No Offline Map Installed"` empty state.
    /// Bumps the loader epoch and drains `ev_rx` so any in-flight loader payload cannot reload
    /// after clear (`#24` P2-3).
    pub fn clear_pack_and_route(
        &mut self,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> Option<HudCommand> {
        let epoch = self.loader_epoch.fetch_add(1, Ordering::AcqRel) + 1;
        if let Some(ref rx) = self.ev_rx {
            while rx.try_recv().is_ok() {}
        }
        if let Some(ref tx) = self.cmd_tx {
            let _ = tx.try_send(MapLoaderCmd::UnloadPack(epoch));
        }
        let hud_clear = self.cancel_route(engine, now_s);
        self.apply_loaded_pack(
            LoadedPackPayload {
                epoch,
                store: None,
                region: String::new(),
                center: None,
            },
            engine,
            now_s,
        );
        hud_clear
    }

    #[cfg(test)]
    pub fn has_pack_loaded(&self) -> bool {
        self.store.is_some()
    }

    /// Propagate FMVSS 111 hardware Reverse engagement into `GuidanceEngine` (suppresses display
    /// wake triggers while keeping route tracking continuous).
    pub fn set_reverse_engaged(&mut self, engaged: bool) {
        self.guidance.set_reverse_engaged(engaged);
    }

    /// Synchronize `#2` CarPlay `turnByTurn` mutual exclusion with `GuidanceEngine`.
    /// Yielding to CarPlay never emits `HudCommand::ClearHud` so CarPlay's active HUD arrow stays live!
    pub fn sync_carplay_tbt_owner(
        &mut self,
        owned_by_carplay: bool,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        if owned_by_carplay == self.carplay_owns_tbt {
            return;
        }
        self.carplay_owns_tbt = owned_by_carplay;
        if owned_by_carplay {
            self.guidance.yield_turn_by_turn_to_carplay();
            self.active_route = None;
            self.route_gen = self.route_gen.wrapping_add(1);
            self.last_cull_key = None;
            engine.handle_input(
                KodoInput::MapGuidanceUpdated {
                    state: MapGuidanceUiState::YieldedToCarPlay,
                    maneuver: HudManeuver::Straight,
                    distance_to_maneuver_m: 0,
                    remaining_distance_m: 0,
                    eta_seconds: 0,
                    road_name: StackStr::new(),
                    destination_name: StackStr::new(),
                },
                now_s,
            );
        } else {
            self.guidance.reclaim_turn_by_turn_for_native();
            engine.handle_input(
                KodoInput::MapGuidanceUpdated {
                    state: MapGuidanceUiState::Idle,
                    maneuver: HudManeuver::Straight,
                    distance_to_maneuver_m: 0,
                    remaining_distance_m: 0,
                    eta_seconds: 0,
                    road_name: StackStr::new(),
                    destination_name: StackStr::new(),
                },
                now_s,
            );
        }
    }

    /// Start an active turn-by-turn route (fails closed if CarPlay currently owns `turnByTurn`!).
    pub fn start_route(
        &mut self,
        route: RoutePlan,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> Result<GuidanceUpdate, MapError> {
        let dest_name = route.destination_name.clone();
        let update = self.guidance.start_route(route.clone())?;
        self.active_route = Some(route);
        self.route_gen = self.route_gen.wrapping_add(1);
        self.last_cull_key = None;
        Self::push_guidance_to_kodo(&update, &dest_name, engine, now_s);
        Ok(update)
    }

    /// Strictly opt-in HIL bench route trigger (`map-demo route`); NEVER invoked automatically!
    pub fn start_bench_madison_sample_route(
        &mut self,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> Result<GuidanceUpdate, MapError> {
        if self.store.is_none() {
            let store = build_madison_isthmus_store(1)?;
            self.install_store(store, engine, now_s);
        }
        let route = madison_isthmus_sample_route();
        let start_pt = route.polyline[0];
        let update = self.start_route(route, engine, now_s)?;
        // Seed initial vehicle position at route start facing northeast along John Nolen Dr
        let fix = GpsFix::new(start_pt, 13.4, 34.0, 4.0, (now_s * 1000.0) as u64)?;
        let _ = self.on_gps_fix(fix, engine, now_s);
        Ok(update)
    }

    pub fn cancel_route(&mut self, engine: &mut KodoEngine, now_s: f64) -> Option<HudCommand> {
        self.active_route = None;
        self.route_gen = self.route_gen.wrapping_add(1);
        self.last_cull_key = None;
        let cmd = self.guidance.cancel_route();
        engine.handle_input(
            KodoInput::MapGuidanceUpdated {
                state: if self.carplay_owns_tbt {
                    MapGuidanceUiState::YieldedToCarPlay
                } else {
                    MapGuidanceUiState::Idle
                },
                maneuver: HudManeuver::Straight,
                distance_to_maneuver_m: 0,
                remaining_distance_m: 0,
                eta_seconds: 0,
                road_name: StackStr::new(),
                destination_name: StackStr::new(),
            },
            now_s,
        );
        cmd
    }

    /// Feed a validated live GNSS fix into both `KodoEngine` (camera follow + cursor) and
    /// `GuidanceEngine` (turn-by-turn HUD commands + `#1` Wake-for-Nav triggers).
    pub fn on_gps_fix(
        &mut self,
        fix: GpsFix,
        engine: &mut KodoEngine,
        now_s: f64,
    ) -> Option<GuidanceUpdate> {
        engine.handle_input(
            KodoInput::MapGpsFix {
                lat_deg: fix.coord.lat_deg,
                lon_deg: fix.coord.lon_deg,
                heading_deg: fix.heading_deg,
                speed_mps: fix.speed_mps,
            },
            now_s,
        );
        self.active_route.as_ref()?;
        let update = self.guidance.on_gps_fix(fix).ok()?;
        let dest_name = self
            .active_route
            .as_ref()
            .map(|r| r.destination_name.as_str())
            .unwrap_or("");
        Self::push_guidance_to_kodo(&update, dest_name, engine, now_s);
        Some(update)
    }

    pub fn on_gps_lost(&mut self, engine: &mut KodoEngine, now_s: f64) {
        engine.handle_input(KodoInput::MapGpsLost, now_s);
    }

    fn push_guidance_to_kodo(
        update: &GuidanceUpdate,
        dest_name: &str,
        engine: &mut KodoEngine,
        now_s: f64,
    ) {
        engine.handle_input(
            KodoInput::MapGuidanceUpdated {
                state: map_guidance_state_to_ui(update.state),
                maneuver: update.maneuver.unwrap_or(HudManeuver::Straight),
                distance_to_maneuver_m: update.distance_to_maneuver_m,
                remaining_distance_m: update.remaining_distance_m,
                eta_seconds: update.eta_seconds,
                road_name: update
                    .road_name
                    .as_deref()
                    .map(StackStr::from_str_trunc)
                    .unwrap_or_default(),
                destination_name: StackStr::from_str_trunc(dest_name),
            },
            now_s,
        );
    }

    /// Zero-allocation 60 Hz viewport culling for `KodoRenderer::render_frame_with_map`.
    /// Returns `None` with zero CPU work whenever Maps is hidden or no `.glmap` pack is loaded.
    pub fn prepare_viewport_frame(&mut self, engine: &KodoEngine) -> Option<&ViewportFrame> {
        if engine.frame().maps_w <= 0.015 {
            return None;
        }
        let store = self.store.as_mut()?;
        let (cam, _zoom_f32) = engine.map_viewport_camera()?;
        let (lat_e7, lon_e7) = cam.center.to_e7();
        let hdg_tenth = (cam.heading_deg * 10.0).round() as i32;
        let anchor_milli = (cam.vehicle_anchor_y_frac * 1000.0).round() as u16;
        let key = (
            lat_e7,
            lon_e7,
            cam.zoom,
            hdg_tenth,
            anchor_milli,
            self.pack_gen,
            self.route_gen,
        );

        if self.has_valid_frame && self.last_cull_key == Some(key) {
            return Some(&self.viewport_frame);
        }

        let route_slice = self.active_route.as_ref().map(|r| r.polyline.as_slice());
        if cull_into_viewport(store, &cam, route_slice, &mut self.viewport_frame).is_ok() {
            self.last_cull_key = Some(key);
            self.has_valid_frame = true;
            Some(&self.viewport_frame)
        } else {
            None
        }
    }
}

fn run_loader_worker(
    cfg: TileStoreConfig,
    loader_epoch: Arc<AtomicU64>,
    cmd_rx: Receiver<MapLoaderCmd>,
    ev_tx: SyncSender<LoadedPackPayload>,
) {
    let mut loaded = false;
    let init_epoch = loader_epoch.load(Ordering::Acquire);
    if let Some((path, store)) = discover_best_glmap_pack(&cfg)
        && loader_epoch.load(Ordering::Acquire) == init_epoch
    {
        let region = store.region_name().to_string();
        let center = store.pack_center();
        gl_log!("GREENLIGHT_MAPS_DISCOVERED: {}", path.display());
        let _ = ev_tx.try_send(LoadedPackPayload {
            epoch: init_epoch,
            store: Some(store),
            region,
            center,
        });
        loaded = true;
    }

    let mut next_rescan = Instant::now() + MAP_RESCAN_INTERVAL;
    loop {
        let wait = if !loaded {
            next_rescan
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(250))
        } else {
            Duration::from_millis(500)
        };
        match cmd_rx.recv_timeout(wait) {
            Ok(MapLoaderCmd::Rescan(epoch)) => {
                if let Some((path, store)) = discover_best_glmap_pack(&cfg)
                    && loader_epoch.load(Ordering::Acquire) <= epoch
                {
                    let region = store.region_name().to_string();
                    let center = store.pack_center();
                    gl_log!("GREENLIGHT_MAPS_DISCOVERED: {}", path.display());
                    let _ = ev_tx.try_send(LoadedPackPayload {
                        epoch,
                        store: Some(store),
                        region,
                        center,
                    });
                    loaded = true;
                }
                next_rescan = Instant::now() + MAP_RESCAN_INTERVAL;
            }
            Ok(MapLoaderCmd::LoadExplicitPath(path, epoch)) => {
                match TileStore::from_file(&path, &cfg) {
                    Ok(mut store) => {
                        if loader_epoch.load(Ordering::Acquire) <= epoch {
                            if let Some(&hi_z) = store.available_zooms().last() {
                                let _ = store.preload_zoom(hi_z);
                            }
                            let region = store.region_name().to_string();
                            let center = store.pack_center();
                            let _ = ev_tx.try_send(LoadedPackPayload {
                                epoch,
                                store: Some(store),
                                region,
                                center,
                            });
                            loaded = true;
                        }
                    }
                    Err(e) => {
                        gl_warn!("GREENLIGHT_MAPS_LOAD_ERR: {} ({e})", path.display());
                    }
                }
            }
            Ok(MapLoaderCmd::LoadBenchMadisonFixture(epoch)) => {
                match build_madison_isthmus_store(1) {
                    Ok(mut store) => {
                        if loader_epoch.load(Ordering::Acquire) <= epoch {
                            if let Some(&hi_z) = store.available_zooms().last() {
                                let _ = store.preload_zoom(hi_z);
                            }
                            let region = store.region_name().to_string();
                            let center = store.pack_center().or(Some(MADISON_CAPITOL_COORD));
                            let _ = ev_tx.try_send(LoadedPackPayload {
                                epoch,
                                store: Some(store),
                                region,
                                center,
                            });
                            loaded = true;
                        }
                    }
                    Err(e) => {
                        gl_warn!("GREENLIGHT_MAPS_FIXTURE_ERR: {e}");
                    }
                }
            }
            Ok(MapLoaderCmd::UnloadPack(_epoch)) => {
                loaded = false;
                next_rescan = Instant::now() + Duration::from_secs(60);
            }
            Err(RecvTimeoutError::Timeout) => {
                if !loaded && Instant::now() >= next_rescan {
                    next_rescan = Instant::now() + MAP_RESCAN_INTERVAL;
                    let scan_epoch = loader_epoch.load(Ordering::Acquire);
                    if let Some((path, store)) = discover_best_glmap_pack(&cfg)
                        && loader_epoch.load(Ordering::Acquire) == scan_epoch
                    {
                        let region = store.region_name().to_string();
                        let center = store.pack_center();
                        gl_log!("GREENLIGHT_MAPS_DISCOVERED: {}", path.display());
                        let _ = ev_tx.try_send(LoadedPackPayload {
                            epoch: scan_epoch,
                            store: Some(store),
                            region,
                            center,
                        });
                        loaded = true;
                    }
                }
            }
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_kodo::state::Screen;
    use greenlight_maps::{build_madison_isthmus_pack, encode_pack};

    #[test]
    fn maps_runtime_starts_honest_empty_and_culls_zero_alloc_when_pack_installed() {
        let mut eng = KodoEngine::new_live();
        let mut rt = MapRuntime::new_headless();

        // Honest empty boot: no pack, no viewport frame, zero fake cities
        eng.handle_input(KodoInput::GoScreen(Screen::Maps), 1.0);
        for i in 0..45 {
            eng.step(1.0 / 60.0, 1.0 + (i as f64) / 60.0);
        }
        assert!(!rt.has_pack_loaded());
        assert!(!eng.frame().map.pack_loaded);
        assert!(rt.prepare_viewport_frame(&eng).is_none());

        // Install a real TileStore -> honest No-GPS overview centering + zero-alloc culling
        let store = build_madison_isthmus_store(1).unwrap();
        rt.install_store(store, &mut eng, 2.0);
        assert!(rt.has_pack_loaded());
        assert!(eng.frame().map.pack_loaded);
        assert!(!eng.frame().map.gps_valid);
        let caps_before = rt.viewport_frame.capacities();
        let vf = rt.prepare_viewport_frame(&eng).expect("culled frame");
        assert!(vf.stats.features_emitted > 0);
        assert_eq!(rt.viewport_frame.capacities(), caps_before);
    }

    #[test]
    fn maps_runtime_enforces_carplay_tbt_mutual_exclusion_and_discovers_pack_securely() {
        let mut eng = KodoEngine::new_live();
        let mut rt = MapRuntime::new_headless();

        // Yielding to CarPlay blocks native start_route cleanly (zero ClearHud!)
        rt.sync_carplay_tbt_owner(true, &mut eng, 1.0);
        assert_eq!(
            eng.frame().map.guidance_state,
            MapGuidanceUiState::YieldedToCarPlay
        );
        let route = madison_isthmus_sample_route();
        assert_eq!(
            rt.start_route(route.clone(), &mut eng, 1.1),
            Err(MapError::TurnByTurnOwnedByCarPlay)
        );

        // Reclaim for native -> route starts cleanly and emits HUD guidance
        rt.sync_carplay_tbt_owner(false, &mut eng, 1.2);
        let upd = rt.start_route(route, &mut eng, 1.3).expect("route starts");
        assert_eq!(upd.state, GuidanceState::Navigating);
        assert!(upd.hud_command.is_some());
        assert_eq!(
            eng.frame().map.guidance_state,
            MapGuidanceUiState::Navigating
        );

        // Verify secure .glmap pack discovery from an allowed temp root
        let dir =
            std::env::temp_dir().join(format!("greenlight_maps_discover_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let bytes = encode_pack(&build_madison_isthmus_pack(1)).unwrap();
        let pack_path = dir.join("region.glmap");
        std::fs::write(&pack_path, &bytes).unwrap();

        let cfg = TileStoreConfig::for_test_root(&dir);
        let (found_path, found_store) = discover_best_glmap_pack(&cfg).expect("pack discovered");
        assert_eq!(found_path, pack_path);
        assert_eq!(found_store.region_name(), "Madison WI Isthmus");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn p1_1_cull_cache_key_includes_anchor_y_frac_and_p2_3_epoch_drops_stale_loader_payload() {
        use greenlight_kodo::state::MapOrientation;

        let mut eng = KodoEngine::new_live();
        let mut rt = MapRuntime::new_headless();
        eng.handle_input(KodoInput::GoScreen(Screen::Maps), 1.0);
        for i in 0..45 {
            eng.step(1.0 / 60.0, 1.0 + (i as f64) / 60.0);
        }

        // P1-1: HeadingUp -> NorthUp at heading=0.0 shifts vehicle_anchor_y_frac 0.68 -> 0.50
        // (86.4 px) and MUST invalidate last_cull_key instead of returning a stale ViewportFrame!
        let store = build_madison_isthmus_store(1).unwrap();
        rt.install_store(store, &mut eng, 2.0);
        eng.handle_input(
            KodoInput::MapGpsFix {
                lat_deg: MADISON_CAPITOL_COORD.lat_deg,
                lon_deg: MADISON_CAPITOL_COORD.lon_deg,
                heading_deg: 0.0,
                speed_mps: 10.0,
            },
            2.1,
        );
        for i in 0..45 {
            eng.step(1.0 / 60.0, 2.1 + (i as f64) / 60.0);
        }
        assert_eq!(eng.frame().map.orientation, MapOrientation::HeadingUp);
        let y_heading_up = {
            let vf = rt.prepare_viewport_frame(&eng).expect("heading-up frame");
            vf.vertices[0].y
        };

        eng.handle_input(KodoInput::MapSetOrientation(MapOrientation::NorthUp), 3.0);
        eng.step(1.0 / 60.0, 3.02);
        let y_north_up = {
            let vf = rt.prepare_viewport_frame(&eng).expect("north-up frame");
            vf.vertices[0].y
        };
        let dy = (y_heading_up - y_north_up).abs();
        assert!(
            (dy - 86.4).abs() < 1.5,
            "HeadingUp (0.68) -> NorthUp (0.50) at heading=0 must re-cull and shift projected Y by ~86.4 px (got dy={dy:.2})"
        );

        // P2-3: Stale in-flight payload queued BEFORE clear_pack_and_route must be dropped by epoch guard!
        let (ev_tx, ev_rx) = mpsc::sync_channel::<LoadedPackPayload>(4);
        rt.ev_rx = Some(ev_rx);
        let stale_epoch = rt.loader_epoch.load(Ordering::Acquire);
        let _ = rt.clear_pack_and_route(&mut eng, 3.5);
        assert!(!rt.has_pack_loaded());
        assert!(!eng.frame().map.pack_loaded);

        // Simulate late worker delivering a payload stamped with the pre-clear epoch
        let late_store = build_madison_isthmus_store(1).unwrap();
        ev_tx
            .try_send(LoadedPackPayload {
                epoch: stale_epoch,
                store: Some(late_store),
                region: "Madison WI Isthmus".into(),
                center: Some(MADISON_CAPITOL_COORD),
            })
            .unwrap();
        rt.poll_loader(&mut eng, 3.6);
        assert!(
            !rt.has_pack_loaded() && !eng.frame().map.pack_loaded,
            "stale pre-clear loader payload must be dropped by epoch guard"
        );
    }
}
