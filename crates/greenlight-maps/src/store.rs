//! Bounded, Symlink-Safe Offline Vector Tile Store & Atomic OTA Map Pack Loader.
//!
//! Safety & Embedded CMU Invariants:
//! - Strictly bounds pack file reads (`<= max_pack_bytes <= MAX_PACK_BYTES = 16 MiB`); never
//!   calls unbounded `fs::read()`.
//! - Defends against path traversal (`..`), intermediate prefix symlinks, leaf symlinks, and
//!   FIFO/device-node blocking using `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC` + `fstat` (`S_IFREG`).
//! - Bounded LRU decoded-tile cache (`max_cached_tiles`, default 64) keeps RAM strictly capped
//!   on the 1 GiB CMU across long highway drives.
//! - Atomic OTA hot-swap (`apply_ota_pack_bytes` / `apply_ota_pack_file`) verifies whole-pack
//!   CRC32, every per-tile CRC32, feature schema validity, and monotonic anti-rollback
//!   `pack_version` BEFORE swapping active map state (aligned with `#4` `OtaAssetKind::OsmTiles`).

use crate::format::{
    MAX_PACK_BYTES, MapError, VectorTile, VerifiedPackIndex, crc32_ieee, decode_tile_payload,
    parse_and_verify_pack_index,
};
use crate::geo::{GeoBounds, GeoCoord, TileId, tile_bounds};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};

#[cfg(unix)]
use std::ffi::CString;
#[cfg(not(unix))]
use std::fs::OpenOptions;
#[cfg(unix)]
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
#[cfg(unix)]
use std::os::unix::ffi::OsStrExt;
#[cfg(unix)]
use std::os::unix::fs::MetadataExt;

/// Default allowed offline map pack directories on Greenlight OS (zero internal flash touches).
pub const DEFAULT_ALLOWED_MAP_ROOTS: &[&str] = &[
    "/mnt/data/greenlight-data/maps",
    "/data/maps",
    "/var/lib/greenlight/maps",
    "/mnt/usb/maps",
    "/run/mzd/maps",
];

/// Default maximum decoded tiles retained simultaneously in RAM.
pub const DEFAULT_MAX_CACHED_TILES: usize = 64;
/// Hard ceiling on LRU tile cache entries.
pub const MAX_CACHED_TILES_HARD_CAP: usize = 512;

/// Security & memory policy for [`TileStore`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TileStoreConfig {
    pub allowed_pack_roots: Vec<PathBuf>,
    pub enforce_allowed_roots: bool,
    pub max_pack_bytes: usize,
    pub max_cached_tiles: usize,
}

impl Default for TileStoreConfig {
    fn default() -> Self {
        Self::mazda_default()
    }
}

impl TileStoreConfig {
    pub fn mazda_default() -> Self {
        Self {
            allowed_pack_roots: DEFAULT_ALLOWED_MAP_ROOTS
                .iter()
                .map(PathBuf::from)
                .collect(),
            enforce_allowed_roots: true,
            max_pack_bytes: MAX_PACK_BYTES,
            max_cached_tiles: DEFAULT_MAX_CACHED_TILES,
        }
    }

    /// Test helper pinning allowed roots to a temporary directory while keeping all symlink,
    /// FIFO, size, and CRC32 checks active.
    pub fn for_test_root(root: impl Into<PathBuf>) -> Self {
        Self {
            allowed_pack_roots: vec![root.into()],
            enforce_allowed_roots: true,
            max_pack_bytes: MAX_PACK_BYTES,
            max_cached_tiles: DEFAULT_MAX_CACHED_TILES,
        }
    }

    fn effective_max_pack_bytes(&self) -> usize {
        self.max_pack_bytes.clamp(64, MAX_PACK_BYTES)
    }

    fn effective_max_cached_tiles(&self) -> usize {
        self.max_cached_tiles.clamp(1, MAX_CACHED_TILES_HARD_CAP)
    }
}

/// Anti-rollback policy for OTA map pack updates (`#4` `OtaAssetKind::OsmTiles`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OtaSwapPolicy {
    /// If `true`, only strictly higher `pack_version` values are accepted (`new > current`).
    /// If `false`, re-applying the same `pack_version` (`new >= current`) is allowed.
    pub require_strictly_newer: bool,
}

fn path_has_dot_or_parent_traversal(path: &Path) -> bool {
    path.components()
        .any(|c| matches!(c, Component::ParentDir | Component::CurDir))
        || path
            .as_os_str()
            .as_encoded_bytes()
            .split(|&b| b == b'/')
            .any(|seg| seg == b"." || seg == b"..")
}

/// Securely read a `.glmap` file enforcing allowed root prefixes, step-by-step
/// `openat(O_NOFOLLOW | O_DIRECTORY | O_CLOEXEC)` anchored at the root FD (zero check-then-open
/// symlink TOCTOU), `fstat` regular-file + `st_dev` verification, fallible buffer reservation,
/// and bounded read cap.
pub fn read_pack_file_secure(path: &Path, cfg: &TileStoreConfig) -> Result<Vec<u8>, MapError> {
    if !path.is_absolute() || path_has_dot_or_parent_traversal(path) {
        return Err(MapError::PermissionDenied(
            "map pack path must be absolute and contain no '.' or '..' components",
        ));
    }

    let max_bytes = cfg.effective_max_pack_bytes();

    #[cfg(unix)]
    let file: File = if cfg.enforce_allowed_roots {
        let matched_root = cfg
            .allowed_pack_roots
            .iter()
            .filter(|r| r.is_absolute() && !path_has_dot_or_parent_traversal(r))
            .find(|root| path.starts_with(root))
            .ok_or(MapError::PermissionDenied(
                "map pack path is outside allowed map directories",
            ))?;

        let rel = path.strip_prefix(matched_root).map_err(|_| {
            MapError::PermissionDenied("map pack path could not be anchored under allowed root")
        })?;
        let mut segments = Vec::new();
        for comp in rel.components() {
            match comp {
                Component::Normal(s) => segments.push(s),
                _ => {
                    return Err(MapError::PermissionDenied(
                        "map pack path contains non-normal segment",
                    ));
                }
            }
        }
        if segments.is_empty() {
            return Err(MapError::PermissionDenied(
                "map pack path must name a file inside allowed map directory",
            ));
        }

        let c_root = CString::new(matched_root.as_os_str().as_bytes())
            .map_err(|_| MapError::PermissionDenied("allowed map root contains NUL"))?;
        let root_raw = unsafe {
            libc::open(
                c_root.as_ptr(),
                libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC,
            )
        };
        if root_raw < 0 {
            let err = std::io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::ELOOP)
                || (err.raw_os_error() == Some(libc::ENOTDIR)
                    && fs::symlink_metadata(matched_root).is_ok_and(|m| m.file_type().is_symlink()))
            {
                return Err(MapError::PermissionDenied(
                    "allowed map root must be a real directory (not a symlink)",
                ));
            }
            return Err(MapError::Io(err.to_string()));
        }
        let mut dir_file = File::from(unsafe { OwnedFd::from_raw_fd(root_raw) });
        let root_meta = dir_file
            .metadata()
            .map_err(|e| MapError::Io(e.to_string()))?;
        if !root_meta.is_dir() {
            return Err(MapError::PermissionDenied(
                "allowed map root must be a real directory",
            ));
        }
        let root_dev = root_meta.dev();

        let mut cur_path = matched_root.to_path_buf();
        let mut leaf_file: Option<File> = None;

        for (idx, seg) in segments.iter().enumerate() {
            cur_path.push(seg);
            let is_last = idx + 1 == segments.len();
            let c_seg = CString::new(seg.as_bytes())
                .map_err(|_| MapError::PermissionDenied("map pack segment contains NUL"))?;
            let flags = if is_last {
                libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC
            } else {
                libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC
            };
            let next_raw = unsafe { libc::openat(dir_file.as_raw_fd(), c_seg.as_ptr(), flags) };
            if next_raw < 0 {
                let err = std::io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::ELOOP) {
                    return Err(MapError::PermissionDenied(
                        "refusing to traverse or open symlink map pack path",
                    ));
                }
                if !is_last && err.raw_os_error() == Some(libc::ENOTDIR) {
                    if fs::symlink_metadata(&cur_path).is_ok_and(|m| m.file_type().is_symlink()) {
                        return Err(MapError::PermissionDenied(
                            "map pack path traverses a symlink beneath allowed root",
                        ));
                    }
                    return Err(MapError::PermissionDenied(
                        "intermediate map pack component is not a directory",
                    ));
                }
                return Err(MapError::Io(err.to_string()));
            }

            let next_file = File::from(unsafe { OwnedFd::from_raw_fd(next_raw) });
            let meta = next_file
                .metadata()
                .map_err(|e| MapError::Io(e.to_string()))?;
            if meta.dev() != root_dev {
                return Err(MapError::PermissionDenied(
                    "map pack crossed filesystem boundary",
                ));
            }
            if is_last {
                if !meta.is_file() {
                    return Err(MapError::PermissionDenied(
                        "map pack must be a regular file (rejected FIFO/device/directory)",
                    ));
                }
                leaf_file = Some(next_file);
            } else {
                if !meta.is_dir() {
                    return Err(MapError::PermissionDenied(
                        "intermediate map pack component is not a directory",
                    ));
                }
                dir_file = next_file;
            }
        }

        leaf_file.ok_or(MapError::PermissionDenied("missing map pack filename"))?
    } else {
        let c_path = CString::new(path.as_os_str().as_bytes())
            .map_err(|_| MapError::PermissionDenied("map pack path contains NUL"))?;
        let raw = unsafe {
            libc::open(
                c_path.as_ptr(),
                libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if raw < 0 {
            let err = std::io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::ELOOP) {
                return Err(MapError::PermissionDenied(
                    "refusing to open symlink map pack",
                ));
            }
            return Err(MapError::Io(err.to_string()));
        }
        File::from(unsafe { OwnedFd::from_raw_fd(raw) })
    };

    #[cfg(not(unix))]
    let file: File = {
        if cfg.enforce_allowed_roots {
            let matched_root = cfg
                .allowed_pack_roots
                .iter()
                .filter(|r| r.is_absolute() && !path_has_dot_or_parent_traversal(r))
                .find(|root| path.starts_with(root))
                .ok_or(MapError::PermissionDenied(
                    "map pack path is outside allowed map directories",
                ))?;
            if let Ok(rel) = path.strip_prefix(matched_root) {
                let mut cur = matched_root.to_path_buf();
                let comps: Vec<_> = rel.components().collect();
                for comp in comps.iter().take(comps.len().saturating_sub(1)) {
                    cur.push(comp);
                    let meta = fs::symlink_metadata(&cur)
                        .map_err(|e| MapError::Io(format!("stat intermediate dir: {e}")))?;
                    if meta.file_type().is_symlink() || !meta.is_dir() {
                        return Err(MapError::PermissionDenied(
                            "map pack path traverses a symlink beneath allowed root",
                        ));
                    }
                }
            }
        }
        OpenOptions::new()
            .read(true)
            .open(path)
            .map_err(|e| MapError::Io(e.to_string()))?
    };

    let meta = file.metadata().map_err(|e| MapError::Io(e.to_string()))?;
    if !meta.is_file() {
        return Err(MapError::PermissionDenied(
            "map pack must be a regular file (rejected FIFO/device/directory)",
        ));
    }
    let file_len = meta.len();
    if file_len == 0 {
        return Err(MapError::Truncated);
    }
    if file_len > max_bytes as u64 {
        return Err(MapError::PackTooLarge {
            size: usize::try_from(file_len).unwrap_or(usize::MAX),
            max: max_bytes,
        });
    }

    // Fallible reservation protects the 1 GiB CMU against OOM abort under memory pressure.
    let mut buf = Vec::new();
    buf.try_reserve_exact((file_len as usize).min(max_bytes))
        .map_err(|_| MapError::LimitExceeded("insufficient memory to reserve map pack buffer"))?;
    file.take((max_bytes as u64).saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| MapError::Io(e.to_string()))?;
    if buf.len() > max_bytes {
        return Err(MapError::PackTooLarge {
            size: buf.len(),
            max: max_bytes,
        });
    }

    Ok(buf)
}

#[derive(Debug, Clone)]
struct CachedTile {
    tile: VectorTile,
    last_used_tick: u64,
}

/// Bounded-RAM, CRC32-verified offline vector tile store with atomic OTA hot-swap.
#[derive(Debug)]
pub struct TileStore {
    pack_bytes: Vec<u8>,
    index: VerifiedPackIndex,
    available_zooms: Vec<u8>,
    cache: BTreeMap<TileId, CachedTile>,
    max_cached_tiles: usize,
    access_tick: u64,
    cache_hits: u64,
    cache_misses: u64,
    cache_evictions: u64,
    ota_swaps_applied: u64,
}

impl TileStore {
    /// Load and verify a `.glmap` pack from memory.
    pub fn from_pack_bytes(bytes: Vec<u8>, max_cached_tiles: usize) -> Result<Self, MapError> {
        let index = parse_and_verify_pack_index(&bytes)?;
        let available_zooms = collect_sorted_zooms(&index);
        Ok(Self {
            pack_bytes: bytes,
            index,
            available_zooms,
            cache: BTreeMap::new(),
            max_cached_tiles: max_cached_tiles.clamp(1, MAX_CACHED_TILES_HARD_CAP),
            access_tick: 0,
            cache_hits: 0,
            cache_misses: 0,
            cache_evictions: 0,
            ota_swaps_applied: 0,
        })
    }

    /// Securely load and verify a `.glmap` pack from disk.
    pub fn from_file(path: &Path, cfg: &TileStoreConfig) -> Result<Self, MapError> {
        let bytes = read_pack_file_secure(path, cfg)?;
        Self::from_pack_bytes(bytes, cfg.effective_max_cached_tiles())
    }

    pub fn region_name(&self) -> &str {
        &self.index.region_name
    }

    pub fn pack_version(&self) -> u64 {
        self.index.pack_version
    }

    pub fn created_epoch_s(&self) -> u64 {
        self.index.created_epoch_s
    }

    pub fn tile_count(&self) -> usize {
        self.index.entries.len()
    }

    pub fn available_zooms(&self) -> &[u8] {
        &self.available_zooms
    }

    /// Geographic bounding box spanned by the tiles inside this pack (preferring the highest
    /// available zoom level so overview centering matches the pack's finest coverage).
    pub fn pack_bounds(&self) -> Option<GeoBounds> {
        let target_z = self.available_zooms.last().copied()?;
        let mut south = f64::INFINITY;
        let mut west = f64::INFINITY;
        let mut north = f64::NEG_INFINITY;
        let mut east = f64::NEG_INFINITY;
        let mut found = false;
        for &id in self.index.entries.keys() {
            if id.z != target_z {
                continue;
            }
            let b = tile_bounds(id);
            south = south.min(b.south_lat);
            west = west.min(b.west_lon);
            north = north.max(b.north_lat);
            east = east.max(b.east_lon);
            found = true;
        }
        if !found {
            return None;
        }
        GeoBounds::new(south, west, north, east)
    }

    /// Geographic center of the installed pack's real tile bounds (used for honest No-GPS overview
    /// centering — never falls back to a hardcoded demo city or `(0, 0)` Null Island!).
    pub fn pack_center(&self) -> Option<GeoCoord> {
        let b = self.pack_bounds()?;
        GeoCoord::new(
            (b.south_lat + b.north_lat) * 0.5,
            (b.west_lon + b.east_lon) * 0.5,
        )
    }

    pub fn cached_tile_count(&self) -> usize {
        self.cache.len()
    }

    pub fn cache_hits(&self) -> u64 {
        self.cache_hits
    }

    pub fn cache_misses(&self) -> u64 {
        self.cache_misses
    }

    pub fn cache_evictions(&self) -> u64 {
        self.cache_evictions
    }

    pub fn ota_swaps_applied(&self) -> u64 {
        self.ota_swaps_applied
    }

    pub fn contains_tile(&self, id: TileId) -> bool {
        self.index.entries.contains_key(&id)
    }

    /// Choose the closest available zoom stored in this pack to `requested_zoom` (preferring
    /// exact match, then nearest lower/equal zoom, then nearest higher zoom).
    pub fn best_available_zoom(&self, requested_zoom: u8) -> Option<u8> {
        if self.available_zooms.is_empty() {
            return None;
        }
        if self.available_zooms.contains(&requested_zoom) {
            return Some(requested_zoom);
        }
        self.available_zooms
            .iter()
            .copied()
            .min_by_key(|&z| (z.abs_diff(requested_zoom), u8::from(z > requested_zoom)))
    }

    /// Verify every single tile's individual CRC32 and geometry schema eagerly.
    pub fn verify_all_tiles(&self) -> Result<(), MapError> {
        verify_all_tiles_in_buffer(&self.pack_bytes, &self.index)
    }

    /// Atomically hot-swap the active tile store with a freshly downloaded OTA `.glmap` pack
    /// (`#4` `OtaAssetKind::OsmTiles`).
    ///
    /// Performs full whole-pack CRC32, monotonic anti-rollback version check, and eager per-tile
    /// CRC32 + schema verification BEFORE mutating `self`. On any error, the existing active map
    /// stays 100% untouched.
    pub fn apply_ota_pack_bytes(
        &mut self,
        bytes: Vec<u8>,
        policy: OtaSwapPolicy,
    ) -> Result<u64, MapError> {
        let candidate_index = parse_and_verify_pack_index(&bytes)?;
        let current = self.index.pack_version;
        let candidate = candidate_index.pack_version;
        if candidate < current || (policy.require_strictly_newer && candidate <= current) {
            return Err(MapError::RollbackRejected {
                current_version: current,
                candidate_version: candidate,
            });
        }
        verify_all_tiles_in_buffer(&bytes, &candidate_index)?;

        let zooms = collect_sorted_zooms(&candidate_index);
        self.pack_bytes = bytes;
        self.index = candidate_index;
        self.available_zooms = zooms;
        self.cache.clear();
        self.ota_swaps_applied = self.ota_swaps_applied.saturating_add(1);
        Ok(candidate)
    }

    /// Securely read an OTA `.glmap` pack from disk and atomically swap it into the active store.
    pub fn apply_ota_pack_file(
        &mut self,
        path: &Path,
        cfg: &TileStoreConfig,
        policy: OtaSwapPolicy,
    ) -> Result<u64, MapError> {
        let bytes = read_pack_file_secure(path, cfg)?;
        self.apply_ota_pack_bytes(bytes, policy)
    }

    /// Read-only cache lookup (zero allocations, zero mutation).
    pub fn peek_cached_tile(&self, id: TileId) -> Option<&VectorTile> {
        self.cache.get(&id).map(|c| &c.tile)
    }

    /// Fetch a decoded tile from the bounded LRU cache, decoding & CRC32-verifying on cache miss.
    pub fn get_or_load_tile(&mut self, id: TileId) -> Result<Option<&VectorTile>, MapError> {
        if !self.index.entries.contains_key(&id) {
            return Ok(None);
        }

        self.access_tick = self.access_tick.saturating_add(1);
        let tick = self.access_tick;

        if self.cache.contains_key(&id) {
            self.cache_hits = self.cache_hits.saturating_add(1);
            if let Some(entry) = self.cache.get_mut(&id) {
                entry.last_used_tick = tick;
            }
            return Ok(self.cache.get(&id).map(|c| &c.tile));
        }

        self.cache_misses = self.cache_misses.saturating_add(1);
        let dir_entry = self.index.entries[&id];
        let slice = &self.pack_bytes[dir_entry.offset..dir_entry.offset + dir_entry.payload_len];
        let actual_crc = crc32_ieee(slice);
        if actual_crc != dir_entry.tile_crc32 {
            return Err(MapError::TileCrcMismatch {
                tile: id,
                expected: dir_entry.tile_crc32,
                actual: actual_crc,
            });
        }
        let tile = decode_tile_payload(id, slice)?;

        if self.cache.len() >= self.max_cached_tiles
            && let Some((&evict_id, _)) = self
                .cache
                .iter()
                .min_by_key(|(_, cached)| cached.last_used_tick)
        {
            self.cache.remove(&evict_id);
            self.cache_evictions = self.cache_evictions.saturating_add(1);
        }

        self.cache.insert(
            id,
            CachedTile {
                tile,
                last_used_tick: tick,
            },
        );
        Ok(self.cache.get(&id).map(|c| &c.tile))
    }

    /// Pre-decode all tiles matching `zoom` (up to `max_cached_tiles`) so the 60 fps render loop
    /// achieves 100% cache hits with zero frame allocations from frame 0.
    pub fn preload_zoom(&mut self, zoom: u8) -> Result<usize, MapError> {
        let ids: Vec<TileId> = self
            .index
            .entries
            .keys()
            .copied()
            .filter(|id| id.z == zoom)
            .take(self.max_cached_tiles)
            .collect();
        let mut loaded = 0usize;
        for id in ids {
            if self.get_or_load_tile(id)?.is_some() {
                loaded += 1;
            }
        }
        Ok(loaded)
    }
}

fn collect_sorted_zooms(index: &VerifiedPackIndex) -> Vec<u8> {
    let set: BTreeSet<u8> = index.entries.keys().map(|id| id.z).collect();
    set.into_iter().collect()
}

fn verify_all_tiles_in_buffer(bytes: &[u8], index: &VerifiedPackIndex) -> Result<(), MapError> {
    for (&id, entry) in &index.entries {
        let slice = &bytes[entry.offset..entry.offset + entry.payload_len];
        let actual_crc = crc32_ieee(slice);
        if actual_crc != entry.tile_crc32 {
            return Err(MapError::TileCrcMismatch {
                tile: id,
                expected: entry.tile_crc32,
                actual: actual_crc,
            });
        }
        let _ = decode_tile_payload(id, slice)?;
    }
    Ok(())
}
