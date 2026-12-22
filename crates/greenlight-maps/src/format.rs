//! Compact, CRC32-Verified Binary Offline Vector Tile Pack Format (`.glmap` v1).
//!
//! Wire Layout (little-endian):
//! - Header:
//!   - `magic: [u8; 4]` = `b"GLMP"`
//!   - `format_version: u16` = `1`
//!   - `flags: u16` = `0`
//!   - `pack_version: u64` (monotonic OTA anti-rollback counter, aligned with `#4` `OtaManifest`)
//!   - `created_epoch_s: u64`
//!   - `tile_count: u32` (`<= MAX_TILES_PER_PACK`)
//!   - `region_len: u16` (`<= MAX_LABEL_BYTES`) + sanitized UTF-8 region name
//! - Tile Directory (`tile_count * 24` bytes):
//!   - `z: u8`, `reserved: [u8; 3]` (must be 0), `x: u32`, `y: u32`,
//!     `offset: u32`, `payload_len: u32`, `tile_crc32: u32`
//! - Tile Payloads (contiguous, non-overlapping, verified individually via `tile_crc32`):
//!   - `feature_count: u16` (`<= MAX_FEATURES_PER_TILE`)
//!   - For each feature:
//!     - `layer: u8`, `kind: u8`, `min_zoom: u8`, `width_hint_px: u8`
//!     - `bbox_min_x: u16`, `bbox_min_y: u16`, `bbox_max_x: u16`, `bbox_max_y: u16`
//!     - `vertex_count: u16` (`<= MAX_VERTICES_PER_FEATURE`)
//!     - `label_len: u8` (`<= MAX_LABEL_BYTES`), `reserved: u8` (`0`)
//!     - `vertices: [(u16, u16); vertex_count]` (quantized `0..=TILE_EXTENT`)
//!     - `label: [u8; label_len]` (sanitized UTF-8)
//! - Footer:
//!   - `pack_crc32: u32` = IEEE 802.3 CRC32 over all preceding bytes.
//!
//! Safety Invariants (1 GiB CMU):
//! - Whole-pack CRC32 verified BEFORE decoding directory or payloads.
//! - Per-tile CRC32 verified BEFORE decoding individual tiles.
//! - Hard ceilings on pack size, tile count, tile payload size, features, vertices, and labels.
//! - Rejects duplicate `TileId`s, overlapping/out-of-bounds offsets, unknown flags/layers,
//!   out-of-extent coordinates (`> TILE_EXTENT`), and trailing garbage bytes.

use crate::geo::{TILE_EXTENT, TileId};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// Magic header identifying a Greenlight Offline Map Pack (`.glmap`).
pub const MAP_PACK_MAGIC: [u8; 4] = *b"GLMP";
/// Supported binary wire schema version.
pub const MAP_PACK_FORMAT_VERSION: u16 = 1;
/// Hard ceiling on a single regional map tile pack loaded into RAM (16 MiB).
pub const MAX_PACK_BYTES: usize = 16 * 1024 * 1024;
/// Hard ceiling on tiles per regional pack.
pub const MAX_TILES_PER_PACK: usize = 4_096;
/// Hard ceiling on one tile's binary payload (512 KiB).
pub const MAX_TILE_PAYLOAD_BYTES: usize = 512 * 1024;
/// Hard ceiling on vector features inside a single tile.
pub const MAX_FEATURES_PER_TILE: usize = 2_048;
/// Hard ceiling on vertices inside a single vector feature.
pub const MAX_VERTICES_PER_FEATURE: usize = 512;
/// Hard ceiling on total vertices across all features in one tile.
pub const MAX_TOTAL_VERTICES_PER_TILE: usize = 16_384;
/// Hard ceiling on sanitized UTF-8 label / region string length in bytes.
pub const MAX_LABEL_BYTES: usize = 64;

const HEADER_FIXED_BYTES: usize = 4 + 2 + 2 + 8 + 8 + 4 + 2;
const DIR_ENTRY_BYTES: usize = 24;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MapError {
    Io(String),
    PackTooLarge {
        size: usize,
        max: usize,
    },
    Truncated,
    InvalidMagic,
    UnsupportedVersion(u16),
    NonZeroReserved,
    PackCrcMismatch {
        expected: u32,
        actual: u32,
    },
    TileCrcMismatch {
        tile: TileId,
        expected: u32,
        actual: u32,
    },
    InvalidTileId {
        z: u8,
        x: u32,
        y: u32,
    },
    DuplicateTile(TileId),
    InvalidTileSlice(TileId),
    LimitExceeded(&'static str),
    InvalidFeature(&'static str),
    InvalidUtf8,
    TrailingBytes(usize),
    PermissionDenied(&'static str),
    RollbackRejected {
        current_version: u64,
        candidate_version: u64,
    },
    InvalidRoute(&'static str),
    TurnByTurnOwnedByCarPlay,
}

impl fmt::Display for MapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(msg) => write!(f, "map I/O error: {msg}"),
            Self::PackTooLarge { size, max } => {
                write!(f, "map pack size {size} exceeds hard ceiling {max}")
            }
            Self::Truncated => write!(f, "truncated map pack"),
            Self::InvalidMagic => write!(f, "invalid map pack magic (expected GLMP)"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported map pack version {v}"),
            Self::NonZeroReserved => write!(f, "non-zero reserved header or directory bytes"),
            Self::PackCrcMismatch { expected, actual } => {
                write!(
                    f,
                    "pack CRC32 mismatch: expected 0x{expected:08X}, got 0x{actual:08X}"
                )
            }
            Self::TileCrcMismatch {
                tile,
                expected,
                actual,
            } => write!(
                f,
                "tile {}/{}/{} CRC32 mismatch: expected 0x{expected:08X}, got 0x{actual:08X}",
                tile.z, tile.x, tile.y
            ),
            Self::InvalidTileId { z, x, y } => write!(f, "invalid tile id {z}/{x}/{y}"),
            Self::DuplicateTile(t) => write!(f, "duplicate tile {}/{}/{}", t.z, t.x, t.y),
            Self::InvalidTileSlice(t) => {
                write!(f, "invalid tile payload slice {}/{}/{}", t.z, t.x, t.y)
            }
            Self::LimitExceeded(what) => write!(f, "map pack safety limit exceeded: {what}"),
            Self::InvalidFeature(what) => write!(f, "invalid vector feature: {what}"),
            Self::InvalidUtf8 => write!(f, "invalid UTF-8 label or region string"),
            Self::TrailingBytes(n) => write!(f, "unexpected {n} trailing bytes in map pack"),
            Self::PermissionDenied(what) => write!(f, "map loader security policy denied: {what}"),
            Self::RollbackRejected {
                current_version,
                candidate_version,
            } => write!(
                f,
                "OTA map rollback rejected: candidate v{candidate_version} < active v{current_version}"
            ),
            Self::InvalidRoute(what) => write!(f, "invalid navigation route: {what}"),
            Self::TurnByTurnOwnedByCarPlay => {
                write!(f, "turn-by-turn guidance is currently owned by CarPlay")
            }
        }
    }
}

impl std::error::Error for MapError {}

/// Renderable semantic map layer ordered back-to-front for Kodo GLES2 / CPU rendering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(u8)]
pub enum FeatureLayer {
    Water = 0,
    Park = 1,
    Road = 2,
    Arterial = 3,
    RouteOverlay = 4,
    Label = 5,
}

impl FeatureLayer {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Water),
            1 => Some(Self::Park),
            2 => Some(Self::Road),
            3 => Some(Self::Arterial),
            4 => Some(Self::RouteOverlay),
            5 => Some(Self::Label),
            _ => None,
        }
    }
}

/// Geometric primitive type for a [`VectorFeature`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(u8)]
pub enum GeometryKind {
    Point = 0,
    Polyline = 1,
    Polygon = 2,
}

impl GeometryKind {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Point),
            1 => Some(Self::Polyline),
            2 => Some(Self::Polygon),
            _ => None,
        }
    }
}

/// One vector feature inside a quantized tile (`0..=TILE_EXTENT`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VectorFeature {
    pub layer: FeatureLayer,
    pub kind: GeometryKind,
    pub min_zoom: u8,
    pub width_hint_px: u8,
    pub bbox_min: (u16, u16),
    pub bbox_max: (u16, u16),
    pub vertices: Vec<(u16, u16)>,
    pub label: Option<String>,
}

impl VectorFeature {
    /// Construct a validated vector feature, automatically computing its local AABB and
    /// sanitizing its optional label.
    pub fn new(
        layer: FeatureLayer,
        kind: GeometryKind,
        min_zoom: u8,
        width_hint_px: u8,
        vertices: Vec<(u16, u16)>,
        label: Option<&str>,
    ) -> Result<Self, MapError> {
        let min_verts = match kind {
            GeometryKind::Point => 1,
            GeometryKind::Polyline => 2,
            GeometryKind::Polygon => 3,
        };
        if vertices.len() < min_verts {
            return Err(MapError::InvalidFeature(
                "insufficient vertices for geometry kind",
            ));
        }
        if vertices.len() > MAX_VERTICES_PER_FEATURE {
            return Err(MapError::LimitExceeded("MAX_VERTICES_PER_FEATURE"));
        }
        let mut min_x = u16::MAX;
        let mut min_y = u16::MAX;
        let mut max_x = 0u16;
        let mut max_y = 0u16;
        for &(x, y) in &vertices {
            if x > TILE_EXTENT || y > TILE_EXTENT {
                return Err(MapError::InvalidFeature("vertex exceeds TILE_EXTENT"));
            }
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
        let sanitized_label = label.and_then(sanitize_label);
        Ok(Self {
            layer,
            kind,
            min_zoom,
            width_hint_px,
            bbox_min: (min_x, min_y),
            bbox_max: (max_x, max_y),
            vertices,
            label: sanitized_label,
        })
    }
}

/// Decoded vector tile containing bounded geometry features.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VectorTile {
    pub id: TileId,
    pub features: Vec<VectorFeature>,
}

/// Regional offline vector tile pack metadata + tile map.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MapPack {
    pub region_name: String,
    /// Monotonic version counter aligned with `#4` `OtaManifest.version_code`.
    pub pack_version: u64,
    pub created_epoch_s: u64,
    pub tiles: BTreeMap<TileId, VectorTile>,
}

/// Strip ASCII/Unicode control characters and truncate cleanly on a UTF-8 char boundary to
/// `<= MAX_LABEL_BYTES`.
pub fn sanitize_label(raw: &str) -> Option<String> {
    let mut out = String::new();
    for ch in raw.chars() {
        if ch == '\0' {
            break;
        }
        if ch.is_control() {
            continue;
        }
        if out.len() + ch.len_utf8() > MAX_LABEL_BYTES {
            break;
        }
        out.push(ch);
    }
    let trimmed = out.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_owned())
    }
}

/// Standard IEEE 802.3 CRC32 (`0xEDB8_8320` reflected polynomial), zero external crates.
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320u32 & mask);
        }
    }
    !crc
}

/// Encode a single [`VectorTile`] into its compact binary payload.
pub fn encode_tile_payload(tile: &VectorTile) -> Result<Vec<u8>, MapError> {
    if tile.features.len() > MAX_FEATURES_PER_TILE {
        return Err(MapError::LimitExceeded("MAX_FEATURES_PER_TILE"));
    }
    let mut out = Vec::new();
    out.extend_from_slice(&(tile.features.len() as u16).to_le_bytes());

    let mut total_verts = 0usize;
    for feat in &tile.features {
        let min_verts = match feat.kind {
            GeometryKind::Point => 1,
            GeometryKind::Polyline => 2,
            GeometryKind::Polygon => 3,
        };
        if feat.vertices.len() < min_verts {
            return Err(MapError::InvalidFeature("insufficient vertices"));
        }
        if feat.vertices.len() > MAX_VERTICES_PER_FEATURE {
            return Err(MapError::LimitExceeded("MAX_VERTICES_PER_FEATURE"));
        }
        total_verts = total_verts.saturating_add(feat.vertices.len());
        if total_verts > MAX_TOTAL_VERTICES_PER_TILE {
            return Err(MapError::LimitExceeded("MAX_TOTAL_VERTICES_PER_TILE"));
        }

        let clean_label = feat.label.as_deref().and_then(sanitize_label);
        let label_bytes: &[u8] = clean_label.as_deref().map_or(&[], str::as_bytes);

        // Recompute tight AABB on encode so malformed caller structs cannot emit stale bounds.
        let mut min_x = u16::MAX;
        let mut min_y = u16::MAX;
        let mut max_x = 0u16;
        let mut max_y = 0u16;
        for &(x, y) in &feat.vertices {
            if x > TILE_EXTENT || y > TILE_EXTENT {
                return Err(MapError::InvalidFeature("vertex exceeds TILE_EXTENT"));
            }
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }

        out.push(feat.layer as u8);
        out.push(feat.kind as u8);
        out.push(feat.min_zoom);
        out.push(feat.width_hint_px);
        out.extend_from_slice(&min_x.to_le_bytes());
        out.extend_from_slice(&min_y.to_le_bytes());
        out.extend_from_slice(&max_x.to_le_bytes());
        out.extend_from_slice(&max_y.to_le_bytes());
        out.extend_from_slice(&(feat.vertices.len() as u16).to_le_bytes());
        out.push(label_bytes.len() as u8);
        out.push(0u8); // reserved

        for &(x, y) in &feat.vertices {
            out.extend_from_slice(&x.to_le_bytes());
            out.extend_from_slice(&y.to_le_bytes());
        }
        out.extend_from_slice(label_bytes);
    }

    if out.len() > MAX_TILE_PAYLOAD_BYTES {
        return Err(MapError::LimitExceeded("MAX_TILE_PAYLOAD_BYTES"));
    }
    Ok(out)
}

/// Decode and validate a single [`VectorTile`] from a CRC32-verified binary payload.
pub fn decode_tile_payload(id: TileId, bytes: &[u8]) -> Result<VectorTile, MapError> {
    if bytes.len() > MAX_TILE_PAYLOAD_BYTES {
        return Err(MapError::LimitExceeded("MAX_TILE_PAYLOAD_BYTES"));
    }
    if bytes.len() < 2 {
        return Err(MapError::Truncated);
    }
    let feature_count = usize::from(u16::from_le_bytes([bytes[0], bytes[1]]));
    if feature_count > MAX_FEATURES_PER_TILE {
        return Err(MapError::LimitExceeded("MAX_FEATURES_PER_TILE"));
    }

    let mut pos = 2usize;
    let mut features = Vec::with_capacity(feature_count.min(bytes.len() / 16));
    let mut total_verts = 0usize;

    for _ in 0..feature_count {
        if pos + 16 > bytes.len() {
            return Err(MapError::Truncated);
        }
        let layer = FeatureLayer::from_u8(bytes[pos])
            .ok_or(MapError::InvalidFeature("unknown feature layer"))?;
        let kind = GeometryKind::from_u8(bytes[pos + 1])
            .ok_or(MapError::InvalidFeature("unknown geometry kind"))?;
        let min_zoom = bytes[pos + 2];
        let width_hint_px = bytes[pos + 3];
        let bbox_min_x = u16::from_le_bytes([bytes[pos + 4], bytes[pos + 5]]);
        let bbox_min_y = u16::from_le_bytes([bytes[pos + 6], bytes[pos + 7]]);
        let bbox_max_x = u16::from_le_bytes([bytes[pos + 8], bytes[pos + 9]]);
        let bbox_max_y = u16::from_le_bytes([bytes[pos + 10], bytes[pos + 11]]);
        let vertex_count = usize::from(u16::from_le_bytes([bytes[pos + 12], bytes[pos + 13]]));
        let label_len = usize::from(bytes[pos + 14]);
        let reserved = bytes[pos + 15];
        pos += 16;

        if reserved != 0 {
            return Err(MapError::NonZeroReserved);
        }
        let min_verts = match kind {
            GeometryKind::Point => 1,
            GeometryKind::Polyline => 2,
            GeometryKind::Polygon => 3,
        };
        if vertex_count < min_verts {
            return Err(MapError::InvalidFeature("insufficient vertices for kind"));
        }
        if vertex_count > MAX_VERTICES_PER_FEATURE {
            return Err(MapError::LimitExceeded("MAX_VERTICES_PER_FEATURE"));
        }
        if label_len > MAX_LABEL_BYTES {
            return Err(MapError::LimitExceeded("MAX_LABEL_BYTES"));
        }
        total_verts = total_verts.saturating_add(vertex_count);
        if total_verts > MAX_TOTAL_VERTICES_PER_TILE {
            return Err(MapError::LimitExceeded("MAX_TOTAL_VERTICES_PER_TILE"));
        }

        let vert_bytes = vertex_count
            .checked_mul(4)
            .ok_or(MapError::LimitExceeded("vertex bytes overflow"))?;
        let end = pos
            .checked_add(vert_bytes)
            .and_then(|v| v.checked_add(label_len))
            .ok_or(MapError::Truncated)?;
        if end > bytes.len() {
            return Err(MapError::Truncated);
        }

        let mut vertices = Vec::with_capacity(vertex_count);
        let mut calc_min_x = u16::MAX;
        let mut calc_min_y = u16::MAX;
        let mut calc_max_x = 0u16;
        let mut calc_max_y = 0u16;
        for _ in 0..vertex_count {
            let x = u16::from_le_bytes([bytes[pos], bytes[pos + 1]]);
            let y = u16::from_le_bytes([bytes[pos + 2], bytes[pos + 3]]);
            pos += 4;
            if x > TILE_EXTENT || y > TILE_EXTENT {
                return Err(MapError::InvalidFeature("vertex exceeds TILE_EXTENT"));
            }
            calc_min_x = calc_min_x.min(x);
            calc_min_y = calc_min_y.min(y);
            calc_max_x = calc_max_x.max(x);
            calc_max_y = calc_max_y.max(y);
            vertices.push((x, y));
        }

        // Verify stored AABB is consistent with decoded vertices (prevents culling spoof).
        if bbox_min_x > calc_min_x
            || bbox_min_y > calc_min_y
            || bbox_max_x < calc_max_x
            || bbox_max_y < calc_max_y
            || bbox_max_x > TILE_EXTENT
            || bbox_max_y > TILE_EXTENT
        {
            return Err(MapError::InvalidFeature(
                "inconsistent feature bounding box",
            ));
        }

        let label = if label_len > 0 {
            let raw = std::str::from_utf8(&bytes[pos..pos + label_len])
                .map_err(|_| MapError::InvalidUtf8)?;
            pos += label_len;
            sanitize_label(raw)
        } else {
            None
        };

        features.push(VectorFeature {
            layer,
            kind,
            min_zoom,
            width_hint_px,
            bbox_min: (calc_min_x, calc_min_y),
            bbox_max: (calc_max_x, calc_max_y),
            vertices,
            label,
        });
    }

    if pos != bytes.len() {
        return Err(MapError::TrailingBytes(bytes.len() - pos));
    }

    Ok(VectorTile { id, features })
}

/// Encode a complete [`MapPack`] into a self-contained, doubly CRC32-protected `.glmap` binary.
pub fn encode_pack(pack: &MapPack) -> Result<Vec<u8>, MapError> {
    if pack.tiles.len() > MAX_TILES_PER_PACK {
        return Err(MapError::LimitExceeded("MAX_TILES_PER_PACK"));
    }
    let region_clean = sanitize_label(&pack.region_name).unwrap_or_else(|| "Greenlight".into());
    let region_bytes = region_clean.as_bytes();

    // Encode all tile payloads first so we know exact directory offsets.
    let mut encoded_tiles: Vec<(TileId, Vec<u8>, u32)> = Vec::with_capacity(pack.tiles.len());
    for (&id, tile) in &pack.tiles {
        if TileId::new(id.z, id.x, id.y).is_none() || tile.id != id {
            return Err(MapError::InvalidTileId {
                z: id.z,
                x: id.x,
                y: id.y,
            });
        }
        let payload = encode_tile_payload(tile)?;
        let crc = crc32_ieee(&payload);
        encoded_tiles.push((id, payload, crc));
    }

    let header_len = HEADER_FIXED_BYTES + region_bytes.len();
    let dir_len = encoded_tiles
        .len()
        .checked_mul(DIR_ENTRY_BYTES)
        .ok_or(MapError::LimitExceeded("directory size overflow"))?;
    let payload_start = header_len
        .checked_add(dir_len)
        .ok_or(MapError::LimitExceeded("payload start overflow"))?;

    let mut total_payload = 0usize;
    for (_, p, _) in &encoded_tiles {
        total_payload = total_payload
            .checked_add(p.len())
            .ok_or(MapError::LimitExceeded("total payload overflow"))?;
    }
    let total_size = payload_start
        .checked_add(total_payload)
        .and_then(|n| n.checked_add(4))
        .ok_or(MapError::LimitExceeded("total pack size overflow"))?;
    if total_size > MAX_PACK_BYTES {
        return Err(MapError::PackTooLarge {
            size: total_size,
            max: MAX_PACK_BYTES,
        });
    }

    let mut out = Vec::with_capacity(total_size);
    out.extend_from_slice(&MAP_PACK_MAGIC);
    out.extend_from_slice(&MAP_PACK_FORMAT_VERSION.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // flags
    out.extend_from_slice(&pack.pack_version.to_le_bytes());
    out.extend_from_slice(&pack.created_epoch_s.to_le_bytes());
    out.extend_from_slice(&(encoded_tiles.len() as u32).to_le_bytes());
    out.extend_from_slice(&(region_bytes.len() as u16).to_le_bytes());
    out.extend_from_slice(region_bytes);

    let mut cursor = payload_start;
    for (id, payload, tile_crc) in &encoded_tiles {
        out.push(id.z);
        out.extend_from_slice(&[0u8; 3]);
        out.extend_from_slice(&id.x.to_le_bytes());
        out.extend_from_slice(&id.y.to_le_bytes());
        out.extend_from_slice(&(cursor as u32).to_le_bytes());
        out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        out.extend_from_slice(&tile_crc.to_le_bytes());
        cursor += payload.len();
    }

    for (_, payload, _) in &encoded_tiles {
        out.extend_from_slice(payload);
    }

    let pack_crc = crc32_ieee(&out);
    out.extend_from_slice(&pack_crc.to_le_bytes());
    Ok(out)
}

/// Verified directory metadata for a single tile inside a `.glmap` binary (enables lazy
/// per-tile decoding inside a bounded LRU cache without parsing unused tiles).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TileDirectoryEntry {
    pub id: TileId,
    pub offset: usize,
    pub payload_len: usize,
    pub tile_crc32: u32,
}

/// Verified pack header + tile directory parsed after whole-pack CRC32 verification.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VerifiedPackIndex {
    pub region_name: String,
    pub pack_version: u64,
    pub created_epoch_s: u64,
    pub entries: BTreeMap<TileId, TileDirectoryEntry>,
}

/// Verify whole-pack CRC32, header invariants, and directory bounds without decoding all tile
/// geometries up front.
pub fn parse_and_verify_pack_index(bytes: &[u8]) -> Result<VerifiedPackIndex, MapError> {
    if bytes.len() > MAX_PACK_BYTES {
        return Err(MapError::PackTooLarge {
            size: bytes.len(),
            max: MAX_PACK_BYTES,
        });
    }
    if bytes.len() < HEADER_FIXED_BYTES + 4 {
        return Err(MapError::Truncated);
    }
    if bytes[0..4] != MAP_PACK_MAGIC {
        return Err(MapError::InvalidMagic);
    }

    // Verify whole-pack CRC32 FIRST before trusting any length or offset field!
    let body_len = bytes.len() - 4;
    let expected_crc = u32::from_le_bytes([
        bytes[body_len],
        bytes[body_len + 1],
        bytes[body_len + 2],
        bytes[body_len + 3],
    ]);
    let actual_crc = crc32_ieee(&bytes[..body_len]);
    if expected_crc != actual_crc {
        return Err(MapError::PackCrcMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }

    let version = u16::from_le_bytes([bytes[4], bytes[5]]);
    if version != MAP_PACK_FORMAT_VERSION {
        return Err(MapError::UnsupportedVersion(version));
    }
    let flags = u16::from_le_bytes([bytes[6], bytes[7]]);
    if flags != 0 {
        return Err(MapError::NonZeroReserved);
    }

    let pack_version = u64::from_le_bytes([
        bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15],
    ]);
    let created_epoch_s = u64::from_le_bytes([
        bytes[16], bytes[17], bytes[18], bytes[19], bytes[20], bytes[21], bytes[22], bytes[23],
    ]);
    let tile_count = usize::try_from(u32::from_le_bytes([
        bytes[24], bytes[25], bytes[26], bytes[27],
    ]))
    .map_err(|_| MapError::LimitExceeded("MAX_TILES_PER_PACK"))?;
    if tile_count > MAX_TILES_PER_PACK {
        return Err(MapError::LimitExceeded("MAX_TILES_PER_PACK"));
    }

    let region_len = usize::from(u16::from_le_bytes([bytes[28], bytes[29]]));
    if region_len > MAX_LABEL_BYTES {
        return Err(MapError::LimitExceeded("MAX_LABEL_BYTES"));
    }

    let dir_start = HEADER_FIXED_BYTES
        .checked_add(region_len)
        .ok_or(MapError::Truncated)?;
    let dir_bytes = tile_count
        .checked_mul(DIR_ENTRY_BYTES)
        .ok_or(MapError::LimitExceeded("directory overflow"))?;
    let payload_region_start = dir_start
        .checked_add(dir_bytes)
        .ok_or(MapError::Truncated)?;
    if payload_region_start > body_len {
        return Err(MapError::Truncated);
    }

    let region_raw = std::str::from_utf8(&bytes[HEADER_FIXED_BYTES..dir_start])
        .map_err(|_| MapError::InvalidUtf8)?;
    let region_name = sanitize_label(region_raw).unwrap_or_else(|| "Greenlight".into());

    let mut entries = BTreeMap::new();
    let mut seen_ids = BTreeSet::new();
    let mut expected_offset = payload_region_start;
    let mut pos = dir_start;

    for _ in 0..tile_count {
        let z = bytes[pos];
        if bytes[pos + 1] != 0 || bytes[pos + 2] != 0 || bytes[pos + 3] != 0 {
            return Err(MapError::NonZeroReserved);
        }
        let x = u32::from_le_bytes([
            bytes[pos + 4],
            bytes[pos + 5],
            bytes[pos + 6],
            bytes[pos + 7],
        ]);
        let y = u32::from_le_bytes([
            bytes[pos + 8],
            bytes[pos + 9],
            bytes[pos + 10],
            bytes[pos + 11],
        ]);
        let offset = usize::try_from(u32::from_le_bytes([
            bytes[pos + 12],
            bytes[pos + 13],
            bytes[pos + 14],
            bytes[pos + 15],
        ]))
        .map_err(|_| MapError::InvalidTileSlice(TileId { z, x, y }))?;
        let payload_len = usize::try_from(u32::from_le_bytes([
            bytes[pos + 16],
            bytes[pos + 17],
            bytes[pos + 18],
            bytes[pos + 19],
        ]))
        .map_err(|_| MapError::LimitExceeded("MAX_TILE_PAYLOAD_BYTES"))?;
        let tile_crc32 = u32::from_le_bytes([
            bytes[pos + 20],
            bytes[pos + 21],
            bytes[pos + 22],
            bytes[pos + 23],
        ]);
        pos += DIR_ENTRY_BYTES;

        let id = TileId::new(z, x, y).ok_or(MapError::InvalidTileId { z, x, y })?;
        if !seen_ids.insert(id) {
            return Err(MapError::DuplicateTile(id));
        }
        if payload_len > MAX_TILE_PAYLOAD_BYTES {
            return Err(MapError::LimitExceeded("MAX_TILE_PAYLOAD_BYTES"));
        }
        // Require strictly contiguous, non-overlapping payloads covering the exact body.
        let end = offset
            .checked_add(payload_len)
            .ok_or(MapError::InvalidTileSlice(id))?;
        if offset != expected_offset || end > body_len {
            return Err(MapError::InvalidTileSlice(id));
        }
        expected_offset = end;

        entries.insert(
            id,
            TileDirectoryEntry {
                id,
                offset,
                payload_len,
                tile_crc32,
            },
        );
    }

    if expected_offset != body_len {
        return Err(MapError::TrailingBytes(body_len - expected_offset));
    }

    Ok(VerifiedPackIndex {
        region_name,
        pack_version,
        created_epoch_s,
        entries,
    })
}

/// Decode and verify every tile in a `.glmap` pack eagerly.
pub fn decode_pack(bytes: &[u8]) -> Result<MapPack, MapError> {
    let index = parse_and_verify_pack_index(bytes)?;
    let mut tiles = BTreeMap::new();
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
        let tile = decode_tile_payload(id, slice)?;
        tiles.insert(id, tile);
    }
    Ok(MapPack {
        region_name: index.region_name,
        pack_version: index.pack_version,
        created_epoch_s: index.created_epoch_s,
        tiles,
    })
}
