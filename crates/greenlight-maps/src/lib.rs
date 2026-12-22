//! `greenlight-maps`: Offline Vector Map Tile Store, 60 FPS Viewport Culler & Turn-by-Turn Engine.
//!
//! Clean-room, hardware-agnostic Layer-2 navigation engine (GitHub Issue #24) supporting
//! `#1` (Wake for Navigation Updates), `#2` (CarPlay `turnByTurn` mutual exclusion), and
//! `#4` (post-drive Home Wi-Fi signed OTA `OtaAssetKind::OsmTiles` map pack updates):
//! - [`geo`]: Validated WGS84 geodesy, Web Mercator slippy-tile math, Haversine & segment projection.
//! - [`format`]: Compact `.glmap` v1 binary vector tile pack format with whole-pack + per-tile
//!   IEEE CRC32 integrity and strict 1 GiB CMU memory ceilings.
//! - [`store`]: Symlink-safe (`O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`), bounded-LRU [`TileStore`]
//!   with atomic anti-rollback OTA pack hot-swap.
//! - [`cull`]: Zero-alloc-per-frame 60 fps 800×480 heading-up viewport culler & screen projector.
//! - [`madison`]: Built-in Madison, WI Isthmus vector fixture (Lakes Mendota/Monona, Capitol
//!   Square, arterials, roads, labels) and multi-maneuver sample route.
//! - [`guidance`]: Deterministic turn-by-turn guidance engine emitting `greenlight_hal::HudCommand`,
//!   `WakeReason::NavigationManeuver` triggers, and leak-free CarPlay `turnByTurn` arbitration.

pub mod cull;
pub mod format;
pub mod geo;
pub mod guidance;
pub mod madison;
pub mod store;

pub use cull::{
    CullStats, CulledLabel, CulledPrimitive, DEFAULT_VIEWPORT_HEIGHT_PX, DEFAULT_VIEWPORT_WIDTH_PX,
    MAX_FRAME_LABELS, MAX_FRAME_PRIMITIVES, MAX_FRAME_VERTICES, MAX_VISIBLE_TILES_PER_FRAME,
    PIXELS_PER_TILE, ScreenVertex, ViewportCamera, ViewportFrame, cull_into_viewport,
    enumerate_visible_tiles,
};
pub use format::{
    FeatureLayer, GeometryKind, MAP_PACK_FORMAT_VERSION, MAP_PACK_MAGIC, MAX_FEATURES_PER_TILE,
    MAX_LABEL_BYTES, MAX_PACK_BYTES, MAX_TILE_PAYLOAD_BYTES, MAX_TILES_PER_PACK,
    MAX_TOTAL_VERTICES_PER_TILE, MAX_VERTICES_PER_FEATURE, MapError, MapPack, TileDirectoryEntry,
    VectorFeature, VectorTile, VerifiedPackIndex, crc32_ieee, decode_pack, decode_tile_payload,
    encode_pack, encode_tile_payload, parse_and_verify_pack_index, sanitize_label,
};
pub use geo::{
    EARTH_RADIUS_M, GeoBounds, GeoCoord, MAX_MERCATOR_LAT_DEG, MAX_TILE_ZOOM, SegmentProjection,
    TILE_EXTENT, TileId, fractional_tile_to_geo, geo_to_fractional_tile, geo_to_tile,
    geo_to_tile_local_u16, haversine_distance_m, initial_bearing_deg, project_point_to_segment_m,
    signed_angle_delta_deg, tile_bounds, tile_local_to_geo,
};
pub use guidance::{
    DEFAULT_WAKE_THRESHOLDS_M, GpsFix, GuidanceConfig, GuidanceEngine, GuidanceState,
    GuidanceUpdate, MAX_ROUTE_POINTS, MAX_ROUTE_STEPS, NavWakeKind, RoutePlan, RouteStep,
    WakeForNavTrigger,
};
pub use madison::{
    MADISON_CAPITOL_COORD, build_madison_isthmus_pack, build_madison_isthmus_store,
    madison_isthmus_sample_route,
};
pub use store::{
    DEFAULT_ALLOWED_MAP_ROOTS, DEFAULT_MAX_CACHED_TILES, MAX_CACHED_TILES_HARD_CAP, OtaSwapPolicy,
    TileStore, TileStoreConfig, read_pack_file_secure,
};
