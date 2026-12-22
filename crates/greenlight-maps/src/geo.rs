//! Automotive Geodesy, Web Mercator Slippy-Tile Coordinates & Tangent-Plane Geometry.
//!
//! All constructors and projections reject non-finite (`NaN`/`Inf`) and out-of-range
//! coordinates so corrupt GPS fixes or adversarial tile files can never propagate `NaN`
//! into HUD commands or GLES2 vertex buffers.

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Standard Web Mercator latitude clamp (`atan(sinh(pi))` in degrees).
pub const MAX_MERCATOR_LAT_DEG: f64 = 85.051_128_78;
/// Earth mean volumetric radius in meters (WGS84).
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;
/// Quantized local coordinate extent inside a single vector tile (`0..=4096`).
pub const TILE_EXTENT: u16 = 4_096;
/// Maximum supported slippy-tile zoom level (`0..=18`).
pub const MAX_TILE_ZOOM: u8 = 18;

/// Validated WGS84 geographic coordinate.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoCoord {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

impl GeoCoord {
    /// Construct a validated coordinate, rejecting `NaN`/`Inf` or out-of-bounds values.
    pub fn new(lat_deg: f64, lon_deg: f64) -> Option<Self> {
        if !lat_deg.is_finite() || !lon_deg.is_finite() {
            return None;
        }
        if !(-MAX_MERCATOR_LAT_DEG..=MAX_MERCATOR_LAT_DEG).contains(&lat_deg)
            || !(-180.0..=180.0).contains(&lon_deg)
        {
            return None;
        }
        Some(Self { lat_deg, lon_deg })
    }

    /// Construct from signed `1e-7` degree integer microdegrees (compact on-disk format).
    pub fn from_e7(lat_e7: i32, lon_e7: i32) -> Option<Self> {
        Self::new(f64::from(lat_e7) * 1e-7, f64::from(lon_e7) * 1e-7)
    }

    pub fn to_e7(self) -> (i32, i32) {
        (
            (self.lat_deg * 1e7)
                .round()
                .clamp(-900_000_000.0, 900_000_000.0) as i32,
            (self.lon_deg * 1e7)
                .round()
                .clamp(-1_800_000_000.0, 1_800_000_000.0) as i32,
        )
    }
}

/// Axis-aligned geographic bounding box (`south <= north`, `west <= east`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GeoBounds {
    pub south_lat: f64,
    pub west_lon: f64,
    pub north_lat: f64,
    pub east_lon: f64,
}

impl GeoBounds {
    pub fn new(south_lat: f64, west_lon: f64, north_lat: f64, east_lon: f64) -> Option<Self> {
        let sw = GeoCoord::new(south_lat, west_lon)?;
        let ne = GeoCoord::new(north_lat, east_lon)?;
        if sw.lat_deg > ne.lat_deg || sw.lon_deg > ne.lon_deg {
            return None;
        }
        Some(Self {
            south_lat: sw.lat_deg,
            west_lon: sw.lon_deg,
            north_lat: ne.lat_deg,
            east_lon: ne.lon_deg,
        })
    }

    pub fn intersects(&self, other: &Self) -> bool {
        self.west_lon <= other.east_lon
            && self.east_lon >= other.west_lon
            && self.south_lat <= other.north_lat
            && self.north_lat >= other.south_lat
    }

    pub fn contains(&self, coord: GeoCoord) -> bool {
        coord.lat_deg >= self.south_lat
            && coord.lat_deg <= self.north_lat
            && coord.lon_deg >= self.west_lon
            && coord.lon_deg <= self.east_lon
    }
}

/// Slippy-map XYZ tile coordinate (`z in 0..=18`, `x, y < 2^z`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct TileId {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

impl TileId {
    pub fn new(z: u8, x: u32, y: u32) -> Option<Self> {
        if z > MAX_TILE_ZOOM {
            return None;
        }
        let dim = 1u32 << z;
        if x >= dim || y >= dim {
            return None;
        }
        Some(Self { z, x, y })
    }

    pub const fn grid_dim(zoom: u8) -> u32 {
        if zoom > MAX_TILE_ZOOM {
            1u32 << MAX_TILE_ZOOM
        } else {
            1u32 << zoom
        }
    }
}

/// Convert WGS84 coordinate into fractional Web Mercator tile coordinates `(fx, fy)` at `zoom`.
/// Non-finite inputs safely map to `(0.0, 0.0)` so `NaN` can never propagate into rasterizers.
pub fn geo_to_fractional_tile(coord: GeoCoord, zoom: u8) -> (f64, f64) {
    if !coord.lat_deg.is_finite() || !coord.lon_deg.is_finite() {
        return (0.0, 0.0);
    }
    let z = zoom.min(MAX_TILE_ZOOM);
    let n = f64::from(1u32 << z);
    let lat_rad = coord
        .lat_deg
        .clamp(-MAX_MERCATOR_LAT_DEG, MAX_MERCATOR_LAT_DEG)
        .to_radians();
    let lon_deg = coord.lon_deg.clamp(-180.0, 180.0);
    let fx = ((lon_deg + 180.0) / 360.0) * n;
    let fy = (1.0 - (lat_rad.tan() + (1.0 / lat_rad.cos())).ln() / PI) * 0.5 * n;
    (
        if fx.is_finite() {
            fx.clamp(0.0, n)
        } else {
            0.0
        },
        if fy.is_finite() {
            fy.clamp(0.0, n)
        } else {
            0.0
        },
    )
}

/// Convert fractional Web Mercator tile coordinates `(fx, fy)` at `zoom` back to WGS84.
pub fn fractional_tile_to_geo(fx: f64, fy: f64, zoom: u8) -> GeoCoord {
    if !fx.is_finite() || !fy.is_finite() {
        return GeoCoord {
            lat_deg: 0.0,
            lon_deg: 0.0,
        };
    }
    let z = zoom.min(MAX_TILE_ZOOM);
    let n = f64::from(1u32 << z);
    let lon_deg = ((fx / n) * 360.0 - 180.0).clamp(-180.0, 180.0);
    let merc_y = PI * (1.0 - 2.0 * (fy / n));
    let lat_deg = merc_y
        .sinh()
        .atan()
        .to_degrees()
        .clamp(-MAX_MERCATOR_LAT_DEG, MAX_MERCATOR_LAT_DEG);
    GeoCoord { lat_deg, lon_deg }
}

/// Map a geographic point to its containing slippy tile at `zoom`.
pub fn geo_to_tile(coord: GeoCoord, zoom: u8) -> TileId {
    let z = zoom.min(MAX_TILE_ZOOM);
    let max_idx = (1u32 << z) - 1;
    let (fx, fy) = geo_to_fractional_tile(coord, z);
    TileId {
        z,
        x: (fx.floor() as u32).min(max_idx),
        y: (fy.floor() as u32).min(max_idx),
    }
}

/// Geographic bounds covered by `tile`.
pub fn tile_bounds(tile: TileId) -> GeoBounds {
    let nw = fractional_tile_to_geo(f64::from(tile.x), f64::from(tile.y), tile.z);
    let se = fractional_tile_to_geo(f64::from(tile.x + 1), f64::from(tile.y + 1), tile.z);
    GeoBounds {
        south_lat: se.lat_deg,
        west_lon: nw.lon_deg,
        north_lat: nw.lat_deg,
        east_lon: se.lon_deg,
    }
}

/// Quantize `coord` into tile-local `[0..=TILE_EXTENT]` coordinates relative to `tile`.
pub fn geo_to_tile_local_u16(coord: GeoCoord, tile: TileId) -> (u16, u16) {
    let (fx, fy) = geo_to_fractional_tile(coord, tile.z);
    let lx = ((fx - f64::from(tile.x)) * f64::from(TILE_EXTENT))
        .round()
        .clamp(0.0, f64::from(TILE_EXTENT)) as u16;
    let ly = ((fy - f64::from(tile.y)) * f64::from(TILE_EXTENT))
        .round()
        .clamp(0.0, f64::from(TILE_EXTENT)) as u16;
    (lx, ly)
}

/// Convert tile-local `[0..=TILE_EXTENT]` coordinates back to WGS84.
pub fn tile_local_to_geo(tile: TileId, lx: u16, ly: u16) -> GeoCoord {
    let fx = f64::from(tile.x) + f64::from(lx) / f64::from(TILE_EXTENT);
    let fy = f64::from(tile.y) + f64::from(ly) / f64::from(TILE_EXTENT);
    fractional_tile_to_geo(fx, fy, tile.z)
}

/// Great-circle Haversine distance in meters between two WGS84 points.
pub fn haversine_distance_m(a: GeoCoord, b: GeoCoord) -> f64 {
    if !a.lat_deg.is_finite()
        || !a.lon_deg.is_finite()
        || !b.lat_deg.is_finite()
        || !b.lon_deg.is_finite()
    {
        return 0.0;
    }
    let lat1 = a.lat_deg.to_radians();
    let lat2 = b.lat_deg.to_radians();
    let dlat = (b.lat_deg - a.lat_deg).to_radians();
    let dlon = (b.lon_deg - a.lon_deg).to_radians();
    let s1 = (dlat * 0.5).sin();
    let s2 = (dlon * 0.5).sin();
    let h = (s1 * s1 + lat1.cos() * lat2.cos() * s2 * s2).clamp(0.0, 1.0);
    2.0 * EARTH_RADIUS_M * h.sqrt().asin()
}

/// Initial forward azimuth from `a` to `b` in degrees (`0.0..360.0`, 0 = North, 90 = East).
pub fn initial_bearing_deg(a: GeoCoord, b: GeoCoord) -> f64 {
    if !a.lat_deg.is_finite()
        || !a.lon_deg.is_finite()
        || !b.lat_deg.is_finite()
        || !b.lon_deg.is_finite()
    {
        return 0.0;
    }
    let lat1 = a.lat_deg.to_radians();
    let lat2 = b.lat_deg.to_radians();
    let dlon = (b.lon_deg - a.lon_deg).to_radians();
    let y = dlon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * dlon.cos();
    let deg = y.atan2(x).to_degrees();
    if deg.is_finite() {
        (deg + 360.0) % 360.0
    } else {
        0.0
    }
}

/// Signed shortest angular difference `to - from` in degrees (`-180.0..=180.0`).
pub fn signed_angle_delta_deg(from_deg: f64, to_deg: f64) -> f64 {
    if !from_deg.is_finite() || !to_deg.is_finite() {
        return 0.0;
    }
    let mut d = (to_deg - from_deg) % 360.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d < -180.0 {
        d += 360.0;
    }
    d
}

/// Result of orthogonally projecting a point onto a road segment `A -> B`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentProjection {
    pub distance_m: f64,
    pub along_fraction: f64,
    pub closest_point: GeoCoord,
}

/// Project `p` onto geographic line segment `a -> b` using a local equirectangular tangent plane.
pub fn project_point_to_segment_m(p: GeoCoord, a: GeoCoord, b: GeoCoord) -> SegmentProjection {
    if !p.lat_deg.is_finite()
        || !p.lon_deg.is_finite()
        || !a.lat_deg.is_finite()
        || !a.lon_deg.is_finite()
        || !b.lat_deg.is_finite()
        || !b.lon_deg.is_finite()
    {
        return SegmentProjection {
            distance_m: 0.0,
            along_fraction: 0.0,
            closest_point: GeoCoord {
                lat_deg: 0.0,
                lon_deg: 0.0,
            },
        };
    }
    let ref_lat_rad = ((a.lat_deg + b.lat_deg) * 0.5).to_radians();
    let m_per_deg_lat = 111_132.954;
    let m_per_deg_lon = (111_319.491 * ref_lat_rad.cos()).max(1.0);

    let ax = 0.0;
    let ay = 0.0;
    let bx = (b.lon_deg - a.lon_deg) * m_per_deg_lon;
    let by = (b.lat_deg - a.lat_deg) * m_per_deg_lat;
    let px = (p.lon_deg - a.lon_deg) * m_per_deg_lon;
    let py = (p.lat_deg - a.lat_deg) * m_per_deg_lat;

    let abx = bx - ax;
    let aby = by - ay;
    let ab_len_sq = abx * abx + aby * aby;
    let t = if ab_len_sq <= 1e-9 {
        0.0
    } else {
        ((px * abx + py * aby) / ab_len_sq).clamp(0.0, 1.0)
    };

    let cx = ax + t * abx;
    let cy = ay + t * aby;
    let dx = px - cx;
    let dy = py - cy;
    let distance_m = (dx * dx + dy * dy).sqrt();
    let closest_point = GeoCoord {
        lat_deg: a.lat_deg + (b.lat_deg - a.lat_deg) * t,
        lon_deg: a.lon_deg + (b.lon_deg - a.lon_deg) * t,
    };

    SegmentProjection {
        distance_m,
        along_fraction: t,
        closest_point,
    }
}
