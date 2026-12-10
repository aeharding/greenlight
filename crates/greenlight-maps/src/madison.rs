//! Built-in Madison, WI Isthmus Offline Vector Map Fixture & Sample Route.
//!
//! Seeds `greenlight-maps` with real WGS84 Madison, WI geography around the Wisconsin State
//! Capitol Isthmus (`43.0747° N, 89.3841° W`):
//! - **Water:** Lake Mendota (north) & Lake Monona (south)
//! - **Parks:** Capitol Square, James Madison Park, Tenney Park, Law Park
//! - **Arterials:** East Washington Ave (`US-151`), John Nolen Dr causeway, University Ave,
//!   W Gorham St, E Johnson St, S Blair St, S Park St
//! - **Roads:** State St, Capitol Loop (Pinckney / Main / Carroll / Mifflin), Williamson St
//! - **Labels:** Named landmarks and arterial street labels
//!
//! Encodes cleanly into a compact multi-zoom (z14 + z15) CRC32-verified `.glmap` pack.

use crate::format::{
    FeatureLayer, GeometryKind, MapError, MapPack, VectorFeature, VectorTile, encode_pack,
};
use crate::geo::{GeoCoord, TILE_EXTENT, TileId, geo_to_fractional_tile, geo_to_tile};
use crate::guidance::{RoutePlan, RouteStep};
use crate::store::{DEFAULT_MAX_CACHED_TILES, TileStore};
use greenlight_compositor::HudManeuver;
use std::collections::BTreeMap;

/// Wisconsin State Capitol dome center coordinate (Madison, WI).
pub const MADISON_CAPITOL_COORD: GeoCoord = GeoCoord {
    lat_deg: 43.0747,
    lon_deg: -89.3841,
};

struct GeoFeatureSpec {
    layer: FeatureLayer,
    kind: GeometryKind,
    min_zoom: u8,
    width_hint_px: u8,
    coords: &'static [(f64, f64)],
    label: Option<&'static str>,
}

const MADISON_FEATURES: &[GeoFeatureSpec] = &[
    // ── Water: Lake Mendota (North) & Lake Monona (South) ────────────────────
    GeoFeatureSpec {
        layer: FeatureLayer::Water,
        kind: GeometryKind::Polygon,
        min_zoom: 10,
        width_hint_px: 1,
        coords: &[
            (43.0788, -89.4120),
            (43.0784, -89.3985),
            (43.0796, -89.3875),
            (43.0835, -89.3785),
            (43.0908, -89.3705),
            (43.0970, -89.3620),
            (43.1050, -89.3620),
            (43.1050, -89.4120),
        ],
        label: Some("Lake Mendota"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Water,
        kind: GeometryKind::Polygon,
        min_zoom: 10,
        width_hint_px: 1,
        coords: &[
            (43.0698, -89.3920),
            (43.0706, -89.3818),
            (43.0736, -89.3748),
            (43.0785, -89.3640),
            (43.0812, -89.3540),
            (43.0540, -89.3540),
            (43.0540, -89.3920),
        ],
        label: Some("Lake Monona"),
    },
    // ── Parks ────────────────────────────────────────────────────────────────
    GeoFeatureSpec {
        layer: FeatureLayer::Park,
        kind: GeometryKind::Polygon,
        min_zoom: 12,
        width_hint_px: 1,
        coords: &[
            (43.0758, -89.3841),
            (43.0747, -89.3826),
            (43.0736, -89.3841),
            (43.0747, -89.3856),
        ],
        label: Some("Capitol Square"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Park,
        kind: GeometryKind::Polygon,
        min_zoom: 13,
        width_hint_px: 1,
        coords: &[
            (43.0815, -89.3832),
            (43.0825, -89.3806),
            (43.0806, -89.3796),
            (43.0799, -89.3819),
        ],
        label: Some("James Madison Park"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Park,
        kind: GeometryKind::Polygon,
        min_zoom: 13,
        width_hint_px: 1,
        coords: &[
            (43.0925, -89.3712),
            (43.0938, -89.3665),
            (43.0905, -89.3652),
            (43.0894, -89.3698),
        ],
        label: Some("Tenney Park"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Park,
        kind: GeometryKind::Polygon,
        min_zoom: 13,
        width_hint_px: 1,
        coords: &[
            (43.0715, -89.3815),
            (43.0732, -89.3774),
            (43.0722, -89.3765),
            (43.0706, -89.3808),
        ],
        label: Some("Law Park"),
    },
    // ── Major Arterials ──────────────────────────────────────────────────────
    GeoFeatureSpec {
        layer: FeatureLayer::Arterial,
        kind: GeometryKind::Polyline,
        min_zoom: 11,
        width_hint_px: 5,
        coords: &[
            (43.0757, -89.3828),
            (43.0764, -89.3798),
            (43.0792, -89.3755),
            (43.0826, -89.3704),
            (43.0875, -89.3630),
            (43.0920, -89.3560),
        ],
        label: Some("E Washington Ave"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Arterial,
        kind: GeometryKind::Polyline,
        min_zoom: 11,
        width_hint_px: 5,
        coords: &[
            (43.0588, -89.3762),
            (43.0638, -89.3778),
            (43.0686, -89.3794),
            (43.0714, -89.3795),
            (43.0731, -89.3775),
        ],
        label: Some("John Nolen Dr"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Arterial,
        kind: GeometryKind::Polyline,
        min_zoom: 11,
        width_hint_px: 4,
        coords: &[
            (43.0748, -89.3872),
            (43.0740, -89.3945),
            (43.0735, -89.4015),
            (43.0736, -89.4105),
        ],
        label: Some("University Ave"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Arterial,
        kind: GeometryKind::Polyline,
        min_zoom: 12,
        width_hint_px: 4,
        coords: &[
            (43.0753, -89.3935),
            (43.0772, -89.3878),
            (43.0796, -89.3825),
            (43.0836, -89.3758),
            (43.0882, -89.3688),
        ],
        label: Some("E Gorham St"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Arterial,
        kind: GeometryKind::Polyline,
        min_zoom: 12,
        width_hint_px: 4,
        coords: &[
            (43.0742, -89.3935),
            (43.0762, -89.3872),
            (43.0785, -89.3818),
            (43.0825, -89.3748),
            (43.0870, -89.3676),
        ],
        label: Some("E Johnson St"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Arterial,
        kind: GeometryKind::Polyline,
        min_zoom: 12,
        width_hint_px: 4,
        coords: &[
            (43.0731, -89.3775),
            (43.0748, -89.3787),
            (43.0764, -89.3798),
            (43.0788, -89.3815),
        ],
        label: Some("S Blair St"),
    },
    // ── Local Isthmus Streets ────────────────────────────────────────────────
    GeoFeatureSpec {
        layer: FeatureLayer::Road,
        kind: GeometryKind::Polyline,
        min_zoom: 13,
        width_hint_px: 3,
        coords: &[
            (43.0747, -89.3858),
            (43.0748, -89.3905),
            (43.0749, -89.3955),
            (43.0749, -89.3992),
        ],
        label: Some("State St"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Road,
        kind: GeometryKind::Polyline,
        min_zoom: 13,
        width_hint_px: 3,
        coords: &[
            (43.0761, -89.3841),
            (43.0747, -89.3822),
            (43.0733, -89.3841),
            (43.0747, -89.3860),
            (43.0761, -89.3841),
        ],
        label: Some("N Pinckney St"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Road,
        kind: GeometryKind::Polyline,
        min_zoom: 13,
        width_hint_px: 3,
        coords: &[
            (43.0734, -89.3772),
            (43.0755, -89.3730),
            (43.0785, -89.3672),
            (43.0812, -89.3618),
        ],
        label: Some("Williamson St"),
    },
    // ── Point Landmark Labels ────────────────────────────────────────────────
    GeoFeatureSpec {
        layer: FeatureLayer::Label,
        kind: GeometryKind::Point,
        min_zoom: 12,
        width_hint_px: 1,
        coords: &[(43.0754, -89.4038)],
        label: Some("UW-Madison"),
    },
    GeoFeatureSpec {
        layer: FeatureLayer::Label,
        kind: GeometryKind::Point,
        min_zoom: 13,
        width_hint_px: 1,
        coords: &[(43.0717, -89.3802)],
        label: Some("Monona Terrace"),
    },
];

/// Project a WGS84 coordinate into unclamped tile-local floating-point space (`[0.0, TILE_EXTENT]`
/// is inside `tile`, values `< 0.0` or `> TILE_EXTENT` lie outside and must be clipped geometrically).
fn geo_to_tile_local_f64(coord: GeoCoord, tile: TileId) -> (f64, f64) {
    let (fx, fy) = geo_to_fractional_tile(coord, tile.z);
    (
        (fx - f64::from(tile.x)) * f64::from(TILE_EXTENT),
        (fy - f64::from(tile.y)) * f64::from(TILE_EXTENT),
    )
}

#[inline]
fn quantize_tile_local(p: (f64, f64)) -> (u16, u16) {
    let ext = f64::from(TILE_EXTENT);
    (
        p.0.round().clamp(0.0, ext) as u16,
        p.1.round().clamp(0.0, ext) as u16,
    )
}

/// Sutherland-Hodgman clip of an arbitrary polygon against `[0, TILE_EXTENT] × [0, TILE_EXTENT]`.
/// Eliminates folded tile-corner wedges / triangulation starbursts when large lakes or parks span
/// multiple slippy tiles (`#24` real-glass z=16 fix).
fn clip_polygon_to_tile(pts: &[(f64, f64)]) -> Option<Vec<(u16, u16)>> {
    if pts.len() < 3 {
        return None;
    }
    let ext = f64::from(TILE_EXTENT);
    let mut ring: Vec<(f64, f64)> = pts.to_vec();

    // Clip against the 4 half-planes: x >= 0, x <= ext, y >= 0, y <= ext.
    for edge in 0..4u8 {
        if ring.is_empty() {
            return None;
        }
        let mut out = Vec::with_capacity(ring.len() + 2);
        let inside = |p: (f64, f64)| -> bool {
            match edge {
                0 => p.0 >= 0.0,
                1 => p.0 <= ext,
                2 => p.1 >= 0.0,
                _ => p.1 <= ext,
            }
        };
        let intersect = |a: (f64, f64), b: (f64, f64)| -> (f64, f64) {
            match edge {
                0 => {
                    let denom = b.0 - a.0;
                    let t = if denom.abs() > 1e-12 {
                        (0.0 - a.0) / denom
                    } else {
                        0.0
                    };
                    (0.0, a.1 + t * (b.1 - a.1))
                }
                1 => {
                    let denom = b.0 - a.0;
                    let t = if denom.abs() > 1e-12 {
                        (ext - a.0) / denom
                    } else {
                        0.0
                    };
                    (ext, a.1 + t * (b.1 - a.1))
                }
                2 => {
                    let denom = b.1 - a.1;
                    let t = if denom.abs() > 1e-12 {
                        (0.0 - a.1) / denom
                    } else {
                        0.0
                    };
                    (a.0 + t * (b.0 - a.0), 0.0)
                }
                _ => {
                    let denom = b.1 - a.1;
                    let t = if denom.abs() > 1e-12 {
                        (ext - a.1) / denom
                    } else {
                        0.0
                    };
                    (a.0 + t * (b.0 - a.0), ext)
                }
            }
        };

        let mut prev = *ring.last().unwrap();
        let mut prev_in = inside(prev);
        for &curr in &ring {
            let curr_in = inside(curr);
            if curr_in {
                if !prev_in {
                    out.push(intersect(prev, curr));
                }
                out.push(curr);
            } else if prev_in {
                out.push(intersect(prev, curr));
            }
            prev = curr;
            prev_in = curr_in;
        }
        ring = out;
    }

    if ring.len() < 3 {
        return None;
    }
    let mut quantized: Vec<(u16, u16)> = Vec::with_capacity(ring.len());
    for p in ring {
        let q = quantize_tile_local(p);
        if quantized.last().copied() != Some(q) {
            quantized.push(q);
        }
    }
    while quantized.len() >= 2 && quantized.first() == quantized.last() {
        quantized.pop();
    }
    if quantized.len() < 3 {
        return None;
    }
    // Reject zero-area degenerate slivers clipped right onto a tile boundary
    let mut area2: i64 = 0;
    for i in 0..quantized.len() {
        let a = quantized[i];
        let b = quantized[(i + 1) % quantized.len()];
        area2 += i64::from(a.0) * i64::from(b.1) - i64::from(b.0) * i64::from(a.1);
    }
    if area2.abs() < 4 {
        return None;
    }
    Some(quantized)
}

/// Liang-Barsky clip of a single line segment against `[0, TILE_EXTENT] × [0, TILE_EXTENT]`.
fn clip_segment_to_tile(a: (f64, f64), b: (f64, f64)) -> Option<((u16, u16), (u16, u16))> {
    let ext = f64::from(TILE_EXTENT);
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;

    for (p, q) in [(-dx, a.0), (dx, ext - a.0), (-dy, a.1), (dy, ext - a.1)] {
        if p.abs() <= 1e-12 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return None;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return None;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    if t0 > t1 {
        return None;
    }
    let qa = quantize_tile_local((a.0 + t0 * dx, a.1 + t0 * dy));
    let qb = quantize_tile_local((a.0 + t1 * dx, a.1 + t1 * dy));
    if qa == qb {
        return None;
    }
    Some((qa, qb))
}

/// Clip a multi-segment polyline against `[0, TILE_EXTENT] × [0, TILE_EXTENT]`, returning one or
/// more contiguous in-tile runs with exact tile-edge entry/exit intersections (zero bent spikes!).
fn clip_polyline_to_tile(pts: &[(f64, f64)]) -> Vec<Vec<(u16, u16)>> {
    let mut runs: Vec<Vec<(u16, u16)>> = Vec::new();
    let mut cur: Vec<(u16, u16)> = Vec::new();
    for pair in pts.windows(2) {
        if let Some((qa, qb)) = clip_segment_to_tile(pair[0], pair[1]) {
            if cur.last().copied() == Some(qa) {
                cur.push(qb);
            } else {
                if cur.len() >= 2 {
                    runs.push(std::mem::take(&mut cur));
                } else {
                    cur.clear();
                }
                cur.push(qa);
                cur.push(qb);
            }
        } else if cur.len() >= 2 {
            runs.push(std::mem::take(&mut cur));
        } else {
            cur.clear();
        }
    }
    if cur.len() >= 2 {
        runs.push(cur);
    }
    runs
}

/// Build the built-in Madison, WI Isthmus multi-zoom (z14 & z15) offline [`MapPack`].
pub fn build_madison_isthmus_pack(pack_version: u64) -> MapPack {
    let mut tiles: BTreeMap<TileId, VectorTile> = BTreeMap::new();
    let ext = f64::from(TILE_EXTENT);

    for zoom in [14u8, 15u8] {
        // Compute tile bounding grid covering the entire Madison Isthmus fixture.
        let sw = GeoCoord {
            lat_deg: 43.0560,
            lon_deg: -89.4120,
        };
        let ne = GeoCoord {
            lat_deg: 43.1020,
            lon_deg: -89.3540,
        };
        let t_sw = geo_to_tile(sw, zoom);
        let t_ne = geo_to_tile(ne, zoom);

        let min_x = t_sw.x.min(t_ne.x);
        let max_x = t_sw.x.max(t_ne.x);
        let min_y = t_sw.y.min(t_ne.y);
        let max_y = t_sw.y.max(t_ne.y);

        for ty in min_y..=max_y {
            for tx in min_x..=max_x {
                let tile_id = TileId {
                    z: zoom,
                    x: tx,
                    y: ty,
                };
                let mut features = Vec::new();

                for spec in MADISON_FEATURES {
                    // Check if any vertex or bbox overlaps this tile.
                    let mut f_min_tx = u32::MAX;
                    let mut f_max_tx = 0u32;
                    let mut f_min_ty = u32::MAX;
                    let mut f_max_ty = 0u32;

                    for &(lat, lon) in spec.coords {
                        let c = GeoCoord {
                            lat_deg: lat,
                            lon_deg: lon,
                        };
                        let ct = geo_to_tile(c, zoom);
                        f_min_tx = f_min_tx.min(ct.x);
                        f_max_tx = f_max_tx.max(ct.x);
                        f_min_ty = f_min_ty.min(ct.y);
                        f_max_ty = f_max_ty.max(ct.y);
                    }
                    if !(tx >= f_min_tx && tx <= f_max_tx && ty >= f_min_ty && ty <= f_max_ty) {
                        continue;
                    }

                    let raw_local: Vec<(f64, f64)> = spec
                        .coords
                        .iter()
                        .map(|&(lat, lon)| {
                            geo_to_tile_local_f64(
                                GeoCoord {
                                    lat_deg: lat,
                                    lon_deg: lon,
                                },
                                tile_id,
                            )
                        })
                        .collect();

                    // Attach label only on the tile owning the middle vertex so multi-tile
                    // features don't duplicate labels unnecessarily.
                    let mid = spec.coords[spec.coords.len() / 2];
                    let mid_tile = geo_to_tile(
                        GeoCoord {
                            lat_deg: mid.0,
                            lon_deg: mid.1,
                        },
                        zoom,
                    );
                    let mut label = if mid_tile == tile_id {
                        spec.label
                    } else {
                        None
                    };

                    match spec.kind {
                        GeometryKind::Polygon => {
                            if let Some(clipped) = clip_polygon_to_tile(&raw_local)
                                && let Ok(feat) = VectorFeature::new(
                                    spec.layer,
                                    spec.kind,
                                    spec.min_zoom,
                                    spec.width_hint_px,
                                    clipped,
                                    label,
                                )
                            {
                                features.push(feat);
                            }
                        }
                        GeometryKind::Polyline => {
                            for run in clip_polyline_to_tile(&raw_local) {
                                if let Ok(feat) = VectorFeature::new(
                                    spec.layer,
                                    spec.kind,
                                    spec.min_zoom,
                                    spec.width_hint_px,
                                    run,
                                    label.take(),
                                ) {
                                    features.push(feat);
                                }
                            }
                        }
                        GeometryKind::Point => {
                            let pts: Vec<(u16, u16)> = raw_local
                                .iter()
                                .copied()
                                .filter(|&(x, y)| {
                                    (0.0..=ext).contains(&x) && (0.0..=ext).contains(&y)
                                })
                                .map(quantize_tile_local)
                                .collect();
                            if !pts.is_empty()
                                && let Ok(feat) = VectorFeature::new(
                                    spec.layer,
                                    spec.kind,
                                    spec.min_zoom,
                                    spec.width_hint_px,
                                    pts,
                                    label,
                                )
                            {
                                features.push(feat);
                            }
                        }
                    }
                }

                if !features.is_empty() {
                    tiles.insert(
                        tile_id,
                        VectorTile {
                            id: tile_id,
                            features,
                        },
                    );
                }
            }
        }
    }

    MapPack {
        region_name: "Madison WI Isthmus".into(),
        pack_version,
        created_epoch_s: 1_765_000_000,
        tiles,
    }
}

/// Encode the built-in Madison, WI Isthmus pack and load it into a verified [`TileStore`].
pub fn build_madison_isthmus_store(pack_version: u64) -> Result<TileStore, MapError> {
    let pack = build_madison_isthmus_pack(pack_version);
    let bytes = encode_pack(&pack)?;
    TileStore::from_pack_bytes(bytes, DEFAULT_MAX_CACHED_TILES)
}

/// Realistic multi-maneuver Madison Isthmus route:
/// John Nolen Dr -> S Blair St -> E Washington Ave -> N Pinckney St -> Wisconsin State Capitol.
pub fn madison_isthmus_sample_route() -> RoutePlan {
    let coords = [
        (43.0610, -89.3769), // 0: John Nolen Dr south causeway
        (43.0650, -89.3782), // 1: John Nolen Dr mid-Monona
        (43.0695, -89.3794), // 2: John Nolen Dr approach to Law Park
        (43.0731, -89.3775), // 3: Turn Left onto S Blair St (~1,350 m)
        (43.0748, -89.3787), // 4: S Blair St mid-block
        (43.0764, -89.3798), // 5: Turn Left onto E Washington Ave (~415 m)
        (43.0757, -89.3828), // 6: Turn Right onto N Pinckney St (~255 m)
        (43.0761, -89.3841), // 7: Arrive at Wisconsin State Capitol (~115 m)
    ];

    let polyline: Vec<GeoCoord> = coords
        .iter()
        .map(|&(lat, lon)| GeoCoord {
            lat_deg: lat,
            lon_deg: lon,
        })
        .collect();

    let steps = vec![
        RouteStep {
            maneuver: HudManeuver::Left,
            road_name: "S Blair St".into(),
            target_coord: polyline[3],
            polyline_end_idx: 3,
            speed_limit_kph: Some(70),
        },
        RouteStep {
            maneuver: HudManeuver::Left,
            road_name: "E Washington Ave".into(),
            target_coord: polyline[5],
            polyline_end_idx: 5,
            speed_limit_kph: Some(40),
        },
        RouteStep {
            maneuver: HudManeuver::Right,
            road_name: "N Pinckney St".into(),
            target_coord: polyline[6],
            polyline_end_idx: 6,
            speed_limit_kph: Some(40),
        },
        RouteStep {
            maneuver: HudManeuver::Arrive,
            road_name: "Wisconsin State Capitol".into(),
            target_coord: polyline[7],
            polyline_end_idx: 7,
            speed_limit_kph: Some(30),
        },
    ];

    RoutePlan::new(
        "madison-isthmus-demo",
        "Wisconsin State Capitol",
        polyline,
        steps,
    )
    .expect("static Madison Isthmus route fixture is always valid")
}
