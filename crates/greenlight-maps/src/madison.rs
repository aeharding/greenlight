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
    encode_pack, FeatureLayer, GeometryKind, MapError, MapPack, VectorFeature, VectorTile,
};
use crate::geo::{geo_to_tile, geo_to_tile_local_u16, GeoCoord, TileId};
use crate::guidance::{RoutePlan, RouteStep};
use crate::store::{TileStore, DEFAULT_MAX_CACHED_TILES};
use greenlight_hal::HudManeuver;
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

/// Build the built-in Madison, WI Isthmus multi-zoom (z14 & z15) offline [`MapPack`].
pub fn build_madison_isthmus_pack(pack_version: u64) -> MapPack {
    let mut tiles: BTreeMap<TileId, VectorTile> = BTreeMap::new();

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
                let tile_id = TileId { z: zoom, x: tx, y: ty };
                let mut features = Vec::new();

                for spec in MADISON_FEATURES {
                    // Check if any vertex or bbox overlaps this tile.
                    let mut overlaps_tile = false;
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
                    if tx >= f_min_tx && tx <= f_max_tx && ty >= f_min_ty && ty <= f_max_ty {
                        overlaps_tile = true;
                    }
                    if !overlaps_tile {
                        continue;
                    }

                    let mut local_verts = Vec::with_capacity(spec.coords.len());
                    for &(lat, lon) in spec.coords {
                        let c = GeoCoord {
                            lat_deg: lat,
                            lon_deg: lon,
                        };
                        local_verts.push(geo_to_tile_local_u16(c, tile_id));
                    }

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
                    let label = if mid_tile == tile_id {
                        spec.label
                    } else {
                        None
                    };

                    if let Ok(feat) = VectorFeature::new(
                        spec.layer,
                        spec.kind,
                        spec.min_zoom,
                        spec.width_hint_px,
                        local_verts,
                        label,
                    ) {
                        features.push(feat);
                    }
                }

                if !features.is_empty() {
                    tiles.insert(tile_id, VectorTile { id: tile_id, features });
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

    RoutePlan::new("madison-isthmus-demo", "Wisconsin State Capitol", polyline, steps)
        .expect("static Madison Isthmus route fixture is always valid")
}
