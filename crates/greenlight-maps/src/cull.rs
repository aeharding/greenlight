//! Zero-Alloc-Per-Frame 60 FPS Viewport Culler & 800×480 Screen-Space Projector.
//!
//! Designed for Mazda Gen-1's 800×480 LVDS display & Vivante GC2000 GLES2 / CPU rasterizers:
//! - Pre-allocated reusable [`ViewportFrame`] buffers guarantee **zero heap allocations per frame**
//!   once tiles are warm in [`TileStore`]'s bounded LRU cache.
//! - Supports arbitrary heading-up rotation (`0..360°`), lower-third automotive cursor anchoring,
//!   tile-level and feature-level screen AABB culling, multi-zoom fallback scaling, active guidance
//!   route projection, and fixed-buffer label de-overlapping (`CulledLabel` uses inline `[u8; 64]`).
//! - Back-to-front layer ordering (`Water -> Park -> Road -> Arterial -> RouteOverlay -> Label`)
//!   uses in-place allocation-free `sort_unstable_by_key`.

use crate::format::{FeatureLayer, GeometryKind, MAX_LABEL_BYTES, MapError, VectorTile};
use crate::geo::{GeoCoord, MAX_TILE_ZOOM, TILE_EXTENT, TileId, geo_to_fractional_tile};
use crate::store::TileStore;
use serde::{Deserialize, Serialize};

/// Mazda Gen-1 native LVDS display dimensions.
pub const DEFAULT_VIEWPORT_WIDTH_PX: u16 = 800;
pub const DEFAULT_VIEWPORT_HEIGHT_PX: u16 = 480;
/// Standard Web Mercator CSS/screen pixels per tile at exact zoom.
pub const PIXELS_PER_TILE: f64 = 256.0;
/// Maximum tiles inspected in a single frame (bounds worst-case frame time at 60 fps).
pub const MAX_VISIBLE_TILES_PER_FRAME: usize = 25;
/// Hard ceiling on projected screen vertices emitted in a single frame.
pub const MAX_FRAME_VERTICES: usize = 8_192;
/// Hard ceiling on render primitives emitted in a single frame.
pub const MAX_FRAME_PRIMITIVES: usize = 1_024;
/// Hard ceiling on non-overlapping street/landmark labels emitted in a single frame.
pub const MAX_FRAME_LABELS: usize = 64;
/// Minimum screen-space pixel spacing between accepted label anchors on 800×480.
const LABEL_MIN_SPACING_PX: f32 = 48.0;

/// Automotive map camera for 800×480 rendering.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ViewportCamera {
    pub center: GeoCoord,
    pub zoom: u8,
    /// Vehicle heading in degrees clockwise from North (`0.0` = North-up, `90.0` = East-up).
    pub heading_deg: f32,
    pub width_px: u16,
    pub height_px: u16,
    /// Vertical anchor fraction of `center` (`0.68` places vehicle cursor in lower third).
    pub vehicle_anchor_y_frac: f32,
    pub night_mode: bool,
}

impl ViewportCamera {
    /// Standard 800×480 automotive heading-up driving camera centered on `center`.
    pub fn automotive_800x480(center: GeoCoord, zoom: u8, heading_deg: f32) -> Self {
        Self {
            center,
            zoom: zoom.clamp(1, MAX_TILE_ZOOM),
            heading_deg: sanitize_heading(heading_deg),
            width_px: DEFAULT_VIEWPORT_WIDTH_PX,
            height_px: DEFAULT_VIEWPORT_HEIGHT_PX,
            vehicle_anchor_y_frac: 0.68,
            night_mode: true,
        }
    }

    /// Return a sanitized camera with guaranteed finite, bounded dimensions, center, and heading.
    pub fn sanitized(self) -> Self {
        let anchor = if self.vehicle_anchor_y_frac.is_finite() {
            self.vehicle_anchor_y_frac.clamp(0.2, 0.85)
        } else {
            0.5
        };
        let center = GeoCoord::new(self.center.lat_deg, self.center.lon_deg).unwrap_or(GeoCoord {
            lat_deg: 0.0,
            lon_deg: 0.0,
        });
        Self {
            center,
            zoom: self.zoom.clamp(1, MAX_TILE_ZOOM),
            heading_deg: sanitize_heading(self.heading_deg),
            width_px: self.width_px.clamp(64, 4096),
            height_px: self.height_px.clamp(64, 4096),
            vehicle_anchor_y_frac: anchor,
            night_mode: self.night_mode,
        }
    }
}

fn sanitize_heading(deg: f32) -> f32 {
    if !deg.is_finite() {
        return 0.0;
    }
    deg.rem_euclid(360.0)
}

/// Screen-space 2D vertex (in pixels, origin top-left `(0, 0)` -> `(width_px, height_px)`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ScreenVertex {
    pub x: f32,
    pub y: f32,
}

/// Flat indexed render primitive referencing a contiguous slice inside [`ViewportFrame::vertices`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CulledPrimitive {
    pub layer: FeatureLayer,
    pub kind: GeometryKind,
    pub width_px: f32,
    pub vertex_start: u32,
    pub vertex_len: u16,
    pub label_index: Option<u16>,
}

/// Allocation-free inline label record for 800×480 street & landmark text rendering.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CulledLabel {
    pub x: f32,
    pub y: f32,
    text_buf: [u8; MAX_LABEL_BYTES],
    text_len: u8,
    pub layer: FeatureLayer,
}

impl CulledLabel {
    pub fn as_str(&self) -> &str {
        let len = usize::from(self.text_len).min(MAX_LABEL_BYTES);
        std::str::from_utf8(&self.text_buf[..len]).unwrap_or("")
    }

    fn from_str(x: f32, y: f32, layer: FeatureLayer, s: &str) -> Self {
        let mut text_buf = [0u8; MAX_LABEL_BYTES];
        let mut copy_len = 0usize;
        for ch in s.chars() {
            let n = ch.len_utf8();
            if copy_len + n > MAX_LABEL_BYTES {
                break;
            }
            ch.encode_utf8(&mut text_buf[copy_len..copy_len + n]);
            copy_len += n;
        }
        Self {
            x,
            y,
            text_buf,
            text_len: copy_len as u8,
            layer,
        }
    }
}

/// Per-frame culling & batching telemetry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CullStats {
    pub tile_zoom_used: u8,
    pub tiles_checked: usize,
    pub tiles_hit: usize,
    pub features_tested: usize,
    pub features_culled_zoom: usize,
    pub features_culled_bbox: usize,
    pub features_emitted: usize,
    pub vertices_emitted: usize,
    pub labels_emitted: usize,
    pub capped: bool,
}

/// Pre-allocated reusable frame batch buffer enabling zero-alloc 60 fps culling.
#[derive(Debug, Clone)]
pub struct ViewportFrame {
    pub vertices: Vec<ScreenVertex>,
    pub primitives: Vec<CulledPrimitive>,
    pub labels: Vec<CulledLabel>,
    tile_scratch: Vec<TileId>,
    pub stats: CullStats,
}

impl Default for ViewportFrame {
    fn default() -> Self {
        Self::with_default_capacities()
    }
}

impl ViewportFrame {
    /// Pre-allocate all frame scratch buffers once at startup so hot 60 fps ticks perform zero
    /// heap allocations.
    pub fn with_default_capacities() -> Self {
        Self {
            vertices: Vec::with_capacity(MAX_FRAME_VERTICES),
            primitives: Vec::with_capacity(MAX_FRAME_PRIMITIVES),
            labels: Vec::with_capacity(MAX_FRAME_LABELS),
            tile_scratch: Vec::with_capacity(MAX_VISIBLE_TILES_PER_FRAME),
            stats: CullStats::default(),
        }
    }

    pub fn clear(&mut self) {
        self.vertices.clear();
        self.primitives.clear();
        self.labels.clear();
        self.tile_scratch.clear();
        self.stats = CullStats::default();
    }

    /// Read the projected vertices belonging to `prim`.
    pub fn primitive_vertices(&self, prim: &CulledPrimitive) -> &[ScreenVertex] {
        let start = prim.vertex_start as usize;
        let end = start.saturating_add(usize::from(prim.vertex_len));
        self.vertices.get(start..end).unwrap_or(&[])
    }

    /// Report allocated capacities (used to prove zero reallocations across frames).
    pub fn capacities(&self) -> (usize, usize, usize, usize) {
        (
            self.vertices.capacity(),
            self.primitives.capacity(),
            self.labels.capacity(),
            self.tile_scratch.capacity(),
        )
    }
}

struct Projector {
    center_fx: f64,
    center_fy: f64,
    cos_t: f64,
    sin_t: f64,
    anchor_x: f64,
    anchor_y: f64,
    width: f32,
    height: f32,
    zoom: u8,
}

impl Projector {
    fn new(cam: ViewportCamera) -> Self {
        let (center_fx, center_fy) = geo_to_fractional_tile(cam.center, cam.zoom);
        let theta = -(f64::from(cam.heading_deg)).to_radians();
        Self {
            center_fx,
            center_fy,
            cos_t: theta.cos(),
            sin_t: theta.sin(),
            anchor_x: f64::from(cam.width_px) * 0.5,
            anchor_y: f64::from(cam.height_px) * f64::from(cam.vehicle_anchor_y_frac),
            width: f32::from(cam.width_px),
            height: f32::from(cam.height_px),
            zoom: cam.zoom,
        }
    }

    #[inline]
    fn project_fractional(&self, fx: f64, fy: f64) -> ScreenVertex {
        let wx = (fx - self.center_fx) * PIXELS_PER_TILE;
        let wy = (fy - self.center_fy) * PIXELS_PER_TILE;
        let rx = wx * self.cos_t - wy * self.sin_t;
        let ry = wx * self.sin_t + wy * self.cos_t;
        let x = (self.anchor_x + rx) as f32;
        let y = (self.anchor_y + ry) as f32;
        ScreenVertex {
            x: if x.is_finite() { x } else { 0.0 },
            y: if y.is_finite() { y } else { 0.0 },
        }
    }

    #[inline]
    fn project_tile_local(&self, tile: TileId, scale: f64, lx: u16, ly: u16) -> ScreenVertex {
        let inv_ext = 1.0 / f64::from(TILE_EXTENT);
        let fx = (f64::from(tile.x) + f64::from(lx) * inv_ext) * scale;
        let fy = (f64::from(tile.y) + f64::from(ly) * inv_ext) * scale;
        self.project_fractional(fx, fy)
    }

    #[inline]
    fn project_geo(&self, coord: GeoCoord) -> ScreenVertex {
        let (fx, fy) = geo_to_fractional_tile(coord, self.zoom);
        self.project_fractional(fx, fy)
    }
}

/// Enumerate visible tiles at `tile_zoom` expanding outward from the camera's center tile
/// `(center_tx, center_ty)` in zero-allocation Chebyshev rings `r = 0, 1, 2, ...` clipped to
/// `[min_x..=max_x] × [min_y..=max_y]` until [`MAX_VISIBLE_TILES_PER_FRAME`] is reached.
///
/// Always prioritizes the vehicle's own center tile first so zoomed-out fallback or wide
/// viewports never starve the region around the vehicle cursor.
pub fn enumerate_visible_tiles(
    camera: &ViewportCamera,
    tile_zoom: u8,
    out_tiles: &mut Vec<TileId>,
) {
    out_tiles.clear();
    if GeoCoord::new(camera.center.lat_deg, camera.center.lon_deg).is_none() {
        return;
    }
    let cam = camera.sanitized();
    let tz = tile_zoom.min(MAX_TILE_ZOOM);
    let (cx, cy) = geo_to_fractional_tile(cam.center, tz);
    let scale = 2.0_f64.powi(i32::from(cam.zoom) - i32::from(tz));
    let px_per_tile_at_tz = (PIXELS_PER_TILE * scale).max(1.0);

    let w = f64::from(cam.width_px);
    let h = f64::from(cam.height_px);
    let ax = w * 0.5;
    let ay = h * f64::from(cam.vehicle_anchor_y_frac);
    let max_dx = ax.max(w - ax);
    let max_dy = ay.max(h - ay);
    // Avoid `f64::hypot` (links `hypot@GLIBC_2.35` on ARMv7); viewport dimensions are bounded.
    let radius_tiles = (max_dx * max_dx + max_dy * max_dy).sqrt() / px_per_tile_at_tz + 0.05;

    let dim = TileId::grid_dim(tz);
    let max_idx_u32 = dim - 1;
    let max_idx = f64::from(max_idx_u32);
    let min_x = (cx - radius_tiles).floor().clamp(0.0, max_idx) as u32;
    let max_x = (cx + radius_tiles).floor().clamp(0.0, max_idx) as u32;
    let min_y = (cy - radius_tiles).floor().clamp(0.0, max_idx) as u32;
    let max_y = (cy + radius_tiles).floor().clamp(0.0, max_idx) as u32;

    let center_tx = (cx.floor().clamp(0.0, max_idx) as u32).clamp(min_x, max_x);
    let center_ty = (cy.floor().clamp(0.0, max_idx) as u32).clamp(min_y, max_y);

    let max_ring = center_tx
        .abs_diff(min_x)
        .max(max_x.abs_diff(center_tx))
        .max(center_ty.abs_diff(min_y))
        .max(max_y.abs_diff(center_ty));

    let mut push_if_room = |tx: u32, ty: u32| -> bool {
        if out_tiles.len() >= MAX_VISIBLE_TILES_PER_FRAME {
            return false;
        }
        out_tiles.push(TileId {
            z: tz,
            x: tx,
            y: ty,
        });
        out_tiles.len() < MAX_VISIBLE_TILES_PER_FRAME
    };

    // Ring 0: vehicle's own center tile is ALWAYS emitted first.
    if !push_if_room(center_tx, center_ty) {
        return;
    }

    for r in 1..=max_ring {
        let left = center_tx.saturating_sub(r);
        let right = center_tx.saturating_add(r).min(max_idx_u32);
        let top = center_ty.saturating_sub(r);
        let bottom = center_ty.saturating_add(r).min(max_idx_u32);

        let x_lo = left.max(min_x);
        let x_hi = right.min(max_x);
        let y_lo = top.max(min_y);
        let y_hi = bottom.min(max_y);

        // Top horizontal edge of ring `r` (when top == center_ty - r and inside [min_y..=max_y])
        if center_ty >= r && top >= min_y && top <= max_y {
            for tx in x_lo..=x_hi {
                if !push_if_room(tx, top) {
                    return;
                }
            }
        }
        // Bottom horizontal edge of ring `r`
        if center_ty.checked_add(r).is_some_and(|b| b == bottom)
            && bottom >= min_y
            && bottom <= max_y
        {
            for tx in x_lo..=x_hi {
                if !push_if_room(tx, bottom) {
                    return;
                }
            }
        }
        // Left & right vertical edges excluding corners already emitted above
        let inner_y_lo = y_lo.max(top.saturating_add(1));
        let inner_y_hi = y_hi.min(bottom.saturating_sub(1));
        if inner_y_lo <= inner_y_hi {
            if center_tx >= r && left >= min_x && left <= max_x {
                for ty in inner_y_lo..=inner_y_hi {
                    if !push_if_room(left, ty) {
                        return;
                    }
                }
            }
            if center_tx.checked_add(r).is_some_and(|rt| rt == right)
                && right >= min_x
                && right <= max_x
            {
                for ty in inner_y_lo..=inner_y_hi {
                    if !push_if_room(right, ty) {
                        return;
                    }
                }
            }
        }
    }
}

/// Cull visible map features and optional active guidance route into `out` for 800×480 rendering.
///
/// Guarantees **zero heap allocations per frame** once visible tiles are resident in `store`'s
/// bounded LRU cache and `out` was constructed with [`ViewportFrame::with_default_capacities`].
pub fn cull_into_viewport(
    store: &mut TileStore,
    camera: &ViewportCamera,
    active_route: Option<&[GeoCoord]>,
    out: &mut ViewportFrame,
) -> Result<(), MapError> {
    out.clear();
    if GeoCoord::new(camera.center.lat_deg, camera.center.lon_deg).is_none() {
        return Err(MapError::InvalidRoute(
            "camera center coordinate is non-finite or out of range",
        ));
    }
    let cam = camera.sanitized();
    let proj = Projector::new(cam);

    if let Some(tile_zoom) = store.best_available_zoom(cam.zoom) {
        out.stats.tile_zoom_used = tile_zoom;
        enumerate_visible_tiles(&cam, tile_zoom, &mut out.tile_scratch);
        let scale = 2.0_f64.powi(i32::from(cam.zoom) - i32::from(tile_zoom));
        let tile_count = out.tile_scratch.len();
        out.stats.tiles_checked = tile_count;

        for idx in 0..tile_count {
            let tile_id = out.tile_scratch[idx];
            if let Some(tile) = store.get_or_load_tile(tile_id)? {
                out.stats.tiles_hit += 1;
                project_tile_into_frame(tile, scale, &cam, &proj, out);
            }
        }
    }

    if let Some(route_pts) = active_route {
        project_route_overlay(route_pts, &proj, out);
    }

    // Back-to-front painter's order (zero-allocation unstable sort).
    out.primitives.sort_unstable_by_key(|p| p.layer as u8);
    out.stats.vertices_emitted = out.vertices.len();
    out.stats.features_emitted = out.primitives.len();
    out.stats.labels_emitted = out.labels.len();
    Ok(())
}

fn project_tile_into_frame(
    tile: &VectorTile,
    scale: f64,
    cam: &ViewportCamera,
    proj: &Projector,
    out: &mut ViewportFrame,
) {
    for feat in &tile.features {
        out.stats.features_tested += 1;
        if cam.zoom < feat.min_zoom {
            out.stats.features_culled_zoom += 1;
            continue;
        }

        // Fast 4-corner rotated AABB visibility test against 800x480 viewport + stroke margin.
        let c0 = proj.project_tile_local(tile.id, scale, feat.bbox_min.0, feat.bbox_min.1);
        let c1 = proj.project_tile_local(tile.id, scale, feat.bbox_max.0, feat.bbox_min.1);
        let c2 = proj.project_tile_local(tile.id, scale, feat.bbox_max.0, feat.bbox_max.1);
        let c3 = proj.project_tile_local(tile.id, scale, feat.bbox_min.0, feat.bbox_max.1);

        let min_x = c0.x.min(c1.x).min(c2.x).min(c3.x);
        let max_x = c0.x.max(c1.x).max(c2.x).max(c3.x);
        let min_y = c0.y.min(c1.y).min(c2.y).min(c3.y);
        let max_y = c0.y.max(c1.y).max(c2.y).max(c3.y);
        let margin = f32::from(feat.width_hint_px).max(4.0) + 10.0;

        if max_x < -margin
            || min_x > proj.width + margin
            || max_y < -margin
            || min_y > proj.height + margin
        {
            out.stats.features_culled_bbox += 1;
            continue;
        }

        let vlen = feat.vertices.len();
        if vlen == 0 {
            continue;
        }
        if out.primitives.len() >= MAX_FRAME_PRIMITIVES
            || out.vertices.len() + vlen > MAX_FRAME_VERTICES
        {
            out.stats.capped = true;
            return;
        }

        let vstart = out.vertices.len() as u32;
        for &(lx, ly) in &feat.vertices {
            out.vertices
                .push(proj.project_tile_local(tile.id, scale, lx, ly));
        }

        let label_index = feat.label.as_deref().and_then(|text| {
            let anchor = out.vertices[vstart as usize + vlen / 2];
            try_push_label(anchor.x, anchor.y, feat.layer, text, proj, &mut out.labels)
        });

        // If a pure Label feature's label was culled off-screen or overlapped, skip empty draw call.
        if feat.layer == FeatureLayer::Label && label_index.is_none() {
            out.vertices.truncate(vstart as usize);
            continue;
        }

        out.primitives.push(CulledPrimitive {
            layer: feat.layer,
            kind: feat.kind,
            width_px: f32::from(feat.width_hint_px.max(1)),
            vertex_start: vstart,
            vertex_len: vlen as u16,
            label_index,
        });
    }
}

fn project_route_overlay(route_pts: &[GeoCoord], proj: &Projector, out: &mut ViewportFrame) {
    if route_pts.len() < 2 {
        return;
    }
    if out.primitives.len() >= MAX_FRAME_PRIMITIVES {
        out.stats.capped = true;
        return;
    }

    let remaining_verts = MAX_FRAME_VERTICES.saturating_sub(out.vertices.len());
    if remaining_verts < 2 {
        out.stats.capped = true;
        return;
    }

    let vstart = out.vertices.len() as u32;
    let take_n = route_pts
        .len()
        .min(remaining_verts)
        .min(usize::from(u16::MAX));
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut emitted = 0usize;
    for &pt in &route_pts[..take_n] {
        if GeoCoord::new(pt.lat_deg, pt.lon_deg).is_none() {
            continue;
        }
        let sv = proj.project_geo(pt);
        min_x = min_x.min(sv.x);
        max_x = max_x.max(sv.x);
        min_y = min_y.min(sv.y);
        max_y = max_y.max(sv.y);
        out.vertices.push(sv);
        emitted += 1;
    }

    let route_intersects = emitted >= 2
        && max_x >= -24.0
        && min_x <= proj.width + 24.0
        && max_y >= -24.0
        && min_y <= proj.height + 24.0;
    if route_intersects {
        out.primitives.push(CulledPrimitive {
            layer: FeatureLayer::RouteOverlay,
            kind: GeometryKind::Polyline,
            width_px: 6.0,
            vertex_start: vstart,
            vertex_len: emitted as u16,
            label_index: None,
        });
    } else {
        out.vertices.truncate(vstart as usize);
    }
}

fn try_push_label(
    x: f32,
    y: f32,
    layer: FeatureLayer,
    text: &str,
    proj: &Projector,
    labels: &mut Vec<CulledLabel>,
) -> Option<u16> {
    if labels.len() >= MAX_FRAME_LABELS {
        return None;
    }
    // Keep label anchors cleanly inside safe 800x480 bezel margin.
    if x < 24.0 || x > proj.width - 24.0 || y < 20.0 || y > proj.height - 20.0 {
        return None;
    }
    let min_sq = LABEL_MIN_SPACING_PX * LABEL_MIN_SPACING_PX;
    for existing in labels.iter() {
        let dx = existing.x - x;
        let dy = existing.y - y;
        if dx * dx + dy * dy < min_sq {
            return None;
        }
    }
    let idx = labels.len() as u16;
    labels.push(CulledLabel::from_str(x, y, layer, text));
    Some(idx)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::format::VectorFeature;
    use crate::geo::{GeoCoord, geo_to_tile};

    #[test]
    fn project_tile_skips_degenerate_zero_vertex_feature() {
        let center = GeoCoord::new(43.0747, -89.3841).unwrap();
        let tid = geo_to_tile(center, 14);
        let tile = VectorTile {
            id: tid,
            features: vec![
                VectorFeature {
                    layer: FeatureLayer::Label,
                    kind: GeometryKind::Point,
                    min_zoom: 10,
                    width_hint_px: 2,
                    bbox_min: (1000, 1000),
                    bbox_max: (2000, 2000),
                    vertices: Vec::new(),
                    label: Some("Empty".into()),
                },
                VectorFeature {
                    layer: FeatureLayer::Arterial,
                    kind: GeometryKind::Polyline,
                    min_zoom: 10,
                    width_hint_px: 4,
                    bbox_min: (1500, 1500),
                    bbox_max: (2500, 2500),
                    vertices: vec![(1500, 1500), (2500, 2500)],
                    label: Some("Valid St".into()),
                },
            ],
        };
        let cam = ViewportCamera::automotive_800x480(center, 14, 0.0);
        let proj = Projector::new(cam);
        let mut frame = ViewportFrame::with_default_capacities();
        project_tile_into_frame(&tile, 1.0, &cam, &proj, &mut frame);
        assert_eq!(frame.primitives.len(), 1);
        assert_eq!(frame.primitives[0].vertex_len, 2);
    }
}
