//! Offline Vector Maps camera, 1:1 Web Mercator pan/zoom, orientation, and recenter controls.

use greenlight_maps::{
    fractional_tile_to_geo, geo_to_fractional_tile, GeoCoord, ViewportCamera, PIXELS_PER_TILE,
};

use super::{KodoEngine, MapOrientation, MAP_ZOOM_MAX, MAP_ZOOM_MIN};

impl KodoEngine {
    #[inline]
    pub(super) fn clear_map_drag_inertia(&mut self) {
        self.map_dragging = false;
        self.map_pan_vx_px = 0.0;
        self.map_pan_vy_px = 0.0;
    }

    /// Pan the Offline Vector Map by screen-space pixel offset `(dx_px, dy_px)` (positive `dx_px`
    /// shifts ground RIGHT under the finger; rotated into unrotated Web Mercator space by current
    /// `map_heading_smoothed_deg` so 1:1 drag & 4-way Commander nudge work at any heading!).
    pub(crate) fn apply_map_pan_screen_delta(&mut self, dx_px: f32, dy_px: f32) {
        if !self.map_pack_loaded || (!dx_px.is_finite() || !dy_px.is_finite()) {
            return;
        }
        let mut eff_dy_px = dy_px;
        if !self.map_panned {
            // P2-2: When transitioning from centered Heading-Up (anchor_y_frac = 0.68) to panned
            // free-explore (anchor_y_frac = 0.50), compensate the +86.4 px vertical anchor shift
            // so the ground stays pixel-locked under the finger instead of jumping upward.
            if self.map_gps_valid && self.map_orientation == MapOrientation::HeadingUp {
                eff_dy_px += (0.68 - 0.50) * (crate::SCREEN_H as f32);
            }
            let (base_lat, base_lon) = if self.map_gps_valid {
                (self.map_vehicle_lat, self.map_vehicle_lon)
            } else {
                (self.map_pack_center_lat, self.map_pack_center_lon)
            };
            self.map_pan_lat = base_lat;
            self.map_pan_lon = base_lon;
            self.map_panned = true;
        }
        let zoom_f32 = self.springs.map_zoom.v.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
        let zoom_u8 = zoom_f32.floor() as u8;
        let px_per_tile = PIXELS_PER_TILE * 2.0_f64.powf(f64::from(zoom_f32) - f64::from(zoom_u8));
        let center = GeoCoord::new(self.map_pan_lat, self.map_pan_lon).unwrap_or(GeoCoord {
            lat_deg: 0.0,
            lon_deg: 0.0,
        });
        let (fx, fy) = geo_to_fractional_tile(center, zoom_u8);
        let cam_hdg = if self.map_gps_valid {
            self.map_heading_smoothed_deg
        } else {
            0.0
        };
        let rad = f64::from(cam_hdg).to_radians();
        let (sin_h, cos_h) = rad.sin_cos();
        let sx = -f64::from(dx_px);
        let sy = -f64::from(eff_dy_px);
        let wx = sx * cos_h - sy * sin_h;
        let wy = sx * sin_h + sy * cos_h;
        let max_tile = f64::from(1u32 << zoom_u8);
        let next_fx = (fx + wx / px_per_tile).clamp(0.0, max_tile);
        let next_fy = (fy + wy / px_per_tile).clamp(0.0, max_tile);
        let next_coord = fractional_tile_to_geo(next_fx, next_fy, zoom_u8);
        self.map_pan_lat = next_coord.lat_deg;
        self.map_pan_lon = next_coord.lon_deg;
    }

    pub(crate) fn nudge_map_zoom(&mut self, delta: f32) {
        if !delta.is_finite() {
            return;
        }
        self.springs.map_zoom.target =
            (self.springs.map_zoom.target + delta).clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
    }

    pub(crate) fn toggle_map_orientation(&mut self) {
        self.map_orientation = match self.map_orientation {
            MapOrientation::HeadingUp => MapOrientation::NorthUp,
            MapOrientation::NorthUp => MapOrientation::HeadingUp,
        };
    }

    pub(crate) fn recenter_map(&mut self) {
        self.map_panned = false;
        self.map_pan_vx_px = 0.0;
        self.map_pan_vy_px = 0.0;
    }

    /// Returns the active 800×480 [`ViewportCamera`] + smooth fractional zoom for zero-alloc
    /// `greenlight_maps::cull_into_viewport`, or `None` when no `.glmap` pack is installed.
    pub fn map_viewport_camera(&self) -> Option<(ViewportCamera, f32)> {
        if !self.map_pack_loaded {
            return None;
        }
        let m = &self.frame.map;
        let center = GeoCoord::new(m.camera_lat, m.camera_lon)?;
        let zoom_f32 = m.camera_zoom_f32.clamp(MAP_ZOOM_MIN, MAP_ZOOM_MAX);
        let cull_zoom = zoom_f32.floor() as u8;
        let mut cam = ViewportCamera::automotive_800x480(center, cull_zoom, m.camera_heading_deg);
        cam.vehicle_anchor_y_frac = m.anchor_y_frac;
        cam.night_mode = !self.frame.effective_day_mode;
        Some((cam, zoom_f32))
    }
}
