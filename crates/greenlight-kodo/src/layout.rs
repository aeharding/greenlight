//! Shared Kodo Obsidian Layout Geometry & Touch `HitRect` Single Source of Truth (`800×480`).
//!
//! Consumes [`crate::tokens`] so visual draw anchors (`renderer/*`), spring targets
//! (`state/step.rs`, `state/lifecycle.rs`), and direct-manipulation touch hit-rects
//! (`state/touch.rs`) derive from ONE canonical definition and can never silently drift.
//!
//! Zero heap allocations, zero GL dependencies, `const`-evaluable wherever possible.

use crate::tokens::{
    CONFIRM_3_CENTER_X, CONFIRM_3_LEFT_X, CONFIRM_3_RIGHT_X, CONFIRM_LEFT_X, CONFIRM_RIGHT_X,
    DEVICE_DOT_PITCH, DEVICE_DOT_Y, SCREEN_CENTER_X, TOP_BAR_Y,
};
use crate::{SCREEN_H, SCREEN_W};

/// Logical LVDS viewport dimensions (`800.0 × 480.0`).
pub const SCREEN_W_F: f32 = SCREEN_W as f32;
pub const SCREEN_H_F: f32 = SCREEN_H as f32;
/// Automotive touch target minimum edge (`48.0 px` ≈ `9.2 mm` on 7" 133-PPI Mazda LVDS glass),
/// enforcing the same permanent ergonomic floor for touch targets as `FONT_FLOOR` in `tokens.rs`.
pub const TOUCH_TARGET_MIN: f32 = 48.0;

/// Axis-aligned logical-pixel rectangle (`800×480`, top-left origin) shared by renderer
/// quads/scissors and touch hit-testing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HitRect {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
}

impl HitRect {
    /// Construct a `HitRect` from explicit `(x0, y0, x1, y1)` bounds.
    #[inline]
    pub const fn from_bounds(x0: f32, y0: f32, x1: f32, y1: f32) -> Self {
        Self { x0, y0, x1, y1 }
    }

    /// Construct a `HitRect` centered at `(cx, cy)` with width `w` and height `h`.
    #[inline]
    pub const fn from_center(cx: f32, cy: f32, w: f32, h: f32) -> Self {
        Self {
            x0: cx - w * 0.5,
            y0: cy - h * 0.5,
            x1: cx + w * 0.5,
            y1: cy + h * 0.5,
        }
    }

    /// Inclusive containment (`x0..=x1`, `y0..=y1`).
    #[inline]
    pub fn contains(&self, x: f32, y: f32) -> bool {
        x >= self.x0 && x <= self.x1 && y >= self.y0 && y <= self.y1
    }

    /// Half-open containment (`x0..x1`, `y0..y1`) for adjacent non-overlapping bands/tabs.
    #[inline]
    pub fn contains_half_open(&self, x: f32, y: f32) -> bool {
        x >= self.x0 && x < self.x1 && y >= self.y0 && y < self.y1
    }

    /// Inclusive on X (`x0..=x1`), half-open on Y (`y0..y1`).
    #[inline]
    pub fn contains_x_incl_y_excl(&self, x: f32, y: f32) -> bool {
        x >= self.x0 && x <= self.x1 && y >= self.y0 && y < self.y1
    }

    /// Geometric center `(cx, cy)`.
    #[inline]
    pub const fn center(&self) -> (f32, f32) {
        ((self.x0 + self.x1) * 0.5, (self.y0 + self.y1) * 0.5)
    }

    /// Width in logical pixels.
    #[inline]
    pub const fn width(&self) -> f32 {
        self.x1 - self.x0
    }

    /// Height in logical pixels.
    #[inline]
    pub const fn height(&self) -> f32 {
        self.y1 - self.y0
    }

    /// Expand this `HitRect` to a 4-vertex `GL_TRIANGLE_STRIP` `[x0,y0, x1,y0, x0,y1, x1,y1]`.
    #[inline]
    pub const fn to_strip_verts(&self) -> [f32; 8] {
        [
            self.x0, self.y0, self.x1, self.y0, self.x0, self.y1, self.x1, self.y1,
        ]
    }

    /// Returns `true` when the rectangle is non-degenerate and stays strictly inside `800×480`.
    #[inline]
    pub const fn within_viewport(&self) -> bool {
        self.x0 >= 0.0
            && self.y0 >= 0.0
            && self.x1 <= SCREEN_W_F
            && self.y1 <= SCREEN_H_F
            && self.x1 > self.x0
            && self.y1 > self.y0
    }
}

// ---------------------------------------------------------------------------
// 1. Unified Top Bar (`overlays.rs`, `geometry.rs`, `state/touch.rs`)
// ---------------------------------------------------------------------------

/// Top-left `<` back chevron visual center `(36, 34)` (`TOP_BAR_Y`).
pub const BACK_CHEVRON_X: f32 = 36.0;
pub const BACK_CHEVRON_Y: f32 = TOP_BAR_Y;
/// Standard sub-screen top-left Back hit-rect (`Settings`, `CarPlayStandby`).
pub const HIT_TOP_BACK: HitRect = HitRect::from_bounds(0.0, 0.0, 72.0, 64.0);
/// Slightly taller Maps top-left Back hit-rect (`68 px` tall).
pub const HIT_TOP_BACK_MAPS: HitRect = HitRect::from_bounds(0.0, 0.0, 72.0, 68.0);
/// FM/USB top-left Back hit-rect (abuts [`HIT_FM_TAB`] cleanly at `x = 64`).
pub const HIT_TOP_BACK_FM: HitRect = HitRect::from_bounds(0.0, 0.0, 64.0, 64.0);

/// Home top-left live CarPlay indicator dot & Wi-Fi glyph X centers (at `y = TOP_BAR_Y`).
pub const HOME_STATUS_DOT_X: f32 = 38.0;
pub const HOME_WIFI_X: f32 = 68.0;
/// Home top-left live CarPlay quick-return hit-rect.
pub const HIT_HOME_CARPLAY_STATUS: HitRect = HitRect::from_bounds(0.0, 0.0, 104.0, 64.0);

/// Mid-call top-center emerald timer hit-rect (`140×64` centered on `SCREEN_CENTER_X`).
pub const HIT_MID_CALL_TIMER: HitRect =
    HitRect::from_bounds(SCREEN_CENTER_X - 70.0, 0.0, SCREEN_CENTER_X + 70.0, 64.0);

/// Sub-screen (`Settings`, `FM/USB`) top-right CarPlay dot + Wi-Fi quick-return hit-rect.
pub const HIT_SUB_CARPLAY_STATUS: HitRect = HitRect::from_bounds(624.0, 0.0, 718.0, 64.0);
/// Maps top-right CarPlay dot + Wi-Fi quick-return hit-rect.
pub const HIT_MAPS_CARPLAY_STATUS: HitRect = HitRect::from_bounds(636.0, 0.0, 724.0, 68.0);
/// Default clock-present top-right Wi-Fi anchor cap (`x <= 670`, dot at `wifi_x - 26`).
pub const SUB_WIFI_MAX_X: f32 = 670.0;
pub const SUB_STATUS_DOT_OFFSET_X: f32 = 26.0;

/// FM / USB top-bar source-switch text left anchors (at `y = TOP_BAR_Y`) & hit-rects.
pub const FM_TAB_TEXT_X: f32 = 74.0;
pub const USB_TAB_TEXT_X: f32 = 138.0;
pub const HIT_FM_TAB: HitRect = HitRect::from_bounds(64.0, 0.0, 122.0, 64.0);
pub const HIT_USB_TAB: HitRect = HitRect::from_bounds(122.0, 0.0, 196.0, 64.0);

// ---------------------------------------------------------------------------
// 2. Home Horizon, Liquid-Mercury Beads & Spatial Device / Pairing Horizon
// ---------------------------------------------------------------------------

/// Tight `170×52` GLES2 quad for the 4-bead `smin()` liquid-mercury indicator (`MERCURY_FRAG`).
pub const HOME_MERCURY_QUAD: HitRect = HitRect::from_bounds(315.0, 404.0, 485.0, 456.0);
/// First liquid-mercury bead X center, inter-bead pitch, and baseline Y (synced with `MERCURY_FRAG`).
pub const HOME_BEAD_START_X: f32 = 346.0;
pub const HOME_BEAD_PITCH: f32 = 36.0;
pub const HOME_BEAD_Y: f32 = 430.0;
/// Touch hit-rect over the 4-bead liquid-mercury indicator.
pub const HIT_HOME_BEADS: HitRect = HitRect::from_bounds(315.0, 400.0, 485.0, 458.0);

/// Horizontal X center of Home liquid-mercury bead `idx` (`0..4`).
#[inline]
pub fn home_bead_x(idx: usize) -> f32 {
    HOME_BEAD_START_X + (idx as f32) * HOME_BEAD_PITCH
}

/// Map a touch `x` inside [`HIT_HOME_BEADS`] to the nearest Home stop index `0..count`.
#[inline]
pub fn home_bead_index_at_x(x: f32, count: usize) -> usize {
    let max_b = count.saturating_sub(1) as i32;
    (((x - HOME_BEAD_START_X) / HOME_BEAD_PITCH).round() as i32).clamp(0, max_b) as usize
}

/// Home screen flanking tap thresholds (`x < 250` rotates left, `x > 550` rotates right).
pub const HOME_TAP_LEFT_MAX_X: f32 = 250.0;
pub const HOME_TAP_RIGHT_MIN_X: f32 = 550.0;

/// Stop 0 below-horizon phone/chevron Down-Bump touch hit-rect (`220..=580`, `295..=405`).
pub const HIT_HOME_DOWN_BUMP: HitRect = HitRect::from_bounds(220.0, 295.0, 580.0, 405.0);
/// Stop 0 downward chevron Y center (base position before bob/lift).
pub const HOME_DOWN_CHEVRON_Y: f32 = 386.0;

/// Top-center `"⌃ CarPlay"` breadcrumb lift-back hit-rect in Device / Pairing Horizon.
pub const HIT_HORIZON_BREADCRUMB: HitRect = HitRect::from_bounds(280.0, 0.0, 520.0, 78.0);
/// Spatial Device Horizon breadcrumb label & upward chevron Y coordinates.
pub const HORIZON_BREADCRUMB_Y: f32 = 38.0;
pub const HORIZON_BREADCRUMB_CHEVRON_Y: f32 = 18.0;

/// In-place bloomed Pairing Horizon bottom CTA (`Stop` / `Pair Again`, `y = 420..424`) hit-rect.
pub const HIT_PAIRING_HORIZON_CTA: HitRect =
    HitRect::from_bounds(0.0, 365.0, SCREEN_W_F, SCREEN_H_F);
/// Pairing bottom CTA baseline Y coordinates (`Stop` at 420, `Pair Again` at 424).
pub const PAIRING_CTA_STOP_Y: f32 = 420.0;
pub const PAIRING_CTA_RETRY_Y: f32 = 424.0;

/// Spatial Device Horizon pagination capsule dot band (`y = 406..=462`, centered on `DEVICE_DOT_Y`).
pub const HIT_DEVICE_DOTS_BAND: HitRect =
    HitRect::from_bounds(0.0, DEVICE_DOT_Y - 28.0, SCREEN_W_F, DEVICE_DOT_Y + 28.0);
/// Horizontal center of pagination capsule dot `idx` out of `total_stops` centered at `SCREEN_CENTER_X`.
#[inline]
pub fn device_dot_x(idx: usize, total_stops: usize) -> f32 {
    let sx = SCREEN_CENTER_X - ((total_stops.saturating_sub(1)) as f32 * DEVICE_DOT_PITCH) * 0.5;
    sx + (idx as f32) * DEVICE_DOT_PITCH
}

/// Hit-test a tap `(x, y)` against the Spatial Device Horizon pagination capsule dots.
#[inline]
pub fn device_dot_index_at(x: f32, y: f32, total_stops: usize) -> Option<usize> {
    if total_stops == 0 || !HIT_DEVICE_DOTS_BAND.contains(x, y) {
        return None;
    }
    let half_span = ((total_stops.saturating_sub(1)) as f32 * DEVICE_DOT_PITCH) * 0.5 + 24.0;
    if (x - SCREEN_CENTER_X).abs() > half_span {
        return None;
    }
    let sx = device_dot_x(0, total_stops);
    let idx = (((x - sx) / DEVICE_DOT_PITCH).round() as i32)
        .clamp(0, total_stops.saturating_sub(1) as i32) as usize;
    Some(idx)
}

/// Spatial Device Horizon flanking/center tap thresholds.
pub const DEV_HORIZON_LEFT_MAX_X: f32 = 245.0;
pub const DEV_HORIZON_RIGHT_MIN_X: f32 = 555.0;
pub const HIT_DEV_HORIZON_CENTER: HitRect = HitRect::from_bounds(
    DEV_HORIZON_LEFT_MAX_X,
    105.0,
    DEV_HORIZON_RIGHT_MIN_X,
    375.0,
);

// ---------------------------------------------------------------------------
// 3. Settings Horizon Ridge, Valley Rows, Sliders & Inline Phone Actions
// ---------------------------------------------------------------------------

/// Settings Valley row vertical layout (`4` visible rows starting at `y = 184`, pitch `70 px`).
pub const SET_ROW_TOP: f32 = 184.0;
pub const SET_ROW_PITCH: f32 = 70.0;
pub const SET_VISIBLE_ROWS: usize = 4;
/// Top boundary of the scrollable Settings Valley pane (`y >= 142`).
pub const SETTINGS_PANE_TOP_Y: f32 = 142.0;
/// Settings top category Horizon Ridge band (`y in 64..142`).
pub const HIT_SETTINGS_RAIL: HitRect =
    HitRect::from_bounds(0.0, 64.0, SCREEN_W_F, SETTINGS_PANE_TOP_Y);
/// Half-height tolerance (`±34 px`) for tapping/dragging an active Settings row or inline strip.
pub const SETTINGS_ROW_HALF_HIT_H: f32 = 34.0;

/// Settings slider track endpoints: resting (`448..632`, `184 px`) -> expanded (`296..626`, `330 px`).
pub const SLIDER_REST_X0: f32 = 448.0;
pub const SLIDER_REST_X1: f32 = 632.0;
pub const SLIDER_REST_W: f32 = SLIDER_REST_X1 - SLIDER_REST_X0;
pub const SLIDER_EXPAND_X0: f32 = 296.0;
pub const SLIDER_EXPAND_X1: f32 = 626.0;
pub const SLIDER_EXPAND_W: f32 = SLIDER_EXPAND_X1 - SLIDER_EXPAND_X0;

/// Touch hit-bounds along X for tapping a resting slider vs dragging an expanded inline slider.
pub const SLIDER_REST_HIT_X0: f32 = 428.0;
pub const SLIDER_REST_HIT_X1: f32 = 646.0;
pub const SLIDER_EXPAND_HIT_X0: f32 = 270.0;
pub const SLIDER_EXPAND_HIT_X1: f32 = 660.0;

/// Interpolated `(x0, x1)` track bounds for a Settings slider at expansion progress `expand_w` (`0..=1`).
#[inline]
pub fn slider_track_bounds(expand_w: f32) -> (f32, f32) {
    let x0 = SLIDER_REST_X0 + (SLIDER_EXPAND_X0 - SLIDER_REST_X0) * expand_w;
    let x1 = SLIDER_REST_X1 + (SLIDER_EXPAND_X1 - SLIDER_REST_X1) * expand_w;
    (x0, x1)
}

/// Direct-manipulation touch `HitRect` for an expanded inline Settings slider centered at `row_y`.
#[inline]
pub const fn slider_expanded_hit_rect(row_y: f32) -> HitRect {
    HitRect::from_bounds(
        SLIDER_EXPAND_HIT_X0,
        row_y - SETTINGS_ROW_HALF_HIT_H,
        SLIDER_EXPAND_HIT_X1,
        row_y + SETTINGS_ROW_HALF_HIT_H,
    )
}

/// Map a touch `x` on a resting Settings slider (`448..632`) to normalized `0.0..=1.0`.
#[inline]
pub fn slider_rest_x_to_norm(x: f32) -> f32 {
    ((x - SLIDER_REST_X0) / SLIDER_REST_W).clamp(0.0, 1.0)
}

/// Map a touch `x` on an expanded inline Settings slider (`296..626`) to normalized `0.0..=1.0`.
#[inline]
pub fn slider_expand_x_to_norm(x: f32) -> f32 {
    ((x - SLIDER_EXPAND_X0) / SLIDER_EXPAND_W).clamp(0.0, 1.0)
}

/// Map a normalized slider value `0.0..=1.0` to its expanded inline X focus position (`296..626`).
#[inline]
pub fn slider_expand_norm_to_x(norm: f32) -> f32 {
    SLIDER_EXPAND_X0 + norm.clamp(0.0, 1.0) * SLIDER_EXPAND_W
}

/// Settings -> Phones inline expansion strip geometry (`renderer/settings.rs` & `state/touch.rs`).
pub const PHONE_INLINE_EXPAND_EXTRA_H: f32 = 66.0;
pub const PHONE_INLINE_ACTION_DY: f32 = 54.0;
pub const PHONE_INLINE_PRIMARY_X: f32 = 235.0;
pub const PHONE_INLINE_FORGET_X: f32 = 565.0;
pub const PHONE_INLINE_DISMISS_BELOW_DY: f32 = 96.0;

/// Vertical touch strip for an expanded phone row's `[Connect/Disconnect | Forget]` actions.
#[inline]
pub const fn phone_inline_action_band(exp_row_y: f32) -> HitRect {
    let act_y = exp_row_y + PHONE_INLINE_ACTION_DY;
    HitRect::from_bounds(
        0.0,
        act_y - SETTINGS_ROW_HALF_HIT_H,
        SCREEN_W_F,
        act_y + SETTINGS_ROW_HALF_HIT_H,
    )
}

// ---------------------------------------------------------------------------
// 4. Audio (FM Radio & USB Music)
// ---------------------------------------------------------------------------

/// Horizontal woven silk wave span (`x = 36..764`, width `728 px`) for FM tuning & USB scrubbing.
pub const AUDIO_WAVE_X0: f32 = 36.0;
pub const AUDIO_WAVE_W: f32 = 728.0;
pub const AUDIO_WAVE_X1: f32 = AUDIO_WAVE_X0 + AUDIO_WAVE_W;
/// FM tuner frequency scale endpoints in MHz (`87.5..=108.5`, span `21.0 MHz`).
pub const FM_FREQ_MIN: f32 = 87.5;
pub const FM_FREQ_MAX: f32 = 108.5;
pub const FM_FREQ_SPAN: f32 = FM_FREQ_MAX - FM_FREQ_MIN;

/// Direct-scrub / fine-tune touch band straddling the woven silk wave (`y = 210..=332`, hinge `266`).
pub const HIT_AUDIO_WAVE: HitRect = HitRect::from_bounds(0.0, 210.0, SCREEN_W_F, 332.0);
/// Bottom shelf top boundary (`y > 345`) for FM presets & USB track selector.
pub const AUDIO_BOTTOM_SHELF_TOP_Y: f32 = 345.0;

/// FM 6-preset horizontal spacing (`68.0 + idx * 132.8`).
pub const FM_PRESET_START_X: f32 = 68.0;
pub const FM_PRESET_PITCH: f32 = 132.8;

/// USB 4-track bottom strip horizontal spacing (`115.0 + idx * 190.0`).
pub const USB_TRACK_START_X: f32 = 115.0;
pub const USB_TRACK_PITCH: f32 = 190.0;

/// Center X coordinate for visible USB track slot `idx` (`0..4`).
#[inline]
pub fn usb_track_center_x(idx: usize) -> f32 {
    USB_TRACK_START_X + (idx as f32) * USB_TRACK_PITCH
}

/// Map a tap `x` on the USB bottom shelf to track index `0..count`.
#[inline]
pub fn usb_track_index_at_x(x: f32, count: usize) -> Option<usize> {
    let i = ((x - USB_TRACK_START_X) / USB_TRACK_PITCH).round() as isize;
    if i >= 0 && (i as usize) < count {
        Some(i as usize)
    } else {
        None
    }
}

/// Map a normalized horizontal wave fraction along [`AUDIO_WAVE_X0`]..[`AUDIO_WAVE_X1`].
#[inline]
pub fn audio_wave_x_to_frac(x: f32) -> f32 {
    (x - AUDIO_WAVE_X0) / AUDIO_WAVE_W
}

// ---------------------------------------------------------------------------
// 5. Offline Vector Maps Quiet Edge HUD (`maps.rs`, `state/touch.rs`)
// ---------------------------------------------------------------------------

/// Right-margin single-finger touch zoom centers (`+` at `758, 212`; `-` at `758, 268`).
pub const MAPS_ZOOM_X: f32 = 758.0;
pub const MAPS_ZOOM_PLUS_Y: f32 = 212.0;
pub const MAPS_ZOOM_MINUS_Y: f32 = 268.0;
pub const HIT_MAPS_ZOOM_PLUS: HitRect = HitRect::from_bounds(730.0, 184.0, SCREEN_W_F, 240.0);
pub const HIT_MAPS_ZOOM_MINUS: HitRect = HitRect::from_bounds(730.0, 240.0, SCREEN_W_F, 296.0);

/// Bottom-right North compass needle center `(758, 446)` & touch hit-rect.
pub const MAPS_COMPASS_X: f32 = 758.0;
pub const MAPS_COMPASS_Y: f32 = 446.0;
pub const HIT_MAPS_COMPASS: HitRect = HitRect::from_bounds(720.0, 412.0, SCREEN_W_F, SCREEN_H_F);

/// Bottom-center `"Recenter"` whisper baseline `(400, 445)` & touch hit-rect (`180×66`).
pub const MAPS_RECENTER_X: f32 = SCREEN_CENTER_X;
pub const MAPS_RECENTER_Y: f32 = 445.0;
pub const HIT_MAPS_RECENTER: HitRect = HitRect::from_bounds(310.0, 414.0, 490.0, SCREEN_H_F);

// ---------------------------------------------------------------------------
// 6. CarPlay OEM Return & CarPlay Standby (`standby.rs`, `state/touch.rs`)
// ---------------------------------------------------------------------------

/// Bottom-left CarPlay OEM return corner (`x < 84 && y > 395`).
pub const HIT_CARPLAY_OEM_RETURN: HitRect = HitRect::from_bounds(0.0, 395.0, 84.0, SCREEN_H_F);

/// CarPlay Standby device-list ridge & row vertical pitch.
pub const STANDBY_RIDGE_Y: f32 = 178.0;
pub const STANDBY_ROW_TOP: f32 = 224.0;
pub const STANDBY_ROW_PITCH: f32 = 68.0;
pub const HIT_STANDBY_PAIRING_CTA: HitRect =
    HitRect::from_bounds(0.0, 360.0, SCREEN_W_F, SCREEN_H_F);
pub const HIT_STANDBY_FAULT_CTA: HitRect = HitRect::from_bounds(0.0, 330.0, SCREEN_W_F, SCREEN_H_F);
pub const HIT_STANDBY_DEVICE_LIST: HitRect =
    HitRect::from_bounds(0.0, STANDBY_RIDGE_Y, SCREEN_W_F, SCREEN_H_F);

// ---------------------------------------------------------------------------
// 7. Volume HUD v2 Macro Right Crescent (`renderer/mod.rs`, `overlays.rs`, `touch.rs`)
// ---------------------------------------------------------------------------

/// Scissor-clipped frosted right-wing quad bounds (`x = 528..800`, `272×480`).
pub const VOL_VEIL_QUAD: HitRect = HitRect::from_bounds(528.0, 0.0, SCREEN_W_F, SCREEN_H_F);
pub const VOL_VEIL_SCISSOR_X: i32 = 528;
pub const VOL_VEIL_SCISSOR_W: i32 = 272;

/// Macro Right Crescent vertical drag span (`240 ± 404 * sin(0.505) ≈ 44..436`, `392 px` tall).
pub const VOL_TOUCH_Y_TOP: f32 = 44.0;
pub const VOL_TOUCH_Y_BOT: f32 = 436.0;
/// Active Macro Right Crescent direct-manipulation vertical drag zone (`x >= 680, y = 34..=446`).
pub const HIT_VOL_CRESCENT: HitRect = HitRect::from_bounds(
    680.0,
    VOL_TOUCH_Y_TOP - 10.0,
    SCREEN_W_F,
    VOL_TOUCH_Y_BOT + 10.0,
);

// ---------------------------------------------------------------------------
// 8. Focus Confirmation & Step-3 Lifecycle Overlays (`overlays.rs`, `touch.rs`)
// ---------------------------------------------------------------------------

/// Spacious lower action band (`y >= 330`) for Confirmation left/right & Lifecycle `[Done]`.
pub const HIT_OVERLAY_ACTION_BAND: HitRect =
    HitRect::from_bounds(0.0, 330.0, SCREEN_W_F, SCREEN_H_F);
pub const HIT_CONFIRM_LEFT: HitRect = HitRect::from_bounds(0.0, 330.0, SCREEN_CENTER_X, SCREEN_H_F);
pub const HIT_CONFIRM_RIGHT: HitRect =
    HitRect::from_bounds(SCREEN_CENTER_X, 330.0, SCREEN_W_F, SCREEN_H_F);

/// Step-2 `Hold to Uninstall` touch-down start zones (`y >= 340`, split at `SCREEN_CENTER_X`).
pub const HIT_UNINSTALL_HOLD_START_LEFT: HitRect =
    HitRect::from_bounds(0.0, 340.0, SCREEN_CENTER_X, SCREEN_H_F);
pub const HIT_UNINSTALL_HOLD_START_RIGHT: HitRect =
    HitRect::from_bounds(SCREEN_CENTER_X, 340.0, SCREEN_W_F, SCREEN_H_F);
/// Step-2 `Hold to Uninstall` drift-abort guard: moving outside `x >= 380, y >= 320` aborts at 0 ms.
pub const HIT_UNINSTALL_HOLD_DRIFT_GUARD: HitRect =
    HitRect::from_bounds(380.0, 320.0, SCREEN_W_F, SCREEN_H_F);

/// Canonical focus target X for Confirm Overlay (`CONFIRM_RIGHT_X` vs `CONFIRM_LEFT_X`).
#[inline]
pub const fn confirm_focus_target_x(focus_right: bool) -> f32 {
    if focus_right {
        CONFIRM_RIGHT_X
    } else {
        CONFIRM_LEFT_X
    }
}

/// Canonical action center X for 2-action (`Cancel` · `Action`) and 3-action
/// (`Cancel` · `Try` · `Install`) Confirm Overlays — shared by `overlays.rs`, `step.rs`, and `touch.rs`.
#[inline]
pub const fn confirm_action_x(action_count: u8, focus_idx: u8) -> f32 {
    if action_count >= 3 {
        match focus_idx {
            0 => CONFIRM_3_LEFT_X,
            1 => CONFIRM_3_CENTER_X,
            _ => CONFIRM_3_RIGHT_X,
        }
    } else if focus_idx > 0 {
        CONFIRM_RIGHT_X
    } else {
        CONFIRM_LEFT_X
    }
}

/// Voronoi midpoint X split for 3-action Confirm Overlays (`Cancel` | `Try` | `Install`):
/// `x < 290` -> `0`, `290 <= x < 510` -> `1`, `x >= 510` -> `2` (every zone >= 220 px wide!).
pub const CONFIRM_3_SPLIT_01_X: f32 = (CONFIRM_3_LEFT_X + CONFIRM_3_CENTER_X) * 0.5;
pub const CONFIRM_3_SPLIT_12_X: f32 = (CONFIRM_3_CENTER_X + CONFIRM_3_RIGHT_X) * 0.5;

/// Map touchscreen X inside [`HIT_OVERLAY_ACTION_BAND`] to a 2-action or 3-action index.
#[inline]
pub const fn confirm_touch_action_idx(action_count: u8, x: f32) -> u8 {
    if action_count >= 3 {
        if x < CONFIRM_3_SPLIT_01_X {
            0
        } else if x < CONFIRM_3_SPLIT_12_X {
            1
        } else {
            2
        }
    } else if x < SCREEN_CENTER_X {
        0
    } else {
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{
        freq_to_x, preset_center_x, settings_cat_index_at_x, settings_cat_x, settings_cat_y,
    };
    use crate::tokens::{CONFIRM_ACTION_Y, HINGE_HOME_Y};

    #[test]
    fn all_hit_rects_fit_800x480_and_meet_automotive_min_target_size() {
        // Every interactive touch hit-rect on the 7" 133-PPI LVDS dash must fit inside 800x480
        // and satisfy ISO 15008 comfortable finger-target dimensions (>= 48 px in both axes).
        let rects: [(&str, HitRect); 24] = [
            ("HIT_TOP_BACK", HIT_TOP_BACK),
            ("HIT_TOP_BACK_MAPS", HIT_TOP_BACK_MAPS),
            ("HIT_TOP_BACK_FM", HIT_TOP_BACK_FM),
            ("HIT_HOME_CARPLAY_STATUS", HIT_HOME_CARPLAY_STATUS),
            ("HIT_MID_CALL_TIMER", HIT_MID_CALL_TIMER),
            ("HIT_SUB_CARPLAY_STATUS", HIT_SUB_CARPLAY_STATUS),
            ("HIT_MAPS_CARPLAY_STATUS", HIT_MAPS_CARPLAY_STATUS),
            ("HIT_FM_TAB", HIT_FM_TAB),
            ("HIT_USB_TAB", HIT_USB_TAB),
            ("HIT_HOME_BEADS", HIT_HOME_BEADS),
            ("HIT_HOME_DOWN_BUMP", HIT_HOME_DOWN_BUMP),
            ("HIT_HORIZON_BREADCRUMB", HIT_HORIZON_BREADCRUMB),
            ("HIT_PAIRING_HORIZON_CTA", HIT_PAIRING_HORIZON_CTA),
            ("HIT_DEVICE_DOTS_BAND", HIT_DEVICE_DOTS_BAND),
            ("HIT_DEV_HORIZON_CENTER", HIT_DEV_HORIZON_CENTER),
            ("HIT_SETTINGS_RAIL", HIT_SETTINGS_RAIL),
            ("HIT_AUDIO_WAVE", HIT_AUDIO_WAVE),
            ("HIT_MAPS_ZOOM_PLUS", HIT_MAPS_ZOOM_PLUS),
            ("HIT_MAPS_ZOOM_MINUS", HIT_MAPS_ZOOM_MINUS),
            ("HIT_MAPS_COMPASS", HIT_MAPS_COMPASS),
            ("HIT_MAPS_RECENTER", HIT_MAPS_RECENTER),
            ("HIT_CARPLAY_OEM_RETURN", HIT_CARPLAY_OEM_RETURN),
            ("HIT_VOL_CRESCENT", HIT_VOL_CRESCENT),
            ("HIT_OVERLAY_ACTION_BAND", HIT_OVERLAY_ACTION_BAND),
        ];

        for (name, r) in rects {
            assert!(
                r.within_viewport(),
                "{name} ({r:?}) escapes 800x480 logical viewport"
            );
            assert!(
                r.width() >= TOUCH_TARGET_MIN && r.height() >= TOUCH_TARGET_MIN,
                "{name} ({:.1}x{:.1}) violates TOUCH_TARGET_MIN ({TOUCH_TARGET_MIN}px) floor",
                r.width(),
                r.height()
            );
        }

        // Dynamic / overlay rects also stay inside 800x480 and meet TOUCH_TARGET_MIN
        assert!(HOME_MERCURY_QUAD.within_viewport());
        assert!(VOL_VEIL_QUAD.within_viewport());
        let slider_rect = slider_expanded_hit_rect(SET_ROW_TOP);
        let phone_band = phone_inline_action_band(SET_ROW_TOP);
        let phone_left = HitRect::from_bounds(0.0, phone_band.y0, SCREEN_CENTER_X, phone_band.y1);
        let phone_right =
            HitRect::from_bounds(SCREEN_CENTER_X, phone_band.y0, SCREEN_W_F, phone_band.y1);
        let dynamic_rects: [(&str, HitRect); 11] = [
            ("HIT_CONFIRM_LEFT", HIT_CONFIRM_LEFT),
            ("HIT_CONFIRM_RIGHT", HIT_CONFIRM_RIGHT),
            (
                "HIT_UNINSTALL_HOLD_START_LEFT",
                HIT_UNINSTALL_HOLD_START_LEFT,
            ),
            (
                "HIT_UNINSTALL_HOLD_START_RIGHT",
                HIT_UNINSTALL_HOLD_START_RIGHT,
            ),
            (
                "HIT_UNINSTALL_HOLD_DRIFT_GUARD",
                HIT_UNINSTALL_HOLD_DRIFT_GUARD,
            ),
            ("HIT_STANDBY_PAIRING_CTA", HIT_STANDBY_PAIRING_CTA),
            ("HIT_STANDBY_FAULT_CTA", HIT_STANDBY_FAULT_CTA),
            ("HIT_STANDBY_DEVICE_LIST", HIT_STANDBY_DEVICE_LIST),
            ("slider_expanded_hit_rect", slider_rect),
            ("phone_inline_left", phone_left),
            ("phone_inline_right", phone_right),
        ];
        for (name, r) in dynamic_rects {
            assert!(
                r.within_viewport(),
                "{name} ({r:?}) escapes 800x480 logical viewport"
            );
            assert!(
                r.width() >= TOUCH_TARGET_MIN && r.height() >= TOUCH_TARGET_MIN,
                "{name} ({:.1}x{:.1}) violates TOUCH_TARGET_MIN ({TOUCH_TARGET_MIN}px) floor",
                r.width(),
                r.height()
            );
        }
        // Non-overlapping Maps +/- zoom targets (56px pitch) & full-height row pitches
        assert_eq!(HIT_MAPS_ZOOM_PLUS.y1, HIT_MAPS_ZOOM_MINUS.y0);
        const {
            assert!(SET_ROW_PITCH >= TOUCH_TARGET_MIN);
            assert!(STANDBY_ROW_PITCH >= TOUCH_TARGET_MIN);
        }
    }

    #[test]
    fn every_interactive_visual_anchor_lands_strictly_inside_its_hit_rect() {
        // 1. Top bar anchors
        assert!(HIT_TOP_BACK.contains_half_open(BACK_CHEVRON_X, BACK_CHEVRON_Y));
        assert!(HIT_TOP_BACK_MAPS.contains_half_open(BACK_CHEVRON_X, BACK_CHEVRON_Y));
        assert!(HIT_TOP_BACK_FM.contains_half_open(BACK_CHEVRON_X, BACK_CHEVRON_Y));
        assert!(HIT_HOME_CARPLAY_STATUS.contains_half_open(HOME_STATUS_DOT_X, TOP_BAR_Y));
        assert!(HIT_HOME_CARPLAY_STATUS.contains_half_open(HOME_WIFI_X, TOP_BAR_Y));
        assert!(HIT_MID_CALL_TIMER.contains(SCREEN_CENTER_X, TOP_BAR_Y));
        let sub_dot_x = SUB_WIFI_MAX_X - SUB_STATUS_DOT_OFFSET_X;
        assert!(HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(sub_dot_x, TOP_BAR_Y));
        assert!(HIT_SUB_CARPLAY_STATUS.contains_x_incl_y_excl(SUB_WIFI_MAX_X, TOP_BAR_Y));
        assert!(HIT_MAPS_CARPLAY_STATUS.contains_x_incl_y_excl(sub_dot_x, TOP_BAR_Y));
        assert!(HIT_MAPS_CARPLAY_STATUS.contains_x_incl_y_excl(SUB_WIFI_MAX_X, TOP_BAR_Y));
        // FM & USB tab text centers (left-aligned labels starting at FM_TAB_TEXT_X / USB_TAB_TEXT_X)
        assert!(HIT_FM_TAB.contains_half_open(FM_TAB_TEXT_X + 16.0, TOP_BAR_Y));
        assert!(HIT_USB_TAB.contains_half_open(USB_TAB_TEXT_X + 24.0, TOP_BAR_Y));
        // Non-overlapping adjacency between FM Back, FM tab, and USB tab
        assert_eq!(HIT_TOP_BACK_FM.x1, HIT_FM_TAB.x0);
        assert_eq!(HIT_FM_TAB.x1, HIT_USB_TAB.x0);

        // 2. Home liquid-mercury beads & Down-Bump / Horizon anchors
        for i in 0..4 {
            let bx = home_bead_x(i);
            assert!(HOME_MERCURY_QUAD.contains(bx, HOME_BEAD_Y));
            assert!(HIT_HOME_BEADS.contains(bx, HOME_BEAD_Y));
            assert_eq!(home_bead_index_at_x(bx, 4), i);
        }
        assert!(HIT_HOME_DOWN_BUMP.contains(SCREEN_CENTER_X, HOME_DOWN_CHEVRON_Y));
        assert!(
            HIT_HORIZON_BREADCRUMB.contains_x_incl_y_excl(SCREEN_CENTER_X, HORIZON_BREADCRUMB_Y)
        );
        assert!(
            HIT_HORIZON_BREADCRUMB
                .contains_x_incl_y_excl(SCREEN_CENTER_X, HORIZON_BREADCRUMB_CHEVRON_Y)
        );
        assert!(HIT_PAIRING_HORIZON_CTA.contains(SCREEN_CENTER_X, PAIRING_CTA_STOP_Y));
        assert!(HIT_PAIRING_HORIZON_CTA.contains(SCREEN_CENTER_X, PAIRING_CTA_RETRY_Y));
        for total in 1..=6 {
            for i in 0..total {
                let dx = device_dot_x(i, total);
                assert!(HIT_DEVICE_DOTS_BAND.contains(dx, DEVICE_DOT_Y));
                assert_eq!(device_dot_index_at(dx, DEVICE_DOT_Y, total), Some(i));
            }
        }

        // 3. Settings ridge, sliders & inline phone actions
        for count in [4usize, 5usize] {
            for i in 0..count {
                let cx = settings_cat_x(i, count);
                let cy = settings_cat_y(cx);
                assert!(HIT_SETTINGS_RAIL.contains_half_open(cx, cy));
                assert_eq!(settings_cat_index_at_x(cx, count), Some(i));
            }
        }
        let (rx0, rx1) = slider_track_bounds(0.0);
        let (ex0, ex1) = slider_track_bounds(1.0);
        assert_eq!((rx0, rx1), (SLIDER_REST_X0, SLIDER_REST_X1));
        assert_eq!((ex0, ex1), (SLIDER_EXPAND_X0, SLIDER_EXPAND_X1));
        let exp_rect = slider_expanded_hit_rect(SET_ROW_TOP);
        assert!(exp_rect.contains(ex0, SET_ROW_TOP));
        assert!(exp_rect.contains(ex1, SET_ROW_TOP));
        assert!((slider_expand_x_to_norm(slider_expand_norm_to_x(0.35)) - 0.35).abs() < 1e-5);
        assert!((slider_rest_x_to_norm((rx0 + rx1) * 0.5) - 0.5).abs() < 1e-5);

        let phone_band = phone_inline_action_band(SET_ROW_TOP);
        assert!(phone_band.contains(PHONE_INLINE_PRIMARY_X, SET_ROW_TOP + PHONE_INLINE_ACTION_DY));
        assert!(phone_band.contains(PHONE_INLINE_FORGET_X, SET_ROW_TOP + PHONE_INLINE_ACTION_DY));
        const {
            assert!(PHONE_INLINE_PRIMARY_X < SCREEN_CENTER_X);
            assert!(PHONE_INLINE_FORGET_X >= SCREEN_CENTER_X);
        }

        // 4. Audio silk wave, FM presets & USB track shelf
        assert!(HIT_AUDIO_WAVE.contains(SCREEN_CENTER_X, HINGE_HOME_Y));
        assert!(HIT_AUDIO_WAVE.contains(freq_to_x(98.1), HINGE_HOME_Y));
        for i in 0..6 {
            let px = preset_center_x(i);
            assert!((0.0..=SCREEN_W_F).contains(&px));
        }
        for i in 0..4 {
            let ux = usb_track_center_x(i);
            assert_eq!(usb_track_index_at_x(ux, 4), Some(i));
        }

        // 5. Maps zoom, compass, recenter
        assert!(HIT_MAPS_ZOOM_PLUS.contains(MAPS_ZOOM_X, MAPS_ZOOM_PLUS_Y));
        assert!(HIT_MAPS_ZOOM_MINUS.contains(MAPS_ZOOM_X, MAPS_ZOOM_MINUS_Y));
        assert!(HIT_MAPS_COMPASS.contains(MAPS_COMPASS_X, MAPS_COMPASS_Y));
        assert!(HIT_MAPS_RECENTER.contains(MAPS_RECENTER_X, MAPS_RECENTER_Y));

        // 6. Standby & Volume Macro Crescent
        assert!(HIT_STANDBY_PAIRING_CTA.contains(SCREEN_CENTER_X, PAIRING_CTA_STOP_Y));
        assert!(HIT_STANDBY_FAULT_CTA.contains(SCREEN_CENTER_X, 378.0));
        assert!(HIT_VOL_CRESCENT.contains(740.0, VOL_TOUCH_Y_TOP));
        assert!(HIT_VOL_CRESCENT.contains(740.0, VOL_TOUCH_Y_BOT));
        assert_eq!(VOL_VEIL_SCISSOR_X as f32, VOL_VEIL_QUAD.x0);
        assert_eq!(VOL_VEIL_SCISSOR_W as f32, VOL_VEIL_QUAD.width());

        // 7. Confirmation & Lifecycle overlays
        assert!(HIT_CONFIRM_LEFT.contains(CONFIRM_LEFT_X, CONFIRM_ACTION_Y));
        assert!(HIT_CONFIRM_RIGHT.contains(CONFIRM_RIGHT_X, CONFIRM_ACTION_Y));
        assert!(HIT_UNINSTALL_HOLD_START_LEFT.contains(CONFIRM_LEFT_X, CONFIRM_ACTION_Y));
        assert!(HIT_UNINSTALL_HOLD_START_RIGHT.contains(CONFIRM_RIGHT_X, CONFIRM_ACTION_Y));
        assert!(HIT_UNINSTALL_HOLD_DRIFT_GUARD.contains(CONFIRM_RIGHT_X, CONFIRM_ACTION_Y));
        assert!(HIT_OVERLAY_ACTION_BAND.contains(SCREEN_CENTER_X, CONFIRM_ACTION_Y));
        assert_eq!(confirm_focus_target_x(false), CONFIRM_LEFT_X);
        assert_eq!(confirm_focus_target_x(true), CONFIRM_RIGHT_X);
        assert_eq!(confirm_action_x(2, 0), CONFIRM_LEFT_X);
        assert_eq!(confirm_action_x(2, 1), CONFIRM_RIGHT_X);
        assert_eq!(confirm_action_x(3, 0), CONFIRM_3_LEFT_X);
        assert_eq!(confirm_action_x(3, 1), CONFIRM_3_CENTER_X);
        assert_eq!(confirm_action_x(3, 2), CONFIRM_3_RIGHT_X);
        assert_eq!(confirm_touch_action_idx(2, CONFIRM_LEFT_X), 0);
        assert_eq!(confirm_touch_action_idx(2, CONFIRM_RIGHT_X), 1);
        assert_eq!(confirm_touch_action_idx(3, CONFIRM_3_LEFT_X), 0);
        assert_eq!(confirm_touch_action_idx(3, CONFIRM_3_CENTER_X), 1);
        assert_eq!(confirm_touch_action_idx(3, CONFIRM_3_RIGHT_X), 2);
        const {
            assert!(CONFIRM_3_SPLIT_01_X >= 220.0);
            assert!(CONFIRM_3_SPLIT_12_X - CONFIRM_3_SPLIT_01_X >= 220.0);
            assert!(SCREEN_W_F - CONFIRM_3_SPLIT_12_X >= 220.0);
        }
    }
}
