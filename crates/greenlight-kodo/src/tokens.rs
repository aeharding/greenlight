//! Shared ISO 15008 Kodo Obsidian UI Design Tokens.
//!
//! Single source of truth for automotive typography (`>= 22.0 px` floor on 7" 800x480 133-PPI
//! Mazda Gen-1 TN-LVDS dash), Kodo Obsidian color palette, layout anchors, stroke weights,
//! and corner/dot radii across `home.rs`, `settings.rs`, `audio.rs`, `overlays.rs`, `standby.rs`,
//! and `geometry.rs`.

/// Pack an RGB triple and alpha scalar into an RGBA float array.
#[inline]
pub const fn rgba(rgb: [f32; 3], alpha: f32) -> [f32; 4] {
    [rgb[0], rgb[1], rgb[2], alpha]
}

// ---------------------------------------------------------------------------
// 1. ISO 15008 Automotive Typography Scale (strict >= 22.0 px floor!)
// ---------------------------------------------------------------------------

/// Minimum glanceable UI font size on 7" 800x480 dash (ISO 15008 car-scale floor).
pub const FONT_FLOOR: f32 = 22.0;
/// Micro metadata, preset captions, top-bar date/badge, quiet status sub-labels.
pub const FONT_MICRO: f32 = 22.0;
/// Secondary hints, toggle On/Off labels, call timer, device tags.
pub const FONT_CAPTION: f32 = 23.0;
/// Standard row values, overlay context lines, connected status badges.
pub const FONT_BODY: f32 = 24.0;
/// Top-bar FM/USB tabs, unfocused row labels, inline actions, RDS text, pairing instructions.
pub const FONT_BODY_LG: f32 = 25.0;
/// Unit suffixes (`MHz`), fine-tune chevrons, pairing Stop CTA, base clock size.
pub const FONT_ACTION: f32 = 26.0;
/// Active cycle values, `Pair Phone` / `Pair Again` primary hints.
pub const FONT_SUBHEAD: f32 = 27.0;
/// Home flanking stops, Home subtitle, right disclosure chevrons (`›`).
pub const FONT_ROW_TITLE: f32 = 28.0;
/// Focused settings row label, confirmation CTAs (`Done`, `Retry CarPlay`).
pub const FONT_CTA: f32 = 29.0;
/// Empty-state / USB headlines.
pub const FONT_HEADING: f32 = 32.0;
/// FM station callsign (`PS`).
pub const FONT_TITLE: f32 = 37.0;
/// Confirmation / lifecycle / fault modal hero title.
pub const FONT_OVERLAY_HERO: f32 = 38.0;
/// B3 spatial-split Confirm / USB overlay left-column title (`40 px`).
pub const FONT_CONFIRM_TITLE: f32 = 40.0;
/// In-place `Pair Phone` horizon hero title.
pub const FONT_HERO_PAIR: f32 = 44.0;
/// Focused Home destination hero title (`28.0 + 30.0`).
pub const FONT_HOME_HERO: f32 = 58.0;

// ---------------------------------------------------------------------------
// 2. Layout Anchors & Spacing (800x480 logical viewport)
// ---------------------------------------------------------------------------

/// Horizontal center of the 800x480 LVDS viewport.
pub const SCREEN_CENTER_X: f32 = 400.0;
/// Unified top-bar baseline Y coordinate (clock, status dot, Wi-Fi, back chevron, FM/USB tabs).
pub const TOP_BAR_Y: f32 = 34.0;
/// Home horizon hinge Y coordinate (curved horizon line & audio silk wave baseline).
pub const HINGE_HOME_Y: f32 = 266.0;
/// Sub-screen header hinge Y coordinate (Settings / Standby).
pub const HINGE_SUB_Y: f32 = 126.0;
/// Standard left content margin for Settings & Standby lists.
pub const ROW_MARGIN_LEFT_X: f32 = 64.0;
/// Standard right value/chevron anchor for Settings & Standby lists.
pub const ROW_VALUE_RIGHT_X: f32 = 736.0;
/// Wide audio/top-bar left margin (`FM` frequency, status dot).
pub const EDGE_MARGIN_LEFT_X: f32 = 34.0;
/// Wide audio/top-bar right margin (top-right clock, RDS/USB right-aligned metadata).
pub const EDGE_MARGIN_RIGHT_X: f32 = 764.0;
/// Right-edge scroll filament track X coordinate (`Settings`).
pub const SCROLL_TRACK_X: f32 = 774.0;
/// B3 spatial widescreen split Confirm / USB Overlay anchors (`800x480`, zero boxes).
pub const CONFIRM_B3_LEFT_X: f32 = 56.0;
pub const CONFIRM_B3_LEFT_MAX_W: f32 = 320.0;
pub const CONFIRM_B3_TITLE_Y: f32 = 224.0;
pub const CONFIRM_B3_META_Y: f32 = 264.0;
pub const CONFIRM_B3_DIVIDER_X: f32 = 412.0;
pub const CONFIRM_B3_DIVIDER_SPAN: f32 = 59.0;
pub const CONFIRM_B3_ACTION_TEXT_X: f32 = 469.0;
pub const CONFIRM_B3_ACTION_MAX_W: f32 = 275.0;
pub const CONFIRM_B3_ROW_PITCH: f32 = 78.0;
pub const CONFIRM_B3_AURA_CX: f32 = 568.0;
pub const CONFIRM_B3_BEAM_CX: f32 = 560.0;
pub const CONFIRM_B3_BEAM_OFFSET_Y: f32 = 29.0;
/// Step-3 Lifecycle `[Done]` centered action baseline Y.
pub const CONFIRM_ACTION_Y: f32 = 388.0;
/// Primary overlay / modal hero baseline Y coordinate.
pub const OVERLAY_HERO_Y: f32 = 198.0;
/// Primary below-horizon subtitle Y coordinate (`Home` / `Device Horizon` / empty states).
pub const SUB_HORIZON_Y: f32 = 326.0;
/// Device horizon bottom pagination dot baseline Y & pitch.
pub const DEVICE_DOT_Y: f32 = 434.0;
pub const DEVICE_DOT_PITCH: f32 = 26.0;

// ---------------------------------------------------------------------------
// 3. Stroke Widths & Corner / Disc Radii
// ---------------------------------------------------------------------------

/// Whisper-fine divider / scroll track stroke width.
pub const STROKE_HAIRLINE: f32 = 1.4;
/// Standard vector icon & neutral tick stroke width.
pub const STROKE_STANDARD: f32 = 2.0;
/// Scroll filament active thumb stroke width.
pub const STROKE_SCROLL_THUMB: f32 = 2.7;
/// Resting slider track stroke width.
pub const STROKE_SLIDER_TRACK: f32 = 3.0;
/// Toggle track stroke width.
pub const STROKE_TOGGLE_TRACK: f32 = 3.4;
/// Resting slider active fill stroke width.
pub const STROKE_SLIDER_FILL: f32 = 3.5;

/// Resting slider knob radius.
pub const RADIUS_SLIDER_KNOB: f32 = 5.5;
/// Toggle switch thumb disc radius.
pub const RADIUS_TOGGLE_KNOB: f32 = 8.2;
/// Top-bar status indicator dot radius.
pub const RADIUS_STATUS_DOT: f32 = 5.5;
/// Sub-screen compact status dot radius.
pub const RADIUS_SUB_STATUS_DOT: f32 = 5.3;
/// Device horizon pagination capsule height.
pub const DEVICE_DOT_HEIGHT: f32 = 6.2;

/// Volume HUD v2 Macro Right Crescent arc thickness (`20 px`, 2.5x dash-readable scale).
pub const VOL_ARC_THICK: f32 = 20.0;
/// Volume HUD perceptual audio taper exponent (`v^0.68`, strictly monotonic `0 -> 0`, `1 -> 1`).
pub const VOL_TAPER_EXP: f32 = 0.68;
/// Volume HUD v2 floating stream glyph size (`56 px`).
pub const VOL_ICON_SIZE: f32 = 56.0;

/// TN-LVDS automotive readability floor for secondary / safety-inhibited typography (`0.62`).
pub const ALPHA_SECONDARY_MIN: f32 = 0.62;
/// Inline-expanded row neighbor dim scalar (`0.24` while a Settings phone row is expanded).
pub const ALPHA_NEIGHBOR_DIM: f32 = 0.24;

// ---------------------------------------------------------------------------
// 4. Kodo Obsidian & Accent Color Palette (linear sRGB 0.0..=1.0)
// ---------------------------------------------------------------------------

/// Pure white (`#FFFFFF`) — primary focused typography & active controls.
pub const RGB_WHITE: [f32; 3] = [1.0, 1.0, 1.0];
/// Pure obsidian black (`#000000`) — shadow / scrim base.
pub const RGB_BLACK: [f32; 3] = [0.0, 0.0, 0.0];
/// Deep obsidian cushion (`#04080F`) — native dark Volume HUD backing cushion.
pub const RGB_OBSIDIAN_CUSHION: [f32; 3] = [0.0157, 0.0314, 0.0588];
/// Unfocused Settings row label (`#E8F0F8`).
pub const RGB_TEXT_ROW: [f32; 3] = [0.910, 0.941, 0.973];
/// Bright secondary body text (`#E6ECF4`).
pub const RGB_TEXT_BODY: [f32; 3] = [0.900, 0.925, 0.955];
/// Light slate caption (`#E2E8F0`).
pub const RGB_SLATE_LIGHT: [f32; 3] = [0.886, 0.910, 0.941];
/// Secondary subtitle & overlay context (`#D5DEE9`).
pub const RGB_TEXT_SUB: [f32; 3] = [0.835, 0.871, 0.914];
/// Top-bar date & FM/USB telemetry badge (`#D2DCE8`).
pub const RGB_TOPBAR_META: [f32; 3] = [0.824, 0.863, 0.910];
/// Cool silver track / unfocused toggle (`#CCD8E5`).
pub const RGB_SILVER_COOL: [f32; 3] = [0.800, 0.847, 0.898];
/// Muted unit / metadata text (`#C8D4E2`).
pub const RGB_TEXT_MUTED: [f32; 3] = [0.784, 0.831, 0.886];
/// Quiet hint / sub-horizon caption (`#ADBDD1`).
pub const RGB_TEXT_HINT: [f32; 3] = [0.680, 0.740, 0.820];
/// Disconnected status dot slate (`#6B778B`).
pub const RGB_DOT_OFFLINE: [f32; 3] = [0.420, 0.468, 0.545];
/// Disconnected top-bar Wi-Fi icon slate (`#A3B3C8`).
pub const RGB_WIFI_OFFLINE: [f32; 3] = [0.640, 0.700, 0.785];
/// Connected top-bar Wi-Fi icon (`#F1F5F9`).
pub const RGB_WIFI_ONLINE: [f32; 3] = [0.945, 0.961, 0.976];
/// Cool ice-white scroll filament & focus beam (`#F2FAFF`).
pub const RGB_FILAMENT_ICE: [f32; 3] = [0.95, 0.98, 1.0];

/// Sapphire-ice cyan (`#7DD3FC`) — interactive Nav / Pair Phone / disclosure chevrons.
pub const RGB_ICE_CYAN: [f32; 3] = [0.490, 0.827, 0.988];
/// Emerald-mint (`#6EE7B7`) — connected phone / Call accent / Pair Again CTA.
pub const RGB_MINT_CONNECTED: [f32; 3] = [0.431, 0.906, 0.718];
/// Soft mint glow (`#A7F3D0`) — Connecting… / call timer / active pairing pulse.
pub const RGB_MINT_GLOW: [f32; 3] = [0.655, 0.953, 0.816];
/// Bright mint highlight (`#D1FAE5`) — inline active slider / cycle adjust value.
pub const RGB_MINT_BRIGHT: [f32; 3] = [0.820, 0.980, 0.898];
/// Live emerald (`#22C55E`) — active CarPlay / active call indicator dot.
pub const RGB_EMERALD_DOT: [f32; 3] = [0.133, 0.773, 0.369];
/// Connected standby emerald (`#86EFAC`).
pub const RGB_EMERALD_LIVE: [f32; 3] = [0.525, 0.937, 0.675];
/// Warm amber (`#FDE68A`) — Retry CarPlay / caution highlight.
pub const RGB_AMBER_WARM: [f32; 3] = [0.992, 0.902, 0.541];
/// Amber focus (`#F59E0B`) — fault dot / Forget phone inline action.
pub const RGB_AMBER_FOCUS: [f32; 3] = [0.961, 0.620, 0.043];
/// Crimson danger (`#F87171`) — destructive uninstall / clear-pairings action.
pub const RGB_CRIMSON_DANGER: [f32; 3] = [0.973, 0.443, 0.443];

/// Volume HUD Night Smoked Quiescent Slate mute (`#94A3B8`).
/// Never use red for benign/reversible states like Mute (red = critical fault only).
pub const COLOR_SLATE_MUTE_NIGHT: [f32; 3] = [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0];
/// Volume HUD Daylight Pearl Quiescent Slate mute (`#64748B`).
/// Never use red for benign/reversible states like Mute (red = critical fault only).
pub const COLOR_SLATE_MUTE_DAY: [f32; 3] = [100.0 / 255.0, 116.0 / 255.0, 139.0 / 255.0];
/// Volume HUD Daylight Pearl architectural satin ink (`#0F172A`).
pub const RGB_PEARL_INK: [f32; 3] = [15.0 / 255.0, 23.0 / 255.0, 42.0 / 255.0];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_iso_15008_font_tokens_respect_22px_floor_and_monotonic_scale() {
        let scale = [
            FONT_FLOOR,
            FONT_MICRO,
            FONT_CAPTION,
            FONT_BODY,
            FONT_BODY_LG,
            FONT_ACTION,
            FONT_SUBHEAD,
            FONT_ROW_TITLE,
            FONT_CTA,
            FONT_HEADING,
            FONT_TITLE,
            FONT_OVERLAY_HERO,
            FONT_CONFIRM_TITLE,
            FONT_HERO_PAIR,
            FONT_HOME_HERO,
        ];
        for (i, &sz) in scale.iter().enumerate() {
            assert!(
                sz >= FONT_FLOOR,
                "font token #{i} ({sz}px) violates ISO 15008 >= {FONT_FLOOR}px floor"
            );
            if i > 0 {
                assert!(
                    sz >= scale[i - 1],
                    "font token scale must be monotonically non-decreasing"
                );
            }
        }
        assert_eq!(rgba(RGB_WHITE, 0.5), [1.0, 1.0, 1.0, 0.5]);
    }
}
