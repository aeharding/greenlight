//! PASS 8 / 8a / 8b: Unified Top Bar, Volume Veil, and Focus Confirmation overlays.

use core::fmt::Write;
use std::f32::consts::PI;

use super::geometry::{concept7_motion, concept7_night_accent, smoothstep};
use super::telltales::{
    RGB_WARN_CRIT_SPINE, RGB_WARN_CRIT_TEXT, push_telltale_icon, warning_severity_palette,
};
use super::{KodoRenderer, ORTHO_800X480, day_mix, format_mm_ss};
use crate::SCREEN_H;
use crate::layout::{
    FM_TAB_TEXT_X, HOME_STATUS_DOT_X, HOME_WIFI_X, SUB_STATUS_DOT_OFFSET_X, SUB_WIFI_MAX_X,
    USB_TAB_TEXT_X, VEHICLE_TAB_BEAM_Y, VEHICLE_TAB_Y, VOL_VEIL_SCISSOR_W, VOL_VEIL_SCISSOR_X,
    confirm_action_y, vehicle_tab_x_for,
};
use crate::msdf::{FontWeight, TextAlign, TextBatcher};
use crate::renderer::gl::*;
use crate::state::{
    AudioSource, CarPlayLinkStatus, ConfirmKind, KodoEngine, KodoFrameState, LifecycleOpKind,
    LifecycleOpState, NavRoute, Screen, UsbKeyKind, UsbOsBundleUi, VOL_ARC_CX, VOL_ARC_CY,
    VOL_ARC_HALF_ANGLE, VOL_ARC_RADIUS, VehicleSettingsGroup, VehicleTab, VehicleZone,
    format_ssp_passkey, perceptual_volume_taper,
};
use crate::tokens::{
    CONFIRM_ACTION_Y, CONFIRM_B3_ACTION_MAX_W, CONFIRM_B3_ACTION_TEXT_X, CONFIRM_B3_AURA_CX,
    CONFIRM_B3_BEAM_CX, CONFIRM_B3_BEAM_OFFSET_Y, CONFIRM_B3_DIVIDER_SPAN, CONFIRM_B3_DIVIDER_X,
    CONFIRM_B3_LEFT_MAX_W, CONFIRM_B3_LEFT_X, CONFIRM_B3_META_Y, CONFIRM_B3_TITLE_Y,
    EDGE_MARGIN_RIGHT_X, FONT_ACTION, FONT_BODY, FONT_BODY_LG, FONT_CAPTION, FONT_CONFIRM_TITLE,
    FONT_CTA, FONT_HEADING, FONT_MICRO, FONT_OVERLAY_HERO, HINGE_HOME_Y, OVERLAY_HERO_Y,
    RADIUS_STATUS_DOT, RADIUS_SUB_STATUS_DOT, RGB_AMBER_FOCUS, RGB_CRIMSON_DANGER, RGB_DOT_OFFLINE,
    RGB_EMERALD_DOT, RGB_MINT_GLOW, RGB_TEXT_HINT, RGB_TEXT_SUB, RGB_TOPBAR_META, RGB_WHITE,
    RGB_WIFI_OFFLINE, RGB_WIFI_ONLINE, SCREEN_CENTER_X, STROKE_HAIRLINE, STROKE_STANDARD,
    TOP_BAR_Y, rgba,
};

/// Action button label for the third (`can_install == true`) row on [`ConfirmKind::UsbOsBundlePrompt`].
///
/// Returns `"Upgrade"` when upgrading an already-installed Greenlight system with a Greenlight USB
/// bundle, and `"Install"` on Live-USB Try first-time installs or when installing a different OS.
#[inline]
pub(crate) fn usb_bundle_install_action_label(
    bundle: &UsbOsBundleUi,
    live_usb_try: bool,
) -> &'static str {
    if !live_usb_try
        && bundle
            .name
            .as_str()
            .trim()
            .eq_ignore_ascii_case("Greenlight")
    {
        "Upgrade"
    } else {
        "Install"
    }
}

/// Pure Z-depth orthographic 800x480 projection scaled cleanly around screen center `(400, 240)`
/// (zero horizontal `translateX` drift, bit-exact match with `ORTHO_800X480` at `scale == 1.0`).
#[inline]
fn scaled_ortho_800x480(scale: f32) -> [f32; 16] {
    [
        (2.0 * scale) / 800.0,
        0.0,
        0.0,
        0.0,
        0.0,
        (-2.0 * scale) / 480.0,
        0.0,
        0.0,
        0.0,
        0.0,
        -1.0,
        0.0,
        -scale,
        scale,
        0.0,
        1.0,
    ]
}

impl KodoRenderer {
    /// PASS 8b: Unclipped B3 Spatial-Split Kodo Focus Confirmation & USB Overlay (`#28`, `#29`).
    ///
    /// Background Kawase blur + calibrated radial dark obsidian scrim (`0.58` center -> `0.85` edge,
    /// `1.00 -> 1.09` backdrop Z-zoom) are composited in Pass 3 (`COMPOSITE_FRAG`, `GL_BLEND` OFF ->
    /// zero extra full-screen blended pass on Vivante GC2000!).
    /// - Pure Z-depth optical zoom (`0.91 -> 1.00` inhale, `1.00 -> 0.91` exhale, ZERO horizontal slide).
    /// - Left column (`x=56..376`): crisp open-space title + subtle `23 px` metadata line (zero boxes/arcs).
    /// - Divider (`x=412`, `y=128..352`): tapered vertical hairline unsheathing from center (`scaleY 0 -> 1`).
    /// - Right column (`x=469..744`, `78 px` pitch): unclipped open-space Kodo Luminous Beam
    ///   (`push_gaussian_aura` + `push_tapered_h_beam` matching `settings.rs`, >= 30 px clear of
    ///   the vertical divider) with velocity-reactive aura stretch + beam taper gliding behind
    ///   continuous proximity-morphed rows (`25 -> 29 px`, `0.62 -> 1.0` alpha, zero X-shift) —
    ///   neutral ice-white by default, crossfading calmly to crimson ONLY on destructive focus.
    ///
    /// Preempted unconditionally at 0 ms by FMVSS 111 Reverse!
    pub(super) fn draw_confirm_overlay(&mut self, f: &KodoFrameState, day_boost: f32) {
        let Some(kind) = f.confirm_active.or(f.confirm_visual) else {
            return;
        };
        let aw = f.confirm_w.clamp(0.0, 1.0);
        if aw <= 0.01 {
            return;
        }
        let fg_t = smoothstep(0.10, 0.96, aw);
        let div_t = smoothstep(0.12, 0.88, aw);
        let light_t = smoothstep(0.24, 1.0, aw);
        let fg_scale = 0.91 + 0.09 * fg_t;
        let ortho_z = scaled_ortho_800x480(fg_scale);
        let a = fg_t;
        if a <= 0.005 && div_t <= 0.005 {
            return;
        }

        self.ribbons.clear();
        self.text.clear();

        let action_count = kind.action_count();
        let focus_y = f.confirm_focus_y;
        let speed = (f.confirm_focus_vel.abs() / 900.0).min(1.0);
        let danger_t = f.confirm_danger.clamp(0.0, 1.0);

        // 1. Full-canvas UNCLIPPED Kodo Luminous Beam (velocity-reactive, >= 30 px clear of x=412 divider!)
        if light_t > 0.005 {
            let aura_rgb = [
                0.902 + (0.973 - 0.902) * danger_t,
                0.949 + (0.443 - 0.949) * danger_t,
                1.000 + (0.443 - 1.000) * danger_t,
            ];
            let aura_rx = 78.0 * (1.0 - speed * 0.08) * (0.75 + 0.25 * light_t);
            let aura_ry = 34.0 * (1.0 + speed * 0.24);
            let aura_alpha = (0.17 + 0.05 * danger_t) * light_t * day_boost;
            self.ribbons.push_gaussian_aura(
                CONFIRM_B3_AURA_CX,
                focus_y,
                aura_rx,
                aura_ry,
                [aura_rgb[0], aura_rgb[1], aura_rgb[2], aura_alpha.min(1.0)],
            );

            let beam_rgb = [
                0.941 + (0.973 - 0.941) * danger_t,
                0.969 + (0.443 - 0.969) * danger_t,
                1.000 + (0.443 - 1.000) * danger_t,
            ];
            let beam_y = focus_y + CONFIRM_B3_BEAM_OFFSET_Y;
            let beam_scale_x = (1.0 - speed * 0.16) * (0.50 + 0.50 * light_t);
            let beam_vis = (1.0 - speed * 0.28) * light_t;
            // Soft ambient beam halo + crisp 1.4 px tapered horizontal core (matches settings.rs!)
            self.ribbons.push_tapered_h_beam(
                CONFIRM_B3_BEAM_CX,
                beam_y,
                62.0 * beam_scale_x,
                1.45,
                7.0,
                0.45,
                [
                    beam_rgb[0],
                    beam_rgb[1],
                    beam_rgb[2],
                    ((0.30 + 0.06 * danger_t) * beam_vis * day_boost).min(1.0),
                ],
                24,
            );
            self.ribbons.push_tapered_h_beam(
                CONFIRM_B3_BEAM_CX,
                beam_y,
                58.0 * beam_scale_x,
                1.35,
                4.6,
                1.25,
                [
                    beam_rgb[0],
                    beam_rgb[1],
                    beam_rgb[2],
                    ((0.82 + 0.06 * danger_t) * beam_vis * day_boost).min(1.0),
                ],
                24,
            );
        }

        // 2. Whisper-fine tapered vertical spatial divider unsheathing from center (`scaleY 0 -> 1`)
        let is_critical_warning = matches!(kind, ConfirmKind::CriticalWarning { .. });
        let div_span = if is_critical_warning {
            112.0 * div_t
        } else {
            CONFIRM_B3_DIVIDER_SPAN * div_t
        };
        if div_t > 0.02 && div_span > 1.0 {
            let div_col = if is_critical_warning {
                [0.988, 0.725, 0.725, (0.28 * div_t * day_boost).min(1.0)]
            } else {
                [0.941, 0.969, 1.0, (0.22 * div_t * day_boost).min(1.0)]
            };
            self.ribbons.push_tapered_v_beam(
                CONFIRM_B3_DIVIDER_X,
                240.0,
                div_span,
                1.65,
                1.8,
                1.60,
                div_col,
                20,
            );
        }

        // 3. Left column (x=56..376): crisp open-space title + subtle 23 px metadata line.
        // Fit long titles cleanly between `FONT_CONFIRM_TITLE` (40 px) and `FONT_HEADING` (32 px)
        // before falling back to ellipsis truncation (zero "Reboot to Stoc..." clipping!).
        let fit_title_px = |text: &TextBatcher, title: &str| -> f32 {
            let full_w = text.measure_width(title, FontWeight::Medium, FONT_CONFIRM_TITLE);
            if full_w <= CONFIRM_B3_LEFT_MAX_W {
                FONT_CONFIRM_TITLE
            } else {
                (FONT_CONFIRM_TITLE * (CONFIRM_B3_LEFT_MAX_W / full_w))
                    .floor()
                    .clamp(FONT_HEADING, FONT_CONFIRM_TITLE)
            }
        };
        let meta_col = [0.808, 0.855, 0.918, 0.70 * a];
        match kind {
            ConfirmKind::UsbOsBundlePrompt { bundle } => {
                let title_px = fit_title_px(&self.text, bundle.name.as_str());
                self.text.push_truncated(
                    bundle.name.as_str(),
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y,
                    FontWeight::Medium,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.str_buf.clear();
                if bundle.version.is_empty() {
                    let _ = write!(self.str_buf, "USB");
                } else {
                    let _ = write!(self.str_buf, "{} · USB", bundle.version.as_str());
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::ClearPairings => {
                let title_px = fit_title_px(&self.text, "Clear Pairings?");
                self.text.push_truncated(
                    "Clear Pairings?",
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y,
                    FontWeight::Medium,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.text.push_truncated(
                    "Removes saved phones",
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::RebootToStock => {
                let (title, sub) = if f.lifecycle.live_usb_try {
                    ("Mazda Connect?", "Restarts into Mazda Connect")
                } else {
                    ("Reboot to Stock?", "One-time boot")
                };
                let title_px = fit_title_px(&self.text, title);
                self.text.push_truncated(
                    title,
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y,
                    FontWeight::Medium,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                let sub_max_w = CONFIRM_B3_LEFT_MAX_W + 16.0; // x=56..392 (20 px clear of x=412 divider)
                let sub_px = if self
                    .text
                    .measure_width(sub, FontWeight::Regular, FONT_CAPTION)
                    <= sub_max_w
                {
                    FONT_CAPTION
                } else {
                    FONT_MICRO
                };
                self.text.push_truncated(
                    sub,
                    sub_max_w,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y,
                    FontWeight::Regular,
                    sub_px,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::SspPasskey {
                passkey,
                device_name,
            } => {
                let formatted = format_ssp_passkey(passkey);
                self.text.push_truncated(
                    formatted.as_str(),
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y - 6.0,
                    FontWeight::Semibold,
                    56.0,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.str_buf.clear();
                if device_name.is_empty() {
                    let _ = write!(self.str_buf, "Bluetooth Pairing");
                } else {
                    let _ = write!(self.str_buf, "Pair · {}", device_name.as_str());
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y + 8.0,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::UsbKeyPrompt {
                kind: usb_kind,
                version,
            } => {
                let title_px = fit_title_px(&self.text, "Greenlight");
                self.text.push_truncated(
                    "Greenlight",
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y,
                    FontWeight::Medium,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.str_buf.clear();
                match usb_kind {
                    UsbKeyKind::Update if !version.is_empty() => {
                        let _ = write!(self.str_buf, "{} · USB Key", version.as_str());
                    }
                    UsbKeyKind::Update => {
                        let _ = write!(self.str_buf, "Update · USB Key");
                    }
                    UsbKeyKind::Reinstall => {
                        let _ = write!(self.str_buf, "Already up to date · USB");
                    }
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::UsbUpdateConfirm {
                kind: usb_kind,
                version,
            } => {
                let title = match usb_kind {
                    UsbKeyKind::Update => "Update Greenlight?",
                    UsbKeyKind::Reinstall => "Reinstall?",
                };
                let title_px = fit_title_px(&self.text, title);
                self.text.push_truncated(
                    title,
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y,
                    FontWeight::Medium,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.str_buf.clear();
                if usb_kind == UsbKeyKind::Update && !version.is_empty() {
                    let _ = write!(self.str_buf, "{} · Keep ignition on", version.as_str());
                } else {
                    let _ = write!(self.str_buf, "Keep ignition on");
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::MaintenanceReset { title, detail, .. } => {
                let title_px = fit_title_px(&self.text, title);
                self.text.push_truncated(
                    title,
                    CONFIRM_B3_LEFT_MAX_W,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_TITLE_Y,
                    FontWeight::Medium,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.text.push_wrapped(
                    detail,
                    CONFIRM_B3_LEFT_MAX_W + 16.0,
                    2,
                    28.0,
                    CONFIRM_B3_LEFT_X,
                    CONFIRM_B3_META_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Left,
                    meta_col,
                );
            }
            ConfirmKind::CriticalWarning { id } => {
                let spec = id.spec();
                // Subtle crimson atmospheric whisper + icon halo on left column (zero boxes!)
                self.ribbons.push_radial_glow(
                    168.0,
                    224.0,
                    210.0,
                    0.024,
                    rgba(RGB_WARN_CRIT_SPINE, (0.11 * a * day_boost).min(1.0)),
                );
                self.ribbons.push_radial_glow(
                    78.0,
                    152.0,
                    36.0,
                    0.09,
                    rgba(RGB_WARN_CRIT_SPINE, (0.28 * a * day_boost).min(1.0)),
                );
                push_telltale_icon(
                    &mut self.ribbons,
                    spec.icon,
                    78.0,
                    152.0,
                    36.0,
                    2.3,
                    rgba(RGB_WARN_CRIT_SPINE, a),
                );
                self.text.push_truncated(
                    spec.eyebrow,
                    276.0,
                    110.0,
                    153.0,
                    FontWeight::Semibold,
                    18.0,
                    TextAlign::Left,
                    rgba(RGB_WARN_CRIT_SPINE, a),
                );
                let left_max_w = CONFIRM_B3_LEFT_MAX_W + 12.0; // x=56..388 (24 px clear of divider)
                let title_w = self
                    .text
                    .measure_width(spec.title, FontWeight::Semibold, 26.0);
                let title_px = if title_w <= left_max_w {
                    26.0
                } else {
                    (26.0 * (left_max_w / title_w)).floor().clamp(22.0, 26.0)
                };
                self.text.push_truncated(
                    spec.title,
                    left_max_w,
                    CONFIRM_B3_LEFT_X,
                    206.0,
                    FontWeight::Semibold,
                    title_px,
                    TextAlign::Left,
                    rgba(RGB_WHITE, a),
                );
                self.text.push_wrapped(
                    spec.action,
                    left_max_w,
                    2,
                    30.0,
                    CONFIRM_B3_LEFT_X,
                    250.0,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Left,
                    rgba(RGB_WARN_CRIT_TEXT, 0.92 * a),
                );
                self.text.push_truncated(
                    "Saved in Maintenance › Warnings",
                    left_max_w,
                    CONFIRM_B3_LEFT_X,
                    330.0,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Left,
                    [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.76 * a],
                );
            }
        }

        // 4. Right column (x=469..744): spacious 78 px vertical rotary rows (29 px Med / 25 px Reg)
        let labels: [&str; 3] = match kind {
            ConfirmKind::UsbOsBundlePrompt { bundle } if bundle.can_install => [
                "Cancel",
                "Try",
                usb_bundle_install_action_label(&bundle, f.lifecycle.live_usb_try),
            ],
            ConfirmKind::UsbOsBundlePrompt { .. } => ["Cancel", "Try", ""],
            ConfirmKind::ClearPairings => ["Cancel", "Clear All", ""],
            ConfirmKind::RebootToStock if f.lifecycle.live_usb_try => ["Cancel", "Restart", ""],
            ConfirmKind::RebootToStock => ["Cancel", "Reboot", ""],
            ConfirmKind::SspPasskey { .. } => ["Cancel", "Pair", ""],
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            } => ["Not Now", "Update", ""],
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => ["Dismiss", "System", ""],
            ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Update,
                ..
            } => ["Cancel", "Update", ""],
            ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Reinstall,
                ..
            } => ["Cancel", "Reinstall", ""],
            ConfirmKind::MaintenanceReset { .. } => ["Cancel", "Reset", ""],
            ConfirmKind::CriticalWarning { .. } => ["OK", "Details", ""],
        };

        // Continuous Gaussian proximity morph (`25 -> 29 px`, `0.62 -> 1.0` alpha, ZERO X-shift!)
        for idx in 0..action_count {
            let label = labels[idx as usize];
            let y = confirm_action_y(action_count, idx);
            let dist = (y - focus_y).abs();
            let prox = (-(dist * dist) / (2.0 * 34.0 * 34.0)).exp();
            let sz = FONT_BODY_LG + (FONT_CTA - FONT_BODY_LG) * prox;
            let weight = if prox > 0.55 {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            };
            let is_danger = kind.is_destructive_action(idx);
            let col = if is_danger {
                [
                    0.855 + (0.988 - 0.855) * prox,
                    0.894 + (0.647 - 0.894) * prox,
                    0.941 + (0.647 - 0.941) * prox,
                    (0.62 + (1.0 - 0.62) * prox) * a,
                ]
            } else {
                [
                    0.855 + (1.0 - 0.855) * prox,
                    0.894 + (1.0 - 0.894) * prox,
                    0.941 + (1.0 - 0.941) * prox,
                    (0.62 + (1.0 - 0.62) * prox) * a,
                ]
            };
            self.text.push_truncated(
                label,
                CONFIRM_B3_ACTION_MAX_W,
                CONFIRM_B3_ACTION_TEXT_X,
                y,
                weight,
                sz,
                TextAlign::Left,
                col,
            );
        }

        self.flush_ribbons(&ortho_z, false);
        self.flush_text(&ortho_z, false);
    }

    /// PASS 8c: Pure-Obsidian (`#000000`) Step-3 Lifecycle Progress / Complete / Failed screen (#55).
    /// Reuses existing RibbonBatcher + MsdfTextBatcher (0 new GLSL shaders, 0 FBOs, 0 allocs).
    pub(super) fn draw_lifecycle_op_overlay(&mut self, f: &KodoFrameState, day_boost: f32) {
        self.ribbons.clear();
        self.text.clear();

        match f.lifecycle_op_visible {
            LifecycleOpState::Idle => return,
            LifecycleOpState::InProgress { op, progress_pct } => {
                let (ctx, hero, sub, rgb) = match op {
                    LifecycleOpKind::BootOptions => (
                        "Boot Options",
                        "Opening Boot Options…",
                        "Starting Mazda Boot Menu…",
                        [0.52, 0.88, 0.96],
                    ),
                    LifecycleOpKind::Uninstall => (
                        "Restore Factory",
                        "Restoring Factory Mazda…",
                        "Do not turn off ignition",
                        RGB_CRIMSON_DANGER,
                    ),
                    LifecycleOpKind::UsbUpdate => (
                        "System Update",
                        "Upgrading Greenlight…",
                        "Do not turn off ignition or remove USB",
                        [0.52, 0.88, 0.96],
                    ),
                    LifecycleOpKind::RebootToStock if f.lifecycle.live_usb_try => (
                        "Mazda Connect",
                        "Returning to Mazda Connect…",
                        "Starting Mazda Connect…",
                        [0.98, 0.84, 0.56],
                    ),
                    LifecycleOpKind::RebootToStock => (
                        "Dual-Boot  ·  Stock Mazda",
                        "Rebooting to Stock Mazda…",
                        "One-time boot  ·  Next ignition returns to Greenlight",
                        [0.98, 0.84, 0.56],
                    ),
                };

                self.text.push_text(
                    ctx,
                    SCREEN_CENTER_X,
                    116.0,
                    FontWeight::Regular,
                    FONT_BODY,
                    TextAlign::Center,
                    rgba(RGB_TEXT_SUB, 1.0),
                );
                self.text.push_text(
                    hero,
                    SCREEN_CENTER_X,
                    OVERLAY_HERO_Y,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                    TextAlign::Center,
                    rgba(RGB_WHITE, 1.0),
                );

                if let Some(pct) = progress_pct {
                    let frac = (pct.min(100) as f32) / 100.0;
                    // Determinate silk progress track at y=266 spanning x=180..620 (440 px)
                    self.ribbons.push_segment(
                        180.0,
                        HINGE_HOME_Y,
                        620.0,
                        HINGE_HOME_Y,
                        STROKE_STANDARD,
                        rgba(rgb, 0.22),
                        true,
                    );
                    if frac > 0.005 {
                        let tip_x = 180.0 + 440.0 * frac;
                        self.ribbons.push_segment(
                            180.0,
                            HINGE_HOME_Y,
                            tip_x,
                            HINGE_HOME_Y,
                            2.8,
                            rgba(rgb, (0.96 * day_boost).min(1.0)),
                            true,
                        );
                        self.ribbons.push_disc(
                            tip_x,
                            HINGE_HOME_Y,
                            9.0,
                            rgba(rgb, (0.24 * day_boost).min(1.0)),
                        );
                        self.ribbons.push_disc(
                            tip_x,
                            HINGE_HOME_Y,
                            4.8,
                            [1.0, 0.92, 0.92, (0.96 * day_boost).min(1.0)],
                        );
                    }
                } else {
                    // Calm indeterminate warm-coral/cyan/amber silk shimmer along y=266
                    self.ribbons.push_woven_silk_wave(
                        HINGE_HOME_Y,
                        SCREEN_CENTER_X,
                        0.24,
                        f.time_s,
                        rgb,
                        STROKE_STANDARD,
                        (0.78 * day_boost).min(1.0),
                    );
                }

                self.text.push_truncated(
                    sub,
                    720.0,
                    SCREEN_CENTER_X,
                    312.0,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Center,
                    rgba(RGB_TEXT_HINT, 1.0),
                );
            }
            LifecycleOpState::Complete { op } => {
                let (ctx, hero, sub) = match op {
                    LifecycleOpKind::BootOptions => (
                        "Boot Options",
                        "Boot Options Ready",
                        "Restarting into Boot Menu…",
                    ),
                    LifecycleOpKind::Uninstall => (
                        "Restore Factory",
                        "Factory Mazda Restored",
                        "Restarting Mazda Connect…",
                    ),
                    LifecycleOpKind::UsbUpdate => (
                        "System Update",
                        "Greenlight Updated",
                        "Restarting Greenlight…",
                    ),
                    LifecycleOpKind::RebootToStock if f.lifecycle.live_usb_try => {
                        ("Mazda Connect", "Restarting", "Starting Mazda Connect…")
                    }
                    LifecycleOpKind::RebootToStock => (
                        "Dual-Boot  ·  Stock Mazda",
                        "Switching to Stock Mazda",
                        "Restarting Mazda Connect…",
                    ),
                };

                self.text.push_text(
                    ctx,
                    SCREEN_CENTER_X,
                    116.0,
                    FontWeight::Regular,
                    FONT_BODY,
                    TextAlign::Center,
                    rgba(RGB_TEXT_SUB, 1.0),
                );
                self.text.push_text(
                    hero,
                    SCREEN_CENTER_X,
                    OVERLAY_HERO_Y,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                    TextAlign::Center,
                    rgba(RGB_WHITE, 1.0),
                );
                self.ribbons.push_tinted_curved_horizon(
                    HINGE_HOME_Y,
                    19.0,
                    [0.64, 0.96, 0.82],
                    None,
                    1.0,
                    day_boost,
                );
                self.text.push_text(
                    sub,
                    SCREEN_CENTER_X,
                    312.0,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Center,
                    rgba(RGB_TEXT_HINT, 1.0),
                );
            }
            LifecycleOpState::Failed { op, reason, detail } => {
                let ctx = match op {
                    LifecycleOpKind::BootOptions => "Boot Options Canceled",
                    LifecycleOpKind::Uninstall => "Restore Canceled",
                    LifecycleOpKind::UsbUpdate => "Update Canceled",
                    LifecycleOpKind::RebootToStock if f.lifecycle.live_usb_try => {
                        "Restart Canceled"
                    }
                    LifecycleOpKind::RebootToStock => "Reboot Canceled",
                };
                let sub = if !detail.is_empty() {
                    detail.as_str()
                } else if let Some(r) = reason {
                    r.failed_subtext()
                } else {
                    "Safety check tripped  ·  Try again when parked"
                };

                self.text.push_text(
                    ctx,
                    SCREEN_CENTER_X,
                    116.0,
                    FontWeight::Regular,
                    FONT_BODY,
                    TextAlign::Center,
                    rgba(RGB_TEXT_SUB, 1.0),
                );
                self.text.push_text(
                    "Greenlight Unchanged",
                    SCREEN_CENTER_X,
                    OVERLAY_HERO_Y,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                    TextAlign::Center,
                    rgba(RGB_WHITE, 1.0),
                );
                self.ribbons.push_tinted_curved_horizon(
                    HINGE_HOME_Y,
                    19.0,
                    [0.98, 0.84, 0.56],
                    None,
                    1.0,
                    day_boost,
                );
                self.text.push_truncated(
                    sub,
                    720.0,
                    SCREEN_CENTER_X,
                    312.0,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Center,
                    rgba(RGB_TEXT_HINT, 1.0),
                );

                // Single centered action [Done] at (400, 388)
                self.ribbons.push_gaussian_aura(
                    SCREEN_CENTER_X,
                    390.0,
                    88.0,
                    36.0,
                    [0.95, 0.97, 1.0, 0.14],
                );
                self.ribbons.push_tapered_h_beam(
                    SCREEN_CENTER_X,
                    416.0,
                    70.0,
                    STROKE_HAIRLINE,
                    4.6,
                    1.25,
                    [0.95, 0.97, 1.0, (0.86 * day_boost).min(1.0)],
                    28,
                );
                self.text.push_text(
                    "Done",
                    SCREEN_CENTER_X,
                    CONFIRM_ACTION_Y,
                    FontWeight::Medium,
                    FONT_CTA,
                    TextAlign::Center,
                    rgba(RGB_WHITE, 1.0),
                );
            }
        }

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
    }

    pub(super) fn draw_top_bar(&mut self, engine: &KodoEngine, f: &KodoFrameState, wake_text: f32) {
        let vis = wake_text * (1.0 - f.cp_w);
        if vis < 0.02 {
            return;
        }
        let hw = f.screen_w[0].clamp(0.0, 1.0);
        let sw = f.screen_w[1].clamp(0.0, 1.0);
        let fw = f.screen_w[2].clamp(0.0, 1.0);
        let mw = f.maps_w.clamp(0.0, 1.0);
        let vw = f.vehicle_w.clamp(0.0, 1.0);
        let stw = f.standby_w.clamp(0.0, 1.0);
        let sub_w = (sw + fw + mw + vw + stw).min(1.0);
        let sub_non_standby_w = (sw + fw + mw + vw).min(1.0);

        self.ribbons.clear();
        self.text.clear();

        // 1. Rock-steady top-right clock (calm horizon anchor; cleanly omitted if time() < 2020-01-01!)
        let mut clock_rendered_w = 0.0f32;
        if f.clock_valid {
            self.str_buf.clear();
            if f.is_24h {
                let _ = write!(self.str_buf, "{:02}:{:02}", f.clock_hour_24, f.clock_min);
            } else {
                let hr12 = match f.clock_hour_24 % 12 {
                    0 => 12,
                    h => h,
                };
                let _ = write!(self.str_buf, "{}:{:02}", hr12, f.clock_min);
            }
            let dive_trim = f.dive_s.clamp(0.0, 1.0) * 2.0 * hw;
            let clk_size = (FONT_ACTION + hw * 4.0 - dive_trim).round();
            clock_rendered_w =
                self.text
                    .measure_width(self.str_buf.as_str(), FontWeight::Medium, clk_size);
            self.text.push_text(
                self.str_buf.as_str(),
                EDGE_MARGIN_RIGHT_X,
                TOP_BAR_Y,
                FontWeight::Medium,
                clk_size,
                TextAlign::Right,
                rgba(RGB_WHITE, (0.95 + hw * 0.05) * vis),
            );
        }

        // 2. Home top-bar elements (CarPlay dot + Wi-Fi + real date/temp).
        //    Cleanly fades out as `dive_s` drops into the Spatial Device / Pairing Horizon so ONLY
        //    the quiet top-center `"⌃ CarPlay"` breadcrumb and rock-steady top-right clock remain!
        let home_top_a = hw * (1.0 - smoothstep(0.0, 0.55, f.dive_s));
        if home_top_a > 0.02 {
            let a = vis * home_top_a;
            let breath = 0.5 + 0.5 * (f.time_s * 1.8).sin();
            if f.carplay_live {
                self.ribbons.push_disc(
                    HOME_STATUS_DOT_X,
                    TOP_BAR_Y,
                    11.0 + 1.7 * breath,
                    rgba(RGB_EMERALD_DOT, (0.16 + 0.14 * breath) * a),
                );
                self.ribbons.push_disc(
                    HOME_STATUS_DOT_X,
                    TOP_BAR_Y,
                    RADIUS_STATUS_DOT,
                    rgba(RGB_EMERALD_DOT, a),
                );
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                // Gentle breathing mint whisper while awaiting First IDR (NEVER solid emerald, #43)
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                self.ribbons.push_disc(
                    HOME_STATUS_DOT_X,
                    TOP_BAR_Y,
                    RADIUS_STATUS_DOT,
                    rgba(RGB_MINT_GLOW, (0.52 + 0.36 * conn_breath) * a),
                );
            } else if f.carplay_status == CarPlayLinkStatus::Fault {
                // Calm amber (#F59E0B) indicator on radio / MFi fault (#28)
                self.ribbons
                    .push_disc(HOME_STATUS_DOT_X, TOP_BAR_Y, 5.8, rgba(RGB_AMBER_FOCUS, a));
            } else {
                self.ribbons.push_disc(
                    HOME_STATUS_DOT_X,
                    TOP_BAR_Y,
                    RADIUS_STATUS_DOT,
                    rgba(RGB_DOT_OFFLINE, a),
                );
            }
            let wifi_col = if f.carplay_live {
                rgba(RGB_WIFI_ONLINE, 0.94 * a)
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                rgba(RGB_MINT_GLOW, (0.64 + 0.24 * conn_breath) * a)
            } else {
                rgba(RGB_WIFI_OFFLINE, day_mix(0.56, 0.76, f.day_w) * a)
            };
            self.ribbons
                .push_wifi_icon(HOME_WIFI_X, TOP_BAR_Y, 1.16, wifi_col);

            // Real local date (when clock_valid) + CAN ambient temp (when present); NEVER hardcoded "SAT · DEC 5"!
            self.str_buf.clear();
            let has_date = f.clock_valid && !f.date_label.is_empty();
            match (has_date, f.outside_temp_f) {
                (true, Some(temp)) => {
                    let _ = write!(self.str_buf, "{}   ·   {temp}°F", f.date_label.as_str());
                }
                (true, None) => {
                    let _ = write!(self.str_buf, "{}", f.date_label.as_str());
                }
                (false, Some(temp)) => {
                    let _ = write!(self.str_buf, "{temp}°F");
                }
                (false, None) => {}
            }
            if !self.str_buf.as_str().is_empty() {
                let date_x = if f.clock_valid {
                    EDGE_MARGIN_RIGHT_X - clock_rendered_w - 22.0
                } else {
                    EDGE_MARGIN_RIGHT_X
                };
                self.text.push_text(
                    self.str_buf.as_str(),
                    date_x,
                    35.0,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Right,
                    rgba(RGB_TOPBAR_META, day_mix(0.76, 0.92, f.day_w) * a),
                );
            }
        }

        // 3. Sub-screen unified top-left `<` chevron (Settings, FM/USB, CarPlayStandby)
        if sub_w > 0.02 {
            let a = vis * sub_w;
            self.ribbons
                .push_back_chevron(rgba(RGB_WHITE, day_mix(0.88, 0.96, f.day_w) * a));
        }

        // 3b. Top-right CarPlay dot/Wi-Fi + optional active call timer (Settings & FM/USB)
        let sub_wifi_x = if f.clock_valid {
            (EDGE_MARGIN_RIGHT_X - clock_rendered_w - 28.0).min(SUB_WIFI_MAX_X)
        } else {
            750.0
        };
        let sub_dot_x = sub_wifi_x - SUB_STATUS_DOT_OFFSET_X;
        if sub_non_standby_w > 0.02 {
            let a = vis * sub_non_standby_w;
            let dot_col = if f.carplay_live {
                rgba(RGB_EMERALD_DOT, a)
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                rgba(RGB_MINT_GLOW, (0.52 + 0.36 * conn_breath) * a)
            } else if f.carplay_status == CarPlayLinkStatus::Fault {
                rgba(RGB_AMBER_FOCUS, a)
            } else {
                rgba(RGB_DOT_OFFLINE, a)
            };
            self.ribbons
                .push_disc(sub_dot_x, TOP_BAR_Y, RADIUS_SUB_STATUS_DOT, dot_col);
            let wifi_col = if f.carplay_live {
                rgba(RGB_WIFI_ONLINE, 0.92 * a)
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                rgba(RGB_MINT_GLOW, (0.64 + 0.24 * conn_breath) * a)
            } else {
                rgba(RGB_WIFI_OFFLINE, day_mix(0.56, 0.76, f.day_w) * a)
            };
            self.ribbons
                .push_wifi_icon(sub_wifi_x, TOP_BAR_Y, 1.10, wifi_col);

            // Quiet emerald active-call timer centered at (400, 34) when visiting FM/Settings mid-call
            // (suppressed while Vehicle single-row tabs occupy the center of the top bar).
            if let Some(call_secs) = f.active_call_secs
                && vw < 0.02
            {
                let breath = 0.5 + 0.5 * (f.time_s * 1.8).sin();
                format_mm_ss(&mut self.str_buf, call_secs as f32);
                let txt_w = self.text.measure_width(
                    self.str_buf.as_str(),
                    FontWeight::Medium,
                    FONT_CAPTION,
                );
                let total_w = 10.5 + 10.0 + txt_w;
                let left_x = SCREEN_CENTER_X - total_w * 0.5;
                let dot_x = left_x + 5.2;
                self.ribbons.push_disc(
                    dot_x,
                    TOP_BAR_Y,
                    9.8 + 1.6 * breath,
                    rgba(RGB_EMERALD_DOT, (0.16 + 0.14 * breath) * a),
                );
                self.ribbons
                    .push_disc(dot_x, TOP_BAR_Y, 5.2, rgba(RGB_EMERALD_DOT, a));
                self.text.push_text(
                    self.str_buf.as_str(),
                    left_x + 20.5,
                    TOP_BAR_Y,
                    FontWeight::Medium,
                    FONT_CAPTION,
                    TextAlign::Left,
                    rgba(RGB_MINT_GLOW, a),
                );
            }
        }

        // 3c. Wave 32B single flush-left `< <Group Name>` header for drilled-in Vehicle Settings sub-pages
        if sw > 0.02
            && let NavRoute::SettingsGroup(raw) = f.nav_route
            && let Some(group) = VehicleSettingsGroup::from_u8(raw)
        {
            let a = vis * sw;
            let max_w = if f.active_call_secs.is_some() {
                246.0
            } else {
                (sub_dot_x - FM_TAB_TEXT_X - 20.0).max(240.0)
            };
            self.text.push_truncated(
                group.title(),
                max_w,
                FM_TAB_TEXT_X,
                TOP_BAR_Y,
                FontWeight::Medium,
                FONT_BODY_LG,
                TextAlign::Left,
                rgba(RGB_WHITE, a),
            );
        }

        // 4. FM / USB source switch header
        if fw > 0.02 {
            let a = vis * fw;
            let is_usb = f.audio_source == AudioSource::Usb;
            let dim_src = day_mix(0.54, 0.72, f.day_w);
            self.text.push_text(
                "FM",
                FM_TAB_TEXT_X,
                TOP_BAR_Y,
                if !is_usb {
                    FontWeight::Medium
                } else {
                    FontWeight::Regular
                },
                FONT_BODY_LG,
                TextAlign::Left,
                rgba(RGB_WHITE, (if !is_usb { 1.0 } else { dim_src }) * a),
            );
            self.text.push_text(
                "USB",
                USB_TAB_TEXT_X,
                TOP_BAR_Y,
                if is_usb {
                    FontWeight::Medium
                } else {
                    FontWeight::Regular
                },
                FONT_BODY_LG,
                TextAlign::Left,
                rgba(RGB_WHITE, (if is_usb { 1.0 } else { dim_src }) * a),
            );

            let badge = if is_usb {
                engine
                    .usb_tracks()
                    .get(f.usb_idx)
                    .map(|t| t.fmt.as_str())
                    .filter(|s| !s.is_empty())
            } else if engine.live_rds().is_some() {
                Some("STEREO · RDS")
            } else {
                Some("FM STEREO")
            };
            if let Some(badge) = badge {
                self.text.push_text(
                    badge,
                    sub_dot_x - 20.0,
                    TOP_BAR_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Right,
                    rgba(RGB_TOPBAR_META, day_mix(0.78, 0.92, f.day_w) * a),
                );
            }
        }

        // 5. Vehicle App integrated single-row top-bar tabs (`y = 34`, tapered cyan beam `y = 54`)
        //    or Proposal B Warnings List / Detail sub-header when drilled into Warnings.
        if vw > 0.02 {
            let a = vis * vw;
            let day_boost = 1.0 + 0.12 * f.day_w;
            match f.nav_route {
                NavRoute::VehicleWarningsList => {
                    self.text.push_text(
                        "Maintenance",
                        60.0,
                        TOP_BAR_Y,
                        FontWeight::Regular,
                        22.0,
                        TextAlign::Left,
                        [203.0 / 255.0, 213.0 / 255.0, 225.0 / 255.0, 0.84 * a],
                    );
                    self.text.push_text(
                        "Warnings",
                        SCREEN_CENTER_X,
                        TOP_BAR_Y,
                        FontWeight::Semibold,
                        24.0,
                        TextAlign::Center,
                        rgba(RGB_WHITE, a),
                    );
                    if let Some(sev) = f.warnings.highest_severity {
                        let (_, text_rgb) = warning_severity_palette(sev);
                        self.str_buf.clear();
                        let _ = write!(self.str_buf, "{} Active", f.warnings.count());
                        self.text.push_text(
                            self.str_buf.as_str(),
                            sub_dot_x - 20.0,
                            TOP_BAR_Y,
                            FontWeight::Semibold,
                            21.0,
                            TextAlign::Right,
                            rgba(text_rgb, a),
                        );
                    }
                }
                NavRoute::VehicleWarningDetail(detail_id) => {
                    self.text.push_text(
                        "Warnings",
                        60.0,
                        TOP_BAR_Y,
                        FontWeight::Medium,
                        22.0,
                        TextAlign::Left,
                        [226.0 / 255.0, 232.0 / 255.0, 240.0 / 255.0, 0.88 * a],
                    );
                    let total = f.warnings.count();
                    if total > 0 {
                        let pos = f.warnings.position(detail_id).unwrap_or(0);
                        self.str_buf.clear();
                        let _ = write!(self.str_buf, "{} / {}", pos + 1, total);
                        self.text.push_text(
                            self.str_buf.as_str(),
                            SCREEN_CENTER_X,
                            TOP_BAR_Y,
                            FontWeight::Medium,
                            22.0,
                            TextAlign::Center,
                            [148.0 / 255.0, 163.0 / 255.0, 184.0 / 255.0, 0.88 * a],
                        );
                    }
                }
                _ => {
                    let has_ieloop = f.vehicle_ieloop_equipped;
                    let in_tabs = f.vehicle_zone == VehicleZone::Tabs;
                    let dim_tab = day_mix(0.62, 0.78, f.day_w);
                    let tabs_all: &[VehicleTab] = if has_ieloop {
                        &[
                            VehicleTab::IEloop,
                            VehicleTab::Economy,
                            VehicleTab::Maintenance,
                        ]
                    } else {
                        &[VehicleTab::Economy, VehicleTab::Maintenance]
                    };
                    for &tab in tabs_all {
                        let tx = vehicle_tab_x_for(tab.index(), has_ieloop);
                        let is_active = f.vehicle_tab == tab;
                        let sz = if is_active { 23.0 } else { 22.0 };
                        let weight = if is_active {
                            FontWeight::Medium
                        } else {
                            FontWeight::Regular
                        };
                        let col = if is_active {
                            rgba(RGB_WHITE, (if in_tabs { 1.0 } else { 0.90 }) * a)
                        } else {
                            [226.0 / 255.0, 232.0 / 255.0, 240.0 / 255.0, dim_tab * a]
                        };
                        self.text.push_text(
                            tab.title(),
                            tx,
                            VEHICLE_TAB_Y,
                            weight,
                            sz,
                            TextAlign::Center,
                            col,
                        );
                        // Quiet 6 px status dot beside Maintenance ONLY when active_warning_count > 0
                        // (zero tab width shift; 100% invisible when 0 warnings active!).
                        if tab == VehicleTab::Maintenance
                            && let Some(sev) = f.warnings.highest_severity
                        {
                            let (dot_rgb, _) = warning_severity_palette(sev);
                            let label_w = self.text.measure_width(tab.title(), weight, sz);
                            let dot_x = tx + label_w * 0.5 + 10.0;
                            let dot_y = VEHICLE_TAB_Y - 6.0;
                            self.ribbons.push_radial_glow(
                                dot_x,
                                dot_y,
                                10.0,
                                0.14,
                                rgba(dot_rgb, (0.34 * a * day_boost).min(1.0)),
                            );
                            self.ribbons.push_disc(dot_x, dot_y, 3.2, rgba(dot_rgb, a));
                        }
                    }
                    // Tapered sky-cyan focus beam gliding cleanly under the active top-bar tab (`y = 54`, `half_w = 52`)
                    let beam_a = (if in_tabs { 0.92 } else { 0.56 }) * a * day_boost;
                    self.ribbons.push_tapered_h_beam(
                        f.vehicle_tab_x,
                        VEHICLE_TAB_BEAM_Y,
                        52.0,
                        1.45,
                        5.4,
                        0.55,
                        [
                            56.0 / 255.0,
                            189.0 / 255.0,
                            248.0 / 255.0,
                            (0.34 * beam_a).min(1.0),
                        ],
                        24,
                    );
                    self.ribbons.push_tapered_h_beam(
                        f.vehicle_tab_x,
                        VEHICLE_TAB_BEAM_Y,
                        48.0,
                        1.35,
                        3.2,
                        1.25,
                        [
                            186.0 / 255.0,
                            230.0 / 255.0,
                            253.0 / 255.0,
                            (0.92 * beam_a).min(1.0),
                        ],
                        24,
                    );
                }
            }
        }

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
    }

    /// PASS 8a: Drive #8 Concept #7 Sculpted Right Crescent Volume HUD (Pure Icon — ZERO text,
    /// ZERO digits, ZERO boxes, scissor-clipped `x=528..800`, 1-pass 200x120 K1 frost in `fbo_blur_a`).
    pub(super) fn draw_volume_layer(&mut self, f: &KodoFrameState, use_video_blur: bool) {
        let wake_mul = if f.screen == Screen::Reverse {
            1.0
        } else {
            f.wake_text.clamp(0.0, 1.0)
        };
        let m = concept7_motion(f.vol_phase, f.vol_anim_t, f.vol_alpha).scale_alpha(wake_mul);
        if !m.any_visible() {
            return;
        }

        // 1. Scissor-clipped (`x=528..800`, 272x480) curved frosted optical right wing STRICTLY on
        //    live video backdrops (`use_video_blur == true`: CarPlay / Reverse)!
        //    Native Kodo screens (`!use_video_blur`: Home, Settings, FM, USB, Standby, Maps) are
        //    ALWAYS dark obsidian in both Day and Night modes, so skip the 130,560-px
        //    `VOL_VEIL_FRAG` pass completely (even while `vol_pearl_w` decays from Daylight
        //    CarPlay -> Home!) and batch the ~38k-px zero-texture obsidian cushion + Night Smoked
        //    crescent/icon in one ribbon draw call (locked 60.0 fps on Vivante GC2000!).
        let use_frosted_veil = use_video_blur;
        let pearl_w = if use_video_blur {
            f.vol_pearl_w.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if use_frosted_veil
            && m.veil_a > 0.005
            && m.veil_reach > 0.01
            && let Some(vol_veil) = self.ensure_vol_veil()
        {
            let use_frost = use_video_blur && self.vol_frost_valid;
            let blur_tex = if use_frost {
                self.fbo_blur_abc
                    .get()
                    .map(|(a, _, _)| a.tex)
                    .unwrap_or(self.tex_carplay)
            } else {
                self.tex_carplay
            };
            let live_vis = 1.0 - f.vol_mute_s.clamp(0.0, 1.0);
            let vis_norm = perceptual_volume_taper(f.vol_norm);
            let surge = f.vol_energy.clamp(0.0, 1.0);
            let tip_alpha = if live_vis > 0.02 && vis_norm > 0.02 {
                (0.050 + 0.035 * surge) * live_vis * (1.0 - pearl_w) * m.veil_a
            } else {
                0.0
            };
            let a_bot = PI - VOL_ARC_HALF_ANGLE;
            let a_cur = a_bot + vis_norm * (2.0 * VOL_ARC_HALF_ANGLE);
            let (sa, ca) = a_cur.sin_cos();
            let tip_x = VOL_ARC_CX + m.arc_x + ca * VOL_ARC_RADIUS;
            let tip_y = VOL_ARC_CY + sa * VOL_ARC_RADIUS;
            let accent = concept7_night_accent(f.vol_stream);
            let gl = &self.gl;
            unsafe {
                (gl.enable)(GL_SCISSOR_TEST);
                (gl.scissor)(
                    VOL_VEIL_SCISSOR_X,
                    0,
                    VOL_VEIL_SCISSOR_W,
                    SCREEN_H as GLsizei,
                );
                (gl.enable)(GL_BLEND);
                (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                (gl.use_program)(vol_veil.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_2D, blur_tex);
                (gl.uniform_1i)(vol_veil.u_blur_tex, 0);
                (gl.uniform_4f)(
                    vol_veil.u_vol_params,
                    m.veil_a,
                    m.veil_reach,
                    pearl_w,
                    if use_frost { 1.0 } else { 0.0 },
                );
                (gl.uniform_4f)(vol_veil.u_tip_glow, tip_x, tip_y, tip_alpha, 0.0);
                (gl.uniform_3f)(vol_veil.u_accent_rgb, accent[0], accent[1], accent[2]);
                self.draw_static_2d_strip(self.vbo_vol_strip);
                (gl.disable)(GL_SCISSOR_TEST);
            }
            self.last_stats.draw_calls += 1;
            self.last_stats.vol_veil_ran = true;
        }

        // 2. Pure Borderless Macro 20px Right Crescent + Living 56px Floating Stream Icon (ZERO text!)
        self.ribbons.clear();
        if !use_frosted_veil {
            self.ribbons.push_volume_native_cushion(f, &m);
        }
        self.ribbons.push_volume_crescent_with_pearl(f, &m, pearl_w);
        self.ribbons
            .push_volume_stream_icon_with_pearl(f, &m, pearl_w);

        self.flush_ribbons(&ORTHO_800X480, false);
    }
}
