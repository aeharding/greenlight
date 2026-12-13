//! PASS 8 / 8a / 8b: Unified Top Bar, Volume Veil, and Focus Confirmation overlays.

use core::fmt::Write;
use std::f32::consts::PI;

use super::geometry::{concept7_motion, concept7_night_accent, smoothstep};
use super::{KodoRenderer, ORTHO_800X480, day_mix, format_mm_ss};
use crate::layout::{
    FM_TAB_TEXT_X, HOME_STATUS_DOT_X, HOME_WIFI_X, SUB_STATUS_DOT_OFFSET_X, SUB_WIFI_MAX_X,
    USB_TAB_TEXT_X, VOL_VEIL_SCISSOR_W, VOL_VEIL_SCISSOR_X,
};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::gl::*;
use crate::state::{
    AudioSource, CURRENT_OS_NAME, CURRENT_OS_VERSION, CarPlayLinkStatus, ConfirmKind, KodoEngine,
    KodoFrameState, LifecycleOpKind, LifecycleOpState, Screen, UsbKeyKind, VOL_ARC_CX, VOL_ARC_CY,
    VOL_ARC_HALF_ANGLE, VOL_ARC_RADIUS, format_ssp_passkey, perceptual_volume_taper,
};
use crate::tokens::{
    CONFIRM_3_CENTER_X, CONFIRM_3_LEFT_X, CONFIRM_3_RIGHT_X, CONFIRM_ACTION_Y, CONFIRM_LEFT_X,
    CONFIRM_RIGHT_X, EDGE_MARGIN_RIGHT_X, FONT_ACTION, FONT_BODY, FONT_BODY_LG, FONT_CAPTION,
    FONT_CTA, FONT_MICRO, FONT_OVERLAY_HERO, FONT_SUBHEAD, HINGE_HOME_Y, OVERLAY_HERO_Y,
    RADIUS_STATUS_DOT, RADIUS_SUB_STATUS_DOT, RGB_AMBER_FOCUS, RGB_CRIMSON_DANGER, RGB_DOT_OFFLINE,
    RGB_EMERALD_DOT, RGB_MINT_GLOW, RGB_TEXT_HINT, RGB_TEXT_SUB, RGB_TOPBAR_META, RGB_WHITE,
    RGB_WIFI_OFFLINE, RGB_WIFI_ONLINE, SCREEN_CENTER_X, STROKE_HAIRLINE, STROKE_STANDARD,
    TOP_BAR_Y, rgba,
};
use crate::{SCREEN_H, SCREEN_W};

impl KodoRenderer {
    /// PASS 8b: Reusable Zero-Box Focus Confirmation Overlay (#28, #29, #55).
    /// Used for 6-digit Bluetooth SSP comparison, Reboot to Stock Mazda, Clear All Pairings,
    /// 4-layer Hold-to-Uninstall (Step 1 + 2.0 s Step 2), and parked verified USB Key prompts.
    /// Zero rounded cards/boxes; preempted unconditionally at 0 ms by FMVSS 111 Reverse!
    pub(super) fn draw_confirm_overlay(&mut self, f: &KodoFrameState, day_boost: f32) {
        let Some(kind) = f.confirm_active else {
            return;
        };
        let a = f.confirm_w.clamp(0.0, 1.0);
        if a <= 0.01 {
            return;
        }

        self.ribbons.clear();
        self.text.clear();

        // 1. 94% smoked obsidian full-screen veil (dims underlying screen cleanly — ZERO modal box!)
        self.ribbons.push_gradient_rect(
            0.0,
            0.0,
            SCREEN_W as f32,
            SCREEN_H as f32,
            [0.020, 0.026, 0.042, 0.94 * a],
            [0.014, 0.018, 0.030, 0.95 * a],
        );

        let horizon_rgb = match kind {
            ConfirmKind::SspPasskey { .. } => [0.64, 0.96, 0.82], // subtle emerald-silver tint
            ConfirmKind::RebootToStock
            | ConfirmKind::ClearPairings
            | ConfirmKind::UsbOsBundleInstallConfirm { .. } => [0.98, 0.84, 0.56], // warm amber-silver
            ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold => [0.973, 0.443, 0.443], // warm coral
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbOsBundlePrompt { .. } => [0.52, 0.88, 0.96], // crisp cyan-silver
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Reinstall,
                ..
            } => [0.52, 0.78, 0.96], // calm cobalt-silver
        };

        let is_usb_install_confirm = matches!(kind, ConfirmKind::UsbOsBundleInstallConfirm { .. });

        // 2. Context label (y=116 normally; y=76 on Step-2 Install OS? to give Current/New breathing room)
        self.str_buf.clear();
        match kind {
            ConfirmKind::SspPasskey { device_name, .. } => {
                if device_name.is_empty() {
                    let _ = write!(self.str_buf, "Bluetooth Pairing");
                } else {
                    let _ = write!(
                        self.str_buf,
                        "Bluetooth Pairing  ·  {}",
                        device_name.as_str()
                    );
                }
            }
            ConfirmKind::RebootToStock => {
                let _ = write!(self.str_buf, "Dual-Boot  ·  Stock Mazda");
            }
            ConfirmKind::ClearPairings => {
                let _ = write!(self.str_buf, "Phones  ·  Bluetooth");
            }
            ConfirmKind::UninstallStep1 => {
                let _ = write!(self.str_buf, "Uninstall Greenlight");
            }
            ConfirmKind::UninstallHold => {
                let _ = write!(self.str_buf, "Final Confirmation  ·  Step 2 of 2");
            }
            ConfirmKind::UsbKeyPrompt { .. } | ConfirmKind::UsbUpdateConfirm { .. } => {
                let _ = write!(self.str_buf, "Greenlight USB Key");
            }
            ConfirmKind::UsbOsBundlePrompt { .. }
            | ConfirmKind::UsbOsBundleInstallConfirm { .. } => {
                let _ = write!(self.str_buf, "USB OS");
            }
        }
        self.text.push_truncated(
            self.str_buf.as_str(),
            720.0,
            400.0,
            if is_usb_install_confirm { 76.0 } else { 116.0 },
            FontWeight::Regular,
            if is_usb_install_confirm {
                FONT_CAPTION
            } else {
                FONT_BODY
            },
            TextAlign::Center,
            if is_usb_install_confirm {
                [0.650, 0.710, 0.790, a]
            } else {
                [0.835, 0.871, 0.914, a]
            },
        );

        // 3. Hero focal (y=198): 72px Semibold 3+3 tabular digits for SSP; 38px Med question otherwise
        match kind {
            ConfirmKind::SspPasskey { passkey, .. } => {
                let formatted = format_ssp_passkey(passkey);
                self.text.push_text(
                    formatted.as_str(),
                    400.0,
                    198.0,
                    FontWeight::Semibold,
                    72.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::RebootToStock => {
                self.text.push_text(
                    "Reboot to Stock Mazda?",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::ClearPairings => {
                self.text.push_text(
                    "Clear All Pairings?",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::UninstallStep1 => {
                self.text.push_text(
                    "Uninstall Greenlight OS?",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::UninstallHold => {
                self.text.push_text(
                    "Restore Factory Mazda?",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::UsbKeyPrompt {
                kind: usb_kind,
                version,
            } => {
                self.str_buf.clear();
                match usb_kind {
                    UsbKeyKind::Update => {
                        if version.is_empty() {
                            let _ = write!(self.str_buf, "Greenlight Update Ready");
                        } else {
                            let _ = write!(self.str_buf, "Greenlight {} Ready", version.as_str());
                        }
                    }
                    UsbKeyKind::Reinstall => {
                        let _ = write!(self.str_buf, "Greenlight USB Ready");
                    }
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    720.0,
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::UsbUpdateConfirm {
                kind: usb_kind,
                version,
            } => {
                self.str_buf.clear();
                match usb_kind {
                    UsbKeyKind::Update => {
                        if version.is_empty() {
                            let _ = write!(self.str_buf, "Update Greenlight OS?");
                        } else {
                            let _ =
                                write!(self.str_buf, "Update to Greenlight {}?", version.as_str());
                        }
                    }
                    UsbKeyKind::Reinstall => {
                        let _ = write!(self.str_buf, "Reinstall Greenlight OS?");
                    }
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    720.0,
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::UsbOsBundlePrompt { bundle } => {
                // Centered inline `<Name>  <Ver>  on USB` with subtle muted inline version (matching mzd-boot).
                let name = bundle.name.as_str();
                let ver = bundle.version.as_str();
                let suffix = "on USB";
                let ver_sz = FONT_ACTION; // 26.0 px Regular muted inline version (>= 22 px ISO 15008)
                let gap = 12.0;
                let w_suffix =
                    self.text
                        .measure_width(suffix, FontWeight::Medium, FONT_OVERLAY_HERO);
                let w_ver = if ver.is_empty() {
                    0.0
                } else {
                    self.text
                        .measure_truncated(ver, 180.0, FontWeight::Regular, ver_sz)
                };
                let tail_w = if ver.is_empty() {
                    gap + w_suffix
                } else {
                    gap + w_ver + gap + w_suffix
                };
                let name_max_w = (720.0 - tail_w).max(120.0);
                let w_name = self.text.measure_truncated(
                    name,
                    name_max_w,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                );
                let start_x = SCREEN_CENTER_X - (w_name + tail_w) * 0.5;
                self.text.push_truncated(
                    name,
                    name_max_w,
                    start_x,
                    OVERLAY_HERO_Y,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                    TextAlign::Left,
                    [1.0, 1.0, 1.0, a],
                );
                let mut pen_x = start_x + w_name + gap;
                if !ver.is_empty() {
                    self.text.push_truncated(
                        ver,
                        180.0,
                        pen_x,
                        OVERLAY_HERO_Y + 4.0,
                        FontWeight::Regular,
                        ver_sz,
                        TextAlign::Left,
                        [0.620, 0.686, 0.773, a],
                    );
                    pen_x += w_ver + gap;
                }
                self.text.push_text(
                    suffix,
                    pen_x,
                    OVERLAY_HERO_Y,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                    TextAlign::Left,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::UsbOsBundleInstallConfirm { .. } => {
                // Universal non-brittle Step-2 title matching mzd-boot ("Install OS?").
                self.text.push_text(
                    "Install OS?",
                    SCREEN_CENTER_X,
                    132.0,
                    FontWeight::Medium,
                    FONT_OVERLAY_HERO,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
        }

        // 4. Curved Horizon Line (y=186 on Step-2 Install OS? comparison; y=266 otherwise)
        let horizon_y = if is_usb_install_confirm { 186.0 } else { 266.0 };
        self.ribbons
            .push_tinted_curved_horizon(horizon_y, 19.0, horizon_rgb, None, a, day_boost);

        // 5. Sub-prompt (or unified 2-row Current / New comparison on Step-2 Install OS?)
        if let ConfirmKind::UsbOsBundleInstallConfirm { bundle } = kind {
            let key_col_w = 124.0;
            let val_max_w = 400.0;
            let gap = 11.0;
            let key_col = [0.580, 0.640, 0.725, a];
            let cur_name_col = [0.910, 0.933, 0.960, a];
            let new_name_col = [1.0, 1.0, 1.0, a];
            let ver_col = [0.580, 0.640, 0.725, a];

            let cur_ver_w = self.text.measure_truncated(
                CURRENT_OS_VERSION,
                140.0,
                FontWeight::Regular,
                FONT_MICRO,
            );
            let cur_name_max_w = (val_max_w - gap - cur_ver_w).max(120.0);
            let cur_name_w = self.text.measure_truncated(
                CURRENT_OS_NAME,
                cur_name_max_w,
                FontWeight::Medium,
                FONT_BODY_LG,
            );
            let cur_total_w = cur_name_w + gap + cur_ver_w;

            let new_name = bundle.name.as_str();
            let new_ver = bundle.version.as_str();
            let new_ver_w = if new_ver.is_empty() {
                0.0
            } else {
                self.text
                    .measure_truncated(new_ver, 160.0, FontWeight::Regular, FONT_MICRO)
            };
            let new_name_max_w = if new_ver.is_empty() {
                val_max_w
            } else {
                (val_max_w - gap - new_ver_w).max(120.0)
            };
            let new_name_w = self.text.measure_truncated(
                new_name,
                new_name_max_w,
                FontWeight::Medium,
                FONT_BODY_LG,
            );
            let new_total_w = if new_ver.is_empty() {
                new_name_w
            } else {
                new_name_w + gap + new_ver_w
            };

            let block_w = key_col_w + cur_total_w.max(new_total_w);
            let x_key = (SCREEN_CENTER_X - block_w * 0.5).clamp(110.0, 236.0);
            let x_val = x_key + key_col_w;

            // Row 1: Current   Greenlight  <CURRENT_OS_VERSION>
            let y_cur = 242.0;
            self.text.push_text(
                "Current",
                x_key,
                y_cur,
                FontWeight::Regular,
                FONT_BODY,
                TextAlign::Left,
                key_col,
            );
            self.text.push_truncated(
                CURRENT_OS_NAME,
                cur_name_max_w,
                x_val,
                y_cur,
                FontWeight::Medium,
                FONT_BODY_LG,
                TextAlign::Left,
                cur_name_col,
            );
            self.text.push_truncated(
                CURRENT_OS_VERSION,
                140.0,
                x_val + cur_name_w + gap,
                y_cur + 1.5,
                FontWeight::Regular,
                FONT_MICRO,
                TextAlign::Left,
                ver_col,
            );

            // Row 2: New       <incoming_name>  <incoming_version>
            let y_new = 286.0;
            self.text.push_text(
                "New",
                x_key,
                y_new,
                FontWeight::Regular,
                FONT_BODY,
                TextAlign::Left,
                key_col,
            );
            self.text.push_truncated(
                new_name,
                new_name_max_w,
                x_val,
                y_new,
                FontWeight::Medium,
                FONT_BODY_LG,
                TextAlign::Left,
                new_name_col,
            );
            if !new_ver.is_empty() {
                self.text.push_truncated(
                    new_ver,
                    160.0,
                    x_val + new_name_w + gap,
                    y_new + 1.5,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Left,
                    ver_col,
                );
            }
        } else {
            let sub_prompt = match kind {
                ConfirmKind::SspPasskey { .. } => "Verify code matches phone",
                ConfirmKind::RebootToStock => {
                    "One-time boot  ·  Next ignition returns to Greenlight"
                }
                ConfirmKind::ClearPairings => "Remove all paired phones",
                ConfirmKind::UninstallStep1 => "Restores 100% factory Mazda Connect",
                ConfirmKind::UninstallHold => "Do not turn off ignition once started",
                ConfirmKind::UsbKeyPrompt {
                    kind: UsbKeyKind::Update,
                    ..
                } => "Update from USB  ·  Keep ignition on",
                ConfirmKind::UsbKeyPrompt {
                    kind: UsbKeyKind::Reinstall,
                    ..
                } => "Already up to date  ·  Open System for options",
                ConfirmKind::UsbUpdateConfirm { .. } => "Do not turn off ignition or remove USB",
                ConfirmKind::UsbOsBundlePrompt { bundle } => {
                    if bundle.can_install {
                        "Try runs from USB  ·  Install to internal storage"
                    } else {
                        "Try runs from USB  ·  Internal OS untouched"
                    }
                }
                ConfirmKind::UsbOsBundleInstallConfirm { .. } => "",
            };
            self.text.push_truncated(
                sub_prompt,
                720.0,
                400.0,
                312.0,
                FontWeight::Regular,
                23.0,
                TextAlign::Center,
                [0.680, 0.740, 0.820, a],
            );
        }

        // 6. Spacious open-space actions (y=388; 2-action x=260/540, or 3-action x=180/400/620)
        if let ConfirmKind::UsbOsBundlePrompt { bundle } = kind
            && bundle.can_install
        {
            let focus_idx = f.confirm_focus_idx.min(2);
            let try_rgb = [0.655, 0.953, 0.816];
            let install_rgb = [0.992, 0.902, 0.541];
            let focus_beam_rgb = match focus_idx {
                0 => [0.95, 0.97, 1.0],
                1 => [0.525, 0.937, 0.760],
                _ => [0.992, 0.840, 0.480],
            };
            self.ribbons.push_gaussian_aura(
                f.confirm_focus_x,
                390.0,
                76.0,
                34.0,
                [
                    focus_beam_rgb[0],
                    focus_beam_rgb[1],
                    focus_beam_rgb[2],
                    0.14 * a,
                ],
            );
            self.ribbons.push_tapered_h_beam(
                f.confirm_focus_x,
                414.0,
                58.0,
                1.4,
                4.6,
                1.25,
                [
                    focus_beam_rgb[0],
                    focus_beam_rgb[1],
                    focus_beam_rgb[2],
                    0.86 * a * day_boost,
                ],
                28,
            );

            let actions: [(&str, f32, [f32; 3], bool); 3] = [
                ("Cancel", CONFIRM_3_LEFT_X, RGB_WHITE, true),
                ("Try", CONFIRM_3_CENTER_X, try_rgb, false),
                ("Install", CONFIRM_3_RIGHT_X, install_rgb, false),
            ];
            for (idx, (label, x, rgb, is_cancel)) in actions.into_iter().enumerate() {
                let focused = focus_idx as usize == idx;
                let (w, sz, col) = if focused {
                    (FontWeight::Medium, FONT_CTA, rgba(rgb, a))
                } else if is_cancel {
                    (
                        FontWeight::Regular,
                        FONT_ACTION,
                        rgba(RGB_TEXT_SUB, 0.74 * a),
                    )
                } else {
                    (FontWeight::Regular, FONT_SUBHEAD, rgba(rgb, 0.72 * a))
                };
                self.text
                    .push_text(label, x, CONFIRM_ACTION_Y, w, sz, TextAlign::Center, col);
            }

            self.flush_ribbons(&ORTHO_800X480, false);
            self.flush_text(&ORTHO_800X480, false);
            self.last_stats.fullscreen_passes += 1;
            self.last_stats.fullscreen_blended_passes += 1;
            return;
        }

        let left_label = match kind {
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            } => "Not Now",
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => "Dismiss",
            _ => "Cancel",
        };
        let right_label = match kind {
            ConfirmKind::SspPasskey { .. } => "Pair",
            ConfirmKind::RebootToStock => "Reboot",
            ConfirmKind::ClearPairings => "Clear",
            ConfirmKind::UninstallStep1 => "Continue",
            ConfirmKind::UninstallHold => "Hold to Uninstall",
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Update,
                ..
            } => "Update",
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => "System",
            ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Reinstall,
                ..
            } => "Reinstall",
            ConfirmKind::UsbOsBundlePrompt { .. } => "Try",
            ConfirmKind::UsbOsBundleInstallConfirm { .. } => "Install",
        };
        let foc_right = f.confirm_focus_right;
        let is_hold = kind == ConfirmKind::UninstallHold;
        let hold_p = if is_hold {
            f.uninstall_hold_progress.clamp(0.0, 1.0)
        } else {
            0.0
        };

        let right_rgb = match kind {
            ConfirmKind::SspPasskey { .. }
            | ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm { .. }
            | ConfirmKind::UsbOsBundlePrompt { .. } => [0.655, 0.953, 0.816], // #A7F3D0
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => [0.886, 0.910, 0.941], // #E2E8F0
            ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold => [0.988, 0.647, 0.647], // #FCA5A5
            ConfirmKind::RebootToStock
            | ConfirmKind::ClearPairings
            | ConfirmKind::UsbOsBundleInstallConfirm { .. } => [0.992, 0.902, 0.541], // #FDE68A
        };
        let right_beam_rgb = match kind {
            ConfirmKind::SspPasskey { .. }
            | ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm { .. }
            | ConfirmKind::UsbOsBundlePrompt { .. } => [0.525, 0.937, 0.760],
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => [0.760, 0.855, 0.960],
            ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold => [0.973, 0.443, 0.443],
            ConfirmKind::RebootToStock
            | ConfirmKind::ClearPairings
            | ConfirmKind::UsbOsBundleInstallConfirm { .. } => [0.992, 0.840, 0.480],
        };
        let focus_beam_rgb = if !foc_right {
            [0.95, 0.97, 1.0]
        } else {
            right_beam_rgb
        };

        // Soft focus aura + underline at y=414
        let aura_half_w = if is_hold && foc_right { 116.0 } else { 84.0 };
        let aura_alpha = (0.14 + 0.10 * hold_p) * a;
        self.ribbons.push_gaussian_aura(
            f.confirm_focus_x,
            390.0,
            aura_half_w,
            34.0,
            [
                focus_beam_rgb[0],
                focus_beam_rgb[1],
                focus_beam_rgb[2],
                aura_alpha,
            ],
        );

        if is_hold {
            // Smoothly fade the left Cancel beam as focus glides onto the 216 px coral hold track.
            let left_beam_w = ((400.0 - f.confirm_focus_x) / 140.0).clamp(0.0, 1.0);
            if left_beam_w > 0.02 {
                self.ribbons.push_tapered_h_beam(
                    f.confirm_focus_x,
                    414.0,
                    66.0,
                    1.4,
                    4.6,
                    1.25,
                    [0.95, 0.97, 1.0, 0.86 * a * day_boost * left_beam_w],
                    28,
                );
            }
            // 2.0 s Hold-to-Uninstall underline (x=432..648, 216 px wide, y=414, 0 new shaders!):
            // Base dim warm-coral track (lifted softly when focused so focus is unmistakable at 0%).
            let track_alpha = if foc_right && hold_p <= 0.005 {
                0.42 * a
            } else {
                0.24 * a
            };
            self.ribbons.push_segment(
                432.0,
                414.0,
                648.0,
                414.0,
                2.0,
                [0.973, 0.443, 0.443, track_alpha],
                true,
            );
            if hold_p > 0.005 {
                let tip_x = 432.0 + 216.0 * hold_p;
                self.ribbons.push_segment(
                    432.0,
                    414.0,
                    tip_x,
                    414.0,
                    2.5,
                    [0.973, 0.443, 0.443, (0.96 * a * day_boost).min(1.0)],
                    true,
                );
                // Soft leading tip aura + crisp r=5.0 leading bead
                self.ribbons.push_disc(
                    tip_x,
                    414.0,
                    9.5,
                    [0.973, 0.443, 0.443, (0.24 * a * day_boost).min(1.0)],
                );
                self.ribbons.push_disc(
                    tip_x,
                    414.0,
                    5.0,
                    [1.0, 0.86, 0.86, (0.96 * a * day_boost).min(1.0)],
                );
            }
        } else {
            self.ribbons.push_tapered_h_beam(
                f.confirm_focus_x,
                414.0,
                66.0,
                1.4,
                4.6,
                1.25,
                [
                    focus_beam_rgb[0],
                    focus_beam_rgb[1],
                    focus_beam_rgb[2],
                    0.86 * a * day_boost,
                ],
                28,
            );
        }

        // Left action (x=260, y=388)
        let (lw, lsz, lcol) = if !foc_right {
            (FontWeight::Medium, FONT_CTA, rgba(RGB_WHITE, a))
        } else {
            (
                FontWeight::Regular,
                FONT_ACTION,
                rgba(RGB_TEXT_SUB, 0.74 * a),
            )
        };
        self.text.push_text(
            left_label,
            CONFIRM_LEFT_X,
            CONFIRM_ACTION_Y,
            lw,
            lsz,
            TextAlign::Center,
            lcol,
        );

        // Right action (x=540, y=388)
        let (rw, rsz, rcol) = if is_hold {
            // Smoothly brighten #FCA5A5 -> #FFFFFF as continuous 2.0 s hold progress rises
            let r = right_rgb[0] + (1.0 - right_rgb[0]) * hold_p;
            let g = right_rgb[1] + (1.0 - right_rgb[1]) * hold_p;
            let b = right_rgb[2] + (1.0 - right_rgb[2]) * hold_p;
            if foc_right {
                (FontWeight::Medium, FONT_CTA, [r, g, b, a])
            } else {
                (FontWeight::Regular, FONT_BODY_LG, [r, g, b, 0.72 * a])
            }
        } else if foc_right {
            (FontWeight::Medium, 30.0, rgba(right_rgb, a))
        } else {
            (FontWeight::Regular, FONT_SUBHEAD, rgba(right_rgb, 0.72 * a))
        };
        self.text.push_text(
            right_label,
            CONFIRM_RIGHT_X,
            CONFIRM_ACTION_Y,
            rw,
            rsz,
            TextAlign::Center,
            rcol,
        );

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
        self.last_stats.fullscreen_passes += 1;
        self.last_stats.fullscreen_blended_passes += 1;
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
                    LifecycleOpKind::Uninstall => (
                        "Uninstall Greenlight",
                        "Restoring Factory Mazda…",
                        "Do not turn off ignition",
                        RGB_CRIMSON_DANGER,
                    ),
                    LifecycleOpKind::UsbUpdate => (
                        "System Update",
                        "Updating Greenlight…",
                        "Do not turn off ignition or remove USB",
                        [0.52, 0.88, 0.96],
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
                    LifecycleOpKind::Uninstall => (
                        "Uninstall Greenlight",
                        "Factory Mazda Restored",
                        "Restarting Mazda Connect…",
                    ),
                    LifecycleOpKind::UsbUpdate => (
                        "System Update",
                        "Greenlight Updated",
                        "Restarting Greenlight…",
                    ),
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
                    LifecycleOpKind::Uninstall => "Uninstall Canceled",
                    LifecycleOpKind::UsbUpdate => "Update Canceled",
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
        let stw = f.standby_w.clamp(0.0, 1.0);
        let sub_w = (sw + fw + mw + stw).min(1.0);
        let sub_non_standby_w = (sw + fw + mw).min(1.0);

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
            if let Some(call_secs) = f.active_call_secs {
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
