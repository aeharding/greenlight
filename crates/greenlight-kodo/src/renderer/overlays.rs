//! PASS 8 / 8a / 8b: Unified Top Bar, Volume Veil, and Focus Confirmation overlays.

use core::fmt::Write;

use super::geometry::{concept7_motion, concept7_night_accent};
use super::{day_mix, format_mm_ss, KodoRenderer, ORTHO_800X480};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::gl::*;
use crate::state::{
    format_ssp_passkey, AudioSource, CarPlayLinkStatus, ConfirmKind, KodoEngine, KodoFrameState,
    LifecycleOpKind, LifecycleOpState, Screen, UsbKeyKind,
};
use crate::{SCREEN_H, SCREEN_W};

impl KodoRenderer {
    /// PASS 8b-0: Commander-First Zero-Box Device Action Overlay (Drive #8 Option B).
    /// Opens when pushing/tapping any non-connecting paired iPhone row in Standby DeviceList or
    /// Settings -> CarPlay: Phone Name + status above curved Horizon (y=244), 3 spacious
    /// open-space actions below at x=185 / x=400 / x=615 (`Connect`/`Open CarPlay` | `Forget` | `Cancel`).
    /// Zero new shaders; preempted unconditionally at 0 ms by FMVSS 111 Reverse!
    pub(super) fn draw_device_action_overlay(&mut self, f: &KodoFrameState, day_boost: f32) {
        let Some(da) = f.device_action_active else {
            return;
        };
        let a = f.device_action_w.clamp(0.0, 1.0);
        if a <= 0.01 {
            return;
        }

        self.ribbons.clear();
        self.text.clear();

        // 1. 94% smoked obsidian full-screen veil (zero modal box!)
        self.ribbons.push_gradient_rect(
            0.0,
            0.0,
            SCREEN_W as f32,
            SCREEN_H as f32,
            [0.020, 0.026, 0.042, 0.94 * a],
            [0.014, 0.018, 0.030, 0.95 * a],
        );

        // 2. Above Horizon (y=244): Phone Name (36px Med white, y=172) + honest status (22px Reg, y=214)
        let title = if da.name.is_empty() {
            "iPhone"
        } else {
            da.name.as_str()
        };
        self.text.push_truncated(
            title,
            720.0,
            400.0,
            172.0,
            FontWeight::Medium,
            36.0,
            TextAlign::Center,
            [1.0, 1.0, 1.0, a],
        );
        let (status_txt, status_col, horiz_rgb) = if da.connected {
            (
                "Connected",
                [0.525, 0.937, 0.675, a],
                [0.64, 0.96, 0.82],
            )
        } else {
            (
                "Paired iPhone",
                [0.580, 0.639, 0.722, a],
                [0.78, 0.88, 0.98],
            )
        };
        self.text.push_text(
            status_txt,
            400.0,
            214.0,
            FontWeight::Regular,
            22.0,
            TextAlign::Center,
            status_col,
        );

        // 3. Curved Horizon Line at y=244
        self.ribbons
            .push_tinted_curved_horizon(244.0, 19.0, horiz_rgb, None, a, day_boost);

        // 4. Below Horizon (y=366): 3 spacious horizontal actions at x=185, x=400, x=615
        struct ActionSlot<'a> {
            label: &'a str,
            cx: f32,
            rgb: [f32; 3],
            beam_rgb: [f32; 3],
            beam_half_w: f32,
        }
        let primary_label = if da.connected {
            "Open CarPlay"
        } else {
            "Connect"
        };
        let actions = [
            ActionSlot {
                label: primary_label,
                cx: 185.0,
                rgb: [0.655, 0.953, 0.816], // #A7F3D0
                beam_rgb: [0.525, 0.937, 0.760],
                beam_half_w: if da.connected { 84.0 } else { 62.0 },
            },
            ActionSlot {
                label: "Forget",
                cx: 400.0,
                rgb: [0.992, 0.902, 0.541], // #FDE68A
                beam_rgb: [0.992, 0.840, 0.480],
                beam_half_w: 54.0,
            },
            ActionSlot {
                label: "Cancel",
                cx: 615.0,
                rgb: [0.886, 0.910, 0.941], // #E2E8F0
                beam_rgb: [0.95, 0.97, 1.0],
                beam_half_w: 54.0,
            },
        ];

        let foc = &actions[da.focus_idx.min(2)];
        let foc_beam_rgb = foc.beam_rgb;
        let foc_half_w = foc.beam_half_w;
        self.ribbons.push_gaussian_aura(
            f.device_action_focus_x,
            368.0,
            foc_half_w + 22.0,
            34.0,
            [foc_beam_rgb[0], foc_beam_rgb[1], foc_beam_rgb[2], 0.14 * a],
        );
        self.ribbons.push_tapered_h_beam(
            f.device_action_focus_x,
            392.0,
            foc_half_w,
            1.4,
            4.6,
            1.25,
            [
                foc_beam_rgb[0],
                foc_beam_rgb[1],
                foc_beam_rgb[2],
                (0.86 * a * day_boost).min(1.0),
            ],
            28,
        );

        for (i, slot) in actions.iter().enumerate() {
            let is_foc = i == da.focus_idx;
            let (weight, size, col_a) = if is_foc {
                (FontWeight::Medium, 26.0, a)
            } else {
                (FontWeight::Regular, 22.0, day_mix(0.68, 0.82, f.day_w) * a)
            };
            self.text.push_text(
                slot.label,
                slot.cx,
                366.0,
                weight,
                size,
                TextAlign::Center,
                [slot.rgb[0], slot.rgb[1], slot.rgb[2], col_a],
            );
        }

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
        self.last_stats.fullscreen_passes += 1;
        self.last_stats.fullscreen_blended_passes += 1;
    }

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
            | ConfirmKind::ForgetPairedDevice { .. } => [0.98, 0.84, 0.56], // warm amber-silver
            ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold => [0.973, 0.443, 0.443], // warm coral
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Update,
                ..
            } => [0.52, 0.88, 0.96], // crisp cyan-silver
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm {
                kind: UsbKeyKind::Reinstall,
                ..
            } => [0.52, 0.78, 0.96], // calm cobalt-silver
        };

        // 2. Context label (y=118, 22px Regular #CBD5E1)
        self.str_buf.clear();
        match kind {
            ConfirmKind::SspPasskey { device_name, .. } => {
                if device_name.is_empty() {
                    let _ = write!(self.str_buf, "Bluetooth Pairing");
                } else {
                    let _ = write!(self.str_buf, "Bluetooth Pairing  ·  {}", device_name.as_str());
                }
            }
            ConfirmKind::RebootToStock => {
                let _ = write!(self.str_buf, "Dual-Boot  ·  Stock Mazda");
            }
            ConfirmKind::ClearPairings | ConfirmKind::ForgetPairedDevice { .. } => {
                let _ = write!(self.str_buf, "CarPlay  ·  Bluetooth");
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
        }
        self.text.push_truncated(
            self.str_buf.as_str(),
            720.0,
            400.0,
            118.0,
            FontWeight::Regular,
            22.0,
            TextAlign::Center,
            [0.796, 0.835, 0.882, a],
        );

        // 3. Hero focal (y=198): 68px Semibold 3+3 tabular digits for SSP; 34px Med question otherwise
        match kind {
            ConfirmKind::SspPasskey { passkey, .. } => {
                let formatted = format_ssp_passkey(passkey);
                self.text.push_text(
                    formatted.as_str(),
                    400.0,
                    198.0,
                    FontWeight::Semibold,
                    68.0,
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
                    34.0,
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
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
            ConfirmKind::ForgetPairedDevice { name, .. } => {
                self.str_buf.clear();
                let label = if name.is_empty() {
                    "iPhone"
                } else {
                    name.as_str()
                };
                let _ = write!(self.str_buf, "Forget \"{label}\"?");
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    720.0,
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    34.0,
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
                    34.0,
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
                    34.0,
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
                    34.0,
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
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, a],
                );
            }
        }

        // 4. Curved Horizon Line (y=266, 1.57 px FWHM)
        self.ribbons
            .push_tinted_curved_horizon(266.0, 19.0, horizon_rgb, None, a, day_boost);

        // 5. Sub-prompt (y=310, 20px Regular #94A3B8)
        let sub_prompt = match kind {
            ConfirmKind::SspPasskey { .. } => "Verify code matches iPhone",
            ConfirmKind::RebootToStock => "One-time boot  ·  Next ignition returns to Greenlight",
            ConfirmKind::ClearPairings => "Remove all paired iPhones",
            ConfirmKind::ForgetPairedDevice { connected: true, .. } => {
                "Disconnects active CarPlay session"
            }
            ConfirmKind::ForgetPairedDevice {
                connected: false, ..
            } => "Remove from paired CarPlay devices",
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
        };
        self.text.push_truncated(
            sub_prompt,
            720.0,
            400.0,
            310.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Center,
            [0.580, 0.639, 0.722, a],
        );

        // 6. Two spacious open-space actions (y=388; Left x=260, Right x=540)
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
            ConfirmKind::ForgetPairedDevice { .. } => "Forget",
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
            | ConfirmKind::UsbUpdateConfirm { .. } => [0.655, 0.953, 0.816], // #A7F3D0
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => [0.886, 0.910, 0.941], // #E2E8F0
            ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold => [0.988, 0.647, 0.647], // #FCA5A5
            ConfirmKind::RebootToStock
            | ConfirmKind::ClearPairings
            | ConfirmKind::ForgetPairedDevice { .. } => [0.992, 0.902, 0.541], // #FDE68A
        };
        let right_beam_rgb = match kind {
            ConfirmKind::SspPasskey { .. }
            | ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Update,
                ..
            }
            | ConfirmKind::UsbUpdateConfirm { .. } => [0.525, 0.937, 0.760],
            ConfirmKind::UsbKeyPrompt {
                kind: UsbKeyKind::Reinstall,
                ..
            } => [0.760, 0.855, 0.960],
            ConfirmKind::UninstallStep1 | ConfirmKind::UninstallHold => [0.973, 0.443, 0.443],
            ConfirmKind::RebootToStock
            | ConfirmKind::ClearPairings
            | ConfirmKind::ForgetPairedDevice { .. } => [0.992, 0.840, 0.480],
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
            [focus_beam_rgb[0], focus_beam_rgb[1], focus_beam_rgb[2], aura_alpha],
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
            (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, a])
        } else {
            (FontWeight::Regular, 24.0, [0.796, 0.835, 0.882, 0.65 * a])
        };
        self.text
            .push_text(left_label, 260.0, 388.0, lw, lsz, TextAlign::Center, lcol);

        // Right action (x=540, y=388)
        let (rw, rsz, rcol) = if is_hold {
            // Smoothly brighten #FCA5A5 -> #FFFFFF as continuous 2.0 s hold progress rises
            let r = right_rgb[0] + (1.0 - right_rgb[0]) * hold_p;
            let g = right_rgb[1] + (1.0 - right_rgb[1]) * hold_p;
            let b = right_rgb[2] + (1.0 - right_rgb[2]) * hold_p;
            if foc_right {
                (FontWeight::Medium, 26.0, [r, g, b, a])
            } else {
                (FontWeight::Regular, 23.0, [r, g, b, 0.62 * a])
            }
        } else if foc_right {
            (
                FontWeight::Medium,
                28.0,
                [right_rgb[0], right_rgb[1], right_rgb[2], a],
            )
        } else {
            (
                FontWeight::Regular,
                25.0,
                [right_rgb[0], right_rgb[1], right_rgb[2], 0.62 * a],
            )
        };
        self.text
            .push_text(right_label, 540.0, 388.0, rw, rsz, TextAlign::Center, rcol);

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
                        [0.973, 0.443, 0.443],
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
                    400.0,
                    118.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    [0.796, 0.835, 0.882, 1.0],
                );
                self.text.push_text(
                    hero,
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, 1.0],
                );

                if let Some(pct) = progress_pct {
                    let frac = (pct.min(100) as f32) / 100.0;
                    // Determinate silk progress track at y=266 spanning x=180..620 (440 px)
                    self.ribbons.push_segment(
                        180.0,
                        266.0,
                        620.0,
                        266.0,
                        2.0,
                        [rgb[0], rgb[1], rgb[2], 0.22],
                        true,
                    );
                    if frac > 0.005 {
                        let tip_x = 180.0 + 440.0 * frac;
                        self.ribbons.push_segment(
                            180.0,
                            266.0,
                            tip_x,
                            266.0,
                            2.8,
                            [rgb[0], rgb[1], rgb[2], (0.96 * day_boost).min(1.0)],
                            true,
                        );
                        self.ribbons.push_disc(
                            tip_x,
                            266.0,
                            9.0,
                            [rgb[0], rgb[1], rgb[2], (0.24 * day_boost).min(1.0)],
                        );
                        self.ribbons.push_disc(
                            tip_x,
                            266.0,
                            4.8,
                            [1.0, 0.92, 0.92, (0.96 * day_boost).min(1.0)],
                        );
                    }
                } else {
                    // Calm indeterminate warm-coral/cyan/amber silk shimmer along y=266
                    self.ribbons.push_woven_silk_wave(
                        266.0,
                        400.0,
                        0.24,
                        f.time_s,
                        rgb,
                        2.0,
                        (0.78 * day_boost).min(1.0),
                    );
                }

                self.text.push_truncated(
                    sub,
                    720.0,
                    400.0,
                    310.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.580, 0.639, 0.722, 1.0],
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
                    400.0,
                    118.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    [0.796, 0.835, 0.882, 1.0],
                );
                self.text.push_text(
                    hero,
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, 1.0],
                );
                self.ribbons.push_tinted_curved_horizon(
                    266.0,
                    19.0,
                    [0.64, 0.96, 0.82],
                    None,
                    1.0,
                    day_boost,
                );
                self.text.push_text(
                    sub,
                    400.0,
                    310.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.580, 0.639, 0.722, 1.0],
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
                    400.0,
                    118.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    [0.796, 0.835, 0.882, 1.0],
                );
                self.text.push_text(
                    "Greenlight Unchanged",
                    400.0,
                    198.0,
                    FontWeight::Medium,
                    34.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, 1.0],
                );
                self.ribbons.push_tinted_curved_horizon(
                    266.0,
                    19.0,
                    [0.98, 0.84, 0.56],
                    None,
                    1.0,
                    day_boost,
                );
                self.text.push_truncated(
                    sub,
                    720.0,
                    400.0,
                    310.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.580, 0.639, 0.722, 1.0],
                );

                // Single centered action [Done] at (400, 388)
                self.ribbons
                    .push_gaussian_aura(400.0, 390.0, 84.0, 34.0, [0.95, 0.97, 1.0, 0.14]);
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    414.0,
                    66.0,
                    1.4,
                    4.6,
                    1.25,
                    [0.95, 0.97, 1.0, (0.86 * day_boost).min(1.0)],
                    28,
                );
                self.text.push_text(
                    "Done",
                    400.0,
                    388.0,
                    FontWeight::Medium,
                    26.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, 1.0],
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
            let clk_size = (22.0 + hw * 4.0).round();
            clock_rendered_w =
                self.text
                    .measure_width(self.str_buf.as_str(), FontWeight::Medium, clk_size);
            self.text.push_text(
                self.str_buf.as_str(),
                764.0,
                34.0,
                FontWeight::Medium,
                clk_size,
                TextAlign::Right,
                [1.0, 1.0, 1.0, (0.94 + hw * 0.06) * vis],
            );
        }

        // 2. Home top-bar elements (CarPlay dot [emerald / amber fault / slate] + Wi-Fi + real date/temp)
        if hw > 0.02 {
            let a = vis * hw;
            let breath = 0.5 + 0.5 * (f.time_s * 1.8).sin();
            if f.carplay_live {
                self.ribbons.push_disc(
                    38.0,
                    34.0,
                    9.5 + 1.5 * breath,
                    [0.133, 0.773, 0.369, (0.14 + 0.14 * breath) * a],
                );
                self.ribbons
                    .push_disc(38.0, 34.0, 4.8, [0.133, 0.773, 0.369, a]);
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                // Gentle breathing mint whisper while awaiting First IDR (NEVER solid emerald, #43)
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                self.ribbons.push_disc(
                    38.0,
                    34.0,
                    4.8,
                    [0.655, 0.953, 0.816, (0.48 + 0.36 * conn_breath) * a],
                );
            } else if f.carplay_status == CarPlayLinkStatus::Fault {
                // Calm amber (#F59E0B) indicator on radio / MFi fault (#28)
                self.ribbons
                    .push_disc(38.0, 34.0, 5.0, [0.961, 0.620, 0.043, a]);
            } else {
                self.ribbons
                    .push_disc(38.0, 34.0, 4.8, [0.357, 0.396, 0.463, a]);
            }
            let wifi_col = if f.carplay_live {
                [0.945, 0.961, 0.976, 0.92 * a]
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                [0.655, 0.953, 0.816, (0.62 + 0.24 * conn_breath) * a]
            } else {
                [0.580, 0.639, 0.722, day_mix(0.45, 0.68, f.day_w) * a]
            };
            self.ribbons.push_wifi_icon(66.0, 34.0, 1.0, wifi_col);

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
                    (764.0 - clock_rendered_w - 24.0).min(672.0)
                } else {
                    764.0
                };
                self.text.push_text(
                    self.str_buf.as_str(),
                    date_x,
                    35.0,
                    FontWeight::Regular,
                    19.0,
                    TextAlign::Right,
                    [0.769, 0.816, 0.871, day_mix(0.74, 0.90, f.day_w) * a],
                );
            }
        }

        // 3. Sub-screen unified top-left `<` chevron (Settings, FM/USB, CarPlayStandby)
        if sub_w > 0.02 {
            let a = vis * sub_w;
            self.ribbons
                .push_back_chevron([1.0, 1.0, 1.0, day_mix(0.84, 0.95, f.day_w) * a]);
        }

        // 3b. Top-right CarPlay dot/Wi-Fi + optional active call timer (Settings & FM/USB)
        if sub_non_standby_w > 0.02 {
            let a = vis * sub_non_standby_w;
            let dot_col = if f.carplay_live {
                [0.133, 0.773, 0.369, a]
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                [0.655, 0.953, 0.816, (0.48 + 0.36 * conn_breath) * a]
            } else if f.carplay_status == CarPlayLinkStatus::Fault {
                [0.961, 0.620, 0.043, a]
            } else {
                [0.357, 0.396, 0.463, a]
            };
            self.ribbons.push_disc(654.0, 34.0, 4.6, dot_col);
            let wifi_col = if f.carplay_live {
                [0.945, 0.961, 0.976, 0.90 * a]
            } else if f.carplay_status == CarPlayLinkStatus::Connecting {
                let conn_breath = 0.5 + 0.5 * (f.time_s * 5.3407).sin();
                [0.655, 0.953, 0.816, (0.62 + 0.24 * conn_breath) * a]
            } else {
                [0.580, 0.639, 0.722, day_mix(0.45, 0.68, f.day_w) * a]
            };
            self.ribbons.push_wifi_icon(678.0, 34.0, 0.94, wifi_col);

            // Quiet emerald active-call timer centered at (400, 34) when visiting FM/Settings mid-call
            if let Some(call_secs) = f.active_call_secs {
                let breath = 0.5 + 0.5 * (f.time_s * 1.8).sin();
                format_mm_ss(&mut self.str_buf, call_secs as f32);
                let txt_w = self.text.measure_width(self.str_buf.as_str(), FontWeight::Medium, 20.0);
                let total_w = 9.0 + 10.0 + txt_w;
                let left_x = 400.0 - total_w * 0.5;
                let dot_x = left_x + 4.5;
                self.ribbons.push_disc(
                    dot_x,
                    34.0,
                    8.5 + 1.5 * breath,
                    [0.133, 0.773, 0.369, (0.14 + 0.14 * breath) * a],
                );
                self.ribbons
                    .push_disc(dot_x, 34.0, 4.5, [0.133, 0.773, 0.369, a]);
                self.text.push_text(
                    self.str_buf.as_str(),
                    left_x + 19.0,
                    34.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Left,
                    [0.655, 0.953, 0.816, a],
                );
            }
        }

        // 4. FM / USB source switch header
        if fw > 0.02 {
            let a = vis * fw;
            let is_usb = f.audio_source == AudioSource::Usb;
            let dim_src = day_mix(0.38, 0.62, f.day_w);
            self.text.push_text(
                "FM",
                74.0,
                34.0,
                if !is_usb { FontWeight::Medium } else { FontWeight::Regular },
                22.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, (if !is_usb { 1.0 } else { dim_src }) * a],
            );
            self.text.push_text(
                "USB",
                132.0,
                34.0,
                if is_usb { FontWeight::Medium } else { FontWeight::Regular },
                22.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, (if is_usb { 1.0 } else { dim_src }) * a],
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
                    642.0,
                    34.0,
                    FontWeight::Regular,
                    18.0,
                    TextAlign::Right,
                    [0.769, 0.816, 0.871, day_mix(0.74, 0.90, f.day_w) * a],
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

        // 1. Scissor-clipped (`x=528..800`, 272x480) curved frosted optical right wing
        if m.veil_a > 0.005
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
            let pearl_w = f.vol_pearl_w.clamp(0.0, 1.0);
            let live_vis = 1.0 - f.vol_mute_s.clamp(0.0, 1.0);
            let raw_norm = f.vol_norm.clamp(0.0, 1.0);
            let surge = f.vol_energy.clamp(0.0, 1.0);
            let tip_alpha = if live_vis > 0.02 && raw_norm > 0.02 {
                (0.045 + 0.035 * surge) * live_vis * (1.0 - pearl_w) * m.veil_a
            } else {
                0.0
            };
            let tip_y = 392.0 - raw_norm * 304.0;
            let accent = concept7_night_accent(f.vol_stream);
            let gl = &self.gl;
            unsafe {
                (gl.enable)(GL_SCISSOR_TEST);
                (gl.scissor)(528, 0, 272, SCREEN_H as GLsizei);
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
                (gl.uniform_4f)(vol_veil.u_tip_glow, 758.0, tip_y, tip_alpha, 0.0);
                (gl.uniform_3f)(vol_veil.u_accent_rgb, accent[0], accent[1], accent[2]);
                self.draw_static_2d_strip(self.vbo_vol_strip);
                (gl.disable)(GL_SCISSOR_TEST);
            }
            self.last_stats.draw_calls += 1;
        }

        // 2. Pure Borderless Sculpted 8px Right Crescent + Living 40px Floating Stream Icon (ZERO text!)
        self.ribbons.clear();
        self.ribbons.push_volume_crescent(f, &m);
        self.ribbons.push_volume_stream_icon(f, &m);
        self.flush_ribbons(&ORTHO_800X480, false);
    }
}
