//! PASS 7b: CarPlay Standby & First-Time Pairing 3D plane (Z=2, `#28`).

use core::fmt::Write;

use super::{KodoRenderer, day_mix};
use crate::layout::{PAIRING_CTA_RETRY_Y, PAIRING_CTA_STOP_Y, STANDBY_RIDGE_Y};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::smoothstep;
use crate::state::{
    CarPlayLinkStatus, KodoEngine, KodoFrameState, PAIRING_WINDOW_SECS, STANDBY_ROW_PITCH,
    STANDBY_ROW_TOP, StandbyMode,
};
use crate::tokens::{
    FONT_ACTION, FONT_BODY_LG, FONT_HERO_PAIR, FONT_MICRO, FONT_SUBHEAD, HINGE_HOME_Y,
    RGB_ICE_CYAN, RGB_MINT_GLOW, RGB_TEXT_BODY, RGB_TEXT_HINT, RGB_TEXT_SUB, RGB_WHITE,
    SCREEN_CENTER_X, STROKE_HAIRLINE, rgba,
};

impl KodoRenderer {
    /// PASS 7b: CarPlay Standby & First-Time Pairing 3D Plane (Z=2, #28).
    /// Same 18 deg / 240 ms horizon unfold as FM & Settings; zero-box obsidian architecture.
    pub(super) fn draw_carplay_standby_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        standby_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_standby.to_mvp_800x480();
        let alpha = ui_vis * smoothstep(0.50, 0.90, f.standby_w);

        self.ribbons.clear();
        self.text.clear();

        match f.standby_mode {
            StandbyMode::Pairing => {
                // Mode 1: 120 s Timed Bluetooth Discoverability (#60a: Bluetooth rune in #7DD3FC)
                let em_rgb = if f.pairing_active {
                    RGB_ICE_CYAN
                } else {
                    [0.745, 0.800, 0.870]
                };
                self.ribbons.push_bt_pairing_emblem(
                    SCREEN_CENTER_X,
                    142.0,
                    1.18,
                    f.time_s,
                    f.pairing_active,
                    em_rgb,
                    standby_vis * day_boost,
                );
                self.text.push_text(
                    "Pair Phone",
                    SCREEN_CENTER_X,
                    214.0,
                    FontWeight::Medium,
                    FONT_HERO_PAIR,
                    TextAlign::Center,
                    rgba(RGB_WHITE, alpha),
                );

                // Curved Horizon Line (y=266) with draining 120 s sapphire-ice progress whisper
                let frac = if f.pairing_active {
                    (f.pairing_remaining_s / PAIRING_WINDOW_SECS).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                self.ribbons.push_tinted_curved_horizon(
                    HINGE_HOME_Y,
                    19.0,
                    RGB_ICE_CYAN,
                    Some(frac),
                    standby_vis,
                    day_boost,
                );

                // Instructions below horizon (note: '›' U+203A is baked in Inter MSDF!)
                self.text.push_text(
                    "On phone: Settings  ›  Bluetooth",
                    SCREEN_CENTER_X,
                    314.0,
                    FontWeight::Regular,
                    FONT_BODY_LG,
                    TextAlign::Center,
                    rgba(RGB_TEXT_BODY, day_mix(0.92, 0.98, f.day_w) * alpha),
                );
                self.str_buf.clear();
                let bt_name = if f.bt_adapter_name.is_empty() {
                    "Mazda Greenlight"
                } else {
                    f.bt_adapter_name.as_str()
                };
                let _ = write!(self.str_buf, "Select \"{bt_name}\"");
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    720.0,
                    SCREEN_CENTER_X,
                    352.0,
                    FontWeight::Medium,
                    FONT_BODY_LG,
                    TextAlign::Center,
                    rgba(RGB_ICE_CYAN, day_mix(0.92, 1.0, f.day_w) * alpha),
                );

                // Bottom open-space action (zero box, tapered underline, optically centered on x=400)
                if f.pairing_active {
                    let rem = crate::state::format_mm_ss(f.pairing_remaining_s.ceil());
                    self.text.push_text(
                        rem.as_str(),
                        370.0,
                        PAIRING_CTA_STOP_Y,
                        FontWeight::Regular,
                        FONT_MICRO,
                        TextAlign::Right,
                        rgba(RGB_TEXT_HINT, day_mix(0.86, 0.96, f.day_w) * alpha),
                    );
                    self.text.push_text(
                        "·",
                        388.0,
                        PAIRING_CTA_STOP_Y,
                        FontWeight::Regular,
                        FONT_MICRO,
                        TextAlign::Center,
                        rgba(RGB_TEXT_HINT, 0.72 * alpha),
                    );
                    self.text.push_text(
                        "Stop",
                        440.0,
                        PAIRING_CTA_STOP_Y,
                        FontWeight::Medium,
                        FONT_ACTION,
                        TextAlign::Center,
                        rgba(RGB_WHITE, alpha),
                    );
                    self.ribbons.push_tapered_h_beam(
                        440.0,
                        PAIRING_CTA_STOP_Y + 22.0,
                        44.0,
                        STROKE_HAIRLINE,
                        4.2,
                        1.25,
                        [0.94, 0.97, 1.0, 0.82 * standby_vis * day_boost],
                        24,
                    );
                } else if f.pairing_expired {
                    self.text.push_text(
                        "Discoverability Paused",
                        SCREEN_CENTER_X,
                        384.0,
                        FontWeight::Regular,
                        FONT_MICRO,
                        TextAlign::Center,
                        rgba(RGB_TEXT_SUB, 0.86 * alpha),
                    );
                    self.text.push_text(
                        "Pair Again",
                        SCREEN_CENTER_X,
                        PAIRING_CTA_RETRY_Y,
                        FontWeight::Medium,
                        FONT_SUBHEAD,
                        TextAlign::Center,
                        rgba(RGB_MINT_GLOW, alpha),
                    );
                    self.ribbons.push_tapered_h_beam(
                        SCREEN_CENTER_X,
                        PAIRING_CTA_RETRY_Y + 22.0,
                        78.0,
                        STROKE_HAIRLINE,
                        4.4,
                        1.25,
                        [0.525, 0.937, 0.760, 0.80 * standby_vis * day_boost],
                        24,
                    );
                }
            }
            StandbyMode::DeviceList => {
                // Mode 2: Standby with 1+ Paired Phones
                let devices = engine.paired_devices();
                let connected_dev = devices
                    .iter()
                    .enumerate()
                    .find(|(i, _)| engine.is_device_carplay_connected(*i))
                    .map(|(_, d)| d);
                let connecting_dev = devices
                    .iter()
                    .enumerate()
                    .find(|(i, _)| engine.is_device_carplay_connecting(*i))
                    .map(|(_, d)| d);
                self.ribbons.push_pairing_emblem(
                    400.0,
                    104.0,
                    0.92,
                    f.time_s,
                    connecting_dev.is_some()
                        || (!f.carplay_live && f.carplay_status == CarPlayLinkStatus::Connecting),
                    [0.655, 0.953, 0.816],
                    0.88 * standby_vis * day_boost,
                );
                self.str_buf.clear();
                if let Some(conn) = connected_dev {
                    let _ = write!(self.str_buf, "Connected · {}", conn.name.as_str());
                } else if let Some(dev) = connecting_dev {
                    let _ = write!(self.str_buf, "Connecting to {}…", dev.name.as_str());
                } else if !f.carplay_live
                    && f.carplay_status == CarPlayLinkStatus::Connecting
                    && !f.carplay_device_name.is_empty()
                {
                    let _ = write!(
                        self.str_buf,
                        "Connecting to {}…",
                        f.carplay_device_name.as_str()
                    );
                } else {
                    let _ = write!(self.str_buf, "CarPlay Standby");
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    700.0,
                    400.0,
                    148.0,
                    FontWeight::Medium,
                    27.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );

                // Curved Horizon Ridge at y=178
                self.ribbons.push_tinted_curved_horizon(
                    STANDBY_RIDGE_Y,
                    8.0,
                    [0.92, 0.96, 1.0],
                    None,
                    standby_vis,
                    day_boost,
                );

                // Focus beam + soft aura smoothly tracking f.standby_row_y
                let total_rows = devices.len() + 1;
                let max_visible = 4usize;
                let scroll_top = f.standby_row_idx.saturating_sub(max_visible - 1);
                let scroll_px = (scroll_top as f32) * STANDBY_ROW_PITCH;
                let foc_y = f.standby_row_y - scroll_px;
                self.ribbons.push_gaussian_aura(
                    400.0,
                    foc_y,
                    190.0,
                    22.0,
                    [0.45, 0.72, 0.62, 0.14 * standby_vis * day_boost],
                );
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    foc_y + 28.0,
                    332.0,
                    1.35,
                    4.6,
                    1.25,
                    [0.94, 0.97, 1.0, 0.62 * standby_vis * day_boost],
                    44,
                );

                for i in scroll_top..(scroll_top + max_visible).min(total_rows) {
                    let y = STANDBY_ROW_TOP + ((i - scroll_top) as f32) * STANDBY_ROW_PITCH;
                    let is_foc = i == f.standby_row_idx;
                    if i + 1 < (scroll_top + max_visible).min(total_rows) {
                        self.ribbons.push_tapered_h_beam(
                            400.0,
                            y + STANDBY_ROW_PITCH * 0.5,
                            326.0,
                            1.55,
                            3.0,
                            1.45,
                            [0.88, 0.93, 1.0, 0.06 * standby_vis * day_boost],
                            32,
                        );
                    }
                    let (lw, lsz, lcol) = if is_foc {
                        (FontWeight::Medium, 29.0, [1.0, 1.0, 1.0, alpha])
                    } else {
                        (
                            FontWeight::Regular,
                            25.0,
                            [0.910, 0.941, 0.973, day_mix(0.84, 0.94, f.day_w) * alpha],
                        )
                    };
                    if let Some(dev) = devices.get(i) {
                        let is_cp_connected = engine.is_device_carplay_connected(i);
                        let is_cp_connecting = engine.is_device_carplay_connecting(i);
                        let name_max_w = if is_cp_connecting { 390.0 } else { 470.0 };
                        self.text.push_truncated(
                            dev.name.as_str(),
                            name_max_w,
                            64.0,
                            y,
                            lw,
                            lsz,
                            TextAlign::Left,
                            lcol,
                        );
                        if dev.connecting {
                            // 1-step non-destructive cancel directly in list ("Connecting… | Cancel")
                            self.text.push_text(
                                "Connecting…",
                                626.0,
                                y,
                                FontWeight::Medium,
                                22.0,
                                TextAlign::Right,
                                [0.655, 0.953, 0.816, alpha],
                            );
                            self.ribbons.push_segment(
                                644.0,
                                y - 10.0,
                                644.0,
                                y + 10.0,
                                1.4,
                                [1.0, 1.0, 1.0, 0.28 * alpha],
                                false,
                            );
                            let cancel_a = if is_foc {
                                alpha
                            } else {
                                day_mix(0.86, 0.95, f.day_w) * alpha
                            };
                            self.text.push_text(
                                "Cancel",
                                736.0,
                                y,
                                FontWeight::Medium,
                                23.0,
                                TextAlign::Right,
                                [1.0, 1.0, 1.0, cancel_a],
                            );
                            if is_foc {
                                self.ribbons.push_tapered_h_beam(
                                    700.0,
                                    y + 24.0,
                                    34.0,
                                    1.4,
                                    3.8,
                                    1.25,
                                    [0.95, 0.98, 1.0, 0.78 * standby_vis * day_boost],
                                    16,
                                );
                            }
                        } else if is_cp_connecting {
                            self.text.push_text(
                                "Connecting…",
                                736.0,
                                y,
                                FontWeight::Medium,
                                22.0,
                                TextAlign::Right,
                                [0.655, 0.953, 0.816, alpha],
                            );
                        } else if is_cp_connected {
                            // Clean Commander-first paired row: emerald "Connected ›" (Push opens CarPlay)
                            self.text.push_text(
                                "Connected  ›",
                                736.0,
                                y,
                                FontWeight::Medium,
                                24.0,
                                TextAlign::Right,
                                [0.525, 0.937, 0.675, alpha],
                            );
                        } else {
                            // Clean idle paired row: subtle chevron › (Push opens Connect / Forget / Cancel overlay)
                            let chev_col = if is_foc {
                                [1.0, 1.0, 1.0, alpha]
                            } else {
                                [0.835, 0.875, 0.922, day_mix(0.80, 0.90, f.day_w) * alpha]
                            };
                            self.text.push_text(
                                "›",
                                736.0,
                                y,
                                FontWeight::Medium,
                                28.0,
                                TextAlign::Right,
                                chev_col,
                            );
                        }
                    } else {
                        // Final row: "Pair New Phone ›"
                        let pair_col = if is_foc {
                            [0.655, 0.953, 0.816, alpha]
                        } else {
                            [0.820, 0.920, 0.880, day_mix(0.84, 0.94, f.day_w) * alpha]
                        };
                        self.text.push_text(
                            "Pair New Phone",
                            64.0,
                            y,
                            lw,
                            lsz,
                            TextAlign::Left,
                            pair_col,
                        );
                        self.text.push_text(
                            "›",
                            736.0,
                            y,
                            FontWeight::Medium,
                            28.0,
                            TextAlign::Right,
                            pair_col,
                        );
                    }
                }
            }
            StandbyMode::Fault => {
                // Mode 3: Calm Amber Hardware / Wi-Fi / MFi Fault
                self.ribbons.push_radial_glow(
                    400.0,
                    134.0,
                    36.0,
                    0.10,
                    [0.961, 0.620, 0.043, 0.24 * standby_vis * day_boost],
                );
                self.ribbons
                    .push_disc(400.0, 134.0, 7.2, [0.961, 0.620, 0.043, alpha]);
                self.text.push_text(
                    "CarPlay Unavailable",
                    400.0,
                    186.0,
                    FontWeight::Medium,
                    38.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );
                self.ribbons.push_tinted_curved_horizon(
                    266.0,
                    19.0,
                    [0.980, 0.800, 0.440],
                    None,
                    standby_vis,
                    day_boost,
                );
                let cause = if f.carplay_fault_reason.is_empty() {
                    "Wi-Fi / MFi Fault"
                } else {
                    f.carplay_fault_reason.as_str()
                };
                self.text.push_truncated(
                    cause,
                    700.0,
                    400.0,
                    306.0,
                    FontWeight::Regular,
                    24.0,
                    TextAlign::Center,
                    [0.835, 0.871, 0.914, alpha],
                );
                self.text.push_text(
                    "Retry CarPlay",
                    400.0,
                    378.0,
                    FontWeight::Medium,
                    29.0,
                    TextAlign::Center,
                    [0.992, 0.902, 0.541, alpha],
                );
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    406.0,
                    96.0,
                    1.4,
                    4.4,
                    1.25,
                    [0.992, 0.840, 0.480, 0.78 * standby_vis * day_boost],
                    28,
                );
            }
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }
}
