//! PASS 7b: CarPlay Standby & First-Time Pairing 3D plane (Z=2, `#28`).

use core::fmt::Write;

use super::{day_mix, KodoRenderer};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::smoothstep;
use crate::state::{
    CarPlayLinkStatus, KodoEngine, KodoFrameState, StandbyMode, PAIRING_WINDOW_SECS,
    STANDBY_ROW_PITCH, STANDBY_ROW_TOP,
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
        let alpha = ui_vis * smoothstep(0.04, 0.58, f.standby_w);

        self.ribbons.clear();
        self.text.clear();

        match f.standby_mode {
            StandbyMode::Pairing => {
                // Mode 1: 120 s Timed Bluetooth Discoverability (#60a: Bluetooth rune in #7DD3FC)
                let em_rgb = if f.pairing_active {
                    [0.490, 0.827, 0.988]
                } else {
                    [0.745, 0.800, 0.870]
                };
                self.ribbons.push_bt_pairing_emblem(
                    400.0,
                    148.0,
                    1.0,
                    f.time_s,
                    f.pairing_active,
                    em_rgb,
                    standby_vis * day_boost,
                );
                self.text.push_text(
                    "Pair iPhone",
                    400.0,
                    216.0,
                    FontWeight::Medium,
                    36.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );

                // Curved Horizon Line (y=266) with draining 120 s emerald-silver progress whisper
                let frac = if f.pairing_active {
                    (f.pairing_remaining_s / PAIRING_WINDOW_SECS).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                self.ribbons.push_tinted_curved_horizon(
                    266.0,
                    19.0,
                    [0.525, 0.937, 0.760],
                    Some(frac),
                    standby_vis,
                    day_boost,
                );

                // Instructions below horizon (note: '›' U+203A is baked in Inter MSDF!)
                self.text.push_text(
                    "On iPhone: Settings  ›  Bluetooth",
                    400.0,
                    314.0,
                    FontWeight::Regular,
                    22.0,
                    TextAlign::Center,
                    [0.886, 0.910, 0.941, day_mix(0.90, 0.98, f.day_w) * alpha],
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
                    400.0,
                    348.0,
                    FontWeight::Regular,
                    20.0,
                    TextAlign::Center,
                    [0.580, 0.639, 0.722, day_mix(0.84, 0.96, f.day_w) * alpha],
                );

                // Bottom open-space action (zero box, tapered underline, optically centered on x=400)
                if f.pairing_active {
                    let rem = crate::state::format_mm_ss(f.pairing_remaining_s.ceil());
                    self.text.push_text(
                        rem.as_str(),
                        346.0,
                        416.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Right,
                        [0.580, 0.639, 0.722, day_mix(0.82, 0.94, f.day_w) * alpha],
                    );
                    self.text.push_text(
                        "·",
                        366.0,
                        416.0,
                        FontWeight::Regular,
                        20.0,
                        TextAlign::Center,
                        [0.580, 0.639, 0.722, 0.60 * alpha],
                    );
                    self.text.push_text(
                        "Cancel",
                        434.0,
                        416.0,
                        FontWeight::Medium,
                        24.0,
                        TextAlign::Center,
                        [1.0, 1.0, 1.0, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        434.0,
                        438.0,
                        56.0,
                        1.4,
                        4.2,
                        1.25,
                        [0.95, 0.98, 1.0, 0.72 * standby_vis * day_boost],
                        24,
                    );
                } else {
                    self.text.push_text(
                        "Discoverability Paused",
                        400.0,
                        384.0,
                        FontWeight::Regular,
                        19.0,
                        TextAlign::Center,
                        [0.796, 0.835, 0.882, 0.78 * alpha],
                    );
                    self.text.push_text(
                        "Pair Again",
                        400.0,
                        424.0,
                        FontWeight::Medium,
                        25.0,
                        TextAlign::Center,
                        [0.655, 0.953, 0.816, alpha],
                    );
                    self.ribbons.push_tapered_h_beam(
                        400.0,
                        446.0,
                        72.0,
                        1.4,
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
                let connecting_dev = devices.iter().find(|d| d.connecting);
                self.ribbons.push_pairing_emblem(
                    400.0,
                    108.0,
                    0.78,
                    f.time_s,
                    connecting_dev.is_some(),
                    [0.655, 0.953, 0.816],
                    0.85 * standby_vis * day_boost,
                );
                self.str_buf.clear();
                if let Some(dev) = connecting_dev {
                    let _ = write!(self.str_buf, "Connecting to {}…", dev.name.as_str());
                } else if f.carplay_status == CarPlayLinkStatus::Connecting
                    && !f.carplay_device_name.is_empty()
                {
                    let _ = write!(self.str_buf, "Connecting to {}…", f.carplay_device_name.as_str());
                } else {
                    let _ = write!(self.str_buf, "CarPlay Standby");
                }
                self.text.push_truncated(
                    self.str_buf.as_str(),
                    700.0,
                    400.0,
                    148.0,
                    FontWeight::Medium,
                    24.0,
                    TextAlign::Center,
                    [1.0, 1.0, 1.0, alpha],
                );

                // Curved Horizon Ridge at y=178
                self.ribbons.push_tinted_curved_horizon(
                    178.0,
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
                    320.0,
                    36.0,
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
                        (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, alpha])
                    } else {
                        (
                            FontWeight::Regular,
                            22.0,
                            [0.910, 0.941, 0.973, day_mix(0.78, 0.90, f.day_w) * alpha],
                        )
                    };
                    if let Some(dev) = devices.get(i) {
                        let name_max_w = if is_foc || dev.connecting { 410.0 } else { 460.0 };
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
                                636.0,
                                y,
                                FontWeight::Medium,
                                19.0,
                                TextAlign::Right,
                                [0.655, 0.953, 0.816, alpha],
                            );
                            self.ribbons.push_segment(
                                652.0,
                                y - 9.0,
                                652.0,
                                y + 9.0,
                                1.2,
                                [1.0, 1.0, 1.0, 0.22 * alpha],
                                false,
                            );
                            let cancel_a = if is_foc {
                                alpha
                            } else {
                                day_mix(0.82, 0.92, f.day_w) * alpha
                            };
                            self.text.push_text(
                                "Cancel",
                                736.0,
                                y,
                                FontWeight::Medium,
                                20.0,
                                TextAlign::Right,
                                [1.0, 1.0, 1.0, cancel_a],
                            );
                            if is_foc {
                                self.ribbons.push_tapered_h_beam(
                                    704.0,
                                    y + 22.0,
                                    29.0,
                                    1.4,
                                    3.6,
                                    1.25,
                                    [0.95, 0.98, 1.0, 0.78 * standby_vis * day_boost],
                                    16,
                                );
                            }
                        } else if is_foc {
                            // Focused non-connecting row: "Connect"/"Connected" | "Forget"
                            let (pri_txt, pri_w, pri_col) = if dev.connected {
                                (
                                    "Connected",
                                    FontWeight::Medium,
                                    [0.525, 0.937, 0.675, alpha],
                                )
                            } else if !f.row_forget_focus {
                                ("Connect", FontWeight::Medium, [1.0, 1.0, 1.0, alpha])
                            } else {
                                (
                                    "Connect",
                                    FontWeight::Regular,
                                    [0.796, 0.835, 0.882, day_mix(0.76, 0.88, f.day_w) * alpha],
                                )
                            };
                            self.text.push_text(
                                pri_txt,
                                636.0,
                                y,
                                pri_w,
                                19.0,
                                TextAlign::Right,
                                pri_col,
                            );
                            self.ribbons.push_segment(
                                652.0,
                                y - 9.0,
                                652.0,
                                y + 9.0,
                                1.2,
                                [1.0, 1.0, 1.0, 0.22 * alpha],
                                false,
                            );
                            let (fgt_w, fgt_col) = if f.row_forget_focus {
                                (FontWeight::Medium, [0.992, 0.902, 0.541, alpha])
                            } else {
                                (
                                    FontWeight::Regular,
                                    [0.992, 0.860, 0.560, day_mix(0.76, 0.88, f.day_w) * alpha],
                                )
                            };
                            self.text.push_text(
                                "Forget",
                                736.0,
                                y,
                                fgt_w,
                                19.0,
                                TextAlign::Right,
                                fgt_col,
                            );
                            if f.row_forget_focus {
                                self.ribbons.push_tapered_h_beam(
                                    705.0,
                                    y + 22.0,
                                    27.0,
                                    1.4,
                                    3.6,
                                    1.25,
                                    [0.992, 0.840, 0.480, 0.84 * standby_vis * day_boost],
                                    16,
                                );
                            }
                        } else {
                            // Unfocused non-connecting row: clean minimal zero-clutter status
                            let (st_txt, st_col) = if dev.connected {
                                ("Connected", [0.525, 0.937, 0.675, alpha])
                            } else {
                                (
                                    "Connect  ›",
                                    [0.804, 0.851, 0.902, day_mix(0.80, 0.92, f.day_w) * alpha],
                                )
                            };
                            self.text.push_text(
                                st_txt,
                                736.0,
                                y,
                                if dev.connected {
                                    FontWeight::Medium
                                } else {
                                    FontWeight::Regular
                                },
                                20.0,
                                TextAlign::Right,
                                st_col,
                            );
                        }
                    } else {
                        // Final row: "Pair New iPhone ›"
                        let pair_col = if is_foc {
                            [0.655, 0.953, 0.816, alpha]
                        } else {
                            [0.820, 0.920, 0.880, day_mix(0.78, 0.90, f.day_w) * alpha]
                        };
                        self.text.push_text(
                            "Pair New iPhone",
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
                            24.0,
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
                    34.0,
                    0.10,
                    [0.961, 0.620, 0.043, 0.24 * standby_vis * day_boost],
                );
                self.ribbons
                    .push_disc(400.0, 134.0, 6.5, [0.961, 0.620, 0.043, alpha]);
                self.text.push_text(
                    "CarPlay Unavailable",
                    400.0,
                    186.0,
                    FontWeight::Medium,
                    34.0,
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
                    304.0,
                    FontWeight::Regular,
                    21.0,
                    TextAlign::Center,
                    [0.796, 0.835, 0.882, alpha],
                );
                self.text.push_text(
                    "Retry CarPlay",
                    400.0,
                    378.0,
                    FontWeight::Medium,
                    26.0,
                    TextAlign::Center,
                    [0.992, 0.902, 0.541, alpha],
                );
                self.ribbons.push_tapered_h_beam(
                    400.0,
                    404.0,
                    88.0,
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
