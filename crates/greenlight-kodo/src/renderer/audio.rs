//! PASS 7: FM Radio & USB Music audio player 3D plane (Z=2).

use core::fmt::Write;

use super::{KodoRenderer, day_mix, format_mm_ss};
use crate::layout::{AUDIO_WAVE_X0, usb_track_center_x};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::{RibbonBatcher, smoothstep};
use crate::state::{
    AudioSource, FmMode, KodoEngine, KodoFrameState, UsbDriveState, freq_to_x, preset_center_x,
};
use crate::tokens::{
    EDGE_MARGIN_LEFT_X, EDGE_MARGIN_RIGHT_X, FONT_ACTION, FONT_BODY, FONT_BODY_LG, FONT_CAPTION,
    FONT_CTA, FONT_HEADING, FONT_MICRO, FONT_TITLE, HINGE_HOME_Y, RGB_MINT_BRIGHT, RGB_MINT_GLOW,
    RGB_SILVER_COOL, RGB_TEXT_BODY, RGB_TEXT_HINT, RGB_TEXT_MUTED, RGB_WHITE, SCREEN_CENTER_X,
    SUB_HORIZON_Y, rgba,
};

impl KodoRenderer {
    pub(super) fn draw_fm_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        fm_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_fm.to_mvp_800x480();
        let plane_alpha = ui_vis * smoothstep(0.50, 0.90, f.screen_w[2]);
        let is_usb = f.audio_source == AudioSource::Usb;
        let is_fine = !is_usb && f.fm_mode == FmMode::FineTune;
        let fm_only = 1.0 - f.usb_w;

        self.ribbons.clear();
        self.text.clear();

        // 1. 7-strand audio-breathing woven silk wave
        let usb_empty = is_usb && engine.usb_tracks().is_empty();
        let live_amp = if usb_empty {
            0.14
        } else {
            f.fm_energy * (0.86 + 0.34 * f.audio_rms)
        };
        let fine_tint = (f.fm_fine_w * fm_only).clamp(0.0, 1.0);
        let fm_rgb = if usb_empty {
            [0.64, 0.78, 0.96]
        } else {
            [
                0.95 + (0.72 - 0.95) * fine_tint,
                0.95,
                0.96 + (0.84 - 0.96) * fine_tint,
            ]
        };
        self.ribbons.push_woven_silk_wave(
            266.0,
            if usb_empty { 400.0 } else { f.fm_needle_x },
            live_amp,
            f.time_s,
            fm_rgb,
            f.cp_wave,
            (if usb_empty { 0.85 } else { 1.0 }) * fm_vis * day_boost,
        );

        // 2. Vertical optical needle + aura (suppressed on empty USB drive!)
        if !usb_empty {
            self.ribbons.push_gaussian_aura(
                f.fm_needle_x,
                266.0,
                80.0,
                52.0,
                [
                    (f.col_a[0] + 0.24).min(1.0),
                    (f.col_a[1] + 0.24).min(1.0),
                    (f.col_a[2] + 0.24).min(1.0),
                    (0.14 + 0.14 * f.fm_fine_w) * fm_vis * day_boost,
                ],
            );
            self.ribbons.push_gradient_rect(
                f.fm_needle_x - 1.2,
                204.0,
                f.fm_needle_x + 1.2,
                266.0,
                [fm_rgb[0], fm_rgb[1], fm_rgb[2], 0.0],
                [
                    fm_rgb[0],
                    fm_rgb[1],
                    fm_rgb[2],
                    (0.78 + 0.22 * f.fm_fine_w) * fm_vis * day_boost,
                ],
            );
            self.ribbons.push_gradient_rect(
                f.fm_needle_x - 1.2,
                266.0,
                f.fm_needle_x + 1.2,
                328.0,
                [
                    fm_rgb[0],
                    fm_rgb[1],
                    fm_rgb[2],
                    (0.78 + 0.22 * f.fm_fine_w) * fm_vis * day_boost,
                ],
                [fm_rgb[0], fm_rgb[1], fm_rgb[2], 0.0],
            );
        }

        // 3. 6 starlight preset nodes riding directly on the live wave (FM mode)
        let presets = engine.fm_presets();
        if fm_only > 0.02 {
            let node_xs = [70.7f32, 119.2, 174.7, 230.1, 313.3, 562.9];
            for (idx, &nx) in node_xs.iter().enumerate() {
                let actual_x = presets.get(idx).map(|p| freq_to_x(p.freq)).unwrap_or(nx);
                let ny = RibbonBatcher::silk_wave_y(
                    actual_x,
                    HINGE_HOME_Y,
                    f.fm_needle_x,
                    live_amp,
                    f.time_s,
                );
                let boost = (-(f.fm_needle_x - actual_x).abs() * 0.12).exp();
                let a_base = fm_only * fm_vis * day_boost * 0.92;
                self.ribbons.push_radial_glow(
                    actual_x,
                    ny,
                    22.0,
                    0.14,
                    [
                        fm_rgb[0],
                        fm_rgb[1],
                        fm_rgb[2],
                        (0.14 + 0.22 * boost) * a_base,
                    ],
                );
                self.ribbons.push_radial_glow(
                    actual_x,
                    ny,
                    9.0,
                    0.58,
                    [1.0, 1.0, 1.0, (0.55 + 0.45 * boost) * a_base],
                );
            }

            // Active preset floor focus beam + soft glow
            let p_vis = (1.0 - f.fm_fine_w) * fm_only * fm_vis;
            if p_vis > 0.01 {
                self.ribbons.push_gaussian_aura(
                    f.fm_preset_x,
                    398.0,
                    68.0,
                    40.0,
                    [
                        (f.col_a[0] + 0.22).min(1.0),
                        (f.col_a[1] + 0.22).min(1.0),
                        (f.col_a[2] + 0.22).min(1.0),
                        0.12 * p_vis,
                    ],
                );
                self.ribbons.push_tapered_h_beam(
                    f.fm_preset_x,
                    438.0,
                    54.0,
                    1.5,
                    4.4,
                    1.25,
                    [0.96, 0.98, 1.0, 0.68 * p_vis * day_boost],
                    20,
                );
            }
        }

        // 4. Typography (FM Radio OR USB Lossless Audio / Honest Empty USB State)
        if is_usb {
            let tracks = engine.usb_tracks();
            if let Some(trk) = tracks.get(f.usb_idx) {
                self.text.push_truncated(
                    trk.title.as_str(),
                    560.0,
                    34.0,
                    118.0,
                    FontWeight::Medium,
                    48.0,
                    TextAlign::Left,
                    [1.0, 1.0, 1.0, plane_alpha],
                );
                self.str_buf.clear();
                if !trk.artist.is_empty() && !trk.album.is_empty() {
                    let _ = write!(
                        self.str_buf,
                        "{}  ·  {}",
                        trk.artist.as_str(),
                        trk.album.as_str()
                    );
                } else if !trk.artist.is_empty() {
                    let _ = write!(self.str_buf, "{}", trk.artist.as_str());
                } else if !trk.album.is_empty() {
                    let _ = write!(self.str_buf, "{}", trk.album.as_str());
                }
                if !self.str_buf.as_str().is_empty() {
                    self.text.push_truncated(
                        self.str_buf.as_str(),
                        680.0,
                        34.0,
                        166.0,
                        FontWeight::Regular,
                        26.0,
                        TextAlign::Left,
                        [
                            0.840,
                            0.878,
                            0.925,
                            day_mix(0.84, 0.95, f.day_w) * plane_alpha,
                        ],
                    );
                }
                let play_col = if f.usb_playing {
                    rgba(RGB_MINT_GLOW, plane_alpha)
                } else {
                    [
                        0.820,
                        0.858,
                        0.906,
                        day_mix(0.76, 0.90, f.day_w) * plane_alpha,
                    ]
                };
                self.text.push_text(
                    if f.usb_playing { "Playing" } else { "Paused" },
                    EDGE_MARGIN_RIGHT_X,
                    122.0,
                    FontWeight::Medium,
                    FONT_CAPTION,
                    TextAlign::Right,
                    play_col,
                );

                // Elapsed / Total MM:SS
                let tcol = [
                    0.820,
                    0.858,
                    0.906,
                    day_mix(0.76, 0.90, f.day_w) * plane_alpha,
                ];
                format_mm_ss(&mut self.str_buf, f.usb_pos_s);
                self.text.push_text(
                    self.str_buf.as_str(),
                    AUDIO_WAVE_X0,
                    SUB_HORIZON_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Left,
                    tcol,
                );
                format_mm_ss(&mut self.str_buf, trk.dur_s);
                self.text.push_text(
                    self.str_buf.as_str(),
                    EDGE_MARGIN_RIGHT_X,
                    SUB_HORIZON_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Right,
                    tcol,
                );

                for (i, t_item) in tracks.iter().take(4).enumerate() {
                    let cx = usb_track_center_x(i);
                    let is_cur = i == f.usb_idx;
                    let (tw, tsz, tc) = if is_cur {
                        (
                            FontWeight::Medium,
                            FONT_BODY_LG,
                            rgba(RGB_WHITE, plane_alpha),
                        )
                    } else {
                        (
                            FontWeight::Regular,
                            FONT_MICRO,
                            [
                                0.820,
                                0.863,
                                0.910,
                                day_mix(0.58, 0.78, f.day_w) * plane_alpha,
                            ],
                        )
                    };
                    self.text.push_truncated(
                        t_item.title.as_str(),
                        174.0,
                        cx,
                        386.0,
                        tw,
                        tsz,
                        TextAlign::Center,
                        tc,
                    );
                    if !t_item.artist.is_empty() {
                        let ac = if is_cur {
                            [
                                0.886,
                                0.918,
                                0.957,
                                day_mix(0.86, 0.96, f.day_w) * plane_alpha,
                            ]
                        } else {
                            [
                                0.720,
                                0.772,
                                0.835,
                                day_mix(0.54, 0.74, f.day_w) * plane_alpha,
                            ]
                        };
                        self.text.push_truncated(
                            t_item.artist.as_str(),
                            174.0,
                            cx,
                            420.0,
                            FontWeight::Regular,
                            FONT_MICRO,
                            TextAlign::Center,
                            ac,
                        );
                    }
                }
            } else {
                // Honest calm USB Empty / Unplugged state (#29)
                let (headline, hint) = match f.usb_drive_state {
                    UsbDriveState::Unplugged => (
                        "No USB Drive Connected",
                        "Insert USB drive with FLAC, MP3, or WAV",
                    ),
                    UsbDriveState::MountedEmpty | UsbDriveState::Ready => (
                        "No Audio Files Found",
                        "Supported formats: FLAC, MP3, WAV, M4A",
                    ),
                };
                self.text.push_text(
                    headline,
                    SCREEN_CENTER_X,
                    196.0,
                    FontWeight::Medium,
                    FONT_HEADING,
                    TextAlign::Center,
                    rgba(RGB_WHITE, plane_alpha),
                );
                self.text.push_text(
                    hint,
                    SCREEN_CENTER_X,
                    SUB_HORIZON_Y,
                    FontWeight::Regular,
                    FONT_CAPTION,
                    TextAlign::Center,
                    rgba(RGB_TEXT_HINT, day_mix(0.86, 0.96, f.day_w) * plane_alpha),
                );
            }
        } else {
            // FM Radio Hero & Honest Live RDS (never fabricates LA station names!)
            self.str_buf.clear();
            let _ = write!(self.str_buf, "{:.1}", f.tuned_freq);
            let freq_w = self
                .text
                .measure_width(self.str_buf.as_str(), FontWeight::Medium, 76.0);
            self.text.push_text(
                self.str_buf.as_str(),
                EDGE_MARGIN_LEFT_X,
                134.0,
                FontWeight::Medium,
                76.0,
                TextAlign::Left,
                rgba(RGB_WHITE, plane_alpha),
            );
            self.text.push_text(
                "MHz",
                EDGE_MARGIN_LEFT_X + freq_w + 10.0,
                148.0,
                FontWeight::Regular,
                FONT_ACTION,
                TextAlign::Left,
                rgba(RGB_TEXT_MUTED, day_mix(0.80, 0.94, f.day_w) * plane_alpha),
            );

            let live_rds = engine.live_rds().filter(|r| {
                ((r.freq_khz as f32 / 1000.0) - f.tuned_freq).abs() < 0.06
                    && (!r.ps.as_str().is_empty()
                        || !r.pty.as_str().is_empty()
                        || !r.rt.as_str().is_empty())
            });
            let (ps, pty, rt) = if let Some(rds) = live_rds {
                let ps = if !rds.ps.as_str().is_empty() {
                    rds.ps.as_str()
                } else if rds.stereo {
                    "FM STEREO"
                } else {
                    "FM"
                };
                let pty = if !rds.pty.as_str().is_empty() {
                    rds.pty.as_str()
                } else {
                    "RDS"
                };
                let rt = rds.rt.as_str();
                (ps, pty, rt)
            } else {
                (
                    "FM STEREO",
                    if is_fine { "FINE TUNE" } else { "PRESETS" },
                    "",
                )
            };

            let ps_w = self.text.measure_width(ps, FontWeight::Medium, FONT_TITLE);
            self.text.push_text(
                ps,
                EDGE_MARGIN_RIGHT_X,
                108.0,
                FontWeight::Medium,
                FONT_TITLE,
                TextAlign::Right,
                rgba(RGB_WHITE, plane_alpha),
            );
            let pty_col = if is_fine {
                rgba(RGB_MINT_GLOW, plane_alpha)
            } else {
                rgba(RGB_SILVER_COOL, day_mix(0.78, 0.92, f.day_w) * plane_alpha)
            };
            if !pty.is_empty() {
                self.text.push_text(
                    pty,
                    EDGE_MARGIN_RIGHT_X - ps_w - 14.0,
                    112.0,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Right,
                    pty_col,
                );
            }
            if !rt.is_empty() {
                self.text.push_wrapped(
                    rt,
                    440.0,
                    2,
                    31.0,
                    EDGE_MARGIN_RIGHT_X,
                    152.0,
                    FontWeight::Regular,
                    FONT_BODY_LG,
                    TextAlign::Right,
                    rgba(RGB_TEXT_BODY, day_mix(0.90, 0.97, f.day_w) * plane_alpha),
                );
            }

            // Frequency scale numerals (88, 92, 96, 100, 104, 108)
            for freq_tick in [88u32, 92, 96, 100, 104, 108] {
                let x = freq_to_x(freq_tick as f32);
                let near = (x - f.fm_needle_x).abs() < 44.0;
                let col = if near {
                    rgba(RGB_WHITE, plane_alpha)
                } else {
                    rgba(RGB_SILVER_COOL, day_mix(0.58, 0.78, f.day_w) * plane_alpha)
                };
                self.str_buf.clear();
                let _ = write!(self.str_buf, "{freq_tick}");
                self.text.push_text(
                    self.str_buf.as_str(),
                    x,
                    SUB_HORIZON_Y,
                    FontWeight::Regular,
                    FONT_MICRO,
                    TextAlign::Center,
                    col,
                );
            }

            if is_fine {
                let fine_col = rgba(RGB_MINT_BRIGHT, plane_alpha);
                self.text.push_text(
                    "‹",
                    f.fm_needle_x - 30.0,
                    HINGE_HOME_Y,
                    FontWeight::Regular,
                    FONT_ACTION,
                    TextAlign::Center,
                    fine_col,
                );
                self.text.push_text(
                    "›",
                    f.fm_needle_x + 30.0,
                    HINGE_HOME_Y,
                    FontWeight::Regular,
                    FONT_ACTION,
                    TextAlign::Center,
                    fine_col,
                );
            }

            // 6 borderless bottom presets
            let preset_dim = if is_fine {
                day_mix(0.44, 0.62, f.day_w)
            } else {
                1.0
            };
            for (i, p) in presets.iter().enumerate() {
                let cx = preset_center_x(i);
                let is_foc = !is_fine && i == f.preset_idx;
                let a = plane_alpha * preset_dim;
                self.str_buf.clear();
                let _ = write!(self.str_buf, "{:.1}", p.freq);
                let (fw, fsz, fcol) = if is_foc {
                    (FontWeight::Medium, FONT_CTA, rgba(RGB_WHITE, a))
                } else {
                    (
                        FontWeight::Regular,
                        FONT_BODY,
                        [0.835, 0.875, 0.918, day_mix(0.62, 0.80, f.day_w) * a],
                    )
                };
                let freq_y = if p.ps.is_empty() { 398.0 } else { 384.0 };
                self.text.push_text(
                    self.str_buf.as_str(),
                    cx,
                    freq_y,
                    fw,
                    fsz,
                    TextAlign::Center,
                    fcol,
                );

                if !p.ps.is_empty() {
                    let (pw, pcol) = if is_foc {
                        (
                            FontWeight::Medium,
                            rgba(RGB_WHITE, day_mix(0.92, 0.98, f.day_w) * a),
                        )
                    } else {
                        (
                            FontWeight::Regular,
                            [0.740, 0.792, 0.850, day_mix(0.60, 0.78, f.day_w) * a],
                        )
                    };
                    self.text
                        .push_text(p.ps, cx, 418.0, pw, FONT_MICRO, TextAlign::Center, pcol);
                }
            }
        }

        self.flush_ribbons(&mvp, false);
        self.flush_text(&mvp, false);
    }
}
