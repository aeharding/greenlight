//! PASS 8 / 8a / 8b: Unified Top Bar, Volume Veil, and Focus Confirmation overlays.

use core::fmt::Write;

use super::{day_mix, format_mm_ss, KodoRenderer, ORTHO_800X480};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::gl::*;
use crate::state::{
    format_ssp_passkey, AudioSource, AudioStream, CarPlayLinkStatus, ConfirmKind, KodoEngine,
    KodoFrameState,
};
use crate::{SCREEN_H, SCREEN_W};

impl KodoRenderer {
    /// PASS 8b: Reusable Zero-Box Focus Confirmation Overlay (#28 & #29).
    /// Used for 6-digit Bluetooth SSP comparison, Reboot to Stock Mazda, and Clear All Pairings.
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

        let is_ssp = matches!(kind, ConfirmKind::SspPasskey { .. });
        let horizon_rgb = if is_ssp {
            [0.64, 0.96, 0.82] // subtle emerald-silver tint
        } else {
            [0.98, 0.84, 0.56] // warm amber-silver tint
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
                let _ = write!(self.str_buf, "System Recovery");
            }
            ConfirmKind::ClearPairings => {
                let _ = write!(self.str_buf, "CarPlay  ·  Bluetooth");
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

        // 3. Hero focal (y=198): 68px Semibold 3+3 tabular digits for SSP; 34px Med question for Reboot/Clear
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
        }

        // 4. Curved Horizon Line (y=266, 1.57 px FWHM)
        self.ribbons
            .push_tinted_curved_horizon(266.0, 19.0, horizon_rgb, None, a, day_boost);

        // 5. Sub-prompt (y=310, 20px Regular #94A3B8)
        let sub_prompt = match kind {
            ConfirmKind::SspPasskey { .. } => "Verify code matches iPhone",
            ConfirmKind::RebootToStock => "Factory Mazda Connect boots on restart",
            ConfirmKind::ClearPairings => "Remove all paired iPhones",
        };
        self.text.push_text(
            sub_prompt,
            400.0,
            310.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Center,
            [0.580, 0.639, 0.722, a],
        );

        // 6. Two spacious open-space actions (y=388; Left x=260 "Cancel", Right x=540 "Pair"/"Reboot"/"Clear")
        let right_label = match kind {
            ConfirmKind::SspPasskey { .. } => "Pair",
            ConfirmKind::RebootToStock => "Reboot",
            ConfirmKind::ClearPairings => "Clear",
        };
        let foc_right = f.confirm_focus_right;
        let focus_beam_rgb = if !foc_right {
            [0.95, 0.97, 1.0]
        } else if is_ssp {
            [0.525, 0.937, 0.760]
        } else {
            [0.992, 0.840, 0.480]
        };

        // Soft focus aura + smoothly gliding tapered horizontal underline at y=414
        self.ribbons.push_gaussian_aura(
            f.confirm_focus_x,
            390.0,
            84.0,
            34.0,
            [focus_beam_rgb[0], focus_beam_rgb[1], focus_beam_rgb[2], 0.14 * a],
        );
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

        // Left action: "Cancel" (x=260, y=388)
        let (lw, lsz, lcol) = if !foc_right {
            (FontWeight::Medium, 26.0, [1.0, 1.0, 1.0, a])
        } else {
            (FontWeight::Regular, 24.0, [0.796, 0.835, 0.882, 0.65 * a])
        };
        self.text
            .push_text("Cancel", 260.0, 388.0, lw, lsz, TextAlign::Center, lcol);

        // Right action: "Pair" (mint #A7F3D0) OR "Reboot"/"Clear" (warm amber-white #FDE68A)
        let right_rgb = if is_ssp {
            [0.655, 0.953, 0.816]
        } else {
            [0.992, 0.902, 0.541]
        };
        let (rw, rsz, rcol) = if foc_right {
            (FontWeight::Medium, 28.0, [right_rgb[0], right_rgb[1], right_rgb[2], a])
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
    }

    pub(super) fn draw_top_bar(&mut self, engine: &KodoEngine, f: &KodoFrameState, wake_text: f32) {
        let vis = wake_text * (1.0 - f.cp_w) * (1.0 - f.rev_w);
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

    pub(super) fn draw_volume_layer(&mut self, f: &KodoFrameState, use_video_blur: bool) {
        let a = (f.vol_alpha * f.wake_text).clamp(0.0, 1.0);
        if a < 0.015 {
            return;
        }
        // 1. 112px progressive vertical Kawase blur + smoked-obsidian scrim (`y=368..480`)
        if let Some(vol_veil) = self.ensure_vol_veil() {
            let blur_tex = if use_video_blur {
                self.fbo_blur_abc
                    .get()
                    .map(|(_, b, _)| b.tex)
                    .unwrap_or(self.tex_carplay)
            } else {
                self.tex_carplay
            };
            let gl = &self.gl;
            unsafe {
                (gl.enable)(GL_BLEND);
                (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                (gl.use_program)(vol_veil.prog);
                (gl.active_texture)(GL_TEXTURE0);
                (gl.bind_texture)(GL_TEXTURE_2D, blur_tex);
                (gl.uniform_1i)(vol_veil.u_blur_tex, 0);
                (gl.uniform_1f)(vol_veil.u_alpha, a);
                (gl.uniform_1f)(vol_veil.u_use_blur, if use_video_blur { 1.0 } else { 0.0 });
                self.draw_static_2d_strip(self.vbo_vol_strip);
            }
            self.last_stats.draw_calls += 1;
        }

        // 2. Whisper-quiet bottom-edge filament + 2 low-amplitude silk threads + stream glyph + numeral
        self.ribbons.clear();
        self.text.clear();

        self.ribbons
            .push_volume_filament(f.vol_norm, f.vol_impulse, f.vol_rgb, a, f.time_s);
        self.ribbons
            .push_volume_stream_glyph(f.vol_stream, 28.0, 452.0, f.vol_muted, a);

        match f.vol_stream {
            AudioStream::Nav => {
                self.text.push_text(
                    "Nav",
                    48.0,
                    452.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Left,
                    [0.878, 0.949, 0.996, a],
                );
            }
            AudioStream::Phone => {
                self.text.push_text(
                    "Call",
                    48.0,
                    452.0,
                    FontWeight::Medium,
                    20.0,
                    TextAlign::Left,
                    [0.655, 0.953, 0.816, a],
                );
            }
            AudioStream::Music => {}
        }

        let num_col = if f.vol_muted {
            [0.769, 0.816, 0.871, 0.86 * a]
        } else {
            match f.vol_stream {
                AudioStream::Nav => [0.950, 0.985, 1.0, a],
                AudioStream::Phone => [0.655, 0.953, 0.816, a],
                AudioStream::Music => [1.0, 1.0, 1.0, a],
            }
        };
        self.str_buf.clear();
        if f.vol_muted {
            let _ = write!(self.str_buf, "Muted");
        } else {
            let _ = write!(self.str_buf, "{}", f.vol_level);
        }
        self.text.push_text(
            self.str_buf.as_str(),
            774.0,
            452.0,
            FontWeight::Medium,
            24.0,
            TextAlign::Right,
            num_col,
        );

        self.flush_ribbons(&ORTHO_800X480, false);
        self.flush_text(&ORTHO_800X480, false);
    }
}
