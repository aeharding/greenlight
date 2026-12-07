//! PASS 5: Home horizon 3D plane (Z=1) and liquid-mercury indicator.

use core::fmt::Write;

use super::{day_mix, KodoRenderer};
use crate::msdf::{FontWeight, TextAlign};
use crate::renderer::geometry::{smoothstep, StackStr};
use crate::renderer::gl::*;
use crate::state::{
    format_map_distance_imperial, AudioSource, CarPlayLinkStatus, KodoEngine, KodoFrameState,
    MapGuidanceUiState, UsbDriveState, HOME_STOP_CARPLAY, HOME_STOP_FM, HOME_STOP_MAPS,
    HOME_STOP_SETTINGS,
};

impl KodoRenderer {
    pub(super) fn draw_home_plane(
        &mut self,
        engine: &KodoEngine,
        f: &KodoFrameState,
        home_vis: f32,
        ui_vis: f32,
        day_boost: f32,
    ) {
        let mvp = f.pose_home.to_mvp_800x480();
        let text_alpha = ui_vis * smoothstep(0.36, 0.90, f.screen_w[0]) * (1.0 - f.cp_w);

        self.ribbons.clear();
        self.text.clear();

        // 1. Curved Home Horizon Line + CarPlay arrival shimmer + Stop 2 Maps cobalt whisper
        //    (folded directly into the single horizon pass — zero duplicate 55k-px horizon overdraw!)
        let horiz_wake = if f.awake {
            smoothstep(0.28, 0.90, f.wake)
        } else {
            smoothstep(0.58, 0.94, f.wake)
        };
        let horiz_vis = (1.0 - f.bg_weights[HOME_STOP_FM] * 0.72) * horiz_wake * home_vis;
        self.ribbons.push_home_horizon(
            f.bg_weights[HOME_STOP_SETTINGS],
            f.bg_weights[HOME_STOP_MAPS],
            f.col_a,
            f.cp_wave,
            f.ripple,
            horiz_vis,
            day_boost,
        );

        // 2. Stop-specific organic light sculptures (cull sub-1-LSB trailing spring tails <= 0.03
        //    so rapid 0->3 Commander spins never stack 4 simultaneous sculptures on one GC2000 frame!)
        if f.bg_weights[HOME_STOP_CARPLAY] > 0.03 {
            // Stage 1 pre-IDR Connecting whisper (~0.85 Hz soft sine 0.76..1.08x, #43)
            let connecting_breath = if f.carplay_status == CarPlayLinkStatus::Connecting {
                0.92 + 0.16 * (f.time_s * 5.3407).sin()
            } else {
                1.0
            };
            self.ribbons.push_carplay_carrier_arcs(
                f.col_a,
                f.time_s,
                f.bg_weights[HOME_STOP_CARPLAY] * home_vis * connecting_breath,
                day_boost,
            );
        }
        if f.bg_weights[HOME_STOP_FM] > 0.03 {
            let rgb = [
                (f.col_a[0] + 0.36).min(1.0),
                (f.col_a[1] + 0.36).min(1.0),
                (f.col_a[2] + 0.36).min(1.0),
            ];
            let amp = (0.56 + 0.16 * f.audio_rms) * f.bg_weights[HOME_STOP_FM];
            self.ribbons.push_woven_silk_wave(
                266.0,
                400.0,
                amp,
                f.time_s,
                rgb,
                f.cp_wave,
                0.75 * f.bg_weights[HOME_STOP_FM] * home_vis * day_boost,
            );
        }
        if f.bg_weights[HOME_STOP_SETTINGS] > 0.03 {
            self.ribbons.push_settings_orbital_rings(
                f.col_a,
                f.time_s,
                f.bg_weights[HOME_STOP_SETTINGS] * home_vis,
                day_boost,
            );
        }

        // 3. 48-point twin-contour morphing focal glyph at (400, 148)
        self.ribbons.push_morphing_glyph(
            &f.glyph_a,
            &f.glyph_b,
            400.0,
            148.0,
            f.home_scroll,
            text_alpha,
            f.time_s,
        );

        // 4. Home arc destinations (CarPlay · FM Radio / USB Audio · Maps · Settings)
        // Issue #19 real-glass LVDS legibility: lift inactive Home neighbors (0.38 -> 0.48).
        let inactive_floor = day_mix(0.48, 0.64, f.day_w);
        let items = engine.home_items();
        let fallback_names = ["CarPlay", "FM Radio", "Maps", "Settings"];
        let count = if items.is_empty() { 4 } else { items.len() };
        for i in 0..count {
            let delta = i as f32 - f.home_scroll;
            let abs_d = delta.abs();
            if abs_d > 2.2 {
                continue;
            }
            let arc_a = delta * 0.42;
            let x = 400.0 + arc_a.sin() * 630.0;
            let y = 218.0 + delta * delta * 18.0;
            let z_sc = 1.0 - abs_d.min(1.6) * 0.08;
            let sx = z_sc * arc_a.cos().max(0.62);
            let sy = z_sc;

            let focus_f = (1.0 - abs_d * 0.92).max(0.0);
            let smooth_f = focus_f * focus_f * (3.0 - 2.0 * focus_f);
            let font_size = (25.0 + smooth_f * 27.0).round();
            let stop_fade = 1.0 - smoothstep(1.04, 1.36, abs_d);
            let bezel_fade = smoothstep(56.0, 136.0, x) * smoothstep(744.0, 664.0, x);
            let edge_fade = stop_fade * bezel_fade;
            let op = ((inactive_floor + smooth_f * (1.0 - inactive_floor)) * edge_fade).max(0.0)
                * text_alpha;

            let label = if i == HOME_STOP_FM && f.audio_source == AudioSource::Usb {
                "USB Audio"
            } else if i < items.len() {
                items[i].name
            } else {
                fallback_names[i.min(3)]
            };
            let weight = if smooth_f > 0.5 {
                FontWeight::Medium
            } else {
                FontWeight::Regular
            };
            self.text.push_text_scaled(
                label,
                x,
                y,
                weight,
                font_size,
                TextAlign::Center,
                [1.0, 1.0, 1.0, op],
                sx,
                sy,
            );
        }

        // 5. Dynamic context main + sub below horizon (100% honest live state — zero fake fixtures!)
        let settle_frac = (f.home_scroll - f.home_idx as f32).abs();
        let ctx_alpha = (1.0 - settle_frac * 1.6).max(0.15) * text_alpha;
        let mut main_str = StackStr::<96>::new();
        let mut sub_str = StackStr::<96>::new();
        match f.home_idx {
            0 => match f.carplay_status {
                CarPlayLinkStatus::Connected => {
                    let dev = if f.carplay_device_name.is_empty() {
                        "Wireless CarPlay"
                    } else {
                        f.carplay_device_name.as_str()
                    };
                    let _ = write!(main_str, "{dev}");
                    let _ = write!(sub_str, "Connected");
                }
                CarPlayLinkStatus::NoDevicesPaired => {
                    let _ = write!(main_str, "No iPhone Paired");
                    let _ = write!(sub_str, "Push to Pair");
                }
                CarPlayLinkStatus::Connecting => {
                    let dev = if f.carplay_device_name.is_empty() {
                        "Wireless CarPlay"
                    } else {
                        f.carplay_device_name.as_str()
                    };
                    let _ = write!(main_str, "{dev}");
                    let _ = write!(sub_str, "Connecting…");
                }
                CarPlayLinkStatus::WaitingForPhone => {
                    let dev = if f.carplay_device_name.is_empty() {
                        "Wireless CarPlay"
                    } else {
                        f.carplay_device_name.as_str()
                    };
                    let _ = write!(main_str, "{dev}");
                    let _ = write!(sub_str, "Waiting for iPhone");
                }
                CarPlayLinkStatus::Fault => {
                    let _ = write!(main_str, "CarPlay Unavailable");
                    let cause = if f.carplay_fault_reason.is_empty() {
                        "Wi-Fi / MFi Fault"
                    } else {
                        f.carplay_fault_reason.as_str()
                    };
                    let _ = write!(sub_str, "{cause}");
                }
            },
            1 => {
                if f.audio_source == AudioSource::Usb {
                    let tracks = engine.usb_tracks();
                    if let Some(trk) = tracks.get(f.usb_idx) {
                        if trk.artist.is_empty() {
                            let _ = write!(main_str, "{}", trk.title.as_str());
                        } else {
                            let _ = write!(main_str, "{} — {}", trk.artist.as_str(), trk.title.as_str());
                        }
                        let _ = write!(
                            sub_str,
                            "{} · {}",
                            if trk.fmt.is_empty() { "USB AUDIO" } else { trk.fmt.as_str() },
                            if f.usb_playing { "Playing" } else { "Paused" }
                        );
                    } else {
                        let _ = write!(main_str, "USB Audio");
                        let _ = write!(
                            sub_str,
                            "{}",
                            match f.usb_drive_state {
                                UsbDriveState::Unplugged => "No USB Drive Connected",
                                UsbDriveState::MountedEmpty | UsbDriveState::Ready => {
                                    "No Audio Files Found"
                                }
                            }
                        );
                    }
                } else {
                    let live_rds = engine.live_rds().filter(|r| {
                        ((r.freq_khz as f32 / 1000.0) - f.tuned_freq).abs() < 0.06
                            && (!r.ps.as_str().is_empty() || !r.rt.as_str().is_empty())
                    });
                    if let Some(rds) = live_rds {
                        let ps = if rds.ps.as_str().is_empty() {
                            if rds.stereo { "FM STEREO" } else { "FM" }
                        } else {
                            rds.ps.as_str()
                        };
                        let _ = write!(main_str, "{:.1} · {ps}", f.tuned_freq);
                        if !rds.rt.as_str().is_empty() {
                            let rt_short = rds.rt.as_str().split('·').next().unwrap_or(rds.rt.as_str()).trim();
                            let _ = write!(sub_str, "{rt_short}");
                        } else if !rds.pty.as_str().is_empty() {
                            let _ = write!(sub_str, "{}", rds.pty.as_str());
                        } else {
                            let _ = write!(sub_str, "Live RDS");
                        }
                    } else {
                        let _ = write!(main_str, "{:.1} MHz", f.tuned_freq);
                        let _ = write!(sub_str, "FM Stereo");
                    }
                }
            }
            HOME_STOP_MAPS => {
                if !f.map.pack_loaded {
                    let _ = write!(main_str, "Offline Maps");
                    let _ = write!(
                        sub_str,
                        "{}",
                        if f.lifecycle.sd_card_present {
                            "No Map Pack"
                        } else {
                            "Insert SD Card"
                        }
                    );
                } else if f.map.guidance_state == MapGuidanceUiState::Navigating {
                    let dist = format_map_distance_imperial(f.map.distance_to_maneuver_m);
                    if !f.map.road_name.is_empty() {
                        let _ = write!(main_str, "{} · {}", dist.as_str(), f.map.road_name.as_str());
                    } else {
                        let _ = write!(main_str, "Next Turn · {}", dist.as_str());
                    }
                    let eta_min = ((f.map.eta_seconds + 30) / 60).max(1);
                    let rem = format_map_distance_imperial(f.map.remaining_distance_m);
                    let _ = write!(sub_str, "{eta_min} min · {}", rem.as_str());
                } else {
                    let _ = write!(main_str, "Offline Maps");
                    if !f.map.pack_region.is_empty() {
                        let _ = write!(sub_str, "{}", f.map.pack_region.as_str());
                    } else if f.map.gps_valid {
                        let _ = write!(sub_str, "GPS Ready");
                    } else {
                        let _ = write!(sub_str, "Searching for GPS…");
                    }
                }
            }
            _ => {
                let _ = write!(main_str, "Display & CarPlay");
                let _ = write!(
                    sub_str,
                    "{}",
                    if f.effective_day_mode {
                        "Car-Synced Daylight"
                    } else {
                        "Car-Synced Night"
                    }
                );
            }
        }

        if f.home_idx == 0 {
            let main_w = self.text.measure_width(main_str.as_str(), FontWeight::Medium, 25.0);
            let total_w = 30.0 + main_w;
            let start_x = 400.0 - total_w * 0.5;
            if f.carplay_status == CarPlayLinkStatus::Fault {
                self.ribbons
                    .push_disc(start_x + 10.0, 330.0, 5.2, [0.961, 0.620, 0.043, ctx_alpha]);
            } else {
                let wifi_col = match f.carplay_status {
                    CarPlayLinkStatus::Connected => [0.886, 0.984, 0.910, ctx_alpha],
                    CarPlayLinkStatus::Connecting => [0.655, 0.953, 0.816, 0.86 * ctx_alpha],
                    _ => [0.580, 0.639, 0.722, day_mix(0.55, 0.74, f.day_w) * ctx_alpha],
                };
                self.ribbons.push_wifi_icon(start_x + 10.0, 329.0, 1.0, wifi_col);
            }
            self.text.push_text(
                main_str.as_str(),
                start_x + 30.0,
                330.0,
                FontWeight::Medium,
                25.0,
                TextAlign::Left,
                [1.0, 1.0, 1.0, ctx_alpha],
            );
        } else {
            self.text.push_truncated(
                main_str.as_str(),
                700.0,
                400.0,
                330.0,
                FontWeight::Medium,
                25.0,
                TextAlign::Center,
                [1.0, 1.0, 1.0, ctx_alpha],
            );
        }

        let sub_col = if f.home_idx == 0 {
            match f.carplay_status {
                CarPlayLinkStatus::Connected => [0.525, 0.937, 0.675, ctx_alpha],
                CarPlayLinkStatus::Connecting => [0.655, 0.953, 0.816, ctx_alpha],
                CarPlayLinkStatus::Fault => [0.992, 0.902, 0.541, 0.92 * ctx_alpha],
                CarPlayLinkStatus::NoDevicesPaired | CarPlayLinkStatus::WaitingForPhone => {
                    [0.580, 0.639, 0.722, day_mix(0.84, 0.96, f.day_w) * ctx_alpha]
                }
            }
        } else {
            [0.800, 0.839, 0.886, day_mix(0.74, 0.90, f.day_w) * ctx_alpha]
        };
        self.text.push_truncated(
            sub_str.as_str(),
            700.0,
            400.0,
            364.0,
            FontWeight::Regular,
            20.0,
            TextAlign::Center,
            sub_col,
        );

        self.flush_ribbons(&mvp, false);
        let merc_vis = if f.awake { home_vis } else { text_alpha };
        self.draw_mercury_indicator(&mvp, f, merc_vis, day_boost);
        self.flush_text(&mvp, false);
    }

    fn draw_mercury_indicator(
        &mut self,
        mvp: &[f32; 16],
        f: &KodoFrameState,
        alpha: f32,
        day_boost: f32,
    ) {
        let Some(mercury) = self.ensure_mercury() else {
            return;
        };
        let gl = &self.gl;
        unsafe {
            (gl.enable)(GL_BLEND);
            (gl.blend_func)(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            (gl.use_program)(mercury.prog);
            (gl.uniform_matrix_4fv)(mercury.u_mvp, 1, GL_FALSE, mvp.as_ptr());
            (gl.uniform_2f)(mercury.u_dot_pos, f.dot_pos[0], f.dot_pos[1]);
            (gl.uniform_3f)(mercury.u_col_a, f.col_a[0], f.col_a[1], f.col_a[2]);
            (gl.uniform_1f)(mercury.u_alpha, alpha);
            (gl.uniform_1f)(mercury.u_day_boost, day_boost);
            self.draw_static_2d_strip(self.vbo_mercury_quad);
        }
        self.last_stats.draw_calls += 1;
    }
}
