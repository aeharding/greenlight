//! Greenlight OS Compositor State Machine & Pure-Rust Framebuffer Renderer
//!
//! Enforces the safety invariant: whenever `reverse_engaged` is true,
//! `ActiveSurface::BackupCamera` unconditionally overrides every projection
//! or UI surface.

pub mod font;
pub mod projection_shm;
pub mod ui;

use greenlight_hal::{CarEvent, CameraEvent, ProjectionKind};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveSurface {
    /// Safety-critical top hardware overlay plane — always wins!
    BackupCamera,
    /// Native Greenlight OS launcher / status dashboard
    Launcher,
    /// Active projection stream (Wireless CarPlay / Wireless Android Auto)
    Projection(ProjectionKind),
}

#[derive(Debug, Clone)]
pub struct CompositorState {
    reverse_engaged: bool,
    preferred_surface: ActiveSurface,
    carplay_connected: bool,
    aa_connected: bool,
    night_mode: bool,
}

impl Default for CompositorState {
    fn default() -> Self {
        Self::new()
    }
}

impl CompositorState {
    pub fn new() -> Self {
        Self {
            reverse_engaged: false,
            preferred_surface: ActiveSurface::Launcher,
            carplay_connected: false,
            aa_connected: false,
            night_mode: true,
        }
    }

    /// Returns the surface that MUST own the display right now.
    /// BackupCamera unconditionally preempts all other surfaces (FMVSS 111).
    pub fn active_surface(&self) -> ActiveSurface {
        if self.reverse_engaged {
            ActiveSurface::BackupCamera
        } else {
            self.preferred_surface
        }
    }

    pub fn is_reverse_engaged(&self) -> bool {
        self.reverse_engaged
    }

    pub fn night_mode(&self) -> bool {
        self.night_mode
    }

    pub fn set_projection_connected(&mut self, kind: ProjectionKind, connected: bool) {
        match kind {
            ProjectionKind::CarPlay => self.carplay_connected = connected,
            ProjectionKind::AndroidAuto => self.aa_connected = connected,
        }
        if connected && self.preferred_surface == ActiveSurface::Launcher {
            self.preferred_surface = ActiveSurface::Projection(kind);
        } else if !connected && self.preferred_surface == ActiveSurface::Projection(kind) {
            self.preferred_surface = if self.carplay_connected {
                ActiveSurface::Projection(ProjectionKind::CarPlay)
            } else if self.aa_connected {
                ActiveSurface::Projection(ProjectionKind::AndroidAuto)
            } else {
                ActiveSurface::Launcher
            };
        }
    }

    /// Instant (<50 ms) switch between CarPlay, Android Auto, and Launcher.
    /// Cannot override BackupCamera while Reverse is engaged.
    pub fn switch_to(&mut self, surface: ActiveSurface) {
        if surface != ActiveSurface::BackupCamera {
            self.preferred_surface = surface;
        }
    }

    pub fn on_hal_event(&mut self, event: &CarEvent) {
        match event {
            CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                self.reverse_engaged = *engaged;
            }
            CarEvent::Vehicle(greenlight_hal::VehicleEvent::IlluminationChanged {
                night_mode,
                ..
            }) => {
                self.night_mode = *night_mode;
            }
            _ => {}
        }
    }
}

/// Software RGBA/BGRA8888 canvas helper for instant early-boot splash and
/// diagnostics before full `etnaviv` GLES2 / DRM atomic planes take over.
pub struct Canvas<'a> {
    pub width: usize,
    pub height: usize,
    pub pixels: &'a mut [u32],
}

impl<'a> Canvas<'a> {
    pub fn clear(&mut self, bgra: u32) {
        self.pixels.fill(bgra);
    }

    pub fn fill_rect(&mut self, x: usize, y: usize, w: usize, h: usize, bgra: u32) {
        let x2 = (x + w).min(self.width);
        let y2 = (y + h).min(self.height);
        for row in y..y2 {
            let start = row * self.width + x;
            let end = row * self.width + x2;
            self.pixels[start..end].fill(bgra);
        }
    }

    pub fn fill_circle(&mut self, cx: i32, cy: i32, r: i32, bgra: u32) {
        let r2 = r * r;
        let y0 = (cy - r).max(0) as usize;
        let y1 = (cy + r + 1).min(self.height as i32) as usize;
        let x0 = (cx - r).max(0) as usize;
        let x1 = (cx + r + 1).min(self.width as i32) as usize;
        for y in y0..y1 {
            let dy = y as i32 - cy;
            for x in x0..x1 {
                let dx = x as i32 - cx;
                if dx * dx + dy * dy <= r2 {
                    self.pixels[y * self.width + x] = bgra;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::ReverseSource;

    #[test]
    fn backup_camera_always_overrides_projection() {
        let mut comp = CompositorState::new();
        comp.set_projection_connected(ProjectionKind::CarPlay, true);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::CarPlay)
        );

        // Engage reverse: BackupCamera MUST preempt CarPlay immediately
        comp.on_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: true,
            source: ReverseSource::Gpio,
        }));
        assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

        // Attempting to switch to Android Auto while in reverse MUST NOT hide camera
        comp.switch_to(ActiveSurface::Projection(ProjectionKind::AndroidAuto));
        assert_eq!(comp.active_surface(), ActiveSurface::BackupCamera);

        // Disengaging reverse cleanly restores the newly selected projection
        comp.on_hal_event(&CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: false,
            source: ReverseSource::Gpio,
        }));
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::AndroidAuto)
        );
    }

    #[test]
    fn all_refined_mazda_gen2_views_render_at_800x480() {
        let mut pixels = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        let hw = ui::HardwareStatus {
            adv7180_ok: true,
            adv7180_ident: 0x41,
            mfi_ok: true,
            mfi_signed_ok: true,
            mfi_cert_bytes: 908,
            wifi_ok: true,
            wifi_ap_active: true,
            bt_ok: true,
            usb_ok: true,
            usb_eth_up: true,
            audio_alsa_ok: true,
            vpu_coda_ok: true,
            lvds_touch_ok: true,
            vip_acks: 420,
            wdi_kicks: 999,
            ..Default::default()
        };
        let mut renderer = ui::UiRenderer::new();
        let mut motion = ui::MotionState::default();
        motion.step(0.016, ui::HomeTile::Entertainment, ui::SettingsTab::MazdaVehicle);

        let views = [
            ui::ActiveView::Home(ui::HomeTile::CarPlay),
            ui::ActiveView::CarPlay,
            ui::ActiveView::BackupCamera,
            ui::ActiveView::Entertainment,
            ui::ActiveView::Navigation,
            ui::ActiveView::Settings(ui::SettingsTab::Display),
            ui::ActiveView::Settings(ui::SettingsTab::MazdaVehicle),
        ];
        for &v in &views {
            pixels.fill(0);
            let mut canvas = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut pixels,
            };
            renderer.render(&mut canvas, v, &hw, &motion, None, None);
            assert!(canvas.pixels.iter().any(|&p| p != 0), "view {v:?} drew nothing");
        }
    }

    #[test]
    fn branchless_blend_px_matches_exact_div_255() {
        // Exhaustively check corners + representative alpha/channel combinations
        for a in [0u8, 1, 17, 64, 127, 128, 191, 254, 255] {
            for s in [0u8, 37, 128, 219, 255] {
                for d in [0u8, 19, 100, 200, 255] {
                    let src = ui::rgb(s, 255 - s, s / 2);
                    let dst = ui::rgb(d, d / 2, 255 - d);
                    let got = ui::blend_px(dst, src, a);
                    let exact = |sc: u8, dc: u8| -> u8 {
                        ((sc as u32 * a as u32 + dc as u32 * (255 - a as u32) + 128) / 255) as u8
                    };
                    let gr = ((got >> 16) & 0xff) as u8;
                    let gg = ((got >> 8) & 0xff) as u8;
                    let gb = (got & 0xff) as u8;
                    assert!(gr.abs_diff(exact(s, d)) <= 1);
                    assert!(gg.abs_diff(exact(255 - s, d / 2)) <= 1);
                    assert!(gb.abs_diff(exact(s / 2, 255 - d)) <= 1);
                }
            }
        }
    }

    #[test]
    fn spring_physics_converges_cleanly_without_overshoot() {
        let mut m = ui::MotionState::default();
        let target = ui::HomeTile::Navigation; // index 3
        let mut max_pos = 0.0f32;
        for _ in 0..90 {
            m.step(1.0 / 60.0, target, ui::SettingsTab::System);
            if m.dial_pos > max_pos {
                max_pos = m.dial_pos;
            }
        }
        assert!((m.dial_pos - 3.0).abs() < 0.01, "dial_pos={}", m.dial_pos);
        assert!(max_pos <= 3.05, "overshoot detected: max_pos={max_pos}");
        assert!((m.settings_pos - 3.0).abs() < 0.05);
    }

    #[test]
    fn fm_radio_and_live_luminance_dimmer_render_cleanly() {
        let mut pixels_bright = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        let mut pixels_dim = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        let mut renderer = ui::UiRenderer::new();
        let motion = ui::MotionState::default();

        let mut hw = ui::HardwareStatus {
            radio_mode: true,
            fm_freq_khz: 89900,
            fm_station: "WORT · Community Radio Madison".into(),
            brightness: 5000,
            ..Default::default()
        };
        let mut c1 = Canvas {
            width: ui::SCREEN_W,
            height: ui::SCREEN_H,
            pixels: &mut pixels_bright,
        };
        renderer.render(&mut c1, ui::ActiveView::Entertainment, &hw, &motion, None, None);

        hw.brightness = 1000;
        let mut c2 = Canvas {
            width: ui::SCREEN_W,
            height: ui::SCREEN_H,
            pixels: &mut pixels_dim,
        };
        renderer.render(&mut c2, ui::ActiveView::Entertainment, &hw, &motion, None, None);

        let sum_luma = |buf: &[u32]| -> u64 {
            buf.iter()
                .map(|&p| (((p >> 16) & 0xff) + ((p >> 8) & 0xff) + (p & 0xff)) as u64)
                .sum()
        };
        let l_bright = sum_luma(&pixels_bright);
        let l_dim = sum_luma(&pixels_dim);
        assert!(l_bright > 1_000_000);
        assert!(l_dim < l_bright / 2, "dimmer did not attenuate luminance: {l_dim} vs {l_bright}");
    }

    #[test]
    fn projection_disconnect_falls_back_to_other_or_launcher() {
        let mut comp = CompositorState::new();
        comp.set_projection_connected(ProjectionKind::CarPlay, true);
        comp.set_projection_connected(ProjectionKind::AndroidAuto, true);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::CarPlay)
        );
        comp.set_projection_connected(ProjectionKind::CarPlay, false);
        assert_eq!(
            comp.active_surface(),
            ActiveSurface::Projection(ProjectionKind::AndroidAuto)
        );
        comp.set_projection_connected(ProjectionKind::AndroidAuto, false);
        assert_eq!(comp.active_surface(), ActiveSurface::Launcher);
    }

    #[test]
    fn settings_highlight_never_bleeds_into_header_or_blurs_foreground() {
        let mut renderer = ui::UiRenderer::new();
        let hw = ui::HardwareStatus {
            brightness: 5000,
            ..Default::default()
        };
        let mut m0 = ui::MotionState::default();
        let mut buf0 = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut buf0,
            };
            renderer.render(
                &mut c,
                ui::ActiveView::Settings(ui::SettingsTab::Display),
                &hw,
                &m0,
                None,
                None,
            );
        }

        // Move focus through all 4 Settings tabs and verify the header (y < 58) is 100% invariant!
        let header_ref = buf0[..ui::SCREEN_W * 58].to_vec();
        for (idx, tab) in ui::SettingsTab::ALL.iter().enumerate() {
            m0.settings_pos = idx as f32;
            let mut buf = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut buf,
            };
            renderer.render(&mut c, ui::ActiveView::Settings(*tab), &hw, &m0, None, None);
            assert_eq!(
                &buf[..ui::SCREEN_W * 58],
                &header_ref[..],
                "Settings tab {tab:?} highlight bled into header!"
            );
        }

        // Now trigger a transition from a bright outgoing CarPlay frame into Settings and verify
        // Layer 1 foreground Settings text stays razor-sharp (peak white >= 240) mid-transition!
        let bright_carplay = vec![0xff_30_90_e0; ui::SCREEN_W * ui::SCREEN_H];
        renderer.note_active_view(ui::ActiveView::CarPlay);
        renderer.begin_blur_transition_from(&bright_carplay);
        let mut mt = ui::MotionState::default();
        mt.trigger_transition();
        mt.step(0.05, ui::HomeTile::Settings, ui::SettingsTab::Display); // Frame 0 (view_alpha == 0)
        mt.step(1.0 / 60.0, ui::HomeTile::Settings, ui::SettingsTab::Display); // Frame 1 (mid-blur)
        let mut mid = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut mid,
            };
            renderer.render(
                &mut c,
                ui::ActiveView::Settings(ui::SettingsTab::Display),
                &hw,
                &mt,
                None,
                None,
            );
        }
        // Check header title region (x=30..140, y=15..45) has crisp high-contrast white text (>= 235)
        let mut peak_luma = 0u32;
        for y in 15..45 {
            for x in 30..140 {
                let p = mid[y * ui::SCREEN_W + x];
                peak_luma = peak_luma.max((p >> 16) & 0xff);
            }
        }
        assert!(
            peak_luma >= 235,
            "Layer 1 Settings header text was washed out/blurred by Layer 0 (peak_luma={peak_luma})"
        );
    }

    #[test]
    fn carplay_to_home_frame0_has_zero_pop_and_smooth_dissolve() {
        let mut renderer = ui::UiRenderer::new();
        let hw = ui::HardwareStatus {
            brightness: 5000,
            carplay_connected: true,
            ..Default::default()
        };
        let solid_carplay = vec![0xff_e0_60_20; ui::SCREEN_W * ui::SCREEN_H];
        renderer.note_active_view(ui::ActiveView::CarPlay);
        renderer.begin_blur_transition_from(&solid_carplay);

        let mut motion = ui::MotionState::default();
        motion.trigger_transition();
        // Even with a worst-case 50 ms dt on exit, Frame 0 MUST hold view_alpha == 0.0 (zero pop!)
        motion.step(0.05, ui::HomeTile::CarPlay, ui::SettingsTab::Display);
        assert_eq!(motion.view_alpha, 0.0, "Frame 0 popped past view_alpha=0.0!");

        let mut f0 = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut f0,
            };
            renderer.render(
                &mut c,
                ui::ActiveView::Home(ui::HomeTile::CarPlay),
                &hw,
                &motion,
                None,
                None,
            );
        }
        // Center pixel of Frame 0 must closely match the outgoing orange CarPlay frame (not obsidian black!)
        let center = f0[240 * ui::SCREEN_W + 400];
        let r = (center >> 16) & 0xff;
        assert!(r >= 200, "Frame 0 flashed dark/stale instead of matching CarPlay (r={r})");

        // Advance to end of transition and confirm clean convergence to obsidian Home
        for _ in 0..30 {
            motion.step(1.0 / 60.0, ui::HomeTile::CarPlay, ui::SettingsTab::Display);
        }
        assert_eq!(motion.view_alpha, 1.0);
        let mut f_end = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut f_end,
            };
            renderer.render(
                &mut c,
                ui::ActiveView::Home(ui::HomeTile::CarPlay),
                &hw,
                &motion,
                None,
                None,
            );
        }
        let corner = f_end[10 * ui::SCREEN_W + 10];
        assert_eq!(corner & 0x00ff_ffff, 0, "Home corner did not settle cleanly to obsidian");
    }

    #[test]
    fn backup_camera_preempts_mid_blur_transition_immediately() {
        let mut renderer = ui::UiRenderer::new();
        let hw = ui::HardwareStatus {
            brightness: 5000,
            camera_streaming: true,
            ..Default::default()
        };
        let bright = vec![0xff_ff_00_00; ui::SCREEN_W * ui::SCREEN_H];
        let cam_frame = vec![0xff_00_cc_44; ui::SCREEN_W * ui::SCREEN_H];
        renderer.note_active_view(ui::ActiveView::CarPlay);
        renderer.begin_blur_transition_from(&bright);

        let mut motion = ui::MotionState::default();
        motion.trigger_transition();
        motion.step(0.016, ui::HomeTile::CarPlay, ui::SettingsTab::Display);

        let mut out = vec![0u32; ui::SCREEN_W * ui::SCREEN_H];
        {
            let mut c = Canvas {
                width: ui::SCREEN_W,
                height: ui::SCREEN_H,
                pixels: &mut out,
            };
            renderer.render(
                &mut c,
                ui::ActiveView::BackupCamera,
                &hw,
                &motion,
                None,
                Some(&cam_frame),
            );
        }
        // Center of reverse camera MUST show pure green camera feed immediately, zero red blur!
        let center = out[240 * ui::SCREEN_W + 400];
        let r = (center >> 16) & 0xff;
        let g = (center >> 8) & 0xff;
        assert!(g >= 180 && r < 20, "Reverse camera delayed/contaminated by blur: r={r}, g={g}");
    }
}
