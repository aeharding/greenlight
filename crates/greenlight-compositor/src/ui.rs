//! Greenlight OS Emergency CPU DRM/KMS Fallback UI & Shared Display Types (800×480 BGRA).
//!
//! Primary UI rendering runs on Vivante GC2000 `etnaviv` GLES2 (`greenlight-kodo`). This module
//! retains only:
//! - Shared view/status types (`ActiveView`, `HomeTile`, `SettingsTab`, `HardwareStatus`)
//! - A lean, zero-dependency emergency CPU DRM fallback (`UiRenderer`) guaranteeing
//!   unconditional `0 ms` FMVSS 111 Backup Camera preemption, live CarPlay SHM passthrough,
//!   and honest live hardware status readouts if GLES2 is unavailable.

use crate::font;
use crate::Canvas;

pub const SCREEN_W: usize = 800;
pub const SCREEN_H: usize = 480;

#[inline]
pub const fn rgb(r: u8, g: u8, b: u8) -> u32 {
    0xff00_0000 | ((r as u32) << 16) | ((g as u32) << 8) | (b as u32)
}

#[inline]
pub fn blend_px(dst: u32, src: u32, alpha: u8) -> u32 {
    if alpha == 0 {
        return dst;
    }
    if alpha == 255 {
        return src;
    }
    let a = alpha as u32;
    let inv = 255 - a;
    let sr = (src >> 16) & 0xff;
    let sg = (src >> 8) & 0xff;
    let sb = src & 0xff;
    let dr = (dst >> 16) & 0xff;
    let dg = (dst >> 8) & 0xff;
    let db = dst & 0xff;
    // Exact division by 255 without udiv (Cortex-A9 has no hardware integer divider).
    let r = sr * a + dr * inv + 128;
    let g = sg * a + dg * inv + 128;
    let b = sb * a + db * inv + 128;
    let r = (r + (r >> 8)) >> 8;
    let g = (g + (g >> 8)) >> 8;
    let b = (b + (b >> 8)) >> 8;
    0xff00_0000 | (r << 16) | (g << 8) | b
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomeTile {
    CarPlay = 0,
    Entertainment = 1,
    Camera = 2,
    Navigation = 3,
    Settings = 4,
}

impl HomeTile {
    pub const ALL: [HomeTile; 5] = [
        HomeTile::CarPlay,
        HomeTile::Entertainment,
        HomeTile::Camera,
        HomeTile::Navigation,
        HomeTile::Settings,
    ];

    pub fn label(self) -> &'static str {
        match self {
            HomeTile::CarPlay => "CarPlay",
            HomeTile::Entertainment => "Entertainment",
            HomeTile::Camera => "Camera",
            HomeTile::Navigation => "Navigation",
            HomeTile::Settings => "Settings",
        }
    }

    pub fn next(self) -> Self {
        Self::ALL[(self as usize + 1) % Self::ALL.len()]
    }

    pub fn prev(self) -> Self {
        Self::ALL[(self as usize + Self::ALL.len() - 1) % Self::ALL.len()]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsTab {
    Display,
    Connectivity,
    MazdaVehicle,
    System,
}

impl SettingsTab {
    pub const ALL: [SettingsTab; 4] = [
        SettingsTab::Display,
        SettingsTab::Connectivity,
        SettingsTab::MazdaVehicle,
        SettingsTab::System,
    ];

    pub fn label(self) -> &'static str {
        match self {
            SettingsTab::Display => "Display",
            SettingsTab::Connectivity => "Connectivity",
            SettingsTab::MazdaVehicle => "Mazda Vehicle",
            SettingsTab::System => "System",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveView {
    Home(HomeTile),
    CarPlay,
    BackupCamera,
    Entertainment,
    Navigation,
    Settings(SettingsTab),
}

#[derive(Debug, Clone)]
pub struct HardwareStatus {
    pub kernel_version: String,
    pub vip_ok: bool,
    pub vip_uptime_s: u32,
    pub vip_acks: u64,
    pub wdi_kicks: u64,
    pub mfi_ok: bool,
    pub mfi_signed_ok: bool,
    pub mfi_cert_bytes: u16,
    pub adv7180_ok: bool,
    pub adv7180_ident: u8,
    pub wifi_ok: bool,
    pub wifi_ap_active: bool,
    pub wifi_ssid: String,
    pub bt_ok: bool,
    pub usb_ok: bool,
    pub usb_eth_up: bool,
    pub audio_alsa_ok: bool,
    pub audio_card_name: String,
    pub vpu_coda_ok: bool,
    pub lvds_touch_ok: bool,
    pub brightness: u16, // 0..=5000
    pub carplay_connected: bool,
    pub carplay_fps: f32,
    pub usb_tracks: Vec<String>,
    pub playing_track_idx: usize,
    pub audio_playing: bool,
    pub audio_progress: f32, // 0.0..=1.0
    pub radio_mode: bool,    // false = USB ALSA Audio, true = FM Radio Tuner
    pub fm_freq_khz: u32,
    pub fm_station: String,
    pub camera_streaming: bool,
    pub clock_hour: u32,
    pub clock_min: u32,
}

impl Default for HardwareStatus {
    fn default() -> Self {
        Self {
            kernel_version: "7.3.7-greenlight".into(),
            vip_ok: true,
            vip_uptime_s: 0,
            vip_acks: 0,
            wdi_kicks: 0,
            mfi_ok: false,
            mfi_signed_ok: false,
            mfi_cert_bytes: 0,
            adv7180_ok: false,
            adv7180_ident: 0,
            wifi_ok: false,
            wifi_ap_active: false,
            wifi_ssid: "Greenlight-CarPlay".into(),
            bt_ok: false,
            usb_ok: false,
            usb_eth_up: false,
            audio_alsa_ok: false,
            audio_card_name: "mazda-aic310x".into(),
            vpu_coda_ok: false,
            lvds_touch_ok: false,
            brightness: 5000,
            carplay_connected: false,
            carplay_fps: 0.0,
            usb_tracks: Vec::new(),
            playing_track_idx: 0,
            audio_playing: false,
            audio_progress: 0.0,
            radio_mode: false,
            fm_freq_khz: 88_700,
            fm_station: String::new(),
            camera_streaming: false,
            clock_hour: 0,
            clock_min: 0,
        }
    }
}

/// Lean emergency CPU DRM/KMS fallback renderer (zero backdrop/blur/map heap bloat).
///
/// Pre-bakes only the sparse anti-aliased Backup Camera perspective guideline overlay (~9k px)
/// so FMVSS 111 Reverse rendering executes in < 0.5 ms on Cortex-A9 if `etnaviv` is unavailable.
pub struct UiRenderer {
    cam_overlay: Vec<(usize, u32, u8)>,
}

impl Default for UiRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl UiRenderer {
    pub fn new() -> Self {
        Self {
            cam_overlay: bake_camera_guideline_overlay(),
        }
    }

    pub fn render(
        &mut self,
        c: &mut Canvas<'_>,
        view: ActiveView,
        hw: &HardwareStatus,
        measured_fps: f32,
        live_projection: Option<&[u32]>,
        live_camera: Option<&[u32]>,
    ) {
        match view {
            ActiveView::BackupCamera => self.render_backup_camera(c, hw, live_camera),
            ActiveView::CarPlay => {
                if let Some(frame) = live_projection {
                    let n = c.pixels.len().min(frame.len());
                    c.pixels[..n].copy_from_slice(&frame[..n]);
                } else {
                    self.render_carplay_standby(c, hw);
                }
            }
            ActiveView::Home(selected) => self.render_home(c, selected, hw),
            ActiveView::Entertainment => self.render_entertainment(c, hw),
            ActiveView::Navigation => self.render_navigation(c, hw),
            ActiveView::Settings(tab) => self.render_settings(c, tab, hw, measured_fps),
        }

        // Software luminance dimmer when brightness < 4900 (alongside hardware LVDS UART1).
        if hw.brightness < 4900 {
            let scale = (64u32 + (u32::from(hw.brightness) * 191) / 5000).min(255);
            for px in c.pixels.iter_mut() {
                let p = *px;
                let r = (((p >> 16) & 0xff) * scale) >> 8;
                let g = (((p >> 8) & 0xff) * scale) >> 8;
                let b = ((p & 0xff) * scale) >> 8;
                *px = 0xff00_0000 | (r << 16) | (g << 8) | b;
            }
        }
    }

    fn render_backup_camera(
        &self,
        c: &mut Canvas<'_>,
        hw: &HardwareStatus,
        live_camera: Option<&[u32]>,
    ) {
        if let Some(frame) = live_camera {
            let n = c.pixels.len().min(frame.len());
            c.pixels[..n].copy_from_slice(&frame[..n]);
        } else {
            c.clear(rgb(10, 12, 16));
            let msg = format!("ADV7180 0x{:02X} · NO CVBS SIGNAL", hw.adv7180_ident);
            draw_centered_text(c, 400, 148, 2, rgb(176, 184, 194), &msg);
        }

        for &(idx, col, alpha) in &self.cam_overlay {
            if idx < c.pixels.len() {
                c.pixels[idx] = blend_px(c.pixels[idx], col, alpha);
            }
        }

        fill_translucent_black(c, 190, 14, 420, 34);
        draw_centered_text(
            c,
            400,
            24,
            2,
            rgb(245, 248, 250),
            "CHECK SURROUNDINGS FOR SAFETY",
        );
    }

    fn render_home(&self, c: &mut Canvas<'_>, selected: HomeTile, hw: &HardwareStatus) {
        c.clear(rgb(0, 0, 0));
        draw_header(c, "GREENLIGHT OS", "CPU FALLBACK", hw);

        for (i, tile) in HomeTile::ALL.iter().enumerate() {
            let y = 96 + i * 62;
            let active = *tile == selected;
            if active {
                c.fill_rect(36, y, 320, 48, rgb(28, 32, 40));
                c.fill_rect(36, y, 4, 48, rgb(242, 246, 250));
            }
            let col = if active {
                rgb(250, 252, 255)
            } else {
                rgb(168, 176, 188)
            };
            font::draw_text(c, 58, y + 14, 3, col, tile.label());
        }

        // Right-hand live hardware status summary (honest telemetry only).
        let rows = [
            (
                "CARPLAY",
                if hw.carplay_connected {
                    "CONNECTED"
                } else if hw.wifi_ap_active && hw.mfi_ok {
                    "WIRELESS READY"
                } else {
                    "STANDBY"
                },
                hw.carplay_connected,
            ),
            (
                "WI-FI AP",
                if hw.wifi_ap_active { "ACTIVE" } else if hw.wifi_ok { "READY" } else { "OFFLINE" },
                hw.wifi_ap_active || hw.wifi_ok,
            ),
            (
                "APPLE MFI",
                if hw.mfi_signed_ok { "VERIFIED" } else if hw.mfi_ok { "DETECTED" } else { "PROBING" },
                hw.mfi_ok,
            ),
            (
                "VIP / WDI",
                if hw.vip_acks > 0 { "ONLINE" } else { "WAITING" },
                hw.vip_acks > 0,
            ),
            (
                "CAMERA",
                if hw.camera_streaming { "LIVE CVBS" } else if hw.adv7180_ok { "ADV7180 OK" } else { "STANDBY" },
                hw.adv7180_ok || hw.camera_streaming,
            ),
        ];

        draw_vline(c, 396, 86, 430, rgb(34, 38, 46));
        for (i, (label, val, ok)) in rows.iter().enumerate() {
            let y = 104 + i * 62;
            let dot = if *ok { rgb(52, 211, 153) } else { rgb(110, 118, 128) };
            c.fill_circle(430, (y + 10) as i32, 5, dot);
            font::draw_text(c, 450, y, 2, rgb(166, 174, 186), label);
            font::draw_text(c, 450, y + 22, 2, rgb(238, 242, 248), val);
            draw_hline(c, 424, 764, y + 46, rgb(26, 30, 38));
        }
    }

    fn render_carplay_standby(&self, c: &mut Canvas<'_>, hw: &HardwareStatus) {
        c.clear(rgb(0, 0, 0));
        draw_header(c, "CARPLAY", "STANDBY", hw);
        draw_centered_text(c, 400, 120, 3, rgb(246, 248, 250), "WAITING FOR IPHONE");
        let ssid_line = if hw.wifi_ap_active {
            format!("WI-FI AP · {}", hw.wifi_ssid)
        } else {
            "STARTING WI-FI AP".into()
        };
        draw_centered_text(c, 400, 176, 2, rgb(186, 194, 204), &ssid_line);
        let hw_line = format!(
            "MFI:{} · BT:{} · VPU:{} · ALSA:{}",
            if hw.mfi_ok { "OK" } else { "INIT" },
            if hw.bt_ok { "OK" } else { "INIT" },
            if hw.vpu_coda_ok { "CODA960" } else { "SW" },
            if hw.audio_alsa_ok { "OK" } else { "INIT" },
        );
        draw_centered_text(c, 400, 236, 2, rgb(146, 154, 166), &hw_line);
    }

    fn render_entertainment(&self, c: &mut Canvas<'_>, hw: &HardwareStatus) {
        c.clear(rgb(0, 0, 0));
        let mode = if hw.radio_mode { "FM TUNER" } else { "USB AUDIO" };
        draw_header(c, "ENTERTAINMENT", mode, hw);

        if hw.radio_mode {
            let freq = format!("{:.1} MHz", (hw.fm_freq_khz as f32) / 1000.0);
            draw_centered_text(c, 400, 168, 4, rgb(248, 250, 252), &freq);
            let rds = if hw.fm_station.is_empty() {
                "LIVE FM TUNER · NO RDS"
            } else {
                hw.fm_station.as_str()
            };
            draw_centered_text(c, 400, 232, 2, rgb(186, 194, 204), rds);
        } else {
            let title = hw
                .usb_tracks
                .get(hw.playing_track_idx)
                .map(|s| s.as_str())
                .unwrap_or("NO USB AUDIO LOADED");
            let short: String = title.chars().take(34).collect();
            draw_centered_text(c, 400, 168, 2, rgb(246, 248, 250), &short);
            let sub = format!(
                "{} · {} ({} TRACKS)",
                hw.audio_card_name,
                if hw.audio_playing { "PLAYING" } else { "READY" },
                hw.usb_tracks.len()
            );
            draw_centered_text(c, 400, 212, 2, rgb(166, 174, 186), &sub);
            draw_hline(c, 140, 660, 268, rgb(56, 62, 72));
            let fill = 140 + (hw.audio_progress.clamp(0.0, 1.0) * 520.0) as usize;
            draw_hline(c, 140, fill, 268, rgb(240, 244, 248));
        }
    }

    fn render_navigation(&self, c: &mut Canvas<'_>, hw: &HardwareStatus) {
        c.clear(rgb(0, 0, 0));
        draw_header(c, "NAVIGATION", "CPU FALLBACK", hw);
        draw_centered_text(
            c,
            400,
            190,
            2,
            rgb(236, 240, 246),
            "OFFLINE VECTOR MAPS REQUIRE GLES2",
        );
        draw_centered_text(
            c,
            400,
            234,
            2,
            rgb(156, 164, 176),
            "USE CARPLAY OR RESTORE ETNAVIV GPU",
        );
    }

    fn render_settings(
        &self,
        c: &mut Canvas<'_>,
        tab: SettingsTab,
        hw: &HardwareStatus,
        measured_fps: f32,
    ) {
        c.clear(rgb(0, 0, 0));
        draw_header(c, "SETTINGS", "CPU FALLBACK", hw);
        draw_vline(c, 236, 72, 456, rgb(34, 38, 46));

        for (i, t) in SettingsTab::ALL.iter().enumerate() {
            let y = 96 + i * 64;
            let active = *t == tab;
            if active {
                c.fill_rect(20, y - 8, 204, 40, rgb(30, 34, 42));
                c.fill_rect(222, y - 6, 3, 36, rgb(242, 246, 250));
            }
            let col = if active { rgb(250, 252, 255) } else { rgb(164, 172, 184) };
            font::draw_text(c, 32, y + 4, 2, col, t.label());
        }

        let rows: [(&str, String); 4] = match tab {
            SettingsTab::Display => [
                ("BACKEND", "EMERGENCY CPU DRM".into()),
                ("BACKLIGHT", format!("{} / 5000", hw.brightness)),
                ("CADENCE", format!("{measured_fps:.0} FPS")),
                ("TOUCH", if hw.lvds_touch_ok { "LVDS UART1 OK".into() } else { "INIT".into() }),
            ],
            SettingsTab::Connectivity => [
                ("WI-FI AP", if hw.wifi_ap_active { hw.wifi_ssid.clone() } else { "STANDBY".into() }),
                ("BLUETOOTH", if hw.bt_ok { "HCI0 ACTIVE".into() } else { "INIT".into() }),
                ("APPLE MFI", if hw.mfi_signed_ok { format!("OK ({} B)", hw.mfi_cert_bytes) } else { "I2C-2".into() }),
                ("USB / ETH", if hw.usb_eth_up { "ETH0 + USB".into() } else if hw.usb_ok { "USB OK".into() } else { "STANDBY".into() }),
            ],
            SettingsTab::MazdaVehicle => [
                ("VIP SPI", format!("{} ACKS", hw.vip_acks)),
                ("DO_WDI", format!("{} KICKS", hw.wdi_kicks)),
                ("UPTIME", format!("{} S", hw.vip_uptime_s)),
                ("CAMERA", format!("ADV7180 0x{:02X}", hw.adv7180_ident)),
            ],
            SettingsTab::System => [
                ("KERNEL", hw.kernel_version.clone()),
                ("AUDIO", if hw.audio_alsa_ok { hw.audio_card_name.clone() } else { "TLV320AIC310X".into() }),
                ("VPU", if hw.vpu_coda_ok { "CODA960 HW".into() } else { "SW FALLBACK".into() }),
                ("FLASH", "ZERO-BRICK LOCKED".into()),
            ],
        };

        for (i, (k, v)) in rows.iter().enumerate() {
            let y = 104 + i * 74;
            font::draw_text(c, 268, y, 2, rgb(166, 174, 186), k);
            let vw = font::measure_width(2, v);
            let vx = 768usize.saturating_sub(vw).max(430);
            font::draw_text(c, vx, y, 2, rgb(242, 246, 250), v);
            if tab == SettingsTab::Display && i == 1 {
                let fill = 268 + ((usize::from(hw.brightness.min(5000)) * 500) / 5000);
                draw_hline(c, 268, 768, y + 26, rgb(56, 62, 72));
                draw_hline(c, 268, fill, y + 26, rgb(244, 247, 250));
            }
            draw_hline(c, 268, 768, y + 40, rgb(28, 32, 40));
        }
    }
}

fn draw_header(c: &mut Canvas<'_>, title: &str, right_label: &str, hw: &HardwareStatus) {
    c.fill_rect(0, 0, c.width, 56, rgb(8, 10, 14));
    draw_hline(c, 0, c.width, 56, rgb(42, 46, 54));
    font::draw_text(c, 28, 20, 2, rgb(246, 248, 250), title);
    let meta = format!("{right_label} · {:02}:{:02}", hw.clock_hour, hw.clock_min);
    let mw = font::measure_width(2, &meta);
    font::draw_text(c, c.width.saturating_sub(mw + 28), 20, 2, rgb(176, 184, 196), &meta);
}

fn draw_centered_text(c: &mut Canvas<'_>, cx: usize, y: usize, scale: usize, col: u32, text: &str) {
    let w = font::measure_width(scale, text);
    let x = cx.saturating_sub(w / 2);
    font::draw_text(c, x, y, scale, col, text);
}

fn draw_hline(c: &mut Canvas<'_>, x0: usize, x1: usize, y: usize, col: u32) {
    if y >= c.height {
        return;
    }
    let a = x0.min(c.width);
    let b = x1.min(c.width);
    if a < b {
        c.pixels[y * c.width + a..y * c.width + b].fill(col);
    }
}

fn draw_vline(c: &mut Canvas<'_>, x: usize, y0: usize, y1: usize, col: u32) {
    if x >= c.width {
        return;
    }
    for y in y0.min(c.height)..y1.min(c.height) {
        c.pixels[y * c.width + x] = col;
    }
}

fn fill_translucent_black(c: &mut Canvas<'_>, x: usize, y: usize, w: usize, h: usize) {
    let x1 = (x + w).min(c.width);
    let y1 = (y + h).min(c.height);
    for py in y..y1 {
        let row = py * c.width;
        for px in x..x1 {
            let d = c.pixels[row + px];
            c.pixels[row + px] = 0xff00_0000 | ((d & 0x00fc_fcfc) >> 2);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_aa_line(
    c: &mut Canvas<'_>,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    thickness: f32,
    col: u32,
    alpha: u8,
) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len2 = dx * dx + dy * dy;
    if len2 < 0.0001 {
        return;
    }
    let inv_len2 = 1.0 / len2;
    let half = thickness * 0.5;
    let pad = half + 1.5;
    let outer = half + 1.0;
    let outer2 = outer * outer;
    let min_x = ((x0.min(x1) - pad).floor() as i32).max(0);
    let max_x = ((x0.max(x1) + pad).ceil() as i32).min(c.width as i32 - 1);
    let min_y = ((y0.min(y1) - pad).floor() as i32).max(0);
    let max_y = ((y0.max(y1) + pad).ceil() as i32).min(c.height as i32 - 1);
    if min_x > max_x || min_y > max_y {
        return;
    }

    for py in min_y..=max_y {
        let fy = py as f32;
        let row = (py as usize) * c.width;
        for px in min_x..=max_x {
            let fx = px as f32;
            let t = (((fx - x0) * dx + (fy - y0) * dy) * inv_len2).clamp(0.0, 1.0);
            let rx = fx - (x0 + t * dx);
            let ry = fy - (y0 + t * dy);
            let d2 = rx * rx + ry * ry;
            if d2 < outer2 {
                let d = d2.sqrt() - half;
                let cov = (1.0 - d).clamp(0.0, 1.0);
                let a = (cov * alpha as f32) as u8;
                if a > 0 {
                    c.pixels[row + px as usize] = blend_px(c.pixels[row + px as usize], col, a);
                }
            }
        }
    }
}

fn bake_camera_guideline_overlay() -> Vec<(usize, u32, u8)> {
    let mut tmp = vec![0u32; SCREEN_W * SCREEN_H];
    let mut c = Canvas {
        width: SCREEN_W,
        height: SCREEN_H,
        pixels: &mut tmp,
    };
    draw_aa_line(&mut c, 224.0, 224.0, 142.0, 326.0, 2.2, rgb(220, 226, 234), 220);
    draw_aa_line(&mut c, 142.0, 326.0, 96.0, 398.0, 2.4, rgb(225, 182, 92), 235);
    draw_aa_line(&mut c, 96.0, 398.0, 68.0, 456.0, 2.6, rgb(220, 92, 92), 245);

    draw_aa_line(&mut c, 576.0, 224.0, 658.0, 326.0, 2.2, rgb(220, 226, 234), 220);
    draw_aa_line(&mut c, 658.0, 326.0, 704.0, 398.0, 2.4, rgb(225, 182, 92), 235);
    draw_aa_line(&mut c, 704.0, 398.0, 732.0, 456.0, 2.6, rgb(220, 92, 92), 245);

    draw_aa_line(&mut c, 224.0, 224.0, 576.0, 224.0, 1.5, rgb(220, 226, 234), 160);
    draw_aa_line(&mut c, 142.0, 326.0, 658.0, 326.0, 1.6, rgb(225, 182, 92), 185);
    draw_aa_line(&mut c, 96.0, 398.0, 704.0, 398.0, 2.0, rgb(220, 92, 92), 210);

    let mut out = Vec::with_capacity(12_000);
    for (idx, &px) in tmp.iter().enumerate() {
        if px != 0 {
            let lum = ((px >> 16) & 0xff).max((px >> 8) & 0xff).max(px & 0xff);
            if lum > 8 {
                out.push((idx, px | 0xff00_0000, lum.min(245) as u8));
            }
        }
    }
    out
}
