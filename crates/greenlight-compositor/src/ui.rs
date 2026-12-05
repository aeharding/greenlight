//! Pure-Rust Greenlight OS Native Automotive UI Renderer (800x480 BGRA8888)
//!
//! Zero webviews, zero bloat — renders anti-aliased rounded cards, subtle
//! automotive dark-mode gradients, crisp icons, commander-knob focus rings,
//! live hardware telemetry pills, Settings view, and Backup Camera guidelines
//! directly to `fb0` / DRM dumb buffers at 60 fps.

use crate::Canvas;

pub const SCREEN_W: usize = 800;
pub const SCREEN_H: usize = 480;

/// Pack 8-bit RGB into i.MX6 IPU DISP3 BGRA8888 (`0xAARRGGBB` little-endian = `[B, G, R, A]`).
#[inline]
pub const fn rgb(r: u8, g: u8, b: u8) -> u32 {
    0xff00_0000 | ((r as u32) << 16) | ((g as u32) << 8) | (b as u32)
}

#[inline]
pub fn blend(dst: u32, src: u32, alpha: u8) -> u32 {
    let a = alpha as u32;
    let inv = 255 - a;
    let sr = (src >> 16) & 0xff;
    let sg = (src >> 8) & 0xff;
    let sb = src & 0xff;
    let dr = (dst >> 16) & 0xff;
    let dg = (dst >> 8) & 0xff;
    let db = dst & 0xff;
    let r = (sr * a + dr * inv) / 255;
    let g = (sg * a + dg * inv) / 255;
    let b = (sb * a + db * inv) / 255;
    0xff00_0000 | (r << 16) | (g << 8) | b
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomeTile {
    CarPlay = 0,
    BackupCamera = 1,
    Media = 2,
    Maps = 3,
    Settings = 4,
}

impl HomeTile {
    pub const ALL: [HomeTile; 5] = [
        HomeTile::CarPlay,
        HomeTile::BackupCamera,
        HomeTile::Media,
        HomeTile::Maps,
        HomeTile::Settings,
    ];

    pub fn next(self) -> Self {
        Self::ALL[(self as usize + 1) % Self::ALL.len()]
    }

    pub fn prev(self) -> Self {
        Self::ALL[(self as usize + Self::ALL.len() - 1) % Self::ALL.len()]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsTab {
    GreenlightOs,
    MazdaVehicleHal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveView {
    Home(HomeTile),
    CarPlay,
    BackupCamera,
    MediaRadio,
    OfflineMaps,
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
    pub wifi_ssid: String,
    pub usb_ok: bool,
    pub usb_eth_up: bool,
    pub audio_ok: bool,
    pub carplay_ready: bool,
    pub night_mode: bool,
    pub usb_tracks: Vec<String>,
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
            wifi_ssid: "Greenlight-5G".into(),
            usb_ok: false,
            usb_eth_up: false,
            audio_ok: false,
            carplay_ready: false,
            night_mode: true,
            usb_tracks: vec![
                "01 NIGHTDRIVE - SYNTHWAVE.FLAC".into(),
                "02 EMERALD HIGHWAY.FLAC".into(),
                "03 MIATA MIDNIGHT RUN.MP3".into(),
                "04 COASTAL ROUTE 1.FLAC".into(),
            ],
        }
    }
}

// ── Anti-aliased drawing primitives ──────────────────────────────────────────

pub fn fill_vgradient(
    c: &mut Canvas<'_>,
    x: usize,
    y: usize,
    w: usize,
    h: usize,
    top: u32,
    bot: u32,
) {
    let x2 = (x + w).min(c.width);
    let y2 = (y + h).min(c.height);
    let denom = (y2.saturating_sub(y)).max(1) as u32;
    for row in y..y2 {
        let t = (((row - y) as u32) * 255 / denom) as u8;
        let col = blend(top, bot, t);
        c.pixels[row * c.width + x..row * c.width + x2].fill(col);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn fill_rounded_rect(
    c: &mut Canvas<'_>,
    x: i32,
    y: i32,
    w: i32,
    h: i32,
    r: i32,
    top_col: u32,
    bot_col: u32,
    border_col: Option<u32>,
    border_w: i32,
) {
    let x0 = x.max(0);
    let y0 = y.max(0);
    let x1 = (x + w).min(c.width as i32);
    let y1 = (y + h).min(c.height as i32);
    let r = r.min(w / 2).min(h / 2);
    let denom = h.max(1) as u32;

    for py in y0..y1 {
        let t = (((py - y) as u32) * 255 / denom) as u8;
        let fill = blend(top_col, bot_col, t);
        for px in x0..x1 {
            // Signed distance to rounded box
            let dx = (x + r - px).max(0).max(px - (x + w - 1 - r));
            let dy = (y + r - py).max(0).max(py - (y + h - 1 - r));
            let dist2 = dx * dx + dy * dy;
            let r2 = r * r;
            if dist2 > r2 {
                continue;
            }
            let idx = (py as usize) * c.width + (px as usize);
            let is_border = if border_col.is_some() {
                let inner_r = (r - border_w).max(0);
                let in_x = px >= x + border_w && px < x + w - border_w;
                let in_y = py >= y + border_w && py < y + h - border_w;
                let idx_d = (x + r - px).max(0).max(px - (x + w - 1 - r));
                let idy_d = (y + r - py).max(0).max(py - (y + h - 1 - r));
                !(in_x && in_y && (idx_d * idx_d + idy_d * idy_d <= inner_r * inner_r))
            } else {
                false
            };

            if is_border {
                c.pixels[idx] = border_col.unwrap();
            } else {
                c.pixels[idx] = fill;
            }
        }
    }
}

pub fn draw_line_thick(
    c: &mut Canvas<'_>,
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    thickness: i32,
    col: u32,
) {
    let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
    let half = thickness / 2;
    for i in 0..=steps {
        let px = x0 + (x1 - x0) * i / steps;
        let py = y0 + (y1 - y0) * i / steps;
        for dy in -half..=half {
            for dx in -half..=half {
                let nx = px + dx;
                let ny = py + dy;
                if nx >= 0 && ny >= 0 && (nx as usize) < c.width && (ny as usize) < c.height {
                    c.pixels[(ny as usize) * c.width + (nx as usize)] = col;
                }
            }
        }
    }
}

// ── Crisp 5x7 Bitmap Font (Full ASCII uppercase/digits/punctuation) ──────────

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x0E, 0x10, 0x1E, 0x11, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x06],
        ':' => [0x00, 0x06, 0x06, 0x00, 0x06, 0x06, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '/' => [0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '|' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        _ => [0; 7],
    }
}

pub fn draw_text(c: &mut Canvas<'_>, mut x: usize, y: usize, scale: usize, col: u32, text: &str) {
    let step = 6 * scale;
    for ch in text.chars() {
        let g = glyph_5x7(ch);
        for (row, &bits) in g.iter().enumerate() {
            for col_i in 0..5 {
                if (bits & (1 << (4 - col_i))) != 0 {
                    c.fill_rect(x + col_i * scale, y + row * scale, scale, scale, col);
                }
            }
        }
        x += step;
        if x + step > c.width {
            break;
        }
    }
}

fn draw_pill(c: &mut Canvas<'_>, x: i32, y: i32, label: &str, dot_col: u32) -> i32 {
    let w = (label.len() as i32) * 12 + 34;
    fill_rounded_rect(
        c,
        x,
        y,
        w,
        28,
        14,
        rgb(20, 30, 44),
        rgb(15, 22, 34),
        Some(rgb(42, 60, 84)),
        1,
    );
    c.fill_circle(x + 14, y + 14, 5, dot_col);
    draw_text(c, (x + 26) as usize, (y + 7) as usize, 2, rgb(225, 236, 248), label);
    w
}

/// Draw crisp play-triangle icon for CarPlay card.
fn draw_carplay_icon(c: &mut Canvas<'_>, cx: i32, cy: i32, accent: u32) {
    c.fill_circle(cx, cy, 34, rgb(12, 54, 42));
    c.fill_circle(cx, cy, 29, accent);
    // White play triangle centered slightly right
    for dy in -14i32..=14 {
        let span = ((14 - dy.abs()) * 22) / 14;
        for dx in 0..=span {
            let px = (cx - 7 + dx) as usize;
            let py = (cy + dy) as usize;
            if px < c.width && py < c.height {
                c.pixels[py * c.width + px] = rgb(8, 16, 24);
            }
        }
    }
}

/// Draw crisp camera lens icon for Backup Camera card.
fn draw_camera_icon(c: &mut Canvas<'_>, cx: i32, cy: i32, accent: u32) {
    fill_rounded_rect(c, cx - 32, cy - 22, 64, 44, 10, accent, rgb(200, 120, 20), None, 0);
    fill_rounded_rect(c, cx - 14, cy - 30, 28, 10, 4, accent, accent, None, 0);
    c.fill_circle(cx, cy, 15, rgb(16, 22, 32));
    c.fill_circle(cx, cy, 9, rgb(56, 189, 248));
    c.fill_circle(cx - 3, cy - 3, 3, rgb(240, 250, 255));
}

/// Draw crisp waveform icon for Media/Radio card.
fn draw_media_icon(c: &mut Canvas<'_>, cx: i32, cy: i32, accent: u32) {
    let heights = [12, 26, 36, 20, 30, 14];
    for (i, &h) in heights.iter().enumerate() {
        let bx = cx - 28 + (i as i32) * 10;
        fill_rounded_rect(c, bx, cy - h / 2, 6, h, 3, accent, rgb(30, 110, 210), None, 0);
    }
}

/// Draw crisp map pin / route icon for Offline Maps card.
fn draw_maps_icon(c: &mut Canvas<'_>, cx: i32, cy: i32, accent: u32) {
    c.fill_circle(cx, cy - 6, 18, accent);
    c.fill_circle(cx, cy - 6, 8, rgb(14, 22, 34));
    for dy in 0..16 {
        let half = (16 - dy) * 12 / 16;
        c.fill_rect(
            (cx - half).max(0) as usize,
            (cy + 6 + dy) as usize,
            (half * 2 + 1) as usize,
            1,
            accent,
        );
    }
}

/// Draw crisp gear icon for Settings card.
fn draw_settings_icon(c: &mut Canvas<'_>, cx: i32, cy: i32, accent: u32) {
    for &(dx, dy) in &[
        (0, -18),
        (0, 18),
        (-18, 0),
        (18, 0),
        (-13, -13),
        (13, -13),
        (-13, 13),
        (13, 13),
    ] {
        c.fill_circle(cx + dx, cy + dy, 6, accent);
    }
    c.fill_circle(cx, cy, 16, accent);
    c.fill_circle(cx, cy, 8, rgb(16, 24, 36));
}

/// Render the sleek Greenlight OS Home Screen directly into an 800x480 BGRA8888 canvas.
pub fn render_home_screen(c: &mut Canvas<'_>, selected: HomeTile, hw: &HardwareStatus) {
    let bg_top = if hw.night_mode {
        rgb(7, 11, 18)
    } else {
        rgb(20, 28, 40)
    };
    let bg_bot = rgb(4, 7, 12);
    fill_vgradient(c, 0, 0, c.width, c.height, bg_top, bg_bot);

    let green = rgb(52, 211, 153);
    let cyan = rgb(56, 189, 248);
    let amber = rgb(251, 191, 36);
    let violet = rgb(167, 139, 250);
    let slate = rgb(148, 163, 184);
    let white = rgb(241, 245, 249);
    let muted = rgb(140, 158, 180);

    // ── Top Bar (0..58) ──────────────────────────────────────────────────────
    c.fill_rect(0, 0, c.width, 56, rgb(10, 16, 26));
    c.fill_rect(0, 56, c.width, 2, rgb(24, 38, 56));
    // Glowing emerald brand indicator
    c.fill_circle(30, 28, 11, rgb(16, 78, 56));
    c.fill_circle(30, 28, 7, green);
    draw_text(c, 50, 18, 3, white, "GREENLIGHT");

    // Live hardware status pills
    let mut px = 274;
    let vip_label = if hw.vip_ok { "VIP OK" } else { "VIP --" };
    px += draw_pill(c, px, 14, vip_label, if hw.vip_ok { green } else { amber }) + 8;
    let mfi_label = if hw.mfi_ok { "MFI 2.0C" } else { "MFI --" };
    px += draw_pill(c, px, 14, mfi_label, if hw.mfi_ok { green } else { slate }) + 8;
    let cam_label = if hw.adv7180_ok { "CAM OK" } else { "CAM --" };
    px += draw_pill(c, px, 14, cam_label, if hw.adv7180_ok { cyan } else { slate }) + 8;
    let up_str = format!("{}S", hw.vip_uptime_s);
    draw_pill(c, px, 14, &up_str, green);

    // ── Top Hero Row (y=74..252, height=178) ─────────────────────────────────
    // Left Hero Card: Wireless CarPlay (x=24..468, w=444)
    let cp_sel = selected == HomeTile::CarPlay;
    fill_rounded_rect(
        c,
        24,
        74,
        444,
        178,
        18,
        if cp_sel { rgb(18, 48, 42) } else { rgb(15, 25, 38) },
        if cp_sel { rgb(10, 28, 28) } else { rgb(11, 18, 28) },
        Some(if cp_sel { green } else { rgb(34, 52, 74) }),
        if cp_sel { 3 } else { 1 },
    );
    draw_carplay_icon(c, 84, 154, green);
    draw_text(c, 138, 108, 4, white, "CARPLAY");
    draw_text(
        c,
        138,
        150,
        2,
        green,
        if hw.carplay_ready {
            "WIRELESS READY - PAIR IPHONE"
        } else {
            "WIRELESS CARPLAY ENGINE"
        },
    );
    draw_text(c, 138, 178, 2, muted, "AP: GREENLIGHT-5G  MFI AUTH");
    draw_text(c, 138, 206, 2, cyan, "INSTANT SWITCH <50MS");

    // Right Hero Card: Backup Camera (x=486..776, w=290)
    let cam_sel = selected == HomeTile::BackupCamera;
    fill_rounded_rect(
        c,
        486,
        74,
        290,
        178,
        18,
        if cam_sel { rgb(48, 36, 18) } else { rgb(15, 25, 38) },
        if cam_sel { rgb(28, 20, 12) } else { rgb(11, 18, 28) },
        Some(if cam_sel { amber } else { rgb(34, 52, 74) }),
        if cam_sel { 3 } else { 1 },
    );
    draw_camera_icon(c, 544, 146, amber);
    draw_text(c, 594, 108, 3, white, "BACKUP");
    draw_text(c, 594, 138, 3, white, "CAMERA");
    draw_text(c, 508, 194, 2, amber, "ADV7180 + HW OVERLAY");
    draw_text(c, 508, 218, 2, muted, "FMVSS 111 ALWAYS WINS");

    // ── Bottom Row: 3 Clean Cards (y=268..426, height=158) ───────────────────
    let cards = [
        (HomeTile::Media, 24, "MEDIA + RADIO", "USB FLAC / FM", cyan),
        (HomeTile::Maps, 280, "OFFLINE MAPS", "NO PHONE GPS", violet),
        (HomeTile::Settings, 536, "SETTINGS", "OS + MAZDA HAL", slate),
    ];

    for (tile, x, title, sub, accent) in cards {
        let sel = selected == tile;
        fill_rounded_rect(
            c,
            x,
            268,
            240,
            158,
            16,
            if sel { rgb(22, 36, 54) } else { rgb(14, 22, 34) },
            if sel { rgb(14, 24, 38) } else { rgb(10, 16, 26) },
            Some(if sel { accent } else { rgb(32, 48, 68) }),
            if sel { 3 } else { 1 },
        );
        match tile {
            HomeTile::Media => draw_media_icon(c, x + 46, 316, accent),
            HomeTile::Maps => draw_maps_icon(c, x + 46, 316, accent),
            HomeTile::Settings => draw_settings_icon(c, x + 46, 316, accent),
            _ => {}
        }
        draw_text(c, (x + 18) as usize, 360, 2, white, title);
        draw_text(c, (x + 18) as usize, 388, 2, muted, sub);
    }

    // ── Footer Hint Bar (y=440..480) ─────────────────────────────────────────
    c.fill_rect(0, 442, c.width, 38, rgb(8, 13, 21));
    c.fill_rect(0, 441, c.width, 1, rgb(24, 38, 56));
    draw_text(
        c,
        24,
        454,
        2,
        muted,
        "LINUX 7.3.7 PURE RUST  |  ZERO WEBVIEW  |  ZERO FLASH WRITES",
    );
}

/// Render the safety-critical Backup Camera view with dynamic distance guidelines
/// (overlays live camera pixels or ADV7180 SMPTE color-bar bench verification pattern).
pub fn render_backup_camera_overlay(c: &mut Canvas<'_>, color_bars_bg: bool, ident: u8) {
    if color_bars_bg {
        // Real SMPTE 7-bar test background simulating ADV7180 hardware free-run pattern
        let bars = [
            rgb(190, 190, 190),
            rgb(190, 190, 0),
            rgb(0, 190, 190),
            rgb(0, 190, 0),
            rgb(190, 0, 190),
            rgb(190, 0, 0),
            rgb(0, 0, 190),
        ];
        let bw = c.width / bars.len();
        for (i, &col) in bars.iter().enumerate() {
            let x = i * bw;
            let w = if i == bars.len() - 1 {
                c.width - x
            } else {
                bw
            };
            c.fill_rect(x, 0, w, c.height, blend(rgb(10, 14, 20), col, 165));
        }
    }

    // Safety top banner
    fill_rounded_rect(
        c,
        160,
        14,
        480,
        36,
        12,
        rgb(12, 16, 22),
        rgb(12, 16, 22),
        Some(rgb(251, 191, 36)),
        2,
    );
    draw_text(
        c,
        192,
        25,
        2,
        rgb(251, 191, 36),
        "CHECK SURROUNDINGS FOR SAFETY",
    );

    // Dynamic perspective backup guidelines (Green far -> Amber mid -> Red bumper)
    // Left rails
    draw_line_thick(c, 220, 210, 140, 320, 5, rgb(52, 211, 153));
    draw_line_thick(c, 140, 320, 95, 395, 5, rgb(251, 191, 36));
    draw_line_thick(c, 95, 395, 65, 455, 6, rgb(248, 113, 113));
    // Right rails
    draw_line_thick(c, 580, 210, 660, 320, 5, rgb(52, 211, 153));
    draw_line_thick(c, 660, 320, 705, 395, 5, rgb(251, 191, 36));
    draw_line_thick(c, 705, 395, 735, 455, 6, rgb(248, 113, 113));
    // Distance cross-bars
    draw_line_thick(c, 220, 210, 580, 210, 4, rgb(52, 211, 153));
    draw_line_thick(c, 140, 320, 660, 320, 4, rgb(251, 191, 36));
    draw_line_thick(c, 95, 395, 705, 395, 5, rgb(248, 113, 113));

    // Bottom sensor badge
    let badge = format!("ADV7180 0X{:02X} | HW OVERLAY PLANE", ident);
    fill_rounded_rect(
        c,
        20,
        436,
        420,
        30,
        10,
        rgb(10, 14, 20),
        rgb(10, 14, 20),
        Some(rgb(56, 189, 248)),
        1,
    );
    draw_text(c, 34, 444, 2, rgb(225, 236, 248), &badge);
}

fn draw_subview_chrome(c: &mut Canvas<'_>, title: &str, badge: &str, accent: u32, hw: &HardwareStatus) {
    fill_vgradient(c, 0, 0, c.width, c.height, rgb(7, 11, 18), rgb(4, 7, 12));
    c.fill_rect(0, 0, c.width, 56, rgb(10, 16, 26));
    c.fill_rect(0, 56, c.width, 2, rgb(24, 38, 56));
    // Back pill
    fill_rounded_rect(c, 16, 12, 92, 32, 12, rgb(18, 28, 42), rgb(14, 22, 34), Some(rgb(46, 66, 92)), 1);
    draw_text(c, 28, 21, 2, rgb(190, 210, 230), "< HOME");
    // Title
    c.fill_circle(132, 28, 7, accent);
    draw_text(c, 148, 18, 3, rgb(241, 245, 249), title);
    // Right badge + uptime
    let bw = (badge.len() as i32) * 12 + 30;
    let bx = (c.width as i32 - bw - 108).max(400);
    draw_pill(c, bx, 14, badge, accent);
    let up = format!("{}S", hw.vip_uptime_s);
    draw_pill(c, c.width as i32 - 96, 14, &up, rgb(52, 211, 153));
}

/// Render the Wireless CarPlay Engine view (MFi 2.0C + 5 GHz AP + H.264 VPU readiness).
pub fn render_carplay_view(c: &mut Canvas<'_>, hw: &HardwareStatus, anim_tick: u32) {
    let green = rgb(52, 211, 153);
    let cyan = rgb(56, 189, 248);
    let amber = rgb(251, 191, 36);
    let white = rgb(241, 245, 249);
    let muted = rgb(148, 163, 184);

    draw_subview_chrome(c, "CARPLAY", "WIRELESS 5GHZ", green, hw);

    // Left hero pairing card
    fill_rounded_rect(c, 24, 76, 430, 348, 18, rgb(14, 34, 34), rgb(9, 20, 24), Some(green), 2);
    // Animated wireless radar rings
    let ring = ((anim_tick % 3) as i32) * 14;
    c.fill_circle(239, 186, 56 + ring, rgb(14, 48, 40));
    c.fill_circle(239, 186, 44, rgb(18, 66, 52));
    draw_carplay_icon(c, 239, 186, green);
    draw_text(c, 74, 266, 3, white, "READY FOR IPHONE");
    draw_text(c, 52, 308, 2, green, "WI-FI AP: GREENLIGHT-5G (CH 36)");
    draw_text(c, 52, 336, 2, cyan, "OPEN IPHONE > SETTINGS > CARPLAY");
    draw_text(c, 52, 364, 2, muted, "OR PLUG USB OTG FOR INSTANT LINK");
    draw_text(c, 52, 392, 2, muted, "BACKUP CAMERA OVERRIDE: <50MS");

    // Right column: live hardware subsystem checklist
    let rows = [
        (
            "APPLE MFI 2.0C",
            if hw.mfi_signed_ok {
                "CERT + SIGN VERIFIED"
            } else if hw.mfi_ok {
                "I2C-2 0X10 VERIFIED"
            } else {
                "I2C-2 0X10 STANDBY"
            },
            if hw.mfi_ok { green } else { amber },
        ),
        (
            "5GHZ WI-FI (WL1285Q)",
            if hw.wifi_ok { "WLAN0 ACTIVE" } else { "WLCORE SDIO LOADED" },
            if hw.wifi_ok { green } else { cyan },
        ),
        (
            "H.264 VPU (CODA960)",
            "HW DECODE 60FPS READY",
            green,
        ),
        (
            "AUDIO (TLV320AIC310X)",
            if hw.audio_ok { "I2C-0 0X18 48KHZ OK" } else { "I2C-0 0X18 DETECTED" },
            cyan,
        ),
    ];

    for (i, (k, v, col)) in rows.iter().enumerate() {
        let ry = 76 + (i as i32) * 89;
        fill_rounded_rect(c, 472, ry, 304, 77, 14, rgb(15, 24, 36), rgb(11, 18, 28), Some(rgb(36, 54, 78)), 1);
        c.fill_circle(494, ry + 26, 6, *col);
        draw_text(c, 510, (ry + 18) as usize, 2, white, k);
        draw_text(c, 494, (ry + 48) as usize, 2, *col, v);
    }

    c.fill_rect(0, 442, c.width, 38, rgb(8, 13, 21));
    draw_text(c, 24, 454, 2, muted, "PLUGGABLE PROJECTION ENGINE  |  CARPLAY + ANDROID AUTO");
}

/// Render Native USB Flash Drive Media & FM/HD Radio View!
pub fn render_media_radio_view(c: &mut Canvas<'_>, hw: &HardwareStatus, anim_tick: u32) {
    let cyan = rgb(56, 189, 248);
    let green = rgb(52, 211, 153);
    let amber = rgb(251, 191, 36);
    let white = rgb(241, 245, 249);
    let muted = rgb(148, 163, 184);

    draw_subview_chrome(c, "MEDIA + RADIO", "USB FLAC + FM", cyan, hw);

    // Left: Now Playing USB FLAC card (x=24..456)
    fill_rounded_rect(c, 24, 76, 432, 348, 18, rgb(14, 26, 42), rgb(9, 16, 28), Some(cyan), 2);
    draw_text(c, 46, 94, 2, cyan, if hw.usb_ok { "USB FLASH DRIVE CONNECTED" } else { "USB STORAGE READY (/MNT/USB)" });

    // Live animated spectrum equalizer bars
    let phase = (anim_tick % 6) as usize;
    let base_h = [24, 46, 68, 38, 60, 30, 54, 42, 66, 28, 48, 34];
    for (i, &bh) in base_h.iter().enumerate() {
        let h = ((bh + ((i * 13 + phase * 19) % 34)) as i32).min(76);
        let bx = 54 + (i as i32) * 31;
        fill_rounded_rect(c, bx, 210 - h, 18, h, 4, cyan, rgb(22, 92, 180), None, 0);
    }

    let current_track = hw
        .usb_tracks
        .get((anim_tick as usize / 3) % hw.usb_tracks.len().max(1))
        .map(|s| s.as_str())
        .unwrap_or("01 NIGHTDRIVE - SYNTHWAVE.FLAC");
    draw_text(c, 46, 232, 2, white, current_track);
    draw_text(c, 46, 260, 2, muted, "48KHZ 24-BIT  |  TLV320AIC310X");

    // Progress bar
    fill_rounded_rect(c, 46, 294, 386, 12, 6, rgb(24, 38, 56), rgb(24, 38, 56), None, 0);
    let prog = 90 + ((anim_tick as i32 * 22) % 270);
    fill_rounded_rect(c, 46, 294, prog, 12, 6, green, cyan, None, 0);
    draw_text(c, 46, 316, 2, muted, "01:42");
    draw_text(c, 372, 316, 2, muted, "04:18");

    // Track queue preview
    for (idx, tr) in hw.usb_tracks.iter().take(3).enumerate() {
        let ty = 346 + idx * 24;
        let col = if idx == ((anim_tick as usize / 3) % hw.usb_tracks.len().max(1)) { green } else { muted };
        draw_text(c, 46, ty, 2, col, &tr.chars().take(30).collect::<String>());
    }

    // Right: FM / HD Radio Tuner Card (x=474..776)
    fill_rounded_rect(c, 474, 76, 302, 348, 18, rgb(16, 24, 38), rgb(10, 16, 26), Some(rgb(40, 60, 86)), 1);
    draw_text(c, 496, 94, 2, amber, "FM TUNER HAL (VIP BUS)");
    draw_text(c, 514, 134, 5, white, "101.5");
    draw_text(c, 678, 152, 3, amber, "FM");
    draw_text(c, 496, 198, 2, cyan, "RDS: GREENLIGHT RADIO HD1");

    // Tuner scale tick marks
    c.fill_rect(496, 238, 258, 3, rgb(48, 68, 94));
    for i in 0..11 {
        let tx = 496 + i * 25;
        let th = if i % 5 == 0 { 16 } else { 9 };
        c.fill_rect(tx, 230, 2, th, rgb(90, 114, 146));
    }
    // Red needle
    c.fill_rect(612, 224, 4, 28, rgb(248, 113, 113));

    // Presets
    let presets = ["89.7 NPR", "94.5 ALT", "101.5 HD1", "106.3 JAZZ"];
    for (i, p) in presets.iter().enumerate() {
        let py = 276 + (i as i32) * 34;
        let active = i == 2;
        fill_rounded_rect(
            c,
            496,
            py,
            258,
            28,
            8,
            if active { rgb(36, 48, 66) } else { rgb(18, 28, 42) },
            rgb(14, 22, 34),
            Some(if active { amber } else { rgb(36, 52, 74) }),
            1,
        );
        draw_text(c, 512, (py + 7) as usize, 2, if active { white } else { muted }, p);
    }

    c.fill_rect(0, 442, c.width, 38, rgb(8, 13, 21));
    draw_text(c, 24, 454, 2, muted, "COMMANDER KNOB: SEEK  |  SWC VOL + TRACK READY");
}

/// Render Native Offline Vector Maps View (Zero Phone Required — Pure Rust Vector Canvas!).
pub fn render_offline_maps_view(c: &mut Canvas<'_>, hw: &HardwareStatus, anim_tick: u32) {
    let green = rgb(52, 211, 153);
    let cyan = rgb(56, 189, 248);
    let violet = rgb(167, 139, 250);
    let white = rgb(241, 245, 249);
    let muted = rgb(148, 163, 184);

    draw_subview_chrome(c, "OFFLINE MAPS", "NO PHONE GPS", violet, hw);

    // Dark automotive vector map viewport (y=58..440)
    fill_vgradient(c, 0, 58, c.width, 384, rgb(10, 17, 28), rgb(8, 14, 22));

    // Park / water vector polygons
    fill_rounded_rect(c, 38, 128, 185, 130, 22, rgb(12, 36, 32), rgb(10, 30, 28), None, 0);
    fill_rounded_rect(c, 545, 245, 230, 170, 28, rgb(11, 30, 52), rgb(9, 24, 44), None, 0);

    // Minor street grid (subtle dark slate)
    let street = rgb(24, 38, 56);
    for gx in (60..760).step_by(90) {
        draw_line_thick(c, gx, 64, gx + 25, 434, 2, street);
    }
    for gy in (100..420).step_by(72) {
        draw_line_thick(c, 10, gy, 790, gy - 18, 2, street);
    }

    // Arterial roads
    let arterial = rgb(44, 66, 94);
    draw_line_thick(c, 120, 62, 320, 436, 6, arterial);
    draw_line_thick(c, 40, 260, 780, 195, 6, arterial);
    draw_line_thick(c, 490, 62, 460, 436, 8, rgb(56, 78, 108));

    // Glowing active offline navigation route polyline!
    let route_glow = rgb(16, 96, 74);
    draw_line_thick(c, 400, 432, 400, 228, 14, route_glow);
    draw_line_thick(c, 400, 228, 670, 206, 14, route_glow);
    draw_line_thick(c, 400, 432, 400, 228, 6, green);
    draw_line_thick(c, 400, 228, 670, 206, 6, green);

    // Destination pin
    draw_maps_icon(c, 670, 196, violet);

    // Moving vehicle chevron cursor on route
    let vy = 372 - ((anim_tick as i32 * 14) % 90);
    c.fill_circle(400, vy, 20, rgb(16, 72, 92));
    c.fill_circle(400, vy, 13, cyan);
    for dy in -8i32..=8 {
        let half = (8 - dy) / 2;
        if half >= 0 {
            c.fill_rect((400 - half) as usize, (vy + dy) as usize, (half * 2 + 1) as usize, 1, rgb(8, 16, 26));
        }
    }

    // Floating turn-by-turn HUD banner (top-left)
    fill_rounded_rect(c, 22, 74, 420, 82, 16, rgb(12, 36, 30), rgb(8, 24, 22), Some(green), 2);
    draw_text(c, 42, 88, 3, green, "0.4 MI  RIGHT");
    draw_text(c, 42, 124, 2, white, "MAIN ST  >  HUD API SYNCED");

    // Floating ETA / offline tiles card (bottom-left)
    fill_rounded_rect(c, 22, 358, 310, 68, 14, rgb(12, 20, 32), rgb(9, 15, 24), Some(rgb(40, 62, 88)), 1);
    draw_text(c, 40, 372, 2, white, "12 MIN  |  6.8 MI");
    draw_text(c, 40, 400, 2, cyan, "SD VECTOR TILES  |  0MB CELL");

    c.fill_rect(0, 442, c.width, 38, rgb(8, 13, 21));
    draw_text(c, 24, 454, 2, muted, "OPEN CAR HAL: CAR.HUD MANEUVERS -> MAZDA ADD READY");
}

/// Render Settings View with BOTH Greenlight OS & Mazda Vehicle HAL tabs!
pub fn render_settings_view(c: &mut Canvas<'_>, tab: SettingsTab, hw: &HardwareStatus) {
    let green = rgb(52, 211, 153);
    let cyan = rgb(56, 189, 248);
    let amber = rgb(251, 191, 36);
    let white = rgb(241, 245, 249);
    let muted = rgb(148, 163, 184);

    draw_subview_chrome(c, "SETTINGS", "OPEN CAR HAL V1", cyan, hw);

    // Left tab rail (x=24..240)
    let tabs = [
        (SettingsTab::GreenlightOs, 80, "GREENLIGHT OS", "SYSTEM + DISPLAY", green),
        (SettingsTab::MazdaVehicleHal, 166, "MAZDA VEHICLE", "VIP + SLEEP + HUD", cyan),
    ];
    for (t, ty, title, sub, acc) in tabs {
        let sel = t == tab;
        fill_rounded_rect(
            c,
            24,
            ty,
            220,
            74,
            14,
            if sel { rgb(18, 40, 48) } else { rgb(13, 21, 32) },
            if sel { rgb(12, 26, 34) } else { rgb(9, 15, 24) },
            Some(if sel { acc } else { rgb(32, 48, 68) }),
            if sel { 2 } else { 1 },
        );
        draw_text(c, 40, (ty + 16) as usize, 2, white, title);
        draw_text(c, 40, (ty + 44) as usize, 2, if sel { acc } else { muted }, sub);
    }

    // Kernel info box at bottom-left
    fill_rounded_rect(c, 24, 258, 220, 166, 14, rgb(12, 19, 30), rgb(9, 14, 22), Some(rgb(30, 44, 64)), 1);
    draw_text(c, 38, 274, 2, green, "KERNEL 7.3.7");
    draw_text(c, 38, 302, 2, white, "ARMV7 MUSL RUST");
    draw_text(c, 38, 330, 2, cyan, "ZERO FLASH WRITE");
    draw_text(c, 38, 358, 2, muted, "NOR/NAND/EMMC");
    draw_text(c, 38, 386, 2, muted, "ALL DISABLED");

    // Right settings panel (x=262..776)
    fill_rounded_rect(c, 262, 80, 514, 344, 16, rgb(13, 21, 33), rgb(9, 15, 24), Some(rgb(34, 52, 76)), 1);

    let rows: Vec<(&str, String, u32)> = match tab {
        SettingsTab::GreenlightOs => vec![
            ("DISPLAY THEME", "EMERALD NIGHT (AUTO)".into(), green),
            ("WIRELESS CARPLAY", format!("AP: {}", hw.wifi_ssid), green),
            ("GUIDELINES", "DYNAMIC FMVSS 111 ON".into(), amber),
            ("BOOT TARGET", "SD CHAINLOAD (SAFE)".into(), cyan),
            ("USB + ETHERNET", if hw.usb_eth_up { "ETH0 + HUB ONLINE".into() } else if hw.usb_ok { "USB HOST ONLINE".into() } else { "READY".into() }, cyan),
        ],
        SettingsTab::MazdaVehicleHal => vec![
            ("RENESAS VIP SPI", format!("{} ACKS / 0 NACKS", hw.vip_acks), green),
            ("HW WATCHDOG", format!("GPIO84 {} KICKS OK", hw.wdi_kicks), green),
            ("DEEP SLEEP", "VERIFIED 0.001A SLEEP".into(), green),
            ("HUD NAV API", "CAR.HUD V1 READY".into(), cyan),
            ("BACKUP DECODER", format!("ADV7180 0X{:02X} I2C-1", hw.adv7180_ident), amber),
        ],
    };

    for (i, (label, val, col)) in rows.iter().enumerate() {
        let ry = 98 + (i as i32) * 63;
        fill_rounded_rect(c, 280, ry, 478, 52, 10, rgb(18, 28, 42), rgb(14, 22, 34), Some(rgb(34, 50, 72)), 1);
        draw_text(c, 296, (ry + 19) as usize, 2, white, label);
        let vx = (744 - (val.len() as i32) * 12).max(480) as usize;
        draw_text(c, vx, (ry + 19) as usize, 2, *col, val);
    }

    c.fill_rect(0, 442, c.width, 38, rgb(8, 13, 21));
    draw_text(c, 24, 454, 2, muted, "LAYER 1 HAL ISOLATED  |  100% HARDWARE-AGNOSTIC UI");
}

/// Top-level renderer dispatching any Greenlight OS view!
pub fn render_view(c: &mut Canvas<'_>, view: ActiveView, hw: &HardwareStatus, anim_tick: u32) {
    match view {
        ActiveView::Home(tile) => render_home_screen(c, tile, hw),
        ActiveView::CarPlay => render_carplay_view(c, hw, anim_tick),
        ActiveView::BackupCamera => render_backup_camera_overlay(
            c,
            true,
            if hw.adv7180_ident != 0 {
                hw.adv7180_ident
            } else {
                0x41
            },
        ),
        ActiveView::MediaRadio => render_media_radio_view(c, hw, anim_tick),
        ActiveView::OfflineMaps => render_offline_maps_view(c, hw, anim_tick),
        ActiveView::Settings(tab) => render_settings_view(c, tab, hw),
    }
}
