//! Greenlight OS Shared Display Types & FMVSS 111 Emergency CPU Fallback (800×480 BGRA).
//!
//! Primary UI rendering runs exclusively on Vivante GC2000 `etnaviv` GLES2 (`greenlight-kodo`).
//! This module retains only:
//! - Shared view/status types (`ActiveView`, `HomeTile`, `SettingsTab`, `HardwareStatus`)
//! - A zero-allocation FMVSS 111 emergency CPU fallback (`UiRenderer`) that blits live ADV7180
//!   Backup Camera or live CarPlay SHM frames directly and clears to pure `#000000` black
//!   otherwise (all legacy CPU Home/Settings/FM dashboards and bitmap fonts removed).

use crate::Canvas;

pub const SCREEN_W: usize = 800;
pub const SCREEN_H: usize = 480;

const PURE_BLACK_XRGB: u32 = 0xff00_0000;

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

/// Zero-allocation FMVSS 111 emergency CPU fallback renderer.
///
/// Only active if Vivante GC2000 `etnaviv` GLES2 is unavailable:
/// - `ActiveView::BackupCamera`: direct memcpy of live ADV7180 CVBS frame, or pure `#000000` black
///   if no signal is locked (never synthetic/demo imagery).
/// - `ActiveView::CarPlay`: direct memcpy of live CarPlay SHM frame when active, else `#000000`.
/// - All other views: pure `#000000` black.
#[derive(Debug, Default, Clone, Copy)]
pub struct UiRenderer;

impl UiRenderer {
    pub fn new() -> Self {
        Self
    }

    pub fn render(
        &mut self,
        c: &mut Canvas<'_>,
        view: ActiveView,
        _hw: &HardwareStatus,
        _measured_fps: f32,
        live_projection: Option<&[u32]>,
        live_camera: Option<&[u32]>,
    ) {
        match view {
            ActiveView::BackupCamera => {
                if let Some(frame) = live_camera {
                    let n = c.pixels.len().min(frame.len());
                    c.pixels[..n].copy_from_slice(&frame[..n]);
                } else {
                    c.clear(PURE_BLACK_XRGB);
                }
            }
            ActiveView::CarPlay => {
                if let Some(frame) = live_projection {
                    let n = c.pixels.len().min(frame.len());
                    c.pixels[..n].copy_from_slice(&frame[..n]);
                } else {
                    c.clear(PURE_BLACK_XRGB);
                }
            }
            _ => c.clear(PURE_BLACK_XRGB),
        }
    }
}
