//! Silicon hardware probe & live sysfs telemetry for Mazda Connect Gen-1 CMU.

use crate::media;
use greenlight_compositor::ui::HardwareStatus;
use greenlight_hal_mazda_gen1::{adv7180, lvds_uart, mfi};
use std::path::Path;
use std::sync::atomic::{AtomicU16, Ordering};
use std::sync::{Arc, Mutex};

pub fn run_hw_probe(
    status: Option<&Arc<Mutex<HardwareStatus>>>,
    desired_brightness: Option<&Arc<AtomicU16>>,
) {
    println!("=== GREENLIGHT OS SILICON HARDWARE PROBE ===");

    // 1. ADV7180 Backup Camera Decoder on i2c-1 @ 0x20
    match adv7180::linux::Adv7180I2c::open(adv7180::ADV7180_I2C_DEV, adv7180::ADV7180_I2C_ADDR) {
        Ok(mut cam) => match cam.status() {
            Ok(st) => {
                println!(
                    "ADV7180_OK: ident=0x{:02x} status1=0x{:02x} status3=0x{:02x} in_lock={} free_run={}",
                    st.ident, st.status1, st.status3, st.in_lock, st.free_run_active
                );
                if let Some(s) = status {
                    let mut g = s.lock().unwrap();
                    g.adv7180_ok = true;
                    g.adv7180_ident = st.ident;
                }
                let _ = cam.set_color_bars(true);
            }
            Err(e) => println!("ADV7180_ERR: {e}"),
        },
        Err(e) => println!("ADV7180_OPEN_ERR: {e}"),
    }

    // 2. Apple MFi 2.0C Auth Coprocessor on i2c-2 @ 0x10 (40 kHz + GPIO1_IO16 pulse)
    mfi::linux::MfiI2c::reset_gpio_pulse(mfi::MFI_RESET_GPIO);
    match mfi::linux::MfiI2c::open(mfi::MFI_I2C_DEV, mfi::MFI_I2C_ADDR) {
        Ok(mut chip) => match chip.probe_info() {
            Ok(info) => {
                println!(
                    "MFI_OK: dev_ver=0x{:02x} proto={}.{} cert_len={}",
                    info.device_version, info.proto_major, info.proto_minor, info.cert_len
                );
                if let Some(s) = status {
                    let mut g = s.lock().unwrap();
                    g.mfi_ok = true;
                    g.mfi_cert_bytes = info.cert_len;
                }
                if let Ok(cert) = chip.read_certificate(info.cert_len) {
                    println!("MFI_CERT_OK: bytes={}", cert.len());
                }
                if let Ok(sig) = chip.sign_challenge(b"GREENLIGHT_CARPLAY20") {
                    println!("MFI_SIGN_OK: bytes={}", sig.len());
                    if let Some(s) = status {
                        s.lock().unwrap().mfi_signed_ok = true;
                    }
                }
            }
            Err(e) => println!("MFI_PROBE_ERR: {e}"),
        },
        Err(e) => println!("MFI_OPEN_ERR: {e}"),
    }

    // 3. LVDS Display MCU UART1 (/dev/ttymxc0, 230400 8E1)
    // Issue #3 P1-1: respect `desired_brightness` (0 in stealth pre-wake, >=2500 in Reverse,
    // 5000 in normal v1.0 boot) so background silicon probe never flashes the 7" LCD bright!
    let probe_brightness = desired_brightness
        .map(|b| b.load(Ordering::Acquire))
        .unwrap_or(5000);
    let lvds_ok = match lvds_uart::linux::LvdsUart::open(lvds_uart::LVDS_UART_DEV) {
        Ok(mut lvds) => {
            let _ = lvds.set_brightness(probe_brightness);
            println!(
                "LVDS_UART1_OK: {} brightness={}",
                lvds_uart::LVDS_UART_DEV,
                probe_brightness
            );
            true
        }
        Err(e) => {
            println!("LVDS_UART1_ERR: {e}");
            false
        }
    };

    refresh_subsystems(status, Some(lvds_ok));
}

pub fn refresh_subsystems(
    status: Option<&Arc<Mutex<HardwareStatus>>>,
    lvds_ok_override: Option<bool>,
) {
    let usb_devs = std::fs::read_dir("/sys/bus/usb/devices")
        .map(|r| r.count())
        .unwrap_or(0);
    let eth0 = Path::new("/sys/class/net/eth0").exists();
    let wlan0 = Path::new("/sys/class/net/wlan0").exists();
    let hostapd_up =
        Path::new("/var/run/hostapd/wlan0").exists() || Path::new("/tmp/greenlight-ap-up").exists();
    let hci0 = Path::new("/sys/class/bluetooth/hci0").exists();
    let alsa_cards = std::fs::read_to_string("/proc/asound/cards").unwrap_or_default();
    let alsa_ok = alsa_cards.contains("aic31") || alsa_cards.contains("mazda");
    let vpu_ok = std::fs::read_dir("/sys/class/video4linux")
        .map(|rd| {
            rd.flatten().any(|e| {
                std::fs::read_to_string(e.path().join("name"))
                    .map(|n| n.to_lowercase().contains("coda"))
                    .unwrap_or(false)
            })
        })
        .unwrap_or(false);
    let usb_tracks = media::refresh_usb_music_cache();
    let active_ssid = std::fs::read_to_string("/tmp/greenlight-ssid")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());

    if let Some(s) = status {
        let mut g = s.lock().unwrap();
        g.usb_ok = usb_devs > 0;
        g.usb_eth_up = eth0;
        g.wifi_ok = wlan0;
        g.wifi_ap_active = hostapd_up;
        if let Some(ssid) = active_ssid {
            g.wifi_ssid = ssid;
        }
        g.bt_ok = hci0;
        g.audio_alsa_ok = alsa_ok;
        g.vpu_coda_ok = vpu_ok;
        if let Some(lv) = lvds_ok_override {
            g.lvds_touch_ok = lv;
        }
        g.usb_tracks = usb_tracks.into_iter().map(|(name, _)| name).collect();
    }
}
