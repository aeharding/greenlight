//! Silicon hardware probe & live sysfs telemetry for Mazda Connect Gen-1 CMU.

use crate::media;
use crate::reverse_gpio::DualSourceReverse;
use greenlight_compositor::ui::HardwareStatus;
use greenlight_hal_mazda_gen1::backlight::{DEFAULT_MIN_HW_DUTY, PREWAKE_REVERSE_MIN_BRIGHTNESS};
use greenlight_hal_mazda_gen1::{adv7180, lvds_uart, mfi};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

/// Tracks whether the idempotent MAX9265/MAX9268 + Display MCU cold wake sequence has
/// completed once since daemon startup so secondary Reverse wakes and `input.rs` never resend it.
static LVDS_COLD_WAKE_DONE: AtomicBool = AtomicBool::new(false);

/// Check `/proc/net/if_inet6` for a link-local `fe80::` address on `iface` (zero subprocesses).
pub fn has_ipv6_link_local(iface: &str) -> bool {
    std::fs::read_to_string("/proc/net/if_inet6")
        .map(|content| parse_if_inet6_has_fe80(&content, iface))
        .unwrap_or(false)
}

fn parse_if_inet6_has_fe80(content: &str, iface: &str) -> bool {
    content.lines().any(|line| {
        let mut parts = line.split_whitespace();
        let Some(addr) = parts.next() else {
            return false;
        };
        let Some(name) = parts.last() else {
            return false;
        };
        name == iface && addr.len() == 32 && addr.to_ascii_lowercase().starts_with("fe80")
    })
}

/// Compute the 3-step smooth cold-boot LVDS reveal sequence from `DEFAULT_MIN_HW_DUTY` to `target`
/// (`~80-120 ms` total) so backlit TN-LVDS lifts photons cleanly with Kodo's First Breath spark.
pub fn cold_boot_reveal_steps(target: u16, smooth_reveal: bool) -> Vec<u16> {
    let clamped = target.min(5000);
    if !smooth_reveal || clamped == 0 || clamped <= DEFAULT_MIN_HW_DUTY {
        return vec![clamped];
    }
    let mid = DEFAULT_MIN_HW_DUTY + (clamped - DEFAULT_MIN_HW_DUTY) / 2;
    if mid <= DEFAULT_MIN_HW_DUTY || mid >= clamped {
        vec![DEFAULT_MIN_HW_DUTY, clamped]
    } else {
        vec![DEFAULT_MIN_HW_DUTY, mid, clamped]
    }
}

/// Apply initial LVDS backlight brightness strictly AFTER Frame 0 DRM swap completes (or at T=0
/// if FMVSS 111 Reverse is active), closing `/dev/ttymxc0` immediately so `input.rs` owns UART1
/// cleanly with zero I2C/UART1 contention (#43, #44).
///
/// Returns `(lvds_ok, final_brightness_applied)`.
pub fn apply_initial_lvds_brightness(
    status: Option<&Arc<Mutex<HardwareStatus>>>,
    desired_brightness: &Arc<AtomicU16>,
    dual_rev: &DualSourceReverse,
    smooth_reveal: bool,
) -> (bool, u16) {
    let target = desired_brightness.load(Ordering::Acquire);
    let effective_target = if dual_rev.is_effective_reverse() {
        target.max(PREWAKE_REVERSE_MIN_BRIGHTNESS)
    } else {
        target
    };
    let steps = cold_boot_reveal_steps(
        effective_target,
        smooth_reveal && !dual_rev.is_effective_reverse(),
    );

    let (lvds_ok, final_br) = match lvds_uart::linux::LvdsUart::open(lvds_uart::LVDS_UART_DEV) {
        Ok(mut lvds) => {
            let cold_wake_ran = if !LVDS_COLD_WAKE_DONE.load(Ordering::Acquire) {
                match lvds.cold_wake() {
                    Ok(()) => {
                        LVDS_COLD_WAKE_DONE.store(true, Ordering::Release);
                        true
                    }
                    Err(e) => {
                        eprintln!("LVDS_COLD_WAKE_WARN: {e}");
                        false
                    }
                }
            } else {
                false
            };
            let mut applied = effective_target;
            for (idx, &step_br) in steps.iter().enumerate() {
                if dual_rev.is_effective_reverse() {
                    let rev_br = desired_brightness
                        .load(Ordering::Acquire)
                        .max(PREWAKE_REVERSE_MIN_BRIGHTNESS);
                    let _ = lvds.set_brightness(rev_br);
                    applied = rev_br;
                    break;
                }
                let _ = lvds.set_brightness(step_br);
                applied = step_br;
                if idx + 1 < steps.len() {
                    // Check Reverse every 10 ms during the ~80 ms reveal so Reverse snaps in 0 ms!
                    for _ in 0..4 {
                        if dual_rev.is_effective_reverse() {
                            break;
                        }
                        thread::sleep(Duration::from_millis(10));
                    }
                }
            }
            println!(
                "LVDS_UART1_OK: {} brightness={} steps={} cold_wake={}",
                lvds_uart::LVDS_UART_DEV,
                applied,
                steps.len(),
                cold_wake_ran
            );
            (true, applied)
        }
        Err(e) => {
            println!("LVDS_UART1_ERR: {e}");
            (false, effective_target)
        }
    };

    if let Some(s) = status
        && let Ok(mut g) = s.lock()
    {
        g.lvds_touch_ok = lvds_ok;
        g.brightness = final_br;
    }
    (lvds_ok, final_br)
}

/// Probe ADV7180 (`i2c-1 @ 0x20`) and Apple MFi 2.0C (`i2c-2 @ 0x10`) completely off the critical
/// boot-to-first-frame and LVDS UART1 paths (#44).
///
/// When `enable_adv7180_color_bars` is `false` (live `--cmu` mode), ADV7180 is inspected read-only
/// so live Reverse CVBS hardware is never forced into synthetic color bars (`AGENTS.md` §2).
pub fn run_deferred_i2c_probes(
    status: Option<&Arc<Mutex<HardwareStatus>>>,
    enable_adv7180_color_bars: bool,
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
                if let Some(s) = status
                    && let Ok(mut g) = s.lock()
                {
                    g.adv7180_ok = true;
                    g.adv7180_ident = st.ident;
                }
                if enable_adv7180_color_bars {
                    let _ = cam.set_color_bars(true);
                }
            }
            Err(e) => println!("ADV7180_ERR: {e}"),
        },
        Err(e) => println!("ADV7180_OPEN_ERR: {e}"),
    }

    // 2. Apple MFi 2.0C Auth Coprocessor on i2c-2 @ 0x10 (40 kHz + GPIO1_IO16 wake fallback).
    //    Probe non-destructively FIRST so when /init has already released gpio16 HIGH at T=0,
    //    we never pulse GPIO1_IO16 LOW mid-session while greenlight-carplay-rx is authenticating!
    match mfi::linux::MfiI2c::open(mfi::MFI_I2C_DEV, mfi::MFI_I2C_ADDR) {
        Ok(mut chip) => {
            let probe_res = match chip.probe_info() {
                Ok(info) => Ok(info),
                Err(_) => {
                    mfi::linux::MfiI2c::reset_gpio_pulse(mfi::MFI_RESET_GPIO);
                    chip.probe_info()
                }
            };
            match probe_res {
                Ok(info) => {
                    println!(
                        "MFI_OK: dev_ver=0x{:02x} proto={}.{} cert_len={}",
                        info.device_version, info.proto_major, info.proto_minor, info.cert_len
                    );
                    if let Some(s) = status
                        && let Ok(mut g) = s.lock()
                    {
                        g.mfi_ok = true;
                        g.mfi_cert_bytes = info.cert_len;
                    }
                    if let Ok(cert) = chip.read_certificate(info.cert_len) {
                        println!("MFI_CERT_OK: bytes={}", cert.len());
                    }
                    if let Ok(sig) = chip.sign_challenge(b"GREENLIGHT_CARPLAY20") {
                        println!("MFI_SIGN_OK: bytes={}", sig.len());
                        if let Some(s) = status
                            && let Ok(mut g) = s.lock()
                        {
                            g.mfi_signed_ok = true;
                        }
                    }
                }
                Err(e) => println!("MFI_PROBE_ERR: {e}"),
            }
        }
        Err(e) => println!("MFI_OPEN_ERR: {e}"),
    }
}

/// Standalone synchronous hardware diagnostic probe (`greenlightd --probe-hw`).
pub fn run_hw_probe(
    status: Option<&Arc<Mutex<HardwareStatus>>>,
    desired_brightness: Option<&Arc<AtomicU16>>,
) {
    run_deferred_i2c_probes(status, true);

    let probe_brightness = desired_brightness
        .map(|b| b.load(Ordering::Acquire))
        .unwrap_or(5000);
    let lvds_ok = match lvds_uart::linux::LvdsUart::open(lvds_uart::LVDS_UART_DEV) {
        Ok(mut lvds) => {
            let cold_wake_ok = lvds.cold_wake().is_ok();
            let _ = lvds.set_brightness(probe_brightness);
            println!(
                "LVDS_UART1_OK: {} brightness={} cold_wake={}",
                lvds_uart::LVDS_UART_DEV,
                probe_brightness,
                cold_wake_ok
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

    if let Some(s) = status
        && let Ok(mut g) = s.lock()
    {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cold_boot_reveal_steps_smooth_and_instant_modes() {
        assert_eq!(cold_boot_reveal_steps(0, true), vec![0]);
        assert_eq!(cold_boot_reveal_steps(5000, false), vec![5000]);
        assert_eq!(cold_boot_reveal_steps(DEFAULT_MIN_HW_DUTY, true), vec![DEFAULT_MIN_HW_DUTY]);
        let steps = cold_boot_reveal_steps(5000, true);
        assert_eq!(steps.len(), 3);
        assert_eq!(steps[0], DEFAULT_MIN_HW_DUTY);
        assert!(steps[1] > steps[0] && steps[1] < 5000);
        assert_eq!(steps[2], 5000);
    }

    #[test]
    fn if_inet6_link_local_parser_detects_wlan0_fe80_only() {
        let sample = "\
00000000000000000000000000000001 01 80 10 80       lo\n\
fe80000000000000021122fffe334455 03 40 20 80    wlan0\n";
        assert!(parse_if_inet6_has_fe80(sample, "wlan0"));
        assert!(!parse_if_inet6_has_fe80(sample, "eth0"));
        assert!(!parse_if_inet6_has_fe80(sample, "lo"));
    }
}
