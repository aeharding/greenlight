// SPDX-License-Identifier: GPL-3.0-or-later
//! Local UDP bench/HIL control socket (`127.0.0.1:49875`).
//!
//! Hardware 100 Hz LVDS touch, Commander/Volume rotary, and 18 Mazda buttons arrive over
//! `/run/mzd/input.sock` (`mzd_adapter.rs`). This module preserves `glctl` / `bench-hil-smoke.py`
//! UDP bench control compatibility with zero Layer-1 hardware access.

use greenlight_carplay::{CommanderHomeMapping, FavoritesMapping, NightModeOverride};
use greenlight_compositor::AutoScreenOffTimeout;
use greenlight_compositor::ui::{ActiveView, HomeTile, SettingsTab};
use greenlight_recorder::{FlightEmitter, FlightEvent};
use mzd_protocol::CarKey;
use std::collections::VecDeque;
use std::io::ErrorKind;
use std::net::UdpSocket;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub const GREENLIGHT_CTL_ADDR: &str = "127.0.0.1:49875";
const CTL_AUTO_RELEASE_DELAY: Duration = Duration::from_millis(50);

#[derive(Debug, Clone)]
pub enum UiEvent {
    Knob(i8),
    Volume(i8),
    Key {
        key: CarKey,
        pressed: bool,
    },
    Touch {
        slot: u8,
        down: bool,
        x: u16,
        y: u16,
    },
    SetView(ActiveView),
    SetBrightnessPct(u8),
    SetReverseOverride(bool),
    SetRadioMode(bool),
    SetNightOverride(NightModeOverride),
    SetAutoScreenOff(AutoScreenOffTimeout),
    SetWakeForNav(bool),
    SetCommanderMapping {
        home: CommanderHomeMapping,
        favorites: FavoritesMapping,
    },
    SetTimezone(String),
    SaveFmPreset {
        slot: u8,
        freq_khz: u32,
        label: Option<String>,
    },
    RemoveFmPreset {
        slot: u8,
    },
    SetBtPairing(bool),
    ClearPairings,
    MapZoom(f32),
    MapOrientationNorthUp(bool),
    MapRecenter,
    MapGps {
        lat_deg: f64,
        lon_deg: f64,
        heading_deg: f32,
        speed_mps: f32,
    },
    MapGpsClear,
    MapLoadPack(String),
    MapDemo(String),
}

/// Spawn the local UDP control thread (`127.0.0.1:49875`, `glctl` / `bench-hil-smoke.py`).
pub fn spawn_control_udp_thread(ui_events: Arc<Mutex<VecDeque<UiEvent>>>) {
    if let Err(e) = thread::Builder::new()
        .name("gl-udp-ctl".into())
        .spawn(move || {
            let bind_addr = std::env::var("GREENLIGHT_CTL_ADDR")
                .unwrap_or_else(|_| GREENLIGHT_CTL_ADDR.to_string());
            let Ok(sock) = UdpSocket::bind(&bind_addr) else {
                gl_warn!("GREENLIGHT_CTL_UDP_BIND_ERR: {bind_addr}");
                return;
            };
            if let Err(e) = sock.set_read_timeout(Some(Duration::from_millis(20))) {
                gl_warn!("GREENLIGHT_CTL_UDP_TIMEOUT_ERR: {e}");
            }
            let rec = FlightEmitter::new("daemon");
            let mut buf = [0u8; 512];
            let mut pending_releases: Vec<(Instant, CarKey)> = Vec::new();
            gl_log!("GREENLIGHT_CTL_UDP_READY: {bind_addr}");

            loop {
                let now = Instant::now();
                let mut i = 0;
                while i < pending_releases.len() {
                    if now >= pending_releases[i].0 {
                        let (_, key) = pending_releases.swap_remove(i);
                        push_event(
                            &ui_events,
                            UiEvent::Key {
                                key,
                                pressed: false,
                            },
                        );
                    } else {
                        i += 1;
                    }
                }

                match sock.recv_from(&mut buf) {
                    Ok((n, _)) => {
                        let Ok(text) = std::str::from_utf8(&buf[..n]) else {
                            continue;
                        };
                        for line in text.lines() {
                            let line = line.trim();
                            if line.is_empty() {
                                continue;
                            }
                            parse_udp_line(line, &ui_events, &mut pending_releases, &rec);
                        }
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                        ) => {}
                    Err(_) => thread::sleep(Duration::from_millis(50)),
                }
            }
        })
    {
        gl_warn!("GREENLIGHT_CTL_UDP_THREAD_SPAWN_ERR: {e}");
    }
}

fn push_event(q: &Arc<Mutex<VecDeque<UiEvent>>>, ev: UiEvent) {
    if let Ok(mut guard) = q.lock() {
        if guard.len() >= 128 {
            let _ = guard.pop_front();
        }
        guard.push_back(ev);
    }
}

fn parse_udp_line(
    line: &str,
    q: &Arc<Mutex<VecDeque<UiEvent>>>,
    pending_releases: &mut Vec<(Instant, CarKey)>,
    rec: &FlightEmitter,
) {
    let parts: Vec<&str> = line.split_whitespace().collect();
    if parts.is_empty() {
        return;
    }
    match parts[0] {
        "home" => push_event(q, UiEvent::SetView(ActiveView::Home(HomeTile::CarPlay))),
        "view" if parts.len() >= 2 => {
            let view = match parts[1] {
                "carplay" => ActiveView::CarPlay,
                "camera" | "reverse" => ActiveView::BackupCamera,
                "radio" | "fm" | "entertainment" => ActiveView::Entertainment,
                "maps" | "nav" | "navigation" => ActiveView::Navigation,
                "settings" => ActiveView::Settings(SettingsTab::MazdaVehicle),
                "display" => ActiveView::Settings(SettingsTab::Display),
                "system" => ActiveView::Settings(SettingsTab::System),
                _ => ActiveView::Home(HomeTile::CarPlay),
            };
            push_event(q, UiEvent::SetView(view));
        }
        "knob" if parts.len() >= 2 => {
            if let Ok(d) = parts[1].parse::<i8>() {
                push_event(q, UiEvent::Knob(d));
            }
        }
        "vol" | "volume" if parts.len() >= 2 => {
            if let Ok(d) = parts[1].parse::<i8>() {
                push_event(q, UiEvent::Volume(d));
            }
        }
        "select" | "push" => {
            push_event(
                q,
                UiEvent::Key {
                    key: CarKey::CommanderPush,
                    pressed: true,
                },
            );
            pending_releases.push((
                Instant::now() + CTL_AUTO_RELEASE_DELAY,
                CarKey::CommanderPush,
            ));
        }
        "back" => {
            push_event(
                q,
                UiEvent::Key {
                    key: CarKey::Back,
                    pressed: true,
                },
            );
            pending_releases.push((Instant::now() + CTL_AUTO_RELEASE_DELAY, CarKey::Back));
        }
        "touch" if parts.len() >= 4 => {
            if let (Ok(down), Ok(x), Ok(y)) = (
                parts[1].parse::<u8>(),
                parts[2].parse::<u16>(),
                parts[3].parse::<u16>(),
            ) {
                push_event(
                    q,
                    UiEvent::Touch {
                        slot: 0,
                        down: down != 0,
                        x: x.min(800),
                        y: y.min(480),
                    },
                );
            }
        }
        "reverse" if parts.len() >= 2 => {
            let on = matches!(parts[1], "1" | "on" | "true");
            push_event(q, UiEvent::SetReverseOverride(on));
        }
        "brightness" if parts.len() >= 2 => {
            if let Ok(v) = parts[1].parse::<u16>() {
                // Accept either 0..=100% or legacy 0..=5000 PWM scale seamlessly.
                let pct = if v <= 100 {
                    v as u8
                } else {
                    ((u32::from(v.min(9800)) * 100) / 5000).min(100) as u8
                };
                push_event(q, UiEvent::SetBrightnessPct(pct));
            }
        }
        "radio" if parts.len() >= 2 => {
            let on = matches!(parts[1], "1" | "on" | "true");
            push_event(q, UiEvent::SetRadioMode(on));
        }
        "night" if parts.len() >= 2 => {
            let ov = match parts[1] {
                "on" | "night" | "1" => NightModeOverride::ForceNight,
                "off" | "day" | "0" => NightModeOverride::ForceDay,
                _ => NightModeOverride::AutoCarSync,
            };
            push_event(q, UiEvent::SetNightOverride(ov));
        }
        "screenoff" if parts.len() >= 2 => {
            let t = match parts[1] {
                "15" => AutoScreenOffTimeout::Sec15,
                "30" => AutoScreenOffTimeout::Sec30,
                "60" => AutoScreenOffTimeout::Sec60,
                "120" => AutoScreenOffTimeout::Sec120,
                _ => AutoScreenOffTimeout::Off,
            };
            push_event(q, UiEvent::SetAutoScreenOff(t));
        }
        "wake-nav" if parts.len() >= 2 => {
            push_event(
                q,
                UiEvent::SetWakeForNav(matches!(parts[1], "1" | "on" | "true")),
            );
        }
        "home-mode" if parts.len() >= 2 => {
            let (home, favorites) = match parts[1] {
                "fav" | "favorites" => (
                    CommanderHomeMapping::StockMazda,
                    FavoritesMapping::ToggleCarPlayGreenlight,
                ),
                "short" => (
                    CommanderHomeMapping::ShortExitsToGreenlight,
                    FavoritesMapping::NativeFavorites,
                ),
                _ => (
                    CommanderHomeMapping::StockMazda,
                    FavoritesMapping::ToggleCarPlayGreenlight,
                ),
            };
            push_event(q, UiEvent::SetCommanderMapping { home, favorites });
        }
        "timezone" if parts.len() >= 2 => {
            push_event(q, UiEvent::SetTimezone(parts[1].to_string()));
        }
        "preset" if parts.len() >= 3 => {
            if let (Ok(slot), Ok(freq_khz)) = (parts[1].parse::<u8>(), parts[2].parse::<u32>()) {
                let label = (parts.len() > 3).then(|| parts[3..].join(" "));
                push_event(
                    q,
                    UiEvent::SaveFmPreset {
                        slot,
                        freq_khz,
                        label,
                    },
                );
            }
        }
        "preset-clear" if parts.len() >= 2 => {
            if let Ok(slot) = parts[1].parse::<u8>() {
                push_event(q, UiEvent::RemoveFmPreset { slot });
            }
        }
        "pair" => push_event(q, UiEvent::SetBtPairing(true)),
        "pair-cancel" => push_event(q, UiEvent::SetBtPairing(false)),
        "clear-pairings" => push_event(q, UiEvent::ClearPairings),
        "map-zoom" if parts.len() >= 2 => {
            if let Ok(z) = parts[1].parse::<f32>() {
                push_event(q, UiEvent::MapZoom(z));
            }
        }
        "map-orient" if parts.len() >= 2 => {
            push_event(q, UiEvent::MapOrientationNorthUp(parts[1] == "north"));
        }
        "map-recenter" => push_event(q, UiEvent::MapRecenter),
        "map-gps" if parts.len() >= 3 => {
            if parts[1] == "clear" {
                push_event(q, UiEvent::MapGpsClear);
            } else if let (Ok(lat_deg), Ok(lon_deg)) =
                (parts[1].parse::<f64>(), parts[2].parse::<f64>())
            {
                let heading_deg = parts.get(3).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                let speed_mps = parts.get(4).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                push_event(
                    q,
                    UiEvent::MapGps {
                        lat_deg,
                        lon_deg,
                        heading_deg,
                        speed_mps,
                    },
                );
            }
        }
        "map-pack" if parts.len() >= 2 => {
            push_event(q, UiEvent::MapLoadPack(parts[1..].join(" ")));
        }
        "map-demo" if parts.len() >= 2 => {
            push_event(q, UiEvent::MapDemo(parts[1].to_string()));
        }
        "mark" => {
            let reason = if parts.len() > 1 {
                parts[1..].join(" ")
            } else {
                "manual".into()
            };
            rec.emit(FlightEvent::Mark {
                reason,
                manual: true,
            });
        }
        _ => {}
    }
}
