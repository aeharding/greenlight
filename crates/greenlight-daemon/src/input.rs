//! Input subsystem: Zero-flood LVDS UART1 Multi-Touch with Smart CarPlay HID Coalescing,
//! and local UDP control socket (`127.0.0.1:49875`).

use greenlight_carplay::{CommanderHomeMapping, FavoritesMapping, NightModeOverride};
use greenlight_compositor::ui::{ActiveView, HomeTile, SettingsTab, SCREEN_H, SCREEN_W};
use greenlight_hal::{AutoScreenOffTimeout, CarKey, InputEvent, TouchPhase};
use greenlight_hal_mazda_gen1::lvds_uart;
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::VecDeque;
use std::io::ErrorKind;
use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub const CARPLAY_HID_ADDR: &str = "127.0.0.1:49876";
pub const GREENLIGHT_CTL_ADDR: &str = "127.0.0.1:49875";
/// Non-blocking auto-release hold duration for CLI `select` / `back` commands.
/// Set above `supervisor.rs`'s 40 ms press debounce window so back-to-back commands
/// never sit on the debounce edge.
const CTL_AUTO_RELEASE_DELAY: Duration = Duration::from_millis(50);

#[derive(Debug, Clone)]
pub enum UiEvent {
    Knob(i8),
    Volume(i8),
    Key { key: CarKey, pressed: bool },
    Touch { down: bool, x: u16, y: u16 },
    SetView(ActiveView),
    SetBrightness(u16),
    SetReverseOverride(bool),
    SetRadioMode(bool),
    /// Issue #1: VIP 0x00e0 CAN illumination edge (night_mode, dimmer_level)
    CanIllumination { night_mode: bool, dimmer_level: u8 },
    /// Issue #1: CLI/UDP manual Day/Night override (`night on|off|auto`)
    SetNightOverride(NightModeOverride),
    /// Issue #1: CLI/UDP auto screen-off timeout (`screenoff off|15|30|60|120`)
    SetAutoScreenOff(AutoScreenOffTimeout),
    /// Issue #1: CLI/UDP wake-for-nav preference (`wake-nav on|off`)
    SetWakeForNav(bool),
    /// Issue #2: CLI/UDP Commander mapping (`home-mode stock|fav|short`)
    SetCommanderMapping {
        home: CommanderHomeMapping,
        favorites: FavoritesMapping,
    },
    /// Issue #27: CLI/UDP timezone preference (`timezone <POSIX_OR_IANA_TZ>`)
    SetTimezone(String),
    /// Issue #27: CLI/UDP FM tuner preset save (`preset <slot> <freq_khz> [label]`)
    SaveFmPreset {
        slot: u8,
        freq_khz: u32,
        label: Option<String>,
    },
    /// Issue #27: CLI/UDP FM tuner preset clear (`preset-clear <slot>`)
    RemoveFmPreset { slot: u8 },
    /// Issue #27: CLI/UDP explicit runtime vault sync (`persist-sync`)
    SyncPersistVaults,
    /// Issue #27: CLI/UDP CarPlay controller pairing (`pair-carplay <id> <ltpk_hex> [name]`)
    PairCarPlay {
        controller_id: String,
        ltpk_hex: String,
        device_name: Option<String>,
    },
    /// Issue #27: CLI/UDP CarPlay controller unpair (`unpair-carplay <id|all>`)
    UnpairCarPlay { controller_id: Option<String> },
    /// Issue #27: CLI/UDP Bluetooth bond count update (`bt-bonds <N>` / `unpair-bt all` -> 0 -> clear_vault)
    BluetoothBondCount(usize),
    /// Issue #28: CLI/UDP Bluetooth pairing control (`pair` / `pair-cancel`)
    SetBtPairing(bool),
    /// Issue #28: CLI/UDP bench simulation of incoming 6-digit SSP confirmation (`ssp 482910 [name]`)
    SimulateSspConfirm { passkey: u32, device_name: String },
    /// Issue #28: CLI/UDP CarPlay fault test/clear (`carplay-fault clear|<reason>`)
    SetCarPlayFault(Option<String>),
    /// Issue #29: CLI/UDP clear all paired iPhones (`clear-pairings`)
    ClearPairings,
    /// Issue #3 / #31: Opt-in bench/HIL pre-wake control (`--enable-prewake --prewake-bench-ctl` only)
    PreWakeBench(crate::prewake::PreWakeBenchCommand),
    /// Issue #24: Offline Vector Maps CLI/UDP controls (`map-zoom`, `map-orient`, `map-recenter`,
    /// `map-gps`, `map-pack`, `map-demo madison|route|clear`)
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

pub fn send_carplay_hid(sock: Option<&UdpSocket>, msg: &str) {
    if let Some(s) = sock {
        let _ = s.send_to(msg.as_bytes(), CARPLAY_HID_ADDR);
    }
}

/// Spawn the zero-flood LVDS UART1 multi-touch + hardware brightness thread.
///
/// Smart CarPlay HID coalescing:
/// - Touch `Down` and `Up` edges are forwarded to `127.0.0.1:49876` IMMEDIATELY (<50 us!).
/// - Drag `Move` updates are deduplicated (skipping identical `(x, y)` coordinates) and paced to
///   <= 60 Hz (~16 ms) so CarPlay's TCP RTSP `/command` channel is NEVER flooded during fast swipes!
pub fn spawn_lvds_touch_thread(
    ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    desired_brightness: Arc<AtomicU16>,
    in_live_carplay: Arc<AtomicBool>,
    display_sleeping: Arc<AtomicBool>,
) {
    thread::spawn(move || {
        // Wait briefly for initial hw probe to release UART1
        thread::sleep(Duration::from_millis(600));
        let direct_hid_sock = UdpSocket::bind("127.0.0.1:0").ok();
        let Ok(mut lvds) = lvds_uart::linux::LvdsUart::open(lvds_uart::LVDS_UART_DEV) else {
            return;
        };
        lvds.enable_realtime_priority();
        let rec = FlightEmitter::new("daemon");

        // Track `Option<u16>` so an initial `desired_brightness == 0` (Issue #3 stealth pre-wake)
        // is flushed immediately to LVDS UART1 rather than skipped as unchanged!
        let mut last_br: Option<u16> = None;
        let mut was_down = false;
        let mut wake_swallowing = false;
        let mut last_x: u16 = 400;
        let mut last_y: u16 = 240;
        let mut last_sent_x: u16 = u16::MAX;
        let mut last_sent_y: u16 = u16::MAX;
        let mut last_move_sent = Instant::now() - Duration::from_secs(1);

        loop {
            // Wait for the next phase-locked quiet slot (+4.5 ms / +13.0 ms in every 20.025 ms
            // display cycle = 100 Hz polling with 0 overlap against the 49.94 Hz display sync pulse).
            lvds.wait_next_poll_slot(was_down);
            let cur_br = desired_brightness.load(Ordering::Acquire);
            if last_br != Some(cur_br) {
                let _ = lvds.set_brightness(cur_br);
                last_br = Some(cur_br);
            }
            let sleeping_now = display_sleeping.load(Ordering::Acquire);
            let carplay_now = in_live_carplay.load(Ordering::Acquire) && !sleeping_now && !wake_swallowing;
            let poll_t0 = Instant::now();
            let poll_res = lvds.poll_touch_frame();
            let poll_us = poll_t0.elapsed().as_micros() as u32;
            if poll_res.is_none() {
                if was_down || poll_us >= 3_000 {
                    rec.emit(FlightEvent::TouchPollAnomaly {
                        reason: if was_down { "missed_in_swipe" } else { "missed_idle" }.into(),
                        poll_us,
                    });
                }
            } else if poll_us >= 3_500 {
                rec.emit(FlightEvent::TouchPollAnomaly {
                    reason: "slow_poll".into(),
                    poll_us,
                });
            }
            if let Some(events) = poll_res {
                if events.is_empty() {
                    if was_down {
                        println!("LVDS_TOUCH: up ({last_x}, {last_y})");
                        rec.emit(FlightEvent::TouchRaw {
                            slot: 0,
                            phase: 2,
                            x: last_x,
                            y: last_y,
                            poll_us,
                        });
                        if carplay_now {
                            // Always flush the final unsent Move coordinate as Touch=1 right before
                            // Touch=0 so iOS UIPanGestureRecognizer gets the true release velocity
                            // during fast flicks (e.g. Dashboard/Widgets -> Apps)!
                            if last_x != last_sent_x || last_y != last_sent_y {
                                send_carplay_hid(
                                    direct_hid_sock.as_ref(),
                                    &format!("T 1 {last_x} {last_y}"),
                                );
                                rec.emit(FlightEvent::TouchHid {
                                    action: "flushed_pre_up".into(),
                                    down: true,
                                    x: last_x,
                                    y: last_y,
                                });
                            }
                            send_carplay_hid(
                                direct_hid_sock.as_ref(),
                                &format!("T 0 {last_x} {last_y}"),
                            );
                            rec.emit(FlightEvent::TouchHid {
                                action: "sent".into(),
                                down: false,
                                x: last_x,
                                y: last_y,
                            });
                        } else if let Ok(mut g) = ui_events.lock()
                            && g.len() < 128
                        {
                            g.push_back(UiEvent::Touch {
                                down: false,
                                x: last_x,
                                y: last_y,
                            });
                        }
                        was_down = false;
                        wake_swallowing = false;
                        last_sent_x = u16::MAX;
                        last_sent_y = u16::MAX;
                    }
                } else {
                    for ev in events {
                        if let InputEvent::Touch { slot, x, y, phase } = ev {
                            if slot != 0 {
                                continue;
                            }
                            let down = matches!(phase, TouchPhase::Down | TouchPhase::Move);
                            if down && !was_down && sleeping_now {
                                // Issue #1: First touch on sleeping screen wakes display via UI loop
                                // without leaking a blind tap into CarPlay HID!
                                wake_swallowing = true;
                            }
                            let carplay_route = carplay_now && !wake_swallowing;
                            if down || was_down {
                                let cx = x.min(SCREEN_W as u16);
                                let cy = y.min(SCREEN_H as u16);
                                let edge = down != was_down;
                                let phase_code = if down && !was_down {
                                    0
                                } else {
                                    match phase {
                                        TouchPhase::Down => 0,
                                        TouchPhase::Move => 1,
                                        TouchPhase::Up => 2,
                                        TouchPhase::Cancel => 3,
                                    }
                                };
                                rec.emit(FlightEvent::TouchRaw {
                                    slot,
                                    phase: phase_code,
                                    x: cx,
                                    y: cy,
                                    poll_us,
                                });
                                if edge {
                                    println!(
                                        "LVDS_TOUCH: {} ({cx}, {cy})",
                                        if down { "down" } else { "up" }
                                    );
                                }
                                last_x = cx;
                                last_y = cy;
                                if carplay_route {
                                    // Flush any unsent pre-lift position right before a TouchPhase::Up edge
                                    if !down && was_down && (cx != last_sent_x || cy != last_sent_y) {
                                        send_carplay_hid(
                                            direct_hid_sock.as_ref(),
                                            &format!("T 1 {cx} {cy}"),
                                        );
                                        rec.emit(FlightEvent::TouchHid {
                                            action: "flushed_pre_up".into(),
                                            down: true,
                                            x: cx,
                                            y: cy,
                                        });
                                    }
                                    // 100 Hz active poll + 14.5 ms gate = crisp locked 60 Hz 1:1 with CarPlay VSYNC
                                    // without creating extra unaggregated 2.4 GHz wl12xx TX contention.
                                    let moved = cx != last_sent_x || cy != last_sent_y;
                                    let move_ready =
                                        moved && last_move_sent.elapsed() >= Duration::from_micros(14_500);
                                    if edge || move_ready {
                                        send_carplay_hid(
                                            direct_hid_sock.as_ref(),
                                            &format!("T {} {cx} {cy}", i32::from(down)),
                                        );
                                        rec.emit(FlightEvent::TouchHid {
                                            action: "sent".into(),
                                            down,
                                            x: cx,
                                            y: cy,
                                        });
                                        last_sent_x = cx;
                                        last_sent_y = cy;
                                        last_move_sent = Instant::now();
                                    } else if moved {
                                        rec.emit(FlightEvent::TouchHid {
                                            action: "held".into(),
                                            down,
                                            x: cx,
                                            y: cy,
                                        });
                                    }
                                } else if (edge || cx != last_sent_x || cy != last_sent_y)
                                    && let Ok(mut g) = ui_events.lock()
                                    && g.len() < 128
                                {
                                    g.push_back(UiEvent::Touch { down, x: cx, y: cy });
                                    last_sent_x = cx;
                                    last_sent_y = cy;
                                }
                                was_down = down;
                                if !down {
                                    wake_swallowing = false;
                                }
                            }
                        }
                    }
                }
            }
        }
    });
}

enum ControlAction {
    Mark(String),
    Event {
        ev: UiEvent,
        auto_release: Option<(CarKey, Duration)>,
    },
    Ignore,
}

fn parse_control_command(line: &str) -> ControlAction {
    let p: Vec<&str> = line.split_whitespace().collect();
    if p.is_empty() {
        return ControlAction::Ignore;
    }
    if p[0] == "mark" {
        let reason = if p.len() >= 2 {
            p[1..].join("_")
        } else {
            "manual_mark".into()
        };
        return ControlAction::Mark(reason);
    }
    let ev = match p[0] {
        "knob" if p.len() >= 2 => p[1].parse::<i8>().ok().map(UiEvent::Knob),
        "vol" | "volume" if p.len() >= 2 => p[1].parse::<i8>().ok().map(UiEvent::Volume),
        "select" => Some(UiEvent::Key {
            key: CarKey::CommanderPush,
            pressed: true,
        }),
        "back" => Some(UiEvent::Key {
            key: CarKey::Back,
            pressed: true,
        }),
        // `glctl home` deterministically exits to Greenlight Home (used by bench-e2e.sh);
        // `home-short` / `home-long` / `favorites` test Issue #2 dual-action Commander ergonomics.
        "home" => Some(UiEvent::SetView(ActiveView::Home(HomeTile::CarPlay))),
        "home-short" | "home-long" => Some(UiEvent::Key {
            key: CarKey::Home,
            pressed: true,
        }),
        "favorites" | "fav" => Some(UiEvent::Key {
            key: CarKey::Favorites,
            pressed: true,
        }),
        "mute" => Some(UiEvent::Key {
            key: CarKey::SwcMute,
            pressed: true,
        }),
        "music" => Some(UiEvent::Key {
            key: CarKey::Music,
            pressed: true,
        }),
        "nav" => Some(UiEvent::Key {
            key: CarKey::Nav,
            pressed: true,
        }),
        "night" if p.len() >= 2 => match p[1] {
            "on" | "1" | "night" => Some(UiEvent::SetNightOverride(NightModeOverride::ForceNight)),
            "off" | "0" | "day" => Some(UiEvent::SetNightOverride(NightModeOverride::ForceDay)),
            "auto" => Some(UiEvent::SetNightOverride(NightModeOverride::AutoCarSync)),
            _ => None,
        },
        "screenoff" if p.len() >= 2 => match p[1] {
            "off" | "0" => Some(UiEvent::SetAutoScreenOff(AutoScreenOffTimeout::Off)),
            "15" | "15s" => Some(UiEvent::SetAutoScreenOff(AutoScreenOffTimeout::Sec15)),
            "30" | "30s" => Some(UiEvent::SetAutoScreenOff(AutoScreenOffTimeout::Sec30)),
            "60" | "60s" => Some(UiEvent::SetAutoScreenOff(AutoScreenOffTimeout::Sec60)),
            "120" | "2m" => Some(UiEvent::SetAutoScreenOff(AutoScreenOffTimeout::Sec120)),
            _ => None,
        },
        "wake-nav" if p.len() >= 2 => Some(UiEvent::SetWakeForNav(p[1] == "on" || p[1] == "1")),
        "home-mode" if p.len() >= 2 => match p[1] {
            "stock" => Some(UiEvent::SetCommanderMapping {
                home: CommanderHomeMapping::StockMazda,
                favorites: FavoritesMapping::NativeFavorites,
            }),
            "fav" | "favorites" => Some(UiEvent::SetCommanderMapping {
                home: CommanderHomeMapping::StockMazda,
                favorites: FavoritesMapping::ToggleCarPlayGreenlight,
            }),
            "short" | "legacy" => Some(UiEvent::SetCommanderMapping {
                home: CommanderHomeMapping::ShortExitsToGreenlight,
                favorites: FavoritesMapping::NativeFavorites,
            }),
            _ => None,
        },
        "timezone" | "tz" if p.len() >= 2 => Some(UiEvent::SetTimezone(p[1].to_string())),
        "preset" if p.len() >= 3 => {
            if let (Ok(slot), Ok(freq_khz)) = (p[1].parse::<u8>(), p[2].parse::<u32>()) {
                let label = if p.len() >= 4 {
                    Some(p[3..].join(" "))
                } else {
                    None
                };
                Some(UiEvent::SaveFmPreset {
                    slot,
                    freq_khz,
                    label,
                })
            } else {
                None
            }
        }
        "preset-clear" if p.len() >= 2 => p[1]
            .parse::<u8>()
            .ok()
            .map(|slot| UiEvent::RemoveFmPreset { slot }),
        "persist-sync" => Some(UiEvent::SyncPersistVaults),
        "pair-carplay" if p.len() >= 3 => Some(UiEvent::PairCarPlay {
            controller_id: p[1].to_string(),
            ltpk_hex: p[2].to_string(),
            device_name: if p.len() >= 4 {
                Some(p[3..].join(" "))
            } else {
                None
            },
        }),
        "unpair-carplay" if p.len() >= 2 => {
            if p[1].eq_ignore_ascii_case("all") {
                Some(UiEvent::UnpairCarPlay {
                    controller_id: None,
                })
            } else {
                Some(UiEvent::UnpairCarPlay {
                    controller_id: Some(p[1].to_string()),
                })
            }
        }
        "unpair-bt" if p.len() >= 2 && p[1].eq_ignore_ascii_case("all") => {
            Some(UiEvent::BluetoothBondCount(0))
        }
        "bt-bonds" if p.len() >= 2 => p[1].parse::<usize>().ok().map(UiEvent::BluetoothBondCount),
        "touch" if p.len() >= 4 => {
            let down = p[1] == "down" || p[1] == "1";
            let x = p[2].parse::<u16>().unwrap_or(400);
            let y = p[3].parse::<u16>().unwrap_or(240);
            Some(UiEvent::Touch { down, x, y })
        }
        "brightness" if p.len() >= 2 => p[1].parse::<u16>().ok().map(UiEvent::SetBrightness),
        "reverse" if p.len() >= 2 => {
            Some(UiEvent::SetReverseOverride(p[1] == "on" || p[1] == "1"))
        }
        "radio" => Some(UiEvent::SetRadioMode(
            p.get(1).copied() != Some("off") && p.get(1).copied() != Some("0"),
        )),
        "view" if p.len() >= 2 => match p[1] {
            "home" => Some(UiEvent::SetView(ActiveView::Home(HomeTile::CarPlay))),
            "carplay" => Some(UiEvent::SetView(ActiveView::CarPlay)),
            "camera" => Some(UiEvent::SetView(ActiveView::BackupCamera)),
            "entertainment" => Some(UiEvent::SetView(ActiveView::Entertainment)),
            "navigation" | "maps" => Some(UiEvent::SetView(ActiveView::Navigation)),
            "settings" => Some(UiEvent::SetView(ActiveView::Settings(SettingsTab::Display))),
            _ => None,
        },
        "pair" => Some(UiEvent::SetBtPairing(true)),
        "pair-cancel" => Some(UiEvent::SetBtPairing(false)),
        "ssp" if p.len() >= 2 => p[1].parse::<u32>().ok().map(|passkey| {
            let device_name = if p.len() >= 3 {
                p[2..].join(" ")
            } else {
                "iPhone".to_string()
            };
            UiEvent::SimulateSspConfirm {
                passkey,
                device_name,
            }
        }),
        "carplay-fault" => {
            if p.len() >= 2 && (p[1] == "clear" || p[1] == "off") {
                Some(UiEvent::SetCarPlayFault(None))
            } else {
                let reason = if p.len() >= 2 {
                    p[1..].join(" ")
                } else {
                    "Wi-Fi / MFi Fault".to_string()
                };
                Some(UiEvent::SetCarPlayFault(Some(reason)))
            }
        }
        "clear-pairings" => Some(UiEvent::ClearPairings),
        "map-zoom" if p.len() >= 2 => p[1].parse::<f32>().ok().map(UiEvent::MapZoom),
        "map-orient" if p.len() >= 2 => match p[1] {
            "north" | "north-up" | "n" => Some(UiEvent::MapOrientationNorthUp(true)),
            "heading" | "heading-up" | "h" => Some(UiEvent::MapOrientationNorthUp(false)),
            _ => None,
        },
        "map-recenter" => Some(UiEvent::MapRecenter),
        "map-gps" if p.len() >= 2 => {
            if p[1] == "clear" || p[1] == "off" {
                Some(UiEvent::MapGpsClear)
            } else if p.len() >= 3 {
                if let (Ok(lat_deg), Ok(lon_deg)) = (p[1].parse::<f64>(), p[2].parse::<f64>()) {
                    let heading_deg = p
                        .get(3)
                        .and_then(|s| s.parse::<f32>().ok())
                        .unwrap_or(0.0);
                    let speed_mps = p
                        .get(4)
                        .and_then(|s| s.parse::<f32>().ok())
                        .unwrap_or(0.0);
                    Some(UiEvent::MapGps {
                        lat_deg,
                        lon_deg,
                        heading_deg,
                        speed_mps,
                    })
                } else {
                    None
                }
            } else {
                None
            }
        }
        "map-pack" if p.len() >= 2 => Some(UiEvent::MapLoadPack(p[1..].join(" "))),
        "map-demo" if p.len() >= 2 => Some(UiEvent::MapDemo(p[1].to_string())),
        _ => crate::prewake::parse_bench_control_line(line).map(UiEvent::PreWakeBench),
    };
    let auto_release = match p[0] {
        "select" => Some((CarKey::CommanderPush, CTL_AUTO_RELEASE_DELAY)),
        "back" => Some((CarKey::Back, CTL_AUTO_RELEASE_DELAY)),
        "home-short" => Some((CarKey::Home, CTL_AUTO_RELEASE_DELAY)),
        // Schedule 650 ms release for `home-long` so ButtonRouter crosses the 600 ms long-press
        // threshold cleanly and never leaves `Home` logically stuck held (P2-4).
        "home-long" => Some((CarKey::Home, Duration::from_millis(650))),
        "favorites" | "fav" => Some((CarKey::Favorites, CTL_AUTO_RELEASE_DELAY)),
        "mute" => Some((CarKey::SwcMute, CTL_AUTO_RELEASE_DELAY)),
        "music" => Some((CarKey::Music, CTL_AUTO_RELEASE_DELAY)),
        "nav" => Some((CarKey::Nav, CTL_AUTO_RELEASE_DELAY)),
        _ => None,
    };
    match ev {
        Some(ev) => ControlAction::Event { ev, auto_release },
        None => ControlAction::Ignore,
    }
}

/// Non-blocking deadline scheduler for delayed CLI `select` / `back` key releases.
/// Ensures `spawn_control_udp_thread()` never sleeps synchronously while other
/// urgent UDP commands (`reverse on`, `home`, `touch`, `mark`) may arrive.
#[derive(Debug, Default)]
struct AutoReleaseQueue {
    pending: Vec<(CarKey, Instant)>,
}

impl AutoReleaseQueue {
    #[allow(dead_code)]
    fn schedule(&mut self, key: CarKey, now: Instant) {
        self.schedule_after(key, CTL_AUTO_RELEASE_DELAY, now);
    }

    fn schedule_after(&mut self, key: CarKey, delay: Duration, now: Instant) {
        let deadline = now + delay;
        if let Some(entry) = self.pending.iter_mut().find(|(k, _)| *k == key) {
            entry.1 = deadline;
        } else {
            self.pending.push((key, deadline));
        }
    }

    fn drain_due(&mut self, now: Instant) -> Vec<CarKey> {
        let mut due = Vec::new();
        let mut i = 0;
        while i < self.pending.len() {
            if self.pending[i].1 <= now {
                due.push(self.pending.swap_remove(i));
            } else {
                i += 1;
            }
        }
        due.sort_by_key(|(_, dl)| *dl);
        due.into_iter().map(|(k, _)| k).collect()
    }

    fn next_read_timeout(&self, now: Instant) -> Option<Duration> {
        self.pending
            .iter()
            .map(|(_, dl)| dl.saturating_duration_since(now))
            .min()
            // Linux rejects `SO_RCVTIMEO` == 0 as "infinite timeout", so clamp to >= 1 ms.
            .map(|d| d.max(Duration::from_millis(1)))
    }
}

fn run_control_udp_loop(
    sock: UdpSocket,
    ui_events: Arc<Mutex<VecDeque<UiEvent>>>,
    stop: Option<Arc<AtomicBool>>,
) {
    let rec = FlightEmitter::new("daemon");
    let mut releases = AutoReleaseQueue::default();
    let mut buf = [0u8; 256];

    loop {
        if stop
            .as_ref()
            .is_some_and(|flag| flag.load(Ordering::Relaxed))
        {
            break;
        }

        let now = Instant::now();
        let due = releases.drain_due(now);
        if !due.is_empty()
            && let Ok(mut g) = ui_events.lock()
        {
            for key in due {
                g.push_back(UiEvent::Key {
                    key,
                    pressed: false,
                });
            }
        }

        // Wait infinitely when idle (0 wakeups), or wake right at the earliest release deadline
        // (or bounded 20 ms when a test stop flag is attached).
        let timeout = match (releases.next_read_timeout(now), stop.is_some()) {
            (Some(t), true) => Some(t.min(Duration::from_millis(20))),
            (Some(t), false) => Some(t),
            (None, true) => Some(Duration::from_millis(20)),
            (None, false) => None,
        };
        let _ = sock.set_read_timeout(timeout);

        match sock.recv_from(&mut buf) {
            Ok((n, _)) => {
                let line = String::from_utf8_lossy(&buf[..n]);
                match parse_control_command(&line) {
                    ControlAction::Mark(reason) => {
                        println!("GREENLIGHT_FLIGHT_MARK: {reason}");
                        rec.emit(FlightEvent::Mark {
                            reason,
                            manual: true,
                        });
                    }
                    ControlAction::Event { ev, auto_release } => {
                        let urgent = matches!(
                            ev,
                            UiEvent::SetReverseOverride(_)
                                | UiEvent::SetView(ActiveView::Home(_))
                                | UiEvent::Key {
                                    key: CarKey::Home,
                                    ..
                                }
                                | UiEvent::Key { pressed: false, .. }
                        );
                        if let Ok(mut g) = ui_events.lock()
                            && (g.len() < 128 || urgent)
                        {
                            g.push_back(ev);
                        }
                        if let Some((key, delay)) = auto_release {
                            releases.schedule_after(key, delay, Instant::now());
                        }
                    }
                    ControlAction::Ignore => {}
                }
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) => {}
            Err(_) => break,
        }
    }
}

/// Spawn the local UDP control socket (`127.0.0.1:49875`) for bench/CLI UI control.
pub fn spawn_control_udp_thread(ui_events: Arc<Mutex<VecDeque<UiEvent>>>) {
    thread::spawn(move || {
        let Ok(sock) = UdpSocket::bind(GREENLIGHT_CTL_ADDR) else {
            return;
        };
        println!("GREENLIGHT_CTL_READY: udp://{GREENLIGHT_CTL_ADDR}");
        run_control_udp_loop(sock, ui_events, None);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_release_queue_tracks_deadlines_without_blocking() {
        let mut q = AutoReleaseQueue::default();
        let t0 = Instant::now();

        assert_eq!(q.next_read_timeout(t0), None);
        q.schedule(CarKey::CommanderPush, t0);
        q.schedule(CarKey::Back, t0 + Duration::from_millis(10));

        assert!(q.drain_due(t0 + Duration::from_millis(49)).is_empty());
        assert!(q.next_read_timeout(t0 + Duration::from_millis(49)).is_some());

        // At +50ms only CommanderPush is due; Back remains scheduled until +60ms
        assert_eq!(
            q.drain_due(t0 + Duration::from_millis(50)),
            vec![CarKey::CommanderPush]
        );
        assert!(q.drain_due(t0 + Duration::from_millis(59)).is_empty());
        assert_eq!(
            q.drain_due(t0 + Duration::from_millis(60)),
            vec![CarKey::Back]
        );
        assert_eq!(q.next_read_timeout(t0 + Duration::from_millis(60)), None);
    }

    #[test]
    fn udp_control_loop_never_blocks_urgent_commands_during_select_release() {
        let sock = UdpSocket::bind("127.0.0.1:0").expect("bind loopback");
        let addr = sock.local_addr().unwrap();
        let ui_events: Arc<Mutex<VecDeque<UiEvent>>> = Arc::new(Mutex::new(VecDeque::new()));
        let stop = Arc::new(AtomicBool::new(false));

        let ev_bg = Arc::clone(&ui_events);
        let stop_bg = Arc::clone(&stop);
        let handle = thread::spawn(move || run_control_udp_loop(sock, ev_bg, Some(stop_bg)));

        let client = UdpSocket::bind("127.0.0.1:0").expect("bind client");
        let t0 = Instant::now();
        client.send_to(b"select\n", addr).unwrap();
        client.send_to(b"reverse on\n", addr).unwrap();

        // Wait until both `select` press and `reverse on` arrive — must happen far faster than 40ms!
        let mut saw_reverse_at = None;
        for _ in 0..30 {
            if let Ok(g) = ui_events.lock()
                && g.iter()
                    .any(|e| matches!(e, UiEvent::SetReverseOverride(true)))
            {
                saw_reverse_at = Some(t0.elapsed());
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        let rev_latency = saw_reverse_at.expect("reverse on should arrive promptly");
        assert!(
            rev_latency < Duration::from_millis(30),
            "reverse on was blocked behind select auto-release (took {rev_latency:?})"
        );

        // Delayed auto-release for CommanderPush must still arrive after ~50ms
        let mut saw_release = false;
        for _ in 0..100 {
            if let Ok(g) = ui_events.lock()
                && g.iter().any(|e| {
                    matches!(
                        e,
                        UiEvent::Key {
                            key: CarKey::CommanderPush,
                            pressed: false
                        }
                    )
                })
            {
                saw_release = true;
                break;
            }
            thread::sleep(Duration::from_millis(2));
        }
        assert!(saw_release, "delayed CommanderPush release must fire");

        stop.store(true, Ordering::Relaxed);
        let _ = handle.join();
    }

    #[test]
    fn control_parser_handles_issue27_timezone_preset_and_unpair_commands() {
        assert!(matches!(
            parse_control_command("timezone America/New_York"),
            ControlAction::Event {
                ev: UiEvent::SetTimezone(ref tz),
                auto_release: None
            } if tz == "America/New_York"
        ));
        assert!(matches!(
            parse_control_command("preset 2 91500 KUSC Classical"),
            ControlAction::Event {
                ev: UiEvent::SaveFmPreset {
                    slot: 2,
                    freq_khz: 91_500,
                    label: Some(ref lbl),
                },
                auto_release: None
            } if lbl == "KUSC Classical"
        ));
        assert!(matches!(
            parse_control_command("persist-sync"),
            ControlAction::Event {
                ev: UiEvent::SyncPersistVaults,
                auto_release: None
            }
        ));
        assert!(matches!(
            parse_control_command("unpair-carplay all"),
            ControlAction::Event {
                ev: UiEvent::UnpairCarPlay { controller_id: None },
                auto_release: None
            }
        ));
        assert!(matches!(
            parse_control_command("unpair-bt all"),
            ControlAction::Event {
                ev: UiEvent::BluetoothBondCount(0),
                auto_release: None
            }
        ));
    }
}
