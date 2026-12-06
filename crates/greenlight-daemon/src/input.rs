//! Input subsystem: Zero-flood LVDS UART1 Multi-Touch with Smart CarPlay HID Coalescing,
//! and local UDP control socket (`127.0.0.1:49875`).

use greenlight_compositor::ui::{ActiveView, HomeTile, SettingsTab, SCREEN_H, SCREEN_W};
use greenlight_hal::{CarKey, InputEvent, TouchPhase};
use greenlight_hal_mazda_gen1::lvds_uart;
use greenlight_recorder::{FlightEmitter, FlightEvent};
use std::collections::VecDeque;
use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub const CARPLAY_HID_ADDR: &str = "127.0.0.1:49876";
pub const GREENLIGHT_CTL_ADDR: &str = "127.0.0.1:49875";

#[derive(Debug, Clone)]
pub enum UiEvent {
    Knob(i8),
    Key { key: CarKey, pressed: bool },
    Touch { down: bool, x: u16, y: u16 },
    SetView(ActiveView),
    SetBrightness(u16),
    SetReverseOverride(bool),
    SetRadioMode(bool),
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

        let mut last_br = desired_brightness.load(Ordering::Relaxed);
        let mut was_down = false;
        let mut last_x: u16 = 400;
        let mut last_y: u16 = 240;
        let mut last_sent_x: u16 = u16::MAX;
        let mut last_sent_y: u16 = u16::MAX;
        let mut last_move_sent = Instant::now() - Duration::from_secs(1);

        loop {
            // Wait for the next phase-locked quiet slot (+4.5 ms / +13.0 ms in every 20.025 ms
            // display cycle = 100 Hz polling with 0 overlap against the 49.94 Hz display sync pulse).
            lvds.wait_next_poll_slot(was_down);
            let cur_br = desired_brightness.load(Ordering::Relaxed);
            if cur_br != last_br {
                let _ = lvds.set_brightness(cur_br);
                last_br = cur_br;
            }
            let carplay_now = in_live_carplay.load(Ordering::Relaxed);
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
                                if carplay_now {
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
                            }
                        }
                    }
                }
            }
        }
    });
}

/// Spawn the local UDP control socket (`127.0.0.1:49875`) for bench/CLI UI control.
pub fn spawn_control_udp_thread(ui_events: Arc<Mutex<VecDeque<UiEvent>>>) {
    thread::spawn(move || {
        let Ok(sock) = UdpSocket::bind(GREENLIGHT_CTL_ADDR) else {
            return;
        };
        let rec = FlightEmitter::new("daemon");
        println!("GREENLIGHT_CTL_READY: udp://{GREENLIGHT_CTL_ADDR}");
        let mut buf = [0u8; 256];
        while let Ok((n, _)) = sock.recv_from(&mut buf) {
            let line = String::from_utf8_lossy(&buf[..n]);
            let p: Vec<&str> = line.split_whitespace().collect();
            if p.is_empty() {
                continue;
            }
            if p[0] == "mark" {
                let reason = if p.len() >= 2 {
                    p[1..].join("_")
                } else {
                    "manual_mark".into()
                };
                println!("GREENLIGHT_FLIGHT_MARK: {reason}");
                rec.emit(FlightEvent::Mark {
                    reason,
                    manual: true,
                });
                continue;
            }
            let ev = match p[0] {
                "knob" if p.len() >= 2 => p[1].parse::<i8>().ok().map(UiEvent::Knob),
                "select" => Some(UiEvent::Key {
                    key: CarKey::CommanderPush,
                    pressed: true,
                }),
                "back" => Some(UiEvent::Key {
                    key: CarKey::Back,
                    pressed: true,
                }),
                "home" => Some(UiEvent::Key {
                    key: CarKey::Home,
                    pressed: true,
                }),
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
                    "navigation" => Some(UiEvent::SetView(ActiveView::Navigation)),
                    "settings" => Some(UiEvent::SetView(ActiveView::Settings(SettingsTab::Display))),
                    _ => None,
                },
                _ => None,
            };
            let auto_release_key = match p[0] {
                "select" => Some(CarKey::CommanderPush),
                "back" => Some(CarKey::Back),
                _ => None,
            };
            if let Some(ev) = ev
                && let Ok(mut g) = ui_events.lock()
            {
                g.push_back(ev);
            }
            if let Some(key) = auto_release_key {
                thread::sleep(Duration::from_millis(40));
                if let Ok(mut g) = ui_events.lock() {
                    g.push_back(UiEvent::Key {
                        key,
                        pressed: false,
                    });
                }
            }
        }
    });
}
