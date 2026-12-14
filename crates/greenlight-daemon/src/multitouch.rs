//! Multi-touch slot state machine (`slot 0..3`) & CarPlay UDP `127.0.0.1:49876` HID router.
//!
//! Preserves 100% backward-compatible `"T <0|1> <x> <y>"` packets for single-finger gestures
//! while unlocking full 2..4-finger multi-touch (`"MT <count> <slot> <down> <x> <y> ..."`) for
//! CarPlay pinch-to-zoom / two-finger gestures, with:
//! - Implicit slot lift detection when a previously-down slot disappears from a valid LVDS frame
//! - `< 50 us` immediate dispatch on any contact Down/Up edge
//! - Pre-lift velocity flush right before release so iOS gesture recognizers see true flick velocity
//! - Relaxed `4.0 ms` burst guard (Drive #9: passes all raw 50 Hz LVDS polls including `<14.5 ms`
//!   UART jitter cleanly into `carplay-rx` v3.8.0's 60 Hz PWL-EMA touch resampler while blocking
//!   sub-4 ms duplicate TTY bursts)
//! - Issue #1 wake-swallowing guard so the first touch waking a dark screen never leaks to CarPlay.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use core::fmt::Write;
use mzd_protocol::{InputKind, InputPhase, MzdInputEvent};

pub const MAX_TOUCH_SLOTS: usize = 4;
pub const TOUCH_MAX_X: u16 = 800;
pub const TOUCH_MAX_Y: u16 = 480;
/// Relaxed burst coalescing guard (4.0 ms): passes every raw 50 Hz LVDS poll (including `<14.5 ms`
/// UART jitter) directly into `carplay-rx` v3.8.0's 60 Hz PWL-EMA resampler while protecting
/// against sub-4 ms back-to-back TTY burst spikes.
pub const TOUCH_MOVE_PACE_US: u64 = 4_000;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TouchSlot {
    pub down: bool,
    pub x: u16,
    pub y: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TouchEdgeLog {
    pub slot: u8,
    pub down: bool,
    pub x: u16,
    pub y: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TouchRawReport {
    pub slot: u8,
    pub phase: u8,
    pub x: u16,
    pub y: u16,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TouchFrameOutput {
    /// Optional pre-lift move flush packet (sent immediately before `primary_hid` on finger lift).
    pub pre_up_hid: Option<String>,
    /// Primary CarPlay UDP `127.0.0.1:49876` HID packet (`"T ..."` or `"MT ..."`).
    pub primary_hid: Option<String>,
    /// True when a CarPlay move was intentionally held back by the 4.0 ms burst guard.
    pub hid_move_held: bool,
    /// Native Kodo UI touch event (primary slot 0 only when not routing to CarPlay).
    pub native_ui_touch: Option<(u8, bool, u16, u16)>,
    /// Contact Down/Up edge transitions for diagnostic logging.
    pub edges: Vec<TouchEdgeLog>,
    /// Per-slot raw touch telemetry records for Flight Recorder.
    pub raw_reports: Vec<TouchRawReport>,
}

/// Format a CarPlay multi-touch UDP datagram (`MT <count> <slot> <down> <x> <y> ...`).
pub fn format_mt_datagram(entries: &[(u8, bool, u16, u16)]) -> Option<String> {
    if entries.is_empty() {
        return None;
    }
    let mut out = String::with_capacity(8 + entries.len() * 14);
    let _ = write!(out, "MT {}", entries.len());
    for &(slot, down, x, y) in entries {
        let _ = write!(out, " {} {} {} {}", slot, u8::from(down), x, y);
    }
    Some(out)
}

/// Monotonic microsecond clock unwrapper for LVDS/VIP hardware touch timestamps (`inp.ts_ms`).
///
/// Preserves true 100 Hz (`10 ms`) hardware spacing when multiple touch samples are drained in a
/// single 60 Hz compositor frame, handles `u32` wraparound (`~49.7 days`) and `mzdd` clock resets
/// safely, and falls back monotonically to `fallback_now_ms` when `hw_ts_ms == 0`.
#[derive(Debug, Clone, Default)]
pub struct TouchTimestampClock {
    last_hw_ts_ms: Option<u32>,
    last_fallback_ms: Option<u64>,
    last_us: u64,
}

impl TouchTimestampClock {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn resolve_us(&mut self, hw_ts_ms: u32, fallback_now_ms: u64) -> u64 {
        if hw_ts_ms != 0 {
            self.last_fallback_ms = None;
            let hw_us = u64::from(hw_ts_ms).saturating_mul(1_000);
            let next_us = match self.last_hw_ts_ms {
                None => hw_us.max(self.last_us),
                Some(prev_ms) => {
                    let delta_ms = hw_ts_ms.wrapping_sub(prev_ms);
                    if delta_ms < (1u32 << 31) {
                        self.last_us
                            .saturating_add(u64::from(delta_ms).saturating_mul(1_000))
                    } else {
                        // Out-of-order jitter or Layer-1 clock reset: preserve monotonic floor.
                        self.last_us
                    }
                }
            };
            self.last_hw_ts_ms = Some(hw_ts_ms);
            self.last_us = next_us;
            next_us
        } else {
            self.last_hw_ts_ms = None;
            let fb_us = fallback_now_ms.saturating_mul(1_000);
            let next_us = match self.last_fallback_ms {
                None => fb_us.max(self.last_us),
                Some(prev_fb) => {
                    let delta_ms = fallback_now_ms.saturating_sub(prev_fb);
                    self.last_us
                        .saturating_add(delta_ms.saturating_mul(1_000))
                        .max(fb_us)
                }
            };
            self.last_fallback_ms = Some(fallback_now_ms);
            self.last_us = next_us;
            next_us
        }
    }
}

/// Stateful 4-slot touch tracker & CarPlay HID / native Kodo UI router.
#[derive(Debug, Clone)]
pub struct MultiTouchRouter {
    slots: [TouchSlot; MAX_TOUCH_SLOTS],
    last_sent: [TouchSlot; MAX_TOUCH_SLOTS],
    last_sent_valid: [bool; MAX_TOUCH_SLOTS],
    last_ui_slot0: Option<(bool, u16, u16)>,
    last_send_us: u64,
    has_sent: bool,
    wake_swallowing: bool,
    gesture_multitouch: bool,
}

impl Default for MultiTouchRouter {
    fn default() -> Self {
        Self::new()
    }
}

impl MultiTouchRouter {
    pub fn new() -> Self {
        Self {
            slots: [TouchSlot::default(); MAX_TOUCH_SLOTS],
            last_sent: [TouchSlot::default(); MAX_TOUCH_SLOTS],
            last_sent_valid: [false; MAX_TOUCH_SLOTS],
            last_ui_slot0: None,
            last_send_us: 0,
            has_sent: false,
            wake_swallowing: false,
            gesture_multitouch: false,
        }
    }

    pub fn any_down(&self) -> bool {
        self.slots.iter().any(|s| s.down)
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Release all currently-down touch contacts for CarPlay HID (`"T 0 x y"` or
    /// `"MT <n> <slot> 0 <x> <y> ..."`) and reset the router cleanly.
    ///
    /// Called whenever live CarPlay focus ends while a finger is still touching the display so
    /// `cprxd` never retains a stuck contact. Returns `None` if no contact is down or if the
    /// active gesture was wake-swallowed / never transmitted to CarPlay.
    pub fn release_all_for_carplay(&mut self) -> Option<String> {
        if !self.any_down() {
            self.reset();
            return None;
        }
        let pkt = if self.wake_swallowing || !self.has_sent {
            None
        } else {
            let mut next = self.slots;
            for slot in &mut next {
                slot.down = false;
            }
            self.format_carplay_packet(&next, false)
        };
        self.reset();
        pkt
    }

    /// Process one complete valid LVDS UART1 touch poll frame (0..=4 simultaneous contacts).
    pub fn process_lvds_frame(
        &mut self,
        events: &[MzdInputEvent],
        now_us: u64,
        carplay_live: bool,
        sleeping_now: bool,
    ) -> TouchFrameOutput {
        let mut next = self.slots;
        let mut seen = [false; MAX_TOUCH_SLOTS];
        let mut explicit_phase: [Option<InputPhase>; MAX_TOUCH_SLOTS] = [None; MAX_TOUCH_SLOTS];

        for ev in events {
            if ev.kind == InputKind::Touch as u8
                && let Ok(phase) = InputPhase::try_from(ev.phase)
            {
                let s = usize::from(ev.code);
                if s >= MAX_TOUCH_SLOTS {
                    continue;
                }
                let cx = (ev.x.max(0) as u16).min(TOUCH_MAX_X);
                let cy = (ev.y.max(0) as u16).min(TOUCH_MAX_Y);
                let down = matches!(phase, InputPhase::Down | InputPhase::Move);
                next[s] = TouchSlot { down, x: cx, y: cy };
                seen[s] = true;
                explicit_phase[s] = Some(phase);
            }
        }

        // Any previously-down slot omitted from a valid frame is an implicit finger lift.
        for s in 0..MAX_TOUCH_SLOTS {
            if self.slots[s].down && !seen[s] {
                next[s].down = false;
            }
        }

        self.apply_next_slots(next, explicit_phase, now_us, carplay_live, sleeping_now)
    }

    /// Process a single-slot touch update (e.g. from VIP SPI or UDP `glctl touch`), preserving
    /// any other currently active slots for multi-touch testing & routing.
    #[allow(clippy::too_many_arguments)]
    pub fn process_single_slot(
        &mut self,
        slot: u8,
        down: bool,
        x: u16,
        y: u16,
        now_us: u64,
        carplay_live: bool,
        sleeping_now: bool,
    ) -> TouchFrameOutput {
        let s = usize::from(slot);
        if s >= MAX_TOUCH_SLOTS {
            return TouchFrameOutput::default();
        }
        let mut next = self.slots;
        let cx = x.min(TOUCH_MAX_X);
        let cy = y.min(TOUCH_MAX_Y);
        next[s] = TouchSlot { down, x: cx, y: cy };
        let mut explicit_phase = [None; MAX_TOUCH_SLOTS];
        explicit_phase[s] = Some(if down {
            if self.slots[s].down {
                InputPhase::Move
            } else {
                InputPhase::Down
            }
        } else {
            InputPhase::Up
        });
        self.apply_next_slots(next, explicit_phase, now_us, carplay_live, sleeping_now)
    }

    fn apply_next_slots(
        &mut self,
        next: [TouchSlot; MAX_TOUCH_SLOTS],
        explicit_phase: [Option<InputPhase>; MAX_TOUCH_SLOTS],
        now_us: u64,
        carplay_live: bool,
        sleeping_now: bool,
    ) -> TouchFrameOutput {
        let mut out = TouchFrameOutput::default();
        let any_prev_down = self.slots.iter().any(|s| s.down);
        let any_now_down = next.iter().any(|s| s.down);

        if !any_prev_down && !any_now_down {
            self.wake_swallowing = false;
            self.gesture_multitouch = false;
            return out;
        }

        if !any_prev_down && any_now_down && sleeping_now {
            self.wake_swallowing = true;
        }

        let active_count = next.iter().filter(|s| s.down).count();
        if active_count >= 2 || next[1..].iter().any(|s| s.down) {
            self.gesture_multitouch = true;
        }

        let mut any_edge = false;
        let mut any_lifting = false;
        let mut any_moved_since_sent = false;
        let mut any_active_moved_since_sent = false;

        for s in 0..MAX_TOUCH_SLOTS {
            let prev = self.slots[s];
            let cur = next[s];
            if !prev.down && !cur.down {
                continue;
            }
            let edge = prev.down != cur.down;
            if edge {
                any_edge = true;
                if prev.down && !cur.down {
                    any_lifting = true;
                }
                out.edges.push(TouchEdgeLog {
                    slot: s as u8,
                    down: cur.down,
                    x: cur.x,
                    y: cur.y,
                });
            }
            let phase_code = if cur.down && !prev.down {
                0
            } else if !cur.down && prev.down {
                2
            } else {
                match explicit_phase[s] {
                    Some(InputPhase::Down) => 0,
                    Some(InputPhase::Move) | None => 1,
                    Some(InputPhase::Up) => 2,
                    Some(InputPhase::Cancel) => 3,
                }
            };
            out.raw_reports.push(TouchRawReport {
                slot: s as u8,
                phase: phase_code,
                x: cur.x,
                y: cur.y,
            });

            let pos_changed = !self.last_sent_valid[s]
                || cur.x != self.last_sent[s].x
                || cur.y != self.last_sent[s].y;
            if pos_changed {
                any_moved_since_sent = true;
                if cur.down {
                    any_active_moved_since_sent = true;
                }
            }
        }

        let carplay_route = carplay_live && !sleeping_now && !self.wake_swallowing;
        if carplay_route {
            // Flush unsent final move coordinate immediately before finger lift so iOS gets
            // true release velocity during fast flicks / pinches.
            if any_lifting && any_moved_since_sent {
                out.pre_up_hid = self.format_carplay_packet(&next, true);
            }

            let pace_ready =
                !self.has_sent || now_us.saturating_sub(self.last_send_us) >= TOUCH_MOVE_PACE_US;
            if any_edge || (any_active_moved_since_sent && pace_ready) {
                out.primary_hid = self.format_carplay_packet(&next, false);
                self.last_sent = next;
                for s in 0..MAX_TOUCH_SLOTS {
                    self.last_sent_valid[s] = next[s].down;
                }
                self.last_send_us = now_us;
                self.has_sent = true;
            } else if any_active_moved_since_sent {
                out.hid_move_held = true;
            }
        } else {
            // Native Kodo UI consumes primary slot 0 (edge or coordinate move).
            let s0 = next[0];
            let s0_prev = self.slots[0];
            if s0.down || s0_prev.down {
                let candidate = (s0.down, s0.x, s0.y);
                if s0.down != s0_prev.down || self.last_ui_slot0 != Some(candidate) {
                    out.native_ui_touch = Some((0, s0.down, s0.x, s0.y));
                    self.last_ui_slot0 = if s0.down { Some(candidate) } else { None };
                }
            }
        }

        self.slots = next;
        if !any_now_down {
            self.wake_swallowing = false;
            self.gesture_multitouch = false;
            self.last_sent = [TouchSlot::default(); MAX_TOUCH_SLOTS];
            self.last_sent_valid = [false; MAX_TOUCH_SLOTS];
            self.last_ui_slot0 = None;
            self.has_sent = false;
        }
        out
    }

    fn format_carplay_packet(
        &self,
        next: &[TouchSlot; MAX_TOUCH_SLOTS],
        force_lifting_down: bool,
    ) -> Option<String> {
        if !self.gesture_multitouch {
            let s0 = next[0];
            let down = if force_lifting_down { true } else { s0.down };
            return Some(format!("T {} {} {}", u8::from(down), s0.x, s0.y));
        }

        let mut entries = [(0u8, false, 0u16, 0u16); MAX_TOUCH_SLOTS];
        let mut n = 0usize;
        for s in 0..MAX_TOUCH_SLOTS {
            let was = self.slots[s].down;
            let now = next[s].down;
            if was || now {
                let down = if force_lifting_down { was || now } else { now };
                entries[n] = (s as u8, down, next[s].x, next[s].y);
                n += 1;
            }
        }
        format_mt_datagram(&entries[..n])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn touch(slot: u8, x: u16, y: u16, phase: InputPhase) -> MzdInputEvent {
        MzdInputEvent::touch(0, slot, phase, x as i16, y as i16, 1)
    }

    #[test]
    fn single_finger_stays_backward_compatible_with_t_datagrams_and_pre_up_flush() {
        let mut r = MultiTouchRouter::new();

        // Down -> immediate T 1
        let o1 = r.process_lvds_frame(&[touch(0, 120, 200, InputPhase::Down)], 10_000, true, false);
        assert_eq!(o1.primary_hid.as_deref(), Some("T 1 120 200"));
        assert_eq!(o1.pre_up_hid, None);

        // Jittered 50 Hz LVDS move at +10 ms (< old 14.5 ms gate!) MUST forward immediately
        // into carplay-rx v3.8.0's 60 Hz PWL-EMA resampler (zero dropped LVDS samples!).
        let o_jitter =
            r.process_lvds_frame(&[touch(0, 150, 205, InputPhase::Move)], 20_000, true, false);
        assert_eq!(o_jitter.primary_hid.as_deref(), Some("T 1 150 205"));
        assert!(!o_jitter.hid_move_held);

        // Sub-4 ms burst move (+2 ms) -> held (coalesced)
        let o2 = r.process_lvds_frame(&[touch(0, 180, 210, InputPhase::Move)], 22_000, true, false);
        assert_eq!(o2.primary_hid, None);
        assert!(o2.hid_move_held);

        // Implicit lift (empty frame) -> flushes unsent move (180, 210) BEFORE T 0!
        let o3 = r.process_lvds_frame(&[], 23_000, true, false);
        assert_eq!(o3.pre_up_hid.as_deref(), Some("T 1 180 210"));
        assert_eq!(o3.primary_hid.as_deref(), Some("T 0 180 210"));
        assert!(!r.any_down());
    }

    #[test]
    fn two_finger_pinch_emits_mt_down_move_up_and_handles_implicit_lift() {
        let mut r = MultiTouchRouter::new();

        // Finger 0 touches down
        let o1 = r.process_lvds_frame(&[touch(0, 300, 240, InputPhase::Down)], 0, true, false);
        assert_eq!(o1.primary_hid.as_deref(), Some("T 1 300 240"));

        // Finger 1 joins -> immediate MT 2 packet (zero pacing wait on edge!)
        let o2 = r.process_lvds_frame(
            &[
                touch(0, 300, 240, InputPhase::Move),
                touch(1, 500, 240, InputPhase::Down),
            ],
            5_000,
            true,
            false,
        );
        assert_eq!(
            o2.primary_hid.as_deref(),
            Some("MT 2 0 1 300 240 1 1 500 240")
        );

        // Spread fingers after 15 ms -> paced MT 2 move
        let o3 = r.process_lvds_frame(
            &[
                touch(0, 240, 240, InputPhase::Move),
                touch(1, 560, 240, InputPhase::Move),
            ],
            20_000,
            true,
            false,
        );
        assert_eq!(
            o3.primary_hid.as_deref(),
            Some("MT 2 0 1 240 240 1 1 560 240")
        );

        // Finger 1 implicitly lifts (disappears from frame while finger 0 stays down!)
        let o4 = r.process_lvds_frame(&[touch(0, 240, 240, InputPhase::Move)], 25_000, true, false);
        assert_eq!(
            o4.primary_hid.as_deref(),
            Some("MT 2 0 1 240 240 1 0 560 240")
        );

        // Finger 0 lifts -> clean MT 1 release and gesture resets back to single-touch ready
        let o5 = r.process_lvds_frame(&[], 30_000, true, false);
        assert_eq!(o5.primary_hid.as_deref(), Some("MT 1 0 0 240 240"));
        assert!(!r.any_down());

        // Next fresh single-finger tap uses T again
        let o6 = r.process_lvds_frame(&[touch(0, 400, 240, InputPhase::Down)], 50_000, true, false);
        assert_eq!(o6.primary_hid.as_deref(), Some("T 1 400 240"));
    }

    #[test]
    fn sleeping_screen_swallows_entire_multitouch_wake_gesture_without_leaking_to_carplay() {
        let mut r = MultiTouchRouter::new();
        let o1 = r.process_lvds_frame(
            &[
                touch(0, 200, 200, InputPhase::Down),
                touch(1, 600, 200, InputPhase::Down),
            ],
            1_000,
            true,
            true,
        );
        assert_eq!(o1.primary_hid, None);
        assert_eq!(o1.native_ui_touch, Some((0, true, 200, 200)));

        // Even after screen wakes mid-gesture, still swallowed until all fingers lift!
        let o2 = r.process_lvds_frame(
            &[
                touch(0, 210, 200, InputPhase::Move),
                touch(1, 590, 200, InputPhase::Move),
            ],
            20_000,
            true,
            false,
        );
        assert_eq!(o2.primary_hid, None);

        // Lift all -> clears wake_swallowing
        let o3 = r.process_lvds_frame(&[], 40_000, true, false);
        assert_eq!(o3.primary_hid, None);
        assert_eq!(o3.native_ui_touch, Some((0, false, 210, 200)));

        // Subsequent tap routes cleanly to CarPlay
        let o4 = r.process_lvds_frame(&[touch(0, 400, 240, InputPhase::Down)], 60_000, true, false);
        assert_eq!(o4.primary_hid.as_deref(), Some("T 1 400 240"));
    }

    #[test]
    fn touch_timestamp_clock_preserves_10ms_same_frame_spacing_wrap_reset_and_fallback() {
        let mut clk = TouchTimestampClock::new();

        // 100 Hz hardware timestamps drained in a single 60 Hz frame (`fallback_now_ms = 5_000`)
        // preserve true 10 ms spacing!
        assert_eq!(clk.resolve_us(1_000, 5_000), 1_000_000);
        assert_eq!(clk.resolve_us(1_010, 5_000), 1_010_000);
        assert_eq!(clk.resolve_us(1_020, 5_000), 1_020_000);
        assert_eq!(clk.resolve_us(1_030, 5_000), 1_030_000);

        // u32::MAX -> wraparound across 49.7 days stays strictly monotonic and preserves delta!
        let mut wrap_clk = TouchTimestampClock::new();
        let before_wrap = wrap_clk.resolve_us(u32::MAX - 5, 100);
        let after_wrap = wrap_clk.resolve_us(5, 100);
        assert_eq!(after_wrap - before_wrap, 11_000);

        // Layer-1 clock reset (e.g. daemon restart) preserves monotonic floor and re-anchors!
        let mut rst_clk = TouchTimestampClock::new();
        let t_hi = rst_clk.resolve_us(500_000, 100);
        let t_rst = rst_clk.resolve_us(10, 100);
        assert_eq!(t_rst, t_hi);
        let t_next = rst_clk.resolve_us(20, 100);
        assert_eq!(t_next - t_rst, 10_000);

        // Fallback (`hw_ts_ms == 0`) advances monotonically even if fallback_now_ms < prior hw clock!
        let fb1 = rst_clk.resolve_us(0, 50);
        let fb2 = rst_clk.resolve_us(0, 66);
        assert!(fb1 >= t_next);
        assert_eq!(fb2 - fb1, 16_000);
    }

    #[test]
    fn release_all_for_carplay_emits_clean_single_and_multitouch_lifts_and_respects_wake_swallow() {
        let mut r = MultiTouchRouter::new();
        assert_eq!(r.release_all_for_carplay(), None);

        // Single-finger contact down -> clean `"T 0 x y"` lift + reset
        let o1 = r.process_single_slot(0, true, 320, 210, 10_000, true, false);
        assert_eq!(o1.primary_hid.as_deref(), Some("T 1 320 210"));
        assert!(r.any_down());
        assert_eq!(r.release_all_for_carplay().as_deref(), Some("T 0 320 210"));
        assert!(!r.any_down());
        assert_eq!(r.release_all_for_carplay(), None);

        // Two-finger pinch down -> clean `"MT 2 ..."` lift for both slots + reset
        let _ = r.process_single_slot(0, true, 240, 240, 20_000, true, false);
        let _ = r.process_single_slot(1, true, 560, 240, 25_000, true, false);
        assert!(r.any_down());
        assert_eq!(
            r.release_all_for_carplay().as_deref(),
            Some("MT 2 0 0 240 240 1 0 560 240")
        );
        assert!(!r.any_down());

        // Wake-swallowed contact never transmitted to CarPlay -> returns None (no bogus lift)
        let _ = r.process_single_slot(0, true, 100, 100, 30_000, true, true);
        assert!(r.any_down());
        assert_eq!(r.release_all_for_carplay(), None);
        assert!(!r.any_down());
    }
}
