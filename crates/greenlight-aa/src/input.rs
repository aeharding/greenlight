//! Mazda Gen-1 Touch + Commander Rotary / D-Pad / SWC AAP Input Encoder.
//!
//! Encodes `greenlight_hal::InputEvent` into AAP `CH_INPUT` `InputReport` (`0x8001`)
//! protobuf payloads with proven Mazda Gen-1 / Gearhead safeguards:
//! - Physical touch coordinates always clamped to `800×480` regardless of Coolwalk DPI.
//! - 0-based active pointer table (`0..10`) with proper `ACTION_DOWN (0)`, `ACTION_UP (1)`,
//!   `ACTION_MOVE (2)`, `ACTION_POINTER_DOWN (5)`, and `ACTION_POINTER_UP (6)` transitions.
//! - Fresh coordinates emitted on lift (`UP`/`POINTER_UP`) and duplicate static `MOVE`
//!   samples suppressed (avoids Gearhead's 10–101 ms "Fling fix" phantom velocity bug!).
//! - Tracks every held touch pointer AND every held Commander/SWC button so losing focus
//!   (Home / CarPlay swap / FMVSS 111 Reverse / disconnect) cleanly emits release reports
//!   for all held inputs — zero stuck keys or stuck fingers!

use crate::proto::{ProtoError, ProtoReader, ProtoWriter};
use greenlight_hal::{CarKey, InputEvent, RotaryId, TouchPhase};
use std::collections::BTreeSet;

/// Maximum simultaneous capacitive touch slots tracked by `AaInputEncoder` & decoded on wire.
pub const MAX_TOUCH_SLOTS: usize = 10;

pub const INPUT_EVENT_INDICATION: u16 = 0x8001;
pub const INPUT_BINDING_REQUEST: u16 = 0x8002;
pub const INPUT_BINDING_RESPONSE: u16 = 0x8003;

// ── Android KeyEvent Keycodes (Mazda Gen-1 Commander + SWC) ──────────────────

pub const KEYCODE_HOME: u32 = 3;
pub const KEYCODE_BACK: u32 = 4;
pub const KEYCODE_CALL: u32 = 5;
pub const KEYCODE_ENDCALL: u32 = 6;
pub const KEYCODE_DPAD_UP: u32 = 19;
pub const KEYCODE_DPAD_DOWN: u32 = 20;
pub const KEYCODE_DPAD_LEFT: u32 = 21;
pub const KEYCODE_DPAD_RIGHT: u32 = 22;
pub const KEYCODE_DPAD_CENTER: u32 = 23;
pub const KEYCODE_MEDIA_NEXT: u32 = 87;
pub const KEYCODE_MEDIA_PREVIOUS: u32 = 88;
pub const KEYCODE_MUSIC: u32 = 209;
pub const KEYCODE_VOICE_ASSIST: u32 = 231;
pub const KEYCODE_NAVIGATION: u32 = 260;
/// AAP `RelativeEvent` scan code for rotary scroll wheel (`KEYCODE_ROTARY_CONTROLLER` / `REL_WHEEL`).
pub const REL_SCAN_ROTARY_WHEEL: u32 = 0x0001_0001;

/// Android MotionEvent actions used in AAP `TouchEvent`.
pub const TOUCH_ACTION_DOWN: u32 = 0;
pub const TOUCH_ACTION_UP: u32 = 1;
pub const TOUCH_ACTION_MOVE: u32 = 2;
pub const TOUCH_ACTION_POINTER_DOWN: u32 = 5;
pub const TOUCH_ACTION_POINTER_UP: u32 = 6;

/// Complete list of Android keycodes advertised by Mazda Gen-1 in `ServiceDiscoveryResponse`.
pub const MAZDA_SUPPORTED_KEYCODES: &[u32] = &[
    KEYCODE_HOME,
    KEYCODE_BACK,
    KEYCODE_CALL,
    KEYCODE_ENDCALL,
    KEYCODE_DPAD_UP,
    KEYCODE_DPAD_DOWN,
    KEYCODE_DPAD_LEFT,
    KEYCODE_DPAD_RIGHT,
    KEYCODE_DPAD_CENTER,
    KEYCODE_MEDIA_NEXT,
    KEYCODE_MEDIA_PREVIOUS,
    KEYCODE_MUSIC,
    KEYCODE_VOICE_ASSIST,
    KEYCODE_NAVIGATION,
    REL_SCAN_ROTARY_WHEEL,
];

/// Map a `greenlight_hal::CarKey` to its Android Auto `KEYCODE_*`.
/// Returns `None` for head-unit-local volume/mute/favorites keys handled locally by the CMU.
pub fn car_key_to_android_keycode(key: CarKey) -> Option<u32> {
    match key {
        CarKey::Home => Some(KEYCODE_HOME),
        CarKey::Back => Some(KEYCODE_BACK),
        CarKey::CommanderPush => Some(KEYCODE_DPAD_CENTER),
        CarKey::CommanderUp => Some(KEYCODE_DPAD_UP),
        CarKey::CommanderDown => Some(KEYCODE_DPAD_DOWN),
        CarKey::CommanderLeft => Some(KEYCODE_DPAD_LEFT),
        CarKey::CommanderRight => Some(KEYCODE_DPAD_RIGHT),
        CarKey::Nav => Some(KEYCODE_NAVIGATION),
        CarKey::Music => Some(KEYCODE_MUSIC),
        CarKey::SwcTrackNext => Some(KEYCODE_MEDIA_NEXT),
        CarKey::SwcTrackPrev => Some(KEYCODE_MEDIA_PREVIOUS),
        CarKey::SwcVoice => Some(KEYCODE_VOICE_ASSIST),
        CarKey::SwcCallAnswer => Some(KEYCODE_CALL),
        CarKey::SwcCallHangup => Some(KEYCODE_ENDCALL),
        CarKey::Favorites | CarKey::SwcVolumeUp | CarKey::SwcVolumeDown | CarKey::SwcMute => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TouchPointer {
    pub x: u16,
    pub y: u16,
    pub pointer_id: u32,
}

/// Decoded / structured AAP `InputReport` (`0x8001`) for round-trip inspection & testing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AaInputReport {
    Touch {
        timestamp_us: u64,
        action: u32,
        action_index: u32,
        pointers: Vec<TouchPointer>,
    },
    Key {
        timestamp_us: u64,
        keycode: u32,
        down: bool,
    },
    Relative {
        timestamp_us: u64,
        scan_code: u32,
        delta: i32,
    },
}

impl AaInputReport {
    /// Encode to AAP `InputReport` (`0x8001`) protobuf bytes.
    pub fn encode(&self) -> Vec<u8> {
        let mut w = ProtoWriter::with_capacity(48);
        match self {
            Self::Touch {
                timestamp_us,
                action,
                action_index,
                pointers,
            } => {
                w.write_uint64(1, *timestamp_us);
                w.write_message(3, |te| {
                    for p in pointers {
                        te.write_message(1, |ptr| {
                            ptr.write_uint32(1, u32::from(p.x));
                            ptr.write_uint32(2, u32::from(p.y));
                            ptr.write_uint32(3, p.pointer_id);
                        });
                    }
                    te.write_uint32(2, *action_index);
                    te.write_uint32(3, *action);
                });
            }
            Self::Key {
                timestamp_us,
                keycode,
                down,
            } => {
                w.write_uint64(1, *timestamp_us);
                w.write_message(4, |ke| {
                    ke.write_message(1, |k| {
                        k.write_uint32(1, *keycode);
                        k.write_bool(2, *down);
                        k.write_uint32(3, 0); // metastate
                    });
                });
            }
            Self::Relative {
                timestamp_us,
                scan_code,
                delta,
            } => {
                w.write_uint64(1, *timestamp_us);
                w.write_message(6, |re| {
                    re.write_message(1, |item| {
                        item.write_uint32(1, *scan_code);
                        item.write_int32(2, *delta);
                    });
                });
            }
        }
        w.into_bytes()
    }

    /// Decode an AAP `InputReport` (`0x8001`) protobuf payload.
    pub fn decode(payload: &[u8]) -> Result<Option<Self>, ProtoError> {
        let mut r = ProtoReader::new(payload);
        let mut timestamp_us = 0u64;
        let mut touch: Option<(u32, u32, Vec<TouchPointer>)> = None;
        let mut key: Option<(u32, bool)> = None;
        let mut rel: Option<(u32, i32)> = None;

        while let Some((f, v)) = r.next_field()? {
            match f {
                1 => timestamp_us = v.as_u64(f)?,
                3 => {
                    let mut tr = ProtoReader::new(v.as_bytes(f)?);
                    let mut pointers = Vec::new();
                    let mut action_index = 0u32;
                    let mut action = 0u32;
                    while let Some((tf, tv)) = tr.next_field()? {
                        match tf {
                            1 => {
                                let mut pr = ProtoReader::new(tv.as_bytes(tf)?);
                                let (mut x, mut y, mut pid) = (0u16, 0u16, 0u32);
                                while let Some((pf, pv)) = pr.next_field()? {
                                    match pf {
                                        1 => x = pv.as_u32(pf)? as u16,
                                        2 => y = pv.as_u32(pf)? as u16,
                                        3 => pid = pv.as_u32(pf)?,
                                        _ => {}
                                    }
                                }
                                if pointers.len() < MAX_TOUCH_SLOTS {
                                    pointers.push(TouchPointer {
                                        x,
                                        y,
                                        pointer_id: pid,
                                    });
                                }
                            }
                            2 => action_index = tv.as_u32(tf)?,
                            3 => action = tv.as_u32(tf)?,
                            _ => {}
                        }
                    }
                    touch = Some((action, action_index, pointers));
                }
                4 => {
                    let mut kr = ProtoReader::new(v.as_bytes(f)?);
                    while let Some((kf, kv)) = kr.next_field()? {
                        if kf == 1 {
                            let mut item = ProtoReader::new(kv.as_bytes(kf)?);
                            let (mut kc, mut down) = (0u32, false);
                            while let Some((ifld, iv)) = item.next_field()? {
                                match ifld {
                                    1 => kc = iv.as_u32(ifld)?,
                                    2 => down = iv.as_bool(ifld)?,
                                    _ => {}
                                }
                            }
                            key = Some((kc, down));
                        }
                    }
                }
                6 => {
                    let mut rr = ProtoReader::new(v.as_bytes(f)?);
                    while let Some((rf, rv)) = rr.next_field()? {
                        if rf == 1 {
                            let mut item = ProtoReader::new(rv.as_bytes(rf)?);
                            let (mut sc, mut delta) = (0u32, 0i32);
                            while let Some((ifld, iv)) = item.next_field()? {
                                match ifld {
                                    1 => sc = iv.as_u32(ifld)?,
                                    2 => delta = iv.as_i32(ifld)?,
                                    _ => {}
                                }
                            }
                            rel = Some((sc, delta));
                        }
                    }
                }
                _ => {}
            }
        }

        if let Some((action, action_index, pointers)) = touch {
            Ok(Some(Self::Touch {
                timestamp_us,
                action,
                action_index,
                pointers,
            }))
        } else if let Some((keycode, down)) = key {
            Ok(Some(Self::Key {
                timestamp_us,
                keycode,
                down,
            }))
        } else if let Some((scan_code, delta)) = rel {
            Ok(Some(Self::Relative {
                timestamp_us,
                scan_code,
                delta,
            }))
        } else {
            Ok(None)
        }
    }
}

pub fn encode_input_binding_response(ok: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(4);
    w.write_int32(1, if ok { 0 } else { -1 });
    w.into_bytes()
}

/// Stateful Mazda Gen-1 Touch + Commander input translator ensuring Gearhead touch
/// hygiene and zero stuck buttons/fingers across focus drops or Reverse preemption.
#[derive(Debug)]
pub struct AaInputEncoder {
    width: u16,
    height: u16,
    /// Active pointers keyed by hardware touch `slot` -> `(pointer_id, x, y)`.
    active_pointers: Vec<(u8, TouchPointer)>,
    held_keycodes: BTreeSet<u32>,
}

impl AaInputEncoder {
    pub fn new(width: u16, height: u16) -> Self {
        Self {
            width: width.max(1),
            height: height.max(1),
            active_pointers: Vec::with_capacity(MAX_TOUCH_SLOTS),
            held_keycodes: BTreeSet::new(),
        }
    }

    pub fn has_held_inputs(&self) -> bool {
        !self.active_pointers.is_empty() || !self.held_keycodes.is_empty()
    }

    fn alloc_pointer_id(&self) -> u32 {
        for pid in 0..(MAX_TOUCH_SLOTS as u32) {
            if !self
                .active_pointers
                .iter()
                .any(|(_, p)| p.pointer_id == pid)
            {
                return pid;
            }
        }
        0
    }

    /// Translate one `greenlight_hal::InputEvent` into zero or more AAP `InputReport`s.
    pub fn encode_hal_input(&mut self, event: &InputEvent, timestamp_us: u64) -> Vec<AaInputReport> {
        match *event {
            InputEvent::Rotary {
                id: RotaryId::Commander,
                delta,
            } => {
                if delta == 0 {
                    return Vec::new();
                }
                // Emit individual ±1 detent steps (capped at 8) so Android Auto advances focus
                // smoothly item-by-item without skipping cards during fast spins.
                // Use `unsigned_abs()` so `i32::MIN` never overflows/wraps in debug or release!
                let step = delta.signum();
                let count = delta.unsigned_abs().min(8) as usize;
                (0..count)
                    .map(|_| AaInputReport::Relative {
                        timestamp_us,
                        scan_code: REL_SCAN_ROTARY_WHEEL,
                        delta: step,
                    })
                    .collect()
            }
            InputEvent::Rotary {
                id: RotaryId::Volume,
                ..
            } => Vec::new(),
            InputEvent::Button { key, pressed } => {
                let Some(kc) = car_key_to_android_keycode(key) else {
                    return Vec::new();
                };
                if pressed {
                    if !self.held_keycodes.insert(kc) {
                        return Vec::new();
                    }
                } else if !self.held_keycodes.remove(&kc) {
                    return Vec::new();
                }
                vec![AaInputReport::Key {
                    timestamp_us,
                    keycode: kc,
                    down: pressed,
                }]
            }
            InputEvent::Touch { slot, x, y, phase } => {
                let cx = x.min(self.width - 1);
                let cy = y.min(self.height - 1);
                self.handle_touch(slot, cx, cy, phase, timestamp_us)
                    .into_iter()
                    .collect()
            }
        }
    }

    fn handle_touch(
        &mut self,
        slot: u8,
        x: u16,
        y: u16,
        phase: TouchPhase,
        timestamp_us: u64,
    ) -> Option<AaInputReport> {
        match phase {
            TouchPhase::Down => {
                if let Some(idx) = self.active_pointers.iter().position(|(s, _)| *s == slot) {
                    // Already active: treat as MOVE if coordinates changed
                    let cur = &mut self.active_pointers[idx].1;
                    if cur.x == x && cur.y == y {
                        return None;
                    }
                    cur.x = x;
                    cur.y = y;
                    return Some(AaInputReport::Touch {
                        timestamp_us,
                        action: TOUCH_ACTION_MOVE,
                        action_index: 0,
                        pointers: self.active_pointers.iter().map(|(_, p)| *p).collect(),
                    });
                }
                if self.active_pointers.len() >= MAX_TOUCH_SLOTS {
                    return None;
                }
                let pid = self.alloc_pointer_id();
                let is_first = self.active_pointers.is_empty();
                self.active_pointers.push((
                    slot,
                    TouchPointer {
                        x,
                        y,
                        pointer_id: pid,
                    },
                ));
                let action_index = (self.active_pointers.len() - 1) as u32;
                Some(AaInputReport::Touch {
                    timestamp_us,
                    action: if is_first {
                        TOUCH_ACTION_DOWN
                    } else {
                        TOUCH_ACTION_POINTER_DOWN
                    },
                    action_index,
                    pointers: self.active_pointers.iter().map(|(_, p)| *p).collect(),
                })
            }
            TouchPhase::Move => {
                if let Some(idx) = self.active_pointers.iter().position(|(s, _)| *s == slot) {
                    let cur = &mut self.active_pointers[idx].1;
                    // Deduplicate identical static MOVE samples to avoid Gearhead Fling-fix artifacts
                    if cur.x == x && cur.y == y {
                        return None;
                    }
                    cur.x = x;
                    cur.y = y;
                    Some(AaInputReport::Touch {
                        timestamp_us,
                        action: TOUCH_ACTION_MOVE,
                        action_index: 0,
                        pointers: self.active_pointers.iter().map(|(_, p)| *p).collect(),
                    })
                } else {
                    // Synthesize clean Down if a Move arrived for an untracked slot
                    self.handle_touch(slot, x, y, TouchPhase::Down, timestamp_us)
                }
            }
            TouchPhase::Up | TouchPhase::Cancel => {
                let idx = self.active_pointers.iter().position(|(s, _)| *s == slot)?;
                // Always update to fresh lift coordinates right on UP/POINTER_UP!
                self.active_pointers[idx].1.x = x;
                self.active_pointers[idx].1.y = y;
                let snapshot: Vec<TouchPointer> =
                    self.active_pointers.iter().map(|(_, p)| *p).collect();
                let is_last = self.active_pointers.len() == 1;
                self.active_pointers.remove(idx);
                Some(AaInputReport::Touch {
                    timestamp_us,
                    action: if is_last {
                        TOUCH_ACTION_UP
                    } else {
                        TOUCH_ACTION_POINTER_UP
                    },
                    action_index: idx as u32,
                    pointers: snapshot,
                })
            }
        }
    }

    /// Cleanly release every held touch pointer (`POINTER_UP` -> `UP`) and every held
    /// button (`down = false`). Must be called before dropping video focus, Reverse
    /// preemption, CarPlay handoff, or session disconnect!
    pub fn release_all_inputs(&mut self, timestamp_us: u64) -> Vec<AaInputReport> {
        let mut out = Vec::new();
        while !self.active_pointers.is_empty() {
            let idx = self.active_pointers.len() - 1;
            let snapshot: Vec<TouchPointer> =
                self.active_pointers.iter().map(|(_, p)| *p).collect();
            let is_last = self.active_pointers.len() == 1;
            self.active_pointers.remove(idx);
            out.push(AaInputReport::Touch {
                timestamp_us,
                action: if is_last {
                    TOUCH_ACTION_UP
                } else {
                    TOUCH_ACTION_POINTER_UP
                },
                action_index: idx as u32,
                pointers: snapshot,
            });
        }
        let keys: Vec<u32> = self.held_keycodes.iter().copied().collect();
        self.held_keycodes.clear();
        for kc in keys {
            out.push(AaInputReport::Key {
                timestamp_us,
                keycode: kc,
                down: false,
            });
        }
        out
    }
}
