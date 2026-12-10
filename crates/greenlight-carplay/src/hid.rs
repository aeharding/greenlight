//! Clean-room Apple CarPlay HID Descriptors, `PrimaryInputDevice`, `HidSetInputMode`,
//! and Mixed Touch + Commander Knob Focus Arbitration (Issue #12).
//!
//! Written strictly from the USB HID 1.11 Usage Tables and Apple CarPlay HID specifications
//! with zero third-party code. Provides:
//! - Verified byte-aligned USB HID report descriptors for the Mazda Commander knob
//!   (`MazdaFull` with `±127` pointer + `Wheel` `0x38`, and `AppleSpecDial` with zero-deadzone
//!   `±1` D-pad + `Dial` `0x37`).
//! - A real USB HID 1.11 item validator (`validate_hid_descriptor_byte_aligned`) that checks
//!   collection nesting and exact byte alignment of input reports.
//! - `PrimaryInputDevice` (`TouchScreen = 1`, `Touchpad = 2`, `Knob = 3`) and `HidInputMode`
//!   (`Default = 0..DialPad = 4`) matching AirPlay `/info` and `/command hidSetInputMode`.
//! - `MixedInputFocusTracker`: unifies held Commander button/D-pad state, prevents `X/Y`
//!   axes from fighting `Wheel`/`Dial` detents, handles Touch ↔ Knob focus handoff, and
//!   emits clean neutral release reports (`K 0 0 0 0 0 0`) on Reverse / screen switch / disconnect.

use mzd_protocol::CarKey;
use serde::{Deserialize, Serialize};
use std::fmt;

/// AirPlay `/info` `displays[].primaryInputDevice` value.
///
/// Mazda Gen-1 mounts its 7" LVDS display 32 inches from the driver with the center-console
/// Commander knob as the primary driving control; advertising [`PrimaryInputDevice::Knob`]
/// (`3`) alongside `DisplayFeature::KNOBS | HIGHFI_TOUCH` prevents iOS UIKit Focus Engine
/// from aggressively hiding the knob focus ring after Map widget transitions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[repr(u8)]
pub enum PrimaryInputDevice {
    TouchScreen = 1,
    Touchpad = 2,
    #[default]
    Knob = 3,
}

impl PrimaryInputDevice {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::TouchScreen),
            2 => Some(Self::Touchpad),
            3 => Some(Self::Knob),
            _ => None,
        }
    }
}

/// AirPlay `/command hidSetInputMode` input-mode hint sent by iPhone to a HID device UUID.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
#[repr(u8)]
pub enum HidInputMode {
    #[default]
    Default = 0,
    Character = 1,
    Scrolling = 2,
    ScrollingWithCharacters = 3,
    DialPad = 4,
}

impl HidInputMode {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Default),
            1 => Some(Self::Character),
            2 => Some(Self::Scrolling),
            3 => Some(Self::ScrollingWithCharacters),
            4 => Some(Self::DialPad),
            _ => None,
        }
    }
}

/// Selects the USB HID report descriptor layout advertised for the Mazda Commander knob.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CommanderKnobProfile {
    /// Compatible with existing 4-byte `K` reports: `Button1 + AC Home + AC Back` (3b + 5b pad),
    /// `Pointer { X, Y }` (`-127..=127` absolute), `Wheel` (`0x38`, `-127..=127` relative).
    #[default]
    MazdaFull,
    /// Apple CarPlay Rotary Knob canonical descriptor: `Button1 + AC Home + AC Back` (3b + 5b pad),
    /// zero-deadzone discrete `Pointer { X, Y }` (`-1..=1` absolute), `Dial` (`0x37`, `-127..=127` relative).
    AppleSpecDial,
}

impl CommanderKnobProfile {
    /// Returns the full deflection magnitude for D-pad nudge axes (`±127` or `±1`).
    pub const fn dpad_deflection(self) -> i8 {
        match self {
            Self::MazdaFull => 127,
            Self::AppleSpecDial => 1,
        }
    }

    /// Returns the clean-room, byte-aligned 70-byte USB HID 1.11 report descriptor.
    pub const fn hid_descriptor(self) -> [u8; 70] {
        let (dpad_min, dpad_max, rotary_usage): (u8, u8, u8) = match self {
            // Logical Min -127 (0x81), Max +127 (0x7F), Usage Wheel (0x38)
            Self::MazdaFull => (0x81, 0x7F, 0x38),
            // Logical Min -1 (0xFF), Max +1 (0x01), Usage Dial (0x37)
            Self::AppleSpecDial => (0xFF, 0x01, 0x37),
        };
        [
            0x05,
            0x01, // Usage Page (Generic Desktop)
            0x09,
            0x08, // Usage (Multi-axis Controller)
            0xA1,
            0x01, // Collection (Application)
            // Byte 0, bit 0: Primary Select / Commander Push
            0x05,
            0x09, //   Usage Page (Button)
            0x09,
            0x01, //   Usage (Button 1)
            0x15,
            0x00, //   Logical Minimum (0)
            0x25,
            0x01, //   Logical Maximum (1)
            0x75,
            0x01, //   Report Size (1)
            0x95,
            0x01, //   Report Count (1)
            0x81,
            0x02, //   Input (Data, Variable, Absolute)
            // Byte 0, bits 1..2: Consumer AC Home (0x0223) & AC Back (0x0224)
            0x05,
            0x0C, //   Usage Page (Consumer)
            0x0A,
            0x23,
            0x02, // Usage (AC Home)
            0x0A,
            0x24,
            0x02, // Usage (AC Back)
            0x95,
            0x02, //   Report Count (2)
            0x81,
            0x02, //   Input (Data, Variable, Absolute)
            // Byte 0, bits 3..7: 5-bit constant padding to byte boundary
            0x95,
            0x05, //   Report Count (5)
            0x81,
            0x01, //   Input (Constant)
            // Bytes 1..2: 4-way Commander nudge (X, Y)
            0x05,
            0x01, //   Usage Page (Generic Desktop)
            0x09,
            0x01, //   Usage (Pointer)
            0xA1,
            0x00, //   Collection (Physical)
            0x09,
            0x30, //     Usage (X)
            0x09,
            0x31, //     Usage (Y)
            0x15,
            dpad_min, // Logical Minimum
            0x25,
            dpad_max, // Logical Maximum
            0x75,
            0x08, //     Report Size (8)
            0x95,
            0x02, //     Report Count (2)
            0x81,
            0x02, //     Input (Data, Variable, Absolute)
            0xC0, //         End Collection (Physical)
            // Byte 3: Rotary encoder detent (Relative)
            0x09,
            rotary_usage, // Usage (Wheel 0x38 or Dial 0x37)
            0x15,
            0x81, //   Logical Minimum (-127)
            0x25,
            0x7F, //   Logical Maximum (127)
            0x75,
            0x08, //   Report Size (8)
            0x95,
            0x01, //   Report Count (1)
            0x81,
            0x06, //   Input (Data, Variable, Relative)
            0xC0, //       End Collection (Application)
        ]
    }
}

/// Errors found while validating a USB HID 1.11 report descriptor.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HidDescriptorError {
    Empty,
    TruncatedItem { offset: usize },
    UnbalancedCollection { open_depth: usize },
    UnexpectedEndCollection { offset: usize },
    NotByteAligned { total_input_bits: usize },
    ZeroInputBits,
    UnsupportedItem { offset: usize, tag: u8 },
}

impl fmt::Display for HidDescriptorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => f.write_str("HID descriptor is empty"),
            Self::TruncatedItem { offset } => {
                write!(f, "truncated USB HID item at offset {offset}")
            }
            Self::UnbalancedCollection { open_depth } => {
                write!(
                    f,
                    "unbalanced USB HID Collection depth ({open_depth} still open)"
                )
            }
            Self::UnexpectedEndCollection { offset } => {
                write!(f, "unexpected End Collection at offset {offset}")
            }
            Self::NotByteAligned { total_input_bits } => {
                write!(
                    f,
                    "HID input report size ({total_input_bits} bits) is not byte-aligned"
                )
            }
            Self::ZeroInputBits => f.write_str("HID descriptor declares 0 input bits"),
            Self::UnsupportedItem { offset, tag } => write!(
                f,
                "unsupported HID global item tag {tag:#04x} at offset {offset} (single-report descriptors only)"
            ),
        }
    }
}

impl std::error::Error for HidDescriptorError {}

/// Parses USB HID 1.11 short items for single-report CarPlay descriptors to verify balanced
/// `Collection`/`End Collection` nesting and exact byte alignment of all declared `Input` fields,
/// returning the input report byte length.
pub fn validate_hid_descriptor_byte_aligned(desc: &[u8]) -> Result<usize, HidDescriptorError> {
    if desc.is_empty() {
        return Err(HidDescriptorError::Empty);
    }
    let mut off = 0usize;
    let mut report_size: usize = 0;
    let mut report_count: usize = 0;
    let mut total_input_bits: usize = 0;
    let mut depth: usize = 0;

    while off < desc.len() {
        let prefix = desc[off];
        if prefix == 0xFE {
            // Long item: [0xFE, bDataSize, bLongItemTag, data...]
            if off + 3 > desc.len() {
                return Err(HidDescriptorError::TruncatedItem { offset: off });
            }
            let data_len = usize::from(desc[off + 1]);
            let next = off + 3 + data_len;
            if next > desc.len() {
                return Err(HidDescriptorError::TruncatedItem { offset: off });
            }
            off = next;
            continue;
        }

        let size_code = prefix & 0x03;
        let data_len: usize = match size_code {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 4,
            _ => unreachable!(),
        };
        if off + 1 + data_len > desc.len() {
            return Err(HidDescriptorError::TruncatedItem { offset: off });
        }
        let item_type = (prefix >> 2) & 0x03; // 0=Main, 1=Global, 2=Local
        let tag = (prefix >> 4) & 0x0F;
        let val: usize = match data_len {
            0 => 0,
            1 => usize::from(desc[off + 1]),
            2 => usize::from(u16::from_le_bytes([desc[off + 1], desc[off + 2]])),
            4 => u32::from_le_bytes([desc[off + 1], desc[off + 2], desc[off + 3], desc[off + 4]])
                as usize,
            _ => unreachable!(),
        };

        match (item_type, tag) {
            (0, 0x0A) => depth += 1, // Collection
            (0, 0x0C) => {
                if depth == 0 {
                    return Err(HidDescriptorError::UnexpectedEndCollection { offset: off });
                }
                depth -= 1;
            }
            (0, 0x08) => {
                // Input item
                total_input_bits =
                    total_input_bits.saturating_add(report_size.saturating_mul(report_count));
            }
            (1, 0x07) => report_size = val,  // Report Size
            (1, 0x09) => report_count = val, // Report Count
            (1, 0x08) | (1, 0x0A) | (1, 0x0B) => {
                // Report ID / Push / Pop require multi-report state tracking; reject explicitly.
                return Err(HidDescriptorError::UnsupportedItem {
                    offset: off,
                    tag: prefix,
                });
            }
            _ => {}
        }

        off += 1 + data_len;
    }

    if depth != 0 {
        return Err(HidDescriptorError::UnbalancedCollection { open_depth: depth });
    }
    if total_input_bits == 0 {
        return Err(HidDescriptorError::ZeroInputBits);
    }
    if (total_input_bits & 7) != 0 {
        return Err(HidDescriptorError::NotByteAligned { total_input_bits });
    }
    Ok(total_input_bits / 8)
}

/// 4-byte Commander Knob HID input report matching [`CommanderKnobProfile`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommanderHidReport {
    pub select: bool,
    pub home: bool,
    pub back: bool,
    pub dpad_x: i8,
    pub dpad_y: i8,
    pub rotary: i8,
}

impl CommanderHidReport {
    pub const fn neutral() -> Self {
        Self {
            select: false,
            home: false,
            back: false,
            dpad_x: 0,
            dpad_y: 0,
            rotary: 0,
        }
    }

    pub const fn is_neutral(self) -> bool {
        !self.select
            && !self.home
            && !self.back
            && self.dpad_x == 0
            && self.dpad_y == 0
            && self.rotary == 0
    }

    /// Encodes the 4-byte USB HID input report `[buttons, x, y, rotary]`.
    pub const fn to_bytes(self) -> [u8; 4] {
        let buttons = (self.select as u8) | ((self.home as u8) << 1) | ((self.back as u8) << 2);
        [
            buttons,
            self.dpad_x as u8,
            self.dpad_y as u8,
            self.rotary as u8,
        ]
    }

    /// Formats the legacy `127.0.0.1:49876` UDP HID bridge line:
    /// `K <sel:0|1> <back:0|1> <home:0|1> <dx:i8> <dy:i8> <wheel:i8>`.
    pub fn to_legacy_udp_line(self) -> String {
        format!(
            "K {} {} {} {} {} {}",
            u8::from(self.select),
            u8::from(self.back),
            u8::from(self.home),
            self.dpad_x,
            self.dpad_y,
            self.rotary
        )
    }
}

/// Which physical input device most recently drove CarPlay UI focus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum ActiveInputSource {
    #[default]
    Knob,
    Touch,
}

/// Unified mixed Touch + Commander Knob HID state tracker (Issue #12).
///
/// Guarantees:
/// - Full held button & 4-way D-pad state (`±127` for `MazdaFull` or `±1` for `AppleSpecDial`)
///   is preserved across both rotary detents and button edges (eliminating the VIP fast-path bug).
/// - Rotary ticks never fight a non-zero `X`/`Y` nudge axis (zeros stale D-pad if rotating).
/// - Tracks iPhone `hidSetInputMode` transitions and Touch ↔ Knob focus handoffs.
/// - `reset_held_state()` emits a clean neutral `K 0 0 0 0 0 0` release report on Reverse /
///   view switch / CarPlay disconnect so keys never stick.
#[derive(Debug, Clone)]
pub struct MixedInputFocusTracker {
    profile: CommanderKnobProfile,
    primary_input: PrimaryInputDevice,
    active_source: ActiveInputSource,
    knob_input_mode: HidInputMode,
    select_held: bool,
    home_held: bool,
    back_held: bool,
    left_held: bool,
    right_held: bool,
    up_held: bool,
    down_held: bool,
    dpad_x: i8,
    dpad_y: i8,
    touch_down: bool,
    last_touch_up_ms: Option<u64>,
}

impl Default for MixedInputFocusTracker {
    fn default() -> Self {
        Self::new(CommanderKnobProfile::MazdaFull, PrimaryInputDevice::Knob)
    }
}

impl MixedInputFocusTracker {
    pub fn new(profile: CommanderKnobProfile, primary_input: PrimaryInputDevice) -> Self {
        Self {
            profile,
            primary_input,
            active_source: ActiveInputSource::Knob,
            knob_input_mode: HidInputMode::Default,
            select_held: false,
            home_held: false,
            back_held: false,
            left_held: false,
            right_held: false,
            up_held: false,
            down_held: false,
            dpad_x: 0,
            dpad_y: 0,
            touch_down: false,
            last_touch_up_ms: None,
        }
    }

    pub fn profile(&self) -> CommanderKnobProfile {
        self.profile
    }

    pub fn primary_input(&self) -> PrimaryInputDevice {
        self.primary_input
    }

    pub fn active_source(&self) -> ActiveInputSource {
        self.active_source
    }

    pub fn knob_input_mode(&self) -> HidInputMode {
        self.knob_input_mode
    }

    pub fn touch_down(&self) -> bool {
        self.touch_down
    }

    pub fn has_held_commander_state(&self) -> bool {
        self.select_held || self.home_held || self.back_held || self.dpad_x != 0 || self.dpad_y != 0
    }

    /// Updates the knob's active iOS input mode from AirPlay `/command hidSetInputMode`.
    pub fn on_hid_set_input_mode(&mut self, mode: HidInputMode) {
        self.knob_input_mode = mode;
    }

    /// Records touchscreen down/up state for mixed Touch ↔ Knob focus tracking.
    pub fn on_touch(&mut self, down: bool, now_ms: u64) {
        self.touch_down = down;
        self.active_source = ActiveInputSource::Touch;
        if !down {
            self.last_touch_up_ms = Some(now_ms);
        }
    }

    /// Handles a Commander push/back/home/4-way-D-pad key edge while inside CarPlay.
    /// Returns `Some(report)` only when the serialized HID state actually changed.
    pub fn on_commander_key(&mut self, key: CarKey, pressed: bool) -> Option<CommanderHidReport> {
        let defl = self.profile.dpad_deflection();
        let prev = self.snapshot_report(0);

        match key {
            CarKey::CommanderPush => self.select_held = pressed,
            CarKey::Back => self.back_held = pressed,
            CarKey::Home => self.home_held = pressed,
            CarKey::CommanderLeft => {
                self.left_held = pressed;
                self.recompute_dpad(defl);
            }
            CarKey::CommanderRight => {
                self.right_held = pressed;
                self.recompute_dpad(defl);
            }
            CarKey::CommanderUp => {
                self.up_held = pressed;
                self.recompute_dpad(defl);
            }
            CarKey::CommanderDown => {
                self.down_held = pressed;
                self.recompute_dpad(defl);
            }
            _ => return None,
        }

        self.active_source = ActiveInputSource::Knob;
        let next = self.snapshot_report(0);
        if next == prev { None } else { Some(next) }
    }

    fn recompute_dpad(&mut self, defl: i8) {
        self.dpad_x = match (self.left_held, self.right_held) {
            (true, false) => -defl,
            (false, true) => defl,
            _ => 0,
        };
        self.dpad_y = match (self.up_held, self.down_held) {
            (true, false) => -defl,
            (false, true) => defl,
            _ => 0,
        };
    }

    /// Emits 1-detent-per-report relative rotary HID reports (clamped to `±8` per burst)
    /// while preserving held buttons and ensuring `dpad_x == 0 && dpad_y == 0` so pointer
    /// nudge axes never fight rotary focus traversal on the CarPlay Map widget.
    pub fn on_commander_rotate(&mut self, delta: i8) -> Vec<CommanderHidReport> {
        if delta == 0 {
            return Vec::new();
        }
        self.active_source = ActiveInputSource::Knob;
        // Clear any stale D-pad deflection when explicitly rotating the knob.
        self.left_held = false;
        self.right_held = false;
        self.up_held = false;
        self.down_held = false;
        self.dpad_x = 0;
        self.dpad_y = 0;

        let step = delta.signum();
        let count = (i32::from(delta)).abs().min(8) as usize;
        let report = self.snapshot_report(step);
        vec![report; count]
    }

    /// Releases all held Commander & touch state (call on Reverse, view switch, or CarPlay
    /// disconnect). Returns `Some(CommanderHidReport::neutral())` if any Commander button or
    /// D-pad axis was held.
    pub fn reset_held_state(&mut self) -> Option<CommanderHidReport> {
        self.touch_down = false;
        if !self.has_held_commander_state() {
            return None;
        }
        self.select_held = false;
        self.home_held = false;
        self.back_held = false;
        self.left_held = false;
        self.right_held = false;
        self.up_held = false;
        self.down_held = false;
        self.dpad_x = 0;
        self.dpad_y = 0;
        Some(CommanderHidReport::neutral())
    }

    /// Returns `true` if a touch lift occurred within `window_ms` (useful for telemetry/diagnostics).
    pub fn recently_touched(&self, now_ms: u64, window_ms: u64) -> bool {
        self.touch_down
            || self
                .last_touch_up_ms
                .is_some_and(|t| now_ms.saturating_sub(t) <= window_ms)
    }

    fn snapshot_report(&self, rotary: i8) -> CommanderHidReport {
        CommanderHidReport {
            select: self.select_held,
            home: self.home_held,
            back: self.back_held,
            dpad_x: self.dpad_x,
            dpad_y: self.dpad_y,
            rotary,
        }
    }
}
