//! Renesas VIP MCU SPI Protocol (`ecspi2` / `/dev/spidev1.0`, 4 MHz, Mode 3)
//!
//! Byte-exact wire protocol extracted from Mazda Connect Gen-1 `/jci/vim/vim_app`
//! (`SPI_Init`, `SPI_Transfer`, `IUC_SPI_ReTransmission`, `vimapp_HBProcessMsg`,
//! `GPIOMON_ProcessEvent`, `gpioapp_ReadHandler`):
//! - Device: `/dev/spidev1.0` (`ecspi2 @ 0x0200c000`)
//! - Speed: `4_000_000 Hz`, Mode: `SPI_MODE_3` (CPOL=1, CPHA=1), 8 bits/word, `cs_change=1`
//! - Fixed 20-byte full-duplex transfer, paced 1:1 by **falling edge** on `GPIO2_IO10` (GPIO 42)
//! - Data frame: `[id_lo, id_hi, len, payload[0..len], 0..., sum(frame[0..19]) & 0xff]`
//! - Control frames (no checksum in byte 19):
//!   - IDLE: `[0x00, 0x00, 0..]`
//!   - ACK:  `[0xc1, 0x03, 0..]`
//!   - NACK: `[0xc2, 0x03, 0..]`

use crate::tuner;
use greenlight_hal::{
    CameraEvent, CarEvent, CarKey, IgnitionState, InputEvent, MAX_PLAUSIBLE_BATTERY_MV,
    PowerEvent, ReverseSource, RotaryId, ShutdownReason, TunerBand, TunerEvent, VehicleEvent,
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

pub const VIP_SPI_DEV: &str = "/dev/spidev1.0";
pub const VIP_SPI_SPEED_HZ: u32 = 4_000_000;
pub const VIP_SPI_MODE: u8 = 3; // CPOL=1 | CPHA=1
pub const VIP_IRQ_GPIO: u32 = 42; // GPIO2_IO10 (falling-edge)
pub const HW_WDI_GPIO: u32 = 84; // GPIO3_IO20 (DO_WDI: pulse 1 -> 300us -> 0 every 500ms!)
pub const HW_WDI_DISABLE_GPIO: u32 = 87; // GPIO3_IO23 (DO_WDI_DISABLE)
pub const HW_REVERSE_GPIO: u32 = 43; // GPIO2_IO11 (DI_VIP_SHIFTR: raw active-HIGH on Linux 7; stock 3.0.35 sysfs inverted via active_low=1)
pub const HW_RS485_BUF_EN_GPIO: u32 = 102; // GPIO4_IO06 (DO_RS485_BUF_EN: out lo = RS-485 RX enable, verified in /tmp/dbg/gpio)
pub const HW_ACC_SENSE_GPIO: u32 = 106; // GPIO4_IO10 (DI_ACC_SENSE: raw active-LOW: 0=ACC ON, 1=ACC OFF)
pub const VIP_FRAME_LEN: usize = 20;

// ── Special 20-byte control frames (byte 19 is 0x00, NOT checksummed) ────────
pub const FRAME_IDLE: [u8; VIP_FRAME_LEN] = [0u8; VIP_FRAME_LEN];
pub const FRAME_ACK: [u8; VIP_FRAME_LEN] = [
    0xc1, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];
pub const FRAME_NACK: [u8; VIP_FRAME_LEN] = [
    0xc2, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

// ── MsgIDs (10-bit on RX, LE u16 on wire) ────────────────────────────────────
pub const MSG_SYS_HELLO: u16 = 0x0002;
pub const MSG_HB_RESP: u16 = 0x0030; // i.MX6 -> VIP (len 0)
pub const MSG_HB_REQ: u16 = 0x0031; // VIP -> i.MX6
pub const MSG_VIP_SELF_RESET: u16 = 0x0037;

// i.MX6 -> VIP GPIO / Power messages (1-byte ASCII '0'=0x30 / '1'=0x31 payload!)
pub const MSG_POWER_HOLD: u16 = 0x0043;
pub const MSG_EMERGENCY: u16 = 0x0048;
pub const MSG_MIC_PWR_EN: u16 = 0x004a;
pub const MSG_CAM_PWR_EN: u16 = 0x004b;
pub const MSG_MAP_NORMAL_MODE: u16 = 0x0050;
pub const MSG_MAP_POWERDOWN_READY: u16 = 0x0051;
pub const MSG_SPI_COMM_READY: u16 = 0x0160; // i.MX6 -> VIP (len 0, vim_app::iuc_sendSPICommReady)
pub const MSG_MAP_BOOT_FAIL: u16 = 0x020a;

// VIP -> i.MX6 Power / ATOD / Input / Vehicle messages (binary payload)
pub const MSG_SYS_POWER_STATE: u16 = 0x0041; // [02, 00] = ACC off / standby
pub const MSG_POWER_MODE: u16 = 0x0044; // [02, 00] = ACC off
/// Verified ATOD / Battery Monitor response 1 (`vim_app::iuc_Rx_Process_Request @ 0xda88, 0x1bdbc`).
pub const MSG_ATOD_RESPONSE_1: u16 = 0x0081;
/// Verified ATOD / Battery Monitor response 2 (`vim_app::iuc_Rx_Process_Request @ 0xda94, 0x1bdbc`).
pub const MSG_ATOD_RESPONSE_2: u16 = 0x0083;
pub const MSG_VOLUME_ROTARY_CW: u16 = 0x0084; // Encoder 1 CW (Volume Knob)
pub const MSG_VOLUME_ROTARY_CCW: u16 = 0x0085; // Encoder 1 CCW (Volume Knob)
pub const MSG_COMMANDER_ROTARY_CW: u16 = 0x0086; // Encoder 2 CW (Commander Knob — verified live!)
pub const MSG_COMMANDER_ROTARY_CCW: u16 = 0x0087; // Encoder 2 CCW (Commander Knob — verified live!)
pub const MSG_ALL_BUTTONS_RELEASED: u16 = 0x008a; // vim_app keyapp_MsgHandler release
pub const MSG_GPIO_STATUS: u16 = 0x00c0;
pub const MSG_CAN_DAY_MODE: u16 = 0x00e0;
pub const MSG_SAFE_SHUTDOWN: u16 = 0x00e1; // len 0 (also triggered by VIP on battery voltage OOB)
pub const MSG_CAN_IGNITION: u16 = 0x00e2;
/// Verified VBS Wheel Speed (`vim_app::iuc_Rx_Process_Request @ 0xdc34 -> iuc_SendWSMsg`).
pub const MSG_WHEEL_SPEED: u16 = 0x0100;
/// Verified VBS Yaw Rate (`vim_app::iuc_Rx_Process_Request @ 0xdc50/0xdef0 -> iuc_SendYRMsg`).
pub const MSG_YAW_RATE: u16 = 0x0116;
/// Verified VBS Lamp Control Status / Reverse Lamp (`vim_app @ 0xdc70 -> iuc_SendRvrseLmpMsg`, byte `[1]`).
pub const MSG_REVERSE_LAMP: u16 = 0x0118;
/// Verified VBS Engine Info 1 / Slope (`vim_app @ 0xdce0/0xdf04 -> iuc_SendEIMsg`).
pub const MSG_ENGINE_INFO_1: u16 = 0x011e;
/// Verified VBS Ready (`vim_app @ 0xdd00`, `"VBS Ready Received" @ 0x1be18`).
pub const MSG_VBS_READY: u16 = 0x0144;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VipMessage {
    pub msg_id: u16,
    pub payload: Vec<u8>,
}

impl VipMessage {
    pub fn empty(msg_id: u16) -> Self {
        Self {
            msg_id,
            payload: Vec::new(),
        }
    }

    pub fn ascii_bool(msg_id: u16, on: bool) -> Self {
        Self {
            msg_id,
            payload: vec![if on { b'1' } else { b'0' }],
        }
    }

    pub fn encode(&self) -> [u8; VIP_FRAME_LEN] {
        let mut frame = [0u8; VIP_FRAME_LEN];
        let id = self.msg_id.to_le_bytes();
        frame[0] = id[0];
        frame[1] = id[1];
        let len = self.payload.len().min(16);
        frame[2] = len as u8;
        frame[3..3 + len].copy_from_slice(&self.payload[..len]);
        frame[19] = checksum(&frame[..19]);
        frame
    }
}

pub fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RxFrame {
    Idle,
    Ack,
    Nack,
    Data(VipMessage),
    BadChecksum { raw: [u8; VIP_FRAME_LEN] },
}

pub fn decode_rx(raw: &[u8; VIP_FRAME_LEN]) -> RxFrame {
    if raw[0] == 0x00 && raw[1] == 0x00 {
        return RxFrame::Idle;
    }
    if raw[0] == 0xc1 && raw[1] == 0x03 {
        return RxFrame::Ack;
    }
    if raw[0] == 0xc2 && raw[1] == 0x03 {
        return RxFrame::Nack;
    }
    let expected = checksum(&raw[..19]);
    if raw[19] != expected {
        return RxFrame::BadChecksum { raw: *raw };
    }
    let msg_id = u16::from_le_bytes([raw[0], raw[1]]) & 0x03ff;
    let len = (raw[2] as usize).min(16);
    RxFrame::Data(VipMessage {
        msg_id,
        payload: raw[3..3 + len].to_vec(),
    })
}

/// Byte order of a 16-bit raw ADC sample inside a VIP SPI ATOD payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AtodByteOrder {
    LittleEndian,
    BigEndian,
}

/// Width and endianness of a raw ADC sample inside a VIP SPI ATOD payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AtodSampleWidth {
    U8,
    U16(AtodByteOrder),
}

impl AtodSampleWidth {
    pub const fn byte_len(self) -> usize {
        match self {
            Self::U8 => 1,
            Self::U16(_) => 2,
        }
    }
}

/// Raw VIP ATOD / Battery Monitor response (`0x0081` or `0x0083`).
///
/// Verified in stock Mazda v74 `/jci/vim/vim_app::iuc_Rx_Process_Request @ 0xda84..0xdaf8`
/// (`"ATOD or Batt Monitor response received." @ 0x1bdbc`). Stock `vim_app` forwards raw bytes
/// verbatim over IPC without scaling; ADC-count-to-mV conversion therefore requires an explicit
/// bench-verified [`AtodCalibration`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AtodSample {
    pub msg_id: u16,
    pub payload: [u8; 16],
    pub len: u8,
}

/// Decoded Layer-1 VIP ATOD telemetry sample (preserving raw ADC count and optional calibrated mV).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AtodReading {
    pub msg_id: u16,
    pub raw_adc: u16,
    pub voltage_mv: Option<u32>,
}

/// Explicit linear calibration converting a Mazda Gen-1 VIP ATOD (`0x0081`/`0x0083`) raw ADC
/// count to battery millivolts using exact rounded integer arithmetic:
/// `mv = offset_mv + (raw_counts * numerator_mv + denominator / 2) / denominator`.
///
/// When constructed via [`AtodCalibration::from_two_points`], `numerator_mv` equals
/// `scale_uv_per_lsb` and `denominator == 1_000`.
///
/// Intentionally omits `Default` so unverified scaling constants can never silently ship.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AtodCalibration {
    /// Target VIP SPI MsgID carrying the battery rail sample (`0x0081` or `0x0083`).
    pub msg_id: u16,
    /// Byte offset of the raw ADC count inside the ATOD payload (`0..=15` for U8, `0..=14` for U16).
    pub byte_offset: usize,
    /// Sample width and byte order (`U8`, `U16(LittleEndian)`, or `U16(BigEndian)`).
    pub width: AtodSampleWidth,
    /// Numerator in millivolts per `denominator` counts (`> 0`).
    /// For two-point DPS-150 calibrations (`denominator = 1_000`), this is microvolts per LSB.
    pub numerator_mv: u32,
    /// Scaling denominator (`> 0`; `1_000` for microvolts-per-LSB).
    pub denominator: u32,
    /// Signed millivolt intercept offset (e.g. series protection diode drop).
    pub offset_mv: i32,
    /// Minimum plausible battery voltage in mV (e.g. `0` or `5_000`).
    pub min_valid_mv: u32,
    /// Maximum plausible battery voltage in mV (hard-capped at [`MAX_PLAUSIBLE_BATTERY_MV`]).
    pub max_valid_mv: u32,
}

impl AtodCalibration {
    /// Derive a linear calibration from two DPS-150 bench reference points
    /// (e.g. `(raw_at_11_5v, 11_500)` and `(raw_at_14_2v, 14_200)`).
    pub fn from_two_points(
        msg_id: u16,
        byte_offset: usize,
        width: AtodSampleWidth,
        raw_low: u16,
        mv_low: u32,
        raw_high: u16,
        mv_high: u32,
    ) -> Result<Self, String> {
        if !matches!(msg_id, MSG_ATOD_RESPONSE_1 | MSG_ATOD_RESPONSE_2) {
            return Err(format!(
                "unsupported VIP ATOD msg_id 0x{msg_id:04x} (expected 0x0081 or 0x0083)"
            ));
        }
        if byte_offset.checked_add(width.byte_len()).is_none_or(|end| end > 16) {
            return Err(format!(
                "byte_offset ({byte_offset}) with width {width:?} exceeds 16-byte VIP ATOD payload"
            ));
        }
        if matches!(width, AtodSampleWidth::U8) && raw_high > u16::from(u8::MAX) {
            return Err(format!(
                "raw_high ({raw_high}) exceeds 8-bit sample range (0..=255) for AtodSampleWidth::U8"
            ));
        }
        if raw_high <= raw_low {
            return Err("raw_high must be strictly greater than raw_low".to_string());
        }
        if mv_high <= mv_low {
            return Err("mv_high must be strictly greater than mv_low".to_string());
        }
        if mv_high > MAX_PLAUSIBLE_BATTERY_MV {
            return Err(format!(
                "mv_high ({mv_high} mV) exceeds plausible automotive maximum ({MAX_PLAUSIBLE_BATTERY_MV} mV)"
            ));
        }

        let d_raw = i64::from(raw_high) - i64::from(raw_low);
        let d_uv = (i64::from(mv_high) - i64::from(mv_low)) * 1_000;
        let scale_uv = (d_uv + d_raw / 2) / d_raw; // rounded integer uV/LSB
        if scale_uv <= 0 {
            return Err("computed scale_uv_per_lsb must be > 0".to_string());
        }
        let offset_mv = i64::from(mv_low) - (i64::from(raw_low) * scale_uv + 500) / 1_000;

        let numerator_mv = u32::try_from(scale_uv)
            .map_err(|_| "computed scale_uv_per_lsb out of range".to_string())?;
        let offset_mv = i32::try_from(offset_mv)
            .map_err(|_| "computed offset_mv out of range".to_string())?;

        Ok(Self {
            msg_id,
            byte_offset,
            width,
            numerator_mv,
            denominator: 1_000,
            offset_mv,
            min_valid_mv: 0,
            max_valid_mv: MAX_PLAUSIBLE_BATTERY_MV,
        })
    }

    /// True if this calibration has valid MsgID, payload bounds, positive scale, and valid mV range.
    pub fn is_valid(&self) -> bool {
        matches!(self.msg_id, MSG_ATOD_RESPONSE_1 | MSG_ATOD_RESPONSE_2)
            && self
                .byte_offset
                .checked_add(self.width.byte_len())
                .is_some_and(|end| end <= 16)
            && self.numerator_mv > 0
            && self.denominator > 0
            && self.min_valid_mv <= self.max_valid_mv
            && self.min_valid_mv <= MAX_PLAUSIBLE_BATTERY_MV
    }

    /// Convert a raw ADC sample to millivolts if parameters are valid and the result falls within
    /// `[min_valid_mv, min(max_valid_mv, MAX_PLAUSIBLE_BATTERY_MV)]`.
    /// Fail-closed: returns `None` on zero scale/denominator, out-of-range U8 raw values, or
    /// pegged/faulted ADC readings (e.g. `0xFFFF` > `20_000 mV` or `< 0 mV`).
    pub fn raw_to_mv(&self, raw: u16) -> Option<u32> {
        if !self.is_valid() {
            return None;
        }
        if matches!(self.width, AtodSampleWidth::U8) && raw > u16::from(u8::MAX) {
            return None;
        }
        let denom = i64::from(self.denominator);
        let prod = i64::from(raw).checked_mul(i64::from(self.numerator_mv))?;
        let scaled = prod.checked_add(denom / 2)? / denom;
        let mv = scaled.checked_add(i64::from(self.offset_mv))?;
        let upper = i64::from(self.max_valid_mv.min(MAX_PLAUSIBLE_BATTERY_MV));
        if mv < i64::from(self.min_valid_mv) || mv > upper {
            return None;
        }
        u32::try_from(mv).ok()
    }
}

impl AtodSample {
    /// Decode a raw `0x0081` or `0x0083` VIP frame into an [`AtodSample`] (rejects empty payloads).
    pub fn from_vip_message(msg: &VipMessage) -> Option<Self> {
        if !matches!(msg.msg_id, MSG_ATOD_RESPONSE_1 | MSG_ATOD_RESPONSE_2) {
            return None;
        }
        if msg.payload.is_empty() {
            return None;
        }
        let len = msg.payload.len().min(16);
        let mut payload = [0u8; 16];
        payload[..len].copy_from_slice(&msg.payload[..len]);
        Some(Self {
            msg_id: msg.msg_id,
            payload,
            len: len as u8,
        })
    }

    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..self.len as usize]
    }

    /// Extract a 16-bit raw ADC count at `byte_offset`, returning `None` if out of bounds.
    pub fn raw_u16(&self, byte_offset: usize, big_endian: bool) -> Option<u16> {
        let width = if big_endian {
            AtodSampleWidth::U16(AtodByteOrder::BigEndian)
        } else {
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian)
        };
        self.raw_value(byte_offset, width)
    }

    /// Extract an 8-bit or 16-bit raw ADC count at `byte_offset`, returning `None` if out of bounds.
    pub fn raw_value(&self, byte_offset: usize, width: AtodSampleWidth) -> Option<u16> {
        let bytes = self.payload_bytes();
        match width {
            AtodSampleWidth::U8 => bytes.get(byte_offset).copied().map(u16::from),
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian) => {
                let end = byte_offset.checked_add(2)?;
                if end > bytes.len() {
                    return None;
                }
                Some(u16::from_le_bytes([bytes[byte_offset], bytes[byte_offset + 1]]))
            }
            AtodSampleWidth::U16(AtodByteOrder::BigEndian) => {
                let end = byte_offset.checked_add(2)?;
                if end > bytes.len() {
                    return None;
                }
                Some(u16::from_be_bytes([bytes[byte_offset], bytes[byte_offset + 1]]))
            }
        }
    }

    /// Convert this raw ATOD sample to battery millivolts using a bench-verified [`AtodCalibration`].
    /// Fail-closed: returns `None` on mismatched `msg_id`, invalid calibration parameters,
    /// out-of-bounds offset, or readings outside `[min_valid_mv, min(max_valid_mv, 20_000)]`.
    pub fn to_millivolts(&self, cal: &AtodCalibration) -> Option<u32> {
        if self.msg_id != cal.msg_id || !cal.is_valid() {
            return None;
        }
        let raw = self.raw_value(cal.byte_offset, cal.width)?;
        cal.raw_to_mv(raw)
    }
}

/// Decode a raw Mazda Gen-1 VIP SPI ATOD payload (`0x0081` or `0x0083`) using an optional
/// bench-verified [`AtodCalibration`].
///
/// When `cal` is `None` (uncalibrated), returns the first 16-bit LE (or 8-bit) raw ADC count
/// with `voltage_mv: None` for bench logging without guessing millivolts.
/// When `cal` is `Some(c)`, strictly enforces `msg_id == c.msg_id` and fails closed (`voltage_mv: None`)
/// on pegged/implausible ADC values.
pub fn decode_atod_frame(
    msg_id: u16,
    payload: &[u8],
    cal: Option<&AtodCalibration>,
) -> Option<AtodReading> {
    let sample = AtodSample::from_vip_message(&VipMessage {
        msg_id,
        payload: payload.to_vec(),
    })?;
    match cal {
        None => {
            let bytes = sample.payload_bytes();
            let raw_adc = if bytes.len() >= 2 {
                u16::from_le_bytes([bytes[0], bytes[1]])
            } else {
                u16::from(bytes[0])
            };
            Some(AtodReading {
                msg_id,
                raw_adc,
                voltage_mv: None,
            })
        }
        Some(c) => {
            if msg_id != c.msg_id {
                return None;
            }
            let raw_adc = sample.raw_value(c.byte_offset, c.width)?;
            Some(AtodReading {
                msg_id,
                raw_adc,
                voltage_mv: c.raw_to_mv(raw_adc),
            })
        }
    }
}

/// Explicit, vehicle-verified rule matching a Mazda Gen-1 BCM door-unlock / key-fob wake frame
/// over Renesas VIP SPI (`Issue #3 / #31`).
///
/// Intentionally omits `Default` so unverified CAN/VIP MsgIDs can never silently ship before
/// live in-car BCM capture. Rejects all known/reserved VIP control, power, ATOD, Reverse,
/// input, and radio MsgIDs so a misconfigured rule can never hijack existing HAL traffic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DoorUnlockRule {
    /// 10-bit VIP SPI MsgID (`0x0001..=0x03ff`, excluding known/reserved VIP MsgIDs).
    pub msg_id: u16,
    /// Payload byte offset (`0..=15`) inspected for the unlock flag.
    pub byte_offset: usize,
    /// Non-zero bitmask applied to `payload[byte_offset]`.
    pub mask: u8,
    /// Expected masked value (`(payload[byte_offset] & mask) == expected`; unmasked bits must be 0).
    pub expected: u8,
}

/// True if `msg_id` belongs to a known/reserved VIP control, power, ATOD, Reverse, input, radio,
/// or provisional HUD/BCM stream.
pub fn is_reserved_vip_rx_msg_id(msg_id: u16) -> bool {
    matches!(
        msg_id,
        0x0000
            | MSG_SYS_HELLO
            | MSG_HB_RESP
            | MSG_HB_REQ
            | MSG_VIP_SELF_RESET
            | 0x0039
            | MSG_SYS_POWER_STATE
            | MSG_POWER_HOLD
            | MSG_POWER_MODE
            | MSG_EMERGENCY
            | MSG_MIC_PWR_EN
            | MSG_CAM_PWR_EN
            | MSG_MAP_NORMAL_MODE
            | MSG_MAP_POWERDOWN_READY
            | MSG_ATOD_RESPONSE_1
            | MSG_ATOD_RESPONSE_2
            | 0x0084..=0x00bb
            | MSG_GPIO_STATUS
            | MSG_CAN_DAY_MODE
            | MSG_SAFE_SHUTDOWN
            | MSG_CAN_IGNITION
            | MSG_WHEEL_SPEED
            | MSG_YAW_RATE
            | MSG_REVERSE_LAMP
            | MSG_ENGINE_INFO_1
            | MSG_VBS_READY
            | MSG_SPI_COMM_READY
            | 0x0175
            | tuner::MSG_RADIO_TEST_CTRL
            | tuner::MSG_RADIO_RDS_CTRL
            | tuner::MSG_AM_VOLUME_MUTE
            | tuner::MSG_AM_AUDIO_SETTINGS
            | tuner::MSG_RADIO_TUNE_SEEK
            | tuner::MSG_TAU_STATUS
            | tuner::MSG_RADIO_STATUS
            | tuner::MSG_RDS_STATUS
            | tuner::MSG_PSN_STATUS
            | tuner::MSG_HD_RADIO_STATUS
            | tuner::MSG_AM_SOUND_SELECT
            | tuner::MSG_RADIO_HD_PSD_REQ
            | tuner::MSG_RADIO_DIRECT_CONTROL
            | tuner::MSG_TAU_SOURCE_CHANGE
            | tuner::MSG_AM_SOURCE_SELECT
            | tuner::MSG_TAU_TEST_MODE_RESP
            | tuner::MSG_RADIO_TEXT_REQ
            | tuner::MSG_RDS_TEXT_RESP
            | tuner::MSG_RADIO_HD_SIS_REQ
            | tuner::MSG_RADIO_TAU_STATUS_POLL
            | MSG_MAP_BOOT_FAIL
            | 0x0380..=0x0383
            | 0x0390
    )
}

impl DoorUnlockRule {
    pub fn is_valid(&self) -> bool {
        self.msg_id <= 0x03ff
            && !is_reserved_vip_rx_msg_id(self.msg_id)
            && self.byte_offset < 16
            && self.mask != 0
            && (self.expected & !self.mask) == 0
    }

    pub fn matches(&self, msg: &VipMessage) -> bool {
        self.is_valid()
            && msg.msg_id == self.msg_id
            && msg
                .payload
                .get(self.byte_offset)
                .is_some_and(|&b| (b & self.mask) == self.expected)
    }
}

/// FMVSS 111 powerdown eligibility check: never initiate VIP powerdown while Reverse is active.
pub const fn should_trigger_powerdown(
    handle_shutdown: bool,
    safe_shutdown_seen: bool,
    acc_debounce_expired: bool,
    reverse_engaged: bool,
) -> bool {
    handle_shutdown && !reverse_engaged && (safe_shutdown_seen || acc_debounce_expired)
}

/// Maximum plausible rotary detents in a single VIP SPI frame (guards against corrupt count bytes).
/// Aligned with `hardkeys::MAX_ROTARY_BURST_STEPS` so fast rotary spins never silently clip steps.
pub const VIP_MAX_ROTARY_STEPS_PER_FRAME: i32 = 16;

/// Decode a VIP rotary payload (`0x0084..=0x0087`) into a non-negative step count.
///
/// - Empty payload (`len == 0`): `1` detent tick (pulse-only frame).
/// - Explicit zero (`payload[0] == 0`): `0` (release / idle frame — MUST NOT emit a phantom tick!).
/// - Positive count (`1..=255`): clamped to `VIP_MAX_ROTARY_STEPS_PER_FRAME` (`16`).
pub fn decode_rotary_steps(payload: &[u8]) -> i32 {
    match payload.first().copied() {
        None => 1,
        Some(0) => 0,
        Some(n) => (n as i32).min(VIP_MAX_ROTARY_STEPS_PER_FRAME),
    }
}

/// Exact replica of `IUC_SPI_ReTransmission` per-IRQ state machine.
pub struct VipLinkState {
    /// 0 = normal, 1 = must send ACK, 2 = must send NACK
    tx_ctrl_kind: u8,
    /// false = ready to send TX data (`spi_status=1`), true = awaiting ACK (`spi_status=2`)
    awaiting_ack: bool,
    in_flight: Option<VipMessage>,
    send_count: u8,
    tx_queue: VecDeque<VipMessage>,
    pub rx_valid_frames: u64,
    pub rx_bad_checksums: u64,
    pub rx_acks: u64,
    pub rx_nacks: u64,
    pub hb_requests: u64,
    pub hb_responses_queued: u64,
    pub vip_hello_seen: bool,
    pub safe_shutdown_seen: bool,
    pub acc_off_seen: bool,
    /// Independent VehicleBus Reverse sources (`0x00c0[3]` GPIO status & `0x0118[1]` Reverse lamp).
    /// OR'd together so a lagging `0` on one message cannot cancel an active `1` on the other (FMVSS 111).
    gpio_status_reverse: bool,
    reverse_lamp_active: bool,
    bus_reverse_announced: Option<bool>,
    pub atod_frames_rx: u64,
    last_atod_sample: Option<AtodSample>,
    atod_calibration: Option<AtodCalibration>,
    door_unlock_rule: Option<DoorUnlockRule>,
    /// Explicit opt-in gate for verified stock Mazda v74 `VBS_RADIO` VIP SPI RX frames
    /// (`0x0195`, `0x0196`, `0x0197`, `0x0198`, `0x01b5`). Defaults to `false` until live vehicle/TAU testing.
    vip_radio_rx_enabled: bool,
    tau_connect_standby: Option<u8>,
    tuner_band: Option<TunerBand>,
    tuner_freq_khz: Option<u32>,
    tuner_stereo: bool,
    tuner_signal_strength: u8,
    tuner_ps_name: Option<String>,
    pressed_buttons: Vec<CarKey>,
}

impl Default for VipLinkState {
    fn default() -> Self {
        Self::new()
    }
}

impl VipLinkState {
    pub fn new() -> Self {
        Self {
            tx_ctrl_kind: 0,
            awaiting_ack: false,
            in_flight: None,
            send_count: 0,
            tx_queue: VecDeque::new(),
            rx_valid_frames: 0,
            rx_bad_checksums: 0,
            rx_acks: 0,
            rx_nacks: 0,
            hb_requests: 0,
            hb_responses_queued: 0,
            vip_hello_seen: false,
            safe_shutdown_seen: false,
            acc_off_seen: false,
            gpio_status_reverse: false,
            reverse_lamp_active: false,
            bus_reverse_announced: None,
            atod_frames_rx: 0,
            last_atod_sample: None,
            atod_calibration: None,
            door_unlock_rule: None,
            vip_radio_rx_enabled: false,
            tau_connect_standby: None,
            tuner_band: None,
            tuner_freq_khz: None,
            tuner_stereo: false,
            tuner_signal_strength: 0,
            tuner_ps_name: None,
            pressed_buttons: Vec::with_capacity(4),
        }
    }

    /// True if either VehicleBus Reverse indicator (`0x00c0[3]` or `0x0118[1]`) is currently active.
    pub fn is_bus_reverse_engaged(&self) -> bool {
        self.gpio_status_reverse || self.reverse_lamp_active
    }

    fn emit_bus_reverse_edge(&mut self, events: &mut Vec<CarEvent>) {
        let engaged = self.is_bus_reverse_engaged();
        if self.bus_reverse_announced != Some(engaged) {
            self.bus_reverse_announced = Some(engaged);
            events.push(CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged,
                source: ReverseSource::VehicleBus,
            }));
        }
    }

    /// Most recent raw VIP ATOD / Battery Monitor response (`0x0081` or `0x0083`), if received.
    pub fn last_atod_sample(&self) -> Option<AtodSample> {
        self.last_atod_sample
    }

    /// Install or clear a bench-verified Layer-1 [`AtodCalibration`].
    ///
    /// When installed and valid, matching `0x0081`/`0x0083` VIP frames emit vehicle-agnostic
    /// `CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv })` events whenever the decoded
    /// reading falls within plausible bounds. Defaults to `None` (fail-closed).
    pub fn set_atod_calibration(&mut self, cal: Option<AtodCalibration>) {
        self.atod_calibration = cal.filter(AtodCalibration::is_valid);
    }

    /// Active Layer-1 ATOD calibration, if configured.
    pub fn atod_calibration(&self) -> Option<&AtodCalibration> {
        self.atod_calibration.as_ref()
    }

    /// True when a valid bench-verified Layer-1 ATOD calibration is installed.
    pub fn is_atod_calibrated(&self) -> bool {
        self.atod_calibration
            .as_ref()
            .is_some_and(AtodCalibration::is_valid)
    }

    /// Install or clear an explicit in-car verified Layer-1 [`DoorUnlockRule`].
    ///
    /// Invalid rules (including any rule targeting a reserved VIP MsgID) are rejected fail-closed.
    pub fn set_door_unlock_rule(&mut self, rule: Option<DoorUnlockRule>) {
        self.door_unlock_rule = rule.filter(DoorUnlockRule::is_valid);
    }

    /// Active Layer-1 BCM door-unlock wake rule, if configured.
    pub fn door_unlock_rule(&self) -> Option<&DoorUnlockRule> {
        self.door_unlock_rule.as_ref()
    }

    /// Enable or disable decoding verified stock Mazda v74 `VBS_RADIO` RX frames
    /// (`0x0195..=0x0198`, `0x01b5`). Defaults to `false` until live vehicle/TAU validation.
    pub fn set_vip_radio_rx_enabled(&mut self, enabled: bool) {
        self.vip_radio_rx_enabled = enabled;
    }

    pub fn is_vip_radio_rx_enabled(&self) -> bool {
        self.vip_radio_rx_enabled
    }

    /// Last received `0x0195` (`MSG_TAU_STATUS`) bit 3 `ConnectStandby` state (`0=Standby, 1=Connected, 2=Disconnected`).
    pub fn tau_connect_standby(&self) -> Option<u8> {
        self.tau_connect_standby
    }

    /// Currently held physical keys tracked across `0x008b..=0x00bb` and `0x008a`.
    pub fn pressed_buttons(&self) -> &[CarKey] {
        &self.pressed_buttons
    }

    pub fn enqueue(&mut self, msg: VipMessage) {
        if self.tx_queue.len() < 64 {
            self.tx_queue.push_back(msg);
        }
    }

    pub fn enqueue_startup_handshake(&mut self) {
        // Put heartbeat response FIRST so VIP watchdog gets fed immediately on hot-kexec!
        self.enqueue(VipMessage::empty(MSG_HB_RESP));
        self.hb_responses_queued += 1;
        self.enqueue(VipMessage::ascii_bool(MSG_POWER_HOLD, true));
        self.enqueue(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true));
        self.enqueue(VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, false));
        self.enqueue(VipMessage::empty(MSG_SYS_HELLO));
        self.enqueue(VipMessage::empty(MSG_SPI_COMM_READY));
    }

    pub fn enqueue_heartbeat(&mut self) {
        self.enqueue(VipMessage::empty(MSG_HB_RESP));
        self.hb_responses_queued += 1;
    }

    pub fn enqueue_power_hold(&mut self, hold: bool) {
        self.enqueue(VipMessage::ascii_bool(MSG_POWER_HOLD, hold));
    }

    pub fn enqueue_normal_mode(&mut self) {
        self.enqueue(VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, false));
        self.enqueue(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, true));
    }

    pub fn enqueue_powerdown(&mut self) {
        self.enqueue(VipMessage::ascii_bool(MSG_MAP_NORMAL_MODE, false));
        self.enqueue(VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, true));
        self.enqueue(VipMessage::ascii_bool(MSG_POWER_HOLD, false));
    }

    pub fn tx_queue_len(&self) -> usize {
        self.tx_queue.len() + usize::from(self.in_flight.is_some())
    }

    /// Build the 20-byte TX buffer for the next VIP IRQ transfer.
    pub fn next_tx_frame(&mut self) -> ([u8; VIP_FRAME_LEN], bool) {
        if self.tx_ctrl_kind == 1 {
            return (FRAME_ACK, false);
        }
        if self.tx_ctrl_kind == 2 {
            return (FRAME_NACK, false);
        }
        if !self.awaiting_ack {
            if self.in_flight.is_none()
                && let Some(msg) = self.tx_queue.pop_front()
            {
                self.in_flight = Some(msg);
                self.send_count = 0;
            }
            if let Some(ref msg) = self.in_flight {
                return (msg.encode(), true);
            }
        }
        (FRAME_IDLE, false)
    }

    /// Process the 20-byte RX buffer returned from `SPI_Transfer` and translate
    /// recognized messages into standardized Open Car HAL `CarEvent`s.
    pub fn on_rx_frame(
        &mut self,
        raw: &[u8; VIP_FRAME_LEN],
        sent_data: bool,
    ) -> (RxFrame, Vec<CarEvent>) {
        let decoded = decode_rx(raw);
        let mut pop_in_flight = false;
        let mut events = Vec::new();

        match &decoded {
            RxFrame::Idle => {
                if self.awaiting_ack && self.in_flight.is_some() && self.send_count > 1 {
                    pop_in_flight = true;
                }
                self.tx_ctrl_kind = 0;
            }
            RxFrame::Ack => {
                self.rx_acks += 1;
                if self.awaiting_ack && self.in_flight.is_some() {
                    pop_in_flight = true;
                }
                self.tx_ctrl_kind = 0;
            }
            RxFrame::Nack => {
                self.rx_nacks += 1;
                if self.awaiting_ack && self.in_flight.is_some() && self.send_count > 1 {
                    pop_in_flight = true;
                }
                self.tx_ctrl_kind = 0;
            }
            RxFrame::BadChecksum { .. } => {
                self.rx_bad_checksums += 1;
                self.tx_ctrl_kind = 2; // send NACK next IRQ
                if self.awaiting_ack && self.in_flight.is_some() && self.send_count > 1 {
                    pop_in_flight = true;
                }
            }
            RxFrame::Data(msg) => {
                self.rx_valid_frames += 1;
                self.tx_ctrl_kind = 1; // send ACK next IRQ
                if self.awaiting_ack && self.in_flight.is_some() && self.send_count > 1 {
                    pop_in_flight = true;
                }
                self.handle_data_msg(msg, &mut events);
            }
        }

        if sent_data {
            self.awaiting_ack = true;
            self.send_count = self.send_count.saturating_add(1);
        } else {
            self.awaiting_ack = false;
        }

        if pop_in_flight {
            self.in_flight = None;
            self.send_count = 0;
        }

        (decoded, events)
    }

    fn handle_data_msg(&mut self, msg: &VipMessage, events: &mut Vec<CarEvent>) {
        match msg.msg_id {
            MSG_SYS_HELLO => {
                self.vip_hello_seen = true;
                // Mirror vim_app: send SPI Comm Ready (0x0160) + sync MIC/CAM defaults!
                self.enqueue(VipMessage::empty(MSG_SPI_COMM_READY));
                self.enqueue(VipMessage::ascii_bool(MSG_MIC_PWR_EN, true));
                self.enqueue(VipMessage::ascii_bool(MSG_CAM_PWR_EN, false));
            }
            MSG_HB_REQ => {
                self.hb_requests += 1;
                self.enqueue_heartbeat();
            }
            MSG_POWER_MODE | MSG_SYS_POWER_STATE => {
                // Verified on real Mazda Gen-1 CMU: ACC OFF sends 0x0044=[02, 00] then 0x0041=[02, 00]
                if let Some(&mode) = msg.payload.first() {
                    if mode == 0x02 {
                        self.acc_off_seen = true;
                        events.push(CarEvent::Power(PowerEvent::AccChanged { on: false }));
                    } else if mode == 0x01 {
                        self.acc_off_seen = false;
                        // Clear any latched Safe_Shutdown from a prior ACC dip/brownout so shifting
                        // out of Reverse after ACC returns ON never triggers a stale powerdown (P0-1).
                        self.safe_shutdown_seen = false;
                        events.push(CarEvent::Power(PowerEvent::AccChanged { on: true }));
                    }
                }
            }
            MSG_ATOD_RESPONSE_1 | MSG_ATOD_RESPONSE_2 => {
                if let Some(sample) = AtodSample::from_vip_message(msg) {
                    self.atod_frames_rx = self.atod_frames_rx.saturating_add(1);
                    self.last_atod_sample = Some(sample);
                    if let Some(ref cal) = self.atod_calibration
                        && let Some(voltage_mv) = sample.to_millivolts(cal)
                    {
                        events.push(CarEvent::Power(PowerEvent::BatteryVoltageMv { voltage_mv }));
                    }
                }
            }
            MSG_COMMANDER_ROTARY_CW => {
                let steps = decode_rotary_steps(&msg.payload);
                if steps > 0 {
                    events.push(CarEvent::Input(InputEvent::Rotary {
                        id: RotaryId::Commander,
                        delta: steps,
                    }));
                }
            }
            MSG_COMMANDER_ROTARY_CCW => {
                let steps = decode_rotary_steps(&msg.payload);
                if steps > 0 {
                    events.push(CarEvent::Input(InputEvent::Rotary {
                        id: RotaryId::Commander,
                        delta: -steps,
                    }));
                }
            }
            MSG_VOLUME_ROTARY_CW => {
                let steps = decode_rotary_steps(&msg.payload);
                if steps > 0 {
                    events.push(CarEvent::Input(InputEvent::Rotary {
                        id: RotaryId::Volume,
                        delta: steps,
                    }));
                }
            }
            MSG_VOLUME_ROTARY_CCW => {
                let steps = decode_rotary_steps(&msg.payload);
                if steps > 0 {
                    events.push(CarEvent::Input(InputEvent::Rotary {
                        id: RotaryId::Volume,
                        delta: -steps,
                    }));
                }
            }
            MSG_ALL_BUTTONS_RELEASED => {
                for key in self.pressed_buttons.drain(..) {
                    events.push(CarEvent::Input(InputEvent::Button {
                        key,
                        pressed: false,
                    }));
                }
            }
            // Individual Mazda Gen-1 / Volans switch MsgIDs from `vim_app` (`JCI_KEY_CONFIG.xml`)
            0x008b..=0x00bb => {
                let key = match msg.msg_id {
                    // SW1 (Steering Wheel)
                    0x008b => Some(CarKey::SwcVolumeDown),
                    0x008c => Some(CarKey::SwcVolumeUp),
                    0x008d => Some(CarKey::SwcTrackNext),
                    0x008e => Some(CarKey::SwcTrackPrev),
                    0x008f => Some(CarKey::SwcVoice),
                    0x0090 => Some(CarKey::SwcMute),
                    // SW2 (Commander + SWC Call/Voice)
                    0x0098 => Some(CarKey::SwcCallAnswer),
                    0x0099 => Some(CarKey::SwcCallHangup),
                    0x009a => Some(CarKey::Home),
                    0x009b => Some(CarKey::Back),
                    0x009d => Some(CarKey::CommanderUp),
                    0x009e => Some(CarKey::CommanderPush),
                    0x009f => Some(CarKey::CommanderDown),
                    0x00a0 => Some(CarKey::CommanderLeft),
                    0x00a1 => Some(CarKey::CommanderRight),
                    // SW3 (Volans Commander cluster)
                    0x00a7 => Some(CarKey::Music),
                    0x00aa => Some(CarKey::CommanderUp),
                    0x00ab => Some(CarKey::CommanderPush),
                    0x00ac => Some(CarKey::CommanderDown),
                    0x00ad => Some(CarKey::CommanderLeft),
                    0x00ae => Some(CarKey::CommanderRight),
                    // SW4 (Home / Back / Nav / Music / Favorites)
                    0x00b2 => Some(CarKey::Home),
                    0x00b3 => Some(CarKey::Back),
                    0x00b4 => Some(CarKey::Nav),
                    0x00b5 => Some(CarKey::Music),
                    0x00b6 => Some(CarKey::Favorites),
                    _ => None,
                };
                if let Some(key) = key {
                    let pressed = msg.payload.first().copied().unwrap_or(1) != 0;
                    if pressed {
                        // Deduplicate repeated key-down frames while already pressed (SPI retry / bounce).
                        // Cap at 24 (exceeds total CarKey variants) and only emit press when tracked
                        // so every emitted `pressed: true` is guaranteed a matching release (P2-2).
                        if !self.pressed_buttons.contains(&key) && self.pressed_buttons.len() < 24 {
                            self.pressed_buttons.push(key);
                            events.push(CarEvent::Input(InputEvent::Button { key, pressed: true }));
                        }
                    } else if let Some(pos) = self.pressed_buttons.iter().position(|&k| k == key) {
                        // Emit release ONLY if key was actually pressed (prevents spurious release frames
                        // when VIP sends explicit [0x00] followed by MSG_ALL_BUTTONS_RELEASED 0x008a).
                        self.pressed_buttons.remove(pos);
                        events.push(CarEvent::Input(InputEvent::Button {
                            key,
                            pressed: false,
                        }));
                    }
                }
            }
            MSG_GPIO_STATUS => {
                if let Some(&cam_pg) = msg.payload.get(1) {
                    events.push(CarEvent::Camera(CameraEvent::CameraPowerGood {
                        ok: cam_pg == 1,
                    }));
                }
                if let Some(&rev) = msg.payload.get(3) {
                    self.gpio_status_reverse = rev == 1;
                    self.emit_bus_reverse_edge(events);
                }
            }
            MSG_CAN_DAY_MODE => {
                if let Some(&day) = msg.payload.first() {
                    events.push(CarEvent::Vehicle(VehicleEvent::IlluminationChanged {
                        night_mode: day == 0,
                        dimmer_level: if day == 0 { 30 } else { 100 },
                    }));
                }
            }
            MSG_SAFE_SHUTDOWN => {
                self.safe_shutdown_seen = true;
                events.push(CarEvent::Power(PowerEvent::ShutdownRequested {
                    reason: ShutdownReason::AccOff,
                    deadline_ms: 3000,
                }));
            }
            MSG_CAN_IGNITION => {
                if let Some(&ign) = msg.payload.first() {
                    if ign == 1 {
                        self.acc_off_seen = false;
                        self.safe_shutdown_seen = false;
                    }
                    events.push(CarEvent::Power(PowerEvent::IgnitionChanged {
                        state: if ign == 1 {
                            IgnitionState::Run
                        } else {
                            IgnitionState::Off
                        },
                    }));
                }
            }
            MSG_REVERSE_LAMP => {
                if let Some(&lamp) = msg.payload.get(1) {
                    self.reverse_lamp_active = lamp != 0;
                    self.emit_bus_reverse_edge(events);
                }
            }
            tuner::MSG_TAU_STATUS
            | tuner::MSG_RADIO_STATUS
            | tuner::MSG_RDS_STATUS
            | tuner::MSG_PSN_STATUS
            | tuner::MSG_TAU_TEST_MODE_RESP
                if self.vip_radio_rx_enabled =>
            {
                if let Some(rx) = tuner::decode_vbs_radio_rx(msg) {
                    match rx {
                        tuner::VbsRadioRxMessage::TauStatus(st) => {
                            if let Some(conn) = st.connect_standby {
                                self.tau_connect_standby = Some(conn);
                            }
                        }
                        tuner::VbsRadioRxMessage::PsnStatus(psn) => {
                            // Fail-closed on unrecognized wire band byte.
                            if psn.raw_band.is_some() && psn.band.is_none() {
                                return;
                            }
                            let next_band = psn.band.or(self.tuner_band);
                            let resolved_freq = match (psn.freq_step, next_band) {
                                (Some(step), Some(b)) => {
                                    let Some(f) = tuner::na_step_to_freq_khz(b, step) else {
                                        // Out-of-range or step-0 frame: fail closed without emitting stale freq.
                                        return;
                                    };
                                    Some(f)
                                }
                                (Some(_), None) => return,
                                (None, _) => None,
                            };
                            let band_changed = next_band.is_some() && next_band != self.tuner_band;
                            if band_changed {
                                self.tuner_band = next_band;
                                self.tuner_freq_khz = None;
                                self.tuner_ps_name = None;
                                self.tuner_stereo = false;
                            }
                            if let Some(f) = resolved_freq {
                                if self.tuner_freq_khz != Some(f) {
                                    self.tuner_ps_name = None;
                                    self.tuner_stereo = false;
                                }
                                self.tuner_freq_khz = Some(f);
                            }
                            if psn.has_ps_field {
                                self.tuner_ps_name = psn.ps_name;
                            }
                            if let (Some(band), Some(freq_khz)) =
                                (self.tuner_band, self.tuner_freq_khz)
                            {
                                events.push(CarEvent::Tuner(TunerEvent::Tuned {
                                    band,
                                    freq_khz,
                                    station_name: self.tuner_ps_name.clone(),
                                    stereo: self.tuner_stereo,
                                    signal_strength: self.tuner_signal_strength,
                                }));
                            }
                        }
                        tuner::VbsRadioRxMessage::RadioStatus(st) => {
                            if let Some(stereo) = st.stereo {
                                let changed = self.tuner_stereo != stereo;
                                self.tuner_stereo = stereo;
                                if changed
                                    && let (Some(band), Some(freq_khz)) =
                                        (self.tuner_band, self.tuner_freq_khz)
                                {
                                    events.push(CarEvent::Tuner(TunerEvent::Tuned {
                                        band,
                                        freq_khz,
                                        station_name: self.tuner_ps_name.clone(),
                                        stereo,
                                        signal_strength: self.tuner_signal_strength,
                                    }));
                                }
                            }
                        }
                        tuner::VbsRadioRxMessage::TestMode(metrics) => {
                            let strength = metrics.electric_strength.min(100);
                            let changed = self.tuner_signal_strength != strength;
                            self.tuner_signal_strength = strength;
                            if changed
                                && let (Some(band), Some(freq_khz)) =
                                    (self.tuner_band, self.tuner_freq_khz)
                            {
                                events.push(CarEvent::Tuner(TunerEvent::Tuned {
                                    band,
                                    freq_khz,
                                    station_name: self.tuner_ps_name.clone(),
                                    stereo: self.tuner_stereo,
                                    signal_strength: strength,
                                }));
                            }
                        }
                        tuner::VbsRadioRxMessage::RdsStatus(_) => {}
                    }
                }
            }
            _ => {
                if let Some(ref rule) = self.door_unlock_rule
                    && rule.matches(msg)
                {
                    events.push(CarEvent::Power(PowerEvent::DoorUnlockWake));
                }
            }
        }
    }
}

#[cfg(target_os = "linux")]
pub mod linux {
    use super::*;
    use greenlight_hal::HalError;
    use std::fs::{File, OpenOptions};
    use std::io::{Read, Seek, SeekFrom};
    use std::os::unix::io::AsRawFd;
    use std::time::{Duration, Instant};

    const SPI_IOC_WR_MODE: libc::c_ulong = 0x4001_6b01;
    const SPI_IOC_WR_BITS_PER_WORD: libc::c_ulong = 0x4001_6b03;
    const SPI_IOC_WR_MAX_SPEED_HZ: libc::c_ulong = 0x4004_6b04;
    const SPI_IOC_MESSAGE_1: libc::c_ulong = 0x4020_6b00;

    #[repr(C)]
    struct SpiIocTransfer {
        tx_buf: u64,
        rx_buf: u64,
        len: u32,
        speed_hz: u32,
        delay_usecs: u16,
        bits_per_word: u8,
        cs_change: u8,
        tx_nbits: u8,
        rx_nbits: u8,
        word_delay_usecs: u8,
        pad: u8,
    }

    pub struct VipSpiBus {
        spi: File,
        irq_gpio: Option<File>,
    }

    impl VipSpiBus {
        pub fn open(spi_dev: &str, irq_gpio_num: u32) -> Result<Self, HalError> {
            let spi = OpenOptions::new()
                .read(true)
                .write(true)
                .open(spi_dev)
                .map_err(|e| HalError(format!("open {spi_dev}: {e}")))?;

            let fd = spi.as_raw_fd();
            let mode: u8 = VIP_SPI_MODE;
            let bpw: u8 = 8;
            let speed: u32 = VIP_SPI_SPEED_HZ;

            unsafe {
                if libc::ioctl(fd, SPI_IOC_WR_MODE as _, &mode) < 0 {
                    return Err(HalError(format!(
                        "SPI_IOC_WR_MODE failed: {}",
                        std::io::Error::last_os_error()
                    )));
                }
                if libc::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD as _, &bpw) < 0 {
                    return Err(HalError(format!(
                        "SPI_IOC_WR_BITS_PER_WORD failed: {}",
                        std::io::Error::last_os_error()
                    )));
                }
                if libc::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ as _, &speed) < 0 {
                    return Err(HalError(format!(
                        "SPI_IOC_WR_MAX_SPEED_HZ failed: {}",
                        std::io::Error::last_os_error()
                    )));
                }
            }

            // Export & configure GPIO 42 (GPIO2_IO10) for falling-edge poll(POLLPRI)
            let irq_gpio = setup_sysfs_gpio_falling_irq(irq_gpio_num).ok();
            // Export GPIO 84 (DO_WDI) for external hardware watchdog kick (matching SmWatchdog::touch)
            let _ = setup_sysfs_gpio_out(HW_WDI_GPIO, false);
            Ok(Self { spi, irq_gpio })
        }

        pub fn transfer(&mut self, tx: &[u8; VIP_FRAME_LEN]) -> Result<[u8; VIP_FRAME_LEN], HalError> {
            let mut rx = [0u8; VIP_FRAME_LEN];
            let mut xfer = SpiIocTransfer {
                tx_buf: tx.as_ptr() as usize as u64,
                rx_buf: rx.as_mut_ptr() as usize as u64,
                len: VIP_FRAME_LEN as u32,
                speed_hz: VIP_SPI_SPEED_HZ,
                delay_usecs: 0,
                bits_per_word: 8,
                // Mainline Linux spidev: cs_change=0 deasserts CS cleanly after each 20-byte frame!
                cs_change: 0,
                tx_nbits: 0,
                rx_nbits: 0,
                word_delay_usecs: 0,
                pad: 0,
            };
            let rc = unsafe { libc::ioctl(self.spi.as_raw_fd(), SPI_IOC_MESSAGE_1 as _, &mut xfer) };
            if rc < 0 {
                return Err(HalError(format!(
                    "SPI_IOC_MESSAGE(1) failed: {}",
                    std::io::Error::last_os_error()
                )));
            }
            Ok(rx)
        }

        pub fn is_irq_low(&mut self) -> bool {
            let Some(ref mut f) = self.irq_gpio else {
                return false;
            };
            let mut buf = [0u8; 8];
            let _ = f.seek(SeekFrom::Start(0));
            if let Ok(n) = f.read(&mut buf) {
                return n > 0 && buf[0] == b'0';
            }
            false
        }

        /// Wait for VIP falling-edge IRQ on GPIO 42 (or timeout in ms).
        pub fn wait_irq(&mut self, timeout_ms: i32) -> bool {
            let Some(ref mut f) = self.irq_gpio else {
                std::thread::sleep(Duration::from_millis(timeout_ms.max(1) as u64));
                return false;
            };
            let mut pfd = libc::pollfd {
                fd: f.as_raw_fd(),
                events: libc::POLLPRI | libc::POLLERR,
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if rc > 0 {
                let mut buf = [0u8; 8];
                let _ = f.seek(SeekFrom::Start(0));
                let _ = f.read(&mut buf);
                return true;
            }
            false
        }
    }

    #[derive(Debug, Default)]
    pub struct VipLiveTelemetry {
        pub wdi_kicks: std::sync::atomic::AtomicU64,
        pub rx_acks: std::sync::atomic::AtomicU64,
        pub rx_valid: std::sync::atomic::AtomicU64,
        pub rx_nacks: std::sync::atomic::AtomicU64,
        pub reverse_engaged: std::sync::atomic::AtomicBool,
        pub acc_off: std::sync::atomic::AtomicBool,
        pub input_queue: std::sync::Mutex<std::collections::VecDeque<InputEvent>>,
        pub tuner_queue: std::sync::Mutex<std::collections::VecDeque<TunerEvent>>,
    }

    impl VipSpiBus {
        /// Run the live VIP keepalive + event loop for `duration` (or until Safe_Shutdown / ACC-OFF).
        pub fn run_keepalive_loop(
            &mut self,
            state: &mut VipLinkState,
            max_duration: Duration,
            handle_shutdown: bool,
        ) -> Result<(), HalError> {
            self.run_keepalive_with_telemetry(state, max_duration, handle_shutdown, None)
        }

        pub fn run_keepalive_with_telemetry(
            &mut self,
            state: &mut VipLinkState,
            max_duration: Duration,
            handle_shutdown: bool,
            telemetry: Option<&VipLiveTelemetry>,
        ) -> Result<(), HalError> {
            self.run_keepalive_with_hook(state, max_duration, handle_shutdown, telemetry, |_| false)
        }

        pub fn run_keepalive_with_hook<F>(
            &mut self,
            state: &mut VipLinkState,
            max_duration: Duration,
            handle_shutdown: bool,
            telemetry: Option<&VipLiveTelemetry>,
            on_input: F,
        ) -> Result<(), HalError>
        where
            F: FnMut(&InputEvent) -> bool,
        {
            self.run_keepalive_with_event_hooks(
                state,
                max_duration,
                handle_shutdown,
                telemetry,
                on_input,
                |_| {},
            )
        }

        /// Run the live VIP keepalive loop while forwarding both input events AND `PowerEvent`s
        /// (`AccChanged`, `ShutdownRequested`) immediately on the VIP edge (so callers can trigger
        /// non-blocking `<= 250 ms` `GL_DATA` quiesce well inside the 0.41 s USB/SD power-cut window).
        pub fn run_keepalive_with_event_hooks<FInput, FPower>(
            &mut self,
            state: &mut VipLinkState,
            max_duration: Duration,
            handle_shutdown: bool,
            telemetry: Option<&VipLiveTelemetry>,
            mut on_input: FInput,
            mut on_power: FPower,
        ) -> Result<(), HalError>
        where
            FInput: FnMut(&InputEvent) -> bool,
            FPower: FnMut(&PowerEvent),
        {
            use std::sync::atomic::Ordering;
            state.enqueue_startup_handshake();
            let started = Instant::now();
            let mut last_hb = Instant::now();
            let mut last_wdi = Instant::now() - Duration::from_secs(1);
            let mut last_log = Instant::now();
            let mut acc_off_since: Option<Instant> = None;
            let mut reverse_active = false;
            let mut reverse_shutdown_inhibit_logged = false;
            let mut irq_count: u64 = 0;
            let mut tx_data_count: u64 = 0;
            let mut wdi_kicks: u64 = 0;

            println!(
                "VIP_LOOP_START: spidev={} irq_gpio_ready={} wdi_gpio={} speed={}Hz mode={}",
                VIP_SPI_DEV,
                self.irq_gpio.is_some(),
                HW_WDI_GPIO,
                VIP_SPI_SPEED_HZ,
                VIP_SPI_MODE
            );

            // Immediate hardware WDI kick on startup!
            if kick_hw_wdi(HW_WDI_GPIO).is_ok() {
                wdi_kicks += 1;
                last_wdi = Instant::now();
            }

            // If GPIO42 is already LOW at boot (pending VIP IRQ from kexec window), service immediately!
            let mut initial_pending = self.is_irq_low();

            while started.elapsed() < max_duration {
                // Pet external hardware watchdog (DO_WDI gpio-84: 1 -> 300us -> 0) every 400ms!
                if last_wdi.elapsed() >= Duration::from_millis(400) {
                    if kick_hw_wdi(HW_WDI_GPIO).is_ok() {
                        wdi_kicks += 1;
                        if let Some(t) = telemetry {
                            t.wdi_kicks.store(wdi_kicks, Ordering::Relaxed);
                        }
                    }
                    last_wdi = Instant::now();
                }

                let got_irq = if initial_pending {
                    initial_pending = false;
                    true
                } else {
                    self.wait_irq(50)
                };
                if got_irq {
                    irq_count += 1;
                    let (tx, sent_data) = state.next_tx_frame();
                    if sent_data {
                        tx_data_count += 1;
                    }
                    let rx = self.transfer(&tx)?;
                    let (decoded, events) = state.on_rx_frame(&rx, sent_data);
                    if let Some(t) = telemetry {
                        t.rx_acks.store(state.rx_acks, Ordering::Relaxed);
                        t.rx_valid.store(state.rx_valid_frames, Ordering::Relaxed);
                        t.rx_nacks.store(state.rx_nacks, Ordering::Relaxed);
                        t.acc_off.store(state.acc_off_seen, Ordering::Relaxed);
                    }
                    if let RxFrame::Data(ref msg) = decoded {
                        if msg.msg_id == MSG_HB_REQ {
                            println!(
                                "VIP_HB_REQ [{:6.2}s] count={} -> queued 0x0030!",
                                started.elapsed().as_secs_f64(),
                                state.hb_requests
                            );
                        } else if msg.msg_id != 0x0175 {
                            println!(
                                "VIP_RX [{:6.2}s] id=0x{:04x} len={} data={:02x?}",
                                started.elapsed().as_secs_f64(),
                                msg.msg_id,
                                msg.payload.len(),
                                msg.payload
                            );
                        }
                    }
                    for ev in &events {
                        println!("HAL_EVENT [{:6.2}s]: {:?}", started.elapsed().as_secs_f64(), ev);
                        match ev {
                            CarEvent::Camera(CameraEvent::ReverseChanged { engaged, .. }) => {
                                reverse_active = *engaged;
                                if !*engaged {
                                    reverse_shutdown_inhibit_logged = false;
                                }
                                if let Some(t) = telemetry {
                                    t.reverse_engaged.store(*engaged, Ordering::Relaxed);
                                }
                            }
                            CarEvent::Input(inp) => {
                                if !on_input(inp)
                                    && let Some(t) = telemetry
                                    && let Ok(mut q) = t.input_queue.lock()
                                    && q.len() < 128
                                {
                                    q.push_back(inp.clone());
                                }
                            }
                            CarEvent::Power(pe) => {
                                on_power(pe);
                            }
                            CarEvent::Tuner(tev) => {
                                if let Some(t) = telemetry
                                    && let Ok(mut q) = t.tuner_queue.lock()
                                    && q.len() < 32
                                {
                                    q.push_back(tev.clone());
                                }
                            }
                            _ => {}
                        }
                    }

                    if state.acc_off_seen {
                        if acc_off_since.is_none() {
                            acc_off_since = Some(Instant::now());
                        }
                    } else {
                        acc_off_since = None;
                    }

                    let acc_debounce_expired = acc_off_since
                        .map(|t0| t0.elapsed() >= Duration::from_secs(6))
                        .unwrap_or(false);
                    let reverse_engaged = state.is_bus_reverse_engaged()
                        || reverse_active
                        || telemetry
                            .map(|t| t.reverse_engaged.load(Ordering::Relaxed))
                            .unwrap_or(false);

                    if handle_shutdown
                        && reverse_engaged
                        && (state.safe_shutdown_seen || acc_debounce_expired)
                        && !reverse_shutdown_inhibit_logged
                    {
                        reverse_shutdown_inhibit_logged = true;
                        println!(
                            "VIP_SHUTDOWN_INHIBITED_FMVSS111 (reverse_engaged=true safe_shutdown={} acc_off={})",
                            state.safe_shutdown_seen, state.acc_off_seen
                        );
                    }

                    if should_trigger_powerdown(
                        handle_shutdown,
                        state.safe_shutdown_seen,
                        acc_debounce_expired,
                        reverse_engaged,
                    ) {
                        println!(
                            "VIP_SAFE_SHUTDOWN_TRIGGERED (safe_shutdown={} acc_off={}) -> sending powerdown sequence!",
                            state.safe_shutdown_seen, state.acc_off_seen
                        );
                        state.enqueue_powerdown();
                        // Drain shutdown frames over next few VIP IRQs
                        let drain_start = Instant::now();
                        while drain_start.elapsed() < Duration::from_secs(2)
                            && state.tx_queue_len() > 0
                        {
                            if self.wait_irq(50) {
                                let (tx2, sd2) = state.next_tx_frame();
                                if let Ok(rx2) = self.transfer(&tx2) {
                                    let _ = state.on_rx_frame(&rx2, sd2);
                                }
                            }
                        }
                        println!("VIP_POWERDOWN_ACKED -> syncing and halting for 0.001A sleep!");
                        unsafe {
                            libc::sync();
                        }
                        return Ok(());
                    }
                }

                // Periodic 0.9s heartbeat (beats 5s VIP timeout with huge margin)
                if last_hb.elapsed() >= Duration::from_millis(900) {
                    state.enqueue_heartbeat();
                    last_hb = Instant::now();
                }

                // Telemetry every 2.0 seconds
                if last_log.elapsed() >= Duration::from_secs(2) {
                    println!(
                        "VIP_ALIVE uptime={:.1}s wdi_kicks={} irqs={} tx={} rx_valid={} acks={} nacks={} bad_csum={} hb_req={} hb_tx={} hello={}",
                        started.elapsed().as_secs_f64(),
                        wdi_kicks,
                        irq_count,
                        tx_data_count,
                        state.rx_valid_frames,
                        state.rx_acks,
                        state.rx_nacks,
                        state.rx_bad_checksums,
                        state.hb_requests,
                        state.hb_responses_queued,
                        state.vip_hello_seen
                    );
                    last_log = Instant::now();
                }
            }
            println!(
                "VIP_LOOP_COMPLETE uptime={:.1}s irqs={} rx_valid={} acks={} hb_req={} hb_tx={}",
                started.elapsed().as_secs_f64(),
                irq_count,
                state.rx_valid_frames,
                state.rx_acks,
                state.hb_requests,
                state.hb_responses_queued
            );
            Ok(())
        }
    }

    fn setup_sysfs_gpio_out(gpio: u32, high: bool) -> std::io::Result<()> {
        let _ = std::fs::write("/sys/class/gpio/export", format!("{gpio}\n"));
        let base = format!("/sys/class/gpio/gpio{gpio}");
        std::fs::write(format!("{base}/direction"), if high { "high\n" } else { "low\n" })
    }

    /// Exact replica of `SmWatchdog::touch()` on `DO_WDI` (gpio-84): `1 -> usleep(300) -> 0`.
    pub fn kick_hw_wdi(gpio: u32) -> std::io::Result<()> {
        let val_path = format!("/sys/class/gpio/gpio{gpio}/value");
        std::fs::write(&val_path, "1\n")?;
        std::thread::sleep(Duration::from_micros(300));
        std::fs::write(&val_path, "0\n")?;
        Ok(())
    }

    fn setup_sysfs_gpio_falling_irq(gpio: u32) -> std::io::Result<File> {
        let _ = std::fs::write("/sys/class/gpio/export", format!("{gpio}\n"));
        let base = format!("/sys/class/gpio/gpio{gpio}");
        std::fs::write(format!("{base}/direction"), "in\n")?;
        std::fs::write(format!("{base}/edge"), "falling\n")?;
        let mut f = File::open(format!("{base}/value"))?;
        let mut dummy = [0u8; 8];
        let _ = f.read(&mut dummy); // clear initial pending event
        Ok(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_wire_frames_match_vim_app_disassembly() {
        let hb = VipMessage::empty(MSG_HB_RESP).encode();
        assert_eq!(hb[0], 0x30);
        assert_eq!(hb[1], 0x00);
        assert_eq!(hb[2], 0x00);
        assert_eq!(hb[19], 0x30);

        let ph_on = VipMessage::ascii_bool(MSG_POWER_HOLD, true).encode();
        assert_eq!(&ph_on[0..4], &[0x43, 0x00, 0x01, 0x31]);
        assert_eq!(ph_on[19], 0x75);

        let pdr_on = VipMessage::ascii_bool(MSG_MAP_POWERDOWN_READY, true).encode();
        assert_eq!(&pdr_on[0..4], &[0x51, 0x00, 0x01, 0x31]);
        assert_eq!(pdr_on[19], 0x83);

        let cam_on = VipMessage::ascii_bool(MSG_CAM_PWR_EN, true).encode();
        assert_eq!(&cam_on[0..4], &[0x4b, 0x00, 0x01, 0x31]);
        assert_eq!(cam_on[19], 0x7d);
    }

    #[test]
    fn heartbeat_and_ack_state_machine() {
        let mut st = VipLinkState::new();
        let req = VipMessage::empty(MSG_HB_REQ).encode();

        let (tx1, sd1) = st.next_tx_frame();
        assert_eq!(tx1, FRAME_IDLE);
        assert!(!sd1);

        let (rx1, _) = st.on_rx_frame(&req, sd1);
        assert!(matches!(rx1, RxFrame::Data(ref m) if m.msg_id == MSG_HB_REQ));
        assert_eq!(st.hb_requests, 1);

        // Next IRQ must send ACK for VIP's HB request
        let (tx2, sd2) = st.next_tx_frame();
        assert_eq!(tx2, FRAME_ACK);
        assert!(!sd2);
        let _ = st.on_rx_frame(&FRAME_IDLE, sd2);

        // Following IRQ sends our queued HB response (0x0030)
        let (tx3, sd3) = st.next_tx_frame();
        assert_eq!(tx3[0], 0x30);
        assert_eq!(tx3[19], 0x30);
        assert!(sd3);
        let _ = st.on_rx_frame(&FRAME_IDLE, sd3);

        // Next IRQ clocks in VIP's ACK and pops our HB response
        let (tx4, sd4) = st.next_tx_frame();
        assert_eq!(tx4, FRAME_IDLE);
        assert!(!sd4);
        let (rx4, _) = st.on_rx_frame(&FRAME_ACK, sd4);
        assert_eq!(rx4, RxFrame::Ack);
        assert_eq!(st.tx_queue_len(), 0);
    }

    #[test]
    fn safe_shutdown_and_reverse_events_decode() {
        let mut st = VipLinkState::new();
        let sd = VipMessage::empty(MSG_SAFE_SHUTDOWN).encode();
        let (_, evs) = st.on_rx_frame(&sd, false);
        assert!(st.safe_shutdown_seen);
        assert_eq!(
            evs,
            vec![CarEvent::Power(PowerEvent::ShutdownRequested {
                reason: ShutdownReason::AccOff,
                deadline_ms: 3000
            })]
        );

        let rev = VipMessage {
            msg_id: MSG_GPIO_STATUS,
            payload: vec![1, 1, 1, 1, 0, 0, 1, 0],
        }
        .encode();
        let (_, evs2) = st.on_rx_frame(&rev, false);
        assert_eq!(
            evs2,
            vec![
                CarEvent::Camera(CameraEvent::CameraPowerGood { ok: true }),
                CarEvent::Camera(CameraEvent::ReverseChanged {
                    engaged: true,
                    source: ReverseSource::VehicleBus
                }),
            ]
        );

        let acc_off = VipMessage {
            msg_id: MSG_POWER_MODE,
            payload: vec![0x02, 0x00],
        }
        .encode();
        let (_, evs3) = st.on_rx_frame(&acc_off, false);
        assert!(st.acc_off_seen);
        assert_eq!(evs3, vec![CarEvent::Power(PowerEvent::AccChanged { on: false })]);

        let rot = VipMessage {
            msg_id: MSG_COMMANDER_ROTARY_CW,
            payload: vec![2],
        }
        .encode();
        let (_, evs4) = st.on_rx_frame(&rot, false);
        assert_eq!(
            evs4,
            vec![CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 2
            })]
        );

        // SWC Voice / Siri key (0x008f) + VBS_RADIO status (0x0110) decode cleanly
        let voice = VipMessage {
            msg_id: 0x008f,
            payload: vec![1],
        }
        .encode();
        let (_, evs5) = st.on_rx_frame(&voice, false);
        assert_eq!(
            evs5,
            vec![CarEvent::Input(InputEvent::Button {
                key: CarKey::SwcVoice,
                pressed: true,
            })]
        );

        let psn = tuner::TauPsnStatus::from_na_tuned(
            greenlight_hal::TunerBand::Fm,
            89_900,
            tuner::RADIO_MODE_NORMAL,
            Some("WORT    "),
        )
        .to_vip_message()
        .encode();
        let stereo = tuner::TauRadioStatus {
            ant_b_status: None,
            stereo: Some(true),
            preset_channel: None,
        }
        .to_vip_message()
        .encode();
        let rssi = tuner::TauTestModeMetrics {
            electric_strength: 91,
            offset: 0,
            contiguity: 0,
            multipath: 0,
            quality: 91,
            auto_gain: 0,
            pilot: 1,
        }
        .to_vip_message()
        .encode();
        // Verified VBS_RADIO 0x0198/0x0196/0x01b5 stays gated OFF by default on live VIP RX until vehicle TAU test.
        let (_, evs6_gated) = st.on_rx_frame(&psn, false);
        assert!(evs6_gated.is_empty());

        st.set_vip_radio_rx_enabled(true);
        let (_, evs6_psn) = st.on_rx_frame(&psn, false);
        assert_eq!(
            evs6_psn,
            vec![CarEvent::Tuner(TunerEvent::Tuned {
                band: greenlight_hal::TunerBand::Fm,
                freq_khz: 89_900,
                station_name: Some("WORT".into()),
                stereo: false,
                signal_strength: 0,
            })]
        );
        let (_, evs6_st) = st.on_rx_frame(&stereo, false);
        assert_eq!(
            evs6_st,
            vec![CarEvent::Tuner(TunerEvent::Tuned {
                band: greenlight_hal::TunerBand::Fm,
                freq_khz: 89_900,
                station_name: Some("WORT".into()),
                stereo: true,
                signal_strength: 0,
            })]
        );
        let (_, evs6_rssi) = st.on_rx_frame(&rssi, false);
        assert_eq!(
            evs6_rssi,
            vec![CarEvent::Tuner(TunerEvent::Tuned {
                band: greenlight_hal::TunerBand::Fm,
                freq_khz: 89_900,
                station_name: Some("WORT".into()),
                stereo: true,
                signal_strength: 91,
            })]
        );
    }

    #[test]
    fn rotary_zero_step_empty_clamping_and_full_duplex_burst_no_dropped_ticks() {
        let mut st = VipLinkState::new();

        // Explicit zero-step payload [0x00] MUST NOT emit a phantom rotary tick!
        let zero_cw = VipMessage {
            msg_id: MSG_COMMANDER_ROTARY_CW,
            payload: vec![0],
        }
        .encode();
        let (_, evs_zero) = st.on_rx_frame(&zero_cw, false);
        assert!(evs_zero.is_empty());

        let zero_ccw = VipMessage {
            msg_id: MSG_COMMANDER_ROTARY_CCW,
            payload: vec![0],
        }
        .encode();
        assert!(st.on_rx_frame(&zero_ccw, false).1.is_empty());

        // Empty payload (len 0) -> 1 detent tick; corrupt high byte -> clamped to 16
        let empty_cw = VipMessage::empty(MSG_COMMANDER_ROTARY_CW).encode();
        assert_eq!(
            st.on_rx_frame(&empty_cw, false).1,
            vec![CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 1
            })]
        );
        let huge_ccw = VipMessage {
            msg_id: MSG_COMMANDER_ROTARY_CCW,
            payload: vec![250],
        }
        .encode();
        assert_eq!(
            st.on_rx_frame(&huge_ccw, false).1,
            vec![CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: -VIP_MAX_ROTARY_STEPS_PER_FRAME
            })]
        );

        // Full-duplex fast rotation burst interleaved with outbound TX heartbeat + bad-checksum NACK retry:
        // verify ZERO rotary ticks are dropped!
        let mut st2 = VipLinkState::new();
        st2.enqueue_heartbeat();

        // IRQ 1: i.MX6 transmits HB_RESP while VIP simultaneously sends CW [1]
        let (tx1, sd1) = st2.next_tx_frame();
        assert!(sd1);
        assert_eq!(tx1[0], MSG_HB_RESP as u8);
        let cw1 = VipMessage {
            msg_id: MSG_COMMANDER_ROTARY_CW,
            payload: vec![1],
        }
        .encode();
        let (_, e1) = st2.on_rx_frame(&cw1, sd1);
        assert_eq!(
            e1,
            vec![CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 1
            })]
        );

        // IRQ 2: i.MX6 sends FRAME_ACK for CW [1] while VIP simultaneously sends CW [2]
        let (tx2, sd2) = st2.next_tx_frame();
        assert_eq!(tx2, FRAME_ACK);
        assert!(!sd2);
        let cw2 = VipMessage {
            msg_id: MSG_COMMANDER_ROTARY_CW,
            payload: vec![2],
        }
        .encode();
        let (_, e2) = st2.on_rx_frame(&cw2, sd2);
        assert_eq!(
            e2,
            vec![CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 2
            })]
        );

        // IRQ 3: i.MX6 sends FRAME_ACK for CW [2], VIP sends corrupted CW [1] -> triggers NACK
        let (tx3, sd3) = st2.next_tx_frame();
        assert_eq!(tx3, FRAME_ACK);
        let mut bad_cw = cw1;
        bad_cw[19] ^= 0xff;
        let (rx3, e3) = st2.on_rx_frame(&bad_cw, sd3);
        assert!(matches!(rx3, RxFrame::BadChecksum { .. }));
        assert!(e3.is_empty());

        // IRQ 4: i.MX6 sends FRAME_NACK and VIP retransmits valid CW [1] -> tick recovered!
        let (tx4, sd4) = st2.next_tx_frame();
        assert_eq!(tx4, FRAME_NACK);
        let (_, e4) = st2.on_rx_frame(&cw1, sd4);
        assert_eq!(
            e4,
            vec![CarEvent::Input(InputEvent::Rotary {
                id: RotaryId::Commander,
                delta: 1
            })]
        );
    }

    #[test]
    fn overlapping_buttons_and_spurious_release_frames_handled_cleanly() {
        let mut st = VipLinkState::new();

        // Stray MSG_ALL_BUTTONS_RELEASED (0x008a) during idle/rotation emits ZERO events
        let all_rel = VipMessage::empty(MSG_ALL_BUTTONS_RELEASED).encode();
        assert!(st.on_rx_frame(&all_rel, false).1.is_empty());

        // Overlapping presses: CommanderPush (0x009e) + CommanderRight (0x00a1)
        let push_dn = VipMessage {
            msg_id: 0x009e,
            payload: vec![1],
        }
        .encode();
        let right_dn = VipMessage {
            msg_id: 0x00a1,
            payload: vec![1],
        }
        .encode();
        assert_eq!(
            st.on_rx_frame(&push_dn, false).1,
            vec![CarEvent::Input(InputEvent::Button {
                key: CarKey::CommanderPush,
                pressed: true
            })]
        );
        // Duplicate key-down bounce while already pressed is deduplicated!
        assert!(st.on_rx_frame(&push_dn, false).1.is_empty());

        assert_eq!(
            st.on_rx_frame(&right_dn, false).1,
            vec![CarEvent::Input(InputEvent::Button {
                key: CarKey::CommanderRight,
                pressed: true
            })]
        );
        assert_eq!(
            st.pressed_buttons(),
            &[CarKey::CommanderPush, CarKey::CommanderRight]
        );

        // MSG_ALL_BUTTONS_RELEASED releases BOTH keys cleanly (no stuck Push!)
        let (_, rel_evs) = st.on_rx_frame(&all_rel, false);
        assert_eq!(
            rel_evs,
            vec![
                CarEvent::Input(InputEvent::Button {
                    key: CarKey::CommanderPush,
                    pressed: false
                }),
                CarEvent::Input(InputEvent::Button {
                    key: CarKey::CommanderRight,
                    pressed: false
                }),
            ]
        );
        assert!(st.pressed_buttons().is_empty());

        // Subsequent redundant explicit release [0x00] emits ZERO spurious release frames!
        let push_up = VipMessage {
            msg_id: 0x009e,
            payload: vec![0],
        }
        .encode();
        assert!(st.on_rx_frame(&push_up, false).1.is_empty());
    }

    #[test]
    fn fmvss111_powerdown_guard_inhibits_shutdown_while_reverse_engaged() {
        // Never allow Safe_Shutdown or ACC-OFF powerdown while Reverse is active!
        assert!(!should_trigger_powerdown(true, true, false, true));
        assert!(!should_trigger_powerdown(true, false, true, true));
        assert!(!should_trigger_powerdown(true, true, true, true));

        // Proceeds immediately once Reverse disengages (and never if handle_shutdown == false)
        assert!(should_trigger_powerdown(true, true, false, false));
        assert!(should_trigger_powerdown(true, false, true, false));
        assert!(!should_trigger_powerdown(true, false, false, false));
        assert!(!should_trigger_powerdown(false, true, true, false));
    }

    #[test]
    fn p0_1_fmvss111_acc_recovery_clears_safe_shutdown_and_reverse_sources_or_independently() {
        let mut st = VipLinkState::new();

        // 1. Safe_Shutdown during Reverse -> ACC ON (0x0044=[0x01]) -> shift out of Reverse:
        //    MUST clear safe_shutdown_seen so exiting Reverse does NOT shut down while driving!
        let gpio_rev_on = VipMessage {
            msg_id: MSG_GPIO_STATUS,
            payload: vec![0, 1, 0, 1],
        }
        .encode();
        let _ = st.on_rx_frame(&gpio_rev_on, false);
        assert!(st.is_bus_reverse_engaged());

        let sd = VipMessage::empty(MSG_SAFE_SHUTDOWN).encode();
        let _ = st.on_rx_frame(&sd, false);
        assert!(st.safe_shutdown_seen);
        assert!(!should_trigger_powerdown(
            true,
            st.safe_shutdown_seen,
            false,
            st.is_bus_reverse_engaged()
        ));

        let acc_on = VipMessage {
            msg_id: MSG_POWER_MODE,
            payload: vec![0x01, 0x00],
        }
        .encode();
        let _ = st.on_rx_frame(&acc_on, false);
        assert!(!st.safe_shutdown_seen);
        assert!(!st.acc_off_seen);

        // 2. Lagging 0x0118[1]=0 while 0x00c0[3]=1 MUST NOT cancel Reverse!
        let lamp_off = VipMessage {
            msg_id: MSG_REVERSE_LAMP,
            payload: vec![0x00, 0x00],
        }
        .encode();
        let (_, evs_lag) = st.on_rx_frame(&lamp_off, false);
        assert!(evs_lag.is_empty());
        assert!(st.is_bus_reverse_engaged());

        // Shifting out of Reverse (0x00c0[3]=0) emits ReverseChanged(false) and does NOT trigger powerdown!
        let gpio_rev_off = VipMessage {
            msg_id: MSG_GPIO_STATUS,
            payload: vec![0, 1, 0, 0],
        }
        .encode();
        let (_, evs_exit) = st.on_rx_frame(&gpio_rev_off, false);
        assert!(!st.is_bus_reverse_engaged());
        assert!(evs_exit.contains(&CarEvent::Camera(CameraEvent::ReverseChanged {
            engaged: false,
            source: ReverseSource::VehicleBus,
        })));
        assert!(!should_trigger_powerdown(
            true,
            st.safe_shutdown_seen,
            false,
            st.is_bus_reverse_engaged()
        ));

        // 3. Symmetric check: 0x0118[1]=1 stays active across 0x00c0[3]=0, and Ignition Run (0x00e2=[1])
        //    also clears latched safe_shutdown_seen & acc_off_seen.
        let lamp_on = VipMessage {
            msg_id: MSG_REVERSE_LAMP,
            payload: vec![0x00, 0x01],
        }
        .encode();
        let (_, evs_lamp_on) = st.on_rx_frame(&lamp_on, false);
        assert_eq!(
            evs_lamp_on,
            vec![CarEvent::Camera(CameraEvent::ReverseChanged {
                engaged: true,
                source: ReverseSource::VehicleBus,
            })]
        );
        let (_, evs_gpio_zero) = st.on_rx_frame(&gpio_rev_off, false);
        assert!(!evs_gpio_zero.iter().any(|e| matches!(
            e,
            CarEvent::Camera(CameraEvent::ReverseChanged { engaged: false, .. })
        )));
        assert!(st.is_bus_reverse_engaged());

        let acc_off = VipMessage {
            msg_id: MSG_SYS_POWER_STATE,
            payload: vec![0x02, 0x00],
        }
        .encode();
        let _ = st.on_rx_frame(&acc_off, false);
        let _ = st.on_rx_frame(&sd, false);
        assert!(st.acc_off_seen && st.safe_shutdown_seen);

        let ign_run = VipMessage {
            msg_id: MSG_CAN_IGNITION,
            payload: vec![0x01],
        }
        .encode();
        let _ = st.on_rx_frame(&ign_run, false);
        assert!(!st.safe_shutdown_seen);
        assert!(!st.acc_off_seen);
    }

    #[test]
    fn atod_0081_0083_capture_and_explicit_calibration_fail_closed() {
        let mut st = VipLinkState::new();
        assert_eq!(st.atod_frames_rx, 0);
        assert!(st.last_atod_sample().is_none());
        assert!(!st.is_atod_calibrated());

        // Empty ATOD payload is rejected cleanly
        let empty = VipMessage::empty(MSG_ATOD_RESPONSE_1).encode();
        let (_, evs0) = st.on_rx_frame(&empty, false);
        assert!(evs0.is_empty());
        assert_eq!(st.atod_frames_rx, 0);
        assert!(st.last_atod_sample().is_none());

        // Valid 0x0081 LE 10-bit ADC sample while uncalibrated: captured raw, ZERO HAL event!
        let frame_81 = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_1,
            payload: vec![0x00, 0x03, 0xaa],
        }
        .encode();
        let (_, evs1) = st.on_rx_frame(&frame_81, false);
        assert!(evs1.is_empty());
        assert_eq!(st.atod_frames_rx, 1);
        let s1 = st.last_atod_sample().expect("captured 0x0081 ATOD sample");
        assert_eq!(s1.msg_id, MSG_ATOD_RESPONSE_1);
        assert_eq!(s1.payload_bytes(), &[0x00, 0x03, 0xaa]);
        assert_eq!(s1.raw_u16(0, false), Some(768));

        let cal = AtodCalibration {
            msg_id: MSG_ATOD_RESPONSE_1,
            byte_offset: 0,
            width: AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            numerator_mv: 16_000,
            denominator: 1024,
            offset_mv: 300,
            min_valid_mv: 5_000,
            max_valid_mv: 20_000,
        };
        assert_eq!(s1.to_millivolts(&cal), Some(12_300));

        // 0x0083 BE sample at offset 1: 0x0300 = 768 counts -> 12300 mV
        let frame_83 = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_2,
            payload: vec![0x01, 0x03, 0x00],
        }
        .encode();
        let _ = st.on_rx_frame(&frame_83, false);
        assert_eq!(st.atod_frames_rx, 2);
        let s2 = st.last_atod_sample().expect("captured 0x0083 ATOD sample");
        assert_eq!(s2.msg_id, MSG_ATOD_RESPONSE_2);
        // Mismatched msg_id (0x0081 cal applied to 0x0083 sample) MUST fail closed!
        assert_eq!(s2.to_millivolts(&cal), None);

        let cal_be = AtodCalibration {
            msg_id: MSG_ATOD_RESPONSE_2,
            byte_offset: 1,
            width: AtodSampleWidth::U16(AtodByteOrder::BigEndian),
            ..cal
        };
        assert_eq!(s2.to_millivolts(&cal_be), Some(12_300));

        // Fail-closed checks: zero denominator, out-of-bounds offset, and out-of-range mV
        assert_eq!(
            s2.to_millivolts(&AtodCalibration {
                denominator: 0,
                ..cal_be
            }),
            None
        );
        assert_eq!(
            s2.to_millivolts(&AtodCalibration {
                byte_offset: 2,
                ..cal_be
            }),
            None
        );
        assert_eq!(
            s2.to_millivolts(&AtodCalibration {
                min_valid_mv: 13_000,
                ..cal_be
            }),
            None
        );
    }

    #[test]
    fn atod_two_point_calibration_emits_hal_battery_voltage_mv_and_rejects_faults() {
        // DPS-150 two-point calibration: 11.500 V -> raw 652, 14.200 V -> raw 805 (~17.647 mV/LSB)
        let cal = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_1,
            2,
            AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            652,
            11_500,
            805,
            14_200,
        )
        .unwrap();
        assert!(cal.is_valid());
        assert!((cal.raw_to_mv(652).unwrap() as i32 - 11_500).abs() <= 5);
        assert!((cal.raw_to_mv(805).unwrap() as i32 - 14_200).abs() <= 5);
        let mid_mv = cal.raw_to_mv(714).unwrap();
        assert!((mid_mv as i32 - 12_594).abs() <= 15);

        // JSON roundtrip for Layer-1 bench calibration config persistence
        let json = serde_json::to_string(&cal).unwrap();
        let back: AtodCalibration = serde_json::from_str(&json).unwrap();
        assert_eq!(cal, back);

        // Pegged 0xFFFF ADC fault (> 20_000 mV) returns None fail-closed
        assert_eq!(cal.raw_to_mv(0xffff), None);
        let fault_payload = [0x00, 0x01, 0xff, 0xff];
        let fault_reading = decode_atod_frame(MSG_ATOD_RESPONSE_1, &fault_payload, Some(&cal)).unwrap();
        assert_eq!(fault_reading.raw_adc, 0xffff);
        assert_eq!(fault_reading.voltage_mv, None);

        // Negative decoded voltage returns None
        let neg_cal = AtodCalibration {
            msg_id: MSG_ATOD_RESPONSE_1,
            byte_offset: 0,
            width: AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
            numerator_mv: 10_000,
            denominator: 1_000,
            offset_mv: -5_000,
            min_valid_mv: 0,
            max_valid_mv: MAX_PLAUSIBLE_BATTERY_MV,
        };
        assert_eq!(neg_cal.raw_to_mv(0), None);

        // Zero scale rejected
        let zero_scale = AtodCalibration {
            numerator_mv: 0,
            ..neg_cal
        };
        assert!(!zero_scale.is_valid());
        assert_eq!(zero_scale.raw_to_mv(500), None);

        // byte_offset = usize::MAX does not panic/overflow
        let overflow_cal = AtodCalibration {
            byte_offset: usize::MAX,
            ..cal
        };
        assert!(!overflow_cal.is_valid());
        assert_eq!(
            decode_atod_frame(MSG_ATOD_RESPONSE_1, &[0x01, 0x02, 0x03, 0x04], Some(&overflow_cal)),
            None
        );

        // Reject non-ATOD msg_id, U8 raw_high > 255, and out-of-bounds offset
        assert!(
            AtodCalibration::from_two_points(
                MSG_POWER_HOLD,
                0,
                AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
                650,
                11_500,
                800,
                14_200,
            )
            .is_err()
        );
        assert!(
            AtodCalibration::from_two_points(
                MSG_ATOD_RESPONSE_1,
                0,
                AtodSampleWidth::U8,
                100,
                11_500,
                300,
                14_200,
            )
            .is_err()
        );
        assert!(
            AtodCalibration::from_two_points(
                MSG_ATOD_RESPONSE_1,
                15,
                AtodSampleWidth::U16(AtodByteOrder::LittleEndian),
                650,
                11_500,
                800,
                14_200,
            )
            .is_err()
        );

        // Uncalibrated decode_atod_frame preserves raw ADC count without guessing mV
        let uncal = decode_atod_frame(MSG_ATOD_RESPONSE_2, &[0x2a, 0x02], None).unwrap();
        assert_eq!(uncal.raw_adc, 0x022a);
        assert_eq!(uncal.voltage_mv, None);

        // Wire into VipLinkState: calibrated 0x0081 emits CarEvent::Power(PowerEvent::BatteryVoltageMv)!
        let mut st = VipLinkState::new();
        // Attempting to install an invalid calibration is ignored fail-closed
        st.set_atod_calibration(Some(zero_scale));
        assert!(!st.is_atod_calibrated());

        st.set_atod_calibration(Some(cal));
        assert!(st.is_atod_calibrated());

        let good_frame = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_1,
            payload: vec![0x00, 0x01, (714u16 & 0xff) as u8, (714u16 >> 8) as u8],
        }
        .encode();
        let (_, evs_good) = st.on_rx_frame(&good_frame, false);
        assert_eq!(
            evs_good,
            vec![CarEvent::Power(PowerEvent::BatteryVoltageMv {
                voltage_mv: mid_mv
            })]
        );

        // Wrong MsgID (0x0083) emits zero BatteryVoltageMv events when calibrated to 0x0081
        let other_frame = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_2,
            payload: vec![0x00, 0x01, (714u16 & 0xff) as u8, (714u16 >> 8) as u8],
        }
        .encode();
        let (_, evs_other) = st.on_rx_frame(&other_frame, false);
        assert!(evs_other.is_empty());

        // Pegged 0xFFFF fault frame on 0x0081 emits zero BatteryVoltageMv events (fail-closed!)
        let fault_frame = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_1,
            payload: fault_payload.to_vec(),
        }
        .encode();
        let (_, evs_fault) = st.on_rx_frame(&fault_frame, false);
        assert!(evs_fault.is_empty());

        // U8 calibration works end-to-end through VipLinkState too
        let cal_u8 = AtodCalibration::from_two_points(
            MSG_ATOD_RESPONSE_2,
            3,
            AtodSampleWidth::U8,
            115,
            11_500,
            142,
            14_200,
        )
        .unwrap();
        st.set_atod_calibration(Some(cal_u8));
        let u8_frame = VipMessage {
            msg_id: MSG_ATOD_RESPONSE_2,
            payload: vec![0xaa, 0xbb, 0xcc, 126],
        }
        .encode();
        let (_, evs_u8) = st.on_rx_frame(&u8_frame, false);
        assert_eq!(
            evs_u8,
            vec![CarEvent::Power(PowerEvent::BatteryVoltageMv {
                voltage_mv: 12_600
            })]
        );
    }

    #[test]
    fn door_unlock_rule_validates_strictly_and_emits_power_event_on_match() {
        // Reserved MsgIDs, zero mask, out-of-range offset, or unmasked expected bits fail closed.
        for bad in [
            DoorUnlockRule {
                msg_id: MSG_ATOD_RESPONSE_1,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: MSG_SAFE_SHUTDOWN,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: MSG_REVERSE_LAMP,
                byte_offset: 1,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: tuner::MSG_HD_RADIO_STATUS,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: tuner::MSG_AM_SOUND_SELECT,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: tuner::MSG_TAU_SOURCE_CHANGE,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: tuner::MSG_RDS_TEXT_RESP,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: 0x0380,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: 0x02a0,
                byte_offset: 16,
                mask: 0x01,
                expected: 0x01,
            },
            DoorUnlockRule {
                msg_id: 0x02a0,
                byte_offset: 0,
                mask: 0x00,
                expected: 0x00,
            },
            DoorUnlockRule {
                msg_id: 0x02a0,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x02,
            },
            DoorUnlockRule {
                msg_id: 0x0400,
                byte_offset: 0,
                mask: 0x01,
                expected: 0x01,
            },
        ] {
            assert!(!bad.is_valid(), "invalid rule must fail closed: {bad:?}");
            let mut st = VipLinkState::new();
            st.set_door_unlock_rule(Some(bad));
            assert!(st.door_unlock_rule().is_none());
        }

        // Valid custom BCM MsgID matches only when (payload[offset] & mask) == expected.
        let rule = DoorUnlockRule {
            msg_id: 0x02a0,
            byte_offset: 2,
            mask: 0x04,
            expected: 0x04,
        };
        assert!(rule.is_valid());
        let mut st = VipLinkState::new();
        st.set_door_unlock_rule(Some(rule));

        let non_match = VipMessage {
            msg_id: 0x02a0,
            payload: vec![0x00, 0x00, 0x01],
        }
        .encode();
        let (_, evs0) = st.on_rx_frame(&non_match, false);
        assert!(evs0.is_empty());

        let matched = VipMessage {
            msg_id: 0x02a0,
            payload: vec![0x00, 0x00, 0x05],
        }
        .encode();
        let (_, evs1) = st.on_rx_frame(&matched, false);
        assert_eq!(evs1, vec![CarEvent::Power(PowerEvent::DoorUnlockWake)]);
    }
}
