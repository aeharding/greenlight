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
    AudioEvent, AudioStream, CameraEvent, CarEvent, CarKey, IgnitionState, InputEvent,
    MAX_PLAUSIBLE_BATTERY_MV, PowerEvent, ReverseSource, RotaryId, ShutdownReason, TunerBand,
    TunerEvent, VehicleEvent,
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
/// Verified TAU/Bose `AMP_Status_2` (`libjcimod_can.so::MODCAN_DataReadyToParse_Private @ 0x19a1c`,
/// `VBS_BUS_CAN_AMP_Status @ 0x16bcc..0x17b9c`, and real Mazda3 capture): 2B continuation PID mask
/// bits `0..12` (bit 0 `AMP_EVENT_MUTE`, bit 1 `AMP_SW_MUTE`, bit 2 `AMP_SYSTEM_MUTE`,
/// bit 5 `AMP_BTHF_VOL` flag, bit 6 `AMP_RINGTONE_VOL` flag, bit 7 `AMP_NAVI_VOL` flag,
/// bit 11 `AMP_VOL` `0..=63`).
pub const MSG_AMP_STATUS_2: u16 = 0x019b;
/// Verified TAU/Bose `AMP_Status_1` (`libjcimod_can.so` + real Mazda3 capture: 2B continuation
/// PID mask bits `0..8`: AudioPilot, Centerpoint, AmpTypes `1=Bose`, Bass, Treble, Balance, Fader, ASL).
pub const MSG_AMP_STATUS_1: u16 = 0x019c;
/// Verified TAU/Bose `EntertainmentMuteStatus` (`1B`: `0x01` = unmuted, `0x02` = muted).
pub const MSG_ENTERTAINMENT_MUTE_STATUS: u16 = 0x01aa;
/// Verified VIP `LastModeStatus` (`libjcimod_am.so::VBS_AM_ReceiveHandler @ 0xb15c`, 8B response to `0x0241`).
pub const MSG_LAST_MODE_STATUS: u16 = 0x0242;
/// Maximum external Mazda TAU/Bose amplifier volume step (`0..=63`).
pub const AMP_MAX_VOLUME: u8 = 63;

/// Parse a 1- or 2-byte LSB-first 7-bit continuation PID bitmask (`libjcimod_can.so`).
/// Returns `(mask16, header_len_bytes)` or `None` if the slice is truncated.
pub fn parse_continuation_pid_mask(data: &[u8]) -> Option<(u16, usize)> {
    let b0 = *data.first()?;
    if (b0 & 0x80) != 0 {
        let b1 = *data.get(1)?;
        let mask = ((b0 & 0x7f) as u16) | (((b1 & 0x7f) as u16) << 7);
        Some((mask, 2))
    } else {
        Some(((b0 & 0x7f) as u16, 1))
    }
}

/// Decoded `0x019b` (`AMP_Status_2`) TAU/Bose live amplifier volume, mute & active-group state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AmpStatus2 {
    pub event_mute: Option<bool>,
    pub sw_mute: Option<bool>,
    pub system_mute: Option<bool>,
    /// Bit 5 (`0xa0b1` `AMP_BTHF_VOL`): boolean active-group flag (`1` when TAU volume targets BTHF/Call).
    pub bthf_vol_active: Option<bool>,
    /// Bit 6 (`0xa0b2` `AMP_RINGTONE_VOL`): boolean active-group flag (`1` when TAU volume targets Ringtone/Siri prompt).
    pub ringtone_vol_active: Option<bool>,
    /// Bit 7 (`0xa0b3` `AMP_NAVI_VOL`): boolean active-group flag (`1` when TAU volume targets Navigation interrupt).
    pub navi_vol_active: Option<bool>,
    pub volume: Option<u8>,
}

/// Resolve the authoritative [`AudioStream`] for a TAU/Bose `0x019b` volume update in exact Stock
/// `libjcimod_can.so::VBS_BUS_CAN_AMP_Status @ 0x17578..0x17b9c` priority order:
/// `bit 7 NAVI` -> `bit 5 BTHF` -> `bit 6 RINGTONE` -> default `Media`.
pub const fn resolve_amp_volume_stream(
    navi_active: bool,
    bthf_active: bool,
    ringtone_active: bool,
) -> AudioStream {
    if navi_active {
        AudioStream::Navigation
    } else if bthf_active {
        AudioStream::Telephony
    } else if ringtone_active {
        AudioStream::Voice
    } else {
        AudioStream::Media
    }
}

/// Decode verified Mazda Gen-1 `0x019b` (`AMP_Status_2`, bits `0..12`).
/// Fails closed (`None`) if the payload is truncated before all set bits in `0..12`.
pub fn decode_amp_status_2(payload: &[u8]) -> Option<AmpStatus2> {
    let (mask, mut idx) = parse_continuation_pid_mask(payload)?;
    let mut out = AmpStatus2::default();
    for bit in 0u16..12 {
        if (mask & (1u16 << bit)) != 0 {
            let val = *payload.get(idx)?;
            idx += 1;
            match bit {
                0 => out.event_mute = Some(val != 0),
                1 => out.sw_mute = Some(val != 0),
                2 => out.system_mute = Some(val != 0),
                5 => out.bthf_vol_active = Some(val != 0),
                6 => out.ringtone_vol_active = Some(val != 0),
                7 => out.navi_vol_active = Some(val != 0),
                11 => out.volume = Some(val.min(AMP_MAX_VOLUME)),
                _ => {}
            }
        }
    }
    Some(out)
}

/// Decoded `0x019c` (`AMP_Status_1`) TAU/Bose amplifier capabilities & tone settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AmpStatus1 {
    pub audio_pilot: Option<u8>,
    pub centerpoint: Option<u8>,
    /// `1` = Bose external amplifier.
    pub amp_type: Option<u8>,
    pub bass: Option<u8>,
    pub treble: Option<u8>,
    pub balance: Option<u8>,
    pub fader: Option<u8>,
    pub asl: Option<u8>,
}

impl AmpStatus1 {
    pub const fn is_bose(self) -> bool {
        matches!(self.amp_type, Some(1))
    }
}

/// Decode verified Mazda Gen-1 `0x019c` (`AMP_Status_1`, bits `0..8`).
/// Fails closed (`None`) if the payload is truncated before all set bits in `0..8`.
pub fn decode_amp_status_1(payload: &[u8]) -> Option<AmpStatus1> {
    let (mask, mut idx) = parse_continuation_pid_mask(payload)?;
    let mut out = AmpStatus1::default();
    for bit in 0u16..8 {
        if (mask & (1u16 << bit)) != 0 {
            let val = *payload.get(idx)?;
            idx += 1;
            match bit {
                0 => out.audio_pilot = Some(val),
                1 => out.centerpoint = Some(val),
                2 => out.amp_type = Some(val),
                3 => out.bass = Some(val),
                4 => out.treble = Some(val),
                5 => out.balance = Some(val),
                6 => out.fader = Some(val),
                7 => out.asl = Some(val),
                _ => {}
            }
        }
    }
    Some(out)
}

/// Decode verified Mazda Gen-1 `0x01aa` (`EntertainmentMuteStatus`: `0x01`=unmuted, `0x02`=muted).
pub fn decode_entertainment_mute_status(payload: &[u8]) -> Option<bool> {
    match *payload.first()? {
        0x01 => Some(false),
        0x02 => Some(true),
        _ => None,
    }
}

/// Decoded `0x0242` (`LastModeStatus`, 8 bytes, `libjcimod_am.so::VBS_AM_ReceiveHandler @ 0xb15c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LastModeStatus {
    /// `byte[0]`: VIP persisted EntertainmentMuteStatus (`0x01` = unmuted, `0x02` = muted).
    pub entertainment_mute_raw: u8,
    pub last_active_src: u8,
    pub last_prev_src: u8,
    pub last_broadcast_src: u8,
    pub current_src: u8,
    pub cd_status: u8,
    pub cd_disk_type: u8,
    pub aux_status: u8,
}

impl LastModeStatus {
    /// Decoded Entertainment Mute state (`0x01` = unmuted, `0x02` = muted), matching `0x01aa`.
    pub fn entertainment_muted(&self) -> Option<bool> {
        decode_entertainment_mute_status(&[self.entertainment_mute_raw])
    }
}

/// Decode verified Mazda Gen-1 `0x0242` (`LastModeStatus`, 8 bytes). Fails closed on truncated frames.
pub fn decode_last_mode_status(payload: &[u8]) -> Option<LastModeStatus> {
    if payload.len() < 8 {
        return None;
    }
    Some(LastModeStatus {
        entertainment_mute_raw: payload[0],
        last_active_src: payload[1],
        last_prev_src: payload[2],
        last_broadcast_src: payload[3],
        current_src: payload[4],
        cd_status: payload[5],
        cd_disk_type: payload[6],
        aux_status: payload[7],
    })
}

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
            AtodSampleWidth::U16(order) => {
                let end = byte_offset.checked_add(2)?;
                let pair: [u8; 2] = bytes.get(byte_offset..end)?.try_into().ok()?;
                Some(match order {
                    AtodByteOrder::LittleEndian => u16::from_le_bytes(pair),
                    AtodByteOrder::BigEndian => u16::from_be_bytes(pair),
                })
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

/// Mazda Skyactiv VBS `0x0100` (`MSG_WHEEL_SPEED`) zero-speed raw offset (`10,000` = `0.00 km/h`,
/// `0.01 km/h/LSB`). Verified on real Mazda3 Drive #2..#8 captures (`0f 1027 1027 1027 1027`).
pub const WHEEL_SPEED_ZERO_OFFSET: u16 = 10_000;
/// Maximum valid raw wheel speed sample (`40,000` = `0x9c40` = `300.00 km/h`; values above are
/// SNA/fault). Verified in Stock 74.00.324A `libjcimod_vdt.so::VBS_VDT_Set_L_FrntWhlSped @ 0x1db6c`.
pub const WHEEL_SPEED_MAX_VALID: u16 = 40_000;

/// Decode Mazda Gen-1 VBS `MSG_WHEEL_SPEED` (`0x0100`) payload into average vehicle speed in
/// tenths of km/h (`kph_x10`).
///
/// Wire format verified in Stock 74.00.324A `libjcimod_can.so::VBS_BUS_CAN_WheelSpeed @ 0x2a65c`
/// and live Mazda3 captures:
/// - `payload[0]`: 1-byte PID bitmask (`bit 0` = FL, `bit 1` = FR, `bit 2` = RL, `bit 3` = RR)
/// - `payload[1..]`: packed 16-bit LE unsigned wheel speeds for each set bit (`0.01 km/h/LSB`,
///   offset `-100.00 km/h`, i.e. `0x2710 = 10,000` = `0.00 km/h`, max valid `0x9c40 = 40,000`).
pub fn decode_wheel_speed_kph_x10(payload: &[u8]) -> Option<u16> {
    let &mask = payload.first()?;
    let active_mask = mask & 0x0f;
    if active_mask == 0 {
        return None;
    }
    let mut off = 1usize;
    let mut sum_hundredths: u32 = 0;
    let mut valid_count: u32 = 0;
    for bit in 0..4u8 {
        if (active_mask & (1 << bit)) == 0 {
            continue;
        }
        if off + 2 > payload.len() {
            return None;
        }
        let raw = u16::from_le_bytes([payload[off], payload[off + 1]]);
        off += 2;
        if raw <= WHEEL_SPEED_MAX_VALID {
            sum_hundredths += u32::from(raw.abs_diff(WHEEL_SPEED_ZERO_OFFSET));
            valid_count += 1;
        }
    }
    if valid_count == 0 {
        return None;
    }
    let avg_hundredths = (sum_hundredths + valid_count / 2) / valid_count;
    Some(((avg_hundredths + 5) / 10).min(u32::from(u16::MAX)) as u16)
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
    hw_reverse_engaged: bool,
    desired_cam_pwr_en: Option<bool>,
    last_wheel_speed_kph_x10: Option<u16>,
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
    last_amp_vol: Option<u8>,
    last_amp_media_vol: Option<u8>,
    last_amp_nav_vol: Option<u8>,
    last_amp_voice_vol: Option<u8>,
    last_amp_call_vol: Option<u8>,
    last_amp_sw_mute: bool,
    last_amp_sys_mute: bool,
    last_amp_muted: bool,
    last_amp_bthf_vol: bool,
    last_amp_ringtone_vol: bool,
    last_amp_navi_vol: bool,
    last_amp_status_1: Option<AmpStatus1>,
    last_mode_status: Option<LastModeStatus>,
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
            hw_reverse_engaged: false,
            desired_cam_pwr_en: None,
            last_wheel_speed_kph_x10: None,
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
            last_amp_vol: None,
            last_amp_media_vol: None,
            last_amp_nav_vol: None,
            last_amp_voice_vol: None,
            last_amp_call_vol: None,
            last_amp_sw_mute: false,
            last_amp_sys_mute: false,
            last_amp_muted: false,
            last_amp_bthf_vol: false,
            last_amp_ringtone_vol: false,
            last_amp_navi_vol: false,
            last_amp_status_1: None,
            last_mode_status: None,
            pressed_buttons: Vec::with_capacity(4),
        }
    }

    /// Last decoded `0x019c` (`AMP_Status_1`) frame (e.g. Bose external amplifier detection).
    pub fn amp_status_1(&self) -> Option<AmpStatus1> {
        self.last_amp_status_1
    }

    /// Last decoded `0x0242` (`LastModeStatus`) frame returned by VIP NVRAM.
    pub fn last_mode_status(&self) -> Option<LastModeStatus> {
        self.last_mode_status
    }

    /// Authoritative active volume stream from sticky `0x019b` group flags (`NAVI > BTHF > RINGTONE > Media`).
    pub const fn active_amp_volume_stream(&self) -> AudioStream {
        resolve_amp_volume_stream(
            self.last_amp_navi_vol,
            self.last_amp_bthf_vol,
            self.last_amp_ringtone_vol,
        )
    }

    const fn last_amp_vol_for_stream(&self, stream: AudioStream) -> Option<u8> {
        match stream {
            AudioStream::Media => self.last_amp_media_vol,
            AudioStream::Navigation | AudioStream::Chime => self.last_amp_nav_vol,
            AudioStream::Voice => self.last_amp_voice_vol,
            AudioStream::Telephony => self.last_amp_call_vol,
        }
    }

    fn set_last_amp_vol_for_stream(&mut self, stream: AudioStream, vol: u8) {
        match stream {
            AudioStream::Media => self.last_amp_media_vol = Some(vol),
            AudioStream::Navigation | AudioStream::Chime => self.last_amp_nav_vol = Some(vol),
            AudioStream::Voice => self.last_amp_voice_vol = Some(vol),
            AudioStream::Telephony => self.last_amp_call_vol = Some(vol),
        }
    }

    /// True if either VehicleBus Reverse indicator (`0x00c0[3]` or `0x0118[1]`) is currently active.
    pub fn is_bus_reverse_engaged(&self) -> bool {
        self.gpio_status_reverse || self.reverse_lamp_active
    }

    /// Mirror direct SoC `GPIO43` (`DI_VIP_SHIFTR`) Reverse state into the VIP link state so
    /// cold-boot `MSG_SYS_HELLO` (`0x0002`) never disables `MSG_CAM_PWR_EN` while Reverse is active.
    pub fn set_hw_reverse_engaged(&mut self, engaged: bool) {
        self.hw_reverse_engaged = engaged;
    }

    /// Mirror smart `0x004b` `DO_CAM_PWR_EN` policy target into the VIP link state so cold-boot
    /// `MSG_SYS_HELLO` (`0x0002`) keeps camera power ON during the Stock 30s boot detection window
    /// without power-glitching the OEM camera ISP (Reverse always forces `'1'` fail-safe).
    pub fn set_desired_cam_pwr_en(&mut self, enabled: Option<bool>) {
        self.desired_cam_pwr_en = enabled;
    }

    /// Latest decoded vehicle speed (`kph_x10`) from VBS `MSG_WHEEL_SPEED` (`0x0100`).
    pub fn wheel_speed_kph_x10(&self) -> Option<u16> {
        self.last_wheel_speed_kph_x10
    }

    /// True if either VehicleBus Reverse or direct hardware `GPIO43` Reverse is active.
    pub fn is_any_reverse_engaged(&self) -> bool {
        self.is_bus_reverse_engaged() || self.hw_reverse_engaged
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

    fn push_tuner_event(&self, events: &mut Vec<CarEvent>) {
        if let (Some(band), Some(freq_khz)) = (self.tuner_band, self.tuner_freq_khz) {
            events.push(CarEvent::Tuner(TunerEvent::Tuned {
                band,
                freq_khz,
                station_name: self.tuner_ps_name.clone(),
                stereo: self.tuner_stereo,
                signal_strength: self.tuner_signal_strength,
            }));
        }
    }

    /// Process the 20-byte RX buffer returned from `SPI_Transfer` and translate
    /// recognized messages into standardized Open Car HAL `CarEvent`s.
    pub fn on_rx_frame(
        &mut self,
        raw: &[u8; VIP_FRAME_LEN],
        sent_data: bool,
    ) -> (RxFrame, Vec<CarEvent>) {
        let decoded = decode_rx(raw);
        let pop_in_flight = self.awaiting_ack
            && self.in_flight.is_some()
            && (matches!(decoded, RxFrame::Ack) || self.send_count > 1);
        let mut events = Vec::new();

        match &decoded {
            RxFrame::Idle => {
                self.tx_ctrl_kind = 0;
            }
            RxFrame::Ack => {
                self.rx_acks += 1;
                self.tx_ctrl_kind = 0;
            }
            RxFrame::Nack => {
                self.rx_nacks += 1;
                self.tx_ctrl_kind = 0;
            }
            RxFrame::BadChecksum { .. } => {
                self.rx_bad_checksums += 1;
                self.tx_ctrl_kind = 2; // send NACK next IRQ
            }
            RxFrame::Data(msg) => {
                self.rx_valid_frames += 1;
                self.tx_ctrl_kind = 1; // send ACK next IRQ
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
                // Mirror vim_app / GpioChip.ko: send SPI Comm Ready (0x0160) + sync MIC/CAM defaults,
                // never disabling camera power if Reverse OR smart keep-warm policy wants 0x004b='1'!
                self.enqueue(VipMessage::empty(MSG_SPI_COMM_READY));
                self.enqueue(VipMessage::ascii_bool(MSG_MIC_PWR_EN, true));
                self.enqueue(VipMessage::ascii_bool(
                    MSG_CAM_PWR_EN,
                    self.is_any_reverse_engaged() || self.desired_cam_pwr_en.unwrap_or(false),
                ));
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
            MSG_COMMANDER_ROTARY_CW
            | MSG_COMMANDER_ROTARY_CCW
            | MSG_VOLUME_ROTARY_CW
            | MSG_VOLUME_ROTARY_CCW => {
                let steps = decode_rotary_steps(&msg.payload);
                if steps > 0 {
                    let (id, delta) = match msg.msg_id {
                        MSG_COMMANDER_ROTARY_CW => (RotaryId::Commander, steps),
                        MSG_COMMANDER_ROTARY_CCW => (RotaryId::Commander, -steps),
                        MSG_VOLUME_ROTARY_CW => (RotaryId::Volume, steps),
                        _ => (RotaryId::Volume, -steps),
                    };
                    events.push(CarEvent::Input(InputEvent::Rotary { id, delta }));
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
            // Individual Mazda Gen-1 / Volans switch MsgIDs verified in unstripped Stock 74.00.324A
            // `/jci/vim/vim_app` (`keyapp_MsgHandler @ 0x162b8`, `keyapp_ButtonGroupIdToStr @ 0x181f4`,
            // `keyapp_InitKeyCodes @ 0x15a14`, `.data @ 0x30439..0x30460`) + `JCI_KEY_CONFIG.xml`
            // `<CMU_PRODUCTION>` + live Mazda3 Drive #2..#9a captures.
            // Note: Resistor-ladder fault MsgIDs (`0x0095..=0x0097`, `0x00a2..=0x00a4`,
            // `0x00af..=0x00b1` Short-to-Ground / Open) intentionally stay unmapped (`None`).
            0x008b..=0x00bb => {
                let key = match msg.msg_id {
                    // SW1 (Steering Wheel Audio — `<CMU_PRODUCTION>` overrides B1..B6)
                    0x008b => Some(CarKey::SwcVolumeDown), // SW1 B1 = JCI_KEY_VOLUMEDOWN (31)
                    0x008c => Some(CarKey::SwcVolumeUp),   // SW1 B2 = JCI_KEY_VOLUMEUP (30)
                    0x008d => Some(CarKey::SwcTrackNext),  // SW1 B3 = JCI_KEY_NEXT (26, live verified)
                    0x008e => Some(CarKey::SwcTrackPrev),  // SW1 B4 = JCI_KEY_PREVIOUS (27)
                    0x008f => Some(CarKey::Music),         // SW1 B5 = JCI_KEY_MODE (35, Audio Source / Mode)
                    0x0090 => Some(CarKey::SwcMute),       // SW1 B6 = JCI_KEY_MUTE (32)
                    // SW2 (Steering Wheel Voice/Phone `<CMU_PRODUCTION>` B1..B3 + Volans `.data` B4/B6..B10)
                    0x0098 => Some(CarKey::SwcVoice),      // SW2 B1 = JCI_KEY_VR (34, live verified)
                    0x0099 => Some(CarKey::SwcCallAnswer), // SW2 B2 = JCI_KEY_PICKUP (44)
                    0x009a => Some(CarKey::SwcCallHangup), // SW2 B3 = JCI_KEY_HANGUP (45)
                    0x009b => Some(CarKey::Back),          // SW2 B4 = KEY_BACKSPACE (14)
                    0x009d => Some(CarKey::CommanderUp),   // SW2 B6 = KEY_UP (103)
                    0x009e => Some(CarKey::CommanderPush), // SW2 B7 = KEY_ENTER (28)
                    0x009f => Some(CarKey::CommanderDown), // SW2 B8 = KEY_DOWN (108)
                    0x00a0 => Some(CarKey::CommanderLeft), // SW2 B9 = KEY_LEFT (105)
                    0x00a1 => Some(CarKey::CommanderRight), // SW2 B10 = KEY_RIGHT (106)
                    // SW3 (Mazda3 Commander Cluster A — keeps `vim_app` `.data @ 0x3044d..0x30456` defaults)
                    0x00a7 => Some(CarKey::Music), // SW3 B3 = KEY_E (18, JCI_KEY_ENTERTAINMENT, live verified)
                    0x00a8 => Some(CarKey::Nav),   // SW3 B4 = KEY_R (19, JCI_KEY_DRIVERINFO / NAV, live verified Drive #9a)
                    0x00aa => Some(CarKey::CommanderUp),   // SW3 B6 = KEY_UP (103)
                    0x00ab => Some(CarKey::CommanderPush), // SW3 B7 = KEY_ENTER (28, live verified)
                    0x00ac => Some(CarKey::CommanderDown), // SW3 B8 = KEY_DOWN (108, live verified)
                    0x00ad => Some(CarKey::CommanderLeft), // SW3 B9 = KEY_LEFT (105)
                    0x00ae => Some(CarKey::CommanderRight), // SW3 B10 = KEY_RIGHT (106)
                    // SW4 (Mazda3 Commander Cluster B — keeps `vim_app` `.data @ 0x30457..0x30460` defaults)
                    0x00b2 => Some(CarKey::Home),      // SW4 B1 = KEY_HOME (102, live verified)
                    0x00b3 => Some(CarKey::Back),      // SW4 B2 = KEY_BACKSPACE (14, live verified)
                    0x00b4 => Some(CarKey::Nav),       // SW4 B3 = KEY_F1 (59)
                    0x00b5 => Some(CarKey::Music),     // SW4 B4 = KEY_F2 (60)
                    0x00b6 => Some(CarKey::Favorites), // SW4 B5 = KEY_F3 (61)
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
            MSG_WHEEL_SPEED => {
                if let Some(kph_x10) = decode_wheel_speed_kph_x10(&msg.payload) {
                    self.last_wheel_speed_kph_x10 = Some(kph_x10);
                }
            }
            MSG_REVERSE_LAMP => {
                if let Some(&lamp) = msg.payload.get(1) {
                    self.reverse_lamp_active = lamp != 0;
                    self.emit_bus_reverse_edge(events);
                }
            }
            MSG_AMP_STATUS_2 => {
                if let Some(st) = decode_amp_status_2(&msg.payload) {
                    if let Some(bthf) = st.bthf_vol_active {
                        self.last_amp_bthf_vol = bthf;
                    }
                    if let Some(ringtone) = st.ringtone_vol_active {
                        self.last_amp_ringtone_vol = ringtone;
                    }
                    if let Some(navi) = st.navi_vol_active {
                        self.last_amp_navi_vol = navi;
                    }
                    let stream = self.active_amp_volume_stream();
                    if let Some(vol) = st.volume {
                        self.last_amp_vol = Some(vol);
                        self.set_last_amp_vol_for_stream(stream, vol);
                    }
                    if let Some(sw) = st.sw_mute {
                        self.last_amp_sw_mute = sw;
                    }
                    if let Some(sys) = st.system_mute {
                        self.last_amp_sys_mute = sys;
                    }
                    if st.sw_mute.is_some() || st.system_mute.is_some() {
                        self.last_amp_muted = self.last_amp_sw_mute || self.last_amp_sys_mute;
                    }
                    if st.volume.is_some() || st.sw_mute.is_some() || st.system_mute.is_some() {
                        let level = st
                            .volume
                            .or_else(|| self.last_amp_vol_for_stream(stream))
                            .or(self.last_amp_vol)
                            .unwrap_or(0);
                        events.push(CarEvent::Audio(AudioEvent::VolumeChanged {
                            level,
                            max: AMP_MAX_VOLUME,
                            muted: self.last_amp_muted,
                            stream,
                        }));
                    }
                }
            }
            MSG_ENTERTAINMENT_MUTE_STATUS => {
                if let Some(muted) = decode_entertainment_mute_status(&msg.payload) {
                    self.last_amp_sw_mute = muted;
                    self.last_amp_muted = muted || self.last_amp_sys_mute;
                    events.push(CarEvent::Audio(AudioEvent::VolumeChanged {
                        level: self.last_amp_media_vol.or(self.last_amp_vol).unwrap_or(0),
                        max: AMP_MAX_VOLUME,
                        muted: self.last_amp_muted,
                        stream: AudioStream::Media,
                    }));
                }
            }
            MSG_LAST_MODE_STATUS => {
                if let Some(st) = decode_last_mode_status(&msg.payload) {
                    self.last_mode_status = Some(st);
                }
            }
            MSG_AMP_STATUS_1 => {
                if let Some(st) = decode_amp_status_1(&msg.payload) {
                    self.last_amp_status_1 = Some(st);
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
                            self.push_tuner_event(events);
                        }
                        tuner::VbsRadioRxMessage::RadioStatus(st) => {
                            if let Some(stereo) = st.stereo {
                                let changed = self.tuner_stereo != stereo;
                                self.tuner_stereo = stereo;
                                if changed {
                                    self.push_tuner_event(events);
                                }
                            }
                        }
                        tuner::VbsRadioRxMessage::TestMode(metrics) => {
                            let strength = metrics.electric_strength.min(100);
                            let changed = self.tuner_signal_strength != strength;
                            self.tuner_signal_strength = strength;
                            if changed {
                                self.push_tuner_event(events);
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
    use std::time::Duration;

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
        ///
        /// On a poll timeout, checks `is_irq_low()` so a cold-boot IRQ asserted before
        /// `edge="falling"` was armed (or held low across a missed edge) recovers immediately.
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
            if rc == 0 {
                return self.is_irq_low();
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

    /// Control `DO_WDI_DISABLE` (`gpio87`: `false` = ARMED / `SM_WD_Start`, `true` = DISABLED / `SM_WD_Disable`).
    pub fn set_hw_wdi_disabled(disabled: bool) -> std::io::Result<()> {
        setup_sysfs_gpio_out(HW_WDI_DISABLE_GPIO, disabled)
    }

    fn setup_sysfs_gpio_falling_irq(gpio: u32) -> std::io::Result<File> {
        let _ = std::fs::write("/sys/class/gpio/export", format!("{gpio}\n"));
        let base = format!("/sys/class/gpio/gpio{gpio}");
        std::fs::write(format!("{base}/direction"), "in\n")?;
        let _ = std::fs::write(format!("{base}/active_low"), "0\n");
        std::fs::write(format!("{base}/edge"), "falling\n")?;
        let mut f = File::open(format!("{base}/value"))?;
        let mut dummy = [0u8; 8];
        let _ = f.read(&mut dummy); // clear initial pending event
        Ok(f)
    }
}

#[cfg(test)]
#[path = "vip_tests.rs"]
mod tests;
