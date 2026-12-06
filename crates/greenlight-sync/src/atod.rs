//! Renesas VIP MCU ATOD / Battery Voltage Monitor (`0x0081` / `0x0083`) decoder & calibration.
//!
//! Reference (Issue #4):
//! - Mazda Gen-1 `vim_app` exposes battery/ATOD telemetry on VIP SPI MsgIDs `0x0081` & `0x0083`.
//! - Until live DPS-150 voltage-sweep calibration is completed by the CMU Controller (see
//!   `docs/postdrive-sync.md`), [`AtodCalibration::Uncalibrated`] preserves raw ADC counts while
//!   forcing conservative short post-drive hold ceilings.
//! - Once two DPS-150 reference points (e.g., `11_500 mV` and `14_200 mV`) are recorded,
//!   [`AtodCalibration::from_two_points`] yields exact integer millivolt scaling with zero float drift.
//!
//! ## Planned 2-Layer Car HAL Boundary Migration
//! Per `AGENTS.md`, board-specific Renesas VIP SPI MsgID decoding (`0x0081`/`0x0083`) will move into
//! Layer 1 (`crates/greenlight-hal-mazda-gen1`) behind a vehicle-agnostic `greenlight-hal`
//! `BatteryVoltageMv` event before daemon integration, leaving `greenlight-sync` strictly on Layer 2.

use serde::{Deserialize, Serialize};

/// Upper bound of plausible 12 V automotive battery/alternator rail readings (20.0 V).
/// Readings above this (or `< 0 mV`) indicate a pegged/faulted ADC (e.g. `0xFFFF`) and return `None`.
pub const MAX_PLAUSIBLE_BATTERY_MV: u32 = 20_000;

/// VIP SPI MsgIDs relevant to post-drive power hold and ATOD battery monitoring.
pub const MSG_VIP_POWER_HOLD: u16 = 0x0043;
pub const MSG_VIP_MAP_NORMAL_MODE: u16 = 0x0050;
pub const MSG_VIP_MAP_POWERDOWN_READY: u16 = 0x0051;
pub const MSG_VIP_ATOD_0081: u16 = 0x0081;
pub const MSG_VIP_ATOD_0083: u16 = 0x0083;
pub const MSG_VIP_SAFE_SHUTDOWN: u16 = 0x00e1;

/// Byte order of a 16-bit raw ADC sample inside a VIP SPI payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ByteOrder {
    LittleEndian,
    BigEndian,
}

/// Width of the raw ADC count inside the VIP SPI payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SampleWidth {
    U8,
    U16(ByteOrder),
}

/// Battery voltage calibration model for VIP ATOD (`0x0081` / `0x0083`).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum AtodCalibration {
    /// Not yet calibrated on DPS-150 bench; raw ADC values are logged but not converted to mV.
    #[default]
    Uncalibrated,
    /// Calibrated linear conversion: `mv = offset_mv + (raw * scale_uv_per_lsb) / 1000`.
    Linear {
        /// VIP MsgID carrying the battery rail sample (`0x0081` or `0x0083`).
        msg_id: u16,
        /// Byte offset inside the VIP payload where the raw battery ADC sample starts.
        byte_offset: usize,
        /// Sample width and endianness (`U8` or `U16`).
        width: SampleWidth,
        /// Microvolts per ADC LSB (e.g. `17_650` uV/LSB = `17.65 mV/LSB`).
        scale_uv_per_lsb: u32,
        /// Signed millivolt intercept offset.
        offset_mv: i32,
    },
}

impl AtodCalibration {
    /// Derive a linear calibration directly from two DPS-150 bench measurements
    /// (e.g. `(raw_at_11_5v, 11_500)` and `(raw_at_14_2v, 14_200)`).
    pub fn from_two_points(
        msg_id: u16,
        byte_offset: usize,
        width: SampleWidth,
        raw_low: u16,
        mv_low: u32,
        raw_high: u16,
        mv_high: u32,
    ) -> Result<Self, String> {
        if msg_id != MSG_VIP_ATOD_0081 && msg_id != MSG_VIP_ATOD_0083 {
            return Err(format!(
                "unsupported VIP ATOD msg_id 0x{msg_id:04x} (expected 0x0081 or 0x0083)"
            ));
        }
        if matches!(width, SampleWidth::U8) && raw_high > u16::from(u8::MAX) {
            return Err(format!(
                "raw_high ({raw_high}) exceeds 8-bit sample range (0..=255) for SampleWidth::U8"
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
        let d_uv = (i64::from(mv_high) - i64::from(mv_low)) * 1000;
        let scale_uv = (d_uv + d_raw / 2) / d_raw; // rounded integer uV/LSB
        if scale_uv <= 0 {
            return Err("computed scale_uv_per_lsb must be > 0".to_string());
        }
        let offset_mv = i64::from(mv_low) - (i64::from(raw_low) * scale_uv + 500) / 1000;

        let scale_uv_per_lsb = u32::try_from(scale_uv)
            .map_err(|_| "computed scale_uv_per_lsb out of range".to_string())?;
        let offset_mv = i32::try_from(offset_mv)
            .map_err(|_| "computed offset_mv out of range".to_string())?;

        Ok(Self::Linear {
            msg_id,
            byte_offset,
            width,
            scale_uv_per_lsb,
            offset_mv,
        })
    }

    pub fn is_calibrated(&self) -> bool {
        matches!(
            self,
            Self::Linear {
                scale_uv_per_lsb,
                ..
            } if *scale_uv_per_lsb > 0
        )
    }

    /// Convert a raw ADC sample to millivolts if calibrated and within plausible vehicle
    /// voltage bounds (`0..=20_000 mV`). Returns `None` on zero scale or out-of-range/pegged ADC faults.
    pub fn raw_to_mv(&self, raw: u16) -> Option<u32> {
        match *self {
            Self::Uncalibrated => None,
            Self::Linear {
                scale_uv_per_lsb,
                offset_mv,
                ..
            } => {
                if scale_uv_per_lsb == 0 {
                    return None;
                }
                let mv = i64::from(offset_mv)
                    + (i64::from(raw) * i64::from(scale_uv_per_lsb) + 500) / 1000;
                if !(0..=i64::from(MAX_PLAUSIBLE_BATTERY_MV)).contains(&mv) {
                    return None;
                }
                Some(mv as u32)
            }
        }
    }
}

/// Decoded VIP ATOD telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AtodReading {
    pub msg_id: u16,
    pub raw_adc: u16,
    pub voltage_mv: Option<u32>,
}

/// Decode a raw VIP SPI RX payload (`msg_id` `0x0081` or `0x0083`) into an [`AtodReading`].
pub fn decode_atod_frame(
    msg_id: u16,
    payload: &[u8],
    cal: &AtodCalibration,
) -> Option<AtodReading> {
    if msg_id != MSG_VIP_ATOD_0081 && msg_id != MSG_VIP_ATOD_0083 {
        return None;
    }
    match *cal {
        AtodCalibration::Uncalibrated => {
            if payload.is_empty() {
                return None;
            }
            let raw = if payload.len() >= 2 {
                u16::from_le_bytes([payload[0], payload[1]])
            } else {
                u16::from(payload[0])
            };
            Some(AtodReading {
                msg_id,
                raw_adc: raw,
                voltage_mv: None,
            })
        }
        AtodCalibration::Linear {
            msg_id: target_id,
            byte_offset,
            width,
            ..
        } => {
            if msg_id != target_id {
                return None;
            }
            let raw = match width {
                SampleWidth::U8 => u16::from(*payload.get(byte_offset)?),
                SampleWidth::U16(ByteOrder::LittleEndian) => {
                    let lo = *payload.get(byte_offset)?;
                    let hi = *payload.get(byte_offset.checked_add(1)?)?;
                    u16::from_le_bytes([lo, hi])
                }
                SampleWidth::U16(ByteOrder::BigEndian) => {
                    let hi = *payload.get(byte_offset)?;
                    let lo = *payload.get(byte_offset.checked_add(1)?)?;
                    u16::from_be_bytes([hi, lo])
                }
            };
            Some(AtodReading {
                msg_id,
                raw_adc: raw,
                voltage_mv: cal.raw_to_mv(raw),
            })
        }
    }
}
