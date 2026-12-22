//! Apple iAP2 GPS / Location Pass-Through Encoder & Strict NMEA 0183 Generator.
//!
//! Encodes vehicle GNSS fixes (or a deterministic bench mock feed) into strict NMEA 0183
//! sentences (`$GPGGA`, `$GPRMC`, `$GPVTG`, `$GPHDT` with exact XOR checksums) and frames them
//! into Apple iAP2 **Control Session Message (CSM)** (`0x40 0x40`) binary packets
//! (`StartLocationInformation 0xFFFA`, `LocationInformation 0xFFFB`,
//! `StopLocationInformation 0xFFFC`).
//!
//! **Layer boundary:** This module intentionally implements the iAP2 Control Session Message
//! layer only; iAP2 Link Layer framing (`0xFF 0x5A` SYN/ACK/retransmission) and AirPlay
//! `iAPSendMessage` transport belong to the CarPlay receiver process (`greenlight-carplay-rx`).
//!
//! Providing continuous 1 Hz vehicle location over iAP2 prevents iOS `locationd` from
//! firing periodic ~6-second indoor Wi-Fi scans over the CarPlay Wi-Fi radio.

use serde::{Deserialize, Serialize};
use std::fmt;

// ── Apple iAP2 Control Session Location Component Constants ───────────────────

/// iAP2 Control Session Start-of-Message sentinel bytes (`0x40, 0x40`).
pub const IAP2_MSG_START_BYTES: [u8; 2] = [0x40, 0x40];

/// iAP2 Message ID: `StartLocationInformation` (iOS -> Accessory).
pub const IAP2_MSG_START_LOCATION_INFORMATION: u16 = 0xFFFA;
/// iAP2 Message ID: `LocationInformation` (Accessory -> iOS).
pub const IAP2_MSG_LOCATION_INFORMATION: u16 = 0xFFFB;
/// iAP2 Message ID: `StopLocationInformation` (iOS -> Accessory).
pub const IAP2_MSG_STOP_LOCATION_INFORMATION: u16 = 0xFFFC;

/// `LocationInformation` TLV Parameter ID `0`: UTF-8 NMEA sentence bytes.
pub const IAP2_PARAM_NMEA_SENTENCE: u16 = 0x0000;

/// `StartLocationInformation` TLV Parameter IDs requesting specific NMEA sentences.
pub const IAP2_START_PARAM_GPGGA: u16 = 0x0001;
pub const IAP2_START_PARAM_GPRMC: u16 = 0x0002;
pub const IAP2_START_PARAM_GPGSV: u16 = 0x0003;
pub const IAP2_START_PARAM_PASCD: u16 = 0x0004;
pub const IAP2_START_PARAM_PAGCD: u16 = 0x0005;
pub const IAP2_START_PARAM_PAACD: u16 = 0x0006;
/// iAP2 `StartLocationInformation` Param 7 (`VehicleHeadingData` -> `$GPHDT`).
pub const IAP2_START_PARAM_GPHDT: u16 = 0x0007;
/// Legacy alias kept for callers checking param 7.
pub const IAP2_START_PARAM_GPVTG: u16 = IAP2_START_PARAM_GPHDT;

/// Optional iAP2 `StartLocationInformation` min-interval parameter range (`u32` ms, `32769..=32775`).
pub const IAP2_START_PARAM_INTERVAL_GPGGA_MS: u16 = 32769;
pub const IAP2_START_PARAM_INTERVAL_GPRMC_MS: u16 = 32770;
pub const IAP2_START_PARAM_INTERVAL_GPHDT_MS: u16 = 32775;

/// iAP2 `IdentificationInformation` declaration metadata for the Location component.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Iap2LocationComponentConfig {
    pub component_id: u16,
    pub name: String,
    pub gpgga: bool,
    pub gprmc: bool,
    pub gphdt: bool,
    pub pascd_vehicle_speed: bool,
}

impl Default for Iap2LocationComponentConfig {
    fn default() -> Self {
        Self {
            component_id: 4001,
            name: "LOC_USE".into(),
            gpgga: true,
            gprmc: true,
            gphdt: true,
            pascd_vehicle_speed: false,
        }
    }
}

impl Iap2LocationComponentConfig {
    /// iAP2 Message IDs sent by the accessory (`LocationInformation 0xFFFB`).
    pub const fn sent_message_ids() -> &'static [u16] {
        &[IAP2_MSG_LOCATION_INFORMATION]
    }

    /// iAP2 Message IDs received from iPhone (`StartLocationInformation 0xFFFA`, `StopLocationInformation 0xFFFC`).
    pub const fn received_message_ids() -> &'static [u16] {
        &[
            IAP2_MSG_START_LOCATION_INFORMATION,
            IAP2_MSG_STOP_LOCATION_INFORMATION,
        ]
    }
}

/// Kilometers per hour per international knot (`1.852 km/h = 1 kt`).
pub const KPH_PER_KNOT: f32 = 1.852;

/// Errors returned while encoding or decoding iAP2 Location binary frames.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LocationError {
    FrameTooShort(usize),
    InvalidStartSentinel([u8; 2]),
    LengthMismatch { declared: usize, actual: usize },
    UnexpectedMessageId { expected: u16, actual: u16 },
    InvalidParamLength { offset: usize, len: usize },
    InvalidUtf8,
    EmbeddedNulByte,
    FrameOverflow(usize),
}

impl fmt::Display for LocationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FrameTooShort(n) => write!(f, "iAP2 location frame too short ({n} bytes)"),
            Self::InvalidStartSentinel(b) => {
                write!(
                    f,
                    "invalid iAP2 start sentinel: [{:#04x}, {:#04x}]",
                    b[0], b[1]
                )
            }
            Self::LengthMismatch { declared, actual } => {
                write!(
                    f,
                    "iAP2 length mismatch: header={declared}, actual={actual}"
                )
            }
            Self::UnexpectedMessageId { expected, actual } => {
                write!(
                    f,
                    "unexpected iAP2 message id: expected {expected:#06x}, got {actual:#06x}"
                )
            }
            Self::InvalidParamLength { offset, len } => {
                write!(f, "invalid iAP2 TLV param length {len} at offset {offset}")
            }
            Self::InvalidUtf8 => f.write_str("invalid UTF-8 inside iAP2 NMEA parameter"),
            Self::EmbeddedNulByte => f.write_str("embedded NUL byte inside iAP2 string parameter"),
            Self::FrameOverflow(n) => write!(f, "iAP2 frame exceeds u16 maximum ({n} bytes)"),
        }
    }
}

impl std::error::Error for LocationError {}

/// NMEA 0183 GGA fix quality indicator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GnssFixQuality {
    Invalid = 0,
    GpsFix = 1,
    DgpsFix = 2,
    DeadReckoning = 6,
}

impl GnssFixQuality {
    pub const fn nmea_digit(self) -> u8 {
        self as u8
    }

    pub const fn rmc_status(self) -> char {
        match self {
            Self::Invalid => 'V',
            Self::GpsFix | Self::DgpsFix | Self::DeadReckoning => 'A',
        }
    }

    pub const fn mode_indicator(self) -> char {
        match self {
            Self::Invalid => 'N',
            Self::GpsFix => 'A',
            Self::DgpsFix => 'D',
            Self::DeadReckoning => 'E',
        }
    }
}

/// Bitmask of NMEA 0183 sentences to include in an iAP2 `LocationInformation` update.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct NmeaSentenceMask {
    pub gpgga: bool,
    pub gprmc: bool,
    pub gpvtg: bool,
    #[serde(default)]
    pub gphdt: bool,
}

impl Default for NmeaSentenceMask {
    fn default() -> Self {
        Self::iap2_standard()
    }
}

impl NmeaSentenceMask {
    pub const fn all() -> Self {
        Self {
            gpgga: true,
            gprmc: true,
            gpvtg: true,
            gphdt: false,
        }
    }

    /// Apple iAP2 Location spec bundle (`$GPGGA`, `$GPRMC`, `$GPHDT`).
    pub const fn iap2_standard() -> Self {
        Self {
            gpgga: true,
            gprmc: true,
            gpvtg: false,
            gphdt: true,
        }
    }

    pub const fn empty() -> Self {
        Self {
            gpgga: false,
            gprmc: false,
            gpvtg: false,
            gphdt: false,
        }
    }
}

/// Decoded Apple iAP2 `StartLocationInformation` (`0xFFFA`) request including optional cadence hint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct StartLocationRequest {
    pub mask: NmeaSentenceMask,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_interval_ms: Option<u32>,
}

/// Vehicle/GNSS position, velocity, and quality fix used to generate NMEA 0183 + iAP2 frames.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GnssFix {
    /// Unix UTC epoch timestamp in milliseconds.
    pub timestamp_utc_ms: u64,
    /// WGS84 latitude in decimal degrees (`-90.0..=90.0`, positive = North).
    pub latitude_deg: f64,
    /// WGS84 longitude in decimal degrees (`-180.0..=180.0`, positive = East).
    pub longitude_deg: f64,
    /// Altitude above mean sea level in meters.
    pub altitude_m: f32,
    /// Geoid separation in meters.
    pub geoid_separation_m: f32,
    /// Ground speed in km/h (non-negative).
    pub speed_kph: f32,
    /// True course over ground in degrees (`0.0..360.0`).
    pub heading_deg: f32,
    /// Number of satellites used in solution (`0..=99`).
    pub satellites: u8,
    /// Horizontal dilution of precision (e.g. `0.8`).
    pub hdop: f32,
    /// Fix validity & type.
    pub fix_quality: GnssFixQuality,
}

impl GnssFix {
    /// Updates speed from `greenlight_hal::VehicleEvent::SpeedChanged { kph_x10 }`.
    pub fn with_vehicle_speed_kph_x10(mut self, kph_x10: u16, timestamp_utc_ms: u64) -> Self {
        self.speed_kph = (kph_x10 as f32) * 0.1;
        self.timestamp_utc_ms = timestamp_utc_ms;
        self
    }

    /// Ground speed in knots (`speed_kph / 1.852`), clamped to `0.0` for non-finite/negative speeds.
    pub fn speed_knots(&self) -> f32 {
        if self.speed_kph.is_finite() && self.speed_kph > 0.0 {
            (self.speed_kph / KPH_PER_KNOT).min(999.99)
        } else {
            0.0
        }
    }

    /// Returns `true` when coordinates and fix quality represent a valid, finite WGS84 fix.
    pub fn has_valid_finite_position(&self) -> bool {
        self.latitude_deg.is_finite()
            && self.longitude_deg.is_finite()
            && (-90.0..=90.0).contains(&self.latitude_deg)
            && (-180.0..=180.0).contains(&self.longitude_deg)
            && self.fix_quality != GnssFixQuality::Invalid
    }
}

// ── Strict NMEA 0183 Checksum & Formatting ────────────────────────────────────

/// Computes the standard NMEA 0183 XOR checksum over the sentence body (between `$` and `*`).
pub fn nmea_checksum(body: &str) -> u8 {
    body.bytes().fold(0u8, |acc, b| acc ^ b)
}

/// Wraps an NMEA body (without leading `$` or trailing `*`) into `"$<body>*<XX>\r\n"`.
pub fn format_nmea_sentence(body: &str) -> String {
    let ck = nmea_checksum(body);
    format!("${body}*{ck:02X}\r\n")
}

/// Verifies that an NMEA 0183 sentence begins with `$`, ends with `*HH` (plus optional `\r\n`),
/// contains no disallowed framing characters (`$`, `*`, `\r`, `\n`, `\0`) in its body,
/// and matches its exact XOR checksum.
pub fn verify_nmea_sentence(sentence: &str) -> bool {
    let trimmed = sentence.trim_end_matches(['\r', '\n']);
    let Some(rest) = trimmed.strip_prefix('$') else {
        return false;
    };
    let Some((body, hex)) = rest.rsplit_once('*') else {
        return false;
    };
    if body.is_empty()
        || body
            .bytes()
            .any(|b| matches!(b, b'$' | b'*' | b'\r' | b'\n' | 0))
    {
        return false;
    }
    if hex.len() != 2 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return false;
    }
    let Ok(expected) = u8::from_str_radix(hex, 16) else {
        return false;
    };
    nmea_checksum(body) == expected
}

fn sanitize_coords_and_quality(fix: &GnssFix) -> (f64, f64, GnssFixQuality) {
    if !fix.latitude_deg.is_finite()
        || !fix.longitude_deg.is_finite()
        || !(-90.0..=90.0).contains(&fix.latitude_deg)
        || !(-180.0..=180.0).contains(&fix.longitude_deg)
    {
        (0.0, 0.0, GnssFixQuality::Invalid)
    } else {
        (fix.latitude_deg, fix.longitude_deg, fix.fix_quality)
    }
}

fn sanitize_f32(v: f32, default: f32, min: f32, max: f32) -> f32 {
    if v.is_finite() {
        v.clamp(min, max)
    } else {
        default
    }
}

/// Formats heading in `[0.00, 359.99]` using integer-scaled modulo rounding so `-1e-7` and
/// `359.996` wrap cleanly to `"0.00"` (never `"360.00"`), and non-finite inputs become `"0.00"`.
fn format_heading_hundredths(heading_deg: f32) -> String {
    if !heading_deg.is_finite() {
        return "0.00".to_string();
    }
    let rem = f64::from(heading_deg).rem_euclid(360.0);
    let h100 = ((rem * 100.0).round() as u64) % 36_000;
    format!("{}.{:02}", h100 / 100, h100 % 100)
}

/// Formats heading in `[0.0, 359.9]` for `$GPHDT` using integer-scaled modulo rounding.
fn format_heading_tenths(heading_deg: f32) -> String {
    if !heading_deg.is_finite() {
        return "0.0".to_string();
    }
    let rem = f64::from(heading_deg).rem_euclid(360.0);
    let h10 = ((rem * 10.0).round() as u64) % 3_600;
    format!("{}.{}", h10 / 10, h10 % 10)
}

/// Formats decimal degrees into `(whole_deg, minutes_ten_thousandths)` with safe carry so
/// `59.99999` never produces `60.0000` minutes.
fn deg_to_dm_scaled(abs_deg: f64, max_deg: u32) -> (u32, u32) {
    if !abs_deg.is_finite() {
        return (0, 0);
    }
    let clamped = abs_deg.abs().clamp(0.0, max_deg as f64);
    let mut deg = clamped.floor() as u32;
    let frac = clamped - (deg as f64);
    let mut min_10k = (frac * 60.0 * 10_000.0).round() as u32;
    if min_10k >= 600_000 {
        min_10k = 0;
        deg = (deg + 1).min(max_deg);
    }
    (deg, min_10k)
}

fn format_lat(lat_deg: f64) -> (String, char) {
    let hemi = if lat_deg.is_finite() && lat_deg < 0.0 {
        'S'
    } else {
        'N'
    };
    let (deg, min_10k) = deg_to_dm_scaled(lat_deg, 90);
    let min_whole = min_10k / 10_000;
    let min_frac = min_10k % 10_000;
    (format!("{deg:02}{min_whole:02}.{min_frac:04}"), hemi)
}

fn format_lon(lon_deg: f64) -> (String, char) {
    let hemi = if lon_deg.is_finite() && lon_deg < 0.0 {
        'W'
    } else {
        'E'
    };
    let (deg, min_10k) = deg_to_dm_scaled(lon_deg, 180);
    let min_whole = min_10k / 10_000;
    let min_frac = min_10k % 10_000;
    (format!("{deg:03}{min_whole:02}.{min_frac:04}"), hemi)
}

/// Converts Unix epoch milliseconds into UTC `(year, month, day, hour, minute, second, centisec)`
/// using Howard Hinnant's exact civil-from-days algorithm (zero external dependencies).
fn utc_parts_from_ms(epoch_ms: u64) -> (i32, u8, u8, u8, u8, u8, u8) {
    let total_secs = epoch_ms / 1_000;
    let centis = ((epoch_ms % 1_000) / 10) as u8;
    let secs_of_day = (total_secs % 86_400) as u32;
    let hour = (secs_of_day / 3_600) as u8;
    let minute = ((secs_of_day % 3_600) / 60) as u8;
    let second = (secs_of_day % 60) as u8;

    let z = (total_secs / 86_400) as i64 + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64; // [0, 146096]
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365; // [0, 399]
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let day = (doy - (153 * mp + 2) / 5 + 1) as u8; // [1, 31]
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u8; // [1, 12]
    let year = (y + if month <= 2 { 1 } else { 0 }) as i32;

    (year, month, day, hour, minute, second, centis)
}

/// Encodes an NMEA 0183 `$GPGGA` Global Positioning System Fix Data sentence.
///
/// Non-finite or out-of-range coordinates automatically downgrade `fix_quality` to `Invalid` (`0`),
/// and non-finite scalar fields (`hdop`, `altitude_m`, `geoid_separation_m`) are sanitized so
/// verbatim `NaN` or `inf` is never emitted on the wire.
pub fn encode_gpgga(fix: &GnssFix) -> String {
    let (_year, _month, _day, hh, mm, ss, cs) = utc_parts_from_ms(fix.timestamp_utc_ms);
    let (lat, lon, quality) = sanitize_coords_and_quality(fix);
    let (lat_s, ns) = format_lat(lat);
    let (lon_s, ew) = format_lon(lon);
    let q = quality.nmea_digit();
    let sats = if quality == GnssFixQuality::Invalid {
        0
    } else {
        fix.satellites.min(99)
    };
    let hdop = sanitize_f32(fix.hdop, 99.9, 0.0, 99.9);
    let alt_m = sanitize_f32(fix.altitude_m, 0.0, -1_000.0, 50_000.0);
    let geoid_m = sanitize_f32(fix.geoid_separation_m, 0.0, -500.0, 500.0);
    let body = format!(
        "GPGGA,{hh:02}{mm:02}{ss:02}.{cs:02},{lat_s},{ns},{lon_s},{ew},{q},{sats:02},{hdop:.1},{alt_m:.1},M,{geoid_m:.1},M,,"
    );
    format_nmea_sentence(&body)
}

/// Encodes an NMEA 0183 `$GPRMC` Recommended Minimum Navigation Information sentence.
pub fn encode_gprmc(fix: &GnssFix) -> String {
    let (year, month, day, hh, mm, ss, cs) = utc_parts_from_ms(fix.timestamp_utc_ms);
    let yy = year.rem_euclid(100);
    let (lat, lon, quality) = sanitize_coords_and_quality(fix);
    let (lat_s, ns) = format_lat(lat);
    let (lon_s, ew) = format_lon(lon);
    let status = quality.rmc_status();
    let speed_kts = fix.speed_knots();
    let course = format_heading_hundredths(fix.heading_deg);
    let mode = quality.mode_indicator();
    let body = format!(
        "GPRMC,{hh:02}{mm:02}{ss:02}.{cs:02},{status},{lat_s},{ns},{lon_s},{ew},{speed_kts:.2},{course},{day:02}{month:02}{yy:02},,,{mode}"
    );
    format_nmea_sentence(&body)
}

/// Encodes an NMEA 0183 `$GPVTG` Track Made Good and Ground Speed sentence.
pub fn encode_gpvtg(fix: &GnssFix) -> String {
    let (_lat, _lon, quality) = sanitize_coords_and_quality(fix);
    let course = format_heading_hundredths(fix.heading_deg);
    let speed_kts = fix.speed_knots();
    let speed_kph = sanitize_f32(fix.speed_kph, 0.0, 0.0, 999.99);
    let mode = quality.mode_indicator();
    let body = format!("GPVTG,{course},T,,M,{speed_kts:.2},N,{speed_kph:.2},K,{mode}");
    format_nmea_sentence(&body)
}

/// Encodes an NMEA 0183 `$GPHDT` True Heading sentence (iAP2 `StartLocationInformation` Param 7).
pub fn encode_gphdt(fix: &GnssFix) -> String {
    let course = format_heading_tenths(fix.heading_deg);
    let body = format!("GPHDT,{course},T");
    format_nmea_sentence(&body)
}

/// Generates the masked NMEA 0183 sentence bundle (`$GPGGA`, `$GPRMC`, `$GPVTG`, `$GPHDT`).
pub fn encode_nmea_bundle(fix: &GnssFix, mask: NmeaSentenceMask) -> Vec<String> {
    let mut out = Vec::with_capacity(4);
    if mask.gpgga {
        out.push(encode_gpgga(fix));
    }
    if mask.gprmc {
        out.push(encode_gprmc(fix));
    }
    if mask.gpvtg {
        out.push(encode_gpvtg(fix));
    }
    if mask.gphdt {
        out.push(encode_gphdt(fix));
    }
    out
}

// ── Apple iAP2 Control Session Location Message Framing ───────────────────────

fn write_iap2_header(buf: &mut Vec<u8>, total_len: u16, msg_id: u16) {
    buf.extend_from_slice(&IAP2_MSG_START_BYTES);
    buf.extend_from_slice(&total_len.to_be_bytes());
    buf.extend_from_slice(&msg_id.to_be_bytes());
}

fn write_iap2_param(buf: &mut Vec<u8>, param_id: u16, data: &[u8]) -> Result<(), LocationError> {
    let param_len = 4usize
        .checked_add(data.len())
        .ok_or(LocationError::FrameOverflow(usize::MAX))?;
    let param_len_u16 =
        u16::try_from(param_len).map_err(|_| LocationError::FrameOverflow(param_len))?;
    buf.extend_from_slice(&param_len_u16.to_be_bytes());
    buf.extend_from_slice(&param_id.to_be_bytes());
    buf.extend_from_slice(data);
    Ok(())
}

fn write_iap2_nul_string_param(
    buf: &mut Vec<u8>,
    param_id: u16,
    text: &str,
) -> Result<(), LocationError> {
    // Per Apple iAP2 Control Session specification, UTF-8 string parameters are NUL-terminated.
    let bytes = text.as_bytes();
    let content = bytes.strip_suffix(&[0]).unwrap_or(bytes);
    if content.contains(&0) {
        return Err(LocationError::EmbeddedNulByte);
    }
    let data_len = content.len() + 1;
    let param_len = 4usize
        .checked_add(data_len)
        .ok_or(LocationError::FrameOverflow(usize::MAX))?;
    let param_len_u16 =
        u16::try_from(param_len).map_err(|_| LocationError::FrameOverflow(param_len))?;
    buf.extend_from_slice(&param_len_u16.to_be_bytes());
    buf.extend_from_slice(&param_id.to_be_bytes());
    buf.extend_from_slice(content);
    buf.push(0);
    Ok(())
}

/// Frames one or more NMEA 0183 sentences into an Apple iAP2 `LocationInformation` (`0xFFFB`)
/// Control Session binary message (one NUL-terminated UTF-8 TLV parameter ID `0x0000` per sentence).
pub fn encode_iap2_location_information(sentences: &[String]) -> Result<Vec<u8>, LocationError> {
    let mut payload = Vec::new();
    for s in sentences {
        write_iap2_nul_string_param(&mut payload, IAP2_PARAM_NMEA_SENTENCE, s)?;
    }
    let total_len = 6usize
        .checked_add(payload.len())
        .ok_or(LocationError::FrameOverflow(usize::MAX))?;
    let total_len_u16 =
        u16::try_from(total_len).map_err(|_| LocationError::FrameOverflow(total_len))?;
    let mut frame = Vec::with_capacity(total_len);
    write_iap2_header(&mut frame, total_len_u16, IAP2_MSG_LOCATION_INFORMATION);
    frame.extend_from_slice(&payload);
    Ok(frame)
}

/// Decodes an iAP2 `LocationInformation` (`0xFFFB`) frame back into its UTF-8 NMEA sentences
/// (stripping the iAP2 NUL terminator byte cleanly).
pub fn decode_iap2_location_information(frame: &[u8]) -> Result<Vec<String>, LocationError> {
    let params = parse_iap2_message(frame, IAP2_MSG_LOCATION_INFORMATION)?;
    let mut sentences = Vec::new();
    for (param_id, data) in params {
        if param_id == IAP2_PARAM_NMEA_SENTENCE {
            let trimmed = data.strip_suffix(&[0]).unwrap_or(data);
            let s = std::str::from_utf8(trimmed)
                .map_err(|_| LocationError::InvalidUtf8)?
                .to_string();
            sentences.push(s);
        }
    }
    Ok(sentences)
}

/// Encodes an iAP2 `StartLocationInformation` (`0xFFFA`) frame requesting the sentences in `mask`.
pub fn encode_iap2_start_location(mask: NmeaSentenceMask) -> Vec<u8> {
    let mut payload = Vec::new();
    if mask.gpgga {
        let _ = write_iap2_param(&mut payload, IAP2_START_PARAM_GPGGA, &[]);
    }
    if mask.gprmc {
        let _ = write_iap2_param(&mut payload, IAP2_START_PARAM_GPRMC, &[]);
    }
    if mask.gphdt {
        let _ = write_iap2_param(&mut payload, IAP2_START_PARAM_GPHDT, &[]);
    }
    let total_len = (6 + payload.len()) as u16;
    let mut frame = Vec::with_capacity(total_len as usize);
    write_iap2_header(&mut frame, total_len, IAP2_MSG_START_LOCATION_INFORMATION);
    frame.extend_from_slice(&payload);
    frame
}

/// Decodes an iAP2 `StartLocationInformation` (`0xFFFA`) frame into the requested [`NmeaSentenceMask`].
/// If iOS sends an empty parameter list, defaults to [`NmeaSentenceMask::iap2_standard()`].
pub fn decode_iap2_start_location(frame: &[u8]) -> Result<NmeaSentenceMask, LocationError> {
    Ok(decode_iap2_start_location_request(frame)?.mask)
}

/// Decodes an iAP2 `StartLocationInformation` (`0xFFFA`) frame including optional min-interval hints.
pub fn decode_iap2_start_location_request(
    frame: &[u8],
) -> Result<StartLocationRequest, LocationError> {
    let params = parse_iap2_message(frame, IAP2_MSG_START_LOCATION_INFORMATION)?;
    if params.is_empty() {
        return Ok(StartLocationRequest {
            mask: NmeaSentenceMask::iap2_standard(),
            min_interval_ms: None,
        });
    }
    let mut mask = NmeaSentenceMask::empty();
    let mut min_interval_ms: Option<u32> = None;
    for (param_id, data) in params {
        match param_id {
            IAP2_START_PARAM_GPGGA => mask.gpgga = true,
            IAP2_START_PARAM_GPRMC => mask.gprmc = true,
            IAP2_START_PARAM_GPHDT => mask.gphdt = true,
            32768..=32775 if data.len() == 4 => {
                let ms = u32::from_be_bytes([data[0], data[1], data[2], data[3]]);
                min_interval_ms = Some(min_interval_ms.map_or(ms, |cur| cur.min(ms)));
            }
            _ => {}
        }
    }
    Ok(StartLocationRequest {
        mask,
        min_interval_ms,
    })
}

/// Encodes an iAP2 `StopLocationInformation` (`0xFFFC`) control message.
pub fn encode_iap2_stop_location() -> Vec<u8> {
    let mut frame = Vec::with_capacity(6);
    write_iap2_header(&mut frame, 6, IAP2_MSG_STOP_LOCATION_INFORMATION);
    frame
}

/// Returns `true` if `frame` is a valid iAP2 `StopLocationInformation` (`0xFFFC`) message.
pub fn is_iap2_stop_location(frame: &[u8]) -> bool {
    parse_iap2_message(frame, IAP2_MSG_STOP_LOCATION_INFORMATION).is_ok()
}

fn parse_iap2_message(
    frame: &[u8],
    expected_msg_id: u16,
) -> Result<Vec<(u16, &[u8])>, LocationError> {
    if frame.len() < 6 {
        return Err(LocationError::FrameTooShort(frame.len()));
    }
    if frame[0..2] != IAP2_MSG_START_BYTES {
        return Err(LocationError::InvalidStartSentinel([frame[0], frame[1]]));
    }
    let declared = u16::from_be_bytes([frame[2], frame[3]]) as usize;
    if declared != frame.len() {
        return Err(LocationError::LengthMismatch {
            declared,
            actual: frame.len(),
        });
    }
    let msg_id = u16::from_be_bytes([frame[4], frame[5]]);
    if msg_id != expected_msg_id {
        return Err(LocationError::UnexpectedMessageId {
            expected: expected_msg_id,
            actual: msg_id,
        });
    }

    let mut params = Vec::new();
    let mut off = 6usize;
    while off < frame.len() {
        if off + 4 > frame.len() {
            return Err(LocationError::InvalidParamLength {
                offset: off,
                len: frame.len() - off,
            });
        }
        let plen = u16::from_be_bytes([frame[off], frame[off + 1]]) as usize;
        if plen < 4 || off + plen > frame.len() {
            return Err(LocationError::InvalidParamLength {
                offset: off,
                len: plen,
            });
        }
        let pid = u16::from_be_bytes([frame[off + 2], frame[off + 3]]);
        params.push((pid, &frame[off + 4..off + plen]));
        off += plen;
    }
    Ok(params)
}

// ── Deterministic Bench Mock GNSS Feed ────────────────────────────────────────

/// Environment variable that explicitly opts into indoor bench mock GNSS fixes
/// (`BenchLocationFeed::madison_bench`).
///
/// **Safety / In-Car Guard (Issue #11 / #26):** Strictly fail-closed — ONLY the exact
/// value `"1"` enables mock bench coordinates. In-car production boots MUST NEVER set
/// this variable so real driving Navigation never teleports to Madison, WI.
pub const BENCH_GPS_ENV_VAR: &str = "GREENLIGHT_BENCH_GPS";

/// Pure, testable helper evaluating whether an env value explicitly opts into bench mock GNSS.
///
/// Fails closed: only `Some("1")` returns `true`.
pub fn bench_gps_enabled_from(env_val: Option<&str>) -> bool {
    env_val == Some("1")
}

/// Returns `true` ONLY when `GREENLIGHT_BENCH_GPS=1` is explicitly set in the process environment.
pub fn bench_gps_enabled() -> bool {
    let val = std::env::var(BENCH_GPS_ENV_VAR).ok();
    bench_gps_enabled_from(val.as_deref())
}

/// Movement profile for [`BenchLocationFeed`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum BenchLocationProfile {
    /// Parked at a fixed indoor bench coordinate (default: Madison, WI).
    Stationary {
        latitude_deg: f64,
        longitude_deg: f64,
        altitude_m: f32,
    },
    /// Deterministic circular drive loop around `(center_lat, center_lon)` for TBT/HUD bench testing.
    DriveLoop {
        center_lat: f64,
        center_lon: f64,
        radius_deg: f64,
        speed_kph: f32,
    },
}

impl Default for BenchLocationProfile {
    fn default() -> Self {
        Self::Stationary {
            latitude_deg: 43.0731,
            longitude_deg: -89.4012,
            altitude_m: 266.0,
        }
    }
}

/// Deterministic 1 Hz bench GNSS generator designed to feed iAP2 `LocationInformation` indoors
/// so iOS `locationd` receives a valid lock and skips periodic 6-second Wi-Fi scans.
#[derive(Debug, Clone)]
pub struct BenchLocationFeed {
    profile: BenchLocationProfile,
    interval_ms: u64,
    utc_epoch_ms: u64,
    last_emit_mono_ms: Option<u64>,
    step_count: u64,
}

impl BenchLocationFeed {
    /// Creates a deterministic bench feed starting at `start_utc_ms` (e.g. `1_764_966_000_000`).
    pub fn new(profile: BenchLocationProfile, start_utc_ms: u64, interval_ms: u64) -> Self {
        Self {
            profile,
            interval_ms: interval_ms.max(100),
            utc_epoch_ms: start_utc_ms,
            last_emit_mono_ms: None,
            step_count: 0,
        }
    }

    /// Creates a stationary Madison, WI bench feed emitting at 1 Hz (`1000 ms`).
    ///
    /// Prefer [`Self::madison_bench_if_enabled`] in production daemons so indoor mock
    /// coordinates are strictly gated behind `GREENLIGHT_BENCH_GPS=1`.
    pub fn madison_bench(start_utc_ms: u64) -> Self {
        Self::new(BenchLocationProfile::default(), start_utc_ms, 1_000)
    }

    /// Creates a Madison, WI bench feed ONLY when `env_val == Some("1")` (fail-closed).
    pub fn madison_bench_from_env(start_utc_ms: u64, env_val: Option<&str>) -> Option<Self> {
        bench_gps_enabled_from(env_val).then(|| Self::madison_bench(start_utc_ms))
    }

    /// Creates a Madison, WI bench feed ONLY when `GREENLIGHT_BENCH_GPS=1` is set in the
    /// process environment; returns `None` in all production / in-car boots.
    pub fn madison_bench_if_enabled(start_utc_ms: u64) -> Option<Self> {
        bench_gps_enabled().then(|| Self::madison_bench(start_utc_ms))
    }

    /// Emits a new deterministic [`GnssFix`] whenever `interval_ms` has elapsed on `now_mono_ms`.
    pub fn tick(&mut self, now_mono_ms: u64) -> Option<GnssFix> {
        if let Some(prev) = self.last_emit_mono_ms {
            let elapsed = now_mono_ms.saturating_sub(prev);
            if elapsed < self.interval_ms {
                return None;
            }
            self.utc_epoch_ms = self.utc_epoch_ms.saturating_add(elapsed);
        }
        self.last_emit_mono_ms = Some(now_mono_ms);
        Some(self.build_current_fix())
    }

    /// Advances unconditionally by `dt_ms` and returns the next deterministic [`GnssFix`].
    pub fn next_fix(&mut self, dt_ms: u64) -> GnssFix {
        if self.step_count > 0 {
            self.utc_epoch_ms = self.utc_epoch_ms.saturating_add(dt_ms);
        }
        self.build_current_fix()
    }

    fn build_current_fix(&mut self) -> GnssFix {
        let step = self.step_count;
        self.step_count = self.step_count.wrapping_add(1);

        match self.profile {
            BenchLocationProfile::Stationary {
                latitude_deg,
                longitude_deg,
                altitude_m,
            } => GnssFix {
                timestamp_utc_ms: self.utc_epoch_ms,
                latitude_deg,
                longitude_deg,
                altitude_m,
                geoid_separation_m: -34.2,
                speed_kph: 0.0,
                heading_deg: 0.0,
                satellites: 9,
                hdop: 0.8,
                fix_quality: GnssFixQuality::GpsFix,
            },
            BenchLocationProfile::DriveLoop {
                center_lat,
                center_lon,
                radius_deg,
                speed_kph,
            } => {
                // 3 degrees per step around the loop (120 steps per full circle)
                let angle_rad = ((step as f64) * 3.0).to_radians();
                let lat = center_lat + radius_deg * angle_rad.cos();
                let lon = center_lon + radius_deg * angle_rad.sin();
                // Tangent heading in clockwise degrees from North
                let heading = (((step as f32) * 3.0) + 90.0).rem_euclid(360.0);
                GnssFix {
                    timestamp_utc_ms: self.utc_epoch_ms,
                    latitude_deg: lat,
                    longitude_deg: lon,
                    altitude_m: 266.0,
                    geoid_separation_m: -34.2,
                    speed_kph,
                    heading_deg: heading,
                    satellites: 10,
                    hdop: 0.7,
                    fix_quality: GnssFixQuality::GpsFix,
                }
            }
        }
    }
}
