//! AAP Logical Channels, Control Messages, Service Discovery, Audio Focus,
//! Vehicle Sensors, and Mazda Gen-1 Navigation HUD Cluster Mapping.

use crate::proto::{ProtoError, ProtoReader, ProtoWriter};
use greenlight_hal::{
    AudioCommand, AudioStream, Gear, HudCommand, HudManeuver, VehicleEvent,
};
use serde::{Deserialize, Serialize};

// ── Logical AAP Channel Allocation (Mazda Gen-1) ─────────────────────────────

pub const CH_CONTROL: u8 = 0;
pub const CH_INPUT: u8 = 1;
pub const CH_SENSOR: u8 = 2;
pub const CH_VIDEO: u8 = 3;
pub const CH_AUDIO_MEDIA: u8 = 4;
pub const CH_AUDIO_GUIDANCE: u8 = 5;
pub const CH_AUDIO_SYSTEM: u8 = 6;
pub const CH_MIC_INPUT: u8 = 7;
pub const CH_NAV_STATUS: u8 = 8;

// ── Control Channel (CH 0) Wire Message IDs ──────────────────────────────────

pub const CTRL_VERSION_REQUEST: u16 = 0x0001;
pub const CTRL_VERSION_RESPONSE: u16 = 0x0002;
pub const CTRL_SSL_HANDSHAKE: u16 = 0x0003;
pub const CTRL_AUTH_COMPLETE: u16 = 0x0004;
pub const CTRL_SERVICE_DISCOVERY_REQUEST: u16 = 0x0005;
pub const CTRL_SERVICE_DISCOVERY_RESPONSE: u16 = 0x0006;
pub const CTRL_CHANNEL_OPEN_REQUEST: u16 = 0x0007;
pub const CTRL_CHANNEL_OPEN_RESPONSE: u16 = 0x0008;
pub const CTRL_PING_REQUEST: u16 = 0x000B;
pub const CTRL_PING_RESPONSE: u16 = 0x000C;
pub const CTRL_NAV_FOCUS_REQUEST: u16 = 0x000D;
pub const CTRL_NAV_FOCUS_RESPONSE: u16 = 0x000E;
pub const CTRL_BYEBYE_REQUEST: u16 = 0x000F;
pub const CTRL_BYEBYE_RESPONSE: u16 = 0x0010;
pub const CTRL_VOICE_SESSION_REQUEST: u16 = 0x0011;
pub const CTRL_AUDIO_FOCUS_REQUEST: u16 = 0x0012;
pub const CTRL_AUDIO_FOCUS_NOTIFICATION: u16 = 0x0013;

// ── Sensor Channel (CH 2) Wire Message IDs ───────────────────────────────────

pub const SENSOR_START_REQUEST: u16 = 0x8001;
pub const SENSOR_START_RESPONSE: u16 = 0x8002;
pub const SENSOR_EVENT_INDICATION: u16 = 0x8003;

// ── Navigation Status Channel (CH 8) Wire Message IDs ────────────────────────

pub const NAV_STATUS_UPDATE: u16 = 0x8003;
pub const NAV_TURN_EVENT: u16 = 0x8004;
pub const NAV_DISTANCE_EVENT: u16 = 0x8005;

/// AAP protocol version negotiated in `VersionRequest` / `VersionResponse`.
pub const AAP_VERSION_MAJOR: u16 = 1;
pub const AAP_VERSION_MINOR: u16 = 7;

/// Mazda Gen-1 display density presets verified on Pixel 7a Coolwalk (800×480 physical).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DisplayDensity {
    /// Stock effective Mazda Gen-1 density (`160` DPI -> `sw480dp`, single-pane dock).
    Stock160,
    /// Coolwalk right-sidebar layout (`120` DPI -> `sw640dp`, Maps + card sidebar).
    CoolwalkSidebar120,
    /// Coolwalk compact bottom-bar layout (`110` DPI -> `sw698dp`, dual cards).
    CoolwalkCompact110,
    /// Custom DPI value (physical touch bounds always remain `800×480`).
    Custom(u32),
}

impl DisplayDensity {
    pub fn dpi(self) -> u32 {
        match self {
            Self::Stock160 => 160,
            Self::CoolwalkSidebar120 => 120,
            Self::CoolwalkCompact110 => 110,
            Self::Custom(v) => v.clamp(96, 320),
        }
    }
}

/// Complete head-unit capability profile advertised in `ServiceDiscoveryResponse`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HeadUnitProfile {
    pub make: String,
    pub model: String,
    pub year: String,
    pub vehicle_id: String,
    pub head_unit_name: String,
    pub sw_build: String,
    pub sw_version: String,
    pub width: u16,
    pub height: u16,
    pub fps: u8,
    pub density: DisplayDensity,
    /// Physical panel dimensions in mm (`154 × 85 mm` on Mazda Gen-1 7.0" LVDS).
    pub physical_width_mm: u16,
    pub physical_height_mm: u16,
    pub decoder_additional_depth: u32,
    pub driver_on_right: bool,
    pub has_touchscreen: bool,
    pub has_commander_knob: bool,
    pub has_hud: bool,
}

impl HeadUnitProfile {
    /// Mazda Connect Gen-1 7.0" 800×480@60 LVDS + Capacitive Touch + Commander Knob + ADD HUD.
    pub fn mazda_gen1() -> Self {
        Self {
            make: "Mazda".into(),
            model: "Greenlight OS (Gen-1 CMU)".into(),
            year: "2016".into(),
            vehicle_id: "mazda-gen1-imx6q".into(),
            head_unit_name: "Greenlight OS".into(),
            sw_build: "greenlight-aa".into(),
            sw_version: env!("CARGO_PKG_VERSION").into(),
            width: 800,
            height: 480,
            fps: 60,
            density: DisplayDensity::CoolwalkSidebar120,
            physical_width_mm: 154,
            physical_height_mm: 85,
            decoder_additional_depth: 3,
            driver_on_right: false,
            has_touchscreen: true,
            has_commander_knob: true,
            has_hud: true,
        }
    }

    /// Encode AAP `ServiceDiscoveryResponse` (`0x0006`) protobuf payload.
    pub fn encode_service_discovery_response(&self, supported_keycodes: &[u32]) -> Vec<u8> {
        let mut w = ProtoWriter::with_capacity(512);

        // Service 1: Input Source (Touchscreen 800x480 + optional Mazda Commander keycodes)
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_INPUT));
            svc.write_message(3, |inp| {
                for &kc in supported_keycodes {
                    if !self.has_commander_knob && ((19..=23).contains(&kc) || kc == 0x0001_0001) {
                        continue;
                    }
                    inp.write_uint32(1, kc);
                }
                if self.has_touchscreen {
                    inp.write_message(2, |ts| {
                        ts.write_uint32(1, u32::from(self.width));
                        ts.write_uint32(2, u32::from(self.height));
                        ts.write_uint32(3, 1); // TouchScreenType::CAPACITIVE
                        ts.write_bool(4, false); // is_secondary = false
                    });
                }
            });
        });

        // Service 2: Vehicle Sensor Source
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_SENSOR));
            svc.write_message(2, |sens| {
                for sensor in [
                    SensorType::Location,
                    SensorType::DrivingStatus,
                    SensorType::NightMode,
                    SensorType::ParkingBrake,
                    SensorType::Gear,
                    SensorType::Speed,
                ] {
                    sens.write_message(1, |item| {
                        item.write_uint32(1, sensor as u32);
                    });
                }
            });
        });

        // Service 3: H.264 Video Sink (CODA960 hardware decode)
        let res_enum = match (self.width, self.height) {
            (1920, 1080) => 3, // VIDEO_1920x1080
            (1280, 720) => 2,  // VIDEO_1280x720
            _ => 1,            // VIDEO_800x480
        };
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_VIDEO));
            svc.write_message(4, |sink| {
                sink.write_uint32(1, 3); // MEDIA_CODEC_VIDEO_H264_BP
                sink.write_message(4, |vcfg| {
                    vcfg.write_uint32(1, res_enum);
                    vcfg.write_uint32(2, if self.fps >= 60 { 1 } else { 2 }); // 1=60fps, 2=30fps
                    vcfg.write_uint32(3, 0); // margin_width
                    vcfg.write_uint32(4, 0); // margin_height
                    vcfg.write_uint32(5, self.density.dpi());
                    vcfg.write_uint32(6, self.decoder_additional_depth);
                    vcfg.write_uint32(7, 10000); // pixel_aspect_ratio = 1.0000
                    vcfg.write_uint32(8, u32::from(self.physical_width_mm));
                    vcfg.write_uint32(9, u32::from(self.physical_height_mm));
                });
            });
        });

        // Service 4: Media Audio Sink (48 kHz stereo 16-bit PCM -> TLV320AIC310x)
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_AUDIO_MEDIA));
            svc.write_message(4, |sink| {
                sink.write_uint32(1, 1); // MEDIA_CODEC_AUDIO_PCM
                sink.write_uint32(2, 3); // AUDIO_STREAM_MEDIA
                sink.write_message(3, |acfg| {
                    acfg.write_uint32(1, 48_000);
                    acfg.write_uint32(2, 16);
                    acfg.write_uint32(3, 2);
                });
            });
        });

        // Service 5: Guidance / Navigation TTS Audio Sink (16 kHz mono 16-bit PCM)
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_AUDIO_GUIDANCE));
            svc.write_message(4, |sink| {
                sink.write_uint32(1, 1); // MEDIA_CODEC_AUDIO_PCM
                sink.write_uint32(2, 1); // AUDIO_STREAM_GUIDANCE
                sink.write_message(3, |acfg| {
                    acfg.write_uint32(1, 16_000);
                    acfg.write_uint32(2, 16);
                    acfg.write_uint32(3, 1);
                });
            });
        });

        // Service 6: System / Chime Audio Sink (16 kHz mono 16-bit PCM)
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_AUDIO_SYSTEM));
            svc.write_message(4, |sink| {
                sink.write_uint32(1, 1); // MEDIA_CODEC_AUDIO_PCM
                sink.write_uint32(2, 2); // AUDIO_STREAM_SYSTEM_AUDIO
                sink.write_message(3, |acfg| {
                    acfg.write_uint32(1, 16_000);
                    acfg.write_uint32(2, 16);
                    acfg.write_uint32(3, 1);
                });
            });
        });

        // Service 7: Microphone Source (16 kHz mono 16-bit PCM -> Google Assistant)
        w.write_message(1, |svc| {
            svc.write_uint32(1, u32::from(CH_MIC_INPUT));
            svc.write_message(5, |src| {
                src.write_uint32(1, 1); // MEDIA_CODEC_AUDIO_PCM
                src.write_message(2, |acfg| {
                    acfg.write_uint32(1, 16_000);
                    acfg.write_uint32(2, 16);
                    acfg.write_uint32(3, 1);
                });
            });
        });

        // Service 8: Navigation Cluster / Mazda ADD HUD (ENUM mode, 500 ms interval)
        if self.has_hud {
            w.write_message(1, |svc| {
                svc.write_uint32(1, u32::from(CH_NAV_STATUS));
                svc.write_message(12, |nav| {
                    nav.write_uint32(1, 500); // minimum_interval_ms
                    nav.write_uint32(2, 1); // InstrumentClusterType::ENUM
                });
            });
        }

        // Top-level Head Unit metadata fields
        w.write_string(2, &self.make);
        w.write_string(3, &self.model);
        w.write_string(4, &self.year);
        w.write_string(5, &self.vehicle_id);
        w.write_uint32(6, if self.driver_on_right { 1 } else { 0 });
        w.write_string(7, &self.make);
        w.write_string(8, &self.head_unit_name);
        w.write_string(9, &self.sw_build);
        w.write_string(10, &self.sw_version);
        w.write_bool(11, true); // can_play_native_media_during_vr
        w.write_bool(13, false); // hide_clock = false
        w.into_bytes()
    }
}

// ── Audio Focus Arbitration ──────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u32)]
pub enum AudioFocusRequestType {
    Gain = 1,
    GainTransient = 2,
    GainTransientMayDuck = 3,
    Release = 4,
}

impl AudioFocusRequestType {
    pub fn from_wire(v: u32) -> Option<Self> {
        match v {
            1 => Some(Self::Gain),
            2 => Some(Self::GainTransient),
            3 => Some(Self::GainTransientMayDuck),
            4 => Some(Self::Release),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u32)]
pub enum AudioFocusState {
    Invalid = 0,
    Gain = 1,
    GainTransient = 2,
    Loss = 3,
    LossTransientCanDuck = 4,
    LossTransient = 5,
    GainMediaOnly = 6,
    GainTransientGuidanceOnly = 7,
}

impl AudioFocusState {
    pub fn from_wire(v: u32) -> Self {
        match v {
            1 => Self::Gain,
            2 => Self::GainTransient,
            3 => Self::Loss,
            4 => Self::LossTransientCanDuck,
            5 => Self::LossTransient,
            6 => Self::GainMediaOnly,
            7 => Self::GainTransientGuidanceOnly,
            _ => Self::Invalid,
        }
    }
}

/// Map an incoming AAP `AudioFocusRequest` to the corresponding `AudioFocusState` reply
/// and optional `greenlight_hal::AudioCommand` for the vehicle's audio router.
///
/// When `unsolicited_loss_active` is true (AA is backgrounded while CarPlay or Native owns
/// audio), returns `(LossTransient, None)` so backgrounded AA NEVER kills CarPlay's media focus!
pub fn resolve_audio_focus_request(
    req: AudioFocusRequestType,
    unsolicited_loss_active: bool,
) -> (AudioFocusState, Option<AudioCommand>) {
    if unsolicited_loss_active && req != AudioFocusRequestType::Release {
        return (AudioFocusState::LossTransient, None);
    }
    match req {
        AudioFocusRequestType::Gain => (
            AudioFocusState::Gain,
            Some(AudioCommand::RequestFocus {
                stream: AudioStream::Media,
            }),
        ),
        AudioFocusRequestType::GainTransient => (
            AudioFocusState::GainTransient,
            Some(AudioCommand::RequestFocus {
                stream: AudioStream::Voice,
            }),
        ),
        AudioFocusRequestType::GainTransientMayDuck => (
            AudioFocusState::GainTransientGuidanceOnly,
            Some(AudioCommand::RequestFocus {
                stream: AudioStream::Navigation,
            }),
        ),
        AudioFocusRequestType::Release => (
            AudioFocusState::Loss,
            Some(AudioCommand::ReleaseFocus {
                stream: AudioStream::Media,
            }),
        ),
    }
}

// ── Control Channel Protobuf Helpers ─────────────────────────────────────────

pub fn encode_version_pair(major: u16, minor: u16) -> Vec<u8> {
    let mut out = Vec::with_capacity(4);
    out.extend_from_slice(&major.to_be_bytes());
    out.extend_from_slice(&minor.to_be_bytes());
    out
}

pub fn decode_version_response(payload: &[u8]) -> Option<(u16, u16, u16)> {
    if payload.len() < 6 {
        return None;
    }
    let major = u16::from_be_bytes([payload[0], payload[1]]);
    let minor = u16::from_be_bytes([payload[2], payload[3]]);
    let status = u16::from_be_bytes([payload[4], payload[5]]);
    Some((major, minor, status))
}

pub fn encode_auth_complete(status_ok: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(4);
    w.write_int32(1, if status_ok { 0 } else { -1 });
    w.into_bytes()
}

pub fn decode_channel_open_request(payload: &[u8]) -> Result<(i32, u8), ProtoError> {
    let mut r = ProtoReader::new(payload);
    let mut priority = 0i32;
    let mut channel_id = 0u8;
    while let Some((f, v)) = r.next_field()? {
        match f {
            1 => priority = v.as_i32(f)?,
            2 => {
                let raw = v.as_u32(f)?;
                channel_id = u8::try_from(raw).map_err(|_| ProtoError::InvalidTag)?;
            }
            _ => {}
        }
    }
    Ok((priority, channel_id))
}

pub fn encode_channel_open_response(ok: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(4);
    w.write_int32(1, if ok { 0 } else { -1 });
    w.into_bytes()
}

pub fn decode_ping_timestamp(payload: &[u8]) -> Result<u64, ProtoError> {
    let mut r = ProtoReader::new(payload);
    let mut ts = 0u64;
    while let Some((f, v)) = r.next_field()? {
        if f == 1 {
            ts = v.as_u64(f)?;
        }
    }
    Ok(ts)
}

pub fn encode_ping_timestamp(ts: u64) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(12);
    w.write_uint64(1, ts);
    w.into_bytes()
}

pub fn decode_audio_focus_request(payload: &[u8]) -> Result<AudioFocusRequestType, ProtoError> {
    let mut r = ProtoReader::new(payload);
    let mut raw: Option<u32> = None;
    while let Some((f, v)) = r.next_field()? {
        if f == 1 {
            raw = Some(v.as_u32(f)?);
        }
    }
    raw.and_then(AudioFocusRequestType::from_wire)
        .ok_or(ProtoError::InvalidTag)
}

pub fn encode_audio_focus_notification(state: AudioFocusState, unsolicited: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(8);
    w.write_uint32(1, state as u32);
    if unsolicited {
        w.write_bool(2, true);
    }
    w.into_bytes()
}

pub fn encode_byebye(reason: u32) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(4);
    w.write_uint32(1, reason);
    w.into_bytes()
}

pub fn encode_nav_focus_response(projected: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(4);
    // 1 = NAV_FOCUS_NATIVE, 2 = NAV_FOCUS_PROJECTED
    w.write_uint32(1, if projected { 2 } else { 1 });
    w.into_bytes()
}

// ── Sensor Service (CH 2) ────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[repr(u32)]
pub enum SensorType {
    Location = 1,
    Compass = 2,
    Speed = 3,
    Rpm = 4,
    Odometer = 5,
    Fuel = 6,
    ParkingBrake = 7,
    Gear = 8,
    Diagnostics = 9,
    NightMode = 10,
    Environment = 11,
    Hvac = 12,
    DrivingStatus = 13,
    DeadReckoning = 14,
}

impl SensorType {
    pub fn from_wire(v: u32) -> Option<Self> {
        match v {
            1 => Some(Self::Location),
            2 => Some(Self::Compass),
            3 => Some(Self::Speed),
            4 => Some(Self::Rpm),
            5 => Some(Self::Odometer),
            6 => Some(Self::Fuel),
            7 => Some(Self::ParkingBrake),
            8 => Some(Self::Gear),
            9 => Some(Self::Diagnostics),
            10 => Some(Self::NightMode),
            11 => Some(Self::Environment),
            12 => Some(Self::Hvac),
            13 => Some(Self::DrivingStatus),
            14 => Some(Self::DeadReckoning),
            _ => None,
        }
    }
}

/// Bitmask for AAP `DrivingStatusData` (0 = unrestricted).
pub const DRIVING_STATUS_UNRESTRICTED: u32 = 0x00;
pub const DRIVING_STATUS_NO_VIDEO: u32 = 0x01;
pub const DRIVING_STATUS_NO_KEYBOARD: u32 = 0x02;
pub const DRIVING_STATUS_LIMIT_MESSAGE_LEN: u32 = 0x10;

pub fn decode_sensor_start_request(payload: &[u8]) -> Result<(Option<SensorType>, u64), ProtoError> {
    let mut r = ProtoReader::new(payload);
    let mut sensor = None;
    let mut interval_ms = 0u64;
    while let Some((f, v)) = r.next_field()? {
        match f {
            1 => sensor = SensorType::from_wire(v.as_u32(f)?),
            2 => interval_ms = v.as_u64(f)?,
            _ => {}
        }
    }
    Ok((sensor, interval_ms))
}

pub fn encode_sensor_start_response(ok: bool) -> Vec<u8> {
    let mut w = ProtoWriter::with_capacity(4);
    w.write_int32(1, if ok { 0 } else { -1 });
    w.into_bytes()
}

/// Current vehicle sensor snapshot pushed to Android Auto when subscribed or on HAL updates.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VehicleSensorSnapshot {
    pub night_mode: bool,
    pub parking_brake: bool,
    pub driving_status: u32,
    pub gear: Gear,
    /// Speed in `0.1 km/h` (matches `greenlight_hal::VehicleEvent::SpeedChanged`).
    pub speed_kph_x10: u16,
}

impl Default for VehicleSensorSnapshot {
    fn default() -> Self {
        Self {
            night_mode: true,
            parking_brake: true,
            driving_status: DRIVING_STATUS_UNRESTRICTED,
            gear: Gear::Park,
            speed_kph_x10: 0,
        }
    }
}

impl VehicleSensorSnapshot {
    /// Update snapshot from `greenlight_hal::VehicleEvent` and return the matching `SensorType`.
    pub fn apply_hal_event(&mut self, ev: &VehicleEvent) -> Option<SensorType> {
        match *ev {
            VehicleEvent::IlluminationChanged { night_mode, .. } => {
                self.night_mode = night_mode;
                Some(SensorType::NightMode)
            }
            VehicleEvent::ParkingBrakeChanged { engaged } => {
                self.parking_brake = engaged;
                Some(SensorType::ParkingBrake)
            }
            VehicleEvent::GearChanged { gear } => {
                self.gear = gear;
                Some(SensorType::Gear)
            }
            VehicleEvent::SpeedChanged { kph_x10 } => {
                self.speed_kph_x10 = kph_x10;
                // Keep UI unrestricted at <= 5 km/h; restrict keyboard while in motion.
                self.driving_status = if kph_x10 <= 50 {
                    DRIVING_STATUS_UNRESTRICTED
                } else {
                    DRIVING_STATUS_NO_VIDEO | DRIVING_STATUS_NO_KEYBOARD
                };
                Some(SensorType::Speed)
            }
            VehicleEvent::SteeringAngleChanged { .. } => None,
        }
    }

    /// Encode an AAP `SensorEventIndication` (`0x8003`) for a specific `SensorType`.
    pub fn encode_sensor_indication(&self, sensor: SensorType) -> Option<Vec<u8>> {
        let mut w = ProtoWriter::with_capacity(16);
        match sensor {
            SensorType::NightMode => {
                w.write_message(10, |m| {
                    m.write_bool(1, self.night_mode);
                });
            }
            SensorType::DrivingStatus => {
                w.write_message(13, |m| {
                    m.write_uint32(1, self.driving_status);
                });
            }
            SensorType::ParkingBrake => {
                w.write_message(7, |m| {
                    m.write_bool(1, self.parking_brake);
                });
            }
            SensorType::Gear => {
                let wire_gear = match self.gear {
                    Gear::Neutral => 0,
                    Gear::Drive => 1,
                    Gear::Low => 2,
                    Gear::Park => 100,
                    Gear::Reverse => 101,
                    Gear::Unknown => 0,
                };
                w.write_message(8, |m| {
                    m.write_uint32(1, wire_gear);
                });
            }
            SensorType::Speed => {
                // AAP speed_e3 is in m/s * 1000: (kph_x10 * 1000) / 36
                let speed_e3 = (u32::from(self.speed_kph_x10) * 1000) / 36;
                w.write_message(3, |m| {
                    m.write_int32(1, speed_e3 as i32);
                });
            }
            _ => return None,
        }
        Some(w.into_bytes())
    }
}

// ── Navigation Status / Mazda ADD HUD Translation (CH 8) ─────────────────────

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct NavClusterState {
    pub active: bool,
    pub road_name: Option<String>,
    pub turn_event: u32,
    pub turn_side: u32,
    pub turn_number: u32,
    pub distance_meters: u32,
}

/// Maximum UTF-8 byte length retained for `NavClusterState::road_name`.
pub const MAX_HUD_ROAD_NAME_BYTES: usize = 128;

fn sanitize_road_name(raw: &str) -> Option<String> {
    let mut out = String::new();
    for ch in raw.chars() {
        if ch.is_control() {
            continue;
        }
        if out.len() + ch.len_utf8() > MAX_HUD_ROAD_NAME_BYTES {
            break;
        }
        out.push(ch);
    }
    let trimmed = out.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_owned())
    }
}

impl NavClusterState {
    /// Update state from AAP `NAV_STATUS_UPDATE` (`0x8003`), `NAV_TURN_EVENT` (`0x8004`),
    /// or `NAV_DISTANCE_EVENT` (`0x8005`), returning the translated `greenlight_hal::HudCommand`.
    pub fn on_message(&mut self, msg_type: u16, payload: &[u8]) -> Result<Option<HudCommand>, ProtoError> {
        let mut r = ProtoReader::new(payload);
        match msg_type {
            NAV_STATUS_UPDATE => {
                let mut status = 0u32;
                while let Some((f, v)) = r.next_field()? {
                    if f == 1 {
                        status = v.as_u32(f)?;
                    }
                }
                self.active = status == 1;
                if !self.active {
                    self.road_name = None;
                    self.turn_event = 0;
                    self.turn_side = 0;
                    self.turn_number = 0;
                    self.distance_meters = 0;
                    return Ok(Some(HudCommand::ClearHud));
                }
                Ok(None)
            }
            NAV_TURN_EVENT => {
                // Reset previous maneuver fields so stale metadata never bleeds into a new turn!
                self.road_name = None;
                self.turn_side = 0;
                self.turn_event = 0;
                self.turn_number = 0;
                self.distance_meters = 0;
                while let Some((f, v)) = r.next_field()? {
                    match f {
                        1 => self.road_name = sanitize_road_name(v.as_str(f)?),
                        2 => self.turn_side = v.as_u32(f)?,
                        3 => self.turn_event = v.as_u32(f)?,
                        5 => self.turn_number = v.as_u32(f)?,
                        _ => {}
                    }
                }
                Ok(self.to_hud_command())
            }
            NAV_DISTANCE_EVENT => {
                while let Some((f, v)) = r.next_field()? {
                    if f == 1 {
                        self.distance_meters = v.as_u32(f)?;
                    }
                }
                Ok(self.to_hud_command())
            }
            _ => Ok(None),
        }
    }

    pub fn to_hud_command(&self) -> Option<HudCommand> {
        if !self.active {
            return None;
        }
        let is_left = self.turn_side == 1;
        let maneuver = match self.turn_event {
            3 => if is_left { HudManeuver::SlightLeft } else { HudManeuver::SlightRight },
            4 => if is_left { HudManeuver::Left } else { HudManeuver::Right },
            5 => if is_left { HudManeuver::SharpLeft } else { HudManeuver::SharpRight },
            6 => if is_left { HudManeuver::UTurnLeft } else { HudManeuver::UTurnRight },
            9 => if is_left { HudManeuver::KeepLeft } else { HudManeuver::KeepRight },
            10 => if is_left { HudManeuver::MergeLeft } else { HudManeuver::MergeRight },
            11..=13 => HudManeuver::RoundaboutExit(self.turn_number.clamp(1, 8) as u8),
            19 => HudManeuver::Arrive,
            _ => HudManeuver::Straight,
        };
        Some(HudCommand::SetNavGuidance {
            active: true,
            maneuver,
            distance_m: self.distance_meters,
            road_name: self.road_name.clone(),
            speed_limit_kph: None,
        })
    }
}
