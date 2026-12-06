//! Mazda Gen-1 OEM Vehicle Controls: Verified `VBS_AM` Bose EQ, ADD HUD, & BCM Settings
//!
//! Strictly enforces `AGENTS.md` §4 (Evidence Discipline) and Kodo Rule 05 (Zero Phantom Controls):
//!
//! 1. **Verified Stock Mazda v74 `VBS_AM` Amplifier / Bose EQ (`0x0189`):**
//!    - Extracted from unstripped `74.00.324A NA` `/jci/vbs/modules/libjcimod_am.so @ 0x4644`:
//!      MsgID `0x0189` (`tuner::MSG_AM_AUDIO_SETTINGS`), 3-byte payload `[0xA0, param_id, val]`.
//!    - Verified parameter IDs: `0x2C` Bass, `0x2E` Treble, `0x30` Fader, `0x32` Balance,
//!      `0x34` ASL/Speed Volume, `0x83` Bose Centerpoint, `0x84` Bose AudioPilot.
//!    - `Centerpoint` and `AudioPilot` are strictly gated on [`AmplifierProfile::BoseExternalAmp`];
//!      non-Bose trims report `CapabilitySupport::Unsupported` and reject them with zero VIP TX.
//!    - Live VIP SPI transmission stays gated behind [`OemBusTxPolicy::vbs_am_eq_tx_enabled`]
//!      (`false` by default until signed-offset wire encoding is live-confirmed on a donor AMP/TAU).
//!
//! 2. **Active Driving Display (ADD HUD) & BCM Vehicle Settings (PROVISIONAL):**
//!    - Stock v74 VIP SPI / CAN MsgIDs for ADD HUD guidance/brightness and BCM settings have not
//!      yet been disassembled from stock NAND `/jci/vbs/modules/` or captured on a live vehicle.
//!    - Therefore, `PROVISIONAL_MSG_ADD_HUD_*` (`0x0380..=0x0383`) and
//!      `PROVISIONAL_MSG_BCM_SETTING_SET` (`0x0390`) live in unused 10-bit VIP ID space (zero
//!      collision with verified `0x0002..=0x020a` frames), stay strictly gated behind opt-in flags
//!      in [`OemBusTxPolicy`] (`false` by default), and NEVER falsely claim
//!      [`CapabilitySupport::Verified`].
//!    - FMVSS 111 safety interlock: navigation guidance overlays, HUD brightness changes, and all
//!      BCM/HUD setting mutations are strictly inhibited while hardware Reverse gear is engaged.

use crate::audio::AmplifierProfile;
use crate::tuner::{MSG_AM_AUDIO_SETTINGS, VBS_CMD_PREFIX};
use crate::vip::VipMessage;
use greenlight_hal::{
    AudioEqDescriptor, AudioEqParam, AudioEvent, CapabilitySupport, CarEvent, HalError,
    HudCommand, HudManeuver, VehicleSettingCommand, VehicleSettingDescriptor, VehicleSettingEvent,
    VehicleSettingKey, VehicleSettingValue,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

// ── 1. Verified Stock Mazda v74 VBS_AM Audio Settings (`0x0189`) ─────────────

/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): Bass (`-6..=+6`).
pub const VBS_AM_PARAM_BASS: u8 = 0x2C;
/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): Treble (`-6..=+6`).
pub const VBS_AM_PARAM_TREBLE: u8 = 0x2E;
/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): Fader (`-8..=+8`).
pub const VBS_AM_PARAM_FADER: u8 = 0x30;
/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): Balance (`-8..=+8`).
pub const VBS_AM_PARAM_BALANCE: u8 = 0x32;
/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): ASL / Speed Volume (`0..=7`).
pub const VBS_AM_PARAM_ASL: u8 = 0x34;
/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): Bose Centerpoint (`0|1`).
pub const VBS_AM_PARAM_CENTERPOINT: u8 = 0x83;
/// Verified `VBS_AM` `0x0189` parameter byte (`libjcimod_am.so @ 0x4644`): Bose AudioPilot (`0|1`).
pub const VBS_AM_PARAM_AUDIOPILOT: u8 = 0x84;

// ── 2. PROVISIONAL ADD HUD & BCM VIP SPI MsgIDs (AGENTS.md §4 Opt-In Only) ──

/// **PROVISIONAL** ADD HUD turn-by-turn guidance VIP SPI MsgID (pending stock v74 disassembly).
///
/// Unused 10-bit VIP ID space (`0x0380..=0x0383`, zero collision with verified `0x0002..=0x020a`).
/// NEVER transmitted unless `has_add_hud_hw == true` AND `OemBusTxPolicy::add_hud_tx_enabled == true`.
pub const PROVISIONAL_MSG_ADD_HUD_GUIDANCE: u16 = 0x0380;
/// **PROVISIONAL** ADD HUD brightness VIP SPI MsgID (pending stock v74 disassembly).
pub const PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS: u16 = 0x0381;
/// **PROVISIONAL** ADD HUD clear-guidance VIP SPI MsgID (pending stock v74 disassembly).
pub const PROVISIONAL_MSG_ADD_HUD_CLEAR: u16 = 0x0382;
/// **PROVISIONAL** ADD HUD sanitized road-name text chunk VIP SPI MsgID (pending stock v74 disassembly).
pub const PROVISIONAL_MSG_ADD_HUD_TEXT: u16 = 0x0383;
/// **PROVISIONAL** BCM / ADD HUD vehicle-setting write VIP SPI MsgID (pending stock v74 disassembly).
///
/// NEVER transmitted unless `OemBusTxPolicy::bcm_settings_tx_enabled == true`.
pub const PROVISIONAL_MSG_BCM_SETTING_SET: u16 = 0x0390;

const SUBCMD_HUD_GUIDANCE: u8 = 0x01;
const SUBCMD_HUD_BRIGHTNESS: u8 = 0x02;
const SUBCMD_HUD_CLEAR: u8 = 0x03;
const SUBCMD_HUD_TEXT: u8 = 0x04;
const SUBCMD_BCM_SET: u8 = 0x01;

const BCM_VAL_KIND_BOOL: u8 = 0x00;
const BCM_VAL_KIND_INT: u8 = 0x01;

/// Maximum sanitized printable ASCII road-name length stored/sent to ADD HUD.
pub const MAX_HUD_ROAD_NAME_LEN: usize = 32;
/// Maximum text bytes carried in one 16-byte VIP SPI payload (`4B header + 12B ASCII <= 16B`).
pub const MAX_HUD_TEXT_CHUNK_BYTES: usize = 12;
/// Upper clamp on displayed turn distance (meters).
pub const MAX_HUD_DISTANCE_M: u32 = 999_999;
/// Upper clamp on displayed speed limit (km/h).
pub const MAX_HUD_SPEED_LIMIT_KPH: u16 = 300;
/// Maximum roundabout exit index encoded on wire (`1..=12`).
pub const MAX_ROUNDABOUT_EXIT: u8 = 12;

/// Explicit per-bus opt-in gate for OEM Mazda Gen-1 VIP SPI TX frames (`AGENTS.md` §4).
///
/// **ALL fields default to `false`** so unverified or unattached vehicle buses (AMP/TAU,
/// ADD HUD, BCM) NEVER receive unsolicited VIP SPI frames on bench or stock-coexistence boots.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OemBusTxPolicy {
    /// Opt-in live VIP SPI TX for binary-verified `VBS_AM` `0x0189` amplifier/Bose EQ frames.
    pub vbs_am_eq_tx_enabled: bool,
    /// Opt-in live VIP SPI TX for **PROVISIONAL** ADD HUD frames (`0x0380..=0x0383`).
    pub add_hud_tx_enabled: bool,
    /// Opt-in live VIP SPI TX for **PROVISIONAL** BCM/HUD vehicle-setting frames (`0x0390`).
    pub bcm_settings_tx_enabled: bool,
}

/// Wire byte encoding for signed centered `VBS_AM` `0x0189` parameters (`Bass`, `Treble`, `Fade`, `Balance`).
///
/// MsgID `0x0189` and all 7 parameter IDs are binary-verified from stock `74.00.324A NA`
/// `libjcimod_am.so @ 0x4644`; the signed center-offset convention awaits live donor AMP/TAU
/// confirmation. Unsigned parameters (`SpeedVolume`, `Centerpoint`, `AudioPilot`) encode directly
/// as `value as u8` under both modes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum VbsAmValueEncoding {
    /// Zero-based positive offset (`value - min_value`, e.g. `-6..=+6` -> `0..=12`, center `6`).
    #[default]
    ZeroOffset,
    /// Raw two's-complement signed byte (`value as u8`, e.g. `-6` -> `0xFA`, `0` -> `0x00`).
    SignedTwosComplement,
}

/// Map an Open Car HAL [`AudioEqParam`] to its binary-verified stock Mazda v74 `VBS_AM` `0x0189` ID.
pub const fn audio_eq_param_to_vbs_am_id(param: AudioEqParam) -> u8 {
    match param {
        AudioEqParam::Bass => VBS_AM_PARAM_BASS,
        AudioEqParam::Treble => VBS_AM_PARAM_TREBLE,
        AudioEqParam::Fade => VBS_AM_PARAM_FADER,
        AudioEqParam::Balance => VBS_AM_PARAM_BALANCE,
        AudioEqParam::SpeedVolume => VBS_AM_PARAM_ASL,
        AudioEqParam::Centerpoint => VBS_AM_PARAM_CENTERPOINT,
        AudioEqParam::AudioPilot => VBS_AM_PARAM_AUDIOPILOT,
    }
}

/// Map a stock Mazda v74 `VBS_AM` `0x0189` parameter ID back to [`AudioEqParam`].
pub const fn vbs_am_id_to_audio_eq_param(id: u8) -> Option<AudioEqParam> {
    match id {
        VBS_AM_PARAM_BASS => Some(AudioEqParam::Bass),
        VBS_AM_PARAM_TREBLE => Some(AudioEqParam::Treble),
        VBS_AM_PARAM_FADER => Some(AudioEqParam::Fade),
        VBS_AM_PARAM_BALANCE => Some(AudioEqParam::Balance),
        VBS_AM_PARAM_ASL => Some(AudioEqParam::SpeedVolume),
        VBS_AM_PARAM_CENTERPOINT => Some(AudioEqParam::Centerpoint),
        VBS_AM_PARAM_AUDIOPILOT => Some(AudioEqParam::AudioPilot),
        _ => None,
    }
}

/// Encode a binary-verified stock Mazda v74 `VBS_AM` `0x0189` EQ/DSP VIP SPI frame (`[0xA0, param, val]`).
pub fn encode_vbs_am_eq_frame(
    param: AudioEqParam,
    value: i8,
    encoding: VbsAmValueEncoding,
) -> VipMessage {
    let clamped = param.clamp(value);
    let wire_val = if param.min_value() < 0 {
        match encoding {
            VbsAmValueEncoding::ZeroOffset => (clamped - param.min_value()) as u8,
            VbsAmValueEncoding::SignedTwosComplement => clamped as u8,
        }
    } else {
        clamped as u8
    };
    VipMessage {
        msg_id: MSG_AM_AUDIO_SETTINGS,
        payload: vec![VBS_CMD_PREFIX, audio_eq_param_to_vbs_am_id(param), wire_val],
    }
}

/// Decode a `VBS_AM` `0x0189` EQ/DSP VIP SPI frame back into `(AudioEqParam, value)`.
pub fn decode_vbs_am_eq_frame(
    msg: &VipMessage,
    encoding: VbsAmValueEncoding,
) -> Option<(AudioEqParam, i8)> {
    if msg.msg_id != MSG_AM_AUDIO_SETTINGS
        || msg.payload.len() != 3
        || msg.payload[0] != VBS_CMD_PREFIX
    {
        return None;
    }
    let param = vbs_am_id_to_audio_eq_param(msg.payload[1])?;
    let raw = msg.payload[2];
    let val = if param.min_value() < 0 {
        match encoding {
            VbsAmValueEncoding::ZeroOffset => {
                let span = (param.max_value() - param.min_value()) as u8;
                if raw > span {
                    return None;
                }
                param.min_value() + (raw as i8)
            }
            VbsAmValueEncoding::SignedTwosComplement => {
                let signed = raw as i8;
                if signed < param.min_value() || signed > param.max_value() {
                    return None;
                }
                signed
            }
        }
    } else {
        if raw > param.max_value() as u8 {
            return None;
        }
        raw as i8
    };
    Some((param, val))
}

const fn eq_param_index(param: AudioEqParam) -> usize {
    match param {
        AudioEqParam::Bass => 0,
        AudioEqParam::Treble => 1,
        AudioEqParam::Fade => 2,
        AudioEqParam::Balance => 3,
        AudioEqParam::SpeedVolume => 4,
        AudioEqParam::Centerpoint => 5,
        AudioEqParam::AudioPilot => 6,
    }
}

/// Stateful Mazda Gen-1 `VBS_AM` Amplifier / Bose EQ Controller (`0x0189`).
#[derive(Debug, Clone)]
pub struct MazdaBoseEqController {
    profile: AmplifierProfile,
    encoding: VbsAmValueEncoding,
    values: [i8; 7],
}

impl Default for MazdaBoseEqController {
    fn default() -> Self {
        Self::new(AmplifierProfile::StandardLine)
    }
}

impl MazdaBoseEqController {
    pub fn new(profile: AmplifierProfile) -> Self {
        Self {
            profile,
            encoding: VbsAmValueEncoding::default(),
            values: [0; 7],
        }
    }

    pub fn profile(&self) -> AmplifierProfile {
        self.profile
    }

    /// Update amplifier profile (resets Bose-only states to `0` when switching to `StandardLine`).
    pub fn set_profile(&mut self, profile: AmplifierProfile) {
        self.profile = profile;
        if profile != AmplifierProfile::BoseExternalAmp {
            self.values[eq_param_index(AudioEqParam::Centerpoint)] = 0;
            self.values[eq_param_index(AudioEqParam::AudioPilot)] = 0;
        }
    }

    pub fn encoding(&self) -> VbsAmValueEncoding {
        self.encoding
    }

    pub fn set_encoding(&mut self, encoding: VbsAmValueEncoding) {
        self.encoding = encoding;
    }

    pub fn get(&self, param: AudioEqParam) -> i8 {
        self.values[eq_param_index(param)]
    }

    pub fn reset_defaults(&mut self) {
        self.values = [0; 7];
    }

    /// Apply an EQ parameter change, rejecting Bose-only controls on non-Bose trims.
    ///
    /// Returns the verified `0x0189` [`VipMessage`] (caller gates wire TX on
    /// `OemBusTxPolicy::vbs_am_eq_tx_enabled`) and the resulting [`CarEvent`].
    pub fn set_param(
        &mut self,
        param: AudioEqParam,
        value: i8,
    ) -> Result<(VipMessage, CarEvent), HalError> {
        if param.is_bose_only() && self.profile != AmplifierProfile::BoseExternalAmp {
            return Err(HalError(format!(
                "Bose EQ parameter '{}' requires AmplifierProfile::BoseExternalAmp",
                param.as_str()
            )));
        }
        let clamped = param.clamp(value);
        self.values[eq_param_index(param)] = clamped;
        let msg = encode_vbs_am_eq_frame(param, clamped, self.encoding);
        let ev = CarEvent::Audio(AudioEvent::EqParamChanged {
            param,
            value: clamped,
        });
        Ok((msg, ev))
    }

    /// Build honest capability descriptors reflecting amplifier trim and opt-in TX gate.
    pub fn descriptors(&self, tx_enabled: bool) -> Vec<AudioEqDescriptor> {
        AudioEqParam::ALL
            .iter()
            .map(|&param| {
                if param.is_bose_only() && self.profile != AmplifierProfile::BoseExternalAmp {
                    param.descriptor(CapabilitySupport::Unsupported, false)
                } else if tx_enabled {
                    param.descriptor(CapabilitySupport::Verified, true)
                } else {
                    param.descriptor(CapabilitySupport::OptInExperimental, false)
                }
            })
            .collect()
    }
}

// ── 3. Mazda Active Driving Display (ADD HUD) Controller ────────────────────

/// Sanitized, bounded snapshot of active ADD HUD navigation guidance.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HudGuidanceState {
    pub maneuver: HudManeuver,
    pub distance_m: u32,
    pub road_name: Option<String>,
    pub speed_limit_kph: Option<u16>,
}

/// Sanitize an untrusted road-name string (CarPlay/AA/GPX) to bounded printable ASCII (`<= 32` chars).
///
/// Strips ANSI CSI escape sequences (`ESC [ ... final`), normalizes whitespace, drops control and
/// non-ASCII characters, and returns `None` if nothing displayable remains.
pub fn sanitize_hud_road_name(raw: &str) -> Option<String> {
    let bytes = raw.as_bytes();
    let mut cleaned = String::with_capacity(bytes.len().min(MAX_HUD_ROAD_NAME_LEN));
    let mut i = 0usize;
    let mut prev_space = true;

    while i < bytes.len() && cleaned.len() < MAX_HUD_ROAD_NAME_LEN {
        let b = bytes[i];
        if b == 0x1B && i + 1 < bytes.len() && bytes[i + 1] == b'[' {
            // Skip ANSI CSI sequence: ESC [ <param/intermediate bytes> <final byte 0x40..=0x7E>.
            i += 2;
            while i < bytes.len() && !(0x40..=0x7E).contains(&bytes[i]) {
                i += 1;
            }
            if i < bytes.len() {
                i += 1;
            }
            continue;
        }
        i += 1;
        if matches!(b, b' ' | b'\t' | b'\r' | b'\n') {
            if !prev_space {
                cleaned.push(' ');
                prev_space = true;
            }
        } else if (0x21..=0x7E).contains(&b) {
            cleaned.push(b as char);
            prev_space = false;
        }
    }

    let trimmed = cleaned.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

/// Map [`HudManeuver`] to `(maneuver_code: 0x00..=0x0F, roundabout_exit: 0 | 1..=12)`.
pub const fn hud_maneuver_to_wire(maneuver: HudManeuver) -> (u8, u8) {
    match maneuver {
        HudManeuver::Straight => (0x00, 0),
        HudManeuver::SlightLeft => (0x01, 0),
        HudManeuver::Left => (0x02, 0),
        HudManeuver::SharpLeft => (0x03, 0),
        HudManeuver::SlightRight => (0x04, 0),
        HudManeuver::Right => (0x05, 0),
        HudManeuver::SharpRight => (0x06, 0),
        HudManeuver::UTurnLeft => (0x07, 0),
        HudManeuver::UTurnRight => (0x08, 0),
        HudManeuver::RoundaboutExit(exit) => {
            let clamped = if exit == 0 {
                1
            } else if exit > MAX_ROUNDABOUT_EXIT {
                MAX_ROUNDABOUT_EXIT
            } else {
                exit
            };
            (0x09, clamped)
        }
        HudManeuver::MergeLeft => (0x0A, 0),
        HudManeuver::MergeRight => (0x0B, 0),
        HudManeuver::KeepLeft => (0x0C, 0),
        HudManeuver::KeepRight => (0x0D, 0),
        HudManeuver::Arrive => (0x0E, 0),
        HudManeuver::OffRoute => (0x0F, 0),
    }
}

/// Decode `(maneuver_code, roundabout_exit)` back into [`HudManeuver`].
pub const fn wire_to_hud_maneuver(code: u8, roundabout_exit: u8) -> Option<HudManeuver> {
    match code {
        0x00 => Some(HudManeuver::Straight),
        0x01 => Some(HudManeuver::SlightLeft),
        0x02 => Some(HudManeuver::Left),
        0x03 => Some(HudManeuver::SharpLeft),
        0x04 => Some(HudManeuver::SlightRight),
        0x05 => Some(HudManeuver::Right),
        0x06 => Some(HudManeuver::SharpRight),
        0x07 => Some(HudManeuver::UTurnLeft),
        0x08 => Some(HudManeuver::UTurnRight),
        0x09 => {
            if roundabout_exit >= 1 && roundabout_exit <= MAX_ROUNDABOUT_EXIT {
                Some(HudManeuver::RoundaboutExit(roundabout_exit))
            } else {
                None
            }
        }
        0x0A => Some(HudManeuver::MergeLeft),
        0x0B => Some(HudManeuver::MergeRight),
        0x0C => Some(HudManeuver::KeepLeft),
        0x0D => Some(HudManeuver::KeepRight),
        0x0E => Some(HudManeuver::Arrive),
        0x0F => Some(HudManeuver::OffRoute),
        _ => None,
    }
}

/// Encode **PROVISIONAL** ADD HUD guidance (+ optional chunked road-name frames, all `<= 16` B).
pub fn encode_provisional_hud_guidance(state: &HudGuidanceState) -> Vec<VipMessage> {
    let (maneuver_code, exit) = hud_maneuver_to_wire(state.maneuver);
    let dist = state.distance_m.min(MAX_HUD_DISTANCE_M);
    let speed = state
        .speed_limit_kph
        .map(|s| s.min(MAX_HUD_SPEED_LIMIT_KPH))
        .unwrap_or(0);
    let mut flags = 0x01u8; // bit 0: active
    if state.speed_limit_kph.is_some() {
        flags |= 0x02;
    }
    if state.road_name.is_some() {
        flags |= 0x04;
    }
    let dist_le = dist.to_le_bytes();
    let speed_le = speed.to_le_bytes();

    let mut frames = Vec::with_capacity(4);
    frames.push(VipMessage {
        msg_id: PROVISIONAL_MSG_ADD_HUD_GUIDANCE,
        payload: vec![
            SUBCMD_HUD_GUIDANCE,
            flags,
            maneuver_code,
            exit,
            dist_le[0],
            dist_le[1],
            dist_le[2],
            dist_le[3],
            speed_le[0],
            speed_le[1],
        ],
    });

    if let Some(ref road) = state.road_name {
        let chunks: Vec<&[u8]> = road.as_bytes().chunks(MAX_HUD_TEXT_CHUNK_BYTES).collect();
        let total = chunks.len() as u8;
        for (idx, chunk) in chunks.into_iter().enumerate() {
            let mut payload = Vec::with_capacity(4 + chunk.len());
            payload.push(SUBCMD_HUD_TEXT);
            payload.push(idx as u8);
            payload.push(total);
            payload.push(chunk.len() as u8);
            payload.extend_from_slice(chunk);
            frames.push(VipMessage {
                msg_id: PROVISIONAL_MSG_ADD_HUD_TEXT,
                payload,
            });
        }
    }

    frames
}

/// Decode a **PROVISIONAL** ADD HUD guidance frame (`0x0380`).
pub fn decode_provisional_hud_guidance(msg: &VipMessage) -> Option<HudGuidanceState> {
    if msg.msg_id != PROVISIONAL_MSG_ADD_HUD_GUIDANCE
        || msg.payload.len() != 10
        || msg.payload[0] != SUBCMD_HUD_GUIDANCE
    {
        return None;
    }
    let flags = msg.payload[1];
    if (flags & 0x01) == 0 || (flags & !0x07) != 0 {
        return None;
    }
    let maneuver = wire_to_hud_maneuver(msg.payload[2], msg.payload[3])?;
    let distance_m = u32::from_le_bytes([
        msg.payload[4],
        msg.payload[5],
        msg.payload[6],
        msg.payload[7],
    ]);
    if distance_m > MAX_HUD_DISTANCE_M {
        return None;
    }
    let speed_raw = u16::from_le_bytes([msg.payload[8], msg.payload[9]]);
    let speed_limit_kph = if (flags & 0x02) != 0 {
        if speed_raw > MAX_HUD_SPEED_LIMIT_KPH {
            return None;
        }
        Some(speed_raw)
    } else {
        None
    };
    Some(HudGuidanceState {
        maneuver,
        distance_m,
        road_name: None,
        speed_limit_kph,
    })
}

/// Decode a **PROVISIONAL** ADD HUD text-chunk frame (`0x0383`) into `(chunk_idx, total_chunks, text)`.
pub fn decode_provisional_hud_text_chunk(msg: &VipMessage) -> Option<(u8, u8, String)> {
    if msg.msg_id != PROVISIONAL_MSG_ADD_HUD_TEXT
        || msg.payload.len() < 4
        || msg.payload[0] != SUBCMD_HUD_TEXT
    {
        return None;
    }
    let idx = msg.payload[1];
    let total = msg.payload[2];
    let len = msg.payload[3] as usize;
    if total == 0
        || idx >= total
        || len == 0
        || len > MAX_HUD_TEXT_CHUNK_BYTES
        || msg.payload.len() != 4 + len
    {
        return None;
    }
    let bytes = &msg.payload[4..4 + len];
    if !bytes.iter().all(|&b| (0x20..=0x7E).contains(&b)) {
        return None;
    }
    Some((idx, total, String::from_utf8(bytes.to_vec()).ok()?))
}

/// Encode a **PROVISIONAL** ADD HUD brightness frame (`0x0381`).
pub fn encode_provisional_hud_brightness(percent: u8) -> VipMessage {
    VipMessage {
        msg_id: PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS,
        payload: vec![SUBCMD_HUD_BRIGHTNESS, percent.min(100)],
    }
}

/// Decode a **PROVISIONAL** ADD HUD brightness frame (`0x0381`).
pub fn decode_provisional_hud_brightness(msg: &VipMessage) -> Option<u8> {
    if msg.msg_id != PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS
        || msg.payload.len() != 2
        || msg.payload[0] != SUBCMD_HUD_BRIGHTNESS
        || msg.payload[1] > 100
    {
        return None;
    }
    Some(msg.payload[1])
}

/// Encode a **PROVISIONAL** ADD HUD clear frame (`0x0382`).
pub fn encode_provisional_hud_clear() -> VipMessage {
    VipMessage {
        msg_id: PROVISIONAL_MSG_ADD_HUD_CLEAR,
        payload: vec![SUBCMD_HUD_CLEAR],
    }
}

/// Stateful Mazda Gen-1 Active Driving Display (ADD HUD) controller.
#[derive(Debug, Clone)]
pub struct MazdaAddHudController {
    present: bool,
    guidance: Option<HudGuidanceState>,
    brightness_percent: u8,
}

impl Default for MazdaAddHudController {
    fn default() -> Self {
        Self::new(false)
    }
}

impl MazdaAddHudController {
    pub fn new(present: bool) -> Self {
        Self {
            present,
            guidance: None,
            brightness_percent: 80,
        }
    }

    pub fn is_present(&self) -> bool {
        self.present
    }

    pub fn set_present(&mut self, present: bool) {
        self.present = present;
        if !present {
            self.guidance = None;
        }
    }

    pub fn guidance(&self) -> Option<&HudGuidanceState> {
        self.guidance.as_ref()
    }

    pub fn brightness_percent(&self) -> u8 {
        self.brightness_percent
    }

    /// Process a [`HudCommand`], enforcing hardware presence, sanitization, and FMVSS 111 Reverse interlock.
    ///
    /// Returned provisional [`VipMessage`] frames MUST only be transmitted on the VIP SPI bus when
    /// `OemBusTxPolicy::add_hud_tx_enabled == true`.
    pub fn handle_command(
        &mut self,
        cmd: HudCommand,
        reverse_active: bool,
    ) -> Result<Vec<VipMessage>, HalError> {
        match cmd {
            HudCommand::ClearHud | HudCommand::SetNavGuidance { active: false, .. } => {
                self.guidance = None;
                if self.present {
                    Ok(vec![encode_provisional_hud_clear()])
                } else {
                    Ok(Vec::new())
                }
            }
            HudCommand::SetNavGuidance {
                active: true,
                maneuver,
                distance_m,
                road_name,
                speed_limit_kph,
            } => {
                if !self.present {
                    return Err(HalError(
                        "Active Driving Display (ADD HUD) hardware not present on this vehicle"
                            .into(),
                    ));
                }
                if reverse_active {
                    return Err(HalError(
                        "FMVSS 111: ADD HUD navigation guidance inhibited while Reverse is engaged"
                            .into(),
                    ));
                }
                let normalized_maneuver = match maneuver {
                    HudManeuver::RoundaboutExit(n) => {
                        HudManeuver::RoundaboutExit(n.clamp(1, MAX_ROUNDABOUT_EXIT))
                    }
                    other => other,
                };
                let state = HudGuidanceState {
                    maneuver: normalized_maneuver,
                    distance_m: distance_m.min(MAX_HUD_DISTANCE_M),
                    road_name: road_name.as_deref().and_then(sanitize_hud_road_name),
                    speed_limit_kph: speed_limit_kph.map(|s| s.min(MAX_HUD_SPEED_LIMIT_KPH)),
                };
                let frames = encode_provisional_hud_guidance(&state);
                self.guidance = Some(state);
                Ok(frames)
            }
            HudCommand::SetHudBrightness { percent } => {
                if !self.present {
                    return Err(HalError(
                        "Active Driving Display (ADD HUD) hardware not present on this vehicle"
                            .into(),
                    ));
                }
                if reverse_active {
                    return Err(HalError(
                        "FMVSS 111: ADD HUD brightness mutation inhibited while Reverse is engaged"
                            .into(),
                    ));
                }
                let clamped = percent.min(100);
                self.brightness_percent = clamped;
                Ok(vec![encode_provisional_hud_brightness(clamped)])
            }
        }
    }
}

// ── 4. Mazda BCM / ADD HUD Vehicle Settings Controller ──────────────────────

/// Map [`VehicleSettingKey`] to its provisional BCM wire key code (`0x01..=0x0A`).
pub const fn vehicle_setting_key_to_wire(key: VehicleSettingKey) -> u8 {
    match key {
        VehicleSettingKey::WalkAwayLock => 0x01,
        VehicleSettingKey::ThreeBlinkTurnSignal => 0x02,
        VehicleSettingKey::AutoHeadlightSensitivity => 0x03,
        VehicleSettingKey::HudHeight => 0x04,
        VehicleSettingKey::InteriorLightTimeoutSec => 0x05,
        VehicleSettingKey::AutoRelockTimeSec => 0x06,
        VehicleSettingKey::RainSensingWipers => 0x07,
        VehicleSettingKey::DoorLockMode => 0x08,
        VehicleSettingKey::HudBrightness => 0x09,
        VehicleSettingKey::HudTilt => 0x0A,
    }
}

/// Map a provisional BCM wire key code (`0x01..=0x0A`) back to [`VehicleSettingKey`].
pub const fn wire_to_vehicle_setting_key(code: u8) -> Option<VehicleSettingKey> {
    match code {
        0x01 => Some(VehicleSettingKey::WalkAwayLock),
        0x02 => Some(VehicleSettingKey::ThreeBlinkTurnSignal),
        0x03 => Some(VehicleSettingKey::AutoHeadlightSensitivity),
        0x04 => Some(VehicleSettingKey::HudHeight),
        0x05 => Some(VehicleSettingKey::InteriorLightTimeoutSec),
        0x06 => Some(VehicleSettingKey::AutoRelockTimeSec),
        0x07 => Some(VehicleSettingKey::RainSensingWipers),
        0x08 => Some(VehicleSettingKey::DoorLockMode),
        0x09 => Some(VehicleSettingKey::HudBrightness),
        0x0A => Some(VehicleSettingKey::HudTilt),
        _ => None,
    }
}

/// Encode a **PROVISIONAL** BCM/HUD vehicle-setting write frame (`0x0390`, 7-byte payload).
pub fn encode_provisional_bcm_setting(
    key: VehicleSettingKey,
    value: &VehicleSettingValue,
) -> Result<VipMessage, HalError> {
    key.validate_value(value)?;
    let (kind, raw_i32) = match value {
        VehicleSettingValue::Bool(b) => (BCM_VAL_KIND_BOOL, i32::from(*b)),
        VehicleSettingValue::Int(v) => (BCM_VAL_KIND_INT, *v),
    };
    let le = raw_i32.to_le_bytes();
    Ok(VipMessage {
        msg_id: PROVISIONAL_MSG_BCM_SETTING_SET,
        payload: vec![
            SUBCMD_BCM_SET,
            vehicle_setting_key_to_wire(key),
            kind,
            le[0],
            le[1],
            le[2],
            le[3],
        ],
    })
}

/// Decode a **PROVISIONAL** BCM/HUD vehicle-setting write frame (`0x0390`).
pub fn decode_provisional_bcm_setting(
    msg: &VipMessage,
) -> Option<(VehicleSettingKey, VehicleSettingValue)> {
    if msg.msg_id != PROVISIONAL_MSG_BCM_SETTING_SET
        || msg.payload.len() != 7
        || msg.payload[0] != SUBCMD_BCM_SET
    {
        return None;
    }
    let key = wire_to_vehicle_setting_key(msg.payload[1])?;
    let raw_i32 = i32::from_le_bytes([
        msg.payload[3],
        msg.payload[4],
        msg.payload[5],
        msg.payload[6],
    ]);
    let value = match msg.payload[2] {
        BCM_VAL_KIND_BOOL => match raw_i32 {
            0 => VehicleSettingValue::Bool(false),
            1 => VehicleSettingValue::Bool(true),
            _ => return None,
        },
        BCM_VAL_KIND_INT => VehicleSettingValue::Int(raw_i32),
        _ => return None,
    };
    key.validate_value(&value).ok()?;
    Some((key, value))
}

/// Stateful Mazda Gen-1 BCM / ADD HUD vehicle settings controller.
#[derive(Debug, Clone)]
pub struct MazdaBcmSettingsController {
    has_add_hud_hw: bool,
    values: HashMap<VehicleSettingKey, VehicleSettingValue>,
}

impl Default for MazdaBcmSettingsController {
    fn default() -> Self {
        Self::new(false)
    }
}

impl MazdaBcmSettingsController {
    pub fn new(has_add_hud_hw: bool) -> Self {
        Self {
            has_add_hud_hw,
            values: HashMap::new(),
        }
    }

    pub fn has_add_hud_hw(&self) -> bool {
        self.has_add_hud_hw
    }

    pub fn set_add_hud_present(&mut self, present: bool) {
        self.has_add_hud_hw = present;
        if !present {
            self.values.retain(|k, _| !k.requires_hud());
        }
    }

    pub fn get(&self, key: VehicleSettingKey) -> VehicleSettingValue {
        self.values
            .get(&key)
            .cloned()
            .unwrap_or_else(|| key.default_value())
    }

    /// Process a [`VehicleSettingCommand`], enforcing FMVSS 111 Reverse interlock, ADD HUD
    /// hardware presence, and strict type/range validation.
    pub fn handle_command(
        &mut self,
        cmd: VehicleSettingCommand,
        reverse_active: bool,
    ) -> Result<(VipMessage, CarEvent), HalError> {
        let VehicleSettingCommand::Set { key, value } = cmd;
        if reverse_active {
            return Err(HalError(
                "FMVSS 111: vehicle setting mutation inhibited while Reverse is engaged".into(),
            ));
        }
        if key.requires_hud() && !self.has_add_hud_hw {
            return Err(HalError(format!(
                "vehicle setting '{}' requires Active Driving Display (ADD HUD) hardware",
                key.as_str()
            )));
        }
        let msg = encode_provisional_bcm_setting(key, &value)?;
        self.values.insert(key, value.clone());
        let ev = CarEvent::VehicleSetting(VehicleSettingEvent::Changed { key, value });
        Ok((msg, ev))
    }

    /// Build honest capability descriptors reflecting ADD HUD presence and opt-in TX gate.
    ///
    /// Because BCM MsgIDs remain provisional until stock v74 disassembly, supported entries always
    /// report [`CapabilitySupport::OptInExperimental`] (never falsely [`CapabilitySupport::Verified`]).
    pub fn descriptors(&self, tx_enabled: bool) -> Vec<VehicleSettingDescriptor> {
        VehicleSettingKey::ALL
            .iter()
            .map(|&key| {
                if key.requires_hud() && !self.has_add_hud_hw {
                    key.descriptor(CapabilitySupport::Unsupported, false)
                } else {
                    key.descriptor(CapabilitySupport::OptInExperimental, tx_enabled)
                }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vip;

    #[test]
    fn vbs_am_eq_frames_match_verified_v74_layout_and_roundtrip_both_encodings() {
        let expected_ids = [
            (AudioEqParam::Bass, 0x2C),
            (AudioEqParam::Treble, 0x2E),
            (AudioEqParam::Fade, 0x30),
            (AudioEqParam::Balance, 0x32),
            (AudioEqParam::SpeedVolume, 0x34),
            (AudioEqParam::Centerpoint, 0x83),
            (AudioEqParam::AudioPilot, 0x84),
        ];

        for (param, expected_id) in expected_ids {
            assert_eq!(audio_eq_param_to_vbs_am_id(param), expected_id);
            assert_eq!(vbs_am_id_to_audio_eq_param(expected_id), Some(param));

            for encoding in [
                VbsAmValueEncoding::ZeroOffset,
                VbsAmValueEncoding::SignedTwosComplement,
            ] {
                for v in param.min_value()..=param.max_value() {
                    let msg = encode_vbs_am_eq_frame(param, v, encoding);
                    assert_eq!(msg.msg_id, MSG_AM_AUDIO_SETTINGS);
                    assert_eq!(msg.payload.len(), 3);
                    assert_eq!(msg.payload[0], VBS_CMD_PREFIX);
                    assert_eq!(msg.payload[1], expected_id);

                    // Full 20-byte VIP SPI encode/decode round-trip.
                    let wire = msg.encode();
                    let vip::RxFrame::Data(rx) = vip::decode_rx(&wire) else {
                        panic!("expected valid VIP data frame");
                    };
                    assert_eq!(decode_vbs_am_eq_frame(&rx, encoding), Some((param, v)));
                }
            }
        }

        // Verify exact byte values for signed neutral & extremes under both conventions.
        let bass_zero_off = encode_vbs_am_eq_frame(AudioEqParam::Bass, -6, VbsAmValueEncoding::ZeroOffset);
        assert_eq!(bass_zero_off.payload, vec![0xA0, 0x2C, 0]);
        let bass_mid_off = encode_vbs_am_eq_frame(AudioEqParam::Bass, 0, VbsAmValueEncoding::ZeroOffset);
        assert_eq!(bass_mid_off.payload, vec![0xA0, 0x2C, 6]);
        let bass_neg_twos = encode_vbs_am_eq_frame(
            AudioEqParam::Bass,
            -6,
            VbsAmValueEncoding::SignedTwosComplement,
        );
        assert_eq!(bass_neg_twos.payload, vec![0xA0, 0x2C, 0xFA]);
        let cp_on = encode_vbs_am_eq_frame(AudioEqParam::Centerpoint, 1, VbsAmValueEncoding::ZeroOffset);
        assert_eq!(cp_on.payload, vec![0xA0, 0x83, 1]);
    }

    #[test]
    fn bose_eq_rejects_bose_only_params_on_standard_line_and_resets_on_downgrade() {
        let mut eq = MazdaBoseEqController::new(AmplifierProfile::StandardLine);
        assert!(eq.set_param(AudioEqParam::Centerpoint, 1).is_err());
        assert!(eq.set_param(AudioEqParam::AudioPilot, 1).is_err());
        assert_eq!(eq.get(AudioEqParam::Centerpoint), 0);

        let (msg, ev) = eq.set_param(AudioEqParam::Bass, 99).unwrap();
        assert_eq!(msg.payload, vec![0xA0, 0x2C, 12]);
        assert_eq!(
            ev,
            CarEvent::Audio(AudioEvent::EqParamChanged {
                param: AudioEqParam::Bass,
                value: 6,
            })
        );

        eq.set_profile(AmplifierProfile::BoseExternalAmp);
        eq.set_param(AudioEqParam::Centerpoint, 1).unwrap();
        eq.set_param(AudioEqParam::AudioPilot, 1).unwrap();
        assert_eq!(eq.get(AudioEqParam::Centerpoint), 1);
        assert_eq!(eq.get(AudioEqParam::AudioPilot), 1);

        // Downgrading back to StandardLine clears stale Bose-only flags.
        eq.set_profile(AmplifierProfile::StandardLine);
        assert_eq!(eq.get(AudioEqParam::Centerpoint), 0);
        assert_eq!(eq.get(AudioEqParam::AudioPilot), 0);
    }

    #[test]
    fn provisional_msg_ids_stay_within_10bit_vip_range_and_never_collide_with_verified_ids() {
        let provisional = [
            PROVISIONAL_MSG_ADD_HUD_GUIDANCE,
            PROVISIONAL_MSG_ADD_HUD_BRIGHTNESS,
            PROVISIONAL_MSG_ADD_HUD_CLEAR,
            PROVISIONAL_MSG_ADD_HUD_TEXT,
            PROVISIONAL_MSG_BCM_SETTING_SET,
        ];
        for id in provisional {
            assert!(id <= 0x03ff, "VIP RX masks MsgID to 10 bits");
            assert!(
                id >= 0x0380,
                "provisional MsgIDs must stay above verified 0x0002..=0x020a space"
            );
        }
    }

    #[test]
    fn hud_road_name_sanitization_and_chunked_vip_roundtrip() {
        assert_eq!(
            sanitize_hud_road_name("  \x1b[31mMain\x00\tSt\r\n  "),
            Some("Main St".to_string())
        );
        assert_eq!(sanitize_hud_road_name("\x1b[0m   \x07\n\t"), None);
        let long = "E Washington Ave & N Blair St Extended Parkway 99";
        let sanitized = sanitize_hud_road_name(long).unwrap();
        assert_eq!(sanitized.len(), MAX_HUD_ROAD_NAME_LEN);
        assert_eq!(sanitized, "E Washington Ave & N Blair St Ex");

        let mut hud = MazdaAddHudController::new(true);
        let frames = hud
            .handle_command(
                HudCommand::SetNavGuidance {
                    active: true,
                    maneuver: HudManeuver::RoundaboutExit(3),
                    distance_m: 420,
                    road_name: Some(long.into()),
                    speed_limit_kph: Some(55),
                },
                false,
            )
            .unwrap();
        assert_eq!(frames.len(), 4); // 1 guidance + 3 text chunks (12 + 12 + 8 = 32)
        for frame in &frames {
            assert!(
                frame.payload.len() <= 16,
                "VIP SPI payload must never exceed 16 bytes (got {})",
                frame.payload.len()
            );
            let wire = frame.encode();
            let vip::RxFrame::Data(rx) = vip::decode_rx(&wire) else {
                panic!("expected valid VIP data frame");
            };
            assert_eq!(rx, *frame);
        }

        let decoded_nav = decode_provisional_hud_guidance(&frames[0]).unwrap();
        assert_eq!(decoded_nav.maneuver, HudManeuver::RoundaboutExit(3));
        assert_eq!(decoded_nav.distance_m, 420);
        assert_eq!(decoded_nav.speed_limit_kph, Some(55));

        let mut reassembled = String::new();
        for (i, frame) in frames[1..].iter().enumerate() {
            let (idx, total, chunk) = decode_provisional_hud_text_chunk(frame).unwrap();
            assert_eq!(idx, i as u8);
            assert_eq!(total, 3);
            reassembled.push_str(&chunk);
        }
        assert_eq!(reassembled, sanitized);
    }

    #[test]
    fn hud_all_maneuvers_brightness_and_bcm_settings_roundtrip() {
        let maneuvers = [
            HudManeuver::Straight,
            HudManeuver::SlightLeft,
            HudManeuver::Left,
            HudManeuver::SharpLeft,
            HudManeuver::SlightRight,
            HudManeuver::Right,
            HudManeuver::SharpRight,
            HudManeuver::UTurnLeft,
            HudManeuver::UTurnRight,
            HudManeuver::RoundaboutExit(1),
            HudManeuver::RoundaboutExit(12),
            HudManeuver::MergeLeft,
            HudManeuver::MergeRight,
            HudManeuver::KeepLeft,
            HudManeuver::KeepRight,
            HudManeuver::Arrive,
            HudManeuver::OffRoute,
        ];
        for m in maneuvers {
            let (code, exit) = hud_maneuver_to_wire(m);
            assert_eq!(wire_to_hud_maneuver(code, exit), Some(m));
        }

        let b_msg = encode_provisional_hud_brightness(140);
        assert_eq!(decode_provisional_hud_brightness(&b_msg), Some(100));

        for key in VehicleSettingKey::ALL {
            let val = key.default_value();
            let msg = encode_provisional_bcm_setting(key, &val).unwrap();
            assert!(msg.payload.len() <= 16);
            let wire = msg.encode();
            let vip::RxFrame::Data(rx) = vip::decode_rx(&wire) else {
                panic!("expected valid VIP data frame");
            };
            assert_eq!(decode_provisional_bcm_setting(&rx), Some((key, val)));
        }
    }
}
