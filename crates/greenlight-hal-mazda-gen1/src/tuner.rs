//! Mazda Gen-1 Dual-Bus FM/AM Tuner (TAU) & Live RDS/RBDS HAL
//!
//! Coordinates with GitHub Issues #4 & #9:
//! - **Bus 1 (Control / Tuning / Audio Route):** Vehicle CAN ↔ Renesas VIP SPI
//!   (`VBS_RADIO` message range `0x0100..=0x01ff`, excluding `0x0118` Reverse Lamp
//!   and `0x0160` SPI Comm Ready).
//! - **Bus 2 (Live RDS/RBDS & HD Radio PAD):** Dedicated RS-485 serial link on
//!   i.MX6 `UART5` (`/dev/ttymxc4`, IRQ 62) + `DO_RS485_BUF_EN` (`jciTds`).
//! - **Preset Table & Bench RDS Simulator:** Deterministic North American FM/AM
//!   preset state and reproducible `jciTds` RS-485 packet generator for bench & CI testing.

use crate::vip::VipMessage;
use greenlight_hal::{
    rbds_pty_name, CarEvent, RdsMetadata, TunerBand, TunerCommand, TunerEvent, TunerPreset,
};

// ── Bus 1: Provisional VBS_RADIO VIP SPI Message IDs (0x0100..=0x01ff) ───────
//
// SAFETY NOTE (P0-4 / Issue #4 Milestone 3): Exact Mazda OEM `VBS_RADIO` SPI MsgIDs
// and binary payload layouts have NOT yet been extracted from stock NAND (`vim_app` /
// `mod_radio_manage_svc`). Live VIP TX/RX handling of `0x0101..0x0111` is therefore
// gated OFF by default (`MazdaGen1Hal::set_vip_radio_tx_enabled(false)` and
// `VipLinkState::set_vip_radio_rx_enabled(false)`) until verified on bench hardware!

/// Provisional i.MX6 -> VIP: Tune TAU to explicit band + frequency (`[band, freq_khz_le_u32]`).
pub const MSG_RADIO_TUNE_FREQ: u16 = 0x0101;
/// Provisional i.MX6 -> VIP: Auto-seek up (`1`) or down (`0`) (`[band, up]`).
pub const MSG_RADIO_SEEK: u16 = 0x0102;
/// Provisional i.MX6 -> VIP: Select tuner band (`[band: 0=FM, 1=AM]`).
pub const MSG_RADIO_BAND: u16 = 0x0103;
/// Provisional i.MX6 -> VIP: Enable/disable TAU analog audio route (`[enable, band]`).
pub const MSG_RADIO_AUDIO_ROUTE: u16 = 0x0104;
/// Provisional i.MX6 -> VIP: Recall stored TAU hardware preset (`[slot_idx]`).
pub const MSG_RADIO_PRESET_RECALL: u16 = 0x0105;

/// Provisional VIP -> i.MX6: Live TAU tuner status (`[band, freq_khz_le_u32, flags, rssi_0_100]`).
pub const MSG_RADIO_STATUS: u16 = 0x0110;
/// Provisional VIP -> i.MX6: TAU seek completed status (`[band, freq_khz_le_u32, flags, rssi_0_100]`).
pub const MSG_RADIO_SEEK_COMPLETE: u16 = 0x0111;

pub const RADIO_FLAG_STEREO: u8 = 1 << 0;
pub const RADIO_FLAG_RDS_LOCK: u8 = 1 << 1;
pub const RADIO_FLAG_SEEKING: u8 = 1 << 2;

// ── Bus 2: UART5 RS-485 (`jciTds`) Constants ─────────────────────────────────

pub const RS485_UART_DEV: &str = "/dev/ttymxc4";
pub const RS485_BAUD: u32 = 38_400;

/// Binary `jciTds` RS-485 sync magic (`[0xA5, 0x5A, payload_len, frame_type, payload..., csum]`).
pub const TDS_SYNC_0: u8 = 0xA5;
pub const TDS_SYNC_1: u8 = 0x5A;
/// Group 0A/0B: PI + PTY/TP/TA/Stereo + 2-char PS segment (`seg 0..=3`).
pub const TDS_FRAME_RDS_GROUP_0A: u8 = 0x01;
/// Group 2A/2B: A/B flag + 4-char RadioText segment (`seg 0..=15`).
pub const TDS_FRAME_RDS_GROUP_2A: u8 = 0x02;
/// Consolidated `jciTds` metadata summary packet (PI, PTY, stereo, HD subchannel, PS, RT).
pub const TDS_FRAME_RDS_SUMMARY: u8 = 0x03;
/// Hard ceiling on binary `jciTds` payload length (prevents false `0xA5 0x5A 0xFF` stalls).
pub const TDS_MAX_PAYLOAD: usize = 128;
/// Hard ceiling on ASCII `$TDS,...*XX\n` line length.
pub const TDS_MAX_ASCII_LINE: usize = 160;
/// Hard ceiling on streaming parser buffer bytes (bounds RAM even under hostile fuzz input).
pub const TDS_MAX_BUF: usize = 1024;
/// Maximum valid worldwide FM frequency (kHz) accepted by `decode_vip_radio_msg()`.
pub const FM_VALID_MAX_KHZ: u32 = 108_000;

// ── North American Band Limits & Step Sizes ──────────────────────────────────

pub const FM_MIN_KHZ: u32 = 87_500;
pub const FM_MAX_KHZ: u32 = 107_900;
pub const FM_STEP_KHZ: u32 = 200;
pub const AM_MIN_KHZ: u32 = 530;
pub const AM_MAX_KHZ: u32 = 1_710;
pub const AM_STEP_KHZ: u32 = 10;

pub const fn band_to_wire(band: TunerBand) -> u8 {
    match band {
        TunerBand::Fm => 0,
        TunerBand::Am => 1,
    }
}

pub const fn band_from_wire(code: u8) -> Option<TunerBand> {
    match code {
        0 => Some(TunerBand::Fm),
        1 => Some(TunerBand::Am),
        _ => None,
    }
}

/// Clamp and snap a frequency to the valid North American channel grid for `band`.
pub const fn clamp_band_freq_khz(band: TunerBand, freq_khz: u32) -> u32 {
    match band {
        TunerBand::Fm => {
            let c = if freq_khz < FM_MIN_KHZ {
                FM_MIN_KHZ
            } else if freq_khz > FM_MAX_KHZ {
                FM_MAX_KHZ
            } else {
                freq_khz
            };
            // Snap onto 200 kHz odd-100 kHz grid (87.5, 87.7, ..., 107.9 MHz)
            let steps = (c - FM_MIN_KHZ + FM_STEP_KHZ / 2) / FM_STEP_KHZ;
            let snapped = FM_MIN_KHZ + steps * FM_STEP_KHZ;
            if snapped > FM_MAX_KHZ {
                FM_MAX_KHZ
            } else {
                snapped
            }
        }
        TunerBand::Am => {
            let c = if freq_khz < AM_MIN_KHZ {
                AM_MIN_KHZ
            } else if freq_khz > AM_MAX_KHZ {
                AM_MAX_KHZ
            } else {
                freq_khz
            };
            let steps = (c - AM_MIN_KHZ + AM_STEP_KHZ / 2) / AM_STEP_KHZ;
            let snapped = AM_MIN_KHZ + steps * AM_STEP_KHZ;
            if snapped > AM_MAX_KHZ {
                AM_MAX_KHZ
            } else {
                snapped
            }
        }
    }
}

/// Encode a `VBS_RADIO` VIP SPI tune command (`MSG_RADIO_TUNE_FREQ = 0x0101`).
pub fn encode_tune_cmd(band: TunerBand, freq_khz: u32) -> VipMessage {
    let freq = clamp_band_freq_khz(band, freq_khz);
    let f = freq.to_le_bytes();
    VipMessage {
        msg_id: MSG_RADIO_TUNE_FREQ,
        payload: vec![band_to_wire(band), f[0], f[1], f[2], f[3]],
    }
}

/// Encode a `VBS_RADIO` VIP SPI seek command (`MSG_RADIO_SEEK = 0x0102`).
pub fn encode_seek_cmd(band: TunerBand, up: bool) -> VipMessage {
    VipMessage {
        msg_id: MSG_RADIO_SEEK,
        payload: vec![band_to_wire(band), u8::from(up)],
    }
}

/// Encode a `VBS_RADIO` VIP SPI band switch command (`MSG_RADIO_BAND = 0x0103`).
pub fn encode_band_cmd(band: TunerBand) -> VipMessage {
    VipMessage {
        msg_id: MSG_RADIO_BAND,
        payload: vec![band_to_wire(band)],
    }
}

/// Encode a `VBS_RADIO` VIP SPI audio route command (`MSG_RADIO_AUDIO_ROUTE = 0x0104`).
pub fn encode_audio_route_cmd(enable: bool, band: TunerBand) -> VipMessage {
    VipMessage {
        msg_id: MSG_RADIO_AUDIO_ROUTE,
        payload: vec![u8::from(enable), band_to_wire(band)],
    }
}

/// Encode a `VBS_RADIO` VIP SPI preset recall command (`MSG_RADIO_PRESET_RECALL = 0x0105`).
pub fn encode_preset_recall_cmd(slot: u8) -> VipMessage {
    VipMessage {
        msg_id: MSG_RADIO_PRESET_RECALL,
        payload: vec![slot],
    }
}

/// Decoded `VBS_RADIO` VIP SPI status message (`0x0110` / `0x0111`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RadioVipStatus {
    pub band: TunerBand,
    pub freq_khz: u32,
    pub stereo: bool,
    pub rds_locked: bool,
    pub seeking: bool,
    pub seek_complete: bool,
    pub signal_strength: u8,
}

impl RadioVipStatus {
    /// Encode back into a VIP SPI status frame (useful for hardware-in-the-loop simulation & tests).
    pub fn to_vip_message(self) -> VipMessage {
        let f = self.freq_khz.to_le_bytes();
        let mut flags = 0u8;
        if self.stereo {
            flags |= RADIO_FLAG_STEREO;
        }
        if self.rds_locked {
            flags |= RADIO_FLAG_RDS_LOCK;
        }
        if self.seeking {
            flags |= RADIO_FLAG_SEEKING;
        }
        VipMessage {
            msg_id: if self.seek_complete {
                MSG_RADIO_SEEK_COMPLETE
            } else {
                MSG_RADIO_STATUS
            },
            payload: vec![
                band_to_wire(self.band),
                f[0],
                f[1],
                f[2],
                f[3],
                flags,
                self.signal_strength.min(100),
            ],
        }
    }
}

/// Decode a provisional `VBS_RADIO` VIP SPI message (`0x0110` / `0x0111`) if recognized
/// and within valid FM (`87_500..=108_000 kHz`) or AM (`530..=1_710 kHz`) frequency bounds.
pub fn decode_vip_radio_msg(msg: &VipMessage) -> Option<RadioVipStatus> {
    let seek_complete = match msg.msg_id {
        MSG_RADIO_STATUS => false,
        MSG_RADIO_SEEK_COMPLETE => true,
        _ => return None,
    };
    if msg.payload.len() < 7 {
        return None;
    }
    let band = band_from_wire(msg.payload[0])?;
    let freq_khz = u32::from_le_bytes([
        msg.payload[1],
        msg.payload[2],
        msg.payload[3],
        msg.payload[4],
    ]);
    let freq_valid = match band {
        TunerBand::Fm => (FM_MIN_KHZ..=FM_VALID_MAX_KHZ).contains(&freq_khz),
        TunerBand::Am => (AM_MIN_KHZ..=AM_MAX_KHZ).contains(&freq_khz),
    };
    if !freq_valid {
        return None;
    }
    let flags = msg.payload[5];
    let signal_strength = msg.payload[6].min(100);
    Some(RadioVipStatus {
        band,
        freq_khz,
        stereo: (flags & RADIO_FLAG_STEREO) != 0,
        rds_locked: (flags & RADIO_FLAG_RDS_LOCK) != 0,
        seeking: (flags & RADIO_FLAG_SEEKING) != 0,
        seek_complete,
        signal_strength,
    })
}

// ── Bus 2: UART5 RS-485 `jciTds` RDS/RBDS Framing & Streaming Parser ─────────

fn tds_checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

fn encode_tds_binary(frame_type: u8, payload: &[u8]) -> Vec<u8> {
    let len = payload.len().min(TDS_MAX_PAYLOAD);
    let mut out = Vec::with_capacity(len + 5);
    out.push(TDS_SYNC_0);
    out.push(TDS_SYNC_1);
    out.push(len as u8);
    out.push(frame_type);
    out.extend_from_slice(&payload[..len]);
    let csum = tds_checksum(&out[2..]);
    out.push(csum);
    out
}

/// Encode a binary `jciTds` Group 0A frame (2 characters of 8-char PS + PI/PTY/TP/TA/Stereo).
pub fn encode_tds_group_0a(
    pi_code: u16,
    pty_code: u8,
    tp: bool,
    ta: bool,
    stereo: bool,
    segment_idx: u8,
    chars: [u8; 2],
) -> Vec<u8> {
    let pi = pi_code.to_le_bytes();
    let mut pty_flags = pty_code & 0x1f;
    if tp {
        pty_flags |= 1 << 5;
    }
    if ta {
        pty_flags |= 1 << 6;
    }
    if stereo {
        pty_flags |= 1 << 7;
    }
    encode_tds_binary(
        TDS_FRAME_RDS_GROUP_0A,
        &[pi[0], pi[1], pty_flags, segment_idx & 0x03, chars[0], chars[1]],
    )
}

/// Encode a binary `jciTds` Group 2A frame (4 characters of 64-char RadioText + A/B toggle).
pub fn encode_tds_group_2a(ab_flag: bool, segment_idx: u8, chars: [u8; 4]) -> Vec<u8> {
    encode_tds_binary(
        TDS_FRAME_RDS_GROUP_2A,
        &[
            u8::from(ab_flag),
            segment_idx & 0x0f,
            chars[0],
            chars[1],
            chars[2],
            chars[3],
        ],
    )
}

/// Encode a human-readable `$TDS,...*XX\n` diagnostic RS-485 line (NMEA XOR checksum).
pub fn encode_tds_ascii_line(meta: &RdsMetadata) -> String {
    let mut body = String::from("TDS");
    if let Some(ref ps) = meta.ps_name {
        body.push_str(",PS=");
        body.push_str(&sanitize_ascii_field(ps));
    }
    if let Some(ref rt) = meta.radio_text {
        body.push_str(",RT=");
        body.push_str(&sanitize_ascii_field(rt));
    }
    body.push_str(&format!(",PTY={}", meta.pty_code & 0x1f));
    body.push_str(&format!(",ST={}", u8::from(meta.stereo)));
    if let Some(pi) = meta.pi_code {
        body.push_str(&format!(",PI={pi:04X}"));
    }
    if let Some(hd) = meta.hd_subchannel {
        body.push_str(&format!(",HD={hd}"));
    }
    let xor = body.bytes().fold(0u8, |acc, b| acc ^ b);
    format!("${body}*{xor:02X}\n")
}

fn sanitize_ascii_field(s: &str) -> String {
    s.chars()
        .filter(|&c| c.is_ascii() && c != ',' && c != '*' && c != '\r' && c != '\n')
        .collect()
}

/// Streaming byte-by-byte parser for UART5 (`/dev/ttymxc4`) RS-485 `jciTds` RDS/RBDS packets.
///
/// Accepts both binary `0xA5 0x5A` IEC-62106 group frames and `$TDS,...*XX\n` diagnostic lines,
/// resynchronizing cleanly across arbitrary RS-485 line noise.
#[derive(Debug, Clone)]
pub struct JciTdsParser {
    buf: Vec<u8>,
    ps_buf: [u8; 8],
    ps_mask: u8,
    rt_buf: [u8; 64],
    rt_ab_flag: Option<bool>,
    rt_len: usize,
    rt_cr_pos: Option<usize>,
    meta: RdsMetadata,
    pub valid_frames: u64,
    pub bad_frames: u64,
}

impl Default for JciTdsParser {
    fn default() -> Self {
        Self::new()
    }
}

impl JciTdsParser {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(256),
            ps_buf: [b' '; 8],
            ps_mask: 0,
            rt_buf: [b' '; 64],
            rt_ab_flag: None,
            rt_len: 0,
            rt_cr_pos: None,
            meta: RdsMetadata::default(),
            valid_frames: 0,
            bad_frames: 0,
        }
    }

    /// Clear assembled PS/RT/PI buffers (call whenever tuning to a new frequency).
    pub fn reset_station(&mut self) {
        self.ps_buf = [b' '; 8];
        self.ps_mask = 0;
        self.rt_buf = [b' '; 64];
        self.rt_ab_flag = None;
        self.rt_len = 0;
        self.rt_cr_pos = None;
        self.meta = RdsMetadata::default();
    }

    pub fn metadata(&self) -> &RdsMetadata {
        &self.meta
    }

    /// Feed raw bytes from UART5 RS-485 in bounded chunks; returns `true` if `metadata()` changed.
    ///
    /// Hardened against RS-485 noise and fuzzing (P0-5):
    /// - Internal buffer is strictly bounded to `<= TDS_MAX_BUF` (1024 bytes) even for huge slices.
    /// - Binary `0xA5 0x5A` frames cap `plen <= TDS_MAX_PAYLOAD`, peek and verify checksum BEFORE
    ///   draining, and drop ONLY 1 byte on checksum failure so valid frames inside the window survive.
    /// - ASCII `$` frames require exact `$TDS,` prefix and printable bytes so stray `0x24` bytes
    ///   never stall binary framing.
    pub fn feed_bytes(&mut self, bytes: &[u8]) -> bool {
        let mut updated = false;
        let mut offset = 0usize;
        while offset < bytes.len() {
            if self.buf.len() >= TDS_MAX_BUF {
                // Keep the newest tail (`TDS_MAX_BUF / 2`) so partial trailing frames survive.
                let drop_n = self.buf.len() - (TDS_MAX_BUF / 2);
                self.buf.drain(..drop_n);
            }
            let space = TDS_MAX_BUF - self.buf.len();
            let take = space.min(bytes.len() - offset);
            self.buf.extend_from_slice(&bytes[offset..offset + take]);
            offset += take;
            if self.drain_available() {
                updated = true;
            }
        }
        updated
    }

    fn drain_available(&mut self) -> bool {
        let mut updated = false;
        loop {
            if self.buf.is_empty() {
                break;
            }
            // Binary frame sync: 0xA5 0x5A
            if self.buf[0] == TDS_SYNC_0 {
                if self.buf.len() < 2 {
                    break;
                }
                if self.buf[1] == TDS_SYNC_1 {
                    if self.buf.len() < 5 {
                        break;
                    }
                    let plen = self.buf[2] as usize;
                    if plen > TDS_MAX_PAYLOAD {
                        // False sync with absurd length -> drop 1 byte and resync immediately!
                        self.bad_frames += 1;
                        self.buf.remove(0);
                        continue;
                    }
                    let total = plen + 5;
                    if self.buf.len() < total {
                        break;
                    }
                    // Peek & verify checksum BEFORE draining so valid frames inside a false-sync
                    // window are never destroyed (P0-5)!
                    let expected = tds_checksum(&self.buf[2..total - 1]);
                    if self.buf[total - 1] != expected {
                        self.bad_frames += 1;
                        self.buf.remove(0);
                        continue;
                    }
                    // Copy payload onto stack (zero heap Vec alloc per frame) and drain exact frame.
                    let frame_type = self.buf[3];
                    let mut payload = [0u8; TDS_MAX_PAYLOAD];
                    payload[..plen].copy_from_slice(&self.buf[4..4 + plen]);
                    self.buf.drain(..total);
                    match self.apply_binary_frame(frame_type, &payload[..plen]) {
                        Ok(changed) => {
                            self.valid_frames += 1;
                            if changed {
                                updated = true;
                            }
                        }
                        Err(()) => {
                            self.bad_frames += 1;
                        }
                    }
                    continue;
                }
            }

            // ASCII diagnostic line: must start with exact `$TDS,` prefix and printable ASCII!
            if self.buf[0] == b'$' {
                const PREFIX: &[u8] = b"$TDS,";
                let prefix_check_len = self.buf.len().min(PREFIX.len());
                if self.buf[..prefix_check_len] == PREFIX[..prefix_check_len] {
                    if self.buf.len() < PREFIX.len() {
                        break;
                    }
                    // Scan up to TDS_MAX_ASCII_LINE for '\n', rejecting any binary/non-printable noise.
                    let scan_limit = self.buf.len().min(TDS_MAX_ASCII_LINE);
                    let mut nl_pos = None;
                    let mut invalid_ascii = false;
                    for (idx, &b) in self.buf[PREFIX.len()..scan_limit].iter().enumerate() {
                        if b == b'\n' {
                            nl_pos = Some(PREFIX.len() + idx);
                            break;
                        }
                        if !(0x20..=0x7e).contains(&b) && b != b'\r' {
                            invalid_ascii = true;
                            break;
                        }
                    }
                    if let Some(nl) = nl_pos {
                        let line_len = nl + 1;
                        let mut line_buf = [0u8; TDS_MAX_ASCII_LINE];
                        line_buf[..line_len].copy_from_slice(&self.buf[..line_len]);
                        self.buf.drain(..line_len);
                        if let Ok(line) = std::str::from_utf8(&line_buf[..line_len]) {
                            if self.apply_ascii_line(line) {
                                updated = true;
                            }
                        } else {
                            self.bad_frames += 1;
                        }
                        continue;
                    }
                    if !invalid_ascii && self.buf.len() < TDS_MAX_ASCII_LINE {
                        break;
                    }
                    self.bad_frames += 1;
                }
            }

            // Discard single noise byte and resynchronize on next sync marker.
            self.buf.remove(0);
        }
        updated
    }

    fn apply_binary_frame(&mut self, frame_type: u8, payload: &[u8]) -> Result<bool, ()> {
        match frame_type {
            TDS_FRAME_RDS_GROUP_0A => {
                if payload.len() < 6 {
                    return Err(());
                }
                let pi = u16::from_le_bytes([payload[0], payload[1]]);
                let pty_flags = payload[2];
                let pty = pty_flags & 0x1f;
                let tp = (pty_flags & (1 << 5)) != 0;
                let ta = (pty_flags & (1 << 6)) != 0;
                let stereo = (pty_flags & (1 << 7)) != 0;
                let seg = (payload[3] & 0x03) as usize;
                self.ps_buf[seg * 2] = sanitize_rds_char(payload[4]);
                self.ps_buf[seg * 2 + 1] = sanitize_rds_char(payload[5]);
                self.ps_mask |= 1u8 << seg;

                let mut next = self.meta.clone();
                next.pi_code = Some(pi);
                next.pty_code = pty;
                next.pty_label = if pty == 0 {
                    None
                } else {
                    Some(rbds_pty_name(pty).into())
                };
                next.tp = tp;
                next.ta = ta;
                next.stereo = stereo;
                if self.ps_mask == 0x0f {
                    let ps = sanitize_rds_str(&self.ps_buf);
                    if ps.is_some() {
                        next.ps_name = ps;
                    }
                }
                let changed = next != self.meta;
                self.meta = next;
                Ok(changed)
            }
            TDS_FRAME_RDS_GROUP_2A => {
                if payload.len() < 6 {
                    return Err(());
                }
                let ab = payload[0] != 0;
                let seg = (payload[1] & 0x0f) as usize;
                if self.rt_ab_flag != Some(ab) {
                    self.rt_ab_flag = Some(ab);
                    self.rt_buf = [b' '; 64];
                    self.rt_len = 0;
                    self.rt_cr_pos = None;
                }
                let base = seg * 4;
                for (i, &ch) in payload[2..6].iter().enumerate() {
                    if ch == 0x0d {
                        let pos = base + i;
                        self.rt_cr_pos = Some(match self.rt_cr_pos {
                            Some(prev) => prev.min(pos),
                            None => pos,
                        });
                        break;
                    }
                    self.rt_buf[base + i] = sanitize_rds_char(ch);
                    if base + i + 1 > self.rt_len {
                        self.rt_len = base + i + 1;
                    }
                }
                // P1-7: always cap RadioText at the explicit CR terminator position (if seen),
                // preventing out-of-order segments beyond CR from leaking stale trailing chars!
                let effective_len = self.rt_cr_pos.unwrap_or(self.rt_len).min(64);
                let new_rt = sanitize_rds_str(&self.rt_buf[..effective_len]);
                let changed = self.meta.radio_text != new_rt;
                self.meta.radio_text = new_rt;
                Ok(changed)
            }
            TDS_FRAME_RDS_SUMMARY => {
                if payload.len() < 6 {
                    return Err(());
                }
                let pi = u16::from_le_bytes([payload[0], payload[1]]);
                let pty_flags = payload[2];
                let pty = pty_flags & 0x1f;
                let hd = payload[3];
                let ps_len = payload[4] as usize;
                if payload.len() < 6 + ps_len {
                    return Err(());
                }
                let ps_raw = &payload[5..5 + ps_len];
                let rt_len = payload[5 + ps_len] as usize;
                if payload.len() < 6 + ps_len + rt_len {
                    return Err(());
                }
                let rt_raw = &payload[6 + ps_len..6 + ps_len + rt_len];

                let next = RdsMetadata {
                    pi_code: if pi != 0 { Some(pi) } else { None },
                    ps_name: sanitize_rds_str(ps_raw),
                    radio_text: sanitize_rds_str(rt_raw),
                    pty_code: pty,
                    pty_label: if pty == 0 {
                        None
                    } else {
                        Some(rbds_pty_name(pty).into())
                    },
                    stereo: (pty_flags & (1 << 7)) != 0,
                    tp: (pty_flags & (1 << 5)) != 0,
                    ta: (pty_flags & (1 << 6)) != 0,
                    hd_subchannel: if hd > 0 { Some(hd) } else { None },
                };
                let changed = next != self.meta;
                self.meta = next;
                Ok(changed)
            }
            _ => Err(()),
        }
    }

    fn apply_ascii_line(&mut self, line: &str) -> bool {
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix('$') else {
            self.bad_frames += 1;
            return false;
        };
        let Some((body, csum_hex)) = rest.rsplit_once('*') else {
            self.bad_frames += 1;
            return false;
        };
        let Ok(expected) = u8::from_str_radix(csum_hex, 16) else {
            self.bad_frames += 1;
            return false;
        };
        let calc = body.bytes().fold(0u8, |acc, b| acc ^ b);
        if calc != expected {
            self.bad_frames += 1;
            return false;
        }
        let mut parts = body.split(',');
        if parts.next() != Some("TDS") {
            self.bad_frames += 1;
            return false;
        }
        self.valid_frames += 1;
        let mut next = self.meta.clone();
        for kv in parts {
            if let Some((k, v)) = kv.split_once('=') {
                match k {
                    "PS" => next.ps_name = sanitize_rds_str(v.as_bytes()),
                    "RT" => next.radio_text = sanitize_rds_str(v.as_bytes()),
                    "PTY" => {
                        if let Ok(code) = v.parse::<u8>() {
                            let c = code & 0x1f;
                            next.pty_code = c;
                            next.pty_label = if c == 0 {
                                None
                            } else {
                                Some(rbds_pty_name(c).into())
                            };
                        }
                    }
                    "ST" => next.stereo = v == "1",
                    "TP" => next.tp = v == "1",
                    "TA" => next.ta = v == "1",
                    "PI" => {
                        if let Ok(pi) = u16::from_str_radix(v, 16) {
                            next.pi_code = Some(pi);
                        }
                    }
                    "HD" => {
                        if let Ok(hd) = v.parse::<u8>() {
                            next.hd_subchannel = if hd > 0 { Some(hd) } else { None };
                        }
                    }
                    _ => {}
                }
            }
        }
        let changed = next != self.meta;
        self.meta = next;
        changed
    }
}

fn sanitize_rds_char(b: u8) -> u8 {
    if (0x20..=0x7e).contains(&b) {
        b
    } else {
        b' '
    }
}

fn sanitize_rds_str(raw: &[u8]) -> Option<String> {
    let clean: String = raw
        .iter()
        .map(|&b| sanitize_rds_char(b) as char)
        .collect();
    let trimmed = clean.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

// ── Deterministic Bench RDS Simulator ────────────────────────────────────────

#[derive(Debug, Clone, Copy)]
pub struct SimStation {
    pub freq_khz: u32,
    pub pi_code: u16,
    pub ps_name: &'static str,
    pub pty_code: u8,
    pub stereo: bool,
    pub signal_strength: u8,
    pub tracks: &'static [&'static str],
}

pub const DEFAULT_BENCH_STATIONS: &[SimStation] = &[
    SimStation {
        freq_khz: 89_900,
        pi_code: 0x8A12,
        ps_name: "WORT    ",
        pty_code: 14, // Jazz
        stereo: true,
        signal_strength: 92,
        tracks: &[
            "Miles Davis - So What",
            "Bill Evans - Waltz for Debby",
            "John Coltrane - Naima",
        ],
    },
    SimStation {
        freq_khz: 91_500,
        pi_code: 0x6F04,
        ps_name: "WERN-FM ",
        pty_code: 22, // Public
        stereo: true,
        signal_strength: 88,
        tracks: &[
            "Wisconsin Public Radio - Morning Edition",
            "Bach - Cello Suite No. 1 in G",
        ],
    },
    SimStation {
        freq_khz: 94_100,
        pi_code: 0x71C0,
        ps_name: "WJJO    ",
        pty_code: 5, // Rock
        stereo: true,
        signal_strength: 84,
        tracks: &[
            "Foo Fighters - Everlong",
            "Queens of the Stone Age - No One Knows",
        ],
    },
    SimStation {
        freq_khz: 98_100,
        pi_code: 0x7820,
        ps_name: "WMGN    ",
        pty_code: 7, // Adult Hits
        stereo: true,
        signal_strength: 90,
        tracks: &["Fleetwood Mac - Dreams", "Toto - Africa"],
    },
    SimStation {
        freq_khz: 101_500,
        pi_code: 0x62A8,
        ps_name: "WIBA-FM ",
        pty_code: 6, // Classic Rock
        stereo: true,
        signal_strength: 95,
        tracks: &[
            "Pink Floyd - Time",
            "Steely Dan - Reelin' In the Years",
        ],
    },
    SimStation {
        freq_khz: 105_500,
        pi_code: 0x7955,
        ps_name: "WMMM    ",
        pty_code: 7, // Adult Hits
        stereo: true,
        signal_strength: 86,
        tracks: &[
            "Radiohead - Everything In Its Right Place",
            "Khruangbin - Time (You and I)",
        ],
    },
];

/// Deterministic bench simulator emitting authentic `jciTds` RS-485 Group 0A/2A byte streams.
#[derive(Debug, Clone)]
pub struct BenchRdsSimulator {
    stations: Vec<SimStation>,
    track_period_ms: u64,
}

impl Default for BenchRdsSimulator {
    fn default() -> Self {
        Self::new()
    }
}

impl BenchRdsSimulator {
    pub fn new() -> Self {
        Self {
            stations: DEFAULT_BENCH_STATIONS.to_vec(),
            track_period_ms: 30_000,
        }
    }

    pub fn lookup(&self, freq_khz: u32) -> Option<&SimStation> {
        self.stations.iter().find(|s| s.freq_khz == freq_khz)
    }

    /// Find the next simulated station frequency when seeking up or down on FM.
    pub fn seek_next(&self, current_khz: u32, up: bool) -> u32 {
        if self.stations.is_empty() {
            return clamp_band_freq_khz(
                TunerBand::Fm,
                if up {
                    current_khz + FM_STEP_KHZ
                } else {
                    current_khz.saturating_sub(FM_STEP_KHZ)
                },
            );
        }
        let mut freqs: Vec<u32> = self.stations.iter().map(|s| s.freq_khz).collect();
        freqs.sort_unstable();
        if up {
            freqs
                .iter()
                .copied()
                .find(|&f| f > current_khz)
                .unwrap_or(freqs[0])
        } else {
            freqs
                .iter()
                .rev()
                .copied()
                .find(|&f| f < current_khz)
                .unwrap_or(*freqs.last().unwrap())
        }
    }

    /// Generate authentic binary `jciTds` RS-485 bytes (Group 0A PS + Group 2A RT) for `freq_khz`.
    pub fn generate_jcitds_bytes(&self, freq_khz: u32, now_ms: u64) -> Vec<u8> {
        let Some(st) = self.lookup(freq_khz) else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(192);
        let ps_bytes = st.ps_name.as_bytes();
        for seg in 0u8..4 {
            let c0 = ps_bytes.get((seg * 2) as usize).copied().unwrap_or(b' ');
            let c1 = ps_bytes.get((seg * 2 + 1) as usize).copied().unwrap_or(b' ');
            out.extend_from_slice(&encode_tds_group_0a(
                st.pi_code,
                st.pty_code,
                true,
                false,
                st.stereo,
                seg,
                [c0, c1],
            ));
        }

        if !st.tracks.is_empty() {
            let slot = (now_ms / self.track_period_ms) as usize;
            let ab_flag = (slot & 1) == 1;
            let track = st.tracks[slot % st.tracks.len()].as_bytes();
            let mut padded = [b' '; 64];
            let copy_len = track.len().min(63);
            padded[..copy_len].copy_from_slice(&track[..copy_len]);
            padded[copy_len] = 0x0d; // RDS CR terminator
            let segments = (copy_len + 1).div_ceil(4).min(16);
            for seg in 0..segments {
                let base = seg * 4;
                let chars = [
                    padded[base],
                    padded[base + 1],
                    padded[base + 2],
                    padded[base + 3],
                ];
                out.extend_from_slice(&encode_tds_group_2a(ab_flag, seg as u8, chars));
            }
        }
        out
    }

    /// Build a simulated `RadioVipStatus` for `freq_khz` (matching VIP `0x0110` status).
    pub fn simulate_vip_status(&self, band: TunerBand, freq_khz: u32) -> RadioVipStatus {
        if band == TunerBand::Fm
            && let Some(st) = self.lookup(freq_khz)
        {
            return RadioVipStatus {
                band,
                freq_khz,
                stereo: st.stereo,
                rds_locked: true,
                seeking: false,
                seek_complete: false,
                signal_strength: st.signal_strength,
            };
        }
        RadioVipStatus {
            band,
            freq_khz,
            stereo: false,
            rds_locked: false,
            seeking: false,
            seek_complete: false,
            signal_strength: 18,
        }
    }
}

// ── Stateful Dual-Bus FM Tuner Controller & Preset Table ─────────────────────

#[derive(Debug, Clone)]
pub struct FmTunerController {
    band: TunerBand,
    freq_khz: u32,
    stereo: bool,
    signal_strength: u8,
    seeking: bool,
    presets: Vec<TunerPreset>,
    active_preset: Option<usize>,
    rds_parser: JciTdsParser,
}

impl Default for FmTunerController {
    fn default() -> Self {
        Self::new()
    }
}

impl FmTunerController {
    /// Construct a tuner controller pre-populated with bench/simulator presets.
    /// Production builds that load user presets from persistent storage should use
    /// [`Self::with_presets`].
    pub fn new() -> Self {
        Self::with_bench_presets()
    }

    pub fn with_bench_presets() -> Self {
        let presets = DEFAULT_BENCH_STATIONS
            .iter()
            .map(|s| TunerPreset {
                band: TunerBand::Fm,
                freq_khz: s.freq_khz,
                label: Some(s.ps_name.trim().to_string()),
            })
            .collect();
        Self::with_presets(presets)
    }

    /// Construct a tuner controller with an explicit preset table (pass `Vec::new()` for empty).
    pub fn with_presets(presets: Vec<TunerPreset>) -> Self {
        let (band, freq_khz, active_preset) = if let Some(first) = presets.first() {
            (first.band, clamp_band_freq_khz(first.band, first.freq_khz), Some(0))
        } else {
            (TunerBand::Fm, 89_900, None)
        };
        Self {
            band,
            freq_khz,
            stereo: false,
            signal_strength: 0,
            seeking: false,
            presets,
            active_preset,
            rds_parser: JciTdsParser::new(),
        }
    }

    pub fn band(&self) -> TunerBand {
        self.band
    }

    pub fn freq_khz(&self) -> u32 {
        self.freq_khz
    }

    pub fn is_stereo(&self) -> bool {
        self.stereo || self.rds_parser.metadata().stereo
    }

    pub fn signal_strength(&self) -> u8 {
        self.signal_strength
    }

    pub fn is_seeking(&self) -> bool {
        self.seeking
    }

    pub fn rds(&self) -> &RdsMetadata {
        self.rds_parser.metadata()
    }

    pub fn presets(&self) -> &[TunerPreset] {
        &self.presets
    }

    pub fn active_preset(&self) -> Option<usize> {
        self.active_preset
    }

    /// Tune to `band` + `freq_khz`, resetting stale RDS metadata and returning the VIP SPI frame.
    pub fn tune(&mut self, band: TunerBand, freq_khz: u32) -> (VipMessage, CarEvent) {
        let snapped = clamp_band_freq_khz(band, freq_khz);
        if self.band != band || self.freq_khz != snapped {
            self.rds_parser.reset_station();
            self.stereo = false;
        }
        self.band = band;
        self.freq_khz = snapped;
        self.seeking = false;
        self.sync_active_preset();
        (encode_tune_cmd(band, snapped), self.tuned_event())
    }

    /// Step frequency up or down by one channel grid increment (`200 kHz` FM / `10 kHz` AM).
    pub fn step(&mut self, delta_steps: i32) -> (VipMessage, CarEvent) {
        let step_khz = match self.band {
            TunerBand::Fm => FM_STEP_KHZ as i64,
            TunerBand::Am => AM_STEP_KHZ as i64,
        };
        let (min_khz, max_khz) = match self.band {
            TunerBand::Fm => (FM_MIN_KHZ as i64, FM_MAX_KHZ as i64),
            TunerBand::Am => (AM_MIN_KHZ as i64, AM_MAX_KHZ as i64),
        };
        let span = (max_khz - min_khz) / step_khz + 1;
        let cur_idx = (self.freq_khz as i64 - min_khz) / step_khz;
        let next_idx = (cur_idx + delta_steps as i64).rem_euclid(span);
        let next_khz = (min_khz + next_idx * step_khz) as u32;
        self.tune(self.band, next_khz)
    }

    /// Initiate a hardware TAU auto-seek via VIP SPI (`MSG_RADIO_SEEK = 0x0102`).
    pub fn seek(&mut self, up: bool) -> VipMessage {
        self.seeking = true;
        self.rds_parser.reset_station();
        encode_seek_cmd(self.band, up)
    }

    /// Store or overwrite a preset slot.
    pub fn save_preset(&mut self, slot: usize, preset: TunerPreset) {
        if slot < self.presets.len() {
            self.presets[slot] = preset;
        } else {
            self.presets.push(preset);
        }
        self.sync_active_preset();
    }

    /// Recall preset at `slot`, returning the VIP SPI tune frame + `CarEvent::Tuner`.
    pub fn select_preset(&mut self, slot: usize) -> Option<(VipMessage, CarEvent)> {
        let preset = self.presets.get(slot)?.clone();
        let res = self.tune(preset.band, preset.freq_khz);
        self.active_preset = Some(slot);
        Some(res)
    }

    /// Cycle to the next (`+1`) or previous (`-1`) preset slot.
    pub fn cycle_preset(&mut self, delta: i32) -> Option<(VipMessage, CarEvent)> {
        if self.presets.is_empty() {
            return None;
        }
        let len = self.presets.len() as i32;
        let cur = self.active_preset.unwrap_or(0) as i32;
        let next = (cur + delta).rem_euclid(len) as usize;
        self.select_preset(next)
    }

    /// Handle an Open Car HAL `TunerCommand`, returning outgoing VIP SPI message and optional event.
    pub fn handle_command(&mut self, cmd: TunerCommand) -> (VipMessage, Option<CarEvent>) {
        match cmd {
            TunerCommand::SetFrequency { band, freq_khz } => {
                let (vip, ev) = self.tune(band, freq_khz);
                (vip, Some(ev))
            }
            TunerCommand::Seek { up } => (self.seek(up), None),
        }
    }

    /// Ingest a VIP SPI `VBS_RADIO` status message (`0x0110` / `0x0111`).
    pub fn on_vip_status(&mut self, status: RadioVipStatus) -> CarEvent {
        if self.band != status.band || self.freq_khz != status.freq_khz {
            self.rds_parser.reset_station();
        }
        self.band = status.band;
        self.freq_khz = status.freq_khz;
        self.stereo = status.stereo;
        self.signal_strength = status.signal_strength;
        self.seeking = status.seeking && !status.seek_complete;
        self.sync_active_preset();
        self.tuned_event()
    }

    /// Ingest raw UART5 RS-485 `jciTds` bytes; emits updated `CarEvent::Tuner` when metadata changes.
    pub fn on_rs485_bytes(&mut self, bytes: &[u8]) -> Option<CarEvent> {
        if self.rds_parser.feed_bytes(bytes) {
            if self.rds_parser.metadata().stereo {
                self.stereo = true;
            }
            Some(self.tuned_event())
        } else {
            None
        }
    }

    pub fn tuned_event(&self) -> CarEvent {
        let station_name = self
            .rds_parser
            .metadata()
            .ps_name
            .clone()
            .or_else(|| {
                self.active_preset
                    .and_then(|idx| self.presets.get(idx))
                    .and_then(|p| p.label.clone())
            });
        CarEvent::Tuner(TunerEvent::Tuned {
            band: self.band,
            freq_khz: self.freq_khz,
            station_name,
            stereo: self.is_stereo(),
            signal_strength: self.signal_strength,
        })
    }

    fn sync_active_preset(&mut self) {
        self.active_preset = self
            .presets
            .iter()
            .position(|p| p.band == self.band && p.freq_khz == self.freq_khz);
    }
}

/// Linux UART5 (`/dev/ttymxc4`) RS-485 reader for live Mazda `jciTds` RDS/RBDS frames.
///
/// Hardware prerequisites (tracked in Issue #4):
/// - `&uart5` (`/dev/ttymxc4`) must be enabled in `board/mazda-gen1/imx6q-mazda-cmu.dts`.
/// - `DO_RS485_BUF_EN` direction-enable GPIO must be configured for receive mode before reads.
#[cfg(target_os = "linux")]
pub mod linux {
    use super::RS485_UART_DEV;
    use greenlight_hal::HalError;
    use std::fs::{File, OpenOptions};
    use std::io::{ErrorKind, Read};
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;

    pub struct Rs485TdsPort {
        file: File,
    }

    impl Rs485TdsPort {
        pub fn open_default() -> Result<Self, HalError> {
            Self::open(RS485_UART_DEV)
        }

        pub fn open(dev: &str) -> Result<Self, HalError> {
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
                .open(dev)
                .map_err(|e| HalError(format!("open RS-485 {dev}: {e}")))?;

            let mut tio: libc::termios = unsafe { std::mem::zeroed() };
            unsafe {
                if libc::tcgetattr(file.as_raw_fd(), &mut tio) == 0 {
                    libc::cfmakeraw(&mut tio);
                    libc::cfsetispeed(&mut tio, libc::B38400);
                    libc::cfsetospeed(&mut tio, libc::B38400);
                    tio.c_cflag |= libc::CS8 | libc::CLOCAL | libc::CREAD;
                    tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CRTSCTS);
                    tio.c_cc[libc::VMIN] = 0;
                    tio.c_cc[libc::VTIME] = 0;
                    let _ = libc::tcsetattr(file.as_raw_fd(), libc::TCSANOW, &tio);
                    let _ = libc::tcflush(file.as_raw_fd(), libc::TCIFLUSH);
                }
            }
            Ok(Self { file })
        }

        /// Non-blocking read of pending RS-485 bytes into `dst`.
        /// Returns `Ok(0)` on `WouldBlock`; surfaces real I/O errors (`EBADF`, `EIO`, etc.).
        pub fn read_available(&mut self, dst: &mut [u8]) -> Result<usize, HalError> {
            match self.file.read(dst) {
                Ok(n) => Ok(n),
                Err(e) if e.kind() == ErrorKind::WouldBlock => Ok(0),
                Err(e) => Err(HalError(format!("RS-485 read error: {e}"))),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vip::{decode_rx, RxFrame};

    #[test]
    fn vip_radio_encode_decode_roundtrip_over_20_byte_wire() {
        let tune = encode_tune_cmd(TunerBand::Fm, 89_900);
        assert_eq!(tune.msg_id, MSG_RADIO_TUNE_FREQ);
        let wire = tune.encode();
        assert!(matches!(decode_rx(&wire), RxFrame::Data(ref m) if m == &tune));

        let status = RadioVipStatus {
            band: TunerBand::Fm,
            freq_khz: 101_500,
            stereo: true,
            rds_locked: true,
            seeking: false,
            seek_complete: true,
            signal_strength: 95,
        };
        let status_wire = status.to_vip_message().encode();
        let RxFrame::Data(msg) = decode_rx(&status_wire) else {
            panic!("expected valid VIP data frame");
        };
        let decoded = decode_vip_radio_msg(&msg).expect("decoded radio status");
        assert_eq!(decoded, status);
    }

    #[test]
    fn jcitds_binary_rds_reassembles_ps_and_rt_across_noise() {
        let sim = BenchRdsSimulator::new();
        let mut parser = JciTdsParser::new();

        // Inject leading RS-485 line noise before real binary frames
        let mut stream = vec![0x00, 0xff, 0xA5, 0x11, 0x42];
        stream.extend_from_slice(&sim.generate_jcitds_bytes(89_900, 0));

        assert!(parser.feed_bytes(&stream));
        assert_eq!(parser.metadata().ps_name.as_deref(), Some("WORT"));
        assert_eq!(
            parser.metadata().radio_text.as_deref(),
            Some("Miles Davis - So What")
        );
        assert_eq!(parser.metadata().pty_code, 14);
        assert_eq!(parser.metadata().pty_label.as_deref(), Some("Jazz"));
        assert_eq!(parser.metadata().pi_code, Some(0x8A12));
        assert!(parser.metadata().stereo);

        // Advance 30s -> track rotates and A/B flag toggles, cleanly replacing RadioText!
        let next_bytes = sim.generate_jcitds_bytes(89_900, 30_000);
        assert!(parser.feed_bytes(&next_bytes));
        assert_eq!(
            parser.metadata().radio_text.as_deref(),
            Some("Bill Evans - Waltz for Debby")
        );
    }

    #[test]
    fn jcitds_ascii_diagnostic_line_parses_and_rejects_bad_checksum() {
        let mut parser = JciTdsParser::new();
        let line = encode_tds_ascii_line(&RdsMetadata {
            pi_code: Some(0x6F04),
            ps_name: Some("WERN".into()),
            radio_text: Some("All Things Considered".into()),
            pty_code: 22,
            pty_label: Some("Public".into()),
            stereo: true,
            tp: false,
            ta: false,
            hd_subchannel: Some(2),
        });
        assert!(parser.feed_bytes(line.as_bytes()));
        assert_eq!(parser.metadata().ps_name.as_deref(), Some("WERN"));
        assert_eq!(
            parser.metadata().radio_text.as_deref(),
            Some("All Things Considered")
        );
        assert_eq!(parser.metadata().hd_subchannel, Some(2));

        // Corrupt checksum must be rejected
        assert!(!parser.feed_bytes(b"$TDS,PS=BAD,ST=0*00\n"));
        assert_eq!(parser.metadata().ps_name.as_deref(), Some("WERN"));
        assert!(parser.bad_frames >= 1);
    }

    #[test]
    fn tuner_controller_presets_step_seek_and_rds_reset_on_retune() {
        let sim = BenchRdsSimulator::new();
        let mut ctrl = FmTunerController::new();
        assert_eq!(ctrl.freq_khz(), 89_900);
        assert_eq!(ctrl.active_preset(), Some(0));

        // Feed RDS for 89.9 WORT
        let ev = ctrl.on_rs485_bytes(&sim.generate_jcitds_bytes(89_900, 0));
        assert!(ev.is_some());
        assert_eq!(ctrl.rds().ps_name.as_deref(), Some("WORT"));

        // Cycle preset -> 91.5 WERN; stale RDS clears cleanly!
        let (vip_cmd, tuned_ev) = ctrl.cycle_preset(1).unwrap();
        assert_eq!(vip_cmd.msg_id, MSG_RADIO_TUNE_FREQ);
        assert_eq!(ctrl.freq_khz(), 91_500);
        assert_eq!(ctrl.rds().radio_text, None);
        assert!(matches!(
            tuned_ev,
            CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 91_500,
                ..
            })
        ));

        // Seek next simulated station up from 91.5 -> 94.1 WJJO
        let next_sim = sim.seek_next(ctrl.freq_khz(), true);
        assert_eq!(next_sim, 94_100);
        let status = sim.simulate_vip_status(TunerBand::Fm, next_sim);
        let ev2 = ctrl.on_vip_status(status);
        assert!(matches!(
            ev2,
            CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 94_100,
                stereo: true,
                signal_strength: 84,
                ..
            })
        ));
    }

    #[test]
    fn p0_4_vip_radio_bounds_and_default_rx_gate() {
        // Out-of-range frequencies (0 kHz, 4 GHz) must be rejected by decode_vip_radio_msg!
        let bad_fm_zero = VipMessage {
            msg_id: MSG_RADIO_STATUS,
            payload: vec![0, 0, 0, 0, 0, RADIO_FLAG_STEREO, 80],
        };
        assert!(decode_vip_radio_msg(&bad_fm_zero).is_none());

        let bad_fm_huge = VipMessage {
            msg_id: MSG_RADIO_STATUS,
            payload: vec![0, 0x00, 0x08, 0xAF, 0x2F, RADIO_FLAG_STEREO, 80],
        };
        assert!(decode_vip_radio_msg(&bad_fm_huge).is_none());

        let bad_am = VipMessage {
            msg_id: MSG_RADIO_STATUS,
            payload: vec![1, 0x00, 0x00, 0x01, 0x00, 0, 50], // 65536 kHz out of AM range
        };
        assert!(decode_vip_radio_msg(&bad_am).is_none());

        // VipLinkState ignores provisional 0x0110/0x0111 by default, and decodes only on opt-in!
        let valid_status = RadioVipStatus {
            band: TunerBand::Fm,
            freq_khz: 91_500,
            stereo: true,
            rds_locked: true,
            seeking: false,
            seek_complete: false,
            signal_strength: 90,
        };
        let wire = valid_status.to_vip_message().encode();
        let mut link = crate::vip::VipLinkState::new();
        assert!(!link.is_vip_radio_rx_enabled());
        let (_, evs_gated) = link.on_rx_frame(&wire, false);
        assert!(evs_gated.is_empty());

        link.set_vip_radio_rx_enabled(true);
        let (_, evs_opt_in) = link.on_rx_frame(&wire, false);
        assert!(matches!(
            evs_opt_in.as_slice(),
            [CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 91_500,
                ..
            })]
        ));
    }

    #[test]
    fn p0_5_jcitds_false_sync_stray_dollar_and_huge_fuzz_never_drop_valid_frames() {
        let sim = BenchRdsSimulator::new();
        let mut parser = JciTdsParser::new();

        // 1. False binary sync with plen=255 + false binary sync with bad checksum (plen=40)
        //    + stray '$' byte IMMEDIATELY followed by legitimate WORT frames!
        let mut stream = Vec::new();
        stream.extend_from_slice(&[TDS_SYNC_0, TDS_SYNC_1, 255, 0x01, 0x99]);
        stream.extend_from_slice(&[TDS_SYNC_0, TDS_SYNC_1, 40, 0x01, 0x11, 0x22]);
        stream.push(b'$');
        stream.extend_from_slice(&sim.generate_jcitds_bytes(89_900, 0));

        assert!(parser.feed_bytes(&stream));
        assert_eq!(parser.metadata().ps_name.as_deref(), Some("WORT"));
        assert_eq!(
            parser.metadata().radio_text.as_deref(),
            Some("Miles Davis - So What")
        );

        // 2. Hostile 4 KiB noise chunk followed by valid frame stays strictly bounded <= TDS_MAX_BUF!
        let mut fuzz = vec![0x55u8; 4096];
        fuzz.extend_from_slice(&sim.generate_jcitds_bytes(91_500, 0));
        parser.reset_station();
        assert!(parser.feed_bytes(&fuzz));
        assert!(parser.buf.len() <= TDS_MAX_BUF);
        assert_eq!(parser.metadata().ps_name.as_deref(), Some("WERN-FM"));
    }

    #[test]
    fn p1_7_valid_frame_accounting_cr_terminator_and_empty_ascii_sanitization() {
        let mut parser = JciTdsParser::new();

        // 1. Checksummed binary frame with truncated payload increments bad_frames ONLY (never valid_frames).
        let truncated = encode_tds_binary(TDS_FRAME_RDS_GROUP_0A, &[0x01, 0x02]);
        assert!(!parser.feed_bytes(&truncated));
        assert_eq!(parser.valid_frames, 0);
        assert_eq!(parser.bad_frames, 1);

        // 2. Group 2A CR terminator at segment 2 must NOT be clobbered by out-of-order segment 4!
        let mut g2 = Vec::new();
        g2.extend_from_slice(&encode_tds_group_2a(false, 0, *b"Hell"));
        g2.extend_from_slice(&encode_tds_group_2a(false, 1, *b"o Wo"));
        g2.extend_from_slice(&encode_tds_group_2a(false, 2, [b'r', b'l', 0x0d, b'X']));
        g2.extend_from_slice(&encode_tds_group_2a(false, 4, *b"JUNK"));
        assert!(parser.feed_bytes(&g2));
        assert_eq!(parser.metadata().radio_text.as_deref(), Some("Hello Worl"));

        // 3. Empty ASCII PS= and RT= normalize to None (never Some("")), and control chars are sanitized.
        let body = "TDS,PS=,RT=   ,PTY=0,ST=0";
        let xor = body.bytes().fold(0u8, |a, b| a ^ b);
        let empty_line = format!("${body}*{xor:02X}\n");
        let _ = parser.feed_bytes(empty_line.as_bytes());
        assert_eq!(parser.metadata().ps_name, None);
        assert_eq!(parser.metadata().radio_text, None);
    }
}
