//! Mazda Gen-1 Dual-Bus FM/AM Tuner (TAU) & Live RDS/RBDS HAL
//!
//! Coordinates with GitHub Issues #4 & #9:
//! - **Bus 1 (Control / Tuning / Audio Route / RDS Status):** Vehicle Private CAN ↔ Renesas VIP SPI
//!   (`vim_app::iuc_Rx_Process_Request @ 0xdc2c..0xdd64` ↔ `libjcimod_can.so` ↔
//!   `libjcimod_radio.so` / `libjcimod_am.so`).
//!   All `VBS_RADIO` / `VBS_AM` TX & RX MsgIDs, payload layouts, PID-bitmask packing, audio source
//!   indices, and North America (`region == 2`) FM/AM frequency-step formulas in this module are
//!   extracted verbatim from stock Mazda Connect Gen-1 `74.00.324A NA` unstripped binaries:
//!   - `/jci/vbs/modules/libjcimod_radio.so`
//!   - `/jci/vbs/modules/libjcimod_am.so`
//!   - `/jci/vbs/modules/libjcimod_can.so`
//!   - `/jci/vim/vim_app`
//! - **Bus 2 (Live RDS/RBDS & HD Radio PAD):** Dedicated receive-only RS-485 serial link on
//!   i.MX6 `UART5` (`/dev/ttymxc4` @ `0x021f4000`, GIC IRQ 62, `500_000` bps `B500000` 8N1,
//!   `O_RDONLY`, `16 KiB` RX buffer) + `DO_RS485_BUF_EN` (`GPIO4_IO06` / `gpio-102`, `out lo`),
//!   verified from stock Mazda v74 `jciTds` / `SDLP` (`sdlp_serial_if.c:276,310,369`),
//!   `/tmp/dbg/gpio`, and `sm.conf:514-515`. (Exact binary `SDLP` framing resides in
//!   `/jci/tds/svcjcitds.so`, not yet pulled from stock NAND, so `JciTdsParser` framing remains
//!   provisional bench/simulator framing.)
//! - **Preset Table & Bench RDS Simulator:** Deterministic North American FM/AM
//!   preset state and reproducible `VBS_RADIO` + provisional RS-485 generators for bench & CI.

use crate::vip::VipMessage;
use greenlight_hal::{
    rbds_pty_name, CarEvent, RdsMetadata, TunerBand, TunerCommand, TunerEvent, TunerPreset,
};

// ── Bus 1: Verified Stock Mazda v74 VBS_RADIO & VBS_AM VIP SPI Protocol ──────
//
// 1:1 MsgID pass-through verified across `libjcimod_can.so::VBS_BUS_CAN_SendHandler @ 0x89d8`
// (`VIMC_SendMessage` -> `vim_app` -> 20-byte VIP SPI frame) and
// `vim_app::iuc_Rx_Process_Request @ 0xdc2c..0xdd64` -> `libjcimod_can.so::MODCAN_DataReadyToParse_Private @ 0x19018`.
//
// Live TX/RX on real hardware stays explicitly opt-in (`MazdaGen1Hal::set_vip_radio_tx_enabled`,
// `VipLinkState::set_vip_radio_rx_enabled`, both defaulting to `false`) until tested on a vehicle
// or donor TAU (the standalone bench CMU has no physical TAU attached).

/// Common command prefix byte (`data[0]`) for stock `VBS_RADIO` / `VBS_AM` Private CAN TX frames.
pub const VBS_CMD_PREFIX: u8 = 0xA0;

// Verified TX MsgIDs (CMU -> VIP SPI -> Private CAN -> TAU/AMP)

/// Verified TX (`libjcimod_radio.so`): Radio test / field strength (`0x0D` ElectricField, `0x0E` TestMode, `0x11` AutoStore, `0x12` Control1).
pub const MSG_RADIO_TEST_CTRL: u16 = 0x0182;
/// Verified TX (`libjcimod_radio.so`): RDS / HD toggles (`0x13` PTY, `0x14` AF, `0x15` REG, `0x16` HD On/Off, `0x17` TA).
pub const MSG_RADIO_RDS_CTRL: u16 = 0x0183;
/// Verified TX (`libjcimod_am.so` & `libjcimod_radio.so`): AMP/TAU Mute (`[0xA0, 0x24, 0x01|0x02, type]`) & Volume (`[0xA0, 0x25, 0..=64]`).
pub const MSG_AM_VOLUME_MUTE: u16 = 0x0187;
/// Verified TX (`libjcimod_am.so @ 0x4644`): AMP EQ/DSP (`[0xA0, param, val]`: `0x2C` Bass, `0x2E` Treble, `0x30` Fader, `0x32` Balance, `0x34` ASL, `0x83` Centerpoint, `0x84` AudioPilot).
pub const MSG_AM_AUDIO_SETTINGS: u16 = 0x0189;
/// Verified TX (`libjcimod_radio.so @ 0x163c8, 0x165d0, 0x166e8, 0x16808`): Manual tune, Seek, QuickSeek, Scan (len 3: `[0xA0, sub_cmd, arg]`).
pub const MSG_RADIO_TUNE_SEEK: u16 = 0x0192;
/// Verified TX (`libjcimod_radio.so`): HD Radio PSD request (`[0xA0, 0x53, arg]`).
pub const MSG_RADIO_HD_PSD_REQ: u16 = 0x019f;
/// Verified TX (`libjcimod_radio.so::VBS_RADIO_DirectControl_svc @ 0x1692c, 0x17de0`): Direct tune (len 8: `[0xA0, 0x09, step_lo, step_hi, pi_lo, pi_hi, sps_no, sub_band]`).
pub const MSG_RADIO_DIRECT_CONTROL: u16 = 0x01a1;
/// Verified TX (`libjcimod_am.so::VBS_AM_SourceSelect_svc @ 0x5d6c, 0x5f2c`): Audio source / band switch (len 4: `[0xA0, 0x68, new_src, old_src]`).
pub const MSG_AM_SOURCE_SELECT: u16 = 0x01b4;
/// Verified TX (`libjcimod_radio.so`): RDS RadioText request (`[0xA0, 0x45, arg]`).
pub const MSG_RADIO_TEXT_REQ: u16 = 0x01bb;
/// Verified TX (`libjcimod_radio.so`): HD Radio SIS request (`[0xA0, 0x4B, arg]`).
pub const MSG_RADIO_HD_SIS_REQ: u16 = 0x01bd;
/// Verified TX (`libjcimod_radio.so::vbs_radio_getTauStatus @ 0x14b18`): Poll TAU connection status (len 2: `[0x95, 0x01]` -> triggers `0x0195`).
pub const MSG_RADIO_TAU_STATUS_POLL: u16 = 0x01d5;

// Verified TX subcommand bytes (`data[1]`)
pub const SUBCMD_TUNE_UP: u8 = 0x01;
pub const SUBCMD_TUNE_DOWN: u8 = 0x02;
pub const SUBCMD_SEEK: u8 = 0x03;
pub const SUBCMD_QUICK_SEEK: u8 = 0x05;
pub const SUBCMD_SCAN: u8 = 0x06;
pub const SUBCMD_DIRECT_CONTROL: u8 = 0x09;
pub const SUBCMD_MUTE: u8 = 0x24;
pub const SUBCMD_VOLUME: u8 = 0x25;
pub const SUBCMD_SOURCE_SELECT: u8 = 0x68;

/// Verified `0x0187` mute action bytes (`libjcimod_am.so @ 0x4f68, 0x5368`, `libjcimod_radio.so @ 0x19264`).
pub const MUTE_ACTION_UNMUTE: u8 = 0x01;
pub const MUTE_ACTION_MUTE: u8 = 0x02;

/// `0x0192` (`SUBCMD_SEEK = 0x03`) direction argument convention (`1 = Up`, `2 = Down`,
/// matching `VBS_RADIO_Tune_Request_svc @ 0x1645c`; confirm against live TAU since the UI D-Bus caller is not on disk).
pub const SEEK_DIR_UP: u8 = 0x01;
pub const SEEK_DIR_DOWN: u8 = 0x02;

// Verified `VBS_AM` audio source indices (`libjcimod_am.so::VBS_AM_GetSourceString @ 0x8eb4..0x9060`)
pub const AUDIO_SRC_NONE: u8 = 0x00;
pub const AUDIO_SRC_AM: u8 = 0x02;
pub const AUDIO_SRC_FM: u8 = 0x03;
pub const AUDIO_SRC_DAB: u8 = 0x09;
pub const AUDIO_SRC_CD: u8 = 0x0E;
pub const AUDIO_SRC_AUX: u8 = 0x0F;
/// CMU I2S/PCM audio routed through TAU/AMP (CarPlay, Nav, Bluetooth A2DP, USB media).
pub const AUDIO_SRC_CMUMEDIA: u8 = 0x10;
pub const AUDIO_SRC_BTHF: u8 = 0x13;
pub const AUDIO_SRC_NAVI: u8 = 0x14;
pub const AUDIO_SRC_XM: u8 = 0x17;

// Verified RX MsgIDs (TAU/AMP -> Private CAN -> VIP SPI -> CMU)
// All use packed LSB-first PID bitmasks (`libjcimod_can.so::MODCAN_GetDataOnePIDMask @ 0x9c88`,
// `MODCAN_GetDataTwoPIDMask @ 0x9550`), with 16-bit fields encoded little-endian (`0x9310..0x9344`).

/// Verified RX (`libjcimod_can.so @ 0x19e44 -> VBS_BUS_CAN_TAU_Status @ 0x147e0`): 1B PID mask, bits 0..=6 (1B each; bit 3 = ConnectStandby).
pub const MSG_TAU_STATUS: u16 = 0x0195;
/// Verified RX (`libjcimod_can.so @ 0x19c2c -> VBS_BUS_CAN_Radio_Status @ 0x144d0`): 1B PID mask (bit0 AntB 1B, bit1 Stereo 1B, bit2 PresetCh 1B).
pub const MSG_RADIO_STATUS: u16 = 0x0196;
/// Verified RX (`libjcimod_can.so @ 0x19b20 -> VBS_BUS_CAN_RDS_Status @ 0x13754`): 1B/2B PID mask (bit0 PTY 2B, bits 1..=10 1B each, bit11 PI u16_le).
pub const MSG_RDS_STATUS: u16 = 0x0197;
/// Verified RX (`libjcimod_can.so @ 0x198f8 -> VBS_BUS_CAN_PSN_Status @ 0x188b8`): 1B PID mask (bit0 `[mode, band]` 2B, bit1 `step` u16_le, bit2 `ps[8]` 8B).
pub const MSG_PSN_STATUS: u16 = 0x0198;
/// Verified RX (`libjcimod_can.so @ 0x19c84`): HD Radio status.
pub const MSG_HD_RADIO_STATUS: u16 = 0x0199;
/// Verified RX (`libjcimod_can.so @ 0x1a6f0`): AMP SoundSelect status (`sourceIndex`, `interruptIndex`, `duckingState`).
pub const MSG_AM_SOUND_SELECT: u16 = 0x019d;
/// Verified RX (`libjcimod_can.so @ 0x198c0`): TAU source change (`[source_on, source_off]`).
pub const MSG_TAU_SOURCE_CHANGE: u16 = 0x01b3;
/// Verified RX (`libjcimod_can.so @ 0x1a6b8 -> VBS_BUS_CAN_TAU_TestMode_Response`): 1B PID mask, bit0 = 7B RF metrics (`electric_strength` RSSI, offset, contiguity, multipath, quality, auto_gain, pilot).
pub const MSG_TAU_TEST_MODE_RESP: u16 = 0x01b5;
/// Verified RX (`libjcimod_can.so @ 0x1a680`): Multi-frame RDS RadioText response.
pub const MSG_RDS_TEXT_RESP: u16 = 0x01bc;

// Verified `0x0198` (`PID 0xa08e`) BandTypes & Mode constants (`libjcimod_radio.so @ 0x1a62c..0x1a7b0, 0x1ad34`)
pub const RADIO_BAND_FM: u8 = 0x00;
pub const RADIO_BAND_AM_MW: u8 = 0x10;
pub const RADIO_BAND_AM_LW: u8 = 0x11;
pub const RADIO_BAND_AM_ALT: u8 = 0x21;

pub const RADIO_MODE_NORMAL: u8 = 0x00;
/// Active scan/seek/autostore mode values recognized by `libjcimod_radio.so::VBS_RADIO_SendSignal_RadioControl @ 0x1a62c..0x1a648`.
pub const fn is_radio_mode_seeking_or_scanning(mode: u8) -> bool {
    matches!(mode, 0x06 | 0x07 | 0x08 | 0x0a)
}

/// Verified `0x0195` bit 3 (`ConnectStandby`) values.
pub const TAU_CONNECT_STANDBY: u8 = 0;
pub const TAU_CONNECT_CONNECTED: u8 = 1;
pub const TAU_CONNECT_DISCONNECTED: u8 = 2;

// ── Bus 2: Verified UART5 RS-485 (`jciTds` / `SDLP`) Hardware Constants ──────

/// Verified i.MX6Q `UART5` device (`serial4 = &uart5 @ 0x021f4000`, GIC IRQ 62, major 207 minor 20).
pub const RS485_UART_DEV: &str = "/dev/ttymxc4";
/// Verified stock Mazda v74 `jciTds` / `SDLP` RS-485 baud rate: **500,000 bps** (`libc::B500000`).
///
/// Proven from live stock boot logs (`uart-greenlight-hw10e.log:912`, `sdlp_serial_if.c:369`:
/// `"Success in setting baud rate as 4101 kbps"`, where `4101 == 0o10005 == libc::B500000`).
pub const RS485_BAUD: u32 = 500_000;
/// Verified `DO_RS485_BUF_EN` SoC GPIO (`GPIO4_IO06` = `gpio-102`, `out lo` = RS-485 RX enable).
///
/// Proven from live bench stock `/tmp/dbg/gpio` (`gpio-102 (DO_RS485_BUF_EN) out lo`),
/// `/sys/devices/virtual/gpio/DO_RS485_BUF_EN` (`dir=out, val=0`), and `devmem 0x020e01f8 = 0x15`
/// (`MX6QDL_PAD_KEY_COL0__GPIO4_IO06`).
pub const RS485_BUF_EN_GPIO: u32 = 102;
/// Verified stock `SDLP` serial RX channel buffer size (`sdlp_serial_if.c:276`: `16384 bytes`).
pub const RS485_RX_BUF_BYTES: usize = 16_384;

// Provisional bench/simulator framing (exact stock `SDLP` binary framing resides in
// `/jci/tds/svcjcitds.so`, not yet pulled from stock NAND; bench has no physical TAU).
/// Provisional binary `jciTds` bench-sim sync magic (`[0xA5, 0x5A, payload_len, frame_type, payload..., csum]`).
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

// ── Verified North America (`region == 2`) Band Limits & Step Conversion ─────
//
// Proven directly from `libjcimod_radio.so`:
// - TX FM NA (`0x16a24..0x16a74`, doubles at `0x16d98 = 87.7`, `0x16da0 = 0.2`):
//   `step = ((freq_mhz - 87.7) / 0.2) + 1` -> step `1` = 87.7 MHz, step `102` = 107.9 MHz!
// - RX FM NA (`0x1a7e0..0x1a840`, doubles at `0x1abd8 = 87.7`, `0x1abe0 = 0.2`, `0x1abe8 = 107.9`):
//   `freq_mhz = 87.7 + (step - 1) * 0.2` (clamped <= 107.9 MHz).
// - TX AM NA (`0x16f94..0x16fd8`, `0x17258 = 530`, `mov r3, #10`, `sub_band = 0`):
//   `step = ((freq_khz - 530) / 10) + 1` -> step `1` = 530 kHz, step `119` = 1710 kHz.
// - RX AM NA (`0x1ad7c..0x1addc`, doubles at `0x1b104 = 530.0`, `0x1b108 = 10.0`, `0x1b10c = 1710.0`):
//   `freq_khz = 530 + (step - 1) * 10` (clamped <= 1710 kHz).

pub const FM_MIN_KHZ: u32 = 87_700;
pub const FM_MAX_KHZ: u32 = 107_900;
pub const FM_STEP_KHZ: u32 = 200;
pub const FM_NA_MAX_STEP: u16 = 102;
pub const AM_MIN_KHZ: u32 = 530;
pub const AM_MAX_KHZ: u32 = 1_710;
pub const AM_STEP_KHZ: u32 = 10;
pub const AM_NA_MAX_STEP: u16 = 119;

/// Map `TunerBand` to verified `VBS_AM` source index (`0x01b4` `SourceSelect`).
pub const fn band_to_audio_source(band: TunerBand) -> u8 {
    match band {
        TunerBand::Fm => AUDIO_SRC_FM,
        TunerBand::Am => AUDIO_SRC_AM,
    }
}

/// Map `TunerBand` to verified `0x0198` (`PID 0xa08e`) `BandTypes` wire byte.
pub const fn band_to_vbs_wire(band: TunerBand) -> u8 {
    match band {
        TunerBand::Fm => RADIO_BAND_FM,
        TunerBand::Am => RADIO_BAND_AM_MW,
    }
}

/// Decode a verified `0x0198` (`PID 0xa08e`) `BandTypes` wire byte (`libjcimod_radio.so @ 0x1a7ac, 0x1ad34`).
pub const fn band_from_vbs_wire(code: u8) -> Option<TunerBand> {
    match code {
        RADIO_BAND_FM => Some(TunerBand::Fm),
        RADIO_BAND_AM_MW | RADIO_BAND_AM_LW | RADIO_BAND_AM_ALT => Some(TunerBand::Am),
        _ => None,
    }
}

/// Clamp and snap a frequency to the verified North American channel grid for `band`.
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
            // Snap onto verified NA 200 kHz odd-100 kHz grid (87.7, 87.9, ..., 107.9 MHz)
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

/// Convert a North American frequency (kHz) into the 1-based Mazda TAU frequency step (`u16`),
/// matching `libjcimod_radio.so::VBS_RADIO_{FM,AM}freqStepConversion @ 0x1597c, 0x15a50`.
pub const fn freq_khz_to_na_step(band: TunerBand, freq_khz: u32) -> u16 {
    let snapped = clamp_band_freq_khz(band, freq_khz);
    match band {
        TunerBand::Fm => ((snapped - FM_MIN_KHZ) / FM_STEP_KHZ + 1) as u16,
        TunerBand::Am => ((snapped - AM_MIN_KHZ) / AM_STEP_KHZ + 1) as u16,
    }
}

/// Convert a 1-based Mazda TAU North American frequency step (`u16`) back into kHz,
/// matching `libjcimod_radio.so::VBS_RADIO_FreqConversion @ 0x12e00` (`0x1a7e0`, `0x1ad7c`).
/// Fail-closed: returns `None` for step `0` or out-of-range steps (`> 102` FM / `> 119` AM).
pub const fn na_step_to_freq_khz(band: TunerBand, step: u16) -> Option<u32> {
    if step == 0 {
        return None;
    }
    match band {
        TunerBand::Fm => {
            if step > FM_NA_MAX_STEP {
                return None;
            }
            Some(FM_MIN_KHZ + (step as u32 - 1) * FM_STEP_KHZ)
        }
        TunerBand::Am => {
            if step > AM_NA_MAX_STEP {
                return None;
            }
            Some(AM_MIN_KHZ + (step as u32 - 1) * AM_STEP_KHZ)
        }
    }
}

// ── Verified TX Encoders (CMU -> VIP SPI -> Private CAN -> TAU/AMP) ──────────

/// Encode a verified Mazda v74 `VBS_RADIO` Direct Tune frame (`MSG_RADIO_DIRECT_CONTROL = 0x01a1`, len 8):
/// `[0xA0, 0x09, step_lo, step_hi, pi_lo, pi_hi, sps_no, sub_band]` (`libjcimod_radio.so @ 0x17de0`).
pub fn encode_direct_control_cmd(
    band: TunerBand,
    freq_khz: u32,
    pi_code: u16,
    sps_no: u8,
) -> VipMessage {
    let step = freq_khz_to_na_step(band, freq_khz).to_le_bytes();
    let pi = pi_code.to_le_bytes();
    let sub_band = 0u8; // Verified `mov r4, #0` for NA FM (0x16a84) and NA AM (0x16fe8)
    VipMessage {
        msg_id: MSG_RADIO_DIRECT_CONTROL,
        payload: vec![
            VBS_CMD_PREFIX,
            SUBCMD_DIRECT_CONTROL,
            step[0],
            step[1],
            pi[0],
            pi[1],
            sps_no,
            sub_band,
        ],
    }
}

/// Encode a verified Mazda v74 direct frequency tune (`0x01a1`, PI=0, HD SPS=0, NA `sub_band=0`).
pub fn encode_tune_cmd(band: TunerBand, freq_khz: u32) -> VipMessage {
    encode_direct_control_cmd(band, freq_khz, 0, 0)
}

/// Encode a verified Mazda v74 relative manual step tune (`MSG_RADIO_TUNE_SEEK = 0x0192`, len 3):
/// `[0xA0, 0x01, steps]` (Up) or `[0xA0, 0x02, steps.wrapping_neg()]` (Down) (`libjcimod_radio.so @ 0x163c8`).
///
/// `steps` is clamped to `1..=127` so signed two's-complement negation never wraps into the opposite
/// direction or encodes a zero-step no-op (P2-2).
pub fn encode_step_tune_cmd(up: bool, steps: u8) -> VipMessage {
    let clamped = steps.clamp(1, 127);
    let (sub_cmd, encoded_steps) = if up {
        (SUBCMD_TUNE_UP, clamped)
    } else {
        (SUBCMD_TUNE_DOWN, clamped.wrapping_neg())
    };
    VipMessage {
        msg_id: MSG_RADIO_TUNE_SEEK,
        payload: vec![VBS_CMD_PREFIX, sub_cmd, encoded_steps],
    }
}

/// Encode a verified Mazda v74 TAU seek frame (`MSG_RADIO_TUNE_SEEK = 0x0192`, len 3):
/// `[0xA0, 0x03, dir]` (`libjcimod_radio.so::VBS_RADIO_Seek_Request_svc @ 0x165d0`).
pub fn encode_seek_cmd(up: bool) -> VipMessage {
    VipMessage {
        msg_id: MSG_RADIO_TUNE_SEEK,
        payload: vec![
            VBS_CMD_PREFIX,
            SUBCMD_SEEK,
            if up { SEEK_DIR_UP } else { SEEK_DIR_DOWN },
        ],
    }
}

/// Encode a verified Mazda v74 `VBS_AM` source select frame (`MSG_AM_SOURCE_SELECT = 0x01b4`, len 4):
/// `[0xA0, 0x68, new_src, old_src]` (`libjcimod_am.so::VBS_AM_SourceSelect_svc @ 0x5f2c`).
pub fn encode_source_select_cmd(new_src: u8, old_src: u8) -> VipMessage {
    VipMessage {
        msg_id: MSG_AM_SOURCE_SELECT,
        payload: vec![VBS_CMD_PREFIX, SUBCMD_SOURCE_SELECT, new_src, old_src],
    }
}

/// Switch TAU radio band (`FM` ↔ `AM`) via verified `0x01b4` `SourceSelect`.
pub fn encode_band_cmd(new_band: TunerBand, prev_source: u8) -> VipMessage {
    encode_source_select_cmd(band_to_audio_source(new_band), prev_source)
}

/// Route TAU analog audio between FM/AM tuner (`enable=true`) and `CMUMEDIA` (`0x10`, `enable=false`) via `0x01b4`.
pub fn encode_audio_route_cmd(enable_tuner: bool, band: TunerBand) -> VipMessage {
    let tuner_src = band_to_audio_source(band);
    if enable_tuner {
        encode_source_select_cmd(tuner_src, AUDIO_SRC_CMUMEDIA)
    } else {
        encode_source_select_cmd(AUDIO_SRC_CMUMEDIA, tuner_src)
    }
}

/// Encode a verified Mazda v74 TAU/AMP master volume command (`MSG_AM_VOLUME_MUTE = 0x0187`, len 3):
/// `[0xA0, 0x25, volume]` (`0..=64`, `libjcimod_am.so @ 0x64bc`, `libjcimod_radio.so @ 0x19594`).
pub fn encode_tau_volume_cmd(volume: u8) -> VipMessage {
    VipMessage {
        msg_id: MSG_AM_VOLUME_MUTE,
        payload: vec![VBS_CMD_PREFIX, SUBCMD_VOLUME, volume.min(64)],
    }
}

/// Encode a verified Mazda v74 TAU/AMP mute/unmute command (`MSG_AM_VOLUME_MUTE = 0x0187`, len 4):
/// `[0xA0, 0x24, 0x02(mute)|0x01(unmute), mute_type]` (`libjcimod_am.so @ 0x4f68, 0x5368`).
pub fn encode_tau_mute_cmd(mute: bool, mute_type: u8) -> VipMessage {
    VipMessage {
        msg_id: MSG_AM_VOLUME_MUTE,
        payload: vec![
            VBS_CMD_PREFIX,
            SUBCMD_MUTE,
            if mute {
                MUTE_ACTION_MUTE
            } else {
                MUTE_ACTION_UNMUTE
            },
            mute_type,
        ],
    }
}

/// Encode a verified Mazda v74 TAU connection status poll (`MSG_RADIO_TAU_STATUS_POLL = 0x01d5`, len 2):
/// `[0x95, 0x01]` (`libjcimod_radio.so::vbs_radio_getTauStatus @ 0x14b18`).
pub fn encode_tau_status_poll_cmd() -> VipMessage {
    VipMessage {
        msg_id: MSG_RADIO_TAU_STATUS_POLL,
        payload: vec![0x95, 0x01],
    }
}

// ── Verified RX Decoders (PID-Bitmask Unpackers matching `libjcimod_can.so`) ─

/// Decoded `0x0195` (`VBS_BUS_CAN_TAU_Status @ 0x147e0`, 1-byte PID mask, bits 0..=6).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TauConnectionStatus {
    pub tau_type: Option<u8>,
    pub dest_code: Option<u8>,
    pub xm_config: Option<u8>,
    /// `0` = Standby, `1` = Connected, `2` = Disconnected.
    pub connect_standby: Option<u8>,
    pub rses: Option<u8>,
    pub aux: Option<u8>,
    pub dab: Option<u8>,
}

/// Decoded `0x0196` (`VBS_BUS_CAN_Radio_Status @ 0x144d0`, 1-byte PID mask, bits 0..=2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TauRadioStatus {
    pub ant_b_status: Option<u8>,
    pub stereo: Option<bool>,
    pub preset_channel: Option<u8>,
}

impl TauRadioStatus {
    /// Encode back into a verified `0x0196` PID-masked VIP SPI frame (for HIL simulation & tests).
    pub fn to_vip_message(self) -> VipMessage {
        let mut mask = 0u8;
        let mut payload = vec![0u8];
        if let Some(v) = self.ant_b_status {
            mask |= 1 << 0;
            payload.push(v);
        }
        if let Some(st) = self.stereo {
            mask |= 1 << 1;
            payload.push(u8::from(st));
        }
        if let Some(ch) = self.preset_channel {
            mask |= 1 << 2;
            payload.push(ch);
        }
        payload[0] = mask;
        VipMessage {
            msg_id: MSG_RADIO_STATUS,
            payload,
        }
    }
}

/// Decoded `0x0197` (`VBS_BUS_CAN_RDS_Status @ 0x13754`, 1-byte or 2-byte PID mask, bits 0..=11).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TauRdsStatus {
    pub received_pty: Option<u8>,
    pub selected_pty: Option<u8>,
    pub af: Option<u8>,
    pub tp: Option<bool>,
    pub reg: Option<u8>,
    pub tpta: Option<u8>,
    pub rcvd_psn: Option<u8>,
    pub new_data: Option<u8>,
    pub rds_msg: Option<u8>,
    pub alarm: Option<bool>,
    pub traffic_interrupt: Option<bool>,
    pub rds_rx_status: Option<u8>,
    pub pi_code: Option<u16>,
}

impl TauRdsStatus {
    /// Encode back into a verified `0x0197` 1B/2B PID-masked VIP SPI frame (for HIL simulation & tests).
    pub fn to_vip_message(self) -> VipMessage {
        let mut mask16 = 0u16;
        let mut fields = Vec::with_capacity(14);
        if self.received_pty.is_some() || self.selected_pty.is_some() {
            mask16 |= 1 << 0;
            fields.push(self.received_pty.unwrap_or(0));
            fields.push(self.selected_pty.unwrap_or(0));
        }
        if let Some(v) = self.af {
            mask16 |= 1 << 1;
            fields.push(v);
        }
        if let Some(v) = self.tp {
            mask16 |= 1 << 2;
            fields.push(u8::from(v));
        }
        if let Some(v) = self.reg {
            mask16 |= 1 << 3;
            fields.push(v);
        }
        if let Some(v) = self.tpta {
            mask16 |= 1 << 4;
            fields.push(v);
        }
        if let Some(v) = self.rcvd_psn {
            mask16 |= 1 << 5;
            fields.push(v);
        }
        if let Some(v) = self.new_data {
            mask16 |= 1 << 6;
            fields.push(v);
        }
        if let Some(v) = self.rds_msg {
            mask16 |= 1 << 7;
            fields.push(v);
        }
        if let Some(v) = self.alarm {
            mask16 |= 1 << 8;
            fields.push(u8::from(v));
        }
        if let Some(v) = self.traffic_interrupt {
            mask16 |= 1 << 9;
            fields.push(u8::from(v));
        }
        if let Some(v) = self.rds_rx_status {
            mask16 |= 1 << 10;
            fields.push(v);
        }
        if let Some(pi) = self.pi_code {
            mask16 |= 1 << 11;
            fields.extend_from_slice(&pi.to_le_bytes());
        }
        let mut payload = Vec::with_capacity(fields.len() + 2);
        if mask16 >= (1 << 7) {
            payload.push(((mask16 & 0x7f) as u8) | 0x80);
            payload.push(((mask16 >> 7) & 0x7f) as u8);
        } else {
            payload.push((mask16 & 0x7f) as u8);
        }
        payload.extend_from_slice(&fields);
        VipMessage {
            msg_id: MSG_RDS_STATUS,
            payload,
        }
    }
}

/// Decoded `0x0198` (`VBS_BUS_CAN_PSN_Status @ 0x188b8`, 1-byte PID mask, bits 0..=2).
///
/// Exact verified wire order (`libjcimod_can.so @ 0x198f8, 0x18914..0x18d98`):
/// - `data[0]` = PID bitmask (`bit0` = `0xa08e` `[mode, band_type]`, `bit1` = `0xa050` `step u16_le`,
///   `bit2` = `0xa0a3` 8-byte RDS PS station name).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct TauPsnStatus {
    pub mode: Option<u8>,
    pub raw_band: Option<u8>,
    pub band: Option<TunerBand>,
    pub freq_step: Option<u16>,
    /// Resolved North America frequency in kHz when both `band` and valid `freq_step` are present.
    pub freq_khz: Option<u32>,
    /// Sanitized 8-character RDS Program Service (PS) station name (if bit 2 was present).
    pub ps_name: Option<String>,
    /// True when bit 2 (`0xa0a3`) was present on the wire (distinguishes "PS cleared" vs "PS omitted").
    pub has_ps_field: bool,
}

impl TauPsnStatus {
    /// Construct a full North American `0x0198` PSN status snapshot (useful for HIL simulation & tests).
    pub fn from_na_tuned(
        band: TunerBand,
        freq_khz: u32,
        mode: u8,
        ps_name: Option<&str>,
    ) -> Self {
        let snapped = clamp_band_freq_khz(band, freq_khz);
        let step = freq_khz_to_na_step(band, snapped);
        Self {
            mode: Some(mode),
            raw_band: Some(band_to_vbs_wire(band)),
            band: Some(band),
            freq_step: Some(step),
            freq_khz: Some(snapped),
            ps_name: ps_name.and_then(|s| sanitize_rds_str(s.as_bytes())),
            has_ps_field: ps_name.is_some(),
        }
    }

    /// Encode into a verified `0x0198` PID-masked VIP SPI frame (`len <= 13`, fits in 16-byte VIP payload).
    pub fn to_vip_message(&self) -> VipMessage {
        let mut mask = 0u8;
        let mut payload = vec![0u8];
        if self.mode.is_some() || self.raw_band.is_some() || self.band.is_some() {
            mask |= 1 << 0;
            payload.push(self.mode.unwrap_or(RADIO_MODE_NORMAL));
            payload.push(
                self.raw_band
                    .or_else(|| self.band.map(band_to_vbs_wire))
                    .unwrap_or(RADIO_BAND_FM),
            );
        }
        if let Some(step) = self.freq_step {
            mask |= 1 << 1;
            payload.extend_from_slice(&step.to_le_bytes());
        }
        if self.has_ps_field || self.ps_name.is_some() {
            mask |= 1 << 2;
            let mut ps = [b' '; 8];
            if let Some(ref name) = self.ps_name {
                for (dst, &b) in ps.iter_mut().zip(name.as_bytes().iter()) {
                    *dst = sanitize_rds_char(b);
                }
            }
            payload.extend_from_slice(&ps);
        }
        payload[0] = mask;
        VipMessage {
            msg_id: MSG_PSN_STATUS,
            payload,
        }
    }
}

/// Decoded `0x01b5` (`VBS_BUS_CAN_TAU_TestMode_Response @ 0x1a6b8`, 1-byte PID mask bit 0, 7 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TauTestModeMetrics {
    pub electric_strength: u8,
    pub offset: u8,
    pub contiguity: u8,
    pub multipath: u8,
    pub quality: u8,
    pub auto_gain: u8,
    pub pilot: u8,
}

impl TauTestModeMetrics {
    pub fn to_vip_message(self) -> VipMessage {
        VipMessage {
            msg_id: MSG_TAU_TEST_MODE_RESP,
            payload: vec![
                0x01,
                self.electric_strength,
                self.offset,
                self.contiguity,
                self.multipath,
                self.quality,
                self.auto_gain,
                self.pilot,
            ],
        }
    }
}

/// Unified decoded RX message for verified stock Mazda v74 `VBS_RADIO` VIP SPI frames.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VbsRadioRxMessage {
    TauStatus(TauConnectionStatus),
    RadioStatus(TauRadioStatus),
    RdsStatus(TauRdsStatus),
    PsnStatus(TauPsnStatus),
    TestMode(TauTestModeMetrics),
}

fn take_u8(buf: &[u8], cursor: &mut usize) -> Option<u8> {
    let b = *buf.get(*cursor)?;
    *cursor += 1;
    Some(b)
}

fn take_u16_le(buf: &[u8], cursor: &mut usize) -> Option<u16> {
    let b0 = *buf.get(*cursor)?;
    let b1 = *buf.get(*cursor + 1)?;
    *cursor += 2;
    Some(u16::from_le_bytes([b0, b1]))
}

/// Decode a verified `0x0195` (`MSG_TAU_STATUS`) frame.
pub fn decode_tau_status(payload: &[u8]) -> Option<TauConnectionStatus> {
    let mask = *payload.first()?;
    if mask == 0 || (mask & 0x80) != 0 {
        return None;
    }
    let mut cursor = 1usize;
    let mut out = TauConnectionStatus::default();
    if (mask & (1 << 0)) != 0 {
        out.tau_type = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 1)) != 0 {
        out.dest_code = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 2)) != 0 {
        out.xm_config = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 3)) != 0 {
        out.connect_standby = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 4)) != 0 {
        out.rses = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 5)) != 0 {
        out.aux = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 6)) != 0 {
        out.dab = Some(take_u8(payload, &mut cursor)?);
    }
    Some(out)
}

/// Decode a verified `0x0196` (`MSG_RADIO_STATUS`) frame.
pub fn decode_radio_status(payload: &[u8]) -> Option<TauRadioStatus> {
    let mask = *payload.first()?;
    if mask == 0 || (mask & 0xf8) != 0 {
        return None;
    }
    let mut cursor = 1usize;
    let mut out = TauRadioStatus::default();
    if (mask & (1 << 0)) != 0 {
        out.ant_b_status = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask & (1 << 1)) != 0 {
        out.stereo = Some(take_u8(payload, &mut cursor)? != 0);
    }
    if (mask & (1 << 2)) != 0 {
        out.preset_channel = Some(take_u8(payload, &mut cursor)?);
    }
    Some(out)
}

/// Decode a verified `0x0197` (`MSG_RDS_STATUS`) 1-byte or 2-byte PID-masked frame.
pub fn decode_rds_status(payload: &[u8]) -> Option<TauRdsStatus> {
    let m0 = *payload.first()?;
    let (mask16, mut cursor) = if (m0 & 0x80) != 0 {
        let m1 = *payload.get(1)?;
        if (m1 & 0x80) != 0 {
            return None;
        }
        (u16::from(m0 & 0x7f) | (u16::from(m1 & 0x7f) << 7), 2usize)
    } else {
        (u16::from(m0 & 0x7f), 1usize)
    };
    if mask16 == 0 || (mask16 & !0x0fff) != 0 {
        return None;
    }
    let mut out = TauRdsStatus::default();
    if (mask16 & (1 << 0)) != 0 {
        out.received_pty = Some(take_u8(payload, &mut cursor)? & 0x1f);
        out.selected_pty = Some(take_u8(payload, &mut cursor)? & 0x1f);
    }
    if (mask16 & (1 << 1)) != 0 {
        out.af = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 2)) != 0 {
        out.tp = Some(take_u8(payload, &mut cursor)? != 0);
    }
    if (mask16 & (1 << 3)) != 0 {
        out.reg = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 4)) != 0 {
        out.tpta = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 5)) != 0 {
        out.rcvd_psn = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 6)) != 0 {
        out.new_data = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 7)) != 0 {
        out.rds_msg = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 8)) != 0 {
        out.alarm = Some(take_u8(payload, &mut cursor)? != 0);
    }
    if (mask16 & (1 << 9)) != 0 {
        out.traffic_interrupt = Some(take_u8(payload, &mut cursor)? != 0);
    }
    if (mask16 & (1 << 10)) != 0 {
        out.rds_rx_status = Some(take_u8(payload, &mut cursor)?);
    }
    if (mask16 & (1 << 11)) != 0 {
        out.pi_code = Some(take_u16_le(payload, &mut cursor)?);
    }
    Some(out)
}

/// Decode a verified `0x0198` (`MSG_PSN_STATUS`) 1-byte PID-masked frame.
pub fn decode_psn_status(payload: &[u8]) -> Option<TauPsnStatus> {
    let mask = *payload.first()?;
    if mask == 0 || (mask & 0xf8) != 0 {
        return None;
    }
    let mut cursor = 1usize;
    let mut out = TauPsnStatus::default();
    if (mask & (1 << 0)) != 0 {
        let mode = take_u8(payload, &mut cursor)?;
        let raw_band = take_u8(payload, &mut cursor)?;
        out.mode = Some(mode);
        out.raw_band = Some(raw_band);
        out.band = band_from_vbs_wire(raw_band);
    }
    if (mask & (1 << 1)) != 0 {
        let step = take_u16_le(payload, &mut cursor)?;
        out.freq_step = Some(step);
        if let Some(band) = out.band {
            out.freq_khz = na_step_to_freq_khz(band, step);
        }
    }
    if (mask & (1 << 2)) != 0 {
        let end = cursor.checked_add(8)?;
        let raw_ps = payload.get(cursor..end)?;
        cursor = end;
        out.has_ps_field = true;
        out.ps_name = sanitize_rds_str(raw_ps);
    }
    let _ = cursor;
    Some(out)
}

/// Decode a verified `0x01b5` (`MSG_TAU_TEST_MODE_RESP`) frame.
pub fn decode_tau_test_mode(payload: &[u8]) -> Option<TauTestModeMetrics> {
    let mask = *payload.first()?;
    if mask != 0x01 || payload.len() < 8 {
        return None;
    }
    Some(TauTestModeMetrics {
        electric_strength: payload[1],
        offset: payload[2],
        contiguity: payload[3],
        multipath: payload[4],
        quality: payload[5],
        auto_gain: payload[6],
        pilot: payload[7],
    })
}

/// Decode any verified stock Mazda v74 `VBS_RADIO` RX VIP SPI frame
/// (`0x0195`, `0x0196`, `0x0197`, `0x0198`, `0x01b5`).
pub fn decode_vbs_radio_rx(msg: &VipMessage) -> Option<VbsRadioRxMessage> {
    match msg.msg_id {
        MSG_TAU_STATUS => decode_tau_status(&msg.payload).map(VbsRadioRxMessage::TauStatus),
        MSG_RADIO_STATUS => decode_radio_status(&msg.payload).map(VbsRadioRxMessage::RadioStatus),
        MSG_RDS_STATUS => decode_rds_status(&msg.payload).map(VbsRadioRxMessage::RdsStatus),
        MSG_PSN_STATUS => decode_psn_status(&msg.payload).map(VbsRadioRxMessage::PsnStatus),
        MSG_TAU_TEST_MODE_RESP => {
            decode_tau_test_mode(&msg.payload).map(VbsRadioRxMessage::TestMode)
        }
        _ => None,
    }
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

    pub(crate) fn metadata_mut(&mut self) -> &mut RdsMetadata {
        &mut self.meta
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

    /// Build a simulated verified `0x0198` (`TauPsnStatus`) for `freq_khz`.
    pub fn simulate_vip_psn_status(&self, band: TunerBand, freq_khz: u32) -> TauPsnStatus {
        if band == TunerBand::Fm
            && let Some(st) = self.lookup(freq_khz)
        {
            return TauPsnStatus::from_na_tuned(
                band,
                freq_khz,
                RADIO_MODE_NORMAL,
                Some(st.ps_name),
            );
        }
        TauPsnStatus::from_na_tuned(band, freq_khz, RADIO_MODE_NORMAL, None)
    }

    /// Build a simulated verified `0x0196` (`TauRadioStatus`) stereo indicator for `freq_khz`.
    pub fn simulate_vip_radio_status(&self, band: TunerBand, freq_khz: u32) -> TauRadioStatus {
        let stereo = band == TunerBand::Fm
            && self.lookup(freq_khz).is_some_and(|st| st.stereo);
        TauRadioStatus {
            ant_b_status: Some(0),
            stereo: Some(stereo),
            preset_channel: None,
        }
    }

    /// Build a simulated verified `0x0197` (`TauRdsStatus`) PI/PTY/TP frame for `freq_khz`.
    pub fn simulate_vip_rds_status(&self, band: TunerBand, freq_khz: u32) -> Option<TauRdsStatus> {
        if band != TunerBand::Fm {
            return None;
        }
        let st = self.lookup(freq_khz)?;
        Some(TauRdsStatus {
            received_pty: Some(st.pty_code),
            selected_pty: Some(0),
            tp: Some(true),
            pi_code: Some(st.pi_code),
            ..TauRdsStatus::default()
        })
    }

    /// Build a simulated verified `0x01b5` (`TauTestModeMetrics`) RF signal-strength frame.
    pub fn simulate_vip_test_mode(&self, band: TunerBand, freq_khz: u32) -> TauTestModeMetrics {
        let strength = if band == TunerBand::Fm {
            self.lookup(freq_khz).map_or(18, |st| st.signal_strength)
        } else {
            18
        };
        TauTestModeMetrics {
            electric_strength: strength,
            offset: 0,
            contiguity: 0,
            multipath: 0,
            quality: strength,
            auto_gain: 0,
            pilot: u8::from(strength > 30),
        }
    }
}

// ── Stateful Dual-Bus FM Tuner Controller & Preset Table ─────────────────────

#[derive(Debug, Clone)]
pub struct FmTunerController {
    band: TunerBand,
    freq_khz: u32,
    pending_band_freq: bool,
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
            pending_band_freq: false,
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
        self.pending_band_freq = false;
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

    /// Initiate a hardware TAU auto-seek via verified VIP SPI (`MSG_RADIO_TUNE_SEEK = 0x0192`).
    pub fn seek(&mut self, up: bool) -> VipMessage {
        self.seeking = true;
        self.rds_parser.reset_station();
        encode_seek_cmd(up)
    }

    /// Switch tuner band (`FM` ↔ `AM`) via verified `0x01b4` `SourceSelect`, returning the VIP frame.
    pub fn switch_band(&mut self, new_band: TunerBand) -> VipMessage {
        let prev_src = band_to_audio_source(self.band);
        if self.band != new_band {
            self.band = new_band;
            self.freq_khz = match new_band {
                TunerBand::Fm => 89_900,
                TunerBand::Am => AM_MIN_KHZ,
            };
            self.pending_band_freq = false;
            self.rds_parser.reset_station();
            self.stereo = false;
            self.seeking = false;
            self.sync_active_preset();
        }
        encode_band_cmd(new_band, prev_src)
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

    /// Remove a preset slot from the in-memory preset table, returning `true` if removed.
    pub fn remove_preset(&mut self, slot: usize) -> bool {
        if slot >= self.presets.len() {
            return false;
        }
        self.presets.remove(slot);
        self.sync_active_preset();
        true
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

    /// Ingest a verified stock Mazda v74 `VBS_RADIO` VIP SPI RX message
    /// (`0x0195`, `0x0196`, `0x0197`, `0x0198`, `0x01b5`).
    pub fn on_vbs_radio_rx(&mut self, rx: VbsRadioRxMessage) -> Option<CarEvent> {
        match rx {
            VbsRadioRxMessage::TauStatus(_) => None,
            VbsRadioRxMessage::PsnStatus(psn) => {
                // Fail-closed on unrecognized wire band or out-of-range step.
                if psn.raw_band.is_some() && psn.band.is_none() {
                    return None;
                }
                let next_band = psn.band.unwrap_or(self.band);
                let resolved_freq = match psn.freq_step {
                    Some(step) => Some(na_step_to_freq_khz(next_band, step)?),
                    None => None,
                };
                let band_changed = self.band != next_band;
                if band_changed {
                    self.band = next_band;
                    self.rds_parser.reset_station();
                    self.stereo = false;
                    self.active_preset = None;
                    if resolved_freq.is_none() {
                        // P2-1: hold off emitting a synthetic FM_MIN/AM_MIN frequency on a
                        // band-only 0x0198 transition until the follow-up freq_step arrives.
                        self.pending_band_freq = true;
                        if let Some(mode) = psn.mode {
                            self.seeking = is_radio_mode_seeking_or_scanning(mode);
                        }
                        if psn.has_ps_field {
                            self.rds_parser.metadata_mut().ps_name = psn.ps_name;
                        }
                        return None;
                    }
                }
                if let Some(next_freq) = resolved_freq {
                    if !band_changed && self.freq_khz != next_freq {
                        self.rds_parser.reset_station();
                        self.stereo = false;
                    }
                    self.freq_khz = next_freq;
                    self.pending_band_freq = false;
                } else if self.pending_band_freq {
                    if let Some(mode) = psn.mode {
                        self.seeking = is_radio_mode_seeking_or_scanning(mode);
                    }
                    if psn.has_ps_field {
                        self.rds_parser.metadata_mut().ps_name = psn.ps_name;
                    }
                    return None;
                }
                if let Some(mode) = psn.mode {
                    self.seeking = is_radio_mode_seeking_or_scanning(mode);
                }
                if psn.has_ps_field {
                    self.rds_parser.metadata_mut().ps_name = psn.ps_name;
                }
                self.sync_active_preset();
                Some(self.tuned_event())
            }
            VbsRadioRxMessage::RadioStatus(st) => {
                if let Some(stereo) = st.stereo {
                    let changed = self.stereo != stereo;
                    self.stereo = stereo;
                    self.rds_parser.metadata_mut().stereo = stereo;
                    if changed && !self.pending_band_freq {
                        return Some(self.tuned_event());
                    }
                }
                None
            }
            VbsRadioRxMessage::RdsStatus(rds) => {
                let meta = self.rds_parser.metadata_mut();
                let before = meta.clone();
                if let Some(pty) = rds.received_pty {
                    meta.pty_code = pty;
                    meta.pty_label = if pty == 0 {
                        None
                    } else {
                        Some(rbds_pty_name(pty).into())
                    };
                }
                if let Some(tp) = rds.tp {
                    meta.tp = tp;
                }
                if let Some(ta) = rds.traffic_interrupt {
                    meta.ta = ta;
                }
                if let Some(pi) = rds.pi_code {
                    meta.pi_code = if pi != 0 { Some(pi) } else { None };
                }
                if *meta != before && !self.pending_band_freq {
                    Some(self.tuned_event())
                } else {
                    None
                }
            }
            VbsRadioRxMessage::TestMode(metrics) => {
                let strength = metrics.electric_strength.min(100);
                let changed = self.signal_strength != strength;
                self.signal_strength = strength;
                if changed && !self.pending_band_freq {
                    Some(self.tuned_event())
                } else {
                    None
                }
            }
        }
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

/// Linux UART5 (`/dev/ttymxc4`) receive-only RS-485 reader for Mazda `jciTds` / `SDLP` frames.
///
/// Verified Mazda Gen-1 (`74.00.324A NA`) hardware parameters (Issue #4 Milestone 3):
/// - Controller: `&uart5` (`0x021f4000`, GIC IRQ 62, `/dev/ttymxc4`) enabled in
///   `board/mazda-gen1/imx6q-mazda-cmu.dts` with PIO RX (`IRTS`+`CTSC`, no HW RTS/CTS).
/// - Direction pin: `DO_RS485_BUF_EN` (`GPIO4_IO06` = `gpio-102`) kept `low` (`0` = RX enable).
/// - Serial link: `O_RDONLY`, `500_000` bps (`libc::B500000` = `4101`), 8N1 raw, no HW flow control
///   (matching stock `sdlp_serial_if.c:310,369`).
#[cfg(target_os = "linux")]
pub mod linux {
    use super::{RS485_BAUD, RS485_BUF_EN_GPIO, RS485_UART_DEV};
    use greenlight_hal::HalError;
    use std::fs::{File, OpenOptions};
    use std::io::{ErrorKind, Read};
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::{AsRawFd, RawFd};
    use std::path::Path;

    /// Ensure `DO_RS485_BUF_EN` (`GPIO4_IO06` = `gpio-102`) is driven LOW (`0`) so the
    /// RS-485 transceiver stays in receive-only mode for `UART5` (`/dev/ttymxc4`).
    pub fn ensure_rs485_receive_mode(gpio: u32) -> Result<(), HalError> {
        let dir_path = format!("/sys/class/gpio/gpio{gpio}/direction");
        if !Path::new(&dir_path).exists()
            && let Err(e) = std::fs::write("/sys/class/gpio/export", format!("{gpio}\n"))
            && e.kind() != ErrorKind::ResourceBusy
            && !Path::new(&dir_path).exists()
        {
            return Err(HalError(format!("export DO_RS485_BUF_EN gpio {gpio}: {e}")));
        }
        std::fs::write(&dir_path, "low\n")
            .map_err(|e| HalError(format!("set DO_RS485_BUF_EN gpio {gpio} low: {e}")))
    }

    fn baud_to_speed_t(baud: u32) -> Result<libc::speed_t, HalError> {
        match baud {
            38_400 => Ok(libc::B38400),
            57_600 => Ok(libc::B57600),
            115_200 => Ok(libc::B115200),
            230_400 => Ok(libc::B230400),
            460_800 => Ok(libc::B460800),
            500_000 => Ok(libc::B500000),
            _ => Err(HalError(format!("unsupported RS-485 baud rate: {baud}"))),
        }
    }

    pub struct Rs485TdsPort {
        file: File,
        baud: u32,
    }

    impl AsRawFd for Rs485TdsPort {
        fn as_raw_fd(&self) -> RawFd {
            self.file.as_raw_fd()
        }
    }

    impl Rs485TdsPort {
        /// Open Mazda Gen-1 `UART5` (`/dev/ttymxc4`) read-only at verified `500_000` bps (`B500000`),
        /// asserting `DO_RS485_BUF_EN` (`gpio-102`) LOW for receive mode (logging a warning if sysfs fails).
        pub fn open_default() -> Result<Self, HalError> {
            if let Err(e) = ensure_rs485_receive_mode(RS485_BUF_EN_GPIO) {
                eprintln!(
                    "WARN: RS-485 failed to force DO_RS485_BUF_EN gpio-{RS485_BUF_EN_GPIO} LOW (RX mode): {e}"
                );
            }
            Self::open_with_baud(RS485_UART_DEV, RS485_BAUD)
        }

        /// Open `dev` read-only at the verified Mazda `RS485_BAUD` (`500_000` bps).
        pub fn open(dev: &str) -> Result<Self, HalError> {
            Self::open_with_baud(dev, RS485_BAUD)
        }

        /// Open `dev` read-only (`O_RDONLY | O_NONBLOCK | O_NOCTTY | O_CLOEXEC`) at an explicit baud rate.
        pub fn open_with_baud(dev: &str, baud: u32) -> Result<Self, HalError> {
            let speed = baud_to_speed_t(baud)?;
            // Stock `sdlp_serial_if.c:310` opens UART5 strictly read-only (`O_RDONLY`) so the CMU
            // never drives the shared RS-485 bus while TAU transmits SDLP/RDS data.
            let file = OpenOptions::new()
                .read(true)
                .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY | libc::O_CLOEXEC)
                .open(dev)
                .map_err(|e| HalError(format!("open RS-485 {dev}: {e}")))?;

            let fd = file.as_raw_fd();
            if unsafe { libc::isatty(fd) } == 1 {
                let mut tio: libc::termios = unsafe { std::mem::zeroed() };
                unsafe {
                    if libc::tcgetattr(fd, &mut tio) != 0 {
                        return Err(HalError(format!(
                            "tcgetattr RS-485 {dev}: {}",
                            std::io::Error::last_os_error()
                        )));
                    }
                    libc::cfmakeraw(&mut tio);
                    if libc::cfsetispeed(&mut tio, speed) != 0
                        || libc::cfsetospeed(&mut tio, speed) != 0
                    {
                        return Err(HalError(format!(
                            "cfset[io]speed({baud}) RS-485 {dev}: {}",
                            std::io::Error::last_os_error()
                        )));
                    }
                    tio.c_cflag |= libc::CS8 | libc::CLOCAL | libc::CREAD;
                    tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CRTSCTS);
                    tio.c_cc[libc::VMIN] = 0;
                    tio.c_cc[libc::VTIME] = 0;
                    if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
                        return Err(HalError(format!(
                            "tcsetattr RS-485 {dev}: {}",
                            std::io::Error::last_os_error()
                        )));
                    }
                    // Per termios(3), tcsetattr() succeeds even on partial baud fallback;
                    // read back tcgetattr() and fail closed if the requested baud did not stick (P1-2).
                    let mut actual: libc::termios = std::mem::zeroed();
                    if libc::tcgetattr(fd, &mut actual) != 0 {
                        return Err(HalError(format!(
                            "tcgetattr verify RS-485 {dev}: {}",
                            std::io::Error::last_os_error()
                        )));
                    }
                    let actual_in = libc::cfgetispeed(&actual);
                    let actual_out = libc::cfgetospeed(&actual);
                    if actual_in != speed || actual_out != speed {
                        return Err(HalError(format!(
                            "RS-485 {dev} baud verification mismatch: requested {baud} (speed_t={speed}), got in={actual_in} out={actual_out}"
                        )));
                    }
                    let _ = libc::tcflush(fd, libc::TCIFLUSH);
                }
            }
            Ok(Self { file, baud })
        }

        pub fn baud(&self) -> u32 {
            self.baud
        }

        /// Block up to `timeout_ms` waiting for RX data via `poll(POLLIN)` (P1-2).
        ///
        /// - Returns `Ok(true)` when bytes are ready to read.
        /// - Returns `Ok(false)` on timeout or `EINTR` (non-fatal).
        /// - Returns `Err(HalError)` on `POLLERR | POLLHUP | POLLNVAL` or fatal `poll` error.
        pub fn wait_readable(&self, timeout_ms: i32) -> Result<bool, HalError> {
            let mut pfd = libc::pollfd {
                fd: self.file.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if rc < 0 {
                let err = std::io::Error::last_os_error();
                if err.kind() == ErrorKind::Interrupted {
                    return Ok(false);
                }
                return Err(HalError(format!("RS-485 poll error: {err}")));
            }
            if rc == 0 {
                return Ok(false);
            }
            if (pfd.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                return Err(HalError(format!(
                    "RS-485 UART hangup/error (revents=0x{:x})",
                    pfd.revents
                )));
            }
            Ok((pfd.revents & libc::POLLIN) != 0)
        }

        /// Non-blocking read of pending RS-485 bytes into `dst`.
        ///
        /// - Returns `Ok(n)` (`n > 0`) when bytes were read.
        /// - Returns `Ok(0)` on `WouldBlock` or `Interrupted` (`EINTR`), or if `dst` is empty.
        /// - Returns `Err(HalError)` on EOF (`read() == Ok(0)` for non-empty `dst`) or real I/O errors
        ///   so callers never busy-spin on tty hangup (P1-2).
        pub fn read_available(&mut self, dst: &mut [u8]) -> Result<usize, HalError> {
            if dst.is_empty() {
                return Ok(0);
            }
            match self.file.read(dst) {
                Ok(0) => Err(HalError("RS-485 UART EOF / hangup".into())),
                Ok(n) => Ok(n),
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) => {
                    Ok(0)
                }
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
    fn verified_vbs_radio_tx_and_na_step_conversion_match_stock_binaries() {
        // Exact NA FM step conversion (`libjcimod_radio.so @ 0x16a24, 0x16d98 = 87.7, 0x16da0 = 0.2`)
        assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 87_700), 1);
        assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 89_900), 12);
        assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 91_500), 20);
        assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 101_500), 70);
        assert_eq!(freq_khz_to_na_step(TunerBand::Fm, 107_900), 102);
        assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 1), Some(87_700));
        assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 12), Some(89_900));
        assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 102), Some(107_900));
        assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 0), None);
        assert_eq!(na_step_to_freq_khz(TunerBand::Fm, 103), None);

        // Exact NA AM step conversion (`libjcimod_radio.so @ 0x16f94, 0x17258 = 530, step = 10`)
        assert_eq!(freq_khz_to_na_step(TunerBand::Am, 530), 1);
        assert_eq!(freq_khz_to_na_step(TunerBand::Am, 1_010), 49);
        assert_eq!(freq_khz_to_na_step(TunerBand::Am, 1_710), 119);
        assert_eq!(na_step_to_freq_khz(TunerBand::Am, 1), Some(530));
        assert_eq!(na_step_to_freq_khz(TunerBand::Am, 119), Some(1_710));
        assert_eq!(na_step_to_freq_khz(TunerBand::Am, 0), None);
        assert_eq!(na_step_to_freq_khz(TunerBand::Am, 120), None);

        // DirectControl 0x01a1 (`VBS_RADIO_DirectControl_svc @ 0x17de0`)
        let tune = encode_tune_cmd(TunerBand::Fm, 89_900);
        assert_eq!(tune.msg_id, MSG_RADIO_DIRECT_CONTROL);
        assert_eq!(tune.payload, vec![0xA0, 0x09, 12, 0, 0, 0, 0, 0]);
        let wire = tune.encode();
        assert!(matches!(decode_rx(&wire), RxFrame::Data(ref m) if m == &tune));

        // Manual step tune 0x0192 (`VBS_RADIO_Tune_Request_svc @ 0x163c8`) + P2-2 clamping (1..=127)
        let up = encode_step_tune_cmd(true, 1);
        assert_eq!(up.msg_id, MSG_RADIO_TUNE_SEEK);
        assert_eq!(up.payload, vec![0xA0, 0x01, 0x01]);
        let down = encode_step_tune_cmd(false, 2);
        assert_eq!(down.msg_id, MSG_RADIO_TUNE_SEEK);
        assert_eq!(down.payload, vec![0xA0, 0x02, 0xFE]); // two's complement (-2 & 0xff)
        assert_eq!(encode_step_tune_cmd(true, 0).payload, vec![0xA0, 0x01, 1]);
        assert_eq!(encode_step_tune_cmd(true, 200).payload, vec![0xA0, 0x01, 127]);
        assert_eq!(
            encode_step_tune_cmd(false, 200).payload,
            vec![0xA0, 0x02, 127u8.wrapping_neg()]
        );

        // Seek 0x0192 (`VBS_RADIO_Seek_Request_svc @ 0x165d0`)
        assert_eq!(
            encode_seek_cmd(true),
            VipMessage {
                msg_id: MSG_RADIO_TUNE_SEEK,
                payload: vec![0xA0, 0x03, 0x01],
            }
        );

        // SourceSelect 0x01b4 (`libjcimod_am.so::VBS_AM_SourceSelect_svc @ 0x5f2c`)
        assert_eq!(
            encode_audio_route_cmd(true, TunerBand::Fm),
            VipMessage {
                msg_id: MSG_AM_SOURCE_SELECT,
                payload: vec![0xA0, 0x68, AUDIO_SRC_FM, AUDIO_SRC_CMUMEDIA],
            }
        );
        assert_eq!(
            encode_audio_route_cmd(false, TunerBand::Fm),
            VipMessage {
                msg_id: MSG_AM_SOURCE_SELECT,
                payload: vec![0xA0, 0x68, AUDIO_SRC_CMUMEDIA, AUDIO_SRC_FM],
            }
        );

        // Volume / Mute 0x0187 & TAU Status Poll 0x01d5
        assert_eq!(encode_tau_volume_cmd(40).payload, vec![0xA0, 0x25, 40]);
        assert_eq!(encode_tau_volume_cmd(99).payload, vec![0xA0, 0x25, 64]);
        assert_eq!(encode_tau_mute_cmd(true, 1).payload, vec![0xA0, 0x24, 0x02, 1]);
        assert_eq!(encode_tau_mute_cmd(false, 1).payload, vec![0xA0, 0x24, 0x01, 1]);
        assert_eq!(
            encode_tau_status_poll_cmd(),
            VipMessage {
                msg_id: MSG_RADIO_TAU_STATUS_POLL,
                payload: vec![0x95, 0x01],
            }
        );
    }

    #[test]
    fn verified_vbs_radio_rx_pid_bitmask_unpackers_roundtrip_over_20_byte_wire() {
        // 1. 0x0198 PSN_Status: bit0 [mode=0, band=FM(0)], bit1 step=70 (101.5 MHz), bit2 "WIBA-FM "
        let psn = TauPsnStatus::from_na_tuned(TunerBand::Fm, 101_500, RADIO_MODE_NORMAL, Some("WIBA-FM "));
        let psn_msg = psn.to_vip_message();
        assert_eq!(psn_msg.msg_id, MSG_PSN_STATUS);
        assert_eq!(psn_msg.payload[0], 0x07); // bits 0|1|2
        assert_eq!(&psn_msg.payload[1..5], &[0x00, 0x00, 70, 0x00]); // mode, band, step_le
        assert_eq!(&psn_msg.payload[5..13], b"WIBA-FM ");
        let RxFrame::Data(wire_msg) = decode_rx(&psn_msg.encode()) else {
            panic!("expected valid 20-byte VIP SPI frame");
        };
        assert_eq!(
            decode_vbs_radio_rx(&wire_msg),
            Some(VbsRadioRxMessage::PsnStatus(psn))
        );

        // 2. 0x0196 Radio_Status: bit1 Stereo=1
        let radio = TauRadioStatus {
            ant_b_status: None,
            stereo: Some(true),
            preset_channel: Some(3),
        };
        let rmsg = radio.to_vip_message();
        assert_eq!(rmsg.payload, vec![0x06, 0x01, 0x03]); // bits 1|2 packed sequentially!
        assert_eq!(
            decode_vbs_radio_rx(&rmsg),
            Some(VbsRadioRxMessage::RadioStatus(radio))
        );

        // 3. 0x0197 RDS_Status with 2-byte PID mask (bit0 PTY=14 Jazz + bit2 TP=1 + bit11 PI=0x8A12)
        let rds = TauRdsStatus {
            received_pty: Some(14),
            selected_pty: Some(0),
            tp: Some(true),
            pi_code: Some(0x8A12),
            ..TauRdsStatus::default()
        };
        let rds_msg = rds.to_vip_message();
        assert_eq!(rds_msg.msg_id, MSG_RDS_STATUS);
        // bit7 continuation set on byte 0 (0x80 | bit0 | bit2 = 0x85), byte 1 = bit4 (bit11 = 7+4 -> 0x10)
        assert_eq!(rds_msg.payload, vec![0x85, 0x10, 14, 0, 1, 0x12, 0x8A]);
        assert_eq!(
            decode_vbs_radio_rx(&rds_msg),
            Some(VbsRadioRxMessage::RdsStatus(rds))
        );

        // 4. 0x0195 TAU_Status: bit3 ConnectStandby = 1 (Connected)
        let tau_msg = VipMessage {
            msg_id: MSG_TAU_STATUS,
            payload: vec![1 << 3, TAU_CONNECT_CONNECTED],
        };
        assert_eq!(
            decode_vbs_radio_rx(&tau_msg),
            Some(VbsRadioRxMessage::TauStatus(TauConnectionStatus {
                connect_standby: Some(TAU_CONNECT_CONNECTED),
                ..TauConnectionStatus::default()
            }))
        );

        // 5. 0x01b5 TAU_TestMode_Response: bit0 7-byte RF metrics
        let tm = TauTestModeMetrics {
            electric_strength: 87,
            offset: 1,
            contiguity: 2,
            multipath: 3,
            quality: 90,
            auto_gain: 4,
            pilot: 1,
        };
        assert_eq!(
            decode_vbs_radio_rx(&tm.to_vip_message()),
            Some(VbsRadioRxMessage::TestMode(tm))
        );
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
        assert_eq!(vip_cmd.msg_id, MSG_RADIO_DIRECT_CONTROL);
        assert_eq!(ctrl.freq_khz(), 91_500);
        assert_eq!(ctrl.rds().radio_text, None);
        assert!(matches!(
            tuned_ev,
            CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 91_500,
                ..
            })
        ));

        // Seek next simulated station up from 91.5 -> 94.1 WJJO via verified 0x0198 + 0x0196 + 0x0197 + 0x01b5
        let next_sim = sim.seek_next(ctrl.freq_khz(), true);
        assert_eq!(next_sim, 94_100);
        let psn = sim.simulate_vip_psn_status(TunerBand::Fm, next_sim);
        let radio = sim.simulate_vip_radio_status(TunerBand::Fm, next_sim);
        let rds = sim.simulate_vip_rds_status(TunerBand::Fm, next_sim).unwrap();
        let metrics = sim.simulate_vip_test_mode(TunerBand::Fm, next_sim);
        assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::PsnStatus(psn)).is_some());
        assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::RadioStatus(radio)).is_some());
        assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::RdsStatus(rds)).is_some());
        let ev2 = ctrl
            .on_vbs_radio_rx(VbsRadioRxMessage::TestMode(metrics))
            .expect("expected signal strength update");
        assert!(matches!(
            ev2,
            CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 94_100,
                stereo: true,
                signal_strength: 84,
                station_name: Some(ref ps),
                ..
            }) if ps == "WJJO"
        ));
        assert_eq!(ctrl.rds().pi_code, Some(0x71C0));
        assert_eq!(ctrl.rds().pty_label.as_deref(), Some("Rock"));

        // P2-1: Band-only 0x0198 transition (FM -> AM, no freq_step) holds off emitting synthetic 530 kHz
        // until the follow-up step frame arrives!
        let am_band_only = TauPsnStatus {
            mode: Some(RADIO_MODE_NORMAL),
            raw_band: Some(RADIO_BAND_AM_MW),
            band: Some(TunerBand::Am),
            freq_step: None,
            freq_khz: None,
            ps_name: None,
            has_ps_field: false,
        };
        assert!(ctrl.on_vbs_radio_rx(VbsRadioRxMessage::PsnStatus(am_band_only)).is_none());
        let am_step_only = TauPsnStatus {
            mode: None,
            raw_band: None,
            band: None,
            freq_step: Some(49), // 1010 kHz
            freq_khz: None,
            ps_name: None,
            has_ps_field: false,
        };
        assert!(matches!(
            ctrl.on_vbs_radio_rx(VbsRadioRxMessage::PsnStatus(am_step_only)),
            Some(CarEvent::Tuner(TunerEvent::Tuned {
                band: TunerBand::Am,
                freq_khz: 1_010,
                ..
            }))
        ));
    }

    #[test]
    fn p0_4_vip_radio_bounds_and_default_rx_gate() {
        // Out-of-range steps (step=0, step=103 FM, step=120 AM) and truncated/corrupt masks fail closed!
        let bad_fm_zero_step = VipMessage {
            msg_id: MSG_PSN_STATUS,
            payload: vec![0x03, RADIO_MODE_NORMAL, RADIO_BAND_FM, 0x00, 0x00],
        };
        let Some(VbsRadioRxMessage::PsnStatus(psn0)) = decode_vbs_radio_rx(&bad_fm_zero_step)
        else {
            panic!("expected PSN envelope with None freq_khz");
        };
        assert_eq!(psn0.freq_khz, None);

        let bad_fm_oob_step = VipMessage {
            msg_id: MSG_PSN_STATUS,
            payload: vec![0x03, RADIO_MODE_NORMAL, RADIO_BAND_FM, 103, 0x00],
        };
        let Some(VbsRadioRxMessage::PsnStatus(psn_oob)) = decode_vbs_radio_rx(&bad_fm_oob_step)
        else {
            panic!("expected PSN envelope");
        };
        assert_eq!(psn_oob.freq_khz, None);

        let bad_am_oob_step = VipMessage {
            msg_id: MSG_PSN_STATUS,
            payload: vec![0x03, RADIO_MODE_NORMAL, RADIO_BAND_AM_MW, 120, 0x00],
        };
        let Some(VbsRadioRxMessage::PsnStatus(psn_am)) = decode_vbs_radio_rx(&bad_am_oob_step)
        else {
            panic!("expected AM PSN envelope");
        };
        assert_eq!(psn_am.freq_khz, None);

        // Truncated PSN (bit2 PS set but missing 8 bytes) & unknown mask bits must return None
        assert!(decode_psn_status(&[0x04, b'A', b'B']).is_none());
        assert!(decode_psn_status(&[0x80, 0x00]).is_none());
        assert!(decode_rds_status(&[0x80]).is_none());
        assert!(decode_tau_test_mode(&[0x01, 50, 0]).is_none());

        // VipLinkState ignores VBS_RADIO RX by default, and decodes 0x0198+0x0196+0x01b5 on opt-in!
        let valid_psn = TauPsnStatus::from_na_tuned(
            TunerBand::Fm,
            91_500,
            RADIO_MODE_NORMAL,
            Some("WERN-FM "),
        );
        let wire_psn = valid_psn.to_vip_message().encode();
        let mut link = crate::vip::VipLinkState::new();
        assert!(!link.is_vip_radio_rx_enabled());
        let (_, evs_gated) = link.on_rx_frame(&wire_psn, false);
        assert!(evs_gated.is_empty());

        link.set_vip_radio_rx_enabled(true);
        let (_, evs_opt_in) = link.on_rx_frame(&wire_psn, false);
        assert!(matches!(
            evs_opt_in.as_slice(),
            [CarEvent::Tuner(TunerEvent::Tuned {
                freq_khz: 91_500,
                station_name: Some(ps),
                ..
            })] if ps == "WERN-FM"
        ));

        // Fail-closed: out-of-range FM step (step 103) and band-only AM switch never leak stale FM freq!
        let (_, evs_oob) = link.on_rx_frame(&bad_fm_oob_step.encode(), false);
        assert!(evs_oob.is_empty());
        let band_only_am = VipMessage {
            msg_id: MSG_PSN_STATUS,
            payload: vec![0x01, RADIO_MODE_NORMAL, RADIO_BAND_AM_MW],
        }
        .encode();
        let (_, evs_am_partial) = link.on_rx_frame(&band_only_am, false);
        assert!(evs_am_partial.is_empty());
        // Follow-up step-only AM frame (bit1, step=49 -> 1010 kHz) resolves against cached AM band!
        let step_only_am = VipMessage {
            msg_id: MSG_PSN_STATUS,
            payload: vec![0x02, 49, 0x00],
        }
        .encode();
        let (_, evs_am_tuned) = link.on_rx_frame(&step_only_am, false);
        assert!(matches!(
            evs_am_tuned.as_slice(),
            [CarEvent::Tuner(TunerEvent::Tuned {
                band: TunerBand::Am,
                freq_khz: 1_010,
                station_name: None,
                stereo: false,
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

    #[test]
    fn verified_uart5_rs485_constants_and_non_colliding_vbs_ids() {
        use crate::vip::{
            HW_RS485_BUF_EN_GPIO, MSG_ENGINE_INFO_1, MSG_REVERSE_LAMP, MSG_SPI_COMM_READY,
            MSG_VBS_READY, MSG_WHEEL_SPEED, MSG_YAW_RATE,
        };

        assert_eq!(RS485_UART_DEV, "/dev/ttymxc4");
        assert_eq!(RS485_BAUD, 500_000);
        assert_eq!(RS485_BUF_EN_GPIO, 102);
        assert_eq!(RS485_BUF_EN_GPIO, HW_RS485_BUF_EN_GPIO);
        assert_eq!(RS485_RX_BUF_BYTES, 16_384);

        let verified_non_radio = [
            MSG_WHEEL_SPEED,
            MSG_YAW_RATE,
            MSG_REVERSE_LAMP,
            MSG_ENGINE_INFO_1,
            MSG_VBS_READY,
            MSG_SPI_COMM_READY,
            0x0175,
        ];
        let verified_radio_and_am = [
            MSG_RADIO_TEST_CTRL,
            MSG_RADIO_RDS_CTRL,
            MSG_AM_VOLUME_MUTE,
            MSG_AM_AUDIO_SETTINGS,
            MSG_RADIO_TUNE_SEEK,
            MSG_TAU_STATUS,
            MSG_RADIO_STATUS,
            MSG_RDS_STATUS,
            MSG_PSN_STATUS,
            MSG_HD_RADIO_STATUS,
            MSG_AM_SOUND_SELECT,
            MSG_RADIO_HD_PSD_REQ,
            MSG_RADIO_DIRECT_CONTROL,
            MSG_TAU_SOURCE_CHANGE,
            MSG_AM_SOURCE_SELECT,
            MSG_TAU_TEST_MODE_RESP,
            MSG_RADIO_TEXT_REQ,
            MSG_RDS_TEXT_RESP,
            MSG_RADIO_HD_SIS_REQ,
            MSG_RADIO_TAU_STATUS_POLL,
        ];
        for id in verified_radio_and_am {
            assert!(
                !verified_non_radio.contains(&id),
                "verified VBS_RADIO/VBS_AM id 0x{id:04x} collides with verified vim_app VBS ID"
            );
        }
    }
}
