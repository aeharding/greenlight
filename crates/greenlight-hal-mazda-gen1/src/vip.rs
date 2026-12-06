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
    CameraEvent, CarEvent, CarKey, IgnitionState, InputEvent, PowerEvent, ReverseSource, RotaryId,
    ShutdownReason, TunerEvent, VehicleEvent,
};
use std::collections::VecDeque;

pub const VIP_SPI_DEV: &str = "/dev/spidev1.0";
pub const VIP_SPI_SPEED_HZ: u32 = 4_000_000;
pub const VIP_SPI_MODE: u8 = 3; // CPOL=1 | CPHA=1
pub const VIP_IRQ_GPIO: u32 = 42; // GPIO2_IO10 (falling-edge)
pub const HW_WDI_GPIO: u32 = 84; // GPIO3_IO20 (DO_WDI: pulse 1 -> 300us -> 0 every 500ms!)
pub const HW_WDI_DISABLE_GPIO: u32 = 87; // GPIO3_IO23 (DO_WDI_DISABLE)
pub const HW_REVERSE_GPIO: u32 = 43; // GPIO2_IO11 (DI_VIP_SHIFTR: direct SoC reverse sense)
pub const HW_ACC_SENSE_GPIO: u32 = 106; // GPIO4_IO10 (DI_ACC_SENSE)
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

// VIP -> i.MX6 Power / Input / Vehicle messages (binary payload)
pub const MSG_SYS_POWER_STATE: u16 = 0x0041; // [02, 00] = ACC off / standby
pub const MSG_POWER_MODE: u16 = 0x0044; // [02, 00] = ACC off
pub const MSG_VOLUME_ROTARY_CW: u16 = 0x0084; // Encoder 1 CW (Volume Knob)
pub const MSG_VOLUME_ROTARY_CCW: u16 = 0x0085; // Encoder 1 CCW (Volume Knob)
pub const MSG_COMMANDER_ROTARY_CW: u16 = 0x0086; // Encoder 2 CW (Commander Knob — verified live!)
pub const MSG_COMMANDER_ROTARY_CCW: u16 = 0x0087; // Encoder 2 CCW (Commander Knob — verified live!)
pub const MSG_ALL_BUTTONS_RELEASED: u16 = 0x008a; // vim_app keyapp_MsgHandler release
pub const MSG_GPIO_STATUS: u16 = 0x00c0;
pub const MSG_CAN_DAY_MODE: u16 = 0x00e0;
pub const MSG_SAFE_SHUTDOWN: u16 = 0x00e1; // len 0
pub const MSG_CAN_IGNITION: u16 = 0x00e2;
pub const MSG_REVERSE_LAMP: u16 = 0x0118;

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
    /// Explicit opt-in gate for provisional `VBS_RADIO` VIP SPI RX frames (`0x0110`/`0x0111`).
    /// Defaults to `false` on real hardware until NAND-extracted IDs are verified (P0-4).
    vip_radio_rx_enabled: bool,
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
            vip_radio_rx_enabled: false,
            pressed_buttons: Vec::with_capacity(4),
        }
    }

    /// Enable or disable decoding provisional `VBS_RADIO` RX frames (`0x0110`/`0x0111`).
    /// Keep disabled (`false`) on live hardware until stock NAND MsgIDs are verified.
    pub fn set_vip_radio_rx_enabled(&mut self, enabled: bool) {
        self.vip_radio_rx_enabled = enabled;
    }

    pub fn is_vip_radio_rx_enabled(&self) -> bool {
        self.vip_radio_rx_enabled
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
                        events.push(CarEvent::Power(PowerEvent::AccChanged { on: true }));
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
                    events.push(CarEvent::Camera(CameraEvent::ReverseChanged {
                        engaged: rev == 1,
                        source: ReverseSource::VehicleBus,
                    }));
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
                    events.push(CarEvent::Camera(CameraEvent::ReverseChanged {
                        engaged: lamp != 0,
                        source: ReverseSource::VehicleBus,
                    }));
                }
            }
            tuner::MSG_RADIO_STATUS | tuner::MSG_RADIO_SEEK_COMPLETE
                if self.vip_radio_rx_enabled =>
            {
                if let Some(status) = tuner::decode_vip_radio_msg(msg) {
                    events.push(CarEvent::Tuner(TunerEvent::Tuned {
                        band: status.band,
                        freq_khz: status.freq_khz,
                        station_name: None,
                        stereo: status.stereo,
                        signal_strength: status.signal_strength,
                    }));
                }
            }
            _ => {}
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
            mut on_input: F,
        ) -> Result<(), HalError>
        where
            F: FnMut(&InputEvent) -> bool,
        {
            use std::sync::atomic::Ordering;
            state.enqueue_startup_handshake();
            let started = Instant::now();
            let mut last_hb = Instant::now();
            let mut last_wdi = Instant::now() - Duration::from_secs(1);
            let mut last_log = Instant::now();
            let mut acc_off_since: Option<Instant> = None;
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

                    if handle_shutdown && (state.safe_shutdown_seen || acc_debounce_expired) {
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

        let radio = tuner::RadioVipStatus {
            band: greenlight_hal::TunerBand::Fm,
            freq_khz: 89_900,
            stereo: true,
            rds_locked: true,
            seeking: false,
            seek_complete: false,
            signal_strength: 91,
        }
        .to_vip_message()
        .encode();
        // Provisional VBS_RADIO 0x0110 is gated OFF by default on live VIP RX (P0-4).
        let (_, evs6_gated) = st.on_rx_frame(&radio, false);
        assert!(evs6_gated.is_empty());

        st.set_vip_radio_rx_enabled(true);
        let (_, evs6) = st.on_rx_frame(&radio, false);
        assert_eq!(
            evs6,
            vec![CarEvent::Tuner(TunerEvent::Tuned {
                band: greenlight_hal::TunerBand::Fm,
                freq_khz: 89_900,
                station_name: None,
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
}
