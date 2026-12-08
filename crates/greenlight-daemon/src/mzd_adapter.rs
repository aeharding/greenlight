// SPDX-License-Identifier: GPL-3.0-or-later
//! Zero-Overhead Layer-2 Client Adapter for `mzd-kit` (`PROTOCOL_V1.md`, Forks A/B/C).
//!
//! Consumes the three pure-binary `/run/mzd/*` endpoints owned by `mzdd`:
//! 1. `/run/mzd/state.shm`: 64-byte `MZDS` atomic seqlock (`< 50 ns`, zero syscalls at 60 Hz).
//! 2. `/run/mzd/input.sock`: 16-byte binary C-ABI touch / rotary / 18-key stream (`< 5 us`, zero JSON).
//! 3. `/run/mzd/hal.sock`: 16-byte header + LE structs + 4-byte-aligned TLVs for control & snapshots.
//!
//! Under Fork A/C:
//! - `mzdd` strictly owns `/run/mzd/healthy` (created upon `CmdGuestReady`, unlinked on drop).
//!   Guests NEVER write into `/run/mzd/`.
//! - Guests declare `HalCommand::GuestReady { caps: GUEST_CAP_REVERSE_RENDER }` to own 60 fps
//!   optical Reverse rendering and confirm every presented Reverse frame via `CmdReversePresented`.
//! - Zero `Instant - Duration` subtractions (100% safe at `CLOCK_MONOTONIC == 0.000 s` on cold boot).

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use crate::guest_storage::GuestStorage;
use greenlight_hal::{
    AudioEqParam as GlEqParam, AudioStream as GlAudioStream, CarKey as GlCarKey,
    VehicleSettingKey as GlVehicleSettingKey, VehicleSettingValue as GlVehicleSettingValue,
};
use greenlight_kodo::state::{
    AudioStream as KodoAudioStream, InterlockBlockReason, KodoInput, KodoVehicleState,
    LifecycleOpState, StorageMode as KodoStorageMode, SystemLifecycleUiState,
};
use mzd_protocol::{
    AckStatus, AudioEqParam as MzdEqParam, AudioStream as MzdAudioStream, CapabilitySupport,
    CarKey as MzdCarKey, GUEST_CAP_REVERSE_RENDER, GuestStorageBacking, HAL_SOCK_FILE,
    HEALTHY_FILE, HalClient, HalCommand, HalFrame, HalHello, INPUT_SOCK_FILE, InputClient,
    InterlockBlock, MzdInputEvent, STATE_SHM_FILE, StateShmReader, StateSnapshot,
    VehicleSettingKey as MzdVehicleSettingKey, VehicleSettingValue as MzdVehicleSettingValue,
    VolumeEventOrigin, VolumeUiEvent,
};
use std::collections::VecDeque;
use std::os::unix::io::RawFd;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

const RECONNECT_INTERVAL: Duration = Duration::from_millis(150);
const HEARTBEAT_INTERVAL: Duration = Duration::from_secs(1);

/// Pure-binary `/run/mzd/*` Guest client with non-blocking auto-reconnect and atomic DRM claim.
pub struct MzdGuestClient {
    run_dir: PathBuf,
    shm: Option<StateShmReader>,
    input: Option<InputClient>,
    hal: Option<HalClient>,
    next_cmd_id: u32,
    last_reconnect: Option<Instant>,
    last_heartbeat: Option<Instant>,
    heartbeat_seq: u32,
    hello: Option<HalHello>,
    last_snapshot: StateSnapshot,
    buffered_frames: VecDeque<HalFrame>,
    guest_ready_sent: bool,
}

impl MzdGuestClient {
    pub fn new(run_dir: impl Into<PathBuf>) -> Self {
        Self {
            run_dir: run_dir.into(),
            shm: None,
            input: None,
            hal: None,
            next_cmd_id: 1,
            last_reconnect: None,
            last_heartbeat: None,
            heartbeat_seq: 0,
            hello: None,
            last_snapshot: StateSnapshot::default(),
            buffered_frames: VecDeque::new(),
            guest_ready_sent: false,
        }
    }

    pub fn new_default() -> Self {
        Self::new(mzd_protocol::runtime_dir())
    }

    pub fn run_dir(&self) -> &Path {
        &self.run_dir
    }

    pub fn hello(&self) -> Option<&HalHello> {
        self.hello.as_ref()
    }

    pub fn is_connected(&self) -> bool {
        self.shm.is_some() && self.hal.is_some()
    }

    pub fn hal_raw_fd(&self) -> Option<RawFd> {
        self.hal.as_ref().map(HalClient::raw_fd)
    }

    pub fn input_raw_fd(&self) -> Option<RawFd> {
        self.input.as_ref().map(InputClient::raw_fd)
    }

    /// Bounded startup connect wait (`mzdd` binds `/run/mzd/*` in `< 20 ms`).
    pub fn connect_with_wait(&mut self, max_wait: Duration) -> bool {
        let deadline = Instant::now() + max_wait;
        loop {
            self.try_connect_all();
            if self.shm.is_some() && self.input.is_some() && self.hal.is_some() {
                return true;
            }
            if Instant::now() >= deadline {
                return self.shm.is_some() || self.hal.is_some();
            }
            thread::sleep(Duration::from_millis(5));
        }
    }

    fn try_connect_all(&mut self) {
        if self.shm.is_none()
            && let Ok(r) = StateShmReader::open(&self.run_dir.join(STATE_SHM_FILE))
        {
            self.last_snapshot = r.read();
            self.shm = Some(r);
        }
        if self.input.is_none()
            && let Ok(c) = InputClient::connect(&self.run_dir.join(INPUT_SOCK_FILE))
        {
            self.input = Some(c);
        }
        if self.hal.is_none()
            && let Ok(c) = HalClient::connect(&self.run_dir.join(HAL_SOCK_FILE))
        {
            let _ = c.set_nonblocking(true);
            self.hal = Some(c);
            self.guest_ready_sent = false;
        }
    }

    /// Non-blocking 150 ms-paced reconnect if any Layer-1 endpoint dropped or restarted.
    pub fn maybe_reconnect(&mut self) {
        if self.shm.is_some() && self.input.is_some() && self.hal.is_some() {
            return;
        }
        if self
            .last_reconnect
            .is_some_and(|t| t.elapsed() < RECONNECT_INTERVAL)
        {
            return;
        }
        self.last_reconnect = Some(Instant::now());
        self.try_connect_all();
    }

    /// Atomically claim DRM Master from `mzdd` (`CmdClaimDrmMaster`), waiting strictly until
    /// `Ack::Ok` so `mzdd` clears `guest_drm_yielded`, drops any active DRM failover, and arms
    /// the post-claim GC2000 EGL init grace BEFORE the Guest reopens KMS.
    pub fn claim_drm_master(&mut self, max_wait: Duration) -> bool {
        let Some(cmd_id) = self.send_cmd_ack(HalCommand::ClaimDrmMaster) else {
            return false;
        };
        let deadline = Instant::now() + max_wait;
        while Instant::now() < deadline {
            if let Some(ref mut hal) = self.hal {
                loop {
                    match hal.try_recv() {
                        Ok(Some(HalFrame::Ack { id, ack })) if id == cmd_id => {
                            return ack.status == AckStatus::Ok;
                        }
                        Ok(Some(frame)) => {
                            if let HalFrame::Hello(ref h) = frame {
                                self.hello = Some((**h).clone());
                            }
                            self.buffered_frames.push_back(frame);
                        }
                        Ok(None) => break,
                        Err(_) => {
                            self.hal = None;
                            return false;
                        }
                    }
                }
            }
            thread::sleep(Duration::from_millis(2));
        }
        !self.read_state().is_drm_failover()
    }

    /// Atomically claim DRM Master if `mzdd` currently owns FMVSS 111 DRM Reverse Failover,
    /// waiting strictly until `Ack::Ok` before opening KMS.
    pub fn claim_drm_master_if_failover(&mut self, max_wait: Duration) -> bool {
        let snap = self.read_state();
        if !snap.is_drm_failover() {
            return false;
        }
        self.claim_drm_master(max_wait)
    }

    /// Zero-syscall `< 50 ns` seqlock read of live vehicle hardware state.
    #[inline]
    pub fn read_state(&mut self) -> StateSnapshot {
        if let Some(ref shm) = self.shm {
            self.last_snapshot = shm.read();
        }
        self.last_snapshot
    }

    /// Drain up to 128 16-byte binary input events from `/run/mzd/input.sock` (zero JSON).
    pub fn drain_input(&mut self, out: &mut Vec<MzdInputEvent>) {
        out.clear();
        let Some(ref mut inp) = self.input else {
            return;
        };
        for _ in 0..128 {
            match inp.try_recv() {
                Ok(Some(ev)) => out.push(ev),
                Ok(None) => break,
                Err(_) => {
                    self.input = None;
                    break;
                }
            }
        }
    }

    /// Drain all buffered + newly received binary frames from `/run/mzd/hal.sock`.
    pub fn drain_hal(&mut self, out: &mut Vec<HalFrame>) {
        out.clear();
        while let Some(f) = self.buffered_frames.pop_front() {
            out.push(f);
        }
        let Some(ref mut hal) = self.hal else {
            return;
        };
        for _ in 0..64 {
            match hal.try_recv() {
                Ok(Some(frame)) => {
                    if let HalFrame::Hello(ref h) = frame {
                        self.hello = Some((**h).clone());
                    }
                    out.push(frame);
                }
                Ok(None) => break,
                Err(_) => {
                    self.hal = None;
                    break;
                }
            }
        }
    }

    pub fn send_cmd(&mut self, cmd: HalCommand) -> Option<u32> {
        self.send_cmd_inner(cmd, false)
    }

    pub fn send_cmd_ack(&mut self, cmd: HalCommand) -> Option<u32> {
        self.send_cmd_inner(cmd, true)
    }

    fn send_cmd_inner(&mut self, cmd: HalCommand, want_ack: bool) -> Option<u32> {
        let hal = self.hal.as_ref()?;
        let id = self.next_cmd_id;
        self.next_cmd_id = self.next_cmd_id.wrapping_add(1).max(1);
        if hal.send_cmd(id, want_ack, cmd).is_err() {
            self.hal = None;
            return None;
        }
        Some(id)
    }

    /// Notify `mzdd` that Frame 0 rendered (`CmdGuestReady { caps }`).
    ///
    /// Under Fork A, `mzdd` itself owns `/run/mzd/healthy` and sets `MzdFlags::GUEST_READY`
    /// upon receiving `CmdGuestReady`; Guests never write into `/run/mzd/`.
    pub fn signal_guest_ready(&mut self, caps: u32) -> bool {
        if !self.guest_ready_sent && self.send_cmd_ack(HalCommand::GuestReady { caps }).is_some() {
            self.guest_ready_sent = true;
            return true;
        }
        false
    }

    /// Confirm one Reverse camera frame was presented (`CmdReversePresented`, fire-and-forget),
    /// feeding `mzdd`'s `<= 250 ms` (`500 ms` post-`ClaimDrmMaster`) FMVSS 111 Reverse watchdog.
    pub fn send_reverse_presented(&mut self) -> bool {
        self.send_cmd(HalCommand::ReversePresented).is_some()
    }

    /// Emit 1 Hz `CmdGuestHeartbeat` liveness pulse (zero `Instant - Duration`!).
    pub fn tick_heartbeat(&mut self) {
        if self.hal.is_none() {
            return;
        }
        let due = self
            .last_heartbeat
            .is_none_or(|t| t.elapsed() >= HEARTBEAT_INTERVAL);
        if due {
            self.last_heartbeat = Some(Instant::now());
            self.heartbeat_seq = self.heartbeat_seq.wrapping_add(1);
            let _ = self.send_cmd(HalCommand::GuestHeartbeat {
                seq: self.heartbeat_seq,
            });
        }
    }

    /// Flush `$MZD_GUEST_DIR` atomically inside Mazda's 250 ms budget and send `CmdPowerdownReady`.
    pub fn handle_shutdown_quiesce(&mut self, storage: &mut GuestStorage) {
        if let Err(e) = storage.flush() {
            gl_warn!("MZD_GUEST_STORAGE_QUIESCE_ERR: {e}");
        }
        let _ = self.send_cmd_ack(HalCommand::PowerdownReady);
    }

    /// Block briefly until `hal.sock` or `input.sock` becomes readable, or `timeout_ms` elapses.
    pub fn wait_readable(&self, timeout_ms: i32) {
        let mut pfds = [
            libc::pollfd {
                fd: self.hal_raw_fd().unwrap_or(-1),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: self.input_raw_fd().unwrap_or(-1),
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        if pfds[0].fd < 0 && pfds[1].fd < 0 {
            thread::sleep(Duration::from_millis(timeout_ms.max(1) as u64));
            return;
        }
        unsafe {
            let _ = libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, timeout_ms);
        }
    }
}

/// Convert a binary `mzd_protocol::CarKey` (0..=17) into `greenlight_hal::CarKey`.
pub const fn mzd_key_to_hal(key: MzdCarKey) -> GlCarKey {
    match key {
        MzdCarKey::Nav => GlCarKey::Nav,
        MzdCarKey::Home => GlCarKey::Home,
        MzdCarKey::Music => GlCarKey::Music,
        MzdCarKey::Back => GlCarKey::Back,
        MzdCarKey::Favorites => GlCarKey::Favorites,
        MzdCarKey::CommanderPush => GlCarKey::CommanderPush,
        MzdCarKey::CommanderUp => GlCarKey::CommanderUp,
        MzdCarKey::CommanderDown => GlCarKey::CommanderDown,
        MzdCarKey::CommanderLeft => GlCarKey::CommanderLeft,
        MzdCarKey::CommanderRight => GlCarKey::CommanderRight,
        MzdCarKey::SwcVolUp => GlCarKey::SwcVolumeUp,
        MzdCarKey::SwcVolDown => GlCarKey::SwcVolumeDown,
        MzdCarKey::SwcMute => GlCarKey::SwcMute,
        MzdCarKey::SwcTrackNext => GlCarKey::SwcTrackNext,
        MzdCarKey::SwcTrackPrev => GlCarKey::SwcTrackPrev,
        MzdCarKey::SwcVoice => GlCarKey::SwcVoice,
        MzdCarKey::SwcCallAnswer => GlCarKey::SwcCallAnswer,
        MzdCarKey::SwcCallHangup => GlCarKey::SwcCallHangup,
    }
}

/// Map `mzd_protocol::AudioStream` onto Kodo's 3-stream visual indicator (`Music`/`Nav`/`Phone`).
pub const fn mzd_stream_to_kodo(stream: MzdAudioStream) -> KodoAudioStream {
    match stream {
        MzdAudioStream::Media => KodoAudioStream::Music,
        MzdAudioStream::Nav | MzdAudioStream::Chime => KodoAudioStream::Nav,
        MzdAudioStream::Voice | MzdAudioStream::Call => KodoAudioStream::Phone,
    }
}

/// Map Kodo's 3-stream indicator onto `mzd_protocol::AudioStream`.
pub const fn kodo_stream_to_mzd(stream: KodoAudioStream) -> MzdAudioStream {
    match stream {
        KodoAudioStream::Music => MzdAudioStream::Media,
        KodoAudioStream::Nav => MzdAudioStream::Nav,
        KodoAudioStream::Phone => MzdAudioStream::Call,
    }
}

/// Map `greenlight_hal::AudioStream` onto `mzd_protocol::AudioStream`.
pub const fn hal_stream_to_mzd(stream: GlAudioStream) -> MzdAudioStream {
    match stream {
        GlAudioStream::Media => MzdAudioStream::Media,
        GlAudioStream::Navigation => MzdAudioStream::Nav,
        GlAudioStream::Voice => MzdAudioStream::Voice,
        GlAudioStream::Telephony => MzdAudioStream::Call,
        GlAudioStream::Chime => MzdAudioStream::Chime,
    }
}

/// Map `greenlight_hal::AudioEqParam` onto `mzd_protocol::AudioEqParam`.
pub const fn gl_eq_to_mzd(param: GlEqParam) -> MzdEqParam {
    match param {
        GlEqParam::Bass => MzdEqParam::Bass,
        GlEqParam::Treble => MzdEqParam::Treble,
        GlEqParam::Fade => MzdEqParam::Fade,
        GlEqParam::Balance => MzdEqParam::Balance,
        GlEqParam::SpeedVolume => MzdEqParam::SpeedVolume,
        GlEqParam::Centerpoint => MzdEqParam::Centerpoint,
        GlEqParam::AudioPilot => MzdEqParam::Audiopilot,
    }
}

/// Map `mzd_protocol::AudioEqParam` onto `greenlight_hal::AudioEqParam`.
pub const fn mzd_eq_to_gl(param: MzdEqParam) -> GlEqParam {
    match param {
        MzdEqParam::Bass => GlEqParam::Bass,
        MzdEqParam::Treble => GlEqParam::Treble,
        MzdEqParam::Fade => GlEqParam::Fade,
        MzdEqParam::Balance => GlEqParam::Balance,
        MzdEqParam::SpeedVolume => GlEqParam::SpeedVolume,
        MzdEqParam::Centerpoint => GlEqParam::Centerpoint,
        MzdEqParam::Audiopilot => GlEqParam::AudioPilot,
    }
}

/// Map `greenlight_hal::VehicleSettingKey` onto typed `u16` `mzd_protocol::VehicleSettingKey`.
pub const fn gl_vehicle_key_to_mzd(key: GlVehicleSettingKey) -> MzdVehicleSettingKey {
    match key {
        GlVehicleSettingKey::WalkAwayLock => MzdVehicleSettingKey::WalkAwayLock,
        GlVehicleSettingKey::ThreeBlinkTurnSignal => MzdVehicleSettingKey::ThreeBlinkTurnSignal,
        GlVehicleSettingKey::AutoHeadlightSensitivity => {
            MzdVehicleSettingKey::AutoHeadlightSensitivity
        }
        GlVehicleSettingKey::HudHeight => MzdVehicleSettingKey::HudHeight,
        GlVehicleSettingKey::InteriorLightTimeoutSec => {
            MzdVehicleSettingKey::InteriorLightTimeoutSec
        }
        GlVehicleSettingKey::AutoRelockTimeSec => MzdVehicleSettingKey::AutoRelockTimeSec,
        GlVehicleSettingKey::RainSensingWipers => MzdVehicleSettingKey::RainSensingWipers,
        GlVehicleSettingKey::DoorLockMode => MzdVehicleSettingKey::DoorLockMode,
        GlVehicleSettingKey::HudBrightness => MzdVehicleSettingKey::HudBrightness,
        GlVehicleSettingKey::HudTilt => MzdVehicleSettingKey::HudTilt,
    }
}

/// Map typed `mzd_protocol::VehicleSettingKey` onto `greenlight_hal::VehicleSettingKey`.
pub const fn mzd_vehicle_key_to_gl(key: MzdVehicleSettingKey) -> Option<GlVehicleSettingKey> {
    match key {
        MzdVehicleSettingKey::Custom => None,
        MzdVehicleSettingKey::WalkAwayLock => Some(GlVehicleSettingKey::WalkAwayLock),
        MzdVehicleSettingKey::ThreeBlinkTurnSignal => {
            Some(GlVehicleSettingKey::ThreeBlinkTurnSignal)
        }
        MzdVehicleSettingKey::AutoHeadlightSensitivity => {
            Some(GlVehicleSettingKey::AutoHeadlightSensitivity)
        }
        MzdVehicleSettingKey::HudHeight => Some(GlVehicleSettingKey::HudHeight),
        MzdVehicleSettingKey::InteriorLightTimeoutSec => {
            Some(GlVehicleSettingKey::InteriorLightTimeoutSec)
        }
        MzdVehicleSettingKey::AutoRelockTimeSec => Some(GlVehicleSettingKey::AutoRelockTimeSec),
        MzdVehicleSettingKey::RainSensingWipers => Some(GlVehicleSettingKey::RainSensingWipers),
        MzdVehicleSettingKey::DoorLockMode => Some(GlVehicleSettingKey::DoorLockMode),
        MzdVehicleSettingKey::HudBrightness => Some(GlVehicleSettingKey::HudBrightness),
        MzdVehicleSettingKey::HudTilt => Some(GlVehicleSettingKey::HudTilt),
    }
}

/// Convert `mzd_protocol::VehicleSettingValue` onto `greenlight_hal::VehicleSettingValue`.
pub const fn mzd_setting_val_to_gl(val: MzdVehicleSettingValue) -> GlVehicleSettingValue {
    match val {
        MzdVehicleSettingValue::Bool(b) => GlVehicleSettingValue::Bool(b),
        MzdVehicleSettingValue::Int(i) => GlVehicleSettingValue::Int(i),
    }
}

/// Scale hardware volume (`0..=max_volume`) onto Kodo's `0..=40` volume bar.
pub const fn mzd_vol_to_kodo(level: u8, max_volume: u8, is_prompt_or_call: bool) -> u8 {
    let max_v = if max_volume == 0 { 63 } else { max_volume };
    let clamped = if level > max_v { max_v } else { level };
    let scaled = ((clamped as u32 * 40 + (max_v as u32 / 2)) / max_v as u32) as u8;
    if is_prompt_or_call && scaled < 4 {
        4
    } else if scaled > 40 {
        40
    } else {
        scaled
    }
}

/// Scale Kodo's `0..=40` touch-drag volume bar onto hardware volume (`0..=max_volume`).
pub const fn kodo_vol_to_mzd(level: u8, max_volume: u8) -> u8 {
    let max_v = if max_volume == 0 { 63 } else { max_volume };
    let clamped = if level > 40 { 40 } else { level };
    let scaled = ((clamped as u32 * max_v as u32 + 20) / 40) as u8;
    if scaled > max_v { max_v } else { scaled }
}

/// Convert an authoritative, deglitched `mzdd` [`VolumeUiEvent`] into [`KodoInput::VolumeUiSync`].
pub const fn mzd_volume_ui_to_kodo_input(ui: VolumeUiEvent) -> KodoInput {
    let is_prompt = !matches!(ui.display_stream, MzdAudioStream::Media);
    KodoInput::VolumeUiSync {
        display_stream: mzd_stream_to_kodo(ui.display_stream),
        latched_stream: mzd_stream_to_kodo(ui.latched_stream),
        level: mzd_vol_to_kodo(ui.level, ui.max_level, is_prompt),
        music_muted: ui.music_muted,
        show_overlay: ui.show_overlay,
        is_user_mute: matches!(ui.event_origin, VolumeEventOrigin::UserMute),
    }
}

/// Hydrate a strictly Rule-05-compliant [`KodoVehicleState`] from `mzdd`'s [`HalHello`],
/// preserving live EQ/BCM values from `prev`.
pub fn mzd_hello_to_kodo_vehicle_state(
    hello: &HalHello,
    prev: &KodoVehicleState,
) -> KodoVehicleState {
    let mut st = *prev;
    st.bose_amp_present = hello.bose_amp;
    st.hud_verified = hello.has_hud
        && hello.hud_support == CapabilitySupport::Verified
        && hello.hud_live_tx_enabled;
    st.eq_verified = [false; 7];
    st.bcm_verified = [false; 10];

    for desc in &hello.audio_eq {
        if desc.support == CapabilitySupport::Verified && desc.live_tx {
            let gl_p = mzd_eq_to_gl(desc.param);
            st.eq_verified[greenlight_kodo::state::audio_eq_param_slot(gl_p)] = true;
        }
    }
    if hello.verified_eq_mask != 0 {
        for &mzd_p in &[
            MzdEqParam::Bass,
            MzdEqParam::Treble,
            MzdEqParam::Fade,
            MzdEqParam::Balance,
            MzdEqParam::SpeedVolume,
            MzdEqParam::Centerpoint,
            MzdEqParam::Audiopilot,
        ] {
            if (hello.verified_eq_mask & mzd_p.mask_bit()) != 0 {
                let gl_p = mzd_eq_to_gl(mzd_p);
                st.eq_verified[greenlight_kodo::state::audio_eq_param_slot(gl_p)] = true;
            }
        }
    }

    for desc in &hello.vehicle_settings {
        if desc.support == CapabilitySupport::Verified && desc.live_tx {
            let resolved = if desc.key_id != MzdVehicleSettingKey::Custom {
                desc.key_id
            } else {
                MzdVehicleSettingKey::from_key_str(&desc.key)
            };
            if let Some(gl_k) = mzd_vehicle_key_to_gl(resolved) {
                st.bcm_verified[greenlight_kodo::state::vehicle_setting_key_slot(gl_k)] = true;
            }
        }
    }
    if hello.verified_bcm_mask != 0 {
        for &gl_k in &GlVehicleSettingKey::ALL {
            let mzd_k = gl_vehicle_key_to_mzd(gl_k);
            if (hello.verified_bcm_mask & mzd_k.mask_bit()) != 0 {
                st.bcm_verified[greenlight_kodo::state::vehicle_setting_key_slot(gl_k)] = true;
            }
        }
    }
    st
}

/// Map `HalEvent::Lifecycle` + live `StateSnapshot` onto Kodo's System Settings UI state.
pub fn mzd_lifecycle_to_kodo_ui(
    snap: &StateSnapshot,
    storage: GuestStorageBacking,
    can_uninstall: bool,
    first_boot_notice: bool,
    interlock_block: InterlockBlock,
) -> SystemLifecycleUiState {
    let block = match interlock_block {
        InterlockBlock::None => None,
        InterlockBlock::Reverse => Some(InterlockBlockReason::ReverseEngaged),
        InterlockBlock::NotParked => {
            if snap.speed_kph_x10 > 0 {
                Some(InterlockBlockReason::VehicleMoving)
            } else {
                Some(InterlockBlockReason::NotParked)
            }
        }
        InterlockBlock::AccOff => Some(InterlockBlockReason::AccOff),
        InterlockBlock::LowBattery => Some(InterlockBlockReason::LowBattery),
        InterlockBlock::StaleVip => Some(InterlockBlockReason::VipTelemetryStale),
        InterlockBlock::UnverifiedBackup => Some(InterlockBlockReason::BackupUnverified),
    };
    let vehicle_parked = !snap.is_reverse()
        && snap.speed_kph_x10 == 0
        && !matches!(
            interlock_block,
            InterlockBlock::NotParked | InterlockBlock::StaleVip | InterlockBlock::Reverse
        );
    SystemLifecycleUiState {
        storage_mode: match storage {
            GuestStorageBacking::Boot1 => KodoStorageMode::InternalPersistent,
            GuestStorageBacking::Removable => KodoStorageMode::LiveUsbPersistent,
            GuestStorageBacking::Memory => KodoStorageMode::RamOnly,
        },
        sd_card_present: false,
        direct_ibc_installed: can_uninstall,
        first_boot_usb_notice: first_boot_notice,
        vehicle_parked,
        speed_kph_x10: snap.speed_kph_x10,
        interlock_block: block,
        usb_key: None,
        op_state: LifecycleOpState::Idle,
    }
}

/// Headless `/run/mzd/*` smoke check (exercises live `mzdd-sim` or `mzdd` without needing DRM).
pub fn run_mzd_smoke(run_dir: &Path) -> Result<(), String> {
    let mut client = MzdGuestClient::new(run_dir);
    if !client.connect_with_wait(Duration::from_secs(3)) {
        return Err(format!(
            "failed to connect to /run/mzd/* under {}",
            run_dir.display()
        ));
    }
    let _ = client.claim_drm_master_if_failover(Duration::from_millis(200));
    if !client.signal_guest_ready(GUEST_CAP_REVERSE_RENDER) {
        return Err("failed to send CmdGuestReady(GUEST_CAP_REVERSE_RENDER)".into());
    }

    let mut frames = Vec::new();
    let mut inputs = Vec::new();
    let deadline = Instant::now() + Duration::from_millis(500);
    let mut got_hello = false;
    while Instant::now() < deadline {
        client.drain_hal(&mut frames);
        for f in &frames {
            if matches!(f, HalFrame::Hello(_)) {
                got_hello = true;
            }
        }
        client.drain_input(&mut inputs);
        let snap = client.read_state();
        if got_hello && snap.is_guest_ready() && run_dir.join(HEALTHY_FILE).is_file() {
            break;
        }
        client.wait_readable(20);
    }
    if !got_hello {
        return Err("did not receive EvtHello from mzdd".into());
    }
    let snap = client.read_state();
    if !snap.is_valid_header() {
        return Err("invalid MZDS header in state.shm".into());
    }
    if !snap.is_guest_ready() && !run_dir.join(HEALTHY_FILE).is_file() {
        return Err(
            "mzdd did not publish healthy sentinel / GUEST_READY after CmdGuestReady".into(),
        );
    }
    println!(
        "GREENLIGHT_MZD_SMOKE_OK: run_dir={} board={} reverse={} guest_ready={} vol={}/{} bl={}%",
        run_dir.display(),
        client
            .hello()
            .map(|h| h.board_id.as_str())
            .unwrap_or("unknown"),
        snap.is_reverse(),
        snap.is_guest_ready(),
        snap.volume,
        snap.max_volume,
        snap.backlight_pct
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use mzd_protocol::{
        HalAck, HalEvent, HalServer, InputKind, InputServer, MzdFlags, RotaryId, StateShmWriter,
    };
    use std::fs;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn tmp_run_dir(tag: &str) -> PathBuf {
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let d = PathBuf::from(format!("/tmp/gl-mzd-{tag}-{}-{ns}", std::process::id()));
        fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn guest_client_reads_shm_claims_drm_and_sends_fork_c_caps_without_writing_healthy() {
        let dir = tmp_run_dir("loop");
        let init = StateSnapshot {
            flags: MzdFlags::REVERSE_ACTIVE | MzdFlags::DRM_FAILOVER | MzdFlags::HAL_READY,
            backlight_pct: 65,
            volume: 24,
            max_volume: 63,
            ..Default::default()
        };
        let mut shm_w = StateShmWriter::create(&dir.join(STATE_SHM_FILE), &init).unwrap();

        let mut inp_srv = InputServer::bind(&dir.join(INPUT_SOCK_FILE)).unwrap();
        let hal_srv = HalServer::bind(&dir.join(HAL_SOCK_FILE)).unwrap();

        let dir_bg = dir.clone();
        let srv_thread = thread::spawn(move || {
            let deadline = Instant::now() + Duration::from_secs(2);
            let mut hal_conn = None;
            let mut saw_ready_caps = None;
            let mut saw_rev_presented = false;
            while Instant::now() < deadline {
                let _ = inp_srv.accept_ready();
                if hal_conn.is_none()
                    && let Ok(Some(c)) = hal_srv.accept_nonblocking()
                {
                    hal_conn = Some(c);
                }
                if let Some(ref mut c) = hal_conn {
                    match c.try_recv() {
                        Ok(Some(HalFrame::Command { id, cmd, .. })) => match cmd {
                            HalCommand::ClaimDrmMaster => {
                                let mut cleared = init;
                                cleared.flags &= !MzdFlags::DRM_FAILOVER;
                                shm_w.publish(&cleared);
                                let _ = c.send_ack(
                                    id,
                                    HalAck {
                                        status: AckStatus::Ok,
                                        detail: "yielded".into(),
                                        persisted: false,
                                    },
                                );
                                inp_srv.broadcast(&MzdInputEvent::rotary(
                                    100,
                                    RotaryId::Commander,
                                    2,
                                    1,
                                ));
                            }
                            HalCommand::GuestReady { caps } => {
                                saw_ready_caps = Some(caps);
                                // Layer-1 mzdd (not Guest!) owns `/run/mzd/healthy` and GUEST_READY
                                let _ = fs::write(dir_bg.join(HEALTHY_FILE), b"ready\n");
                                let mut ready = init;
                                ready.flags =
                                    (ready.flags & !MzdFlags::DRM_FAILOVER) | MzdFlags::GUEST_READY;
                                shm_w.publish(&ready);
                                let _ = c.send_ack(
                                    id,
                                    HalAck {
                                        status: AckStatus::Ok,
                                        detail: "ready".into(),
                                        persisted: false,
                                    },
                                );
                                let _ = c.send_event(HalEvent::VolumeUi(VolumeUiEvent {
                                    display_stream: MzdAudioStream::Media,
                                    latched_stream: MzdAudioStream::Nav,
                                    level: 20,
                                    max_level: 63,
                                    music_muted: true,
                                    show_overlay: true,
                                    event_origin: VolumeEventOrigin::UserMute,
                                }));
                            }
                            HalCommand::ReversePresented => {
                                saw_rev_presented = true;
                                break;
                            }
                            _ => {}
                        },
                        Ok(_) => {}
                        Err(_) => break,
                    }
                }
                thread::sleep(Duration::from_millis(2));
            }
            (saw_ready_caps, saw_rev_presented)
        });

        let mut client = MzdGuestClient::new(&dir);
        assert!(client.connect_with_wait(Duration::from_secs(1)));
        assert!(client.read_state().is_drm_failover());
        assert!(client.claim_drm_master_if_failover(Duration::from_secs(1)));
        assert!(!client.read_state().is_drm_failover());
        assert!(client.read_state().is_reverse());

        let mut inputs = Vec::new();
        let deadline = Instant::now() + Duration::from_millis(500);
        while Instant::now() < deadline {
            client.drain_input(&mut inputs);
            if !inputs.is_empty() {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(inputs.len(), 1);
        assert_eq!(inputs[0].kind, InputKind::Rotary as u8);
        assert_eq!(inputs[0].x, 2);

        // Before CmdGuestReady, Guest did NOT write healthy
        assert!(!dir.join(HEALTHY_FILE).exists());
        assert!(client.signal_guest_ready(GUEST_CAP_REVERSE_RENDER));

        let mut frames = Vec::new();
        let mut got_vol_ui = None;
        let deadline = Instant::now() + Duration::from_millis(500);
        while Instant::now() < deadline {
            client.drain_hal(&mut frames);
            for f in frames.drain(..) {
                if let HalFrame::Event(HalEvent::VolumeUi(ui)) = f {
                    got_vol_ui = Some(ui);
                }
            }
            if got_vol_ui.is_some() && client.read_state().is_guest_ready() {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert!(client.read_state().is_guest_ready());
        assert!(dir.join(HEALTHY_FILE).is_file());
        let ui = got_vol_ui.expect("EvtVolumeUi received");
        assert_eq!(
            mzd_volume_ui_to_kodo_input(ui),
            KodoInput::VolumeUiSync {
                display_stream: KodoAudioStream::Music,
                latched_stream: KodoAudioStream::Nav,
                level: mzd_vol_to_kodo(20, 63, false),
                music_muted: true,
                show_overlay: true,
                is_user_mute: true,
            }
        );

        assert!(client.send_reverse_presented());

        let (saw_caps, saw_rev) = srv_thread.join().unwrap();
        assert_eq!(saw_caps, Some(GUEST_CAP_REVERSE_RENDER));
        assert!(saw_rev);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn typed_vehicle_setting_key_roundtrip_is_complete() {
        for &gl_k in &GlVehicleSettingKey::ALL {
            let mzd_k = gl_vehicle_key_to_mzd(gl_k);
            assert_ne!(mzd_k, MzdVehicleSettingKey::Custom);
            assert_eq!(mzd_vehicle_key_to_gl(mzd_k), Some(gl_k));
            assert_eq!(MzdVehicleSettingKey::from_key_str(mzd_k.as_str()), mzd_k);
        }
    }
}
