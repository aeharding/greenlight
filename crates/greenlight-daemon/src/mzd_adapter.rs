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
//! - Guests declare `HalCommand::GuestReady { caps: GUEST_CAP_REVERSE_RENDER | GUEST_CAP_BOOT_UI }`
//!   on live display surfaces (`DrmKms` on Mazda Linux and `SimShm` under `mzd-vm`) to explicitly
//!   opt out of `mzdd` Reverse DRM takeover and hosted `mzd-boot usb-prompt` overlays (rendering
//!   Kodo Reverse from `camera.sock` / `camera.shm` and native Kodo USB OS modals from
//!   `EvtUsbBundleReady`); headless sessions (`--mzd-smoke` / no display) send `caps: 0` so
//!   safe-by-default cooperative DRM yield stays active.
//! - Zero `Instant - Duration` subtractions (100% safe at `CLOCK_MONOTONIC == 0.000 s` on cold boot).

use crate::guest_storage::GuestStorage;
use greenlight_kodo::state::{
    AUDIO_EQ_UI_ORDER, AudioStream as KodoAudioStream, InterlockBlockReason, KodoInput,
    KodoVehicleState, LifecycleOpState, StorageMode as KodoStorageMode, SystemLifecycleUiState,
    UsbOsBundleUi, VEHICLE_BCM_COUNT, VEHICLE_BCM_UI_ORDER, audio_eq_param_slot,
    vehicle_setting_key_slot,
};
use mzd_protocol::{
    AckStatus, AudioStream as MzdAudioStream, CapabilitySupport, GuestStorageBacking,
    HAL_SOCK_FILE, HEALTHY_FILE, HalClient, HalCommand, HalFrame, HalHello, INPUT_SOCK_FILE,
    InputClient, InterlockBlock, MzdInputEvent, STATE_SHM_FILE, StateShmReader, StateSnapshot,
    UsbBundleInfo, VehicleSettingKey as MzdVehicleSettingKey, VolumeEventOrigin, VolumeUiEvent,
};
use std::collections::VecDeque;
use std::os::unix::io::RawFd;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

const RECONNECT_INTERVAL: Duration = Duration::from_millis(150);
const HEARTBEAT_INTERVAL: Duration = Duration::from_secs(1);
const HAL_ERR_LOG_INTERVAL: Duration = Duration::from_secs(5);

/// Stable, zero-allocation command name for fail-loud HAL send & NACK diagnostics.
pub fn hal_command_label(cmd: &HalCommand) -> &'static str {
    match cmd {
        HalCommand::GuestReady { .. } => "GuestReady",
        HalCommand::GuestHeartbeat { .. } => "GuestHeartbeat",
        HalCommand::PowerdownReady => "PowerdownReady",
        HalCommand::ClaimDrmMaster => "ClaimDrmMaster",
        HalCommand::DrmYielded => "DrmYielded",
        HalCommand::SetVolume { .. } => "SetVolume",
        HalCommand::AdjustVolume { .. } => "AdjustVolume",
        HalCommand::SetMute { .. } => "SetMute",
        HalCommand::SetAudioFocus { .. } => "SetAudioFocus",
        HalCommand::SetEq { .. } => "SetEq",
        HalCommand::SetVolumeHudHold { .. } => "SetVolumeHudHold",
        HalCommand::TuneRadio { .. } => "TuneRadio",
        HalCommand::SeekRadio { .. } => "SeekRadio",
        HalCommand::SetBrightness { .. } => "SetBrightness",
        HalCommand::SetNightMode { .. } => "SetNightMode",
        HalCommand::SetNightTrimStep { .. } => "SetNightTrimStep",
        HalCommand::SetScreenOff { .. } => "SetScreenOff",
        HalCommand::SetScreenOffTimeout { .. } => "SetScreenOffTimeout",
        HalCommand::SetBacklightScale { .. } => "SetBacklightScale",
        HalCommand::SetHudNav { .. } => "SetHudNav",
        HalCommand::ClearHud { .. } => "ClearHud",
        HalCommand::SetHudBrightness { .. } => "SetHudBrightness",
        HalCommand::SetVehicleSetting { .. } => "SetVehicleSetting",
        HalCommand::MaintenanceAction(_) => "MaintenanceAction",
        HalCommand::SetRadioCoex { .. } => "SetRadioCoex",
        HalCommand::BtStartPairing => "BtStartPairing",
        HalCommand::BtCancelPairing => "BtCancelPairing",
        HalCommand::BtDisconnect { .. } => "BtDisconnect",
        HalCommand::BtForget { .. } => "BtForget",
        HalCommand::BtClearAll => "BtClearAll",
        HalCommand::BtRespondSsp { .. } => "BtRespondSsp",
        HalCommand::SyncGuestStorage => "SyncGuestStorage",
        HalCommand::RebootStock => "RebootStock",
        HalCommand::EnterBootMenu => "EnterBootMenu",
        HalCommand::UsbUpdate { .. } => "UsbUpdate",
        _ => "HalCommand",
    }
}

/// Pure-binary `/run/mzd/*` Guest client with non-blocking auto-reconnect and atomic DRM claim.
pub struct MzdGuestClient {
    run_dir: PathBuf,
    shm: Option<StateShmReader>,
    input: Option<InputClient>,
    /// True once `/run/mzd/input.sock` ownership has been handed off to `RealtimeInputBridge`.
    input_delegated: bool,
    hal: Option<HalClient>,
    next_cmd_id: u32,
    last_reconnect: Option<Instant>,
    last_heartbeat: Option<Instant>,
    heartbeat_seq: u32,
    hello: Option<HalHello>,
    last_snapshot: StateSnapshot,
    buffered_frames: VecDeque<HalFrame>,
    guest_ready_sent: bool,
    last_hal_err_log: Option<Instant>,
    suppressed_hal_errs: u32,
    last_input_err_log: Option<Instant>,
    suppressed_input_errs: u32,
}

impl MzdGuestClient {
    pub fn new(run_dir: impl Into<PathBuf>) -> Self {
        Self {
            run_dir: run_dir.into(),
            shm: None,
            input: None,
            input_delegated: false,
            hal: None,
            next_cmd_id: 1,
            last_reconnect: None,
            last_heartbeat: None,
            heartbeat_seq: 0,
            hello: None,
            last_snapshot: StateSnapshot::default(),
            buffered_frames: VecDeque::new(),
            guest_ready_sent: false,
            last_hal_err_log: None,
            suppressed_hal_errs: 0,
            last_input_err_log: None,
            suppressed_input_errs: 0,
        }
    }

    fn log_hal_err_rate_limited(&mut self, tag: &str, detail: &str) {
        let now = Instant::now();
        if self
            .last_hal_err_log
            .is_none_or(|prev| now.saturating_duration_since(prev) >= HAL_ERR_LOG_INTERVAL)
        {
            let suppressed = std::mem::take(&mut self.suppressed_hal_errs);
            self.last_hal_err_log = Some(now);
            gl_warn!("{tag}: {detail} (suppressed={suppressed})");
        } else {
            self.suppressed_hal_errs = self.suppressed_hal_errs.saturating_add(1);
        }
    }

    fn log_input_err_rate_limited(&mut self, detail: &str) {
        let now = Instant::now();
        if self
            .last_input_err_log
            .is_none_or(|prev| now.saturating_duration_since(prev) >= HAL_ERR_LOG_INTERVAL)
        {
            let suppressed = std::mem::take(&mut self.suppressed_input_errs);
            self.last_input_err_log = Some(now);
            gl_warn!("MZD_INPUT_RECV_ERR: {detail} (suppressed={suppressed})");
        } else {
            self.suppressed_input_errs = self.suppressed_input_errs.saturating_add(1);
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

    /// Hand off `/run/mzd/input.sock` ownership to `RealtimeInputBridge` so `maybe_reconnect()`
    /// never opens a duplicate connection while `gl-input-rt` owns the stream.
    pub fn take_input_client(&mut self) -> Option<InputClient> {
        self.input_delegated = true;
        self.input.take()
    }

    /// Restore `/run/mzd/input.sock` ownership if `RealtimeInputBridge::spawn()` fails.
    pub fn restore_input_client(&mut self, client: Option<InputClient>) {
        self.input_delegated = false;
        self.input = client;
    }

    /// Bounded startup connect wait (`mzdd` binds `/run/mzd/*` in `< 20 ms`).
    #[must_use]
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
        if !self.input_delegated
            && self.input.is_none()
            && let Ok(c) = InputClient::connect(&self.run_dir.join(INPUT_SOCK_FILE))
        {
            self.input = Some(c);
        }
        if self.hal.is_none()
            && let Ok(c) = HalClient::connect(&self.run_dir.join(HAL_SOCK_FILE))
        {
            if let Err(e) = c.set_nonblocking(true) {
                gl_warn!("MZD_HAL_NONBLOCK_ERR: {e}");
            }
            self.hal = Some(c);
            self.guest_ready_sent = false;
        }
    }

    /// Non-blocking 150 ms-paced reconnect if any Layer-1 endpoint dropped or restarted.
    pub fn maybe_reconnect(&mut self) {
        if self.shm.is_some()
            && (self.input_delegated || self.input.is_some())
            && self.hal.is_some()
        {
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
        let mut recv_err: Option<String> = None;
        for _ in 0..128 {
            match inp.try_recv() {
                Ok(Some(ev)) => out.push(ev),
                Ok(None) => break,
                Err(e) => {
                    recv_err = Some(e.to_string());
                    self.input = None;
                    break;
                }
            }
        }
        if let Some(detail) = recv_err {
            self.log_input_err_rate_limited(&detail);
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
        let mut recv_err: Option<String> = None;
        for _ in 0..64 {
            match hal.try_recv() {
                Ok(Some(frame)) => {
                    if let HalFrame::Hello(ref h) = frame {
                        self.hello = Some((**h).clone());
                    }
                    out.push(frame);
                }
                Ok(None) => break,
                Err(e) => {
                    recv_err = Some(e.to_string());
                    self.hal = None;
                    break;
                }
            }
        }
        if let Some(detail) = recv_err {
            self.log_hal_err_rate_limited("MZD_HAL_RECV_ERR", &detail);
        }
    }

    #[must_use]
    pub fn send_cmd(&mut self, cmd: HalCommand) -> Option<u32> {
        self.send_cmd_inner(cmd, false)
    }

    #[must_use]
    pub fn send_cmd_ack(&mut self, cmd: HalCommand) -> Option<u32> {
        self.send_cmd_inner(cmd, true)
    }

    fn send_cmd_inner(&mut self, cmd: HalCommand, want_ack: bool) -> Option<u32> {
        let label = hal_command_label(&cmd);
        let Some(hal) = self.hal.as_ref() else {
            self.log_hal_err_rate_limited(
                "MZD_HAL_SEND_ERR",
                &format!("cmd={label} reason=hal_disconnected"),
            );
            return None;
        };
        let id = self.next_cmd_id;
        self.next_cmd_id = self.next_cmd_id.wrapping_add(1).max(1);
        if let Err(e) = hal.send_cmd(id, want_ack, cmd) {
            self.hal = None;
            self.log_hal_err_rate_limited(
                "MZD_HAL_SEND_ERR",
                &format!("cmd={label} id={id} err={e}"),
            );
            return None;
        }
        Some(id)
    }

    /// Returns `true` iff `CmdGuestReady` has already been sent on the current `hal.sock`
    /// connection (reset to `false` on any fresh connect / reconnect).
    pub fn is_guest_ready_sent(&self) -> bool {
        self.guest_ready_sent
    }

    /// Notify `mzdd` that Frame 0 rendered (`CmdGuestReady { caps }`) and return the sent HAL
    /// command ID so callers can track its `HalAck`.
    ///
    /// Under Fork A, `mzdd` itself owns `/run/mzd/healthy` and sets `MzdFlags::GUEST_READY`
    /// upon receiving `CmdGuestReady`; Guests never write into `/run/mzd/`.
    #[must_use]
    pub fn signal_guest_ready_id(&mut self, caps: u32) -> Option<u32> {
        if self.guest_ready_sent {
            return None;
        }
        let id = self.send_cmd_ack(HalCommand::GuestReady { caps })?;
        self.guest_ready_sent = true;
        Some(id)
    }

    /// Notify `mzdd` that Frame 0 rendered (`CmdGuestReady { caps }`).
    #[must_use]
    pub fn signal_guest_ready(&mut self, caps: u32) -> bool {
        self.signal_guest_ready_id(caps).is_some()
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
            if self
                .send_cmd(HalCommand::GuestHeartbeat {
                    seq: self.heartbeat_seq,
                })
                .is_none()
            {
                self.log_hal_err_rate_limited(
                    "MZD_HEARTBEAT_SEND_ERR",
                    &format!("seq={}", self.heartbeat_seq),
                );
            }
        }
    }

    /// Flush `$MZD_GUEST_DIR` atomically inside Mazda's 250 ms budget and send `CmdPowerdownReady`.
    pub fn handle_shutdown_quiesce(&mut self, storage: &mut GuestStorage) {
        if let Err(e) = storage.flush() {
            gl_warn!("MZD_GUEST_STORAGE_QUIESCE_ERR: {e}");
        }
        if self.send_cmd_ack(HalCommand::PowerdownReady).is_none() {
            gl_warn!("MZD_POWERDOWN_READY_SEND_ERR: failed to dispatch CmdPowerdownReady");
        }
    }

    /// Block briefly until `hal.sock` or `input.sock` becomes readable, or `timeout_ms` elapses.
    pub fn wait_readable(&self, timeout_ms: i32) {
        self.wait_readable_with_extra(timeout_ms, None);
    }

    /// Block briefly until `hal.sock`, `input.sock`, or an optional auxiliary wakeup FD (e.g.
    /// `RealtimeInputBridge::wake_raw_fd()`) becomes readable, or `timeout_ms` elapses.
    pub fn wait_readable_with_extra(&self, timeout_ms: i32, extra_fd: Option<RawFd>) {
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
            libc::pollfd {
                fd: extra_fd.unwrap_or(-1),
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        if pfds[0].fd < 0 && pfds[1].fd < 0 && pfds[2].fd < 0 {
            thread::sleep(Duration::from_millis(timeout_ms.max(1) as u64));
            return;
        }
        unsafe {
            let _ = libc::poll(pfds.as_mut_ptr(), pfds.len() as libc::nfds_t, timeout_ms);
        }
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

/// Map Kodo's 3-stream indicator back to `mzd_protocol::AudioStream`, preserving the exact
/// Layer-1 latched sub-stream (`Voice` vs `Call`, `Chime` vs `Nav`) when the Kodo bucket matches.
pub const fn kodo_stream_to_mzd_with_latch(
    stream: KodoAudioStream,
    last_latched: Option<MzdAudioStream>,
) -> MzdAudioStream {
    if let Some(latched) = last_latched
        && matches!(
            (stream, latched),
            (KodoAudioStream::Music, MzdAudioStream::Media)
                | (
                    KodoAudioStream::Nav,
                    MzdAudioStream::Nav | MzdAudioStream::Chime
                )
                | (
                    KodoAudioStream::Phone,
                    MzdAudioStream::Voice | MzdAudioStream::Call
                )
        )
    {
        return latched;
    }
    kodo_stream_to_mzd(stream)
}

/// Scale authoritative Layer-1 hardware volume (`0..=max_volume`) onto Kodo's `0..=40` volume bar
/// without imposing any synthetic Guest-side floor clamp (Layer 1 owns stream floors).
pub const fn mzd_vol_to_kodo(level: u8, max_volume: u8) -> u8 {
    let max_v = if max_volume == 0 { 63 } else { max_volume };
    let clamped = if level > max_v { max_v } else { level };
    let scaled = ((clamped as u32 * 40 + (max_v as u32 / 2)) / max_v as u32) as u8;
    if scaled > 40 { 40 } else { scaled }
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
    KodoInput::VolumeUiSync {
        display_stream: mzd_stream_to_kodo(ui.display_stream),
        latched_stream: mzd_stream_to_kodo(ui.latched_stream),
        level: mzd_vol_to_kodo(ui.level, ui.max_level),
        music_muted: ui.music_muted,
        show_overlay: ui.user_initiated,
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
    st.bcm_verified = [false; VEHICLE_BCM_COUNT];

    for &param in &AUDIO_EQ_UI_ORDER {
        st.eq_verified[audio_eq_param_slot(param)] = hello.is_eq_live(param);
    }

    for &key in &VEHICLE_BCM_UI_ORDER {
        if let Some(slot) = vehicle_setting_key_slot(key) {
            st.bcm_verified[slot] = hello.is_setting_live(key);
        }
    }
    // Preserve string-key descriptor compatibility if a Layer-1 server sends `key_id == Custom`.
    for desc in &hello.vehicle_settings {
        if desc.key_id == MzdVehicleSettingKey::Custom
            && desc.support == CapabilitySupport::Verified
            && desc.live_tx
            && let Some(slot) =
                vehicle_setting_key_slot(MzdVehicleSettingKey::from_key_str(&desc.key))
        {
            st.bcm_verified[slot] = true;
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
        live_usb_try: snap.is_live_usb(),
        first_boot_usb_notice: first_boot_notice,
        vehicle_parked,
        speed_kph_x10: snap.speed_kph_x10,
        interlock_block: block,
        usb_key: None,
        op_state: LifecycleOpState::Idle,
    }
}

/// Map Layer-1 `EvtUsbBundleReady` (`0x0015`) into Kodo's zero-allocation [`UsbOsBundleUi`].
pub fn mzd_usb_bundle_to_kodo_ui(info: &UsbBundleInfo) -> Option<UsbOsBundleUi> {
    if !info.present {
        return None;
    }
    let label = info.display_label();
    let fp = if !info.sha256.trim().is_empty() {
        info.sha256.trim().to_owned()
    } else {
        format!(
            "{}|{}|{}",
            info.bundle_dir.trim(),
            label,
            u8::from(info.can_install)
        )
    };
    Some(UsbOsBundleUi::new(
        &info.name,
        &info.version,
        &fp,
        info.can_install,
    ))
}

/// Headless `/run/mzd/*` smoke check (exercises live `mzd-vm` or `mzdd` without opening DRM).
///
/// Sends `caps = 0` (safe-by-default cooperative Reverse failover) so running a headless smoke
/// probe on live hardware never leaves `CAP_REVERSE_RENDER` opt-out latched after exit.
pub fn run_mzd_smoke(run_dir: &Path) -> Result<(), String> {
    let mut client = MzdGuestClient::new(run_dir);
    if !client.connect_with_wait(Duration::from_secs(3)) {
        return Err(format!(
            "failed to connect to /run/mzd/* under {}",
            run_dir.display()
        ));
    }
    if !client.signal_guest_ready(0) {
        return Err("failed to send CmdGuestReady(0)".into());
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
        GUEST_CAP_REVERSE_RENDER, HalAck, HalEvent, HalServer, InputKind, InputServer, MzdFlags,
        RotaryId, StateShmWriter,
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
                                    user_initiated: true,
                                    event_origin: VolumeEventOrigin::UserMute,
                                }));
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
            saw_ready_caps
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
                level: mzd_vol_to_kodo(20, 63),
                music_muted: true,
                show_overlay: true,
                is_user_mute: true,
            }
        );

        let saw_caps = srv_thread.join().unwrap();
        assert_eq!(saw_caps, Some(GUEST_CAP_REVERSE_RENDER));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn typed_vehicle_setting_key_roundtrip_is_complete() {
        for &mzd_k in &VEHICLE_BCM_UI_ORDER {
            assert_ne!(mzd_k, MzdVehicleSettingKey::Custom);
            assert!(vehicle_setting_key_slot(mzd_k).is_some());
            assert_eq!(MzdVehicleSettingKey::from_key_str(mzd_k.as_str()), mzd_k);
        }
    }

    #[test]
    fn usb_bundle_maps_present_unnamed_and_absent() {
        assert_eq!(mzd_usb_bundle_to_kodo_ui(&UsbBundleInfo::absent()), None);

        let named = UsbBundleInfo {
            present: true,
            can_install: true,
            name: "Demo OS".into(),
            version: "1.2.3".into(),
            sha256: "abc123def456".into(),
            bundle_dir: "/run/mzd/usb-bundle/sda1".into(),
            ..Default::default()
        };
        let ui = mzd_usb_bundle_to_kodo_ui(&named).expect("present bundle");
        assert_eq!(ui.label.as_str(), "Demo OS 1.2.3");
        assert_eq!(ui.name.as_str(), "Demo OS");
        assert_eq!(ui.version.as_str(), "1.2.3");
        assert_eq!(ui.fingerprint.as_str(), "abc123def456");
        assert!(ui.can_install);

        // Name already carrying trailing version does not duplicate version!
        let dup_ver = UsbBundleInfo {
            present: true,
            can_install: true,
            name: "Greenlight 2.1.0".into(),
            version: "2.1.0".into(),
            sha256: "fp-gl-210".into(),
            ..Default::default()
        };
        let ui_dup = mzd_usb_bundle_to_kodo_ui(&dup_ver).expect("dup ver bundle");
        assert_eq!(ui_dup.name.as_str(), "Greenlight");
        assert_eq!(ui_dup.version.as_str(), "2.1.0");
        assert_eq!(ui_dup.label.as_str(), "Greenlight 2.1.0");

        let unnamed = UsbBundleInfo {
            present: true,
            can_install: false,
            bundle_dir: "/run/mzd/usb-bundle/sdb1".into(),
            ..Default::default()
        };
        let ui_u = mzd_usb_bundle_to_kodo_ui(&unnamed).expect("unnamed bundle");
        assert_eq!(ui_u.label.as_str(), "<unnamed>");
        assert_eq!(ui_u.name.as_str(), "<unnamed>");
        assert_eq!(ui_u.version.as_str(), "");
        assert!(!ui_u.can_install);
        assert!(
            ui_u.fingerprint
                .as_str()
                .contains("/run/mzd/usb-bundle/sdb1")
        );
    }

    #[test]
    fn lifecycle_ui_maps_live_usb_flag_bit_21() {
        let mut snap = StateSnapshot::default();
        let normal = mzd_lifecycle_to_kodo_ui(
            &snap,
            GuestStorageBacking::Boot1,
            true,
            false,
            InterlockBlock::None,
        );
        assert!(!normal.live_usb_try);
        assert!(!snap.is_live_usb());

        snap.flags |= MzdFlags::LIVE_USB;
        let live_usb = mzd_lifecycle_to_kodo_ui(
            &snap,
            GuestStorageBacking::Memory,
            false,
            false,
            InterlockBlock::None,
        );
        assert!(live_usb.live_usb_try);
        assert!(snap.is_live_usb());
    }

    #[test]
    fn wave29_hello_maps_all_31_bcm_settings_and_mask_bits() {
        use greenlight_kodo::state::{
            KodoVehicleState, VEHICLE_BCM_COUNT, VEHICLE_BCM_UI_ORDER, vehicle_setting_key_slot,
        };
        use mzd_protocol::{
            CapabilitySupport, GuestStorageBacking, GuestStorageInfo, VehicleRegion,
            VehicleSettingDescriptor, VehicleSettingKey,
        };

        let all_mask = VEHICLE_BCM_UI_ORDER
            .iter()
            .fold(0u32, |acc, &k| acc | k.mask_bit());
        let hello = HalHello {
            board_id: "mazda-gen1-imx6q".into(),
            display: [800, 480],
            has_backup_camera: true,
            has_carplay: true,
            has_tuner: true,
            has_hud: true,
            hud_support: CapabilitySupport::Verified,
            hud_live_tx_enabled: true,
            bose_amp: true,
            max_volume: 63,
            region: VehicleRegion::NorthAmerica,
            boot1_bytes: 0,
            verified_eq_mask: 0,
            verified_bcm_mask: all_mask,
            audio_eq: Vec::new(),
            vehicle_settings: VEHICLE_BCM_UI_ORDER
                .iter()
                .map(|&k| VehicleSettingDescriptor {
                    key_id: k,
                    key: k.as_str().to_string(),
                    support: CapabilitySupport::Verified,
                    value_kind: u8::from(!k.is_bool()),
                    live_tx: true,
                })
                .collect(),
            guest_storage: GuestStorageInfo {
                path: "/var/lib/mzd/guest/greenlight".into(),
                backing: GuestStorageBacking::Memory,
                quota_bytes: 0,
            },
        };

        let st = mzd_hello_to_kodo_vehicle_state(&hello, &KodoVehicleState::default());
        assert_eq!(st.bcm_verified.len(), VEHICLE_BCM_COUNT);
        for &key in &VEHICLE_BCM_UI_ORDER {
            let slot = vehicle_setting_key_slot(key).expect("slot");
            assert!(
                st.bcm_verified[slot],
                "Wave 29 key {key:?} (slot {slot}) must be verified"
            );
        }
        assert!(
            st.bcm_verified
                [vehicle_setting_key_slot(VehicleSettingKey::DistanceUnitMiles).unwrap()]
        );
        assert!(
            st.bcm_verified
                [vehicle_setting_key_slot(VehicleSettingKey::TempUnitFahrenheit).unwrap()]
        );
        assert!(
            st.bcm_verified[vehicle_setting_key_slot(VehicleSettingKey::HudCalibration).unwrap()]
        );
        assert!(st.bcm_verified[vehicle_setting_key_slot(VehicleSettingKey::AfsEnabled).unwrap()]);
    }

    #[test]
    fn wave29_hello_respects_live_tx_false_kill_switches_despite_nonzero_masks() {
        use greenlight_kodo::state::{
            AUDIO_EQ_UI_ORDER, KodoVehicleState, VEHICLE_BCM_UI_ORDER, audio_eq_param_slot,
            vehicle_setting_key_slot,
        };
        use mzd_protocol::{
            AudioEqDescriptor, CapabilitySupport, GuestStorageBacking, GuestStorageInfo,
            VehicleRegion, VehicleSettingDescriptor,
        };

        let all_eq_mask = AUDIO_EQ_UI_ORDER
            .iter()
            .fold(0u32, |acc, &p| acc | p.mask_bit());
        let all_bcm_mask = VEHICLE_BCM_UI_ORDER
            .iter()
            .fold(0u32, |acc, &k| acc | k.mask_bit());

        // 1. When descriptors are populated with `live_tx: false` (`MZD_EQ_LIVE_TX=0`,
        //    `MZD_BCM_LIVE_TX=0`, `MZD_HUD_LIVE_TX=0`), non-zero `verified_*_mask` MUST NOT
        //    re-enable them!
        let hello_disabled = HalHello {
            board_id: "mazda-gen1-imx6q".into(),
            display: [800, 480],
            has_backup_camera: true,
            has_carplay: true,
            has_tuner: true,
            has_hud: true,
            hud_support: CapabilitySupport::Verified,
            hud_live_tx_enabled: false,
            bose_amp: true,
            max_volume: 63,
            region: VehicleRegion::NorthAmerica,
            boot1_bytes: 0,
            verified_eq_mask: all_eq_mask,
            verified_bcm_mask: all_bcm_mask,
            audio_eq: AUDIO_EQ_UI_ORDER
                .iter()
                .map(|&p| AudioEqDescriptor {
                    param: p,
                    support: CapabilitySupport::Verified,
                    min: -6,
                    max: 6,
                    default: 0,
                    live_tx: false,
                })
                .collect(),
            vehicle_settings: VEHICLE_BCM_UI_ORDER
                .iter()
                .map(|&k| VehicleSettingDescriptor {
                    key_id: k,
                    key: k.as_str().to_string(),
                    support: CapabilitySupport::Verified,
                    value_kind: u8::from(!k.is_bool()),
                    live_tx: false,
                })
                .collect(),
            guest_storage: GuestStorageInfo {
                path: "/var/lib/mzd/guest/greenlight".into(),
                backing: GuestStorageBacking::Memory,
                quota_bytes: 0,
            },
        };
        let st_off = mzd_hello_to_kodo_vehicle_state(&hello_disabled, &KodoVehicleState::default());
        assert!(!st_off.hud_verified);
        assert!(
            st_off.eq_verified.iter().all(|&v| !v),
            "MZD_EQ_LIVE_TX=0 must keep all eq_verified=false despite non-zero verified_eq_mask"
        );
        assert!(
            st_off.bcm_verified.iter().all(|&v| !v),
            "MZD_BCM_LIVE_TX=0 must keep all bcm_verified=false despite non-zero verified_bcm_mask"
        );

        // 2. Legacy mask-only Hello (empty descriptor vectors) still falls back cleanly to masks.
        let hello_legacy = HalHello {
            audio_eq: Vec::new(),
            vehicle_settings: Vec::new(),
            ..hello_disabled
        };
        let st_legacy =
            mzd_hello_to_kodo_vehicle_state(&hello_legacy, &KodoVehicleState::default());
        for &p in &AUDIO_EQ_UI_ORDER {
            assert!(st_legacy.eq_verified[audio_eq_param_slot(p)]);
        }
        for &k in &VEHICLE_BCM_UI_ORDER {
            assert!(st_legacy.bcm_verified[vehicle_setting_key_slot(k).unwrap()]);
        }
    }
}
