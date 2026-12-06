//! Adapter #3 (`docs/wireless-android-auto.md` §7): Non-Blocking TCP `:5277` Event Loop,
//! Pre-TLS Wall-Clock Gate, `VpuStreamVideoSink` (`/run/greenlight/vpu-stream.sock`), and
//! Bounded ALSA `AlsaAaAudioSink`.
//!
//! Enforces every Mazda Gen-1 embedded transport & safety invariant:
//! - `configure_aap_tcp_stream` (`TCP_NODELAY=1`, `SO_RCVBUF=256 KiB`) + `SIGPIPE` suppression.
//! - Pre-TLS wall-clock sanity gate (`>= 2020-01-01`) rejecting unsynced clocks before TLS.
//! - One-shot `flush_tcp_quickack_oneshot` immediately after every positive `recv()`.
//! - Bounded TX buffer (`<= MAX_TX_QUEUE_BYTES`), 5 s write-stall timeout, and 3 s / 10 s
//!   AAP keepalive ping/pong drop detection so abrupt Wi-Fi drops never wedge the thread.
//! - Preemption-safe non-blocking control mailbox (`AaWorkerMailbox`) from supervisor -> worker.
//! - `VpuStreamVideoSink` wrapping `VpuPipeVideoSink` over `NoSigpipeUnixStream` so a missing
//!   or restarting `greenlight-vpu` daemon never kills or stalls `greenlightd`.

use greenlight_aa::channels::{CH_AUDIO_GUIDANCE, CH_AUDIO_MEDIA, CH_AUDIO_SYSTEM};
use greenlight_aa::session::{MAX_PENDING_HAL_CMDS, MAX_TX_QUEUE_BYTES};
use greenlight_aa::tcp_tuning::{
    check_system_clock_for_tls, configure_aap_tcp_stream, flush_tcp_quickack_oneshot,
    is_tls_clock_valid,
};
use greenlight_aa::{
    AaSession, AapCipher, AudioSink, H264NalInfo, HeadUnitProfile, ManagedProjectionProvider,
    ProjectionFocusMode, VideoFocusMode, VideoSink, VpuPipeVideoSink,
};
use greenlight_hal::{CarCommand, InputEvent, ProjectionProvider, VehicleEvent};
use std::collections::{BTreeMap, VecDeque};
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::os::unix::io::AsRawFd;
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Default pre-warmed CODA960 VPU Unix stream socket served by `greenlight-vpu --daemon`.
pub const DEFAULT_VPU_STREAM_SOCK: &str = "/run/greenlight/vpu-stream.sock";
/// Maximum queued supervisor -> AA worker control commands.
pub const MAX_AA_CTRL_CMDS: usize = 64;
/// Maximum single PCM chunk written to an ALSA audio sink (`64 KiB`).
const MAX_AUDIO_PCM_WRITE_BYTES: usize = 64 * 1024;
/// Maximum cached SPS/PPS codec config re-injected on VPU reconnect (`4 KiB`).
const MAX_CACHED_SPS_PPS_BYTES: usize = 4096;
/// Socket write timeout for `/run/greenlight/vpu-stream.sock` (`25 ms`).
const VPU_WRITE_TIMEOUT: Duration = Duration::from_millis(25);
/// TCP TX stall timeout before dropping a wedged Wi-Fi peer (`5 s`).
const TCP_TX_STALL_TIMEOUT: Duration = Duration::from_secs(5);
/// Maximum RX `read()` iterations per poll tick so a full-rate TCP flood never starves
/// supervisor FMVSS 111 Reverse / focus-swap mailbox commands.
const MAX_RX_CHUNKS_PER_TICK: usize = 8;
/// Default pre-Running handshake timeout (`15 s`) so a stalled pre-TLS peer cannot DoS `:5277`.
pub const AAP_HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(15);
/// Interval between AAP `CTRL_PING_REQUEST` keepalive probes (`3 s`).
pub const AAP_KEEPALIVE_INTERVAL_MS: u64 = 3_000;
/// Unanswered keepalive timeout before disconnecting a silent peer (`10 s`).
pub const AAP_KEEPALIVE_TIMEOUT_MS: u64 = 10_000;
/// Default per-channel `aplay` spawn cooldown after a launch/pipe failure (`500 ms`, P1-3).
pub const DEFAULT_ALSA_SPAWN_BACKOFF: Duration = Duration::from_millis(500);

/// Configurable timing bounds for the TCP `:5277` AAP session loop.
#[derive(Debug, Clone, Copy)]
pub struct AaTcpTimeouts {
    pub handshake_timeout: Duration,
    pub keepalive_interval_ms: u64,
    pub keepalive_timeout_ms: u64,
    pub tx_stall_timeout: Duration,
}

impl Default for AaTcpTimeouts {
    fn default() -> Self {
        Self {
            handshake_timeout: AAP_HANDSHAKE_TIMEOUT,
            keepalive_interval_ms: AAP_KEEPALIVE_INTERVAL_MS,
            keepalive_timeout_ms: AAP_KEEPALIVE_TIMEOUT_MS,
            tx_stall_timeout: TCP_TX_STALL_TIMEOUT,
        }
    }
}

/// Suppress `SIGPIPE` on a Unix/TCP stream socket (`SO_NOSIGPIPE` on macOS; Linux uses `MSG_NOSIGNAL`).
fn configure_no_sigpipe(fd: libc::c_int) {
    #[cfg(target_os = "macos")]
    unsafe {
        let one: libc::c_int = 1;
        let _ = libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_NOSIGPIPE,
            &one as *const libc::c_int as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
    }
    #[cfg(not(target_os = "macos"))]
    let _ = fd;
}

/// Non-blocking `send()` that never raises `SIGPIPE` on Linux (`MSG_NOSIGNAL`) or macOS (`SO_NOSIGPIPE`).
fn send_nosigpipe(fd: libc::c_int, buf: &[u8]) -> io::Result<usize> {
    if buf.is_empty() {
        return Ok(0);
    }
    #[cfg(target_os = "linux")]
    let flags = libc::MSG_NOSIGNAL | libc::MSG_DONTWAIT;
    #[cfg(not(target_os = "linux"))]
    let flags = libc::MSG_DONTWAIT;

    let rc = unsafe { libc::send(fd, buf.as_ptr() as *const libc::c_void, buf.len(), flags) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(rc as usize)
    }
}

/// Wrapper around `UnixStream` whose `Write` implementation uses `MSG_NOSIGNAL` on Linux
/// (and `SO_NOSIGPIPE` on macOS) so a restarting `greenlight-vpu` can never deliver `SIGPIPE`.
struct NoSigpipeUnixStream(UnixStream);

impl NoSigpipeUnixStream {
    fn connect_timed(path: &Path, write_timeout: Duration) -> io::Result<Self> {
        let stream = UnixStream::connect(path)?;
        configure_no_sigpipe(stream.as_raw_fd());
        let _ = stream.set_write_timeout(Some(write_timeout));
        Ok(Self(stream))
    }
}

impl Write for NoSigpipeUnixStream {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        #[cfg(target_os = "linux")]
        {
            let rc = unsafe {
                libc::send(
                    self.0.as_raw_fd(),
                    buf.as_ptr() as *const libc::c_void,
                    buf.len(),
                    libc::MSG_NOSIGNAL,
                )
            };
            if rc < 0 {
                Err(io::Error::last_os_error())
            } else {
                Ok(rc as usize)
            }
        }
        #[cfg(not(target_os = "linux"))]
        {
            self.0.write(buf)
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

/// Production `VideoSink` feeding `greenlight-vpu --daemon` (`/run/greenlight/vpu-stream.sock`)
/// via `greenlight_aa::VpuPipeVideoSink` (`[u32_le len][Annex-B NAL]`).
///
/// - Lazily connects ONLY while `focus == VideoFocusMode::Projected`.
/// - Immediately releases the Unix socket on `Native` / `NativeTransient` / `on_stream_stopped`
///   so CarPlay can take CODA960 cleanly with zero contention.
/// - Re-injects cached SPS/PPS automatically if `greenlight-vpu` restarts mid-session.
pub struct VpuStreamVideoSink {
    sock_path: PathBuf,
    focus: VideoFocusMode,
    pipe: Option<VpuPipeVideoSink<NoSigpipeUnixStream>>,
    cached_sps_pps: Vec<u8>,
    last_connect_attempt: Option<Instant>,
    frames_forwarded: u64,
    reconnects: u64,
}

impl VpuStreamVideoSink {
    pub fn new(sock_path: impl Into<PathBuf>) -> Self {
        Self {
            sock_path: sock_path.into(),
            focus: VideoFocusMode::Native,
            pipe: None,
            cached_sps_pps: Vec::new(),
            last_connect_attempt: None,
            frames_forwarded: 0,
            reconnects: 0,
        }
    }

    #[cfg(test)]
    pub fn frames_forwarded(&self) -> u64 {
        self.frames_forwarded
    }

    #[cfg(test)]
    pub fn reconnects(&self) -> u64 {
        self.reconnects
    }

    #[cfg(test)]
    pub fn is_connected(&self) -> bool {
        self.pipe.is_some()
    }

    fn ensure_connected(&mut self) -> bool {
        if self.pipe.is_some() {
            return true;
        }
        // Rate-limit reconnect attempts when `greenlight-vpu` is absent/restarting (100 ms).
        if let Some(t0) = self.last_connect_attempt
            && t0.elapsed() < Duration::from_millis(100)
        {
            return false;
        }
        self.last_connect_attempt = Some(Instant::now());
        match NoSigpipeUnixStream::connect_timed(&self.sock_path, VPU_WRITE_TIMEOUT) {
            Ok(stream) => {
                let mut sink = VpuPipeVideoSink::new(stream);
                if !self.cached_sps_pps.is_empty()
                    && sink.on_codec_config(&self.cached_sps_pps).is_err()
                {
                    return false;
                }
                self.pipe = Some(sink);
                self.reconnects = self.reconnects.saturating_add(1);
                true
            }
            Err(_) => false,
        }
    }
}

impl VideoSink for VpuStreamVideoSink {
    fn on_codec_config(&mut self, sps_pps: &[u8]) -> io::Result<()> {
        if !sps_pps.is_empty() && sps_pps.len() <= MAX_CACHED_SPS_PPS_BYTES {
            self.cached_sps_pps.clear();
            self.cached_sps_pps.extend_from_slice(sps_pps);
        }
        if self.focus != VideoFocusMode::Projected {
            return Ok(());
        }
        let was_connected = self.pipe.is_some();
        if !self.ensure_connected() {
            return Ok(());
        }
        // If `ensure_connected` just reconnected, it already wrote `cached_sps_pps`.
        if was_connected
            && let Some(pipe) = self.pipe.as_mut()
            && pipe.on_codec_config(sps_pps).is_err()
        {
            self.pipe = None;
        }
        Ok(())
    }

    fn on_video_frame(
        &mut self,
        timestamp_us: Option<u64>,
        annex_b: &[u8],
        nal: H264NalInfo,
    ) -> io::Result<()> {
        if self.focus != VideoFocusMode::Projected || annex_b.is_empty() {
            return Ok(());
        }
        if !self.ensure_connected() {
            return Ok(());
        }
        if let Some(pipe) = self.pipe.as_mut() {
            match pipe.on_video_frame(timestamp_us, annex_b, nal) {
                Ok(()) => {
                    self.frames_forwarded = self.frames_forwarded.saturating_add(1);
                }
                Err(_) => {
                    // Drop broken VPU socket cleanly; next frame will reconnect & re-inject SPS/PPS.
                    self.pipe = None;
                }
            }
        }
        Ok(())
    }

    fn on_focus_changed(&mut self, focus: VideoFocusMode) {
        self.focus = focus;
        if focus != VideoFocusMode::Projected {
            self.pipe = None;
        }
    }

    fn on_stream_stopped(&mut self) {
        self.pipe = None;
        self.cached_sps_pps.clear();
    }
}

/// Validate an ALSA device name (printable non-control ASCII, no leading `-`, `<= 64 B`).
pub fn is_valid_alsa_device(dev: &str) -> bool {
    !dev.is_empty()
        && dev.len() <= 64
        && !dev.starts_with('-')
        && dev
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b':' | b',' | b'.' | b'_' | b'-'))
}

/// Bounded ALSA `aplay` audio sink for Android Auto Media (48 kHz stereo), Guidance (16 kHz mono),
/// and System (16 kHz mono) streams.
///
/// Releases `aplay` child processes immediately on `on_audio_stop()` and `Drop` (kill + wait)
/// so ALSA `hw:0,0` is never held across CarPlay/FM/USB switches or disconnects, and enforces
/// a per-channel spawn cooldown (`DEFAULT_ALSA_SPAWN_BACKOFF`, P1-3) so a busy/failing ALSA
/// device cannot trigger a 50 fork+exec/sec storm inside `gl-aa-tcp`.
pub struct AlsaAaAudioSink {
    device: String,
    aplay_bin: PathBuf,
    spawn_backoff: Duration,
    pipes: BTreeMap<u8, Child>,
    backoff_until: BTreeMap<u8, Instant>,
    #[cfg(test)]
    spawn_attempts: u64,
}

impl AlsaAaAudioSink {
    pub fn new(device: impl Into<String>) -> Self {
        Self::with_binary_and_backoff(device, "/usr/bin/aplay", DEFAULT_ALSA_SPAWN_BACKOFF)
    }

    pub fn with_binary_and_backoff(
        device: impl Into<String>,
        aplay_bin: impl Into<PathBuf>,
        spawn_backoff: Duration,
    ) -> Self {
        let dev = device.into();
        let safe_dev = if is_valid_alsa_device(&dev) {
            dev
        } else {
            "plughw:0,0".to_string()
        };
        Self {
            device: safe_dev,
            aplay_bin: aplay_bin.into(),
            spawn_backoff,
            pipes: BTreeMap::new(),
            backoff_until: BTreeMap::new(),
            #[cfg(test)]
            spawn_attempts: 0,
        }
    }

    #[cfg(test)]
    pub fn spawn_attempts(&self) -> u64 {
        self.spawn_attempts
    }

    fn channel_format(channel: u8) -> Option<(&'static str, &'static str)> {
        match channel {
            CH_AUDIO_MEDIA => Some(("48000", "2")),
            CH_AUDIO_GUIDANCE | CH_AUDIO_SYSTEM => Some(("16000", "1")),
            _ => None,
        }
    }

    fn stop_channel(&mut self, channel: u8) {
        if let Some(mut child) = self.pipes.remove(&channel) {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    fn mark_channel_failed(&mut self, channel: u8) {
        self.stop_channel(channel);
        self.backoff_until
            .insert(channel, Instant::now() + self.spawn_backoff);
    }

    pub fn stop_all(&mut self) {
        let keys: Vec<u8> = self.pipes.keys().copied().collect();
        for ch in keys {
            self.stop_channel(ch);
        }
        self.backoff_until.clear();
    }

    fn ensure_pipe(&mut self, channel: u8) -> Option<&mut Child> {
        let existing_exited = self
            .pipes
            .get_mut(&channel)
            .map(|child| !matches!(child.try_wait(), Ok(None)));
        match existing_exited {
            Some(false) => return self.pipes.get_mut(&channel),
            Some(true) => {
                self.mark_channel_failed(channel);
                return None;
            }
            None => {}
        }
        if let Some(until) = self.backoff_until.get(&channel)
            && Instant::now() < *until
        {
            return None;
        }
        let (rate, chans) = Self::channel_format(channel)?;
        if !self.aplay_bin.is_file() {
            self.backoff_until
                .insert(channel, Instant::now() + self.spawn_backoff);
            return None;
        }
        #[cfg(test)]
        {
            self.spawn_attempts = self.spawn_attempts.saturating_add(1);
        }
        let child = match Command::new(&self.aplay_bin)
            .args([
                "-q",
                "-D",
                &self.device,
                "-t",
                "raw",
                "-f",
                "S16_LE",
                "-r",
                rate,
                "-c",
                chans,
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
        {
            Ok(c) => c,
            Err(_) => {
                self.backoff_until
                    .insert(channel, Instant::now() + self.spawn_backoff);
                return None;
            }
        };
        // Set `O_NONBLOCK` on child stdin pipe so a stalled ALSA device can never block
        // `gl-aa-tcp` from processing FMVSS 111 Reverse or focus-swap commands.
        if let Some(ref stdin) = child.stdin {
            let fd = stdin.as_raw_fd();
            unsafe {
                let flags = libc::fcntl(fd, libc::F_GETFL);
                if flags >= 0 {
                    let _ = libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
                }
            }
        }
        self.pipes.insert(channel, child);
        self.pipes.get_mut(&channel)
    }
}

impl AudioSink for AlsaAaAudioSink {
    fn on_audio_setup(&mut self, channel: u8) {
        self.stop_channel(channel);
        self.backoff_until.remove(&channel);
    }

    fn on_audio_start(&mut self, channel: u8, _session_id: i32) {
        self.backoff_until.remove(&channel);
        let _ = self.ensure_pipe(channel);
    }

    fn on_audio_pcm(&mut self, channel: u8, _timestamp_us: Option<u64>, pcm: &[u8]) {
        if pcm.is_empty() || pcm.len() > MAX_AUDIO_PCM_WRITE_BYTES {
            return;
        }
        let frame_align = if channel == CH_AUDIO_MEDIA { 4 } else { 2 };
        let write_failed = if let Some(child) = self.ensure_pipe(channel) {
            match child.stdin.as_mut() {
                Some(stdin) => match stdin.write(pcm) {
                    Ok(0) => true,
                    Ok(n) => n % frame_align != 0,
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                        ) =>
                    {
                        false
                    }
                    Err(_) => true,
                },
                None => true,
            }
        } else {
            false
        };
        if write_failed {
            self.mark_channel_failed(channel);
        }
    }

    fn on_audio_stop(&mut self, channel: u8) {
        self.stop_channel(channel);
    }
}

impl Drop for AlsaAaAudioSink {
    fn drop(&mut self) {
        self.stop_all();
    }
}

/// Control commands sent non-blockingly from the supervisor thread to the AA TCP worker.
#[derive(Debug, Clone)]
pub enum AaWorkerCmd {
    SetFocusMode(ProjectionFocusMode),
    ReleaseHeldInputs,
    RouteInput(InputEvent),
    VehicleEvent(VehicleEvent),
    Disconnect,
}

impl AaWorkerCmd {
    fn is_protected(&self) -> bool {
        matches!(
            self,
            Self::SetFocusMode(_) | Self::ReleaseHeldInputs | Self::Disconnect
        )
    }
}

/// Bounded preemption-safe mailbox from the 60 Hz supervisor thread to `gl-aa-tcp`.
#[derive(Debug, Default)]
pub struct AaWorkerMailbox {
    queue: VecDeque<AaWorkerCmd>,
}

impl AaWorkerMailbox {
    pub fn push(&mut self, cmd: AaWorkerCmd) {
        if matches!(cmd, AaWorkerCmd::Disconnect) {
            self.queue.clear();
            self.queue.push_back(cmd);
            return;
        }
        if let AaWorkerCmd::SetFocusMode(mode) = cmd {
            // Coalesce stale focus-mode transitions while preserving ReleaseHeldInputs;
            // purge stale queued input events whenever leaving Active foreground focus.
            self.queue.retain(|p| {
                !matches!(p, AaWorkerCmd::SetFocusMode(_))
                    && (mode == ProjectionFocusMode::Active
                        || !matches!(p, AaWorkerCmd::RouteInput(_)))
            });
            if self.queue.len() >= MAX_AA_CTRL_CMDS {
                if let Some(pos) = self.queue.iter().position(|p| !p.is_protected()) {
                    self.queue.remove(pos);
                } else {
                    self.queue.pop_front();
                }
            }
            self.queue.push_back(AaWorkerCmd::SetFocusMode(mode));
            return;
        }
        if self.queue.len() >= MAX_AA_CTRL_CMDS {
            // Evict only the oldest non-protected command (Input/Vehicle), preserving safety cmds.
            if let Some(pos) = self.queue.iter().position(|p| !p.is_protected()) {
                self.queue.remove(pos);
            } else {
                return;
            }
        }
        self.queue.push_back(cmd);
    }

    pub fn drain_all(&mut self) -> Vec<AaWorkerCmd> {
        self.queue.drain(..).collect()
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.queue.len()
    }
}

/// Shared state connecting `AaProjectionProxy` (supervisor thread) to the `gl-aa-tcp` worker.
pub struct AaWorkerShared {
    pub connected: AtomicBool,
    pub clock_rejected: AtomicBool,
    pub mailbox: Mutex<AaWorkerMailbox>,
    pub hal_outbox: Mutex<VecDeque<CarCommand>>,
    pub shutdown: Arc<AtomicBool>,
}

impl AaWorkerShared {
    pub fn new(shutdown: Arc<AtomicBool>) -> Self {
        Self {
            connected: AtomicBool::new(false),
            clock_rejected: AtomicBool::new(false),
            mailbox: Mutex::new(AaWorkerMailbox::default()),
            hal_outbox: Mutex::new(VecDeque::with_capacity(16)),
            shutdown,
        }
    }

    pub fn send_cmd(&self, cmd: AaWorkerCmd) {
        if let Ok(mut mb) = self.mailbox.lock() {
            mb.push(cmd);
        }
    }

    pub fn push_hal_cmds(&self, cmds: Vec<CarCommand>) {
        if cmds.is_empty() {
            return;
        }
        if let Ok(mut out) = self.hal_outbox.lock() {
            for cmd in cmds {
                if out.len() >= MAX_PENDING_HAL_CMDS {
                    out.pop_front();
                }
                out.push_back(cmd);
            }
        }
    }

    pub fn drain_hal_cmds(&self) -> Vec<CarCommand> {
        if let Ok(mut out) = self.hal_outbox.lock() {
            out.drain(..).collect()
        } else {
            Vec::new()
        }
    }
}

/// Injectable Unix-seconds wall clock provider (defaults to system wall clock `>= 2020-01-01`).
pub type WallClockFn = Arc<dyn Fn() -> Result<u64, String> + Send + Sync>;

pub fn system_wall_clock_fn() -> WallClockFn {
    Arc::new(check_system_clock_for_tls)
}

fn push_tx_bounded(tx_buf: &mut VecDeque<u8>, bytes: Vec<u8>) -> Result<(), String> {
    if tx_buf.len().saturating_add(bytes.len()) > MAX_TX_QUEUE_BYTES {
        return Err(format!(
            "TCP TX buffer overflow ({} + {} > {MAX_TX_QUEUE_BYTES})",
            tx_buf.len(),
            bytes.len()
        ));
    }
    tx_buf.extend(bytes);
    Ok(())
}

fn flush_tx_nonblocking(fd: libc::c_int, tx_buf: &mut VecDeque<u8>) -> io::Result<usize> {
    let mut total = 0usize;
    while !tx_buf.is_empty() {
        let (front, _) = tx_buf.as_slices();
        if front.is_empty() {
            tx_buf.make_contiguous();
            continue;
        }
        match send_nosigpipe(fd, front) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "TCP peer closed during write",
                ));
            }
            Ok(n) => {
                tx_buf.drain(..n);
                total = total.saturating_add(n);
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                break;
            }
            Err(e) => return Err(e),
        }
    }
    Ok(total)
}

/// Run the non-blocking TCP `:5277` Wireless Android Auto server loop with production timeouts
/// (`15 s` pre-Running handshake deadline, `3 s` ping interval, `10 s` keepalive timeout, `5 s` TX stall).
pub fn run_aa_tcp_server<C, V, A>(
    listener: TcpListener,
    profile: HeadUnitProfile,
    cipher: C,
    video_sink: V,
    audio_sink: A,
    clock_fn: WallClockFn,
    shared: Arc<AaWorkerShared>,
) -> io::Result<()>
where
    C: AapCipher,
    V: VideoSink,
    A: AudioSink,
{
    run_aa_tcp_server_with_timeouts(
        listener,
        profile,
        cipher,
        video_sink,
        audio_sink,
        clock_fn,
        shared,
        AaTcpTimeouts::default(),
    )
}

/// Run the non-blocking TCP `:5277` Wireless Android Auto server loop with explicit `timeouts`.
#[allow(clippy::too_many_arguments)]
pub fn run_aa_tcp_server_with_timeouts<C, V, A>(
    listener: TcpListener,
    profile: HeadUnitProfile,
    cipher: C,
    video_sink: V,
    audio_sink: A,
    clock_fn: WallClockFn,
    shared: Arc<AaWorkerShared>,
    timeouts: AaTcpTimeouts,
) -> io::Result<()>
where
    C: AapCipher,
    V: VideoSink,
    A: AudioSink,
{
    listener.set_nonblocking(true)?;
    let mut session = AaSession::new(profile, cipher, video_sink, audio_sink);
    let mut current_focus = ProjectionFocusMode::BackgroundWarm;
    let boot_t = Instant::now();

    while !shared.shutdown.load(Ordering::Acquire) {
        // Apply any queued focus mode changes even while disconnected so newly connected
        // sessions inherit the exact supervisor focus state (e.g. ReverseTransient/Active).
        if let Ok(mut mb) = shared.mailbox.lock() {
            for cmd in mb.drain_all() {
                if let AaWorkerCmd::SetFocusMode(mode) = cmd {
                    current_focus = mode;
                    let _ = session.set_focus_mode(mode);
                }
            }
        }

        // Poll listener with 100 ms timeout so shutdown & focus updates are responsive.
        let mut pfd = libc::pollfd {
            fd: listener.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        let pr = unsafe { libc::poll(&mut pfd, 1, 100) };
        if pr <= 0 || (pfd.revents & libc::POLLIN) == 0 {
            continue;
        }

        let (stream, peer_addr) = match listener.accept() {
            Ok(pair) => pair,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => {
                eprintln!("GREENLIGHT_AA_TCP_ACCEPT_ERR: {e}");
                std::thread::sleep(Duration::from_millis(50));
                continue;
            }
        };

        if let Err(e) = configure_aap_tcp_stream(&stream) {
            eprintln!("GREENLIGHT_AA_TCP_TUNE_ERR: peer={peer_addr} {e}");
            continue;
        }
        if let Err(e) = stream.set_nonblocking(true) {
            eprintln!("GREENLIGHT_AA_TCP_NONBLOCK_ERR: peer={peer_addr} {e}");
            continue;
        }
        configure_no_sigpipe(stream.as_raw_fd());

        // Pre-TLS wall-clock sanity gate (>= 2020-01-01): fail closed before starting TLS!
        let unix_secs = match (clock_fn)() {
            Ok(ts) if is_tls_clock_valid(ts) => {
                shared.clock_rejected.store(false, Ordering::Release);
                ts
            }
            Ok(ts) => {
                shared.clock_rejected.store(true, Ordering::Release);
                eprintln!(
                    "GREENLIGHT_AA_CLOCK_UNSYNCED: peer={peer_addr} unix_secs={ts} (< 2020-01-01); rejecting before TLS"
                );
                continue;
            }
            Err(msg) => {
                shared.clock_rejected.store(true, Ordering::Release);
                eprintln!("GREENLIGHT_AA_CLOCK_UNSYNCED: peer={peer_addr} {msg}");
                continue;
            }
        };

        println!("GREENLIGHT_AA_TCP_CONNECTED: peer={peer_addr}");
        let _ = session.set_focus_mode(current_focus);
        if let Err(e) = session.on_tcp_connected(unix_secs) {
            eprintln!("GREENLIGHT_AA_HANDSHAKE_INIT_ERR: {e}");
            continue;
        }

        drive_active_tcp_session(
            stream,
            &mut session,
            &mut current_focus,
            &shared,
            boot_t,
            timeouts,
        );

        let _ = session.on_tcp_disconnected();
        shared.connected.store(false, Ordering::Release);
        shared.push_hal_cmds(session.drain_hal_commands());
        println!("GREENLIGHT_AA_TCP_DISCONNECTED: peer={peer_addr}");
    }

    Ok(())
}

fn drive_active_tcp_session<C, V, A>(
    mut stream: TcpStream,
    session: &mut AaSession<C, V, A>,
    current_focus: &mut ProjectionFocusMode,
    shared: &Arc<AaWorkerShared>,
    boot_t: Instant,
    timeouts: AaTcpTimeouts,
) where
    C: AapCipher,
    V: VideoSink,
    A: AudioSink,
{
    let fd = stream.as_raw_fd();
    let mut tx_buf: VecDeque<u8> = VecDeque::with_capacity(8192);
    let mut rx_chunk = [0u8; 16 * 1024];
    let conn_started = Instant::now();
    let mut tx_stall_since: Option<Instant> = None;
    let mut last_ping_probe_ms: u64 = boot_t.elapsed().as_millis() as u64;

    if push_tx_bounded(&mut tx_buf, session.take_tx_bytes()).is_err() {
        return;
    }

    while !shared.shutdown.load(Ordering::Acquire) {
        // 1. Drain supervisor control commands first (<= 15 ms responsiveness for swaps/Reverse).
        let pending_cmds = if let Ok(mut mb) = shared.mailbox.lock() {
            mb.drain_all()
        } else {
            Vec::new()
        };
        for cmd in pending_cmds {
            match cmd {
                AaWorkerCmd::SetFocusMode(mode) => {
                    *current_focus = mode;
                    if session.set_focus_mode(mode).is_err() {
                        return;
                    }
                }
                AaWorkerCmd::ReleaseHeldInputs => {
                    let _ = session.release_held_inputs();
                }
                AaWorkerCmd::RouteInput(ev) => {
                    if *current_focus == ProjectionFocusMode::Active {
                        let _ = session.handle_input(&ev);
                    }
                }
                AaWorkerCmd::VehicleEvent(ev) => {
                    let _ = session.on_vehicle_event(&ev);
                }
                AaWorkerCmd::Disconnect => {
                    return;
                }
            }
        }
        if push_tx_bounded(&mut tx_buf, session.take_tx_bytes()).is_err() {
            return;
        }
        shared.push_hal_cmds(session.drain_hal_commands());

        // 2. Opportunistic non-blocking TX flush.
        if !tx_buf.is_empty() {
            match flush_tx_nonblocking(fd, &mut tx_buf) {
                Ok(n) if n > 0 => {
                    tx_stall_since = if tx_buf.is_empty() {
                        None
                    } else {
                        Some(Instant::now())
                    };
                }
                Ok(_) => {
                    let stall = tx_stall_since.get_or_insert_with(Instant::now);
                    if stall.elapsed() >= timeouts.tx_stall_timeout {
                        eprintln!("GREENLIGHT_AA_TCP_TX_STALL: dropping wedged peer");
                        return;
                    }
                }
                Err(e) => {
                    eprintln!("GREENLIGHT_AA_TCP_TX_ERR: {e}");
                    return;
                }
            }
        } else {
            tx_stall_since = None;
        }

        // 3. Enforce pre-Running handshake deadline (P1-1) & Running keepalive timeout.
        let now_ms = boot_t.elapsed().as_millis() as u64;
        if !session.is_running() {
            if conn_started.elapsed() >= timeouts.handshake_timeout {
                eprintln!(
                    "GREENLIGHT_AA_HANDSHAKE_TIMEOUT: peer did not reach Running within {} ms",
                    timeouts.handshake_timeout.as_millis()
                );
                return;
            }
        } else {
            if session.is_keepalive_timed_out(now_ms, timeouts.keepalive_timeout_ms) {
                eprintln!(
                    "GREENLIGHT_AA_KEEPALIVE_TIMEOUT: peer silent > {} ms",
                    timeouts.keepalive_timeout_ms
                );
                return;
            }
            if now_ms.saturating_sub(last_ping_probe_ms) >= timeouts.keepalive_interval_ms {
                last_ping_probe_ms = now_ms;
                if session.send_ping(now_ms).is_err()
                    || push_tx_bounded(&mut tx_buf, session.take_tx_bytes()).is_err()
                {
                    return;
                }
            }
        }

        // 4. Non-blocking poll (15 ms tick).
        let events = if tx_buf.is_empty() {
            libc::POLLIN
        } else {
            libc::POLLIN | libc::POLLOUT
        };
        let mut pfd = libc::pollfd {
            fd,
            events,
            revents: 0,
        };
        let pr = unsafe { libc::poll(&mut pfd, 1, 15) };
        if pr < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return;
        }
        if pr == 0 {
            continue;
        }
        if (pfd.revents & (libc::POLLERR | libc::POLLNVAL)) != 0 {
            return;
        }
        if (pfd.revents & libc::POLLIN) != 0 {
            for _ in 0..MAX_RX_CHUNKS_PER_TICK {
                match stream.read(&mut rx_chunk) {
                    Ok(0) => return,
                    Ok(n) => {
                        flush_tcp_quickack_oneshot(&stream);
                        match session.feed_tcp(&rx_chunk[..n]) {
                            Ok(_evts) => {
                                shared.connected.store(session.is_running(), Ordering::Release);
                                shared.push_hal_cmds(session.drain_hal_commands());
                                if push_tx_bounded(&mut tx_buf, session.take_tx_bytes()).is_err() {
                                    return;
                                }
                                if session.state() == greenlight_aa::AaSessionState::Disconnected {
                                    // Flush final ByeByeResponse best-effort before closing.
                                    let _ = flush_tx_nonblocking(fd, &mut tx_buf);
                                    return;
                                }
                            }
                            Err(e) => {
                                eprintln!("GREENLIGHT_AA_PROTO_ERR: {e}");
                                return;
                            }
                        }
                    }
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) => {
                        eprintln!("GREENLIGHT_AA_TCP_RX_ERR: {e}");
                        return;
                    }
                }
            }
        }
        if (pfd.revents & libc::POLLHUP) != 0 && tx_buf.is_empty() {
            return;
        }
    }
}
