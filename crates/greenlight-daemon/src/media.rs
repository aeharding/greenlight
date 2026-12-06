//! Native USB Audio Library, Metadata Cache & Real-Time Silk-Wave RMS Player (`#20`, `#35`).
//!
//! Replaces the legacy `aplay <path>` stub with `crates/greenlight-media`:
//! - Zero-brick removable USB scanner (`UsbMountWatcher` + `scan_mount_root`, strictly rejecting
//!   internal CMU flash `/dev/mmcblk*`, `/dev/mtd*`, `/dev/ubi*`, enforcing `O_NOFOLLOW`,
//!   distinct mount boundary, and bounded WAV/FLAC/ID3v2 metadata reads).
//! - Non-blocking background pump thread (`gl-usb-media`) driving `PlaybackController`
//!   (streaming 48 kHz stereo PCM, zero-alloc resampling, software-only Q15 polite ducking,
//!   real-time `SilkRmsAnalyzer` -> Kodo `ExternalAudioRms`, and leak-free `yield_to_projection`
//!   for CarPlay / Android Auto).
//! - Lock-free 60 Hz compositor telemetry (`poll()`, `live_rms()`, `is_playing()`) with zero
//!   disk I/O, zero mutex blocking, and zero heap allocations on the render thread.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use greenlight_hal::CarCommand;
use greenlight_kodo::state::{UsbDriveState, UsbTrack};
use greenlight_media::metadata::{parse_metadata_from_reader, AudioFormat, TrackMetadata};
use greenlight_media::pcm::PcmSourceFactory;
use greenlight_media::player::{
    MediaFocusState, MediaLibrary, PlaybackController, PlaybackState, PumpOutcome,
    MAX_HAL_COMMAND_QUEUE,
};
use greenlight_media::scanner::{
    open_audio_file_within_config, scan_mount_root, ScannerConfig,
};
#[cfg(target_os = "linux")]
use greenlight_media::scanner::UsbMountWatcher;
use greenlight_media::sink::{AlsaConfig, AlsaPipeSink, AudioOutSink};
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// Standard 20 ms chunk pacing (960 stereo frames @ 48 kHz).
const DEFAULT_PUMP_INTERVAL: Duration = Duration::from_millis(20);
/// Hard cap on queued transport commands in the background mailbox.
const MAX_PENDING_MEDIA_CMDS: usize = 64;
/// Sentinel `u32` bit pattern representing `live_rms() == None` (idle / yielded).
const RMS_NONE_SENTINEL: u32 = u32::MAX;

pub const FM_PRESETS: &[u32] = &[88700, 89900, 91700, 94100, 101500, 105500];

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
pub fn lookup_fm_station(khz: u32) -> &'static str {
    match khz {
        88700 => "WERN · Wisconsin Public Radio",
        89900 => "WORT · Community Radio Madison",
        91700 => "WSUM · UW-Madison Student Radio",
        94100 => "WJJO · Solid Rock 94.1",
        96300 => "WMAD · Star Country",
        101500 => "WIBA-FM · Classic Rock",
        105500 => "WMMM · Triple M Madison",
        _ => "FM Stereo · Open Car HAL Tuner",
    }
}

#[derive(Default)]
struct CachedUsbLibrary {
    generation: u64,
    mounted_count: usize,
    library: MediaLibrary,
    display_pairs: Vec<(String, String)>,
}

static CACHED_USB_LIBRARY: OnceLock<Mutex<CachedUsbLibrary>> = OnceLock::new();
#[cfg(target_os = "linux")]
static USB_MOUNT_WATCHER: OnceLock<Mutex<UsbMountWatcher>> = OnceLock::new();

fn usb_library_cache() -> &'static Mutex<CachedUsbLibrary> {
    CACHED_USB_LIBRARY.get_or_init(|| Mutex::new(CachedUsbLibrary::default()))
}

#[cfg(target_os = "linux")]
fn usb_mount_watcher() -> &'static Mutex<UsbMountWatcher> {
    USB_MOUNT_WATCHER.get_or_init(|| Mutex::new(UsbMountWatcher::new(ScannerConfig::mazda_default())))
}

fn format_track_display_label(track: &TrackMetadata) -> String {
    let title = track.title.trim();
    let artist = track.artist.trim();
    if !title.is_empty() && !artist.is_empty() && artist != "Unknown Artist" {
        format!("{artist} — {title}")
    } else if !title.is_empty() {
        title.to_string()
    } else {
        track.file_name.clone()
    }
}

fn rebuild_display_pairs(lib: &MediaLibrary) -> Vec<(String, String)> {
    lib.tracks()
        .iter()
        .map(|t| {
            (
                format_track_display_label(t),
                t.path.to_string_lossy().into_owned(),
            )
        })
        .collect()
}

/// Scan a given set of removable USB mount roots with bounded `greenlight-media` metadata
/// parsing (zero internal flash touches, `O_NOFOLLOW`) and return deterministic `TrackMetadata`.
#[cfg_attr(not(test), allow(dead_code))]
pub fn scan_removable_roots_into_library(
    roots: &[PathBuf],
    cfg: &ScannerConfig,
) -> Vec<TrackMetadata> {
    let mut lib = MediaLibrary::new();
    for root in roots {
        if let Ok(report) = scan_mount_root(root, cfg) {
            lib.upsert_mount(root.clone(), report.tracks);
        }
    }
    lib.tracks().to_vec()
}

/// Scan mounted removable USB drives off the 60 Hz compositor thread using `greenlight-media`'s
/// fail-closed `/proc/mounts` watcher (`UsbMountWatcher`) and bounded `O_NOFOLLOW` scanner.
///
/// Strictly rejects internal CMU flash (`/dev/mmcblk*`, `/dev/mtd*`, `/dev/ubi*`). Updates the
/// shared in-memory `MediaLibrary` cache so compositor play/select calls perform ZERO disk I/O.
#[cfg(target_os = "linux")]
pub fn refresh_usb_music_cache() -> Vec<(String, String)> {
    let cfg = ScannerConfig::mazda_default();
    let delta = match usb_mount_watcher().lock() {
        Ok(mut watcher) => match watcher.poll_system_mounts() {
            Ok(d) => d,
            Err(_) => return cached_display_pairs(),
        },
        Err(_) => return cached_display_pairs(),
    };

    let Ok(mut cache) = usb_library_cache().lock() else {
        return Vec::new();
    };

    let mut changed = false;
    for removed in &delta.unmounted {
        cache.mounted_count = cache.mounted_count.saturating_sub(1);
        changed = true;
        let _ = cache.library.remove_mount(&removed.mount_point);
    }
    for added in &delta.mounted {
        cache.mounted_count = cache.mounted_count.saturating_add(1);
        changed = true;
        match scan_mount_root(&added.mount_point, &cfg) {
            Ok(report) => {
                cache
                    .library
                    .upsert_mount(added.mount_point.clone(), report.tracks);
            }
            Err(err) => {
                eprintln!(
                    "GREENLIGHT_MEDIA_SCAN_ERR: {}: {err}",
                    added.mount_point.display()
                );
            }
        }
    }

    if changed {
        cache.generation = cache.generation.saturating_add(1);
        cache.display_pairs = rebuild_display_pairs(&cache.library);
    }
    cache.display_pairs.clone()
}

#[cfg(not(target_os = "linux"))]
#[allow(dead_code)]
pub fn refresh_usb_music_cache() -> Vec<(String, String)> {
    cached_display_pairs()
}

fn cached_display_pairs() -> Vec<(String, String)> {
    usb_library_cache()
        .try_lock()
        .ok()
        .map(|g| g.display_pairs.clone())
        .unwrap_or_default()
}

/// Legacy compatibility entry point returning `(display_label, full_path)` pairs from the
/// zero-brick `greenlight-media` scanner cache.
pub fn scan_usb_music() -> Vec<(String, String)> {
    refresh_usb_music_cache()
}

/// Return `(generation, tracks)` ONLY when the cached USB library generation advanced past
/// `seen_gen` (O(1) non-blocking `try_lock` safe for the 60 Hz compositor loop).
pub fn cached_usb_library_if_newer(seen_gen: u64) -> Option<(u64, Vec<TrackMetadata>)> {
    usb_library_cache().try_lock().ok().and_then(|g| {
        if g.generation > seen_gen {
            Some((g.generation, g.library.tracks().to_vec()))
        } else {
            None
        }
    })
}

/// Non-blocking Kodo UI snapshot of removable USB drive state & real `TrackMetadata` tracks (#29).
/// Returns `Some(...)` ONLY when `generation` changed since `*last_gen` so Kodo never clobbers
/// playback position on 1 Hz ticks and performs zero disk I/O on the 60 Hz compositor loop.
pub fn cached_usb_kodo_snapshot(last_gen: &mut u64) -> Option<(UsbDriveState, Vec<UsbTrack>)> {
    let g = usb_library_cache().try_lock().ok()?;
    if g.generation == *last_gen {
        return None;
    }
    *last_gen = g.generation;
    let raw_tracks = g.library.tracks();
    let state = if !raw_tracks.is_empty() {
        UsbDriveState::Ready
    } else if g.mounted_count > 0 {
        UsbDriveState::MountedEmpty
    } else {
        UsbDriveState::Unplugged
    };
    let tracks = raw_tracks
        .iter()
        .map(|t| {
            let title = if t.title.trim().is_empty() {
                t.file_name.as_str()
            } else {
                t.title.trim()
            };
            let artist = if t.artist.trim().is_empty() {
                "USB Audio"
            } else {
                t.artist.trim()
            };
            let album = if t.album.trim().is_empty() {
                "USB Drive"
            } else {
                t.album.trim()
            };
            let fmt = match t.format {
                AudioFormat::Wav => "WAV",
                AudioFormat::Flac => "FLAC",
                AudioFormat::Mp3 => "MP3",
            };
            let dur_s = ((t.duration_ms + 500) / 1000) as f32;
            UsbTrack::new(title, artist, album, fmt, dur_s, 0.0, 0.55, 1.0)
        })
        .collect();
    Some((state, tracks))
}

#[derive(Debug)]
#[allow(dead_code)]
enum MediaCmd {
    LoadTracks(Vec<TrackMetadata>),
    PlayIndex(usize),
    PlayPath(PathBuf),
    Pause,
    Resume,
    Stop,
    SeekMs(u64),
    NextTrack,
    PrevTrack,
    TransientFocusLost,
    TransientFocusRegained,
    YieldToProjection,
}

impl MediaCmd {
    fn is_preemption(&self) -> bool {
        matches!(
            self,
            Self::Stop | Self::Pause | Self::TransientFocusLost | Self::YieldToProjection
        )
    }

    fn is_protected(&self) -> bool {
        matches!(self, Self::LoadTracks(_)) || self.is_preemption()
    }
}

struct MediaMailbox {
    queue: VecDeque<MediaCmd>,
    shutdown: bool,
}

impl MediaMailbox {
    fn push(&mut self, cmd: MediaCmd) {
        if self.shutdown {
            return;
        }
        if cmd.is_preemption() {
            // High-priority stop/pause/yield supersedes stale pending transport requests
            // and can never be dropped even under a rapid knob burst.
            self.queue
                .retain(|pending| matches!(pending, MediaCmd::LoadTracks(_)));
            self.queue.push_back(cmd);
            return;
        }
        if matches!(cmd, MediaCmd::LoadTracks(_)) {
            // Newer library snapshots supersede older queued LoadTracks commands so hot-plug
            // bursts cannot fill the queue or evict pending preemption commands.
            self.queue
                .retain(|pending| !matches!(pending, MediaCmd::LoadTracks(_)));
            if self.queue.len() >= MAX_PENDING_MEDIA_CMDS {
                if let Some(pos) = self.queue.iter().position(|p| !p.is_protected()) {
                    self.queue.remove(pos);
                } else {
                    self.queue.pop_front();
                }
            }
            self.queue.push_back(cmd);
            return;
        }
        if self.queue.len() >= MAX_PENDING_MEDIA_CMDS {
            // Evict only the oldest non-protected transport command so queued LoadTracks
            // or preemption commands are never silently lost under a rapid knob burst.
            if let Some(pos) = self.queue.iter().position(|p| !p.is_protected()) {
                self.queue.remove(pos);
            } else {
                return;
            }
        }
        self.queue.push_back(cmd);
    }
}

struct SharedPlayerState {
    playing: AtomicBool,
    progress_bits: AtomicU32,
    rms_bits: AtomicU32,
    position_ms: AtomicU64,
    duration_ms: AtomicU64,
    track_index: AtomicUsize,
    duck_db: AtomicU8,
    hal_outbox: Mutex<VecDeque<CarCommand>>,
}

impl SharedPlayerState {
    fn new() -> Self {
        Self {
            playing: AtomicBool::new(false),
            progress_bits: AtomicU32::new(0.0_f32.to_bits()),
            rms_bits: AtomicU32::new(RMS_NONE_SENTINEL),
            position_ms: AtomicU64::new(0),
            duration_ms: AtomicU64::new(0),
            track_index: AtomicUsize::new(usize::MAX),
            duck_db: AtomicU8::new(0),
            hal_outbox: Mutex::new(VecDeque::with_capacity(16)),
        }
    }

    fn publish<S: AudioOutSink, F: PcmSourceFactory>(
        &self,
        ctrl: &mut PlaybackController<S, F>,
    ) {
        let snap = ctrl.snapshot();
        let is_playing = snap.state == PlaybackState::Playing;
        self.playing.store(is_playing, Ordering::Release);
        self.progress_bits
            .store(snap.progress.clamp(0.0, 1.0).to_bits(), Ordering::Release);
        let rms_encoded = match snap.rms_level {
            Some(r) if r.is_finite() => r.clamp(0.0, 1.0).to_bits(),
            _ => RMS_NONE_SENTINEL,
        };
        self.rms_bits.store(rms_encoded, Ordering::Release);
        self.position_ms.store(snap.position_ms, Ordering::Release);
        self.duration_ms.store(snap.duration_ms, Ordering::Release);
        self.track_index
            .store(snap.track_index.unwrap_or(usize::MAX), Ordering::Release);

        let cmds = ctrl.drain_hal_commands();
        if !cmds.is_empty()
            && let Ok(mut out) = self.hal_outbox.lock()
        {
            for cmd in cmds {
                if out.len() >= MAX_HAL_COMMAND_QUEUE {
                    out.pop_front();
                }
                out.push_back(cmd);
            }
        }
    }
}

/// Non-blocking native USB Audio player backed by `crates/greenlight-media`.
///
/// All USB file reads, PCM decoding/resampling, Q15 software ducking, `SilkRmsAnalyzer` RMS
/// metering, and ALSA `aplay` streaming run on a dedicated `gl-usb-media` background thread so
/// the 60 Hz DRM/KMS compositor loop never blocks on storage or ALSA I/O.
pub struct UsbAudioPlayer {
    mailbox: Arc<(Mutex<MediaMailbox>, Condvar)>,
    shared: Arc<SharedPlayerState>,
    worker: Option<JoinHandle<()>>,
}

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
impl UsbAudioPlayer {
    /// Spawn the production Mazda Gen-1 USB audio player (`AlsaPipeSink` on `hw:0,0` +
    /// zero-brick `BuiltinWavDecoder` enforcing `ScannerConfig::mazda_default()`).
    pub fn new() -> Self {
        let sink = AlsaPipeSink::new(AlsaConfig::mazda_tlv320())
            .expect("static AlsaConfig::mazda_tlv320 is valid");
        let scanner_cfg = ScannerConfig::mazda_default();
        let ctrl = PlaybackController::with_builtin_wav_config(sink, scanner_cfg.clone());
        Self::with_controller_and_config(ctrl, scanner_cfg, DEFAULT_PUMP_INTERVAL)
    }

    /// Spawn a player around any `PlaybackController<S, F>` (used by deterministic unit tests
    /// with `MockAudioSink` + `StaticPcmSource` / `BuiltinWavDecoder`).
    pub fn with_controller_and_config<S, F>(
        ctrl: PlaybackController<S, F>,
        scanner_cfg: ScannerConfig,
        pump_interval: Duration,
    ) -> Self
    where
        S: AudioOutSink + 'static,
        F: PcmSourceFactory + 'static,
    {
        let mailbox = Arc::new((
            Mutex::new(MediaMailbox {
                queue: VecDeque::with_capacity(16),
                shutdown: false,
            }),
            Condvar::new(),
        ));
        let shared = Arc::new(SharedPlayerState::new());

        let mb_bg = Arc::clone(&mailbox);
        let sh_bg = Arc::clone(&shared);
        let worker = thread::Builder::new()
            .name("gl-usb-media".to_string())
            .spawn(move || {
                run_media_worker(ctrl, scanner_cfg, pump_interval, mb_bg, sh_bg);
            })
            .ok();

        Self {
            mailbox,
            shared,
            worker,
        }
    }

    fn enqueue(&self, cmd: MediaCmd) {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut mb) = lock.lock() {
            if mb.shutdown {
                return;
            }
            mb.push(cmd);
            cvar.notify_one();
        }
    }

    /// Replace the player's track library (called automatically when `UsbMountWatcher` detects
    /// a newly mounted or unmounted USB drive).
    pub fn load_tracks(&self, tracks: Vec<TrackMetadata>) {
        self.enqueue(MediaCmd::LoadTracks(tracks));
    }

    /// Start or resume playback of track `index` in the current library.
    pub fn play_index(&self, index: usize) {
        self.enqueue(MediaCmd::PlayIndex(index));
    }

    /// Backward-compatible path-based play helper (verifies path via `ScannerConfig` and
    /// `open_audio_file_within_config` before opening).
    pub fn play(&mut self, path: &str) {
        self.enqueue(MediaCmd::PlayPath(PathBuf::from(path)));
    }

    /// Pause playback while retaining exact millisecond track position and smoothly decaying
    /// the Kodo Silk-Wave RMS meter to silence.
    pub fn pause(&self) {
        self.enqueue(MediaCmd::Pause);
    }

    /// Resume playback from the exact paused sample position.
    #[allow(dead_code)]
    pub fn resume(&self) {
        self.enqueue(MediaCmd::Resume);
    }

    /// Stop playback completely and release `AudioStream::Media` focus.
    pub fn stop(&mut self) {
        self.shared.playing.store(false, Ordering::Release);
        self.shared.rms_bits.store(RMS_NONE_SENTINEL, Ordering::Release);
        self.enqueue(MediaCmd::Stop);
    }

    /// Seek active track to `position_ms` (clamped to track duration).
    #[allow(dead_code)]
    pub fn seek_ms(&self, position_ms: u64) {
        self.enqueue(MediaCmd::SeekMs(position_ms));
    }

    /// Skip to next track in play order.
    #[allow(dead_code)]
    pub fn next_track(&self) {
        self.enqueue(MediaCmd::NextTrack);
    }

    /// Smart previous track (`> 3 s` restarts current track; `<= 3 s` steps backward).
    #[allow(dead_code)]
    pub fn prev_track(&self) {
        self.enqueue(MediaCmd::PrevTrack);
    }

    /// Configure software-only polite ducking attenuation (`0..=60` dB) applied strictly to USB
    /// PCM frames (never modifies TLV320 master hardware volume). Lock-free & coalesced.
    pub fn set_polite_duck_db(&self, duck_db: u8) {
        self.shared.duck_db.store(duck_db, Ordering::Release);
        let (_, cvar) = &*self.mailbox;
        cvar.notify_one();
    }

    /// Pause USB playback cleanly when a transient interruption (HFP call / Siri) arrives,
    /// marking it for automatic resume once the transient stream ends.
    pub fn on_transient_focus_lost(&self) {
        self.shared.playing.store(false, Ordering::Release);
        self.enqueue(MediaCmd::TransientFocusLost);
    }

    /// Automatically resume USB playback after a transient HFP call / Siri interruption ends.
    pub fn on_transient_focus_regained(&self) {
        self.enqueue(MediaCmd::TransientFocusRegained);
    }

    /// Yield `AudioStream::Media` cleanly to CarPlay or Wireless Android Auto without emitting
    /// `ReleaseFocus(AudioStream::Media)` (so incoming projection audio focus is never killed!).
    pub fn yield_to_projection(&self) {
        self.shared.playing.store(false, Ordering::Release);
        self.shared.rms_bits.store(RMS_NONE_SENTINEL, Ordering::Release);
        self.enqueue(MediaCmd::YieldToProjection);
    }

    /// Lock-free playing indicator (O(1), safe on 60 Hz render loop).
    #[inline]
    pub fn is_playing(&self) -> bool {
        self.shared.playing.load(Ordering::Acquire)
    }

    /// Lock-free live smoothed Silk-Wave RMS envelope (`0.0..=1.0`), or `None` when idle/yielded.
    /// Feed directly into `KodoInput::ExternalAudioRms`.
    #[inline]
    pub fn live_rms(&self) -> Option<f32> {
        let bits = self.shared.rms_bits.load(Ordering::Acquire);
        if bits == RMS_NONE_SENTINEL {
            None
        } else {
            let v = f32::from_bits(bits);
            if v.is_finite() {
                Some(v.clamp(0.0, 1.0))
            } else {
                None
            }
        }
    }

    /// Lock-free `(is_playing, progress_0_to_1)` snapshot for the 60 Hz compositor loop.
    #[inline]
    pub fn poll(&mut self) -> (bool, f32) {
        let playing = self.is_playing();
        let prog = f32::from_bits(self.shared.progress_bits.load(Ordering::Acquire));
        (
            playing,
            if prog.is_finite() {
                prog.clamp(0.0, 1.0)
            } else {
                0.0
            },
        )
    }

    #[allow(dead_code)]
    #[inline]
    pub fn position_ms(&self) -> u64 {
        self.shared.position_ms.load(Ordering::Acquire)
    }

    #[allow(dead_code)]
    #[inline]
    pub fn duration_ms(&self) -> u64 {
        self.shared.duration_ms.load(Ordering::Acquire)
    }

    #[allow(dead_code)]
    #[inline]
    pub fn current_track_index(&self) -> Option<usize> {
        let idx = self.shared.track_index.load(Ordering::Acquire);
        if idx == usize::MAX {
            None
        } else {
            Some(idx)
        }
    }

    /// Drain pending `CarCommand::Audio(...)` focus commands emitted by `PlaybackController`.
    pub fn drain_hal_commands(&self) -> Vec<CarCommand> {
        self.shared
            .hal_outbox
            .try_lock()
            .ok()
            .map(|mut q| q.drain(..).collect())
            .unwrap_or_default()
    }
}

impl Default for UsbAudioPlayer {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for UsbAudioPlayer {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.mailbox;
        if let Ok(mut mb) = lock.lock() {
            mb.shutdown = true;
            mb.queue.clear();
            cvar.notify_all();
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

fn probe_single_track_secure(path: &Path, cfg: &ScannerConfig) -> Option<TrackMetadata> {
    AudioFormat::from_extension(path)?;
    let (mut file, file_len) = open_audio_file_within_config(path, cfg).ok()?.ok()?;
    parse_metadata_from_reader(&mut file, path, file_len).ok()
}

fn handle_media_cmd<S: AudioOutSink, F: PcmSourceFactory>(
    ctrl: &mut PlaybackController<S, F>,
    scanner_cfg: &ScannerConfig,
    cmd: MediaCmd,
) {
    match cmd {
        MediaCmd::LoadTracks(tracks) => {
            ctrl.load_tracks(tracks);
        }
        MediaCmd::PlayIndex(idx) => {
            let same_paused = ctrl.current_track_index() == Some(idx)
                && ctrl.state() == PlaybackState::Paused
                && ctrl.focus_state() != MediaFocusState::YieldedToProjection;
            let res = if same_paused {
                ctrl.play()
            } else {
                ctrl.select_track(idx, true)
            };
            if let Err(err) = res {
                eprintln!("GREENLIGHT_MEDIA_PLAY_ERR(idx={idx}): {err}");
            } else if let Some(track) = ctrl.snapshot().track {
                println!(
                    "GREENLIGHT_AUDIO_PLAY: {} ({:.1}s, {})",
                    track.path.display(),
                    track.duration_ms as f32 / 1000.0,
                    track.format_badge
                );
            }
        }
        MediaCmd::PlayPath(path) => {
            let existing_idx = ctrl.library().find_by_path(&path);
            let target_idx = if let Some(i) = existing_idx {
                Some(i)
            } else if let Some(meta) = probe_single_track_secure(&path, scanner_cfg) {
                let mut tracks = ctrl.library().tracks().to_vec();
                tracks.push(meta);
                ctrl.load_tracks(tracks);
                ctrl.library().find_by_path(&path)
            } else {
                eprintln!(
                    "GREENLIGHT_MEDIA_REJECT: refused unsafe or unreadable path {}",
                    path.display()
                );
                None
            };
            if let Some(idx) = target_idx {
                if let Err(err) = ctrl.select_track(idx, true) {
                    eprintln!("GREENLIGHT_MEDIA_PLAY_ERR({}): {err}", path.display());
                } else if let Some(track) = ctrl.snapshot().track {
                    println!(
                        "GREENLIGHT_AUDIO_PLAY: {} ({:.1}s, {})",
                        track.path.display(),
                        track.duration_ms as f32 / 1000.0,
                        track.format_badge
                    );
                }
            }
        }
        MediaCmd::Pause => {
            ctrl.pause();
        }
        MediaCmd::Resume => {
            if let Err(err) = ctrl.play() {
                eprintln!("GREENLIGHT_MEDIA_RESUME_ERR: {err}");
            }
        }
        MediaCmd::Stop => {
            ctrl.stop();
        }
        MediaCmd::SeekMs(ms) => {
            if let Err(err) = ctrl.seek_ms(ms) {
                eprintln!("GREENLIGHT_MEDIA_SEEK_ERR({ms}ms): {err}");
            }
        }
        MediaCmd::NextTrack => {
            if let Err(err) = ctrl.next_track() {
                eprintln!("GREENLIGHT_MEDIA_NEXT_ERR: {err}");
            }
        }
        MediaCmd::PrevTrack => {
            if let Err(err) = ctrl.prev_track() {
                eprintln!("GREENLIGHT_MEDIA_PREV_ERR: {err}");
            }
        }
        MediaCmd::TransientFocusLost => {
            ctrl.on_transient_focus_lost();
        }
        MediaCmd::TransientFocusRegained => {
            if let Err(err) = ctrl.on_transient_focus_regained() {
                eprintln!("GREENLIGHT_MEDIA_REGAIN_ERR: {err}");
            }
        }
        MediaCmd::YieldToProjection => {
            ctrl.yield_to_projection();
        }
    }
}

fn run_media_worker<S: AudioOutSink, F: PcmSourceFactory>(
    mut ctrl: PlaybackController<S, F>,
    scanner_cfg: ScannerConfig,
    pump_interval: Duration,
    mailbox: Arc<(Mutex<MediaMailbox>, Condvar)>,
    shared: Arc<SharedPlayerState>,
) {
    let mut next_deadline = Instant::now();
    loop {
        // 1. Apply any lock-free software polite ducking update
        let desired_duck = shared.duck_db.load(Ordering::Acquire);
        if ctrl.duck_db() != desired_duck {
            ctrl.set_polite_duck_db(desired_duck);
        }

        // 2. Drain all pending transport commands immediately
        let mut drained = Vec::new();
        {
            let (lock, _) = &*mailbox;
            let Ok(mut mb) = lock.lock() else {
                break;
            };
            if mb.shutdown {
                break;
            }
            drained.extend(mb.queue.drain(..));
        }
        for cmd in drained {
            handle_media_cmd(&mut ctrl, &scanner_cfg, cmd);
            next_deadline = Instant::now();
        }

        // 3. Pump one 20 ms 48 kHz stereo chunk (or smooth RMS decay when paused)
        let active_work = match ctrl.pump_chunk() {
            Ok(PumpOutcome::Rendered { .. } | PumpOutcome::TrackEnded { advanced_to: Some(_) }) => {
                true
            }
            Ok(PumpOutcome::Silent {
                rms_level: Some(_),
            }) => true,
            Ok(PumpOutcome::Silent { rms_level: None } | PumpOutcome::TrackEnded { advanced_to: None }) => {
                false
            }
            Err(err) => {
                eprintln!("GREENLIGHT_MEDIA_PUMP_ERR: {err}");
                false
            }
        };

        shared.publish(&mut ctrl);

        // 4. Pace next chunk or park on Condvar with 0% CPU until the next command arrives
        let (lock, cvar) = &*mailbox;
        let Ok(mut mb) = lock.lock() else {
            break;
        };
        if mb.shutdown {
            break;
        }
        if !mb.queue.is_empty() {
            continue;
        }
        if !active_work {
            let Ok(guard) = cvar.wait(mb) else {
                break;
            };
            mb = guard;
            if mb.shutdown {
                break;
            }
            next_deadline = Instant::now();
        } else if !pump_interval.is_zero() {
            next_deadline += pump_interval;
            let now = Instant::now();
            if now < next_deadline {
                let wait_dur = next_deadline - now;
                let _ = cvar.wait_timeout(mb, wait_dur);
            } else {
                // ALSA backpressure already paced us; realign deadline to prevent catch-up burst.
                next_deadline = now;
            }
        }
    }

    // Ensure sink is cleanly closed & reaped before thread exits
    ctrl.stop();
    shared.publish(&mut ctrl);
}

#[cfg(test)]
mod tests {
    use super::*;
    use greenlight_hal::{AudioCommand, AudioStream};
    use greenlight_media::pcm::{PcmSource, StaticPcmSource};
    use greenlight_media::rms::RmsConfig;
    use greenlight_media::sink::MockAudioSink;
    use std::io;
    use std::sync::atomic::AtomicU64;

    static MEDIA_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

    struct SineTrackFactory;

    impl PcmSourceFactory for SineTrackFactory {
        fn open(&self, track: &TrackMetadata) -> io::Result<Box<dyn PcmSource>> {
            let freq = if track.title.contains("Two") { 880.0 } else { 440.0 };
            Ok(Box::new(StaticPcmSource::sine(
                48_000,
                track.duration_ms.max(2_000),
                freq,
                0.75,
            )))
        }
    }

    fn make_track(idx: usize, title: &str, duration_ms: u64) -> TrackMetadata {
        TrackMetadata {
            path: PathBuf::from(format!("/mnt/usb/0{idx}_{title}.wav")),
            file_name: format!("0{idx}_{title}.wav"),
            format: AudioFormat::Wav,
            title: title.into(),
            artist: "Test Artist".into(),
            album: "Test Album".into(),
            track_number: Some(idx as u16),
            year: Some(2026),
            sample_rate_hz: 48_000,
            channels: 2,
            bits_per_sample: 16,
            bitrate_kbps: Some(1536),
            duration_ms,
            format_badge: "16-BIT · WAV".into(),
        }
    }

    fn wait_until(timeout_ms: u64, mut cond: impl FnMut() -> bool) -> bool {
        let deadline = Instant::now() + Duration::from_millis(timeout_ms);
        while Instant::now() < deadline {
            if cond() {
                return true;
            }
            thread::sleep(Duration::from_millis(2));
        }
        cond()
    }

    fn write_minimal_wav(path: &Path, frames: usize) {
        let sample_rate = 48_000u32;
        let channels = 2u16;
        let bits = 16u16;
        let data_bytes = (frames * usize::from(channels) * 2) as u32;
        let mut out = Vec::with_capacity(44 + data_bytes as usize);
        out.extend_from_slice(b"RIFF");
        out.extend_from_slice(&(36 + data_bytes).to_le_bytes());
        out.extend_from_slice(b"WAVE");
        out.extend_from_slice(b"fmt ");
        out.extend_from_slice(&16u32.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes());
        out.extend_from_slice(&channels.to_le_bytes());
        out.extend_from_slice(&sample_rate.to_le_bytes());
        out.extend_from_slice(&(sample_rate * 4).to_le_bytes());
        out.extend_from_slice(&4u16.to_le_bytes());
        out.extend_from_slice(&bits.to_le_bytes());
        out.extend_from_slice(b"data");
        out.extend_from_slice(&data_bytes.to_le_bytes());
        for i in 0..frames {
            let s = ((i as f64 * 440.0 * std::f64::consts::TAU / 48_000.0).sin() * 20_000.0) as i16;
            out.extend_from_slice(&s.to_le_bytes());
            out.extend_from_slice(&s.to_le_bytes());
        }
        std::fs::write(path, out).unwrap();
    }

    #[test]
    fn usb_player_streams_pcm_emits_live_silk_rms_and_yields_cleanly_to_carplay() {
        let ctrl = PlaybackController::new(
            MockAudioSink::default(),
            SineTrackFactory,
            RmsConfig::default(),
        );
        let mut player = UsbAudioPlayer::with_controller_and_config(
            ctrl,
            ScannerConfig::default(),
            Duration::from_millis(2),
        );
        player.load_tracks(vec![
            make_track(1, "Track One", 20_000),
            make_track(2, "Track Two", 20_000),
        ]);
        player.play_index(0);

        assert!(
            wait_until(500, || player.is_playing()
                && player.live_rms().is_some_and(|r| r > 0.1 && r <= 1.0)),
            "expected live playback and Silk-Wave RMS > 0.1"
        );
        let (playing, _prog) = player.poll();
        assert!(playing);
        assert_eq!(player.current_track_index(), Some(0));

        // Drain initial RequestFocus(Media) command
        let initial_cmds = player.drain_hal_commands();
        assert!(initial_cmds.contains(&CarCommand::Audio(AudioCommand::RequestFocus {
            stream: AudioStream::Media
        })));

        // Seek, Next, Prev, and software polite ducking
        player.seek_ms(5_000);
        assert!(wait_until(500, || player.position_ms() >= 5_000));
        player.next_track();
        assert!(wait_until(500, || player.current_track_index() == Some(1)));
        player.set_polite_duck_db(12);

        // Yield cleanly to CarPlay -> pauses playback, clears RMS, NEVER emits ReleaseFocus(Media)!
        player.drain_hal_commands();
        player.yield_to_projection();
        assert!(wait_until(500, || !player.is_playing() && player.live_rms().is_none()));
        thread::sleep(Duration::from_millis(20));
        let post_yield_cmds = player.drain_hal_commands();
        assert!(
            !post_yield_cmds.contains(&CarCommand::Audio(AudioCommand::ReleaseFocus {
                stream: AudioStream::Media
            })),
            "yield_to_projection must never kill CarPlay focus: {post_yield_cmds:?}"
        );
    }

    #[test]
    fn transient_focus_pause_and_resume_preserves_exact_track_position() {
        let ctrl = PlaybackController::new(
            MockAudioSink::default(),
            SineTrackFactory,
            RmsConfig::default(),
        );
        let player = UsbAudioPlayer::with_controller_and_config(
            ctrl,
            ScannerConfig::default(),
            Duration::from_millis(2),
        );
        player.load_tracks(vec![make_track(1, "Roadtrip", 30_000)]);
        player.play_index(0);
        assert!(wait_until(500, || player.is_playing()));

        player.seek_ms(8_000);
        assert!(wait_until(500, || player.position_ms() >= 8_000));

        // HFP call / Siri interrupts -> pauses cleanly
        player.on_transient_focus_lost();
        assert!(wait_until(500, || !player.is_playing()));
        let paused_pos = player.position_ms();
        assert!(paused_pos >= 8_000, "paused position must be preserved: {paused_pos}");

        // Call ends -> resumes automatically from preserved position (>= 8_000 ms, not 0!)
        player.on_transient_focus_regained();
        assert!(wait_until(500, || player.is_playing() && player.position_ms() >= paused_pos));
    }

    #[test]
    fn real_wav_scanner_and_builtin_decoder_play_safely_and_reject_symlinks() {
        let seq = MEDIA_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let root = std::env::temp_dir().join(format!(
            "gl_daemon_media_test_{}_{seq}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();

        let wav_path = root.join("01_test_tone.wav");
        write_minimal_wav(&wav_path, 48_000); // 1.0 s 48 kHz stereo 440 Hz tone
        #[cfg(unix)]
        {
            let link_path = root.join("02_evil_link.wav");
            std::os::unix::fs::symlink(&wav_path, &link_path).unwrap();
        }

        let cfg = ScannerConfig::for_test_root(&root);
        let tracks = scan_removable_roots_into_library(std::slice::from_ref(&root), &cfg);
        assert_eq!(tracks.len(), 1, "symlink must be rejected; only real WAV indexed");
        assert_eq!(tracks[0].format, AudioFormat::Wav);
        assert_eq!(tracks[0].sample_rate_hz, 48_000);

        let ctrl = PlaybackController::with_builtin_wav_config(
            MockAudioSink::default(),
            cfg.clone(),
        );
        let mut player = UsbAudioPlayer::with_controller_and_config(
            ctrl,
            cfg,
            Duration::from_millis(2),
        );
        player.load_tracks(tracks);
        player.play_index(0);

        assert!(
            wait_until(500, || player.is_playing()
                && player.live_rms().is_some_and(|r| r > 0.05)),
            "real WAV file must decode via BuiltinWavDecoder and emit Silk-Wave RMS"
        );
        player.stop();
        assert!(wait_until(500, || !player.is_playing()));

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn mailbox_eviction_preserves_load_tracks_and_preemption_under_transport_burst() {
        let mut mb = MediaMailbox {
            queue: VecDeque::with_capacity(MAX_PENDING_MEDIA_CMDS),
            shutdown: false,
        };
        mb.push(MediaCmd::LoadTracks(vec![make_track(1, "Alpha", 10_000)]));
        mb.push(MediaCmd::YieldToProjection);

        // Flood with more than MAX_PENDING_MEDIA_CMDS transport commands before worker wakes
        for i in 0..(MAX_PENDING_MEDIA_CMDS + 40) {
            mb.push(MediaCmd::SeekMs(i as u64 * 100));
        }

        assert_eq!(mb.queue.len(), MAX_PENDING_MEDIA_CMDS);
        assert!(
            matches!(mb.queue.front(), Some(MediaCmd::LoadTracks(v)) if v.len() == 1 && v[0].title == "Alpha"),
            "LoadTracks must never be evicted by transport bursts"
        );
        assert!(
            matches!(mb.queue.get(1), Some(MediaCmd::YieldToProjection)),
            "queued preemption must never be evicted by transport bursts"
        );
        // Most recent SeekMs is retained at the tail
        assert!(matches!(
            mb.queue.back(),
            Some(MediaCmd::SeekMs(ms)) if *ms == ((MAX_PENDING_MEDIA_CMDS + 39) as u64) * 100
        ));

        // A newer LoadTracks coalesces the stale one while keeping YieldToProjection intact
        mb.push(MediaCmd::LoadTracks(vec![make_track(2, "Beta", 12_000)]));
        assert_eq!(mb.queue.len(), MAX_PENDING_MEDIA_CMDS);
        assert_eq!(
            mb.queue
                .iter()
                .filter(|c| matches!(c, MediaCmd::LoadTracks(_)))
                .count(),
            1
        );
        assert!(mb.queue.iter().any(|c| matches!(c, MediaCmd::YieldToProjection)));
        assert!(matches!(
            mb.queue.back(),
            Some(MediaCmd::LoadTracks(v)) if v.len() == 1 && v[0].title == "Beta"
        ));

        // Stop preemption clears stale transport/prior preemptions while preserving latest LoadTracks
        mb.push(MediaCmd::Stop);
        assert_eq!(mb.queue.len(), 2);
        assert!(matches!(mb.queue.front(), Some(MediaCmd::LoadTracks(_))));
        assert!(matches!(mb.queue.back(), Some(MediaCmd::Stop)));
    }
}
