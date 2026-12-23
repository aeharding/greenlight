//! Native USB Audio Library, Transport Controller & Audio-Focus Coordinator.
//!
//! Coordinates:
//! - Multi-port removable USB [`MediaLibrary`] (cleanly handles hot-unplug of one USB port
//!   without disturbing playback on a second port).
//! - Full automotive transport controls: `play`, `pause`, `toggle_play_pause`, `stop`,
//!   `select_track`, `next_track`, smart `prev_track` (restarts track if `position_ms > 3_000`),
//!   `seek_ms`, `seek_relative_ms`, `RepeatMode::{Off, All, One}`, and deterministic shuffle.
//! - Streaming 20 ms 48 kHz PCM pump (`pump_chunk`) -> software polite ducking -> real-time
//!   [`SilkRmsAnalyzer`] envelope -> [`AudioOutSink`] -> automatic EOF track advance.
//! - Strict audio-focus discipline: emits `HalCommand::SetAudioFocus { stream: AudioStream::Media, active }`
//!   ONLY for `AudioStream::Media` that USB actually owns — never killing CarPlay/Android Auto's
//!   focus after `yield_to_projection()`, and never leaking focus on sink error or hot-unmount.

use crate::metadata::TrackMetadata;
use crate::pcm::{
    BuiltinWavDecoder, DEFAULT_CHUNK_FRAMES, PcmSourceFactory, ResamplingPcmStage, TARGET_CHANNELS,
    TARGET_SAMPLE_RATE_HZ, apply_duck_db_in_place,
};
use crate::rms::{RmsConfig, SilkRmsAnalyzer};
use crate::scanner::ScannerConfig;
use crate::sink::AudioOutSink;
use mzd_protocol::{AudioStream, HalCommand};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};
use std::fmt;
use std::io;
use std::path::{Path, PathBuf};

/// Pressing Previous when elapsed position exceeds 3 seconds restarts the active track.
pub const SMART_PREV_RESTART_MS: u64 = 3_000;
/// Bounded queue depth for emitted HAL audio focus commands.
pub const MAX_HAL_COMMAND_QUEUE: usize = 64;
/// Maximum software polite-ducking attenuation (60 dB = silence).
pub const MAX_POLITE_DUCK_DB: u8 = 60;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PlaybackState {
    Stopped,
    Playing,
    Paused,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RepeatMode {
    Off,
    All,
    One,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MediaFocusState {
    /// USB media does not hold `AudioStream::Media` focus.
    Idle,
    /// USB media actively owns `AudioStream::Media` at full level.
    Owned,
    /// USB media owns `AudioStream::Media` while politely ducked in software (Nav/Alerts active).
    Ducked { duck_db: u8 },
    /// USB media paused temporarily for a transient stream (e.g. HFP phone call) and may resume.
    YieldedTransient,
    /// USB media yielded `AudioStream::Media` to a projection provider (CarPlay / Android Auto).
    YieldedToProjection,
}

/// Result of pumping one 20 ms audio chunk through the pipeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PumpOutcome {
    /// Controller is stopped, paused, or yielded; no PCM written to hardware sink.
    Silent { rms_level: Option<f32> },
    /// One 48 kHz stereo PCM chunk was decoded, optionally ducked, analyzed, and written to sink.
    Rendered {
        frames_written: usize,
        rms_level: f32,
        position_ms: u64,
    },
    /// Current track reached EOF; reports the newly active track index if auto-advanced.
    TrackEnded { advanced_to: Option<usize> },
}

#[derive(Debug)]
pub enum MediaError {
    EmptyLibrary,
    InvalidTrackIndex(usize),
    Decoder(io::Error),
    Sink(io::Error),
}

impl fmt::Display for MediaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyLibrary => write!(f, "USB media library is empty"),
            Self::InvalidTrackIndex(i) => write!(f, "track index {i} out of bounds"),
            Self::Decoder(e) => write!(f, "audio decoder error: {e}"),
            Self::Sink(e) => write!(f, "ALSA audio sink error: {e}"),
        }
    }
}

impl std::error::Error for MediaError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Decoder(e) | Self::Sink(e) => Some(e),
            Self::EmptyLibrary | Self::InvalidTrackIndex(_) => None,
        }
    }
}

/// UI-ready immutable snapshot of playback state & smoothed silk-wave RMS level.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlaybackSnapshot {
    pub state: PlaybackState,
    pub focus_state: MediaFocusState,
    pub track_index: Option<usize>,
    pub track: Option<TrackMetadata>,
    pub position_ms: u64,
    pub duration_ms: u64,
    pub progress: f32,
    /// Finite `0.0..=1.0` envelope for `KodoInput::ExternalAudioRms`, or `None` when inactive.
    pub rms_level: Option<f32>,
    pub repeat: RepeatMode,
    pub shuffle: bool,
    pub duck_db: u8,
    pub library_len: usize,
}

/// Multi-mount USB audio track library with deterministic ordering.
#[derive(Debug, Clone, Default)]
pub struct MediaLibrary {
    mounts: BTreeMap<PathBuf, Vec<TrackMetadata>>,
    flat: Vec<TrackMetadata>,
}

impl MediaLibrary {
    pub fn new() -> Self {
        Self::default()
    }

    /// Replace all tracks indexed for a specific removable USB mount root.
    pub fn upsert_mount(&mut self, mount_root: PathBuf, tracks: Vec<TrackMetadata>) {
        self.mounts.insert(mount_root, tracks);
        self.rebuild_flat();
    }

    /// Remove all tracks belonging to an unmounted USB root. Returns `true` if any existed.
    pub fn remove_mount(&mut self, mount_root: &Path) -> bool {
        let removed = self.mounts.remove(mount_root).is_some();
        if removed {
            self.rebuild_flat();
        }
        removed
    }

    /// Replace the entire library with a flat track list (convenience for single-USB / tests).
    pub fn set_tracks(&mut self, tracks: Vec<TrackMetadata>) {
        self.mounts.clear();
        if !tracks.is_empty() {
            self.mounts.insert(PathBuf::from("/mnt/usb"), tracks);
        }
        self.rebuild_flat();
    }

    pub fn clear(&mut self) {
        self.mounts.clear();
        self.flat.clear();
    }

    pub fn tracks(&self) -> &[TrackMetadata] {
        &self.flat
    }

    pub fn len(&self) -> usize {
        self.flat.len()
    }

    pub fn is_empty(&self) -> bool {
        self.flat.is_empty()
    }

    pub fn get(&self, index: usize) -> Option<&TrackMetadata> {
        self.flat.get(index)
    }

    pub fn find_by_path(&self, path: &Path) -> Option<usize> {
        self.flat.iter().position(|t| t.path == path)
    }

    fn rebuild_flat(&mut self) {
        self.flat.clear();
        for tracks in self.mounts.values() {
            self.flat.extend(tracks.iter().cloned());
        }
        self.flat.sort_by(|a, b| {
            a.album
                .to_ascii_lowercase()
                .cmp(&b.album.to_ascii_lowercase())
                .then_with(|| {
                    a.track_number
                        .unwrap_or(u16::MAX)
                        .cmp(&b.track_number.unwrap_or(u16::MAX))
                })
                .then_with(|| {
                    a.title
                        .to_ascii_lowercase()
                        .cmp(&b.title.to_ascii_lowercase())
                })
                .then_with(|| {
                    a.file_name
                        .to_ascii_lowercase()
                        .cmp(&b.file_name.to_ascii_lowercase())
                })
                .then_with(|| a.path.cmp(&b.path))
        });
    }
}

/// Deterministic xorshift64 PRNG for zero-dependency repeatable Fisher-Yates shuffle.
fn xorshift64(state: &mut u64) -> u64 {
    let mut x = if *state == 0 {
        0x9E37_79B9_7F4A_7C15
    } else {
        *state
    };
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *state = x;
    x
}

/// Full native USB audio playback controller behind pluggable [`AudioOutSink`] and
/// [`PcmSourceFactory`] seams.
pub struct PlaybackController<S: AudioOutSink, F: PcmSourceFactory = BuiltinWavDecoder> {
    library: MediaLibrary,
    sink: S,
    factory: F,
    rms: SilkRmsAnalyzer,
    state: PlaybackState,
    focus_state: MediaFocusState,
    repeat: RepeatMode,
    shuffle: bool,
    shuffle_seed: u64,
    play_order: Vec<usize>,
    order_pos: Option<usize>,
    active_stage: Option<ResamplingPcmStage>,
    duck_db: u8,
    resume_after_transient: bool,
    pcm_chunk_buf: Vec<i16>,
    hal_commands: VecDeque<HalCommand>,
    sink_error_count: u64,
    last_sink_error: Option<String>,
}

impl<S: AudioOutSink> PlaybackController<S, BuiltinWavDecoder> {
    pub fn with_builtin_wav(sink: S) -> Self {
        Self::new(sink, BuiltinWavDecoder::default(), RmsConfig::default())
    }

    pub fn with_builtin_wav_config(sink: S, scanner_config: ScannerConfig) -> Self {
        Self::new(
            sink,
            BuiltinWavDecoder::with_config(scanner_config),
            RmsConfig::default(),
        )
    }
}

impl<S: AudioOutSink, F: PcmSourceFactory> PlaybackController<S, F> {
    pub fn new(sink: S, factory: F, rms_config: RmsConfig) -> Self {
        Self {
            library: MediaLibrary::new(),
            sink,
            factory,
            rms: SilkRmsAnalyzer::new(rms_config),
            state: PlaybackState::Stopped,
            focus_state: MediaFocusState::Idle,
            repeat: RepeatMode::Off,
            shuffle: false,
            shuffle_seed: 0x5A17_C0DE_1234_5678,
            play_order: Vec::new(),
            order_pos: None,
            active_stage: None,
            duck_db: 0,
            resume_after_transient: false,
            pcm_chunk_buf: vec![0i16; DEFAULT_CHUNK_FRAMES * 2],
            hal_commands: VecDeque::new(),
            sink_error_count: 0,
            last_sink_error: None,
        }
    }

    /// Total non-fatal sink `pause()` / `close()` errors observed across playback transitions.
    pub fn sink_error_count(&self) -> u64 {
        self.sink_error_count
    }

    /// Most recent sink `pause()` / `close()` failure context, if any.
    pub fn last_sink_error(&self) -> Option<&str> {
        self.last_sink_error.as_deref()
    }

    /// Clear the latched `last_sink_error` diagnostic (leaving `sink_error_count` monotonic).
    pub fn clear_last_sink_error(&mut self) {
        self.last_sink_error = None;
    }

    pub fn library(&self) -> &MediaLibrary {
        &self.library
    }

    pub fn sink(&self) -> &S {
        &self.sink
    }

    pub fn sink_mut(&mut self) -> &mut S {
        &mut self.sink
    }

    pub fn state(&self) -> PlaybackState {
        self.state
    }

    pub fn focus_state(&self) -> MediaFocusState {
        self.focus_state
    }

    pub fn repeat_mode(&self) -> RepeatMode {
        self.repeat
    }

    pub fn is_shuffled(&self) -> bool {
        self.shuffle
    }

    pub fn duck_db(&self) -> u8 {
        self.duck_db
    }

    /// Drain pending `mzd_protocol::HalCommand` events for the daemon / HAL router.
    pub fn drain_hal_commands(&mut self) -> Vec<HalCommand> {
        self.hal_commands.drain(..).collect()
    }

    /// Currently active track index inside [`MediaLibrary::tracks`], if any.
    pub fn current_track_index(&self) -> Option<usize> {
        let pos = self.order_pos?;
        self.play_order.get(pos).copied()
    }

    /// Replace or update tracks for a removable USB mount root, preserving active playback if
    /// the playing track still exists at the same path.
    pub fn upsert_mount_tracks(&mut self, mount_root: PathBuf, tracks: Vec<TrackMetadata>) {
        let active_path = self
            .current_track_index()
            .and_then(|i| self.library.get(i))
            .map(|t| t.path.clone());

        self.library.upsert_mount(mount_root, tracks);
        self.reconcile_after_library_change(active_path.as_deref());
    }

    /// Convenience helper replacing the entire track list.
    pub fn load_tracks(&mut self, tracks: Vec<TrackMetadata>) {
        let active_path = self
            .current_track_index()
            .and_then(|i| self.library.get(i))
            .map(|t| t.path.clone());

        self.library.set_tracks(tracks);
        self.reconcile_after_library_change(active_path.as_deref());
    }

    /// Handle abrupt USB stick removal safely: stop & release focus immediately if the active
    /// track lived on `mount_root`, while leaving playback on any other USB port untouched.
    pub fn on_mount_unmounted(&mut self, mount_root: &Path) {
        let active_path = self
            .current_track_index()
            .and_then(|i| self.library.get(i))
            .map(|t| t.path.clone());
        let active_removed = active_path
            .as_deref()
            .is_some_and(|p| p.starts_with(mount_root));

        self.library.remove_mount(mount_root);

        if active_removed {
            self.abort_playback_and_release_focus();
            self.rebuild_play_order(None);
        } else {
            self.reconcile_after_library_change(active_path.as_deref());
        }
    }

    /// Select a track by library index and optionally start playing immediately.
    pub fn select_track(&mut self, index: usize, autoplay: bool) -> Result<(), MediaError> {
        if self.library.is_empty() {
            return Err(MediaError::EmptyLibrary);
        }
        if index >= self.library.len() {
            return Err(MediaError::InvalidTrackIndex(index));
        }

        self.set_order_pos_for_track(index);
        self.active_stage = None;
        self.rms.reset();
        self.resume_after_transient = false;

        if autoplay {
            self.open_current_and_start()
        } else {
            self.close_sink_logged("select_track");
            self.state = PlaybackState::Paused;
            self.release_media_focus_if_owned();
            Ok(())
        }
    }

    /// Start or resume playback of the selected track (or track 0 if none selected).
    pub fn play(&mut self) -> Result<(), MediaError> {
        if self.library.is_empty() {
            return Err(MediaError::EmptyLibrary);
        }
        if self.state == PlaybackState::Playing
            && self.active_stage.is_some()
            && self.sink.is_open()
        {
            return Ok(());
        }

        if self.order_pos.is_none() {
            self.rebuild_play_order(Some(0));
        }
        self.resume_after_transient = false;

        // If we already have a paused decoder stage, reopen sink first (fail-closed before
        // claiming focus!) and resume from the exact sample position.
        if self.active_stage.is_some() {
            if !self.sink.is_open()
                && let Err(err) = self.sink.open(TARGET_SAMPLE_RATE_HZ, TARGET_CHANNELS)
            {
                self.abort_playback_and_release_focus();
                return Err(MediaError::Sink(err));
            }
            self.ensure_media_focus();
            self.state = PlaybackState::Playing;
            return Ok(());
        }

        self.open_current_and_start()
    }

    /// Pause playback and release the ALSA hardware handle promptly while retaining track position.
    pub fn pause(&mut self) {
        self.resume_after_transient = false;
        if self.state == PlaybackState::Playing {
            self.pause_sink_logged("pause");
            self.state = PlaybackState::Paused;
            self.release_media_focus_if_owned();
        }
    }

    pub fn toggle_play_pause(&mut self) -> Result<PlaybackState, MediaError> {
        match self.state {
            PlaybackState::Playing => {
                self.pause();
                Ok(PlaybackState::Paused)
            }
            PlaybackState::Paused | PlaybackState::Stopped => {
                self.play()?;
                Ok(PlaybackState::Playing)
            }
        }
    }

    /// Stop playback completely, close sink, reset RMS envelope, and release owned media focus.
    pub fn stop(&mut self) {
        self.abort_playback_and_release_focus();
    }

    /// Advance to the next track respecting repeat & shuffle modes.
    pub fn next_track(&mut self) -> Result<Option<usize>, MediaError> {
        if self.library.is_empty() {
            return Err(MediaError::EmptyLibrary);
        }
        let was_playing = self.state == PlaybackState::Playing;
        let Some(next_pos) = self.compute_next_order_pos(false) else {
            self.stop();
            return Ok(None);
        };

        self.order_pos = Some(next_pos);
        self.active_stage = None;
        self.rms.reset();
        self.resume_after_transient = false;

        if was_playing {
            self.open_current_and_start()?;
        } else {
            self.close_sink_logged("next_track");
            self.state = PlaybackState::Paused;
        }
        Ok(self.current_track_index())
    }

    /// Smart Previous: if elapsed position exceeds [`SMART_PREV_RESTART_MS`] (3 s), restart
    /// the current track at 0 ms; otherwise jump to the previous track in the play order.
    pub fn prev_track(&mut self) -> Result<Option<usize>, MediaError> {
        if self.library.is_empty() {
            return Err(MediaError::EmptyLibrary);
        }

        if let Some(ref mut stage) = self.active_stage
            && stage.position_ms() > SMART_PREV_RESTART_MS
        {
            stage.seek_ms(0).map_err(MediaError::Decoder)?;
            if self.sink.is_open()
                && let Err(err) = self.sink.flush()
            {
                self.abort_playback_and_release_focus();
                return Err(MediaError::Sink(err));
            }
            return Ok(self.current_track_index());
        }

        let was_playing = self.state == PlaybackState::Playing;
        let len = self.play_order.len();
        let prev_pos = match self.order_pos {
            Some(pos) if pos > 0 => pos - 1,
            Some(_) if self.repeat == RepeatMode::All => len - 1,
            Some(_) => 0,
            None => 0,
        };

        self.order_pos = Some(prev_pos);
        self.active_stage = None;
        self.rms.reset();
        self.resume_after_transient = false;

        if was_playing {
            self.open_current_and_start()?;
        } else {
            self.close_sink_logged("prev_track");
            self.state = PlaybackState::Paused;
        }
        Ok(self.current_track_index())
    }

    /// Seek the active track to `target_ms` (clamped to track duration).
    pub fn seek_ms(&mut self, target_ms: u64) -> Result<u64, MediaError> {
        if self.library.is_empty() {
            return Err(MediaError::EmptyLibrary);
        }
        if self.active_stage.is_none() {
            let idx = self.current_track_index().unwrap_or(0);
            self.set_order_pos_for_track(idx);
            let track = self
                .library
                .get(idx)
                .ok_or(MediaError::InvalidTrackIndex(idx))?
                .clone();
            let src = self.factory.open(&track).map_err(MediaError::Decoder)?;
            let stage = ResamplingPcmStage::new(src).map_err(MediaError::Decoder)?;
            self.active_stage = Some(stage);
        }
        let stage = self.active_stage.as_mut().ok_or(MediaError::EmptyLibrary)?;
        let pos = stage.seek_ms(target_ms).map_err(MediaError::Decoder)?;
        if self.sink.is_open()
            && let Err(err) = self.sink.flush()
        {
            self.abort_playback_and_release_focus();
            return Err(MediaError::Sink(err));
        }
        Ok(pos)
    }

    /// Seek forward or backward by a signed millisecond delta (immune to `i64::MIN` overflow).
    pub fn seek_relative_ms(&mut self, delta_ms: i64) -> Result<u64, MediaError> {
        let cur = self
            .active_stage
            .as_ref()
            .map_or(0, ResamplingPcmStage::position_ms);
        let target = if delta_ms >= 0 {
            cur.saturating_add(delta_ms as u64)
        } else {
            cur.saturating_sub(delta_ms.unsigned_abs())
        };
        self.seek_ms(target)
    }

    pub fn set_repeat(&mut self, mode: RepeatMode) {
        self.repeat = mode;
    }

    /// Enable or disable deterministic Fisher-Yates shuffle anchored on the currently active track.
    pub fn set_shuffle(&mut self, enabled: bool, seed: u64) {
        let current = self.current_track_index();
        self.shuffle = enabled;
        self.shuffle_seed = seed;
        self.rebuild_play_order(current);
    }

    /// Configure software polite-ducking attenuation (`0..=60` dB) applied strictly to the USB
    /// media PCM buffer (e.g. `-14` dB during turn-by-turn Nav prompts). Never alters hardware DAC.
    pub fn set_polite_duck_db(&mut self, duck_db: u8) {
        let clamped = duck_db.min(MAX_POLITE_DUCK_DB);
        self.duck_db = clamped;
        if self.owns_media_focus() {
            self.focus_state = if clamped > 0 {
                MediaFocusState::Ducked { duck_db: clamped }
            } else {
                MediaFocusState::Owned
            };
        }
    }

    /// Pause USB media cleanly when a transient audio stream (Bluetooth HFP call / voice) preempts.
    pub fn on_transient_focus_lost(&mut self) {
        if self.state == PlaybackState::Playing {
            self.pause_sink_logged("on_transient_focus_lost");
            self.state = PlaybackState::Paused;
            self.resume_after_transient = true;
            self.release_media_focus_if_owned();
            self.focus_state = MediaFocusState::YieldedTransient;
            self.rms.reset();
        } else if self.owns_media_focus() {
            self.release_media_focus_if_owned();
            self.focus_state = MediaFocusState::YieldedTransient;
        }
    }

    /// Resume USB media automatically when a transient interruption ends (only if USB was playing).
    pub fn on_transient_focus_regained(&mut self) -> Result<(), MediaError> {
        if self.focus_state != MediaFocusState::YieldedTransient {
            return Ok(());
        }
        let should_resume = self.resume_after_transient;
        self.resume_after_transient = false;
        self.focus_state = MediaFocusState::Idle;
        if should_resume && !self.library.is_empty() {
            self.play()?;
        }
        Ok(())
    }

    /// Yield `AudioStream::Media` cleanly to CarPlay or Wireless Android Auto.
    ///
    /// Closes the hardware ALSA sink immediately and pauses USB media WITHOUT emitting
    /// `ReleaseFocus(AudioStream::Media)` so the incoming projection session's focus is never killed.
    pub fn yield_to_projection(&mut self) {
        self.resume_after_transient = false;
        self.close_sink_logged("yield_to_projection");
        if self.state == PlaybackState::Playing {
            self.state = PlaybackState::Paused;
        }
        self.rms.reset();
        self.focus_state = MediaFocusState::YieldedToProjection;
    }

    /// Pump one 20 ms 48 kHz stereo audio frame chunk through decode -> resample -> software duck
    /// -> smoothed silk RMS analyzer -> ALSA sink.
    pub fn pump_chunk(&mut self) -> Result<PumpOutcome, MediaError> {
        if self.state != PlaybackState::Playing {
            let rms_level = match self.state {
                PlaybackState::Paused
                    if self.focus_state != MediaFocusState::YieldedToProjection
                        && self.rms.level() > 0.0 =>
                {
                    Some(self.rms.decay_to_silence())
                }
                _ => None,
            };
            return Ok(PumpOutcome::Silent { rms_level });
        }

        let Some(ref mut stage) = self.active_stage else {
            self.stop();
            return Ok(PumpOutcome::Silent { rms_level: None });
        };

        let frames_read = match stage.read_48k_stereo_i16(&mut self.pcm_chunk_buf) {
            Ok(n) => n,
            Err(err) => {
                self.abort_playback_and_release_focus();
                return Err(MediaError::Decoder(err));
            }
        };

        if frames_read == 0 {
            return self.handle_track_eof();
        }

        let sample_count = frames_read * 2;
        let pcm = &mut self.pcm_chunk_buf[..sample_count];

        // Software polite ducking on USB stream only (never on shared TLV320 master DAC).
        apply_duck_db_in_place(pcm, self.duck_db);

        // Compute real-time smoothed silk-wave RMS envelope over the output PCM.
        let rms_level = self.rms.process_pcm_i16(pcm);

        if let Err(err) = self.sink.write_interleaved_i16(pcm) {
            self.abort_playback_and_release_focus();
            return Err(MediaError::Sink(err));
        }

        let position_ms = self
            .active_stage
            .as_ref()
            .map_or(0, ResamplingPcmStage::position_ms);

        Ok(PumpOutcome::Rendered {
            frames_written: frames_read,
            rms_level,
            position_ms,
        })
    }

    /// Build a UI-ready snapshot (suitable for feeding Kodo Obsidian's `ExternalAudioRms` and
    /// USB media state).
    pub fn snapshot(&self) -> PlaybackSnapshot {
        let track_index = self.current_track_index();
        let track = track_index.and_then(|i| self.library.get(i)).cloned();
        let duration_ms = self
            .active_stage
            .as_ref()
            .map(ResamplingPcmStage::duration_ms)
            .filter(|&d| d > 0)
            .or_else(|| track.as_ref().map(|t| t.duration_ms))
            .unwrap_or(0);
        let position_ms = self
            .active_stage
            .as_ref()
            .map_or(0, ResamplingPcmStage::position_ms)
            .min(duration_ms.max(1));
        let progress = if duration_ms > 0 {
            ((position_ms as f64) / (duration_ms as f64)).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        let rms_level = match self.state {
            PlaybackState::Playing => Some(self.rms.level()),
            PlaybackState::Paused
                if self.focus_state != MediaFocusState::YieldedToProjection
                    && self.rms.level() > 0.0 =>
            {
                Some(self.rms.level())
            }
            _ => None,
        };

        PlaybackSnapshot {
            state: self.state,
            focus_state: self.focus_state,
            track_index,
            track,
            position_ms: if duration_ms == 0 { 0 } else { position_ms },
            duration_ms,
            progress,
            rms_level,
            repeat: self.repeat,
            shuffle: self.shuffle,
            duck_db: self.duck_db,
            library_len: self.library.len(),
        }
    }

    // ── Internal Helpers ─────────────────────────────────────────────────────

    fn owns_media_focus(&self) -> bool {
        matches!(
            self.focus_state,
            MediaFocusState::Owned | MediaFocusState::Ducked { .. }
        )
    }

    fn push_hal_cmd(&mut self, cmd: HalCommand) {
        if self.hal_commands.len() >= MAX_HAL_COMMAND_QUEUE {
            self.hal_commands.pop_front();
        }
        self.hal_commands.push_back(cmd);
    }

    fn ensure_media_focus(&mut self) {
        if !self.owns_media_focus() {
            self.push_hal_cmd(HalCommand::SetAudioFocus {
                stream: AudioStream::Media,
                active: true,
            });
        }
        self.focus_state = if self.duck_db > 0 {
            MediaFocusState::Ducked {
                duck_db: self.duck_db,
            }
        } else {
            MediaFocusState::Owned
        };
    }

    fn release_media_focus_if_owned(&mut self) {
        if self.owns_media_focus() {
            self.push_hal_cmd(HalCommand::SetAudioFocus {
                stream: AudioStream::Media,
                active: false,
            });
            self.focus_state = MediaFocusState::Idle;
        }
    }

    fn close_sink_logged(&mut self, context: &str) {
        if let Err(err) = self.sink.close() {
            self.sink_error_count = self.sink_error_count.saturating_add(1);
            let msg = format!("close ({context}): {err}");
            eprintln!("[greenlight-media] sink {msg}");
            self.last_sink_error = Some(msg);
        }
    }

    fn pause_sink_logged(&mut self, context: &str) {
        if let Err(err) = self.sink.pause() {
            self.sink_error_count = self.sink_error_count.saturating_add(1);
            let msg = format!("pause ({context}): {err}");
            eprintln!("[greenlight-media] sink {msg}");
            self.last_sink_error = Some(msg);
        }
    }

    fn abort_playback_and_release_focus(&mut self) {
        self.resume_after_transient = false;
        self.active_stage = None;
        self.close_sink_logged("abort_playback");
        self.rms.reset();
        self.state = PlaybackState::Stopped;
        if self.focus_state == MediaFocusState::YieldedTransient {
            self.focus_state = MediaFocusState::Idle;
        } else {
            self.release_media_focus_if_owned();
        }
    }

    fn open_current_and_start(&mut self) -> Result<(), MediaError> {
        let idx = self.current_track_index().ok_or(MediaError::EmptyLibrary)?;
        let track = self
            .library
            .get(idx)
            .ok_or(MediaError::InvalidTrackIndex(idx))?
            .clone();

        // Fail-closed ordering: open decoder and ALSA sink BEFORE claiming audio focus or Playing.
        let source = match self.factory.open(&track) {
            Ok(s) => s,
            Err(err) => {
                self.abort_playback_and_release_focus();
                return Err(MediaError::Decoder(err));
            }
        };
        let stage = match ResamplingPcmStage::new(source) {
            Ok(st) => st,
            Err(err) => {
                self.abort_playback_and_release_focus();
                return Err(MediaError::Decoder(err));
            }
        };
        if !self.sink.is_open()
            && let Err(err) = self.sink.open(TARGET_SAMPLE_RATE_HZ, TARGET_CHANNELS)
        {
            self.abort_playback_and_release_focus();
            return Err(MediaError::Sink(err));
        }

        self.active_stage = Some(stage);
        self.ensure_media_focus();
        self.state = PlaybackState::Playing;
        Ok(())
    }

    fn handle_track_eof(&mut self) -> Result<PumpOutcome, MediaError> {
        match self.compute_next_order_pos(true) {
            Some(next_pos) => {
                self.order_pos = Some(next_pos);
                self.active_stage = None;
                self.open_current_and_start()?;
                Ok(PumpOutcome::TrackEnded {
                    advanced_to: self.current_track_index(),
                })
            }
            None => {
                self.abort_playback_and_release_focus();
                Ok(PumpOutcome::TrackEnded { advanced_to: None })
            }
        }
    }

    fn compute_next_order_pos(&self, is_eof: bool) -> Option<usize> {
        let len = self.play_order.len();
        if len == 0 {
            return None;
        }
        let cur = self.order_pos?;
        if is_eof && self.repeat == RepeatMode::One {
            return Some(cur);
        }
        if cur + 1 < len {
            Some(cur + 1)
        } else {
            match self.repeat {
                RepeatMode::All => Some(0),
                RepeatMode::One if !is_eof => Some(0),
                RepeatMode::Off | RepeatMode::One => None,
            }
        }
    }

    fn set_order_pos_for_track(&mut self, track_index: usize) {
        if self.play_order.len() != self.library.len() {
            self.rebuild_play_order(Some(track_index));
            return;
        }
        if let Some(pos) = self.play_order.iter().position(|&i| i == track_index) {
            self.order_pos = Some(pos);
        } else {
            self.rebuild_play_order(Some(track_index));
        }
    }

    fn rebuild_play_order(&mut self, anchor_track: Option<usize>) {
        let len = self.library.len();
        if len == 0 {
            self.play_order.clear();
            self.order_pos = None;
            return;
        }

        let mut order: Vec<usize> = (0..len).collect();
        if self.shuffle && len > 1 {
            let mut rng = self.shuffle_seed;
            for i in (1..len).rev() {
                let j = (xorshift64(&mut rng) as usize) % (i + 1);
                order.swap(i, j);
            }
            if let Some(anchor) = anchor_track.filter(|&a| a < len)
                && let Some(pos) = order.iter().position(|&i| i == anchor)
            {
                order.swap(0, pos);
            }
        }

        self.play_order = order;
        self.order_pos = match anchor_track.filter(|&a| a < len) {
            Some(anchor) => self.play_order.iter().position(|&i| i == anchor),
            None => Some(0),
        };
    }

    fn reconcile_after_library_change(&mut self, active_path: Option<&Path>) {
        if self.library.is_empty() {
            self.abort_playback_and_release_focus();
            self.rebuild_play_order(None);
            return;
        }
        match active_path.and_then(|p| self.library.find_by_path(p)) {
            Some(new_idx) => self.rebuild_play_order(Some(new_idx)),
            None => {
                if self.state != PlaybackState::Stopped {
                    self.abort_playback_and_release_focus();
                }
                self.rebuild_play_order(None);
            }
        }
    }
}
