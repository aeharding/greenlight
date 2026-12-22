//! `greenlight-media`: Native USB Audio Library, Metadata Parser & Live Silk-Wave RMS Engine.
//!
//! Zero-brick, zero-bloat Layer-2 audio subsystem for Greenlight OS (GitHub Issue #20):
//! - [`scanner`]: Read-only removable USB mount watcher & bounded `O_NOFOLLOW` filesystem scanner
//!   that strictly rejects internal flash/eMMC/NOR/NAND/UBI devices (`/dev/mtd*`, `/dev/mmcblk*`,
//!   `/dev/ubi*`).
//! - [`metadata`]: Strictly bounded (`<= 256 KiB`) WAV RIFF/INFO, FLAC `STREAMINFO`/`VORBIS_COMMENT`,
//!   and MP3 `ID3v2.2/2.3/2.4` + MPEG Layer III + Xing VBR + `ID3v1` metadata parser.
//! - [`pcm`]: Streaming 48 kHz stereo PCM decoder (`WavPcmSource` + pluggable `PcmSourceFactory`),
//!   zero-alloc linear resampler (`ResamplingPcmStage`), and software-only polite ducking.
//! - [`rms`]: Real-time smoothed perceptual RMS envelope engine (`SilkRmsAnalyzer`) emitting finite
//!   `0.0..=1.0` values for Kodo Obsidian's `ExternalAudioRms` silk visualizer.
//! - [`sink`]: Testable 48 kHz stereo `AudioOutSink` trait, argument-injection-safe `AlsaPipeSink`
//!   (reaping child processes cleanly), and fault-injectable `MockAudioSink`.
//! - [`player`]: Full automotive transport & multi-port library controller (`PlaybackController`)
//!   with leak-free `AudioStream::Media` focus yield for CarPlay, Android Auto, Nav, and HFP calls.

pub mod metadata;
pub mod pcm;
pub mod player;
pub mod rms;
pub mod scanner;
pub mod sink;

pub use metadata::{
    AudioFormat, MAX_TAG_READ_BYTES, MAX_TAG_STRING_BYTES, TrackMetadata,
    parse_metadata_from_reader, sanitize_tag_string,
};
pub use pcm::{
    BuiltinWavDecoder, DEFAULT_CHUNK_FRAMES, MAX_DECODE_CHUNK_FRAMES, MAX_SOURCE_SAMPLE_RATE_HZ,
    MIN_SOURCE_SAMPLE_RATE_HZ, PcmSource, PcmSourceFactory, ResamplingPcmStage, StaticPcmSource,
    TARGET_CHANNELS, TARGET_SAMPLE_RATE_HZ, WavPcmSource, apply_duck_db_in_place,
};
pub use player::{
    MAX_HAL_COMMAND_QUEUE, MAX_POLITE_DUCK_DB, MediaError, MediaFocusState, MediaLibrary,
    PlaybackController, PlaybackSnapshot, PlaybackState, PumpOutcome, RepeatMode,
    SMART_PREV_RESTART_MS,
};
pub use rms::{RmsConfig, SilkRmsAnalyzer};
pub use scanner::{
    DEFAULT_ALLOWED_MOUNT_PREFIXES, MAX_DEPTH_HARD_CAP, MAX_DIRS_HARD_CAP, MAX_ENTRIES_PER_DIR,
    MAX_FILE_BYTES_HARD_CAP, MAX_MOUNT_LINES, MAX_PROC_MOUNTS_BYTES, MAX_TRACKS_HARD_CAP,
    MountDelta, MountEntry, OpenRejectReason, ScanReport, ScannerConfig, UsbMountWatcher,
    is_forbidden_internal_device, is_safe_removable_usb_mount, open_audio_file_within_config,
    open_file_nofollow_regular, parse_proc_mounts, scan_mount_root,
};
pub use sink::{
    AlsaConfig, AlsaPipeSink, AudioOutSink, DEFAULT_MOCK_CAPTURE_CAPACITY, MAX_ALSA_DEVICE_LEN,
    MockAudioSink,
};
