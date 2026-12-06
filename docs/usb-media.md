# Native USB Audio Library, Metadata Parser & Live Silk-Wave RMS Engine (`greenlight-media`)

> **Status:** Implemented (GitHub Issue `#20`) · **Layer:** Layer 2 (Vehicle-Agnostic Application & Core Engine) · **External Crates Added:** `0`

`crates/greenlight-media` replaces the prototype flat-directory `aplay` stub with a production, zero-brick, memory-bounded USB audio library, metadata/tag parser, 48 kHz streaming PCM playback controller, and real-time smoothed RMS envelope engine feeding Kodo Obsidian's `ExternalAudioRms` silk visualizer.

---

## 1. Architecture Overview

```mermaid
flowchart LR
    USB["Removable USB (/dev/sd*)"] -->|"parse_proc_mounts + UsbMountWatcher"| GATE["Zero-Brick Policy Gate"]
    GATE -->|"scan_mount_root (O_NOFOLLOW + st_dev)"| META["Bounded Metadata Parser (WAV / FLAC / MP3)"]
    META --> LIB["Multi-Port MediaLibrary"]
    LIB --> CTRL["PlaybackController"]
    CTRL -->|"PcmSourceFactory (BuiltinWavDecoder)"| DEC["WavPcmSource / Codec Plugin"]
    DEC -->|"ResamplingPcmStage -> 48 kHz S16_LE Stereo"| DUCK["apply_duck_db_in_place (Software Only)"]
    DUCK --> RMS["SilkRmsAnalyzer (0.0..=1.0)"]
    DUCK --> SINK["AudioOutSink (AlsaPipeSink / MockAudioSink)"]
    RMS -->|"PlaybackSnapshot.rms_level"| KODO["Kodo Obsidian ExternalAudioRms"]
    CTRL -->|"CarCommand::Audio (AudioStream::Media)"| HAL["greenlight-hal Focus Router"]
```

### Layer-2 Purity
- Depends ONLY on `greenlight-hal`, `serde`, `serde_json`, and `libc` (`cfg(unix)`).
- Contains **zero** vehicle-specific hardware code (`greenlight-hal-mazda-gen1` is never imported), zero `/dev/mem` or `/dev/dri/card0` access, and zero third-party audio/tag crate bloat.

---

## 2. Zero-Brick Removable USB Scanner (`scanner.rs`)

Because Greenlight OS boots live on Mazda Gen-1 CMUs with internal eMMC/NOR/NAND partitions (`AGENTS.md` Pillar #1), `greenlight-media` enforces strict read-only removable-USB isolation:

1. **`/proc/mounts` Policy Gate (`parse_proc_mounts`, `is_forbidden_internal_device`, `is_safe_removable_usb_mount`):**
   - Strictly bounded reads (`MAX_PROC_MOUNTS_BYTES = 256 KiB`, `MAX_MOUNT_LINES = 256`) with Linux octal unescaping (`\040`, `\011`, `\012`, `\134`) rejecting NUL and control characters.
   - **Hard-rejects** all internal flash/virtual devices (`/dev/mtd*`, `/dev/mmcblk*`, `/dev/ubi*`, `/dev/nand*`, `/dev/nvme*`, `/dev/loop*`, `/dev/dm-*`, `/dev/mapper/*`, `/dev/ram*`, `/dev/zram*`, `/dev/root`, `/dev/disk*`).
   - **Allowlists** ONLY `/dev/sd[a-z][1-99]?` devices formatted with removable filesystems (`vfat`, `exfat`, `ntfs`, `ntfs3`, `fuseblk`, `ext2`, `ext3`, `ext4`, `iso9660`, `udf`) mounted under `DEFAULT_ALLOWED_MOUNT_PREFIXES` (`/mnt/usb`, `/mnt/usb0`, `/mnt/usb1`, `/media`, `/run/media`).
   - `UsbMountWatcher` collapses ALL `/proc/mounts` lines into the topmost VFS mount per path *before* filtering (so an internal flash/tmpfs over-mount strictly evicts any shadowed USB entry), fails closed if `/proc/mounts` exceeds `MAX_PROC_MOUNTS_BYTES` or `MAX_MOUNT_LINES`, and tracks both Mazda Gen-1 USB ports cleanly.
   - `ScannerConfig::mazda_default()` enables `require_distinct_mount_dev = true`, verifying `root st_dev != parent st_dev` on Unix so unmounted mountpoints on rootfs are never indexed.

2. **Bounded, Symlink- & TOCTOU-Safe Traversal (`scan_mount_root`, `open_file_nofollow_regular`):**
   - Hard ceilings protect the 1 GiB CMU from adversarial USB sticks: `MAX_DEPTH_HARD_CAP = 16`, `MAX_DIRS_HARD_CAP = 4_096`, `MAX_ENTRIES_PER_DIR = 4_096`, `MAX_TRACKS_HARD_CAP = 10_000`, `MAX_FILE_BYTES_HARD_CAP = 2 GiB`.
   - On Unix, opens audio files with `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC` and directories with `O_NOFOLLOW | O_DIRECTORY | O_CLOEXEC`, followed by `fstat` verification requiring `S_IFREG` (rejecting FIFOs, sockets, and device nodes without blocking!) and identical `st_dev` (preventing bind-mount escapes onto internal storage).
   - Automatically skips dotfiles, macOS AppleDouble (`._*`) resource forks, and OS metadata directories (`System Volume Information`, `$RECYCLE.BIN`, `LOST.DIR`, `lost+found`).

---

## 3. Bounded Audio Metadata Parser (`metadata.rs`)

`parse_metadata_from_reader` parses real binary containers with a hard per-file read budget of **`MAX_TAG_READ_BYTES = 256 KiB`** (zero `fs::read()` calls):

| Format | Headers & Tags Parsed | Oversized Art Handling | Badge Example |
| :--- | :--- | :--- | :--- |
| **WAV** (`AudioFormat::Wav`) | `RIFF`/`WAVE`, `fmt `, `data`, `LIST`/`INFO` (`INAM`, `IART`, `IPRD`, `ICRD`, `ITRK`/`IPRT`) | Bounded chunk skip (`MAX_RIFF_CHUNKS = 128`) | `24-BIT · WAV` |
| **FLAC** (`AudioFormat::Flac`) | `fLaC`, `STREAMINFO` (exact sample rate, channels, bit depth, total samples), `VORBIS_COMMENT` (`TITLE`, `ARTIST`, `ALBUM`, `TRACKNUMBER`, `DATE`/`YEAR`) | Skips `PICTURE` / `PADDING` blocks via `Seek` without allocating | `24-BIT · FLAC` |
| **MP3** (`AudioFormat::Mp3`) | `ID3v2.2` / `v2.3` / `v2.4` (Latin-1, UTF-16 BOM, UTF-16BE, UTF-8, v2.4 DLI), MPEG-1/2/2.5 Layer III sync frame + `Xing`/`Info` VBR frame counts, `ID3v1` trailing fallback | Skips `APIC` / binary frames via `Seek` without allocating | `320 KBPS · MP3` |

All tag strings pass through `sanitize_tag_string`, stripping control characters and truncating cleanly on UTF-8 character boundaries to `<= MAX_TAG_STRING_BYTES = 128` bytes, falling back gracefully to the filename stem (`"Unknown Artist"` / `"Unknown Album"`).

---

## 4. Streaming 48 kHz PCM, Polite Ducking & Silk RMS (`pcm.rs`, `rms.rs`, `sink.rs`)

- **Streaming Decoder (`WavPcmSource` & `PcmSourceFactory`):**
  - Streams WAV files in 20 ms chunks (`DEFAULT_CHUNK_FRAMES = 960` stereo frames @ 48 kHz) supporting 8/16/24/32-bit PCM, IEEE 32-bit float (sanitizing `NaN`/`Inf` to `0`), and `WAVE_FORMAT_EXTENSIBLE`, mono or stereo, with sample-accurate `seek_ms`.
  - `BuiltinWavDecoder` enforces the full `ScannerConfig` policy at playback open time (`open_audio_file_within_config`: allowed prefixes, intermediate directory `O_NOFOLLOW`, distinct mount device boundary, same `st_dev`, and `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`) to close scan-to-play symlink/TOCTOU races.
  - Custom codecs (e.g., streaming FLAC/MP3 decoders) plug cleanly into `PcmSourceFactory`; tests use `StaticPcmSource`.
- **Zero-Alloc Resampler (`ResamplingPcmStage`):**
  - Native 48 kHz tracks take a zero-copy fast path.
  - Any `8..=384 kHz` track (e.g., 44.1 kHz CD audio or 96 kHz studio masters) is linearly resampled to `TARGET_SAMPLE_RATE_HZ = 48_000` stereo `i16` with click-free chunk overlap and zero per-chunk allocations.
- **Software-Only Polite Ducking (`apply_duck_db_in_place`):**
  - Attenuates ONLY the USB media PCM buffer (`0..=60` dB) using deterministic Q15 fixed-point scaling. Never touches the shared TLV320AIC3106 hardware master DAC volume, keeping turn-by-turn Nav prompts and safety alerts at full clarity.
- **Real-Time Silk-Wave RMS (`SilkRmsAnalyzer`):**
  - Computes perceptual dBFS (`noise_floor_db = -54.0` to `headroom_db = -3.0`) in `f64` (immune to `i16::MIN` overflow) with asymmetric exponential attack (`0.45`) / release (`0.15`) smoothing and zero heap allocations.
  - Guarantees finite output in `0.0..=1.0`, converging smoothly to `0.0` via `decay_to_silence()` when paused, and reporting `None` in `PlaybackSnapshot.rms_level` when stopped or yielded to projection.
- **ALSA Output Sink (`AudioOutSink`, `AlsaPipeSink`, `MockAudioSink`):**
  - `AlsaConfig::validate_device` prevents `aplay` argument injection (rejects leading `-`, shell/control characters, or `> 64`-byte names).
  - `AlsaPipeSink` spawns `/usr/bin/aplay` (or `/bin/aplay`, never untrusted `PATH` lookup) directly with clamped timing (`buffer_time_us >= 2 * period_time_us`), writes bounded `<= 8 KiB` chunks, respawns seamlessly on `flush()` when open (preserving live playback across seek & smart `prev_track`), and reaps child processes deterministically on `pause()`, `close()`, and `Drop` (zero zombies).

---

## 5. Playback Controller & Audio-Focus Discipline (`player.rs`)

`PlaybackController<S, F>` manages multi-port `MediaLibrary` state, automotive transport controls (`play`, `pause`, `toggle_play_pause`, `stop`, `select_track`, `next_track`, smart `prev_track` with 3 s restart threshold `SMART_PREV_RESTART_MS`, `seek_ms`, `seek_relative_ms`, `RepeatMode::{Off, All, One}`, deterministic `xorshift64` Fisher-Yates `set_shuffle`), and strict audio-focus ownership:

- **Fail-Closed Acquisition:** Opens the decoder and ALSA sink *before* claiming `MediaFocusState::Owned` or emitting `CarCommand::Audio(AudioCommand::RequestFocus { stream: AudioStream::Media })`.
- **Projection Yield (`yield_to_projection`):** Immediately closes the hardware ALSA sink and transitions to `MediaFocusState::YieldedToProjection` **without** emitting `ReleaseFocus { stream: AudioStream::Media }` so CarPlay or Wireless Android Auto retains active focus undisturbed.
- **Transient Interruption (`on_transient_focus_lost` / `on_transient_focus_regained`):** Pauses and releases focus during Bluetooth HFP calls/voice prompts and automatically resumes ONLY if USB was actively playing prior to the interruption.
- **Multi-Port Hot-Unmount (`on_mount_unmounted`):** Unplugging USB Port 1 stops playback and releases focus cleanly if the active track resided on Port 1, while leaving active playback on USB Port 2 completely uninterrupted.
- **Fault Recovery:** Any decoder or ALSA I/O error inside `pump_chunk()` aborts playback, closes the sink, zeros RMS, and releases owned `AudioStream::Media` focus without leaking state.

---

## 6. Daemon Integration Seam (Next Track)

When wiring `greenlight-media` into `crates/greenlight-daemon`:
1. Poll `UsbMountWatcher::poll_system_mounts()` on a background scanner worker; run `scan_mount_root()` on newly mounted removable roots and feed results to `PlaybackController::upsert_mount_tracks` / `on_mount_unmounted`.
2. Drive `PlaybackController::pump_chunk()` on a 20 ms audio thread backed by `AlsaPipeSink::new(AlsaConfig::mazda_tlv320())`.
3. Forward `PlaybackController::drain_hal_commands()` to `CarHal::send_command(...)`.
4. Forward `PlaybackSnapshot::rms_level` into `KodoInput::ExternalAudioRms(snapshot.rms_level)` and map `TrackMetadata` fields (`title`, `artist`, `album`, `duration_ms`, `format_badge`) directly onto Kodo Obsidian's `UsbTrack` UI model.
5. Call `yield_to_projection()` whenever `ProjectionSwitcher` activates CarPlay or Wireless Android Auto.
