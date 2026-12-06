//! Streaming 48 kHz Stereo PCM Decoder, Linear Resampler & Software Polite-Ducking Scaler.
//!
//! Safety & Audio Architecture Invariants:
//! - Streams audio in small bounded chunks (`DEFAULT_CHUNK_FRAMES = 960` = 20 ms @ 48 kHz);
//!   never loads full audio files into RAM on the 1 GiB CMU.
//! - Native zero-dependency `WavPcmSource` supports 8/16/24/32-bit PCM, IEEE 32-bit float
//!   (sanitizing `NaN`/`Inf` to silence), and `WAVE_FORMAT_EXTENSIBLE`, mono or stereo.
//! - `ResamplingPcmStage` resamples any `8..=384 kHz` source to Mazda's native 48 kHz stereo
//!   `i16` stream with zero per-chunk heap allocations and a zero-copy 48 kHz fast path.
//! - `apply_duck_db_in_place` attenuates ONLY the USB media PCM buffer in software — NEVER
//!   touches the shared TLV320 hardware master DAC volume (preserving Nav/Alerts headroom).

use crate::metadata::{AudioFormat, TrackMetadata};
use crate::scanner::{open_audio_file_within_config, OpenRejectReason, ScannerConfig};
use std::fs::File;
use std::io::{self, Read, Seek, SeekFrom};

/// Native hardware DAC sample rate for Mazda Gen-1 TLV320AIC3106 (48 kHz).
pub const TARGET_SAMPLE_RATE_HZ: u32 = 48_000;
/// Native hardware DAC channel count (interleaved stereo L/R).
pub const TARGET_CHANNELS: u8 = 2;
/// Standard streaming pump chunk: 20 ms @ 48 kHz = 960 stereo frames (1,920 `i16` samples).
pub const DEFAULT_CHUNK_FRAMES: usize = 960;
/// Hard ceiling on frames processed in a single decode/resample call (100 ms @ 48 kHz).
pub const MAX_DECODE_CHUNK_FRAMES: usize = 4_800;
/// Minimum accepted input sample rate (8 kHz).
pub const MIN_SOURCE_SAMPLE_RATE_HZ: u32 = 8_000;
/// Maximum accepted input sample rate (384 kHz).
pub const MAX_SOURCE_SAMPLE_RATE_HZ: u32 = 384_000;

const MAX_RIFF_CHUNKS: usize = 128;
const RESAMPLE_SRC_FRAMES: usize = 1_024;

/// Streaming decoded stereo `i16` PCM source at its native sample rate.
pub trait PcmSource: Send {
    /// Native sample rate of this source in Hz (`8_000..=384_000`).
    fn sample_rate_hz(&self) -> u32;
    /// Total duration of the source in milliseconds.
    fn duration_ms(&self) -> u64;
    /// Current playback cursor in milliseconds.
    fn position_ms(&self) -> u64;
    /// Seek to `target_ms` (clamped to `[0, duration_ms]`), returning the actual position in ms.
    fn seek_ms(&mut self, target_ms: u64) -> io::Result<u64>;
    /// Decode up to `out_interleaved.len() / 2` stereo frames into `out_interleaved`.
    /// Returns the number of stereo frames written (`0` indicates clean EOF).
    fn read_stereo_i16(&mut self, out_interleaved: &mut [i16]) -> io::Result<usize>;
}

/// Pluggable decoder factory turning an indexed [`TrackMetadata`] into a streaming [`PcmSource`].
///
/// Ships with [`BuiltinWavDecoder`] (zero external runtime deps) while providing a clean seam
/// for external or pure-Rust FLAC/MP3 streaming decoders and deterministic test generators.
pub trait PcmSourceFactory: Send {
    fn open(&self, track: &TrackMetadata) -> io::Result<Box<dyn PcmSource>>;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WavSampleEncoding {
    PcmU8,
    PcmS16,
    PcmS24,
    PcmS32,
    Float32,
}

/// Zero-dependency, strictly bounded streaming WAV decoder.
pub struct WavPcmSource<R: Read + Seek + Send> {
    reader: R,
    sample_rate_hz: u32,
    channels: u8,
    block_align: u16,
    encoding: WavSampleEncoding,
    data_start: u64,
    total_frames: u64,
    current_frame: u64,
    raw_scratch: Vec<u8>,
}

impl<R: Read + Seek + Send> WavPcmSource<R> {
    /// Parse RIFF/WAVE headers from `reader` (bounded by `file_len`) and position at frame 0.
    pub fn new(mut reader: R, file_len: u64) -> io::Result<Self> {
        reader.seek(SeekFrom::Start(0))?;
        let mut riff = [0u8; 12];
        reader.read_exact(&mut riff)?;
        if &riff[0..4] != b"RIFF" || &riff[8..12] != b"WAVE" {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "not a valid RIFF/WAVE stream",
            ));
        }

        let mut fmt_parsed = false;
        let mut sample_rate_hz = 0u32;
        let mut channels = 0u8;
        let mut block_align = 0u16;
        let mut encoding = WavSampleEncoding::PcmS16;

        let mut data_start = 0u64;
        let mut data_len = 0u64;
        let mut data_found = false;

        let mut pos = 12u64;
        for _ in 0..MAX_RIFF_CHUNKS {
            if pos.saturating_add(8) > file_len {
                break;
            }
            reader.seek(SeekFrom::Start(pos))?;
            let mut chdr = [0u8; 8];
            if reader.read_exact(&mut chdr).is_err() {
                break;
            }
            let cid = &chdr[0..4];
            let clen = u64::from(u32::from_le_bytes([chdr[4], chdr[5], chdr[6], chdr[7]]));
            let payload_start = pos + 8;
            let available = file_len.saturating_sub(payload_start);
            let bounded_len = clen.min(available);

            match cid {
                b"fmt " if bounded_len >= 16 => {
                    let read_len = bounded_len.min(64) as usize;
                    let mut fmt = [0u8; 64];
                    reader.read_exact(&mut fmt[..read_len])?;

                    let mut fmt_tag = u16::from_le_bytes([fmt[0], fmt[1]]);
                    let ch = u16::from_le_bytes([fmt[2], fmt[3]]);
                    let sr = u32::from_le_bytes([fmt[4], fmt[5], fmt[6], fmt[7]]);
                    let ba = u16::from_le_bytes([fmt[12], fmt[13]]);
                    let bps = u16::from_le_bytes([fmt[14], fmt[15]]);

                    // WAVE_FORMAT_EXTENSIBLE (0xFFFE): validate cbSize >= 22 and the 14-byte
                    // KSDATAFORMAT_SUBTYPE GUID tail before extracting the 2-byte SubFormat tag.
                    const KSDATAFORMAT_SUBTYPE_TAIL: [u8; 14] = [
                        0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38,
                        0x9B, 0x71,
                    ];
                    if fmt_tag == 0xFFFE {
                        if read_len < 40 {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidData,
                                "truncated WAVE_FORMAT_EXTENSIBLE fmt chunk",
                            ));
                        }
                        let cb_size = u16::from_le_bytes([fmt[16], fmt[17]]);
                        if cb_size < 22 || fmt[26..40] != KSDATAFORMAT_SUBTYPE_TAIL {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidData,
                                "unsupported WAVE_FORMAT_EXTENSIBLE SubFormat GUID",
                            ));
                        }
                        fmt_tag = u16::from_le_bytes([fmt[24], fmt[25]]);
                    }

                    if ch != 1 && ch != 2 {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            format!("unsupported WAV channel count: {ch}"),
                        ));
                    }
                    if !(MIN_SOURCE_SAMPLE_RATE_HZ..=MAX_SOURCE_SAMPLE_RATE_HZ).contains(&sr) {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            format!("unsupported WAV sample rate: {sr}"),
                        ));
                    }

                    let enc = match (fmt_tag, bps) {
                        (1, 8) => WavSampleEncoding::PcmU8,
                        (1, 16) => WavSampleEncoding::PcmS16,
                        (1, 24) => WavSampleEncoding::PcmS24,
                        (1, 32) => WavSampleEncoding::PcmS32,
                        (3, 32) => WavSampleEncoding::Float32,
                        _ => {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidData,
                                format!("unsupported WAV format tag={fmt_tag} bits={bps}"),
                            ));
                        }
                    };

                    let expected_bytes_per_frame = ch * (bps / 8);
                    if ba < expected_bytes_per_frame || ba > 32 {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            format!("invalid WAV block_align: {ba}"),
                        ));
                    }

                    sample_rate_hz = sr;
                    channels = ch as u8;
                    block_align = ba;
                    encoding = enc;
                    fmt_parsed = true;
                }
                b"data" => {
                    data_start = payload_start;
                    data_len = bounded_len;
                    data_found = true;
                }
                _ => {}
            }

            if fmt_parsed && data_found {
                break;
            }

            let padded = clen.saturating_add(clen & 1);
            let Some(next_pos) = payload_start.checked_add(padded) else {
                break;
            };
            if next_pos <= pos || next_pos > file_len {
                break;
            }
            pos = next_pos;
        }

        if !fmt_parsed || !data_found || block_align == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "WAV missing required fmt or data chunk",
            ));
        }

        let total_frames = data_len / u64::from(block_align);
        reader.seek(SeekFrom::Start(data_start))?;

        Ok(Self {
            reader,
            sample_rate_hz,
            channels,
            block_align,
            encoding,
            data_start,
            total_frames,
            current_frame: 0,
            raw_scratch: Vec::with_capacity(DEFAULT_CHUNK_FRAMES * usize::from(block_align)),
        })
    }

    fn decode_sample(encoding: WavSampleEncoding, bytes: &[u8]) -> i16 {
        match encoding {
            WavSampleEncoding::PcmU8 => ((i16::from(bytes[0])) - 128) << 8,
            WavSampleEncoding::PcmS16 => i16::from_le_bytes([bytes[0], bytes[1]]),
            WavSampleEncoding::PcmS24 => {
                // Sign-extend 24-bit LE into i32 and shift down to 16-bit.
                let val = (i32::from(bytes[2] as i8) << 16)
                    | (i32::from(bytes[1]) << 8)
                    | i32::from(bytes[0]);
                (val >> 8) as i16
            }
            WavSampleEncoding::PcmS32 => {
                let val = i32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
                (val >> 16) as i16
            }
            WavSampleEncoding::Float32 => {
                let f = f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
                if !f.is_finite() {
                    0
                } else {
                    (f.clamp(-1.0, 1.0) * 32767.0).round() as i16
                }
            }
        }
    }

    fn bytes_per_sample(encoding: WavSampleEncoding) -> usize {
        match encoding {
            WavSampleEncoding::PcmU8 => 1,
            WavSampleEncoding::PcmS16 => 2,
            WavSampleEncoding::PcmS24 => 3,
            WavSampleEncoding::PcmS32 | WavSampleEncoding::Float32 => 4,
        }
    }

    fn frames_to_ms(&self, frames: u64) -> u64 {
        ((u128::from(frames) * 1000) / u128::from(self.sample_rate_hz))
            .min(u128::from(u64::MAX)) as u64
    }
}

impl<R: Read + Seek + Send> PcmSource for WavPcmSource<R> {
    fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    fn duration_ms(&self) -> u64 {
        self.frames_to_ms(self.total_frames)
    }

    fn position_ms(&self) -> u64 {
        self.frames_to_ms(self.current_frame)
    }

    fn seek_ms(&mut self, target_ms: u64) -> io::Result<u64> {
        let target_frame = ((u128::from(target_ms) * u128::from(self.sample_rate_hz)) / 1000)
            .min(u128::from(self.total_frames)) as u64;
        let byte_off = target_frame
            .checked_mul(u64::from(self.block_align))
            .and_then(|o| self.data_start.checked_add(o))
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "seek offset overflow"))?;
        self.reader.seek(SeekFrom::Start(byte_off))?;
        self.current_frame = target_frame;
        Ok(self.position_ms())
    }

    fn read_stereo_i16(&mut self, out_interleaved: &mut [i16]) -> io::Result<usize> {
        let req_frames = (out_interleaved.len() / 2).min(MAX_DECODE_CHUNK_FRAMES);
        if req_frames == 0 || self.current_frame >= self.total_frames {
            return Ok(0);
        }

        let remaining = self.total_frames - self.current_frame;
        let frames_to_read = (req_frames as u64).min(remaining) as usize;
        let ba = usize::from(self.block_align);
        let bytes_needed = frames_to_read * ba;
        self.raw_scratch.resize(bytes_needed, 0);

        let mut total_read = 0usize;
        while total_read < bytes_needed {
            match self.reader.read(&mut self.raw_scratch[total_read..]) {
                Ok(0) => break,
                Ok(n) => total_read += n,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }

        let complete_frames = total_read / ba;
        let bps = Self::bytes_per_sample(self.encoding);
        for f in 0..complete_frames {
            let base = f * ba;
            let left = Self::decode_sample(self.encoding, &self.raw_scratch[base..base + bps]);
            let right = if self.channels == 2 {
                Self::decode_sample(
                    self.encoding,
                    &self.raw_scratch[base + bps..base + 2 * bps],
                )
            } else {
                left
            };
            out_interleaved[f * 2] = left;
            out_interleaved[f * 2 + 1] = right;
        }

        self.current_frame += complete_frames as u64;
        Ok(complete_frames)
    }
}

/// Streaming linear resampler adapting any `8..=384 kHz` [`PcmSource`] to Mazda's native
/// 48 kHz stereo `i16` output with zero per-chunk heap allocations.
pub struct ResamplingPcmStage {
    source: Box<dyn PcmSource>,
    src_rate: u32,
    step: f64,
    src_buf: Vec<i16>,
    src_frames: usize,
    src_pos: f64,
    src_eof: bool,
}

impl ResamplingPcmStage {
    pub fn new(source: Box<dyn PcmSource>) -> io::Result<Self> {
        let src_rate = source.sample_rate_hz();
        if !(MIN_SOURCE_SAMPLE_RATE_HZ..=MAX_SOURCE_SAMPLE_RATE_HZ).contains(&src_rate) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("source sample rate out of bounds: {src_rate} Hz"),
            ));
        }
        let step = f64::from(src_rate) / f64::from(TARGET_SAMPLE_RATE_HZ);
        let src_buf = if src_rate == TARGET_SAMPLE_RATE_HZ {
            Vec::new()
        } else {
            vec![0i16; RESAMPLE_SRC_FRAMES * 2]
        };
        Ok(Self {
            source,
            src_rate,
            step,
            src_buf,
            src_frames: 0,
            src_pos: 0.0,
            src_eof: false,
        })
    }

    pub fn source_sample_rate_hz(&self) -> u32 {
        self.src_rate
    }

    pub fn duration_ms(&self) -> u64 {
        self.source.duration_ms()
    }

    pub fn position_ms(&self) -> u64 {
        if self.src_rate == TARGET_SAMPLE_RATE_HZ {
            return self.source.position_ms();
        }
        let buffered_frames = (self.src_frames as f64 - self.src_pos).max(0.0) as u64;
        let buffered_ms = (u128::from(buffered_frames) * 1000 / u128::from(self.src_rate)) as u64;
        self.source.position_ms().saturating_sub(buffered_ms)
    }

    pub fn seek_ms(&mut self, target_ms: u64) -> io::Result<u64> {
        let actual = self.source.seek_ms(target_ms)?;
        self.src_frames = 0;
        self.src_pos = 0.0;
        self.src_eof = false;
        Ok(actual)
    }

    /// Read up to `out_interleaved.len() / 2` stereo frames at 48,000 Hz.
    /// Returns the number of stereo frames written (`0` = EOF).
    pub fn read_48k_stereo_i16(&mut self, out_interleaved: &mut [i16]) -> io::Result<usize> {
        let max_frames = (out_interleaved.len() / 2).min(MAX_DECODE_CHUNK_FRAMES);
        if max_frames == 0 {
            return Ok(0);
        }

        // Zero-overhead fast path for native 48 kHz tracks.
        if self.src_rate == TARGET_SAMPLE_RATE_HZ {
            return self
                .source
                .read_stereo_i16(&mut out_interleaved[..max_frames * 2]);
        }

        let mut written = 0usize;
        while written < max_frames {
            let mut idx = self.src_pos.floor() as usize;

            if idx + 1 >= self.src_frames && !self.src_eof {
                let keep_from = idx.min(self.src_frames);
                let remaining = self.src_frames - keep_from;
                if keep_from > 0 && remaining > 0 {
                    self.src_buf
                        .copy_within(keep_from * 2..self.src_frames * 2, 0);
                }
                self.src_frames = remaining;
                self.src_pos = (self.src_pos - keep_from as f64).max(0.0);

                let space = RESAMPLE_SRC_FRAMES - self.src_frames;
                if space > 0 {
                    let read_frames = self.source.read_stereo_i16(
                        &mut self.src_buf[self.src_frames * 2..(self.src_frames + space) * 2],
                    )?;
                    if read_frames == 0 {
                        self.src_eof = true;
                    } else {
                        self.src_frames += read_frames;
                    }
                }
                idx = self.src_pos.floor() as usize;
            }

            if idx + 1 < self.src_frames {
                let frac = (self.src_pos - idx as f64).clamp(0.0, 1.0);
                let l0 = f64::from(self.src_buf[idx * 2]);
                let r0 = f64::from(self.src_buf[idx * 2 + 1]);
                let l1 = f64::from(self.src_buf[(idx + 1) * 2]);
                let r1 = f64::from(self.src_buf[(idx + 1) * 2 + 1]);

                out_interleaved[written * 2] =
                    (l0 + (l1 - l0) * frac).round().clamp(-32768.0, 32767.0) as i16;
                out_interleaved[written * 2 + 1] =
                    (r0 + (r1 - r0) * frac).round().clamp(-32768.0, 32767.0) as i16;
                written += 1;
                self.src_pos += self.step;
            } else if self.src_eof {
                if idx < self.src_frames {
                    out_interleaved[written * 2] = self.src_buf[idx * 2];
                    out_interleaved[written * 2 + 1] = self.src_buf[idx * 2 + 1];
                    written += 1;
                    self.src_pos = self.src_frames as f64;
                }
                break;
            }
        }

        Ok(written)
    }
}

/// Apply software polite-ducking attenuation (`0..=60` dB) directly to the USB media PCM buffer
/// using deterministic Q15 fixed-point scaling (never touches shared TLV320 master DAC volume).
pub fn apply_duck_db_in_place(pcm: &mut [i16], duck_db: u8) {
    if duck_db == 0 || pcm.is_empty() {
        return;
    }
    if duck_db >= 60 {
        pcm.fill(0);
        return;
    }
    let gain = 10.0_f64.powf(-f64::from(duck_db) / 20.0);
    let gain_q15 = (gain * 32768.0).round().clamp(0.0, 32768.0) as i32;
    for sample in pcm.iter_mut() {
        let scaled = (i32::from(*sample) * gain_q15) >> 15;
        *sample = scaled.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
    }
}

/// Built-in zero-dependency decoder factory opening WAV files safely under [`ScannerConfig`]
/// (enforcing allowed USB mount prefixes, intermediate directory `O_NOFOLLOW`, distinct mount
/// device boundary, and same-filesystem `st_dev` isolation).
#[derive(Debug, Clone, Default)]
pub struct BuiltinWavDecoder {
    scanner_config: ScannerConfig,
}

impl BuiltinWavDecoder {
    pub fn with_config(scanner_config: ScannerConfig) -> Self {
        Self { scanner_config }
    }

    pub fn scanner_config(&self) -> &ScannerConfig {
        &self.scanner_config
    }
}

impl PcmSourceFactory for BuiltinWavDecoder {
    fn open(&self, track: &TrackMetadata) -> io::Result<Box<dyn PcmSource>> {
        match track.format {
            AudioFormat::Wav => {
                let (file, file_len) =
                    match open_audio_file_within_config(&track.path, &self.scanner_config)? {
                        Ok(pair) => pair,
                        Err(OpenRejectReason::Symlink) => {
                            return Err(io::Error::new(
                                io::ErrorKind::PermissionDenied,
                                "refusing to open symlink audio path",
                            ));
                        }
                        Err(OpenRejectReason::NonRegular) => {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidInput,
                                "refusing to open non-regular audio path",
                            ));
                        }
                        Err(OpenRejectReason::CrossDevice) => {
                            return Err(io::Error::new(
                                io::ErrorKind::PermissionDenied,
                                "audio path crossed filesystem boundary",
                            ));
                        }
                        Err(OpenRejectReason::Empty) => {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidInput,
                                "audio file is empty",
                            ));
                        }
                        Err(OpenRejectReason::Oversized) => {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidInput,
                                "audio file exceeds maximum allowed size",
                            ));
                        }
                    };
                let src: WavPcmSource<File> = WavPcmSource::new(file, file_len)?;
                Ok(Box::new(src))
            }
            AudioFormat::Flac | AudioFormat::Mp3 => Err(io::Error::new(
                io::ErrorKind::Unsupported,
                format!(
                    "{} metadata indexed natively; attach a codec PcmSourceFactory for streaming PCM decode",
                    track.format.label()
                ),
            )),
        }
    }
}

/// Deterministic in-memory PCM generator for headless unit/integration tests and bench diagnostics.
#[derive(Debug, Clone)]
pub struct StaticPcmSource {
    sample_rate_hz: u32,
    total_frames: u64,
    current_frame: u64,
    freq_hz: f64,
    amplitude: f64,
}

impl StaticPcmSource {
    /// Generate a stereo sine wave at `freq_hz` with peak amplitude `amplitude` (`0.0..=1.0`).
    pub fn sine(sample_rate_hz: u32, duration_ms: u64, freq_hz: f64, amplitude: f64) -> Self {
        let sr = sample_rate_hz.clamp(MIN_SOURCE_SAMPLE_RATE_HZ, MAX_SOURCE_SAMPLE_RATE_HZ);
        let total_frames = ((u128::from(duration_ms) * u128::from(sr)) / 1000) as u64;
        let amp = if amplitude.is_finite() {
            amplitude.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let freq = if freq_hz.is_finite() && freq_hz >= 0.0 {
            freq_hz
        } else {
            0.0
        };
        Self {
            sample_rate_hz: sr,
            total_frames,
            current_frame: 0,
            freq_hz: freq,
            amplitude: amp,
        }
    }

    pub fn silence(sample_rate_hz: u32, duration_ms: u64) -> Self {
        Self::sine(sample_rate_hz, duration_ms, 0.0, 0.0)
    }
}

impl PcmSource for StaticPcmSource {
    fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    fn duration_ms(&self) -> u64 {
        ((u128::from(self.total_frames) * 1000) / u128::from(self.sample_rate_hz)) as u64
    }

    fn position_ms(&self) -> u64 {
        ((u128::from(self.current_frame) * 1000) / u128::from(self.sample_rate_hz)) as u64
    }

    fn seek_ms(&mut self, target_ms: u64) -> io::Result<u64> {
        let frame = ((u128::from(target_ms) * u128::from(self.sample_rate_hz)) / 1000)
            .min(u128::from(self.total_frames)) as u64;
        self.current_frame = frame;
        Ok(self.position_ms())
    }

    fn read_stereo_i16(&mut self, out_interleaved: &mut [i16]) -> io::Result<usize> {
        let max_frames = (out_interleaved.len() / 2).min(MAX_DECODE_CHUNK_FRAMES);
        let remaining = self.total_frames.saturating_sub(self.current_frame);
        let count = (max_frames as u64).min(remaining) as usize;
        let two_pi = std::f64::consts::TAU;
        let sr = f64::from(self.sample_rate_hz);

        for i in 0..count {
            let t = (self.current_frame + i as u64) as f64 / sr;
            let sample = if self.amplitude == 0.0 {
                0i16
            } else {
                let s = (two_pi * self.freq_hz * t).sin() * self.amplitude * 32767.0;
                s.round().clamp(-32768.0, 32767.0) as i16
            };
            out_interleaved[i * 2] = sample;
            out_interleaved[i * 2 + 1] = sample;
        }
        self.current_frame += count as u64;
        Ok(count)
    }
}
