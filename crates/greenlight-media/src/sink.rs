//! Testable 48 kHz Stereo ALSA Audio Output Sink Trait, `aplay` Pipe Sink & Mock Sink.
//!
//! Safety & Embedded CMU Invariants:
//! - Strictly validates ALSA device names (no leading `-` or shell metacharacters, `<= 64`
//!   ASCII chars) to prevent `aplay` argument injection.
//! - Uses direct `Command::args` (never invokes a shell).
//! - Cleanly closes stdin and reaps child processes in `flush()`, `close()`, and `Drop` so
//!   zero zombie `aplay` processes can accumulate across track switches or USB hot-unmounts.
//! - `MockAudioSink` provides bounded sample capture + fault injection for deterministic testing.

use crate::pcm::{TARGET_CHANNELS, TARGET_SAMPLE_RATE_HZ};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::io::{self, Write};
use std::process::{Child, ChildStdin, Command, Stdio};

/// Hard cap on ALSA device identifier length.
pub const MAX_ALSA_DEVICE_LEN: usize = 64;
/// Default bounded capture ring size in [`MockAudioSink`] (2 seconds @ 48 kHz stereo = 192k samples).
pub const DEFAULT_MOCK_CAPTURE_CAPACITY: usize = 48_000 * 2 * 2;

/// Output PCM stream sink abstraction (48 kHz stereo signed 16-bit LE).
pub trait AudioOutSink: Send {
    fn open(&mut self, sample_rate_hz: u32, channels: u8) -> io::Result<()>;
    /// Write interleaved stereo `i16` samples, returning the number of stereo frames written.
    fn write_interleaved_i16(&mut self, samples: &[i16]) -> io::Result<usize>;
    fn pause(&mut self) -> io::Result<()>;
    fn flush(&mut self) -> io::Result<()>;
    fn close(&mut self) -> io::Result<()>;
    fn is_open(&self) -> bool;
}

/// Configuration for [`AlsaPipeSink`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AlsaConfig {
    pub device: String,
    pub period_time_us: u32,
    pub buffer_time_us: u32,
}

impl Default for AlsaConfig {
    fn default() -> Self {
        Self::mazda_tlv320()
    }
}

impl AlsaConfig {
    /// Default Mazda Gen-1 TLV320AIC3106 direct hardware PCM device (`hw:0,0`) matching
    /// Greenlight OS's 48 kHz S16_LE stereo pipeline.
    pub fn mazda_tlv320() -> Self {
        Self {
            device: "hw:0,0".into(),
            period_time_us: 20_000,
            buffer_time_us: 120_000,
        }
    }

    pub fn new(device: impl Into<String>) -> Self {
        Self {
            device: device.into(),
            ..Self::mazda_tlv320()
        }
    }

    /// Return clamped `(period_time_us, buffer_time_us)` guaranteeing `buffer_time_us >= 2 * period_time_us`.
    pub fn effective_timing_us(&self) -> (u32, u32) {
        let period_us = self.period_time_us.clamp(5_000, 200_000);
        let min_buffer_us = period_us.saturating_mul(2);
        let buffer_us = self.buffer_time_us.clamp(min_buffer_us, 500_000);
        (period_us, buffer_us)
    }

    /// Validate ALSA device identifier against argument injection and illegal characters.
    pub fn validate_device(device: &str) -> io::Result<()> {
        if device.is_empty() || device.len() > MAX_ALSA_DEVICE_LEN {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "ALSA device name must be 1..=64 ASCII characters",
            ));
        }
        if device.starts_with('-') {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "ALSA device name must not start with '-'",
            ));
        }
        let valid = device.bytes().all(|b| {
            b.is_ascii_alphanumeric() || matches!(b, b':' | b',' | b'_' | b'.' | b'=' | b'-')
        });
        if !valid {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "ALSA device name contains disallowed characters",
            ));
        }
        Ok(())
    }
}

/// Explicit absolute candidate paths for `aplay` (never searches untrusted `PATH`).
const APLAY_BINARY_CANDIDATES: &[&str] = &["/usr/bin/aplay", "/bin/aplay"];

/// Production ALSA raw PCM pipe sink streaming 48 kHz S16_LE stereo into `aplay`.
pub struct AlsaPipeSink {
    config: AlsaConfig,
    active_sample_rate: u32,
    active_channels: u8,
    child: Option<Child>,
    stdin: Option<ChildStdin>,
    byte_buf: Vec<u8>,
}

impl AlsaPipeSink {
    pub fn new(config: AlsaConfig) -> io::Result<Self> {
        AlsaConfig::validate_device(&config.device)?;
        Ok(Self {
            config,
            active_sample_rate: TARGET_SAMPLE_RATE_HZ,
            active_channels: TARGET_CHANNELS,
            child: None,
            stdin: None,
            byte_buf: Vec::with_capacity(960 * 4),
        })
    }

    pub fn config(&self) -> &AlsaConfig {
        &self.config
    }

    fn is_already_exited_kill_err(err: &io::Error) -> bool {
        if err.kind() == io::ErrorKind::InvalidInput {
            return true;
        }
        #[cfg(unix)]
        if err.raw_os_error() == Some(libc::ESRCH) {
            return true;
        }
        false
    }

    fn terminate_child(&mut self, force_kill: bool) -> io::Result<()> {
        // Close stdin first so `aplay` sees EOF immediately.
        drop(self.stdin.take());
        if let Some(mut child) = self.child.take() {
            let mut kill_err: Option<io::Error> = None;
            let needs_kill = if force_kill {
                true
            } else {
                match child.try_wait() {
                    Ok(Some(_)) => false,
                    Ok(None) => true,
                    Err(err) => {
                        kill_err = Some(err);
                        true
                    }
                }
            };
            if needs_kill
                && let Err(err) = child.kill()
                && !Self::is_already_exited_kill_err(&err)
                && kill_err.is_none()
            {
                kill_err = Some(err);
            }
            if let Err(err) = child.wait() {
                return Err(kill_err.unwrap_or(err));
            }
            if let Some(err) = kill_err {
                return Err(err);
            }
        }
        Ok(())
    }

    fn spawn_aplay(&self, sample_rate_hz: u32, channels: u8) -> io::Result<Child> {
        let rate_str = sample_rate_hz.to_string();
        let ch_str = channels.to_string();
        let (period_us, buffer_us) = self.config.effective_timing_us();
        let period_str = period_us.to_string();
        let buffer_str = buffer_us.to_string();

        let args = [
            "-q",
            "-D",
            self.config.device.as_str(),
            "-t",
            "raw",
            "-f",
            "S16_LE",
            "-c",
            ch_str.as_str(),
            "-r",
            rate_str.as_str(),
            "--period-time",
            period_str.as_str(),
            "--buffer-time",
            buffer_str.as_str(),
        ];

        let mut last_err = None;
        for bin in APLAY_BINARY_CANDIDATES {
            match Command::new(bin)
                .args(args)
                .stdin(Stdio::piped())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
            {
                Ok(child) => return Ok(child),
                Err(err) if err.kind() == io::ErrorKind::NotFound => {
                    last_err = Some(err);
                }
                Err(err) => return Err(err),
            }
        }
        Err(last_err.unwrap_or_else(|| {
            io::Error::new(
                io::ErrorKind::NotFound,
                "aplay binary not found at /usr/bin/aplay or /bin/aplay",
            )
        }))
    }
}

impl AudioOutSink for AlsaPipeSink {
    fn open(&mut self, sample_rate_hz: u32, channels: u8) -> io::Result<()> {
        AlsaConfig::validate_device(&self.config.device)?;
        if sample_rate_hz != TARGET_SAMPLE_RATE_HZ || channels != TARGET_CHANNELS {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "AlsaPipeSink requires {TARGET_SAMPLE_RATE_HZ} Hz / {TARGET_CHANNELS} ch, got {sample_rate_hz} Hz / {channels} ch"
                ),
            ));
        }
        if let Err(err) = self.terminate_child(true) {
            eprintln!("[greenlight-media] AlsaPipeSink reap warning during open: {err}");
        }
        let mut child = self.spawn_aplay(sample_rate_hz, channels)?;
        let stdin = child.stdin.take().ok_or_else(|| {
            if let Err(err) = child.kill()
                && !Self::is_already_exited_kill_err(&err)
            {
                eprintln!(
                    "[greenlight-media] AlsaPipeSink kill warning after stdin missing: {err}"
                );
            }
            if let Err(err) = child.wait() {
                eprintln!(
                    "[greenlight-media] AlsaPipeSink wait warning after stdin missing: {err}"
                );
            }
            io::Error::other("aplay stdin pipe unavailable")
        })?;
        self.active_sample_rate = sample_rate_hz;
        self.active_channels = channels;
        self.child = Some(child);
        self.stdin = Some(stdin);
        Ok(())
    }

    fn write_interleaved_i16(&mut self, samples: &[i16]) -> io::Result<usize> {
        if !samples.len().is_multiple_of(2) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "interleaved stereo PCM slice must have an even number of samples",
            ));
        }
        let Some(ref mut stdin) = self.stdin else {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "AlsaPipeSink is not open",
            ));
        };

        // Stream in bounded chunks (<= 4,096 samples = 8 KiB) so byte_buf stays tiny on 1 GiB CMU.
        for chunk in samples.chunks(4_096) {
            self.byte_buf.clear();
            for &s in chunk {
                self.byte_buf.extend_from_slice(&s.to_le_bytes());
            }
            if let Err(err) = stdin.write_all(&self.byte_buf) {
                if let Err(reap_err) = self.terminate_child(true) {
                    eprintln!(
                        "[greenlight-media] AlsaPipeSink reap warning after write error: {reap_err}"
                    );
                }
                return Err(err);
            }
        }
        Ok(samples.len() / 2)
    }

    fn pause(&mut self) -> io::Result<()> {
        // Release the hardware ALSA device promptly when paused so CarPlay/Nav/BT never stall.
        self.terminate_child(true)
    }

    fn flush(&mut self) -> io::Result<()> {
        // Drop queued PCM in `aplay` and immediately respawn if open so subsequent
        // `write_interleaved_i16` calls after seek / smart-prev continue seamlessly.
        if self.is_open() {
            self.open(self.active_sample_rate, self.active_channels)
        } else {
            Ok(())
        }
    }

    fn close(&mut self) -> io::Result<()> {
        self.terminate_child(false)
    }

    fn is_open(&self) -> bool {
        self.stdin.is_some()
    }
}

impl Drop for AlsaPipeSink {
    fn drop(&mut self) {
        if let Err(err) = self.terminate_child(true) {
            eprintln!("[greenlight-media] AlsaPipeSink reap warning on drop: {err}");
        }
    }
}

/// Deterministic, in-memory ALSA sink double with bounded capture ring and fault injection.
#[derive(Debug)]
pub struct MockAudioSink {
    is_open: bool,
    sample_rate_hz: u32,
    channels: u8,
    open_count: usize,
    pause_count: usize,
    flush_count: usize,
    close_count: usize,
    total_frames_written: u64,
    peak_abs_sample: u16,
    capture_capacity: usize,
    captured: VecDeque<i16>,
    inject_open_error: Option<io::ErrorKind>,
    inject_write_error: Option<io::ErrorKind>,
    inject_pause_error: Option<io::ErrorKind>,
    inject_flush_error: Option<io::ErrorKind>,
    inject_close_error: Option<io::ErrorKind>,
}

impl Default for MockAudioSink {
    fn default() -> Self {
        Self::new(DEFAULT_MOCK_CAPTURE_CAPACITY)
    }
}

impl MockAudioSink {
    pub fn new(capture_capacity: usize) -> Self {
        Self {
            is_open: false,
            sample_rate_hz: 0,
            channels: 0,
            open_count: 0,
            pause_count: 0,
            flush_count: 0,
            close_count: 0,
            total_frames_written: 0,
            peak_abs_sample: 0,
            capture_capacity,
            captured: VecDeque::new(),
            inject_open_error: None,
            inject_write_error: None,
            inject_pause_error: None,
            inject_flush_error: None,
            inject_close_error: None,
        }
    }

    pub fn inject_next_open_error(&mut self, kind: io::ErrorKind) {
        self.inject_open_error = Some(kind);
    }

    pub fn inject_next_write_error(&mut self, kind: io::ErrorKind) {
        self.inject_write_error = Some(kind);
    }

    pub fn inject_next_pause_error(&mut self, kind: io::ErrorKind) {
        self.inject_pause_error = Some(kind);
    }

    pub fn inject_next_flush_error(&mut self, kind: io::ErrorKind) {
        self.inject_flush_error = Some(kind);
    }

    pub fn inject_next_close_error(&mut self, kind: io::ErrorKind) {
        self.inject_close_error = Some(kind);
    }

    pub fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    pub fn channels(&self) -> u8 {
        self.channels
    }

    pub fn open_count(&self) -> usize {
        self.open_count
    }

    pub fn pause_count(&self) -> usize {
        self.pause_count
    }

    pub fn flush_count(&self) -> usize {
        self.flush_count
    }

    pub fn close_count(&self) -> usize {
        self.close_count
    }

    pub fn total_frames_written(&self) -> u64 {
        self.total_frames_written
    }

    pub fn peak_abs_sample(&self) -> u16 {
        self.peak_abs_sample
    }

    pub fn captured_samples(&self) -> &VecDeque<i16> {
        &self.captured
    }

    pub fn clear_captured(&mut self) {
        self.captured.clear();
        self.peak_abs_sample = 0;
    }
}

impl AudioOutSink for MockAudioSink {
    fn open(&mut self, sample_rate_hz: u32, channels: u8) -> io::Result<()> {
        if let Some(kind) = self.inject_open_error.take() {
            return Err(io::Error::new(kind, "injected mock sink open error"));
        }
        if sample_rate_hz != TARGET_SAMPLE_RATE_HZ || channels != TARGET_CHANNELS {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "MockAudioSink requires 48 kHz stereo",
            ));
        }
        self.is_open = true;
        self.sample_rate_hz = sample_rate_hz;
        self.channels = channels;
        self.open_count += 1;
        Ok(())
    }

    fn write_interleaved_i16(&mut self, samples: &[i16]) -> io::Result<usize> {
        if !self.is_open {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "MockAudioSink is not open",
            ));
        }
        if !samples.len().is_multiple_of(2) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "odd sample count for stereo stream",
            ));
        }
        if let Some(kind) = self.inject_write_error.take() {
            self.is_open = false;
            return Err(io::Error::new(kind, "injected mock sink write error"));
        }

        for &s in samples {
            let abs = s.unsigned_abs();
            if abs > self.peak_abs_sample {
                self.peak_abs_sample = abs;
            }
            if self.capture_capacity > 0 {
                if self.captured.len() == self.capture_capacity {
                    self.captured.pop_front();
                }
                self.captured.push_back(s);
            }
        }

        let frames = samples.len() / 2;
        self.total_frames_written += frames as u64;
        Ok(frames)
    }

    fn pause(&mut self) -> io::Result<()> {
        self.is_open = false;
        self.pause_count += 1;
        if let Some(kind) = self.inject_pause_error.take() {
            return Err(io::Error::new(kind, "injected mock sink pause error"));
        }
        Ok(())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.flush_count += 1;
        if let Some(kind) = self.inject_flush_error.take() {
            self.is_open = false;
            return Err(io::Error::new(kind, "injected mock sink flush error"));
        }
        Ok(())
    }

    fn close(&mut self) -> io::Result<()> {
        self.is_open = false;
        self.close_count += 1;
        if let Some(kind) = self.inject_close_error.take() {
            return Err(io::Error::new(kind, "injected mock sink close error"));
        }
        Ok(())
    }

    fn is_open(&self) -> bool {
        self.is_open
    }
}
