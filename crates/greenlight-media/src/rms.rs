//! Real-Time Smoothed RMS Audio Envelope Engine for Kodo Obsidian Silk Visualizer.
//!
//! Computes a normalized, perceptually scaled `0.0..=1.0` audio energy envelope from streaming
//! 48 kHz stereo `i16` PCM buffers with zero heap allocations on the audio hot path.
//! Feeds `KodoInput::ExternalAudioRms(Option<f32>)` cleanly without ever emitting `NaN` or `Inf`.

use serde::{Deserialize, Serialize};

/// Configuration for the real-time RMS silk-wave envelope smoother.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RmsConfig {
    /// Attack smoothing factor (`0.01..=1.0`) applied when instantaneous loudness rises.
    /// Higher values yield snappier beat transients.
    pub attack_alpha: f32,
    /// Release smoothing factor (`0.01..=1.0`) applied when loudness decays.
    /// Lower values produce fluid, Kodo-style silk-wave decay tails.
    pub release_alpha: f32,
    /// Noise floor in dBFS mapped to `0.0` (default `-54.0` dBFS).
    pub noise_floor_db: f32,
    /// Headroom ceiling in dBFS mapped to `1.0` (default `-3.0` dBFS).
    pub headroom_db: f32,
}

impl Default for RmsConfig {
    fn default() -> Self {
        Self {
            attack_alpha: 0.45,
            release_alpha: 0.15,
            noise_floor_db: -54.0,
            headroom_db: -3.0,
        }
    }
}

impl RmsConfig {
    /// Return a sanitized configuration guaranteed to contain only finite, valid parameters
    /// with `noise_floor_db <= headroom_db - 1.0`.
    pub fn sanitized(self) -> Self {
        let def = Self::default();
        let attack_alpha = if self.attack_alpha.is_finite() {
            self.attack_alpha.clamp(0.01, 1.0)
        } else {
            def.attack_alpha
        };
        let release_alpha = if self.release_alpha.is_finite() {
            self.release_alpha.clamp(0.01, 1.0)
        } else {
            def.release_alpha
        };
        let headroom_db = if self.headroom_db.is_finite() {
            self.headroom_db.clamp(-24.0, 0.0)
        } else {
            def.headroom_db
        };
        let raw_floor = if self.noise_floor_db.is_finite() {
            self.noise_floor_db.clamp(-96.0, -6.0)
        } else {
            def.noise_floor_db
        };
        let noise_floor_db = raw_floor.min(headroom_db - 1.0);
        Self {
            attack_alpha,
            release_alpha,
            noise_floor_db,
            headroom_db,
        }
    }
}

/// Zero-allocation smoothed RMS envelope engine.
#[derive(Debug, Clone)]
pub struct SilkRmsAnalyzer {
    config: RmsConfig,
    envelope: f32,
    last_db: f32,
}

impl Default for SilkRmsAnalyzer {
    fn default() -> Self {
        Self::new(RmsConfig::default())
    }
}

impl SilkRmsAnalyzer {
    /// Create a new analyzer, sanitizing any out-of-range or non-finite config parameters.
    pub fn new(config: RmsConfig) -> Self {
        Self {
            config: config.sanitized(),
            envelope: 0.0,
            last_db: -120.0,
        }
    }

    pub fn config(&self) -> RmsConfig {
        self.config
    }

    /// Current smoothed envelope value, guaranteed finite in `0.0..=1.0`.
    pub fn level(&self) -> f32 {
        self.envelope
    }

    /// Last measured chunk RMS level in dBFS (`-120.0..=0.0`, finite).
    pub fn last_db(&self) -> f32 {
        self.last_db
    }

    /// Immediately zero the envelope (e.g. on Stop or USB unmount).
    pub fn reset(&mut self) {
        self.envelope = 0.0;
        self.last_db = -120.0;
    }

    /// Advance the release envelope one frame toward silence (used while paused).
    pub fn decay_to_silence(&mut self) -> f32 {
        self.last_db = -120.0;
        self.smooth_toward(0.0)
    }

    /// Process an interleaved `i16` PCM chunk (mono or stereo) and return the updated
    /// finite `0.0..=1.0` envelope suitable for `KodoInput::ExternalAudioRms(Some(level))`.
    pub fn process_pcm_i16(&mut self, samples: &[i16]) -> f32 {
        if samples.is_empty() {
            return self.decay_to_silence();
        }

        // Accumulate in f64 normalized by 32768.0 so i16::MIN (-32768) never overflows
        // and long buffers retain full precision.
        let mut sum_sq = 0.0f64;
        for &s in samples {
            let norm = f64::from(s) / 32768.0;
            sum_sq += norm * norm;
        }
        let rms = (sum_sq / (samples.len() as f64)).sqrt();

        let db = if rms <= 1e-9 || !rms.is_finite() {
            -120.0f32
        } else {
            (20.0 * rms.log10()).clamp(-120.0, 0.0) as f32
        };
        self.last_db = db;

        let span = self.config.headroom_db - self.config.noise_floor_db;
        let target = if span > 0.0 {
            ((db - self.config.noise_floor_db) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };

        self.smooth_toward(target)
    }

    fn smooth_toward(&mut self, target: f32) -> f32 {
        let target = if target.is_finite() {
            target.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let alpha = if target >= self.envelope {
            self.config.attack_alpha
        } else {
            self.config.release_alpha
        };
        let mut next = self.envelope + alpha * (target - self.envelope);
        if !next.is_finite() || (target == 0.0 && next < 1e-4) {
            next = 0.0;
        }
        self.envelope = next.clamp(0.0, 1.0);
        self.envelope
    }
}
