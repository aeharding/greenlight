//! Unified `CLOCK_MONOTONIC` timestamped logging & 3-hour drive flight-recorder gates.
//!
//! Prefixes `greenlightd` diagnostic stdout/stderr lines with `[<mono_s>.<ms>]` (`CLOCK_MONOTONIC`
//! since boot) so every line aligns 1:1 with `dmesg`, `/proc/uptime`, `carplay-rx`, `greenlight-vpu`,
//! and `telemetry.jsonl`, while gating high-rate raw `VIP_RX` and healthy periodic summaries for
//! multi-hour drives.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use std::collections::HashSet;

/// Periodic summary cadence for healthy `UI_FPS` and `VIP_ALIVE` heartbeats (30 s).
pub const HEALTHY_SUMMARY_INTERVAL_MS: u64 = 30_000;
/// Fast anomaly check cadence for `UI_FPS` drops (`< 58.0 fps` or `missed_vsync > 0`) (5 s).
pub const UI_FPS_CHECK_INTERVAL_MS: u64 = 5_000;
/// Minimum FPS considered healthy before triggering an immediate `UI_FPS` anomaly log.
pub const UI_FPS_HEALTHY_MIN: f32 = 58.0;

/// Current `CLOCK_MONOTONIC` uptime in milliseconds (matches `/proc/uptime`, `dmesg`, `carplay-rx`).
#[inline]
pub fn mono_now_ms() -> u64 {
    #[cfg(unix)]
    {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
        if rc == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0 {
            return (ts.tv_sec as u64)
                .saturating_mul(1_000)
                .saturating_add((ts.tv_nsec as u64) / 1_000_000);
        }
    }
    0
}

/// Format a `CLOCK_MONOTONIC` millisecond timestamp as `[<secs>.<ms:03>]`.
#[cfg(test)]
#[inline]
pub fn format_mono_prefix(ms: u64) -> String {
    format!("[{}.{:03}]", ms / 1_000, ms % 1_000)
}

/// Format a `CLOCK_MONOTONIC` timestamped log line (`[<secs>.<ms:03>] <msg>`).
#[cfg(test)]
#[inline]
pub fn format_mono_line(ms: u64, msg: &str) -> String {
    format!("[{}.{:03}] {msg}", ms / 1_000, ms % 1_000)
}

/// Print a `CLOCK_MONOTONIC`-prefixed line to stdout (`[<mono_s>.<ms>] ...`).
#[allow(unused_macros)]
macro_rules! gl_log {
    ($($arg:tt)*) => {{
        let __ms = $crate::log_ts::mono_now_ms();
        println!("[{}.{:03}] {}", __ms / 1_000, __ms % 1_000, format_args!($($arg)*));
    }};
}

/// Print a `CLOCK_MONOTONIC`-prefixed line to stderr (`[<mono_s>.<ms>] ...`).
#[allow(unused_macros)]
macro_rules! gl_warn {
    ($($arg:tt)*) => {{
        let __ms = $crate::log_ts::mono_now_ms();
        eprintln!("[{}.{:03}] {}", __ms / 1_000, __ms % 1_000, format_args!($($arg)*));
    }};
}

/// Filter deciding whether a raw `VIP_RX` frame prints to stdout (`/tmp/greenlightd.log`).
///
/// - When `raw_enabled` (`GREENLIGHT_LOG_VIP_RAW=1`) is true, logs every throttled non-CAN frame.
/// - Otherwise (production default), suppresses routine raw `VIP_RX` flood while ALWAYS logging
///   the **first occurrence** of any unknown / unmapped `msg_id` so new vehicle frames are never
///   silently lost in the field.
#[derive(Debug, Default)]
pub struct VipRxStdoutFilter {
    raw_enabled: bool,
    seen_unknown_ids: HashSet<u16>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VipRxLogDecision {
    Suppress,
    LogRaw,
    LogFirstUnknown,
}

impl VipRxStdoutFilter {
    pub fn from_env() -> Self {
        let raw_enabled = std::env::var("GREENLIGHT_LOG_VIP_RAW")
            .map(|v| matches!(v.trim(), "1" | "true" | "TRUE" | "yes" | "YES"))
            .unwrap_or(false);
        Self::new(raw_enabled)
    }

    pub fn new(raw_enabled: bool) -> Self {
        Self {
            raw_enabled,
            seen_unknown_ids: HashSet::new(),
        }
    }

    pub fn decide(&mut self, msg_id: u16, unmapped: bool) -> VipRxLogDecision {
        if self.raw_enabled {
            return VipRxLogDecision::LogRaw;
        }
        if unmapped && self.seen_unknown_ids.insert(msg_id) {
            return VipRxLogDecision::LogFirstUnknown;
        }
        VipRxLogDecision::Suppress
    }
}

/// Decision returned by [`UiFpsLogTracker::evaluate`] for 3-hour drive `UI_FPS` logging.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UiFpsReport {
    pub fps: f32,
    pub avg_gpu_us: u64,
    pub missed_vsync: u32,
    pub anomaly: bool,
}

/// Accumulates frame stats and emits `UI_FPS` every `30 s` when healthy (`>= 58.0 fps &&
/// missed_vsync == 0`) or IMMEDIATELY (on the `5 s` check window) whenever `fps < 58.0` or
/// `missed_vsync > 0`.
#[derive(Debug, Clone)]
pub struct UiFpsLogTracker {
    window_start_ms: u64,
    window_frames: u32,
    window_gpu_us: u64,
    window_missed_vsync: u32,
    summary_start_ms: u64,
    summary_frames: u32,
    summary_gpu_us: u64,
    summary_missed_vsync: u32,
    first_report_emitted: bool,
}

impl UiFpsLogTracker {
    pub fn new(now_ms: u64) -> Self {
        Self {
            window_start_ms: now_ms,
            window_frames: 0,
            window_gpu_us: 0,
            window_missed_vsync: 0,
            summary_start_ms: now_ms,
            summary_frames: 0,
            summary_gpu_us: 0,
            summary_missed_vsync: 0,
            first_report_emitted: false,
        }
    }

    pub fn record_frame(&mut self, gpu_wait_us: u64, missed_vsync: bool) {
        self.window_frames = self.window_frames.saturating_add(1);
        self.window_gpu_us = self.window_gpu_us.saturating_add(gpu_wait_us);
        if missed_vsync {
            self.window_missed_vsync = self.window_missed_vsync.saturating_add(1);
        }
    }

    /// Check if either an immediate anomaly report (`fps < 58.0 || missed_vsync > 0`) or a
    /// healthy `30 s` summary is due.
    pub fn evaluate(&mut self, now_ms: u64) -> Option<UiFpsReport> {
        let win_elapsed_ms = now_ms.saturating_sub(self.window_start_ms);
        // Immediate trigger if a VSYNC miss already happened and at least 1 s elapsed,
        // or on the regular 5 s health probe window.
        let check_due = win_elapsed_ms >= UI_FPS_CHECK_INTERVAL_MS
            || (self.window_missed_vsync > 0 && win_elapsed_ms >= 1_000);
        if !check_due {
            return None;
        }

        let win_secs = (win_elapsed_ms as f32 / 1_000.0).max(0.001);
        let win_fps = self.window_frames as f32 / win_secs;
        let is_anomaly = win_fps < UI_FPS_HEALTHY_MIN || self.window_missed_vsync > 0;

        if is_anomaly || !self.first_report_emitted {
            let avg_gpu_us = if self.window_frames > 0 {
                self.window_gpu_us / u64::from(self.window_frames)
            } else {
                0
            };
            let report = UiFpsReport {
                fps: win_fps,
                avg_gpu_us,
                missed_vsync: self.window_missed_vsync,
                anomaly: is_anomaly,
            };
            self.first_report_emitted = true;
            self.reset_all(now_ms);
            return Some(report);
        }

        // Healthy window: roll into the 30 s summary bucket.
        self.summary_frames = self.summary_frames.saturating_add(self.window_frames);
        self.summary_gpu_us = self.summary_gpu_us.saturating_add(self.window_gpu_us);
        self.summary_missed_vsync = self
            .summary_missed_vsync
            .saturating_add(self.window_missed_vsync);
        self.window_start_ms = now_ms;
        self.window_frames = 0;
        self.window_gpu_us = 0;
        self.window_missed_vsync = 0;

        let sum_elapsed_ms = now_ms.saturating_sub(self.summary_start_ms);
        if sum_elapsed_ms >= HEALTHY_SUMMARY_INTERVAL_MS {
            let sum_secs = (sum_elapsed_ms as f32 / 1_000.0).max(0.001);
            let sum_fps = self.summary_frames as f32 / sum_secs;
            let avg_gpu_us = if self.summary_frames > 0 {
                self.summary_gpu_us / u64::from(self.summary_frames)
            } else {
                0
            };
            let report = UiFpsReport {
                fps: sum_fps,
                avg_gpu_us,
                missed_vsync: self.summary_missed_vsync,
                anomaly: sum_fps < UI_FPS_HEALTHY_MIN || self.summary_missed_vsync > 0,
            };
            self.reset_all(now_ms);
            return Some(report);
        }

        None
    }

    fn reset_all(&mut self, now_ms: u64) {
        self.window_start_ms = now_ms;
        self.window_frames = 0;
        self.window_gpu_us = 0;
        self.window_missed_vsync = 0;
        self.summary_start_ms = now_ms;
        self.summary_frames = 0;
        self.summary_gpu_us = 0;
        self.summary_missed_vsync = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monotonic_prefix_formats_seconds_and_millis_cleanly() {
        assert_eq!(format_mono_prefix(0), "[0.000]");
        assert_eq!(format_mono_prefix(42), "[0.042]");
        assert_eq!(format_mono_prefix(1_058_307), "[1058.307]");
        assert_eq!(
            format_mono_line(12_005, "UI_FPS: 60.0 fps"),
            "[12.005] UI_FPS: 60.0 fps"
        );
    }

    #[test]
    fn vip_rx_filter_suppresses_raw_by_default_but_logs_first_unknown_once() {
        let mut f = VipRxStdoutFilter::new(false);
        assert_eq!(f.decide(0x019b, false), VipRxLogDecision::Suppress);
        assert_eq!(f.decide(0x0041, false), VipRxLogDecision::Suppress);
        // First occurrence of an unknown/unmapped msg_id logs once, then suppresses repeats
        assert_eq!(f.decide(0x02ab, true), VipRxLogDecision::LogFirstUnknown);
        assert_eq!(f.decide(0x02ab, true), VipRxLogDecision::Suppress);
        assert_eq!(f.decide(0x02ac, true), VipRxLogDecision::LogFirstUnknown);

        // Opt-in raw env mode logs everything
        let mut raw = VipRxStdoutFilter::new(true);
        assert_eq!(raw.decide(0x019b, false), VipRxLogDecision::LogRaw);
        assert_eq!(raw.decide(0x02ab, true), VipRxLogDecision::LogRaw);
    }

    #[test]
    fn ui_fps_tracker_logs_every_30s_when_healthy_and_immediately_on_anomaly() {
        let mut t = UiFpsLogTracker::new(0);
        // Initial boot confirmation emits once at 5 s so fast boot checks see locked 60.0 fps
        for sec in 1..=5 {
            for _ in 0..60 {
                t.record_frame(1_200, false);
            }
            let r = t.evaluate(sec * 1_000);
            if sec < 5 {
                assert!(r.is_none());
            } else {
                let rep = r.expect("initial 5s boot health report must emit once");
                assert!(!rep.anomaly);
                assert!((rep.fps - 60.0).abs() < 0.2);
            }
        }
        // Next 25 s of locked 60.0 fps with 0 missed_vsync -> suppressed until +30 s (t=35 s)!
        for sec in 6..=34 {
            for _ in 0..60 {
                t.record_frame(1_200, false);
            }
            assert!(
                t.evaluate(sec * 1_000).is_none(),
                "healthy 60 fps should not log at {sec}s"
            );
        }
        for _ in 0..60 {
            t.record_frame(1_200, false);
        }
        let rep = t.evaluate(35_000).expect("30s healthy summary must emit at 35s");
        assert!(!rep.anomaly);
        assert!((rep.fps - 60.0).abs() < 0.2);
        assert_eq!(rep.avg_gpu_us, 1_200);
        assert_eq!(rep.missed_vsync, 0);

        // Immediate anomaly on missed_vsync after 1 s!
        for _ in 0..59 {
            t.record_frame(1_300, false);
        }
        t.record_frame(19_000, true);
        let anom = t
            .evaluate(36_000)
            .expect("missed_vsync must trigger immediate anomaly report");
        assert!(anom.anomaly);
        assert_eq!(anom.missed_vsync, 1);

        // Immediate anomaly on fps < 58.0 over 5 s check window!
        for _ in 0..250 {
            t.record_frame(2_000, false);
        }
        let low_fps = t
            .evaluate(41_000)
            .expect("fps < 58.0 must trigger immediate anomaly report");
        assert!(low_fps.anomaly);
        assert!(low_fps.fps < 58.0);
    }
}
