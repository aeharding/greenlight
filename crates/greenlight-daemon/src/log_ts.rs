//! Unified `CLOCK_MONOTONIC` timestamped logging & 3-hour drive flight-recorder gates.
//!
//! Prefixes `greenlightd` diagnostic stdout/stderr lines with `[<mono_s>.<ms>]` (`CLOCK_MONOTONIC`
//! since boot) so every line aligns 1:1 with `dmesg`, `/proc/uptime`, `carplay-rx`, `greenlight-vpu`,
//! and `telemetry.jsonl`, while gating high-rate raw `VIP_RX` and healthy periodic summaries for
//! multi-hour drives.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

/// Periodic summary cadence for healthy `UI_FPS` heartbeats (30 s).
pub const HEALTHY_SUMMARY_INTERVAL_MS: u64 = 30_000;
/// Fast anomaly check cadence for `UI_FPS` drops (`< 58.0 fps` or `missed_vsync > 0`) (5 s).
pub const UI_FPS_CHECK_INTERVAL_MS: u64 = 5_000;
/// Minimum FPS considered healthy before triggering an immediate `UI_FPS` anomaly log.
pub const UI_FPS_HEALTHY_MIN: f32 = 58.0;

/// Current `CLOCK_MONOTONIC` uptime in microseconds (zero-alloc, high-resolution cadence clock).
#[inline]
pub fn mono_now_us() -> u64 {
    #[cfg(unix)]
    {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        let rc = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
        if rc == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0 {
            return (ts.tv_sec as u64)
                .saturating_mul(1_000_000)
                .saturating_add((ts.tv_nsec as u64) / 1_000);
        }
    }
    0
}

/// Current `CLOCK_MONOTONIC` uptime in milliseconds (matches `/proc/uptime`, `dmesg`, `carplay-rx`).
#[inline]
pub fn mono_now_ms() -> u64 {
    mono_now_us() / 1_000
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
#[macro_export]
macro_rules! gl_log {
    ($($arg:tt)*) => {{
        let __ms = $crate::log_ts::mono_now_ms();
        println!("[{}.{:03}] {}", __ms / 1_000, __ms % 1_000, format_args!($($arg)*));
    }};
}

/// Print a `CLOCK_MONOTONIC`-prefixed line to stderr (`[<mono_s>.<ms>] ...`).
#[macro_export]
macro_rules! gl_warn {
    ($($arg:tt)*) => {{
        let __ms = $crate::log_ts::mono_now_ms();
        eprintln!("[{}.{:03}] {}", __ms / 1_000, __ms % 1_000, format_args!($($arg)*));
    }};
}

/// Decision returned by [`UiFpsLogTracker::evaluate`] for 3-hour drive `UI_FPS` logging.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UiFpsReport {
    pub fps: f32,
    pub avg_render_us: u64,
    pub avg_gpu_us: u64,
    pub max_frame_us: u64,
    pub transition_max_us: u64,
    pub kawase_runs: u32,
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
    window_render_us: u64,
    window_gpu_us: u64,
    window_max_frame_us: u64,
    window_trans_max_us: u64,
    window_kawase_runs: u32,
    window_missed_vsync: u32,
    window_demand_mode: bool,
    summary_start_ms: u64,
    summary_frames: u32,
    summary_render_us: u64,
    summary_gpu_us: u64,
    summary_max_frame_us: u64,
    summary_trans_max_us: u64,
    summary_kawase_runs: u32,
    summary_missed_vsync: u32,
    summary_demand_mode: bool,
    first_report_emitted: bool,
}

impl UiFpsLogTracker {
    pub fn new(now_ms: u64) -> Self {
        Self {
            window_start_ms: now_ms,
            window_frames: 0,
            window_render_us: 0,
            window_gpu_us: 0,
            window_max_frame_us: 0,
            window_trans_max_us: 0,
            window_kawase_runs: 0,
            window_missed_vsync: 0,
            window_demand_mode: false,
            summary_start_ms: now_ms,
            summary_frames: 0,
            summary_render_us: 0,
            summary_gpu_us: 0,
            summary_max_frame_us: 0,
            summary_trans_max_us: 0,
            summary_kawase_runs: 0,
            summary_missed_vsync: 0,
            summary_demand_mode: false,
            first_report_emitted: false,
        }
    }

    pub fn record_frame(
        &mut self,
        render_us: u64,
        gpu_wait_us: u64,
        frame_us: u64,
        kawase_ran: bool,
        missed_vsync: bool,
        in_transition: bool,
    ) {
        self.record_frame_with_mode(
            render_us,
            gpu_wait_us,
            frame_us,
            kawase_ran,
            missed_vsync,
            in_transition,
            false,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn record_frame_with_mode(
        &mut self,
        render_us: u64,
        gpu_wait_us: u64,
        frame_us: u64,
        kawase_ran: bool,
        missed_vsync: bool,
        in_transition: bool,
        demand_driven: bool,
    ) {
        self.window_frames = self.window_frames.saturating_add(1);
        self.window_render_us = self.window_render_us.saturating_add(render_us);
        self.window_gpu_us = self.window_gpu_us.saturating_add(gpu_wait_us);
        self.window_max_frame_us = self.window_max_frame_us.max(frame_us);
        if in_transition {
            self.window_trans_max_us = self.window_trans_max_us.max(frame_us);
        }
        if kawase_ran {
            self.window_kawase_runs = self.window_kawase_runs.saturating_add(1);
        }
        if missed_vsync {
            self.window_missed_vsync = self.window_missed_vsync.saturating_add(1);
        }
        if demand_driven {
            self.window_demand_mode = true;
        }
    }

    /// Mark that the current window spent time intentionally parked idle in demand-driven VFR
    /// CarPlay mode so legitimate `< 58 fps` VFR cadence does not false-trigger `anomaly=1`.
    pub fn note_demand_idle(&mut self) {
        self.window_demand_mode = true;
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
        let is_anomaly = self.window_missed_vsync > 0
            || (!self.window_demand_mode && win_fps < UI_FPS_HEALTHY_MIN);

        if is_anomaly || !self.first_report_emitted {
            let avg_render_us = if self.window_frames > 0 {
                self.window_render_us / u64::from(self.window_frames)
            } else {
                0
            };
            let avg_gpu_us = if self.window_frames > 0 {
                self.window_gpu_us / u64::from(self.window_frames)
            } else {
                0
            };
            let report = UiFpsReport {
                fps: win_fps,
                avg_render_us,
                avg_gpu_us,
                max_frame_us: self.window_max_frame_us,
                transition_max_us: self.window_trans_max_us,
                kawase_runs: self.window_kawase_runs,
                missed_vsync: self.window_missed_vsync,
                anomaly: is_anomaly,
            };
            self.first_report_emitted = true;
            self.reset_all(now_ms);
            return Some(report);
        }

        // Healthy window: roll into the 30 s summary bucket.
        self.summary_frames = self.summary_frames.saturating_add(self.window_frames);
        self.summary_render_us = self.summary_render_us.saturating_add(self.window_render_us);
        self.summary_gpu_us = self.summary_gpu_us.saturating_add(self.window_gpu_us);
        self.summary_max_frame_us = self.summary_max_frame_us.max(self.window_max_frame_us);
        self.summary_trans_max_us = self.summary_trans_max_us.max(self.window_trans_max_us);
        self.summary_kawase_runs = self
            .summary_kawase_runs
            .saturating_add(self.window_kawase_runs);
        self.summary_missed_vsync = self
            .summary_missed_vsync
            .saturating_add(self.window_missed_vsync);
        self.summary_demand_mode |= self.window_demand_mode;
        self.window_start_ms = now_ms;
        self.window_frames = 0;
        self.window_render_us = 0;
        self.window_gpu_us = 0;
        self.window_max_frame_us = 0;
        self.window_trans_max_us = 0;
        self.window_kawase_runs = 0;
        self.window_missed_vsync = 0;
        self.window_demand_mode = false;

        let sum_elapsed_ms = now_ms.saturating_sub(self.summary_start_ms);
        if sum_elapsed_ms >= HEALTHY_SUMMARY_INTERVAL_MS {
            let sum_secs = (sum_elapsed_ms as f32 / 1_000.0).max(0.001);
            let sum_fps = self.summary_frames as f32 / sum_secs;
            let avg_render_us = if self.summary_frames > 0 {
                self.summary_render_us / u64::from(self.summary_frames)
            } else {
                0
            };
            let avg_gpu_us = if self.summary_frames > 0 {
                self.summary_gpu_us / u64::from(self.summary_frames)
            } else {
                0
            };
            let report = UiFpsReport {
                fps: sum_fps,
                avg_render_us,
                avg_gpu_us,
                max_frame_us: self.summary_max_frame_us,
                transition_max_us: self.summary_trans_max_us,
                kawase_runs: self.summary_kawase_runs,
                missed_vsync: self.summary_missed_vsync,
                anomaly: self.summary_missed_vsync > 0
                    || (!self.summary_demand_mode && sum_fps < UI_FPS_HEALTHY_MIN),
            };
            self.reset_all(now_ms);
            return Some(report);
        }

        None
    }

    fn reset_all(&mut self, now_ms: u64) {
        self.window_start_ms = now_ms;
        self.window_frames = 0;
        self.window_render_us = 0;
        self.window_gpu_us = 0;
        self.window_max_frame_us = 0;
        self.window_trans_max_us = 0;
        self.window_kawase_runs = 0;
        self.window_missed_vsync = 0;
        self.window_demand_mode = false;
        self.summary_start_ms = now_ms;
        self.summary_frames = 0;
        self.summary_render_us = 0;
        self.summary_gpu_us = 0;
        self.summary_max_frame_us = 0;
        self.summary_trans_max_us = 0;
        self.summary_kawase_runs = 0;
        self.summary_missed_vsync = 0;
        self.summary_demand_mode = false;
    }
}

/// Honest decoded-video cadence report for live CarPlay streams (distinguishes true unique video
/// frame arrivals/presents from repeated 60 Hz compositor swaps!).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarPlayVideoFpsReport {
    pub vid_fps: f32,
    pub vid_frames: u32,
    pub dropped: u32,
    pub gap_p50_ms: f32,
    pub gap_p95_ms: f32,
    pub gap_p99_ms: f32,
    pub gap_max_ms: f32,
    pub demand_flips: u32,
    pub direct_flips: u32,
    pub present_to_flip_avg_us: u32,
    pub present_to_vsync_avg_ms: f32,
}

impl CarPlayVideoFpsReport {
    /// Format the exact `UI_FPS` log suffix for live CarPlay video telemetry.
    pub fn format_log_suffix(self) -> String {
        if self.demand_flips > 0 {
            if self.direct_flips > 0 {
                format!(
                    " cp_vid_fps={:.1} cp_vid_frames={} cp_dropped={} cp_gap_p50={:.1} cp_gap_p95={:.1} cp_gap_p99={:.1} cp_gap_max={:.1} cp_demand_flips={} cp_direct_flips={} cp_present_to_flip_us={} cp_present_to_vsync_ms={:.1}",
                    self.vid_fps,
                    self.vid_frames,
                    self.dropped,
                    self.gap_p50_ms,
                    self.gap_p95_ms,
                    self.gap_p99_ms,
                    self.gap_max_ms,
                    self.demand_flips,
                    self.direct_flips,
                    self.present_to_flip_avg_us,
                    self.present_to_vsync_avg_ms,
                )
            } else {
                format!(
                    " cp_vid_fps={:.1} cp_vid_frames={} cp_dropped={} cp_gap_p50={:.1} cp_gap_p95={:.1} cp_gap_p99={:.1} cp_gap_max={:.1} cp_demand_flips={} cp_present_to_flip_us={} cp_present_to_vsync_ms={:.1}",
                    self.vid_fps,
                    self.vid_frames,
                    self.dropped,
                    self.gap_p50_ms,
                    self.gap_p95_ms,
                    self.gap_p99_ms,
                    self.gap_max_ms,
                    self.demand_flips,
                    self.present_to_flip_avg_us,
                    self.present_to_vsync_avg_ms,
                )
            }
        } else {
            format!(
                " cp_vid_fps={:.1} cp_vid_frames={} cp_dropped={} cp_gap_p50={:.1} cp_gap_p95={:.1} cp_gap_p99={:.1} cp_gap_max={:.1}",
                self.vid_fps,
                self.vid_frames,
                self.dropped,
                self.gap_p50_ms,
                self.gap_p95_ms,
                self.gap_p99_ms,
                self.gap_max_ms
            )
        }
    }
}

const CP_VID_GAP_RING_LEN: usize = 256;

/// Zero-allocation tracker for honest unique CarPlay video FPS, dropped pending frames, and
/// inter-present gap percentiles (`p50`, `p95`, `p99`, `max`).
#[derive(Debug, Clone)]
pub struct CarPlayVideoFpsTracker {
    window_start_us: u64,
    last_present_us: Option<u64>,
    presented_frames: u32,
    dropped_frames: u32,
    gaps_us: [u32; CP_VID_GAP_RING_LEN],
    gap_write_idx: usize,
    gap_count: usize,
    max_gap_us: u32,
    demand_flips: u32,
    direct_flips: u32,
    present_to_flip_sum_us: u64,
    present_to_flip_samples: u32,
    present_to_vsync_sum_us: u64,
    present_to_vsync_samples: u32,
}

impl CarPlayVideoFpsTracker {
    pub fn new(now_us: u64) -> Self {
        Self {
            window_start_us: now_us,
            last_present_us: None,
            presented_frames: 0,
            dropped_frames: 0,
            gaps_us: [0u32; CP_VID_GAP_RING_LEN],
            gap_write_idx: 0,
            gap_count: 0,
            max_gap_us: 0,
            demand_flips: 0,
            direct_flips: 0,
            present_to_flip_sum_us: 0,
            present_to_flip_samples: 0,
            present_to_vsync_sum_us: 0,
            present_to_vsync_samples: 0,
        }
    }

    /// Clear inter-present gap baseline when leaving live CarPlay or on stream stop/restart so
    /// time spent in Settings/Home never pollutes `cp_gap_max` upon return.
    pub fn reset_stream_gap(&mut self) {
        self.last_present_us = None;
    }

    /// Record a live CarPlay DMABUF arrival (`dropped_pending == true` when an older unpresented
    /// frame in the latest-frame-wins ring was superseded before reaching glass).
    pub fn record_arrival(&mut self, dropped_pending: bool) {
        if dropped_pending {
            self.dropped_frames = self.dropped_frames.saturating_add(1);
        }
    }

    /// Record one unique CarPlay video frame presented on glass at `now_us` (`CLOCK_MONOTONIC`).
    pub fn record_present(&mut self, now_us: u64) {
        self.presented_frames = self.presented_frames.saturating_add(1);
        if let Some(prev) = self.last_present_us {
            let gap_us = now_us.saturating_sub(prev).min(u64::from(u32::MAX)) as u32;
            self.gaps_us[self.gap_write_idx] = gap_us;
            self.gap_write_idx = (self.gap_write_idx + 1) % CP_VID_GAP_RING_LEN;
            self.gap_count = (self.gap_count + 1).min(CP_VID_GAP_RING_LEN);
            self.max_gap_us = self.max_gap_us.max(gap_us);
        }
        self.last_present_us = Some(now_us);
    }

    /// Record one demand-driven non-blocking CarPlay video flip (either GLES2 or zero-GPU `DP-FG`
    /// direct overlay) with optional `video.sock` RX -> submit latency and RX -> VSync latency.
    pub fn record_demand_present(
        &mut self,
        vsync_now_us: u64,
        present_to_flip_us: Option<u64>,
        present_to_vsync_us: Option<u64>,
        direct_overlay: bool,
    ) {
        self.record_present(vsync_now_us);
        self.demand_flips = self.demand_flips.saturating_add(1);
        if direct_overlay {
            self.direct_flips = self.direct_flips.saturating_add(1);
        }
        if let Some(us) = present_to_flip_us {
            self.present_to_flip_sum_us = self.present_to_flip_sum_us.saturating_add(us);
            self.present_to_flip_samples = self.present_to_flip_samples.saturating_add(1);
        }
        if let Some(us) = present_to_vsync_us {
            self.present_to_vsync_sum_us = self.present_to_vsync_sum_us.saturating_add(us);
            self.present_to_vsync_samples = self.present_to_vsync_samples.saturating_add(1);
        }
    }

    /// Snapshot and reset the current window alongside [`UiFpsLogTracker::evaluate`].
    /// Returns `None` when CarPlay video was inactive with zero frames/drops in the window.
    pub fn take_report(&mut self, now_us: u64, active: bool) -> Option<CarPlayVideoFpsReport> {
        let elapsed_s =
            ((now_us.saturating_sub(self.window_start_us)) as f64 / 1_000_000.0).max(0.001) as f32;
        let frames = self.presented_frames;
        let dropped = self.dropped_frames;
        let n = self.gap_count;
        let max_gap_us = self.max_gap_us;
        let demand_flips = self.demand_flips;
        let direct_flips = self.direct_flips;
        let present_to_flip_avg_us = if self.present_to_flip_samples > 0 {
            (self.present_to_flip_sum_us / u64::from(self.present_to_flip_samples))
                .min(u64::from(u32::MAX)) as u32
        } else {
            0
        };
        let present_to_vsync_avg_ms = if self.present_to_vsync_samples > 0 {
            (self.present_to_vsync_sum_us / u64::from(self.present_to_vsync_samples)) as f32
                / 1_000.0
        } else {
            0.0
        };

        let report = if active || frames > 0 || dropped > 0 {
            let (p50_us, p95_us, p99_us) = if n > 0 {
                let mut sorted = [0u32; CP_VID_GAP_RING_LEN];
                sorted[..n].copy_from_slice(&self.gaps_us[..n]);
                sorted[..n].sort_unstable();
                let pct = |p: usize| -> u32 {
                    let idx = (n * p).div_ceil(100).saturating_sub(1).min(n - 1);
                    sorted[idx]
                };
                (pct(50), pct(95), pct(99))
            } else {
                (0, 0, 0)
            };
            Some(CarPlayVideoFpsReport {
                vid_fps: frames as f32 / elapsed_s,
                vid_frames: frames,
                dropped,
                gap_p50_ms: p50_us as f32 / 1_000.0,
                gap_p95_ms: p95_us as f32 / 1_000.0,
                gap_p99_ms: p99_us as f32 / 1_000.0,
                gap_max_ms: max_gap_us as f32 / 1_000.0,
                demand_flips,
                direct_flips,
                present_to_flip_avg_us,
                present_to_vsync_avg_ms,
            })
        } else {
            None
        };

        self.window_start_us = now_us;
        self.presented_frames = 0;
        self.dropped_frames = 0;
        self.gap_write_idx = 0;
        self.gap_count = 0;
        self.max_gap_us = 0;
        self.demand_flips = 0;
        self.direct_flips = 0;
        self.present_to_flip_sum_us = 0;
        self.present_to_flip_samples = 0;
        self.present_to_vsync_sum_us = 0;
        self.present_to_vsync_samples = 0;
        if !active {
            self.last_present_us = None;
        }
        report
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
    fn ui_fps_tracker_logs_every_30s_when_healthy_and_immediately_on_anomaly() {
        let mut t = UiFpsLogTracker::new(0);
        // Initial boot confirmation emits once at 5 s so fast boot checks see locked 60.0 fps
        for sec in 1..=5 {
            for _ in 0..60 {
                t.record_frame(450, 1_200, 1_650, false, false, false);
            }
            let r = t.evaluate(sec * 1_000);
            if sec < 5 {
                assert!(r.is_none());
            } else {
                let rep = r.expect("initial 5s boot health report must emit once");
                assert!(!rep.anomaly);
                assert!((rep.fps - 60.0).abs() < 0.2);
                assert_eq!(rep.avg_render_us, 450);
                assert_eq!(rep.max_frame_us, 1_650);
                assert_eq!(rep.transition_max_us, 0);
                assert_eq!(rep.kawase_runs, 0);
            }
        }
        // Next 25 s of locked 60.0 fps with 0 missed_vsync -> suppressed until +30 s (t=35 s)!
        for sec in 6..=34 {
            for _ in 0..60 {
                t.record_frame(500, 1_200, 1_700, false, false, false);
            }
            assert!(
                t.evaluate(sec * 1_000).is_none(),
                "healthy 60 fps should not log at {sec}s"
            );
        }
        for i in 0..60 {
            t.record_frame(500, 1_200, 1_700, i == 0, false, false);
        }
        let rep = t
            .evaluate(35_000)
            .expect("30s healthy summary must emit at 35s");
        assert!(!rep.anomaly);
        assert!((rep.fps - 60.0).abs() < 0.2);
        assert_eq!(rep.avg_render_us, 500);
        assert_eq!(rep.avg_gpu_us, 1_200);
        assert_eq!(rep.max_frame_us, 1_700);
        assert_eq!(rep.transition_max_us, 0);
        assert_eq!(rep.kawase_runs, 1);
        assert_eq!(rep.missed_vsync, 0);

        // Immediate anomaly on missed_vsync after 1 s (tracks transition max frame latency too)!
        for _ in 0..59 {
            t.record_frame(400, 1_300, 1_700, false, false, false);
        }
        t.record_frame(6_400, 19_000, 25_400, true, true, true);
        let anom = t
            .evaluate(36_000)
            .expect("missed_vsync must trigger immediate anomaly report");
        assert!(anom.anomaly);
        assert_eq!(anom.avg_render_us, 500);
        assert_eq!(anom.max_frame_us, 25_400);
        assert_eq!(anom.transition_max_us, 25_400);
        assert_eq!(anom.kawase_runs, 1);
        assert_eq!(anom.missed_vsync, 1);

        // Immediate anomaly on fps < 58.0 over 5 s check window!
        for _ in 0..250 {
            t.record_frame(700, 2_000, 2_700, false, false, false);
        }
        let low_fps = t
            .evaluate(41_000)
            .expect("fps < 58.0 must trigger immediate anomaly report");
        assert!(low_fps.anomaly);
        assert!(low_fps.fps < 58.0);
        assert_eq!(low_fps.max_frame_us, 2_700);
        assert_eq!(low_fps.transition_max_us, 0);
    }

    #[test]
    fn wave14_carplay_video_fps_tracker_honest_cadence_percentiles_drops_and_gap_reset() {
        let mut tr = CarPlayVideoFpsTracker::new(1_000_000);
        // Inactive with zero frames -> None (no CarPlay suffix printed on Home/Settings)
        assert!(tr.take_report(6_000_000, false).is_none());

        // 5-second window with 100 unique frames (~20 fps, 50 ms nominal gaps) + 1 real 120 ms stall + 2 drops
        let mut now_us = 6_000_000u64;
        tr.record_present(now_us);
        for i in 1..100u32 {
            if i == 10 || i == 20 {
                tr.record_arrival(true);
            } else {
                tr.record_arrival(false);
            }
            now_us += if i == 50 { 120_000 } else { 50_000 };
            tr.record_present(now_us);
        }
        let rep = tr
            .take_report(11_000_000, true)
            .expect("live CarPlay window must emit honest video FPS report");
        assert_eq!(rep.vid_frames, 100);
        assert!((rep.vid_fps - 20.0).abs() < 0.1);
        assert_eq!(rep.dropped, 2);
        assert!((rep.gap_p50_ms - 50.0).abs() < 0.1);
        assert!((rep.gap_p95_ms - 50.0).abs() < 0.1);
        assert!((rep.gap_p99_ms - 120.0).abs() < 0.1);
        assert!((rep.gap_max_ms - 120.0).abs() < 0.1);
        let suffix = rep.format_log_suffix();
        assert!(suffix.contains("cp_vid_fps=20.0"));
        assert!(suffix.contains("cp_vid_frames=100"));
        assert!(suffix.contains("cp_dropped=2"));
        assert!(suffix.contains("cp_gap_max=120.0"));

        // Visiting Settings for 30 s (`reset_stream_gap()`) MUST NOT pollute `cp_gap_max` on return!
        tr.reset_stream_gap();
        let ret_us = 41_000_000u64;
        tr.record_present(ret_us);
        tr.record_present(ret_us + 16_667);
        let rep2 = tr.take_report(42_000_000, true).unwrap();
        assert_eq!(rep2.vid_frames, 2);
        assert!(
            rep2.gap_max_ms < 20.0,
            "30 s Settings detour must not leak into cp_gap_max (got {} ms)",
            rep2.gap_max_ms
        );
    }

    #[test]
    fn wave16b_demand_driven_vfr_window_suppresses_low_fps_false_anomaly_while_preserving_missed_vsync()
     {
        let mut t = UiFpsLogTracker::new(0);
        // Prime initial report so subsequent healthy windows roll into 30 s summaries.
        for _ in 0..300 {
            t.record_frame(500, 1_500, 2_000, false, false, false);
        }
        let first = t.evaluate(5_000).expect("initial report");
        assert!(!first.anomaly);

        // 6 consecutive 5 s VFR CarPlay windows (15 flips / 5 s = 3.0 fps each) with demand mode
        // active MUST NOT false-trigger `anomaly=1` and must emit a healthy 30 s summary!
        for step in 1..=6u64 {
            for _ in 0..15 {
                t.record_frame_with_mode(1_200, 8_500, 9_700, false, false, false, true);
            }
            t.note_demand_idle();
            let res = t.evaluate(5_000 + step * 5_000);
            if step < 6 {
                assert!(
                    res.is_none(),
                    "VFR demand-driven CarPlay window {step} must not false-trigger anomaly"
                );
            } else {
                let sum = res.expect("30 s healthy demand-driven summary");
                assert!(!sum.anomaly);
                assert_eq!(sum.missed_vsync, 0);
                assert!(sum.fps < 10.0);
            }
        }

        // Genuine `missed_vsync > 0` during demand-driven mode STILL fires immediate anomaly!
        t.record_frame_with_mode(18_000, 40_000, 58_000, false, true, false, true);
        let stall = t
            .evaluate(36_000)
            .expect("real missed_vsync in demand mode must trigger immediate anomaly");
        assert!(stall.anomaly);
        assert_eq!(stall.missed_vsync, 1);

        // Returning to non-demand 60 Hz UI enforces strict < 58.0 fps anomaly gate!
        for _ in 0..200 {
            t.record_frame(800, 2_000, 2_800, false, false, false);
        }
        let non_demand_drop = t
            .evaluate(41_000)
            .expect("non-demand < 58 fps must still trigger anomaly");
        assert!(non_demand_drop.anomaly);
    }

    #[test]
    fn wave16b_carplay_video_tracker_records_demand_flips_and_rx_to_flip_vsync_latency() {
        let mut tr = CarPlayVideoFpsTracker::new(1_000_000);
        tr.record_demand_present(1_016_667, Some(1_400), Some(9_000), false);
        tr.record_demand_present(1_033_334, Some(1_600), Some(11_000), true);
        let rep = tr.take_report(2_000_000, true).expect("demand report");
        assert_eq!(rep.vid_frames, 2);
        assert_eq!(rep.demand_flips, 2);
        assert_eq!(rep.direct_flips, 1);
        assert_eq!(rep.present_to_flip_avg_us, 1_500);
        assert!((rep.present_to_vsync_avg_ms - 10.0).abs() < 0.05);
        let suffix = rep.format_log_suffix();
        assert!(suffix.contains("cp_demand_flips=2"));
        assert!(suffix.contains("cp_direct_flips=1"));
        assert!(suffix.contains("cp_present_to_flip_us=1500"));
        assert!(suffix.contains("cp_present_to_vsync_ms=10.0"));

        // Subsequent non-demand window resets demand counters cleanly.
        tr.record_present(3_000_000);
        let rep2 = tr.take_report(4_000_000, true).unwrap();
        assert_eq!(rep2.demand_flips, 0);
        assert_eq!(rep2.direct_flips, 0);
        assert!(!rep2.format_log_suffix().contains("cp_demand_flips="));
        assert!(!rep2.format_log_suffix().contains("cp_direct_flips="));
    }
}
