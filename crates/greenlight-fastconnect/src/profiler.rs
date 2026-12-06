//! Boot-Stage & Wireless CarPlay Connect Latency Profiler (Issue #3).
//!
//! Collects monotonic timestamps across every stage from kexec/door-unlock wake to the first
//! decoded CarPlay IDR frame on glass, computes exact stage-to-stage deltas and key KPIs
//! (warm connect time, perceived ACC-ON->glass latency, VPU first-frame decode latency), and
//! checks hard budget targets.
//!
//! Designed for both:
//! - Live in-process recording inside `greenlightd` / `FastConnectOrchestrator`, and
//! - Offline/post-boot bench log analysis via `greenlight-boot-prof` (parsing `BOOT_STAGE`
//!   lines, plain-text Flight Recorder NDJSON e.g. from `greenlight-replay`, kernel `dmesg`,
//!   and `greenlight-vpu`/`hostapd` logs).

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;

/// Canonical ordered milestones across a Greenlight OS Wireless CarPlay connect cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BootStage {
    DoorUnlockWake,
    BootloaderKexec,
    KernelStart,
    GreenlightdReady,
    DrmReady,
    VpuPrewarmStart,
    VpuPrewarmReady,
    HostapdReady,
    Wlan0Fe80Ready,
    MdnsAnnounced,
    Hci0Ready,
    BtPageSent,
    BtAclConnected,
    WifiAssociated,
    RtspSetup,
    VpuClientAttach,
    FirstIdrOnGlass,
    AccOnReveal,
}

impl BootStage {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::DoorUnlockWake => "door_unlock_wake",
            Self::BootloaderKexec => "bootloader_kexec",
            Self::KernelStart => "kernel_start",
            Self::GreenlightdReady => "greenlightd_ready",
            Self::DrmReady => "drm_ready",
            Self::VpuPrewarmStart => "vpu_prewarm_start",
            Self::VpuPrewarmReady => "vpu_prewarm_ready",
            Self::HostapdReady => "hostapd_ready",
            Self::Wlan0Fe80Ready => "wlan0_fe80_ready",
            Self::MdnsAnnounced => "mdns_announced",
            Self::Hci0Ready => "hci0_ready",
            Self::BtPageSent => "bt_page_sent",
            Self::BtAclConnected => "bt_acl_connected",
            Self::WifiAssociated => "wifi_associated",
            Self::RtspSetup => "rtsp_setup",
            Self::VpuClientAttach => "vpu_client_attach",
            Self::FirstIdrOnGlass => "vpu_first_idr_presented",
            Self::AccOnReveal => "acc_on_reveal",
        }
    }

    /// Parse a canonical stage name or common alias into a [`BootStage`].
    pub fn parse(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "door_unlock_wake" | "can_door_unlock" | "prewake_start" => Some(Self::DoorUnlockWake),
            "bootloader_kexec" | "kexec" => Some(Self::BootloaderKexec),
            "kernel_start" | "linux_start" => Some(Self::KernelStart),
            "greenlightd_ready" | "video_ipc_ready" => Some(Self::GreenlightdReady),
            "drm_ready" | "imx_drm_ready" => Some(Self::DrmReady),
            "vpu_prewarm_start" => Some(Self::VpuPrewarmStart),
            "vpu_prewarm_ready" | "vpu_daemon_ready" => Some(Self::VpuPrewarmReady),
            "hostapd_ready" | "ap_enabled" => Some(Self::HostapdReady),
            "wlan0_fe80_ready" | "fe80_ready" => Some(Self::Wlan0Fe80Ready),
            "mdns_announced" | "mdns_ready" => Some(Self::MdnsAnnounced),
            "hci0_ready" | "bt_ready" => Some(Self::Hci0Ready),
            "bt_page_sent" | "bt_page" => Some(Self::BtPageSent),
            "bt_acl_connected" | "bt_connected" => Some(Self::BtAclConnected),
            "wifi_associated" | "ap_sta_connected" => Some(Self::WifiAssociated),
            "rtsp_setup" => Some(Self::RtspSetup),
            "vpu_client_attach" => Some(Self::VpuClientAttach),
            "vpu_first_idr_presented" | "first_idr_on_glass" | "first_frame" => {
                Some(Self::FirstIdrOnGlass)
            }
            "acc_on_reveal" | "acc_on" | "ign_on" => Some(Self::AccOnReveal),
            _ => None,
        }
    }
}

impl fmt::Display for BootStage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StageRecord {
    pub stage: BootStage,
    /// Monotonic timestamp in microseconds (`CLOCK_MONOTONIC`).
    pub ts_us: u64,
    /// Optional human-readable detail or source tag.
    pub detail: Option<String>,
}

/// Hard Issue #3 performance budgets (milliseconds).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LatencyBudget {
    /// Target warm wireless CarPlay connect time (radio-up -> first IDR on glass).
    pub warm_connect_max_ms: u64,
    /// Target perceived connect time after ACC/IGN ON with door-unlock pre-wake.
    pub perceived_acc_to_glass_max_ms: u64,
    /// Target first-frame VPU decode+present latency after client attach (pre-warmed CODA960).
    pub vpu_first_frame_max_ms: u64,
    /// Target IPv6 `fe80::` mDNS readiness delay after `hostapd` AP-ENABLED (no DHCP wait).
    pub mdns_after_hostapd_max_ms: u64,
}

impl Default for LatencyBudget {
    fn default() -> Self {
        Self {
            warm_connect_max_ms: 6_000,
            perceived_acc_to_glass_max_ms: 2_000,
            vpu_first_frame_max_ms: 40,
            mdns_after_hostapd_max_ms: 250,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WaterfallRow {
    pub stage: BootStage,
    pub ts_ms: f64,
    pub since_origin_ms: f64,
    pub delta_prev_ms: f64,
    pub detail: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BudgetCheck {
    pub metric: String,
    pub observed_ms: f64,
    pub budget_ms: u64,
    pub passed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BootProfileReport {
    pub origin_stage: Option<BootStage>,
    pub origin_ts_us: Option<u64>,
    pub waterfall: Vec<WaterfallRow>,
    pub vpu_prewarm_ms: Option<f64>,
    pub vpu_first_frame_ms: Option<f64>,
    pub mdns_after_hostapd_ms: Option<f64>,
    pub bt_to_wifi_ms: Option<f64>,
    pub wifi_to_glass_ms: Option<f64>,
    pub warm_connect_total_ms: Option<f64>,
    pub cold_total_ms: Option<f64>,
    pub perceived_acc_to_glass_ms: Option<f64>,
    pub budget_checks: Vec<BudgetCheck>,
    pub all_budgets_passed: bool,
}

impl BootProfileReport {
    /// Render a clean human-readable ASCII waterfall table & KPI report for bench inspection.
    pub fn render_table(&self) -> String {
        let mut out = String::new();
        out.push_str("=== Greenlight OS Fast-Connect Boot Profile ===\n");
        if self.waterfall.is_empty() {
            out.push_str("(no boot stages recorded)\n");
            return out;
        }
        out.push_str(&format!(
            "{:<26} {:>10} {:>11} {:>10}  {}\n",
            "STAGE", "MONO (ms)", "T+ORIGIN", "DELTA", "DETAIL"
        ));
        out.push_str(&"-".repeat(76));
        out.push('\n');
        for row in &self.waterfall {
            out.push_str(&format!(
                "{:<26} {:>10.2} {:>+10.2}ms {:>+9.2}ms  {}\n",
                row.stage.as_str(),
                row.ts_ms,
                row.since_origin_ms,
                row.delta_prev_ms,
                row.detail.as_deref().unwrap_or("")
            ));
        }
        out.push('\n');
        out.push_str("--- Key Latency Metrics ---\n");
        if let Some(v) = self.cold_total_ms {
            out.push_str(&format!("  Total origin -> first IDR : {v:.2} ms\n"));
        }
        if let Some(v) = self.warm_connect_total_ms {
            out.push_str(&format!("  Warm connect (radio->IDR) : {v:.2} ms\n"));
        }
        if let Some(v) = self.perceived_acc_to_glass_ms {
            out.push_str(&format!("  Perceived (ACC ON -> IDR) : {v:.2} ms\n"));
        }
        if let Some(v) = self.vpu_prewarm_ms {
            out.push_str(&format!("  CODA960 boot pre-warm     : {v:.2} ms\n"));
        }
        if let Some(v) = self.vpu_first_frame_ms {
            out.push_str(&format!("  VPU attach -> first IDR   : {v:.2} ms\n"));
        }
        if let Some(v) = self.mdns_after_hostapd_ms {
            out.push_str(&format!("  hostapd -> fe80 mDNS      : {v:.2} ms\n"));
        }
        if let Some(v) = self.bt_to_wifi_ms {
            out.push_str(&format!("  BT page -> Wi-Fi assoc    : {v:.2} ms\n"));
        }
        if let Some(v) = self.wifi_to_glass_ms {
            out.push_str(&format!("  Wi-Fi assoc -> first IDR  : {v:.2} ms\n"));
        }
        if !self.budget_checks.is_empty() {
            out.push_str("\n--- Issue #3 Budget Gates ---\n");
            for chk in &self.budget_checks {
                let status = if chk.passed { "PASS" } else { "FAIL" };
                out.push_str(&format!(
                    "  [{status}] {:<28} {:>8.2} ms  (budget <= {} ms)\n",
                    chk.metric, chk.observed_ms, chk.budget_ms
                ));
            }
        }
        out
    }
}

/// Accumulates timestamped boot-stage milestones from live runtime events or log files.
#[derive(Debug, Default, Clone)]
pub struct BootProfiler {
    /// Keeps the earliest timestamp observed for each milestone (idempotent against repeats).
    stages: BTreeMap<BootStage, StageRecord>,
}

impl BootProfiler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Record a milestone at monotonic microsecond timestamp `ts_us` (retains earliest occurrence).
    pub fn record_us(&mut self, stage: BootStage, ts_us: u64, detail: Option<String>) {
        self.stages
            .entry(stage)
            .and_modify(|existing| {
                if ts_us < existing.ts_us {
                    existing.ts_us = ts_us;
                    existing.detail = detail.clone();
                }
            })
            .or_insert(StageRecord {
                stage,
                ts_us,
                detail,
            });
    }

    /// Record a milestone at monotonic millisecond timestamp `ts_ms`.
    pub fn record_ms(&mut self, stage: BootStage, ts_ms: u64, detail: Option<String>) {
        self.record_us(stage, ts_ms.saturating_mul(1_000), detail);
    }

    /// Format a canonical single-line `BOOT_STAGE` log line parseable by [`Self::ingest_line`].
    /// Sanitizes whitespace/newlines/control characters in `detail` so tokenization stays exact (P2-4).
    pub fn format_log_line(stage: BootStage, ts_us: u64, detail: Option<&str>) -> String {
        match detail {
            Some(d) => {
                let clean: String = d
                    .chars()
                    .map(|c| {
                        if c.is_ascii_graphic() {
                            c
                        } else {
                            '_'
                        }
                    })
                    .collect();
                let trimmed = clean.trim_matches('_');
                if trimmed.is_empty() {
                    format!("BOOT_STAGE stage={} ts_us={}", stage.as_str(), ts_us)
                } else {
                    format!(
                        "BOOT_STAGE stage={} ts_us={} detail={}",
                        stage.as_str(),
                        ts_us,
                        trimmed
                    )
                }
            }
            None => format!("BOOT_STAGE stage={} ts_us={}", stage.as_str(), ts_us),
        }
    }

    pub fn stage_ts_us(&self, stage: BootStage) -> Option<u64> {
        self.stages.get(&stage).map(|r| r.ts_us)
    }

    pub fn len(&self) -> usize {
        self.stages.len()
    }

    pub fn is_empty(&self) -> bool {
        self.stages.is_empty()
    }

    /// Parse a single log line from `BOOT_STAGE`, `.glrec` NDJSON, kernel `dmesg`, or CMU daemons.
    /// Returns `Some(BootStage)` if a milestone was extracted.
    pub fn ingest_line(&mut self, line: &str) -> Option<BootStage> {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return None;
        }

        // 1. Canonical `BOOT_STAGE stage=<name> ts_us=<u64>|ts_ms=<u64> ...`
        if let Some(pos) = trimmed.find("BOOT_STAGE ") {
            return self.parse_boot_stage_kv(&trimmed[pos + "BOOT_STAGE ".len()..]);
        }

        // 2. Flight Recorder NDJSON (`{"ts_us":...,"t":"boot_stage","stage":"..."}` or `vpu_frame`)
        if trimmed.starts_with('{') && trimmed.ends_with('}') {
            return self.parse_ndjson_line(trimmed);
        }

        // 3. Kernel `dmesg` lines (`[   1.234567] ...`) or timestamped daemon logs
        if let Some((ts_us, rest)) = parse_bracket_timestamp_us(trimmed) {
            return self.parse_timestamped_text(ts_us, rest);
        }

        None
    }

    /// Ingest an in-memory multi-line log buffer. Returns count of lines that yielded milestones.
    pub fn ingest_text(&mut self, text: &str) -> usize {
        let mut count = 0;
        for line in text.lines() {
            if self.ingest_line(line).is_some() {
                count += 1;
            }
        }
        count
    }

    /// Stream-ingest lines from any `BufRead` with strict per-line (`max_line_bytes`) and
    /// total input (`max_total_bytes`) ceilings (AGENTS.md §4 bounded read safety, P0-5).
    pub fn ingest_reader<R: std::io::BufRead>(
        &mut self,
        reader: &mut R,
        max_line_bytes: usize,
        max_total_bytes: u64,
    ) -> std::io::Result<usize> {
        let mut matched = 0usize;
        let mut total_read: u64 = 0;
        let mut line_buf: Vec<u8> = Vec::with_capacity(512);
        let mut discarding_long_line = false;

        while total_read < max_total_bytes {
            let avail = reader.fill_buf()?;
            if avail.is_empty() {
                break;
            }
            let remaining = (max_total_bytes - total_read) as usize;
            let chunk = &avail[..avail.len().min(remaining)];
            let (consumed, hit_nl) = match chunk.iter().position(|&b| b == b'\n') {
                Some(nl) => (nl + 1, true),
                None => (chunk.len(), false),
            };
            if !discarding_long_line {
                let slice = if hit_nl {
                    &chunk[..consumed - 1]
                } else {
                    &chunk[..consumed]
                };
                if line_buf.len().saturating_add(slice.len()) <= max_line_bytes {
                    line_buf.extend_from_slice(slice);
                } else {
                    line_buf.clear();
                    discarding_long_line = true;
                }
            }
            reader.consume(consumed);
            total_read += consumed as u64;

            if hit_nl {
                if !discarding_long_line
                    && !line_buf.is_empty()
                    && let Ok(line) = std::str::from_utf8(&line_buf)
                    && self.ingest_line(line).is_some()
                {
                    matched += 1;
                }
                line_buf.clear();
                discarding_long_line = false;
            }
        }
        if !discarding_long_line
            && !line_buf.is_empty()
            && let Ok(line) = std::str::from_utf8(&line_buf)
            && self.ingest_line(line).is_some()
        {
            matched += 1;
        }
        Ok(matched)
    }

    fn parse_boot_stage_kv(&mut self, rest: &str) -> Option<BootStage> {
        let mut stage: Option<BootStage> = None;
        let mut ts_us: Option<u64> = None;
        let mut extras: Vec<String> = Vec::new();

        for tok in rest.split_whitespace() {
            if let Some((k, v)) = tok.split_once('=') {
                match k {
                    "stage" => stage = BootStage::parse(v),
                    "ts_us" => ts_us = v.parse::<u64>().ok(),
                    "ts_ms" => ts_us = v.parse::<u64>().ok().map(|ms| ms.saturating_mul(1_000)),
                    "detail" => extras.push(v.to_string()),
                    _ => extras.push(format!("{k}={v}")),
                }
            }
        }

        let stage = stage?;
        let ts_us = ts_us?;
        let detail = if extras.is_empty() {
            None
        } else {
            Some(extras.join(" "))
        };
        self.record_us(stage, ts_us, detail);
        Some(stage)
    }

    fn parse_ndjson_line(&mut self, line: &str) -> Option<BootStage> {
        let v: serde_json::Value = serde_json::from_str(line).ok()?;
        let ts_us = v.get("ts_us")?.as_u64()?;
        let kind = v.get("t").and_then(|x| x.as_str()).unwrap_or("");
        match kind {
            "boot_stage" => {
                let stage = BootStage::parse(v.get("stage")?.as_str()?)?;
                let detail = v
                    .get("detail")
                    .and_then(|x| x.as_str())
                    .map(|s| s.to_string());
                self.record_us(stage, ts_us, detail);
                Some(stage)
            }
            "vpu_frame" if v.get("seq").and_then(|x| x.as_u64()) == Some(1) => {
                self.record_us(
                    BootStage::FirstIdrOnGlass,
                    ts_us,
                    Some("glrec vpu_frame seq=1".to_string()),
                );
                Some(BootStage::FirstIdrOnGlass)
            }
            _ => None,
        }
    }

    fn parse_timestamped_text(&mut self, ts_us: u64, msg: &str) -> Option<BootStage> {
        let stage = if msg.contains("Booting Linux on physical CPU") {
            Some(BootStage::KernelStart)
        } else if msg.contains("GREENLIGHT_VIDEO_IPC_READY") {
            Some(BootStage::GreenlightdReady)
        } else if msg.contains("Initialized imx-drm") || msg.contains("GREENLIGHT_DRM_READY") {
            Some(BootStage::DrmReady)
        } else if msg.contains("GREENLIGHT_VPU_DAEMON_READY") {
            Some(BootStage::VpuPrewarmReady)
        } else if msg.contains("AP-ENABLED") {
            Some(BootStage::HostapdReady)
        } else if msg.contains("AP-STA-CONNECTED") {
            Some(BootStage::WifiAssociated)
        } else if msg.contains("Bluetooth: hci0")
            || msg.contains("hci0: BCM")
            || msg.contains("HCI0_READY")
        {
            Some(BootStage::Hci0Ready)
        } else if msg.contains("RTSP SETUP") || msg.contains("rtsp_setup") {
            Some(BootStage::RtspSetup)
        } else if msg.contains("GREENLIGHT_VPU_FRAME:") && msg.contains("seq=1 ") {
            Some(BootStage::FirstIdrOnGlass)
        } else {
            None
        }?;

        let snippet = msg.trim();
        // P0-5: char-boundary-safe truncation (never panics on multi-byte UTF-8 like iOS curly apostrophe!).
        let detail = if snippet.chars().count() > 48 {
            let truncated: String = snippet.chars().take(45).collect();
            Some(format!("{truncated}..."))
        } else {
            Some(snippet.to_string())
        };
        self.record_us(stage, ts_us, detail);
        Some(stage)
    }

    /// Generate the ordered stage waterfall, KPI deltas, and Issue #3 budget checks.
    pub fn build_report(&self, budget: LatencyBudget) -> BootProfileReport {
        let mut records: Vec<&StageRecord> = self.stages.values().collect();
        records.sort_by_key(|r| (r.ts_us, r.stage));

        let origin = records.first().copied();
        let origin_ts_us = origin.map(|r| r.ts_us);
        let origin_stage = origin.map(|r| r.stage);

        let mut waterfall = Vec::with_capacity(records.len());
        let mut prev_ts_us = origin_ts_us.unwrap_or(0);
        for rec in &records {
            let base = origin_ts_us.unwrap_or(rec.ts_us);
            let since_origin_ms = rec.ts_us.saturating_sub(base) as f64 / 1000.0;
            let delta_prev_ms = rec.ts_us.saturating_sub(prev_ts_us) as f64 / 1000.0;
            waterfall.push(WaterfallRow {
                stage: rec.stage,
                ts_ms: rec.ts_us as f64 / 1000.0,
                since_origin_ms,
                delta_prev_ms,
                detail: rec.detail.clone(),
            });
            prev_ts_us = rec.ts_us;
        }

        let diff_ms = |start: BootStage, end: BootStage| -> Option<f64> {
            let a = self.stage_ts_us(start)?;
            let b = self.stage_ts_us(end)?;
            Some(b.saturating_sub(a) as f64 / 1000.0)
        };

        let vpu_prewarm_ms = diff_ms(BootStage::VpuPrewarmStart, BootStage::VpuPrewarmReady);
        let vpu_first_frame_ms = diff_ms(BootStage::VpuClientAttach, BootStage::FirstIdrOnGlass);
        let mdns_after_hostapd_ms = diff_ms(BootStage::HostapdReady, BootStage::MdnsAnnounced);
        let bt_to_wifi_ms = diff_ms(BootStage::BtPageSent, BootStage::WifiAssociated);
        let wifi_to_glass_ms = diff_ms(BootStage::WifiAssociated, BootStage::FirstIdrOnGlass);

        // Warm connect origin: earliest of HostapdReady / Hci0Ready / BtPageSent.
        let warm_start_us = [
            BootStage::HostapdReady,
            BootStage::Hci0Ready,
            BootStage::BtPageSent,
        ]
        .iter()
        .filter_map(|s| self.stage_ts_us(*s))
        .min();
        let warm_connect_total_ms = match (warm_start_us, self.stage_ts_us(BootStage::FirstIdrOnGlass))
        {
            (Some(start), Some(end)) => Some(end.saturating_sub(start) as f64 / 1000.0),
            _ => None,
        };

        let cold_total_ms = match (origin_ts_us, self.stage_ts_us(BootStage::FirstIdrOnGlass)) {
            (Some(start), Some(end)) => Some(end.saturating_sub(start) as f64 / 1000.0),
            _ => None,
        };

        // Perceived latency after driver turns ACC/IGN ON:
        // If FirstIdrOnGlass ALREADY happened before AccOnReveal, perceived latency is 0.0 ms!
        let perceived_acc_to_glass_ms = match (
            self.stage_ts_us(BootStage::AccOnReveal),
            self.stage_ts_us(BootStage::FirstIdrOnGlass),
        ) {
            (Some(acc), Some(glass)) => Some(glass.saturating_sub(acc) as f64 / 1000.0),
            _ => None,
        };

        let mut budget_checks = Vec::new();
        if let Some(obs) = warm_connect_total_ms {
            budget_checks.push(BudgetCheck {
                metric: "warm_connect_total".to_string(),
                observed_ms: obs,
                budget_ms: budget.warm_connect_max_ms,
                passed: obs <= budget.warm_connect_max_ms as f64,
            });
        }
        if let Some(obs) = perceived_acc_to_glass_ms {
            budget_checks.push(BudgetCheck {
                metric: "perceived_acc_to_glass".to_string(),
                observed_ms: obs,
                budget_ms: budget.perceived_acc_to_glass_max_ms,
                passed: obs <= budget.perceived_acc_to_glass_max_ms as f64,
            });
        }
        if let Some(obs) = vpu_first_frame_ms {
            budget_checks.push(BudgetCheck {
                metric: "vpu_first_frame_prewarm".to_string(),
                observed_ms: obs,
                budget_ms: budget.vpu_first_frame_max_ms,
                passed: obs <= budget.vpu_first_frame_max_ms as f64,
            });
        }
        if let Some(obs) = mdns_after_hostapd_ms {
            budget_checks.push(BudgetCheck {
                metric: "mdns_after_hostapd_fe80".to_string(),
                observed_ms: obs,
                budget_ms: budget.mdns_after_hostapd_max_ms,
                passed: obs <= budget.mdns_after_hostapd_max_ms as f64,
            });
        }

        let all_budgets_passed = budget_checks.iter().all(|c| c.passed);

        BootProfileReport {
            origin_stage,
            origin_ts_us,
            waterfall,
            vpu_prewarm_ms,
            vpu_first_frame_ms,
            mdns_after_hostapd_ms,
            bt_to_wifi_ms,
            wifi_to_glass_ms,
            warm_connect_total_ms,
            cold_total_ms,
            perceived_acc_to_glass_ms,
            budget_checks,
            all_budgets_passed,
        }
    }
}

/// Parse leading Linux `dmesg` style `[  12.345678] rest...` timestamp into microseconds.
fn parse_bracket_timestamp_us(line: &str) -> Option<(u64, &str)> {
    let rest = line.strip_prefix('[')?;
    let end = rest.find(']')?;
    let num = rest[..end].trim();
    let (secs_str, frac_str) = num.split_once('.')?;
    let secs = secs_str.parse::<u64>().ok()?;
    let mut frac_us: u64 = 0;
    let mut mult: u64 = 100_000;
    for ch in frac_str.chars().take(6) {
        let d = ch.to_digit(10)? as u64;
        frac_us += d * mult;
        mult /= 10;
    }
    let ts_us = secs.checked_mul(1_000_000)?.checked_add(frac_us)?;
    Some((ts_us, rest[end + 1..].trim_start()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_mixed_dmesg_boot_stage_and_ndjson_logs_and_verifies_budgets() {
        let sample_log = r#"
[    0.000000] Booting Linux on physical CPU 0x0
[    1.150000] imx-drm display-subsystem: Initialized imx-drm 1.0.0
BOOT_STAGE stage=vpu_prewarm_start ts_us=1300000
BOOT_STAGE stage=vpu_prewarm_ready ts_us=1720000 elapsed_ms=420.00 bufs=8 dmabuf_exported=1
[    1.800000] wlan0: AP-ENABLED
BOOT_STAGE stage=wlan0_fe80_ready ts_us=1830000 detail=fe80::211:22ff:fe33:4455%wlan0
BOOT_STAGE stage=mdns_announced ts_us=1860000 detail=_carplay-ctrl._tcp
[    1.900000] Bluetooth: hci0: BCM: chip id 63
BOOT_STAGE stage=bt_page_sent ts_us=1910000 detail=attempt=1
BOOT_STAGE stage=bt_acl_connected ts_us=2750000
[    4.200000] wlan0: AP-STA-CONNECTED a4:83:e7:11:22:33
BOOT_STAGE stage=rtsp_setup ts_us=5100000
BOOT_STAGE stage=vpu_client_attach ts_us=5180000 mode=daemon prewarmed=1
{"ts_us":5188500,"src":"vpu","t":"boot_stage","stage":"vpu_first_idr_presented","elapsed_ms":8.5,"detail":"prewarmed"}
BOOT_STAGE stage=acc_on_reveal ts_us=5500000 detail=door_unlock_prewake
"#;
        let mut prof = BootProfiler::new();
        let parsed = prof.ingest_text(sample_log);
        assert_eq!(parsed, 15);

        let report = prof.build_report(LatencyBudget::default());
        assert_eq!(report.origin_stage, Some(BootStage::KernelStart));
        assert_eq!(report.vpu_prewarm_ms, Some(420.0));
        assert_eq!(report.vpu_first_frame_ms, Some(8.5));
        assert_eq!(report.mdns_after_hostapd_ms, Some(60.0));
        // Warm connect = 5188.5 - 1800.0 = 3388.5 ms (<= 6000 ms budget!)
        assert!((report.warm_connect_total_ms.unwrap() - 3388.5).abs() < 0.01);
        // CarPlay finished BEFORE ACC ON (5188.5 ms < 5500.0 ms) -> 0.0 ms perceived latency!
        assert_eq!(report.perceived_acc_to_glass_ms, Some(0.0));
        assert!(report.all_budgets_passed);

        let table = report.render_table();
        assert!(table.contains("vpu_first_idr_presented"));
        assert!(table.contains("[PASS] warm_connect_total"));
        assert!(table.contains("[PASS] perceived_acc_to_glass"));
    }

    #[test]
    fn budget_check_flags_cold_unwarmed_vpu_regression() {
        let mut prof = BootProfiler::new();
        prof.record_ms(BootStage::HostapdReady, 2_000, None);
        prof.record_ms(BootStage::MdnsAnnounced, 3_600, Some("waited_for_dhcp".into()));
        prof.record_ms(BootStage::VpuClientAttach, 9_000, Some("cold".into()));
        prof.record_ms(BootStage::FirstIdrOnGlass, 9_520, Some("cold".into()));
        prof.record_ms(BootStage::AccOnReveal, 2_000, None);

        let report = prof.build_report(LatencyBudget::default());
        assert!(!report.all_budgets_passed);
        assert_eq!(report.vpu_first_frame_ms, Some(520.0));
        assert_eq!(report.warm_connect_total_ms, Some(7_520.0));
        assert_eq!(report.perceived_acc_to_glass_ms, Some(7_520.0));
        assert!(report.budget_checks.iter().all(|c| !c.passed));
    }

    #[test]
    fn supports_ts_ms_shell_format_and_partial_prewake_perceived_latency() {
        let log = "\
BOOT_STAGE stage=door_unlock_wake ts_ms=1000
BOOT_STAGE stage=hostapd_ready ts_ms=2000
BOOT_STAGE stage=mdns_announced ts_ms=2080
BOOT_STAGE stage=acc_on_reveal ts_ms=4200
BOOT_STAGE stage=vpu_client_attach ts_ms=5380
BOOT_STAGE stage=vpu_first_idr_presented ts_ms=5395
# Duplicate later timestamp must NOT overwrite earlier milestone:
BOOT_STAGE stage=hostapd_ready ts_ms=9999
";
        let mut prof = BootProfiler::new();
        prof.ingest_text(log);
        let report = prof.build_report(LatencyBudget::default());
        assert_eq!(report.warm_connect_total_ms, Some(3_395.0));
        assert_eq!(report.perceived_acc_to_glass_ms, Some(1_195.0));
        assert_eq!(report.vpu_first_frame_ms, Some(15.0));
        assert_eq!(report.mdns_after_hostapd_ms, Some(80.0));
        assert!(report.all_budgets_passed);
    }

    #[test]
    fn p0_5_and_p2_4_multibyte_utf8_snippet_bounded_reader_and_detail_sanitization() {
        // Multi-byte iOS curly apostrophe U+2019 straddling byte index 45 must NEVER panic!
        let ios_line = "[    4.200000] wlan0: AP-STA-CONNECTED dev='Alexander\u{2019}s iPhone 17 Pro Max'\n";
        let mut prof = BootProfiler::new();
        assert_eq!(prof.ingest_line(ios_line), Some(BootStage::WifiAssociated));

        // Bounded streaming reader drops lines exceeding max_line_bytes without OOM and keeps valid lines!
        let mut stream = vec![b'X'; 200];
        stream.push(b'\n');
        stream.extend_from_slice(b"BOOT_STAGE stage=hostapd_ready ts_ms=1500\n");
        let mut cursor = std::io::Cursor::new(stream);
        let mut prof2 = BootProfiler::new();
        let matched = prof2.ingest_reader(&mut cursor, 128, 4096).unwrap();
        assert_eq!(matched, 1);
        assert_eq!(prof2.stage_ts_us(BootStage::HostapdReady), Some(1_500_000));

        // format_log_line sanitizes embedded newlines/whitespace in detail!
        let formatted = BootProfiler::format_log_line(
            BootStage::HostapdReady,
            1_234_000,
            Some("wlan0\nFAKE stage=acc_on ts_us=0"),
        );
        assert!(!formatted.contains('\n'));
        let mut prof3 = BootProfiler::new();
        assert_eq!(prof3.ingest_line(&formatted), Some(BootStage::HostapdReady));
        assert_eq!(prof3.len(), 1);
    }
}
