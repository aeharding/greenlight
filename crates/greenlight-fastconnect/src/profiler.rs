//! Canonical `BOOT_STAGE` monotonic waterfall milestone definitions & formatter.

use serde::{Deserialize, Serialize};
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
}

impl fmt::Display for BootStage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Formatter for single-line monotonic `BOOT_STAGE` telemetry lines parsed by `scripts/bench-e2e.sh`.
pub struct BootProfiler;

impl BootProfiler {
    /// Format a canonical single-line `BOOT_STAGE` log line, sanitizing whitespace/control chars
    /// in `detail` so downstream log tokenization stays exact.
    pub fn format_log_line(stage: BootStage, ts_us: u64, detail: Option<&str>) -> String {
        match detail {
            Some(d) => {
                let clean: String = d
                    .chars()
                    .map(|c| if c.is_ascii_graphic() { c } else { '_' })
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn format_log_line_emits_canonical_tokens_and_sanitizes_detail() {
        assert_eq!(
            BootProfiler::format_log_line(BootStage::GreenlightdReady, 123_456, Some("exec")),
            "BOOT_STAGE stage=greenlightd_ready ts_us=123456 detail=exec"
        );
        assert_eq!(
            BootProfiler::format_log_line(BootStage::FirstIdrOnGlass, 9_000, None),
            "BOOT_STAGE stage=vpu_first_idr_presented ts_us=9000"
        );
        assert_eq!(
            BootProfiler::format_log_line(
                BootStage::DrmReady,
                42,
                Some("  kodo gles2\nframe 0  ")
            ),
            "BOOT_STAGE stage=drm_ready ts_us=42 detail=kodo_gles2_frame_0"
        );
        assert_eq!(
            BootProfiler::format_log_line(BootStage::DrmReady, 42, Some("   \n\t  ")),
            "BOOT_STAGE stage=drm_ready ts_us=42"
        );
    }
}
