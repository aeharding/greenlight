//! Greenlight OS Fast-Connect Primitives (`greenlight-fastconnect`).
//!
//! Houses:
//! 1. [`prewake::PreWakeController`]: BCM CAN door-unlock headless pre-wake state machine with
//!    backlight strictly forced to `0`, bounded 12V battery timeout + low-voltage abort, and
//!    FMVSS 111 unconditional `0 ms` Reverse override.
//! 2. [`profiler::BootStage`] & [`profiler::BootProfiler::format_log_line`]: Canonical monotonic
//!    `BOOT_STAGE` waterfall log formatter parsed by `scripts/bench-e2e.sh`.

pub mod prewake;
pub mod profiler;
