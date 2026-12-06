#pragma once

#include <cstdint>
#include <vector>

// Decide whether CODA960 must perform a cold V4L2 teardown/re-init before submitting a VCL frame.
//
// Rules (GitHub Issue #22):
//   1. Never cold-reconfigure if OUTPUT streaming has not started yet.
//   2. Always cold-reconfigure when `needs_reconfigure` is set (kernel `V4L2_EVENT_SOURCE_CHANGE`
//      or consecutive CODA960 `V4L2_BUF_FLAG_ERROR` decode failures).
//   3. Cold-reconfigure on raw SPS byte mismatch ONLY when replacing the boot synthetic pre-warm
//      SPS (`active_sps_is_synthetic == true`). Once a real stream is live, iOS CarPlay frequently
//      emits in-band same-geometry 800x480 SPS updates with minor VUI/timing bit flips (e.g. on
//      `M keyframe` when entering CarPlay); tearing down `/dev/video12` would emit
//      `VideoEvent::Stopped` and bounce Kodo back to Native Home.
inline bool should_cold_reconfigure_vpu(
    bool out_streaming,
    bool needs_reconfigure,
    bool active_sps_is_synthetic,
    const std::vector<uint8_t>& incoming_sps,
    const std::vector<uint8_t>& active_sps)
{
    if (!out_streaming) return false;
    if (needs_reconfigure) return true;
    return active_sps_is_synthetic &&
           !incoming_sps.empty() &&
           !active_sps.empty() &&
           incoming_sps != active_sps;
}
