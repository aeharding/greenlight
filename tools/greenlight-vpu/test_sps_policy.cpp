// Unit tests for CODA960 VPU SPS cold-reconfigure policy (GitHub Issue #22).

#include "sps_policy.h"

#include <cassert>
#include <cstdio>

int main() {
    const std::vector<uint8_t> prewarm_sps = {0x67, 0x64, 0x00, 0x1F, 0xAC, 0xD9, 0x40, 0xC8};
    const std::vector<uint8_t> carplay_sps_a = {
        0x67, 0x64, 0x00, 0x20, 0xAC, 0x2B, 0x40, 0x64, 0x0F, 0x68,
        0x40, 0x00, 0x00, 0x03, 0x00, 0x40, 0x00, 0x00, 0x0F, 0x03
    };
    // Same 800x480 geometry with minor VUI/timing bit flip (iOS M-keyframe AVCC config).
    std::vector<uint8_t> carplay_sps_vui_flip = carplay_sps_a;
    carplay_sps_vui_flip.back() ^= 0x01;
    const std::vector<uint8_t> empty_sps;

    // 1. Not streaming -> never cold-reconfigure.
    assert(!should_cold_reconfigure_vpu(false, true, true, carplay_sps_a, prewarm_sps));
    assert(!should_cold_reconfigure_vpu(false, false, true, carplay_sps_a, prewarm_sps));

    // 2. First real stream SPS replacing synthetic pre-warm SPS -> cold-reconfigure once.
    assert(should_cold_reconfigure_vpu(true, false, true, carplay_sps_a, prewarm_sps));

    // 3. Synthetic pre-warm SPS matching incoming SPS or absent -> zero-reconfig warm fast path.
    assert(!should_cold_reconfigure_vpu(true, false, true, prewarm_sps, prewarm_sps));
    assert(!should_cold_reconfigure_vpu(true, false, true, empty_sps, prewarm_sps));

    // 4. Issue #22 regression: live real stream receiving same-geometry VUI/timing bit flip
    //    MUST NOT cold-reconfigure (prevents 52ms teardown + VideoEvent::Stopped bounce!).
    assert(!should_cold_reconfigure_vpu(true, false, false, carplay_sps_vui_flip, carplay_sps_a));
    assert(!should_cold_reconfigure_vpu(true, false, false, carplay_sps_a, carplay_sps_a));
    assert(!should_cold_reconfigure_vpu(true, false, false, empty_sps, carplay_sps_a));

    // 5. Genuine geometry/profile change signaled via V4L2_EVENT_SOURCE_CHANGE or decode errors
    //    (needs_reconfigure == true) -> ALWAYS cold-reconfigure while streaming.
    assert(should_cold_reconfigure_vpu(true, true, false, carplay_sps_vui_flip, carplay_sps_a));
    assert(should_cold_reconfigure_vpu(true, true, false, carplay_sps_a, carplay_sps_a));
    assert(should_cold_reconfigure_vpu(true, true, false, empty_sps, carplay_sps_a));

    std::printf("test_sps_policy: ALL PASS\n");
    return 0;
}
