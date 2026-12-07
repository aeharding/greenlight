/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host unit tests for backup camera FIM / IN_LOCK resync state machine (Drive #3/#4). */

#include "cam_resync_policy.h"

#include <assert.h>
#include <stdio.h>

int main(void) {
    CamResyncState st;
    cam_resync_init(&st);

    /* 1. Idle in Park (demand=0): FIM / buf error never trigger resync. */
    assert(cam_resync_on_demand(&st, 0) == 0);
    assert(cam_resync_should_fim(&st, /*demand=*/0, /*i2c_ok=*/1, /*hw_locked=*/0, 1000) == 0);
    assert(cam_resync_should_buf_err(&st, /*demand=*/0, 1000) == 0);

    /* 2. Park -> Reverse (demand 0 -> 1): MUST request draining stale queued FIM events! */
    assert(cam_resync_on_demand(&st, 1) == 1);
    assert(cam_resync_on_demand(&st, 1) == 0); /* steady demand=1 does not re-trigger drain */

    /* 3. Drive #3 bug: FIM arriving while camera is still warming up (hw_locked==0) OR before
     *    the 1-shot IN_LOCK snap MUST NOT fire a premature resync (prevents 1.33s double stall!). */
    assert(cam_resync_should_fim(&st, 1, 1, /*hw_locked=*/0, 1100) == 0);
    assert(cam_resync_should_fim(&st, 1, 1, /*hw_locked=*/1, 1150) == 0); /* snap not done yet */

    /* 4. First hardware lock of this Reverse session -> triggers ONE latched V-sync snap. */
    assert(cam_resync_should_in_lock_snap(&st, 1, /*hw_locked=*/0) == 0);
    assert(cam_resync_should_in_lock_snap(&st, 1, /*hw_locked=*/1) == 1);
    cam_resync_record_in_lock_snap(&st, 1200);
    assert(cam_resync_should_in_lock_snap(&st, 1, /*hw_locked=*/1) == 0); /* strictly 1-shot */

    /* 5. FIM within 3000ms cooldown after snap -> suppressed. */
    assert(cam_resync_should_fim(&st, 1, 1, 1, 2000) == 0);
    assert(cam_resync_should_fim(&st, 1, 1, 1, 4199) == 0);

    /* 6. Genuine post-lock FIM glitches after cooldown -> allowed up to MAX_FIM_RESYNCS_PER_REVERSE (2),
     *    then CAPPED so an off-spec analog camera crystal can NEVER infinite-loop every ~1s! */
    assert(cam_resync_should_fim(&st, 1, 1, 1, 4200) == 1);
    cam_resync_record_fim(&st, 4200);
    assert(st.fim_resyncs_this_reverse == 1);

    assert(cam_resync_should_fim(&st, 1, 1, 1, 7199) == 0); /* cooldown */
    assert(cam_resync_should_fim(&st, 1, 1, 1, 7200) == 1);
    cam_resync_record_fim(&st, 7200);
    assert(st.fim_resyncs_this_reverse == 2);
    assert(cam_resync_fim_cap_reached(&st) == 1);

    /* 3rd FIM event in same Reverse engagement -> capped (returns 0 forever until Reverse exit)! */
    assert(cam_resync_should_fim(&st, 1, 1, 1, 20000) == 0);
    assert(cam_resync_should_fim(&st, 1, 1, 1, 90000) == 0);

    /* Hardware V4L2_BUF_FLAG_ERROR still recovers after cooldown even if FIM cap reached. */
    assert(cam_resync_should_buf_err(&st, 1, 8000) == 0);
    assert(cam_resync_should_buf_err(&st, 1, 10200) == 1);
    cam_resync_record_buf_err(&st, 10200);

    /* 7. Exit Reverse (1 -> 0) and re-enter (0 -> 1): fresh 1-shot snap + fresh FIM cap budget! */
    assert(cam_resync_on_demand(&st, 0) == 0);
    assert(st.fim_resyncs_this_reverse == 0);
    assert(st.snap_done == 0);
    assert(cam_resync_on_demand(&st, 1) == 1);
    assert(cam_resync_should_in_lock_snap(&st, 1, 1) == 1);
    cam_resync_record_in_lock_snap(&st, 30000);
    assert(cam_resync_should_fim(&st, 1, 1, 1, 33000) == 1);

    /* 8. Legacy mode (i2c_ok == 0): FIM allowed after cooldown without IN_LOCK gate, still capped at 2. */
    cam_resync_init(&st);
    assert(cam_resync_on_demand(&st, 1) == 1);
    assert(cam_resync_should_fim(&st, 1, /*i2c_ok=*/0, /*hw_locked=*/-1, 1000) == 1);
    cam_resync_record_fim(&st, 1000);
    assert(cam_resync_should_fim(&st, 1, 0, -1, 4000) == 1);
    cam_resync_record_fim(&st, 4000);
    assert(cam_resync_should_fim(&st, 1, 0, -1, 9000) == 0); /* capped */

    printf("test_cam_resync_policy: ALL PASS\n");
    return 0;
}
