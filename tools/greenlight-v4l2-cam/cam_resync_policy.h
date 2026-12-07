/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Pure C11 state machine governing backup camera FIM / IN_LOCK / V4L2_BUF_FLAG_ERROR resyncs.
 *
 * Guarantees (Drive #3 -> Drive #4):
 *   1. Park -> Reverse (demand 0 -> 1) requests draining stale queued FIM events and resets
 *      per-session counters so stale Park events never trigger a Reverse-enter double stall.
 *   2. When ADV7182 I2C lock telemetry is available, FIM events arriving while unlocked or
 *      before the 1-shot IN_LOCK V-sync snap are ignored.
 *   3. Post-lock FIM resyncs enforce a 3000 ms cooldown AND a strict cap of 2 resyncs per
 *      Reverse engagement so an off-spec OEM analog camera oscillator can never cause an
 *      infinite ~1 s reset loop.
 *   4. Hardware V4L2_BUF_FLAG_ERROR (IPU NFB4EOF) recovery stays active across cooldowns.
 */
#ifndef GREENLIGHT_CAM_RESYNC_POLICY_H
#define GREENLIGHT_CAM_RESYNC_POLICY_H

#include <stdint.h>

#define FIM_RESYNC_COOLDOWN_MS      3000u
#define MAX_FIM_RESYNCS_PER_REVERSE 2u
#define CAM_FIM_DRAIN_MAX_EVENTS    64

typedef int (*CamPollPriFn)(void *ctx);
typedef int (*CamDqEventFn)(void *ctx, uint32_t *out_type, uint32_t *out_pending);

/* Non-blocking, bounded V4L2 event drain:
 * ALWAYS checks poll(POLLPRI, timeout=0) BEFORE invoking VIDIOC_DQEVENT so kernel
 * v4l2_event_dequeue() can NEVER sleep/deadlock on an empty queue, stops immediately
 * on ENOENT/EAGAIN (dq_fn < 0) or pending == 0, and caps iterations at CAM_FIM_DRAIN_MAX_EVENTS. */
static inline int cam_drain_events_nonblocking(
    CamPollPriFn poll_pri_fn, CamDqEventFn dq_fn, void *ctx, uint32_t target_type)
{
    int saw_target = 0;
    for (int i = 0; i < CAM_FIM_DRAIN_MAX_EVENTS; i++) {
        if (!poll_pri_fn(ctx)) {
            break;
        }
        uint32_t ev_type = 0;
        uint32_t pending = 0;
        if (dq_fn(ctx, &ev_type, &pending) < 0) {
            break;
        }
        if (ev_type == target_type) {
            saw_target = 1;
        }
        if (pending == 0u) {
            break;
        }
    }
    return saw_target;
}

typedef struct {
    int prev_demand;
    int snap_done;
    unsigned fim_resyncs_this_reverse;
    int fim_cap_logged;
    uint64_t last_resync_ms;
} CamResyncState;

static inline void cam_resync_init(CamResyncState *st) {
    st->prev_demand = 0;
    st->snap_done = 0;
    st->fim_resyncs_this_reverse = 0;
    st->fim_cap_logged = 0;
    st->last_resync_ms = 0;
}

/* Update Reverse demand state. Returns 1 on a 0 -> 1 rising edge (caller must drain stale FIM events). */
static inline int cam_resync_on_demand(CamResyncState *st, int demand) {
    if (!demand) {
        st->prev_demand = 0;
        st->snap_done = 0;
        st->fim_resyncs_this_reverse = 0;
        st->fim_cap_logged = 0;
        return 0;
    }
    if (!st->prev_demand) {
        st->prev_demand = 1;
        st->snap_done = 0;
        st->fim_resyncs_this_reverse = 0;
        st->fim_cap_logged = 0;
        return 1;
    }
    return 0;
}

static inline int cam_resync_cooldown_ok(const CamResyncState *st, uint64_t now_ms) {
    if (st->last_resync_ms == 0) {
        return 1;
    }
    if (now_ms < st->last_resync_ms) {
        return 0;
    }
    return (now_ms - st->last_resync_ms) >= FIM_RESYNC_COOLDOWN_MS;
}

static inline int cam_resync_fim_cap_reached(const CamResyncState *st) {
    return st->fim_resyncs_this_reverse >= MAX_FIM_RESYNCS_PER_REVERSE;
}

static inline int cam_resync_should_in_lock_snap(const CamResyncState *st, int demand, int hw_locked) {
    return (demand && hw_locked == 1 && !st->snap_done) ? 1 : 0;
}

static inline void cam_resync_record_in_lock_snap(CamResyncState *st, uint64_t now_ms) {
    st->snap_done = 1;
    st->last_resync_ms = now_ms;
}

static inline int cam_resync_should_fim(
    const CamResyncState *st, int demand, int i2c_ok, int hw_locked, uint64_t now_ms)
{
    if (!demand) {
        return 0;
    }
    if (i2c_ok && (hw_locked != 1 || !st->snap_done)) {
        return 0;
    }
    if (cam_resync_fim_cap_reached(st)) {
        return 0;
    }
    return cam_resync_cooldown_ok(st, now_ms);
}

static inline void cam_resync_record_fim(CamResyncState *st, uint64_t now_ms) {
    st->fim_resyncs_this_reverse++;
    st->last_resync_ms = now_ms;
}

static inline int cam_resync_should_buf_err(const CamResyncState *st, int demand, uint64_t now_ms) {
    if (!demand) {
        return 0;
    }
    return cam_resync_cooldown_ok(st, now_ms);
}

static inline void cam_resync_record_buf_err(CamResyncState *st, uint64_t now_ms) {
    st->last_resync_ms = now_ms;
}

#endif /* GREENLIGHT_CAM_RESYNC_POLICY_H */
