#ifndef AMR_STOP_TIMING_H
#define AMR_STOP_TIMING_H
#include "cmd_snapshot.h"
#include "can_bus.h"
#include "motion_control.h"
#include "state_snapshot.h"

/* One-shot diagnostics, no control writes, allocation, printing or remote rearm.
 * state: 0 waiting, 1 actual motion armed, 2 stopping, 3 frozen complete,
 * 4 frozen incomplete. reason is a bit mask, not a causal ranking. */
typedef struct {
    uint32_t magic, version, bytes, state, reason, flags;
    uint32_t armed_at, event_observed_at, reference_at, cmd_until, cmd_stamp;
    uint32_t cmd_rx, session, motion_reason;
    uint32_t left_zero_at, right_zero_at, left_zero_count, right_zero_count;
    uint32_t left_zero_seen_at, right_zero_seen_at;
    uint32_t near_zero_started_at, near_zero_confirmed_at;
    uint32_t left_feedback_at, right_feedback_at;
    int32_t left_mm_s, right_mm_s;
    uint32_t samples, invalid_feedback_samples, ended_at, incomplete_reason;
} amr_stop_timing_t;
extern volatile amr_stop_timing_t g_stop_timing;
void amr_stop_timing_observe(amr_time_us_t now, const cmd_snapshot_t *cmd,
    const amr_motion_status_t *motion, const amr_can_target_submit_t *submit,
    const state_drive_velocity_t *velocity, bool feedback_valid);
void amr_stop_timing_tick(amr_time_us_t now, const state_drive_velocity_t *velocity);
#endif
