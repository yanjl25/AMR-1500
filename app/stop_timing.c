#include "stop_timing.h"
#include "drive_status.h"

_Static_assert(sizeof(amr_stop_timing_t) == 120u, "stop timing ABI");
volatile amr_stop_timing_t g_stop_timing = {.magic=0x53544D52u,.version=1u,.bytes=120u};
static uint32_t s_zero_baseline[2];
static uint32_t s_last_left, s_last_right, s_new_left, s_new_right;
static cmd_snapshot_t s_command;
static amr_motion_status_t s_motion;
static amr_can_target_submit_t s_submit;

static bool nonzero(const cmd_snapshot_t *cmd, amr_time_us_t now)
{
    return cmd->chassis.mode == CMD_MODE_VELOCITY && cmd->chassis.enable &&
        (cmd->chassis.linear != 0 || cmd->chassis.angular != 0) && amr_validity_ok(&cmd->validity,now);
}
static bool near(int32_t v) { return v >= -2 && v <= 2; }

void amr_stop_timing_observe(amr_time_us_t now, const cmd_snapshot_t *cmd,
    const amr_motion_status_t *motion, const amr_can_target_submit_t *submit,
    const state_drive_velocity_t *velocity, bool feedback_valid)
{
    if (g_stop_timing.state >= 3u) { return; }
    if (g_stop_timing.state == 0u) {
        if (!nonzero(cmd,now) || !feedback_valid || near(velocity->left) || near(velocity->right) ||
            (submit->valid_mask & 3u) != 3u || submit->value[0] == 0 || submit->value[1] == 0) { return; }
        g_stop_timing.armed_at=now;
        s_zero_baseline[0]=submit->zero_count[0];
        s_zero_baseline[1]=submit->zero_count[1];
        g_stop_timing.state=1u;
    }
    g_stop_timing.samples++;
    if (g_stop_timing.state == 1u) {
        if (nonzero(cmd,now) && motion->reason == AMR_MOTION_STOP_NONE) {
            g_stop_timing.cmd_until=cmd->validity.valid_until;
            g_stop_timing.cmd_stamp=cmd->validity.stamp;
            g_stop_timing.cmd_rx=cmd->rx_seq;
            g_stop_timing.session=cmd->session;
            s_zero_baseline[0]=submit->zero_count[0];
            s_zero_baseline[1]=submit->zero_count[1];
            if (amr_time_diff(now,g_stop_timing.armed_at) >= 10000000u) {
                g_stop_timing.incomplete_reason=1u; g_stop_timing.ended_at=now; g_stop_timing.state=4u;
            }
            return;
        }
        uint32_t reason=0u;
        const bool explicit_stop=cmd->chassis.mode == CMD_MODE_STOP && amr_validity_ok(&cmd->validity,now);
        if (explicit_stop) { reason|=2u; }
        if (cmd->chassis.mode == CMD_MODE_ESTOP) { reason|=4u; }
        if (cmd->session != g_stop_timing.session) { reason|=8u; }
        const bool superseded_before_expiry=explicit_stop && cmd->session == g_stop_timing.session &&
            g_stop_timing.cmd_until != 0u && !amr_time_reached(cmd->validity.stamp,g_stop_timing.cmd_until);
        if (!superseded_before_expiry && g_stop_timing.cmd_until != 0u &&
            amr_time_reached(now,g_stop_timing.cmd_until)) { reason|=1u; }
        if (motion->reason == AMR_MOTION_STOP_SAFETY) { reason|=16u; }
        if (reason == 0u) { reason=32u; }
        g_stop_timing.reason=reason;
        g_stop_timing.motion_reason=(uint32_t)motion->reason;
        g_stop_timing.event_observed_at=now;
        /* Explicit STOP receipt and TTL deadline are exact local references.
         * For concurrent causes/ESTOP/session loss only the 5ms observation is known. */
        g_stop_timing.reference_at=now;
        if (reason == 2u) {
            g_stop_timing.reference_at=cmd->validity.stamp;
            g_stop_timing.cmd_rx=cmd->rx_seq;
            g_stop_timing.flags|=4u;
        } else if (reason == 1u) {
            g_stop_timing.reference_at=g_stop_timing.cmd_until;
            g_stop_timing.flags|=4u;
        }
        g_stop_timing.state=2u;
    }
    if (nonzero(cmd,now) && motion->reason == AMR_MOTION_STOP_NONE) {
        g_stop_timing.incomplete_reason=2u;g_stop_timing.ended_at=now;g_stop_timing.state=4u;return;
    }
    if ((g_stop_timing.flags & 1u) == 0u && submit->zero_count[0] != s_zero_baseline[0]) {
        g_stop_timing.left_zero_at=submit->zero_at[0];g_stop_timing.left_zero_count=submit->zero_count[0];
        g_stop_timing.left_zero_seen_at=now;g_stop_timing.flags|=1u;
    }
    if ((g_stop_timing.flags & 2u) == 0u && submit->zero_count[1] != s_zero_baseline[1]) {
        g_stop_timing.right_zero_at=submit->zero_at[1];g_stop_timing.right_zero_count=submit->zero_count[1];
        g_stop_timing.right_zero_seen_at=now;g_stop_timing.flags|=2u;
    }
    g_stop_timing.left_mm_s=velocity->left;g_stop_timing.right_mm_s=velocity->right;
    g_stop_timing.left_feedback_at=velocity->left_stamp;g_stop_timing.right_feedback_at=velocity->right_stamp;
    if (feedback_valid && near(velocity->left) && near(velocity->right) &&
        amr_time_reached(velocity->left_stamp,g_stop_timing.reference_at) &&
        amr_time_reached(velocity->right_stamp,g_stop_timing.reference_at)) {
        if ((g_stop_timing.flags & 8u) == 0u) {
            g_stop_timing.near_zero_started_at=now;g_stop_timing.flags|=8u;
            s_last_left=velocity->left_stamp;s_last_right=velocity->right_stamp;
            s_new_left=1u;s_new_right=1u;
        }
        if (velocity->left_stamp != s_last_left) {s_new_left++;s_last_left=velocity->left_stamp;}
        if (velocity->right_stamp != s_last_right) {s_new_right++;s_last_right=velocity->right_stamp;}
        if (amr_time_diff(now,g_stop_timing.near_zero_started_at) >= 100000u && s_new_left >= 2u && s_new_right >= 2u &&
            (g_stop_timing.flags & 3u) == 3u) {
            g_stop_timing.near_zero_confirmed_at=now;g_stop_timing.ended_at=now;g_stop_timing.state=3u;
        }
    } else {
        if (!feedback_valid) {g_stop_timing.invalid_feedback_samples++;}
        g_stop_timing.flags &= ~8u;
    }
    if (g_stop_timing.state == 2u && amr_time_diff(now,g_stop_timing.event_observed_at) >= 2000000u) {
        g_stop_timing.incomplete_reason=3u;g_stop_timing.ended_at=now;g_stop_timing.state=4u;
    }
}

void amr_stop_timing_tick(amr_time_us_t now, const state_drive_velocity_t *velocity)
{
    if (g_stop_timing.state >= 3u) {return;}
    cmd_snapshot_read(&s_command);amr_motion_read_status(&s_motion);amr_can_bus_get_target_submit(&s_submit);
    amr_stop_timing_observe(now,&s_command,&s_motion,&s_submit,velocity,amr_drive_status_valid(velocity,now));
}
