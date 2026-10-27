#include "wheel_trace.h"
#include "cmd_snapshot.h"
#include "motion_control.h"
#include "drive_status.h"
#include "can_bus.h"

#define TRACE_CAPACITY 96u
/* All entries have 32-bit slots; signed values retain their two's complement.
 * No allocation, printing, motor writes or remote rearm interface. */
typedef struct {
    uint32_t now, rx, exec, cmd_stamp, cmd_until, cmd_mode, cmd_enable;
    int32_t cmd_linear, cmd_angular;
    uint32_t cmd_valid, active, reason;
    int32_t drive_left, drive_right, left_tpdo_raw;
    uint32_t left_tpdo_at;
    int32_t left_sdo_raw;
    uint32_t left_sdo_at, left_selected_at, source_flags;
    int32_t left_sdo_target, right_tpdo_raw;
    uint32_t right_tpdo_at;
    int32_t right_sdo_raw;
    uint32_t right_sdo_at, right_selected_at;
    int32_t right_sdo_target, left_mm_s, right_mm_s, angular_mrad_s;
    uint32_t feedback_valid, successful_pairs;
    int32_t left_position, right_position, submitted_left, submitted_right;
    uint32_t left_submit_at, right_submit_at, left_submit_count, right_submit_count, submit_valid_mask;
} trace_row_t;
_Static_assert(sizeof(trace_row_t) == 164u, "trace ABI");

typedef struct {
    uint32_t magic, version, capacity, row_bytes, write, count, state, trigger;
    uint32_t started_at, ended_at;
    trace_row_t rows[TRACE_CAPACITY];
} trace_buffer_t;

/* Volatile makes SWD-visible writes and header ordering explicit.
 * Single writer: MotionTask. Reader must require frozen state=2 and recheck it. */
volatile trace_buffer_t g_wheel_trace = {
    .magic=0x57485452u, .version=2u, .capacity=TRACE_CAPACITY, .row_bytes=164u
};
static amr_time_us_t s_last_nonzero;
static cmd_snapshot_t s_cmd;
static cmd_tracking_t s_tracking;
static amr_motion_status_t s_motion;
static trace_row_t s_row;
static amr_can_target_submit_t s_submit;

void amr_wheel_trace_tick(amr_time_us_t now, const amr_motor_status_t *left,
                          const amr_motor_status_t *right,
                          const state_drive_velocity_t *velocity)
{
    if (g_wheel_trace.state == 2u || left == NULL || right == NULL || velocity == NULL) { return; }
    cmd_snapshot_read(&s_cmd);
    const bool valid = s_cmd.chassis.mode != CMD_MODE_ESTOP && amr_validity_ok(&s_cmd.validity, now);
    const bool nonzero = valid && s_cmd.chassis.mode == CMD_MODE_VELOCITY &&
        s_cmd.chassis.enable && (s_cmd.chassis.linear != 0 || s_cmd.chassis.angular != 0);
    if (g_wheel_trace.state == 0u) {
        if (!nonzero) { return; }
        g_wheel_trace.started_at = now;
        g_wheel_trace.state = 1u;
    }
    if (nonzero) { s_last_nonzero = now; }
    cmd_snapshot_read_tracking(&s_tracking);
    amr_motion_read_status(&s_motion);
    amr_can_bus_get_target_submit(&s_submit);
    const bool feedback_valid = amr_drive_status_valid(velocity, now);
    s_row = (trace_row_t){
        .now=now, .rx=s_tracking.last_rx_seq, .exec=s_tracking.last_exec_seq,
        .cmd_stamp=s_cmd.validity.stamp, .cmd_until=s_cmd.validity.valid_until,
        .cmd_mode=(uint32_t)s_cmd.chassis.mode, .cmd_enable=s_cmd.chassis.enable,
        .cmd_linear=s_cmd.chassis.linear, .cmd_angular=s_cmd.chassis.angular,
        .cmd_valid=valid, .active=s_motion.active, .reason=(uint32_t)s_motion.reason,
        .drive_left=s_motion.drive[0], .drive_right=s_motion.drive[1],
        .left_tpdo_raw=left->velocity, .left_tpdo_at=left->last_fb,
        .left_sdo_raw=left->velocity_sdo, .left_sdo_at=left->last_velocity_sdo,
        .left_selected_at=velocity->left_stamp,
        .source_flags=(left->fb_seen ? 1u:0u) | (left->velocity_sdo_seen ? 2u:0u) |
            (right->fb_seen ? 4u:0u) | (right->velocity_sdo_seen ? 8u:0u) |
            (left->online ? 16u:0u) | (right->online ? 32u:0u),
        .left_sdo_target=left->target_cmd, .right_tpdo_raw=right->velocity,
        .right_tpdo_at=right->last_fb, .right_sdo_raw=right->velocity_sdo,
        .right_sdo_at=right->last_velocity_sdo, .right_selected_at=velocity->right_stamp,
        .right_sdo_target=right->target_cmd, .left_mm_s=velocity->left,
        .right_mm_s=velocity->right, .angular_mrad_s=velocity->angular,
        .feedback_valid=feedback_valid, .successful_pairs=s_motion.cmds,
        .left_position=left->position_inc, .right_position=right->position_inc,
        .submitted_left=s_submit.value[0], .submitted_right=s_submit.value[1],
        .left_submit_at=s_submit.at[0], .right_submit_at=s_submit.at[1],
        .left_submit_count=s_submit.count[0], .right_submit_count=s_submit.count[1],
        .submit_valid_mask=s_submit.valid_mask
    };
    g_wheel_trace.rows[g_wheel_trace.write] = s_row;
    g_wheel_trace.write = (g_wheel_trace.write + 1u) % TRACE_CAPACITY;
    if (g_wheel_trace.count < TRACE_CAPACITY) { g_wheel_trace.count++; }
    uint32_t trigger = 0u;
    if (nonzero && feedback_valid &&
        (velocity->left < -5 || velocity->right < -5)) { trigger=1u; }
    else if (amr_time_diff(now, s_last_nonzero) >= 200000u) { trigger=2u; }
    else if (amr_time_diff(now, g_wheel_trace.started_at) >= 2000000u) { trigger=3u; }
    if (trigger != 0u) {
        g_wheel_trace.trigger=trigger;
        g_wheel_trace.ended_at=now;
        g_wheel_trace.state=2u;
    }
}
