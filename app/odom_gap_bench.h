#ifndef AMR_ODOM_GAP_BENCH_H
#define AMR_ODOM_GAP_BENCH_H
#include "drive_odometry.h"
/* Dedicated opt-in diagnostic. No CAN/motor writes, reset or safety clearing.
 * State: 0 waiting, 1 baseline, 2 gap, 3 restored, 4 done, 5 aborted. */
typedef struct {
    uint32_t state,abort_code,baseline_at,gap_at,resume_at,invalid_at,done_at;
    uint32_t gap_ticks,restored_ticks,invalid_gap_ticks,unexpected_valid_ticks;
    uint32_t last_fault,last_updates;
    int32_t before_x,before_y,before_yaw,after_x,after_y,after_yaw;
    uint32_t frozen_fb_at,frozen_sdo_at;
    int32_t frozen_fb_position,frozen_sdo_position;
} amr_odom_gap_bench_t;
extern amr_odom_gap_bench_t g_odom_gap_bench;
void amr_odom_gap_bench_input(amr_odom_gap_bench_t *b,amr_motor_status_t *left,
    amr_time_us_t now,bool safe,const state_drive_odometry_t *previous);
void amr_odom_gap_bench_observe(amr_odom_gap_bench_t *b,
    const state_drive_odometry_t *pose,amr_time_us_t now);
#endif
