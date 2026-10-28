#ifndef AMR_LIFT_LOWER_HOME_BENCH_H
#define AMR_LIFT_LOWER_HOME_BENCH_H
#include "lift_jog_bench.h"
/* Empty-load experiment in raw units. Never approves production calibration,
 * brake holding or a formal home origin. One full cycle per MCU boot. */
typedef enum {LHB_SEEK=1,LHB_BACKOFF,LHB_FINE,LHB_COMPLETE} lift_home_stage_t;
typedef struct {
    lift_jog_bench_t common;
    lift_home_stage_t stage;
    amr_time_us_t stage_at,watch_at;
    int32_t stage_position,watch_position,first_edge,exit_edge,fine_edge;
    bool first_edge_seen,exit_edge_seen,fine_edge_seen,stage_pending;
    bool repeat_lower;
    uint32_t cycle_count;
    int32_t fine_edges[3];
    bool hold_velocity_excursion;
    amr_time_us_t hold_velocity_since;
} lift_lower_home_bench_t;
void amr_lift_lower_home_init(lift_lower_home_bench_t *ctx,uint32_t cookie,amr_time_us_t now);
void amr_lift_lower_repeat_init(lift_lower_home_bench_t *ctx,uint32_t cookie,amr_time_us_t now);
void amr_lift_lower_home_step(lift_lower_home_bench_t *ctx,const lift_jog_feedback_t *feedback,
    const lift_jog_request_t *request,amr_time_us_t now);
void amr_lift_lower_home_report(lift_lower_home_bench_t *ctx,int32_t target,amr_rc_t rc,amr_time_us_t now);
#endif
