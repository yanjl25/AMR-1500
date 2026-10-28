#ifndef AMR_LIFT_JOG_BENCH_H
#define AMR_LIFT_JOG_BENCH_H
#include "amr_types.h"
/* Experimental raw-unit probe. No production calibration or holding approval.
 * One pulse per MCU boot. DOWN ~1mm/s <=2s; separate upper-edge return
 * ~0.5mm/s <=5s. Neither profile establishes the lower-limit home origin. */
#define LIFT_JOG_RAW_TARGET 195626
#define LIFT_JOG_RETURN_RAW_TARGET (-97813)
#define LIFT_JOG_MAX_COUNTS 36680
#define LIFT_JOG_HOLD_WINDOW 1223
typedef enum {LJ_IDLE,LJ_MOVING,LJ_STOPPING,LJ_HOLDING,LJ_DONE,LJ_FAULT} lift_jog_phase_t;
typedef enum {LJ_NONE,LJ_GATE,LJ_PROTOCOL,LJ_TTL,LJ_SAFETY,LJ_FEEDBACK,LJ_AGENT,
    LJ_TRAVEL,LJ_REVERSE,LJ_SPEED,LJ_NO_PROGRESS,LJ_OUTPUT,LJ_STOP_TIMEOUT,LJ_DRIFT,LJ_USER_STOP} lift_jog_reason_t;
typedef struct {
    int32_t position,velocity,target;
    amr_time_us_t feedback_at,target_at;
    bool device_ok,feedback_fresh,target_fresh,safety_ok,down_allowed,upper,lower,agent,up_allowed;
} lift_jog_feedback_t;
typedef struct {uint32_t sequence,cookie,operation;amr_time_us_t stamp;} lift_jog_request_t;
typedef struct {
    uint32_t cookie,last_sequence;
    lift_jog_phase_t phase;
    lift_jog_reason_t reason;
    bool attempted,ready,have_idle_stability,have_stop_stability;
    bool begin_stop,stopped_confirmed,powered_hold_observed,submitted;
    bool return_upper;
    int32_t target,start_position,stop_position,hold_min,hold_max,last_submitted;
    amr_rc_t output_rc;
    amr_time_us_t initialized_at,started_at,heartbeat_at,stop_at,hold_at;
    amr_time_us_t idle_stable_at,stop_stable_at,last_submit_at;
} lift_jog_bench_t;
void amr_lift_jog_init(lift_jog_bench_t *ctx,uint32_t cookie,amr_time_us_t now);
/* Separate fixed profile: up ~0.5 mm/s, <=5s/3mm; success needs upper edge. */
void amr_lift_jog_init_return_upper(lift_jog_bench_t *ctx,uint32_t cookie,amr_time_us_t now);
void amr_lift_jog_step(lift_jog_bench_t *ctx,const lift_jog_feedback_t *feedback,
    const lift_jog_request_t *request,amr_time_us_t now);
void amr_lift_jog_report(lift_jog_bench_t *ctx,int32_t target,amr_rc_t rc,amr_time_us_t now);
#endif
