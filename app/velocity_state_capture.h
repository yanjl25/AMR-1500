#ifndef AMR_VELOCITY_STATE_CAPTURE_H
#define AMR_VELOCITY_STATE_CAPTURE_H
#include "lift_runtime.h"
#include "rotate_runtime.h"
#include "mechanism_topics.h"
#include "startup_supervisor.h"
#include "host_link.h"
#include "critical.h"

typedef struct {
    lift_runtime_status_t lift;
    rotate_runtime_status_t rotate;
    mechanism_boot_t boot;
    amr_startup_status_t startup;
    amr_host_link_stats_t link;
    state_snapshot_t state;
    amr_motor_status_t motors[2];
    amr_time_us_t now;
} amr_velocity_state_capture_t;

/* Telemetry only: evaluate the captured gate against the captured clock.
 * Re-reading a live gate after now can make a newer valid stamp look future.
 * Actual command/actuator admission still uses the live supervisor APIs. */
static inline bool amr_velocity_state_snapshot_permitted(const amr_velocity_state_capture_t *c)
{
    const uint32_t mask=SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION;
    return !c->startup.enabled || (c->startup.have_sample &&
        amr_time_diff(c->now,c->startup.stamp)<AMR_STARTUP_TTL_US &&
        (c->startup.decision.permits&mask)==mask);
}

/* Read-only copies may be preempted by newer CAN/runtime samples. The age
 * reference must be acquired AFTER every copy, never supplied by the caller
 * before these reads. Each source keeps its own original sample timestamp. */
static inline void amr_velocity_state_capture(amr_velocity_state_capture_t *out,
                                              amr_time_us_t (*clock_us)(void))
{
    amr_lift_runtime_read(&out->lift);
    amr_rotate_runtime_read(&out->rotate);
    amr_mechanism_topics_read(&out->boot);
    amr_startup_read(&out->startup);
    amr_host_link_get_stats(&out->link);
    state_snapshot_read(&out->state);
    amr_critical_enter();
    amr_motor_read_status(AMR_MOTOR_LIFT,&out->motors[0]);
    amr_motor_read_status(AMR_MOTOR_ROTATE,&out->motors[1]);
    amr_critical_exit();
    out->now=clock_us();
}
#endif
