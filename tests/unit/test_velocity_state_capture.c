#include "velocity_state_capture.h"
#include "firmware_diagnostics.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t clock_value,delay;
static unsigned reads;
static bool expire;
static uint32_t sample(void)
{++reads;clock_value+=delay;return clock_value;}
void amr_lift_runtime_read(lift_runtime_status_t *out)
{
    memset(out,0,sizeof(*out));out->feedback.sampled_at=sample();
    out->feedback.position_valid=out->action.position_valid=out->action.homed=true;
    out->height_feedback_mapped=true;
}
void amr_rotate_runtime_read(rotate_runtime_status_t *out)
{
    memset(out,0,sizeof(*out));out->feedback.sampled_at=sample()-(expire?100000u:0u);
    out->feedback.position_valid=out->action.position_valid=out->action.homed=true;
}
void amr_mechanism_topics_read(mechanism_boot_t *out)
{memset(out,0,sizeof(*out));(void)sample();}
void amr_startup_read(amr_startup_status_t *out)
{memset(out,0,sizeof(*out));out->stamp=sample();out->enabled=out->have_sample=true;
 out->decision.permits=SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION;}
void amr_host_link_get_stats(amr_host_link_stats_t *out)
{memset(out,0,sizeof(*out));(void)sample();}
void state_snapshot_read(state_snapshot_t *out)
{memset(out,0,sizeof(*out));out->safety.stamp=sample();}
void amr_motor_read_status(amr_motor_role_t role,amr_motor_status_t *out)
{
    (void)role;memset(out,0,sizeof(*out));out->last_fb=out->last_sw=out->last_alive=sample();
    out->online=out->fb_seen=out->sw_seen=true;
}
static amr_time_us_t clock_us(void)
{assert(reads==8);return clock_value;}
static void capture_case(uint32_t start,uint32_t step,bool stale)
{
    amr_velocity_state_capture_t c;
    clock_value=start;delay=step;reads=0;expire=stale;
    amr_velocity_state_capture(&c,clock_us);
    assert(c.now==clock_value && reads==8);
    assert(amr_velocity_state_snapshot_permitted(&c));
    {
        amr_velocity_state_capture_t rejected=c;
        rejected.startup.stamp=c.now-AMR_STARTUP_TTL_US;
        assert(!amr_velocity_state_snapshot_permitted(&rejected));
        rejected=c;rejected.startup.stamp=c.now+1000u;
        assert(!amr_velocity_state_snapshot_permitted(&rejected));
        rejected=c;rejected.startup.decision.permits&=~SS_P_ROTATE_POSITION;
        assert(!amr_velocity_state_snapshot_permitted(&rejected));
        rejected=c;rejected.startup.have_sample=false;
        assert(!amr_velocity_state_snapshot_permitted(&rejected));
    }
    assert(amr_time_reached(c.now,c.lift.feedback.sampled_at));
    const uint32_t age=amr_time_diff(c.now,c.rotate.feedback.sampled_at);
    assert((age<100000u)==!stale);
    if(step && !stale){
        /* Old caller-time ordering rejects these perfectly new samples. */
        assert(!amr_time_reached(start,c.rotate.feedback.sampled_at));
        assert(amr_time_reached(c.now,c.rotate.feedback.sampled_at));
    }
    amr_diagnostic_motor_t motor;
    amr_diagnostics_motor(&c.motors[1],c.now,&motor);
    assert(motor.status_valid && motor.feedback_valid && motor.feedback_age_ms==0);
    /* A genuinely future timestamp must still be rejected, not clamped to 0. */
    c.motors[1].last_fb=c.now+1000u;
    amr_diagnostics_motor(&c.motors[1],c.now,&motor);
    assert(!motor.feedback_valid);
}
int main(void)
{
    capture_case(1000000u,0u,false);
    capture_case(1000000u,1000u,false);
    capture_case(UINT32_MAX-3000u,1000u,false);
    capture_case(1000000u,1000u,true);
    capture_case(UINT32_MAX-3000u,1000u,true);
    puts("velocity state: preemption, original sample age, stale/future rejection and wrap PASS");
    return 0;
}
