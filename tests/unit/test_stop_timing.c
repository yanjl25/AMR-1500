#include <assert.h>
#include <stdio.h>
#include "../../app/stop_timing.c"
#include "../../drivers/can_bus/target_submit_trace.h"
void cmd_snapshot_read(cmd_snapshot_t *out) { *out=(cmd_snapshot_t){0}; }
void amr_motion_read_status(amr_motion_status_t *out) { *out=(amr_motion_status_t){0}; }
void amr_can_bus_get_target_submit(amr_can_target_submit_t *out) { *out=(amr_can_target_submit_t){0}; }
bool amr_drive_status_valid(const state_drive_velocity_t *v, amr_time_us_t now)
{ (void)now;return v->converted; }

static cmd_snapshot_t cmd;
static amr_motion_status_t motion;
static amr_can_target_submit_t submit;
static state_drive_velocity_t velocity;
static void reset(amr_time_us_t base)
{
    g_stop_timing=(amr_stop_timing_t){.magic=0x53544D52u,.version=1u,.bytes=120u};
    cmd=(cmd_snapshot_t){.validity={.seq=1u,.stamp=base,.valid_until=base+100000u},
        .chassis={.mode=CMD_MODE_VELOCITY,.enable=true,.linear=50},.rx_seq=1u,.session=1u};
    motion=(amr_motion_status_t){.active=true,.reason=AMR_MOTION_STOP_NONE};
    submit=(amr_can_target_submit_t){0};
    amr_target_submit_record(&submit,0u,-100,base);
    amr_target_submit_record(&submit,1u,100,base);
    velocity=(state_drive_velocity_t){.converted=true,.left=50,.right=50,.left_stamp=base,.right_stamp=base};
}
static void tick(amr_time_us_t now, bool valid)
{ amr_stop_timing_observe(now,&cmd,&motion,&submit,&velocity,valid); }
static void feedback(amr_time_us_t now,int32_t left,int32_t right)
{velocity.left=left;velocity.right=right;velocity.left_stamp=now;velocity.right_stamp=now;tick(now,true);}
static void zero(amr_time_us_t now)
{amr_target_submit_record(&submit,0u,0,now);amr_target_submit_record(&submit,1u,0,now+1u);}

int main(void)
{
    reset(1000u);velocity.left=0;tick(1000u,true);assert(g_stop_timing.state==0u);
    velocity.left=50;tick(2000u,false);assert(g_stop_timing.state==0u);
    tick(3000u,true);assert(g_stop_timing.state==1u);
    cmd.chassis.mode=CMD_MODE_STOP;cmd.validity.stamp=10000u;cmd.rx_seq=2u;
    motion.reason=AMR_MOTION_STOP_MODE;zero(11000u);tick(12000u,true);
    assert(g_stop_timing.reason==2u && g_stop_timing.reference_at==10000u);
    assert(g_stop_timing.left_zero_at==11000u && g_stop_timing.right_zero_at==11001u);
    zero(15000u);assert(submit.zero_at[0]==11000u && submit.zero_count[0]==1u);
    feedback(20000u,0,0);feedback(70000u,0,0);feedback(120000u,0,0);
    assert(g_stop_timing.state==3u && g_stop_timing.near_zero_started_at==20000u);
    tick(150000u,true);assert(g_stop_timing.ended_at==120000u);

    /* TTL deadline and arithmetic across wrap; initial zero does not count. */
    reset(0xffff0000u);tick(0xffff0000u,true);
    amr_time_us_t deadline=cmd.validity.valid_until;
    motion.reason=AMR_MOTION_STOP_NO_CMD;zero(deadline+1000u);tick(deadline+2000u,true);
    assert(g_stop_timing.reason==1u && g_stop_timing.reference_at==deadline);
    feedback(deadline+5000u,0,0);feedback(deadline+105000u,0,0);assert(g_stop_timing.state==3u);

    /* Old cached zeros, missing axis and invalid feedback cannot complete. */
    reset(1000u);tick(2000u,true);motion.reason=AMR_MOTION_STOP_NO_CMD;
    amr_target_submit_record(&submit,0u,0,102000u);tick(103000u,true);
    feedback(104000u,0,0);tick(205000u,false);assert(g_stop_timing.state==2u);
    tick(2103000u,true);assert(g_stop_timing.state==4u && g_stop_timing.incomplete_reason==3u);

    reset(1000u);tick(2000u,true);cmd.chassis.mode=CMD_MODE_STOP;cmd.validity.stamp=10000u;
    motion.reason=AMR_MOTION_STOP_MODE;zero(11000u);tick(12000u,true);
    feedback(20000u,0,0);feedback(70000u,5,-5);feedback(80000u,0,0);
    feedback(130000u,0,0);assert(g_stop_timing.state==2u);
    feedback(180000u,0,0);assert(g_stop_timing.state==3u && g_stop_timing.near_zero_started_at==80000u);

    /* Competing ESTOP and TTL causes are retained; reference is observation only. */
    reset(1000u);tick(2000u,true);cmd.chassis.mode=CMD_MODE_ESTOP;
    motion.reason=AMR_MOTION_STOP_NO_CMD;zero(102000u);tick(103000u,true);
    assert(g_stop_timing.reason==5u && (g_stop_timing.flags&4u)==0u);
    assert(g_stop_timing.reference_at==103000u);

    reset(1000u);tick(2000u,true);cmd.chassis.mode=CMD_MODE_STOP;cmd.validity.stamp=10000u;
    motion.reason=AMR_MOTION_STOP_MODE;zero(11000u);tick(12000u,true);
    cmd.chassis.mode=CMD_MODE_VELOCITY;motion.reason=AMR_MOTION_STOP_NONE;tick(15000u,true);
    assert(g_stop_timing.state==4u && g_stop_timing.incomplete_reason==2u);

    /* Reusing one old feedback sample is not sustained-stop evidence. */
    reset(1000u);tick(2000u,true);cmd.chassis.mode=CMD_MODE_STOP;cmd.validity.stamp=10000u;
    motion.reason=AMR_MOTION_STOP_MODE;zero(11000u);tick(12000u,true);
    feedback(20000u,0,0);tick(120000u,true);assert(g_stop_timing.state==2u);
    feedback(130000u,0,0);assert(g_stop_timing.state==3u);

    puts("PASS: STOP/TTL, wrap, zero transitions, source ambiguity, freshness, stable stop, freeze and abort");
    return 0;
}
