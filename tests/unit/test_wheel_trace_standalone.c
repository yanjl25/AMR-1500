#include <assert.h>
#include <stdio.h>
#include "../../app/wheel_trace.c"

static cmd_snapshot_t input;
void cmd_snapshot_read(cmd_snapshot_t *out) { *out=input; }
void amr_can_bus_get_target_submit(amr_can_target_submit_t *out)
{ *out=(amr_can_target_submit_t){.valid_mask=3u,.value={-194469,194469},.count={7u,8u}}; }
void cmd_snapshot_read_tracking(cmd_tracking_t *out) { *out=(cmd_tracking_t){0}; }
void amr_motion_read_status(amr_motion_status_t *out) { *out=(amr_motion_status_t){0}; }
bool amr_drive_status_valid(const state_drive_velocity_t *v, amr_time_us_t now)
{ (void)now;return v->converted; }

int main(void)
{
    amr_motor_status_t l={0},r={0};
    state_drive_velocity_t v={0};
    amr_wheel_trace_tick(1000u,&l,&r,&v);
    assert(g_wheel_trace.state==0u && g_wheel_trace.count==0u);
    input.validity.seq=1u;input.chassis.mode=CMD_MODE_VELOCITY;
    input.chassis.enable=true;input.chassis.linear=50;
    v.converted=true;v.left=30;v.right=31;
    l.position_inc=-8000;r.position_inc=9000;
    for (unsigned i=0;i<100u;i++) {amr_wheel_trace_tick(2000u+i*5000u,&l,&r,&v);}
    assert(g_wheel_trace.state==1u && g_wheel_trace.count==96u && g_wheel_trace.write==4u);
    v.right=-9;
    amr_wheel_trace_tick(502000u,&l,&r,&v);
    assert(g_wheel_trace.state==2u && g_wheel_trace.trigger==1u);
    assert(g_wheel_trace.rows[4].right_mm_s==-9 && g_wheel_trace.ended_at==502000u);
    assert(g_wheel_trace.rows[4].left_position==-8000 && g_wheel_trace.rows[4].right_position==9000);
    assert(g_wheel_trace.rows[4].submitted_left==-194469 && g_wheel_trace.rows[4].right_submit_count==8u);
    amr_wheel_trace_tick(507000u,&l,&r,&v);
    assert(g_wheel_trace.write==5u);
    /* Test explicit stop post-roll, including timer wrap. */
    g_wheel_trace.state=0u;g_wheel_trace.write=0u;g_wheel_trace.count=0u;
    v.right=30;amr_wheel_trace_tick(0xffff0000u,&l,&r,&v);
    input.validity.seq=0u;
    amr_wheel_trace_tick(0xffff0000u+199000u,&l,&r,&v);
    assert(g_wheel_trace.state==1u);
    amr_wheel_trace_tick(0xffff0000u+200000u,&l,&r,&v);
    assert(g_wheel_trace.state==2u && g_wheel_trace.trigger==2u);
    puts("PASS: idle exclusion, ring wrap, trigger row retention, freeze, post-stop timer wrap");
    return 0;
}
