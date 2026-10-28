#include "firmware_diagnostics.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    amr_diagnostic_motor_t view;amr_motor_status_t motor={0};
    amr_diagnostics_motor(&motor,0,&view);
    assert(!view.status_valid && !view.feedback_valid && !view.target_valid);
    assert(view.status_age_ms==UINT32_MAX && view.feedback_age_ms==UINT32_MAX && view.target_age_ms==UINT32_MAX);
    motor=(amr_motor_status_t){.online=true,.sw_seen=true,.fb_seen=true,.target_cmd_seen=true,
        .last_sw=0,.last_fb=0,.last_target_cmd=0,.last_alive=0,.status_word=0x27,.velocity=-7,.target_cmd=123};
    amr_diagnostics_motor(&motor,0,&view);
    assert(view.status_valid && view.feedback_valid && view.target_valid && view.status_age_ms==0);
    assert(view.target_raw==123 && view.velocity_raw==-7);
    amr_diagnostics_motor(&motor,100000,&view);
    assert(view.status_valid && !view.feedback_valid && !view.target_valid && view.feedback_age_ms==100);
    assert(view.target_raw==123); /* retained, explicitly stale observation, no synthetic zero */
    amr_diagnostics_motor(&motor,1500000,&view);assert(!view.status_valid);
    motor.last_sw=motor.last_fb=motor.last_target_cmd=motor.last_alive=UINT32_MAX-5000;
    amr_diagnostics_motor(&motor,4999,&view);assert(view.feedback_valid && view.feedback_age_ms==10);
    assert(amr_diagnostics_age(true,10000,9999)==UINT32_MAX);
    puts("firmware_diagnostics: zero-time observations, freshness, true readback and wrap PASS");return 0;
}
