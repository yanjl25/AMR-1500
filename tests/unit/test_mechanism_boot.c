#include "mechanism_boot.h"
#include "../../config/startup_boot_config.h"
#include <assert.h>
#include <stdio.h>
static mechanism_boot_input_t input(void)
{
    return (mechanism_boot_input_t){.permitted=true,.online=true,.rearmed=true,.recovery_epoch=1,
        .lift={.boot_generation=1,.phase=MECHANISM_UNHOMED},
        .rotate={.boot_generation=1,.phase=MECHANISM_UNHOMED},
        .lift_stopped=true,.lift_holding=true,.rotate_stopped=true,.rotate_holding=true,
        .lift_feedback_valid=true,.rotate_feedback_valid=true};
}
int main(void)
{
    assert(!amr_startup_manual_boot(AMR_RESET_POR|AMR_RESET_BOR|AMR_RESET_PIN));
    assert(!amr_startup_manual_boot(AMR_RESET_PIN));
    assert(amr_startup_manual_boot(0));
    assert(amr_startup_manual_boot(AMR_RESET_BOR));
    assert(amr_startup_manual_boot(AMR_RESET_IWDG|AMR_RESET_POR));
    assert(amr_startup_manual_boot(AMR_RESET_SOFTWARE|AMR_RESET_PIN));
    assert(amr_startup_remote_clock_gate(true,false));
    assert(!amr_startup_remote_clock_gate(false,false));
    assert(amr_startup_remote_clock_gate(false,true));
    mechanism_boot_t c;amr_mechanism_boot_init(&c);
    mechanism_boot_input_t i=input();i.permitted=false;
    amr_mechanism_boot_step(&c,&i,1000);assert(c.phase==MB_WAITING && !c.send_lift);
    i.permitted=true;amr_mechanism_boot_step(&c,&i,2000);
    assert(c.phase==MB_HOME_LIFT && c.send_lift && !c.send_rotate);
    const uint32_t first=c.request_id;
    amr_mechanism_boot_step(&c,&i,3000);assert(!c.send_lift && c.request_id==first);
    i.lift=(mechanism_action_status_t){.boot_generation=1,.action_id=first,.phase=MECHANISM_IDLE,
        .result=MECHANISM_SUCCEEDED,.homed=true,.position_valid=true};
    i.lift_holding=false;amr_mechanism_boot_step(&c,&i,4000);assert(c.phase==MB_HOME_LIFT);
    i.lift_holding=true;amr_mechanism_boot_step(&c,&i,5000);
    assert(c.phase==MB_HOME_ROTATE && c.send_rotate && !c.send_lift);
    i.rotate=(mechanism_action_status_t){.boot_generation=1,.action_id=c.request_id,.phase=MECHANISM_IDLE,
        .result=MECHANISM_SUCCEEDED,.homed=true,.position_valid=true};
    amr_mechanism_boot_step(&c,&i,6000);assert(c.phase==MB_READY);
    i.online=false;i.permitted=false;i.link_wait=true;
    amr_mechanism_boot_step(&c,&i,6100);assert(c.phase==MB_READY && !c.waiting_reset);
    i.online=true;i.permitted=true;
    amr_mechanism_boot_step(&c,&i,6200);assert(c.phase==MB_READY && !c.send_lift && !c.send_rotate);
    i.link_wait=false;
    i.online=false;amr_mechanism_boot_step(&c,&i,7000);assert(c.phase==MB_FAULT);
    i=input();amr_mechanism_boot_step(&c,&i,8000);assert(c.phase==MB_FAULT);
    i.recovery_epoch=2;i.rearmed=false;amr_mechanism_boot_step(&c,&i,8500);
    assert(c.phase==MB_WAITING && !c.send_lift);
    i.rearmed=true;amr_mechanism_boot_step(&c,&i,9000);
    assert(c.phase==MB_HOME_LIFT && c.send_lift && c.request_id!=first);
    i.lift_submission=c.request_id;i.lift_submission_rc=AMR_ERR_NOT_READY;
    amr_mechanism_boot_step(&c,&i,10000);assert(c.phase==MB_FAULT && c.reason==2);
    for(unsigned n=0;n<100;n++){amr_mechanism_boot_step(&c,&i,10000+n*10000);assert(!c.send_lift);}
    i=input();i.recovery_epoch=3;amr_mechanism_boot_step(&c,&i,UINT32_MAX-50000);
    assert(c.send_lift);
    amr_mechanism_boot_step(&c,&i,UINT32_MAX-50000+120000000u);
    assert(c.phase==MB_FAULT && c.reason==2);
    amr_mechanism_boot_init(&c);i=input();
    amr_mechanism_boot_step(&c,&i,1000);assert(c.send_lift);
    i.online=false;i.permitted=false;i.link_wait=true;
    amr_mechanism_boot_step(&c,&i,2000);
    assert(c.phase==MB_WAITING && c.reason==9 && c.waiting_reset && !c.send_lift);
    i.online=true;i.permitted=true;
    amr_mechanism_boot_step(&c,&i,3000);assert(c.waiting_reset && !c.send_lift);
    ++i.recovery_epoch;
    amr_mechanism_boot_step(&c,&i,4000);assert(!c.waiting_reset && c.send_lift);
    i.link_wait=false;i.charging_wait=true;i.permitted=false;
    amr_mechanism_boot_step(&c,&i,5000);
    assert(c.phase==MB_WAITING && c.reason==10 && c.waiting_reset);
    i.charging_wait=false;i.permitted=true;
    amr_mechanism_boot_step(&c,&i,6000);assert(c.waiting_reset && !c.send_lift);
    c.phase=MB_READY;c.waiting_reset=false;i.lift.homed=i.rotate.homed=true;
    i.lift.position_valid=i.rotate.position_valid=true;
    i.charging_wait=true;i.permitted=false;
    amr_mechanism_boot_step(&c,&i,7000);assert(c.phase==MB_READY);
    i.rotate_feedback_valid=false;
    amr_mechanism_boot_step(&c,&i,8000);assert(c.phase==MB_FAULT && c.reason==6);
    puts("mechanism_boot: order, stop/hold, once-only, manual recovery and wrap PASS");return 0;
}
