#include "../../config/startup_light_policy.h"
#include "light_command.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static void check(unsigned r,unsigned g,unsigned b,amr_dmx_mode_t mode,unsigned hz)
{
    amr_dmx_scene_t got;assert(amr_dmx_active_scene(&got)==AMR_OK);
    for(unsigned i=0;i<AMR_DMX_LAMPS;i++){
        assert(got.lamp[i].r==r && got.lamp[i].g==g && got.lamp[i].b==b);
        assert(got.lamp[i].mode==mode && got.lamp[i].freq_hz==hz);
    }
}
static void local(mechanism_boot_phase_t phase,uint32_t blocks,uint32_t permits,bool fresh)
{
    amr_dmx_scene_t s;bool override;
    amr_startup_light_scene(phase,blocks,permits,fresh,&s,&override);
    assert(amr_dmx_submit_local(&s,override)==AMR_OK);
}
int main(void)
{
    amr_dmx_reset();amr_dmx_scene_t remote,safety;
    amr_dmx_scene_set_all(&remote,255,255,255,AMR_DMX_MODE_ON,0);
    assert(amr_dmx_submit_for(AMR_DMX_PRIO_NORMAL,&remote,0,1000000)==AMR_OK);
    local(MB_WAITING,SS_B_AGENT,0,true);check(0,0,255,AMR_DMX_MODE_BLINK,1);
    local(MB_WAITING,SS_B_MANUAL|SS_B_AGENT,0,true);check(255,255,0,AMR_DMX_MODE_BLINK,1);
    local(MB_HOME_LIFT,0,SS_P_LIFT_HOME,true);check(0,0,255,AMR_DMX_MODE_BREATH,1);
    local(MB_HOME_ROTATE,0,SS_P_ROTATE_HOME,true);check(0,0,255,AMR_DMX_MODE_BREATH,1);
    local(MB_FAULT,SS_B_MANUAL,0,true);check(255,0,0,AMR_DMX_MODE_BLINK,1);
    local(MB_READY,SS_B_CHARGING,0,true);check(0,255,255,AMR_DMX_MODE_BREATH,1);
    local(MB_WAITING,SS_B_CHARGING|SS_B_MANUAL,0,true);check(0,255,255,AMR_DMX_MODE_BREATH,1);
    local(MB_FAULT,SS_B_CHARGING,0,true);check(255,0,0,AMR_DMX_MODE_BLINK,1);
    amr_dmx_scene_set_all(&safety,255,0,0,AMR_DMX_MODE_BLINK,2);
    assert(amr_dmx_submit(AMR_DMX_PRIO_SAFETY,&safety)==AMR_OK);
    local(MB_READY,SS_B_CHARGING,0,true);check(255,0,0,AMR_DMX_MODE_BLINK,2);
    local(MB_WAITING,SS_B_MANUAL,0,true);check(255,0,0,AMR_DMX_MODE_BLINK,2);
    assert(amr_dmx_clear(AMR_DMX_PRIO_SAFETY)==AMR_OK);
    check(255,255,0,AMR_DMX_MODE_BLINK,1);
    /* Remote session resets cannot erase initialization indication. */
    amr_light_command_state_t state={0};amr_light_command_reset_session(&state);
    check(255,255,0,AMR_DMX_MODE_BLINK,1);
    const uint32_t ready=SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION;
    local(MB_READY,0,ready,true);check(0,255,0,AMR_DMX_MODE_ON,0);
    assert(amr_dmx_submit_for(AMR_DMX_PRIO_NORMAL,&remote,0,1000000)==AMR_OK);
    check(255,255,255,AMR_DMX_MODE_ON,0);
    amr_dmx_expire(1000000);check(0,255,0,AMR_DMX_MODE_ON,0);
    assert(amr_dmx_submit(AMR_DMX_PRIO_CHARGING,&remote)==AMR_OK);
    check(255,255,255,AMR_DMX_MODE_ON,0);
    local(MB_WAITING,0,0,true);check(0,0,255,AMR_DMX_MODE_BLINK,1);
    local(MB_READY,0,ready,false);check(0,0,255,AMR_DMX_MODE_BLINK,1);
    local(MB_READY,SS_B_AGENT,ready,true);check(0,0,255,AMR_DMX_MODE_BLINK,1);
    amr_dmx_reset();check(0,0,0,AMR_DMX_MODE_OFF,0);
    assert(amr_dmx_submit_local(NULL,true)==AMR_ERR_PARAM);
    puts("Startup lights: four lamps, all phases, safety precedence, remote expiry/reset and ready fallback PASS");
    return 0;
}
