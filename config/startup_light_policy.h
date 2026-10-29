#ifndef AMR_STARTUP_LIGHT_POLICY_H
#define AMR_STARTUP_LIGHT_POLICY_H
#include "mechanism_boot.h"
#include "startup_supervisor_core.h"
#include "dmx_device.h"
/* Visual status only: never changes startup gates or motion commands. */
static inline void amr_startup_light_scene(mechanism_boot_phase_t phase,
    uint32_t blocks,uint32_t permits,bool fresh,amr_dmx_scene_t *scene,bool *override_remote)
{
    *override_remote=true;
    if(!fresh){amr_dmx_scene_set_all(scene,0,0,255,AMR_DMX_MODE_BLINK,1);}
    else if(phase==MB_FAULT){amr_dmx_scene_set_all(scene,255,0,0,AMR_DMX_MODE_BLINK,1);}
    else if(blocks & SS_B_CHARGING){
        amr_dmx_scene_set_all(scene,0,255,255,AMR_DMX_MODE_BREATH,1);
    }
    else if(blocks & (SS_B_MANUAL|SS_B_LATCH)){
        amr_dmx_scene_set_all(scene,255,255,0,AMR_DMX_MODE_BLINK,1);
    }else if(phase==MB_HOME_LIFT || phase==MB_HOME_ROTATE){
        amr_dmx_scene_set_all(scene,0,0,255,AMR_DMX_MODE_BREATH,1);
    }else if(phase==MB_READY && blocks==0 &&
        (permits & (SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION))==
        (SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION)){
        amr_dmx_scene_set_all(scene,0,255,0,AMR_DMX_MODE_ON,0);*override_remote=false;
    }else{amr_dmx_scene_set_all(scene,0,0,255,AMR_DMX_MODE_BLINK,1);}
}
#endif
