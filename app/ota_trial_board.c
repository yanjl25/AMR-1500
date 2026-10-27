#include "ota_trial_board.h"
#include "ota_handoff.h"
#include "stm32f4xx_hal.h"
#include <string.h>

static amr_ota_trial_t s_trial;
static bool s_clock_started;
static uint32_t s_first_kernel_ms,s_first_hal_elapsed;
volatile amr_ota_trial_phase_t amr_ota_app_phase;
/* Retained by the OTA link target for independent ELF verification. */
const uint32_t amr_ota_migration_readonly_marker = AMR_OTA_MIGRATION_READONLY ? UINT32_C(0x4D494752) : 0u;

void amr_ota_app_early_init(void)
{
    uint32_t started=HAL_GetTick();
    uint8_t bytes[64],verify[64];amr_ota_handoff_t h;
    amr_ota_port_read_handoff(bytes);amr_ota_port_clear_request();
    bool valid=amr_ota_handoff_decode(bytes,&h) && !h.application_entered;
    if(valid){
        h.application_entered=true;
        valid=amr_ota_handoff_encode(&h,bytes);
        if(valid){amr_ota_port_write_handoff(bytes);amr_ota_port_read_handoff(verify);
            valid=memcmp(bytes,verify,sizeof bytes)==0;}
    }
    amr_ota_trial_begin(&s_trial,valid?&h:NULL,started);
    s_clock_started=false;amr_ota_app_phase=s_trial.phase;
}
bool amr_ota_app_readonly(void){return AMR_OTA_MIGRATION_READONLY!=0 || amr_ota_trial_readonly(&s_trial);}
bool amr_ota_app_manual_required(void){return s_trial.manual_required || amr_ota_app_readonly();}
void amr_ota_app_observe(uint32_t kernel_ms,const amr_ota_trial_health_t *health)
{
    if(s_trial.phase==AMR_TRIAL_CONFIRMED)return;
    uint32_t elapsed=HAL_GetTick()-s_trial.started_ms;
    if(!s_clock_started){s_clock_started=true;s_first_kernel_ms=kernel_ms;s_first_hal_elapsed=elapsed;}
    uint32_t fallback=s_first_hal_elapsed+(kernel_ms-s_first_kernel_ms);
    if(fallback>elapsed)elapsed=fallback;
    amr_ota_trial_event_t event=amr_ota_trial_step(&s_trial,s_trial.started_ms+elapsed,health);
    amr_ota_app_phase=s_trial.phase;
    if(event==AMR_TRIAL_CONFIRM_RESET){
        uint8_t request[32];
        if(amr_ota_request_encode(&s_trial.request,request))amr_ota_port_write_request(request);
        amr_ota_port_reset();
    }else if(event==AMR_TRIAL_TIMEOUT_RESET){
        amr_ota_port_clear_request();amr_ota_port_reset();
    }
}
