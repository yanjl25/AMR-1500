#include "ota_maintenance_board.h"
#include "ota_stationary.h"
#include "ota_trial_board.h"
#include "safety_channel.h"
#include "cmd_snapshot.h"
#include "velocity_topics.h"
#include "critical.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32f4xx_hal.h"
#include <string.h>

static amr_ota_maintenance_t maintenance;
static amr_ota_speed_limits_t speed_limits;
static lift_powered_hold_t ota_hold[2];
static bool hold_window;
static amr_time_us_t hold_since;
static amr_startup_status_t startup __attribute__((section(".ccmram"),aligned(8)));
static amr_motor_status_t motors[4] __attribute__((section(".ccmram"),aligned(8)));
/* Private SWD evidence. No ROS/wire change or Flash write. Sources are the
 * last Supervisor sample for IO/link faults; only OBSERVE identifies the exact
 * failing Supervisor input. Publish valid last, once per boot. */
static ss_input_t last_supervisor_input __attribute__((section(".ccmram"),aligned(8)));
static state_safety_t last_safety;
static volatile struct {
    uint32_t captured_ms;
    amr_ota_maintenance_fault_t transition;
    ss_input_t supervisor_input;
    amr_startup_status_t startup;
    state_safety_t safety;
    amr_motor_status_t motors[4];
    bool valid;
} first_fault __attribute__((section(".ccmram"),aligned(8)));
static bool initialized;
static uint32_t ticket_counter,last_command_reason;
static struct {uint32_t ticket,session;bool pending,exit,done;uint32_t reason;} request;

/* Caller holds the existing short critical section; one bounded RAM copy,
 * no allocation, IO, formatting, retry, or recovery side effect. */
static void capture_fault(void)
{
    if(first_fault.valid || !maintenance.first_fault.valid)return;
    first_fault.captured_ms=(uint32_t)xTaskGetTickCount();
    first_fault.transition=maintenance.first_fault;
    first_fault.supervisor_input=last_supervisor_input;
    first_fault.startup=startup;first_fault.safety=last_safety;
    for(unsigned i=0;i<4;i++)first_fault.motors[i]=motors[i];
    first_fault.valid=true;
}

void amr_ota_maintenance_board_init(const amr_chassis_params_t *chassis,
    const lift_runtime_config_t *lift,const rotate_runtime_config_t *rotate)
{
    if(!lift || !rotate || !lift->holding_contract_validated ||
       lift->required_holding_kind!=LIFT_HOLD_POWERED_POSITION)return;
    if(amr_lift_powered_hold_init(&ota_hold[0],&lift->powered_hold)!=AMR_OK ||
       amr_lift_powered_hold_init(&ota_hold[1],&rotate->powered_hold)!=AMR_OK)return;
    (void)amr_ota_speed_limits_init(&speed_limits,chassis,&lift->scale,&rotate->scale);
}

const amr_ota_speed_limits_t *amr_ota_maintenance_board_speed_limits(void)
{
    return &speed_limits;
}

void amr_ota_maintenance_board_tick(ss_input_t *in,const state_safety_t *io,
    const lift_runtime_status_t *lift,const rotate_runtime_status_t *rotate)
{
    amr_startup_read(&startup);
    amr_critical_enter();
    for(unsigned i=0;i<4;i++)amr_motor_read_status((amr_motor_role_t)i,&motors[i]);
    bool physical=amr_safety_channel_di(AMR_DI_IN13);
    amr_critical_exit();
    uint32_t tick_ms=(uint32_t)xTaskGetTickCount();
    uint32_t now=tick_ms*1000u;
    amr_ota_maintenance_input_t input={
        /* Fault acknowledgement no longer advances the mechanism HOME epoch.
         * Total accepted minus remote accepted counts only successful IN03
         * transactions, including modulo-uint32 wrap, without requesting HOME. */
        .now_ms=tick_ms,.local_recovery_epoch=startup.reset_accepted-startup.remote_reset_accepted,
        .fresh=in->io_valid && (uint32_t)(now-in->io_stamp_us)<100000u &&
               in->hold_valid && (uint32_t)(now-in->hold_stamp_us)<100000u,
        .physical_estop=physical && io->estop,
        .stationary=amr_ota_stationary_with_limits(&startup,io,motors,now,&speed_limits,NULL),
        .zero_targets=in->zero_targets,
        .charging_known=in->bms_valid && in->bms_online && (uint32_t)(now-in->bms_stamp_us)<3000000u,
        .charging=in->charging,.confirmed_application=amr_ota_app_phase==AMR_TRIAL_CONFIRMED};
    /* OTA has its own position-stability observation during the inhibited
     * zero-target interval. Normal stop/hold decisions use their own observer. */
    if(input.fresh && input.physical_estop && input.stationary && input.zero_targets &&
       input.charging_known && !input.charging && input.confirmed_application &&
       in->config_valid && !lift->output_fault && !rotate->output_fault){
        if(!hold_window){
            hold_window=true;
            hold_since=now;
            ota_hold[0].have_step=false;
            ota_hold[1].have_step=false;
        }
        lift_powered_hold_status_t lift_hold,rotate_hold;
        amr_lift_powered_hold_step_with_speed_limit(&ota_hold[0],&motors[AMR_MOTOR_LIFT],
            lift->action.boot_generation,hold_since,now,speed_limits.raw[AMR_MOTOR_LIFT],&lift_hold);
        amr_lift_powered_hold_step_with_speed_limit(&ota_hold[1],&motors[AMR_MOTOR_ROTATE],
            rotate->action.boot_generation,hold_since,now,speed_limits.raw[AMR_MOTOR_ROTATE],&rotate_hold);
        input.holding=lift_hold.observed && rotate_hold.observed;
    }else{
        hold_window=false;
    }
    bool clear=false;
    amr_critical_enter();
    last_supervisor_input=*in;last_safety=*io;
    if(!initialized){
        /* .ccmram is NOLOAD; unlike .bss it may retain another image's bytes.
         * Do not interpret the retained valid byte as evidence this boot. */
        first_fault.valid=false;
        amr_ota_maintenance_init(&maintenance);initialized=true;
    }
    amr_ota_maintenance_observe(&maintenance,&input);
    capture_fault();
    if(request.pending){
        request.reason=request.exit?
            amr_ota_maintenance_exit(&maintenance,request.session,input.now_ms,true):
            amr_ota_maintenance_enter(&maintenance,request.session,input.now_ms);
        clear=!request.reason;
        last_command_reason=request.reason;request.pending=false;request.done=true;
    }
    in->maintenance_active=maintenance.state==AMR_MAINT_ACTIVE||maintenance.state==AMR_MAINT_FAULT;
    in->maintenance_recovery_required=maintenance.state==AMR_MAINT_RECOVERY;
    amr_critical_exit();
    if(clear){cmd_snapshot_invalidate();amr_velocity_topics_ready(false,VT_REJECT_RECOVERY,now);}
}
static bool command(uint32_t session,bool exit)
{
    if(__get_IPSR() || !xTaskGetCurrentTaskHandle() || !session)return false;
    amr_critical_enter();
    if(!initialized || request.pending){amr_critical_exit();return false;}
    if(++ticket_counter==0)++ticket_counter;
    uint32_t ticket=ticket_counter;
    request.ticket=ticket;request.session=session;request.exit=exit;
    request.done=false;request.pending=true;
    amr_critical_exit();
    uint32_t start=HAL_GetTick();
    for(;;){
        amr_critical_enter();
        if(request.ticket==ticket && request.done){bool ok=!request.reason;amr_critical_exit();return ok;}
        if((uint32_t)(HAL_GetTick()-start)>=100u){
            if(request.ticket==ticket)request.pending=false;
            last_command_reason=AMR_MAINT_B_STALE;amr_critical_exit();return false;
        }
        amr_critical_exit();vTaskDelay(1);
    }
}
bool amr_ota_maintenance_board_enter(uint32_t session){return command(session,false);}
bool amr_ota_maintenance_board_exit(uint32_t session){return command(session,true);}
void amr_ota_maintenance_board_status(uint32_t out[12])
{
    uint32_t now=(uint32_t)xTaskGetTickCount();
    amr_critical_enter();memset(out,0,12*sizeof(*out));
    out[0]=maintenance.state;out[1]=maintenance.reason|last_command_reason;
    if(!initialized || (uint32_t)(now-maintenance.stamp_ms)>=30u)out[1]|=AMR_MAINT_B_STALE;
    out[2]=maintenance.epoch;out[3]=maintenance.owner_session;
    out[4]=initialized && maintenance.eligible && (uint32_t)(now-maintenance.stamp_ms)<30u;
    out[5]=maintenance.busy;out[6]=maintenance.state==AMR_MAINT_RECOVERY;
    out[7]=last_command_reason;out[8]=maintenance.accepted;out[9]=maintenance.rejected;
    out[10]=maintenance.stamp_ms;amr_critical_exit();
}
bool amr_ota_maintenance_board_begin(uint32_t session)
{
    amr_critical_enter();bool ok=initialized && amr_ota_maintenance_begin_io(&maintenance,session,(uint32_t)xTaskGetTickCount());
    amr_critical_exit();return ok;
}
void amr_ota_maintenance_board_end(bool success)
{amr_critical_enter();amr_ota_maintenance_end_io(&maintenance,success);capture_fault();amr_critical_exit();}
void amr_ota_maintenance_board_lost(uint32_t session)
{amr_critical_enter();amr_ota_maintenance_lost(&maintenance,session);capture_fault();amr_critical_exit();}
bool amr_ota_maintenance_board_writable(void)
{
    amr_critical_enter();bool ok=initialized && amr_ota_maintenance_write_allowed(&maintenance,(uint32_t)xTaskGetTickCount());
    amr_critical_exit();return ok;
}
