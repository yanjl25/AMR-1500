#include "velocity_state.h"
#include "velocity_state_capture.h"
#include "mechanism_topics.h"
#include "velocity_topics.h"
#include "firmware_diagnostics.h"
#include "lift_runtime.h"
#include "rotate_runtime.h"
#include "rotate_action.h"
#include "startup_supervisor.h"
#include "safety_status.h"
#include "safety_supervisor.h"
#include "host_link.h"
#include "can_bus.h"
#include "ethernetif.h"
#include "critical.h"
#include "tasks.h"
#include "watchdog.h"
#include "watchdog_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#ifndef AMR_FIRMWARE_BUILD_ID
#error "Velocity firmware needs a reproducible source/config build ID"
#endif
static amr_time_us_t state_now_us(void)
{return (amr_time_us_t)((uint32_t)xTaskGetTickCount()*1000u);}
void amr_velocity_state_fill(
    amr_msgs__msg__MechanismState *m,amr_msgs__msg__SystemStatus *sys)
{
    static amr_velocity_state_capture_t capture;
    amr_velocity_state_capture(&capture,state_now_us);
    const amr_time_us_t now=capture.now;
    memset(m,0,sizeof(*m));memset(sys,0,sizeof(*sys));
    m->uptime_ms=(uint32_t)xTaskGetTickCount();m->init_state=(uint8_t)capture.boot.phase;m->init_reason=capture.boot.reason;
    m->motion_allowed=capture.boot.phase==MB_READY && capture.link.agent_online && amr_safety_motion_enabled() &&
        amr_startup_permitted(SS_P_CHASSIS|SS_P_LIFT_POSITION|SS_P_ROTATE_POSITION,now);
    /* Age is based on original TPDO timestamp, not publication or task time. */
    const uint32_t age_lift=capture.lift.feedback.position_valid && amr_time_reached(now,capture.lift.feedback.sampled_at)?
        amr_time_diff(now,capture.lift.feedback.sampled_at):UINT32_MAX;
    const uint32_t age_rotate=capture.rotate.feedback.position_valid && amr_time_reached(now,capture.rotate.feedback.sampled_at)?
        amr_time_diff(now,capture.rotate.feedback.sampled_at):UINT32_MAX;
    m->lift_sample_age_ms=age_lift==UINT32_MAX?UINT32_MAX:age_lift/1000;
    m->rotate_sample_age_ms=age_rotate==UINT32_MAX?UINT32_MAX:age_rotate/1000;
    m->lift_referenced=capture.lift.action.homed;m->rotate_referenced=capture.rotate.action.homed;
    m->lift_position_valid=capture.lift.action.position_valid && capture.lift.feedback.position_valid && age_lift<100000;
    m->rotate_position_valid=capture.rotate.action.position_valid && capture.rotate.feedback.position_valid && age_rotate<100000;
    m->lift_velocity_valid=capture.lift.height_feedback_mapped && capture.lift.feedback.position_valid && age_lift<100000;
    m->rotate_velocity_valid=capture.rotate.feedback.position_valid && age_rotate<100000;
    if(m->lift_position_valid){m->lift_height=(double)capture.lift.action.position/1000000;}
    /* Wrap only the public angle; control/progress retains continuous counts.
     * Zero is the calibrated magnet centre, not the entire active sensor zone. */
    if(m->rotate_position_valid){m->rotate_angle=(double)amr_rotate_wrap(capture.rotate.action.position)*3.14159265358979323846/180000000;}
    if(m->lift_velocity_valid){m->lift_velocity=(double)capture.lift.feedback.velocity/1000000;}
    if(m->rotate_velocity_valid){m->rotate_velocity=(double)capture.rotate.feedback.velocity*3.14159265358979323846/180000000;}
    const bool sensors_valid=amr_safety_status_valid(&capture.state.safety,now);
    m->lift_upper_valid=m->lift_lower_valid=m->rotate_zero_valid=sensors_valid;
    if(sensors_valid){
        m->lift_upper_active=(capture.state.safety.di_bits&1u)!=0;
        m->lift_lower_active=(capture.state.safety.di_bits&2u)!=0;
        m->rotate_zero_active=(capture.state.safety.di_bits&4u)!=0;
    }
    for(unsigned i=0;i<2;i++){
        amr_diagnostic_motor_t view;amr_diagnostics_motor(&capture.motors[i],now,&view);
        uint16_t code=0;
        if(view.status_valid){
            if(i==0){m->lift_drive_status_valid=true;}else{m->rotate_drive_status_valid=true;}
            code=capture.motors[i].state==AMR_MOTOR_ST_FAULT?UINT16_MAX:(view.status_word&8u)?0xfffe:0;
        }
        if(i==0){m->lift_fault_code=code;}else{m->rotate_fault_code=code;}
    }
    sys->uptime_ms=(uint32_t)xTaskGetTickCount();sys->fsm=(uint8_t)capture.state.fsm;
    sys->fsm_valid=capture.state.fsm_valid && capture.startup.have_sample && amr_time_diff(now,capture.startup.stamp)<AMR_STARTUP_TTL_US;
    sys->agent_online=capture.link.agent_online;sys->health_valid=true;sys->reset_cause_bits=amr_watchdog_reset_cause();
    sys->light_state_valid=state_snapshot_dmx_valid(&capture.state.dmx,now,&sys->light_state_age_ms);
    sys->light_last_send_ok=capture.state.dmx.last_send_ok;
    memcpy(sys->light_target_rgb,capture.state.dmx.target_rgb,sizeof(sys->light_target_rgb));
    memcpy(sys->light_mode,capture.state.dmx.mode,sizeof(sys->light_mode));
    memcpy(sys->light_freq_hz,capture.state.dmx.freq_hz,sizeof(sys->light_freq_hz));
}
void amr_velocity_diagnostics_fill(amr_time_us_t now,amr_msgs__msg__FirmwareDiagnostics *d)
{
    amr_startup_status_t startup;amr_velocity_channel_status_t channels[2];
    static state_snapshot_t state;static amr_motor_status_t motor;
    amr_can_stats_t can;
    memset(d,0,sizeof(*d));d->uptime_ms=(uint32_t)xTaskGetTickCount();d->interface_version=401;d->build_id=AMR_FIRMWARE_BUILD_ID;
    amr_startup_read(&startup);d->startup_blocks=startup.decision.blocks;d->startup_permits=startup.decision.permits;
    d->last_reset_result=(uint8_t)startup.last_reset_result;d->reset_accepted=startup.reset_accepted;d->reset_rejected=startup.reset_rejected;
    amr_velocity_topics_status(now,channels);
    for(unsigned i=0;i<2;i++){
        d->command_rx_count[i]=channels[i].received;d->command_rejected_count[i]=channels[i].rejected;
        d->command_clamped_count[i]=channels[i].clamped;d->command_age_ms[i]=channels[i].age_ms;
        d->command_last_reject[i]=channels[i].last_reject;
        if(channels[i].timed_out){d->command_timeout_bits|=(uint8_t)(1u<<i);}
    }
    for(unsigned i=0;i<4;i++){
        amr_critical_enter();amr_motor_read_status((amr_motor_role_t)i,&motor);amr_critical_exit();
        amr_diagnostic_motor_t v;amr_diagnostics_motor(&motor,state_now_us(),&v);
        if(v.status_valid){d->motor_status_valid_bits|=(uint8_t)(1u<<i);}
        if(v.feedback_valid){d->motor_feedback_valid_bits|=(uint8_t)(1u<<i);}
        if(v.target_valid){d->motor_target_valid_bits|=(uint8_t)(1u<<i);}
        d->motor_status_word[i]=v.status_word;d->motor_target_raw[i]=v.target_raw;d->motor_velocity_raw[i]=v.velocity_raw;
        d->motor_status_age_ms[i]=v.status_age_ms;d->motor_feedback_age_ms[i]=v.feedback_age_ms;d->motor_target_age_ms[i]=v.target_age_ms;
    }
    amr_critical_enter();amr_can_bus_get_stats(&can);d->ethernet_dma_errors=amr_ethernetif_stats()->dma_errors;amr_critical_exit();
    d->can_rx_dropped=can.rx_dropped;d->can_busoff_count=can.busoff;d->can_tx_failed=can.tx_failed;
    d->watchdog_unhealthy_count=watchdog_service_unhealthy_count();
    d->free_heap_bytes=(uint32_t)xPortGetFreeHeapSize();d->min_free_heap_bytes=(uint32_t)xPortGetMinimumEverFreeHeapSize();
    d->stack_measurement_valid=amr_tasks_stack_min(&d->minimum_stack_task,&d->minimum_stack_free_bytes);
    state_snapshot_read(&state);d->light_tx_frames=state.dmx.frames;d->light_tx_errors=state.dmx.errors;
}
