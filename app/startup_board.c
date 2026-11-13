#include "startup_board.h"
#include "startup_supervisor.h"
#include "critical.h"
#include "trace_history.h"
#include "safety_supervisor.h"
#include "safety_channel.h"
#include "state_snapshot.h"
#include "motor_device.h"
#include "bms_status.h"
#include "motion_control.h"
#include "drive_status.h"
#include "chassis_control.h"
#include "lift_runtime.h"
#include "rotate_runtime.h"
#include "FreeRTOS.h"
#include "task.h"
#include "microros_task.h"
#include "../config/startup_boot_config.h"
#if AMR_OTA_UPLOAD_INTEGRATION
#include "ota_maintenance_board.h"
#endif
#if AMR_OTA_APP
#include "ota_trial_board.h"
#endif
#if AMR_ENABLE_VELOCITY_TOPICS
#include "mechanism_topics.h"
#include "../config/startup_light_policy.h"
#endif
#include <string.h>

/* Scratch stays out of the limited SupervisorTask stack and DMA SRAM. */
#define CPU_SCRATCH __attribute__((section(".ccmram"), aligned(8)))
static state_snapshot_t s_snapshot CPU_SCRATCH;
static amr_motor_status_t s_motor CPU_SCRATCH;
static lift_runtime_status_t s_lift CPU_SCRATCH;
static rotate_runtime_status_t s_rotate CPU_SCRATCH;
static amr_motion_status_t s_motion CPU_SCRATCH;
static ss_input_t s_input CPU_SCRATCH;
static amr_time_us_t s_trace_at;
static amr_time_us_t s_trace_environment_at;

void amr_startup_board_tick(amr_time_us_t now, bool system_healthy)
{
    ss_input_t *in = &s_input;
    memset(in, 0, sizeof(*in));
    state_snapshot_read(&s_snapshot);
    amr_lift_runtime_read(&s_lift); amr_rotate_runtime_read(&s_rotate);
    now = (uint32_t)xTaskGetTickCount() * 1000u;
    amr_critical_enter(); amr_motion_read_status(&s_motion); amr_critical_exit();
    in->config_valid = s_lift.motion_configured && s_rotate.motion_configured;
    {
        amr_chassis_params_t params;
        amr_chassis_get_params(&params);
        in->config_valid = in->config_valid && params.measured &&
            params.track_width > 0 && params.wheel_radius > 0 && params.gear_den != 0u;
    }
    in->drives_valid = in->drives_healthy = true;
    for (unsigned role = 0u; role < (unsigned)AMR_MOTOR_ROLE_COUNT; ++role) {
        amr_critical_enter(); amr_motor_read_status((amr_motor_role_t)role, &s_motor); amr_critical_exit();
        now = (uint32_t)xTaskGetTickCount() * 1000u;
        if (!s_motor.sw_seen || (uint32_t)(now - s_motor.last_sw) >= 1500000u ||
            !s_motor.online || (uint32_t)(now - s_motor.last_alive) >= AMR_MOTOR_ALIVE_TIMEOUT_US) {
            in->drives_valid = false;
        }
        const bool intentional_release=role<=AMR_MOTOR_WALK_RIGHT &&
            s_motor.walk_release_inhibited;
        in->walk_release_inhibited=in->walk_release_inhibited || intentional_release;
        const bool drive_state_ok=intentional_release ?
            (s_motor.walk_release_verified && (s_motor.status_word & 0x006fu)==0x0021u) :
            (s_motor.mode_actual==3 && (s_motor.status_word & 0x006fu)==0x0027u);
        const bool state_ok=intentional_release ? s_motor.state==AMR_MOTOR_ST_WALK_RELEASED :
            s_motor.state==AMR_MOTOR_ST_READY;
        if (!state_ok || s_motor.faults != 0u || !drive_state_ok) {
            in->drives_healthy = false;
        }
    }
    in->drive_stamp_us = now; /* aggregate validated above, never raw default zero */
    in->system_healthy = system_healthy && !s_lift.output_fault && !s_rotate.output_fault;
#if AMR_ENABLE_VELOCITY_TOPICS
    /* Output error is a recoverable mechanism latch, not a permanently active
     * watchdog cause. Reset still requires actual healthy drives and fresh
     * zero/readback/stop/holding proofs before the runtimes acknowledge rearm. */
    in->system_healthy=system_healthy;
#endif
    in->io_valid = s_snapshot.safety.sampled && s_snapshot.safety.io_valid;
    in->io_stamp_us = s_snapshot.safety.stamp;
    amr_critical_enter();
    in->reset_pressed = amr_safety_channel_di(AMR_DI_IN03);
    if (AMR_STARTUP_IN03_ENABLED && amr_safety_channel_unstable(AMR_DI_IN03)) {
        in->io_valid = false;
    }
    amr_critical_exit();
    in->bms_valid = s_snapshot.bms.have_sample && s_snapshot.bms.data_valid;
    in->bms_online = s_snapshot.bms.online;
    in->bms_stamp_us = s_snapshot.bms.sample_stamp;
    in->soc_permille = s_snapshot.bms.soc_permille;
    in->charging = amr_bms_charging_inhibit(&s_snapshot.bms,now);
    in->hold_valid = amr_drive_status_valid(&s_snapshot.velocity, now) &&
        s_lift.feedback.position_valid && s_rotate.feedback.position_valid &&
        (uint32_t)(now - s_lift.feedback.sampled_at) < 100000u &&
        (uint32_t)(now - s_rotate.feedback.sampled_at) < 100000u;
    in->hold_stamp_us = now;
    in->stationary = s_snapshot.velocity.left == 0 && s_snapshot.velocity.right == 0 &&
        s_lift.feedback.stopped_confirmed && s_rotate.feedback.stopped_confirmed;
    in->holding = s_lift.feedback.holding_verified && s_rotate.feedback.holding_verified;
    in->zero_targets = s_motion.zero_submitted_mask == 3u &&
        (uint32_t)(now - s_motion.zero_submitted_at[0]) < 350000u &&
        (uint32_t)(now - s_motion.zero_submitted_at[1]) < 350000u &&
        s_lift.drive_target == 0 && s_rotate.drive_target == 0;
    in->lift_homed = s_lift.action.homed;
    in->lift_position_valid = s_lift.action.position_valid && s_lift.feedback.position_valid;
    in->rotate_homed = s_rotate.action.homed;
    in->rotate_position_valid = s_rotate.action.position_valid && s_rotate.feedback.position_valid;
    in->remote_references_valid=in->lift_homed && in->lift_position_valid &&
        in->rotate_homed && in->rotate_position_valid && !s_lift.output_fault && !s_rotate.output_fault;
    in->agent_online = s_lift.online && s_rotate.online;
    in->session_id = s_lift.session_generation;
    in->running = s_motion.active || s_lift.action.result == MECHANISM_ACCEPTED ||
        s_rotate.action.result == MECHANISM_ACCEPTED;
    if((uint32_t)(now-s_trace_at)>=100000u){
        s_trace_at=now;
        const uint32_t fields[16]={s_snapshot.safety.di_bits,amr_safety_faults(),
            (uint32_t)in->hold_valid|((uint32_t)in->holding<<1)|((uint32_t)in->stationary<<2)|
            ((uint32_t)in->lift_position_valid<<3)|((uint32_t)in->rotate_position_valid<<4)|
            ((uint32_t)s_snapshot.velocity.sampled<<5)|((uint32_t)s_snapshot.velocity.converted<<6),
            (uint32_t)s_snapshot.velocity.left,(uint32_t)s_snapshot.velocity.right,
            (uint32_t)s_lift.drive_target,(uint32_t)s_rotate.drive_target,
            (uint32_t)s_lift.feedback.position,(uint32_t)((uint64_t)s_lift.feedback.position>>32),
            (uint32_t)s_rotate.feedback.position,(uint32_t)((uint64_t)s_rotate.feedback.position>>32),
            (uint32_t)s_lift.feedback.velocity,(uint32_t)s_rotate.feedback.velocity,
            now-s_lift.feedback.sampled_at,now-s_rotate.feedback.sampled_at,(uint32_t)s_snapshot.fsm};
        amr_trace_record(AMR_TRACE_SAMPLE,fields,sizeof(fields),now);
    }
    if((uint32_t)(now-s_trace_environment_at)>=1000000u){
        s_trace_environment_at=now;
        const uint32_t environment[8]={s_snapshot.bms.pack_mv,(uint32_t)s_snapshot.bms.pack_ma,
            s_snapshot.bms.soc_permille,(uint32_t)s_snapshot.bms.temp,
            now-s_snapshot.bms.sample_stamp,(uint32_t)s_snapshot.bms.online|
            ((uint32_t)s_snapshot.bms.data_valid<<1)|((uint32_t)s_snapshot.bms.temperature_valid<<2),
            AMR_FIRMWARE_BUILD_ID,(uint32_t)system_healthy};
        amr_trace_record(AMR_TRACE_ENVIRONMENT,environment,sizeof(environment),now);
    }
#if AMR_ENABLE_VELOCITY_TOPICS
    {
        in->local_home_enabled=true;
        mechanism_boot_t boot;amr_mechanism_topics_read(&boot);
        in->mechanism_recovery_required=boot.phase==MB_FAULT || boot.waiting_reset || s_lift.output_fault || s_rotate.output_fault;
        in->mechanism_recovery_generation=boot.request_id;
        in->running=in->running || s_lift.drive_target!=0 || s_rotate.drive_target!=0;
    }
#endif
    /* MicroRosTask supplies actual clock synchronization separately. */
#if defined(AMR_ENABLE_VELOCITY_TOPICS) && AMR_ENABLE_VELOCITY_TOPICS
    in->time_synced = amr_startup_remote_clock_gate(true,amr_microros_clock_ready());
#else
    in->time_synced = amr_startup_remote_clock_gate(false,amr_microros_clock_ready());
#endif
    in->now_us = (uint32_t)xTaskGetTickCount() * 1000u;
#if AMR_OTA_APP
    {
        const amr_ota_trial_health_t health={
            .tasks_ok=system_healthy && !s_lift.output_fault && !s_rotate.output_fault,
            .config_ok=in->config_valid,
            .io_ok=in->io_valid && (uint32_t)(in->now_us-in->io_stamp_us)<100000u,
            .drives_ok=in->drives_valid && in->drives_healthy};
        amr_ota_app_observe((uint32_t)xTaskGetTickCount()*(uint32_t)portTICK_PERIOD_MS,&health);
    }
#endif
#if AMR_OTA_UPLOAD_INTEGRATION
    amr_ota_maintenance_board_tick(in,&s_snapshot.safety,&s_lift,&s_rotate);
#endif
    (void)amr_startup_update(in);
#if AMR_ENABLE_VELOCITY_TOPICS
    {
        static amr_startup_status_t status CPU_SCRATCH;
        static amr_dmx_scene_t scene CPU_SCRATCH;
        mechanism_boot_t boot;bool override_remote;
        amr_startup_read(&status);amr_mechanism_topics_read(&boot);
        const amr_time_us_t light_now=(uint32_t)xTaskGetTickCount()*1000u;
        const bool fresh=status.have_sample && amr_time_reached(light_now,status.stamp) &&
            amr_time_diff(light_now,status.stamp)<AMR_STARTUP_TTL_US;
        amr_startup_light_scene(boot.phase,status.decision.blocks,status.decision.permits,
            fresh,&scene,&override_remote);
        (void)amr_dmx_submit_local(&scene,override_remote);
    }
#endif
}
