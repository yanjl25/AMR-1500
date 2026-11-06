#include "rotate_board.h"
#include "rotate_runtime.h"
#include "safety_supervisor.h"
#include "startup_supervisor.h"
#include "FreeRTOS.h"
#include "task.h"
#if AMR_ENABLE_VELOCITY_TOPICS
#include "mechanism_topics.h"
#endif

void amr_rotate_board_step(amr_time_us_t now)
{
    static amr_motor_status_t motor;
    static state_snapshot_t state;
    static rotate_runtime_status_t runtime,latest;
    taskENTER_CRITICAL();amr_motor_read_status(AMR_MOTOR_ROTATE,&motor);taskEXIT_CRITICAL();
    state_snapshot_read(&state);
    /* Refresh after copying: a CAN preemption must not create a future sample. */
    now=(amr_time_us_t)((uint32_t)xTaskGetTickCount()*1000u);
    amr_rotate_runtime_step(&motor,&state.safety,&state.bms,
        amr_safety_motion_enabled()
#if AMR_ENABLE_VELOCITY_TOPICS
        && amr_mechanism_topics_local_allowed()
#endif
        ,amr_safety_dir_allowed(AMR_MOVE_ARM_CCW),
        amr_safety_dir_allowed(AMR_MOVE_ARM_CW),now,&runtime);
    taskENTER_CRITICAL();
    if(runtime.begin_stop_check){amr_motor_stop_verified(1u<<AMR_MOTOR_ROTATE,now);}
    amr_rotate_runtime_read(&latest);
    const bool local_home=AMR_ENABLE_VELOCITY_TOPICS && !latest.action.homed;
    const bool allowed=amr_safety_motion_enabled() && (latest.online || local_home) && latest.motion_permitted &&
        amr_startup_axis_allowed(MECHANISM_ROTATE,runtime.action.phase,now) &&
        latest.session_generation==runtime.session_generation &&
        (runtime.drive_target==0 || amr_safety_dir_allowed(
            runtime.action.velocity_intent>0?AMR_MOVE_ARM_CCW:AMR_MOVE_ARM_CW));
    const int32_t target=allowed?runtime.drive_target:0;
    const amr_rc_t rc=amr_motor_set_target(AMR_MOTOR_ROTATE,target);
    amr_rotate_runtime_report_output(target,rc);
    if(target!=0 && rc!=AMR_OK && rc!=AMR_ERR_BUSY){
        amr_motor_stop_verified(1u<<AMR_MOTOR_ROTATE,now);
        (void)amr_motor_set_target(AMR_MOTOR_ROTATE,0);
    }
    taskEXIT_CRITICAL();
}
