#ifndef AMR_LIFT_JOG_BOARD_H
#define AMR_LIFT_JOG_BOARD_H
#include "motor_device.h"
#include "state_snapshot.h"
int32_t amr_lift_jog_board_step(const amr_motor_status_t *motor,
    const state_safety_t *safety,bool allowed,bool down_allowed,bool up_allowed,bool agent,amr_time_us_t now);
bool amr_lift_jog_board_need_stop(void);
bool amr_lift_jog_board_report(int32_t target,amr_rc_t rc,amr_time_us_t now);
#endif
