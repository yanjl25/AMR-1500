#ifndef AMR_DRIVE_STATUS_H
#define AMR_DRIVE_STATUS_H
#include "chassis_control.h"
#include "motor_device.h"
#include "state_snapshot.h"

void amr_drive_status_capture(const amr_motor_status_t *left,
                              const amr_motor_status_t *right,
                              const amr_chassis_params_t *params,
                              amr_time_us_t now, state_drive_velocity_t *out);
bool amr_drive_status_valid(const state_drive_velocity_t *v, amr_time_us_t now);
#endif
