#ifndef AMR_WHEEL_TRACE_H
#define AMR_WHEEL_TRACE_H
#include "motor_device.h"
#include "state_snapshot.h"

/* Diagnostics only. Called by MotionTask after its existing velocity capture. */
void amr_wheel_trace_tick(amr_time_us_t now, const amr_motor_status_t *left,
                          const amr_motor_status_t *right,
                          const state_drive_velocity_t *velocity);
#endif
