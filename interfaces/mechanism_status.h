#ifndef AMR_MECHANISM_STATUS_H
#define AMR_MECHANISM_STATUS_H

#include "motor_device.h"
#include "state_snapshot.h"

/* 运行状态：0未知、1静止、2运动、3回零、4故障。位置与状态独立有效。 */
void amr_mechanism_status_capture(const amr_motor_status_t *lift,
                                  const amr_motor_status_t *rotate,
                                  amr_time_us_t now, state_mechanism_t *out);
void amr_mechanism_status_view(const state_mechanism_t *source,
                               const state_safety_t *safety,
                               amr_time_us_t now, state_mechanism_t *out);

#endif
