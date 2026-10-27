#ifndef AMR_VELOCITY_STATE_H
#define AMR_VELOCITY_STATE_H
#include "amr_types.h"
#include <amr_msgs/msg/mechanism_state.h>
#include <amr_msgs/msg/firmware_diagnostics.h>
#include <amr_msgs/msg/system_status.h>
void amr_velocity_state_fill(amr_time_us_t now,
    amr_msgs__msg__MechanismState *mechanism,amr_msgs__msg__SystemStatus *system);
void amr_velocity_diagnostics_fill(amr_time_us_t now,amr_msgs__msg__FirmwareDiagnostics *out);
#endif
