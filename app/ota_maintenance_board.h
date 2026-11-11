#ifndef AMR_OTA_MAINTENANCE_BOARD_H
#define AMR_OTA_MAINTENANCE_BOARD_H
#include "ota_maintenance.h"
#include "startup_supervisor_core.h"
#include "state_snapshot.h"
#include "ota_stationary.h"
#include "lift_runtime.h"
#include "rotate_runtime.h"
/* SupervisorTask calls tick before publishing startup admission. Network task
 * calls the other bounded APIs. Never ISR. Commands never call CAN or GPIO. */
void amr_ota_maintenance_board_init(const amr_chassis_params_t *,
    const lift_runtime_config_t *,const rotate_runtime_config_t *);
const amr_ota_speed_limits_t *amr_ota_maintenance_board_speed_limits(void);
void amr_ota_maintenance_board_tick(ss_input_t *,const state_safety_t *,
    const lift_runtime_status_t *,const rotate_runtime_status_t *);
bool amr_ota_maintenance_board_enter(uint32_t session);
/* Only after the same worker has read verified CONFIRMED persistent metadata. */
bool amr_ota_maintenance_board_exit(uint32_t session);
void amr_ota_maintenance_board_status(uint32_t words[12]);
bool amr_ota_maintenance_board_begin(uint32_t session);
void amr_ota_maintenance_board_end(bool success);
void amr_ota_maintenance_board_lost(uint32_t session);
bool amr_ota_maintenance_board_writable(void);
#endif
