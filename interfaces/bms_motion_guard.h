#ifndef AMR_BMS_MOTION_GUARD_H
#define AMR_BMS_MOTION_GUARD_H
#include "amr_types.h"
/** IF-BMS-GUARD / REQ-12. Boot only, after safety and snapshot init.
 * required=false preserves builds with no BMS TCP transport. No allocation. */
void amr_bms_motion_guard_init(bool required);
/** SafetyTask-only, once per 1ms tick, never ISR. Reads a consistent BMS block
 * and rechecks monitor TTL (currently 3s). Loss is telemetry only: no latch,
 * command invalidation, motion restriction or manual confirmation.
 * Temperature validity alone does not define communication loss. No blocking,
 * callbacks, retained caller memory or direct CAN access. */
void amr_bms_motion_guard_update(amr_time_us_t now);
#endif
