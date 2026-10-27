#ifndef AMR_BMS_TASK_H
#define AMR_BMS_TASK_H
#include "amr_types.h"
/** DevicePollTask唯一调用者；编译开关启用后每100ms调用。 */
void amr_bms_task_step(amr_time_us_t now);
#endif
