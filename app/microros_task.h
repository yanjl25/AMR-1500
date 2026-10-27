#ifndef AMR_MICROROS_TASK_H
#define AMR_MICROROS_TASK_H
#include <stdbool.h>

void amr_microros_task(void *argument);
/** Cached clock state only; does not call RMW from the supervisor task. */
bool amr_microros_clock_ready(void);

#endif
