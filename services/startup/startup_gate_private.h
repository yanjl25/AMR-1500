#ifndef AMR_STARTUP_GATE_PRIVATE_H
#define AMR_STARTUP_GATE_PRIVATE_H
#include "startup_supervisor.h"
/* Supervisor owner publishes a small consistent gate. Consumers never link
 * against fault-reset orchestration merely to read a motion permission. */
void amr_startup_gate_publish(const amr_startup_status_t *status,
    amr_time_us_t admitted_at, bool matured);
#endif
