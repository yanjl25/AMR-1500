#ifndef AMR_MECHANISM_TOPICS_H
#define AMR_MECHANISM_TOPICS_H
#include "mechanism_boot.h"
void amr_mechanism_topics_tick(amr_time_us_t now);
void amr_mechanism_topics_read(mechanism_boot_t *out);
bool amr_mechanism_topics_local_allowed(void);
#endif
