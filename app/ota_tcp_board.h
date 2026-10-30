#ifndef AMR_OTA_TCP_BOARD_H
#define AMR_OTA_TCP_BOARD_H
#include <stdbool.h>
/* Boot-only, before scheduler. Explicit isolated commissioning profile only.
 * Creates static worker task; no Agent or reset. First version rejects all
 * unsigned downloads; intended for QUERY-only target commissioning. */
bool amr_ota_tcp_start(void);
#endif
