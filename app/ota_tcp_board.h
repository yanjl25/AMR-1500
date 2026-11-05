#ifndef AMR_OTA_TCP_BOARD_H
#define AMR_OTA_TCP_BOARD_H
#include <stdbool.h>
/* Per-connection wall-clock budget, including preparation and verification.
 * The upload profile is laboratory-only; idle and live safety gates still apply.
 * These constants are included in the firmware source/config identity. */
#define AMR_OTA_TCP_IDLE_MS 30000u
#define AMR_OTA_TCP_QUERY_LEASE_MS 120000u
#define AMR_OTA_TCP_UPLOAD_LEASE_MS 300000u
/* Boot-only, before scheduler. Explicit isolated commissioning profile only.
 * Creates a static task without an Agent or reset callback. Normal/query
 * profiles are read-only; explicit upload lab profile writes candidates only. */
bool amr_ota_tcp_start(void);
#endif
