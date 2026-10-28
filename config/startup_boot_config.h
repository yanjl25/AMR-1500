#ifndef AMR_STARTUP_BOOT_CONFIG_H
#define AMR_STARTUP_BOOT_CONFIG_H
#include "watchdog_if.h"
/* Normal power/NRST boot may perform local HOME after all self-tests pass.
 * Watchdog, software, low-power or unknown resets still require IN03. */
static inline bool amr_startup_manual_boot(uint32_t cause)
{
    const uint32_t normal=AMR_RESET_POR|AMR_RESET_PIN|AMR_RESET_BOR;
    return (cause&(AMR_RESET_POR|AMR_RESET_PIN))==0u || (cause&~normal)!=0u;
}
/* SI velocity commands have no ROS timestamp. Clock synchronization remains
 * required for legacy timestamped goals, not for the velocity admission gate. */
static inline bool amr_startup_remote_clock_gate(bool velocity,bool synced)
{return velocity || synced;}
#endif
