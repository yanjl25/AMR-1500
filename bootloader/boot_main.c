#include "boot_port.h"
#include "stm32f4xx.h"

#ifndef AMR_OTA_ALLOW_UNSIGNED_LAB
#define AMR_OTA_ALLOW_UNSIGNED_LAB 0
#endif

/* SWD-visible diagnostics, not a network/control endpoint. */
volatile amr_ota_boot_result_t amr_boot_diagnostic;
volatile uint32_t amr_boot_build_id, amr_boot_unsigned_lab;
/* No CRT0/stdio. Keep newlib's constructor walker with an empty board hook. */
void _init(void);
void _init(void) {}

int main(void)
{
    amr_ota_nor_t nor; amr_ota_boot_io_t io;
    amr_boot_build_id = AMR_BOOT_BUILD_ID;
    amr_boot_unsigned_lab = AMR_OTA_ALLOW_UNSIGNED_LAB;
    amr_boot_diagnostic.action = AMR_OTA_MAINTENANCE;
    amr_boot_diagnostic.error = AMR_OTA_IO_ERROR;
    if (amr_boot_port_init(&nor, &io)) {
        amr_boot_diagnostic = amr_ota_boot_run(&io, AMR_OTA_ALLOW_UNSIGNED_LAB != 0);
        if (amr_boot_diagnostic.action == AMR_OTA_BOOT_ACTIVE ||
            amr_boot_diagnostic.action == AMR_OTA_BOOT_TRIAL) amr_boot_jump();
    }
    for (;;) { amr_boot_feed(NULL); __NOP(); } /* Maintenance: SWD recovery only. */
}
