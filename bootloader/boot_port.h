#ifndef AMR_BOOT_PORT_H
#define AMR_BOOT_PORT_H
#include "ota_boot.h"
#include "ota_nor.h"
bool amr_boot_port_init(amr_ota_nor_t *nor, amr_ota_boot_io_t *io);
void amr_boot_feed(void *unused);
void amr_boot_jump(void) __attribute__((noreturn));
#endif
