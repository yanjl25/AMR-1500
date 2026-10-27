#ifndef AMR_OTA_NOR_H
#define AMR_OTA_NOR_H
#include "ota_update.h"

/* Every transfer/select callback is bounded. select(false) must release CS even
 * after transfer errors. Monotonic millis must advance during polling. */
typedef struct {
    void *context;
    void (*select)(void *, bool active);
    bool (*byte)(void *, uint8_t tx, uint8_t *rx);
    uint32_t (*millis)(void *);
    void (*feed)(void *);
} amr_ota_spi_t;
typedef struct { amr_ota_spi_t spi; bool ready; } amr_ota_nor_t;
bool amr_ota_nor_init(amr_ota_nor_t *nor, const amr_ota_spi_t *spi);
/* Fixed OTA range only. Read accepts 1..256 bytes. Program accepts 1..256 bytes
 * within ONE page; no split.
 * All faults latch ready=false; no unlock/status-write/chip-erase fallback. */
bool amr_ota_nor_read(void *nor, uint32_t address, uint8_t *bytes, size_t size);
bool amr_ota_nor_erase(void *nor, uint32_t address);
bool amr_ota_nor_program(void *nor, uint32_t address, const uint8_t *bytes, size_t size);
amr_ota_io_t amr_ota_nor_io(amr_ota_nor_t *nor);
#endif
