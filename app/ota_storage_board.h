#ifndef AMR_OTA_STORAGE_BOARD_H
#define AMR_OTA_STORAGE_BOARD_H
#include "ota_worker.h"
#include "ota_nor.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "stm32f4xx_hal.h"
#include "ota_cooperate_policy.h"
/* Board-private. Exactly ONE instance for SPI1/PD3, shared by all users.
 * Construct once before use; constructor does not configure pins or touch NOR.
 * All subsequent callbacks are task-only. No automatic initialization/retry. */
typedef struct {
    StaticSemaphore_t mutex_storage;
    SemaphoreHandle_t mutex;
    TaskHandle_t owner;
    SPI_HandleTypeDef spi;
    amr_ota_nor_t nor;
    bool initialized,verified,lab;
    bool (*safety_gate)(void *);
    void *gate_context;
    amr_ota_image_t active;
    uint32_t lease_started_ms,lease_limit_ms;
#if AMR_OTA_UPLOAD_INTEGRATION
    bool port_saved,port_failed,writing;
    ota_cooperate_policy_t cooperate;
    /* Passive RAM profiling, modulo-u32 HAL milliseconds, once-per-boot totals.
     * Durations include preemption; nested read/metadata/permit/prepare spans
     * overlap and MUST NOT be added together as independent wall time. */
    struct {
        uint32_t read_calls,read_bytes,read_ms,metadata_read_calls,metadata_read_bytes,metadata_read_ms;
        uint32_t erase_calls,erase_ms,erase_max_ms,program_calls,program_bytes,program_ms,program_max_ms;
        uint32_t permit_calls,permit_ms,prepare_calls,prepare_ms,active_crc_ms;
        uint32_t delay_calls,yield_calls;
    } profile;
    /* RAM-only, first failed SPI byte until MCU restart. cause:
     * 1 maintenance write gate, 2 owner/context, 3 read/lease/safety gate,
     * 4 HAL SPI. status words are sampled at capture, not historical inputs. */
    struct {
        uint32_t cause,stamp_ms,lease_started_ms,spi_sr,hal_status;
        uint32_t maintenance[12];
        uint32_t app_phase_at_capture,lease_limit_ms;
        bool valid,writing;
    } first_byte_failure;
    uint32_t saved_cr1,saved_cr2;
    uint32_t pins[4][6]; /* MODER/OTYPER/OSPEEDR/PUPDR/AFR0/ODR */
#endif
} amr_ota_storage_t;
bool amr_ota_storage_create(amr_ota_storage_t *, bool (*)(void *), void *,
    bool unsigned_lab,uint32_t idle_ms,uint32_t lease_ms,amr_ota_worker_io_t *);
#endif
