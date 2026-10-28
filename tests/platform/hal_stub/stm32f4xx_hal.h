#ifndef AMR_TEST_HAL_STUB_H
#define AMR_TEST_HAL_STUB_H
#include <stdint.h>
typedef struct { uint32_t DEMCR; } CoreDebug_Type;
typedef struct { uint32_t CTRL; uint32_t CYCCNT; } DWT_Type;
static CoreDebug_Type mock_debug;
static DWT_Type mock_dwt;
static uint32_t mock_primask;
static uint32_t SystemCoreClock = 168000000u;
#define CoreDebug (&mock_debug)
#define DWT (&mock_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk 1u
#define DWT_CTRL_CYCCNTENA_Msk 1u
static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __disable_irq(void) { mock_primask = 1u; }
static inline void __set_PRIMASK(uint32_t x) { mock_primask = x; }
#endif
