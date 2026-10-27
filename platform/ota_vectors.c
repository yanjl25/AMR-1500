/* Linked only in the explicit offset-application profile. The supplied startup
 * calls SystemInit after data/bss initialization and before main/interrupt use.
 * Keep relocation independent of mutable state and HAL/RTOS services.
 * GNU ld --wrap redirects the startup's SystemInit call here.
 */
#include "stm32f4xx.h"
#include <stdint.h>

extern const uint32_t g_pfnVectors[];
void __real_SystemInit(void);
void __wrap_SystemInit(void);

void __wrap_SystemInit(void)
{
    __real_SystemInit();
    SCB->VTOR = (uint32_t)g_pfnVectors;
    __DSB();
    __ISB();
}
