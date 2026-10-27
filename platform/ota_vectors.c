/* Linked only in the explicit offset-application profile. SystemInit executes
 * before data/bss initialization, so use no static state or HAL/RTOS services.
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
