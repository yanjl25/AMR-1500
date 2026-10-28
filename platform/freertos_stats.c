/**
 * @file    freertos_stats.c
 * @brief   FreeRTOS 运行时间统计的计数源 —— 用 DWT 周期计数器。
 *
 * 为什么用 DWT 而不是某个定时器：
 *   Cortex-M4 的 DWT->CYCCNT 是内核自带的 32 位周期计数器，168 MHz 下
 *   每 CPU 周期加一。用它做运行时间统计**不占用任何外设定时器**，
 *   而 TIM 资源在本板要留给 PWM / 时基 / 输入捕获。
 *
 * ⚠️ 已知限制：32 位 @ 168 MHz 约 **25.6 秒回绕一次**。
 *     因此只适合观察「各任务相对占比」这类短周期统计。
 *     若将来需要长时间绝对累计，改接 TIM7 做 10 kHz 源（可用 429 秒），
 *     只需替换本文件的两个函数，内核侧配置不用动。
 *
 * 这两个函数由 config/FreeRTOSConfig.h 的 portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()
 * 与 portGET_RUN_TIME_COUNTER_VALUE() 调用。
 */

#include "FreeRTOS.h"
#include "task.h"

#include "stm32f4xx.h"

void amr_runtime_stats_init(void)
{
    /* 使能跟踪与调试模块（TRCENA），否则 DWT 的寄存器不可访问 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* 与 HAL 时基共享 CYCCNT；调度器启动时不能重置它。 */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t amr_runtime_stats_get(void)
{
    return DWT->CYCCNT;
}
