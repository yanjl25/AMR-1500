/**
 * @file    hal_timebase.c
 * @brief   HAL 的 1 ms 时基 —— 用 DWT 周期计数器，**不依赖任何中断**。
 *
 * ===========================================================================
 * 为什么不用"定时器中断 + uwTick"（上板实测踩了两次）
 * ===========================================================================
 *
 * 第 1 版：把 HAL_IncTick() 挂在 vApplicationTickHook() 里。
 *   错在 tick hook 只在调度器启动后才执行 -> 启动阶段 uwTick 恒为 0 ->
 *   HAL_Delay 与各 *_Init 的超时等待全部变成无限阻塞。
 *
 * 第 2 版：改用 TIM7 中断递增 uwTick。时基本身是对的，但**仍然依赖中断**，
 *   于是撞上 FreeRTOS 移植层的这个陷阱：
 *
 *     port.c   static UBaseType_t uxCriticalNesting = 0xaaaaaaaa;  // 哨兵
 *              xPortStartScheduler(): uxCriticalNesting = 0;       // 调度器启动时才清
 *     tasks.c  prvAddNewTaskToReadyList():
 *                  taskENTER_CRITICAL();  ...  taskEXIT_CRITICAL();
 *
 *   prvAddNewTaskToReadyList 由**每一个 xTaskCreate\*()** 调用。所以在
 *   vTaskStartScheduler() 之前创建任务时，uxCriticalNesting 从 0xaaaaaaaa
 *   加一再减回来，仍然等于 0xaaaaaaaa，`== 0` 永不成立 ->
 *   portENABLE_INTERRUPTS() 不执行 -> BASEPRI 停在
 *   configMAX_SYSCALL_INTERRUPT_PRIORITY(0x50) -> **所有优先级 >= 5 的中断
 *   被永久屏蔽**（直到调度器启动那一刻由 xPortStartScheduler 解开）。
 *
 *   恰好本工程的启动路径会踩中（app/net.c）：
 *       tcpip_init()   建 tcpip 线程 -> 触发上述屏蔽
 *       netif_add()    -> HAL_ETH_Init() -> HAL_Delay() 等 uwTick
 *       uwTick 靠 TIM7（优先级 5）递增，正好被屏蔽 -> 死锁
 *       -> 看门狗复位 -> 启动循环
 *
 *   现场证据：ICSR.VECTPENDING = 71（TIM7）一直挂着不被响应；
 *            CFSR/HFSR = 0（不是 fault）；NVIC_ISER1 bit23 = 1（已使能）。
 *
 * ===========================================================================
 * 结论：时基不该依赖一个**可被屏蔽的中断**
 * ===========================================================================
 *
 * HAL_GetTick() 是"当前时间"查询，是 HAL 最基础的服务。让它依赖中断使能
 * 状态，等于让整个 HAL 的超时机制都依赖中断使能状态 —— 上面那次死锁是
 * 这个耦合的必然结果，只是触发条件隐蔽。
 *
 * 改用 DWT->CYCCNT：Cortex-M4 内核自带的 32 位周期计数器，纯硬件，
 * 不需要时钟中断、不受 BASEPRI 影响，读取只是一条指令级的操作。
 *
 *   - 不再占用 TIM7（可释放给 PWM / 输入捕获）
 *   - 不产生任何中断
 *   - 调度器启动前后行为完全一致，也不受临界区影响
 *
 * ⚠️ 已知限制：32 位 @ 168 MHz 约 **25.6 秒回绕一次**。
 *   对 HAL 的超时判断无害 —— HAL 一律写 `(HAL_GetTick() - start) > timeout`，
 *   无符号减法天然回绕安全，只要单次超时远小于 25.6 s（本工程都是毫秒到
 *   秒级）。但**不能用它的绝对值当"开机毫秒数"**。
 *   另注：HAL_Delay() 本来就是忙等（与用不用 DWT 无关）。因此**不允许在
 *   任务里调用 HAL_Delay()**，需要延时请用 vTaskDelay()。
 *
 * 注：HAL 自己的 uwTick 变量仍在，但既然这里覆盖了 HAL_GetTick()，
 *     就不会再有人读它，也就不需要再有人递增它。
 */

#include "hal_timebase.h"

#include "stm32f4xx_hal.h"

/* ------------------------------------------------------------------ */
/* 使能                                                                */
/* ------------------------------------------------------------------ */

void amr_hal_timebase_init(void)
{
    /* 使能跟踪与调试模块（TRCENA），否则 DWT 的寄存器不可访问。
       与 platform/freertos_stats.c 里的做法相同，幂等，重复调用无害。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ------------------------------------------------------------------ */
/* 覆盖 HAL 的弱符号 HAL_GetTick()                                     */
/*                                                                     */
/* 每次都用**当前**的 SystemCoreClock 换算，因此 SystemClock_Config()   */
/* 之前（HSE 值）和之后（168 MHz）都自洽，不需要在时钟切换时重新初始化。 */
/* ------------------------------------------------------------------ */

uint32_t HAL_GetTick(void)
{
    const uint32_t cycles_per_ms = SystemCoreClock / 1000u;

    if (cycles_per_ms == 0u) {
        return 0u;
    }
    return (uint32_t)(DWT->CYCCNT / cycles_per_ms);
}
