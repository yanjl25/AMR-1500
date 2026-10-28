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
 * 不需要时钟中断、不受 BASEPRI 影响；累计相邻读取间的周期差。
 *
 *   - 不再占用 TIM7（可释放给 PWM / 输入捕获）
 *   - 不产生任何中断
 *   - 调度器启动前后行为完全一致，也不受临界区影响
 *
 * DWT 32 位 @ 168 MHz 约 25.6 秒回绕一次。必须先在周期单位下
 *   相减，再换算并累计毫秒，不能直接除以频率后相减。累计毫秒按
 *   2^32 回绕，符合 HAL 超时判断约定。
 *   连续两次采样必须相隔小于一个 DWT 周期。调度器启动后由 tick
 *   hook 每毫秒采样，启动阶段由 HAL 查询自行推进。
 *   不支持 NMI 调用、运行中改频或其他代码重置 CYCCNT。
 *   另注：HAL_Delay() 本来就是忙等（与用不用 DWT 无关）。因此**不允许在
 *   任务里调用 HAL_Delay()**，需要延时请用 vTaskDelay()。
 *
 * 注：HAL 自己的 uwTick 变量仍在，但既然这里覆盖了 HAL_GetTick()，
 *     就不会再有人读它，也就不需要再有人递增它。
 */

#include "hal_timebase.h"

#include "stm32f4xx_hal.h"

static uint32_t s_last_cycles;
static uint32_t s_cycles_per_ms;
static uint32_t s_fraction_cycles;
static uint32_t s_milliseconds;
static uint32_t s_initialized;

/* ------------------------------------------------------------------ */
/* 使能                                                                */
/* ------------------------------------------------------------------ */

void amr_hal_timebase_init(void)
{
    /* 使能跟踪与调试模块（TRCENA），否则 DWT 的寄存器不可访问。
       与 platform/freertos_stats.c 里的做法相同，幂等，重复调用无害。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_initialized == 0u) {
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        s_last_cycles = DWT->CYCCNT;
        s_cycles_per_ms = SystemCoreClock / 1000u;
        s_initialized = 1u;
    }
    __set_PRIMASK(primask);
}

/* ------------------------------------------------------------------ */
/* 覆盖 HAL 的弱符号 HAL_GetTick()                                     */
/*                                                                     */
/* 以之前的频率换算周期差，启动时切频后保持累计毫秒不倒退。             */
/* ------------------------------------------------------------------ */

uint32_t HAL_GetTick(void)
{
    const uint32_t primask = __get_PRIMASK();
    uint32_t now, delta, rate, result;
    __disable_irq();
    /* pyOCD 默认断开连接会清 DEMCR；恢复共享计数器。
     * 调试器暂停期间的时间不保证准确，但不能让 HAL 等待永久卡住。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    now = DWT->CYCCNT;
    rate = SystemCoreClock / 1000u;
    delta = now - s_last_cycles; /* 先在周期单位下做 2^32 回绕减法。 */
    s_last_cycles = now;
    if (s_cycles_per_ms != 0u) {
        s_milliseconds += delta / s_cycles_per_ms;
        s_fraction_cycles += delta % s_cycles_per_ms;
        if (s_fraction_cycles >= s_cycles_per_ms) {
            s_fraction_cycles -= s_cycles_per_ms;
            ++s_milliseconds;
        }
    }
    /* 启动时 HSI -> PLL 切换：保留累计毫秒，舍弃旧频率不足 1 ms
     * 的余量。切换期间是近似时间，但不会倒退或产生巨大超时。 */
    if (rate != s_cycles_per_ms) {
        s_cycles_per_ms = rate;
        s_fraction_cycles = 0u;
    }
    result = s_milliseconds;
    __set_PRIMASK(primask); /* 恢复原状态，不能无条件开中断。 */
    return result;
}
