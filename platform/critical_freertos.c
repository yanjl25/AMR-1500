/**
 * @file    critical_freertos.c
 * @brief   临界区的目标端（FreeRTOS）实现。
 *
 * 只做一件事：把中断屏蔽到 configMAX_SYSCALL_INTERRUPT_PRIORITY。
 * 注意这**不是**关掉所有中断 —— 优先级高于该阈值的中断仍会响应，
 * 这正是 ADR-0001 C4 要求的「传输层 ISR 优先级必须满足约束」的另一面。
 *
 * ---------------------------------------------------------------------------
 * ⚠️ 为什么不用 taskENTER_CRITICAL() / taskEXIT_CRITICAL()（上板实测踩过）
 * ---------------------------------------------------------------------------
 *
 * FreeRTOS 的 ARM_CM4F 移植层这样维护嵌套计数：
 *
 *     static UBaseType_t uxCriticalNesting = 0xaaaaaaaa;   // 哨兵值
 *     vPortEnterCritical(): uxCriticalNesting++;
 *     vPortExitCritical():  uxCriticalNesting--;
 *                           if (uxCriticalNesting == 0) portENABLE_INTERRUPTS();
 *
 * 而它被清 0 的位置是 xPortStartScheduler()（"ready for the first task"）。
 * 所以在**调度器启动之前**调用时：0xaaaaaaaa -> +1 -> -1 -> 0xaaaaaaaa，
 * `== 0` 永不成立，portENABLE_INTERRUPTS() 不会执行，BASEPRI 一直留在
 * configMAX_SYSCALL_INTERRUPT_PRIORITY —— 中断被静默屏蔽。
 *
 * 本工程的服务层（快照、看门狗）在调度器启动前就要用到临界区，所以这里
 * 自己维护嵌套状态、直接操作 BASEPRI：保存旧值、退出时恢复，天然可重入，
 * **不依赖调度器是否已启动**。
 *
 * 注意区分：这只是本文件的实现。FreeRTOS 内部（如 prvAddNewTaskToReadyList）
 * 仍会调用 taskENTER_CRITICAL()，那个屏蔽是内核行为、本文件管不着 ——
 * 这也是 platform/hal_timebase.c 最终选择"时基不依赖中断"的原因。
 *
 * 调用约束：只从**任务上下文**调用（中断里请用 FromISR 系列）。
 */

#include "critical.h"

#include "FreeRTOS.h"
#include "task.h"

#include "stm32f4xx.h"

/** 进入临界区时写入 BASEPRI 的门限（可调用 FreeRTOS API 的中断优先级）。 */
#define AMR_CRITICAL_BASEPRI   ( ( uint32_t ) configMAX_SYSCALL_INTERRUPT_PRIORITY )

/* ------------------------------------------------------------------ */
/* 嵌套状态                                                            */
/*                                                                     */
/* 只在任务上下文访问，且进入临界区后中断已被屏蔽，因此不需要额外保护。  */
/* ------------------------------------------------------------------ */

static uint32_t s_nest;
static uint32_t s_saved_basepri;

void amr_critical_enter(void)
{
    if (s_nest == 0u) {
        s_saved_basepri = __get_BASEPRI();
    }
    s_nest++;

    __set_BASEPRI(AMR_CRITICAL_BASEPRI);

    /* 写入 BASEPRI 后需要同步，否则紧随其后的内存访问可能在屏蔽真正
       生效之前被打断 —— 那就等于临界区没起作用。 */
    __DSB();
    __ISB();
}

void amr_critical_exit(void)
{
    if (s_nest == 0u) {
        /* 多调用了 exit。宁可什么都不做，也不要把 BASEPRI 恢复成
           错误的值 —— 那会造成难以定位的中断屏蔽。 */
        return;
    }

    s_nest--;

    if (s_nest == 0u) {
        __set_BASEPRI(s_saved_basepri);
        __DSB();
        __ISB();
    }
}
