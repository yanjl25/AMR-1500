/**
 * @file    stm32f4xx_it.c
 * @brief   中断服务程序。
 *
 * ⚠️ 本文件**刻意不定义** SVC_Handler / PendSV_Handler / SysTick_Handler：
 *    这三个由 FreeRTOS 的 port.c 提供（通过 FreeRTOSConfig.h 的宏映射到
 *    启动文件认识的名字）。在此重复定义会直接链接失败，或者更糟 ——
 *    你定义了但不调用 FreeRTOS 的版本，调度器再也切不回来。
 *
 * 硬实时的约束（见 5.2 四条禁令）：
 *   ISR 只允许搬数据、置标志、发 FromISR 通知；
 *   不得做协议解析、状态迁移或浮点控制运算。
 */

#include "stm32f4xx_hal.h"

#include "FreeRTOS.h"
#include "task.h"

/* ------------------------------------------------------------------ */
/* CPU 异常现场                                                        */
/*                                                                     */
/* 属性全开、非 static：接上调试器可直接读，复位前可由存储服务回写。   */
/* 有了它，HardFault 不再是一句"跑飞了"，而是能指出是取指、访存还是   */
/* 未对齐访问出的问题。                                                */
/* ------------------------------------------------------------------ */

volatile struct {
    uint32_t cfsr;      /**< Configurable Fault Status Register  */
    uint32_t hfsr;      /**< HardFault Status Register            */
    uint32_t mmfar;     /**< MemManage Fault Address              */
    uint32_t bfar;      /**< BusFault Address                     */
    uint32_t psr;       /**< Program Status Register              */
} g_amr_cpu_fault;

/* ------------------------------------------------------------------ */
/* 内核异常                                                            */
/* ------------------------------------------------------------------ */

static void cpu_fault_trap(void)
{
    g_amr_cpu_fault.cfsr  = SCB->CFSR;
    g_amr_cpu_fault.hfsr  = SCB->HFSR;
    g_amr_cpu_fault.mmfar = SCB->MMFAR;
    g_amr_cpu_fault.bfar  = SCB->BFAR;

    /* 清掉标志位，避免调试器反复停在同一处 */
    SCB->CFSR = g_amr_cpu_fault.cfsr;
    SCB->HFSR = g_amr_cpu_fault.hfsr;

    /* 停机等看门狗复位 —— 不让 CPU 异常自己决定复位，
       复位出口统一留给 watchdog_service（见 6 章三级看门狗）。 */
    __disable_irq();
    for (;;) {
    }
}

void NMI_Handler(void)
{
    cpu_fault_trap();
}

void HardFault_Handler(void)
{
    cpu_fault_trap();
}

void MemManage_Handler(void)
{
    cpu_fault_trap();
}

void BusFault_Handler(void)
{
    cpu_fault_trap();
}

void UsageFault_Handler(void)
{
    cpu_fault_trap();
}

void DebugMon_Handler(void)
{
    /* 调试监视异常，正常运行时不会触发 */
}

/* ------------------------------------------------------------------ */
/* 外设中断                                                            */
/*                                                                     */
/* P2 阶段还没有启用任何中断源。后续按里程碑逐个添加，添加时必须同步   */
/* 确认其抢占优先级数值 ≥ configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY  */
/* （以太网属于这一类，见 ADR-0001 C4 与 9.6 的实测要求）。            */
/* ------------------------------------------------------------------ */
