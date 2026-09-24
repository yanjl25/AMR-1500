/**
 * @file    critical_freertos.c
 * @brief   临界区的目标端（FreeRTOS）实现。
 *
 * 只做一件事：把中断屏蔽到 configMAX_SYSCALL_INTERRUPT_PRIORITY。
 * 注意这**不是**关掉所有中断 —— 优先级高于该阈值的中断仍会响应，
 * 这正是 ADR-0001 C4 要求的「传输层 ISR 优先级必须满足约束」的另一面。
 */
#include "critical.h"

#include "FreeRTOS.h"
#include "task.h"

void amr_critical_enter(void)
{
    taskENTER_CRITICAL();
}

void amr_critical_exit(void)
{
    taskEXIT_CRITICAL();
}
