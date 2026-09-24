/**
 * @file    critical_host.c
 * @brief   临界区的主机端实现 —— 空操作。
 *
 * 单线程测试进程里不存在并发，屏蔽中断没有意义。这个实现存在的价值在于：
 * 让 services/control/drivers 里的**同一份源码**既能在目标板编译（走
 * critical_freertos.c），也能在 PC 上编译跑单测。
 */
#include "critical.h"

void amr_critical_enter(void)
{
}

void amr_critical_exit(void)
{
}
