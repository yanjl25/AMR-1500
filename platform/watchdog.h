/**
 * @file    watchdog.h
 * @brief   独立看门狗（IWDG）的硬件驱动与复位原因读取。
 *
 * 本模块只管硬件，不含任何策略：**什么时候喂由上层决定**（见
 * services/watchdog/watchdog_service.h 与 app/supervisor.c）。
 */
#ifndef AMR_PLATFORM_WATCHDOG_H
#define AMR_PLATFORM_WATCHDOG_H

#include "amr_types.h"

/**
 * @brief 启动 IWDG。
 *
 * ⚠️ IWDG 一旦启动**无法关闭**（由独立 LSI 驱动，复位后自动开始计数），
 *    因此必须在main 的**最后**、紧邻 vTaskStartScheduler() 之前调用，
 *    以留给初始化过程最大的时间余量。
 *
 * @param timeout_ms 超时时间，单位 ms。实际值受 LSI 频率容差影响
 *                   （数据手册标称 ±50%），因此不要贴着需求取值。
 */
amr_rc_t amr_watchdog_hw_init(uint32_t timeout_ms);

/** @brief 喂狗。全系统只允许 SupervisorTask 调用这一个调用点。 */
void amr_watchdog_hw_feed(void);

/**
 * @brief 取本次启动的复位原因。
 *
 * ⚠️ 必须在启动早期调用一次：硬件标志位是"有则置位、写 1 清全部"，
 *    晚读可能被其它复位源覆盖。但打印复位原因要等串口就绪，
 *    所以本函数在**首次调用时锁存并清除**硬件标志，之后返回锁存值。
 *
 * @return AMR_RESET_* 的位组合（见 interfaces/watchdog_if.h）
 */
uint32_t amr_watchdog_reset_cause(void);

#endif /* AMR_PLATFORM_WATCHDOG_H */
