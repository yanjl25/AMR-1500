/**
 * @file    hal_timebase.h
 * @brief   HAL 的 1 ms 时基 —— 用 DWT 周期计数器，不依赖任何中断。
 */
#ifndef AMR_HAL_TIMEBASE_H
#define AMR_HAL_TIMEBASE_H

/**
 * @brief 使能 HAL 时基（DWT->CYCCNT）。
 *
 * ⚠️ 必须尽早调用 —— 凡是依赖 HAL 超时的调用之前都要有它，包括：
 *      - HAL_Delay()
 *      - 各外设 HAL_xxx_Init() 内部的超时等待
 *      - HAL_IWDG_Init()（它也用 HAL_GetTick 判超时）
 *
 * 放在 HAL_Init() 之后、其余任何初始化之前即可（见 app/main.c）。
 *
 * 与前一版（TIM7 中断）不同，本实现**不依赖系统时钟已配置好**：
 * HAL_GetTick() 每次都用当前的 SystemCoreClock 换算，因此时钟配置
 * 前后都自洽 —— 这也正是把调用点尽量提前的前提。
 */
void amr_hal_timebase_init(void);

#endif /* AMR_HAL_TIMEBASE_H */
