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
 * HAL_GetTick() 累计硬件周期差；启动时切换系统时钟不会重置累计时间。
 * 连续采样间隔须小于 DWT 回绕周期（168 MHz 下约 25.6 秒），调度器
 * 启动后 tick hook 定期采样。禁止其他代码重置 CYCCNT。
 */
void amr_hal_timebase_init(void);

#endif /* AMR_HAL_TIMEBASE_H */
