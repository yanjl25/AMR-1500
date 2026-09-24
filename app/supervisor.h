/**
 * @file    supervisor.h
 * @brief   监督任务入口（承载 watchdog_service）。
 */
#ifndef AMR_SUPERVISOR_H
#define AMR_SUPERVISOR_H

#include "amr_types.h"

/**
 * @brief 创建监督任务。
 *
 * 必须在 vTaskStartScheduler() 之前调用。
 *
 * 调用顺序上有一个约束：本任务创建后即开始判定健康位，而健康位要求
 * 其它任务先上报。因此在**所有受监督任务创建之后**再调用本函数，
 * 可以缩短"启动后到第一次喂狗"的窗口。当前 IWDG 时限为秒级，
 * 这点余量并不关键，但保持正确顺序不需要付出代价。
 */
amr_rc_t amr_supervisor_start(void);

#endif /* AMR_SUPERVISOR_H */
