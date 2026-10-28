/**
 * @file    tasks.h
 * @brief   任务集合的创建与栈水位上报。
 */
#ifndef AMR_TASKS_H
#define AMR_TASKS_H

#include "amr_types.h"

/**
 * @brief 按任务表创建全部任务（静态分配），并初始化看门狗健康位表。
 *
 * 必须在 vTaskStartScheduler() 之前调用。
 *
 * 顺序上刻意让本函数**先**初始化 watchdog_service 再建任务：
 * 任务一旦被创建，调度器启动后立刻就会上报健康位，表必须是干净的。
 */
amr_rc_t amr_tasks_start(void);

/**
 * @brief 取栈高水位的格式化文本（二级监督）。
 *
 * 返回静态缓冲，形如：
 *     safety=42/256 canopen=88/512 ...
 * 数字是「剩余字数 / 总字数」，剩余越小越危险。
 *
 * ⚠️ 只在 DiagnosisTask 里调用 —— 因为 NEWLIB_REENTRANT = 0，
 *    多任务并发 printf 不安全（见 config/FreeRTOSConfig.h 打印约定）。
 */
const char *amr_tasks_stack_report(void);
/** Read-only numeric minimum over the application task table, bytes not words;
 * excludes lwIP/ETH/idle internal tasks. No formatting or allocation. */
bool amr_tasks_stack_min(uint8_t *task,uint32_t *free_bytes);

#endif /* AMR_TASKS_H */
