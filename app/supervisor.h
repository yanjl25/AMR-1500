/**
 * @file    supervisor.h
 * @brief   SupervisorTask 的任务体声明。
 */
#ifndef AMR_SUPERVISOR_H
#define AMR_SUPERVISOR_H

#include "amr_types.h"

/**
 * @brief SuperisorTask 的任务体。**不要直接调用**。
 *
 * 由 app/tasks.c 按 task_table.h 创建任务时作为入口函数传入，
 * 因此必须匹配 FreeRTOS 的 TaskFunction_t 签名。
 *
 * 参数是任务表项的指针（由 tasks.c 传入），本任务不使用它。
 */
void amr_supervisor_task(void *argument);

#endif /* AMR_SUPERVISOR_H */
