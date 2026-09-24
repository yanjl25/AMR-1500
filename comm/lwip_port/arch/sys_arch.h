/**
 * @file    arch/sys_arch.h
 * @brief   LwIP 的 OS 抽象类型定义 —— 裸 FreeRTOS 版。
 *
 * LwIP 的 `lwip/sys.h` 会 `#include "arch/sys_arch.h"`，端口必须在这里定义
 * 四组类型与三个 NULL 标记。
 *
 * 设计取舍（见 docs/reference-project-review.md 与 DEVELOPMENT_GUIDE.md 11.1）：
 *   **直接映射到 FreeRTOS 原生类型，不套 CMSIS-RTOS 抽象层。**
 *
 *   ST 官方随 LwIP 提供的 sys_arch.c 建立在 CMSIS-RTOS v2 之上
 *   （osMessageQueueNew / osSemaphoreNew / osThreadNew），有三个问题：
 *     1. 要额外引入 CMSIS-FreeRTOS 包（约 3000 行）；
 *     2. 对象全部走动态创建，架空「FreeRTOS 对象优先静态创建」这条约束；
 *     3. sys_arch_protect() 用互斥量而非临界区。
 *   本文件是它的替代实现。
 */
#ifndef LWIP_ARCH_SYS_ARCH_H
#define LWIP_ARCH_SYS_ARCH_H

#include "lwip/opt.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* ------------------------------------------------------------------ */
/* 类型映射                                                            */
/* ------------------------------------------------------------------ */

/** 邮箱 —— LwIP 用它在线程间传递消息指针，语义等同 FreeRTOS 队列。 */
typedef QueueHandle_t     sys_mbox_t;

/** 信号量。LwIP 只用到 0/1 两种初值，这里用计数信号量以兼容更大计数。 */
typedef SemaphoreHandle_t sys_sem_t;

/** 互斥量 —— 映射到 FreeRTOS 互斥量，带优先级继承。 */
typedef SemaphoreHandle_t sys_mutex_t;

/** 线程句柄。 */
typedef TaskHandle_t      sys_thread_t;

/* ------------------------------------------------------------------ */
/* "无效对象" 标记 —— LwIP 用它们判断对象是否已创建                     */
/* ------------------------------------------------------------------ */

#define SYS_MBOX_NULL   ( ( sys_mbox_t ) 0 )
#define SYS_SEM_NULL    ( ( sys_sem_t ) 0 )
#define SYS_MUTEX_NULL  ( ( sys_mutex_t ) 0 )

/* ------------------------------------------------------------------ */
/* 临界区保护（lwipopts.h 里 SYS_LIGHTWEIGHT_PROT = 1）                 */
/* ------------------------------------------------------------------ */

#if SYS_LIGHTWEIGHT_PROT
/** 保护级别类型。本端口返回的是占位值，真正的保护由临界区嵌套计数完成。 */
typedef uint32_t sys_prot_t;
#endif /* SYS_LIGHTWEIGHT_PROT */

#endif /* LWIP_ARCH_SYS_ARCH_H */
