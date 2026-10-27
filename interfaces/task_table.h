/**
 * @file    task_table.h
 * @brief   任务清单 —— 全系统关于「有哪些任务、什么节奏」的**唯一事实来源**。
 *
 * 为什么要有这张表（而不是各任务自己定义周期、看门狗自己定义时限）：
 *   任务周期、优先级、栈预算、看门狗时限这四件事**必须一致**。分散定义时，
 *   改一个忘一个不会报错，只会表现为"某个任务莫名被复位"或"栈悄悄溢出"——
 *   都是极难定位的故障。集中到一张表，改一处即全部生效，且可以在 PC 上
 *   断言它们之间的约束（见 tests/unit/test_task_table.c）。
 *
 * 分层：本文件属于 interfaces/（L0），任何层都可以包含。
 * 因此这里只出现纯数据与常量，**不得**包含 FreeRTOS / HAL 头文件。
 * 优先级与栈深度的合法性由 app/tasks.c 用编译期断言核对。
 *
 * 依据：DEVELOPMENT_GUIDE.md 5.4 任务划分表、5.8 内存预算、第 6 章实时要求。
 */
#ifndef AMR_TASK_TABLE_H
#define AMR_TASK_TABLE_H

#include <stddef.h>

#include "amr_types.h"
#include "watchdog_if.h"

/* ------------------------------------------------------------------ */
/* 优先级档位                                                          */
/*                                                                     */
/* configMAX_PRIORITIES = 8（见 config/FreeRTOSConfig.h [AMR-2]），     */
/* 因此合法范围是 0（空闲任务）~ 7。10 个任务映射到 8 档，最低两档共用。 */
/*                                                                     */
/* 分配遵循**速率单调**：周期越短，优先级越高。这是单处理器上可调度性    */
/* 最有理论保障的静态分配策略 —— 不需要复杂的响应时间分析就能说明        */
/* 安全环不会被低优先级的长任务挡住。                                   */
/* ------------------------------------------------------------------ */

#define AMR_PRIO_SAFETY      7u   /**< 1 ms 安全环，必须最高 */
#define AMR_PRIO_CANOPEN     6u   /**< 1 ms CANopen 收发 */
#define AMR_PRIO_MOTION      5u   /**< 5 ms 运动控制环 */
#define AMR_PRIO_MECHANISM   4u   /**< 机构动作（较慢，与监督同级） */
#define AMR_PRIO_SUPERVISOR  4u   /**< 整车状态机 + 看门狗汇总 */
#define AMR_PRIO_DEVICE      3u   /**< 设备轮询（BMS 等，慢速总线） */
#define AMR_PRIO_DMX         3u   /**< 灯带输出 */
#define AMR_PRIO_DIAG        2u   /**< 日志与诊断 */
#define AMR_PRIO_MICROROS    1u   /**< 事件驱动，最低（指南要求） */
#define AMR_PRIO_STORAGE     1u   /**< 事件驱动，最低 */

/** 本系统预留的最高优先级档位，供编译期断言核对。 */
#define AMR_PRIO_MAX_USED    AMR_PRIO_SAFETY

/* ------------------------------------------------------------------ */
/* 栈池总容量（字）                                                    */
/*                                                                     */
/* 存在的原因：静态分配要求栈大小是**编译期常量**，而任务表里的         */
/* stack_words 是运行期读出来的。折中做法是开一块精确大小的栈池，       */
/* 启动时按表的顺序切分给各任务。                                      */
/*                                                                     */
/* ⚠️ 这个常量必须等于表中 stack_words 之和（当前7552字 = 29.5 KB）。  */
/*    它无法由编译器自动推导，因此改为由 tests/unit/test_task_table.c   */
/*    **断言**二者相等 —— 一旦有人改了表却忘了改这里，单测会立刻失败，   */
/*    而不是等到运行期栈踩到别人。                                      */
/*                                                                     */
/*    历史：初值 6400（25 KB）来自 5.8 / 第 6 章的**估算**。首次上板后   */
/*    实测 DiagnosisTask 的栈高水位只剩 91/256 词（364 B），而它要做     */
/*    newlib-nano 的 printf —— 格式化一行的固定开销就有数百字节，        */
/*    1 KB 对这个任务是偏小的。后又将 MicroRosTask 提到 12 KB。         */
/*    估算让位于实测；指南 5.8 与第 6 章的任务表已同步更新。             */
/* ------------------------------------------------------------------ */
#define AMR_TASK_STACK_TOTAL_WORDS  7552u

/* ------------------------------------------------------------------ */
/* 任务描述                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    amr_wd_task_t id;          /**< 看门狗标识（唯一）                   */
    const char   *name;        /**< 任务名，同时用作 FreeRTOS 任务名      */
    uint32_t      period_ms;   /**< 周期；**0 表示事件驱动**，不用 vTaskDelayUntil */
    amr_time_us_t deadline_us; /**< 静默时限；0 表示不参与一级看门狗      */
    uint32_t      priority;    /**< FreeRTOS 优先级                       */
    uint32_t      stack_words; /**< ⚠️ 栈深单位是**字(4 字节)**，不是字节  */
} amr_task_desc_t;

/**
 * @brief 取任务表。
 * @param count 输出参数，可为 NULL；返回表的项数。
 * @return 只读的静态数组。
 */
const amr_task_desc_t *amr_task_table(size_t *count);

/**
 * @brief 按标识取单个任务描述。
 * @return 越界返回 NULL。
 */
const amr_task_desc_t *amr_task_desc(amr_wd_task_t id);

/**
 * @brief 累加所有任务的栈预算，单位**字**。
 *
 * 用于把"5.8 内存预算"变成可核对的数字，而不是文档里的一行承诺。
 */
uint32_t amr_task_stack_total_words(void);

#endif /* AMR_TASK_TABLE_H */
