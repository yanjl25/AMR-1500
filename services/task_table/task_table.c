/**
 * @file    task_table.c
 * @brief   任务清单的实现（纯 C，可在 PC 上单测）。
 *
 * 本文件同时实现 watchdog_if.h 里的两个访问器 —— 因为"任务的静默时限"
 * 本质上是任务表的一个字段，放在这里才不会有第二份定义。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。
 */
#include "task_table.h"

/* ------------------------------------------------------------------ */
/* 任务表                                                              */
/*                                                                     */
/* 字段来源：                                                          */
/*   周期与栈  -> DEVELOPMENT_GUIDE.md 5.4 任务划分表                   */
/*   优先级    -> 速率单调分配，见 task_table.h 的说明                   */
/*   时限      -> 周期的若干倍（见下方注释），不取"恰好等于周期"          */
/*                                                                     */
/* ⚠️ 事件驱动任务（MicroRosTask / StorageTask）的 period 与 deadline    */
/*    都必须是 0：它们的静默是正常状态。纳入一级看门狗等于保证误复位。    */
/* ------------------------------------------------------------------ */

static const amr_task_desc_t s_tasks[] = {
    /* id,                    name,          period, deadline,   prio,                 stack_words */
    { AMR_WD_SAFETY,     "safety",       1u,     10000u,   AMR_PRIO_SAFETY,     256u  },  /*  1 KB */
    { AMR_WD_CANOPEN,    "canopen",      1u,     10000u,   AMR_PRIO_CANOPEN,    512u  },  /*  2 KB */
    { AMR_WD_MOTION,     "motion",       5u,     25000u,   AMR_PRIO_MOTION,     512u  },  /*  2 KB */
    { AMR_WD_MECHANISM,  "mechanism",   10u,     50000u,   AMR_PRIO_MECHANISM,  512u  },  /*  2 KB */
    { AMR_WD_SUPERVISOR, "supervisor",  10u,     50000u,   AMR_PRIO_SUPERVISOR, 512u  },  /*  2 KB */
    { AMR_WD_DEVICE,     "device",     100u,    500000u,   AMR_PRIO_DEVICE,     768u  },  /* 3 KB：BMS解析+LwIP实测余量 */
    { AMR_WD_DMX,        "dmx",         20u,    100000u,   AMR_PRIO_DMX,        256u  },  /*  1 KB */
    { AMR_WD_DIAG,       "diag",       100u,    500000u,   AMR_PRIO_DIAG,       640u  },  /* 2.5 KB: demo minimum was only 208 B. */

    /* ---- 事件驱动：period 与 deadline 均为 0 ---- */
    { AMR_WD_MICROROS,   "microros",     0u,         0u,   AMR_PRIO_MICROROS,  3072u  },  /* 12 KB */
    { AMR_WD_STORAGE,    "storage",      0u,         0u,   AMR_PRIO_STORAGE,    512u  },  /*  2 KB */
};

#define AMR_TASK_COUNT (sizeof(s_tasks) / sizeof(s_tasks[0]))

/* ------------------------------------------------------------------ */
/* 时限取值的理由                                                      */
/*                                                                     */
/* 不取"恰好等于周期"：周期性抖动、一次稍长的计算、被高优先级任务短暂     */
/* 压制，这些都不该触发复位。但也不能给太宽 —— 时限本质上是系统对        */
/* "最长可接受失联时间"的承诺。                                        */
/*                                                                     */
/*   1 ms   -> 10 ms    （10 期）安全与 CANopen 是安全相关环，最紧        */
/*   5 ms   -> 25 ms    （ 5 期）                                       */
/*   10 ms  -> 50 ms    （ 5 期）                                       */
/*   20 ms  -> 100 ms   （ 5 期）                                       */
/*   100 ms -> 500 ms   （ 5 期）BMS 走 485，单次轮询本身就可能较慢       */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* 查询接口                                                            */
/* ------------------------------------------------------------------ */

const amr_task_desc_t *amr_task_table(size_t *count)
{
    if (count != NULL) {
        *count = AMR_TASK_COUNT;
    }
    return s_tasks;
}

const amr_task_desc_t *amr_task_desc(amr_wd_task_t id)
{
    size_t i;

    for (i = 0u; i < AMR_TASK_COUNT; i++) {
        if (s_tasks[i].id == id) {
            return &s_tasks[i];
        }
    }
    return NULL;
}

uint32_t amr_task_stack_total_words(void)
{
    uint32_t total = 0u;
    size_t   i;

    for (i = 0u; i < AMR_TASK_COUNT; i++) {
        total += s_tasks[i].stack_words;
    }
    return total;
}

/* ------------------------------------------------------------------ */
/* watchdog_if.h 的两个访问器                                          */
/*                                                                     */
/* 实现在这里而不是 watchdog_service.c：时限是任务表的字段，            */
/* 放在服务里就会出现第二份定义，正是这张表要消除的东西。               */
/* ------------------------------------------------------------------ */

const char *amr_wd_task_name(amr_wd_task_t id)
{
    const amr_task_desc_t *d = amr_task_desc(id);

    return (d != NULL) ? d->name : "?";
}

amr_time_us_t amr_wd_deadline_us(amr_wd_task_t id)
{
    const amr_task_desc_t *d = amr_task_desc(id);

    /* 查不到时返回 0 —— 与"事件驱动、不参与看门狗"同义。
       这是刻意的保守选择：未知任务绝不能被当成"必须上报"。 */
    return (d != NULL) ? d->deadline_us : 0u;
}
