/**
 * @file    watchdog_service.c
 * @brief   一级看门狗的健康位汇总实现（纯 C，可在 PC 上单测）。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。所有平台能力都经 interfaces/ 抽象获得。
 */
#include "watchdog_service.h"

#include "critical.h"

/* ------------------------------------------------------------------ */
/* 时限表                                                              */
/*                                                                     */
/* 取值为「任务周期的若干倍」，而不是等于周期本身：周期性抖动、          */
/* 一次稍长的计算、或调度器被高优先级任务短暂压制，都不应该触发复位。    */
/* 但也不能给太宽 —— 时限本质上是我们对"最长可接受失联时间"的承诺。     */
/*                                                                     */
/* 依据 5.4 的任务周期表：                                             */
/*   1 ms 周期 -> 10 ms      (10 期)                                    */
/*   5 ms 周期 -> 25 ms      (5 期)                                     */
/*   10 ms 周期 -> 50 ms     (5 期)                                     */
/*   20 ms 周期 -> 100 ms    (5 期)                                     */
/*   100 ms 周期 -> 500 ms   (5 期)                                     */
/*   500 ms 周期 -> 1500 ms  (3 期)                                     */
/*                                                                     */
/* ⚠️ deadline = 0 表示**事件驱动任务，不参与一级看门狗**。              */
/*    MicroRosTask / StorageTask 的静默是正常状态，纳入汇总等于保证复位。 */
/* ------------------------------------------------------------------ */

static const amr_time_us_t s_deadline_us[AMR_WD_COUNT] = {
    [AMR_WD_SAFETY]     =   10000u,   /*  10 ms */
    [AMR_WD_CANOPEN]    =   10000u,   /*  10 ms */
    [AMR_WD_MOTION]     =   25000u,   /*  25 ms */
    [AMR_WD_MECHANISM]  =   50000u,   /*  50 ms */
    [AMR_WD_SUPERVISOR] =   50000u,   /*  50 ms */
    [AMR_WD_DEVICE]     = 1500000u,   /*   1.5 s */
    [AMR_WD_DMX]        =  100000u,   /* 100 ms */
    [AMR_WD_DIAG]       =  500000u,   /* 500 ms */
    /* 事件驱动：显式写 0，避免"漏填默认成 0"被误当成有意为之 */
    [AMR_WD_MICROROS]   =       0u,
    [AMR_WD_STORAGE]    =       0u,
};

static const char *const s_task_name[AMR_WD_COUNT] = {
    [AMR_WD_SAFETY]     = "safety",
    [AMR_WD_CANOPEN]    = "canopen",
    [AMR_WD_MOTION]     = "motion",
    [AMR_WD_MECHANISM]  = "mechanism",
    [AMR_WD_SUPERVISOR] = "supervisor",
    [AMR_WD_DEVICE]     = "device",
    [AMR_WD_DMX]        = "dmx",
    [AMR_WD_DIAG]       = "diag",
    [AMR_WD_MICROROS]   = "microros",
    [AMR_WD_STORAGE]    = "storage",
};

/* ------------------------------------------------------------------ */
/* 健康位表                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    amr_time_us_t last_alive_us;  /**< 最近一次上报时刻            */
    bool          ever_alive;     /**< 是否至少上报过一次          */
    uint32_t      reports;        /**< 上报累计次数                */
    uint32_t      late_count;     /**< 被判超期的累计次数          */
} wd_slot_t;

static wd_slot_t s_slot[AMR_WD_COUNT];
static uint32_t  s_unhealthy_count;

/* ------------------------------------------------------------------ */
/* 契约函数实现                                                        */
/* ------------------------------------------------------------------ */

const char *amr_wd_task_name(amr_wd_task_t id)
{
    if ((unsigned)id >= (unsigned)AMR_WD_COUNT) {
        return "?";
    }
    return s_task_name[id];
}

amr_time_us_t amr_wd_deadline_us(amr_wd_task_t id)
{
    if ((unsigned)id >= (unsigned)AMR_WD_COUNT) {
        return 0u;
    }
    return s_deadline_us[id];
}

/* ------------------------------------------------------------------ */
/* 内部判定                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief 单个任务当前是否在时限内。
 *
 * "从未上报"也算不合格 —— 这正是启动阶段的行为：
 * 任务全部上报之前不允许喂狗。因为任务在调度器启动后几毫秒内就会完成
 * 首次上报，而 IWDG 时限是秒级，所以不需要额外的"启动宽限期"。
 * 反过来，如果某个任务启动即卡死，系统会在 IWDG 超时后复位 —— 这是对的。
 */
static bool slot_ok(const wd_slot_t *s, amr_time_us_t deadline, amr_time_us_t now)
{
    if (!s->ever_alive) {
        return false;
    }
    /* 回绕安全：amr_time_diff 用无符号减法，跨过 71 分钟回绕点仍然正确 */
    return amr_time_diff(now, s->last_alive_us) <= deadline;
}

/* ------------------------------------------------------------------ */
/* 对外接口                                                            */
/* ------------------------------------------------------------------ */

void watchdog_service_init(void)
{
    unsigned i;

    amr_critical_enter();
    for (i = 0u; i < (unsigned)AMR_WD_COUNT; i++) {
        s_slot[i].last_alive_us = 0u;
        s_slot[i].ever_alive    = false;
        s_slot[i].reports       = 0u;
        s_slot[i].late_count    = 0u;
    }
    s_unhealthy_count = 0u;
    amr_critical_exit();
}

amr_rc_t watchdog_service_alive(amr_wd_task_t id, amr_time_us_t now)
{
    if ((unsigned)id >= (unsigned)AMR_WD_COUNT) {
        return AMR_ERR_PARAM;
    }
    /* 事件驱动任务没有时限，上报也无从判定，因此明确拒绝，
       避免调用方误以为"报了就受看门狗保护了"。 */
    if (s_deadline_us[id] == 0u) {
        return AMR_ERR_PARAM;
    }

    amr_critical_enter();
    s_slot[id].last_alive_us = now;
    s_slot[id].ever_alive    = true;
    if (s_slot[id].reports < UINT32_MAX) {
        s_slot[id].reports++;
    }
    amr_critical_exit();

    return AMR_OK;
}

bool watchdog_service_check(amr_time_us_t now)
{
    unsigned i;
    bool healthy = true;

    amr_critical_enter();

    for (i = 0u; i < (unsigned)AMR_WD_COUNT; i++) {
        if (s_deadline_us[i] == 0u) {
            continue;   /* 事件驱动任务：不参与一级看门狗 */
        }
        if (!slot_ok(&s_slot[i], s_deadline_us[i], now)) {
            healthy = false;
            if (s_slot[i].late_count < UINT32_MAX) {
                s_slot[i].late_count++;
            }
        }
    }

    if (!healthy && s_unhealthy_count < UINT32_MAX) {
        s_unhealthy_count++;
    }

    amr_critical_exit();

    return healthy;
}

amr_wd_task_t watchdog_service_first_late(amr_time_us_t now)
{
    unsigned i;
    amr_wd_task_t found = AMR_WD_COUNT;

    amr_critical_enter();
    for (i = 0u; i < (unsigned)AMR_WD_COUNT; i++) {
        if (s_deadline_us[i] == 0u) {
            continue;
        }
        if (!slot_ok(&s_slot[i], s_deadline_us[i], now)) {
            found = (amr_wd_task_t)i;
            break;
        }
    }
    amr_critical_exit();

    return found;
}

uint32_t watchdog_service_unhealthy_count(void)
{
    uint32_t v;

    amr_critical_enter();
    v = s_unhealthy_count;
    amr_critical_exit();

    return v;
}

uint32_t watchdog_service_late_count(amr_wd_task_t id)
{
    uint32_t v;

    if ((unsigned)id >= (unsigned)AMR_WD_COUNT) {
        return 0u;
    }

    amr_critical_enter();
    v = s_slot[id].late_count;
    amr_critical_exit();

    return v;
}

uint32_t watchdog_service_report_count(amr_wd_task_t id)
{
    uint32_t v;

    if ((unsigned)id >= (unsigned)AMR_WD_COUNT) {
        return 0u;
    }

    amr_critical_enter();
    v = s_slot[id].reports;
    amr_critical_exit();

    return v;
}
