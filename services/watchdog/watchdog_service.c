/**
 * @file    watchdog_service.c
 * @brief   一级看门狗的健康位汇总实现（纯 C，可在 PC 上单测）。
 *
 * 时限与任务名**不在本文件定义** —— 它们是任务表（interfaces/task_table.h）
 * 的字段，由 services/task_table/task_table.c 提供 amr_wd_deadline_us() 与
 * amr_wd_task_name()。这样"任务周期"和"看门狗时限"只有一个来源，
 * 改任务节奏时不会漏掉看门狗。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。
 */
#include "watchdog_service.h"
#include "trace_history.h"

#include "critical.h"
#include "task_table.h"
#include <string.h>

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
static volatile amr_wd_first_late_t s_first_late_record;
static amr_wd_diag_trace_t s_diag_trace;
static uint32_t s_trace_payload[4+AMR_WD_COUNT*5+10];
_Static_assert(sizeof(s_trace_payload)<=376,"Watchdog evidence exceeds frozen payload capacity");
_Static_assert(AMR_WD_COUNT<=32,"deadline evidence mask capacity");

void watchdog_service_first_late_read(amr_wd_first_late_t *out)
{
    if(out==NULL)return;
    amr_critical_enter();*out=s_first_late_record;amr_critical_exit();
}
void watchdog_service_diag_phase(amr_wd_diag_phase_t phase,amr_time_us_t now)
{
    if((unsigned)phase>(unsigned)AMR_WD_DIAG_END)return;
    amr_critical_enter();
    if(phase==AMR_WD_DIAG_BEGIN){
        if(s_diag_trace.seen){
            const uint32_t interval=amr_time_diff(now,s_diag_trace.begin_us);
            if(interval>s_diag_trace.max_start_interval_us)s_diag_trace.max_start_interval_us=interval;
        }
        s_diag_trace.begin_us=now;s_diag_trace.running=s_diag_trace.seen=true;
        if(s_diag_trace.cycles<UINT32_MAX)++s_diag_trace.cycles;
    }else if(phase==AMR_WD_DIAG_END && s_diag_trace.running){
        s_diag_trace.end_us=now;s_diag_trace.running=false;
        s_diag_trace.last_duration_us=amr_time_diff(now,s_diag_trace.begin_us);
        if(s_diag_trace.last_duration_us>s_diag_trace.max_duration_us)
            s_diag_trace.max_duration_us=s_diag_trace.last_duration_us;
    }
    s_diag_trace.phase=(uint32_t)phase;s_diag_trace.phase_at_us=now;
    amr_critical_exit();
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
 *
 * ⚠️ 但判定**结果**与**记账**是两件事，见 watchdog_service_check()：
 *    "尚未上报"与"已经超期"都导致不喂狗，却只有后者该计入 late/unhealthy。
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
    s_first_late_record.valid=false;
    memset(&s_diag_trace,0,sizeof s_diag_trace);
    amr_critical_exit();
}

amr_rc_t watchdog_service_alive(amr_wd_task_t id, amr_time_us_t now)
{
    if ((unsigned)id >= (unsigned)AMR_WD_COUNT) {
        return AMR_ERR_PARAM;
    }
    /* 事件驱动任务没有时限，上报也无从判定，因此明确拒绝，
       避免调用方误以为"报了就受看门狗保护了"。 */
    if (amr_wd_deadline_us(id) == 0u) {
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
    bool all_started = true;   /**< 受监督任务是否都已完成首次上报 */
    bool any_late    = false;  /**< 是否有任务**真的**超期            */
    uint32_t late_mask=0u,never_mask=0u;

    amr_critical_enter();

    for (i = 0u; i < (unsigned)AMR_WD_COUNT; i++) {
        const amr_time_us_t deadline = amr_wd_deadline_us((amr_wd_task_t)i);

        if (deadline == 0u) {
            continue;   /* 事件驱动任务：不参与一级看门狗 */
        }

        if (!s_slot[i].ever_alive) {
            /* 启动瞬态：还没上报过。必须禁止喂狗（见 slot_ok 的说明），
               但**不记账** —— 它不是"超期"。
               把它算进 late/unhealthy，会让 unhealthy_count() 每次上电都
               必然 ≥1，而该计数的定义是"只要非零就说明系统曾濒临复位"，
               于是一个本该最灵敏的告警被启动瞬态永久污染、彻底失效。
               实测依据：首次上板后 wd_bad 恒为 1。 */
            all_started = false;
            never_mask|=UINT32_C(1)<<i;
            continue;
        }

        /* 走到这里说明已上报过，因此 slot_ok 为假就等价于"超期"。 */
        if (!slot_ok(&s_slot[i], deadline, now)) {
            any_late = true;
            late_mask|=UINT32_C(1)<<i;
            if (s_slot[i].late_count < UINT32_MAX) {
                s_slot[i].late_count++;
            }
        }
    }

    /* 只有真正的超期才算"濒临复位"。 */
    if (any_late && s_unhealthy_count < UINT32_MAX) {
        s_unhealthy_count++;
    }
    if(any_late && !s_first_late_record.valid){
        s_first_late_record.version=1;
        s_first_late_record.check_now_us=now;
        s_first_late_record.late_mask=late_mask;
        s_first_late_record.never_started_mask=never_mask;
        s_first_late_record.unhealthy_count=s_unhealthy_count;
        for(i=0u;i<(unsigned)AMR_WD_COUNT;++i){
            s_first_late_record.slots[i].last_alive_us=s_slot[i].last_alive_us;
            s_first_late_record.slots[i].reports=s_slot[i].reports;
            s_first_late_record.slots[i].late_count=s_slot[i].late_count;
            s_first_late_record.slots[i].ever_alive=s_slot[i].ever_alive;
            s_first_late_record.slots[i].deadline_us=amr_wd_deadline_us((amr_wd_task_t)i);
        }
        s_first_late_record.diag=s_diag_trace;
        s_first_late_record.valid=true;
        s_trace_payload[0]=now;s_trace_payload[1]=late_mask;
        s_trace_payload[2]=never_mask;s_trace_payload[3]=s_unhealthy_count;
        for(i=0u;i<(unsigned)AMR_WD_COUNT;i++){
            const unsigned at=4+i*5;
            s_trace_payload[at]=s_slot[i].last_alive_us;s_trace_payload[at+1]=s_slot[i].reports;
            s_trace_payload[at+2]=s_slot[i].late_count;s_trace_payload[at+3]=amr_wd_deadline_us((amr_wd_task_t)i);
            s_trace_payload[at+4]=s_slot[i].ever_alive;
        }
        const unsigned at=4+AMR_WD_COUNT*5;
        s_trace_payload[at]=s_diag_trace.phase;s_trace_payload[at+1]=s_diag_trace.phase_at_us;
        s_trace_payload[at+2]=s_diag_trace.begin_us;s_trace_payload[at+3]=s_diag_trace.end_us;
        s_trace_payload[at+4]=s_diag_trace.last_duration_us;s_trace_payload[at+5]=s_diag_trace.max_duration_us;
        s_trace_payload[at+6]=s_diag_trace.max_start_interval_us;s_trace_payload[at+7]=s_diag_trace.cycles;
        s_trace_payload[at+8]=s_diag_trace.running;s_trace_payload[at+9]=s_diag_trace.seen;
        amr_trace_freeze(AMR_TRACE_WATCHDOG,s_trace_payload,sizeof(s_trace_payload),now);
    }

    amr_critical_exit();

    return (all_started && !any_late);
}

amr_wd_task_t watchdog_service_first_late(amr_time_us_t now)
{
    unsigned i;
    amr_wd_task_t found = AMR_WD_COUNT;

    amr_critical_enter();
    for (i = 0u; i < (unsigned)AMR_WD_COUNT; i++) {
        const amr_time_us_t deadline = amr_wd_deadline_us((amr_wd_task_t)i);

        if (deadline == 0u) {
            continue;
        }
        if (!slot_ok(&s_slot[i], deadline, now)) {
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
