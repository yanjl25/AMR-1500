/**
 * @file    watchdog_service.h
 * @brief   一级看门狗的健康位汇总 —— **全系统唯一的喂狗决策者**。
 *
 * 放在 interfaces/ 而非 services/ 的原因：amr_core 只暴露 interfaces/ 作为
 * 包含路径（见 firmware/CMakeLists.txt），实现放 services/、契约放这里，
 * 与 cmd_snapshot / state_snapshot 保持同一约定。
 *
 * 设计要点（对应 DEVELOPMENT_GUIDE.md「实时要求」的一条硬性规定）：
 *
 *   「看门狗**不得由单一周期任务无条件喂狗**，必须经过健康位汇总。」
 *
 * 因此本模块只回答一个问题：**现在允许喂狗吗？**
 * 它自己**不碰硬件** —— 真正的喂狗动作由 SupervisorTask 在得到许可后执行。
 * 这样切分带来两个好处：
 *   1. 判定逻辑是纯 C，能在 PC 上完整单测（含边界与回绕）；
 *   2. 喂狗这个副作用只有一个调用点，不可能被旁路。
 *
 * 为什么"无条件喂狗"是危险的：如果喂狗者只证明自己活着，那么任何**其它**
 * 任务卡死时系统照常运行 —— 看门狗退化成一个只检测"调度器还在转"的摆设，
 * 而调度器恰恰是最不容易坏的部分。
 */
#ifndef AMR_WATCHDOG_SERVICE_H
#define AMR_WATCHDOG_SERVICE_H

#include "watchdog_if.h"

typedef enum {
    AMR_WD_DIAG_IDLE, AMR_WD_DIAG_BEGIN, AMR_WD_DIAG_LED,
    AMR_WD_DIAG_BUTTON, AMR_WD_DIAG_LOG_DUMP, AMR_WD_DIAG_FAULT_LOG,
    AMR_WD_DIAG_TEXT, AMR_WD_DIAG_END
} amr_wd_diag_phase_t;
typedef struct {
    uint32_t phase, phase_at_us, begin_us, end_us;
    uint32_t last_duration_us, max_duration_us, max_start_interval_us, cycles;
    bool running, seen;
} amr_wd_diag_trace_t;
typedef struct {
    uint32_t last_alive_us, reports, late_count, deadline_us;
    bool ever_alive;
} amr_wd_frozen_slot_t;
typedef struct {
    uint32_t version, check_now_us, late_mask, never_started_mask, unhealthy_count;
    amr_wd_frozen_slot_t slots[AMR_WD_COUNT];
    amr_wd_diag_trace_t diag;
    bool valid;
} amr_wd_first_late_t;

/* Task-context bounded RAM evidence only; never feeds or changes health.
 * First counted deadline failure is immutable until boot-only init. Ordinary
 * not-yet-started boot checks do not consume it. Readers copy under the lock. */
void watchdog_service_first_late_read(amr_wd_first_late_t *out);
void watchdog_service_diag_phase(amr_wd_diag_phase_t phase, amr_time_us_t now);

/**
 * @brief 初始化健康位表。必须在启动受监督任务之前调用。
 */
void watchdog_service_init(void);

/**
 * @brief 任务上报"我还活着"。每个受监督任务在每轮循环里调用一次。
 *
 * ⚠️ 必须由**任务自己**在任务上下文调用，不能由监督者代填 ——
 *    代填等于把健康位变成"监督者相信它活着"，判定就失去意义了。
 *
 * @param id   任务标识
 * @param now  当前时刻（由调用方提供，便于单测注入）
 * @return AMR_OK；id 越界、或该任务为事件驱动（无时限）时返回 AMR_ERR_PARAM。
 */
amr_rc_t watchdog_service_alive(amr_wd_task_t id, amr_time_us_t now);

/**
 * @brief 汇总判定：现在是否允许喂狗。
 *
 * @param now 当前时刻
 * @return true  所有受监督任务都在时限内 -> 允许喂狗
 *         false 存在超期或从未上报的任务 -> **禁止喂狗**
 */
bool watchdog_service_check(amr_time_us_t now);

/**
 * @brief 找出第一个超期的任务（诊断用，便于日志指出是谁拖垮了系统）。
 * @return 标识为 AMR_WD_COUNT 表示当前全部健康。
 */
amr_wd_task_t watchdog_service_first_late(amr_time_us_t now);

/**
 * @brief 取累计的"判定为不健康"次数。
 *
 * 这个数字很关键：只要它非零，就说明系统**曾经濒临复位**。
 * 即使最终没有复位成功，也必须记录并上报。
 *
 * ⚠️ 只统计**真的超期**。启动阶段"任务尚未全部上报"虽然同样禁止喂狗，
 *    但不计入这里 —— 那是每次上电都会出现的正常瞬态，计进去会让本告警
 *    永远非零。要观察启动进度请用 report_count()/first_late()。
 */
uint32_t watchdog_service_unhealthy_count(void);

/** @brief 取某个任务被判定为超期的累计次数（诊断用）。 */
uint32_t watchdog_service_late_count(amr_wd_task_t id);

/** @brief 取某个任务的上报累计次数（二级监督：掉到 0 即为可疑）。 */
uint32_t watchdog_service_report_count(amr_wd_task_t id);

#endif /* AMR_WATCHDOG_SERVICE_H */
