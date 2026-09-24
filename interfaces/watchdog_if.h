/**
 * @file    watchdog_if.h
 * @brief   看门狗的跨层契约 —— 任务标识、复位原因、时限。
 *
 * 依据 DEVELOPMENT_GUIDE.md「看门狗分三级，职责不混」：
 *
 *   一级  硬件 IWDG   只有 watchdog_service 喂狗，它汇总各任务健康位
 *                     任一任务超期 -> 停止喂狗 -> MCU 复位
 *   二级  任务级时限   各任务周期与栈高水位统计，超限只告警不动作
 *   三级  应用级故障   fault_manager 分级锁存，受控停车（不一定复位）
 *
 * 本文件属于一级与二级共用的契约，因此放在 interfaces/（L0），
 * 任何层都可以包含。
 */
#ifndef AMR_WATCHDOG_IF_H
#define AMR_WATCHDOG_IF_H

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 任务标识                                                            */
/*                                                                     */
/* 与 DEVELOPMENT_GUIDE.md 5.4 的任务表一一对应。顺序即数组下标，       */
/* 因此**只能在末尾追加**，不能插队或重排。                            */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_WD_SAFETY = 0,   /**< SafetyTask      1 ms   */
    AMR_WD_CANOPEN,      /**< CANopenTask     1 ms   */
    AMR_WD_MOTION,       /**< MotionTask      5 ms   */
    AMR_WD_MECHANISM,    /**< MechanismTask   5~10ms */
    AMR_WD_SUPERVISOR,   /**< SupervisorTask  10 ms  */
    AMR_WD_DEVICE,       /**< DevicePollTask  20~500ms */
    AMR_WD_DMX,          /**< DmxTask         20 ms  */
    AMR_WD_DIAG,         /**< DiagnosisTask   100 ms */
    /* ---- 以下为事件驱动任务：silence 是正常的，不参与一级看门狗 ---- */
    AMR_WD_MICROROS,     /**< MicroRosTask    事件驱动 */
    AMR_WD_STORAGE,      /**< StorageTask     事件触发 */
    AMR_WD_COUNT
} amr_wd_task_t;

/* ------------------------------------------------------------------ */
/* 复位原因位（读 RCC_CSR 后按位归类）                                 */
/* ------------------------------------------------------------------ */

#define AMR_RESET_POR        (1u << 0)   /**< 上电复位           */
#define AMR_RESET_PIN        (1u << 1)   /**< NRST 引脚复位      */
#define AMR_RESET_BOR        (1u << 2)   /**< 欠压复位           */
#define AMR_RESET_SOFTWARE   (1u << 3)   /**< 软件复位           */
#define AMR_RESET_IWDG       (1u << 4)   /**< 独立看门狗复位 ⚠️   */
#define AMR_RESET_WWDG       (1u << 5)   /**< 窗口看门狗复位     */
#define AMR_RESET_LOWPOWER   (1u << 6)   /**< 低功耗模式复位     */

/* ------------------------------------------------------------------ */
/* 契约函数                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief 取任务名（用于日志）。
 * @return 静态字符串；入参越界时返回 "?"。
 */
const char *amr_wd_task_name(amr_wd_task_t id);

/**
 * @brief 取任务的静默时限，单位 us。
 *
 * @return 0 表示该任务**不参与一级看门狗**（事件驱动任务：
 *         没有上报是常态，把它们纳入汇总会保证误复位）。
 */
amr_time_us_t amr_wd_deadline_us(amr_wd_task_t id);

#endif /* AMR_WATCHDOG_IF_H */
