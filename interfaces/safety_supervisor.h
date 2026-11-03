/**
 * @file    safety_supervisor.h
 * @brief   安全表决与故障锁存（纯 C，可在 PC 上单测）。
 *
 * 分层：interfaces/（L0）只放声明与纯数据结构，实现见
 *       services/safety/safety_supervisor.c。
 *
 * ===========================================================================
 * 它在安全脊柱里的位置（指南 5.1 要点 3）
 * ===========================================================================
 *
 *   急停 / 防撞条 / 限位 ──DI──► SafetyTask(1ms,最高优先级)
 *                                  ├─► 软件运动/方向门控
 *                                  ├─► 状态与本地灯光
 *                                  └─► RAM故障锁存（不承诺掉电保持）
 *
 * 本模块就是那个"表决"：把 8 路 DI 的**逻辑语义**汇成两个输出 ——
 * 「还允不允许动」和「哪些方向不允许」。它不读任何快照、不调用任何上层，
 * 它仍依赖MCU、RTOS和通讯停车。不能声称在软件卡死时独立成立；
 * STO/接触器及原车急停实际断能路径需硬件验证，见DEC-01 Q-01。
 *
 * 输入是**逻辑信号**（急停、前防撞、举升上限位…），不是 DI 通道号。
 * 通道号到逻辑信号的映射属于驱动层（drivers/safety_io），放在那里才能
 * 在"某组 ICOM 改接 0V"时只改参数、不改这里（见附录 C.4 固件注意事项 2）。
 *
 * ===========================================================================
 * 分级锁存（2026-09-28 决定）
 * ===========================================================================
 *
 * | 输入              | 动作                     | 是否锁存 |
 * | ----------------- | ------------------------ | -------- |
 * | 急停              | 撤销使能（全部方向）     | **锁存** |
 * | 前 / 后防撞条      | 撤销使能（全部方向）     | **锁存** |
 * | 举升上 / 下限位    | 只禁止该方向             | 不锁存   |
 * | 旋转限位（两个向） | 只禁止该方向             | 不锁存   |
 *
 * 为什么限位不锁存：举升一旦到顶就永远下不来，本身就是安全隐患。
 * 限位的正确语义是"**这个方向**不能再走"，机构走开后自然解除。
 *
 * 为什么急停/防撞要锁存：它们是"发生了危险事件"的记录，不能因为信号
 * 消失就当作没发生过 —— 必须有人确认现场之后显式清除。
 *
 * ===========================================================================
 * 一条关键约束：信号仍在时不许清除锁存
 * ===========================================================================
 *
 * amr_safety_clear() 会检查对应输入**当前是否仍然有效**，仍然有效则拒绝
 * 清除并返回 AMR_ERR_STATE。否则会出现"急停按钮还按着，却把它清掉了"，
 * 那就等于把锁存做成了摆设。
 */
#ifndef AMR_SAFETY_SUPERVISOR_H
#define AMR_SAFETY_SUPERVISOR_H

#include "amr_types.h"
#include "device_if.h"

/* ------------------------------------------------------------------ */
/* 逻辑安全信号                                                        */
/*                                                                     */
/* 顺序即数组下标，调用方按同一顺序填 active[]。                        */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_SSRC_ESTOP = 0,        /**< 急停（硬接点）                     */
    AMR_SSRC_BUMPER_FRONT,     /**< 前防撞条                           */
    AMR_SSRC_BUMPER_REAR,      /**< 后防撞条                           */
    AMR_SSRC_LIMIT_LIFT_UP,    /**< 举升上限位                         */
    AMR_SSRC_LIMIT_LIFT_DOWN,  /**< 举升下限位                         */
    AMR_SSRC_LIMIT_ARM_CW,     /**< 机构旋转限位（顺时针方向）         */
    AMR_SSRC_LIMIT_ARM_CCW,    /**< 机构旋转限位（逆时针方向）         */
    AMR_SSRC_COUNT
} amr_safety_src_t;

/* ------------------------------------------------------------------ */
/* 运动方向                                                            */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_MOVE_CHASSIS_FWD = 0,
    AMR_MOVE_CHASSIS_BACK,
    AMR_MOVE_CHASSIS_CW,
    AMR_MOVE_CHASSIS_CCW,
    AMR_MOVE_LIFT_UP,
    AMR_MOVE_LIFT_DOWN,
    AMR_MOVE_ARM_CW,
    AMR_MOVE_ARM_CCW,
    AMR_MOVE_COUNT
} amr_move_dir_t;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

/**
 * @brief 初始化：清空锁存与方向禁止，并置「尚未收到任何表决输入」状态。
 *
 * ⚠️ 初始化后 amr_safety_motion_enabled() 返回 **false**，直到至少调用过一次
 *    amr_safety_update()。理由与一级看门狗一致（见 watchdog_service.c）：
 *    "还没读到输入"与"输入说了可以动"是两件事，前者必须按不允许处理。
 *    本工程 IWDG 时限是秒级，而 SafetyTask 1ms 就会完成首次表决，
 *    所以不需要额外的启动宽限期。
 */
void amr_safety_init(void);
/** Task-context software emergency stop; latches until guarded IN03/remote
 * recovery. Does not impersonate the physical input or clear hardware latches. */
void amr_safety_soft_estop(void);

/** REQ-12: boot-time configuration, called after init and before tasks start.
 * required selects communication telemetry only; BMS never gates motion. */
void amr_safety_require_bms(bool required);
/** SafetyTask-only update, task context; online must include sample freshness.
 * Reconnection automatically restores reporting. No communication latch. */
void amr_safety_update_bms_online(bool online);
/** New fault-event generation, incremented even if a latched source retrips. */
uint32_t amr_safety_fault_generation(void);
/** Thread-safe query of the BMS gate only, independent of DI limits/ESTOP. */
bool amr_safety_bms_motion_allowed(void);
/** Current communication telemetry; not a motion permission or fault latch. */
bool amr_safety_bms_online(void);

/**
 * @brief 提交一次表决输入并更新状态。SafetyTask 每 1ms 调用一次。
 *
 * @param active 长度 AMR_SSRC_COUNT 的数组；true 表示该信号**当前有效**
 *               （已按各路的 active_level 归一化、并已消抖 —— 见 di_filter.h）
 * @return AMR_OK / AMR_ERR_PARAM（active 为 NULL）
 */
amr_rc_t amr_safety_update(const bool *active);

/** @brief 是否允许运动（急停/防撞未锁存时为 true）。 */
bool amr_safety_motion_enabled(void);

/** @brief 指定方向当前是否允许。 */
bool amr_safety_dir_allowed(amr_move_dir_t dir);

/** Local latches: ESTOP and BUMPER_*. BMS communication is telemetry only.
 * Limits are directional interlocks and are not fault bits. */
fault_bitmap_t amr_safety_faults(void);

/**
 * @brief 清除指定的锁存位（复位授权）。
 *
 * @param mask 要清除的故障位；只有本模块名下的位会被处理，其余忽略。
 * @return AMR_OK           已清除（或该位本就没置位）
 *         AMR_ERR_PARAM    mask == 0
 *         AMR_ERR_STATE    对应急停/防撞输入仍有效，拒绝整组清除。
 */
amr_rc_t amr_safety_clear(fault_bitmap_t mask);

/** @brief 查询某个逻辑输入当前是否有效（诊断用）。 */
bool amr_safety_src_active(amr_safety_src_t src);

/** @brief 本模块登记的故障位掩码（供 fault_manager 与自检核对）。 */
fault_bitmap_t amr_safety_owned_mask(void);

#endif /* AMR_SAFETY_SUPERVISOR_H */
