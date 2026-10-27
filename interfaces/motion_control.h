/**
 * @file    motion_control.h
 * @brief   L4 运动环契约 —— 命令快照 → 差速解算 → 两台驱动器目标值。
 *
 * 实现：`control/motion/motion_control.c`。
 *
 * ===========================================================================
 * 本层是**唯一**把"整车意图"翻译成"驱动器值"的地方
 * ===========================================================================
 *
 *   命令（`cmd_chassis_t`，mm/s、mrad/s）
 *     → `twist_to_drive()`（**镜像符号表在这里，且只在这里**）
 *       → `motor_device.set_target()`（原样发 RPDO3）
 *
 *   ⚠️ 中间不再插第二处符号处理。§6.3.6 那次教训（判据方向反了）说明：
 *      符号一旦有两处出处，现场表现就是"发前进、车原地打转"，而两处都看着对。
 *
 * ===========================================================================
 * ⚠️ 每一条"为什么没动"都必须有名字
 * ===========================================================================
 *
 *   现场看到的永远是同一句话：**轮子不转**。而它的可能原因有七八个：
 *   没收到命令、命令过期、安全未放行、命令没使能、模式不对、参数没实测、
 *   电机没使能、CAN 邮箱满……
 *   ⇒ 本层把"当前为什么没在发运动指令"记成一个**枚举**（见 `amr_motion_stop_t`），
 *     诊断行直接打印它。否则每次排查都只能靠挨个排除。
 *
 * ===========================================================================
 * ⚠️ 停车是**主动发 0**，不是"不发了"
 * ===========================================================================
 *
 *   驱动器会保持最后一次收到的设定值。所以任何一条停止路径都必须**显式发 0**；
 *   "停止发送"等于**保持上一次的速度继续跑**。
 *   本层在进入停止状态时立刻发 0，并在停止期间每 100 ms **轮转发一台**
 *   （两台各每 200 ms 一次；防的是"驱动器中途重启/掉使能又回来"，那时它
 *    手上没有 0）。轮转而非两台齐发，是因为 bxCAN 只有 3 个发送邮箱，
 *    每周期连发 4 帧必然溢出（2026-10-09 实测 fail ~50%）—— 见 motion_control.c。
 */
#ifndef AMR_MOTION_CONTROL_H
#define AMR_MOTION_CONTROL_H

#include "amr_types.h"

/** 停止原因 —— 诊断行直接打印，见文件头说明。 */
typedef enum {
    AMR_MOTION_STOP_NONE = 0,   /**< 正在发运动指令（没有停止原因） */
    AMR_MOTION_STOP_NO_CMD,     /**< 没有有效命令（从未写过 / 已过期 / ESTOP 锁存） */
    AMR_MOTION_STOP_SAFETY,     /**< 安全表决未放行 */
    AMR_MOTION_STOP_MODE,       /**< 命令模式不是速度模式 */
    AMR_MOTION_STOP_DISABLED,   /**< 命令里 enable = false */
    AMR_MOTION_STOP_NOT_READY,  /**< 电机未就绪（未使能 / 未上线 / 有故障） */
    AMR_MOTION_STOP_PARAM,      /**< 机械参数未实测或越界（拒绝拿 TBD 换算） */
    AMR_MOTION_STOP_BUSY        /**< 发送失败（非邮箱满/非未就绪的其他错误，兜底）。
                                    ⚠️ 邮箱满 AMR_ERR_BUSY 已单独处理：暂时保持、
                                    下拍重发，**不会**落到本枚举（2026-10-09）。 */
} amr_motion_stop_t;

/** 运动环状态快照（诊断用）。 */
typedef struct {
    bool             active;         /**< 运动环活动状态；BUSY时可保留旧状态。
                                         不能证明当前命令双侧提交成功，须看last_exec_seq。 */
    amr_motion_stop_t reason;        /**< 未激活的原因 */
    int32_t          drive[2];       /**< 最近一次算出的两台目标值（驱动器单位） */
    uint32_t         cmds;           /**< 累计发出的运动指令次数 */
    uint32_t         stops;          /**< 累计进入停止状态的次数 */
    amr_mm_t         odom_distance;  /**< 里程计：累计行进距离 */
    amr_mrad_t       odom_theta;     /**< 里程计：累计转角 */
    bool             odom_turn_ready;/**< 转角是否有效（需轮距；轮距未量到时为 false） */
    uint8_t          zero_submitted_mask; /**< Successful zero CAN submissions, bits L/R. */
    amr_time_us_t    zero_submitted_at[2];
} amr_motion_status_t;

/** @brief 清零本层状态（上电调用）。 */
void amr_motion_init(void);

/**
 * @brief 推进里程计 —— **由 CANopen 任务按反馈节拍调用**（1 ms）。
 *
 * 为什么单独一个入口：位置反馈由 CANopen 任务写入，里程计就该由**同一个任务**
 * 读出来推进。放到 5 ms 的运动任务里读，会读到**写到一半**的结构体
 * （`position_inc` 与 `velocity` 来自不同帧），差出来的位置跳变会直接进里程计。
 *
 * **单写入者**：全工程只允许 CANopen 任务调用。
 */
void amr_motion_update_odom(amr_time_us_t now);

/**
 * @brief 运动环周期（任务表里是 5 ms）。
 *
 * 读命令快照 → 判定 → 解算 → 下发；任一条判据不成立就**主动发 0** 并记下原因。
 */
void amr_motion_update(amr_time_us_t now);

/** @brief 取一份状态快照（诊断用）。 */
void amr_motion_read_status(amr_motion_status_t *out);

/** @brief 停止原因的短名（诊断行用，如 `"SAFETY"`）。未知值返回 `"?"`。 */
const char *amr_motion_stop_name(amr_motion_stop_t reason);

#endif /* AMR_MOTION_CONTROL_H */
