/**
 * @file    device_if.h
 * @brief   设备抽象层契约 —— 设备驱动 ops 表、故障位域与模块生命周期。
 *
 * 两个借鉴：ODrive（每个模块 update() + 错误位域，故障向上聚合）与
 * ros2_canopen（主驱动/代理驱动分层，硬件接口只做状态读写）。
 * 见 DEVELOPMENT_GUIDE.md 5.6 与 5.9。
 *
 * 约束：
 *   - 驱动层**不直接修改整车状态机**，只能上报故障位；
 *   - ops 表由上层在初始化时绑定，驱动内部不得反向调用上层；
 *   - 所有 update() **不得阻塞**，ISR 不参与任何 ops 调用。
 */
#ifndef AMR_DEVICE_IF_H
#define AMR_DEVICE_IF_H

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 故障位域                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief 故障位域。每个模块只允许置位自己名下的 bit，
 *        由 L4 fault_manager 统一解释、分级、锁存与复位。
 */
typedef uint32_t fault_bitmap_t;

#define FAULT_BIT_NONE              (0u)

/* --- 0～7：安全输入（唯一置位者：L4 safety_supervisor） --- */
#define FAULT_BIT_ESTOP             (1u << 0)
#define FAULT_BIT_BUMPER_FRONT      (1u << 1)
#define FAULT_BIT_BUMPER_REAR       (1u << 2)
#define FAULT_BIT_LIMIT_LIFT_UP     (1u << 3)
#define FAULT_BIT_LIMIT_LIFT_DOWN   (1u << 4)
#define FAULT_BIT_LIMIT_ROTATE      (1u << 5)
#define FAULT_BIT_DO_READBACK       (1u << 6)  /**< DO 输出回读不符 */
#define FAULT_BIT_SAFETY_INTERNAL   (1u << 7)

/* --- 8～15：CAN / 电机（唯一置位者：L1 canopen_stack + L2 motor_device） --- */
#define FAULT_BIT_CAN_BUSOFF        (1u << 8)
#define FAULT_BIT_CAN_TX_TIMEOUT    (1u << 9)
#define FAULT_BIT_MOTOR_OFFLINE     (1u << 10)
#define FAULT_BIT_MOTOR_EMCY        (1u << 11)
#define FAULT_BIT_MOTOR_CIA402      (1u << 12)  /**< 状态机异常迁移 */
#define FAULT_BIT_MOTOR_OVERRUN     (1u << 13)  /**< 跟随误差超限   */
/**
 * **发了停止命令、三级都试过、仍未确认停下。**
 *
 * 2026-10-09 新增。旋转 / 顶升**没有急停硬回路**（驱动器主电源无独立接触器）
 * ⇒ 软件是它们唯一的停止手段 ⇒ **"我试过了但没停下来"必须是一个显式状态**，
 * 否则上层分不清"停住了"和"我发过命令了" —— 而那正是两次失控的共同点。
 */
#define FAULT_BIT_MOTOR_STOP_UNCONFIRMED (1u << 14)

/* --- 16～23：机构与电池（BMS_OFFLINE由安全监督置位，其余由设备层置位） --- */
#define FAULT_BIT_LIFT_TIMEOUT      (1u << 16)
#define FAULT_BIT_ROTATE_TIMEOUT    (1u << 17)
#define FAULT_BIT_BMS_OFFLINE       (1u << 18) /**< Reserved legacy bit, no longer raised. */
#define FAULT_BIT_BMS_PROTECT       (1u << 19)
#define FAULT_BIT_BMS_OVERTEMP      (1u << 20)
#define FAULT_BIT_CHARGE_STUCK      (1u << 21)
#define FAULT_BIT_BMS_LOW_SOC       (1u << 22) /**< Reserved former SOC latch; no longer raised by STM32. */

/* --- 24～31：链路与系统（唯一置位者：L6 app_bridge / L4） --- */
#define FAULT_BIT_LINK_LOST         (1u << 24)  /**< agent 断连 */
#define FAULT_BIT_CMD_TIMEOUT       (1u << 25)  /**< 命令超时   */
#define FAULT_BIT_PARAM_CRC         (1u << 26)
#define FAULT_BIT_STORAGE_IO        (1u << 27)
#define FAULT_BIT_TASK_OVERRUN      (1u << 28)  /**< 任务超期   */
#define FAULT_BIT_INTERNAL          (1u << 31)
#define FAULT_BIT_SOFT_ESTOP        (1u << 29) /**< RK software emergency-stop latch. */
#define FAULT_BIT_CRITICAL_MASK     (FAULT_BIT_ESTOP | FAULT_BIT_SOFT_ESTOP | FAULT_BIT_CAN_BUSOFF | \
                                     FAULT_BIT_MOTOR_EMCY | FAULT_BIT_BMS_PROTECT)

/* ------------------------------------------------------------------ */
/* 设备公共状态                                                        */
/* ------------------------------------------------------------------ */

typedef struct {
    bool     online;          /**< 通信在线                 */
    amr_time_us_t last_seen;  /**< 最近一次成功通信的时刻   */
    uint32_t comm_err_cnt;    /**< 累计通信错误次数（诊断用）*/
    fault_bitmap_t faults;    /**< 本设备故障位              */
} device_health_t;

/* ------------------------------------------------------------------ */
/* 模块生命周期（对应 5.9 借鉴的 Component 模型）                      */
/* ------------------------------------------------------------------ */

typedef struct {
    const char *name;
    /** 上电初始化一次。失败须返回非 AMR_OK，不得自行掩盖。 */
    amr_rc_t (*init)(void);
    /** 周期调用。**不得阻塞**，内部耗时须远小于调用周期。 */
    amr_rc_t (*update)(void);
    /** 返回本模块故障位域，0 表示正常。只读，不产生副作用。 */
    fault_bitmap_t (*get_fault)(void);
    /** 进入安全态时的兜底动作（切断输出、置安全位）。可缺省。 */
    void (*on_enter_safe)(void);
} module_ops_t;

/** ops 表缺省值，供各模块静态初始化使用。 */
#define MODULE_OPS_INIT(nm, i, u, g, s) \
    { (nm), (i), (u), (g), (s) }

#endif /* AMR_DEVICE_IF_H */
