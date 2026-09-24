/**
 * @file    state_snapshot.h
 * @brief   状态快照 —— 控制环向 ROS 上行的**唯一通道**。
 *
 * 架构约束（DEVELOPMENT_GUIDE.md 5.4 / 5.2）：
 *   - 每个数据块**只有一个写入者**，见下方 set_* 接口的归属注释；
 *   - 读者：L6 app_bridge 与诊断服务；
 *   - 上行发布**可以丢、可以慢，绝不允许反压控制环**。
 *
 * 写者归属（违反即为架构违规）：
 *   fsm         <- L5 vehicle_fsm
 *   chassis     <- L3 odometry
 *   bms         <- L4 汇聚（来自 L2 bms_device）
 *   safety      <- L4 safety_supervisor
 *   seq         <- L3 cmd_arbiter
 */
#ifndef AMR_STATE_SNAPSHOT_H
#define AMR_STATE_SNAPSHOT_H

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 整车状态机                                                          */
/* ------------------------------------------------------------------ */

typedef enum {
    FSM_INIT = 0,    /**< 上电初始化        */
    FSM_SELFTEST,    /**< 自检              */
    FSM_IDLE,        /**< 待机，未使能      */
    FSM_READY,       /**< 已使能，待命令    */
    FSM_RUNNING,     /**< 运动中            */
    FSM_CHARGING,    /**< 充电中（禁止运动）*/
    FSM_SAFE_STOP,   /**< 受控停车          */
    FSM_FAULT,       /**< 故障锁存          */
    FSM_STATE_CNT
} fsm_state_t;

/* ------------------------------------------------------------------ */
/* 各数据块                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    amr_mm_s_t  left;      /**< 左轮线速度   */
    amr_mm_s_t  right;     /**< 右轮线速度   */
    amr_mm_t    odom_x;    /**< 里程计 X     */
    amr_mm_t    odom_y;    /**< 里程计 Y     */
    amr_mrad_t  odom_yaw;  /**< 里程计航向   */
} state_chassis_t;

typedef struct {
    amr_mv_t      pack_mv;        /**< 电池组电压        */
    amr_ma_t      pack_ma;        /**< 电池组电流，+ 放电 / - 充电 */
    uint16_t      soc_permille;   /**< SOC，0～1000 千分比 */
    amr_mdegc_t   temp;           /**< 温度              */
    bool          charging;       /**< BMS 充电标志 Bit0 */
    bool          online;         /**< 通信在线          */
} state_bms_t;

typedef struct {
    uint16_t di_bits;   /**< 8 路 DI，bit0 <- IN00 */
    uint16_t do_bits;   /**< 8 路 DO 回读，bit0 <- OUT00 */
    bool     estop;     /**< 急停已触发 */
    bool     bumper_front;
    bool     bumper_rear;
} state_safety_t;

/* ------------------------------------------------------------------ */
/* 快照                                                                */
/* ------------------------------------------------------------------ */

typedef struct {
    amr_validity_t  validity;
    fsm_state_t     fsm;
    state_chassis_t chassis;
    state_bms_t     bms;
    state_safety_t  safety;
    uint32_t        last_rx_seq;    /**< 最后接收的命令序号 */
    uint32_t        last_exec_seq;  /**< 最后执行的命令序号 */
} state_snapshot_t;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

void state_snapshot_init(void);

/** @brief 写入整车状态。唯一写入者：L5 vehicle_fsm。 */
void state_snapshot_set_fsm(fsm_state_t s);

/** @brief 写入底盘与里程计。唯一写入者：L3 odometry。 */
void state_snapshot_set_chassis(const state_chassis_t *c);

/** @brief 写入 BMS 汇总。唯一写入者：L4（来自 bms_device）。 */
void state_snapshot_set_bms(const state_bms_t *b);

/** @brief 写入安全输入状态。唯一写入者：L4 safety_supervisor。 */
void state_snapshot_set_safety(const state_safety_t *s);

/** @brief 写入命令执行进度。唯一写入者：L3 cmd_arbiter。 */
void state_snapshot_set_seq(uint32_t last_rx, uint32_t last_exec);

/** @brief 读取一份一致的状态副本（读者：L6 与诊断）。 */
void state_snapshot_read(state_snapshot_t *out);

/** @brief 刷新有效性时间戳（由单一汇聚点每个控制周期调用一次）。 */
void state_snapshot_refresh(amr_time_us_t now, amr_time_us_t ttl);

#endif /* AMR_STATE_SNAPSHOT_H */
