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
    FSM_CHARGING,    /**< 充电中（底盘可运动，举升/托盘旋转暂停）*/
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

/** 实际速度独立源；不与里程计或控制目标共用有效性。 */
typedef struct {
    int32_t left, right, linear, angular;
    bool sampled, converted;
    amr_time_us_t stamp, left_stamp, right_stamp;
} state_drive_velocity_t;
typedef struct {
    int32_t x,y,yaw; /**< mm, mm, mrad; startup local frame, +x forward/+y left. */
    bool sampled,continuous;
    amr_time_us_t stamp,left_stamp,right_stamp;
    uint32_t updates,fault;
} state_drive_odometry_t;

typedef struct {
    amr_mv_t      pack_mv;        /**< 电池组电压        */
    amr_ma_t      pack_ma;        /**< 电池组电流，+ 放电 / - 充电 */
    uint16_t      soc_permille;   /**< SOC，0～1000 千分比 */
    amr_mdegc_t   temp;           /**< 温度              */
    bool          charging;       /**< BMS 充电标志 Bit0 */
    bool          online;         /**< 通信在线          */
    bool          data_valid;     /**< 生产端有效；读者仍须检查采样年龄 */
    bool          temperature_valid;
    bool          have_sample, have_temperature;
    bool          have_monitor;
    amr_time_us_t monitor_stamp;
    amr_time_us_t sample_stamp, temperature_stamp;
    amr_time_us_t sample_ttl, temperature_ttl;
} state_bms_t;

typedef struct {
    uint16_t di_bits;   /**< 8 路 DI，bit0 <- IN00 */
    uint16_t do_bits;   /**< 8 路 DO 回读，bit0 <- OUT00 */
    bool     estop;     /**< 急停事件锁存，非当前DI */
    bool     bumper_front;
    bool     bumper_rear;
    bool     bms_offline; /**< BMS loss latch, distinct from current online status. */
    bool     low_battery; /**< Reserved compatibility field; local SOC policy removed, always false. */
    uint16_t blocked_directions;
    bool sampled, io_valid;
    amr_time_us_t stamp;
} state_safety_t;

/**
 * 灯带 DMX512 诊断。
 *
 * ⚠️ 为什么要专设一个块，而不是让 DmxTask 自己 printf：
 *   DmxTask 的栈只有 **1 KB**（task_table.h，256 words），而 newlib-nano 的
 *   printf 光固定开销就数百字节 —— 塞进去必然溢出，`configCHECK_FOR_STACK_
 *   OVERFLOW=2` 会当场触发 hook 复位。
 *   2026-10-10 首次上板就这样复位了（只来得及发出 1 行日志）。
 *   ⇒ 按工程既有规矩（drivers 层不 printf，值经快照上送），这里只放**纯数据**，
 *     由 2 KB 栈的 DiagnosisTask 取出来打印。
 */
typedef struct {
    uint32_t frames;    /**< 已成功发送的帧数（`err` 为 0 时才有意义） */
    uint32_t errors;    /**< 发送错误数                                    */
    uint8_t  lamp;      /**< 当前点亮的灯位下标（逐个点亮反推地址用）        */
    uint8_t  start_ch;  /**< 该灯位的起始通道（1 基）                      */
    uint8_t  len;       /**< 帧字节数（Start Code + 通道数）               */
    uint8_t  ch_max;    /**< 本帧覆盖的最大通道号 —— 与 start_ch 对照就能
                          *  区分"灯带不亮"是没被映射到（start_ch > ch_max）
                          *  还是映射到了却不亮（物理/接线问题）              */
    uint8_t  shift;     /**< 自检帧的槽位轮转量（0~3）。第 i 条灯带被点亮的
                          *  槽位 = (i + shift) % 4 —— 现场按这条即可把
                          *  "看到的位置/颜色"对回"哪个槽位"。              */
    bool     de;        /**< DE 引脚电平，true = 发送态                    */
    bool     sampled;   /**< 已产生灯带输出状态，时间戳0也可有效 */
    bool     last_send_ok; /**< 最近一次组帧和本地发送均成功，不代表灯带回执 */
    amr_time_us_t stamp; /**< 最近一次输出尝试完成时刻 */
    uint8_t target_rgb[12]; /**< 左前/右前/左后/右后，各R,G,B */
    uint8_t mode[4];     /**< 各灯位：0常亮/1熄灭/2呼吸/3闪烁（手册 model 编码） */
    uint8_t freq_hz[4];  /**< 目标灯效频率；常亮/熄灭时忽略 */
    uint32_t last_hal_error, last_error_ms; /**< 最近HAL发送失败诊断，不改变ROS消息 */
} state_dmx_t;

/* ------------------------------------------------------------------ */
/* 快照                                                                */
/* ------------------------------------------------------------------ */

typedef struct {
    bool position_valid, status_valid, homed;
    int32_t position;
    uint8_t state;
    uint16_t fault_code;
} state_mechanism_axis_t;

typedef struct {
    state_mechanism_axis_t lift, rotate;
    uint16_t limit_bits, limit_valid_bits;
    bool sampled;
    amr_time_us_t stamp;
} state_mechanism_t;

typedef struct {
    amr_validity_t  validity;
    fsm_state_t     fsm;
    bool           fsm_valid;
    state_chassis_t chassis;
    state_drive_velocity_t velocity;
    state_drive_odometry_t odometry;
    state_bms_t     bms;
    state_safety_t  safety;
    state_dmx_t     dmx;
    state_mechanism_t mechanism;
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

/** 唯一写入者MotionTask，只读汇总反馈。 */
void state_snapshot_set_velocity(const state_drive_velocity_t *v);
/** Sole writer: CANopen task, independent encoder odometry producer. */
void state_snapshot_set_odometry(const state_drive_odometry_t *pose);

/** @brief 写入 BMS 汇总。唯一写入者：L4（来自 bms_device）。 */
void state_snapshot_set_bms(const state_bms_t *b);
/** Copy only the BMS block under the snapshot critical section. Task context;
 * NULL is ignored. Caller owns out; no retained pointer or network operation.
 * SafetyTask rechecks sample age instead of relying on global snapshot age. */
void state_snapshot_read_bms(state_bms_t *out);

/** @brief 写入安全输入状态。唯一写入者：L4 safety_supervisor。 */
void state_snapshot_set_safety(const state_safety_t *s);

/** 唯一写入者：MechanismTask；不写控制目标或GPIO。 */
void state_snapshot_set_mechanism(const state_mechanism_t *m);

/** @brief 写入灯带 DMX 诊断。唯一写入者：L2 dmx（DmxTask）。 */
void state_snapshot_set_dmx(const state_dmx_t *d);
/** 灯带源年龄；未采样为UINT32_MAX，1 s内有效。与发送成功分开判断。 */
bool state_snapshot_dmx_valid(const state_dmx_t *d, amr_time_us_t now, uint32_t *age_ms);

/** @brief 写入命令执行进度。唯一写入者：L3 cmd_arbiter。 */
void state_snapshot_set_seq(uint32_t last_rx, uint32_t last_exec);

/** @brief 读取一份一致的状态副本（读者：L6 与诊断）。 */
void state_snapshot_read(state_snapshot_t *out);

/** @brief 刷新有效性时间戳（由单一汇聚点每个控制周期调用一次）。 */
void state_snapshot_refresh(amr_time_us_t now, amr_time_us_t ttl);

#endif /* AMR_STATE_SNAPSHOT_H */
